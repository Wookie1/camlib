"""Bevel cutting with a plasma torch or laser on a tilting head (#19).

A ``BevelCut`` cuts sheet parts as ``ThermalCut`` does, with a V, A, Y, X or K bevel on the edges that are to have one.
The engine (``src/thermal/bevel.rs``) places the tilted beam, loops the corners in the scrap and proves every move clear
of the finished parts; the sheet is tri-dexel stock (``DexelStockSpec``), which holds a kerf that leans under its top.
"""

from dataclasses import dataclass, field
import math

from .operations import Lead

_FACES = ("land", "top", "bottom")


@dataclass(frozen=True)
class Bevel:
    """The faces of a bevelled edge. Angles are degrees from the vertical; depths and lands are measured straight down
    through the sheet. The usual names (Hypertherm EDGE Connect Installation and Setup Manual 809340 r1, "Types of bevel
    cuts", pp. 247-248)::

        Bevel.v(30, ...)                    the top edge cut back through the whole sheet: widest at the bottom
        Bevel.a(30, ...)                    the bottom edge cut back: widest at the top
        Bevel.y_top(30, land_mm=3, ...)     the top edge cut back down to a vertical land
        Bevel.y_bottom(30, land_mm=3, ...)  the bottom edge cut back up to a vertical land
        Bevel.x(30, 30, top_depth_mm=5, ...)             both cut back, to a knife edge that deep below the top
        Bevel.k(30, 45, top_depth_mm=4, land_mm=2, ...)  both cut back, to a land that starts that deep below the top

    ``drawn`` says where the finished edge has the drawing's size: ``"top"`` or ``"bottom"`` of the sheet, or
    ``"land"``, the land or knife edge, where the part is widest.

    ``feed_mm_min`` is the feed of the tilted passes along the sheet's top. The tilted beam goes through more plate than
    a straight one (:meth:`beam_through_mm`), so take it, the kerf and the heights from cutting data for that thickness;
    camlib has none of its own."""

    shape: dict
    drawn: str = field(kw_only=True)
    feed_mm_min: float = field(kw_only=True)

    def __post_init__(self):
        if self.drawn not in _FACES:
            raise ValueError(f'drawn must be "top", "bottom" or "land", not {self.drawn!r}')

    @classmethod
    def v(cls, angle_deg, *, drawn, feed_mm_min):
        return cls({"kind": "v", "angle_deg": angle_deg}, drawn=drawn, feed_mm_min=feed_mm_min)

    @classmethod
    def a(cls, angle_deg, *, drawn, feed_mm_min):
        return cls({"kind": "a", "angle_deg": angle_deg}, drawn=drawn, feed_mm_min=feed_mm_min)

    @classmethod
    def y_top(cls, angle_deg, *, land_mm, drawn, feed_mm_min):
        shape = {"kind": "y_top", "angle_deg": angle_deg, "land_mm": land_mm}
        return cls(shape, drawn=drawn, feed_mm_min=feed_mm_min)

    @classmethod
    def y_bottom(cls, angle_deg, *, land_mm, drawn, feed_mm_min):
        shape = {"kind": "y_bottom", "angle_deg": angle_deg, "land_mm": land_mm}
        return cls(shape, drawn=drawn, feed_mm_min=feed_mm_min)

    @classmethod
    def x(cls, top_angle_deg, bottom_angle_deg, *, top_depth_mm, drawn, feed_mm_min):
        shape = {
            "kind": "x",
            "top_angle_deg": top_angle_deg,
            "bottom_angle_deg": bottom_angle_deg,
            "top_depth_mm": top_depth_mm,
        }
        return cls(shape, drawn=drawn, feed_mm_min=feed_mm_min)

    @classmethod
    def k(cls, top_angle_deg, bottom_angle_deg, *, top_depth_mm, land_mm, drawn, feed_mm_min):
        shape = {
            "kind": "k",
            "top_angle_deg": top_angle_deg,
            "bottom_angle_deg": bottom_angle_deg,
            "top_depth_mm": top_depth_mm,
            "land_mm": land_mm,
        }
        return cls(shape, drawn=drawn, feed_mm_min=feed_mm_min)

    def beam_through_mm(self, thickness_mm):
        """The plate a tilted pass goes through, at its steepest: the thickness the cutting data must be for."""
        steepest = max(v for k, v in self.shape.items() if k.endswith("angle_deg"))
        return thickness_mm / math.cos(math.radians(steepest))

    def to_dict(self):
        shape = {k: v if k == "kind" else float(v) for k, v in self.shape.items()}
        return {"shape": shape, "drawn": self.drawn, "feed_mm_min": float(self.feed_mm_min)}


@dataclass(frozen=True)
class BevelOn:
    """Which edges a bevel is put on (``bevel=None``: a straight cut). In ``BevelCut.bevels`` a later entry takes edges
    from an earlier one::

        bevels = (BevelOn.outlines(Bevel.v(30, ...)), BevelOn.edges([(60, 25)], None))

    ``edges`` names each edge by a point on it. Lines in line with each other, and arcs of one circle, are one edge
    however the drawing cuts them up."""

    on: dict
    bevel: Bevel | None

    @classmethod
    def all(cls, bevel):
        return cls({"kind": "all"}, bevel)

    @classmethod
    def outlines(cls, bevel):
        return cls({"kind": "outlines"}, bevel)

    @classmethod
    def holes(cls, bevel):
        return cls({"kind": "holes"}, bevel)

    @classmethod
    def loop(cls, bevel, part, hole=None):
        """One part's outline, or its hole ``hole`` (both numbered from 0, as in ``parts``)."""
        on = {"kind": "loop", "part": part}
        if hole is not None:
            on["hole"] = hole
        return cls(on, bevel)

    @classmethod
    def edges(cls, points_mm, bevel):
        points = [[float(v) for v in point] for point in points_mm]
        return cls({"kind": "edges", "points_mm": points}, bevel)

    def to_dict(self):
        out = {"on": self.on}
        if self.bevel is not None:
            out["bevel"] = self.bevel.to_dict()
        return out


@dataclass(frozen=True)
class BevelCut:
    """Plasma or laser cutting of sheet parts with bevelled edges, on a machine whose head turns and tilts
    (``Kinematics``: a rotator, then a tilt). ``parts`` and the tool are ``ThermalCut``'s; the setup's stock is
    ``DexelStockSpec``. Edges without a bevel are cut straight.

    Each face of an edge is one pass, in ``pass_order`` (from ``"land"``, ``"top"``, ``"bottom"``), which an edge with
    more than one face needs: the order shows on the part (809340 r1, p. 250).

    Heights are the program's: ``cut_height_mm`` and ``pierce_height_mm`` from the sheet's top along the beam,
    ``travel_height_mm`` straight up, where the head turns between cuts. ``torch_clearance_mm`` is the least gap between
    the sheet and any part of the torch at every tilt; the low side of the tilted nozzle counts.

    At a corner the beam changes direction on a loop in the scrap, the shortest that is proven clear of every part and
    avoid area and on the sheet, or leans into an inside corner along the line its two faces meet in. Where there is no
    room for a loop the cut is refused naming the corner; ``repierce_corners=True`` stops there instead, turns the head
    above the sheet and pierces again. ``corner_loops=False`` stops so at every outside corner, for a rotator whose
    travel does not allow a loop at each.

    ``head``: ``"free"``, both joints may turn at once wherever it is proven clear; or ``"follows"``, for a control
    whose rotator follows the path by itself (Hypertherm EDGE Connect, ``examples/bevel_head_post.py``): the head stays
    square to the path at one tilt round every curve, on leads and on corner loops, which are then arcs, and the tilt
    changes only along a straight stretch. A lead then needs a radius or runs in line with the edge, and a sharp inside
    corner between bevels is refused.

    A hole cut in several passes needs ``slug``: ``"stays"`` when the piece its first pass cuts free stays where it lies
    (it is pierced again) or ``"falls"`` (the later passes fire in the open hole, which the post must have a word for).

    ``height_control``: ``"off"``, ``"straight"`` (over the cuts whose beam is vertical) or ``"all"``, only for a
    controller whose manual documents its height control for a tilted torch.

    The report gives, per face, the plate the beam goes through (``beam_through_mm``), the kerf's width across the edge
    and where the beam's axis runs at the sheet's top and bottom, and every corner's kind, length and tilt."""

    id: str
    tool: object
    parts: object
    bevels: tuple
    feed_mm_min: float = field(kw_only=True)
    cut_height_mm: float = field(kw_only=True)
    pierce_height_mm: float = field(kw_only=True)
    travel_height_mm: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    torch_clearance_mm: float = field(kw_only=True)
    pierce_delay_s: float = field(kw_only=True)
    power_percent: float = field(kw_only=True)
    lead_in: Lead = field(kw_only=True)
    lead_out: Lead = field(kw_only=True)
    pass_order: tuple = field(default=(), kw_only=True)
    overcut_mm: float = field(default=0, kw_only=True)
    pierce_clearance_mm: float | None = field(default=None, kw_only=True)
    height_control: str = field(default="off", kw_only=True)
    repierce_corners: bool = field(default=False, kw_only=True)
    corner_loops: bool = field(default=True, kw_only=True)
    head: str = field(default="free", kw_only=True)
    slug: str | None = field(default=None, kw_only=True)
    reverse: bool = field(default=False, kw_only=True)
    boundary_tolerance_mm: float = field(default=0.01, kw_only=True)
    tolerance_mm: float = field(default=1e-5, kw_only=True)
    work_offset: int = field(default=1, kw_only=True)
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)

    def __post_init__(self):
        object.__setattr__(self, "bevels", tuple(self.bevels))
        object.__setattr__(self, "pass_order", tuple(self.pass_order))
        for face in self.pass_order:
            if face not in _FACES:
                raise ValueError(f'pass_order names faces "land", "top" and "bottom", not {face!r}')
        if self.height_control not in ("off", "straight", "all"):
            raise ValueError(f'height_control must be "off", "straight" or "all", not {self.height_control!r}')
        if self.head not in ("free", "follows"):
            raise ValueError(f'head must be "free" or "follows", not {self.head!r}')
        if self.slug not in (None, "stays", "falls"):
            raise ValueError(f'slug must be "stays" or "falls", not {self.slug!r}')

    def to_dict(self):
        result = {name: getattr(self, name) for name in self.__dataclass_fields__}
        result.update(
            kind="bevel_cut",
            tool=getattr(self.tool, "id", self.tool),
            parts=self.parts.to_dict() if hasattr(self.parts, "to_dict") else self.parts,
            bevels=[b.to_dict() for b in self.bevels],
            pass_order=list(self.pass_order),
            lead_in=self.lead_in.to_dict(),
            lead_out=self.lead_out.to_dict(),
        )
        for name in ("pierce_clearance_mm", "slug"):
            if result[name] is None:
                result.pop(name)
        if not self.pass_order:
            result.pop("pass_order")
        return result
