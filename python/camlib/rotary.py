"""Work round a rotary axis with the tool along the axis' radius (#4): planar work wrapped onto a cylinder, and a mesh
roughed and finished round.

The axis is any line of the part, given in the setup's coordinates (:meth:`RotaryAxis.in_setup` takes one given in the
part's). It must be square to the setup's tool axis: with one rotary joint the tool stays square to it. Every operation
here starts and ends with the tool along the setup's +Z over the axis.

The mathematics is docs/multi-axis.md, section 7; what each operation does and refuses is docs/operations/rotary.md.
"""

from dataclasses import dataclass, field
import json
import math

from ._buffers import native
from .motion import WorkFrame
from .surface import SurfaceMesh

__all__ = [
    "ParallelWalls",
    "PassDistance",
    "PassScallop",
    "RadialWalls",
    "RotaryAxis",
    "RotaryFinishing",
    "RotaryRoughing",
    "Wrap",
]


def _plain(value):
    return value.to_dict() if hasattr(value, "to_dict") else value


def _tool(tool):
    return getattr(tool, "id", tool)


@dataclass(frozen=True)
class RotaryAxis:
    """The line the part turns about: a point of it, its unit ``direction`` and the unit ``zero`` direction, square to
    it, that angles are measured from. Seen from outside with ``direction`` to the right, angles grow upward, so a
    drawing with x along the axis and y round it reads on the part as it was drawn."""

    point_mm: tuple
    direction: tuple
    zero: tuple

    def in_setup(self, frame):
        """This axis, given in the coordinates that ``frame`` (a setup's ``WorkFrame``) places the setup in, in the
        setup's own."""
        if not isinstance(frame, WorkFrame):
            raise TypeError("frame must be a camlib WorkFrame")
        axes = (frame.x, frame.y, frame.z)

        def turned(v):
            return tuple(sum(a * b for a, b in zip(axis, v)) for axis in axes)

        return RotaryAxis(
            turned([p - o for p, o in zip(self.point_mm, frame.origin_mm)]),
            turned(self.direction),
            turned(self.zero),
        )

    def to_dict(self):
        return {
            "point_mm": [float(v) for v in self.point_mm],
            "direction": [float(v) for v in self.direction],
            "zero": [float(v) for v in self.zero],
        }


@dataclass(frozen=True)
class ParallelWalls:
    """Walls parallel to the cutter that makes them, which stands over the axis: what engraving, shallow pockets and
    keyways want. The outline is where it was drawn at ``held_at``: ``"surface"`` (the wrap radius) or ``"floor"``. At
    the other end the wall is off the radial plane by the report's ``wall_deviation_mm``; ``tolerance_mm`` refuses work
    where that is more."""

    held_at: str = "surface"
    tolerance_mm: float | None = None

    def to_dict(self):
        result = {"kind": "parallel", "held_at": self.held_at}
        if self.tolerance_mm is not None:
            result["tolerance_mm"] = self.tolerance_mm
        return result


@dataclass(frozen=True)
class RadialWalls:
    """Walls along the part's radii, for ``Pocket``, ``AdaptivePocket`` and ``Contour`` with a flat end mill: the floor
    is cut on centre, held clear of the walls, then one pass at full depth (levels, where the wall is higher than the
    flutes) stands the cutter beside the axis with its side on each wall's own radius. ``lead_mm`` is how far from the
    wall the pass is entered and left; ``tolerance_mm`` the most the pass may be off a wall that runs slantwise round
    the part and so twists (the report states how much it is)."""

    lead_mm: float
    tolerance_mm: float = 0.01

    def to_dict(self):
        return {"kind": "radial", "tolerance_mm": self.tolerance_mm, "lead_mm": self.lead_mm}


@dataclass(frozen=True)
class Wrap:
    """Planar work wrapped onto a cylinder: ``work`` is a ``Pocket``, ``AdaptivePocket``, ``Contour``, ``Trace``,
    ``Chamfer`` or ``VCarve`` drawn in the unwrapped plane, x along the axis from its point, y round it as arc length at
    ``radius_mm``, z outward from that radius (so a depth of 0.2 mm is z -0.2). It keeps its own id, tool, feeds and
    heights. y may run past a whole turn, and there is no seam: where an axis with an end runs out, the tool lifts off,
    the axis turns back and the cut goes on.

    ``stock_radius_mm`` is the stock's greatest distance from the axis (None: ``radius_mm``); ``stock_x_mm`` its two
    ends along the axis, where the work meets them."""

    work: object
    axis: RotaryAxis
    radius_mm: float
    stock_radius_mm: float | None = None
    stock_x_mm: tuple | None = None
    walls: object = field(default_factory=ParallelWalls)
    # Arcs run as chords and moves round the part are written in pieces, within this of the plan; outlines are planned
    # further off by as much.
    tolerance_mm: float = 0.005

    @property
    def id(self):
        return self.work.id

    @property
    def tool(self):
        return self.work.tool

    def to_dict(self):
        work = self.work.to_dict()
        result = {
            "kind": "wrap",
            "id": work["id"],
            "tool": work["tool"],
            "work": work,
            "axis": self.axis.to_dict(),
            "radius_mm": self.radius_mm,
            "stock_radius_mm": self.radius_mm if self.stock_radius_mm is None else self.stock_radius_mm,
            "walls": _plain(self.walls),
            "tolerance_mm": self.tolerance_mm,
        }
        if self.stock_x_mm is not None:
            result["stock_x_mm"] = [float(v) for v in self.stock_x_mm]
        return result

    def _with_tool(self):
        if isinstance(self.tool, str):
            raise ValueError("a target needs the work's tool itself, not only its id")
        return json.dumps(self.to_dict()), json.dumps(self.tool.to_dict())

    def target(self, x_mm, error_mm=0.02, after=()):
        """The solid the work leaves of a round bar between ``x_mm`` (its two ends along the axis), as a
        ``SurfaceMesh`` in the setup's coordinates with its stated error: walls and floors as this cutter makes them.
        ``after``: the ``Wrap`` works done to the bar before this one, round the same axis (the pocket whose edge this
        chamfers).

        The stated error is ``error_mm``, and proven: every point farther than that from the mesh is on its right side,
        at the floors as at the walls. (A piece the work cuts loose all round falls off and is no part of it.) Where the
        cutter goes comes from the drawing for a pocket and for a trace on its lines. What a contour, a chamfer, a
        V-carve, a trace beside its paths or a radial wall leaves depends on places the drawing does not give (leads,
        tabs, the carve's own depths): those are taken from the plan, held to the drawing both ways. So the stock may be
        checked against it (``DexelStockState.compare_solid``, in the part's coordinates)."""
        mesh = json.loads(
            native.wrap_target(
                *self._with_tool(),
                [float(v) for v in x_mm],
                float(error_mm),
                [work._with_tool() for work in after],
            )
        )
        if "triangles" in mesh:
            triangles = mesh["triangles"]
        else:
            triangles = [[mesh["vertices"][i] for i in row] for row in mesh["indices"]]
        return SurfaceMesh(triangles, mesh["surface_error_mm"], mesh["source"])


@dataclass(frozen=True)
class PassDistance:
    """Finishing passes this far apart along the surface."""

    distance_mm: float

    def to_dict(self):
        return {"kind": "distance", "distance_mm": self.distance_mm}


@dataclass(frozen=True)
class PassScallop:
    """Finishing passes as far apart as leaves a ridge this high between them, square to the surface."""

    height_mm: float

    def to_dict(self):
        return {"kind": "scallop", "height_mm": self.height_mm}


def _round(op, kind):
    result = {
        name: getattr(op, name)
        for name in op.__dataclass_fields__
        if name not in ("turn_deg", "ramp_angle_deg", "stepover")
    }
    result.update(kind=kind, tool=_tool(op.tool), surface=_plain(op.surface), axis=op.axis.to_dict())
    result["x_mm"] = [float(v) for v in op.x_mm]
    if op.turn_deg is not None:
        result["turn_rad"] = [math.radians(v) for v in op.turn_deg]
    if result["feed_radius_mm"] is None:
        result.pop("feed_radius_mm")
    if not result["reverse"]:
        result.pop("reverse")
    return result


@dataclass(frozen=True)
class RotaryRoughing:
    """Rough a closed mesh round an axis by levels of distance from it, ``stepdown_mm`` apart from
    ``stock_radius_mm`` (the stock's greatest distance from the axis) to ``floor_radius_mm``. At each level the cutter,
    over the axis, runs at that distance and rides over the part (and its allowance) where it does not fit so deep, and
    only where stock may still stand: a run with ``DexelStockSpec`` stock is roughed from what is left of it, otherwise
    from a full bar.

    ``rows``: ``"rings"`` round the part (to and fro within one turn on a machine whose axis turns only so far), or
    ``"along"`` the axis, at most ``stepover_mm`` apart (no more than the cutter's radius). ``x_mm`` is where the tool's centre runs along the axis, ``turn_deg`` where round it (None: all
    the way). ``ramp_angle_deg`` enters stock down a ramp along the row, to and fro; None plunges."""

    id: str
    tool: object
    surface: object
    axis: RotaryAxis
    x_mm: tuple
    stock_radius_mm: float
    floor_radius_mm: float
    stepdown_mm: float
    stepover_mm: float
    clearance_radius_mm: float
    rows: str = "rings"
    allowance_mm: float = 0
    turn_deg: tuple | None = None
    reverse: bool = False
    ramp_angle_deg: float | None = None
    # The path never takes the cutter into the part (and its allowance), and leaves it this far off at most.
    tolerance_mm: float = 0.01
    # Rapid approaches stop at this distance from the axis; None: at the clearance.
    feed_radius_mm: float | None = None
    feed_mm_min: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    spindle_rpm: float = field(kw_only=True)
    work_offset: int = 1
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)
    coolant: str = field(kw_only=True)

    def to_dict(self):
        result = _round(self, "rotary_rough")
        if self.ramp_angle_deg is not None:
            result["ramp_angle_rad"] = math.radians(self.ramp_angle_deg)
        return result


@dataclass(frozen=True)
class RotaryFinishing:
    """Finish a closed mesh round an axis, the cutter over the axis at the least distance from it that clears the part.

    ``pattern``: ``"rings"`` round the part, one ``"helix"`` with a whole ring at each end, or passes ``"along"`` the
    axis; all in one stay-down run. On a machine whose axis turns only so far rings go to and fro within one turn, and a
    helix is cut in stretches of whole turns, the tool lifted off while the axis turns back. ``stepover`` is a
    :class:`PassDistance` or a :class:`PassScallop`. ``x_mm`` is where the tool's centre runs along the axis,
    ``turn_deg`` where round it (None: all the way; not for a helix)."""

    id: str
    tool: object
    surface: object
    axis: RotaryAxis
    x_mm: tuple
    stepover: object
    floor_radius_mm: float
    clearance_radius_mm: float
    pattern: str = "helix"
    allowance_mm: float = 0
    turn_deg: tuple | None = None
    reverse: bool = False
    # The path never takes the cutter into the part (and its allowance), and leaves it this far off at most.
    tolerance_mm: float = 0.01
    # Rapid approaches stop at this distance from the axis; None: at the clearance.
    feed_radius_mm: float | None = None
    feed_mm_min: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    spindle_rpm: float = field(kw_only=True)
    work_offset: int = 1
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)
    coolant: str = field(kw_only=True)

    def to_dict(self):
        result = _round(self, "rotary_finish")
        result["stepover"] = _plain(self.stepover)
        return result
