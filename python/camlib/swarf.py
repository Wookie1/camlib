"""Swarf milling: ruled walls cut in one pass with the side of the cutter, its axis following the wall (#6).

The mathematics is ``docs/multi-axis.md`` 8.6; parameters and refusals are in ``docs/operations/five-axis.md``.
"""

from dataclasses import dataclass, field
import math

from ._resources import bounded_tuple


def _point(value, name):
    point = tuple(float(v) for v in value)
    if len(point) != 3 or not all(math.isfinite(v) for v in point):
        raise ValueError(f"{name} must be a finite (x, y, z)")
    return point


def _guide(guide, error_mm, name):
    """A guide's manifest dictionary: motion curves, or points."""
    items = bounded_tuple(guide, 200, f"{name} guide")
    if items and all(hasattr(item, "to_dict") for item in items):
        if error_mm:
            raise ValueError(
                f"{name} guide: lines, arcs and helices are followed as given; error_mm is for a guide given by points"
            )
        return {"kind": "curves", "curves": [item.to_dict() for item in items]}
    return {
        "kind": "points",
        "points_mm": [_point(p, f"{name} guide point {i}") for i, p in enumerate(items)],
        "error_mm": error_mm,
    }


@dataclass(frozen=True)
class GuideWall:
    """A ruled wall between two guide curves, its ``foot`` and its ``head`` (toward the spindle).

    Each guide is a sequence of ``camlib.motion`` curves (``Line``, ``Arc``, ``Helix``), each starting where the one
    before ends, or of points joined by straight lines that are within ``error_mm`` of the curve they stand for.
    ``pairing`` says which points a ruling joins: ``"segments"`` (as many segments on both guides: the same share of the
    same segment) or ``"length"`` (the same share of the whole length).
    """

    foot: tuple
    head: tuple
    pairing: str = "segments"
    error_mm: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "foot", tuple(self.foot))
        object.__setattr__(self, "head", tuple(self.head))

    def to_dict(self):
        return {
            "kind": "guides",
            "foot": _guide(self.foot, self.error_mm, "foot"),
            "head": _guide(self.head, self.error_mm, "head"),
            "pairing": self.pairing,
        }


@dataclass(frozen=True)
class FaceWall:
    """A face of the part (``SurfaceMesh``, its triangles facing out of the material), whose rulings are found.

    A face further than ``ruled_tolerance_mm`` from the ruled surface that fits it best is refused, with that distance.
    ``up`` is about the way the tool stands on it, from the tip: it tells the foot from the head.
    """

    surface: object
    ruled_tolerance_mm: float
    up: tuple = (0.0, 0.0, 1.0)

    def to_dict(self):
        return {
            "kind": "face",
            "surface": self.surface.to_dict() if hasattr(self.surface, "to_dict") else self.surface,
            "ruled_tolerance_mm": self.ruled_tolerance_mm,
            "up": _point(self.up, "up"),
        }


@dataclass(frozen=True)
class FootEnd:
    """The cutter's tip ``below_mm`` under the wall's foot, measured up the tool's axis (negative: above it)."""

    below_mm: float = 0.0

    def to_dict(self):
        return {"at": "foot", "below_mm": self.below_mm}


@dataclass(frozen=True)
class FloorEnd:
    """The cutter's lowest point ``clearance_mm`` above the plane through ``point_mm`` square to ``normal``: a tilted
    flat end stands on its edge."""

    point_mm: tuple
    normal: tuple = (0.0, 0.0, 1.0)
    clearance_mm: float = 0.0

    def to_dict(self):
        return {
            "at": "floor",
            "point_mm": _point(self.point_mm, "point_mm"),
            "normal": _point(self.normal, "normal"),
            "clearance_mm": self.clearance_mm,
        }


@dataclass(frozen=True)
class Swarf:
    """Cut ruled ``walls`` (``GuideWall``, ``FaceWall``) with the side of a cylindrical, bull-nose, ball, tapered or
    tapered-ball end mill, its axis following their rulings.

    One pass follows all the walls, in order, each meeting the next at a ruling. ``side`` (``"left"`` or ``"right"``) is
    the tool's side of guide walls, seen from the head and looking along the guides; a face says it by its triangles.
    ``direction`` is ``"climb"`` or ``"conventional"``, for a clockwise spindle.

    ``fit`` places the cutter where the wall twists: ``"middle"`` (nothing left, the ends cut into), ``"balanced"`` or
    ``"best"``. The deviation is certified between the samples, reported (``deviation_mm``), and refused above
    ``wall_tolerance_mm``. A wall higher than the flutes, or than ``depth_mm``, is cut in several depths, the topmost
    first.

    ``part`` (a ``SurfaceMesh``) is what every move is proven against, the certified deviation being allowed on the wall
    alone; without one the walls themselves are. The run's own checks of the finished part (``Job(part=...)``,
    ``SolidCheck``, a surface ``MaterialCheck``) allow it on the same walls, and say so.

    Unless its walls keep the tool upright it needs a setup that takes a turning tool axis: tri-dexel stock
    (``DexelStockSpec``) and, to be posted, a machine with the rotary joints.
    """

    id: str
    tool: object
    walls: tuple
    direction: str
    wall_tolerance_mm: float
    lead_radius_mm: float
    clearance_z_mm: float
    side: str | None = None
    fit: str = "best"
    end: object = FootEnd()
    allowance_mm: float = 0.0
    depth_mm: float | None = None
    lead_angle_deg: float = 90.0
    part: object | None = None
    gouge_tolerance_mm: float = field(kw_only=True)
    holder_clearance_mm: float = field(kw_only=True)
    approach_mm: float = field(kw_only=True)
    feed_mm_min: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    tolerance_mm: float = 1e-5
    spindle_rpm: float = field(kw_only=True)
    work_offset: int = 1
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)
    coolant: str = field(kw_only=True)

    def __post_init__(self):
        walls = self.walls
        object.__setattr__(self, "walls", (walls,) if hasattr(walls, "to_dict") else tuple(walls))

    def to_dict(self):
        result = {name: getattr(self, name) for name in self.__dataclass_fields__}
        result.update(
            kind="swarf",
            tool=getattr(self.tool, "id", self.tool),
            walls=[wall.to_dict() if hasattr(wall, "to_dict") else wall for wall in self.walls],
            end=self.end.to_dict() if hasattr(self.end, "to_dict") else self.end,
            part=self.part.to_dict() if hasattr(self.part, "to_dict") else self.part,
        )
        for name in ("side", "depth_mm", "part"):
            if result[name] is None:
                result.pop(name)
        return result
