"""Finishing and contouring with the tool's axis turning during the cut (#6).

An operation says where the cutter touches the part (``passes=``), which way the tool points there (``axis=``) and how
far apart the passes are; the engine places the cutter, keeps the whole tool off the part and proves every move. The
mathematics is docs/multi-axis.md, section 8; how to choose is docs/operations.md, *Five-axis finishing*.

These operations need tri-dexel stock (``camlib.DexelStockSpec``) and a machine whose post drives rotary axes. In a
setup with ``rotary=`` they are smoothed for that machine; elsewhere state ``machine=`` or ``max_turn_deg_mm``.
"""

from dataclasses import asdict, dataclass, field
import math

from .motion import WorkFrame


def _vector(value, what, *, unit=False):
    v = tuple(float(x) for x in value)
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ValueError(f"{what} needs three finite numbers")
    if unit:
        n = math.sqrt(sum(x * x for x in v))
        if n == 0:
            raise ValueError(f"{what} needs a direction, not zero")
        v = tuple(x / n for x in v)
    return v


def _points(values, what):
    points = tuple(_vector(p, what) for p in values)
    if len(points) < 2:
        raise ValueError(f"{what} needs at least two points")
    return points


@dataclass(frozen=True)
class SurfaceAxis:
    """The tool leans from the surface's normal: ``lead_deg`` toward the feed, ``tilt_deg`` to the left of it."""

    lead_deg: float = 0
    tilt_deg: float = 0

    def to_dict(self):
        return {"kind": "surface", "lead_deg": float(self.lead_deg), "tilt_deg": float(self.tilt_deg)}


@dataclass(frozen=True)
class FixedAxis:
    """One direction throughout, from the tip toward the spindle, in the setup's coordinates."""

    axis: tuple = (0, 0, 1)

    def __post_init__(self):
        object.__setattr__(self, "axis", _vector(self.axis, "a fixed tool axis", unit=True))

    def to_dict(self):
        return {"kind": "fixed", "axis": self.axis}


def _lean(lean):
    if lean not in ("toward", "away"):
        raise ValueError(
            'lean is "toward" (the spindle leans toward the point: through an opening) or "away" (the tip points at '
            "it: round a boss)"
        )
    return lean


@dataclass(frozen=True)
class PointAxis:
    """The tool's axis runs through ``point_mm``. ``lean="toward"``: the spindle is on the point's side, as when the
    tool reaches through an opening. ``lean="away"``: the tip is, as round a boss with the point inside it."""

    point_mm: tuple
    lean: str = field(kw_only=True)

    def __post_init__(self):
        object.__setattr__(self, "point_mm", _vector(self.point_mm, "the point the axis runs through"))
        _lean(self.lean)

    def to_dict(self):
        return {"kind": "point", "point_mm": self.point_mm, "lean": self.lean}


@dataclass(frozen=True)
class CurveAxis:
    """The tool's axis runs through the nearest point of a curve (points joined by lines): a slot's middle line, a
    blade's camber line. ``lean`` as ``PointAxis``."""

    points_mm: tuple
    lean: str = field(kw_only=True)

    def __post_init__(self):
        object.__setattr__(self, "points_mm", _points(self.points_mm, "the curve the axis runs through"))
        _lean(self.lean)

    def to_dict(self):
        return {"kind": "curve", "points_mm": self.points_mm, "lean": self.lean}


@dataclass(frozen=True)
class InterpolatedAxis:
    """Given directions blended over the part: ``guides`` are ``(point_mm, axis)`` pairs. The tool has each guide's
    axis at its point; elsewhere each counts by one over the square of its distance."""

    guides: tuple

    def __post_init__(self):
        guides = tuple(
            (_vector(at, "a tool axis guide's point"), _vector(axis, "a guide's tool axis", unit=True))
            for at, axis in self.guides
        )
        if not guides:
            raise ValueError("an interpolated tool axis needs at least one guide")
        object.__setattr__(self, "guides", guides)

    def to_dict(self):
        return {"kind": "interpolated", "guides": [{"at_mm": at, "axis": axis} for at, axis in self.guides]}


@dataclass(frozen=True)
class ParallelPasses:
    """Rows: the surface's cuts by parallel planes. ``angle_deg`` is the way they run seen from the setup's +Z, from +X
    toward +Y; or give ``across``, the direction from one plane to the next, for rows on a surface that is not seen from
    above."""

    angle_deg: float = 0
    across: tuple | None = None

    def __post_init__(self):
        if self.across is not None:
            if self.angle_deg:
                raise ValueError("give the rows' angle_deg or across, not both")
            object.__setattr__(self, "across", _vector(self.across, "the rows' across", unit=True))

    def to_dict(self):
        across = self.across
        if across is None:
            # Exact along the axes, where cos(90 degrees) is not.
            turns = {0: (0.0, 1.0, 0.0), 90: (-1.0, 0.0, 0.0), 180: (0.0, -1.0, 0.0), 270: (1.0, 0.0, 0.0)}
            across = turns.get(self.angle_deg % 360)
            if across is None:
                a = math.radians(self.angle_deg)
                across = (-math.sin(a), math.cos(a), 0.0)
        return {"kind": "parallel", "across": across}


@dataclass(frozen=True)
class GeodesicPasses:
    """Passes a constant distance apart measured along the surface: inward from its edge, or outward from
    ``seed_point_mm`` or ``seed_curve_mm`` on it. ``view`` is a direction every face of the surface faces."""

    seed_point_mm: tuple | None = None
    seed_curve_mm: tuple | None = None
    view: tuple = (0, 0, 1)

    def __post_init__(self):
        if self.seed_point_mm is not None and self.seed_curve_mm is not None:
            raise ValueError("give a seed point or a seed curve, not both")
        if self.seed_point_mm is not None:
            object.__setattr__(self, "seed_point_mm", _vector(self.seed_point_mm, "the seed point"))
        if self.seed_curve_mm is not None:
            object.__setattr__(self, "seed_curve_mm", _points(self.seed_curve_mm, "the seed curve"))
        object.__setattr__(self, "view", _vector(self.view, "view", unit=True))

    def to_dict(self):
        if self.seed_point_mm is not None:
            seed = {"kind": "point", "point_mm": self.seed_point_mm}
        elif self.seed_curve_mm is not None:
            seed = {"kind": "curve", "points_mm": self.seed_curve_mm}
        else:
            seed = {"kind": "boundary"}
        return {"kind": "geodesic", "seed": seed, "view": self.view}


@dataclass(frozen=True)
class MorphPasses:
    """Passes from one guide curve on the surface to another (points joined by lines), both followed from their first
    points, evenly spaced along the surface between them."""

    from_mm: tuple
    to_mm: tuple

    def __post_init__(self):
        for name in ("from_mm", "to_mm"):
            object.__setattr__(self, name, _points(getattr(self, name), f"morph {name}"))

    def to_dict(self):
        return {"kind": "morph", "from_mm": self.from_mm, "to_mm": self.to_mm}


@dataclass(frozen=True)
class ContactCurve:
    """A curve on the part for the cutter to touch along: points joined by lines, closed where the last is the first.
    ``normals``, one for each point, replace the surface's: on a sharp edge to be broken, the direction halfway between
    its two faces."""

    points_mm: tuple
    normals: tuple | None = None

    def __post_init__(self):
        object.__setattr__(self, "points_mm", _points(self.points_mm, "a contact curve"))
        if self.normals is not None:
            normals = tuple(_vector(n, "a contact curve's normal", unit=True) for n in self.normals)
            if len(normals) != len(self.points_mm):
                raise ValueError("a contact curve's normals are one for each of its points")
            object.__setattr__(self, "normals", normals)

    def to_dict(self):
        out = {"points_mm": self.points_mm}
        if self.normals is not None:
            out["normals"] = self.normals
        return out


def _curves(values):
    curves = tuple(c if isinstance(c, ContactCurve) else ContactCurve(c) for c in values)
    if not curves:
        raise ValueError("at least one contact curve is needed")
    return curves


@dataclass(frozen=True)
class FlowPasses:
    """The given curves on the surface, in their order, each a pass: a face's own flow lines (``flow_curves``). Takes no
    stepover: the curves are as far apart as they are."""

    curves: tuple

    def __post_init__(self):
        object.__setattr__(self, "curves", _curves(self.curves))

    def to_dict(self):
        return {"kind": "curves", "curves": [c.to_dict() for c in self.curves]}


def flow_curves(face, *, stepover_mm, along="u", sample_mm=0.25):
    """A CadQuery face's own parameter lines (``along`` "u" or "v") as ``ContactCurve``s, both edges included, at most
    ``stepover_mm`` apart measured in space between points of equal parameter.

    ``sample_mm`` is the most the points of a line are apart: fine enough that the lines between them stay within the
    operation's ``path_error_mm`` seen square to the face. The face must be whole between its parameter bounds (not
    trimmed inside them): a line over a hole is not on the surface, and the operation refuses it."""
    if along not in ("u", "v"):
        raise ValueError('along must be "u" or "v"')
    if not (math.isfinite(stepover_mm) and stepover_mm > 0 and math.isfinite(sample_mm) and sample_mm > 0):
        raise ValueError("stepover_mm and sample_mm must be positive")
    u0, u1, v0, v1 = face._uvBounds()
    if along == "v":
        (u0, u1), (v0, v1) = (v0, v1), (u0, u1)

    def line(t, n):
        out = []
        for i in range(n + 1):
            s = u0 + (u1 - u0) * i / n
            p = face.positionAt(s, t) if along == "u" else face.positionAt(t, s)
            out.append((p.x, p.y, p.z))
        return out

    def longest(points):
        return max(math.dist(a, b) for a, b in zip(points, points[1:]))

    def gap(a, b):
        return max(math.dist(p, q) for p, q in zip(a, b))

    # As many points as the longest of a few lines needs.
    n = 16
    while max(longest(line(v0 + (v1 - v0) * k / 4, n)) for k in range(5)) > sample_mm:
        n *= 2
        if n > 1 << 20:
            raise ValueError("sample_mm is too fine for this face")
    lines, t = [line(v0, n)], v0
    last = line(v1, n)
    while t < v1:
        if gap(lines[-1], last) <= stepover_mm:
            lines.append(last)
            break
        low, high = t, v1
        for _ in range(50):
            middle = (low + high) / 2
            if gap(lines[-1], line(middle, n)) <= stepover_mm:
                low = middle
            else:
                high = middle
        if low <= t:
            raise ValueError("the face's lines cannot be laid out at this stepover (a degenerate parameter)")
        t = low
        lines.append(line(t, n))
    # A line shrunk to a point (a pole) is no pass.
    return tuple(ContactCurve(points) for points in lines if math.fsum(map(math.dist, points, points[1:])) > 1e-6)


def _plain(value):
    return value.to_dict() if hasattr(value, "to_dict") else value


def _operation(op, kind):
    """The fields both operations share, as the engine reads them."""
    if op.unreachable not in ("refuse", "leave"):
        raise ValueError('unreachable is "refuse" or "leave" (cut the rest and report what is left)')
    if op.frame is not None and op.machine is None:
        raise ValueError("frame places the setup on the part for machine=; give the machine too")
    if op.machine is not None and op.max_turn_deg_mm is not None:
        raise ValueError("max_turn_deg_mm is for a machine that is not known; with machine= its rotary limits are used")
    out = {
        "kind": kind,
        "id": op.id,
        "tool": getattr(op.tool, "id", op.tool),
        "surface": _plain(op.surface),
        "axis": _plain(op.axis),
        "avoid_tilt_deg": op.avoid_tilt_deg,
        "max_deviation_deg": op.max_deviation_deg,
        "unreachable": op.unreachable,
        "reverse": op.reverse,
        "stock_to_leave_mm": op.stock_to_leave_mm,
        "path_error_mm": op.path_error_mm,
        "clearance_mm": op.clearance_mm,
        "retract_mm": op.retract_mm,
        "clearance_z_mm": op.clearance_z_mm,
        "feed_mm_min": op.feed_mm_min,
        "plunge_mm_min": op.plunge_mm_min,
        "tolerance_mm": op.tolerance_mm,
        "spindle_rpm": op.spindle_rpm,
        "work_offset": op.work_offset,
        "tool_number": op.tool_number,
        "length_register": op.length_register,
        "coolant": op.coolant,
    }
    optional = {
        "part": None if op.part is None else _plain(op.part),
        "max_turn_deg_mm": op.max_turn_deg_mm,
        "rest_threshold_mm": op.rest_threshold_mm,
        "link_within_mm": op.link_within_mm,
    }
    if op.machine is not None:
        optional["machine"] = {
            "kinematics": op.machine.to_dict(),
            "frame": asdict(WorkFrame() if op.frame is None else op.frame),
        }
    out.update((k, v) for k, v in optional.items() if v is not None)
    return out


def on_machine(definition, kinematics, frame):
    """An operation's definition smoothed for the machine its setup runs on, unless it states one or a turn limit of its
    own; any other operation as it is. ``frame`` places the setup's coordinates in the part."""
    if definition.get("kind") not in ("multiaxis_finish", "multiaxis_contour"):
        return definition
    if "machine" in definition or "max_turn_deg_mm" in definition:
        return definition
    return {**definition, "machine": {"kinematics": kinematics.to_dict(), "frame": frame}}


@dataclass(frozen=True)
class MultiaxisFinish:
    """Finish ``surface`` (a ``SurfaceMesh`` of the faces to cut, facets counterclockwise from outside) with a ball,
    bull-nose, flat, barrel, tapered ball or lollipop cutter whose axis follows ``axis``.

    ``passes`` lays out the contact path; the passes are ``stepover_mm`` apart along the surface, or as far as leaves
    ``scallop_height_mm`` for this cutter's and the part's curvature. ``part`` is the rest of the part (and fixtures to
    keep off): neither cutter, neck, shank nor holder touches it, the last three by ``clearance_mm``.

    ``avoid_tilt_deg`` is the most the tool may be turned from ``axis`` to clear the part; it is turned by the least
    that does. ``max_deviation_deg`` is the most smoothing may move the axis. A place that still cannot be cut refuses
    the operation, or with ``unreachable="leave"`` is left and reported."""

    id: str
    tool: object
    surface: object
    passes: object
    axis: object
    clearance_z_mm: float
    stepover_mm: float | None = None
    scallop_height_mm: float | None = None
    part: object | None = None
    path_error_mm: float = field(default=0.005, kw_only=True)
    stock_to_leave_mm: float = field(default=0, kw_only=True)
    clearance_mm: float = field(kw_only=True)
    retract_mm: float = field(kw_only=True)
    avoid_tilt_deg: float = field(default=0, kw_only=True)
    max_deviation_deg: float = field(default=0, kw_only=True)
    # Without a machine: smooth until the axis turns no faster than this along the path.
    max_turn_deg_mm: float | None = field(default=None, kw_only=True)
    # The rotary machine to smooth for (camlib.Kinematics) and where the setup is on the part (WorkFrame); a setup with
    # rotary= gives both.
    machine: object | None = field(default=None, kw_only=True)
    frame: object | None = field(default=None, kw_only=True)
    unreachable: str = field(default="refuse", kw_only=True)
    # With scallop_height_mm: the most the passes may be apart. None: half the cutter's diameter.
    max_stepover_mm: float | None = field(default=None, kw_only=True)
    # Cut only where the stock may still stand more than this above the finished surface.
    rest_threshold_mm: float | None = field(default=None, kw_only=True)
    # Passes whose ends are within this are joined along the surface.
    link_within_mm: float | None = field(default=None, kw_only=True)
    # Every pass climb (clockwise spindle), or conventional with reverse; False: from whichever end is nearer.
    one_way: bool = field(default=False, kw_only=True)
    reverse: bool = field(default=False, kw_only=True)
    feed_mm_min: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    tolerance_mm: float = field(default=1e-5, kw_only=True)
    spindle_rpm: float = field(kw_only=True)
    work_offset: int = field(default=1, kw_only=True)
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)
    coolant: str = field(kw_only=True)

    def to_dict(self):
        out = _operation(self, "multiaxis_finish")
        out.update(pattern=_plain(self.passes), one_way=self.one_way)
        for name in ("stepover_mm", "scallop_height_mm", "max_stepover_mm"):
            if getattr(self, name) is not None:
                out[name] = getattr(self, name)
        return out


@dataclass(frozen=True)
class MultiaxisContour:
    """Lead a cutter along ``curves`` (``ContactCurve`` or lists of points) on ``surface``, the face being cut, with the
    tool's axis from ``axis``: an edge broken or a line followed with a tilted ball, an inside corner cleaned with
    ``rest_threshold_mm``. The other parameters are ``MultiaxisFinish``'s; ``reverse`` follows the curves from their
    last points."""

    id: str
    tool: object
    surface: object
    curves: tuple
    axis: object
    clearance_z_mm: float
    part: object | None = None
    path_error_mm: float = field(default=0.005, kw_only=True)
    stock_to_leave_mm: float = field(default=0, kw_only=True)
    clearance_mm: float = field(kw_only=True)
    retract_mm: float = field(kw_only=True)
    avoid_tilt_deg: float = field(default=0, kw_only=True)
    max_deviation_deg: float = field(default=0, kw_only=True)
    max_turn_deg_mm: float | None = field(default=None, kw_only=True)
    machine: object | None = field(default=None, kw_only=True)
    frame: object | None = field(default=None, kw_only=True)
    unreachable: str = field(default="refuse", kw_only=True)
    rest_threshold_mm: float | None = field(default=None, kw_only=True)
    link_within_mm: float | None = field(default=None, kw_only=True)
    reverse: bool = field(default=False, kw_only=True)
    feed_mm_min: float = field(kw_only=True)
    plunge_mm_min: float = field(kw_only=True)
    tolerance_mm: float = field(default=1e-5, kw_only=True)
    spindle_rpm: float = field(kw_only=True)
    work_offset: int = field(default=1, kw_only=True)
    tool_number: int = field(kw_only=True)
    length_register: int = field(kw_only=True)
    coolant: str = field(kw_only=True)

    def __post_init__(self):
        object.__setattr__(self, "curves", _curves(self.curves))

    def to_dict(self):
        out = _operation(self, "multiaxis_contour")
        out["curves"] = [c.to_dict() for c in self.curves]
        return out
