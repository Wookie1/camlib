"""Mill-turn: live tools on a lathe whose spindle is also the C axis, and turning, in one job on one stock (#15).

The engine's part is ``src/turning/mill.rs``; the mathematics is docs/multi-axis.md, 9.1. Coordinates are the part's,
which are the lathe's with C at zero: Z along the spindle, X toward the turret, and X a radius everywhere but in the
words of a dialect. An operation is one of the ``Turn*`` operations, or one of the milling operations run at a place on
the part (:class:`Mill`)::

    at = Radial(angles_deg=(0, 90))         # on the diameter, C held: x round the part, y along Z, z the radius
    at = Face(path="polar")                 # on the face: x, y and z as in the part
    at = Round()                            # round the diameter, C turning: wrapped and rotary operations

    job = MillTurnJob("shaft", stock=..., turning=..., tools=..., live_tools=..., operations=(..., Mill(op, at)), ...)
    plan = job.plan()                       # planned and checked move by move
    program = plan.post(machine)            # written, read back by a decoder of its own and run again
    program.export("shaft.nc")              # only from a run on the declared machine (CrashModel)
    run = job.record(revision="1")          # the same run, streamed: Player(run), run.cancel(), run.save(directory)

Posting is in this module and not in ``camlib.postprocessor``: :class:`MillTurnPost` writes a planned program and
:class:`MillTurnDecoder` reads it back, each with its own arithmetic; ``examples/linuxcnc_millturn_post.py`` and
``examples/haas_millturn_post.py`` are the two controls written from their documentation.
"""

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re
import uuid

from . import turning as _turning
from ._buffers import native
from .kinematics import Kinematics, RotaryJoint
from .simulation import SweepOptions

_TURNING = tuple(
    getattr(_turning, name)
    for name in (
        "TurnFace",
        "TurnRough",
        "TurnFinish",
        "TurnGroove",
        "TurnPartOff",
        "TurnThread",
        "TurnDrill",
        "TurnBoreRough",
        "TurnBoreFinish",
        "TurnFaceGroove",
    )
)


def _radians(values):
    return [math.radians(v) for v in values]


@dataclass(frozen=True)
class CAxis:
    """The spindle as a rotary axis. ``positive_about_z``: whether a positive C turns the work by the right-hand rule
    about +Z (counterclockwise seen from the tailstock); builders differ, so it has no default. ``travel_deg`` its
    limits, None when it turns without end. ``clamped``: the program works a spindle brake, on for cuts with C held."""

    positive_about_z: bool
    max_rate_deg_min: float
    travel_deg: tuple | None = None
    clamped: bool = False

    def to_dict(self):
        out = dict(
            positive_about_z=self.positive_about_z,
            max_rate_rad_s=math.radians(self.max_rate_deg_min) / 60,
            clamped=self.clamped,
        )
        if self.travel_deg is not None:
            out["travel_rad"] = _radians(self.travel_deg)
        return out


@dataclass(frozen=True)
class RevolvedBody:
    """A solid of revolution about the spindle no tool may enter, such as a tailstock with its centre: ``sections``
    are ((z0, z1), (r0, r1)), the radius running straight from r0 to r1."""

    name: str
    sections: tuple

    def to_dict(self):
        return dict(
            name=self.name,
            sections=[dict(z_mm=[float(v) for v in z], radius_mm=[float(v) for v in r]) for z, r in self.sections],
        )


@dataclass(frozen=True, kw_only=True)
class LatheAxes:
    """The lathe's axes and what stands in their way. Every value is the machine's own; none has a default that
    stands in for one.

    Travels are of the tool's tip in the setup's coordinates, X as a radius (below zero: past the spindle's centre).
    ``rapid_mm_min`` are the rapid rates of X (radius), Y and Z; ``independent_rapids`` whether a rapid runs each axis
    at its own rate, so that camlib writes rapids one axis at a time. ``polar_traverse_mm_min`` and
    ``cylindrical_traverse_mm_min``: the lathe has the control's polar or cylindrical mode, and moves across between
    cuts run at this feed in it (a rapid's path there is not stated). ``chuck_radius_mm``: the chuck with its jaws, as
    wide as they sweep; None keeps every tool in front of the chuck's face. ``bodies``: ``RevolvedBody``."""

    c: CAxis
    x_travel_mm: tuple
    z_travel_mm: tuple
    rapid_mm_min: tuple
    independent_rapids: bool
    max_feed_mm_min: float
    y_travel_mm: tuple | None = None
    polar_traverse_mm_min: float | None = None
    cylindrical_traverse_mm_min: float | None = None
    chuck_radius_mm: float | None = None
    bodies: tuple = ()

    def to_dict(self):
        out = dict(
            c=self.c.to_dict(),
            x_travel_mm=[float(v) for v in self.x_travel_mm],
            z_travel_mm=[float(v) for v in self.z_travel_mm],
            rapid_mm_min=[float(v) for v in self.rapid_mm_min],
            independent_rapids=self.independent_rapids,
            max_feed_mm_min=float(self.max_feed_mm_min),
            bodies=[b.to_dict() for b in self.bodies],
        )
        if self.y_travel_mm is not None:
            out["y_travel_mm"] = [float(v) for v in self.y_travel_mm]
        for name, feed in (("polar", self.polar_traverse_mm_min), ("cylindrical", self.cylindrical_traverse_mm_min)):
            if feed is not None:
                out[name] = dict(traverse_feed_mm_min=float(feed))
        if self.chuck_radius_mm is not None:
            out["chuck_radius_mm"] = float(self.chuck_radius_mm)
        return out

    def kinematics(self, station):
        """The lathe with a live tool on a ``"radial"`` or ``"axial"`` station: one work side joint about the
        spindle. The linear joints are the tool's tip, so its gauge length is zero."""
        return Kinematics(
            (
                RotaryJoint(
                    "C",
                    "work",
                    (0, 0, 1 if self.c.positive_about_z else -1),
                    (0, 0, 0),
                    self.c.max_rate_deg_min,
                    travel_deg=self.c.travel_deg,
                    wraps=self.c.travel_deg is None,
                ),
            ),
            tool_axis={"radial": (1, 0, 0), "axial": (0, 0, 1)}[station],
        )


@dataclass(frozen=True, kw_only=True)
class Turret:
    """A turret that takes a tool to work by turning about its own axis: the unit ``axis`` and a ``point_mm`` of it, in
    the machine model's coordinates with every axis at zero, and ``stations_deg``, the angle it stands at with each
    tool of the job at work (by the tool's id; the sense is the right-hand rule's about ``axis``)."""

    axis: tuple
    point_mm: tuple
    stations_deg: dict

    def to_dict(self):
        return dict(
            axis=[float(v) for v in self.axis],
            point_mm=[float(v) for v in self.point_mm],
            stations_rad={tool: math.radians(v) for tool, v in self.stations_deg.items()},
        )


@dataclass(frozen=True)
class CrashModel:
    """The machine every move of a mill-turn program is checked on (docs/mill-turn.md, "The declared machine").

    ``model`` is a ``camlib.machine.MachineModel`` of a lathe with ``kinematics=axes.kinematics("radial")``, so C turns
    the work, the chuck and its jaws. Its ``tools`` calibrate every tool of the job, turning and live: camlib puts each
    one on the ``turret`` itself, in its own shape. ``turret=None``: the tools stand side by side on the cross slide."""

    model: object
    turret: Turret | None = None

    def to_dict(self):
        out = dict(model=_json(self.model.to_dict()))
        if self.turret is not None:
            out["turret"] = self.turret.to_dict()
        return out


@dataclass(frozen=True)
class LiveTool:
    """A driven tool: its assembly, the turret's tool and offset number, and how it stands: ``"radial"`` (across the
    spindle, for the diameter) or ``"axial"`` (along it, for the face)."""

    tool: object
    number: int
    offset: int
    station: str

    def to_dict(self):
        return dict(tool=self.tool.to_dict(), number=self.number, offset=self.offset, station=self.station)


@dataclass(frozen=True)
class Face:
    """On the face, once at each of ``angles_deg``: the operation's x, y and z are the part's, turned by the angle
    about Z. ``path``: ``"joints"`` (C and X together, each line cut into blocks that stay on it), ``"indexed"`` (C
    held, X and Y moving: needs a Y axis) or ``"polar"`` (the control's own mode). Holes run with any of the first
    two: C and X take each hole under the tool, and the spindle is held while it is drilled."""

    angles_deg: tuple = (0,)
    path: str = "joints"

    def to_dict(self):
        return dict(on="face", angles_rad=_radians(self.angles_deg), path=self.path)


@dataclass(frozen=True)
class Radial:
    """On the diameter with C held, once at each of ``angles_deg``: the operation's x runs round the part (toward
    greater angles; off the centre line it needs a Y axis), its y along the spindle, and its z is the radius.
    ``z_mm``: the length of the part it works on, so that a wider diameter elsewhere does not count as stock above."""

    angles_deg: tuple = (0,)
    z_mm: tuple | None = None

    def to_dict(self):
        out = dict(on="radial", angles_rad=_radians(self.angles_deg))
        if self.z_mm is not None:
            out["z_mm"] = [float(v) for v in self.z_mm]
        return out


@dataclass(frozen=True)
class SpindleAxis:
    """The spindle as the rotary axis of an operation run :class:`Round` the diameter (its ``axis``). Angles are the
    part's, from ``zero_deg``. In a wrapped operation's plane x runs along the spindle, ``toward`` the ``"chuck"`` (the
    plane's y then runs toward greater angles) or the ``"tailstock"`` (toward smaller ones): seen from outside, the
    drawing reads as drawn either way."""

    zero_deg: float = 0
    toward: str = "chuck"

    def to_dict(self):
        if self.toward not in ("chuck", "tailstock"):
            raise ValueError('toward is "chuck" or "tailstock"')
        a = math.radians(self.zero_deg)
        return dict(
            point_mm=[0.0, 0.0, 0.0],
            direction=[0.0, -1.0 if self.toward == "chuck" else 1.0, 0.0],
            zero=[math.sin(a), 0.0, math.cos(a)],
        )


@dataclass(frozen=True)
class Round:
    """Round the diameter with C turning while the tool cuts: for the operations that turn the tool's axis about a
    rotary axis themselves (wrapped work, rotary roughing and finishing), whose axis is then :class:`SpindleAxis`.
    ``path``: ``"joints"`` (C and the linear axes together) or ``"cylindrical"`` (the control's own mode, mapping arc
    length on ``cylinder_radius_mm``). Walls along the radii stand the tool beside the centre line and need a Y axis;
    walls parallel to the tool do not."""

    path: str = "joints"
    cylinder_radius_mm: float | None = None

    def to_dict(self):
        if (self.path == "cylindrical") != (self.cylinder_radius_mm is not None):
            raise ValueError("cylinder_radius_mm is what the cylindrical path maps on: state it with that path only")
        path = dict(path=self.path)
        if self.cylinder_radius_mm is not None:
            path["radius_mm"] = float(self.cylinder_radius_mm)
        return dict(on="round", path=path)


@dataclass(frozen=True)
class Mill:
    """A milling operation (``Drilling``, ``Tapping``, ``Pocket``, ``Contour``, ``Trace``, ...) at a place on the
    part (``Face``, ``Radial`` or ``Round``)."""

    op: object
    at: object

    @property
    def id(self):
        return self.op.id

    def to_dict(self):
        return dict(kind="mill", operation=_json(self.op.to_dict()), at=self.at.to_dict())


@dataclass(frozen=True, kw_only=True)
class CentrelinePasses:
    """Passes along the spindle with a radial tool on the centre line, at each of ``angles_deg``: a keyway as wide as
    its cutter, or a flat narrower than it. Needs no Y axis. The tool's centre runs from ``z_from_mm`` to ``z_to_mm``
    and back, a ``stepdown_mm`` deeper each time, from ``top_radius_mm`` to ``floor_radius_mm``. ``ramp_angle_deg``:
    down each level along the pass instead of straight, as a cutter that does not cut at its centre needs."""

    id: str
    tool: object
    angles_deg: tuple
    z_from_mm: float
    z_to_mm: float
    top_radius_mm: float
    floor_radius_mm: float
    stepdown_mm: float
    clearance_radius_mm: float
    feed_mm_min: float
    plunge_feed_mm_min: float
    spindle_rpm: float
    coolant: str
    ramp_angle_deg: float | None = None

    def to_dict(self):
        op = {
            name: getattr(self, name)
            for name in self.__dataclass_fields__
            if name not in ("tool", "angles_deg", "ramp_angle_deg")
        }
        op.update(tool=getattr(self.tool, "id", self.tool), angles_rad=_radians(self.angles_deg))
        if self.ramp_angle_deg is not None:
            op["ramp_angle_rad"] = math.radians(self.ramp_angle_deg)
        return dict(kind="centreline", operation=op)


def bolt_circle(count, diameter_mm, *, start_deg=0, center=(0, 0)):
    """The hole centres of a bolt circle, for a drilling or tapping operation on a :class:`Face`."""
    if count < 1:
        raise ValueError("a bolt circle has at least one hole")
    r = diameter_mm / 2
    angles = [math.radians(start_deg + 360 * k / count) for k in range(count)]
    return tuple((center[0] + r * math.cos(a), center[1] + r * math.sin(a)) for a in angles)


def flat(id, tool, *, angles_deg, distance_mm, top_radius_mm, z_mm, **pocket):
    """A flat ``distance_mm`` from the axis at each of ``angles_deg``, milled with C held and Y moving: a ``Pocket``
    over the flat, its floor the flat. ``z_mm``: its length along the spindle; run it past an open end by the cutter's
    radius. The rest is the pocket's own (``stepdown_mm``, ``stepover_mm``, ``clearance_z_mm`` as a radius, feeds,
    ``entry``, ...). A flat narrower than its cutter needs no Y: :class:`CentrelinePasses`."""
    from .operations import Pocket
    from .planar import Boundary, Component, PlanarRegion

    if not 0 < distance_mm < top_radius_mm:
        raise ValueError(f"{id}: a flat lies between the axis and the surface: 0 < distance_mm < top_radius_mm")
    z0, z1 = sorted(z_mm)
    # Past both edges of the flat by the cutter's radius, so that its corners are square.
    half = math.sqrt(top_radius_mm**2 - distance_mm**2) + tool.cutter.diameter_mm / 2
    region = PlanarRegion(id, (Component(Boundary.polygon([(-half, z0), (half, z0), (half, z1), (-half, z1)])),))
    return Mill(
        Pocket(id, tool, region, top_z_mm=top_radius_mm, floor_z_mm=distance_mm, **pocket),
        Radial(tuple(angles_deg), z_mm=(z0, z1)),
    )


def polygon(id, tool, *, sides, across_flats_mm, start_deg=0, **options):
    """The flats of a regular polygon, ``across_flats_mm`` from flat to flat (twice the distance to one, for an odd
    count), the first at ``start_deg``: :func:`flat` at every side."""
    if sides < 3:
        raise ValueError(f"{id}: a polygon has at least three sides")
    return flat(
        id,
        tool,
        angles_deg=tuple(start_deg + 360 * k / sides for k in range(sides)),
        distance_mm=across_flats_mm / 2,
        **options,
    )


def _json(value):
    """Plain JSON values of an operation's dict (its meshes and regions as they write themselves)."""
    if hasattr(value, "to_dict"):
        return _json(value.to_dict())
    if isinstance(value, dict):
        return {k: _json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json(v) for v in value]
    return value


@dataclass(frozen=True, kw_only=True)
class MillTurnJob:
    """A lathe setup whose turret also holds live tools.

    ``stock``, ``turning`` (``TurningSetup``) and ``tools`` (``TurnToolSetting``) are a lathe setup's; ``live_tools``
    (:class:`LiveTool`) the driven ones; ``operations`` every operation in the order it is run, turning and milling
    mixed as the part needs. ``initial_position_mm`` is (radius, z), where the program starts and ends.
    ``tool_change_position_mm``, (radius, z) as well, is where every tool is parked for its change, for an index of C
    and for the change between turning and milling: a place the whole turret is clear at. None: the start position.

    ``crash_model`` (:class:`CrashModel`) is the lathe itself, with its turret: every move, index and change is then
    checked against it, as planned and again as posted.

    ``cell_size_mm`` is the cell of the stock milling works on. ``tolerance_mm``: how far a block of C and X may stray
    from the line it is part of, and what posted positions are compared to. ``part``: the finished part as a
    ``SurfaceMesh``, against which every cut and the final stock are then checked, to ``gouge_tolerance_mm``."""

    id: str
    stock: object
    turning: object
    tools: tuple
    live_tools: tuple
    operations: tuple
    initial_position_mm: tuple
    axes: LatheAxes
    cell_size_mm: float
    tolerance_mm: float
    max_rays: int = 20_000_000
    max_intervals: int = 200_000_000
    sweep: SweepOptions = SweepOptions()
    part: object = None
    gouge_tolerance_mm: float | None = None
    max_gouge_tests: int = 1_000_000
    tool_change_position_mm: tuple | None = None
    crash_model: CrashModel | None = None

    def to_dict(self):
        operations = []
        for op in self.operations:
            if isinstance(op, _TURNING):
                operations.append(dict(kind="turn", operation=_json(op.to_dict())))
            elif isinstance(op, (Mill, CentrelinePasses)):
                operations.append(op.to_dict())
            else:
                raise ValueError(
                    f"{getattr(op, 'id', op)!r}: a mill-turn operation is a Turn* operation, Mill(operation, place) or "
                    "CentrelinePasses"
                )
        turning = self.turning.to_dict(self.tools, ())
        turning.update(
            id=self.id,
            stock=self.stock.to_dict(),
            initial_position_mm=[float(v) for v in self.initial_position_mm],
        )
        out = dict(
            turning=turning,
            machine=self.axes.to_dict(),
            live_tools=[t.to_dict() for t in self.live_tools],
            operations=operations,
            cell_size_mm=float(self.cell_size_mm),
            max_rays=self.max_rays,
            max_intervals=self.max_intervals,
            sweep=asdict(self.sweep),
            tolerance_mm=float(self.tolerance_mm),
        )
        if self.part is not None:
            if self.gouge_tolerance_mm is None:
                raise ValueError("checking against the finished part needs gouge_tolerance_mm")
            out["part"] = dict(
                surface=self.part.to_dict(),
                gouge_tolerance_mm=float(self.gouge_tolerance_mm),
                max_tests=self.max_gouge_tests,
            )
        if self.tool_change_position_mm is not None:
            out["tool_change_position_mm"] = [float(v) for v in self.tool_change_position_mm]
        if self.crash_model is not None:
            out["crash_model"] = self.crash_model.to_dict()
        return out

    def _text(self):
        return json.dumps(self.to_dict(), allow_nan=False)

    def plan(self, *, cancel=None):
        """Plan every operation, each move checked and cut from the stock; raises ValueError where one cannot run."""
        return MillTurnPlan(self, native.MillTurnRun.plan(self._text(), cancel))

    def replay(self, events, *, cancel=None):
        """Run a program's events through every check from the start, as :meth:`plan` does its own."""
        return MillTurnPlan(self, native.MillTurnRun.replay(self._text(), json.dumps(events, allow_nan=False), cancel))

    def simulation_options(self, *, revision="1", run_id=None):
        """The arguments of a ``camlib.simulation.Simulation`` (or a ``RecordedRun``) that plans this job and streams
        it: one tri-dexel run in the part's coordinates, whose stock is the bar from the first move on."""
        manifest = json.loads(native.MillTurnRun.manifest(self._text(), run_id or uuid.uuid4().hex, revision))
        return dict(
            stock=manifest["stock"],
            tools=manifest["tools"],
            revision=revision,
            run_id=manifest["run"]["id"],
            initial_position_mm=manifest["initial_position_mm"],
            sweep=manifest["sweep"],
            rapid_retracts=False,
            indexed=manifest["indexed"],
        )

    def record(self, *, revision="1", run_id=None, **options):
        """Plan the job in a process of its own and keep what it streams: a ``camlib.playback.RecordedRun``, played back
        with ``Player`` while it is still planned, cancelled at once with ``cancel()``, saved with ``save()`` and opened
        again with ``RecordedRun.open``. ``options`` are the run's own (``directory``, ``keep``, ...).

        A move is shown in the part's coordinates with the rays of the stock it took; C turns the tool round the part.
        Moves are numbered on their own, since a turn of more than a quarter is shown in pieces. Rapids are timed by
        the slower of X and Z. The program is :meth:`plan`'s, which plans the same moves."""
        from .playback import RecordedRun

        x, _, z = self.axes.rapid_mm_min
        options.setdefault("rapid_mm_min", float(min(x, z)))
        return RecordedRun(**self.simulation_options(revision=revision, run_id=run_id), **options)


class MillTurnPlan:
    """A mill-turn program and the stock it leaves. ``events``: the program as plain dicts, in order (turning moves
    and shared events as ``program``; ``spindle_mode``, ``live_spindle``, ``clamp``, ``interpolation``; and milling
    moves as ``block``)."""

    def __init__(self, job, run):
        self.job = job
        self._run = run
        self.events = json.loads(run.events())

    def report(self, *, cancel=None):
        """Every operation's report, the turned body against its profile, the volume left and, with a target part,
        the stock against it."""
        return json.loads(self._run.report(cancel))

    def turned_stock(self):
        """The turned body as if nothing had been milled (a lathe's ``stock()``), for
        ``TurnStockSpec.from_turned``."""
        return json.loads(self._run.turned())

    def ray(self, axis, at):
        """((possible spans), (certain spans)) of material along the milled stock's ray through a point: ``axis``
        "x", "y" or "z", ``at`` the point's next two coordinates in turn (y and z, z and x, x and y)."""
        possible, certain = self._run.ray("xyz".index(axis), [float(v) for v in at])
        return tuple(tuple(s) for s in possible), tuple(tuple(s) for s in certain)

    def post(self, machine, *, cancel=None):
        """The program for ``machine`` (:class:`MillTurnMachine`), read back by its decoder, compared with the plan
        and run again; raises ValueError where the program would not do what was planned."""
        return post_mill_turn(self, machine, cancel=cancel)


# Posting.


@dataclass(frozen=True, kw_only=True)
class MillTurnMachine:
    """What a mill-turn post writes for: the lathe's axes and its control's format. ``decimals`` are those of a
    length word, ``angle_decimals`` of a C word. ``tolerance_mm`` is how far a posted position may be from the
    planned one. A dialect subclass adds the words its control or builder declares and names its post and decoder."""

    name: str
    axes: LatheAxes
    decimals: int
    angle_decimals: int
    tolerance_mm: float
    max_spindle_rpm: float
    max_live_rpm: float
    output_units: str = "mm"
    x_diameter: bool = True
    # Arcs whose centre and end no words of this many decimals hold together are written as lines within tolerance_mm.
    lower_arcs: bool = False
    # Fine boring with a live tool: the angle word that stops its spindle, and where the bar's edge points then, in
    # degrees in the operation's own plane (on the diameter 90 is along the spindle). A premise of how the bar is set.
    live_orient: tuple | None = None

    post = None
    decoder = None
    # The control changes between the spindle and the C axis by itself, with no word for it.
    silent_spindle_mode = False

    def __post_init__(self):
        if self.output_units not in ("mm", "inch"):
            raise ValueError('output_units is "mm" or "inch"')
        if not (0 < self.tolerance_mm <= 0.1):
            raise ValueError("tolerance_mm must be above 0, at most 0.1")
        if not (1 <= self.decimals <= 6 and 1 <= self.angle_decimals <= 6):
            raise ValueError("decimals and angle_decimals are 1 to 6")
        if self.live_orient is not None:
            word, edge = self.live_orient
            if not (0 <= word < 360 and abs(edge) <= 360 and round(word, 2) == word):
                raise ValueError("live_orient is (angle word 0 to 360 with two decimals at most, edge direction)")

    @property
    def unit(self):
        return 25.4 if self.output_units == "inch" else 1.0


def _number(value, decimals, point=False):
    if not math.isfinite(value) or abs(value) > 1e7:
        raise ValueError("a posted number must be finite")
    text = f"{value:.{decimals}f}".rstrip("0").rstrip(".")
    if text in ("", "-0"):
        text = "0"
    return text + "." if point and "." not in text else text


def _turned_by(point, angle):
    s, c = math.sin(angle), math.cos(angle)
    return (point[0] * c - point[1] * s, point[0] * s + point[1] * c, point[2])


_PLANES = {"xy": (0, 1, 2), "xz": (2, 0, 1), "yz": (1, 2, 0)}
_CENTRE = "IJK"


def _on_curve(curve, t):
    """The point of a line or arc at share ``t`` of it."""
    a, b = curve["start"], curve["end"]
    if curve["kind"] == "line":
        return tuple(p + t * (q - p) for p, q in zip(a, b))
    u, v, w = _PLANES[curve["plane"]]
    c = curve["center"]
    r = math.hypot(a[u] - c[u], a[v] - c[v])
    angle = math.atan2(a[v] - c[v], a[u] - c[u]) + t * curve["sweep_rad"]
    p = [0.0] * 3
    p[u], p[v] = c[u] + r * math.cos(angle), c[v] + r * math.sin(angle)
    p[w] = a[w] + t * (b[w] - a[w])
    return tuple(p)


class MillTurnPost:
    """Writes a planned mill-turn program. A dialect subclasses it with its control's words; ``write(event)`` returns
    the blocks of one event, in order. State is what the blocks written so far leave the control in."""

    # The words both kinds of work share; a dialect replaces what differs.
    feed_per_minute = "G94"
    feed_per_rev = "G95"
    # Feed as the reciprocal of a block's time in minutes; None where the control has none.
    inverse_time = "G93"
    thread_code, thread_word = "G33", "K"
    # On a tapered thread the lead word is the lead along the path, or along the longer axis.
    thread_lead_along_path = True
    # How far an arc's start and end radius may differ in the control's own check.
    arc_radius_tolerance_mm = 0.0
    arc_relative_tolerance = 0.0
    planes = {"xy": "G17", "xz": "G18", "yz": "G19"}
    # Every dimensional word carries a decimal point.
    decimal_point = False

    def __init__(self, machine, plan):
        self.machine = machine
        self.plan = plan
        self.words = {}  # the last word written for each axis: an axis that stays is not written again
        self.at = [0.0, 0.0, 0.0]  # where those words put the tip (X a radius)
        self.feed_mode = None
        self.feed = None
        self.per_rev = None
        self.plane = None
        self.mode = "turning"
        self.interpolation = dict(mode="joints")
        self.rpm = 0.0
        self.live = dict(rpm=0.0, direction="cw", tapping=False)
        self.pending = []
        self.tap_return = False
        # X words are radii for now, whatever the machine's (a polar mode).
        self.x_radius = False
        # C where the last block left it (radians).
        self.c = 0.0

    # Numbers.

    def length(self, value):
        return _number(value / self.machine.unit, self.machine.decimals, self.decimal_point)

    def axis_words(self, target, c=None):
        """The words that take the axes to ``target`` (X a radius) and ``c`` (radians): only those that change."""
        out = []
        for i, (address, value) in enumerate(zip("XYZ", target)):
            share = 2 if i == 0 and self.machine.x_diameter and not self.x_radius else 1
            text = self.length(value * share)
            self.at[i] = float(text) * self.machine.unit / share
            out += self._changed(address, text)
        if c is not None:
            out += self._changed("C", _number(math.degrees(c), self.machine.angle_decimals, self.decimal_point))
        return out

    def _changed(self, address, text):
        if self.words.get(address) == text:
            return []
        self.words[address] = text
        return [address + text]

    def settled(self, target, c=None):
        """Take ``target`` as where the axes are without writing it (a tool change leaves them there)."""
        self.axis_words(target, c)

    def set_feed_mode(self, code):
        """The block that changes the feed mode, when it changes."""
        if self.feed_mode == code:
            return []
        self.feed_mode, self.feed = code, None
        return [code]

    def feed_word(self, value, *, always=False):
        text = _number(value / self.machine.unit, max(self.machine.decimals, 3), self.decimal_point)
        if float(text) <= 0:
            raise ValueError(f"feed {value} is written as zero at {self.machine.decimals} decimals")
        if self.feed == text and not always:
            return []
        self.feed = text
        return ["F" + text]

    def select_plane(self, plane):
        if self.plane == plane:
            return []
        self.plane = plane
        return [self.planes[plane]]

    # Events. Each returns blocks.

    def write(self, event):
        kind = event["kind"]
        if kind == "program":
            inner = event["event"]
            name = inner["kind"]
            if name == "motion":
                return self.turning_move(inner["motion"])
            handler = getattr(self, "on_" + name, None)
            if handler is None:
                raise ValueError(f"this post writes no {name} event")
            blocks = handler(inner)
            return blocks + self.place(inner["position_after_mm"]) if name == "tool_change" else blocks
        if kind == "travel":
            return self.turning_move(event["motion"])
        if kind == "block":
            return self.block(event["block"])
        return getattr(self, "on_" + kind)(event)

    def begin(self):
        raise NotImplementedError

    def finish(self):
        raise NotImplementedError

    def on_work_offset(self, event):
        return [f"G{53 + event['number']}"] if event["number"] <= 6 else [f"G59.{event['number'] - 6}"]

    def on_tool_change(self, event):
        raise NotImplementedError

    def place(self, position):
        """The first move after a tool change: the new tool's offsets are its own, so its tip is not where the last
        words put the one before, and every axis is said again."""
        for address in "XZ" if self.machine.axes.y_travel_mm is None else "XYZ":
            self.words.pop(address, None)
        return ["G0 " + " ".join(self.axis_words(position))]

    def oriented(self, event):
        """The angle word that stops the live spindle with the bar's edge where the operation has it."""
        if self.machine.live_orient is None:
            raise ValueError(
                "fine boring stops the live spindle at an angle: declare live_orient, the angle word and where the "
                "bar's edge points then"
            )
        word, edge = self.machine.live_orient
        if _degrees_apart(edge, event["edge_angle_deg"]) > 1e-6:
            raise ValueError(
                f"the operation's edge_angle_deg {event['edge_angle_deg']} is not where this machine's live_orient "
                f"points the edge ({edge})"
            )
        return word

    def on_spindle(self, event):
        self.rpm = event["rpm"]
        if self.rpm == 0:
            return ["M5"]
        self._speed(self.rpm, self.machine.max_spindle_rpm, "spindle")
        return [f"G97 S{_number(self.rpm, 3)} {'M3' if event['direction'] == 'cw' else 'M4'}"]

    def _speed(self, rpm, limit, what):
        if rpm > limit:
            raise ValueError(f"{what} speed {rpm} rpm is above the machine's maximum {limit} rpm")

    def on_coolant(self, event):
        return [{"off": "M9", "flood": "M8", "mist": "M7"}[event["mode"]]]

    def on_stop(self, event):
        return ["M1" if event["optional"] else "M0"]

    def on_dwell(self, event):
        return ["G4 P" + _number(event["seconds"], 3, True)]

    def on_feed_per_rev(self, event):
        value = event["mm_rev"]
        self.per_rev = value or None
        if not value:
            return self.set_feed_mode(self.feed_per_minute)
        self.set_feed_mode(self.feed_per_rev)
        return [" ".join([self.feed_per_rev, *self._per_rev_word()])]

    def on_cutter_compensation(self, event):
        # With the straight move that follows; the tool's offset holds the nose radius (its wear) and tip direction.
        self.pending = [{"off": "G40", "left": "G41", "right": "G42"}[event["side"]]]
        return []

    def _carried(self):
        out, self.pending = self.pending, []
        return out

    def turning_move(self, motion):
        curve, kind = motion["curve"], motion["kind"]
        end = curve["end"]
        if kind == "thread":
            start = curve["start"]
            dx, dz = abs(end[0] - start[0]), abs(end[2] - start[2])
            lead = motion["feed_mm_min"] / self.rpm
            if not self.thread_lead_along_path:
                lead *= max(dx, dz) / math.hypot(dx, dz)
            word = self.thread_word + _number(lead / self.machine.unit, self.machine.decimals + 2, self.decimal_point)
            return self.thread(self.axis_words((end[0], 0, end[2])), word)
        blocks = []
        if motion["feed_mm_min"] is not None and self.per_rev is None:
            blocks += self.set_feed_mode(self.feed_per_minute)
        if curve["kind"] == "line":
            words = self.axis_words((end[0], 0, end[2]))
            if not words and not self.pending:
                return blocks
            code = "G0" if motion["feed_mm_min"] is None else "G1"
            return [*blocks, " ".join([code, *self._carried(), *words, *self._turning_feed(motion)])]
        return blocks + self.arc(curve, self._turning_feed(motion), self.tolerance(self.plan.job.turning.tolerance_mm))

    def tolerance(self, asked):
        return min(self.machine.tolerance_mm, asked)

    def thread(self, words, lead):
        return [" ".join([self.thread_code, *words, lead])]

    def _turning_feed(self, motion):
        if motion["feed_mm_min"] is None:
            return []
        if self.per_rev is None:
            return self.feed_word(motion["feed_mm_min"])
        # Said with its mode, and again where another word has used F since.
        return [] if self.feed is not None else self._per_rev_word()

    def _per_rev_word(self):
        # A feed per revolution is small: two decimals more than a length.
        self.feed = _number(self.per_rev / self.machine.unit, self.machine.decimals + 2, self.decimal_point)
        return ["F" + self.feed]

    def arc(self, curve, feed, tolerance):
        """A circular block with incremental centre words, or lines within the tolerance where no words hold it."""
        u, v, _ = _PLANES[curve["plane"]]
        if self.pending:
            raise ValueError("cutter compensation turns on and off over a straight move")
        try:
            end, offsets = native.round_circular_words(
                json.dumps(dict(curve, center=list(curve["center"]))),
                tuple(self.at),
                self.machine.unit,
                self.machine.decimals,
                self.machine.tolerance_mm,
                tolerance,
                self.arc_radius_tolerance_mm,
                self.arc_relative_tolerance,
                math.tau,
            )
        except ValueError as error:
            if not self.machine.lower_arcs:
                raise ValueError(
                    f"{error}. Give MillTurnMachine(lower_arcs=True) to write such an arc as lines within tolerance_mm"
                ) from error
            return self.arc_as_lines(curve, feed, tolerance)
        blocks = self.select_plane(curve["plane"])
        # Both of the plane's words, changed or not: a full circle ends where it starts.
        for i in (u, v):
            self.words.pop("XYZ"[i], None)
        words = self.axis_words(end)
        centre = [_CENTRE[i] + self.length(offsets[i]) for i in (u, v)]
        return [*blocks, " ".join(["G3" if curve["sweep_rad"] > 0 else "G2", *words, *centre, *feed])]

    def arc_as_lines(self, curve, feed, tolerance):
        u, v, _ = _PLANES[curve["plane"]]
        r = math.hypot(curve["start"][u] - curve["center"][u], curve["start"][v] - curve["center"][v])
        n = max(1, math.ceil(abs(curve["sweep_rad"]) * math.sqrt(r / (4 * tolerance))))
        blocks = []
        for k in range(1, n + 1):
            p = _on_curve(curve, k / n)
            words = self.axis_words(p)
            if words:
                blocks.append(" ".join(["G1", *words, *feed]))
                feed = []
        if feed:
            # Nothing was long enough to be written: the feed is still to be said.
            self.feed = None
        return blocks

    # Mill-turn events.

    def on_spindle_mode(self, event):
        self.mode = event["mode"]
        self.words.pop("C", None)
        self.per_rev = None
        return self.spindle_mode(event["mode"])

    def spindle_mode(self, mode):
        raise NotImplementedError

    def on_live_spindle(self, event):
        self.live = dict(rpm=event["rpm"], direction=event["direction"], tapping=event.get("tapping", False))
        self._speed(event["rpm"], self.machine.max_live_rpm, "live spindle")
        return self.live_spindle(self.live)

    def live_spindle(self, live):
        raise NotImplementedError

    def on_clamp(self, event):
        return [self.clamp_code(event["on"])]

    def clamp_code(self, on):
        raise NotImplementedError

    def on_interpolation(self, event):
        before, self.interpolation = self.interpolation, event["interpolation"]
        return self.interpolate(before, self.interpolation)

    def interpolate(self, before, after):
        raise ValueError(f"this control has no {after['mode']} mode; run the operation with the joints path")

    def block(self, block):
        self.c = block["c_rad"][1]
        if block["kind"] == "tap":
            if self.tap_return:
                # The cycle comes back by itself.
                self.tap_return = False
                return []
            self.tap_return = True
            return self.tap(block)
        mode = self.interpolation["mode"]
        if mode == "polar":
            return self.polar_block(block)
        if mode == "cylindrical":
            return self.cylindrical_block(block)
        curve, (c0, c1) = block["curve"], block["c_rad"]
        end = curve["end"]
        if block["feed_mm_min"] is None and block["kind"] in ("rapid", "shift"):
            words = self.axis_words(end, c1)
            return ["G0 " + " ".join(words)] if words else []
        if abs(c1 - c0) <= 1e-9:
            blocks = self.set_feed_mode(self.feed_per_minute)
            if curve["kind"] != "line":
                return blocks + self.arc(curve, self.feed_word(block["feed_mm_min"]), self.machine.tolerance_mm)
            # The feed is said with the words: a move too short to have any leaves it to the next (#746).
            words = self.axis_words(end)
            return [*blocks, " ".join(["G1", *words, *self.feed_word(block["feed_mm_min"])])] if words else blocks
        return self.turning_block(block)

    def turning_block(self, block):
        """X, Y, Z and C together, or C alone, in the time the block has: inverse time says exactly that."""
        if self.inverse_time is None:
            if _only_c(block):
                return ["G0 " + " ".join(self.axis_words(block["curve"]["end"], block["c_rad"][1]))]
            raise ValueError(
                f"{block['operation']}: C and another axis move together at a feed, and this control has no word for "
                "the time of such a block: run the operation in the control's polar or cylindrical mode, or indexed. "
                "(Holes, and straight cuts to, from or through the spindle's centre, move C by itself and run with "
                "the joints path: give them an operation of their own.)"
            )
        blocks = self.set_feed_mode(self.inverse_time)
        words = self.axis_words(block["curve"]["end"], block["c_rad"][1])
        if not words:
            return blocks
        text = _number(60 / block["seconds"], 4, self.decimal_point)
        if float(text) <= 0:
            raise ValueError(f"{block['operation']}: a block of {block['seconds']:.0f} s has no inverse time word")
        self.feed = None
        return [*blocks, " ".join(["G1", *words, "F" + text])]

    def polar_block(self, block):
        raise NotImplementedError

    def cylindrical_block(self, block):
        raise NotImplementedError

    def tap(self, block):
        raise ValueError(f"{block['operation']}: this post writes no tapping with a live tool")

    def tap_pitch(self, block):
        return block["feed_mm_min"] / self.live["rpm"]


def _only_c(block):
    """Whether C turns by itself at its full speed: the work under a tool that stands on the spindle's axis (#746)."""
    curve = block["curve"]
    return block["feed_mm_min"] is None and tuple(curve["start"]) == tuple(curve["end"])


def _degrees_apart(a, b):
    return abs((a - b + 180) % 360 - 180)


_WORD = re.compile(r"([A-Z$])([-+]?(?:\d+\.?\d*|\.\d+))")


class MillTurnDecoder:
    """Reads a posted mill-turn program back with its own state and arithmetic; it is told nothing of the plan.

    ``read(line)`` returns what the block does as plain dicts: ``dict(do="move", ...)`` with where the axes start and
    end (X a radius, C in radians), or a change of state. A word it does not know raises ValueError. A dialect
    subclasses it with its control's words in :meth:`control`."""

    feed_per_minute = "G94"
    feed_per_rev = "G95"
    inverse_time = "G93"
    thread_code, thread_word = "G33", "K"
    thread_lead_along_path = True
    planes = {"G17": "xy", "G18": "xz", "G19": "yz"}
    # Codes that only restate what the decoder holds anyway.
    ignored = frozenset()
    rapid_one_axis = False

    def __init__(self, machine, start):
        self.machine = machine
        self.unit = None
        self.at = [float(v) for v in start]
        self.c = None
        self.plane = None
        self.feed_mode = None
        self.feed = None
        self.rpm = 0.0
        self.css = None
        self.css_limit = None
        self.live = None
        self.c_axis = False
        self.interpolation = dict(mode="joints")
        self.compensation = "off"
        self.ended = False
        self.x_radius = False
        # The axes whose place a tool change has made unknown, until a word says it.
        self.unplaced = set()

    @staticmethod
    def split(line):
        text = re.sub(r"\([^)]*\)|;.*$", "", line).strip()
        packed = text.replace(" ", "")
        words = _WORD.findall(packed)
        if "".join(a + b for a, b in words) != packed:
            raise ValueError(f"not a block this decoder reads: {line!r}")
        codes, values = [], {}
        for address, number in words:
            if address in "GM":
                value = float(number)
                codes.append(address + (str(int(value)) if value == int(value) else number.lstrip("0")))
            elif address in values:
                raise ValueError(f"{address} twice in {line!r}")
            else:
                values[address] = float(number)
        return codes, values

    def read(self, line):
        codes, values = self.split(line)
        if not codes and not values:
            return []
        if self.ended:
            raise ValueError(f"a block after the program's end: {line!r}")
        actions = self.control(codes, values)
        if actions is None:
            actions = self.common(codes, values, line)
        if codes or values:
            raise ValueError(f"words without a meaning here: {' '.join([*codes, *values])} in {line!r}")
        if any(a["do"] == "tool" for a in actions):
            self.unplaced = set("XZ" if self.machine.axes.y_travel_mm is None else "XYZ")
        return actions

    def control(self, codes, values):
        """The control's own block, its words taken out of ``codes`` and ``values``; None when it is a common one."""
        return None

    def take(self, codes, *names):
        for name in names:
            if name in codes:
                codes.remove(name)
                return name
        return None

    def common(self, codes, values, line):
        actions = []
        for code in [c for c in codes if c in self.ignored]:
            codes.remove(code)
        units = self.take(codes, "G20", "G21")
        if units:
            self.unit = 25.4 if units == "G20" else 1.0
            if self.unit != self.machine.unit:
                raise ValueError("the program's units are not the machine's")
        while plane := self.take(codes, *self.planes):
            self.plane = self.planes[plane]
        carried = self.take(codes, "G40", "G41", "G42")
        if carried:
            side = {"G40": "off", "G41": "left", "G42": "right"}[carried]
            if side != self.compensation:
                actions.append(dict(do="compensation", side=side))
            self.compensation = side
        mode = self.take(codes, *[c for c in (self.feed_per_minute, self.feed_per_rev, self.inverse_time) if c])
        if mode and mode != self.feed_mode:
            self.feed_mode, self.feed = mode, None
        actions += self.spindle(codes, values, mode)
        for code, name in (("M9", "off"), ("M8", "flood"), ("M7", "mist")):
            if self.take(codes, code):
                actions.append(dict(do="coolant", mode=name))
        for code, optional in (("M0", False), ("M1", True)):
            if self.take(codes, code):
                actions.append(dict(do="stop", optional=optional))
        if self.take(codes, "G4"):
            actions.append(dict(do="dwell", seconds=values.pop("P")))
        for code in [c for c in codes if re.fullmatch(r"G5[4-9](\.[1-3])?", c)]:
            codes.remove(code)
            number = int(code[1:3]) - 53 + (int(code[4:]) if "." in code else 0)
            actions.append(dict(do="work_offset", number=number))
        if self.take(codes, "M2", "M30"):
            self.ended = True
            actions.append(dict(do="end"))
        motion = self.take(codes, "G0", "G1", "G2", "G3", self.thread_code)
        if motion:
            actions.append(self.move(motion, values, line))
        elif mode == self.feed_per_rev and "F" in values:
            self.feed = values.pop("F") * self.machine.unit
        return actions

    def spindle(self, codes, values, mode):
        """The main spindle's words: G97 S M3, G96 with its limit, M5."""
        surface = self.take(codes, "G96")
        rpm_mode = self.take(codes, "G97")
        on = self.take(codes, "M3", "M4")
        if surface:
            speed, limit = values.pop("S"), values.pop("D", self.css_limit)
            if limit is None or not on:
                raise ValueError("constant surface speed needs its rpm limit and the spindle's direction")
            self.css, self.rpm = speed * (0.3048 if self.machine.output_units == "inch" else 1), limit
            return [dict(do="css", m_min=self.css, max_rpm=limit, direction="cw" if on == "M3" else "ccw")]
        if on:
            if self.c_axis:
                raise ValueError("the main spindle is started while it is the C axis")
            if "S" not in values:
                raise ValueError("the spindle is started without a speed")
            if self.css is not None and not rpm_mode:
                raise ValueError("S is read as a surface speed: G97 is missing")
            self.css, self.rpm = None, values.pop("S")
            return [dict(do="spindle", rpm=self.rpm, direction="cw" if on == "M3" else "ccw")]
        if self.take(codes, "M5"):
            self.rpm, self.css = 0.0, None
            return [dict(do="spindle", rpm=0.0, direction=None)]
        return []

    # Motion.

    def targets(self, values):
        """Where a block's words take X (radius), Y, Z and C, under the interpolation in force."""
        end = list(self.at)
        for i, address in enumerate("XYZ"):
            if address in values:
                scale = 0.5 if i == 0 and self.machine.x_diameter and not self.x_radius else 1.0
                end[i] = values.pop(address) * self.machine.unit * scale
                self.unplaced.discard(address)
        c = self.c
        if "C" in values:
            if not self.c_axis:
                raise ValueError("a C word while the spindle is not the C axis")
            c = math.radians(values.pop("C"))
        return end, c

    def move(self, motion, values, line):
        start, c0 = tuple(self.at), self.c
        # A new tool's first move may start anywhere its offsets put it; the change position is safe all round.
        placing = bool(self.unplaced)
        end, c1 = self.targets(values)
        if self.unplaced:
            raise ValueError(f"the new tool's {', '.join(sorted(self.unplaced))} is not said before it moves: {line!r}")
        out = dict(do="move", start=start, end=tuple(end), c=(c0, c1), interpolation=dict(self.interpolation))
        if c1 is not None and c0 is None and any(a != b for a, b in zip(start, end)):
            raise ValueError(f"C is not positioned yet, and the block moves another axis with it: {line!r}")
        moved = sum(a != b for a, b in zip(start, end)) + (c1 != c0)
        if motion == "G0":
            if self.rapid_one_axis and moved > 1 and not placing:
                raise ValueError(f"G0 runs each axis at its own rate, and this one moves {moved}: {line!r}")
            out.update(role="rapid", curve=dict(kind="line", start=start, end=tuple(end)))
        elif motion == self.thread_code:
            lead = values.pop(self.thread_word) * self.machine.unit
            if self.thread_word == "F":
                self.feed = lead
            dx, dz = abs(end[0] - start[0]), abs(end[2] - start[2])
            if not self.thread_lead_along_path:
                lead *= math.hypot(dx, dz) / max(dx, dz)
            out.update(role="thread", lead=lead, curve=dict(kind="line", start=start, end=tuple(end)))
        else:
            if motion == "G1":
                out["curve"] = dict(kind="line", start=start, end=tuple(end))
            else:
                out["curve"] = self.circle(motion, start, end, values)
            out.update(role="feed", **self.timed(out, values, line))
        self.at, self.c = list(end), c1
        return out

    def circle(self, motion, start, end, values):
        u, v, w = _PLANES[self.plane]
        centre = list(start)
        for i in (u, v):
            centre[i] += values.pop(_CENTRE[i], 0.0) * self.machine.unit
        a0 = math.atan2(start[v] - centre[v], start[u] - centre[u])
        a1 = math.atan2(end[v] - centre[v], end[u] - centre[u])
        sweep = (a1 - a0) % math.tau if motion == "G3" else -((a0 - a1) % math.tau)
        if abs(sweep) < 1e-9:
            sweep = math.tau if motion == "G3" else -math.tau
        kind = "arc" if start[w] == end[w] else "helix"
        return dict(kind=kind, start=start, end=tuple(end), center=tuple(centre), plane=self.plane, sweep_rad=sweep)

    def path_length(self, move):
        """The length a feed in millimetres a minute is counted along."""
        curve = move["curve"]
        a, b = curve["start"], curve["end"]
        if curve["kind"] == "line":
            return math.dist(a, b)
        u, v, w = _PLANES[curve["plane"]]
        r = math.hypot(a[u] - curve["center"][u], a[v] - curve["center"][v])
        return math.hypot(r * curve["sweep_rad"], b[w] - a[w])

    def timed(self, move, values, line):
        word = values.pop("F", None)
        if self.feed_mode is not None and self.feed_mode == self.inverse_time:
            if word is None or word <= 0:
                raise ValueError(f"an inverse time block without its F: {line!r}")
            return dict(seconds=60 / word)
        if word is not None:
            self.feed = word * self.machine.unit
        if self.feed is None or self.feed <= 0:
            raise ValueError(f"a feed move without a feed: {line!r}")
        if self.feed_mode == self.feed_per_rev:
            return dict(mm_rev=self.feed)
        if move["c"][0] != move["c"][1] and move["interpolation"]["mode"] == "joints":
            return dict(seconds=self.feed_with_c(move, line))
        return dict(mm_min=self.feed, seconds=self.path_length(move) / self.feed * 60)

    def orient(self, word):
        """The live spindle stopped at an angle word: where the bar's edge points then, as the machine declares."""
        if self.live is None or not self.live["rpm"]:
            raise ValueError("the live spindle is oriented before it has run")
        if self.machine.live_orient is None or word != self.machine.live_orient[0]:
            raise ValueError(f"the live spindle is stopped at {word}, and the machine does not say where its edge is")
        self.live = dict(self.live, rpm=0.0)
        return [dict(do="orient", edge_deg=self.machine.live_orient[1])]

    def feed_with_c(self, move, line):
        raise ValueError(f"C moves at a feed per minute, which this decoder gives no time to: {line!r}")


@dataclass(frozen=True)
class PostedMillTurn:
    """A posted program: its text, what the decoder read (as events), the run of those events and the furthest any
    posted end of a move was from its plan. ``machine_checked``: whether that run was made on a declared machine
    (``MillTurnJob.crash_model``)."""

    text: str
    events: list
    run: MillTurnPlan
    furthest_mm: float = field(default=0.0)

    @property
    def machine_checked(self):
        return self.run.job.crash_model is not None

    def export(self, path, *, accept=()):
        """Write the program to a file that does not exist yet. Without a declared machine nothing has shown the
        turret's other tools, the jaws or the tailstock clear, so the file is refused unless ``accept`` names
        ``"unchecked_machine"``, as every other export does."""
        accept = {accept} if isinstance(accept, str) else set(accept)
        if unknown := accept - {"unchecked_machine"}:
            raise ValueError(f"nothing here to accept: {', '.join(sorted(unknown))}")
        if not self.machine_checked and "unchecked_machine" not in accept:
            raise ValueError(
                "no machine model: the turret with its other tools, the jaws and the tailstock were not checked. Give "
                'MillTurnJob(crash_model=CrashModel(...)), or export with accept={"unchecked_machine"}'
            )
        path = Path(path)
        with path.open("x", encoding="ascii", newline="\n") as file:
            file.write(self.text)
        return path


def _angle_apart(a, b):
    return abs((a - b + math.pi) % math.tau - math.pi)


class _Match:
    """Holds the decoded actions of each event to the plan's event, and makes the event the program really is."""

    def __init__(self, plan, machine):
        self.job = plan.job
        self.machine = machine
        self.kinematics = {s: machine.axes.kinematics(s) for s in ("radial", "axial")}
        self.stations = {t.tool.id: t.station for t in plan.job.live_tools}
        self.next_id = 1
        self.furthest = 0.0
        # The plan's state the reading of later events needs.
        self.polar_turn = 0.0
        self.rpm = 0.0
        self.per_rev = None
        self.live = None
        self.side = None
        # Where the decoder has the tool.
        self.at = (0.0, 0.0, 0.0)

    def near(self, a, b, what, tolerance):
        off = math.dist(a, b)
        if off > tolerance:
            raise ValueError(
                f"{what}: the program puts the tool at {_place(a)}, {off:.4f} mm from the planned {_place(b)}"
            )
        self.furthest = max(self.furthest, off)

    def event(self, event, actions):
        kind = event["kind"]
        if kind == "program" and event["event"]["kind"] == "motion":
            return self.turning(event["event"]["motion"], actions)
        if kind == "block":
            return self.block(event["block"], actions)
        if kind == "travel":
            return [
                dict(kind="travel", motion=made["event"]["motion"]) for made in self.turning(event["motion"], actions)
            ]
        inner = event["event"] if kind == "program" else event
        return self.state(event, inner, actions)

    def state(self, event, inner, actions):
        """An event that moves nothing: the one action it stands for, value for value."""
        kind = inner["kind"]

        def same(a, b, share=1e-3):
            return abs(a - b) <= share * max(1.0, abs(b))

        def one(do):
            found = [a for a in actions if a["do"] == do]
            if len(found) != 1 or len(actions) != 1:
                raise ValueError(f"the program does not say {kind} here: it says {[a['do'] for a in actions]}")
            return found[0]

        if kind == "feed_per_rev":
            # The mode and its feed show on the moves that use them.
            if actions:
                raise ValueError("a feed mode block does something else besides")
            return [event]
        if kind == "cutter_compensation":
            # Written with the move that follows, and read there.
            self.side = inner["side"]
            return []
        if kind in ("work_offset", "coolant", "stop"):
            a = one(kind)
            ok = all(a[k] == inner[k] for k in a if k != "do")
        elif kind == "dwell":
            ok = same(one("dwell")["seconds"], inner["seconds"])
        elif kind == "tool_change":
            if [a["do"] for a in actions] != ["tool", "move"] or actions[1]["role"] != "rapid":
                raise ValueError(
                    "a tool change is the new tool and then where it goes, by rapid: the program says "
                    f"{[a['do'] for a in actions]}"
                )
            a, placed = actions
            ok = (a["number"], a["offset"]) == (inner["number"], inner["length_register"])
            self.near(placed["end"], inner["position_after_mm"], "the tool change", self.machine.tolerance_mm)
            # The tool stands where the words before parked it, to their rounding.
            event = dict(event, event=dict(inner, position_after_mm=list(self.at)))
        elif kind == "spindle":
            a = one("spindle")
            ok = same(a["rpm"], inner["rpm"]) and (a["rpm"] == 0 or a["direction"] == inner["direction"])
        elif kind == "spindle_orient":
            ok = _degrees_apart(one("orient")["edge_deg"], inner["edge_angle_deg"]) <= 1e-6
        elif kind == "surface_speed":
            a = one("css")
            ok = (
                same(a["m_min"], inner["m_min"])
                and same(a["max_rpm"], inner["max_rpm"])
                and a["direction"] == inner["direction"]
            )
        elif kind == "spindle_mode":
            if not actions and self.machine.silent_spindle_mode:
                return [event]
            ok = one("spindle_mode")["mode"] == inner["mode"]
        elif kind == "live_spindle":
            a = one("live")
            ok = same(a["rpm"], inner["rpm"]) and (a["rpm"] == 0 or a["direction"] in (None, inner["direction"]))
        elif kind == "clamp":
            ok = one("clamp")["on"] == inner["on"]
        elif kind == "interpolation":
            a, b = one("interpolation")["interpolation"], inner["interpolation"]
            ok = a["mode"] == b["mode"] and same(a.get("radius_mm", 0), b.get("radius_mm", 0), 1e-4)
        else:
            raise ValueError(f"no reading of a {kind} event")
        if not ok:
            raise ValueError(f"the program's {kind} is not the planned one: {actions} for {inner}")
        return [event]

    def curves(self, planned, moves, tolerance, what):
        """The decoded moves of one planned move against its curve: ends on it, in order, and no stretch farther."""
        if not moves:
            raise ValueError(f"{what}: the program does not make the move")
        if len(moves) == 1 and moves[0]["curve"]["kind"] == planned["kind"]:
            curve = moves[0]["curve"]
            self.near(curve["start"], planned["start"], what, tolerance)
            self.near(curve["end"], planned["end"], what, tolerance)
            if planned["kind"] != "line":
                if curve["plane"] != planned["plane"]:
                    raise ValueError(f"{what}: the arc is in another plane")
                if curve["sweep_rad"] * planned["sweep_rad"] < 0:
                    raise ValueError(f"{what}: the arc runs the other way round")
                for t in (0.25, 0.5, 0.75):
                    self.near(_on_curve(curve, t), _on_curve(planned, t), what, tolerance)
            return
        if planned["kind"] == "line":
            raise ValueError(f"{what}: the program makes {len(moves)} moves of one line")
        n = len(moves)
        for k, move in enumerate(moves):
            if move["curve"]["kind"] != "line":
                raise ValueError(f"{what}: the program mixes arcs and lines")
            for t in (0.0, 0.5, 1.0):
                self.near(_on_curve(move["curve"], t), _on_curve(planned, (k + t) / n), what, tolerance)

    def turning(self, motion, actions):
        what = f"{motion['operation']}, move {motion['id']}"
        sides = [a["side"] for a in actions if a["do"] == "compensation"]
        if sides != ([] if self.side is None else [self.side]):
            raise ValueError(f"{what}: the program's cutter compensation is {sides}, and {self.side} is planned")
        out = [dict(kind="program", event=dict(kind="cutter_compensation", side=s, plane="xz")) for s in sides]
        self.side = None
        moves = [a for a in actions if a["do"] == "move"]
        if len(moves) + len(sides) != len(actions):
            raise ValueError(f"{what}: the program does something else here: {actions}")
        if not moves and motion["curve"]["kind"] == "line":
            # An axis that only settles onto its rounded word needs no block.
            self.near(motion["curve"]["start"], motion["curve"]["end"], what, self.machine.tolerance_mm)
            return out
        self.curves(motion["curve"], moves, self.machine.tolerance_mm, what)
        for move in moves:
            role = "rapid" if motion["feed_mm_min"] is None else "thread" if motion["kind"] == "thread" else "feed"
            if move["role"] != role:
                raise ValueError(f"{what}: the program makes a {move['role']} move where a {role} move is planned")
            feed = motion["feed_mm_min"]
            if role == "thread":
                feed = move["lead"] * self.rpm
            elif role == "feed" and "mm_rev" in move:
                if self.per_rev is None or abs(move["mm_rev"] - self.per_rev) > 1e-3 * self.per_rev + 1e-6:
                    raise ValueError(f"{what}: the program feeds {move['mm_rev']} mm a revolution")
            elif role == "feed":
                if self.per_rev is not None or "mm_min" not in move:
                    raise ValueError(f"{what}: the program's feed is not per revolution as planned")
                feed = move["mm_min"]
            if role != "rapid" and abs(feed - motion["feed_mm_min"]) > 2e-3 * motion["feed_mm_min"] + 1e-3:
                raise ValueError(f"{what}: the program's feed is {feed:.3f} mm/min, not {motion['feed_mm_min']:.3f}")
            curve = move["curve"]
            decoded = dict(motion, id=self.number(), curve=_listed(curve), feed_mm_min=feed)
            out.append(dict(kind="program", event=dict(kind="motion", motion=decoded)))
        return out

    def follow(self, event):
        """What of the plan's own state the reading of later events needs."""
        if event["kind"] == "program":
            inner = event["event"]
            if inner["kind"] == "spindle":
                self.rpm = inner["rpm"]
            elif inner["kind"] == "surface_speed":
                self.rpm = inner["max_rpm"]
            elif inner["kind"] == "feed_per_rev":
                self.per_rev = inner["mm_rev"] or None
        elif event["kind"] == "spindle_mode":
            self.per_rev = None

    def number(self):
        k, self.next_id = self.next_id, self.next_id + 1
        return k

    def block(self, block, actions):
        what = f"{block['operation']}, block {block['id']}"
        station = self.stations[block["tool"]]
        if any(a["do"] != "move" for a in actions):
            raise ValueError(f"{what}: the program does something else here: {actions}")
        if not actions:
            start, end = block["curve"]["start"], block["curve"]["end"]
            self.near(start, end, what, self.machine.tolerance_mm)
            if _angle_apart(*block["c_rad"]) > 1e-4:
                raise ValueError(f"{what}: the program does not turn C to {math.degrees(block['c_rad'][1]):.4f}°")
            return []
        polar = actions[0]["interpolation"]["mode"] == "polar"
        self.curves(block["curve"], actions, self.machine.tolerance_mm, what)
        out = []
        for k, move in enumerate(actions):
            curve = move["curve"]
            if polar:
                # The words are the face's own coordinates; X and C follow from them.
                # (An arc may take C more than half round; lines of one arc never do.)
                tips = [curve["start"], curve["end"]]
                near = block["c_rad"] if len(actions) == 1 else (self.polar_turn, None)
                c = [self._under(tips[0], near[0])]
                c.append(self._under(tips[1], c[0] if near[1] is None else near[1]))
            else:
                c0, c1 = move["c"]
                c = [c1 if c0 is None else c0, c1]
                if c[1] is None:
                    raise ValueError(f"{what}: C was never positioned")
                tips = [
                    self.kinematics[station].pose(p, (math.degrees(a),), 0)[0]
                    for p, a in ((curve["start"], c[0]), (curve["end"], c[1]))
                ]
                turned = block["c_rad"][1] - block["c_rad"][0]
                if c0 is not None and abs((c[1] - c[0]) - turned) > 1e-3 and block["kind"] != "rapid":
                    raise ValueError(
                        f"{what}: the program turns C by {math.degrees(c[1] - c[0]):.4f}°, "
                        f"not {math.degrees(turned):.4f}°"
                    )
            if k + 1 == len(actions):
                # Where the tool is on the part is what counts; on the spindle's own axis C counts by itself.
                self.near(tips[1], block["tip_mm"][1], what, self.machine.tolerance_mm)
                if not polar and _angle_apart(c[1], block["c_rad"][1]) > 1e-3:
                    raise ValueError(
                        f"{what}: C ends at {math.degrees(c[1]):.4f}°, not {math.degrees(block['c_rad'][1]):.4f}°"
                    )
            role = "rapid" if block["feed_mm_min"] is None and block["kind"] in ("rapid", "shift") else "feed"
            if move["role"] == "rapid" and len(actions) == 1 and _only_c(block):
                # C alone at its full speed is a rapid too, whatever the plan calls it.
                role = "rapid"
            if block["kind"] == "tap":
                role = "tap"
            if move["role"] != role:
                raise ValueError(f"{what}: the program makes a {move['role']} move where a {role} move is planned")
            seconds = block["seconds"] / len(actions)
            if role == "tap":
                pitch = block["feed_mm_min"] / self.live["rpm"]
                if abs(move["pitch"] - pitch) > 1e-3 * pitch or move["direction"] != self.live["direction"]:
                    raise ValueError(f"{what}: the program taps {move['pitch']} mm a turn {move['direction']}")
            elif role == "feed":
                decoded = sum(a["seconds"] for a in actions)
                slack = 5e-3 * block["seconds"] + 1e-3
                if (polar or abs(block["c_rad"][1] - block["c_rad"][0]) <= 1e-9) and block["feed_mm_min"]:
                    # Timed by its length, which the rounding of both ends changes.
                    slack += 2 * self.machine.tolerance_mm / block["feed_mm_min"] * 60
                if len(actions) == 1 and abs(decoded - block["seconds"]) > slack:
                    raise ValueError(f"{what}: the program takes {decoded:.4f} s, not {block['seconds']:.4f} s")
                seconds = move["seconds"]
            decoded_block = dict(
                block,
                id=self.number(),
                curve=_listed(curve),
                c_rad=c,
                seconds=seconds,
                tip_mm=[list(p) for p in tips],
            )
            out.append(dict(kind="block", block=decoded_block))
        return out

    def _under(self, p, near):
        """The C that brings the face's point ``p`` under the tool, on the turn nearest ``near``."""
        sense = -1 if self.machine.axes.c.positive_about_z else 1
        c = sense * math.atan2(p[1], p[0])
        c += math.tau * round((near - c) / math.tau)
        self.polar_turn = c
        return c


def _place(p):
    return f"X {p[0]:.4f} (radius), Y {p[1]:.4f}, Z {p[2]:.4f}"


def _listed(curve):
    return {k: list(v) if isinstance(v, tuple) else v for k, v in curve.items()}


def post_mill_turn(plan, machine, *, cancel=None):
    """Write ``plan`` for ``machine``, read it back and run what was read.

    Three things must hold, or it raises ValueError and there is no program: every event's blocks, read by the
    dialect's decoder, are that event; every move ends where it was planned on the part, by the declared kinematics,
    within ``machine.tolerance_mm``; and the program as read runs through every check of the job (stock, chuck,
    travel, modes) from the start."""
    if machine.axes != plan.job.axes:
        raise ValueError("the machine's axes are not the ones the job was planned for")
    if type(machine).post is None or type(machine).decoder is None:
        raise ValueError("use a machine of a mill-turn dialect (examples/linuxcnc_millturn_post.py)")
    writer = type(machine).post(machine, plan)
    r, z = plan.job.initial_position_mm
    writer.settled((r, 0.0, z))
    decoder = type(machine).decoder(machine, (r, 0.0, z))
    match = _Match(plan, machine)
    text, events, queue = list(writer.begin()), [], []

    def read(lines, what):
        actions = []
        for line in lines:
            try:
                actions += decoder.read(line)
            except (KeyError, ValueError) as error:
                raise ValueError(f"{what}: {error}") from error
        return actions

    if read(text, "the program's start"):
        raise ValueError("the program's first blocks do more than set the control's modes")
    for event in plan.events:
        lines = writer.write(event)
        text += lines
        what = event["block"]["operation"] if event["kind"] == "block" else event["kind"]
        actions = read(lines, what)
        if event["kind"] == "live_spindle":
            match.live = event
        if event["kind"] == "block" and event["block"]["kind"] == "tap":
            # One cycle is both strokes: the second is what is left of the first's blocks.
            queue += actions
            actions, queue = queue[:1], queue[1:]
        elif queue:
            raise ValueError("a tapping cycle's return stroke is not in the plan")
        match.at = decoder.at
        events += match.event(event, actions)
        match.follow(event)
    last = writer.finish()
    text += last
    if [a["do"] for a in read(last, "the program's end")] != ["end"]:
        raise ValueError("the program does not end after its last operation")
    run = plan.job.replay(events, cancel=cancel)
    return PostedMillTurn("\n".join(text) + "\n", events, run, match.furthest)
