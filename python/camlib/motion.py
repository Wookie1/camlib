"""Controller-independent program authoring. mm, mm/min, radians, RPM.

Positive circular sweep is right-handed about +plane normal. In XZ the oriented
axes are Z,X about +Y. Geometry and state are checked by Engine.validate_program.
"""

from dataclasses import dataclass, asdict


@dataclass(frozen=True)
class Line:
    start: tuple
    end: tuple

    def to_dict(self):
        return {"kind": "line", "start": tuple(self.start), "end": tuple(self.end)}


@dataclass(frozen=True)
class Arc:
    start: tuple
    end: tuple
    center: tuple
    sweep_rad: float
    plane: str = "xy"

    def to_dict(self):
        return {
            "kind": "arc",
            "start": tuple(self.start),
            "end": tuple(self.end),
            "center": tuple(self.center),
            "sweep_rad": self.sweep_rad,
            "plane": self.plane,
        }


@dataclass(frozen=True)
class Helix(Arc):
    def to_dict(self):
        return {**super().to_dict(), "kind": "helix"}


@dataclass(frozen=True)
class AxisTurn:
    """The tool axis (tip toward spindle, in the program's coordinates) turns from ``start`` at a constant rate about the
    fixed unit vector ``about``, by ``angle_rad`` in all, while the tip runs a straight line."""

    start: tuple
    about: tuple
    angle_rad: float

    def to_dict(self):
        return {
            "law": "turn",
            "start": tuple(self.start),
            "about": tuple(self.about),
            "angle_rad": self.angle_rad,
        }


@dataclass(frozen=True)
class AxisJoints:
    """The rotary joints (radians, in the machine's declared order; two values, zero where there is no joint) move
    linearly from ``from_rad`` to ``to_rad``. ``tip_line=True``: the tip runs its straight line meanwhile (a controller
    in tool centre point mode). ``False``: the linear joints move linearly too, and the tip is on the line at its two
    ends only."""

    from_rad: tuple
    to_rad: tuple
    tip_line: bool

    def to_dict(self):
        return {
            "law": "tip_line" if self.tip_line else "joints",
            "from_rad": tuple(self.from_rad),
            "to_rad": tuple(self.to_rad),
        }


def axis_law(data):
    """The tool axis law of a motion's written form (None: fixed along the program's +Z)."""
    if data is None or data["law"] == "fixed":
        return None
    if data["law"] == "turn":
        return AxisTurn(tuple(data["start"]), tuple(data["about"]), data["angle_rad"])
    if data["law"] in ("tip_line", "joints"):
        return AxisJoints(tuple(data["from_rad"]), tuple(data["to_rad"]), data["law"] == "tip_line")
    raise ValueError(f"unknown tool axis law {data['law']!r}")


@dataclass(frozen=True)
class Motion:
    """Machining role and typed motion; all values are mm, mm/min, radians.

    ``kind='rapid'`` always requires whole-assembly stock clearance and removes
    no stock. Probing moves (``probe_position``, ``probe_measure``,
    ``probe_touch``, ``probe_return``) remove no stock either and belong to a
    :class:`Probe` cycle. A positive feed makes it a feed-controlled line traverse; None
    selects unprogrammed rapid speed. ``kind='shift'`` is a rapid line with the
    spindle stopped at its oriented angle (fine boring, after
    :class:`SpindleOrient`). ``kind='mark'`` is a beam tool's marking move
    (after :class:`BeamMark`): a line or XY arc at one height that removes no
    stock, over sheet that is still whole. ``kind='air'`` is a fed flat-cutter
    line or XY arc at constant Z: native and posted stock replay must prove
    that its entire sweep removes no new material before accepting it.
    Other roles require a positive feed.

    ``axis`` is what the tool's axis does during the move: None, along the program's +Z (every three-axis move), or
    :class:`AxisTurn` or :class:`AxisJoints`, over a straight tip line.
    """

    id: int
    operation: str
    tool: str
    curve: Line | Arc | Helix
    feed_mm_min: float | None = None
    kind: str = "cut"
    axis: AxisTurn | AxisJoints | None = None

    def to_dict(self):
        turning = {} if self.axis is None else {"axis": self.axis.to_dict()}
        return {
            "kind": "motion",
            "motion": {
                "id": self.id,
                "operation": self.operation,
                "tool": self.tool,
                "curve": self.curve.to_dict(),
                "feed_mm_min": self.feed_mm_min,
                "kind": self.kind,
                **turning,
            },
        }


@dataclass(frozen=True)
class ToolChange:
    tool: str
    number: int
    length_register: int
    position_after_mm: tuple

    def to_dict(self):
        return {"kind": "tool_change", **asdict(self)}


@dataclass(frozen=True)
class Spindle:
    rpm: float
    direction: str = "cw"

    def to_dict(self):
        return {"kind": "spindle", **asdict(self)}


@dataclass(frozen=True)
class Coolant:
    mode: str = "off"

    def to_dict(self):
        return {"kind": "coolant", **asdict(self)}


@dataclass(frozen=True)
class WorkOffset:
    number: int = 1

    def to_dict(self):
        return {"kind": "work_offset", **asdict(self)}


@dataclass(frozen=True)
class Stop:
    optional: bool = False

    def to_dict(self):
        return {"kind": "stop", **asdict(self)}


@dataclass(frozen=True)
class Dwell:
    """Pause in place (G4), e.g. at the full depth of a hole."""

    seconds: float

    def to_dict(self):
        return {"kind": "dwell", **asdict(self)}


@dataclass(frozen=True)
class SpindleOrient:
    """Stop the spindle at its oriented angle (M19), the boring bar's cutting
    edge pointing along ``edge_angle_deg`` (work XY, degrees from +X). Only
    ``kind='shift'`` moves follow until the spindle restarts."""

    edge_angle_deg: float

    def to_dict(self):
        return {"kind": "spindle_orient", "edge_angle_deg": self.edge_angle_deg}


@dataclass(frozen=True)
class Beam:
    """Plasma arc or laser beam on at ``power_percent`` (0: off)."""

    power_percent: float

    def to_dict(self):
        return {"kind": "beam", "power_percent": self.power_percent}


@dataclass(frozen=True)
class BeamMark:
    """Plasma arc or laser beam on in the machine's marking process at
    ``power_percent`` (laser power; a plasma torch marks at the current its
    controller's marking process sets): it marks the sheet surface and does
    not cut through. Only ``kind='mark'`` moves are fed while it is on;
    ``Beam(0)`` turns it off, and a cut needs the cutting beam fired again."""

    power_percent: float
    scribe_offset_mm: tuple[float, float] | None = None

    def to_dict(self):
        data = {"kind": "beam_mark", "power_percent": self.power_percent}
        if self.scribe_offset_mm is not None:
            data["scribe_offset_mm"] = list(self.scribe_offset_mm)
        return data


@dataclass(frozen=True)
class BeamStart:
    """Plasma arc or laser beam on at ``power_percent`` where the material is
    already open: beside the sheet's edge or over a kerf cut earlier (an edge
    start). There is nothing to pierce: the controller must fire without
    touching off the sheet and without a pierce height, where the beam
    stands. ``Beam(0)`` turns it off. A post writes it only where its
    controller documents such a start."""

    power_percent: float

    def to_dict(self):
        return {"kind": "beam_start", "power_percent": self.power_percent}


@dataclass(frozen=True)
class BeamPower:
    """The beam's power from the start of the next move on, without the
    machine stopping: a step of a laser's ramp at a corner, or 0 (dark) over
    the webs of a fly-cut sweep. The next event is that move, and it is fed.
    With the beam off only 0 is taken: the beam is armed dark, to come on at
    a move; ``Beam`` fires it at rest, and ``Beam(0)`` turns it off. A post
    writes it only where its controller documents a power change that moves on
    (``GCodeDialect.beam_power_moving``)."""

    power_percent: float

    def to_dict(self):
        return {"kind": "beam_power", "power_percent": self.power_percent}


@dataclass(frozen=True)
class HeightControl:
    """Torch height control on or off (while the beam is on)."""

    on: bool

    def to_dict(self):
        return {"kind": "height_control", "on": self.on}


@dataclass(frozen=True)
class SurfaceSpeed:
    """Spindle on at constant surface speed (lathe G96): ``m_min`` metres
    per minute at the tool's radius |x|, never above ``max_rpm`` (G50 or
    G96 D). A ``Spindle`` cancels it (G97)."""

    m_min: float
    max_rpm: float
    direction: str = "cw"

    def to_dict(self):
        return {"kind": "surface_speed", **asdict(self)}


@dataclass(frozen=True)
class FeedPerRev:
    """Feed moves that follow run at ``mm_rev`` per spindle revolution (G95);
    0 returns to feeds per minute (G94). Each such move's ``feed_mm_min`` is
    ``mm_rev`` x the highest spindle speed along it."""

    mm_rev: float

    def to_dict(self):
        return {"kind": "feed_per_rev", "mm_rev": self.mm_rev}


@dataclass(frozen=True)
class Cycle:
    """The next ``covers`` events (motions and a dwell) drill one hole exactly as
    the controller's canned cycle: drill (G81), dwell (G82), peck (G83),
    chip_break (G73), bore (G85), bore_dwell (G89), bore_stop (G86) or
    fine_bore (G76, shift ``shift_mm`` at the bottom), returning to
    ``initial_z_mm`` (G98), or R when ``return_to_r`` (G99). A post may write them as one cycle block or as the
    explicit moves."""

    cycle: str
    center_mm: tuple
    z_mm: float
    r_mm: float
    initial_z_mm: float
    feed_mm_min: float
    covers: int
    peck_mm: float | None = None
    dwell_s: float | None = None
    reentry_mm: float | None = None
    lift_mm: float | None = None
    shift_mm: float | None = None
    return_to_r: bool = False

    def to_dict(self):
        data = {"kind": "cycle", **asdict(self), "center_mm": tuple(self.center_mm)}
        for key in ("peck_mm", "dwell_s", "reentry_mm", "lift_mm", "shift_mm"):
            if data[key] is None:
                del data[key]
        if not self.return_to_r:
            del data["return_to_r"]
        return data


class _FrozenDict(dict):
    """A mapping that cannot change (copies and pickles as itself)."""

    def _refuse(self, *args, **kwargs):
        raise TypeError("probe cycle descriptions are immutable")

    __setitem__ = __delitem__ = clear = pop = popitem = setdefault = update = _refuse
    __ior__ = _refuse

    def __reduce__(self):
        return (_FrozenDict, (dict(self),))

    def __copy__(self):
        return self

    def __deepcopy__(self, memo):
        return self

    def __hash__(self):
        return hash(tuple(sorted(self.items())))


def _frozen(value):
    """A JSON-like value as nested tuples/mappings that cannot change."""
    if isinstance(value, dict) or hasattr(value, "items"):
        return _FrozenDict({k: _frozen(v) for k, v in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(_frozen(v) for v in value)
    return value


def _plain(value):
    if hasattr(value, "items"):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    return value


@dataclass(frozen=True)
class Probe:
    """The next ``covers`` motions are one probing cycle (``camlib.probe``
    in the engine): protected positioning (``probe_position``), guarded
    measuring moves split at ``search_mm`` before the expected contact
    (``probe_measure``, then ``probe_touch``) and the moves back
    (``probe_return``). ``cycle`` holds the feature, the stored ``result``
    (a premise for what follows), ``search_mm``, ``retract_z_mm`` and the
    feeds. A post writes the cycle as the controller's probing blocks; the
    decoder reads the moves back from them."""

    cycle: object
    covers: int

    def __post_init__(self):
        object.__setattr__(self, "cycle", _frozen(dict(self.cycle)))

    def to_dict(self):
        return {"kind": "probe", "cycle": _plain(self.cycle), "covers": self.covers}


@dataclass(frozen=True)
class RotaryClamp:
    """The brake of the rotary joint ``joint`` (its word: ``"A"``, ``"B"`` or ``"C"``) on or off, between moves: off
    before the joint turns to another setup, on again once it stands. Only where the machine's program works the brake
    (``RotaryJoint.clamp_codes``)."""

    joint: str
    on: bool

    def to_dict(self):
        return {"kind": "rotary_clamp", "joint": self.joint, "on": self.on}


@dataclass(frozen=True)
class CutterCompensation:
    """Cutter radius compensation: 'left' (G41), 'right' (G42) of the
    programmed path in the direction of travel, or 'off' (G40).

    Without ``amount_mm`` the path is the tool center and the controller
    adds only the D register's wear. With it (``ThermalCut(compensation=
    "control")``, turning on) the controller offsets the written path by
    the whole amount: the motions are still where the tool center runs, and
    the post writes them offset back by the amount to the other side."""

    side: str
    # The plane it works in: "xy" (mills) or "xz" (lathes, G18).
    plane: str = "xy"
    amount_mm: float | None = None
    max_wear_mm: float | None = None

    def to_dict(self):
        data = {"kind": "cutter_compensation", "side": self.side}
        if self.plane != "xy":
            data["plane"] = self.plane
        if self.amount_mm is not None:
            data["amount_mm"] = self.amount_mm
        if self.max_wear_mm is not None:
            data["max_wear_mm"] = self.max_wear_mm
        return data


@dataclass(frozen=True)
class WorkFrame:
    origin_mm: tuple = (0, 0, 0)
    x: tuple = (1, 0, 0)
    y: tuple = (0, 1, 0)
    z: tuple = (0, 0, 1)


@dataclass(frozen=True)
class Program:
    id: str
    revision: str
    tools: tuple
    initial_position_mm: tuple
    events: tuple
    tolerance_mm: float = 1e-6
    frame: WorkFrame = WorkFrame()

    def to_dict(self):
        return {
            "version": 1,
            "id": self.id,
            "revision": self.revision,
            "units": "mm",
            "tolerance_mm": self.tolerance_mm,
            "frame": asdict(self.frame),
            "initial_position_mm": self.initial_position_mm,
            "tools": [tool.to_dict() for tool in self.tools],
            "events": [event.to_dict() for event in self.events],
        }
