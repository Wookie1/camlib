"""Posting programs for machines with rotary axes, and reading them back (#2, #3, #5, #4, #6).

The mathematics is docs/multi-axis.md, sections 2, 3, 4.4, 6.4 and 10; what each control's words mean is
docs/multi-axis-controllers.md, from the makers' manuals. :class:`RotaryPostEngine` has the lifecycle of
``PostEngine`` (which returns one for a machine with ``Machine.kinematics``), and :func:`post_setups` writes one
program from several setups.

Who checks whom: the post writes words from the joints the engine solved for (``Kinematics.reach``,
``Kinematics.linear``, ``native.lower_pose_motions``). :class:`RotaryDecoder` has the program's text alone: it keeps the
control's modes, reads each rotary word by the control's own rule, and gets the tool's tip and axis from
``Kinematics.pose``, which only runs joints forward. Every block's tip, tool axis, joint travel and time are compared
with the plan, over the whole block and not at its ends, before the program goes on.

Coordinates: ``part`` is the job's; ``setup`` a program's own (``Program.frame`` places it in the part); a *word* is
what the program says, whose meaning is the mode's. A machine position is the controller's X Y Z with the tool length
left out (the spindle's gauge point less ``Kinematics.gauge_mm``).
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from decimal import ROUND_FLOOR, ROUND_HALF_EVEN, Decimal
import hashlib
import json
import math
import uuid

from ._buffers import native
from .kinematics import _apply, _dot, _matrix, _unit
from .motion import (
    Arc,
    AxisJoints,
    AxisTurn,
    Beam,
    BeamPower,
    Coolant,
    CutterCompensation,
    Cycle,
    Dwell,
    Helix,
    Line,
    Motion,
    Probe,
    RotaryClamp,
    Spindle,
    SpindleOrient,
    ToolChange,
    WorkOffset,
)
from .post import Chunk, _event_data
from .postprocessor import (
    _TRAVERSES,
    _WORD,
    GCodePost,
    NativeGCodeDecoder,
    PostEngine,
    RotarySetup,
    _axis_words,
    _beam_tools,
    _kind,
    _may_name,
    _start_premise,
    _start_room,
    _tool_table_mismatch,
    _typed,
    _uncommented,
)

_PLANE_NORMAL = {'xy': 2, 'xz': 1, 'yz': 0}
_PLANE_OF_NORMAL = ('yz', 'xz', 'xy')
# Numeric safety: two joint values or directions nearer than this are one.
_SAME = 1e-9
# Numeric safety: a tip worked out again from joints that did not move.
_SAME_TIP_MM = 1e-10
# Numeric safety: two places of a point a metre off, worked out through the
# machine's joints at two angles.
_SAME_PLACE_MM = 1e-6
# The turn of the table in one tool centre point block while the tool stands
# clear: the tip's chord then stays within 0.1 % of its distance from the
# joint's axis, R (1 - cos 2.5 deg).
_INDEX_STEP_DEG = 5.0
# The most the rotary joints turn, together, between two of the places where
# the linear axes' acceleration is taken (radians; the engine's own,
# pose_lowering.rs `bend_mm`).
_BEND_STEP_RAD = 0.05


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _mix(a, b, s):
    return tuple(x + s * (y - x) for x, y in zip(a, b))


def _between(a, b):
    """The angle between two unit vectors, accurate at 0 and at half a turn."""
    c = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    return math.atan2(math.sqrt(_dot(c, c)), _dot(a, b))


def _combine(columns, v):
    return tuple(sum(c[i] * x for c, x in zip(columns, v)) for i in range(3))


def _components(columns, v):
    return tuple(_dot(c, v) for c in columns)


def _axes(frame):
    return (tuple(frame.x), tuple(frame.y), tuple(frame.z))


@dataclass(frozen=True)
class PoseBlock:
    """A move already lowered for the machine: ``motion`` (setup coordinates), the joints at its two ends, each
    ``((x, y, z), (rotary degrees, ...))``, and the time it takes. The native lowering makes these from a turning tool
    axis; a caller with its own may give them as events."""

    motion: Motion
    joints: tuple
    seconds: float
    limited: bool = False
    reposition: bool = False
    # The feed the operation asked for, where a machine limit lowered it.
    programmed_mm_min: float | None = None
    # How far the tip goes over the part, where that is more than from end to end (a turn round a rotary axis).
    path_mm: float | None = None

    @property
    def run_mm(self):
        """The way the feed is along."""
        curve = self.motion.curve
        return math.dist(curve.start, curve.end) if self.path_mm is None else self.path_mm


@dataclass(frozen=True)
class DecodedBlock:
    """What one block of the program makes the machine do, from its words alone. ``law`` is how it runs between its
    ends: ``joints`` (every joint linearly), ``tip_line`` (the tip on its line, the rotary joints linearly),
    ``great_circle`` (the tip on its line, the tool axis on the great circle) or ``polar``. ``independent``: a rapid
    whose axes do not arrive together."""

    start: tuple
    end: tuple
    rotary_start: tuple
    rotary_end: tuple
    law: str
    seconds: float | None
    rapid: bool
    gauge_length_mm: float | None
    tip_start: tuple | None
    tip_end: tuple | None
    motion: Motion | None
    independent: bool = False
    # How far the tip went, where that is more than from end to end.
    path_mm: float | None = None
    # The F word of a straight feed block, as it was read.
    feed_word: float | None = None
    # The machine positions the block names (G53), None on an axis it does not.
    machine_mm: tuple | None = None
    # Whether the control turns the work offset with the table in the mode of the block; None where that is not known.
    offset_turns: bool | None = None

    @property
    def run_mm(self):
        return math.dist(self.tip_start, self.tip_end) if self.path_mm is None else self.path_mm


def _words_of(block):
    """A block as its words, (letter, number) in order, for comparing one with a declared code."""
    return tuple((word, float(number)) for word, number in _WORD.findall(block.upper()))


def _brake_codes(kinematics):
    """{words of a declared block: (joint's word, whether it engages the brake)}."""
    codes = {}
    for j in kinematics.joints:
        for code, on in zip(j.clamp_codes or (), (True, False)):
            words = _words_of(code)
            if not words or words[0][0] != 'M' or _WORD.sub('', code.upper()).strip() or words in codes:
                raise ValueError(
                    f'clamp_codes {code!r} of rotary joint {j.word}: each code is a block of its own that starts with '
                    "an M word ('M10', or 'M64 P0' for an output), and no other brake's"
                )
            codes[words] = (j.word, on)
    return codes


class _LengthOn:
    """The length word was read: a state, not an event of the program."""


def _joint_distance(joint, p):
    u = _unit(joint.axis)
    r = _sub(p, joint.point_mm)
    along = _dot(u, r)
    return math.sqrt(max(_dot(r, r) - along * along, 0.0))


def _joint_turn(joint, angle, p):
    m = _matrix(_unit(joint.axis), angle)
    return _add(joint.point_mm, _apply(m, _sub(p, joint.point_mm)))


def _spread(joint, turned, p0, p1, speed, bend, across=None):
    """One step of docs/multi-axis.md, 3.2: the bounds of a point's first and second derivative after a joint turning
    by ``turned`` radians, from (3.1)-(3.3). ``across``: the most of its speed that is across the joint's axis (None:
    all of it). Returns (speed, bend, greatest distance from the joint's axis)."""
    across = speed if across is None else across
    reach = (_joint_distance(joint, p0) + _joint_distance(joint, p1) + across) / 2
    return turned * reach + speed, turned * turned * reach + 2 * turned * across + bend, reach


def _joints_bound(kin, q0, r0, q1, r1, gauge):
    """A block of linear joints: (bend of the tip's path, distance bound of each joint's axis), so that the tip is
    within bend / 8 of its chord (3.4)."""
    k0 = _unit(kin.tool_axis)
    p0 = p1 = tuple(g - gauge * k for g, k in zip(kin.gauge_mm, k0))
    speed = bend = 0.0
    reach = [0.0] * len(kin.joints)
    order = [i for i, j in enumerate(kin.joints) if j.side == 'head'][::-1]
    order += [None, *(i for i, j in enumerate(kin.joints) if j.side == 'work')]
    across = None
    for i in order:
        if i is None:
            p0, p1 = _add(p0, q0), _add(p1, q1)
            table = next((j for j in kin.joints if j.side == 'work'), None)
            if table is not None:
                # The first table joint meets the linear joints' way as it is.
                across = speed + _joint_distance(replace(table, point_mm=q0), q1)
            speed += math.dist(q0, q1)
            continue
        j = kin.joints[i]
        a, b = math.radians(r0[i]), math.radians(r1[i])
        speed, bend, reach[i] = _spread(j, abs(b - a), p0, p1, speed, bend, across)
        across = None
        sign = 1 if j.side == 'head' else -1
        p0, p1 = _joint_turn(j, sign * a, p0), _joint_turn(j, sign * b, p1)
    return bend, reach


def _joints_path(kin, q0, r0, q1, r1, gauge):
    """How far the tip goes over the part in a block of linear joints that takes a machine's one rotary joint far round
    (a whole turn ends where it began): chords of at most a twentieth of a radian, as the engine's lowering adds them
    up. None where the way is from end to end."""
    if len(kin.joints) != 1:
        return None
    parts = math.ceil(math.radians(abs(r1[0] - r0[0])) / 0.05)
    if parts <= 1:
        return None
    tips = [kin.pose(_mix(q0, q1, k / parts), _mix(r0, r1, k / parts), gauge)[0] for k in range(parts + 1)]
    return sum(math.dist(a, b) for a, b in zip(tips, tips[1:]))


def _linear_bound(kin, tip0, r0, tip1, r1, gauge):
    """The linear joints of a tool centre point block (4.1): (speed, bend) of the machine position."""
    f = kin.part_to_machine
    p0, p1 = (_add(f.origin_mm, _combine(_axes(f), p)) for p in (tip0, tip1))
    speed, bend = math.dist(tip0, tip1), 0.0
    for i in reversed([i for i, j in enumerate(kin.joints) if j.side == 'work']):
        j = kin.joints[i]
        a, b = math.radians(r0[i]), math.radians(r1[i])
        speed, bend, _ = _spread(j, abs(b - a), p0, p1, speed, bend)
        p0, p1 = _joint_turn(j, a, p0), _joint_turn(j, b, p1)
    k0 = _unit(kin.tool_axis)
    h0 = h1 = tuple(g - gauge * k for g, k in zip(kin.gauge_mm, k0))
    head_speed = head_bend = 0.0
    for i in reversed([i for i, j in enumerate(kin.joints) if j.side == 'head']):
        j = kin.joints[i]
        a, b = math.radians(r0[i]), math.radians(r1[i])
        head_speed, head_bend, _ = _spread(j, abs(b - a), h0, h1, head_speed, head_bend)
        h0, h1 = _joint_turn(j, a, h0), _joint_turn(j, b, h1)
    return speed + head_speed, bend + head_bend


def _axis_bound(turned, swept):
    """(3.6): how far a tool axis of linear joints (``turned`` radians in all) may be from the great circle of its
    ends (``swept`` radians)."""
    return 2 * math.asin(min(1.0, (turned * turned + swept * swept) / 16))


class RotaryDecoder:
    """Reads a program for a machine with rotary axes; mix it in front of the control's own decoder.

    It keeps every joint, the kinematic mode, the length compensation in force, the feed mode and the brakes from the
    blocks alone. Straight moves are read here; arcs, cycles and everything else by the decoder behind it, whose
    positions are then placed on the machine. A subclass reads its control's mode words in :meth:`mode_block`.
    """

    # The G code of a move in machine coordinates.
    machine_code = 53.0

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self.kin = machine.kinematics
        self.rw = machine.dialect.rotary_words
        self.letters = tuple(j.word for j in self.kin.joints)
        self.q = [None, None, None]
        self.rot = [None] * len(self.letters)
        self.clamp_codes = _brake_codes(self.kin)
        self.clamped = {j.word: None for j in self.kin.joints if j.clamp_codes is not None}
        self.mode = 'joints'
        # Length compensation: 'off', 'z' (along machine Z) or 'tool' (along
        # the tool, in a mode that has it).
        self.comp = 'off'
        self.feed_mode = 'per_minute' if 'feed_per_minute' in machine.dialect.fixed_modes else None
        self.plane_frame = None
        self.table_plane = False
        self.face = None
        self.wrap = None
        # Axis letters the mode in force must still be told (its position
        # words change meaning when it starts).
        self.unstated = frozenset()
        self.tip = None
        self.blocks = []
        self._fed = None
        self._cols = None
        # X and Y some block read has named, and some block before the last.
        self.said = self.said_before = (False, False)
        # The rotary angles the setup's upright moves are planned at (`stands_as`), when it has such.
        self.upright_deg = None
        self._as_upright = {}
        # Which way the last straight block's rotary words turn (`way_of`).
        self.turned_by = [None] * len(self.letters)
        self._per_minute = None
        if self.feed_mode is None:
            code = machine.dialect.code('feed_per_minute')
            self._per_minute = (code[0], float(code[1:]))
        self.set_setup(program)

    def set_setup(self, program):
        """The setup whose moves follow: only its place in the part and its declared start."""
        self.frame = program.frame
        self.start_tip = tuple(program.initial_position_mm)
        self.upright_deg, self._as_upright = None, {}
        self._place()

    # Where things are.

    def stands_as(self, rotary, wanted):
        """Whether the rotary angles ``rotary`` hold the setup and the tool on the machine as ``wanted`` do: whole turns
        of a joint, and a head turned about its own upright tool, change nothing."""
        if all(abs((a - b + 180) % 360 - 180) <= _SAME for a, b in zip(rotary, wanted)):
            return True
        f = self.frame
        # Four points of the setup a metre apart and a second tool length say where every tip is.
        points = [f.origin_mm, *(_add(f.origin_mm, tuple(1000 * v for v in e)) for e in _axes(f))]
        asked = [(p, 0.0) for p in points] + [(points[0], 1000.0)]
        return all(
            math.dist(self.kin.linear(p, rotary, gauge), self.kin.linear(p, wanted, gauge)) <= _SAME_PLACE_MM
            for p, gauge in asked
        )

    def _turned_from_upright(self):
        """Whether the table stands elsewhere than the setup's upright moves are planned at: a move that names no angle
        would be taken to be there (``IndexedSetup::check_travel``)."""
        if self.upright_deg is None or None in self.rot:
            return False
        key = tuple(self.rot)
        if key not in self._as_upright:
            self._as_upright[key] = self.stands_as(key, self.upright_deg)
        return not self._as_upright[key]

    def _columns(self):
        """The machine's X, Y and Z directions as the part sees them at the present table angles (2.3)."""
        key = tuple(self.rot)
        if self._cols is None or self._cols[0] != key:
            f = self.kin.part_to_machine
            columns = []
            for i in range(3):
                v = [float(i == k) for k in range(3)]
                for j, a in zip(self.kin.joints, key):
                    if j.side == 'work':
                        v = _apply(_matrix(_unit(j.axis), -math.radians(a)), v)
                columns.append(tuple(_dot(e, v) for e in _axes(f)))
            self._cols = (key, tuple(columns))
        return self._cols[1]

    def _gauge(self):
        return None if self.active is None else self.active.gauge_length_mm

    def _length_in_words(self):
        """The length the control adds to the words by itself."""
        if self.comp == 'off':
            return 0.0
        gauge = self._gauge()
        if gauge is None:
            raise ValueError('NC tool length without a tool')
        return gauge

    def _along_z(self):
        """Length compensation along machine Z is right only while the spindle stands there (2.4, 10.2)."""
        v = _unit(self.kin.tool_axis)
        if math.dist(v, (0, 0, 1)) > _SAME:
            raise ValueError(
                'the length offset acts along machine Z, and this spindle is not along it: use the control\'s tool '
                'centre point or plane function, or length_in_program'
            )
        for j, a in reversed([(j, a) for j, a in zip(self.kin.joints, self.rot) if j.side == 'head']):
            if a is None:
                raise ValueError(f'NC length offset with the head joint {j.word} at an unknown angle')
            v = _apply(_matrix(_unit(j.axis), math.radians(a)), v)
        if math.dist(v, (0, 0, 1)) > _SAME:
            raise ValueError(
                'the length offset (G43) acts along machine Z, but the head is tilted: the tool would be off by its '
                'length times the tilt. Use the control\'s tool centre point or plane function, or length_in_program'
            )

    def _joint_offset(self):
        """What is added to a joints-mode word to give the machine position: the stored work offset (the part's origin
        with every joint at zero) less the gauge point, and the tool length when it is compensated."""
        o, g = self.kin.part_to_machine.origin_mm, self.kin.gauge_mm
        if self.comp == 'off':
            return tuple(a - b for a, b in zip(o, g))
        self._along_z()
        length = self._length_in_words()
        return (o[0] - g[0], o[1] - g[1], o[2] - g[2] + length)

    def _word_point(self, words):
        """The point of the part a position word means in a mode that programs the part."""
        axes = _axes(self.kin.part_to_machine)
        if self.mode == 'tool_centre_point':
            return _components(axes, words)
        if self.mode == 'plane' and not self.table_plane:
            origin, columns = self.plane_frame
            return _components(axes, _add(origin, _combine(columns, words)))
        if self.mode == 'plane':
            return _combine(self._columns(), words)
        raise ValueError(f'NC position in the {self.mode} mode')

    def joints_at(self, words):
        """The machine position of the program position ``words`` at the present rotary angles."""
        if self.mode in ('joints', 'cylindrical'):
            return _add(words, self._joint_offset())
        return self._joints_for(self._word_point(words), self._length_in_words())

    def _joints_for(self, point, length):
        # The tip is an affine image of the machine position (2.3), so the
        # joints follow from the forward map alone.
        at_zero, _ = self.kin.pose((0.0, 0.0, 0.0), self.rot, length)
        return _components(self._columns(), _sub(point, at_zero))

    def words_at(self, q):
        """The program position of a machine position in the mode in force."""
        if self.mode in ('joints', 'cylindrical'):
            return _sub(q, self._joint_offset())
        if self.mode == 'polar':
            return self.position
        point, _ = self.kin.pose(q, self.rot, self._length_in_words())
        axes = _axes(self.kin.part_to_machine)
        if self.mode == 'tool_centre_point':
            return _combine(axes, point)
        if self.table_plane:
            return _components(self._columns(), point)
        origin, columns = self.plane_frame
        return _components(columns, _sub(_combine(axes, point), origin))

    def _known(self):
        return None not in self.q and None not in self.rot

    def to_setup(self, point):
        return _components(_axes(self.frame), _sub(point, self.frame.origin_mm))

    def setup_axis(self, rotary=None):
        """The tool axis in the setup's coordinates at rotary angles (the present ones)."""
        _, axis = self.kin.pose((0.0, 0.0, 0.0), self.rot if rotary is None else rotary, 0.0)
        return _components(_axes(self.frame), axis)

    def _place(self, words=None):
        """The tip and the program position after a change of joints, mode, length or tool."""
        before, self.tip = self.tip, None
        if self._known():
            gauge = self._gauge()
            if gauge is not None:
                tip = self.to_setup(self.kin.pose(self.q, self.rot, gauge)[0])
                # A move starts exactly where the one before it ended.
                still = before is not None and math.dist(before, tip) <= _SAME_TIP_MM
                self.tip = before if still else tip
            if self.comp == 'z':
                try:
                    self.position = self.words_at(self.q) if words is None else tuple(words)
                except ValueError:
                    # A tilted head with the length along Z: no position word
                    # is right until the mode or the angle changes, and
                    # joints_at refuses each one by name.
                    pass
                return
            self.position = self.words_at(self.q) if words is None else tuple(words)

    # The control's modes.

    def mode_block(self, body, context):
        """The control's own mode words: a list of events, or None when the block is not one of them. LinuxCNC: the
        declared pair that switches the kinematics (docs/src/motion/switchkins.adoc; M428 and M429 mean different
        things in different shipped configurations, so only the declaration says)."""
        on, off = self.rw.option('tool_centre_on'), self.rw.option('tool_centre_off')
        if on is None or body not in (on, off):
            return None
        # The joints stand still and X Y Z take their new meaning
        # (src/emc/motion/control.c, kinematicsForward and tpSetPos);
        # "it may be important to either reset all offsets prior to switching
        # or update offsets": the offsets are stated again.
        self.enter_mode('tool_centre_point' if body == on else 'joints')
        return []

    def enter_mode(self, mode, *, comp='off', keep_offset=False, unstated='XYZ'):
        """Start a mode at the present joints, which do not move. ``comp='off'`` leaves the length to be stated again;
        so is the work offset unless the control keeps it."""
        if mode not in self.rw.modes and mode != 'joints':
            raise ValueError(f'NC starts the {mode} mode, which this dialect does not declare')
        if mode != 'joints' and self.mode != 'joints':
            raise ValueError(f'NC starts the {mode} mode while the {self.mode} mode is active: cancel that first')
        if self.cycle_active or self.compensation != 'off':
            raise ValueError('NC changes the kinematic mode inside a canned cycle or cutter compensation')
        if mode == 'tool_centre_point' and self.rw.tool_centre_at_zero and any(self.rot):
            raise ValueError(
                'the tool centre point mode starts with every rotary axis at 0 on this control, and one is not'
            )
        if None in self.rot:
            raise ValueError('NC starts a kinematic mode with a rotary axis at an unknown angle')
        self.mode = mode
        self.comp = comp
        if comp == 'off':
            self.length = None
        if not keep_offset:
            self.offset = None
        # In the joints mode each axis's word means that axis whatever the
        # others say: nothing has to be stated first.
        stated = '' if mode == 'joints' else unstated
        self.unstated = frozenset(self.machine.dialect.axes[i] for i, w in enumerate('XYZ') if w in stated)
        self._place()

    def tip_law(self):
        """How the tool axis runs in a tool centre point block: as declared, or as the program's own words say."""
        return 'tip_line' if self.rw.tool_centre_law == 'joints' else 'great_circle'

    def leave_mode(self, *, comp='off', keep_offset=True):
        """Back to the joints mode; the joints do not move."""
        self.mode = 'joints'
        self.plane_frame = self.face = self.wrap = None
        self.table_plane = False
        self.comp = comp
        if comp == 'off':
            self.length = None
        if not keep_offset:
            self.offset = None
        self.unstated = frozenset()
        self._place()

    # Reading.

    def rotary_in(self, body):
        """The rotary words of a block, {letter: (value, direction)}, and the rest of it."""
        angles = {}
        for word, number in _WORD.findall(body):
            if word in self.letters:
                if word in angles:
                    raise ValueError('duplicate NC word')
                angles[word] = (self._angle(number), None)
        if angles:
            body = _WORD.sub(lambda m: ' ' if m[1] in self.letters else m[0], body)
        return body, angles

    def _angle(self, text):
        if len(text.partition('.')[2]) > self.rw.decimals:
            raise ValueError(f'a rotary word with more than {self.rw.decimals} decimals is not read by this control')
        value = float(text)
        if not math.isfinite(value) or abs(value) > 1e9:
            raise ValueError('invalid NC value')
        return value

    def turn_to(self, i, value, direction):
        """The angle joint ``i`` ends at, on its endless scale, by the control's own reading of the word."""
        now, name = self.rot[i], self.letters[i]
        reading = self.rw.reading_of(i)
        if (direction is not None) != (reading == 'modulo'):
            raise ValueError(f'NC rotary word {name}: a direction word (ACP, ACN) and this control do not go together')
        if reading == 'linear':
            return value
        if now is None:
            raise ValueError(
                f'NC rotary word {name} is read from where the joint stands, which is not known: declare '
                'start_rotary_deg'
            )
        if reading == 'wrapped_signed':
            # interp_find.cc, Interp::unwrap_rotary, with the word's sign bit
            # ("A-0" is negative) and floor(current / 360).
            if not -360 < value < 360:
                raise ValueError(f'NC rotary word {name}{value:g} is outside a turn on a wrapped axis')
            end = abs(value) + 360 * math.floor(now / 360)
            negative = math.copysign(1.0, value) < 0
            if not negative and end < now - _SAME:
                end += 360
            if negative and end > now + _SAME:
                end -= 360
            return end
        if reading == 'shortest':
            on = (value - now) % 360
            if abs(on - 180) <= _SAME:
                raise ValueError(f'NC rotary word {name}{value:g} is half a turn away: the control may go either way')
            return now + (on - 360 if on > 180 else on)
        if not 0 <= value < 360:
            raise ValueError(f'NC rotary word {name}: ACP and ACN take 0 to below 360')
        on = (value - now) % 360
        if min(on, 360 - on) <= _SAME:
            return now
        if direction == 'ACP':
            return now + on
        if direction == 'ACN':
            return now + on - 360
        raise ValueError(f'NC rotary word {name}: {direction} lets the control choose the way; write ACP or ACN')

    def way_of(self, i, value, direction):
        """Which way the control turns joint ``i`` for a word, wherever it stands: ``to`` the angle on its endless scale,
        unwinding what whole turns are between; the ``shortest`` way to it; ``up`` or ``down`` to it within a turn. What
        a program run again does with its opening words (src/second_run.rs)."""
        reading = self.rw.reading_of(i)
        if reading == 'wrapped_signed':
            return 'down' if math.copysign(1.0, value) < 0 else 'up'
        if reading == 'modulo':
            return 'up' if direction == 'ACP' else 'down'
        return 'to' if reading == 'linear' else 'shortest'

    def read_line(self, line, context=None):
        body = _uncommented(line, self.machine.dialect.parentheses_comments)
        if self.ended or body is None or not body.strip() or len(line) > 1024:
            return super().read_line(line, context)
        body = body.strip().upper()
        found = self.mode_block(body, context)
        if found is not None:
            return found
        rest, angles = self.rotary_in(body)
        tokens = _WORD.findall(rest)
        if _WORD.sub('', rest).strip():
            if angles:
                raise ValueError('unsupported NC syntax')
            return self._other(line, context)
        codes = [(w, float(v)) for w, v in tokens if w in 'GM']
        words = [(w, v) for w, v in tokens if w not in 'GMN']
        arc = {('G', 2.0): -1, ('G', 3.0): 1}.get(codes[0]) if len(codes) == 1 else None
        if self.mode == 'polar' and arc is not None:
            self.validate_initialized()
            return self._face(False, self._values(words), context, sweep=arc)
        if codes == [('G', 93.0)] and not words and not angles:
            if self.rw.inverse_time is None:
                raise ValueError('G93 (inverse time) is not declared for this control')
            self.feed_mode = 'inverse'
            return []
        brake = None if angles else self.clamp_codes.get(_words_of(' '.join(w + v for w, v in tokens if w != 'N')))
        if brake is not None:
            word, on = brake
            self.clamped[word] = on
            return [RotaryClamp(word, on)]
        gs = sorted(v for w, v in codes if w == 'G')
        moves = [v for v in gs if v in (0.0, 1.0)]
        if len(moves) == 1 and len(gs) == len(codes) and set(gs) <= {0.0, 1.0, self.machine_code}:
            return self.straight(moves[0] == 0, self.machine_code in gs, self._values(words), angles, context)
        if angles:
            raise ValueError('rotary words belong in straight moves: no control read here takes them in this block')
        return self._other(line, context, codes)

    def _values(self, words):
        values = {}
        for word, number in words:
            if word in values:
                raise ValueError('duplicate NC word')
            self.check_number(word, number)
            values[word] = float(number)
        return values

    def check_number(self, word, text):
        """A control's own rules for writing a number (its decimal point)."""

    def _other(self, line, context, codes=()):
        """A block of the control's three-axis language."""
        out = super().read_line(line, context)
        if self._per_minute in codes:
            self.feed_mode = 'per_minute'
        if self.length is None and self.comp != 'off':
            if self.mode != 'joints':
                raise ValueError('NC cancels the tool length inside a kinematic mode: leave the mode first')
            self.comp = 'off'
            self._place()
        if self.ended:
            self.check_end()
        return out

    def check_end(self):
        """What a program must have cancelled when it ends."""
        if self.mode != 'joints':
            raise ValueError(
                f'the program ends with the {self.mode} mode still active: the next program would start in it. '
                'Cancel it first'
            )
        if self.feed_mode == 'inverse':
            raise ValueError('the program ends in inverse time (G93)')

    def straight(self, rapid, machine, values, angles, context):
        """A straight block: G0 or G1, in program or machine coordinates, with any rotary words."""
        d, rw = self.machine.dialect, self.rw
        if self.cycle_active or self.tap_return is not None:
            raise ValueError('canned cycle still active: cancel it (G80) before other motion')
        if self.units is None:
            raise ValueError('NC motion before the units are selected')
        self.validate_initialized()
        if not machine and self.offset is None and values:
            raise ValueError(
                'NC position with no work offset selected: this control drops it with a change of kinematic mode'
            )
        if self.mode == 'polar':
            if machine or angles:
                raise ValueError('NC machine move or rotary word inside the polar mode')
            return self._face(rapid, values, context)
        feed = None if rapid else values.pop(d.feed_word, None)
        if not rapid and (feed is None or feed <= 0):
            raise ValueError('NC motion needs positive explicit feed')
        self._fed = feed
        self.turned_by = [None] * len(self.letters)
        given = {}
        for i, axis in enumerate(d.axes):
            if axis in values:
                given[i] = values.pop(axis) * self.units * (0.5 if i == 0 and d.x_diameter else 1)
        if self.mode == 'cylindrical' and not machine:
            given, angles = self.unwrap(given, values, angles)
        if values:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(values)))
        if not given and not angles:
            raise ValueError('NC motion block with no axis word')
        rot = list(self.rot)
        if angles:
            if self.mode == 'plane':
                raise ValueError(
                    'NC rotary word while the plane function is active: cancel it before any rotary motion'
                )
            if machine and not rapid:
                raise ValueError('NC machine position with a feed on a rotary axis')
            for i, word in enumerate(self.letters):
                if word in angles:
                    self.turned_by[i] = self.way_of(i, *angles[word])
                    # On the unwrapped surface the angle is on the endless
                    # scale whatever the axis's own reading is.
                    unwrapped = self.mode == 'cylindrical' and not machine
                    rot[i] = angles[word][0] if unwrapped else self.turn_to(i, *angles[word])
            for word, was, now in zip(self.letters, self.rot, rot):
                if was != now and self.clamped.get(word, False) is not False:
                    raise ValueError(
                        f'NC turns {word} with its brake on, or never released: write its release code first'
                    )
        turning = [
            i for i, (a, b) in enumerate(zip(self.rot, rot)) if b is not None and (a is None or abs(a - b) > _SAME)
        ]
        before, before_rot = tuple(self.q), tuple(self.rot)
        words0 = self.position
        words = None
        if machine:
            q = [given.get(i, v) for i, v in enumerate(before)]
            self.rot = rot
            self._named = tuple(given.get(i) for i in range(3))
        elif self.mode in ('joints', 'cylindrical'):
            self.rot = rot
            q = list(before)
            if given:
                offset = self._joint_offset()
                for i, v in given.items():
                    q[i] = v + offset[i]
                if None not in before and None not in before_rot:
                    words = [given.get(i, v) for i, v in enumerate(words0)]
        else:
            self.unstated -= {d.axes[i] for i in given}
            # A traverse may state its axes one block after another.
            if self.unstated and not rapid and (context or {}).get('kind') != 'rapid':
                raise ValueError(
                    f'NC cuts before {", ".join(sorted(self.unstated))} is stated: the mode gave the position words a '
                    'new meaning, so each axis is written once first'
                )
            if not self._known():
                raise ValueError('NC position in a kinematic mode from an unknown place')
            words = [given.get(i, v) for i, v in enumerate(words0)]
            self.rot = rot
            q = list(self.joints_at(words))
        if not rapid and not machine and given and self.comp == 'off' and not rw.length_in_program:
            # A block that says where the machine already stands (the
            # cancelling of the offset itself) feeds nothing.
            if None in before or math.dist(before, q) > self.machine.tolerance_mm:
                raise ValueError('NC motion without a tool length offset')
        moved = [i for i in range(3) if q[i] is not None and (before[i] is None or abs(q[i] - before[i]) > _SAME)]
        tip_mode = self.mode == 'tool_centre_point' and not machine
        loose = rapid and (rw.rapids == 'independent' or tip_mode and not rw.tool_centre_rapids)
        if loose and moved and len(moved) + len(turning) > 1:
            raise ValueError(
                'this control\'s rapid moves each axis at its own rate, not along a line: write a feed move, or one '
                'axis in the block'
            )
        if rw.max_axes is not None and len(moved) + len(turning) > rw.max_axes:
            raise ValueError(
                f'NC block moves {len(moved) + len(turning)} axes; this control interpolates {rw.max_axes} together'
            )
        law = 'joints'
        if tip_mode and not (rapid and not rw.tool_centre_rapids):
            law = self.tip_law()
        seconds = None
        if not rapid:
            if self._known() and None not in before and None not in before_rot:
                run = math.dist(before, q)
                if tip_mode:
                    # The tip's way over the part, whatever the words turn
                    # with.
                    run = math.dist(self.tip, self.to_setup(self.kin.pose(q, rot, self._gauge())[0]))
                turned = [abs(a - b) for a, b in zip(before_rot, rot)]
                seconds = self.block_seconds(feed, run, turned, tip_mode)
            else:
                raise ValueError('NC feed move from an unknown position')
        self.q = q
        return self._commit(
            before, before_rot, law, seconds, rapid, context, words, independent=loose and len(turning) > 1
        )

    def block_seconds(self, feed, run_mm, turned_deg, tip_mode):
        """The time the F word gives the block, by the control's rule (docs/multi-axis.md, 4.4)."""
        rw = self.rw
        if self.feed_mode == 'inverse':
            if feed > rw.inverse_time_max:
                raise ValueError(f'NC inverse time F{feed:g} is above the largest this control reads')
            return 60 / feed if rw.inverse_time == 'minutes' else 1 / feed
        if self.feed_mode != 'per_minute':
            raise ValueError('NC feed before its mode (G93 or G94) is selected')
        turned = math.sqrt(sum(v * v for v in turned_deg))
        rate = feed * self.units
        if turned <= _SAME:
            return 60 * run_mm / rate
        if self.mode == 'cylindrical':
            if self.rw.option('cylinder_feed') != 'surface':
                raise ValueError('the feed of this control\'s cylinder mode is not declared: write inverse time (G93)')
            return 60 * math.hypot(run_mm, math.radians(turned) * self.wrap['radius']) / rate
        if tip_mode and not rw.tool_centre_per_minute:
            raise ValueError('the feed of a turning tool is not declared for G94 on this control: write G93')
        if tip_mode and run_mm > _SAME:
            return 60 * run_mm / rate
        if rw.per_minute == 'linear_axes':
            return 60 * run_mm / rate if run_mm > _SAME else 60 * turned / feed
        if rw.per_minute == 'root_sum' and not tip_mode:
            if self.units != 1:
                raise ValueError('G94 with a rotary axis is not stated for inch input: write G93')
            return 60 * math.hypot(run_mm, turned) / feed
        raise ValueError('the feed of a block that turns an axis is not declared for G94 on this control: write G93')

    def _commit(self, before, before_rot, law, seconds, rapid, context, words=None, independent=False, curve=None):
        """The block just read, as a move of the tool in the setup's coordinates."""
        tip0 = self.tip
        fed, self._fed = self._fed, None
        named, self._named = self._named, None
        if None not in (*before, *before_rot) and all(
            abs(a - b) <= _SAME for a, b in zip((*before, *before_rot), (*self.q, *self.rot))
        ):
            # Every word says where the axis already is.
            self.q, self.rot = list(before), list(before_rot)
            return []
        self._place(words)
        motion = path = None
        if law == 'joints' and tip0 is not None and self.tip is not None and None not in (*before, *before_rot):
            path = _joints_path(self.kin, before, before_rot, tuple(self.q), tuple(self.rot), self._gauge())
        if context is not None and tip0 is not None and self.tip is not None and 'id' in context:
            run = math.dist(tip0, self.tip) if path is None else path
            feed = None
            if not rapid:
                # A tip that stands still has no tip speed: the block's time
                # is `seconds`, and the plan's feed is carried for the record.
                feed = 60 * run / seconds if run > _SAME and seconds else context.get('feed')
            motion = Motion(
                context['id'],
                context['operation'],
                self.active.tool,
                curve or Line(tip0, self.tip),
                feed,
                _kind(rapid, context['kind']),
                self._axis_law(before_rot, law),
            )
        self.blocks.append(
            DecodedBlock(
                before,
                tuple(self.q),
                before_rot,
                tuple(self.rot),
                law,
                seconds,
                rapid,
                self._gauge(),
                tip0,
                self.tip,
                motion,
                independent,
                path,
                fed,
                named,
                self._offset_turns(),
            )
        )
        return [] if motion is None else [motion]

    _named = None

    def _offset_turns(self):
        """Whether the work offset turns with the table in the mode in force. Words that are the machine's own axes come
        through it as it was set (docs/multi-axis.md, 6.4); a tool centre point mode and a table's own plane mode turn it
        with the part."""
        if self.mode == 'joints':
            return False
        return True if self.mode == 'tool_centre_point' or self.mode == 'plane' and self.table_plane else None

    def _axis_law(self, before_rot, law):
        start, end = self.setup_axis(before_rot), self.setup_axis()
        still = all(abs(a - b) <= _SAME for a, b in zip(before_rot, self.rot))
        if math.dist(start, (0, 0, 1)) <= _SAME and still and not self._turned_from_upright():
            return None
        if law == 'great_circle':
            angle = _between(start, end)
            if angle > _SAME:
                about = (
                    start[1] * end[2] - start[2] * end[1],
                    start[2] * end[0] - start[0] * end[2],
                    start[0] * end[1] - start[1] * end[0],
                )
                return AxisTurn(start, tuple(_unit(about)), angle)
        pad = (0.0,) * (2 - len(self.rot))
        return AxisJoints(
            tuple(math.radians(v) for v in before_rot) + pad,
            tuple(math.radians(v) for v in self.rot) + pad,
            law != 'joints',
        )

    # What the three-axis decoder read, placed on the machine.

    def _read(self, lines, context=None):
        self.blocks = []
        out = []
        read = super()._read(lines, context)
        named = [
            _axis_words(line, self.machine.dialect)[:2]
            for k, line in enumerate(lines)
            if k >= len(self.held) or not self.held[k]
        ]
        self.said_before = tuple(s or any(w[i] for w in named[:-1]) for i, s in enumerate(self.said))
        self.said = tuple(s or any(w[i] for w in named) for i, s in enumerate(self.said))
        for event in read:
            if isinstance(event, _LengthOn):
                continue
            if isinstance(event, Motion) and (not self.blocks or all(event is not b.motion for b in self.blocks)):
                out.extend(self._placed(event, context))
            else:
                out.append(event)
        if self.tool_pending:
            self.tool_pending = False
            t = self.active
            out.append(ToolChange(t.tool, t.number, t.length_register, self.tip or self.start_tip))
        return out

    def _placed(self, motion, context):
        """A move the three-axis decoder read in program coordinates."""
        if self.mode not in ('joints', 'plane') or self.comp == 'off' or not self._known():
            raise ValueError('NC arc or cycle in a mode, or without a length offset, where this control has none')
        if motion.feed_mm_min is not None and self.feed_mode != 'per_minute':
            raise ValueError('NC arc or cycle in inverse time: its F is read by another rule; select G94')
        if self.unstated:
            raise ValueError(f'NC cuts before {", ".join(sorted(self.unstated))} is stated in the new mode')
        for word, on in self.clamped.items():
            if on is None:
                raise ValueError(f'NC cuts with the state of the {word} brake unknown')
        c = motion.curve
        before = tuple(self.q)
        end = tuple(self.position)
        self.q = list(self.joints_at(end))
        tip0 = self.tip
        curve = None
        if isinstance(c, Arc):
            directions = self._word_directions()
            tip1 = _add(tip0, _combine(directions, _sub(c.end, c.start)))
            center = _add(tip0, _combine(directions, _sub(c.center, c.start)))
            normal = directions[_PLANE_NORMAL[c.plane]]
            k = max(range(3), key=lambda i: abs(normal[i]))
            if abs(abs(normal[k]) - 1) > _SAME:
                raise ValueError('NC arc plane is not a principal plane of the setup')
            tip1, center = list(tip1), list(center)
            center[k] = tip0[k]
            if not isinstance(c, Helix):
                tip1[k] = tip0[k]
            sweep = c.sweep_rad if normal[k] > 0 else -c.sweep_rad
            curve = type(c)(tip0, tuple(tip1), tuple(center), sweep, _PLANE_OF_NORMAL[k])
        rapid = motion.feed_mm_min is None
        run = _curve_length(c)
        seconds = None if rapid else 60 * run / motion.feed_mm_min
        if curve is not None:
            # A full turn ends where it started: the joints are the same.
            self._place(end)
            self.tip = curve.end
            # A tool the rotary words leave a little off the setup's Z runs
            # the arc as it stands.
            placed = replace(motion, curve=curve, axis=self._axis_law(tuple(self.rot), 'joints'))
            self.blocks.append(
                DecodedBlock(
                    before,
                    tuple(self.q),
                    tuple(self.rot),
                    tuple(self.rot),
                    'joints',
                    seconds,
                    rapid,
                    self._gauge(),
                    tip0,
                    self.tip,
                    placed,
                    offset_turns=self._offset_turns(),
                )
            )
            return [placed]
        ctx = dict(id=motion.id, operation=motion.operation, kind=motion.kind, feed=motion.feed_mm_min)
        return self._commit(before, tuple(self.rot), 'joints', seconds, rapid, ctx, end)

    def _word_directions(self):
        """The program's X, Y and Z directions in the setup's coordinates."""
        axes = _axes(self.kin.part_to_machine)
        if self.mode == 'plane' and not self.table_plane:
            columns = [_components(axes, c) for c in self.plane_frame[1]]
        else:
            columns = self._columns()
        return tuple(_components(_axes(self.frame), c) for c in columns)

    # Tools.

    def _activate(self, number):
        if self.mode != 'joints':
            raise ValueError(f'NC changes the tool with the {self.mode} mode active: cancel it first')
        old = self.active
        regroup = super()._activate(number)
        m = self.machine
        new = self.active.gauge_length_mm
        g = self.kin.gauge_mm
        self.comp = 'off'
        mode = m.tool_change_position_mode
        if mode == 'table':
            self._stand_at_table()
        elif mode == 'z_home':
            self.q[2] = m.tool_change_home_z_mm - g[2]
        elif mode == 'preserve_tip' and old is not None and self.q[2] is not None:
            self.q[2] += new - old.gauge_length_mm
        if None in self.q and None not in self.rot:
            # Nothing has commanded an axis yet: the program's declared start.
            start = self._joints_for(_add(self.frame.origin_mm, _combine(_axes(self.frame), self.start_tip)), new)
            self.q = [s if v is None else v for s, v in zip(start, self.q)]
        self._place()
        return regroup

    def _stand_at_table(self):
        """The machine position of the tool table's tip, as the control shows it with the length offset."""
        p, g, o = self.active.position_after_mm, self.kin.gauge_mm, self.kin.part_to_machine.origin_mm
        self.q = [p[0] + o[0] - g[0], p[1] + o[1] - g[1], p[2] + o[2] - g[2] + self.active.gauge_length_mm]

    def _length(self, number):
        if self.active is None:
            raise ValueError('NC length without active tool')
        if self.machine.dialect.length_activation == 'tool_edge':
            edge = next(
                (t for t in self.machine.tools if t.number == self.active.number and t.length_register == number), None
            )
            if edge is None:
                raise ValueError('NC cutting edge absent from active tool table')
            changed, self.active = edge is not self.active, edge
            if changed and self.tool_pending and self.machine.tool_change_position_mode == 'table':
                self._stand_at_table()
        elif number != self.active.length_register:
            raise ValueError('NC tool/length register differs from configured table')
        self.length = int(number)
        self.ready.add('length')
        self.comp = 'z' if self.mode in ('joints', 'cylindrical') or self.table_plane else 'tool'
        self._place()
        return _LengthOn()

    # The cylinder: a word of length (or an angle) on the unwrapped surface.

    def start_cylinder(self, joint, radius_mm, letter, *, degrees):
        """``letter`` now places the surface of radius ``radius_mm`` under the tool; the joint does not move."""
        if radius_mm <= 0:
            raise ValueError('NC cylinder radius must be positive')
        j = self.kin.joints[joint]
        if j.side != 'work':
            raise ValueError('NC cylinder mode on a rotary axis that does not carry the part')
        self.wrap = dict(
            joint=joint,
            radius=radius_mm,
            letter=letter,
            degrees=degrees,
            sign=1 if degrees else self.rw.declared('cylinder_sense', '1 when a positive word turns the axis positive'),
            zero=0.0 if degrees else self.rw.declared('cylinder_zero_deg', 'the angle where the word is zero'),
        )

    def unwrap(self, given, values, angles):
        w = self.wrap
        i = w['joint']
        letter = w['letter']
        if w['degrees']:
            if set(angles) - {letter}:
                raise ValueError('NC rotary word of another axis inside the cylinder mode')
            if letter in angles:
                # "the roll-over function is automatically disabled in the
                # cylindrical interpolation mode" (B-64484EN/03, p. 67).
                given = dict(given)
                return given, {letter: angles[letter]}
            return given, {}
        if angles:
            raise ValueError('NC rotary word inside the cylinder mode, which writes the axis as a length')
        slot = self.machine.dialect.axes.index(letter) if letter in self.machine.dialect.axes else None
        given = dict(given)
        value = given.pop(slot, None) if slot is not None else values.pop(letter, None)
        if value is None:
            return given, {}
        if slot is None:
            value *= self.units
        return given, {self.letters[i]: (w['zero'] + w['sign'] * math.degrees(value / w['radius']), None)}

    # The face: X and a second word are the turning part's own Cartesian
    # coordinates; the control makes the radius and the angle.

    def start_face(self, letter, *, sense, x_radius, second_radius, zero_deg=None):
        """``zero_deg`` is the table angle whose machine directions the face words keep; None: the present one."""
        turning = [i for i, j in enumerate(self.kin.joints) if j.side == 'work']
        if len(self.kin.joints) != 1 or not turning:
            raise ValueError('NC polar mode needs one rotary axis, and it carries the part')
        i = turning[0]
        j = self.kin.joints[i]
        u = _unit(j.axis)
        if abs(abs(u[2]) - 1) > _SAME or _joint_distance(j, self.kin.part_to_machine.origin_mm) > 1e-6:
            raise ValueError('NC polar mode needs the work offset on the axis of a table that turns about machine Z')
        zero = self.rot[i] if zero_deg is None else zero_deg
        held = list(self.rot)
        held[i] = zero
        now, self.rot = self.rot, held
        columns = self._columns()
        self.rot = now
        self.face = dict(
            joint=i,
            letter=letter,
            sense=sense,
            scale=(1.0 if x_radius else 0.5, 1.0 if second_radius else 0.5),
            zero=zero,
            up=math.copysign(1.0, u[2]),
            columns=columns,
        )
        self.position = self._face_position()

    def _face_position(self):
        """X, second word (along the face's own second axis) and Z of the tip, in mm."""
        point, _ = self.kin.pose(self.q, self.rot, self._length_in_words())
        x, y, z = _components(self.face['columns'], point)
        return (x, self.face['sense'] * y, z)

    def _face_point(self, p):
        return _combine(self.face['columns'], (p[0], self.face['sense'] * p[1], p[2]))

    def _face(self, rapid, values, context, sweep=None):
        d, f = self.machine.dialect, self.face
        if rapid:
            raise ValueError('NC rapid inside the polar mode: the control takes feed moves only')
        if self.feed_mode != 'per_minute' or self.comp == 'off' or self.offset is None:
            raise ValueError('NC polar move needs feed per minute, the tool length and the work offset')
        feed = values.pop(d.feed_word, None)
        if feed is None or feed <= 0:
            raise ValueError('NC motion needs positive explicit feed')
        start = tuple(self.position)
        end = list(start)
        for k, (word, scale) in enumerate(((d.axes[0], f['scale'][0]), (f['letter'], f['scale'][1]), (d.axes[2], 1.0))):
            if word in values:
                end[k] = values.pop(word) * scale * self.units
        end = tuple(end)
        curve = Line(start, end)
        if sweep is not None:
            offset = [values.pop(w, 0.0) * self.units for w in d.centers[:2]]
            center = (start[0] + offset[0], start[1] + offset[1], start[2])
            a = (start[0] - center[0], start[1] - center[1])
            b = (end[0] - center[0], end[1] - center[1])
            r1, r2 = math.hypot(*a), math.hypot(*b)
            if r1 < 1e-6 or not d.radius_accepts(r1, r2):
                raise ValueError('NC arc radius mismatch/collapse exceeds declared decoder model')
            angle = math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])
            angle = angle % math.tau if sweep > 0 else -((-angle) % math.tau)
            curve = (Arc if end[2] == start[2] else Helix)(start, end, center, angle or sweep * math.tau, 'xy')
        if values:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(values)))
        if curve.start == curve.end and sweep is None:
            return []
        near, turned = _winding(curve)
        if near <= 1e-6:
            raise ValueError(
                'NC polar move through the centre of the part: no manual read says what the axis does there. '
                'Pass beside it'
            )
        before, before_rot = tuple(self.q), tuple(self.rot)
        rot = list(self.rot)
        # The control turns the part so that the face point lies under the
        # tool, on machine X: the table turns against the point's angle.
        rot[f['joint']] -= math.degrees(turned) * f['sense'] / f['up']
        self.rot = rot
        point = self._face_point(end)
        self.q = list(self._joints_for(point, self._length_in_words()))
        tip0 = self.tip
        self.position = end
        self.tip = self.to_setup(point)
        run = _curve_length(curve)
        seconds = 60 * run / (feed * self.units)
        placed = Line(tip0, self.tip)
        if sweep is not None:
            directions = [_components(_axes(self.frame), c) for c in f['columns']]
            normal = directions[2]
            if abs(abs(normal[2]) - 1) > _SAME:
                raise ValueError('NC polar arc on a face that is not the setup\'s XY plane')
            relative = _sub(curve.center, start)
            center = list(_add(tip0, _combine(directions, (relative[0], f['sense'] * relative[1], 0.0))))
            tip = list(self.tip)
            center[2] = tip0[2]
            if not isinstance(curve, Helix):
                tip[2] = tip0[2]
            self.tip = tuple(tip)
            placed = type(curve)(tip0, self.tip, tuple(center), curve.sweep_rad * f['sense'] * normal[2], 'xy')
        motion = Motion(
            context['id'],
            context['operation'],
            self.active.tool,
            placed,
            feed * self.units,
            context['kind'],
        )
        self.blocks.append(
            DecodedBlock(
                before,
                tuple(self.q),
                before_rot,
                tuple(rot),
                'polar',
                seconds,
                False,
                self._gauge(),
                tip0,
                self.tip,
                motion,
            )
        )
        return [motion]


def _goes_on(a, b):
    """Whether two planned moves of a turning tool may be pieces of one straight joint move (the Rust engine's
    ``rotary::straight_runs`` decides): they are lowered together, so that it can be one block."""
    p, q = a.axis, b.axis
    return (
        isinstance(p, AxisTurn)
        and isinstance(q, AxisTurn)
        and p.angle_rad != 0
        and tuple(p.about) == tuple(q.about)
        and abs(p.angle_rad - q.angle_rad) <= _SAME
        and abs(math.dist(a.curve.start, a.curve.end) - math.dist(b.curve.start, b.curve.end)) <= 1e-8
        and (a.operation, a.kind, a.feed_mm_min) == (b.operation, b.kind, b.feed_mm_min)
    )


def _curve_length(c):
    if not isinstance(c, Arc):
        return math.dist(c.start, c.end)
    u, v, a = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
    radius = math.hypot(c.start[u] - c.center[u], c.start[v] - c.center[v])
    return math.hypot(radius * c.sweep_rad, c.end[a] - c.start[a])


def _arc_bend(c):
    """How much an arc or helix bends, run evenly: over the square of its time, its normal acceleration."""
    u, v, _ = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
    return math.hypot(c.start[u] - c.center[u], c.start[v] - c.center[v]) * c.sweep_rad**2


def _face_bend(c):
    """The same for the machine axis that runs the radius of a figure on the face (``c``, about the table's axis at X 0,
    Y 0), the table turning the rest of the way: the second derivative of r. For a line passing ``d`` from the axis it is
    v^2 d^2 / r^3. For an arc of radius R round a point D from the axis, r^2 = D^2 + R^2 + 2 D R cos t gives
    (r - (D^2 - R^2)^2 / r^3) / 4 per radian of the arc twice, which only rises with r: the greatest is where the arc is
    nearest to the axis or farthest from it. An arc round the axis itself is the table's alone."""
    ax, ay, bx, by = *c.start[:2], *c.end[:2]
    if not isinstance(c, Arc):
        length = math.hypot(bx - ax, by - ay)
        near, _ = _winding(c)
        if length <= _SAME:
            return 0.0
        aside = abs(ax * by - ay * bx) / length
        return math.inf if near <= _SAME else length**2 * aside**2 / near**3
    cx, cy = c.center[:2]
    radius, away = math.hypot(ax - cx, ay - cy), math.hypot(cx, cy)
    reached = [math.hypot(ax, ay), math.hypot(bx, by)]
    first = math.atan2(ay - cy, ax - cx)
    for angle, r in ((math.atan2(cy, cx), away + radius), (math.atan2(-cy, -cx), abs(away - radius))):
        turns = math.ceil(abs(c.sweep_rad) / math.tau) + 1
        if any(0 <= (angle - first + n * math.tau) / c.sweep_rad <= 1 for n in range(-turns, turns + 1)):
            reached.append(r)
    if min(reached) <= _SAME:
        return math.inf
    gap = (away**2 - radius**2) ** 2
    return c.sweep_rad**2 * max(abs(r - gap / r**3) for r in reached) / 4


def _winding(c):
    """(least distance from the face's centre, signed angle swept about it) of a line or arc of the face."""
    if isinstance(c, Arc):
        r = math.hypot(c.start[0] - c.center[0], c.start[1] - c.center[1])
        steps = max(8, math.ceil(abs(c.sweep_rad) / math.radians(5)))
        points = [_on_curve(c, k / steps) for k in range(steps + 1)]
        near = math.inf
        turned = 0.0
        for a, b in zip(points, points[1:]):
            # The piece of the arc is within its sagitta of the chord.
            sagitta = r * (1 - math.cos(c.sweep_rad / steps / 2))
            low, part = _winding(Line(a, b))
            near = min(near, low - sagitta)
            turned += part
        return near, turned
    ax, ay, bx, by = *c.start[:2], *c.end[:2]
    dx, dy = bx - ax, by - ay
    n = dx * dx + dy * dy
    s = 0.0 if n == 0 else min(1.0, max(0.0, -(ax * dx + ay * dy) / n))
    return math.hypot(ax + s * dx, ay + s * dy), math.atan2(ax * by - ay * bx, ax * bx + ay * by)


def _on_curve(c, s):
    """A curve's point at fraction ``s`` of its length."""
    if not isinstance(c, Arc):
        return _mix(c.start, c.end, s)
    u, v, a = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
    x, y = c.start[u] - c.center[u], c.start[v] - c.center[v]
    cos, sin = math.cos(s * c.sweep_rad), math.sin(s * c.sweep_rad)
    p = [0.0, 0.0, 0.0]
    p[u] = c.center[u] + x * cos - y * sin
    p[v] = c.center[v] + x * sin + y * cos
    p[a] = c.start[a] + s * (c.end[a] - c.start[a])
    return tuple(p)


class RotaryGCodeDecoder(RotaryDecoder, NativeGCodeDecoder):
    """The rotary decoder of a control whose three-axis language is its dialect alone (LinuxCNC)."""

    version = 'rotary_gcode_v1'


@dataclass(frozen=True)
class ModeEntry:
    """What a post is told when a mode starts: the tool's length register, the rotary angles the setup is indexed to,
    the plane as an origin and three directions in the work offset's coordinates, and the cylinder's radius."""

    mode: str
    register: int
    rotary_deg: tuple
    origin: tuple
    columns: tuple
    cylinder_radius_mm: float | None = None


class RotaryPost:
    """Writes the rotary side of a program; mix it in front of the control's own post.

    The default is LinuxCNC: explicit rotary positions, and the tool centre point through the declared pair of words
    that switches the kinematics. A subclass for another control overrides :meth:`enter_mode` and :meth:`leave_mode`
    with that control's words, each from its manual.
    """

    # Written numbers carry a decimal point ("30."), where a bare integer is
    # read as a count of least increments.
    decimal_point = False
    # The mode is cancelled before the retract in machine coordinates, not
    # after it.
    leaves_before_retract = False
    # The engine names X and Y before the tool first comes down.
    names_start = False
    # A mode's first moves write X and Y in one block and Z in another.
    states_xy_then_z = False
    # The control has words for the law of the tool axis (on_law), and a turn
    # in place at the singular direction is written with linear joints.
    switches_law = False

    def __init__(self, machine):
        super().__init__(machine)
        self.rw = machine.dialect.rotary_words
        self.letters = tuple(j.word for j in machine.kinematics.joints)
        self.feed_mode = 'per_minute'
        # Words the next position block starts with (FANUC: G43 H1).
        self.prefix = ()

    # Numbers.

    def fixed(self, value, decimals, rounding=ROUND_HALF_EVEN):
        """``value`` on a decimal grid, as (text, number read back)."""
        q = Decimal(repr(float(value))).quantize(Decimal(1).scaleb(-decimals), rounding=rounding)
        text = format(q, 'f')
        if '.' in text:
            text = text.rstrip('0').rstrip('.')
        if text in ('-0', ''):
            text = '0'
        if self.decimal_point and '.' not in text:
            text += '.'
        return text, float(text)

    def grid_angle(self, value):
        return self.fixed(value, self.rw.decimals)[1]

    def longest_turn(self, joint):
        """The most a joint may turn in one block for its word to be read the way it is meant."""
        longest = {'linear': math.inf, 'wrapped_signed': 360.0, 'shortest': 180.0, 'modulo': 360.0}
        return longest[self.rw.reading_of(joint)]

    def cuts(self, start, end):
        """How many equal parts keep every joint's turn clear of that limit by a tenth."""
        parts = 1
        for i, (a, b) in enumerate(zip(start, end)):
            parts = max(parts, math.ceil(abs(b - a) / (0.9 * self.longest_turn(i))))
        return parts

    def rotary_word(self, letter, target, now):
        """The word that takes a joint from ``now`` to ``target`` (degrees on its endless scale)."""
        reading = self.rw.reading_of(self.letters.index(letter))
        if reading == 'linear':
            return self.linear_rotary_word(letter, target)
        grid = Decimal(1).scaleb(-self.rw.decimals)
        inside = Decimal(repr(float(target))).quantize(grid, rounding=ROUND_HALF_EVEN) % 360
        if inside < 0:
            inside += 360
        text = self.fixed(float(inside), self.rw.decimals)[0]
        if reading == 'wrapped_signed':
            return letter + ('-' if target < now else '') + text
        if reading == 'modulo':
            return f'{letter}={"ACN" if target < now else "ACP"}({text})'
        return letter + text

    def linear_rotary_word(self, letter, target):
        return letter + self.fixed(target, self.rw.decimals)[0]

    def tip_words(self, part, rotary_deg, gauge_length_mm):
        """The tool centre point mode's X Y Z for a tip at ``part`` (part coordinates): its place in the work offset's
        axes with the table at zero, which turn with it."""
        return _combine(_axes(self.machine.kinematics.part_to_machine), part)

    # Blocks.

    def block(self, method, *args, limit=64):
        """The lines a method of this post writes, cancelling an open canned cycle first."""
        self._lines = []
        self._limit = limit
        self._calls = getattr(self, '_calls', 0) + 1
        if getattr(self, '_covered', 0):
            raise ValueError('a canned cycle covers only the moves, dwell and spindle stop/restart of its hole')
        if getattr(self, '_cycle_open', False):
            self.emit(self.machine.dialect.code('cycles_off'))
            self._cycle_open = False
        returned = method(*args)
        if returned is not None:
            for line in [returned] if isinstance(returned, str) else returned:
                self.emit(line)
        self._track_placed('block')
        return self._lines[:]

    def _track_placed(self, name, held=()):
        super()._track_placed(name, held)
        if name == 'on_begin':
            # The program itself goes to where its first setup starts, by words.
            self._placed = (False, False, False)

    def on_tool_change(self, event):
        """The change alone: the length offset belongs to the mode the moves are written in."""
        d = self.machine.dialect
        self.emit(d.tool_word + str(event.number))
        if d.tool_change == 'm6':
            self.emit(d.code('tool_change'))

    def on_rotary_clamp(self, event):
        """The brake of a rotary joint, by the machine's own code (``RotaryJoint.clamp_codes``), in a block of its
        own."""
        codes = next((j.clamp_codes for j in self.machine.kinematics.joints if j.word == event.joint), None)
        if codes is None:
            raise ValueError(
                f'the program works the brake of rotary joint {event.joint}, and the machine declares no codes for it: '
                'give RotaryJoint.clamp_codes in Machine.kinematics'
            )
        self.emit(codes[0] if event.on else codes[1])

    def on_turn(self, words):
        """Rotary joints alone, at the rapid rate."""
        self.emit('G0', *words)

    def on_machine_move(self, axes, values):
        """A rapid in machine coordinates, the tool length left out: G53."""
        self.emit('G53', 'G0', *self.words([self.machine.dialect.axes[i] for i in axes], values))

    def on_feed_mode(self, mode):
        self.emit('G93' if mode == 'inverse' else self.machine.dialect.code('feed_per_minute'))
        self.feed_mode = mode

    def on_straight(self, rapid, axes, values, rotary, feed):
        """A straight block: linear words, rotary words and the F word as they are to be read."""
        letters = [self.machine.dialect.axes[i] for i in axes]
        prefix, self.prefix = self.prefix, ()
        self.emit('G0' if rapid else 'G1', *prefix, *self.words(letters, values), *rotary, feed)

    def feed_word(self, mm_min):
        return self.words((self.machine.dialect.feed_word,), (mm_min,))[0]

    def angular_feed_word(self, deg_min):
        text = self.fixed(deg_min, self.machine.decimals)[0]
        return self.machine.dialect.feed_word + text

    def inverse_word(self, per_unit):
        """Inverse time, never faster than asked: rounded down."""
        text, value = self.fixed(per_unit, self.rw.inverse_time_decimals, ROUND_FLOOR)
        return self.machine.dialect.feed_word + text, value

    def feed_rounding(self, mode):
        """How far (below, above) the value asked for an F word of this post may be, in its own units: inverse time is
        rounded down, feed per minute to the nearest. A post that writes F on other decimals says so here."""
        if mode == 'inverse':
            return 10.0**-self.rw.inverse_time_decimals, 0.0
        half = 0.5 * 10.0**-self.machine.decimals
        return half, half

    # The unwrapped surface and the face.

    # Set by a post that writes the cylinder mode: the word's letter and
    # whether it is in degrees, the radius, and the machine axes it may write.
    cylinder = None

    def surface_word(self, angle_deg):
        """The word that brings the surface at ``angle_deg`` under the tool, and the angle it is read as."""
        w = self.cylinder
        if w['degrees']:
            text, value = self.fixed(angle_deg, self.rw.decimals)
            return w['letter'] + text, value
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        sense = self.rw.declared('cylinder_sense', '1 when a positive word turns the axis positive')
        zero = self.rw.declared('cylinder_zero_deg', 'the angle where the word is zero')
        length = math.radians((angle_deg - zero) * sense) * w['radius']
        text, value = self.fixed(length / unit, self.machine.decimals)
        return w['letter'] + text, zero + sense * math.degrees(value * unit / w['radius'])

    # The second word of the face, set by a post that writes the polar mode.
    face_letter = None

    def on_face(self, end, offsets, turn, feed):
        """A line or arc of the face: X, the second word and Z in mm, the arc's centre from its start."""
        d = self.machine.dialect
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        scale = [2 if self.rw.option(name) == 'diameter' else 1 for name in ('polar_x', 'polar_second')]
        words = [
            letter + self.fixed(value * k / unit, self.machine.decimals)[0]
            for letter, value, k in zip((d.axes[0], self.face_letter, d.axes[2]), end, (*scale, 1))
        ]
        if turn:
            words += [
                letter + self.fixed(value / unit, self.machine.decimals)[0]
                for letter, value in zip(d.centers[:2], offsets)
            ]
        self.emit({0: 'G1', 1: 'G3', -1: 'G2'}[turn], *words, feed)

    # Modes.

    def on_law(self, law):
        """The words that select how the tool axis runs: 'tip_line' or 'great_circle'."""
        raise ValueError('this control has no words for the law of the tool axis')

    # The length offset is cancelled before a move in machine coordinates and
    # a tool change; and with a position of its own at the program's end.
    cancels_length = False
    ends_without_length = False

    def on_length_off(self, control_words):
        self.emit(self.machine.dialect.code('length_off'))

    def still_block(self, prefix, values, letters=None):
        """A position block at the place the machine already stands, for words that belong in one: a rapid where rapids
        run straight, else a feed move at the traverse feed."""
        d, m = self.machine.dialect, self.machine
        rapid = self.rw.rapids == 'linear'
        words = self.words(list(letters or d.axes), list(values))
        self.emit('G0' if rapid else 'G1', *prefix, *words, None if rapid else self.feed_word(m.traverse_feed_mm_min))

    def enter_mode(self, e):
        d = self.machine.dialect
        if e.mode == 'joints':
            self.length_on(e.register)
            return
        if e.mode == 'tool_centre_point' and self.rw.option('tool_centre_on') is not None:
            self.emit(self.rw.declared('tool_centre_on', 'the word that selects the tool centre point kinematics'))
            self.emit(d.work_offsets[self.machine.work_offset - 1])
            self.length_on(e.register)
            return
        raise ValueError(f'this post writes no {e.mode} mode: choose one of its dialect\'s modes, or another post')

    def length_on(self, register):
        d = self.machine.dialect
        if self.rw.length_in_program:
            return
        if d.length_activation == 'explicit':
            self.emit(d.code('length_on'), d.length_word + str(register))
        else:
            self.emit(d.length_word + str(register))

    def leave_mode(self, mode, control_words):
        """Back to the joints mode without moving. ``control_words`` is the spindle's gauge point as the program's
        X Y Z in the mode being left with its length offset cancelled, for a control that wants it said."""
        if mode == 'tool_centre_point':
            self.emit(self.rw.declared('tool_centre_off', 'the word that selects the joint (identity) kinematics'))
            self.emit(self.machine.dialect.work_offsets[self.machine.work_offset - 1])


class RotaryGCodePost(RotaryPost, GCodePost):
    """LinuxCNC 2.9 with rotary axes (docs/linuxcnc-rotary-post.md)."""

    version = 'rotary-gcode-1'


@dataclass
class _Row:
    """One source event's lines and what they were read as."""

    lines: list
    effects: list = field(default_factory=list)
    motion: Motion | None = None
    deviation: float | None = None
    event: int | None = None
    source: int | None = None
    operation: str | None = None
    digest: str = ''
    interval: tuple = (0.0, 1.0)
    cycle: int | None = None
    opens: bool = False
    # The time the blocks give a fed move.
    seconds: float | None = None
    # Where blocks without a tool take the joints: (machine X Y Z, rotary
    # degrees, whether the axes run each at its own rate).
    joints: tuple | None = None
    # Which way the rotary words of an opening block turn (`way_of`).
    ways: tuple | None = None
    # Of the block that makes the motion: the machine positions it names, and whether the work offset turns.
    machine_mm: tuple | None = None
    offset_turns: bool | None = None


def _turns(event):
    """Whether a planned event turns the rotary joints."""
    return isinstance(event, Motion) and isinstance(event.axis, AxisJoints) and event.axis.from_rad != event.axis.to_rad


@dataclass
class _Out:
    """A posted straight block: the planned blocks it covers, each with the part of it."""

    pieces: list
    seconds: float


def _share_of_feed(block):
    """How much of the feed its operation asked for a lowered block runs at."""
    if not (block.limited and block.run_mm > 0 and block.programmed_mm_min and block.seconds > 0):
        return 1.0
    return 60 * block.run_mm / block.seconds / block.programmed_mm_min


class RotaryPostEngine(PostEngine):
    """Posts and checks programs for one machine with rotary axes: ``begin``, ``consume_events``, ``finish``, and
    :meth:`next_setup` between setups at other angles.

    Fixed-axis moves are written with the setup turned to the machine (docs/multi-axis.md, 6.4); a turning tool axis is
    lowered by the engine to what the control interpolates and written block by block. ``report`` says what was
    posted: the greatest deviation of tip and axis, the lowest feed a joint allowed, and every premise the program
    rests on. A refusal ends the run: what was written before it is a prefix, not a program.
    """

    # Whether each operation starts from the setup's own rotary angles
    # (`_back_to_setup`); an engine that chooses every move's joints itself
    # says no.
    turns_back = True

    def __init__(self, machine, post=None, *, decoder=None, lowering=None, setup_tolerance_mm=None):
        if post is None or post is GCodePost:
            post = RotaryGCodePost
        if decoder is None or decoder is NativeGCodeDecoder:
            decoder = RotaryGCodeDecoder
        if not issubclass(post if isinstance(post, type) else type(post), RotaryPost) or not issubclass(
            decoder, RotaryDecoder
        ):
            raise ValueError(
                'a machine with rotary axes needs a rotary post and decoder (camlib.multiaxis_post.RotaryPost and '
                'RotaryDecoder; the examples *_rotary_post.py hold them for each control)'
            )
        super().__init__(machine, post, decoder=decoder, lowering=lowering, setup_tolerance_mm=setup_tolerance_mm)
        if machine.tool_xy_offsets_mm is not None:
            raise ValueError('tool_xy_offsets_mm is a gang of tools on a three-axis machine')
        self.kin = machine.kinematics
        self.rw = machine.dialect.rotary_words
        _brake_codes(self.kin)
        self._brakes = tuple(j.word for j in self.kin.joints if j.clamp_codes is not None)
        self._begun = False
        self._at_work = None
        # Whether the first tool change is where every rotary joint is named,
        # and whether they have been.
        self._opens_at_change = self._named_first = False
        self._opening_of = None
        # Where the program leaves the machine (its X, Y and Z, the rotary
        # joints and the tool in the spindle), and where it had the joints as
        # it began and in its first setup.
        self.ends = self._opens_deg = None
        self._events_seen = 0
        self._lines_out = 0
        self._motion_id = 0
        self._rows = []
        # The lines the event being written last wrote, kept over the chunks
        # its rows are cut in.
        self._carried = None
        self.setups = []
        self.report = dict(
            max_tip_deviation_mm=0.0,
            max_axis_deviation_deg=0.0,
            lowest_feed_ratio=1.0,
            repositions=0,
            joint_blocks=[],
            premises=[],
        )
        share = machine.tolerance_mm / 4
        self._chord = share if lowering is None else min(lowering.chord_tolerance_mm, machine.tolerance_mm / 2)
        self._lowering_tolerance = share
        self._native_arcs = lowering is None or lowering.native_arcs

    # Lifecycle.

    @property
    def pending(self):
        return False

    def _stop_if_cancelled(self):
        if self._cancel is not None and self._cancel.is_cancelled():
            raise ValueError('post cancelled; batch not committed')

    def begin(self, program, *, run_id=None, cancel=None, setup=None):
        if self._begun:
            raise ValueError('post engine already begun')
        m = self.machine
        self._cancel = cancel
        self._stop_if_cancelled()
        self._check_tools(program)
        self._begun = True
        self.run_id = run_id or uuid.uuid4().hex
        self.decoder = self.decoder_type(m, program)
        self.post.geometry_tolerance_mm = program.tolerance_mm
        self.post.setup_tolerance_mm = self.setup_tolerance_mm
        self._starts = self._unread = not _beam_tools(program.tools)
        # A post may list the program's tools at its start.
        lines = self.post.write_block('on_begin', replace(program, events=()), limit=32 + len(program.tools))
        actions = self.decoder.read(lines)
        if self.decoder.ended or any(
            not isinstance(a, (Spindle, Coolant))
            or (isinstance(a, Spindle) and a.rpm != 0)
            or (isinstance(a, Coolant) and a.mode != 'off')
            for a in actions
        ):
            raise ValueError('initialization must not move/select tools or change source setup')
        self.decoder.validate_initialized()
        definition = dict(
            machine=m.to_dict(),
            post=type(self.post).__module__ + '.' + type(self.post).__qualname__,
            post_version=self.post.version,
            decoder=self.decoder_type.__module__ + '.' + self.decoder_type.__qualname__,
            decoder_version=self.decoder.version,
            # Where the program's coordinates are in the part: with rotary
            # axes the machine's own frame does not say.
            program_frame={k: list(getattr(program.frame, k)) for k in ('origin_mm', 'x', 'y', 'z')},
        )
        header = replace(program, events=()).to_dict()
        digest = hashlib.sha256(json.dumps([header, definition], sort_keys=True).encode()).hexdigest()
        self._identity = dict(program_id=program.id, revision=program.revision, abi=5, header_setup_sha256=digest)
        start = _Row(list(lines))
        self._begin_setup(program, setup or m.rotary_setup or RotarySetup(), start)
        rows, self._rows = [*self._rows, start], []
        self._stamp(rows, program)
        position = self.decoder.tip or tuple(program.initial_position_mm)
        return self._chunk(rows, decoded_initial_position_mm=position, definition=definition)

    def _check_tools(self, program):
        if any(
            not any(t.id == s.tool and t.gauge_length_mm == s.gauge_length_mm for s in self.machine.tools)
            for t in program.tools
        ):
            raise ValueError(_tool_table_mismatch(self.machine, program.tools))

    def next_setup(self, program, setup=None):
        """Go on with another setup of the same part on the same machine: leave the mode in force, take the spindle to
        the setup's index position, turn the joints, and place the program in its own frame. Returns two chunks, each
        None when nothing was written for it: the blocks that still belong to the last setup, and this one's."""
        if not self._begun or self.finished:
            raise ValueError('generic post lifecycle: begin/finish')
        self._check_tools(program)
        self.post.geometry_tolerance_mm = program.tolerance_mm
        self._rows, row = [], _Row([])
        last = self._begin_setup(program, setup or RotarySetup(), row)
        rows, self._rows = [*self._rows, row], []
        self._stamp(rows, program)
        return tuple(self._chunk(part) if any(r.lines for r in part) else None for part in (rows[:last], rows[last:]))

    def _stamp(self, rows, program):
        """The engine's own moves and brakes between setups go with the event that follows them."""
        header = replace(program, events=()).to_dict()
        digest = hashlib.sha256(json.dumps(header, sort_keys=True).encode()).hexdigest()
        for row in rows:
            if row.motion is not None or row.effects or row.joints is not None:
                row.event, row.digest = self._events_seen, digest
                row.operation = self._operation if row.motion is None else row.motion.operation

    def _flush(self, row):
        """The lines written so far, as a row of their own before what follows."""
        if row.lines:
            self._rows.append(_Row(row.lines))
            row.lines = []

    def _declared_start(self):
        """Where the crash model says the rotary joints stand at the program's start."""
        model = self.machine.crash_model
        start = None if model is None else getattr(model, 'initial_rotary_deg', None)
        return None if start is None or len(start) != len(self.kin.joints) else tuple(start)

    def _begin_setup(self, program, setup, row):
        """Returns how many of the rows written are still the last setup's."""
        kin, rw = self.kin, self.rw
        self.setup = setup
        name = program.id
        mode = setup.mode or 'joints'
        if mode not in rw.modes:
            raise ValueError(f'setup {name}: this dialect does not declare the {mode} mode ({", ".join(rw.modes)})')
        n = len(kin.joints)
        for given, what in ((setup.rotary_deg, 'rotary_deg'), (setup.start_rotary_deg, 'start_rotary_deg')):
            if given is not None and len(given) != n:
                raise ValueError(f'setup {name}: {what} needs {n} values, one for each joint in order')
        d = self.decoder
        first = not self.setups
        start = setup.start_rotary_deg or (self._declared_start() if first else None)
        if first and start is not None:
            d.rot = [self.post.grid_angle(v) for v in start]
            self._start_rot = tuple(d.rot)
        elif setup.start_rotary_deg is not None:
            raise ValueError(f'setup {name}: start_rotary_deg is where the joints stand at the program\'s start only')
        now = tuple(d.rot) if None not in d.rot else None
        target = setup.rotary_deg
        if target is None:
            target = kin.reach(tuple(program.frame.z), now)[0].rotary_deg
        else:
            _, axis = kin.pose((0, 0, 0), target, 0.0)
            if mode != 'tool_centre_point' and _between(axis, tuple(program.frame.z)) > math.radians(
                rw.axis_tolerance_deg
            ):
                raise ValueError(
                    f'setup {name}: rotary_deg {target} does not turn the tool along the setup\'s Z (the tool points '
                    f'along {tuple(round(v, 6) for v in axis)} in the part); leave it out to have it solved'
                )
        self.angles = tuple(self.post.grid_angle(v) for v in target)
        # Leaving the last mode is still the last setup's.
        self._leave(row)
        self._flush(row)
        last = len(self._rows)
        before = None if first else self.program
        self.program = program
        if not first:
            self._operation = 'index'
        self.setups.append(dict(id=name, rotary_deg=self.angles, mode=mode, events=[], blocks=[]))
        d.set_setup(program)
        # Where the program finds the tool, in this setup's coordinates, and
        # which it is (None: none yet).
        self.setups[-1].update(
            start_mm=d.tip or tuple(program.initial_position_mm), start_tool=None if d.active is None else d.active.tool
        )
        self.entered = False
        self._plan_at = tuple(program.initial_position_mm)
        self.mode = mode
        self._map = None
        # A mode that starts with the joints at zero turns them to the
        # setup's own angles after it has started.
        self._goal = self.angles
        # What the setup's upright moves are planned at, unless it stands on
        # a tilted axis of its own, or the part turns as its face or its round
        # is cut.
        upright = math.dist(d.setup_axis(self.angles), (0, 0, 1)) <= math.radians(rw.axis_tolerance_deg)
        upright = upright and self.turns_back and mode not in ('polar', 'cylindrical')
        self._setup_deg = d.upright_deg = self.angles if upright else None
        self._at_work = None
        if mode == 'tool_centre_point' and rw.tool_centre_at_zero:
            self.angles = (0.0,) * n
        hold = mode in ('joints', 'plane')
        now = tuple(d.rot) if None not in d.rot else None
        way = () if before is None else setup.index_moves
        opens = first and setup.goes_to_index
        turns = now is None or any(abs(a - b) > _SAME for a, b in zip(now, self.angles))
        place = None
        if first:
            self._opening_of, self._opens_deg = setup.opening, self.angles
            # Joints that have to turn already need a place that was given.
            if self.turns_back and not (turns and setup.index_position_mm is None):
                place = self._opening(setup)
        if place == 'tool_change':
            if turns:
                raise ValueError(
                    f'setup {name}: the tool change is where the rotary axes are named only when they stand at the '
                    "setup's angles as the program starts (start_rotary_deg): the plan has the tool there with the part "
                    'turned already'
                )
            self._opens_at_change = True
        elif place is not None:
            self._retract(row, place)
            self._turn(row, self.angles, named=True)
            self._named_first = True
        elif way or opens or turns:
            if setup.index_position_mm is None:
                raise ValueError(
                    f'setup {name}: the rotary axes turn to '
                    + ', '.join(f'{j.word} {a:g}' for j, a in zip(kin.joints, self.angles))
                    + ' degrees and no index_position_mm says where the spindle stands meanwhile: give the machine '
                    'X, Y, Z that are clear of the part for the whole turn'
                    + ('' if now is not None else ', or start_rotary_deg when they stand there at the program\'s start')
                )
            self._retract(row, setup.index_position_mm)
            self._index(row, way, before, hold)
        self._brake(row, [w for w in self._brakes if d.clamped[w] is not hold], hold)
        return last

    def _top(self):
        """The top of the machine's Z travel, where the machine declares it."""
        m = self.machine
        if m.crash_model is not None and m.crash_model.process == 'milling':
            return float(m.crash_model.axes[2].max_mm)
        return None if m.gauge_travel_mm is None else float(m.gauge_travel_mm[1][2] - self.kin.gauge_mm[2])

    def _opening(self, setup):
        """Where a program that begins with this setup names every rotary joint (``RotarySetup.opening``): machine X, Y
        and Z (None for one that stays), ``tool_change``, or None. Run again for the next part it finds them where the
        last run left them, so the words are there on the first run too, when they move nothing."""
        index, top = setup.index_position_mm, self._top()
        if setup.opening == 'none':
            return None
        if setup.opening == 'tool_change':
            if self.machine.tool_change_position_mode not in ('table', 'z_home'):
                raise ValueError(
                    'opening at the tool change needs a change that takes the spindle to a place of its own '
                    '(tool_change_position_mode table or z_home)'
                )
            return 'tool_change'
        if setup.opening == 'index' and index is None:
            # A machine may say it for a job, whose setup says where that is.
            raise ValueError('opening at the index position needs the index_position_mm')
        if index is not None and setup.opening != 'top':
            return index
        if top is None:
            if setup.opening == 'top':
                raise ValueError('opening at the top of Z needs the travel of the machine (Machine.crash_model)')
            return None
        return (*(index or (None, None))[:2], top)

    def _index(self, row, way, before, hold):
        """Turn the joints to the setup from the index position: in the order the job planned and proved (``way``, in
        the coordinates of the setup ``before``), or together, or one at a time where rapids are independent."""
        post, d = self.post, self.decoder
        if None not in d.rot and all(abs(a - b) <= _SAME for a, b in zip(d.rot, self.angles)):
            # The way to another setup on the same axis: nothing turns.
            return
        turns = [e for e in way if _turns(e)]
        n = len(self.kin.joints)
        goals = [tuple(post.grid_angle(math.degrees(v)) for v in e.axis.to_rad[:n]) for e in turns]
        if not turns or any(abs(a - b) > _SAME for a, b in zip(goals[-1], self.angles)):
            # Nothing was planned, or the mode starts with the joints at zero
            # and turns them itself.
            if way and not turns and self._goal == self.angles:
                # The setups stand alike, and a turning tool left the table elsewhere.
                self.angles = self._nearest(self.angles, d.rot)
            self._turn(row, self.angles)
            return
        start = tuple(post.grid_angle(math.degrees(v)) for v in turns[0].axis.from_rad[:n])
        if None not in d.rot and any(abs(a - b) > _SAME for a, b in zip(d.rot, start)):
            self._index_from_here(row, start, goals, turns[-1], before)
            return
        brakes = any(isinstance(e, RotaryClamp) for e in way)
        goals = iter(goals)
        for event in way:
            if isinstance(event, RotaryClamp):
                # A mode that turns the joints while it cuts keeps them free.
                if hold or not event.on:
                    self._brake(row, [event.joint], event.on)
            elif _turns(event):
                self._stands(event.curve.start, before)
                self._turn(row, next(goals), brakes=not brakes)
                self._stands(event.curve.end, before)

    def _index_from_here(self, row, start, goals, last, before):
        """The way to a setup for a table that a turning tool left elsewhere than at ``start``, where the job planned
        the way from: each joint goes to its goal from where it stands, in the planned order, and first those the plan
        does not turn, so that the rest is the way that was planned. An endless joint takes the nearest turn. The
        replay holds every one of these moves to the stock and the machine, as all the post adds."""
        d = self.decoder
        turned = [i for i, (a, b) in enumerate(zip(start, goals[-1])) if abs(a - b) > _SAME]
        aim = self._nearest(goals[-1], d.rot)
        steps, now = [[i for i in range(len(aim)) if i not in turned]], start
        for goal in goals:
            steps.append([i for i, (a, b) in enumerate(zip(now, goal)) if abs(a - b) > _SAME])
            now = goal
        for step in steps:
            target = tuple(aim[i] if i in step else v for i, v in enumerate(d.rot))
            if any(abs(a - b) > _SAME for a, b in zip(target, d.rot)):
                self._turn(row, target)
        self.angles = tuple(d.rot)
        self._stands(last.curve.end, before)

    def _nearest(self, target, now):
        """``target`` a whole number of turns on, for each joint as near ``now`` as its travel allows."""
        out = []
        for joint, goal, at in zip(self.kin.joints, target, now):
            turns = round((at - goal) / 360)
            low, high = joint.travel_deg or (-math.inf, math.inf)
            while turns and not low - _SAME <= goal + 360 * turns <= high + _SAME:
                turns -= 1 if turns > 0 else -1
            out.append(self.post.grid_angle(goal + 360 * turns))
        return tuple(out)

    def _stands(self, tip, before):
        """The program has the tool where the job planned it on the way: ``tip`` in the setup ``before``'s
        coordinates."""
        d, f = self.decoder, before.frame
        gauge = d._gauge()
        if gauge is None:
            raise ValueError('the way to the next setup is planned for the tool in the spindle, and there is none')
        planned = _add(f.origin_mm, _combine(_axes(f), tip))
        part, _ = self.kin.pose(d.q, d.rot, gauge)
        # The rotary words are rounded: a turn is off by that at the tool's
        # distance from the joint.
        _, reach = _joints_bound(self.kin, d.q, d.rot, d.q, d.rot, gauge)
        allowed = self.machine.tolerance_mm + sum(reach) * math.radians(0.5 * 10**-self.rw.decimals)
        gap = math.dist(part, planned)
        if gap > allowed:
            raise ValueError(
                f'the program has the tool {gap:.6f} mm from where the job planned it on the way to setup '
                f'{self.program.id}: post the program for the index_position_mm and the tool it was planned with'
            )

    def _brake(self, row, joints, on):
        """Work the brakes of ``joints``, each read back from the machine's own code."""
        for word in joints:
            event = RotaryClamp(word, on)
            self._flush(row)
            part = _Row([], effects=[event.to_dict()])
            read = self._own(part, self.post.block(self.post.on_rotary_clamp, event), brakes=True)
            if read != [event]:
                raise ValueError(
                    f'the program does not {"engage" if on else "release"} the brake of {word} '
                    + ('for the cut' if on else 'before the joint turns')
                )
            self.setups[-1]['events'].append(event)
            self._rows.append(part)

    def _context(self, kind='rapid', feed=None):
        return dict(id=self._motion_id + 1, operation=self._operation, kind=kind, feed=feed)

    _operation = 'index'

    def _own(self, row, lines, q=None, rotary=None, kind='rapid', mode=None, brakes=False):
        """Lines the engine adds for itself (retracts, turns, approaches), read back and held to where they are meant
        to go. Returns the brakes they work, where ``brakes`` are expected."""
        d = self.decoder
        context = self._context(kind)
        worked = []
        for event in d.read(lines, context):
            if isinstance(event, WorkOffset) and event.number == self.machine.work_offset:
                continue
            if brakes and isinstance(event, RotaryClamp):
                worked.append(event)
                continue
            if not isinstance(event, Motion):
                raise ValueError(f'the post wrote {type(event).__name__} among its own moves')
        row.lines.extend(lines)
        for b in d.blocks:
            # A machine position is exact until a block commands the axis through the work offset.
            if b.machine_mm is not None:
                self.post._placed = tuple(v is not None or k for v, k in zip(b.machine_mm, self.post._placed))
        self._take_blocks(row, d.blocks)
        tolerance = self.machine.tolerance_mm
        if q is not None:
            if None in d.q or math.dist(d.q, q) > tolerance:
                raise ValueError(f'the program puts the machine at {tuple(d.q)}, not at {tuple(q)}')
        if rotary is not None:
            self._same_angles(tuple(d.rot), rotary)
        if mode is not None and d.mode != mode:
            raise ValueError(f'the program is in the {d.mode} mode where the {mode} mode was to start')
        return worked

    def _same_angles(self, read, planned):
        for j, a, b in zip(self.kin.joints, read, planned):
            if a is None or abs(a - b) > self.rw.axis_tolerance_deg:
                raise ValueError(
                    f'the program turns {j.word} to {a} degrees, not to {b:g}'
                    + (
                        ': the same direction, a whole turn away, which would wind the table round'
                        if a is not None and abs((a - b + 180) % 360 - 180) <= self.rw.axis_tolerance_deg
                        else ''
                    )
                )

    def _take_blocks(self, row, blocks):
        """Record the engine's own moves; each takes the lines written so far."""
        record = self.setups[-1]
        for b in blocks:
            self._check_block(b)
            record['blocks'].append(b)
            lines, row.lines = row.lines, []
            if b.motion is None:
                # No tool yet, so no tip: the joints alone.
                self._rows.append(_Row(lines, joints=(b.end, b.rotary_end, b.independent)))
                continue
            self._motion_id += 1
            record['events'].append(replace(b.motion, id=self._motion_id))
            self._rows.append(
                _Row(
                    lines,
                    motion=record['events'][-1],
                    deviation=0.0,
                    seconds=b.seconds,
                    machine_mm=b.machine_mm,
                    offset_turns=b.offset_turns,
                )
            )

    def _cancel_length(self, row):
        """Where the control's machine moves and tool changes want no length offset in force."""
        d, post = self.decoder, self.post
        if d.mode == 'joints' and d.comp != 'off' and post.cancels_length and None not in d.q:
            self._own(row, post.block(post.on_length_off, self._control_words()), q=tuple(d.q))

    def _retract(self, row, position):
        """To the index position in machine coordinates, Z first. An axis given as None stays."""
        d, post = self.decoder, self.post
        self._cancel_length(row)
        position = tuple(None if v is None else float(v) for v in position)
        steps = [(2,), (0,), (1,)] if self.rw.rapids == 'independent' else [(2,), (0, 1)]
        if d.q[2] is not None and position[2] < d.q[2] - _SAME:
            # The index position is lower than where the spindle stands: over
            # it first, then down.
            steps = [*steps[1:], steps[0]]
        for axes in steps:
            axes = tuple(i for i in axes if position[i] is not None)
            if any(d.q[i] is None or abs(d.q[i] - position[i]) > _SAME for i in axes):
                self._own(row, post.block(post.on_machine_move, axes, [position[i] for i in axes]))
        named = [(q, p) for q, p in zip(d.q, position) if p is not None]
        if any(q is None for q, _ in named) or math.dist(*zip(*named)) > self.machine.tolerance_mm:
            raise ValueError(f'the retract ends at {tuple(d.q)}, not at the index position {position}')

    def _turn(self, row, target, brakes=True, named=False):
        """The rotary joints to ``target`` while the spindle stands clear, brakes off (``brakes=False``: they were
        worked already). Where rapids are independent the joints turn one after the other: together they would pass
        angles no line describes. ``named``: the joints that stand there already are named too, for the next run."""
        d, post = self.decoder, self.post
        single = self.rw.rapids == 'independent'
        if brakes:
            self._brake(row, [w for w in self._brakes if d.clamped[w] is not False], False)
        if None in d.rot:
            words = [post.rotary_word(j.word, a, 0.0) for j, a in zip(self.kin.joints, target)]
            if any(self.rw.reading_of(i) != 'linear' for i in range(len(target))):
                raise ValueError(
                    'this control turns a rotary axis from where it stands: give start_rotary_deg, the angles at the '
                    'start of the program'
                )
            for group in [[i] for i in range(len(words))] if single else [list(range(len(words)))]:
                self._own(row, post.block(post.on_turn, [words[i] for i in group]))
                if named:
                    self._say_ways(row, group)
            self._same_angles(tuple(d.rot), target)
            return
        start = tuple(d.rot)
        # A word is read within a turn (or half of one): a longer way is
        # written in parts.
        parts = post.cuts(start, target)
        for k in range(1, parts + 1):
            goal = target if k == parts else tuple(post.grid_angle(v) for v in _mix(start, target, k / parts))
            moving = [i for i, (a, b) in enumerate(zip(goal, d.rot)) if named or abs(a - b) > _SAME]
            for group in [[i] for i in moving] if single else [moving]:
                if not group:
                    continue
                words = [post.rotary_word(self.letters[i], goal[i], d.rot[i]) for i in group]
                reached = tuple(goal[i] if i in group else v for i, v in enumerate(d.rot))
                self._own(row, post.block(post.on_turn, words), rotary=reached)
                if named:
                    self._say_ways(row, group)

    def _say_ways(self, row, group):
        """Record which way the opening block just written turns the joints ``group``, as it was read, and one that moved
        nothing as the move it is on the next run."""
        d = self.decoder
        unnamed = [self.letters[i] for i in group if d.turned_by[i] is None]
        if unnamed:
            raise ValueError(
                f'the program names no angle for {" and ".join(unnamed)} before the tool first comes down: run again '
                'for the next part, it finds the rotary axes where the last run left them'
            )
        if row.lines:
            self._rows.append(_Row(row.lines, joints=((None, None, None), tuple(d.rot), False)))
            row.lines = []
        self._rows[-1].ways = tuple(d.turned_by)
        d.turned_by = [None] * len(self.letters)

    def _leave(self, row, retract=True):
        """Leave the mode in force, if any."""
        d, post = self.decoder, self.post
        if d.mode == 'joints' and d.comp == 'off':
            return
        if post.feed_mode == 'inverse':
            self._own(row, post.block(post.on_feed_mode, 'per_minute'))
        if d.mode == 'tool_centre_point' and self.rw.tool_centre_at_zero and any(d.rot):
            self._retract_in_tip_mode(row)
            self._turn_in_tip_mode(row, (0.0,) * len(d.rot))
        elif retract and not post.leaves_before_retract and self.setup.index_position_mm and d.mode == 'plane':
            self._retract(row, self.setup.index_position_mm)
        if d.mode != 'joints':
            q = tuple(d.q)
            lines = post.block(post.leave_mode, d.mode, self._control_words())
            self._own(row, lines, q=q, mode='joints')
        if post.feed_mode == 'inverse':
            # The turn back to zero was timed.
            self._own(row, post.block(post.on_feed_mode, 'per_minute'))

    def _control_words(self):
        """The gauge point's position in the mode in force with its length offset cancelled."""
        d = self.decoder
        if d.mode in ('cylindrical', 'polar') or d.table_plane:
            return None
        point, _ = self.kin.pose(d.q, d.rot, 0.0)
        if d.mode == 'plane':
            origin, columns = self._plane()
            return _components(columns, _sub(_combine(_axes(self.kin.part_to_machine), point), origin))
        o, g = self.kin.part_to_machine.origin_mm, self.kin.gauge_mm
        return tuple(q + b - a for q, a, b in zip(d.q, o, g))

    def _plane(self):
        """The setup's frame in the work offset's coordinates: the part's, turned as the part lies on the table."""
        axes = _axes(self.kin.part_to_machine)
        f = self.program.frame
        return _combine(axes, f.origin_mm), tuple(_combine(axes, c) for c in _axes(f))

    # Placing a fixed-axis setup's coordinates in the program's words.

    def _word_map(self):
        """(columns, shift) that take setup coordinates to words. The columns come from the engine's own joints."""
        if self.mode == 'plane' and not self.decoder.table_plane:
            return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0)
        kin, d = self.kin, self.decoder
        gauge = d._gauge()
        f = self.program.frame
        step = 1024.0
        rot = tuple(d.rot)

        def at(p):
            return kin.linear(_add(f.origin_mm, _combine(_axes(f), p)), rot, gauge)

        base = at((0.0, 0.0, 0.0))
        columns = []
        for i in range(3):
            c = tuple(v / step for v in _sub(at(tuple(step * (i == k) for k in range(3))), base))
            columns.append(tuple(float(round(v)) if abs(v - round(v)) <= 1e-12 else v for v in c))
        if d.table_plane:
            shift = _sub(base, kin.linear((0.0, 0.0, 0.0), rot, gauge))
        else:
            o, g = kin.part_to_machine.origin_mm, kin.gauge_mm
            shift = tuple(q + b - a for q, a, b in zip(base, o, g))
            if not self.rw.length_in_program:
                shift = (shift[0], shift[1], shift[2] - gauge)
        return tuple(columns), tuple(shift)

    def _to_words(self, p):
        columns, shift = self._map
        return _add(shift, _combine(columns, p))

    def _upright(self):
        """Whether the setup's Z is the words' Z: arcs and cycles are then written as in three axes."""
        if self.mode not in ('joints', 'plane') or self.rw.length_in_program:
            return False
        return math.dist(self._map[0][2], (0, 0, 1)) <= _SAME

    def _enter(self, row, start):
        """Start the setup's mode with the active tool and come to ``start`` (setup coordinates)."""
        d = self.decoder
        if d.active is None or d.tip is None:
            raise ValueError('NC motion with unknown attribution/tool/length/offset')
        zero_first = self.mode == 'tool_centre_point' and self.rw.tool_centre_at_zero and any(self._goal)
        if zero_first and self.setup.index_position_mm is None:
            raise ValueError(
                'this control starts the tool centre point mode with the rotary axes at 0: give the setup an '
                'index_position_mm where they can turn'
            )
        if zero_first:
            self._retract(row, self.setup.index_position_mm)
        if self.mode == 'tool_centre_point' and self.rw.tool_centre_at_zero and any(d.rot):
            self._turn(row, (0.0,) * len(d.rot))
        self.entered = True
        if self.mode in ('polar', 'cylindrical'):
            self._enter_on_part(row, start)
            return
        self._start_mode(row, self.mode)
        if self.rw.length_in_program and self.mode == 'joints':
            self._premise(
                'the tool lengths are in the program (length_in_program): it is right only for the declared gauge '
                'lengths, and must be posted again when a tool is measured anew'
            )
        self._map = None
        if zero_first:
            self._state(row, d.tip)
            self._turn_in_tip_mode(row, self._goal)
        if self.mode in ('joints', 'plane'):
            self._map = self._word_map()
        self._approach(row, start)

    def _start_mode(self, row, mode):
        """The words that start a mode with the active tool, the machine standing still."""
        d, post = self.decoder, self.post
        if mode == 'joints' and d.mode == 'joints' and d.comp != 'off':
            return
        origin, columns = self._plane()
        entry = ModeEntry(mode, d.active.length_register, tuple(d.rot), origin, columns, self.setup.cylinder_radius_mm)
        q = tuple(d.q)
        lines = post.block(post.enter_mode, entry)
        if lines:
            # A length word kept for the first position block (FANUC) starts
            # the mode there.
            self._own(row, lines, q=q, mode=None if post.prefix else mode)

    def _enter_on_part(self, row, start):
        """The cylinder and the face take feed moves only: the tool comes to the setup's start on explicit joints, and
        the mode starts there."""
        d, rw = self.decoder, self.rw
        mode, self.mode = self.mode, 'joints'
        if mode == 'polar':
            # The start of the figure under the tool, on machine X.
            f = self.program.frame
            part = _add(f.origin_mm, _combine(_axes(f), start))
            rot, gauge = tuple(d.rot), d._gauge()
            x, y, _ = _sub(self.kin.linear(part, rot, gauge), self.kin.linear((0.0, 0.0, 0.0), rot, gauge))
            up = math.copysign(1.0, self.kin.joints[0].axis[2])
            goal = (self.post.grid_angle(rot[0] - math.degrees(math.atan2(y, x)) / up),)
            if abs(goal[0] - rot[0]) > _SAME:
                if self.setup.index_position_mm is None:
                    raise ValueError(
                        f'{self._operation}: the part turns so that the face\'s first point lies under the tool, and '
                        'no index_position_mm says where the spindle stands meanwhile'
                    )
                self._retract(row, self.setup.index_position_mm)
                self._turn(row, goal)
        self._start_mode(row, 'joints')
        self._map = self._word_map()
        self._approach(row, start)
        self.mode = mode
        if mode == 'polar':
            zero = rw.option('polar_zero_deg')
            self._face_angles = tuple(d.rot) if zero is None else (float(zero),)
            self._face_sense = rw.declared('polar_sense', '1 when the second word points along machine +Y, else -1')
        self._start_mode(row, mode)

    @property
    def premises(self):
        return tuple(self.report['premises'])

    def _premise(self, text):
        if text not in self.report['premises']:
            self.report['premises'].append(text)

    def _state(self, row, tip):
        """Write the present position in full: a mode's first position, or the words its start belongs to."""
        self._move_own(row, tip, (0, 1, 2))

    def _approach(self, row, start):
        """From the index position to the setup's start: level over it, then down along the tool; up first when the
        start is higher."""
        d, post = self.decoder, self.post
        here = d.tip
        if math.dist(here, start) <= self.machine.tolerance_mm:
            if post.prefix or d.unstated:
                if post.states_xy_then_z and d.table_plane:
                    self._move_own(row, start, (0, 1))
                    self._move_own(row, start, (2,))
                else:
                    self._state(row, start)
            return
        axis = d.setup_axis()
        height = _dot(_sub(here, start), axis)
        side = start if height >= 0 else here
        over = tuple(p + abs(height) * a for p, a in zip(side, axis))
        split = post.states_xy_then_z and d.table_plane
        if split:
            if height < 0:
                self._move_own(row, over, (2,))
            self._move_own(row, over, (0, 1))
            self._come_down(start, row)
            self._move_own(row, start, (2,))
            return
        if math.dist(over, here) > _SAME or post.prefix or d.unstated:
            self._move_own(row, over, (0, 1, 2))
        if math.dist(over, start) > _SAME:
            self._come_down(start, row)
            self._move_own(row, start, (0, 1, 2))

    def _move_own(self, row, tip, axes, hold=True, feed_mm_min=None):
        """A clear move of the engine's own to a tip position, at the present angles: a rapid where that runs straight,
        or at ``feed_mm_min``."""
        d, post = self.decoder, self.post
        words = self._words_for(tip)
        if hold and not post.prefix:
            # (With a length word waiting, the block names what the length is taken in.)
            kept = self._kept(words)
            axes = tuple(i for i in axes if not kept[i]) or axes
        moved = sum(abs(words[i] - d.position[i]) > _SAME for i in axes)
        # One word is one machine axis only where the words are machine
        # directions; that rapid is straight on any control.
        single = moved <= 1 and not post.prefix and (self.mode == 'joints' or d.table_plane)
        rapid = feed_mm_min is None and (single or self._rapid_runs_straight())
        if feed_mm_min is not None:
            feed_mm_min = self._at_most(
                post.feed_word, min(feed_mm_min, self._clear_feed()), self.machine.max_feed_mm_min
            )
        feed = None if rapid else post.feed_word(self._clear_feed() if feed_mm_min is None else feed_mm_min)
        if not rapid and post.feed_mode == 'inverse':
            self._own(row, post.block(post.on_feed_mode, 'per_minute'))
        lines = post.block(post.on_straight, rapid, axes, [words[i] for i in axes], (), feed)
        self._own(row, lines, mode=self.mode)
        if d.tip is None or math.dist(d.tip, tip) > self.machine.tolerance_mm:
            raise ValueError(f'the approach ends at {d.tip}, not at {tuple(tip)}')

    def _rapid_runs_straight(self):
        if self.rw.rapids != 'linear' or self.mode in ('polar', 'cylindrical'):
            return False
        return self.mode != 'tool_centre_point' or self.rw.tool_centre_rapids

    def _clear_feed(self):
        m = self.machine
        if m.traverse_feed_mm_min is not None:
            return m.traverse_feed_mm_min
        feed = min(m.rapid_mm_min, m.max_feed_mm_min)
        return self._at_most(self.post.feed_word, feed, m.max_feed_mm_min)

    def _words_for(self, tip, q=None, rotary=None):
        """The program's X Y Z for a tip position (setup coordinates) at rotary angles (the present ones); ``q``, the
        joints the lowering solved, where the words are the joints."""
        if self.mode == 'tool_centre_point':
            f = self.program.frame
            part = _add(f.origin_mm, _combine(_axes(f), tip))
            return self.post.tip_words(part, rotary or tuple(self.decoder.rot), self.decoder._gauge())
        if q is not None:
            o, g = self.kin.part_to_machine.origin_mm, self.kin.gauge_mm
            length = 0.0 if self.rw.length_in_program else self.decoder._gauge()
            return (q[0] + g[0] - o[0], q[1] + g[1] - o[1], q[2] + g[2] - o[2] - length)
        return self._to_words(tip)

    def _turn_in_tip_mode(self, row, target):
        """Turn the joints with the tool standing clear while the tool centre point mode is on: the tip is walked
        round in steps so that the machine's X Y Z stay where they are."""
        d, post = self.decoder, self.post
        q, gauge = tuple(d.q), d._gauge()
        start = tuple(d.rot)
        steps = max(1, math.ceil(max(abs(a - b) for a, b in zip(start, target)) / _INDEX_STEP_DEG))
        for k in range(1, steps + 1):
            goal = target if k == steps else tuple(post.grid_angle(v) for v in _mix(start, target, k / steps))
            part, _ = self.kin.pose(q, goal, gauge)
            tip = d.to_setup(part)
            least = max(60 * abs(a - b) / j.max_rate_deg_min for j, a, b in zip(self.kin.joints, goal, d.rot))
            run, _ = _linear_bound(self.kin, self.kin.pose(d.q, d.rot, gauge)[0], d.rot, part, goal, gauge)
            seconds = max(least, 60 * run / self._clear_feed())
            words = self._words_for(tip, rotary=goal)
            rotary = [
                post.rotary_word(j.word, a, b) for j, a, b in zip(self.kin.joints, goal, d.rot) if abs(a - b) > _SAME
            ]
            self._next_angles = goal
            if self.machine.max_normal_accel_mm_s2 is not None:
                least = max(least, self._bend_seconds(self._from_here(self._written_state(words, tip))))
                seconds = max(seconds, least)
            room = seconds / least if least > 0 else math.inf
            lines = self._timed_lines(row, words, rotary, seconds, tip, room=room)
            self._own(row, lines, rotary=goal)
            if math.dist(d.tip, tip) > self.machine.tolerance_mm:
                raise ValueError('the turn in the tool centre point mode does not keep the tool where it stands')

    def _retract_in_tip_mode(self, row):
        """To the index position with the mode still on and the joints still: the same straight lines."""
        position = self.setup.index_position_mm
        if position is None:
            raise ValueError(
                'this control leaves the tool centre point mode with the rotary axes at 0: give the setup an '
                'index_position_mm where they can turn'
            )
        d = self.decoder
        gauge = d._gauge()
        q = tuple(d.q)
        steps = [(q[0], q[1], position[2]), tuple(position)]
        if position[2] < q[2]:
            steps[0] = (position[0], position[1], q[2])
        for goal in steps:
            if math.dist(d.q, goal) > _SAME:
                self._move_own(row, d.to_setup(self.kin.pose(goal, d.rot, gauge)[0]), (0, 1, 2))

    # Straight blocks with a time.

    # Whether the F of the last timed block was taken down a step, for
    # `_check_time`.
    _stepped_down = False

    def _at_most(self, write, asked, highest):
        """What to ask ``write`` for, a post's word for a feed per minute, to say ``asked``: the word is the nearest
        step, and where that is over ``highest`` it is to be the next step down, as inverse time is rounded."""
        inch = self.machine.output_units == 'inch' and write != self.post.angular_feed_word
        unit = 25.4 if inch else 1.0
        value = float(write(asked)[len(self.machine.dialect.feed_word) :]) * unit
        if value <= highest * (1 + 1e-10):
            return asked
        return value - sum(self.post.feed_rounding('per_minute')) * unit

    def _timed_lines(self, row, words, rotary, seconds, tip, speed=None, room=math.inf, axes=(0, 1, 2)):
        """A G1 block to ``tip`` that takes ``seconds``: by inverse time where the control has it, else by its feed rule
        from the way between the words as they are written, which is the way the control times. ``speed``: of a block
        that turns no joint, whose F is that speed whatever the words round to. ``room``: how many times faster than
        that the block may run before it breaks a limit of the machine. ``axes``: the linear ones it names."""
        post, rw, d = self.post, self.rw, self.decoder
        self._stepped_down = False

        def per_minute(write, asked):
            kept = self._at_most(write, asked, asked * room)
            self._stepped_down = kept != asked
            return write(kept)

        letters = axes
        turned = bool(rotary)
        if self.mode == 'cylindrical':
            letters = self._surface_axes(words)
        planned, words = words, [words[i] for i in letters]
        written = self._written(letters, words)
        along = math.dist(written, [d.position[i] for i in letters])
        if speed is not None:
            if post.feed_mode != 'per_minute':
                self._own(row, post.block(post.on_feed_mode, 'per_minute'))
            feed = per_minute(post.feed_word, speed)
        elif self._surface_feed():
            # F is the speed on the surface the words unwrap.
            turn = math.radians(sum(abs(a - b) for a, b in zip(self._next_angles, d.rot)))
            feed = per_minute(post.feed_word, 60 * math.hypot(along, turn * post.cylinder['radius']) / seconds)
        elif turned and rw.inverse_time is not None:
            if post.feed_mode != 'inverse':
                self._own(row, post.block(post.on_feed_mode, 'inverse'))
            per = 60 / seconds if rw.inverse_time == 'minutes' else 1 / seconds
            text, value = post.inverse_word(min(per, rw.inverse_time_max))
            if value <= 0:
                raise ValueError(f'a block of {seconds:g} s is longer than this control\'s inverse time can say')
            feed = text
        else:
            if post.feed_mode != 'per_minute':
                self._own(row, post.block(post.on_feed_mode, 'per_minute'))
            if self.mode == 'tool_centre_point':
                along = math.dist(self._written_tip(tip, planned, written), d.tip)
            feed = per_minute(*self._per_minute(along, rotary, seconds, d))
        return post.block(post.on_straight, False, letters, list(words), tuple(rotary), feed)

    def _written(self, letters, values):
        """Positions as the control reads them from the words they are written in."""
        d = self.machine.dialect
        names = [d.axes[i] for i in letters]
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        out = []
        for i, name, word in zip(letters, names, self.post.words(names, list(values))):
            value = float(word[len(name) :]) * unit
            out.append(value / 2 if i == 0 and d.x_diameter else value)
        return out

    def _written_tip(self, tip, words, written):
        """Where the tip is (setup coordinates) by tool centre point words ``written`` for ``words``, which say
        ``tip``. The words are the tip in turned axes: their difference is as long as the tip's."""
        rotary, gauge, frame = self._next_angles, self.decoder._gauge(), _axes(self.program.frame)
        zero = self.post.tip_words((0.0, 0.0, 0.0), rotary, gauge)
        off = _sub(written, words)
        part = [
            _dot(_sub(self.post.tip_words(e, rotary, gauge), zero), off)
            for e in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        ]
        return _add(tip, _components(frame, part))

    def _surface_feed(self):
        return self.mode == 'cylindrical' and self.rw.option('cylinder_feed') == 'surface'

    def _surface_axes(self, words):
        """The machine axes the cylinder mode writes; the one across the cylinder stands on its centre line."""
        d, axes = self.decoder, self.post.cylinder['axes']
        for i in range(3):
            if i not in axes and abs(words[i] - d.position[i]) > self.machine.tolerance_mm:
                raise ValueError(
                    f'{self._operation}: the cylinder mode keeps machine {"XYZ"[i]} on the centre line, and this pass '
                    "moves it: post the setup in the 'joints' mode"
                )
        return axes

    def _per_minute(self, length, rotary, seconds, d):
        """(the post's word for it, the feed per minute that gives a block ``seconds``)."""
        post, rw = self.post, self.rw
        tip_mode = self.mode == 'tool_centre_point'
        if not rotary:
            return post.feed_word, 60 * length / seconds
        if tip_mode and not rw.tool_centre_per_minute or not tip_mode and rw.per_minute is None:
            raise ValueError(
                'this control\'s feed per minute for a block that turns a rotary axis is not declared, nor its inverse '
                'time: declare inverse_time (G93) in rotary_words'
            )
        turned = math.sqrt(sum((a - b) ** 2 for a, b in zip(self._next_angles, d.rot)))
        if rw.per_minute == 'root_sum' and not tip_mode:
            return post.angular_feed_word, 60 * math.hypot(length, turned) / seconds
        if length > _SAME:
            return post.feed_word, 60 * length / seconds
        if rw.per_minute != 'linear_axes':
            raise ValueError('a block that only turns the tool needs inverse time (G93) on this control')
        return post.angular_feed_word, 60 * turned / seconds

    # Events.

    def consume(self, events, *, cancel=None):
        raise ValueError('a machine with rotary axes posts through consume_events')

    def start(self, event, *, cancel=None):
        raise ValueError('a machine with rotary axes posts through consume_events')

    def drain(self, max_segments=64, *, cancel=None):
        raise ValueError('a machine with rotary axes posts through consume_events')

    def consume_events(self, events, *, cancel=None):
        """Yield checked chunks, one bounded group of events each."""
        if not self._begun or self.finished:
            raise ValueError('generic post lifecycle: begin/finish')
        self._cancel = cancel
        turning = []
        for source in events:
            self._stop_if_cancelled()
            if isinstance(source, PoseBlock):
                yield from self._flush_turning(turning)
                yield from self._numbered(lambda s=source: self._given_pose(s), source.motion.to_dict())
                continue
            data = _event_data(source)
            event = _typed(data)
            if isinstance(event, Motion) and event.axis is not None:
                if turning and (
                    turning[0][0].tool != event.tool
                    or self._starts_upright(event, turning[-1][0])
                    or len(turning) >= 256
                    and not _goes_on(turning[-1][0], event)
                    and self._parts_after(turning[-1][0])
                ):
                    yield from self._flush_turning(turning)
                turning.append((event, data))
                continue
            yield from self._flush_turning(turning)
            yield from self._numbered(lambda e=event: self._event(e), data)
        yield from self._flush_turning(turning)

    def _starts_upright(self, motion, before):
        """Whether another operation starts here with the tool standing along the setup's Z, on a table that may have to
        be turned back first (``_back_to_setup``)."""
        return (
            motion.operation != before.operation
            and len(self.kin.joints) > 1
            and isinstance(motion.axis, AxisTurn)
            and math.dist(motion.axis.start, (0, 0, 1)) <= _SAME
        )

    def _parts_after(self, motion):
        """Whether the moves up to this one may be lowered without those that follow. Which whole turn the joint next to
        the work is on, and which way the other tilts, are chosen with the tool along that joint's axis only, for all the
        moves up to the next such place: where either has an end they are lowered together, or it runs out on a way
        chosen without them."""
        joints = self.kin.joints
        if len(joints) < 2 or all(j.travel_deg is None for j in joints):
            return True
        outer = joints[1] if joints[1].side == 'work' else joints[0]
        axis = _axis_end(motion, self, 1.0)
        for place in (self.program.frame, self.kin.part_to_machine):
            axis = [sum(axis[i] * v[k] for i, v in enumerate((place.x, place.y, place.z))) for k in range(3)]
        about = _unit(outer.axis)
        # The engine's own limit for the tool being along it (`AT_POLE`).
        return math.hypot(*(axis[i - 2] * about[i - 1] - axis[i - 1] * about[i - 2] for i in range(3))) <= 1e-9

    def _flush_turning(self, turning):
        if not turning:
            return
        motions = [e for e, _ in turning]
        first = turning[0][1]
        turning.clear()

        def work():
            begins, axis = self._begins(motions[0]), motions[0].axis
            self._at_work = motions[-1].operation
            upright = isinstance(axis, AxisTurn) and math.dist(axis.start, (0, 0, 1)) <= _SAME
            if begins and upright:
                self._back_to_setup()
            if not self.entered:
                if not upright or self._setup_deg is None:
                    self._first_pose(motions[0])
                self._ready(motions[0].curve.start)
            self._pose_blocks(self._lower(motions))

        yield from self._numbered(work, first)

    def _given_pose(self, block):
        if not self.entered:
            self._turn_to_start(block.motion, block.joints[0][1])
        self._at_work = block.motion.operation
        self._pose_blocks([block])

    def _numbered(self, work, data):
        """One source event (or one lowered run): its rows, in chunks of at most 64 checks."""
        self._rows = []
        index = self._events_seen
        digest = hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()
        motion = data.get('motion') if data.get('kind') == 'motion' else None
        source = motion['id'] if motion else None
        if motion:
            self._operation = motion['operation']
        work()
        rows, self._rows = self._rows, []
        for row in rows:
            row.event, row.digest = index, digest
            row.source = source
            if row.motion is not None:
                row.operation = row.motion.operation
        self._events_seen += 1
        for k in range(0, len(rows), 64):
            yield self._chunk(rows[k : k + 64], carried=self._carried if k else None)

    def _event(self, event):
        if isinstance(event, Motion):
            return self._fixed(event)
        if isinstance(event, ToolChange):
            return self._tool_change(event)
        if isinstance(event, Cycle):
            return self._cycle(event)
        return self._control(event)

    def _control(self, event):
        post, d = self.post, self.decoder
        mapped = event
        if isinstance(event, Probe):
            return self._probe(event)
        if isinstance(event, SpindleOrient):
            columns, _ = self._map or self._word_map()
            turn = math.degrees(math.atan2(columns[0][1], columns[0][0]))
            mapped = SpindleOrient(event.edge_angle_deg + turn)
        name = 'on_' + _event_data(event)['kind']
        post.position_mm = d.position
        if self.mode != 'joints':
            # The words are not the machine's own axes.
            post._placed = (False, False, False)
        lines = post.write_block(name, mapped)
        read = d.read(lines, None)
        _same_control(mapped, read, self.machine)
        if isinstance(event, CutterCompensation) and not lines:
            self._pending = event
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row(lines, effects=[e.to_dict() for e in read] or [event.to_dict()]))

    _pending = None
    # Whether the tool is still to come down for the first time: as the
    # program is written, and as it is read back.
    _starts = _unread = False
    # Where the rotary axes were said to stand as the program starts.
    _start_rot = None

    def _rest_on_angles(self):
        """A program run again finds the rotary axes where the last run left them. One that was told where they stand
        turns only those that have to go elsewhere: an axis it has not turned by its first cut, and that ends at
        another angle, has to be put back before the next part."""
        start, end = self._start_rot, self.decoder.rot
        if start is None or None in end or self._named_first:
            return
        turned = set()
        for b in (b for s in self.setups for b in s['blocks']):
            if b.motion is not None and b.motion.kind not in _TRAVERSES:
                break
            if None not in (*b.rotary_start, *b.rotary_end):
                turned |= {i for i, (x, y) in enumerate(zip(b.rotary_start, b.rotary_end)) if abs(x - y) > _SAME}

        def apart(i, x, y):
            # Whole turns on it is at the same angle, but a control that takes the word on its endless scale unwinds
            # them, in whatever block names the axis first.
            linear = self.rw.reading_of(i) == 'linear'
            return abs(y - x if linear else (y - x + 180) % 360 - 180) > _SAME

        left = [i for i, (x, y) in enumerate(zip(start, end)) if i not in turned and apart(i, x, y)]
        if left:
            words = [self.kin.joints[i].word for i in left]
            self._premise(
                f'the program does not turn {" and ".join(words)} before its first cut, and ends at '
                f'{" ".join(f"{w}{end[i]:g}" for w, i in zip(words, left))}: every time it is run the machine must '
                f'stand at {" ".join(f"{w}{start[i]:g}" for w, i in zip(words, left))} as it starts '
                "(RotarySetup.start_rotary_deg, or the crash model's initial_rotary_deg). Turn it back before the next "
                'part'
                + (
                    ': the program names it nowhere, since the turn back is not shown clear of the machine and the next '
                    'blank there, or was not to be made (RotarySetup.opening)'
                    if self._opening_of == 'none'
                    else ', or give the first setup its index_position_mm: the program then turns every rotary axis '
                    'there itself'
                )
            )

    def _probe(self, event):
        """A probing cycle stores what it measured in the work offset, which is the part's place with the table at
        zero: only there are the measured directions the offset's own."""
        post, d = self.post, self.decoder
        self._back_to_setup()
        self._ready(self._plan_at)
        if self.mode != 'joints' or any(d.rot) or self._map[1] != (0.0, 0.0, 0.0):
            raise ValueError(
                f'{self._operation}: a probing cycle corrects the work offset, which places the part with every '
                'rotary axis at 0: on a turned table the error would go to the wrong axes. Probe in a setup in the '
                'part\'s own frame with the table at 0'
            )
        self._come_down()
        post.position_mm = d.position
        lines = post.write_block('on_probe', event)
        read = d.read(lines, {'probe': event.to_dict()})
        if len(read) != 1 or not _close(read[0].to_dict(), event.to_dict(), self.machine.tolerance_mm):
            raise ValueError(f'the probing cycle was read as {read}')
        self._cycle_row = self._events_seen
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row(lines, effects=[read[0].to_dict()], opens=True))

    def _tool_change(self, event):
        post, d = self.post, self.decoder
        row = _Row([])
        self._leave(row, retract=False)
        self.entered = False
        self._map = None
        self._plan_at = tuple(event.position_after_mm)
        self._cancel_length(row)
        lines = post.write_block('on_tool_change', event)
        read = d.read(lines, None)
        if (
            len(read) != 1
            or not isinstance(read[0], ToolChange)
            or (read[0].tool, read[0].number, read[0].length_register)
            != (event.tool, event.number, event.length_register)
        ):
            raise ValueError(f'the program changes to {read}, not to tool {event.tool!r} (T{event.number})')
        row.lines.extend(lines)
        self.setups[-1]['events'].append(read[0])
        row.effects = [read[0].to_dict()]
        self._rows.append(row)
        if self._opens_at_change:
            self._opens_at_change, self._named_first = False, True
            row = _Row([])
            self._turn(row, self.angles, named=True)
            hold = self.mode in ('joints', 'plane')
            self._brake(row, [w for w in self._brakes if d.clamped[w] is not hold], hold)
            if row.lines:
                self._rows.append(row)

    def _at_setup_axis(self):
        """The tool stands along the setup's Z, as every move without a tool axis of its own means."""
        d = self.decoder
        gap = _between(d.setup_axis(), (0.0, 0.0, 1.0))
        self._note(0.0, gap)
        if gap > math.radians(self.rw.axis_tolerance_deg):
            raise ValueError(
                f'{self._operation}: the tool is {math.degrees(gap):.4f} degrees off the setup\'s Z where the plan '
                'moves it along Z'
            )

    def _begins(self, motion):
        """Whether ``motion`` is an operation's first, or the first after a tool change."""
        begins = not self.entered or motion.operation != self._at_work
        self._at_work = motion.operation
        return begins

    def _back_to_setup(self):
        """Every operation is planned from the setup's own angles, and one whose tool turned leaves the table where its
        cut ended (upright, the tool leaves the table's angle free). A move over the work planned there would be another
        on the machine, through the end of its travel or beside the part. So the table is turned back with the tool
        clear, and the operation comes over the work from there (docs/multi-axis.md, 6.4).

        Where the tool clears it: at the setup's index position. A change of tool at a place of the machine's own has
        taken it clear already, and a table that turns under the tool about the tool's own direction moves nothing up
        to it: there it turns at once, and the tool is where the plan has it after the change."""
        d, own = self.decoder, self._setup_deg
        if own is None or self.mode == 'plane' or None in d.rot:
            return
        row = _Row([])
        if self.mode == 'tool_centre_point' and self.rw.tool_centre_at_zero:
            # The mode starts with the axes at zero and turns them to its goal itself.
            if self.entered and not d.stands_as(tuple(d.rot), own):
                self._leave(row)
                self.entered = False
            if not self.entered:
                self._goal = own
        elif not d.stands_as(tuple(d.rot), own):
            goal = self._nearest(own, d.rot)
            moved = self.machine.tool_change_position_mode in ('table', 'z_home') and not self.entered
            index = self.setup.index_position_mm
            under = self._turns_under_tool(goal)
            if index is None and not under:
                raise ValueError(
                    f'{self._operation}: the rotary axes turn back to the setup\'s own angles before it, and no '
                    'index_position_mm says where the spindle stands meanwhile'
                )
            self._leave(row)
            if index is not None and not (moved and under):
                self._retract(row, index)
            self._turn(row, goal)
            if self.mode == 'joints':
                self._brake(row, [w for w in self._brakes if d.clamped[w] is not True], True)
            self.entered, self._map = False, None
        if row.lines:
            self._rows.append(row)

    def _turns_under_tool(self, goal):
        """Whether every joint on the way to ``goal`` turns about the tool's own direction, the tool pointing along the
        setup's Z throughout."""
        d = self.decoder
        here = d.setup_axis()
        for i, (a, b) in enumerate(zip(d.rot, goal)):
            aside = [v + 90 * (i == k) for k, v in enumerate(d.rot)]
            if abs(a - b) > _SAME and math.dist(d.setup_axis(aside), here) > _SAME:
                return False
        return True

    def _beyond(self, tip):
        """Whether an upright move to ``tip`` leaves the axes' declared travel where the table stands now, turned away
        from the setup's own angles."""
        d, model = self.decoder, self.machine.crash_model
        if self._setup_deg is None or model is None or d.tip is None or not d._turned_from_upright():
            return False
        f = self.program.frame
        q = self.kin.linear(_add(f.origin_mm, _combine(_axes(f), tip)), tuple(d.rot), d._gauge())
        return any(not a.min_mm - _SAME <= v <= a.max_mm + _SAME for a, v in zip(model.axes, q))

    def _ready(self, start):
        row = _Row([])
        if not self.entered:
            self._enter(row, start)
        elif self.mode in ('joints', 'plane', 'cylindrical') and self._map is None:
            self._map = self._word_map()
        if row.lines:
            self._rows.append(row)

    def _fixed(self, motion):
        """A move with the tool along the setup's Z."""
        post, m = self.post, self.machine
        c = motion.curve
        covered = getattr(post, '_covered', 0)
        if (self._begins(motion) or motion.kind in _TRAVERSES and self._beyond(c.end)) and not covered:
            self._back_to_setup()
        if not covered:
            self._ready(c.start)
            self._at_setup_axis()
            # An arc in an upright plane may dip below both its ends.
            self._come_down(c.end if getattr(c, 'plane', 'xy') == 'xy' else None)
        self._plan_at = tuple(c.end)
        rapid = motion.kind in ('rapid', 'shift') and motion.feed_mm_min is None
        if rapid and not covered and m.traverse_feed_mm_min is not None:
            motion = replace(motion, feed_mm_min=m.traverse_feed_mm_min)
        if self.mode == 'polar':
            return self._face_motion(motion)
        if isinstance(c, Arc):
            self._hold_bend(motion, _arc_bend(c))
        if post.feed_mode == 'inverse' and not covered:
            row = _Row([])
            self._own(row, post.block(post.on_feed_mode, 'per_minute'))
            self._rows.append(row)
        if covered:
            return self._through_hook(motion, motion, (0.0, 1.0))
        if self._upright():
            mapped = self._mapped_curve(c)
            native_arc = not isinstance(c, Arc) or mapped is not None and self._writes(mapped, c)
            if native_arc and mapped is not None:
                motion = self._within_limits(motion, c, mapped)
                return self._through_hook(motion, replace(motion, curve=mapped), (0.0, 1.0))
        elif motion.kind in ('tap', 'thread', 'shift') or motion.kind.startswith('probe'):
            raise ValueError(
                f'{motion.operation}: {motion.kind} needs the tool along the program\'s Z: post this setup in the '
                'control\'s plane mode, or index the part with a table'
            )
        pieces = 1
        if isinstance(c, Arc):
            pieces = self._chords_of(c)
        for k in range(pieces):
            a, b = k / pieces, (k + 1) / pieces
            end = c.end if b == 1 else _on_curve(c, b)
            self._straight(motion, end, (a, b))

    def _mapped_curve(self, c):
        """A curve in the program's words, or None for an arc whose plane is not one of the program's."""
        if not isinstance(c, Arc):
            return Line(self._to_words(c.start), self._to_words(c.end))
        normal = self._map[0][_PLANE_NORMAL[c.plane]]
        k = max(range(3), key=lambda i: abs(normal[i]))
        if abs(abs(normal[k]) - 1) > 1e-12:
            return None
        start, end, center = (list(self._to_words(p)) for p in (c.start, c.end, c.center))
        center[k] = start[k]
        if not isinstance(c, Helix):
            end[k] = start[k]
        sweep = c.sweep_rad if normal[k] > 0 else -c.sweep_rad
        return type(c)(tuple(start), tuple(end), tuple(center), sweep, _PLANE_OF_NORMAL[k])

    def _writes(self, c, planned):
        """Whether the control takes the arc and exact words for it exist that are as near the plan's arc ``planned`` as
        the program is held to when it is read back (``_accept``); otherwise it is written as chords.

        The words are chosen by a bound of their own (``post_rounding.rs``), which looks at nine places of a short arc
        where that check looks at two. Of an arc whose end the planner left some microns off its circle one could be
        shown within the tolerance and the other not."""
        m = self.machine
        if (
            not self._native_arcs
            or c.plane not in m.planes
            or abs(c.sweep_rad) > m.max_sweep_rad
            or not (m.helices if isinstance(c, Helix) else m.arcs)
        ):
            return False
        self.post.position_mm = self.decoder.position
        try:
            self.post.circular_values(c)
        except ValueError:
            return False
        gap = _curve_gap(planned, 0.0, 1.0, self._written_arc(c))
        return gap <= self._arc_limit() * (1 - 1e-9)

    def _arc_limit(self):
        """How far a block may be from the arc it is part of."""
        setup = self.setup_tolerance_mm
        return self.machine.tolerance_mm if setup is None else min(self.machine.tolerance_mm, setup)

    def _chords_of(self, c):
        """In how many chords an arc is written: within the lowering's own tolerance of it, and with what its end is off
        its circle and the words are rounded by, within the program's."""
        half = 0.5 * (25.4 if self.machine.output_units == 'inch' else 1) * 10**-self.machine.decimals
        left = self._arc_limit() - math.dist(c.end, _on_curve(c, 1.0)) - math.sqrt(3) * half
        return _chords(c, min(self._chord, left) if left > 0 else self._chord)

    def _kept(self, words):
        """Which axes stay where the control itself put them, by a tool change or a machine position (G53), through a
        move to ``words``. Such an axis gets no word: the word would bring it through a work offset that is never exact,
        at the end of its travel beyond it. It stays where its word would leave it where it stands, within half a step
        of the word: the setup's frame gives the plan's coordinate a rounding off."""
        if self.mode != 'joints':
            return (False, False, False)
        half = 0.5 * (25.4 if self.machine.output_units == 'inch' else 1) * 10**-self.machine.decimals
        kept = tuple(k and abs(a - b) <= half for k, a, b in zip(self.post._placed, words, self.decoder.position))
        # A way over the work names X and Y both: the tool comes down where the offset has the part.
        return kept if kept[0] and kept[1] else (False, False, kept[2])

    def _send_to_work(self, motion):
        """Before a move that is no traverse, the axes still where the control put them go to their work positions
        (PostProcessor._send_to_work): the part is where the work offset has it."""
        placed = self.post._placed
        if self.mode != 'joints' or not any(placed) or motion.kind in _TRAVERSES:
            return
        # The table may stand at another angle than where this run of moves began: a turn on the way to the work.
        self._map = self._word_map()
        row = _Row([])
        # At the cut's feed: with the real work offset off the declared one there may be stock on the way.
        axes = tuple(i for i in range(3) if placed[i])
        self._move_own(row, self.decoder.tip, axes, hold=False, feed_mm_min=motion.feed_mm_min)
        if row.lines:
            self._rows.append(row)

    def _come_down(self, end=None, row=None):
        """Before the tool first comes down, on its way to ``end`` (setup coordinates; None: a probing cycle, or an arc
        that may dip), X and Y are named at the height it stands at (PostProcessor._come_down): run again, a program
        that does not begin with machine positions (G53) finds the machine where the last run left it. The block goes
        into ``row``, or one of its own."""
        post, d = self.post, self.decoder
        if not self._starts or d.tip is None:
            return
        if all(post._named):
            self._starts = False
            return
        half = 0.5 * (25.4 if self.machine.output_units == 'inch' else 1) * 10**-self.machine.decimals
        if end is not None and _dot(_sub(d.tip, end), d.setup_axis()) <= half:
            return
        self._starts = False
        room = _start_room(self.machine)
        may = _may_name(room, d.position) if self.mode == 'joints' else (False, False)
        due = [i for i in (0, 1) if not post._named[i]]
        axes = tuple(i for i in due if may[i])
        if axes:
            into = _Row([]) if row is None else row
            self._move_own(into, d.tip, axes, hold=False)
            if row is None and into.lines:
                self._rows.append(into)
        left = [i for i in due if not may[i]]
        if left:
            why = None if self.mode == 'joints' else f"the words of the {self.mode} mode are not the machine's own axes"
            self._premise(_start_premise(left, d.position, room, why))

    def _read_start(self, b):
        """Refuse a program whose tool first comes down over an X or Y no block before that one has named, where a word
        would have stayed inside the travel: from the lines as they were read."""
        d = self.decoder
        if not self._unread or b.tip_start is None or b.tip_end is None or None in b.start:
            return
        if _dot(_sub(b.tip_start, b.tip_end), d.setup_axis()) <= 2 * self.machine.tolerance_mm:
            return
        self._unread = False
        room = _start_room(self.machine)
        if self.mode != 'joints' or room is None:
            return
        may = _may_name(room, _sub(b.start, room[0]), 1e-6)
        missing = [i for i in (0, 1) if may[i] and not d.said_before[i]]
        if missing:
            raise ValueError(
                f'{self._operation}: the tool first comes down and no block has named '
                f'{" and ".join("XY"[i] for i in missing)}: run again for the next part, the program finds the '
                'machine where the last run left it'
            )

    def _through_hook(self, source, mapped, interval):
        """A move written by the control's three-axis post: ``mapped`` is the plan in the program's words."""
        d, post = self.decoder, self.post
        post.position_mm = here = d.position
        if self.mode != 'joints':
            # The words are not the machine's own axes.
            post._placed = (False, False, False)
        self._send_to_work(source)
        c = mapped.curve
        if any(post._placed) and isinstance(c, Line):
            # GCodePost.on_motion leaves out an axis that stands where the move ends.
            post._placed = held = self._kept(c.end)
            mapped = replace(mapped, curve=Line(c.start, tuple(b if k else a for k, a, b in zip(held, c.end, here))))
        post.source_event, post.source_fraction = mapped, interval
        post._operation = source.operation
        lines = post.write_block('on_motion', mapped)
        read = d.read(lines, self._context(source.kind, source.feed_mm_min))
        if self._pending is not None:
            read = [e for e in read if not isinstance(e, CutterCompensation)]
            self._pending = None
        self._accept(source, interval, lines, read)

    def _spindle_upright(self):
        """Whether the spindle is along machine Z, and so the Z word alone runs the tool along itself."""
        d = self.decoder
        words_are_joints = self.mode == 'joints' or self.mode == 'plane' and d.table_plane
        head = [a for j, a in zip(self.kin.joints, d.rot) if j.side == 'head']
        return words_are_joints and not any(head) and math.dist(_unit(self.kin.tool_axis), (0, 0, 1)) <= _SAME

    def _along_tool(self, source, words):
        """The words of a move along the setup's Z where the rotary words put the tool a little off it: the hole runs
        along the tool, by the Z word alone, and the way out is the way in. The rest is within the tolerance."""
        c, here = source.curve, self.decoder.position
        if isinstance(c, Arc) or tuple(c.start[:2]) != tuple(c.end[:2]) or not self._spindle_upright():
            return words
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        aside = math.hypot(words[0] - here[0], words[1] - here[1]) + 0.5 * unit * 10**-self.machine.decimals
        return (here[0], here[1], words[2]) if aside <= self.machine.tolerance_mm / 2 else words

    def _straight(self, source, tip, interval):
        """A straight move written word by word: a tool centre point block with the axis still, the joints of a tilted
        head, or a setup whose angles the rotary words round."""
        d, post = self.decoder, self.post
        self._send_to_work(source)
        words = self._along_tool(source, self._words_for(tip))
        rapid = source.feed_mm_min is None
        if rapid and not self._rapid_runs_straight():
            rapid, source = False, replace(source, feed_mm_min=self._clear_feed())
        if not rapid:
            planned = Line(_on_curve(source.curve, interval[0]), tuple(tip))
            source = self._within_limits(source, planned, Line(d.position, words))
        feed = None if rapid else post.feed_word(source.feed_mm_min)
        kept = self._kept(words)
        axes = [i for i in range(3) if abs(words[i] - d.position[i]) > _SAME and not kept[i]] or [0, 1, 2]
        if self.mode == 'cylindrical':
            axes = self._surface_axes(words)
        lines = post.block(post.on_straight, rapid, axes, [words[i] for i in axes], (), feed)
        read = d.read(lines, self._context(source.kind, source.feed_mm_min))
        self._accept(source, interval, lines, read)

    def _within_limits(self, source, curve, mapped=None):
        """``source``, whose tool axis is fixed, at the feed its block over ``curve`` is to be written at: its own, or
        where that keeps the machine's highest path feed and axis speeds and the block's words would not, the most they
        allow. The words round F, and with ``mapped`` (the curve in the program's coordinates) the direction of a line
        and the end and centre of an arc. A limit the plan itself breaks changes nothing: the program as read back is
        refused."""
        m, d, post = self.machine, self.decoder, self.post
        feed = source.feed_mm_min
        if feed is None or source.kind in ('tap', 'thread') or getattr(post, '_feed_rev', None):
            return source
        highest = m.max_feed_mm_min if feed <= m.max_feed_mm_min * (1 + 1e-9) else math.inf
        length = _curve_length(curve)
        # An axis is no faster than the tip.
        if m.max_axis_feed_mm_min is not None and min(m.max_axis_feed_mm_min) < 1.1 * feed and length > _SAME:
            f, rot, gauge = self.program.frame, tuple(d.rot), d._gauge()
            ends = [
                self.kin.linear(_add(f.origin_mm, _combine(_axes(f), p)), rot, gauge) for p in (curve.start, curve.end)
            ]
            law = 'polar' if self.mode == 'polar' else 'joints'
            # Each axis's part of the tip's speed: in a minute, over the way.
            planned = DecodedBlock(
                *ends, rot, rot, law, 60.0, False, gauge, curve.start, curve.end, replace(source, curve=curve)
            )
            asked = reached = [v / length for v in self._axis_speeds(planned)]
            if self.mode == 'polar':
                # Machine X runs the radius: at most as fast as the tip.
                pass
            elif isinstance(mapped, Arc):
                written = self._written_arc(mapped)
                speeds = self._axis_speeds(replace(planned, motion=replace(source, curve=written)))
                reached = [v / _curve_length(written) for v in speeds]
            elif mapped is not None:
                moved = _sub(d.joints_at(self._written((0, 1, 2), mapped.end)), d.q)
                way = math.hypot(*moved)
                reached = [abs(v) / way for v in moved] if way > _SAME else asked
            for limit, a, r in zip(m.max_axis_feed_mm_min, asked, reached):
                if r > 0 and feed * a <= limit * (1 + 1e-6):
                    highest = min(highest, limit / r)
        if m.max_normal_accel_mm_s2 is not None and length > _SAME:
            # The plan keeps it (`_hold_bend`), so only its words can be over.
            bend = 0.0
            if self.mode == 'polar':
                written = mapped
                bend = _face_bend(written)
            elif isinstance(mapped, Arc):
                written = self._written_arc(mapped)
                bend = _arc_bend(written)
            if 0 < bend < math.inf:
                highest = min(highest, 60 * _curve_length(written) * math.sqrt(m.max_normal_accel_mm_s2 / bend))
        kept = self._at_most(post.feed_word, min(feed, highest), highest)
        return source if kept == feed else replace(source, feed_mm_min=kept)

    def _hold_bend(self, motion, bend):
        """A planned move of a fixed axis against ``Machine.max_normal_accel_mm_s2``, before it is cut into
        chords, which bend nothing."""
        limit, feed = self.machine.max_normal_accel_mm_s2, motion.feed_mm_min
        if limit is None or feed is None or not 0 < bend < math.inf:
            # Through the table's own axis: refused as it is read back.
            return
        highest = 60 * _curve_length(motion.curve) * math.sqrt(limit / bend)
        if feed > highest * (1 + 5e-7):
            raise ValueError(
                f'{motion.operation}: at {feed:.6g} mm/min the linear axes need {limit * (feed / highest) ** 2:.6g} '
                f'mm/s2 to follow the path of move {motion.id}; the machine allows {limit:g} '
                f'(Machine.max_normal_accel_mm_s2): lower the feed to {math.floor(highest * 10) / 10:g} mm/min'
            )

    def _written_arc(self, mapped):
        """The arc, in the setup's coordinates, that the words for ``mapped`` make: its end and its centre are rounded,
        and it is swept from where the program stands."""
        d, post, dialect = self.decoder, self.post, self.machine.dialect
        u, v, k = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[mapped.plane]
        post.position_mm = here = d.position
        end, offsets = post.circular_values(mapped)
        way = [b - a for a, b in zip(here, self._written((0, 1, 2), end))]
        if not isinstance(mapped, Helix):
            way[k] = 0.0
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        centre = [0.0, 0.0, 0.0]
        for i in (u, v):
            name = dialect.centers[i]
            centre[i] = float(post.words([name], [offsets[i]])[0][len(name) :]) * unit
        x, y = -centre[u], -centre[v]
        ex, ey = way[u] + x, way[v] + y
        turn = math.atan2(x * ey - y * ex, x * ex + y * ey)
        sweep = turn % math.tau if mapped.sweep_rad > 0 else -(-turn % math.tau)
        sweep = sweep or math.copysign(math.tau, mapped.sweep_rad)
        directions = d._word_directions()
        normal = directions[k]
        axis = max(range(3), key=lambda i: abs(normal[i]))
        return type(mapped)(
            d.tip,
            _add(d.tip, _combine(directions, way)),
            _add(d.tip, _combine(directions, centre)),
            sweep if normal[axis] > 0 else -sweep,
            _PLANE_OF_NORMAL[axis],
        )

    def _accept(self, source, interval, lines, read):
        """Compare what a fixed-axis block was read as with the plan, and record it."""
        d, m = self.decoder, self.machine
        a, b = interval
        blocks = list(d.blocks)
        if any(not isinstance(e, Motion) for e in read):
            raise ValueError(f'{source.operation}: a move was read as {read}')
        if len(read) > 1:
            raise ValueError(f'{source.operation}: one move was read as {len(read)}')
        limit = self._arc_limit() if isinstance(source.curve, Arc) else m.tolerance_mm
        if not read:
            # Everything rounded away: the whole move is within one word.
            here = d.tip
            gap = max(math.dist(_on_curve(source.curve, s), here) for s in (a, b))
            if isinstance(source.curve, Arc):
                gap += _curve_length(source.curve) * (b - a)
            self._hold(source, gap, limit)
            self._rows.append(_Row(lines, effects=[]))
            return
        motion = read[0]
        gap = _curve_gap(source.curve, a, b, motion.curve)
        self._hold(source, gap, limit)
        self._note(gap, 0.0)
        for block in blocks:
            self._check_block(block)
            self.setups[-1]['blocks'].append(block)
            if self.mode != 'polar' and any(abs(x - y) > _SAME for x, y in zip(block.rotary_start, block.rotary_end)):
                raise ValueError(f'{source.operation}: the program turns a rotary axis in a move that has none')
        if motion.kind != source.kind or motion.tool != source.tool:
            raise ValueError(f'{source.operation}: a {source.kind} move was read as {motion.kind}')
        if (motion.feed_mm_min is None) != (source.feed_mm_min is None):
            raise ValueError(f'{source.operation}: the program moves at {motion.feed_mm_min}, not {source.feed_mm_min}')
        if motion.feed_mm_min is not None and abs(motion.feed_mm_min - source.feed_mm_min) > m.feed_tolerance_mm_min:
            raise ValueError(
                f'{source.operation}: the program feeds at {motion.feed_mm_min:.6g} mm/min, the plan at '
                f'{source.feed_mm_min:.6g}'
            )
        self._motion_id += 1
        motion = replace(motion, id=self._motion_id)
        self.setups[-1]['events'].append(motion)
        covered = self._cycle_row if not lines else None
        self._rows.append(
            _Row(
                lines,
                motion=motion,
                deviation=gap,
                interval=interval,
                cycle=covered,
                operation=motion.operation,
                seconds=blocks[-1].seconds if blocks else None,
                offset_turns=blocks[-1].offset_turns if blocks else None,
            )
        )

    _cycle_row = None

    def _hold(self, source, gap, limit):
        if gap > limit:
            raise ValueError(
                f'{source.operation}: the program\'s tool tip is {gap:.6f} mm from the planned move, beyond the output '
                f'tolerance {limit:g} mm'
            )

    def _note(self, tip, axis):
        r = self.report
        r['max_tip_deviation_mm'] = max(r['max_tip_deviation_mm'], tip)
        r['max_axis_deviation_deg'] = max(r['max_axis_deviation_deg'], math.degrees(axis))

    def _cycle(self, event):
        """A drilling cycle: one block where the tool is along the program's Z, else the hole's own moves."""
        post, d = self.post, self.decoder
        self._back_to_setup()
        self._ready(self._plan_at)
        lines = []
        if self._upright():
            if post.feed_mode == 'inverse':
                row = _Row([])
                self._own(row, post.block(post.on_feed_mode, 'per_minute'))
                self._rows.append(row)
            x, y, _ = self._to_words((*event.center_mm, 0.0))
            z = self._map[1][2]
            mapped = replace(
                event,
                center_mm=(x, y),
                z_mm=event.z_mm + z,
                r_mm=event.r_mm + z,
                initial_z_mm=event.initial_z_mm + z,
            )
            post.position_mm = d.position
            post._operation = self._operation
            lines = post.write_block('on_cycle', mapped)
            if d.read(lines, None):
                raise ValueError('a canned cycle block was read as moves of its own')
        self._cycle_row = self._events_seen if lines else None
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row(lines, effects=[event.to_dict()], opens=bool(lines)))

    # The face of a turning part.

    def _face_motion(self, motion):
        d, limit = self.decoder, self.machine.max_normal_accel_mm_s2
        c = motion.curve
        bend = 0.0 if limit is None else _face_bend(self._about_axis(c))
        if motion.feed_mm_min is None:
            feed = self._clear_feed()
            if 0 < bend < math.inf:
                # A traverse has no feed of its own: as fast as the axes go.
                feed = min(feed, 60 * _curve_length(c) * math.sqrt(limit / bend))
            motion = replace(motion, feed_mm_min=feed)
        self._hold_bend(motion, bend)
        if isinstance(c, Arc) and not self._face_arc_fits(c):
            pieces = _chords(c, self._chord)
            for k in range(pieces):
                a, b = k / pieces, (k + 1) / pieces
                self._face_block(motion, Line(d.tip, _on_curve(c, b) if b < 1 else c.end), (a, b))
            return
        self._face_block(motion, c, (0.0, 1.0))

    def _on_face(self, p):
        """A point of the setup as the face's X, second word and Z (mm)."""
        frame = self.program.frame
        gauge = self.decoder._gauge()
        part = _add(frame.origin_mm, _combine(_axes(frame), p))
        zero = self.kin.linear((0.0, 0.0, 0.0), self._face_angles, gauge)
        x, y, z = _sub(self.kin.linear(part, self._face_angles, gauge), zero)
        return (x, y * self._face_sense, z)

    def _about_axis(self, c):
        """A curve of the setup as it lies on the face, about the table's axis."""
        ends = self._on_face(c.start), self._on_face(c.end)
        if not isinstance(c, Arc):
            return Line(*ends)
        sweep = c.sweep_rad * self._face_sense * self._setup_up()
        return type(c)(*ends, self._on_face(c.center), sweep, 'xy')

    def _written_face(self, end, offsets, turn):
        """The line or arc of the face that its words make, from where the program stands."""
        m, post, here = self.machine, self.post, self.decoder.position
        unit = 25.4 if m.output_units == 'inch' else 1
        scale = [2 if self.rw.option(name) == 'diameter' else 1 for name in ('polar_x', 'polar_second')]
        end = tuple(post.fixed(v * k / unit, m.decimals)[1] * unit / k for v, k in zip(end, (*scale, 1)))
        if not turn:
            return Line(here, end)
        x, y = (post.fixed(v / unit, m.decimals)[1] * unit for v in offsets)
        ex, ey = end[0] - here[0] - x, end[1] - here[1] - y
        swept = turn * (math.atan2(y * ex - x * ey, -x * ex - y * ey) * turn % math.tau or math.tau)
        kind = Arc if end[2] == here[2] else Helix
        return kind(here, end, (here[0] + x, here[1] + y, here[2]), swept, 'xy')

    def _face_arc_fits(self, c):
        """Whether the control takes the arc as it is rounded: its two radii within the dialect's tolerance."""
        m, post, d = self.machine, self.post, self.decoder
        if (
            not self._native_arcs
            or c.plane != 'xy'
            or 'xy' not in m.planes
            or abs(c.sweep_rad) > m.max_sweep_rad
            or not (m.helices if isinstance(c, Helix) else m.arcs)
        ):
            return False
        unit = 25.4 if m.output_units == 'inch' else 1

        def rounded(v):
            return post.fixed(v / unit, m.decimals)[1] * unit

        end, center = self._on_face(c.end), self._on_face(c.center)
        offset = [rounded(a - b) for a, b in zip(center[:2], d.position[:2])]
        rest = [rounded(e) - p - o for e, p, o in zip(end[:2], d.position[:2], offset)]
        first, last = math.hypot(*offset), math.hypot(*rest)
        return first > 1e-6 and m.dialect.radius_accepts(first, last)

    def _face_block(self, motion, c, interval):
        d, post = self.decoder, self.post
        end = self._on_face(c.end)
        offsets = None
        turn = 0
        if isinstance(c, Arc):
            center = self._on_face(c.center)
            offsets = (center[0] - d.position[0], center[1] - d.position[1])
            turn = 1 if c.sweep_rad * self._face_sense * self._setup_up() > 0 else -1
        motion = self._within_limits(motion, c, self._written_face(end, offsets, turn))
        lines = post.block(post.on_face, end, offsets, turn, post.feed_word(motion.feed_mm_min))
        read = d.read(lines, self._context(motion.kind, motion.feed_mm_min))
        self._accept(motion, interval, lines, read)

    def _setup_up(self):
        """1 when the setup's Z is machine Z on the face, -1 when it is turned over: arcs then turn the other way."""
        a, b = self._on_face((0.0, 0.0, 0.0)), self._on_face((0.0, 0.0, 1.0))
        return 1.0 if b[2] > a[2] else -1.0

    # A turning tool axis.

    def _first_pose(self, motion):
        """The setup starts on a tilted axis: the angles of the pass's first pose."""
        axis = motion.axis
        d = self.decoder
        if isinstance(axis, AxisTurn):
            f = self.program.frame
            part = _combine(_axes(f), axis.start)
            goal = self.kin.reach(part, tuple(d.rot))[0].rotary_deg
        else:
            goal = tuple(math.degrees(v) for v in axis.from_rad[: len(self.kin.joints)])
        self._turn_to_start(motion, goal)

    def _turn_to_start(self, motion, goal):
        """Turn to a pass's first pose before the mode starts; one that starts at zero turns there after it."""
        d = self.decoder
        goal = tuple(self.post.grid_angle(v) for v in goal)
        self._goal = goal
        if self.mode == 'tool_centre_point' and self.rw.tool_centre_at_zero:
            return
        if all(abs(a - b) <= _SAME for a, b in zip(goal, d.rot)):
            return
        if self.setup.index_position_mm is None:
            raise ValueError(
                f'{motion.operation}: the pass starts with the tool tilted, and no index_position_mm says where the '
                'joints can turn to it'
            )
        row = _Row([])
        self._retract(row, self.setup.index_position_mm)
        self._turn(row, goal)
        if row.lines:
            self._rows.append(row)

    def _lower(self, motions, start=None):
        """The engine's lowering of planned moves to blocks this control runs (docs/multi-axis.md, 3.4), from the rotary
        angles ``start`` (the present ones)."""
        rw, m, d = self.rw, self.machine, self.decoder
        law = 'joints'
        if self.mode == 'tool_centre_point':
            law = {'joints': 'tip_line', 'great_circle': 'great_circle'}[rw.tool_centre_law]
        elif self.mode not in ('joints', 'cylindrical'):
            raise ValueError(
                f'{motions[0].operation}: the tool axis turns while it cuts, which the {self.mode} mode cannot say: '
                "post the setup in the 'tool_centre_point' or the 'joints' mode"
            )
        gauge = d._gauge()
        if gauge is None:
            raise ValueError('NC motion with unknown attribution/tool/length/offset')
        f = self.program.frame
        limits = dict(max_feed_mm_min=m.max_feed_mm_min, rapid_feed_mm_min=m.rapid_mm_min)
        if m.max_axis_feed_mm_min is not None:
            limits['max_axis_feed_mm_min'] = m.max_axis_feed_mm_min
        if m.max_normal_accel_mm_s2 is not None:
            limits['max_normal_accel_mm_s2'] = m.max_normal_accel_mm_s2
        # Half for the lowering; the rest for the words' rounding.
        share = math.radians(rw.axis_tolerance_deg) / 2
        request = dict(
            motions=[e.to_dict()['motion'] for e in motions],
            frame=dict(origin_mm=f.origin_mm, x=f.x, y=f.y, z=f.z),
            machine=self.kin.to_dict(),
            gauge_length_mm=gauge,
            start=[math.radians(v) for v in start or d.rot] + [0.0] * (2 - len(d.rot)),
            limits=limits,
            options=dict(
                law=law,
                tip_tolerance_mm=self._lowering_tolerance,
                axis_tolerance_rad=share,
                pole_limit_rad=math.radians(rw.pole_limit_deg or 0.0) if law == 'great_circle' else 0.0,
                reposition_rate_share=1.0,
            ),
        )
        found = json.loads(native.lower_pose_motions(json.dumps(request)))
        n = len(self.kin.joints)
        asked = {e.id: e.feed_mm_min for e in motions}
        out = []
        for b in found:
            joints = tuple(
                (tuple(j['linear_mm']), tuple(math.degrees(v) for v in j['rotary_rad'][:n])) for j in b['joints']
            )
            motion = _typed(dict(kind='motion', motion=b['motion']))
            out.append(
                PoseBlock(
                    motion, joints, b['seconds'], b['limited'], b['reposition'], asked.get(motion.id), b['path_mm']
                )
            )
        return out

    def _pose_blocks(self, blocks):
        d = self.decoder
        self._ready(blocks[0].motion.curve.start)
        self._check_start(blocks[0])
        # The blocks of a run are written together: down is where the lowest of them ends.
        along = d.setup_axis()
        self._come_down(min((b.motion.curve.end for b in blocks), key=lambda p: _dot(p, along)))
        held = [
            j.word
            for i, j in enumerate(self.kin.joints)
            if d.clamped.get(j.word, False) is not False
            and any(abs(b.joints[0][1][i] - b.joints[1][1][i]) > _SAME for b in blocks)
        ]
        self._brake(_Row([]), held, False)
        for b in blocks:
            self.report['lowest_feed_ratio'] = min(self.report['lowest_feed_ratio'], _share_of_feed(b))
            self.report['repositions'] += b.reposition
        for out in self._timed(blocks):
            # A run may go on from one operation into the next.
            self._operation = out.pieces[-1][0].motion.operation
            self._pose_block(out)
        # The tool may stand at another angle now: place a later fixed move
        # anew.
        self._map = None
        self._plan_at = tuple(blocks[-1].motion.curve.end)
        self.setups[-1]['rotary_end_deg'] = tuple(d.rot)

    def _check_start(self, block):
        d = self.decoder
        gap = math.dist(d.tip, block.motion.curve.start)
        if gap > self.machine.tolerance_mm:
            raise ValueError(
                f'{block.motion.operation}: the pass starts {gap:.6f} mm from where the program left the tool'
            )
        self._same_angles(tuple(d.rot), block.joints[0][1])

    def _timed(self, blocks):
        """Blocks the control's words can say. One that turns a joint farther than its word is read is cut in equal
        parts, and so is one too long for the decimals of an inverse time F; one shorter than the largest F joins its
        neighbours, or runs as fast as that F says."""
        rw, m = self.rw, self.machine
        clock = rw.inverse_time is not None and not self._surface_feed()
        unit = 60.0 if rw.inverse_time == 'minutes' else 1.0
        shortest = unit / rw.inverse_time_max if clock else 0.0
        step = 10.0**-rw.inverse_time_decimals if clock else 0.0
        out = []
        # Whether the last of `out` is written in inverse time.
        timed = False
        for b in blocks:
            most = max((abs(x - y) for x, y in zip(b.joints[0][1], b.joints[1][1])), default=0.0)
            parts = self.post.cuts(b.joints[0][1], b.joints[1][1])
            rapid = b.motion.kind == 'rapid' and b.motion.feed_mm_min is None and self._rapid_runs_straight()
            if most <= _SAME or rapid or not clock:
                out.extend(_Out([(b, k / parts, (k + 1) / parts)], b.seconds / parts) for k in range(parts))
                timed = False
                continue
            short = timed and out[-1].seconds < shortest
            if (short or timed and b.seconds < shortest) and self._joins(out[-1], b):
                out[-1].pieces.append((b, 0.0, 1.0))
                out[-1].seconds += b.seconds
                continue
            timed = True
            if b.seconds >= shortest:
                run = b.run_mm
                # F is rounded down by up to a step: the tip's feed by that
                # share of it. A still tip: the time by at most 1 %.
                need = 60 * run / b.seconds * step / m.feed_tolerance_mm_min if run > _SAME else 100 * step
                parts = max(parts, math.ceil(need * b.seconds / unit))
                if parts > 100_000:
                    raise ValueError(
                        f'{b.motion.operation}: a block of {b.seconds:g} s cannot be timed by an F word of '
                        f'{rw.inverse_time_decimals} decimals'
                    )
            out.extend(_Out([(b, k / parts, (k + 1) / parts)], b.seconds / parts) for k in range(parts))
        for o in out:
            b = o.pieces[0][0]
            if not clock or all(abs(x - y) <= _SAME for x, y in zip(b.joints[0][1], b.joints[1][1])):
                continue
            if 0 < o.seconds < shortest and b.motion.kind != 'rapid':
                # It runs slower than planned: a feed is the most the tool moves at.
                ratio = o.seconds / shortest * min(_share_of_feed(piece) for piece, _, _ in o.pieces)
                self.report['lowest_feed_ratio'] = min(self.report['lowest_feed_ratio'], ratio)
            o.seconds = max(o.seconds, shortest)
        return out

    def _joins(self, out, b):
        """Whether one straight block may stand for ``out`` and ``b``: same work, no change of role, and every joint
        between them within the lowering's own tolerance."""
        last = out.pieces[-1][0]
        same = (last.motion.operation, last.motion.kind, last.motion.tool, last.reposition)
        if same != (b.motion.operation, b.motion.kind, b.motion.tool, b.reposition):
            return False
        if self._law() == 'great_circle':
            return False
        if self.post.cuts(out.pieces[0][0].joints[0][1], b.joints[1][1]) > 1:
            return False
        trial = _Out([*out.pieces, (b, 0.0, 1.0)], out.seconds + b.seconds)
        first, end = trial.pieces[0], trial.pieces[-1]
        a, z = self._piece_state(first[0], first[1]), self._piece_state(end[0], end[2])
        tip, axis = self._path_gap(trial, a, z)
        return tip <= self._lowering_tolerance and axis <= math.radians(self.rw.axis_tolerance_deg) / 2

    def _law(self):
        return 'joints' if self.mode != 'tool_centre_point' else self.decoder.tip_law()

    def _piece_state(self, block, s):
        """(machine position, rotary degrees, setup tip) of a planned block at fraction ``s``."""
        (q0, r0), (q1, r1) = block.joints
        rot = _mix(r0, r1, s)
        curve = block.motion.curve
        if s in (0.0, 1.0):
            return (q0 if s == 0 else q1), rot, tuple(curve.start if s == 0 else curve.end)
        if self._law() == 'joints':
            q = _mix(q0, q1, s)
            part, _ = self.kin.pose(q, rot, self.decoder._gauge())
            return q, rot, self.decoder.to_setup(part)
        tip = _mix(curve.start, curve.end, s)
        f = self.program.frame
        axis = block.motion.axis
        if self._law() == 'great_circle' and isinstance(axis, AxisTurn):
            # The joints of the great circle's own point: near their straight
            # line, not on it.
            aim = _combine(_axes(f), _apply(_matrix(_unit(axis.about), s * axis.angle_rad), axis.start))
            found = self.kin.reach(tuple(_unit(aim)), rot)
            rot = min((o.rotary_deg for o in found), key=lambda r: sum(abs(x - y) for x, y in zip(r, rot)))
        q = self.kin.linear(_add(f.origin_mm, _combine(_axes(f), tip)), rot, self.decoder._gauge())
        return q, rot, tip

    def _path_gap(self, out, a, z):
        """How far a straight block from state ``a`` to state ``z`` is from the planned pieces, everywhere: (tip mm,
        axis rad). Both are linear in the same variables between the pieces' ends, so the differences are greatest at
        those ends (a joint's difference reaches the tip through its distance from the joint's axis, 3.1)."""
        law = self._law()
        total = out.seconds
        gauge = self.decoder._gauge()
        done = 0.0
        states = [(0.0, *self._piece_state(out.pieces[0][0], out.pieces[0][1]))]
        share = [b.seconds * (y - x) for b, x, y in out.pieces]
        scale = total / sum(share) if sum(share) > 0 else 1.0
        for (b, _, y), t in zip(out.pieces, share):
            done += t * scale
            states.append((min(1.0, done / total) if total > 0 else 1.0, *self._piece_state(b, y)))
        states[-1] = (1.0, *states[-1][1:])
        _, reach = _joints_bound(self.kin, a[0], a[1], z[0], z[1], gauge)
        tip = axis = 0.0
        for s, q, rot, at in states:
            turned = [math.radians(abs(x - y)) for x, y in zip(rot, _mix(a[1], z[1], s))]
            axis = max(axis, sum(turned))
            if law == 'joints':
                gap = math.dist(q, _mix(a[0], z[0], s)) + sum(t * r for t, r in zip(turned, reach))
            else:
                gap = math.dist(at, _mix(a[2], z[2], s))
            tip = max(tip, gap)
        if law == 'great_circle':
            # Two great circles whose ends agree to `axis`: between them the
            # difference grows by at most the secant of half the sweep.
            swept = _between(self._axis_at(a[1]), self._axis_at(z[1]))
            axis = axis / max(math.cos(swept / 2), 1e-3)
        return tip, axis

    def _axis_at(self, rotary):
        return self.kin.pose((0.0, 0.0, 0.0), rotary, 0.0)[1]

    def _pose_block(self, out):
        """Write one block, read it back, and hold it to the plan."""
        d, post, rw, m = self.decoder, self.post, self.rw, self.machine
        block, _, upto = out.pieces[-1]
        motion = block.motion
        if isinstance(motion.curve, Arc):
            # The comparison below is of straight blocks: it would not see the arc cut off.
            raise ValueError(
                f'{motion.operation}: move {motion.id} is an arc, and a block of joint positions is written as a '
                'straight line: give the arc as a planned move, or as chords'
            )
        if post.switches_law and self.mode == 'tool_centre_point':
            declared = 'tip_line' if rw.tool_centre_law == 'joints' else 'great_circle'
            law = 'tip_line' if block.reposition else declared
            if d.tip_law() != law:
                words = _Row([])
                self._own(words, post.block(post.on_law, law))
                self._rows.append(words)
        self._send_to_work(motion)
        q, rot, tip = self._piece_state(block, upto)
        goal = tuple(post.grid_angle(v) for v in rot)
        self._next_angles = goal
        turning = [(j, a, b) for j, a, b in zip(self.kin.joints, goal, d.rot) if abs(a - b) > _SAME]
        rotary = [post.rotary_word(j.word, a, b) for j, a, b in turning]
        if self.mode == 'cylindrical':
            wrapped = self.decoder.wrap['joint']
            word, angle = post.surface_word(goal[wrapped])
            goal = tuple(angle if i == wrapped else v for i, v in enumerate(goal))
            self._next_angles = goal
            rotary = [word] if turning else []
        words = self._words_for(tip, q if self._law() == 'joints' else None, goal)
        least = 0.5 * 10**-m.decimals * (25.4 if m.output_units == 'inch' else 1)
        if not turning and max(abs(a - b) for a, b in zip(words, d.position)) <= least * (1 + 1e-6):
            # Less than a word can say: the next block starts from here, and
            # is held to the plan from where the program stands.
            return
        seconds, least = self._seconds(out, turning)
        # A block that turns nothing, in the plan and in its words, is fed at
        # its speed, as every move of a fixed axis is; one that turns, by time.
        still = not turning and all(
            abs(x - y) <= _SAME for b, _, _ in out.pieces for x, y in zip(b.joints[0][1], b.joints[1][1])
        )
        run = sum(b.run_mm * (last - first) for b, first, last in out.pieces)
        speed = 60 * run / out.seconds if still and run > _SAME else None
        start = (tuple(d.q), tuple(d.rot), d.tip)
        rapid = motion.kind == 'rapid' and motion.feed_mm_min is None and self._rapid_runs_straight()
        room = seconds / least if least > 0 else math.inf
        if not rapid and self.mode in ('joints', 'cylindrical', 'tool_centre_point'):
            linear, way = self._least_seconds(out, words, (q, rot, tip))
            least = max(least, linear)
            if speed is None:
                seconds = max(seconds, least)
                room = seconds / least if least > 0 else room
            elif least > 0:
                highest = 60 * way / least
                speed = min(speed, highest)
                room = highest / speed
        row = _Row([])
        # An axis kept where it stands while the others turn gets no word.
        axes = (0, 1, 2)
        if self.mode == 'joints' and rotary:
            kept = self._kept(words)
            axes = tuple(i for i in axes if not kept[i])
        if rapid:
            lines = post.block(post.on_straight, True, axes, [words[i] for i in axes], tuple(rotary), None)
        else:
            lines = self._timed_lines(row, words, rotary, seconds, tip, speed, room, axes)
        if row.lines:
            self._rows.append(row)
        read = d.read(lines, self._context(motion.kind, motion.feed_mm_min))
        if any(not isinstance(e, Motion) for e in read) or len(read) > 1:
            raise ValueError(f'{motion.operation}: a move of a turning tool was read as {read}')
        end = (tuple(d.q), tuple(d.rot), d.tip)
        self._same_angles(end[1], rot)
        gap, turned = self._path_gap(out, start, end)
        # Again from the words' pose against the planned curve and axis, which
        # no joint value of the plan enters.
        aim = _axis_end(motion, self, upto)
        gap = max(gap, math.dist(end[2], tip))
        turned = max(turned, _between(d.setup_axis(), aim))
        extra_tip, extra_axis = self._law_gap(out, start, end)
        gap += extra_tip
        if self.mode == 'tool_centre_point':
            gap += rw.tool_centre_deviation_mm
        turned += extra_axis + self._pole_gap(start, end)
        if gap > m.tolerance_mm or turned > math.radians(rw.axis_tolerance_deg):
            raise ValueError(self._pose_refusal(motion, gap, turned, end))
        self._note(gap, turned)
        for b in d.blocks:
            self._check_block(b)
            self.setups[-1]['blocks'].append(b)
        if not read:
            self._rows.append(_Row(lines, effects=[]))
            return
        decoded = d.blocks[-1]
        if not rapid:
            self._check_time(motion, seconds, speed, decoded)
        self._motion_id += 1
        found = replace(read[0], id=self._motion_id)
        self.setups[-1]['events'].append(found)
        self._rows.append(
            _Row(lines, motion=found, deviation=gap, seconds=decoded.seconds, offset_turns=decoded.offset_turns)
        )

    def _seconds(self, out, turning):
        """(the time a block is written for, the least its joints' rates leave it): the plan's. A joint the plan turns
        at its greatest rate turns up to one step of its word farther once both ends are rounded, and has the time for
        that."""
        least = 0.0
        for j, a, b in turning:
            need, step = (60 * v / j.max_rate_deg_min for v in (abs(a - b), 10.0**-self.rw.decimals))
            if need <= out.seconds + step * (1 + 1e-6):
                least = max(least, need)
        return max(out.seconds, least), least

    def _least_seconds(self, out, words, end):
        """(the least time the machine's highest path feed and axis speeds leave a block between its words as they are
        written, the tip's way there). Rounding both ends makes a block up to a step longer than its plan, and one
        planned at a limit has the time for that. A limit the plan itself breaks asks for nothing here: the program as
        read back is refused."""
        m = self.machine
        first, at, _ = out.pieces[0]
        planned = self._straight_block(self._piece_state(first, at), end, out.seconds)
        written = self._from_here(self._written_state(words, end[2]))
        run = planned.run_mm
        if any(b.path_mm is not None for b, _, _ in out.pieces):
            run = sum(b.run_mm * (last - start) for b, start, last in out.pieces)
        least = 0.0
        if 60 * run <= m.max_feed_mm_min * out.seconds * (1 + 1e-9):
            least = 60 * written.run_mm / m.max_feed_mm_min
        if m.max_axis_feed_mm_min is not None:
            # In one second: the speed over the limit is the time it takes.
            speeds = zip(m.max_axis_feed_mm_min, self._axis_speeds(planned), self._axis_speeds(written))
            for limit, asked, reached in speeds:
                if asked <= limit * (1 + 1e-6):
                    least = max(least, reached / limit)
        if m.max_normal_accel_mm_s2 is not None:
            # The plan was timed by the same measure over pieces of its own,
            # which are not always these: they agree to a thousandth. That
            # decides only whether the block is slowed or refused.
            bend, guard = self._bend(planned)
            if bend - guard <= m.max_normal_accel_mm_s2 * out.seconds**2 * (1 + 1e-3):
                least = max(least, self._bend_seconds(written))
        return least, written.run_mm

    def _straight_block(self, a, z, seconds):
        """A block between two (machine position, rotary degrees, setup tip) by the law in force."""
        law, gauge = self._law(), self.decoder._gauge()
        path = _joints_path(self.kin, a[0], a[1], z[0], z[1], gauge) if law == 'joints' else None
        return DecodedBlock(a[0], z[0], a[1], z[1], law, seconds, False, gauge, a[2], z[2], None, path_mm=path)

    def _from_here(self, end):
        """The block from where the program stands to ``end``, in one second."""
        d = self.decoder
        return self._straight_block((tuple(d.q), tuple(d.rot), d.tip), end, 1.0)

    def _bend_seconds(self, b):
        """The least time the machine's linear axes leave a block of a turning tool (`_bend`)."""
        limit = self.machine.max_normal_accel_mm_s2
        return 0.0 if limit is None else math.sqrt(sum(self._bend(b)) / limit)

    def _bend(self, b):
        """(how fast the linear axes' velocity changes over a block at its steady rate, the rounding in that): over the
        square of its time, the acceleration they need to follow it, which ``Machine.max_normal_accel_mm_s2`` holds
        (docs/multi-axis.md, 4.3). With the rotary joints still it is an arc's own. Where the control moves the joints
        the linear ones run straight. Where it holds the tip on its line while the joints turn, it is the greatest second
        difference of their positions over pieces of at most a twentieth of a radian, as the engine's lowering takes
        it."""
        c = b.motion.curve if b.motion is not None else None
        if b.law == 'polar':
            return _face_bend(self._about_axis(c)), 0.0
        if isinstance(c, Arc):
            return _arc_bend(c), 0.0
        turned = sum(math.radians(abs(z - a)) for a, z in zip(b.rotary_start, b.rotary_end))
        if b.law == 'joints' or turned <= _SAME:
            return 0.0, 0.0
        f, axes = self.program.frame, None
        if b.law == 'great_circle':
            axes = [tuple(_unit(self.kin.pose((0.0, 0.0, 0.0), r, 0.0)[1])) for r in (b.rotary_start, b.rotary_end)]
        parts = max(2, math.ceil(turned / _BEND_STEP_RAD - 1e-9))
        rot, places = tuple(b.rotary_start), []
        for k in range(parts + 1):
            s = k / parts
            if axes is None or k in (0, parts):
                rot = _mix(b.rotary_start, b.rotary_end, s)
            else:
                # On the great circle: (3.1), the same share of its angle.
                angle = _between(*axes)
                aim = axes[0]
                if angle > _SAME:
                    p, q = (math.sin(v * angle) / math.sin(angle) for v in (1 - s, s))
                    aim = tuple(_unit(tuple(p * x + q * y for x, y in zip(*axes))))
                near = rot
                found = [o.rotary_deg for o in self.kin.reach(aim, near)]
                rot = min(found, key=lambda r: sum(abs(x - y) for x, y in zip(r, near)))
            part = _add(f.origin_mm, _combine(_axes(f), _mix(b.tip_start, b.tip_end, s)))
            places.append(self.kin.linear(part, rot, b.gauge_length_mm))
        most = max(
            math.hypot(*(x - 2 * y + z for x, y, z in zip(*three))) for three in zip(places, places[1:], places[2:])
        )
        # Numeric safety: a second difference of positions this large.
        size = 1000.0 + max(sum(map(abs, p)) for p in places)
        return most * parts**2, 64 * math.ulp(1.0) * size * parts**2

    def _written_state(self, words, tip):
        """(machine position, rotary degrees, setup tip) at the end of a block, by its words as they are written."""
        d, gauge, goal = self.decoder, self.decoder._gauge(), tuple(self._next_angles)
        letters = self._surface_axes(words) if self.mode == 'cylindrical' else (0, 1, 2)
        place = list(d.position)
        for i, value in zip(letters, self._written(letters, [words[i] for i in letters])):
            place[i] = value
        if self.mode == 'tool_centre_point':
            tip = self._written_tip(tip, words, place)
            f = self.program.frame
            return self.kin.linear(_add(f.origin_mm, _combine(_axes(f), tip)), goal, gauge), goal, tip
        q = _add(place, d._joint_offset())
        return q, goal, d.to_setup(self.kin.pose(q, goal, gauge)[0])

    def _law_gap(self, out, start, end):
        """How far the law the control runs may be from the law the plan's motion states, between equal ends."""
        law = self._law()
        axis = out.pieces[0][0].motion.axis
        planned = 'fixed'
        if isinstance(axis, AxisTurn):
            planned = 'great_circle'
        elif isinstance(axis, AxisJoints):
            planned = 'tip_line' if axis.tip_line else 'joints'
        turned = sum(math.radians(abs(a - b)) for a, b in zip(start[1], end[1]))
        if planned == law or turned <= 1e-12:
            return 0.0, 0.0
        tip = angle = 0.0
        if 'joints' in (planned, law):
            bend, _ = _joints_bound(self.kin, start[0], start[1], end[0], end[1], self.decoder._gauge())
            tip = bend / 8
        if 'great_circle' in (planned, law) or planned == 'fixed':
            swept = _between(self._axis_at(start[1]), self._axis_at(end[1]))
            angle = _axis_bound(turned, swept)
        return tip, angle

    def _pole_gap(self, start, end):
        """Near the singular direction a control with a pole limit runs a great circle as linear joints instead, and
        may end the axis off by up to the limit (SINUMERIK Function Manual Transformations 06/2019, pp. 189-190)."""
        limit = math.radians(self.rw.pole_limit_deg or 0.0)
        if limit == 0 or self._law() != 'great_circle' or len(self.kin.joints) < 2:
            return 0.0
        work = [j for j in self.kin.joints if j.side == 'work']
        # The joint next to the work: the tool along it leaves it free (2.3).
        outer = work[-1] if work else self.kin.joints[0]
        pole = _components(_axes(self.kin.part_to_machine), _unit(outer.axis))
        a, b = self._axis_at(start[1]), self._axis_at(end[1])
        swept = _between(a, b)
        near = min(min(v, math.pi - v) for v in (_between(a, pole), _between(b, pole)))
        if near - swept > limit:
            return 0.0
        turned = sum(math.radians(abs(x - y)) for x, y in zip(start[1], end[1]))
        return _axis_bound(turned, swept) + (limit if near <= limit and turned > 1e-12 else 0.0)

    def _pose_refusal(self, motion, gap, turned, end):
        rw, m = self.rw, self.machine
        _, reach = _joints_bound(self.kin, end[0], end[1], end[0], end[1], self.decoder._gauge())
        half = math.radians(0.5 * 10**-rw.decimals)
        worst = max(range(len(reach)), key=lambda i: reach[i]) if reach else 0
        text = (
            f'{motion.operation}: the program\'s tool is {gap:.6f} mm and {math.degrees(turned):.6f} degrees from the '
            f'planned pose (allowed {m.tolerance_mm:g} mm, {rw.axis_tolerance_deg:g} degrees)'
        )
        if self.mode != 'tool_centre_point' and reach and reach[worst] * half > m.tolerance_mm / 4:
            text += (
                f'; a {self.letters[worst]} word is rounded to {rw.decimals} decimals, which moves the tool '
                f'{reach[worst] * half:.6f} mm at {reach[worst]:.1f} mm from that axis: more decimals, or the tool '
                'centre point mode'
            )
        return text

    @property
    def letters(self):
        return self.post.letters

    def _check_time(self, motion, seconds, speed, decoded):
        """The F word against the plan: a block that turns no joint runs at the planned ``speed``, one that turns takes
        the planned ``seconds``. The rounding of the position words is in the way F was worked out from, so all that is
        left to allow is the rounding of F itself, inverse time or not (a block's time and its F are inverse to each
        other in every rule of 4.4)."""
        run = decoded.run_mm
        if speed is not None:
            seconds = 60 * run / speed
        below, above = self.post.feed_rounding(self.decoder.feed_mode)
        if self._stepped_down:
            # The nearest step was over a limit: F is the one under it.
            below, above = below + above, 0.0
        asked = decoded.feed_word * decoded.seconds / seconds
        # The way was worked out from the words, and again from the joints.
        same = asked * (1e-9 + (_SAME_TIP_MM / run if run > _SAME else 0.0))
        right = -above - same <= asked - decoded.feed_word <= below + same
        text = f'{motion.operation}: the F word gives the block {decoded.seconds:.6g} s, the plan {seconds:.6g} s'
        if run > _SAME and motion.kind != 'rapid':
            planned, read = 60 * run / seconds, 60 * run / decoded.seconds
            if not right or abs(read - planned) > self.machine.feed_tolerance_mm_min:
                raise ValueError(f'{text}: the tool would feed at {read:.6g} mm/min, not {planned:.6g}')
        elif not right:
            raise ValueError(text)

    # What the machine may do.

    def _check_block(self, b):
        """A decoded block against the machine's own travel, rates and feeds."""
        m = self.machine
        self._read_start(b)
        for j, a, z in zip(self.kin.joints, b.rotary_start, b.rotary_end):
            for v in (a, z):
                if (
                    v is not None
                    and j.travel_deg is not None
                    and not (j.travel_deg[0] - _SAME <= v <= j.travel_deg[1] + _SAME)
                ):
                    raise ValueError(
                        f'the program turns {j.word} to {v:g} degrees, outside its travel {j.travel_deg[0]:g} to '
                        f'{j.travel_deg[1]:g}'
                    )
            if b.seconds and a is not None and z is not None:
                rate = 60 * abs(z - a) / b.seconds
                if rate > j.max_rate_deg_min * (1 + 1e-6):
                    raise ValueError(
                        f'the program turns {j.word} at {rate:.6g} degrees a minute; it reaches {j.max_rate_deg_min:g}'
                    )
        if None not in b.end and m.gauge_travel_mm is not None:
            self._check_travel(b)
        if not b.seconds or None in b.start or None in b.end:
            return
        if b.motion is not None and b.motion.feed_mm_min is not None and b.tip_start is not None:
            run = b.run_mm
            if run > _SAME and 60 * run / b.seconds > m.max_feed_mm_min * (1 + 1e-9):
                raise ValueError(
                    f'the program feeds at {60 * run / b.seconds:.6g} mm/min; the machine\'s maximum is '
                    f'{m.max_feed_mm_min:g}'
                )
        if m.max_axis_feed_mm_min is not None:
            for name, limit, reached in zip('XYZ', m.max_axis_feed_mm_min, self._axis_speeds(b)):
                if reached > limit * (1 + 1e-6):
                    raise ValueError(f'the program moves machine {name} at {reached:.6g} mm/min; it reaches {limit:g}')
        limit = m.max_normal_accel_mm_s2
        if limit is not None and b.tip_start is not None:
            bend, guard = self._bend(b)
            asked = (bend - guard) / b.seconds**2
            if asked > limit * (1 + 1e-6):
                raise ValueError(
                    f'the program needs {asked:.6g} mm/s2 of the linear axes to follow its path at the feed written; '
                    f'the machine allows {limit:g} (Machine.max_normal_accel_mm_s2)'
                )

    def _axis_speeds(self, b):
        """An upper bound of each linear axis's speed in the block, mm/min."""
        per = 60 / b.seconds
        c = b.motion.curve if b.motion is not None else None
        if isinstance(c, Arc) and b.law != 'polar':
            columns = [
                _components(self.decoder._columns(), _combine(_axes(self.program.frame), e))
                for e in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
            ]
            return [per * v for v in _arc_axis_travel(c, columns)]
        straight = [abs(z - a) for a, z in zip(b.start, b.end)]
        if b.law == 'joints':
            return [per * v for v in straight]
        if b.law == 'polar':
            # The radius changes no faster than the tip moves; Z linearly.
            run = _curve_length(c)
            return [per * run, 0.0, per * straight[2]]
        d = self.decoder
        f = self.program.frame
        ends = [_add(f.origin_mm, _combine(_axes(f), p)) for p in (b.tip_start, b.tip_end)]
        speed, bend = _linear_bound(self.kin, ends[0], b.rotary_start, ends[1], b.rotary_end, d._gauge())
        return [per * min(speed, v + bend / 2) for v in straight]

    def _check_travel(self, b):
        """Every machine position of the block inside the declared travel of the spindle's gauge line."""
        low, high = self.machine.gauge_travel_mm
        g = self.kin.gauge_mm

        def outside(q):
            for i in range(3):
                v = q[i] + g[i]
                if not low[i] - _SAME <= v <= high[i] + _SAME:
                    return i, v
            return None

        def refuse(found):
            i, v = found
            side, limit = ('below', low[i]) if v < low[i] else ('above', high[i])
            raise ValueError(
                f'the program takes the spindle gauge line to machine {"XYZ"[i]} {v:.6f}, {side} its limit {limit:g}'
            )

        for q in (b.start, b.end):
            if None not in q and (found := outside(q)):
                refuse(found)
        if None in b.start or b.motion is None:
            return
        c = b.motion.curve
        if b.law == 'polar':
            # The tool stays on machine X at the face point's radius, which
            # is greatest at an end of a line, or on the far side of an arc.
            o = self.decoder.to_setup((0.0, 0.0, 0.0))
            if isinstance(c, Arc):
                radius = math.hypot(c.start[0] - c.center[0], c.start[1] - c.center[1])
                far = math.hypot(c.center[0] - o[0], c.center[1] - o[1]) + radius
                now = math.hypot(c.start[0] - o[0], c.start[1] - o[1])
                if found := outside((b.start[0] + far - now, b.start[1], b.start[2])):
                    refuse(found)
            return
        if isinstance(c, Arc):
            directions = [
                _components(self.decoder._columns(), _combine(_axes(self.program.frame), e))
                for e in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
            ]
            for s in _arc_extremes(c, directions):
                q = _add(b.start, _combine(directions, _sub(_on_curve(c, s), c.start)))
                if found := outside(q):
                    refuse(found)
            return
        if b.law in ('tip_line', 'great_circle') and b.rotary_start != b.rotary_end:
            self._check_curved_travel(b, outside, refuse)

    def _check_curved_travel(self, b, outside, refuse):
        """A tool centre point block's machine path is curved: the line between two of its positions is right to its
        bend / 8, so the block is halved until that decides."""
        gauge = self.decoder._gauge()
        f = self.program.frame
        low, high = self.machine.gauge_travel_mm
        g = self.kin.gauge_mm

        def state(s):
            rot = _mix(b.rotary_start, b.rotary_end, s)
            part = _add(f.origin_mm, _combine(_axes(f), _mix(b.tip_start, b.tip_end, s)))
            return part, rot, self.kin.linear(part, rot, gauge)

        stack = [(0.0, state(0.0), 1.0, state(1.0), 0)]
        while stack:
            s0, a, s1, z, depth = stack.pop()
            _, bend = _linear_bound(self.kin, a[0], a[1], z[0], z[1], gauge)
            room = min(min(q[i] + g[i] - low[i], high[i] - q[i] - g[i]) for q in (a[2], z[2]) for i in range(3))
            if bend / 8 <= room + _SAME:
                continue
            middle = state((s0 + s1) / 2)
            if found := outside(middle[2]):
                refuse(found)
            if depth >= 24:
                raise ValueError('the program runs along the end of an axis\'s travel: it is not shown to stay inside')
            stack.append((s0, a, (s0 + s1) / 2, middle, depth + 1))
            stack.append(((s0 + s1) / 2, middle, s1, z, depth + 1))

    # Output.

    def finish(self, *, cancel=None):
        if not self._begun or self.finished:
            raise ValueError('generic finish lifecycle: drain pending source')
        self._cancel = cancel
        self._stop_if_cancelled()
        d, post = self.decoder, self.post
        row = _Row([])
        self._rows = []
        self._leave(row)
        if post.ends_without_length:
            self._cancel_length(row)
        if d.active is not None:
            self.ends = dict(
                machine_mm=tuple(d.q),
                rotary_deg=tuple(d.rot),
                tool=d.active.tool,
                start_deg=self._start_rot or self._opens_deg,
                opens_deg=self._opens_deg,
            )
        lines = post.write_block('on_finish', limit=16)
        actions = d.read(lines)
        if not d.ended or any(
            not isinstance(a, (Spindle, Coolant))
            or isinstance(a, Spindle)
            and a.rpm != 0
            or isinstance(a, Coolant)
            and a.mode != 'off'
            for a in actions
        ):
            raise ValueError('finish needs stopped spindle/coolant and end; no extra motion/effects')
        self.finished = True
        row.lines.extend(lines)
        self.report['joint_blocks'] = [len(s['blocks']) for s in self.setups]
        self._rest_on_angles()
        rows, self._rows = [*self._rows, row], []
        self._stamp(rows, self.program)
        return self._chunk(rows)

    @property
    def position_mm(self):
        if self.decoder is None:
            raise ValueError('begin engine first')
        return self.decoder.tip

    def start_axis(self, motion):
        """Which way the tool points as a decoded move of the present setup starts, in its coordinates; None along
        +Z."""
        axis = motion.axis
        if axis is None:
            return None
        if isinstance(axis, AxisTurn):
            return tuple(axis.start)
        return self.decoder.setup_axis(tuple(math.degrees(v) for v in axis.from_rad[: len(self.kin.joints)]))

    def _chunk(self, rows, carried=None, **extra):
        """The checked record of some rows, in the form ``PostEngine`` gives (ABI 5). ``carried``: the lines of the last
        row before them, when they go on with the same event."""
        lines, checked, maps = [], [], []
        for row in rows:
            first = self._lines_out + len(lines) + 1
            for text in row.lines:
                lines.append(
                    dict(
                        number=self._lines_out + len(lines) + 1,
                        event_index=row.event,
                        operation=row.operation,
                        motion_id=row.source if row.motion is not None else None,
                        text=text,
                    )
                )
            last = self._lines_out + len(lines)
            if row.event is None or row.motion is None and not row.effects and row.joints is None:
                # Lines of the engine's own (a mode, a brake), or a move
                # that rounds to no movement.
                continue
            interval = [first, last]
            if row.motion is not None and not row.lines and row.cycle is None and carried is not None:
                # A second move of the same lines (an engine's own approach, the
                # chords an arc is read as).
                interval = carried
            elif row.lines:
                carried = interval
            entry = dict(
                event_index=row.event,
                line_interval=interval,
                motion=None if row.motion is None else row.motion.to_dict()['motion'],
                deviation_bound_mm=row.deviation,
                control_effects=row.effects if row.motion is None else [],
            )
            if row.cycle is not None:
                entry['cycle_event_index'] = row.cycle
            if row.opens:
                entry['opens_cycle'] = True
            if row.motion is not None and row.motion.feed_mm_min is not None and row.seconds:
                entry['seconds'] = row.seconds
            if row.machine_mm is not None:
                entry['machine_mm'] = list(row.machine_mm)
            if row.offset_turns is not None:
                entry['offset_turns'] = row.offset_turns
            if row.ways is not None:
                entry['rotary_ways'] = [*row.ways, None][:2]
            if row.joints is not None:
                linear, rotary, independent = row.joints
                angles = [None if v is None else math.radians(v) for v in rotary]
                entry['axis_move'] = dict(
                    linear_mm=list(linear), rotary_rad=angles + [None] * (2 - len(angles)), independent=independent
                )
            checked.append(entry)
            maps.append(
                dict(
                    event_index=row.event,
                    line_interval=interval,
                    posted_motion_id=None if row.motion is None else row.motion.id,
                    source_motion_id=row.source,
                    source_event_sha256=row.digest,
                    source_fraction_interval=list(row.interval),
                    deviation_bound_mm=row.deviation,
                )
            )
        self._lines_out += len(lines)
        self._carried = carried
        data = dict(
            identity=self._identity,
            run_id=self.run_id,
            lines=lines,
            checked=checked,
            mappings=maps,
            scope='rotary: tip, tool axis, joint travel and time decoded from the words and compared with the plan',
            **extra,
        )
        return Chunk(json.dumps(data, separators=(',', ':')).encode())


def _axis_end(motion, engine, s):
    """The planned tool axis at fraction ``s``, from the motion alone (setup coordinates)."""
    axis = motion.axis
    if axis is None:
        return (0.0, 0.0, 1.0)
    if isinstance(axis, AxisTurn):
        return tuple(_apply(_matrix(_unit(axis.about), s * axis.angle_rad), axis.start))
    n = len(engine.kin.joints)
    rad = _mix(axis.from_rad[:n], axis.to_rad[:n], s)
    return engine.decoder.setup_axis(tuple(math.degrees(v) for v in rad))


def _chords(c, tolerance):
    """How many equal chords keep an arc within ``tolerance`` at equal progress: r a^2 / 8 for a chord of sweep a."""
    u, v, _ = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
    r = math.hypot(c.start[u] - c.center[u], c.start[v] - c.center[v])
    return max(1, math.ceil(abs(c.sweep_rad) * math.sqrt(r / (8 * tolerance)) - 1e-9))


def _curve_gap(plan, a, b, read):
    """A bound of the distance, at equal progress, between the part ``a`` to ``b`` of a planned curve and a decoded
    one."""
    if not isinstance(plan, Arc):
        if isinstance(read, Arc):
            return math.inf
        return max(math.dist(_on_curve(plan, a), read.start), math.dist(_on_curve(plan, b), read.end))
    u, v, k = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[plan.plane]
    x, y = plan.start[u] - plan.center[u], plan.start[v] - plan.center[v]
    r = math.hypot(x, y)
    # A declared end off the circle by its rounding (the plan's own tolerance).
    ends = max(
        math.dist(_on_curve(plan, a), read.start),
        math.dist(plan.end if b == 1 else _on_curve(plan, b), read.end),
    )
    slip = math.dist(plan.end, _on_curve(plan, 1.0)) if b == 1 else 0.0
    if not isinstance(read, Arc):
        return ends + slip + r * (plan.sweep_rad * (b - a)) ** 2 / 8
    if read.plane != plan.plane or read.sweep_rad * plan.sweep_rad <= 0:
        return math.inf
    center = math.hypot(read.center[u] - plan.center[u], read.center[v] - plan.center[v])
    p, q = read.start[u] - read.center[u], read.start[v] - read.center[v]
    radius = abs(math.hypot(p, q) - r)
    first = plan.sweep_rad * a
    cos, sin = math.cos(first), math.sin(first)
    x, y = x * cos - y * sin, x * sin + y * cos
    turn0 = abs(math.atan2(x * q - y * p, x * p + y * q))
    turn1 = turn0 + abs(read.sweep_rad - plan.sweep_rad * (b - a))
    level = max(abs(_on_curve(plan, a)[k] - read.start[k]), abs(plan.end[k] - read.end[k]) if b == 1 else 0.0)
    slip += math.dist(read.end, _on_curve(read, 1.0))
    whole = math.hypot(center + radius + r * turn1, level)
    # At equal progress the difference of the two is, between two places, no farther from the line between what it is there
    # than an eighth of its second derivative: places an eighth of a half turn apart tell what it is anywhere.
    own, other = r * (plan.sweep_rad * (b - a)) ** 2, math.hypot(p, q) * read.sweep_rad**2
    parts = max(1, math.ceil(abs(read.sweep_rad) / (math.pi / 8)))
    near = max(
        math.dist(_on_curve(plan, a + k / parts * (b - a)), _on_curve(read, k / parts)) for k in range(parts + 1)
    )
    return min(whole, near + (abs(own - other) + other * turn1) / (8 * parts**2)) + slip


def _arc_terms(c, directions):
    """Each machine axis of an arc as centre + p cos + q sin of the swept angle, with its rise along the axis."""
    u, v, k = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
    x, y = c.start[u] - c.center[u], c.start[v] - c.center[v]
    rise = c.end[k] - c.start[k]
    for i in range(3):
        p = directions[u][i] * x + directions[v][i] * y
        q = directions[v][i] * x - directions[u][i] * y
        yield p, q, directions[k][i] * rise


def _arc_extremes(c, directions):
    """Fractions of the arc where a machine axis may be at its greatest or least: its ends, and where its speed is
    zero."""
    out = {0.0, 1.0}
    for p, q, rise in _arc_terms(c, directions):
        r = math.hypot(p, q)
        if r == 0:
            continue
        # d/da (p cos a + q sin a + rise a / sweep) = 0
        value = -rise / c.sweep_rad / r
        if abs(value) > 1:
            continue
        base = math.atan2(q, p)
        for root in (base + math.asin(-value), base + math.pi - math.asin(-value)):
            turns = math.ceil(abs(c.sweep_rad) / math.tau) + 1
            for n in range(-turns, turns + 1):
                s = (root + n * math.tau) / c.sweep_rad
                if 0 <= s <= 1:
                    out.add(s)
    return sorted(out)


def _arc_axis_travel(c, directions):
    """The greatest rate of each machine axis along the arc, per unit of its progress."""
    out = []
    turns = math.ceil(abs(c.sweep_rad) / math.tau) + 1
    for p, q, rise in _arc_terms(c, directions):
        # The rate is greatest at an end, or where its own slope
        # p cos a + q sin a is zero.
        base = math.atan2(-p, q)
        at = [0.0, 1.0] + [(base + n * math.pi) / c.sweep_rad for n in range(-2 * turns, 2 * turns + 1)]
        rates = [
            abs((q * math.cos(s * c.sweep_rad) - p * math.sin(s * c.sweep_rad)) * c.sweep_rad + rise)
            for s in at
            if 0 <= s <= 1
        ]
        out.append(max(rates))
    return out


def _same_control(planned, read, machine):
    """The decoded effects of a control event against the event."""
    kind = _event_data(planned)['kind']
    if isinstance(planned, CutterCompensation):
        # With compensation_with_move the word is read in the move's block.
        if read and (len(read) != 1 or getattr(read[0], 'side', None) != planned.side):
            raise ValueError(f'cutter compensation {planned.side} was read as {read}')
        return
    if not read:
        raise ValueError(f'the {kind} event was read as nothing')
    last = read[-1]
    if type(last) is not type(planned) or any(type(e) is not type(planned) for e in read):
        raise ValueError(f'the {kind} event was read as {read}')
    if isinstance(planned, Spindle):
        same = abs(last.rpm - planned.rpm) <= 0.5 * 10**-machine.decimals + 1e-9
        same = same and (planned.rpm == 0 or last.direction == planned.direction)
    elif isinstance(planned, SpindleOrient):
        same = abs((last.edge_angle_deg - planned.edge_angle_deg + 180) % 360 - 180) <= 1e-6
    elif isinstance(planned, Dwell):
        step = max(machine.dialect.dwell_resolution_s, 0.001)
        same = planned.seconds - 1e-9 <= last.seconds <= planned.seconds + step + 1e-9
    elif isinstance(planned, (Beam, BeamPower)):
        # A power word has the control's resolution: the tolerance of the three-axis check (src/post_intent.rs,
        # same_power). Off is off.
        a, b = planned.power_percent, last.power_percent
        same = abs(a - b) <= min(0.5, 0.05 * a) and (a == 0) == (b == 0)
    else:
        same = _close(last.to_dict(), planned.to_dict())
    if not same:
        raise ValueError(f'the {kind} event {planned} was read as {last}')


def _close(a, b, slack=0.0):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_close(a[k], b[k], slack) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_close(x, y, slack) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        if not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
            return False
        return abs(a - b) <= max(slack, 1e-9 * max(1, abs(b)))
    return a == b


def turns_back(ends):
    """Whether a program run again finds its rotary joints elsewhere than it began (``RotaryPostEngine.ends``)."""
    return (
        ends is not None
        and None not in ends['machine_mm']
        and any(abs(a - b) > _SAME for a, b in zip(ends['rotary_deg'], ends['start_deg']))
    )


def turn_places(machine, index, ends):
    """Where else than the default a program may name its rotary joints (``RotarySetup.opening``), in the order they are
    tried. ``index``: its first setup's index position. ``ends``: where it leaves the machine."""
    places = []
    if index is not None and machine.crash_model.axes[2].max_mm > index[2] + 1e-6:
        places.append('top')
    if machine.tool_change_position_mode in ('table', 'z_home') and ends and ends['start_deg'] == ends['opens_deg']:
        places.append('tool_change')
    return places


def meets_again(ends, opened):
    """What a program meets as it is run again, by its opening blocks: how many things from the angles it ends at, and how
    many of them because it turns back, which it would not from the angles it began at. ``opened``: a new machine check
    (``MachineCrashSession``) that has been given those blocks."""
    if not turns_back(ends):
        return 0, 0

    def met(angles):
        rotary = [math.radians(v) for v in angles] + [0.0] * (2 - len(angles))
        found = json.loads(opened().opens_again(list(ends['machine_mm']), rotary, ends['tool']))
        return {(f['kind'], *sorted(f['bodies'])) for f in found}

    try:
        found = met(ends['rotary_deg'])
        return len(found), len(found - met(ends['start_deg'])) if found else 0
    except ValueError:
        # What stops the check of the opening stops that of the program, which says it.
        return 0, 0


def where_it_turns(first, places, write, meets, drop=lambda program: None):
    """The program that names its rotary joints where the turn a second run makes there, from the angles the program ends
    at, is shown clear of the machine and of the new blank: ``first`` (at the index position, or at the top of Z), else
    ``write(place)`` for the next of ``places``. Where a second run meets something at each of them, the first where that
    is not the turn's doing is taken, and the check of the program says it. Where it is the turn's at every one, the
    program names no joint it does not turn, and says what it rests on. ``meets(program)`` is its `meets_again`;
    ``drop`` lets go of one that is not taken. Every way to post a program chooses by this."""
    apart, chosen, mine = None, None, False
    try:
        for place in (None, *places):
            # A program that is not taken is let go of before the next is written: the two are the most a job holds.
            at, first = (first, None) if place is None else (write(place), None)
            found, turning = meets(at)
            if not found:
                chosen = at
                break
            if not turning and apart is None:
                apart, mine = at, place is not None
            elif place is not None:
                drop(at)
            at = None
        else:
            chosen = write('none') if apart is None else apart
    finally:
        if mine and apart is not chosen:
            drop(apart)
    return chosen


@dataclass(frozen=True)
class RotaryProgram:
    """A checked program: its ``text``, each setup with its decoded events (setup coordinates) and joint blocks, and
    what the check found (``RotaryPostEngine.report``). ``chunks`` are the checked records it was written in, a tuple of
    ``Chunk`` for each setup; the first has the bound machine and post (``data['definition']``). ``ends``: where it leaves
    the machine (``machine_mm``, ``rotary_deg``) with which ``tool`` in its spindle, and where the rotary joints stood as
    it started (``start_deg``) and in its first setup (``opens_deg``)."""

    text: str
    setups: tuple
    report: dict
    chunks: tuple = ()
    ends: dict | None = None

    @property
    def lines(self):
        return self.text.splitlines()


def post_setups(
    setups, machine, *, post=None, decoder=None, lowering=None, run_id=None, cancel=None, setup_tolerance_mm=None
):
    """One program from several setups of a part. ``setups`` are ``(program, RotarySetup)`` pairs (or programs alone),
    each program with its own ``frame`` in the part; events may hold a turning tool axis or :class:`PoseBlock`.

    A setup that names no mode is posted in the control's plane mode when it has one, and in its tool centre point
    mode when its tool axis turns; otherwise in explicit rotary positions."""
    pairs = [(s, RotarySetup()) if not isinstance(s, (tuple, list)) else tuple(s) for s in setups]
    if not pairs:
        raise ValueError('post_setups needs at least one setup')
    modes = machine.dialect.rotary_words.modes if machine.kinematics is not None else ()
    if machine.kinematics is None:
        raise ValueError("post_setups needs the machine's rotary axes (Machine.kinematics)")
    engine = PostEngine(
        machine,
        GCodePost if post is None else post,
        decoder=NativeGCodeDecoder if decoder is None else decoder,
        lowering=lowering,
        setup_tolerance_mm=setup_tolerance_mm,
    )
    parts = []
    for k, (program, setup) in enumerate(pairs):
        if setup.mode is None:
            turning = any(
                isinstance(e, PoseBlock) or 'axis' in _event_data(e).get('motion', ()) for e in program.events
            )
            wanted = 'tool_centre_point' if turning else 'plane'
            setup = replace(setup, mode=wanted if wanted in modes else 'joints')
        if k == 0:
            opening = engine.begin(program, run_id=run_id, cancel=cancel, setup=setup)
        else:
            closing, opening = engine.next_setup(program, setup)
            if closing is not None:
                parts[-1].append(closing)
        parts.append([] if opening is None else [opening])
        parts[-1].extend(engine.consume_events(program.events, cancel=cancel))
    parts[-1].append(engine.finish(cancel=cancel))
    text = ''.join(c.text for part in parts for c in part)
    return RotaryProgram(text, tuple(engine.setups), engine.report, tuple(map(tuple, parts)), engine.ends)
