"""Bevel programs (``BevelCut``) for a beam on a rotator and a tilt: LinuxCNC 2.9 with ``5axiskins``, for a plasma torch
or a laser head, and Hypertherm EDGE Connect with a tilt-rotator. See docs/multi-axis-controllers.md, sections 4 and 6,
and docs/operations/bevel-cutting.md. A laser on a SINUMERIK 840D sl is ``siemens840d_bevel_laser_post.py``.

Both are lowered by the engine (``native.lower_pose_motions``) and written, read back and compared by the rotary posting
path (``camlib.multiaxis_post``). What a beam adds to it is in :class:`BevelEngine`: the joints of a whole cut are
chosen before it is fired, the head turns with the beam off, and the rotator is turned to a later tilt on the way
along the upright cuts before it, never over one place with the beam on.

LinuxCNC (source and documentation at commit 401819e): X Y Z are the nozzle on its line, B and C linear with it, ``M3``
fires and ``M5`` stops the torch. A laser takes its power from an analog output in step with the motion and its assist
gas from the program (:class:`LinuxCNCLaserBevelPost`). EDGE Connect (Programmer Reference 809550 rev. 6.1, [HYP]): X Y
are the head's pivot point, the rotator follows the path (``M29``), the tilt is ``A``, ``M07`` and ``M08`` cut on and
off, and the height is the control's. Its ``G93`` is a pivot length and its ``G43`` a kerf: neither is written, and both
are refused when read.

What a machine must say about itself is asked for by name; nothing is assumed. No controller connection or machine
qualification: verify on the machine before cutting.
"""

from dataclasses import dataclass, replace
import math
import re

from camlib.kinematics import Kinematics, RotaryJoint
from camlib.motion import (
    Arc,
    AxisJoints,
    Beam,
    BeamStart,
    Dwell,
    HeightControl,
    Line,
    Motion,
    WorkFrame,
    WorkOffset,
)
from camlib.multiaxis_post import (
    _SAME,
    DecodedBlock,
    PoseBlock,
    RotaryDecoder,
    RotaryGCodeDecoder,
    RotaryGCodePost,
    RotaryPost,
    RotaryPostEngine,
    _add,
    _axes,
    _axis_end,
    _between,
    _combine,
    _linear_bound,
    _mix,
    _on_curve,
    _Row,
    _same_control,
    _share_of_feed,
    post_setups,
)
from camlib.post import GCodeDecoder, GCodeDialect, GCodePost, Machine, RotaryWords, _event_data
from camlib.postprocessor import _typed
from linuxcnc_rotary_post import rotary_words

# Two directions of the beam nearer than this (rad) are one: the rounding of a
# plan's own vectors.
_STILL = 1e-8


def _wrap(angle):
    """An angle in degrees as the shortest turn, above -180 to 180."""
    return 180.0 - (180.0 - angle) % 360.0


class BevelEngine(RotaryPostEngine):
    """The rotary posting path for a beam on a tilting head. It takes a cut as a whole, from the rapids that bring the
    torch to it to the beam's end, and refuses one that turns the head over one place with the beam on."""

    # The joints of every move are chosen here, the head's place over the next
    # cut with them.
    turns_back = False

    def __init__(self, machine, post=None, *, decoder=None, lowering=None, setup_tolerance_mm=None):
        super().__init__(machine, post, decoder=decoder, lowering=lowering, setup_tolerance_mm=setup_tolerance_mm)
        joints = self.kin.joints
        flat = [abs(j.axis[2]) / math.sqrt(sum(v * v for v in j.axis)) for j in joints]
        if (
            [j.side for j in joints] != ['head', 'head']
            or abs(flat[0] - 1) > _SAME
            or flat[1] > _SAME
            or tuple(self.kin.tool_axis) != (0, 0, 1)
            or tuple(self.kin.part_to_machine.z) != (0, 0, 1)
        ):
            raise ValueError(
                'a bevel head is two joints in the head: a rotator about machine Z, then a tilt square to it, over a '
                'level sheet'
            )
        self._waiting = []
        self._run = None
        self._plan = {}
        # How often the rotator was turned on the way along an upright cut.
        self.report['turned_on_the_way'] = 0

    def begin(self, program, *, run_id=None, cancel=None, setup=None):
        if tuple(program.frame.z) != (0, 0, 1):
            raise ValueError(f'setup {program.id}: a bevel is cut in a level sheet, its Z up')
        chunk = super().begin(program, run_id=run_id, cancel=cancel, setup=setup)
        for text in self.post.premises():
            self._premise(text)
        return chunk

    def finish(self, *, cancel=None):
        if self._run is not None:
            raise ValueError('the events end with the beam on')
        return super().finish(cancel=cancel)

    def consume_events(self, events, *, cancel=None):
        return super().consume_events(self._chains(events), cancel=cancel)

    def _chains(self, events):
        """The events with every cut's moves given their joints. Whatever was yielded before has been written when the
        next is asked for, so the decoder says where the head stands."""
        for source in events:
            if isinstance(source, PoseBlock):
                raise ValueError('a bevel head takes its moves as they were planned, not as joint blocks')
            event = _typed(_event_data(source))
            firing = isinstance(event, (Beam, BeamStart)) and event.power_percent > 0
            if isinstance(event, Motion):
                (self._waiting if self._run is None else self._run).append(event)
            elif self._run is not None:
                self._run.append(event)
                if isinstance(event, Beam) and not firing:
                    waiting, self._waiting, run, self._run = self._waiting, [], self._run, None
                    self._know([*waiting, *run])
                    yield from self._cut_whole(waiting, run)
            elif firing:
                self._run = [event]
            else:
                yield from self._idle()
                yield event
        if self._run is None:
            yield from self._idle()

    def _idle(self):
        waiting, self._waiting = self._waiting, []
        if waiting:
            self._know(waiting)
            yield from self._moved(waiting, None)

    def _know(self, events):
        """The plan's own moves, which every written one is compared with."""
        self._plan = {e.id: e for e in events if isinstance(e, Motion)}

    def _to_part(self, v):
        return _combine(_axes(self.program.frame), v)

    def _block(self, motion, first, last, seconds=None):
        """A move with its joints at both ends (degrees)."""
        gauge, origin = self.decoder._gauge(), self.program.frame.origin_mm
        places = [_add(origin, self._to_part(p)) for p in (motion.curve.start, motion.curve.end)]
        joints = tuple((self.kin.linear(p, r, gauge), tuple(r)) for p, r in zip(places, (first, last)))
        if seconds is None and motion.feed_mm_min is None and not self._rapid_runs_straight():
            # Written as a feed move, with the time the axes need for it.
            run, _ = _linear_bound(self.kin, places[0], first, places[1], last, gauge)
            turns = [abs(b - a) / j.max_rate_deg_min for j, a, b in zip(self.kin.joints, first, last)]
            seconds = 60 * max(run / self._clear_feed(), *turns) * (1 + 1e-6)
            if self.machine.max_normal_accel_mm_s2 is not None:
                ends = [(q, r, tuple(p)) for (q, r), p in zip(joints, (motion.curve.start, motion.curve.end))]
                seconds = max(seconds, self._bend_seconds(self._straight_block(*ends, 1.0)) * (1 + 1e-6))
        if seconds is None:
            speed = motion.feed_mm_min or self.machine.rapid_mm_min
            seconds = 60 * math.dist(motion.curve.start, motion.curve.end) / speed
        turns = any(abs(a - b) > _SAME for a, b in zip(first, last))
        axis = None
        if turns or abs(first[1]) > _SAME:
            rad = [tuple(math.radians(v) for v in r) for r in (first, last)]
            axis = AxisJoints(*rad, self._law() != 'joints')
        return PoseBlock(replace(motion, axis=axis), joints, seconds)

    def _cut_whole(self, waiting, run):
        """One firing of the beam: its joints first, then the way there, then the cut."""
        planned = [e for e in run if isinstance(e, Motion)]
        if not planned:
            raise ValueError('the beam is fired and stopped without a move')
        blocks = self._chosen(planned, bool(waiting))
        yield from self._moved(waiting, blocks[0].joints[0][1])
        k = 0
        for event in run:
            if not isinstance(event, Motion):
                yield event
                continue
            while k < len(blocks) and blocks[k].motion.id == event.id:
                yield blocks[k]
                k += 1

    def _chosen(self, planned, free):
        """The cut's blocks, from the joints nearest to where the head stands that take it all the way: either solution
        of its first direction, a whole turn of the rotator more or less where its travel allows. ``free``: the head
        can turn on the way there."""
        now = tuple(self.decoder.rot)
        axis = self._to_part(_axis_end(planned[0], self, 0.0))
        travel = self.kin.joints[0].travel_deg
        turns = (0,) if travel is None else (0, 360, -360, 720, -720)
        starts = [
            (s.rotary_deg[0] + turn, s.rotary_deg[1])
            for s in self.kin.reach(axis, now)
            for turn in turns
            if turn == 0 or travel[0] <= s.rotary_deg[0] + turn <= travel[1]
        ]
        starts.sort(key=lambda r: (abs(r[0] - now[0]), abs(r[1] - now[1])))
        if not free:
            near = self.rw.axis_tolerance_deg
            starts = [r for r in starts if all(abs(a - b) <= near for a, b in zip(r, now))]
        why = f'{planned[0].operation}: the beam is fired before the head has been turned to the cut'
        for k, start in enumerate(starts):
            self._stop_if_cancelled()
            try:
                return self._turned(self._lower(planned, start), free)
            except ValueError as e:
                why = str(e) if k == 0 else why
        raise ValueError(why)

    def _turned(self, blocks, free):
        """The blocks without the turns of the rotator in place that the lowering puts where the beam leaves the
        vertical: an upright beam does not mind the rotator, so it turns on the way along the upright cuts before."""
        out = []
        for b in blocks:
            if not b.reposition:
                out.append(b)
                continue
            now, then = (r for _, r in b.joints)
            k = len(out)
            while k and self._upright_at(out[k - 1], now):
                k -= 1
            if k == 0 and free:
                # Upright since it is fired: the head comes turned.
                out = [self._along(x, then, then, x.seconds) for x in out]
                continue
            rotator = self.kin.joints[0]
            turn = then[0] - now[0]
            needed = 60 * abs(turn) / rotator.max_rate_deg_min
            if rotator.max_acceleration_deg_s2 is not None:
                needed += rotator.max_rate_deg_min / 60 / rotator.max_acceleration_deg_s2
            first, time = len(out), 0.0
            while first > k and time < needed:
                first -= 1
                time += out[first].seconds
            if time <= 0:
                tilt = self.kin.joints[1]
                raise ValueError(
                    f'{b.motion.operation}: near {tuple(round(v, 3) for v in b.motion.curve.start)} the rotator '
                    f'{rotator.word} would turn {abs(turn):.1f} degrees over one place with the beam on, which burns '
                    f'it out: cut it on a head whose {tilt.word} tilts to both sides, or stop at the corners '
                    '(corner_loops=False, repierce_corners=True) so that the head turns with the beam off'
                )
            slower, done = max(1.0, needed / time), 0.0
            for i in range(first, len(out)):
                x = out[i]
                a = now[0] + turn * done / time
                done += x.seconds
                last = then[0] if i + 1 == len(out) else now[0] + turn * done / time
                out[i] = self._along(x, (a, then[1]), (last, then[1]), x.seconds * slower)
            self.report['turned_on_the_way'] += 1
        return out

    @staticmethod
    def _upright_at(block, rotary):
        return all(abs(r[1]) <= _SAME and abs(r[0] - rotary[0]) <= _SAME for _, r in block.joints)

    def _along(self, block, first, last, seconds):
        """An upright block with the rotator elsewhere, or turning."""
        made = self._block(block.motion, first, last, seconds)
        slower = seconds > block.seconds * (1 + 1e-12)
        motion = made.motion
        if slower:
            motion = replace(motion, feed_mm_min=motion.feed_mm_min * block.seconds / seconds)
        return replace(block, motion=motion, joints=made.joints, seconds=seconds, limited=block.limited or slower)

    def _moved(self, moves, goal):
        """The rapids to a cut, the head turned to ``goal`` (degrees) by the last that turns it (None: as each move
        says). It turns where the plan turned it, over the sheet, with every joint linear: its tilt stays between the
        tilts of the two ends, which is what the torch was proven clear of the sheet at."""
        now = at = tuple(self.decoder.rot)
        ends = [[self._to_part(_axis_end(m, self, s)) for s in (0.0, 1.0)] for m in moves]
        turning = [k for k, (a, b) in enumerate(ends) if _between(a, b) > _STILL]
        out = []
        for k, m in enumerate(moves):
            to = at
            if k in turning:
                last = goal is not None and k == turning[-1]
                to = goal if last else self.kin.reach(ends[k][1], at)[0].rotary_deg
            out.append((m, at, to))
            at = to
        if goal is not None and any(abs(a - b) > _SAME for a, b in zip(at, goal)):
            # One direction, other joints: turned at the greatest height.
            if turning or not moves:
                raise ValueError('the plan does not turn the head to where the next cut starts')
            top = max(max(m.curve.start[2], m.curve.end[2]) for m in moves)
            level = [k for k, m in enumerate(moves) if min(m.curve.start[2], m.curve.end[2]) >= top - 1e-6]
            if level:
                far = max(level, key=lambda k: (math.dist(moves[k].curve.start, moves[k].curve.end), -k))
                out = [(m, now if k <= far else goal, now if k < far else goal) for k, m in enumerate(moves)]
            else:
                high = next((k + 1 for k, m in enumerate(moves) if m.curve.end[2] >= top - 1e-6), 0)
                place = moves[high].curve.start if high < len(moves) else moves[-1].curve.end
                out = [(m, *((now, now) if k < high else (goal, goal))) for k, m in enumerate(moves)]
                near = moves[min(high, len(moves) - 1)]
                out.insert(high, (replace(near, curve=Line(place, place)), now, goal))
        for m, a, b in out:
            yield self._block(m, a, b)

    def _turn_in_tip_mode(self, row, target):
        """An upright torch on the rotator's own axis stays where it is while that turns: one block, not steps."""
        d, post = self.decoder, self.post
        upright = abs(d.rot[1]) <= _SAME and abs(target[1]) <= _SAME
        if upright and self._rapid_runs_straight() and post.cuts(d.rot, target) == 1:
            place, _ = self.kin.pose(d.q, target, d._gauge())
            if math.dist(d.to_setup(place), d.tip) <= 1e-6:
                words = [
                    post.rotary_word(j.word, a, b)
                    for j, a, b in zip(self.kin.joints, target, d.rot)
                    if abs(a - b) > _SAME
                ]
                place = self._words_for(d.tip, rotary=target)
                self._own(row, post.block(post.on_straight, True, (0, 1, 2), list(place), words, None), rotary=target)
                return
        super()._turn_in_tip_mode(row, target)

    def _given_pose(self, block):
        """A sheet no edge of which leans is posted in the joints mode, where an arc is one word of the control's (G2,
        G3): it is written, read back and compared as any arc of an upright tool, from the plan's own curve. (In the
        tool centre point mode the lowering has made chords of it.)"""
        if not isinstance(block.motion.curve, Arc):
            super()._given_pose(block)
            return
        plan = self._plan[block.motion.id]
        if any(abs(a - b) > _SAME for a, b in zip(block.joints[0][1], block.joints[1][1])):
            raise ValueError(
                f'{plan.operation}: the rotator {self.letters[0]} would turn along the arc of move {plan.id}, which no '
                "arc word says: post the setup in the 'tool_centre_point' mode"
            )
        self.report['lowest_feed_ratio'] = min(self.report['lowest_feed_ratio'], _share_of_feed(block))
        self._fixed(replace(plan, feed_mm_min=block.motion.feed_mm_min))

    def _pose_block(self, out):
        # A block of less than one word is not written: nothing is read then.
        self.decoder.blocks = []
        super()._pose_block(out)
        for b in self.decoder.blocks:
            self._against_plan(self._plan[out.pieces[-1][0].motion.id], b)

    def _against_plan(self, plan, b):
        """A block as it was read against the move as it was planned: nothing the lowering made enters."""
        limit = self.rw.axis_tolerance_deg
        rapid = plan.feed_mm_min is None
        tilts = [math.degrees(_between(_axis_end(plan, self, s), (0.0, 0.0, 1.0))) for s in (0.0, 1.0)]
        for s in (0.25, 0.5, 0.75, 1.0):
            rot = _mix(b.rotary_start, b.rotary_end, s)
            if b.law == 'joints':
                tip = self.decoder.to_setup(self.kin.pose(_mix(b.start, b.end, s), rot, b.gauge_length_mm)[0])
            else:
                tip = _mix(b.tip_start, b.tip_end, s)
            axis = self.decoder.setup_axis(rot)
            if rapid and s < 1:
                # The head turns on its joints, not on the plan's circle.
                if math.degrees(_between(axis, (0.0, 0.0, 1.0))) > max(tilts) + limit:
                    raise ValueError(f'{plan.operation}: the program tilts the torch past both ends of a rapid')
                continue
            along = _nearest(plan.curve, tip)
            off = math.dist(_on_curve(plan.curve, along), tip)
            turned = math.degrees(_between(axis, _axis_end(plan, self, along)))
            if rapid and math.dist(tip, plan.curve.end) > self.machine.tolerance_mm:
                # A rapid written in parts.
                continue
            if off > self.machine.tolerance_mm or turned > limit:
                raise ValueError(
                    f'{plan.operation}: move {plan.id} is read back {off:.6f} mm and {turned:.6f} degrees from the '
                    'planned torch'
                )


def _nearest(curve, p):
    """The fraction of a planned curve nearest to a point."""
    if isinstance(curve, Arc):
        a = (curve.start[0] - curve.center[0], curve.start[1] - curve.center[1])
        b = (p[0] - curve.center[0], p[1] - curve.center[1])
        turn = math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])
        way = math.copysign(1.0, curve.sweep_rad)
        fraction = (turn * way) % math.tau / abs(curve.sweep_rad)
        # Just before its start is its start, not nearly a whole turn on.
        return 0.0 if (math.tau - fraction * abs(curve.sweep_rad)) < 1e-3 and fraction > 1 else min(1.0, fraction)
    way = [b - a for a, b in zip(curve.start, curve.end)]
    square = sum(v * v for v in way)
    if square == 0:
        return 1.0
    return min(1.0, max(0.0, sum((x - a) * v for x, a, v in zip(p, curve.start, way)) / square))


class _BeamWatch:
    """What a program may not do with its beam on, read from its words alone. Mix it in front of a rotary decoder."""

    def _commit(self, before, before_rot, law, seconds, rapid, context, words=None, independent=False, curve=None):
        tip = self.tip
        turned = [abs(a - b) for a, b in zip(before_rot, self.rot) if a is not None]
        out = super()._commit(before, before_rot, law, seconds, rapid, context, words, independent, curve)
        if self.rpm and max(turned, default=0.0) > _SAME and (rapid or math.dist(tip, self.tip) <= 1e-6):
            raise ValueError(
                'the beam is left on while the head turns '
                + ('at the rapid rate' if rapid else 'over one place')
                + ': stop it first'
            )
        if self.rpm and rapid:
            raise ValueError('NC rapid with the beam on: stop it first')
        return out


# LinuxCNC.


def five_axis_kins(
    pivot_length_mm,
    *,
    c_rate_deg_min,
    b_rate_deg_min,
    b_travel_deg,
    c_travel_deg=None,
    part_to_machine=WorkFrame(),
):
    """The head of LinuxCNC's ``5axiskins`` (src/emc/kinematics/5axiskins.c, ``fiveaxis_KinematicsForward``): with ``L =
    pivot-length`` the tip is ``X + L sin B cos C``, ``Y + L sin B sin C``, ``Z + L - L cos B``, so C turns about +Z
    and B about -Y ("The direction of the tilt axis is the opposite of the conventional axis direction", its note 10).
    ``pivot_length_mm`` is from the head's gauge line up to where the two axes meet: the module's pin must be that and
    the tool's length ("typ: mechanical_pivot_length + motion.tooloffset.z", its note 1)."""
    pivot = (0, 0, pivot_length_mm)
    return Kinematics(
        (
            RotaryJoint(
                'C', 'head', (0, 0, 1), pivot, c_rate_deg_min, travel_deg=c_travel_deg, wraps=c_travel_deg is None
            ),
            RotaryJoint('B', 'head', (0, -1, 0), pivot, b_rate_deg_min, travel_deg=b_travel_deg),
        ),
        part_to_machine=part_to_machine,
    )


def linuxcnc_words(
    *,
    decimals,
    axis_tolerance_deg,
    inverse_time_decimals,
    kinematics_words,
    tool_length_wired,
    w_at_zero,
    blend_mm,
    arc_ok=None,
):
    """What a program needs from the configuration.

    ``kinematics_words``: the words that select ``5axiskins`` and the identity kinematics, ``('M428', 'M429')`` in the
    shipped bridgemill configuration. ``tool_length_wired``: ``motion.tooloffset.z`` is added to the pivot length pin.
    ``w_at_zero``: W, which the module needs and adds to the pivot length, stands at 0; no W is written. ``blend_mm`` is
    P of ``G64 P Q0`` ("the actual path will be no more than P- away from the programmed endpoint", g-code.adoc, G64),
    counted in every block's error. ``arc_ok``: ``(input, seconds)`` of the plasma supply's arc-OK contact, "usually
    connected to one of the motion.digital-in-<nn> pins for use from G-code with M66" (plasma-cnc-primer.adoc): the
    program then waits for it after every ``M3`` and aborts when it does not come. None: it does not wait."""
    if w_at_zero is not True:
        raise ValueError('5axiskins adds W to the pivot length: declare w_at_zero=True, that W stands at 0')
    if not (math.isfinite(blend_mm) and blend_mm > 0):
        raise ValueError('blend_mm is the P of G64: a positive distance')
    if arc_ok is not None:
        number, seconds = arc_ok
        if type(number) is not int or number < 0 or not (math.isfinite(seconds) and seconds > 0):
            raise ValueError('arc_ok is (the digital input\'s number, the seconds to wait for it)')
    words = rotary_words(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        wrapped=(False, False),
        inverse_time_decimals=inverse_time_decimals,
        tool_centre_words=kinematics_words,
        tool_length_wired=tool_length_wired,
    )
    control = dict(words.control)
    control['blend_mm'] = float(blend_mm)
    if arc_ok is not None:
        control['arc_ok'] = (arc_ok[0], float(arc_ok[1]))
    return replace(words, control=control, tool_centre_deviation_mm=float(blend_mm))


def linuxcnc_machine(name, torch, kinematics, words, *, dwell_max_s, **settings):
    """``torch``: its ToolSetting; ``settings`` are ``camlib.post.Machine``'s."""
    return _linuxcnc_machine(name, torch, kinematics, words, dict(dwell_max_s=dwell_max_s), settings)


def _linuxcnc_machine(name, beam, kinematics, words, dialect, settings):
    if settings.get('output_units') != 'mm':
        raise ValueError('this post writes millimetres (G21), which the P of its G64 is in too: output_units="mm"')
    dialect = GCodeDialect.linuxcnc(rotary_words=words, beam_s_max=1, **dialect)
    dialect = dialect.with_commands(exact_stop='G64', flood=None, mist=None)
    return Machine(name, (beam,), dialect=dialect, kinematics=kinematics, flood=False, mist=False, **settings)


def _number(value):
    return f'{value:.6f}'.rstrip('0').rstrip('.')


def _path_word(words):
    return f'G64 P{_number(words.declared("blend_mm", "the P of G64"))} Q0'


def _arc_wait(words, fired):
    """The blocks after the ``fired``-th torch-on word: wait for the arc, and stop when it does not come ("If the
    timeout is exceeded, the wait is interrupt, and the variable #5399 will be holding the value -1", m-code.adoc,
    M66)."""
    arc = words.option('arc_ok')
    if arc is None:
        return []
    label = 100 + fired
    return [
        f'M66 P{arc[0]} L3 Q{_number(arc[1])}',
        f'O{label} IF [#5399 LT 0]',
        'M5',
        '(ABORT, camlib: the arc did not transfer)',
        f'O{label} ENDIF',
    ]


class LinuxCNCBevelPost(RotaryGCodePost):
    version = 'linuxcnc-bevel-1'
    engine_type = BevelEngine

    def premises(self):
        return (
            'W stands at 0 and is not written: 5axiskins adds it to the pivot length',
            'the 5axiskins.pivot-length pin is the declared pivot length and the torch\'s tool offset',
        )

    def on_begin(self, program):
        # The control starts in kinematics type 0, 5axiskins itself: the words
        # before the first cut are joints.
        self.emit(self.rw.declared('tool_centre_off', 'the word that selects the identity kinematics'))
        super().on_begin(program)
        self._lines = [_path_word(self.rw) if line == 'G64' else line for line in self._lines]
        self._fired = 0

    def on_beam(self, event):
        """``M3 S1`` with the torch's relay on ``spindle.0.on`` ("Torch On (output) ... Usually connected to
        spindle.0.on", plasma-cnc-primer.adoc). The task starts it when the motion before it has ended."""
        if event.power_percent not in (0, 100):
            raise ValueError(
                f'the cut asks for {event.power_percent:g} % power, and a plasma supply takes none from the program: '
                'plan with power_percent=100'
            )
        super().on_beam(event)
        if event.power_percent:
            for line in _arc_wait(self.rw, self._fired):
                self.emit(line)
            self._fired += 1


class LinuxCNCBevelDecoder(_BeamWatch, RotaryGCodeDecoder):
    version = 'linuxcnc-bevel-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        # Whether the program has said which kinematics it starts in.
        self.stated = False
        self._fired = 0
        self._waits = []

    def mode_block(self, body, context):
        if body == self.rw.option('tool_centre_off') and self.mode == 'joints':
            self.stated = True
            return []
        return super().mode_block(body, context)

    def straight(self, rapid, machine, values, angles, context):
        if not self.stated:
            raise ValueError(
                'NC moves before the kinematics are stated: the control starts in its tool centre point type, where '
                'the words are not the joints'
            )
        return super().straight(rapid, machine, values, angles, context)

    def read_line(self, line, context=None):
        text = line.strip()
        if self._waits:
            want = self._waits.pop(0)
            if text != want:
                raise ValueError(f'after the torch-on word the program waits for the arc: {want!r} is missing')
            return []
        if text.startswith('G64'):
            if text != _path_word(self.rw):
                raise ValueError(f'NC path mode {text!r}: the declared blend is {_path_word(self.rw)}')
            text = 'G64'
            line = text
        events = super().read_line(line, context)
        if any(isinstance(e, Beam) and e.power_percent for e in events):
            self._waits = _arc_wait(self.rw, self._fired)
            self._fired += 1
        return events

    def check_end(self):
        super().check_end()
        if self._waits:
            raise ValueError('the program ends in the wait for the arc')


def post_linuxcnc_bevel(setups, machine, **options):
    """One program from ``(program, RotarySetup)`` pairs; the setups need an ``index_position_mm``, where the head turns
    before the first cut and back to zero after the last."""
    return post_setups(setups, machine, post=LinuxCNCBevelPost, decoder=LinuxCNCBevelDecoder, **options)


# A laser.


class LaserBevelEngine(BevelEngine):
    """The bevel engine for a laser: it fires over an open kerf with the words it pierces with, since it needs no plate
    to start on, and the height sensor is not asked for a tilt its owner does not say it reads the sheet at."""

    def _cut_whole(self, waiting, run):
        self._sensed(run)
        yield from super()._cut_whole(waiting, run)

    def _sensed(self, run):
        on, most = False, self.rw.option('height_sensor_max_tilt_deg')
        operation = next((e.operation for e in run if isinstance(e, Motion)), self._operation)
        for e in run:
            if isinstance(e, HeightControl):
                on = e.on
                if on and most is None:
                    raise ValueError(
                        f'{operation}: the cut has height control on, and this machine declares no height '
                        'sensor: declare it with height_sensor_max_tilt_deg, the greatest tilt its maker says it reads '
                        'the sheet at, or plan with height_control="off", which holds the planned height'
                    )
            elif on and isinstance(e, Motion):
                lean = max(math.degrees(_between(_axis_end(e, self, s), (0.0, 0.0, 1.0))) for s in (0.0, 1.0))
                if lean > most + self.rw.axis_tolerance_deg:
                    raise ValueError(
                        f'{e.operation}: height control is on over a cut tilted {lean:.1f} degrees, and the height '
                        f'sensor reads the sheet up to {most:g} (height_sensor_max_tilt_deg): plan with '
                        'height_control="straight" or "off"'
                    )

    def _control(self, event):
        if not isinstance(event, BeamStart):
            return super()._control(event)
        fired = Beam(event.power_percent)
        self.post._placed = (False, False, False)
        lines = self.post.write_block('on_beam', fired)
        # No word says what the beam stands over: that is the plan's.
        _same_control(fired, self.decoder.read(lines, None), self.machine)
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row(lines, effects=[event.to_dict()]))


def laser_control(*, beam_off_when_stopped, gas, gas_flow_s, height_sensor_max_tilt_deg):
    """What every laser post needs said of the head, checked."""
    if beam_off_when_stopped is not True:
        raise ValueError(
            'no word of a program stops the beam where the operator, an alarm or an emergency stop holds the program '
            'inside a cut: the machine has to, and until it does a laser stays on over one place. Wire it so and '
            'declare beam_off_when_stopped=True'
        )
    if not (math.isfinite(gas_flow_s) and gas_flow_s >= 0) or gas is None and gas_flow_s:
        raise ValueError('gas_flow_s is the time from the opening of the assist gas (gas) to its full flow, 0 or more')
    most = height_sensor_max_tilt_deg
    if most is not None and not (math.isfinite(most) and 0 <= most < 90):
        raise ValueError('height_sensor_max_tilt_deg is a tilt from the vertical, 0 to under 90 degrees')
    return dict(gas=gas, gas_flow_s=float(gas_flow_s), height_sensor_max_tilt_deg=most)


_LINUXCNC_GAS = re.compile(r'M64 P([0-9]+)')


def linuxcnc_laser_words(
    *,
    beam_off_when_stopped,
    gas,
    gas_flow_s=0.0,
    height_output=None,
    height_sensor_max_tilt_deg=None,
    **configuration,
):
    """What a laser's program needs from the configuration: ``configuration`` is :func:`linuxcnc_words`'s, without
    ``arc_ok``.

    ``beam_off_when_stopped``: True when the HAL stops the beam while the program is paused or its feed is held at 0. An
    abort or an emergency stop stops the spindle by itself (``emcSpindleAbort``, src/emc/task/emctask.cc and
    emctaskmain.cc); a pause, a feed hold or a feed override of 0 leaves ``spindle.0.on`` as it is, the head standing
    over the cut. (Standing still alone is no such stop: the plate is pierced so.)

    ``gas``: the words that open and shut the assist gas, a digital output ``('M64 P1', 'M65 P1')`` ("turn on digital
    output immediately", m-code.adoc, M62-M65) or a coolant output ``('M8', 'M9')`` ("M7 and M8 can be used to turn on
    any output via G-code", the same, M7 M8 M9); None: the program does not work it. ``gas_flow_s``: how long it takes
    to flow, waited for before the beam is fired. ``height_output``: the digital output that lets the head's own height
    follower correct the programmed height (``M62`` and ``M63``, in step with the motion); needed for a plan with
    ``height_control``, with ``height_sensor_max_tilt_deg``, the greatest tilt its maker says it reads the sheet at."""
    if configuration.get('arc_ok') is not None:
        raise ValueError('a laser has no arc to wait for: leave arc_ok out')
    if gas is not None:
        gas = tuple(gas)
        output = _LINUXCNC_GAS.fullmatch(gas[0]) if len(gas) == 2 else None
        if gas not in (('M7', 'M9'), ('M8', 'M9')) and (output is None or gas[1] != f'M65 P{output[1]}'):
            raise ValueError("gas is the pair of words that open and shut it: ('M64 P1', 'M65 P1') or ('M8', 'M9')")
    if height_output is not None and (type(height_output) is not int or height_output < 0):
        raise ValueError('height_output is the number of a digital output')
    if (height_output is None) != (height_sensor_max_tilt_deg is None):
        raise ValueError('declare height_output and height_sensor_max_tilt_deg together')
    if gas is not None and height_output is not None and gas[0] == f'M64 P{height_output}':
        raise ValueError('the assist gas and the height follower are on one output')
    words = linuxcnc_words(**configuration)
    control = dict(words.control)
    control.update(
        laser_control(
            beam_off_when_stopped=beam_off_when_stopped,
            gas=gas,
            gas_flow_s=gas_flow_s,
            height_sensor_max_tilt_deg=height_sensor_max_tilt_deg,
        ),
        height_output=height_output,
    )
    return replace(words, control=control)


def linuxcnc_laser_machine(
    name, head, kinematics, words, *, dwell_max_s, power_output, power_at_full, power_delay_s, **settings
):
    """``head``: the laser head's ToolSetting; ``settings`` are ``camlib.post.Machine``'s. ``power_output``: the analog
    output the source takes its power from (``motion.analog-out-<nn>``), ``power_at_full``: its value at full power;
    ``power_delay_s``: the servo period, the longest the output is behind its move."""
    dialect = dict(
        dwell_max_s=dwell_max_s,
        beam_power_moving='analog_output',
        beam_power_output=power_output,
        beam_power_output_max=power_at_full,
        beam_power_delay_s=power_delay_s,
    )
    return _linuxcnc_machine(name, head, kinematics, words, dialect, settings)


class LinuxCNCLaserBevelPost(LinuxCNCBevelPost):
    """The power is an analog output's, ``M68`` with the beam off and ``M67`` "synchronized with motion" where one
    firing goes from one pass to another ("The actual change of the specified outputs will happen at the beginning of
    the next motion command", m-code.adoc, M67). ``M3 S1`` lets the source fire at it and ``M5`` stops it, by the
    machine's HAL."""

    version = 'linuxcnc-bevel-laser-1'
    engine_type = LaserBevelEngine

    def premises(self):
        d = self.machine.dialect
        texts = (
            *super().premises(),
            f'motion.analog-out-{d.beam_power_output:02d} is the laser\'s power, {d.beam_power_output_max:g} at full '
            'power, and M5 stops the beam whatever it says',
            'the HAL stops the beam while the program is paused or its feed is held',
            'the focus stays where the head holds it from its nozzle: along the beam, the same at every tilt',
        )
        if self.rw.option('gas') is None:
            texts += ('the assist gas flows before the program starts: it does not work it',)
        return texts

    def on_begin(self, program):
        super().on_begin(program)
        self._sensing = False
        # A program stopped inside a cut leaves the digital outputs as they
        # were: only the spindle and the coolant are stopped with it.
        gas, follower = self.rw.option('gas'), self.rw.option('height_output')
        if gas is not None and gas[1] != self.machine.dialect.code('coolant_off'):
            self.emit(gas[1])
        if follower is not None:
            self.emit(f'M65 P{follower}')

    def on_beam(self, event):
        gas, flow = self.rw.option('gas'), self.rw.option('gas_flow_s')
        if event.power_percent and gas is not None:
            self.emit(gas[0])
            if flow:
                self.emit(f'G4 P{_number(flow)}')
        # Not the torch's: a laser takes its power from the program.
        super(LinuxCNCBevelPost, self).on_beam(event)
        if event.power_percent:
            return
        if gas is not None:
            self.emit(gas[1])
        if self._sensing:
            # M63 waits for a move, and the next is the way up.
            self.emit(f'M65 P{self.rw.option("height_output")}')
            self._sensing = False

    def on_height_control(self, event):
        """In step with the motion: an output changed at once "will break blending" (M62-M65), a stop with the beam
        on."""
        self.emit(f'{"M62" if event.on else "M63"} P{self.rw.option("height_output")}')
        self._sensing = True


class LinuxCNCLaserBevelDecoder(LinuxCNCBevelDecoder):
    version = 'linuxcnc-bevel-laser-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        # Open or shut; None before the program has said.
        self.gas = None
        # The wait for the gas, still to be read.
        self._flow = None
        # The height follower: None off, True on, False going off with the next
        # move (M63); and whether the program has stopped it at its start.
        self.sensing = None
        self._let_go = False

    def validate_initialized(self):
        super().validate_initialized()
        if self.rw.option('gas') is not None and self.gas is None:
            raise ValueError('NC begins without its assist gas shut: a program stopped in a cut leaves it open')
        if self.rw.option('height_output') is not None and not self._let_go:
            raise ValueError('NC begins without its height follower off (M65): a program stopped in a cut leaves it on')

    def _commit(self, *block, **named):
        if block[4] and self.sensing is not None:
            raise ValueError('NC rapid with the height follower on: M65 first')
        return super()._commit(*block, **named)

    def read_line(self, line, context=None):
        text, gas = line.strip(), self.rw.option('gas')
        if self._flow is not None:
            want, self._flow = self._flow, None
            if text != want:
                raise ValueError(f'the assist gas is opened and not waited for: {want!r} is missing')
            return []
        if gas is not None and self.gas is None and text == gas[1]:
            self.gas = False
            if text != self.machine.dialect.code('coolant_off'):
                return []
        if gas is not None and text == gas[0]:
            if self.rpm or self.gas is not False or self.active is None:
                raise ValueError('NC opens the assist gas twice, with the beam on, or before its tool is selected')
            self.gas = True
            flow = self.rw.option('gas_flow_s')
            self._flow = f'G4 P{_number(flow)}' if flow else None
            return []
        if self.gas and text == gas[1]:
            if self.rpm:
                raise ValueError('the assist gas is shut with the beam on: M5 first')
            self.gas = False
            return []
        follower = re.fullmatch(r'M6([235]) P([0-9]+)', text)
        if follower is not None and int(follower[2]) == self.rw.option('height_output'):
            return self._follower(follower[1])
        events = super().read_line(line, context)
        for e in events:
            if isinstance(e, Beam) and e.power_percent and gas is not None and not self.gas:
                raise ValueError(f'the beam is fired without its assist gas: {gas[0]} first')
            if isinstance(e, Beam) and not e.power_percent and self.sensing:
                raise ValueError('the beam is stopped with the height follower on')
        return events

    def _follower(self, code):
        if code == '5':
            if self.active is None:
                self._let_go = True
                return []
            if self.rpm or self.sensing is not False:
                raise ValueError('NC stops the height follower at once (M65) with the beam on, or before M63')
            self.sensing = None
            return []
        on = code == '2'
        if not self.rpm or self.sensing is on or self.sensing is None and not on:
            raise ValueError('NC changes the height follower with the beam off, or to what it is')
        self.sensing = on
        return [HeightControl(on)]

    def check_end(self):
        super().check_end()
        if self.gas or self._flow is not None or self.sensing is not None:
            raise ValueError('the program ends with the assist gas open or the height follower on')


def post_linuxcnc_laser_bevel(setups, machine, **options):
    """As :func:`post_linuxcnc_bevel`, for a machine of :func:`linuxcnc_laser_machine`."""
    return post_setups(setups, machine, post=LinuxCNCLaserBevelPost, decoder=LinuxCNCLaserBevelDecoder, **options)


# Hypertherm EDGE Connect.


def tilt_rotator(
    gauge_length_mm,
    pivot_beyond_nozzle_mm,
    *,
    positive_a_leans,
    travel_at_c_zero_deg,
    c_rate_deg_min,
    a_rate_deg_min,
    a_travel_deg,
    c_travel_deg=None,
):
    """A "Tilt-Rotator" ([HYPI, 54]): C about Z, then the tilt A, both through one point of the torch's own line, set up
    with "No Transformation", for "designs in which the torch center point is directly in line with the tilt and rotate
    axes" ([HYP, 74]). X Y are that point.

    ``pivot_beyond_nozzle_mm``: how far beyond the nozzle's face it lies on the beam ("typically located at the tip of
    the torch", 0; Hypertherm's white paper 807830 r1, pp. 7-9, has 6.96 mm for one torch). ``positive_a_leans``: which
    way a positive A leans the torch's body, seen along the travel, ``'left'`` or ``'right'`` ("whether the top angle (V
    cut) is considered to be positive or negative by the bevel head", the same, p. 6). ``travel_at_c_zero_deg``: the
    direction of travel, from +X, that the follower holds C at 0 for."""
    if positive_a_leans not in ('left', 'right'):
        raise ValueError("positive_a_leans is 'left' or 'right': where a positive A leans the torch, along the travel")
    side = 1.0 if positive_a_leans == 'right' else -1.0
    a = math.radians(travel_at_c_zero_deg)
    way = tuple(float(round(v)) if abs(v - round(v)) < 1e-12 else v for v in (math.cos(a), math.sin(a)))
    pivot = (0, 0, -(gauge_length_mm + pivot_beyond_nozzle_mm))
    return Kinematics(
        (
            RotaryJoint(
                'C', 'head', (0, 0, 1), pivot, c_rate_deg_min, travel_deg=c_travel_deg, wraps=c_travel_deg is None
            ),
            RotaryJoint('A', 'head', (side * way[0], side * way[1], 0), pivot, a_rate_deg_min, travel_deg=a_travel_deg),
        )
    )


_PROCESS = re.compile(r'(?:M36 T[12]|M37 T(?:1[0-9]|20|[1-9])|G59 V5[0-9]{2} F[0-9]+(?:\.[0-9]+)?)')


def edge_connect_words(
    *,
    axis_tolerance_deg,
    decimals,
    process,
    height_words,
    plate_top_mm,
    retract_height_mm,
    travel_at_c_zero_deg,
    standoff_tolerance_mm,
    pierce_shift_mm=0.0,
):
    """What a program needs from the control and the process.

    ``process``: the blocks that select the process and its cut chart, in the control's order, for example ``('M36 T1',
    'M37 T1', 'G59 V509 F11956')`` ([HYP, 31, 57, 65]). ``height_words``: ``'m07'``, the overrides ``CHT``, ``PHT`` and
    ``PTO`` on the ``M07`` line, which an XPR supply takes ([HYP, 59]), or ``'g59'``, ``V603``, ``V602`` and ``V601``
    for Plasma 1 of the others ([HYP, 49]). ``plate_top_mm``: the program's Z of the sheet's top, for the comparison
    with the plan; the program has no Z of its own. ``retract_height_mm``: how high the control lifts the nozzle after
    ``M08``. ``travel_at_c_zero_deg``: as in :func:`tilt_rotator`.

    The control holds the head at one height, so a nozzle that is not at the pivot point rises or sinks along its beam
    as it tilts: up to ``standoff_tolerance_mm``. It also goes from the pierce height to the cut height straight down,
    which moves a tilted beam sideways over the plate, up to ``pierce_shift_mm``: have that much more
    ``BevelCut.pierce_clearance_mm``."""
    process = tuple(process)
    if not process or any(not _PROCESS.fullmatch(line) for line in process):
        raise ValueError('process is the blocks that select it: M36 T, M37 T and G59 V5xx F')
    if height_words not in ('m07', 'g59'):
        raise ValueError("height_words is 'm07' (XPR: CHT, PHT, PTO) or 'g59' (V603, V602, V601)")
    if not (retract_height_mm > 0 and standoff_tolerance_mm > 0 and pierce_shift_mm >= 0):
        raise ValueError('retract_height_mm and standoff_tolerance_mm are positive, pierce_shift_mm not negative')
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        reading='linear',
        modes=('joints',),
        # "Rapid traverse (linear interpolation)" [HYP, 9].
        rapids='linear',
        per_minute='linear_axes',
        length_in_program=True,
        control=dict(
            process=process,
            height_words=height_words,
            plate_top_mm=float(plate_top_mm),
            retract_height_mm=float(retract_height_mm),
            travel_at_c_zero_deg=float(travel_at_c_zero_deg),
            standoff_tolerance_mm=float(standoff_tolerance_mm),
            pierce_shift_mm=float(pierce_shift_mm),
        ),
    )


def edge_connect_machine(name, torch, kinematics, words, **settings):
    """``torch``: its ToolSetting; ``settings`` are ``camlib.post.Machine``'s. A ``BevelCut`` for it is planned with
    ``head="follows"``."""
    dialect = GCodeDialect(
        rotary_words=words,
        beam_s_max=1,
        parentheses_comments=False,
        fixed_modes=(
            'absolute',
            'center_incremental',
            'feed_per_minute',
            'rpm_mode',
            'radius_off',
            'cycles_off',
            'frame_reset',
            'exact_stop',
        ),
    )
    return Machine(
        name,
        (torch,),
        dialect=dialect,
        kinematics=kinematics,
        planes=('xy',),
        helices=False,
        flood=False,
        mist=False,
        tool_change_position_mode='preserve_tip',
        **settings,
    )


class _Follower:
    """The rotator's angle and the pivot's height, as this control sets them: one rule for the words and their
    reading, from the declarations alone."""

    def __init__(self, machine):
        rw, kin = machine.dialect.rotary_words, machine.kinematics
        self.unit = 25.4 if machine.output_units == 'inch' else 1.0
        self.zero = rw.declared('travel_at_c_zero_deg', 'the travel the follower holds C at 0 for')
        self.sense = 1.0 if kin.joints[0].axis[2] > 0 else -1.0
        self.rate = kin.joints[0].max_rate_deg_min
        self.top = rw.declared('plate_top_mm', 'the sheet\'s top')
        self.retract = rw.declared('retract_height_mm', 'the height the torch is lifted to')
        tilt = kin.joints[1]
        along = (math.cos(math.radians(self.zero)), math.sin(math.radians(self.zero)))
        if abs(abs(tilt.axis[0] * along[0] + tilt.axis[1] * along[1]) - 1) > 1e-9:
            raise ValueError('with C at 0 the tilt turns about the direction of travel: travel_at_c_zero_deg is not it')
        if any(math.hypot(*j.point_mm[:2]) > 1e-9 for j in kin.joints):
            raise ValueError('without transformation the tilt and the rotator run through the torch\'s own line')
        if kin.part_to_machine != WorkFrame() or any(kin.gauge_mm):
            raise ValueError(
                'this control\'s program has no offsets, it runs from where the torch stands: leave part_to_machine '
                'and gauge_mm out'
            )
        self.pivot_z = tilt.point_mm[2]

    def beyond(self, gauge):
        """How far the pivot lies beyond the nozzle along the beam."""
        return -self.pivot_z - gauge

    def angle(self, heading_deg):
        """C for a direction of travel, up to whole turns."""
        return self.sense * (heading_deg - self.zero)

    def height(self, nozzle_mm, tilt_deg, gauge):
        """The gauge point's height with the nozzle this far straight above the plate."""
        return self.top + nozzle_mm - self.beyond(gauge) * math.cos(math.radians(tilt_deg)) - self.pivot_z


@dataclass
class _Stretch:
    """A cut as it was read: where the pivot runs, and the joints, all even in the way run."""

    start: tuple
    end: tuple
    rotary: tuple
    seconds: float
    center: tuple | None = None
    sweep: float = 0.0

    def joints(self, s):
        rot = _mix(*self.rotary, s)
        if self.center is None:
            return _mix(self.start, self.end, s), rot
        a = [p - c for p, c in zip(self.start, self.center)]
        b = [p - c for p, c in zip(self.end, self.center)]
        r = math.hypot(*a) + s * (math.hypot(*b) - math.hypot(*a))
        turn = math.atan2(a[1], a[0]) + s * self.sweep
        return (self.center[0] + r * math.cos(turn), self.center[1] + r * math.sin(turn), self.start[2]), rot

    def length(self):
        if self.center is None:
            return math.dist(self.start[:2], self.end[:2])
        return math.dist(self.start[:2], self.center) * abs(self.sweep)


class EdgeConnectPost(RotaryPost, GCodePost):
    """Incremental programs (``G91``), as every sample of the manual is: there I J are from the arc's start."""

    version = 'edge-connect-bevel-1'

    def premises(self):
        rw = self.rw
        return (
            'the torch stands at the program\'s start when it begins (the program has no offsets), and its head has been '
            'homed: A and C are 0 there',
            f'the control holds the nozzle at the program\'s cut height and lifts it '
            f'{rw.option("retract_height_mm"):g} mm after M08',
            'CHT, PHT, V602 and V603 are the height of the nozzle\'s centre straight above the sheet',
        )

    def on_begin(self, program):
        self.emit('G20' if self.machine.output_units == 'inch' else 'G21')
        self.emit('G91')
        self.emit('G40')
        self.emit('M50')
        self.emit('M28')
        self.emit('M75')
        self.emit('M76')
        self._feed = None
        self._given = {}
        self._spindle_on = False

    def on_tool_change(self, event):
        for line in self.rw.declared('process', 'the blocks that select the process'):
            self.emit(line)

    def length_word(self, letter, value):
        """A distance word on the output's decimals; nothing where it rounds to none."""
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        text, number = self.fixed(value / unit, self.machine.decimals)
        return letter + text if number else None

    def on_go(self, x, y):
        self.emit('G00', self.length_word('X', x), self.length_word('Y', y))

    def on_tilt(self, angle):
        """As "Sets Tilt angle as a preparatory command" [HYP, 76]."""
        self.emit('G00', 'A' + self.fixed(angle, self.rw.decimals)[0])

    def on_follow(self, on):
        """As "M29: Enables follower", "M28: Disables follower" [HYP, 76]."""
        self.emit('M29' if on else 'M28')

    def on_align(self, home):
        """As "M90: Aligns rotator to tangent angle of next cut segment"; "M76: C axis/rotate go to home" [HYP, 76-77]."""
        if home:
            self.emit('M76')
        self.emit('M90')

    def on_fire(self, cut, pierce, delay):
        unit = 25.4 if self.machine.output_units == 'inch' else 1

        def number(value, decimals=None):
            return self.fixed(value, self.machine.decimals if decimals is None else decimals)[0]

        share = 100 * pierce / cut
        if self.rw.option('height_words') == 'm07':
            # [HYP, 59], Table 1.
            if not 0.02 <= cut / 25.4 <= 2 or not 50 <= share <= 400 or delay and not 0.001 <= delay <= 10:
                raise ValueError(
                    f'{self._operation}: cut height {cut:g} mm (0.508 to 50.8), pierce height {share:.0f} % of it (50 '
                    f'to 400) or pierce time {delay:g} s (0.001 to 10) is outside what M07 takes'
                )
            words = ['CHT' + number(cut / unit), 'PHT' + number(pierce / unit)]
            self.emit('M07', *words, 'PTO' + number(delay, 3) if delay else None)
            return
        if not cut <= 25.4 or not 50 <= share <= 400 or not delay <= 9:
            raise ValueError(
                f'{self._operation}: cut height {cut:g} mm (to 25.4), pierce height {share:.0f} % of it (50 to 400) or '
                f'pierce time {delay:g} s (to 9) is outside what the G59 variables take'
            )
        # [HYP, 49]: they stay until they are written again.
        for name, value in (('V601', number(delay, 3)), ('V602', number(share, 3)), ('V603', number(cut / unit))):
            if name == 'V601' and not delay and name not in self._given:
                continue
            if self._given.get(name) != value:
                self.emit(f'G59 {name} F{value}')
                self._given[name] = value
        self.emit('M07')

    def on_speed(self, mm_min):
        word = 'F' + self.fixed(mm_min / (25.4 if self.machine.output_units == 'inch' else 1), self.machine.decimals)[0]
        if word != self._feed:
            self.emit(word)
            self._feed = word

    def on_line(self, x, y, tilt):
        """As "G01 X Y Aangle in degrees: Performs Tilt BACF" [HYP, 76]."""
        words = None if tilt is None else 'A' + self.fixed(tilt, self.rw.decimals)[0]
        self.emit('G01', self.length_word('X', x), self.length_word('Y', y), words)

    def on_arc(self, left, x, y, i, j):
        ends = [self.length_word('X', x) or 'X0', self.length_word('Y', y) or 'Y0']
        centre = [self.length_word('I', i) or 'I0', self.length_word('J', j) or 'J0']
        self.emit('G03' if left else 'G02', *ends, *centre)

    def on_out(self):
        self.emit('M08')

    def on_height_control(self, event):
        """As "M51: Enable torch height control", "M50: Disable torch height control" [HYP, 14]."""
        self.emit('M51' if event.on else 'M50')

    def on_finish(self):
        # "M75 and M76 are used at the end of the part to bring the tilt
        # rotator back to its vertical home position" [HYP, 75].
        self.emit('M75')
        self.emit('M76')
        self.emit('M02')


_TOKEN = re.compile(r'([A-Z]+)([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')
_REFUSED = {
    'G90': 'an absolute program: this one is incremental (G91), where I and J are from the arc\'s start',
    'G93': 'the Bevel Pivot Length of an ABXYZ head [HYP, 12], not inverse time: a tilt-rotator has none',
    'G43': 'a kerf value [HYP, 11], not a tool length: the cut is planned with its kerf',
    'G41': 'kerf compensation: the cut is planned with its kerf',
    'G42': 'kerf compensation: the cut is planned with its kerf',
    'M90-': 'an alignment that does not take the shortest way: which way it turns is not read',
}


class EdgeConnectDecoder(RotaryDecoder, GCodeDecoder):
    """Reads an EDGE Connect bevel program: the pivot's X Y, the tilt, the follower's rotator and the heights, each from
    the words and the declared head."""

    version = 'edge-connect-bevel-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self.rule = _Follower(machine)
        self.incremental = False
        self.kerf_off = False
        self.height_control = None
        self.homed = set()
        self.follow = False
        self.align = False
        # An alignment by exactly half a turn: the rotator may be a whole turn
        # from where it is counted.
        self.either = False
        self.feed = None
        self.variables = {}
        self.process = list(self.rw.declared('process', 'the blocks that select the process'))
        self.selected_lines = 0
        self.cut = False
        self.fire = None
        # Seconds the rotator still needs to catch up with an upright cut.
        self.behind = 0.0
        self.stretch = None

    def validate_initialized(self):
        if self.units is None or not self.incremental or not self.kerf_off or self.height_control is None:
            raise ValueError('NC begins without its units, G91, G40 and M50 or M51')
        if self.homed != {'A', 'C'}:
            raise ValueError('NC begins without the head sent home (M75, M76)')

    def _move(self, q, rot, seconds, context, kind=None, feed=None):
        """Every joint from where it is, evenly: a list of the one move, or none."""
        before, before_rot, tip = tuple(self.q), tuple(self.rot), self.tip
        if math.dist(before, q) <= _SAME and math.dist(before_rot, rot) <= _SAME:
            return []
        self.q, self.rot = list(q), list(rot)
        self._place()
        rapid = kind is None
        if not rapid and feed is None:
            feed = 60 * math.dist(tip, self.tip) / seconds
        given = context or dict(id=0, operation='rapid')
        motion = Motion(
            given['id'],
            given['operation'],
            self.active.tool,
            Line(tip, self.tip),
            None if rapid else feed,
            'rapid' if rapid else kind,
            self._axis_law(before_rot, 'joints'),
        )
        self.blocks.append(
            DecodedBlock(
                before,
                tuple(q),
                before_rot,
                tuple(rot),
                'joints',
                seconds,
                rapid,
                self._gauge(),
                tip,
                self.tip,
                motion,
            )
        )
        return [motion]

    def _values(self, tokens, allowed):
        allowed, values = set(allowed), {}
        for t in tokens:
            found = _TOKEN.fullmatch(t)
            if found is None or found[1] not in allowed or found[1] in values:
                raise ValueError(f'unsupported NC word {t!r}')
            values[found[1]] = float(found[2])
        return values

    def read_line(self, line, context=None):
        if self.ended:
            raise ValueError('NC after program end')
        text = line.strip()
        code, *rest = text.split() or ['']
        if code in _REFUSED:
            raise ValueError(f'NC {code} is {_REFUSED[code]}')
        if self.selected_lines < len(self.process) and text == self.process[self.selected_lines]:
            self.validate_initialized()
            self.selected_lines += 1
            if self.selected_lines == len(self.process):
                self._activate(self.machine.tools[0].number)
            return []
        if code in ('G00', 'G01', 'G02', 'G03', 'M07', 'M90') and self.selected_lines != len(self.process):
            raise ValueError('NC moves or fires before its process is selected')
        if code in ('M75', 'M76', 'M90') and self.cut:
            raise ValueError('the beam is left on while the head turns over one place: M08 first')
        single = {
            'G20': self._units,
            'G21': self._units,
            'G91': self._incremental,
            'G40': self._kerf,
            'M50': self._height,
            'M51': self._height,
            'M28': self._follower,
            'M29': self._follower,
            'M75': self._home,
            'M76': self._home,
            'M90': self._aligned,
            'M08': self._out,
            'M02': self._end,
        }.get(code)
        if single is not None:
            if rest:
                raise ValueError(f'unsupported NC words after {code}: {" ".join(rest)}')
            return single(code, context)
        if code == 'G00':
            return self._go(self._values(rest, 'XYA'), context)
        if code == 'M07':
            return self._on(self._values(rest, ('CHT', 'PHT', 'PTO')))
        if code == 'G59':
            return self._variable(rest)
        if code in ('G01', 'G02', 'G03'):
            return self._cut(code, self._values(rest, 'XYA' if code == 'G01' else 'XYIJ'), context)
        if not rest and code[:1] == 'F':
            self.feed = self._values([code], 'F')['F'] * (self.units or 0)
            if self.feed <= 0:
                raise ValueError('NC speed must be positive, after the units')
            return []
        raise ValueError(f'undeclared controller command {text!r}')

    def _units(self, code, context):
        self.units = 25.4 if code == 'G20' else 1.0
        return []

    def _incremental(self, code, context):
        self.incremental = True
        return []

    def _kerf(self, code, context):
        self.kerf_off = True
        return []

    def _height(self, code, context):
        self.height_control = code == 'M51'
        return [] if self.active is None else [HeightControl(self.height_control)]

    def _follower(self, code, context):
        if self.align:
            raise ValueError('NC changes the follower between M90 and the cut it aligns to')
        self.follow = code == 'M29'
        return []

    def _home(self, code, context):
        i = 1 if code == 'M75' else 0
        self.homed.add('CA'[i])
        rot = list(self.rot)
        rot[i] = 0.0
        if code == 'M76':
            self.either = False
        if context is None or self.active is None:
            # At the program's two ends, with nothing cut before or after.
            self.rot = rot
            self._place()
            return []
        return self._move(self.q, rot, None, context)

    def _aligned(self, code, context):
        if not self.follow:
            raise ValueError('NC aligns the rotator with the follower off (M28): it would not stay aligned')
        self.align = True
        return []

    def _end(self, code, context):
        if self.cut or self.fire is not None:
            raise ValueError('the program ends with the beam on')
        if self.follow or any(self.rot):
            raise ValueError('the program ends with the follower on or the head not sent home (M75, M76)')
        self.ended = True
        return []

    def _go(self, values, context):
        self.validate_initialized()
        if self.cut:
            raise ValueError(
                'the beam is left on while the head turns at the rapid rate: M08 first'
                if 'A' in values
                else 'NC rapid with the beam on: M08 first'
            )
        if not values:
            raise ValueError('NC motion block with no axis word')
        if self.follow and not {'X', 'Y'}.isdisjoint(values):
            raise ValueError('NC rapid with the follower on (M29): the rotator would turn with it')
        q = [self.q[0] + values.get('X', 0.0) * self.units, self.q[1] + values.get('Y', 0.0) * self.units, self.q[2]]
        return self._move(q, (self.rot[0], values.get('A', self.rot[1])), None, context)

    def _variable(self, rest):
        if len(rest) != 2 or rest[0] not in ('V601', 'V602', 'V603') or self.rw.option('height_words') != 'g59':
            raise ValueError(f'undeclared process variable {" ".join(rest)}')
        self.variables[rest[0]] = self._values(rest[1:], 'F')['F']
        return []

    def _on(self, values):
        self.validate_initialized()
        if self.cut:
            raise ValueError('NC cut on (M07) with the beam on')
        if self.rw.option('height_words') == 'm07':
            if not {'CHT', 'PHT'} <= set(values):
                raise ValueError('M07 without CHT and PHT cuts at the heights of the cut chart, which are not known')
            cut, pierce = values['CHT'] * self.units, values['PHT'] * self.units
            delay = values.get('PTO', 0.0)
        else:
            if values or not {'V602', 'V603'} <= set(self.variables):
                raise ValueError('M07 before its heights (G59 V602, V603), or with words this supply does not take')
            cut = self.variables['V603'] * self.units
            pierce = self.variables['V602'] * cut / 100
            delay = self.variables.get('V601', 0.0)
        self.cut = True
        # It is fired once the next segment says where the rotator points.
        self.fire = (cut, pierce, delay)
        return []

    def _fired(self, context):
        cut, pierce, delay = self.fire
        self.fire = None
        gauge, tilt = self._gauge(), self.rot[1]

        def at(height):
            return (self.q[0], self.q[1], self.rule.height(height, tilt, gauge))

        out = self._move(at(pierce), self.rot, None, context)
        self.rpm = 1
        out.append(Beam(100.0))
        if delay:
            out.append(Dwell(delay))
        run = abs(pierce - cut)
        speed = min(self.machine.rapid_mm_min, self.machine.max_feed_mm_min)
        out.extend(self._move(at(cut), self.rot, 60 * run / speed, context, 'plunge', speed))
        return out

    def _out(self, code, context):
        if not self.cut or self.fire is not None:
            raise ValueError('NC cut off (M08) without a cut before it')
        self.cut = False
        self.rpm = 0
        q = (self.q[0], self.q[1], self.rule.height(self.rule.retract, self.rot[1], self._gauge()))
        return [Beam(0.0), *self._move(q, self.rot, None, context)]

    def _cut(self, code, values, context):
        if not self.cut:
            raise ValueError('NC cut with the beam off: M07 first')
        if self.feed is None or context is None:
            raise ValueError('NC cut before its speed (F)')
        x, y = (values.get(w, 0.0) * self.units for w in 'XY')
        start = tuple(self.q[:2])
        end = (start[0] + x, start[1] + y)
        tilt = values.get('A', self.rot[1])
        center, sweep = None, 0.0
        if code == 'G01':
            if math.hypot(x, y) <= _SAME:
                raise ValueError('the beam is left on while the head turns over one place')
            heading = math.atan2(y, x)
        else:
            if not {'I', 'J'} <= set(values):
                raise ValueError('NC arc without its centre (I J)')
            center = (start[0] + values['I'] * self.units, start[1] + values['J'] * self.units)
            a = (start[0] - center[0], start[1] - center[1])
            b = (end[0] - center[0], end[1] - center[1])
            # What the rounding of four words can leave between the radii.
            word = 2 * 10.0**-self.machine.decimals * self.units
            if math.hypot(*a) < 1e-6 or abs(math.hypot(*a) - math.hypot(*b)) > word:
                raise ValueError('NC arc whose end is not on its circle')
            turn = math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])
            way = 1 if code == 'G03' else -1
            sweep = way * ((way * turn) % math.tau or math.tau)
            heading = math.atan2(way * a[0], -way * a[1])
        out = self._point(math.degrees(heading), context)
        if self.fire is not None:
            out += self._fired(context)
        first = (*self.q,)
        turned = self.rot[0] + (self.rule.sense * math.degrees(sweep) if self.follow else 0.0)
        s = _Stretch(first, (*end, first[2]), (tuple(self.rot), (turned, tilt)), 0.0, center, sweep)
        s.seconds = 60 * s.length() / self.feed
        self.stretch = s
        self._catch_up(s)
        upright = abs(self.rot[1]) <= _SAME and abs(tilt) <= _SAME
        if upright:
            # The rotator turns about the beam, which does not mind it.
            self.rot[0] = turned
            if center is None:
                return out + self._move(s.end, self.rot, s.seconds, context, context['kind'])
            return out + self._arc(s, context)
        pieces = 1
        if center is not None:
            # Chords of the nozzle and of the plate's face alike.
            reach = math.dist(start, center) + self._gauge_reach(tilt)
            step = math.sqrt(2 * self.machine.tolerance_mm / reach)
            pieces = max(1, math.ceil(abs(sweep) / min(step, math.pi / 4)))
        for k in range(1, pieces + 1):
            q, rot = s.joints(k / pieces)
            out += self._move(q, rot, s.seconds / pieces, context, context['kind'])
        return out

    def _gauge_reach(self, tilt):
        """How far the nozzle is from over the pivot."""
        return abs(self.rule.beyond(self._gauge()) * math.sin(math.radians(tilt)))

    def _arc(self, s, context):
        """An upright arc: the nozzle's own."""
        before, tip = tuple(self.q), self.tip
        self.q = list(s.end)
        self._place()
        shift = (tip[0] - s.start[0], tip[1] - s.start[1])
        center = (s.center[0] + shift[0], s.center[1] + shift[1], tip[2])
        self.tip = (self.tip[0], self.tip[1], tip[2])
        feed = 60 * s.length() / s.seconds
        motion = Motion(
            context['id'],
            context['operation'],
            self.active.tool,
            Arc(tip, self.tip, center, s.sweep, 'xy'),
            feed,
            context['kind'],
        )
        rot = tuple(self.rot)
        self.blocks.append(
            DecodedBlock(
                before, tuple(self.q), rot, rot, 'joints', s.seconds, False, self._gauge(), tip, self.tip, motion
            )
        )
        return [motion]

    def _point(self, heading, context):
        """The rotator to the direction of travel at a segment's start, where the control turns it by itself."""
        if not self.follow:
            return []
        turn = _wrap(self.rule.angle(heading) - self.rot[0])
        if self.align:
            self.align = False
            self.behind = 0.0
            self.either = self.either or abs(abs(turn) - 180) <= self.rw.axis_tolerance_deg
            return self._move(self.q, (self.rot[0] + turn, self.rot[1]), None, context)
        if abs(self.rot[1]) <= _SAME:
            self.behind += 60 * abs(turn) / self.rule.rate
        elif abs(turn) * math.sin(math.radians(abs(self.rot[1]))) > self.rw.axis_tolerance_deg:
            raise ValueError(
                f'the path turns by {turn:.3f} degrees at once while the torch is tilted {self.rot[1]:g}: the rotator '
                'that follows it cannot, and the bevel would be cut the wrong way round'
            )
        self.rot[0] += turn
        self._place()
        return []

    def _catch_up(self, s):
        """An upright cut leaves the rotator time to follow a corner before the torch tilts again."""
        (c0, a0), (c1, a1) = s.rotary
        spare = s.seconds - 60 * abs(c1 - c0) / self.rule.rate
        if abs(a0) <= _SAME and abs(a1) <= _SAME:
            self.behind = max(0.0, self.behind - spare)
        elif self.behind > 1e-6:
            raise ValueError(
                f'the torch tilts {self.behind:.3f} s before the rotator has followed the corner behind it'
            )


@dataclass(frozen=True)
class _Whole(PoseBlock):
    """A whole firing for the control's own engine: the rapids to it, and the beam's events and moves (none: the way
    back after the last)."""

    waiting: tuple = ()
    run: tuple = ()


@dataclass
class _Item:
    """One block of the cut: the planned moves it covers, each ``(move, from, to, share)``, and where it ends."""

    parts: list
    end: tuple
    axis: tuple
    rotary: tuple
    seconds: float
    kind: str
    # The nozzle's centre and sweep of an upright arc, or the turn of a
    # tilted one.
    center: tuple | None = None
    sweep: float = 0.0
    # The speed of the programmed point, mm/min.
    speed: float = 0.0


class EdgeConnectEngine(BevelEngine):
    """The bevel engine for a control whose rotator follows the path and whose height is its own."""

    def __init__(self, machine, post=None, *, decoder=None, lowering=None, setup_tolerance_mm=None):
        super().__init__(machine, post, decoder=decoder, lowering=lowering, setup_tolerance_mm=setup_tolerance_mm)
        self.rule = _Follower(machine)
        self.report['max_standoff_deviation_mm'] = 0.0

    def begin(self, program, *, run_id=None, cancel=None, setup=None):
        if program.frame != WorkFrame():
            raise ValueError(f'setup {program.id}: this control\'s program has no other frame than the sheet\'s own')
        return super().begin(program, run_id=run_id, cancel=cancel, setup=setup)

    def _cut_whole(self, waiting, run):
        yield self._whole(waiting, run)

    def _moved(self, moves, goal):
        yield self._whole(moves, ())

    @staticmethod
    def _whole(waiting, run):
        first = next(e for e in (*waiting, *run) if isinstance(e, Motion))
        nowhere = ((0.0, 0.0, 0.0), (0.0, 0.0))
        return _Whole(first, (nowhere, nowhere), 0.0, waiting=tuple(waiting), run=tuple(run))

    def _control(self, event):
        if not isinstance(event, WorkOffset):
            raise ValueError(f'this control\'s bevel post writes no {_event_data(event)["kind"]} between cuts')
        # G59 is no work offset here: the program runs from where the torch
        # stands.
        self.setups[-1]['events'].append(event)
        self._rows.append(_Row([], effects=[event.to_dict()]))

    def _check_block(self, b):
        super()._check_block(b)
        travel = self.kin.joints[0].travel_deg
        if self.decoder is not None and self.decoder.either and travel is not None:
            for v in (b.rotary_start[0], b.rotary_end[0]):
                other = v - math.copysign(360.0, v)
                if not travel[0] - _SAME <= other <= travel[1] + _SAME:
                    raise ValueError(
                        f'M90 turns {self.letters[0]} by half a turn, and which way is the control\'s: the cut would '
                        f'take it to {v:g} or {other:g} degrees, outside its travel {travel[0]:g} to {travel[1]:g}'
                    )

    def _say(self, method, *args, kind='rapid'):
        """Blocks written, read back and recorded; their moves are held to the machine's limits."""
        d, record = self.decoder, self.setups[-1]
        lines = self.post.block(method, *args)
        if not lines:
            return []
        read = d.read(lines, self._context(kind))
        for b in d.blocks:
            self._check_block(b)
            record['blocks'].append(b)
        effects, moves = [], []
        for e in read:
            if isinstance(e, Motion):
                self._motion_id += 1
                e = replace(e, id=self._motion_id)
                moves.append(e)
            else:
                effects.append(e.to_dict())
            record['events'].append(e)
        if effects or not moves:
            self._rows.append(_Row(lines, effects=effects))
            lines = []
        for e in moves:
            self._rows.append(_Row(lines, motion=e, deviation=0.0))
            lines = []
        return read

    def _given_pose(self, block):
        self.entered = True
        if block.waiting:
            level = max(max(m.curve.start[2], m.curve.end[2]) for m in block.waiting) - self.rule.top
            if level > self.rule.retract + self.machine.tolerance_mm:
                raise ValueError(
                    f'{self._operation}: the plan turns the head {level:g} mm above the sheet and the control lifts it '
                    f'{self.rule.retract:g} mm: plan with a travel_height_mm of at most that, which proves the tilted '
                    'torch clear there, and start the setup no higher'
                )
        if block.run:
            self._cut(block.waiting, block.run)
        else:
            last = block.waiting[-1]
            self._go(last.curve.end, _axis_end(last, self, 1.0), self._gauge_z(self.rule.retract, 0.0))
            self._tilt(self._solved(_axis_end(last, self, 1.0))[1])
        self._plan_at = tuple(block.motion.curve.end)

    # Where the words are.

    def _gauge_z(self, nozzle, tilt):
        return self.rule.height(nozzle, tilt, self.decoder._gauge())

    def _pivot(self, tip, axis, gauge_z):
        """The pivot's X Y that puts the beam on a planned line, with the head at that height."""
        x, y, z = tip
        run = (gauge_z + self.rule.pivot_z - z) / axis[2]
        return (x + run * axis[0], y + run * axis[1])

    def _foot(self, tip, axis):
        """Where a beam meets the sheet's top."""
        run = (tip[2] - self.rule.top) / axis[2]
        return (tip[0] - run * axis[0], tip[1] - run * axis[1])

    def _solved(self, axis, near=None):
        """The joints of a direction with the rotator as the follower has it, or as it stands."""
        now = self.decoder.rot[0] if near is None else near
        found = self.kin.reach(self._to_part(axis), (now, self.decoder.rot[1]))
        return min((s.rotary_deg for s in found), key=lambda r: abs(_wrap(r[0] - now)))

    def _go(self, tip, axis, gauge_z):
        x, y = self._pivot(tip, axis, gauge_z)
        x, y = x - self.decoder.q[0], y - self.decoder.q[1]
        least = 0.5 * 10.0**-self.machine.decimals * self.rule.unit
        if max(abs(x), abs(y)) >= least:
            self._say(self.post.on_go, x, y)

    def _tilt(self, angle):
        angle = self.post.grid_angle(angle)
        if abs(angle - self.decoder.rot[1]) > _SAME:
            self._say(self.post.on_tilt, angle)

    def _heading(self, motion, gauge_z):
        """The direction of travel (degrees) at the start of a planned move, by the pivot: a tilted move that turns
        about the vertical is a chord of its arc."""
        c = motion.curve
        if isinstance(c, Arc):
            way = math.copysign(1.0, c.sweep_rad)
            return math.degrees(math.atan2(way * (c.start[0] - c.center[0]), -way * (c.start[1] - c.center[1])))
        axes = [_axis_end(motion, self, s) for s in (0.0, 1.0)]
        a, b = (self._pivot(p, k, gauge_z) for p, k in zip((c.start, c.end), axes))
        if abs(_between(axes[0], (0, 0, 1)) - _between(axes[1], (0, 0, 1))) > _STILL:
            # The tilt changes, and with it how far over the cut the pivot
            # stands: the way is the cut's own.
            a, b = (self._foot(p, k) for p, k in zip((c.start, c.end), axes))
        turn = 0.0
        if min(math.hypot(*k[:2]) for k in axes) > _STILL:
            (p, q, _), (r, s, _) = axes
            turn = math.degrees(math.atan2(p * s - q * r, p * r + q * s))
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) - turn / 2

    def _cut(self, waiting, run):
        beam, *rest = run
        op, post, d = self._operation, self.post, self.decoder
        if isinstance(beam, BeamStart):
            raise ValueError(
                f'{op}: the later passes of a hole whose slug fell fire in the open hole, where M07 senses the plate '
                'first ("Forces an IHS for cutting" [HYP, 13]) and finds none: plan with slug="stays", or cut the hole '
                'in one pass'
            )
        if beam.power_percent != 100:
            raise ValueError(f'{op}: this control sets the current by its cut chart: plan with power_percent=100')
        delay = 0.0
        while rest and isinstance(rest[0], Dwell):
            delay += rest.pop(0).seconds
        fired = None
        if rest and isinstance(rest[0], Motion) and rest[0].kind == 'plunge':
            fired = rest.pop(0).curve.start
        moves = [e for e in rest if isinstance(e, Motion)]
        if not moves:
            raise ValueError(f'{op}: the beam is fired and stopped without a cut')
        first = moves[0]
        tip, axis = first.curve.start, _axis_end(first, self, 0.0)
        cut = tip[2] - self.rule.top
        pierce = cut if fired is None else fired[2] - self.rule.top
        tilted = any(_between(_axis_end(m, self, s), (0, 0, 1)) > _STILL for m in moves for s in (0.0, 1.0))
        lean = math.degrees(_between(axis, (0, 0, 1)))
        gauge_z = self._gauge_z(cut, lean)
        shift = abs(pierce - cut) * math.tan(math.radians(lean))
        allowed = self.rw.option('pierce_shift_mm')
        if shift > allowed + self.machine.tolerance_mm:
            raise ValueError(
                f'{op}: the control comes from the pierce height to the cut height straight down, which moves a beam '
                f'tilted {lean:.1f} degrees {shift:.3f} mm over the plate: declare pierce_shift_mm of at least that '
                'and add it to pierce_clearance_mm, or plan with pierce_height_mm=cut_height_mm'
            )
        home = False
        if tilted:
            items, home = self._followed(rest, self._heading(first, gauge_z), axis, gauge_z)
        else:
            items = self._items(rest, (d.rot[0], 0.0), gauge_z, False)
        self._go(tip, axis, gauge_z)
        self._tilt(self._first(items).rotary[0][1])
        if tilted:
            self._say(post.on_follow, True)
            self._say(post.on_align, home)
        self._speed(self._first(items), gauge_z)
        self._say(post.on_fire, cut, pierce, delay)
        started = False
        for item in items:
            if not isinstance(item, _Item):
                read = self._say(post.on_height_control, item)
                if [e.to_dict() for e in read] != [item.to_dict()]:
                    raise ValueError(f'the height control event {item} was read as {read}')
                continue
            hold = tilted and abs(item.rotary[0][1] - item.rotary[1][1]) > _SAME
            if hold and d.follow:
                self._say(post.on_follow, False)
            if tilted and not hold and not d.follow:
                self._say(post.on_follow, True)
            self._speed(item, gauge_z)
            read = self._write(item, gauge_z)
            if read is None:
                continue
            if not started:
                self._check_fired(read, fired or tip, tip, axis, delay, allowed)
                started = True
            self._compare(item)
        read = self._say(post.on_out)
        if not any(isinstance(e, Beam) and e.power_percent == 0 for e in read):
            raise ValueError(f'{op}: the end of the beam was read as {read}')
        if d.follow:
            self._say(post.on_follow, False)

    @staticmethod
    def _first(items):
        return next(i for i in items if isinstance(i, _Item))

    def _followed(self, rest, heading, axis, gauge_z):
        """The cut's blocks from where ``M90`` turns the rotator to: the shortest way from where it stands, or from home
        (``M76`` first) where its travel does not allow the cut from there."""
        now = self.decoder.rot[0]
        goal = self.rule.angle(heading)
        why = None
        for start, home in ((now + _wrap(goal - now), False), (_wrap(goal), True)):
            found = self._solved(axis, start)
            if abs(axis[2] - 1) > 1e-15 and abs(_wrap(found[0] - start)) > self.rw.axis_tolerance_deg:
                raise ValueError(self._not_following())
            try:
                return self._items(rest, (start, found[1]), gauge_z, True), home
            except ValueError as e:
                why = why or e
        raise why

    def _not_following(self):
        return (
            f'{self._operation}: the torch does not lean square to its path here, and the rotator of this control '
            'follows the path (M29): plan the cut with head="follows"'
        )

    def _items(self, rest, rotary, gauge_z, follow):
        """The moves as the blocks they are written in, and the height control events between them."""
        out = []
        at = rotary
        for e in rest:
            if not isinstance(e, Motion):
                if not isinstance(e, (HeightControl, Beam)):
                    raise ValueError(f'{self._operation}: this control\'s bevel post writes no {type(e).__name__}')
                if isinstance(e, HeightControl):
                    out.append(e)
                continue
            leans = [_between(_axis_end(e, self, s), (0, 0, 1)) for s in (0.0, 1.0)]
            c = e.curve
            if follow and leans[0] <= _STILL:
                # Upright, the rotator catches up with a corner.
                goal = self.rule.angle(self._heading(e, gauge_z))
                at = (at[0] + _wrap(goal - at[0]), 0.0)
            if max(leans) <= _STILL:
                sweep = c.sweep_rad if isinstance(c, Arc) else 0.0
                then = (at[0] + (self.rule.sense * math.degrees(sweep) if follow else 0.0), 0.0)
                run = math.dist(c.start, c.end) if not sweep else abs(sweep) * math.dist(c.start, c.center)
                center = c.center if sweep else None
                part = (e, 0.0, 1.0, 1.0)
                out.append(
                    _Item([part], c.end, (0.0, 0.0, 1.0), (at, then), 60 * run / e.feed_mm_min, e.kind, center, sweep)
                )
                at = then
                continue
            blocks = self._lower([e], at)
            whole = math.dist(c.start, c.end)
            for b in blocks:
                if b.reposition:
                    raise ValueError(self._not_following())
                (_, r0), (_, r1) = b.joints
                s0, s1 = (math.dist(c.start, p) / whole for p in (b.motion.curve.start, b.motion.curve.end))
                turn = self.rule.sense * math.radians(r1[0] - r0[0])
                item = _Item(
                    [(e, s0, s1, abs(turn) or 1.0)],
                    b.motion.curve.end,
                    _axis_end(e, self, s1),
                    (r0, r1),
                    b.seconds,
                    e.kind,
                    None,
                    turn if abs(turn) > 1e-7 else 0.0,
                )
                if b.limited:
                    ratio = 60 * whole * (s1 - s0) / b.seconds / e.feed_mm_min
                    self.report['lowest_feed_ratio'] = min(self.report['lowest_feed_ratio'], ratio)
                if not self._joined(out, item, gauge_z):
                    if item.sweep and abs(r1[1] - r0[1]) > 1e-9:
                        raise ValueError(self._not_following())
                    out.append(item)
                at = r1
        return out

    def _joined(self, out, item, gauge_z):
        """Whether a chord of a tilted arc goes on with the one before it: the same circle of the pivot, the same way
        round, one tilt, one feed, and no more than half a turn in all."""
        last = out[-1] if out else None
        if not isinstance(last, _Item) or not item.sweep or not last.sweep or last.center is not None:
            return False
        sweep = last.sweep + item.sweep
        if (
            last.kind != item.kind
            or last.sweep * item.sweep <= 0
            or abs(sweep) > math.pi
            or abs(last.rotary[0][1] - item.rotary[1][1]) > 1e-9
            or abs(last.sweep / last.seconds - item.sweep / item.seconds) > 1e-6 * abs(item.sweep / item.seconds)
        ):
            return False
        a, b = (self._circle([p], gauge_z) for p in (last.parts[-1], item.parts[0]))
        if math.dist(a, b) > 0.1 * self.machine.tolerance_mm:
            return False
        last.parts += item.parts
        last.end, last.axis = item.end, item.axis
        last.rotary = (last.rotary[0], item.rotary[1])
        last.seconds += item.seconds
        last.sweep = sweep
        return True

    def _circle(self, parts, gauge_z):
        """The centre the pivot turns about over parts of the plan: where a turn of the head's own angle takes its first
        place to its last."""
        (m, s0, _, _), (n, _, s1, _) = parts[0], parts[-1]
        ends = [self._pivot(_on_curve(p.curve, s), _axis_end(p, self, s), gauge_z) for p, s in ((m, s0), (n, s1))]
        k0, k1 = _axis_end(m, self, s0), _axis_end(n, self, s1)
        turn = math.atan2(k0[0] * k1[1] - k0[1] * k1[0], k0[0] * k1[0] + k0[1] * k1[1])
        (x0, y0), (x1, y1) = ends
        far = 1 / math.tan(turn / 2)
        return ((x0 + x1 - (y1 - y0) * far) / 2, (y0 + y1 + (x1 - x0) * far) / 2)

    def _speed(self, item, gauge_z):
        """F is the speed of the programmed point."""
        a, b = (
            self._pivot(_on_curve(m.curve, s), _axis_end(m, self, s), gauge_z)
            for m, s in ((item.parts[0][0], item.parts[0][1]), (item.parts[-1][0], item.parts[-1][2]))
        )
        run = math.dist(a, b)
        if item.sweep:
            center = item.center or self._circle(item.parts, gauge_z)
            run = abs(item.sweep) * math.dist(a, center[:2])
        item.speed = 60 * run / item.seconds
        self._say(self.post.on_speed, item.speed)

    def _write(self, item, gauge_z):
        d, post = self.decoder, self.post
        x, y = self._pivot(item.end, item.axis, gauge_z)
        x, y = x - d.q[0], y - d.q[1]
        if not item.sweep:
            tilt = self.post.grid_angle(item.rotary[1][1])
            tilt = tilt if abs(tilt - d.rot[1]) > _SAME else None
            if tilt is None and max(abs(x), abs(y)) < 0.5 * 10.0**-self.machine.decimals * self.rule.unit:
                # Less than a word can say: the next block goes on from here,
                # and is held to the plan from where the program stands.
                return None
            return self._say(post.on_line, x, y, tilt, kind=item.kind)
        center = item.center or self._circle(item.parts, gauge_z)
        i, j = center[0] - d.q[0], center[1] - d.q[1]
        return self._say(post.on_arc, item.sweep > 0, x, y, i, j, kind=item.kind)

    # Reading back.

    def _off(self, tip, axis, plan_tip, plan_axis):
        """How far a beam read back is from the planned one: across the plate's face, along itself, and its angle."""
        across = math.dist(self._foot(tip, axis), self._foot(plan_tip, plan_axis))
        along = abs(sum((a - b) * k for a, b, k in zip(tip, plan_tip, plan_axis)))
        return across, along, math.degrees(_between(axis, plan_axis))

    def _hold_beam(self, across, along, turned, allowed=0.0):
        m, rw = self.machine, self.rw
        standoff = rw.option('standoff_tolerance_mm')
        if across > m.tolerance_mm + allowed or turned > rw.axis_tolerance_deg:
            raise ValueError(
                f'{self._operation}: the program\'s beam meets the plate {across:.6f} mm and {turned:.6f} degrees from '
                f'the planned one (allowed {m.tolerance_mm + allowed:g} mm, {rw.axis_tolerance_deg:g} degrees)'
            )
        if along > standoff:
            raise ValueError(
                f'{self._operation}: the control holds the head at one height, which puts the nozzle {along:.3f} mm '
                f'along its beam from the plan (standoff_tolerance_mm {standoff:g}): the tilt changes in this cut and '
                'the head does not tilt about the point under the beam'
            )
        if not allowed:
            self._note(across, math.radians(turned))
        self.report['max_standoff_deviation_mm'] = max(self.report['max_standoff_deviation_mm'], along)

    def _check_fired(self, read, fired, tip, axis, delay, allowed):
        """The pierce as it was read: where, which way, how long."""
        if not any(isinstance(e, Beam) and e.power_percent == 100 for e in read):
            raise ValueError(f'{self._operation}: the beam is not on where the cut starts')
        found = sum(e.seconds for e in read if isinstance(e, Dwell))
        if abs(found - delay) > 0.001:
            raise ValueError(f'{self._operation}: the pierce takes {found:g} s in the program, {delay:g} s in the plan')
        d = self.decoder
        k = next(i for i, b in enumerate(d.blocks) if b.motion.kind not in ('rapid', 'plunge'))
        cut = d.blocks[k]
        self._hold_beam(*self._off(cut.tip_start, d.setup_axis(cut.rotary_start), tip, axis))
        # At the pierce height, before the control brings it down.
        begun = next((b.tip_start for b in d.blocks[:k] if b.motion.kind == 'plunge'), cut.tip_start)
        across, _, turned = self._off(begun, d.setup_axis(cut.rotary_start), fired, axis)
        if abs(begun[2] - fired[2]) > self.rw.option('standoff_tolerance_mm'):
            raise ValueError(
                f'{self._operation}: the program pierces {begun[2] - self.rule.top:g} mm above the sheet, the plan '
                f'{fired[2] - self.rule.top:g} mm'
            )
        self._hold_beam(across, 0.0, turned, allowed + 1e-12)

    def _compare(self, item):
        """A cut as it was read against the planned moves it stands for, over the whole of it: at 16 places, and
        between them by how far two such paths can bend apart."""
        d, s = self.decoder, self.decoder.stretch
        gauge = d._gauge()
        total = sum(p[3] for p in item.parts)
        worst = [0.0, 0.0, 0.0]
        count = 16
        for i in range(count + 1):
            u = i / count
            q, rot = s.joints(u)
            tip, _ = self.kin.pose(q, rot, gauge)
            left = u * total
            for k, (motion, s0, s1, share) in enumerate(item.parts):
                if left <= share or k + 1 == len(item.parts):
                    break
                left -= share
            at = s0 + (s1 - s0) * min(1.0, left / share)
            plan = _on_curve(motion.curve, at), _axis_end(motion, self, at)
            found = self._off(d.to_setup(tip), d.setup_axis(rot), *plan)
            worst = [max(a, b) for a, b in zip(worst, found)]
        (_, a0), (_, a1) = s.rotary
        reach = item.end[2] - self.rule.top + abs(self.rule.beyond(gauge))
        bend = reach * (math.radians(a1 - a0) / count) ** 2
        if item.sweep and item.center is None:
            # The planned chords leave their circle between the samples.
            bend += (math.dist(s.start[:2], s.center) + reach) * max(p[3] for p in item.parts) ** 2 / 8
        worst[0] += bend
        self._hold_beam(*worst)
        speed = 60 * s.length() / s.seconds
        # F is the point's speed, whatever its words round to: what is left is
        # the rounding of F.
        word = 0.5 * 10.0**-self.machine.decimals * self.rule.unit
        if abs(speed - item.speed) > word + 1e-9 * item.speed:
            raise ValueError(f'{self._operation}: the program cuts at {speed:.6g} mm/min, the plan at {item.speed:.6g}')


EdgeConnectPost.engine_type = EdgeConnectEngine


def post_edge_connect(setups, machine, **options):
    """One program from ``(program, RotarySetup)`` pairs, or from programs alone."""
    return post_setups(setups, machine, post=EdgeConnectPost, decoder=EdgeConnectDecoder, **options)
