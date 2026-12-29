"""Retain owned checked NC/source maps alongside native stock/check playback.

See docs/posts.md. Integrity of an owned producer, not authentication
or qualification of arbitrary imported NC/proof bytes.
"""

from copy import deepcopy
from dataclasses import asdict, replace
import collections
import contextlib
import hashlib
import itertools
import json
import math
import struct
import time
import uuid

from .playback import RecordedRun, NotReady
from .post import Cancellation, GCodePost, Machine, NativeGCodeDecoder, PostEngine
from .simulation import (
    Frame,
    MaterialStage,
    OperationUpdate,
    ProgressUpdate,
    VerificationUpdate,
    ProtocolError,
    SimulationError,
    _Decoder,
)


_LIMIT = 512 * 1024
# The words a lathe replay's refusal of a tool change with the carriage kept
# within a bound carries (#424; turning::ops::REGROUP_READ_BACK in the
# engine). Change both together.
_REGROUP_READ_BACK = 'the tool change as the posted program was read back'
_MANIFEST_LIMIT = 64 * 1024 * 1024
_FRAME = struct.Struct('<8sQI32s32s')
_CHUNK = struct.Struct('<QIIQQQQ32s')
_MOVE = struct.Struct('<QIIQ32s')


def _encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':')).encode()


def _sha(raw):
    return hashlib.sha256(raw).digest()


_KINDS = (
    'rapid',
    'cut',
    'plunge',
    'lead',
    'link',
    'retract',
    'tap',
    'shift',
    'thread',
    'probe_position',
    'probe_measure',
    'probe_touch',
    'probe_return',
    'mark',
    'air',
)
_CURVES = ('line', 'arc', 'helix')
_PLANES = ('xy', 'xz', 'yz')


def _motion_digest(m):
    """Digest of a motion's exact values in a fixed binary layout (identical
    for the posted proof and the committed stock frame of the same motion)."""
    c = m['curve']
    feed = m['feed_mm_min']
    parts = [
        struct.pack('<Q', m['id']),
        m['operation'].encode(),
        b'\0',
        m['tool'].encode(),
        b'\0',
        struct.pack('<BBd', _KINDS.index(m['kind']), feed is not None, 0.0 if feed is None else feed),
        struct.pack('<B6d', _CURVES.index(c['kind']), *c['start'], *c['end']),
    ]
    if c['kind'] != 'line':
        parts.append(struct.pack('<3dBd', *c['center'], _PLANES.index(c['plane']), c['sweep_rad']))
    axis = m.get('axis')
    if axis is not None:
        # Only a tool axis that leaves the program's +Z is written, so a
        # three-axis motion keeps its digest.
        values = (
            (*axis['start'], *axis['about'], axis['angle_rad'])
            if axis['law'] == 'turn'
            else (*axis['from_rad'], *axis['to_rad'])
        )
        parts.append(axis['law'].encode() + struct.pack(f'<{len(values)}d', *values))
    return hashlib.sha256(b''.join(parts)).digest()


def check_tool_change_pose(machine, config):
    """Before posting: the setup's tool-change pose (``Setup.tool_change``,
    where the planner starts each new tool) must be where the machine's tool
    change leaves it (``Machine.tool_change_position_mode`` and the tool
    table's ``position_after_mm``). Compares every pose fixed before the run;
    the posted output check compares each actual change again. Raises
    ValueError naming the tool, both poses and the setup to declare."""
    if 'turning' in config:
        if machine.gauge_travel_mm is not None:
            # A lathe run's tools are posting stand-ins: their gauge length
            # is not a turret tool's offset.
            raise ValueError("gauge_travel_mm is a milling spindle's gauge-line travel; a lathe declares tip_travel_mm")
        _check_lathe_tool_change(machine, config)
        return
    for op in config['operations']:
        bound = op.get('clearance_wear_mm')
        if op.get('kind') == 'contour' and bound is not None:
            if not any(
                (t.tool, t.number, t.length_register) == (op['tool'], op['tool_number'], op['length_register'])
                and t.diameter_register is not None
                and t.max_register_wear_mm is not None
                and 0 <= t.max_register_wear_mm <= bound
                for t in machine.tools
            ):
                raise ValueError(
                    f"{op['id']}: the tool's D register needs a declared max_register_wear_mm no larger than clearance_wear_mm ({bound})"
                )
    if getattr(machine, 'kinematics', None) is not None:
        # The setup's coordinates turn with the machine: the pose is compared
        # where both are known, in the program as read back.
        return
    mode = machine.tool_change_position_mode
    change = config.get('tool_change')
    gauges = {t['id']: t['gauge_length_mm'] for t in config['tools']}
    used = list(dict.fromkeys(op['tool'] for op in config['operations']))
    initial = tuple(config['initial_position_mm'])
    tolerance = machine.tolerance_mm

    def planned(tool, first):
        # (x or None, y or None, z) the planner gives the tip after the change.
        if change is None:
            return initial if first else None
        if 'tips_mm' in change:
            return tuple(change['tips_mm'][tool]) if tool in change['tips_mm'] else None
        if 'in_place' in change:
            # Each later pose depends on where the previous tool stops: the
            # posted output check compares every actual change.
            return initial if first else None
        xy = change.get('xy_mm') or (initial[:2] if first else (None, None))
        return (*xy, change['gauge_z_mm'] - gauges[tool])

    def describe():
        if change is None:
            return 'Setup.tool_change is None: the tip stays where it was'
        if 'tips_mm' in change:
            return 'Setup.tool_change is a ToolChangeTable'
        if 'in_place' in change:
            return 'Setup.tool_change is ToolChangeInPlace: the spindle stays where it was'
        return (
            f'Setup.tool_change is ToolChangePosition(gauge_z_mm={change["gauge_z_mm"]}, xy_mm={change.get("xy_mm")})'
        )

    if (change is not None and 'in_place' in change) != (mode == 'preserve_spindle'):
        if mode == 'preserve_spindle':
            raise ValueError(
                'the machine changes tools where the spindle stands '
                f'(tool_change_position_mode="preserve_spindle"), but {describe()}: '
                'plan with Setup(tool_change=ToolChangeInPlace())'
            )
        raise ValueError(
            f'{describe()}, but the machine\'s tool_change_position_mode is "{mode}": declare '
            'tool_change_position_mode="preserve_spindle" if its tool change does not move the spindle, '
            "or plan with the machine's tool-change pose"
        )
    if mode == 'preserve_spindle':
        mounted = {tool: tuple(xy) for tool, xy in change.get("xy_offsets_mm", {}).items()}
        machine_offsets = {tool: tuple(xy) for tool, xy in (machine.tool_xy_offsets_mm or {}).items()}
        if mounted != machine_offsets:
            raise ValueError("the setup's mounted XY tip offsets differ from the machine tool_xy_offsets_mm")
        return
    if mode == 'preserve_tip':
        if change is not None:
            raise ValueError(
                f'the machine keeps the tip where it was at a tool change (tool_change_position_mode="preserve_tip"), '
                f'but {describe()}: plan with Setup(tool_change=None)'
            )
        return
    if mode == 'z_home':
        gauge_z = machine.tool_change_home_z_mm - machine.work_to_machine.origin_mm[2]
        fix = f'plan with Setup(tool_change=ToolChangePosition(gauge_z_mm={gauge_z}))'
        if change is not None and ('tips_mm' in change or change.get('xy_mm') is not None):
            raise ValueError(
                f'M6 sends the spindle to Z home and keeps XY (tool_change_position_mode="z_home"), '
                f'but {describe()}: {fix}'
            )
        tips = {tool: {(None, None, gauge_z - gauges[tool])} for tool in used}
        source = f'Z home: gauge line at work Z {gauge_z}'
    else:
        tips = {s.tool: {tuple(float(v) for v in s.position_after_mm)} for s in machine.tools if s.tool in gauges}
        missing = [tool for tool in used if tool not in tips]
        if missing:
            raise ValueError(f'the machine tool table has no entry for tool(s) {missing}: add a ToolSetting for each')
        source = 'its tool table position_after_mm'
        fix = 'plan with Setup(tool_change=ToolChangeTable.from_machine(machine))'
    for k, tool in enumerate(used):
        plan = planned(tool, k == 0)
        if plan is None:
            continue

        def agrees(tip):
            return all(a is None or b is None or abs(a - b) <= tolerance for a, b in zip(plan, tip))

        if not any(agrees(tip) for tip in tips[tool]):
            (shown,) = tips[tool]
            raise ValueError(
                f'tool {tool}: the setup starts it at {plan} after its tool change ({describe()}), '
                f'but the machine leaves it at {shown} '
                f'(tool_change_position_mode="{mode}", {source}); {fix}'
            )


def _check_lathe_tool_change(machine, config):
    """A lathe setup's tool-change mode (``camlib.turning.TurnToolChange``)
    against the machine's (#416). The carriage kept: the machine declares
    ``preserve_carriage`` with the same offsets. The carriage at a machine
    position: the machine's tool table states each tool's position after its
    change, which must be the setup's. The tip kept (the default) is checked
    as before, change by change, in the posted output."""
    turning = config['turning']
    change = turning.get('tool_change') or {'mode': 'tip_kept'}
    mode = machine.tool_change_position_mode
    # The carriage kept within a stated bound (#421) is the carriage kept:
    # the same machine mode, with the bound in place of the offsets.
    within = change.get('tip_within_mm')
    stated = getattr(machine, 'tool_change_tip_within_mm', None)
    if change['mode'] == 'machine_position_within' or mode == 'machine_position':
        _check_place_to_change(machine, change)
        return
    kept = change['mode'] in ('carriage_kept', 'carriage_kept_within')
    if kept != (mode == 'preserve_carriage'):
        if kept:
            raise ValueError(
                'the setup changes tools with the carriage kept (TurnToolChange.carriage_kept()), but the '
                f'machine\'s tool_change_position_mode is "{mode}": declare tool_change_position_mode='
                '"preserve_carriage" with each ToolSetting.carriage_to_tip_mm if its T word only applies the '
                "new offset, or plan with the machine's tool change"
            )
        raise ValueError(
            'the machine keeps the carriage where it is at a tool change '
            f'(tool_change_position_mode="preserve_carriage"), but the setup\'s tool change is {change["mode"]}: '
            'plan with Setup(tool_change=TurnToolChange.carriage_kept())'
        )
    if kept and (within is None) != (stated is None):
        # One of them places each tool exactly by its offset, the other only
        # within a bound: different programs (the bound's has a regroup
        # rapid after each T word) and different checks.
        if within is None:
            raise ValueError(
                f'the machine states only a bound for its tool post (tool_change_tip_within_mm={stated}), but '
                'the setup changes tools by exact offsets (TurnToolChange.carriage_kept() with each '
                "TurnToolSetting.carriage_to_tip_mm): plan with the machine's bound, "
                f'TurnToolChange.carriage_kept(tip_within_mm={stated}), or declare the machine with each '
                'ToolSetting.carriage_to_tip_mm and no tool_change_tip_within_mm'
            )
        raise ValueError(
            f'the setup changes tools with the carriage kept within a bound (TurnToolChange.carriage_kept('
            f'tip_within_mm={tuple(within)})), but the machine states no bound: declare the same on the machine, '
            f'tool_change_tip_within_mm={tuple(within)}, if that is true of its tool post; camlib assumes none'
        )
    if within is not None:
        if tuple(float(v) for v in within) != tuple(stated):
            raise ValueError(
                f'the setup checks each tool change within tip_within_mm={tuple(within)} (TurnToolChange.'
                f'carriage_kept), but the machine states tool_change_tip_within_mm={stated}: one tool post has '
                'one bound; state the same value in both'
            )
        if machine.crash_model is not None:
            from ._buffers import native

            native.check_lathe_machine_route(json.dumps(change))
        if machine.tip_travel_mm is not None:
            # Check the regroup region against tip_travel_mm before any
            # simulation or program is written (#432).
            active = None
            for op in turning['operations']:
                tool = op['tool']
                if active is not None and active != tool:
                    from ._buffers import native

                    initial = [float(v) for v in config['initial_position_mm']]
                    native.check_regroup_travel(
                        json.dumps(asdict(machine.work_to_machine)),
                        [[float(v) for v in p] for p in machine.tip_travel_mm],
                        active,
                        tool,
                        initial,
                        list(stated),
                        initial,
                    )
                    break
                active = tool
        # No offset is read and no table position: each change is checked
        # in the posted output (its T word, then its regroup rapid).
        return
    if change['mode'] == 'tip_kept':
        return
    settings = {t['tool']['id']: t for t in turning['tools']}
    table = {s.tool: s for s in machine.tools}
    used = list(dict.fromkeys(op['tool'] for op in turning['operations']))
    missing = [tool for tool in used if tool not in table]
    if missing:
        raise ValueError(f'the machine tool table has no entry for tool(s) {missing}: add a ToolSetting for each')
    for tool in used:
        offset = tuple(settings[tool]['carriage_to_tip_mm'])
        if kept:
            declared = table[tool].carriage_to_tip_mm
            if tuple(float(v) for v in declared) != offset:
                raise ValueError(
                    f'tool {tool}: the setup places it by carriage_to_tip_mm {offset} '
                    f'(TurnToolSetting), but the machine tool table states {tuple(declared)} '
                    '(ToolSetting.carriage_to_tip_mm): one tool has one offset; state the same value in both'
                )
            continue
        if mode != 'table':
            raise ValueError(
                'the setup changes tools at a machine position (TurnToolChange.machine_position), but the '
                f'machine\'s tool_change_position_mode is "{mode}": declare "table" with each '
                'ToolSetting.position_after_mm (TurnToolChange.tip_mm(setting))'
            )
        position = change['position_mm']
        plan = (position[0] + offset[0], 0.0, position[1] + offset[1])
        tip = tuple(float(v) for v in table[tool].position_after_mm)
        if any(abs(a - b) > machine.tolerance_mm for a, b in zip(plan, tip)):
            raise ValueError(
                f'tool {tool}: the setup starts it at {plan} after its tool change (the machine_position '
                f"tool change's position_mm {tuple(position)} plus its carriage_to_tip_mm {offset}), but the "
                f'machine leaves it at {tip} (tool_change_position_mode="table", its tool table '
                'position_after_mm); state position_after_mm=TurnToolChange.tip_mm(setting)'
            )


def _check_place_to_change(machine, change):
    """The control takes the carriage to a place of its own to change tools, known within a bound: the setup and the
    machine both say so, with the same place and the same bound. No offset is read and no table position; each change
    is checked in the posted output (its T word, then its rapid to the start position)."""
    from .turning import TurnToolChange

    at, within = change.get('tip_at_mm'), change.get('tip_within_mm')
    stated = (machine.tool_change_tip_at_mm, machine.tool_change_tip_within_mm)
    if change['mode'] != 'machine_position_within':
        raise ValueError(
            'the machine takes the carriage to a place of its own at every tool change '
            f'(tool_change_position_mode="machine_position"), but the setup\'s tool change is {change["mode"]}: plan '
            f'with Setup(tool_change=TurnToolChange.machine_position(tip_at_mm={stated[0]}, tip_within_mm={stated[1]}))'
        )
    said = TurnToolChange.machine_position(tip_at_mm=tuple(at), tip_within_mm=tuple(within))
    if machine.tool_change_position_mode != 'machine_position':
        raise ValueError(
            'the setup says the control takes the carriage to a place of its own to change tools '
            f'(TurnToolChange.machine_position(tip_at_mm={said.tip_at_mm}, tip_within_mm={said.tip_within_mm})), but '
            f'the machine\'s tool_change_position_mode is "{machine.tool_change_position_mode}": declare '
            'tool_change_position_mode="machine_position" with the same tool_change_tip_at_mm and '
            "tool_change_tip_within_mm if its control does, or plan with the machine's tool change"
        )
    if (said.tip_at_mm, said.tip_within_mm) != stated:
        raise ValueError(
            f'the setup checks each tool change with the tools\' tips within {said.tip_within_mm} of {said.tip_at_mm} '
            f'(tip_within_mm and tip_at_mm), but the machine states {stated[1]} and {stated[0]} '
            '(tool_change_tip_within_mm and tool_change_tip_at_mm): one lathe changes tools at one place; state the '
            'same values in both'
        )
    if machine.crash_model is not None:
        from ._buffers import native

        native.check_lathe_machine_route(json.dumps(change))


def _is_stop(events):
    kinds = [e['kind'] for e in events]
    return sorted(kinds) == ['coolant', 'spindle'] and all(
        e.get('mode') == 'off' if e['kind'] == 'coolant' else e.get('rpm') == 0 for e in events
    )


def _begin_modal(events):
    """((work offset, tool assignment, spindle, coolant), declared pose) of a
    standard operation start, or None for anything else (never merged)."""
    by = {e['kind']: e for e in events}
    if len(by) != len(events) or set(by) != {'work_offset', 'tool_change', 'spindle', 'coolant'}:
        return None
    t, s = by['tool_change'], by['spindle']
    if s.get('rpm', 0) == 0:
        return None
    return (
        (
            by['work_offset']['number'],
            (t['tool'], t['number'], t['length_register']),
            (s['rpm'], s.get('direction')),
            by['coolant']['mode'],
        ),
        tuple(t['position_after_mm']),
    )


class OperationEvents:
    """Take ownership of a native operation Simulation and expose its typed events.

    Cancellation forwards to that process. Source check updates are not a claim
    about posted stock; PostedRun performs and retains its own configured checks.
    ``reuse_active_tool`` omits identical native boundary tool assignments only
    when they declare no change to the current pose. Real changes remain events.
    With it, an operation that continues with the same tool, work offset, pose
    and spindle direction omits the previous operation's spindle/coolant stop
    and tool change, emitting only a changed spindle speed and/or coolant mode
    (LinuxCNC 2.9 S/M3/M4/M7–M9; Haas 96-8210 Rev N pp. 432–434; FANUC
    B-63844EN/02 ch. 9 & pp. 114–116; SINUMERIK 808D 6FC5398-4DP10-0BA7;
    Centroid CNC12 ch. 13; A-LNC V01.02 pp. 3, 9; GRBL 1.1h gcode.c; see
    docs/posts.md#same-tool-continuation). A different tool, number, length
    register, pose, work offset or reversed spindle direction keeps every stop
    and start. Segmented runs never merge across a segment boundary.
    ``active_tool`` is the assignment (tool, number, length register) already
    in the spindle where the run starts: the setup before it in the same
    program left it there.
    """

    def __init__(
        self,
        simulation,
        *,
        reuse_active_tool=False,
        active_tool=None,
        on_operation=None,
        on_verification=None,
        on_progress=None,
        progress_interval_s=0.25,
    ):
        self.simulation = simulation
        # Planning progress is handed to the callback and never becomes an
        # event. The latest update and operation boundary are kept for the
        # run's own words when a wait for it runs out of time (#553): the
        # stream is the same with or without progress. None turns it off.
        self._on_progress = on_progress
        self.planning = None
        self.operation = None
        self._updates = iter(simulation.run_operations(progress_interval_s=progress_interval_s))
        self._controls = collections.deque()
        self._on_verification = on_verification
        self._reuse_active_tool = reuse_active_tool
        self._active_tool = active_tool
        self._on_operation = on_operation
        self.segmented = False
        self.boundary = None
        self._pending_boundary = None
        self._held = None
        self._modal = None
        # Whether a poster may read events ahead of its output (Job.post_nc,
        # which collects the whole text); interactive playback leaves it off.
        self.prefetch = False
        self._position = tuple(simulation.state.manifest['initial_position_mm'])

    def __iter__(self):
        return self

    @property
    def active_tool(self):
        """The assignment (tool, number, length register) the events so far leave in the spindle."""
        return self._active_tool

    def ready(self):
        """Whether the next event comes from memory, without waiting for the
        simulation: a buffered control event (not a tool assignment that may
        be dropped as a repeat), or a committed motion already decoded."""
        if self.segmented and self.boundary is not None:
            return False
        if self._controls:
            return not (self._reuse_active_tool and self._controls[0]['kind'] == 'tool_change')
        if self._held is not None or self._pending_boundary is not None:
            return False
        buffered = getattr(self.simulation, 'buffered_motion', None)
        return buffered is not None and buffered()

    def __next__(self):
        while True:
            if self.segmented and self.boundary is not None:
                raise StopIteration
            try:
                if not self._controls:
                    raise StopIteration
                event = self._controls.popleft()
                if self._reuse_active_tool and event['kind'] == 'tool_change':
                    assignment = (event['tool'], event['number'], event['length_register'])
                    # Native operation boundaries declare the assembly anew.
                    # Keep a real reassignment or pose reset; omit only an
                    # identical assignment that leaves the current pose intact.
                    same = assignment == self._active_tool and tuple(event['position_after_mm']) == self._position
                    self._active_tool = assignment
                    self._position = tuple(event['position_after_mm'])
                    if same:
                        continue
                return event
            except StopIteration:
                pass
            if self._held is not None and self.segmented:
                held, self._held = self._held, None
                self._controls = collections.deque(held)
                continue
            if self._pending_boundary is not None:
                boundary = self._pending_boundary
                self._pending_boundary = None
                if self.segmented:
                    self.boundary = boundary
                    raise StopIteration
            try:
                update = next(self._updates)
            except StopIteration:
                if self._held is None:
                    raise
                held, self._held = self._held, None
                self._controls = collections.deque(held)
                continue
            if isinstance(update, ProgressUpdate):
                self.planning = update
                if self._on_progress is not None:
                    self._on_progress(update)
                continue
            if isinstance(update, OperationUpdate):
                self.operation = dict(operation=update.operation, stage=update.stage)
                if self._on_operation is not None:
                    self._on_operation(update)
                events = list(update.events)
                if update.stage == "end" and self._reuse_active_tool and self._held is None and _is_stop(events):
                    self._held, events = events, []
                elif update.stage == "begin":
                    events = self._continue(events)
                self._controls = collections.deque(events)
                if update.stage == "end":
                    self._pending_boundary = update.operation
            elif isinstance(update, VerificationUpdate):
                if self._on_verification is not None:
                    self._on_verification(update)
            else:
                self._position = tuple(update.motion['curve']['end'])
                return update.motion

    def _continue(self, events):
        """Begin events after any held stop: keep the spindle running across
        same-tool operations (same work offset, pose and spindle direction),
        emitting only a changed spindle speed and/or coolant mode.

        Supported by modal S/M3/M4 updates in LinuxCNC 2.9 ("It is OK to
        program an S word whether the spindle is turning or not"), Haas NGC
        (96-8210 Rev N pp. 432–434), FANUC 0i-MB (B-63844EN/02 ch. 9),
        SINUMERIK 808D (6FC5398-4DP10-0BA7 "Spindle speed S, directions of
        rotation"), Centroid CNC12 (ch. 13), LNC (A-LNC V01.02 pp. 3, 9),
        GRBL 1.1h (gcode.c spindle_sync) and Carvera. Reversing direction
        (cw <-> ccw) keeps M5 first (as in the SINUMERIK 808D example and
        builder PMC rules); active coolant switches emit M9 first in
        on_coolant (LinuxCNC M7/M8 and GRBL allow both active together)."""
        begin = _begin_modal(events)
        held, self._held = self._held, None
        modal = None if begin is None else begin[0]
        if (
            held is not None
            and modal is not None
            and self._modal is not None
            and modal[0] == self._modal[0]
            and modal[1] == self._active_tool
            and begin[1] == self._position
            and modal[2][1] == self._modal[2][1]
        ):
            prev = self._modal
            self._modal = modal
            if modal == prev:
                return []
            by = {e['kind']: e for e in events}
            out = []
            if modal[2] != prev[2]:
                out.append(by['spindle'])
            if modal[3] != prev[3]:
                out.append(by['coolant'])
            return out
        self._modal = modal
        return (held or []) + events

    def cancel(self):
        self.simulation.cancel()

    def close(self):
        try:
            self._updates.close()
        finally:
            self.simulation.close()


class PostedRun(RecordedRun):
    """Normal Python posting -> bounded checked journal -> actual stock playback.

    Owns the event iterator and closes it on completion/failure/cancel. A blocking
    source may implement cancel(), or supply cancel_source, for cooperative stop.
    Use OperationEvents for native operations. No machine connection is made.
    """

    # What posting planned differently from the operations as given
    # (Job.post: canned pecks at the peck the Q word holds, #581).
    adjustments = ()

    def _planning_state(self):
        """Where the planning behind the posted program stands: its source's
        latest progress and operation boundary (``OperationEvents``), else the
        replay's own."""
        source = self.__dict__.get("_planning_source")
        planning, operation = getattr(source, "planning", None), getattr(source, "operation", None)
        if planning is None and operation is None:
            return super()._planning_state()
        return planning, operation

    def __init__(
        self,
        program,
        events=None,
        *,
        machine,
        stock,
        post=GCodePost,
        decoder=NativeGCodeDecoder,
        lowering=None,
        setup_tolerance_mm=None,
        cancel_source=None,
        cancel=None,
        **options,
    ):
        if not isinstance(machine, Machine):
            raise ValueError('PostedRun requires an ordinary Python Machine')
        # What the control's words can resolve: a material refusal names it
        # where it alone explains a gouge (#596).
        self._posted_words = dict(units=machine.output_units, decimals=machine.decimals)
        if set(options) & {'motions', 'revision', 'initial_position_mm', 'tools', 'operations', 'tool_change'}:
            raise ValueError('posted tools/revision/pose come from the checked program; operations use OperationEvents')
        if 'rapid_mm_min' in options and options['rapid_mm_min'] != machine.rapid_mm_min:
            raise ValueError("the posted replay's rapid rate is the machine's (Machine.rapid_mm_min)")
        options['rapid_mm_min'] = machine.rapid_mm_min
        planned_tool_change = options.pop('planned_tool_change', None)
        # The avoid areas of the program's first moves, as their dicts: the
        # replayed moves have none, and a second run's way to its start keeps
        # out of them (`check_machine`).
        self._avoid = list(options.pop('avoid', None) or ())
        # How a program that would turn its rotary axes back into something is written with another place for it
        # (`_settle_opening`).
        self._write_again = options.pop('write_again', None)
        if getattr(machine, 'kinematics', None) is not None:
            # In the setup's own coordinates, which turn with the machine.
            options['tool_change'] = planned_tool_change
        elif machine.tool_change_position_mode == 'z_home':
            # The decoded program's tool changes go to Z home: the replay
            # stock run accepts exactly that pose.
            from .simulation import ToolChangePosition

            options['tool_change'] = ToolChangePosition(
                machine.tool_change_home_z_mm - machine.work_to_machine.origin_mm[2]
            )
        elif machine.tool_change_position_mode == 'preserve_spindle':
            # Each decoded tool change leaves the spindle where it stands:
            # the replay stock run accepts exactly the shifted tip.
            from .simulation import ToolChangeInPlace

            options['tool_change'] = ToolChangeInPlace(xy_offsets_mm=machine.tool_xy_offsets_mm)
        elif machine.tool_change_position_mode == 'table' and 'turning' not in options:
            # Each decoded tool change puts the tool at its table pose: the
            # replay stock run accepts exactly those poses.
            from .simulation import ToolChangeTable

            options['tool_change'] = ToolChangeTable.from_machine(machine, tools=[t.id for t in program.tools])
        owner = program.events if events is None else events
        self._events = iter(owner)
        self._event_owner = owner
        # Kept after the source is closed and let go: what it last said of
        # its planning (`_planning_state`).
        self._planning_source = owner
        self._event_closed = False
        try:
            self._cancel_source = cancel_source if cancel_source is not None else getattr(owner, 'cancel', None)
            self._source_header = deepcopy(replace(program, events=()))
            run_id = options.pop('run_id', None) or uuid.uuid4().hex
            self._post_cancel = cancel if cancel is not None else Cancellation()
            turning = options.get('turning')
            if isinstance(turning, dict) and 'tolerance_mm' in turning:
                turning_tol = turning['tolerance_mm']
                if setup_tolerance_mm is None:
                    setup_tolerance_mm = turning_tol
                elif (
                    isinstance(setup_tolerance_mm, bool)
                    or not isinstance(setup_tolerance_mm, (int, float))
                    or float(setup_tolerance_mm) != float(turning_tol)
                ):
                    raise ValueError(
                        f'setup_tolerance_mm ({setup_tolerance_mm}) differs from the turning setup tolerance_mm '
                        f'({turning_tol})'
                    )
            self._engine = PostEngine(
                deepcopy(machine),
                post or GCodePost,
                decoder=decoder or NativeGCodeDecoder,
                lowering=lowering,
                setup_tolerance_mm=setup_tolerance_mm,
            )
            self._output_tolerance_mm = machine.tolerance_mm

            def beginning():
                # The operation whose first events (tool change, spindle,
                # coolant) the source has just handed over: the engine takes
                # those before it asks the source for more.
                said = getattr(owner, 'operation', None)
                return said['operation'] if isinstance(said, dict) and said.get('stage') == 'begin' else None

            self._engine.beginning_operation = beginning
            self._begin = self._engine.begin(self._source_header, run_id=run_id, cancel=self._post_cancel)
            begin = self._begin.data
            # A lathe whose tool change is known within a bound regroups
            # every new tool to the start position as the program
            # writes it, at the output resolution (#424). Where the start is
            # off that resolution's grid, the replay checks each change from
            # the written point; a refusal there names the setup's start and
            # the resolution (the written point is in the replay's words).
            start = tuple(float(v) for v in program.initial_position_mm)
            unit = 25.4 if machine.output_units == 'inch' else 1.0
            diameter = machine.dialect.x_diameter
            grid = (start[0] * (2 if diameter else 1) / unit, start[2] / unit)
            off_grid = any(abs(v * 10**machine.decimals - round(v * 10**machine.decimals)) > 1e-6 for v in grid)
            self._regroup_written = (
                (start, machine.output_units, machine.decimals, diameter)
                if 'turning' in options and getattr(machine, 'tool_change_tip_within_mm', None) is not None and off_grid
                else None
            )
            self._post_identity = deepcopy(begin['identity'])
            self._post_run_id = run_id
            self._post_binding = None
            self._post_chunks = 0
            self._post_count = 0
            self._post_lines = 0
            self._post_finished = False
            self._post_largest = 0
            self._post_last_id = None
            self._post_scheduling = deepcopy(begin.get('motion_scheduling', {}).get('summary'))
            if (
                isinstance(owner, OperationEvents)
                and owner.simulation.state.manifest['run']['revision'] != program.revision
            ):
                raise ValueError('native source revision differs from posted program')
            config = options.get('verification')
            if hasattr(config, 'to_dict'):
                config = config.to_dict()
            self._material_stages = {
                c['after_operation'] for c in (config or {}).get('material', ()) if c['after_operation'] is not None
            }
            if self._material_stages:
                if not isinstance(owner, OperationEvents):
                    raise ValueError('posted operation material stages require OperationEvents')
                known = {op['id'] for op in owner.simulation.state.manifest['operations']}
                if not self._material_stages <= known:
                    raise ValueError('unknown source operation material stage')
                owner.segmented = True
            self._ahead = []
            start = tuple(begin['decoded_initial_position_mm'])
            # The decoded start, where the replay sets out from elsewhere (`_first_tool_stands`).
            self._decoded_start = None
            if getattr(machine, 'kinematics', None) is not None:
                start = self._first_pose(start, options)
            elif self._table_off_words(options.get('tool_change'), start):
                begins = self._first_tool_stands(options['tool_change'], start)
                if begins != start:
                    start, self._decoded_start = begins, start
            super().__init__(
                stock,
                self._source_header.tools,
                self._posted_motions(),
                revision=program.revision,
                initial_position_mm=start,
                run_id=run_id,
                **options,
            )
        except BaseException:
            self._close_events()
            raise

    def _first_pose(self, start, options):
        """Where the replay starts on a machine with rotary axes: its opening blocks may take the spindle to an index
        position before there is a tool, whose tip is known only with the first tool and move. Posts as far as that move
        and keeps the chunks for the journal."""
        self._leading = self._engine.consume_events(self._events, cancel=self._post_cancel)
        for chunk in self._leading:
            self._ahead.append(chunk)
            motion = next(iter(chunk.motions), None)
            if motion is None:
                continue
            axis = self._engine.start_axis(motion)
            if axis is not None and options.get('indexed') is not None:
                options['indexed'] = dict(options['indexed'], start_axis=axis)
            return tuple(motion.curve.start)
        return start

    def _table_off_words(self, change, start):
        """Whether a program that begins with one of these tools has it beside its table pose, since no word of the
        output says that pose's X or Y (``GCodeDecoder.stand_where_named``), and not where the replay starts
        anyway."""
        tips = getattr(change, 'tips_mm', None)
        decoder = self._engine.decoder
        if tips is None or decoder is None:
            return False

        def stands(tool, tip):
            return tuple((decoder.stand_on_words if tool in decoder.beams else decoder.stand_where_named)(tip))

        return any(stands(tool, tip) not in (tuple(tip), start) for tool, tip in tips)

    def _first_tool_stands(self, change, start):
        """Where the program's own words have its first tool after its change, up to half a step of the output beside
        its table pose: the replay's moves set out from there. The table holds the declared pose, which every later
        change to the tool leaves it at. ``start`` where the words say the pose. Posts as far as that change and keeps
        the chunks for the journal."""
        machine = self._engine.machine
        half = 0.5 * (25.4 if machine.output_units == 'inch' else 1.0) * 10.0**-machine.decimals * (1 + 1e-9)
        self._leading = self._engine.consume_events(self._events, cancel=self._post_cancel)
        for chunk in self._leading:
            self._ahead.append(chunk)
            effects = (e for c in chunk.data['checked'] for e in c.get('control_effects') or ())
            event = next((e for e in effects if e['kind'] == 'tool_change'), None)
            if event is None:
                continue
            tip, at = change.tip(event['tool']), tuple(event['position_after_mm'])
            near = tip is not None and at[2] == tip[2] and all(abs(at[k] - tip[k]) <= half for k in (0, 1))
            return at if near and at != tuple(tip) else start
        return start

    def _describe_error(self, text):
        """A replay's refusal of a bounded tool change (#424) with what only
        the posting knows: the setup's start position, where the program
        writes it and the output resolution that moved it."""
        note = self.__dict__.get('_regroup_written')
        if note is None or _REGROUP_READ_BACK not in text:
            return text
        start, units, decimals, diameter = note
        step = 10.0**-decimals
        unit = 25.4 if units == 'inch' else 1.0
        z_step, r_step = step * unit, step * unit / (2 if diameter else 1)
        return (
            f"{text}. The setup's start position, radius {start[0]:g}, z {start[2]:g} mm (initial_position_mm), "
            f"is not on the output resolution of {step:g} {units} (the machine's decimals={decimals}"
            f"{', X as a diameter' if diameter else ''}): the program writes it rounded, every regroup goes where "
            'it is written, and the plan checked the change from the start as stated. Give a start position the '
            f'output writes exactly (a radius on a {r_step:g} mm step and a z on a {z_step:g} mm step), or start '
            'further from the work'
        )

    def _posted_motions(self):
        try:
            manifest = dict(
                version=1,
                journal_id=uuid.uuid4().hex,
                run_id=self._post_run_id,
                identity=self._post_identity,
                source_header=self._source_header.to_dict(),
                definition=self._begin.data['definition'],
                lowering_policy=self._begin.data.get('lowering_policy'),
                stock_manifest_sha256=hashlib.sha256(self.wait_ready().payload).hexdigest(),
                scope=(
                    'Owned checked Python post; retained nominal source/NC attribution and actual stock checks, '
                    'not controller execution'
                ),
            )
            if self._avoid:
                manifest['avoid'] = self._avoid
            if self._decoded_start is not None:
                manifest['decoded_initial_position_mm'] = list(self._decoded_start)
            for key in ('nominal_normal_acceleration', 'nominal_axis_feed', 'motion_scheduling'):
                if key in self._begin.data:
                    manifest[key] = self._begin.data[key]
            raw = _encode(manifest)
            if len(raw) > _MANIFEST_LIMIT:
                raise SimulationError('posted manifest exceeds bounded size')
            self._store(self.directory / 'post-manifest.json', raw)
            with self._condition:
                self._stock_identity = (
                    self._post_run_id,
                    self._source_header.revision,
                    _sha(self.wait_ready().payload),
                )
                self._post_binding = _sha(raw)
            with (
                (self.directory / 'post-chunks.bin').open('xb') as chunks,
                (self.directory / 'post-chunks.idx').open('xb') as index,
                (self.directory / 'post-motions.idx').open('xb') as moves,
            ):
                self._append_post(self._begin, chunks, index, moves)
                self._begin = None
                source = None
                if self._ahead:
                    source = itertools.chain(self._ahead, self._leading)
                    self._ahead = []
                while True:
                    if source is None:
                        source = self._engine.consume_events(self._events, cancel=self._post_cancel)
                    for chunk in source:
                        data = self._append_post(chunk, chunks, index, moves)
                        # Motions from the authoritative raw proof: `data` is
                        # this module's own parse of chunk.raw, never a cache
                        # supplied by the caller.
                        yield from (check['motion'] for check in data['checked'] if check['motion'] is not None)
                        del data
                    source = None
                    boundary = getattr(self._event_owner, 'boundary', None)
                    if boundary is None:
                        break
                    if boundary in self._material_stages:
                        yield MaterialStage(boundary)
                    self._event_owner.boundary = None
                # Leaving a control's rotary mode may take the spindle clear.
                data = self._append_post(self._engine.finish(cancel=self._post_cancel), chunks, index, moves)
                yield from (check['motion'] for check in data['checked'] if check['motion'] is not None)
                with self._condition:
                    self._post_finished = True
                    self._condition.notify_all()
        finally:
            self._close_events()

    def _close_events(self):
        if self._event_closed:
            return
        self._event_closed = True
        close = getattr(self._events, 'close', None)
        try:
            if close is not None:
                close()
        finally:
            try:
                if self._event_owner is not self._events:
                    close = getattr(self._event_owner, 'close', None)
                    if close is not None:
                        close()
            finally:
                self._events = iter(())
                self._event_owner = None
                self._cancel_source = None

    def _produce(self):
        try:
            super()._produce()
        finally:
            try:
                self._close_events()
            except BaseException as error:
                with self._condition:
                    if not self._cancel.is_set() and self._error is None:
                        self._error = f'source cleanup: {type(error).__name__}: {error}'
                        self._finished = False

    def _append_post(self, chunk, chunks, index, moves):
        if self._cancel.is_set():
            raise SimulationError('posting cancelled before journal commit')
        raw = chunk.raw
        if not isinstance(raw, bytes) or not 0 < len(raw) <= _LIMIT:
            raise ProtocolError('invalid checked post chunk size')
        data = json.loads(raw)
        if data['identity'] != self._post_identity or data['run_id'] != self._post_run_id:
            raise ProtocolError('foreign post run/revision/configuration')
        lines = data['lines']
        checked = data['checked']
        maps = data['mappings']
        if (
            not lines
            and checked
            and len(checked) == len(maps)
            and all(c['motion'] is None and c['line_interval'][0] > c['line_interval'][1] for c in checked)
        ):
            # Events written in a later block (a compensation change carried by
            # its move): checked, nothing to replay or journal yet.
            return data
        if not lines or len(checked) != len(maps) or len(checked) > 64:
            raise ProtocolError('invalid bounded post proof layout')
        if [nc_line['number'] for nc_line in lines] != list(
            range(self._post_lines + 1, self._post_lines + len(lines) + 1)
        ):
            raise ProtocolError('noncontiguous post lines')
        rows = []
        last = self._post_last_id
        for n, (check, mapping) in enumerate(zip(checked, maps)):
            if check['motion'] is None:
                continue
            motion = check['motion']
            self._validate_link(data, n, mapping)
            if last is not None and motion['id'] <= last:
                raise ProtocolError('posted IDs are not increasing')
            last = motion['id']
            rows.append(_MOVE.pack(self._post_chunks, n, n, last, _motion_digest(motion)))
        scheduling = data.get('motion_scheduling', {}).get('summary')
        if (scheduling is None) != (self._post_scheduling is None):
            raise ProtocolError('missing/foreign scheduling summary')
        if scheduling is not None:
            if (
                scheduling['policy_sha256'] != self._post_scheduling['policy_sha256']
                or scheduling['decoded_motions'] != self._post_count + len(rows)
                or any(
                    not math.isfinite(scheduling[k]) or scheduling[k] < self._post_scheduling[k]
                    for k in (
                        'completed_source_events',
                        'completed_source_motions',
                        'limited_source_motions',
                        'source_exact_stop_seconds',
                        'decoded_exact_stop_seconds',
                    )
                )
            ):
                raise ProtocolError('invalid scheduling prefix progression')
        frame = _FRAME.pack(b'CAMPOST1', self._post_chunks, len(raw), self._post_binding, _sha(raw)) + raw
        descriptor = _CHUNK.pack(
            chunks.tell(),
            len(frame),
            0,
            lines[0]['number'],
            lines[-1]['number'],
            self._post_count,
            len(rows),
            _sha(frame),
        )
        self._quota(len(frame) + len(descriptor) + sum(map(len, rows)))
        positions = [f.tell() for f in (chunks, index, moves)]
        try:
            chunks.write(frame)
            index.write(descriptor)
            moves.write(b''.join(rows))
            for f in (chunks, index, moves):
                f.flush()
            with self._condition:
                if self._cancel.is_set():
                    raise SimulationError('posting cancelled; unpublished journal append rolled back')
                self._bytes += len(frame) + len(descriptor) + sum(map(len, rows))
                self._post_chunks += 1
                self._post_lines += len(lines)
                self._post_count += len(rows)
                self._post_scheduling = deepcopy(scheduling)
                self._post_last_id = last
                self._post_largest = max(self._post_largest, len(raw))
                self._condition.notify_all()
        except BaseException:
            for f, pos in zip((chunks, index, moves), positions):
                f.seek(pos)
                f.truncate()
                f.flush()
            raise
        return data

    @staticmethod
    def _validate_link(data, index, mapping, *, first=None, last=None, scheduling_records=None):
        check = data['checked'][index]
        motion = check['motion']
        if (
            mapping['event_index'] != check['event_index']
            or mapping['posted_motion_id'] != motion['id']
            or mapping['line_interval'] != check['line_interval']
            or mapping['deviation_bound_mm'] != check['deviation_bound_mm']
            or not isinstance(mapping['source_event_sha256'], str)
            or len(mapping['source_event_sha256']) != 64
        ):
            raise ProtocolError('post source/check link mismatch')
        try:
            bytes.fromhex(mapping['source_event_sha256'])
        except ValueError:
            raise ProtocolError('invalid source event digest') from None
        if 'motion_scheduling' in data:
            records = (
                scheduling_records.get(index, ())
                if scheduling_records is not None
                else [r for r in data['motion_scheduling']['records'] if r['check_index'] == index]
            )
            if len(records) != 1:
                raise ProtocolError('missing/duplicate scheduling motion record')
            record = records[0]
            if (
                record['event_index'] != mapping['event_index']
                or record['source_motion_id'] != mapping['source_motion_id']
                or record['source_fraction_interval'] != mapping['source_fraction_interval']
                or record['decoded_feed_mm_min'] != motion['feed_mm_min']
            ):
                raise ProtocolError('scheduling source/decoded link mismatch')
            for key in (
                'authored_feed_mm_min',
                'configured_feed_mm_min',
                'scheduled_feed_mm_min',
                'decoded_feed_mm_min',
            ):
                value = record[key]
                if value is not None and (not math.isfinite(value) or value <= 0):
                    raise ProtocolError('invalid scheduling feed')
            original = record['configured_feed_mm_min']
            scheduled = record['scheduled_feed_mm_min']
            if (original is None) != (scheduled is None) or original is not None and scheduled > original:
                raise ProtocolError('scheduling increased or invented feed')
            digest = record['scheduled_source_event_sha256']
            if not isinstance(digest, str) or len(digest) != 64:
                raise ProtocolError('invalid scheduled source digest')
            try:
                bytes.fromhex(digest)
            except ValueError:
                raise ProtocolError('invalid scheduled source digest') from None
        a, b = mapping['source_fraction_interval']
        if not (math.isfinite(a) and math.isfinite(b) and 0 <= a < b <= 1):
            raise ProtocolError('invalid nominal source fraction')
        start, end = check['line_interval']
        if check.get('cycle_event_index') is not None:
            # A move inside a canned-cycle block: the cycle's lines carry it.
            if end != start - 1 or check['cycle_event_index'] >= check['event_index']:
                raise ProtocolError('NC line/source-motion link mismatch')
            return
        if first is not None and last is not None:
            selected = data['lines'][start - first : end - first + 1] if first <= start <= end <= last else []
        else:
            selected = [nc_line for nc_line in data['lines'] if start <= nc_line['number'] <= end]
        if (
            not selected
            or len(selected) != end - start + 1
            or len(selected) > 8
            or any(
                nc_line['motion_id'] != mapping['source_motion_id']
                or nc_line['operation'] != motion['operation']
                or nc_line['event_index'] != check['event_index']
                for nc_line in selected
            )
        ):
            raise ProtocolError('NC line/source-motion link mismatch')

    def posting_status(self):
        with self._condition:
            return dict(
                run_id=self._post_run_id,
                identity=deepcopy(self._post_identity),
                checked_motions=self._post_count,
                chunks=self._post_chunks,
                lines=self._post_lines,
                finished=self._post_finished,
                max_chunk_bytes=self._post_largest,
                **({'arc_output': arc} if (arc := self._arc_output_status()) is not None else {}),
                **({'motion_scheduling': deepcopy(self._post_scheduling)} if self._post_scheduling is not None else {}),
                **({'premises': list(premises)} if (premises := self.premises) else {}),
            )

    @property
    def premises(self):
        """What the program rests on besides the machine's declaration, one sentence each (a machine that must stand
        at the setup's start each time the program is run)."""
        saved = getattr(self, '_post_premises', None)
        if saved is not None:
            return tuple(saved)
        return tuple(getattr(getattr(self, '_engine', None), 'premises', ()))

    def _arc_output_status(self):
        # Live lowered runs report their engine's counts; reopened snapshots
        # report the counts saved with them.
        saved = getattr(self, '_post_arc_output', None)
        if saved is not None:
            return deepcopy(saved)
        engine = getattr(self, '_engine', None)
        return dict(engine.arc_output) if getattr(engine, 'lowering', None) is not None else None

    def status(self):
        with self._condition:
            value = super().status()
            value['posting'] = self.posting_status()
            return value

    def posting_manifest(self):
        with self._condition:
            binding = self._post_binding
        if binding is None:
            raise NotReady('posted journal manifest not published')
        p = self.directory / 'post-manifest.json'
        if not p.is_file() or p.stat().st_size > _MANIFEST_LIMIT:
            raise ProtocolError('missing/oversized posted manifest')
        raw = p.read_bytes()
        if _sha(raw) != binding:
            raise ProtocolError('foreign/corrupt posted manifest')
        value = json.loads(raw)
        if value['stock_manifest_sha256'] != self._stock_identity[2].hex():
            raise ProtocolError('posted/stock manifest binding mismatch')
        return value

    def _verify_manifest(self):
        """posting_manifest's checks for each chunk read: the bytes on disk
        are read and hashed every time; their parse and stock binding check
        are reused only for the exact digest already verified."""
        with self._condition:
            binding = self._post_binding
        if binding is None:
            raise NotReady('posted journal manifest not published')
        p = self.directory / 'post-manifest.json'
        if not p.is_file() or p.stat().st_size > _MANIFEST_LIMIT:
            raise ProtocolError('missing/oversized posted manifest')
        digest = _sha(p.read_bytes())
        if digest != binding:
            raise ProtocolError('foreign/corrupt posted manifest')
        if self.__dict__.get('_manifest_verified') != (digest, self._stock_identity[2]):
            self.posting_manifest()
            self.__dict__['_manifest_verified'] = (digest, self._stock_identity[2])

    def _post_entry(self, index, files=None):
        with self._condition:
            count = self._post_chunks
        if type(index) is not int or not 0 <= index < count:
            raise NotReady('post chunk not published')
        if files is not None:
            raw = files.read('post-chunks.idx', index * _CHUNK.size, _CHUNK.size)
        else:
            with (self.directory / 'post-chunks.idx').open('rb') as f:
                f.seek(index * _CHUNK.size)
                raw = f.read(_CHUNK.size)
        if len(raw) != _CHUNK.size:
            raise ProtocolError('missing post chunk index')
        row = _CHUNK.unpack(raw)
        if row[2] or not _FRAME.size < row[1] <= _FRAME.size + _LIMIT or not 1 <= row[3] <= row[4] or row[6] > 64:
            raise ProtocolError('invalid post chunk index')
        return row

    def _read_post_raw(self, index, files=None, *, verify_manifest=True):
        if verify_manifest:
            self._verify_manifest()
        offset, length, _, first, last, ordinal, count, digest = self._post_entry(index, files)
        if files is not None:
            if offset + length > files.size('post-chunks.bin'):
                raise ProtocolError('missing post chunk extent')
            raw = files.read('post-chunks.bin', offset, length)
        else:
            path = self.directory / 'post-chunks.bin'
            if offset + length > path.stat().st_size:
                raise ProtocolError('missing post chunk extent')
            with path.open('rb') as f:
                f.seek(offset)
                raw = f.read(length)
        if len(raw) != length or _sha(raw) != digest:
            raise ProtocolError('post chunk integrity mismatch')
        return raw, first, last, ordinal, count, digest

    def _unpack_post_payload(self, index, raw):
        magic, seq, size, binding, checksum = _FRAME.unpack_from(raw)
        payload = raw[_FRAME.size :]
        if (
            magic != b'CAMPOST1'
            or seq != index
            or size != len(payload)
            or binding != self._post_binding
            or _sha(payload) != checksum
        ):
            raise ProtocolError('foreign/corrupt post frame')
        return payload

    def _read_post(self, index, files=None, *, verify_manifest=True):
        raw, first, last, ordinal, count, digest = self._read_post_raw(index, files, verify_manifest=verify_manifest)
        # Every read verifies the bytes on disk; only the parse of bytes with
        # this exact verified digest is reused (sequential NC paging reads
        # each chunk several times).
        cache = self.__dict__.setdefault('_post_cache', {})
        cached = cache.get((index, digest))
        if cached is not None:
            return cached
        payload = self._unpack_post_payload(index, raw)
        data = json.loads(payload)
        if (
            data['identity'] != self._post_identity
            or data['run_id'] != self._post_run_id
            or len(data['checked']) != len(data['mappings'])
        ):
            raise ProtocolError('post proof identity/layout mismatch')
        if [nc_line['number'] for nc_line in data['lines']] != list(range(first, last + 1)) or sum(
            c['motion'] is not None for c in data['checked']
        ) != count:
            raise ProtocolError('post chunk/index range mismatch')
        if len(cache) >= 8:
            cache.pop(next(iter(cache)))
        cache[(index, digest)] = (data, ordinal, count)
        return data, ordinal, count

    def posted_motion(self, index, *, computed=False):
        with self._condition:
            published = self._post_count
            available = self._available
        if type(index) is not int or not 0 <= index < (published if computed else available):
            raise NotReady('posted motion not available in requested prefix')
        with (self.directory / 'post-motions.idx').open('rb') as f:
            f.seek(index * _MOVE.size)
            raw = f.read(_MOVE.size)
        if len(raw) != _MOVE.size:
            raise ProtocolError('missing posted motion index')
        chunk, n, m, move_id, digest = _MOVE.unpack(raw)
        data, ordinal, count = self._read_post(chunk)
        if not ordinal <= index < ordinal + count or not n < len(data['checked']) or m != n:
            raise ProtocolError('invalid post motion/check index')
        check = deepcopy(data['checked'][n])
        mapping = deepcopy(data['mappings'][m])
        motion = check['motion']
        if motion is None or motion['id'] != move_id or _motion_digest(motion) != digest:
            raise ProtocolError('posted motion identity/digest mismatch')
        if sum(c['motion'] is not None for c in data['checked'][:n]) != index - ordinal:
            raise ProtocolError('posted motion ordinal mismatch')
        self._validate_link(data, n, mapping)
        if index < available:
            frame = self.read_chunk(index)
            d = _Decoder(frame.payload)
            if (
                frame.kind not in (1, 10, 11)
                or (d.string(128), d.string(512), d.take(32).tobytes()) != self._stock_identity
                or d.unpack('<3Q') != (index, index, index + 1)
                or _motion_digest(d.motion()) != digest
            ):
                raise ProtocolError('posted proof differs from committed stock motion')
        a, b = mapping['line_interval']
        result = dict(
            ordinal=index,
            stock_committed=index < available,
            motion=motion,
            mapping=mapping,
            nc=[dict(nc_line) for nc_line in data['lines'] if a <= nc_line['number'] <= b],
        )
        if 'motion_scheduling' in data:
            result['motion_scheduling'] = deepcopy(
                next(r for r in data['motion_scheduling']['records'] if r['check_index'] == n)
            )
        return result

    def iter_posted_chunks(self, count=None):
        """Yield ``(frame, start_s, end_s, first_nc_line)`` for motions
        ``0..count`` using kept-open journal files.

        Verifies each referenced post chunk once while enforcing every
        per-motion index, identity, digest, source/NC linkage, and committed
        stock-motion cross-check performed by ``posted_motion()``.
        """
        from .playback import _JournalFiles

        if count is not None and type(count) is not int:
            raise TypeError('count must be an integer or None')
        with self._condition:
            available = self._available
        limit = available if count is None else count
        if not 0 <= limit <= available:
            raise NotReady('posted motion not available in requested prefix')
        if limit == 0:
            return
        with _JournalFiles(self.directory) as files:
            current_chunk = None
            data = None
            ordinal = chunk_moves = first = last = 0
            motion_ordinals = ()
            scheduling_records = None
            for index in range(limit):
                raw_move = files.read('post-motions.idx', index * _MOVE.size, _MOVE.size)
                if len(raw_move) != _MOVE.size:
                    raise ProtocolError('missing posted motion index')
                chunk, n, m, move_id, digest = _MOVE.unpack(raw_move)
                if chunk != current_chunk:
                    data, ordinal, chunk_moves = self._read_post(chunk, files)
                    lines = data['lines']
                    first, last = lines[0]['number'], lines[-1]['number']
                    seen_moves = 0
                    ordinals = []
                    for c in data['checked']:
                        ordinals.append(seen_moves)
                        if c['motion'] is not None:
                            seen_moves += 1
                    motion_ordinals = ordinals
                    if 'motion_scheduling' in data:
                        scheduling_records = {}
                        for rec in data['motion_scheduling']['records']:
                            scheduling_records.setdefault(rec['check_index'], []).append(rec)
                    else:
                        scheduling_records = None
                    current_chunk = chunk
                if not ordinal <= index < ordinal + chunk_moves or not n < len(data['checked']) or m != n:
                    raise ProtocolError('invalid post motion/check index')
                check = data['checked'][n]
                mapping = data['mappings'][m]
                motion = check['motion']
                if motion is None or motion['id'] != move_id or _motion_digest(motion) != digest:
                    raise ProtocolError('posted motion identity/digest mismatch')
                if motion_ordinals[n] != index - ordinal:
                    raise ProtocolError('posted motion ordinal mismatch')
                self._validate_link(
                    data,
                    n,
                    mapping,
                    first=first,
                    last=last,
                    scheduling_records=scheduling_records,
                )
                offset, length, start_s, end_s = self._entry(index, files)
                if offset + length > files.size('motions.bin'):
                    raise ProtocolError('retained frame extent is missing')
                frame = Frame.parse(files.read('motions.bin', offset, length))
                d = _Decoder(frame.payload)
                if (
                    frame.kind not in (1, 10, 11)
                    or (d.string(128), d.string(512), d.take(32).tobytes()) != self._stock_identity
                    or d.unpack('<3Q') != (index, index, index + 1)
                    or _motion_digest(d.motion()) != digest
                ):
                    raise ProtocolError('posted proof differs from committed stock motion')
                a, b = mapping['line_interval']
                line = a if a <= b and first <= a <= last else None
                yield frame, start_s, end_s, line

    def iter_motion_lines(self, count=None):
        """Yield the first NC line number (or None) for motions 0..count using kept-open files.

        Reads and verifies each post chunk once while running the same
        per-motion index, digest, link, and stock cross-binding checks as
        ``posted_motion()``.
        """
        with contextlib.closing(self.iter_posted_chunks(count)) as items:
            for _, _, _, line in items:
                yield line

    def _crash_session(self, manifest):
        """A new check of the program against the machine's bodies, before its first block."""
        from ._buffers import native

        stock = self.wait_ready().payload.tobytes()
        if "decoded_initial_position_mm" in manifest:
            # The machine itself starts where the setup does.
            stock = _encode(dict(json.loads(stock), initial_position_mm=manifest["decoded_initial_position_mm"]))
        session = native.MachineCrashSession(
            _encode(manifest["definition"]["machine"]["crash_model"]).decode(),
            stock.decode(),
            _encode(manifest["definition"]).decode(),
        )
        if manifest.get("avoid"):
            session.keep_off(_encode(manifest["avoid"]).decode())
        return session

    def _meets_again(self):
        """``multiaxis_post.meets_again`` of this program, once it is written."""
        from .multiaxis_post import meets_again
        from .playback import _JournalFiles

        def opened():
            session = self._crash_session(self.posting_manifest())
            with _JournalFiles(self.directory) as files:
                for index in range(self._post_chunks):
                    text = self._chunk_text(index, files)
                    session.push(text, self._post_cancel)
                    kinds = [c['motion']['kind'] for c in json.loads(text)['checked'] if c['motion'] is not None]
                    if any(kind not in ('rapid', 'shift', 'retract') for kind in kinds):
                        break
            return session

        return meets_again(self._engine.ends, opened)

    def _settle_opening(self, timeout):
        """Where the next run would turn the rotary axes back into something, this run becomes the one of the program that
        turns them elsewhere, or names none and says what it rests on, as ``Job.post_program`` chooses. Its playback, its
        journal and its text are that program's."""
        write_again, self._write_again = getattr(self, '_write_again', None), None
        if write_again is None:
            return
        from .multiaxis_post import turns_back, where_it_turns

        ends = self._engine.ends
        if not turns_back(ends):
            return
        places, write = write_again
        deadline = time.monotonic() + timeout

        def written(place):
            # With a stop of its own: closing the one that is not taken must not stop the one that is. This run's stop,
            # which may be the caller's, is asked for while it is written.
            made = write(place, Cancellation())
            try:
                while True:
                    left = deadline - time.monotonic()
                    try:
                        made.wait(max(min(left, 0.1), 0.0))
                        return made
                    except TimeoutError:
                        if self._post_cancel.is_cancelled():
                            raise ValueError('post cancelled') from None
                        if left <= 0.1:
                            raise
            except BaseException:
                made.close()
                raise

        # The program itself stays as it is until another is chosen: a wait that runs out can be asked again.
        try:
            chosen = where_it_turns(self, places(ends), written, PostedRun._meets_again, PostedRun.close)
        except TimeoutError:
            self._write_again = write_again
            raise
        if chosen is self:
            return
        # Both have stopped: neither's thread reads its run any more.
        adjustments = getattr(self, 'adjustments', None)
        self.__dict__, chosen.__dict__ = chosen.__dict__, self.__dict__
        # What stops this run is what stopped it before.
        self._post_cancel, chosen._post_cancel = chosen._post_cancel, self._post_cancel
        if adjustments is not None:
            self.adjustments = adjustments
        chosen.close()

    def save(self, destination, *, cancel=None, max_bytes=8 * 1024**3):
        """Save a completed run independently of this producer's lifetime: of the program that is released."""
        if getattr(self, '_write_again', None) is not None and self.status()['finished']:
            self._settle_opening(300)
        return super().save(destination, cancel=cancel, max_bytes=max_bytes)

    def check_machine(self, *, timeout=300):
        """Check every retained actual decoded event against the bound model.

        Replays stock with the native kernel. This checks declared geometry
        and controller routes, not the physical setup on a real machine.
        A mill's program is also followed as it is run again for the next
        part, from where it ends to its start (docs/posts.md, "Run again for
        the next part"); without a model that is all that is checked.
        """
        from .playback import _JournalFiles

        self.wait(timeout)
        if not self.posting_status()["finished"]:
            raise ValueError("machine check needs the finished checked program")
        self._settle_opening(timeout)
        manifest = self.posting_manifest()
        model = manifest["definition"]["machine"].get("crash_model")
        if model is None:
            from .export import unchecked_machine

            return unchecked_machine(self._second_run(manifest))
        # Configuration errors are actionable errors, never clear results.
        session = self._crash_session(manifest)
        cancel = getattr(self, "_post_cancel", None)
        with _JournalFiles(self.directory) as files:
            try:
                for index in range(self._post_chunks):
                    session.push(self._chunk_text(index, files), cancel)
                return json.loads(session.finish(self.posting_status()["checked_motions"], cancel))
            except ValueError as error:
                return json.loads(session.incomplete(str(error)))

    def _chunk_text(self, index, files):
        """One retained chunk's JSON, verified, for a native check."""
        from ._buffers import native

        raw, first, last, _, count, _ = self._read_post_raw(index, files, verify_manifest=False)
        payload = self._unpack_post_payload(index, raw)
        try:
            identity = _encode(self._post_identity).decode()
            native.validate_post_chunk_payload(payload, identity, self._post_run_id, first, last, count, False)
            return payload.decode("utf-8")
        except (ValueError, UnicodeDecodeError) as error:
            raise ProtocolError(str(error)) from error

    def _second_run(self, manifest):
        """What the program meets when it is run again for the next part, without a declared machine: read from its
        first blocks and from where it ends, and nothing of the job is replayed."""
        from ._buffers import native
        from .playback import _JournalFiles

        run = native.SecondRun(
            _encode(manifest["definition"]).decode(),
            self.wait_ready().payload.tobytes().decode(),
            _encode(manifest.get("avoid", [])).decode(),
        )
        if not run.follows():
            return ()
        with _JournalFiles(self.directory) as files:
            read = 0
            while read < self._post_chunks:
                read += 1
                if run.push(self._chunk_text(read - 1, files)):
                    break
            # Its end: the last chunk that moves an axis or changes the tool, and the blocks after it.
            end = []
            for index in range(self._post_chunks - 1, read - 1, -1):
                end.append(self._chunk_text(index, files))
                if any(
                    check["motion"] is not None
                    or any(e["kind"] == "tool_change" for e in check.get("control_effects") or ())
                    for check in json.loads(end[-1])["checked"]
                ):
                    break
            for text in reversed(end):
                run.push(text)
        return tuple(json.loads(run.finish(getattr(self, "_post_cancel", None))))

    def check_release(self, *, accept=(), timeout=300):
        """Run the export gate without collecting text or writing an NC file.

        Uses the exact export checks, including actual decoded stock/machine
        replay. Acceptance stays explicit and is retained in the report.
        """
        from .export import accepted, gate, machine_results, material_status, unchecked

        kinds = accepted(accept)
        self.wait(timeout)
        if not self.posting_status()["finished"]:
            raise ValueError("export needs the finished, checked program")
        self._settle_opening(timeout)
        findings = []
        for update in self._iter_release_verification_records():
            status = update.status
            if update.kind == "material":
                # The material report itself is the finding (as for a lathe).
                report, proof = update.check["report"], update.check.get("sweep_proof")
                status = material_status(report, proof)
                detail = [
                    {
                        **report,
                        **({} if proof is None else {"sweep_proof": proof}),
                        "posted_words": self._posted_words,
                    }
                ]
            elif status not in (None, "clear"):
                detail = list(update.findings())
            else:
                continue
            if status not in (None, "clear"):
                findings.append(dict(completed=update.completed, status=status, findings=detail))
        material = None
        if self._config.get("turning") is not None:
            # A lathe program: its replayed stock compared with the part.
            from .playback import Cursor, Player

            player = Player(self)
            player.seek(Cursor(self.status()["available"]))
            material = player.state.material()
            status = material_status(material)
            if status != "clear":
                findings.append(dict(completed=player.cursor.completed, status=status, findings=[material]))
        machine = self.check_machine(timeout=timeout)
        findings.extend(machine_results(machine))
        gate(findings, kinds)
        released_statuses = {f["status"] for f in findings}
        # Missing-model acceptance has its own explicit machine report and
        # unchecked entry; keep geometric findings focused on checked results.
        findings = [f for f in findings if f["status"] != "unchecked_machine"]
        return dict(
            motions=self.posting_status()["checked_motions"],
            machine=machine,
            findings=tuple(findings),
            accepted=tuple(sorted(kinds & released_statuses)),
            unchecked=unchecked(self._verification_config(), turning=self._config.get('turning') is not None)
            + (("machine",) if machine["status"] == "unchecked_machine" else ()),
            material=material,
            premises=self.premises,
        )

    def _iter_export_line_chunks(self):
        """Yield verified NC line lists in chunk order over one kept-open handle set."""
        from ._buffers import native
        from .playback import _JournalFiles

        with self._condition:
            count = self._post_chunks
            expected_lines = self._post_lines
        self._verify_manifest()
        identity_json = _encode(self._post_identity).decode()
        seen = 0
        with _JournalFiles(self.directory) as files:
            for index in range(count):
                raw, first, last, _, motion_count, _ = self._read_post_raw(index, files, verify_manifest=False)
                payload = self._unpack_post_payload(index, raw)
                try:
                    lines = native.validate_post_chunk_payload(
                        payload, identity_json, self._post_run_id, first, last, motion_count, True
                    )
                except ValueError as error:
                    raise ProtocolError(str(error)) from error
                if first != seen + 1:
                    raise ProtocolError("noncontiguous post lines")
                seen = last
                yield lines
        if seen != expected_lines:
            raise ProtocolError("post chunk/index range mismatch")

    def export(self, path=None, *, accept=(), timeout=300):
        """Release NC only after the shared release gate has passed.

        A path is replaced atomically. With no path, return the checked text.
        Explicit acceptance and unchecked coverage are retained in the result.
        """
        from pathlib import Path

        report = self.check_release(accept=accept, timeout=timeout)
        text = None
        line_count = 0
        if path is None:
            parts = []
            for chunk_lines in self._iter_export_line_chunks():
                parts.extend(line + "\n" for line in chunk_lines)
            line_count = len(parts)
            text = "".join(parts)
        target = Path(path) if path is not None else None
        if target is not None:
            from tempfile import NamedTemporaryFile

            temporary = None
            try:
                with NamedTemporaryFile(
                    mode="w",
                    encoding="ascii",
                    dir=target.parent,
                    prefix=target.name + ".",
                    suffix=".writing",
                    delete=False,
                ) as output:
                    temporary = Path(output.name)
                    for chunk_lines in self._iter_export_line_chunks():
                        output.writelines(line + "\n" for line in chunk_lines)
                        line_count += len(chunk_lines)
                temporary.replace(target)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
        return dict(
            path=str(target) if target is not None else None,
            text=text,
            lines=line_count,
            **report,
        )

    def nc_lines(self, start=1, *, limit=32):
        from .playback import _JournalFiles

        if type(start) is not int or start < 1 or type(limit) is not int or not 1 <= limit <= 256:
            raise ValueError('NC page requires start>=1 and limit 1..256')
        with self._condition:
            count = self._post_chunks
            lines = self._post_lines
        if start > lines:
            return []
        with _JournalFiles(self.directory) as files:
            low, high = 0, count
            while low < high:
                middle = (low + high) // 2
                if self._post_entry(middle, files)[4] < start:
                    low = middle + 1
                else:
                    high = middle
            out = []
            while low < count and len(out) < limit:
                data, _, _ = self._read_post(low, files)
                out.extend(dict(nc_line) for nc_line in data['lines'] if start <= nc_line['number'] < start + limit)
                low += 1
                if data['lines'][-1]['number'] >= start + limit - 1:
                    break
            return out

    @staticmethod
    def _display_mapping(mapping):
        return {
            **mapping,
            'source_motion_id': str(mapping['source_motion_id']),
            'posted_motion_id': str(mapping['posted_motion_id']),
        }

    def cursor_metadata(self, cursor, motion):
        context = None
        if motion is not None:
            index = cursor.completed if cursor.fraction else cursor.completed - 1
            value = self.posted_motion(index)
            if _encode(value['motion']) != _encode(motion):
                raise ProtocolError('displayed motion/source mapping mismatch')
            mapping = value['mapping']
            a, b = mapping['source_fraction_interval']
            context = dict(
                posted_motion_id=str(motion['id']),
                operation=motion['operation'],
                mapping=self._display_mapping(mapping),
                nominal_source_fraction=a + (b - a) * (cursor.fraction if cursor.fraction else 1),
                nc=[{**nc_line, 'motion_id': str(nc_line['motion_id'])} for nc_line in value['nc']],
            )
        return dict(
            run_id=self._post_run_id,
            identity=deepcopy(self._post_identity),
            tolerance_mm=self._output_tolerance_mm,
            context=context,
        )

    def verification_status(self, completed=None, *, sample_limit=8):
        result = super().verification_status(completed, sample_limit=sample_limit)
        for sample in result.get('samples', []):
            if not sample.get('completed'):
                continue
            item = self.posted_motion(sample['completed'] - 1)
            if sample['kind'] == 'motion':
                if sample.get('motion_id', item['motion']['id']) != item['motion']['id']:
                    raise ProtocolError('finding/post attribution mismatch')
                sample['motion_id'] = str(item['motion']['id'])
                sample.setdefault('operation', item['motion']['operation'])
                sample.setdefault('tool', item['motion']['tool'])
                sample.setdefault('fraction_interval', [0.0, 1.0])
                sample.setdefault('status', 'uncertain')
                sample.setdefault('seconds', self.motion_time(sample['completed'] - 1)[1])
                mapping = item['mapping']
                a, b = mapping['source_fraction_interval']
                u, v = sample.get('fraction_interval', (0, 1))
                sample['posted'] = dict(
                    mapping=self._display_mapping(mapping),
                    nominal_source_fraction_interval=[a + (b - a) * u, a + (b - a) * v],
                )
            else:
                sample['posted_through'] = dict(
                    posted_motion_id=str(item['motion']['id']), line_interval=item['mapping']['line_interval']
                )
        return result

    def cancel(self):
        callback = self._cancel_source
        self._post_cancel.cancel()
        try:
            super().cancel()
        finally:
            if callback is not None:
                callback()
