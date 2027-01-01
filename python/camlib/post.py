"""Programmable, bounded controller posting and independent NC checking.

All machine table/pose values are explicit external premises. This module emits
files/chunks only. It never connects to or controls a machine.
"""

from dataclasses import dataclass
from itertools import islice
from functools import cached_property
import json

from ._buffers import native
from .motion import Arc, Helix, Line, Motion, Program, axis_law

Cancellation = native.PostCancellation


@dataclass(frozen=True)
class ToolSetting:
    tool: str
    number: int
    length_register: int
    gauge_length_mm: float
    # The tip after this tool's change, in work coordinates. Required by
    # Machine(tool_change_position_mode="table"); the other modes do not read
    # it (the pose follows from the declared machine behaviour).
    position_after_mm: tuple | None = None
    # D register holding this tool's wear for cutter compensation (G41/G42).
    diameter_register: int | None = None
    # A lathe tool's controlled point from the carriage reference, work
    # (x radius, z): the same value as its TurnToolSetting.carriage_to_tip_mm.
    # Required by Machine(tool_change_position_mode="preserve_carriage") (the
    # T word only applies the new offset, no axis moves); not read otherwise.
    carriage_to_tip_mm: tuple | None = None
    max_register_wear_mm: float | None = None

    @classmethod
    def for_tool(
        cls,
        tool,
        *,
        number,
        length_register,
        position_after_mm=None,
        diameter_register=None,
        carriage_to_tip_mm=None,
        max_register_wear_mm=None,
    ):
        return cls(
            tool.id,
            number,
            length_register,
            tool.gauge_length_mm,
            position_after_mm,
            diameter_register,
            carriage_to_tip_mm,
            max_register_wear_mm,
        )


def _json(value):
    text = json.dumps(value, allow_nan=False, separators=(',', ':'))
    if len(text.encode()) > 512 * 1024:
        raise ValueError('post value exceeds 512 KiB')
    return text


def _event_data(event):
    data = event.to_dict() if hasattr(event, 'to_dict') else event
    # Native simulation publishes the Motion body; operation controls publish
    # typed Event dictionaries. Both retain the same M1 meanings.
    return {'kind': 'motion', 'motion': data} if isinstance(data, dict) and 'curve' in data else data


def _batch(events):
    events = tuple(islice(iter(events), 65))
    if len(events) > 64:
        raise ValueError('post consume accepts at most 64 events')
    return events


@dataclass(frozen=True)
class Chunk:
    raw: bytes

    @property
    def data(self):
        return json.loads(self.raw)

    @property
    def _parsed(self):
        # Not kept: a record read out is five times its bytes, and a program of a quarter of a million blocks holds
        # all of them to its end.
        return json.loads(self.raw)

    @cached_property
    def text(self):
        return ''.join(line['text'] + '\n' for line in self._parsed['lines'])

    @cached_property
    def events(self):
        """Actual checked source-event effects, in decoded order (generic ABI5/6).

        Initial/final NC chunks have no source checks and return (). Older wire
        versions omitted controls and cannot supply a complete event view.
        Grouping, source hashes and NC ranges remain in checked/mappings.
        """
        parsed = self._parsed
        if parsed['identity']['abi'] not in (5, 6):
            raise ValueError('Chunk.events requires generic ABI5/6 decoded controls')
        from .postprocessor import _typed

        result = []
        for check in parsed['checked']:
            controls = check['control_effects']
            motion = check['motion']
            first, last = check['line_interval']
            # A change written in the block of the move after it (a laser's
            # power word, FANUC's G41): its own event wrote no block and has
            # no effect yet; the move's block has it, then the move.
            written_later = motion is None and last < first
            if (
                not isinstance(controls, list)
                or len(controls) > 8
                or not (controls or motion is not None or written_later)
            ):
                raise ValueError('invalid checked motion/control effect layout')
            if any(e['kind'] == 'motion' for e in controls):
                raise ValueError('motion cannot appear inside control effects')
            result.extend(_typed(e) for e in controls)
            if motion is not None:
                result.append(_typed(dict(kind='motion', motion=motion)))
        return tuple(result)

    @cached_property
    def motions(self):
        result = []
        for check in self._parsed['checked']:
            if check['motion'] is not None:
                data = dict(check['motion'])
                curve = dict(data.pop('curve'))
                kind = curve.pop('kind')
                cls = {'line': Line, 'arc': Arc, 'helix': Helix}[kind]
                for field in ('start', 'end', 'center'):
                    if field in curve:
                        curve[field] = tuple(curve[field])
                if 'axis' in data:
                    data['axis'] = axis_law(data['axis'])
                result.append(Motion(curve=cls(**curve), **data))
        return tuple(result)


def post_job_input(job, setup_id, *, machine, lowering=None, accept=(), run_id=None):
    """The JSON input of the Rust post (``post_job``, the ``cam-post``
    command) for one setup of ``job``: its stream manifest (what
    ``cam-sim-stream`` reads), program id and work frame, the machine
    (``Machine.to_dict()``), optional ``LoweringOptions`` and the finding
    kinds accepted for release. Plain JSON-ready data."""
    from dataclasses import asdict

    from .export import accepted
    from .simulation import simulation_manifest

    if not isinstance(machine, Machine):
        raise TypeError('post_job_input needs a camlib.post.Machine')
    setup = job.compile().setup(setup_id)
    options = setup.simulation_options()
    header = setup.program_header()
    if 'indexed' in options and setup.rotary is None and machine.kinematics is None:
        header, machine = setup._set_up_by_hand(header, machine)
    data = dict(
        manifest=simulation_manifest(**options),
        program_id=setup.id,
        frame=asdict(header.frame),
        machine=machine.to_dict(),
        accept=sorted(accepted(accept)),
    )
    if lowering is not None:
        data['lowering'] = asdict(lowering)
    if run_id is not None:
        data['run_id'] = run_id
    return data


def post_job(input, *, cancel=None):
    """Post a setup with the Rust post selected by its machine declaration: ``input``
    as ``post_job_input`` gives it (or its JSON text). Returns the report:
    ``released``, ``program`` (the NC text, only when released), ``refused``,
    ``findings``, ``accepted``, ``unchecked``, ``machine``, ``posting``.
    With no controller, this matches Python's default ``GCodePost``. A named
    controller matches ``Job.post_nc`` with its explicit matching ``post``
    and ``decoder`` classes; Python refuses omitted or mismatched classes.
    See docs/posts.md."""
    text = input if isinstance(input, str) else json.dumps(input, allow_nan=False)
    return json.loads(native.post_job(text, cancel))


def post_events(
    header: Program,
    events,
    machine,
    *,
    cancel=None,
    lowering=None,
    run_id=None,
    post=None,
    decoder=None,
    setup_tolerance_mm=None,
):
    """Yield checked attributed chunks while an ordinary Python event iterator runs.

    ``setup_tolerance_mm``, when given (for turning setups, ``TurningSetup.tolerance_mm``),
    bounds circular word selection and chord lowering to
    ``min(machine.tolerance_mm, setup_tolerance_mm)`` without changing
    ``machine.tolerance_mm`` for other checks.

    A failure leaves only a partial prefix; completion requires the finish chunk.
    Cancellation is observed before begin and inside each native event/batch.
    """
    if not isinstance(machine, Machine):
        raise TypeError('post_events needs a camlib.post.Machine')
    yield from stream_program(
        header,
        events,
        machine,
        post=GCodePost if post is None else post,
        decoder=NativeGCodeDecoder if decoder is None else decoder,
        cancel=cancel,
        run_id=run_id,
        lowering=lowering,
        setup_tolerance_mm=setup_tolerance_mm,
    )


def post_program(
    program,
    machine,
    *,
    cancel=None,
    lowering=None,
    run_id=None,
    post=None,
    decoder=None,
    setup_tolerance_mm=None,
):
    return post_events(
        program,
        program.events,
        machine=machine,
        cancel=cancel,
        lowering=lowering,
        run_id=run_id,
        post=post,
        decoder=decoder,
        setup_tolerance_mm=setup_tolerance_mm,
    )


def post_setups(setups, machine, **options):
    """One checked program from several setups of a part on a machine with
    rotary axes: ``(program, RotarySetup)`` pairs, each program with its own
    ``frame`` in the part. See ``camlib.multiaxis_post.post_setups`` and
    docs/posts.md, "Machines with rotary axes"."""
    from .multiaxis_post import post_setups as post

    return post(setups, machine, **options)


@dataclass(frozen=True)
class LoweringOptions:
    """Checked conversion of curves to line segments within chord_tolerance_mm.

    native_arcs=True keeps each arc/helix as native G2/G3 block(s) when the
    machine and post accept its kind and plane (splitting sweeps above
    max_sweep_rad into equal-angle <= max_sweep_rad pieces) and exact words
    exist for every piece; only the others become lines. Every block, arc or
    line, is decoded and certified against the planned curve either way.
    """

    chord_tolerance_mm: float = 0.0025
    max_segments_per_source: int = 1_000_000
    max_total_segments: int = 10_000_000
    native_arcs: bool = False


# Public authoring API: machines and posts are ordinary Python definitions,
# checked by the generic intent checker.
from .postprocessor import (  # noqa: E402 (postprocessor imports this module's helpers)
    Command as Command,
    GCodeDialect as GCodeDialect,
    Machine as Machine,
    PostProcessor as PostProcessor,
    GCodePost as GCodePost,
    GCodeDecoder as GCodeDecoder,
    NativeGCodeDecoder as NativeGCodeDecoder,
    PostEngine as PostEngine,
    RotarySetup as RotarySetup,
    RotaryWords as RotaryWords,
    stream_program as stream_program,
)
