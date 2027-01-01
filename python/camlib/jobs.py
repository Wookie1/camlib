"""Ordinary Python CAM jobs, immutable input snapshots and native regeneration.

Geometry, stock sweeps, cached delta validation and frame generation stay native.
See docs/python.md for dependency/identity boundaries and current limits.
"""

from array import array
from bisect import bisect_left, bisect_right
from dataclasses import asdict, dataclass, field as _field, is_dataclass, replace
import hashlib
import json
import math
import re
import threading
from pathlib import Path
from tempfile import NamedTemporaryFile

from ._buffers import native
from ._geometry import dumps, joined, loads, parted
from .motion import Motion, Program, RotaryClamp, ToolChange, WorkFrame
from .playback import RecordedRun
from .simulation import (
    MaterialStage,
    OperationUpdate,
    Simulation,
    SweepOptions,
    ToolChangeInPlace,
    Update,
    VerificationUpdate,
    motion_seconds,
    rotary_joints,
)

_ID = re.compile(r"[A-Za-z0-9_.-]{1,128}\Z")


def _plain(value):
    if hasattr(value, "to_dict"):
        value = value.to_dict()
    elif is_dataclass(value):
        value = asdict(value)
    return loads(dumps(value, allow_nan=False, separators=(",", ":")))


def _canonical_json(value):
    return dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":"))


def _digest(value):
    return hashlib.sha256(_canonical_json(value).encode()).hexdigest()


def _canonical_object(encoded_fields):
    return "{" + ",".join(f"{json.dumps(k)}:{encoded_fields[k]}" for k in sorted(encoded_fields)) + "}"


def _identifier(value):
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise ValueError("job identifiers require 1..128 letters/digits/_.-")
    return value


def _geometry_inputs(value, *, keep_source):
    # Mesh coordinate/index arrays are numbers by schema (the engine rejects
    # anything else): nothing to strip, so they are not walked number by number.
    arrays = ("triangles", "vertices", "indices")

    def strip(value):
        if isinstance(value, dict):
            geometry = any(k in value for k in ("components", "triangles", "vertices"))
            result = {}
            for k, v in value.items():
                if k == "source" and geometry:
                    if not keep_source:
                        continue
                    if isinstance(v, dict):
                        # Extraction duration is a measurement, not a source premise.
                        v = {name: data for name, data in v.items() if name != "extraction_ms"}
                result[k] = v if k in arrays else strip(v)
            return result
        if isinstance(value, list):
            return [strip(v) for v in value]
        return value

    return strip(value)


_POST_REGISTERS = frozenset(("tool_number", "length_register", "work_offset"))


def _encode_operation_pair(cleaned_op, *, lathe):
    """Canonical JSON for ``cleaned_op`` (authored) and its regeneration view.

    For non-lathe, non-probe operations, strips post-only controller registers
    (``tool_number``, ``length_register``, ``work_offset``) rebound on cache hit
    by the native regeneration store, while encoding each heavy field (e.g.
    ``motions``, ``region``, ``surface``) once.
    """
    if lathe or cleaned_op.get("kind") == "probe":
        encoded = _canonical_json(cleaned_op)
        return encoded, encoded
    if cleaned_op.get("kind") == "wrap":
        work = cleaned_op.get("work")
        if isinstance(work, dict) and _POST_REGISTERS.issubset(work):
            work_fields = {k: _canonical_json(v) for k, v in work.items()}
            outer = {k: _canonical_json(v) for k, v in cleaned_op.items() if k != "work"}
            authored = _canonical_object({**outer, "work": _canonical_object(work_fields)})
            regen = _canonical_object(
                {
                    **outer,
                    "work": _canonical_object({k: v for k, v in work_fields.items() if k not in _POST_REGISTERS}),
                }
            )
            return authored, regen
        encoded = _canonical_json(cleaned_op)
        return encoded, encoded
    if _POST_REGISTERS.issubset(cleaned_op):
        fields = {k: _canonical_json(v) for k, v in cleaned_op.items()}
        authored = _canonical_object(fields)
        regen = _canonical_object({k: v for k, v in fields.items() if k not in _POST_REGISTERS})
        return authored, regen
    encoded = _canonical_json(cleaned_op)
    return encoded, encoded


@dataclass(frozen=True)
class CadSource:
    id: str
    document_id: str
    revision: str
    reference: str
    geometry_sha256: str
    cadquery_version: str
    ocp_version: str
    brep_format: str

    @classmethod
    def from_shape(cls, id, revision, shape, *, document_id=None, reference="body", limits=None, cancel=None):
        import cadquery as cq
        import OCP
        from .cadquery import FixtureLimits, _fixture_fingerprint

        _identifier(id)
        document_id = document_id or id
        if not isinstance(revision, (str, int)) or not 0 < len(str(revision).encode()) <= 512:
            raise ValueError("invalid CAD source revision")
        if not isinstance(reference, str) or not 0 < len(reference) <= 512:
            raise ValueError("invalid CAD reference")
        limits = limits or FixtureLimits()
        limits.validate()
        if isinstance(shape, cq.Workplane):
            if shape.size() != 1:
                raise ValueError("CAD source needs one resolved shape")
            shape = shape.val()
        if not isinstance(shape, cq.Shape) or not shape.isValid():
            raise ValueError("CAD source needs valid resolved geometry")
        caps = (
            (len(shape.Faces()), limits.max_faces),
            (len(shape.Edges()), limits.max_edges),
            (len(shape.Vertices()), limits.max_vertices),
        )
        if any(cap is not None and n > cap for n, cap in caps):
            raise ValueError("CAD source exceeds the caller's topology caps")
        fingerprint = _fixture_fingerprint(shape, limits, cancel)
        return cls(
            id,
            str(document_id),
            str(revision),
            reference,
            fingerprint['brep_sha256'],
            cq.__version__,
            OCP.__version__,
            fingerprint['brep_format'],
        )

    def semantic(self):
        return dict(
            id=self.id,
            document_id=self.document_id,
            reference=self.reference,
            geometry_sha256=self.geometry_sha256,
            cadquery_version=self.cadquery_version,
            ocp_version=self.ocp_version,
            brep_format=self.brep_format,
        )

    def provenance(self):
        return dict(self.semantic(), revision=self.revision)


@dataclass(frozen=True)
class OperationNode:
    operation: object
    sources: tuple | None = None
    depends_on: tuple = ()
    inputs: object = None
    # camlib.Limits for this operation (added to the setup's).
    limits: object = None


@dataclass(frozen=True)
class RotaryMachine:
    """The machine a setup runs on, when it has rotary joints: its ``camlib.Kinematics`` (the part placed on it by
    ``part_to_machine``) and the travel of its linear joints, machine X, Y, Z. The setup's tool axis is its
    ``Setup.frame.z``; the job solves the joint values that give it (``CompiledSetup.rotary``).

    ``rotary_deg`` states them instead, in the kinematics' order. ``crash_model`` (``camlib.machine.MachineModel``
    with the same kinematics) has the machine's bodies: the move that turns the machine to the setup is then proven
    clear of them and the fixtures, not of the stock alone, and a five-axis operation sets its tool only where they are
    clear of each other: it leans away within its ``avoid_tilt_deg``, or says which two would meet."""

    kinematics: object
    min_mm: tuple
    max_mm: tuple
    rotary_deg: tuple | None = None
    crash_model: object | None = None

    def __post_init__(self):
        from .kinematics import Kinematics

        if not isinstance(self.kinematics, Kinematics):
            raise TypeError("a rotary machine needs its camlib.Kinematics")
        for name in ("min_mm", "max_mm"):
            value = tuple(float(v) for v in getattr(self, name))
            if len(value) != 3 or not all(map(math.isfinite, value)):
                raise ValueError(f"{name} is the finite travel of machine X, Y and Z")
            object.__setattr__(self, name, value)
        if self.rotary_deg is not None:
            value = tuple(float(v) for v in self.rotary_deg)
            if len(value) != len(self.kinematics.joints):
                raise ValueError("rotary_deg needs one value for each rotary joint, in the kinematics' order")
            object.__setattr__(self, "rotary_deg", value)

    def _request(self):
        out = dict(kinematics=self.kinematics.to_dict(), min_mm=self.min_mm, max_mm=self.max_mm)
        if self.rotary_deg is not None:
            out["rotary_rad"] = [math.radians(v) for v in self.rotary_deg] + [0.0] * (2 - len(self.rotary_deg))
        return out

    def _manifest(self, rotary_rad):
        out = dict(
            kinematics=self.kinematics.to_dict(),
            min_mm=self.min_mm,
            max_mm=self.max_mm,
            rotary_rad=rotary_rad,
        )
        clamps = [j.word for j in self.kinematics.joints if j.clamp_codes is not None]
        if clamps:
            out["clamps"] = clamps
        if self.crash_model is not None:
            out["model"] = _plain(self.crash_model)
        return out


@dataclass(frozen=True)
class Setup:
    id: str
    # None in a job whose setups share one stock (Job(stock=...)), or there a
    # StockSpec whose grid, in the setup's coordinates, the setup plans on.
    stock: object
    tools: tuple
    operations: tuple
    initial_position_mm: tuple
    sources: tuple = ()
    frame: WorkFrame = WorkFrame()
    sweep: SweepOptions = SweepOptions()
    verification: object | None = None
    # Where a tool change leaves the new tool (ToolChangePosition,
    # ToolChangeTable, or ToolChangeInPlace: the spindle stays, after the
    # Z retract it states, if any); None: the tip stays where the previous
    # operation ended.
    tool_change: object | None = None
    # Limits for every operation: avoid areas (camlib.AvoidArea: clamps,
    # fixtures) and a containment region (the cutter stays inside).
    avoid: tuple = ()
    contain: object = None
    # Leave cuts straight up at rapid (as commercial CAM does) instead of at
    # feed. A retract becomes a rapid only where the stock proves it clear: it
    # leaves from where the last cut left the tool, empty space with only empty
    # space above it in a height field, and no whole-cell stock bound within
    # reach of the tool stands above it there (#430). A lift beside a wall the
    # cutter just cut feeds through that stock to the highest bound within
    # reach, and rapids the rest of the way (#441). A tool that leans or goes
    # round the part leaves along its own axis, at rapid from where the rays of
    # its DexelStockSpec stock show the way clear. False keeps every retract at
    # feed.
    rapid_retracts: bool = True
    # A lathe setup: its turning definition (camlib.turning.TurningSetup:
    # the part's profile and bore, the chuck, clearance and tolerance). Its
    # stock is a TurnStockSpec, its tools TurnToolSetting and its operations
    # the Turn* operations; initial_position_mm is (radius, 0, z), where the
    # first tool's controlled point starts. tool_change is then a
    # camlib.turning.TurnToolChange (None: every tool starts there too).
    turning: object | None = None
    initial_stock: object | None = None
    # Where a milling program ends (camlib.EndPosition): after the last
    # operation, a Z rapid until the spindle gauge line is at the stated
    # work Z, then an XY rapid when one is stated; checked, posted and
    # decoded like any move. None: the program ends where its last operation
    # stopped (no end move is assumed). A lathe setup ends at its turret
    # index position (initial_position_mm) and takes none.
    end_position: object | None = None
    # The machine turned so that the tool stands along this setup's +Z
    # (frame.z): a RotaryMachine. With a shared stock only. None: the part is
    # set up by hand.
    rotary: RotaryMachine | None = None
    # Machine X, Y, Z of the linear joints while the rotary joints turn to
    # this setup: clear of the part, its fixture and the turning table or
    # head. Required when the machine turns to it from the setup before.
    index_position_mm: tuple | None = None


@dataclass(frozen=True)
class RegenerationCache:
    directory: object
    max_entry_bytes: int = 64 * 1024 * 1024
    max_total_bytes: int = 1024 * 1024 * 1024

    def options(self, dependencies):
        return dict(
            directory=str(Path(self.directory).resolve()),
            max_entry_bytes=self.max_entry_bytes,
            max_total_bytes=self.max_total_bytes,
            dependencies=dict(dependencies),
        )


@dataclass(frozen=True)
class SetupResult:
    """What one setup of a job left: ``state``, the stock (``camlib.DexelStockState`` where the job's setups share one);
    ``part``, its check against the finished part (the ``"solid"`` record's report) or None; ``findings``, every check
    result that is not clear (``completed``, ``status``, ``findings``), as the export gate reads them; ``rotary``, the
    joint values it ran at (``CompiledSetup.rotary``)."""

    setup: str
    state: object
    part: dict | None = None
    findings: tuple = ()
    rotary: dict | None = None

    @property
    def status(self):
        """``"violation"``, ``"uncertain"`` or ``"clear"``: the worst of the findings."""
        statuses = {f["status"] for f in self.findings}
        return next((s for s in ("violation", "uncertain") if s in statuses), "clear")

    @property
    def proven(self):
        """Every move so far is proven not to cut the finished part."""
        moves = None if self.part is None else self.part["moves"]
        return moves is not None and not (moves["unproven"] or moves["gouges"] or moves["from_completed"])


def _checked(setup, updates, state, rotary):
    """Consume a run's updates into its ``SetupResult``, yielding each."""
    from .export import material_status

    part, findings = None, []
    for update in updates:
        if isinstance(update, VerificationUpdate):
            status, detail = update.status, None
            if update.kind == "material":
                report, proof = update.check["report"], update.check.get("sweep_proof")
                status = material_status(report, proof)
                detail = [report if proof is None else dict(report, sweep_proof=proof)]
            elif update.kind == "solid":
                part = update.check["report"]
            if status not in (None, "clear"):
                found = detail or list(update.findings())
                findings.append(dict(completed=update.completed, status=status, findings=found))
        yield update
    return SetupResult(setup, state().clone(), part, tuple(findings), rotary)


def _swarf_walls(definitions, tools, frame):
    """The swarf operations among ``definitions`` as a run's checks name them, to allow each one's certified deviation
    on its own walls."""
    return [
        dict(
            operation={k: v for k, v in definition.items() if k not in ('kind', 'part')},
            tool=tools[definition['tool']],
            frame=frame,
        )
        for definition in definitions
        if definition.get('kind') == 'swarf'
    ]


class _Drain:
    """Iterate a generator and keep what it returns (``result``)."""

    def __init__(self, generator):
        self._generator = generator
        self.result = None

    def __iter__(self):
        self.result = yield from self._generator


def _drained(generator):
    drain = _Drain(generator)
    for _ in drain:
        pass
    return drain.result


def _shown(updates, setup, state, places, rapid_mm_min, on_replay):
    """A replay's updates (``_checked``), each given to ``on_replay`` as a ``ReplayUpdate`` as it is made."""
    joints = rotary_joints(state.manifest)
    places = iter(places)
    on_replay(ReplayUpdate(setup, state))
    drain = _Drain(updates)
    for update in drain:
        if isinstance(update, Update):
            feed = update.motion['feed_mm_min']
            seconds = motion_seconds(update.motion, rapid_mm_min if feed is None else feed, joints)
            on_replay(ReplayUpdate(setup, state, update, next(places), seconds))
        else:
            on_replay(ReplayUpdate(setup, state, update))
        yield update
    return drain.result


def _given_change(config):
    """The setup's tool-change pose for a run that is given its moves: a stated retract is among them."""
    change = config.get('tool_change')
    return None if change is None else {k: v for k, v in change.items() if k != 'retract_gauge_z_mm'}


def _write_released(path, text):
    """Replace ``path`` with ``text`` whole, or leave it as it was."""
    target, temporary = Path(path), None
    try:
        with NamedTemporaryFile(
            mode="w", encoding="ascii", dir=target.parent, prefix=target.name + ".", suffix=".writing", delete=False
        ) as output:
            temporary = Path(output.name)
            output.write(text)
        temporary.replace(target)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _contact_options():
    from .verification import StockContactOptions

    return StockContactOptions()


@dataclass
class _Stretch:
    """Part of a setup of a program read back that one replay takes: its moves from ``start`` (setup coordinates), the
    tool ``mounted`` there, where each tool change in it puts the tip, and which of the setup's tool changes it begins
    with (None: none)."""

    start: tuple
    mounted: str | None
    first_change: int | None = None
    moves: list = _field(default_factory=list)
    poses: dict = _field(default_factory=dict)

    @property
    def tool_change(self):
        return dict(tips_mm=self.poses) if self.poses else None


def _stretches(written):
    """A setup of a program read back (``RotaryProgram.setups``), cut where a tool comes back to another place than
    its change left it before: a run declares one place for each tool."""
    here = _Stretch(tuple(written['start_mm']), written['start_tool'])
    out, tip, tool, changes = [here], here.start, here.mounted, 0
    for event in written['events']:
        if isinstance(event, Motion):
            here.moves.append(event)
            tip = tuple(event.curve.end)
        elif isinstance(event, ToolChange):
            pose = tuple(event.position_after_mm)
            again = event.tool == tool and pose != tip
            if again or here.poses.get(event.tool, pose) != pose:
                here = _Stretch(tip, None if again else tool, changes)
                out.append(here)
            here.poses[event.tool] = pose
            tip, tool, changes = pose, event.tool, changes + 1
    return out


def _changes_tool(check):
    return any(e['kind'] == 'tool_change' for e in check['control_effects'] or ())


class _Records:
    """The posted lines and checked records of a stretch of a program, read out of its chunks a few at a time: read
    whole, half a million blocks are gigabytes. ``places``: the first line of each record that moves."""

    def __init__(self, chunks, numbers, lines, places):
        self._chunks, self._numbers, self._lines, self.places = chunks, numbers, lines, places

    def parts(self, size=64):
        """(lines, checked records) in order, ``size`` records at a time with every line up to their last; the last with
        all that are left."""
        first, end = self._numbers
        low, high = self._lines
        lines, checked, left = [], [], end - first
        chunks = iter(self._chunks)

        def more():
            chunk = next(chunks, None)
            if chunk is None:
                return False
            at, chunk = chunk
            data = chunk.data
            lines.extend(n for n in data['lines'] if low <= n['number'] < high)
            checked.extend(data['checked'][max(first - at, 0) : max(end - at, 0)])
            return True

        while True:
            while len(checked) < size and more():
                pass
            part = checked[:size]
            del checked[:size]
            left -= len(part)
            if left <= 0:
                while more():
                    pass
                yield lines, part
                return
            last = max(c['line_interval'][1] for c in part)
            while (not lines or lines[-1]['number'] < last) and more():
                pass
            now, lines[:] = [n for n in lines if n['number'] <= last], [n for n in lines if n['number'] > last]
            yield now, part


def _cut_records(chunks, changes):
    """The records of a setup for each of its stretches: a new one at each of its tool changes numbered in
    ``changes``."""
    starts, firsts, held = [0], [0], []
    places, movers, seen, count = array('q'), array('q'), 0, 0
    for chunk in chunks:
        held.append((count, chunk))
        for check in chunk.data['checked']:
            line = check['line_interval'][0]
            if _changes_tool(check):
                if seen in changes:
                    starts.append(count)
                    firsts.append(line)
                seen += 1
            if check['motion'] is not None:
                places.append(line)
                movers.append(count)
            count += 1
    out = []
    begins = [at for at, _ in held]
    for a, b, low, high in zip(starts, [*starts[1:], count], firsts, [*firsts[1:], math.inf]):
        # From the chunk its first record is in (the first of all: what comes before any record too).
        start = bisect_right(begins, a) - 1 if a else 0
        mine = held[start : None if high == math.inf else bisect_right(begins, b)]
        out.append(_Records(mine, (a, b), (low, high), places[bisect_left(movers, a) : bisect_left(movers, b)]))
    return out


def _opening(chunks, changes, most=64):
    """The first lines and checked records of a program, to its first cut, and no more than ``most`` nor past where its
    second stretch begins."""
    lines, checked, seen = [], [], 0
    for chunk in chunks:
        data = chunk.data
        lines += data['lines']
        for check in data['checked']:
            if _changes_tool(check):
                if seen in changes:
                    break
                seen += 1
            checked.append(check)
            if len(checked) == most or (check['motion'] or {}).get('kind', 'rapid') not in _OVER:
                break
        else:
            continue
        break
    last = max((c['line_interval'][1] for c in checked), default=0)
    return [n for n in lines if n['number'] <= last], checked


def _first_avoid(config):
    """The avoid areas of a setup's first operation, which a second run's way to its start keeps out of."""
    first = next(iter(config.get('operations') or ()), {})
    return list((first.get('limits') or {}).get('avoid') or ())


class _MachineReplay:
    """The program as read back against the machine's bodies (``Machine.crash_model``), setup after setup."""

    def __init__(self, definition, avoid=()):
        self._definition = definition
        self._avoid = avoid
        self._model = definition['machine'].get('crash_model')
        self._session = None
        self._motions = 0
        self._stopped = None

    def setup(self, manifest, records):
        """The next stretch: the ``manifest`` of its stock run and its ``_Records``."""
        if self._model is None or self._stopped is not None:
            return
        if self._session is None:
            # Configuration errors are actionable errors, never clear results.
            self._session = native.MachineCrashSession(
                json.dumps(self._model, allow_nan=False), manifest, json.dumps(self._definition, allow_nan=False)
            )
            if self._avoid:
                self._session.keep_off(json.dumps(self._avoid, allow_nan=False))
        else:
            self._run(lambda: self._session.next_setup(manifest))
        for lines, checked in records.parts():
            data = json.dumps(dict(lines=lines, checked=checked), allow_nan=False, separators=(',', ':'))
            self._run(lambda data=data: self._session.push(data))
            self._motions += sum(c['motion'] is not None for c in checked)

    def _run(self, step):
        if self._stopped is None:
            try:
                step()
            except ValueError as error:
                self._stopped = str(error)

    def finish(self):
        if self._model is None:
            from .export import unchecked_machine

            return unchecked_machine()
        if self._stopped is None:
            try:
                return json.loads(self._session.finish(self._motions))
            except ValueError as error:
                self._stopped = str(error)
        return json.loads(self._session.incomplete(self._stopped))


def _turn_meets(setup, config, written, executable):
    """``multiaxis_post.meets_again`` of a program written in memory."""
    from .multiaxis_post import meets_again, turns_back
    from .simulation import Simulation

    definition, ends = written.chunks[0][0].data['definition'], written.ends
    if not turns_back(ends):
        return 0, 0
    stretches = _stretches(written.setups[0])
    lines, checked = _opening(written.chunks[0], {s.first_change for s in stretches[1:]})
    data = json.dumps(dict(lines=lines, checked=checked), allow_nan=False)
    checks = dict(config.get('verification') or dict(scene=None), material=[], solid=None)
    checks['stock_contact'] = checks.get('stock_contact') or _plain(_contact_options())
    options = {k: config[k] for k in ('stock', 'revision', 'sweep', 'indexed')}
    if stretches[0].moves:
        axis = _start_axis(setup, stretches[0].moves[0])
        if axis is not None:
            options['indexed'] = dict(config['indexed'], start_axis=axis)
    with Simulation(
        tools=_joined(config['tools']),
        initial_position_mm=stretches[0].start,
        verification=checks,
        tool_change=stretches[0].tool_change,
        executable=executable,
        **options,
    ) as sim:
        manifest = sim.manifest_frame.payload.tobytes().decode()

    def opened():
        session = native.MachineCrashSession(
            json.dumps(definition['machine']['crash_model'], allow_nan=False), manifest, json.dumps(definition)
        )
        avoid = _first_avoid(config)
        if avoid:
            session.keep_off(json.dumps(avoid, allow_nan=False))
        session.push(data)
        return session

    return meets_again(ends, opened)


# The moves that come before a program's first cut.
_OVER = ('rapid', 'shift', 'retract')


def _planning_verification(config):
    """Checks the planning Simulation in Setup.post still needs on its manifest.

    OperationEvents discards every verification frame and PostedRun runs all
    configured checks authoritatively on the posted program; keep only the
    checks StreamManifest requires for r_plane_travel or supplied_toolpath.
    """
    verif = config.get('verification')
    if not isinstance(verif, dict):
        return verif
    ops = config.get('operations') or ()
    need_r_plane = any(isinstance(op, dict) and op.get('kind') == 'drilling' and op.get('r_plane_travel') for op in ops)
    need_supplied = any(isinstance(op, dict) and op.get('kind') == 'supplied_toolpath' for op in ops)
    # A spot in a side the block is tilted for is held to the finished part's face there.
    aslant = any(0 < abs(v) < 1 for v in ((config.get('indexed') or {}).get('frame') or {}).get('z', ()))
    need_part = aslant and verif.get('solid') is not None
    need_part = need_part and any(isinstance(op, dict) and op.get('preparation') for op in ops)
    if not need_r_plane and not need_supplied and not need_part:
        return None
    kept = {}
    if need_part:
        kept['solid'] = verif['solid']
    if need_r_plane and verif.get('scene') is not None:
        kept['scene'] = verif['scene']
    if verif.get('stock_contact') is not None:
        kept['stock_contact'] = verif['stock_contact']
    return kept or None


def _start_axis(setup, motion):
    """Which way the tool points as a posted setup's first move starts, in the setup's coordinates; None along +Z."""
    axis = motion.axis
    if axis is None:
        return None
    if hasattr(axis, 'start'):
        return tuple(axis.start)
    kinematics = setup.config['indexed']['machine']['kinematics']
    part = native.kinematics_axis(json.dumps(kinematics), list(axis.from_rad))
    f = setup.frame
    return tuple(sum(a * b for a, b in zip(row, part)) for row in (f.x, f.y, f.z))


@dataclass(frozen=True)
class CompiledSetup:
    id: str
    _config_json: str
    frame: WorkFrame
    _dependencies: tuple
    _provenance_json: str
    # In a job with a shared stock: the setup whose stock this one starts
    # from (None: the whole box), and the rotary joints it runs at.
    starts_after: str | None = None
    _rotary_json: str = "null"

    @property
    def config(self):
        return self._read()

    @property
    def dependencies(self):
        return dict(self._dependencies)

    @property
    def provenance(self):
        return tuple(json.loads(self._provenance_json))

    @property
    def rotary(self):
        """The rotary joints this setup runs at, and why (docs/operations/setups.md):
        ``rotary_deg``, ``index_time_s`` from the setup before, the machine X, Y, Z range over its stock
        (``linear_mm``) and whether that whole range is inside the travel (``whole_stock_in_travel``), the turn of its
        X from machine X (``x_turn_deg``), and in ``others`` the solutions not taken, each with its ``reason``. None
        without a rotary machine."""
        return json.loads(self._rotary_json)

    def with_config(self, config):
        """This setup with another configuration (``config``, changed): its frame, CAD sources, place on the job's
        shared stock and rotary joints stay. The configuration is checked when the setup runs, as any is."""
        return replace(self, _config_json=dumps(config, allow_nan=False))

    def to_dict(self):
        """All of it as plain data, for ``from_dict``: to compile in one process and run in another.
        ``camlib.jobs.dumps`` writes it without reading out a large mesh's numbers, as ``json.dumps`` would."""
        return dict(
            id=self.id,
            config=self.config,
            frame={k: list(getattr(self.frame, k)) for k in ('origin_mm', 'x', 'y', 'z')},
            dependencies=[list(d) for d in self._dependencies],
            provenance=list(self.provenance),
            starts_after=self.starts_after,
            rotary=self.rotary,
        )

    @classmethod
    def from_dict(cls, data):
        """A setup as ``to_dict`` gives it, ``json`` in between or not. Its configuration is checked when it runs."""
        data = dict(data)
        fields = ('id', 'config', 'frame', 'dependencies', 'provenance', 'starts_after', 'rotary')
        if set(data) != set(fields):
            raise ValueError(f"a compiled setup has the fields {', '.join(fields)}")
        if data['starts_after'] is not None:
            _identifier(data['starts_after'])
        dependencies = tuple(tuple(d) for d in data['dependencies'])
        if any(len(d) != 2 or not all(isinstance(v, str) for v in d) for d in dependencies):
            raise ValueError('dependencies are pairs of texts: a CAD source and its digest')
        return cls(
            _identifier(data['id']),
            dumps(data['config'], allow_nan=False),
            WorkFrame(**{k: tuple(v) for k, v in data['frame'].items()}),
            dependencies,
            json.dumps(list(data['provenance']), allow_nan=False),
            data['starts_after'],
            json.dumps(data['rotary'], allow_nan=False),
        )

    def _read(self):
        """The configuration, the caller's own but for its meshes' numbers, which stay in its text."""
        held = self.__dict__.get('_parted')
        if held is None:
            held = parted(self._config_json)
            object.__setattr__(self, '_parted', held)
        return joined(*held)

    def simulation_options(self, cache=None, *, stock_before=None):
        """The ``Simulation`` arguments of this setup. ``stock_before``: what the setup it starts after left
        (``JobRun.results``, or a finished ``DexelStockState`` of it)."""
        # A fresh plain-JSON object: one parse of the compiled configuration.
        result = self._read()
        if cache is not None:
            result['regeneration'] = cache.options(self.dependencies)
        if self.starts_after is None:
            if stock_before is not None:
                raise ValueError(f'setup {self.id!r} starts from its own stock')
            return result
        if stock_before is None:
            raise ValueError(
                f'setup {self.id!r} starts from the stock setup {self.starts_after!r} leaves: give it '
                '(stock_before=JobRun.results[...]), or run the job (Job.regenerate, Job.record, Job.post)'
            )
        before = stock_before if isinstance(stock_before, SetupResult) else SetupResult(None, stock_before)
        result['indexed']['stock_before'] = before.state.carried()
        solid = (result.get('verification') or {}).get('solid')
        if solid is not None:
            solid['history_proven'] = before.proven and before.part['history_proven']
        return result

    def program_header(self):
        from .tools import ToolAssembly

        # Header fields only, read from one cached parse (read-only here).
        c = self.__dict__.get('_header_config')
        if c is None:
            full = self.config
            c = dict(
                revision=full['revision'],
                tools=full['tools'],
                initial_position_mm=full['initial_position_mm'],
                sweep=dict(tolerance_mm=full['sweep']['tolerance_mm']),
            )
            object.__setattr__(self, '_header_config', c)
        return Program(
            self.id,
            c['revision'],
            tuple(ToolAssembly.from_dict(t) for t in c['tools']),
            tuple(c['initial_position_mm']),
            (),
            tolerance_mm=c['sweep']['tolerance_mm'],
            frame=self.frame,
        )

    def taper_section(self, chunk, *, motion_index, profile_segment, nose_radius_range_mm, z_mm):
        """Radial reach of one decoded round-insert finishing cut at drawing station Z.

        Indices are zero based: motion_index within chunk.motions, profile_segment
        within this operation's outside or bore profile. Errors are radial mm
        relative to the straight drawing segment at Z. The query covers only
        the interior flank of this move. See docs/operations/turning-tools.md.
        """
        from ._buffers import native

        config = self.config
        if "turning" not in config:
            raise ValueError("taper sections require a turning setup")
        identity = chunk.data["identity"]
        if identity["program_id"] != self.id or identity["revision"] != config["revision"]:
            raise ValueError("decoded chunk belongs to a different setup or revision")
        motions = chunk.motions
        if not isinstance(motion_index, int) or not 0 <= motion_index < len(motions):
            raise ValueError("motion_index must select a decoded motion in this chunk")
        motion = motions[motion_index]
        radius, error = native.turning_taper_section(
            json.dumps(config["turning"]),
            json.dumps(motion.to_dict()["motion"]),
            profile_segment,
            nose_radius_range_mm,
            z_mm,
        )
        return dict(motion_id=motion.id, z_mm=z_mm, radius_mm=tuple(radius), radial_error_mm=tuple(error))

    def insert_range_bounds(self, chunks, ranges):
        """What this setup's posted program does with every insert of a range.

        ``chunks``: the whole program, as decoded from the checked post, in
        order. ``ranges``: ``camlib.TurnInsertRange`` by tool id. Returns a dict:

        - ``moves``: for each decoded move, ``stock`` (its cells' new bounds,
          which hold for every insert of the range) and, for a tool with a
          range, ``gouge_mm`` and ``part_clearance_mm`` as [least, most] over the
          range, the least ``holder_clearance_mm`` and ``chuck_clearance_mm``,
          and the most ``rub_mm``, ``holder_rub_mm``, ``beyond_edges_mm`` and
          ``rapid_contact_mm``; ``surfaces``, the deviation from the drawing a
          cut along one of its lines or arcs leaves ([least, most], positive:
          metal left); ``findings``, what an insert of the range can do that
          the setup does not allow, in words. None: nothing to measure.
        - ``stock``: the stock left, as a run's ``stock()``; ``material``: it
          against the part.
        - ``ranges``: what was declared; ``admitted``: no move has findings.

        Nothing is planned, posted or allowed by this. A tool without a range,
        or with one of no width, gives the ordinary replay's stock changes and
        refusals. See docs/insert-ranges.md.
        """
        from ._buffers import native

        config = self.config
        if "turning" not in config:
            raise ValueError("insert ranges are a turning setup's")
        if not ranges:
            raise ValueError("give at least one tool's camlib.TurnInsertRange, by tool id")
        motions = []
        for chunk in chunks:
            identity = chunk.data["identity"]
            if identity["program_id"] != self.id or identity["revision"] != config["revision"]:
                raise ValueError("decoded chunk belongs to a different setup or revision")
            motions.extend(motion.to_dict()["motion"] for motion in chunk.motions)
        radius, _, z = config["initial_position_mm"]
        return json.loads(
            native.turning_insert_range(
                self.id,
                json.dumps(config["turning"]),
                json.dumps(config["stock"]),
                [radius, z],
                json.dumps(motions),
                json.dumps({tool: limits.to_dict() for tool, limits in ranges.items()}),
            )
        )

    def post(self, *, machine, cache=None, stock_before=None, **options):
        """Post this immutable snapshot through the ordinary checked run."""
        from .posted import PostedRun, OperationEvents, check_tool_change_pose

        given = dict(options, cache=cache, stock_before=stock_before)
        config = self.simulation_options(cache, stock_before=stock_before)
        header = self.program_header()
        if 'indexed' in config:
            # The program is this setup's alone: turning the machine to the
            # next one is that one's, written by the post.
            config['indexed'].pop('next', None)
            config['indexed'].pop('mounted_tool', None)
            asked = machine
            machine = self._machine(machine)
            if self.rotary is not None:
                options['write_again'] = self._write_again(asked, machine, given)
            if self.rotary is None:
                header, machine = self._set_up_by_hand(header, machine)
            options['indexed'] = config['indexed']
            options['planned_tool_change'] = _given_change(config)
        check_tool_change_pose(machine, config)
        if 'initial_stock' in options and _plain(options['initial_stock']) != config.get('initial_stock'):
            raise ValueError('posted initial stock differs from the compiled setup')
        plan_config = dict(config)
        plan_verif = _planning_verification(config)
        if plan_verif is None:
            plan_config.pop('verification', None)
        else:
            plan_config['verification'] = plan_verif
        if config.get('verification') is not None and plan_verif != config.get('verification'):
            from .simulation import _stream_error, simulation_manifest

            check_manifest = simulation_manifest(
                config['stock'],
                config['tools'],
                revision=config['revision'],
                initial_position_mm=config['initial_position_mm'],
                sweep=config['sweep'],
                operations=config.get('operations', ()),
                verification=config['verification'],
                tool_change=config.get('tool_change'),
                rapid_retracts=config.get('rapid_retracts', True),
                turning=config.get('turning'),
                initial_stock=config.get('initial_stock'),
                end_position=config.get('end_position'),
                indexed=config.get('indexed'),
            )
            cancel = options.get('cancel')
            try:
                native.check_before_planning(dumps(check_manifest, allow_nan=False, separators=(',', ':')), cancel)
            except ValueError as error:
                if cancel is not None and cancel.is_cancelled():
                    # As PostEngine says it of any other batch.
                    raise ValueError('post cancelled; nothing was planned') from None
                # What the planning run, with these checks, writes as it stops.
                raise _stream_error(f'simulation stream: {error}') from None
        simulation = Simulation(**plan_config, executable=options.get('executable'))
        source = OperationEvents(
            simulation,
            reuse_active_tool=True,
            on_operation=options.pop('on_operation', None),
            on_progress=options.pop('on_progress', None),
            progress_interval_s=options.pop('progress_interval_s', 0.25),
        )
        try:
            options.setdefault('verification', config.get('verification'))
            options.setdefault('sweep', config['sweep'])
            options.setdefault('avoid', _first_avoid(config))
            if 'initial_stock' in config:
                options['initial_stock'] = config['initial_stock']
            if 'turning' in config:
                options['turning'] = config['turning']
            return PostedRun(header, source, machine=machine, stock=config['stock'], **options)
        except BaseException:
            source.close()
            raise

    def _write_again(self, asked, machine, given):
        """(where else a program of this setup may name its rotary joints, how to write it with one of those places), for
        ``PostedRun``: where the program ends is known only once it is written, and it is planned again for that alone.
        None where the place is stated, or nothing would check it. ``asked``: the machine as it was given."""
        from .multiaxis_post import turn_places
        from .postprocessor import RotarySetup

        if machine.crash_model is None or machine.rotary_setup.opening is not None:
            return None
        # Told once, of the first plan.
        given = {k: v for k, v in given.items() if k != 'on_operation'}

        def write(place, cancel):
            again = replace(asked, rotary_setup=replace(asked.rotary_setup or RotarySetup(), opening=place))
            return self.post(machine=again, **{**given, 'cancel': cancel})

        return lambda ends: turn_places(machine, machine.rotary_setup.index_position_mm, ends), write

    def _machine(self, machine):
        """The post's machine turned to this setup, at the joint values the job solved."""
        rotary, declared = self.rotary, getattr(machine, 'kinematics', None)
        if (rotary is None) != (declared is None):
            raise ValueError(
                f'setup {self.id!r} is planned '
                + ('without' if rotary is None else 'with')
                + ' rotary joints and the machine posted for is declared '
                + ('without' if declared is None else 'with')
                + ' them: state the same kinematics in Setup.rotary and Machine.kinematics'
            )
        if rotary is None:
            return machine
        if _plain(declared) != self.config['indexed']['machine']['kinematics']:
            raise ValueError(
                f'setup {self.id!r}: Machine.kinematics differs from the kinematics the setup was planned for '
                '(Setup.rotary)'
            )
        turned = self._rotary_setup(machine.rotary_setup)
        index = turned.index_position_mm
        if turned.opening == 'none' and index is not None and self._starts_at_index(machine.kinematics, index):
            # It names no joint there, and is planned from there all the same (as `Job.post_program`).
            turned = replace(turned, goes_to_index=True)
        return replace(machine, rotary_setup=turned)

    def _set_up_by_hand(self, header, machine):
        """The program and its machine where the operator has turned the part: this setup's Z is up, so the program is an
        ordinary one in the setup's own coordinates. Where they lie in the part is the shared stock's to know (the
        ``indexed`` frame of its replay and of the machine check)."""
        own = WorkFrame()
        if machine.frame not in (own, self.frame):
            raise ValueError(
                f'setup {self.id!r} and Machine.frame differ: the part is turned by hand to this setup, so leave '
                'Machine.frame out, or give it the setup\'s own frame'
            )
        return replace(header, frame=own), replace(machine, frame=own)

    def _starts_at_index(self, kinematics, position):
        """Whether the setup is planned from where the spindle stands at that index position: the tip of one of its
        tools is at its start there."""
        f, start = self.frame, self.config['initial_position_mm']
        tip = tuple(o + sum(v * axis[k] for v, axis in zip(start, (f.x, f.y, f.z))) for k, o in enumerate(f.origin_mm))
        at = tuple(self.rotary['rotary_deg'])
        # A micrometre: what a start and an index position given in thousandths may differ by.
        return any(
            math.dist(kinematics.linear(tip, at, t['gauge_length_mm']), position) <= 1e-3 for t in self.config['tools']
        )

    def _rotary_setup(self, stated=None):
        from .postprocessor import RotarySetup

        stated, rotary = stated or RotarySetup(), self.rotary
        return replace(
            stated,
            rotary_deg=tuple(rotary['rotary_deg']),
            index_position_mm=stated.index_position_mm or rotary['index_position_mm'],
        )


@dataclass(frozen=True)
class CompiledJob:
    id: str
    revision: str
    setups: tuple

    def setup(self, id):
        return next(s for s in self.setups if s.id == id)

    def before(self, id):
        """The job as far as the setup before ``id``."""
        at = [s.id for s in self.setups].index(id)
        return CompiledJob(self.id, self.revision, self.setups[:at])


def _finite(values, what):
    """Any number of items, but a finite collection: an endless iterator is
    refused instead of being consumed (and nothing is ever truncated)."""
    if not isinstance(values, (list, tuple)):
        raise TypeError(f"{what} must be a list or tuple (a finite collection)")
    return tuple(values)


def _joined(tools):
    """Tools of several setups by id; one id is one assembly."""
    out = {}
    for tool in tools:
        data = _plain(tool)
        if out.setdefault(data['id'], data) != data:
            raise ValueError(f"the setups declare tool {data['id']!r} differently: one id is one assembly")
    return list(out.values())


# What refuses a floor below the stock it cuts as it is planned (src: roughing, pocket, contour, slot, waterline).
_FLOORED = frozenset(
    ('Roughing', 'RestRoughing', 'Pocket', 'RestPocket', 'AdaptivePocket', 'Contour', 'TrochoidalSlot', 'Waterline')
)


@dataclass(frozen=True)
class Job:
    """``setups`` in the order they are run. With ``stock`` (a ``camlib.DexelStockSpec`` in the part's coordinates)
    they share one stock: each ``Setup.frame`` places its setup in the part, its z the tool axis, and each starts from
    exactly what the ones before it left. ``part`` (``camlib.SolidCheck``, the finished part in the same coordinates)
    then has every move proven against it and the finished stock compared with it, once, at the end."""

    id: str
    revision: str
    setups: tuple
    stock: object | None = None
    part: object | None = None

    def check_ids(self):
        """Refuses an id or a revision ``compile`` would, with its words, for a job that cannot be compiled yet (a setup
        without operations)."""
        self._check_name()
        seen = set()
        for setup in _finite(self.setups, "job setups"):
            self._check_setup_id(setup, seen)

    def _check_name(self):
        _identifier(self.id)
        if not isinstance(self.revision, str) or not 0 < len(self.revision.encode()) <= 400:
            raise ValueError("job revision requires 1..400 UTF8 bytes")

    @staticmethod
    def _check_setup_id(setup, seen):
        _identifier(setup.id)
        if setup.id in seen:
            raise ValueError("duplicate setup id")
        seen.add(setup.id)

    def rotary_places(self):
        """The rotary joints each setup will run at, as ``CompiledSetup.rotary`` has them, before anything is compiled:
        for a start, an index position or a tool change that depends on them. None for a setup without a rotary
        machine. What ``compile`` refuses about a setup's place, this refuses."""
        setups = _finite(self.setups, "job setups")
        shared = self._shared(setups)
        return tuple(None if shared is None else self._rotary_choice(s, shared[k]) for k, s in enumerate(setups))

    def _shared(self, setups):
        """Each setup's place on the shared stock: its planning grid and rotary joints, chosen in order."""
        from .simulation import DexelStockSpec, StockSpec

        if self.stock is None:
            for setup in setups:
                if setup.rotary is not None or setup.index_position_mm is not None or setup.stock is None:
                    raise ValueError(
                        f"setup {setup.id!r}: a setup on a rotary machine, or without its own stock, cuts the stock "
                        "its job's setups share: give Job(stock=DexelStockSpec(...)) in the part's coordinates"
                    )
            if self.part is not None:
                raise ValueError(
                    "Job(part=...) is compared with the stock the setups share: give Job(stock=DexelStockSpec(...))"
                )
            return None
        if not isinstance(self.stock, DexelStockSpec):
            raise TypeError("a job's shared stock is a DexelStockSpec, in the part's coordinates")
        requests, arrives = [], None
        for setup in setups:
            if setup.turning is not None or setup.initial_stock is not None:
                raise ValueError(
                    f"setup {setup.id!r}: a lathe setup, or one with its own blank, shares no stock (give the blank to Job(stock=...))"
                )
            if setup.stock is not None and (not isinstance(setup.stock, StockSpec) or setup.stock.mesh is not None):
                raise ValueError(
                    f"setup {setup.id!r}: the job's stock is shared; leave the setup's stock None, or give the grid it "
                    "plans on (a StockSpec box in the setup's coordinates, over the whole stock)"
                )
            if self.part is not None and getattr(setup.verification, "solid", None) is not None:
                raise ValueError(f"setup {setup.id!r}: the finished part is the job's (Job(part=...)), not the setup's")
            if setup.rotary is not None and not isinstance(setup.rotary, RotaryMachine):
                raise TypeError("Setup.rotary is a camlib.RotaryMachine")
            request = dict(
                id=setup.id,
                frame=_plain(setup.frame),
                start_mm=tuple(setup.initial_position_mm),
                gauges_mm=sorted({_plain(t)['gauge_length_mm'] for t in setup.tools}),
            )
            # The tools whose tip is at the start: the one the setup before leaves in the spindle, and the first one
            # used unless its change puts it elsewhere. No other tool has to reach it.
            lengths = {t['id']: t['gauge_length_mm'] for t in map(_plain, setup.tools)}
            nodes = _finite(setup.operations, "setup operations")
            used = [getattr(e.operation if isinstance(e, OperationNode) else e, 'tool', None) for e in nodes]
            used = [getattr(t, 'id', t) for t in used]
            if used and used[0] in lengths and used[-1] in lengths:
                first = lengths[used[0]]
                in_place = isinstance(setup.tool_change, ToolChangeInPlace)
                stays = setup.tool_change is None or in_place
                request['start_gauges_mm'] = sorted(
                    {first} if in_place or arrives is None else {arrives, first} if stays else {arrives}
                )
                arrives = lengths[used[-1]]
            if setup.stock is not None:
                request['view'] = _plain(setup.stock)
            if setup.rotary is not None:
                request['rotary'] = setup.rotary._request()
            if setup.index_position_mm is not None:
                request['index_position_mm'] = tuple(setup.index_position_mm)
            requests.append(request)
        choices = json.loads(
            native.plan_indexed_setups(json.dumps(dict(stock=self.stock.to_dict(), setups=requests), allow_nan=False))
        )
        # The setups are planned one after the other: a depth the last one can't have is said before the first is, not after.
        for setup, choice in zip(setups, choices):
            bottom = choice['view']['min_mm'][2]
            for node in setup.operations:
                operation = node.operation if isinstance(node, OperationNode) else node
                floor = getattr(operation, 'floor_z_mm', None) if type(operation).__name__ in _FLOORED else None
                if floor is not None and floor < bottom:
                    raise ValueError(
                        f"setup {setup.id!r}, operation {operation.id}: floor_z_mm {floor:g} is below the stock bottom "
                        f"{bottom:g}; raise floor_z_mm"
                    )
        return choices

    def _indexed(self, setups, choices, k):
        """Setup ``k``'s place in its run's manifest (``stock_before`` is known when it runs)."""
        setup, choice = setups[k], choices[k]
        out = dict(frame=_plain(setup.frame), view=choice['view'])
        if choice['rotary'] is not None:
            out['machine'] = setup.rotary._manifest(choice['rotary']['rotary_rad'])
        if choice['indexed']:
            # The tool the setup before leaves in the spindle, where this one goes on with it: not changed again.
            left, first = (
                e.operation if isinstance(e, OperationNode) else e
                for e in (setups[k - 1].operations[-1], setup.operations[0])
            )
            held, wanted = ((getattr(o.tool, 'id', o.tool), o.tool_number, o.length_register) for o in (left, first))
            if held == wanted:
                out['mounted_tool'] = held[0]
        if k + 1 < len(setups) and choices[k + 1]['indexed']:
            after = setups[k + 1]
            out['next'] = dict(
                setup=after.id,
                frame=_plain(after.frame),
                rotary_rad=choices[k + 1]['rotary']['rotary_rad'],
                index_position_mm=tuple(after.index_position_mm),
                start_mm=tuple(after.initial_position_mm),
            )
            if isinstance(after.tool_change, ToolChangeInPlace) and after.operations:
                entry = after.operations[0]
                first = _plain(entry.operation if isinstance(entry, OperationNode) else entry)['tool']
                gauges = {t['id']: t['gauge_length_mm'] for t in map(_plain, after.tools)}
                if first in gauges:
                    out['next']['first_gauge_mm'] = gauges[first]
        return out

    @staticmethod
    def _rotary_choice(setup, choice):
        rotary = choice['rotary']
        if rotary is None:
            return None
        n = len(setup.rotary.kinematics.joints)

        def degrees(values):
            return [math.degrees(v) for v in values[:n]]

        return dict(
            rotary_deg=degrees(rotary['rotary_rad']),
            index_time_s=rotary['index_time_s'],
            linear_mm=rotary['linear_mm'],
            whole_stock_in_travel=rotary['whole_stock_in_travel'],
            x_turn_deg=math.degrees(rotary['x_turn_rad']),
            index_position_mm=None if setup.index_position_mm is None else list(setup.index_position_mm),
            others=[
                dict(
                    rotary_deg=degrees(o['rotary_rad']),
                    index_time_s=o['index_time_s'],
                    linear_mm=o['linear_mm'],
                    reason=o['reason'],
                )
                for o in rotary['others']
            ],
        )

    def compile(self):
        self._check_name()
        setups = _finite(self.setups, "job setups")
        if not setups:
            raise ValueError("job requires at least one setup")
        # Refused here, before anything runs: a tool axis the machine cannot
        # reach, a setup outside its travel.
        shared = self._shared(setups)
        seen = set()
        compiled = []
        snapshot = []
        # The swarf operations of the setups before, on a shared stock.
        swarfed = []
        for setup in setups:
            self._check_setup_id(setup, seen)
            source_list = _finite(setup.sources, "setup sources")
            if any(not isinstance(s, CadSource) for s in source_list):
                raise ValueError("setup sources must be CAD snapshots")
            sources = {s.id: s for s in source_list}
            if len(sources) != len(source_list):
                raise ValueError("duplicate CAD source ids")
            tools = tuple(_plain(t) for t in _finite(setup.tools, "setup tools"))
            if not tools:
                raise ValueError("setup requires at least one tool")
            lathe = setup.turning is not None
            if lathe:
                from .turning import TurnToolChange

                lathe_change = setup.tool_change is None or isinstance(setup.tool_change, TurnToolChange)
            if lathe and (
                setup.avoid
                or setup.contain is not None
                or setup.verification is not None
                or not lathe_change
                or setup.initial_stock is not None
            ):
                raise ValueError(
                    "a lathe setup checks every move against its part, bore, chuck and stock; "
                    "milling limits, checks and tool-change poses do not apply "
                    "(a lathe's tool change is a camlib.turning.TurnToolChange)"
                )
            if not lathe and type(setup.tool_change).__name__ == "TurnToolChange":
                raise ValueError("a TurnToolChange is a lathe setup's tool change (Setup(turning=...))")
            if lathe and setup.end_position is not None:
                raise ValueError(
                    "a lathe setup already ends at its turret index position: after the last operation the tool "
                    "returns to initial_position_mm; an end position (a milling spindle's gauge Z and XY) does not apply"
                )
            toolmap = {(t['tool']['id'] if lathe else t['id']): t for t in tools}
            if len(toolmap) != len(tools):
                raise ValueError("duplicate tool id")
            stock = _plain(setup.stock if shared is None else self.stock)
            frame = _plain(setup.frame)
            nodes = _finite(setup.operations, "setup operations")
            if not nodes:
                raise ValueError("setup requires at least one operation")
            definitions = []
            semantic_operations = []
            authored_digests = {}
            dependencies = {}
            provenance = []
            for entry in nodes:
                node = entry if isinstance(entry, OperationNode) else OperationNode(entry)
                definition = _plain(node.operation)
                rotary = getattr(setup, 'rotary', None)
                if rotary is not None:
                    from .multiaxis import on_machine

                    start = shared[len(compiled)]['rotary']['rotary_rad']
                    definition = on_machine(definition, rotary.kinematics, frame, start, rotary.crash_model)
                id = _identifier(definition['id'])
                from .limits import merged

                limits = None if lathe else merged(setup.contain, setup.avoid, node.limits)
                if lathe and node.limits is not None:
                    raise ValueError("turning operations take no milling limits")
                if lathe and definition.get('kind') == 'supplied_toolpath':
                    raise ValueError(
                        f"supplied toolpath {id}: a supplied toolpath is three-axis milling; a lathe setup "
                        "runs only its Turn* operations, whose moves the turning planner checks as it makes them"
                    )
                if limits is not None:
                    if definition.get('kind') in ('swarf', 'multiaxis_finish', 'multiaxis_contour'):
                        raise ValueError(
                            f"{id}: an avoid area or a containment is a region of the setup's XY plane, which says "
                            "nothing of a tool that leans: give what to keep off as the operation's part=, or as "
                            "bodies of the machine (camlib.machine.MachineModel), and put this operation in a setup "
                            "without them"
                        )
                    if 'limits' in definition:
                        raise ValueError(
                            "give limits with OperationNode(limits=...) or the setup, not in the operation"
                        )
                    definition['limits'] = _plain(limits)
                if id in dependencies:
                    raise ValueError("duplicate operation id")
                if definition['tool'] not in toolmap:
                    raise ValueError("operation references unknown tool")
                selected = tuple(sources) if node.sources is None else _finite(node.sources, "operation sources")
                if len(set(selected)) != len(selected) or any(s not in sources for s in selected):
                    raise ValueError("unknown/duplicate CAD source dependency")
                parents = _finite(node.depends_on, "operation dependencies")
                if len(set(parents)) != len(parents) or any(p not in dependencies for p in parents):
                    raise ValueError(
                        "explicit dependencies must name distinct preceding operations (no cycles/forward links)"
                    )
                source_provenance = {s: sources[s].provenance() for s in selected}
                for field in ('region', 'surface'):
                    if field in definition:
                        definition[field].setdefault('source', {})
                        if definition[field]['source'] is None:
                            definition[field]['source'] = {}
                        if not isinstance(definition[field]['source'], dict):
                            definition[field]['source'] = {'authored_source': definition[field]['source']}
                        definition[field]['source']['job_sources'] = source_provenance
                base_inputs = dict(
                    tool=toolmap[definition['tool']],
                    stock=stock,
                    frame=frame,
                    sources={s: sources[s].semantic() for s in selected},
                )
                if setup.initial_stock is not None:
                    base_inputs['initial_stock'] = _plain(setup.initial_stock)
                if shared is not None:
                    base_inputs['view'] = shared[len(compiled)]['view']
                external = None
                if node.inputs is not None:
                    external = _plain(node.inputs)
                    if len(json.dumps(external, allow_nan=False).encode()) > 65536:
                        raise ValueError("operation external inputs exceed 64 KiB")
                    base_inputs['external'] = external
                cleaned_op = _geometry_inputs(definition, keep_source=False)
                semantic_operations.append(cleaned_op)
                base_encoded = {k: _canonical_json(v) for k, v in base_inputs.items()}
                authored_op_json, regen_op_json = _encode_operation_pair(cleaned_op, lathe=lathe)
                authored_parents = {p: authored_digests[p] for p in parents}
                authored_key = hashlib.sha256(
                    _canonical_object(
                        {**base_encoded, "operation": authored_op_json, "parents": _canonical_json(authored_parents)}
                    ).encode()
                ).hexdigest()
                cache_parents = {p: dependencies[p] for p in parents}
                if regen_op_json == authored_op_json and cache_parents == authored_parents:
                    cache_key = authored_key
                else:
                    cache_key = hashlib.sha256(
                        _canonical_object(
                            {**base_encoded, "operation": regen_op_json, "parents": _canonical_json(cache_parents)}
                        ).encode()
                    ).hexdigest()
                authored_digests[id] = authored_key
                dependencies[id] = cache_key
                definitions.append(definition)
                provenance.append(
                    dict(operation=id, sources=source_provenance, depends_on=parents, input_digest=authored_key)
                )
                if external is not None:
                    provenance[-1]['external'] = external
            if lathe:
                from .turning import proxy_tools

                turning = setup.turning.to_dict(tools, definitions, setup.tool_change)
                config = dict(
                    stock=stock,
                    tools=proxy_tools(turning),
                    turning=turning,
                    initial_position_mm=tuple(setup.initial_position_mm),
                    sweep=_plain(setup.sweep),
                )
            else:
                config = dict(
                    stock=stock,
                    tools=tools,
                    operations=definitions,
                    initial_position_mm=tuple(setup.initial_position_mm),
                    sweep=_plain(setup.sweep),
                    verification=None if setup.verification is None else _plain(setup.verification),
                )
                if setup.tool_change is not None:
                    config['tool_change'] = setup.tool_change.to_dict()
                if setup.initial_stock is not None:
                    config['initial_stock'] = _plain(setup.initial_stock)
                if setup.end_position is not None:
                    config['end_position'] = setup.end_position.to_dict()
                # Always explicit: the engine default is on.
                config['rapid_retracts'] = setup.rapid_retracts
                if shared is not None:
                    config['indexed'] = self._indexed(setups, shared, len(compiled))
                if self.part is not None:
                    checks = config['verification'] or dict(scene=None, material=[])
                    last = len(compiled) + 1 == len(setups)
                    config['verification'] = dict(checks, solid=_plain(self.part.to_dict(compare=last)))
                own = _swarf_walls(definitions, toolmap, frame if shared is not None else _plain(WorkFrame()))
                if config['verification'] is not None and (swarfed or own):
                    # The checks work each certificate out again from the
                    # operation: the program read back has none, and the last
                    # setup compares what all of them left.
                    config['verification'] = dict(config['verification'], swarf=[*swarfed, *own])
                wear = [
                    dict(operation=definition['id'], register_mm=definition['clearance_wear_mm'])
                    for definition in definitions
                    if definition.get('kind') == 'contour' and definition.get('clearance_wear_mm') is not None
                ]
                if config['verification'] is not None and wear:
                    # The program read back has no operations to say how far
                    # the control may shift their moves.
                    config['verification'] = dict(config['verification'], register_wear=wear)
                if shared is not None:
                    swarfed += [dict(walls, earlier=True) for walls in own]
            # Snapshot all authored values before spawning a native process. Native
            # run identity binds CAD revisions even when semantic cache keys agree.
            semantic_config = dict(config, operations=semantic_operations)
            if config.get("verification") is not None:
                semantic_config["verification"] = _geometry_inputs(config["verification"], keep_source=True)
            if lathe:
                # The turning setup (part, chuck, operations) binds the revision.
                semantic_config.pop('operations')
            snapshot.append(dict(id=setup.id, config=semantic_config, frame=frame, provenance=provenance))
            compiled.append((setup, config, dependencies, tuple(provenance)))
        revision = self.revision + '@' + _digest(dict(id=self.id, setups=snapshot))
        result = []
        for k, (setup, config, dependencies, provenance) in enumerate(compiled):
            config['revision'] = revision
            frame = WorkFrame(**{k: tuple(v) for k, v in _plain(setup.frame).items()})
            result.append(
                CompiledSetup(
                    setup.id,
                    dumps(config, allow_nan=False),
                    frame,
                    tuple(dependencies.items()),
                    json.dumps(provenance, allow_nan=False),
                    setups[k - 1].id if shared is not None and k else None,
                    "null" if shared is None else json.dumps(self._rotary_choice(setup, shared[k]), allow_nan=False),
                )
            )
        return CompiledJob(self.id, revision, tuple(result))

    def regenerate(self, cache=None, *, executable=None, progress_interval_s=None):
        """Plan and simulate every setup, yielding ``JobUpdate``s. With
        ``progress_interval_s`` the updates include planning progress
        (``simulation.ProgressUpdate``; see ``Simulation.run_operations``)."""
        return JobRun(self.compile(), cache, executable=executable, progress_interval_s=progress_interval_s)

    @staticmethod
    def _stock_before(compiled, setup_id, given, executable=None):
        """What the setup starts from: as given, or left by the setups before it, run now."""
        if given is not None or compiled.setup(setup_id).starts_after is None:
            return given
        before = compiled.before(setup_id)
        with JobRun(before, None, executable=executable) as run:
            for _ in run:
                pass
        return run.results[before.setups[-1].id]

    def record(self, setup_id, cache=None, *, stock_before=None, **options):
        """Run one setup and keep it for playback. In a job with a shared stock it starts from what the setups before
        it leave: ``stock_before`` (``JobRun.results``), or they are run first."""
        compiled = self.compile()
        before = self._stock_before(compiled, setup_id, stock_before, options.get('executable'))
        setup = compiled.setup(setup_id)
        return RecordedRun(**setup.simulation_options(cache, stock_before=before), **options)

    def post_nc(
        self,
        setup_id,
        *,
        machine,
        path=None,
        accept=(),
        cache=None,
        executable=None,
        on_operation=None,
        on_progress=None,
        **options,
    ):
        """Release actual decoded NC after posted-stock and machine checks.

        Missing machine checking refuses by default. Explicitly accepting
        ``unchecked_machine`` permits formatter-only output. ``path`` is
        replaced atomically after every configured check has passed or its
        findings were explicitly accepted. Options go to ``Job.post``.
        ``on_progress`` is called with each planning ``ProgressUpdate``
        (every ``progress_interval_s``, 0.25 s unless given).
        """
        from .export import accepted

        accepted(accept)
        if on_progress is not None:
            options['on_progress'] = on_progress
        with self.post(
            setup_id, machine=machine, cache=cache, executable=executable, on_operation=on_operation, **options
        ) as run:
            release = run.export(path, accept=accept)
            adjustments = run.adjustments
        return PostedProgram(
            release["text"] or "",
            release["lines"],
            release["motions"],
            release["findings"],
            release["path"],
            accepted=release["accepted"],
            unchecked=release["unchecked"],
            material=release["material"],
            machine=release["machine"],
            adjustments=adjustments,
            premises=release["premises"],
        )

    def post(self, setup_id, *, machine, cache=None, stock_before=None, **options):
        """Post one setup (in a job with a shared stock, from what the setups
        before it leave, as ``record``).

        Canned pecking cycles (G83/G73) are planned with the
        peck the machine's Q word holds (``canned_pecks_at_output``) so the
        control's pecks are the planned ones; each such change is reported in
        the run's ``adjustments`` (and ``PostedProgram.adjustments``)."""
        job, adjustments = canned_pecks_at_output(self, setup_id, machine)
        compiled = job.compile()
        before = job._stock_before(compiled, setup_id, stock_before, options.get('executable'))
        run = compiled.setup(setup_id).post(machine=machine, cache=cache, stock_before=before, **options)
        run.adjustments = adjustments
        return run

    def programs(self, *, executable=None):
        """Every setup of a job with a shared stock as ``(program, RotarySetup)``, in order: what
        ``camlib.multiaxis_post.post_setups`` writes one program from. Each setup is planned on the stock the ones
        before it leave. The way the machine turns to a setup, planned and proven clear with the setup before it (the
        retract, the brakes' ``camlib.motion.RotaryClamp`` events, the turn and the approach), is that setup's
        ``RotarySetup.index_moves``. ``post_program`` writes and checks the program."""
        return [(program, setup) for program, setup, _ in self._programs(self.compile(), executable)]

    @staticmethod
    def _programs(compiled, executable, stated=None, on_operation=None, on_progress=None, progress_interval_s=0.25):
        """``stated``: the machine's own ``RotarySetup`` (its mode, and where the joints stand at the start)."""
        from .post import _event_data
        from .posted import OperationEvents
        from .postprocessor import _typed

        before, way, tool, follows = None, (), None, True
        for setup in compiled.setups:
            config = setup.simulation_options(stock_before=before)
            if 'indexed' not in config:
                raise ValueError("one program for several setups needs the stock they share: give Job(stock=...)")
            if not follows:
                raise ValueError(
                    f"setup {setup.id!r}: the machine does not turn to it from the setup before (another machine, "
                    "another holding, or the part moved by hand): post it as a program of its own (Job.post_nc)"
                )
            first, follows = before is None, 'next' in config['indexed']
            events, turned = [], []

            def at(update, events=events, turned=turned, setup=setup.id):
                # What follows in the operation is the way to the next setup.
                if update.stage == 'index':
                    turned.append(len(events))
                if on_operation is not None:
                    on_operation(JobUpdate(setup, update))

            def planning(update, setup=setup.id):
                on_progress(JobUpdate(setup, update))

            source = OperationEvents(
                Simulation(**config, executable=executable),
                reuse_active_tool=True,
                active_tool=tool,
                on_operation=at,
                on_progress=None if on_progress is None else planning,
                progress_interval_s=progress_interval_s,
            )
            try:
                for event in source:
                    events.append(_typed(_event_data(event)))
                state = source.simulation.state.clone()
                part = source.simulation.verification_update
                tool = source.active_tool
            finally:
                source.close()
            report = part.check["report"] if part is not None and part.kind == "solid" else None
            before = SetupResult(setup.id, state, report)
            # The last operation's spindle and coolant stops come after its
            # last move: before the machine turns.
            split = turned[0] if turned else len(events)
            after = [isinstance(e, (Motion, RotaryClamp)) for e in events[split:]]
            own = (*events[:split], *(e for e, moves in zip(events[split:], after) if not moves))
            header = setup.program_header()
            rotary = None
            if setup.rotary is not None:
                rotary = setup._rotary_setup(stated)
                if not first:
                    rotary = replace(
                        rotary,
                        start_rotary_deg=None,
                        index_position_mm=setup.rotary['index_position_mm'],
                        index_moves=way,
                    )
            way = tuple(e for e, moves in zip(events[split:], after) if moves)
            config['indexed'].pop('next', None)
            yield replace(header, events=own), rotary, config

    def post_program(
        self,
        *,
        machine,
        path=None,
        accept=(),
        executable=None,
        post=None,
        decoder=None,
        lowering=None,
        on_operation=None,
        on_progress=None,
        progress_interval_s=0.25,
        on_replay=None,
    ):
        """One released program for every setup of a job on a rotary machine: planned, written
        (``camlib.multiaxis_post.post_setups``), read back, and the program as read back run on the shared stock, its
        index moves included, with every setup's checks and the job's ``part``, and against the machine's bodies
        (``Machine.crash_model``) in one check from its first block to its last. Refused like ``post_nc``; ``path`` is
        replaced only once every finding is clear or accepted.

        The first setup needs to know where the rotary joints stand as the program starts:
        ``Machine.rotary_setup.start_rotary_deg``, the crash model's ``initial_rotary_deg``, or the setup's own
        ``index_position_mm``, where they are then turned to it.

        ``on_operation`` and ``on_progress`` receive the planning of each setup as ``JobUpdate``s, as ``Job.post``'s do
        for one. ``on_replay`` receives a ``ReplayUpdate`` for everything the program as read back does on the stock,
        before anything is refused or released: what a player shows. An exception from any of them stops the job."""
        from .export import accepted, gate, machine_results, unchecked
        from .multiaxis_post import post_setups

        kinds = accepted(accept)
        job, adjustments = self, ()
        for setup in self.setups:
            job, changed = canned_pecks_at_output(job, setup.id, machine)
            adjustments += changed
        compiled = job.compile()
        for setup in compiled.setups:
            setup._machine(machine)
        rows = [
            (setup, *row)
            for setup, row in zip(
                compiled.setups,
                self._programs(
                    compiled,
                    executable,
                    getattr(machine, 'rotary_setup', None),
                    on_operation,
                    on_progress,
                    progress_interval_s,
                ),
            )
        ]
        # A program planned from the first setup's index position goes there first: the machine may stand anywhere.
        setup, program, rotary, config = rows[0]
        if rotary is not None and rotary.index_position_mm is not None:
            opens = setup._starts_at_index(machine.kinematics, rotary.index_position_mm)
            rows[0] = setup, program, replace(rotary, goes_to_index=opens), config

        def write(opening=None):
            pairs = [(program, rotary) for _, program, rotary, _ in rows]
            if opening is not None:
                pairs[0] = pairs[0][0], replace(pairs[0][1], opening=opening)
            return post_setups(
                pairs,
                machine,
                lowering=lowering,
                **({} if post is None else dict(post=post)),
                **({} if decoder is None else dict(decoder=decoder)),
            )

        written = self._opened(rows[0], write, machine, executable)
        # The program holds its own moves from here on: the planned ones are as many again.
        rows = [(setup, None, None, config) for setup, _, _, config in rows]
        results, checked = self._replay(
            [(setup, config) for setup, _, _, config in rows], written, executable, on_replay, machine.rapid_mm_min
        )
        findings, moves = [], {}
        for r in results:
            # A setup's findings are at its own moves, however many stretches it was run in.
            done = moves.get(r.setup, 0)
            findings += [dict(f, setup=r.setup, completed=done + f['completed']) for f in r.findings]
            moves[r.setup] = done + r.state.completed
        findings += machine_results(checked)
        gate(findings, kinds)
        text = written.text
        if path is not None:
            _write_released(path, text)
        missing = set().union(*(set(unchecked(setup.config.get('verification'))) for setup, *_ in rows))
        missing.discard("stock_contact")
        if checked["status"] == "unchecked_machine":
            missing.add("machine")
        return PostedProgram(
            "" if path is not None else text,
            text.count("\n"),
            sum(isinstance(e, Motion) for s in written.setups for e in s['events']),
            tuple(f for f in findings if f["status"] != "unchecked_machine"),
            None if path is None else str(path),
            accepted=tuple(sorted(kinds & {f["status"] for f in findings})),
            unchecked=tuple(sorted(missing)),
            material=results[-1].part,
            machine=checked,
            adjustments=adjustments,
            premises=tuple(written.report["premises"]),
        )

    @staticmethod
    def _opened(row, write, machine, executable):
        """The program with its rotary joints named where the next run's turn back is shown clear
        (``multiaxis_post.where_it_turns``). The whole second run is checked with the program
        (``machine::Session::finish``)."""
        from .multiaxis_post import turn_places, where_it_turns

        setup, _, rotary, config = row
        # (Held nowhere else, so that where_it_turns can let go of it.)
        held = [write()]
        if machine.crash_model is None or rotary is None or rotary.opening is not None:
            return held.pop()
        places = turn_places(machine, rotary.index_position_mm, held[0].ends)
        return where_it_turns(
            held.pop(),
            places,
            write,
            lambda made: _turn_meets(setup, config, made, executable),
        )

    @staticmethod
    def _replay(rows, written, executable, on_replay=None, rapid_mm_min=None):
        """The program as read back, setup by setup, on the stock it shares and against the machine's bodies: each
        stretch's ``SetupResult`` and the machine check's report."""
        tools = _joined(t for _, config in rows for t in config['tools'])
        bodies = _MachineReplay(written.chunks[0][0].data['definition'], _first_avoid(rows[0][1]))
        results = []
        for (setup, config), posted, chunks in zip(rows, written.setups, written.chunks):
            stretches = _stretches(posted)
            records = _cut_records(chunks, {s.first_change for s in stretches[1:]})
            # Each operation's last move, by the stretch it is in.
            ends = {move.operation: (n, k) for n, s in enumerate(stretches) for k, move in enumerate(s.moves)}
            for n, (stretch, posted_as) in enumerate(zip(stretches, records)):
                options = {k: config[k] for k in ('stock', 'revision', 'sweep', 'indexed')}
                indexed = options['indexed'] = dict(config['indexed'])
                if results:
                    indexed['stock_before'] = results[-1].state.carried()
                if stretch.moves:
                    axis = _start_axis(setup, stretch.moves[0])
                    if axis is not None:
                        indexed['start_axis'] = axis
                checks = dict(config.get('verification') or dict(scene=None, material=[]))
                # What the post wrote to turn the machine is always held to
                # the stock, whatever the setup's own checks are.
                checks['stock_contact'] = checks.get('stock_contact') or _plain(_contact_options())
                if checks.get('solid') is not None:
                    solid = dict(checks['solid'])
                    if results:
                        solid['history_proven'] = results[-1].proven and results[-1].part['history_proven']
                    solid['compare'] = solid['compare'] and n + 1 == len(stretches)
                    checks['solid'] = solid
                # A stage is checked in the stretch its operation ends in; one
                # that makes no move, at the setup's end.
                stages = {}
                for c in checks['material']:
                    if c['after_operation'] is not None:
                        at = ends.get(c['after_operation'], (len(stretches) - 1, None))
                        if at[0] == n:
                            stages.setdefault(at[1], set()).add(c['after_operation'])
                here = set().union(*stages.values()) if stages else set()
                checks['material'] = [
                    c for c in checks['material'] if c['after_operation'] is None or c['after_operation'] in here
                ]
                source = []
                for k, move in enumerate(stretch.moves):
                    source.append(move)
                    source.extend(MaterialStage(name) for name in sorted(stages.get(k, ())))
                source.extend(MaterialStage(name) for name in sorted(stages.get(None, ())))
                with Simulation(
                    tools=tools,
                    initial_position_mm=stretch.start,
                    verification=checks,
                    tool_change=stretch.tool_change,
                    executable=executable,
                    **options,
                ) as sim:
                    bodies.setup(sim.manifest_frame.payload.tobytes().decode(), posted_as)
                    updates = _checked(setup.id, sim.run(source), lambda sim=sim: sim.state, setup.rotary)
                    if on_replay is not None:
                        updates = _shown(updates, setup.id, sim.state, posted_as.places, rapid_mm_min, on_replay)
                    results.append(_drained(updates))
        return results, bodies.finish()


def canned_pecks_at_output(job, setup_id, machine):
    """The job with each canned pecking hole (``Drilling(canned_cycle=True,
    peck_mm=...)``) of the setup planned at the peck the machine writes, and
    the list of changes.

    A control pecks Q at a time from R until Z, reading Q at its input
    resolution (FANUC 0i-MB B-63844EN/02 §13.1.6; Haas 96-8210 Rev N G83;
    Centroid CNC12 12.35). A peck that is not a whole number of output steps
    (2 mm in inches at 4 decimals is Q0.0787, 1.99898 mm) would make the
    control's pecks differ from the plan's, by one whole peck where the
    depth is near a multiple. The hole is therefore planned with the nearest
    peck the Q word holds that is not deeper than asked (#581), and the
    change is reported. Only holes the machine writes as a G83/G73 block are
    changed: explicit pecks are ordinary moves."""
    from .operations import Drilling
    from .postprocessor import peck_on_output

    dialect = getattr(machine, 'dialect', None)
    effects = {c.effect for c in getattr(dialect, 'commands', ())}
    adjustments = []

    def planned(op):
        if not (isinstance(op, Drilling) and op.canned_cycle and op.peck_mm is not None):
            return op
        effect = 'peck_cycle' if op.peck_mode == 'full_retract' else 'chip_break_cycle'
        back = 'cycle_return_r' if op.r_plane_travel else 'cycle_return_initial'
        if not {effect, back, 'cycles_off'} <= effects or isinstance(op.peck_mm, bool):
            return op
        if not isinstance(op.peck_mm, (int, float)) or not math.isfinite(op.peck_mm) or op.peck_mm <= 0:
            return op  # refused by name when the hole is planned
        peck = peck_on_output(machine, op.peck_mm)
        step = f'{10.0**-machine.decimals:.{machine.decimals}f} {machine.output_units}'
        if peck is None:
            raise ValueError(
                f'{op.id}: peck_mm {op.peck_mm!r} is less than one step of the Q word ({step}): '
                'choose a deeper peck or drill without a canned cycle (canned_cycle=False)'
            )
        if peck == op.peck_mm:
            return op
        adjustments.append(
            dict(
                operation=op.id,
                field='peck_mm',
                requested=op.peck_mm,
                planned=peck,
                reason=f'the Q word holds whole steps of {step}: planned and posted at the nearest peck not deeper',
            )
        )
        return replace(op, peck_mm=peck)

    setups = []
    for setup in job.setups:
        if getattr(setup, 'id', None) == setup_id and getattr(setup, 'turning', None) is None:
            before = len(adjustments)
            operations = tuple(
                replace(entry, operation=planned(entry.operation))
                if isinstance(entry, OperationNode)
                else planned(entry)
                for entry in setup.operations
            )
            if len(adjustments) > before:
                setup = replace(setup, operations=operations)
        setups.append(setup)
    if not adjustments:
        return job, ()
    return replace(job, setups=tuple(setups)), tuple(adjustments)


@dataclass(frozen=True)
class PostedProgram:
    """Checked NC program from Job.post_nc: ``text`` (or written to ``path``),
    its line and motion counts, actual decoded-output checks' findings, the
    finding kinds that were accepted to release it, the geometric checks
    the setup did not configure (not run: no claim either way), the
    ``adjustments`` posting made to the plan (canned pecks, #581), and the
    ``premises`` the program rests on besides the machine's declaration."""

    text: str
    lines: int
    motions: int
    findings: tuple
    path: str | None = None
    accepted: tuple = ()
    unchecked: tuple = ()
    # A lathe setup's material check (the final stock against the part).
    material: dict | None = None
    machine: dict | None = None
    # What posting planned differently from the operations as given, each a
    # dict (operation, field, requested, planned, reason): canned pecks
    # planned at the peck the Q word holds (Job.post).
    adjustments: tuple = ()
    # One sentence each: where the machine must stand every time the program
    # is run, for an axis it does not name before the tool first comes down.
    premises: tuple = ()


@dataclass(frozen=True)
class JobUpdate:
    setup: str
    update: object


@dataclass(frozen=True)
class ReplayUpdate:
    """One step of a job's program as it is read back and run on the stock (``Job.post_program(on_replay=...)``).

    ``state`` is the live stock after it (``camlib.DexelStockState``, in the part's coordinates; clone it to keep it).
    ``update`` is the move (``camlib.simulation.Update``, whose motion is in the setup's coordinates) or a check's
    ``VerificationUpdate``; None where the stock is as a stretch of the setup begins, with the tool at
    ``state.position``: at the setup's start, and after a tool change that leaves the tip somewhere new. For a move,
    ``line`` is the number of the program's first line that makes it and ``seconds`` its nominal time."""

    setup: str
    state: object
    update: object = None
    line: int | None = None
    seconds: float | None = None


class JobRun:
    """Owned sequential setup generation; cancellation closes the live worker.

    Per-operation statistics are retained, not all motion frames. ``results``
    has each finished setup's ``SetupResult``: the stock it left, what its
    checks found, its rotary joints. ``part`` is the finished stock against
    the job's part (``Job(part=...)``) and ``status`` the worst finding of any
    setup. Setups that share a stock run in order, each on what the last left.
    Use RecordedRun for retained history.
    """

    def __init__(self, job, cache, *, executable=None, progress_interval_s=None):
        # Per setup, in order as each finishes: its SetupResult.
        self.results = {}
        self.job = job
        self.cache = cache
        self.executable = executable
        self.progress_interval_s = progress_interval_s
        self.states = {}
        self.statistics = {}
        self.finished = False
        self._cancel = threading.Event()
        self._simulation = None
        self._started = False

    def run(self):
        if self._started:
            raise RuntimeError("a JobRun can only be consumed once")
        self._started = True
        try:
            for setup in self.job.setups:
                if self._cancel.is_set():
                    raise RuntimeError("job cancelled; retained prefix is partial")
                before = None if setup.starts_after is None else self.results[setup.starts_after]
                options = setup.simulation_options(self.cache, stock_before=before)
                with Simulation(**options, executable=self.executable) as sim:
                    self._simulation = sim
                    if self._cancel.is_set():
                        sim.cancel()
                    updates = sim.run_operations(progress_interval_s=self.progress_interval_s)
                    checked = _Drain(_checked(setup.id, updates, lambda sim=sim: sim.state, setup.rotary))
                    for update in checked:
                        if isinstance(update, OperationUpdate) and update.stage == 'end':
                            self.statistics[(setup.id, update.operation)] = dict(update.report.get('regeneration', {}))
                        yield JobUpdate(setup.id, update)
                    self.results[setup.id] = checked.result
                    self.states[setup.id] = checked.result.state
                self._simulation = None
            self.finished = True
        finally:
            if self._simulation is not None:
                self._simulation.close()
                self._simulation = None

    def __iter__(self):
        return self.run()

    @property
    def part(self):
        """The finished stock against the job's part, once the last setup has run (None before, or without one)."""
        return self.results[self.job.setups[-1].id].part if self.finished else None

    @property
    def status(self):
        """``"violation"``, ``"uncertain"`` or ``"clear"``: the worst finding of the setups run so far."""
        statuses = {r.status for r in self.results.values()}
        return next((s for s in ("violation", "uncertain") if s in statuses), "clear")

    def cancel(self):
        self._cancel.set()
        if self._simulation is not None:
            self._simulation.cancel()

    def close(self):
        if not self.finished:
            self.cancel()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
