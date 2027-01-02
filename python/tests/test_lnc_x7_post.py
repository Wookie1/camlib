"""LNC post in the X7 shop layout (examples/lnc_x7_post.py), #20 hardware runs."""

from dataclasses import replace
import math
from pathlib import Path
import sys
import tempfile
import unittest

import camlib
from camlib.motion import WorkFrame
from camlib.post import LoweringOptions, ToolSetting
from test_drill_cycles import tools

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'examples'))
try:
    from lnc_x7_post import X7Decoder, X7Post, define_x7_machine, post_x7
finally:
    sys.path.pop(0)

OEM = dict(tool_change='M6', spindle_cw='M3', spindle_ccw='M4', spindle_off='M5', coolant_off='M9', flood='M8')
SETTINGS = dict(
    max_feed_mm_min=10000,
    max_spindle_rpm=30000,
    max_sweep_rad=math.pi,
    tool_changes=True,
    flood=True,
    tool_change_position_mode='table',
    rapid_mm_min=6000,
    output_units='mm',
    decimals=3,
    max_tool_number=24,
)
APPROACH_Z = 22.0
# The second hole is off the first one's X and Y: the move between them is a
# level X/Y rapid inside the program.
HOLES = ((8, 8), (20, 12))
ACCEPT = {'unchecked_machine'}


def job(tool_change=None, *, drill_name=None, reamer_name=None):
    """A drill (one plain hole, one chip-breaking pecked hole written as moves)
    and a reamer (G85 cycle): two tool changes, explicit moves and a cycle."""
    drill, _ = tools()
    if drill_name is not None:
        drill = replace(drill, cutter=replace(drill.cutter, name=drill_name))
    holder = (camlib.HolderSection(35, 60, 6, 6),)
    reamer = camlib.ToolAssembly(
        'ream52',
        camlib.EndMill(
            'r52', diameter=5.2, flute_length=20, overall_length=60, center_cutting=False, shank_diameter=5.2
        ),
        35,
        60,
        holder,
    )
    if reamer_name is not None:
        reamer = replace(reamer, cutter=replace(reamer.cutter, name=reamer_name))
    common = dict(retract_feed_mm_min=6000, spindle_rpm=6000, coolant='flood', tool_number=1, length_register=1)
    ops = (
        camlib.Drilling('plain', drill, HOLES[:1], 0.5, 12, feed_mm_min=150, **common),
        camlib.Drilling(
            'pecked',
            drill,
            HOLES[1:],
            0.5,
            12,
            peck_mm=2,
            peck_mode='chip_break',
            chip_break_lift_mm=1,
            feed_mm_min=150,
            **common,
        ),
        camlib.Reaming(
            'ream',
            reamer,
            HOLES,
            5,
            4,
            12,
            retract_z_mm=11,
            canned_cycle=True,
            tool_number=2,
            length_register=2,
            feed_mm_min=100,
            retract_feed_mm_min=100,
            spindle_rpm=800,
            coolant='flood',
        ),
    )
    setup = camlib.Setup(
        'top',
        stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
        tools=(drill, reamer),
        operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
        initial_position_mm=(*HOLES[0], APPROACH_Z),
        tool_change=tool_change,
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    )
    return camlib.Job('x7', '1', (setup,))


def machine(j, **settings):
    header = j.compile().setup('top').program_header()
    # Tip poses after M6 and G43: over each tool's first hole, at the approach height.
    poses = ((*HOLES[0], APPROACH_Z), (*HOLES[0], APPROACH_Z))
    table = tuple(
        ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=pose)
        for i, (t, pose) in enumerate(zip(header.tools, poses), 1)
    )
    values = dict(
        m_codes=OEM,
        arc_radius_tolerance_mm=0.002,
        work_to_machine=WorkFrame(),
        linear_xy_rapids=True,
        dwell_max_s=1e5,
        **SETTINGS,
    )
    values.update(settings)
    return define_x7_machine('X7 test mill', table, **values)


def read(m, j, text):
    decoder = X7Decoder(m, j.compile().setup('top').program_header())
    events = []
    for line in text.splitlines():
        # Canned cycle blocks carry their own moves: read without a move context.
        cycle = line.startswith(('G73', 'G74', 'G76', 'G8'))
        events += decoder.read_line(line, None if cycle else dict(id=1, operation='file', kind='cut'))
    return events


class X7PostTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.machine = machine(job())
        cls.job = job(camlib.ToolChangeTable.from_machine(cls.machine))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'X7.NC'
            cls.program = post_x7(cls.job, 'top', machine=cls.machine, path=path, accept=ACCEPT)
            cls.text = path.read_text()
        cls.lines = cls.text.splitlines()

    def test_checked_without_findings(self):
        self.assertEqual(self.program.findings, ())
        read(self.machine, self.job, self.text)

    def test_program_layout(self):
        lines = self.lines
        self.assertEqual(lines[:2], ['%', 'O1001'])
        self.assertEqual(lines[-6:], ['G53 G00 Z0.', 'G49', 'G28 G91 X0. Y0.', 'G90', 'M30', '%'])
        self.assertEqual(
            lines[2:4],
            ['(T1 D=5. CR=0. TAPER=118DEG - ZMIN=0.5 - DRILL)', '(T2 D=5.2 CR=0. - ZMIN=4. - FLAT END MILL)'],
        )
        # G61: corners exactly as checked (#20 review), no G52.
        self.assertEqual(lines[4:7], ['G90 G94 G17 G49 G40 G80', 'G21', 'G61'])
        self.assertFalse(any(line.startswith('G52') for line in lines))
        # Second tool: everything at machine Z0 before the spindle wait.
        i = lines.index('M01')
        self.assertEqual(
            lines[i - 3 : i + 7],
            [
                'G53 G00 Z0.',
                'G49',
                '(REAM)',
                'M01',
                'T2 M06 (R52)',
                'S800 M03',
                f'G00 X{HOLES[0][0]:g}. Y{HOLES[0][1]:g}.',
                f'G00 G43 Z{APPROACH_Z:g}. H2',
                'G04 P3000',
                'M08',
            ],
        )
        self.assertIn('G98', lines)
        self.assertTrue(any(line.startswith('G85 ') for line in lines))

    def test_rapids_are_level_or_vertical_and_words_modal(self):
        current = None
        for line in self.lines:
            words = line.split()
            if not words or line.startswith(('(', '%')) or 'G53' in words or 'G28' in words:
                continue
            if words[0] in ('G00', 'G01', 'G02', 'G03'):
                current = words[0]
            elif words[0].startswith(('G8', 'G7')):
                current = None
            axes = {w[0] for w in words if w[0] in 'XYZ'}
            if current == 'G00' and 'G43' not in words:
                self.assertFalse('Z' in axes and axes & {'X', 'Y'}, line)
        # The pecks are written out: straight Z moves carrying only Z (and F).
        pecks = [line for line in self.lines if line.startswith('Z')]
        self.assertGreater(len(pecks), 4)
        self.assertFalse(any(line.startswith(('G73', 'G83')) for line in self.lines))

    def test_ordinary_xy_rapid_between_holes(self):
        # After the first hole's feed retract, a level X/Y rapid inside the
        # program: decoded as a motion, not as the move at machine Z0.
        i = self.lines.index(f'G00 X{HOLES[1][0]:g}. Y{HOLES[1][1]:g}.')
        # The second hole is another operation's: its name stands before it.
        self.assertEqual(self.lines[i - 1], '(PECKED)')
        self.assertEqual(self.lines[i - 2].split()[-1][0], 'F')
        self.assertEqual(self.program.findings, ())

    def test_mutations_are_refused(self):
        text = self.text
        xy = next(line for line in self.lines if line.startswith('G00 X') and 'Z' not in line)
        for name, broken in (
            # G00 moves each axis at its own rate (p.5): no straight line.
            (
                'rapid that moves X/Y and Z together',
                text.replace('G53 G00 Z0.\nG49\n', 'G00 X3. Z25.\nG53 G00 Z0.\nG49\n', 1),
            ),
            ('no X/Y move at the top', text.replace(xy + '\n', '', 1)),
            ('X/Y at the top off the table pose', text.replace(xy, 'G00 X1. Y1.', 1)),
            ('spindle wait missing', text.replace('G04 P3000\n', '', 1)),
            ('spindle wait P0', text.replace('G04 P3000', 'G04 P0', 1)),
            ('spindle wait shortened', text.replace('G04 P3000', 'G04 P1000', 1)),
            ('tool change away from machine Z0', text.replace('G53 G00 Z0.\nG49\n', 'G49\n', 1)),
            # A second start at the top would hide the first from the checks.
            ('second spindle start at the top', text.replace('S6000 M03\n', 'S99999 M04\nS6000 M03\n', 1)),
            # The reference's word checks apply to the blocks read here too.
            ('X/Y at the top without decimal points', text.replace(xy, xy.replace('.', ''), 1)),
            ('G43 Z without a decimal point', text.replace(f'Z{APPROACH_Z:g}. H1', f'Z{APPROACH_Z:g} H1', 1)),
            ('tool number with another M code', text.replace('T2 M06', 'T2 M08', 1)),
            ('spindle wait with a decimal point', text.replace('G04 P3000', 'G04 P3000.', 1)),
            ('block after M30', text.replace('M30\n', 'M30\nG00 Z30.\n', 1)),
            (
                'swapped early spindle after XY rapid',
                text.replace(
                    f'S6000 M03\nG00 X{HOLES[0][0]:g}. Y{HOLES[0][1]:g}.\n',
                    f'G00 X{HOLES[0][0]:g}. Y{HOLES[0][1]:g}.\nS6000 M03\n',
                    1,
                ),
            ),
            (
                'G1 G49 bypassing G53/G28/G90 at finish',
                text.replace(
                    'G53 G00 Z0.\nG49\nG28 G91 X0. Y0.\nG90\nM30\n',
                    'G1 G49 Z72. F3000.\nM30\n',
                    1,
                ),
            ),
            (
                'implicit modal G01 with G49 before G53',
                text.replace('G53 G00 Z0.\nG49\n', 'G54\nZ72. G49 F3000.\nG53 G00 Z0.\n', 1),
            ),
            (
                'implicit modal G01 and F with G49 before G53',
                text.replace('G53 G00 Z0.\nG49\n', 'Z72. G49\nG53 G00 Z0.\n', 1),
            ),
            (
                'G49 with Z before G53',
                text.replace('G53 G00 Z0.\nG49\n', 'G49 Z72. F3000.\nG53 G00 Z0.\n', 1),
            ),
            (
                'missing G28 before M30',
                text.replace('G28 G91 X0. Y0.\nG90\nM30\n', 'G90\nM30\n', 1),
            ),
            (
                'missing G90 after G28',
                text.replace('G28 G91 X0. Y0.\nG90\nM30\n', 'G28 G91 X0. Y0.\nM30\n', 1),
            ),
        ):
            with self.subTest(name):
                self.assertNotEqual(broken, text)
                with self.assertRaises(ValueError):
                    read(self.machine, self.job, broken)

    def test_a_blank_line_is_no_block(self):
        # Neither refused for want of a motion code nor read as another move
        # of the one in effect.
        plain = read(self.machine, self.job, self.text)
        cycle = next(i for i, line in enumerate(self.lines) if line.startswith('G85 '))
        modal = next(i for i, line in enumerate(self.lines) if line.startswith('Z'))
        for name, after in (
            ('before the first move', self.lines.index('G61')),
            ('after a cycle', cycle),
            ('with a motion code in effect', modal),
        ):
            for blank in ('', ' \t'):
                with self.subTest(name, blank=blank):
                    lines = [*self.lines[: after + 1], blank, *self.lines[after + 1 :]]
                    self.assertEqual(read(self.machine, self.job, '\n'.join(lines)), plain)

    def test_export_refuses_interrupted_tool_approach(self):
        for after, extra in (
            ('S6000 M03', 'M01'),
            ('G00 X8. Y8.', 'G04 P3000'),
            ('G00 G43 Z22. H1', 'G53 G00 Z0.'),
        ):
            with self.subTest(after=after, extra=extra), tempfile.TemporaryDirectory() as directory:

                class InterruptedApproach(X7Post):
                    tool_spindles = ((6000, 'cw'), (800, 'cw'))

                    def emit(self, *words):
                        super().emit(*words)
                        if self._lines[-1] == after:
                            super().emit(extra)

                path = Path(directory) / 'X7.NC'
                path.write_text('existing program\n')
                with self.assertRaisesRegex(camlib.SimulationError, 'tool approach'):
                    self.job.post_nc(
                        'top',
                        machine=self.machine,
                        path=path,
                        accept=ACCEPT,
                        post=InterruptedApproach,
                        decoder=X7Decoder,
                        lowering=LoweringOptions(native_arcs=True),
                    )
                self.assertEqual(path.read_text(), 'existing program\n')

        # Swapping XY rapid before early spindle start must also refuse export.
        with tempfile.TemporaryDirectory() as directory:

            class SwappedApproach(X7Post):
                tool_spindles = ((6000, 'cw'), (800, 'cw'))

                def on_tool_change(self, event):
                    super().on_tool_change(event)
                    # Swap S... M03 and G00 X... Y... emitted before G00 G43.
                    self._lines[-3], self._lines[-2] = self._lines[-2], self._lines[-3]

            path = Path(directory) / 'X7.NC'
            path.write_text('existing program\n')
            with self.assertRaisesRegex(camlib.SimulationError, 'G43 descent immediately after the X/Y rapid'):
                self.job.post_nc(
                    'top',
                    machine=self.machine,
                    path=path,
                    accept=ACCEPT,
                    post=SwappedApproach,
                    decoder=X7Decoder,
                    lowering=LoweringOptions(native_arcs=True),
                )
            self.assertEqual(path.read_text(), 'existing program\n')

        # Omitting the closing % after M30 must refuse export (ended stays False until %).
        with tempfile.TemporaryDirectory() as directory:

            class MissingClosingPercent(X7Post):
                def on_finish(self):
                    super().on_finish()
                    assert self._lines[-1] == '%'
                    self._lines.pop()

            path = Path(directory) / 'X7.NC'
            path.write_text('existing program\n')
            with self.assertRaisesRegex(camlib.SimulationError, 'finish needs stopped spindle/coolant and end'):
                self.job.post_nc(
                    'top',
                    machine=self.machine,
                    path=path,
                    accept=ACCEPT,
                    post=MissingClosingPercent,
                    decoder=X7Decoder,
                    lowering=LoweringOptions(native_arcs=True),
                )
            self.assertEqual(path.read_text(), 'existing program\n')

        # Cancelling tool length via implicit modal G01 + G49 before G53 G00 Z0.
        # must refuse export and leave an existing output file untouched.
        with tempfile.TemporaryDirectory() as directory:

            class ModalG49BeforeG53(X7Post):
                def _to_top(self):
                    if self.active_tool is not None and self._changes == 1:
                        self.emit('G54')
                        self._lines.append('Z72. G49 F3000.')
                        self.emit('G53 G0 Z0.')
                        self.active_tool = None
                        return
                    super()._to_top()

            path = Path(directory) / 'X7.NC'
            path.write_text('existing program\n')
            with self.assertRaisesRegex(camlib.SimulationError, 'not G1 G43 / G1 G49'):
                self.job.post_nc(
                    'top',
                    machine=self.machine,
                    path=path,
                    accept=ACCEPT,
                    post=ModalG49BeforeG53,
                    decoder=X7Decoder,
                    lowering=LoweringOptions(native_arcs=True),
                )
            self.assertEqual(path.read_text(), 'existing program\n')

    def test_declared_spindle_codes(self):
        codes = dict(OEM, spindle_cw='M13', spindle_ccw='M14')
        m = machine(job(), m_codes=codes)
        j = job(camlib.ToolChangeTable.from_machine(m))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'X7.NC'
            program = post_x7(j, 'top', machine=m, path=path, accept=ACCEPT)
            lines = path.read_text().splitlines()
        self.assertEqual(program.findings, ())
        self.assertIn('S800 M13', lines)
        self.assertFalse(any(line.startswith('S') and line.endswith('M03') for line in lines))

    def test_accept_is_explicit_and_only_the_final_program_is_written(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'X7.NC'
            with self.assertRaises(TypeError):
                post_x7(self.job, 'top', machine=self.machine, path=path)
            # Nothing accepted: the unchecked machine is refused, and an
            # existing program at the destination is left as it was.
            path.write_text('OLD\n')
            with self.assertRaises(Exception):
                post_x7(self.job, 'top', machine=self.machine, path=path, accept=())
            self.assertEqual(path.read_text(), 'OLD\n')

            # The first pass goes elsewhere; only the final pass writes path,
            # which may be given as a string.
            written = []

            class Recording:
                def __init__(self, job):
                    self.job = job

                def post_nc(self, setup, **options):
                    written.append(Path(options['path']))
                    return self.job.post_nc(setup, **options)

            post_x7(Recording(self.job), 'top', machine=self.machine, path=str(path), accept=ACCEPT)
            self.assertEqual(len(written), 2)
            self.assertNotEqual(written[0].parent, path.parent)
            self.assertEqual(written[1], path)
            self.assertEqual(path.read_text(), self.text)

    def test_configuration_refusals(self):
        for settings in (
            dict(traverse_feed_mm_min=3000),
            dict(optional_stop_enabled=False),
            dict(linear_xy_rapids=False),
        ):
            with self.subTest(settings=settings):
                with self.assertRaises((ValueError, TypeError)):
                    machine(self.job, **settings)
        m = self.machine
        with self.assertRaisesRegex(ValueError, 'G0'):
            replace(m, dialect=replace(m.dialect, commands=m.dialect.with_commands(rapid=None).commands))

    @staticmethod
    def _executable_lines(lines):
        out = []
        for line in lines:
            if line.startswith('('):
                continue
            code, _, _ = line.partition('(')
            out.append(code.rstrip())
        return out

    def test_cutter_names_with_parentheses_and_symbols_post_cleanly(self):
        baseline_events = read(self.machine, self.job, self.text)
        baseline_exec = self._executable_lines(self.lines)
        cases = (
            (
                'paired parentheses',
                'End mill (short)',
                'END MILL [SHORT]',
                'Reamer (5.2 mm) (H7)',
                'REAMER [5.2 MM] [H7]',
            ),
            ('unmatched parentheses', 'End mill (short', 'END MILL [SHORT', 'Reamer short)', 'REAMER SHORT]'),
            (
                'comment breakout words',
                'A) S9000 (B',
                'A] S9000 [B',
                'M30) G00 Z-50. (X',
                'M30] G00 Z-50. [X',
            ),
            (
                'code-like words inside comment',
                'End mill G1 X10 F100 (short)',
                'END MILL G1 X10 F100 [SHORT]',
                'M6 tap (G43)',
                'M6 TAP [G43]',
            ),
            (
                'workshop symbols and accents',
                '6 mm × 20',
                '6 MM X 20',
                '90° chamfer Fräser ¼"',
                '90DEG CHAMFER FRASER 1/4"',
            ),
            (
                'mixed unicode fractions',
                '1½" drill (short)',
                '1 1/2" DRILL [SHORT]',
                '2-¾" / 2 ¾" / 1\u20442" reamer',
                '2-3/4" / 2 3/4" / 1/2" REAMER',
            ),
        )
        for label, drill_name, t1_comment, reamer_name, t2_comment in cases:
            with self.subTest(label), tempfile.TemporaryDirectory() as directory:
                j0 = job(drill_name=drill_name, reamer_name=reamer_name)
                m = machine(j0)
                j = job(
                    camlib.ToolChangeTable.from_machine(m),
                    drill_name=drill_name,
                    reamer_name=reamer_name,
                )
                path = Path(directory) / 'X7.NC'
                program = post_x7(j, 'top', machine=m, path=path, accept=ACCEPT)
                text = path.read_text()
                lines = text.splitlines()
                self.assertEqual(program.findings, ())
                self.assertIn(f'T1 M06 ({t1_comment})', lines)
                self.assertIn(f'T2 M06 ({t2_comment})', lines)
                # Original cutter display names and identifiers remain unchanged.
                self.assertEqual(j.setups[0].tools[0].cutter.name, drill_name)
                self.assertEqual(j.setups[0].tools[1].cutter.name, reamer_name)
                # Every physical block stays within ASCII/1024-byte limits.
                self.assertTrue(all(line.isascii() and len(line) <= 1024 for line in lines))
                # Executable words and decoded events are unchanged.
                self.assertEqual(self._executable_lines(lines), baseline_exec)
                self.assertEqual(read(m, j, text), baseline_events)

    def test_operation_comments_with_parentheses_with_and_without_tool_change(self):
        # Capture the exact event sequence delivered to X7Post on the baseline job,
        # then replay it through X7Post's two-pass flow with parenthesized operation
        # names covering both on_tool_change (with tool change) and on_motion
        # (operation change without a tool change).
        header = self.job.compile().setup('top').program_header()
        captured = []

        class Recorder(X7Post):
            def write_block(self, name, *args, limit=8):
                if name not in ('on_begin', 'on_finish'):
                    captured.append((name, args[0] if args else None, limit))
                return super().write_block(name, *args, limit=limit)

        with tempfile.TemporaryDirectory() as directory:
            self.job.post_nc(
                'top',
                machine=self.machine,
                path=Path(directory) / 'capture.nc',
                accept=ACCEPT,
                post=Recorder,
                decoder=X7Decoder,
                lowering=LoweringOptions(native_arcs=True),
            )

        op_map = {
            'plain': 'plain (1)',
            'pecked': 'pecked (step) ) S9000 (',
            'ream': 'ream (final',
        }
        renamed = [
            (
                hook,
                replace(ev, operation=op_map[ev.operation])
                if hasattr(ev, 'operation') and ev.operation in op_map
                else ev,
                limit,
            )
            for hook, ev, limit in captured
        ]

        def run_post(post_cls):
            p = post_cls(self.machine)
            p.geometry_tolerance_mm = header.tolerance_mm
            lines = []
            lines.extend(p.write_block('on_begin', replace(header, events=()), limit=32))
            for hook, ev, limit in renamed:
                lines.extend(
                    p.write_block(hook, ev, limit=limit) if ev is not None else p.write_block(hook, limit=limit)
                )
            lines.extend(p.write_block('on_finish', limit=16))
            return lines

        ops, spindles = [], []
        first_cls = type(
            'First',
            (X7Post,),
            {'program_number': 1001, 'tool_zmin': {}, 'record_ops': ops, 'record_spindles': spindles},
        )
        first_lines = run_post(first_cls)
        # Original operation identifiers are preserved verbatim by record_ops.
        self.assertEqual(ops, ['plain (1)', 'ream (final'])
        self.assertIn('(PLAIN [1])', first_lines)
        self.assertIn('(PECKED [STEP] ] S9000 [)', first_lines)
        self.assertIn('(REAM [FINAL)', first_lines)

        from lnc_x7_post import tool_zmin

        zmin = tool_zmin('\n'.join(first_lines))
        final_cls = type(
            'Final',
            (X7Post,),
            {'program_number': 1001, 'tool_zmin': zmin, 'tool_ops': tuple(ops), 'tool_spindles': tuple(spindles)},
        )
        final_lines = run_post(final_cls)
        final_text = '\n'.join(final_lines) + '\n'

        # First op of T1 emitted before T1 M06 (on_tool_change).
        t1_idx = next(i for i, line in enumerate(final_lines) if line.startswith('T1 M06'))
        self.assertEqual(final_lines[t1_idx - 1], '(PLAIN [1])')
        # Second op on T1 emitted on operation change without a tool change (on_motion).
        pecked_idx = final_lines.index('(PECKED [STEP] ] S9000 [)')
        t2_idx = final_lines.index('M01')
        self.assertGreater(pecked_idx, t1_idx)
        self.assertLess(pecked_idx, t2_idx)
        # First op of T2 emitted before M01 / T2 M06 (on_tool_change).
        self.assertEqual(final_lines[t2_idx - 1], '(REAM [FINAL)')

        # Executable words and independently decoded program are unchanged.
        self.assertEqual(self._executable_lines(final_lines), self._executable_lines(self.lines))
        self.assertEqual(read(self.machine, self.job, final_text), read(self.machine, self.job, self.text))

    def test_unrepresentable_names_and_block_breaks_are_refused(self):
        # Cutter display names: refused in on_begin naming the tool number,
        # leaving any existing destination file untouched.
        bad_cutters = (
            ('newline block break', 'End mill\nS9000 M03', r'tool T1 cutter name.*control or line-break'),
            ('carriage return block break', 'End mill\rG00 Z-50.', r'tool T1 cutter name.*control or line-break'),
            ('unicode line separator', 'End mill\u2028S9000', r'tool T1 cutter name.*control or line-break'),
            ('nul control byte', 'End mill\x00short', r'tool T1 cutter name.*control or line-break'),
            ('unrepresentable non-ASCII', 'エンドミル', r'tool T1 cutter name.*U\+30A8.*cannot be represented'),
            ('overlong block', 'A' * 1020, r'tool T1 cutter name.*1024'),
        )
        for label, bad_name, pattern in bad_cutters:
            with self.subTest(label), tempfile.TemporaryDirectory() as directory:
                j0 = job(drill_name=bad_name)
                m = machine(j0)
                j = job(camlib.ToolChangeTable.from_machine(m), drill_name=bad_name)
                path = Path(directory) / 'X7.NC'
                path.write_text('KEEP\n')
                with self.assertRaisesRegex((ValueError, camlib.SimulationError), pattern):
                    post_x7(j, 'top', machine=m, path=path, accept=ACCEPT)
                self.assertEqual(path.read_text(), 'KEEP\n')

        # Operation names at both on_tool_change (tool_ops) and on_motion sites.
        header = self.job.compile().setup('top').program_header()
        bad_ops = (
            ('op newline block break', 'plain\nS9000 M03', r'operation name.*control or line-break'),
            ('op crlf block break', 'plain\r\nM05', r'operation name.*control or line-break'),
            ('op unrepresentable non-ASCII', 'オペレーション', r'operation name.*U\+30AA.*cannot be represented'),
            ('op overlong block', 'A' * 1023, r'operation name.*1024'),
        )
        for label, bad_op, pattern in bad_ops:
            with self.subTest(label, site='on_tool_change'):
                post_cls = type('BadToolOp', (X7Post,), {'tool_ops': (bad_op,)})
                p = post_cls(self.machine)
                p.write_block('on_begin', replace(header, events=()), limit=32)
                tc = camlib.motion.ToolChange(
                    tool=header.tools[0].id,
                    number=1,
                    length_register=1,
                    position_after_mm=(*HOLES[0], APPROACH_Z),
                )
                with self.assertRaisesRegex(ValueError, pattern):
                    p.write_block('on_tool_change', tc, limit=8)
            with self.subTest(label, site='on_motion'):
                p = X7Post(self.machine)
                p.write_block('on_begin', replace(header, events=()), limit=32)
                move = camlib.motion.Motion(
                    id=1,
                    operation=bad_op,
                    tool=header.tools[0].id,
                    kind='rapid',
                    curve=camlib.motion.Line((8.0, 8.0, APPROACH_Z), (8.0, 8.0, 12.0)),
                )
                with self.assertRaisesRegex(ValueError, pattern):
                    p.write_block('on_motion', move, limit=8)

    def test_malformed_external_comments_are_still_refused(self):
        # Independent decoder must continue refusing malformed comment syntax,
        # comment breakouts, embedded control bytes, non-ASCII and overlong blocks.
        t1_line = next(line for line in self.lines if line.startswith('T1 M06'))
        op_line = next(line for line in self.lines if line == '(PLAIN)')
        for label, broken in (
            ('nested parens on M06', self.text.replace(t1_line, 'T1 M06 (END MILL (SHORT))', 1)),
            ('unmatched open paren on M06', self.text.replace(t1_line, 'T1 M06 (END MILL (SHORT)', 1)),
            ('unmatched close paren on M06', self.text.replace(t1_line, 'T1 M06 (END MILL SHORT))', 1)),
            ('comment breakout on M06', self.text.replace(t1_line, 'T1 M06 (A) S9000 (B)', 1)),
            ('nested parens on full-line comment', self.text.replace(op_line, '(PLAIN (1))', 1)),
            ('executable word after full-line comment', self.text.replace(op_line, '(PLAIN) S9000 M03', 1)),
            ('non-ASCII comment', self.text.replace(t1_line, 'T1 M06 (FRÄSER)', 1)),
            ('overlong comment block', self.text.replace(op_line, '(' + 'A' * 1023 + ')', 1)),
        ):
            with self.subTest(label):
                self.assertNotEqual(broken, self.text)
                with self.assertRaises(ValueError):
                    read(self.machine, self.job, broken)

        # Single physical block containing a raw newline must also be refused.
        decoder = X7Decoder(self.machine, self.job.compile().setup('top').program_header())
        with self.assertRaises(ValueError):
            decoder.read_line('T1 M06 (END MILL\nS9000 M03)')

    def test_same_tool_keeps_spindle_on_across_rpm_and_coolant_changes(self):
        from camlib.post import post_job, post_job_input
        from test_drill_cycles import linuxcnc

        drill, _ = tools()
        common = dict(retract_feed_mm_min=6000, tool_number=1, length_register=1)
        ops = (
            camlib.Drilling(
                'first', drill, HOLES[:1], 0.5, 12, feed_mm_min=150, spindle_rpm=6000, coolant='flood', **common
            ),
            # Same tool, RPM increase, same coolant: update RPM without stopping spindle or coolant.
            camlib.Drilling(
                'faster', drill, HOLES[1:], 0.5, 12, feed_mm_min=150, spindle_rpm=8000, coolant='flood', **common
            ),
            # Same tool, simultaneous RPM decrease and coolant off: update both without stopping spindle.
            camlib.Drilling(
                'slower_dry', drill, ((14, 6),), 0.5, 12, feed_mm_min=150, spindle_rpm=4000, coolant='off', **common
            ),
            # Same tool, same RPM, coolant back on: emit flood without stopping or restarting spindle.
            camlib.Drilling(
                'back_flood', drill, ((14, 12),), 0.5, 12, feed_mm_min=150, spindle_rpm=4000, coolant='flood', **common
            ),
        )
        setup = camlib.Setup(
            'top',
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
            tools=(drill,),
            operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
            initial_position_mm=(*HOLES[0], APPROACH_Z),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        )
        j_plain = camlib.Job('x7-same-tool', '1', (setup,))
        header = j_plain.compile().setup('top').program_header()
        table = (
            ToolSetting.for_tool(
                header.tools[0], number=1, length_register=1, position_after_mm=(*HOLES[0], APPROACH_Z)
            ),
        )
        m = define_x7_machine(
            'X7 test mill',
            table,
            m_codes=OEM,
            arc_radius_tolerance_mm=0.002,
            work_to_machine=WorkFrame(),
            linear_xy_rapids=True,
            dwell_max_s=1e5,
            **SETTINGS,
        )
        j = camlib.Job('x7-same-tool', '1', (replace(setup, tool_change=camlib.ToolChangeTable.from_machine(m)),))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'X7.NC'
            program = post_x7(j, 'top', machine=m, path=path, accept=ACCEPT)
            lines = path.read_text().splitlines()
        self.assertEqual(program.findings, ())
        # Only M05 at program end (none between same-tool ops).
        t1 = next(i for i, line in enumerate(lines) if line.startswith('T1 M06'))
        end_m05 = len(lines) - 1 - lines[::-1].index('M05')
        self.assertEqual(lines[end_m05 - 1], 'M09')
        body = lines[t1 : end_m05 - 1]
        self.assertNotIn('M05', body)
        controls = [line for line in body if line.startswith(('S', 'M08', 'M09'))]
        self.assertEqual(controls, ['S6000 M03', 'M08', 'S8000 M03', 'S4000 M03', 'M09', 'M08'])
        # Each live speed change must be immediately followed by the 3 s settling wait.
        for block in ('S8000 M03', 'S4000 M03'):
            self.assertEqual(body[body.index(block) + 1], 'G04 P3000')
        text = '\n'.join(lines) + '\n'
        read(m, j, text)

        # X7Decoder independently refuses missing/shortened speed-change waits,
        # stray waits, and whitespace variants that omit the settling wait.
        for label, broken in (
            ('missing 8000 rpm wait', text.replace('S8000 M03\nG04 P3000\n', 'S8000 M03\n', 1)),
            ('missing 4000 rpm wait', text.replace('S4000 M03\nG04 P3000\n', 'S4000 M03\n', 1)),
            ('two spaces without wait', text.replace('S8000 M03\nG04 P3000\n', 'S8000  M03\n', 1)),
            ('no space without wait', text.replace('S8000 M03\nG04 P3000\n', 'S8000M03\n', 1)),
            ('tab without wait', text.replace('S8000 M03\nG04 P3000\n', 'S8000\tM03\n', 1)),
            ('reversed order no space without wait', text.replace('S8000 M03\nG04 P3000\n', 'M03S8000\n', 1)),
            ('shortened speed-change wait', text.replace('S8000 M03\nG04 P3000\n', 'S8000 M03\nG04 P1000\n', 1)),
            ('stray G04 P3000', text.replace('M08\n', 'M08\nG04 P3000\n', 1)),
        ):
            with self.subTest(label):
                self.assertNotEqual(broken, text)
                with self.assertRaises(ValueError):
                    read(m, j, broken)

        # Export itself refuses a post that omits the speed-change settling wait,
        # including non-standard whitespace and M03/M3 variants accepted by LNCMillDecoder.
        for label, fmt in (
            ('single space', lambda s: f'{s} M03'),
            ('two spaces', lambda s: f'{s}  M03'),
            ('no space M03', lambda s: f'{s}M03'),
            ('no space M3', lambda s: f'{s}M3'),
            ('tab', lambda s: f'{s}\tM03'),
            ('reversed no space', lambda s: f'M03{s}'),
        ):
            with self.subTest('export refuses missing wait', variant=label), tempfile.TemporaryDirectory() as directory:

                class DropSpeedChangeWait(X7Post):
                    tool_spindles = ((6000, 'cw'),)

                    def on_spindle(self, event, _fmt=fmt):
                        if event.rpm in (8000, 4000):
                            d = self.machine.dialect
                            s_word = self.word(d.speed_word, event.rpm, dimensional=False)
                            # Write directly to _lines so the raw whitespace variant
                            # reaches X7Decoder verbatim during checked export.
                            self._lines.append(_fmt(s_word))
                            self._spindle_direction = event.direction
                            self._spindle_on = True
                            self._rpm = event.rpm
                            return
                        super().on_spindle(event)

                path = Path(directory) / 'X7.NC'
                path.write_text('KEEP\n')
                with self.assertRaises(camlib.SimulationError):
                    j.post_nc(
                        'top',
                        machine=m,
                        path=path,
                        accept=ACCEPT,
                        post=DropSpeedChangeWait,
                        decoder=X7Decoder,
                        lowering=LoweringOptions(native_arcs=True),
                    )
                self.assertEqual(path.read_text(), 'KEEP\n')

        # Python and Rust default posts agree and keep spindle on between same-tool ops.
        lm = linuxcnc(j_plain)
        py_nc = j_plain.post_nc('top', machine=lm, accept=ACCEPT).text
        rust = post_job(post_job_input(j_plain, 'top', machine=lm, accept=ACCEPT))
        self.assertTrue(rust['released'])
        self.assertEqual(rust['program'], py_nc)
        py_lines = py_nc.splitlines()
        m6 = py_lines.index('M6')
        final_m5 = len(py_lines) - 1 - py_lines[::-1].index('M5')
        py_body = py_lines[m6 : final_m5 - 1]
        self.assertNotIn('M5', py_body)
        py_controls = [line for line in py_body if line.startswith(('M3 ', 'M4 ', 'M7', 'M8', 'M9'))]
        self.assertEqual(py_controls, ['M3 S6000', 'M8', 'M3 S8000', 'M3 S4000', 'M9', 'M8'])

    def test_same_tool_coolant_flood_mist_switching_keeps_spindle_on_with_m9(self):
        from camlib.post import post_job, post_job_input
        from test_drill_cycles import linuxcnc

        drill, _ = tools()
        common = dict(retract_feed_mm_min=6000, tool_number=1, length_register=1)
        ops = (
            camlib.Drilling(
                'flood_start', drill, HOLES[:1], 0.5, 12, feed_mm_min=150, spindle_rpm=6000, coolant='flood', **common
            ),
            # Flood -> mist must emit M9 before M7 without stopping the spindle.
            camlib.Drilling(
                'to_mist', drill, HOLES[1:], 0.5, 12, feed_mm_min=150, spindle_rpm=6000, coolant='mist', **common
            ),
            # Simultaneous RPM decrease + mist -> flood must emit M3 S4500, M9, M8 without M5.
            camlib.Drilling(
                'slower_flood', drill, ((14, 6),), 0.5, 12, feed_mm_min=150, spindle_rpm=4500, coolant='flood', **common
            ),
        )
        setup = camlib.Setup(
            'top',
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
            tools=(drill,),
            operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
            initial_position_mm=(*HOLES[0], APPROACH_Z),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        )
        j = camlib.Job('coolant-switch', '1', (setup,))
        lm = replace(linuxcnc(j), flood=True, mist=True)
        py_nc = j.post_nc('top', machine=lm, accept=ACCEPT).text
        rust = post_job(post_job_input(j, 'top', machine=lm, accept=ACCEPT))
        self.assertTrue(rust['released'])
        self.assertEqual(rust['program'], py_nc)
        lines = py_nc.splitlines()
        m6 = lines.index('M6')
        final_m5 = len(lines) - 1 - lines[::-1].index('M5')
        self.assertEqual(lines[final_m5 - 1], 'M9')
        body = lines[m6 : final_m5 - 1]
        self.assertNotIn('M5', body)
        controls = [line for line in body if line.startswith(('M3 ', 'M4 ', 'M7', 'M8', 'M9'))]
        self.assertEqual(controls, ['M3 S6000', 'M8', 'M9', 'M7', 'M3 S4500', 'M9', 'M8'])

    def test_same_tool_stops_spindle_on_continuation_exceptions(self):
        from camlib.posted import OperationEvents, OperationUpdate

        def op_updates(
            op_id,
            *,
            work_offset=1,
            tool='d5',
            number=1,
            length_register=1,
            pose=(0.0, 0.0, 10.0),
            rpm=6000,
            direction='cw',
            coolant='flood',
        ):
            begin = (
                {'kind': 'work_offset', 'number': work_offset},
                {
                    'kind': 'tool_change',
                    'tool': tool,
                    'number': number,
                    'length_register': length_register,
                    'position_after_mm': list(pose),
                },
                {'kind': 'spindle', 'rpm': rpm, 'direction': direction},
                {'kind': 'coolant', 'mode': coolant},
            )
            end = (
                {'kind': 'coolant', 'mode': 'off'},
                {'kind': 'spindle', 'rpm': 0, 'direction': direction},
            )
            return (
                OperationUpdate(operation=op_id, stage='begin', completed=0, events=begin, report=None, frame=None),
                OperationUpdate(operation=op_id, stage='end', completed=1, events=end, report=None, frame=None),
            )

        class FakeSim:
            state = type('State', (), {'manifest': {'initial_position_mm': [0.0, 0.0, 10.0]}})()

            def __init__(self, updates):
                self._updates = updates

            def run_operations(self, progress_interval_s=None):
                yield from self._updates

        # 1. Direction reversal (cw -> ccw): spindle stops before starting CCW.
        rev = list(
            OperationEvents(
                FakeSim(op_updates('a', direction='cw') + op_updates('b', direction='ccw')),
                reuse_active_tool=True,
            )
        )
        stop_i = next(i for i, e in enumerate(rev) if e['kind'] == 'spindle' and e['rpm'] == 0)
        ccw_i = next(i for i, e in enumerate(rev) if e['kind'] == 'spindle' and e['direction'] == 'ccw')
        self.assertLess(stop_i, ccw_i)
        self.assertEqual(
            [(e['rpm'], e['direction']) for e in rev if e['kind'] == 'spindle'],
            [(6000, 'cw'), (0, 'cw'), (6000, 'ccw'), (0, 'ccw')],
        )

        # 2. Work-offset change (G54 -> G55): spindle stops before the new work_offset event.
        wo = list(
            OperationEvents(
                FakeSim(op_updates('a', work_offset=1) + op_updates('b', work_offset=2)),
                reuse_active_tool=True,
            )
        )
        stop_i = next(i for i, e in enumerate(wo) if e['kind'] == 'spindle' and e['rpm'] == 0)
        g55_i = next(i for i, e in enumerate(wo) if e['kind'] == 'work_offset' and e['number'] == 2)
        self.assertLess(stop_i, g55_i)

        # 3. Changed tool number, changed length register, or declared pose reset:
        # spindle must stop before the second tool_change event.
        for label, next_kwargs in (
            ('changed tool number', dict(number=2)),
            ('changed length register', dict(length_register=2)),
            ('declared pose reset', dict(pose=(5.0, 0.0, 10.0))),
        ):
            with self.subTest(label):
                events = list(
                    OperationEvents(
                        FakeSim(op_updates('a') + op_updates('b', **next_kwargs)),
                        reuse_active_tool=True,
                    )
                )
                stop_i = next(i for i, e in enumerate(events) if e['kind'] == 'spindle' and e['rpm'] == 0)
                tcs = [i for i, e in enumerate(events) if e['kind'] == 'tool_change']
                self.assertEqual(len(tcs), 2)
                self.assertLess(stop_i, tcs[1])

        # 4. Segmented run (used by MaterialCheck(after_operation=...)): keep
        # the held stop across segment boundaries so offline verification never
        # alters posted G-code; flush the stop on tool change and at stream end.
        seg_updates = (
            op_updates('a', rpm=6000)
            + op_updates('b', rpm=6000)
            + op_updates('c', tool='d8', number=2, length_register=2, rpm=3000)
        )
        source = OperationEvents(FakeSim(seg_updates), reuse_active_tool=True)
        source.segmented = True
        seg1 = list(source)
        self.assertEqual(source.boundary, 'a')
        self.assertFalse(any(e['kind'] == 'spindle' and e['rpm'] == 0 for e in seg1))
        source.boundary = None
        seg2 = list(source)
        self.assertEqual(source.boundary, 'b')
        self.assertEqual(seg2, [])
        source.boundary = None
        seg3 = list(source)
        self.assertEqual(source.boundary, 'c')
        self.assertEqual(seg3[0], {'kind': 'coolant', 'mode': 'off'})
        self.assertEqual(seg3[1], {'kind': 'spindle', 'rpm': 0, 'direction': 'cw'})
        self.assertEqual(seg3[3]['kind'], 'tool_change')
        self.assertEqual(seg3[3]['number'], 2)
        source.boundary = None
        tail = list(source)
        self.assertIsNone(source.boundary)
        self.assertEqual(
            tail,
            [
                {'kind': 'coolant', 'mode': 'off'},
                {'kind': 'spindle', 'rpm': 0, 'direction': 'cw'},
            ],
        )
        unsegmented = list(OperationEvents(FakeSim(seg_updates), reuse_active_tool=True))
        self.assertEqual(seg1 + seg2 + seg3 + tail, unsegmented)

        # 5. Zero-RPM and non-standard operation starts (CSS, beam, probing):
        # never merged; prior operation's coolant and spindle stop are flushed first.
        same_tc = {
            'kind': 'tool_change',
            'tool': 'd5',
            'number': 1,
            'length_register': 1,
            'position_after_mm': [0.0, 0.0, 10.0],
        }
        non_standard_cases = (
            (
                'zero-RPM',
                (
                    {'kind': 'work_offset', 'number': 1},
                    same_tc,
                    {'kind': 'spindle', 'rpm': 0, 'direction': 'cw'},
                    {'kind': 'coolant', 'mode': 'off'},
                ),
                lambda e: e['kind'] == 'work_offset',
                2,
            ),
            (
                'CSS (surface_speed)',
                (
                    {'kind': 'work_offset', 'number': 1},
                    same_tc,
                    {'kind': 'surface_speed', 'm_min': 180.0, 'max_rpm': 3000.0, 'direction': 'cw'},
                    {'kind': 'coolant', 'mode': 'flood'},
                ),
                lambda e: e['kind'] == 'surface_speed',
                1,
            ),
            (
                'beam',
                (
                    {'kind': 'work_offset', 'number': 1},
                    same_tc,
                    {'kind': 'beam', 'power_percent': 100.0},
                ),
                lambda e: e['kind'] == 'beam',
                1,
            ),
            (
                'probing',
                (
                    {'kind': 'work_offset', 'number': 1},
                    same_tc,
                    {'kind': 'probe', 'cycle': {'kind': 'surface'}},
                ),
                lambda e: e['kind'] == 'probe',
                1,
            ),
        )
        for label, next_begin, target_pred, target_occurrence in non_standard_cases:
            with self.subTest(label):
                next_updates = (
                    OperationUpdate(
                        operation='non_std', stage='begin', completed=1, events=next_begin, report=None, frame=None
                    ),
                    OperationUpdate(
                        operation='non_std',
                        stage='end',
                        completed=2,
                        events=({'kind': 'coolant', 'mode': 'off'}, {'kind': 'spindle', 'rpm': 0, 'direction': 'cw'}),
                        report=None,
                        frame=None,
                    ),
                )
                events = list(OperationEvents(FakeSim(op_updates('cut') + next_updates), reuse_active_tool=True))
                coolant_off_i = next(i for i, e in enumerate(events) if e['kind'] == 'coolant' and e['mode'] == 'off')
                spindle_stop_i = next(i for i, e in enumerate(events) if e['kind'] == 'spindle' and e['rpm'] == 0)
                target_indices = [i for i, e in enumerate(events) if target_pred(e)]
                self.assertGreaterEqual(len(target_indices), target_occurrence)
                target_i = target_indices[target_occurrence - 1]
                self.assertLess(coolant_off_i, target_i)
                self.assertLess(spindle_stop_i, target_i)

        # Consecutive zero-RPM ops also never merge (begin_modal returns None for rpm == 0).
        zero_pair = list(
            OperationEvents(
                FakeSim(op_updates('z1', rpm=0, coolant='off') + op_updates('z2', rpm=0, coolant='off')),
                reuse_active_tool=True,
            )
        )
        work_offsets = [i for i, e in enumerate(zero_pair) if e['kind'] == 'work_offset']
        self.assertEqual(len(work_offsets), 2)
        spindle_stops = [i for i, e in enumerate(zero_pair) if e['kind'] == 'spindle' and e['rpm'] == 0]
        self.assertEqual(len(spindle_stops), 4)
        self.assertLess(spindle_stops[1], work_offsets[1])

    def test_opt_in_g17_helices_and_decoder_bounds(self):
        from camlib.motion import Coolant, Helix, Line, Motion, Program, Spindle, ToolChange, WorkOffset
        from camlib.post import post_events

        holder = (camlib.HolderSection(35, 60, 6, 6),)
        mill = camlib.ToolAssembly(
            'flat6',
            camlib.EndMill(
                'em6',
                name='6 mm flat',
                diameter=6.0,
                flute_length=20,
                overall_length=60,
                shank_diameter=6.0,
                center_cutting=True,
            ),
            35,
            60,
            holder,
        )
        bore = camlib.Bore(
            'bore',
            mill,
            ((14.0, 8.0),),
            diameter_mm=10.0,
            floor_z_mm=4.0,
            stepdown_mm=2.0,
            clearance_z_mm=15.0,
            retract_z_mm=12.0,
            feed_mm_min=600.0,
            entry_feed_mm_min=300.0,
            retract_feed_mm_min=3000.0,
            spindle_rpm=6000,
            tool_number=1,
            length_register=1,
            coolant='flood',
            path_strategy='spiral',
        )
        setup = camlib.Setup(
            'top',
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.25),
            tools=(mill,),
            operations=(camlib.OperationNode(bore, sources=()),),
            initial_position_mm=(14.0, 8.0, APPROACH_Z),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        )
        bore_job_raw = camlib.Job('x7-bore', '1', (setup,))
        header = bore_job_raw.compile().setup('top').program_header()
        table = (
            ToolSetting.for_tool(
                header.tools[0], number=1, length_register=1, position_after_mm=(14.0, 8.0, APPROACH_Z)
            ),
        )
        common = dict(
            m_codes=OEM,
            arc_radius_tolerance_mm=0.002,
            work_to_machine=WorkFrame(),
            linear_xy_rapids=True,
            **SETTINGS,
        )
        m_off = define_x7_machine('X7 no helix', table, **common)
        m_on = define_x7_machine('X7 helix', table, helices=True, **common)
        self.assertFalse(m_off.helices)
        self.assertTrue(m_on.helices)

        # Invalid helix configurations remain refused.
        with self.assertRaisesRegex(ValueError, 'require arcs=True'):
            replace(m_on, arcs=False)
        with self.assertRaisesRegex(ValueError, '180 degrees per block'):
            define_x7_machine('X7 bad sweep', table, helices=True, **{**common, 'max_sweep_rad': math.tau})

        j_off = replace(bore_job_raw, setups=(replace(setup, tool_change=camlib.ToolChangeTable.from_machine(m_off)),))
        j_on = replace(bore_job_raw, setups=(replace(setup, tool_change=camlib.ToolChangeTable.from_machine(m_on)),))
        with tempfile.TemporaryDirectory() as directory:
            p_off = Path(directory) / 'off.nc'
            p_on = Path(directory) / 'on.nc'
            res_off = post_x7(j_off, 'top', machine=m_off, path=p_off, accept=ACCEPT)
            res_on = post_x7(j_on, 'top', machine=m_on, path=p_on, accept=ACCEPT)
            text_off = p_off.read_text()
            text_on = p_on.read_text()
        self.assertEqual(res_off.findings, ())
        self.assertEqual(res_on.findings, ())
        # Splitting full-turn Bore helices into 180-degree G02/G03 blocks cuts
        # line count dramatically while keeping modal continuation.
        self.assertLess(len(text_on.splitlines()), len(text_off.splitlines()) // 3)
        self.assertTrue(any(line.startswith(('G02 ', 'G03 ')) and ' Z' in line for line in text_on.splitlines()))
        self.assertTrue(any(line.startswith('X') and ' Z' in line and ' I' in line for line in text_on.splitlines()))
        self.assertIn('ZMIN=4.', text_on)
        read(m_on, j_on, text_on)

        # G18/G19 helices stay unverified on X7: direct posting refuses and
        # independent X7Decoder refuses tampered G18/G19 or >180-deg blocks.
        start = (0.0, 0.0, 20.0)
        t0 = (ToolSetting.for_tool(mill, number=1, length_register=1, position_after_mm=start),)
        m_direct = define_x7_machine('X7 direct', t0, helices=True, **common)
        m_direct_off = define_x7_machine('X7 direct off', t0, helices=False, **common)
        base_events = (
            WorkOffset(1),
            ToolChange(tool=mill.id, number=1, length_register=1, position_after_mm=start),
            Spindle(6000, 'cw'),
            Coolant('flood'),
            Motion(1, 'op', mill.id, Line(start, (0.0, 0.0, 5.0)), kind='rapid'),
            Motion(2, 'op', mill.id, Line((0.0, 0.0, 5.0), (5.0, 0.0, 5.0)), 600.0, kind='cut'),
        )
        g18_helix = Motion(
            3, 'op', mill.id, Helix((5.0, 0.0, 5.0), (0.0, 1.0, 0.0), (0.0, 0.0, 5.0), math.pi / 2, plane='xz'), 600.0
        )
        g17_helix = Motion(
            3, 'op', mill.id, Helix((5.0, 0.0, 5.0), (-5.0, 0.0, 4.0), (0.0, 0.0, 5.0), math.pi, plane='xy'), 600.0
        )
        tail = (
            Motion(4, 'op', mill.id, Line((0.0, 1.0, 0.0), (0.0, 1.0, 20.0)), 3000.0, kind='retract'),
            Coolant('off'),
            Spindle(0, 'cw'),
        )
        prog_g18 = Program('x7-g18h', '1', (mill,), start, (*base_events, g18_helix, *tail), tolerance_mm=0.01)
        with self.assertRaisesRegex(ValueError, 'G17'):
            list(post_events(prog_g18, prog_g18.events, machine=m_direct, post=X7Post, decoder=X7Decoder))
        # Under native_arcs=True, G18 helices lower cleanly to checked lines.
        lowered = ''.join(
            c.text
            for c in post_events(
                prog_g18,
                prog_g18.events,
                machine=m_direct,
                post=X7Post,
                decoder=X7Decoder,
                lowering=LoweringOptions(native_arcs=True),
            )
        )
        self.assertNotIn('G18\n', lowered)

        # Direct G17 helix succeeds with helices=True and decodes cleanly.
        tail17 = (
            Motion(4, 'op', mill.id, Line((-5.0, 0.0, 4.0), (-5.0, 0.0, 20.0)), 3000.0, kind='retract'),
            Coolant('off'),
            Spindle(0, 'cw'),
        )
        prog_g17 = Program('x7-g17h', '1', (mill,), start, (*base_events, g17_helix, *tail17), tolerance_mm=0.01)
        g17_text = ''.join(
            c.text for c in post_events(prog_g17, prog_g17.events, machine=m_direct, post=X7Post, decoder=X7Decoder)
        )
        self.assertIn('G03 X-5. Y0. Z4. I-5. J0.', g17_text)

        # Tampered decoder checks: G17 helix with helices=False, G18/G19 helices,
        # and full-circle (>180 deg) arc/helix blocks are all refused.
        def decode_with(machine_obj, nc_text):
            dec = X7Decoder(machine_obj, prog_g17)
            for ln in nc_text.splitlines():
                dec.read_line(ln, dict(id=1, operation='tamper', kind='cut'))

        with self.assertRaisesRegex(ValueError, 'helices=True'):
            decode_with(m_direct_off, g17_text)
        with self.assertRaisesRegex(ValueError, 'G17'):
            decode_with(
                m_direct,
                g17_text.replace('G03 X-5. Y0. Z4. I-5. J0.', 'G18\nG03 X0. Y1. Z0. K0. I-5.'),
            )
        with self.assertRaisesRegex(ValueError, '180 degrees per block'):
            decode_with(
                m_direct,
                g17_text.replace('G03 X-5. Y0. Z4. I-5. J0.', 'G03 X5. Y0. Z4. I-5. J0.'),
            )
        with self.assertRaisesRegex(ValueError, '180 degrees per block'):
            decode_with(
                m_direct,
                g17_text.replace('G03 X-5. Y0. Z4. I-5. J0.', 'G03 X5. Y0. I-5. J0.'),
            )

    def test_material_check_after_operation_preserves_same_tool_spindle(self):
        from camlib.material import Target
        from camlib.post import post_job, post_job_input
        from camlib.simulation import ToolChangePosition
        from camlib.verification import MaterialCheck, StockContactOptions, StreamChecks

        drill, em = tools()
        ops = (
            camlib.Facing(
                'face_rough',
                em,
                floor_z_mm=9.5,
                stepdown_mm=0.5,
                stepover_mm=3.0,
                edge_overlap_mm=1.0,
                clearance_z_mm=20.0,
                retract_z_mm=12.0,
                feed_z_mm=11.0,
                feed_mm_min=500,
                plunge_mm_min=200,
                spindle_rpm=6000,
                coolant='flood',
                tool_number=1,
                length_register=1,
            ),
            camlib.Facing(
                'face_finish',
                em,
                floor_z_mm=9.0,
                stepdown_mm=0.5,
                stepover_mm=3.0,
                edge_overlap_mm=1.0,
                clearance_z_mm=20.0,
                retract_z_mm=12.0,
                feed_z_mm=11.0,
                feed_mm_min=300,
                plunge_mm_min=150,
                spindle_rpm=6000,
                coolant='flood',
                tool_number=1,
                length_register=1,
            ),
            camlib.Drilling(
                'hole_1',
                drill,
                ((8.0, 8.0),),
                1.0,
                12.0,
                feed_mm_min=150,
                retract_feed_mm_min=1000,
                spindle_rpm=3000,
                coolant='flood',
                tool_number=2,
                length_register=2,
            ),
            camlib.Drilling(
                'hole_2',
                drill,
                ((20.0, 12.0),),
                1.0,
                12.0,
                feed_mm_min=150,
                retract_feed_mm_min=1000,
                spindle_rpm=3000,
                coolant='flood',
                tool_number=2,
                length_register=2,
            ),
        )
        stock = camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.5)
        region = camlib.PlanarRegion(
            'top', (camlib.Component(camlib.Boundary.polygon(((0, 0), (28, 0), (28, 16), (0, 16)))),)
        )
        target = Target('t', '1', region, 9.0, 0.0)
        tc = ToolChangePosition(gauge_z_mm=80.0, xy_mm=(2.0, 2.0))
        accept_all = ('unchecked_machine', 'violation', 'uncertain')

        def build(checks):
            setup = camlib.Setup('top', stock, (em, drill), ops, (2.0, 2.0, 20.0), tool_change=tc, verification=checks)
            j = camlib.Job('staged-spindle', '1', (setup,))
            header = j.compile().setup('top').program_header()
            table = tuple(
                ToolSetting.for_tool(
                    t, number=i, length_register=i, position_after_mm=(2.0, 2.0, 80.0 - t.gauge_length_mm)
                )
                for i, t in enumerate(header.tools, 1)
            )
            m = define_x7_machine(
                'X7 test mill',
                table,
                m_codes=OEM,
                arc_radius_tolerance_mm=0.002,
                work_to_machine=WorkFrame(),
                linear_xy_rapids=True,
                dwell_max_s=1e5,
                **SETTINGS,
            )
            return j, m

        base_j, base_m = build(StreamChecks(stock_contact=StockContactOptions()))
        base_rust = post_job(
            post_job_input(base_j, 'top', machine=base_m, accept=accept_all, lowering=LoweringOptions(native_arcs=True))
        )
        base_nc = base_rust['program']
        self.assertEqual(base_nc.splitlines().count('M05'), 3)

        # Independently collect the exact cumulative posted motion count at the
        # end of each operation from the unsegmented baseline run.
        expected_completed = {}
        with base_j.post(
            'top',
            machine=base_m,
            post=X7Post,
            decoder=X7Decoder,
            lowering=LoweringOptions(native_arcs=True),
        ) as base_run:
            base_run.wait()
            total = base_run.status()['available']
            self.assertEqual(total, base_rust['motions'])
            for i in range(total):
                op_id = base_run.posted_motion(i)['motion']['operation']
                expected_completed[op_id] = i + 1
        self.assertEqual(tuple(expected_completed), ('face_rough', 'face_finish', 'hole_1', 'hole_2'))
        self.assertEqual(expected_completed['hole_2'], base_rust['motions'])

        for stage in ('face_rough', 'face_finish', 'hole_1', 'hole_2'):
            with self.subTest(after_operation=stage):
                checks = StreamChecks(
                    stock_contact=StockContactOptions(),
                    material=(MaterialCheck(target, after_operation=stage),),
                )
                j, m = build(checks)
                rust = post_job(
                    post_job_input(j, 'top', machine=m, accept=accept_all, lowering=LoweringOptions(native_arcs=True))
                )
                self.assertTrue(rust['released'])
                # Offline MaterialCheck(after_operation=...) must not alter posted G-code.
                self.assertEqual(rust['program'], base_nc)
                with tempfile.TemporaryDirectory() as directory:
                    path = Path(directory) / 'X7.NC'
                    post_x7(j, 'top', machine=m, path=path, accept=set(accept_all))
                    self.assertEqual(path.read_text(), base_nc)
                # Verify PostedRun actually executes the staged MaterialCheck at the exact
                # operation boundary (matching independently collected posted motions and Rust).
                with j.post(
                    'top',
                    machine=m,
                    post=X7Post,
                    decoder=X7Decoder,
                    lowering=LoweringOptions(native_arcs=True),
                ) as run:
                    run.wait()
                    mat = run.verification_status(sample_limit=0)['material']
                self.assertEqual(mat['after_operation'], stage)
                self.assertEqual(mat['status'], 'complete')
                self.assertEqual(mat['completed'], expected_completed[stage])
                if stage in ('face_rough', 'hole_1', 'hole_2'):
                    rust_mat_completed = next(
                        f['completed'] for f in rust['findings'] if f['findings'] and 'gouge' in f['findings'][0]
                    )
                    self.assertEqual(rust_mat_completed, expected_completed[stage])


if __name__ == '__main__':
    unittest.main()
