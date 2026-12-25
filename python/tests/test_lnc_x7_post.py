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


def job(tool_change=None):
    """A drill (one plain hole, one chip-breaking pecked hole written as moves)
    and a reamer (G85 cycle): two tool changes, explicit moves and a cycle."""
    drill, _ = tools()
    holder = (camlib.HolderSection(35, 60, 6, 6),)
    reamer = camlib.ToolAssembly(
        'ream52',
        camlib.EndMill('r52', diameter=5.2, flute_length=20, overall_length=60, center_cutting=False),
        35,
        60,
        holder,
    )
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
        self.assertEqual(self.lines[i - 1].split()[-1][0], 'F')
        self.assertEqual(self.program.findings, ())

    def test_mutations_are_refused(self):
        text = self.text
        xy = next(line for line in self.lines if line.startswith('G00 X') and 'Z' not in line)
        for name, broken in (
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


if __name__ == '__main__':
    unittest.main()
