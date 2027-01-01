"""Axis words a straight move leaves out (#367): an axis still where the
controller placed it (the start pose, a tool change's machine position) gets
no word until the program writes it, since a word, even of the same value,
commands the axis through the controller's actual work offset. The Python
default post, its native formatter and the Rust post write the same blocks."""

from dataclasses import replace
import json
import unittest

import camlib
from camlib import ToolChangeInPlace, ToolChangePosition, ToolSetting
from camlib.export import ExportRefused
from camlib.machine import (
    AllowedContact,
    Axis,
    Box,
    MachineBody,
    MachineCheckOptions,
    MachineModel,
    ToolCalibration,
    ToolChangeRoute,
)
from camlib.motion import WorkFrame
from camlib.post import GCodeDialect, GCodePost, post_job, post_job_input
from camlib.verification import StockContactOptions
from support.facing import facing_job
from test_rust_post import ROOT, example, plain
from test_tool_change_pose import job as drilling_job, machine as mill, tools as drilling_tools

# Work zero in machine coordinates: the mill homes at X 0, Y 0 (its travel
# minimums) and Z 0 (its maximum), 250, 200 and 150 mm from work zero.
ORIGIN = (250.0, 200.0, -150.0)


def homed_model(tool, register, work_error_mm, z_max_mm=0):
    """A mill homed on its limits, the work frame known to +-work_error_mm.
    z_max_mm: the Z travel maximum (home is Z 0)."""
    g = tool.gauge_length_mm
    return MachineModel(
        1,
        'mm',
        'homed-at-limits',
        '1',
        'milling',
        (Axis('head', 0, 500), Axis('head', 0, 400), Axis('head', -300, z_max_mm)),
        1,
        WorkFrame(ORIGIN),
        (-work_error_mm,) * 3,
        (work_error_mm,) * 3,
        (0, 0, 0),
        None,
        'linear',
        'synthetic exact-stop controller',
        (ToolCalibration(tool.id, register, (), (0, 0, g), (0, 0, g)),),
        (MachineBody('head', 'spindle_head', 'head', (Box((-1, -1, 0), (1, 1, 10)),), {}),),
        {'column': 'synthetic stand', 'table': 'remote support', 'enclosure': 'open stand'},
        (AllowedContact(('head', '@tool'), 'tool mounted in spindle'),),
        {
            tool.id: ToolChangeRoute(
                'synthetic complete indexing enclosure', (), (Box((-20, -20, -g - 1), (20, 20, 1)),), ('@tool',), ()
            )
        },
        (),
        MachineCheckOptions(0.00001, 0.05, 1_000_000, 128, StockContactOptions()),
    )


def facing_from_home(work_error_mm=0.02, tool_change=None):
    """A Facing whose start is the home pose, and the homed LinuxCNC mill.
    tool_change: the setup's (ToolChangeInPlace unless given), from the
    home pose."""
    spec = facing_job()
    tool = spec['tools'][0]
    home = (-ORIGIN[0], -ORIGIN[1], -ORIGIN[2] - tool.gauge_length_mm)
    setup = camlib.Setup(
        'top',
        stock=spec['stock'],
        tools=spec['tools'],
        operations=tuple(camlib.OperationNode(op, sources=()) for op in spec['operations']),
        initial_position_mm=home,
        tool_change=ToolChangeInPlace() if tool_change is None else tool_change(tool, home),
    )
    job = camlib.Job('facing-from-home', '1', (setup,))
    setting = ToolSetting.for_tool(tool, number=1, length_register=1)
    m = mill(
        {},
        dialect=GCodeDialect.linuxcnc(dwell_max_s=1e5),
        mode='preserve_spindle',
        tool_table=(setting,),
        work_to_machine=WorkFrame(ORIGIN),
        crash_model=homed_model(tool, 1, work_error_mm),
    )
    return job, m, home


def motion_blocks(text):
    return [line for line in text.splitlines() if line.split()[:1] in (['G0'], ['G1'], ['G2'], ['G3'])]


class StartPoseTest(unittest.TestCase):
    def test_first_move_from_a_pose_on_the_travel_limits_names_only_the_axis_it_moves(self):
        job, m, home = facing_from_home()
        released = job.post_nc('top', machine=m)
        blocks = motion_blocks(released.text)
        # Z down from home: X and Y are where the controller homed them, so
        # the block names Z only. Then the first XY traverse names X and Y,
        # and Z, which the first block wrote.
        self.assertEqual(blocks[0], 'G0 Z12')
        self.assertTrue(blocks[1].startswith('G0 X') and ' Y' in blocks[1] and blocks[1].endswith(' Z12'), blocks)
        self.assertNotIn(f'X{home[0]:g}', released.text)
        # The machine check holds the unwritten X and Y exactly at home, on
        # their minimums, with a nonzero calibration interval: clear.
        self.assertEqual(released.machine['status'], 'clear', released.machine)
        self.assertTrue(released.machine['complete'])
        self.assertEqual(tuple(released.findings), ())
        # X and Y stay unnamed as the tool comes down: their words could take
        # them past their travel. The program rests on the machine standing there.
        self.assertEqual(len(released.premises), 1)
        self.assertIn('does not name X and Y before the tool first comes down', released.premises[0])
        self.assertIn(f'stand at work X{home[0]:g} Y{home[1]:g} then', released.premises[0])
        self.assertIn('past the end of its travel', released.premises[0])
        # The Rust post writes the same program and releases it too.
        source = post_job_input(job, 'top', machine=m, run_id='homed-facing-fixture')
        source['manifest']['run']['id'] = 'homed-facing-fixture'
        rust = post_job(source)
        self.assertTrue(rust['released'], rust.get('refused'))
        self.assertEqual(rust['program'], released.text)
        self.assertEqual(rust['machine']['status'], 'clear')
        self.assertEqual(rust['premises'], list(released.premises))
        # tests/machine.rs posts this input without Python.
        path = ROOT / 'fixtures/posts/rust/homed-facing'
        self.assertEqual(plain(source), json.loads(path.with_suffix('.json').read_text()))
        self.assertEqual(released.text, path.with_suffix('.nc').read_text())

    def test_a_table_pose_no_word_says_and_the_setup_does_not_start_at(self):
        # In inches at four decimals the change position's X 10 is X0.3937, read as 9.99998, and Y 20 is Y0.7874, 19.99996.
        # The program names both there before the tool comes down, so its moves set out from those, and the replay had
        # the tool 0.00002 beside them at the pose of the table: every such program was refused.
        for x, y in ((10.0, 20.0), (9.999985, 25.4), (25.4, 50.8)):

            def table(tool, home, at=(x, y)):
                return camlib.ToolChangeTable({tool.id: (*at, home[2])})

            job, m, home = facing_from_home(tool_change=table)
            tool = job.setups[0].tools[0]
            declared = m.crash_model
            route = declared.tool_change_routes[tool.id]
            there = replace(route, before_index_mm=((None, None, 0.0), (ORIGIN[0] + x, ORIGIN[1] + y, 0.0)))
            m = replace(
                m,
                output_units='inch',
                decimals=4,
                tool_change_position_mode='table',
                tools=(ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=(x, y, home[2])),),
                crash_model=replace(declared, tool_change_routes={tool.id: there}),
            )
            with self.subTest(x=x, y=y):
                released = job.post_nc('top', machine=m)
                over = f'G0 X{x / 25.4:.4f} Y{y / 25.4:.4f}'.replace('.0000', '')
                self.assertEqual(motion_blocks(released.text)[0], over)
                self.assertEqual(released.machine['status'], 'clear', released.machine)
                self.assertTrue(released.machine['complete'])
                self.assertEqual((tuple(released.findings), released.premises), ((), ()))
                rust = post_job(post_job_input(job, 'top', machine=m))
                self.assertTrue(rust['released'], rust.get('refused'))
                self.assertEqual(rust['program'], released.text)
                self.assertEqual(rust['machine']['status'], 'clear')
                # The machine starts where the setup does, and the tool where the change's words have it.
                with job.post('top', machine=m) as run:
                    run.wait()
                    stands = run.posting_manifest().get('decoded_initial_position_mm')
                    start = json.loads(run.wait_ready().payload.tobytes())['initial_position_mm']
                    first = run.posted_motion(0)
                self.assertEqual(stands, None if x == 25.4 else list(home))
                if stands is not None:
                    self.assertEqual(start, first['motion']['curve']['start'])

    def test_python_hooks_and_native_formatter_write_the_same_blocks(self):
        job, m, _ = facing_from_home()
        native = job.post_nc('top', machine=m).text

        class Hooks(GCodePost):
            # The same post through the Python hooks (an override turns the
            # native formatter off).
            def on_motion(self, motion):
                return super().on_motion(motion)

        self.assertEqual(job.post_nc('top', machine=m, post=Hooks).text, native)

    def test_without_the_rule_the_machine_check_refuses_the_first_block(self):
        # The program as posted before #367 (every word on every block): the
        # first block commands X and Y at home through the work offset, which
        # straddles the minimums by the calibration interval.
        job, m, home = facing_from_home()

        class EveryWord(GCodePost):
            def on_motion(self, motion):
                self._placed = (False, False, False)
                return super().on_motion(motion)

        with self.assertRaises(ExportRefused) as refused:
            job.post_nc('top', machine=m, post=EveryWord)
        self.assertEqual(refused.exception.statuses, ('uncertain',))
        posted = job.post_nc('top', machine=m, post=EveryWord, accept={'uncertain'})
        self.assertEqual(motion_blocks(posted.text)[0], f'G0 X{home[0]:g} Y{home[1]:g} Z12')
        details = ' '.join(f['detail'] for f in posted.machine['findings'])
        self.assertIn('straddles the minimum 0.000000 mm', details)


class CutUnderThePoseTest(unittest.TestCase):
    """The first cut right below where the controller placed the axes: they are sent to their work position before it."""

    def program(self, pose, *cuts, mode='table', **settings):
        from camlib.motion import Program, Spindle, ToolChange, WorkOffset

        tool = drilling_tools()[0]
        events = (WorkOffset(1), ToolChange(tool.id, 1, 1, pose), Spindle(3000, 'cw'), *cuts)
        header = Program('under', '1', (tool,), pose, events)
        m = mill({tool.id: pose}, mode=mode, **settings)
        return header, replace(
            m, tools=(ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=pose),)
        )

    def moves(self, *points):
        from camlib.motion import Line, Motion

        tool = drilling_tools()[0].id
        return [
            Motion(k, 'op', tool, Line(a, b), feed, kind)
            for k, (a, (b, kind, feed)) in enumerate(zip([points[0], *(p[0] for p in points[1:])], points[1:]), 1)
        ]

    def text(self, header, machine, post=GCodePost):
        from camlib.post import post_program

        chunks = post_program(header, machine=machine, post=post)
        return [line['text'] for c in chunks for line in c.data['lines']]

    def test_x_and_y_are_named_before_the_tool_goes_in(self):
        class Hooks(GCodePost):
            def on_motion(self, motion):
                return super().on_motion(motion)

        pose = (0.0, 0.0, 30.0)
        way = self.moves(
            pose,
            ((0.0, 0.0, 5.0), 'rapid', None),
            ((0.0, 0.0, -5.0), 'plunge', 100.0),
            ((20.0, 0.0, -5.0), 'cut', 600.0),
        )
        header, m = self.program(pose, *way)
        for post in (GCodePost, Hooks):
            with self.subTest(post=post.__name__):
                self.assertEqual(
                    motion_blocks('\n'.join(self.text(header, m, post))),
                    ['G0 Z5', 'G1 X0 Y0 F100', 'G1 X0 Y0 Z-5 F100', 'G1 X20 Y0 Z-5 F600'],
                )

    def test_a_place_no_word_says_is_named_in_the_cut(self):
        pose = (0.12345, 0.0, 30.0)
        way = self.moves(pose, ((0.12345, 0.0, 5.0), 'rapid', None), ((0.12345, 0.0, -5.0), 'plunge', 100.0))
        header, m = self.program(pose, *way)
        self.assertEqual(
            motion_blocks('\n'.join(self.text(header, m))),
            ['G0 Z5', 'G1 Y0 F100', 'G1 X0.123 Y0 Z-5 F100'],
        )


class BeamUnderThePoseTest(unittest.TestCase):
    def test_a_beam_fires_at_its_work_position(self):
        from camlib.motion import Beam

        m = mill({'drill3': (0.0, 0.0, 1.5)}, dialect=GCodeDialect.linuxcnc(beam_s_max=1000))
        post = GCodePost(m)
        post._placed, post.position_mm = (True, True, True), (0.0, 0.0, 1.5)
        self.assertEqual(post.write_block('on_beam', Beam(0)), ['M5'])
        self.assertEqual(post._placed, (True, True, True))
        # X and Y; the height is the controller's.
        self.assertEqual(post.write_block('on_beam', Beam(100))[0], 'G0 X0 Y0')
        self.assertEqual(post._placed, (False, False, True))
        # Named once: the next pierce is where a traverse went.
        self.assertFalse(post.write_block('on_beam', Beam(100))[0].startswith('G0'))

    def beam_job(self, start):
        from test_thermal_leads import LIMITS, cut_job

        tool, job = cut_job(camlib.Lead(2, 2), camlib.Lead(2, 2), (55, 40))
        job = replace(job, setups=(replace(job.setups[0], initial_position_mm=start),))
        machine = camlib.Machine(
            'plasma',
            (ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=start),),
            dialect=GCodeDialect(beam_s_max=1),
            tool_change_position_mode='preserve_tip',
            output_units='mm',
            decimals=3,
            planes=('xy', 'xz', 'yz'),
            max_sweep_rad=6.283185307179586,
            flood=False,
            mist=False,
            **LIMITS,
        )
        return job, machine

    def pierce(self):
        from camlib.simulation import OperationUpdate

        job, _ = self.beam_job((0, 0, 7.5))
        position = (0, 0, 7.5)
        with job.regenerate() as run:
            for item in run:
                update = item.update
                if isinstance(update, OperationUpdate):
                    if any(e['kind'] == 'beam' and e['power_percent'] for e in update.events):
                        return position
                elif getattr(update, 'motion', None):
                    position = tuple(update.motion['curve']['end'])

    def test_a_program_that_starts_where_it_pierces(self):
        from camlib import LoweringOptions

        x, y, z = self.pierce()
        x, y = round(x, 3), round(y, 3)
        job, machine = self.beam_job((x, y, z))
        lowering = LoweringOptions(native_arcs=True)
        text = job.post_nc('sheet', machine=machine, lowering=lowering, accept={'unchecked_machine'}).text
        lines = text.splitlines()
        on = lines.index('M3 S1')
        self.assertEqual(lines[on - 1], f'G0 X{x:g} Y{y:g}')
        # Under the torch the height is the controller's: no block and no word for it.
        self.assertFalse([line for line in lines[on:] if ' Z' in line])
        rust = post_job(post_job_input(job, 'sheet', machine=machine, lowering=lowering, accept=('unchecked_machine',)))
        self.assertEqual(rust['program'].splitlines(), lines, rust.get('refused'))

    def test_a_start_no_word_says(self):
        # Inch output: 57 mm is X2.2441, read as 57.00014. The head is taken to stand there and the program says so.
        from camlib import LoweringOptions

        x, y, z = self.pierce()
        lowering = LoweringOptions(native_arcs=True)
        for mode in ('preserve_tip', 'table'):
            job, machine = self.beam_job((x, y, z))
            machine = replace(machine, output_units='inch', decimals=4, tool_change_position_mode=mode)
            if mode == 'table':
                change = camlib.ToolChangeTable.from_machine(machine)
                job = replace(job, setups=(replace(job.setups[0], tool_change=change),))
            with self.subTest(mode):
                text = job.post_nc('sheet', machine=machine, lowering=lowering, accept={'unchecked_machine'}).text
                lines = text.splitlines()
                on = lines.index('M3 S1')
                self.assertEqual(lines[on - 1], f'G0 X{x / 25.4:.4f} Y{y / 25.4:.4f}')
                rust = post_job(
                    post_job_input(job, 'sheet', machine=machine, lowering=lowering, accept=('unchecked_machine',))
                )
                self.assertEqual((rust['program'] or '').splitlines(), lines, rust.get('refused'))


class CompensationUnderThePoseTest(unittest.TestCase):
    """G41 on its own block: the control joins it with the next block, which must be the lead-in."""

    def test_the_axes_are_over_the_work_before_it(self):
        from camlib.motion import CutterCompensation, Line, Motion

        m = mill({'drill3': (0.0, 0.0, 2.0)})
        for own_block in (True, False):
            dialect = replace(m.dialect, compensation_with_move=not own_block)
            machine = replace(m, dialect=dialect, tools=(replace(m.tools[0], diameter_register=1),))
            post = GCodePost(machine)
            post._placed, post.position_mm, post._plane = (True, True, True), (0.0, 0.0, 2.0), 'xy'
            post._tool_setting = machine.tools[0]
            lines = post.write_block('on_cutter_compensation', CutterCompensation('left'))
            lines += post.write_block('on_motion', Motion(1, 'op', 'drill3', Line((0, 0, 2), (5, 0, 2)), 100, 'cut'))
            with self.subTest(own_block=own_block):
                self.assertEqual(
                    lines,
                    ['G0 X0 Y0 Z2', 'G41 D1', 'G1 X5 Y0 Z2 F100']
                    if own_block
                    else ['G1 Y0 Z2 F100', 'G1 G41 D1 X5 Y0 Z2 F100'],
                )


class OutsideAMoveTest(unittest.TestCase):
    """A block outside a planned move may name the position the machine is at, and nothing else."""

    def test_only_a_block_that_goes_nowhere_is_read(self):
        from camlib.post import GCodeDecoder, NativeGCodeDecoder

        header, m = CutUnderThePoseTest().program((0.0, 0.0, 30.0))
        for reader in (GCodeDecoder, NativeGCodeDecoder):
            with self.subTest(reader.__name__):
                d = reader(m, header)
                d.read(['G21', 'G90', 'G91.1', 'G17', 'G94', 'G97', 'G40', 'G49', 'G80', 'G92.1', 'G61.1', 'M5', 'M9'])
                d.read(['G54'])
                d.read(['T1', 'M6', 'G43 H1'])
                self.assertEqual(d.read(['G0 X0 Y0']), [])
                self.assertEqual(d.read(['G1 X0 Y0 Z30 F100']), [])
                for block in ('G0 X0.001', 'G1 Z29 F100', 'G2 X0 Y0 I5 J0 F100'):
                    with self.assertRaisesRegex(ValueError, 'unknown attribution'):
                        d.read([block])
                self.assertEqual(tuple(d.position), (0.0, 0.0, 30.0))


class OffsetBlockTest(unittest.TestCase):
    """#369: Haas and FANUC headers clear the local shift with G52 X0 Y0 Z0
    (Haas also mirror image, G100 X0 Y0 Z0). Those blocks set an offset or
    a mode and move no axis; their decoders read them so (hold_axes), and
    the machine check keeps the axes they name exactly at home."""

    def facing(self, controller):
        # The FANUC reference declares where M6 leaves the spindle: here the
        # table pose of the tool is the home pose the program starts at.
        table = controller == 'fanuc_0imb_post'
        job, _, home = facing_from_home(
            tool_change=(lambda tool, home: camlib.ToolChangeTable({tool.id: home})) if table else None
        )
        tool = facing_job()['tools'][0]
        declared = dict(
            output_units='mm',
            decimals=3,
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=6.283185307179586,
            tool_changes=True,
            flood=True,
            rapid_mm_min=6000,
            tool_change_position_mode='preserve_spindle',
            # FANUC activates the length offset with G1 G43 H Z (B-63844EN
            # pp. 199-206), which commands Z: there Z is homed below its
            # maximum, X and Y still on their minimums.
            crash_model=homed_model(tool, 1, 0.02, z_max_mm=50 if table else 0),
        )
        setting = ToolSetting.for_tool(tool, number=1, length_register=1)
        module = example(controller)
        if controller == 'haas_ngc_post':
            m = module.define_machine(
                'Haas homed at its limits',
                (setting,),
                traverse_feed_mm_min=3000,
                coordinate_system='fanuc',
                h_t_agreement=True,
                g92_shift_mm=(0, 0, 0),
                rotation_scaling=False,
                work_to_machine=WorkFrame(ORIGIN),
                **declared,
            )
            return job, m, module.HaasNGCPost, module.HaasNGCDecoder
        declared['tool_change_position_mode'] = 'table'
        m = module.define_machine(
            'FANUC homed at its limits',
            (replace(setting, position_after_mm=home),),
            startup_units='mm',
            startup_standard_modes=True,
            g92_shift_mm=(0, 0, 0),
            m_codes=dict(
                tool_change='M6', spindle_cw='M3', spindle_ccw='M4', spindle_off='M5', coolant_off='M9', flood='M8'
            ),
            traverse_feed_mm_min=3000,
            work_to_machine=WorkFrame(ORIGIN),
            **declared,
        )
        return job, m, module.Fanuc0iMBPost, module.Fanuc0iMBDecoder

    def test_haas_and_fanuc_headers_leave_the_axes_at_home(self):
        for controller, block in (('haas_ngc_post', 'G52 X0 Y0 Z0'), ('fanuc_0imb_post', 'G52 X0. Y0. Z0.')):
            with self.subTest(controller):
                job, m, post, decoder = self.facing(controller)
                released = job.post_nc('top', machine=m, post=post, decoder=decoder)
                self.assertIn(block, released.text.splitlines())
                # X and Y are not written before the first traverse; the
                # header names them only as G52's (and G100's) parameters.
                self.assertEqual(released.machine['status'], 'clear', released.machine)
                self.assertTrue(released.machine['complete'])
                self.assertEqual(tuple(released.findings), ())
                if controller == 'haas_ngc_post':
                    self.assertIn('G100 X0 Y0 Z0', released.text.splitlines())
                    # The Rust Haas post and decoder release the same program.
                    rust = post_job(post_job_input(job, 'top', machine=m))
                    self.assertTrue(rust['released'], rust.get('refused'))
                    self.assertEqual(rust['program'], released.text)
                    self.assertEqual(rust['machine']['status'], 'clear')

    def test_a_block_no_decoder_classifies_still_commands_its_axes(self):
        # The same header read by a decoder that does not classify it: the
        # axis letters count as words, which command the axes at home
        # through the work offset, straddling the minimums by the interval.
        for controller in ('haas_ngc_post', 'fanuc_0imb_post'):
            with self.subTest(controller):
                job, m, post, decoder = self.facing(controller)

                class Unclassified(decoder):
                    def hold_axes(self):
                        pass

                with self.assertRaises(ExportRefused) as refused:
                    job.post_nc('top', machine=m, post=post, decoder=Unclassified)
                self.assertEqual(refused.exception.statuses, ('uncertain',))
                posted = job.post_nc('top', machine=m, post=post, decoder=Unclassified, accept={'uncertain'})
                details = ' '.join(f['detail'] for f in posted.machine['findings'])
                self.assertIn('straddles the minimum 0.000000 mm of declared [0, 500] machine travel', details)


class ToolChangeTest(unittest.TestCase):
    def test_z_home_tool_change_places_z_until_the_program_moves_it(self):
        m = mill(
            {},
            mode='z_home',
            tool_table=tuple(
                ToolSetting.for_tool(t, number=k, length_register=k)
                for k, t in enumerate(reversed(drilling_tools()), 1)
            ),
            tool_change_home_z_mm=92,
            work_to_machine=WorkFrame(),
        )
        # Z home puts the second tool's tip (gauge 80) at the drilling
        # clearance, 12: its first move keeps Z.
        job = drilling_job(ToolChangePosition(gauge_z_mm=92))
        released = job.post_nc('top', machine=m, accept={'unchecked_machine'})
        lines = released.text.splitlines()
        changes = [i for i, line in enumerate(lines) if 'M6' in line.split()]
        self.assertEqual(len(changes), 2)
        first = [next(line for line in lines[c:] if line.split()[0] in ('G0', 'G1')) for c in changes]
        # The first tool (gauge 75) comes down from Z home to the clearance:
        # X and Y are still where the controller started, so Z only. The
        # second keeps the Z M6 sent it to and writes no Z word; X and Y,
        # written since, are written.
        self.assertEqual(first, ['G0 Z12', 'G0 X8 Y8'], lines)
        rust = post_job(post_job_input(job, 'top', machine=m, accept={'unchecked_machine'}))
        self.assertTrue(rust['released'])
        self.assertEqual(rust['program'], released.text)

    def test_placed_axes_follow_the_blocks_each_hook_writes(self):
        from camlib.motion import Cycle, ToolChange

        def post(mode, **settings):
            m = mill({'drill3': (0.0, 0.0, 40.0), 'drill5': (0.0, 0.0, 40.0)}, mode=mode, **settings)
            p = GCodePost(m)
            p.write_block(
                'on_begin', replace(drilling_job(None).compile().setup('top').program_header(), events=()), limit=32
            )
            return p

        p = post('table')
        self.assertEqual(p._placed, (True, True, True))
        p.write_block('on_tool_change', ToolChange('drill3', 1, 1, (0, 0, 40)))
        self.assertEqual(p._placed, (True, True, True))
        p.write_block('on_cycle', Cycle('drill', (8, 8), 4, 11, 40, 150, 3))
        self.assertEqual(p._placed, (False, False, False))
        p = post('z_home', tool_change_home_z_mm=100, work_to_machine=WorkFrame())
        p._placed = (False, False, False)
        p.write_block('on_tool_change', ToolChange('drill3', 1, 1, (0, 0, 25)))
        self.assertEqual(p._placed, (False, False, True))
        p = post('preserve_tip')
        p._placed = (False, False, False)
        p.write_block('on_tool_change', ToolChange('drill3', 1, 1, (0, 0, 40)))
        self.assertEqual(p._placed, (False, False, False))

    def test_a_block_the_decoder_held_leaves_placed_axes_placed(self):
        # The post keeps placed axes as the machine check reads the blocks:
        # after the decoder held a block, its axis letters are parameters.
        p = GCodePost(mill({'drill3': (0.0, 0.0, 40.0)}, mode='preserve_tip'))
        p._placed = (True, True, True)
        p._lines = ['G52 X0 Y0 Z0', 'G4 P1']
        p._track_placed('on_dwell', (True, False))
        self.assertEqual(p._placed, (True, True, True))
        p._track_placed('on_dwell')
        self.assertEqual(p._placed, (False, False, False))
        # _hold_placed tracks the hook's blocks again from the state before
        # it, leaving out those held; with none held it changes nothing.
        p._lines = ['G52 X0 Y0 Z0', 'G0 Y5']
        p._hold_placed('on_dwell', (True, True, True), (True, False))
        self.assertEqual(p._placed, (True, False, True))
        p._hold_placed('on_dwell', (True, True, True), ())
        self.assertEqual(p._placed, (True, False, True))


if __name__ == '__main__':
    unittest.main()
