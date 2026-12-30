"""One program for a whole job on a rotary machine (#2, #3, #5): its index moves and brakes, the machine's bodies along
it from the first block to the last, and what its moves take. The part is the 40 mm square bar of test_indexed_job, one
slot in each face, on a table A that turns it about -X; the words are worked by hand for it.

The table's axis is the bar's own, at the machine's zero, so every face comes up in the same place and a setup's X Y Z
are the machine's: the part's -Y, up at A 90, is the setup's Z, and the part's +Z its Y. The slot goes from X-5 to X45 at
Z15, five deep. The tool is 70 long: with its tip at Z30 the spindle is at machine Z100. The index position X20 Y0 Z150
has the tip at Z80 while the table turns."""

from dataclasses import replace
from functools import partial
import json
import math
from pathlib import Path
import re
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import camlib
from camlib.dynamics import MotionPolicy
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
from camlib.motion import (
    AxisJoints,
    AxisTurn,
    Dwell,
    Line,
    Motion,
    Program,
    RotaryClamp,
    Spindle,
    ToolChange,
    WorkFrame,
    WorkOffset,
)
from camlib.multiaxis_post import PoseBlock, RotaryGCodePost
from camlib.post import Cancellation, PostEngine, RotarySetup, ToolSetting, post_setups
from camlib.verification import StockContactOptions
from test_indexed_job import BAR, CHECKS, FACES, MILL, START, engine, job, slot, table
from test_rotary import square_bar
from test_rotary_posts import (
    COMPOUND,
    FRONT,
    HAAS,
    LENGTH,
    SETTINGS,
    changed,
    cutting,
    haas,
    haas_machine,
    haas_words,
    lathe_or_mill,
    linuxcnc,
    move,
    numbers,
    one_axis,
    program,
    second,
    swap,
    tool,
    trunnion,
    words,
)

INDEX = (20, 0, 150)
# LinuxCNC's own interpreter has no M10 and M11 (interp_array.cc, _ems): a
# brake there is a digital output, on with M64 and off with M65.
OUTPUT = ('M64 P0', 'M65 P0')


def tools():
    return (ToolSetting.for_tool(MILL, number=1, length_register=1, position_after_mm=START),)


def on_linuxcnc(codes=OUTPUT, wrapped=False, **change):
    values = {**SETTINGS, 'tool_change_position_mode': 'preserve_tip', **change}
    return linuxcnc.define_machine(
        'Mill with a table',
        tools(),
        table(clamp_codes=codes).kinematics,
        words(wrapped=(wrapped,)),
        rotary_setup=RotarySetup(start_rotary_deg=(0,)),
        **values,
    )


def on_haas():
    kinematics = table(clamp_codes=('M10', 'M11')).kinematics
    control = haas.rotary_words(
        kinematics,
        decimals=3,
        axis_tolerance_deg=0.02,
        modes=('joints', 'plane'),
        inverse_time_decimals=3,
        plane_function='G254',
        b_offset_is_zero=True,
    )
    left_out = ('planes', 'arcs', 'helices', 'mist', 'max_tool_number', 'max_length_register')
    settings = {k: v for k, v in SETTINGS.items() if k not in left_out}
    machine = haas.define_machine(
        'Haas mill with a table',
        tools(),
        kinematics,
        control,
        traverse_feed_mm_min=3000,
        coordinate_system='fanuc',
        h_t_agreement=False,
        g92_shift_mm=(0, 0, 0),
        rotation_scaling=False,
        **{**settings, 'tool_change_position_mode': 'preserve_tip'},
    )
    return replace(machine, rotary_setup=RotarySetup(start_rotary_deg=(0,)))


def body(id, mount, low, high, component='fixture'):
    return MachineBody(id, component, mount, (Box(low, high),), {})


def bodies(*extra, start=(-5, 0, 100), allowed=()):
    """The machine's spindle head, and what else is given. The spindle starts where the program's first tool has its tip
    at the first setup's start."""
    return MachineModel(
        version=1,
        units='mm',
        id='mill',
        revision='1',
        process='milling',
        axes=(Axis('head', -200, 200),) * 3,
        work_offset=1,
        work_to_machine=WorkFrame(),
        work_error_min_mm=(0, 0, 0),
        work_error_max_mm=(0, 0, 0),
        initial_axes_mm=start,
        initial_tool=None,
        rapid_mode='linear',
        controller_reference='synthetic controller',
        tools=(ToolCalibration('mill6', 1, (), (0, 0, 70), (0, 0, 70)),),
        bodies=(body('head', 'head', (-10, -10, 0), (10, 10, 40), 'spindle_head'), *extra),
        absent_components=dict.fromkeys(('column', 'table', 'enclosure'), 'synthetic stand'),
        allowed_contacts=(AllowedContact(('head', '@tool'), 'held in the spindle'), *allowed),
        tool_change_routes={
            'mill6': ToolChangeRoute('synthetic changer', (), (Box((-9, -9, -71), (9, 9, 1)),), ('@tool',), ())
        },
        program_end_route_mm=(),
        options=MachineCheckOptions(1e-5, 0.05, 50_000_000, 32, StockContactOptions()),
        kinematics=table().kinematics,
    )


def post_beside(y):
    """A post that stands on the machine beside the bar, ``y`` from the table's axis."""
    return body('post', 'fixed', (10, y, -5), (30, y + 6, 5))


def named(refusal):
    return {b for group in refusal.findings for f in group['findings'] for b in f.get('bodies', ())}


def picked(lines, words):
    """The blocks that start with one of ``words``."""
    return [line for line in lines if re.match(rf'({words})( |$)', line)]


def last(lines, line):
    return len(lines) - 1 - lines[::-1].index(line)


class FourFaces(unittest.TestCase):
    def job(self, codes=OUTPUT, **options):
        return job(rotary=table(clamp_codes=codes), **options)

    def test_the_program_for_linuxcnc(self):
        machine = replace(on_linuxcnc(), crash_model=bodies(post_beside(32)))
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'bar.ngc'
            done = self.job().post_program(machine=machine, path=path, executable=engine())
            lines = path.read_text(encoding='ascii').splitlines()
        cut = ['G0 X-5 Y0 Z15', 'G1 X45 Y0 Z15 F600', 'G0 X45 Y0 Z30']
        # The table is named at the top of Z before there is a tool, though it stands at A0 as it was told: the last run
        # left it at A270. The tool comes down for the first time right over the start: X and Y are named first, at its
        # height, since the model's travel (200 each way) and offset (no error) let them be. That block moves nothing,
        # and is no move below.
        want = ['G53 G0 Z200', 'M65 P0', 'G0 A0', 'M64 P0', 'G0 X-5 Y0', 'G0 X-5 Y0 Z30', *cut]
        for angle in (90, 180, 270):
            # Up and over, the brake off for the turn alone; then level over
            # the next face at the tip's Z80, where G53 put it: no Z word. And
            # down.
            want += ['G53 G0 Z150', 'G53 G0 X20 Y0', 'M65 P0', f'G0 A{angle}', 'M64 P0']
            want += ['G0 X-5 Y0', 'G0 X-5 Y0 Z30', *cut]
        self.assertEqual(picked(lines, 'G0|G1|G53|M64|M65'), want)
        # One tool, changed to once; the spindle stops before each turn.
        self.assertEqual(lines.count('M6'), 1)
        self.assertEqual(lines.count('G43 H1'), 1)
        for at in (i for i, line in enumerate(lines) if line == 'M65 P0'):
            running = [i for i in range(at) if lines[i].startswith('M3')]
            if running:
                self.assertGreater(max(i for i in range(at) if lines[i] == 'M5'), max(running))
        # Every check ran and is clear: nothing had to be accepted.
        self.assertEqual((done.findings, done.accepted), ((), ()))
        self.assertNotIn('machine', done.unchecked)
        self.assertEqual(done.machine['status'], 'clear', done.machine)
        self.assertTrue(done.machine['complete'])
        # Down to the first start; three moves a face; between two, up, over, the turn, over and down.
        self.assertEqual((done.motions, done.machine['decoded_motions']), (1 + 4 * 3 + 3 * 5, 28))
        self.assertEqual(done.machine['tool_changes'], 1)
        self.assertEqual(done.material['status'], 'clear')

    def test_a_table_it_leaves_turned_is_turned_back_by_the_next_run(self):
        # The program ends at A270 and names A0 before its first slot, where the next run finds the table turned.
        machine = replace(on_linuxcnc(), crash_model=bodies(post_beside(32)))
        done = self.job().post_program(machine=machine, executable=engine())
        self.assertEqual((done.findings, done.machine['status']), ((), 'clear'))
        self.assertFalse([p for p in done.premises if 'does not turn' in p], done.premises)
        self.assertLess(done.text.index('G0 A0\n'), done.text.index('M6\n'))
        # Nothing says how high the spindle goes: then there is no place for it, and where the table has to stand is said.
        done = self.job().post_program(machine=on_linuxcnc(), accept={'unchecked_machine'}, executable=engine())
        self.assertNotIn('G0 A0\n', done.text)
        (said,) = [p for p in done.premises if 'does not turn' in p]
        self.assertIn('does not turn A before its first cut, and ends at A270', said)
        self.assertIn('must stand at A0 as it starts', said)

    def test_a_turn_back_that_is_not_shown_clear_is_not_written(self):
        # A lug on the table 205 from its axis stands over it at A270, where the program ends with the spindle at X45: the
        # way up to the top of Z meets it, and there is no other place. No turn of the job is made that high or there.
        lug = body('lug', 'workpiece', (40, 205, -4), (50, 215, 4))
        machine = replace(on_linuxcnc(), crash_model=bodies(lug))
        done = self.job().post_program(machine=machine, executable=engine())
        self.assertEqual((done.findings, done.machine['status']), ((), 'clear'))
        self.assertNotIn('G0 A0\n', done.text)
        (said,) = [p for p in done.premises if 'does not turn' in p]
        self.assertIn('ends at A270', said)
        self.assertIn('is not shown clear', said)
        # Told to go there all the same, the program is held back by it.
        told = replace(machine, rotary_setup=RotarySetup(start_rotary_deg=(0,), opening='top'))
        with self.assertRaises(ExportRefused) as refused:
            self.job().post_program(machine=told, executable=engine())
        self.assertIn('lug', named(refused.exception))
        self.assertEqual({f['kind'] for g in refused.exception.findings for f in g['findings']}, {'second_run'})

    def test_the_table_turns_back_higher_where_its_index_position_is_in_the_way(self):
        # The first face has an index position of its own, at X-60. A lug on the table there, 100 to 120 from its axis,
        # stands up at A270 beside the tool, which reaches down to Z80 from the index position and to Z130 from the top.
        plain = self.job()
        first = replace(plain.setups[0], index_position_mm=(-60, 0, 150))
        placed = replace(plain, setups=(first, *plain.setups[1:]))
        lug = body('lug', 'workpiece', (-65, 100, -4), (-55, 120, 4))
        for extra, up in ((), 'G53 G0 Z150'), ((lug,), 'G53 G0 Z200'):
            with self.subTest(up=up):
                machine = replace(on_linuxcnc(), crash_model=bodies(*extra))
                done = placed.post_program(machine=machine, executable=engine())
                self.assertEqual((done.findings, done.machine['status']), ((), 'clear'))
                self.assertFalse([p for p in done.premises if 'does not turn' in p])
                lines = done.text.splitlines()
                opening = picked(lines[: lines.index('M6')], 'G0|G53')
                self.assertEqual(opening, [up, 'G53 G0 X-60 Y0', 'G0 A0'])

    def test_a_table_named_where_the_tool_change_leaves_the_spindle(self):
        header = program('top', WorkFrame(), cutting())
        after_change = RotarySetup(start_rotary_deg=(0, 0), opening='tool_change')
        machine = lathe_or_mill(trunnion(), words())
        self.assertEqual(machine.tool_change_position_mode, 'table')
        lines = post_setups([(header, after_change)], machine).lines
        self.assertEqual(picked(lines, 'G0|G1|G53')[0], 'G0 A0 C0')
        self.assertGreater(lines.index('G0 A0 C0'), lines.index('M6'))
        # The plan has the tool there with the part turned already. (C may stand anywhere under an upright tool.)
        for start in ((90, 0), None):
            with self.subTest(start=start), self.assertRaisesRegex(ValueError, 'named only when they stand at'):
                turned = replace(after_change, start_rotary_deg=start, index_position_mm=INDEX)
                post_setups([(header, turned)], machine)
        with self.assertRaisesRegex(ValueError, 'needs a change that takes the spindle'):
            post_setups([(header, after_change)], replace(machine, tool_change_position_mode='preserve_tip'))
        with self.assertRaisesRegex(ValueError, 'opening is'):
            replace(after_change, opening='above')

    def test_the_table_turns_with_the_spindle_at_the_end_of_its_travel(self):
        # The index position is the top of Z, and the work offset is known to
        # 0.02: G53 goes there all the same, and no word brings Z back to it.
        model = bodies(post_beside(32))
        top = replace(model.axes[2], max_mm=150)
        model = replace(
            model, axes=(*model.axes[:2], top), work_error_min_mm=(-0.02,) * 3, work_error_max_mm=(0.02,) * 3
        )
        done = self.job().post_program(machine=replace(on_linuxcnc(), crash_model=model), executable=engine())
        self.assertEqual((done.findings, done.machine['status']), ((), 'clear'))
        # A post that names it is refused.
        turned = []

        def after_turn(line):
            # (The first G0 X-5 Y0, after G0 A0, names the axes before the tool comes down.)
            turned.extend([line] if line.startswith('G0 A') and line != 'G0 A0' else [])
            return 'G0 X-5 Y0 Z80' if turned and line == 'G0 X-5 Y0' else line

        machine = replace(on_linuxcnc(), crash_model=model)
        with self.assertRaises(ExportRefused) as refused:
            self.job().post_program(machine=machine, executable=engine(), post=changed(RotaryGCodePost, after_turn))
        found = [f for g in refused.exception.findings for f in g['findings']]
        self.assertEqual({(f['kind'], f['status']) for f in found}, {('machine_travel', 'uncertain')})
        self.assertEqual({f['bodies'][0] for f in found}, {'axis_z'})

    def test_the_program_for_a_haas(self):
        done = self.job(('M10', 'M11')).post_program(
            machine=on_haas(), accept={'unchecked_machine'}, executable=engine(), **HAAS
        )
        # Its rapids do not run on a line: one axis in a block, or a feed at
        # the traverse rate. G254 carries the offset round with the table, so
        # the words are the same, and X Y come in one block and Z in the next.
        cut = ['G1 X-5. Y0. Z15. F3000.', 'G1 X45. Y0. Z15. F600.', 'G1 X45. Y0. Z30. F3000.']
        start = ['G254', 'G0 X-5. Y0.', 'G0 Z30.']
        want = ['M10', *start, *cut]
        for angle in (90, 180, 270):
            want += ['G53 G0 Z150.', 'G53 G0 X20.', 'G255', 'M11', f'G0 A{angle}.', 'M10', *start, *cut]
        want += ['G53 G0 Z150.', 'G53 G0 X20.', 'G255']
        self.assertEqual(picked(done.text.splitlines(), 'G0|G1|G53|G254|G255|M10|M11'), want)
        self.assertEqual(done.findings, ())
        self.assertEqual(done.material['status'], 'clear')
        self.assertEqual(done.unchecked, ('machine', 'scene'))

    def test_the_planned_way_and_what_is_read_back(self):
        pairs = self.job().programs(executable=engine())
        for k, (_, setup) in enumerate(pairs):
            self.assertAlmostEqual(setup.rotary_deg[0], 90 * k)
        self.assertEqual(pairs[0][1].index_moves, ())
        for k, (_, setup) in enumerate(pairs[1:], 1):
            # In the face before's coordinates: its Z is up, so the turn takes
            # the tip from (20, 0, 80) a quarter round the bar to (20, -80, 0).
            moves = [e for e in setup.index_moves if isinstance(e, Motion)]
            ends = [(45, 0, 80), (20, 0, 80), (20, -80, 0), (-5, -80, 0), (-5, -30, 0)]
            self.assertEqual(len(moves), 5)
            for e, end in zip(moves, ends):
                for got, want in zip(e.curve.end, end):
                    self.assertAlmostEqual(got, want, places=9)
            brakes = [i for i, e in enumerate(setup.index_moves) if isinstance(e, RotaryClamp)]
            self.assertEqual(brakes, [2, 4])
            self.assertEqual([setup.index_moves[i] for i in brakes], [RotaryClamp('A', False), RotaryClamp('A', True)])
            self.assertAlmostEqual(moves[2].axis.to_rad[0], math.radians(90 * k))
        start = replace(pairs[0][1], start_rotary_deg=(0,))
        pairs[0] = (pairs[0][0], start)
        for machine, options in ((on_linuxcnc(), {}), (on_haas(), HAAS)):
            with self.subTest(machine=machine.name):
                done = post_setups(pairs, machine, **options)
                for k, (setup, z) in enumerate(zip(done.setups, ((0, 0, 1), (0, -1, 0), (0, 0, -1), (0, 1, 0)))):
                    events = setup['events']
                    cut = next(e for e in events if isinstance(e, Motion) and e.kind == 'cut')
                    self.assertIsNone(cut.axis)
                    # The slot's end in the part: X45, 15 out along the face.
                    f = FACES[k]
                    part = [sum(e[i] * v for e, v in zip((f.x, f.y, f.z), cut.curve.end)) for i in range(3)]
                    for got, want in zip(part, (45, 15 * z[1], 15 * z[2])):
                        self.assertAlmostEqual(got, want, places=9)
                    brakes = [e for e in events if isinstance(e, RotaryClamp)]
                    self.assertEqual(brakes, ([RotaryClamp('A', False)] if k else []) + [RotaryClamp('A', True)])
                    if k == 0:
                        continue
                    # Read back between the two: the turn and nothing else.
                    a, b = (events.index(e) for e in brakes)
                    turn = events[a + 1 : b]
                    self.assertEqual(len(turn), 1)
                    self.assertEqual(turn[0].axis.from_rad[0], math.radians(90 * (k - 1)))
                    self.assertEqual(turn[0].axis.to_rad[0], math.radians(90 * k))
                    for got, want in zip(turn[0].curve.end, (20, 0, 80)):
                        self.assertAlmostEqual(got, want, places=9)

    def test_an_index_move_into_a_fixture_is_refused_from_the_program(self):
        # The bar's corner is 28.28 from the axis and passes through a post
        # that starts 24 from it. The plan was not told of the post: the
        # machine's own bodies are in the machine the program is posted for.
        machine = replace(on_linuxcnc(), crash_model=bodies(post_beside(24)))
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'bar.ngc'
            with self.assertRaises(ExportRefused) as refused:
                self.job().post_program(machine=machine, path=path, executable=engine())
            self.assertEqual(list(Path(directory).iterdir()), [])
        self.assertEqual(named(refused.exception), {'post', '@stock'})
        moves = {f['motion_id'] for g in refused.exception.findings for f in g['findings']}
        # The turns: the third move after each face's three.
        self.assertLessEqual(moves, {6, 14, 22})
        self.assertIn(6, moves)

    def test_a_brake_word_left_out_is_found(self):
        pairs = self.job().programs(executable=engine())
        pairs[0] = (pairs[0][0], replace(pairs[0][1], start_rotary_deg=(0,)))
        machine = on_linuxcnc()
        for edit, says in (
            (swap('M65 P0', None), 'does not release the brake of A before the joint turns'),
            (swap('M64 P0', None), 'does not engage the brake of A for the cut'),
            (second('M64 P0', None), 'does not engage the brake of A for the cut'),
            (swap('M65 P0', 'M64 P0'), 'does not release the brake of A'),
            (swap('G0 A90', 'G0 A-90'), 'turns A to -90'),
        ):
            with self.subTest(says=says), self.assertRaisesRegex(ValueError, says):
                post_setups(pairs, machine, post=changed(RotaryGCodePost, edit))
        # A machine that declares no codes for the brake the plan works.
        bare = replace(machine, kinematics=table().kinematics)
        with self.assertRaisesRegex(ValueError, 'declares no codes'):
            post_setups(pairs, bare)
        # And one whose spindle does not go where the turn was proven.
        moved = [pairs[0], *((p, replace(s, index_position_mm=(20, 0, 140))) for p, s in pairs[1:])]
        with self.assertRaisesRegex(ValueError, '10.000000 mm from where the job planned it'):
            post_setups(moved, machine)

    def test_the_joints_place_at_the_start_has_to_be_known(self):
        machine = replace(on_linuxcnc(), rotary_setup=None)
        with self.assertRaisesRegex(ValueError, 'setup face0.*start_rotary_deg'):
            self.job().post_program(machine=machine, accept={'unchecked_machine'}, executable=engine())
        # The machine's model may say it.
        model = replace(bodies(post_beside(32)), initial_rotary_deg=(0,))
        done = self.job().post_program(machine=replace(machine, crash_model=model), executable=engine())
        self.assertEqual(done.machine['status'], 'clear')

    def test_two_tools_and_a_tool_that_comes_back(self):
        # Three faces, the middle one cut by a longer tool: each change is
        # made at the index position, with the table turned to its face.
        long = replace(MILL, id='mill6b', gauge_length_mm=90, holders=(camlib.HolderSection(40, 90, 8, 8),))
        plain = self.job(part=None)
        setups = []
        for k, setup in enumerate(plain.setups[:3]):
            tool = long if k == 1 else MILL
            number = 2 if k == 1 else 1
            entry = replace(slot(), tool=tool, tool_number=number, length_register=number)
            setups.append(replace(setup, tools=(tool,), operations=(entry,)))
        table_of = (
            *tools(),
            ToolSetting.for_tool(long, number=2, length_register=2, position_after_mm=START),
        )
        machine = replace(on_linuxcnc(), tools=table_of)
        done = replace(plain, setups=tuple(setups)).post_program(
            machine=machine, accept={'unchecked_machine'}, executable=engine()
        )
        lines = done.text.splitlines()
        self.assertEqual([v for v in lines if v in ('T1', 'T2')], ['T1', 'T2', 'T1'])
        self.assertEqual(picked(lines, 'G43'), ['G43 H1', 'G43 H2', 'G43 H1'])
        self.assertEqual(done.findings, ())


class OneAnswer(unittest.TestCase):
    """One setup whose table winds on as it cuts, a turn or more, on a control that takes A0 on its endless scale: the next
    run unwinds it all. The first place is the index position at X-60. Every way to post the setup turns the table back at
    the same place, and says the same where there is none."""

    kinematics = camlib.Kinematics((camlib.RotaryJoint('A', 'work', (-1, 0, 0), (0, 0, 0), 3600, wraps=True),))
    # On the table at X-60. The first turns past the tool under the index position (Z80 to Z150) and not under the top of Z
    # (Z130 up); the second past the head at the top (Z200 to Z240) and not at the index position (to Z190).
    LOW = body('low_lug', 'workpiece', (-65, 100, -4), (-55, 120, 4))
    HIGH = body('high_lug', 'workpiece', (-65, 205, -4), (-55, 215, 4))

    def job(self):
        rings = camlib.RotaryFinishing(
            'rings',
            tool=MILL,
            surface=square_bar(19.9, 40),
            axis=camlib.RotaryAxis((0, 0, 0), (1, 0, 0), (0, 0, 1)),
            x_mm=(0, 12),
            floor_radius_mm=15,
            clearance_radius_mm=29.5,
            stepover=camlib.PassDistance(3),
            pattern='rings',
            feed_mm_min=500,
            plunge_mm_min=100,
            spindle_rpm=6000,
            tool_number=1,
            length_register=1,
            coolant='off',
        )
        setup = camlib.Setup(
            'round',
            stock=None,
            tools=(MILL,),
            operations=(rings,),
            initial_position_mm=START,
            frame=FACES[0],
            verification=CHECKS,
            rotary=camlib.RotaryMachine(self.kinematics, (-100, -100, 0), (100, 100, 200)),
            index_position_mm=(-60, 0, 150),
        )
        return camlib.Job('bar', '1', (setup,), stock=BAR)

    def released(self, *extra):
        """(lines, premises, findings, the machine's status) of each way to post it."""
        machine = replace(
            on_linuxcnc(codes=None),
            kinematics=self.kinematics,
            crash_model=replace(bodies(*extra), kinematics=self.kinematics),
        )
        given = dict(machine=machine, executable=engine())
        done = self.job().post_program(**given)
        yield 'post_program', done.text.splitlines(), done.premises, done.findings, done.machine['status']
        done = self.job().post_nc('round', **given)
        yield 'post_nc', done.text.splitlines(), done.premises, done.findings, done.machine['status']
        with self.job().post('round', **given) as run:
            sent = run.export()
            # The run is the program it releases.
            self.assertEqual(run.premises, sent['premises'])
            self.assertEqual(run.posting_status()['lines'], sent['lines'])
            self.assertEqual([n['text'] for n in run.nc_lines(1, limit=8)], sent['text'].splitlines()[:8])
            self.assertEqual(run.adjustments, ())
            self.assertEqual(run.check_machine(), sent['machine'])
            yield 'post', sent['text'].splitlines(), sent['premises'], sent['findings'], sent['machine']['status']

    def test_every_way_to_post_turns_the_table_back_at_the_same_place(self):
        for lugs, up in (((), 'G53 G0 Z150'), ((self.LOW,), 'G53 G0 Z200'), ((self.HIGH,), 'G53 G0 Z150')):
            with self.subTest(lugs=[b.id for b in lugs]):
                answers = list(self.released(*lugs))
                for name, lines, premises, findings, status in answers:
                    self.assertEqual((findings, status), ((), 'clear'), name)
                    self.assertFalse([p for p in premises if 'does not turn' in p], name)
                    opening = picked(lines[: lines.index('M6')], 'G0|G53')
                    self.assertEqual(opening, [up, 'G53 G0 X-60 Y0', 'G0 A0'], name)
                    # It ends whole turns on.
                    ends = [float(v) for line in lines for v in re.findall(r'\bA(-?[\d.]+)', line)][-1]
                    self.assertGreater(abs(ends), 359.9)
                    self.assertAlmostEqual(math.remainder(ends, 360), 0, places=6)
                self.assertEqual({tuple(lines) for _, lines, *_ in answers}, {tuple(answers[0][1])})

    def test_with_no_clear_place_every_way_says_what_it_rests_on(self):
        answers = list(self.released(self.LOW, self.HIGH))
        for name, lines, premises, findings, status in answers:
            self.assertEqual((findings, status), ((), 'clear'), name)
            self.assertNotIn('G0 A0', lines[: lines.index('M6')])
            # Whole turns on is not where it began: the first block that names A would unwind them, in the cut.
            (said,) = [p for p in premises if 'does not turn A' in p]
            self.assertIn('must stand at A0 as it starts', said)
            self.assertIn('is not shown clear', said)
        self.assertEqual({premises for _, _, premises, *_ in answers}, {answers[0][2]})
        self.assertEqual({tuple(lines) for _, lines, *_ in answers}, {tuple(answers[0][1])})

    def test_a_player_opened_before_the_release_shows_the_program_that_is_released(self):
        machine = replace(
            on_linuxcnc(codes=None),
            kinematics=self.kinematics,
            crash_model=replace(bodies(self.LOW), kinematics=self.kinematics),
        )
        with self.job().post('round', machine=machine, executable=engine()) as run:
            run.wait(120)
            before = camlib.Player(run)
            before.seek(camlib.Cursor(2))
            first = [n['text'] for n in run.nc_lines(1, limit=24)]
            run.export()
            self.assertNotEqual([n['text'] for n in run.nc_lines(1, limit=24)], first)
            after = camlib.Player(run)
            last = run.status()['available']
            before.seek(camlib.Cursor(1))
            self.assertTrue(before.full_refresh)
            for cursor in (camlib.Cursor(3), camlib.Cursor(last)):
                self.assertEqual(before.seek(cursor).completed, after.seek(cursor).completed)
                self.assertEqual((before.motion, before.posting), (after.motion, after.posting))

    def test_the_next_side_is_the_nearest_turn_from_where_the_cut_wound_the_table(self):
        """The rings wind the table on by turns. The next side is taken from there, and not by unwinding them."""
        rings = self.job()
        around = replace(
            rings.setups[0],
            id='face',
            operations=(slot(),),
            frame=FACES[1],
            index_position_mm=(20, 0, 150),
        )
        both = replace(rings, setups=(*rings.setups, around))
        for wrapped in (False, True):
            with self.subTest(wrapped=wrapped):
                machine = replace(on_linuxcnc(codes=None, wrapped=wrapped), kinematics=self.kinematics)
                done = both.post_program(machine=machine, executable=engine(), accept={'unchecked_machine'})
                at, cut, turned = 0.0, 0.0, 0.0
                for line in done.text.splitlines():
                    for sign, value in re.findall(r'\bA(-?)([\d.]+)', line):
                        end = float(value)
                        if not wrapped:
                            end = -end if sign else end
                        else:  # LinuxCNC's own reading: within the turn it stands in, the way the sign says.
                            end += 360 * math.floor(at / 360)
                            end += 360 * ((not sign and end < at - 1e-6) - (bool(sign) and end > at + 1e-6))
                        turned += abs(end - at)
                        at = end
                    if line.startswith('G1') and ' A' in line:
                        cut, turned = at, 0.0
                self.assertGreater(abs(cut), 359.9)
                self.assertAlmostEqual(math.remainder(at - 90, 360), 0, places=3)
                self.assertGreater(turned, 0)
                self.assertLess(turned, 180.1)

    def test_a_run_made_again_is_stopped_by_what_stopped_it_before(self):
        machine = replace(
            on_linuxcnc(codes=None),
            kinematics=self.kinematics,
            crash_model=replace(bodies(self.LOW), kinematics=self.kinematics),
        )
        stop = Cancellation()
        with self.job().post('round', machine=machine, executable=engine(), cancel=stop) as run:
            run.wait(120)
            self.assertEqual(run.export()['machine']['status'], 'clear')
            self.assertEqual(run.check_machine()['status'], 'clear')
            stop.cancel()
            self.assertEqual(run.check_machine()['status'], 'uncertain')
        # Asked before the program is made again: nothing is released.
        stop = Cancellation()
        with self.job().post('round', machine=machine, executable=engine(), cancel=stop) as run:
            run.wait(120)
            stop.cancel()
            with self.assertRaises((ValueError, ExportRefused)):
                run.export()

    def test_a_place_that_is_stated_is_kept(self):
        job = self.job()
        machine = replace(
            on_linuxcnc(codes=None),
            kinematics=self.kinematics,
            crash_model=replace(bodies(self.LOW), kinematics=self.kinematics),
            rotary_setup=RotarySetup(start_rotary_deg=(0,), opening='index'),
        )
        for post in (job.post_program, partial(job.post_nc, 'round')):
            with self.assertRaises(ExportRefused) as refused:
                post(machine=machine, executable=engine())
            self.assertIn('low_lug', named(refused.exception))


class CompoundAngles(unittest.TestCase):
    """Two 4 mm holes, ten deep, square to planes tilted by asin 0.6 = 36.8699 degrees, one toward +X and one toward -Y,
    in one program on a trunnion. No rotary word says that angle: at A 36.87 the tool is 1.8e-6 rad off the plane's
    normal, and a hole has to be left the way it was cut."""

    kinematics = camlib.Kinematics(
        (
            camlib.RotaryJoint('A', 'work', (-1, 0, 0), (0, 0, 0), 3600, travel_deg=(-120, 120)),
            camlib.RotaryJoint('C', 'work', (0, 0, -1), (0, 0, 0), 3600, travel_deg=(-360, 360)),
        )
    )
    drill = camlib.ToolAssembly(
        'mill4',
        camlib.EndMill('em4', diameter=4, flute_length=20, overall_length=60, shank_diameter=4, center_cutting=True),
        stickout_mm=40,
        gauge_length_mm=70,
        holders=(camlib.HolderSection(40, 70, 6, 6),),
    )

    def job(self):
        moves = tuple(
            camlib.ToolpathMove(kind, Line((0, 0, a), (0, 0, b)), feed_mm_min=feed)
            for kind, a, b, feed in (('rapid', 30, 4, None), ('plunge', 4, -10, 500), ('rapid', -10, 30, None))
        )
        hole = camlib.SuppliedToolpath(
            'hole',
            self.drill,
            moves,
            clearance_z_mm=30,
            spindle_rpm=8000,
            coolant='off',
            tool_number=1,
            length_register=1,
        )
        rotary = camlib.RotaryMachine(self.kinematics, (-200, -200, -200), (200, 200, 200))
        frames = (
            WorkFrame((20, 20, 20), (0.8, 0, -0.6), (0, 1, 0), (0.6, 0, 0.8)),
            WorkFrame((10, 20, 20), (1, 0, 0), (0, 0.8, 0.6), (0, -0.6, 0.8)),
        )
        setups = tuple(
            camlib.Setup(
                f'plane{k}',
                stock=None,
                tools=(self.drill,),
                operations=(hole,),
                initial_position_mm=(0, 0, 30),
                frame=frame,
                verification=CHECKS,
                rotary=rotary,
                index_position_mm=(0, 0, 180),
            )
            for k, frame in enumerate(frames)
        )
        block = camlib.DexelStockSpec((0, 0, 0), (40, 40, 20), cell_size_mm=0.5)
        return camlib.Job('block', '1', setups, stock=block)

    def test_the_holes_are_where_they_were_planned_on_two_controls(self):
        table_of = (ToolSetting.for_tool(self.drill, number=1, length_register=1, position_after_mm=(0, 0, 30)),)
        start = RotarySetup(start_rotary_deg=(0, 0))
        mill = replace(
            on_linuxcnc(),
            tools=table_of,
            kinematics=self.kinematics,
            rotary_setup=start,
            dialect=lathe_or_mill(self.kinematics, words()).dialect,
        )
        head = body('head', 'head', (-10, -10, 0), (10, 10, 40), 'spindle_head')
        route = ToolChangeRoute('synthetic changer', (), (Box((-9, -9, -71), (9, 9, 1)),), ('@tool',), ())
        model = replace(
            bodies(start=(0, 50, 150)),
            bodies=(head,),
            tools=(ToolCalibration('mill4', 1, (), (0, 0, 70), (0, 0, 70)),),
            tool_change_routes={'mill4': route},
            kinematics=self.kinematics,
        )
        control = haas.rotary_words(
            self.kinematics,
            decimals=3,
            axis_tolerance_deg=0.02,
            modes=('joints', 'plane'),
            inverse_time_decimals=3,
            plane_function='G254',
            b_offset_is_zero=True,
        )
        haas_mill = on_haas()
        haas_mill = replace(
            haas_mill,
            tools=table_of,
            kinematics=self.kinematics,
            rotary_setup=start,
            dialect=replace(haas_mill.dialect, rotary_words=control),
        )
        for machine, accept, options in (
            (replace(mill, crash_model=model), (), {}),
            (haas_mill, {'unchecked_machine'}, HAAS),
        ):
            with self.subTest(machine=machine.name):
                done = self.job().post_program(machine=machine, accept=accept, executable=engine(), **options)
                self.assertEqual(done.findings, ())
                lines = done.text.splitlines()
                # The tilt by A alone in both: C brings each plane's own side
                # round to the cradle.
                self.assertRegex('\n'.join(lines), r'\bA-?36\.87\b')
                # Into the hole and out of it by Z alone.
                feeds = [i for i, line in enumerate(lines) if re.search(r'F500\.?$', line)]
                self.assertEqual(len(feeds), 2)
                for i in feeds:
                    self.assertRegex(lines[i], r'^G1 Z\S+ F500\.?$')
                    self.assertRegex(lines[i + 1], r'^G[01] Z\S+( F3000\.)?$')
        pairs = self.job().programs(executable=engine())
        pairs[0] = (pairs[0][0], replace(pairs[0][1], start_rotary_deg=(0, 0)))
        for machine, options in ((mill, {}), (haas_mill, HAAS)):
            done = post_setups(pairs, machine, **options)
            self.assertLess(done.report['max_axis_deviation_deg'], 0.0005)
            for setup in done.setups:
                bottom = next(e for e in setup['events'] if isinstance(e, Motion) and e.kind == 'plunge')
                for got, want in zip(bottom.curve.end, (0, 0, -10)):
                    self.assertAlmostEqual(got, want, delta=0.002)


class OneSetupAlone(unittest.TestCase):
    """The bar's -Y face as a program of its own, which turns the table to it first."""

    def posted(self, *extra, allowed=()):
        setup = camlib.Setup(
            'side',
            stock=None,
            tools=(MILL,),
            operations=(slot(),),
            initial_position_mm=START,
            frame=FACES[1],
            verification=CHECKS,
            rotary=table(clamp_codes=OUTPUT),
            index_position_mm=INDEX,
        )
        bar = replace(job(part=None), setups=(setup,))
        model = bodies(*extra, start=(0, 50, 140), allowed=allowed)
        return bar.post('side', machine=replace(on_linuxcnc(), crash_model=model), executable=engine())

    def test_the_first_turn_is_checked_against_the_machine(self):
        with self.posted(post_beside(32)) as run:
            self.assertEqual(run.check_release()['machine']['status'], 'clear')
            lines = run.export()['text'].splitlines()
            # The turn, before there is a tool, from where the model says the
            # spindle stands; then the way in from the index position.
            self.assertEqual(
                picked(lines, 'G0|G1|G53|M6|M64|M65'),
                [
                    *('G53 G0 Z150', 'G53 G0 X20 Y0', 'M65 P0', 'G0 A90', 'M64 P0', 'M6'),
                    *('G0 X-5 Y0', 'G0 X-5 Y0 Z30', 'G0 X-5 Y0 Z15', 'G1 X45 Y0 Z15 F600', 'G0 X45 Y0 Z30'),
                ],
            )
            self.assertEqual(run.status()['available'], 5)
        with self.posted(post_beside(24)) as run, self.assertRaises(ExportRefused) as refused:
            run.export()
        self.assertEqual(named(refused.exception), {'post', '@stock'})

    def test_a_clamp_is_where_the_turned_part_has_it(self):
        # A jaw on the part's -Y face, over Z 6 to 14 beside the slot: turned
        # up it stands from the face's 20 to its own length. The holder is 8
        # in radius and starts at 40 above the tip, Z55 over the slot's floor.
        def jaw(length):
            return body('jaw', 'workpiece', (15, -length, 6), (25, -20, 14))

        held = (AllowedContact(('jaw', '@stock'), 'holds the bar'),)
        with self.posted(jaw(50), allowed=held) as run:
            self.assertEqual(run.check_machine()['status'], 'clear')
        with self.posted(jaw(60), allowed=held) as run:
            report = run.check_machine()
        self.assertNotEqual(report['status'], 'clear')
        self.assertEqual({frozenset(f['bodies']) for f in report['findings']}, {frozenset(('jaw', '@tool'))})

    def test_run_again_it_is_followed_from_where_it_ends(self):
        # The program ends with the tip at X45 Y0 Z30, the spindle at Z100 and the table at A90. Run again it goes up to
        # Z150 there, over to X20 and turns nothing. The first run came from X0 Y50, and never went up at X45.
        beam = body('beam', 'fixed', (40, -5, 160), (50, 5, 170))
        with self.posted(beam) as run:
            report = run.check_machine()
            # It turns the table to A90 itself, wherever that stands.
            self.assertFalse(any('does not turn' in p for p in run.premises))
        self.assertEqual(report['status'], 'violation', report)
        self.assertTrue(report['complete'])
        found = {(f['kind'], f['route'], *sorted(f['bodies'])) for f in report['findings']}
        self.assertEqual(found, {('second_run', 'second_run', 'beam', 'head')})
        self.assertIn('the run before ends with mill6 at machine X45 Y0 Z100', report['findings'][0]['detail'])


class Times(unittest.TestCase):
    def turn(self, seconds, **control):
        """A quarter turn of the table with the tip on its axis: only A moves."""
        block = PoseBlock(
            Motion(
                2,
                'ring',
                't1',
                Line((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                100,
                'cut',
                AxisJoints((0.0, 0.0), (math.pi / 2, 0.0), False),
            ),
            (((0.0, 0.0, LENGTH), (0.0,)), ((0.0, 0.0, LENGTH), (90.0,))),
            seconds,
        )
        down = move(1, (0, 0, 20), (0, 0, 0), op='ring')
        p = program('ring', WorkFrame(), (down, block))
        rw = replace(words(wrapped=(False,)), **control)
        return post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], lathe_or_mill(one_axis(), rw))

    def test_a_turn_with_the_tip_still_states_its_time(self):
        # Half a minute: F2 in inverse time, or 180 degrees a minute.
        no_g93 = dict(inverse_time=None, inverse_time_max=None, inverse_time_decimals=None)
        for control, line in (({}, 'G1 X0 Y0 Z0 A90 F2'), (no_g93, 'G1 X0 Y0 Z0 A90 F180')):
            with self.subTest(line):
                done = self.turn(30.0, **control)
                self.assertIn(line, done.lines)
                checks = [c for part in done.chunks for chunk in part for c in chunk.data['checked']]
                timed = [c for c in checks if 'seconds' in c]
                self.assertEqual(len(timed), 1)
                self.assertAlmostEqual(timed[0]['seconds'], 30)
                self.assertEqual(timed[0]['motion']['curve']['start'], timed[0]['motion']['curve']['end'])
                # 90 degrees in half a second is 10800 a minute; A does 9000.
                with self.assertRaisesRegex(ValueError, 'turns A at 10800 degrees a minute; it reaches 9000'):
                    self.turn(0.5, **control)

    def test_the_schedule_counts_the_rotary_joints(self):
        # 10 mm at 20 mm/s with 100 mm/s2: 0.2 s of it speeding up and down,
        # 0.7 in all. Then the quarter turn at 9000 degrees a minute.
        along = move(1, (-10, 0, 0), (0, 0, 0), 1200, 'cut', 'ring')
        still = Motion(
            2,
            'ring',
            't1',
            Line((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            100,
            'cut',
            AxisJoints((0.0, 0.0), (math.pi / 2, 0.0), False),
        )
        p = program('ring', WorkFrame(), (along, still), start=(-10, 0, 0))
        policy = MotionPolicy(100, 6000, feed_reserve_fraction=0)
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)), motion_policy=policy)
        done = machine.schedule(p)
        self.assertAlmostEqual(done.motion_seconds, 0.7 + 0.6)
        self.assertEqual(done.program, p)
        # At 100 degrees/s2 it never reaches its rate: 45 degrees each way,
        # 2 sqrt(90 / 100) in all.
        joint = replace(one_axis().joints[0], max_acceleration_deg_s2=100)
        slow = replace(machine, kinematics=camlib.Kinematics((joint,)))
        self.assertAlmostEqual(slow.schedule(p).motion_seconds, 0.7 + 2 * math.sqrt(0.9))

    def test_a_tool_that_leans_from_upright_waits_for_the_table_to_turn(self):
        # 10 mm at 20 mm/s and 100 mm/s2 takes 0.7 s, the tool leaning by 10 degrees on the way. Toward the part's -Y
        # the cradle A does that alone. Toward +X the table C must first stand a quarter turn on, 0.9 s at 6000 degrees
        # a minute, either way round.
        policy = MotionPolicy(100, 6000, feed_reserve_fraction=0)
        machine = lathe_or_mill(trunnion(), words(), motion_policy=policy)
        for about, seconds in (((1.0, 0.0, 0.0), 0.7), ((0.0, 1.0, 0.0), 0.7 + 0.9), ((0.0, -1.0, 0.0), 0.7 + 0.9)):
            lean = Motion(
                1,
                'lean',
                't1',
                Line((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
                1200,
                'cut',
                AxisTurn((0.0, 0.0, 1.0), about, math.radians(10)),
            )
            with self.subTest(about=about):
                done = machine.schedule(program('lean', WorkFrame(), (lean,), start=(0, 0, 0)))
                self.assertAlmostEqual(done.motion_seconds, seconds)
                self.assertAlmostEqual(done.report['segments'][0]['seconds'], seconds)

    def test_a_program_in_a_tilted_setup_starts_at_the_setups_angles(self):
        policy = MotionPolicy(100, 6000)
        machine = lathe_or_mill(trunnion(), words(), motion_policy=policy)
        for frame, angles in ((FRONT, (90, 0)), (COMPOUND, (30, 45))):
            rotary = machine.schedule(program('tilted', frame, cutting())).report['settings']['rotary']
            for got, want in zip(rotary['start_rad'], angles):
                self.assertAlmostEqual(got, math.radians(want))
        # Stated instead, and one that does not point the tool there.
        stated = replace(machine, rotary_setup=RotarySetup(rotary_deg=(0, 0)))
        with self.assertRaisesRegex(ValueError, 'position the rotary joints first'):
            stated.schedule(program('tilted', FRONT, cutting()))


class Brakes(unittest.TestCase):
    def test_an_event_of_the_program_works_the_brake(self):
        kin = trunnion(codes=True)
        events = (RotaryClamp('A', False), Dwell(0.5), RotaryClamp('A', True))
        done = post_setups(
            [(program('front', FRONT, (*cutting(), *events)), RotarySetup(index_position_mm=(0, 0, 200)))],
            # The program asks for the dwell between the brakes, and a dwell is written only for a control whose longest
            # one is declared.
            lathe_or_mill(kin, words(), dwell_max_s=10),
        )
        self.assertEqual(done.setups[0]['events'][-3:], list(events))
        self.assertIn('G4 P0.5', done.lines)
        self.assertEqual(picked(done.lines, 'M10|M11|G4')[-3:][::2], ['M11', 'M10'])

    def test_a_machine_without_rotary_axes_has_no_brake(self):
        from test_post import fixture

        p, m = fixture()
        run = PostEngine(m)
        run.begin(replace(p, events=()))
        with self.assertRaisesRegex(ValueError, 'declares no rotary axes'):
            for _ in run.consume_events((*p.events[:4], RotaryClamp('A', False))):
                pass

    def test_a_code_is_a_block_that_starts_with_an_m_word(self):
        for codes in (('G10', 'M11'), ('M10', 'M10'), ('M10', 'brake off')):
            joint = replace(one_axis().joints[0], clamp_codes=codes)
            machine = lathe_or_mill(camlib.Kinematics((joint,)), words(wrapped=(False,)))
            with self.subTest(codes=codes), self.assertRaisesRegex(ValueError, 'clamp_codes'):
                PostEngine(machine)


class ToolChanges(unittest.TestCase):
    def test_a_move_that_keeps_z_after_the_change_names_no_z(self):
        # M6 sends Z to its home, machine 200. The table stands at 0 and the tool is 70 long, so its tip is at Z130.
        # Every word commands its axis through the work offset, whose error would then count at the end of the travel.
        machine = on_linuxcnc(tool_change_position_mode='z_home', tool_change_home_z_mm=200)
        # A rounding off, as the planned start of a tilted setup is.
        for z in (130, 130 + 1e-13):
            moves = (
                Motion(1, 'face', 'mill6', Line((0, 0, z), (10, 5, z)), None, 'rapid'),
                Motion(2, 'face', 'mill6', Line((10, 5, z), (10, 5, 20)), None, 'rapid'),
                Motion(3, 'face', 'mill6', Line((10, 5, 20), (20, 5, 20)), 600, 'cut'),
            )
            begin = (WorkOffset(1), ToolChange('mill6', 1, 1, (0, 0, 130)), Spindle(5000))
            made = Program('part', 'r1', (MILL,), (0, 0, 130), (*begin, *moves), frame=WorkFrame())
            lines = post_setups([(made, machine.rotary_setup)], machine).text.splitlines()
            first = lines.index('G43 H1') + 1
            with self.subTest(z=z):
                self.assertEqual(
                    [x for x in lines[first:] if x[:2] in ('G0', 'G1')][:3],
                    ['G0 X10 Y5', 'G0 X10 Y5 Z20', 'G1 X20 Y5 Z20 F600'],
                )

    def test_a_turn_that_keeps_z_after_the_change_names_no_z(self):
        # The same with the table turning on the way, half a turn while X goes along its axis: one block, and no Z in it.
        machine = on_linuxcnc(tool_change_position_mode='z_home', tool_change_home_z_mm=200)
        (joint,) = machine.kinematics.joints
        middle = [a - b for a, b in zip(joint.point_mm, machine.kinematics.part_to_machine.origin_mm)]
        r, n = 130 - middle[2], 720
        at = [
            (10 * k / n, middle[1] - r * math.sin(math.pi * k / n), middle[2] + r * math.cos(math.pi * k / n))
            for k in range(n + 1)
        ]
        turns = [
            Motion(
                k + 1,
                'round',
                'mill6',
                Line(at[k], at[k + 1]),
                None,
                'rapid',
                AxisTurn((0.0, -math.sin(math.pi * k / n), math.cos(math.pi * k / n)), (1.0, 0.0, 0.0), math.pi / n),
            )
            for k in range(n)
        ]
        begin = (WorkOffset(1), ToolChange('mill6', 1, 1, (0, middle[1], 130)), Spindle(5000))
        made = Program('part', 'r1', (MILL,), at[0], (*begin, *turns), frame=WorkFrame())
        lines = post_setups([(made, machine.rotary_setup)], machine).text.splitlines()
        (block,) = [x for x in lines[lines.index('G43 H1') + 1 :] if x[:2] in ('G0', 'G1')]
        self.assertRegex(block, r'^G0 X10 Y-?[0-9.]+ A-?180$')

    def test_z_goes_to_the_work_where_a_turn_after_the_change_left_the_table(self):
        # The table turns 22.5 degrees on the way over, and the first cut turns on as it comes down. Z is still where M6 left
        # it, machine 200, and goes to that place by its word first: Z130, whatever angle the change found the table at.
        machine = on_linuxcnc(tool_change_position_mode='z_home', tool_change_home_z_mm=200)
        (joint,) = machine.kinematics.joints
        middle = [a - b for a, b in zip(joint.point_mm, machine.kinematics.part_to_machine.origin_mm)]
        n = 90  # one run of moves with the cut after them

        def at(x, r, k):
            return (x, middle[1] - r * math.sin(math.pi * k / 720), middle[2] + r * math.cos(math.pi * k / 720))

        def turned(k):
            start = (0.0, -math.sin(math.pi * k / 720), math.cos(math.pi * k / 720))
            return AxisTurn(start, (1.0, 0.0, 0.0), math.pi / 720)

        r = 130 - middle[2]
        over = [Line(at(10 * k / n, r, k), at(10 * (k + 1) / n, r, k + 1)) for k in range(n)]
        moves = [Motion(k + 1, 'round', 'mill6', line, None, 'rapid', turned(k)) for k, line in enumerate(over)]
        down = Line(over[-1].end, at(10, r - 100, n + 1))
        moves.append(Motion(n + 1, 'round', 'mill6', down, 600, 'plunge', turned(n)))
        begin = (WorkOffset(1), ToolChange('mill6', 1, 1, (0, middle[1], 130)), Spindle(5000))
        made = Program('part', 'r1', (MILL,), over[0].start, (*begin, *moves), frame=WorkFrame())
        lines = post_setups([(made, machine.rotary_setup)], machine).text.splitlines()
        first, second, *cut = [x for x in lines[lines.index('G43 H1') + 1 :] if x[:2] in ('G0', 'G1')]
        self.assertRegex(first, r'^G0 X10 Y-?[0-9.]+ A-?22.5$')
        self.assertRegex(second, r'^G1 Z130 F[0-9.]+$')
        self.assertTrue(cut)
        self.assertRegex(cut[-1], r' Z30 A-?22.75 F')


class Records(unittest.TestCase):
    """How a program is cut for its replays."""

    def test_a_run_of_turning_moves_names_each_ones_operation(self):
        # Two operations of one tool, turning on from one into the other: they are posted as one run.
        first, last = (
            Motion(
                k + 1,
                op,
                't1',
                Line((10.0 * k, 0.0, 0.0), (10.0 * k + 10, 0.0, 0.0)),
                600,
                'cut',
                AxisTurn(
                    (0.0, -math.sin(math.radians(20 * k)), math.cos(math.radians(20 * k))),
                    (1.0, 0.0, 0.0),
                    math.radians(20),
                ),
            )
            for k, op in enumerate(('rough', 'line'))
        )
        placed = RotarySetup(start_rotary_deg=(0, 0))
        done = post_setups(
            [(program('round', WorkFrame(), (first, last), start=(0, 0, 0)), placed)],
            lathe_or_mill(trunnion(), words()),
        )
        moves = [e for e in done.setups[0]['events'] if isinstance(e, Motion)]
        self.assertEqual({m.operation for m in moves}, {'rough', 'line'})
        for m in moves:
            self.assertEqual(m.operation, 'rough' if m.curve.end[0] < 10 + 1e-6 else 'line')

    def test_a_tilt_that_would_run_out_later_goes_the_other_way_from_the_start(self):
        # The tool leans over the part's +Y, a tenth of a degree a move, to 40. The cradle gets there by A-40, past its
        # end at -30, or by A40 with the table half way round. Through the first 299 moves the way by A- has the room, and
        # the table needn't turn for it: chosen by fewer moves than all of them it runs out.
        lean = [math.radians(k / 10) for k in range(401)]
        at = [0.0]
        for k in range(400):
            at.append(at[-1] + (0.1, 0.12)[k % 2])
        moves = [
            Motion(
                k + 1,
                'lean',
                't1',
                Line((at[k], 0.0, 0.0), (at[k + 1], 0.0, 0.0)),
                600,
                'cut',
                AxisTurn((0.0, math.sin(lean[k]), math.cos(lean[k])), (-1.0, 0.0, 0.0), lean[k + 1] - lean[k]),
            )
            for k in range(400)
        ]
        done = post_setups(
            [(program('lean', WorkFrame(), moves, start=(0, 0, 0)), RotarySetup(start_rotary_deg=(0, 0)))],
            lathe_or_mill(trunnion(), words()),
        )
        motions = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and isinstance(e.axis, AxisJoints)]
        angles = [[math.degrees(v) for v in e.axis.to_rad] for e in motions]
        self.assertGreater(min(a for a, _ in angles), -0.01)
        self.assertAlmostEqual(angles[-1][0], 40, delta=0.01)
        self.assertAlmostEqual(abs(math.remainder(angles[-1][1], 360)), 180, delta=0.01)
        # The table goes half way round once, before anything is cut: the tip stands still, and no later block turns it back.
        turn, cuts = angles[:-400], angles[-400:]
        self.assertEqual(done.report['repositions'], len(turn))
        self.assertLess(max(abs(a) for a, _ in turn), 0.01)
        steps = [c - before for (_, before), (_, c) in zip([(0, 0), *turn], turn)]
        self.assertTrue(all(step < 0 for step in steps) or all(step > 0 for step in steps))
        self.assertLess(max(math.dist(e.curve.end, (0, 0, 0)) for e in motions[: len(turn)]), 0.002)
        self.assertLess(max(abs(abs(c) - 180) for _, c in cuts), 0.01)

    def test_a_tool_back_at_another_place_starts_a_stretch(self):
        from camlib.jobs import _cut_records, _opening, _stretches

        a = move(1, (0, 0, 10), (5, 0, 10))
        b = replace(move(2, (0, 0, 50), (0, 0, 10)), tool='t2')
        c = move(3, (0, 0, 70), (0, 0, 10))
        changes = (
            ToolChange('t1', 1, 1, (0, 0, 10)),
            ToolChange('t2', 2, 2, (0, 0, 50)),
            ToolChange('t1', 1, 1, (0, 0, 70)),
        )
        written = dict(start_mm=(0, 0, 10), start_tool=None, events=[changes[0], a, changes[1], b, changes[2], c])
        out = _stretches(written)
        self.assertEqual([s.moves for s in out], [[a, b], [c]])
        self.assertEqual([s.poses for s in out], [{'t1': (0, 0, 10), 't2': (0, 0, 50)}, {'t1': (0, 0, 70)}])
        self.assertEqual([(s.start, s.first_change) for s in out], [((0, 0, 10), None), ((0, 0, 10), 2)])
        # Its records: the block before the change (a brake, a mode word)
        # still belongs to what came before it.
        lines = [dict(number=n) for n in range(1, 9)]

        def check(first, last, change=None):
            effects = [] if change is None else [change.to_dict()]
            return dict(line_interval=[first, last], control_effects=effects, motion=None)

        checked = [
            check(1, 1, changes[0]),
            check(2, 2),
            check(3, 3, changes[1]),
            check(4, 4),
            check(6, 7, changes[2]),
            check(8, 8),
        ]
        # However they are parted into the program's chunks.
        for at in range(len(checked) + 1):
            chunks = [
                SimpleNamespace(data=dict(lines=[lines[0]], checked=[])),
                SimpleNamespace(data=dict(lines=lines[1:at], checked=checked[:at])),
                SimpleNamespace(data=dict(lines=lines[max(at, 1) :], checked=checked[at:])),
                SimpleNamespace(data=dict(lines=[], checked=[])),
            ]
            whole = [list(records.parts()) for records in _cut_records(chunks, {2})]
            self.assertEqual([[n['number'] for n in part] for ((part, _),) in whole], [[1, 2, 3, 4, 5], [6, 7, 8]])
            self.assertEqual([part for ((_, part),) in whole], [checked[:4], checked[4:]])
            self.assertEqual(_opening(chunks, {2}), (lines[:4], checked[:4]))
            self.assertEqual(_opening(chunks, (), most=2), (lines[:2], checked[:2]))

    def test_records_are_read_a_part_at_a_time_and_none_is_left_out(self):
        from camlib.jobs import _Records, _cut_records, _opening

        lines, checked, at = [], [], 1
        for k in range(301):
            # Records of no line, of one and of some, with lines between that no record has.
            count, between = k % 3, int(k % 7 == 0)
            moves = k % 5 != 0
            checked.append(
                dict(
                    line_interval=[at, at + count - 1],
                    control_effects=None,
                    motion=dict(id=k, kind='rapid' if k < 90 else 'cut') if moves else None,
                )
            )
            lines += [dict(number=n) for n in range(at, at + count + between)]
            at += count + between
        for size, parts in ((64, 5), (100, 4), (301, 1), (400, 1)):
            for width in (1, 7, 64, 500):
                chunks, taken = [], 0
                for k in range(0, len(checked), width):
                    mine = checked[k : k + width]
                    last = max(c['line_interval'][1] for c in mine) if k + width < len(checked) else at
                    here = [n for n in lines if taken < n['number'] <= last]
                    taken = max(taken, last)
                    chunks.append(SimpleNamespace(data=dict(lines=here, checked=mine)))
                (records,) = _cut_records(chunks, set())
                self.assertIsInstance(records, _Records)
                got = list(records.parts(size))
                self.assertEqual([len(c) for _, c in got], [size] * (parts - 1) + [301 - size * (parts - 1)])
                self.assertEqual([c for _, part in got for c in part], checked)
                self.assertEqual([n for now, _ in got for n in now], lines)
                for now, part in got[:-1]:
                    self.assertLessEqual(now[-1]['number'], max(c['line_interval'][1] for c in part))
                self.assertEqual(
                    list(records.places), [c['line_interval'][0] for c in checked if c['motion'] is not None]
                )
                # To the first cut, the 92nd record, or as many as are asked for.
                self.assertEqual(_opening(chunks, set())[1], checked[:64])
                self.assertEqual(_opening(chunks, set(), most=200)[1], checked[:92])

    def test_the_opening_blocks_state_the_frame_and_the_joints(self):
        engine = PostEngine(lathe_or_mill(trunnion(), words()))
        header = replace(program('front', FRONT, cutting()), events=())
        data = engine.begin(header, setup=RotarySetup(index_position_mm=(0, 0, 200))).data
        frame = dict(origin_mm=FRONT.origin_mm, x=FRONT.x, y=FRONT.y, z=FRONT.z)
        self.assertEqual(data['definition']['program_frame'], json.loads(json.dumps(frame)))
        # Before there is a tool the blocks say where the joints go, and
        # nothing of one whose place is not known.
        moves = [c['axis_move'] for c in data['checked']]
        self.assertEqual([m['linear_mm'] for m in moves], [[None, None, 200], [0, 0, 200], [0, 0, 200]])
        self.assertEqual([m['rotary_rad'] for m in moves], [[None, None], [None, None], [math.pi / 2, 0]])
        self.assertEqual([m['independent'] for m in moves], [False] * 3)


class TableLeftTurned(unittest.TestCase):
    """The tool leans 40 degrees toward the part's +X and stands up again. The cradle A tilts to -30 at most, so the
    table C stands at 90 for it, and is there when the operation ends. What follows is planned at the setup's own C 0."""

    INDEX = (0, 0, 200)
    LEAN = math.radians(40)

    def lean(self):
        top = (math.sin(self.LEAN), 0.0, math.cos(self.LEAN))
        down, up = AxisTurn((0, 0, 1), (0, 1, 0), self.LEAN), AxisTurn(top, (0, -1, 0), self.LEAN)
        return (
            Motion(1, 'lean', 't1', Line((0, 0, 20), (10, 0, 20)), 600, 'cut', down),
            Motion(2, 'lean', 't1', Line((10, 0, 20), (20, 0, 20)), 600, 'cut', up),
        )

    def face(self, start, name='t1'):
        """Over, down and along in the setup's own coordinates."""
        ways = [
            (3, start, (0, 0, start[2]), None, 'rapid'),
            (4, (0, 0, start[2]), (0, 0, 2), None, 'rapid'),
            (5, (0, 0, 2), (30, 0, 2), 600, 'cut'),
            (6, (30, 0, 2), (30, 0, 20), None, 'rapid'),
        ]
        return tuple(replace(move(i, a, b, f, kind), tool=name) for i, a, b, f, kind in ways)

    def machine(self, change=None, **more):
        machine = lathe_or_mill(trunnion(), words(), **more)
        if change is None:
            return machine
        other = replace(tool(), id='t2')
        place = ToolSetting.for_tool(other, number=2, length_register=2, position_after_mm=change)
        return replace(machine, tools=(*machine.tools, place))

    def held_at_zero(self, done, moves):
        """The operation's moves are read where they were planned, on a table at C 0; the ones the post added for it are
        those that turn."""
        (setup,) = done.setups
        ends = [e.curve.end for e in moves]
        read = [e for e in setup['events'] if isinstance(e, Motion) and e.operation == 'face']
        planned = [e for e in read if any(math.dist(e.curve.end, end) < 0.002 for end in ends)]
        self.assertEqual({e.axis for e in planned[-len(ends) :]}, {None})
        self.assertEqual(setup['blocks'][-1].rotary_end, (0.0, 0.0))
        for block, end in zip(setup['blocks'][-len(ends) :], ends):
            self.assertLess(math.dist(block.end, trunnion().linear(end, (0, 0), LENGTH)), 0.002)

    def test_it_turns_back_at_the_index_position(self):
        moves = self.face((20, 0, 20))
        header = program('part', WorkFrame(), (*self.lean(), *moves))
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX)
        done = post_setups([(header, setup)], self.machine())
        lines = done.lines
        # The first is the opening's, where the table is named for the next run.
        self.assertEqual(picked(lines, 'G0|G53')[:3], ['G53 G0 Z200', 'G53 G0 X0 Y0', 'G0 A0 C0'])
        at = last(lines, 'G53 G0 Z200')
        self.assertRegex(lines[at - 1] if lines[at - 1] != 'G94' else lines[at - 2], r'^G1 .*F')
        self.assertEqual(lines[at + 1 : at + 3], ['G53 G0 X0 Y0', 'G0 C0'])
        self.held_at_zero(done, moves)
        # The operation that leant ends on the table it was cut on.
        leant = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.operation == 'lean']
        self.assertAlmostEqual(leant[-1].axis.to_rad[1], math.pi / 2, places=6)

    def test_without_an_index_position_it_turns_under_an_upright_tool(self):
        moves = self.face((20, 0, 20))
        header = program('part', WorkFrame(), (*self.lean(), *moves))
        done = post_setups([(header, RotarySetup(start_rotary_deg=(0, 0)))], self.machine())
        self.assertNotIn('G53', ' '.join(done.lines))
        self.assertIn('G0 C0', done.lines)
        self.held_at_zero(done, moves)

    def test_after_a_change_at_the_changers_own_place_it_turns_there(self):
        # The changer is 300 to the side. Seen from the part on a table at C 90 it is elsewhere, and the plan's first
        # move would have started 420 from where the tool is.
        place = (-300, 0, 150)
        moves = self.face(place, 't2')
        events = (*self.lean(), Spindle(0), ToolChange('t2', 2, 2, place), Spindle(5000), *moves)
        header = program('part', WorkFrame(), events)
        header = replace(header, tools=(*header.tools, replace(tool(), id='t2')))
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX)
        done = post_setups([(header, setup)], self.machine(place))
        changed_at = [i for i, line in enumerate(done.lines) if line == 'M6'][1]
        rest = picked(done.lines[changed_at:], 'G0|G1|G53')
        self.assertEqual(rest[0], 'G0 C0')
        self.assertNotIn('G53', ' '.join(rest))
        # Straight from there over the work: nothing goes back to the changer.
        self.assertEqual(numbers(rest[1])['X'], 0)
        self.held_at_zero(done, moves)

    def test_a_move_of_the_leaning_operation_says_where_the_table_stands(self):
        # Upright moves of the same operation stay on the table as it is, and are read as made there.
        up = replace(move(3, (20, 0, 20), (20, 0, 40)), operation='lean')
        header = program('part', WorkFrame(), (*self.lean(), up))
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX)
        done = post_setups([(header, setup)], self.machine())
        self.assertNotIn('G0 C0', done.lines)
        last = done.setups[0]['events'][-1]
        self.assertEqual(last.axis.from_rad, last.axis.to_rad)
        self.assertAlmostEqual(last.axis.to_rad[1], math.pi / 2, places=6)

    def test_the_next_operation_that_leans_starts_from_the_setups_angles(self):
        again = [replace(m, id=m.id + 2, operation='again') for m in self.lean()]
        first, last = again
        again = (
            replace(first, curve=Line((20, 0, 20), (10, 0, 20))),
            replace(last, curve=Line((10, 0, 20), (0, 0, 20))),
        )
        header = program('part', WorkFrame(), (*self.lean(), *again))
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX)
        done = post_setups([(header, setup)], self.machine())
        self.assertEqual(done.lines.count('G0 C0'), 1)
        self.assertEqual(done.setups[0]['blocks'][-1].rotary_end[0], 0)

    def test_a_control_that_starts_its_mode_at_zero(self):
        kin = trunnion()
        machine = haas_machine(kin, haas_words(kin))
        moves = self.face((20, 0, 20))
        header = program('part', WorkFrame(), (*self.lean(), *moves))
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX, mode='tool_centre_point')
        done = post_setups([(header, setup)], machine, **HAAS)
        self.assertEqual(done.lines.count('G234 H1'), 2)
        self.held_at_zero(done, moves)

    def test_the_way_to_the_next_setup_starts_where_the_table_stands(self):
        first = program('top', WorkFrame(), self.lean())
        placed = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=self.INDEX)
        for frame, angles, turns in (
            # The job turns A alone, from C 0: here C goes there first.
            (FRONT, (90, 0), ['G0 C0', 'G0 A90']),
            (COMPOUND, (30, 45), ['G0 A30 C45']),
        ):
            ends = [trunnion().pose(self.INDEX, r, LENGTH)[0] for r in ((0, 0), angles)]
            turn = Motion(
                9,
                'index',
                't1',
                Line(*ends),
                None,
                'rapid',
                AxisJoints((0.0, 0.0), tuple(math.radians(v) for v in angles), False),
            )
            side = program('side', frame, cutting(), change=False)
            after = RotarySetup(rotary_deg=angles, index_position_mm=self.INDEX, index_moves=(turn,))
            with self.subTest(angles=angles):
                done = post_setups([(first, placed), (side, after)], self.machine())
                at = last(done.lines, 'G53 G0 Z200')
                turned = [line for line in done.lines[at + 2 :] if re.match('G0 [AC]', line)]
                self.assertEqual(turned[: len(turns)], turns)
                self.assertEqual(done.setups[1]['blocks'][-1].rotary_end, tuple(float(v) for v in angles))
                # A place it was not planned for is still found.
                with self.assertRaisesRegex(ValueError, 'from where the job planned it'):
                    moved = replace(after, index_position_mm=(0, 0, 190))
                    post_setups([(first, placed), (side, moved)], self.machine())

    def test_an_endless_table_is_not_wound_back(self):
        engine = PostEngine(self.machine())
        self.assertEqual(engine._nearest((0.0, 312.0), (0.0, 2000.0)), (0.0, 2112.0))
        self.assertEqual(engine._nearest((0.0, 312.0), (0.0, -47.0)), (0.0, -48.0))
        kin = trunnion()
        ends = replace(kin.joints[1], wraps=False, travel_deg=(-360, 360))
        limited = lathe_or_mill(replace(kin, joints=(kin.joints[0], ends)), words(wrapped=(False, False)))
        self.assertEqual(PostEngine(limited)._nearest((0.0, 90.0), (0.0, 300.0)), (0.0, 90.0))
        self.assertEqual(PostEngine(limited)._nearest((0.0, 90.0), (0.0, -300.0)), (0.0, -270.0))


class LeaningFromTheTop(unittest.TestCase):
    """A bevel along the bar's top edge at X40, cut with the head at B 45 from the top of the machine's travel. The head
    turns about +Y 150 over the spindle's gauge point, so the tip of the 70 long tool is 220 from it: with the linear
    axes at (300, 0, 100) it is at X 144.4, Z 94.4."""

    def job(self, top):
        s = math.sqrt(0.5)
        reach = 220 * s
        joint = camlib.RotaryJoint('B', 'head', (0, 1, 0), (0, 0, 150), 3600, travel_deg=(-110, 110))
        head = camlib.RotaryMachine(camlib.Kinematics((joint,)), (0, -100, -100), (400, 100, top))
        frame = WorkFrame((37, 0, 17), (s, 0, -s), (0, 1, 0), (s, 0, s))
        x, z = 300 - reach - 37, 100 + 150 - reach - 17
        start = (s * (x - z), 0, s * (x + z))
        edge = camlib.PlanarRegion(
            'edge', (camlib.Component(camlib.Boundary.polygon(((-9, -26), (9, -26), (9, 26), (-9, 26)))),)
        )
        flat = camlib.Pocket(
            'flat',
            MILL,
            region=edge,
            top_z_mm=3 * math.sqrt(2),
            floor_z_mm=0,
            stepdown_mm=2.5,
            stepover_mm=2.5,
            clearance_z_mm=10,
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=8000,
            coolant='off',
            tool_number=1,
            length_register=1,
        )
        setup = camlib.Setup(
            'edge', None, (MILL,), (flat,), initial_position_mm=start, frame=frame, verification=CHECKS, rotary=head
        )
        return camlib.Job('bar', '1', (setup,), stock=job().stock), s

    def moves(self, top):
        planned, s = self.job(top)
        ((run, _),) = planned.programs(executable=engine())
        moves = [e for e in run.events if isinstance(e, Motion)]

        def height(p):
            # The tip's height on the machine: the setup's X runs down.
            return 17 + s * (p[2] - p[0])

        return moves, height

    def test_over_at_the_machine_s_height_and_down_along_the_tool(self):
        moves, height = self.moves(100)
        over, down = moves[:2]
        self.assertAlmostEqual(height(over.curve.start), height(over.curve.end), places=9)
        self.assertEqual(over.kind, 'rapid')
        self.assertEqual(down.curve.start, over.curve.end)
        self.assertEqual(down.curve.start[:2], down.curve.end[:2])
        self.assertAlmostEqual(down.curve.end[2], 10)
        self.assertEqual([m.id for m in moves], list(range(moves[0].id, moves[0].id + len(moves))))

    def test_with_room_above_the_way_is_level_in_the_setup(self):
        moves, height = self.moves(200)
        over = moves[0]
        self.assertAlmostEqual(over.curve.start[2], over.curve.end[2], places=9)
        self.assertGreater(height(over.curve.end), height(over.curve.start) + 1)
        # The same cuts either way.
        low, _ = self.moves(100)
        cuts = [[m.curve for m in way if m.kind == 'cut'] for way in (moves, low)]
        self.assertEqual(*cuts)


if __name__ == '__main__':
    unittest.main()
