"""One program for a whole job on a rotary machine (#2, #3, #5): its index moves and brakes, the machine's bodies along
it from the first block to the last, and what its moves take. The part is the 40 mm square bar of test_indexed_job, one
slot in each face, on a table A that turns it about -X; the words are worked by hand for it.

The table's axis is the bar's own, at the machine's zero, so every face comes up in the same place and a setup's X Y Z
are the machine's: the part's -Y, up at A 90, is the setup's Z, and the part's +Z its Y. The slot goes from X-5 to X45 at
Z15, five deep. The tool is 70 long: with its tip at Z30 the spindle is at machine Z100. The index position X20 Y0 Z150
has the tip at Z80 while the table turns."""

from dataclasses import replace
import json
import math
from pathlib import Path
import re
from tempfile import TemporaryDirectory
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
from camlib.motion import AxisJoints, AxisTurn, Dwell, Line, Motion, RotaryClamp, ToolChange, WorkFrame
from camlib.multiaxis_post import PoseBlock, RotaryGCodePost
from camlib.post import PostEngine, RotarySetup, ToolSetting, post_setups
from camlib.verification import StockContactOptions
from test_indexed_job import CHECKS, FACES, MILL, START, engine, job, slot, table
from test_rotary_posts import (
    COMPOUND,
    FRONT,
    HAAS,
    LENGTH,
    SETTINGS,
    changed,
    cutting,
    haas,
    lathe_or_mill,
    linuxcnc,
    move,
    one_axis,
    program,
    second,
    swap,
    trunnion,
    words,
)

INDEX = (20, 0, 150)
# LinuxCNC's own interpreter has no M10 and M11 (interp_array.cc, _ems): a
# brake there is a digital output, on with M64 and off with M65.
OUTPUT = ('M64 P0', 'M65 P0')


def tools():
    return (ToolSetting.for_tool(MILL, number=1, length_register=1, position_after_mm=START),)


def on_linuxcnc(codes=OUTPUT, **change):
    values = {**SETTINGS, 'tool_change_position_mode': 'preserve_tip', **change}
    return linuxcnc.define_machine(
        'Mill with a table',
        tools(),
        table(clamp_codes=codes).kinematics,
        words(wrapped=(False,)),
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
        want = ['M64 P0', *cut]
        for angle in (90, 180, 270):
            # Up and over, the brake off for the turn alone; then level over
            # the next face at the tip's Z80, and down.
            want += ['G53 G0 Z150', 'G53 G0 X20 Y0', 'M65 P0', f'G0 A{angle}', 'M64 P0']
            want += ['G0 X-5 Y0 Z80', 'G0 X-5 Y0 Z30', *cut]
        self.assertEqual(picked(lines, 'G0|G1|G53|M64|M65'), want)
        # One tool, changed to once; the spindle stops before each turn.
        self.assertEqual(lines.count('M6'), 1)
        self.assertEqual(lines.count('G43 H1'), 1)
        for at in (i for i, line in enumerate(lines) if line == 'M65 P0'):
            stopped = max(i for i in range(at) if lines[i] == 'M5')
            self.assertGreater(stopped, max(i for i in range(at) if lines[i].startswith('M3')))
        # Every check ran and is clear: nothing had to be accepted.
        self.assertEqual((done.findings, done.accepted), ((), ()))
        self.assertNotIn('machine', done.unchecked)
        self.assertEqual(done.machine['status'], 'clear', done.machine)
        self.assertTrue(done.machine['complete'])
        # Three moves a face; between two, up, over, the turn, over and down.
        self.assertEqual((done.motions, done.machine['decoded_motions']), (4 * 3 + 3 * 5, 27))
        self.assertEqual(done.machine['tool_changes'], 1)
        self.assertEqual(done.material['status'], 'clear')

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
        camlib.EndMill('em4', diameter=4, flute_length=20, overall_length=60),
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
                    *('G0 X-5 Y0 Z80', 'G0 X-5 Y0 Z30', 'G0 X-5 Y0 Z15', 'G1 X45 Y0 Z15 F600', 'G0 X45 Y0 Z30'),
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


class Records(unittest.TestCase):
    """How a program is cut for its replays."""

    def test_a_tool_back_at_another_place_starts_a_stretch(self):
        from camlib.jobs import _cut_records, _stretches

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
        cut = _cut_records(lines, checked, {2})
        self.assertEqual([[n['number'] for n in part] for part, _ in cut], [[1, 2, 3, 4, 5], [6, 7, 8]])
        self.assertEqual([len(c) for _, c in cut], [4, 2])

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


if __name__ == '__main__':
    unittest.main()
