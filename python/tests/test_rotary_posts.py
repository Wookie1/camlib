"""Programs for machines with rotary axes (#2, #3, #4, #5, #6): words worked by hand, every control's program decoded to
the planned tip and tool axis, one wrong word at a time refused, and the three-axis posts as they were.

The hand arithmetic here is written out from docs/multi-axis.md, 2.1 to 2.4, and shares nothing with the engine or the
decoder. The tool is 60 mm from its gauge point to its tip."""

from dataclasses import replace
import math
from pathlib import Path
import random
import re
import sys
import unittest

import camlib
from camlib.motion import (
    Arc,
    AxisJoints,
    AxisTurn,
    Coolant,
    Cycle,
    Helix,
    Line,
    Motion,
    Program,
    Spindle,
    Stop,
    ToolChange,
    WorkFrame,
    WorkOffset,
)
from camlib.multiaxis_post import (
    _curve_gap,
    DecodedBlock,
    PoseBlock,
    _face_bend,
    RotaryGCodeDecoder,
    RotaryGCodePost,
    RotaryPostEngine,
    _joints_bound,
    post_setups,
)
from camlib.post import GCodeDialect, Machine, PostEngine, RotarySetup, RotaryWords, ToolSetting, post_program
from test_post import fixture
from test_simulation import tool

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'examples'))
try:
    import centroid_rotary_post as centroid
    import fanuc_30i_rotary_post as fanuc
    import haas_ngc_post
    import haas_rotary_post as haas
    import linuxcnc_rotary_post as linuxcnc
    import siemens840d_rotary_post as siemens
finally:
    sys.path.pop(0)

LENGTH = 60.0
# The part's origin on the trunnion, and the two joints' centres: none of
# them meet.
PART = (15.0, 20.0, -10.0)


def cos(deg):
    return math.cos(math.radians(deg))


def sin(deg):
    return math.sin(math.radians(deg))


def trunnion(codes=False):
    """A cradle A about -X through y 10, z -50, carrying a table C about -Z through x 5."""
    return camlib.Kinematics(
        (
            camlib.RotaryJoint(
                'A',
                'work',
                (-1, 0, 0),
                (0, 10, -50),
                3000,
                travel_deg=(-30, 120),
                clamp_codes=('M10', 'M11') if codes else None,
            ),
            camlib.RotaryJoint(
                'C', 'work', (0, 0, -1), (5, 0, 0), 6000, wraps=True, clamp_codes=('M12', 'M13') if codes else None
            ),
        ),
        part_to_machine=WorkFrame(PART),
    )


def trunnion_place(p, a, c):
    """Where a point of the part is on the machine, from the work offset, with the table at A a, C c. C turns the part
    by c about -Z through (5, 0): x' = x cos + y sin, y' = -x sin + y cos; then A turns it by a about -X through
    (y 10, z -50): y' = y cos + z sin, z' = -y sin + z cos."""
    x, y, z = (v + o for v, o in zip(p, PART))
    x -= 5
    x, y = x * cos(c) + y * sin(c) + 5, -x * sin(c) + y * cos(c)
    y, z = y - 10, z + 50
    y, z = y * cos(a) + z * sin(a) + 10, -y * sin(a) + z * cos(a) - 50
    return tuple(v - o for v, o in zip((x, y, z), PART))


def trunnion_axis(a, c):
    """The tool's axis in the part: +Z turned back by the table."""
    return (sin(c) * sin(a), -cos(c) * sin(a), cos(a))


def one_axis():
    """One table A about -X on its own centre line, the part's origin on it."""
    return camlib.Kinematics((camlib.RotaryJoint('A', 'work', (-1, 0, 0), (0, 0, 0), 9000, wraps=True),))


def spindle_c():
    """A C axis about -Z under an upright tool, the part's origin on it."""
    return camlib.Kinematics((camlib.RotaryJoint('C', 'work', (0, 0, -1), (0, 0, 0), 90000, wraps=True),))


FRONT = WorkFrame((3, -12, 4), (1, 0, 0), (0, 0, 1), (0, -1, 0))
"""The part's -Y face: a point (X, Y, Z) of the setup is the part's (3 + X, -12 - Z, 4 + Y)."""

COMPOUND = WorkFrame(
    (2, 1, 0),
    (cos(45), sin(45), 0),
    (-sin(45) * cos(30), cos(45) * cos(30), sin(30)),
    trunnion_axis(30, 45),
)
"""A plane reached at A 30, C 45, its X along machine X there."""

TOOLS = (tool(),)
SETTINGS = dict(
    output_units='mm',
    decimals=3,
    max_feed_mm_min=10000,
    max_spindle_rpm=12000,
    rapid_mm_min=9000,
    planes=('xy', 'xz', 'yz'),
    arcs=True,
    helices=True,
    max_sweep_rad=math.tau,
    max_tool_number=99,
    max_length_register=99,
    tool_changes=True,
    flood=True,
    mist=False,
    tool_change_position_mode='table',
)


def table():
    return (ToolSetting.for_tool(TOOLS[0], number=1, length_register=1, position_after_mm=(0, 0, 150)),)


def move(id, a, b, feed=None, kind='rapid', op='face'):
    return Motion(id, op, 't1', Line(tuple(map(float, a)), tuple(map(float, b))), feed, kind)


def cutting(arc=False):
    """Down, along, (a quarter circle,) and up again."""
    out = [
        move(1, (0, 0, 20), (0, 0, 2)),
        move(2, (0, 0, 2), (0, 0, -3), 300, 'plunge'),
        move(3, (0, 0, -3), (10, 0, -3), 600, 'cut'),
    ]
    end = (10, 0)
    if arc:
        out.append(Motion(4, 'face', 't1', Arc((10, 0, -3), (15, 5, -3), (10, 5, -3), math.pi / 2), 600, 'cut'))
        end = (15, 5)
    out.append(move(5, (*end, -3), (*end, 20)))
    return tuple(out)


def program(name, frame, motions, start=(0, 0, 20), change=True):
    begin = (WorkOffset(1), ToolChange('t1', 1, 1, start), Spindle(5000)) if change else ()
    return Program(name, 'r1', TOOLS, tuple(map(float, start)), (*begin, *motions), frame=frame)


def words(**change):
    values = dict(decimals=3, axis_tolerance_deg=0.02, wrapped=(False, False), inverse_time_decimals=4)
    return linuxcnc.rotary_words(**{**values, **change})


def lathe_or_mill(kin, rw, **change):
    return linuxcnc.define_machine('Trunnion', table(), kin, rw, **{**SETTINGS, **change})


def after(lines, first):
    return lines[lines.index(first) :]


def numbers(line):
    return {w: float(v) for w, v in re.findall(r'([A-Z])([+-]?[0-9.]+)', line)}


def changed(post, edit):
    """The post with each written line passed through ``edit`` (None drops it)."""

    class Changed(post):
        def emit(self, *parts):
            line = edit(' '.join(str(p) for p in parts if p is not None and p != ''))
            if line is not None:
                super().emit(line)

    return Changed


def swap(old, new):
    """An edit of the first line equal to ``old`` alone."""
    done = []

    def edit(line):
        if line == old and not done:
            done.append(line)
            return new
        return line

    return edit


class HandWorked(unittest.TestCase):
    def near(self, got, want, places=6):
        self.assertEqual(len(got), len(want))
        for a, b in zip(got, want):
            self.assertAlmostEqual(a, b, places=places)

    def test_a_trunnion_with_centre_offsets_word_for_word(self):
        # At A 90, C 0 the setup's point is on the machine, before the part's
        # offset (15, 20, -10), at (18 + X, 8 - Z, -6 + Y); from the cradle's
        # centre (y 10, z -50) that is (-2 - Z, 44 + Y), which A 90 turns to
        # (44 + Y, 2 + Z): the word is (3 + X, 34 + Y, -38 + Z).
        done = post_setups(
            [(program('front', FRONT, cutting(arc=True)), RotarySetup(index_position_mm=(0, 0, 200)))],
            lathe_or_mill(trunnion(), words()),
        )
        self.assertEqual(
            done.lines,
            [
                *('G21', 'G90', 'G91.1', 'G17', 'G94', 'G97', 'G40', 'G49', 'G80', 'G92.1', 'G61.1', 'M5', 'M9'),
                'G53 G0 Z200',
                'G53 G0 X0 Y0',
                'G0 A90 C0',
                'G54',
                'T1',
                'M6',
                'M3 S5000',
                'G43 H1',
                # Level at the height the tool change left, then down.
                'G0 X3 Y34',
                'G0 X3 Y34 Z-18',
                'G0 X3 Y34 Z-36',
                'G1 X3 Y34 Z-41 F300',
                'G1 X13 Y34 Z-41 F600',
                'G3 X18 Y39 I0 J5 F600',
                'G0 X18 Y39 Z-18',
                'M5',
                'G49',
                'M2',
            ],
        )
        # And back: the decoded moves are the planned ones, in the setup.
        cut = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut']
        self.near(cut[0].curve.end, (10, 0, -3))
        arc = cut[1].curve
        self.near((*arc.end, *arc.center, arc.sweep_rad), (15, 5, -3, 10, 5, -3, math.pi / 2))
        self.assertTrue(all(e.axis is None for e in cut))

    def test_two_setups_in_one_program_the_second_on_a_compound_angle(self):
        first = program('front', FRONT, cutting())
        second = program('tilted', COMPOUND, cutting(arc=True), change=False)
        index = RotarySetup(index_position_mm=(0, 0, 200))
        done = post_setups([(first, index), (second, index)], lathe_or_mill(trunnion(), words()))
        self.assertEqual([s['rotary_deg'] for s in done.setups], [(90, 0), (30, 45)])
        tail = after(done.lines, 'G0 A30 C45')
        # The length offset stays on; the approach and the cut are the
        # setup's points put on the machine by hand.
        f = COMPOUND
        for line, p in zip(tail[2:6], ((0, 0, 20), (0, 0, 2), (0, 0, -3), (10, 0, -3))):
            part = tuple(o + sum(e[i] * v for e, v in zip((f.x, f.y, f.z), p)) for i, o in enumerate(f.origin_mm))
            want = trunnion_place(part, 30, 45)
            got = numbers(line)
            for w, v in zip('XYZ', want):
                self.assertAlmostEqual(got[w], v, delta=0.0006, msg=line)
        # X is along machine X there, so the arc stays an arc in G17.
        self.assertTrue(any(line.startswith('G3 X') for line in tail))
        self.assertLess(done.report['max_tip_deviation_mm'], 0.002)

    def test_a_head_and_a_table_with_the_length_in_the_program(self):
        # B about +Y at (0, 0, 240) under a gauge point at z 400. At B 30 the
        # tip at zero, z 340, is 100 above the pivot: it goes to
        # (100 sin 30, 0, 240 + 100 cos 30). The gauge line's word is the
        # part's point less that, plus 400: (x - 50, y, z + 160 - 86.602540).
        kin = camlib.Kinematics(
            (
                camlib.RotaryJoint('C', 'work', (0, 0, -1), (0, 0, 0), 6000, wraps=True),
                camlib.RotaryJoint('B', 'head', (0, 1, 0), (0, 0, 240), 3000, travel_deg=(-110, 110)),
            ),
            gauge_mm=(0, 0, 400),
        )
        rw = replace(words(), length_in_program=True)
        frame = WorkFrame((7, 2, 5), (cos(30), 0, -sin(30)), (0, 1, 0), (sin(30), 0, cos(30)))
        done = post_setups(
            [(program('tilt', frame, cutting()), RotarySetup(rotary_deg=(0, 30), index_position_mm=(0, 0, 300)))],
            lathe_or_mill(kin, rw),
        )
        self.assertNotIn('G43 H1', done.lines)
        z = 5 + 160 - 100 * cos(30)
        cut = numbers(next(line for line in done.lines if line.endswith('F600')))
        # (10, 0, -3) of the setup is (7 + 10 cos 30 - 3 sin 30, 2, 5 - 10 sin 30 - 3 cos 30).
        self.assertAlmostEqual(cut['X'], 7 + 10 * cos(30) - 1.5 - 50, delta=0.0006)
        self.assertAlmostEqual(cut['Z'], z - 5 - 3 * cos(30), delta=0.0006)
        self.assertIn('length_in_program', done.report['premises'][0])
        # Without it, the plain length offset along machine Z is refused.
        with self.assertRaisesRegex(ValueError, 'the head is tilted'):
            post_setups(
                [(program('tilt', frame, cutting()), RotarySetup(rotary_deg=(0, 30), index_position_mm=(0, 0, 300)))],
                lathe_or_mill(kin, words()),
            )

    def test_every_control_leaves_the_length_to_the_program(self):
        """No control is told of a length it would add along machine Z under a head that leans (#833)."""
        kin = camlib.Kinematics(
            (
                camlib.RotaryJoint('C', 'work', (0, 0, -1), (0, 0, 0), 6000, wraps=True),
                camlib.RotaryJoint('B', 'head', (0, 1, 0), (0, 0, 240), 3000, travel_deg=(-110, 110)),
            ),
            gauge_mm=(0, 0, 400),
        )
        frame = WorkFrame((7, 2, 5), (cos(30), 0, -sin(30)), (0, 1, 0), (sin(30), 0, cos(30)))
        setup = RotarySetup(start_rotary_deg=(0, 0), rotary_deg=(0, 30), index_position_mm=(0, 0, 300))
        plain = post_setups(
            [(program('tilt', frame, cutting()), setup)], lathe_or_mill(kin, replace(words(), length_in_program=True))
        )
        want = numbers(next(line for line in plain.lines if line.endswith('F600')))
        for name, made, pair in (
            (
                'haas',
                haas_machine(
                    kin,
                    haas.rotary_words(
                        kin, decimals=3, axis_tolerance_deg=0.02, modes=('joints',), inverse_time_decimals=3
                    ),
                ),
                HAAS,
            ),
            ('fanuc', fanuc_machine(kin, modes=('joints',), tool_centre=None, plane=None), FANUC),
            ('centroid', centroid_machine(kin, modes=('joints',)), CENTROID),
            ('siemens', siemens_machine(kin, modes=('joints',), swivel=None, orientation=None), SIEMENS),
        ):
            with self.subTest(name):
                words_ = replace(made.dialect.rotary_words, length_in_program=True)
                machine = replace(made, dialect=replace(made.dialect, rotary_words=words_))
                done = post_setups([(program('tilt', frame, cutting()), setup)], machine, **pair)
                self.assertFalse([line for line in done.lines if re.search(r'G43|\bH[1-9]|\bD[1-9]', line)])
                cut = next(numbers(line) for line in done.lines if re.search(r'F600\b', line) and 'X' in line)
                for letter in 'XZ':
                    self.assertAlmostEqual(cut[letter], want[letter], delta=0.0011)

    def test_a_45_degree_nutating_head(self):
        # B about (0, 1, 1)/sqrt 2 at half a turn takes the spindle from +Z to
        # +Y, and the tip, 70 above the pivot at z 250, to y 70, z 250. The
        # word is the part's point less (0, 70, 250), plus the gauge's 380.
        r = math.sqrt(0.5)
        kin = camlib.Kinematics(
            (
                camlib.RotaryJoint('C', 'head', (0, 0, 1), (0, 0, 0), 6000, wraps=True),
                camlib.RotaryJoint('B', 'head', (0, r, r), (0, 0, 250), 3000, travel_deg=(-180, 180)),
            ),
            gauge_mm=(0, 0, 380),
        )
        frame = WorkFrame((0, 40, 0), (1, 0, 0), (0, 0, -1), (0, 1, 0))
        done = post_setups(
            [(program('side', frame, cutting()), RotarySetup(rotary_deg=(0, 180), index_position_mm=(0, 0, 300)))],
            lathe_or_mill(kin, replace(words(), length_in_program=True)),
        )
        # (0, 0, -3) of the setup is (0, 37, 0) of the part: Y 37 - 70, Z 0 -
        # 250 + 380. Down the tool is along machine Y.
        self.assertIn('G0 C0 B180', done.lines)
        self.assertIn('G1 Y-33 F300', done.lines)
        self.assertIn('G1 X10 F600', done.lines)
        self.assertEqual(numbers(next(line for line in done.lines if line.startswith('G0 X0 Y-')))['Z'], 130)

    def test_a_quarter_turn_at_inverse_time_two_takes_thirty_seconds(self):
        # The tip rides the part's surface at 100 mm: the machine's X Y Z
        # stand still. F2 is half a minute, 3 degrees a second.
        kin = one_axis()
        block = PoseBlock(
            Motion(
                2,
                'ring',
                't1',
                Line((0.0, 0.0, 100.0), (0.0, -100.0, 0.0)),
                200 * math.sqrt(2),
                'cut',
                AxisJoints((0.0, 0.0), (math.pi / 2, 0.0), False),
            ),
            (((0.0, 0.0, 160.0), (0.0,)), ((0.0, 0.0, 160.0), (90.0,))),
            30.0,
        )
        p = program('ring', WorkFrame(), (move(1, (0, 0, 120), (0, 0, 100), op='ring'), block), start=(0, 0, 120))
        setup = RotarySetup(start_rotary_deg=(0,))
        rw = words(wrapped=(False,))
        done = post_setups([(p, setup)], lathe_or_mill(kin, rw, max_feed_mm_min=20000))
        self.assertEqual(after(done.lines, 'G93')[:3], ['G93', 'G1 X0 Y0 Z100 A90 F2', 'G94'])
        turned = done.setups[0]['blocks'][-1]
        self.assertIsInstance(turned, DecodedBlock)
        self.assertEqual((turned.seconds, turned.rotary_end), (30, (90,)))
        self.near(turned.tip_end, (0, -100, 0))
        # The bound of the tip's path from its chord, (pi/2)^2 100 / 8, holds
        # the true sagitta 100 (1 - cos 45 deg).
        bend, _ = _joints_bound(kin, (0, 0, 160), (0,), (0, 0, 160), (90,), LENGTH)
        self.assertAlmostEqual(bend / 8, 30.8425, places=4)
        self.assertGreater(bend / 8, 100 * (1 - cos(45)))

        # One wrong word at a time.
        for old, new, says in (
            ('G1 X0 Y0 Z100 A90 F2', 'G1 X0 Y0 Z100 A90 F3', 'F word gives the block 20 s'),
            ('G1 X0 Y0 Z100 A90 F2', 'G1 X0 Y0 Z100 A-90 F2', 'turns A to -90'),
            ('G1 X0 Y0 Z100 A90 F2', 'G1 X0 Y0 Z100 A450 F2', 'a whole turn away'),
            ('G1 X0 Y0 Z100 A90 F2', 'G1 X0 Y0 Z100.5 A90 F2', 'from the planned pose'),
            ('G93', None, 'F word gives the block'),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(ValueError, says):
                post_setups(
                    [(p, setup)],
                    lathe_or_mill(kin, rw, max_feed_mm_min=20000),
                    post=changed(RotaryGCodePost, swap(old, new)),
                )

    def test_a_drilling_cycle_on_a_turned_table(self):
        hole = (
            move(1, (0, 0, 20), (4, 6, 20)),
            Cycle('drill', (4.0, 6.0), -8.0, 2.0, 20.0, 200.0, 3),
            move(2, (4, 6, 20), (4, 6, 2)),
            move(3, (4, 6, 2), (4, 6, -8), 200, 'plunge'),
            move(4, (4, 6, -8), (4, 6, 20)),
        )
        done = post_setups(
            [(program('hole', FRONT, hole), RotarySetup(index_position_mm=(0, 0, 200)))],
            lathe_or_mill(trunnion(), words()),
        )
        tail = after(done.lines, 'G98')
        # (3 + 4, 34 + 6), Z -38 - 8, R -38 + 2.
        self.assertEqual(tail[1:3], ['G81 X7 Y40 Z-46 R-36 F200', 'G80'])


class Readings(unittest.TestCase):
    """Each control's own rule for a rotary word."""

    def turned(self, reading, now, word, direction=None):
        kin = one_axis()
        rw = RotaryWords(3, 0.02, reading, rapids='linear')
        decoder = RotaryGCodeDecoder(lathe_or_mill(kin, rw), program('x', WorkFrame(), ()))
        decoder.rot = [now]
        return decoder.turn_to(0, float(word), direction)

    def test_wrapped_signed_is_linuxcncs_own_rule(self):
        # interp_find.cc, unwrap_rotary: |word| + 360 floor(now / 360), one
        # turn more or less so that the sign is the way. A-90 from 0 turns
        # -270; "A-0" is negative; a word equal to the place does not move.
        for now, word, end in (
            (0, '-90', -270),
            (0, '90', 90),
            (350, '10', 370),
            (350, '-10', 10),
            (370, '-10', 370),
            (90, '-0', 0),
            (-10, '350', -10),
        ):
            with self.subTest(now=now, word=word):
                self.assertAlmostEqual(self.turned('wrapped_signed', now, word), end)
        with self.assertRaisesRegex(ValueError, 'outside a turn'):
            self.turned('wrapped_signed', 0, '360')

    def test_shortest_way_against_the_manuals_own_vector(self):
        # B-64484EN/03, p. 618, from A0: A-150 moves -150, A540 -30 more, A-620
        # -80 more.
        at = self.turned('shortest', 0, '-150')
        self.assertAlmostEqual(at, -150)
        at = self.turned('shortest', at, '540')
        self.assertAlmostEqual(at, -180)
        self.assertAlmostEqual(self.turned('shortest', at, '-620'), -260)
        with self.assertRaisesRegex(ValueError, 'half a turn'):
            self.turned('shortest', 0, '180')

    def test_directions_and_the_endless_scale(self):
        self.assertAlmostEqual(self.turned('modulo', 350, '10', 'ACP'), 370)
        self.assertAlmostEqual(self.turned('modulo', 350, '10', 'ACN'), 10)
        self.assertAlmostEqual(self.turned('linear', 350, '960'), 960)
        for reading, direction in (('modulo', None), ('linear', 'ACP'), ('modulo', 'DC')):
            with self.subTest(reading=reading, direction=direction), self.assertRaises(ValueError):
                self.turned(reading, 350, '10', direction)

    def test_what_is_written_is_read_back_the_same_way(self):
        kin = one_axis()
        for reading in ('linear', 'wrapped_signed', 'shortest', 'modulo'):
            rw = RotaryWords(3, 0.02, reading, rapids='linear')
            machine = lathe_or_mill(kin, rw)
            post = RotaryGCodePost(machine)
            decoder = RotaryGCodeDecoder(machine, program('x', WorkFrame(), ()))
            limit = min(post.longest_turn(0), 1000)
            for now in (-725.5, -360.0, -0.25, 0.0, 179.0, 360.0, 719.999):
                for by in (-0.99, -0.5, -0.001, 0.001, 0.5, 0.99):
                    target = post.grid_angle(now + by * limit)
                    word = post.rotary_word('A', target, now)
                    direction, text = None, word[1:]
                    if reading == 'modulo':
                        direction, text = re.fullmatch(r'A=(AC[PN])\((.+)\)', word).groups()
                    decoder.rot = [now]
                    with self.subTest(reading=reading, now=now, target=target, word=word):
                        self.assertAlmostEqual(decoder.turn_to(0, float(text), direction), target, places=6)


def tilted_blocks(kin, second=(30.0, 8.0, 2.0)):
    """Two feed moves of a turning tool with the tip on straight lines, their joints from the declared machine."""
    poses = (((10.0, 5.0, 0.0), (0.0, 0.0)), ((20.0, 5.0, 1.0), (10.0, 20.0)), (second, (12.0, 40.0)))
    out = []
    for id, ((a, ra), (b, rb), seconds) in enumerate(zip(poses, poses[1:], (2.0, 3.0)), 2):
        motion = Motion(
            id,
            'swarf',
            't1',
            Line(a, b),
            60 * math.dist(a, b) / seconds,
            'cut',
            AxisJoints(tuple(map(math.radians, ra)), tuple(map(math.radians, rb)), True),
        )
        out.append(PoseBlock(motion, ((kin.linear(a, ra, LENGTH), ra), (kin.linear(b, rb, LENGTH), rb)), seconds))
    return tuple(out)


CLEAR = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=(0, 0, 200), mode='tool_centre_point')


def haas_machine(kin, rw, **change):
    settings = {k: v for k, v in SETTINGS.items() if k not in ('planes', 'arcs', 'helices', 'mist')}
    for key in ('max_tool_number', 'max_length_register'):
        settings.pop(key)
    return haas.define_machine(
        'Trunnion mill',
        table(),
        kin,
        rw,
        traverse_feed_mm_min=3000,
        coordinate_system='fanuc',
        h_t_agreement=False,
        g92_shift_mm=(0, 0, 0),
        rotation_scaling=False,
        **{**settings, **change},
    )


def haas_words(kin, **change):
    values = dict(
        decimals=3,
        axis_tolerance_deg=0.02,
        modes=('joints', 'plane', 'tool_centre_point'),
        inverse_time_decimals=3,
        plane_function='G254',
        b_offset_is_zero=True,
    )
    return haas.rotary_words(kin, **{**values, **change})


TIP = dict(posture_control=False, deviation_mm=0.002, wkp=0, inz=1, trc=0, adx=0, high_speed_smooth=True)


def fanuc_machine(kin, **change):
    roll = change.pop('roll_over', tuple(j.wraps for j in kin.joints))
    values = dict(
        control='30i-B',
        decimals=3,
        axis_tolerance_deg=0.02,
        modes=('joints', 'plane', 'tool_centre_point'),
        linear_rapids=True,
        inverse_time_max=9999.999,
        inverse_time_decimals=3,
        tool_centre=TIP,
        plane=dict(cfw=0),
    )
    rw = fanuc.rotary_words(kin, roll_over=roll, **{**values, **change})
    return fanuc.define_machine('Trunnion mill', table(), kin, rw, **SETTINGS)


def siemens_machine(kin, compressor=None, work_offset=1, **change):
    if change.get('control') == '828D' and compressor is None:
        compressor = False
    values = dict(
        control='840D',
        decimals=3,
        axis_tolerance_deg=0.02,
        modes=('joints', 'plane', 'tool_centre_point'),
        inverse_time_max=99999.0,
        inverse_time_decimals=3,
        swivel=dict(record='', reference='A'),
        orientation=dict(law='joints', md21104=False, md21180=0, pole_limit_deg=0, oriaxesfr=True),
    )
    rw = siemens.rotary_words(kin, **{**values, **change})
    codes = {'off': 'M9', 'flood': 'M8'}
    given = dict(coolant_codes=codes, compressor=compressor, work_offset=work_offset, **SETTINGS)
    return siemens.define_machine('Swivel mill', table(), kin, rw, **given)


def centroid_machine(kin, **change):
    values = dict(
        decimals=3,
        axis_tolerance_deg=0.02,
        modes=('joints', 'tool_centre_point'),
        inverse_time='minutes',
        inverse_time_max=99999.0,
        inverse_time_decimals=3,
        smoothing_off=True,
        short_move_merging_off=True,
        twcs_off=True,
        words_turn_with_table=True,
    )
    rw = centroid.rotary_words(kin, **{**values, **change})
    settings = {k: v for k, v in SETTINGS.items() if k != 'tool_change_position_mode'}
    return centroid.define_machine('Trunnion mill', table(), kin, rw, traverse_feed_mm_min=3000, **settings)


HAAS = dict(post=haas.HaasRotaryPost, decoder=haas.HaasRotaryDecoder)
FANUC = dict(post=fanuc.FanucRotaryPost, decoder=fanuc.FanucRotaryDecoder)
SIEMENS = dict(post=siemens.Siemens840DRotaryPost, decoder=siemens.Siemens840DRotaryDecoder)
CENTROID = dict(post=centroid.CentroidRotaryPost, decoder=centroid.CentroidRotaryDecoder)


class Planes(unittest.TestCase):
    """The control's own plane functions, the words worked by hand."""

    setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=(0, 0, 200), mode='plane')

    def refused(self, machine, pair, old, new, says):
        with self.subTest(old=old, new=new), self.assertRaisesRegex(ValueError, says):
            post_setups(
                [(program('front', FRONT, cutting()), self.setup)],
                machine,
                post=changed(pair['post'], swap(old, new)),
                decoder=pair['decoder'],
            )

    def test_haas_g254_with_brakes(self):
        # The words are the part's point from the work offset in machine
        # directions at A 90: (x, z, -y), so the setup's origin (3, -12, 4) is
        # (3, 4, 12).
        kin = trunnion(codes=True)
        machine = haas_machine(kin, haas_words(kin))
        done = post_setups([(program('front', FRONT, cutting()), self.setup)], machine, **HAAS)
        self.assertEqual(
            after(done.lines, 'G53 G0 Z200.'),
            [
                'G53 G0 Z200.',
                'G53 G0 X0.',
                'G53 G0 Y0.',
                'M11',
                'M13',
                'G0 A90.',
                'G0 C0.',
                'M10',
                'M12',
                'G54',
                'T1',
                'M6',
                'M3 S5000',
                'G43 H1',
                'G254',
                'G1 X3. Y4. F3000.',
                'G0 Z32.',
                'G1 X3. Y4. Z14. F3000.',
                'G1 X3. Y4. Z9. F300.',
                'G1 X13. Y4. Z9. F600.',
                'G1 X13. Y4. Z32. F3000.',
                'G53 G0 Z200.',
                'G53 G0 X0.',
                'G53 G0 Y0.',
                'G255',
                'M5',
                'G49',
                'M30',
                '%',
            ],
        )
        for old, new, says in (
            ('G255', None, 'joints mode|plane mode'),
            ('G254', None, 'mode'),
            ('M11', None, 'brake'),
            ('G0 A90.', 'G0 A-90.', 'turns A to -90'),
            ('G0 A90.', 'G0 A270.', 'turns A to 270|travel'),
            ('G1 X3. Y4. Z9. F300.', 'G1 X3. Y4. Z-9. F300.', 'from the planned move'),
            ('G1 X13. Y4. Z9. F600.', 'G1 X13 Y4. Z9. F600.', 'decimal point'),
            ('G1 X13. Y4. Z9. F600.', 'G1 X13. Y4. Z9. F60.', 'feeds at 60'),
        ):
            self.refused(machine, HAAS, old, new, says)

    def test_haas_g268_states_the_plane(self):
        kin = trunnion()
        machine = haas_machine(kin, haas_words(kin, plane_function='G268', b_offset_is_zero=False))
        done = post_setups([(program('front', FRONT, cutting()), self.setup)], machine, **HAAS)
        # The setup is the part turned by 90 about X.
        tail = after(done.lines, 'G43 H1')
        self.assertEqual(tail[1], 'G268 X3. Y-12. Z4. I90. J0. K0. Q123')
        self.assertIn('G1 X10. Y0. Z-3. F600.', tail)
        self.assertIn('G269', tail)
        line = tail[1]
        self.refused(machine, HAAS, line, line.replace('I90.', 'I-90.'), 'square to')
        self.refused(machine, HAAS, line, line.replace('Y-12.', 'Y-13.'), 'ends at|from the planned')
        self.refused(machine, HAAS, 'G269', None, 'mode')
        # The same three angles turned in the other order are another plane.
        tilted = post_setups([(program('tilted', COMPOUND, cutting()), self.setup)], machine, **HAAS)
        line = next(v for v in tilted.lines if v.startswith('G268'))
        with self.assertRaisesRegex(ValueError, 'square to'):
            post_setups(
                [(program('tilted', COMPOUND, cutting()), self.setup)],
                machine,
                post=changed(haas.HaasRotaryPost, swap(line, line.replace('Q123', 'Q321'))),
                decoder=haas.HaasRotaryDecoder,
            )

    def test_fanuc_g68_2_and_g53_1(self):
        machine = fanuc_machine(trunnion())
        done = post_setups([(program('front', FRONT, cutting()), self.setup)], machine, **FANUC)
        # In the plane the words are the setup's own. The tool change left the
        # tip at (0, 0, 150) as displayed, which is (-3, -34, 188) here.
        self.assertEqual(
            after(done.lines, 'G53 G0 Z200.'),
            [
                'G53 G0 Z200.',
                'G53 G0 X0. Y0.',
                'G0 A90. C0.',
                'G54',
                'T1',
                'M6',
                'M3 S5000',
                'G68.2 P3 Q1 X3. Y-12. Z4. I1000. J0. K0.',
                'G68.2 P3 Q2 I0. J-1000. K0.',
                'G53.1',
                'G0 G43 H1 X0. Y0. Z188.',
                'G0 X0. Y0. Z20.',
                'G0 X0. Y0. Z2.',
                'G1 X0. Y0. Z-3. F300.',
                'G1 X10. Y0. Z-3. F600.',
                'G0 X10. Y0. Z20.',
                # The control point, 60 up the tool: nothing moves.
                'G0 G49 X10. Y0. Z80.',
                'G69',
                'M5',
                'M30',
                '%',
            ],
        )
        for old, new, says in (
            ('G69', None, 'plane mode'),
            ('G53.1', None, 'G53.1'),
            ('G0 A90. C0.', None, 'turns A to 0'),
            ('G0 G43 H1 X0. Y0. Z188.', 'G0 X0. Y0. Z188.', 'length|mode|ends at'),
            ('G0 G49 X10. Y0. Z80.', 'G49', 'moves the machine by the offset'),
            ('G68.2 P3 Q2 I0. J-1000. K0.', 'G68.2 P3 Q2 I0. J1000. K0.', 'would turn the tool'),
        ):
            self.refused(machine, FANUC, old, new, says)

    def test_siemens_cycle800(self):
        machine = siemens_machine(trunnion())
        done = post_setups([(program('front', FRONT, cutting()), self.setup)], machine, **SIEMENS)
        self.assertEqual(
            after(done.lines, 'G0 SUPA Z200 D0'),
            [
                'G0 SUPA Z200 D0',
                'G0 SUPA X0 Y0 D0',
                'G0 A=90 C=ACP(0)',
                'G54',
                'T1',
                'M6 D1',
                'M3 S5000',
                'CYCLE800(0,"",0,57,3,-12,4,90,0,0,0,0,0,-1,0,1)',
                'G0 X0 Y0 Z188',
                'G0 X0 Y0 Z20',
                'G0 X0 Y0 Z2',
                'G1 X0 Y0 Z-3 F300',
                'G1 X10 Y0 Z-3 F600',
                'G0 X10 Y0 Z20',
                'CYCLE800()',
                'M5',
                'D0',
                'M30',
            ],
        )
        swivel = done.lines[done.lines.index('M3 S5000') + 1]
        for old, new, says in (
            ('CYCLE800()', None, 'plane mode'),
            (swivel, swivel.replace(',90,', ',-90,'), 'would turn'),
            (swivel, swivel.replace('57', '27'), '_MODE 57'),
            ('G0 A=90 C=ACP(0)', 'G0 A90 C=ACP(0)', 'written with "="'),
        ):
            self.refused(machine, SIEMENS, old, new, says)

    def test_siemens_stored_offsets_and_block_compression(self):
        # Fundamentals 03/2013, pages 150-151 and 330-331: the 5th stored
        # offset is G58 on 828D and G505 on 840D sl, where G58 replaces part of
        # the programmable offset. Page 458: COMPOF is an option on 828D.
        def posted(machine):
            p = program('front', FRONT, cutting())
            p = replace(p, events=(WorkOffset(5), *p.events[1:]))
            setup = replace(self.setup, mode='joints')
            return post_setups([(p, setup)], machine, **SIEMENS).lines

        kin = trunnion()
        for control, compressor, word in (('840D', None, 'G505'), ('828D', True, 'G58'), ('828D', False, 'G58')):
            with self.subTest(control=control, compressor=compressor):
                made = siemens_machine(
                    kin,
                    control=control,
                    compressor=compressor,
                    work_offset=5,
                    modes=('joints',),
                    swivel=None,
                    orientation=None,
                )
                lines = posted(made)
                self.assertEqual([line for line in lines if re.match(r'G5(4|8|05)', line)], [word])
                self.assertEqual('COMPOF' in lines, compressor is not False)
                self.assertIn('RTLION', lines)
        rw = siemens.rotary_words(
            kin,
            control='828D',
            decimals=3,
            axis_tolerance_deg=0.02,
            modes=('joints',),
            inverse_time_max=99999.0,
            inverse_time_decimals=3,
        )
        with self.assertRaisesRegex(ValueError, 'declare compressor'):
            siemens.define_machine('mill', table(), kin, rw, coolant_codes={'off': 'M9', 'flood': 'M8'}, **SETTINGS)

    def test_the_orders_of_turning_differ_between_controls(self):
        # docs/multi-axis-controllers.md, section 7: Siemens 57 turns about
        # moving axes, Haas Q123 about the fixed ones.
        a, b, c = math.radians(10), math.radians(20), math.radians(30)
        x, _, z = siemens._swivel_columns(a, b, c)
        # Rx(10) Ry(20) Rz(30) on the unit vectors, multiplied out.
        self.assertAlmostEqual(x[0], cos(20) * cos(30))
        self.assertAlmostEqual(x[1], sin(10) * sin(20) * cos(30) + cos(10) * sin(30))
        self.assertAlmostEqual(z[0], sin(20))
        self.assertAlmostEqual(z[1], -sin(10) * cos(20))
        for angles in ((10, 20, 30), (-170, -80, 95), (90, 0, 0), (25, 90, 0)):
            turned = siemens._swivel_columns(*map(math.radians, angles))
            again = siemens._swivel_columns(*siemens._swivel_angles(turned))
            for p, q in zip(turned, again):
                for u, v in zip(p, q):
                    self.assertAlmostEqual(u, v)


class NamedAtTheStart(unittest.TestCase):
    """The table is named before the tool first comes down though it stands there: the last run may have left it turned."""

    def controls(self):
        kin = trunnion()
        yield 'linuxcnc', lathe_or_mill(kin, words()), {}, (('G0 A0 C0', ['to', 'to']),)
        wrapped = lathe_or_mill(kin, words(wrapped=(False, True)))
        yield 'linuxcnc, C wrapped', wrapped, {}, (('G0 A0 C0', ['to', 'up']),)
        apart = (['to', None], [None, 'to'])
        yield 'haas', haas_machine(kin, haas_words(kin)), HAAS, tuple(zip(('G0 A0.', 'G0 C0.'), apart))
        yield 'centroid', centroid_machine(kin), CENTROID, tuple(zip(('G0 A0', 'G0 C0'), apart))
        yield 'fanuc', fanuc_machine(kin), FANUC, (('G0 A0. C0.', ['to', 'shortest']),)
        endless = fanuc_machine(kin, roll_over=(False, False))
        yield 'fanuc, no roll-over', endless, FANUC, (('G0 A0. C0.', ['to', 'to']),)
        for control in ('840D', '828D'):
            machine = siemens_machine(kin, control=control)
            yield control, machine, SIEMENS, (('G0 A=0 C=ACP(0)', ['to', 'up']),)

    def test_every_control_names_the_axes_and_reads_which_way_they_turn(self):
        setup = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=(0, 0, 200))
        header = program('top', WorkFrame(), cutting())
        for name, machine, pair, want in self.controls():
            with self.subTest(name):
                done = post_setups([(header, setup)], machine, **pair)
                before = done.lines[: next(i for i, v in enumerate(done.lines) if 'M6' in v.split())]
                self.assertEqual([v for v in before if re.match(r'G0 [AC]', v)], [line for line, _ in want])
                self.assertFalse([v for v in done.report['premises'] if 'does not turn' in v])
                checked = [c for part in done.chunks for chunk in part for c in chunk.data['checked']]
                named = [c for c in checked if 'rotary_ways' in c]
                self.assertEqual([c['rotary_ways'] for c in named], [ways for _, ways in want])
                # Nothing moves on the first run: the block says where the joints are.
                for c in named:
                    move = dict(linear_mm=[None] * 3, rotary_rad=[0, 0], independent=False)
                    self.assertEqual((c['motion'], c['axis_move']), (None, move))
                # Left out, it is missed.
                for line, _ in want:
                    post = changed(pair.get('post', RotaryGCodePost), swap(line, None))
                    with self.assertRaisesRegex(ValueError, 'names no angle for'):
                        post_setups([(header, setup)], machine, **{**pair, 'post': post})

    def test_with_no_place_for_it_the_program_says_what_it_rests_on(self):
        lean = (
            move(1, (0, 0, 20), (0, 0, 2)),
            Motion(2, 'face', 't1', Line((0, 0, 2), (10, 0, 2)), 600, 'cut', AxisTurn((0, 0, 1), (1, 0, 0), 0.2)),
        )
        header = program('top', WorkFrame(), lean)
        start = RotarySetup(start_rotary_deg=(0, 0))
        machine = lathe_or_mill(trunnion(), words())

        def said(setup, machine=machine):
            done = post_setups([(header, setup)], machine)
            return done.lines, [v for v in done.report['premises'] if 'does not turn' in v]

        lines, premises = said(start)
        self.assertEqual(len(premises), 1)
        self.assertIn('must stand at', premises[0])
        self.assertIn('give the first setup its index_position_mm', premises[0])
        lines, premises = said(replace(start, index_position_mm=(0, 0, 200)))
        self.assertEqual((premises, lines.index('G0 A0 C0') < lines.index('M6')), ([], True))
        # The travel of the machine says how high it goes, X and Y staying.
        high = replace(machine, gauge_travel_mm=((-200, -200, -200), (200, 200, 250)))
        lines, premises = said(start, high)
        self.assertEqual((premises, lines[lines.index('G0 A0 C0') - 1]), ([], 'G53 G0 Z250'))
        # Told not to.
        lines, premises = said(replace(start, index_position_mm=(0, 0, 200), opening='none'))
        self.assertEqual(len(premises), 1)
        self.assertNotIn('G0 A0 C0', lines)


class ToolCentrePoint(unittest.TestCase):
    """Each control's tool centre point mode: the words are the part's own coordinates, the angles the joints'."""

    def posted(self, machine, pair, **options):
        kin = machine.kinematics
        first = move(1, (10, 5, 30), (10, 5, 0), op='swarf')
        p = program('swarf', WorkFrame(), (first, *tilted_blocks(kin)), start=(10, 5, 30))
        return post_setups([(p, CLEAR)], machine, **{**pair, **options})

    def check(self, done, joints=((10, 20), (12, 40)), law=True):
        cut = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut']
        self.assertEqual(len(cut), 2)
        for e, tip, (a, c) in zip(cut, ((20, 5, 1), (30, 8, 2)), joints):
            for got, want in zip(e.curve.end, tip):
                self.assertAlmostEqual(got, want, places=6)
            self.assertIsInstance(e.axis, AxisJoints)
            self.assertEqual(e.axis.tip_line, law)
            # The decoded angles point the tool where the hand-worked axis
            # says.
            found = [math.degrees(v) for v in e.axis.to_rad]
            for got, want in zip(trunnion_axis(*found), trunnion_axis(a, c)):
                self.assertAlmostEqual(got, want, places=9)
        self.assertLess(done.report['max_tip_deviation_mm'], 0.01)

    def test_linuxcnc_through_the_declared_switch(self):
        rw = words(tool_centre_words=('M428', 'M429'), tool_length_wired=True)
        machine = lathe_or_mill(trunnion(), rw)
        done = self.posted(machine, {})
        lines = after(done.lines, 'M428')
        self.assertEqual(lines[:3], ['M428', 'G54', 'G43 H1'])
        self.assertIn('G1 X20 Y5 Z1 A10 C20 F30', lines)
        self.assertIn('G1 X30 Y8 Z2 A12 C40 F20', lines)
        # Back to zero with the mode on, then the identity kinematics.
        off = lines.index('M429')
        self.assertEqual(numbers(lines[off - 1])['A'], 0)
        self.assertEqual(numbers(lines[off - 1])['C'], 0)
        self.assertEqual(lines[off:], ['M429', 'G54', 'G94', 'M5', 'G49', 'M2'])
        self.check(done)
        for old, new, says in (
            ('M429', None, 'mode'),
            ('G1 X20 Y5 Z1 A10 C20 F30', 'G1 X20 Y5 Z1 A10 C-20 F30', 'turns C to -20'),
            ('G1 X20 Y5 Z1 A10 C20 F30', 'G1 X20 Y5 Z1 A10 C380 F30', 'a whole turn away'),
            ('G1 X20 Y5 Z1 A10 C20 F30', 'G1 X20 Y5 Z1 A10 C20 F33', 'F word'),
            ('G1 X20 Y5 Z1 A10 C20 F30', 'G1 X20 Y-5 Z1 A10 C20 F30', 'planned pose'),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(ValueError, says):
                self.posted(machine, {}, post=changed(RotaryGCodePost, swap(old, new)))

    def test_haas_g234(self):
        kin = trunnion()
        machine = haas_machine(kin, haas_words(kin))
        done = self.posted(machine, HAAS)
        self.assertIn('G234 H1', done.lines)
        self.assertIn('G1 X20. Y5. Z1. A10. C20. F30.', done.lines)
        self.check(done)
        for old, new, says in (
            ('G234 H1', 'G234', 'needs its H'),
            ('G49', 'G43 H1', 'cancels G234|G49'),
            ('G1 X20. Y5. Z1. A10. C20. F30.', 'G0 X20. Y5. Z1. A10. C20.', 'own rate'),
        ):
            # The first G49 is the header's: the one that leaves the mode is
            # the second.
            edit = swap(old, new) if old != 'G49' else second(old, new)
            with self.subTest(old=old), self.assertRaisesRegex(ValueError, says):
                self.posted(machine, HAAS, post=changed(haas.HaasRotaryPost, edit))

    def test_fanuc_g43_4(self):
        machine = fanuc_machine(trunnion())
        done = self.posted(machine, FANUC)
        start = next(v for v in done.lines if 'G43.4' in v)
        self.assertTrue(start.startswith('G0 G43.4 H1 P0 L0 X10. Y5. '), start)
        self.assertIn('G1 X20. Y5. Z1. A10. C20. F30.', done.lines)
        self.check(done)
        # The tip may leave its line by parameter 19752: counted.
        self.assertGreaterEqual(done.report['max_tip_deviation_mm'], 0.002)
        for old, new, says in (
            (start, start.replace(' P0', ''), 'without P0 or P1'),
            (start, start.replace(' L0', ''), 'needs L0'),
            (start, start.replace(' P0', ' P1'), 'posture control option'),
            (start, start.replace(' H1', ''), 'needs H'),
            # 220 is 200 on from C20, so the control goes 160 back.
            ('G1 X20. Y5. Z1. A10. C20. F30.', 'G1 X20. Y5. Z1. A10. C220. F30.', 'turns C to -140'),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(ValueError, says):
                self.posted(machine, FANUC, post=changed(fanuc.FanucRotaryPost, swap(old, new)))

    def test_fanuc_words_that_do_not_turn_with_the_table(self):
        # WKP = 1: X Y Z are the tip on the machine from the work offset.
        machine = fanuc_machine(trunnion(), tool_centre={**TIP, 'wkp': 1})
        done = self.posted(machine, FANUC)
        line = next(v for v in done.lines if v.endswith('A10. C20. F30.'))
        got = numbers(line)
        for w, v in zip('XYZ', trunnion_place((20, 5, 1), 10, 20)):
            self.assertAlmostEqual(got[w], v, delta=0.0006)
        cut = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut']
        for got, want in zip(cut[0].curve.end, (20, 5, 1)):
            self.assertAlmostEqual(got, want, delta=0.002)

    def test_what_fanuc_settings_rule_out(self):
        head = camlib.Kinematics(
            (
                camlib.RotaryJoint('C', 'head', (0, 0, 1), (0, 0, 0), 6000, wraps=True),
                camlib.RotaryJoint('B', 'head', (0, 1, 0), (0, 0, 250), 3000, travel_deg=(-110, 110)),
            ),
            gauge_mm=(0, 0, 380),
        )
        for kin, change, says in (
            (head, {}, 'TIT'),
            (trunnion(), dict(control='0i-F'), 'no G43.4'),
            (trunnion(), dict(tool_centre={**TIP, 'deviation_mm': None}), '19752'),
            (trunnion(), dict(tool_centre={**TIP, 'adx': 1}), 'ADX'),
            (trunnion(), dict(tool_centre={k: v for k, v in TIP.items() if k != 'wkp'}), 'wkp'),
        ):
            with self.subTest(says), self.assertRaisesRegex(ValueError, says):
                fanuc_machine(kin, **change)
        fanuc_machine(head, tool_centre={**TIP, 'tit': 0})

    def test_siemens_traori(self):
        machine = siemens_machine(trunnion())
        done = self.posted(machine, SIEMENS)
        lines = after(done.lines, 'TRAORI')
        self.assertEqual(lines[:4], ['TRAORI', 'G54', 'ORIMKS', 'ORIAXESFR'])
        self.assertIn('G1 X20 Y5 Z1 A=10 C=ACP(20) F30', lines)
        self.assertEqual(after(lines, 'TRAFOOF')[:2], ['TRAFOOF', 'G54'])
        self.check(done)
        for old, new, says in (
            ('G1 X20 Y5 Z1 A=10 C=ACP(20) F30', 'G1 X20 Y5 Z1 A=10 C=ACN(20) F30', 'whole turn away'),
            ('G1 X20 Y5 Z1 A=10 C=ACP(20) F30', 'G1 X20 Y5 Z1 A=10 C=DC(20) F30', 'write ACP or ACN'),
            ('ORIMKS', 'ORIWKS', 'machine data'),
            ('TRAFOOF', None, 'mode'),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(ValueError, says):
                self.posted(machine, SIEMENS, post=changed(siemens.Siemens840DRotaryPost, swap(old, new)))
        # The work offset is gone after TRAORI until it is written again.
        with self.assertRaisesRegex(ValueError, 'no work offset'):
            self.posted(machine, SIEMENS, post=changed(siemens.Siemens840DRotaryPost, second('G54', 'ORIMKS')))
        # Two tables and the three axes that follow the tip are five.
        with self.assertRaisesRegex(ValueError, 'interpolates 4 together'):
            self.posted(siemens_machine(trunnion(), control='828D'), SIEMENS)

    def test_siemens_great_circle(self):
        great = dict(law='great_circle', md21104=True, md21180=0, pole_limit_deg=0, oriaxesfr=True)
        machine = siemens_machine(trunnion(), orientation=great)
        kin = machine.kinematics
        # From A 20 to A 40 at C 90 the tool turns in one plane, about +Y: the
        # tilt joint alone, so the great circle and the joints are one path.
        a, b = trunnion_axis(20, 90), trunnion_axis(40, 90)
        turn = AxisTurn(a, (0.0, 1.0, 0.0), math.radians(20))
        ends = (((0.0, 0.0, 5.0), (20.0, 90.0)), ((8.0, 0.0, 5.0), (40.0, 90.0)))
        joints = tuple((kin.linear(p, r, LENGTH), r) for p, r in ends)
        block = PoseBlock(Motion(1, 'edge', 't1', Line(ends[0][0], ends[1][0]), 240, 'cut', turn), joints, 2.0)
        for got, want in zip((math.sin(math.radians(40)), 0, math.cos(math.radians(40))), b):
            self.assertAlmostEqual(got, want)
        p = program('edge', WorkFrame(), (block,), start=(0, 0, 5))
        setup = replace(CLEAR, rotary_deg=(20, 90))
        done = post_setups([(p, setup)], machine, **SIEMENS)
        self.assertEqual(after(done.lines, 'TRAORI')[2:4], ['ORIWKS', 'ORIVECT'])
        cut = next(e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut')
        self.assertIsInstance(cut.axis, AxisTurn)
        self.assertAlmostEqual(cut.axis.angle_rad, math.radians(20))
        with self.assertRaisesRegex(ValueError, 'MD21104'):
            siemens_machine(trunnion(), orientation={**great, 'md21104': False})
        with self.assertRaisesRegex(ValueError, '828D'):
            siemens_machine(trunnion(), orientation=great, control='828D')

    def test_centroid_g43_4(self):
        machine = centroid_machine(trunnion())
        done = self.posted(machine, CENTROID)
        self.assertIn('G43.4 H1', done.lines)
        self.assertIn('G1 X20 Y5 Z1 A10 C20 F30', done.lines)
        self.check(done)
        # An indexed setup in explicit positions, the retract a G53 of its own.
        index = RotarySetup(start_rotary_deg=(0, 0), index_position_mm=(0, 0, 200))
        front = post_setups([(program('front', FRONT, cutting()), index)], machine, **CENTROID)
        self.assertEqual(after(front.lines, 'G53 Z200')[:4], ['G53 Z200', 'G53 X0', 'G53 Y0', 'G0 A90'])
        self.assertEqual(after(front.lines, 'G0 A90')[1], 'G0 C0')
        self.assertIn('G1 X13 Y34 Z-41 F600', front.lines)
        with self.assertRaisesRegex(ValueError, 'does not say whether'):
            centroid_machine(trunnion(), words_turn_with_table=None)
        with self.assertRaisesRegex(ValueError, 'mode'):
            self.posted(machine, CENTROID, post=changed(centroid.CentroidRotaryPost, second('G49', None)))

    def test_the_rounding_of_a_rotary_word_is_held_to_the_tolerance(self):
        # At 0.1 degree a point 100 mm from the axis moves up to 0.087 mm.
        rw = words(wrapped=(False,), decimals=1, axis_tolerance_deg=0.06)
        kin = one_axis()
        end = (0.0, -100 * sin(30.04), 100 * cos(30.04))
        motion = Motion(
            2,
            'ring',
            't1',
            Line((0.0, 0.0, 100.0), end),
            1000,
            'cut',
            AxisJoints((0.0, 0.0), (math.radians(30.04), 0.0), False),
        )
        seconds = 60 * math.dist((0, 0, 100), end) / 1000
        block = PoseBlock(motion, (((0.0, 0.0, 160.0), (0.0,)), ((0.0, 0.0, 160.0), (30.04,))), seconds)
        p = program('ring', WorkFrame(), (move(1, (0, 0, 120), (0, 0, 100), op='ring'), block), start=(0, 0, 120))
        with self.assertRaisesRegex(ValueError, r'A word is rounded to 1 decimals.*100\.0 mm from that axis'):
            post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], lathe_or_mill(kin, rw))

    def short_blocks(self, kin, turn):
        """Eight blocks of 0.137 mm at 900 mm/min, off the words' grid but for the first point: each end is rounded by
        up to 0.0004 mm an axis, which is 0.4 % of the way and 4 mm/min. ``turn``: the angles at the k-th point."""
        out = []
        for k in range(8):
            a, b = ((10 + 0.0973 * i, 5 + 0.0964 * i, 0.0) for i in (k, k + 1))
            ra, rb = turn(k), turn(k + 1)
            axis = AxisJoints(tuple(map(math.radians, ra)), tuple(map(math.radians, rb)), True)
            joints = ((kin.linear(a, ra, LENGTH), ra), (kin.linear(b, rb, LENGTH), rb))
            out.append(PoseBlock(Motion(k + 2, 'swarf', 't1', Line(a, b), 900, 'cut', axis), joints, SHORT))
        return tuple(out)

    def test_a_block_that_turns_nothing_is_fed_at_its_feed(self):
        machine = lathe_or_mill(trunnion(), words(tool_centre_words=('M428', 'M429'), tool_length_wired=True))
        blocks = self.short_blocks(machine.kinematics, lambda k: (10.0, 20.0))
        p = program('swarf', WorkFrame(), blocks, start=(10, 5, 0))
        done = post_setups([(p, CLEAR)], machine)
        cuts = [line for line in done.lines if line.startswith('G1 ') and not re.search('[AC]', line)]
        self.assertEqual([numbers(line)['F'] for line in cuts], [900] * 8)
        # The third point, (10.2919, 5.2892), on three decimals.
        self.assertEqual(cuts[2], 'G1 X10.292 Y5.289 Z0 F900')
        # F is written on three decimals: 0.01 off is not its rounding.
        with self.assertRaisesRegex(ValueError, 'F word gives the block'):
            post_setups([(p, CLEAR)], machine, post=changed(RotaryGCodePost, lambda v: v.replace(' F900', ' F900.01')))

    def test_a_block_that_turns_takes_its_time_whatever_its_words_round_to(self):
        # Feed per minute on a turning tool, without G93: F is worked out from the way between the written points, in
        # the part's axes and, with WKP = 1, in the machine's.
        for wkp in (0, 1):
            with self.subTest(wkp=wkp):
                machine = fanuc_machine(
                    trunnion(), inverse_time_max=None, inverse_time_decimals=None, tool_centre={**TIP, 'wkp': wkp}
                )
                blocks = self.short_blocks(machine.kinematics, lambda k: (0.05 * k, 0.1 * k))
                first = move(1, (10, 5, 30), (10, 5, 0), op='swarf')
                p = program('swarf', WorkFrame(), (first, *blocks), start=(10, 5, 30))
                done = post_setups([(p, CLEAR)], machine, **FANUC)
                self.assertNotIn('G93', done.lines)
                read = [b for b in done.setups[0]['blocks'] if b.motion is not None and b.motion.kind == 'cut']
                self.assertEqual(len(read), 8)
                for b in read:
                    # F's own rounding, 0.0005 in 900, and nothing else.
                    self.assertAlmostEqual(b.seconds / SHORT, 1, delta=6e-7)

    def test_a_block_shorter_than_an_inverse_time_can_say_runs_slower(self):
        # F9999.999 is 0.006 s. A block of 0.004 s between two that lead elsewhere can't join them (#835): it takes the
        # 0.006, at two thirds of the feed.
        machine = fanuc_machine(trunnion())
        kin = machine.kinematics
        poses = (
            ((10.0, 5.0, 0.0), (0.0, 0.0)),
            ((20.0, 5.0, 1.0), (10.0, 20.0)),
            ((20.0, 5.1, 1.0), (10.2, 20.1)),
            ((20.0, 5.1, 11.0), (30.0, 8.0)),
        )
        blocks = []
        for id, ((a, ra), (b, rb), seconds) in enumerate(zip(poses, poses[1:], (2.0, 0.004, 3.0)), 2):
            law = AxisJoints(tuple(map(math.radians, ra)), tuple(map(math.radians, rb)), True)
            motion = Motion(id, 'swarf', 't1', Line(a, b), 60 * math.dist(a, b) / seconds, 'cut', law)
            joints = ((kin.linear(a, ra, LENGTH), ra), (kin.linear(b, rb, LENGTH), rb))
            blocks.append(PoseBlock(motion, joints, seconds))
        first = move(1, (10, 5, 30), (10, 5, 0), op='swarf')
        done = post_setups(
            [(program('swarf', WorkFrame(), (first, *blocks), start=(10, 5, 30)), CLEAR)], machine, **FANUC
        )
        read = [b for b in done.setups[0]['blocks'] if b.motion is not None and b.motion.kind == 'cut']
        self.assertEqual(sum('F9999.999' in line for line in done.lines), 1)
        for b, seconds in zip(read[-3:], (2.0, 0.006, 3.0)):
            self.assertAlmostEqual(b.seconds, seconds, delta=1e-3 * seconds)
        self.assertAlmostEqual(done.report['lowest_feed_ratio'], 2 / 3, places=6)

    def test_a_joint_at_its_greatest_rate_has_the_time_its_words_ask(self):
        # A turns 0.5006 degrees at its 9000 a minute; the word is A0.501, for which that is 0.00334 s: F 60 / 0.00334
        # = 17964.07185, rounded down.
        kin, turn = one_axis(), 0.5006
        end = (0.0, -20 * sin(turn), 20 * cos(turn))
        seconds = 60 * turn / 9000
        motion = Motion(
            2,
            'ring',
            't1',
            Line((0.0, 0.0, 20.0), end),
            60 * math.dist((0, 0, 20), end) / seconds,
            'cut',
            AxisJoints((0.0, 0.0), (math.radians(turn), 0.0), False),
        )
        p = program(
            'ring',
            WorkFrame(),
            (
                move(1, (0, 0, 40), (0, 0, 20), op='ring'),
                PoseBlock(motion, (((0.0, 0.0, 80.0), (0.0,)), ((0.0, 0.0, 80.0), (turn,))), seconds),
            ),
            start=(0, 0, 40),
        )
        machine = lathe_or_mill(kin, words(wrapped=(False,)))
        done = post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)
        self.assertIn('G1 X0 Y0 Z20 A0.501 F17964.0718', done.lines)

    def along_the_axis(self, feed, turn=5.0, end=(10.0006, 0.0, 0.0)):
        """A cut along the table's own axis, where turning leaves the tip: 10.0006 mm, written X10.001."""
        rad = (math.radians(turn), 0.0)
        motion = Motion(2, 'ring', 't1', Line((0.0, 0.0, 0.0), end), feed, 'cut', AxisJoints((0.0, 0.0), rad, False))
        joints = (((0.0, 0.0, 60.0), (0.0,)), ((end[0], end[1], 60.0), (turn,)))
        block = PoseBlock(motion, joints, 60 * math.hypot(*end) / feed)
        return program('ring', WorkFrame(), (move(1, (0, 0, 40), (0, 0, 0), op='ring'), block), start=(0, 0, 40))

    def test_a_block_at_a_highest_feed_has_the_time_its_words_ask(self):
        # Inverse time for the 10.001 mm that are written, rounded down: 10000 / 10.001 = 999.90001 at the machine's
        # highest feed, 6000 / 10.001 = 599.94001 at machine X's own. For the planned 10.0006 mm it would be F999.94
        # and F599.964, at which the 10.001 mm are run at 10000.4 and 6000.24 mm/min.
        kin, rw, setup = one_axis(), words(wrapped=(False,)), RotarySetup(start_rotary_deg=(0,))
        for feed, limits, word, says in (
            (10000, {}, 'F999.9', "machine's maximum is 10000"),
            (6000, dict(max_axis_feed_mm_min=(6000, 7000, 8000)), 'F599.94', 'moves machine X at .* it reaches 6000'),
        ):
            with self.subTest(feed=feed):
                machine = lathe_or_mill(kin, rw, **limits)
                done = post_setups([(self.along_the_axis(feed), setup)], machine)
                self.assertIn(f'G1 X10.001 Y0 Z0 A5 {word}', done.lines)
                # A plan that is itself too fast is not slowed down.
                with self.assertRaisesRegex(ValueError, says):
                    post_setups([(self.along_the_axis(feed * 1.01), setup)], machine)

    def test_a_block_that_turns_nothing_keeps_an_axis_to_its_speed(self):
        # X at its 600 mm/min, over 0.1006 mm of X and 0.1004 of Y: 847.685 along the way. Written X0.101 Y0.1, X has
        # more of the way, and would run at 602.38; the way is fed at 600 hypot(0.101, 0.1) / 0.101 = 844.33795, and
        # F844.338 would be over it.
        way = math.hypot(0.1006, 0.1004)
        p = self.along_the_axis(600 * way / 0.1006, turn=0.0, end=(0.1006, 0.1004, 0.0))
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)), max_axis_feed_mm_min=(600, 700, 800))
        done = post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)
        self.assertIn('G1 X0.101 Y0.1 Z0 F844.337', done.lines)

    def test_f_per_minute_is_a_step_lower_where_the_nearest_is_over_a_limit(self):
        # Without G93 this control's F is the root of the millimetres and the degrees: 10 mm at the machine's highest
        # feed of 1000 with 5 degrees is 1000 hypot(10, 5) / 10 = 1118.03399. F1118.034 would feed at 1000.00001.
        machine = fanuc_machine(one_axis(), modes=('joints',), inverse_time_max=None, inverse_time_decimals=None)
        root = replace(machine, max_feed_mm_min=1000)
        # X at its 30 mm/min over 3 mm of X and 1 of Y, on words that say it exactly: 10 sqrt(10) = 31.62278 along the
        # way. At F31.623 X would run at 30.0002.
        slow = lathe_or_mill(one_axis(), words(wrapped=(False,)), max_axis_feed_mm_min=(30, 700, 800))
        setup = RotarySetup(start_rotary_deg=(0,))
        for machine, pair, p, block, near, lower, says in (
            (
                *(root, FANUC, self.along_the_axis(1000, end=(10.0, 0.0, 0.0)), 'G1 X10. Y0. Z0. A5. F'),
                *('1118.034', '1118.032', "machine's maximum is 1000"),
            ),
            (
                *(slow, {}, self.along_the_axis(10 * math.sqrt(10), turn=0.0, end=(3.0, 1.0, 0.0)), 'G1 X3 Y1 Z0 F'),
                *('31.623', '31.621', 'moves machine X at .* it reaches 30'),
            ),
        ):
            with self.subTest(block=block):
                done = post_setups([(p, setup)], machine, **pair)
                written = f'{block}{float(near) - 0.001:.3f}'
                self.assertIn(written, done.lines)
                # The step up is over the limit, and one more step down is no rounding.
                post = pair.get('post', RotaryGCodePost)
                for word, why in ((near, says), (lower, 'F word gives the block')):
                    with self.assertRaisesRegex(ValueError, why):
                        edited = changed(post, swap(written, block + word))
                        post_setups([(p, setup)], machine, **{**pair, 'post': edited})

    def test_a_fixed_axis_move_keeps_the_limits_its_plan_keeps(self):
        # The same two lines of the blocks above, as moves of a tool that never turns.
        way = math.hypot(0.1006, 0.1004)
        for limit, end, feed, word in (
            (600, (0.1006, 0.1004, 20), 600 * way / 0.1006, 'G1 X0.101 Y0.1 Z20 F844.337'),
            (30, (3, 1, 20), 10 * math.sqrt(10), 'G1 X3 Y1 Z20 F31.622'),
        ):
            with self.subTest(limit=limit):
                machine = lathe_or_mill(
                    one_axis(), words(wrapped=(False,)), max_axis_feed_mm_min=(limit, limit + 100, limit + 200)
                )

                def posted(feed, machine=machine, end=end):
                    moves = (move(1, (0, 0, 40), (0, 0, 20)), move(2, (0, 0, 20), end, feed, 'cut'))
                    p = program('line', WorkFrame(), moves, start=(0, 0, 40))
                    return post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)

                self.assertIn(word, posted(feed).lines)
                with self.assertRaisesRegex(ValueError, f'moves machine X at .* it reaches {limit}'):
                    posted(1.01 * feed)

    def test_a_short_arc_at_an_axis_limit_in_g17_and_g18(self):
        # Radius 0.5 round (0.3, -0.4) from the start: (-0.3, 0.4) from the centre to (-0.14136, 0.4796). X's part of
        # the speed is the other way's distance over the radius, at most 0.4796 / 0.5 = 0.9592: X at its 960 mm/min is
        # 960 / 0.9592 = 1000.834 along the arc. On two decimals the end is (0.16, 0.08), (-0.14, 0.48) from the centre:
        # 0.96, at which 1000.83 would run X at 960.8. The written arc is fed at 960 / 0.96 = 1000.
        other = 0.4796
        along = -math.sqrt(0.25 - other**2)
        turn = math.atan2(0.4, -0.3) - math.atan2(other, along)
        level = Arc((0, 0, 20), (0.3 + along, other - 0.4, 20), (0.3, -0.4, 20), -turn, 'xy')
        upright = Arc((0, 0, 20), (0.3 + along, 0, 19.6 + other), (0.3, 0, 19.6), turn, 'xz')
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)), decimals=2, max_axis_feed_mm_min=(960, 5000, 5000))
        for curve, plane, line in (
            (level, 'G17', dict(G=2, X=0.16, Y=0.08, I=0.3, J=-0.4)),
            (upright, 'G18', dict(G=3, X=0.16, Z=20.08, I=0.3, K=-0.4)),
        ):
            with self.subTest(plane=plane):

                def posted(feed, curve=curve):
                    moves = (move(1, (0, 0, 40), (0, 0, 20)), Motion(2, 'face', 't1', curve, feed, 'cut'))
                    p = program('arc', WorkFrame(), moves, start=(0, 0, 40))
                    return post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)

                lines = posted(960 / 0.9592).lines
                arcs = [k for k, v in enumerate(lines) if v.startswith(('G2 ', 'G3 '))]
                self.assertEqual([numbers(lines[k]) for k in arcs], [dict(line, F=1000)])
                planes = [v for v in lines[: arcs[0]] if v in ('G17', 'G18', 'G19')]
                self.assertEqual(planes[-1], plane)
                with self.assertRaisesRegex(ValueError, 'moves machine X at .* it reaches 960'):
                    posted(1.01 * 960 / 0.9592)

    def test_how_far_a_written_arc_is_from_its_plan(self):
        """The bound holds everywhere along two arcs, and it is close to what they are off by (#831)."""
        rng = random.Random(831)

        def point(c, s):
            (x, y), a = (c.start[i] - c.center[i] for i in (0, 1)), s * c.sweep_rad
            return (
                c.center[0] + x * math.cos(a) - y * math.sin(a),
                c.center[1] + x * math.sin(a) + y * math.cos(a),
                c.start[2] + s * (c.end[2] - c.start[2]),
            )

        for _ in range(3000):
            r, first = 10 ** rng.uniform(-1, 3), rng.uniform(0, math.tau)
            sweep = rng.choice((-1, 1)) * 10 ** rng.uniform(-3, math.log10(math.tau))
            rise = rng.choice((0.0, 0.0, rng.uniform(-2, 2)))
            center = (rng.uniform(-50, 50), rng.uniform(-50, 50), 1.0)

            def on(a):
                return center[0] + r * math.cos(a), center[1] + r * math.sin(a)

            kind = Helix if rise else Arc
            plan = kind((*on(first), 1.0), (*on(first + sweep), 1.0 + rise), center, sweep)
            step = rng.choice((0.0005, 0.005))

            def off(c):
                return tuple(v + rng.uniform(-step, step) for v in c[:2])

            read = kind((*off(plan.start), 1.0), (0, 0, 1.0 + rise), (*off(center), 1.0), sweep)
            turn = [math.atan2(p[1] - read.center[1], p[0] - read.center[0]) for p in (read.start, off(plan.end))]
            swept = (turn[1] - turn[0]) % math.tau if sweep > 0 else -((turn[0] - turn[1]) % math.tau)
            if abs(swept - sweep) > 1:
                continue  # A whole circle and next to nothing are told apart by the words, not here.
            read = replace(read, sweep_rad=swept)
            read = replace(read, end=point(read, 1.0))
            a, b = sorted((rng.random(), rng.random())) if rng.random() < 0.3 else (0.0, 1.0)
            if (a, b) != (0.0, 1.0):
                # The part a to b of the plan, read as a whole block.
                read = replace(read, start=point(read, a), end=point(read, b), sweep_rad=swept * (b - a))
            most = max(math.dist(point(plan, a + s / 40 * (b - a)), point(read, s / 40)) for s in range(41))
            bound = _curve_gap(plan, a, b, read)
            self.assertLessEqual(most, bound + 1e-12)
            self.assertLess(bound, 1.2 * most + 1e-5)
        # The arc of #831: its centre 0.0057 mm off, its ends 0.0006.
        plan = Arc(
            (35.445482066, 44.032399831, -3),
            (36.453472522, 43.409854424, -3),
            (27.928626563, 30.734217422, -3),
            -0.077576953,
        )
        read = Arc((35.445, 44.032, -3), (36.453, 43.41, -3), (27.934, 30.732, -3), -0.077565315)
        self.assertLess(_curve_gap(plan, 0.0, 1.0, read), 0.0009)
        # And one of 152 degrees whose centre is 0.003 mm off to keep both ends on one radius.
        plan = Arc(
            (10.279679067, 3.970897441, 0), (5.094978922, 8.354138116, 0), (8.237626731, 6.813435436, 0), -2.649580839
        )
        read = Arc((10.28, 3.971, 0), (5.096, 8.355, 0), (8.236, 6.811, 0), -2.651635327)
        self.assertLess(_curve_gap(plan, 0.0, 1.0, read), 0.0072)

    def test_an_arc_whose_end_is_off_its_circle_is_lines_where_its_words_are_not_near_enough(self):
        """A planner's arc may end some microns off its circle. The nearest words for this one are shown within 0.0099
        mm of it at nine places and within 0.0104 at its two ends, which is what the program is held to."""
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)))
        center, start, sweep = (-17.9316, 8.5306, 0), (-24.3379, 20.5593, 0), 0.38919666897184224

        def posted(end):
            curve = Arc(start, end, center, sweep)
            moves = (move(1, (*start[:2], 40), start), Motion(2, 'face', 't1', curve, 600, 'cut'))
            p = replace(program('arc', WorkFrame(), moves, start=(*start[:2], 40)), tolerance_mm=0.01)
            return post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)

        off = (-28.4256, 17.2246, 0)
        x, y = (a - b for a, b in zip(start[:2], center))
        on = (
            center[0] + x * math.cos(sweep) - y * math.sin(sweep),
            center[1] + x * math.sin(sweep) + y * math.cos(sweep),
            0,
        )
        self.assertGreater(math.dist(on, off), 0.004)
        done = posted(off)
        self.assertFalse([v for v in done.lines if v.startswith('G3 ')])
        self.assertGreater(len([v for v in done.lines if v.startswith('G1 ')]), 5)
        self.assertLessEqual(done.report['max_tip_deviation_mm'], machine.tolerance_mm)
        self.assertEqual(len([v for v in posted(on).lines if v.startswith('G3 ')]), 1)

    def test_an_arc_is_held_to_the_normal_acceleration(self):
        # Half a turn of radius 0.502 at 200 mm/s2 is 60 sqrt(200 0.502) = 601.1988 mm/min. On two decimals its centre
        # is 0.5 away and its end 1: 60 sqrt(200 0.5) = 600. 602 is 200.533 mm/s2 as planned.
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)), decimals=2, max_normal_accel_mm_s2=200)
        for plane, sweep, line in (
            ('xy', -math.pi, dict(G=2, X=1, Y=0, I=0.5, J=0)),
            ('xz', math.pi, dict(G=3, X=1, Z=20, I=0.5, K=0)),
        ):
            with self.subTest(plane=plane):

                def posted(feed, plane=plane, sweep=sweep):
                    curve = Arc((0, 0, 20), (1.004, 0, 20), (0.502, 0, 20), sweep, plane)
                    moves = (move(1, (0, 0, 40), (0, 0, 20)), Motion(2, 'face', 't1', curve, feed, 'cut'))
                    p = program('arc', WorkFrame(), moves, start=(0, 0, 40))
                    done = post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)
                    return [numbers(v) for v in done.lines if v.startswith(('G2 ', 'G3 '))]

                self.assertEqual(posted(601.19), [dict(line, F=600)])
                self.assertEqual(posted(599), [dict(line, F=599)])
                with self.assertRaisesRegex(ValueError, r'face: at 602 mm/min the linear axes need 200\.533 mm/s2'):
                    posted(602)

    def test_a_turning_tool_is_held_to_what_its_linear_axes_need(self):
        # The tip runs 10 mm along the table's axis, 100 mm above it, in a second, while the table turns 10 degrees: the
        # linear axes follow the tip round at radius 100, (0.1745329 / s)^2 100 = 3.04617 mm/s2. At 1 mm/s2 it takes
        # sqrt(3.04617) = 1.74533 s.
        kin = one_axis()
        rw = words(wrapped=(False,), tool_centre_words=('M428', 'M429'), tool_length_wired=True)
        setup = replace(CLEAR, start_rotary_deg=(0,))
        a, b = (0.0, 0.0, 100.0), (10.0, 0.0, 100.0)
        turn = AxisTurn((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), math.radians(10))

        def posted(event, limit):
            p = program('lead', WorkFrame(), (move(1, (0, 0, 120), a, op='lead'), event), start=(0, 0, 120))
            done = post_setups([(p, setup)], lathe_or_mill(kin, rw, max_normal_accel_mm_s2=limit))
            return sum(v.seconds for v in done.setups[0]['blocks'] if v.motion is not None and v.motion.kind == 'cut')

        planned = Motion(2, 'lead', 't1', Line(a, b), 600, 'cut', turn)
        for limit, seconds in ((None, 1), (3.05, 1), (1, 1.74533)):
            with self.subTest(limit=limit):
                self.assertAlmostEqual(posted(planned, limit), seconds, delta=0.001)
        # Given in joints and in its own time, nothing slows it: over the limit it is refused.
        ends = ((kin.linear(a, (0,), LENGTH), (0.0,)), (kin.linear(b, (10,), LENGTH), (10.0,)))
        axis = AxisJoints((0.0, 0.0), (math.radians(10), 0.0), True)
        given = PoseBlock(Motion(2, 'lead', 't1', Line(a, b), 600, 'cut', axis), ends, 1.0)
        self.assertAlmostEqual(posted(given, 3.05), 1, delta=0.001)
        with self.assertRaisesRegex(ValueError, r'needs 3\.04\d* mm/s2 of the linear axes .* allows 1 '):
            posted(given, 1)

    def test_the_highest_feed_in_inches(self):
        # 5000 mm/min is 196.85039 in/min: F196.8504 is 5000.0002, over it.
        machine = lathe_or_mill(
            one_axis(), words(wrapped=(False,)), output_units='inch', decimals=4, max_feed_mm_min=5000
        )
        moves = (move(1, (0, 0, 50.8), (0, 0, 25.4)), move(2, (0, 0, 25.4), (25.4, 0, 25.4), 5000, 'cut'))
        p = program('line', WorkFrame(), moves, start=(0, 0, 50.8))
        done = post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)
        # The axes sent to the work before the cut, and the cut: neither above the highest feed.
        self.assertEqual([numbers(line)['F'] for line in done.lines if line.startswith('G1 ')], [196.8503] * 2)


# The time of a block of 0.0973 and 0.0964 mm at 900 mm/min.
SHORT = 60 * math.hypot(0.0973, 0.0964) / 900


def second(old, new):
    """An edit of the second line equal to ``old``."""
    seen = []

    def edit(line):
        if line == old:
            seen.append(line)
            if len(seen) == 2:
                return new
        return line

    return edit


class OnThePart(unittest.TestCase):
    """The cylinder and the face."""

    def wrapped(self, machine, pair, **options):
        # 10 along the axis while the part turns a quarter under the tool, on
        # the surface at radius 20: 31.416 round, 32.969 in all, at 300 mm/min.
        # The tip's own chord in the part is (10, -20, -20).
        seconds = 60 * math.hypot(10, 10 * math.pi) / 300
        a, b = (0.0, 0.0, 20.0), (10.0, -20.0, 0.0)
        motion = Motion(
            2,
            'groove',
            't1',
            Line(a, b),
            60 * 30 / seconds,
            'cut',
            AxisJoints((0.0, 0.0), (math.pi / 2, 0.0), False),
        )
        block = PoseBlock(motion, (((0.0, 0.0, 80.0), (0.0,)), ((10.0, 0.0, 80.0), (90.0,))), seconds)
        p = program('wrap', WorkFrame(), (move(1, (0, 0, 40), (0, 0, 20), 100, 'plunge', 'groove'), block), (0, 0, 40))
        setup = RotarySetup(start_rotary_deg=(0,), mode='cylindrical', cylinder_radius_mm=20)
        done = post_setups([(p, setup)], machine, **{**pair, **options})
        turned = done.setups[0]['blocks'][-1]
        for got, want in zip(turned.tip_end, b):
            self.assertAlmostEqual(got, want, delta=0.001)
        self.assertAlmostEqual(turned.rotary_end[0], 90, delta=0.001)
        return done

    def test_fanuc_g7_1_in_degrees_and_as_a_distance(self):
        # The word 31.416 is 0.0000735 mm more than a quarter turn at radius 20, and the way 32.96913 mm where the plan's
        # is 32.96906: in the plan's time that is 300.0006 mm/min.
        for distance, word, feed in ((False, 'A90.', 'F300.'), (True, 'A31.416', 'F300.001')):
            machine = fanuc_machine(
                one_axis(),
                modes=('joints', 'cylindrical'),
                tool_centre=None,
                plane=None,
                cylinder=dict(distance_words=distance),
            )
            with self.subTest(distance=distance):
                done = self.wrapped(machine, FANUC)
                self.assertIn('G7.1 A20.', done.lines)
                self.assertIn(f'G1 X10. Z20. {word} {feed}', done.lines)
                self.assertIn('G7.1 A0.', done.lines)
                # The machine's X runs straight while the table turns: nothing bends.
                self.assertEqual(self.wrapped(replace(machine, max_normal_accel_mm_s2=0.1), FANUC).lines, done.lines)
        with self.assertRaisesRegex(ValueError, 'cylindrical mode'):
            self.wrapped(machine, FANUC, post=changed(fanuc.FanucRotaryPost, swap('G7.1 A0.', None)))

    def test_haas_g107(self):
        kin = one_axis()
        rw = haas_words(kin, modes=('joints', 'cylindrical'), plane_function=None, cylinder=dict(sense=1, zero_deg=0))
        done = self.wrapped(haas_machine(kin, rw), HAAS)
        self.assertIn('G107 A0. Y0. R20.', done.lines)
        line = next(v for v in done.lines if 'Y31.416' in v)
        self.assertTrue(line.startswith('G1 X10. Z20. Y31.416 F9.0'), line)
        with self.assertRaisesRegex(ValueError, 'turns A to -90'):
            self.wrapped(
                haas_machine(kin, rw),
                HAAS,
                post=changed(haas.HaasRotaryPost, lambda v: v.replace('Y31.416', 'Y-31.416')),
            )

    def test_siemens_tracyl(self):
        machine = siemens_machine(
            one_axis(), modes=('joints', 'cylindrical'), swivel=None, cylinder=dict(sense=1, zero_deg=0)
        )
        done = self.wrapped(machine, SIEMENS)
        # Its argument is the diameter; X is the distance from the axis and Z
        # the way along it.
        self.assertEqual(after(done.lines, 'TRACYL(40)')[1], 'G54')
        self.assertIn('G1 Z10 X20 Y31.416 F300.001', done.lines)
        with self.assertRaisesRegex(ValueError, 'turns A to 18'):
            self.wrapped(
                machine, SIEMENS, post=changed(siemens.Siemens840DRotaryPost, swap('TRACYL(40)', 'TRACYL(20)'))
            )

    def faced(self, machine, pair, **options):
        # From (30, 0) to (0, 30) on the face, then a quarter circle about the
        # part's centre back to (-30, 0) by the far side of +Y.
        motions = (
            move(1, (30, 0, 10), (30, 0, -1), 100, 'plunge', 'flat'),
            move(2, (30, 0, -1), (0, 30, -1), 200, 'cut', 'flat'),
            Motion(3, 'flat', 't1', Arc((0, 30, -1), (-30, 0, -1), (0, 0, -1), math.pi / 2), 200, 'cut'),
        )
        p = program('face', WorkFrame(), motions, start=(30, 0, 10))
        setup = RotarySetup(start_rotary_deg=(0,), mode='polar')
        done = post_setups([(p, setup)], machine, **{**pair, **options})
        blocks = [b for b in done.setups[0]['blocks'] if b.law == 'polar'][-2:]
        # C turns the point under the tool on machine X: 90, then 180.
        self.assertAlmostEqual(blocks[0].rotary_end[0], 90, places=6)
        self.assertAlmostEqual(blocks[1].rotary_end[0], 180, places=6)
        for b in blocks:
            for got, want in zip(b.end, (30, 0, 59)):
                self.assertAlmostEqual(got, want, places=6)
        return done

    def test_fanuc_g12_1(self):
        def machine(x, second):
            return fanuc_machine(
                spindle_c(),
                modes=('joints', 'polar'),
                tool_centre=None,
                plane=None,
                polar=dict(x=x, second=second, sense=1),
            )

        done = self.faced(machine('radius', 'radius'), FANUC)
        self.assertIn('G1 X0. C30. Z-1. F200.', done.lines)
        self.assertIn('G3 X-30. C0. Z-1. I0. J-30. F200.', done.lines)
        self.assertIn('G13.1', done.lines)
        # The same figure where X is a diameter: only that word doubles.
        done = self.faced(machine('diameter', 'radius'), FANUC)
        self.assertIn('G3 X-60. C0. Z-1. I0. J-30. F200.', done.lines)
        with self.assertRaisesRegex(ValueError, 'disagree'):
            machine(None, 'radius')
        with self.assertRaisesRegex(ValueError, 'polar mode'):
            self.faced(machine('radius', 'radius'), FANUC, post=changed(fanuc.FanucRotaryPost, swap('G13.1', None)))

    def test_the_acceleration_of_the_axis_that_runs_the_radius(self):
        # Per radian: an arc of radius 5 round a point 10 from the axis has the tool at 10 + 5 and at 10 - 5; there
        # its radius changes with 10 5 / 15 and 10 5 / 5. Round the axis itself the table does it all.
        half = Arc((15, 0, 0), (5, 0, 0), (10, 0, 0), math.pi, 'xy')
        self.assertAlmostEqual(_face_bend(half), 10 * math.pi**2)
        far = Arc((14, 3, 0), (14, -3, 0), (10, 0, 0), -2 * math.atan2(3, 4), 'xy')
        self.assertAlmostEqual(_face_bend(far) / far.sweep_rad**2, 50 / 15)
        self.assertAlmostEqual(_face_bend(Arc((0, 30, 0), (-30, 0, 0), (0, 0, 0), math.pi / 2, 'xy')), 0)
        # A line passing at 30 / sqrt(2) = 21.2132 mm: v^2 / 21.2132, which at 200 mm/min is 0.523783 mm/s2.
        machine = fanuc_machine(
            spindle_c(),
            modes=('joints', 'polar'),
            tool_centre=None,
            plane=None,
            polar=dict(x='radius', second='radius', sense=1),
        )
        self.faced(replace(machine, max_normal_accel_mm_s2=0.53), FANUC)
        with self.assertRaisesRegex(ValueError, r'flat: at 200 mm/min .* need 0\.523783 mm/s2 .* move 2;'):
            self.faced(replace(machine, max_normal_accel_mm_s2=0.5), FANUC)
        # Planned at the limit of 0.5 mm/s2 from X 30.0004, 21.21349 mm from the axis: 195.40797 mm/min. The words
        # say 30, for which it is 195.40667, and F195.407 is over it.
        a, b = (30.0004, 0, -1), (0, 30.0004, -1)
        feed = 60 * math.sqrt(0.5 * 30.0004 / math.sqrt(2))
        moves = (move(1, (30.0004, 0, 10), a, 100, 'plunge', 'flat'), move(2, a, b, feed, 'cut', 'flat'))
        p = program('face', WorkFrame(), moves, start=(30.0004, 0, 10))
        setup = RotarySetup(start_rotary_deg=(0,), mode='polar')
        done = post_setups([(p, setup)], replace(machine, max_normal_accel_mm_s2=0.5), **FANUC)
        self.assertIn('G1 X0. C30. Z-1. F195.406', done.lines)

    def test_siemens_transmit(self):
        machine = siemens_machine(spindle_c(), modes=('joints', 'polar'), swivel=None, face=dict(sense=1, zero_deg=0))
        done = self.faced(machine, SIEMENS)
        self.assertEqual(after(done.lines, 'TRANSMIT')[1], 'G54')
        self.assertIn('G1 X0 Y30 Z-1 F200', done.lines)

    def test_a_line_through_the_centre_is_refused(self):
        machine = fanuc_machine(
            spindle_c(),
            modes=('joints', 'polar'),
            tool_centre=None,
            plane=None,
            polar=dict(x='radius', second='radius', sense=1),
        )
        p = program('face', WorkFrame(), (move(1, (30, 0, 1), (-30, 0, 1), 200, 'cut', 'flat'),), start=(30, 0, 1))
        with self.assertRaisesRegex(ValueError, 'through the centre'):
            post_setups([(p, RotarySetup(start_rotary_deg=(0,), mode='polar'))], machine, **FANUC)


class Refusals(unittest.TestCase):
    def test_a_turn_needs_a_place_for_the_spindle(self):
        with self.assertRaisesRegex(ValueError, 'no index_position_mm'):
            post_setups([program('front', FRONT, cutting())], lathe_or_mill(trunnion(), words()))

    def test_a_plane_out_of_reach_is_refused_before_any_word(self):
        # The underside needs A 180; the cradle ends at 120.
        up = WorkFrame((0, 0, 0), (1, 0, 0), (0, -1, 0), (0, 0, -1))
        with self.assertRaisesRegex(ValueError, 'outside its travel'):
            post_setups(
                [(program('below', up, cutting()), RotarySetup(index_position_mm=(0, 0, 200)))],
                lathe_or_mill(trunnion(), words()),
            )

    def test_the_gauge_lines_travel(self):
        machine = lathe_or_mill(trunnion(), words(), gauge_travel_mm=((-100, -40, -200), (100, 60, 300)))
        index = RotarySetup(index_position_mm=(0, 0, 200))
        post_setups([(program('front', FRONT, cutting()), index)], machine)
        # The cut goes to Y 34 + 20 (the part's offset) = 54 on the machine.
        with self.assertRaisesRegex(ValueError, 'machine Y 54.000000, above its limit 50'):
            post_setups(
                [(program('front', FRONT, cutting()), index)],
                replace(machine, gauge_travel_mm=((-100, -40, -200), (100, 50, 300))),
            )

    def test_declarations(self):
        kin = trunnion()
        good = lathe_or_mill(kin, words())
        with self.assertRaisesRegex(ValueError, 'how the control reads their words'):
            replace(good, dialect=replace(good.dialect, rotary_words=None))
        with self.assertRaisesRegex(ValueError, 'gauge_travel_mm'):
            replace(good, tip_travel_mm=((-1, -1, -1), (1, 1, 1)))
        with self.assertRaisesRegex(ValueError, 'traverse_feed_mm_min'):
            replace(good, dialect=replace(good.dialect, rotary_words=replace(words(), rapids='independent')))
        with self.assertRaisesRegex(ValueError, 'one entry for each'):
            lathe_or_mill(kin, words(wrapped=(True,)))
        with self.assertRaisesRegex(ValueError, 'rounding of a rotary word'):
            words(decimals=1, axis_tolerance_deg=0.01)
        with self.assertRaisesRegex(ValueError, 'tool_length_wired'):
            words(tool_centre_words=('M428', 'M429'))
        self.assertIsInstance(PostEngine(good), RotaryPostEngine)
        data = good.to_dict()
        self.assertEqual(data['kinematics'], kin.to_dict())
        self.assertNotIn('rotary_clamp_codes', data)
        self.assertEqual(
            lathe_or_mill(trunnion(codes=True), words()).to_dict()['rotary_clamp_codes'],
            {'A': ['M10', 'M11'], 'C': ['M12', 'M13']},
        )

    def test_a_plane_mode_with_a_turning_tool(self):
        blocks = tilted_blocks(trunnion())
        first = move(1, (10, 5, 30), (10, 5, 0), op='swarf')
        p = program('swarf', WorkFrame(), (first, blocks[0].motion), (10, 5, 30))
        setup = replace(CLEAR, mode='plane')
        with self.assertRaisesRegex(ValueError, 'the plane mode cannot say'):
            post_setups([(p, setup)], fanuc_machine(trunnion()), **FANUC)


class LoweredByTheEngine(unittest.TestCase):
    """A tilting tool axis through the native lowering, posted and read back."""

    def test_a_planned_turn_on_two_controls(self):
        kin = trunnion()
        # The axis goes from A 10 to A 40 and round from C 0 to C 60 on one
        # great circle, the tip along a line.
        a, b = trunnion_axis(10, 0), trunnion_axis(40, 60)
        about = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
        size = math.sqrt(sum(v * v for v in about))
        turn = AxisTurn(a, tuple(v / size for v in about), math.atan2(size, sum(x * y for x, y in zip(a, b))))
        tips = ((0.0, 0.0, 5.0), (25.0, 10.0, 8.0))
        p = program('sweep', WorkFrame(), (Motion(1, 'sweep', 't1', Line(*tips), 800, 'cut', turn),), tips[0])
        for machine, pair, law in (
            (lathe_or_mill(kin, words()), {}, False),
            (haas_machine(kin, haas_words(kin)), HAAS, True),
        ):
            mode = 'tool_centre_point' if law else 'joints'
            setup = replace(CLEAR, rotary_deg=(10, 0), mode=mode)
            if mode == 'joints':
                frame = WorkFrame((0, 0, 0), (1, 0, 0), (0, cos(10), sin(10)), (0, -sin(10), cos(10)))
                # The same pass in a setup that stands along its first axis.
                inverse = [frame.x, frame.y, frame.z]

                def into(v):
                    return tuple(sum(e[i] * v[i] for i in range(3)) for e in inverse)

                axis = AxisTurn(into(turn.start), into(turn.about), turn.angle_rad)
                q = program(
                    'sweep', frame, (Motion(1, 'sweep', 't1', Line(*map(into, tips)), 800, 'cut', axis),), into(tips[0])
                )
            else:
                q = p
            with self.subTest(mode=mode):
                done = post_setups([(q, setup)], machine, **pair)
                cut = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut']
                self.assertGreater(len(cut), 3)
                self.assertTrue(all(e.axis.tip_line == law for e in cut))
                last = [math.degrees(v) for v in cut[-1].axis.to_rad]
                self.assertAlmostEqual(last[0], 40, delta=0.001)
                self.assertAlmostEqual(last[1], 60, delta=0.001)
                f = q.frame
                end = cut[-1].curve.end
                part = [o + sum(e[i] * v for e, v in zip((f.x, f.y, f.z), end)) for i, o in enumerate(f.origin_mm)]
                for got, want in zip(part, tips[1]):
                    self.assertAlmostEqual(got, want, delta=0.01)
                # The tip stays on its line inside the tolerance at the
                # middle of every block, by the machine's own forward map.
                for block in () if law else done.setups[0]['blocks'][-len(cut) :]:
                    q0 = [(x + y) / 2 for x, y in zip(block.start, block.end)]
                    r0 = [(x + y) / 2 for x, y in zip(block.rotary_start, block.rotary_end)]
                    tip, _ = kin.pose(q0, r0, LENGTH)
                    d = [y - x for x, y in zip(*tips)]
                    s = sum((t - x) * v for t, x, v in zip(tip, tips[0], d)) / sum(v * v for v in d)
                    self.assertLess(math.dist(tip, [x + s * v for x, v in zip(tips[0], d)]), 0.01)

    def test_a_screw_round_the_bar_is_one_block(self):
        # A planner writes a straight joint move as a chain of short moves: three turns at 20 mm from the axis and 12
        # along, in 900. On a machine with one rotary joint that is one line, however many moves are read at a time.
        count, turns = 900, 3
        step = math.tau * turns / count

        def out(k):
            return 0.0, math.sin(k * step), math.cos(k * step)

        def tip(k):
            return 12 * k / count, 20 * out(k)[1], 20 * out(k)[2]

        chain = [
            Motion(k + 2, 'screw', 't1', Line(tip(k), tip(k + 1)), 400, 'cut', AxisTurn(out(k), (-1.0, 0.0, 0.0), step))
            for k in range(count)
        ]
        down = move(1, (0, 0, 40), (0, 0, 20), 100, 'plunge', 'screw')
        p = program('screw', WorkFrame(), (down, *chain), start=(0, 0, 40))
        machine = lathe_or_mill(one_axis(), words(wrapped=(False,)))
        done = post_setups([(p, RotarySetup(start_rotary_deg=(0,)))], machine)
        lines = [numbers(line) for line in done.lines if line.startswith('G1') and 'A' in line]
        self.assertEqual(len(lines), 1)
        # The joint turns about -X, the tool's angle grows from +Z to +Y: the table goes back three turns.
        for word, value in zip('XYZA', (12, 0, 20, -1080)):
            self.assertAlmostEqual(lines[0][word], value, places=6)
        # 12 along and 120 pi round are 377.182 mm: at 400 mm/min 56.577 s, F 1.0605 to the minute. From end to end the
        # tip goes 12 mm, and the time is not that of 12 mm.
        way = math.hypot(12, 120 * math.pi)
        self.assertAlmostEqual(lines[0]['F'], 400 / way, delta=2e-4)
        cut = [e for e in done.setups[0]['events'] if isinstance(e, Motion) and e.kind == 'cut']
        self.assertEqual(len(cut), 1)
        self.assertAlmostEqual(cut[0].feed_mm_min, 400, delta=0.15)
        turned = done.setups[0]['blocks'][-1]
        self.assertAlmostEqual(turned.path_mm, way, delta=2e-4 * way)
        # A wrong time is still found, though the block's ends are 12 mm apart.
        with self.assertRaisesRegex(ValueError, 'F word gives the block'):
            post_setups(
                [(p, RotarySetup(start_rotary_deg=(0,)))],
                machine,
                post=changed(RotaryGCodePost, lambda v: re.sub(r'(A-1080 F)1[.0-9]*', r'\g<1>1.062', v)),
            )


class ThreeAxisUnchanged(unittest.TestCase):
    """The posts of machines without rotary axes write what they wrote."""

    def test_the_default_post(self):
        p, m = fixture()
        text = ''.join(c.text for c in post_program(p, machine=m))
        self.assertEqual(
            text.split('\n'),
            [
                *('G21', 'G90', 'G91.1', 'G17', 'G94', 'G97', 'G40', 'G49', 'G80', 'G92.1', 'G61.1', 'M5', 'M9'),
                *(
                    'G54',
                    'T2',
                    'M6',
                    'G43 H7',
                    'M3 S12000',
                    'M8',
                    'G1 Y0 Z3 F1200',
                    'G1 X10 Y0 Z3 F1200',
                    'M9',
                    'M7',
                    'M5',
                    'M1',
                ),
                *('M9', 'G49', 'M2', ''),
            ],
        )

    def test_the_haas_post(self):
        p, s = fixture()
        p = replace(p, events=(*p.events[:5], Coolant(), Spindle(0), Stop()))
        m = haas_ngc_post.define_machine(
            'User-defined Haas2020 test setup',
            s.tools,
            traverse_feed_mm_min=3000,
            coordinate_system='fanuc',
            h_t_agreement=False,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=True,
            work_to_machine=WorkFrame(origin_mm=(100, 200, 300)),
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=math.tau,
            tool_changes=True,
            flood=True,
            tool_change_position_mode='table',
            rapid_mm_min=6000,
            output_units='mm',
            decimals=3,
        )
        text = ''.join(c.text for c in haas_ngc_post.post_haas(p, m))
        self.assertEqual(
            text.split('\n'),
            [
                *('%', 'O1000', 'G21', 'G90', 'G17', 'G94', 'G40', 'G49', 'G80', 'G52 X0 Y0 Z0', 'M5', 'M9'),
                *('G50', 'G69', 'G100 X0 Y0 Z0', 'G187', 'G61', 'G54', 'T2', 'M6', 'G43 H7', 'M3 S12000', 'M8'),
                *('G1 Y0. Z3. F1200.', 'G1 X10. Y0. Z3. F1200.', 'M9', 'M5', 'M0', 'G49', 'M30', '%', ''),
            ],
        )

    def test_a_machine_without_rotary_axes_is_written_as_before(self):
        _, m = fixture()
        data = m.to_dict()
        for key in ('kinematics', 'rotary_setup', 'rotary_clamp_codes'):
            self.assertNotIn(key, data)
        self.assertNotIn('rotary_words', data['dialect'])
        self.assertNotIsInstance(PostEngine(m), RotaryPostEngine)
        with self.assertRaisesRegex(ValueError, 'kinematics'):
            replace(m, rotary_setup=RotarySetup())
        self.assertIsNone(GCodeDialect.linuxcnc().rotary_words)
        self.assertIsInstance(m, Machine)


if __name__ == '__main__':
    unittest.main()
