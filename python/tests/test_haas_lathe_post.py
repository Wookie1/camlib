"""The Haas lathe post (examples/haas_lathe_post.py) against a reader written
from the manual alone (haas_lathe_reader.py), against two programs worked out
by hand, and refused where a word is taken away or changed."""

import math
import unittest
from dataclasses import replace
from types import SimpleNamespace

import camlib
from camlib.motion import (
    Arc,
    Coolant,
    CutterCompensation,
    Dwell,
    FeedPerRev,
    Line,
    Motion,
    Spindle,
    SurfaceSpeed,
    ToolChange,
    WorkOffset,
)
from camlib.post import ToolSetting, post_program
from camlib.turning import TurnToolChange

from haas_lathe_reader import Reader, turned
from test_drill_cycles import example
from test_turning import cnmg, job, tool
from test_turning_tool_change import BOUND, FAR, OFFSETS, two_tools, within

HAAS = example("haas_lathe_post")

DECLARED = dict(
    max_spindle_rpm=4000,
    output_units="mm",
    decimals=3,
    max_feed_mm_min=10000,
    arcs=True,
    helices=False,
    max_sweep_rad=math.tau,
    max_tool_number=12,
    max_length_register=99,
    tool_changes=True,
    flood=True,
    rapid_mm_min=8000,
)


def machine(program, **settings):
    """The lathe for a program's tools: a turret whose tips are within BOUND
    of each other, unless ``settings`` say what else it is."""
    offsets = settings.pop("offsets", {})
    mode = settings.get("tool_change_position_mode", "preserve_carriage")
    tools = tuple(
        ToolSetting.for_tool(
            t,
            number=i,
            length_register=i,
            position_after_mm=program.initial_position_mm if mode == "table" else None,
            carriage_to_tip_mm=offsets.get(t.id),
        )
        for i, t in enumerate(program.tools, 1)
    )
    bound = dict(tool_change_tip_within_mm=BOUND) if mode == "preserve_carriage" and not offsets else {}
    return HAAS.define_machine("lathe", tools, **{**DECLARED, **bound, **settings})


def posted(program, m, post=HAAS.HaasLathePost, **options):
    return "".join(
        chunk.text for chunk in post_program(program, machine=m, post=post, decoder=HAAS.HaasLatheDecoder, **options)
    )


def program_of(*events, tools, start):
    """A program of these events for these tools, planned by nobody."""
    settings = tuple(camlib.TurnToolSetting(t, i, i) for i, t in enumerate(tools, 1))
    uses = dict(
        cnmg=camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
        groove2=camlib.TurnGroove("groove", "groove2", -25, -28, 12, feed_mm_rev=0.05, rpm=800),
        thread60=camlib.TurnThread("thread", "thread60", -20, -38, 15, 2, 1.227, rpm=600),
    )
    operations = tuple(uses[t.id] for t in tools)
    header = job(tools=settings, operations=operations).job.compile().setup("lathe").program_header()
    return replace(header, initial_position_mm=start, events=tuple(events))


class Moves:
    """Motions one after another from where the last ended, as (radius, z)."""

    def __init__(self, tool_id, at, first=1):
        self.tool, self.at, self.id = tool_id, at, first

    def __call__(self, radius, z, feed=None, kind=None, center=None, sweep=None):
        start, end = (self.at[0], 0, self.at[1]), (radius, 0, z)
        curve = Line(start, end) if center is None else Arc(start, end, (center[0], 0, center[1]), sweep, "xz")
        motion = Motion(self.id, "by-hand", self.tool, curve, feed, kind or ("rapid" if feed is None else "cut"))
        self.at, self.id = (radius, z), self.id + 1
        return motion


def groove_blade():
    return tool("groove2", camlib.GrooveInsert(2, 22), nose_radius_mm=0.2, width_mm=2, length_mm=60)


def thread_tool():
    return tool("thread60", camlib.ThreadInsert(60, 3), nose_radius_mm=0.1, width_mm=16, length_mm=60)


# GOLDEN, worked out by hand from the events of `metric_by_hand` and the
# manual, never copied from the post's output. When a run differs, work out
# which of the two is wrong before changing either.
METRIC_BY_HAND = """\
%
O01001
G21
G18
G40
G80
G97
G98
G61
M5
M9
G54
T0101
G0 X60. Z20.
G50 S3000
G96 S200 M3
G99 F0.15
M8
G0 X60. Z0.
G0 X22. Z0.
G1 X0. Z0. F0.15
G0 X0. Z2.
G0 X16. Z2.
G1 X16. Z-10. F0.15
G2 X20. Z-12. K0. I2. F0.15
G1 X20. Z-20. F0.15
G0 X60. Z-20.
G0 X60. Z20.
M5
M9
T0202
G0 X60. Z20.
G97 S800 M3
G99 F0.05
M8
G0 X60. Z-16.
G0 X22. Z-16.
G1 X18. Z-16. F0.05
G0 X60. Z-16.
G0 X60. Z20.
M9
M5
M30
%
"""

# GOLDEN, by hand as well: `inch_by_hand`, a face, a diameter and one pass of
# a 13 threads an inch thread. 650 ft/min; 0.006 in/rev; 1/13 in = .076923.
INCH_BY_HAND = """\
%
O00042
G20
G18
G40
G80
G97
G98
G61
M5
M9
G54
T0101
G0 X2.4 Z0.8
G50 S3000
G96 S650 M3
G99 F0.006
M8
G0 X2.4 Z0.
G0 X0.9 Z0.
G1 X0. Z0. F0.006
G0 X0. Z0.1
G0 X0.75 Z0.1
G1 X0.75 Z-0.5 F0.006
G0 X2.4 Z-0.5
G0 X2.4 Z0.8
M5
M9
T0202
G0 X2.4 Z0.8
G97 S600 M3
M8
G0 X2.4 Z0.2
G0 X0.46 Z0.2
G32 X0.46 Z-0.4 F0.076923
G0 X2.4 Z-0.4
G0 X2.4 Z0.8
M9
M5
M30
%
"""


def metric_by_hand():
    start = (30.0, 0.0, 20.0)
    turn, groove = Moves("cnmg", (30, 20)), Moves("groove2", (30, 20), first=20)
    # Under radius 10.61 mm 200 m/min asks for more than 3000 rpm: every cut
    # here runs on the limit, 0.15 mm x 3000 rpm.
    feed, plunge = 0.15 * 3000, 0.05 * 800
    return program_of(
        WorkOffset(1),
        ToolChange("cnmg", 1, 1, start),
        SurfaceSpeed(200, 3000),
        FeedPerRev(0.15),
        Coolant("flood"),
        turn(30, 0),
        turn(11, 0),
        turn(0, 0, feed),
        turn(0, 2),
        turn(8, 2),
        turn(8, -10, feed),
        # The fillet: from facing -X at its centre to facing -Z, clockwise
        # with X+ up and Z+ to the right.
        turn(10, -12, feed, center=(10, -10), sweep=-math.pi / 2),
        turn(10, -20, feed),
        turn(30, -20),
        turn(30, 20),
        Spindle(0),
        Coolant("off"),
        ToolChange("groove2", 2, 2, start),
        Spindle(800),
        FeedPerRev(0.05),
        Coolant("flood"),
        groove(30, -16),
        groove(11, -16),
        groove(9, -16, plunge, "plunge"),
        groove(30, -16),
        groove(30, 20),
        Coolant("off"),
        Spindle(0),
        tools=(cnmg(), groove_blade()),
        start=start,
    )


def inch_by_hand():
    def mm(inches):
        return inches * 25.4

    start = (mm(1.2), 0.0, mm(0.8))
    turn, thread = Moves("cnmg", (start[0], start[2])), Moves("thread60", (start[0], start[2]), first=20)
    feed, lead = mm(0.006) * 3000, 25.4 / 13
    return program_of(
        WorkOffset(1),
        ToolChange("cnmg", 1, 1, start),
        SurfaceSpeed(650 * 0.3048, 3000),
        FeedPerRev(mm(0.006)),
        Coolant("flood"),
        turn(start[0], 0),
        turn(mm(0.45), 0),
        turn(0, 0, feed),
        turn(0, mm(0.1)),
        turn(mm(0.375), mm(0.1)),
        turn(mm(0.375), mm(-0.5), feed),
        turn(start[0], mm(-0.5)),
        turn(start[0], start[2]),
        Spindle(0),
        Coolant("off"),
        ToolChange("thread60", 2, 2, start),
        Spindle(600),
        Coolant("flood"),
        thread(start[0], mm(0.2)),
        thread(mm(0.23), mm(0.2)),
        thread(mm(0.23), mm(-0.4), lead * 600, "thread"),
        thread(start[0], mm(-0.4)),
        thread(start[0], start[2]),
        Coolant("off"),
        Spindle(0),
        tools=(cnmg(), thread_tool()),
        start=start,
    )


class ReaderTest(unittest.TestCase):
    """The reader itself, on what the manual prints. Nothing of camlib's."""

    def test_the_manuals_basic_program_reads_as_its_comments_say(self):
        # LOM p. 167-168, O40001: a face cut 0.1 in deep from X2.1 to X-0.02.
        text = """%
            o40001 (BASIC PROGRAM) ;
            T101 (Select tool and offset 1) ;
            G00 G18 G20 G40 G80 G99 (Safe startup) ;
            G50 S1000 (Limit spindle to 1000 RPM) ;
            G97 S500 M03 (CSS off, Spindle on CW) ;
            G00 G54 X2.1 Z0.1 (Rapid to 1st position) ;
            M08 (Coolant on) ;
            G96 S200 (CSS on) ;
            G01 Z-0.1 F.01 (Linear feed) ;
            X-0.02 (Linear feed) ;
            G00 Z0.1 M09 (Rapid retract, coolant off) ;
            G97 S500 (CSS off) ;
            G53 X0 (X home) ;
            G53 Z0 M05 (Z home, spindle off) ;
            M30 (End program) ;
            %"""
        moves = Reader((None, None), unit="inch").read(text)
        self.assertEqual([m["code"] for m in moves], [0, 1, 1, 0])
        self.assertAlmostEqual(moves[2]["end"][0], -0.01 * 25.4)
        self.assertEqual([m["feed"] for m in moves[1:3]], [0.254, 0.254])
        self.assertTrue(moves[1]["per_rev"])
        # G97 S500, then 200 ft/min: 3.82 x 200 / 2.1 in = 364 rpm (p. 363),
        # held to 1000 near the centre.
        self.assertEqual(moves[0]["rpm"](50), 500)
        self.assertAlmostEqual(moves[1]["rpm"](1.05 * 25.4), 3.8197 * 200 / 2.1, delta=0.01)
        self.assertEqual(moves[2]["rpm"](0), 1000)

    def test_the_manuals_corner_table_gives_the_arcs_their_way_round(self):
        # LOM p. 310, F7.5: rounding Z+ to X+ is G03 X2.2 Z-1. R0.1 from
        # X2. Z-1.1, Z- to X+ is G02 X2.2 Z-2. R0.1 from X2. Z-1.9.
        for before, arc, sweep in (("-1.1", "G03 X2.2 Z-1. I0.1", 90), ("-1.9", "G02 X2.2 Z-2. I0.1", -90)):
            start = "%\nO00001\nT101\nG00 G18 G20 G40 G80 G99 G54\nG97 S500 M3\nG00 X2. Z-1.5\n"
            text = f"{start}G01 Z{before} F.01\n{arc}\nM30\n%"
            self.assertAlmostEqual(turned(Reader((None, None), unit="inch").read(text)[-1]), sweep, delta=1e-6)

    def test_undotted_words_follow_the_settings(self):
        # LOM p. 461: X-2 in metric is X-.002 with Setting 162 OFF; p. 450:
        # F10 is F0.0100 at Setting 77's DEFAULT.
        text = "%\nO00001\nT0101\nG98 G54 G97\nG1 X-2 F10\nM30\n%"
        (move,) = Reader((0, 0)).read(text)
        self.assertEqual((move["end"][0], move["feed"]), (-0.001, 0.01))
        (move,) = Reader((0, 0), default_to_float=True, scale_integer_f=1).read(text)
        self.assertEqual((move["end"][0], move["feed"]), (-1, 10))

    def test_what_the_manual_forbids_is_refused(self):
        def body(*blocks):
            return "\n".join(("%", "O00001", "G21", "G18", "G54", *blocks, "M30", "%"))

        for blocks, problem in (
            (("T0101", "G97 S500 M3", "G98", "G32 Z-10. F1."), "G32 needs G99"),
            (("T0101", "G96 S200 M3"), "without a G50 limit"),
            (("M5 M9",), "only one M code"),
            (("G0 G1 X1. F1.",), "one group"),
            (("G20",), "Setting 9"),
        ):
            with self.subTest(blocks=blocks), self.assertRaisesRegex(ValueError, problem):
                Reader((30, 20)).read(body(*blocks))


class HaasLathePostTest(unittest.TestCase):
    maxDiff = None

    def assert_agrees(self, program, text, *, unit="mm", offsets=None, tolerance=0.0015):
        """What the reader finds in ``text`` is what ``program`` plans: every
        move's end reached in order by the same tool, at a rapid or its feed,
        its arcs turned the same way, one axis a rapid but after a T word.
        (Each tool, the first too, is first brought to the start.)"""
        r = program.initial_position_mm
        moves = iter(Reader((r[0], r[2]), offsets=offsets, unit=unit).read(text))
        numbers = {t.id: i for i, t in enumerate(program.tools, 1)}
        css = rpm = per_rev = None
        changed = False
        for event in program.events:
            if isinstance(event, SurfaceSpeed):
                css, rpm = event, None
            elif isinstance(event, Spindle):
                css, rpm = None, event.rpm
            elif isinstance(event, FeedPerRev):
                per_rev = event.mm_rev or None
            elif isinstance(event, ToolChange):
                changed = True
            if not isinstance(event, Motion):
                continue
            goal = (event.curve.end[0], event.curve.end[2])
            while True:
                move = next(moves, None)
                self.assertIsNotNone(move, f"the program ends before {event}")
                self.assertEqual((move["tool"], move["offset"]), (numbers[event.tool],) * 2)
                self.assertTrue(move["exact"])
                if changed:
                    # The tool's point is brought to the start first.
                    self.assertEqual(move["code"], 0)
                    self.assertLess(math.dist(move["end"], (r[0], r[2])), tolerance)
                    changed = False
                    continue
                if event.feed_mm_min is None:
                    self.assertEqual(move["code"], 0)
                    moved = [abs(a - b) > tolerance for a, b in zip(move["start"], move["end"])]
                    self.assertLess(sum(moved), 2, move)
                elif event.kind == "thread":
                    self.assertEqual(move["code"], 32)
                    dx, dz = (abs(event.curve.end[k] - event.curve.start[k]) for k in (0, 2))
                    lead = event.feed_mm_min / rpm * max(dx, dz) / math.hypot(dx, dz)
                    self.assertAlmostEqual(move["feed"], lead, delta=2e-5)
                    self.assertEqual(move["rpm"](goal[0]), rpm)
                else:
                    self.assertIn(move["code"], (1, 2, 3))
                    self.assertEqual(move["per_rev"], per_rev is not None)
                    self.assertAlmostEqual(move["feed"], per_rev or event.feed_mm_min, delta=1e-3 if per_rev else 0.01)
                    for radius in (move["start"][0], move["end"][0]):
                        speed = rpm if css is None else css.max_rpm
                        if css is not None and radius:
                            speed = min(speed, 1000 * css.m_min / (math.tau * abs(radius)))
                        self.assertAlmostEqual(move["rpm"](radius), speed, delta=0.02)
                    if move["code"] != 1:
                        self.assertIsInstance(event.curve, Arc)
                        self.assertAlmostEqual(turned(move), math.degrees(event.curve.sweep_rad), delta=2)
                if math.dist(move["end"], goal) <= tolerance:
                    break
        self.assertIsNone(next(moves, None), "the program goes on after the plan")

    # By hand.

    def test_the_metric_program_worked_out_by_hand(self):
        program = metric_by_hand()
        text = posted(program, machine(program))
        self.assertEqual(text.splitlines(), METRIC_BY_HAND.splitlines())
        self.assert_agrees(program, METRIC_BY_HAND)

    def test_the_inch_program_worked_out_by_hand(self):
        program = inch_by_hand()
        m = machine(program, output_units="inch", decimals=4, program_number=42)
        self.assertEqual(posted(program, m).splitlines(), INCH_BY_HAND.splitlines())
        self.assert_agrees(program, INCH_BY_HAND, unit="inch")

    # Planned programs, read by the reader.

    def test_facing_roughing_finishing_grooving_and_parting(self):
        for per_rev in (True, False):
            with self.subTest(feed_per_rev=per_rev):
                plan = within(feed_per_rev=per_rev).plan()
                text = posted(plan.program, machine(plan.program))
                self.assert_agrees(plan.program, text)
                self.assertEqual("G99" in text, per_rev)
                for line in text.splitlines():
                    words = line.split(" ")
                    self.assertFalse([w for w in words if w[0] in "YHD"], line)
                    self.assertFalse([w for w in words if w in ("G90", "G91", "G43", "G49", "M6", "M7")], line)
                    self.assertTrue(all("." in w for w in words if w[0] in "XZIKF"), line)

    def test_a_shaft_faced_roughed_finished_and_threaded_at_constant_surface_speed(self):
        css = dict(rpm=3000, surface_speed_m_min=200)
        for per_rev in (True, False):
            speed = css if per_rev else dict(rpm=1000)
            plan = job(
                feed_per_rev=per_rev,
                initial_position_mm=FAR,
                tool_change=TurnToolChange.carriage_kept(tip_within_mm=BOUND),
                tools=(camlib.TurnToolSetting(cnmg(), 1, 1), camlib.TurnToolSetting(thread_tool(), 2, 2)),
                operations=(
                    camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, **speed),
                    camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, **speed),
                    camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, **speed),
                    camlib.TurnThread("thread", "thread60", -20, -38, 15, 2, 1.227, rpm=600),
                ),
            ).plan()
            with self.subTest(feed_per_rev=per_rev):
                text = posted(plan.program, machine(plan.program))
                self.assert_agrees(plan.program, text)
                lines = text.splitlines()
                threads = [line for line in lines if line.startswith("G32")]
                self.assertEqual(len(threads), 7)
                self.assertTrue(all(line.endswith(" F2.") for line in threads))
                # G99 for the threads alone, once, where the rest feeds per
                # minute.
                self.assertEqual(lines.count("G99"), 0 if per_rev else 1)
                if not per_rev:
                    self.assertLess(lines.index("G99"), lines.index(threads[0]))

    def test_drilling_boring_and_an_inside_thread_on_the_centreline(self):
        cone = 8 / math.tan(math.radians(59))
        drill = tool("drill16", camlib.DrillInsert(16, 118, 50), nose_radius_mm=0, width_mm=40, length_mm=60)
        insert = camlib.TurningInsert.iso(
            included_angle_deg=55, approach_angle_deg=95, edge_length_mm=6, nose_radius_mm=0.4
        )
        inner = dict(width_mm=10, length_mm=80, side="inner")
        bar = tool("bar", insert, nose_radius_mm=0.4, offset_mm=1, **inner)
        thread = tool("thread_in", camlib.ThreadInsert(60, 2), nose_radius_mm=0.1, offset_mm=2, **inner)
        plan = job(
            stock=camlib.TurnStockSpec(-60, 0, 20),
            profile=((0, 0, 0), (18, 0, 0), (18, -40, 0)),
            bore=((11, 0, 0), (11, -25, 0), (8, -25, 0), (0, -25 - cone, 0)),
            initial_position_mm=(60, 130),
            tool_change=TurnToolChange.carriage_kept(tip_within_mm=BOUND),
            tools=tuple(camlib.TurnToolSetting(t, i, i) for i, t in enumerate((drill, bar, thread), 1)),
            operations=(
                camlib.TurnDrill("drill", "drill16", -25 - cone, peck_mm=10, feed_mm_rev=0.12, rpm=900),
                camlib.TurnBoreRough("bore_rough", "bar", -24, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnBoreFinish("bore_finish", "bar", -24, feed_mm_rev=0.08, rpm=1200),
                camlib.TurnThread("thread", "thread_in", 0, -15, 12, 1.5, 0.92, rpm=600),
            ),
        ).plan()
        text = posted(plan.program, machine(plan.program), lowering=camlib.LoweringOptions(native_arcs=True))
        self.assert_agrees(plan.program, text)
        drilled = [m for m in Reader((60, 130)).read(text) if m["tool"] == 1 and m["code"] == 1]
        self.assertTrue(drilled)
        self.assertEqual({m["end"][0] for m in drilled}, {0})
        self.assertAlmostEqual(min(m["end"][1] for m in drilled), -25 - cone, delta=0.001)

    def test_inch_output_of_a_metric_plan(self):
        # Feeds that are no round inches: F has six decimals (LPW p. 24), so
        # 0.15 mm is F0.005906 and not a refusal.
        def planned(speed):
            css = dict(rpm=3000, surface_speed_m_min=speed)
            return job(
                feed_per_rev=True,
                operations=(
                    camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, **css),
                    camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, **css),
                    camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, **css),
                ),
            ).plan()

        plan = planned(650 * 0.3048)
        m = machine(plan.program, output_units="inch", decimals=4)
        lowering = camlib.LoweringOptions(native_arcs=True)
        text = posted(plan.program, m, lowering=lowering)
        lines = text.splitlines()
        self.assertIn("G20", lines[:4])
        self.assertIn("G96 S650 M3", lines)
        self.assertEqual([x for x in lines if x.startswith("G99")], ["G99 F0.005906", "G99 F0.009843", "G99 F0.003937"])
        self.assert_agrees(plan.program, text, unit="inch", tolerance=0.012)
        # 200 m/min is 656.168 ft/min: S has no decimals, and the nearest is
        # named.
        with self.assertRaisesRegex(Exception, "S is a whole number on this control, .*the nearest is S656"):
            posted(planned(200).program, m, lowering=lowering)

    # What the control does that others do not.

    def test_a_spindle_speed_above_the_limit_in_force_lifts_it_first(self):
        start = (30.0, 0.0, 20.0)

        def spindles(*events):
            text = posted(program := program_of(*events, tools=(cnmg(), groove_blade()), start=start), machine(program))
            return [line for line in text.splitlines()[11:] if line[:3] in ("G50", "G96", "G97") or line[0] == "M"]

        begin = (WorkOffset(1), ToolChange("cnmg", 1, 1, start), Moves("cnmg", (30, 20))(30, 10))
        # The first speed: an earlier program's G50 may still be in force.
        self.assertEqual(spindles(*begin, Spindle(1000), Spindle(0)), ["G50 S4000", "G97 S1000 M3", "M5", "M30"])
        # The same tool after a cut held to 1500: out of constant surface
        # speed, then the limit, then the speed.
        self.assertEqual(
            spindles(*begin, SurfaceSpeed(200, 1500), Spindle(2400), Spindle(0)),
            ["G50 S1500", "G96 S200 M3", "G97", "G50 S4000", "G97 S2400 M3", "M5", "M30"],
        )
        self.assertEqual(
            spindles(*begin, SurfaceSpeed(200, 1500), Spindle(1200), Spindle(0)),
            ["G50 S1500", "G96 S200 M3", "G97 S1200 M3", "M5", "M30"],
        )

    def test_the_decoder_refuses_a_speed_the_last_g50_holds_back(self):
        class Forgets(HAAS.HaasLathePost):
            def on_spindle(self, event):
                super().on_spindle(event)
                self._lines = [line for line in self._lines if line != "G50 S4000"]

        start = (30.0, 0.0, 20.0)
        program = program_of(
            WorkOffset(1),
            ToolChange("cnmg", 1, 1, start),
            Moves("cnmg", (30, 20))(30, 10),
            SurfaceSpeed(200, 1500),
            Spindle(2400),
            Spindle(0),
            tools=(cnmg(),),
            start=start,
        )
        with self.assertRaisesRegex(Exception, r"held to the last G50 S \(1500.*S2400 is above it"):
            posted(program, machine(program), post=Forgets)

    def test_the_next_part_starts_where_the_last_tool_was_put_away(self):
        # The program run again: T0101 finds the turret with tool 2's tip at
        # the start, so tool 1's is off it by the two offsets' difference
        # (here 6 mm nearer the axis as a radius, 15 mm further out along Z).
        # The first move brings it to the start, X and Z, and every move is
        # then what the plan has.
        program = metric_by_hand()
        offsets = {1: (-31.0, -40.0), 2: (-25.0, -55.0)}
        first_part, next_part = (Reader((30, 20), offsets=offsets) for _ in range(2))
        moves = first_part.read(METRIC_BY_HAND)
        self.assertEqual(first_part.at, [30, 20])
        next_part.tool, next_part.offset = first_part.tool, first_part.offset
        again = next_part.read(METRIC_BY_HAND)
        self.assertEqual((again[0]["start"], again[0]["end"]), ((24, 35), (30, 20)))
        self.assertEqual([m["end"] for m in again], [m["end"] for m in moves])

        # Left out, changed or replaced, the program is refused.
        def without(line):
            return None if line == "G0 X60. Z20." else line

        def elsewhere(line):
            return "G0 X58. Z20." if line == "G0 X60. Z20." else line

        def one_axis(line):
            return "G0 Z20." if line == "G0 X60. Z20." else line

        for edit in (without, elsewhere, one_axis):

            class Edited(HAAS.HaasLathePost):
                def on_tool_change(self, event, edit=edit):
                    super().on_tool_change(event)
                    if event.tool == "cnmg":
                        self._lines = [line for line in map(edit, self._lines) if line is not None]

            with (
                self.subTest(edit.__name__),
                self.assertRaisesRegex(Exception, "first T word is followed by the rapid of X and Z"),
            ):
                posted(program, machine(program), post=Edited)

    def test_a_t_word_moves_no_axis(self):
        plan = within().plan()
        # The bound for the turret: one rapid of both axes to the start.
        lines = posted(plan.program, machine(plan.program)).splitlines()
        self.assertEqual([lines[lines.index(t) + 1] for t in ("T0101", "T0202")], ["G0 X120. Z80."] * 2)
        # Nothing is assumed of where the new tip is.
        bare = tuple(ToolSetting.for_tool(t, number=i, length_register=i) for i, t in enumerate(plan.program.tools, 1))
        with self.assertRaisesRegex(ValueError, "tool_change_tip_within_mm"):
            HAAS.define_machine("lathe", bare, **DECLARED)
        # Each tool's own offset, stated: the plan starts it there, and the
        # reader puts it there from the same table.
        exact = two_tools(TurnToolChange.carriage_kept()).plan()
        text = posted(exact.program, machine(exact.program, offsets=OFFSETS))
        start = exact.program.initial_position_mm
        moves = Reader((start[0], start[2]), offsets={1: OFFSETS["cnmg"], 2: OFFSETS["groove2"]}).read(text)
        first = next(m for m in moves if m["tool"] == 2)
        planned = next(e for e in exact.program.events if isinstance(e, Motion) and e.tool == "groove2")
        self.assertLess(math.dist(first["start"], (planned.curve.start[0], planned.curve.start[2])), 0.0015)
        # A turret the control sends to a safe position itself (Settings 337
        # to 339) is a table.
        header = metric_by_hand()
        self.assertEqual(machine(header, tool_change_position_mode="table").tool_change_position_mode, "table")
        # Known within a bound about where a tool's tip is there, the same rapid follows each T word.
        there = dict(
            tool_change_position_mode="machine_position",
            tool_change_tip_at_mm=(110, 130),
            tool_change_tip_within_mm=BOUND,
        )
        self.assertEqual(posted(header, machine(header, **there)), posted(header, machine(header)))
        with self.assertRaisesRegex(ValueError, "a Haas T word moves no axis"):
            machine(header, tool_change_position_mode="preserve_tip")

    def test_wear_compensation_starts_and_ends_in_its_moves(self):
        plan = job(
            feed_per_rev=True,
            operations=(
                camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "cnmg", compensation="wear", feed_mm_rev=0.1, rpm=1200),
            ),
        ).plan()
        self.assertTrue(any(isinstance(e, CutterCompensation) for e in plan.program.events))
        text = posted(plan.program, machine(plan.program))
        on = [line for line in text.splitlines() if "G42" in line]
        off = [line for line in text.splitlines() if "G40 " in line]
        self.assertEqual((len(on), len(off)), (1, 1))
        # Outside turning is G42 (LOM p. 177); no register, and an axis word
        # in both blocks (p. 179).
        self.assertRegex(on[0], r"^G1 G42 X\S+ Z\S+ F0\.1$")
        self.assertRegex(off[0], r"^G1 G40 X\S+ Z\S+ F0\.1$")
        moves = Reader((30, 20)).read(text)
        self.assertEqual({m["comp"] for m in moves}, {None, 42})
        self.assertIsNone(moves[-1]["comp"])

    def test_a_dwell_is_seconds_and_only_as_long_as_declared(self):
        start = (30.0, 0.0, 20.0)
        program = program_of(
            WorkOffset(1),
            ToolChange("cnmg", 1, 1, start),
            Moves("cnmg", (30, 20))(30, 10),
            Spindle(1000),
            Dwell(10),
            Dwell(0.5),
            Spindle(0),
            tools=(cnmg(),),
            start=start,
        )
        text = posted(program, machine(program, dwell_max_s=60))
        self.assertEqual([line for line in text.splitlines() if line.startswith("G4 ")], ["G4 P10.", "G4 P0.5"])
        reader = Reader((30, 20))
        reader.read(text)
        self.assertEqual(reader.dwells, [10, 0.5])
        with self.assertRaisesRegex(Exception, "dwell"):
            posted(program, machine(program))

    def test_a_tapered_thread_writes_the_larger_lead_the_one_along_x_a_radius(self):
        start = (30.0, 0.0, 20.0)

        def threaded(rise):
            move = Moves("thread60", (30, 20))
            along = move(30, 5), move(10, 5)
            # 2 mm of lead along Z over 20 mm: longer along the taper.
            feed = 2 * 500 * math.hypot(20, rise) / 20
            return program_of(
                WorkOffset(1),
                ToolChange("thread60", 1, 1, start),
                Spindle(500),
                *along,
                move(10 + rise, -15, feed, "thread"),
                move(30, -15),
                move(30, 20),
                Spindle(0),
                tools=(thread_tool(),),
                start=start,
            )

        # 1 in 16 on the diameter; 28.8 degrees a side, where the diameter's
        # lead (2.2) is the larger and the radius's (1.1) is not; and past 45
        # degrees, where the radius's is (LOM05 p. 128: "Lx = Lead along X
        # axis (Radius value)").
        for rise, block in (
            (0.625, "G32 X21.25 Z-15. F2."),
            (11, "G32 X42. Z-15. F2."),
            (25, "G32 X70. Z-15. F2.5"),
        ):
            with self.subTest(rise=rise):
                program = threaded(rise)
                text = posted(program, machine(program))
                self.assertIn(block, text.splitlines())
                (cut,) = [m for m in Reader((30, 20)).read(text) if m["code"] == 32]
                self.assertAlmostEqual(cut["feed"] * 20 / max(20, rise), 2)

    # The decoder, on programs with a word taken away or changed.

    def test_changed_programs_are_refused(self):
        program = inch_by_hand()
        m = machine(program, output_units="inch", decimals=4, program_number=42)

        def edited(edit):
            class Edited(HAAS.HaasLathePost):
                def write_block(self, name, *args, **options):
                    self._lines = [edit(line) for line in super().write_block(name, *args, **options)]
                    self._lines = [line for line in self._lines if line is not None]
                    return self._lines[:]

            return Edited

        def swap(old, new):
            return lambda line: line.replace(old, new) if old in line else line

        for name, edit, problem in (
            ("another program number", swap("O00042", "O00043"), "O number"),
            ("no exact stop", lambda line: None if line == "G61" else line, "incomplete explicit decoder"),
            ("a lead without G99", swap("G99 F0.006", "G98"), "G32 needs feed per revolution|differ"),
            ("a lead of four decimals", swap("F0.076923", "F0.0769"), "feed differs"),
            ("a rapid of both axes", swap("G0 X0.9 Z0.", "G0 X0.9 Z0.1"), "straight line"),
            ("a word without its point", swap("X0.9 Z0.", "X0.9 Z0"), "decimal point"),
            ("a speed that is not whole", swap("S650", "S650.5"), "whole number"),
            ("a radius for a diameter", swap("X0.75 Z-0.5", "X0.375 Z-0.5"), "exceeds output tolerance"),
            ("two M codes", swap("S600 M3", "S600 M3 M8"), "only one M code"),
        ):
            with self.subTest(name), self.assertRaisesRegex(Exception, problem):
                posted(program, m, post=edited(edit))
        self.assertEqual(posted(program, m, post=edited(lambda line: line)).splitlines(), INCH_BY_HAND.splitlines())

    # The machine as declared.

    def test_the_machine_holds_the_controls_limits(self):
        program = metric_by_hand()
        self.assertEqual(machine(program).thread_lead_decimals, 6)
        self.assertEqual(machine(program).tool_change_position_mode, "preserve_carriage")
        for settings, problem in (
            (dict(decimals=4), "decimals of a millimetre"),
            (dict(output_units="inch", decimals=5), "decimals of an inch"),
            (dict(program_number=100000), "O00001 to O99999"),
            (dict(program_number=0), "O00001 to O99999"),
            (dict(thread_lead_decimals=4), "F to 6 decimals"),
            (dict(traverse_feed_mm_min=1000), "rapids are G0"),
        ):
            with self.subTest(settings), self.assertRaisesRegex(ValueError, problem):
                machine(program, **settings)

    def test_mist_and_a_second_axis_are_refused_by_name(self):
        start = (30.0, 0.0, 20.0)
        begin = (WorkOffset(1), ToolChange("cnmg", 1, 1, start), Spindle(1000))
        program = program_of(*begin, Coolant("mist"), tools=(cnmg(),), start=start)
        with self.assertRaisesRegex(Exception, "names no mist"):
            posted(program, machine(program, mist=True))
        across = Motion(1, "by-hand", "cnmg", Line(start, (25, 0, 10)), None, "rapid")
        program = program_of(*begin, across, tools=(cnmg(),), start=start)
        with self.assertRaisesRegex(Exception, "along X or Z only"):
            posted(program, machine(program))

    def test_it_says_what_the_mill_turn_post_says_of_the_same_control(self):
        millturn = example("haas_millturn_post")
        shared = SimpleNamespace(
            machine=SimpleNamespace(program_number=1001, output_units="mm"),
            feed_per_minute=millturn.HaasMillTurnPost.feed_per_minute,
        )
        header = millturn.HaasMillTurnPost.begin(shared)
        self.assertEqual(METRIC_BY_HAND.splitlines()[: len(header)], header)
        d = HAAS._dialect()
        for effect, code in (
            ("feed_per_minute", millturn.HaasMillTurnPost.feed_per_minute),
            ("feed_per_rev", millturn.HaasMillTurnPost.feed_per_rev),
            ("thread_synchronized", millturn.HaasMillTurnPost.thread_code),
        ):
            self.assertEqual(d.code(effect), code)
        self.assertEqual(d.thread_lead_word, millturn.HaasMillTurnPost.thread_word)
        # On a taper both write the lead of the long axis, not of the path.
        self.assertFalse(millturn.HaasMillTurnPost.thread_lead_along_path)
        self.assertEqual(d.thread_taper_lead, "long_axis")


if __name__ == "__main__":
    unittest.main()
