"""Mill-turn (#15) through the Python API: a shaft turned, cross drilled, tapped, flatted, milled on its face and
engraved round its diameter in one job; posted for LinuxCNC (C a rotary axis) and for a Haas lathe (G112, G107), read
back, and refused when one mode word is wrong. Positions are checked here from the words of the program by arithmetic
of the test's own."""

import importlib.util
import json
import math
import unittest
from pathlib import Path

import camlib
from camlib.millturn import (
    CAxis,
    CentrelinePasses,
    Face,
    LatheAxes,
    LiveTool,
    Mill,
    MillTurnJob,
    Radial,
    RevolvedBody,
    Round,
    SpindleAxis,
    bolt_circle,
    flat,
    polygon,
    post_mill_turn,
)
from camlib.operations import Drilling, Tapping, Trace, TraceLine, TracePath
from camlib.tools import Cutter, HolderSection, ToolAssembly
from test_turning import SHAFT, cnmg

ROOT = Path(__file__).resolve().parents[2]


def example(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


LINUXCNC = example("linuxcnc_millturn_post")
HAAS = example("haas_millturn_post")


def mill(id, diameter, cutting=20, stickout=30, shape=(("kind", "flat"),)):
    return ToolAssembly(
        id,
        Cutter(
            id=f"{id}-cutter",
            name=id,
            shape=shape,
            diameter_mm=diameter,
            cutting_length_mm=cutting,
            overall_length_mm=stickout + 20,
            shank_diameter_mm=diameter,
            flutes=2,
            center_cutting=True,
            material="carbide",
        ),
        stickout_mm=stickout,
        gauge_length_mm=stickout + 30,
        holders=(HolderSection(stickout, stickout + 30, diameter / 2 + 3, diameter / 2 + 3),),
    )


TOOLS = (
    LiveTool(mill("cross", 5, 45, 50), 5, 5, "radial"),
    LiveTool(mill("tap", 5, 45, 50), 6, 6, "radial"),
    LiveTool(mill("keymill", 10), 7, 7, "radial"),
    LiveTool(mill("face", 4, 10, 25), 8, 8, "axial"),
    LiveTool(mill("engraver", 1, 5, 20), 9, 9, "radial"),
)


def axes(**changes):
    return LatheAxes(
        **{
            **dict(
                c=CAxis(positive_about_z=True, max_rate_deg_min=36000, clamped=True),
                x_travel_mm=(-30, 60),
                z_travel_mm=(-60, 60),
                rapid_mm_min=(10000, 10000, 10000),
                independent_rapids=False,
                max_feed_mm_min=5000,
            ),
            **changes,
        }
    )


HAAS_AXES = dict(independent_rapids=True, polar_traverse_mm_min=3000, cylindrical_traverse_mm_min=3000)


def job(*operations, on=None, **changes):
    values = dict(
        id="shaft",
        stock=camlib.TurnStockSpec(-60, 2, 20),
        turning=camlib.TurningSetup(profile=SHAFT, chuck_z_mm=-50, clearance_mm=2, tolerance_mm=1e-3),
        tools=(camlib.TurnToolSetting(cnmg(), 1, 1),),
        live_tools=TOOLS,
        operations=operations,
        initial_position_mm=(40, 20),
        axes=on or axes(),
        cell_size_mm=0.5,
        tolerance_mm=0.005,
    )
    values.update(changes)
    return MillTurnJob(**values)


def turned():
    return (
        camlib.TurnFace("facing", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1200),
        camlib.TurnRough("rough", "cnmg", depth_of_cut_mm=2, allowance_mm=0.3, feed_mm_rev=0.25, rpm=1200),
        camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1500),
    )


def hole(id, tool, centers, depth, at, clearance=25, **changes):
    return Mill(
        Drilling(
            id,
            tool,
            centers,
            depth_z_mm=depth,
            clearance_z_mm=clearance,
            **{
                **dict(
                    feed_mm_min=200,
                    retract_feed_mm_min=1000,
                    spindle_rpm=2000,
                    tool_number=5,
                    length_register=5,
                    coolant="flood",
                ),
                **changes,
            },
        ),
        at,
    )


def trace(id, tool, paths, top, depth, clearance, at, stepdown=1):
    return Mill(
        Trace(
            id,
            tool,
            tuple(TracePath(start, tuple(TraceLine(p) for p in rest)) for start, *rest in paths),
            top_z_mm=top,
            depth_z_mm=depth,
            stepdown_mm=stepdown,
            clearance_z_mm=clearance,
            feed_mm_min=300,
            plunge_mm_min=100,
            spindle_rpm=5000,
            tool_number=8,
            length_register=8,
            coolant="off",
        ),
        at,
    )


class WrappedLine:
    """A wrapped operation as the engine takes it (``src/wrap.rs``): a straight engraving in the unwrapped plane, x
    along the spindle toward the chuck and y round the part, on radius 15."""

    id, tool = "mark", "engraver"

    def __init__(self, start, end):
        self.start, self.end = start, end

    def to_dict(self):
        work = trace(self.id, self.tool, [[self.start, self.end]], 0, -0.2, 7, None, stepdown=0.5).op.to_dict()
        return dict(
            kind="wrap",
            id=self.id,
            tool=self.tool,
            work=work,
            axis=SpindleAxis().to_dict(),
            radius_mm=15.0,
            stock_radius_mm=20.0,
            walls=dict(kind="parallel", held_at="surface"),
            tolerance_mm=0.002,
        )


def shaft_flat():
    return CentrelinePasses(
        id="flat",
        tool="keymill",
        angles_deg=(180,),
        z_from_mm=12,
        z_to_mm=-5,
        top_radius_mm=10,
        floor_radius_mm=9,
        stepdown_mm=0.5,
        clearance_radius_mm=22,
        feed_mm_min=300,
        plunge_feed_mm_min=100,
        spindle_rpm=3000,
        coolant="flood",
    )


def linuxcnc(on=None, **changes):
    return LINUXCNC.LinuxCNCMillTurnMachine(
        **{
            **dict(
                name="mill-turn",
                axes=on or axes(),
                decimals=4,
                angle_decimals=4,
                tolerance_mm=0.005,
                max_spindle_rpm=4000,
                max_live_rpm=6000,
                to_c_axis=("M428",),
                to_turning=("M429",),
                live_spindle_number=1,
                wrapped_rotary=False,
                brake_codes=("M110", "M111"),
                lower_arcs=True,
            ),
            **changes,
        }
    )


def haas(on=None, **changes):
    return HAAS.HaasMillTurnMachine(
        **{
            **dict(
                name="ST",
                axes=on or axes(**HAAS_AXES),
                decimals=3,
                angle_decimals=3,
                tolerance_mm=0.005,
                max_spindle_rpm=4000,
                max_live_rpm=6000,
                program_number=1501,
                c_axis_codes=("M154", "M155"),
                cylinder_y_positive=True,
                lower_arcs=True,
            ),
            **changes,
        }
    )


def words(line):
    return {w[0]: float(w[1:]) for w in line.split() if w[0] in "XYZCFKRQ"}


class MillTurnTest(unittest.TestCase):
    def test_a_shaft_with_a_cross_hole_and_a_flat_posts_for_both_controls(self):
        operations = (*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,))), shaft_flat())
        for machine, on in ((linuxcnc(), None), (haas(), axes(**HAAS_AXES))):
            with self.subTest(machine.name):
                plan = job(*operations, on=on).plan()
                posted = plan.post(machine)
                self.assertLess(posted.furthest_mm, 0.005)
                # Both features in one stock, as planned and as the posted program leaves it.
                for run in (plan, posted.run):
                    self.assertEqual(run.ray("y", (-10.25, 0.25))[0], ())
                    possible, certain = run.ray("x", (0.25, -4.25))
                    # The flat, 9 from the axis on the -X side (to half a cell's diagonal), and the turned side.
                    self.assertAlmostEqual(possible[0][0], -9, delta=0.36)
                    self.assertAlmostEqual(certain[0][0], -9, delta=0.36)
                    self.assertAlmostEqual(possible[0][1], 10, delta=0.05)
                lines = posted.text.splitlines()
                # Drilled at C -90 (a positive C turns the work about +Z), X a diameter: from 21 to -12 radius.
                at = next(i for i, line in enumerate(lines) if words(line).get("C") == -90)
                drilled = next(line for line in lines[at:] if line.startswith("G1") and "X" in words(line))
                self.assertEqual(words(drilled)["X"], -24)
                clamp = lines.index("M110" if machine.name == "mill-turn" else "M14")
                self.assertLess(at, clamp)
                self.assertLess(clamp, lines.index(drilled))

    def test_the_mode_words_of_each_control(self):
        plan = job(*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((0,)))).plan()
        lines = plan.post(linuxcnc()).text.splitlines()
        self.assertEqual([line for line in lines if line in ("M428", "M429")], ["M428", "M429"])
        self.assertIn("M3 S2000 $1", lines)
        self.assertIn("M5 $1", lines)
        self.assertEqual(lines[-1], "M2")
        # The main spindle is stopped before it is the C axis, the live one before it is a spindle again.
        self.assertLess(lines.index("M5"), lines.index("M428"))
        self.assertLess(lines.index("M5 $1"), lines.index("M429"))
        on = axes(**HAAS_AXES)
        plan = job(*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((0,))), on=on).plan()
        lines = plan.post(haas()).text.splitlines()
        self.assertEqual((lines[0], lines[1], lines[-2], lines[-1]), ("%", "O01501", "M30", "%"))
        for word in ("M154", "P2000 M133", "M14", "M15", "M135", "M155", "T0505"):
            self.assertIn(word, lines)
        # Software that engages the C axis by itself has no word for it.
        lines = plan.post(haas(c_axis_codes=None)).text.splitlines()
        self.assertFalse({"M154", "M155"} & set(lines))

    def test_one_wrong_mode_word_is_caught(self):
        def refused(plan, machine, message, **methods):
            """The same post but for the methods given; its program must not pass."""
            base = type(machine)
            post = type("Wrong", (base.post,), methods)
            wrong = type("WrongMachine", (base,), dict(post=post))
            other = object.__new__(wrong)
            other.__dict__.update(machine.__dict__)
            plan.post(machine)
            with self.assertRaisesRegex(ValueError, message):
                post_mill_turn(plan, other)

        plan = job(*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,)))).plan()
        # M429 where M428 belongs: the spindle stays a spindle.
        refused(plan, linuxcnc(), "spindle_mode", spindle_mode=lambda self, mode: ["M429"])
        # The live spindle's M3 without its $1 starts the main spindle.
        refused(plan, linuxcnc(), "C axis", live_spindle=lambda self, live: ["M3 S2000"] if live["rpm"] else ["M5 $1"])
        # The brake's release where it should set.
        refused(plan, linuxcnc(), "clamp", clamp_code=lambda self, on: "M111" if on else "M110")
        # A minute's feed where the block's time is meant.
        line = trace("line", "face", [[(-9, 5), (11, 5)]], 0, -1, 3, Face(path="joints"))
        plan = job(*turned(), line).plan()
        refused(plan, linuxcnc(), "feed per minute|broken|time", inverse_time="G94")
        # Haas: G112 left out, and G113 left out.
        on = axes(**HAAS_AXES)
        plan = job(*turned(), trace("line", "face", [[(-9, 5), (11, 5)]], 0, -1, 3, Face(path="polar")), on=on).plan()
        base = HAAS.HaasMillTurnPost.interpolate

        def without(word):
            return lambda self, before, after: [w for w in base(self, before, after) if w != word]

        refused(plan, haas(), "interpolation", interpolate=without("G112"))
        refused(plan, haas(), "interpolation", interpolate=without("G113"))

    def test_a_line_on_the_face_by_c_and_x_is_on_the_line(self):
        line = trace("line", "face", [[(-9, 5), (11, 5)]], 0, -1, 3, Face((30,), path="joints"))
        plan = job(*turned(), line).plan()
        text = plan.post(linuxcnc()).text
        # Read here: X a diameter, C degrees, G93's F the reciprocal of a block's minutes; the work turned by C about
        # +Z sees the tool turned back by C. Every block's path stays within the tolerance of the line, drawn 5 from
        # the axis in the face's frame, which stands at 30 degrees.
        state, cutting, minutes, points = dict(X=0.0, Z=0.0, C=0.0), False, 0.0, []
        for block in text.splitlines():
            if block in ("G93", "G94"):
                cutting = block == "G93"
            before = dict(state)
            state.update({k: v for k, v in words(block).items() if k in state})
            if cutting and block.startswith("G1"):
                minutes += 1 / words(block)["F"]
                for k in range(21):
                    x, c = (before[a] + k / 20 * (state[a] - before[a]) for a in "XC")
                    angle = math.radians(-c - 30)
                    points.append((x / 2 * math.cos(angle), x / 2 * math.sin(angle)))
        self.assertGreater(len(points), 40)
        self.assertLess(max(abs(y - 5) for _, y in points), 0.0052)
        self.assertAlmostEqual(points[0][0], -9, delta=0.001)
        self.assertAlmostEqual(points[-1][0], 11, delta=0.001)
        # 20 mm at 300 mm/min.
        self.assertAlmostEqual(minutes, 20 / 300, delta=2e-3 * 20 / 300)

    def test_the_polar_mode_writes_the_face_in_x_and_y(self):
        on = axes(**HAAS_AXES)
        square = [[(-5, -5), (5, -5), (5, 5), (-5, 5), (-5, -5)]]
        plan = job(*turned(), trace("square", "face", square, 0, -1, 3, Face(path="polar")), on=on).plan()
        lines = plan.post(haas()).text.splitlines()
        inside = lines[lines.index("G112") + 1 : lines.index("G113")]
        self.assertFalse(any("C" in words(line) for line in inside))
        corners = [(words(line).get("X"), words(line).get("Y")) for line in inside if line.startswith("G1")]
        # X is a radius here, and only what changes is written.
        for corner in ((5, None), (None, 5), (-5, None), (None, -5)):
            self.assertIn(corner, corners)
        # C stands at zero when the mode begins, and the brake is off.
        before = lines[: lines.index("G112")]
        self.assertEqual([words(line)["C"] for line in before if "C" in words(line)][-1], 0)
        self.assertNotIn("M14", before)

    def test_a_bolt_circle_on_the_face(self):
        self.assertEqual(len(bolt_circle(4, 14)), 4)
        centers = bolt_circle(3, 12, start_deg=90)
        self.assertAlmostEqual(centers[0][0], 0)
        self.assertAlmostEqual(centers[0][1], 6)
        self.assertAlmostEqual(centers[1][1], -3)
        for machine, on in ((linuxcnc(), None), (haas(), axes(**HAAS_AXES))):
            with self.subTest(machine.name):
                drilled = hole("bolts", "face", centers, -4, Face(), clearance=5)
                plan = job(*turned(), drilled, on=on).plan()
                lines = plan.post(machine).text.splitlines()
                # Each hole is brought under the tool by C, 6 from the axis (X 12), and drilled along Z.
                places = {round(words(line)["C"]) % 360 for line in lines if "C" in words(line)}
                self.assertTrue({270, 150, 30} <= places, places)
                self.assertEqual(sum(words(line).get("X") == 12 for line in lines), 1)
                self.assertEqual(sum(line.startswith("G1 Z-4") for line in lines), 3)
                self.assertAlmostEqual(plan.ray("z", (0.25, 6.25))[0][-1][1], -4, delta=0.01)

    def test_a_tapped_cross_hole(self):
        drilled = hole("tap-drill", "cross", ((0, -10),), -4, Radial((0,)))
        for hand, linux, haas_code in (("right", "M3 S500 $1", "G195"), ("left", "M4 S500 $1", "G196")):
            tapped = Mill(
                Tapping(
                    "tap-m6",
                    "tap",
                    ((0, -10),),
                    pitch_mm=1,
                    depth_z_mm=0,
                    clearance_z_mm=25,
                    spindle_rpm=500,
                    tool_number=6,
                    length_register=6,
                    coolant="flood",
                    hand=hand,
                ),
                Radial((0,)),
            )
            with self.subTest(hand=hand, control="LinuxCNC"):
                lines = job(*turned(), drilled, tapped).plan().post(linuxcnc()).text.splitlines()
                self.assertIn(linux, lines)
                self.assertIn("G33.1 X0 K1 $1", lines)
            with self.subTest(hand=hand, control="Haas"):
                on = axes(**HAAS_AXES)
                lines = job(*turned(), drilled, tapped, on=on).plan().post(haas()).text.splitlines()
                k = lines.index(f"{haas_code} X0. F1.")
                self.assertEqual((lines[k - 1], lines[k + 1], lines[k + 2]), ("G99", "G80", "G98"))
                self.assertIn("S500", lines)

    def test_engraving_wrapped_round_the_diameter(self):
        # Half round the 30 mm diameter (15 pi of arc) and 4 along it toward the chuck, 0.2 deep.
        half = 15 * math.pi
        plan = job(*turned(), Mill(WrappedLine((28, 0), (32, half)), Round())).plan()
        lines = plan.post(linuxcnc()).text.splitlines()
        cut = [line for line in lines if line.startswith("G1") and "C" in words(line)]
        # One block of X, Z and C, however many moves the plan wrote it as: C from 0 to -180.
        self.assertEqual(len(cut), 1)
        self.assertAlmostEqual(words(cut[0])["C"], -180, places=3)
        self.assertEqual(words(cut[0])["Z"], -32)
        # The Haas mode maps it on the cylinder: half its circumference of Y.
        on = axes(**HAAS_AXES)
        mapped = Round("cylindrical", cylinder_radius_mm=15)
        plan = job(*turned(), Mill(WrappedLine((28, 0), (32, half)), mapped), on=on).plan()
        lines = plan.post(haas()).text.splitlines()
        self.assertIn("G107 Y0. C0. Q30.", lines)
        cut = next(line for line in lines if line.startswith("G1") and "Z-32." in line)
        # Positive C is against the part's angles here, and Y with C.
        self.assertAlmostEqual(words(cut)["Y"], -half, places=2)
        self.assertEqual(lines.count("G107"), 1)
        # Which way Y turns C is not in the manual: it has to be declared.
        with self.assertRaisesRegex(ValueError, "cylinder_y_positive"):
            plan.post(haas(cylinder_y_positive=None))
        with self.assertRaisesRegex(ValueError, "cylinder_radius_mm"):
            Round("cylindrical").to_dict()

    def test_flats_and_polygons_need_y(self):
        options = dict(
            top_radius_mm=10,
            z_mm=(-8, 6),
            stepdown_mm=1,
            stepover_mm=4,
            clearance_z_mm=22,
            feed_mm_min=300,
            plunge_mm_min=100,
            spindle_rpm=3000,
            tool_number=7,
            length_register=7,
            coolant="flood",
        )
        tool = TOOLS[2].tool
        hexagon = polygon("hexagon", tool, sides=6, across_flats_mm=18, **options)
        self.assertEqual(hexagon.at.angles_deg, (0, 60, 120, 180, 240, 300))
        self.assertEqual(hexagon.op.floor_z_mm, 9)
        with self.assertRaisesRegex(ValueError, "no Y axis"):
            job(*turned(), flat("one", tool, angles_deg=(0,), distance_mm=9, **options)).plan()
        on = axes(y_travel_mm=(-40, 40))
        plan = job(*turned(), hexagon, on=on).plan()
        # Across the flats at 0 and 180 degrees: 18.
        possible, _ = plan.ray("x", (0.25, -4.25))
        self.assertAlmostEqual(possible[0][0], -9, delta=0.36)
        self.assertAlmostEqual(possible[0][1], 9, delta=0.36)
        # Behind them the shaft is round.
        self.assertAlmostEqual(plan.ray("x", (0.25, -17.25))[0][0][1], 10, delta=0.05)
        posted = plan.post(linuxcnc(on))
        self.assertLess(posted.furthest_mm, 0.005)
        self.assertTrue(any("Y" in words(line) for line in posted.text.splitlines()))

    def test_turning_follows_milling_and_posts(self):
        face, rough, finish = turned()
        plan = job(face, rough, hole("cross-hole", "cross", ((0, -10),), -12, Radial((0,))), finish).plan()
        text = plan.post(linuxcnc()).text
        lines = text.splitlines()
        self.assertLess(lines.index("M429"), len(lines) - 1 - lines[::-1].index("T1 M6"))
        self.assertEqual(plan.ray("x", (0.25, -10.25))[0], ())
        carried = camlib.TurnStockSpec.from_turned(plan.turned_stock())
        self.assertAlmostEqual(carried.z_max_mm, 0)

    def test_the_tailstock_is_named_in_a_refusal(self):
        centre = RevolvedBody("the tailstock", (((-1, 9), (0, 5.77)), ((9, 50), (12, 12))))
        line = trace("line", "face", [[(-4, 0), (4, 0)]], 0, -1, 3, Face())
        with self.assertRaisesRegex(ValueError, "the tailstock"):
            job(*turned(), line, on=axes(bodies=(centre,))).plan()

    def test_a_haas_lathe_refuses_what_its_manual_rules_out(self):
        on = axes(**HAAS_AXES)
        # C and X together at a feed: no word for the block's time.
        line = [[(-9, 5), (11, 5)]]
        plan = job(*turned(), trace("line", "face", line, 0, -1, 3, Face(path="joints")), on=on).plan()
        with self.assertRaisesRegex(ValueError, "polar or cylindrical mode"):
            plan.post(haas())
        # Across the spindle's centre in G112.
        with self.assertRaisesRegex(ValueError, "never cross the spindle centerline"):
            job(*turned(), trace("line", "face", [[(-9, 0), (9, 0)]], 0, -1, 3, Face(path="polar")), on=on).plan()

    def test_a_machine_says_what_it_leaves_open(self):
        with self.assertRaisesRegex(ValueError, "WRAPPED_ROTARY"):
            linuxcnc(wrapped_rotary=True)
        with self.assertRaisesRegex(ValueError, "independent_rapids"):
            haas(axes())
        with self.assertRaisesRegex(ValueError, "axes are not"):
            job(shaft_flat()).plan().post(linuxcnc(axes(x_travel_mm=(-10, 60))))

    def test_the_job_is_plain_json(self):
        data = job(*turned(), shaft_flat()).to_dict()
        read = json.loads(json.dumps(data, allow_nan=False))
        self.assertEqual([o["kind"] for o in read["operations"]], ["turn", "turn", "turn", "centreline"])
        self.assertEqual(read["turning"]["operations"], [])
        with self.assertRaisesRegex(ValueError, "a mill-turn operation is"):
            job("cross-hole").to_dict()


if __name__ == "__main__":
    unittest.main()
