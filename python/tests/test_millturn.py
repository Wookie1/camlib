"""Mill-turn (#15) through the Python API: a shaft turned, cross drilled, tapped, flatted, milled on its face and
engraved round its diameter in one job; posted for LinuxCNC (C a rotary axis) and for a Haas lathe (G112, G107), read
back, and refused when one mode word is wrong. Positions are checked here from the words of the program by arithmetic
of the test's own."""

from dataclasses import replace
import importlib.util
import json
import itertools
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import camlib
from camlib import machine as crash
from camlib.millturn import (
    CAxis,
    CentrelinePasses,
    CrashModel,
    Face,
    LatheAxes,
    LiveTool,
    Mill,
    MillTurnJob,
    Radial,
    RevolvedBody,
    Round,
    SpindleAxis,
    Turret,
    bolt_circle,
    flat,
    polygon,
    post_mill_turn,
)
from camlib.operations import Contour, Drilling, FineBore, Reaming, Tapping, Trace, TraceLine, TracePath
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.playback import Cursor, Player, RecordedRun
from camlib.simulation import SimulationError
from camlib.tools import BoringBar, Cutter, HolderSection, ToolAssembly
from camlib.turning import TurnToolChange
from test_deep_levels import mill as deep_mill, pocket_part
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
    if "crash_model" not in changes:
        # The machine model calibrates every tool. Without one the job says how far apart their tips are.
        values["tool_change"] = TurnToolChange.carriage_kept(tip_within_mm=(5, 10))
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


def wrapped_line(start, end):
    """A straight engraving on the 30 mm diameter, drawn on the unwrapped cylinder: x along the spindle toward the
    chuck, y round the part."""
    drawn = trace("mark", TOOLS[4].tool, [[start, end]], 0, -0.2, 7, None, stepdown=0.5).op
    return camlib.Wrap(drawn, SpindleAxis(), radius_mm=15, stock_radius_mm=20, tolerance_mm=0.002)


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


def shaft_job():
    """The benchmark's shaft: turned, then a cross hole and a flat with live tools, then finished."""
    face, rough, finish = turned()
    cross = hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,)))
    return job(face, rough, cross, shaft_flat(), finish)


def hexagon_job():
    """A hexagon 18 across flats on the end of the shaft, 5 deep, by an axial end mill without a Y axis: C turns the
    work and X follows, so each side is a line of blocks."""
    corner = 9 / math.cos(math.pi / 6)
    corners = [(corner * math.cos(a), corner * math.sin(a)) for a in (math.radians(30 + 60 * k) for k in range(6))]
    region = PlanarRegion("hexagon", (Component(Boundary.polygon(corners)),))
    sides = Mill(
        Contour(
            "hexagon",
            "hexmill",
            region,
            floor_z_mm=-5,
            stepdown_mm=2.5,
            clearance_z_mm=5,
            feed_mm_min=300,
            plunge_mm_min=100,
            spindle_rpm=3000,
            tool_number=10,
            length_register=10,
            coolant="flood",
        ),
        Face(path="joints"),
    )
    return job(*turned(), sides, live_tools=(*TOOLS, LiveTool(mill("hexmill", 10), 10, 10, "axial")))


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


# Where each tool of the job is on a turret whose axis is parallel to the spindle's: its tip from the turret's middle,
# and the turret's angle with it at work.
STATIONS = dict(
    cnmg=((100, 0, 0), 0),
    cross=((100, 0, 0), 60),
    tap=((100, 0, 0), 120),
    keymill=((100, 0, 0), 180),
    face=((100, 0, 55), 240),
    engraver=((100, 0, 0), 300),
)


def lathe(on, start, stations=STATIONS, first="cnmg", offsets=None):
    """A synthetic lathe: a chuck 90 square on C, a tailstock well back, and an 80 square turret."""
    offsets = offsets or {"cnmg": 1, **{t.tool.id: t.offset for t in TOOLS}}
    gauge = stations[first][0]

    def body(component, mount, low, high):
        return crash.MachineBody(component, component, mount, (crash.Box(low, high),), {})

    return CrashModel(
        crash.MachineModel(
            version=1,
            units="mm",
            id="synthetic-mill-turn",
            revision="1",
            process="turning",
            axes=(crash.Axis("head", -500, 500), crash.Axis("fixed", 0, 0), crash.Axis("head", -500, 500)),
            work_offset=1,
            work_to_machine=camlib.WorkFrame(),
            work_error_min_mm=(0, 0, 0),
            work_error_max_mm=(0, 0, 0),
            initial_axes_mm=(start[0] + gauge[0], 0, start[1] + gauge[2]),
            initial_tool=first,
            rapid_mode="axis_independent" if on.independent_rapids else "linear",
            controller_reference="synthetic controller, exact stop",
            tools=tuple(crash.ToolCalibration(tool, offsets[tool], (), g, g) for tool, (g, _) in stations.items()),
            bodies=(
                body("chuck", crash.RotaryMount("C"), (-45, -45, -120), (45, 45, -50)),
                body("turret", "head", (-40, -40, -15), (40, 40, 15)),
                body("tailstock", "fixed", (-30, -30, 200), (30, 30, 300)),
            ),
            absent_components={
                name: "synthetic lathe without one"
                for name in ("other_tools", "quill", "steady_rest", "bed", "enclosure")
            },
            allowed_contacts=(),
            tool_change_routes={},
            program_end_route_mm=(),
            options=crash.MachineCheckOptions(1e-5, 0.05, 20_000_000, 16, camlib.StockContactOptions()),
            kinematics=on.kinematics("radial"),
        ),
        Turret(axis=(0, 0, 1), point_mm=(0, 0, 0), stations_deg={tool: angle for tool, (_, angle) in stations.items()}),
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

    def test_every_program_says_its_path_mode_and_is_refused_without_it(self):
        # A Haas rounds a corner by up to Setting 85 without G61 (96-8910 rev. T, p. 328 and 452), and LinuxCNC blends
        # in G64: the path that was checked is the programmed one.
        def moves(line):
            return line.split()[0] in ("G0", "G1", "G2", "G3", "G32", "G33", "G33.1", "G95", "G195")

        face, rough, finish = turned()
        drilled = hole("cross-hole", "cross", ((0, -10),), -12, Radial((0,)))
        on = axes(**HAAS_AXES)
        square = [[(-5, -5), (5, -5), (5, 5), (-5, 5), (-5, -5)]]
        polar = trace("square", "face", square, 0, -1, 3, Face(path="polar"))
        for machine, plan, times in (
            (haas(), job(*turned(), drilled, polar, on=on).plan(), 1),
            # Said again after the configuration's own blocks, which may leave another mode behind.
            (linuxcnc(), job(face, rough, drilled, finish).plan(), 3),
        ):
            with self.subTest(machine.name):
                lines = plan.post(machine).text.splitlines()
                self.assertEqual(lines.count("G61"), times)
                self.assertFalse(any("G64" in line.split() for line in lines))
                self.assertLess(lines.index("G61"), next(i for i, line in enumerate(lines) if moves(line)))
                for i in (i for i, line in enumerate(lines) if line in ("M428", "M429")):
                    self.assertEqual(lines[i + 1], "G61")
                # Without one of them, or with the blending mode in its place, the program is not read.
                for n in range(times):
                    at = [i for i, line in enumerate(lines) if line == "G61"][n]
                    for text in ([], ["G64"]):
                        decoder = machine.decoder(machine, (40, 0, 20))
                        with self.assertRaisesRegex(ValueError, "moves without G61|G64"):
                            for line in [*lines[:at], *text, *lines[at + 1 :]]:
                                decoder.read(line)
                # As posted it is, line by line.
                decoder = machine.decoder(machine, (40, 0, 20))
                for line in lines:
                    decoder.read(line)
                self.assertTrue(decoder.ended)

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
                # (By the word: turning passes to beyond Z -40 begin with the same letters.)
                drills = [line for line in lines if line.startswith("G1") and words(line).get("Z") == -4]
                self.assertEqual(len(drills), 3)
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
        plan = job(*turned(), Mill(wrapped_line((28, 0), (32, half)), Round())).plan()
        lines = plan.post(linuxcnc()).text.splitlines()
        cut = [line for line in lines if line.startswith("G1") and "C" in words(line)]
        # One block of X, Z and C, however many moves the plan wrote it as: C from 0 to -180.
        self.assertEqual(len(cut), 1)
        self.assertAlmostEqual(words(cut[0])["C"], -180, places=3)
        self.assertEqual(words(cut[0])["Z"], -32)
        # The Haas mode maps it on the cylinder: half its circumference of Y.
        on = axes(**HAAS_AXES)
        mapped = Round("cylindrical", cylinder_radius_mm=15)
        plan = job(*turned(), Mill(wrapped_line((28, 0), (32, half)), mapped), on=on).plan()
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

    def test_an_arc_is_written_only_where_its_words_make_a_circle(self):
        # Part of a ring engraved on the diameter with C held: its centre and its ends fall between the words of three
        # decimals. An arc whose ends are 0.001 mm apart in radius was written, and refused as the program was run again.
        tool, on = TOOLS[4].tool, axes(y_travel_mm=(-40, 40))
        start = (3.3 * math.cos(math.radians(20)), -9.1234 + 3.3 * math.sin(math.radians(20)))
        arcs = tuple(camlib.TraceArc((0, -9.1234), sweep) for sweep in (73, 41.7, 102.9))
        ring = trace("ring", tool, [[start]], 10, 9.6, 25, Radial((180,)))
        ring = replace(ring, op=replace(ring.op, paths=(TracePath(start, arcs),)))
        plan = job(*turned(), ring, on=on).plan()
        planned = [e["block"]["curve"] for e in plan.events if e["kind"] == "block"]
        self.assertGreaterEqual(sum(c["kind"] == "arc" for c in planned), 3)
        for machine in (linuxcnc(on, decimals=3), linuxcnc(on, decimals=4)):
            with self.subTest(decimals=machine.decimals):
                posted = plan.post(machine)
                self.assertLess(posted.furthest_mm, 0.005)
                at, near = {"Y": 0.0, "Z": 0.0}, 0
                for line in posted.text.splitlines():
                    said = {w[0]: float(w[1:]) for w in line.split() if w[0] in "YZJK"}
                    to = {axis: said.get(axis, at[axis]) for axis in "YZ"}
                    if line.split()[0] in ("G2", "G3") and "J" in said:
                        centre = at["Y"] + said["J"], at["Z"] + said["K"]
                        ends = [math.hypot(p["Y"] - centre[0], p["Z"] - centre[1]) for p in (at, to)]
                        self.assertLess(abs(ends[0] - ends[1]), 1e-5, line)
                    if line.startswith(("G1", "G2", "G3")) and "Y" in said:
                        self.assertAlmostEqual(math.hypot(to["Y"], to["Z"] + 9.1234), 3.3, delta=0.005)
                        near += 1
                    at = to
                self.assertGreater(near, 2)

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

    def test_a_haas_speed_above_an_earlier_g50_lifts_it_first(self):
        # "The control will not allow the spindle to exceed the S address value" of the last G50, G96 or not
        # (96-8910 rev. T, p. 326): a drill after a cut held to 1500 rpm would run at 1500.
        post = object.__new__(HAAS.HaasMillTurnPost)
        post.machine = SimpleNamespace(max_spindle_rpm=4000, output_units="mm")
        post.limit_rpm, post.surface = None, False
        steady = dict(direction="cw", rpm=1200)
        self.assertEqual(post.on_spindle(steady), ["G97 S1200 M3"])
        cut = dict(m_min=200, max_rpm=1500, direction="cw")
        self.assertEqual(post.on_surface_speed(cut), ["G50 S1500", "G96 S200 M3"])
        self.assertEqual(post.on_spindle(dict(steady, rpm=2400)), ["G97", "G50 S4000", "G97 S2400 M3"])
        self.assertEqual(post.on_spindle(dict(steady, rpm=3000)), ["G97 S3000 M3"])
        self.assertEqual(post.on_surface_speed(cut), ["G50 S1500", "G96 S200 M3"])
        self.assertEqual(post.on_spindle(steady), ["G97 S1200 M3"])
        # Read back, a program that leaves the limit in force is refused.
        decoder = object.__new__(HAAS.HaasMillTurnDecoder)
        decoder.machine = SimpleNamespace(c_axis_codes=("M154", "M155"), output_units="mm")
        decoder.css, decoder.css_limit, decoder.c_axis = None, 1500.0, False
        self.assertEqual(decoder.spindle(["G97", "M3"], {"S": 1200.0}, None)[0]["rpm"], 1200)
        with self.assertRaisesRegex(ValueError, "held to the last G50 S .1500.: S2400 is above it"):
            decoder.spindle(["G97", "M3"], {"S": 2400.0}, None)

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

    def test_the_polar_mode_goes_round_the_centre(self):
        # A pocket whose rows run over the spindle's centre: the tool goes round it where it has room, cuts all that
        # the straight row cuts and nothing beyond the pocket, and the Haas post reads its program back (#746).
        def shape(*points):
            return PlanarRegion("r", (Component(Boundary.polygon(points)),))

        def hexagon(radius):
            return shape(*((radius * math.cos(k * math.pi / 3), radius * math.sin(k * math.pi / 3)) for k in range(6)))

        cut = dict(feed_mm_min=300, plunge_mm_min=100, spindle_rpm=3000, coolant="flood")
        cut.update(tool_number=8, length_register=8)

        def pocket(region, stepover, **more):
            return camlib.Pocket("wide", "face", region, 0, -3, 1.5, stepover, 5, **cut, **more)

        class Beside:
            """An operation that keeps out of an area, as the engine reads it."""

            def __init__(self, op, area, top):
                self.op, self.id, self.tool = op, op.id, op.tool
                self.limits = camlib.Limits(avoid=(camlib.AvoidArea(area, top),))

            def to_dict(self):
                return dict(self.op.to_dict(), limits=self.limits.to_dict())

        helix = camlib.HelicalEntry(1)
        slot = shape((-12, -3), (12, -3), (12, 3), (-12, 3))
        clamp = shape((-14, -6), (-3.5, -6), (-3.5, 6), (-14, 6))
        for name, operation in (
            ("hexagon", pocket(hexagon(10), 1.5)),
            ("hexagon, wider rows", pocket(hexagon(10), 2)),
            ("slot", pocket(slot, 2)),
            ("conventional", pocket(slot, 2, boundary_clockwise=True)),
            ("beside a clamp", Beside(pocket(slot, 2), clamp, 2)),
            ("allowance", pocket(shape((-6, -4), (12, -4), (12, 4), (-6, 4)), 1.5, radial_allowance_mm=0.2)),
            # Little wider than the cutter: the helix starts on the centre, and rows turn there.
            ("tight", pocket(shape((-2.5, -2.5), (2.5, -2.5), (2.5, 2.5), (-2.5, 2.5)), 1.5, entry=helix)),
            ("facing", camlib.Facing("wide", "face", -0.5, 0.5, 2.5, 5, edge_overlap_mm=0.4, **cut)),
        ):
            with self.subTest(name):

                def plan(path, on):
                    return job(*turned(), Mill(operation, Face((0,), path)), on=on).plan()

                polar = plan("polar", axes(**HAAS_AXES))
                straight = plan("indexed", axes(y_travel_mm=(-30, 30)))
                blocks = [e["block"] for e in polar.events if e["kind"] == "block"]
                blocks = [b for b in blocks if b["operation"] == "wide"]
                self.assertTrue(any(self.about_the_centre(b["curve"]) for b in blocks if b["kind"] == "cut"))
                # 300 mm/min and a C axis of 100 turns a minute: from half a millimetre on C keeps up. The helix of the
                # tight pocket is a quarter of a millimetre in radius: half of that is left of it.
                self.assertGreater(min(self.nearest(b["curve"]) for b in blocks), 0.12 if name == "tight" else 0.47)
                for x in range(-24, 25):
                    for y in range(-24, 25):
                        at = (x / 2 + 0.25, y / 2 + 0.25)
                        (_, one), (_, other) = polar.ray("z", at)[0][-1], straight.ray("z", at)[0][-1]
                        self.assertAlmostEqual(one, other, delta=1e-6, msg=f"{at}")
                polar.post(haas())

    @staticmethod
    def points(curve, count=60):
        """Places along a line, or a circle square to Z."""
        a, b = curve["start"], curve["end"]
        for k in range(count + 1):
            s = k / count
            if curve["kind"] == "line":
                yield tuple(p + s * (q - p) for p, q in zip(a, b))
            else:
                c = curve["center"]
                angle = math.atan2(a[1] - c[1], a[0] - c[0]) + s * curve["sweep_rad"]
                radius = math.hypot(a[0] - c[0], a[1] - c[1])
                yield (c[0] + radius * math.cos(angle), c[1] + radius * math.sin(angle), a[2] + s * (b[2] - a[2]))

    def nearest(self, curve):
        """How near a path on the face comes to the spindle's centre."""
        return min(math.hypot(x, y) for x, y, _ in self.points(curve))

    @staticmethod
    def about_the_centre(curve):
        return curve["kind"] != "line" and math.hypot(*curve["center"][:2]) < 1e-9

    def test_a_move_too_short_to_write_leaves_its_feed_to_the_next(self):
        # Its feed counted as said, and the program ran on at the one before (#746).
        def block(start, end, feed, **circle):
            curve = dict(kind="arc" if circle else "line", start=start, end=end, **circle)
            return dict(kind="link", operation="o", curve=curve, c_rad=(0, 0), feed_mm_min=feed, seconds=1)

        moves = [
            block((10, 0, 0), (8, 0, 0), 2500),
            block((8, 0, 0), (8.0001, 0, 0), 200),
            block((8.0001, 0, 0), (6, 2, 0), 200, center=(6, 0, 0), plane="xy", sweep_rad=math.pi / 2),
            block((6, 2, 0), (6, 2.0001, 0), 300),
            block((6, 2.0001, 0), (4, 2, 0), 300),
        ]
        for machine in (linuxcnc(), haas()):
            for mode in ("joints", "polar") if machine.name == "ST" else ("joints",):
                with self.subTest(machine.name, mode=mode):
                    post = machine.post(machine, None)
                    post.interpolation = dict(mode=mode)
                    feeds = [words(line)["F"] for move in moves for line in post.block(move) if "F" in words(line)]
                    self.assertEqual(feeds, [2500, 200, 300])

    def test_the_polar_mode_moves_through_the_air_round_the_centre(self):
        # Work on the far side only: the way there and back passes over the centre, in the air (#746).
        on = axes(**HAAS_AXES)
        line = trace("line", "face", [[(-14, 0), (-6, 0)]], 0, -1, 3, Face(path="polar"))
        plan = job(*turned(), line, on=on).plan()
        blocks = [e["block"] for e in plan.events if e["kind"] == "block" and e["block"]["operation"] == "line"]
        self.assertGreater(min(self.nearest(b["curve"]) for b in blocks), 0.4)
        round_it = [b for b in blocks if self.about_the_centre(b["curve"])]
        self.assertTrue(round_it)
        self.assertTrue(all(b["kind"] == "rapid" for b in round_it))
        plan.post(haas())

    def test_what_the_polar_mode_refuses_on_the_centre_runs_by_c_and_x(self):
        # The refusal's advice, followed on a lathe without a Y axis: where C held is refused, it names this path too.
        works = {
            "across": lambda at: trace("p", "face", [[(-9, -9), (9, 9)]], 0, -1, 3, at),
            "bent": lambda at: trace("p", "face", [[(-9, 0), (0, 0), (0, 9)]], 0, -1, 3, at),
            "holes": lambda at: hole("p", "face", [(0, 0), (9, 0), (0, 9)], -1, at, clearance=5),
        }
        # X passes the centre far enough, or hardly: there the tool stops on the axis and C turns the work under it.
        for (name, work), x in itertools.product(works.items(), (-30, -1)):
            with self.subTest(name, x=x):
                on = axes(**HAAS_AXES, x_travel_mm=(x, 60))
                says = "a hole lies on" if name == "holes" else "a cut passes"
                with self.assertRaisesRegex(ValueError, f'{says} the spindle.*path="joints"'):
                    job(*turned(), work(Face(path="polar")), on=on).plan()
                with self.assertRaisesRegex(
                    ValueError, "needs a Y axis.*the joints path" if x < -9 else "outside its travel|needs a Y axis"
                ):
                    job(*turned(), work(Face(path="indexed")), on=on).plan()
                plan = job(*turned(), work(Face(path="joints")), on=on).plan()
                self.assertAlmostEqual(plan.ray("z", (0.25, 0.25))[0][-1][1], -1, delta=1e-4)
                text = plan.post(haas(on)).text
                # The work turned under the tool on the axis, on a control without inverse time: C alone, by rapid.
                turned_there = [
                    e["block"] for e in plan.events if e["kind"] == "block" and e["block"]["kind"] == "link"
                ]
                self.assertEqual(len(turned_there), int(name == "bent" or name == "across" and x == -1))
                for block in turned_there:
                    self.assertEqual((block["curve"]["start"], block["feed_mm_min"]), (block["curve"]["end"], None))
                    self.assertRegex(text, r"(?m)^G0 C-?\d+\.\d*$")

    def test_a_cut_through_the_centre_runs_with_c_held(self):
        # Straight through along X, on a lathe without a Y axis.
        line = [[(-9, 0), (9, 0)]]
        for on, machine in ((axes(**HAAS_AXES), haas), (axes(), linuxcnc)):
            plan = job(*turned(), trace("line", "face", line, 0, -1, 3, Face(path="indexed")), on=on).plan()
            plan.post(machine())
            for x in (-8, 0, 8):
                self.assertAlmostEqual(plan.ray("z", (x + 0.25, 0.25))[0][-1][1], -1, delta=1e-4)

    def test_a_machine_says_what_it_leaves_open(self):
        with self.assertRaisesRegex(ValueError, "WRAPPED_ROTARY"):
            linuxcnc(wrapped_rotary=True)
        with self.assertRaisesRegex(ValueError, "independent_rapids"):
            haas(axes())
        with self.assertRaisesRegex(ValueError, "axes are not"):
            job(shaft_flat()).plan().post(linuxcnc(axes(x_travel_mm=(-10, 60))))

    def test_a_hexagon_is_milled_by_turning_c(self):
        plan = hexagon_job().plan()
        cuts = [e["block"] for e in plan.events if e["kind"] == "block" and e["block"]["kind"] == "cut"]
        self.assertGreater(len(cuts), 12)
        # The hexagon's sides are 9 from the axis and 2 x 9 tan 30 long.
        half = 9 * math.tan(math.pi / 6)
        for block in cuts:
            (x0, y0, _), (x1, y1, _) = block["curve"]["start"], block["curve"]["end"]
            self.assertEqual((y0, y1), (0, 0))
            for k in range(21):
                # The work turned by C sees the tool at -C. The nearest side is the one its direction is within 30
                # degrees of. The cutter, 5 in radius, touches the hexagon all the way round: beside a side its centre
                # is 14 from the axis across it; round a corner it is 5 from the corner, 9 / cos 30 + 5 = 15.392 from
                # the axis, which is only 13.330 across either side and cuts nothing.
                x, c = (a + k / 20 * (b - a) for a, b in ((x0, x1), block["c_rad"]))
                off = (-c + math.pi / 6) % (math.pi / 3) - math.pi / 6
                across, beside = x * math.cos(off) - 9, abs(x * math.sin(off)) - half
                near = math.hypot(max(across, 0), max(beside, 0))
                # The contour's own 0.01 and the blocks' 0.005.
                self.assertAlmostEqual(near, 5, delta=0.01 + 0.005 + 1e-6)
        possible, certain = plan.ray("x", (0.25, -2.25))
        self.assertAlmostEqual(possible[0][0], -9, delta=0.36)
        self.assertAlmostEqual(certain[0][1], 9, delta=0.36)
        self.assertLess(plan.post(linuxcnc()).furthest_mm, 0.005)

    def test_tapped_holes_on_the_face(self):
        tools = (*TOOLS, LiveTool(mill("facetap", 4, 20, 30), 10, 10, "axial"))
        centers = bolt_circle(2, 12)
        drilled = hole("tap-drill", "face", centers, -8, Face(), clearance=5)
        for hand, linux, haas_code in (("right", "M3 S500 $1", "G95"), ("left", "M4 S500 $1", "G186")):
            tapped = Mill(
                Tapping(
                    "tap-m6",
                    "facetap",
                    centers,
                    pitch_mm=1,
                    depth_z_mm=-6,
                    clearance_z_mm=5,
                    spindle_rpm=500,
                    tool_number=10,
                    length_register=10,
                    coolant="flood",
                    hand=hand,
                ),
                Face(),
            )
            with self.subTest(hand=hand, control="LinuxCNC"):
                plan = job(*turned(), drilled, tapped, live_tools=tools).plan()
                lines = plan.post(linuxcnc()).text.splitlines()
                self.assertIn(linux, lines)
                # One cycle a hole, each brought to X 6 by C.
                self.assertEqual(lines.count("G33.1 Z-6 K1 $1"), 2)
            with self.subTest(hand=hand, control="Haas"):
                plan = job(*turned(), drilled, tapped, live_tools=tools, on=axes(**HAAS_AXES)).plan()
                lines = plan.post(haas()).text.splitlines()
                self.assertEqual(sum(line.startswith(f"{haas_code} Z-6. ") for line in lines), 2)

    def test_fine_boring_stops_the_live_spindle_and_shifts_off_the_wall(self):
        bar = BoringBar(
            "bar", diameter=7, bar_diameter=5, reach=41, overall_length=70, shank_diameter=7, insert_length=1
        )
        bar = ToolAssembly("bar", bar, stickout_mm=45, gauge_length_mm=75, holders=(HolderSection(45, 75, 6.5, 6.5),))
        across = LiveTool(bar, 10, 10, "radial")
        along = LiveTool(bar, 10, 10, "axial")

        def bored(centers, depth, clearance, edge, at):
            return Mill(
                Reaming(
                    "bore",
                    "bar",
                    centers,
                    5,
                    depth_z_mm=depth,
                    clearance_z_mm=clearance,
                    feed_mm_min=60,
                    retract_feed_mm_min=60,
                    spindle_rpm=1000,
                    tool_number=10,
                    length_register=10,
                    coolant="flood",
                    fine_bore=FineBore(shift_mm=0.5, edge_angle_deg=edge),
                ),
                at,
            )

        # Across the shaft: the edge along the spindle, so the bar goes out at Z -10.5.
        cross = hole("pilot", "cross", ((0, -10),), -12, Radial())
        drilled = (*turned(), cross, bored(((0, -10),), -11, 25, 90, Radial()))
        plan = job(*drilled, live_tools=(*TOOLS, across)).plan()
        machine = linuxcnc(live_orient=(30, 90), live_orient_wait_s=5)
        lines = plan.post(machine).text.splitlines()
        at = lines.index("M19 R30 Q5 $1")
        self.assertEqual(lines[at + 1 : at + 5], ["G0 Z-10.5", "G0 X50", "G0 Z-10", "M3 S1000 $1"])
        on = axes(**HAAS_AXES)
        plan = job(*drilled, live_tools=(*TOOLS, across), on=on).plan()
        lines = plan.post(haas(live_orient=(270, 90))).text.splitlines()
        at = lines.index("M219 P270.")
        self.assertEqual(lines[at + 1 : at + 5], ["G0 Z-10.5", "G0 X50.", "G0 Z-10.", "P1000 M133"])
        self.assertIn("M219 R12.5", "".join(plan.post(haas(live_orient=(12.5, 90))).text.splitlines()))
        # What the machine does not say is not guessed.
        with self.assertRaisesRegex(ValueError, "live_orient"):
            plan.post(haas())
        with self.assertRaisesRegex(ValueError, "not where this machine's live_orient"):
            plan.post(haas(live_orient=(270, -90)))

        # On the face: C brings each bore to X 6 (12 on the diameter), the edge along X, out at X 5.5 (11).
        pilots = hole("pilot", "cross", ((6, 0), (0, 6)), -8, Face(), clearance=5)
        tools = (LiveTool(TOOLS[0].tool, 5, 5, "axial"), *TOOLS[1:], along)
        plan = job(*turned(), pilots, bored(((6, 0), (0, 6)), -6, 5, 0, Face()), live_tools=tools).plan()
        lines = plan.post(linuxcnc(live_orient=(0, 0), live_orient_wait_s=5)).text.splitlines()
        self.assertEqual(lines.count("M19 R0 Q5 $1"), 2)
        for at in (i for i, line in enumerate(lines) if line.startswith("M19")):
            self.assertEqual(lines[at + 1 : at + 4], ["G0 X11", "G0 Z5", "G0 X12"])

    def test_a_new_tool_says_where_it_goes(self):
        # Its offset puts its tip somewhere else than the last one's, so an X or Z that did not change is said again.
        plan = job(*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((0,)))).plan()
        text = plan.post(linuxcnc()).text
        lines = text.splitlines()
        self.assertEqual(lines[lines.index("G43 H5") + 1], "G0 X80 Z20")
        # The first tool too: run again, the change finds the turret with the last tool's tip at the start.
        self.assertEqual(lines[lines.index("G43 H1") + 1], "G0 X80 Z20")
        base = LINUXCNC.LinuxCNCMillTurnPost

        class Wrong(base):
            def place(self, position):
                return ["G0 X80"]

        machine = linuxcnc()
        wrong = type("WrongMachine", (type(machine),), dict(post=Wrong))
        other = object.__new__(wrong)
        other.__dict__.update(machine.__dict__)
        with self.assertRaisesRegex(ValueError, "new tool's Z is not said"):
            post_mill_turn(plan, other)

    def test_the_declared_lathe_checks_the_posted_program(self):
        safe = (45, 30)
        operations = (*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,))), shaft_flat())
        for control, on in ((linuxcnc, axes()), (haas, axes(**HAAS_AXES))):
            with self.subTest(control.__name__):
                declared = lathe(on, (40, 20))
                checked = job(*operations, on=on, crash_model=declared, tool_change_position_mm=safe).plan()
                self.assertTrue(checked.report()["machine_checked"])
                posted = checked.post(control(on))
                # The way to the change position and back is in the program: 45 is 90 on the diameter.
                lines = [words(line) for line in posted.text.splitlines()]
                self.assertTrue(any(w.get("X") == 90 for w in lines))
                self.assertEqual({k: v for w in lines for k, v in w.items() if k in "XZ"}, dict(X=80, Z=20))
                with tempfile.TemporaryDirectory() as directory:
                    path = posted.export(Path(directory) / "shaft.nc")
                    self.assertEqual(path.read_text(encoding="ascii"), posted.text)
                    with self.assertRaises(FileExistsError):
                        posted.export(path)
        # Without it nothing has shown the rest of the turret clear, and there is no file.
        posted = job(*operations).plan().post(linuxcnc())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "shaft.nc"
            with self.assertRaisesRegex(ValueError, "no machine model"):
                posted.export(path)
            self.assertFalse(path.exists())
            self.assertTrue(posted.export(path, accept={"unchecked_machine"}).exists())

    def test_a_program_says_where_its_changes_leave_each_new_tool(self):
        # The turret turns where it stands (Haas 96-8910 rev. T, p. 172 and 385), so the new tip is off by the two
        # tools' offsets, and the rapid the post writes from there is checked by what the job states.
        operations = (*turned(), hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,))))
        kept, at = TurnToolChange.carriage_kept, TurnToolChange.machine_position
        for control, on in ((linuxcnc, axes()), (haas, axes(**HAAS_AXES))):
            with self.subTest(control.__name__):
                with self.assertRaisesRegex(ValueError, r"changes tools \(cnmg, cross\).*nothing says where"):
                    job(*operations, on=on, tool_change=None).plan().post(control(on))
                # One tool is where it was.
                job(*turned(), on=on, tool_change=None).plan().post(control(on))
                # The words are the same whatever is stated, and with the machine declared nothing more is asked.
                text = job(*operations, on=on).plan().post(control(on)).text
                modelled = job(*operations, on=on, crash_model=lathe(on, (40, 20))).plan().post(control(on))
                self.assertEqual(modelled.text, text)
                tools = (camlib.TurnToolSetting(cnmg(), 1, 1, carriage_to_tip_mm=(-60, -40)),)
                live = (LiveTool(TOOLS[0].tool, 5, 5, "radial", carriage_to_tip_mm=(-70, -20)),)
                exact = job(*operations, on=on, tools=tools, live_tools=live, tool_change=kept())
                self.assertEqual(exact.plan().post(control(on)).text, text)
        # Where the control goes to a place of its own first (Settings 337 to 339, p. 475) the machine says so too.
        fixed = replace(exact, tool_change=at(100, 60)).plan()
        with self.assertRaisesRegex(ValueError, "turns the turret where it stands"):
            fixed.post(haas())
        self.assertEqual(fixed.post(haas(tool_change_in_place=False)).text, text)
        with self.assertRaisesRegex(ValueError, "takes it to a place of its own"):
            exact.plan().post(haas(tool_change_in_place=False))
        with self.assertRaisesRegex(ValueError, "TurnToolChange.machine_position"):
            job(*operations, on=on, tool_change=None).plan().post(haas(tool_change_in_place=False))
        # The offsets only in the control: where a tip is there, and how far any other's can be from it.
        within = at(tip_at_mm=(60, 45), tip_within_mm=(15, 20))
        bounded = job(*operations, on=on, tool_change=within).plan()
        self.assertEqual(bounded.post(haas(tool_change_in_place=False)).text, text)
        with self.assertRaisesRegex(ValueError, "turns the turret where it stands"):
            bounded.post(haas())
        # Such a control goes there for the first tool too, whether or not another follows.
        with self.assertRaisesRegex(ValueError, "takes the turret to a place of its own for each tool change"):
            job(*turned(), on=on, tool_change=None).plan().post(haas(tool_change_in_place=False))
        beside = at(tip_at_mm=(60, -20), tip_within_mm=(45, 5))
        way = 'tool change to "cnmg".*from where the control changes tools.*tip_within_mm'
        with self.assertRaisesRegex(ValueError, way):
            job(*turned(), on=on, tool_change=beside).plan()
        with self.assertRaisesRegex(TypeError, "TurnToolChange"):
            job(*operations, tool_change="carriage_kept").plan()

    def test_a_tool_change_too_close_to_the_work_is_refused_for_every_station(self):
        # The start is 20 off the bar and 18 before its front. A tool 25 closer both ways stands in the bar.
        cross = hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,)))
        face = hole("face-hole", "face", ((5, 0),), -3, Face(), clearance=5)
        wide = TurnToolChange.carriage_kept(tip_within_mm=(25, 25))
        # Run again, the program finds its first tool that far from the last one, and a new bar.
        with self.assertRaisesRegex(ValueError, 'run again for the next part.*"cnmg".*new bar.*tip_within_mm'):
            job(*turned(), cross, tool_change=wide).plan()
        for operation, tool, station in ((cross, TOOLS[0].tool, "radial"), (face, TOOLS[3].tool, "axial")):
            with self.subTest(station):
                number = 5 if station == "radial" else 8
                settings = dict(
                    tools=(camlib.TurnToolSetting(cnmg(), 1, 1, carriage_to_tip_mm=(-60, -40)),),
                    tool_change=TurnToolChange.carriage_kept(),
                )

                def offset(radius, z):
                    return (LiveTool(tool, number, number, station, carriage_to_tip_mm=(radius, z)),)

                # The new tip at (5, -5), in the shaft of radius 10 that is turned by then.
                with self.assertRaisesRegex(ValueError, f'tool change to "{tool.id}".*stock.*carriage_to_tip_mm'):
                    job(*turned(), operation, live_tools=offset(-95, -65), **settings).plan()
                # Out at (65, 45) it is clear, and the lathe tool is at (15, -5) in the new bar when it is run again.
                with self.assertRaisesRegex(ValueError, 'run again.*"cnmg"'):
                    job(*turned(), operation, live_tools=offset(-35, -15), **settings).plan()
                job(*turned(), operation, live_tools=offset(-65, -35), **settings).plan()
                with self.assertRaisesRegex(ValueError, "LiveTool\\(carriage_to_tip_mm="):
                    job(*turned(), operation, **settings).plan()

    def test_a_long_tool_beside_the_one_that_cuts_is_named(self):
        # A drill 45 long points at the chuck 12 degrees from the turning tool, as far out on the turret: facing to the
        # centre puts its holder, 6 in radius, 20.9 from the spindle's axis over a bar of 20.
        on = axes()
        long = LiveTool(mill("long", 6, 4, 15), 10, 10, "axial")
        offsets = {"cnmg": 1, "long": 10, **{t.tool.id: t.offset for t in TOOLS}}
        stations = {**STATIONS, "long": ((100, 0, 45), 12)}
        declared = lathe(on, (40, 20), stations, offsets=offsets)
        with self.assertRaisesRegex(ValueError, "facing.*tool long"):
            job(*turned(), on=on, live_tools=(*TOOLS, long), crash_model=declared).plan()
        # The same job with it taken out.
        job(*turned(), on=on, crash_model=lathe(on, (40, 20))).plan()

    def test_a_run_is_recorded_played_back_saved_and_cancelled(self):
        face, rough, finish = turned()
        cross = hole("cross-hole", "cross", ((0, -10),), -12, Radial((90,)))
        made = job(face, rough, cross, shaft_flat(), finish, tool_change_position_mm=(45, 25))
        plan = made.plan()
        with tempfile.TemporaryDirectory() as directory:
            with made.record(directory=directory) as run:
                status = run.wait(120)
                self.assertTrue(status["finished"])
                began = [c["operation"] for c in run.operation_controls() if c["stage"] == "begin"]
                self.assertEqual(began, ["facing", "rough", "cross-hole", "flat", "finish"])
                saved = run.save(Path(directory) / "saved")
                player = Player(run)
                self.assertEqual(player.state.position, (40, 0, 20))
                volumes = []
                moves = status["available"]
                for completed in (0, moves // 3, 2 * moves // 3, moves):
                    player.seek(Cursor(completed))
                    volumes.append(player.state.volume()["remaining_upper_mm3"])
                self.assertEqual(volumes, sorted(volumes, reverse=True))
                self.assertGreater(volumes[0], volumes[-1])
                self.assertEqual(player.state.position, (40, 0, 20))
            with RecordedRun.open(saved) as opened:
                player = Player(opened)
                player.seek(Cursor(moves))
                self.assertEqual(player.state.volume()["remaining_upper_mm3"], volumes[-1])
                # The planned stock and the shown one are one: the hole along Y at x 0.25, z -10.25.
                grid = player.state.grid
                cells, step, low = grid["cells"], grid["step_mm"], grid["spec"]["min_mm"]
                iz, ix = (int((v - low[k]) / step[k]) for v, k in ((-10.25, 2), (0.25, 0)))
                self.assertEqual(player.state.ray("y", ix * cells[2] + iz)[0], ())
                self.assertEqual(plan.ray("y", (-10.25, 0.25))[0], ())
                # Half way through a move, a lathe tool's or a live one's, the stock is between what it was and what it
                # will be.
                tools = set()
                for completed in range(0, moves, max(1, moves // 12)):
                    left = []
                    for cursor in (Cursor(completed), Cursor(completed, 0.5), Cursor(completed + 1)):
                        player.seek(cursor)
                        left.append(player.state.volume()["remaining_upper_mm3"])
                    self.assertEqual(left, sorted(left, reverse=True))
                    tools.add(player.motion["tool"])
                self.assertGreater(len(tools), 1)
            with made.record(directory=directory) as run:
                run.wait_ready()
                run.cancel()
                self.assertTrue(run.wait_stopped(5))
                with self.assertRaisesRegex(SimulationError, "cancelled"):
                    run.wait()

    def test_a_deep_floor_is_finished_with_short_flutes_wherever_c_stood_between(self):
        # Two pockets 24 deep on the face, or on the diameter, both roughed and then both finished: what the roughing
        # emptied is known when C comes back (#739), so flutes of 10 make the moves that flutes of 30 do.
        radius = 45

        def program(station, tool, path="indexed"):
            top, y = (0, 0) if station == "axial" else (radius, -28)
            pocket = pocket_part()
            shift = top - max(z for t in pocket.triangles for _, _, z in t)
            part = camlib.SurfaceMesh(
                [[(px, py + y, pz + shift) for px, py, pz in t] for t in pocket.triangles], pocket.surface_error_mm
            )
            corners = [(x, y + dy) for x, dy in ((-29.7, -14.7), (29.7, -14.7), (29.7, 14.7), (-29.7, 14.7))]
            cut = dict(feed_mm_min=800, plunge_mm_min=200, spindle_rpm=3000, coolant="flood")
            cut.update(tool_number=20, length_register=20)
            operations = []
            for finish in (False, True):
                for angle in (0, 180) if station == "axial" else (0, 90):
                    at = Face((angle,), path) if station == "axial" else Radial((angle,))
                    if finish:
                        op = camlib.Flat(
                            f"floor{angle}",
                            tool,
                            part,
                            top - 26,
                            3,
                            top + 10,
                            radial_stock_to_leave_mm=0.35,
                            entry=camlib.RampEntry(3, min_length_mm=2),
                            **cut,
                        )
                    else:
                        region = PlanarRegion("r", (Component(Boundary.polygon(corners)),))
                        op = camlib.Pocket(f"rough{angle}", tool, region, top, top - 23.7, 8, 3, top + 10, **cut)
                    operations.append(Mill(op, at))
            made = job(
                camlib.TurnFace("facing", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1200),
                *operations,
                stock=camlib.TurnStockSpec(-90, 2, radius),
                turning=camlib.TurningSetup(profile=SHAFT, chuck_z_mm=-80, clearance_mm=2, tolerance_mm=1e-3),
                live_tools=(LiveTool(tool, 20, 20, station),),
                initial_position_mm=(90, 60),
                on=axes(x_travel_mm=(-60, 150), z_travel_mm=(-100, 150), y_travel_mm=(-60, 60)),
            )
            return made.plan().events

        for station in ("axial", "radial"):
            moves = len(program(station, deep_mill(flutes=30)))
            for slimmer in (0, 0.25):
                with self.subTest(station, slimmer=slimmer):
                    self.assertEqual(len(program(station, deep_mill(slimmer))), moves)
        # The face by C and X, the part turning under the cutter.
        moves = len(program("axial", deep_mill(flutes=30), "joints"))
        for slimmer in (0, 0.25):
            with self.subTest("joints", slimmer=slimmer):
                self.assertEqual(len(program("axial", deep_mill(slimmer), "joints")), moves)

    def test_adaptive_clearing_takes_only_what_a_pocket_left(self):
        # A pocket, then 0.3 mm more all round: to that wall, and not through the open middle again, also with flutes
        # exactly as long as a level is deep (#739, #743).
        radius = 45

        def program(station, path, flutes):
            tool = deep_mill(flutes=flutes)
            # On the face beside the spindle's centre, which the polar mode must not cross.
            top, y = (0, 15) if station == "axial" else (radius, -28)
            cut = dict(feed_mm_min=800, plunge_mm_min=200, spindle_rpm=3000, coolant="flood")
            cut.update(tool_number=20, length_register=20)

            def region(more):
                x0, x1, y0, y1 = -22 - more, 22 + more, y - 8.5 - more, y + 8.5 + more
                return PlanarRegion("r", (Component(Boundary.polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])),))

            first = camlib.Pocket("pocket", tool, region(0), top, top - 14, 10, 3, top + 10, **cut)
            wider = camlib.AdaptivePocket(
                "wider",
                tool,
                region(0.3),
                top_z_mm=top,
                floor_z_mm=top - 14,
                stepdown_mm=10,
                stepover_mm=2,
                clearance_z_mm=top + 10,
                **cut,
            )
            at = Face((0,), path) if station == "axial" else Radial((0,))
            events = (
                job(
                    camlib.TurnFace("facing", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1200),
                    Mill(first, at),
                    Mill(wider, at),
                    stock=camlib.TurnStockSpec(-90, 2, radius),
                    turning=camlib.TurningSetup(profile=SHAFT, chuck_z_mm=-80, clearance_mm=2, tolerance_mm=1e-3),
                    live_tools=(LiveTool(tool, 20, 20, station),),
                    initial_position_mm=(90, 60),
                    on=axes(
                        x_travel_mm=(-60, 150),
                        z_travel_mm=(-100, 150),
                        y_travel_mm=(-60, 60),
                        polar_traverse_mm_min=3000,
                    ),
                    cell_size_mm=1,
                )
                .plan()
                .events
            )
            return [e["block"] for e in events if e["kind"] == "block" and e["block"]["operation"] == "wider"]

        for station, path in (("axial", "indexed"), ("axial", "polar"), ("radial", None)):
            with self.subTest(station, path=path):
                blocks = program(station, path, 30)
                # The cutter's centre runs 4 mm inside the walls asked for.
                far = max(abs(p[k]) for b in blocks if b["kind"] == "cut" for p in b["tip_mm"] for k in range(3))
                self.assertGreater(len(blocks), 0)
                if station == "axial":
                    self.assertAlmostEqual(far, 19.8, delta=0.01)
                for flutes in (10, 10.5):
                    self.assertEqual(len(program(station, path, flutes)), len(blocks), flutes)

    def test_a_wall_split_elsewhere_on_every_level_is_cut_in_the_same_blocks(self):
        # A groove across the pocket first: then each level's pass along a wall is told in other parts, a cut where
        # stock is left and a lead where none is. By C and X the shank, as wide as the cutter, must follow (#744).
        tool, tolerance = deep_mill(flutes=8), 0.005
        cut = dict(feed_mm_min=800, plunge_mm_min=200, spindle_rpm=3000, coolant="flood")
        cut.update(tool_number=20, length_register=20)
        deep = dict(top_z_mm=0, stepdown_mm=8, clearance_z_mm=10)
        path = camlib.TracePath((9, -3), (camlib.TraceLine((-7, 3)), camlib.TraceLine((3, 5))))
        region = PlanarRegion("r", (Component(Boundary.polygon([(-12, -8), (12, -8), (12, 8), (-12, 8)])),))
        made = job(
            camlib.TurnFace("facing", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1200),
            Mill(camlib.Trace("groove", tool, (path,), depth_z_mm=-16, **deep, **cut), Face((0,), "joints")),
            Mill(
                camlib.AdaptivePocket("clear", tool, region, floor_z_mm=-16, stepover_mm=2, **deep, **cut),
                Face((0,), "joints"),
            ),
            stock=camlib.TurnStockSpec(-90, 2, 45),
            turning=camlib.TurningSetup(profile=SHAFT, chuck_z_mm=-80, clearance_mm=2, tolerance_mm=1e-3),
            live_tools=(LiveTool(tool, 20, 20, "axial"),),
            initial_position_mm=(90, 60),
            on=axes(x_travel_mm=(-60, 150), z_travel_mm=(-100, 150), y_travel_mm=(-60, 60)),
            cell_size_mm=1,
            tolerance_mm=tolerance,
        )
        blocks = [e["block"] for e in made.plan().events if e["kind"] == "block"]
        walls = []
        for b in blocks:
            (x0, y0, z0), (x1, y1, z1) = b["tip_mm"]
            if b["operation"] != "clear" or b["kind"] not in ("cut", "lead") or z0 != z1:
                continue
            for near, other, wall in ((abs(x0), abs(x1), 8), (abs(y0), abs(y1), 4)):
                if min(near, other) > wall - 0.01:
                    walls.append(b)
                    # Half way in X and C the tool is no farther off the wall's line than stated.
                    middle = (b["curve"]["start"][0] + b["curve"]["end"][0]) / 2
                    turn = math.remainder(math.atan2(y1, x1) - math.atan2(y0, x0), math.tau) / 2
                    angle = math.atan2(y0, x0) + turn
                    off = abs(abs(middle * (math.cos(angle) if wall == 8 else math.sin(angle))) - wall)
                    self.assertLess(off, tolerance + 1e-6, b)
        self.assertGreater(len(walls), 20)
        self.assertEqual({round(b["tip_mm"][0][2]) for b in walls}, {-8, -16})

    def test_the_job_is_plain_json(self):
        data = job(*turned(), shaft_flat()).to_dict()
        read = json.loads(json.dumps(data, allow_nan=False))
        self.assertEqual([o["kind"] for o in read["operations"]], ["turn", "turn", "turn", "centreline"])
        self.assertEqual(read["turning"]["operations"], [])
        with self.assertRaisesRegex(ValueError, "a mill-turn operation is"):
            job("cross-hole").to_dict()


if __name__ == "__main__":
    unittest.main()
