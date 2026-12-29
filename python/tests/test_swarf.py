"""Swarf milling (#6): the manifest, and a twisted wall cut on tri-dexel stock and compared with the part."""

from dataclasses import replace
import json
import math
import unittest

import camlib
from camlib.simulation import OperationUpdate, Simulation, SimulationError, Update
from support import swarf


def run(setup):
    """Every move of a setup, its operation's last report and the stock it leaves."""
    moves, reports = [], []
    with Simulation(**setup) as sim:
        for update in sim.run_operations():
            if isinstance(update, Update):
                moves.append(update.motion)
            elif isinstance(update, OperationUpdate) and update.report:
                reports.append(update.report)
        return moves, reports[-1], sim.state.clone()


def axis_at(motion, share):
    """The tool axis of a planned move, by Rodrigues' formula."""
    axis = motion.get("axis")
    if axis is None or axis["law"] == "fixed":
        return (0.0, 0.0, 1.0)
    k, v, angle = axis["about"], axis["start"], axis["angle_rad"] * share
    cross = (k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0])
    dot = sum(a * b for a, b in zip(k, v))
    return tuple(
        v[i] * math.cos(angle) + cross[i] * math.sin(angle) + k[i] * dot * (1 - math.cos(angle)) for i in range(3)
    )


class SwarfTest(unittest.TestCase):
    def test_the_manifest_names_what_the_engine_reads(self):
        operation = swarf.twisted_operation(
            swarf.mill(), end=camlib.FloorEnd((0, 0, 0), clearance_mm=0.1), depth_mm=None, part=None
        )
        data = json.loads(json.dumps(operation.to_dict()))
        self.assertEqual(data["kind"], "swarf")
        self.assertEqual(data["tool"], "em")
        self.assertNotIn("part", data)
        self.assertNotIn("depth_mm", data)
        self.assertEqual(data["end"], {"at": "floor", "point_mm": [0, 0, 0], "normal": [0, 0, 1], "clearance_mm": 0.1})
        (wall,) = data["walls"]
        self.assertEqual(wall["kind"], "guides")
        self.assertEqual(wall["foot"]["curves"], [{"kind": "line", "start": [0, 0, 0], "end": [40, 0, 0]}])
        points = camlib.GuideWall([(0, 0, 0), (1, 0, 0)], [(0, 0, 5), (1, 0, 5)], error_mm=0.01).to_dict()
        self.assertEqual(points["foot"]["points_mm"], [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
        self.assertEqual(points["head"]["error_mm"], 0.01)
        with self.assertRaisesRegex(ValueError, "finite"):
            camlib.GuideWall([(0, 0, math.nan), (1, 0, 0)], [(0, 0, 5), (1, 0, 5)]).to_dict()

    def test_a_twisted_wall_leaves_the_part(self):
        # The tool leans by up to atan(1.2 / 16), so its flat end rises toward the wall: held at the foot it would leave
        # a wedge on the bottom of the box beside the wall, 3 * 1.2 / 16 = 0.225 mm high at the box's edge and up to
        # 3 mm from the part. Held 0.4 mm under the foot it leaves nothing.
        moves, report, state = run(swarf.twisted_setup(end=camlib.FootEnd(below_mm=0.4)))
        self.assertEqual(report["strategy"], "swarf")
        self.assertEqual(report["unproven_moves"], 0, report)
        least, greatest = report["deviation_mm"]
        self.assertLessEqual(max(-least, greatest), 0.02)
        # The wall leans 0.06 * 20 / 16 at its ends.
        self.assertAlmostEqual(report["largest_tilt_rad"], math.atan2(1.2, 16), delta=0.01)
        cuts = [m for m in moves if m["kind"] == "cut"]
        self.assertGreater(len(cuts), 4)
        # Independently: every point of a cut's axis over the wall is the radius from the wall's plane at that place,
        # within the report. The wall at (x, z) is y = 0.06 (x - 20) z / 16, whose gradient is tiny along x and z, so
        # the distance is the offset in y by the cosine of the slopes.
        for motion in cuts:
            start, end = motion["curve"]["start"], motion["curve"]["end"]
            for share in (0.0, 0.5, 1.0):
                axis = axis_at(motion, share)
                for up in (1.0, 8.0, 15.0):
                    x, y, z = (a + share * (b - a) + up * c for a, b, c in zip(start, end, axis))
                    slope_x, slope_z = 0.06 * z / 16, 0.06 * (x - 20) / 16
                    distance = (slope_x * (x - 20) - y) / math.sqrt(1 + slope_x**2 + slope_z**2)
                    self.assertAlmostEqual(distance, 4, delta=0.03)
        compared = state.compare_solid(swarf.twisted_mesh(), 0.4)
        self.assertEqual(compared["gouge"]["assessment"], "within_tolerance", compared["gouge"])
        self.assertEqual(compared["residual"]["assessment"], "within_tolerance", compared["residual"])

    def test_an_upright_wall_keeps_the_tool_upright(self):
        moves, report, state = run(swarf.upright_setup())
        self.assertTrue(report["closed"])
        self.assertTrue(all("axis" not in m for m in moves))
        for motion in moves:
            if motion["kind"] == "cut":
                for point in (motion["curve"]["start"], motion["curve"]["end"]):
                    self.assertAlmostEqual(math.hypot(point[0], point[1]), 14, delta=0.01)
        # What is left is the boss, and the box's corners the 8 mm cutter does not reach: r = 18 covers all of a box
        # whose corner is at 13 sqrt(2) = 18.38 but slivers of at most 0.38 mm at each corner.
        removed = 26 * 26 * 10 - math.pi * 100 * 10
        volume = state.volume()
        self.assertAlmostEqual(volume["removed_lower_mm3"], removed, delta=0.08 * removed)

    def test_an_upright_wall_cut_in_depths_does_too(self):
        # Three depths, the flutes shorter than the wall: a neck, whose way the depth above cut.
        cutter = camlib.EndMill(
            "c",
            diameter=8,
            flute_length=8,
            overall_length=70,
            shank_diameter=8,
            neck=camlib.tools.Neck(7.5, 20),
            center_cutting=True,
        )
        tool = camlib.ToolAssembly("em", cutter, 40, 80, (camlib.HolderSection(40, 80, 12, 12),))
        setup = swarf.upright_setup()
        setup["tools"] = (tool,)
        setup["operations"] = (replace(setup["operations"][0], tool=tool, depth_mm=4),)
        setup["stock"] = camlib.DexelStockSpec((-13, -13, 0), (13, 13, 10), cell_size_mm=0.4)
        moves, _, _ = run(setup)
        self.assertEqual({axis_at(m, 1) for m in moves}, {(0.0, 0.0, 1.0)})
        self.assertEqual(len({round(m["curve"]["end"][2], 6) for m in moves if m["kind"] == "cut"}), 3)

    def test_a_shank_that_would_rub_on_the_wall_is_named(self):
        tool = swarf.mill(flute_length=8)
        setup = swarf.twisted_setup(depth_mm=4)
        setup["tools"] = (tool,)
        setup["operations"] = (swarf.twisted_operation(tool, depth_mm=4),)
        with self.assertRaisesRegex(SimulationError, "above its flutes comes to the wall.*slimmer than its flutes"):
            run(setup)

    def test_an_avoid_area_is_no_use_to_a_leaning_tool(self):
        options = swarf.twisted_setup()
        clamp = camlib.PlanarRegion(
            "clamp", (camlib.Component(camlib.Boundary.polygon(((0, 0), (5, 0), (5, 5), (0, 5)))),)
        )
        setup = camlib.Setup(
            "top",
            options["stock"],
            options["tools"],
            options["operations"],
            options["initial_position_mm"],
            avoid=(camlib.AvoidArea(clamp, 20),),
        )
        with self.assertRaisesRegex(ValueError, "wall: an avoid area.*a tool that leans"):
            camlib.Job("avoid", "1", (setup,)).compile()

    def test_a_wall_the_cutter_cannot_follow_is_refused_with_its_number(self):
        # Square to the middle, the ends are cut into by about R l^2 t^2 / 2 = 4 * 8^2 * 0.00375^2 / 2 = 0.0018 mm.
        with self.assertRaisesRegex(SimulationError, r"twists too much.*and 0\.001 mm is allowed"):
            run(swarf.twisted_setup(wall_tolerance_mm=1e-3, fit="middle"))


if __name__ == "__main__":
    unittest.main()
