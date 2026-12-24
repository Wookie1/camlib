"""Work round a rotary axis: what the Python classes send, targets of wrapped work, and a square bar roughed and
finished round in one run, its stock against the bar's own solid."""

import math
import unittest

import camlib
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import Simulation, SimulationError, Update
from camlib.surface import SurfaceMesh
from test_deep_levels import mill as deep_mill, outside, rays

CUT = dict(feed_mm_min=500, plunge_mm_min=100, spindle_rpm=6000, tool_number=1, length_register=1, coolant="flood")
AXIS = camlib.RotaryAxis((0, 0, 0), (1, 0, 0), (0, 0, 1))


def end_mill(diameter=6):
    return camlib.ToolAssembly(
        f"em{diameter}",
        camlib.EndMill(f"em{diameter}", diameter=diameter, flute_length=16, overall_length=70),
        45,
        80,
        (camlib.HolderSection(45, 80, 10, 10),),
    )


def pocket(tool, half_width=5):
    region = PlanarRegion(
        "slot", (Component(Boundary.polygon([(3, -half_width), (15, -half_width), (15, half_width), (3, half_width)])),)
    )
    return camlib.Pocket("slot", tool, region, 0, -3, 1.5, 2, clearance_z_mm=5, **CUT)


def square_bar(half, length):
    """A closed square bar about the X axis, facets outward."""
    s = [(-half, half), (half, half), (half, -half), (-half, -half)]
    triangles = []
    for (ya, za), (yb, zb) in zip(s, s[1:] + s[:1]):
        triangles += [
            ((0, ya, za), (length, ya, za), (length, yb, zb)),
            ((0, ya, za), (length, yb, zb), (0, yb, zb)),
            ((0, 0, 0), (0, yb, zb), (0, ya, za)),
            ((length, 0, 0), (length, ya, za), (length, yb, zb)),
        ]
    return SurfaceMesh(tuple(triangles))


class Wrapped(unittest.TestCase):
    def test_the_work_keeps_its_own_identity(self):
        tool = end_mill()
        op = camlib.Wrap(pocket(tool), AXIS, 20, walls=camlib.RadialWalls(lead_mm=1), stock_x_mm=(0, 18))
        data = op.to_dict()
        self.assertEqual((op.id, op.tool), ("slot", tool))
        self.assertEqual((data["kind"], data["id"], data["tool"]), ("wrap", "slot", "em6"))
        self.assertEqual(data["work"]["kind"], "pocket")
        self.assertEqual(data["stock_radius_mm"], 20)
        self.assertEqual(data["walls"], {"kind": "radial", "tolerance_mm": 0.01, "lead_mm": 1})

    def test_an_axis_of_the_part_is_given_in_a_turned_setup(self):
        # The setup looks along the part's -Y: its Z is there, its X the part's X, so its Y is the part's Z.
        frame = camlib.WorkFrame((1, -10, 0), (1, 0, 0), (0, 0, 1), (0, -1, 0))
        axis = camlib.RotaryAxis((0, 0, 4), (1, 0, 0), (0, -1, 0)).in_setup(frame)
        self.assertEqual(axis.point_mm, (-1, 4, -10))
        self.assertEqual(axis.direction, (1, 0, 0))
        self.assertEqual(axis.zero, (0, 0, 1))

    def test_a_pocket_target_has_the_pockets_volume(self):
        # 12 mm along, 3 deep. On centre the cutter reaches t = asin(3/r) round at radius r, and its centre runs to
        # c = 0.25 - asin(3/20) either side. Above the flat end (r cos t > 17) the section is the integral of r (c +
        # asin(3/r)) from hypot(17, 3) = 17.2627 to 20, twice; below it the sector of 17 less than c, and the two
        # triangles 17 high and 3 wide. The four corners keep what a cutter of radius 3 leaves.
        op = camlib.Wrap(pocket(end_mill()), AXIS, 20)
        mesh = op.target((0, 18))
        c = 0.25 - math.asin(3 / 20)
        foot, n = math.hypot(17, 3), 20000
        dr = (20 - foot) / n
        section = 2 * sum((foot + (k + 0.5) * dr) * (c + math.asin(3 / (foot + (k + 0.5) * dr))) for k in range(n)) * dr
        # From the axis to the foot's radius the opening is the angle the foot stands at; less the core under the floor.
        section += (c + math.atan(3 / 17)) * foot**2 - c * 17**2 - 3 * 17
        volume = 0.0
        for a, b, d in mesh.triangles:
            volume += (
                a[0] * (b[1] * d[2] - b[2] * d[1])
                + a[1] * (b[2] * d[0] - b[0] * d[2])
                + a[2] * (b[0] * d[1] - b[1] * d[0])
            ) / 6
        cut = 12 * section - (4 - math.pi) * 9 * 3
        # The mesh's flats lie about the round skin (2262 mm2), within its error.
        self.assertAlmostEqual(math.pi * 400 * 18 - volume, cut, delta=2262 * mesh.surface_error_mm / 3)
        self.assertLess(mesh.surface_error_mm, 0.05)

    def test_radial_walls_and_a_chamfer_have_targets_too(self):
        # Between radial walls 0.5 rad apart, 12 long, from 17 to 20: 12 x 0.25 x (20^2 - 17^2) = 333 mm3, less what a
        # 3 mm radius leaves in the four corners, (4 - pi) 9 x 3 = 23.2 (a little more, for the oval). Parallel walls
        # held at the surface would take 2 x 12 x 0.42 x 3 / 2 = 15 more.
        walls = camlib.RadialWalls(lead_mm=1)
        slot = camlib.Wrap(pocket(end_mill()), AXIS, 20, walls=walls)
        mesh = slot.target((0, 18), 0.03)
        self.assertEqual(mesh.surface_error_mm, 0.03)
        volume = 0.0
        for a, b, d in mesh.triangles:
            volume += (
                a[0] * (b[1] * d[2] - b[2] * d[1])
                + a[1] * (b[2] * d[0] - b[0] * d[2])
                + a[2] * (b[0] * d[1] - b[1] * d[0])
            ) / 6
        self.assertAlmostEqual(math.pi * 400 * 18 - volume, 333 - 24, delta=9)
        # The pocket's edge broken all round afterwards: one target of both.
        mill = camlib.ToolAssembly(
            "v8",
            camlib.ChamferMill("v8", diameter=8, tip_diameter=1, flute_length=16, overall_length=70),
            45,
            80,
            (camlib.HolderSection(45, 80, 10, 10),),
        )
        around = PlanarRegion(
            "edge",
            (
                Component(
                    Boundary.polygon([(-20, -20), (40, -20), (40, 20), (-20, 20)]),
                    (Boundary.polygon([(3, -5), (3, 5), (15, 5), (15, -5)]),),
                ),
            ),
        )
        edge = camlib.Wrap(
            camlib.Chamfer(
                "edge", mill, around, 0, 0.4, 5, boundaries="holes", tip_clearance_mm=1, **dict(CUT, tool_number=2)
            ),
            AXIS,
            20,
        )
        both = edge.target((0, 18), 0.03, after=(slot,))
        self.assertEqual(both.source["after"], ["slot"])
        with self.assertRaisesRegex(ValueError, "tool itself"):
            camlib.Wrap(pocket("em6"), AXIS, 20).target((0, 18))

    def test_walls_no_centred_cutter_makes_are_refused(self):
        op = camlib.Wrap(pocket(end_mill()), AXIS, 20, walls=camlib.ParallelWalls(tolerance_mm=0.05))
        options = dict(
            stock=camlib.DexelStockSpec((0, -20, -20), (18, 20, 20), 1),
            tools=(op.tool,),
            operations=(op,),
            revision="1",
            initial_position_mm=(0, 0, 40),
        )
        with self.assertRaisesRegex(SimulationError, "radial"):
            with Simulation(**options) as sim:
                list(sim.run_operations())


class RoundTheBar(unittest.TestCase):
    def test_a_round_bar_is_engraved_and_pocketed_to_its_wrapped_target(self):
        # A 40 mm bar in a chuck: no corners to clear. The rapids run 5 mm above its skin, where square stock of the
        # same size reaches 28.3 mm and would be in their way.
        tool = end_mill()
        op = camlib.Wrap(pocket(tool), AXIS, 20, walls=camlib.RadialWalls(1))
        options = dict(tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 45))
        bar = camlib.DexelStockSpec.round_bar(20, 0, 18, 0.4)
        self.assertEqual((bar.min_mm, bar.max_mm), ((0, -20, -20), (18, 20, 20)))
        with Simulation(stock=bar, **options) as sim:
            before = sim.state.volume()
            list(sim.run_operations())
            volume = sim.state.volume()
            check = sim.state.compare_solid(op.target((0, 18), 0.03), 1.0)
        self.assertEqual(before["removed_lower_mm3"], 0)
        # 333 less the corners, as above; the rays' bounds are a cell wide round the whole skin.
        self.assertLess(volume["removed_lower_mm3"], 310)
        self.assertGreater(volume["removed_upper_mm3"], 310)
        self.assertEqual(check["gouge"]["assessment"], "within_tolerance")
        self.assertNotEqual(check["residual"]["assessment"], "definite_excess")
        square = camlib.DexelStockSpec((0, -20, -20), (18, 20, 20), 1)
        with self.assertRaisesRegex(SimulationError, "28.2843 mm from the rotary axis"):
            with Simulation(stock=square, **options) as sim:
                list(sim.run_operations())

    def test_a_square_bar_is_roughed_and_finished_from_square_stock(self):
        tool = end_mill(8)
        part = square_bar(10, 12)
        common = dict(CUT, tool=tool, surface=part, axis=AXIS, x_mm=(0, 12), floor_radius_mm=5, clearance_radius_mm=25)
        operations = (
            camlib.RotaryRoughing(
                "rough", stock_radius_mm=17, stepdown_mm=2, stepover_mm=3, allowance_mm=0.4, rows="along", **common
            ),
            camlib.RotaryFinishing("finish", stepover=camlib.PassDistance(3), pattern="rings", **common),
        )
        reports = {}
        with Simulation(
            stock=camlib.DexelStockSpec((0, -12, -12), (12, 12, 12), 0.8),
            tools=(tool,),
            operations=operations,
            revision="1",
            initial_position_mm=(-5, 0, 40),
        ) as sim:
            for update in sim.run_operations():
                if getattr(update, "stage", None) == "end":
                    reports[update.operation] = update.report
            check = sim.state.compare_solid(part, 1.0)
        self.assertTrue(reports["rough"]["stock_read"])
        self.assertEqual(reports["finish"]["unproven_moves"], 0)
        self.assertEqual(check["gouge"]["assessment"], "within_tolerance")
        # On centre a flat end lies flat on a face at its middle only, and leaves 0.3 mm beside the corners: turned to
        # 0.4 rad its end stands 10 / cos(0.4) + 4 tan(0.4) = 12.55 out, and the face 8 mm from its middle is 12.33 out
        # there. So the 2 mm all round are gone to within the comparison's millimetre.
        self.assertNotEqual(check["residual"]["assessment"], "definite_excess")


class DeeperThanTheFlutes(unittest.TestCase):
    """Wrapped work 24 mm deep in a 90 mm bar, in levels of 8 (#739)."""

    def cut(self, tool, name):
        fed = dict(CUT, clearance_z_mm=5)
        region = PlanarRegion("r", (Component(Boundary.polygon([(12, -13), (48, -13), (48, 13), (12, 13)])),))
        walls = camlib.RadialWalls(lead_mm=1) if name == "radial walls" else camlib.ParallelWalls()
        if name == "trace":
            path = camlib.TracePath((12, -20), (camlib.TraceLine((48, 20)),))
            work = camlib.Trace("deep", tool, (path,), top_z_mm=0, depth_z_mm=-24, stepdown_mm=8, **fed)
        else:
            entry = camlib.RampEntry(5, min_length_mm=5) if name == "ramp" else None
            work = camlib.Pocket("deep", tool, region, 0, -24, 8, 3, entry=entry, **fed)
        kinds = []
        with Simulation(
            stock=camlib.DexelStockSpec.round_bar(45, 0, 60, 1.5),
            tools=(tool,),
            operations=(camlib.Wrap(work, AXIS, 45, walls=walls),),
            revision="1",
            initial_position_mm=(0, 0, 90),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    kinds.append(update.motion["kind"])
            return kinds, rays(sim.state), sim.state.volume()["removed_lower_mm3"]

    def same_stock(self, one, other):
        # What is certain on a ray is possible on the other's; the margin between them is each tool's own.
        self.assertEqual(len(one), len(other))
        for (possible, certain), (else_possible, else_certain) in zip(one, other):
            self.assertLess(max(outside(certain, else_possible), outside(else_certain, possible)), 1e-9)

    def test_short_flutes_take_what_long_ones_do(self):
        for name in ("pocket", "ramp", "trace"):
            kinds, stock, removed = self.cut(deep_mill(flutes=30), name)
            for slimmer in (0, 0.25):
                with self.subTest(name, slimmer=slimmer):
                    moves, left, surely = self.cut(deep_mill(slimmer), name)
                    self.assertEqual(moves, kinds)
                    self.same_stock(left, stock)
                    self.assertAlmostEqual(surely, removed, delta=1)

    def test_a_radial_wall_higher_than_the_flutes_is_cut_in_levels(self):
        kinds, stock, removed = self.cut(deep_mill(flutes=30), "radial walls")
        for slimmer in (0, 0.25):
            with self.subTest(slimmer=slimmer):
                moves, left, surely = self.cut(deep_mill(slimmer), "radial walls")
                # Three passes round the wall for one, and the stock of one.
                self.assertEqual(moves.count("lead") - kinds.count("lead"), 4)
                self.same_stock(left, stock)
                self.assertAlmostEqual(surely, removed, delta=1)

    def test_a_holder_that_would_meet_the_bar_is_still_refused(self):
        with self.assertRaisesRegex(SimulationError, "holder section 0"):
            self.cut(deep_mill(stickout=20), "trace")


if __name__ == "__main__":
    unittest.main()
