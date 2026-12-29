"""Work round a rotary axis: what the Python classes send, targets of wrapped work, and a square bar roughed and
finished round in one run, its stock against the bar's own solid."""

from dataclasses import asdict
import math
import unittest

import camlib
from camlib.multiaxis import on_machine
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import Simulation, SimulationError, Update
from camlib.surface import SurfaceMesh
from test_deep_levels import mill as deep_mill, outside, rays

CUT = dict(feed_mm_min=500, plunge_mm_min=100, spindle_rpm=6000, tool_number=1, length_register=1, coolant="flood")
AXIS = camlib.RotaryAxis((0, 0, 0), (1, 0, 0), (0, 0, 1))


def end_mill(diameter=6):
    return camlib.ToolAssembly(
        f"em{diameter}",
        camlib.EndMill(
            f"em{diameter}",
            diameter=diameter,
            flute_length=16,
            overall_length=70,
            shank_diameter=diameter,
            center_cutting=True,
        ),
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
            camlib.ChamferMill(
                "v8",
                diameter=8,
                tip_diameter=1,
                flute_length=16,
                overall_length=70,
                angle=90,
                shank_diameter=8,
                center_cutting=True,
            ),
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

    def test_a_coarser_turning_sweep_bounds_the_same_stock(self):
        # The rays stand 0.8 mm apart: following the tool's turn to 0.02 mm instead of 0.002 widens the bounds by that
        # on either side, never past the finer ones, and changes no move.
        tool = end_mill()
        found = {}
        for error in (0.002, 0.02):
            sweep = camlib.SweepOptions(axis_error_mm=error)
            # A run at the default is written as it was before Python could say it.
            self.assertEqual("axis_error_mm" in sweep.to_dict(), error != 0.002)
            with Simulation(
                stock=camlib.DexelStockSpec.round_bar(20, 0, 18, 0.8),
                tools=(tool,),
                operations=(camlib.Wrap(pocket(tool), AXIS, 20),),
                revision="1",
                initial_position_mm=(0, 0, 45),
                sweep=sweep,
            ) as sim:
                moves = [u.motion["curve"] for u in sim.run_operations() if isinstance(u, Update)]
                found[error] = moves, sim.state.volume()
        (fine, a), (coarse, b) = found[0.002], found[0.02]
        self.assertEqual(fine, coarse)
        self.assertLess(b["removed_lower_mm3"], a["removed_upper_mm3"])
        self.assertLess(a["removed_lower_mm3"], b["removed_upper_mm3"])
        self.assertLessEqual(b["removed_lower_mm3"], a["removed_lower_mm3"] * (1 + 1e-6))
        self.assertGreaterEqual(b["removed_upper_mm3"], a["removed_upper_mm3"] * (1 - 1e-6))
        # The pocket is 333 mm3; 0.02 mm over its 200 mm2 of floor and walls is 4.
        self.assertLess(b["removed_upper_mm3"] - a["removed_upper_mm3"], 8)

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

    def turned(self, operations, tool, start_deg=0.0, **travel):
        """How far each operation leaves the axis turned, and the least and the most on its way, on a table so made that
        starts there. The table's axis points against the operations', so it turns on as they go back."""
        joint = camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 5400, **travel)
        kinematics, frame = camlib.Kinematics((joint,), gauge_mm=(0, 0, 400)), asdict(camlib.WorkFrame())
        start, spans, self.first, self.cut = (math.radians(start_deg), 0.0), {}, {}, {}
        self.reports = {}
        with Simulation(
            stock=camlib.DexelStockSpec((0, -12, -12), (12, 12, 12), 0.8),
            tools=(tool,),
            operations=[on_machine(op.to_dict(), kinematics, frame, start) for op in operations],
            revision="1",
            initial_position_mm=(-5, 0, 40),
        ) as sim:
            for update in sim.run_operations():
                if not isinstance(update, Update):
                    if getattr(update, "stage", None) == "end":
                        self.reports[update.operation] = update.report
                    continue
                motion = update.motion
                at, low, high = spans.get(motion["operation"], (0.0, 0.0, 0.0))
                turn = (motion.get("axis") or {}).get("angle_rad", 0.0)
                at += turn
                if motion["kind"] == "cut":
                    self.cut.setdefault(motion["operation"], []).append(turn)
                if motion["kind"] != "rapid":
                    self.first.setdefault(motion["operation"], at)
                spans[motion["operation"]] = (at, min(low, at), max(high, at))
        return spans

    def within(self, spans, least_deg, most_deg):
        """Every operation leaves the axis where it found it and turns it no farther than it can."""
        for name, (end, low, high) in spans.items():
            with self.subTest(name, room=(least_deg, most_deg)):
                self.assertAlmostEqual(end, 0, 9)
                self.assertGreaterEqual(low, math.radians(least_deg) - 1e-9)
                self.assertLessEqual(high, math.radians(most_deg) + 1e-9)

    def test_work_round_an_axis_with_an_end_stays_within_its_travel(self):
        # What the axis turns, move by move (#829): level after level, ring after ring and one operation after the other
        # stay between its ends, whichever side of the start the room is on. On a table without an end all of it winds on.
        tool = end_mill(8)
        common = dict(CUT, tool=tool, surface=square_bar(10, 12), axis=AXIS, x_mm=(0, 12), floor_radius_mm=5)
        common |= dict(clearance_radius_mm=25)
        rough = dict(common, stock_radius_mm=17, stepdown_mm=2, stepover_mm=3)
        whole = (
            camlib.RotaryRoughing("rough", rows="along", **rough),
            camlib.RotaryFinishing("finish", stepover=camlib.PassDistance(3), pattern="along", **common),
            camlib.RotaryRoughing("rings", **rough),
            camlib.RotaryRoughing("back", reverse=True, **rough),
            # Five rings and six: an odd number leaves the axis a turn on, an even one where it was.
            camlib.RotaryFinishing("five", stepover=camlib.PassDistance(3), pattern="rings", **common),
            camlib.RotaryFinishing("six", stepover=camlib.PassDistance(2.4), pattern="rings", reverse=True, **common),
        )
        part = camlib.RotaryRoughing("part", turn_deg=(40, 110), **rough)
        for travel, start in (((-10, 370), 0), ((-10, 370), 360), ((-200, 200), 0)):
            spans = self.turned((*whole, part), tool, start, travel_deg=travel)
            self.within(spans, start - travel[1], start - travel[0])
            for op in whole:
                _, low, high = spans[op.id]
                self.assertGreater(high - low, 0.9 * math.tau)
                # The first cut is beside the start, a corner of the bar at most, or where the room begins.
                self.assertLess(abs(self.first[op.id]), math.radians(210 if travel == (-200, 200) else 60), op.id)
        endless = self.turned(whole, tool, wraps=True)
        for name in ("rough", "rings", "five"):
            self.assertGreater(endless[name][2], 2 * math.tau)
        self.assertLess(endless["six"][1], -2 * math.tau)
        # The short way home: on to the whole turn, not back.
        self.assertAlmostEqual(endless["finish"][0], math.tau, 9)

    def test_a_helix_goes_on_where_an_axis_with_an_end_turned_back(self):
        # Four steps and a ring at each end are six turns, all cut the same way round. The axis makes as many at a time
        # as it has the room for, and turns back with the tool off the part.
        tool = end_mill(8)
        common = dict(CUT, tool=tool, surface=square_bar(10, 12), axis=AXIS, x_mm=(0, 12), floor_radius_mm=5)
        common |= dict(clearance_radius_mm=25, stepover=camlib.PassDistance(3))
        ways = camlib.RotaryFinishing("on", **common), camlib.RotaryFinishing("back", reverse=True, **common)
        for travel, start, rewinds in (
            ((-10, 370), 0, 5),
            ((-10, 370), 360, 5),
            ((-200, 200), 0, 5),
            ((-10, 800), 0, 2),
            ((-1000, 3000), 0, 0),
            (None, 0, 0),
        ):
            room = dict(travel_deg=travel) if travel else dict(wraps=True)
            spans = self.turned(ways, tool, start, **room)
            if travel:
                self.within(spans, start - travel[1], start - travel[0])
            for op, sense in zip(ways, (1, -1)):
                with self.subTest(op.id, travel=travel, start=start):
                    self.assertTrue(all(sense * turn >= 0 for turn in self.cut[op.id]))
                    self.assertAlmostEqual(sum(self.cut[op.id]), sense * 6 * math.tau, 6)
                    self.assertEqual(self.reports[op.id]["rewinds"], rewinds)

    def test_wrapped_work_is_reached_the_way_there_is_room(self):
        # A pocket so many degrees round, from a start with room one way only: the short way where it is that one.
        tool, radius = end_mill(), 14
        for degrees, start in ((250, 0), (110, 0), (250, 360), (110, 360)):
            middle = math.radians(degrees) * radius
            corners = [(2, middle - 5), (10, middle - 5), (10, middle + 5), (2, middle + 5)]
            region = PlanarRegion("slot", (Component(Boundary.polygon(corners)),))
            work = camlib.Pocket("slot", tool, region, 0, -3, 1.5, 2, clearance_z_mm=6, **CUT)
            work = camlib.Wrap(work, AXIS, radius, stock_radius_mm=17)
            for travel in ((-10, 370), (-10000, 10000)):
                spans = self.turned((work,), tool, start, travel_deg=travel)
                self.within(spans, start - travel[1], start - travel[0])
                _, low, high = spans["slot"]
                near = degrees if degrees < 180 else degrees - 360
                want = near if travel[1] > 1000 else degrees - 360 if start == 0 else degrees
                self.assertTrue(low <= math.radians(want) <= high, (degrees, start, travel, low, high))
        # A groove all the way round, drawn half a cutter past the turn at both ends: the cutter itself needs the turn.
        ends = (-3, math.tau * radius + 3)
        region = PlanarRegion(
            "slot", (Component(Boundary.polygon([(2, ends[0]), (10, ends[0]), (10, ends[1]), (2, ends[1])])),)
        )
        work = camlib.Pocket("slot", tool, region, 0, -3, 1.5, 2, clearance_z_mm=6, **CUT)
        groove = camlib.Wrap(work, AXIS, radius, stock_radius_mm=17, walls=camlib.ParallelWalls("surface"))
        spans = self.turned((groove,), tool, travel_deg=(-10, 370))
        self.within(spans, -370, 10)
        self.assertGreater(spans["slot"][2] - spans["slot"][1], 0.98 * math.tau)

    def left(self, op, tool, ramps=False, **travel):
        """The stock an operation leaves of a bar on a table so made, the angles it turns to, and its report."""
        joint = camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 5400, **travel)
        kinematics, frame = camlib.Kinematics((joint,), gauge_mm=(0, 0, 400)), asdict(camlib.WorkFrame())
        at = low = high = self.idle = 0.0
        clear = getattr(op, "clearance_radius_mm", None) or op.radius_mm + op.work.clearance_z_mm
        with Simulation(
            stock=camlib.DexelStockSpec.round_bar(20, 0, 30, 0.8),
            tools=(tool,),
            operations=[on_machine(op.to_dict(), kinematics, frame, (0.0, 0.0))],
            revision="1",
            initial_position_mm=(-5, 0, 40),
        ) as sim:
            for update in sim.run_operations():
                if not isinstance(update, Update):
                    if getattr(update, "stage", None) == "end":
                        report = update.report
                    continue
                motion = update.motion
                turn = (motion.get("axis") or {}).get("angle_rad", 0.0)
                at += turn
                low, high = min(low, at), max(high, at)
                if motion["kind"] == "plunge" and not ramps:
                    self.assertAlmostEqual(turn, 0, 9)
                if abs(turn) > 1e-9 and motion["kind"] == "rapid":
                    # Turned at rapid only where nothing of the bar is.
                    _, y, z = motion["curve"]["start"]
                    self.assertGreaterEqual(math.hypot(y, z), min(clear, 20.5) - 0.01)
                    self.idle += abs(turn)
            self.assertAlmostEqual(at, round(at / math.tau) * math.tau if "wraps" in travel else 0, 9)
            return rays(sim.state), (low, high), report

    def test_work_across_the_end_of_an_axis_is_the_work_of_an_endless_one(self):
        # Drawn over where the axis runs out: it is broken off there, or cut in two parts of the turn, and leaves the
        # stock that a table without an end leaves.
        tool, radius, size = end_mill(4), 20, 20 * math.radians(1)
        fed = dict(CUT, clearance_z_mm=3)

        def drawn(low, high, x=(8, 20)):
            corners = [(x[0], low * size), (x[1], low * size), (x[1], high * size), (x[0], high * size)]
            return PlanarRegion("slot", (Component(Boundary.polygon(corners)),))

        def line(*points):
            (x, turn), *rest = points
            return camlib.TracePath((x, turn * size), tuple(camlib.TraceLine((x, t * size)) for x, t in rest))

        def wrap(work, **given):
            return camlib.Wrap(work, AXIS, radius, **given)

        def lines(*paths):
            return wrap(camlib.Trace("work", tool, paths, 0, -1, 0.5, **fed))

        radial = camlib.RadialWalls(lead_mm=0.5, tolerance_mm=0.05)
        cylinder = dict(CUT, tool=tool, surface=camlib.Wrap(pocket(tool), AXIS, 16).target((0, 30), 0.05), axis=AXIS)
        cylinder |= dict(x_mm=(6, 24), floor_radius_mm=12, clearance_radius_mm=25)
        rough = dict(cylinder, stock_radius_mm=20, stepdown_mm=2, stepover_mm=2)
        across = (150, 215)
        # The operation, and how often it is broken off on tables of -10 to 370 and of -180 to 180 degrees.
        cases = {
            "a line over the top": (lines(line((6, -50), (24, 50))), (2, 0)),
            "a line underneath": (lines(line((6, 130), (24, 230))), (0, 2)),
            "two lines, each on its own turn": (lines(line((6, -50), (9, -20)), line((14, 160), (18, 170))), (0, 0)),
            "three turns": (lines(line((4, 0), (26, 1080))), (4, 6)),
            "a ring": (lines(line((12, 0), (12, 360))), (0, 2)),
            "a closed line": (lines(line((6, 100), (20, 150), (12, 260), (6, 100))), (0, 4)),
            "a pocket": (wrap(camlib.Pocket("work", tool, drawn(*across), 0, -2, 1, 1.5, **fed)), None),
            "radial walls": (
                wrap(camlib.Pocket("work", tool, drawn(*across), 0, -2, 1, 1.5, **fed), walls=radial),
                None,
            ),
            "a contour": (
                wrap(
                    camlib.Contour(
                        "work", tool, drawn(*across), -2, 1, 3, boundaries="outer", lead_in_mm=1, lead_out_mm=1, **CUT
                    )
                ),
                (0, 4),
            ),
            "roughing in rings": (camlib.RotaryRoughing("work", turn_deg=across, **rough), None),
            "roughing along": (camlib.RotaryRoughing("work", turn_deg=across, rows="along", **rough), None),
            "finishing in rings": (
                camlib.RotaryFinishing(
                    "work", turn_deg=across, pattern="rings", stepover=camlib.PassDistance(2), **cylinder
                ),
                (0, 1),
            ),
            "finishing along": (
                camlib.RotaryFinishing(
                    "work", turn_deg=across, pattern="along", stepover=camlib.PassDistance(2), **cylinder
                ),
                (0, 1),
            ),
        }
        for name, (op, rewinds) in cases.items():
            endless, _, whole = self.left(op, tool, wraps=True)
            self.assertEqual(whole.get("rewinds", 0), 0)
            for k, travel in enumerate(((-10, 370), (-180, 180), (-1100, 1100))):
                with self.subTest(name, travel=travel):
                    stock, (low, high), report = self.left(op, tool, travel_deg=travel)
                    self.assertGreaterEqual(low, math.radians(-travel[1]) - 1e-7)
                    self.assertLessEqual(high, math.radians(-travel[0]) + 1e-7)
                    if k == 2:
                        self.assertEqual(report.get("rewinds", 0), 0)
                    elif rewinds:
                        self.assertEqual(report["rewinds"], rewinds[k])
                        # Off the part it turns to the work and home, and a turn back for every one of them, no more.
                        self.assertLess(self.idle, (rewinds[k] + 4.01) * math.tau)
                    DeeperThanTheFlutes.same_stock(self, stock, endless)

    def test_every_kind_of_wrapped_work_goes_on_across_the_end(self):
        # The kinds and entries the test above has not: down a ramp the tool turns as it comes down, and where the retract
        # is below the clearance one cut follows the other without the axis being free to turn back.
        tool, size = end_mill(4), 20 * math.radians(1)
        fed = dict(CUT, clearance_z_mm=3)

        def bit(name, diameter, tip):
            cutter = camlib.ChamferMill(
                name,
                diameter=diameter,
                tip_diameter=tip,
                flute_length=16,
                overall_length=70,
                angle=90,
                shank_diameter=diameter,
                center_cutting=True,
            )
            return camlib.ToolAssembly(name, cutter, 45, 80, (camlib.HolderSection(45, 80, 10, 10),))

        blunt, sharp = bit("v8", 8, 0.5), bit("v6", 6, 0)
        corners = [(x, turn * size) for x, turn in ((7, 120), (20, 120), (20, 240), (7, 240))]
        region = PlanarRegion("slot", (Component(Boundary.polygon(corners)),))
        thin = PlanarRegion(
            "letter",
            (Component(Boundary.polygon([(x, t * size) for x, t in ((10, 120), (12, 120), (12, 240), (10, 240))])),),
        )
        ring = camlib.TracePath(corners[0], tuple(camlib.TraceLine(p) for p in (*corners[1:], corners[0])))
        ramp, helix = camlib.RampEntry(5, min_length_mm=4), camlib.HelicalEntry()
        low = dict(CUT, clearance_z_mm=6, retract_z_mm=2, feed_z_mm=1)
        cases = {
            "an adaptive pocket": (
                camlib.AdaptivePocket("work", tool, region, 0, -2, 2, 1, max_engagement_deg=90, entry=helix, **fed),
                tool,
            ),
            "a chamfer": (
                camlib.Chamfer("work", blunt, region, 0, 0.5, 3, boundaries="outer", tip_clearance_mm=0.3, **CUT),
                blunt,
            ),
            "a V-carve": (camlib.VCarve("work", sharp, thin, 0, 3, **CUT), sharp),
            "a pocket down a ramp": (camlib.Pocket("work", tool, region, 0, -2, 1, 1.5, entry=ramp, **fed), tool),
            "a pocket down a helix": (camlib.Pocket("work", tool, region, 0, -2, 1, 1.5, entry=helix, **fed), tool),
            "a trace down a ramp": (
                camlib.Trace("work", tool, (ring,), 0, -1, 0.5, entry=camlib.RampEntry(3), **fed),
                tool,
            ),
            "a contour down a ramp": (
                camlib.Contour("work", tool, region, -2, 1, 3, boundaries="outer", entry=camlib.RampEntry(3), **CUT),
                tool,
            ),
            "a low retract": (camlib.Pocket("work", tool, region, 0, -2, 1, 1.5, **low), tool),
        }
        for name, (work, cutter) in cases.items():
            op, ramps = camlib.Wrap(work, AXIS, 20), "ramp" in name
            endless, _, whole = self.left(op, cutter, ramps, wraps=True)
            self.assertEqual(whole["rewinds"], 0)
            with self.subTest(name):
                stock, (low_end, high_end), report = self.left(op, cutter, ramps, travel_deg=(-180, 180))
                self.assertGreaterEqual(low_end, -math.pi - 1e-7)
                self.assertLessEqual(high_end, math.pi + 1e-7)
                self.assertGreater(report["rewinds"], 0)
                DeeperThanTheFlutes.same_stock(self, stock, endless)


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
