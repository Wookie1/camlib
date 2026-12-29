"""CAD-driven Flat and its opt-in last wall contour, through the native stream."""

from dataclasses import replace
import math
import unittest

import cadquery as cq

import camlib
from camlib.cadquery import export_stock_mesh, export_surface_mesh, flat_floors
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, SimulationError, Update, VerificationUpdate
from camlib.tools import HolderSection, ToolAssembly
from test_flat_offset import level_cuts, level_distance


CENTER = (21.372, 16.018)
RADIUS = 7


def settings(*, surface_error_mm=0.04):
    plane = cq.Workplane("XY").center(*CENTER).workplane(offset=4)
    part = cq.Workplane("XY").box(40, 30, 4, centered=False).union(plane.circle(RADIUS).extrude(3))
    # The straight-sided blank circumscribes the rounded boss with stock
    # on both horizontal faces and extra radial material on the wall.
    radius = 7.35 / math.cos(math.pi / 32)
    angles = [math.tau * i / 32 for i in range(32)]
    polygon = [(radius * math.cos(a), radius * math.sin(a)) for a in angles]
    blank = cq.Workplane("XY").box(40, 30, 4.1, centered=False).union(plane.polyline(polygon).close().extrude(3.1))
    tool = ToolAssembly(
        "mill6",
        camlib.EndMill("em6", diameter=6, flute_length=20, overall_length=50, shank_diameter=6, center_cutting=True),
        30,
        60,
        (HolderSection(30, 60, 4, 4),),
    )
    floors = flat_floors(part)
    op = camlib.Flat(
        "flats",
        tool,
        export_surface_mesh(part, max_error_mm=surface_error_mm),
        0,
        2.5,
        14,
        feed_mm_min=600,
        plunge_mm_min=150,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
        radial_stock_to_leave_mm=0.2,
        entry=camlib.RampEntry(angle_deg=3, min_length_mm=1),
        floors=floors,
    )
    return dict(
        stock=camlib.StockSpec.from_mesh(export_stock_mesh(blank), 0.4),
        tools=(tool,),
        operations=(op,),
        revision="1",
        initial_position_mm=(0, 0, 14),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    )


class FlatCadTest(unittest.TestCase):
    def test_cad_hole_drives_the_wall_which_is_cut_once_and_last(self):
        config = settings()
        op = config["operations"][0]
        self.assertEqual([f.z_mm for f in op.floors], [7, 4])
        self.assertEqual(len(op.floors[1].region.components[0].holes), 1)
        for finish in (False, True):
            with self.subTest(finish=finish):
                motions = []
                with Simulation(**dict(config, operations=(replace(op, finish_walls=finish),))) as run:
                    for event in run.run_operations():
                        if isinstance(event, Update):
                            motions.append(event.motion)
                        elif isinstance(event, OperationUpdate) and event.stage == "end":
                            report = event.report
                        elif isinstance(event, VerificationUpdate):
                            self.assertEqual(event.status, "clear")
                    self.assertTrue(run.state.finished)
                    self.assertGreater(run.state.volume()["removed_lower_mm3"], 0)
                self.assertEqual(report["levels_z_mm"], [7, 4])
                self.assertEqual(report.get("wall_passes", 0), int(finish))
                cuts = [m for m in level_cuts(motions, 4) if m["kind"] == "cut"]
                distances = [level_distance(CENTER, m["curve"]) - RADIUS - 3 for m in cuts]
                self.assertGreaterEqual(min(distances), 0.199)
                self.assertLess(min(distances), 0.21)
                # Outside in ends at the boss whether or not it is asked for
                # (a pocket's wall is another matter: see the next test), and
                # the wall is cut in one go.
                self.assertLess(distances[-1], 0.21)
                first = next(i for i, d in enumerate(distances) if d < 0.21)
                self.assertLess(max(distances[first:]), 0.21)

    def test_the_opt_in_moves_a_pocket_wall_from_first_to_last(self):
        block = cq.Workplane("XY").box(40, 30, 10, centered=False)

        def cutout(z, inset):
            plane = cq.Workplane("XY").center(20, 15).workplane(offset=z)
            return plane.rect(28 - 2 * inset, 18 - 2 * inset).extrude(20)

        part = block.cut(cutout(4, 0).edges("|Z").fillet(4))
        config = settings()
        op = replace(config["operations"][0], surface=export_surface_mesh(part, max_error_mm=0.04))
        op = replace(op, floors=tuple(f for f in flat_floors(part) if f.z_mm < 5))
        # A square-cornered blank, its corners inside the part's rounded ones.
        config["stock"] = camlib.StockSpec.from_mesh(export_stock_mesh(block.cut(cutout(4.1, 1.2))), 0.4)
        # The pocket less the cutter's radius and the stock to leave.
        half = (14 - 3.2, 9 - 3.2)

        def at_wall(motion):
            ends = (motion["curve"][k] for k in ("start", "end"))
            return all(max(abs(x - 20) - half[0], abs(y - 15) - half[1]) > -0.01 for x, y, _ in ends)

        for finish in (False, True):
            with self.subTest(finish=finish):
                motions = []
                with Simulation(**dict(config, operations=(replace(op, finish_walls=finish),))) as run:
                    for event in run.run_operations():
                        if isinstance(event, Update):
                            motions.append(event.motion)
                        elif isinstance(event, VerificationUpdate):
                            self.assertEqual(event.status, "clear")
                walls = [at_wall(m) for m in level_cuts(motions, 4) if m["kind"] == "cut"]
                self.assertIn(True, walls)
                self.assertIn(False, walls)
                self.assertEqual(walls[-1], finish)

    def test_unmatched_trim_height_refuses_before_emitting_motion(self):
        config = settings()
        op = config["operations"][0]
        off_floor = replace(op, floors=(replace(op.floors[0], z_mm=6.5),))
        with Simulation(**dict(config, operations=(off_floor,))) as run:
            with self.assertRaisesRegex(SimulationError, "no matching horizontal mesh level"):
                for event in run.run_operations():
                    self.assertNotIsInstance(event, Update)

    def test_posted_wall_finish_passes_machine_stock_and_floor_material_checks(self):
        from camlib.material import SurfaceTarget
        from camlib.post import LoweringOptions, ToolSetting
        from camlib.verification import MaterialCheck
        from test_machine import model
        from test_post import fixture

        # Use a target enclosure finer than the default 0.001 mm material tolerance.
        config = settings(surface_error_mm=0.0004)
        op = replace(config["operations"][0], finish_walls=True)
        target = SurfaceTarget("round-boss", "1", op.surface, 0)
        checks = replace(config["verification"], material=(MaterialCheck(target),))
        setup = camlib.Setup(
            "top", config["stock"], config["tools"], (op,), config["initial_position_mm"], verification=checks
        )
        job = camlib.Job("round-boss", "1", (setup,))
        program = job.compile().setup("top").program_header()
        machine = replace(
            fixture()[1],
            tools=(
                ToolSetting.for_tool(
                    program.tools[0], number=1, length_register=1, position_after_mm=config["initial_position_mm"]
                ),
            ),
        )
        crash = replace(model(program, machine), initial_axes_mm=(0, 0, 14 + program.tools[0].gauge_length_mm))
        with job.post(
            "top",
            machine=replace(machine, crash_model=crash),
            lowering=LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0005),
        ) as posted:
            result = posted.export()
            material = posted.verification_status()["material"]
        self.assertEqual(material["target_id"], target.id)
        self.assertEqual(material["status"], "complete")
        self.assertEqual(material["gouge"]["definite_cells"], 0)
        self.assertEqual(result["accepted"], ())
        self.assertEqual(result["findings"], ())
        self.assertEqual(result["machine"]["status"], "clear")
        self.assertGreater(result["motions"], 0)


def blocks(x, y, heights):
    """The tops of blocks between the lines `x` and `y`, `heights[i][j]` high."""
    facets = []
    for i, column in enumerate(heights):
        for j, z in enumerate(column):
            a, b, c, d = ((x[i + k], y[j + m], z) for k, m in ((0, 0), (1, 0), (1, 1), (0, 1)))
            facets += [(a, b, c), (a, c, d)]
    return camlib.SurfaceMesh(facets)


class FlatBlocksTest(unittest.TestCase):
    """Flat over blocks of several heights (#729, #730)."""

    def run_flat(self, x, y, heights, *, diameter, stepover, surface=None, moves=None, floors=()):
        tool = ToolAssembly(
            "mill",
            camlib.EndMill(
                "em",
                diameter=diameter,
                flute_length=30,
                overall_length=90,
                shank_diameter=diameter,
                center_cutting=True,
            ),
            34,
            74,
            (HolderSection(34, 74, 12, 12),),
        )
        op = camlib.Flat(
            "flats",
            tool,
            surface or blocks(x, y, heights),
            0,
            stepover,
            20,
            feed_mm_min=800,
            plunge_mm_min=200,
            spindle_rpm=3000,
            tool_number=1,
            length_register=1,
            coolant="flood",
            entry=camlib.RampEntry(angle_deg=8, min_length_mm=1),
            floors=floors,
        )
        top = max(max(column) for column in heights) + 0.4
        with Simulation(
            stock=camlib.StockSpec((x[0], y[0], 0), (x[-1], y[-1], top), 0.5),
            tools=(tool,),
            operations=(op,),
            revision="1",
            initial_position_mm=(x[0] - 20, y[0] - 10, 45),
        ) as run:
            for event in run.run_operations():
                if isinstance(event, OperationUpdate) and event.stage == "end":
                    report = event.report
                elif moves is not None and isinstance(event, Update):
                    moves.append(event.motion)
        return report

    def test_a_pass_that_begins_where_the_last_one_left_needs_no_travel(self):
        # Found among random plates: a chain's start is the point the one
        # before it led out to, a rounding apart, and no line is that short.
        report = self.run_flat(
            (-40, -33, -7, 7, 14, 40),
            (-30, -15, -8, -1, 9, 30),
            ((2, 4, 2, 2, 4), (2, 8, 2, 4, 2), (8, 4, 8, 2, 2), (2, 4, 8, 8, 8), (2, 2, 8, 8, 8)),
            diameter=4,
            stepover=4 / 3,
        )
        self.assertEqual(report["runs_completed"], report["runs"])

    def test_a_ledge_narrower_than_the_outermost_pass_is_finished_and_a_channel_is_reported(self):
        # A step 1 mm wide round a block, under an 8 mm cutter.
        ledge = self.run_flat(
            (-20, -11, -10, 10, 11, 20),
            (-20, -11, -10, 10, 11, 20),
            tuple(
                tuple(8 if i == j == 2 else 4 if max(abs(i - 2), abs(j - 2)) == 1 else 2 for j in range(5))
                for i in range(5)
            ),
            diameter=8,
            stepover=2,
        )
        self.assertGreaterEqual(ledge["ledge_loops"], 1)
        self.assertNotIn("unreached", ledge)
        # A 6 mm channel between two blocks takes no 8 mm cutter.
        channel = self.run_flat((-20, -3, 3, 20), (-20, 20), ((8,), (4,), (8,)), diameter=8, stepover=2)
        (place,) = [p for p in channel["unreached"] if p["z_mm"] == 4]
        self.assertAlmostEqual(place["min_mm"][0], -3, places=1)
        self.assertAlmostEqual(place["max_mm"][0], 3, places=1)

    def test_sharp_parts_tip_to_tip_are_planned_round_and_not_cut(self):
        # Two wedges 8 mm high that meet in a point over a floor at 4 mm, in
        # the open and joined by a wall round them: from thin parts to a thin
        # way between two parts that no cutter enters.
        def wedges(angle, wall):
            cuts = sorted({0, angle, math.pi, math.pi + angle, *(math.pi * (k / 2 + 0.25) for k in range(4))})
            reach = 20 if wall else 30

            def out(a, reach):
                c, s = math.cos(a), math.sin(a)
                m = reach / max(abs(c), abs(s))
                return m * c, m * s

            facets = []
            for a, b in zip(cuts, [*cuts[1:], cuts[0] + math.tau], strict=True):
                z = 8 if (a + b) / 2 % math.pi < angle else 4
                facets.append(((0, 0, z), (*out(a, reach), z), (*out(b, reach), z)))
                if wall:
                    p, q, u, v = ((*out(c, m), 8) for m in (20, 30) for c in (a, b))
                    facets += [(p, u, v), (p, v, q)]
            return camlib.SurfaceMesh(facets)

        for degrees in (60, 29, 2, 0.5, 178):
            angle = math.radians(degrees)
            sides = (0, angle, math.pi, math.pi + angle)
            for wall in (False, True):
                with self.subTest(degrees=degrees, wall=wall):
                    moves = []
                    report = self.run_flat(
                        (-30, 30), (-30, 30), ((8,),), diameter=6, stepover=2, surface=wedges(angle, wall), moves=moves
                    )
                    self.assertEqual(report["runs_completed"], report["runs"])
                    if degrees == 178:
                        # The way between them is at most 1 mm wide.
                        self.assertIn(4, [place["z_mm"] for place in report["unreached"]])
                        continue
                    ends = [m["curve"]["end"] for m in moves if m["kind"] != "rapid"]
                    ends = [p for p in ends if abs(p[2] - 4) < 1e-6]
                    self.assertGreater(len(ends), 20)
                    # From the wedges' sides, 20 mm long at least.
                    nearest = min(
                        math.dist(p[:2], (t * math.cos(a), t * math.sin(a)))
                        for a in sides
                        for p in ends
                        for t in [min(20, max(0, p[0] * math.cos(a) + p[1] * math.sin(a)))]
                    )
                    self.assertAlmostEqual(nearest, 3, delta=2e-3)

    def test_floor_no_centre_reaches_is_named_however_small_and_corners_are_not(self):
        def places(x, y, heights):
            report = self.run_flat(x, y, heights, diameter=6, stepover=2)
            return [p for p in report.get("unreached", ()) if p["z_mm"] == 4]

        def pocket(x, y):
            return (-30, -x, x, 30), (-30, -y, y, 30), ((8, 8, 8), (8, 4, 8), (8, 8, 8))

        def notch(width, deep):
            return (-30, -width / 2, width / 2, 30), (-30, 0, deep, 30), ((4, 8, 8), (4, 4, 8), (4, 8, 8))

        # A closed pocket, a channel and a notch in a wall, all narrower than
        # the 6 mm cutter, the smallest under a square corner's rounding.
        for shape, area in (
            (pocket(0.5, 0.5), 1),
            (pocket(2.5, 2.5), 25),
            (pocket(20, 0.5), 40),
            (notch(1, 1.5), 1.5),
            (notch(0.5, 3), 1.5),
        ):
            with self.subTest(shape=shape[:2]):
                (place,) = places(*shape)
                self.assertAlmostEqual(place["area_mm2"], area, delta=0.02 * area + 0.03)
        # Its corners keep their rounding; the cutter fits.
        self.assertEqual(places(*pocket(10, 10)), [])

    def trims(self, x, y, heights, z):
        """The CAD floors of the blocks at the height z."""
        part = None
        for i, column in enumerate(heights):
            for j, high in enumerate(column):
                block = cq.Workplane("XY").box(x[i + 1] - x[i], y[j + 1] - y[j], high, centered=False)
                block = block.translate((x[i], y[j], 0))
                part = block if part is None else part.union(block)
        return tuple(f for f in flat_floors(part.clean()) if f.z_mm == z)

    def nearest(self, moves, z, box):
        """How near the ends of the moves at the height z come to the box
        (x0, y0, x1, y1)."""
        ends = [m["curve"][end] for m in moves if m["kind"] != "rapid" for end in ("start", "end")]
        return min(
            math.hypot(max(box[0] - x, 0, x - box[2]), max(box[1] - y, 0, y - box[3]))
            for x, y, high in ends
            if high == z
        )

    def test_cad_floors_are_finished_past_open_edges_and_up_to_walls(self):
        # A step at Z4 between a wall and a drop, from a ledge the cutter only
        # just covers from outside to one wider than it (#734).
        for width in (2, 4, 9):
            for stepover in (2, 4, 6):
                with self.subTest(width=width, stepover=stepover):
                    shape = (-30, -10, -10 + width, 30), (-20, 20), ((8,), (4,), (2,))
                    moves = []
                    report = self.run_flat(
                        *shape, diameter=8, stepover=stepover, moves=moves, floors=self.trims(*shape, 4)
                    )
                    self.assertEqual(report["levels_z_mm"], [4])
                    self.assertNotIn("unreached", report)
                    cuts = [m["curve"] for m in moves if m["kind"] != "rapid"]
                    cuts = [c for c in cuts if c["kind"] == "line" and c["start"][2] == c["end"][2] == 4]
                    self.assertTrue(cuts)

                    def off(p, curve):
                        (ax, ay, _), (bx, by, _) = curve["start"], curve["end"]
                        dx, dy = bx - ax, by - ay
                        t = min(1, max(0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
                        return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)

                    # Every point of the step is under a pass, and no pass
                    # comes nearer to the wall than the radius.
                    for i in range(11):
                        for j in range(81):
                            p = (-10 + width * i / 10, -20 + j / 2)
                            self.assertLess(min(off(p, c) for c in cuts), 4 + 2e-3, p)
                    self.assertGreater(self.nearest(moves, 4, (-30, -20, -10, 20)), 4 - 1e-3)

    def test_only_the_floor_a_trim_asks_for_is_cut_and_a_face_may_touch_itself(self):
        # Half of a floor: the other half, as high, is not cut into.
        corners = ((-30, -20), (0, -20), (0, 20), (-30, 20))
        shape = (-30, 0, 30), (-20, 20), ((4,), (4,))
        half = camlib.FlatFloor(4, PlanarRegion("half", (Component(Boundary.polygon(corners)),)))
        moves = []
        self.run_flat(*shape, diameter=6, stepover=2, moves=moves, floors=(half,))
        self.assertAlmostEqual(self.nearest(moves, 4, (0, -20, 30, 20)), 3, delta=1e-3)
        self.assertLess(min(m["curve"]["end"][0] for m in moves if m["curve"]["end"][2] == 4), -30)
        # A floor round two blocks that stand corner to corner in it, and one
        # no cutter fits in, which is named.
        shape = (-30, -10, 0, 10, 30), (-20, -10, 0, 10, 20), ((4,) * 4, (4, 8, 4, 4), (4, 4, 8, 4), (4,) * 4)
        report = self.run_flat(*shape, diameter=6, stepover=2, floors=self.trims(*shape, 4))
        self.assertEqual(report["runs_completed"], report["runs"])
        shape = (-30, -2, 2, 30), (-20, -2, 2, 20), ((8, 8, 8), (8, 4, 8), (8, 8, 8))
        floors = self.trims(*shape, 4) + self.trims(*shape, 8)
        (place,) = self.run_flat(*shape, diameter=6, stepover=2, floors=floors)["unreached"]
        self.assertAlmostEqual(place["area_mm2"], 16, delta=0.1)

    def test_edges_twice_the_overhang_apart_are_planned(self):
        # Grown by the 3 mm the centres hang out, the edges of a gap, a hole
        # and a notch of 6 mm meet in a line or a point (#737).
        grid = (-20, -3, 3, 20)
        jobs = {
            "gap": ((8, 8, 8), (2, 2, 2), (8, 8, 8)),
            "hole": ((8, 8, 8), (8, 2, 8), (8, 8, 8)),
            "notch": ((8, 8, 8), (8, 2, 2), (8, 8, 8)),
        }
        for name, heights in jobs.items():
            for floors in ((), self.trims(grid, grid, heights, 8)):
                with self.subTest(name, floors=bool(floors)):
                    moves = []
                    report = self.run_flat(grid, grid, heights, diameter=8, stepover=1, moves=moves, floors=floors)
                    self.assertEqual(report["runs_completed"], report["runs"])
                    # (A cutter of 8 fits in none of them, down at 2.)
                    self.assertFalse([place for place in report.get("unreached", ()) if place["z_mm"] == 8])
                    lines = [m["curve"] for m in moves if m["kind"] == "cut" and m["curve"]["kind"] == "line"]
                    ends = [c[end] for c in lines for end in ("start", "end") if c[end][2] == 8]
                    # Out past every side by the overhang, not further.
                    for axis in (0, 1):
                        self.assertAlmostEqual(max(e[axis] for e in ends), 23, delta=1e-3)
                        self.assertAlmostEqual(min(e[axis] for e in ends), -23, delta=1e-3)
