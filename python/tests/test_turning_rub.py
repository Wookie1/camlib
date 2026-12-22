"""Every part of a turning tool but its cutting face is held to the stock as
it is at each instant of a cutting move (#220).

Roughing a plain r 15 shaft from an r 20 bar in passes that run off the
bar's far end, so the stock a pass leaves shows nothing of what the tool met
on the way:

- an insert seated with 15 degrees of positive rake has its heel ahead of
  its major cutting edge (rake turns the insert about that edge, which runs
  almost radially on a 95 degree tool: the 3 mm body's bottom moves 0.78 mm
  along -Z, its 7 degrees of clearance give back 0.37 mm). The heel ploughs
  the shoulder the edge is about to cut. It reaches no deeper than the nose,
  which the old check compared;
- a holder head ahead of the insert, its underside below the bar's surface,
  runs into the bar before the insert has cut it;
- the same underside behind the insert follows it through what the pass has
  cut, and a flat or negative seat keeps the heel behind the edge: planned.
"""

import math
from pathlib import Path
import tempfile
import unittest

import camlib
from camlib import turning
from camlib.simulation import Simulation
from test_turning import job, tool

INSERT = camlib.TurningInsert.iso(included_angle_deg=80, approach_angle_deg=95, edge_length_mm=12, nose_radius_mm=0.8)


def rough(turning_tool):
    return job(
        stock=camlib.TurnStockSpec(-45, 0, 20),
        profile=((0, 0, 0), (15, 0, 0), (15, -40, 0)),
        tools=(camlib.TurnToolSetting(turning_tool, 1, 1),),
        operations=(camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000),),
    )


def seated(rake_deg):
    return tool("cnmg", INSERT, nose_radius_mm=0.8, width_mm=20, length_mm=100, seat=camlib.TurningSeat(rake_deg, 0))


def with_head(front_z_mm, underside_mm):
    """The insert under a head from ``front_z_mm`` (from the nose center;
    negative: ahead of it, toward -Z) whose underside is ``underside_mm``
    above the nose center."""
    outline = turning.Outline(
        (underside_mm, front_z_mm),
        (
            turning.Line((underside_mm + 30, front_z_mm)),
            turning.Line((underside_mm + 30, 20)),
            turning.Line((underside_mm, 20)),
            turning.Line((underside_mm, front_z_mm)),
        ),
    )
    return camlib.TurningTool(
        "cnmg",
        insert=INSERT,
        nose_radius_mm=0.8,
        side="outer",
        hand="right",
        holder=camlib.TurningHolder(outline, y_mm=(-10, 2)),
        seat=camlib.TurningSeat(0, 0),
        insert_thickness_mm=3,
        insert_clearance_deg=7,
    )


class BodyAgainstTheStockOfTheInstantTest(unittest.TestCase):
    def test_a_flat_or_negative_seat_keeps_the_heel_behind_the_edge(self):
        for rake in (0, -6):
            self.assertEqual(len(rough(seated(rake)).plan().reports), 1)

    def test_a_heel_ahead_of_the_cutting_edge_is_refused_on_the_first_pass(self):
        # The first pass: 2 mm deep, the nose (radius 0.8) at r 18.
        with self.assertRaisesRegex(
            Exception,
            r"rough: the insert's body below its cutting face would rub the stock \(.* moving to r 18\.800, z -48\.000",
        ):
            rough(seated(15)).plan()

    def test_a_head_ahead_of_the_insert_meets_the_uncut_bar(self):
        # The underside at r 18.8 + 1 = 19.8: 0.2 mm into the r 20 bar.
        with self.assertRaisesRegex(
            Exception,
            r"rough: the holder would hit stock the cutting edge has not yet cut away \(0\.199. mm .* moving to r 18\.800, z -48\.000",
        ):
            rough(with_head(-1.5, 1)).plan()

    def test_the_same_head_behind_the_insert_follows_it(self):
        self.assertEqual(len(rough(with_head(1, 1)).plan().reports), 1)


def move(id, operation, tool, kind, curve):
    """A given move of the nose center; ``curve``: two (r, z) points for a line, or a curve's dict."""
    if not isinstance(curve, dict):
        (r0, z0), (r1, z1) = curve
        curve = dict(kind="line", start=[r0, 0, z0], end=[r1, 0, z1])
    feed = None if kind == "rapid" else 100
    return dict(id=id, operation=operation, tool=tool, kind=kind, curve=curve, feed_mm_min=feed)


def simulation(**changes):
    """A lathe run fed its moves, the program moving the nose center, on a bar faced at z 0 with an r 15 part in it."""
    values = dict(
        stock=camlib.TurnStockSpec(-60, 0, 20),
        profile=((0, 0, 0), (15, 0, 0), (15, -40, 0)),
        controlled_point="nose_center",
    )
    values.update(changes)
    return Simulation(**job(**values).job.compile().setup("lathe").simulation_options())


def square(id, rake_deg, *, edge_length_mm=12, nose_radius_mm=0.8, clearance_deg=7):
    """An 80 degree insert leading square to the feed (a 90 degree approach), 3 mm thick. Its major edge runs
    radially, so a seat's rake moves the body below the face along z alone."""
    insert = camlib.TurningInsert.iso(
        included_angle_deg=80,
        approach_angle_deg=90,
        edge_length_mm=edge_length_mm,
        nose_radius_mm=nose_radius_mm,
    )
    return tool(
        id,
        insert,
        nose_radius_mm=nose_radius_mm,
        width_mm=20,
        length_mm=100,
        seat=camlib.TurningSeat(rake_deg, 0),
        insert_clearance_deg=clearance_deg,
    )


def heel(nose_radius_mm, clearance_deg, rake_deg):
    """Points (x, z) from the nose center, with the true radius's y, on the front of such an insert's bottom, 3 mm
    below its face: the nose left there (its radius less 3 tan(clearance)) and 1 mm of the major side above it,
    turned by the seat's rake (z' = z cos + y sin, y' = y cos - z sin)."""
    left = nose_radius_mm - 3 * math.tan(math.radians(clearance_deg))
    outline = [(-left * math.sin(a), -left * math.cos(a)) for a in (math.radians(5 * k) for k in range(19))]
    outline += [(0.1 * k, -left) for k in range(1, 11)]
    c, s = math.cos(math.radians(rake_deg)), math.sin(math.radians(rake_deg))
    return [(x, z * c - 3 * s, -3 * c - z * s) for x, z in outline]


class EarlierSweepsTest(unittest.TestCase):
    """What an earlier sweep of the cutting face cleared is known to the checks of the rest of the tool (#252). Each
    clear case was refused; beside each, a near twin that truly rubs still is."""

    # A flat insert turns the bar to r 16 and stops with its front at z -20.1, inside the stock bin [-20.25, -20]; one
    # whose heel leans ahead of its edge then follows, 0.1 mm farther out.
    TOOLS = (camlib.TurnToolSetting(square("flat", 0), 1, 1), camlib.TurnToolSetting(square("raked", 15), 2, 2))
    OPERATIONS = (
        camlib.TurnRough("first", "flat", feed_mm_rev=0.25, rpm=1000),
        camlib.TurnFinish("second", "raked", feed_mm_rev=0.1, rpm=1200),
    )
    FIRST = (
        move(1, "first", "flat", "rapid", ((30, 20), (16.8, 20))),
        move(2, "first", "flat", "rapid", ((16.8, 20), (16.8, 4))),
        move(3, "first", "flat", "cut", ((16.8, 4), (16.8, -19.3))),
        move(4, "first", "flat", "retract", ((16.8, -19.3), (17.3, -18.8))),
        move(5, "first", "flat", "rapid", ((17.3, -18.8), (30, -18.8))),
        move(6, "first", "flat", "rapid", ((30, -18.8), (30, 20))),
        move(7, "second", "raked", "rapid", ((30, 20), (16.9, 20))),
        move(8, "second", "raked", "rapid", ((16.9, 20), (16.9, 4))),
    )

    def second(self, z_mm):
        return move(9, "second", "raked", "cut", ((16.9, 4), (16.9, z_mm)))

    def uncut_by_the_first(self, z_mm):
        """The heel's points, with the second insert at ``z_mm``, in material the first pass did not cut: from the
        drawing (its nose, and square to the bar's surface at z -20.1 above its center)."""
        points = [(z_mm + z, math.hypot(16.9 + x, y)) for x, z, y in heel(0.8, 7, 15)]
        in_bar = [(z, r) for z, r in points if z < 0 and r < 20]
        self.assertTrue(any(z < -20 for z, _ in in_bar))
        return [
            (z, r)
            for z, r in in_bar
            if not (r >= 16.8 and z >= -20.1 or r >= 16 and z >= -19.3 or math.hypot(z + 19.3, r - 16.8) <= 0.8)
        ]

    def test_a_heel_beside_the_wall_an_earlier_pass_left_inside_a_bin(self):
        self.assertEqual(self.uncut_by_the_first(-18.85), [])
        with simulation(tools=self.TOOLS, operations=self.OPERATIONS) as sim:
            list(sim.motions(self.FIRST))
            before = sim.state.clone()
            (update,) = list(sim.motions([self.second(-18.85)]))
            after = sim.state.stock()
        # The bin itself keeps the bar's radius: what the first pass cut in it is known beside that.
        stock = before.stock()
        (cell,) = [stock["cells"][k] for k in range(len(stock["cells"])) if -60 + 0.25 * k == -20.25]
        self.assertEqual(cell["outer"]["upper_mm"], 20)
        self.assertTrue(any(-20.1 <= r[0] and r[1] <= -20 and r[3] == 20 for r in stock["nose_rings"]))
        # Shown partway from that stock alone, and from a checkpoint of it.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "stock.checkpoint"
            before.write_checkpoint(path)
            restored = before.clone()
            restored.restore_checkpoint(path)
        self.assertEqual(restored.stock(), stock)
        for state in (before, restored):
            for fraction in (0.5, 0.999):
                state.preview(update.frame, fraction)
            self.assertEqual(state.preview(update.frame, 1.0).stock()["cells"], after["cells"])

    def test_the_same_heel_a_tenth_farther_is_in_the_bar(self):
        self.assertTrue(self.uncut_by_the_first(-18.95))
        with simulation(tools=self.TOOLS, operations=self.OPERATIONS) as sim:
            list(sim.motions(self.FIRST))
            with self.assertRaisesRegex(
                Exception,
                r"second: the insert's body below its cutting face would rub the stock \(.* r 16\.900, z -18\.950",
            ):
                list(sim.motions([self.second(-18.95)]))

    def along_an_arc(self, rake_deg):
        """A small insert into the bar's end along 3 mm of a radius 100 arc, which is checked in one piece."""
        cutter = square("small", rake_deg, edge_length_mm=1.5, nose_radius_mm=0.4, clearance_deg=3)
        center = 19.6 + math.sqrt(100**2 - 1.5**2)
        arc = dict(
            kind="arc",
            start=[19.6, 0, 0.9],
            end=[19.6, 0, -2.1],
            center=[center, 0, -0.6],
            plane="xz",
            sweep_rad=-2 * math.asin(0.015),
        )
        moves = (
            move(1, "arc", "small", "rapid", ((30, 20), (19.6, 20))),
            move(2, "arc", "small", "rapid", ((19.6, 20), (19.6, 0.9))),
            move(3, "arc", "small", "cut", arc),
        )
        with simulation(
            tolerance_mm=0.05,
            tools=(camlib.TurnToolSetting(cutter, 1, 1),),
            operations=(camlib.TurnRough("arc", "small", feed_mm_rev=0.25, rpm=1000),),
        ) as sim:
            return list(sim.motions(moves))

    def test_a_heel_follows_its_face_along_an_arc_piece(self):
        # Raked back by 15 degrees, the insert's bottom reaches 1.92 mm behind the nose center (its face 1.55): at the
        # arc's end, 0.18 mm into the bar at r 19.56, where the face cut to r 19.2 on the way and no longer is.
        c, s = math.cos(math.radians(15)), math.sin(math.radians(15))
        self.assertAlmostEqual(1.18726 * c + 3 * s, 1.923, places=3)
        self.assertEqual(len(self.along_an_arc(-15)), 3)

    def test_a_heel_ahead_of_its_face_along_an_arc_piece_rubs(self):
        # Raked forward by 12 degrees, its bottom's front is 0.861 mm ahead of the nose center and 0.461 ahead of the
        # face, clear of the bar's end at the start and in material the face has not reached at every later instant.
        front = min(z for _, z, _ in heel(0.4, 3, 12))
        self.assertAlmostEqual(front, -0.861, places=3)
        lowest = min(math.hypot(19.6 + x, y) for x, z, y in heel(0.4, 3, 12) if z < -0.6)
        self.assertLess(lowest, 19.9)
        with self.assertRaisesRegex(Exception, "arc: the insert's body below its cutting face would rub the stock"):
            self.along_an_arc(12)

    def thread_with_a_finger(self, behind_mm):
        """One pass of a 4 mm lead, 1.6 deep in an r 15 bar, by a 60 degree tooth (its nose center at r 13.5) whose
        holder has a finger 0.2 wide reaching down to r 14, ``behind_mm`` behind the tooth."""
        front = min(behind_mm - 1, -1)
        corners = (
            (2.5, behind_mm - 0.1),
            (2.5, front),
            (30, front),
            (30, 20),
            (2.5, 20),
            (2.5, behind_mm + 0.1),
            (0.5, behind_mm + 0.1),
            (0.5, behind_mm - 0.1),
        )
        outline = turning.Outline(corners[-1], tuple(turning.Line(p) for p in corners))
        cutter = camlib.TurningTool(
            "thread60",
            insert=camlib.ThreadInsert(60, 3),
            nose_radius_mm=0.1,
            side="outer",
            hand="right",
            holder=camlib.TurningHolder(outline, y_mm=(-0.5, 0.5)),
            seat=camlib.TurningSeat(0, 0),
            insert_thickness_mm=3,
            insert_clearance_deg=7,
        )
        thread = camlib.TurnThread("thread", "thread60", 0, -36, 15, 4, 1.6, 1, 0, 0, rpm=600)
        moves = (
            move(1, "thread", "thread60", "rapid", ((30, 20), (13.5, 20))),
            move(2, "thread", "thread60", "rapid", ((13.5, 20), (13.5, 6))),
            move(3, "thread", "thread60", "thread", ((13.5, 6), (13.5, -30))),
        )
        with simulation(
            stock=camlib.TurnStockSpec(-60, 0, 15),
            tools=(camlib.TurnToolSetting(cutter, 1, 1),),
            operations=(thread,),
        ) as sim:
            return list(sim.motions(moves))

    def test_a_finger_a_lead_behind_its_tooth_is_in_the_groove(self):
        # At the finger's tip, 0.5 above the tooth's nose center, the groove is 0.5 tan 30 + 0.1 / cos 30 = 0.404 wide
        # each way. The finger is 0.1, and its sides' material met the tooth up to 0.5 / 14 / 2 pi of a turn away from
        # one turn before: 0.023 mm of the lead.
        half = 0.5 * math.tan(math.radians(30)) + 0.1 / math.cos(math.radians(30))
        self.assertGreater(half, 0.1 + 4 * math.atan2(0.5, 14) / math.tau + 0.2)
        self.assertEqual(len(self.thread_with_a_finger(4)), 3)

    def test_a_finger_on_the_crest_or_ahead_of_its_tooth_rubs(self):
        # Half a lead behind, on the crest (r 15); a lead behind and 0.35 off, in the groove's flank; a lead ahead, in
        # the bar not cut yet.
        for behind in (2, 4.35, -4):
            with (
                self.subTest(behind=behind),
                self.assertRaisesRegex(Exception, "thread: the holder would hit the stock"),
            ):
                self.thread_with_a_finger(behind)

    def test_the_benchmark_times_the_rub_checks_of_a_plan(self):
        from camlib._buffers import native

        with Simulation(**job().job.compile().setup("lathe").simulation_options()) as sim:
            manifest = sim.state.canonical_manifest.decode()
        planning, rub = native.turn_plan_seconds(manifest)
        self.assertTrue(0 < rub < planning, (planning, rub))
        with self.assertRaises(ValueError):
            native.turn_plan_seconds("{}")


class NotClearedTest(unittest.TestCase):
    """What the cutting face has not cleared is not taken as clear (#252): the bar over the nose in front of an edge
    that leans back from it, and a thread's groove under its tooth as if it ran square to the axis. Each case that rubs
    was planned; beside each, a near twin that is clear still is."""

    @staticmethod
    def edge(height_mm):
        """Where the 95 degree edge is (z from the nose center, radius 0.8) at a height above it."""
        lean = math.radians(5)
        return -0.8 / math.cos(lean) + height_mm * math.tan(lean)

    def test_a_head_over_the_nose_in_front_of_the_edge_meets_the_bar(self):
        # The first pass's nose center is at r 18.8 in the r 20 bar, the head's underside 1 mm above it. Between there
        # and the bar's surface the edge has cut to z -0.716 .. -0.698 from the nose center; the nose's front is at
        # -0.8. A head to -0.75 stands in the bar the edge has yet to cut. Above the plane of the face the bar comes down
        # as the last turn left it, the 0.25 mm feed farther back: one to -0.4 follows the edge.
        self.assertTrue(-0.8 < -0.75 < self.edge(1) and self.edge(1.2) + 0.25 < -0.4)
        with self.assertRaisesRegex(
            Exception,
            r"rough: the holder would hit stock the cutting edge has not yet cut away \(.* moving to r 18\.800, z -48\.000",
        ):
            rough(with_head(-0.75, 1)).plan()
        self.assertEqual(len(rough(with_head(-0.4, 1)).plan().reports), 1)

    def after_a_pass(self, first, heel_front_mm):
        """The bar turned to r 16 by ``first`` (nose center at r 16.8, its nose's front stopping at z -20.01), then a
        tool whose heel leans 1.1934 mm ahead of its nose center, 0.5 farther out, to where its heel's front is at
        ``heel_front_mm``."""
        end = heel_front_mm + 1.1934
        moves = (
            move(1, "first", "flat", "rapid", ((30, 20), (16.8, 20))),
            move(2, "first", "flat", "rapid", ((16.8, 20), (16.8, 4))),
            move(3, "first", "flat", "cut", ((16.8, 4), (16.8, -19.21))),
            move(4, "first", "flat", "retract", ((16.8, -19.21), (17.3, -18.71))),
            move(5, "first", "flat", "rapid", ((17.3, -18.71), (30, -18.71))),
            move(6, "first", "flat", "rapid", ((30, -18.71), (30, 20))),
            move(7, "second", "raked", "rapid", ((30, 20), (17.3, 20))),
            move(8, "second", "raked", "rapid", ((17.3, 20), (17.3, 4))),
            move(9, "second", "raked", "cut", ((17.3, 4), (17.3, end))),
        )
        tools = (camlib.TurnToolSetting(first, 1, 1), camlib.TurnToolSetting(square("raked", 15), 2, 2))
        with simulation(tools=tools, operations=EarlierSweepsTest.OPERATIONS) as sim:
            list(sim.motions(moves))
            return sim.state.stock()

    def test_a_heel_meets_the_overhang_an_earlier_pass_left(self):
        leaning = tool("flat", INSERT, nose_radius_mm=0.8, width_mm=20, length_mm=100)
        # The bar stands over the first pass's nose up to where its edge was at the surface, 3.2 above the center.
        overhang = -19.21 + self.edge(3.2)
        self.assertAlmostEqual(overhang, -19.733, places=3)
        c, s = math.cos(math.radians(15)), math.sin(math.radians(15))
        self.assertAlmostEqual((0.8 - 3 * math.tan(math.radians(7))) * c + 3 * s, 1.1934, places=4)
        self.assertTrue(-19.85 < overhang < -19.65)
        with self.assertRaisesRegex(Exception, "second: the insert's body below its cutting face would rub the stock"):
            self.after_a_pass(leaning, -19.85)
        stock = self.after_a_pass(leaning, -19.65)
        # The bins the overhang is in keep the bar's radius; beside it the stock says what the pass opened.
        cells = {-60 + 0.25 * k: cell["outer"]["upper_mm"] for k, cell in enumerate(stock["cells"])}
        self.assertEqual([cells[z] for z in (-20.25, -20, -19.75)], [20] * 3)
        self.assertLess(cells[-19.5], 16.8)
        self.assertTrue(any(abs(r[0] - overhang) < 1e-3 and r[2] < 16.8 and r[3] == 20 for r in stock["nose_rings"]))
        # Behind an edge square to the axis there is none, and the same place is clear.
        self.after_a_pass(square("flat", 0), -19.85)

    @staticmethod
    def three_starts(clearance_deg, inclination_deg, starts=3):
        """A thread 1.6 deep on an r 15 bar, 4 mm pitch: with three starts, 12 mm a turn."""
        cutter = tool(
            "thread60",
            camlib.ThreadInsert(60, 3),
            nose_radius_mm=0.1,
            width_mm=16,
            length_mm=60,
            seat=camlib.TurningSeat(0, inclination_deg),
            insert_clearance_deg=clearance_deg,
        )
        return job(
            stock=camlib.TurnStockSpec(-60, 0, 15),
            profile=((0, 0, 0), (15, 0, 0), (15, -40, 0)),
            tools=(camlib.TurnToolSetting(cutter, 1, 1),),
            operations=(camlib.TurnThread("thread", "thread60", 0, -30, 15, 4, 1.6, 1, 0, 0, rpm=200, starts=starts),),
        )

    @staticmethod
    def flank_in_the_wall(clearance_deg, inclination_deg, lead_mm):
        """How far the flank of that insert's bottom, 3 mm below its face and 1.15 above its nose center (r 13.5), is
        in the wall of the groove: along the axis, on the side the pass leads with (toward -Z). The bar beside it
        turned through ``turn`` since it was in the plane of the face, at the radius it is at, and the tool went
        ``lead_mm`` a turn."""
        half = math.radians(30)
        recede = 3 * math.tan(math.radians(clearance_deg))
        r = 14.65
        x = -(1.15 * math.tan(half) + (0.1 - recede) / math.cos(half))
        tilt = math.radians(-inclination_deg)
        z, y = x * math.cos(tilt) + 3 * math.sin(tilt), x * math.sin(tilt) - 3 * math.cos(tilt)
        # In the plane y = z tan(tilt), the tool then turn / 2 pi of a lead back.
        turn = 0
        for _ in range(50):
            then = z - lead_mm * turn / math.tau
            turn = math.asin(then * math.tan(tilt) / math.hypot(r, y)) - math.atan2(y, r)
        then = z - lead_mm * turn / math.tau
        above = 1.15 + math.hypot(r, y) * math.cos(math.atan2(y, r) + turn) - r
        return -then / math.cos(tilt) - (above * math.tan(half) + 0.1 / math.cos(half))

    def test_a_steep_leads_groove_is_in_the_flank_under_the_leading_edge(self):
        self.assertGreater(self.flank_in_the_wall(2, 0, 12), 0.05)
        with self.assertRaisesRegex(
            Exception,
            r"thread: the insert's body below its cutting face would rub the stock \(.* the thread climbs 12\.000 mm a "
            r"turn, 8\.11 degrees at its root",
        ):
            self.three_starts(2, 0).plan()

    def test_clearance_or_a_seat_at_the_threads_angle_clears_it(self):
        for clearance, inclination in ((12, 0), (2, -8.11)):
            with self.subTest(clearance=clearance, inclination=inclination):
                self.assertLess(self.flank_in_the_wall(clearance, inclination, 12), -0.05)
                self.assertEqual(self.three_starts(clearance, inclination).plan().reports[0]["passes"], 3)
        # One start of the same pitch, the usual insert: far from it.
        self.assertLess(self.flank_in_the_wall(7, 0, 4), -0.2)
        self.assertEqual(self.three_starts(7, 0, starts=1).plan().reports[0]["passes"], 1)


if __name__ == "__main__":
    unittest.main()
