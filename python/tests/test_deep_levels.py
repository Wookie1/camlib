"""Operations deeper than the flutes (#727), run as a job runs them: 24 mm deep in levels of 8 mm under flutes of 10.

The stock-contact check judges every move of the run, the shank, neck and holder of each against the stock as it is
then; the simulated stock is compared with the shape asked for. (`tests/deep_levels.rs` follows the moves without the
stock model.) A tool that cannot reach is refused by name."""

from collections import Counter
from dataclasses import replace
import math
import struct
import unittest

import camlib
from camlib.motion import Line
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import (
    OperationUpdate,
    ReachRefused,
    Simulation,
    SimulationError,
    Update,
    VerificationUpdate,
)
from camlib.tools import Neck

from test_deep_roughing import pocket as pocket_part

TOP, FLOOR, CELL = 26.0, 2.0, 0.5
LOW, HIGH = (-40, -25), (40, 25)
BLOCK, PART = (-30, -15, 30, 15), (-20, -10, 20, 10)
CUTTING = dict(feed_mm_min=800, spindle_rpm=3000, tool_number=1, length_register=1, coolant="flood")
FED = dict(plunge_mm_min=200, **CUTTING)


def mill(slimmer_mm=0, stickout=34, flutes=10, make=camlib.EndMill, **end):
    """An 8 mm end mill; above its flutes its shank, or a neck this much slimmer on each side."""
    neck = Neck(8 - 2 * slimmer_mm, 22) if slimmer_mm else None
    cutter = make(
        "e8",
        diameter=8,
        flute_length=flutes,
        overall_length=80,
        shank_diameter=8,
        neck=neck,
        center_cutting=True,
        **end,
    )
    holder = (camlib.HolderSection(stickout, stickout + 40, 12, 12),)
    return camlib.ToolAssembly("d8", cutter, stickout, stickout + 40, holder)


def region(box, holes=()):
    def corners(b):
        x0, y0, x1, y1 = b
        return Boundary.polygon(((x0, y0), (x1, y0), (x1, y1), (x0, y1)))

    return PlanarRegion("r", (Component(corners(box), tuple(corners(h) for h in holes)),))


def pocket(tool, step=8, **options):
    return camlib.Pocket("deep", tool, region(BLOCK), TOP, FLOOR, step, 3, 36, **FED, **options)


def contour(tool, step=8, **options):
    return camlib.Contour("deep", tool, region(PART), FLOOR, step, 36, **FED, **options)


def slot(tool, step=8, **options):
    options = dict(dict(entry=camlib.HelicalEntry(3), boundary_tolerance_mm=0.05, entry_feed_mm_min=200), **options)
    return camlib.TrochoidalSlot("deep", tool, (-25, 0), (25, 0), 12, TOP, FLOOR, step, 36, **CUTTING, **options)


def bore(tool, step=8, **options):
    options = dict(dict(entry_feed_mm_min=200, retract_feed_mm_min=800), **options)
    return camlib.Bore("deep", tool, ((0, 0),), 20, FLOOR, step, 36, **CUTTING, **options)


def trace(tool, step, path, **options):
    return camlib.Trace("deep", tool, (path,), TOP, FLOOR, step, 36, **FED, **options)


GROOVE = camlib.TracePath((-25, -10), (camlib.TraceLine((25, -10)),))
RING = camlib.TracePath(
    (-20, -10),
    tuple(camlib.TraceLine(p) for p in ((20, -10), (20, 10), (-20, 10), (-20, -10))),
)

FOUR = (pocket, contour, slot, bore)


def run(tool, *operations):
    """The moves, the reports, the cells' (centre, upper bound) and what the stock-contact check said."""
    moves, reports, statuses = [], [], set()
    with Simulation(
        stock=camlib.StockSpec((*LOW, 0), (*HIGH, TOP), CELL),
        tools=(tool,),
        operations=operations,
        revision="1",
        initial_position_mm=(-60, -40, 40),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    ) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update):
                moves.append(u.motion)
            elif isinstance(u, OperationUpdate) and u.stage == "end":
                reports.append(u.report)
            elif isinstance(u, VerificationUpdate) and u.status is not None:
                statuses.add(u.status)
        s = sim.state
        cells = [
            ((LOW[0] + (i % s.nx + 0.5) * s.dx, LOW[1] + (i // s.nx + 0.5) * s.dy), s.heights[2 * i + 1])
            for i in range(s.nx * s.ny)
        ]
    return moves, reports, cells, statuses


def within(box, p, by):
    x0, y0, x1, y1 = box
    return x0 + by < p[0] < x1 - by and y0 + by < p[1] < y1 - by


class DeepLevels(unittest.TestCase):
    def cut(self, cells, inside, least):
        """The cells whose centre is ``inside`` are down to the floor."""
        heights = [upper for p, upper in cells if inside(p)]
        self.assertGreater(len(heights), least)
        self.assertLess(max(heights), FLOOR + 0.001)

    def test_each_operation_reaches_the_depth_in_levels_with_a_shank_and_with_a_neck(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            for operation, inside, least in (
                (pocket(tool), lambda p: within(BLOCK, p, 1) and abs(p[0]) < 26, 3000),
                (pocket(tool, entry=camlib.HelicalEntry(3)), lambda p: within(BLOCK, p, 1) and abs(p[0]) < 26, 3000),
                # (Clear of the rounding outside the part's corners.)
                (contour(tool), lambda p: band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10), 1500),
                (slot(tool), lambda p: abs(p[0]) < 25 and abs(p[1]) < 5, 900),
                (bore(tool), lambda p: p[0] ** 2 + p[1] ** 2 < 81, 900),
                (bore(tool, path_strategy="spiral"), lambda p: p[0] ** 2 + p[1] ** 2 < 81, 900),
            ):
                with self.subTest(type(operation).__name__, slimmer=slimmer):
                    moves, (report,), cells, statuses = run(tool, operation)
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)
                    self.assertEqual(report["depth_passes"], 3)
                    self.cut(cells, inside, least)
                    if isinstance(operation, camlib.Contour):
                        kept = [upper for p, upper in cells if within(PART, p, 1)]
                        self.assertEqual(min(kept), TOP)

    def test_a_flat_at_the_foot_of_a_deep_pocket_is_finished_after_roughing(self):
        # Roughing leaves 0.5 mm on the walls and 0.3 on the floor; the floor's passes keep 1.2 off the walls.
        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            with self.subTest(slimmer=slimmer):
                rough = camlib.Roughing(
                    "rough",
                    tool,
                    pocket_part(),
                    top_z_mm=TOP,
                    floor_z_mm=FLOOR,
                    stepdown_mm=8,
                    clearance_z_mm=36,
                    clearing=camlib.OffsetClearing(3),
                    radial_allowance_mm=0.5,
                    bottom_allowance_mm=0.3,
                    **FED,
                )
                floor = camlib.Flat(
                    "floor",
                    tool,
                    pocket_part(),
                    0,
                    2.7,
                    36,
                    radial_stock_to_leave_mm=1.2,
                    entry=camlib.RampEntry(3, min_length_mm=5),
                    **FED,
                )
                _, reports, cells, statuses = run(tool, rough, floor)
                self.assertEqual(statuses, {"clear"})
                self.assertIn("reach_proof", reports[1])
                self.assertIn(2, [round(z, 6) for z in reports[1]["levels_z_mm"]])
                # It comes down on arcs, as with flutes that reach (#732).
                self.assertGreater(reports[1]["arc_ramps"], 0)
                self.cut(cells, lambda p: within(BLOCK, p, 4), 4000)
        # Without the roughing the same passes stand in solid stock.
        with self.assertRaises(ReachRefused) as caught:
            run(tool, floor)
        self.assertIn("remove that stock first (roughing)", str(caught.exception))

    def test_tabs_as_high_as_they_are_asked_for(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        leads = dict(lead_in_mm=1, lead_out_mm=1, lead_in_arc=camlib.ArcLead(3), lead_out_arc=camlib.ArcLead(3))
        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            for height, step, shape in (
                (3, 10, "triangle"),
                (6, 10, "rectangle"),
                (9, 5, "triangle"),
                (9, 8, "rectangle"),
                (12, 8, "triangle"),
                (12, 10, "rectangle"),
            ):
                with self.subTest(slimmer=slimmer, height=height, step=step, shape=shape):
                    tabs = camlib.Tabs(4, height, 4, shape=shape)
                    _, (report,), cells, statuses = run(tool, contour(tool, step, tabs=tabs, **leads))
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)
                    beside = [upper for p, upper in cells if band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10)]
                    self.assertLess(max(beside), FLOOR + height + 0.01)
                    self.assertGreater(max(beside), FLOOR + height - 0.01)
                    self.assertEqual(min(upper for p, upper in cells if within(PART, p, 1)), TOP)

    def test_a_ramp_under_wear_compensation_is_entered_at_every_level(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        for slimmer in (0, 0.25):
            with self.subTest(slimmer=slimmer):
                tool = mill(slimmer)
                operation = contour(tool, compensation="wear", entry=camlib.RampEntry(5), lead_in_mm=5, lead_out_mm=5)
                moves, (report,), cells, statuses = run(tool, operation)
                self.assertEqual(statuses, {"clear"})
                self.assertEqual(report["depth_passes"], 3)
                self.cut(cells, lambda p: band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10), 1500)
                # Never fed straight down into the stock.
                for m in moves:
                    a, b = m["curve"]["start"], m["curve"]["end"]
                    if m["kind"] != "rapid" and a[:2] == b[:2]:
                        self.assertTrue(b[2] >= a[2] or b[2] >= TOP, m)

    def test_a_rounded_cutter_traces_in_levels_and_says_how_deep_one_may_be(self):
        ends = ((dict(make=camlib.BallEndMill), 6), (dict(make=camlib.BullEndMill, corner_radius=1), 9))
        for end, step in ends:
            for slimmer in (0, 0.25):
                tool = mill(slimmer, **end)
                for name, path, options in (
                    ("groove", GROOVE, {}),
                    ("ring", RING, {}),
                    ("ramped ring", RING, dict(entry=camlib.RampEntry(5))),
                ):
                    with self.subTest(name, end=end, slimmer=slimmer):
                        _, (report,), cells, statuses = run(tool, trace(tool, step, path, **options))
                        self.assertEqual(statuses, {"clear"})
                        self.assertIn("reach_proof", report)
                        # Along the first side, where the cells beside the path's middle lie, and beyond its edge.
                        along = [upper for p, upper in cells if abs(p[0]) < 15 and abs(p[1] + 10) < 0.5]
                        self.assertGreater(len(along), 100)
                        self.assertLess(max(along), FLOOR + 0.1)
                        self.assertEqual(min(u for p, u in cells if abs(p[0]) < 15 and p[1] < -14.5), TOP)
                with self.subTest("too deep", end=end, slimmer=slimmer):
                    with self.assertRaisesRegex(ReachRefused, f"no deeper than {step} mm") as caught:
                        run(tool, trace(tool, step + 0.5, GROOVE))
                    self.assertEqual(caught.exception.refusal.operation, "deep")

    def test_a_deep_slot_steps_as_far_in_every_pass_over_a_deep_pocket(self):
        for slimmer in (0, 0.25):
            with self.subTest(slimmer=slimmer):
                tool = mill(slimmer)
                across = camlib.Pocket("across", tool, region((-10, -15, 10, 15)), TOP, FLOOR, 8, 3, 36, **FED)
                _, (_, report), cells, statuses = run(tool, across, slot(tool))
                self.assertEqual(statuses, {"clear"})
                self.assertGreater(report["measured_steps"], 0)
                self.assertEqual(report["measured_steps"] % report["depth_passes"], 0)
                self.assertLessEqual(report["max_bounded_engagement_deg"], 90)
                self.cut(cells, lambda p: abs(p[0]) < 25 and abs(p[1]) < 5, 900)

    def test_a_holder_that_would_meet_the_stock_is_refused_naming_it(self):
        for make in FOUR:
            with self.subTest(make.__name__), self.assertRaises(ReachRefused) as caught:
                run(mill(stickout=14), make(mill(stickout=14)))
            r = caught.exception.refusal
            self.assertEqual((r.operation, r.tool, r.limit, r.holder_section), ("deep", "d8", "holder", 0))
            self.assertEqual((r.top_z_mm, r.depth_available_mm), (TOP, 14))

    def test_a_pass_deeper_than_the_flutes_is_refused(self):
        tool = mill()
        for make in FOUR:
            with self.subTest(make.__name__, step=24):
                with self.assertRaisesRegex(ReachRefused, "stepdown_mm 24.*cutting length 10") as caught:
                    run(tool, make(tool, step=24))
                self.assertEqual(caught.exception.refusal.limit, "cutting_length")

    def test_levels_as_deep_as_the_flutes_are_long_are_taken(self):
        for make in FOUR:
            for slimmer in (0, 0.25):
                with self.subTest(make.__name__, slimmer=slimmer):
                    tool = mill(slimmer, flutes=8)
                    _, (report,), _, statuses = run(tool, make(tool))
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)

    def test_a_depth_within_the_flutes_is_as_it_was(self):
        for make in FOUR:
            with self.subTest(make.__name__):
                # A hair over the depth, and well over it.
                near, (report,), *_ = run(mill(flutes=24.01), make(mill(flutes=24.01)))
                far, *_ = run(mill(flutes=30), make(mill(flutes=30)))
                self.assertEqual(near, far)
                self.assertNotIn("reach_proof", report)


TILTED = (0, 90, 30)


def tilted(deg):
    """The setup that looks at the part turned ``deg`` about its X axis."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if deg == 90:
        c, s = 0, 1
    return camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, c, s), (0, -s, c))


def turned_blank(frame, top):
    """The 80 x 50 mm block, ``top`` high in the setup's coordinates, as solid stock in the part's."""
    corners = [
        tuple(x * frame.x[k] + y * frame.y[k] + z * frame.z[k] for k in range(3))
        for z in (0, top)
        for x, y in ((-40, -25), (40, -25), (40, 25), (-40, 25))
    ]
    sides = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    mesh = camlib.StockMesh(corners, [t for a, b, c, d in sides for t in ((a, b, c), (a, c, d))])
    low, high = ([pick(p[k] for p in corners) for k in range(3)] for pick in (min, max))
    return camlib.DexelStockSpec(low, high, cell_size_mm=CELL, blank=mesh)


def turned_job(deg, tool, op, *before):
    """Face the block to TOP, then the operation, in a setup turned ``deg``; ``before`` are setups made first."""
    return turned_run(deg, tool, (op,), *before)[0]


def turned_run(deg, tool, ops, *before):
    """`turned_job` with several operations: the stock, and how many moves each made."""
    frame = tilted(deg)
    # Over the highest corner of the stock's box, wherever that is in the setup.
    high = 30 if deg in (0, 90) else 60
    cutter = camlib.EndMill(
        "f16", diameter=16, flute_length=40, overall_length=120, shank_diameter=16, center_cutting=True
    )
    big = camlib.ToolAssembly("d16", cutter, 60, 100, (camlib.HolderSection(60, 100, 20, 20),))
    cutting = dict(CUTTING, tool_number=2, length_register=2)
    face = camlib.Facing("face", big, TOP, 8, 8, high + 20, plunge_mm_min=300, **cutting)
    setup = camlib.Setup(
        "deep",
        stock=None,
        frame=frame,
        tools=(big, tool),
        operations=tuple(
            camlib.OperationNode(o, sources=()) for o in (face, *(replace(op, clearance_z_mm=high + 20) for op in ops))
        ),
        initial_position_mm=(-60, -40, high + 30),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    )
    job = camlib.Job("j", "1", (*before, setup), stock=turned_blank(frame, TOP + 1))
    moves = Counter()
    with job.regenerate(None) as done:
        for event in done:
            if isinstance(event.update, Update):
                moves[event.update.motion["operation"]] += 1
    return done.results["deep"].state, [moves[op.id] for op in ops]


def rays(state):
    """Every ray's possible and certain intervals, from the text a setup hands the next."""
    data, at, out = bytes.fromhex(state.carried()["rays"]), 0, []
    while at < len(data):
        count, *numbers = struct.unpack_from("<3I", data, at)
        at += 12
        ray = []
        for n in numbers:
            ends = struct.unpack_from(f"<{2 * n}d", data, at)
            at += 16 * n
            ray.append(tuple(zip(ends[::2], ends[1::2])))
        out += [tuple(ray)] * count
    return out


def outside(these, those):
    """How much of the intervals ``these`` lies outside ``those``."""
    held = sum(max(0, min(b, d) - max(a, c)) for a, b in these for c, d in those)
    return sum(b - a for a, b in these) - held


class DeepLevelsInEverySetup(unittest.TestCase):
    """A job on one solid stock, in setups that look at it from any side (#735)."""

    def test_short_flutes_leave_what_long_ones_do(self):
        ball = dict(make=camlib.BallEndMill)
        makes = [(make, make.__name__, {}) for make in FOUR]
        makes += [
            (lambda tool: trace(tool, 8, RING), "trace", {}),
            (lambda tool: trace(tool, 6, RING), "ball trace", ball),
        ]
        for deg in TILTED:
            for make, name, end in makes:
                with self.subTest(name, deg=deg):
                    short, long = (
                        turned_job(deg, tool, make(tool)) for tool in (mill(flutes=f, **end) for f in (10, 30))
                    )
                    if deg != 30 and not end:
                        # (Compared outside the message: it is a megabyte. What the passes were may differ.)
                        self.assertTrue(short.carried()["rays"] == long.carried()["rays"])
                        continue
                    # Across the rays each level is bounded on its own: what is certain agrees, the margin may not.
                    one, other = rays(short), rays(long)
                    self.assertEqual(len(one), len(other))
                    for (p, c), (q, d) in zip(one, other):
                        self.assertLess(max(outside(c, q), outside(d, p)), 1e-9)
                    a, b = short.volume(), long.volume()
                    self.assertLess(abs(a["removed_lower_mm3"] - b["removed_lower_mm3"]), 2)
                    self.assertLess(abs(a["removed_upper_mm3"] / b["removed_upper_mm3"] - 1), 0.002)

    def test_a_level_as_deep_as_the_flutes_leaves_nothing_over_it(self):
        # What a pocket opened stays open to what comes next. Under a layer as thin as the sweep's tolerance at the
        # end of the flutes it read as uncut, and adaptive clearing went through all of it again (#743).
        x0, y0, x1, y1 = BLOCK
        for deg in (*TILTED, 50):
            for slimmer in (0, 0.25):
                with self.subTest(deg=deg, slimmer=slimmer):
                    jobs = []
                    for flutes in (8, 8.5):
                        tool = mill(slimmer, flutes=flutes)
                        wider = tuple(
                            camlib.AdaptivePocket(
                                f"wider-{g}",
                                tool,
                                region((x0 - g, y0 - g, x1 + g, y1 + g)),
                                top_z_mm=TOP,
                                floor_z_mm=FLOOR,
                                stepdown_mm=8,
                                stepover_mm=2,
                                clearance_z_mm=36,
                                **FED,
                            )
                            for g in (0.3, 0.8)
                        )
                        jobs.append(turned_run(deg, tool, (pocket(tool), *wider)))
                    (exact, moves), (longer, same) = jobs
                    self.assertEqual(moves, same)
                    self.assertGreater(moves[2], 0)
                    a, b = exact.volume(), longer.volume()
                    self.assertLess(abs(a["removed_lower_mm3"] - b["removed_lower_mm3"]), 2)

    def test_a_descent_is_rapid_as_far_as_with_long_flutes(self):
        # The stock proves the hole under the cutter open; the level's own top, just above the level before it, was
        # taken for nothing known yet, and the whole way down was fed (#747).
        def program(operation):
            moves, _, _, statuses = run(operation.tool, operation)
            self.assertEqual(statuses, {"clear"})
            return [(m["kind"], m["curve"]["start"], m["curve"]["end"]) for m in moves]

        def clear(flutes, slimmer):
            tool = mill(slimmer, flutes=flutes)
            deep = dict(top_z_mm=TOP, floor_z_mm=FLOOR, stepdown_mm=8, stepover_mm=2, clearance_z_mm=36)
            return camlib.AdaptivePocket("deep", tool, region(BLOCK), **deep, **FED)

        wanted = program(clear(30, 0))
        self.assertIn("plunge", {kind for kind, _, _ in wanted})
        for slimmer in (0, 0.25):
            for flutes in (8, 10):
                with self.subTest(slimmer=slimmer, flutes=flutes):
                    self.assertEqual(program(clear(flutes, slimmer)), wanted)

    def test_what_was_opened_from_a_raw_top_is_not_cleared_again(self):
        # Straight into the block, 14 deep in levels of 10, on solid stock and on a height field (#743).
        def rectangle(more):
            return region((-18 - more, -10 - more, 18 + more, 10 + more))

        def moves(stock, flutes, grow):
            tool = mill(flutes=flutes)
            wider = tuple(
                camlib.AdaptivePocket(
                    f"wider-{k}",
                    tool,
                    rectangle(k * grow),
                    top_z_mm=20,
                    floor_z_mm=6,
                    stepdown_mm=10,
                    stepover_mm=2,
                    clearance_z_mm=30,
                    **FED,
                )
                for k in (1, 2)
            )
            first = camlib.Pocket("deep", tool, rectangle(0), 20, 6, 10, 3, 30, **FED)
            made = Counter()
            with Simulation(
                stock=stock,
                tools=(tool,),
                operations=(first, *wider),
                revision="1",
                initial_position_mm=(-60, -40, 45),
            ) as sim:
                for update in sim.run_operations():
                    if isinstance(update, Update):
                        made[update.motion["operation"]] += 1
            return made

        block = (-45, -30, 0), (45, 30, 20)
        for grow in (0.3, 0.5):
            wanted = moves(camlib.StockSpec(*block, 1), 10, grow)
            self.assertEqual(len(wanted), 3)
            for flutes in (10, 10.5):
                with self.subTest(flutes=flutes, grow=grow):
                    self.assertEqual(moves(camlib.DexelStockSpec(*block, cell_size_mm=1), flutes, grow), wanted)

    def test_ramps_and_a_neck_reach_the_depth(self):
        ramp = camlib.RampEntry(5, min_length_mm=5)
        for deg in TILTED:
            for slimmer in (0, 0.25):
                with self.subTest(deg=deg, slimmer=slimmer):
                    tool = mill(slimmer)
                    v = turned_job(deg, tool, contour(tool, entry=ramp)).volume()
                    # The face, and a ring 8 mm wide and 24 deep round the 40 x 20 part.
                    ring = 24 * (120 * 8 + math.pi * 64)
                    self.assertLess(v["removed_lower_mm3"], 4000 + ring)
                    self.assertGreater(v["removed_upper_mm3"], 4000 + ring)

    def test_a_deep_floor_is_finished_after_another_side_was_cut(self):
        # Rough from above, cut the side, come back: near the walls the cells alone would not let the shank by (#736).
        frames = {"top": tilted(0), "side": camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, 0, 1), (0, -1, 0))}
        # From above again, on an origin of its own and turned half round: the pocket is the same seen so.
        frames["turned"] = camlib.WorkFrame((0, 0, 0), (-1, 0, 0), (0, -1, 0), (0, 0, 1))
        frames["moved"] = camlib.WorkFrame((3, -2, -5), (1, 0, 0), (0, 1, 0), (0, 0, 1))
        x0, y0, x1, y1 = BLOCK

        def job(tool, *setups):
            made = tuple(
                camlib.Setup(
                    f"{k}-{name}",
                    stock=None,
                    frame=frames[name],
                    tools=(tool,),
                    operations=tuple(camlib.OperationNode(op, sources=()) for op in operations),
                    initial_position_mm=(-60, -40, 50),
                    verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
                )
                for k, (name, *operations) in enumerate(setups)
            )
            stock = camlib.DexelStockSpec((*LOW, 0), (*HIGH, TOP), cell_size_mm=CELL)
            with camlib.Job("j", "1", made, stock=stock).regenerate(None) as done:
                for _ in done:
                    pass
            return rays(done.results[made[-1].id].state)

        for slimmer in (0, 0.25):
            for left in (0.35, 0.5):
                with self.subTest(slimmer=slimmer, left=left):
                    tool = mill(slimmer)
                    inside = region((x0 + 0.3, y0 + 0.3, x1 - 0.3, y1 - 0.3))
                    rough = camlib.Pocket("rough", tool, inside, TOP, 2.3, 8, 3, 36, **FED)
                    side = camlib.Pocket("side", tool, region((-10, 5, 10, 20)), 25, 21, 4, 3, 36, **FED)
                    floor = camlib.Flat(
                        "floor",
                        tool,
                        pocket_part(),
                        0,
                        3,
                        36,
                        radial_stock_to_leave_mm=left,
                        entry=camlib.RampEntry(3, min_length_mm=2),
                        **FED,
                    )
                    once = job(tool, ("top", rough, floor), ("side", side))
                    moved = replace(
                        floor,
                        surface=camlib.SurfaceMesh(
                            [[(x - 3, y + 2, z + 5) for x, y, z in t] for t in pocket_part().triangles],
                            pocket_part().surface_error_mm,
                        ),
                        floor_z_mm=5,
                        clearance_z_mm=41,
                    )
                    for again, finish in (("top", floor), ("turned", floor), ("moved", moved)):
                        back = job(tool, ("top", rough), ("side", side), (again, finish))
                        self.assertEqual(len(back), len(once))
                        for (p, c), (q, d) in zip(back, once):
                            self.assertLess(max(outside(c, q), outside(d, p)), 1e-9, again)

    def test_a_roof_left_by_another_setup_is_not_passed_under(self):
        # A tunnel through from the side, 10 mm high; its roof stands 12 mm over a pass along its floor.
        digger = mill(stickout=60, flutes=52)
        side = camlib.Setup(
            "side",
            stock=None,
            frame=camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, 0, 1), (0, -1, 0)),
            tools=(digger,),
            operations=(
                camlib.OperationNode(
                    camlib.Pocket("tunnel", digger, region((-30, 4, 30, 14)), 25, -25, 50, 3, 40, **FED), sources=()
                ),
            ),
            initial_position_mm=(-60, -40, 45),
        )

        def cut(tool, levels):
            moves, at = [], (-60, 0, 60)
            for z in levels:
                path = [(-60, 0, z), (60, 0, z), (60, 0, 60), (-60, 0, 60)]
                for kind, end in zip(("rapid", "cut", "rapid", "rapid"), path):
                    feed = dict(feed_mm_min=600) if kind == "cut" else {}
                    moves.append(camlib.ToolpathMove(kind, Line(at, end), **feed))
                    at = end
            cutting = {k: v for k, v in CUTTING.items() if k != "feed_mm_min"}
            return camlib.SuppliedToolpath("deep", tool, tuple(moves), clearance_z_mm=60, **cutting)

        def go(tool, levels):
            setup = camlib.Setup(
                "top",
                stock=None,
                frame=tilted(0),
                tools=(tool,),
                operations=(camlib.OperationNode(cut(tool, levels), sources=()),),
                initial_position_mm=(-60, 0, 60),
                verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
            )
            stock = camlib.DexelStockSpec((-40, -25, 0), (40, 25, TOP), cell_size_mm=CELL)
            with camlib.Job("j", "1", (side, setup), stock=stock).regenerate(None) as done:
                for _ in done:
                    pass
            return done.results["top"].state.carried()

        long, short = mill(stickout=40, flutes=30), mill(stickout=40)
        go(long, (4,))
        with self.assertRaisesRegex(SimulationError, "neck, shank or holder may touch"):
            go(short, (4,))
        self.assertEqual(go(short, (18, 10, 4)), go(long, (18, 10, 4)))


if __name__ == "__main__":
    unittest.main()
