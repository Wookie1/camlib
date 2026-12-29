"""Flat-bottom V-carving (#37): a region too wide for the V bit within a depth limit gets a flat floor there.

A 30 x 20 mm rectangle, a 90 degree V bit, 2 mm deep at most. With the tip at the floor the cone is 2 mm wide a
side at the top, so the bit's centre runs 2 mm inside the outline along the sides (the border), and from each
corner of the outline down the corner's bisector to that line (the corner runs out to the surface). The middle,
more than 2 mm from the outline, is an end mill's.

Checked from the moves against the rectangle's own geometry, and the stock afterwards against the groove a 90 degree
cone leaves: as deep as a point is far from the outline, 2 mm at most.
"""

import math
import unittest
import warnings

import numpy as np

import camlib
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, SimulationError, Update

X0, X1, Y0, Y1 = 5.0, 35.0, 5.0, 25.0
TOP, DEEP = 10.0, 2.0
CUT = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood")


def region():
    return PlanarRegion("plaque", (Component(Boundary.polygon(((X0, Y0), (X1, Y0), (X1, Y1), (X0, Y1)))),), 1e-4)


def v_bit():
    return camlib.ToolAssembly(
        "v90",
        camlib.ChamferMill(
            "v90",
            angle=90,
            tip_diameter=0,
            diameter=12,
            flute_length=8,
            overall_length=50,
            shank_diameter=12,
            center_cutting=True,
        ),
        30,
        60,
        (camlib.HolderSection(30, 60, 6, 6),),
    )


def end_mill(diameter=3.0):
    return camlib.ToolAssembly(
        "em3",
        camlib.EndMill(
            "em3", diameter=diameter, flute_length=20, overall_length=50, shank_diameter=diameter, center_cutting=True
        ),
        30,
        60,
        (camlib.HolderSection(30, 60, 4, 4),),
    )


def inside(p):
    """How far p is inside the rectangle (negative outside)."""
    return min(p[0] - X0, X1 - p[0], p[1] - Y0, Y1 - p[1])


def run(ops, tools):
    moves, reports, current, state = {}, {}, None, None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=camlib.StockSpec((0, 0, 0), (40, 30, TOP), 0.1),
            tools=tools,
            operations=ops,
            revision="1",
            initial_position_mm=(0, 0, 20),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    current = update.operation
                    if update.stage == "end":
                        reports[current] = update.report
                elif isinstance(update, Update):
                    moves.setdefault(current, []).append(update.motion)
            assert sim.state.finished
            s = sim.state
            state = (s.nx, s.ny, s.dx, s.dy, np.array(s.heights).reshape(s.ny, s.nx, 2))
    return moves, reports, state


def points(moves, step=0.05):
    out = []
    for move in moves:
        if move["kind"] == "rapid":
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        n = max(1, int(np.linalg.norm(b - a) / step))
        out.extend(a + (b - a) * (k / n) for k in range(n + 1))
    return np.array(out)


class FlatBottomVCarveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tools = (end_mill(), v_bit())
        cls.ops = camlib.v_carve_flat_bottom(
            "plaque", cls.tools[1], cls.tools[0], region(), TOP, 20,
            max_depth_mm=DEEP, stepdown_mm=1.0, stepover_mm=1.2,
            carve=dict(tool_number=2, length_register=2), pocket=dict(tool_number=1, length_register=1), **CUT,
        )  # fmt: skip
        cls.moves, cls.reports, cls.state = run(cls.ops, cls.tools)

    def test_the_helper_plans_a_pocket_and_a_carve_that_meet(self):
        pocket, carve = self.ops
        self.assertEqual((pocket.id, carve.id), ("plaque-flat", "plaque-carve"))
        # A 90 degree cone 2 mm deep is 2 mm wide a side: the pocket's walls stand that far inside the outline.
        self.assertAlmostEqual(pocket.radial_allowance_mm, 2.0)
        self.assertEqual(pocket.floor_z_mm, TOP - DEEP)
        self.assertTrue(carve.flat_bottom)
        report = self.reports["plaque-carve"]
        self.assertAlmostEqual(report["flat_offset_mm"], 2.0, places=6)
        # The border: the rectangle 2 mm inside the outline, 26 by 16.
        self.assertAlmostEqual(report["flat_border_mm"], 2 * (26 + 16), delta=0.5)
        self.assertAlmostEqual(report["max_depth_mm"], DEEP, places=6)

    def test_the_cone_is_on_the_outline_and_never_across_it(self):
        carve = points(self.moves["plaque-carve"])
        below = carve[carve[:, 2] < TOP - 1e-9]
        self.assertGreater(len(below), 1000)
        # The straight border and the corners' bisectors are a move each, not a move a sample (22 moves, not 2,007).
        self.assertLess(sum(1 for m in self.moves["plaque-carve"] if m["kind"] == "cut"), 40)
        self.assertGreater(self.reports["plaque-carve"]["joined_samples"], 1500)
        self.assertGreaterEqual(float(below[:, 2].min()), TOP - DEEP - 1e-9)
        for p in below:
            wide = TOP - p[2]  # the cone's radius at the top surface (90 degrees: its depth)
            # Never across the outline, and touching it: on the border and down the corners alike.
            self.assertLessEqual(wide, inside(p) + 2e-3, p)
            self.assertGreaterEqual(wide, inside(p) - 2e-3, p)
        # At the limit the centre is on the rectangle 2 mm inside the outline, all the way round.
        border = below[np.abs(below[:, 2] - (TOP - DEEP)) < 1e-9][:, :2]
        ring = [(x, y) for x in np.arange(X0 + 2, X1 - 2 + 1e-9, 0.5) for y in (Y0 + 2, Y1 - 2)]
        ring += [(x, y) for y in np.arange(Y0 + 2, Y1 - 2 + 1e-9, 0.5) for x in (X0 + 2, X1 - 2)]
        for q in ring:
            self.assertLess(float(np.hypot(border[:, 0] - q[0], border[:, 1] - q[1]).min()), 0.06, q)
        # Each corner runs out to the surface at the outline's corner.
        for corner in ((X0, Y0), (X1, Y0), (X1, Y1), (X0, Y1)):
            near = carve[np.hypot(carve[:, 0] - corner[0], carve[:, 1] - corner[1]) < 0.06]
            self.assertTrue(len(near) and float(near[:, 2].max()) > TOP - 0.06, corner)

    def test_the_end_mill_keeps_the_cone_s_width_from_the_outline_and_clears_the_middle(self):
        pocket = points(self.moves["plaque-flat"])
        below = pocket[pocket[:, 2] < TOP - 1e-9]
        self.assertGreaterEqual(float(below[:, 2].min()), TOP - DEEP - 1e-9)
        # The 3 mm end mill's edge is never nearer the outline than 2 mm.
        self.assertGreaterEqual(min(inside(p) for p in below) - 1.5, 2.0 - 1e-3)
        floor = below[np.abs(below[:, 2] - (TOP - DEEP)) < 1e-9][:, :2]
        # Every point more than 2 mm inside, off the corners the end mill's radius leaves, is under it.
        for x in np.arange(X0 + 2.25, X1 - 2, 0.5):
            for y in np.arange(Y0 + 2.25, Y1 - 2, 0.5):
                dx, dy = min(x - X0 - 2, X1 - 2 - x), min(y - Y0 - 2, Y1 - 2 - y)
                if dx < 1.5 and dy < 1.5 and math.hypot(1.5 - dx, 1.5 - dy) > 1.5:
                    continue
                self.assertLess(float(np.hypot(floor[:, 0] - x, floor[:, 1] - y).min()), 1.5 + 0.06, (x, y))

    def test_the_stock_is_the_groove_a_cone_leaves(self):
        nx, ny, dx, dy, heights = self.state
        worst = 0.0
        for j in range(ny):
            for i in range(nx):
                c = ((i + 0.5) * dx, (j + 0.5) * dy)
                lower, upper = heights[j, i]
                far = inside(c)
                if far < -dx:
                    # Outside the outline by more than a cell: untouched.
                    self.assertGreaterEqual(upper, TOP - 1e-6, c)
                    continue
                if far < dx:
                    continue
                # As deep as it is far from the outline, 2 mm at most; a cell is 0.1 mm, so its heights span
                # that much of the 45 degree wall. The floor's inside corners, where the end mill's radius does
                # not reach, are left to the material check and skipped here.
                ex, ey = min(c[0] - X0 - 2, X1 - 2 - c[0]), min(c[1] - Y0 - 2, Y1 - 2 - c[1])
                if 0 <= ex < 1.6 and 0 <= ey < 1.6:
                    continue
                want = TOP - min(DEEP, far)
                # What may be left (the upper height) is the groove to a cell; what is certainly left (the lower
                # height, the stock model's bound for a whole move's sweep, wider for a long move) is no more than
                # another cell and a half under it.
                self.assertLessEqual(upper, want + 0.151, c)
                self.assertGreaterEqual(lower, want - 0.3, c)
                worst = max(worst, abs(upper - want))
        self.assertLess(worst, 0.151)

    def test_without_the_mode_a_wide_region_is_refused_by_name(self):
        carve = camlib.VCarve(
            "c", self.tools[1], region(), TOP, 20, max_depth_mm=DEEP, tool_number=2, length_register=2, **CUT
        )
        self.assertNotIn("flat_bottom", carve.to_dict())
        with self.assertRaisesRegex(SimulationError, "set flat_bottom=True"):
            run((carve,), (self.tools[1],))
        with self.assertRaisesRegex(SimulationError, "flat_bottom needs max_depth_mm"):
            run(
                (
                    camlib.VCarve(
                        "c", self.tools[1], region(), TOP, 20, flat_bottom=True, tool_number=2, length_register=2, **CUT
                    ),
                ),
                (self.tools[1],),
            )
        with self.assertRaisesRegex(ValueError, "needs a V"):
            camlib.v_carve_flat_bottom(
                "x", self.tools[0], self.tools[0], region(), TOP, 20, max_depth_mm=DEEP, stepdown_mm=1, stepover_mm=1
            )


if __name__ == "__main__":
    unittest.main()
