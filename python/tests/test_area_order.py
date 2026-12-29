"""The separate areas of a clearing finished one at a time (#26), through the Python API.

The order, the stock left and the descents are checked from the streamed moves against the same job cut layer by
layer (``region_first=False``); the rule that says which areas may change places is tested in the engine
(``src/area_order.rs``, ``tests/area_order.rs``).
"""

from dataclasses import replace
import hashlib
import json
import math
import os
from pathlib import Path
import unittest

from camlib.operations import AdaptiveClearing, AdaptivePocket, OffsetClearing, RestRoughing, Roughing
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, StockSpec, Update, VerificationUpdate
from camlib.surface import SurfaceMesh
from camlib.tools import EndMill, HolderSection, ToolAssembly
from camlib.verification import StockContactOptions, StreamChecks

TOOL = ToolAssembly(
    "em6",
    EndMill("em6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
    30,
    60,
    (HolderSection(30, 60, 10, 10),),
)
CUT = dict(feed_mm_min=900, plunge_mm_min=250, spindle_rpm=6000, tool_number=1, length_register=1, coolant="off")
STARTS = (4, 38, 72)


def pockets(**options):
    """Three 22 x 22 mm pockets in a row, 12 mm apart, 6 mm deep in three levels."""
    parts = tuple(Component(Boundary.polygon(((x, 4), (x + 22, 4), (x + 22, 26), (x, 26)))) for x in STARTS)
    return AdaptivePocket(
        "pockets",
        TOOL,
        PlanarRegion("three", parts),
        10,
        4,
        2,
        1.5,
        20,
        retract_z_mm=12,
        feed_z_mm=11,
        **CUT,
        **options,
    )


def plate(clearing, **options):
    """The same pockets roughed from the plate's mesh (its faces seen from above)."""
    x = [0, 4, 26, 38, 60, 72, 94, 98]
    tops = [((0, 0, 98, 4), 10), ((0, 26, 98, 30), 10)]
    tops += [((a, 4, b, 26), 4 if a in STARTS else 10) for a, b in zip(x, x[1:])]
    triangles = []
    for (x0, y0, x1, y1), z in tops:
        a, b, c, d = (x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)
        triangles += [(a, b, c), (a, c, d)]
    return Roughing(
        "plate",
        TOOL,
        SurfaceMesh(triangles, 0.0),
        top_z_mm=10,
        floor_z_mm=4,
        stepdown_mm=2,
        clearance_z_mm=20,
        retract_z_mm=12,
        feed_z_mm=11,
        clearing=clearing,
        radial_allowance_mm=0.2,
        **CUT,
        **options,
    )


def run(operation):
    """The moves, the report and the final heights of a run every rapid of which the stock-contact check clears."""
    moves, report, findings = [], None, []
    with Simulation(
        stock=StockSpec((0, 0, 0), (98, 30, 10), 0.5),
        tools=(TOOL,),
        operations=(operation,),
        revision="1",
        initial_position_mm=(0, 0, 20),
        verification=StreamChecks(stock_contact=StockContactOptions()),
    ) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update):
                moves.append(u.motion)
            elif isinstance(u, OperationUpdate) and u.stage == "end":
                report = u.report
            elif isinstance(u, VerificationUpdate) and u.status not in (None, "clear"):
                findings.append((u.completed, u.status))
        assert sim.state.finished
        heights = list(sim.state.heights)
    assert not findings, findings
    return moves, report, heights


def stays(moves):
    """The pockets the cuts lie in, each stay counted once."""
    seen = []
    for m in moves:
        if m["kind"] == "cut":
            at = int(m["curve"]["start"][0] // 33)
            if seen[-1:] != [at]:
                seen.append(at)
    return seen


def travel(moves):
    return sum(math.dist(m["curve"]["start"][:2], m["curve"]["end"][:2]) for m in moves if m["kind"] == "rapid")


class AreaOrderTest(unittest.TestCase):
    def check(self, operation):
        moves, report, heights = run(operation)
        by_layer, plain, left = run(replace(operation, region_first=False))
        self.assertEqual(stays(moves), [0, 1, 2])
        self.assertGreater(len(stays(by_layer)), 3)
        self.assertLess(travel(moves), travel(by_layer))
        # No cell certainly stands higher after one run than it can after the other.
        for i in range(0, len(heights), 2):
            self.assertLessEqual(heights[i], left[i + 1] + 1e-6, i // 2)
            self.assertLessEqual(left[i], heights[i + 1] + 1e-6, i // 2)
        order = report["area_order"]
        self.assertEqual((order["applied"], order["areas"], order["pieces"]), (True, 3, 9), order)
        layers = report["layers"]
        self.assertEqual([layer["region_index"] for layer in layers], [0] * 3 + [1] * 3 + [2] * 3)
        for area in range(3):
            tips = [layer["tip_z_mm"] for layer in layers[3 * area : 3 * area + 3]]
            self.assertEqual(tips, sorted(tips, reverse=True))
        self.assertEqual(len(plain["layers"]), 3)
        self.assertNotIn("area_order", plain)
        self.assertNotIn("region_index", plain["layers"][0])
        return moves

    def test_an_adaptive_pocket_of_several_parts(self):
        moves = self.check(pockets())
        # The descents stop as near a floor as the feed height is to the stock's top, 1 mm.
        lowest = min(m["curve"]["end"][2] for m in moves if m["kind"] == "rapid")
        self.assertTrue(5 - 1e-9 <= lowest < 11, lowest)

    def test_roughing_adaptive_and_offset(self):
        self.check(plate(AdaptiveClearing(1.5)))
        self.check(plate(OffsetClearing(2.5)))

    def test_region_first_is_written_only_when_stated_and_is_a_boolean(self):
        mesh = SurfaceMesh([((0, 0, 0), (1, 0, 0), (0, 1, 0))], 0.0)
        rest = RestRoughing("rest", TOOL, mesh, 10, 4, 2, 20, OffsetClearing(2.5), **CUT)
        for operation in (pockets(), plate(OffsetClearing(2.5)), rest):
            with self.subTest(operation=operation.id):
                self.assertNotIn("region_first", operation.to_dict())
                for stated in (True, False):
                    self.assertIs(replace(operation, region_first=stated).to_dict()["region_first"], stated)
                for wrong in (1, 0, "yes"):
                    with self.assertRaisesRegex(ValueError, "region_first"):
                        replace(operation, region_first=wrong).to_dict()

    @unittest.skipUnless(hasattr(os, "sched_setaffinity"), "needs processor affinity")
    def test_the_same_run_on_one_core_and_on_all(self):
        source = Path(__file__).resolve().parents[2] / "fixtures/operations/roughing.json"
        manifest = json.loads(source.read_text())
        keys = ("stock", "tools", "operations", "initial_position_mm", "sweep")

        def digest():
            frames = hashlib.sha256()
            with Simulation(**{key: manifest[key] for key in keys}, revision="1", run_id="cores") as sim:
                for update in sim.run_operations():
                    if isinstance(update, Update):
                        frames.update(update.frame.raw)
                assert sim.state.finished
            return frames.hexdigest()

        everywhere = digest()
        cores = os.sched_getaffinity(0)
        os.sched_setaffinity(0, {min(cores)})
        try:
            self.assertEqual(digest(), everywhere)
        finally:
            os.sched_setaffinity(0, cores)


if __name__ == "__main__":
    unittest.main()
