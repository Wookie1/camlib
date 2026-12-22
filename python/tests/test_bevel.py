"""Bevel cutting through the Python API (#19): how a bevel is declared, and a job that cuts one on tri-dexel stock, its
moves measured from their own tips and axes and the sheet from its rays."""

import math
import unittest

import camlib
from camlib import Bevel, BevelCut, BevelOn
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, ProtocolError, SimulationError, Update

THICKNESS = 10
TAN30 = math.tan(math.radians(30))


def plate():
    """A 30 x 24 mm plate, its corners at (16, 16) and (46, 40)."""
    outer = Boundary.polygon(((16, 16), (46, 16), (46, 40), (16, 40)))
    return PlanarRegion("plate", (Component(outer, ()),), 0)


def torch():
    # A slim nozzle: what is tilted over the sheet is what must clear it.
    return camlib.Torch(
        "torch", kerf_width=1.5, nozzle_diameter=4, nozzle_length=40, body_diameter=16, body_length=60
    )


def cut(**changes):
    values = dict(
        bevels=(BevelOn.outlines(Bevel.v(30, drawn="top", feed_mm_min=900)),),
        feed_mm_min=1200,
        cut_height_mm=4,
        pierce_height_mm=6,
        travel_height_mm=25,
        plunge_mm_min=500,
        torch_clearance_mm=1,
        pierce_delay_s=0.5,
        power_percent=100,
        lead_in=camlib.Lead(1, 2),
        lead_out=camlib.Lead(0, 0),
        pierce_clearance_mm=0.5,
        tool_number=1,
        length_register=1,
    )
    values.update(changes)
    return BevelCut("bevel", torch(), values.pop("parts", None) or plate(), **values)


def job(operation=None, *, stock=None, cell=0.5):
    operation = operation or cut()
    box = ((0, 0, 0), (62, 56, THICKNESS))
    setup = camlib.Setup(
        "sheet",
        stock=stock or camlib.DexelStockSpec(*box, cell),
        tools=(operation.tool,),
        operations=(camlib.OperationNode(operation, sources=()),),
        initial_position_mm=(0, 0, 40),
    )
    return camlib.Job("bevel", "1", (setup,))


def run(j):
    motions, report = [], None
    with j.regenerate() as r:
        for item in r:
            if isinstance(item.update, Update):
                motions.append(item.update.motion)
            elif isinstance(item.update, OperationUpdate) and item.update.stage == "end":
                report = item.update.report
        return motions, report, r.states["sheet"]


class Declaration(unittest.TestCase):
    def test_every_shape_is_written_with_its_own_numbers(self):
        some = dict(drawn="land", feed_mm_min=700)
        shapes = [
            (Bevel.v(30, **some), dict(kind="v", angle_deg=30)),
            (Bevel.a(30, **some), dict(kind="a", angle_deg=30)),
            (Bevel.y_top(30, land_mm=2, **some), dict(kind="y_top", angle_deg=30, land_mm=2)),
            (Bevel.y_bottom(30, land_mm=2, **some), dict(kind="y_bottom", angle_deg=30, land_mm=2)),
            (
                Bevel.x(30, 45, top_depth_mm=5, **some),
                dict(kind="x", top_angle_deg=30, bottom_angle_deg=45, top_depth_mm=5),
            ),
            (
                Bevel.k(30, 45, top_depth_mm=4, land_mm=2, **some),
                dict(kind="k", top_angle_deg=30, bottom_angle_deg=45, top_depth_mm=4, land_mm=2),
            ),
        ]
        for bevel, shape in shapes:
            self.assertEqual(bevel.to_dict(), dict(shape=shape, drawn="land", feed_mm_min=700))
        # 12 mm of plate at 60 degrees: twice as much for the beam.
        self.assertAlmostEqual(Bevel.v(60, **some).beam_through_mm(12), 24, places=9)
        self.assertAlmostEqual(shapes[4][0].beam_through_mm(10), 10 * math.sqrt(2), places=9)

    def test_edges_are_chosen_by_loop_and_by_point(self):
        bevel = Bevel.v(30, drawn="top", feed_mm_min=900)
        self.assertEqual(BevelOn.loop(bevel, 1, 0).to_dict()["on"], dict(kind="loop", part=1, hole=0))
        self.assertEqual(BevelOn.loop(bevel, 1).to_dict()["on"], dict(kind="loop", part=1))
        straight = BevelOn.edges([(30, 16)], None).to_dict()
        self.assertEqual(straight, dict(on=dict(kind="edges", points_mm=[[30.0, 16.0]])))

    def test_a_wrong_word_is_refused_where_it_is_written(self):
        with self.assertRaisesRegex(ValueError, "drawn"):
            Bevel.v(30, drawn="middle", feed_mm_min=900)
        with self.assertRaisesRegex(ValueError, "pass_order"):
            cut(pass_order=("face",))
        with self.assertRaisesRegex(ValueError, "height_control"):
            cut(height_control=True)
        with self.assertRaisesRegex(ValueError, "slug"):
            cut(slug="gone")


class BevelJob(unittest.TestCase):
    def test_a_v_bevel_is_cut_at_its_angle(self):
        motions, report, state = run(job())
        self.assertEqual(report["strategy"], "bevel_cut")
        self.assertEqual([c["kind"] for c in report["corners"]], ["loop"] * 4)
        self.assertAlmostEqual(report["max_angle_deg"], 30, places=9)
        self.assertAlmostEqual(report["faces"][0]["beam_through_mm"], 10 / math.cos(math.radians(30)), places=9)
        # Along the side at y = 16 the beam leans over the plate: (0, 0.5, cos 30).
        sides = [
            m
            for m in motions
            if m["kind"] == "cut"
            and m["curve"]["start"][1] == m["curve"]["end"][1]
            and m["curve"]["start"][1] < 28
            and abs(m["curve"]["end"][0] - m["curve"]["start"][0]) > 5
        ]
        self.assertTrue(sides)
        for m in sides:
            self.assertEqual(m["axis"]["law"], "turn")
            self.assertEqual(m["axis"]["angle_rad"], 0)
            x, y, z = m["axis"]["start"]
            self.assertAlmostEqual(x, 0, places=12)
            self.assertAlmostEqual(y, 0.5, places=12)
            self.assertAlmostEqual(z, math.sqrt(3) / 2, places=12)
        # The sheet's rays along X through the plate's middle: between the kerfs they are the plate, whose sides stand
        # (10 - z) tan 30 outside x = 16 and x = 46; the beam keeps 0.005 mm square to them.
        grid = state.grid
        cells = grid["cells"]
        row = int(28 / (56 / cells[1]))
        for k in range(cells[2]):
            z = (k + 0.5) * THICKNESS / cells[2]
            o = (THICKNESS - z) * TAN30 + 0.005 / math.cos(math.radians(30))
            possible, certain = state.ray("x", k * cells[1] + row)
            (most,) = [s for s in possible if s[0] < 31 < s[1]]
            (least,) = [s for s in certain if s[0] < 31 < s[1]]
            for side, edge, sign in ((0, 16 - o, -1), (1, 46 + o, 1)):
                self.assertGreaterEqual((most[side] - edge) * sign, -1e-6)
                self.assertLessEqual((least[side] - edge) * sign, 1e-6)
                self.assertLess(abs(most[side] - edge), 0.5)
                self.assertLess(abs(least[side] - edge), 0.5)

    def test_a_height_field_is_refused(self):
        with self.assertRaisesRegex((SimulationError, ProtocolError, ValueError), "tri-dexel stock"):
            run(job(stock=camlib.StockSpec((0, 0, 0), (62, 56, THICKNESS), 0.5)))

    def test_too_low_a_nozzle_says_how_far_to_raise_it(self):
        with self.assertRaisesRegex(SimulationError, "torch_clearance_mm 1.*raise cut_height_mm by at least"):
            run(job(cut(cut_height_mm=1.5)))


if __name__ == "__main__":
    unittest.main()
