"""A posted lathe program bounded for every insert of a declared range (#336).

The Rust tests compare the bounds with exact inserts. These run the whole way
from a job through its checked post, against numbers worked by hand and the
separate `taper_section` query.
"""

import math
import unittest

import camlib
from camlib.post import post_program
from test_turning import cnmg, job, lathe, tool
from test_turning_arcs import ROUNDED

MEASURED = "synthetic limits for this test"


def limits(radii, datum="touch_off", sides=((0, 0), (0, 0))):
    major, minor = sides if sides is not None else (None, None)
    return camlib.TurnInsertRange(
        nose_radius_mm=radii, datum=datum, measured_by=MEASURED, major_side_deg=major, minor_side_deg=minor
    )


def posted(planned):
    """The compiled setup and its whole program read back from the post."""
    setup = planned.job.compile().setup("lathe")
    return setup, list(post_program(planned.program, machine=lathe(planned)))


def surfaces(report, operation, segment):
    return [
        surface
        for move in report["moves"]
        if move["operation"] == operation
        for surface in move["surfaces"]
        if surface["profile_segment"] == segment
    ]


class InsertRangeTest(unittest.TestCase):
    def test_a_program_reports_what_the_range_leaves_and_cuts(self):
        planned = job(profile=ROUNDED).plan()
        setup, chunks = posted(planned)
        report = setup.insert_range_bounds(chunks, {"cnmg": limits((0.75, 0.85))})
        self.assertEqual(len(report["moves"]), sum(len(c.motions) for c in chunks))
        self.assertEqual(report["ranges"]["cnmg"]["measured_by"], MEASURED)
        # At 45 degrees a touched-off nose 0.05 mm larger stands 0.05·√2 away
        # and reaches 0.05 closer: 0.0207 mm. The ball end, the fillet:
        off = 0.05 * (math.sqrt(2) - 1)
        for segment in (0, 2):
            (surface,) = surfaces(report, "finish", segment)
            least, most = surface["deviation_mm"]
            # The posted words are within 0.0005 mm on each of four values.
            self.assertAlmostEqual(least, -off, delta=2e-3)
            self.assertAlmostEqual(most, off, delta=2e-3)
        # On the diameter, touched off there, nothing but the words.
        for surface in surfaces(report, "finish", 1):
            for value in surface["deviation_mm"]:
                self.assertLess(abs(value), 1e-3)
        # The smaller nose cuts the 45 degree points 0.0207 mm deep, 0.0146 on
        # each of radius and z; every insert does not.
        gouges = [m["gouge_mm"] for m in report["moves"]]
        deepest = max(most for _, most in gouges)
        self.assertGreater(deepest, off / math.sqrt(2) - 1e-3)
        self.assertLess(deepest, off / math.sqrt(2) + 2.5e-3)
        self.assertLess(max(least for least, _ in gouges), 1e-3)
        self.assertFalse(report["admitted"])
        self.assertTrue(any("mm into the part" in f for m in report["moves"] for f in m["findings"]))
        self.assertEqual(report["material"]["gouge"]["assessment"], "possible_gouge")
        # Each insert is compared with its own cutting face.
        for move in report["moves"]:
            self.assertIn(move["rub_mm"], (None, 0))
            self.assertIn(move["beyond_edges_mm"], (None, 0))

    def test_one_insert_gives_the_program_as_it_is(self):
        planned = job(profile=ROUNDED).plan()
        setup, chunks = posted(planned)
        before = setup.config
        report = setup.insert_range_bounds(chunks, {"cnmg": limits((0.8, 0.8))})
        self.assertTrue(report["admitted"], [m["findings"] for m in report["moves"] if m["findings"]])
        # The ordinary replay's stock: on the Ø12 diameter a hair either way
        # of r 6 by the posted words, both bounds the same.
        spec = report["stock"]["spec"]
        cells = report["stock"]["cells"]
        k = round((-12 - spec["z_min_mm"]) / spec["cell_mm"])
        self.assertAlmostEqual(cells[k]["outer"]["upper_mm"], 6, delta=1e-3)
        self.assertAlmostEqual(cells[k]["outer"]["lower_mm"], cells[k]["outer"]["upper_mm"], delta=1e-6)
        # Asking changes nothing about the setup.
        self.assertEqual(setup.config, before)

    def test_a_round_insert_agrees_with_the_taper_section(self):
        insert = camlib.TurningInsert.iso_code("RCMT0803M0", approach_angle_deg=95)
        cutter = tool("cnmg", insert, nose_radius_mm=4, width_mm=20, length_mm=100)
        planned = job(
            profile=((0, 0, 0), (10, 0, 0), (14, -40, 0)),
            tools=(camlib.TurnToolSetting(cutter, 1, 1),),
            clearance_mm=5,
        ).plan()
        setup, chunks = posted(planned)
        report = setup.insert_range_bounds(chunks, {"cnmg": limits((3.9, 4.1), sides=None)})
        ((chunk, index),) = [
            (c, i)
            for c in chunks
            for i, m in enumerate(c.motions)
            if m.kind == "cut" and m.operation == "finish" and m.curve.start[2] > -20 > m.curve.end[2]
        ]
        section = setup.taper_section(
            chunk, motion_index=index, profile_segment=1, nose_radius_range_mm=(3.9, 4.1), z_mm=-20
        )
        # Radial errors at one z, against distances along the taper's normal.
        cosine = math.cos(math.atan2(4, 40))
        low, high = (cosine * e for e in section["radial_error_mm"])
        (surface,) = surfaces(report, "finish", 1)
        least, most = surface["deviation_mm"]
        self.assertLessEqual(least, low + 1e-6)
        self.assertGreaterEqual(most, high - 1e-6)
        self.assertAlmostEqual(least, low, delta=1.5e-3)
        self.assertAlmostEqual(most, high, delta=1.5e-3)

    def test_a_bore_reports_metal_left_as_positive_too(self):
        insert = camlib.TurningInsert.iso_code("RCMT0803M0", approach_angle_deg=95)
        bar = tool("bar", insert, nose_radius_mm=4, width_mm=2, length_mm=60, offset_mm=1, side="inner")
        planned = job(
            profile=((0, 0, 0), (28, 0, 0), (28, -40, 0)),
            bore=((17, 0, 0), (15, -30, 0)),
            stock=camlib.TurnStockSpec(-60, 0, 30, bore_radius_mm=14.9),
            tools=(camlib.TurnToolSetting(bar, 1, 1),),
            clearance_mm=5,
            operations=(camlib.TurnBoreFinish("bf", "bar", -22, feed_mm_rev=0.08, rpm=1200),),
        ).plan()
        setup, chunks = posted(planned)
        report = setup.insert_range_bounds(chunks, {"bar": limits((3.9, 4.1), datum="nose_center", sides=None)})
        # With the centre measured, a nose 0.1 mm larger cuts 0.1 mm past the
        # bore and one 0.1 mm smaller leaves 0.1 mm of metal.
        (surface,) = surfaces(report, "bf", 0)
        least, most = surface["deviation_mm"]
        self.assertAlmostEqual(least, -0.1, delta=1.5e-3)
        self.assertAlmostEqual(most, 0.1, delta=1.5e-3)

    def test_a_range_must_be_declared_whole(self):
        setup, chunks = posted(job().plan())
        with self.assertRaisesRegex(ValueError, "at least one tool"):
            setup.insert_range_bounds(chunks, {})
        with self.assertRaisesRegex(ValueError, "touch_off"):
            setup.insert_range_bounds(chunks, {"cnmg": limits((0.7, 0.9), datum="guess")})
        with self.assertRaisesRegex(ValueError, "how far each side may be turned"):
            setup.insert_range_bounds(chunks, {"cnmg": limits((0.7, 0.9), sides=None)})
        with self.assertRaisesRegex(ValueError, "both major_side_deg and minor_side_deg"):
            setup.insert_range_bounds(chunks, {"cnmg": limits((0.7, 0.9), sides=((0, 0), None))})
        with self.assertRaisesRegex(ValueError, "do not contain"):
            setup.insert_range_bounds(chunks, {"cnmg": limits((0.81, 0.9))})
        with self.assertRaisesRegex(ValueError, "does not have"):
            setup.insert_range_bounds(chunks, {"other": limits((0.7, 0.9))})
        other = job(chuck_z_mm=-49).job.compile().setup("lathe")
        with self.assertRaisesRegex(ValueError, "different setup or revision"):
            other.insert_range_bounds(chunks, {"cnmg": limits((0.7, 0.9))})
        # The nominal tool's own values are not touched by any of it.
        self.assertEqual(cnmg().nose_radius_mm, 0.8)


if __name__ == "__main__":
    unittest.main()
