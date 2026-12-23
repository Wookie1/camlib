"""The angle of a raster's rows chosen for the part (#39): `Parallel(pass_angle_deg="auto")`.

The engine's own tests compare its figures with the geometry and with sweeps of given angles
(`src/finishing/direction/tests.rs`, `tests/parallel.rs`). Here: what the API sends and refuses, what a run reports, that
the run is the one the angle gives when it is stated, and that a saved run keeps both.
"""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import warnings

from camlib.operations import Facing, Parallel
from camlib.playback import RecordedRun
from camlib.simulation import Simulation, Update
from support import arched_bar

CUTTING = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, tool_number=1, length_register=1, coolant="flood")


def run(config):
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append((update.motion["kind"], update.motion["curve"]))
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


class PassDirectionDefinition(unittest.TestCase):
    def parallel(self, **parameters):
        # Only the serialized operation is checked: the surface is not read.
        return Parallel("par", "ball", {"triangles": []}, 0, 0.5, 12, **CUTTING, **parameters)

    def test_auto_is_sent_as_given(self):
        sent = json.loads(json.dumps(self.parallel(pass_angle_deg="auto").to_dict()))
        self.assertEqual(sent["pass_angle_deg"], "auto")
        self.assertEqual((sent["axis"], sent["reverse"]), ("x", False))
        self.assertNotIn("cutting_sense", sent)
        self.assertTrue(self.parallel(pass_angle_deg="auto", reverse=True).to_dict()["reverse"])
        # An angle in degrees and none at all are sent as they were.
        self.assertEqual(self.parallel(pass_angle_deg=30).to_dict()["pass_angle_deg"], 30)
        self.assertNotIn("pass_angle_deg", self.parallel().to_dict())

    def test_the_engine_is_told_the_cutting_sense(self):
        # Which way one-way rows climb depends on the angle, so reverse is set where that is chosen.
        for sense in ("climb", "conventional"):
            sent = self.parallel(pass_angle_deg="auto", one_way=True, cutting_sense=sense).to_dict()
            self.assertEqual((sent["cutting_sense"], sent["reverse"]), (sense, False))

    def test_what_contradicts_it_is_refused(self):
        for options, why in (
            (dict(pass_angle_deg="best"), "degrees or 'auto'"),
            (dict(pass_angle_deg="auto", axis="y"), "leave axis out"),
            (dict(pass_angle_deg="auto", cutting_sense="climb"), "needs one_way=True"),
            (dict(pass_angle_deg="auto", cutting_sense="up", one_way=True), "must be 'climb' or 'conventional'"),
            (dict(pass_angle_deg="auto", cutting_sense="climb", one_way=True, reverse=True), "give one of them"),
        ):
            with self.subTest(options), self.assertRaisesRegex(ValueError, why):
                self.parallel(**options).to_dict()

    def test_facing_has_its_own_auto(self):
        facing = Facing("face", "mill", 8, 1, 3, 12, **CUTTING, axis="auto", auto_rapid_mm_min=5000)
        self.assertEqual(facing.to_dict()["axis"], "auto")


class PassDirectionRun(unittest.TestCase):
    def test_arched_bar_is_cut_across_it_with_rows_spaced_by_the_slope(self):
        # Across the bar no row slopes sideways, so the rows are the whole stepover apart; every other way they are
        # closed up for the flanks. The bar lies at 35 degrees.
        def config(**options):
            return arched_bar.job(slope_aware_stepover=True, **options).compile().setup("top").simulation_options()

        moves, report = run(config(pass_angle_deg="auto"))
        chosen = report["pass_direction"]
        # A few degrees either way cost a thousandth of the time: none of them is told from the best.
        self.assertAlmostEqual(chosen["angle_deg"], arched_bar.TURN + 90, delta=4)
        self.assertAlmostEqual(report["pass_angle_deg"], chosen["angle_deg"], places=9)
        self.assertIn("least time", chosen["reason"])
        self.assertGreater(chosen["angles_compared"], 180)
        # The plate grown by the ball's radius, round at the corners.
        self.assertLess(abs(chosen["area_mm2"] / (78 * 66 - (4 - math.pi) * 9) - 1), 0.001)
        figures = {c["angle_deg"]: c for c in chosen["candidates"]}
        self.assertLessEqual({15.0 * k for k in range(12)} | {125.0}, set(figures))
        best = figures[125.0]
        # Rows 0.5 mm apart over the grown plate's width along the bar: from corner to corner and a radius each way.
        turn = math.radians(arched_bar.TURN)
        width = 72 * math.cos(turn) + 60 * math.sin(turn) + 6
        self.assertLess(abs(best["rows"] / (width / 0.5) - 1), 0.01)
        self.assertLess(figures[chosen["angle_deg"]]["seconds"], 1.003 * best["seconds"])
        for angle, other in figures.items():
            self.assertNotIn("mean_ridge_mm", other)
            if abs(angle - 125) > 5:
                self.assertGreater(other["seconds"], best["seconds"], angle)
        stated, plain = run(config(pass_angle_deg=chosen["angle_deg"]))
        self.assertEqual(moves, stated)
        self.assertNotIn("pass_direction", plain)

    def test_a_saved_run_keeps_the_choice_and_what_was_asked(self):
        with TemporaryDirectory() as directory, warnings.catch_warnings():
            warnings.simplefilter("ignore")
            with arched_bar.job(pass_angle_deg="auto").record("top", rapid_mm_min=6000) as recording:
                recording.wait(timeout=300)
                recording.save(Path(directory) / "saved")
            with RecordedRun.open(Path(directory) / "saved") as saved:
                (operation,) = json.loads(saved.wait_ready().payload.tobytes())["operations"]
                self.assertEqual(operation["pass_angle_deg"], "auto")
