"""Five-axis finishing and contouring (#6) from Python: the operations as the engine reads them, and a dome finished on
tri-dexel stock and compared with its own solid."""

import importlib.util
import json
import math
import unittest

import camlib
from camlib.simulation import SimulationError, Update
from support import multiaxis_parts as parts

SPEC = dict(
    clearance_z_mm=30,
    clearance_mm=0.5,
    retract_mm=1,
    feed_mm_min=600,
    plunge_mm_min=200,
    spindle_rpm=8000,
    tool_number=1,
    length_register=1,
    coolant="off",
)
PLATE = camlib.SurfaceMesh([((0, 0, 0), (10, 0, 0), (10, 10, 0)), ((0, 0, 0), (10, 10, 0), (0, 10, 0))])


def finish(**values):
    return camlib.MultiaxisFinish(
        "finish",
        "tool",
        PLATE,
        **{
            "passes": camlib.ParallelPasses(),
            "axis": camlib.SurfaceAxis(lead_deg=10),
            "stepover_mm": 1,
            **SPEC,
            **values,
        },
    )


def run(job):
    """The moves of the job's one setup and the stock it leaves."""
    motions = []
    with job.regenerate(None) as r:
        for u in r:
            if isinstance(u.update, Update):
                motions.append(u.update.motion)
        return motions, r.states["top"]


class Definitions(unittest.TestCase):
    def test_every_axis_and_pattern_is_written_as_the_engine_reads_it(self):
        self.assertEqual(
            finish().to_dict()["axis"],
            {"kind": "surface", "lead_deg": 10.0, "tilt_deg": 0.0},
        )
        point = camlib.PointAxis((0, 0, 50), lean="toward").to_dict()
        self.assertEqual(point, {"kind": "point", "point_mm": (0.0, 0.0, 50.0), "lean": "toward"})
        guides = camlib.InterpolatedAxis([((0, 0, 0), (0, 0, 2)), ((9, 0, 0), (0, 3, 4))]).to_dict()["guides"]
        self.assertEqual([g["axis"] for g in guides], [(0, 0, 1), (0, 0.6, 0.8)])
        # Rows along +X step toward +Y; along +Y they step toward -X.
        self.assertEqual(camlib.ParallelPasses().to_dict()["across"], (0, 1, 0))
        self.assertEqual(camlib.ParallelPasses(90).to_dict()["across"], (-1, 0, 0))
        across = camlib.ParallelPasses(30).to_dict()["across"]
        self.assertAlmostEqual(across[0], -0.5)
        self.assertAlmostEqual(across[1], math.sqrt(3) / 2)
        self.assertEqual(camlib.GeodesicPasses().to_dict()["seed"], {"kind": "boundary"})
        contour = camlib.MultiaxisContour(
            "edge", "tool", PLATE, [[(0, 0, 0), (10, 0, 0)]], camlib.FixedAxis((0, -1, 1)), **SPEC
        ).to_dict()
        self.assertEqual(contour["kind"], "multiaxis_contour")
        self.assertEqual(contour["curves"], [{"points_mm": ((0, 0, 0), (10, 0, 0))}])
        self.assertNotIn("stepover_mm", contour)

    def test_what_contradicts_itself_is_refused(self):
        for wrong, said in (
            (lambda: camlib.PointAxis((0, 0, 0), lean="up"), "toward"),
            (lambda: camlib.FixedAxis((0, 0, 0)), "direction"),
            (lambda: camlib.ParallelPasses(30, across=(0, 1, 0)), "not both"),
            (lambda: camlib.ContactCurve([(0, 0, 0)]), "two points"),
            (lambda: camlib.ContactCurve([(0, 0, 0), (1, 0, 0)], [(0, 0, 1)]), "one for each"),
            (lambda: finish(unreachable="skip").to_dict(), "leave"),
            (lambda: finish(frame=camlib.WorkFrame()).to_dict(), "machine too"),
        ):
            with self.subTest(said), self.assertRaisesRegex(ValueError, said):
                wrong()

    def test_a_rotary_setup_gives_the_operation_its_machine(self):
        from camlib.multiaxis import on_machine

        machine = camlib.Kinematics(
            (camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 3600, travel_deg=(-90, 90)),),
        )
        frame = {"origin_mm": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}
        placed = on_machine(finish().to_dict(), machine, frame)["machine"]
        self.assertEqual(placed, {"kinematics": machine.to_dict(), "frame": frame})
        # What the operation says itself stands.
        own = finish(max_turn_deg_mm=2).to_dict()
        self.assertIs(on_machine(own, machine, frame), own)
        self.assertEqual(on_machine({"kind": "drilling"}, machine, frame), {"kind": "drilling"})


@unittest.skipIf(importlib.util.find_spec("cadquery") is None, "needs CadQuery")
class FlowCurves(unittest.TestCase):
    def test_a_cylinder_side_is_laid_out_within_the_stepover(self):
        import cadquery as cq

        side = cq.Workplane("XY").cylinder(20, 8).faces("%CYLINDER").val()
        # Rings up the side: 20 mm at 3 mm at most is 7 steps of the greedy rule (6 of 3 and one of 2).
        curves = camlib.flow_curves(side, stepover_mm=3, along="u", sample_mm=0.5)
        self.assertEqual(len(curves), 8)
        heights = [c.points_mm[0][2] for c in curves]
        for a, b in zip(heights, heights[1:]):
            self.assertLessEqual(abs(b - a), 3 + 1e-9)
        self.assertAlmostEqual(abs(heights[-1] - heights[0]), 20)
        for c in curves:
            for p, q in zip(c.points_mm, c.points_mm[1:]):
                self.assertAlmostEqual(math.hypot(p[0], p[1]), 8)
                self.assertLessEqual(math.dist(p, q), 0.5)


class Runs(unittest.TestCase):
    def test_a_dome_is_finished_with_the_tool_leading(self):
        motions, state = run(parts.dome_job())
        cuts = [m for m in motions if m["kind"] in ("cut", "link")]
        self.assertGreater(len(cuts), 100)
        for m in cuts:
            # The ball's centre stays 43 mm from the sphere's, within the mesh's error and the path error.
            centre = [t + 3 * a for t, a in zip(m["curve"]["start"], m["axis"]["start"])]
            centre[2] -= parts.CENTRE
            self.assertAlmostEqual(math.hypot(*centre), 43, delta=0.005 + parts.DOME_ERROR)
        self.assertTrue(any(abs(m["axis"]["angle_rad"]) > 1e-3 for m in cuts))
        # The stock left is the dome: 0.25 mm cells, compared as the other tri-dexel tests do (1.5 cells).
        report = state.compare_solid(parts.dome_solid(), 0.375)
        self.assertEqual(report["gouge"]["assessment"], "within_tolerance", report["gouge"])
        self.assertEqual(report["residual"]["assessment"], "within_tolerance", report["residual"])

    def test_a_height_field_is_refused_by_name(self):
        setup = parts.dome_job().setups[0]
        flat = camlib.StockSpec((-9, -9, 0), (9, 9, 14.25), 0.5)
        job = camlib.Job("dome", "1", (camlib.Setup(**{**vars(setup), "stock": flat}),))
        with self.assertRaisesRegex((SimulationError, ValueError), "tri-dexel"):
            run(job)

    def test_shared_meshes_come_back_inline(self):
        # The manifest holds the surface and the rest of the part once each; read back, both are where they were.
        from camlib._geometry import resolve_geometry, share_geometry

        definition = json.loads(json.dumps(parts.cavity_job().setups[0].operations[0].operation.to_dict()))
        shared = share_geometry({"operations": [definition]})
        self.assertEqual(len(shared["geometry"]), 2)
        self.assertEqual(resolve_geometry(shared)["operations"][0], definition)


if __name__ == "__main__":
    unittest.main()
