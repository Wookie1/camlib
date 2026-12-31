"""Five-axis finishing and contouring (#6) from Python: the operations as the engine reads them, and a dome finished on
tri-dexel stock and compared with its own solid."""

import importlib.util
import json
import math
import struct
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
        self.assertNotIn("depth_mm", contour)
        groove = camlib.MultiaxisContour(
            "line",
            "tool",
            PLATE,
            [[(0, 0, 0), (10, 0, 0)]],
            camlib.SurfaceAxis(),
            depth_mm=0.3,
            width_error_mm=0.02,
            **SPEC,
        ).to_dict()
        self.assertEqual((groove["depth_mm"], groove["width_error_mm"]), (0.3, 0.02))

    def test_what_contradicts_itself_is_refused(self):
        for wrong, said in (
            (lambda: camlib.PointAxis((0, 0, 0), lean="up"), "toward"),
            (lambda: camlib.FixedAxis((0, 0, 0)), "direction"),
            (lambda: camlib.ParallelPasses(30, across=(0, 1, 0)), "not both"),
            (lambda: camlib.ContactCurve([(0, 0, 0)]), "two points"),
            (lambda: camlib.ContactCurve([(0, 0, 0), (1, 0, 0)], [(0, 0, 1)]), "one for each"),
            (lambda: finish(unreachable="skip").to_dict(), "leave"),
            (
                lambda: camlib.MultiaxisContour(
                    "line", "tool", PLATE, [[(0, 0, 0), (9, 0, 0)]], camlib.SurfaceAxis(), depth_mm=0.3, **SPEC
                ),
                "width_error_mm",
            ),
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
        placed = on_machine(finish().to_dict(), machine, frame, (0.0, 0.0))["machine"]
        self.assertEqual(placed, {"kinematics": machine.to_dict(), "frame": frame, "rotary_rad": [0.0, 0.0]})
        # With the machine's bodies the tool is kept where they are clear of each other.
        bodies = {"id": "mill", "kinematics": machine.to_dict()}
        with_bodies = on_machine(finish().to_dict(), machine, frame, (0.0, 0.0), bodies)["machine"]
        self.assertEqual(with_bodies, {**placed, "model": bodies})
        # What the operation says itself stands.
        own = finish(max_turn_deg_mm=2).to_dict()
        self.assertEqual(on_machine(own, machine, frame, (0.0, 0.0)), {**own, "machine": placed})
        stated = {**own, "machine": {"kinematics": machine.to_dict()}}
        self.assertIs(on_machine(stated, machine, frame, (0.0, 0.0)), stated)
        self.assertEqual(on_machine({"kind": "drilling"}, machine, frame, (0.0, 0.0)), {"kind": "drilling"})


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

    def test_lines_along_a_face_that_closes_go_all_the_way_round(self):
        import cadquery as cq

        def cone(turn=360):
            return cq.Workplane(obj=cq.Solid.makeCone(8, 4, 20, angleDegrees=turn)).faces("%CONE").val()

        cylinder = cq.Workplane("XY").cylinder(20, 8).faces("%CYLINDER").val()
        # A chord of 3 mm on the radius of 8 turns 2 asin(3 / 16) = 21.61 degrees: 16 of them and one of 14.2.
        # Across a slot of 10 degrees (a chord of 1.39 mm) the first line and the last are near each other too: both
        # edges of an open face are cut, 350 / 21.61 is 16 steps and a rest.
        for name, face, length, count in (
            ("cylinder", cylinder, 20, 17),
            ("cone", cone(), math.hypot(20, 4), 17),
            ("slit cone", cone(350), math.hypot(20, 4), 18),
        ):
            with self.subTest(name):
                curves = camlib.flow_curves(face, stepover_mm=3, along="v", sample_mm=0.5)
                self.assertEqual(len(curves), count)
                turns = []
                for c in curves:
                    low = min(c.points_mm, key=lambda p: p[2])
                    self.assertAlmostEqual(math.hypot(low[0], low[1]), 8)
                    self.assertAlmostEqual(math.dist(c.points_mm[0], c.points_mm[-1]), length)
                    turns.append(math.degrees(math.atan2(low[1], low[0])) % 360)
                turns.sort()
                steps = [b - a for a, b in zip(turns, turns[1:] + [turns[0] + 360])]
                # None twice, none farther apart than the step.
                self.assertGreater(min(steps), 1)
                self.assertLessEqual(max(steps), 2 * math.degrees(math.asin(3 / 16)) + 1e-6)

        # A step wider than the face: a line on either side.
        curves = camlib.flow_curves(cylinder, stepover_mm=40, along="v", sample_mm=0.5)
        self.assertEqual(len(curves), 2)
        self.assertAlmostEqual(math.dist(curves[0].points_mm[0], curves[1].points_mm[0]), 16)

        # The other way: rings up the cone's side, 20.396 mm along it at 3 mm at most.
        rings = camlib.flow_curves(cone(), stepover_mm=3, along="u", sample_mm=0.5)
        self.assertEqual(len(rings), 8)
        for ring in rings:
            for p in ring.points_mm:
                self.assertAlmostEqual(p[2], ring.points_mm[0][2])
                self.assertAlmostEqual(math.hypot(p[0], p[1]), 8 - p[2] / 5)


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

    def test_a_ring_engraved_in_a_dome_is_the_groove_drawn(self):
        motions, state = run(parts.groove_job())
        cuts = [m for m in motions if m["kind"] == "cut"]
        self.assertGreater(len(cuts), 10)
        # In the plane through the dome's axis the bit's point is 39.6 mm from the sphere's middle, its axis on the
        # radius there, its two sides 30 degrees off that.
        lean = math.asin(parts.RING / parts.SPHERE)
        half = math.radians(parts.GROOVE_ANGLE / 2)
        deep = parts.SPHERE - parts.GROOVE_DEPTH
        at, foot = deep * math.sin(lean), deep * math.cos(lean) + parts.CENTRE

        def height(out):
            side = lean + half if out > at else lean - half
            return min(foot + (out - at) / math.tan(side), math.sqrt(parts.SPHERE**2 - out * out) + parts.CENTRE)

        cells = state.grid["cells"][0]
        cell = 2 * parts.HALF / cells
        bounds = struct.iter_unpack("<dd", state.heights)
        # The mesh's and the path's error, and what they make along a side of 30 degrees.
        slack = (parts.DOME_ERROR + 0.005) / math.sin(half)
        across = cell / math.sqrt(2)
        seen = 0
        for i, (low, high) in enumerate(bounds):
            x, y = ((k + 0.5) * cell - parts.HALF for k in (i % cells, i // cells))
            out = math.hypot(x, y)
            if not 3.8 < out < 6.2:
                continue
            # A Z ray stands for its whole cell. What is possible there is the highest the cutter left over the cell's
            # corners, half a diagonal from its middle; what is certain is what a cutter wider by half a diagonal
            # leaves, its point lower by half a diagonal times the sine of its lean, 0.009. So the groove's own height
            # lies between them, and both are heights it has within half a diagonal; the other half is room for the
            # cells where one move ends and the next begins.
            heights = [height(out + k * across / 4) for k in range(-8, 9)]
            self.assertLessEqual(low, height(out) + slack, (x, y))
            self.assertGreaterEqual(high, height(out) - slack, (x, y))
            self.assertLessEqual(high, max(heights) + slack + 0.02, (x, y))
            self.assertGreaterEqual(low, min(heights) - slack - 0.02, (x, y))
            seen += 1
        self.assertGreater(seen, 7000)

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
