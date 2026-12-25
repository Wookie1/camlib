import math
import unittest

from camlib.surface import SurfaceMesh


class SurfaceValidationTest(unittest.TestCase):
    def test_surface_error_range_is_checked_at_construction(self):
        triangles = (((0, 0, 1), (1, 0, 1), (0, 1, 1)),)
        for error in (0, 0.1, math.nextafter(0.1, 0)):
            self.assertEqual(SurfaceMesh(triangles, error).to_dict()['surface_error_mm'], error)
        for error in (-math.ulp(0.0), math.nextafter(0.1, math.inf), 0.117, math.nan, math.inf, -math.inf):
            with self.subTest(error=error), self.assertRaisesRegex(ValueError, 'surface_error_mm .*0..=0.1 mm'):
                SurfaceMesh(triangles, error)

    def test_transformed_preserves_error_and_validates_rigid_frame(self):
        from camlib.motion import WorkFrame

        mesh = SurfaceMesh((((1.0, 2.0, 3.0), (4.0, 2.0, 3.0), (1.0, 5.0, 3.0)),), 0.005, {"id": "p"})
        flip = WorkFrame(origin_mm=(0.0, 0.0, 24.13), x=(1.0, 0.0, 0.0), y=(0.0, -1.0, 0.0), z=(0.0, 0.0, -1.0))
        moved = mesh.transformed(flip)
        self.assertEqual(moved.surface_error_mm, 0.005)
        self.assertEqual(moved.source, {"id": "p"})
        self.assertAlmostEqual(moved.triangles[0][0][0], 1.0)
        self.assertAlmostEqual(moved.triangles[0][0][1], -2.0)
        self.assertAlmostEqual(moved.triangles[0][0][2], 21.13)
        # Round-tripping the 180-deg X flip restores the original coordinates.
        back = moved.transformed(flip)
        for p, q in zip(mesh.triangles[0], back.triangles[0]):
            for a, b in zip(p, q):
                self.assertAlmostEqual(a, b)
        # Reflection (left-handed) and non-unit axes are rejected.
        with self.assertRaisesRegex(ValueError, "orthonormal"):
            mesh.transformed(WorkFrame(x=(1, 0, 0), y=(0, -1, 0), z=(0, 0, 1)))
        with self.assertRaisesRegex(ValueError, "orthonormal"):
            mesh.transformed(WorkFrame(x=(2, 0, 0), y=(0, 1, 0), z=(0, 0, 1)))
