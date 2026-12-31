"""camlib.cadquery.export_face_surfaces: some of a solid's faces and all the others, of one watertight mesh."""

from collections import Counter
import math
import unittest

try:
    import cadquery as cq
except ImportError:  # the adapter is optional
    cq = None


def area(mesh):
    total = 0.0
    for a, b, c in mesh.triangles:
        u, v = ([p[k] - a[k] for k in range(3)] for p in (b, c))
        total += math.hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]) / 2
    return total


def open_edges(*meshes):
    """The edges only one facet has, over all the meshes together."""
    seen = Counter()
    for mesh in meshes:
        for t in mesh.triangles:
            for p, q in zip(t, t[1:] + t[:1]):
                seen[frozenset((p, q))] += 1
    return sum(1 for n in seen.values() if n != 2)


@unittest.skipIf(cq is None, "CadQuery is not installed")
class FaceSurfaces(unittest.TestCase):
    def split(self, solid, faces, **options):
        from camlib.cadquery import export_face_surfaces

        chosen, rest = export_face_surfaces(solid, faces, **options)
        self.assertEqual(chosen.surface_error_mm, rest.surface_error_mm)
        self.assertEqual(open_edges(chosen, rest), 0)
        # A facet lies under or over its face by the stated error, so its area is the face's to that order.
        for mesh, own in ((chosen, faces), (rest, [f for f in solid.Faces() if not any(f.isSame(p) for p in faces)])):
            want = sum(f.Area() for f in own)
            self.assertAlmostEqual(area(mesh) / want, 1.0, delta=2e-3)
        return chosen, rest

    def test_a_dome_on_a_block(self):
        # The dome holds its sphere's pole, so it is meshed on a turned sphere: another face than the solid's.
        ball = cq.Workplane().sphere(40).translate((0, 0, -26))
        solid = (
            cq.Workplane().box(20, 20, 30, centered=(True, True, False)).translate((0, 0, -10)).intersect(ball).val()
        )
        dome = [f for f in solid.Faces() if f.geomType() == "SPHERE"]
        self.assertEqual(len(dome), 1)
        chosen, _ = self.split(solid, dome)
        for t in chosen.triangles:
            for x, y, z in t:
                self.assertAlmostEqual(math.hypot(x, y, z + 26), 40, delta=chosen.surface_error_mm + 1e-6)

    def test_flat_faces_of_a_plain_block(self):
        solid = cq.Workplane().box(30, 20, 10).val()
        chosen, rest = self.split(solid, [solid.Faces()[0], solid.Faces()[3]])
        self.assertEqual((len(chosen.triangles), len(rest.triangles)), (4, 8))

    def test_one_of_two_alike_and_a_fillet(self):
        solid = (
            cq.Workplane()
            .box(60, 30, 10)
            .faces(">Z")
            .workplane()
            .pushPoints([(-15, 0), (15, 0)])
            .hole(8)
            .edges("|Z")
            .fillet(3)
            .val()
        )
        holes = [f for f in solid.Faces() if f.geomType() == "CYLINDER" and f.Area() > 200]
        self.assertEqual(len(holes), 2)
        chosen, _ = self.split(solid, holes[:1])
        side = math.copysign(1, holes[0].Center().x)
        self.assertTrue(all(side * p[0] > 0 for t in chosen.triangles for p in t))
        corner = [f for f in solid.Faces() if f.geomType() == "CYLINDER" and f.Area() < 100]
        self.split(solid, corner[:2])

    def test_every_face_and_faces_of_something_else(self):
        from camlib.cadquery import export_face_surfaces

        solid = cq.Workplane().box(30, 20, 10).val()
        whole, rest = export_face_surfaces(solid, solid.Faces())
        self.assertIsNone(rest)
        self.assertEqual(len(whole.triangles), 12)
        other = cq.Workplane().box(5, 5, 5).val()
        for faces in ((), other.Faces()[:1]):
            with self.assertRaisesRegex(ValueError, "faces of the solid itself"):
                export_face_surfaces(solid, faces)

    def test_a_solid_meshed_once_for_several_sets_of_faces(self):
        from unittest import mock

        import camlib.cadquery as adapter

        # A dome (meshed on a turned sphere, so its face is another than the solid's) with a hole through it.
        ball = cq.Workplane().sphere(40).translate((0, 0, -26))
        solid = (
            cq.Workplane().box(20, 20, 30, centered=(True, True, False)).translate((0, 0, -10)).intersect(ball)
        ).cut(cq.Workplane().circle(3).extrude(40, both=True))
        own = solid.val().Faces()
        dome = [f for f in own if f.geomType() == "SPHERE"]
        hole = [f for f in own if f.geomType() == "CYLINDER"]
        flat = [f for f in own if f.geomType() == "PLANE"]
        sets = (dome, hole, flat[:2], dome + hole)
        apart = [adapter.export_face_surfaces(solid, some, source={"part": "x", "name": "cap"}) for some in sets]

        with mock.patch.object(adapter, "export_surface_mesh", wraps=adapter.export_surface_mesh) as meshed:
            whole = adapter.SolidSurface(solid)
            for some, (faces, rest) in zip(sets, apart):
                got = whole.split(some, source={"name": "cap"})
                self.assertEqual((got[0].triangles, got[1].triangles), (faces.triangles, rest.triangles))
                self.assertEqual(got[0].surface_error_mm, faces.surface_error_mm)
                self.assertEqual((got[0].source["part"], got[1].source["part"]), ("faces", "rest"))
                self.assertEqual(got[0].source["name"], "cap")
                self.assertEqual(got[0].source["triangle_count"], len(got[0].triangles))
                self.assertEqual(open_edges(*got), 0)
                self.assertEqual(len(got[0].triangles) + len(got[1].triangles), len(whole.mesh.triangles))
        self.assertEqual(meshed.call_count, 1)

        every, none = whole.split(own)
        self.assertEqual(sorted(every.triangles), sorted(whole.mesh.triangles))
        self.assertIsNone(none)
        for faces in ((), cq.Workplane().box(5, 5, 5).val().Faces()[:1]):
            with self.assertRaisesRegex(ValueError, "faces of the solid itself"):
                whole.split(faces)

    def test_a_split_that_was_cancelled_can_be_asked_again(self):
        from camlib.cadquery import SolidSurface

        solid = cq.Workplane().box(30, 20, 10).val()
        whole = SolidSurface(solid)
        with self.assertRaisesRegex(ValueError, "cancelled"):
            whole.split(solid.Faces()[:1], cancel=lambda: True)
        self.assertEqual([len(m.triangles) for m in whole.split(solid.Faces()[:1])], [2, 10])

    def test_faces_of_something_else_are_refused_before_the_solid_is_meshed(self):
        from unittest import mock

        import camlib.cadquery as adapter

        solid = cq.Workplane().box(30, 20, 10).val()
        with mock.patch.object(adapter, "export_surface_mesh") as meshed:
            with self.assertRaisesRegex(ValueError, "faces of the solid itself"):
                adapter.export_face_surfaces(solid, cq.Workplane().box(5, 5, 5).val().Faces()[:1])
        meshed.assert_not_called()
