"""A facet beside a curved edge that is thinner than the edge bows.

Halving the edge puts its new vertex on the edge's curve; the facet's own node goes on the straight chord then, since on
the trim it would turn a half of the facet over. Where the chord is farther from the edge than the mesh has error left
for, the solid is meshed again from a finer seed, whose edges bow less; it was refused, as if its edges were loose. Seen
on a compressor wheel (132 faces) at 0.02 mm and at no other error tried. Solids small enough for a test did not show it,
so here the facets round a hole in a dome are called thin on the first seed.
"""

import unittest
from unittest import mock

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.cadquery import export_surface_mesh

if cq is not None:
    from camlib import _cad_surface
    from test_cad_watertight import distance_to_mesh, edge_points, surface_points, unmatched_edges

MAX_ERROR = 0.02


@unittest.skipIf(cq is None, "needs CadQuery")
class ThinFacetTest(unittest.TestCase):
    def setUp(self):
        # A drawn dome, drilled across: the hole's edge bows on the dome 50 times what a node may be off.
        dome = cq.Workplane("XY").spline([(20, 0), (15, 12), (0, 20)]).lineTo(0, 0).close()
        hole = cq.Workplane("XZ").cylinder(80, 8).translate((4, 0, 8))
        self.shape = dome.revolve(360, (0, 0), (0, 1)).cut(hole).val()
        self.seeds = []

    def meshed(self, thin_seeds):
        """The solid's mesh, the facets of its curved faces halved at an edge called thin on each of the first `thin_seeds` seeds."""
        export, area, seeds = _cad_surface._export_curved_solid, _cad_surface._FaceMesh.area, self.seeds

        def seeded(*given):
            seeds.append(given[-1])
            return export(*given)

        def thin(mesh, a, b, c):
            curved = mesh.adaptor.GetType().name != "GeomAbs_Plane"
            return 0.0 if curved and len(seeds) <= thin_seeds else area(mesh, a, b, c)

        with (
            mock.patch.object(_cad_surface, "_export_curved_solid", seeded),
            mock.patch.object(_cad_surface._FaceMesh, "area", thin),
        ):
            return export_surface_mesh(self.shape, max_error_mm=MAX_ERROR)

    def test_the_solid_is_meshed_again_from_a_finer_seed(self):
        surface = self.meshed(1)
        self.assertEqual(self.seeds, [0, 1])
        self.assertLessEqual(surface.surface_error_mm, MAX_ERROR)
        self.assertEqual(unmatched_edges(surface.triangles), [])
        reach = surface.surface_error_mm + 1e-6
        self.assertLessEqual(distance_to_mesh(edge_points(self.shape), surface.triangles, reach), reach)
        self.assertLessEqual(distance_to_mesh(surface_points(self.shape), surface.triangles, reach), reach)

    def test_without_one_the_first_seed_is_enough(self):
        self.meshed(0)
        self.assertEqual(self.seeds, [0])

    def test_a_solid_thin_on_every_seed_is_refused(self):
        def refuse(*given):
            self.seeds.append(given[-1])
            raise _cad_surface._ThinFacet("CAD edge curves lie 0.01 mm from face 0")

        with (
            mock.patch.object(_cad_surface, "_export_curved_solid", refuse),
            self.assertRaisesRegex(ValueError, "CAD edge"),
        ):
            export_surface_mesh(self.shape, max_error_mm=MAX_ERROR)
        self.assertEqual(self.seeds, [0, 1, 2])


if __name__ == "__main__":
    unittest.main()
