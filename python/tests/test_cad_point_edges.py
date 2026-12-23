"""A solid with an edge so short that the kernel meshes it as one point (#714).

Offsetting a closed spline outline twice leaves edges a few nanometres long, longer than their own tolerance. The
kernel's mesher gives both ends of such an edge one node, which the adapter counted as a side of the face its mesh does
not have. The edge is welded to one vertex on every face it bounds, and how far that puts the mesh off a face is
measured there. Checked here against the solid and by the mesh's own incidence, none of it with the adapter's
bookkeeping.
"""

import math
import unittest

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.cadquery import export_surface_mesh

if cq is not None:
    from test_cad_watertight import distance_to_mesh, edge_points, surface_points, unmatched_edges

MAX_ERROR = 0.005


def pocket(short_mm):
    """A plate with a pocket whose outline is a spline closed by a straight edge `short_mm` long; and that outline, as
    points of the spline under a tenth of a millimetre apart (off the curve by under 0.0001 mm between them)."""
    points = []
    for n in range(60):
        a = 2 * math.pi * n / 60
        points.append(((22 + 1.5 * math.sin(3 * a)) * math.cos(a), (14 + 1.5 * math.cos(2 * a)) * math.sin(a)))
    start, end = points[0], (points[0][0], points[0][1] - short_mm)
    spline = cq.Edge.makeSpline([cq.Vector(*p) for p in [*points, end]])
    outline = cq.Wire.assembleEdges([spline, cq.Edge.makeLine(cq.Vector(*end), cq.Vector(*start))])
    cut = cq.Workplane(obj=cq.Solid.extrudeLinear(outline, [], cq.Vector(0, 0, 5))).translate((0, 0, 10))
    plate = cq.Workplane("XY").box(60.0, 50.0, 15.0, centered=(True, True, False)).cut(cut).val()
    return plate, np.array([p.toTuple()[:2] for p in spline.positions(np.linspace(0, 1, 2001))])


def distance_to_plate(triangles, outline):
    """The largest distance from a facet's corners, side midpoints and centroid to the plate's own faces, worked out from
    its drawing (the kernel's distance search is not asked): the box's sides and bottom, the pocket's floor inside the
    outline, the top outside it, and the wall along the outline."""
    t = np.array(triangles)
    points = np.unique(
        np.concatenate([t.reshape(-1, 3), ((t + np.roll(t, 1, 1)) / 2).reshape(-1, 3), t.mean(1)]), axis=0
    )
    a, b = outline, np.roll(outline, -1, 0)
    ab, span = b - a, np.maximum(((b - a) ** 2).sum(1), 1e-30)
    worst = 0.0
    for x, y, z in points:
        along = np.clip(((np.array((x, y)) - a) * ab).sum(1) / span, 0, 1)
        away = float(np.hypot(*(a + along[:, None] * ab - (x, y)).T).min())
        crossing = (a[:, 1] > y) != (b[:, 1] > y)
        at = a[crossing, 0] + (y - a[crossing, 1]) * ab[crossing, 0] / ab[crossing, 1]
        inside = np.count_nonzero(at > x) % 2 == 1
        outside_box = max(abs(x) - 30.0, abs(y) - 25.0, -z, z - 15.0, 0.0)
        faces = [
            math.hypot(z - 10.0, 0.0 if inside else away),
            math.hypot(z - 15.0, away if inside else 0.0),
            math.hypot(away, max(10.0 - z, 0.0)),
            30.0 - abs(x),
            25.0 - abs(y),
            abs(z),
        ]
        worst = max(worst, outside_box, min(abs(d) for d in faces))
    return worst


def volume(triangles):
    return (
        sum(
            a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
            for a, b, c in triangles
        )
        / 6
    )


@unittest.skipIf(cq is None, "needs CadQuery")
class PointEdgeTest(unittest.TestCase):
    def test_an_edge_meshed_as_one_point_leaves_a_watertight_mesh_within_its_error(self):
        # 1e-4 is meshed as an edge; the others came back as one node, and were refused.
        for short in (1e-4, 5e-6, 4e-7):
            with self.subTest(short_mm=short):
                shape, outline = pocket(short)
                shortest = min(edge.Length() for edge in shape.Edges())
                self.assertAlmostEqual(shortest, short, delta=short / 100)
                surface = export_surface_mesh(
                    shape, source=dict(model="short edge", revision="1"), max_error_mm=MAX_ERROR
                )
                triangles = surface.triangles
                self.assertLessEqual(surface.surface_error_mm, MAX_ERROR)
                self.assertEqual(unmatched_edges(triangles), [])
                self.assertFalse([t for t in triangles if len(set(t)) < 3])
                self.assertLess(abs(volume(triangles) - shape.Volume()), MAX_ERROR * shape.Area())
                reach = surface.surface_error_mm + 1e-6
                self.assertLessEqual(distance_to_mesh(edge_points(shape), triangles, reach), reach)
                self.assertLessEqual(distance_to_mesh(surface_points(shape), triangles, reach), reach)
                self.assertLessEqual(distance_to_plate(triangles, outline), reach)


if __name__ == "__main__":
    unittest.main()
