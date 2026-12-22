"""A solid with offset curves is meshed within its declared error (#666).

`offset2D` of a spline wire leaves `GeomAbs_OffsetCurve` edges: as trimming curves of the planar faces they bound
and as the basis curves of the extruded walls. The adapter had no derivative bound for them and refused the solid.
Their bounds come from the basis curve's control nets (first to third derivative, and its speed bounded away from
zero: `camlib._offset_curve`), and are checked here against the kernel's own derivatives, the trims' real sag, and
the mesh against the solid, none of it with the adapter's own bookkeeping.
"""

import math
import unittest

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib import _cad_surface as cad
from camlib.cadquery import export_surface_mesh

if cq is not None:
    from test_cad_watertight import distance_to_mesh, distance_to_solid, edge_points, surface_points, unmatched_edges

POINTS = [(0.0, 0.0), (15.0, 3.0), (30.0, 0.0), (30.0, 20.0), (15.0, 17.0), (0.0, 20.0)]
MAX_ERROR = 0.005


def _wire():
    return cq.Workplane("XY").workplane(offset=7.5).spline(POINTS).close()


def offset_pocket():
    """A block with a pocket whose outline is a closed spline offset 2 mm outward (arcs at its corners)."""
    return cq.Workplane("XY").box(60.0, 50.0, 15.0).cut(_wire().offset2D(2.0, kind="arc").extrude(-5.0)).val()


def spline_pocket():
    """The same pocket on the spline itself, with no offset curve."""
    return cq.Workplane("XY").box(60.0, 50.0, 15.0).cut(_wire().extrude(-5.0)).val()


def lens_plate():
    """A plate with a pocket round an island, the island's outline a closed spline through 120 points offset 2 mm:
    the edges the kernel makes of it end a hair (1e-10) past the spline's knots."""
    points = []
    for n in range(120):
        a = 2 * math.pi * n / 120
        points.append(((22 + 1.5 * math.sin(3 * a)) * math.cos(a), (14 + 1.5 * math.cos(2 * a)) * math.sin(a)))
    outline = cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*p) for p in points], periodic=True)])
    outline = outline.offset2D(2.0)[0]
    island = cq.Workplane(obj=cq.Solid.extrudeLinear(outline, [], cq.Vector(0, 0, 6.0)))
    pocket = cq.Workplane("XY").rect(70.0, 44.0).extrude(6.0).cut(island)
    return (
        cq.Workplane("XY").box(90.0, 60.0, 15.0, centered=(True, True, False)).cut(pocket.translate((0, 0, 9.0))).val()
    )


def offset_curves(shape):
    """Every offset curve of the solid as the adapter meets it: (what, adaptor, dimension)."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d
    from OCP.GeomAbs import GeomAbs_OffsetCurve
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    for index, edge in enumerate(shape.Edges()):
        curve = BRepAdaptor_Curve(edge.wrapped)
        if curve.GetType() == GeomAbs_OffsetCurve:
            yield f"edge {index}", curve, 3
    for index, face in enumerate(shape.Faces()):
        explorer = TopExp_Explorer(face.wrapped, TopAbs_EDGE)
        while explorer.More():
            curve = BRepAdaptor_Curve2d(TopoDS.Edge(explorer.Current()), face.wrapped)
            if curve.GetType() == GeomAbs_OffsetCurve:
                yield f"face {index} trim", curve, 2
            explorer.Next()


def derivatives(curve, dimension, t):
    """The kernel's own first and second derivative magnitudes at t."""
    if dimension == 2:
        from OCP.gp import gp_Pnt2d as Point, gp_Vec2d as Vector
    else:
        from OCP.gp import gp_Pnt as Point, gp_Vec as Vector
    p, d1, d2 = Point(), Vector(), Vector()
    curve.D2(t, p, d1, d2)
    return d1.Magnitude(), d2.Magnitude()


@unittest.skipIf(cq is None, "needs CadQuery")
class OffsetCurveBoundTest(unittest.TestCase):
    def test_bounds_cover_the_kernels_derivatives_of_every_offset_curve(self):
        found = list(offset_curves(offset_pocket()))
        self.assertTrue(any(d == 3 for _, _, d in found) and any(d == 2 for _, _, d in found), [n for n, _, _ in found])
        for name, curve, dimension in found:
            speed, accel = cad._curve_bounds(curve, dimension)
            first, last = curve.FirstParameter(), curve.LastParameter()
            samples = [derivatives(curve, dimension, first + (last - first) * n / 400) for n in range(401)]
            real_speed, real_accel = max(s for s, _ in samples), max(a for _, a in samples)
            self.assertIsNotNone(accel, name)
            self.assertGreaterEqual(speed, real_speed - 1e-9, name)
            self.assertGreaterEqual(accel, real_accel - 1e-9, name)
            # Near them, too: a bound many times the real derivative is a mesh many times too fine.
            self.assertLessEqual(speed, 2 * real_speed, name)
            self.assertLessEqual(accel, 4 * real_accel, name)

    def test_an_edge_that_ends_a_hair_past_a_knot_is_bounded_near_its_real_derivatives(self):
        # The sliver of the spline's next arc is about 1e-10 long: its derivatives taken as float differences of its
        # poles were their rounding, and bounded one of 0.2 by 9,761.
        found = [(name, curve) for name, curve, dimension in offset_curves(lens_plate()) if dimension == 3]
        self.assertGreater(len(found), 2)
        for name, curve in found:
            speed, accel = cad._curve_bounds(curve, 3)
            first, last = curve.FirstParameter(), curve.LastParameter()
            samples = [derivatives(curve, 3, first + (last - first) * n / 400) for n in range(401)]
            real_speed, real_accel = max(s for s, _ in samples), max(a for _, a in samples)
            self.assertGreaterEqual(speed, real_speed - 1e-9, name)
            self.assertGreaterEqual(accel, real_accel - 1e-9, name)
            self.assertLessEqual(speed, 2 * real_speed, name)
            self.assertLessEqual(accel, 4 * real_accel + 1, name)

    def test_a_trims_reach_covers_its_span_and_follows_its_real_sag(self):
        trims = [(name, curve) for name, curve, dimension in offset_curves(offset_pocket()) if dimension == 2]
        for name, curve in trims:
            reach = cad._trim_reach(curve)
            first, last = curve.FirstParameter(), curve.LastParameter()
            for start, share in ((0.0, 1.0), (0.1, 0.35), (0.07, 1 / 64), (0.5, 1 / 64), (0.9, 1 / 64)):
                t0 = first + start * (last - first)
                t1 = min(last, t0 + share * (last - first))
                a, b = (curve.Value(t).Coord() for t in (t0, t1))
                span = [curve.Value(t0 + (t1 - t0) * n / 96).Coord() for n in range(97)]
                chord = [tuple(p + n / 96 * (q - p) for p, q in zip(a, b)) for n in range(97)]
                sag = max(
                    max(cad._segment_distance(p, a, b) for p in span),
                    max(min(math.dist(p, q) for q in span) for p in chord),
                )
                bound = reach(t0, t1, a, b, (0.0, 0.0))
                self.assertLessEqual(sag, bound + 1e-12 + 0.02 * math.dist(a, b) / 96, (name, start, share))
                if share < 0.1:
                    # Over a short span the bound is the span's own, not the whole curve's tightest bend's.
                    self.assertLessEqual(bound, 8 * sag + 1e-9, (name, start, share))

    def test_a_basis_curve_with_no_normal_to_offset_along_is_refused_by_name(self):
        from OCP.Geom import Geom_BezierCurve, Geom_OffsetCurve
        from OCP.GeomAdaptor import GeomAdaptor_Curve
        from OCP.gp import gp_Dir, gp_Pnt

        try:
            from OCP.TColgp import TColgp_Array1OfPnt
        except ImportError:  # OCP 8 moved collection aliases.
            from OCP.collections import Array1_gp_Pnt as TColgp_Array1OfPnt

        # (A B-spline that is only C0 at a knot cannot be given: the kernel itself refuses to build an offset curve on
        # one, "Offset on C0 curve".)

        def bezier(points):
            array = TColgp_Array1OfPnt(1, len(points))
            for i, xyz in enumerate(points, 1):
                array.SetValue(i, gp_Pnt(*xyz))
            return Geom_BezierCurve(array)

        # A cubic that stops at its start (its first two poles are one point): no bounded normal there.
        stopped = Geom_OffsetCurve(bezier(((0, 0, 0), (0, 0, 0), (1, 1, 0), (2, 0, 0))), 0.5, gp_Dir(0, 0, 1))
        with self.assertRaisesRegex(ValueError, "GeomAbs_OffsetCurve.*basis tangent vanishes"):
            cad._curve_bounds(GeomAdaptor_Curve(stopped), 3)

    def test_a_curve_off_the_plane_across_its_offset_direction_is_bounded(self):
        from OCP.Geom import Geom_BezierCurve, Geom_OffsetCurve
        from OCP.GeomAdaptor import GeomAdaptor_Curve
        from OCP.gp import gp_Dir, gp_Pnt

        try:
            from OCP.TColgp import TColgp_Array1OfPnt
        except ImportError:  # OCP 8 moved collection aliases.
            from OCP.collections import Array1_gp_Pnt as TColgp_Array1OfPnt

        # The offset is along T x V over its length, whatever plane the curve lies in: a curve that climbs along V
        # (not along it anywhere) has a normal with bounded derivatives too.
        array = TColgp_Array1OfPnt(1, 4)
        for i, xyz in enumerate(((0, 0, 0), (1, 1, 0), (2, 1, 1), (3, 0, 1)), 1):
            array.SetValue(i, gp_Pnt(*xyz))
        lifted = GeomAdaptor_Curve(Geom_OffsetCurve(Geom_BezierCurve(array), 0.5, gp_Dir(0, 0, 1)))
        speed, accel = cad._curve_bounds(lifted, 3)
        samples = [derivatives(lifted, 3, n / 400) for n in range(401)]
        real_speed, real_accel = max(s for s, _ in samples), max(a for _, a in samples)
        self.assertGreaterEqual(speed, real_speed - 1e-9)
        self.assertGreaterEqual(accel, real_accel - 1e-9)
        self.assertLessEqual(speed, 2 * real_speed)
        self.assertLessEqual(accel, 4 * real_accel)

    def test_the_offset_of_a_rational_arc_is_bounded_near_its_real_derivatives(self):
        from OCP.Geom2d import Geom2d_BezierCurve, Geom2d_OffsetCurve
        from OCP.Geom2dAdaptor import Geom2dAdaptor_Curve
        from OCP.gp import gp_Pnt2d

        try:
            from OCP.TColgp import TColgp_Array1OfPnt2d
            from OCP.TColStd import TColStd_Array1OfReal
        except ImportError:  # OCP 8 moved collection aliases.
            from OCP.collections import Array1_gp_Pnt2d as TColgp_Array1OfPnt2d
            from OCP.collections import Array1_double as TColStd_Array1OfReal

        # A quarter circle of radius 3 as a rational quadratic: its speed is not constant on this parameter, so the
        # least speed its normal's bound divides by is not the speed of its hull's nearest pole.
        w = math.sqrt(0.5)
        poles, weights = TColgp_Array1OfPnt2d(1, 3), TColStd_Array1OfReal(1, 3)
        for i, (xy, weight) in enumerate((((3.0, 0.0), 1.0), ((3.0, 3.0), w), ((0.0, 3.0), 1.0)), 1):
            poles.SetValue(i, gp_Pnt2d(*xy))
            weights.SetValue(i, weight)
        curve = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(Geom2d_BezierCurve(poles, weights), 0.5))
        speed, accel = cad._curve_bounds(curve, 2)
        samples = [derivatives(curve, 2, n / 400) for n in range(401)]
        real_speed, real_accel = max(s for s, _ in samples), max(a for _, a in samples)
        self.assertGreaterEqual(speed, real_speed - 1e-9)
        self.assertGreaterEqual(accel, real_accel - 1e-9)
        self.assertLessEqual(speed, 2 * real_speed)
        self.assertLessEqual(accel, 4 * real_accel)


@unittest.skipIf(cq is None, "needs CadQuery")
class OffsetCurveSolidTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.shape = offset_pocket()
        cls.surface = export_surface_mesh(
            cls.shape, source=dict(model="offset pocket", revision="1"), max_error_mm=MAX_ERROR
        )

    def test_the_solid_is_watertight_and_encloses_its_volume(self):
        surface = self.surface
        self.assertIn("EXTRUSION", {face["kind"] for face in surface.source["face_bounds"]})
        self.assertEqual(unmatched_edges(surface.triangles), [])
        array = np.array(surface.triangles)
        normals = np.cross(array[:, 1] - array[:, 0], array[:, 2] - array[:, 0])
        volume = np.einsum("ij,ij->", array[:, 0], normals) / 6
        area = np.linalg.norm(normals, axis=1).sum() / 2
        self.assertLessEqual(abs(volume - self.shape.Volume()), area * surface.surface_error_mm)

    def test_the_declared_error_bounds_the_measured_deviation_both_ways(self):
        surface, shape = self.surface, self.shape
        declared = surface.surface_error_mm
        self.assertLessEqual(declared, MAX_ERROR)
        reach = 4 * MAX_ERROR
        measured = dict(
            surface_to_mesh=distance_to_mesh(surface_points(shape), surface.triangles, reach),
            edges_to_mesh=distance_to_mesh(edge_points(shape), surface.triangles, reach),
            mesh_to_surface=distance_to_solid(shape, surface.triangles),
        )
        for direction, value in measured.items():
            self.assertLessEqual(value, declared, (direction, measured))

    def test_a_plate_whose_edges_end_a_hair_past_a_knot_is_meshed_like_any_other(self):
        # Refused before: "needs about 12,802,919 facets ... and about 9.16 GiB of memory".
        shape = lens_plate()
        surface = export_surface_mesh(shape, source=dict(model="lens plate", revision="1"), max_error_mm=MAX_ERROR)
        self.assertEqual(unmatched_edges(surface.triangles), [])
        self.assertLess(len(surface.triangles), 25_000)
        reach = 4 * MAX_ERROR
        self.assertLessEqual(
            distance_to_mesh(surface_points(shape), surface.triangles, reach), surface.surface_error_mm
        )
        self.assertLessEqual(distance_to_solid(shape, surface.triangles), surface.surface_error_mm)

    def test_the_offset_costs_a_bounded_multiple_of_the_same_pocket_without_it(self):
        # With the whole curve's bound on every chord of a trim this solid took 400,610 facets; the same pocket on
        # the spline itself takes under two thousand.
        plain = export_surface_mesh(
            spline_pocket(), source=dict(model="spline pocket", revision="1"), max_error_mm=MAX_ERROR
        )
        # Measured: 2,876 against 1,830.
        self.assertLess(len(self.surface.triangles), 3 * len(plain.triangles))


if __name__ == "__main__":
    unittest.main()
