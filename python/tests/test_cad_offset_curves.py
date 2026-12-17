"""Certified derivative bounds and surface export for GeomAbs_OffsetCurve (#666)."""

import math
import unittest

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib import _cad_surface as cad
from camlib._offset_curve import _OffsetExtrusionBounds, offset_curve_bounds
from camlib.cadquery import export_surface_mesh

if cq is not None:
    from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.Geom import (
        Geom_BezierCurve,
        Geom_BSplineCurve,
        Geom_Circle,
        Geom_Ellipse,
        Geom_Line,
        Geom_OffsetCurve,
        Geom_Parabola,
        Geom_TrimmedCurve,
    )
    from OCP.Geom2d import (
        Geom2d_BezierCurve,
        Geom2d_BSplineCurve,
        Geom2d_Circle,
        Geom2d_Ellipse,
        Geom2d_Line,
        Geom2d_OffsetCurve,
        Geom2d_TrimmedCurve,
    )
    from OCP.Geom2dAdaptor import Geom2dAdaptor_Curve
    from OCP.GeomAbs import GeomAbs_OffsetCurve, GeomAbs_SurfaceOfExtrusion
    from OCP.GeomAdaptor import GeomAdaptor_Curve
    from OCP.gp import gp_Ax2, gp_Ax2d, gp_Dir, gp_Dir2d, gp_Pnt, gp_Pnt2d, gp_Vec, gp_Vec2d

    try:
        from OCP.TColgp import TColgp_Array1OfPnt as Points, TColgp_Array1OfPnt2d as Points2d
        from OCP.TColStd import TColStd_Array1OfInteger as Integers, TColStd_Array1OfReal as Reals
    except ImportError:  # pragma: no cover - OCP 8 moved collection aliases.
        from OCP.collections import (
            Array1_double as Reals,
            Array1_gp_Pnt as Points,
            Array1_gp_Pnt2d as Points2d,
            Array1_int as Integers,
        )

    from test_cad_watertight import (
        distance_to_mesh,
        distance_to_solid,
        edge_points,
        surface_points,
        unmatched_edges,
    )


def _points3(coords):
    arr = Points(1, len(coords))
    for i, c in enumerate(coords, 1):
        arr.SetValue(i, gp_Pnt(*c))
    return arr


def _points2(coords):
    arr = Points2d(1, len(coords))
    for i, c in enumerate(coords, 1):
        arr.SetValue(i, gp_Pnt2d(*c))
    return arr


def _reals(values):
    arr = Reals(1, len(values))
    for i, v in enumerate(values, 1):
        arr.SetValue(i, v)
    return arr


def _ints(values):
    arr = Integers(1, len(values))
    for i, v in enumerate(values, 1):
        arr.SetValue(i, v)
    return arr


def _sample_d1_d2(adaptor, dim, t0=None, t1=None, n=64):
    """Independent OCP D1/D2 test oracle over [t0, t1] (never used as a certificate)."""
    if t0 is None:
        t0 = adaptor.FirstParameter()
    if t1 is None:
        t1 = adaptor.LastParameter()
    max_d1 = max_d2 = 0.0
    for i in range(n + 1):
        t = t0 + (t1 - t0) * i / n
        if dim == 3:
            p, v1, v2 = gp_Pnt(), gp_Vec(), gp_Vec()
        else:
            p, v1, v2 = gp_Pnt2d(), gp_Vec2d(), gp_Vec2d()
        adaptor.D2(t, p, v1, v2)
        max_d1 = max(max_d1, v1.Magnitude())
        max_d2 = max(max_d2, v2.Magnitude())
    return max_d1, max_d2


@unittest.skipIf(cq is None, "needs CadQuery")
class OffsetCurveBoundsTest(unittest.TestCase):
    def test_bspline_periodic_and_rational_offsets_cover_d1_d2(self):
        pts3 = [(0, 0, 0), (2, 0.5, 0.2), (4, 2.0, 0.4), (6, 1.2, 0.1), (8, 3.0, 0.6), (10, 2.5, 0.8)]
        spline3 = Geom_BSplineCurve(_points3(pts3), _reals([0.0, 1.0, 2.0, 3.0]), _ints([4, 1, 1, 4]), 3)
        trimmed3 = Geom_TrimmedCurve(spline3, 0.25, 2.75)
        for basis in (spline3, trimmed3):
            for direction in (gp_Dir(0, 0, 1), gp_Dir(0, 1, 1)):
                for offset in (2.0, -2.0):
                    ad = GeomAdaptor_Curve(Geom_OffsetCurve(basis, offset, direction))
                    speed, accel = cad._curve_bounds(ad, 3)
                    d1, d2 = _sample_d1_d2(ad, 3)
                    self.assertTrue(math.isfinite(speed) and speed >= 0)
                    self.assertTrue(math.isfinite(accel) and accel >= 0)
                    self.assertGreaterEqual(speed, d1 - 1e-9)
                    self.assertGreaterEqual(accel, d2 - 1e-9)
                    bounds = offset_curve_bounds(ad, 3)
                    u0, u1 = ad.FirstParameter() + 0.2, ad.LastParameter() - 0.2
                    loc_speed, loc_accel = bounds.local(u0, u1)
                    ld1, ld2 = _sample_d1_d2(ad, 3, u0, u1)
                    self.assertGreaterEqual(loc_speed, ld1 - 1e-9)
                    self.assertGreaterEqual(loc_accel, ld2 - 1e-9)
                    self.assertLessEqual(loc_speed, bounds.speed + 1e-12)
                    self.assertLessEqual(loc_accel, bounds.accel + 1e-12)

        pts2 = [(0, 0), (3, 1), (6, 4), (4, 8), (0, 9), (-4, 6)]
        spline2 = Geom2d_BSplineCurve(_points2(pts2), _reals([0.0, 1.0, 2.0, 3.0]), _ints([4, 1, 1, 4]), 3)
        trimmed2 = Geom2d_TrimmedCurve(spline2, 0.2, 2.8)
        for basis in (spline2, trimmed2):
            for offset in (2.0, -2.0):
                ad = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(basis, offset))
                speed, accel = cad._curve_bounds(ad, 2)
                d1, d2 = _sample_d1_d2(ad, 2)
                self.assertGreaterEqual(speed, d1 - 1e-9)
                self.assertGreaterEqual(accel, d2 - 1e-9)

        # Periodic closed B-spline (including a range crossing the seam).
        loop_pts = [(0.0, 0.0), (15.0, 3.0), (30.0, 0.0), (30.0, 20.0), (15.0, 17.0), (0.0, 20.0)]
        loop_edge = cq.Workplane("XY").spline(loop_pts, periodic=True).val()
        from OCP.BRepAdaptor import BRepAdaptor_Curve

        periodic_spline = BRepAdaptor_Curve(loop_edge.wrapped).BSpline()
        period = periodic_spline.Period()
        oc_periodic = Geom_OffsetCurve(periodic_spline, 2.0, gp_Dir(0, 0, 1))
        ad_seam = GeomAdaptor_Curve(oc_periodic, period - 5.0, period + 5.0)
        speed, accel = cad._curve_bounds(ad_seam, 3)
        d1, d2 = _sample_d1_d2(ad_seam, 3)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        if accel is not None:
            self.assertGreaterEqual(accel, d2 - 1e-9)

        # Rational quadratic Bezier quarter-circle (weights != 1).
        q_poles = _points3([(1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)])
        q_weights = _reals([1.0, math.sqrt(0.5), 1.0])
        rat_bez = Geom_BezierCurve(q_poles, q_weights)
        for offset in (0.5, -0.5):
            ad = GeomAdaptor_Curve(Geom_OffsetCurve(rat_bez, offset, gp_Dir(0, 0, 1)))
            speed, accel = cad._curve_bounds(ad, 3)
            d1, d2 = _sample_d1_d2(ad, 3)
            self.assertGreaterEqual(speed, d1 - 1e-9)
            self.assertGreaterEqual(accel, d2 - 1e-9)

    def test_analytic_and_zero_offset_bounds(self):
        line3 = Geom_Line(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0))
        ad_line = GeomAdaptor_Curve(Geom_OffsetCurve(line3, 1.5, gp_Dir(0, 0, 1)), 0.0, 5.0)
        self.assertEqual(cad._curve_bounds(ad_line, 3), (1.0, 0.0))

        line2 = Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(1, 0))
        ad_line2 = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(line2, -1.5), 0.0, 5.0)
        self.assertEqual(cad._curve_bounds(ad_line2, 2), (1.0, 0.0))

        circle3 = Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0)
        for offset in (2.0, -2.0, -5.0):
            ad = GeomAdaptor_Curve(Geom_OffsetCurve(circle3, offset, gp_Dir(0, 0, 1)))
            speed, accel = cad._curve_bounds(ad, 3)
            self.assertAlmostEqual(speed, abs(5.0 + offset), places=9)
            self.assertAlmostEqual(accel, abs(5.0 + offset), places=9)

        circle2 = Geom2d_Circle(gp_Ax2d(gp_Pnt2d(0, 0), gp_Dir2d(1, 0)), 5.0)
        ad_c2 = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(circle2, -2.0))
        speed, accel = cad._curve_bounds(ad_c2, 2)
        self.assertAlmostEqual(speed, 3.0, places=9)
        self.assertAlmostEqual(accel, 3.0, places=9)

        ad_tilted = GeomAdaptor_Curve(Geom_OffsetCurve(circle3, 1.5, gp_Dir(0, 1, 1)))
        speed, accel = cad._curve_bounds(ad_tilted, 3)
        d1, d2 = _sample_d1_d2(ad_tilted, 3)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        self.assertGreaterEqual(accel, d2 - 1e-9)

        ellipse3 = Geom_Ellipse(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 6.0, 3.0)
        ad_el3 = GeomAdaptor_Curve(Geom_OffsetCurve(ellipse3, 1.0, gp_Dir(0, 1, 2)))
        speed, accel = cad._curve_bounds(ad_el3, 3)
        d1, d2 = _sample_d1_d2(ad_el3, 3)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        self.assertGreaterEqual(accel, d2 - 1e-9)

        ellipse2 = Geom2d_Ellipse(gp_Ax2d(gp_Pnt2d(0, 0), gp_Dir2d(1, 0)), 6.0, 3.0)
        ad_el2 = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(ellipse2, -1.0))
        speed, accel = cad._curve_bounds(ad_el2, 2)
        d1, d2 = _sample_d1_d2(ad_el2, 2)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        self.assertGreaterEqual(accel, d2 - 1e-9)

        # Zero offset on a C0 degree-1 B-spline returns (speed, None).
        c0_poly = Geom_BSplineCurve(
            _points3([(0, 0, 0), (1, 2, 0), (2, 0, 0)]),
            _reals([0.0, 0.5, 1.0]),
            _ints([2, 1, 2]),
            1,
        )
        ad_zero = GeomAdaptor_Curve(Geom_OffsetCurve(c0_poly, 0.0, gp_Dir(0, 0, 1), True))
        speed, accel = cad._curve_bounds(ad_zero, 3)
        self.assertTrue(math.isfinite(speed) and speed > 0)
        self.assertIsNone(accel)

    def test_c1_basis_spline_returns_lipschitz_offset_bound(self):
        # Degree-3 spline with interior knot multiplicity 2 (C1 basis -> C0 offset).
        pts = [(0, 0, 0), (2, 3, 0), (5, 4, 0), (7, 1, 0), (10, 0, 0), (13, 2, 0)]
        spline = Geom_BSplineCurve(_points3(pts), _reals([0.0, 0.5, 1.0]), _ints([4, 2, 4]), 3)
        ad = GeomAdaptor_Curve(Geom_OffsetCurve(spline, 1.0, gp_Dir(0, 0, 1)))
        speed, accel = cad._curve_bounds(ad, 3)
        self.assertTrue(math.isfinite(speed) and speed > 0)
        self.assertIsNone(accel)
        # Lipschitz check across the C0 offset knot at t = 0.5.
        for t0, t1 in ((0.4, 0.6), (0.49, 0.51), (0.0, 1.0)):
            dist = ad.Value(t0).Distance(ad.Value(t1))
            self.assertLessEqual(dist, speed * (t1 - t0) + 1e-9)
        bounds = offset_curve_bounds(ad, 3)
        loc_speed, loc_accel = bounds.local(0.1, 0.4)
        self.assertIsNotNone(loc_accel)
        self.assertLessEqual(loc_speed, bounds.speed + 1e-12)

    def test_c0_knot_at_endpoint_is_refused(self):
        # C0 knot (mult == deg) sits at a trim endpoint; both sides must be refused.
        sp = Geom2d_BSplineCurve(
            _points2([(0, 0), (1, 0), (1, 1)]),
            _reals([0.0, 0.5, 1.0]),
            _ints([2, 1, 2]),
            1,
        )
        oc = Geom2d_OffsetCurve(sp, 1.0, True)
        for t0, t1 in ((0.0, 0.5), (0.5, 1.0)):
            ad = Geom2dAdaptor_Curve(oc, t0, t1)
            with self.assertRaisesRegex(ValueError, r"GeomAbs_OffsetCurve.*C0"):
                cad._curve_bounds(ad, 2)

    def test_periodic_quadratic_seam_is_classified_as_c0_offset(self):
        tau = 2.0 * math.pi
        poles = [(5.0 * math.cos(i * tau / 6.0), 5.0 * math.sin(i * tau / 6.0), 0.0) for i in range(6)]
        spline = Geom_BSplineCurve(
            _points3(poles),
            _reals([float(i) for i in range(7)]),
            _ints([1] * 7),
            2,
            True,
        )
        oc = Geom_OffsetCurve(spline, 1.0, gp_Dir(0, 0, 1))
        ad = GeomAdaptor_Curve(oc)
        bounds = offset_curve_bounds(ad, 3)
        self.assertIsNone(bounds.accel)
        self.assertIsNone(bounds.local(-0.001, 0.001)[1])
        self.assertIsNotNone(bounds.local(0.1, 0.9)[1])

        uv = ((-0.001, 0.0), (0.001, 0.0), (0.0, 1.0))
        local = _OffsetExtrusionBounds(bounds, -1.0, 1.0).local(-0.001, 0.001, 0.0, 1.0)
        err = cad._interpolation_error(uv, local)
        p_lo = ad.Value(-0.001).Coord()
        p_mid = ad.Value(0.0).Coord()
        p_hi = ad.Value(0.001).Coord()
        linear_mid = tuple(0.5 * (a + b) for a, b in zip(p_lo, p_hi))
        self.assertGreater(err, math.dist(p_mid, linear_mid))

    def test_nearly_axial_circle_offset_does_not_underestimate(self):
        circle = Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0)
        ad = GeomAdaptor_Curve(Geom_OffsetCurve(circle, -5.0, gp_Dir(1e-6, 0.0, 1.0)))
        speed, accel = cad._curve_bounds(ad, 3)
        d1, d2 = _sample_d1_d2(ad, 3)
        self.assertGreater(d1, 1e-6)
        self.assertGreaterEqual(speed, d1)
        self.assertGreaterEqual(accel, d2)

    def test_periodic_cubic_spline_interval_ending_on_knots_across_seam(self):
        tau = 2.0 * math.pi
        poles = [(5.0 * math.cos(i * tau / 6.0), 5.0 * math.sin(i * tau / 6.0), 0.0) for i in range(6)]
        spline = Geom_BSplineCurve(
            _points3(poles),
            _reals([float(i) for i in range(7)]),
            _ints([1] * 7),
            3,
            True,
        )
        oc = Geom_OffsetCurve(spline, 1.0, gp_Dir(0, 0, 1))
        for t0, t1 in ((5.0, 7.0), (5.1, 7.1)):
            ad = GeomAdaptor_Curve(oc, t0, t1)
            speed, accel = cad._curve_bounds(ad, 3)
            d1, d2 = _sample_d1_d2(ad, 3)
            self.assertTrue(math.isfinite(speed) and speed > 0)
            self.assertGreaterEqual(speed, d1 - 1e-9)
            self.assertGreaterEqual(accel, d2 - 1e-9)

        poles2 = [(5.0 * math.cos(i * tau / 6.0), 5.0 * math.sin(i * tau / 6.0)) for i in range(6)]
        spline2 = Geom2d_BSplineCurve(
            _points2(poles2),
            _reals([float(i) for i in range(7)]),
            _ints([1] * 7),
            3,
            True,
        )
        oc2 = Geom2d_OffsetCurve(spline2, 1.0)
        ad2 = Geom2dAdaptor_Curve(oc2, 5.0, 7.0)
        speed, accel = cad._curve_bounds(ad2, 2)
        d1, d2 = _sample_d1_d2(ad2, 2)
        self.assertTrue(math.isfinite(speed) and speed > 0)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        self.assertGreaterEqual(accel, d2 - 1e-9)
        reach = cad._trim_reach(ad2)
        a, b = ad2.Value(5.0).Coord(), ad2.Value(7.0).Coord()
        bound = reach(5.0, 7.0, a, b, (0.0, 0.0))
        for i in range(1, 32):
            p = ad2.Value(5.0 + 2.0 * i / 32).Coord()
            self.assertLessEqual(cad._segment_distance(p, a, b), bound + 1e-9)

    def test_short_parameter_spans_and_nearby_kinks_are_not_dropped(self):
        # Finding 1: short positive-width span [1e-8, 1e-8 + 9e-13] carries 0.0145 mm
        # of geometry and crosses the C0 offset kink at 1e-8; neither may be discarded.
        sp1 = Geom2d_BSplineCurve(
            _points2([(0.0, 0.0), (1.0, 0.0), (3.0, 0.0), (3.0, 2000.0)]),
            _reals([0.0, 1e-8, 2e-8]),
            _ints([3, 1, 3]),
            2,
        )
        oc1 = Geom2d_OffsetCurve(sp1, 1.0)
        end = 1e-8 + 9e-13
        ad1 = Geom2dAdaptor_Curve(oc1, 0.0, end)
        speed, accel = cad._curve_bounds(ad1, 2)
        self.assertTrue(math.isfinite(speed) and speed > 0)
        self.assertIsNone(accel)
        reach = cad._trim_reach(ad1)
        # The chord's ends from the curve itself: at its last parameter, 9e-13 past the knot, the adaptor of OCP 8
        # gives the basis point there moved along the normal of the span before the knot, which puts the kink on
        # the chord and leaves nothing to bound. Whatever the adaptor gives, `reach` counts the gap to it.
        a, b = oc1.Value(0.0).Coord(), oc1.Value(end).Coord()
        bound = reach(0.0, end, a, b, (0.0, 0.0))
        actual = cad._segment_distance(oc1.Value(1e-8).Coord(), a, b)
        self.assertGreater(actual, 0.01)
        self.assertGreaterEqual(bound, actual)

        # Finding 2: local() crossing a C0 offset kink by 9e-13 on each side must still
        # return a Lipschitz bound that exceeds the actual midpoint error.
        sp2 = Geom_BSplineCurve(
            _points3([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (3.0, 0.0, 0.0), (3.0, 100.0, 0.0)]),
            _reals([0.0, 1e-8, 2e-8]),
            _ints([3, 1, 3]),
            2,
        )
        oc2 = Geom_OffsetCurve(sp2, 1.0, gp_Dir(0, 0, 1))
        ad2 = GeomAdaptor_Curve(oc2)
        bounds = offset_curve_bounds(ad2, 3)
        u0, u1 = 1e-8 - 9e-13, 1e-8 + 9e-13
        self.assertIsNone(bounds.local(u0, u1)[1])
        uv = ((u0, 0.0), (u1, 0.0), (1e-8, 1.0))
        local = _OffsetExtrusionBounds(bounds, -1.0, 1.0).local(u0, u1, 0.0, 1.0)
        err = cad._interpolation_error(uv, local)
        p0, pm, p1 = ad2.Value(u0).Coord(), ad2.Value(1e-8).Coord(), ad2.Value(u1).Coord()
        linear_mid = tuple(0.5 * (x + y) for x, y in zip(p0, p1))
        actual_mid = math.dist(pm, linear_mid)
        self.assertGreater(actual_mid, 0.004)
        self.assertGreaterEqual(err, actual_mid)

    def test_narrow_span_translated_curvature_and_out_of_domain_basis_refusal(self):
        # High-offset narrow span: exact rational subdivision must preserve curvature
        # instead of cancelling against the large Y coordinate (1000.0).
        sp = Geom2d_BSplineCurve(
            _points2([(0.0, 1000.0), (1e-6, 1000.0), (2e-6, 1100.0)]),
            _reals([0.0, 1.0]),
            _ints([3, 3]),
            2,
        )
        oc = Geom2d_OffsetCurve(sp, 1.0)
        ad = Geom2dAdaptor_Curve(oc)
        reach = cad._trim_reach(ad)
        a, b = ad.Value(0.0).Coord(), ad.Value(1e-8).Coord()
        bound = reach(0.0, 1e-8, a, b, (0.0, 0.0))
        actual_mid = cad._segment_distance(ad.Value(0.5e-8).Coord(), a, b)
        self.assertGreater(actual_mid, 0.07)
        self.assertGreaterEqual(bound, actual_mid)

        # Adaptor domains extending outside a non-periodic Bezier or B-spline basis
        # domain must be refused rather than silently clamped.
        bez = Geom2d_BezierCurve(_points2([(0.0, 0.0), (1.0, 0.0), (2.0, 1.0)]))
        ad_ext_bez = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(bez, 1.0), 0.0, 2.0)
        with self.assertRaisesRegex(ValueError, r"GeomAbs_OffsetCurve.*outside basis"):
            cad._curve_bounds(ad_ext_bez, 2)
        ad_ext_bez_zero = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(bez, 0.0), 0.0, 2.0)
        with self.assertRaisesRegex(ValueError, r"GeomAbs_OffsetCurve.*outside basis"):
            cad._curve_bounds(ad_ext_bez_zero, 2)
        ad_ext_bs = Geom2dAdaptor_Curve(oc, 0.0, 2.0)
        with self.assertRaisesRegex(ValueError, r"GeomAbs_OffsetCurve.*outside basis"):
            cad._curve_bounds(ad_ext_bs, 2)

    def test_multispan_bspline_translation_invariance_trim_and_extrusion(self):
        # Multi-span quadratic B-spline translated by +1000 in Y: exact Boehm knot
        # insertion must preserve the first span's Y curvature (no float cancellation).
        raw2 = [(0.0, 0.0), (1e-14, 0.0), (1.00000001e-6, 1e-6), (1.0, 1.0)]
        shifted2 = [(x, y + 1000.0) for x, y in raw2]
        knots = _reals([0.0, 1e-8, 1.0])
        mults = _ints([3, 1, 3])
        end = 9e-9

        # 2D trim reach on both original and +1000 Y-translated multi-span splines.
        reaches = []
        for pts in (raw2, shifted2):
            sp = Geom2d_BSplineCurve(_points2(pts), knots, mults, 2)
            ad = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(sp, 1.0), 0.0, end)
            reach = cad._trim_reach(ad)
            a, b = ad.Value(0.0).Coord(), ad.Value(end).Coord()
            bound = reach(0.0, end, a, b, (0.0, 0.0))
            actual = max(cad._segment_distance(ad.Value(end * i / 64).Coord(), a, b) for i in range(65))
            self.assertGreater(actual, 0.06)
            self.assertGreaterEqual(bound, actual)
            reaches.append(bound)
        self.assertAlmostEqual(reaches[0], reaches[1], delta=1e-9)

        # 3D extrusion interpolation bound on both original and +1000 Y-translated splines.
        raw3 = [(x, y, 0.0) for x, y in raw2]
        shifted3 = [(x, y, 0.0) for x, y in shifted2]
        interp_bounds = []
        for pts in (raw3, shifted3):
            sp3 = Geom_BSplineCurve(_points3(pts), knots, mults, 2)
            ad3 = GeomAdaptor_Curve(Geom_OffsetCurve(sp3, 1.0, gp_Dir(0, 0, 1)), 0.0, end)
            eb = _OffsetExtrusionBounds(offset_curve_bounds(ad3, 3), -1.0, 1.0)
            uv = ((0.0, 0.0), (end, 0.0), (0.5 * end, 1.0))
            err = cad._interpolation_error(uv, eb.local(0.0, end, 0.0, 1.0))
            p0 = ad3.Value(0.0).Coord()
            p1 = ad3.Value(end).Coord()
            pm = ad3.Value(0.5 * end).Coord()
            lin_mid = tuple(0.5 * (u + v) for u, v in zip(p0, p1))
            actual_3d = math.dist(pm, lin_mid)
            self.assertGreater(actual_3d, 0.08)
            self.assertGreaterEqual(err, actual_3d)
            interp_bounds.append(err)
        self.assertAlmostEqual(interp_bounds[0], interp_bounds[1], delta=1e-9)

    def test_large_multispan_bspline_bounds_and_trim_reach(self):
        # 250-span cubic B-spline verifies O(M * p^2) exact local Boehm extraction
        # and O(log M) arc clipping stay accurate across many spans.
        spans = 250
        pts = [(float(i), 2.0 * math.sin(i * 0.25), 0.0) for i in range(spans + 3)]
        knots = [float(i) for i in range(spans + 1)]
        mults = [4] + [1] * (spans - 1) + [4]
        sp3 = Geom_BSplineCurve(_points3(pts), _reals(knots), _ints(mults), 3)
        ad3 = GeomAdaptor_Curve(Geom_OffsetCurve(sp3, 0.5, gp_Dir(0, 0, 1)))
        speed, accel = cad._curve_bounds(ad3, 3)
        d1, d2 = _sample_d1_d2(ad3, 3, n=128)
        self.assertGreaterEqual(speed, d1 - 1e-9)
        self.assertGreaterEqual(accel, d2 - 1e-9)

        pts2 = [(x, y) for x, y, _ in pts]
        sp2 = Geom2d_BSplineCurve(_points2(pts2), _reals(knots), _ints(mults), 3)
        ad2 = Geom2dAdaptor_Curve(Geom2d_OffsetCurve(sp2, 0.5))
        reach = cad._trim_reach(ad2)
        for i in (0, 125, spans - 1):
            t0, t1 = float(i), float(i + 1)
            a, b = ad2.Value(t0).Coord(), ad2.Value(t1).Coord()
            bound = reach(t0, t1, a, b, (0.0, 0.0))
            actual = max(cad._segment_distance(ad2.Value(t0 + k / 16.0).Coord(), a, b) for k in range(17))
            self.assertGreaterEqual(bound, actual - 1e-9)

    def test_refusals_name_curve_type_and_cause(self):
        def expect_refusal(oc, pattern, first=None, last=None):
            ad = GeomAdaptor_Curve(oc) if first is None else GeomAdaptor_Curve(oc, first, last)
            with self.assertRaisesRegex(ValueError, pattern):
                cad._curve_bounds(ad, 3)

        # Zero-speed cubic Bezier (P0 == P1).
        zero_bez = Geom_BezierCurve(_points3([(0, 0, 0), (0, 0, 0), (3, 2, 0), (5, 0, 0)]))
        expect_refusal(Geom_OffsetCurve(zero_bez, 1.0, gp_Dir(0, 0, 1)), r"GeomAbs_OffsetCurve")

        # 3D line parallel to offset direction.
        line_z = Geom_Line(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))
        expect_refusal(
            Geom_OffsetCurve(line_z, 1.0, gp_Dir(0, 0, 1)),
            r"GeomAbs_OffsetCurve.*parallel",
            0.0,
            5.0,
        )

        # Full circle with V in the circle plane.
        circle = Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0)
        expect_refusal(Geom_OffsetCurve(circle, 1.0, gp_Dir(1, 0, 0)), r"GeomAbs_OffsetCurve.*parallel")

        # C0 B-spline (mult == deg) with nonzero offset.
        pts = [(0, 0, 0), (1, 2, 0), (2, 3, 0), (3, 1, 0), (4, 3, 0), (5, 2, 0), (6, 0, 0)]
        c0_spline = Geom_BSplineCurve(_points3(pts), _reals([0.0, 0.5, 1.0]), _ints([4, 3, 4]), 3)
        expect_refusal(
            Geom_OffsetCurve(c0_spline, 1.0, gp_Dir(0, 0, 1), True),
            r"GeomAbs_OffsetCurve.*C0",
        )

        # Unsupported basis curve (parabola).
        parabola = Geom_Parabola(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2.0)
        expect_refusal(
            Geom_OffsetCurve(parabola, 1.0, gp_Dir(0, 0, 1)),
            r"GeomAbs_OffsetCurve.*unsupported",
            -1.0,
            1.0,
        )


@unittest.skipIf(cq is None, "needs CadQuery")
class OffsetCurveExportTest(unittest.TestCase):
    """End-to-end export_surface_mesh coverage for offset-curve geometry (#666)."""

    def _assert_has_offset_geometry(self, solid, require_trim=True):
        saw_extrusion_offset = False
        saw_trim_offset = False
        for face in solid.Faces():
            adaptor = BRepAdaptor_Surface(face.wrapped)
            if adaptor.GetType() == GeomAbs_SurfaceOfExtrusion:
                if adaptor.BasisCurve().GetType() == GeomAbs_OffsetCurve:
                    saw_extrusion_offset = True
            for wire in face.Wires():
                explorer = BRepTools_WireExplorer(wire.wrapped, face.wrapped)
                while explorer.More():
                    if BRepAdaptor_Curve2d(explorer.Current(), face.wrapped).GetType() == GeomAbs_OffsetCurve:
                        saw_trim_offset = True
                    explorer.Next()
        self.assertTrue(saw_extrusion_offset, "expected EXTRUSION face with GeomAbs_OffsetCurve basis")
        if require_trim:
            self.assertTrue(saw_trim_offset, "expected face trim with GeomAbs_OffsetCurve pcurve")

    def _assert_certified_watertight(self, solid, max_error_mm=0.01):
        mesh = export_surface_mesh(solid, max_error_mm=max_error_mm)
        self.assertLessEqual(mesh.surface_error_mm, max_error_mm)
        face_bounds = mesh.source["face_bounds"]
        self.assertEqual(sum(f["facets"] for f in face_bounds), len(mesh.triangles))
        fixed = mesh.source["cad_topology_error_mm"] + mesh.source["numerical_guard_mm"]
        for face in face_bounds:
            bound = face["interpolation_error_mm"] + face["trim_error_mm"] + face["edge_weld_mm"] + fixed
            self.assertLessEqual(bound, mesh.surface_error_mm + 1e-12)
        self.assertEqual(unmatched_edges(mesh.triangles), [])
        tol = mesh.surface_error_mm + 1e-6
        self.assertLessEqual(distance_to_mesh(surface_points(solid, n=6), mesh.triangles, 0.05), tol)
        self.assertLessEqual(distance_to_mesh(edge_points(solid, n=12), mesh.triangles, 0.05), tol)
        self.assertLessEqual(distance_to_solid(solid, mesh.triangles, count=60), tol)
        return mesh

    def test_offset2d_spline_pocket_boss_periodic_and_tilted(self):
        pts = [(15.0, 15.0), (30.0, 18.0), (45.0, 15.0), (45.0, 35.0), (30.0, 32.0), (15.0, 35.0)]
        pocket = (
            cq.Workplane("XY")
            .box(60.0, 50.0, 15.0, centered=(False, False, False))
            .cut(cq.Workplane("XY").workplane(offset=15.0).spline(pts).close().offset2D(2.0, kind="arc").extrude(-5.0))
            .val()
        )
        boss = (
            cq.Workplane("XY")
            .box(60.0, 50.0, 10.0, centered=(False, False, False))
            .union(
                cq.Workplane("XY").workplane(offset=10.0).spline(pts).close().offset2D(-1.5, kind="arc").extrude(5.0)
            )
            .val()
        )
        periodic_pocket = (
            cq.Workplane("XY")
            .box(60.0, 50.0, 15.0, centered=(False, False, False))
            .cut(
                cq.Workplane("XY")
                .workplane(offset=15.0)
                .spline(pts, periodic=True)
                .offset2D(2.0, kind="arc")
                .extrude(-5.0)
            )
            .val()
        )
        wp_tilted = cq.Workplane(cq.Plane(origin=(120.0, -40.0, 13.0), normal=(1.0, 2.0, 3.0)))
        tilted_pocket = (
            wp_tilted.box(60.0, 50.0, 15.0, centered=(False, False, False))
            .cut(wp_tilted.workplane(offset=15.0).spline(pts).close().offset2D(2.0, kind="arc").extrude(-5.0))
            .val()
        )

        for label, solid in (
            ("pocket", pocket),
            ("boss", boss),
            ("periodic_pocket", periodic_pocket),
            ("tilted_pocket", tilted_pocket),
        ):
            with self.subTest(solid=label):
                self._assert_has_offset_geometry(solid)
                self._assert_certified_watertight(solid)

    def test_export_surface_mesh_refuses_degenerate_offset_face_with_clear_message(self):
        circle = Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5.0)
        offset = Geom_OffsetCurve(circle, 1.0, gp_Dir(1, 0, 0))
        edge = BRepBuilderAPI_MakeEdge(offset, 0.2, 2.5).Edge()
        shape = cq.Shape.cast(BRepPrimAPI_MakePrism(edge, gp_Vec(0, 0, 5.0)).Shape())
        with self.assertRaisesRegex(ValueError, r"face \d+ \(EXTRUSION, .*GeomAbs_OffsetCurve.*parallel"):
            cad.export_curved_solid(shape, max_error_mm=0.01, max_facets=None, source={}, cancel=None)


if __name__ == "__main__":
    unittest.main()
