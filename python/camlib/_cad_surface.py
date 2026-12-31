"""CAD-kernel triangulation with independently bounded parametric interpolation.

The CAD kernel supplies valid trimmed-face topology. Requested mesher deflection
is only a seed: surface Hessians and trimming-curve derivative bounds determine
acceptance. No sampled distance is used as an error certificate.

The interpolation bound is the classical one from bounds on derivatives: a
triangle's linear interpolant of a surface differs from it by at most a
second-derivative bound times the squared parameter extents. See D. Filip,
R. Magedson and R. Markot, "Surface algorithms using bounds on derivatives",
Computer Aided Geometric Design 3 (1986) 295-311. B-spline and Bezier faces
get those derivative bounds from the control nets of their Bezier patches'
hodographs (G. Farin, "Curves and Surfaces for CAGD", 5th ed., sections 5.3
and 14.4: a Bezier curve or patch, and each of its derivatives, lies in the
convex hull of its control net), and trimming curves are bounded against
their chords by the same hull property.
"""

from array import array
from collections import Counter
from fractions import Fraction
import math
import time
from types import SimpleNamespace

_OCP_HOT = None


def _ocp_hot():
    """Lazily cache OCP symbols used on per-face/per-edge hot paths without top-level OCP imports."""
    global _OCP_HOT
    if _OCP_HOT is None:
        from OCP.BRep import BRep_Tool
        from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
        from OCP.BRepTools import BRepTools_WireExplorer
        from OCP.GeomAbs import (
            GeomAbs_BezierCurve,
            GeomAbs_BezierSurface,
            GeomAbs_BSplineCurve,
            GeomAbs_BSplineSurface,
            GeomAbs_Circle,
            GeomAbs_Cone,
            GeomAbs_Cylinder,
            GeomAbs_Ellipse,
            GeomAbs_Hyperbola,
            GeomAbs_Line,
            GeomAbs_OffsetCurve,
            GeomAbs_OffsetSurface,
            GeomAbs_Parabola,
            GeomAbs_Plane,
            GeomAbs_Sphere,
            GeomAbs_SurfaceOfExtrusion,
            GeomAbs_SurfaceOfRevolution,
            GeomAbs_Torus,
        )
        from OCP.TopAbs import TopAbs_EDGE, TopAbs_FORWARD, TopAbs_REVERSED, TopAbs_WIRE
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS

        _OCP_HOT = SimpleNamespace(
            BRep_Tool=BRep_Tool,
            BRepAdaptor_Curve2d=BRepAdaptor_Curve2d,
            BRepAdaptor_Surface=BRepAdaptor_Surface,
            BRepTools_WireExplorer=BRepTools_WireExplorer,
            GeomAbs_BezierCurve=GeomAbs_BezierCurve,
            GeomAbs_BezierSurface=GeomAbs_BezierSurface,
            GeomAbs_BSplineCurve=GeomAbs_BSplineCurve,
            GeomAbs_BSplineSurface=GeomAbs_BSplineSurface,
            GeomAbs_Circle=GeomAbs_Circle,
            GeomAbs_Cone=GeomAbs_Cone,
            GeomAbs_Cylinder=GeomAbs_Cylinder,
            GeomAbs_Ellipse=GeomAbs_Ellipse,
            GeomAbs_Hyperbola=GeomAbs_Hyperbola,
            GeomAbs_Line=GeomAbs_Line,
            GeomAbs_OffsetCurve=GeomAbs_OffsetCurve,
            GeomAbs_OffsetSurface=GeomAbs_OffsetSurface,
            GeomAbs_Parabola=GeomAbs_Parabola,
            GeomAbs_Plane=GeomAbs_Plane,
            GeomAbs_Sphere=GeomAbs_Sphere,
            GeomAbs_SurfaceOfExtrusion=GeomAbs_SurfaceOfExtrusion,
            GeomAbs_SurfaceOfRevolution=GeomAbs_SurfaceOfRevolution,
            GeomAbs_Torus=GeomAbs_Torus,
            TopAbs_EDGE=TopAbs_EDGE,
            TopAbs_FORWARD=TopAbs_FORWARD,
            TopAbs_REVERSED=TopAbs_REVERSED,
            TopAbs_WIRE=TopAbs_WIRE,
            TopExp_Explorer=TopExp_Explorer,
            TopLoc_Location=TopLoc_Location,
            TopoDS=TopoDS,
        )
    return _OCP_HOT


def _face_wires(face_shape):
    """Unique TopoDS_Wire subshapes of one face without CadQuery's IndexedMap list wrapper."""
    ocp = _ocp_hot()
    wires = []
    explorer = ocp.TopExp_Explorer(face_shape, ocp.TopAbs_WIRE)
    while explorer.More():
        wire = ocp.TopoDS.Wire(explorer.Current())
        explorer.Next()
        if not any(wire.IsSame(seen) for seen in wires):
            wires.append(wire)
    return wires


def _norm(values):
    return math.sqrt(sum(x * x for x in values))


def _bezier_bounds(curve, span=1.0):
    """Convex-hull bounds for rational Bezier first/second derivatives."""
    points = [tuple(curve.Pole(i).Coord()) for i in range(1, curve.NbPoles() + 1)]
    weights = [curve.Weight(i) for i in range(1, curve.NbPoles() + 1)]
    if not points or min(weights) <= 0 or not math.isfinite(span) or span <= 0:
        raise ValueError('invalid bounded Bezier curve')
    anchor = points[0]
    radius = max(_norm(tuple(a - b for a, b in zip(p, anchor))) for p in points)
    numerator = [tuple(w * (a - b) for a, b in zip(p, anchor)) for p, w in zip(points, weights)]

    def derivative(poles):
        degree = len(poles) - 1
        return [tuple(degree * (b - a) / span for a, b in zip(p, q)) for p, q in zip(poles, poles[1:])]

    n1 = derivative(numerator)
    n2 = derivative(n1)
    w1 = derivative([(w,) for w in weights])
    w2 = derivative(w1)
    n1max = max(map(_norm, n1), default=0.0)
    n2max = max(map(_norm, n2), default=0.0)
    w1max = max(map(_norm, w1), default=0.0)
    w2max = max(map(_norm, w2), default=0.0)
    speed = (n1max + w1max * radius) / min(weights)
    accel = (n2max + w2max * radius + 2 * w1max * speed) / min(weights)
    return speed, accel


def _curve_bounds(adaptor, dimension):
    """Global derivative bounds over the represented analytic/Bezier spans."""
    ocp = _ocp_hot()

    kind = adaptor.GetType()
    if kind == ocp.GeomAbs_Line:
        return 1.0, 0.0
    if kind == ocp.GeomAbs_Circle:
        r = adaptor.Circle().Radius()
        return r, r
    if kind == ocp.GeomAbs_Ellipse:
        r = adaptor.Ellipse().MajorRadius()
        return r, r
    if kind in (ocp.GeomAbs_Hyperbola, ocp.GeomAbs_Parabola):
        # What a plane makes of a cone. Both grow with the parameter's size.
        far = max(abs(adaptor.FirstParameter()), abs(adaptor.LastParameter()))
        if kind == ocp.GeomAbs_Parabola:  # (t^2 / 4f, t)
            focal = adaptor.Parabola().Focal()
            bounds = math.hypot(far / (2 * focal), 1), 1 / (2 * focal)
        else:  # (a cosh t, b sinh t)
            a, b = adaptor.Hyperbola().MajorRadius(), adaptor.Hyperbola().MinorRadius()
            sinh, cosh = (math.sinh(far), math.cosh(far)) if far < 700 else (math.inf, math.inf)
            bounds = math.hypot(a * sinh, b * cosh), math.hypot(a * cosh, b * sinh)
        if not all(map(math.isfinite, bounds)):
            raise ValueError(f'no derivative bound for an endless CAD trimming/basis curve {kind}')
        return tuple(b * (1 + 1e-12) for b in bounds)
    if kind == ocp.GeomAbs_BezierCurve:
        return _bezier_bounds(adaptor.Bezier())
    if kind == ocp.GeomAbs_BSplineCurve:
        try:
            from OCP.TColStd import TColStd_Array1OfReal
        except ImportError:  # OCP 8 moved collection aliases.
            from OCP.collections import Array1_double as TColStd_Array1OfReal
        if dimension == 2:
            from OCP.Geom2dConvert import Geom2dConvert_BSplineCurveToBezierCurve as Converter
        else:
            from OCP.GeomConvert import GeomConvert_BSplineCurveToBezierCurve as Converter
        converter = Converter(adaptor.BSpline(), adaptor.FirstParameter(), adaptor.LastParameter(), 1e-12)
        count = converter.NbArcs()
        if count < 1:
            raise ValueError('CAD curve has no Bezier spans')
        knots = TColStd_Array1OfReal(1, count + 1)
        converter.Knots(knots)
        bounds = [_bezier_bounds(converter.Arc(i), knots.Value(i + 1) - knots.Value(i)) for i in range(1, count + 1)]
        spline = adaptor.BSpline()
        c1 = all(spline.Multiplicity(i) <= spline.Degree() - 1 for i in range(2, spline.NbKnots()))
        return max(b[0] for b in bounds), max(b[1] for b in bounds) if c1 else None
    if kind == ocp.GeomAbs_OffsetCurve:
        from ._offset_curve import offset_curve_bounds

        found = offset_curve_bounds(adaptor, dimension)
        return found.speed, found.accel
    raise ValueError(f'no derivative bound for CAD trimming/basis curve {kind}')


def _real_array(low, high):
    try:
        from OCP.TColStd import TColStd_Array1OfReal
    except ImportError:  # OCP 8 moved collection aliases.
        from OCP.collections import Array1_double as TColStd_Array1OfReal
    return TColStd_Array1OfReal(low, high)


class _SplineBounds:
    """Derivative bounds of a B-spline or Bezier face, from the control nets
    of its Bezier patches (the engine's `surface::spline_bounds`).

    `whole` is `_surface_bounds`' tuple for the face; `local` gives it for a
    UV box, from pieces of the patches no larger than the box, with
    'lipschitz' appended where a C0 knot line crosses the box: there no
    second-derivative bound exists and only the first two entries hold."""

    def __init__(self, uknots, vknots, patches, c0_u, c0_v, periods=(None, None)):
        """`patches`: per Bezier patch, row-major in u between consecutive
        knots, (rows, columns, poles row-major in u, weights)."""
        from ._buffers import native

        rows = patches
        self.native = native.SplineSurfaceBounds(
            list(uknots), list(vknots), rows, list(c0_u), list(c0_v), periods[0], periods[1]
        )
        self.whole = tuple(self.native.whole())
        self.domain = tuple(self.native.domain())
        self.periods = periods

    def local(self, u0, u1, v0, v1, limit=None):
        """Bounds on the UV box; with `limit`, from pieces only as fine as it
        takes to prove a facet spanning the box within it."""
        found, kinked = self.native.local(u0, u1, v0, v1, limit)
        return (*found, 'lipschitz') if kinked else tuple(found)

    def clamp(self, uv):
        """`uv` moved into the surface's domain (the surface, and so its
        bounds, exist only there); a periodic axis is left as it is."""
        return self.native.clamp(uv[0], uv[1])


def _patch_row(patch):
    nu, nv = patch.NbUPoles(), patch.NbVPoles()
    return (
        nu,
        nv,
        [patch.Pole(i, j).Coord() for i in range(1, nu + 1) for j in range(1, nv + 1)],
        [patch.Weight(i, j) for i in range(1, nu + 1) for j in range(1, nv + 1)],
    )


def _spline_bounds(adaptor, cancel=None):
    """`_SplineBounds` of a face on a B-spline or Bezier surface, on the
    extrusion or revolution of a B-spline, Bezier or offset curve, or on a
    regular offset surface; None for analytic surfaces."""
    ocp = _ocp_hot()

    kind = adaptor.GetType()
    if kind == ocp.GeomAbs_SurfaceOfExtrusion:
        return _extrusion_bounds(adaptor)
    if kind == ocp.GeomAbs_SurfaceOfRevolution:
        return _revolution_bounds(adaptor)
    if kind == ocp.GeomAbs_OffsetSurface:
        return _offset_surface_bounds(adaptor, cancel=cancel)
    if kind == ocp.GeomAbs_BezierSurface:
        patch = adaptor.Bezier()
        u0, u1, v0, v1 = patch.Bounds()
        return _SplineBounds([u0, u1], [v0, v1], [_patch_row(patch)], [], [])
    if kind != ocp.GeomAbs_BSplineSurface:
        return None
    from OCP.GeomConvert import GeomConvert_BSplineSurfaceToBezierSurface

    spline = adaptor.BSpline()
    periods = (
        spline.UPeriod() if spline.IsUPeriodic() else None,
        spline.VPeriod() if spline.IsVPeriodic() else None,
    )
    c0_u = [spline.UKnot(i) for i in range(2, spline.NbUKnots()) if spline.UMultiplicity(i) >= spline.UDegree()]
    c0_v = [spline.VKnot(i) for i in range(2, spline.NbVKnots()) if spline.VMultiplicity(i) >= spline.VDegree()]
    if periods != (None, None):
        # The same geometry and parameters, written as one non-periodic
        # period. A periodic spline's first knot is a knot like any other:
        # only C0 there if its multiplicity says so.
        from OCP.Geom import Geom_BSplineSurface

        if periods[0] is not None and spline.UMultiplicity(1) >= spline.UDegree():
            c0_u.append(spline.UKnot(1))
        if periods[1] is not None and spline.VMultiplicity(1) >= spline.VDegree():
            c0_v.append(spline.VKnot(1))
        spline = spline.Copy()
        if not isinstance(spline, Geom_BSplineSurface):
            raise ValueError('CAD B-spline surface copy failed')
        if periods[0] is not None:
            spline.SetUNotPeriodic()
        if periods[1] is not None:
            spline.SetVNotPeriodic()
    converter = GeomConvert_BSplineSurfaceToBezierSurface(spline)
    nu, nv = converter.NbUPatches(), converter.NbVPatches()
    if nu < 1 or nv < 1:
        raise ValueError('CAD surface has no Bezier patches')
    uk, vk = _real_array(1, nu + 1), _real_array(1, nv + 1)
    converter.UKnots(uk)
    converter.VKnots(vk)
    return _SplineBounds(
        [uk.Value(i) for i in range(1, nu + 2)],
        [vk.Value(i) for i in range(1, nv + 2)],
        [_patch_row(converter.Patch(i, j)) for i in range(1, nu + 1) for j in range(1, nv + 1)],
        c0_u,
        c0_v,
        periods,
    )


def _extrusion_bounds(adaptor):
    """`_SplineBounds` of the extrusion F(u, v) = C(u) + v D of a B-spline or
    Bezier curve C: each Bezier arc of C with its poles at the two ends of
    the face's v range is a Bezier patch of F, of degree 1 in v. None for
    another curve, or a face unbounded in v.

    The derivatives of the whole curve at once (`_surface_bounds`) put the
    sharpest bend's facets on every span of it."""
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_OffsetCurve
    from OCP.GeomConvert import GeomConvert_BSplineCurveToBezierCurve

    basis = adaptor.BasisCurve()
    if basis.GetType() == GeomAbs_OffsetCurve:
        from ._offset_curve import offset_extrusion_bounds

        return offset_extrusion_bounds(adaptor)
    v0, v1 = adaptor.FirstVParameter(), adaptor.LastVParameter()
    if not (math.isfinite(v0) and math.isfinite(v1) and v1 > v0):
        return None
    # Linear in v, so a wider v range changes no bound, and a node a trim
    # puts a hair outside the face's own range is on the surface as it is.
    v0, v1 = v0 - (v1 - v0), v1 + (v1 - v0)
    direction = adaptor.Direction().Coord()

    def row(arc):
        poles = [arc.Pole(i).Coord() for i in range(1, arc.NbPoles() + 1)]
        weights = [arc.Weight(i) for i in range(1, arc.NbPoles() + 1)]
        return (
            len(poles),
            2,
            [tuple(x + v * d for x, d in zip(pole, direction)) for pole in poles for v in (v0, v1)],
            [weight for weight in weights for _ in (v0, v1)],
        )

    if basis.GetType() == GeomAbs_BezierCurve:
        arc = basis.Bezier()
        return _SplineBounds([arc.FirstParameter(), arc.LastParameter()], [v0, v1], [row(arc)], [], [])
    if basis.GetType() != GeomAbs_BSplineCurve:
        return None
    spline = basis.BSpline()
    period = spline.Period() if spline.IsPeriodic() else None
    c0 = [spline.Knot(i) for i in range(2, spline.NbKnots()) if spline.Multiplicity(i) >= spline.Degree()]
    if period is not None:
        from OCP.Geom import Geom_BSplineCurve

        if spline.Multiplicity(1) >= spline.Degree():
            c0.append(spline.Knot(1))
        spline = spline.Copy()
        if not isinstance(spline, Geom_BSplineCurve):
            raise ValueError('CAD B-spline curve copy failed')
        spline.SetNotPeriodic()
    converter = GeomConvert_BSplineCurveToBezierCurve(spline)
    count = converter.NbArcs()
    if count < 1:
        raise ValueError('CAD curve has no Bezier spans')
    knots = _real_array(1, count + 1)
    converter.Knots(knots)
    return _SplineBounds(
        [knots.Value(i) for i in range(1, count + 2)],
        [v0, v1],
        [row(converter.Arc(i)) for i in range(1, count + 1)],
        c0,
        [],
        (period, None),
    )


def _revolution_axis(adaptor):
    """Unit axis `(origin, unit_dir)` of a `GeomAbs_SurfaceOfRevolution`."""
    ax = adaptor.AxeOfRevolution()
    origin = tuple(ax.Location().Coord())
    direction = tuple(ax.Direction().Coord())
    length = _norm(direction)
    if not all(math.isfinite(x) for x in (*origin, *direction)) or length <= 0.0:
        raise ValueError('GeomAbs_SurfaceOfRevolution: invalid revolution axis')
    return origin, tuple(c / length for c in direction)


def _perp_norm(vec, unit_axis):
    along = sum(v * a for v, a in zip(vec, unit_axis))
    return _norm(tuple(v - along * a for v, a in zip(vec, unit_axis)))


def _axis_distance(point, origin, unit_axis):
    return _perp_norm(tuple(p - o for p, o in zip(point, origin)), unit_axis)


def _finite_v_bounds(adaptor):
    """Finite face V parameter interval for a surface of revolution."""
    v0, v1 = adaptor.FirstVParameter(), adaptor.LastVParameter()
    # OCCT marks unbounded curves/surfaces with Precision::Infinite() (~2e100).
    if not (math.isfinite(v0) and math.isfinite(v1) and abs(v0) < 1e90 and abs(v1) < 1e90 and v1 >= v0):
        raise ValueError('no derivative bound for an endless CAD surface of revolution meridian')
    return v0, v1


def _revolution_bezier_arc_bounds(hp_exact, span, origin_f, unit_axis):
    """Certified `(r_max, |C'|, r_max, |C'_perp|, |C''|)` over one exact rational
    Bezier meridian arc of a surface of revolution."""
    from ._offset_curve import _local_derivatives

    if not math.isfinite(span) or span <= 0.0:
        raise ValueError('GeomAbs_SurfaceOfRevolution: invalid meridian parameter interval')
    shifted, weights, (_, n1, n2), (_, w1, w2) = _local_derivatives(hp_exact, span, 2, center=True)
    w_min = min(weights)
    if w_min <= 0.0:
        raise ValueError('GeomAbs_SurfaceOfRevolution: meridian weights must be positive')
    rels = [tuple(float(wp[k] / w - origin_f[k]) for k in range(3)) for wp, w in hp_exact]
    scale_r = max((_norm(rel) for rel in rels), default=0.0)
    r_max = max((_perp_norm(rel, unit_axis) for rel in rels), default=0.0)
    r_max = r_max * (1.0 + 1e-12) + 16.0 * math.ulp(max(1.0, scale_r))
    radius = max((_norm(p) for p in shifted), default=0.0)
    radius_perp = max((_perp_norm(p, unit_axis) for p in shifted), default=0.0)
    n1max = max(map(_norm, n1), default=0.0)
    n1perp = max((_perp_norm(v, unit_axis) for v in n1), default=0.0)
    n2max = max(map(_norm, n2), default=0.0)
    w1max = max((abs(x[0]) for x in w1), default=0.0)
    w2max = max((abs(x[0]) for x in w2), default=0.0)
    speed = ((n1max + w1max * radius) / w_min) * (1.0 + 1e-12)
    speed_perp = min(speed, ((n1perp + w1max * radius_perp) / w_min) * (1.0 + 1e-12))
    accel = ((n2max + w2max * radius + 2.0 * w1max * speed) / w_min) * (1.0 + 1e-12)
    return r_max, speed, r_max, speed_perp, accel


class _RevolutionBounds:
    """Derivative bounds of a surface of revolution whose meridian is a B-spline
    or Bezier curve (polynomial or rational, periodic or non-periodic).

    For `F(u, v) = P0 + <(C(v) - P0), a> a + R_u((C(v) - P0)_perp)`:
    `|Fu| = |Fuu| = |(C(v) - P0)_perp|`, `|Fv| = |C'(v)|`,
    `|Fuv| = |(C'(v))_perp|`, `|Fvv| = |C''(v)|`."""

    def __init__(self, arcs, c0_knots, v_domain, v_period, origin, unit_axis):
        self.arcs = tuple(arcs)
        self._starts = [arc[1] for arc in self.arcs]
        self._ends = [arc[2] for arc in self.arcs]
        self.c0_knots = tuple(sorted(c0_knots))
        self.domain = (0.0, math.tau, float(v_domain[0]), float(v_domain[1]))
        self.periods = (math.tau, v_period)
        self._origin_f = tuple(Fraction(c) for c in origin)
        self._unit_axis = unit_axis
        r_max = max(arc[3][0] for arc in self.arcs)
        speed = max(arc[3][1] for arc in self.arcs)
        speed_perp = max(arc[3][3] for arc in self.arcs)
        accel = max(arc[3][4] for arc in self.arcs)
        self.whole = (
            (r_max, speed, 0.0, 0.0, 0.0, 'lipschitz') if self.c0_knots else (r_max, speed, r_max, speed_perp, accel)
        )

    def _span_bounds(self, a, b, du, dv, limit):
        from bisect import bisect_left, bisect_right
        from ._offset_curve import _segment_exact_hp

        dom0, dom1 = self.domain[2], self.domain[3]
        if b < dom0 or a > dom1:
            return self.whole
        a, b = max(a, dom0), min(b, dom1)
        if b > a:
            i0 = min(bisect_right(self._ends, a), len(self.arcs) - 1)
            i1 = max(i0 + 1, min(bisect_left(self._starts, b), len(self.arcs)))
        else:
            i0 = min(bisect_left(self._ends, a), len(self.arcs) - 1)
            i1 = i0 + 1
        kinked = any(a < k < b for k in self.c0_knots)
        selected = self.arcs[i0:i1]
        r_max = max(arc[3][0] for arc in selected)
        speed = max(arc[3][1] for arc in selected)
        speed_perp = max(arc[3][3] for arc in selected)
        accel = max(arc[3][4] for arc in selected)
        coarse = (r_max, speed, 0.0, 0.0, 0.0, 'lipschitz') if kinked else (r_max, speed, r_max, speed_perp, accel)
        if limit is not None:
            est = (
                (r_max * du + speed * dv) / 2
                if kinked
                else (r_max * du * du + 2 * speed_perp * du * dv + accel * dv * dv) / 8
            )
            if est <= limit:
                return coarse
        if not any(a > arc[1] or b < arc[2] for arc in selected):
            return coarse
        r_max = speed = speed_perp = accel = 0.0
        for hp, k0, k1, span_b in selected:
            lo, hi = max(a, k0), min(b, k1)
            if lo > k0 or hi < k1:
                fspan = Fraction(hi) - Fraction(lo)
                if fspan > 0:
                    sub_hp = _segment_exact_hp(hp, k0, k1, lo, hi)
                    b_loc = _revolution_bezier_arc_bounds(sub_hp, fspan, self._origin_f, self._unit_axis)
                else:
                    b_loc = span_b
            else:
                b_loc = span_b
            r_max = max(r_max, b_loc[0])
            speed = max(speed, b_loc[1])
            speed_perp = max(speed_perp, b_loc[3])
            accel = max(accel, b_loc[4])
        return (r_max, speed, 0.0, 0.0, 0.0, 'lipschitz') if kinked else (r_max, speed, r_max, speed_perp, accel)

    def local(self, u0, u1, v0, v1, limit=None):
        du = abs(u1 - u0)
        lo, hi = (v0, v1) if v0 <= v1 else (v1, v0)
        dv = hi - lo
        v_period = self.periods[1]
        if v_period is None:
            return self._span_bounds(lo, hi, du, dv, limit)
        if dv >= v_period:
            return self.whole
        dom0 = self.domain[2]
        shift = math.floor((lo - dom0) / v_period) * v_period
        a, b = lo - shift, hi - shift
        if b <= dom0 + v_period:
            return self._span_bounds(a, b, du, dv, limit)
        b1 = self._span_bounds(a, dom0 + v_period, du, dv, limit)
        b2 = self._span_bounds(dom0, b - v_period, du, dv, limit)
        seam_tol = 4 * math.ulp(max(abs(dom0), abs(dom0 + v_period), v_period))
        kinked = (
            (len(b1) > 5 and b1[5] == 'lipschitz')
            or (len(b2) > 5 and b2[5] == 'lipschitz')
            or any(abs(k - dom0) <= seam_tol or abs(k - (dom0 + v_period)) <= seam_tol for k in self.c0_knots)
        )
        r_max = max(b1[0], b2[0])
        speed = max(b1[1], b2[1])
        if kinked:
            return (r_max, speed, 0.0, 0.0, 0.0, 'lipschitz')
        return (r_max, speed, r_max, max(b1[3], b2[3]), max(b1[4], b2[4]))

    def clamp(self, uv):
        u, v = uv
        if self.periods[1] is None:
            v = min(max(v, self.domain[2]), self.domain[3])
        return (u, v)


class _OffsetRevolutionBounds:
    """Derivative bounds of a surface of revolution whose meridian is a
    `GeomAbs_OffsetCurve`."""

    def __init__(self, curve_bounds, curve_adaptor, origin, unit_axis):
        self.curve = curve_bounds
        self._adaptor = curve_adaptor
        self._origin = origin
        self._unit_axis = unit_axis
        self._starts = [s[0] for s in curve_bounds.spans]
        self._ends = [s[1] for s in curve_bounds.spans]
        self._span_radii = tuple(self._mvt_radius(s0, s1, sp) for s0, s1, sp, _ in curve_bounds.spans)
        self.domain = (0.0, math.tau, curve_bounds.domain[0], curve_bounds.domain[1])
        self.periods = (math.tau, curve_bounds.period)
        r_max = max(self._span_radii)
        self.whole = (
            (r_max, curve_bounds.speed, r_max, curve_bounds.speed, curve_bounds.accel)
            if curve_bounds.accel is not None
            else (r_max, curve_bounds.speed, 0.0, 0.0, 0.0, 'lipschitz')
        )

    def _mvt_radius(self, a, b, speed):
        mid = tuple(self._adaptor.Value(0.5 * (a + b)).Coord())
        scale = max(1.0, _norm(mid), _norm(self._origin))
        return (_axis_distance(mid, self._origin, self._unit_axis) + speed * 0.5 * (b - a)) * (
            1.0 + 1e-12
        ) + 16.0 * math.ulp(scale)

    def _span_radius(self, a, b):
        from bisect import bisect_left, bisect_right

        dom0, dom1 = self.domain[2], self.domain[3]
        if b < dom0 or a > dom1:
            return max(self._span_radii)
        a, b = max(a, dom0), min(b, dom1)
        if b > a:
            i0 = min(bisect_right(self._ends, a), len(self._span_radii) - 1)
            i1 = max(i0 + 1, min(bisect_left(self._starts, b), len(self._span_radii)))
        else:
            i0 = min(bisect_left(self._ends, a), len(self._span_radii) - 1)
            i1 = i0 + 1
        return max(self._span_radii[i] for i in range(i0, i1))

    def local(self, u0, u1, v0, v1, limit=None):
        lo, hi = (v0, v1) if v0 <= v1 else (v1, v0)
        sp, ac = self.curve.local(lo, hi)
        v_period = self.periods[1]
        if v_period is None:
            dom0, dom1 = self.domain[2], self.domain[3]
            a, b = max(lo, dom0), min(hi, dom1)
            r_span = self._span_radius(a, b)
            r = min(r_span, self._mvt_radius(a, b, sp)) if b >= a else r_span
        elif hi - lo >= v_period:
            r = max(self._span_radii)
        else:
            dom0 = self.domain[2]
            shift = math.floor((lo - dom0) / v_period) * v_period
            a, b = lo - shift, hi - shift
            if b <= dom0 + v_period:
                r = min(self._span_radius(a, b), self._mvt_radius(a, b, sp))
            else:
                r1 = min(self._span_radius(a, dom0 + v_period), self._mvt_radius(a, dom0 + v_period, sp))
                r2 = min(self._span_radius(dom0, b - v_period), self._mvt_radius(dom0, b - v_period, sp))
                r = max(r1, r2)
        if ac is None:
            return (r, sp, 0.0, 0.0, 0.0, 'lipschitz')
        return (r, sp, r, sp, ac)

    def clamp(self, uv):
        u, v = uv
        if self.periods[1] is None:
            v = min(max(v, self.domain[2]), self.domain[3])
        return (u, v)


def _revolution_bounds(adaptor):
    """`_RevolutionBounds` / `_OffsetRevolutionBounds` for a surface of
    revolution of a B-spline, Bezier or offset meridian; None for analytic
    meridians."""
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_OffsetCurve

    origin, unit_axis = _revolution_axis(adaptor)
    basis = adaptor.BasisCurve()
    bkind = basis.GetType()
    if bkind == GeomAbs_OffsetCurve:
        from OCP.GeomAdaptor import GeomAdaptor_Curve
        from ._offset_curve import _extract_offset_curve, offset_curve_bounds

        v0, v1 = _finite_v_bounds(adaptor)
        b0, b1 = basis.FirstParameter(), basis.LastParameter()
        unbounded_basis = not (math.isfinite(b0) and math.isfinite(b1) and abs(b0) < 1e90 and abs(b1) < 1e90)
        if unbounded_basis or b0 < v0 - 1e-12 or b1 > v1 + 1e-12:
            oc_adaptor = GeomAdaptor_Curve(_extract_offset_curve(basis, 3), v0, v1)
        else:
            oc_adaptor = basis
        return _OffsetRevolutionBounds(offset_curve_bounds(oc_adaptor, 3), oc_adaptor, origin, unit_axis)
    if bkind == GeomAbs_BezierCurve:
        from ._offset_curve import _arc_to_exact_hp

        arc = basis.Bezier()
        k0, k1 = arc.FirstParameter(), arc.LastParameter()
        hp, _ = _arc_to_exact_hp(arc)
        origin_f = tuple(Fraction(c) for c in origin)
        span_b = _revolution_bezier_arc_bounds(hp, Fraction(k1) - Fraction(k0), origin_f, unit_axis)
        return _RevolutionBounds([(hp, k0, k1, span_b)], (), (k0, k1), None, origin, unit_axis)
    if bkind != GeomAbs_BSplineCurve:
        return None
    from ._offset_curve import _bspline_canonical_arcs

    spline = basis.BSpline()
    deg = spline.Degree()
    raw_arcs, v_period, u0 = _bspline_canonical_arcs(spline, 3)
    if v_period is not None:
        c0 = [spline.Knot(i) for i in range(1, spline.NbKnots()) if spline.Multiplicity(i) >= deg]
        v_domain = (u0, u0 + v_period)
    else:
        c0 = [spline.Knot(i) for i in range(2, spline.NbKnots()) if spline.Multiplicity(i) >= deg]
        v_domain = (spline.FirstParameter(), spline.LastParameter())
    origin_f = tuple(Fraction(c) for c in origin)
    arcs = [
        (hp, k0, k1, _revolution_bezier_arc_bounds(hp, Fraction(k1) - Fraction(k0), origin_f, unit_axis))
        for hp, _rat, k0, k1 in raw_arcs
    ]
    return _RevolutionBounds(arcs, c0, v_domain, v_period, origin, unit_axis)


def _analytic_revolution_local(adaptor, *, allow_none=False):
    """Per-v-band `(r, |C'|, r, |C'_perp|, |C''|)` callable for an analytic
    meridian of `GeomAbs_SurfaceOfRevolution`."""
    from OCP.GeomAbs import (
        GeomAbs_BezierCurve,
        GeomAbs_BSplineCurve,
        GeomAbs_Circle,
        GeomAbs_Ellipse,
        GeomAbs_Hyperbola,
        GeomAbs_Line,
        GeomAbs_OffsetCurve,
        GeomAbs_Parabola,
    )

    basis = adaptor.BasisCurve()
    bkind = basis.GetType()
    if allow_none and bkind in (GeomAbs_BSplineCurve, GeomAbs_BezierCurve, GeomAbs_OffsetCurve):
        return None
    origin, unit_axis = _revolution_axis(adaptor)
    if bkind == GeomAbs_Line:
        line_dir = tuple(basis.Line().Direction().Coord())
        d_perp = min(1.0, _perp_norm(line_dir, unit_axis) * (1.0 + 1e-12))

        def line_rev(v0, v1):
            pa = tuple(basis.Value(v0).Coord())
            pb = tuple(basis.Value(v1).Coord())
            scale = max(1.0, _norm(pa), _norm(pb), _norm(origin))
            r = max(_axis_distance(pa, origin, unit_axis), _axis_distance(pb, origin, unit_axis))
            r = r * (1.0 + 1e-12) + 16.0 * math.ulp(scale)
            return r, 1.0, r, d_perp, 0.0

        return line_rev
    if bkind == GeomAbs_Circle:
        circ = basis.Circle()
        rad = circ.Radius()
        if not (math.isfinite(rad) and rad > 0.0):
            raise ValueError('GeomAbs_SurfaceOfRevolution: invalid circle meridian')
        center = tuple(circ.Location().Coord())
        r_global = (_axis_distance(center, origin, unit_axis) + rad) * (1.0 + 1e-12) + 16.0 * math.ulp(
            max(1.0, _norm(center), _norm(origin), rad)
        )

        def circle_rev(v0, v1):
            pm = tuple(basis.Value(0.5 * (v0 + v1)).Coord())
            r_mvt = (_axis_distance(pm, origin, unit_axis) + rad * 0.5 * abs(v1 - v0)) * (
                1.0 + 1e-12
            ) + 16.0 * math.ulp(max(1.0, _norm(pm), _norm(origin)))
            r = min(r_global, r_mvt)
            return r, rad, r, rad, rad

        return circle_rev
    if bkind == GeomAbs_Ellipse:
        elips = basis.Ellipse()
        major = elips.MajorRadius()
        if not (math.isfinite(major) and major > 0.0):
            raise ValueError('GeomAbs_SurfaceOfRevolution: invalid ellipse meridian')
        center = tuple(elips.Location().Coord())
        r_global = (_axis_distance(center, origin, unit_axis) + major) * (1.0 + 1e-12) + 16.0 * math.ulp(
            max(1.0, _norm(center), _norm(origin), major)
        )

        def ellipse_rev(v0, v1):
            pm = tuple(basis.Value(0.5 * (v0 + v1)).Coord())
            r_mvt = (_axis_distance(pm, origin, unit_axis) + major * 0.5 * abs(v1 - v0)) * (
                1.0 + 1e-12
            ) + 16.0 * math.ulp(max(1.0, _norm(pm), _norm(origin)))
            r = min(r_global, r_mvt)
            return r, major, r, major, major

        return ellipse_rev
    if bkind == GeomAbs_Parabola:
        focal = basis.Parabola().Focal()
        if not (math.isfinite(focal) and focal > 0.0):
            raise ValueError('GeomAbs_SurfaceOfRevolution: invalid parabola meridian')

        def parabola_rev(v0, v1):
            far = max(abs(v0), abs(v1))
            speed = math.hypot(far / (2 * focal), 1.0) * (1.0 + 1e-12)
            accel = (1.0 / (2 * focal)) * (1.0 + 1e-12)
            if not (math.isfinite(speed) and math.isfinite(accel)):
                raise ValueError(f'no derivative bound for an endless CAD surface of revolution meridian {bkind}')
            pm = tuple(basis.Value(0.5 * (v0 + v1)).Coord())
            r = (_axis_distance(pm, origin, unit_axis) + speed * 0.5 * abs(v1 - v0)) * (1.0 + 1e-12) + 16.0 * math.ulp(
                max(1.0, _norm(pm), _norm(origin))
            )
            if not math.isfinite(r):
                raise ValueError(f'no derivative bound for an endless CAD surface of revolution meridian {bkind}')
            return r, speed, r, speed, accel

        return parabola_rev
    if bkind == GeomAbs_Hyperbola:
        a_rad, b_rad = basis.Hyperbola().MajorRadius(), basis.Hyperbola().MinorRadius()
        if not (math.isfinite(a_rad) and math.isfinite(b_rad) and a_rad > 0.0 and b_rad > 0.0):
            raise ValueError('GeomAbs_SurfaceOfRevolution: invalid hyperbola meridian')

        def hyperbola_rev(v0, v1):
            far = max(abs(v0), abs(v1))
            sinh, cosh = (math.sinh(far), math.cosh(far)) if far < 700 else (math.inf, math.inf)
            speed = math.hypot(a_rad * sinh, b_rad * cosh) * (1.0 + 1e-12)
            accel = math.hypot(a_rad * cosh, b_rad * sinh) * (1.0 + 1e-12)
            if not (math.isfinite(speed) and math.isfinite(accel)):
                raise ValueError(f'no derivative bound for an endless CAD surface of revolution meridian {bkind}')
            pm = tuple(basis.Value(0.5 * (v0 + v1)).Coord())
            r = (_axis_distance(pm, origin, unit_axis) + speed * 0.5 * abs(v1 - v0)) * (1.0 + 1e-12) + 16.0 * math.ulp(
                max(1.0, _norm(pm), _norm(origin))
            )
            if not math.isfinite(r):
                raise ValueError(f'no derivative bound for an endless CAD surface of revolution meridian {bkind}')
            return r, speed, r, speed, accel

        return hyperbola_rev
    raise ValueError(f'no derivative bound for CAD surface of revolution meridian {bkind}')


_OFFSET_SURF_MAX_DEPTH = 16
_OFFSET_SURF_TIGHTEN_DEPTH = 2
_OFFSET_SURF_LOCAL_DEPTH = 4
_OFFSET_SURF_SPLIT_BUDGET = 4096
_OFFSET_REV_MAX_DEPTH = 20
_OFFSET_REV_TIGHTEN_DEPTH = 3
_OFFSET_REV_LOCAL_DEPTH = 6


def _cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _unit_normal_bounds(n_u, n_v, n_uu, n_uv, n_vv, s_min):
    """Certified upper bounds `(|n_u|, |n_v|, |n_uu|, |n_uv|, |n_vv|)` for unit
    normal `n = N / |N|` when `|N| >= s_min > 0` and `|N_*| <= n_*`.

    Differentiating `N = s n` (`s = |N|`, `n . n_a = 0`) gives:
    - `|n_a| = |P_{n^perp}(N_a)| / s <= n_a / s_min`.
    - `|(n_ab)_parallel| = |n_a . n_b| <= a * b` where `a = n_a / s_min`,
      `b = n_b / s_min`.
    - `|(n_ab)_perp| <= |N_ab| / s + (|s_a|/s)|n_b| + (|s_b|/s)|n_a|`.
      By Cauchy-Schwarz on `(|s_a|/s, |n_a|)` and `(|n_b|, |s_b|/s)`, whose
      norms are `|N_a|/s` and `|N_b|/s`, the cross term is at most `a * b`.
    Orthogonality of parallel and perpendicular parts gives
    `|n_ab| <= hypot(n_ab / s_min + a * b, a * b)`.
    """
    a_u = n_u / s_min
    a_v = n_v / s_min
    nuu = math.hypot(n_uu / s_min + a_u * a_u, a_u * a_u)
    nuv = math.hypot(n_uv / s_min + a_u * a_v, a_u * a_v)
    nvv = math.hypot(n_vv / s_min + a_v * a_v, a_v * a_v)
    return a_u, a_v, nuu, nuv, nvv


def _offset_local_adaptor(adaptor):
    """Return `(local_adaptor, offset)` for a `GeomAbs_OffsetSurface`, refusing
    non-finite offsets or non-unit `TopLoc_Location` scale factors.

    Unwrapping a `BRepAdaptor_Surface` to its untransformed local
    `GeomAdaptor_Surface` preserves all derivative norms (a unit-scale `gp_Trsf`
    is an orthogonal isometry) while avoiding OCCT 7.9 vs 8.0 differences in
    whether `BRepAdaptor_Surface.OffsetValue()` reflects `Trsf().IsNegative()`.
    """
    local = adaptor
    if hasattr(adaptor, 'Trsf'):
        trsf = adaptor.Trsf()
        scale = abs(trsf.ScaleFactor())
        if not math.isfinite(scale) or abs(scale - 1.0) > 1e-12:
            raise ValueError('GeomAbs_OffsetSurface: non-unit TopLoc_Location scale factor is not supported')
        if hasattr(adaptor, 'AdaptorSurfaceOriginal'):
            local = adaptor.AdaptorSurfaceOriginal()
        else:
            local = adaptor.Surface()
    offset = local.OffsetValue()
    if not math.isfinite(offset):
        raise ValueError('GeomAbs_OffsetSurface: offset value must be finite')
    return local, offset


def _signed_analytic_offset(offset, position):
    """Effective outward offset for an untransformed analytic basis whose
    `gp_Ax3` may be left-handed (e.g. from `BRepBuilderAPI_Transform`)."""
    return offset if position.Direct() else -offset


def _finite_uv_box(adaptor, label):
    u0, u1 = adaptor.FirstUParameter(), adaptor.LastUParameter()
    v0, v1 = adaptor.FirstVParameter(), adaptor.LastVParameter()
    if not (
        math.isfinite(u0)
        and math.isfinite(u1)
        and math.isfinite(v0)
        and math.isfinite(v1)
        and abs(u0) < 1e90
        and abs(u1) < 1e90
        and abs(v0) < 1e90
        and abs(v1) < 1e90
        and u1 >= u0
        and v1 >= v0
    ):
        raise ValueError(f'no derivative bound for an endless CAD {label}')
    return u0, u1, v0, v1


def _analytic_offset_local(adaptor, *, allow_none=False):
    """Per-v-band derivative bounds callable for analytic basis surfaces of
    `GeomAbs_OffsetSurface` whose bounds vary with `v` (Sphere, Cone)."""
    from OCP.GeomAbs import (
        GeomAbs_BezierSurface,
        GeomAbs_BSplineSurface,
        GeomAbs_Cone,
        GeomAbs_Cylinder,
        GeomAbs_Plane,
        GeomAbs_Sphere,
        GeomAbs_SurfaceOfExtrusion,
        GeomAbs_SurfaceOfRevolution,
        GeomAbs_Torus,
    )

    local, offset = _offset_local_adaptor(adaptor)
    basis = local.BasisSurface()
    bkind = basis.GetType()
    if offset == 0.0:
        return _local_bounds(basis)
    if allow_none and bkind in (
        GeomAbs_Plane,
        GeomAbs_Cylinder,
        GeomAbs_Torus,
        GeomAbs_BSplineSurface,
        GeomAbs_BezierSurface,
        GeomAbs_SurfaceOfExtrusion,
        GeomAbs_SurfaceOfRevolution,
    ):
        return None
    if bkind == GeomAbs_Sphere:
        sph = basis.Sphere()
        base_r = sph.Radius()
        signed_offset = _signed_analytic_offset(offset, sph.Position())
        r_eff = base_r + signed_offset
        if not (math.isfinite(base_r) and base_r > 0.0 and math.isfinite(r_eff) and r_eff > 0.0):
            raise ValueError('GeomAbs_OffsetSurface: offset sphere radius must stay positive')
        r = r_eff * (1.0 + 1e-12)

        def sphere_offset(v0, v1):
            nearest = 0.0 if v0 <= 0 <= v1 else min(abs(v0), abs(v1))
            farthest = max(abs(v0), abs(v1))
            cosine = math.cos(nearest) if nearest < math.pi / 2 else 0.0
            sine = math.sin(farthest) if farthest < math.pi / 2 else 1.0
            return r * cosine, r, r * cosine, r * sine, r

        return sphere_offset
    if bkind == GeomAbs_Cone:
        from OCP.gp import gp_Pnt, gp_Vec

        cone = basis.Cone()
        ref = cone.RefRadius()
        semi = cone.SemiAngle()
        sin_a, cos_a = math.sin(semi), math.cos(semi)
        if not (math.isfinite(ref) and math.isfinite(semi) and cos_a > 0.0):
            raise ValueError('GeomAbs_OffsetSurface: invalid cone basis')
        signed_offset = _signed_analytic_offset(offset, cone.Position())
        v_lo, v_hi = local.FirstVParameter(), local.LastVParameter()
        if not (math.isfinite(v_lo) and math.isfinite(v_hi) and abs(v_lo) < 1e90 and abs(v_hi) < 1e90 and v_hi >= v_lo):
            raise ValueError('no derivative bound for an endless CAD offset cone')
        rb0, rb1 = ref + v_lo * sin_a, ref + v_hi * sin_a
        sign = 1.0 if (rb0 + rb1) >= 0.0 else -1.0
        if (rb0 == 0.0 and rb1 == 0.0) or sign * rb0 < -1e-12 or sign * rb1 < -1e-12:
            raise ValueError('GeomAbs_OffsetSurface: offset cone crosses or collapses at apex')
        s = signed_offset * cos_a
        if sign > 0.0:
            shift = s
        else:
            # On the negative nappe (rb < 0), OCCT 7.9 evaluates F + d*n
            # (shift = -s), whereas OCCT 8.0 uses EquivalentSurface when
            # RefRadius + s >= 0 (shift = +s). Probe local.D1 at the midpoint
            # (|rb_mid - s| != |rb_mid + s| since rb_mid < 0 and s != 0).
            v_mid = 0.5 * (v_lo + v_hi)
            rb_mid = ref + v_mid * sin_a
            p_mid, du_mid, dv_mid = gp_Pnt(), gp_Vec(), gp_Vec()
            try:
                local.D1(0.0, v_mid, p_mid, du_mid, dv_mid)
            except Exception as exc:
                raise ValueError('GeomAbs_OffsetSurface: offset cone crosses or collapses at apex') from exc
            du_mag = du_mid.Magnitude()
            err_gen = abs(du_mag - abs(rb_mid - s))
            err_eq = abs(du_mag - abs(rb_mid + s))
            tol = 1e-6 * max(1.0, abs(rb_mid), abs(s))
            if not (math.isfinite(du_mag) and min(err_gen, err_eq) <= tol):
                raise ValueError('GeomAbs_OffsetSurface: offset cone crosses or collapses at apex')
            shift = -s if err_gen <= err_eq else s
        ro0, ro1 = rb0 + shift, rb1 + shift
        if sign * ro0 <= 0.0 or sign * ro1 <= 0.0:
            raise ValueError('GeomAbs_OffsetSurface: offset cone crosses or collapses at apex')
        off_ref = ref + shift
        abs_sin = abs(sin_a) * (1.0 + 1e-12)

        def conical_offset(v0, v1):
            r = max(abs(off_ref + v0 * sin_a), abs(off_ref + v1 * sin_a)) * (1.0 + 1e-12)
            return r, 1.0, r, abs_sin, 0.0

        return conical_offset
    return None


def _patch_to_exact_hp(patch):
    """Extract exact rational homogeneous poles `(( (wx, wy, wz), w ), ...)` from a Bezier patch."""
    nu, nv = patch.NbUPoles(), patch.NbVPoles()
    if nu < 2 or nv < 2:
        raise ValueError('GeomAbs_OffsetSurface: basis Bezier patch is degenerate (degree < 1)')
    is_rational = bool(patch.IsURational() or patch.IsVRational())
    grid = []
    for i in range(1, nu + 1):
        row = []
        for j in range(1, nv + 1):
            coord = patch.Pole(i, j).Coord()
            weight = patch.Weight(i, j)
            if not (all(math.isfinite(c) for c in coord) and math.isfinite(weight) and weight > 0.0):
                raise ValueError('GeomAbs_OffsetSurface: invalid basis patch poles or weights')
            fw = Fraction(weight)
            row.append((tuple(fw * Fraction(c) for c in coord), fw))
        grid.append(tuple(row))
    return tuple(grid), is_rational


def _split_half_hp(hp):
    """Exact rational de Casteljau midpoint split at 1/2 (avoids two multiplies per step)."""
    left = [hp[0]]
    right = [hp[-1]]
    cur = list(hp)
    for _ in range(len(hp) - 1):
        nxt = [
            (((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, (p0[2] + p1[2]) / 2), (w0 + w1) / 2)
            for (p0, w0), (p1, w1) in zip(cur, cur[1:])
        ]
        left.append(nxt[0])
        right.append(nxt[-1])
        cur = nxt
    right.reverse()
    return left, right


def _split_patch_u_half(hp):
    nv = len(hp[0])
    left_cols = []
    right_cols = []
    for j in range(nv):
        lc, rc = _split_half_hp([hp[i][j] for i in range(len(hp))])
        left_cols.append(lc)
        right_cols.append(rc)
    nu = len(hp)
    left = tuple(tuple(left_cols[j][i] for j in range(nv)) for i in range(nu))
    right = tuple(tuple(right_cols[j][i] for j in range(nv)) for i in range(nu))
    return left, right


def _split_patch_v_half(hp):
    left_rows = []
    right_rows = []
    for row in hp:
        lr, rr = _split_half_hp(row)
        left_rows.append(tuple(lr))
        right_rows.append(tuple(rr))
    return tuple(left_rows), tuple(right_rows)


def _segment_patch_exact(hp, u0, u1, v0, v1, ua, ub, va, vb):
    from ._offset_curve import _segment_exact_hp

    cur = hp
    fu0, fu1, fua, fub = Fraction(u0), Fraction(u1), Fraction(ua), Fraction(ub)
    if fua > fu0 or fub < fu1:
        nv = len(cur[0])
        cols = [_segment_exact_hp([cur[i][j] for i in range(len(cur))], u0, u1, ua, ub) for j in range(nv)]
        nu = len(cur)
        cur = tuple(tuple(cols[j][i] for j in range(nv)) for i in range(nu))
    fv0, fv1, fva, fvb = Fraction(v0), Fraction(v1), Fraction(va), Fraction(vb)
    if fva > fv0 or fvb < fv1:
        cur = tuple(tuple(_segment_exact_hp(list(row), v0, v1, va, vb)) for row in cur)
    return cur


def _patch_corner_normal_degenerate(hp, du, dv):
    """Fast exact check whether any of the 4 corners of a rational Bezier patch has a vanishing normal."""
    nu, nv = len(hp), len(hp[0])
    deg_u = nu - 1
    deg_v = nv - 1
    for i, i_n, su in ((0, 1, 1), (nu - 1, nu - 2, -1)):
        for j, j_n, sv in ((0, 1, 1), (nv - 1, nv - 2, -1)):
            p0, w0 = hp[i][j]
            pu, wu = hp[i_n][j]
            pv, wv = hp[i][j_n]
            f0 = tuple(p0[k] / w0 for k in range(3))
            scale_u = su * deg_u * (wu / w0) / du
            scale_v = sv * deg_v * (wv / w0) / dv
            fu = tuple(float(scale_u * (pu[k] / wu - f0[k])) for k in range(3))
            fv = tuple(float(scale_v * (pv[k] / wv - f0[k])) for k in range(3))
            n_mag = _norm(_cross3(fu, fv))
            ref = max(1.0, _norm(fu) * _norm(fv))
            if n_mag <= 1e-14 * ref:
                return True
    return False


def _bernstein_mid_weights(n):
    """Bernstein basis weights `B_i^{n-1}(1/2)` as floats for `i = 0..n-1`."""
    deg = n - 1
    inv = 2.0**-deg
    return tuple(math.comb(deg, i) * inv for i in range(n))


def _eval_grid_mid_vec(grid):
    if not grid or not grid[0]:
        return (0.0, 0.0, 0.0)
    bu = _bernstein_mid_weights(len(grid))
    bv = _bernstein_mid_weights(len(grid[0]))
    sx = sy = sz = 0.0
    for i, row in enumerate(grid):
        ui = bu[i]
        rx = ry = rz = 0.0
        for j, item in enumerate(row):
            vj = bv[j]
            rx += vj * float(item[0])
            ry += vj * float(item[1])
            rz += vj * float(item[2])
        sx += ui * rx
        sy += ui * ry
        sz += ui * rz
    return (sx, sy, sz)


def _eval_grid_mid_scalar(grid):
    if not grid or not grid[0]:
        return 0.0
    bu = _bernstein_mid_weights(len(grid))
    bv = _bernstein_mid_weights(len(grid[0]))
    total = 0.0
    for i, row in enumerate(grid):
        rs = 0.0
        for j, item in enumerate(row):
            rs += bv[j] * float(item)
        total += bu[i] * rs
    return total


def _patch_offset_eval(hp, du, dv, is_rational, abs_offset, min_s=None):
    """Certified derivative bounds on one rational Bezier patch for `G = F + d n`.

    Returns `(s_min, n_mid, n_u, n_v, m_u * m_v, bounds5_or_None)`.
    """
    nu, nv = len(hp), len(hp[0])
    corners = (hp[0][0], hp[0][-1], hp[-1][0], hp[-1][-1])
    origin = tuple(sum(p[k] / w for p, w in corners) / 4 for k in range(3))
    p_grid = [[tuple(wp[k] - w * origin[k] for k in range(3)) for wp, w in row] for row in hp]
    w_grid = [[w for _, w in row] for row in hp]
    w_min = float(min(w for row in w_grid for w in row))
    if w_min <= 0.0:
        raise ValueError('GeomAbs_OffsetSurface: basis weights must be positive')
    radius = max(
        _norm(tuple(float(p_grid[i][j][k] / w_grid[i][j]) for k in range(3))) for i in range(nu) for j in range(nv)
    )

    def diff_u(grid, span, vec):
        if len(grid) < 2:
            return []
        scale = (len(grid) - 1) / span
        cols = len(grid[0])
        if vec:
            return [
                [tuple(scale * (grid[i + 1][j][k] - grid[i][j][k]) for k in range(3)) for j in range(cols)]
                for i in range(len(grid) - 1)
            ]
        return [[scale * (grid[i + 1][j] - grid[i][j]) for j in range(cols)] for i in range(len(grid) - 1)]

    def diff_v(grid, span, vec):
        if not grid or len(grid[0]) < 2:
            return []
        scale = (len(grid[0]) - 1) / span
        if vec:
            return [
                [tuple(scale * (row[j + 1][k] - row[j][k]) for k in range(3)) for j in range(len(row) - 1)]
                for row in grid
            ]
        return [[scale * (row[j + 1] - row[j]) for j in range(len(row) - 1)] for row in grid]

    def max_vec(grid):
        best = 0.0
        for row in grid:
            for item in row:
                val = _norm((float(item[0]), float(item[1]), float(item[2])))
                if val > best:
                    best = val
        return best

    def max_scalar(grid):
        best = 0.0
        for row in grid:
            for item in row:
                val = abs(float(item))
                if val > best:
                    best = val
        return best

    pu = diff_u(p_grid, du, True)
    pv = diff_v(p_grid, dv, True)
    puu = diff_u(pu, du, True)
    puv = diff_v(pu, dv, True)
    pvv = diff_v(pv, dv, True)
    puuu = diff_u(puu, du, True)
    puuv = diff_v(puu, dv, True)
    puvv = diff_v(puv, dv, True)
    pvvv = diff_v(pvv, dv, True)

    npu, npv = max_vec(pu), max_vec(pv)
    npuu, npuv, npvv = max_vec(puu), max_vec(puv), max_vec(pvv)
    npuuu, npuuv, npuvv, npvvv = max_vec(puuu), max_vec(puuv), max_vec(puvv), max_vec(pvvv)

    if is_rational:
        wu = diff_u(w_grid, du, False)
        wv = diff_v(w_grid, dv, False)
        wuu = diff_u(wu, du, False)
        wuv = diff_v(wu, dv, False)
        wvv = diff_v(wv, dv, False)
        wuuu = diff_u(wuu, du, False)
        wuuv = diff_v(wuu, dv, False)
        wuvv = diff_v(wuv, dv, False)
        wvvv = diff_v(wvv, dv, False)
        mw_u, mw_v = max_scalar(wu), max_scalar(wv)
        mw_uu, mw_uv, mw_vv = max_scalar(wuu), max_scalar(wuv), max_scalar(wvv)
        mw_uuu, mw_uuv, mw_uvv, mw_vvv = max_scalar(wuuu), max_scalar(wuuv), max_scalar(wuvv), max_scalar(wvvv)
    else:
        mw_u = mw_v = mw_uu = mw_uv = mw_vv = mw_uuu = mw_uuv = mw_uvv = mw_vvv = 0.0

    # Multivariate Leibniz bounds on rational F = P / w, guarded for float rounding.
    g = 1.0 + 1e-12
    m_u = ((npu + mw_u * radius) / w_min) * g
    m_v = ((npv + mw_v * radius) / w_min) * g
    m_uu = ((npuu + 2.0 * mw_u * m_u + mw_uu * radius) / w_min) * g
    m_uv = ((npuv + mw_u * m_v + mw_v * m_u + mw_uv * radius) / w_min) * g
    m_vv = ((npvv + 2.0 * mw_v * m_v + mw_vv * radius) / w_min) * g
    m_uuu = ((npuuu + 3.0 * mw_u * m_uu + 3.0 * mw_uu * m_u + mw_uuu * radius) / w_min) * g
    m_uuv = ((npuuv + 2.0 * mw_u * m_uv + mw_v * m_uu + mw_uu * m_v + 2.0 * mw_uv * m_u + mw_uuv * radius) / w_min) * g
    m_uvv = ((npuvv + 2.0 * mw_v * m_uv + mw_u * m_vv + mw_vv * m_u + 2.0 * mw_uv * m_v + mw_uvv * radius) / w_min) * g
    m_vvv = ((npvvv + 3.0 * mw_v * m_vv + 3.0 * mw_vv * m_v + mw_vvv * radius) / w_min) * g

    # Bounds on N = F_u x F_v and its first/second partials (noting F_uv x F_uv = 0).
    n_u = (m_uu * m_v + m_u * m_uv) * g
    n_v = (m_uv * m_v + m_u * m_vv) * g
    n_uu = (m_uuu * m_v + 2.0 * m_uu * m_uv + m_u * m_uuv) * g
    n_uv = (m_uuv * m_v + m_uu * m_vv + m_u * m_uvv) * g
    n_vv = (m_uvv * m_v + 2.0 * m_uv * m_vv + m_u * m_vvv) * g

    # Midpoint normal N(1/2, 1/2) = F_u(1/2, 1/2) x F_v(1/2, 1/2) directly from the shifted grids.
    pu_mid = _eval_grid_mid_vec(pu)
    pv_mid = _eval_grid_mid_vec(pv)
    if is_rational:
        p_mid = _eval_grid_mid_vec(p_grid)
        w_mid = _eval_grid_mid_scalar(w_grid)
        wu_mid = _eval_grid_mid_scalar(wu)
        wv_mid = _eval_grid_mid_scalar(wv)
        f_mid = (p_mid[0] / w_mid, p_mid[1] / w_mid, p_mid[2] / w_mid)
        fu_mid = tuple((pu_mid[k] - wu_mid * f_mid[k]) / w_mid for k in range(3))
        fv_mid = tuple((pv_mid[k] - wv_mid * f_mid[k]) / w_mid for k in range(3))
    else:
        fu_mid = tuple(pu_mid[k] / w_min for k in range(3))
        fv_mid = tuple(pv_mid[k] / w_min for k in range(3))
    n_mid = _norm(_cross3(fu_mid, fv_mid))
    n_var = 0.5 * (n_u * float(du) + n_v * float(dv))
    s_loc = n_mid - n_var - 64.0 * math.ulp(max(1.0, n_mid, n_var, m_u * m_v))
    s_use = max(s_loc, min_s) if min_s is not None else s_loc
    n_scale = max(n_mid, m_u * m_v)
    if s_use <= 0.0 or (min_s is None and s_use <= 1e-12 * n_scale):
        return s_use, n_mid, n_u, n_v, n_scale, None
    s_safe = s_use * (1.0 - 1e-12)
    nu_b, nv_b, nuu_b, nuv_b, nvv_b = _unit_normal_bounds(n_u, n_v, n_uu, n_uv, n_vv, s_safe)
    bounds = (
        (m_u + abs_offset * nu_b) * g,
        (m_v + abs_offset * nv_b) * g,
        (m_uu + abs_offset * nuu_b) * g,
        (m_uv + abs_offset * nuv_b) * g,
        (m_vv + abs_offset * nvv_b) * g,
    )
    if not all(math.isfinite(x) for x in bounds):
        raise ValueError('GeomAbs_OffsetSurface: nonfinite derivative bound')
    return s_safe, n_mid, n_u, n_v, n_scale, bounds


class _OffsetPatchNode:
    """Dyadic sub-patch node in `_OffsetSurfaceBounds`, split lazily at `1/2`."""

    __slots__ = ('hp', 'fu0', 'fu1', 'fv0', 'fv1', 'u0', 'u1', 'v0', 'v1', 'bounds', 's_min', 'depth', 'children')

    def __init__(self, hp, fu0, fu1, fv0, fv1, bounds, s_min, depth):
        self.hp = hp
        self.fu0 = fu0
        self.fu1 = fu1
        self.fv0 = fv0
        self.fv1 = fv1
        self.u0 = float(fu0)
        self.u1 = float(fu1)
        self.v0 = float(fv0)
        self.v1 = float(fv1)
        self.bounds = bounds
        self.s_min = s_min
        self.depth = depth
        self.children = None


def _subdivide_offset_patch(hp0, u0, u1, v0, v1, is_rational, abs_offset, cancel, budget):
    half = Fraction(1, 2)
    leaves = []

    def walk(hp, ua, ub, va, vb, depth):
        _check_cancel(cancel)
        du = ub - ua
        dv = vb - va
        if _patch_corner_normal_degenerate(hp, du, dv):
            raise ValueError('GeomAbs_OffsetSurface: cannot certify positive basis normal norm (singular normal)')
        s_min, n_mid, n_u, n_v, n_scale, bounds = _patch_offset_eval(hp, du, dv, is_rational, abs_offset)
        if n_mid <= 1e-14 * max(1.0, n_scale):
            raise ValueError('GeomAbs_OffsetSurface: cannot certify positive basis normal norm (singular normal)')
        need_cert = bounds is None
        need_tight = (not need_cert) and depth < _OFFSET_SURF_TIGHTEN_DEPTH and s_min < 0.75 * n_mid
        if need_cert or need_tight:
            if depth >= _OFFSET_SURF_MAX_DEPTH or budget[0] <= 0:
                if need_cert:
                    raise ValueError(
                        'GeomAbs_OffsetSurface: cannot certify positive basis normal norm '
                        '(basis normal vanishes or becomes too small)'
                    )
            else:
                budget[0] -= 1
                if n_u * float(du) >= n_v * float(dv):
                    left, right = _split_patch_u_half(hp)
                    um = (ua + ub) * half
                    walk(left, ua, um, va, vb, depth + 1)
                    walk(right, um, ub, va, vb, depth + 1)
                else:
                    left, right = _split_patch_v_half(hp)
                    vm = (va + vb) * half
                    walk(left, ua, ub, va, vm, depth + 1)
                    walk(right, ua, ub, vm, vb, depth + 1)
                return
        leaves.append(_OffsetPatchNode(hp, ua, ub, va, vb, bounds, s_min, depth))

    walk(hp0, Fraction(u0), Fraction(u1), Fraction(v0), Fraction(v1), 0)
    return leaves


def _periodic_intervals(lo, hi, dom0, period):
    """Map `[lo, hi]` into 1 or 2 intervals inside `[dom0, dom0 + period]` when periodic."""
    if period is None:
        return ((lo, hi),), False
    if hi - lo >= period:
        return ((dom0, dom0 + period),), True
    shift = math.floor((lo - dom0) / period) * period
    a, b = lo - shift, hi - shift
    if b <= dom0 + period:
        return ((a, b),), False
    return ((a, dom0 + period), (dom0, b - period)), True


class _OffsetSurfaceBounds:
    """Certified local and global derivative bounds for `GeomAbs_OffsetSurface`
    over a B-spline or Bezier basis surface."""

    def __init__(self, leaves, is_rational, c0_u, c0_v, domain, periods, abs_offset):
        self.leaves = tuple(leaves)
        self._is_rational = is_rational
        self.c0_u = tuple(sorted(c0_u))
        self.c0_v = tuple(sorted(c0_v))
        self.domain = tuple(float(x) for x in domain)
        self.periods = periods
        self._abs_offset = abs_offset
        w = tuple(max(leaf.bounds[k] for leaf in self.leaves) for k in range(5))
        self.whole = (w[0], w[1], 0.0, 0.0, 0.0, 'lipschitz') if (self.c0_u or self.c0_v) else w

    def _ensure_children(self, node, split_u):
        if node.children is not None:
            return node.children
        half = Fraction(1, 2)
        if split_u:
            l_hp, r_hp = _split_patch_u_half(node.hp)
            um = (node.fu0 + node.fu1) * half
            specs = ((l_hp, node.fu0, um, node.fv0, node.fv1), (r_hp, um, node.fu1, node.fv0, node.fv1))
        else:
            l_hp, r_hp = _split_patch_v_half(node.hp)
            vm = (node.fv0 + node.fv1) * half
            specs = ((l_hp, node.fu0, node.fu1, node.fv0, vm), (r_hp, node.fu0, node.fu1, vm, node.fv1))
        kids = []
        for ch_hp, fu0, fu1, fv0, fv1 in specs:
            s_c, _, _, _, _, b_c = _patch_offset_eval(
                ch_hp, fu1 - fu0, fv1 - fv0, self._is_rational, self._abs_offset, min_s=node.s_min
            )
            b_use = tuple(min(b_c[k], node.bounds[k]) for k in range(5)) if b_c is not None else node.bounds
            kids.append(_OffsetPatchNode(ch_hp, fu0, fu1, fv0, fv1, b_use, max(node.s_min, s_c), node.depth + 1))
        node.children = tuple(kids)
        return node.children

    def _query_node(self, node, a, b, c, d, du, dv, kinked, limit, max_depth):
        nb = node.bounds
        if limit is not None:
            est = (
                (nb[0] * du + nb[1] * dv) / 2
                if kinked
                else (nb[2] * du * du + 2 * nb[3] * du * dv + nb[4] * dv * dv) / 8
            )
            if est <= limit:
                return nb
        span_u = node.u1 - node.u0
        span_v = node.v1 - node.v0
        can_u = span_u > 2.0 * du and (a > node.u0 or b < node.u1)
        can_v = span_v > 2.0 * dv and (c > node.v0 or d < node.v1)
        if node.depth >= max_depth or not (can_u or can_v):
            return nb
        if node.children is None:
            if can_u and can_v:
                split_u = (nb[2] * span_u * span_u) >= (nb[4] * span_v * span_v)
            else:
                split_u = can_u
            kids = self._ensure_children(node, split_u)
        else:
            kids = node.children
        acc = None
        for child in kids:
            if (child.u1 > a and child.u0 < b if b > a else child.u1 >= a and child.u0 <= b) and (
                child.v1 > c and child.v0 < d if d > c else child.v1 >= c and child.v0 <= d
            ):
                cb = self._query_node(child, a, b, c, d, du, dv, kinked, limit, max_depth)
                if acc is None:
                    acc = list(cb)
                else:
                    for k in range(5):
                        if cb[k] > acc[k]:
                            acc[k] = cb[k]
        return nb if acc is None else tuple(acc)

    def _box_bounds(self, a, b, c, d, du, dv, limit):
        du0, du1, dv0, dv1 = self.domain
        if b < du0 or a > du1 or d < dv0 or c > dv1:
            return self.whole
        a, b = max(a, du0), min(b, du1)
        c, d = max(c, dv0), min(d, dv1)
        selected = [
            leaf
            for leaf in self.leaves
            if (leaf.u1 > a and leaf.u0 < b if b > a else leaf.u1 >= a and leaf.u0 <= b)
            and (leaf.v1 > c and leaf.v0 < d if d > c else leaf.v1 >= c and leaf.v0 <= d)
        ]
        if not selected:
            selected = [leaf for leaf in self.leaves if leaf.u1 >= a and leaf.u0 <= b and leaf.v1 >= c and leaf.v0 <= d]
        if not selected:
            return self.whole
        kinked = any(a < k < b for k in self.c0_u) or any(c < k < d for k in self.c0_v)
        max_depth = max(leaf.depth for leaf in selected) + _OFFSET_SURF_LOCAL_DEPTH
        acc = [0.0, 0.0, 0.0, 0.0, 0.0]
        for leaf in selected:
            b_use = self._query_node(leaf, a, b, c, d, du, dv, kinked, limit, max_depth)
            for k in range(5):
                if b_use[k] > acc[k]:
                    acc[k] = b_use[k]
        return (acc[0], acc[1], 0.0, 0.0, 0.0, 'lipschitz') if kinked else tuple(acc)

    def local(self, u0, u1, v0, v1, limit=None):
        lo_u, hi_u = (u0, u1) if u0 <= u1 else (u1, u0)
        lo_v, hi_v = (v0, v1) if v0 <= v1 else (v1, v0)
        du, dv = hi_u - lo_u, hi_v - lo_v
        u_pieces, u_wrap = _periodic_intervals(lo_u, hi_u, self.domain[0], self.periods[0])
        v_pieces, v_wrap = _periodic_intervals(lo_v, hi_v, self.domain[2], self.periods[1])
        kinked = False
        if u_wrap and self.periods[0] is not None:
            dom0, per = self.domain[0], self.periods[0]
            tol = 4 * math.ulp(max(abs(dom0), abs(dom0 + per), per))
            kinked = kinked or any(abs(k - dom0) <= tol or abs(k - (dom0 + per)) <= tol for k in self.c0_u)
        if v_wrap and self.periods[1] is not None:
            dom0, per = self.domain[2], self.periods[1]
            tol = 4 * math.ulp(max(abs(dom0), abs(dom0 + per), per))
            kinked = kinked or any(abs(k - dom0) <= tol or abs(k - (dom0 + per)) <= tol for k in self.c0_v)
        acc = [0.0, 0.0, 0.0, 0.0, 0.0]
        for ua, ub in u_pieces:
            for va, vb in v_pieces:
                b = self._box_bounds(ua, ub, va, vb, du, dv, limit)
                if len(b) > 5 and b[5] == 'lipschitz':
                    kinked = True
                for k in range(5):
                    if b[k] > acc[k]:
                        acc[k] = b[k]
        return (acc[0], acc[1], 0.0, 0.0, 0.0, 'lipschitz') if kinked else tuple(acc)

    def clamp(self, uv):
        u, v = uv
        if self.periods[0] is None:
            u = min(max(u, self.domain[0]), self.domain[1])
        if self.periods[1] is None:
            v = min(max(v, self.domain[2]), self.domain[3])
        return (u, v)


def _rev_offset_arc_eval(hp, span, origin_f, unit_axis, abs_offset, min_s=None):
    """Certified bounds `(r_off, g_v, r_off, g_v, g_vv)` on one exact rational
    Bezier meridian arc of `Geom_OffsetSurface(Geom_SurfaceOfRevolution(...))`."""
    from ._offset_curve import _local_derivatives, _split_exact_hp

    shifted, weights, (_, n1, n2, n3), (_, w1, w2, w3) = _local_derivatives(hp, span, 3, center=True)
    w_min = min(weights)
    if w_min <= 0.0:
        raise ValueError('GeomAbs_OffsetSurface: revolution meridian weights must be positive')
    rels = [tuple(float(wp[k] / w - origin_f[k]) for k in range(3)) for wp, w in hp]
    scale_r = max((_norm(rel) for rel in rels), default=0.0)
    r_max = max((_perp_norm(rel, unit_axis) for rel in rels), default=0.0)
    r_max = r_max * (1.0 + 1e-12) + 16.0 * math.ulp(max(1.0, scale_r))
    radius = max((_norm(p) for p in shifted), default=0.0)
    radius_perp = max((_perp_norm(p, unit_axis) for p in shifted), default=0.0)

    g = 1.0 + 1e-12
    w1m = max((abs(x[0]) for x in w1), default=0.0)
    w2m = max((abs(x[0]) for x in w2), default=0.0)
    w3m = max((abs(x[0]) for x in w3), default=0.0)
    m1 = ((max(map(_norm, n1), default=0.0) + w1m * radius) / w_min) * g
    m2 = ((max(map(_norm, n2), default=0.0) + w2m * radius + 2.0 * w1m * m1) / w_min) * g
    m3 = ((max(map(_norm, n3), default=0.0) + w3m * radius + 3.0 * w2m * m1 + 3.0 * w1m * m2) / w_min) * g
    r1 = min(m1, ((max((_perp_norm(v, unit_axis) for v in n1), default=0.0) + w1m * radius_perp) / w_min) * g)
    r2 = min(
        m2,
        ((max((_perp_norm(v, unit_axis) for v in n2), default=0.0) + w2m * radius_perp + 2.0 * w1m * r1) / w_min) * g,
    )

    # N0(v) = (a x r(v)) x C'(v): |N0'| <= r1*m1 + r_max*m2, |N0''| <= r2*m1 + 2*r1*m2 + r_max*m3.
    dn1 = (r1 * m1 + r_max * m2) * g
    dn2 = (r2 * m1 + 2.0 * r1 * m2 + r_max * m3) * g

    # Exact midpoint N0(1/2) via de Casteljau.
    half = Fraction(1, 2)
    _, right = _split_exact_hp(hp, half)
    p0, w0 = right[0]
    c_mid = tuple(p0[k] / w0 for k in range(3))
    deg = len(right) - 1
    p1, w1_p = right[1]
    scale = deg * (w1_p / w0) / (span * half)
    c1_mid = tuple(float(scale * (p1[k] / w1_p - c_mid[k])) for k in range(3))
    rel_mid = tuple(float(c_mid[k] - origin_f[k]) for k in range(3))
    n_mid = _norm(_cross3(_cross3(unit_axis, rel_mid), c1_mid))

    # Endpoint singularity fast-fail.
    if min_s is None:
        for idx, idx_n, sgn in ((0, 1, 1), (len(hp) - 1, len(hp) - 2, -1)):
            pe, we = hp[idx]
            pn, wn = hp[idx_n]
            ce = tuple(pe[k] / we for k in range(3))
            sc_e = sgn * (len(hp) - 1) * (wn / we) / span
            c1_e = tuple(float(sc_e * (pn[k] / wn - ce[k])) for k in range(3))
            rel_e = tuple(float(ce[k] - origin_f[k]) for k in range(3))
            ne = _norm(_cross3(_cross3(unit_axis, rel_e), c1_e))
            if ne <= 1e-14 * max(1.0, r_max * m1):
                raise ValueError(
                    'GeomAbs_OffsetSurface: cannot certify positive revolution normal norm '
                    '(meridian meets axis or tangent vanishes)'
                )

    n_var = 0.5 * dn1 * float(span)
    s_loc = n_mid - n_var - 16.0 * math.ulp(max(1.0, n_mid, n_var))
    s_use = max(s_loc, min_s) if min_s is not None else s_loc
    n_scale = max(n_mid, r_max * m1)
    if s_use <= 0.0 or (min_s is None and s_use <= 1e-12 * n_scale):
        return s_use, n_mid, n_scale, None
    s_safe = s_use * (1.0 - 1e-12)
    u1 = dn1 / s_safe
    u2 = math.hypot(dn2 / s_safe + u1 * u1, u1 * u1)
    r_off = (r_max + abs_offset) * g
    g_v = (m1 + abs_offset * u1) * g
    g_vv = (m2 + abs_offset * u2) * g
    bounds = (r_off, g_v, r_off, g_v, g_vv)
    if not all(math.isfinite(x) for x in bounds):
        raise ValueError('GeomAbs_OffsetSurface: nonfinite revolution offset derivative bound')
    return s_safe, n_mid, n_scale, bounds


class _OffsetRevSpanNode:
    """Dyadic 1D meridian span node in `_OffsetSurfaceRevolutionBounds`, split lazily at `1/2`."""

    __slots__ = ('hp', 'fv0', 'fv1', 'v0', 'v1', 'bounds', 's_min', 'depth', 'children')

    def __init__(self, hp, fv0, fv1, bounds, s_min, depth):
        self.hp = hp
        self.fv0 = fv0
        self.fv1 = fv1
        self.v0 = float(fv0)
        self.v1 = float(fv1)
        self.bounds = bounds
        self.s_min = s_min
        self.depth = depth
        self.children = None


class _OffsetSurfaceRevolutionBounds:
    """Certified local and global derivative bounds for `GeomAbs_OffsetSurface`
    over a `GeomAbs_SurfaceOfRevolution`."""

    def __init__(self, spans, c0_knots, v_domain, v_period, origin_f, unit_axis, abs_offset):
        self.spans = tuple(spans)
        self._starts = [s.v0 for s in self.spans]
        self._ends = [s.v1 for s in self.spans]
        self.c0_knots = tuple(sorted(c0_knots))
        self.domain = (0.0, math.tau, float(v_domain[0]), float(v_domain[1]))
        self.periods = (math.tau, v_period)
        self._origin_f = origin_f
        self._unit_axis = unit_axis
        self._abs_offset = abs_offset
        w = tuple(max(s.bounds[k] for s in self.spans) for k in range(5))
        self.whole = (w[0], w[1], 0.0, 0.0, 0.0, 'lipschitz') if self.c0_knots else w

    def _ensure_children(self, node):
        if node.children is not None:
            return node.children

        half = Fraction(1, 2)
        l_hp, r_hp = _split_half_hp(node.hp)
        vm = (node.fv0 + node.fv1) * half
        kids = []
        for ch_hp, fv0, fv1 in ((l_hp, node.fv0, vm), (r_hp, vm, node.fv1)):
            s_c, _, _, b_c = _rev_offset_arc_eval(
                ch_hp, fv1 - fv0, self._origin_f, self._unit_axis, self._abs_offset, min_s=node.s_min
            )
            b_use = tuple(min(b_c[k], node.bounds[k]) for k in range(5)) if b_c is not None else node.bounds
            kids.append(_OffsetRevSpanNode(ch_hp, fv0, fv1, b_use, max(node.s_min, s_c), node.depth + 1))
        node.children = tuple(kids)
        return node.children

    def _query_node(self, node, a, b, du, dv, kinked, limit, max_depth):
        nb = node.bounds
        if limit is not None:
            est = (
                (nb[0] * du + nb[1] * dv) / 2
                if kinked
                else (nb[2] * du * du + 2 * nb[3] * du * dv + nb[4] * dv * dv) / 8
            )
            if est <= limit:
                return nb
        if (
            node.hp is None
            or node.depth >= max_depth
            or (node.v1 - node.v0) <= 2.0 * dv
            or not (a > node.v0 or b < node.v1)
        ):
            return nb
        kids = self._ensure_children(node)
        acc = None
        for child in kids:
            if child.v1 > a and child.v0 < b if b > a else child.v1 >= a and child.v0 <= b:
                cb = self._query_node(child, a, b, du, dv, kinked, limit, max_depth)
                if acc is None:
                    acc = list(cb)
                else:
                    for k in range(5):
                        if cb[k] > acc[k]:
                            acc[k] = cb[k]
        return nb if acc is None else tuple(acc)

    def _span_bounds(self, a, b, du, dv, limit):
        from bisect import bisect_left, bisect_right

        dom0, dom1 = self.domain[2], self.domain[3]
        if b < dom0 or a > dom1:
            return self.whole
        a, b = max(a, dom0), min(b, dom1)
        if b > a:
            i0 = min(bisect_right(self._ends, a), len(self.spans) - 1)
            i1 = max(i0 + 1, min(bisect_left(self._starts, b), len(self.spans)))
        else:
            i0 = min(bisect_left(self._ends, a), len(self.spans) - 1)
            i1 = i0 + 1
        kinked = any(a < k < b for k in self.c0_knots)
        selected = self.spans[i0:i1]
        max_depth = max(s.depth for s in selected) + _OFFSET_REV_LOCAL_DEPTH
        acc = [0.0, 0.0, 0.0, 0.0, 0.0]
        for node in selected:
            b_use = self._query_node(node, a, b, du, dv, kinked, limit, max_depth)
            for k in range(5):
                if b_use[k] > acc[k]:
                    acc[k] = b_use[k]
        return (acc[0], acc[1], 0.0, 0.0, 0.0, 'lipschitz') if kinked else tuple(acc)

    def local(self, u0, u1, v0, v1, limit=None):
        du = abs(u1 - u0)
        lo, hi = (v0, v1) if v0 <= v1 else (v1, v0)
        dv = hi - lo
        v_pieces, wrapped = _periodic_intervals(lo, hi, self.domain[2], self.periods[1])
        kinked = False
        if wrapped and self.periods[1] is not None:
            dom0, per = self.domain[2], self.periods[1]
            tol = 4 * math.ulp(max(abs(dom0), abs(dom0 + per), per))
            kinked = any(abs(k - dom0) <= tol or abs(k - (dom0 + per)) <= tol for k in self.c0_knots)
        acc = [0.0, 0.0, 0.0, 0.0, 0.0]
        for va, vb in v_pieces:
            b = self._span_bounds(va, vb, du, dv, limit)
            if len(b) > 5 and b[5] == 'lipschitz':
                kinked = True
            for k in range(5):
                if b[k] > acc[k]:
                    acc[k] = b[k]
        return (acc[0], acc[1], 0.0, 0.0, 0.0, 'lipschitz') if kinked else tuple(acc)

    def clamp(self, uv):
        u, v = uv
        if self.periods[1] is None:
            v = min(max(v, self.domain[2]), self.domain[3])
        return (u, v)


def _offset_revolution_bounds(adaptor, basis, offset, cancel=None):
    from OCP.GeomAbs import (
        GeomAbs_BezierCurve,
        GeomAbs_BSplineCurve,
        GeomAbs_Circle,
        GeomAbs_Ellipse,
        GeomAbs_Hyperbola,
        GeomAbs_Line,
        GeomAbs_Parabola,
    )
    from OCP.gp import gp_Pnt, gp_Vec

    origin, unit_axis = _revolution_axis(basis)
    origin_f = tuple(Fraction(c) for c in origin)
    curve = basis.BasisCurve()
    ckind = curve.GetType()
    abs_offset = abs(offset)
    v0, v1 = _finite_v_bounds(adaptor)
    half = Fraction(1, 2)

    if ckind in (GeomAbs_BezierCurve, GeomAbs_BSplineCurve):
        from ._offset_curve import _arc_to_exact_hp, _bspline_canonical_arcs, _clip_canonical_arcs

        if ckind == GeomAbs_BezierCurve:
            arc = curve.Bezier()
            k0, k1 = arc.FirstParameter(), arc.LastParameter()
            hp, is_rat = _arc_to_exact_hp(arc)
            raw_arcs = [(hp, is_rat, k0, k1)]
            v_period = None
            c0 = []
            lo_dom, hi_dom = max(k0, v0), min(k1, v1)
            if hi_dom > lo_dom and (lo_dom > k0 or hi_dom < k1):
                raw_arcs = _clip_canonical_arcs(raw_arcs, None, k0, lo_dom, hi_dom)
                v_domain = (lo_dom, hi_dom)
            else:
                v_domain = (k0, k1)
        else:
            spline = curve.BSpline()
            deg = spline.Degree()
            raw_arcs, v_period, u_first = _bspline_canonical_arcs(spline, 3)
            first_knot = 1 if v_period is not None else 2
            raw_c0 = [spline.Knot(i) for i in range(first_knot, spline.NbKnots()) if spline.Multiplicity(i) >= deg]
            c0 = [spline.Knot(i) for i in range(first_knot, spline.NbKnots()) if spline.Multiplicity(i) == deg - 1]
            if v_period is not None:
                if raw_c0:
                    raise ValueError(
                        'GeomAbs_OffsetSurface: basis revolution B-spline meridian has a C0 knot '
                        '(normal is discontinuous)'
                    )
                v_domain = (u_first, u_first + v_period)
            else:
                dom0, dom1 = spline.FirstParameter(), spline.LastParameter()
                lo_dom, hi_dom = max(dom0, v0), min(dom1, v1)
                if hi_dom > lo_dom and (lo_dom > dom0 or hi_dom < dom1):
                    raw_arcs = _clip_canonical_arcs(raw_arcs, None, dom0, lo_dom, hi_dom)
                    v_domain = (lo_dom, hi_dom)
                else:
                    v_domain = (dom0, dom1)
                if any(v_domain[0] < k < v_domain[1] for k in raw_c0):
                    raise ValueError(
                        'GeomAbs_OffsetSurface: basis revolution B-spline meridian has a C0 knot '
                        '(normal is discontinuous)'
                    )
                c0 = [k for k in c0 if v_domain[0] < k < v_domain[1]]

        spans = []
        budget = [_OFFSET_SURF_SPLIT_BUDGET]

        def subdiv(hp, a, b, depth):
            _check_cancel(cancel)
            span = b - a
            s_min, n_mid, n_scale, bounds = _rev_offset_arc_eval(hp, span, origin_f, unit_axis, abs_offset)
            if n_mid <= 1e-14 * max(1.0, n_scale):
                raise ValueError(
                    'GeomAbs_OffsetSurface: cannot certify positive revolution normal norm '
                    '(meridian meets axis or tangent vanishes)'
                )
            need_cert = bounds is None
            need_tight = (not need_cert) and depth < _OFFSET_REV_TIGHTEN_DEPTH and s_min < 0.75 * n_mid
            if need_cert or need_tight:
                if depth >= _OFFSET_REV_MAX_DEPTH or budget[0] <= 0:
                    if need_cert:
                        raise ValueError(
                            'GeomAbs_OffsetSurface: cannot certify positive revolution normal norm '
                            '(meridian meets axis or tangent vanishes)'
                        )
                else:
                    budget[0] -= 1
                    left, right = _split_half_hp(hp)
                    mid = (a + b) * half
                    subdiv(left, a, mid, depth + 1)
                    subdiv(right, mid, b, depth + 1)
                    return
            spans.append(_OffsetRevSpanNode(hp, a, b, bounds, s_min, depth))

        for hp, _rat, k0, k1 in raw_arcs:
            subdiv(hp, Fraction(k0), Fraction(k1), 0)
        return _OffsetSurfaceRevolutionBounds(spans, c0, v_domain, v_period, origin_f, unit_axis, abs_offset)

    # Analytic meridians on finite face [v0, v1].
    if ckind not in (GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse, GeomAbs_Parabola, GeomAbs_Hyperbola):
        raise ValueError(f'no parametric interpolation bound for CAD offset revolution meridian {ckind}')
    if v1 <= v0:
        raise ValueError('GeomAbs_OffsetSurface: degenerate revolution parameter interval')

    def analytic_d3(va, vb):
        if ckind == GeomAbs_Line:
            return 1.0, 0.0, 0.0
        if ckind == GeomAbs_Circle:
            rad = curve.Circle().Radius()
            if not (math.isfinite(rad) and rad > 0.0):
                raise ValueError('GeomAbs_OffsetSurface: invalid circle meridian')
            return rad, rad, rad
        if ckind == GeomAbs_Ellipse:
            rad = curve.Ellipse().MajorRadius()
            if not (math.isfinite(rad) and rad > 0.0):
                raise ValueError('GeomAbs_OffsetSurface: invalid ellipse meridian')
            return rad, rad, rad
        far = max(abs(va), abs(vb))
        if ckind == GeomAbs_Parabola:
            focal = curve.Parabola().Focal()
            if not (math.isfinite(focal) and focal > 0.0):
                raise ValueError('GeomAbs_OffsetSurface: invalid parabola meridian')
            return math.hypot(far / (2.0 * focal), 1.0), 1.0 / (2.0 * focal), 0.0
        a_rad, b_rad = curve.Hyperbola().MajorRadius(), curve.Hyperbola().MinorRadius()
        if not (math.isfinite(a_rad) and math.isfinite(b_rad) and a_rad > 0.0 and b_rad > 0.0):
            raise ValueError('GeomAbs_OffsetSurface: invalid hyperbola meridian')
        sinh, cosh = (math.sinh(far), math.cosh(far)) if far < 700 else (math.inf, math.inf)
        sp = math.hypot(a_rad * sinh, b_rad * cosh)
        ac = math.hypot(a_rad * cosh, b_rad * sinh)
        return sp, ac, sp

    spans = []
    budget = [_OFFSET_SURF_SPLIT_BUDGET]
    g = 1.0 + 1e-12

    def subdiv_analytic(a, b, depth):
        _check_cancel(cancel)
        m1, m2, m3 = analytic_d3(a, b)
        if not (math.isfinite(m1) and math.isfinite(m2) and math.isfinite(m3)):
            raise ValueError(f'no derivative bound for an endless CAD offset revolution meridian {ckind}')
        m1, m2, m3 = m1 * g, m2 * g, m3 * g
        mid = 0.5 * (a + b)
        pm, d1m = gp_Pnt(), gp_Vec()
        curve.D1(mid, pm, d1m)
        rel_mid = tuple(c - o for c, o in zip(pm.Coord(), origin))
        r_mid = _perp_norm(rel_mid, unit_axis)
        r_max = (r_mid + 0.5 * m1 * (b - a)) * g + 16.0 * math.ulp(max(1.0, _norm(pm.Coord()), _norm(origin)))
        dn1 = (m1 * m1 + r_max * m2) * g
        dn2 = (3.0 * m1 * m2 + r_max * m3) * g
        n_mid = _norm(_cross3(_cross3(unit_axis, rel_mid), d1m.Coord()))
        n_var = 0.5 * dn1 * (b - a)
        s_min = n_mid - n_var - 16.0 * math.ulp(max(1.0, n_mid, n_var))
        n_scale = max(n_mid, r_max * m1)
        need_cert = s_min <= 0.0 or s_min <= 1e-12 * n_scale
        need_tight = (not need_cert) and depth < _OFFSET_REV_TIGHTEN_DEPTH and s_min < 0.75 * n_mid
        if need_cert or need_tight:
            if depth >= _OFFSET_REV_MAX_DEPTH or budget[0] <= 0:
                if need_cert:
                    raise ValueError(
                        'GeomAbs_OffsetSurface: cannot certify positive revolution normal norm '
                        '(meridian meets axis or tangent vanishes)'
                    )
            else:
                budget[0] -= 1
                subdiv_analytic(a, mid, depth + 1)
                subdiv_analytic(mid, b, depth + 1)
                return
        s_safe = s_min * (1.0 - 1e-12)
        u1 = dn1 / s_safe
        u2 = math.hypot(dn2 / s_safe + u1 * u1, u1 * u1)
        r_off = (r_max + abs_offset) * g
        g_v = (m1 + abs_offset * u1) * g
        g_vv = (m2 + abs_offset * u2) * g
        spans.append(_OffsetRevSpanNode(None, Fraction(a), Fraction(b), (r_off, g_v, r_off, g_v, g_vv), s_safe, depth))

    subdiv_analytic(v0, v1, 0)
    return _OffsetSurfaceRevolutionBounds(spans, (), (v0, v1), None, origin_f, unit_axis, abs_offset)


def _offset_surface_bounds(adaptor, cancel=None):
    """Structured local bounds for `GeomAbs_OffsetSurface` on non-analytic bases
    (B-spline, Bezier, Extrusion, Revolution); None for analytic bases."""
    from OCP.GeomAbs import (
        GeomAbs_BezierSurface,
        GeomAbs_BSplineSurface,
        GeomAbs_Cone,
        GeomAbs_Cylinder,
        GeomAbs_Plane,
        GeomAbs_Sphere,
        GeomAbs_SurfaceOfExtrusion,
        GeomAbs_SurfaceOfRevolution,
        GeomAbs_Torus,
    )
    from OCP.GeomConvert import GeomConvert_BSplineSurfaceToBezierSurface

    local, offset = _offset_local_adaptor(adaptor)
    basis = local.BasisSurface()
    bkind = basis.GetType()
    if offset == 0.0:
        return _spline_bounds(basis, cancel=cancel)
    if bkind in (GeomAbs_Plane, GeomAbs_Cylinder, GeomAbs_Cone, GeomAbs_Sphere, GeomAbs_Torus):
        return None
    if bkind == GeomAbs_SurfaceOfExtrusion:
        from OCP.Geom import Geom_OffsetCurve
        from OCP.GeomAdaptor import GeomAdaptor_Curve
        from ._offset_curve import _OffsetExtrusionBounds, offset_curve_bounds

        u0, u1, v0, v1 = _finite_uv_box(local, 'offset extrusion')
        if v1 <= v0:
            v0, v1 = v0 - 1.0, v1 + 1.0
        else:
            v0, v1 = v0 - (v1 - v0), v1 + (v1 - v0)
        bcurve = basis.BasisCurve()
        oc = Geom_OffsetCurve(bcurve.Curve(), offset, basis.Direction())
        oc_adaptor = GeomAdaptor_Curve(oc, u0, u1)
        return _OffsetExtrusionBounds(offset_curve_bounds(oc_adaptor, 3), v0, v1)
    if bkind == GeomAbs_SurfaceOfRevolution:
        return _offset_revolution_bounds(local, basis, offset, cancel=cancel)
    if bkind == GeomAbs_BezierSurface:
        patch = basis.Bezier()
        bu0, bu1, bv0, bv1 = patch.Bounds()
        hp, is_rat = _patch_to_exact_hp(patch)
        fu0, fu1, fv0, fv1 = _finite_uv_box(local, 'offset Bezier surface')
        u_lo, u_hi = max(bu0, fu0), min(bu1, fu1)
        v_lo, v_hi = max(bv0, fv0), min(bv1, fv1)
        if not (u_hi > u_lo):
            u_lo, u_hi = bu0, bu1
        if not (v_hi > v_lo):
            v_lo, v_hi = bv0, bv1
        if u_lo > bu0 or u_hi < bu1 or v_lo > bv0 or v_hi < bv1:
            hp = _segment_patch_exact(hp, bu0, bu1, bv0, bv1, u_lo, u_hi, v_lo, v_hi)
        budget = [_OFFSET_SURF_SPLIT_BUDGET]
        leaves = _subdivide_offset_patch(hp, u_lo, u_hi, v_lo, v_hi, is_rat, abs(offset), cancel, budget)
        return _OffsetSurfaceBounds(leaves, is_rat, (), (), (u_lo, u_hi, v_lo, v_hi), (None, None), abs(offset))
    if bkind != GeomAbs_BSplineSurface:
        raise ValueError(f'no parametric interpolation bound for CAD offset surface on {bkind}')

    spline = basis.BSpline()
    periods = (
        spline.UPeriod() if spline.IsUPeriodic() else None,
        spline.VPeriod() if spline.IsVPeriodic() else None,
    )
    u_deg, v_deg = spline.UDegree(), spline.VDegree()
    u_first_k = 1 if periods[0] is not None else 2
    v_first_k = 1 if periods[1] is not None else 2
    raw_u_c0 = [spline.UKnot(i) for i in range(u_first_k, spline.NbUKnots()) if spline.UMultiplicity(i) >= u_deg]
    raw_v_c0 = [spline.VKnot(i) for i in range(v_first_k, spline.NbVKnots()) if spline.VMultiplicity(i) >= v_deg]
    c0_u = [spline.UKnot(i) for i in range(u_first_k, spline.NbUKnots()) if spline.UMultiplicity(i) == u_deg - 1]
    c0_v = [spline.VKnot(i) for i in range(v_first_k, spline.NbVKnots()) if spline.VMultiplicity(i) == v_deg - 1]
    if periods != (None, None):
        from OCP.Geom import Geom_BSplineSurface

        spline = spline.Copy()
        if not isinstance(spline, Geom_BSplineSurface):
            raise ValueError('CAD B-spline surface copy failed')
        if periods[0] is not None:
            spline.SetUNotPeriodic()
        if periods[1] is not None:
            spline.SetVNotPeriodic()
    converter = GeomConvert_BSplineSurfaceToBezierSurface(spline)
    nu, nv = converter.NbUPatches(), converter.NbVPatches()
    if nu < 1 or nv < 1:
        raise ValueError('GeomAbs_OffsetSurface: basis B-spline surface has no Bezier patches')
    uk, vk = _real_array(1, nu + 1), _real_array(1, nv + 1)
    converter.UKnots(uk)
    converter.VKnots(vk)
    uknots = [uk.Value(i) for i in range(1, nu + 2)]
    vknots = [vk.Value(i) for i in range(1, nv + 2)]

    fu0, fu1, fv0, fv1 = _finite_uv_box(local, 'offset B-spline surface')
    if periods[0] is None:
        u_lo, u_hi = max(uknots[0], fu0), min(uknots[-1], fu1)
        if not (u_hi > u_lo):
            u_lo, u_hi = uknots[0], uknots[-1]
        if any(u_lo < k < u_hi for k in raw_u_c0):
            raise ValueError('GeomAbs_OffsetSurface: basis B-spline surface has a C0 U-knot (normal is discontinuous)')
        c0_u = [k for k in c0_u if u_lo < k < u_hi]
    else:
        if raw_u_c0:
            raise ValueError('GeomAbs_OffsetSurface: basis B-spline surface has a C0 U-knot (normal is discontinuous)')
        u_lo, u_hi = uknots[0], uknots[-1]
    if periods[1] is None:
        v_lo, v_hi = max(vknots[0], fv0), min(vknots[-1], fv1)
        if not (v_hi > v_lo):
            v_lo, v_hi = vknots[0], vknots[-1]
        if any(v_lo < k < v_hi for k in raw_v_c0):
            raise ValueError('GeomAbs_OffsetSurface: basis B-spline surface has a C0 V-knot (normal is discontinuous)')
        c0_v = [k for k in c0_v if v_lo < k < v_hi]
    else:
        if raw_v_c0:
            raise ValueError('GeomAbs_OffsetSurface: basis B-spline surface has a C0 V-knot (normal is discontinuous)')
        v_lo, v_hi = vknots[0], vknots[-1]

    is_rat = bool(spline.IsURational() or spline.IsVRational())
    leaves = []
    budget = [_OFFSET_SURF_SPLIT_BUDGET]
    for i in range(1, nu + 1):
        ku0, ku1 = uknots[i - 1], uknots[i]
        if ku1 <= u_lo or ku0 >= u_hi:
            continue
        pa_u, pb_u = max(ku0, u_lo), min(ku1, u_hi)
        for j in range(1, nv + 1):
            kv0, kv1 = vknots[j - 1], vknots[j]
            if kv1 <= v_lo or kv0 >= v_hi:
                continue
            pa_v, pb_v = max(kv0, v_lo), min(kv1, v_hi)
            hp, patch_rat = _patch_to_exact_hp(converter.Patch(i, j))
            if pa_u > ku0 or pb_u < ku1 or pa_v > kv0 or pb_v < kv1:
                hp = _segment_patch_exact(hp, ku0, ku1, kv0, kv1, pa_u, pb_u, pa_v, pb_v)
            leaves.extend(
                _subdivide_offset_patch(hp, pa_u, pb_u, pa_v, pb_v, is_rat or patch_rat, abs(offset), cancel, budget)
            )
    if not leaves:
        raise ValueError('GeomAbs_OffsetSurface: face UV domain has no overlap with basis surface')
    return _OffsetSurfaceBounds(leaves, is_rat, c0_u, c0_v, (u_lo, u_hi, v_lo, v_hi), periods, abs(offset))


def _offset_surface_whole_bounds(adaptor, spline=None):
    from OCP.GeomAbs import (
        GeomAbs_Cone,
        GeomAbs_Cylinder,
        GeomAbs_Plane,
        GeomAbs_Sphere,
        GeomAbs_Torus,
    )

    local, offset = _offset_local_adaptor(adaptor)
    if spline is not None:
        return spline.whole
    basis = local.BasisSurface()
    if offset == 0.0:
        return _surface_bounds(basis)
    bkind = basis.GetType()
    g = 1.0 + 1e-12
    if bkind == GeomAbs_Plane:
        return 1.0, 1.0, 0.0, 0.0, 0.0
    if bkind == GeomAbs_Cylinder:
        cyl = basis.Cylinder()
        base_r = cyl.Radius()
        signed_offset = _signed_analytic_offset(offset, cyl.Position())
        r_eff = base_r + signed_offset
        if not (math.isfinite(base_r) and base_r > 0.0 and math.isfinite(r_eff) and r_eff > 0.0):
            raise ValueError('GeomAbs_OffsetSurface: offset cylinder radius must stay positive')
        r = r_eff * g
        return r, 1.0, r, 0.0, 0.0
    if bkind == GeomAbs_Sphere:
        sph = basis.Sphere()
        base_r = sph.Radius()
        signed_offset = _signed_analytic_offset(offset, sph.Position())
        r_eff = base_r + signed_offset
        if not (math.isfinite(base_r) and base_r > 0.0 and math.isfinite(r_eff) and r_eff > 0.0):
            raise ValueError('GeomAbs_OffsetSurface: offset sphere radius must stay positive')
        r = r_eff * g
        return r, r, r, r, r
    if bkind == GeomAbs_Cone:
        local_fn = _analytic_offset_local(local)
        v0, v1 = local.FirstVParameter(), local.LastVParameter()
        return local_fn(v0, v1)
    if bkind == GeomAbs_Torus:
        torus = basis.Torus()
        major, minor = torus.MajorRadius(), torus.MinorRadius()
        signed_offset = _signed_analytic_offset(offset, torus.Position())
        r_eff = minor + signed_offset
        if not (
            math.isfinite(major)
            and math.isfinite(minor)
            and major > 0.0
            and minor > 0.0
            and major > minor
            and math.isfinite(r_eff)
            and r_eff > 0.0
        ):
            raise ValueError('GeomAbs_OffsetSurface: offset torus requires regular basis (R > r) and r + d > 0')
        rm = r_eff * g
        total = (major + r_eff) * g
        return total, rm, total, rm, rm
    found = _offset_surface_bounds(local)
    if found is not None:
        return found.whole
    raise ValueError(f'no parametric interpolation bound for CAD offset surface on {bkind}')


def _surface_bounds(adaptor, spline=None):
    """Bounds for |Fu|, |Fv|, |Fuu|, |Fuv|, |Fvv| in world coordinates.

    `spline` is the face's `_SplineBounds` where the caller already has it."""
    ocp = _ocp_hot()

    kind = adaptor.GetType()
    if kind in (ocp.GeomAbs_BSplineSurface, ocp.GeomAbs_BezierSurface):
        return (spline or _spline_bounds(adaptor)).whole
    if kind == ocp.GeomAbs_OffsetSurface:
        return _offset_surface_whole_bounds(adaptor, spline)
    if kind == ocp.GeomAbs_Plane:
        return 1.0, 1.0, 0.0, 0.0, 0.0
    if kind == ocp.GeomAbs_Cylinder:
        r = adaptor.Cylinder().Radius()
        return r, 1.0, r, 0.0, 0.0
    if kind == ocp.GeomAbs_Cone:
        cone = adaptor.Cone()
        sine = abs(math.sin(cone.SemiAngle()))
        r = max(
            abs(cone.RefRadius() + v * math.sin(cone.SemiAngle()))
            for v in (adaptor.FirstVParameter(), adaptor.LastVParameter())
        )
        return r, 1.0, r, sine, 0.0
    if kind == ocp.GeomAbs_Sphere:
        r = adaptor.Sphere().Radius()
        return r, r, r, r, r
    if kind == ocp.GeomAbs_Torus:
        torus = adaptor.Torus()
        r = torus.MinorRadius()
        total = torus.MajorRadius() + r
        return total, r, total, r, r
    if kind == ocp.GeomAbs_SurfaceOfExtrusion:
        basis = adaptor.BasisCurve()
        if spline is not None and basis.GetType() == ocp.GeomAbs_OffsetCurve:
            return spline.whole
        speed, accel = _curve_bounds(basis, 3)
        return speed, 1.0, accel or 0.0, 0.0, 0.0, accel is None
    if kind == ocp.GeomAbs_SurfaceOfRevolution:
        rev = spline if spline is not None else _revolution_bounds(adaptor)
        if rev is not None:
            return rev.whole
        local = _analytic_revolution_local(adaptor)
        v0, v1 = _finite_v_bounds(adaptor)
        return local(v0, v1)
    raise ValueError(f'no parametric interpolation bound for CAD surface {kind}')


def _local_bounds(adaptor):
    """Second-derivative bounds over a band of v, where the face-wide ones are
    far too large: `f(v0, v1)` gives `_surface_bounds`' tuple for v0 <= v <= v1,
    or None when the face-wide bounds are used.

    The interpolation remainder at a point of a UV triangle only involves the
    second derivatives on the segments from that point to the corners, all
    inside the triangle, so bounds over the triangle's own v range are enough.
    A sphere's and a cone's u derivatives vanish towards the pole and the
    apex: face-wide bounds there ask for facets far smaller than the surface
    needs (and, bisected, for facets below the numeric resolution). A torus's
    are least on its inner side: a hub's hollow flank, face-wide, is meshed
    for the outside of a ring it has no part of.
    """
    ocp = _ocp_hot()

    kind = adaptor.GetType()
    if kind == ocp.GeomAbs_SurfaceOfRevolution:
        return _analytic_revolution_local(adaptor, allow_none=True)
    if kind == ocp.GeomAbs_OffsetSurface:
        return _analytic_offset_local(adaptor, allow_none=True)
    if kind == ocp.GeomAbs_Sphere:
        # F = C + r (cos v cos u, cos v sin u, sin v):
        # |Fu| = |Fuu| = r |cos v|, |Fuv| = r |sin v|, |Fv| = |Fvv| = r.
        r = adaptor.Sphere().Radius()

        def sphere(v0, v1):
            nearest = 0.0 if v0 <= 0 <= v1 else min(abs(v0), abs(v1))
            farthest = max(abs(v0), abs(v1))
            cosine = math.cos(nearest) if nearest < math.pi / 2 else 0.0
            sine = math.sin(farthest) if farthest < math.pi / 2 else 1.0
            return r * cosine, r, r * cosine, r * sine, r

        return sphere
    if kind == ocp.GeomAbs_Cone:
        # F = L + (R + v sin a)(cos u, sin u, 0) + v cos a Z:
        # |Fu| = |Fuu| = |R + v sin a|, |Fuv| = |sin a|, Fvv = 0.
        cone = adaptor.Cone()
        reference, sine = cone.RefRadius(), math.sin(cone.SemiAngle())

        def conical(v0, v1):
            r = max(abs(reference + v0 * sine), abs(reference + v1 * sine))
            return r, 1.0, r, abs(sine), 0.0

        return conical
    if kind == ocp.GeomAbs_Torus:
        # F = C + (R + r cos v)(cos u X + sin u Y) + r sin v Z, X, Y and Z
        # square to one another and of length one, either hand:
        # |Fu| = |Fuu| = |R + r cos v|, |Fuv| = r |sin v|, |Fv| = |Fvv| = r.
        torus = adaptor.Torus()
        major, minor = torus.MajorRadius(), torus.MinorRadius()

        def toroidal(v0, v1):
            # Between two angles a cosine is greatest and least at them, but
            # for a whole turn (1) or a half one more (-1) between; a sine is
            # greatest in size at a quarter turn and every half one on.
            def holds(first, step):
                return first + math.ceil((v0 - first) / step) * step <= v1

            c0, c1 = math.cos(v0), math.cos(v1)
            most = 1.0 if holds(0.0, math.tau) else max(c0, c1)
            least = -1.0 if holds(math.pi, math.tau) else min(c0, c1)
            sine = 1.0 if holds(math.pi / 2, math.pi) else max(abs(math.sin(v0)), abs(math.sin(v1)))
            # The rounding of the angles, never beyond the whole ring's own.
            u = min(max(abs(major + minor * most), abs(major + minor * least)) * (1.0 + 1e-12), major + minor)
            return u, minor, u, min(minor * sine * (1.0 + 1e-12), minor), minor

        return toroidal
    return None


def _interpolation_error(uv, bounds):
    # Taylor's integral remainder and barycentric interpolation cancel the
    # first derivative. Variance <= span^2/4; |covariance| <= du*dv/4.
    du = max(p[0] for p in uv) - min(p[0] for p in uv)
    dv = max(p[1] for p in uv) - min(p[1] for p in uv)
    if len(bounds) > 5 and bounds[5] == 'lipschitz':
        # A triangle across a C0 line of a spline surface. F(p) differs from
        # each corner's F by at most |Fu| |du| + |Fv| |dv|, and the mean
        # absolute deviation of barycentric weights over a span is half it.
        return (bounds[0] * du + bounds[1] * dv) / 2
    if len(bounds) > 5 and bounds[5]:
        return bounds[0] * du / 2  # C0 spline: first-derivative Lipschitz bound.
    return (bounds[2] * du * du + 2 * bounds[3] * du * dv + bounds[4] * dv * dv) / 8


def _segment_distance(p, a, b):
    """Distance in the UV plane from p to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    along = 0.0 if length2 <= 0 else min(1.0, max(0.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - a[0] - along * dx, p[1] - a[1] - along * dy)


def _trim_reach(curve):
    """`reach(t0, t1, a, b, shift)`: a bound on the distance, either way,
    between a trim's pcurve over [t0, t1] (moved by `shift`) and the chord
    a-b that stands for it in the UV mesh.

    A B-spline or Bezier pcurve is bounded by its own control polygon over
    just that span: the span is a chain of Bezier arcs, each inside the
    convex hull of its poles (weights are positive), and the distance to a
    segment is a convex function, so no point of the span is farther from the
    chord than its farthest pole. That converges quadratically to the span's
    real sag as the span shortens; a derivative bound of the whole curve does
    not (it was 50 to 400 times the real sag on imported spline trims, and
    the mesh was refined to match). The chord in turn is within that
    distance, plus the gap between its ends and the span's, of the span: the
    span is connected and joins the two ends, so every normal of the chord
    between the ends' feet meets it.

    An offset curve has its own reach (`_offset_curve.offset_trim_reach`): its
    second derivative over just that span of its basis curve's Bezier arcs,
    or the hull of those arcs' poles moved along the hull of their normals
    where that is nearer. Its bound over the whole curve is its tightest
    bend's, and held every chord of the trim to that.

    Lines, circles and ellipses keep their closed-form sag.

    ``scale``: the distance with U and V each multiplied by its own, for a surface that moves further along one than the
    other. An affine map keeps hulls and nearest ways, so all of the above holds in it."""
    ocp = _ocp_hot()

    kind = curve.GetType()
    if kind == ocp.GeomAbs_OffsetCurve:
        from ._offset_curve import offset_trim_reach

        return offset_trim_reach(curve, _segment_distance)

    speed, accel = _curve_bounds(curve, 2)
    poles = None
    if kind == ocp.GeomAbs_BSplineCurve:
        from OCP.Geom2dConvert import Geom2dConvert_BSplineCurveToBezierCurve

        spline = curve.BSpline()

        def poles(t0, t1):
            converter = Geom2dConvert_BSplineCurveToBezierCurve(spline, t0, t1, 1e-12)
            found = []
            for n in range(1, converter.NbArcs() + 1):
                arc = converter.Arc(n)
                found.extend(arc.Pole(i).Coord() for i in range(1, arc.NbPoles() + 1))
            return found

    elif kind == ocp.GeomAbs_BezierCurve:
        bezier = curve.Bezier()
        low, high = bezier.FirstParameter(), bezier.LastParameter()

        def poles(t0, t1):
            arc = bezier.Copy()
            arc.Segment((t0 - low) / (high - low), (t1 - low) / (high - low))
            return [arc.Pole(i).Coord() for i in range(1, arc.NbPoles() + 1)]

    def reach(t0, t1, a, b, shift, scale=(1.0, 1.0)):
        def put(point, by=(0.0, 0.0)):
            return (point[0] + by[0]) * scale[0], (point[1] + by[1]) * scale[1]

        a, b = put(a), put(b)
        gap = max(math.dist(node, put(curve.Value(t).Coord(), shift)) for node, t in ((a, t0), (b, t1)))
        if t1 <= t0:
            return gap
        if poles is not None:
            try:
                found = poles(t0, t1)
            except Exception:  # a span below the kernel's parametric resolution
                found = None
            if found:
                return gap + max(_segment_distance(put(point, shift), a, b) for point in found)
        return gap + max(scale) * (speed * (t1 - t0) / 2 if accel is None else accel * (t1 - t0) ** 2 / 8)

    return reach


def _check_cancel(cancel):
    if cancel is not None and cancel():
        raise ValueError('CAD surface export cancelled')


class _Triangles:
    """A face's triangles as one flat array of node ids, three per facet: `t[k]` is facet k's (a, b, c), the tuple
    the refinement wrote, at 24 bytes a facet instead of a tuple's 64 and its list slot (#574)."""

    __slots__ = ("ids",)

    def __init__(self, indices):
        self.ids = array("q")
        for triangle in indices:
            self.ids.extend(triangle)

    def __len__(self):
        return len(self.ids) // 3

    def __getitem__(self, k):
        i = 3 * k
        ids = self.ids
        return (ids[i], ids[i + 1], ids[i + 2])

    def __iter__(self):
        ids = self.ids
        for i in range(0, len(ids), 3):
            yield (ids[i], ids[i + 1], ids[i + 2])

    def set(self, k, triangle):
        self.ids[3 * k : 3 * k + 3] = array("q", triangle)


class _Nodes:
    """A face's UV nodes as two flat arrays of doubles: `n[i]` is node i's (u, v), the same floats. Node 0 is the
    kernel's unused placeholder (its nodes count from 1) and reads as None (#574)."""

    __slots__ = ("u", "v")

    def __init__(self, uv):
        self.u, self.v = array("d"), array("d")
        for point in uv:
            if point is None:
                point = (math.nan, math.nan)
            self.u.append(point[0])
            self.v.append(point[1])

    def __len__(self):
        return len(self.u)

    def __getitem__(self, i):
        return None if i == 0 else (self.u[i], self.v[i])

    def append(self, point):
        self.u.append(point[0])
        self.v.append(point[1])

    def __setitem__(self, i, point):
        self.u[i], self.v[i] = point


class _Facets:
    """The solid's facets while they are assembled, as four flat arrays (three vertices and the face): `f[k]` is
    facet k's (a, b, c, face), or None once removed (#574)."""

    __slots__ = ("a", "b", "c", "face")

    def __init__(self):
        self.a, self.b, self.c, self.face = array("q"), array("q"), array("q"), array("q")

    def __len__(self):
        return len(self.a)

    def __getitem__(self, k):
        a = self.a[k]
        return None if a < 0 else (a, self.b[k], self.c[k], self.face[k])

    def __setitem__(self, k, value):
        if value is not None:
            raise ValueError("a facet is only ever removed")
        self.a[k] = -1

    def __iter__(self):
        for k in range(len(self.a)):
            yield self[k]

    def append(self, facet):
        a, b, c, face = facet
        self.a.append(a)
        self.b.append(b)
        self.c.append(c)
        self.face.append(face)


class _FaceMesh:
    """One face's UV triangulation while it is refined.

    Triangles are counter-clockwise in UV and index the face's own nodes;
    `gid` maps a node to its vertex of the whole solid. Triangle k's edge
    slot i runs from its i-th node to the next, and `across[3k + i]` is the
    triangle on the other side of it (-1 on the face's boundary): every
    directed edge belongs to at most one triangle, so the triangle across an
    edge (a, b) is the one that owns (b, a). The boundary's directed edges,
    exactly the trims' (`_face_data` checks it), are also kept by edge
    (`edge_owner`, keyed `a << 32 | b`; a face has far fewer nodes than
    2**32), since a trim is split by its edge. Triangles, nodes and neighbours
    are flat arrays, not tuples and a map keyed by every edge (#574). `trim`
    holds the directed edges on a CAD edge: (edge id, parameter at a,
    parameter at b, pcurve, UV shift).
    """

    def __init__(self, adaptor, bounds, uv, indices, remaining, reserve, spline=None, index=0):
        self.adaptor = adaptor
        self.bounds = bounds
        self.spline = spline
        self.index = index
        self.local = _local_bounds(adaptor)
        self.uv = uv if isinstance(uv, _Nodes) else _Nodes(uv)
        self.gid = [None] * len(uv)
        self.triangles = indices if isinstance(indices, _Triangles) else _Triangles(indices)
        self.depth = array("B", bytes(len(indices)))
        owner = {}
        for k, (a, b, c) in enumerate(indices):
            owner[a << 32 | b] = owner[b << 32 | c] = owner[c << 32 | a] = k
        self.across = array("q", bytes(8 * 3 * len(indices)))
        self.edge_owner = {}
        for k, triangle in enumerate(indices):
            for i in range(3):
                a, b = triangle[i], triangle[(i + 1) % 3]
                other = owner.get(b << 32 | a)
                if other is None:
                    self.across[3 * k + i] = -1
                    self.edge_owner[a << 32 | b] = k
                else:
                    self.across[3 * k + i] = other
        self.trim = {}
        self.remaining = remaining
        self.reserve = reserve
        self.weld = 0.0
        self.clamped = 0.0
        self.kept = {}

    def limits(self, triangle):
        """Derivative bounds that hold on a triangle."""
        if self.spline is not None:
            u = [self.uv[i][0] for i in triangle]
            v = [self.uv[i][1] for i in triangle]
            return self.spline.local(min(u), max(u), min(v), max(v), self.remaining)
        if self.local is None:
            return self.bounds
        v = [self.uv[i][1] for i in triangle]
        return self.local(min(v), max(v))

    def cost(self, a, b, bounds):
        a, b = self.uv[a], self.uv[b]
        du, dv = abs(a[0] - b[0]), abs(a[1] - b[1])
        if len(bounds) > 5 and bounds[5] == 'lipschitz':
            return bounds[0] * du + bounds[1] * dv
        if len(bounds) > 5 and bounds[5]:
            return bounds[0] * du
        return bounds[2] * du * du + 2 * bounds[3] * du * dv + bounds[4] * dv * dv

    def has_edge(self, a, b):
        """Whether the boundary's directed edge (a, b) belongs to a triangle."""
        return a << 32 | b in self.edge_owner

    def slot(self, k, a, b):
        """The edge slot of triangle k that runs from a to b."""
        triangle = self.triangles[k]
        for i in range(3):
            if triangle[i] == a and triangle[(i + 1) % 3] == b:
                return i
        raise ValueError('CAD UV mesh has inconsistent edge incidence')

    def across_edge(self, k, a, b):
        """The triangle across triangle k's edge from a to b (-1: the boundary)."""
        return self.across[3 * k + self.slot(k, a, b)]

    def link(self, k, a, b, other):
        """Triangle k's edge from a to b now has `other` across it."""
        self.across[3 * k + self.slot(k, a, b)] = other

    def limits_of(self, k):
        """`limits` of facet k. A spline face's (bounds over the control
        nets of the triangle's UV box, costly) are kept until the facet is
        bisected (`split` drops them); an analytic face's are a closed form, or
        the face-wide tuple, and are recomputed rather than held, at a couple of
        hundred bytes a facet (#574)."""
        if self.spline is None:
            return self.limits(self.triangles[k])
        kept = self.kept.get(k)
        if kept is None:
            kept = self.kept[k] = self.limits(self.triangles[k])
        return kept

    def error(self, k):
        return _interpolation_error([self.uv[i] for i in self.triangles[k]], self.limits_of(k))

    def third(self, a, b):
        """The node opposite the boundary edge (a, b)."""
        triangle = self.triangles[self.edge_owner[a << 32 | b]]
        return triangle[(triangle.index(a) + 2) % 3]

    def area(self, a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def inside(self, uv):
        """`uv` on the surface's domain. A spline surface exists only there:
        a point a trim puts a hair outside it is moved onto it, which moves
        the UV mesh's boundary by that much (charged at the surface's
        first-derivative bound)."""
        if self.spline is None:
            return uv
        inside = self.spline.clamp(uv)
        if inside != uv:
            self.clamped = max(self.clamped, math.hypot(*self.bounds[:2]) * math.dist(uv, inside))
        return inside

    def node(self, uv, gid, point):
        """A new node at `uv` that is the solid's vertex `gid` at `point`.

        The facets at this node interpolate `point`, not the surface point
        F(uv): the distance between the two is part of the face's error."""
        actual = tuple(self.adaptor.Value(*uv).Coord())
        self.weld = max(self.weld, math.dist(actual, point))
        self.uv.append(uv)
        self.gid.append(gid)
        return len(self.uv) - 1

    def split(self, a, b, m, asked, k=None):
        """Bisect the triangle k that owns the directed edge (a, b) at node m:
        k becomes (a, m, c) and a new triangle (m, b, c). `k` None: (a, b) is
        on the boundary and its owner is looked up by the edge.

        The new halves' edges along (a, b) keep what was across it; a caller
        splitting the triangle across too links the four halves (`link`).
        `depth` counts the bisections a facet's own error asked for (`asked`);
        one made for a neighbour never increases a facet's UV extents."""
        if k is None:
            k = self.edge_owner.pop(a << 32 | b)
        else:
            self.edge_owner.pop(a << 32 | b, None)
        triangle = self.triangles[k]
        i = self.slot(k, a, b)
        c = triangle[(i + 2) % 3]
        beyond = self.across[3 * k + i]
        right = self.across[3 * k + (i + 1) % 3]  # across (b, c)
        left = self.across[3 * k + (i + 2) % 3]  # across (c, a)
        other = len(self.triangles)
        self.triangles.set(k, (a, m, c))
        self.triangles.ids.extend((m, b, c))
        self.across[3 * k : 3 * k + 3] = array("q", (beyond, other, left))
        self.across.extend((beyond, right, k))
        if right >= 0:
            self.link(right, c, b, other)
        else:
            self.edge_owner[b << 32 | c] = other
        if beyond < 0:
            self.edge_owner[a << 32 | m] = k
            self.edge_owner[m << 32 | b] = other
        self.kept.pop(k, None)
        self.depth[k] += asked
        self.depth.append(self.depth[k])
        return k, other

    def release(self):
        """Drop the face's UV mesh once its facets are in the solid's result;
        what the report reads (weld, clamped, reserve) is kept."""
        self.uv = self.gid = self.triangles = self.depth = self.across = self.edge_owner = self.trim = self.kept = None
        self.adaptor = self.bounds = self.spline = self.local = None


# What the export's peak memory rises by from the start of its refinement,
# per facet of the result: measured on CPython 3.12 (x86-64 Linux, #556) with
# 36 hemispherical bumps on an 80 x 80 mm plate at max_error_mm 0.005
# (922,260 facets: 589 MB, 670 bytes a facet), rounded up. It covers the face
# meshes, the solid's facet maps and the result; the caller's own copies of
# the mesh are not in it.
_BYTES_PER_FACET = 768
# Reading the CAD kernel's seed triangulation into the face meshes, per seed
# facet: measured as above at max_error_mm 0.002 (1,834,392 seed facets,
# about 220 bytes each), rounded up.
_BYTES_PER_SEED_FACET = 256
# Facets made beyond the estimate are checked against the memory available
# in blocks of an eighth of those made so far, and at least this many.
_GUARD_FACETS = 1024


def _seed_facets(faces):
    """How many facets the CAD kernel's triangulation of `faces` has."""
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location

    total = 0
    for face in faces:
        mesh = BRep_Tool.Triangulation_s(face.wrapped, TopLoc_Location())
        total += 0 if mesh is None else mesh.NbTriangles()
    return total


def _facet_estimate(meshes):
    """About how many facets the refinement makes, and the seed facets'
    error bounds over what their faces may spend (`_FacetRatios`): each seed
    facet becomes the next power of two above its ratio (a facet bisected
    twice halves its UV extents, and its bound with them)."""
    ratios = _FacetRatios()
    for mesh in meshes:
        for k in range(len(mesh.triangles)):
            ratios.add(mesh.error(k) / mesh.remaining)
    return ratios.facets(1.0), ratios


class _FacetRatios:
    """Seed facets' error-bound ratios, binned by 1/64 of a power of two."""

    def __init__(self):
        self.bins = Counter()

    def add(self, ratio):
        self.bins[math.ceil(math.log2(ratio) * 64) if ratio > 1 else None] += 1

    def facets(self, scale):
        """Facets at `scale` times the allowance: the seed's facets (fewer
        in proportion, from a coarser seed) or the power of two above each
        ratio, whichever is more."""
        total = 0.0
        for b, n in self.bins.items():
            split = 1 if b is None else 2 ** max(0, math.ceil(b / 64 - math.log2(scale)))
            total += n * max(1 / scale, split)
        return math.ceil(total)

    def scale_fitting(self, facets):
        """The least scale of the allowance at which no more than `facets`
        facets are estimated (None: none up to 1e6)."""
        low, high = 1.0, 1e6
        if self.facets(high) > facets:
            return None
        for _ in range(60):
            middle = (low * high) ** 0.5
            if self.facets(middle) > facets:
                low = middle
            else:
                high = middle
        return high


def _refuse_unless_memory_fits(facets, have, max_error_mm, fixed_error, more=False, seed=False, ratios=None):
    """Refuse the export (ValueError) when `facets` facets need more memory
    than is available now (`_resources.memory_budget`). `more`: the
    refinement has `have` facets, more than it estimated, and the next block
    must fit; `seed`: `facets` is the kernel's seed, still to be read."""
    from ._resources import memory_budget

    budget = memory_budget()
    if seed:
        need = (_BYTES_PER_FACET + _BYTES_PER_SEED_FACET) * facets
    else:
        need = _BYTES_PER_FACET * (facets - have if more else facets)
    if budget is None or need <= budget:
        return
    gib = 2**30
    if more:
        raise ValueError(
            f'CAD surface export at max_error_mm {max_error_mm:g} has made {have:,} facets, more than it '
            f'estimated, and the next {facets - have:,} need about {need / gib:.2f} GiB of memory, but only '
            f'{budget / gib:.2f} GiB is available; request a larger max_error_mm, or raise '
            'CAMLIB_MEMORY_BUDGET_BYTES'
        )
    # The allowance scales with what max_error_mm leaves after the CAD
    # tolerances and the numerical guard; without the seed's ratios (before
    # it is read) facets are taken to fall in proportion to it.
    scale = need / budget if ratios is None else ratios.scale_fitting(budget / _BYTES_PER_FACET)
    fits = math.inf if scale is None else fixed_error + (max_error_mm - fixed_error) * scale
    fits = math.ceil(fits * 1e4) / 1e4 if math.isfinite(fits) else fits
    coarser = (
        f'the finest error that fits is about max_error_mm {fits:g}'
        if fits <= 0.1
        else 'not even max_error_mm 0.1, the largest, fits: split the part'
    )
    if seed:
        raise ValueError(
            f"CAD surface export at max_error_mm {max_error_mm:g}: the CAD kernel's seed triangulation has "
            f'{facets:,} facets, and reading and refining them needs at least {need / gib:.2f} GiB of memory, '
            f'but only {budget / gib:.2f} GiB is available; {coarser}, or raise CAMLIB_MEMORY_BUDGET_BYTES'
        )
    raise ValueError(
        f'CAD surface export at max_error_mm {max_error_mm:g} needs about {facets:,} facets (estimated from '
        f"the {have:,} facets of the CAD kernel's seed triangulation and their error bounds) and about "
        f'{need / gib:.2f} GiB of memory for them, but only {budget / gib:.2f} GiB is available; {coarser}, '
        'or raise CAMLIB_MEMORY_BUDGET_BYTES'
    )


# How often a solid is seeded, each time finer, where a facet beside an edge came out thinner than the edge bows.
FINER_SEEDS = 3


class _MesherMismatch(ValueError):
    """The kernel's triangulation of a face does not match the face's trims
    (or is missing): another triangulation of the solid may."""


class _ThinFacet(ValueError):
    """A facet beside an edge is thinner than the edge bows, and its new node is too far off: a finer seed's edges bow less."""


def _is_point(ids):
    """Whether the kernel meshed a trim as one node: an edge so short that it
    merged the ends (#714: two offsets of a spline outline leave edges a few
    nanometres long). It is then a point of the face's mesh, not a side."""
    return all(i == ids[0] for i in ids)


def _trim_polygon(face, edge, curve, mesh, location, uv):
    """The mesh's node chain of one trim (`BRep_Tool.PolygonOnTriangulation`).

    A seam has two trims in its face and two chains. On a surface that closes
    without being periodic (the fillet of a full turn, as a B-spline), the
    kernel can give each trim the chain of the other, the whole surface away
    in UV: the chain whose ends lie at this trim's is the one."""
    ocp = _ocp_hot()

    chain = ocp.BRep_Tool.PolygonOnTriangulation_s(edge, mesh, location)
    if chain is None or not ocp.BRep_Tool.IsClosed_s(edge, face.wrapped):
        return chain
    other = ocp.BRep_Tool.PolygonOnTriangulation_s(ocp.TopoDS.Edge(edge.Reversed()), mesh, location)
    if other is None:
        return chain
    ends = [tuple(curve.Value(t).Coord()) for t in (curve.FirstParameter(), curve.LastParameter())]

    def apart(polygon):
        return sum(math.dist(uv[polygon.Node(i)], end) for i, end in zip((1, polygon.NbNodes()), ends))

    return other if apart(other) < apart(chain) else chain


def _face_data(face, cancel, spline=None):
    """Check UV mesh orientation/incidence and every trim's parameter chain."""
    ocp = _ocp_hot()
    BRep_Tool = ocp.BRep_Tool
    BRepAdaptor_Surface = ocp.BRepAdaptor_Surface
    BRepAdaptor_Curve2d = ocp.BRepAdaptor_Curve2d
    BRepTools_WireExplorer = ocp.BRepTools_WireExplorer
    GeomAbs_OffsetCurve = ocp.GeomAbs_OffsetCurve
    TopLoc_Location = ocp.TopLoc_Location

    adaptor = BRepAdaptor_Surface(face.wrapped)
    if spline is None:
        spline = _spline_bounds(adaptor)
    bounds = _surface_bounds(adaptor, spline)
    if not all(math.isfinite(x) and x >= 0 for x in bounds[:5]):
        raise ValueError('nonfinite CAD derivative bound')
    local = _local_bounds(adaptor)
    floor = (
        0.0 if spline is None else max(spline.domain[1] - spline.domain[0], spline.domain[3] - spline.domain[2]) / 128
    )

    def speeds(a, b, reach):
        """|F_u| and |F_v| over the UV box that holds a and b, grown by `reach`."""
        if spline is not None:
            # No finer than 1/64 of the surface: a first-derivative bound
            # over a wider box holds, and a chord is no reason to resolve
            # the control nets below it.
            reach = max(reach, floor)
            low = spline.clamp((min(a[0], b[0]) - reach, min(a[1], b[1]) - reach))
            high = spline.clamp((max(a[0], b[0]) + reach, max(a[1], b[1]) + reach))
            found = spline.local(low[0], high[0], low[1], high[1])
        elif local is not None:
            found = local(min(a[1], b[1]) - reach, max(a[1], b[1]) + reach)
        else:
            found = bounds
        return found[0], found[1]

    location = TopLoc_Location()
    mesh = BRep_Tool.Triangulation_s(face.wrapped, location)
    if mesh is None or not mesh.HasUVNodes():
        raise _MesherMismatch('CAD mesher omitted face UV nodes')
    # Read straight into flat arrays (`_Nodes`, `_Triangles`), edges counted by
    # int keys: the seed is read for every face before any is refined (#574).
    uv = _Nodes([None])
    for i in range(1, mesh.NbNodes() + 1):
        uv.append(tuple(mesh.UVNode(i).Coord()))
    if any(not (math.isfinite(uv.u[i]) and math.isfinite(uv.v[i])) for i in range(1, len(uv))):
        raise _MesherMismatch('nonfinite CAD UV mesh')
    indices = _Triangles(())
    edges = Counter()
    directions = Counter()
    for i in range(1, mesh.NbTriangles() + 1):
        if i % 1024 == 0:
            _check_cancel(cancel)
        triangle = tuple(mesh.Triangle(i).Get())
        a, b, c = (uv[j] for j in triangle)
        area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if area <= 0 or not math.isfinite(area):
            raise _MesherMismatch('CAD UV mesh has reversed/degenerate triangles')
        indices.ids.extend(triangle)
        for p, q in zip(triangle, (*triangle[1:], triangle[0])):
            edges[min(p, q) << 32 | max(p, q)] += 1
            directions[p << 32 | q] += 1
    if any(n not in (1, 2) for n in edges.values()) or any(
        n == 2 and (directions[key] != 1 or directions[(key & 0xFFFFFFFF) << 32 | key >> 32] != 1)
        for key, n in edges.items()
    ):
        raise _MesherMismatch('CAD UV mesh has inconsistent edge incidence')
    boundary = {(key >> 32, key & 0xFFFFFFFF) for key, n in edges.items() if n == 1}
    clamp_error = 0.0
    if spline is not None:
        # The mesher may put a node a hair outside a spline surface's domain
        # (it follows the pcurves, which loose CAD tolerances let stray). The
        # surface, and its control-net bounds, exist only on the domain, so
        # the node is moved onto it: 1e-4 of the span on the boundary, 1e-6
        # inside, more is refused. The move changes the UV mesh by that much,
        # charged at the first-derivative bound there; where a boundary node
        # then sits relative to its trim is measured below like any other.
        on_boundary = {i for edge in boundary for i in edge}
        low_u, high_u, low_v, high_v = spline.domain
        span = max(high_u - low_u, high_v - low_v)
        for i in range(1, len(uv)):
            inside = spline.clamp(uv[i])
            if inside != uv[i]:
                moved = math.dist(uv[i], inside)
                if moved > (1e-4 if i in on_boundary else 1e-6) * span:
                    raise _MesherMismatch(
                        f'CAD UV mesh node {uv[i]} is outside the spline surface domain '
                        f'[{low_u:g}, {high_u:g}] x [{low_v:g}, {high_v:g}]'
                    )
                clamp_error = max(clamp_error, math.hypot(*speeds(inside, inside, moved)) * moved)
                uv[i] = inside
    represented = Counter()
    trims = []
    trim_error = 0.0
    trim_segments = 0
    # The input BRep is valid; matching every topological trim once to the mesh
    # boundary retains its holes/seams. Interior edges cancel in opposite pairs.
    for wire in _face_wires(face.wrapped):
        explorer = BRepTools_WireExplorer(wire, face.wrapped)
        while explorer.More():
            _check_cancel(cancel)
            edge = explorer.Current()
            curve = BRepAdaptor_Curve2d(edge, face.wrapped)
            polygon = _trim_polygon(face, edge, curve, mesh, location, uv)
            if polygon is None or not polygon.HasParameters():
                raise _MesherMismatch('CAD trim has no mesh parameter correspondence')
            count = polygon.NbNodes()
            if count < 2:
                raise _MesherMismatch('invalid CAD trim node count')
            first, last = curve.FirstParameter(), curve.LastParameter()
            params = [polygon.Parameter(i) for i in range(1, count + 1)]
            guard = 1e-10 * max(1.0, abs(first), abs(last))
            if (
                abs(params[0] - first) > guard
                or abs(params[-1] - last) > guard
                or any(b < a for a, b in zip(params, params[1:]))
            ):
                raise _MesherMismatch('CAD trim parameter chain is incomplete')
            reach_of = _trim_reach(curve)
            by_axis = curve.GetType() != GeomAbs_OffsetCurve
            ids = [polygon.Node(i) for i in range(1, count + 1)]
            first_uv = tuple(curve.Value(params[0]).Coord())
            shift = [0.0, 0.0]
            for axis, periodic, period in (
                (0, adaptor.IsUPeriodic(), adaptor.UPeriod),
                (1, adaptor.IsVPeriodic(), adaptor.VPeriod),
            ):
                if periodic:
                    value = period()
                    shift[axis] = round((uv[ids[0]][axis] - first_uv[axis]) / value) * value
            # The chain's ends are within `guard` of the trim's: what the
            # pcurve can travel in that is part of every chord's reach.
            ends = _curve_bounds(curve, 2)[0] * (abs(params[0] - first) + abs(params[-1] - last))
            point = _is_point(ids)
            for p, q, t0, t1 in zip(ids, ids[1:], params, params[1:]):
                # A trim the kernel gave one node bounds nothing here: how far
                # it strays from that node is charged like any chord's reach.
                if not point:
                    represented[tuple(sorted((p, q)))] += 1
                reach = ends + reach_of(t0, t1, uv[p], uv[q], shift)
                along = speeds(uv[p], uv[q], reach)
                error = math.hypot(*along) * reach
                if by_axis and error > 1e-4:
                    # U is an angle and V a length on a cone or a cylinder: a chord that strays in V alone is not to be charged
                    # what the surface moves in a radian. |dF| <= |F_u| |du| + |F_v| |dv|, at most sqrt(2) of the distance with
                    # each axis in millimetres.
                    apart = ends * max(along) + reach_of(t0, t1, uv[p], uv[q], shift, along)
                    error = min(error, math.sqrt(2) * apart)
                trim_error = max(trim_error, error)
                trim_segments += 1
            trims.append((edge, curve, tuple(shift), ids, params))
            explorer.Next()
    if set(represented) != boundary or any(n != 1 for n in represented.values()):
        raise _MesherMismatch('CAD trim chains do not cover mesh boundary exactly once')
    return adaptor, bounds, uv, indices, trim_error + clamp_error, trim_segments, trims


# Tangent-cusp UV trim repair (#360).
# Written and tested against OCP 7.9.3.1 / OpenCascade 7.9.x BRepMesh
# IMeshTools stages, clearing IMeshData_Failure (on affected faces) and
# IMeshData_SelfIntersectingWire (on their wires) so FaceDiscret triangulates
# repaired faces. All IMeshData_* handles stay inside
# `_repair_model_self_intersections` before `IMeshTools_Context.Clean()`.
_MAX_CUSP_BISECTIONS_PER_FACE = 64


def _orient2d_sign(a, b, c):
    """Exact sign of orient2d(a, b, c): +1 CCW, -1 CW, 0 collinear."""
    left = (a[0] - c[0]) * (b[1] - c[1])
    right = (a[1] - c[1]) * (b[0] - c[0])
    det = left - right
    bound = 1e-12 * (abs(left) + abs(right))
    if det > bound:
        return 1
    if det < -bound:
        return -1
    exact = (Fraction(a[0]) - Fraction(c[0])) * (Fraction(b[1]) - Fraction(c[1])) - (
        Fraction(a[1]) - Fraction(c[1])
    ) * (Fraction(b[0]) - Fraction(c[0]))
    return 1 if exact > 0 else (-1 if exact < 0 else 0)


def _on_segment(p, a, b):
    return min(a[0], b[0]) <= p[0] <= max(a[0], b[0]) and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])


def _foldback(p, shared, q):
    if _orient2d_sign(p, shared, q) != 0:
        return False
    return (Fraction(p[0]) - Fraction(shared[0])) * (Fraction(q[0]) - Fraction(shared[0])) + (
        Fraction(p[1]) - Fraction(shared[1])
    ) * (Fraction(q[1]) - Fraction(shared[1])) > 0


def _segments_improperly_intersect(a, b, c, d, adjacent=False):
    """Exact test whether UV segments (a, b) and (c, d) cross or fold back."""
    if max(a[0], b[0]) < min(c[0], d[0]) or max(c[0], d[0]) < min(a[0], b[0]):
        return False
    if max(a[1], b[1]) < min(c[1], d[1]) or max(c[1], d[1]) < min(a[1], b[1]):
        return False
    for shared, p in ((a, b), (b, a)):
        if shared == c:
            return not adjacent or _foldback(p, shared, d)
        if shared == d:
            return not adjacent or _foldback(p, shared, c)
    o1 = _orient2d_sign(a, b, c)
    o2 = _orient2d_sign(a, b, d)
    o3 = _orient2d_sign(c, d, a)
    o4 = _orient2d_sign(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return True
    return (
        (o1 == 0 and _on_segment(c, a, b))
        or (o2 == 0 and _on_segment(d, a, b))
        or (o3 == 0 and _on_segment(a, c, d))
        or (o4 == 0 and _on_segment(b, c, d))
    )


def _eval_pcurve_uv(top_edge, face_shape, ori, tm, ref_t, ref_pt, skip_line=False):
    """Evaluate the 2D pcurve at `tm`, preserving any periodic UV shift."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Line
    from OCP.TopoDS import TopoDS

    adapt2d = BRepAdaptor_Curve2d(TopoDS.Edge(top_edge.Oriented(ori)), face_shape)
    if skip_line and adapt2d.GetType() == GeomAbs_Line:
        return None
    pt = list(adapt2d.Value(tm).Coord())
    surf = BRepAdaptor_Surface(face_shape)
    if surf.IsUPeriodic() or surf.IsVPeriodic():
        ref = adapt2d.Value(ref_t).Coord()
        for axis, periodic, period in ((0, surf.IsUPeriodic(), surf.UPeriod), (1, surf.IsVPeriodic(), surf.VPeriod)):
            if periodic:
                span = period()
                pt[axis] += round((ref_pt[axis] - ref[axis]) / span) * span
    return pt[0], pt[1]


def _find_uv_trim_conflict(mesh_face):
    """Return conflicting UV trim chords if `mesh_face`'s boundary is not simple."""
    from OCP.BRepTools import BRepTools

    face_shape = mesh_face.GetFace()
    outer = BRepTools.OuterWire_s(face_shape)
    wires = []
    entries = []
    for wi in range(mesh_face.WiresNb()):
        wire = mesh_face.GetWire(wi)
        segs = []
        for ei in range(wire.EdgesNb()):
            edge = wire.GetEdge(ei)
            ori = wire.GetEdgeOrientation(ei)
            pcurves = [edge.GetPCurve(pi) for pi in range(edge.PCurvesNb())]
            same = [p for p in pcurves if p.GetFace().GetFace().IsSame(face_shape)]
            pc = next((p for p in same if p.GetOrientation() == ori), same[0] if same else None)
            if pc is None or pc.ParametersNb() < 2:
                continue
            order = range(pc.ParametersNb()) if pc.IsForward() else range(pc.ParametersNb() - 1, -1, -1)
            pts = [pc.GetPoint(k).Coord() for k in order]
            prms = [pc.GetParameter(k) for k in order]
            for a_pt, b_pt, ta, tb in zip(pts, pts[1:], prms, prms[1:]):
                seg = (edge, ori, a_pt, b_pt, ta, tb)
                if a_pt == b_pt:
                    return [seg]
                entries.append(
                    (
                        min(a_pt[0], b_pt[0]),
                        max(a_pt[0], b_pt[0]),
                        min(a_pt[1], b_pt[1]),
                        max(a_pt[1], b_pt[1]),
                        wi,
                        len(segs),
                        seg,
                    )
                )
                segs.append(seg)
        wires.append((wire.GetWire().IsSame(outer), segs))
    entries.sort(key=lambda item: item[0])
    for i, (_, maxx_i, miny_i, maxy_i, wi, si, seg_i) in enumerate(entries):
        for j in range(i + 1, len(entries)):
            minx_j, _, miny_j, maxy_j, wj, sj, seg_j = entries[j]
            if minx_j > maxx_i:
                break
            if maxy_i < miny_j or maxy_j < miny_i:
                continue
            adjacent = wi == wj and abs(si - sj) in (1, len(wires[wi][1]) - 1)
            if _segments_improperly_intersect(seg_i[2], seg_i[3], seg_j[2], seg_j[3], adjacent):
                return [seg_i, seg_j]
    for is_outer, segs in wires:
        if segs:
            area = sum(Fraction(s[2][0]) * Fraction(s[3][1]) - Fraction(s[2][1]) * Fraction(s[3][0]) for s in segs)
            if (area > 0) != is_outer or area == 0:
                return segs
    return None


def _bisect_model_edge(edge, t0, t1):
    """Insert the CAD edge's mid-parameter node in every face of `edge`.

    Returns None on success or a short reason string if insertion is refused.
    """
    low, high = (t0, t1) if t0 <= t1 else (t1, t0)
    tm = 0.5 * (low + high)
    if not (low < tm < high):
        return 'below edge parameter resolution'
    if edge.GetDegenerated():
        return 'edge is degenerated, so a shared node cannot be inserted'
    if not edge.GetSameParam() or not edge.GetSameRange():
        return 'edge is not SameParameter/SameRange, so a shared node cannot be inserted'

    def slot(seq):
        for k in range(seq.ParametersNb() - 1):
            if {seq.GetParameter(k), seq.GetParameter(k + 1)} == {low, high}:
                return k + 1
        return None

    curve3d = edge.GetCurve()
    pos3 = slot(curve3d)
    if pos3 is None:
        return '3D edge discretization slot not found for shared node insertion'
    pcurves = []
    for j in range(edge.PCurvesNb()):
        pc = edge.GetPCurve(j)
        pos2 = slot(pc)
        if pos2 is None:
            return '2D pcurve discretization slot not found for shared node insertion'
        pcurves.append((pc, pos2))
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.gp import gp_Pnt2d

    top_edge = edge.GetEdge()
    pt3d = BRepAdaptor_Curve(top_edge).Value(tm)
    inserts = []
    for pc, pos2 in pcurves:
        ref_pt = pc.GetPoint(pos2 - 1).Coord()
        u, v = _eval_pcurve_uv(
            top_edge, pc.GetFace().GetFace(), pc.GetOrientation(), tm, pc.GetParameter(pos2 - 1), ref_pt
        )
        inserts.append((pc, pos2, gp_Pnt2d(u, v)))
    curve3d.InsertPoint(pos3, pt3d, tm)
    for pc, pos2, pt2d in inserts:
        pc.InsertPoint(pos2, pt2d, tm)
    return None


def _repair_model_self_intersections(model, faces, cancel, max_bisections=None):
    """Bisect self-intersecting UV trim chords in `model` until every face is
    simple, or return `(bisections, face_index_or_None, reason)`."""
    import OCP.IMeshData as imd

    cap = _MAX_CUSP_BISECTIONS_PER_FACE if max_bisections is None else max_bisections
    face_count = model.FacesNb()
    dirty = set(range(face_count))
    per_face = Counter()
    bisections = 0

    def refuse(face_shape, detail):
        idx = next((i for i, face in enumerate(faces) if face.wrapped.IsSame(face_shape)), None)
        return bisections, idx, f'UV trim polygon self-intersects (tangent cusp){detail}'

    while dirty:
        _check_cancel(cancel)
        fi = min(dirty)
        mesh_face = model.GetFace(fi)
        conflict = _find_uv_trim_conflict(mesh_face)
        if conflict is None:
            dirty.remove(fi)
            continue
        face_shape = mesh_face.GetFace()
        if per_face[fi] >= cap:
            return refuse(face_shape, f' after {cap} edge bisections')
        candidates = []
        for seg in conflict:
            edge, ori, a, b, ta, tb = seg
            if edge.GetDegenerated():
                continue
            mid = _eval_pcurve_uv(edge.GetEdge(), face_shape, ori, 0.5 * (ta + tb), ta, a, skip_line=True)
            if mid is None:
                continue
            # Prefer a chord bowing into the face (mid on the right of a->b):
            # bisecting it widens a tangent cusp rather than tightening it.
            bow = 1 if _orient2d_sign(a, b, mid) < 0 else 0
            candidates.append((bow, math.dist(a, b), abs(tb - ta), seg))
        if not candidates:
            return refuse(face_shape, ' on straight edges')
        edge, _, _, _, ta, tb = max(candidates, key=lambda item: item[:3])[3]
        err = _bisect_model_edge(edge, ta, tb)
        if err is not None:
            return refuse(face_shape, f': {err}')
        bisections += 1
        per_face[fi] += 1
        for j in range(edge.PCurvesNb()):
            affected = edge.GetPCurve(j).GetFace()
            affected.UnsetStatus(imd.IMeshData_Failure)
            for wi in range(affected.WiresNb()):
                affected.GetWire(wi).UnsetStatus(imd.IMeshData_SelfIntersectingWire)
            aff_shape = affected.GetFace()
            for k in range(face_count):
                if model.GetFace(k).GetFace().IsSame(aff_shape):
                    dirty.add(k)
                    break
    return bisections, None, None


def _mesh_solid_with_cusp_repair(shape, faces, deflection, interior_deflection, cancel):
    """Run BRepMesh stages, bisecting self-intersecting UV trim chords before
    face triangulation (#360)."""
    ctx = None
    try:
        import OCP.BRepMesh as bm
        from OCP.BRepTools import BRepTools
        from OCP.IMeshTools import IMeshTools_Context, IMeshTools_Parameters
        from OCP.Message import Message_ProgressRange

        BRepTools.Clean_s(shape.wrapped)
        ctx = IMeshTools_Context()
        ctx.SetShape(shape.wrapped)
        params = ctx.ChangeParameters()
        params.Deflection = deflection
        params.DeflectionInterior = interior_deflection
        params.Angle = 0.5
        params.AngleInterior = 1.0
        params.MinSize = max(1e-7, deflection * IMeshTools_Parameters.RelMinSize_s())
        params.Relative = False
        params.InParallel = False
        ctx.SetModelBuilder(bm.BRepMesh_ModelBuilder())
        ctx.SetEdgeDiscret(bm.BRepMesh_EdgeDiscret())
        ctx.SetModelHealer(bm.BRepMesh_ModelHealer())
        ctx.SetPreProcessor(bm.BRepMesh_ModelPreProcessor())
        ctx.SetFaceDiscret(bm.BRepMesh_FaceDiscret(bm.BRepMesh_MeshAlgoFactory()))
        ctx.SetPostProcessor(bm.BRepMesh_ModelPostProcessor())
        pre = (('BuildModel', ctx.BuildModel), ('DiscretizeEdges', ctx.DiscretizeEdges), ('HealModel', ctx.HealModel))
        for stage, call in pre:
            if not call():
                return 0, None, f'BRepMesh {stage} failed during tangent cusp repair'
        bisections, failed_face, reason = _repair_model_self_intersections(ctx.GetModel(), faces, cancel)
        if reason is not None or bisections == 0:
            return bisections, failed_face, reason
        post = (
            ('PreProcessModel', ctx.PreProcessModel),
            ('DiscretizeFaces', lambda: ctx.DiscretizeFaces(Message_ProgressRange())),
            ('PostProcessModel', ctx.PostProcessModel),
        )
        for stage, call in post:
            if not call():
                return bisections, None, f'BRepMesh {stage} failed during tangent cusp repair'
        return bisections, None, None
    except (ImportError, AttributeError) as error:
        message = f'tangent cusp repair unavailable on this OCP version ({error})'
        error.__traceback__ = None
        return 0, None, message
    finally:
        if ctx is not None and hasattr(ctx, 'Clean'):
            ctx.Clean()


def _divide_at_c0(shape):
    """The solid with every face that is only C0 along a line divided there
    into C1 faces, and how many faces that added: a B-spline face with a
    knot of full multiplicity, or the extrusion of a B-spline curve with one.

    A second-derivative bound needs a C1 surface; across a C0 line only the
    first derivatives bound a facet, which takes facets as small as the error
    itself, over the whole face where the surface is an extrusion. The
    kernel's shape upgrade (ShapeUpgrade_ShapeDivideContinuity, the Open
    CASCADE tool for handing C0 geometry to formats and algorithms that need
    C1) splits such a face along the line into faces that share the new
    edge, each on its own segment of the surface, so the pieces are meshed
    like any other faces of the solid. It is not trusted: a C0 line it
    leaves inside a face is still bounded from first derivatives
    (`_SplineBounds.local`, `_surface_bounds`), and the result is meshed and
    checked for closure like any input. Solids without such faces are
    returned as they are."""
    import cadquery as cq
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import (
        GeomAbs_BSplineCurve,
        GeomAbs_BSplineSurface,
        GeomAbs_C1,
        GeomAbs_SurfaceOfExtrusion,
        GeomAbs_SurfaceOfRevolution,
    )
    from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideContinuity

    def kinked(face):
        adaptor = BRepAdaptor_Surface(face.wrapped)
        if adaptor.GetType() == GeomAbs_BSplineSurface:
            spline = adaptor.BSpline()
            return any(spline.UMultiplicity(i) >= spline.UDegree() for i in range(2, spline.NbUKnots())) or any(
                spline.VMultiplicity(i) >= spline.VDegree() for i in range(2, spline.NbVKnots())
            )
        if adaptor.GetType() in (GeomAbs_SurfaceOfExtrusion, GeomAbs_SurfaceOfRevolution):
            basis = adaptor.BasisCurve()
            if basis.GetType() == GeomAbs_BSplineCurve:
                spline = basis.BSpline()
                first_knot = 1 if spline.IsPeriodic() else 2
                return any(spline.Multiplicity(i) >= spline.Degree() for i in range(first_knot, spline.NbKnots()))
        return False

    faces = shape.Faces()
    if not any(kinked(face) for face in faces):
        return shape, 0
    divide = ShapeUpgrade_ShapeDivideContinuity(shape.wrapped)
    divide.SetSurfaceCriterion(GeomAbs_C1)
    if not divide.Perform():
        return shape, 0
    result = cq.Shape.cast(divide.Result())
    return result, len(result.Faces()) - len(faces)


# A sphere face is put on a sphere with its axis turned only when the face lies
# within this angle of a hemisphere about its pole (its trims at least this far
# above the equator): the turned poles are then at least this far off it.
_POLE_MARGIN_RAD = math.radians(10)
# The most samples a turned face's pcurve is interpolated through (#583).
_POLE_PCURVE_SAMPLES = 1 << 17


def _sphere_pcurve(edge, sphere, tolerance, cancel):
    """A pcurve of `edge` on `sphere` (a gp_Sphere) and a bound on how far it
    lies from the edge: the C2 cubic through the exact sphere parameters of
    the edge's points at its own parameters (so that the pcurve and the edge
    curve correspond at every parameter, OpenCascade's same-parameter
    tolerance), with as many samples as that bound needs to be within
    `tolerance`. None where `_POLE_PCURVE_SAMPLES` do not reach it.

    The bound, per span [t0, t1] between samples: g(t) = S(p(t)) - C(t) is
    C2 there, so |g| <= max(|g(t0)|, |g(t1)|) + max|g''| (t1 - t0)^2 / 8
    (linear interpolation's remainder). With w = p' and S the sphere of
    radius r, |S_uu|, |S_uv|, |S_vv|, |S_u|, |S_v| <= r, so
    |g''| <= r (|w_u| + |w_v|)^2 + r (|p''_u| + |p''_v|) + |C''|
          <= 2 r |w|^2 + sqrt(2) r |p''| + |C''|,
    with |w| and |p''| from the convex hulls of the span's Bezier
    derivatives (`_bezier_bounds`) and |C''| from the edge curve's
    (`_curve_bounds`). The edge's tolerance becomes this bound, which the
    export charges as CAD tolerance like any other."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.ElSLib import ElSLib
    from OCP.Geom import Geom_SphericalSurface
    from OCP.Geom2dAPI import Geom2dAPI_Interpolate
    from OCP.Geom2dConvert import Geom2dConvert_BSplineCurveToBezierCurve
    from OCP.gp import gp_Pnt2d

    try:
        from OCP.TColgp import TColgp_HArray1OfPnt2d as Points
        from OCP.TColStd import TColStd_HArray1OfReal as Reals
    except ImportError:  # OCP 8 moved collection aliases.
        from OCP.collections import HArray1_double as Reals, HArray1_gp_Pnt2d as Points

    curve = BRepAdaptor_Curve(edge)
    t0, t1 = curve.FirstParameter(), curve.LastParameter()
    accel = _curve_bounds(curve, 3)[1]
    if accel is None or not t0 < t1:
        return None, None
    radius = sphere.Radius()
    surface = Geom_SphericalSurface(sphere.Position(), radius)
    count = 64
    while count <= _POLE_PCURVE_SAMPLES:
        _check_cancel(cancel)
        params = [t0 + (t1 - t0) * k / count for k in range(count + 1)]
        params[-1] = t1
        uv = []
        for t in params:
            u, v = ElSLib.Parameters_s(sphere, curve.Value(t))
            if uv:  # continuous in u (the face is far from the seam: no wrap)
                u += round((uv[-1][0] - u) / math.tau) * math.tau
            uv.append((u, v))
        nodes, values = Points(1, count + 1), Reals(1, count + 1)
        for k, ((u, v), t) in enumerate(zip(uv, params), 1):
            nodes.SetValue(k, gp_Pnt2d(u, v))
            values.SetValue(k, t)
        interpolate = Geom2dAPI_Interpolate(nodes, values, False, 1e-12)
        interpolate.Perform()
        if not interpolate.IsDone():
            return None, None
        spline = interpolate.Curve()
        arcs = Geom2dConvert_BSplineCurveToBezierCurve(spline)
        if spline.IsRational() or arcs.NbArcs() != count:
            return None, None
        bound = 0.0
        for k in range(count):
            speed, second = _bezier_bounds(arcs.Arc(k + 1), params[k + 1] - params[k])
            ends = max(surface.Value(*uv[j]).Distance(curve.Value(params[j])) for j in (k, k + 1))
            most = 2 * radius * speed * speed + math.sqrt(2) * radius * second + accel
            bound = max(bound, ends + most * (params[k + 1] - params[k]) ** 2 / 8)
        if bound <= tolerance:
            return spline, bound
        count *= 2
    return None, None


_POLE_CAP_RAD = math.radians(45)


def _split_sphere_caps(shape, cancel):
    """The solid with each sphere face that holds a pole and reaches its
    equator (a hemisphere, a whole sphere) cut along the circle of latitude
    45 degrees from that pole, so that the pole is on a cap that can be
    turned (`_turn_sphere_poles_off`) and the rest is a band with no pole on
    it (#599). Returns the solid, how many circles were cut, and why any
    face was left whole.

    The circle is the face's exact section with the plane square to the
    sphere's axis there, an edge of the solid like any other (its tolerance
    is charged as CAD tolerance). Nothing else changes: the split solid is
    checked (valid, the same volume, the same sphere area) before it
    replaces the original."""
    import cadquery as cq
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.BRepFeat import BRepFeat_SplitShape
    from OCP.BRepTools import BRepTools
    from OCP.GeomAbs import GeomAbs_Sphere
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pln, gp_Pnt

    def sphere_area(solid):
        return sum(
            face.Area() for face in solid.Faces() if BRepAdaptor_Surface(face.wrapped).GetType() == GeomAbs_Sphere
        )

    splitter = BRepFeat_SplitShape(shape.wrapped)
    cut, notes = 0, []
    for index, face in enumerate(shape.Faces()):
        _check_cancel(cancel)
        adaptor = BRepAdaptor_Surface(face.wrapped)
        if adaptor.GetType() != GeomAbs_Sphere:
            continue
        _, _, v0, v1 = BRepTools.UVBounds_s(face.wrapped)
        north, south = v1 >= math.pi / 2 - 1e-12, v0 <= -math.pi / 2 + 1e-12
        if not (north or south) or not (north and south or (v0 if north else -v1) < _POLE_MARGIN_RAD):
            continue
        sphere = adaptor.Sphere()
        centre, axis, radius = sphere.Location(), sphere.Position().Direction(), sphere.Radius()
        where = f'sphere face {index} (radius {radius:g} mm)'
        for sign in ([1] if north else []) + ([-1] if south else []):
            height = sign * radius * math.sin(_POLE_CAP_RAD)
            plane = gp_Pln(
                gp_Pnt(centre.X() + axis.X() * height, centre.Y() + axis.Y() * height, centre.Z() + axis.Z() * height),
                axis,
            )
            try:
                section = BRepAlgoAPI_Section(face.wrapped, plane, False)
                section.ComputePCurveOn1(True)
                section.Approximation(False)
                section.Build()
                edges = []
                explorer = TopExp_Explorer(section.Shape(), TopAbs_EDGE) if section.IsDone() else None
                while explorer is not None and explorer.More():
                    edges.append(TopoDS.Edge(explorer.Current()))
                    explorer.Next()
                if not edges:
                    raise ValueError('no section')
                for edge in edges:
                    splitter.Add(edge, face.wrapped)
            except Exception:
                notes.append(f'{where} could not be cut along its circle 45 degrees from its pole')
                continue
            cut += 1
    if not cut:
        return shape, 0, notes
    failed = notes + ['the solid with its sphere faces cut 45 degrees from their poles did not check: left whole']
    try:
        splitter.Build()
        result = cq.Shape.cast(splitter.Shape())
    except Exception:
        return shape, 0, failed
    if not isinstance(shape, cq.Compound) and isinstance(result, cq.Compound) and len(result.Solids()) == 1:
        result = result.Solids()[0]
    before = sphere_area(shape)
    if (
        not result.isValid()
        or len(result.Faces()) <= len(shape.Faces())
        or abs(result.Volume() - shape.Volume()) > 1e-6 * max(1.0, abs(shape.Volume()))
        or abs(sphere_area(result) - before) > 1e-6 * max(1.0, before)
    ):
        return shape, 0, failed
    return result, cut, notes


def _loops_of(edges):
    """The edges of a wire, in its order but without some of them, as closed loops: each edge goes on at the vertex the
    one before it ends at. None where they do not close."""
    from OCP.TopExp import TopExp

    left, loops = list(edges), []
    while left:
        loop = [left.pop(0)]
        while not TopExp.LastVertex_s(loop[-1], True).IsSame(TopExp.FirstVertex_s(loop[0], True)):
            end = TopExp.LastVertex_s(loop[-1], True)
            on = next((i for i, edge in enumerate(left) if TopExp.FirstVertex_s(edge, True).IsSame(end)), None)
            if on is None:
                return None
            loop.append(left.pop(on))
        loops.append(loop)
    return loops


def _turn_sphere_poles_off(shape, max_error_mm, cancel):
    """The solid with each sphere face that holds one of its sphere's poles
    put on the same sphere with its axis turned a quarter turn, so that
    neither pole nor the seam is on the face (#583, #585). A face that
    reaches its equator is first cut into a cap round its pole and the rest
    (`_split_sphere_caps`). Returns the solid, how many faces were turned,
    why any face that holds a pole was not, and how many circles were cut.

    At a pole the sphere's parameter lines meet: there |F_uv| is r, so the
    facets the parametric bound proves are a fan of slivers narrower than a
    thousandth of a millimetre (1,244 at the top of an 80 mm cap), which no
    later operation should have to handle. The same face on a sphere whose
    axis is turned away has no such point. Only the parametrization changes:
    the face is the same region of the same sphere, bounded by the same
    edges, each given a pcurve on the turned sphere with its own bound
    (`_sphere_pcurve`), which the export charges as CAD tolerance. The face
    is checked (valid, its area, the solid's validity and volume) before it
    replaces the original; a face that cannot be turned (one that reaches
    the equator, or a check fails) keeps its pole and is reported."""
    import cadquery as cq
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepTools import BRepTools, BRepTools_ReShape, BRepTools_WireExplorer
    from OCP.Geom import Geom_SphericalSurface
    from OCP.GeomAbs import GeomAbs_Sphere
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Ax3

    def area(face):
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props, 1e-9)
        return props.Mass()

    shape, cut, kept = _split_sphere_caps(shape, cancel)
    reshape = BRepTools_ReShape()
    turned = 0
    for index, face in enumerate(shape.Faces()):
        _check_cancel(cancel)
        adaptor = BRepAdaptor_Surface(face.wrapped)
        if adaptor.GetType() != GeomAbs_Sphere:
            continue
        u0, u1, v0, v1 = BRepTools.UVBounds_s(face.wrapped)
        north, south = v1 >= math.pi / 2 - 1e-12, v0 <= -math.pi / 2 + 1e-12
        if not north and not south:
            continue
        where = f'sphere face {index} (radius {adaptor.Sphere().Radius():g} mm)'
        if north and south:
            kept.append(f'{where} holds both poles of its sphere')
            continue
        if (v0 if north else -v1) < _POLE_MARGIN_RAD:
            kept.append(
                f'{where} reaches within {math.degrees(_POLE_MARGIN_RAD):g} degrees of its equator '
                '(a hemisphere or more): no turn of its axis puts both poles off it'
            )
            continue
        sphere = adaptor.Sphere()
        position = sphere.Position()
        # The new axis is square to the old one, and the new seam (u = 0)
        # runs through the old opposite pole: the face, within 80 degrees of
        # its pole, is at least 10 degrees from the new poles and 90 from
        # the new seam.
        axis = position.Direction()
        sphere.SetPosition(gp_Ax3(sphere.Location(), position.XDirection(), axis.Reversed() if north else axis))
        surface = Geom_SphericalSurface(sphere.Position(), sphere.Radius())
        wires, curves, failed = [], [], None
        # The outer loop first (the face is made from it and the others are
        # added as its holes); OpenCascade lists a face's loops in no order.
        outer = BRepTools.OuterWire_s(face.wrapped)
        first = 0  # how many of `wires` are of the outer one
        for wire in sorted(_face_wires(face.wrapped), key=lambda w: not w.IsSame(outer)):
            explorer = BRepTools_WireExplorer(wire, face.wrapped)
            edges = []
            while explorer.More():
                edge = explorer.Current()
                # The pole's degenerated edge and the seam are the old
                # parametrization's, not the face's boundary.
                if not BRep_Tool.Degenerated_s(edge) and not BRep_Tool.IsClosed_s(edge, face.wrapped):
                    spline, bound = _sphere_pcurve(edge, sphere, 1e-3 * max_error_mm, cancel)
                    if spline is None:
                        failed = 'no pcurve within a thousandth of the requested error'
                    curves.append((edge, spline, bound))
                    edges.append(edge)
                explorer.Next()
            # Where the pole is on the boundary (a slot that ends at the top
            # of a dome) the seam joins what are two loops without it.
            loops = _loops_of(edges)
            for loop in loops or [edges]:
                builder = BRepBuilderAPI_MakeWire()
                for edge in loop:
                    builder.Add(edge)
                if not builder.IsDone():
                    failed = 'its boundary does not close without the seam'
                    break
                # The loop as the face holds it: a reversed loop's edges run
                # the other way round it.
                made = builder.Wire()
                wires.append(TopoDS.Wire(made.Reversed()) if wire.Orientation() == TopAbs_REVERSED else made)
            if failed is not None:
                break
            first = first or len(wires)
        if failed is None and not wires:
            failed = 'it has no boundary besides the seam'
        if failed is not None:
            kept.append(f'{where} keeps its pole: {failed}')
            continue

        def build(loops):
            maker = BRepBuilderAPI_MakeFace(surface, loops[0], True)
            for loop in loops[1:]:
                maker.Add(loop)
            if not maker.IsDone():
                return None
            made = maker.Face()
            builder = BRep_Builder()
            for edge, spline, bound in curves:
                builder.UpdateEdge(edge, spline, made, max(bound, BRep_Tool.Tolerance_s(edge)))
            return made

        before = area(face.wrapped)

        def checked(loops):
            made = build(loops)
            # The area is integrated numerically on each parametrization, to
            # about 1e-5 of it; the other side of the sphere, or a hole
            # taken as material (#599: a slot through a dome), differs by
            # far more.
            if (
                made is None
                or area(made) < 0
                or not BRepCheck_Analyzer(made).IsValid()
                or abs(area(made) - abs(before)) > 1e-3 * abs(before)
            ):
                return None
            return made

        def flip(loop):
            return TopoDS.Wire(loop.Reversed())

        # On the turned sphere the same loops may bound the other side of
        # it (all reversed), and which way a hole's loop runs against the
        # outer one is the old parametrization's: each way round is tried,
        # and only a face that checks replaces the original.
        # Of loops the seam had joined either may be the outer one.
        ways = []
        for k in range(first):
            around, holes = wires[k], wires[:k] + wires[k + 1 :]
            ways += [[around, *holes], [flip(loop) for loop in (around, *holes)]]
            if holes:
                ways += [[around] + [flip(loop) for loop in holes], [flip(around)] + holes]
        rebuilt = next((made for made in map(checked, ways) if made is not None), None)
        if rebuilt is None:
            kept.append(f'{where} keeps its pole: the face on the turned sphere did not check')
            continue
        if face.wrapped.Orientation() == TopAbs_REVERSED:
            rebuilt = TopoDS.Face(rebuilt.Reversed())
        reshape.Replace(face.wrapped, rebuilt)
        turned += 1
    if not turned:
        return shape, 0, kept, cut
    result = cq.Shape.cast(reshape.Apply(shape.wrapped))
    if not result.isValid() or abs(result.Volume() - shape.Volume()) > 1e-6 * max(1.0, abs(shape.Volume())):
        return shape, 0, kept + ['the solid with its sphere faces turned did not check: all kept their poles'], cut
    return result, turned, kept, cut


def _straighten_line_pcurve(curve, first, last, axis, target):
    """Straighten a 2D line pcurve on [first, last] to constant `target` on `axis`.
    Returns `(new_curve, du, dv, hull_points)` before numerical guard inflation."""
    from OCP.Geom2d import Geom2d_Line
    from OCP.gp import gp_Dir2d, gp_Pnt2d

    p0 = curve.Value(first).Coord()
    p1 = curve.Value(last).Coord()
    other = 1 - axis
    sign = 1.0 if p1[other] >= p0[other] else -1.0
    mid_other = 0.5 * (p0[other] + p1[other]) - sign * 0.5 * (first + last)
    if axis == 0:
        origin = gp_Pnt2d(target, mid_other)
        direction = gp_Dir2d(0.0, sign)
    else:
        origin = gp_Pnt2d(mid_other, target)
        direction = gp_Dir2d(sign, 0.0)
    new_curve = Geom2d_Line(origin, direction)
    q0 = new_curve.Value(first).Coord()
    q1 = new_curve.Value(last).Coord()
    du = max(abs(q0[0] - p0[0]), abs(q1[0] - p1[0]))
    dv = max(abs(q0[1] - p0[1]), abs(q1[1] - p1[1]))
    return new_curve, du, dv, (p0, p1, q0, q1)


def _straighten_spline_pcurve(curve, first, last, axis, target, is_bspline):
    """Snap poles of a 2D B-spline or Bezier pcurve on [first, last] to `target` on `axis`.
    Returns `(new_curve, du, dv, hull_points)` before guard inflation, or None if invalid."""
    from OCP.Geom2d import Geom2d_BezierCurve, Geom2d_BSplineCurve
    from OCP.gp import gp_Pnt2d

    raw = curve.BSpline() if is_bspline else curve.Bezier()
    new_curve = raw.Copy()
    if not isinstance(new_curve, Geom2d_BSplineCurve if is_bspline else Geom2d_BezierCurve):
        return None
    if is_bspline and new_curve.IsPeriodic():
        new_curve.SetNotPeriodic()
    low = new_curve.FirstParameter()
    high = new_curve.LastParameter()
    if first < low or last > high:
        return None
    if is_bspline and (first > low + 1e-12 or last < high - 1e-12):
        new_curve.Segment(first, last)
    pole_count = new_curve.NbPoles()
    if pole_count < 2 or any(new_curve.Weight(i) <= 0 for i in range(1, pole_count + 1)):
        return None
    poles = [new_curve.Pole(i).Coord() for i in range(1, pole_count + 1)]
    delta = max(abs(p[axis] - target) for p in poles)
    snapped = [(target, v) if axis == 0 else (u, target) for u, v in poles]
    for i, point in enumerate(snapped, 1):
        new_curve.SetPole(i, gp_Pnt2d(*point))
    if axis == 0:
        return new_curve, delta, 0.0, poles + snapped
    return new_curve, 0.0, delta, poles + snapped


def _pcurve_straighten(curve, first, last, axis, target):
    """Straighten a 2D pcurve on [first, last] to constant `target` on `axis`.
    Returns `(new_curve, du, dv, (u0, u1, v0, v1))`, or None if unsupported or unbounded."""
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_Line

    kind = curve.GetType()
    if kind == GeomAbs_Line:
        result = _straighten_line_pcurve(curve, first, last, axis, target)
    elif kind in (GeomAbs_BSplineCurve, GeomAbs_BezierCurve):
        result = _straighten_spline_pcurve(curve, first, last, axis, target, kind == GeomAbs_BSplineCurve)
    else:
        return None
    if result is None:
        return None
    new_curve, du, dv, points = result
    u0 = min(p[0] for p in points)
    u1 = max(p[0] for p in points)
    v0 = min(p[1] for p in points)
    v1 = max(p[1] for p in points)
    du += 4 * math.ulp(max(1.0, abs(u0), abs(u1)))
    dv += 4 * math.ulp(max(1.0, abs(v0), abs(v1)))
    return new_curve, du, dv, (u0, u1, v0, v1)


def _seam_move_bound(adaptor, spline, bounds, du, dv, uv_box):
    """Bound ||F(new) - F(orig)|| in mm over `uv_box`.
    Returns the 3D move bound, or None if unsupported or `uv_box` leaves the proven domain."""
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_Torus
    from OCP.GeomAbs import (
        GeomAbs_Circle,
        GeomAbs_Ellipse,
        GeomAbs_Line,
        GeomAbs_OffsetSurface,
        GeomAbs_SurfaceOfExtrusion,
        GeomAbs_SurfaceOfRevolution,
    )

    u0, u1, v0, v1 = uv_box
    kind = adaptor.GetType()
    global_surfaces = (GeomAbs_Plane, GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_Torus)
    global_bases = (GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse)
    offset_bkind = adaptor.BasisSurface().GetType() if kind == GeomAbs_OffsetSurface else None
    if (
        kind in global_surfaces
        or (kind == GeomAbs_SurfaceOfExtrusion and adaptor.BasisCurve().GetType() in global_bases)
        or (kind == GeomAbs_OffsetSurface and spline is None and offset_bkind in global_surfaces)
    ):
        fu, fv = bounds[:2]  # Analytic first-derivative bounds hold globally on R^2.
    elif (
        kind == GeomAbs_Cone
        or (kind == GeomAbs_SurfaceOfRevolution and spline is None)
        or (kind == GeomAbs_OffsetSurface and spline is None and offset_bkind == GeomAbs_Cone)
    ):
        local = _local_bounds(adaptor)
        if local is None:
            return None
        try:
            fu, fv = local(v0 - dv, v1 + dv)[:2]  # Varies only with v; global in u.
        except ValueError:
            return None
    elif spline is not None:
        du0, du1, dv0, dv1 = spline.domain
        in_u = spline.periods[0] is not None or (du0 <= u0 and u1 <= du1)
        in_v = (
            kind == GeomAbs_SurfaceOfExtrusion
            or offset_bkind == GeomAbs_SurfaceOfExtrusion
            or spline.periods[1] is not None
            or (dv0 <= v0 and v1 <= dv1)
        )
        if not (in_u and in_v):
            return None
        fu, fv = spline.whole[:2]
    else:
        return None
    move = fu * du + fv * dv
    return move if math.isfinite(move) else None


def _pcurve_lean(curve, first, last, start_uv, end_uv, axis):
    """Return how far a 2D pcurve strays from constant `axis` over [first, last] in UV."""
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_Line

    kind = curve.GetType()
    if kind == GeomAbs_Line:
        slope_drift = abs(curve.Line().Direction().Coord()[axis]) * (last - first)
        return max(abs(end_uv[axis] - start_uv[axis]), slope_drift)
    if kind in (GeomAbs_BSplineCurve, GeomAbs_BezierCurve):
        raw = curve.BSpline() if kind == GeomAbs_BSplineCurve else curve.Bezier()
        coords = [raw.Pole(i).Coord()[axis] for i in range(1, raw.NbPoles() + 1)]
        return max(coords) - min(coords)
    mid_uv = curve.Value(0.5 * (first + last)).Coord()
    return max(abs(end_uv[axis] - start_uv[axis]), abs(mid_uv[axis] - start_uv[axis]))


def _face_seam_corners(face, face_fwd):
    """Collect each non-degenerated seam edge of `face_fwd` and its adjacent trim corner UVs.
    Returns `[(edge, fwd_corners, rev_corners), ...]`, or `[]` when the face has no seams."""
    ocp = _ocp_hot()
    BRep_Tool = ocp.BRep_Tool
    TopoDS = ocp.TopoDS

    has_seam = False
    edge_explorer = ocp.TopExp_Explorer(face_fwd, ocp.TopAbs_EDGE)
    while edge_explorer.More():
        if BRep_Tool.IsClosed_s(TopoDS.Edge(edge_explorer.Current()), face_fwd):
            has_seam = True
            break
        edge_explorer.Next()
    if not has_seam:
        return []

    BRepAdaptor_Curve2d = ocp.BRepAdaptor_Curve2d
    BRepTools_WireExplorer = ocp.BRepTools_WireExplorer
    TopAbs_FORWARD = ocp.TopAbs_FORWARD
    TopAbs_REVERSED = ocp.TopAbs_REVERSED
    found = []
    for wire in _face_wires(face_fwd):
        chain = []
        explorer = BRepTools_WireExplorer(wire, face_fwd)
        while explorer.More():
            edge = explorer.Current()
            curve = BRepAdaptor_Curve2d(edge, face_fwd)
            start_uv = curve.Value(curve.FirstParameter()).Coord()
            end_uv = curve.Value(curve.LastParameter()).Coord()
            endpoints = (end_uv, start_uv) if edge.Orientation() == TopAbs_REVERSED else (start_uv, end_uv)
            chain.append((edge, endpoints))
            explorer.Next()
        count = len(chain)
        for j, (edge, _) in enumerate(chain):
            if BRep_Tool.Degenerated_s(edge) or not BRep_Tool.IsClosed_s(edge, face_fwd):
                continue
            record = next((item for item in found if edge.IsSame(item[0])), None)
            if record is None:
                record = (edge, [], [])
                found.append(record)
            bucket = record[1] if edge.Orientation() == TopAbs_FORWARD else record[2]
            prev_edge, prev_uv = chain[(j - 1) % count]
            next_edge, next_uv = chain[(j + 1) % count]
            for neighbour, uv in ((prev_edge, prev_uv[1]), (next_edge, next_uv[0])):
                if not neighbour.IsSame(edge) and all(math.isfinite(x) for x in uv):
                    bucket.append(uv)
    return found


def _straighten_seams(faces, splines, surface_bounds, budget, cancel):
    """Straighten leaning vertical/horizontal seam pcurves on the private copy (#361).
    Returns `(seam_errors, straightened_count, seam_notes)` indexed by face."""
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_Line
    from OCP.TopAbs import TopAbs_FORWARD, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS

    supported = (GeomAbs_Line, GeomAbs_BSplineCurve, GeomAbs_BezierCurve)
    builder = BRep_Builder()
    seam_errors = [0.0] * len(faces)
    seam_notes = [[] for _ in faces]
    straightened = 0

    def read_pcurve(edge, orientation, face_fwd):
        """Read one side of a seam edge, returning `(oriented, curve, first, last, start, end)` or None."""
        oriented = TopoDS.Edge(edge.Oriented(orientation))
        curve = BRepAdaptor_Curve2d(oriented, face_fwd)
        first = curve.FirstParameter()
        last = curve.LastParameter()
        if not (math.isfinite(first) and math.isfinite(last) and last > first):
            return None
        start = curve.Value(first).Coord()
        end = curve.Value(last).Coord()
        if not all(math.isfinite(x) for x in (*start, *end)):
            return None
        return oriented, curve, first, last, start, end

    def straighten_one(face_fwd, adaptor, spline, bounds, edge, pts1, pts2, axis_move):
        """Try to straighten one leaning seam edge; returns `(changed, decline_note)`."""
        fwd_info = read_pcurve(edge, TopAbs_FORWARD, face_fwd)
        rev_info = read_pcurve(edge, TopAbs_REVERSED, face_fwd)
        if fwd_info is None or rev_info is None:
            return False, None
        edge_fwd, c1, f1, l1, p1a, p1b = fwd_info
        _, c2, f2, l2, p2a, p2b = rev_info
        sep_u = abs(p1a[0] + p1b[0] - p2a[0] - p2b[0])
        sep_v = abs(p1a[1] + p1b[1] - p2a[1] - p2b[1])
        if sep_u == sep_v:
            return False, None
        axis = 0 if sep_u > sep_v else 1
        other = 1 - axis
        lean_uv = max(_pcurve_lean(c1, f1, l1, p1a, p1b, axis), _pcurve_lean(c2, f2, l2, p2a, p2b, axis))
        if p1b[other] == p1a[other] or p2b[other] == p2a[other] or lean_uv == 0.0:
            return False, None

        def decline(reason):
            orient = 'vertical' if axis == 0 else 'horizontal'
            return False, (
                f'has a seam whose pcurves lean from {orient} by {lean_uv:.3g} in UV, '
                f'which could not be straightened because {reason}'
            )

        if c1.GetType() not in supported or c2.GetType() not in supported:
            return decline(f'pcurve types ({c1.GetType().name}, {c2.GetType().name}) are not supported')
        edge_tol = BRep_Tool.Tolerance_s(edge)
        if axis == 0:
            period = adaptor.UPeriod() if adaptor.IsUPeriodic() else None
        else:
            period = adaptor.VPeriod() if adaptor.IsVPeriodic() else None
        valid_period = period is None or (math.isfinite(period) and period > 0.0)
        if not (math.isfinite(edge_tol) and edge_tol >= 0.0 and valid_period):
            return decline('its edge tolerance or surface period is not valid')
        c1_vals = [p[axis] for p in pts1]
        c2_vals = [p[axis] for p in pts2]
        if period is not None:
            turns = round(0.5 * (p1a[axis] + p1b[axis] - p2a[axis] - p2b[axis]) / period)
            if turns == 0:
                return decline('its two pcurves are not separated by a surface period')
            shift = turns * period
            bases = dict.fromkeys(c2_vals + [v - shift for v in c1_vals])
            pairs = [(base + shift, base) for base in bases]
        else:
            pairs = [(t1, t2) for t1 in dict.fromkeys(c1_vals) for t2 in dict.fromkeys(c2_vals)]
        best = None
        reason = 'it has no adjacent trim corner to anchor to'
        for t1, t2 in pairs:
            r1 = _pcurve_straighten(c1, f1, l1, axis, t1)
            r2 = _pcurve_straighten(c2, f2, l2, axis, t2)
            if r1 is None or r2 is None:
                reason = 'its pcurve cannot be bounded over its parameter range'
                continue
            m1 = _seam_move_bound(adaptor, spline, bounds, *r1[1:])
            m2 = _seam_move_bound(adaptor, spline, bounds, *r2[1:])
            if m1 is None or m2 is None:
                reason = 'the straightened pcurve leaves the bounded surface domain'
                continue
            key = (max(m1, m2), m1 + m2)
            if best is None or key < best[0]:
                best = (key, r1[0], r2[0])
        if best is None:
            return decline(reason)
        (move, _), nc1, nc2 = best
        total = max(axis_move[axis], move) + axis_move[other]
        if move > edge_tol:
            return decline(f'the 3D move bound ({move:.3g} mm) exceeds the edge tolerance ({edge_tol:.3g} mm)')
        if total >= budget / 2:
            return decline(f'the 3D move bound ({total:.3g} mm) exceeds half the error budget ({budget / 2:.3g} mm)')
        same_range = BRep_Tool.SameRange_s(edge)
        if not same_range and (f1 != f2 or l1 != l2):
            return decline('its forward and reversed pcurves have different parameter ranges with SameRange=False')
        same_param = BRep_Tool.SameParameter_s(edge)
        builder.UpdateEdge(edge_fwd, nc1, nc2, face_fwd, edge_tol)
        if not same_range:
            builder.Range(edge_fwd, face_fwd, f1, l1)
            builder.SameRange(edge_fwd, same_range)
            builder.SameParameter(edge_fwd, same_param)
        axis_move[axis] = max(axis_move[axis], move)
        return True, None

    for index, face in enumerate(faces):
        _check_cancel(cancel)
        # UpdateEdge writes (C1, C2) to the surface's (FORWARD, REVERSED) slots, while
        # BRepAdaptor_Curve2d composes with F's orientation: unwrap F to FORWARD.
        # OCCT 7.9 made TopoDS a namespace of cast functions (#494): OCP 7.9.3 binds
        # each as both TopoDS.Face and TopoDS.Face_s, OCP 8 only as TopoDS.Face. The
        # adapter supports OCP >= 7.9.3.1 (docs/python.md), so the plain name is used.
        face_fwd = TopoDS.Face(face.wrapped.Oriented(TopAbs_FORWARD))
        seam_corners = _face_seam_corners(face, face_fwd)
        if not seam_corners:
            continue
        adaptor = BRepAdaptor_Surface(face.wrapped)
        axis_move = [0.0, 0.0]
        for edge, pts1, pts2 in seam_corners:
            changed, note = straighten_one(
                face_fwd, adaptor, splines[index], surface_bounds[index], edge, pts1, pts2, axis_move
            )
            if changed:
                straightened += 1
            elif note is not None:
                seam_notes[index].append(note)
        seam_errors[index] = axis_move[0] + axis_move[1]
    return seam_errors, straightened, seam_notes


def export_curved_solid(shape, *, max_error_mm, max_facets, source, cancel, owners=None):
    """``owners``, a list, takes each triangle's face, one of the solid as it was meshed (a private copy, some of its faces
    divided or put on a turned sphere)."""
    for finer in range(FINER_SEEDS):
        try:
            return _export_curved_solid(shape, max_error_mm, max_facets, source, cancel, owners, finer)
        except _ThinFacet:
            if finer + 1 == FINER_SEEDS:
                raise


def _export_curved_solid(shape, max_error_mm, max_facets, source, cancel, owners, finer):
    """`export_curved_solid` from a seed `finer` steps finer than its first."""
    import cadquery as cq
    import OCP
    from OCP.BRep import BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_REVERSED
    from .surface import SurfaceMesh

    started = time.perf_counter()
    _check_cancel(cancel)
    if not math.isfinite(max_error_mm) or not 1e-6 <= max_error_mm <= 0.1:
        raise ValueError('max_error_mm must be finite in [1e-6, .1]')
    if max_facets is not None and (type(max_facets) is not int or max_facets < 4):
        raise ValueError('max_facets must be None (no cap) or an integer >= 4')
    # Meshing mutates kernel caches: use an owned copy, never the caller's BRep.
    shape = cq.Shape.cast(BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape())
    if not shape.Faces():
        raise ValueError('CAD surface has no faces')
    shape, poles_turned, poles_kept, pole_cuts = _turn_sphere_poles_off(shape, max_error_mm, cancel)
    shape, divided = _divide_at_c0(shape)
    faces = shape.Faces()
    topology = max(
        [BRep_Tool.Tolerance_s(v.wrapped) for v in shape.Vertices()]
        + [BRep_Tool.Tolerance_s(e.wrapped) for e in shape.Edges()]
        + [BRep_Tool.Tolerance_s(f.wrapped) for f in faces]
    )
    box = shape.BoundingBox()
    magnitude = max(1.0, *(abs(v) for v in (box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax)))
    numerical = 8192 * math.ulp(magnitude) + 1e-10
    fixed_error = 2 * topology + numerical
    budget = max_error_mm - fixed_error
    if budget <= 0:
        raise ValueError('CAD topology/numerical error exceeds requested surface error')
    # Check supported surface definitions before invoking a potentially costly mesh.
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    def name(index):
        return f'face {index} ({faces[index].geomType()}, {faces[index].Area():.3f} mm2)'

    splines = []
    surface_bounds = []
    for index, face in enumerate(faces):
        _check_cancel(cancel)
        adaptor = BRepAdaptor_Surface(face.wrapped)
        try:
            splines.append(_spline_bounds(adaptor, cancel=cancel))
            surface_bounds.append(_surface_bounds(adaptor, splines[-1]))
        except ValueError as error:
            if 'cancelled' in str(error):
                raise
            raise ValueError(f'{name(index)}: {error}') from None
    seam_errors, straightened, seam_notes = _straighten_seams(faces, splines, surface_bounds, budget, cancel)
    # The kernel's triangulation is a seed that has to match every face's
    # trims, with the trims within half the budget. Where it does not, the
    # whole solid is triangulated again (never one face on its own: the faces
    # of an edge must share its nodes), finer, and then with the tolerances of
    # this private copy tightened: the kernel merges trim nodes closer than an
    # edge's tolerance, which on loosely toleranced imports loses short trims.
    # Tightening changes no geometry, and the error still charges the original
    # tolerances (`topology` above).
    #
    # A solid with spline faces is seeded coarser, edges and interior apart
    # (IMeshTools_Parameters): the trims' control-polygon bound needs no more
    # than the kernel's own edge deflection, and facets the kernel adds inside
    # a face at a fraction of the budget are facets the bound below never
    # asked for (twice to four times as many, on every spline solid tried).
    # Solids of planes and quadrics keep the seed they had.
    coarse = any(spline is not None for spline in splines)
    first_seed, step = (0.45 * budget, 2.0) if coarse else (budget / 4, 4.0)
    first_seed /= step**finer
    seed_deflection = first_seed
    problem = None
    tightened = False
    cusp_bisections = 0

    def collect_faces():
        rows = []
        for index, face in enumerate(faces):
            try:
                row = _face_data(face, cancel, splines[index])
            except _MesherMismatch as error:
                note = ''.join(f'; {name(index)} {msg}' for msg in seam_notes[index])
                return (
                    None,
                    True,
                    f'the CAD mesher cannot triangulate {name(index)} consistently with its trims: {error}{note}',
                )
            except ValueError as error:
                if 'cancelled' in str(error):
                    raise
                raise ValueError(f'{name(index)}: {error}') from None
            face_trim_error = row[4] + seam_errors[index]
            if face_trim_error > budget / 2:
                return (
                    None,
                    False,
                    f'the trim approximation of {name(index)} is {face_trim_error:.3g} mm, more than half the '
                    f'{budget:.3g} mm that max_error_mm leaves after the CAD tolerances ({2 * topology:.3g} mm)',
                )
            rows.append(row)
        return rows, False, None

    # Four seeds, then four more on the tightened copy. Where all that is left to do is to follow the trims closer, a finer
    # seed does it and tightening does not: it goes on from the seed it has, as far as the memory guard lets it.
    attempt = restarted = 0
    while True:
        _check_cancel(cancel)
        cusp_bisections = 0
        if attempt and attempt == restarted:
            from OCP.ShapeFix import ShapeFix_ShapeTolerance
            from OCP.TopAbs import TopAbs_SHAPE

            ShapeFix_ShapeTolerance().LimitTolerance(shape.wrapped, 1e-7, 1e-7, TopAbs_SHAPE)
            tightened = True
            seed_deflection = first_seed
        BRepTools.Clean_s(shape.wrapped)
        if coarse:
            from OCP.IMeshTools import IMeshTools_Parameters

            parameters = IMeshTools_Parameters()
            parameters.Deflection = seed_deflection
            parameters.DeflectionInterior = 2 * budget
            parameters.Angle = 0.5
            parameters.AngleInterior = 1.0
            parameters.Relative = False
            parameters.InParallel = True
            BRepMesh_IncrementalMesh(shape.wrapped, parameters)
        else:
            BRepMesh_IncrementalMesh(shape.wrapped, seed_deflection, False, 0.5, True)
        # Every seed facet is read into Python and ends as at least one
        # facet of the result: refused before reading when even that does
        # not fit (#556).
        _refuse_unless_memory_fits(_seed_facets(faces), 0, max_error_mm, fixed_error, seed=True)
        data, mismatch, problem = collect_faces()
        follows_trims = not mismatch
        if mismatch:
            # At a tangent cusp the kernel's UV trim chords can cross regardless
            # of deflection (#360). Bisect offending chords on their CAD edges
            # in all incident faces, then let the kernel triangulate with them.
            bisections, failed_face, cusp_reason = _mesh_solid_with_cusp_repair(
                shape, faces, seed_deflection, 2 * budget if coarse else seed_deflection, cancel
            )
            if cusp_reason is not None:
                target = name(failed_face) if failed_face is not None else 'the solid'
                problem = f'the CAD mesher cannot triangulate {target} consistently with its trims: {cusp_reason}'
            elif bisections > 0:
                cusp_bisections = bisections
                data, mismatch, problem = collect_faces()
                follows_trims = not mismatch
        if problem is None:
            break
        seed_deflection /= step
        attempt += 1
        if attempt - restarted < (4 if not follows_trims else 12):
            continue
        if not restarted:
            restarted = attempt
            continue
        raise ValueError(
            f'{problem}, at every triangulation tried (down to a deflection of {seed_deflection * step:.3g} mm, '
            'also with tightened tolerances); request a larger max_error_mm or repair the face'
        )
    # The kernel's triangulation of this private copy has been read into
    # `data` and is never read again: released before the refinement
    # allocates its own facets (#556; about 350 bytes per seed facet).
    BRepTools.Clean_s(shape.wrapped)
    # Conforming refinement of the whole solid (issue #241). The kernel's UV
    # mesh of a face is conforming, and the kernel discretises a CAD edge once
    # for all its faces. Bisecting each facet on its own, and evaluating a
    # shared edge's nodes on each face's own surface, broke both: neighbours
    # kept the unsplit edge (a T-junction; the new vertex is on the surface,
    # the old edge is a chord), and the two faces of an edge differed by the
    # kernel's edge tolerance. So here:
    #   * every mesh vertex of the solid is one 3D point. A node on a CAD edge
    #     is the edge curve's point at its parameter (the CAD vertex's point at
    #     an end), for every face of that edge; an interior node is F(u, v);
    #   * an edge is bisected in every triangle that has it, at one point: the
    #     conforming bisection step of Rivara, "Algorithms for refining
    #     triangular grids suitable for adaptive and multigrid techniques",
    #     Int. J. Numer. Methods Eng. 20 (1984) 745-756, with the neighbour
    #     closed by one bisection of the same edge (the "green" closure of
    #     Bank, Sherman and Weiser, "Refinement algorithms and data structures
    #     for regular local mesh refinement", Scientific Computing, 1983). An
    #     edge on a CAD edge is bisected at the mid parameter, in all faces of
    #     that edge at once.
    # Rivara's propagation to the neighbour's longest edge is not needed: it
    # keeps angles bounded, while this bound depends only on a facet's UV
    # extents, which no bisection of any of its edges increases.
    #
    # The bound, per facet actually produced: its vertices are within `weld`
    # (measured at every node on a CAD edge, zero elsewhere) of F at its UV
    # nodes, so by convexity the facet is within `weld` of the interpolant of
    # F on its UV triangle, which is within `_interpolation_error` of F
    # there. `reserve` is what `weld` may reach; beyond it the export is
    # refused. `trim_error` bounds the UV domain's own chords as before: a
    # new node on a trim is on the pcurve between two nodes already there, or
    # on their chord.
    from cadquery.occ_impl.shapes import TopTools_IndexedMapOfShape
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.TopExp import TopExp

    shapes = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape.wrapped, shapes)
    points = []
    keys = {}
    evaluations = 0

    def vertex(key, make):
        index = keys.get(key)
        if index is None:
            index = keys[key] = len(points)
            point = tuple(make())
            if not all(math.isfinite(v) and abs(v) <= 1e6 for v in point):
                raise ValueError('CAD surface exceeds bounded coordinates')
            points.append(point)
        return index

    edges = {}

    # An edge some face's mesh holds as one node (`_is_point`) is one vertex
    # of the solid's mesh on all its faces: its two ends are welded. Where that
    # puts a node off a face is measured there like any other (`weld`).
    welded = {}

    def weld_root(index):
        while welded.get(index, index) != index:
            index = welded[index]
        return index

    collapsed = set()
    for row in data:
        for edge, _, _, ids, _ in row[6]:
            if not _is_point(ids) or BRep_Tool.Degenerated_s(edge):
                continue
            ends = [TopExp.FirstVertex_s(edge, False), TopExp.LastVertex_s(edge, False)]
            if any(end.IsNull() for end in ends):
                raise ValueError('a CAD edge meshed as one point has no vertices')
            collapsed.add(shapes.FindIndex(edge))
            a, b = sorted(weld_root(shapes.FindIndex(end)) for end in ends)
            welded[b] = a

    def edge_record(edge):
        eid = shapes.FindIndex(edge)
        if eid not in edges:
            ends = []
            for end in (TopExp.FirstVertex_s(edge, False), TopExp.LastVertex_s(edge, False)):
                ends.append(
                    None if end.IsNull() else (('v', weld_root(shapes.FindIndex(end))), BRep_Tool.Pnt_s(end).Coord)
                )
            degenerated = BRep_Tool.Degenerated_s(edge) or eid in collapsed
            if degenerated and ends[0] is None:
                raise ValueError('CAD degenerated edge has no vertex')
            edges[eid] = (None if degenerated else BRepAdaptor_Curve(edge), ends, None)
        return eid, edges[eid]

    def edge_vertex(eid, t, end=None):
        """The solid's vertex at parameter t of an edge (end: 0 first, 1 last)."""
        curve, ends, _ = edges[eid]
        if curve is None:
            return vertex(*ends[0])
        if end is None:
            return vertex(('e', eid, t), curve.Value(t).Coord)
        if ends[end] is not None:
            return vertex(*ends[end])
        # An edge without that vertex: its own end point, one for a closed edge.
        if end == 1 and not curve.IsClosed():
            return vertex(('e', eid, 'last'), curve.Value(curve.LastParameter()).Coord)
        return vertex(('e', eid, 'first'), curve.Value(curve.FirstParameter()).Coord)

    meshes = []
    shared = {}
    for index, (face, (adaptor, bounds, uv, indices, trim_error, trim_segments, trims)) in enumerate(zip(faces, data)):
        _check_cancel(cancel)
        face_trim_error = trim_error + seam_errors[index]
        # What the edge curves may lie from this face: 0.1 um, or the CAD
        # tolerance where the solid declares more, within a quarter of what
        # is left. The distance is measured at every node on an edge.
        reserve = min(max(1e-4, topology), (budget - face_trim_error) / 4)
        mesh = _FaceMesh(
            adaptor, bounds, uv, indices, budget - face_trim_error - reserve, reserve, splines[index], len(meshes)
        )
        meshes.append(mesh)
        for edge, curve, shift, ids, params in trims:
            eid, record = edge_record(edge)
            if record[2] is None:
                edges[eid] = (*record[:2], params)
            elif record[2] != params:
                raise ValueError(
                    f'CAD mesher discretised an edge of face {index} differently on its faces; '
                    'no watertight mesh can be built from this triangulation'
                )
            last = len(ids) - 1
            for position, (node, t) in enumerate(zip(ids, params)):
                gid = edge_vertex(eid, t, 0 if position == 0 else 1 if position == last else None)
                if mesh.gid[node] not in (None, gid):
                    raise ValueError(f'CAD trims of face {index} disagree at a shared mesh node')
                mesh.gid[node] = gid
            if _is_point(ids):
                continue
            for p, q, t0, t1 in zip(ids, ids[1:], params, params[1:]):
                a, b, ta, tb = (p, q, t0, t1) if mesh.has_edge(p, q) else (q, p, t1, t0)
                mesh.trim[(a, b)] = (eid, ta, tb, curve, shift)
                shared.setdefault((eid, t0, t1), []).append((mesh, a, b))
        for node in range(1, len(mesh.uv)):
            actual = tuple(adaptor.Value(*mesh.uv[node]).Coord())
            evaluations += 1
            if mesh.gid[node] is None:
                mesh.gid[node] = len(points)
                if not all(math.isfinite(v) and abs(v) <= 1e6 for v in actual):
                    raise ValueError('CAD surface exceeds bounded coordinates')
                points.append(actual)
            else:
                mesh.weld = max(mesh.weld, math.dist(actual, points[mesh.gid[node]]))

    # The seed's own rows are read no more but for each face's trim error
    # and trim count: the rest (its UV nodes and facets, which the face
    # meshes hold themselves) is released (#556).
    data = [(None, None, None, None, row[4], row[5], None) for row in data]

    def check_weld(mesh, refusal=ValueError):
        if mesh.weld > mesh.reserve:
            raise refusal(
                f'CAD edge curves lie {mesh.weld:g} mm from face {meshes.index(mesh)}, more than the '
                f'{mesh.reserve:g} mm the requested error leaves for it; request a larger max_error_mm '
                'or repair the edge tolerances of the solid'
            )

    for mesh in meshes:
        check_weld(mesh)
    # What the requested error asks for, before the refinement allocates it
    # (#556): each seed facet's own error bound against what its face may
    # spend. A bisection halves a facet's UV extent along one side, and two
    # halve the bound, so a facet whose bound is n times the allowance
    # becomes about n facets (the next power of two, an over-estimate). Where
    # that much memory is not available, the export is refused here, saying
    # what it needs, instead of being killed for memory part way.
    estimate, ratios = _facet_estimate(meshes)
    _refuse_unless_memory_fits(
        estimate, sum(len(m.triangles) for m in meshes), max_error_mm, fixed_error, ratios=ratios
    )
    # The facets to check, as one int each (facet k of mesh i: k * faces + i),
    # taken from the end: 8 bytes an entry instead of a (mesh, k) pair (#574).
    faces_count = len(meshes)
    pending = array('q')
    for mesh in meshes:
        pending.extend(k * faces_count + mesh.index for k in range(len(mesh.triangles)))
    count = len(pending)
    steps = 0
    while pending:
        if max_facets is not None and count > max_facets:
            worst = max(range(len(meshes)), key=lambda n: len(meshes[n].triangles))
            raise ValueError(
                f'CAD surface exceeds max_facets {max_facets} at requested error; '
                f'{name(worst)} has the most, {len(meshes[worst].triangles)} facets so far'
            )
        steps += 1
        if steps % 1024 == 0:
            _check_cancel(cancel)
            if count > estimate:
                # More facets than estimated: each further block of them
                # must still fit, or the export stops here, not the process.
                block = max(_GUARD_FACETS, count // 8)
                _refuse_unless_memory_fits(count + block, count, max_error_mm, fixed_error, more=True)
        k, i = divmod(pending.pop(), faces_count)
        mesh = meshes[i]
        if mesh.error(k) <= mesh.remaining:
            continue
        if mesh.depth[k] >= 24:
            raise ValueError(f'{name(meshes.index(mesh))}: CAD surface interpolation exceeds refinement depth')
        triangle = mesh.triangles[k]
        limits = mesh.limits_of(k)
        a, b = max(((triangle[i], triangle[(i + 1) % 3]) for i in range(3)), key=lambda edge: mesh.cost(*edge, limits))
        if (a, b) not in mesh.trim:
            beyond = mesh.across_edge(k, a, b)
            if beyond < 0:
                raise ValueError('CAD UV mesh has inconsistent edge incidence')
            middle = tuple((x + y) / 2 for x, y in zip(mesh.uv[a], mesh.uv[b]))
            point = tuple(mesh.adaptor.Value(*middle).Coord())
            evaluations += 1
            if not all(math.isfinite(v) and abs(v) <= 1e6 for v in point):
                raise ValueError('CAD surface exceeds bounded coordinates')
            mesh.uv.append(middle)
            mesh.gid.append(len(points))
            points.append(point)
            m = len(mesh.uv) - 1
            halves = (*mesh.split(a, b, m, True, k), *mesh.split(b, a, m, False, beyond))
            # The halves along (a, m) and (m, b) face each other.
            mesh.link(halves[0], a, m, halves[3])
            mesh.link(halves[2], b, m, halves[1])
            pending.extend(n * faces_count + mesh.index for n in halves)
            count += 2
            continue
        eid, ta, tb, _, _ = mesh.trim[(a, b)]
        low, high = min(ta, tb), max(ta, tb)
        tm = (low + high) / 2
        if not low < tm < high:
            raise ValueError('CAD trim refinement is below its parameter resolution')
        gid = edge_vertex(eid, tm)
        asking = (mesh, a, b)
        for holder, a, b in shared.pop((eid, low, high)):
            _, ta, tb, curve, shift = holder.trim.pop((a, b))
            ua, ub, uc = holder.uv[a], holder.uv[b], holder.uv[holder.third(a, b)]
            # On the trim itself where that keeps both halves counter-clockwise
            # (always, unless the facet is thinner than the trim's own sag);
            # else on the chord. Either way the vertex is the edge's point and
            # its distance to F there is measured: too far on the chord, the
            # solid is seeded finer, whose edges bow less (`_ThinFacet`).
            middle = holder.inside(tuple(v + delta for v, delta in zip(curve.Value(tm).Coord(), shift)))
            on_chord = holder.area(ua, middle, uc) <= 0 or holder.area(middle, ub, uc) <= 0
            if on_chord:
                middle = tuple((x + y) / 2 for x, y in zip(ua, ub))
            m = holder.node(middle, gid, points[gid])
            evaluations += 1
            check_weld(holder, _ThinFacet if on_chord else ValueError)
            holder.trim[(a, m)] = (eid, ta, tm, curve, shift)
            holder.trim[(m, b)] = (eid, tm, tb, curve, shift)
            shared.setdefault((eid, min(ta, tm), max(ta, tm)), []).append((holder, a, m))
            shared.setdefault((eid, min(tm, tb), max(tm, tb)), []).append((holder, m, b))
            pending.extend(n * faces_count + holder.index for n in holder.split(a, b, m, (holder, a, b) == asking))
            count += 1
    # Refined: the maps only the refinement reads are released before the
    # facets of the solid are assembled (#556).
    for mesh in meshes:
        mesh.across = mesh.edge_owner = mesh.depth = mesh.trim = None
    # The facets of the solid, as triples of its vertices. `side` maps each
    # directed facet edge to its facet: adding a second facet with the same
    # directed edge is refused, so the result is checked, not assumed.
    facets = _Facets()
    side = {}
    # A directed edge (a, b) is the key a * stride + b: an int, not a pair,
    # for the three keys each facet adds (#556). No vertex is added from here
    # on, so the stride holds.
    stride = len(points)

    def edge_key(a, b):
        return a * stride + b

    def area2(a, b, c):
        ab = tuple(y - x for x, y in zip(points[a], points[b]))
        ac = tuple(y - x for x, y in zip(points[a], points[c]))
        return _norm((ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]))

    def remove(k):
        a, b, c, _ = facets[k]
        del side[edge_key(a, b)], side[edge_key(b, c)], side[edge_key(c, a)]
        facets[k] = None

    def add(a, b, c, face_index):
        """Add a facet; a facet and its mirror image enclose nothing and
        cancel. Returns the facet's index, or None when it cancelled."""
        for p, q, r in ((a, b, c), (b, c, a), (c, a, b)):
            k = side.get(edge_key(q, p))
            if k is not None and r in facets[k][:3] and side.get(edge_key(r, q)) == k:
                remove(k)
                return None
        if edge_key(a, b) in side or edge_key(b, c) in side or edge_key(c, a) in side:
            raise ValueError(
                f'CAD surface facets overlap along an edge at {points[a]} in face {face_index}: '
                'the solid cannot be meshed watertight at the requested error'
            )
        side[edge_key(a, b)] = side[edge_key(b, c)] = side[edge_key(c, a)] = len(facets)
        facets.append((a, b, c, face_index))
        return len(facets) - 1

    # Each face's largest interpolation bound, taken before the facets are
    # assembled, so that the bounds' cache is released first (#556).
    interiors = []
    for mesh in meshes:
        _check_cancel(cancel)
        max_interior = 0.0
        for k in range(len(mesh.triangles)):
            max_interior = max(max_interior, mesh.error(k))
        interiors.append(max_interior)
        mesh.kept = None
    face_rows = []
    for index, (face, mesh, row) in enumerate(zip(faces, meshes, data)):
        _check_cancel(cancel)
        reversed_face = face.wrapped.Orientation() == TopAbs_REVERSED
        collapsed = 0
        max_interior = interiors[index]
        for k, triangle in enumerate(mesh.triangles):
            a, b, c = (mesh.gid[i] for i in triangle)
            if a == b or b == c or c == a:
                # A facet on a pole (a degenerated edge is one point): it is
                # the segment its two neighbours share, so leaving it out
                # joins them along that segment.
                collapsed += 1
                continue
            if reversed_face:
                b, c = c, b
            add(a, b, c, index)
        face_rows.append((collapsed, max_interior))
        # Its facets are the solid's now: what is left of the face mesh is its
        # node-to-vertex map (the free edges below) and the report (#574).
        mesh.triangles = mesh.uv = None
    # A facet whose three vertices are in line (a pole or apex and two nodes
    # of one meridian, in UV a proper triangle) has no area: the engine takes
    # no such facet, and leaving it out would leave its middle vertex on the
    # neighbour's long edge, a T-junction. The middle vertex b is on that edge
    # a-c, so the neighbour (a, c, w) is the two facets (a, b, w) and
    # (b, c, w): the same points, but for b's measured distance from the
    # edge, which is added to the error.
    collinear = 0.0
    work = [k for k, facet in enumerate(facets) if facet is not None and area2(*facet[:3]) <= 2e-10]
    budget_steps = 8 * len(facets) + 64
    while work:
        budget_steps -= 1
        if budget_steps < 0:
            raise ValueError('CAD surface has facets below the numeric resolution that cannot be resolved')
        k = work.pop()
        if facets[k] is None:
            continue
        a, b, c, index = facets[k]
        # Rotate so that c-a is the longest edge and b the vertex beside it.
        a, b, c = max(((a, b, c), (b, c, a), (c, a, b)), key=lambda t: math.dist(points[t[2]], points[t[0]]))
        length = math.dist(points[a], points[c])
        if length > 0:
            direction = tuple((y - x) / length for x, y in zip(points[a], points[c]))
            along = min(length, max(0.0, sum((q - p) * d for p, q, d in zip(points[a], points[b], direction))))
            foot = tuple(p + along * d for p, d in zip(points[a], direction))
            collinear = max(collinear, math.dist(points[b], foot))
        else:
            collinear = max(collinear, math.dist(points[a], points[b]))
        neighbour = side.get(edge_key(a, c))
        if neighbour is None:
            raise ValueError(
                f'face {index} needs a facet below the numeric resolution (area {area2(a, b, c) / 2:g} mm2) '
                'on the rim of an open shell at the requested error; request a larger max_error_mm'
            )
        na, nb, nc, owner = facets[neighbour]
        w = next(v for v in (na, nb, nc) if v not in (a, c))
        remove(k)
        remove(neighbour)
        if w != b:
            for facet in ((a, b, w), (b, c, w)):
                added = add(*facet, owner)
                if added is not None and area2(*facet) <= 2e-10:
                    work.append(added)
    # Every facet edge is matched by one facet running the other way between
    # the same two vertices, except on a CAD edge that has one face (the rim
    # of an open shell). Checked before the result is built, so the edge map
    # is released first (#574); with no facet at all there is no edge either.
    free = set()
    for holders in shared.values():
        if len(holders) == 1:
            holder, a, b = holders[0]
            free.add(frozenset((holder.gid[a], holder.gid[b])))
    for key in side:
        a, b = divmod(key, stride)
        if edge_key(b, a) not in side and frozenset((a, b)) not in free:
            raise ValueError(
                f'CAD surface facets do not close along the edge {points[a]} - {points[b]}: '
                'the solid cannot be meshed watertight at the requested error'
            )
    side = free = None
    result = []
    counts = Counter()
    for facet in facets:
        if facet is not None:
            a, b, c, index = facet
            result.append((points[a], points[b], points[c]))
            counts[index] += 1
            if owners is not None:
                owners.append(faces[index])
    if not result:
        raise ValueError('CAD surface has no facets')
    face_reports = []
    max_error = 0.0
    for index, (face, mesh, row, (collapsed, max_interior)) in enumerate(zip(faces, meshes, data, face_rows)):
        face_trim_error = row[4] + seam_errors[index]
        trim_segments = row[5]
        if mesh.weld + mesh.clamped + collinear > mesh.reserve:
            raise ValueError(
                f'face {index}: facets in line at a pole move the mesh by {collinear:g} mm, more than the '
                'requested error leaves for it; request a larger max_error_mm'
            )
        max_error = max(max_error, max_interior + face_trim_error + mesh.weld + mesh.clamped + collinear + fixed_error)
        face_reports.append(
            dict(
                kind=face.geomType(),
                facets=counts[index],
                collapsed_pole_facets=collapsed,
                trim_segments=trim_segments,
                interpolation_error_mm=max_interior,
                trim_error_mm=face_trim_error + mesh.clamped,
                edge_weld_mm=mesh.weld,
            )
        )
    _check_cancel(cancel)
    # Only the result is kept: everything else the export built is released
    # before SurfaceMesh takes the facets (#556). The result's points are the
    # solid's vertices themselves, shared by its facets.
    facets = side = shared = keys = edges = free = None
    for mesh in meshes:
        mesh.release()
    return SurfaceMesh(
        result,
        max_error,
        dict(
            source or {},
            adapter='bounded_parametric_cad_solid_v1',
            cadquery_version=cq.__version__,
            ocp_version=OCP.__version__,
            requested_error_mm=max_error_mm,
            error_basis=(
                'CAD-kernel valid trim topology; matched UV boundary chains; '
                'analytic/Bezier derivative bounds for barycentric surface interpolation (B-spline surfaces '
                'per piece of each Bezier patch, divided into C1 faces at C0 knot lines); trims bounded by '
                'their closed-form sag or the control polygon of the span of each chord; '
                'leaning seam pcurves straightened within edge tolerance (3D move bound charged); '
                'one vertex per mesh node of the solid (edge-curve points on CAD edges, their distance '
                'to each face measured), every edge bisected in all its facets'
            ),
            cad_topology_error_mm=2 * topology,
            numerical_guard_mm=numerical,
            collinear_facet_error_mm=collinear,
            seam_straighten_error_mm=max(seam_errors, default=0.0),
            face_bounds=face_reports,
            triangle_count=len(result),
            surface_evaluations=evaluations,
            seed_deflection_mm=seed_deflection,
            tolerances_tightened_for_meshing=tightened,
            faces_divided_at_c0=divided,
            sphere_poles_turned_off=poles_turned,
            sphere_poles_kept=tuple(poles_kept),
            sphere_pole_caps_cut=pole_cuts,
            seams_straightened=straightened,
            cusp_trim_bisections=cusp_bisections,
            extraction_ms=(time.perf_counter() - started) * 1000,
        ),
    )
