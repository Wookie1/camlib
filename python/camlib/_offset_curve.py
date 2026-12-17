"""Internal helpers for offset-curve bounds computation (issue #666)."""

from bisect import bisect_left, bisect_right
import math

_MAX_SUBDIV_DEPTH = 20
_TIGHTEN_DEPTH = 4


def _norm(values):
    return math.sqrt(sum(x * x for x in values))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _project(v, dimension, direction):
    if dimension == 2:
        return (v[1], -v[0])
    return _cross(v, direction)


def _real_array(low, high):
    try:
        from OCP.TColStd import TColStd_Array1OfReal
    except ImportError:
        from OCP.collections import Array1_double as TColStd_Array1OfReal
    return TColStd_Array1OfReal(low, high)


def _offset_derivatives(m1, m2, w1, w2, s_min, abs_offset):
    m_u1 = w1 / s_min
    u1_sq = m_u1 * m_u1
    m_u2 = math.hypot(w2 / s_min + u1_sq, u1_sq)
    return m1 + abs_offset * m_u1, m2 + abs_offset * m_u2


class _OffsetCurveBounds:
    def __init__(self, spans, c0_knots, domain, period=None, force_c0=False):
        self.spans = tuple(spans)
        self._starts = [s[0] for s in self.spans]
        self._ends = [s[1] for s in self.spans]
        self.c0_knots = tuple(sorted(c0_knots))
        self.domain = (float(domain[0]), float(domain[1]))
        self.period = period
        self._force_c0 = force_c0
        self.speed = max(s[2] for s in self.spans)
        self.accel = None if (force_c0 or self.c0_knots) else max(s[3] for s in self.spans)

    def _local_single(self, a, b):
        dom0, dom1 = self.domain
        if b < dom0 or a > dom1:
            return self.speed, self.accel
        a, b = max(a, dom0), min(b, dom1)
        i0 = bisect_left(self._ends, a)
        i0 = min(i0, len(self.spans) - 1)
        i1 = bisect_right(self._starts, b)
        i1 = max(i0 + 1, min(i1, len(self.spans)))
        sp = max(self.spans[i][2] for i in range(i0, i1))
        ac = max(self.spans[i][3] for i in range(i0, i1))
        kinked = self._force_c0 or any(a < k < b for k in self.c0_knots)
        return sp, None if kinked else ac

    def local(self, t0, t1):
        lo, hi = (t0, t1) if t0 <= t1 else (t1, t0)
        if self.period is None:
            return self._local_single(lo, hi)
        if hi - lo >= self.period:
            return self.speed, self.accel
        dom0 = self.domain[0]
        shift = math.floor((lo - dom0) / self.period) * self.period
        a, b = lo - shift, hi - shift
        if b <= dom0 + self.period:
            return self._local_single(a, b)
        s1, a1 = self._local_single(a, dom0 + self.period)
        s2, a2 = self._local_single(dom0, b - self.period)
        seam_tol = 4 * math.ulp(max(abs(dom0), abs(dom0 + self.period), self.period))
        kinked = (
            a1 is None
            or a2 is None
            or any(abs(k - dom0) <= seam_tol or abs(k - (dom0 + self.period)) <= seam_tol for k in self.c0_knots)
        )
        return max(s1, s2), None if kinked else max(a1, a2)


class _OffsetExtrusionBounds:
    def __init__(self, curve, v0, v1):
        self.curve = curve
        self.domain = (curve.domain[0], curve.domain[1], v0, v1)
        self.periods = (curve.period, None)
        self.whole = (
            (curve.speed, 1.0, curve.accel, 0.0, 0.0)
            if curve.accel is not None
            else (curve.speed, 1.0, 0.0, 0.0, 0.0, "lipschitz")
        )

    def local(self, u0, u1, v0, v1, limit=None):
        sp, ac = self.curve.local(u0, u1)
        return (sp, 1.0, ac, 0.0, 0.0) if ac is not None else (sp, 1.0, 0.0, 0.0, 0.0, "lipschitz")

    def clamp(self, uv):
        u, v = uv
        if self.periods[0] is None:
            u = min(max(u, self.domain[0]), self.domain[1])
        v = min(max(v, self.domain[2]), self.domain[3])
        return (u, v)


def _split_homogeneous(hp):
    """de Casteljau midpoint split of [(wp_tuple, w), ...] -> (left, right)."""
    left = [hp[0]]
    right = [hp[-1]]
    cur = list(hp)
    for _ in range(len(hp) - 1):
        nxt = [
            (tuple(0.5 * (p0[k] + p1[k]) for k in range(len(p0))), 0.5 * (w0 + w1))
            for (p0, w0), (p1, w1) in zip(cur, cur[1:])
        ]
        left.append(nxt[0])
        right.append(nxt[-1])
        cur = nxt
    right.reverse()
    return left, right


def _bound_bezier_arc(arc, t0, t1, offset, dimension, direction):
    pts = [tuple(arc.Pole(i).Coord()) for i in range(1, arc.NbPoles() + 1)]
    weights = [arc.Weight(i) for i in range(1, arc.NbPoles() + 1)]
    if len(pts) < 2:
        raise ValueError("GeomAbs_OffsetCurve: arc must have at least two control points")
    if min(weights) <= 0.0:
        raise ValueError("GeomAbs_OffsetCurve: all weights must be positive")
    if not (math.isfinite(t1 - t0) and t1 > t0):
        raise ValueError("GeomAbs_OffsetCurve: invalid parameter interval")
    hp0 = [(tuple(w * c for c in p), w) for p, w in zip(pts, weights)]

    def _subdivide(hp, a, b, depth):
        span = b - a
        local_pts = [tuple(c / w for c in wp) for wp, w in hp]
        local_weights = [w for _, w in hp]
        w_min = min(local_weights)
        w_max = max(local_weights)
        anchor = tuple(0.5 * (x + y) for x, y in zip(local_pts[0], local_pts[-1]))
        shifted = [tuple(x - y for x, y in zip(p, anchor)) for p in local_pts]
        numerator = [tuple(w * c for c in s) for s, w in zip(shifted, local_weights)]

        def derivative(poles):
            deg = len(poles) - 1
            return [tuple(deg * (q[k] - p[k]) / span for k in range(len(p))) for p, q in zip(poles, poles[1:])]

        n1 = derivative(numerator)
        n2 = derivative(n1)
        n3 = derivative(n2)
        d1 = derivative([(w,) for w in local_weights])
        d2 = derivative(d1)
        d3 = derivative(d2)
        radius = max((_norm(s) for s in shifted), default=0.0)
        d1_max = max((abs(x[0]) for x in d1), default=0.0)
        d2_max = max((abs(x[0]) for x in d2), default=0.0)
        d3_max = max((abs(x[0]) for x in d3), default=0.0)
        m1 = (max(map(_norm, n1), default=0.0) + radius * d1_max) / w_min
        m2 = (max(map(_norm, n2), default=0.0) + radius * d2_max + 2.0 * d1_max * m1) / w_min
        m3 = (max(map(_norm, n3), default=0.0) + radius * d3_max + 3.0 * d2_max * m1 + 3.0 * d1_max * m2) / w_min

        ln1 = [_project(v, dimension, direction) for v in n1]
        if dimension == 2:
            r_perp = radius
            w0, w1, w2 = m1, m2, m3
        else:
            ln2 = [_project(v, dimension, direction) for v in n2]
            ln3 = [_project(v, dimension, direction) for v in n3]
            r_perp = max((_norm(_project(s, dimension, direction)) for s in shifted), default=0.0)
            w0 = (max(map(_norm, ln1), default=0.0) + r_perp * d1_max) / w_min
            w1 = (max(map(_norm, ln2), default=0.0) + r_perp * d2_max + 2.0 * d1_max * w0) / w_min
            w2 = (max(map(_norm, ln3), default=0.0) + r_perp * d3_max + 3.0 * d2_max * w0 + 3.0 * d1_max * w1) / w_min

        if ln1:
            avg = tuple(sum(q[k] for q in ln1) for k in range(dimension))
            n_avg = _norm(avg)
            if n_avg <= 0.0:
                avg = max(ln1, key=_norm)
                n_avg = _norm(avg)
        else:
            n_avg = 0.0
        if n_avg > 0.0:
            d_hat = tuple(c / n_avg for c in avg)
            proj_min = min(_dot(q, d_hat) for q in ln1)
            s_min = (proj_min - r_perp * d1_max) / w_max
        else:
            s_min = 0.0

        if s_min <= 0.0 or s_min <= 1e-12 * w0:
            if depth >= _MAX_SUBDIV_DEPTH:
                raise ValueError(
                    "GeomAbs_OffsetCurve: cannot certify positive offset normal norm "
                    "(basis tangent vanishes or is parallel to offset direction)"
                )
            left, right = _split_homogeneous(hp)
            mid = 0.5 * (a + b)
            return _subdivide(left, a, mid, depth + 1) + _subdivide(right, mid, b, depth + 1)
        if depth < _TIGHTEN_DEPTH and s_min < 0.75 * w0:
            left, right = _split_homogeneous(hp)
            mid = 0.5 * (a + b)
            return _subdivide(left, a, mid, depth + 1) + _subdivide(right, mid, b, depth + 1)
        sp, ac = _offset_derivatives(m1, m2, w1, w2, s_min, abs(offset))
        return [(a, b, sp, ac)]

    return _subdivide(hp0, t0, t1, 0)


def _extract_offset_curve(adaptor, dimension):
    if dimension == 3:
        from OCP.Geom import Geom_OffsetCurve, Geom_TrimmedCurve

        if hasattr(adaptor, "OffsetCurve"):
            oc = adaptor.OffsetCurve()
        else:
            oc = adaptor.Curve()
            while isinstance(oc, Geom_TrimmedCurve):
                oc = oc.BasisCurve()
        if not isinstance(oc, Geom_OffsetCurve):
            raise ValueError("GeomAbs_OffsetCurve: could not access underlying offset curve")
        return oc
    if dimension == 2:
        from OCP.Geom2d import Geom2d_OffsetCurve, Geom2d_TrimmedCurve

        oc = adaptor.Curve()
        while isinstance(oc, Geom2d_TrimmedCurve):
            oc = oc.BasisCurve()
        if not isinstance(oc, Geom2d_OffsetCurve):
            raise ValueError("GeomAbs_OffsetCurve: could not access underlying offset curve")
        return oc
    raise ValueError("GeomAbs_OffsetCurve: could not access underlying offset curve")


def _unwrap_basis(basis, dimension):
    if dimension == 3:
        from OCP.Geom import Geom_TrimmedCurve

        while isinstance(basis, Geom_TrimmedCurve):
            basis = basis.BasisCurve()
        return basis
    from OCP.Geom2d import Geom2d_TrimmedCurve

    while isinstance(basis, Geom2d_TrimmedCurve):
        basis = basis.BasisCurve()
    return basis


def _bspline_canonical_arcs(basis, dimension):
    """Convert a B-spline (unwrapping one canonical period if periodic) to Bezier arcs
    without calling `Segment`, returning `(arcs, period, u0)` where each entry of `arcs`
    is `(arc, k0, k1)`."""
    if basis.IsPeriodic():
        period = basis.Period()
        unwrapped = basis.Copy()
        unwrapped.SetNotPeriodic()
        source = unwrapped
    else:
        period = None
        source = basis
    if dimension == 3:
        from OCP.GeomConvert import GeomConvert_BSplineCurveToBezierCurve as Converter
    else:
        from OCP.Geom2dConvert import Geom2dConvert_BSplineCurveToBezierCurve as Converter
    conv = Converter(source)
    count = conv.NbArcs()
    if count < 1:
        raise ValueError("GeomAbs_OffsetCurve: B-spline conversion produced no arcs")
    knots = _real_array(1, count + 1)
    conv.Knots(knots)
    arcs = [(conv.Arc(i), knots.Value(i), knots.Value(i + 1)) for i in range(1, count + 1)]
    return arcs, period, knots.Value(1)


def _clip_canonical_arcs(arcs, period, u0, first, last):
    """Clip canonical Bezier arcs `(arc, k0, k1)` to `[first, last]`.
    Returns `(sub_arc, arc_a, arc_b, clip_lo, clip_hi)` where `[arc_a, arc_b]` is
    the true parameter domain of `sub_arc` (either `[clip_lo, clip_hi]` when
    segmented, or the unclipped containing `[a, b]` when OCCT's `Segment` refuses
    an ultra-narrow fraction), ensuring every positive-width overlap is covered."""
    selected = []
    if period is not None:
        m_lo = math.floor((first - u0) / period)
        m_hi = math.ceil((last - u0) / period) - 1
        shifts = [m * period for m in range(m_lo, max(m_lo, m_hi) + 1)]
    else:
        shifts = [0.0]
    for shift in shifts:
        for arc, k0, k1 in arcs:
            a, b = k0 + shift, k1 + shift
            lo, hi = max(first, a), min(last, b)
            if hi <= lo:
                continue
            if lo > a or hi < b:
                u_lo = max(0.0, (lo - a) / (b - a))
                u_hi = min(1.0, (hi - a) / (b - a))
                if u_hi > u_lo:
                    try:
                        sub = arc.Copy()
                        sub.Segment(u_lo, u_hi)
                        selected.append((sub, lo, hi, lo, hi))
                        continue
                    except Exception:
                        pass
                # Ultra-narrow fraction below OCCT's Segment tolerance: keep the
                # containing arc with its true domain [a, b] (conservative superset).
                selected.append((arc, a, b, lo, hi))
            else:
                selected.append((arc, a, b, lo, hi))
    if not selected:
        raise ValueError("GeomAbs_OffsetCurve: B-spline conversion produced no arcs")
    return selected


def offset_curve_bounds(adaptor, dimension):
    first, last = adaptor.FirstParameter(), adaptor.LastParameter()
    if not (math.isfinite(first) and math.isfinite(last) and last >= first):
        raise ValueError("GeomAbs_OffsetCurve: invalid parameter domain")
    oc = _extract_offset_curve(adaptor, dimension)
    offset = oc.Offset()
    if not math.isfinite(offset):
        raise ValueError("GeomAbs_OffsetCurve: nonfinite offset distance")
    basis = _unwrap_basis(oc.BasisCurve(), dimension)
    raw_period = adaptor.Period() if adaptor.IsPeriodic() else None
    period = (
        raw_period
        if (
            raw_period is not None and last - first >= raw_period - 4 * math.ulp(max(abs(first), abs(last), raw_period))
        )
        else None
    )

    if offset == 0.0:
        from ._cad_surface import _bezier_bounds, _curve_bounds

        if dimension == 3:
            from OCP.Geom import Geom_BSplineCurve
            from OCP.GeomAdaptor import GeomAdaptor_Curve as BasisAdaptor
        else:
            from OCP.Geom2d import Geom2d_BSplineCurve as Geom_BSplineCurve
            from OCP.Geom2dAdaptor import Geom2dAdaptor_Curve as BasisAdaptor

        if isinstance(basis, Geom_BSplineCurve) and basis.IsPeriodic():
            arcs, b_period, u0 = _bspline_canonical_arcs(basis, dimension)
            clipped = _clip_canonical_arcs(arcs, b_period, u0, first, last)
            deg = basis.Degree()
            c0_knots = []
            if period is not None:
                c0_knots = [basis.Knot(i) for i in range(1, basis.NbKnots()) if basis.Multiplicity(i) >= deg]
                spans = [(k0, k1, *_bezier_bounds(arc, k1 - k0)) for arc, k0, k1 in arcs]
                return _OffsetCurveBounds(spans, c0_knots, (u0, u0 + b_period), b_period)
            for i in range(1, basis.NbKnots()):
                if basis.Multiplicity(i) >= deg:
                    k0 = basis.Knot(i)
                    m_lo = math.floor((first - k0) / b_period)
                    m_hi = math.ceil((last - k0) / b_period)
                    for m in range(m_lo, m_hi + 1):
                        k = k0 + m * b_period
                        if first < k < last:
                            c0_knots.append(k)
            spans = [(lo, hi, *_bezier_bounds(arc, arc_b - arc_a)) for arc, arc_a, arc_b, lo, hi in clipped]
            return _OffsetCurveBounds(spans, c0_knots, (first, last), None)

        ba = BasisAdaptor(basis, first, last)
        speed, accel = _curve_bounds(ba, dimension)
        return _OffsetCurveBounds(
            ((first, last, speed, accel or 0.0),),
            (),
            (first, last),
            period,
            force_c0=(accel is None),
        )

    direction = None if dimension == 2 else tuple(oc.Direction().Coord())

    if dimension == 3:
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BSplineCurve,
            Geom_Circle,
            Geom_Ellipse,
            Geom_Line,
        )
    else:
        from OCP.Geom2d import (
            Geom2d_BezierCurve,
            Geom2d_BSplineCurve,
            Geom2d_Circle,
            Geom2d_Ellipse,
            Geom2d_Line,
        )

    if isinstance(basis, Geom_Line if dimension == 3 else Geom2d_Line):
        if dimension == 3:
            line_dir = tuple(basis.Lin().Direction().Coord())
            if _norm(_cross(line_dir, direction)) <= 1e-12:
                raise ValueError("GeomAbs_OffsetCurve: line basis direction is parallel to offset direction")
        return _OffsetCurveBounds(((first, last, 1.0, 0.0),), (), (first, last), period)

    if isinstance(basis, Geom_Circle if dimension == 3 else Geom2d_Circle):
        r = basis.Radius()
        if not (math.isfinite(r) and r > 0):
            raise ValueError("GeomAbs_OffsetCurve: invalid circle radius")
        if dimension == 2:
            pos = basis.Circ2d().Position()
            x = pos.XDirection().Coord()
            y = pos.YDirection().Coord()
            sign = 1.0 if (x[0] * y[1] - x[1] * y[0]) >= 0 else -1.0
            eff = abs(r + sign * offset)
            return _OffsetCurveBounds(((first, last, eff, eff),), (), (first, last), period)
        circ = basis.Circ()
        axis = tuple(circ.Axis().Direction().Coord())
        ndotv = _dot(axis, direction)
        if _norm(_cross(axis, direction)) == 0.0:
            eff = abs(r + offset * (1.0 if ndotv > 0 else -1.0))
            return _OffsetCurveBounds(((first, last, eff, eff),), (), (first, last), period)
        if abs(ndotv) > 1e-12:
            s_min = r * abs(ndotv)
        else:
            xdir = tuple(circ.XAxis().Direction().Coord())
            ydir = tuple(circ.YAxis().Direction().Coord())
            v1, v2 = _dot(direction, xdir), _dot(direction, ydir)
            t0 = math.atan2(-v1, v2)
            if math.ceil((first - 1e-12 - t0) / math.pi) <= math.floor((last + 1e-12 - t0) / math.pi):
                raise ValueError("GeomAbs_OffsetCurve: circle basis tangent becomes parallel to offset direction")
            s_min = r * min(
                abs(v2 * math.sin(first) + v1 * math.cos(first)),
                abs(v2 * math.sin(last) + v1 * math.cos(last)),
            )
            if s_min <= 1e-12:
                raise ValueError("GeomAbs_OffsetCurve: circle basis tangent becomes parallel to offset direction")
        sp, ac = _offset_derivatives(r, r, r, r, s_min, abs(offset))
        return _OffsetCurveBounds(((first, last, sp, ac),), (), (first, last), period)

    if isinstance(basis, Geom_Ellipse if dimension == 3 else Geom2d_Ellipse):
        a, b = basis.MajorRadius(), basis.MinorRadius()
        if not (math.isfinite(a) and math.isfinite(b) and b > 0):
            raise ValueError("GeomAbs_OffsetCurve: invalid ellipse radii")
        if dimension == 2:
            s_min = b
        else:
            elips = basis.Elips()
            axis = tuple(elips.Axis().Direction().Coord())
            ndotv = _dot(axis, direction)
            if abs(ndotv) > 1e-12:
                s_min = b * abs(ndotv)
            else:
                xdir = tuple(elips.XAxis().Direction().Coord())
                ydir = tuple(elips.YAxis().Direction().Coord())
                v1, v2 = _dot(direction, xdir), _dot(direction, ydir)
                t0 = math.atan2(-b * v1, a * v2)
                lo = first - 1e-12
                hi = last + 1e-12
                k_lo = math.ceil((lo - t0) / math.pi)
                k_hi = math.floor((hi - t0) / math.pi)
                for k in range(k_lo, k_hi + 1):
                    t = t0 + k * math.pi
                    if lo <= t <= hi:
                        raise ValueError(
                            "GeomAbs_OffsetCurve: ellipse basis tangent becomes parallel to offset direction"
                        )
                s_min = b * min(
                    abs(a * v2 * math.sin(first) + b * v1 * math.cos(first)) / b,
                    abs(a * v2 * math.sin(last) + b * v1 * math.cos(last)) / b,
                )
                if s_min <= 1e-12:
                    raise ValueError("GeomAbs_OffsetCurve: ellipse basis tangent becomes parallel to offset direction")
        sp, ac = _offset_derivatives(a, a, a, a, s_min, abs(offset))
        return _OffsetCurveBounds(((first, last, sp, ac),), (), (first, last), period)

    if isinstance(basis, Geom_BezierCurve if dimension == 3 else Geom2d_BezierCurve):
        b0, b1 = basis.FirstParameter(), basis.LastParameter()
        if first > b0 or last < b1:
            u0 = max(0.0, (first - b0) / (b1 - b0))
            u1 = min(1.0, (last - b0) / (b1 - b0))
            segmented = None
            if u1 > u0:
                try:
                    arc = basis.Copy()
                    arc.Segment(u0, u1)
                    segmented = arc
                except Exception:
                    segmented = None
            if segmented is not None:
                spans = _bound_bezier_arc(segmented, first, last, offset, dimension, direction)
            else:
                arc_spans = _bound_bezier_arc(basis, b0, b1, offset, dimension, direction)
                spans = [(first, last, max(s[2] for s in arc_spans), max(s[3] for s in arc_spans))]
        else:
            spans = _bound_bezier_arc(basis, first, last, offset, dimension, direction)
        return _OffsetCurveBounds(spans, (), (first, last), period)

    if isinstance(basis, Geom_BSplineCurve if dimension == 3 else Geom2d_BSplineCurve):
        deg = basis.Degree()
        c0_knots = []
        arcs, b_period, u0 = _bspline_canonical_arcs(basis, dimension)
        endpoint_tol = 4 * math.ulp(max(abs(first), abs(last)))
        if b_period is not None:
            period_tol = 4 * math.ulp(max(abs(first), abs(last), b_period))
            if last - first >= b_period - period_tol:
                for i in range(1, basis.NbKnots()):
                    mult = basis.Multiplicity(i)
                    if mult >= deg:
                        raise ValueError(
                            "GeomAbs_OffsetCurve: basis B-spline is only C0 (offset curve is discontinuous)"
                        )
                    if mult == deg - 1:
                        c0_knots.append(basis.Knot(i))
                spans = []
                for arc, k0, k1 in arcs:
                    spans.extend(_bound_bezier_arc(arc, k0, k1, offset, dimension, direction))
                return _OffsetCurveBounds(spans, c0_knots, (u0, u0 + b_period), b_period)
            period = None
            for i in range(1, basis.NbKnots()):
                k0 = basis.Knot(i)
                mult = basis.Multiplicity(i)
                m_lo = math.floor((first - k0) / b_period)
                m_hi = math.ceil((last - k0) / b_period)
                for m in range(m_lo, m_hi + 1):
                    k = k0 + m * b_period
                    if mult >= deg and first - endpoint_tol <= k <= last + endpoint_tol:
                        raise ValueError(
                            "GeomAbs_OffsetCurve: basis B-spline is only C0 (offset curve is discontinuous)"
                        )
                    if mult == deg - 1 and first < k < last:
                        c0_knots.append(k)
        else:
            period = None
            for i in range(2, basis.NbKnots()):
                k = basis.Knot(i)
                mult = basis.Multiplicity(i)
                if mult >= deg and first - endpoint_tol <= k <= last + endpoint_tol:
                    raise ValueError("GeomAbs_OffsetCurve: basis B-spline is only C0 (offset curve is discontinuous)")
                if mult == deg - 1 and first < k < last:
                    c0_knots.append(k)
        spans = []
        for arc, arc_a, arc_b, lo, hi in _clip_canonical_arcs(arcs, b_period, u0, first, last):
            arc_spans = _bound_bezier_arc(arc, arc_a, arc_b, offset, dimension, direction)
            if arc_a == lo and arc_b == hi:
                spans.extend(arc_spans)
            else:
                spans.append((lo, hi, max(s[2] for s in arc_spans), max(s[3] for s in arc_spans)))
        return _OffsetCurveBounds(spans, c0_knots, (first, last), period)

    raise ValueError(f"GeomAbs_OffsetCurve: unsupported basis curve {type(basis).__name__}")


def offset_extrusion_bounds(adaptor):
    v0, v1 = adaptor.FirstVParameter(), adaptor.LastVParameter()
    if not (math.isfinite(v0) and math.isfinite(v1) and v1 > v0):
        return None
    v0, v1 = v0 - (v1 - v0), v1 + (v1 - v0)
    return _OffsetExtrusionBounds(offset_curve_bounds(adaptor.BasisCurve(), 3), v0, v1)


def _bezier_offset_hull(arc, span, offset, c0, ehat, nhat):
    """Certified convex-hull data for a 2D non-rational offset Bezier arc over `span`.
    Returns `(poles, u_hull, monotone_normal_dist)` where `monotone_normal_dist` is
    certified when `C'(t) . ehat >= 0` on the arc (or `None` otherwise); returns
    `None` if rational, degenerate, or turning >= pi/2."""
    if arc.IsRational() or not (math.isfinite(span) and span > 0.0):
        return None
    poles = [arc.Pole(i).Coord() for i in range(1, arc.NbPoles() + 1)]
    deg = len(poles) - 1
    if deg < 1:
        return None
    b1 = [(deg * (q[0] - p[0]) / span, deg * (q[1] - p[1]) / span) for p, q in zip(poles, poles[1:])]
    hodo = [(y, -x) for x, y in b1]
    hodo_norms = [math.hypot(x, y) for x, y in hodo]
    max_hodo = max(hodo_norms, default=0.0)
    if max_hodo <= 0.0 or any(n <= 1e-12 * max_hodo for n in hodo_norms):
        return None
    avg_x = sum(x for x, _ in hodo)
    avg_y = sum(y for _, y in hodo)
    avg_n = math.hypot(avg_x, avg_y)
    if avg_n <= 1e-12 * max_hodo:
        return None
    dx, dy = avg_x / avg_n, avg_y / avg_n
    angles = []
    s_min = math.inf
    for x, y in hodo:
        dot = dx * x + dy * y
        if dot <= 0.0:
            return None
        s_min = min(s_min, dot)
        angles.append(math.atan2(dx * y - dy * x, dot))
    a_min, a_max = min(angles), max(angles)
    half = 0.5 * (a_max - a_min)
    if half >= 0.49 * math.pi:
        return None
    base_angle = math.atan2(dy, dx)
    th0, th1, thm = base_angle + a_min, base_angle + a_max, base_angle + 0.5 * (a_min + a_max)
    inv_cos = 1.0 / math.cos(half)
    u_hull = (
        (math.cos(th0), math.sin(th0)),
        (math.cos(th1), math.sin(th1)),
        (math.cos(thm) * inv_cos, math.sin(thm) * inv_cos),
    )
    monotone_dist = None
    if ehat is not None and s_min > 1e-12 * max_hodo:
        ex, ey = ehat
        nx, ny = nhat
        if deg >= 2:
            b2 = [((deg - 1) * (q[0] - p[0]) / span, (deg - 1) * (q[1] - p[1]) / span) for p, q in zip(b1, b1[1:])]
            w1 = max(math.hypot(x, y) for x, y in b2)
        else:
            w1 = 0.0
        min_proj = min(x * ex + y * ey for x, y in b1)
        if min_proj - abs(offset) * (w1 / s_min) >= 0.0:
            c0_n = c0[0] * nx + c0[1] * ny
            p_n = [px * nx + py * ny for px, py in poles]
            u_n = [offset * (ux * nx + uy * ny) for ux, uy in u_hull]
            monotone_dist = max(abs(min(p_n) + min(u_n) - c0_n), abs(max(p_n) + max(u_n) - c0_n))
    return poles, u_hull, monotone_dist


def offset_trim_reach(curve, segment_distance):
    """Return `reach(t0, t1, a, b, shift)` for a 2D `GeomAbs_OffsetCurve` trim."""
    from OCP.Geom2d import Geom2d_BezierCurve, Geom2d_BSplineCurve

    bounds = offset_curve_bounds(curve, 2)
    oc = _extract_offset_curve(curve, 2)
    offset = oc.Offset()
    basis = _unwrap_basis(oc.BasisCurve(), 2)
    arcs_of = None
    if isinstance(basis, Geom2d_BSplineCurve):
        canon_arcs, b_period, u0 = _bspline_canonical_arcs(basis, 2)

        def arcs_of(t0, t1):
            return [
                (arc, arc_b - arc_a)
                for arc, arc_a, arc_b, _lo, _hi in _clip_canonical_arcs(canon_arcs, b_period, u0, t0, t1)
            ]

    elif isinstance(basis, Geom2d_BezierCurve):
        low, high = basis.FirstParameter(), basis.LastParameter()

        def arcs_of(t0, t1):
            u0 = max(0.0, (t0 - low) / (high - low))
            u1 = min(1.0, (t1 - low) / (high - low))
            if u1 > u0:
                try:
                    arc = basis.Copy()
                    arc.Segment(u0, u1)
                    return [(arc, t1 - t0)]
                except Exception:
                    pass
            return [(basis, high - low)]

    def reach(t0, t1, a, b, shift):
        c0 = curve.Value(t0).Coord()
        c1 = curve.Value(t1).Coord()
        sx, sy = shift
        gap = max(math.dist(a, (c0[0] + sx, c0[1] + sy)), math.dist(b, (c1[0] + sx, c1[1] + sy)))
        if t1 <= t0:
            return gap
        local_speed, local_accel = bounds.local(t0, t1)
        deriv = local_speed * (t1 - t0) / 2 if local_accel is None else local_accel * (t1 - t0) ** 2 / 8
        hull = None
        if arcs_of is not None and local_accel is not None:
            try:
                cdx, cdy = c1[0] - c0[0], c1[1] - c0[1]
                clen = math.hypot(cdx, cdy)
                ehat = (cdx / clen, cdy / clen) if clen > 1e-12 else None
                nhat = (-ehat[1], ehat[0]) if ehat is not None else None
                items = [_bezier_offset_hull(arc, span, offset, c0, ehat, nhat) for arc, span in arcs_of(t0, t1)]
                if items and all(item is not None for item in items):
                    if all(item[2] is not None for item in items):
                        hull = max(item[2] for item in items)
                    else:
                        hull = max(
                            segment_distance((px + offset * ux + sx, py + offset * uy + sy), a, b)
                            for poles, u_hull, _ in items
                            for px, py in poles
                            for ux, uy in u_hull
                        )
            except Exception:
                hull = None
        return gap + (min(deriv, hull) if hull is not None else deriv)

    return reach
