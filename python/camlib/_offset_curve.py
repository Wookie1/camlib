"""Internal helpers for offset-curve bounds computation (issue #666)."""

from bisect import bisect_left, bisect_right
from fractions import Fraction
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


def _arc_to_exact_hp(arc):
    """Extract exact rational homogeneous poles `[(wp_tuple, w), ...]` and `is_rational`."""
    n = arc.NbPoles()
    if n < 2:
        raise ValueError("GeomAbs_OffsetCurve: arc must have at least two control points")
    pts = [tuple(Fraction(c) for c in arc.Pole(i).Coord()) for i in range(1, n + 1)]
    weights = [Fraction(arc.Weight(i)) for i in range(1, n + 1)]
    if min(weights) <= 0:
        raise ValueError("GeomAbs_OffsetCurve: all weights must be positive")
    hp = [(tuple(w * c for c in p), w) for p, w in zip(pts, weights)]
    return hp, bool(arc.IsRational())


def _split_exact_hp(hp, u):
    """Exact rational de Casteljau split of homogeneous poles at `u` (Fraction) -> (left, right)."""
    one_minus_u = 1 - u
    left = [hp[0]]
    right = [hp[-1]]
    cur = list(hp)
    dim = len(hp[0][0])
    for _ in range(len(hp) - 1):
        nxt = [
            (
                tuple(one_minus_u * p0[k] + u * p1[k] for k in range(dim)),
                one_minus_u * w0 + u * w1,
            )
            for (p0, w0), (p1, w1) in zip(cur, cur[1:])
        ]
        left.append(nxt[0])
        right.append(nxt[-1])
        cur = nxt
    right.reverse()
    return left, right


def _segment_exact_hp(hp, a, b, lo, hi):
    """Exact rational de Casteljau restriction of homogeneous Bezier poles on `[a, b]` to `[lo, hi]`."""
    fa, fb, flo, fhi = Fraction(a), Fraction(b), Fraction(lo), Fraction(hi)
    if flo == fa and fhi == fb:
        return hp
    cur = hp
    span = fb - fa
    if flo > fa:
        _, cur = _split_exact_hp(cur, (flo - fa) / span)
        span = fb - flo
    if fhi < fb:
        cur, _ = _split_exact_hp(cur, (fhi - flo) / span)
    return cur


def _local_derivatives(hp_exact, span, order, center=False):
    """The poles of a homogeneous Bezier arc over a parameter interval `span` long, and of its first `order`
    derivatives: `(pts, weights, numerators, denominators)` in float, `numerators[k]` and `denominators[k]` the poles
    of the k-th derivative of the weighted position and of the weight (empty past the arc's degree). Positions are
    taken from the arc's first pole, or from the middle of its chord (`center`).

    The differences are exact, and only the results are rounded. An edge that ends a hair inside a knot span leaves an
    arc 1e-10 long, whose poles differ by 1e-10 and their second differences by 1e-20: taken in float, those are the
    rounding of the poles themselves, and divided by the span two and three times they bounded the second derivative of
    a gently curved offset wall by tens of thousands."""
    dim = len(hp_exact[0][0])
    first, w0 = hp_exact[0]
    last, w1 = hp_exact[-1]
    origin = tuple((first[k] / w0 + last[k] / w1) / 2 if center else first[k] / w0 for k in range(dim))
    span = Fraction(span)
    top = [tuple(wp[k] - w * origin[k] for k in range(dim)) for wp, w in hp_exact]
    bottom = [(w,) for _, w in hp_exact]
    pts = [tuple(float(c / w) for c in p) for p, (w,) in zip(top, bottom)]

    def rounded(poles):
        return [tuple(float(c) for c in p) for p in poles]

    def derivative(poles):
        scale = (len(poles) - 1) / span
        return [tuple(scale * (b - a) for a, b in zip(p, q)) for p, q in zip(poles, poles[1:])]

    numerators, denominators = [rounded(top)], [rounded(bottom)]
    for _ in range(order):
        top, bottom = derivative(top), derivative(bottom)
        numerators.append(rounded(top))
        denominators.append(rounded(bottom))
    return pts, [w for (w,) in denominators[0]], numerators, denominators


def _bezier_bounds_exact_hp(hp_exact, span):
    """Convex-hull bounds for rational Bezier first/second derivatives from exact homogeneous poles."""
    if not math.isfinite(span) or span <= 0.0:
        raise ValueError("GeomAbs_OffsetCurve: invalid parameter interval")
    pts, weights, (_, n1, n2), (_, w1, w2) = _local_derivatives(hp_exact, span, 2)
    w_min = min(weights)
    if w_min <= 0.0:
        raise ValueError("GeomAbs_OffsetCurve: all weights must be positive")
    radius = max((_norm(p) for p in pts), default=0.0)
    n1max = max(map(_norm, n1), default=0.0)
    n2max = max(map(_norm, n2), default=0.0)
    w1max = max(map(_norm, w1), default=0.0)
    w2max = max(map(_norm, w2), default=0.0)
    speed = (n1max + w1max * radius) / w_min
    accel = (n2max + w2max * radius + 2.0 * w1max * speed) / w_min
    return speed, accel


def _bound_bezier_hp(hp0, t0, t1, offset, dimension, direction):
    if not (math.isfinite(t1 - t0) and t1 > t0):
        raise ValueError("GeomAbs_OffsetCurve: invalid parameter interval")
    half = Fraction(1, 2)

    def _subdivide(hp, a, b, span, depth):
        shifted, local_weights, (_, n1, n2, n3), (_, d1, d2, d3) = _local_derivatives(hp, span, 3, center=True)
        w_min = min(local_weights)
        w_max = max(local_weights)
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
            left, right = _split_exact_hp(hp, half)
            mid = 0.5 * (a + b)
            return _subdivide(left, a, mid, span / 2, depth + 1) + _subdivide(right, mid, b, span / 2, depth + 1)
        if depth < _TIGHTEN_DEPTH and s_min < 0.75 * w0:
            left, right = _split_exact_hp(hp, half)
            mid = 0.5 * (a + b)
            return _subdivide(left, a, mid, span / 2, depth + 1) + _subdivide(right, mid, b, span / 2, depth + 1)
        sp, ac = _offset_derivatives(m1, m2, w1, w2, s_min * (1.0 - 1e-12), abs(offset))
        return [(a, b, sp * (1.0 + 1e-12), ac * (1.0 + 1e-12))]

    return _subdivide(hp0, t0, t1, Fraction(t1) - Fraction(t0), 0)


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
    """Extract exact rational Bezier arcs directly from a B-spline's original poles,
    weights, and knot sequence via local per-span exact `Fraction` Boehm knot insertion
    in O(M * p^2) time (no OCCT floating-point conversion or `Segment`, zero cancellation).
    Returns `(arcs, period, u0)` where each entry of `arcs` is `(hp_exact, is_rational, k0, k1)`."""
    p = basis.Degree()
    n_orig = basis.NbPoles()
    if p < 1 or n_orig < 2:
        raise ValueError("GeomAbs_OffsetCurve: B-spline conversion produced no arcs")
    ks = basis.KnotSequence()
    knots = [Fraction(ks.Value(i)) for i in range(ks.Lower(), ks.Upper() + 1)]
    n_seq = len(knots) - p - 1
    if n_seq < p + 1:
        raise ValueError("GeomAbs_OffsetCurve: B-spline conversion produced no arcs")
    orig_pts = [tuple(Fraction(c) for c in basis.Pole(i).Coord()) for i in range(1, n_orig + 1)]
    orig_weights = [Fraction(basis.Weight(i)) for i in range(1, n_orig + 1)]
    if min(orig_weights) <= 0:
        raise ValueError("GeomAbs_OffsetCurve: all weights must be positive")
    hp = [
        (tuple(orig_weights[idx % n_orig] * c for c in orig_pts[idx % n_orig]), orig_weights[idx % n_orig])
        for idx in range(n_seq)
    ]
    dim = len(hp[0][0])
    is_rational = bool(basis.IsRational())
    period = basis.Period() if basis.IsPeriodic() else None
    u_first = Fraction(basis.FirstParameter())
    u_last = Fraction(basis.LastParameter())

    def _insert_local(lk, lhp, u, pos):
        s = 0
        j = pos
        while j >= 0 and lk[j] == u:
            s += 1
            j -= 1
        for _ in range(p - s):
            nxt = list(lhp[: pos - p + 1])
            for i in range(pos - p + 1, pos - s + 1):
                alpha = (u - lk[i]) / (lk[i + p] - lk[i])
                one_m = 1 - alpha
                p0, w0 = lhp[i - 1]
                p1, w1 = lhp[i]
                nxt.append((tuple(one_m * p0[d] + alpha * p1[d] for d in range(dim)), one_m * w0 + alpha * w1))
            nxt.extend(lhp[pos - s :])
            lk = lk[: pos + 1] + [u] + lk[pos + 1 :]
            lhp = nxt
            pos += 1
            s += 1
        return lk, lhp, pos

    arcs = []
    k = p
    while k < n_seq and knots[k] < u_first:
        k += 1
    while k < n_seq and knots[k] < u_last:
        while k + 1 < n_seq and knots[k + 1] == knots[k]:
            k += 1
        if k >= n_seq or knots[k] >= u_last:
            break
        u0 = knots[k]
        u1 = knots[k + 1]
        loc_k = list(knots[k - p : k + p + 2])
        loc_hp = list(hp[k - p : k + 1])
        loc_k, loc_hp, pos0 = _insert_local(loc_k, loc_hp, u0, p)
        pos1 = pos0 + 1
        while pos1 + 1 < len(loc_k) and loc_k[pos1 + 1] == u1:
            pos1 += 1
        loc_k, loc_hp, _ = _insert_local(loc_k, loc_hp, u1, pos1)
        arcs.append((loc_hp[pos0 - p : pos0 + 1], is_rational, float(u0), float(u1)))
        k += 1
    if not arcs:
        raise ValueError("GeomAbs_OffsetCurve: B-spline conversion produced no arcs")
    return arcs, period, float(u_first)


def _clip_canonical_arcs(arcs, period, u0, first, last, starts=None, ends=None):
    """Restrict canonical exact Bezier arcs `(hp, is_rational, k0, k1)` to `[first, last]`
    in O(log M + K) via binary search and exact `Fraction` de Casteljau subdivision.
    Returns `(hp_sub, is_rational, lo, hi)` covering every positive-width overlap."""
    if starts is None:
        starts = [a[2] for a in arcs]
    if ends is None:
        ends = [a[3] for a in arcs]
    selected = []
    if period is not None:
        m_lo = math.floor((first - u0) / period)
        m_hi = math.ceil((last - u0) / period) - 1
        shifts = [m * period for m in range(m_lo, max(m_lo, m_hi) + 1)]
    else:
        shifts = [0.0]
    for shift in shifts:
        i0 = bisect_right(ends, first - shift)
        i1 = bisect_left(starts, last - shift)
        for idx in range(i0, i1):
            hp, is_rational, k0, k1 = arcs[idx]
            a, b = k0 + shift, k1 + shift
            lo, hi = max(first, a), min(last, b)
            if hi <= lo:
                continue
            sub_hp = _segment_exact_hp(hp, a, b, lo, hi)
            selected.append((sub_hp, is_rational, lo, hi))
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
        from ._cad_surface import _curve_bounds

        if dimension == 3:
            from OCP.Geom import Geom_BezierCurve, Geom_BSplineCurve
            from OCP.GeomAdaptor import GeomAdaptor_Curve as BasisAdaptor
        else:
            from OCP.Geom2d import Geom2d_BezierCurve as Geom_BezierCurve, Geom2d_BSplineCurve as Geom_BSplineCurve
            from OCP.Geom2dAdaptor import Geom2dAdaptor_Curve as BasisAdaptor

        if isinstance(basis, Geom_BezierCurve):
            b0, b1 = basis.FirstParameter(), basis.LastParameter()
            if first < b0 or last > b1:
                raise ValueError(
                    f"GeomAbs_OffsetCurve: parameter range [{first:g}, {last:g}] "
                    f"extends outside basis Bezier domain [{b0:g}, {b1:g}]"
                )
        elif isinstance(basis, Geom_BSplineCurve) and not basis.IsPeriodic():
            b0, b1 = basis.FirstParameter(), basis.LastParameter()
            if first < b0 or last > b1:
                raise ValueError(
                    f"GeomAbs_OffsetCurve: parameter range [{first:g}, {last:g}] "
                    f"extends outside basis B-spline domain [{b0:g}, {b1:g}]"
                )

        if isinstance(basis, Geom_BSplineCurve) and basis.IsPeriodic():
            arcs, b_period, u0 = _bspline_canonical_arcs(basis, dimension)
            clipped = _clip_canonical_arcs(arcs, b_period, u0, first, last)
            deg = basis.Degree()
            c0_knots = []
            if period is not None:
                c0_knots = [basis.Knot(i) for i in range(1, basis.NbKnots()) if basis.Multiplicity(i) >= deg]
                spans = [
                    (k0, k1, *_bezier_bounds_exact_hp(hp, Fraction(k1) - Fraction(k0))) for hp, _rat, k0, k1 in arcs
                ]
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
            spans = [
                (lo, hi, *_bezier_bounds_exact_hp(hp, Fraction(hi) - Fraction(lo))) for hp, _rat, lo, hi in clipped
            ]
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
        if first < b0 or last > b1:
            raise ValueError(
                f"GeomAbs_OffsetCurve: parameter range [{first:g}, {last:g}] "
                f"extends outside basis Bezier domain [{b0:g}, {b1:g}]"
            )
        hp, _is_rational = _arc_to_exact_hp(basis)
        sub_hp = _segment_exact_hp(hp, b0, b1, first, last)
        spans = _bound_bezier_hp(sub_hp, first, last, offset, dimension, direction)
        return _OffsetCurveBounds(spans, (), (first, last), period)

    if isinstance(basis, Geom_BSplineCurve if dimension == 3 else Geom2d_BSplineCurve):
        deg = basis.Degree()
        c0_knots = []
        if not basis.IsPeriodic():
            b0, b1 = basis.FirstParameter(), basis.LastParameter()
            if first < b0 or last > b1:
                raise ValueError(
                    f"GeomAbs_OffsetCurve: parameter range [{first:g}, {last:g}] "
                    f"extends outside basis B-spline domain [{b0:g}, {b1:g}]"
                )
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
                for hp, _is_rational, k0, k1 in arcs:
                    spans.extend(_bound_bezier_hp(hp, k0, k1, offset, dimension, direction))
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
        for sub_hp, _is_rational, lo, hi in _clip_canonical_arcs(arcs, b_period, u0, first, last):
            spans.extend(_bound_bezier_hp(sub_hp, lo, hi, offset, dimension, direction))
        return _OffsetCurveBounds(spans, c0_knots, (first, last), period)

    raise ValueError(f"GeomAbs_OffsetCurve: unsupported basis curve {type(basis).__name__}")


def offset_extrusion_bounds(adaptor):
    v0, v1 = adaptor.FirstVParameter(), adaptor.LastVParameter()
    if not (math.isfinite(v0) and math.isfinite(v1) and v1 > v0):
        return None
    v0, v1 = v0 - (v1 - v0), v1 + (v1 - v0)
    return _OffsetExtrusionBounds(offset_curve_bounds(adaptor.BasisCurve(), 3), v0, v1)


def _bezier_offset_hull(hp_exact, is_rational, span, offset, c0, ehat, nhat):
    """Certified convex-hull data for a 2D non-rational offset Bezier arc over `span`,
    computed from exact `Fraction` poles to prevent floating-point cancellation.
    Returns `(poles_exact, u_hull, monotone_normal_dist)` where `monotone_normal_dist` is
    certified when `C'(t) . ehat > 0` on the arc (or `None` otherwise); returns
    `None` if rational, degenerate, or turning >= pi/2."""
    if is_rational or not (math.isfinite(span) and span > 0.0):
        return None
    poles_f = [(wp[0] / w, wp[1] / w) for wp, w in hp_exact]
    deg = len(poles_f) - 1
    if deg < 1:
        return None
    fspan = Fraction(span)
    b1_f = [(deg * (q[0] - p[0]) / fspan, deg * (q[1] - p[1]) / fspan) for p, q in zip(poles_f, poles_f[1:])]
    b1 = [(float(x), float(y)) for x, y in b1_f]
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
    a_min = min(angles) - 1e-12
    a_max = max(angles) + 1e-12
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
            b2_f = [
                ((deg - 1) * (q[0] - p[0]) / fspan, (deg - 1) * (q[1] - p[1]) / fspan) for p, q in zip(b1_f, b1_f[1:])
            ]
            w1 = max(math.hypot(float(x), float(y)) for x, y in b2_f)
        else:
            w1 = 0.0
        min_proj = min(x * ex + y * ey for x, y in b1)
        if min_proj - abs(offset) * (w1 / s_min) * (1.0 + 1e-12) > 0.0:
            fc0_x, fc0_y = Fraction(c0[0]), Fraction(c0[1])
            p_n = [float(px - fc0_x) * nx + float(py - fc0_y) * ny for px, py in poles_f]
            u_n = [offset * (ux * nx + uy * ny) for ux, uy in u_hull]
            scale = max(1.0, abs(offset), max((abs(v) for v in p_n), default=0.0))
            monotone_dist = max(abs(min(p_n) + min(u_n)), abs(max(p_n) + max(u_n))) + 16.0 * math.ulp(scale)
    return poles_f, u_hull, monotone_dist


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
        canon_starts = [a[2] for a in canon_arcs]
        canon_ends = [a[3] for a in canon_arcs]
        b_low = None if b_period is not None else basis.FirstParameter()
        b_high = None if b_period is not None else basis.LastParameter()

        def arcs_of(t0, t1):
            if b_low is not None and (t0 < b_low or t1 > b_high):
                return None
            return [
                (sub_hp, is_rational, hi - lo)
                for sub_hp, is_rational, lo, hi in _clip_canonical_arcs(
                    canon_arcs, b_period, u0, t0, t1, canon_starts, canon_ends
                )
            ]

    elif isinstance(basis, Geom2d_BezierCurve):
        low, high = basis.FirstParameter(), basis.LastParameter()
        base_hp, base_rat = _arc_to_exact_hp(basis)

        def arcs_of(t0, t1):
            if t0 < low or t1 > high:
                return None
            return [(_segment_exact_hp(base_hp, low, high, t0, t1), base_rat, t1 - t0)]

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
                arc_list = arcs_of(t0, t1)
                if arc_list:
                    cdx, cdy = c1[0] - c0[0], c1[1] - c0[1]
                    clen = math.hypot(cdx, cdy)
                    ehat = (cdx / clen, cdy / clen) if clen > 0.0 else None
                    nhat = (-ehat[1], ehat[0]) if ehat is not None else None
                    items = [_bezier_offset_hull(hp, rat, span, offset, c0, ehat, nhat) for hp, rat, span in arc_list]
                    if items and all(item is not None for item in items):
                        if all(item[2] is not None for item in items):
                            hull = max(item[2] for item in items)
                        else:
                            fa_x, fa_y = Fraction(a[0]) - Fraction(sx), Fraction(a[1]) - Fraction(sy)
                            seg_b = (b[0] - a[0], b[1] - a[1])
                            hull = max(
                                segment_distance(
                                    (float(px - fa_x) + offset * ux, float(py - fa_y) + offset * uy),
                                    (0.0, 0.0),
                                    seg_b,
                                )
                                for poles_f, u_hull, _ in items
                                for px, py in poles_f
                                for ux, uy in u_hull
                            ) + 16.0 * math.ulp(max(1.0, abs(offset), math.hypot(*seg_b)))
            except Exception:
                hull = None
        return gap + (min(deriv, hull) if hull is not None else deriv)

    return reach
