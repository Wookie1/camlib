"""Checks of docs/multi-axis.md section 5 (swept volume and stock).

What would falsify the section:
 V1  the closed-form interval where a line meets the sweep of a cone
     frustum (or cylinder) translated along a chord differing from brute
     force over a grid of the line and of the chord;
 V2  the window lemma (5.3): a point of the inner reference cylinder
     outside the true tool, or a point of the true tool's window outside the
     outer reference cylinder, for a reference pose within (e, delta) of the
     true one;
 V3  for a flat cutter whose tip moves on a line while its axis turns on a
     great circle: a point the true sweep contains lying outside the outer
     set, or a point of the inner set that no pose of the true motion
     contains - for whole-tool pieces (5.2) and for windows (5.3, 5.4);
 V4  the same for a ball end (5.5: the ball's centre path).
Each check prints PASS or FAIL with its worst margin; V3 also prints the
width of the band between inner and outer for both methods at equal work.
"""

import sys

import numpy as np

from mx import report, slerp, unit

rng = np.random.default_rng(23)


def frustum_interval(c, e, b0, d, k, h0, h1, A, m, tol=1e-9, witness=False):
    """x-interval where the line c + x e meets the sweep, over s in [0, 1],
    of the frustum {b + h k + r n: h0 <= h <= h1, r <= A + m h} whose base
    point moves b = b0 + s d. Returns (lo, hi) or None (section 5.6); with
    `witness`, also the s at which each end is reached."""
    al, be, ga = (c - b0) @ k, e @ k, d @ k
    U = (c - b0) - al * k
    E = e - be * k
    D = d - ga * k
    w = A + m * al
    a11 = E @ E - m * m * be * be
    a12 = -(E @ D) + m * m * be * ga
    a22 = D @ D - m * m * ga * ga
    b1 = U @ E - m * be * w
    b2 = -(U @ D) + m * ga * w
    c0 = U @ U - w * w

    def roots(qa, qb, qc):
        if abs(qa) < 1e-14 * (abs(qb) + abs(qc) + 1.0):
            return [] if abs(qb) < 1e-300 else [-qc / qb]
        disc = qb * qb - 4 * qa * qc
        if disc < 0:
            if disc > -1e-9 * (qb * qb + abs(4 * qa * qc)):
                return [-qb / (2 * qa)]
            return []
        r = np.sqrt(disc)
        return [(-qb - r) / (2 * qa), (-qb + r) / (2 * qa)]

    cand = []
    # 1. Where the conic's tangent is along s.
    if abs(a22) > 1e-14:
        # s = -(a12 x + b2) / a22
        p, q = -a12 / a22, -b2 / a22
        for x in roots(
            a11 + 2 * a12 * p + a22 * p * p, 2 * (a12 * q + a22 * p * q + b1 + b2 * p), a22 * q * q + 2 * b2 * q + c0
        ):
            cand.append((x, p * x + q))
    # 2. The conic on each boundary line; 3. the lines' corners.
    fixed_s = [0.0, 1.0]
    for hc in (h0, h1):
        if abs(be) > 1e-12:
            # x = (hc - al + ga s) / be
            p, q = ga / be, (hc - al) / be
            for s in roots(
                a11 * p * p + 2 * a12 * p + a22,
                2 * (a11 * p * q + a12 * q + b1 * p + b2),
                a11 * q * q + 2 * b1 * q + c0,
            ):
                cand.append((p * s + q, s))
            for s in (0.0, 1.0):
                cand.append((p * s + q, s))
        elif abs(ga) > 1e-12:
            fixed_s.append((al - hc) / ga)
    for s in fixed_s:
        for x in roots(a11, 2 * (a12 * s + b1), a22 * s * s + 2 * b2 * s + c0):
            cand.append((x, s))
    lo, hi = np.inf, -np.inf
    s_lo = s_hi = None
    scale = 1.0 + abs(c0)
    for x, s in cand:
        h = al + be * x - ga * s
        if s < -tol or s > 1 + tol or h < h0 - tol or h > h1 + tol or A + m * h < -tol:
            continue
        if a11 * x * x + 2 * a12 * x * s + a22 * s * s + 2 * b1 * x + 2 * b2 * s + c0 > tol * scale:
            continue
        if x < lo:
            lo, s_lo = x, s
        if x > hi:
            hi, s_hi = x, s
    if lo > hi:
        return None
    return (lo, hi, s_lo, s_hi) if witness else (lo, hi)


def capsule_interval(c, e, b0, d, radius):
    """Line against the sweep of a ball of `radius` centred on b0 + s d."""
    if radius <= 0:
        return None
    # A ball is the frustum test without a height window: solve directly.
    U, dd = c - b0, d @ d
    cand = []
    for s in (0.0, 1.0):
        v = U - s * d
        bq, cq = e @ v, v @ v - radius * radius
        disc = bq * bq - cq
        if disc >= 0:
            cand += [-bq - np.sqrt(disc), -bq + np.sqrt(disc)]
    if dd > 0:
        # Infinite cylinder about the chord, kept where its foot is on the chord.
        ep = e - (e @ d) / dd * d
        up = U - (U @ d) / dd * d
        qa, qb, qc = ep @ ep, 2 * (ep @ up), up @ up - radius * radius
        if qa > 1e-14:
            disc = qb * qb - 4 * qa * qc
            if disc >= 0:
                for x in ((-qb - np.sqrt(disc)) / (2 * qa), (-qb + np.sqrt(disc)) / (2 * qa)):
                    if 0.0 <= ((U + x * e) @ d) / dd <= 1.0:
                        cand.append(x)
    return (min(cand), max(cand)) if cand else None


def v1_primitive():
    worst_out = worst_end = 0.0
    worst_wit = -np.inf
    hits = 0
    for case in range(300):
        k = unit(rng.normal(size=3))
        h0 = rng.uniform(-2, 2)
        h1 = h0 + rng.uniform(0.2, 15)
        m = 0.0 if case % 2 == 0 else rng.uniform(-0.3, 0.6)
        A = rng.uniform(1.0, 8.0) - min(m * h0, m * h1)  # radius positive on [h0, h1]
        b0 = rng.uniform(-10, 10, size=3)
        d = rng.normal(size=3) * rng.uniform(0.0, 20.0)
        if case % 7 == 0:
            d = k * rng.uniform(-10, 10)  # plunge along the axis
        if case % 11 == 0:
            d = np.zeros(3)
        e = unit(rng.normal(size=3))
        if case % 5 == 0:
            e = k.copy()  # line along the tool axis
        if case % 13 == 0:
            e = unit(np.cross(k, rng.normal(size=3)))  # line square to the axis
        c = b0 + 0.5 * d + rng.normal(size=3) * 4.0
        got = frustum_interval(c, e, b0, d, k, h0, h1, A, m, witness=True)
        xs = np.linspace(-60, 60, 3001)
        ss = np.linspace(0, 1, 801)
        P = c[None, None, :] + xs[:, None, None] * e - b0 - ss[None, :, None] * d
        h = P @ k
        r = np.linalg.norm(P - h[..., None] * k, axis=2)
        inside = ((h >= h0) & (h <= h1) & (r <= A + m * h)).any(axis=1)
        if got is not None:
            # Each end of the closed form is a point of the sweep: evaluate
            # the frustum's own inequalities there, at the s it names.
            for x, sw in ((got[0], got[2]), (got[1], got[3])):
                q = c + x * e - b0 - sw * d
                hq = q @ k
                rq = np.linalg.norm(q - hq * k)
                worst_wit = max(worst_wit, -sw, sw - 1, h0 - hq, hq - h1, rq - (A + m * hq))
        if not inside.any():
            continue
        hits += 1
        if got is None:
            worst_out = np.inf
            continue
        lo, hi = xs[inside][0], xs[inside][-1]
        worst_out = max(worst_out, got[0] - lo, hi - got[1])  # brute points outside the closed form
        worst_end = max(worst_end, lo - got[0], got[1] - hi)  # closed form beyond the brute-force grid
    return report(
        "V1 line against a translated frustum",
        worst_out < 1e-7 and worst_wit < 1e-7 and hits > 100,
        f"{hits} hits: brute-force points outside the closed form by at most {max(worst_out, 0):.1e} mm; the ends "
        f"of the closed form violate the frustum's inequalities by at most {max(worst_wit, 0):.1e}; closed form "
        f"reaches up to {worst_end:.3f} mm beyond the brute-force grid (0.04 mm by 1/800 of the chord; thin slivers)",
    )


def v2_window_lemma():
    worst_in = worst_out = 0.0
    for _ in range(3000):
        R = rng.uniform(1.0, 10.0)
        U = rng.uniform(0.05, 3.0)
        e = rng.uniform(0.0, 0.2)
        delta = rng.uniform(0.0, 0.3)
        a = unit(rng.normal(size=3))
        side = unit(np.cross(a, rng.normal(size=3)))
        dl = rng.uniform(0, delta)
        abar = np.cos(dl) * a + np.sin(dl) * side
        c = rng.normal(size=3) * 10
        cr = c + unit(rng.normal(size=3)) * rng.uniform(0, e)
        # Inner: reference cylinder radius R - e - U sin(delta), half-height U.
        rin = R - e - U * np.sin(delta)
        n = 400
        if rin > 0:
            u = rng.uniform(-U, U, size=n)
            rr = rin * np.sqrt(rng.uniform(0, 1, size=n))
            ph = rng.uniform(0, 2 * np.pi, size=n)
            m1 = unit(np.cross(abar, rng.normal(size=3)))
            m2 = np.cross(abar, m1)
            x = cr + u[:, None] * abar + rr[:, None] * (np.cos(ph)[:, None] * m1 + np.sin(ph)[:, None] * m2)
            xi = (x - c) @ a
            rad = np.linalg.norm((x - c) - xi[:, None] * a, axis=1)
            worst_in = max(worst_in, (rad / R).max(), (np.abs(xi) / (e + U + rin * np.sin(delta))).max())
        # Outer: true window (radius R, half-height U) inside the reference
        # cylinder radius R + e + U sin(delta), half-height U + e + R sin(delta).
        u = rng.uniform(-U, U, size=n)
        rr = R * np.sqrt(rng.uniform(0, 1, size=n))
        ph = rng.uniform(0, 2 * np.pi, size=n)
        m1 = unit(np.cross(a, rng.normal(size=3)))
        m2 = np.cross(a, m1)
        x = c + u[:, None] * a + rr[:, None] * (np.cos(ph)[:, None] * m1 + np.sin(ph)[:, None] * m2)
        xi = (x - cr) @ abar
        rad = np.linalg.norm((x - cr) - xi[:, None] * abar, axis=1)
        worst_out = max(
            worst_out, (rad / (R + e + U * np.sin(delta))).max(), (np.abs(xi) / (U + e + R * np.sin(delta))).max()
        )
    return report(
        "V2 window lemma",
        worst_in <= 1.0 + 1e-12 and worst_out <= 1.0 + 1e-12,
        f"worst coordinate / allowed: inner {worst_in:.4f}, outer {worst_out:.4f}",
    )


class Motion:
    """Tip on a line, axis on a great circle, both linear in s."""

    def __init__(self, w0, w1, a0, a1):
        self.w0, self.w1, self.a0, self.a1 = w0, w1, a0, a1
        self.omega = np.arccos(np.clip(a0 @ a1, -1, 1))

    def tip(self, s):
        return self.w0 + s * (self.w1 - self.w0)

    def axis(self, s):
        return slerp(self.a0, self.a1, s)


def union(intervals):
    out = []
    for lo, hi in sorted(i for i in intervals if i is not None):
        if out and lo <= out[-1][1]:
            out[-1][1] = max(out[-1][1], hi)
        else:
            out.append([lo, hi])
    return out


def contains(intervals, x, margin=0.0):
    return any(lo - margin <= x <= hi + margin for lo, hi in intervals)


def whole_tool_bounds(mo, R, Hc, n, c, e):
    """5.2: n pieces, each the tool at its middle axis moved along the tip chord."""
    outer, inner = [], []
    delta = mo.omega / (2 * n)
    eps = np.hypot(R, Hc) * 2 * np.sin(delta / 2)
    for i in range(n):
        s0, s1 = i / n, (i + 1) / n
        k = mo.axis(0.5 * (s0 + s1))
        b0, d = mo.tip(s0), mo.tip(s1) - mo.tip(s0)
        outer.append(frustum_interval(c, e, b0, d, k, -eps, Hc + eps, R + eps, 0.0))
        if R - eps > 0 and Hc - 2 * eps > 0:
            inner.append(frustum_interval(c, e, b0, d, k, eps, Hc - eps, R - eps, 0.0))
    return union(outer), union(inner), eps


def window_bounds(mo, R, Hc, bands, n_mid, n_end, c, e, end_bands=1):
    """5.3-5.4: windows of half-height U along the tool, each with its own
    pieces and its own centre chord; the end windows take more pieces."""
    U = Hc / (2 * bands)
    outer, inner = [], []
    worst = [0.0, 0.0]
    for j in range(bands):
        hbar = (2 * j + 1) * U
        n = n_end if j < end_bands or j >= bands - end_bands else n_mid
        delta = mo.omega / (2 * n)
        err = hbar * (mo.omega / n) ** 2 / 8.0
        for i in range(n):
            s0, s1 = i / n, (i + 1) / n
            k = mo.axis(0.5 * (s0 + s1))
            c0 = mo.tip(s0) + hbar * mo.axis(s0)
            c1 = mo.tip(s1) + hbar * mo.axis(s1)
            grow = U + err + R * np.sin(delta)
            outer.append(frustum_interval(c, e, c0, c1 - c0, k, -grow, grow, R + err + U * np.sin(delta), 0.0))
            # Inner: taller than the window by a quarter so neighbours overlap,
            # but never beyond the tool's real ends.
            rin = R - err - 1.25 * U * np.sin(delta)
            room = min(hbar, Hc - hbar) - err - rin * np.sin(delta)
            uin = min(1.25 * U, room)
            if rin > 0 and uin > 0:
                inner.append(frustum_interval(c, e, c0, c1 - c0, k, -uin, uin, rin, 0.0))
            if j >= end_bands and j < bands - end_bands:
                worst[0] = max(worst[0], err + 1.25 * U * np.sin(delta))
            else:
                worst[1] = max(worst[1], err + R * np.sin(delta))
    return union(outer), union(inner), worst


def truth(mo, R, Hc, c, e, xs, ss, ball=False):
    """Inside-ness of each line point over the true motion: max over s of
    the margin by which the point is inside the tool (negative: outside)."""
    best = np.full(len(xs), -np.inf)
    for s in ss:
        a, w = mo.axis(s), mo.tip(s)
        P = c[None, :] + xs[:, None] * e - w
        h = P @ a
        r = np.linalg.norm(P - h[:, None] * a, axis=1)
        g = np.minimum(np.minimum(R - r, h), Hc - h)
        if ball:
            # Ball end: below the ball's centre the tool is the ball.
            centre = w + R * a
            g_ball = R - np.linalg.norm(c[None, :] + xs[:, None] * e - centre, axis=1)
            g = np.where(h < R, np.maximum(g_ball, np.minimum(g, h - R)), g)
        best = np.maximum(best, g)
    return best


def judge(outer, inner, g, xs, lip):
    """(points truly inside but outside outer, inner points not inside)."""
    miss_outer = miss_inner = 0
    for x, gx in zip(xs, g):
        if gx > 1e-9 and not contains(outer, x, 1e-9):
            miss_outer += 1
        if contains(inner, x, -1e-9) and gx < -lip:
            miss_inner += 1
    return miss_outer, miss_inner


def length(intervals):
    return sum(hi - lo for lo, hi in intervals)


def ball_chain(mo, R, Hc, spacing, n, c, e):
    """5.5 applied to a cylinder's flank: balls of the cutter radius on the
    axis between R and Hc - R lie inside the cutter, and a ball has no
    orientation. Inner set only."""
    inner = []
    count = max(2, int(np.ceil((Hc - 2 * R) / spacing)) + 1)
    for hb in np.linspace(R, Hc - R, count):
        err = hb * (mo.omega / n) ** 2 / 8.0
        for i in range(n):
            s0, s1 = i / n, (i + 1) / n
            c0 = mo.tip(s0) + hb * mo.axis(s0)
            c1 = mo.tip(s1) + hb * mo.axis(s1)
            inner.append(capsule_interval(c, e, c0, c1 - c0, R - err))
    return union(inner)


def v3_flat():
    R, Hc = 5.0, 20.0
    bad = [0, 0, 0, 0, 0]
    gaps = [[], [], []]
    info = None
    ss = np.linspace(0, 1, 2401)
    for case in range(40):
        a0 = unit(rng.normal(size=3))
        a1 = unit(a0 + 0.55 * unit(np.cross(a0, rng.normal(size=3))))
        w0 = rng.uniform(-5, 5, size=3)
        mo = Motion(w0, w0 + unit(rng.normal(size=3)) * 30.0, a0, a1)
        # Line speed in the tool frame, for the grid of s.
        lip = (30.0 + mo.omega * 60.0) * (ss[1] - ss[0])
        for _ in range(6):
            s = rng.uniform(0, 1)
            target = mo.tip(s) + rng.uniform(-2, Hc + 2) * mo.axis(s) + rng.normal(size=3) * 2.0
            e = unit(rng.normal(size=3))
            if rng.uniform() < 0.3:
                e = np.eye(3)[rng.integers(3)]
            c = target - 30.0 * e
            xs = np.linspace(0, 60, 1201)
            g = truth(mo, R, Hc, c, e, xs, ss)
            o1, i1, eps = whole_tool_bounds(mo, R, Hc, 96, c, e)
            o2, i2, terms = window_bounds(mo, R, Hc, 16, 12, 48, c, e)
            i3 = union(list(map(tuple, i2)) + list(map(tuple, ball_chain(mo, R, Hc, 0.5, 12, c, e))))
            for slot, (outer, inner) in enumerate(((o1, i1), (o2, i2))):
                m = judge(outer, inner, g, xs, lip)
                bad[2 * slot] += m[0]
                bad[2 * slot + 1] += m[1]
            bad[4] += judge(o2, i3, g, xs, lip)[1]
            if length(o1) > 0:
                gaps[0].append(length(o1) - length(i1))
                gaps[1].append(length(o2) - length(i2))
                gaps[2].append(length(o2) - length(i3))
            info = (np.degrees(mo.omega), eps, terms)
    return report(
        "V3 flat cutter, tip on a line, axis on a great circle",
        sum(bad) == 0,
        f"240 lines: whole-tool pieces: {bad[0]} true points outside outer, {bad[1]} inner points not cut; windows: "
        f"{bad[2]} and {bad[3]}; windows with a ball chain inside: {bad[4]} inner points not cut. Mean outer-inner "
        f"length a line: {np.mean(gaps[0]):.4f} mm (96 whole-tool pieces, error {info[1]:.4f} mm at {info[0]:.1f} "
        f"deg), {np.mean(gaps[1]):.4f} mm (16 windows, 12 pieces, 48 at the ends: side error {info[2][0]:.4f} mm, "
        f"end-face error {info[2][1]:.4f} mm), {np.mean(gaps[2]):.4f} mm (the same with balls every 0.5 mm inside)",
    )


def v4_ball():
    R, Hc = 4.0, 20.0
    bad = [0, 0]
    gaps = []
    err_seen = 0.0
    ss = np.linspace(0, 1, 2401)
    for case in range(40):
        a0 = unit(rng.normal(size=3))
        a1 = unit(a0 + 0.55 * unit(np.cross(a0, rng.normal(size=3))))
        w0 = rng.uniform(-5, 5, size=3)
        mo = Motion(w0, w0 + unit(rng.normal(size=3)) * 30.0, a0, a1)
        lip = (30.0 + mo.omega * 60.0) * (ss[1] - ss[0])
        n = 6
        for _ in range(6):
            s = rng.uniform(0, 1)
            # Aim at the ball, where the finish is cut.
            target = mo.tip(s) + R * mo.axis(s) + rng.normal(size=3) * 1.5
            e = unit(rng.normal(size=3))
            c = target - 30.0 * e
            xs = np.linspace(0, 60, 1201)
            g = truth(mo, R, Hc, c, e, xs, ss, ball=True)
            outer, inner = [], []
            err = R * (mo.omega / n) ** 2 / 8.0
            err_seen = max(err_seen, err)
            for i in range(n):
                s0, s1 = i / n, (i + 1) / n
                c0 = mo.tip(s0) + R * mo.axis(s0)
                c1 = mo.tip(s1) + R * mo.axis(s1)
                outer.append(capsule_interval(c, e, c0, c1 - c0, R + err))
                inner.append(capsule_interval(c, e, c0, c1 - c0, R - err))
            # The shank above the ball: windows as in V3 (outer only here;
            # the ball alone is a valid inner set).
            o2, _, _ = window_bounds(mo, R, Hc, 16, 12, 48, c, e)
            outer_all = union(list(map(tuple, union(outer))) + list(map(tuple, o2)))
            m = judge(outer_all, union(inner), g, xs, lip)
            bad[0] += m[0]
            bad[1] += m[1]
            # Width of the band on the ball itself.
            gaps.append(length(union(outer)) - length(union(inner)))
    return report(
        "V4 ball end: the ball along its centre's chord",
        sum(bad) == 0,
        f"240 lines, 6 pieces: {bad[0]} true points outside outer, {bad[1]} inner points not cut; chord error of the "
        f"centre at most {err_seen:.5f} mm; mean outer-inner length on the ball {np.mean(gaps):.5f} mm",
    )


if __name__ == "__main__":
    results = [v1_primitive(), v2_window_lemma(), v3_flat(), v4_ball()]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
