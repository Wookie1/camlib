"""Checks of docs/multi-axis.md section 8.1-8.3 (cutter contact, local
gouge condition, scallop height).

What would falsify the section:
 C1  a cutter placed by the contact-to-location formula that cuts into the
     tangent plane at the contact point, does not touch it, or touches it
     somewhere else (brute force over a dense sampling of the cutter
     surface), for flat, bull-nose, ball, barrel and tapered-ball cutters
     under random lead and tilt;
 C2  a contact the curvature condition calls locally gouge-free where points
     of the cutter surface next to the contact lie below the part surface,
     or the reverse (brute force on a small patch of the cutter);
 C3  the effective curvature across the feed (the cut's cross-section)
     differing from the curvature of the brute-force lower envelope of the
     cutter projected along the feed;
 C4  the closed-form scallop height between two passes of a ball on a plane,
     a convex and a concave sphere differing from a brute-force section.
Each check prints PASS or FAIL with its worst margin.
"""

import sys

import numpy as np

from mx import report, rot, unit

rng = np.random.default_rng(8)


# A cutter is a list of profile pieces in the (r, h) half-plane, tip at the
# origin, axis +h. ("arc", rc, hc, rho, nh_lo, nh_hi): a circular arc, centre
# (rc, hc), radius rho, used where the axial part of its outward normal is in
# [nh_lo, nh_hi]. ("line", r0, h0, r1, h1): a straight piece.
def cutter(kind):
    if kind == "ball":
        R = rng.uniform(2.0, 8.0)
        return dict(kind=kind, arcs=[(0.0, R, R, -1.0, 0.0)], lines=[(R, R, R, 4 * R)], top=4 * R)
    if kind == "bull":
        R = rng.uniform(4.0, 10.0)
        r = rng.uniform(0.2, 0.45) * R
        return dict(
            kind=kind, arcs=[(R - r, r, r, -1.0, 0.0)], lines=[(0.0, 0.0, R - r, 0.0), (R, r, R, 4 * R)], top=4 * R
        )
    if kind == "flat":
        R = rng.uniform(3.0, 10.0)
        return dict(
            kind=kind, arcs=[(R, 0.0, 0.0, -1.0, 0.0)], lines=[(0.0, 0.0, R, 0.0), (R, 0.0, R, 4 * R)], top=4 * R
        )
    if kind == "barrel":
        # A flank arc of large radius between heights h0 and h1, widest at hm.
        Rm, rho = rng.uniform(4.0, 8.0), rng.uniform(40.0, 250.0)
        h0, hm, h1 = 1.0, rng.uniform(6.0, 10.0), 16.0
        r_at = lambda h: Rm - rho + np.sqrt(rho * rho - (h - hm) ** 2)  # noqa: E731
        return dict(
            kind=kind,
            arcs=[(Rm - rho, hm, rho, (h0 - hm) / rho, (h1 - hm) / rho)],
            lines=[
                (0.0, 0.0, r_at(h0) - 1.0, 0.0),
                (r_at(h0) - 1.0, 0.0, r_at(h0), h0),
                (r_at(h1), h1, r_at(h1) - 1.5, 20.0),
            ],
            top=20.0,
        )
    if kind == "taper":
        # A ball tip of radius R, tangent to a conical flank of half-angle g.
        R, g = rng.uniform(1.0, 4.0), np.radians(rng.uniform(2.0, 15.0))
        ht = R * (1.0 - np.sin(g))
        rt = R * np.cos(g)
        top = 25.0
        return dict(
            kind=kind,
            arcs=[(0.0, R, R, -1.0, -np.sin(g))],
            lines=[(rt, ht, rt + (top - ht) * np.tan(g), top)],
            top=top,
            cone=g,
        )
    raise ValueError(kind)


def profile_points(c, n):
    pts = []
    for rc, hc, rho, lo, hi in c["arcs"]:
        ang = np.linspace(np.arcsin(lo), np.arcsin(hi), n)  # even along the arc
        pts.append(np.stack([rc + rho * np.cos(ang), hc + rho * np.sin(ang)], axis=1))
    for r0, h0, r1, h1 in c["lines"]:
        t = np.linspace(0.0, 1.0, n)[:, None]
        pts.append((1.0 - t) * np.array([r0, h0]) + t * np.array([r1, h1]))
    return np.concatenate(pts)


def frame(lead, tilt):
    """Part normal n, feed f, cross-feed b = n x f, and the tool axis of
    section 8.1: a = sin(lead) f + cos(lead) (cos(tilt) n + sin(tilt) b)."""
    r = rot(unit(rng.normal(size=3)), rng.uniform(-3, 3))
    f, b, n = r[:, 0], r[:, 1], r[:, 2]
    a = np.sin(lead) * f + np.cos(lead) * (np.cos(tilt) * n + np.sin(tilt) * b)
    return n, f, b, a


def location(c, p, n, a):
    """Section 8.1: the tool tip for contact at p with part normal n.

    Returns (tip, arc index used) or None when the contact normal is outside
    every arc of the cutter (then it is a flank or face contact, sections
    8.1 and 8.6)."""
    nh = -(n @ a)
    radial = -(n - (n @ a) * a)
    e = radial / np.linalg.norm(radial)
    for i, (rc, hc, rho, lo, hi) in enumerate(c["arcs"]):
        if lo - 1e-12 <= nh <= hi + 1e-12:
            return p + rho * n - hc * a - rc * e, e, i
    return None


def c1_contact():
    ok_all = True
    for kind in ("flat", "bull", "ball", "barrel", "taper"):
        worst_pen = worst_gap = worst_where = worst_touch = 0.0
        used = 0
        for _ in range(60):
            c = cutter(kind)
            if kind == "barrel":
                lead, tilt = np.radians(rng.uniform(-4.0, 4.0)), np.radians(rng.uniform(86.0, 94.0))
            elif kind == "taper":
                lead, tilt = np.radians(rng.uniform(-30, 30)), np.radians(rng.uniform(-30, 30))
            else:
                lead, tilt = np.radians(rng.uniform(-35, 35)), np.radians(rng.uniform(-35, 35))
            if kind in ("flat", "bull") and abs(lead) + abs(tilt) < np.radians(1.0):
                lead = np.radians(5.0)
            n, f, b, a = frame(lead, tilt)
            p = rng.uniform(-50, 50, size=3)
            placed = location(c, p, n, a)
            if placed is None:
                continue
            used += 1
            tip, e, index = placed
            # The contact point itself must lie on the cutter's arc.
            rc, hc, rho, _, _ = c["arcs"][index]
            hp = (p - tip) @ a
            rp = np.linalg.norm((p - tip) - hp * a)
            worst_touch = max(worst_touch, abs(np.hypot(rp - rc, hp - hc) - rho))
            prof = profile_points(c, 700)
            phi = np.linspace(-np.pi, np.pi, 1441)
            e2 = np.cross(a, e)
            ring = np.cos(phi)[:, None] * e + np.sin(phi)[:, None] * e2  # (m, 3), phi = 0 at the contact
            pts = tip + prof[:, 1, None, None] * a + prof[:, 0, None, None] * ring[None]
            height = (pts - p) @ n
            k = np.unravel_index(np.argmin(height), height.shape)
            worst_pen = max(worst_pen, -height.min())
            worst_gap = max(worst_gap, height.min())
            worst_where = max(worst_where, np.linalg.norm(pts[k] - p))
        ok = used >= 30 and worst_pen < 1e-9 and worst_touch < 1e-9 and worst_where < 0.5
        ok_all &= report(
            f"C1 contact to location, {kind}",
            ok,
            f"{used} poses: contact point off the cutter surface by at most {worst_touch:.2e} mm; deepest "
            f"surface samples below the tangent plane {worst_pen:.2e} mm; lowest sample {worst_gap:.2e} mm above it, "
            f"within {worst_where:.3f} mm of the contact",
        )
    return ok_all


def tool_forms(c, n, a, e, index):
    """Second fundamental form of the cutter at the contact, with respect to
    the part normal n, as (k_meridian, t_meridian, k_latitude, t_latitude)."""
    rc, hc, rho, _, _ = c["arcs"][index]
    nh = -(n @ a)
    nr = np.sqrt(max(0.0, 1.0 - nh * nh))
    radius = rc + rho * nr  # distance of the contact from the tool axis
    t_lat = np.cross(a, e)
    t_mer = np.cross(t_lat, n)
    return 1.0 / rho, t_mer, nr / radius, t_lat


def c2_local_gouge():
    ok_all = True
    for kind in ("ball", "bull", "barrel"):
        wrong = decided = 0
        smallest = np.inf
        for _ in range(400):
            c = cutter(kind)
            if kind == "barrel":
                lead, tilt = np.radians(rng.uniform(-3.0, 3.0)), np.radians(rng.uniform(87.0, 93.0))
            else:
                lead, tilt = np.radians(rng.uniform(3, 30)), np.radians(rng.uniform(-25, 25))
            n, f, b, a = frame(lead, tilt)
            placed = location(c, np.zeros(3), n, a)
            if placed is None:
                continue
            tip, e, index = placed
            km, tm, kl, tl = tool_forms(c, n, a, e, index)
            # Part: height over the tangent plane h = (k1 x^2 + k2 y^2) / 2
            # along principal directions turned by a random angle.
            scale = max(km, kl)
            k1, k2 = rng.uniform(-1.5, 1.5, size=2) * scale
            turn = rng.uniform(0, np.pi)
            d1 = np.cos(turn) * f + np.sin(turn) * b
            d2 = np.cross(n, d1)
            basis = np.stack([f, b])
            second_tool = km * np.outer(basis @ tm, basis @ tm) + kl * np.outer(basis @ tl, basis @ tl)
            second_part = k1 * np.outer(basis @ d1, basis @ d1) + k2 * np.outer(basis @ d2, basis @ d2)
            low = np.linalg.eigvalsh(second_tool - second_part)[0]
            if abs(low) < 0.05 * scale:
                continue  # too close to tangency of second order to decide
            # Brute force on a patch of the cutter about the contact.
            rc, hc, rho, lo, hi = c["arcs"][index]
            nh0 = -(n @ a)
            reach = 0.004
            ang = np.arcsin(np.clip(nh0, -1, 1)) + np.linspace(-reach / rho, reach / rho, 161)
            nh = np.sin(ang)
            keep = (nh >= lo) & (nh <= hi)
            nh = nh[keep]
            nr = np.cos(ang[keep])
            radius = rc + rho * np.sqrt(max(0.0, 1.0 - nh0 * nh0))
            phi = np.linspace(-reach / radius, reach / radius, 161)
            e2 = np.cross(a, e)
            ring = np.cos(phi)[:, None] * e + np.sin(phi)[:, None] * e2
            pts = tip + (hc + rho * nh)[:, None, None] * a + (rc + rho * nr)[:, None, None] * ring[None]
            x1, x2, h = pts @ d1, pts @ d2, pts @ n
            below = (h - 0.5 * (k1 * x1 * x1 + k2 * x2 * x2)).min()
            brute_gouge = below < -1e-12
            decided += 1
            smallest = min(smallest, abs(low) / scale)
            if brute_gouge != (low < 0.0):
                wrong += 1
        ok_all &= report(
            f"C2 local gouge condition, {kind}",
            wrong == 0 and decided > 100,
            f"{decided} contacts decided, {wrong} disagreements with brute force; smallest |eigenvalue| / curvature "
            f"{smallest:.3f}",
        )
    return ok_all


def c3_effective_curvature():
    worst = 0.0
    count = 0
    for _ in range(40):
        c = cutter("bull")
        lead, tilt = np.radians(rng.uniform(5, 30)), np.radians(rng.uniform(-20, 20))
        n, f, b, a = frame(lead, tilt)
        tip, e, index = location(c, np.zeros(3), n, a)
        km, tm, kl, tl = tool_forms(c, n, a, e, index)
        along = km * (tm @ f) ** 2 + kl * (tl @ f) ** 2
        predicted = km * kl / along
        # Brute force: lower envelope of the cutter seen along the feed, on
        # a patch of the corner about the contact, even in both angles.
        rc, hc, rho, lo, hi = c["arcs"][index]
        centre = np.arcsin(np.clip(-(n @ a), -1, 1))
        ang = np.linspace(max(np.arcsin(lo), centre - 0.35), min(np.arcsin(hi), centre + 0.35), 2401)
        phi = np.linspace(-0.25, 0.25, 4001)
        e2 = np.cross(a, e)
        ring = np.cos(phi)[:, None] * e + np.sin(phi)[:, None] * e2
        y0 = 0.1
        best = {-1: np.inf, 1: np.inf}
        for i in range(len(ang)):
            pts = tip + (hc + rho * np.sin(ang[i])) * a + (rc + rho * np.cos(ang[i])) * ring
            y, z = pts @ b, pts @ n
            for side in (-1, 1):
                near = np.abs(y - side * y0) < 0.002
                if near.any():
                    # Remove the slope of the envelope inside the bin.
                    best[side] = min(best[side], (z[near] - predicted * side * y0 * (y[near] - side * y0)).min())
        measured = (best[-1] + best[1]) / (y0 * y0)
        worst = max(worst, abs(measured / predicted - 1.0))
        count += 1
    return report(
        "C3 effective curvature across the feed (bull-nose, lead and tilt)",
        worst < 0.03,
        f"{count} poses, worst relative difference from the brute-force envelope {worst:.4f}",
    )


def c4_scallop():
    worst = 0.0
    lines = []
    for surface in ("plane", "convex", "concave"):
        for _ in range(200):
            R = rng.uniform(1.0, 8.0)
            rho = rng.uniform(3.0, 40.0) * R
            L = rng.uniform(0.02, 0.9) * R
            if surface == "plane":
                exact = R - np.sqrt(R * R - L * L / 4.0)
                xs = np.linspace(-L / 2, L / 2, 20001)
                low = np.minimum(
                    R - np.sqrt(R * R - (xs + L / 2) ** 2), R - np.sqrt(np.clip(R * R - (xs - L / 2) ** 2, 0, None))
                )
                brute = low.max()
                approx = L * L / (8.0 * R)
            else:
                sign = 1.0 if surface == "convex" else -1.0
                psi = L / rho  # step measured along the part surface
                centre = rho + sign * R
                root = np.sqrt(R * R - (centre * np.sin(psi / 2)) ** 2)
                exact = sign * (centre * np.cos(psi / 2) - sign * root - rho)
                th = np.linspace(-psi / 2, psi / 2, 20001)
                d = np.stack([np.cos(th), np.sin(th)], axis=1)
                edge = []
                for half in (-psi / 2, psi / 2):
                    cc = centre * np.array([np.cos(half), np.sin(half)])
                    proj = d @ cc
                    disc = np.clip(R * R - cc @ cc + proj * proj, 0, None)
                    edge.append(proj - sign * np.sqrt(disc))
                edge = np.minimum(*edge) if sign > 0 else np.maximum(*edge)
                brute = (sign * (edge - rho)).max()
                approx = L * L / 8.0 * (1.0 / R + sign / rho)
            worst = max(worst, abs(exact - brute) / exact)
            if len(lines) < 3 and surface not in [x[0] for x in lines]:
                lines.append((surface, R, rho, L, exact, approx))
    text = "; ".join(
        f"{s}: R {R:.2f} rho {rho:.1f} step {L:.3f}: exact {ex:.6f}, L^2/8 form {ap:.6f}"
        for s, R, rho, L, ex, ap in lines
    )
    return report("C4 scallop height, ball", worst < 1e-6, f"worst relative difference exact/brute {worst:.2e}; {text}")


if __name__ == "__main__":
    results = [c1_contact(), c2_local_gouge(), c3_effective_curvature(), c4_scallop()]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
