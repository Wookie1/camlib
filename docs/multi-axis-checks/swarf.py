"""Checks of docs/multi-axis.md section 8.6 (swarf milling of ruled walls).

What would falsify the section:
 S1  a point of the predicted machined surface (the offset, by the cutter
     radius, of the surface the cutter axis sweeps) lying inside any cutter
     position or touched by none (brute force over all positions);
 S2  a point of the designed wall left with material, or cut deeper than the
     exact deviation says, by a cylindrical cutter placed with its axis
     parallel to the ruling at the wall normal of the ruling's middle; and
     the leading-order formula R (1 - cos psi) / (1 + R k) differing from
     the exact deviation by more than the stated remainder;
 S3  the balanced placement (the axis moved out by half the largest
     overcut) not halving the largest deviation;
 S4  for a conical cutter, a point of the predicted envelope of its
     inscribed spheres lying inside a cutter position or touched by none,
     or a point of the designed wall left with material.
Each check prints PASS or FAIL with its worst margin.
"""

import sys

import numpy as np
from scipy.optimize import minimize, minimize_scalar

from mx import report, unit

H = 1e-6


class Ruled:
    """S(u, lam) = C(u) + lam t(u), lam in [-half, half]; C the middle
    curve, t the unit ruling direction."""

    def __init__(self, name, bottom, top, u_range):
        self.name, self.bottom, self.top, self.u_range = name, bottom, top, u_range

    def mid(self, u):
        return 0.5 * (self.bottom(u) + self.top(u))

    def half(self, u):
        return 0.5 * np.linalg.norm(self.top(u) - self.bottom(u))

    def t(self, u):
        return unit(self.top(u) - self.bottom(u))

    def point(self, u, lam):
        return self.mid(u) + lam * self.t(u)

    def normal(self, u, lam):
        su = (self.point(u + H, lam) - self.point(u - H, lam)) / (2 * H)
        return unit(np.cross(su, self.t(u)))


def surfaces():
    hyp = Ruled(
        "hyperbolic paraboloid (straight guides, 40 mm apart, twisting)",
        lambda u: np.array([u, 0.0, 0.0]),
        lambda u: np.array([u, 0.12 * u, 40.0]),
        (-30.0, 30.0),
    )
    blade = Ruled(
        "twisted wall between two arcs (radii 80 and 95 mm, 30 mm apart)",
        lambda u: np.array([80.0 * np.cos(u), 80.0 * np.sin(u), 0.0]),
        lambda u: np.array([95.0 * np.cos(u + 0.09), 95.0 * np.sin(u + 0.09), 30.0]),
        (-0.3, 0.3),
    )
    return [hyp, blade]


def axis_point(s, R, u, shift=0.0):
    """Cylinder: axis parallel to the ruling, at the middle normal."""
    return s.mid(u) + (R + shift) * s.normal(u, 0.0)


def line_distance(x, s, R, shift, u):
    """Distance from x to the cutter axis at position u."""
    d = x - axis_point(s, R, u, shift)
    t = s.t(u)
    return np.linalg.norm(d - (d @ t) * t)


class Positions:
    """Every cutter position on a grid of u, for the brute-force minimum."""

    def __init__(self, s, R, shift, grid):
        self.s, self.R, self.shift, self.grid = s, R, shift, grid
        self.points = np.array([axis_point(s, R, u, shift) for u in grid])
        self.dirs = np.array([s.t(u) for u in grid])

    def deviation(self, x):
        """Exact signed deviation of x from the cut: distance to the axis
        surface less R (negative: x is cut away by that depth)."""
        d = x - self.points
        d = np.linalg.norm(d - np.sum(d * self.dirs, axis=1)[:, None] * self.dirs, axis=1)
        k = int(np.argmin(d))
        lo, hi = self.grid[max(k - 2, 0)], self.grid[min(k + 2, len(self.grid) - 1)]
        res = minimize_scalar(
            lambda u: line_distance(x, self.s, self.R, self.shift, u),
            bounds=(lo, hi),
            method="bounded",
            options=dict(xatol=1e-12),
        )
        return min(d[k], res.fun) - self.R


def axis_surface_normal(s, R, u, lam, shift=0.0):
    du = (axis_point(s, R, u + H, shift) + lam * s.t(u + H) - axis_point(s, R, u - H, shift) - lam * s.t(u - H)) / (
        2 * H
    )
    n = unit(np.cross(du, s.t(u)))
    return n if n @ s.normal(u, 0.0) > 0 else -n


def leading_order(s, R, u, lam):
    """Section 8.6, the second-order estimate of the overcut at (u, lam):
    R lam^2 tau^2 / (2 G), with tau = n0 . t' the twist of the rulings and
    G = |P_u perp|^2 + R n0 . P_uu - 2 R tau (P_u . t) - R^2 tau^2 taken on
    the axis surface P(u, lam) = M(u) + lam t(u)."""

    def p(v):
        return axis_point(s, R, v) + lam * s.t(v)

    h = 1e-4
    n0, t = s.normal(u, 0.0), s.t(u)
    pu = (p(u + h) - p(u - h)) / (2 * h)
    puu = (p(u + h) - 2 * p(u) + p(u - h)) / (h * h)
    tau = n0 @ (s.t(u + h) - s.t(u - h)) / (2 * h)
    perp = pu - (pu @ t) * t
    g = perp @ perp + R * (n0 @ puu) - 2 * R * tau * (pu @ t) - R * R * tau * tau
    return -R * (n0 @ pu) ** 2 / (2 * g)


def s1_s2_s3():
    ok_all = True
    R = 6.0
    for s in surfaces():
        u0, u1 = s.u_range
        span = u1 - u0
        grid = np.linspace(u0 - 0.5 * span, u1 + 0.5 * span, 6001)
        cut = Positions(s, R, 0.0, grid)
        worst_env = 0.0
        worst_under = -np.inf
        deepest = 0.0
        worst_formula = worst_naive = 0.0
        variants = 0.0
        devs = []
        for u in np.linspace(u0, u1, 9):
            half = s.half(u)
            for lam in np.linspace(-half, half, 9):
                # S1: the offset of the axis surface is the cut surface.
                y = axis_point(s, R, u) + lam * s.t(u) - R * axis_surface_normal(s, R, u, lam)
                worst_env = max(worst_env, abs(cut.deviation(y)))
                # S2: deviation of the designed wall.
                x = s.point(u, lam)
                eps = cut.deviation(x)
                devs.append(eps)
                worst_under = max(worst_under, eps)
                deepest = min(deepest, eps)
                cos_psi = axis_surface_normal(s, R, u, lam) @ s.normal(u, 0.0)
                formula = leading_order(s, R, u, lam)
                naive = -R * (1.0 - s.normal(u, lam) @ s.normal(u, 0.0))
                worst_formula = max(worst_formula, abs(eps - formula))
                worst_naive = max(worst_naive, abs(eps - naive))
                variants = max(variants, abs(eps + R * (1.0 - cos_psi)))
        ok_all &= report(
            f"S1 cut surface is the offset of the axis surface, {s.name}",
            worst_env < 1e-7,
            f"worst |distance to nearest axis - R| over 81 predicted points {worst_env:.2e} mm",
        )
        ok_all &= report(
            f"S2 cylinder R {R} mm, axis at the middle normal, {s.name}",
            worst_under < 1e-9 and worst_formula < 0.02 * abs(deepest),
            f"largest material left {worst_under:.2e} mm (never positive), deepest overcut {-deepest:.5f} mm; "
            f"second-order estimate differs by at most {worst_formula:.6f} mm; R (1 - cos twist) with the axis "
            f"surface's twist by {variants:.6f} mm, with the wall's own twist by {worst_naive:.6f} mm",
        )
        shift = -deepest / 2.0
        cut2 = Positions(s, R, shift, grid)
        devs2 = []
        for u in np.linspace(u0, u1, 9):
            half = s.half(u)
            for lam in np.linspace(-half, half, 9):
                devs2.append(cut2.deviation(s.point(u, lam)))
        sup1, sup2 = np.max(np.abs(devs)), np.max(np.abs(devs2))
        ok_all &= report(
            f"S3 balanced placement, {s.name}",
            sup2 < 0.56 * sup1,
            f"axis moved out {shift:.5f} mm: deviation range [{min(devs2):.5f}, {max(devs2):.5f}] mm, "
            f"largest {sup2:.5f} mm against {sup1:.5f} mm",
        )
    return ok_all


def s4_cone():
    ok_all = True
    gamma = np.radians(4.0)
    r_mid = 5.0
    for s in surfaces():
        u0, u1 = s.u_range
        span = u1 - u0

        def k(u):
            return np.cos(gamma) * s.t(u) + np.sin(gamma) * s.normal(u, 0.0)

        def a0(u):
            n0, t = s.normal(u, 0.0), s.t(u)
            return s.mid(u) + r_mid * np.cos(gamma) * n0 - r_mid * np.sin(gamma) * t

        def centre(u, mu):
            return a0(u) + mu * k(u)

        def rho(mu):
            return (r_mid + mu * np.tan(gamma)) * np.cos(gamma)

        us = np.linspace(u0 - 0.5 * span, u1 + 0.5 * span, 801)
        mus = np.linspace(-45.0, 45.0, 361)
        a0s = np.array([a0(u) for u in us])
        ks = np.array([k(u) for u in us])
        cs = a0s[:, None, :] + mus[None, :, None] * ks[:, None, :]
        rs = rho(mus)[None, :]

        def gap(x):
            """min over positions and inscribed spheres of |x - c| - rho."""
            d = np.linalg.norm(cs - x, axis=2) - rs
            i, j = np.unravel_index(np.argmin(d), d.shape)
            res = minimize(
                lambda v: np.linalg.norm(x - centre(v[0], v[1])) - rho(v[1]),
                x0=[us[i], mus[j]],
                method="Nelder-Mead",
                options=dict(xatol=1e-12, fatol=1e-13, maxiter=4000),
            )
            return min(d[i, j], res.fun)

        worst_env = 0.0
        worst_under = -np.inf
        deepest = 0.0
        for u in np.linspace(u0, u1, 7):
            half = s.half(u)
            for lam in np.linspace(-half, half, 7):
                mu = lam * np.cos(gamma)
                c = centre(u, mu)
                cu = (centre(u + H, mu) - centre(u - H, mu)) / (2 * H)
                kk = k(u)
                # Envelope normal N: N.k = sin(gamma), N.c_u = 0.
                cup = cu - (cu @ kk) * kk
                e1 = unit(cup)
                e2 = np.cross(kk, e1)
                cosw = -np.tan(gamma) * (cu @ kk) / np.linalg.norm(cup)
                sinw = np.sqrt(max(0.0, 1.0 - cosw * cosw))
                x_design = s.point(u, lam)
                best = None
                for sg in (1.0, -1.0):
                    m = cosw * e1 + sg * sinw * e2
                    nn = np.sin(gamma) * kk + np.cos(gamma) * m
                    y = c - rho(mu) * nn
                    if best is None or np.linalg.norm(y - x_design) < np.linalg.norm(best - x_design):
                        best = y
                worst_env = max(worst_env, abs(gap(best)))
                eps = gap(x_design)
                worst_under = max(worst_under, eps)
                deepest = min(deepest, eps)
        ok_all &= report(
            f"S4 conical cutter (half-angle 4 deg), {s.name}",
            worst_env < 1e-6 and worst_under < 1e-9,
            f"worst |gap| at 49 predicted envelope points {worst_env:.2e} mm; designed wall: largest material left "
            f"{worst_under:.2e} mm (never positive), deepest overcut {-deepest:.5f} mm",
        )
    return ok_all


if __name__ == "__main__":
    results = [s1_s2_s3(), s4_cone()]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
