"""Checks of docs/multi-axis.md section 7 (continuous 4-axis work).

What would falsify the section:
 W1  a straight line of the unwrapped plane, run as linearly interpolated
     X, Z and rotary joints on centre, whose tip is not on the wrapped line
     or whose tool axis is not radial;
 W2  two points of the unwrapped plane whose wrapped images, at a radius no
     larger than the wrap radius, are further apart than the points;
 W3  a point inside the disc of the cutter radius in the unwrapped plane
     that the on-centre cutter does not cut at that radius, or a point the
     cutter cuts lying outside the disc of radius r asin(R / r);
 W4  the wall an on-centre cutter leaves differing from
     r sin(asin(R / r) - asin(R / r_top)) off the radial plane (brute force
     on the cutter cylinder);
 W5  a cutter offset by its radius (found by the general inverse
     kinematics, not assumed) whose flank is not in the radial plane;
 W6  the cusp between axial passes of a flat cutter at one angular step
     differing from r (sec(step / 2) - 1);
 W7  planning with the effective wrap radius R / asin(R / r): a point the
     cutter cuts lying outside the planning disc (a gouge), or the planning
     disc reaching more than r (tan(phi) - phi), cos(phi) = sin(t) / t,
     t = asin(R / r), beyond what the cutter cuts;
 W8  the wrap mirroring the drawing: the turn from u to v, seen from outside
     along the radius, not counterclockwise.
Each check prints PASS or FAIL with its worst margin.
"""

import sys

import numpy as np

from mx import Machine, report

rng = np.random.default_rng(15)
X, Y, Z = np.eye(3)


def wrapped(u, v, r, r_wrap):
    """Unwrapped (axial u, arc length v at the wrap radius) -> work point at
    radius r, rotary axis along X, angles from Z toward Y: (u, v, outward) is
    right-handed, so a drawing is not mirrored."""
    th = v / r_wrap
    return np.array([u, r * np.sin(th), r * np.cos(th)])


def w1_line_is_helix():
    # A rotary table about +X through the origin; work coordinates turn with it.
    m = Machine(work=[(X, np.zeros(3))])
    worst_tip = worst_axis = 0.0
    for _ in range(200):
        r_wrap = rng.uniform(5.0, 80.0)
        r0, r1 = r_wrap - rng.uniform(0, 3.0), r_wrap - rng.uniform(0, 3.0)
        (u0, v0), (u1, v1) = rng.uniform(-60, 60, size=(2, 2))
        length = rng.uniform(20.0, 120.0)
        # The joints at both ends come from the general inverse kinematics
        # (nothing about X = u, Y = 0 or the sign of A is assumed), and are
        # then run linearly. The rotary angle is unwrapped over the block.
        ends = []
        for u, v, r in ((u0, v0, r0), (u1, v1, r1)):
            th = v / r_wrap
            axis = np.array([0.0, np.sin(th), np.cos(th)])
            sols, status = m.inverse(wrapped(u, v, r, r_wrap), axis, length)
            assert status == "ok" and len(sols) == 1
            ends.append(sols[0])
        (q0, a0), (q1, a1) = ends
        # This table turns about +X, so its joint is the angle.
        a1 = a0 + (v1 - v0) / r_wrap if abs((a1 - a0) - (v1 - v0) / r_wrap) > 1e-9 else a1
        for s in np.linspace(0.0, 1.0, 101):
            w, axis = m.forward(q0 + s * (q1 - q0), a0 + s * (a1 - a0), length)
            v, r = v0 + s * (v1 - v0), r0 + s * (r1 - r0)
            want = wrapped(u0 + s * (u1 - u0), v, r, r_wrap)
            worst_tip = max(worst_tip, np.linalg.norm(w - want))
            th = v / r_wrap
            worst_axis = max(worst_axis, np.linalg.norm(axis - np.array([0.0, np.sin(th), np.cos(th)])))
        if abs(q0[1]) > 1e-9 or abs(q1[1]) > 1e-9:
            worst_tip = np.inf  # on centre means Y = 0 at both ends
    return report(
        "W1 unwrapped line run as linear X, Z, A",
        worst_tip < 1e-9 and worst_axis < 1e-12,
        f"worst tip distance from the wrapped line {worst_tip:.2e} mm, worst axis error {worst_axis:.2e}",
    )


def w2_wrap_does_not_stretch():
    worst = 0.0
    for _ in range(200000):
        r_wrap = rng.uniform(5.0, 80.0)
        r = rng.uniform(0.05, 1.0) * r_wrap
        p, q = rng.uniform(-200, 200, size=(2, 2))
        d3 = np.linalg.norm(wrapped(p[0], p[1], r, r_wrap) - wrapped(q[0], q[1], r, r_wrap))
        worst = max(worst, d3 / np.linalg.norm(p - q))
    return report(
        "W2 wrapped distance over plane distance, r <= wrap radius", worst <= 1.0 + 1e-12, f"largest ratio {worst:.6f}"
    )


def w3_footprint():
    bad_in = bad_out = 0
    worst_reach = 0.0
    example = None
    for case in range(400):
        R = rng.uniform(0.5, 10.0)
        r = rng.uniform(1.05, 12.0) * R
        reach = r * np.arcsin(R / r)
        u = rng.uniform(-1.3 * R, 1.3 * R, size=4000)
        v = rng.uniform(-1.3 * reach, 1.3 * reach, size=4000)
        th = v / r
        # The cutter is the cylinder of radius R about the radial line at
        # angle 0 (the Z axis); a point at radius r, angle th, axial u is
        # inside it when its distance from that line is at most R.
        y, z = r * np.sin(th), r * np.cos(th)
        inside = (np.hypot(u, y) <= R) & (z > 0)
        plane = np.hypot(u, v)
        bad_in += int(np.sum((plane <= R) & ~inside))
        bad_out += int(np.sum(inside & (plane > reach * (1 + 1e-12))))
        vs = np.linspace(0, 1.3 * reach, 200001)
        brute = vs[r * np.abs(np.sin(vs / r)) <= R].max()
        worst_reach = max(worst_reach, abs(brute - reach))
        if case == 0:
            R, r = 3.0, 20.0
            example = (R, r, r * np.arcsin(R / r) - R, R**3 / (6 * r * r))
    return report(
        "W3 on-centre cutter footprint in the unwrapped plane",
        bad_in == 0 and bad_out == 0 and worst_reach < 1e-3,
        f"{bad_in} points of the disc R not cut, {bad_out} cut points outside the disc r asin(R/r); circumferential "
        f"reach differs from r asin(R/r) by {worst_reach:.1e} mm (grid); example R {example[0]} r {example[1]}: "
        f"over-reach {example[2]:.5f} mm (R^3 / 6 r^2 = {example[3]:.5f})",
    )


def w4_wall_not_radial():
    worst = 0.0
    for _ in range(2000):
        R = rng.uniform(0.2, 8.0)
        r_top = rng.uniform(1.5, 12.0) * R
        r = rng.uniform(1.05 * R, r_top)
        formula = r * np.sin(np.arcsin(R / r) - np.arcsin(R / r_top))
        # Brute force: the cutter's flank in the cross-section u = 0 is the
        # line y = R; find where it crosses the circle of radius r, and
        # measure from the radial plane through its crossing at r_top.
        zs = np.linspace(0.0, r, 400001)
        z = zs[np.argmin(np.abs(np.hypot(R, zs) - r))]
        th_top = np.arcsin(R / r_top)
        normal = np.array([np.cos(th_top), -np.sin(th_top)])
        worst = max(worst, abs(np.array([R, z]) @ normal - formula))
    R, r_top, r = 3.0, 20.0, 17.0
    ex = r * np.sin(np.arcsin(R / r) - np.arcsin(R / r_top))
    R2, r2 = 0.1, 19.8
    ex2 = r2 * np.sin(np.arcsin(R2 / r2) - np.arcsin(R2 / r_top))
    return report(
        "W4 wall left by an on-centre cutter against the radial plane",
        worst < 1e-3,
        f"worst difference from brute force {worst:.1e} mm (grid); example: cutter radius 3, wrap radius 20, "
        f"3 mm deep: {ex:.4f} mm into a radial wall; cutter radius 0.1, 0.2 mm deep: {ex2:.6f} mm",
    )


def w5_offset_cutter():
    m = Machine(work=[(X, np.zeros(3))])
    worst = 0.0
    example = (4.0, 20.0, np.hypot(20.0, 8.0) - 20.0)
    for _ in range(500):
        R = rng.uniform(1.0, 8.0)
        r_floor = rng.uniform(10.0, 60.0)
        th = rng.uniform(-np.pi, np.pi)
        x = rng.uniform(-50, 50)
        length = rng.uniform(30.0, 120.0)
        radial = np.array([0.0, np.sin(th), np.cos(th)])
        normal = np.array([0.0, np.cos(th), -np.sin(th)])  # of the radial plane
        tip = np.array([x, 0.0, 0.0]) + r_floor * radial + R * normal
        sols, status = m.inverse(tip, radial, length)
        q, ang = sols[0]
        # The machine must stand off centre by exactly the cutter radius.
        worst = max(worst, abs(abs(q[1]) - R), abs(q[2] - length - r_floor))
        # And the radial plane must touch the cutter: distance from the
        # plane to the tool axis is R at every height.
        w, axis = m.forward(q, ang, length)
        for h in (0.0, 10.0, 25.0):
            worst = max(worst, abs((w + h * axis) @ normal - R))
    return report(
        "W5 cutter offset by its radius cuts a radial wall",
        worst < 1e-9,
        f"worst error in the Y offset, depth and flank distance {worst:.2e} mm; its flat end then spans radii "
        f"r to sqrt(r^2 + 4 R^2): R {example[0]}, r {example[1]}: {example[2]:.4f} mm",
    )


def w6_axial_pass_cusp():
    worst = 0.0
    for _ in range(300):
        r = rng.uniform(5.0, 60.0)
        step = rng.uniform(0.005, 0.2)
        R = r * np.tan(step / 2) * rng.uniform(1.05, 4.0)
        formula = r * (1.0 / np.cos(step / 2) - 1.0)
        # Brute force: after passes at angles k * step, the material left at
        # direction phi reaches the nearest flat (the plane at distance r
        # from the axis, normal at k * step, half-width R).
        phi = np.linspace(-step, step, 20001)
        left = np.full_like(phi, np.inf)
        for k in (-2, -1, 0, 1, 2):
            d = phi - k * step
            hit = np.abs(r * np.tan(d)) <= R
            left = np.where(hit & (np.abs(d) < np.pi / 2), np.minimum(left, r / np.cos(d)), left)
        worst = max(worst, abs((left - r).max() - formula) / formula)
    return report(
        "W6 cusp between axial passes of a flat cutter", worst < 1e-6, f"worst relative difference {worst:.2e}"
    )


def w7_effective_radius():
    bad = 0
    worst = 0.0
    example = None
    for case in range(400):
        R = rng.uniform(0.5, 10.0)
        r = rng.uniform(1.5, 12.0) * R
        if case == 0:
            R, r = 3.0, 20.0
        t = np.arcsin(R / r)
        kappa = np.sin(t) / t  # planning scales arc length by this
        # Random points of the true footprint must be inside the planning
        # disc once their arc length is scaled.
        u = rng.uniform(-R, R, size=20000)
        v = rng.uniform(-r * t, r * t, size=20000)
        cut = np.hypot(u, r * np.sin(v / r)) <= R
        bad += int(np.sum(cut & (np.hypot(u, kappa * v) > R * (1 + 1e-12))))
        # Largest circumferential excess of the planning disc over the cut.
        half = np.linspace(0.0, R, 200001)  # half-chord of the cutter at u
        excess = (half / kappa - r * np.arcsin(half / r)).max()
        phi = np.arccos(kappa)
        bound = r * (np.tan(phi) - phi)
        worst = max(worst, excess / bound)
        if case == 0:
            example = (R, r, R / t, excess)
    return report(
        "W7 planning with the effective wrap radius",
        bad == 0 and worst <= 1.0 + 1e-9,
        f"{bad} cut points outside the planning disc; largest excess / r (tan phi - phi) = {worst:.6f}; example "
        f"R {example[0]} at r {example[1]}: effective radius {example[2]:.4f} mm, excess at most {example[3]:.5f} mm",
    )


def w8_not_mirrored():
    worst = np.inf
    for _ in range(2000):
        r_wrap = rng.uniform(5.0, 80.0)
        u, v = rng.uniform(-60, 60, size=2)
        r = r_wrap - rng.uniform(0, 3.0)
        h = 1e-4
        p = wrapped(u, v, r, r_wrap)
        along = (wrapped(u + h, v, r, r_wrap) - p) / h
        round_ = (wrapped(u, v + h, r, r_wrap) - p) / h
        out = (wrapped(u, v, r + h, r_wrap) - p) / h
        # The triple product is the area ratio r / r_wrap with its sign.
        worst = min(worst, np.cross(along, round_) @ out / (r / r_wrap))
    return report(
        "W8 the wrapped plane read from outside",
        abs(worst - 1.0) < 1e-3,
        f"least (u x v) . outward over r / r_wrap {worst:.6f} (-1 would be mirrored)",
    )


if __name__ == "__main__":
    results = [
        w1_line_is_helix(),
        w2_wrap_does_not_stretch(),
        w3_footprint(),
        w4_wall_not_radial(),
        w5_offset_cutter(),
        w6_axial_pass_cusp(),
        w7_effective_radius(),
        w8_not_mirrored(),
    ]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
