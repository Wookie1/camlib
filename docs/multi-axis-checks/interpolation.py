"""Checks of docs/multi-axis.md sections 3 and 4 (motion between samples,
feeds).

What would falsify the sections:
 I1  a block with linearly interpolated joints whose true tip strays from
     its chord by more than the bound of section 3.2, or whose tool axis
     strays from the great-circle interpolation of its ends by more than the
     bound, or whose tip speed differs from the chord's by more than its
     bound (dense sampling of the forward kinematics, 801 points a block);
 I2  the same in tool-centre-point mode with rotary angles interpolated
     linearly: the axis bound of section 3.3; and the linear-joint speed
     bound of section 4.2;
 I3  the subdivision rule of section 3.4 ending with a block whose true
     deviation exceeds the tolerance, or failing to refuse a path through
     the singular direction that needs a half-turn of the outer joint;
 I4  the block count needed to pass a singular direction depending on how
     near the path passes (section 3.5 says it does not, to first order).
Each check prints PASS or FAIL with the worst ratio (true / bound; a ratio
above 1 is a falsification).
"""

import sys

import numpy as np

from mx import Machine, joint_linear_bounds, report, rot, slerp, unit, wrap

rng = np.random.default_rng(4)
X, Y, Z = np.eye(3)
N = 801
S = np.linspace(0.0, 1.0, N)


def rand_unit():
    return unit(rng.normal(size=3))


def rand_point(scale=200.0):
    return rng.uniform(-scale, scale, size=3)


def machines():
    out = {
        "table-table A/C": Machine(work=[(X, rand_point(80)), (Z, rand_point(80))], gauge=rand_point()),
        "head-table B/C": Machine(work=[(Z, rand_point(80))], head=[(Y, rand_point(80))], gauge=rand_point()),
        "head-head C/B": Machine(head=[(Z, rand_point(80)), (-Y, rand_point(80))], gauge=rand_point()),
        "head-head nutating": Machine(
            head=[(Z, rand_point(80)), (unit([0.0, 1.0, 1.0]), rand_point(80))], gauge=rand_point()
        ),
        "single A table": Machine(work=[(X, rand_point(80))], gauge=rand_point()),
    }
    for m in out.values():
        m.fix_rot = rot(rand_unit(), rng.uniform(-3, 3))
        m.fix_shift = rand_point(60)
    return out


def sample(m, q0, th0, q1, th1, length):
    w = np.empty((N, 3))
    a = np.empty((N, 3))
    for i, s in enumerate(S):
        w[i], a[i] = m.forward(q0 + s * (q1 - q0), th0 + s * (th1 - th0), length)
    return w, a


def angle(a, b):
    return 2.0 * np.arcsin(np.clip(np.linalg.norm(a - b, axis=-1) / 2.0, 0.0, 1.0))


def i1_joint_linear():
    ok_all = True
    for name, m in machines().items():
        worst = np.zeros(3)
        loosest = np.full(3, np.inf)
        for case in range(120):
            # Small, medium and large blocks, some with nearly no rotation.
            scale = [0.002, 0.05, 0.6, 3.0][case % 4]
            th0 = rng.uniform(-np.pi, np.pi, size=m.n_rot())
            th1 = th0 + rng.uniform(-scale, scale, size=m.n_rot())
            q0 = rand_point(300.0)
            q1 = q0 + rng.uniform(-1.0, 1.0, size=3) * [0.01, 1.0, 20.0, 150.0][case % 4]
            length = rng.uniform(20.0, 250.0)
            w, a = sample(m, q0, th0, q1, th1, length)
            chord = w[0] + S[:, None] * (w[-1] - w[0])
            tip = np.max(np.linalg.norm(w - chord, axis=1))
            great = np.array([slerp(a[0], a[-1], s) for s in S])
            axis = np.max(angle(a, great))
            speed = np.max(np.linalg.norm(np.gradient(w, S, axis=0, edge_order=2) - (w[-1] - w[0]), axis=1))
            b_tip, b_axis, b_speed = joint_linear_bounds(m, q0, th0, q1, th1, length)
            # Finite differences of the samples carry an error of their own.
            fd = 2.0 * b_speed * (S[1] - S[0]) + 1e-9
            for k, (true, bound) in enumerate(((tip, b_tip), (axis, b_axis), (speed - fd, b_speed))):
                if bound > 1e-12:
                    worst[k] = max(worst[k], true / bound)
                    if case % 4 >= 2:
                        loosest[k] = min(loosest[k], true / bound)
                elif true > 1e-9:
                    worst[k] = np.inf
        ok_all &= report(
            f"I1 joints interpolated linearly, {name}",
            bool(np.all(worst <= 1.0)),
            f"worst true/bound: tip {worst[0]:.3f}, axis {worst[1]:.3f}, tip speed {worst[2]:.3f}; "
            f"least on large blocks: tip {loosest[0]:.3f}, axis {loosest[1]:.3f}",
        )
    return ok_all


def tcp_block(m, w0, th0, w1, th1, length):
    """Tool-centre-point mode: tip on its chord, rotary angles linear."""
    a = np.empty((N, 3))
    q = np.empty((N, 3))
    for i, s in enumerate(S):
        th = th0 + s * (th1 - th0)
        q[i] = m.linear(w0 + s * (w1 - w0), th, length)
        _, a[i] = m.forward(q[i], th, length)
    return q, a


def tcp_bounds(m, w0, th0, w1, th1, length):
    """Section 3.3 (axis) and 4.2 (linear joint speed per unit s)."""
    d = np.abs(th1 - th0)
    total = float(np.sum(d))
    _, a0 = m.forward(m.linear(w0, th0, length), th0, length)
    _, a1 = m.forward(m.linear(w1, th1, length), th1, length)
    omega = np.arccos(np.clip(a0 @ a1, -1.0, 1.0))
    axis = 2.0 * np.arcsin(min(1.0, (total * total + omega * omega) / 16.0))
    # q = R_W(F w) - R_H(tip0): each chain's speed by the step rule.
    from mx import axis_distance

    nw = m.n_work()
    x0 = m.fix_rot @ w0 + m.fix_shift
    x1 = m.fix_rot @ w1 + m.fix_shift
    vel = np.linalg.norm(w1 - w0)
    for i in reversed(range(nw)):
        u, p = m.work[i]
        dist = 0.5 * (axis_distance(x0, u, p) + axis_distance(x1, u, p) + vel)
        vel = d[i] * dist + vel
        x0 = p + rot(u, th0[i]) @ (x0 - p)
        x1 = p + rot(u, th1[i]) @ (x1 - p)
    y = m.tip0(length)
    y0 = y1 = y
    hvel = 0.0
    for j in reversed(range(len(m.head))):
        u, p = m.head[j]
        dist = 0.5 * (axis_distance(y0, u, p) + axis_distance(y1, u, p) + hvel)
        hvel = d[nw + j] * dist + hvel
        y0 = p + rot(u, th0[nw + j]) @ (y0 - p)
        y1 = p + rot(u, th1[nw + j]) @ (y1 - p)
    return axis, vel + hvel


def i2_tcp():
    ok_all = True
    for name, m in machines().items():
        worst_axis = worst_speed = 0.0
        loose = np.inf
        for case in range(120):
            scale = [0.002, 0.05, 0.6, 3.0][case % 4]
            th0 = rng.uniform(-np.pi, np.pi, size=m.n_rot())
            th1 = th0 + rng.uniform(-scale, scale, size=m.n_rot())
            w0 = rand_point(150.0)
            w1 = w0 + rng.uniform(-1.0, 1.0, size=3) * [0.01, 1.0, 20.0, 150.0][case % 4]
            length = rng.uniform(20.0, 250.0)
            q, a = tcp_block(m, w0, th0, w1, th1, length)
            great = np.array([slerp(a[0], a[-1], s) for s in S])
            true_axis = np.max(angle(a, great))
            true_speed = np.max(np.linalg.norm(np.gradient(q, S, axis=0, edge_order=2), axis=1))
            b_axis, b_speed = tcp_bounds(m, w0, th0, w1, th1, length)
            if b_axis > 1e-12:
                worst_axis = max(worst_axis, true_axis / b_axis)
                if case % 4 >= 2:
                    loose = min(loose, true_axis / b_axis)
            worst_speed = max(worst_speed, true_speed / (b_speed * (1.0 + 1e-6) + 1e-9))
        ok_all &= report(
            f"I2 tool-centre-point mode, rotary angles linear, {name}",
            worst_axis <= 1.0 and worst_speed <= 1.0,
            f"worst true/bound: axis {worst_axis:.3f} (least on large blocks {loose:.3f}), "
            f"linear joint speed {worst_speed:.3f}",
        )
    return ok_all


def solve(m, w, a, length, previous, allowed):
    """The solution nearest the previous joint angles (section 2.6, locally).
    At a singular direction the free outer joint keeps its previous value
    (section 2.5). `allowed` filters solutions by travel limits."""
    sols, status = m.inverse_angles(a)
    if status == "unreachable":
        return None
    best = None
    for th in sols:
        th = np.where(np.isnan(th), previous, th)
        th = previous + wrap(th - previous)
        if not allowed(th):
            continue
        cost = np.max(np.abs(th - previous))
        if best is None or cost < best[0]:
            best = (cost, th)
    if best is None:
        return None
    return m.linear(w, best[1], length), best[1]


def subdivide(m, w0, a0, w1, a1, length, tol_mm, tol_rad, start, mode, allowed=lambda th: True, depth=0, max_depth=24):
    """Section 3.4: bisect the planned path (tip chord, axis great circle)
    until each block's bound is within tolerance. Returns the blocks, or
    None when the depth runs out (the path is refused)."""
    first = solve(m, w0, a0, length, start, allowed)
    if first is None:
        return None
    q0, th0 = first
    second = solve(m, w1, a1, length, th0, allowed)
    if second is None:
        return None
    q1, th1 = second
    if mode == "joint":
        tip, axis, _ = joint_linear_bounds(m, q0, th0, q1, th1, length)
    else:
        axis, _ = tcp_bounds(m, w0, th0, w1, th1, length)
        tip = 0.0
    if tip <= tol_mm and axis <= tol_rad:
        return [(q0, th0, q1, th1, w0, a0, w1, a1)]
    if depth >= max_depth:
        return None
    wm, am = 0.5 * (w0 + w1), slerp(a0, a1, 0.5)
    left = subdivide(m, w0, a0, wm, am, length, tol_mm, tol_rad, start, mode, allowed, depth + 1, max_depth)
    if left is None:
        return None
    right = subdivide(m, wm, am, w1, a1, length, tol_mm, tol_rad, left[-1][3], mode, allowed, depth + 1, max_depth)
    if right is None:
        return None
    return left + right


def true_deviation(m, block, length, mode):
    q0, th0, q1, th1, w0, a0, w1, a1 = block
    n = 41
    tip = axis = 0.0
    for s in np.linspace(0.0, 1.0, n):
        th = th0 + s * (th1 - th0)
        q = q0 + s * (q1 - q0) if mode == "joint" else m.linear(w0 + s * (w1 - w0), th, length)
        w, a = m.forward(q, th, length)
        tip = max(tip, np.linalg.norm(w - (w0 + s * (w1 - w0))))
        axis = max(axis, float(angle(a, slerp(a0, a1, s))))
    return tip, axis


def i3_subdivision():
    ok_all = True
    tol_mm, tol_rad = 0.002, np.radians(0.02)
    m = Machine(work=[(X, np.array([0.0, 5.0, -60.0])), (Z, np.array([10.0, 5.0, 0.0]))], gauge=np.zeros(3))
    pole = Z
    length = 120.0
    for mode in ("joint", "tcp"):
        worst_tip = worst_axis = 0.0
        blocks_total = 0
        refused = 0
        for case in range(24):
            # Paths that pass the singular direction at a small distance.
            miss = [0.2, 0.02, 0.002, 0.0002][case % 4]
            side = unit(np.cross(pole, rand_unit()))
            along = unit(np.cross(pole, side))
            a0 = unit(pole + miss * side - 0.35 * along)
            a1 = unit(pole + miss * side + 0.35 * along)
            w0 = rand_point(60.0)
            w1 = w0 + unit(rng.normal(size=3)) * 12.0
            start = m.inverse_angles(a0)[0][0]
            blocks = subdivide(m, w0, a0, w1, a1, length, tol_mm, tol_rad, start, mode)
            if blocks is None:
                refused += 1
                continue
            blocks_total += len(blocks)
            for b in blocks:
                tip, axis = true_deviation(m, b, length, mode)
                worst_tip = max(worst_tip, tip / tol_mm)
                worst_axis = max(worst_axis, axis / tol_rad)
        ok_all &= report(
            f"I3 subdivision near the singular direction ({mode})",
            worst_tip <= 1.0 and worst_axis <= 1.0 and refused == 0,
            f"{blocks_total} blocks over 24 paths, worst true/tolerance: tip {worst_tip:.3f}, axis {worst_axis:.3f}; "
            f"refused {refused}",
        )
    # Through the singular direction exactly. With a tilt joint that can
    # swing through zero the path is continuous in the joints (the tilt
    # changes sign, the outer joint stays). With a one-sided tilt joint the
    # outer joint must make a half turn at the pole, which no subdivision of
    # the path makes continuous: the rule must refuse, not converge.
    side = unit(np.cross(pole, rand_unit()))
    a0, a1 = unit(pole - 0.3 * side), unit(pole + 0.3 * side)
    w0 = rand_point(60.0)
    w1 = w0 + unit(rng.normal(size=3)) * 12.0
    start = [th for th in m.inverse_angles(a0)[0] if th[0] >= 0.0][0]
    worst = 0.0
    through = subdivide(m, w0, a0, w1, a1, length, tol_mm, tol_rad, start, "tcp")
    if through is not None:
        for b in through:
            tip, axis = true_deviation(m, b, length, "tcp")
            worst = max(worst, tip / tol_mm, axis / tol_rad)
    one_sided = subdivide(m, w0, a0, w1, a1, length, tol_mm, tol_rad, start, "tcp", allowed=lambda th: th[0] >= -1e-12)
    ends = [th for th in m.inverse_angles(a1)[0] if th[0] >= 0.0][0]
    jump = abs(float(wrap(ends[1] - start[1])))
    ok_all &= report(
        "I3 path through the singular direction",
        through is not None and worst <= 1.0 and one_sided is None and abs(jump - np.pi) < 1e-6,
        f"tilt joint free to change sign: {0 if through is None else len(through)} blocks, worst true/tolerance "
        f"{worst:.3f}; tilt joint one-sided: outer joint must turn {np.degrees(jump):.3f} deg in place, "
        f"subdivision {'refused' if one_sided is None else 'accepted'}",
    )
    return ok_all


def i4_pole_block_count():
    """Blocks needed to pass the pole against the miss distance (tcp mode)."""
    tol_rad = np.radians(0.02)
    m = Machine(work=[(X, np.zeros(3)), (Z, np.zeros(3))], gauge=np.zeros(3))
    length = 100.0
    counts = []
    for miss in (1e-1, 1e-2, 1e-3, 1e-4):
        a0 = unit(Z + miss * X - 0.3 * Y)
        a1 = unit(Z + miss * X + 0.3 * Y)
        w0, w1 = np.zeros(3), np.array([10.0, 0.0, 0.0])
        start = m.inverse_angles(a0)[0][0]
        blocks = subdivide(m, w0, a0, w1, a1, length, 1.0, tol_rad, start, "tcp", max_depth=40)
        swing = abs(blocks[-1][3][1] - blocks[0][1][1])
        counts.append((miss, len(blocks), np.degrees(swing)))
    text = "; ".join(f"miss {c[0]:g} rad: {c[1]} blocks, outer joint swings {c[2]:.1f} deg" for c in counts)
    predicted = np.pi / np.sqrt(8.0 * 2.0 * np.sin(tol_rad / 2.0))
    ok = counts[-1][1] <= 8 * predicted and counts[-1][1] >= counts[0][1]
    return report(
        "I4 blocks to pass the singular direction",
        ok,
        f"{text}; half turn over blocks of sqrt(8 * chord(tolerance)) rad each: {predicted:.1f}",
    )


if __name__ == "__main__":
    results = [i1_joint_linear(), i2_tcp(), i3_subdivision(), i4_pole_block_count()]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
