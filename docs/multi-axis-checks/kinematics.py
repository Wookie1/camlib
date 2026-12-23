"""Checks of docs/multi-axis.md section 2 (kinematics).

What would falsify the section:
 K1  a joint vector whose forward pose has no inverse solution equal to it,
     or an inverse solution whose forward pose is not the pose asked for;
 K2  the general formulation disagreeing with LinuxCNC's own kinematics
     source (xyzac-trt, xyzbc-trt: src/emc/kinematics/trtfuncs.c; 5axiskins:
     src/emc/kinematics/5axiskins.c, branch 2.9), transcribed below;
 K3  a tool axis the closed-form existence condition calls reachable that a
     brute-force search cannot reach, or the reverse;
 K4  a pose near a singular direction whose inverse solutions do not
     reproduce the pose (the angles are ill-conditioned there, the pose must
     not be), or a singular direction not reported as singular.
Each check prints PASS or FAIL and its worst margin.
"""

import sys

import numpy as np

from mx import Machine, report, rot, unit, wrap

rng = np.random.default_rng(20261222)
X, Y, Z = np.eye(3)


def rand_unit():
    return unit(rng.normal(size=3))


def rand_point(scale=200.0):
    return rng.uniform(-scale, scale, size=3)


def rand_fixture():
    return rot(rand_unit(), rng.uniform(-np.pi, np.pi)), rand_point(100.0)


def configurations():
    """Name -> machine. Centres are offset and the axes do not intersect."""
    out = {}
    fr, fs = rand_fixture()
    out["table-table A/C (trunnion)"] = Machine(
        work=[(X, rand_point()), (Z, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["table-table B/C"] = Machine(
        work=[(Y, rand_point()), (Z, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["head-table B head / C table"] = Machine(
        work=[(Z, rand_point())], head=[(Y, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["head-table A head / B table (horizontal)"] = Machine(
        work=[(Y, rand_point())], head=[(X, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["head-head C/B (fork)"] = Machine(
        head=[(Z, rand_point()), (-Y, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["head-head C / 45 deg nutating"] = Machine(
        head=[(Z, rand_point()), (unit([0.0, 1.0, 1.0]), rand_point())],
        gauge=rand_point(),
        fix_rot=fr,
        fix_shift=fs,
    )
    fr, fs = rand_fixture()
    out["table-table 45 deg nutating / C"] = Machine(
        work=[(unit([0.0, 1.0, 1.0]), rand_point()), (Z, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    fr, fs = rand_fixture()
    out["table-table skew axes (random)"] = Machine(
        work=[(unit([1.0, 0.2, -0.1]), rand_point()), (unit([0.1, -0.15, 1.0]), rand_point())],
        gauge=rand_point(),
        fix_rot=fr,
        fix_shift=fs,
    )
    fr, fs = rand_fixture()
    out["single A table"] = Machine(work=[(X, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs)
    fr, fs = rand_fixture()
    out["single B head"] = Machine(head=[(Y, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs)
    fr, fs = rand_fixture()
    out["single C table (tool parallel: degenerate)"] = Machine(
        work=[(Z, rand_point())], gauge=rand_point(), fix_rot=fr, fix_shift=fs
    )
    return out


def k1_round_trips():
    ok_all = True
    for name, m in configurations().items():
        worst_pose = worst_joint = 0.0
        counts = {}
        degenerate = "degenerate" in name
        for _ in range(4000):
            theta = rng.uniform(-np.pi, np.pi, size=m.n_rot())
            q = rand_point(300.0)
            length = rng.uniform(20.0, 250.0)
            w, a = m.forward(q, theta, length)
            sols, status = m.inverse(w, a, length)
            if degenerate:
                # The tool is along the only rotary axis: every angle gives
                # the same axis, so the inverse must say singular, never pick.
                if status != "singular":
                    worst_joint = np.inf
                continue
            if status != "ok":
                # A random pose sits on the singular direction with probability 0.
                worst_joint = np.inf
                continue
            counts[len(sols)] = counts.get(len(sols), 0) + 1
            best = np.inf
            for qs, ths in sols:
                w2, a2 = m.forward(qs, ths, length)
                worst_pose = max(worst_pose, np.linalg.norm(w2 - w), np.linalg.norm(a2 - a))
                best = min(best, max(np.max(np.abs(wrap(ths - theta))), np.linalg.norm(qs - q) / 300.0))
            worst_joint = max(worst_joint, best)
        ok = worst_pose < 1e-9 and worst_joint < 1e-7
        ok_all &= report(
            f"K1 round trip, {name}",
            ok,
            f"worst pose error {worst_pose:.3e} (mm or unit vector), worst joint mismatch {worst_joint:.3e}, "
            f"solutions per pose {dict(sorted(counts.items())) if counts else 'singular for every pose'}",
        )
    return ok_all


def linuxcnc_xyzac_forward(j, a, c, rp, dy, dz, dt):
    """trtfuncs.c xyzacKinematicsForward, lines 151-195, angles in rad."""
    dz = dz + dt
    x = np.cos(c) * (j[0] - rp[0]) + np.sin(c) * np.cos(a) * (j[1] - dy - rp[1])
    x += np.sin(c) * np.sin(a) * (j[2] - dz - rp[2]) + np.sin(c) * dy + rp[0]
    y = -np.sin(c) * (j[0] - rp[0]) + np.cos(c) * np.cos(a) * (j[1] - dy - rp[1])
    y += np.cos(c) * np.sin(a) * (j[2] - dz - rp[2]) + np.cos(c) * dy + rp[1]
    z = -np.sin(a) * (j[1] - dy - rp[1]) + np.cos(a) * (j[2] - dz - rp[2]) + dz + rp[2]
    return np.array([x, y, z])


def linuxcnc_xyzac_inverse(p, a, c, rp, dy, dz, dt):
    """trtfuncs.c xyzacKinematicsInverse, lines 197-253."""
    dz = dz + dt
    x = np.cos(c) * (p[0] - rp[0]) - np.sin(c) * (p[1] - rp[1]) + rp[0]
    y = np.sin(c) * np.cos(a) * (p[0] - rp[0]) + np.cos(c) * np.cos(a) * (p[1] - rp[1])
    y += -np.sin(a) * (p[2] - rp[2]) - np.cos(a) * dy + np.sin(a) * dz + dy + rp[1]
    z = np.sin(c) * np.sin(a) * (p[0] - rp[0]) + np.cos(c) * np.sin(a) * (p[1] - rp[1])
    z += np.cos(a) * (p[2] - rp[2]) - np.sin(a) * dy - np.cos(a) * dz + dz + rp[2]
    return np.array([x, y, z])


def linuxcnc_xyzbc_forward(j, b, c, rp, dx, dz, dt):
    """trtfuncs.c xyzbcKinematicsForward, lines 255-299."""
    dz = dz + dt
    x = np.cos(c) * np.cos(b) * (j[0] - dx - rp[0]) + np.sin(c) * (j[1] - rp[1])
    x += -np.cos(c) * np.sin(b) * (j[2] - dz - rp[2]) + np.cos(c) * dx + rp[0]
    y = -np.sin(c) * np.cos(b) * (j[0] - dx - rp[0]) + np.cos(c) * (j[1] - rp[1])
    y += np.sin(c) * np.sin(b) * (j[2] - dz - rp[2]) - np.sin(c) * dx + rp[1]
    z = np.sin(b) * (j[0] - dx - rp[0]) + np.cos(b) * (j[2] - dz - rp[2]) + dz + rp[2]
    return np.array([x, y, z])


def linuxcnc_5axis_forward(j, b, c, w, pivot):
    """5axiskins.c fiveaxis_KinematicsForward, lines 73-122 (s2r with
    theta = C, phi = 180 deg - B)."""
    r = pivot + w
    p = np.pi - b
    return np.array(
        [
            j[0] + r * np.sin(p) * np.cos(c),
            j[1] + r * np.sin(p) * np.sin(c),
            j[2] + pivot + r * np.cos(p),
        ]
    )


def k2_linuxcnc():
    ok_all = True
    worst = worst_inv = worst_axis = 0.0
    for _ in range(4000):
        rp, dy, dz = rand_point(150.0), rng.uniform(-40, 40), rng.uniform(-40, 40)
        dt = rng.uniform(0.0, 200.0)
        a, c = rng.uniform(-np.pi, np.pi, size=2)
        j = rand_point(300.0)
        # LinuxCNC: joints are the gauge point; A turns about +X through
        # rot_point + (0, dy, dz), C about +Z through rot_point; the reported
        # position is the tip plus the tool offset along Z (motion applies
        # the tool length afterwards).
        m = Machine(work=[(X, rp + np.array([0.0, dy, dz])), (Z, rp)])
        w, axis = m.forward(j, [a, c], dt)
        ref = linuxcnc_xyzac_forward(j, a, c, rp, dy, dz, dt)
        worst = max(worst, np.linalg.norm(w + dt * Z - ref))
        q = m.linear(w, [a, c], dt)
        worst_inv = max(worst_inv, np.linalg.norm(q - linuxcnc_xyzac_inverse(w + dt * Z, a, c, rp, dy, dz, dt)))
        # Tool axis in work coordinates: Rz(-c) Rx(-a) z.
        worst_axis = max(worst_axis, np.linalg.norm(axis - rot(Z, -c) @ rot(X, -a) @ Z))
    ok_all &= report(
        "K2 LinuxCNC xyzac-trt",
        max(worst, worst_inv, worst_axis) < 1e-9,
        f"forward {worst:.3e} mm, inverse {worst_inv:.3e} mm, axis {worst_axis:.3e}",
    )
    worst = 0.0
    for _ in range(4000):
        rp, dx, dz = rand_point(150.0), rng.uniform(-40, 40), rng.uniform(-40, 40)
        dt = rng.uniform(0.0, 200.0)
        b, c = rng.uniform(-np.pi, np.pi, size=2)
        j = rand_point(300.0)
        m = Machine(work=[(Y, rp + np.array([dx, 0.0, dz])), (Z, rp)])
        w, _ = m.forward(j, [b, c], dt)
        worst = max(worst, np.linalg.norm(w + dt * Z - linuxcnc_xyzbc_forward(j, b, c, rp, dx, dz, dt)))
    ok_all &= report("K2 LinuxCNC xyzbc-trt", worst < 1e-9, f"forward {worst:.3e} mm")
    worst = worst_axis = 0.0
    for _ in range(4000):
        pivot, wq = rng.uniform(50.0, 400.0), rng.uniform(-30.0, 30.0)
        b, c = rng.uniform(-np.pi, np.pi, size=2)
        j = rand_point(300.0)
        # 5axiskins: C about +Z and B about -Y, both through the pivot at
        # joints + (0, 0, pivot); the tool tip is (pivot + W) below the pivot.
        centre = np.array([0.0, 0.0, pivot])
        m = Machine(head=[(Z, centre), (-Y, centre)], gauge=centre)
        w, axis = m.forward(j, [c, b], pivot + wq)
        worst = max(worst, np.linalg.norm(w - linuxcnc_5axis_forward(j, b, c, wq, pivot)))
        worst_axis = max(
            worst_axis, np.linalg.norm(axis - np.array([-np.sin(b) * np.cos(c), -np.sin(b) * np.sin(c), np.cos(b)]))
        )
    ok_all &= report(
        "K2 LinuxCNC 5axiskins", max(worst, worst_axis) < 1e-9, f"forward {worst:.3e} mm, axis {worst_axis:.3e}"
    )
    return ok_all


def k3_existence():
    """Closed-form reachability against a brute-force search of both angles."""
    ok_all = True
    n = 720
    grid = np.linspace(-np.pi, np.pi, n, endpoint=False)
    step = 2.0 * np.pi / n
    for name, m in configurations().items():
        if m.n_rot() != 2 or "random" in name:
            continue
        seq = m.sequence()
        (e1, _, _), (e2, _, _) = seq
        # Every direction the two rotations can give k0, on the grid.
        inner = np.array([rot(e2, f) @ m.tool_dir for f in grid])  # (n, 3)
        outer = np.array([rot(e1, f) for f in grid])  # (n, 3, 3)
        reach = np.einsum("aij,bj->abi", outer, inner).reshape(-1, 3)
        wrong = 0
        margin = np.inf
        for _ in range(400):
            t = rand_unit()
            sols, status = m.inverse_angles(m.fix_rot.T @ t)
            nearest = np.arccos(np.clip(np.max(reach @ t), -1.0, 1.0))
            # The grid reaches within its own spacing of any reachable axis.
            brute = nearest <= 2.0 * step
            al, be, mu = e1 @ t, e2 @ m.tool_dir, e1 @ e2
            slack = (1.0 - mu * mu) - (al * al + be * be - 2.0 * mu * al * be)
            if abs(slack) < 0.05:
                continue  # at the boundary the grid cannot decide
            margin = min(margin, abs(slack))
            if (status != "unreachable") != brute:
                wrong += 1
        ok_all &= report(
            f"K3 existence, {name}",
            wrong == 0,
            f"{wrong} disagreements with brute force; smallest |slack| decided {margin:.3f}",
        )
    return ok_all


def k4_singular():
    ok_all = True
    for name, m in configurations().items():
        if m.n_rot() != 2:
            continue
        seq = m.sequence()
        e1 = seq[0][0]
        # Is the singular direction reachable at all? (Not on every machine.)
        for sign in (1.0, -1.0):
            pole = sign * e1
            sols, status = m.inverse_angles(m.fix_rot.T @ pole)
            if status == "unreachable":
                continue
            flagged = status == "singular"
            worst = 0.0
            for rho in (1e-3, 1e-5, 1e-7, 1e-9):
                for _ in range(200):
                    side = unit(np.cross(pole, rand_unit()))
                    t = unit(np.cos(rho) * pole + np.sin(rho) * side)
                    a = m.fix_rot.T @ t
                    w, length = rand_point(200.0), rng.uniform(20.0, 250.0)
                    sols2, status2 = m.inverse(w, a, length)
                    if status2 != "ok":
                        # Closer than the solver's own singular tolerance.
                        continue
                    for qs, ths in sols2:
                        w2, a2 = m.forward(qs, ths, length)
                        worst = max(worst, np.linalg.norm(w2 - w), np.linalg.norm(a2 - a))
            ok_all &= report(
                f"K4 singular direction {'+' if sign > 0 else '-'}e1, {name}",
                flagged and worst < 1e-7,
                f"reported singular: {flagged}; worst pose error within 1e-3..1e-9 rad of it {worst:.3e}",
            )
    return ok_all


if __name__ == "__main__":
    results = [k1_round_trips(), k2_linuxcnc(), k3_existence(), k4_singular()]
    print("ALL PASS" if all(results) else "SOME FAILED")
    sys.exit(0 if all(results) else 1)
