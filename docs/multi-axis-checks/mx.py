"""Shared reference implementation for the checks of docs/multi-axis.md.

This is the document's section 2 written out: one machine description for
table-table, head-table, head-head and single-rotary machines (orthogonal
or nutating axes, with centre offsets), its forward map and its closed-form
inverse with every branch. The check scripts compare it with independent
computations; nothing here is engine code.

Conventions (docs/multi-axis.md, section 2.1). Lengths mm, angles rad.
A rotary joint is (u, p): the body it carries turns by the right-hand rule
about the unit vector u through the point p for a positive joint value, both
given in machine coordinates with every joint at zero. `work` lists the
joints between the machine base and the workpiece, base side first; `head`
those between the base and the tool, base side first. The linear axes are
orthogonal, upstream of every rotary joint, and q is the position of the tool
side relative to the work side at rotary zero.
"""

from dataclasses import dataclass, field

import numpy as np

TAU = 2.0 * np.pi


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rot(u, angle):
    """Rotation matrix about unit vector u by angle (Rodrigues)."""
    u = np.asarray(u, float)
    k = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def angle_about(e, a, b):
    """The angle of the rotation about e that takes a to b (same e-part)."""
    return np.arctan2(e @ np.cross(a, b), a @ b - (e @ a) * (e @ b))


@dataclass
class Machine:
    work: list = field(default_factory=list)  # [(u, p)] base -> workpiece
    head: list = field(default_factory=list)  # [(u, p)] base -> tool
    gauge: np.ndarray = field(default_factory=lambda: np.zeros(3))  # g0
    tool_dir: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))  # k0
    fix_rot: np.ndarray = field(default_factory=lambda: np.eye(3))  # F: work -> table
    fix_shift: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def n_work(self):
        return len(self.work)

    def n_rot(self):
        return len(self.work) + len(self.head)

    # theta is ordered work joints (base side first), then head joints.
    def _split(self, theta):
        theta = np.asarray(theta, float)
        return theta[: len(self.work)], theta[len(self.work) :]

    def _chain(self, joints, angles, x):
        """Base-side joint outermost: A1(A2(...x))."""
        for (u, p), t in reversed(list(zip(joints, angles))):
            x = p + rot(u, t) @ (x - p)
        return x

    def _chain_inv(self, joints, angles, x):
        for (u, p), t in zip(joints, angles):
            x = p + rot(u, -t) @ (x - p)
        return x

    def _chain_rot(self, joints, angles):
        r = np.eye(3)
        for (u, _), t in zip(joints, angles):
            r = r @ rot(u, t)
        return r

    def tip0(self, length):
        return self.gauge - length * self.tool_dir

    def forward(self, q, theta, length):
        """Joints -> (tip w, tool axis a) in work coordinates."""
        tw, th = self._split(theta)
        m = np.asarray(q, float) + self._chain(self.head, th, self.tip0(length))
        table = self._chain_inv(self.work, tw, m)
        w = self.fix_rot.T @ (table - self.fix_shift)
        a = self.fix_rot.T @ self._chain_rot(self.work, tw).T @ self._chain_rot(self.head, th) @ self.tool_dir
        return w, a

    def linear(self, w, theta, length):
        """The linear joints that put the tip at w for given rotary angles."""
        tw, th = self._split(theta)
        table = self.fix_rot @ np.asarray(w, float) + self.fix_shift
        return self._chain(self.work, tw, table) - self._chain(self.head, th, self.tip0(length))

    def sequence(self):
        """Rotations acting on k0, outermost first: [(e, sign, joint index)].

        a_hat = Rot(-work_n) ... Rot(-work_1) Rot(head_1) ... Rot(head_m) k0.
        """
        seq = [(self.work[i][0], -1.0, i) for i in reversed(range(len(self.work)))]
        seq += [(self.head[j][0], 1.0, len(self.work) + j) for j in range(len(self.head))]
        return seq

    def inverse_angles(self, a, singular_tol=1e-12):
        """All rotary solutions for tool axis a (work coordinates).

        Returns (solutions, status): each solution an array of joint angles
        in (-pi, pi]; status is 'ok', 'unreachable', or 'singular' (then the
        outer joint is free and the solutions carry it as nan).
        """
        t = self.fix_rot @ unit(a)
        v = self.tool_dir
        seq = self.sequence()
        if len(seq) == 0:
            return ([np.zeros(0)], "ok") if np.linalg.norm(t - v) < 1e-9 else ([], "unreachable")
        if len(seq) == 1:
            (e, sign, index) = seq[0]
            if abs(e @ v - e @ t) > 1e-9:
                return [], "unreachable"
            if np.linalg.norm(np.cross(e, v)) < singular_tol:
                return [np.array([np.nan])], "singular"
            return [np.array([sign * angle_about(e, v, t)])], "ok"
        (e1, s1, i1), (e2, s2, i2) = seq
        mu, al, be = e1 @ e2, e1 @ t, e2 @ v
        den = 1.0 - mu * mu
        x = (al - mu * be) / den
        y = (be - mu * al) / den
        z2 = (1.0 - x * x - y * y - 2.0 * x * y * mu) / den
        if z2 < -1e-12:
            return [], "unreachable"
        z = np.sqrt(max(z2, 0.0))
        n = np.cross(e1, e2)
        out = []
        singular = np.linalg.norm(np.cross(e1, t)) < singular_tol
        for sgn in (1.0, -1.0) if z > 0.0 else (1.0,):
            c = x * e1 + y * e2 + sgn * z * n
            f2 = angle_about(e2, v, c)
            f1 = np.nan if singular else angle_about(e1, c, t)
            theta = np.zeros(2)
            theta[i1] = s1 * f1
            theta[i2] = s2 * f2
            out.append(theta)
        return out, ("singular" if singular else "ok")

    def inverse(self, w, a, length):
        """All (q, theta) for the pose, and the status of inverse_angles."""
        sols, status = self.inverse_angles(a)
        if status != "ok":
            return [], status
        return [(self.linear(w, th, length), th) for th in sols], status


def wrap(d):
    """Angle difference wrapped to (-pi, pi]."""
    return (np.asarray(d) + np.pi) % TAU - np.pi


def slerp(a0, a1, s):
    om = np.arccos(np.clip(a0 @ a1, -1.0, 1.0))
    if om < 1e-15:
        return a0.copy()
    return (np.sin((1.0 - s) * om) * a0 + np.sin(s * om) * a1) / np.sin(om)


def axis_distance(x, u, p):
    """Distance from point x to the line through p along unit u."""
    d = x - p
    return np.linalg.norm(d - (d @ u) * u)


def joint_linear_bounds(m, q0, th0, q1, th1, length):
    """Section 3.2: bounds for joints interpolated linearly, s in [0, 1].

    Returns (tip_dev, axis_dev_rad, tip_speed_dev): upper bounds on the
    tip's distance from its chord at the same s, on the angle between the
    tool axis and the great-circle interpolation of its ends at the same s,
    and on |w'(s) - (w1 - w0)|.
    """
    nw = m.n_work()
    d = np.asarray(th1, float) - np.asarray(th0, float)
    # Head chain, tool side first: x = tip0, then each joint outward.
    x0 = x1 = m.tip0(length)
    vel = acc = 0.0
    for j in reversed(range(len(m.head))):
        u, p = m.head[j]
        dj = abs(d[nw + j])
        dist = 0.5 * (axis_distance(x0, u, p) + axis_distance(x1, u, p) + vel)
        acc = dj * dj * dist + 2.0 * dj * vel + acc
        vel = dj * dist + vel
        x0 = p + rot(u, th0[nw + j]) @ (x0 - p)
        x1 = p + rot(u, th1[nw + j]) @ (x1 - p)
    x0, x1 = x0 + q0, x1 + q1
    vel = vel + np.linalg.norm(np.asarray(q1) - np.asarray(q0))
    # Work chain inverted, base side first.
    for i in range(nw):
        u, p = m.work[i]
        di = abs(d[i])
        dist = 0.5 * (axis_distance(x0, u, p) + axis_distance(x1, u, p) + vel)
        acc = di * di * dist + 2.0 * di * vel + acc
        vel = di * dist + vel
        x0 = p + rot(u, -th0[i]) @ (x0 - p)
        x1 = p + rot(u, -th1[i]) @ (x1 - p)
    tip_dev = acc / 8.0
    total = float(np.sum(np.abs(d)))
    _, a0 = m.forward(q0, th0, length)
    _, a1 = m.forward(q1, th1, length)
    omega = np.arccos(np.clip(a0 @ a1, -1.0, 1.0))
    chord = (total * total + omega * omega) / 8.0
    axis_dev = 2.0 * np.arcsin(min(1.0, chord / 2.0))
    return tip_dev, axis_dev, acc / 2.0


def report(name, ok, detail):
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")
    return ok
