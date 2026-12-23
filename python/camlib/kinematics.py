"""A machine's rotary kinematics, as its owner declares them (#2).

The mathematics is docs/multi-axis.md, section 2. The engine solves for joints (:meth:`Kinematics.reach`,
:meth:`Kinematics.linear`); :meth:`Kinematics.pose` is separate Python that only runs joints forward, which is what a
decoder needs, so the check of a posted program shares no code with what wrote it.

Nothing is assumed from a joint's letter: controllers differ in which way A, B and C turn. The common machines, with the
standard's directions (a positive turn is counterclockwise about the machine's axis as the tool sees the work, so a
table's own axis is the negative one)::

    # trunnion A/C, the C table on the A cradle
    Kinematics((RotaryJoint("A", "work", (-1, 0, 0), a_point, ...), RotaryJoint("C", "work", (0, 0, -1), c_point, ...)))
    # rotary table C (or B) with a swivelling head
    Kinematics((RotaryJoint("C", "work", (0, 0, -1), c_point, ...), RotaryJoint("B", "head", (0, 1, 0), b_point, ...)))
    # fork head
    Kinematics((RotaryJoint("C", "head", (0, 0, 1), c_point, ...), RotaryJoint("B", "head", (0, 1, 0), b_point, ...)))
    # one rotary along X on a mill's table
    Kinematics((RotaryJoint("A", "work", (-1, 0, 0), a_point, ...),))
"""

from dataclasses import asdict, dataclass, replace
import json
import math

from ._buffers import native
from .motion import WorkFrame


@dataclass(frozen=True)
class RotaryJoint:
    """One rotary joint. ``side`` is ``"work"`` (it carries the workpiece) or ``"head"`` (it carries the tool);
    ``axis`` the unit direction a positive value turns its body about by the right-hand rule, ``point_mm`` a point on
    its axis, both in machine coordinates with every rotary joint at zero. ``travel_deg`` its limits, or
    ``wraps=True`` when it turns without end. ``clamp_codes`` are the codes that engage and release its brake, where the
    program works it, each a block of its own (``("M10", "M11")``, or ``("M64 P0", "M65 P0")`` for a digital output). No
    value has a default that stands in for the machine's."""

    word: str
    side: str
    axis: tuple
    point_mm: tuple
    max_rate_deg_min: float
    travel_deg: tuple | None = None
    wraps: bool = False
    max_acceleration_deg_s2: float | None = None
    clamp_codes: tuple | None = None

    def to_dict(self):
        out = {
            "word": self.word,
            "side": self.side,
            "axis": [float(v) for v in self.axis],
            "point_mm": [float(v) for v in self.point_mm],
            "wraps": self.wraps,
            "max_rate_rad_s": math.radians(self.max_rate_deg_min) / 60,
        }
        if self.travel_deg is not None:
            out["travel_rad"] = [math.radians(v) for v in self.travel_deg]
        if self.max_acceleration_deg_s2 is not None:
            out["max_acceleration_rad_s2"] = math.radians(self.max_acceleration_deg_s2)
        return out


@dataclass(frozen=True)
class RotarySolution:
    """Rotary joint values (degrees, in the declared order) that give a tool axis. ``free`` marks a joint the axis does
    not decide, which holds the value asked for."""

    rotary_deg: tuple
    branch: int
    free: tuple


@dataclass(frozen=True)
class Kinematics:
    """A machine with up to two rotary joints: the work side ones first, from the base to the workpiece, then the head
    side ones, from the base to the tool. ``tool_axis`` is the spindle's direction (tip toward spindle) and
    ``gauge_mm`` its gauge point in machine coordinates with every joint at zero. ``part_to_machine`` places the part's
    coordinates on the machine at rotary zero. ``prefer=(word, "+" or "-")`` picks between the two solutions of a tool
    axis by the sign of one joint; without it the nearer one is taken."""

    joints: tuple
    tool_axis: tuple = (0, 0, 1)
    gauge_mm: tuple = (0, 0, 0)
    part_to_machine: WorkFrame = WorkFrame()
    prefer: tuple | None = None

    def __post_init__(self):
        if self.prefer is not None and (len(self.prefer) != 2 or self.prefer[1] not in ("+", "-")):
            raise ValueError('kinematics prefer is a joint\'s word and "+" or "-", for example ("B", "+")')
        for j in self.joints:
            if j.clamp_codes is not None and len(j.clamp_codes) != 2:
                raise ValueError(f"rotary joint {j.word} clamp_codes are its clamp and its unclamp code")
        native.kinematics_check(self._json())

    def to_dict(self):
        out = {
            "joints": [j.to_dict() for j in self.joints],
            "tool_axis": [float(v) for v in self.tool_axis],
            "gauge_mm": [float(v) for v in self.gauge_mm],
            "part_to_machine": asdict(self.part_to_machine),
        }
        if self.prefer is not None:
            out["prefer"] = {"word": self.prefer[0], "positive": self.prefer[1] == "+"}
        return out

    def _json(self):
        return json.dumps(self.to_dict())

    def with_part(self, part_to_machine):
        """The same machine with the part placed elsewhere on it."""
        return replace(self, part_to_machine=part_to_machine)

    def _pair(self, rotary_deg):
        values = tuple(rotary_deg)
        if len(values) != len(self.joints):
            raise ValueError(f"{len(self.joints)} rotary joint values are needed, one for each joint in order")
        return [math.radians(v) for v in values] + [0.0] * (2 - len(values))

    def reach(self, axis, from_deg=None):
        """The rotary joint values that point the tool along ``axis`` (a unit vector in part coordinates) inside every
        joint's travel, the one to take first: the preferred sign, then the nearest to ``from_deg``. Raises ValueError
        saying which joint stops it when there is none."""
        start = self._pair(from_deg if from_deg is not None else [0.0] * len(self.joints))
        found = json.loads(native.kinematics_reach(self._json(), [float(v) for v in axis], start))
        n = len(self.joints)
        return tuple(
            RotarySolution(tuple(math.degrees(v) for v in s["rotary_rad"][:n]), s["branch"], tuple(s["free"][:n]))
            for s in found
        )

    def linear(self, tip, rotary_deg, gauge_length_mm):
        """Machine X, Y, Z that put the tip at ``tip`` (part coordinates) with the rotary joints as given."""
        return tuple(
            native.kinematics_linear(
                self._json(), [float(v) for v in tip], self._pair(rotary_deg), float(gauge_length_mm)
            )
        )

    def pose(self, linear_mm, rotary_deg, gauge_length_mm):
        """(tip, axis) in part coordinates of the tool at these joints. Its own arithmetic, not the engine's."""
        angles = self._pair(rotary_deg)
        k0 = _unit(self.tool_axis)
        tip = [g - gauge_length_mm * k for g, k in zip(self.gauge_mm, k0)]
        axis = list(k0)
        work = [(j, a) for j, a in zip(self.joints, angles) if j.side == "work"]
        head = [(j, a) for j, a in zip(self.joints, angles) if j.side == "head"]
        for j, a in reversed(head):
            m = _matrix(_unit(j.axis), a)
            tip = [p + v for p, v in zip(j.point_mm, _apply(m, [t - p for t, p in zip(tip, j.point_mm)]))]
            axis = _apply(m, axis)
        tip = [t + q for t, q in zip(tip, linear_mm)]
        for j, a in work:
            m = _matrix(_unit(j.axis), -a)
            tip = [p + v for p, v in zip(j.point_mm, _apply(m, [t - p for t, p in zip(tip, j.point_mm)]))]
            axis = _apply(m, axis)
        f = self.part_to_machine
        tip = [t - o for t, o in zip(tip, f.origin_mm)]
        return tuple(_dot(e, tip) for e in (f.x, f.y, f.z)), tuple(_dot(e, axis) for e in (f.x, f.y, f.z))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _unit(v):
    n = math.sqrt(_dot(v, v))
    return [x / n for x in v]


def _apply(m, v):
    return [_dot(row, v) for row in m]


def _matrix(u, angle):
    """The rotation by ``angle`` about the unit vector ``u``, by the right-hand rule."""
    (x, y, z), s, c = u, math.sin(angle), math.cos(angle)
    v = 1 - c
    return [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
    ]
