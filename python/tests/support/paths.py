"""Closed-form measures of emitted moves (lines and XY arcs), for tests that must not ask the planner."""

import math


def path_distance(curve, point):
    """How far `point` (x, y) lies from a line or an XY arc, seen from above."""
    (x0, y0), (x1, y1) = curve["start"][:2], curve["end"][:2]
    x, y = point
    ends = min(math.hypot(x - x0, y - y0), math.hypot(x - x1, y - y1))
    if curve["kind"] == "line":
        dx, dy = x1 - x0, y1 - y0
        t = ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy)
        return math.hypot(x - x0 - t * dx, y - y0 - t * dy) if 0 <= t <= 1 else ends
    cx, cy = curve["center"][:2]
    sweep = curve["sweep_rad"]
    turned = math.atan2(y - cy, x - cx) - math.atan2(y0 - cy, x0 - cx)
    if math.copysign(1, sweep) * turned % math.tau <= abs(sweep):
        return abs(math.hypot(x - cx, y - cy) - math.hypot(x0 - cx, y0 - cy))
    return ends


def direction(curve, at_end):
    """The unit direction of travel at a flat move's start or end."""
    if curve["kind"] == "line":
        (x0, y0), (x1, y1) = curve["start"][:2], curve["end"][:2]
        length = math.hypot(x1 - x0, y1 - y0)
        return (x1 - x0) / length, (y1 - y0) / length
    (x, y), (cx, cy) = curve["end" if at_end else "start"][:2], curve["center"][:2]
    side = math.copysign(1 / math.hypot(x - cx, y - cy), curve["sweep_rad"])
    return -side * (y - cy), side * (x - cx)


def corner_deg(before, after):
    """The angle the path turns by where two flat moves meet, in degrees."""
    (ux, uy), (vx, vy) = direction(before, True), direction(after, False)
    return math.degrees(math.atan2(abs(ux * vy - uy * vx), ux * vx + uy * vy))
