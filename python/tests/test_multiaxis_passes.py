"""Five-axis finishing along flow lines and between guide curves, and with the tool's axis through a curve (#6), run to
the stock they leave.

The part is a dome of radius 40 and the cutter a 6 mm ball, so where the tool must be is known without the planner:
every ball centre is 43 mm from the sphere's centre, and the contact is on the line between the two."""

import bisect
import importlib.util
import math
import unittest

import camlib
from camlib.simulation import Update
from support import multiaxis_parts as parts

BALL = 3.0
SLACK = 0.005 + parts.DOME_ERROR  # The operation's path error and the mesh's own.
C = (0.0, 0.0, parts.CENTRE)


def run(job):
    """The moves of the job's one setup and the stock it leaves."""
    motions = []
    with job.regenerate(None) as r:
        for u in r:
            if isinstance(u.update, Update):
                motions.append(u.update.motion)
        return motions, r.states["top"]


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b))


def unit(v):
    n = math.hypot(*v)
    return tuple(x / n for x in v)


def tool_axis(motion, end):
    """The tool's axis at an end of a move: it turns from ``start`` by an angle about a fixed direction."""
    a, n, turn = (motion["axis"][k] for k in ("start", "about", "angle_rad"))
    if end == "start":
        return tuple(a)
    c, s = math.cos(turn), math.sin(turn)
    across = (n[1] * a[2] - n[2] * a[1], n[2] * a[0] - n[0] * a[2], n[0] * a[1] - n[1] * a[0])
    along = sum(x * y for x, y in zip(a, n))
    return tuple(c * x + s * y + (1 - c) * along * z for x, y, z in zip(a, across, n))


def centre(motion, end):
    return tuple(t + BALL * a for t, a in zip(motion["curve"][end], tool_axis(motion, end)))


def contact(at):
    """Where on the sphere a ball centred ``at`` touches it."""
    return tuple(c + parts.SPHERE * d for c, d in zip(C, unit(minus(at, C))))


def passes(motions):
    """The contact points of each unbroken run of cutting moves."""
    out, last = [], None
    for m in motions:
        if m["kind"] != "cut":
            last = None
            continue
        a, b = (contact(centre(m, e)) for e in ("start", "end"))
        if last is None or math.dist(last, a) > 1e-6:
            out.append([a])
        out[-1].append(b)
        last = b
    return out


def crossings(rows, x):
    """The y of every place where a pass crosses the plane at ``x``."""
    found = []
    for points in rows:
        for a, b in zip(points, points[1:]):
            if (a[0] < x) != (b[0] < x):
                found.append(a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]))
    return sorted(found)


def arc(a, b, x):
    """The way along the sphere from y = ``a`` to y = ``b`` in the plane at ``x``."""
    r = math.sqrt(parts.SPHERE**2 - x * x)
    return r * (math.asin(b / r) - math.asin(a / r))


def left_over(motions, points):
    """The most any of the points of the sphere stands above what the balls sweep, over closely spaced centres."""
    centres = []
    for m in motions:
        if m["kind"] == "cut":
            a, b = centre(m, "start"), centre(m, "end")
            n = max(1, math.ceil(math.dist(a, b) / 0.05))
            centres += [tuple(p + (q - p) * i / n for p, q in zip(a, b)) for i in range(n + 1)]
    centres.sort()
    keys = [c[0] for c in centres]
    worst = 0.0
    for p in points:
        n = unit(minus(p, C))
        least = math.inf
        for c in centres[bisect.bisect(keys, p[0] - 3.5) : bisect.bisect(keys, p[0] + 3.5)]:
            d = minus(c, p)
            along = sum(u * v for u, v in zip(d, n))
            across = sum(u * u for u in d) - along * along
            if across < BALL * BALL:
                # Up the normal, the ball's underside.
                least = min(least, along - math.sqrt(BALL * BALL - across))
        worst = max(worst, least)
    return worst


def on_dome(x, y):
    return (x, y, parts.dome_z(x, y))


class PassesOnADome(unittest.TestCase):
    def check_sphere(self, motions):
        cuts = [m for m in motions if m["kind"] in ("cut", "link")]
        self.assertGreater(len(cuts), 100)
        for m in cuts:
            for end in ("start", "end"):
                self.assertAlmostEqual(math.dist(centre(m, end), C), parts.SPHERE + BALL, delta=SLACK)

    def check_lead(self, motions, degrees):
        # Away from the rim the tool leans this much from the sphere's own normal.
        seen = 0
        for m in motions:
            if m["kind"] != "cut":
                continue
            at = centre(m, "start")
            if max(abs(at[0]), abs(at[1])) < 6:
                cosine = sum(a * n for a, n in zip(m["axis"]["start"], unit(minus(at, C))))
                self.assertAlmostEqual(math.degrees(math.acos(min(1, cosine))), degrees, delta=0.5)
                seen += 1
        self.assertGreater(seen, 50)

    def test_passes_between_two_guide_curves_fan_out_evenly(self):
        # From one edge to a line across the dome: 9 mm apart at one end and 18 at the other.
        low = [on_dome(x, -9.0) for x in parts.DOME_GRID]
        high = [on_dome(x, (x + 9) / 2) for x in parts.DOME_GRID[::2]]
        motions, state = run(parts.dome_job(passes=camlib.MorphPasses(low, high)))
        self.check_sphere(motions)
        self.check_lead(motions, 15)
        rows = passes(motions)
        counts = set()
        for x in (-6.0, 0.0, 6.0):
            ys = crossings(rows, x)
            gaps = [arc(a, b, x) for a, b in zip(ys, ys[1:])]
            # (The first and last pass are the guides.)
            self.assertAlmostEqual(ys[0], -9, delta=0.02)
            self.assertAlmostEqual(ys[-1], (x + 9) / 2, delta=0.02)
            self.assertLessEqual(max(gaps), 0.8 * 1.01)
            even = arc(ys[0], ys[-1], x) / len(gaps)
            for gap in gaps:
                # Either end is read to 0.02 mm: a facet's normal is up to its half width over R off the sphere's.
                self.assertAlmostEqual(gap, even, delta=0.04)
            counts.add(len(ys))
        self.assertEqual(len(counts), 1, "every pass goes from side to side")
        # Between the guides the ridges are those of passes 0.8 mm apart; past the second, nothing was cut.
        ridge = 0.8**2 / 8 * (1 / BALL + 1 / parts.SPHERE)
        points = [
            on_dome(-8 + 0.37 * i, y)
            for i in range(44)
            for y in (-8.7 + 0.29 * k for k in range(60))
            if y < (-8 + 0.37 * i + 9) / 2 - 0.1
        ]
        self.assertGreater(len(points), 1000)
        self.assertLessEqual(left_over(motions, points), ridge + SLACK + 0.001)
        report = state.compare_solid(parts.dome_solid(), 0.375)
        self.assertEqual(report["gouge"]["assessment"], "within_tolerance", report["gouge"])
        self.assertEqual(report["residual"]["assessment"], "definite_excess", report["residual"])

    def test_given_flow_lines_are_cut_one_by_one_in_their_order(self):
        # Every second line of the mesh, from the far side to the near one, each a pass of its own.
        wanted = [parts.DOME_GRID[j] for j in range(36, -1, -2)]
        curves = [[on_dome(x, y) for x in parts.DOME_GRID] for y in wanted]
        motions, state = run(parts.dome_job(passes=camlib.FlowPasses(curves), stepover_mm=None, link_within_mm=None))
        self.check_sphere(motions)
        self.check_lead(motions, 15)
        rows = passes(motions)
        self.assertEqual(len(rows), len(wanted))
        for points, y in zip(rows, wanted):
            for p in points:
                # The contact is read as if on the sphere; the normal of a facet is up to its half width over R off.
                self.assertAlmostEqual(p[1], y, delta=0.02)
            xs = sorted((points[0][0], points[-1][0]))
            self.assertAlmostEqual(xs[0], -9, delta=0.05)
            self.assertAlmostEqual(xs[1], 9, delta=0.05)
        report = state.compare_solid(parts.dome_solid(), 0.375)
        self.assertEqual(report["gouge"]["assessment"], "within_tolerance", report["gouge"])
        self.assertEqual(report["residual"]["assessment"], "within_tolerance", report["residual"])

    @unittest.skipIf(importlib.util.find_spec("cadquery") is None, "needs CadQuery")
    def test_a_cad_faces_own_lines_are_cut(self):
        import cadquery as cq

        # A cylinder of radius 40 along X, cut to 18 by 18 mm, and the same surface as facets of 0.5 mm.
        bar = cq.Workplane(cq.Solid.makeCylinder(parts.SPHERE, 18, cq.Vector(-9, 0, parts.CENTRE), cq.Vector(1, 0, 0)))
        face = bar.intersect(cq.Workplane("XY").box(18, 18, 40, centered=(True, True, False))).faces("%CYLINDER").val()

        def height(x, y):
            return math.sqrt(parts.SPHERE**2 - y * y) + parts.CENTRE

        mesh = camlib.SurfaceMesh(parts.height_field(height, parts.DOME_GRID, parts.DOME_GRID), parts.DOME_ERROR)
        for along in ("u", "v"):
            with self.subTest(along):
                curves = camlib.flow_curves(face, stepover_mm=0.8, along=along)
                self.assertGreaterEqual(len(curves), 23)
                job = parts.dome_job(passes=camlib.FlowPasses(curves), stepover_mm=None)
                operation = job.setups[0].operations[0].operation
                object.__setattr__(operation, "surface", mesh)
                motions, _ = run(job)
                self.assertEqual(len(passes(motions)) >= len(curves), True)
                for m in motions:
                    if m["kind"] == "cut":
                        for end in ("start", "end"):
                            _, y, z = centre(m, end)
                            self.assertAlmostEqual(math.hypot(y, z - parts.CENTRE), parts.SPHERE + BALL, delta=SLACK)

    def test_the_tools_axis_runs_through_a_curve(self):
        # A bent line under the dome, which the tip points at, and one over it, which the spindle leans toward.
        under = [(-12.0, -4.0, -12.0), (0.0, 0.0, -10.0), (12.0, -4.0, -12.0)]
        over = [(-12.0, 3.0, 70.0), (12.0, -3.0, 75.0)]

        def nearest(points, p):
            best = None
            for a, b in zip(points, points[1:]):
                d = minus(b, a)
                t = sum(x * y for x, y in zip(minus(p, a), d)) / sum(x * x for x in d)
                q = tuple(x + min(1, max(0, t)) * y for x, y in zip(a, d))
                if best is None or math.dist(p, q) < math.dist(p, best):
                    best = q
            return best

        for points, lean in ((under, "away"), (over, "toward")):
            with self.subTest(lean):
                motions, state = run(parts.dome_job(axis=camlib.CurveAxis(points, lean=lean)))
                self.check_sphere(motions)
                seen, tilts = 0, []
                for m in motions:
                    if m["kind"] != "cut":
                        continue
                    p = contact(centre(m, "start"))
                    q = nearest(points, p)
                    wanted = unit(minus(q, p) if lean == "toward" else minus(p, q))
                    cosine = sum(a * w for a, w in zip(m["axis"]["start"], wanted))
                    self.assertLess(math.degrees(math.acos(min(1, cosine))), 0.3)
                    tilts.append(math.degrees(math.acos(min(1, m["axis"]["start"][2]))))
                    seen += 1
                self.assertGreater(seen, 100)
                self.assertGreater(max(tilts) - min(tilts), 5, "the axis follows the curve over the part")
                report = state.compare_solid(parts.dome_solid(), 0.375)
                self.assertEqual(report["gouge"]["assessment"], "within_tolerance", report["gouge"])
                self.assertEqual(report["residual"]["assessment"], "within_tolerance", report["residual"])


if __name__ == "__main__":
    unittest.main()
