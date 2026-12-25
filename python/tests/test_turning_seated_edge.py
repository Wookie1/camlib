"""An insert that its holder's seat tilts (#753): its own raised cutting edge is not taken for body in the stock.

`Judge` decides, with nothing of camlib's, whether a body rubs. The work turns so that what is above the cutting face
comes down through it. A speck of the work beside a point of the insert's body is followed back in time, turn by turn:
it is gone if it ever passed through the face where the seat holds it, and stands otherwise."""

import collections
import math
import random
import unittest

import camlib
import numpy as np
from test_turning import job, tool
from test_turning_rub import move, simulation

UP = np.array([0.0, 0.0, 1.0])


def iso(id, included, approach, edge, nose, seat, *, clearance=0, thickness=4.76, **holder):
    holder = {**dict(width_mm=20, length_mm=100, offset_mm=0), **holder}
    insert = camlib.TurningInsert.iso(
        included_angle_deg=included, approach_angle_deg=approach, edge_length_mm=edge, nose_radius_mm=nose
    )
    return tool(
        id,
        insert,
        nose_radius_mm=nose,
        seat=camlib.TurningSeat(*seat),
        insert_thickness_mm=thickness,
        insert_clearance_deg=clearance,
        **holder,
    )


class Judge:
    """The insert in the frame (x from the axis, z along it, y up), its nose centre at 0. ``side``: 1 outside, -1 in a
    bore (the drawing mirrored in x)."""

    def __init__(self, included, approach, edge, nose, seat, clearance, thickness, side, radius):
        self.nose, self.thickness, self.side, self.radius = nose, thickness, side, radius
        self.taper = math.tan(math.radians(clearance))
        a = math.radians(approach - 90)
        b = a + math.radians(included)
        self.width = edge * math.sin(math.radians(included))
        self.long = edge
        self.sides = (
            (np.array([math.sin(a), -math.cos(a)]), np.array([math.cos(a), math.sin(a)])),
            (np.array([-math.sin(b), math.cos(b)]), np.array([math.cos(b), math.sin(b)])),
        )
        # Rake about the major edge (negative: the face rises behind it), then the inclination (negative: the edge
        # rises away from the nose).
        rake, inclination = seat
        lean = math.radians(inclination)
        normal_rake = math.atan(math.tan(math.radians(rake)) * math.cos(lean))
        e = np.array([*self.sides[0][1], 0.0])
        q = np.array([-e[1], e[0], 0.0])
        behind = math.cos(normal_rake) * q - math.sin(normal_rake) * UP
        above = math.sin(normal_rake) * q + math.cos(normal_rake) * UP

        def inclined(v):
            along = math.cos(lean) * e - math.sin(lean) * UP
            return (v @ q) * q + (v @ e) * along + (v @ UP) * (math.sin(lean) * e + math.cos(lean) * UP)

        self.seat = np.array([inclined(e), inclined(behind), inclined(above)]).T @ np.array([e, q, UP])
        self.back = np.linalg.inv(self.seat[:2, :2])
        self.slope = self.seat[2, :2] @ self.back

    def on_face(self, p, slack=1e-3):
        (n1, _), (n2, _) = self.sides
        a, b = p @ n1, p @ n2
        least = self.nose - self.width - slack
        inside = (a <= self.nose + slack) & (b <= self.nose + slack) & (a >= least) & (b >= least)
        det = n1[0] * n2[1] - n1[1] * n2[0]
        first = (p[..., 0] * n2[1] - p[..., 1] * n2[0]) / det
        second = (n1[0] * p[..., 1] - n1[1] * p[..., 0]) / det
        round_nose = (first > 0) & (second > 0) & (np.hypot(p[..., 0], p[..., 1]) > self.nose + slack)
        return inside & ~round_nose

    def body(self, inset):
        """Points everywhere ``inset`` inside the body's sides."""
        (n1, d1), (n2, d2) = self.sides
        a = math.atan2(n2[1], n2[0])
        turn = (math.atan2(n1[1], n1[0]) - a) % math.tau
        rim = [(np.array([math.cos(t), math.sin(t)]) * self.nose, t) for t in a + turn * np.linspace(0, 1, 41)]
        rim = [(p, p / self.nose) for p, _ in rim]
        steps = np.concatenate([np.linspace(0.02, 1, 12), np.linspace(1.2, self.long - 3 * self.nose - 0.5, 22)])
        rim += [(self.nose * n + s * d, n) for n, d in ((n1, d1), (n2, d2)) for s in steps]
        deep = [inset, 0.02 + inset, 0.1, 0.4, 1.2, 2.2, self.thickness - inset]
        points = []
        for h in deep:
            off = inset + h * self.taper
            left = self.nose - off
            level = [p - n * off for p, n in rim]
            if left <= 0:
                # A taper past the nose's radius: the two sides meet in a corner there.
                level.append(np.linalg.solve(np.array([n1, n2]), [left, left]))
            points += [[*p, -h] for p in level if max(p @ n1, p @ n2) <= left + 1e-9]
        return np.array(points) @ self.seat.T

    def rubs(self, legs, last, feed, inset):
        """Whether the body, ``inset`` in from its sides, is in stock on any of the ``last`` legs."""
        time = np.concatenate([[0.0], np.cumsum([math.dist(p, q) / feed for p, q in legs])])
        stops = np.array([legs[0][0], *(q for _, q in legs)])

        def place(t):
            return [np.interp(np.clip(t, 0, None), time, stops[:, k]) for k in (0, 1)]

        start, end = time[len(legs) - last], time[-1]
        when = np.unique(
            np.concatenate([np.linspace(start, end, 20), start + np.linspace(0, min(1.2, end - start), 10)])
        )
        body = self.body(inset)
        cx, cz = place(when)
        x, z = cx[:, None] + self.side * body[:, 0], cz[:, None] + body[:, 1]
        y = np.broadcast_to(body[:, 2], x.shape)
        r, angle = np.hypot(x, y), np.arctan2(y, x)
        t = np.broadcast_to(when[:, None], x.shape)
        stands = (r < self.radius - 2e-3 if self.side == 1 else r > self.radius + 2e-3) & (z < -2e-3)
        for turns in range(int(end) + 2):
            if not stands.any():
                return False
            back = np.full(x.shape, math.tau * turns)
            for _ in range(20):
                px, pz = place(t - back / math.tau)
                a = angle + back - math.tau * turns
                u, v = self.side * (r * np.cos(a) - px), z - pz
                miss = self.slope[0] * u + self.slope[1] * v - r * np.sin(a)
                back = back + miss / np.maximum(r * np.cos(a), 0.3 * r)
            px, pz = place(t - back / math.tau)
            a = angle + back - math.tau * turns
            met = np.stack([self.side * (r * np.cos(a) - px), z - pz], -1) @ self.back.T
            stands &= ~((t - back / math.tau >= -1e-9) & (back >= -1e-9) & self.on_face(met))
        return bool(stands.any())


def arc(a, b, bulge):
    """An arc from a to b, (r, z), that stands ``bulge`` off its chord: points along it, and the move's curve."""
    half = math.dist(a, b) / 2
    radius = (half**2 + bulge**2) / (2 * abs(bulge))
    d = [(q - p) / (2 * half) for p, q in zip(a, b, strict=True)]
    off = math.copysign(radius - abs(bulge), bulge)
    c = ((a[0] + b[0]) / 2 + d[1] * off, (a[1] + b[1]) / 2 - d[0] * off)
    first = math.atan2(a[1] - c[1], a[0] - c[0])
    sweep = (math.atan2(b[1] - c[1], b[0] - c[0]) - first + math.pi) % math.tau - math.pi
    points = [
        (c[0] + radius * math.cos(first + sweep * k / 16), c[1] + radius * math.sin(first + sweep * k / 16))
        for k in range(17)
    ]
    curve = dict(start=[a[0], 0, a[1]], end=[b[0], 0, b[1]], center=[c[0], 0, c[1]])
    return points, dict(kind="arc", plane="xz", sweep_rad=-sweep, **curve)


class SeatedEdgeTest(unittest.TestCase):
    # Up a wall the finish ends against, and down into a groove.
    WALL = ((0, 0, 0), (12, 0, 0), (12, -20, 0), (15, -20, 0), (15, -45, 0), (0, -45, 0))
    GROOVE = ((0, 0, 0), (15, 0, 0), (15, -20, 0), (12, -20, 0), (12, -34, 0), (15, -34, 0), (15, -49, 0))

    def finish(self, profile, included, approach, seat, clearance=0):
        rough = iso("rough", 80, 95, 12.9, 0.8, (-6, -6))
        fine = iso("fine", included, approach, 16, 0.8, seat, clearance=clearance)
        return job(
            stock=camlib.TurnStockSpec(-60, 2, 20),
            profile=profile,
            tools=(camlib.TurnToolSetting(rough, 1, 1), camlib.TurnToolSetting(fine, 2, 2)),
            operations=(
                camlib.TurnFace("face", "rough", 0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("turn", "rough", depth_of_cut_mm=2, allowance_mm=0.3, feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "fine", feed_mm_rev=0.1, rpm=1200),
            ),
        ).plan()

    def test_negative_inserts_finish_in_their_makers_seats(self):
        # PVJN, PVLN, PDJN and PCLN holders' rake and inclination, from their makers' catalogues.
        # The last two are no maker's: below its trailing edge the body stands out past it by up to 0.08 mm, over what
        # the nose has cut (`Judge` finds both clear on their planned paths).
        for included, approach, seat in (
            (35, 93, (-5.31, -13.28)),
            (35, 95, (-6, -9)),
            (55, 93, (-6, -7)),
            (80, 95, (-6, -6)),
            (35, 93, (-6, -6)),
            (35, 93, (-5.31, -2)),
        ):
            for name, profile in (("wall", self.WALL), ("groove", self.GROOVE)):
                with self.subTest(included=included, seat=seat, profile=name):
                    done = self.finish(profile, included, approach, seat)
                    self.assertEqual([r["id"] for r in done.reports], ["face", "turn", "finish"])

    def test_a_body_below_its_nose_or_ahead_of_its_edge_still_rubs(self):
        # With no clearance of its own: tilted nose up it stands below its nose, tilted forward ahead of its edge.
        refused = "finish: the insert('s body .* would rub the stock| would cut .* into the part)"
        for seat in ((-6, 6), (5, -6), (-5.31, 2)):
            with self.subTest(seat=seat), self.assertRaisesRegex(Exception, refused):
                self.finish(self.WALL, 35, 93, seat)

    def test_random_inserts_and_seats_are_judged_as_the_turning_work_has_it(self):
        rnd, said = random.Random(7), collections.Counter()
        for case in range(26):
            side = 1 if case % 2 else -1
            included, approach = rnd.choice(((35, 93), (55, 93), (55, 107), (80, 95), (60, 91)))
            seat = (rnd.choice((0, -3, -5.31, -6, -6, -8, 5, 10)), rnd.choice((0, -3, -6, -6, -9, -13.28, 4)))
            nose, clearance = rnd.choice((0.4, 0.8)), rnd.choice((0, 0, 0, 5, 7, 11))
            feed = rnd.choice((0.05, 0.1, 0.25))
            edge, thickness = (12, 4.76) if side == 1 else (7, 2.38)
            holder = {} if side == 1 else dict(width_mm=6, length_mm=80, offset_mm=1, side="inner")
            cutter = iso(
                "fine", included, approach, edge, nose, seat, clearance=clearance, thickness=thickness, **holder
            )
            work = dict(
                profile=((0, 0, 0), (5, 0, 0), (5, -40, 0)),
                operations=(camlib.TurnFinish("finish", "fine", feed_mm_rev=feed, rpm=1000),),
            )
            if side == -1:
                work = dict(
                    stock=camlib.TurnStockSpec(-60, 0, 40, bore_radius_mm=14),
                    profile=((0, 0, 0), (38, 0, 0), (38, -40, 0)),
                    bore=((32, 0, 0), (32, -39, 0)),
                    operations=(camlib.TurnBoreFinish("finish", "fine", -38, feed_mm_rev=feed, rpm=1000),),
                    initial_position_mm=(10, 20),
                )
            radius = 20 if side == 1 else 14
            judge = Judge(included, approach, edge, nose, seat, clearance, thickness, side, radius)
            at, clear = (radius + side * (nose - rnd.uniform(0.3, 2)), 2.0), 30 if side == 1 else 10
            # The ridges the feed leaves under the nose are not in camlib's stock (`rub.rs`, Limits).
            inset = 0.005 + feed**2 / (8 * nose)
            legs = []
            with simulation(tools=(camlib.TurnToolSetting(cutter, 1, 1),), **work) as sim:
                list(sim.motions([move(1, "finish", "fine", "rapid", ((clear, 20), (clear, 2)))]))
                list(sim.motions([move(2, "finish", "fine", "rapid", ((clear, 2), at))]))
                for step in range(5):
                    kind = "along" if step == 0 else rnd.choice(("along", "climb", "down", "up", "arc", "arc"))
                    trail = 180 - approach - included
                    low, high = dict(along=(0, 0), climb=(-90, -90), down=(3, max(4, trail + 1)), up=(-80, -5)).get(
                        kind, (-60, max(4, trail + 1))
                    )
                    angle = math.radians(rnd.uniform(low, high))
                    far = rnd.uniform(2.5, 6) if step == 0 else rnd.uniform(0.5, 2.5)
                    to = (at[0] - side * far * math.sin(angle), at[1] - far * math.cos(angle))
                    if not 9 < to[0] < 29 or to[1] < -36:
                        break
                    points, curve = [at, to], (at, to)
                    if kind == "arc":
                        points, curve = arc(at, to, rnd.choice((-1, 1)) * rnd.uniform(0.02, 0.25) * far)
                    legs += list(zip(points, points[1:], strict=False))
                    try:
                        list(sim.motions([move(3 + step, "finish", "fine", "cut", curve)]))
                    except Exception as refused:
                        if "body below its cutting face would rub" in str(refused):
                            true = judge.rubs(legs, len(points) - 1, feed, inset)
                            said["refused, rubs" if true else "refused, clear"] += 1
                        break
                    with self.subTest(case=case, step=step, kind=kind, seat=seat, legs=legs[-1]):
                        self.assertFalse(judge.rubs(legs, len(points) - 1, feed, inset))
                    said["planned", side, kind == "arc"] += 1
                    at = to
        # Each kind was seen, and most of what is refused does rub by more than that.
        self.assertGreater(min(said["planned", s, a] for s in (1, -1) for a in (True, False)), 3, said)
        self.assertGreater(said["refused, rubs"], 3, said)
        self.assertGreater(said["refused, rubs"], said["refused, clear"], said)


if __name__ == "__main__":
    unittest.main()
