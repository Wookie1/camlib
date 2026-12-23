"""The contact-angle measure against cases with a closed-form answer:
python -m unittest discover -s bench -p test_*.py."""

import math
import unittest

import numpy as np

import engagement

R = 5.0
# A 100 x 100 mm box of stock, top at Z10, in 0.5 mm cells.
STOCK = (0.0, 0.0, 0.5, 0.5, 200, 200)
HEIGHTS = np.full(200 * 200 * 2, 10.0)


def line(start, end, kind="cut"):
    return dict(id=0, kind=kind, curve=dict(kind="line", start=list(start), end=list(end)))


def arc(start, centre, sweep, kind="cut", end_z=None):
    radius = math.hypot(start[0] - centre[0], start[1] - centre[1])
    angle = math.atan2(start[1] - centre[1], start[0] - centre[0]) + sweep
    end = [centre[0] + radius * math.cos(angle), centre[1] + radius * math.sin(angle), start[2]]
    if end_z is not None:
        end[2] = end_z
    return dict(
        id=0,
        kind=kind,
        curve=dict(
            kind="arc" if end_z is None else "helix",
            plane="xy",
            start=list(start),
            end=end,
            center=[centre[0], centre[1], start[2]],
            sweep_rad=sweep,
        ),
    )


def angles(motions, index=None):
    """Each measured move's contact angles by its index (or one move's)."""
    by_index = {i: values for i, _, values in engagement.contact_angles(motions, R, STOCK, HEIGHTS)}
    return by_index if index is None else by_index[index]


class ContactAngleTest(unittest.TestCase):
    def test_exact_engagement_band_boundaries(self):
        class AdaptivePocket:
            path_strategy = "engagement_front"
            stepover_mm = 3.0
            max_engagement_deg = 90.0

        op = AdaptivePocket()
        limit = engagement.declared_limit_deg(op, 6.0)
        self.assertEqual((limit - 20, limit - 10), (40.0, 50.0))
        for op.stepover_mm, side in ((2.999999, -1), (3.000001, 1)):
            self.assertGreater(side * (engagement.declared_limit_deg(op, 6.0) - 60), 0)
        op.stepover_mm = 5.5
        op.max_engagement_deg = 47.5
        self.assertEqual(engagement.declared_limit_deg(op, 6.0), 47.5)

    def test_a_slot_and_side_passes_read_their_textbook_angles(self):
        # A full slot is 180 degrees; a pass w beside it, acos(1 - w/r).
        motions = [line((20, 20, 5), (80, 20, 5))]
        y = 20.0
        for width in (0.5, 1.0, 3.0, 5.0):
            motions.append(line((80, y, 5), (80, y + width, 5), "link"))
            motions.append(line((80, y + width, 5), (20, y + width, 5)))
            motions.append(line((20, y + width, 5), (80, y + width, 5), "link"))
            y += width
        by_index = angles(motions)
        self.assertTrue((by_index[0] == 180).all())
        for k, width in enumerate((0.5, 1.0, 3.0, 5.0)):
            exact = math.degrees(math.acos(1 - width / R))
            measured = by_index[2 + 3 * k]
            # Away from the ends (the first cutter radius leaves the slot's
            # round end), every step reads the angle to one sample.
            body = measured[len(measured) // 4 : -len(measured) // 8]
            self.assertLessEqual(np.abs(body - exact).max(), engagement.SAMPLE_DEG, (width, exact, body))
            # A return along the pass just cut touches nothing at all: the
            # rim runs tangent to both walls, which a grid cannot decide.
            self.assertTrue((by_index[3 + 3 * k] == 0).all())

    def test_a_curved_front_reads_its_exact_angle(self):
        # A circular slot of radius 10 about (50, 50), then one lap w further
        # out: the rim meets the uncut stock outside radius 10 + r, an arc of
        # acos(((10 + r)^2 - (10 + w)^2 - r^2) / (2 (10 + w) r)) on its
        # leading half. More than the straight pass of the same width: the
        # front wraps around the cutter.
        for sweep in (math.tau, -math.tau):
            for width in (1.0, 3.0):
                outer = 10 + width
                motions = [
                    arc((60, 50, 5), (50, 50), sweep),
                    line((60, 50, 5), (50 + outer, 50, 5), "link"),
                    arc((50 + outer, 50, 5), (50, 50), sweep),
                ]
                exact = math.degrees(math.acos(((10 + R) ** 2 - outer**2 - R**2) / (2 * outer * R)))
                self.assertGreater(exact, math.degrees(math.acos(1 - width / R)))
                by_index = angles(motions)
                measured = by_index[2]
                body = measured[len(measured) // 4 : -len(measured) // 4]
                self.assertLessEqual(np.abs(body - exact).max(), engagement.SAMPLE_DEG, (width, exact))
                self.assertTrue((by_index[0][: len(by_index[0]) // 2] == 180).all())

    def test_depth_decides_what_an_earlier_move_cleared(self):
        # A slot cut at Z7 leaves the stock below it: a pass along the same
        # line at Z5 is a full slot again, and one at Z7 or above cuts nothing.
        first = line((20, 50, 7), (80, 50, 7))
        for z, expected in ((5, 180), (7, 0), (8, 0)):
            motions = [first, line((80, 50, 7), (80, 50, z), "plunge"), line((80, 50, z), (20, 50, z))]
            self.assertTrue((angles(motions, 2) == expected).all(), z)
        # A helix clears only where its tip is at or below the level.
        motions = [
            arc((60, 50, 10), (50, 50), math.tau, "lead", end_z=5),
            arc((60, 50, 5), (50, 50), math.tau),
        ]
        measured = angles(motions, 1)
        self.assertTrue((measured[: len(measured) // 2] == 180).all())
        # Above the stock, or beside it, there is nothing to touch.
        self.assertTrue((angles([line((20, 50, 10), (80, 50, 10))], 0) == 0).all())
        self.assertTrue((angles([line((-20, -20, 5), (-20, 120, 5))], 0) == 0).all())

    def test_the_summary_bands_add_up(self):
        motions = [
            line((20, 20, 5), (80, 20, 5)),
            line((80, 20, 5), (80, 23, 5), "link"),
            line((80, 23, 5), (20, 23, 5)),
            line((20, 23, 5), (80, 23, 5), "link"),
        ]
        limit = math.degrees(math.acos(1 - 3 / R))
        record = engagement.summary(motions, R, STOCK, HEIGHTS, limit)
        self.assertAlmostEqual(record["cut_mm"], 120)
        self.assertAlmostEqual(record["link_mm"], 63)
        shares = [record[k] for k in ("over_share", "within_10_share", "under_10_20_share", "under_20_share")]
        self.assertAlmostEqual(sum(shares) + record["none_share"], 1, places=3)
        # The slot is over the limit; the side pass sits on it.
        self.assertAlmostEqual(record["over_share"], 0.5, delta=0.05)
        self.assertGreater(record["within_10_share"], 0.4)
        # The 3 mm step sideways cuts; the return touches nothing.
        self.assertAlmostEqual(record["link_none_share"], 60 / 63, places=3)
        self.assertEqual(engagement.summary(motions, R, STOCK, HEIGHTS)["mean_deg"], record["mean_deg"])


class CornerTest(unittest.TestCase):
    """The turns between feed moves, against shapes with known ones."""

    def turns(self, motions):
        return [(i, kind, round(turn, 9)) for i, kind, turn in engagement.corners(motions)]

    def test_lines_and_arcs_read_the_angle_they_turn_by(self):
        r3 = math.sqrt(3)
        motions = [
            line((0, 0, 5), (10, 0, 5)),
            # A quarter circle that sets off along the line: tangent.
            arc((10, 0, 5), (10, 4), math.pi / 2, "link"),
            # From +Y to +X: a right angle; then by 60 degrees to the left, and straight back.
            line((14, 4, 5), (20, 4, 5), "link"),
            line((20, 4, 5), (21, 4 + r3, 5)),
            line((21, 4 + r3, 5), (20, 4, 5)),
        ]
        motions[1]["curve"]["end"] = [14, 4, 5]
        self.assertEqual(
            self.turns(motions), [(1, "cut>link", 0), (2, "link>link", 90), (3, "link>cut", 60), (4, "cut>cut", 180)]
        )
        # A clockwise arc arrives the other way round.
        turned = [arc((0, 0, 5), (0, -4), -math.pi / 2), line((4, -4, 5), (4, -9, 5))]
        turned[0]["curve"]["end"] = [4, -4, 5]
        self.assertEqual(self.turns(turned), [(1, "cut>cut", 0)])

    def test_only_feed_moves_that_meet_at_one_height_count(self):
        motions = [
            line((0, 0, 9), (0, 0, 5), "plunge"),
            line((0, 0, 5), (5, 0, 5)),
            line((5, 0, 5), (5, 0, 9), "retract"),
            line((5, 0, 9), (0, 5, 9), "rapid"),
            line((0, 5, 5), (5, 5, 5)),
            line((6, 5, 5), (6, 9, 5)),
        ]
        self.assertEqual(self.turns(motions), [])

    def test_the_record_counts_them_by_kind_and_by_how_far_they_turn(self):
        def toward(at, degrees, kind="cut"):
            a = math.radians(degrees)
            return line((*at, 5), (at[0] + 9 * math.cos(a), at[1] + 9 * math.sin(a), 5), kind)

        # Turns of 3, 12, 50, 80 and 170 degrees, the last two onto and off a link.
        motions, heading = [toward((20, 20), 0)], 0
        for turn, kind in ((3, "cut"), (12, "cut"), (50, "cut"), (80, "link"), (170, "cut")):
            heading += turn
            motions.append(toward(motions[-1]["curve"]["end"][:2], heading, kind))
        record = engagement.summary(motions, R, STOCK, HEIGHTS)
        self.assertEqual(record["corners_over_5"], 4)
        none = {"5-20": 0, "20-60": 0, "60-100": 0, "over 100": 0}
        self.assertEqual(
            record["corners_by_kind"],
            {
                "cut>cut": {**none, "5-20": 1, "20-60": 1},
                "cut>link": {**none, "60-100": 1},
                "link>cut": {**none, "over 100": 1},
            },
        )


class PublishedRecordTest(unittest.TestCase):
    """The record in results, the report and the comparison."""

    RECORD = dict(
        cut_mm=540.0,
        mean_deg=49.2,
        max_deg=75.0,
        none_share=0.03,
        limit_deg=75.5,
        over_share=0.0,
        within_10_share=0.3,
        under_10_20_share=0.3,
        under_20_share=0.37,
        link_mm=464.0,
        link_none_share=0.95,
        entry_feed_mm=16.0,
        entry_feed_mean_deg=103.9,
    )

    def results(self):
        import copy
        import json
        from pathlib import Path

        old = json.loads((Path(__file__).parent / "fixtures" / "report-sample.json").read_text(encoding="utf-8"))
        new = copy.deepcopy(old)
        operation = next(w for w in new["workloads"] if w["name"] == "adaptive-pocket")["operations"]["adaptive"]
        operation.update(link_mm=464.0, engagement=dict(self.RECORD))
        new["engagement_method"] = dict(sample_deg=0.5, over_deg=1.0, step_per_radius=0.1)
        return old, new

    def test_the_report_shows_engagement_only_for_results_that_record_it(self):
        import report

        old, new = self.results()
        for w in old["workloads"]:
            for o in w["operations"].values():
                o.pop("engagement", None)
                o.pop("link_mm", None)
        self.assertNotIn("## Engagement of adaptive clearing", report.render(old))
        text = report.render(new)
        self.assertIn("## Engagement of adaptive clearing", text)
        self.assertIn(
            "| 75.5 | 540 | 49.2 | 75.0 | 0.0% | 30.0% | 30.0% | 37.0% | 3.0% | 464 (95.0%) | 16 (103.9) |", text
        )
        self.assertIn("sampled every 0.5°", text)
        # A record from before corners were counted shows none; one with them, their number and the sharp ones.
        self.assertIn(" – | – |\n", text)
        operation = next(w for w in new["workloads"] if w["name"] == "adaptive-pocket")["operations"]["adaptive"]
        kinds = {
            "cut>link": {"5-20": 1, "20-60": 0, "60-100": 4, "over 100": 2},
            "cut>cut": {"5-20": 3, "20-60": 0, "60-100": 0, "over 100": 0},
        }
        operation["engagement"].update(corners_over_5=10, corners_by_kind=kinds)
        self.assertIn("| 10 (6) |", report.render(new))

    def test_the_comparison_skips_fields_a_result_lacks_and_lists_engagement_without_failing(self):
        import copy

        import compare

        old, new = self.results()
        for w in old["workloads"]:
            for o in w["operations"].values():
                o.pop("engagement", None)
                o.pop("link_mm", None)
        # A baseline from before these fields: nothing to compare them with.
        self.assertEqual(compare.toolpath_changes(old, new), [])
        self.assertEqual(compare.engagement_changes(old, new), [])
        # Once recorded, link length is toolpath data; engagement is listed apart.
        other = copy.deepcopy(new)
        operation = next(w for w in other["workloads"] if w["name"] == "adaptive-pocket")["operations"]["adaptive"]
        operation["link_mm"] = 470.0
        operation["engagement"]["mean_deg"] = 49.3
        self.assertEqual(
            compare.toolpath_changes(new, other), [("adaptive-pocket", "adaptive", "link_mm", 464.0, 470.0)]
        )
        self.assertEqual(
            compare.engagement_changes(new, other), [("adaptive-pocket", "adaptive", "mean_deg", 49.2, 49.3)]
        )
        self.assertEqual(compare.toolpath_changes(new, new), [])


class ClearingHeldTest(unittest.TestCase):
    """#26, #211: a pocket's clearing holds the engagement it declares, and
    every cutting move cuts: from the streamed moves alone."""

    def test_wall_moves_are_told_from_the_region(self):
        # A 20 x 10 pocket with a rounded end (a half circle about (20, 5)),
        # cutter radius 2: the wall pass runs 2 mm inside it.
        region = dict(
            components=[dict(outer=dict(vertices=[(0, 0, 0), (20, 0, 1), (20, 10, 0), (0, 10, 0)]), holes=[])]
        )
        motions = [
            line((2, 5, 5), (10, 5, 5)),
            line((10, 5, 5), (10.5, 2.5, 5), "link"),
            arc((10.5, 2.5, 5), (11, 2.5, 5), math.pi / 2),
            line((11, 2, 5), (20, 2, 5)),
            arc((20, 2, 5), (20, 5, 5), math.pi, "lead"),
            line((20, 8, 5), (2, 8, 5)),
            line((2, 7.8, 5), (2.2, 2.2, 5)),
        ]
        self.assertEqual(engagement.wall_moves(motions, region, 2.0), {2, 3, 4, 5})

    def test_pockets_run_at_their_declared_engagement(self):
        from run import _engagement, _run_once
        from workloads import BY_NAME

        for name, operation in (("adaptive-pocket", "adaptive"), ("adaptive-pocket-rect-3p0", "pocket")):
            with self.subTest(workload=name):
                records, _ = _engagement(_run_once(BY_NAME[name]))
                record = records[operation]
                self.assertEqual(record["over_share"], 0)
                self.assertGreaterEqual(record["clearing_held_share"], 0.9, record)
                self.assertEqual(record["empty_cuts"], 0, record)
                self.assertGreater(record["clearing_mm"], 0.6 * record["cut_mm"], record)


class TrochoidalSlotOverRoughTest(unittest.TestCase):
    """#34: over stock a rough already cut, the slot measures longer advances
    against the stock; this measure, independent of the planner and of the
    engine's engagement module, checks they keep the declared limit."""

    def worst_controlled(self, limit_deg=None):
        """The slot's measured steps and the worst contact angle of its
        controlled moves, with its max_engagement_deg set to limit_deg."""
        from dataclasses import replace

        from camlib.simulation import OperationUpdate, Simulation

        from workloads import BY_NAME

        config = BY_NAME["trochoidal-slot-over-rough"].build()
        if limit_deg is not None:
            config["operations"] = tuple(
                replace(op, max_engagement_deg=limit_deg) if op.id == "slot" else op for op in config["operations"]
            )
        slot = next(op for op in config["operations"] if op.id == "slot")
        motions, reports = [], {}
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    reports[update.operation] = update.report
                else:
                    motions.append(update.motion)
        spec = config["stock"]
        cell = spec.cell_size_mm
        nx = round((spec.max_mm[0] - spec.min_mm[0]) / cell)
        ny = round((spec.max_mm[1] - spec.min_mm[1]) / cell)
        heights = np.tile([spec.min_mm[2], spec.max_mm[2]], nx * ny)
        # The rough's moves come first in the stream, so each slot move is
        # measured against everything cut before it, the rough included.
        result = engagement.contact_angles(
            motions, slot.tool.cutter.diameter_mm / 2, (spec.min_mm[0], spec.min_mm[1], cell, cell, nx, ny), heights
        )
        angle = {i: float(a.max()) for i, _, a in result if len(a)}
        # Controlled: a link, and the orbit moves after it. A depth pass's
        # entry and first (seed) orbit are outside the limit by design.
        worst, controlled = 0.0, False
        for i, m in enumerate(motions):
            if m["operation"] != "slot":
                continue
            kind = m["kind"]
            controlled = kind == "link" or (controlled and kind in ("cut", "air"))
            if controlled and i in angle:
                worst = max(worst, angle[i])
        return reports["slot"].get("measured_steps", 0), worst, slot.max_engagement_deg

    def test_controlled_moves_stay_within_the_declared_limit(self):
        steps, worst, limit = self.worst_controlled()
        self.assertGreater(steps, 0)
        self.assertGreater(worst, 0)
        self.assertLessEqual(worst, limit + engagement.OVER_DEG)

    def test_a_tight_limit_still_holds(self):
        # At 45 deg the longest advance the wall coverage allows would exceed
        # the limit, so an advance taken without measuring it fails here.
        steps, worst, limit = self.worst_controlled(45.0)
        self.assertGreater(steps, 0)
        self.assertLessEqual(worst, limit + engagement.OVER_DEG)


if __name__ == "__main__":
    unittest.main()
