"""Pattern passes too short to ramp on are entered along their lead-in line
(#586), as Waterline's runs too short to reverse a ramp on are (#392)."""

import math
import unittest

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

import camlib
from camlib.simulation import OperationUpdate, Simulation


def ridge():
    """An 80 x 60 x 10 base with a ridge along Y: 40 degree flanks from X20
    to X60, the whole 60 mm long."""
    h = 20 * math.tan(math.radians(40))
    ridge = cq.Workplane("XZ").polyline([(20, 10), (40, 10 + h), (60, 10)]).close().extrude(-60)
    return cq.Workplane("XY").box(80, 60, 10, centered=False).union(ridge).val()


def ramp_legs(plunges, angle_deg):
    """Every ramp (a chain of travelling plunges) never deeper than the angle
    allows after the distance it has travelled, and the lengths of the legs
    of every ramp that turns back: from the motions alone, not the plan.

    A ramp's moves are kept at or above the part's contact (z = max(planar
    ramp, contact)), so one move down the part's own slope may be steeper
    than the angle; what the angle bounds is the depth reached: from the
    ramp's top, no more than tan(angle) x the distance travelled so far."""
    legs, leg, last = [], [], None
    top, travelled = None, 0.0
    for motion in plunges + [None]:
        start, end = (motion["curve"]["start"], motion["curve"]["end"]) if motion else (None, None)
        run = math.dist(start[:2], end[:2]) if motion else 0
        if run <= 1e-9:
            legs += leg if len(leg) > 1 else []
            leg, last = [], None
            top, travelled = None, 0.0
            continue
        if last is None or last[1] != start:
            top, travelled = start[2], 0.0
        travelled += run
        assert top - end[2] <= math.tan(math.radians(angle_deg)) * travelled + 1e-9, (motion, top, travelled)
        direction = ((end[0] - start[0]) / run, (end[1] - start[1]) / run)
        if last is not None and last[1] == start and last[0][0] * direction[0] + last[0][1] * direction[1] >= -0.5:
            leg[-1] += run
        elif last is not None and last[1] == start:
            leg.append(run)
        else:
            legs += leg if len(leg) > 1 else []
            leg = [run]
        last = (direction, end)
    return legs


@unittest.skipIf(cq is None, "needs CadQuery")
class PatternRampEntryTest(unittest.TestCase):
    def test_a_geodesic_pass_too_short_to_reverse_a_ramp_on_is_ramped_into_along_its_lead_in(self):
        # #586: a 4 mm-step rough leaves terraces on the ridge's flanks, and
        # Geodesic from the boundary has a pass piece 0.22 mm long at the
        # foot of a flank near the part's end, under 2.1 mm of that stock. A
        # 3 degree ramp along it would have to turn back on a span shorter
        # than min_length_mm, and the whole operation was refused ("the path
        # there is 0.2202 mm long, shorter than ... min_length_mm"). It is
        # now ramped into along its lead-in line, and the job is released.
        from camlib.cadquery import export_surface_mesh
        from camlib.tools import BallEndMill, EndMill, HolderSection, ToolAssembly

        part = ridge()
        em10 = ToolAssembly(
            "em10",
            EndMill("em10", diameter=10, flute_length=30, overall_length=75, shank_diameter=10, center_cutting=True),
            45,
            90,
            (HolderSection(45, 90, 17.5, 17.5),),
        )
        ball = ToolAssembly(
            "ball6",
            BallEndMill("ball6", diameter=6, flute_length=24, overall_length=80, shank_diameter=6),
            50,
            90,
            (HolderSection(50, 90, 17.5, 17.5),),
        )
        rough = camlib.Roughing(
            "rough",
            em10,
            export_surface_mesh(part, max_error_mm=0.05),
            top_z_mm=27,
            floor_z_mm=10,
            stepdown_mm=4.0,
            clearance_z_mm=37,
            clearing=camlib.OffsetClearing(4.0),
            radial_allowance_mm=0.3,
            bottom_allowance_mm=0.2,
            feed_mm_min=840,
            plunge_mm_min=300,
            spindle_rpm=7000,
            coolant="flood",
            tool_number=1,
            length_register=1,
        )
        minimum = 1
        geo = camlib.Geodesic(
            "geo",
            ball,
            export_surface_mesh(part, max_error_mm=0.005),
            floor_z_mm=10,
            stepover_mm=0.8,
            clearance_z_mm=37,
            seed="boundary",
            entry=camlib.RampEntry(angle_deg=3, min_length_mm=minimum),
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=7500,
            coolant="flood",
            tool_number=2,
            length_register=2,
        )
        reports, plunges = {}, []
        with Simulation(
            stock=camlib.StockSpec((0, 0, 0), (80, 60, 27), 0.5),
            tools=(em10, ball),
            operations=(rough, geo),
            revision="586",
            initial_position_mm=(0, 0, 37),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate) and update.stage == "end":
                    reports[update.operation] = update.report
                motion = getattr(update, "motion", None)
                if motion is not None and motion["operation"] == "geo":
                    plunges.append(motion if motion["kind"] == "plunge" else None)
            self.assertTrue(sim.state.finished)
        report = reports["geo"]
        self.assertGreater(report["lead_in_ramps"], 0)
        self.assertGreaterEqual(report["ramped_entries"], report["lead_in_ramps"])
        # Independently of the plan: every ramp move keeps the 3 degree
        # angle, and every ramp that turns back does so only after
        # travelling at least min_length_mm.
        legs = ramp_legs(plunges, 3)
        self.assertTrue(all(leg >= minimum - 1e-6 for leg in legs), legs)


if __name__ == "__main__":
    unittest.main()
