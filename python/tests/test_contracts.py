import json
import math
import unittest

import camlib
from camlib import Engine
from camlib.tools import (
    EndMill,
    BallEndMill,
    BullEndMill,
    BarrelMill,
    TaperedBallEndMill,
    Drill,
    ChamferMill,
    ToolAssembly,
    HolderSection,
)
from camlib.motion import Program, Line, Arc, Helix, Motion, ToolChange, Spindle, WorkOffset, Coolant


def assembly(cutter):
    return ToolAssembly("t1", cutter, 22, 70, (HolderSection(22, 70, 10, 20),))


class ContractsTest(unittest.TestCase):
    def test_python_tool_families_are_prepared_by_native_geometry(self):
        dims = dict(diameter=6, flute_length=18, overall_length=50, shank_diameter=6, center_cutting=True)
        tools = [
            EndMill("flat", **dims),
            BallEndMill("ball", **dims),
            BullEndMill("bull", corner_radius=1, **dims),
            Drill("drill", point_angle=90, **dims),
            ChamferMill("chamfer", tip_diameter=1, angle=90, **dims),
        ]
        with Engine() as engine:
            for cutter, tip_radius in zip(tools, [3, 0, 2, 0, 0.5]):
                t = assembly(cutter)
                response = engine.inspect_tool(t, [0, 18, 21, 22, 70, 71])
                self.assertEqual(response["tool"], json.loads(json.dumps(t.to_dict())))
                self.assertAlmostEqual(response["profile"][0]["radius_mm"], tip_radius)
                self.assertTrue(response["profile"][1]["cutting"])
                self.assertFalse(response["profile"][2]["cutting"])
                self.assertEqual(response["profile"][3]["radius_mm"], 10)
                self.assertIsNone(response["profile"][-1])
            invalid = assembly(
                EndMill("bad", diameter=-1, flute_length=18, overall_length=50, shank_diameter=-1, center_cutting=True)
            )
            with self.assertRaisesRegex(ValueError, "diameter_mm"):
                engine.inspect_tool(invalid, [0])

    def test_nothing_is_assumed_of_a_tool(self):
        """What nobody said is asked for, not made up: a shank wider than the cutter meets the work, a mill that does not cut at
        its centre must not be plunged, and a torch is checked as the body it is."""
        dims = dict(diameter=6, flute_length=18, overall_length=50)
        with self.assertRaisesRegex(TypeError, "'em': state its shank_diameter and center_cutting"):
            EndMill("em", **dims)
        with self.assertRaisesRegex(TypeError, "state its center_cutting;"):
            EndMill("em", shank_diameter=6, **dims)
        with self.assertRaisesRegex(TypeError, "state its shank_diameter;"):
            BallEndMill("ball", **dims)
        self.assertTrue(BallEndMill("ball", shank_diameter=6, **dims).center_cutting)
        for make, unsaid in (
            (lambda: Drill("d", shank_diameter=6, **dims), "point_angle"),
            (lambda: ChamferMill("c", shank_diameter=6, center_cutting=False, **dims), "'angle' and 'tip_diameter'"),
            (
                lambda: camlib.Torch("t", kerf_width=1.5),
                "'nozzle_diameter', 'nozzle_length', 'body_diameter', and 'body_length'",
            ),
            (
                lambda: camlib.LaserHead("l", kerf_width=0.2, nozzle_diameter=3, nozzle_length=15, body_diameter=25),
                "body_length",
            ),
        ):
            with self.assertRaisesRegex(TypeError, unsaid):
                make()

    def test_barrel_and_tapered_ball_profiles_from_catalogue_numbers(self):
        # Arc centres 51 - 1 = 50 apart. Tangential: the ball tip is on the axis, so they are 51 - 3 = 48 apart in
        # radius and 14 in height; the widest circle is 1 + 14 up. The arcs meet at 48/50 and 14/50 round the ball:
        # radius 0.96, height 0.72.
        tangential = BarrelMill(
            "tangential",
            diameter=6,
            flank_radius=51,
            corner_radius=1,
            flute_length=15,
            overall_length=50,
            shank_diameter=6,
            center_cutting=True,
        )
        self.assertAlmostEqual(dict(tangential.shape)["widest_height_mm"], 15)
        # The same arcs 2 mm out, and 3 mm of flute above the widest circle.
        general = BarrelMill(
            "general",
            diameter=10,
            flank_radius=51,
            corner_radius=1,
            widest_height=15,
            flute_length=18,
            overall_length=50,
            shank_diameter=10,
            center_cutting=True,
        )
        # Tangent 3/4 a side off a ball of radius 2: from (1.6, 0.8) up 7.2 and out 5.4 to the 8 mm of flute.
        taper = math.degrees(math.atan(0.75))
        tapered = TaperedBallEndMill(
            "tapered",
            ball_diameter=4,
            taper_angle=taper,
            flute_length=8,
            overall_length=50,
            shank_diameter=14,
            center_cutting=True,
        )
        self.assertAlmostEqual(tapered.diameter_mm, 14)
        # A 10 mm shank ends the taper 3.4 out, 0.8 + 3.4 / 0.75 up.
        shank = TaperedBallEndMill(
            "shank",
            ball_diameter=4,
            taper_angle=taper,
            flute_length=8,
            overall_length=50,
            shank_diameter=10,
            center_cutting=True,
        )
        self.assertEqual(shank.diameter_mm, 10)
        narrowed = math.sqrt(51**2 - 3**2) - 46
        with Engine() as engine:
            for cutter, heights, radii in (
                (tangential, [0, 0.72, 15], [0, 0.96, 3]),
                (general, [0, 0.72, 15, 18], [2, 2.96, 5, narrowed]),
                (tapered, [0, 0.8, 4, 8], [0, 1.6, 4, 7]),
                (shank, [0.8, 0.8 + 3.4 / 0.75, 8], [1.6, 5, 5]),
            ):
                t = assembly(cutter)
                response = engine.inspect_tool(t, heights)
                self.assertEqual(response["tool"], json.loads(json.dumps(t.to_dict())))
                self.assertEqual(ToolAssembly.from_dict(response["tool"]), t)
                for got, radius in zip(response["profile"], radii, strict=True):
                    self.assertAlmostEqual(got["radius_mm"], radius, places=7)
                    self.assertTrue(got["cutting"])
            wide = TaperedBallEndMill(
                "wide",
                ball_diameter=4,
                taper_angle=3,
                diameter=10,
                flute_length=8,
                overall_length=50,
                shank_diameter=10,
                center_cutting=True,
            )
            with self.assertRaisesRegex(ValueError, "the taper only reaches"):
                engine.inspect_tool(assembly(wide), [0])
        with self.assertRaisesRegex(ValueError, "give widest_height"):
            BarrelMill(
                "no",
                diameter=6,
                flank_radius=51,
                corner_radius=4,
                flute_length=15,
                overall_length=50,
                shank_diameter=6,
                center_cutting=True,
            )
        with self.assertRaisesRegex(ValueError, "taper_angle"):
            TaperedBallEndMill("no", ball_diameter=4, taper_angle=0, flute_length=8, overall_length=50)

    def test_line_arc_helix_program_native_round_trip(self):
        tool = assembly(
            EndMill("em6", diameter=6, flute_length=18, overall_length=50, shank_diameter=6, center_cutting=True)
        )
        p = Program(
            "job",
            "revision-1",
            (tool,),
            (1, 0, 5),
            (
                WorkOffset(1),
                ToolChange("t1", 1, 1, (1, 0, 5)),
                Motion(0, "pocket", "t1", Line((1, 0, 5), (1, 0, 0)), kind="rapid"),
                Spindle(12000),
                Coolant("flood"),
                Motion(1, "pocket", "t1", Arc((1, 0, 0), (0, 1, 0), (0, 0, 0), math.pi / 2), 1200),
                Motion(2, "pocket", "t1", Helix((0, 1, 0), (0, 1, -2), (0, 0, 0), math.tau), 300, "plunge"),
                Spindle(0),
                Coolant(),
            ),
        )
        with Engine() as engine:
            response = engine.validate_program(p)
            self.assertEqual(response["program"], json.loads(json.dumps(p.to_dict())))
            self.assertEqual(response["summary"]["motions"], 3)
            self.assertAlmostEqual(response["summary"]["fed_length_mm"], math.pi / 2 + math.hypot(math.tau, 2))
            self.assertEqual(response["summary"]["final_position_mm"], [0, 1, -2])
            constrained = dict(
                id="linear_only",
                planes=[],
                arcs=False,
                helices=False,
                max_sweep_rad=math.tau,
                max_feed_mm_min=5000,
                max_spindle_rpm=24000,
                max_tool_number=99,
                max_length_register=99,
                max_work_offset=9,
                tool_changes=True,
                flood=True,
                mist=False,
            )
            with self.assertRaisesRegex(ValueError, "circular motion unsupported"):
                engine.validate_program(p, constrained)


if __name__ == "__main__":
    unittest.main()
