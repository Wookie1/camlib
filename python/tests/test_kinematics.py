"""Rotary kinematics from Python (#2): the engine's joints against this module's own forward arithmetic, and that
arithmetic against poses worked by hand."""

import json
import math
import unittest

import camlib
from camlib.motion import AxisJoints, AxisTurn, Line, Motion, WorkFrame, axis_law
from camlib.postprocessor import _typed


def trunnion(**change):
    values = dict(
        joints=(
            camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, -50), 3000, travel_deg=(-30, 120)),
            camlib.RotaryJoint("C", "work", (0, 0, -1), (0, 0, 0), 6000, wraps=True),
        )
    )
    return camlib.Kinematics(**{**values, **change})


class KinematicsTest(unittest.TestCase):
    def test_a_hand_worked_pose(self):
        # A = 90 turns the table by the right hand about -X: seen from the part the tool is turned by 90 about +X,
        # from +Z to -Y. The tip, 50 above the A axis on the machine, is then 50 along -Y from it in the part.
        tip, axis = trunnion().pose((0, 0, 100), (90, 0), 100)
        for got, want in zip((*tip, *axis), (0, -50, -50, 0, -1, 0)):
            self.assertAlmostEqual(got, want, places=12)
        # C = 30 more: the part turned back by 30 about its Z.
        tip, _ = trunnion().pose((0, 0, 100), (90, 30), 100)
        for got, want in zip(tip, (25, -50 * math.cos(math.radians(30)), -50)):
            self.assertAlmostEqual(got, want, places=12)

    def test_the_engines_joints_put_the_tool_where_asked(self):
        s, c = math.sin(0.4), math.cos(0.4)
        place = WorkFrame((12, -30, 8), (c, s, 0), (-s, c, 0), (0, 0, 1))
        machines = {
            "trunnion": trunnion(part_to_machine=place),
            "table and head": camlib.Kinematics(
                (
                    camlib.RotaryJoint("C", "work", (0, 0, -1), (5, 6, 0), 6000, wraps=True),
                    camlib.RotaryJoint("B", "head", (0, 1, 0), (0, 0, 240), 3000, travel_deg=(-110, 110)),
                ),
                gauge_mm=(3, 1, 400),
                part_to_machine=place,
            ),
            "nutating head": camlib.Kinematics(
                (
                    camlib.RotaryJoint("C", "head", (0, 0, 1), (0, 0, 0), 6000, wraps=True),
                    camlib.RotaryJoint(
                        "B", "head", (0, math.sqrt(0.5), math.sqrt(0.5)), (0, 0, 250), 3000, travel_deg=(-180, 180)
                    ),
                ),
                gauge_mm=(0, 0, 380),
                part_to_machine=place,
            ),
        }
        for name, machine in machines.items():
            for tilt in (0, 1e-6, 5, 40, 88):
                for round_z in (0, 77, 200, 301):
                    with self.subTest(machine=name, tilt=tilt, round_z=round_z):
                        t, r = math.radians(tilt), math.radians(round_z)
                        axis = (math.sin(t) * math.cos(r), math.sin(t) * math.sin(r), math.cos(t))
                        for found in machine.reach(axis, (0, 10)[: len(machine.joints)]):
                            q = machine.linear((40, -15, 22), found.rotary_deg, 95)
                            tip, along = machine.pose(q, found.rotary_deg, 95)
                            self.assertLess(math.dist(tip, (40, -15, 22)), 1e-9)
                            self.assertLess(math.dist(along, axis), 3e-9)

    def test_the_preferred_sign_and_a_tilt_outside_travel(self):
        axis = (0, -math.sin(math.radians(20)), math.cos(math.radians(20)))
        for sign in "+-":
            first = trunnion(prefer=("A", sign)).reach(axis)[0]
            self.assertAlmostEqual(first.rotary_deg[0], 20 if sign == "+" else -20, places=9)
        up = trunnion().reach((0, 0, 1), (0, 33))[0]
        self.assertEqual((up.rotary_deg[1], up.free), (33, (False, True)))
        with self.assertRaisesRegex(ValueError, "A would be at .*outside its travel -30.000° to 120.000°"):
            trunnion().reach((0, math.sin(math.radians(130)), math.cos(math.radians(130))))

    def test_declarations_that_cannot_be_right(self):
        a = camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 3000, travel_deg=(-30, 120))
        for joints, change, says in (
            ((a, camlib.RotaryJoint("B", "work", (1, 0, 0), (0, 0, 0), 3000, wraps=True)), {}, "parallel"),
            ((camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 3000),), {}, "needs travel limits"),
            ((camlib.RotaryJoint("A", "table", (-1, 0, 0), (0, 0, 0), 3000, wraps=True),), {}, "work"),
            ((a,), dict(prefer=("C", "+")), "not one of its rotary joints"),
            ((a,), dict(prefer=("A", "up")), "prefer is"),
        ):
            with self.subTest(says):
                with self.assertRaisesRegex(ValueError, says):
                    camlib.Kinematics(joints, **change)

    def test_a_motions_axis_is_written_only_when_it_turns_and_read_back(self):
        plain = Motion(1, "op", "t", Line((0, 0, 0), (1, 0, 0)), 100.0)
        self.assertEqual(list(plain.to_dict()["motion"]), ["id", "operation", "tool", "curve", "feed_mm_min", "kind"])
        for axis in (
            AxisTurn((0, 0, 1), (0, 1, 0), 0.25),
            AxisJoints((0.1, 0.2), (0.3, 0.4), True),
            AxisJoints((0.1, 0.0), (0.3, 0.0), False),
        ):
            moved = Motion(1, "op", "t", Line((0, 0, 0), (1, 0, 0)), 100.0, "cut", axis)
            again = _typed(json.loads(json.dumps(moved.to_dict())))
            self.assertEqual((again.axis, again), (axis, moved))
        self.assertIsNone(axis_law({"law": "fixed"}))


if __name__ == "__main__":
    unittest.main()
