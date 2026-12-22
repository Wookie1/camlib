"""The declared machine model on a machine with rotary joints (#3): its written form, and the same posted program
checked with the bodies on a joint that stands at zero."""

from dataclasses import replace
import json
import math
import unittest

import camlib
from camlib.machine import Box, MachineBody, RotaryMount
from camlib.posted import PostedRun
from test_machine import model, run_options
from test_post import fixture


def trunnion():
    return camlib.Kinematics(
        (
            camlib.RotaryJoint('A', 'work', (-1, 0, 0), (0, 0, -50), 3000, travel_deg=(-30, 120)),
            camlib.RotaryJoint('C', 'work', (0, 0, -1), (0, 0, 0), 6000, wraps=True),
        )
    )


class RotaryMachineTest(unittest.TestCase):
    def test_a_model_without_rotary_joints_is_written_as_it_was(self):
        plain = model(*fixture())
        written = plain.to_dict()
        self.assertNotIn('kinematics', written)
        self.assertNotIn('initial_rotary_rad', written)
        self.assertNotIn('initial_rotary_deg', written)
        self.assertEqual(written['bodies'][0]['mount'], 'head')
        # Every key the model had before, in the order it had them.
        self.assertEqual(
            list(written),
            [
                'version',
                'units',
                'id',
                'revision',
                'process',
                'axes',
                'work_offset',
                'work_to_machine',
                'work_error_min_mm',
                'work_error_max_mm',
                'initial_axes_mm',
                'initial_tool',
                'rapid_mode',
                'controller_reference',
                'tools',
                'bodies',
                'absent_components',
                'allowed_contacts',
                'tool_change_routes',
                'program_end_route_mm',
                'options',
            ],
        )

    def test_rotary_joints_and_what_rides_on_them_are_written(self):
        platter = MachineBody('platter', 'auxiliary', RotaryMount('C'), (Box((-9, -9, -30), (9, 9, -20)),), {})
        cradle = MachineBody('cradle', 'auxiliary', RotaryMount('A'), (Box((-20, -9, -50), (20, 9, -31)),), {})
        plain = model(*fixture())
        rotary = replace(
            plain,
            bodies=(*plain.bodies, platter, cradle),
            kinematics=trunnion(),
            initial_rotary_deg=(90, -45),
        )
        written = json.loads(json.dumps(rotary.to_dict()))
        self.assertEqual(
            [b['mount'] for b in written['bodies']], ['head', {'rotary': {'joint': 1}}, {'rotary': {'joint': 0}}]
        )
        self.assertEqual(written['kinematics'], json.loads(json.dumps(trunnion().to_dict())))
        self.assertEqual(written['initial_rotary_rad'], [math.pi / 2, -math.pi / 4])
        with self.assertRaisesRegex(ValueError, "cradle is mounted on rotary joint 'B'.*declare A, C"):
            replace(rotary, bodies=(*plain.bodies, replace(cradle, mount=RotaryMount('B'))))
        with self.assertRaisesRegex(ValueError, "platter is mounted on rotary joint 'C'.*declare none"):
            replace(plain, bodies=(*plain.bodies, platter))
        with self.assertRaisesRegex(ValueError, 'needs 2 angles'):
            replace(rotary, initial_rotary_deg=(90,))

    def test_a_posted_program_is_checked_with_bodies_on_the_joints(self):
        # The program feeds the head from X5 to X10 at Z 3 above the gauge length: a clamp at X7..8 beside the head is
        # hit whether it is fixed, on the work, or on either joint, all of them standing at zero.
        p, m = fixture()
        options = run_options(p, m)
        declared = options['machine'].crash_model

        def check(mount, y):
            clamp = MachineBody('clamp', 'fixture', mount, (Box((7, y - 2, 66), (8, y + 2, 70)),), {})
            crash = replace(declared, bodies=(*declared.bodies, clamp), kinematics=trunnion())
            with PostedRun(p, **dict(options, machine=replace(m, crash_model=crash))) as run:
                return run.check_machine()

        for mount in ('fixed', 'workpiece', RotaryMount('A'), RotaryMount('C')):
            with self.subTest(mount=mount):
                report = check(mount, 0)
                self.assertEqual(report['status'], 'violation', report)
                hit = next(f for f in report['findings'] if set(f['bodies']) == {'head', 'clamp'})
                self.assertEqual(hit['motion_id'], 1)
                # The head's side, 1 mm out, meets X7 after 1 of 5 mm.
                self.assertAlmostEqual(hit['fraction'], 0.2, delta=0.03)
                self.assertIn('A 0.000°, C 0.000°', hit['detail'])
                report = check(mount, 20)
                self.assertEqual(report['status'], 'clear', report)
                self.assertTrue(report['complete'])
                self.assertEqual(report['algorithm'], 'declared-machine-rotary-v1')


if __name__ == '__main__':
    unittest.main()
