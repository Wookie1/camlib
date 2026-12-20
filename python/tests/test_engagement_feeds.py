"""Feed advice uses committed native stock, declared load limits and proved air."""

from dataclasses import replace
import math
import unittest

from camlib import engagement_feed_bands
from camlib.cutting import EngagementFeedBand, EngagementFeedPolicy, schedule_engagement
from camlib.motion import Arc, Line, Motion
from camlib.post import Cancellation, post_program
from camlib.posted import OperationEvents
from camlib.postprocessor import _event_data, _typed
from camlib.simulation import Simulation, StockSpec
from test_post import fixture


STOCK = StockSpec((0, -5, 0), (20, 5, 5), 0.5)
POLICY = EngagementFeedPolicy((EngagementFeedBand(90, 300),), 'refuse')


class EngagementFeedsTest(unittest.TestCase):
    def test_native_load_refusals_explain_bounds_limits_and_how_to_revise(self):
        from camlib.cutting import ToolLoadLimit

        program, _ = fixture()
        tool = program.tools[0]
        ball = replace(tool, cutter=replace(tool.cutter, shape=(('kind', 'ball'),)))
        cut = replace(program.events[4], curve=Line((5, 0, 3), (10, 0, 2)))
        program = replace(program, tools=(ball,), events=(*program.events[:4], cut, *program.events[5:]))
        for axial, radial, axis in ((0.1, 4, 'axial'), (5, 0.1, 'radial')):
            policy = replace(POLICY, tool_limits=(ToolLoadLimit('t1', axial, radial, 300),))
            with self.subTest(axis=axis), self.assertRaises(ValueError) as refused:
                schedule_engagement(program, STOCK, policy=policy)
            message = str(refused.exception)
            self.assertIn("motion 1 (tool 't1')", message)
            self.assertIn(f'{axis} load bound', message)
            self.assertIn('mm exceeds approved maximum 0.1 mm', message)
            self.assertIn('reviewed tool load limits', message)
            self.assertNotIn('Some(', message)
            preserved = schedule_engagement(program, STOCK, policy=replace(policy, unresolved='preserve'))
            self.assertEqual(preserved.program.events, program.events)
            self.assertEqual(preserved.report['observations'][0]['reason'], 'approved_load_limit_missing_or_exceeded')
        other = replace(ball, id='other-tool')
        missing = replace(program, tools=(ball, other))
        policy = replace(POLICY, tool_limits=(ToolLoadLimit('other-tool', 5, 4, 300),))
        with self.assertRaises(ValueError) as refused:
            schedule_engagement(missing, STOCK, policy=policy)
        self.assertIn("tool 't1'", str(refused.exception))
        self.assertIn('approved tool load limits are missing', str(refused.exception))
        self.assertIn('ToolLoadLimit', str(refused.exception))
        self.assertIn('mm/min', str(refused.exception))

    def test_general_shape_load_caps_and_proven_air_increase(self):
        from camlib.cutting import ToolLoadLimit

        program, machine = fixture()
        tool = program.tools[0]
        policy = replace(
            POLICY, tool_limits=(ToolLoadLimit(tool.id, 5, tool.cutter.diameter_mm, 450),), air_feed_mm_min=1200
        )
        cut = program.events[4]
        air = replace(cut, curve=Line((5, 0, 8), (10, 0, 8)), feed_mm_min=600)
        air_prefix = (
            program.events[0],
            replace(program.events[1], position_after_mm=air.curve.start),
            *program.events[2:4],
        )
        air_program = replace(
            program, initial_position_mm=air.curve.start, events=(*air_prefix, air, *program.events[5:])
        )
        machine = replace(machine, tools=(replace(machine.tools[0], position_after_mm=air.curve.start),))
        result = schedule_engagement(air_program, STOCK, policy=policy)
        row = result.report['observations'][0]
        self.assertEqual(row['status'], 'proven_air')
        self.assertEqual(row['requested_feed_mm_min'], 450)  # explicit tool cap still applies
        policy = replace(policy, tool_limits=(replace(policy.tool_limits[0], max_cut_feed_mm_min=2000),))
        result = schedule_engagement(air_program, STOCK, policy=policy)
        self.assertEqual(result.program.events[4].feed_mm_min, 1200)
        self.assertEqual(
            [m.feed_mm_min for c in post_program(result.program, machine=machine) for m in c.motions], [1200]
        )
        near = replace(air, curve=Line((5, 0, 5), (10, 0, 5)))
        result = schedule_engagement(
            replace(
                air_program,
                events=(*air_prefix, replace(near, curve=Line(air.curve.start, near.curve.end)), *program.events[5:]),
            ),
            STOCK,
            policy=policy,
        )
        self.assertFalse(result.report['observations'][0]['outside_original_stock'])
        self.assertLessEqual(result.program.events[4].feed_mm_min, near.feed_mm_min)
        ball = replace(tool, cutter=replace(tool.cutter, shape=(('kind', 'ball'),)))
        sloped = replace(cut, curve=Line((5, 0, 3), (10, 0, 2)))
        result = schedule_engagement(
            replace(program, tools=(ball,), events=(*program.events[:4], sloped, *program.events[5:])),
            STOCK,
            policy=policy,
        )
        row = result.report['observations'][0]
        self.assertEqual(row['status'], 'bounded_load')
        self.assertGreaterEqual(row['axial_upper_mm'], 3)
        self.assertEqual(row['radial_upper_mm'], tool.cutter.diameter_mm)
        exceeded = replace(policy, tool_limits=(replace(policy.tool_limits[0], max_axial_mm=0.1),))
        with self.assertRaisesRegex(ValueError, 'load_limit'):
            schedule_engagement(program, STOCK, policy=exceeded)
        preserved = schedule_engagement(program, STOCK, policy=replace(exceeded, unresolved='preserve'))
        self.assertEqual(preserved.program.events, program.events)
        self.assertEqual(preserved.report['observations'][0]['status'], 'unresolved')

    def test_general_cutter_shapes_and_helix_keep_conservative_load_bounds(self):
        import math
        from camlib.cutting import ToolLoadLimit
        from camlib.motion import Helix

        program, _ = fixture()
        original = program.tools[0]
        policy = replace(POLICY, tool_limits=(ToolLoadLimit(original.id, 5, 4, 500),))
        for shape in (
            (('kind', 'flat'),),
            (('kind', 'ball'),),
            (('kind', 'bull'), ('corner_radius_mm', 1)),
            (('kind', 'drill'), ('point_angle_rad', math.radians(118))),
            (('kind', 'chamfer'), ('included_angle_rad', math.pi / 2), ('tip_diameter_mm', 0.5)),
        ):
            with self.subTest(shape=shape):
                tool = replace(original, cutter=replace(original.cutter, shape=shape))
                cut = replace(program.events[4], curve=Helix((5, 0, 3), (5, 0, 2), (5, 2, 3), math.tau))
                source = replace(program, tools=(tool,), events=(*program.events[:4], cut, *program.events[5:]))
                result = schedule_engagement(source, STOCK, policy=policy)
                row = result.report['observations'][0]
                self.assertEqual(row['status'], 'bounded_load')
                self.assertEqual(row['radial_upper_mm'], 4)
                self.assertGreaterEqual(row['axial_upper_mm'], 3)
                self.assertLessEqual(row['requested_feed_mm_min'], 300)
                self.assertEqual(result.program.events[4].curve, cut.curve)

    def test_declared_load_limits_apply_to_unsynchronized_plunges(self):
        from camlib.cutting import ToolLoadLimit

        program, _ = fixture()
        tool = program.tools[0]
        plunge = replace(program.events[4], curve=Line((5, 0, 3), (5, 0, 2)), kind='plunge')
        source = replace(program, events=(*program.events[:4], plunge, *program.events[5:]))
        limit = ToolLoadLimit(tool.id, 5, tool.cutter.diameter_mm, 150)
        policy = replace(POLICY, tool_limits=(limit,))
        result = schedule_engagement(source, STOCK, policy=policy)
        row = result.report['observations'][0]
        self.assertEqual(row['status'], 'bounded_load')
        self.assertGreaterEqual(row['axial_upper_mm'], 3)
        self.assertEqual(row['radial_upper_mm'], tool.cutter.diameter_mm)
        self.assertFalse(row['outside_original_stock'])
        self.assertEqual(result.program.events[4].feed_mm_min, 150)
        self.assertEqual(result.program.events[4].curve, plunge.curve)
        for invalid in (replace(limit, max_axial_mm=0.1), replace(limit, max_radial_mm=0.1)):
            refused = replace(policy, tool_limits=(invalid,))
            with self.assertRaisesRegex(ValueError, 'load_limit'):
                schedule_engagement(source, STOCK, policy=refused)
            result = schedule_engagement(source, STOCK, policy=replace(refused, unresolved='preserve'))
            self.assertEqual(result.program.events[4], plunge)
            self.assertEqual(result.report['observations'][0]['status'], 'unresolved')
        # The opt-in mode does not change legacy plunge behaviour.
        self.assertEqual(schedule_engagement(source, STOCK, policy=POLICY).program.events[4], plunge)

    def test_air_policy_is_machine_scheduled_then_independently_replayed_before_release(self):
        import os
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from camlib.cutting import ToolLoadLimit
        from camlib.dynamics import MotionPolicy
        from camlib.material import Target
        from camlib.planar import PlanarRegion, Component, Boundary
        from camlib.posted import PostedRun
        from camlib.verification import Scene, MachineLimits, StreamChecks, StockContactOptions, MaterialCheck
        from test_machine import model

        program, machine = fixture()
        program = replace(
            program, events=(*program.events[:4], replace(program.events[4], feed_mm_min=600), *program.events[5:])
        )
        stock = StockSpec((0, -5, 0), (20, 5, 1), 0.5)
        policy = replace(POLICY, air_feed_mm_min=1200, tool_limits=(ToolLoadLimit('t1', 5, 4, 2000),))
        advised = schedule_engagement(program, stock, policy=policy)
        self.assertEqual(advised.program.events[4].feed_mm_min, 1200)
        machine = replace(machine, motion_policy=MotionPolicy(100, 6000), max_feed_mm_min=700, schedule_post_feeds=True)
        machine = replace(machine, crash_model=model(program, machine))
        scheduled = machine.schedule(advised.program)
        self.assertLessEqual(scheduled.program.events[4].feed_mm_min, 700)
        region = PlanarRegion('part', (Component(Boundary.polygon(((-10, -10), (30, -10), (30, 10), (-10, 10)))),))
        checks = StreamChecks(
            Scene('limits', '1', machine=MachineLimits((-100,) * 3, (100,) * 3, 10000)),
            stock_contact=StockContactOptions(),
            material=(MaterialCheck(Target('part', '1', region, 1)),),
        )
        with (
            TemporaryDirectory() as folder,
            PostedRun(
                scheduled.program,
                machine=machine,
                stock=stock,
                verification=checks,
                executable=os.environ.get('CAMLIB_TEST_ENGINE'),
            ) as run,
        ):
            checked = run.check_release()
            self.assertEqual(checked['machine']['status'], 'clear')
            self.assertFalse(checked['unchecked'])
            result = run.export(Path(folder) / 'synthetic-air-test.nc')
            self.assertFalse(result['accepted'])
            import re

            feeds = [
                float(value)
                for value in re.findall(r'\bF([0-9.]+)', (Path(folder) / 'synthetic-air-test.nc').read_text())
            ]
            self.assertTrue(feeds)
            self.assertTrue(all(0 < feed <= 700 for feed in feeds))

    def test_a_side_pass_is_fed_by_its_leading_contact_not_by_the_slot_it_runs_in(self):
        # #23. A 4 mm cutter opens a slot along Y 0, then takes 0.5 mm off its side: the contact that makes the chip
        # is acos(1 - 0.5 / 2) = 41.4 degrees on the leading side. Behind and beside it the cutter is in the slot it
        # and the first pass cut; counted all round, that read as full engagement and the pass was fed as a slot.
        program, _ = fixture()
        slot = program.events[4]
        back = replace(slot, id=2, curve=Line((10, 0, 3), (5, 0, 3)))
        over = replace(slot, id=3, curve=Line((5, 0, 3), (5, 0.5, 3)))
        side = replace(slot, id=4, curve=Line((5, 0.5, 3), (8, 0.5, 3)))
        program = replace(program, events=(*program.events[:5], back, over, side, *program.events[5:]))
        bands = (EngagementFeedBand(30, 900), EngagementFeedBand(60, 600), EngagementFeedBand(90, 300))
        result = schedule_engagement(program, STOCK, policy=EngagementFeedPolicy(bands, 'refuse'))
        first, _, _, second = result.report['observations']
        # The slot itself: half the rim ahead of it in material.
        self.assertGreaterEqual(first['upper_angle_deg'], 90)
        self.assertEqual(first['requested_feed_mm_min'], 300)
        # The side pass: proven under the 60 degree band, never under its true contact.
        exact = math.degrees(math.acos(0.75))
        self.assertEqual(second['status'], 'bounded')
        self.assertGreaterEqual(second['upper_angle_deg'], exact - 1e-6)
        self.assertLess(second['upper_angle_deg'], 60)
        self.assertEqual(second['requested_feed_mm_min'], 900)
        # Finer bands find it closer: under 45 and not under 40.
        fine = tuple(EngagementFeedBand(a, 1200 - 10 * a) for a in range(5, 95, 5))
        closer = schedule_engagement(program, STOCK, policy=EngagementFeedPolicy(fine, 'refuse')).report[
            'observations'
        ][3]
        self.assertGreaterEqual(closer['upper_angle_deg'], exact - 1e-6)
        self.assertLess(closer['upper_angle_deg'], 45)
        self.assertEqual(closer['requested_feed_mm_min'], 1200 - 10 * 40)

    def test_a_long_move_is_fed_in_pieces_by_their_own_contact(self):
        # #23. A move has one feed, set by its largest contact. The side pass of the test above, run on past the
        # slot's end into the solid, is fed as the solid all the way; with split_moves_mm the side pass keeps its
        # own feed. The contact is worked out here from the shapes, not taken from the engine.
        program, machine = fixture()
        slot = program.events[4]
        back = replace(slot, id=2, curve=Line((10, 0, 3), (5, 0, 3)))
        over = replace(slot, id=3, curve=Line((5, 0, 3), (5, 0.5, 3)))
        side = replace(slot, id=4, curve=Line((5, 0.5, 3), (17, 0.5, 3)))
        program = replace(program, events=(*program.events[:5], back, over, side, *program.events[5:]))
        bands = (EngagementFeedBand(30, 900), EngagementFeedBand(60, 600), EngagementFeedBand(90, 300))
        policy = EngagementFeedPolicy(bands, 'refuse')
        whole = schedule_engagement(program, STOCK, policy=policy)
        self.assertEqual(whole.report['observations'][3]['requested_feed_mm_min'], 300)
        self.assertNotIn('motion_sources', whole.report)
        self.assertEqual(len(whole.program.events), len(program.events))
        self.assertNotIn('split_moves_mm', policy.to_dict())

        result = schedule_engagement(program, STOCK, policy=replace(policy, split_moves_mm=1.0))
        motions = [e for e in result.program.events if isinstance(e, Motion)]
        sources = result.report['motion_sources']
        # Numbered afresh, rising, each with the move it came from; the other events are as they were.
        self.assertEqual([m.id for m in motions], list(range(1, len(motions) + 1)))
        self.assertEqual(sorted(sources), [m.id for m in motions])
        self.assertEqual(sorted(set(sources.values())), [1, 2, 3, 4])
        self.assertEqual(
            [e for e in result.program.events if not isinstance(e, Motion)],
            [e for e in program.events if not isinstance(e, Motion)],
        )
        # The path is the same: each move's pieces run end to end on its line, from its start to its end.
        for source in (slot, back, over, side):
            pieces = [m for m in motions if sources[m.id] == source.id]
            self.assertEqual(pieces[0].curve.start, source.curve.start)
            self.assertEqual(pieces[-1].curve.end, source.curve.end)
            for a, b in zip(pieces, pieces[1:]):
                self.assertEqual(a.curve.end, b.curve.start)
                self.assertNotEqual(a.feed_mm_min, b.feed_mm_min)
            self.assertTrue(all(isinstance(m.curve, Line) and m.kind == source.kind for m in pieces))

        def contact_deg(x):
            # The leading half of the rim of the cutter at (x, 0.5): in material above the slot's side (Y over 2)
            # or past the slot's round end (centre (10, 0), radius 2).
            n = 4000
            inside = 0
            for i in range(n):
                angle = (-0.5 + (i + 0.5) / n) * math.pi
                px, py = x + 2 * math.cos(angle), 0.5 + 2 * math.sin(angle)
                inside += py > 2 or (px > 10 and (px - 10) ** 2 + py**2 > 4)
            return inside * 180 / n

        self.assertAlmostEqual(contact_deg(7), math.degrees(math.acos(0.75)), delta=0.1)
        pieces = [m for m in motions if sources[m.id] == 4]
        self.assertGreaterEqual(len(pieces), 2)
        for m in pieces:
            a, b = m.curve.start[0], m.curve.end[0]
            most = max(contact_deg(a + (b - a) * i / 100) for i in range(101))
            allowed = min([1200, *(band.max_feed_mm_min for band in bands if most >= band.at_least_angle_deg)])
            # Never over the cap of the band its true contact is in.
            self.assertLessEqual(m.feed_mm_min, allowed, (a, b, most))
        # And worth it: the side pass keeps the 900 of its band to X 8 at least; the solid at the end takes 300.
        self.assertEqual(pieces[0].feed_mm_min, 900)
        self.assertGreaterEqual(pieces[0].curve.end[0], 8)
        self.assertEqual(pieces[-1].feed_mm_min, 300)
        # The scheduled program posts, and decodes to the same moves and feeds.
        posted = [m for chunk in post_program(result.program, machine=machine) for m in chunk.motions]
        self.assertEqual([(m.curve, m.feed_mm_min) for m in posted], [(m.curve, m.feed_mm_min) for m in motions])
        # The input is untouched, the answer repeats, and a piece length under the tolerance is refused.
        self.assertEqual(len([e for e in program.events if isinstance(e, Motion)]), 4)
        again = schedule_engagement(program, STOCK, policy=replace(policy, split_moves_mm=1.0))
        self.assertEqual(again.program, result.program)
        with self.assertRaisesRegex(ValueError, 'split_moves_mm'):
            schedule_engagement(program, STOCK, policy=replace(policy, split_moves_mm=0.0))

    def test_an_arc_is_fed_in_pieces_of_its_own_circle(self):
        # #23. An arc that leaves the slot for the solid: its pieces are arcs about its centre, their sweeps adding
        # up to its sweep, the free part at the stated feed and the solid at its band's.
        program, machine = fixture()
        slot = program.events[4]
        back = replace(slot, id=2, curve=Line((10, 0, 3), (5, 0, 3)))
        out = replace(slot, id=3, curve=Arc((5, 0, 3), (9, 4, 3), (5, 4, 3), math.pi / 2))
        program = replace(program, events=(*program.events[:5], back, out, *program.events[5:]))
        policy = EngagementFeedPolicy((EngagementFeedBand(90, 300),), 'refuse', split_moves_mm=0.5)
        result = schedule_engagement(program, STOCK, policy=policy)
        sources = result.report['motion_sources']
        pieces = [e for e in result.program.events if isinstance(e, Motion) and sources[e.id] == 3]
        self.assertGreaterEqual(len(pieces), 2)
        self.assertTrue(all(isinstance(m.curve, Arc) and m.curve.center == (5, 4, 3) for m in pieces))
        self.assertAlmostEqual(sum(m.curve.sweep_rad for m in pieces), math.pi / 2, places=12)
        self.assertEqual((pieces[0].curve.start, pieces[-1].curve.end), ((5, 0, 3), (9, 4, 3)))
        for a, b in zip(pieces, pieces[1:]):
            self.assertEqual(a.curve.end, b.curve.start)
        for m in pieces:
            for point in (m.curve.start, m.curve.end):
                self.assertAlmostEqual(math.dist(point[:2], (5, 4)), 4, places=12)
        self.assertEqual(pieces[0].feed_mm_min, 1200)
        self.assertEqual(pieces[-1].feed_mm_min, 300)
        posted = [m for chunk in post_program(result.program, machine=machine) for m in chunk.motions]
        self.assertEqual(len(posted), len([e for e in result.program.events if isinstance(e, Motion)]))

    def test_declared_caps_use_committed_prefix_and_post_actual_new_feeds(self):
        program, machine = fixture()
        cut = program.events[4]
        back = replace(cut, id=2, curve=Line(cut.curve.end, cut.curve.start))
        program = replace(program, events=(*program.events[:5], back, *program.events[5:]))
        before = program.to_dict()
        result = schedule_engagement(program, STOCK, policy=POLICY)
        first, second = result.report['observations']
        self.assertEqual(first['stock_generation'], 0)
        self.assertEqual(second['stock_generation'], 1)
        self.assertEqual(first['status'], 'bounded')
        self.assertGreaterEqual(first['upper_angle_deg'], 90)
        self.assertEqual(first['requested_feed_mm_min'], 300)
        self.assertLessEqual(second['upper_angle_deg'], first['upper_angle_deg'])
        self.assertEqual(program.to_dict(), before)
        self.assertNotEqual(result.program.revision, program.revision)
        self.assertEqual(schedule_engagement(program, STOCK, policy=POLICY).report, result.report)
        motions = [m for chunk in post_program(result.program, machine=machine) for m in chunk.motions]
        self.assertEqual(
            [m.feed_mm_min for m in motions], [r['requested_feed_mm_min'] for r in result.report['observations']]
        )
        self.assertEqual([m.curve for m in motions], [cut.curve, back.curve])
        with self.assertRaisesRegex(ValueError, 'feed'):
            list(post_program(result.program, machine=replace(machine, max_feed_mm_min=200)))

    def test_native_tapping_and_drill_cycles_keep_their_authored_feeds(self):
        from test_tapping import job, tapping

        compiled = job(tapping).compile().setup('top')
        with Simulation(**compiled.simulation_options()) as sim:
            events = tuple(_typed(_event_data(e)) for e in OperationEvents(sim))
        program = replace(compiled.program_header(), events=events)
        result = schedule_engagement(program, compiled.config['stock'], policy=POLICY)
        self.assertEqual(result.program.events, program.events)
        from camlib.cutting import ToolLoadLimit

        limits = tuple(
            ToolLoadLimit(tool.id, tool.cutter.cutting_length_mm, tool.cutter.diameter_mm, 0.001)
            for tool in program.tools
        )
        result = schedule_engagement(program, compiled.config['stock'], policy=replace(POLICY, tool_limits=limits))
        covered = [row for row in result.report['observations'] if row['status'] == 'unchanged_cycle']
        self.assertTrue(covered)
        for row in covered:
            self.assertEqual(result.program.events[row['event_index']], program.events[row['event_index']])
        # Ordinary lead-in plunges are outside the synchronized cycle and
        # correctly obey the explicit cap; the tap/cycle feeds above do not.
        self.assertTrue(any(row['status'] == 'bounded_load' for row in result.report['observations']))

    def test_work_exhaustion_requires_explicit_preserve(self):
        program, _ = fixture()
        policy = replace(
            POLICY, options=dict(tolerance_mm=0.00001, resolution_mm=0.001, max_depth=24, max_nodes=0, max_work=0)
        )
        with self.assertRaisesRegex(ValueError, 'unresolved') as refused:
            schedule_engagement(program, STOCK, policy=policy)
        self.assertIn('max_work=0', str(refused.exception))
        self.assertIn('increase the declared analysis budget', str(refused.exception))
        self.assertNotIn('Some(', str(refused.exception))
        result = schedule_engagement(program, STOCK, policy=replace(policy, unresolved='preserve'))
        self.assertEqual(result.program.events, program.events)
        self.assertEqual(result.report['observations'][0]['status'], 'unresolved')

    def test_lower_authored_feed_is_never_raised_and_premises_change_identity(self):
        program, _ = fixture()
        cut = replace(program.events[4], feed_mm_min=100)
        program = replace(program, events=(*program.events[:4], cut, *program.events[5:]))
        result = schedule_engagement(program, STOCK, policy=POLICY)
        self.assertEqual(result.program.events[4].feed_mm_min, 100)
        changed = schedule_engagement(program, replace(STOCK, max_mm=(21, 5, 5)), policy=POLICY)
        self.assertNotEqual(changed.report['identity'], result.report['identity'])

    def test_unsupported_moves_need_explicit_preserve_and_plunges_stay_authored(self):
        program, _ = fixture()
        cut = program.events[4]
        sloped = replace(cut, curve=Line((5, 0, 3), (10, 0, 2)))
        program = replace(program, events=(*program.events[:4], sloped, *program.events[5:]))
        with self.assertRaisesRegex(ValueError, 'horizontal'):
            schedule_engagement(program, STOCK, policy=POLICY)
        result = schedule_engagement(program, STOCK, policy=replace(POLICY, unresolved='preserve'))
        self.assertEqual(result.program.events[4], sloped)
        self.assertEqual(result.report['observations'][0]['status'], 'unsupported')
        plunge = replace(sloped, curve=Line((5, 0, 3), (5, 0, 2)), kind='plunge')
        result = schedule_engagement(
            replace(program, events=(*program.events[:4], plunge, *program.events[5:])), STOCK, policy=POLICY
        )
        self.assertEqual(result.program.events[4], plunge)

    def test_invalid_policy_and_cancellation_never_return_a_program(self):
        program, _ = fixture()
        for policy in (
            replace(POLICY, unresolved='guess'),
            replace(POLICY, bands=()),
            replace(POLICY, bands=(EngagementFeedBand(90, 100), EngagementFeedBand(180, 200))),
            replace(
                POLICY, options=dict(tolerance_mm=-1, resolution_mm=0.001, max_depth=24, max_nodes=100, max_work=100)
            ),
        ):
            with self.subTest(policy=policy):
                with self.assertRaises(ValueError):
                    schedule_engagement(program, STOCK, policy=policy)
        cancelled = Cancellation()
        cancelled.cancel()
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            schedule_engagement(program, STOCK, policy=POLICY, cancel=cancelled)

    def test_engagement_feed_bands_hold_chip_ratio_without_exceeding_target(self):
        reference_angle = math.degrees(math.acos(0.25))
        target = 600 * math.sin(math.radians(reference_angle))
        bands = engagement_feed_bands(
            reference_feed_mm_min=600,
            reference_angle_deg=reference_angle,
            max_feed_mm_min=3000,
            min_chip_ratio=0.8,
        )
        self.assertIsInstance(bands, tuple)
        self.assertGreaterEqual(len(bands), 2)
        self.assertTrue(all(isinstance(band, EngagementFeedBand) for band in bands))
        self.assertEqual(bands[0], EngagementFeedBand(0.0, 3000.0))
        angles = [band.at_least_angle_deg for band in bands]
        feeds = [band.max_feed_mm_min for band in bands]
        self.assertTrue(all(0 <= angle <= 90 for angle in angles))
        self.assertTrue(all(a < b for a, b in zip(angles, angles[1:])))
        self.assertTrue(all(feed > 0 for feed in feeds))
        self.assertTrue(all(a >= b for a, b in zip(feeds, feeds[1:])))

        # Above the first positive band, peripheral chip thickness stays in [0.8, 1.0] * target.
        start = bands[1].at_least_angle_deg
        steps = round((180.0 - start) / 0.25)
        for index in range(steps + 1):
            angle = start + index * 0.25
            feed = 6000.0  # above max_feed_mm_min; the 0.0-degree band still caps it
            for band in bands:
                if angle >= band.at_least_angle_deg:
                    feed = min(feed, band.max_feed_mm_min)
            chip = feed * math.sin(math.radians(min(angle, 90.0)))
            self.assertGreaterEqual(chip, 0.8 * target - 1e-9, msg=f'angle={angle}')
            self.assertLessEqual(chip, target + 1e-9, msg=f'angle={angle}')

        # Below the first positive band, the 0.0-degree band enforces max_feed_mm_min.
        angle = 0.25
        while angle < start:
            feed = 6000.0
            for band in bands:
                if angle >= band.at_least_angle_deg:
                    feed = min(feed, band.max_feed_mm_min)
            self.assertEqual(feed, 3000.0)
            self.assertLessEqual(feed * math.sin(math.radians(angle)), target + 1e-9, msg=f'angle={angle}')
            angle += 0.25

        # Degenerate sin_min >= 1 and near-90-degree edge cases never return an empty policy.
        self.assertEqual(
            engagement_feed_bands(reference_feed_mm_min=600, reference_angle_deg=90, max_feed_mm_min=600),
            (EngagementFeedBand(0.0, 600.0),),
        )
        near_90 = engagement_feed_bands(reference_feed_mm_min=600, reference_angle_deg=89.99999, max_feed_mm_min=600)
        self.assertEqual(len(near_90), 1)
        self.assertEqual(near_90[0].at_least_angle_deg, 0.0)
        self.assertLessEqual(near_90[0].max_feed_mm_min, 600.0)

        for kwargs in (
            dict(reference_feed_mm_min=600, reference_angle_deg=90, max_feed_mm_min=500),
            dict(reference_feed_mm_min=600, reference_angle_deg=0, max_feed_mm_min=3000),
            dict(reference_feed_mm_min=600, reference_angle_deg=181, max_feed_mm_min=3000),
            dict(reference_feed_mm_min=600, reference_angle_deg=90, max_feed_mm_min=3000, min_chip_ratio=0),
            dict(reference_feed_mm_min=600, reference_angle_deg=90, max_feed_mm_min=3000, min_chip_ratio=1.0),
            dict(reference_feed_mm_min=600, reference_angle_deg=True, max_feed_mm_min=3000),
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                engagement_feed_bands(**kwargs)

        # Regression: authored feed above max_feed_mm_min on a shallow peripheral cut
        # (contact ~8.1 deg, below the first positive band) is still capped at max_feed_mm_min.
        program, _ = fixture()
        slot = replace(program.events[4], id=1, curve=Line((5, 0, 3), (12, 0, 3)), feed_mm_min=6000)
        back = replace(slot, id=2, curve=Line((12, 0, 3), (5, 0, 3)))
        step = replace(slot, id=3, curve=Line((5, 0, 3), (5, 0.02, 3)))
        shallow = replace(slot, id=4, curve=Line((5, 0.02, 3), (10, 0.02, 3)))
        shallow_program = replace(program, events=(*program.events[:4], slot, back, step, shallow, *program.events[5:]))
        result = schedule_engagement(
            shallow_program, STOCK, policy=EngagementFeedPolicy(bands=bands, unresolved='refuse')
        )
        shallow_obs = result.report['observations'][3]
        self.assertEqual(shallow_obs['status'], 'bounded')
        self.assertLess(shallow_obs['upper_angle_deg'], bands[1].at_least_angle_deg)
        self.assertEqual(result.program.events[7].feed_mm_min, 3000.0)

        # Near-90-degree bands are also accepted directly by schedule_engagement.
        near_90_result = schedule_engagement(
            shallow_program, STOCK, policy=EngagementFeedPolicy(bands=near_90, unresolved='refuse')
        )
        self.assertLessEqual(near_90_result.program.events[7].feed_mm_min, 600.0)

    def test_pocket_vertical_walls_have_no_trim_gap_and_schedule_within_target(self):
        from pathlib import Path
        import sys

        import numpy as np

        support_dir = str(Path(__file__).resolve().parent / 'support')
        if support_dir not in sys.path:
            sys.path.insert(0, support_dir)
        import pocket as pocket_support
        from camlib.motion import Program
        from camlib.post import ToolSetting
        from camlib.postprocessor import _typed
        from camlib.simulation import OperationUpdate, Simulation, Update

        config = pocket_support.cadquery_job()
        op = config['operations'][0]
        stock = config['stock']
        events = []
        with Simulation(**config) as sim:
            manifest = sim.state.manifest
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    events.extend(_typed(event) for event in update.events)
                elif isinstance(update, Update):
                    events.append(_typed(dict(kind='motion', motion=update.motion)))
        program = Program(
            id=manifest['run']['id'],
            revision=manifest['run']['revision'],
            tools=config['tools'],
            initial_position_mm=config['initial_position_mm'],
            events=tuple(events),
        )
        # Vertical outer wall links and the vertical boundary cleanup passes
        # share the exact same X coordinate (no 4 * tolerance_mm trim sliver).
        z_first = op.top_z_mm - op.stepdown_mm
        wall_xs = {
            round(event.curve.start[0], 9)
            for event in program.events
            if isinstance(event, Motion)
            and event.kind == 'cut'
            and isinstance(event.curve, Line)
            and abs(event.curve.start[2] - z_first) < 1e-9
            and event.curve.start[0] == event.curve.end[0]
        }
        link_xs = {
            round(event.curve.start[0], 9)
            for event in program.events
            if isinstance(event, Motion)
            and event.kind == 'link'
            and isinstance(event.curve, Line)
            and abs(event.curve.start[2] - z_first) < 1e-9
            and event.curve.start[0] == event.curve.end[0]
        }
        self.assertEqual(len(wall_xs), 2)
        self.assertEqual(wall_xs, link_xs)

        radius = op.tool.cutter.diameter_mm / 2.0
        limit_deg = math.degrees(math.acos(1.0 - op.stepover_mm / radius))
        target_chip = op.feed_mm_min * math.sin(math.radians(limit_deg))
        max_feed = 3000.0
        bands = engagement_feed_bands(
            reference_feed_mm_min=op.feed_mm_min,
            reference_angle_deg=limit_deg,
            max_feed_mm_min=max_feed,
            min_chip_ratio=0.8,
        )
        raised = replace(
            program,
            events=tuple(
                replace(event, feed_mm_min=max_feed) if isinstance(event, Motion) and event.kind == 'cut' else event
                for event in program.events
            ),
        )
        # Strict unresolved='refuse': any unresolved or unsupported cutting move fails immediately.
        scheduled = schedule_engagement(
            raised,
            stock,
            policy=EngagementFeedPolicy(bands=bands, unresolved='refuse', split_moves_mm=1.0),
        )
        self.assertIn('motion_sources', scheduled.report)
        self.assertTrue(any(obs.get('pieces') for obs in scheduled.report['observations']))
        # Explicit unresolved accounting: every cutting observation is bounded; zero unresolved/unsupported.
        observations = scheduled.report['observations']
        self.assertFalse(any(obs['status'] in ('unresolved', 'unsupported') for obs in observations))
        input_motions = {event.id: event for event in raised.events if isinstance(event, Motion)}
        for obs in observations:
            if input_motions[obs['motion_id']].kind == 'cut':
                self.assertEqual(obs['status'], 'bounded')

        # Independent orientation-aware contact-location & chip-thickness oracle over the
        # scheduled moves: at each pose along every horizontal cut, sample the leading rim
        # theta in (-90 deg, +90 deg) from the travel direction and compute max(cos(theta))
        # over rim points still in uncut stock (never cleared by an earlier feed move at <= z).
        feed_motions = [
            event for event in scheduled.program.events if isinstance(event, Motion) and event.kind != 'rapid'
        ]
        samples = 180
        theta = np.radians(-90.0 + (np.arange(samples) + 0.5) * (180.0 / samples))
        cos_theta = np.cos(theta)
        rim_x, rim_y = radius * np.cos(theta), radius * np.sin(theta)
        reach = radius * (1.0 - 1e-7)
        smin, smax = stock.min_mm, stock.max_mm

        # Precompute swept segments for earlier-move subtraction.
        prior_lines = []  # (z0, z1, ax, ay, bx, by)
        prior_arcs = []  # (z0, z1, cx, cy, r, sx, sy, ex, ey, sweep)
        total_cut_mm = 0.0
        in_band_mm = 0.0
        max_chip_ratio = 0.0

        def point_cleared_by_lines(px, py, lines):
            if not lines:
                return np.zeros(len(px), dtype=bool)
            a = np.array([[row[0], row[1]] for row in lines])
            b = np.array([[row[2], row[3]] for row in lines])
            dx, dy = (b - a).T
            l2 = dx * dx + dy * dy
            vx = px[:, None] - a[None, :, 0]
            vy = py[:, None] - a[None, :, 1]
            t = np.clip((vx * dx + vy * dy) / np.where(l2 == 0, 1.0, l2), 0.0, 1.0)
            vx -= t * dx
            vy -= t * dy
            return (vx * vx + vy * vy < reach * reach).any(axis=1)

        def point_cleared_by_arcs(px, py, arcs):
            if not arcs:
                return np.zeros(len(px), dtype=bool)
            cleared = np.zeros(len(px), dtype=bool)
            for cx, cy, ar, sx, sy, ex, ey, sweep in arcs:
                vx, vy = px - cx, py - cy
                sense = 1.0 if sweep >= 0 else -1.0
                after = (sx * vy - sy * vx) * sense >= 0
                before = (vx * ey - vy * ex) * sense >= 0
                inside = (after & before) if abs(sweep) <= math.pi else (after | before)
                near = inside & (np.abs(np.hypot(vx, vy) - ar) < reach)
                for ux, uy in ((sx, sy), (ex, ey)):
                    qx, qy = vx - ar * ux, vy - ar * uy
                    near |= qx * qx + qy * qy < reach * reach
                cleared |= near
            return cleared

        for motion in feed_motions:
            curve = motion.curve
            z0, z1 = curve.start[2], curve.end[2]
            if motion.kind == 'cut' and z0 == z1:
                z = z0
                if isinstance(curve, Line):
                    dx_m = curve.end[0] - curve.start[0]
                    dy_m = curve.end[1] - curve.start[1]
                    length = math.hypot(dx_m, dy_m)
                    steps = max(1, math.ceil(length / 0.25))
                    ts = (np.arange(steps) + 0.5) / steps
                    centres = np.column_stack([curve.start[0] + ts * dx_m, curve.start[1] + ts * dy_m])
                    headings = np.full(steps, math.atan2(dy_m, dx_m))
                else:
                    cx, cy = curve.center[:2]
                    ar = math.hypot(curve.start[0] - cx, curve.start[1] - cy)
                    length = abs(ar * curve.sweep_rad)
                    steps = max(1, math.ceil(length / 0.25))
                    ts = (np.arange(steps) + 0.5) / steps
                    ang0 = math.atan2(curve.start[1] - cy, curve.start[0] - cx)
                    ang = ang0 + ts * curve.sweep_rad
                    centres = np.column_stack([cx + ar * np.cos(ang), cy + ar * np.sin(ang)])
                    headings = ang + math.copysign(math.pi / 2.0, curve.sweep_rad)

                lo = centres.min(axis=0) - 2.0 * radius
                hi = centres.max(axis=0) + 2.0 * radius
                active_lines = [
                    (ax, ay, bx, by)
                    for lz0, lz1, ax, ay, bx, by in prior_lines
                    if min(lz0, lz1) <= z + 1e-6
                    and max(ax, bx) >= lo[0]
                    and min(ax, bx) <= hi[0]
                    and max(ay, by) >= lo[1]
                    and min(ay, by) <= hi[1]
                ]
                active_arcs = [
                    (acx, acy, ar, sx, sy, ex, ey, sw)
                    for az0, az1, acx, acy, ar, sx, sy, ex, ey, sw in prior_arcs
                    if min(az0, az1) <= z + 1e-6
                    and acx + ar >= lo[0]
                    and acx - ar <= hi[0]
                    and acy + ar >= lo[1]
                    and acy - ar <= hi[1]
                ]
                step_len = length / steps
                for step_i in range(steps):
                    hx, hy = math.cos(headings[step_i]), math.sin(headings[step_i])
                    px = centres[step_i, 0] + hx * rim_x - hy * rim_y
                    py = centres[step_i, 1] + hy * rim_x + hx * rim_y
                    in_stock = (
                        (px >= smin[0]) & (px <= smax[0]) & (py >= smin[1]) & (py <= smax[1]) & (z < smax[2] - 1e-6)
                    )
                    live = np.flatnonzero(in_stock)
                    if len(live):
                        live = live[~point_cleared_by_lines(px[live], py[live], active_lines)]
                    if len(live):
                        live = live[~point_cleared_by_arcs(px[live], py[live], active_arcs)]
                    if len(live) and isinstance(curve, Arc):
                        cx, cy = curve.center[:2]
                        ar = math.hypot(curve.start[0] - cx, curve.start[1] - cy)
                        ang0 = math.atan2(curve.start[1] - cy, curve.start[0] - cx)
                        sw = float(ts[step_i] * curve.sweep_rad)
                        self_arc = (
                            cx,
                            cy,
                            ar,
                            math.cos(ang0),
                            math.sin(ang0),
                            math.cos(ang0 + sw),
                            math.sin(ang0 + sw),
                            sw,
                        )
                        live = live[~point_cleared_by_arcs(px[live], py[live], [self_arc])]
                    if len(live):
                        max_cos = float(cos_theta[live].max())
                        chip_ratio = (motion.feed_mm_min * max_cos) / target_chip
                        max_chip_ratio = max(max_chip_ratio, chip_ratio)
                        total_cut_mm += step_len
                        if 0.70 <= chip_ratio <= 1.05:
                            in_band_mm += step_len

            if isinstance(curve, Line):
                prior_lines.append((z0, z1, curve.start[0], curve.start[1], curve.end[0], curve.end[1]))
            else:
                cx, cy = curve.center[:2]
                ar = math.hypot(curve.start[0] - cx, curve.start[1] - cy)
                ang0 = math.atan2(curve.start[1] - cy, curve.start[0] - cx)
                ang1 = ang0 + curve.sweep_rad
                prior_arcs.append(
                    (
                        z0,
                        z1,
                        cx,
                        cy,
                        ar,
                        math.cos(ang0),
                        math.sin(ang0),
                        math.cos(ang1),
                        math.sin(ang1),
                        curve.sweep_rad,
                    )
                )

        self.assertGreater(total_cut_mm, 2000.0)
        # Stays within 1.01x of target chip thickness (allowing the 1-degree rim-sampling
        # discretization) even accounting for actual contact orientation.
        self.assertLessEqual(max_chip_ratio, 1.01)
        self.assertGreaterEqual(in_band_mm / total_cut_mm, 0.92)

        # Posted replay: post and decode the scheduled program against a declared machine.
        _, base_machine = fixture()
        machine = replace(
            base_machine,
            tools=(
                ToolSetting.for_tool(
                    op.tool,
                    number=op.tool_number,
                    length_register=op.length_register,
                    position_after_mm=config['initial_position_mm'],
                ),
            ),
            max_feed_mm_min=4000,
        )
        scheduled_motions = [event for event in scheduled.program.events if isinstance(event, Motion)]
        posted_motions = [m for chunk in post_program(scheduled.program, machine=machine) for m in chunk.motions]
        self.assertEqual(len(posted_motions), len(scheduled_motions))
        for expected, decoded in zip(scheduled_motions, posted_motions):
            self.assertEqual(decoded.kind, expected.kind)
            if expected.feed_mm_min is not None:
                self.assertAlmostEqual(decoded.feed_mm_min, expected.feed_mm_min, delta=0.1)
                if expected.kind == 'cut':
                    self.assertLessEqual(decoded.feed_mm_min, max_feed + 0.1)


if __name__ == '__main__':
    unittest.main()
