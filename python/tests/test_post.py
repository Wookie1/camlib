from dataclasses import replace
import gc
import math
import unittest
from pathlib import Path
import tempfile
import sys
import weakref

from camlib.motion import Program, WorkOffset, ToolChange, Spindle, Coolant, Motion, Line, Arc, Helix, Stop
from camlib.post import (
    Cancellation,
    GCodeDialect,
    GCodePost,
    LoweringOptions,
    Machine,
    NativeGCodeDecoder,
    PostEngine,
    ToolSetting,
    post_events,
    post_program,
)
from test_simulation import tool


def fixture():
    """A short program and a LinuxCNC machine that posts it (fine precision)."""
    t = tool()
    p = Program(
        'post-job',
        'r1',
        (t,),
        (5, 0, 3),
        (
            WorkOffset(1),
            ToolChange('t1', 2, 7, (5, 0, 3)),
            Spindle(12000),
            Coolant('flood'),
            Motion(1, 'pocket', 't1', Line((5, 0, 3), (10, 0, 3)), 1200),
            Coolant('mist'),
            Spindle(0),
            Stop(True),
        ),
    )
    m = Machine(
        'post-machine',
        (ToolSetting.for_tool(t, number=2, length_register=7, position_after_mm=p.initial_position_mm),),
        dialect=GCodeDialect.linuxcnc(dwell_max_s=1e5),
        output_units='mm',
        decimals=6,
        tolerance_mm=0.001,
        feed_tolerance_mm_min=0.0001,
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        rapid_mm_min=6000,
        planes=('xy', 'xz', 'yz'),
        arcs=True,
        helices=True,
        max_sweep_rad=math.tau,
        max_tool_number=99999,
        max_length_register=99999,
        tool_changes=True,
        flood=True,
        mist=True,
        tool_change_position_mode='table',
    )
    return p, m


class PostTest(unittest.TestCase):
    def test_work_offset_mismatch_names_both_offsets_and_what_to_change(self):
        # #549: operations on work offset 2, the machine setup on 1. Both the
        # Python decoder and the native one refuse, naming both offsets, the
        # dialect's codes for them, and both places to change.
        p, m = fixture()
        p = replace(p, events=(WorkOffset(2), *p.events[1:]))
        expected = (
            'NC work offset differs from machine setup: the program selects work offset 2 (G55), the machine '
            'setup it is posted for is on work offset 1 (G54); declare the machine setup on work offset 2 (its '
            'Machine work_offset), or put the operations on work offset 1 (their work_offset)'
        )
        with self.assertRaises(ValueError) as raised:
            list(post_program(p, machine=m))
        self.assertIn(expected, str(raised.exception))
        engine = PostEngine(m, GCodePost, decoder=NativeGCodeDecoder)
        with self.assertRaises(ValueError) as raised:
            engine.begin(p)
            list(engine.consume_events(p.events))
        self.assertIn(expected, str(raised.exception))

    def test_lifecycle_checked_mapping_and_actual_decoded_motion(self):
        p, m = fixture()
        chunks = list(post_program(p, machine=m))
        self.assertEqual(len(chunks), 3)
        self.assertEqual(chunks[0].data['scope'], 'python_declared_decoder_nominal_intent_only')
        self.assertEqual(chunks[-1].text, 'M9\nG49\nM2\n')  # spindle already stopped by its event
        self.assertEqual(chunks[1].motions, (p.events[4],))
        lines = [line for chunk in chunks for line in chunk.data['lines']]
        self.assertEqual([item['number'] for item in lines], list(range(1, len(lines) + 1)))
        mapped = [item for item in lines if item['motion_id'] is not None]
        self.assertEqual((mapped[0]['operation'], mapped[0]['motion_id']), ('pocket', 1))
        self.assertIn('G43 H7', [item['text'] for item in lines])
        engine = PostEngine(m, GCodePost, decoder=NativeGCodeDecoder)
        engine.begin(p)
        with self.assertRaisesRegex(ValueError, 'begun'):
            engine.begin(p)
        list(engine.consume_events(p.events))
        engine.finish()
        with self.assertRaises(ValueError):
            engine.finish()
        with self.assertRaises(ValueError):
            list(engine.consume_events(()))

    def test_every_written_block_is_decoded_and_checked(self):
        """A post's output is read back independently: wrong words fail, any
        equivalent spelling the controller reads the same way passes."""
        p, m = fixture()

        class WrongCoordinate(GCodePost):
            def on_motion(self, motion):
                self.emit('G1 X11 Y0 Z3 F1200')

        class WrongRegister(GCodePost):
            def on_tool_change(self, event):
                self.emit('T2')
                self.emit('M6')
                self.emit('G43 H2')

        class CustomWords(GCodePost):
            def on_motion(self, motion):
                self.emit('g1x10y0z3f1200 (custom python post)')

        with self.assertRaisesRegex(ValueError, 'deviation'):
            list(post_program(p, machine=m, post=WrongCoordinate))
        with self.assertRaisesRegex(ValueError, 'register'):
            list(post_program(p, machine=m, post=WrongRegister))
        chunks = list(post_program(p, machine=m, post=CustomWords))
        self.assertEqual(chunks[1].motions[0].curve, p.events[4].curve)

    def test_cancellation_precision_tool_table_and_source_identity(self):
        p, m = fixture()
        token = Cancellation()
        token.cancel()
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            list(post_program(p, machine=m, cancel=token))
        first = list(post_program(p, machine=m))[0].data['identity']
        changed = list(post_program(replace(p, revision='r2'), machine=m))[0].data['identity']
        self.assertNotEqual(first, changed)
        bad = replace(p, events=(*p.events[:4], Motion(1, 'pocket', 't1', Line((5, 0, 3), (5.0001, 0, 3)), 1200)))
        with self.assertRaisesRegex(ValueError, 'decimals'):
            list(post_program(bad, machine=replace(m, decimals=2)))
        with self.assertRaisesRegex(ValueError, 'tool table'):
            list(post_program(p, machine=replace(m, tools=(replace(m.tools[0], gauge_length_mm=999),))))
        with self.assertRaises(TypeError):
            list(post_events(p, p.events, machine=object()))

    def test_stream_iterator_posts_before_source_is_exhausted(self):
        p, m = fixture()
        produced = 0

        def events():
            nonlocal produced
            for event in p.events:
                produced += 1
                yield event

        stream = post_events(replace(p, events=()), events(), machine=m)
        first = next(stream)
        self.assertEqual(produced, 0)
        self.assertIn('G91.1', first.text)
        next(stream)
        self.assertEqual(produced, len(p.events))
        next(stream)
        with self.assertRaises(StopIteration):
            next(stream)

    def test_planes_full_circles_helix_and_output_units(self):
        p, m = fixture()
        arc = Motion(1, 'pocket', 't1', Arc((5, 0, 3), (-5, 0, 3), (0, 0, 3), math.pi), 1200)
        helix = Motion(2, 'pocket', 't1', Helix((-5, 0, 3), (-5, 0, 2), (0, 0, 3), -math.tau), 300, 'plunge')
        program = replace(p, events=(*p.events[:3], arc, helix))
        chunks = list(post_program(program, machine=replace(m, output_units='inch', decimals=8)))
        motions = chunks[1].motions
        self.assertIsInstance(motions[0].curve, Arc)
        self.assertIsInstance(motions[1].curve, Helix)
        self.assertEqual(motions[0].curve.start[2], motions[0].curve.end[2])
        self.assertLess(abs(motions[1].curve.sweep_rad + math.tau), 1e-12)
        self.assertTrue(all(c['deviation_bound_mm'] < 0.001 for c in chunks[1].data['checked'] if c['motion']))

    def test_actual_pocket_posts_progressively_and_rechecks_decoded_stock(self):
        examples = str(Path(__file__).resolve().parents[2] / 'examples')
        sys.path.insert(0, examples)
        try:
            from support.post_pocket import run
        finally:
            sys.path.remove(examples)
        with tempfile.TemporaryDirectory() as tmp:
            nc = Path(tmp) / 'pocket.ngc'
            result = run(nc)
            self.assertEqual(result['motions'], 400)
            self.assertFalse(result['first_posted_motion']['source_finished'])
            self.assertFalse(result['first_posted_motion']['source_native_exited'])
            self.assertEqual(result['source_heights_sha256'], result['posted_heights_sha256'])
            self.assertEqual(result['posted_scene_stock_counts'], dict(clear=400, violation=0, uncertain=0))
            self.assertTrue(result['posted_material']['complete'])
            self.assertEqual(result['posted_material']['residual']['definite_cells'], 12)
            self.assertTrue(nc.read_text().endswith('M2\n'))

    def test_arc_word_cache_and_fast_copy_rollback(self):
        p, m = fixture()
        arc = Motion(1, 'pocket', 't1', Arc((5, 0, 3), (-5, 0, 3), (0, 0, 3), math.pi), 1200)
        bad = Motion(2, 'pocket', 't1', Line((-5, 0, 3), (5, 0, 3)), 99999)
        good = Motion(3, 'pocket', 't1', Line((-5, 0, 3), (0, 0, 3)), 1200)
        engine = PostEngine(m, GCodePost, decoder=NativeGCodeDecoder)
        engine.begin(replace(p, events=()))
        first = engine.consume((*p.events[:3], arc))
        self.assertEqual(len(first.motions), 1)
        self.assertIsInstance(first.motions[0].curve, Arc)
        pos_before = engine.post.position_mm
        with self.assertRaises(ValueError):
            engine.consume((bad,))
        self.assertEqual(engine.post.position_mm, pos_before)
        after = engine.consume((good,))
        self.assertEqual(after.motions[0].curve.end, (0.0, 0.0, 3.0))
        engine.finish()

    def test_exact_circular_values_cache_snapshots_mutable_coordinates(self):
        p, m = fixture()
        post = GCodePost(m)
        post.geometry_tolerance_mm = p.tolerance_mm
        post.position_mm = (5.0, 0.0, 3.0)
        arc = Arc([5, 0, 3], [-5, 0, 3], [0, 0, 3], math.pi)
        first = post.exact_circular_values(arc)
        self.assertEqual(first, ((-5.0, 0.0, 3.0), (-5.0, 0.0, 0.0)))

        # Mutate coordinates in place on the same Arc instance; cache must miss.
        arc.end[0] = 1
        arc.center[0] = 3
        second = post.exact_circular_values(arc)
        post.__dict__.pop('_arc_word_cache', None)
        uncached = post.exact_circular_values(arc)
        self.assertEqual(second, uncached)
        self.assertEqual(second, ((1.0, 0.0, 3.0), (-2.0, 0.0, 0.0)))

        # Mutating start on the same instance must also miss.
        post.position_mm = (4.0, 0.0, 3.0)
        arc.start[0] = 4
        arc.end[0] = 2
        arc.center[0] = 3
        third = post.exact_circular_values(arc)
        post.__dict__.pop('_arc_word_cache', None)
        self.assertEqual(third, post.exact_circular_values(arc))

    def test_an_arc_as_the_first_event_is_judged_before_the_post_has_a_position(self):
        p, m = fixture()
        arc = Motion(1, 'pocket', 't1', Arc((5, 0, 3), (-5, 0, 3), (0, 0, 3), math.pi), 1200)
        lowering = LoweringOptions(chord_tolerance_mm=0.0005, native_arcs=True)
        engine = PostEngine(m, GCodePost, decoder=NativeGCodeDecoder, lowering=lowering)
        engine.begin(replace(p, events=()))
        self.assertFalse(hasattr(engine.post, 'position_mm'))
        # The program's own fault is named, as it is for a line.
        with self.assertRaisesRegex(ValueError, 'motion must name its operation and active tool'):
            list(engine.consume_events((arc,)))
        self.assertFalse(hasattr(engine.post, 'position_mm'))
        # The refused arc changed nothing: the program goes on, its arc whole.
        chunks = list(engine.consume_events((*p.events[:3], arc)))
        curves = [motion.curve for chunk in chunks for motion in chunk.motions]
        self.assertEqual([type(c) for c in curves], [Arc])
        self.assertEqual(engine.arc_output['native'], 1)

    def test_arc_words_are_kept_for_one_machine_and_one_sign_of_zero(self):
        p, m = fixture()

        def post(z, machine=m):
            made = GCodePost(machine)
            made.geometry_tolerance_mm = p.tolerance_mm
            made.position_mm = (5.0, 0.0, z)
            return made

        # A level arc ends at the height the tool is at, a zero with its sign.
        arc = Arc((5, 0, 0), (-5, 0, 0), (0, 0, 0), math.pi)
        kept = post(0.0)
        self.assertEqual(math.copysign(1, kept.exact_circular_values(arc)[0][2]), 1)
        kept.position_mm = (5.0, 0.0, -0.0)
        self.assertEqual(math.copysign(1, kept.exact_circular_values(arc)[0][2]), -1)
        self.assertEqual(repr(kept.exact_circular_values(arc)), repr(post(-0.0).exact_circular_values(arc)))

        # Two machines that differ only in what they round to; the first is not
        # let go while its answer is kept, so no other can have its identity.
        sweep = math.pi / 2 + 2 * math.atan2(0.0002, 4.9998)
        arc = Arc((5, 0, 3), (0, 5, 3), (0.0002, 0.0002, 3), sweep)
        fine = replace(m, decimals=6)
        coarse = replace(m, decimals=3)
        kept = post(3.0, fine)
        first = kept.exact_circular_values(arc)
        self.assertIs(kept.exact_circular_values(arc), first)
        alive = weakref.ref(fine)
        kept.machine = coarse
        del fine
        gc.collect()
        self.assertIsNotNone(alive())
        second = kept.exact_circular_values(arc)
        self.assertNotEqual(second, first)
        self.assertEqual(second, post(3.0, coarse).exact_circular_values(arc))

    def test_copying_a_post_does_not_keep_its_class(self):
        from copy import deepcopy

        _, m = fixture()
        made = type('PostOfOneProgram', (GCodePost,), {})
        self.assertIs(type(deepcopy(made(m))), made)
        alive = weakref.ref(made)
        del made
        gc.collect()
        self.assertIsNone(alive())

    def test_transactional_copy_preserves_mutable_container_aliasing(self):
        from copy import deepcopy

        _, m = fixture()
        # Empty and non-empty shared list, dict, set, plus shallow-to-nested
        # aliasing in both attribute-traversal orders.
        post = GCodePost(m)
        post.empty_list_a = post.empty_list_b = []
        post.empty_dict_a = post.empty_dict_b = {}
        post.empty_set_a = post.empty_set_b = set()
        post.list_a = post.list_b = [1, 'x', (2, 3)]
        post.dict_a = post.dict_b = {'k': 42}
        post.set_a = post.set_b = {'a', 'b'}
        shared_first = [10, 20]
        post.shallow_first = shared_first
        post.nested_second = [shared_first]
        shared_second = {'v': 1}
        post.nested_first = [shared_second]
        post.shallow_second = shared_second
        shared_tuple_item = [99]
        post.tuple_a = post.tuple_b = (shared_tuple_item,)
        post.tuple_item = shared_tuple_item

        copied = deepcopy(post)
        self.assertIsNot(copied.empty_list_a, post.empty_list_a)
        self.assertIs(copied.empty_list_a, copied.empty_list_b)
        self.assertIsNot(copied.empty_dict_a, post.empty_dict_a)
        self.assertIs(copied.empty_dict_a, copied.empty_dict_b)
        self.assertIsNot(copied.empty_set_a, post.empty_set_a)
        self.assertIs(copied.empty_set_a, copied.empty_set_b)
        self.assertIsNot(copied.list_a, post.list_a)
        self.assertIs(copied.list_a, copied.list_b)
        self.assertIsNot(copied.dict_a, post.dict_a)
        self.assertIs(copied.dict_a, copied.dict_b)
        self.assertIsNot(copied.set_a, post.set_a)
        self.assertIs(copied.set_a, copied.set_b)
        self.assertIs(copied.shallow_first, copied.nested_second[0])
        self.assertIs(copied.shallow_second, copied.nested_first[0])
        self.assertIs(copied.tuple_a, copied.tuple_b)
        self.assertIs(copied.tuple_a[0], copied.tuple_item)
        # Mutations through one alias are visible through the other and do not
        # leak back to the original.
        copied.empty_list_a.append('mut')
        self.assertEqual(copied.empty_list_b, ['mut'])
        self.assertEqual(post.empty_list_a, [])
        copied.shallow_second['v'] = 2
        self.assertEqual(copied.nested_first[0]['v'], 2)
        self.assertEqual(post.shallow_second['v'], 1)


if __name__ == '__main__':
    unittest.main()
