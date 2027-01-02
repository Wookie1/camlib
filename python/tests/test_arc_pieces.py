"""An arc without exact words as one block is written in the fewest and longest arcs that have them (#888, #890)."""

from dataclasses import replace
import json
import math
import random
import unittest

from camlib.motion import Arc, Helix, Line, Motion
from camlib.post import LoweringOptions, post_program
from camlib.postprocessor import PostEngine, native
from test_post import fixture
from test_rust_post import rust_program

NATIVE = LoweringOptions(native_arcs=True)


def curves_program(seed, count):
    """``count`` random arcs, full circles and helices, each reached by a line."""
    r = random.Random(seed)
    program, machine = fixture()
    at, motions = (5.0, 0.0, 3.0), []

    def go(curve):
        motions.append(Motion(len(motions) + 1, 'pocket', 't1', curve, 1270))

    for _ in range(count):
        radius, angle = r.uniform(0.5, 25), r.uniform(0, math.tau)
        center = (r.uniform(-50, 50), r.uniform(-50, 50), 3.0)
        full = r.random() < 0.4
        sweep = r.choice((-1, 1)) * (math.tau if full else r.uniform(0.05, math.pi))

        def on(a, z):
            return (center[0] + radius * math.cos(a), center[1] + radius * math.sin(a), z)

        start = on(angle, 3.0)
        go(Line(at, start))
        if r.random() < 0.3:
            z = 3.0 + r.uniform(0.2, 2)
            at = (*start[:2], z) if full else on(angle + sweep, z)
            go(Helix(start, at, center, sweep))
        else:
            at = start if full else on(angle + sweep, 3.0)
            go(Arc(start, at, center, sweep))
        if at[2] != 3.0:
            go(Line(at, (*at[:2], 3.0)))
            at = (*at[:2], 3.0)
    go(Line(at, (5.0, 0.0, 3.0)))
    events = list(program.events)
    i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
    events[i : i + 1] = motions
    return replace(program, events=tuple(events)), machine


class ArcPieces(unittest.TestCase):
    def test_random_curves_post_alike_in_both_posts_and_stay_arcs(self):
        for seed, (units, decimals, radius, sweep) in enumerate(
            (
                ('mm', 3, 0.0, math.pi),
                ('mm', 3, 0.002, math.tau),
                ('mm', 4, 0.0, math.tau),
                ('inch', 4, 0.0, math.pi),
                ('inch', 4, 0.002, math.pi),
                ('inch', 4, 0.002, math.tau),
            )
        ):
            with self.subTest(units=units, decimals=decimals, radius=radius, sweep=round(sweep, 2)):
                program, machine = curves_program(seed, 60)
                machine = replace(
                    machine,
                    output_units=units,
                    decimals=decimals,
                    tolerance_mm=0.01,
                    max_sweep_rad=sweep,
                    helices=True,
                    dialect=replace(machine.dialect, radius_tolerance_mm=radius),
                )
                chunks = list(post_program(program, machine=machine, lowering=NATIVE))
                rust = rust_program(program, machine, lowering=NATIVE)
                self.assertEqual(rust['program'], ''.join(c.text for c in chunks))
                curves = sum(isinstance(e, Motion) and isinstance(e.curve, Arc) for e in program.events)
                counts = rust['arc_output']
                self.assertEqual(counts['native'] + counts['lines_precision'], curves)
                self.assertGreaterEqual(counts['native'], 0.95 * curves)
                moves = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertTrue(all(abs(c.sweep_rad) <= sweep + 1e-9 for c in moves))

    def test_a_circle_whose_halves_have_no_words_is_three_or_four_arcs_that_close(self):
        r = random.Random(7)
        found = 0
        for _ in range(400):
            radius, angle = r.uniform(0.5, 25), r.uniform(0, math.tau)
            center = (r.uniform(-50, 50), r.uniform(-50, 50), 3.0)
            start = (center[0] + radius * math.cos(angle), center[1] + radius * math.sin(angle), 3.0)
            circle = Arc(start, start, center, math.tau)
            first = tuple(round(v, 3) for v in start)
            halfway = self.words(circle, 0.0, 0.5, first)
            if halfway and self.words(circle, 0.5, 1.0, halfway, first):
                continue
            found += 1
            program, machine = fixture()
            events = list(program.events)
            i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
            events[i : i + 1] = [
                Motion(1, 'pocket', 't1', Line((5, 0, 3), start), 1200),
                Motion(2, 'pocket', 't1', circle, 1200),
                Motion(3, 'pocket', 't1', Line(start, (5, 0, 3)), 1200),
            ]
            machine = replace(machine, decimals=3, tolerance_mm=0.01, max_sweep_rad=math.pi)
            chunks = list(post_program(replace(program, events=tuple(events)), machine=machine, lowering=NATIVE))
            arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
            self.assertIn(len(arcs), (3, 4))
            self.assertEqual(arcs[-1].end, arcs[0].start, 'the circle closes')
        self.assertGreater(found, 5)

    def words(self, circle, a, b, at, close=None):
        """Where the controller is after the stretch a..b of the circle from ``at``; None without exact words."""
        piece = native.native_piece(json.dumps(circle.to_dict()), (a, b), 1e-6)
        try:
            return native.round_circular_words(piece, tuple(at), 1, 3, 1e-6, 0.01, 0.00127, 0.0, math.pi, 0.0, close)[0]
        except ValueError:
            return None

    def test_the_search_takes_the_longest_stretch_and_shortens_the_one_before_a_dead_end(self):
        asked = []

        def written(a, b, position, closing):
            asked.append((a, b, closing))
            # Only these stretches have words: the longest first one leads nowhere.
            return (b, 0, 0) if (a, b) in {(0.0, 0.5), (0.0, 0.25), (0.25, 0.75), (0.75, 1.0)} else None

        cuts = native.longest_pieces(math.tau, math.pi, 100, (0, 0, 0), written)
        self.assertEqual(cuts, [0.25, 0.75, 1.0])
        self.assertEqual(asked[0], (0.0, 0.5, False))
        self.assertEqual(asked[-1], (0.75, 1.0, True))
        self.assertTrue(all((b - a) * math.tau <= math.pi for a, b, _ in asked))
        # The work is bounded by a count, and what a post raises comes out as it is.
        asked.clear()
        self.assertIsNone(native.longest_pieces(math.tau, math.pi, 100, (0, 0, 0), lambda *a: asked.append(a)))
        self.assertLessEqual(len(asked), 256)
        with self.assertRaisesRegex(TypeError, 'mine'):
            native.longest_pieces(math.tau, math.pi, 100, (0, 0, 0), self.raises)

    def raises(self, *_):
        raise TypeError('mine')

    def _single_curve_program(self, curve, *, geom_tol=None):
        program, machine = fixture()
        if geom_tol is not None:
            program = replace(program, tolerance_mm=geom_tol)
        events = list(program.events)
        i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
        seq = [Motion(1, 'pocket', 't1', curve, 1200)]
        if curve.end != (5.0, 0.0, 3.0):
            seq.append(Motion(2, 'pocket', 't1', Line(curve.end, (5.0, 0.0, 3.0)), 1200))
        events[i : i + 1] = seq
        return replace(program, events=tuple(events)), machine

    def _run_python_engine(self, program, machine, lowering):
        engine = PostEngine(machine, lowering=lowering)
        chunks = [engine.begin(program)]
        chunks.extend(engine.consume_events(program.events))
        chunks.append(engine.finish())
        return ''.join(c.text for c in chunks), chunks, dict(engine.arc_output)

    def test_semicircle_with_150_degree_limit_takes_equal_90_degree_native_split(self):
        # #895 (1): equal-angle split (0.5 = 90 deg) falls between the 32 stretch
        # samples of 150 deg / 180 deg and must still be tried.
        semicircle = Arc((5.0, 0.0, 3.0), (-5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.pi)
        for chord_tol in (0.0001, 0.0005):
            with self.subTest(chord_tol=chord_tol):
                program, machine = self._single_curve_program(semicircle)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.001,
                    max_sweep_rad=math.radians(150),
                    dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
                )
                lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=chord_tol)
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                self.assertEqual(py_counts['lines_precision'], 0)
                arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertEqual(len(arcs), 2)

    def test_long_256_turn_helix_completes_within_segment_budget(self):
        # #895 (2): forward construction of a 512-piece helix must not exhaust
        # the 256-retry backtracking budget.
        helix = Helix((5.0, 0.0, 3.0), (5.0, 0.0, -22.6), (0.0, 0.0, 3.0), 256 * math.tau)
        program, machine = self._single_curve_program(helix)
        machine = replace(machine, decimals=3, tolerance_mm=0.01, max_sweep_rad=math.pi, helices=True)
        lowering = LoweringOptions(native_arcs=True, max_segments_per_source=600)
        py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['native'], 1)
        helices = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Helix)]
        self.assertEqual(len(helices), 512)

    def test_split_piece_search_reserves_source_endpoint_gap(self):
        # #895 (3): independent certification charges diff + endpoint_gap on
        # split pieces; the search and formatter must reserve endpoint_gap so
        # accepted splits never fail certification.
        arc = Arc((5.0, 0.0, 3.0), (3.503301, 3.567475, 3.0), (0.0, 0.0, 3.0), math.radians(45.52))
        for traverse in (None, 6000.0):
            with self.subTest(traverse_feed_mm_min=traverse):
                program, machine = self._single_curve_program(arc)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.001,
                    traverse_feed_mm_min=traverse,
                    dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
                )
                lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0005)
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                for chunk in chunks:
                    for check in json.loads(chunk.raw).get('checked', []):
                        if check.get('motion') is not None:
                            self.assertLessEqual(check['deviation_bound_mm'], 0.001)

        # Larger endpoint gap where no split native piece fits within tol - gap:
        # falls back cleanly to certified lines in both posts.
        angle = math.radians(45.52)
        gapped_end = (5.0 * math.cos(angle) + 0.0006, 5.0 * math.sin(angle) + 0.0005, 3.0)
        gapped = Arc((5.0, 0.0, 3.0), gapped_end, (0.0, 0.0, 3.0), angle)
        program, machine = self._single_curve_program(gapped, geom_tol=0.001)
        machine = replace(
            machine,
            decimals=3,
            tolerance_mm=0.002,
            dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
        )
        lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0001)
        py_text, _, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['lines_precision'], 1)
        self.assertEqual(py_counts['native'], 0)

    def test_sweep_exceeding_segment_budget_reports_lines_machine_in_both_posts(self):
        # #895 (4): when fewest required native blocks exceeds max_segments_per_source,
        # both Rust and Python must report lines_machine (not lines_precision).
        end = (5.0 * math.cos(0.05), 5.0 * math.sin(0.05), 3.0)
        arc = Arc((5.0, 0.0, 3.0), end, (0.0, 0.0, 3.0), 0.05)
        program, machine = self._single_curve_program(arc)
        machine = replace(machine, decimals=3, tolerance_mm=0.01, max_sweep_rad=0.03)
        lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0025, max_segments_per_source=1)
        py_text, _, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['lines_machine'], 1)
        self.assertEqual(py_counts['lines_precision'], 0)

        # Also check max_sweep_rad > tau (capped at one full turn per block):
        # a 1.5-turn helix with max_segments_per_source=1 exceeds the 1-turn cap
        # -> lines_machine in both posts (and exceeds segment_count if lowered).
        reason, cuts = native.plan_native_pieces(3.0 * math.pi, 10.0, 1, (0.0, 0.0, 0.0), lambda *a: (1.0, 0.0, 0.0))
        self.assertEqual((reason, cuts), ('lines_machine', None))

    def test_42_degree_full_circle_keeps_10_native_arcs_without_starving_retry_budget(self):
        # #895 review (1): pure 32-step DFS with separate equal fallback preserves
        # the 10-arc native split under both tight (10) and wide (600) budgets.
        circle = Arc((5.0, 0.0, 3.0), (5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.tau)
        for budget in (10, 600):
            with self.subTest(budget=budget):
                program, machine = self._single_curve_program(circle)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.002,
                    max_sweep_rad=math.radians(42),
                )
                lowering = LoweringOptions(
                    native_arcs=True,
                    chord_tolerance_mm=0.0001,
                    max_segments_per_source=budget,
                )
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                self.assertEqual(py_counts['lines_precision'], 0)
                arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertEqual(len(arcs), 10)
                self.assertEqual(arcs[-1].end, arcs[0].start)

    def test_minimum_tolerance_semicircle_with_fp_endpoint_gap_stays_two_native_arcs(self):
        # #895 review (2): at minimum tolerance_mm=1e-9 and 9 decimals, a ~6.12e-16
        # floating-point endpoint gap must not reject valid native split pieces.
        semicircle = Arc((5.0, 0.0, 3.0), (-5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.pi)
        program, machine = self._single_curve_program(semicircle)
        machine = replace(
            machine,
            decimals=9,
            tolerance_mm=1e-9,
            max_sweep_rad=math.radians(90),
        )
        lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=5e-10)
        py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['native'], 1)
        self.assertEqual(py_counts['lines_precision'], 0)
        arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
        self.assertEqual(len(arcs), 2)

    def test_110_degree_full_circle_finds_four_equal_90_degree_native_arcs(self):
        # #895 review (3): reserved equal-split fallback finds the four equal 90-deg
        # arcs even when DFS backtracking on the first angles spends its budget.
        circle = Arc((5.0, 0.0, 3.0), (5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.tau)
        for budget in (4, 600):
            with self.subTest(budget=budget):
                program, machine = self._single_curve_program(circle)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.005,
                    max_sweep_rad=math.radians(110),
                    dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
                )
                lowering = LoweringOptions(
                    native_arcs=True,
                    chord_tolerance_mm=0.0001,
                    max_segments_per_source=budget,
                )
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                self.assertEqual(py_counts['lines_precision'], 0)
                arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertEqual(len(arcs), 4)
                self.assertEqual(arcs[-1].end, arcs[0].start)

    def test_increasing_segment_budget_never_degrades_earlier_native_split(self):
        # #895 review2 (1): 2 mm full circle, 66 deg limit, 3 decimals, 0.002 mm
        # tol, 0.0001 mm chord tol -> identical 7 native arcs for budgets 7, 8, 9, 600.
        circle = Arc((2.0, 0.0, 3.0), (2.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.tau)
        program, base_machine = fixture()
        events = list(program.events)
        i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
        events[i : i + 1] = [
            Motion(1, 'pocket', 't1', Line((5.0, 0.0, 3.0), (2.0, 0.0, 3.0)), 1200),
            Motion(2, 'pocket', 't1', circle, 1200),
            Motion(3, 'pocket', 't1', Line((2.0, 0.0, 3.0), (5.0, 0.0, 3.0)), 1200),
        ]
        program = replace(program, events=tuple(events))
        machine = replace(base_machine, decimals=3, tolerance_mm=0.002, max_sweep_rad=math.radians(66))
        expected = None
        for budget in (7, 8, 9, 600):
            with self.subTest(budget=budget):
                lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0001, max_segments_per_source=budget)
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertEqual(len(arcs), 7)
                if expected is None:
                    expected = py_text
                else:
                    self.assertEqual(py_text, expected)

    def test_39_degree_full_circle_uses_intermediate_equal_subdivision(self):
        # #895 review2 (2): 5 mm full circle, 39 deg limit, 3 decimals, zero
        # radius tol, 0.001 mm tol -> 11 native arcs via intermediate equal tail.
        circle = Arc((5.0, 0.0, 3.0), (5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.tau)
        for budget in (11, 600):
            with self.subTest(budget=budget):
                program, machine = self._single_curve_program(circle)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.001,
                    max_sweep_rad=math.radians(39),
                    dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
                )
                lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0001, max_segments_per_source=budget)
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertEqual(len(arcs), 11)
                self.assertEqual(arcs[-1].end, arcs[0].start)

    def test_1000_turn_helix_at_minimum_tolerance_avoids_fp_drift(self):
        # #895 review2 (3): 1,000-turn helix at 180 deg, 9 decimals, 1e-9 mm tol,
        # 2,000-segment budget -> 2,000 certified native blocks in both posts.
        helix = Helix((5.0, 0.0, 3.0), (5.0, 0.0, -97.0), (0.0, 0.0, 3.0), 1000 * math.tau)
        program, machine = self._single_curve_program(helix)
        machine = replace(machine, decimals=9, tolerance_mm=1e-9, max_sweep_rad=math.pi, helices=True)
        lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=5e-10, max_segments_per_source=2000)
        py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['native'], 1)
        helices = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Helix)]
        self.assertEqual(len(helices), 2000)

    def test_118_degree_semicircle_keeps_longest_first_90_90_split(self):
        # #895 review2 (4): 5 mm semicircle, 118 deg limit, 3 decimals, zero
        # radius tol, 0.001 mm tol -> 90 + 90 deg, not 73.74 + 106.26 deg.
        semicircle = Arc((5.0, 0.0, 3.0), (-5.0, 0.0, 3.0), (0.0, 0.0, 3.0), math.pi)
        program, machine = self._single_curve_program(semicircle)
        machine = replace(
            machine,
            decimals=3,
            tolerance_mm=0.001,
            max_sweep_rad=math.radians(118),
            dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
        )
        lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0001)
        py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
        rust = rust_program(program, machine, lowering=lowering)
        self.assertEqual(rust['program'], py_text)
        self.assertEqual(rust['arc_output'], py_counts)
        self.assertEqual(py_counts['native'], 1)
        arcs = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
        self.assertEqual(len(arcs), 2)
        self.assertAlmostEqual(arcs[0].sweep_rad, math.pi / 2, places=6)
        self.assertAlmostEqual(arcs[1].sweep_rad, math.pi / 2, places=6)

    def test_25_turn_210_degree_helix_preserves_44_native_blocks_via_independent_32_step_search(self):
        # #895 review3: equal-angle branches (204.545 deg) must not starve the
        # valid pure 32-step 44-block split (177.1875 deg first piece).
        helix = Helix((5.0, 0.0, 3.0), (5.0, 0.0, -2.0), (0.0, 0.0, 3.0), 25 * math.tau)
        for budget in (44, 600, 10_000):
            with self.subTest(budget=budget):
                program, machine = self._single_curve_program(helix)
                machine = replace(
                    machine,
                    decimals=3,
                    tolerance_mm=0.01,
                    max_sweep_rad=math.radians(210),
                    helices=True,
                    dialect=replace(machine.dialect, radius_tolerance_mm=0.0),
                )
                lowering = LoweringOptions(
                    native_arcs=True,
                    chord_tolerance_mm=0.0025,
                    max_segments_per_source=budget,
                    max_total_segments=20_000,
                )
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                self.assertEqual(py_counts['lines_precision'], 0)
                helices = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Helix)]
                self.assertEqual(len(helices), 44)

    def test_2p5_turn_helix_ulp_rounding_tie_falls_back_to_pure_32_step_search(self):
        # #895 review4: snapping 0.6000000000000001 -> 0.6 crosses a 2-decimal Z
        # rounding tie and collapses pitch; pure-32 fallback must still run when
        # retries remain, preserving 5 native blocks for budgets 5 and 6.
        helix = Helix((5.0, 0.0, 0.005), (-5.0, 0.0, 0.055), (0.0, 0.0, 0.005), 2.5 * math.tau)
        program, base_machine = fixture()
        events = list(program.events)
        i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
        events[i : i + 1] = [
            Motion(1, 'pocket', 't1', Line((5.0, 0.0, 3.0), (5.0, 0.0, 0.005)), 1200),
            Motion(2, 'pocket', 't1', helix, 1200),
            Motion(3, 'pocket', 't1', Line((-5.0, 0.0, 0.055), (5.0, 0.0, 3.0)), 1200),
        ]
        program = replace(program, events=tuple(events))
        machine = replace(base_machine, decimals=2, tolerance_mm=0.01, max_sweep_rad=math.pi, helices=True)
        for budget in (5, 6):
            with self.subTest(budget=budget):
                lowering = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0025, max_segments_per_source=budget)
                py_text, chunks, py_counts = self._run_python_engine(program, machine, lowering)
                rust = rust_program(program, machine, lowering=lowering)
                self.assertEqual(rust['program'], py_text)
                self.assertEqual(rust['arc_output'], py_counts)
                self.assertEqual(py_counts['native'], 1)
                self.assertEqual(py_counts['lines_precision'], 0)
                helices = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Helix)]
                self.assertEqual(len(helices), 5)


if __name__ == '__main__':
    unittest.main()
