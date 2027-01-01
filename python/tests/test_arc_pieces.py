"""An arc without exact words in the fewest pieces is tried in up to three more before it becomes lines (#888)."""

from dataclasses import replace
import json
import math
import random
import unittest

from camlib.motion import Arc, Helix, Line, Motion
from camlib.post import LoweringOptions, post_program
from camlib.postprocessor import native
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
                if radius:
                    self.assertGreaterEqual(counts['native'], 0.8 * curves)
                moves = [mv.curve for c in chunks for mv in c.motions if isinstance(mv.curve, Arc)]
                self.assertTrue(all(abs(c.sweep_rad) <= sweep + 1e-9 for c in moves))

    def test_a_circle_whose_halves_have_no_words_is_written_in_quarters(self):
        r = random.Random(7)
        found = 0
        for _ in range(400):
            radius, angle = r.uniform(0.5, 25), r.uniform(0, math.tau)
            center = (r.uniform(-50, 50), r.uniform(-50, 50), 3.0)
            start = (center[0] + radius * math.cos(angle), center[1] + radius * math.sin(angle), 3.0)
            circle = Arc(start, start, center, math.tau)
            first = tuple(round(v, 3) for v in start)
            if self.words(circle, 0, first):
                continue
            found += 1
            self.assertTrue(self.words(circle, 2, first), circle)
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

    def words(self, circle, more, first):
        pieces = json.loads(native.split_native_curve(json.dumps(circle.to_dict()), math.pi, 1e-6, more))
        at = first
        try:
            for i, piece in enumerate(pieces):
                close = first if i == len(pieces) - 1 else None
                at, _ = native.round_circular_words(
                    json.dumps(piece), tuple(at), 1, 3, 1e-6, 0.01, 0.00127, 0.0, math.pi, 0.0, close
                )
        except ValueError:
            return False
        return True


if __name__ == '__main__':
    unittest.main()
