"""The stock as it looks (``DexelStockState.shown``) against the stock the checks prove.

The two are made by different rules on different grids: the checked stock holds, for each cell, what is possible and what
is certain in it. So on the same cells a line of the picture ends where the checked stock leaves it open, and nowhere
else."""

import struct
import unittest

import camlib
from camlib.simulation import Simulation, Update
from test_five_axis_job import dome_job, swarf_job
from test_indexed_job import engine, job, table

# What the two sweeps, each within its own errors, may be apart (mm).
ERROR = 0.02


def shown_lines(shown):
    """Each line's stretches: {(axis, index): [(from, to, slopes at from, slopes at to)]}."""
    heads, values = shown.lines()
    stretches = struct.iter_unpack("<6f", values)
    out = {}
    for axis, index, count in struct.iter_unpack("<3I", heads):
        out[axis, index] = [(a, b, s[:2], s[2:]) for a, b, *s in (next(stretches) for _ in range(count))]
    return out


def checked_rays(state):
    out = {}
    for axis in range(3):
        counts, values = state.rays(axis)
        ends = struct.iter_unpack("<2d", values)
        for index, (possible, certain) in enumerate(struct.iter_unpack("<2I", counts)):
            out[axis, index] = [next(ends) for _ in range(possible)], [next(ends) for _ in range(certain)]
    return out


def show(made):
    """The job run setup by setup, its picture beside it: (picture, the last setup's stock, how many moves cut)."""
    compiled, shown, before, cuts = made.compile(), None, None, 0
    for setup in compiled.setups:
        with Simulation(**setup.simulation_options(stock_before=before), executable=engine()) as run:
            shown = shown or run.state.shown()
            for update in run.run_operations():
                if isinstance(update, Update):
                    cuts += len(shown.cut(run.state, update.motion)[0]) > 0
            before = camlib.jobs.SetupResult(setup.id, run.state.clone())
    return shown, before.state, cuts


class ShownStockTest(unittest.TestCase):
    def held(self, made, least):
        shown, state, cuts = show(made)
        self.assertGreater(cuts, 0)
        self.assertEqual(shown.grid["cells"], state.grid["cells"])
        lines, rays = shown_lines(shown), checked_rays(state)
        self.assertEqual(lines.keys(), rays.keys())
        cut = 0
        for key, stretches in lines.items():
            possible, certain = rays[key]
            ends = [x for a, b, *_ in stretches for x in (a, b)]
            self.assertEqual(ends, sorted(ends), key)
            for a, b, *_ in stretches:
                self.assertTrue(any(p - ERROR <= a and b <= q + ERROR for p, q in possible), (key, (a, b), possible))
            for p, q in certain:
                # What certainly remains is all in the picture: no gap of it wider than the errors.
                inside = [(max(a, p), min(b, q)) for a, b, *_ in stretches if b > p and a < q]
                self.assertGreater(sum(b - a for a, b in inside), q - p - ERROR * (1 + len(inside)), (key, (p, q)))
            box = [(state.grid["spec"]["min_mm"][key[0]], state.grid["spec"]["max_mm"][key[0]])]
            cut += [(a, b) for a, b, *_ in stretches] != box
        self.assertGreater(cut, least)

    def test_three_sides_on_a_rotary_table(self):
        self.held(job(rotary=table()), 300)

    def test_a_dome_finished_with_five_axes(self):
        self.held(dome_job(), 400)

    def test_a_wall_cut_with_the_side_of_the_tool(self):
        self.held(swarf_job(), 1500)

    def test_lines_written_once_come_to_the_same(self):
        made = dome_job()
        setup = made.compile().setups[-1]
        with Simulation(**setup.simulation_options(), executable=engine()) as run:
            at_once, later = run.state.shown(), run.state.shown()
            written, seen, given, total = {}, {}, 0, 0

            def take(heads, values, first):
                stretches = struct.iter_unpack("<6f", values)
                heads = list(struct.iter_unpack("<4I", heads))
                for place, axis, index, count in heads:
                    # A line is given in the order it was cut.
                    self.assertGreater(first + place, seen.get((axis, index), -1))
                    seen[axis, index] = first + place
                    written[axis, index] = [next(stretches) for _ in range(count)]
                return len(heads)

            first = done = 0
            for update in run.run_operations():
                if not isinstance(update, Update):
                    continue
                total += len(at_once.cut(run.state, update.motion)[0]) // 12
                given += take(*later.follow(run.state, update.motion, 2.0), first)
                done += 1
                if done % 50 == 0:
                    given += take(*later.settle(), first)
                    first = done
            given += take(*later.settle(), first)
            self.assertEqual([len(b) for b in later.settle()], [0, 0])
        self.assertLess(given, 0.6 * total)
        for heads, values in (at_once.lines(), later.lines()):
            stretches = struct.iter_unpack("<6f", values)
            for axis, index, count in struct.iter_unpack("<3I", heads):
                line = [next(stretches) for _ in range(count)]
                if (axis, index) in written:
                    self.assertEqual(len(line), len(written[axis, index]))
                    for a, b in zip(line, written[axis, index]):
                        self.assertLess(max(abs(p - q) for p, q in zip(a[:2], b[:2])), 0.005)

    def test_a_grid_of_its_own(self):
        made = job(rotary=table())
        setup = made.compile().setups[0]
        with Simulation(**setup.simulation_options(), executable=engine()) as run:
            coarse, fine = run.state.shown(), run.state.shown(run.state.grid["spec"]["cell_size_mm"] / 2)
            self.assertEqual([2 * n for n in coarse.grid["cells"]], fine.grid["cells"])
            self.assertEqual(len(fine.lines()[0]), 12 * sum(fine.grid["rays"]))
            with self.assertRaises(camlib.simulation.ProtocolError):
                run.state.shown(-1)


if __name__ == "__main__":
    unittest.main()
