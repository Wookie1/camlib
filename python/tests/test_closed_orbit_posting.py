"""Closed orbits (full circles) post at coarse controller precision (#58).

An earlier block's word choice can move the decoded start of a full circle
off its rounded source start. The circle must still close exactly: written
natively, its end word repeats the decoded start (start and end radii then
identical); lowered to lines, its last chord ends at that same start.
"""

from dataclasses import replace
import math
import unittest

from camlib.motion import Arc, Helix, Line, Motion
from camlib.post import GCodePost, LoweringOptions, post_program
from camlib.postprocessor import GCodeDecoder
from test_post import fixture

# An arc whose 3-decimal words exist only with a moved end: its end rounds to
# (7.146, -1.729) alone, but no radius-consistent words end there. The full orbit that follows (same circle, as adaptive
# clearing does) then starts off its own rounded source start.
CENTER = (7.5, 0.0, 3.0)
ARC_START = (5.736, 0.053, 3.0)
ORBIT_START = (7.146189078076751, -1.728965827171787, 3.0)
ROUNDED_START = (7.146, -1.729)


def orbit_program():
    p, m = fixture()
    events = list(p.events)
    i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
    events[i : i + 1] = [
        Motion(1, 'pocket', 't1', Line((5, 0, 3), ARC_START), 1200),
        Motion(2, 'pocket', 't1', Arc(ARC_START, ORBIT_START, CENTER, 1.3989821295774763), 1200),
        Motion(3, 'pocket', 't1', Arc(ORBIT_START, ORBIT_START, CENTER, math.tau), 1200),
        Motion(4, 'pocket', 't1', Line(ORBIT_START, (5, 0, 3)), 1200),
    ]
    return replace(p, events=tuple(events)), replace(m, decimals=3, tolerance_mm=0.01)


def posted(program, machine, lowering):
    return [c for c in post_program(program, machine=machine, lowering=lowering)]


def motions(chunks):
    return [mv for c in chunks for mv in c.motions]


class ClosedOrbitPosting(unittest.TestCase):
    def test_native_full_circle_repeats_the_decoded_start(self):
        program, machine = orbit_program()
        moves = motions(posted(program, machine, LoweringOptions(native_arcs=True)))
        arcs = [mv.curve for mv in moves if isinstance(mv.curve, Arc)]
        self.assertEqual(len(arcs), 2, 'both curves are native blocks')
        moved = arcs[0].end[:2]
        self.assertNotEqual(moved, ROUNDED_START, 'the first arc moved its end word')
        orbit = arcs[1]
        self.assertEqual(orbit.start[:2], moved)
        self.assertEqual(orbit.end, orbit.start)
        self.assertAlmostEqual(orbit.sweep_rad, math.tau)

    def test_split_native_full_circle_closes_at_the_decoded_start(self):
        program, machine = orbit_program()
        # A max_sweep_rad=pi machine splits the full-turn orbit into two native
        # 180-degree blocks while locking the closing block's in-plane end to
        # the moved decoded start of the orbit.
        moves = motions(posted(program, replace(machine, max_sweep_rad=math.pi), LoweringOptions(native_arcs=True)))
        arcs = [mv.curve for mv in moves if isinstance(mv.curve, Arc)]
        self.assertEqual(len(arcs), 3, 'lead arc plus two 180-degree orbit halves')
        moved = arcs[0].end[:2]
        self.assertNotEqual(moved, ROUNDED_START, 'the first arc moved its end word')
        first_half, second_half = arcs[1], arcs[2]
        self.assertEqual(first_half.start[:2], moved)
        self.assertEqual(second_half.start, first_half.end)
        self.assertEqual(second_half.end[:2], moved)
        self.assertLessEqual(abs(first_half.sweep_rad), math.pi + 1e-12)
        self.assertLessEqual(abs(second_half.sweep_rad), math.pi + 1e-12)
        self.assertAlmostEqual(first_half.sweep_rad + second_half.sweep_rad, math.tau, places=6)

    def test_a_post_with_its_own_number_format_keeps_the_lines_where_halves_would_not_agree(self):
        """A full circle about a centre between two output steps: in one block its ends agree however they round, in
        two halves they only do with searched words. A post that writes its own numbers does no search."""

        class OwnNumbers(GCodePost):
            def word(self, address, value, *, dimensional=True):
                return super().word(address, value, dimensional=dimensional)

        program, machine = orbit_program()
        machine = replace(machine, max_sweep_rad=math.pi, dialect=replace(machine.dialect, radius_tolerance_mm=0.0))
        center = (7.5004, 0.0003, 3.0)
        start = (center[0] + 1.7648 * math.cos(1.1), center[1] + 1.7648 * math.sin(1.1), 3.0)
        events = list(program.events)
        i = next(k for k, e in enumerate(events) if isinstance(e, Motion))
        events[i : i + 4] = [
            Motion(1, 'pocket', 't1', Line((5, 0, 3), start), 1200),
            Motion(2, 'pocket', 't1', Arc(start, start, center, math.tau), 1200),
            Motion(3, 'pocket', 't1', Line(start, (5, 0, 3)), 1200),
        ]
        program = replace(program, events=tuple(events))
        arcs = {}
        for post in (GCodePost, OwnNumbers):
            chunks = post_program(
                program,
                machine=machine,
                post=post,
                decoder=GCodeDecoder,
                lowering=LoweringOptions(native_arcs=True),
            )
            moves = motions(list(chunks))
            arcs[post] = sum(isinstance(mv.curve, Arc) for mv in moves)
            self.assertEqual(moves[-2].curve.end[:2], moves[0].curve.end[:2], 'the circle closes')
        self.assertEqual(arcs, {GCodePost: 2, OwnNumbers: 0})

    def test_lowered_full_circle_closes_at_the_decoded_start(self):
        program, machine = orbit_program()
        # The machine takes the first arc natively (moved end) but does not take
        # helices, so only the closed full-turn helix orbit is lowered: its
        # chords must end on the moved start, not on the orbit's own rounded
        # source start.
        events = list(program.events)
        orbit_i = next(
            i for i, e in enumerate(events) if isinstance(e, Motion) and isinstance(e.curve, Arc) and e.id == 3
        )
        events[orbit_i] = Motion(
            3,
            'pocket',
            't1',
            Helix(ORBIT_START, (ORBIT_START[0], ORBIT_START[1], 2.5), CENTER, math.tau),
            1200,
        )
        events[orbit_i + 1] = Motion(4, 'pocket', 't1', Line((ORBIT_START[0], ORBIT_START[1], 2.5), (5, 0, 2.5)), 1200)
        helical_program = replace(program, events=tuple(events))
        moves = motions(posted(helical_program, replace(machine, helices=False), LoweringOptions(native_arcs=True)))
        kinds = [type(mv.curve) for mv in moves]
        self.assertEqual(kinds.count(Arc), 1)
        first = kinds.index(Arc)
        moved = moves[first].curve.end[:2]
        self.assertNotEqual(moved, ROUNDED_START, 'the first arc moved its end word')
        chords = [mv.curve for mv in moves[first + 1 : -1]]
        self.assertGreater(len(chords), 8)
        self.assertTrue(all(isinstance(c, Line) for c in chords))
        self.assertEqual(chords[0].start[:2], moved)
        self.assertEqual(chords[-1].end[:2], moved)

    def test_adaptive_orbits_post_at_three_decimals(self):
        """The adaptive pocket that found #58 (then cleared with orbits): every arc stays one native block."""
        from camlib.jobs import Job, Setup
        from camlib.post import Machine, ToolSetting
        from camlib.postprocessor import GCodeDialect
        from support.adaptive_pocket import adaptive_job

        c = adaptive_job()
        tool = c["tools"][0]
        setup = Setup("top", c["stock"], c["tools"], c["operations"], c["initial_position_mm"])
        job = Job("adaptive-orbits", c["revision"], (setup,))
        machine = Machine(
            "3-decimal mill",
            (ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=c["initial_position_mm"]),),
            dialect=GCodeDialect.linuxcnc(),
            output_units="mm",
            decimals=3,
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            planes=("xy", "xz", "yz"),
            arcs=True,
            helices=True,
            max_sweep_rad=math.tau,
            max_tool_number=99999,
            max_length_register=99999,
            tool_changes=True,
            flood=True,
            mist=True,
            tool_change_position_mode="table",
            rapid_mm_min=6000,
        )
        coarse = job.post_nc(
            "top", machine=machine, lowering=LoweringOptions(native_arcs=True), accept={"unchecked_machine"}
        ).text
        fine = job.post_nc(
            "top",
            machine=replace(machine, decimals=6),
            lowering=LoweringOptions(native_arcs=True),
            accept={"unchecked_machine"},
        ).text
        # Same blocks as at 6 decimals: no arc had to be lowered to chords.
        self.assertEqual(len(coarse.splitlines()), len(fine.splitlines()))


if __name__ == "__main__":
    unittest.main()
