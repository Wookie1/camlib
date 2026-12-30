"""Where a program begins when it is run again for the next part: the way from where the last run ended to the start,
beside a new blank (src/second_run.rs).

The blank is 10 mm high, and a clamp 30 mm high stands across the straight way back. The holes go round it at Z 12, so
nothing of the program itself comes near it: only its second run goes through. (Every operation but a slot ends over
the whole stock, so what a second run meets is a clamp, or the blank where its first tool is longer than the last.)"""

from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import weakref

import camlib
from camlib import EndPosition, ToolChangeInPlace, ToolChangePosition, ToolSetting
from camlib.export import ExportRefused
from camlib.limits import AvoidArea
from camlib.machine import Box, ToolCalibration, ToolChangeRoute
from camlib.motion import WorkFrame
from camlib.multiaxis_post import where_it_turns
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.post import Chunk, LoweringOptions, post_job, post_job_input
from camlib.posted import PostedRun
from camlib.verification import Prism, Scene
from test_drill_cycles import linuxcnc
from test_machine import model
from test_tapping import tools
from test_tool_change_pose import machine as mill, tools as pair

HOLES = ((45, 8), (45, 30), (5, 30), (5, 8))
START = (45, 8, 12)
CONTACT = camlib.StockContactOptions()


FOOT = PlanarRegion('clamp', (Component(Boundary.polygon(((20, 0), (30, 0), (30, 20), (20, 20)))),))


def clamp(top=30):
    return Scene('set-up', '1', (Prism('clamp', FOOT, 10.5, top),))


def holes(id, tool, places, number=1, depth=4):
    op = camlib.Drilling(
        id,
        tool,
        places,
        depth,
        12,
        retract_z_mm=11,
        feed_mm_min=150,
        retract_feed_mm_min=600,
        spindle_rpm=6000,
        tool_number=number,
        length_register=number,
        coolant='flood',
    )
    return camlib.OperationNode(op, sources=())


def job(operations=None, assemblies=None, clamped=True, start=START, **setup):
    drill, _ = tools()
    checks = camlib.StreamChecks(clamp() if clamped else None, stock_contact=CONTACT)
    setup = {'verification': checks, **setup}
    top = camlib.Setup(
        'top',
        stock=camlib.StockSpec((0, 0, 0), (50, 40, 10), 0.5),
        tools=assemblies or (drill,),
        operations=operations or (holes('holes', drill, HOLES),),
        initial_position_mm=start,
        **setup,
    )
    return camlib.Job('again', '1', (top,))


def modelled(j, machine, **change):
    """The machine with its crash model: the travel and the work offset's error that let the program name X and Y."""
    header = j.compile().setup('top').program_header()
    declared = model(header, machine)
    lengths = {t.id: t.gauge_length_mm for t in header.tools}
    numbers = {t.tool: t.length_register for t in machine.tools}
    x, y, z = header.initial_position_mm
    first = j.setups[0].operations[0].operation.tool.id
    declared = replace(
        declared,
        initial_axes_mm=(x, y, z + lengths[first]),
        tools=tuple(ToolCalibration(t, numbers[t], (), (0, 0, g), (0, 0, g)) for t, g in lengths.items()),
        tool_change_routes={
            t: ToolChangeRoute(
                'synthetic complete indexing enclosure',
                (),
                (Box((-11, -11, -max(lengths.values()) - 1), (11, 11, 1)),),
                ('@tool',),
                (),
            )
            for t in lengths
        },
    )
    return replace(machine, crash_model=replace(declared, **change))


def routes(machine, z):
    """Every change with the spindle sent to machine Z ``z`` first."""
    declared = machine.crash_model
    changed = {t: replace(r, before_index_mm=((None, None, z),)) for t, r in declared.tool_change_routes.items()}
    return replace(machine, crash_model=replace(declared, tool_change_routes=changed))


def second_run(report):
    return [f for f in report['findings'] if f.get('route') == 'second_run']


def refusal(test, j, machine, *statuses, **options):
    """The findings of the second run a release is refused for: those of the Rust post too, which are the same."""
    with test.assertRaises(ExportRefused) as refused:
        j.post_nc('top', machine=machine, **options)
    test.assertEqual(refused.exception.statuses, statuses)
    found = [f for group in refused.exception.findings for f in group['findings']]
    test.assertTrue(found)
    test.assertEqual({f['route'] for f in found}, {'second_run'})
    rust = post_job(post_job_input(j, 'top', machine=machine))
    test.assertFalse(rust['released'])
    test.assertEqual([f for group in rust['findings'] for f in group['findings']], found)
    return found


class DeclaredMachineTest(unittest.TestCase):
    def released(self, j, machine):
        done = j.post_nc('top', machine=machine)
        self.assertEqual((done.findings, done.accepted), ((), ()))
        self.assertEqual(done.machine['status'], 'clear', done.machine)
        self.assertTrue(done.machine['complete'])
        rust = post_job(post_job_input(j, 'top', machine=machine))
        self.assertTrue(rust['released'], rust.get('refused'))
        self.assertEqual(rust['program'], done.text)
        return done

    def test_a_program_that_ends_low_beside_a_tall_clamp_is_refused(self):
        j = job()
        machine = modelled(j, linuxcnc(j))
        (found,) = refusal(self, j, machine, 'violation')
        self.assertEqual((found['kind'], found['bodies']), ('second_run', ['@tool', 'clamp']))
        self.assertIn('runs into fixture clamp', found['detail'])
        self.assertIn('the run before ends with drill5 at work X5 Y8 Z12', found['detail'])
        self.assertIn('From X5 Y8 Z12 to X45 Y8 Z12', found['detail'])
        # The clamp's 30 mm and the tool's 60.
        self.assertIn('Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=...))', found['detail'])
        self.assertIn('a gauge_z_mm above 90 ', found['detail'])
        # Accepting uncertainty does not accept it.
        with self.assertRaises(ExportRefused):
            j.post_nc('top', machine=machine, accept={'uncertain'})

        # Ended where the finding says, and with no clamp in the way, it is clear.
        self.released(job(end_position=EndPosition(gauge_z_mm=90.5)), machine)
        flat = job(clamped=False)
        done = self.released(flat, machine)
        # The program is the same whatever stands there.
        low = j.post_nc('top', machine=machine, accept={'violation'})
        self.assertEqual(low.text, done.text)
        self.assertEqual(second_run(low.machine), [found])

    def test_what_the_end_code_moves_is_followed(self):
        j = job()
        self.released(j, modelled(j, linuxcnc(j), program_end_route_mm=((None, None, 120),)))

    def test_rapids_on_axes_of_their_own_may_go_anywhere_between(self):
        # From (5, 37) back to (45, 18): the straight way passes the clamp's corner (30, 20) at 4.6 mm, and the 5 mm
        # drill clears it. An X that arrives later than Y takes it through.
        places = ((45, 18), (45, 37), (5, 37))
        j = job(operations=(holes('holes', tools()[0], places),), start=(45, 18, 12))
        self.released(j, modelled(j, linuxcnc(j)))
        machine = modelled(j, linuxcnc(j), rapid_mode='axis_independent')
        (found,) = refusal(self, j, machine, 'uncertain')
        self.assertIn('is not shown clear of fixture clamp', found['detail'])
        self.assertIn('each axis at its own rate', found['detail'])

    def test_the_change_to_the_first_tool_is_followed(self):
        drill, spot = pair()
        # The first tool goes round the clamp from its left to its right, the last one ends behind it.
        operations = (holes('spot', spot, HOLES[::-1], 1, 8), holes('drill', drill, HOLES[:2], 2))
        numbers = {spot.id: 1, drill.id: 2}
        table = tuple(
            ToolSetting.for_tool(t, number=numbers[t.id], length_register=numbers[t.id]) for t in (spot, drill)
        )

        def planned(change, start_z):
            return job(operations, (drill, spot), start=(5, 8, start_z), tool_change=change)

        # Changed where the spindle stands: the spot drill, 5 mm shorter, is at Z 17 over X45 Y30.
        stay = planned(ToolChangeInPlace(retract_gauge_z_mm=130), 20)
        machine = modelled(stay, mill({}, mode='preserve_spindle', tool_table=table))
        (hit,) = refusal(self, stay, machine, 'violation')
        self.assertEqual(hit['bodies'], ['@tool', 'clamp'])
        self.assertIn('the change puts drill3 at work X45 Y30 Z17', hit['detail'])

        # A changer that takes Z home first: from there the way is over everything.
        home = planned(ToolChangePosition(gauge_z_mm=130), 130 - spot.gauge_length_mm)
        settings = dict(tool_change_home_z_mm=130, work_to_machine=WorkFrame())
        machine = modelled(home, mill({}, mode='z_home', tool_table=table, **settings))
        self.released(home, routes(machine, 130))

    def test_a_change_to_the_tool_in_the_spindle_may_be_skipped(self):
        drill, _ = tools()
        j = job(start=(45, 8, 70), tool_change=ToolChangePosition(gauge_z_mm=130))
        table = (ToolSetting.for_tool(drill, number=1, length_register=1),)
        settings = dict(tool_change_home_z_mm=130, work_to_machine=WorkFrame())
        machine = routes(modelled(j, mill({}, mode='z_home', tool_table=table, **settings)), 130)
        (found,) = refusal(self, j, machine, 'uncertain')
        self.assertIn('a control that skips the change to a tool it already has in the spindle', found['detail'])
        done = j.post_nc('top', machine=machine, accept={'uncertain'})
        self.assertEqual(done.accepted, ('uncertain',))

    def test_avoid_areas_are_in_the_way_too(self):
        j = job(clamped=False, avoid=(AvoidArea(FOOT, 25),))
        (found,) = refusal(self, j, modelled(j, linuxcnc(j)), 'violation')
        self.assertEqual(found['bodies'], ['@tool', 'avoid_area_1'])

    def test_a_longer_first_tool_changed_in_place_is_in_the_next_blank(self):
        drill, spot = pair()
        operations = (holes('drill', drill, HOLES[:2], 1), holes('spot', spot, HOLES[2:], 2))
        table = tuple(ToolSetting.for_tool(t, number=n, length_register=n) for n, t in ((1, drill), (2, spot)))
        stay = job(operations, (drill, spot), clamped=False, tool_change=ToolChangeInPlace(retract_gauge_z_mm=130))
        machine = modelled(stay, mill({}, mode='preserve_spindle', tool_table=table))
        found = refusal(self, stay, machine, 'uncertain', 'violation')
        # The spot drill ends at Z 12 over a blank of 10; the drill is 5 mm longer.
        (hit,) = [f for f in found if f['status'] == 'violation']
        self.assertEqual(hit['bodies'], ['@tool', '@stock'])
        self.assertIn('the change puts drill5 at work X5 Y8 Z7', hit['detail'])
        self.assertIn('runs into the next blank', hit['detail'])
        self.assertTrue(all('@index' in f['bodies'] for f in found if f is not hit), found)


class UndeclaredMachineTest(unittest.TestCase):
    ACCEPT = {'unchecked_machine'}

    def found(self, j, machine):
        """What the report of an accepted, unchecked machine says of the second run: the Rust post's says the same."""
        done = j.post_nc('top', machine=machine, accept=self.ACCEPT)
        self.assertEqual((done.findings, done.accepted), ((), ('unchecked_machine',)))
        self.assertEqual(done.machine['status'], 'unchecked_machine')
        self.assertEqual(done.machine['findings'][0]['kind'], 'unchecked_machine')
        rust = post_job(post_job_input(j, 'top', machine=machine, accept=tuple(self.ACCEPT)))
        self.assertEqual(rust['machine'], json.loads(json.dumps(done.machine)))
        self.assertEqual(done.machine['findings'][1:], second_run(done.machine))
        return done.machine['findings'][1:]

    def test_it_is_told_with_the_unchecked_machine_and_refuses_nothing_more(self):
        j = job()
        (found,) = self.found(j, linuxcnc(j))
        self.assertEqual((found['status'], found['bodies']), ('unchecked_machine', ['@tool', 'clamp']))
        # No travel is declared, so X and Y are not named before the tool goes down: it goes down where the last run
        # ended, and through the clamp from there. Ending higher does not help; ending over the start does.
        self.assertIn('From X5 Y8 Z11 to X45 Y8 Z11', found['detail'])
        self.assertIn('xy_mm=(45, 8)', found['detail'])
        self.assertEqual(len(self.found(job(end_position=EndPosition(gauge_z_mm=95)), linuxcnc(j))), 1)
        self.assertEqual(self.found(job(end_position=EndPosition(gauge_z_mm=95, xy_mm=(45, 8))), linuxcnc(j)), [])
        self.assertEqual(self.found(job(clamped=False), linuxcnc(j)), [])
        # Without the acceptance the refusal has it as well, under the one status.
        with self.assertRaises(ExportRefused) as refused:
            j.post_nc('top', machine=linuxcnc(j))
        self.assertEqual(refused.exception.statuses, ('unchecked_machine',))
        self.assertIn(found, [f for group in refused.exception.findings for f in group['findings']])

    def test_a_saved_program_keeps_its_avoid_areas(self):
        j = job(clamped=False, avoid=(AvoidArea(FOOT, 25),))
        with TemporaryDirectory() as folder:
            with j.post('top', machine=linuxcnc(j)) as run:
                report = run.check_machine()
                self.assertEqual([f['bodies'][1] for f in second_run(report)], ['avoid_area_1'])
                saved = run.save(Path(folder) / 'saved')
            with PostedRun.open(saved) as reopened:
                self.assertEqual(reopened.check_machine(), report)

    def test_a_beam_table_and_a_lathe_are_not_followed(self):
        import test_thermal
        import test_turning

        plasma = test_thermal.job()
        machine = replace(
            linuxcnc(job()),
            tools=test_thermal.table(plasma),
            dialect=camlib.GCodeDialect(beam_s_max=1, height_control_word='P2', dwell_max_s=1e5).with_commands(
                height_control_on='M63', height_control_off='M62'
            ),
        )
        chords = LoweringOptions(native_arcs=True)
        done = plasma.post_nc('sheet', machine=machine, accept=self.ACCEPT, lowering=chords)
        self.assertEqual(len(done.machine['findings']), 1)
        plan = test_turning.job().plan()
        with plan.job.post('lathe', machine=test_turning.lathe(plan)) as run:
            self.assertEqual(len(run.check_machine()['findings']), 1)


class HeldPrograms(unittest.TestCase):
    """A program of a quarter of a million blocks is hundreds of megabytes: no more of it is held than is used."""

    def test_a_program_not_taken_is_let_go_of_before_the_next_is_written(self):
        class Program:
            pass

        alive, written = [], []

        def write(place):
            self.assertEqual([program() for program in alive], [None] * len(alive))
            made = Program()
            made.place = place
            alive.append(weakref.ref(made))
            written.append(place)
            return made

        # Each meets something by its turn, but the third.
        chosen = where_it_turns(write(None), ("a", "b", "c"), write, lambda at: (at.place != "b", True))
        self.assertEqual((chosen.place, written), ("b", [None, "a", "b"]))
        alive.clear()
        self.assertEqual(where_it_turns(write(None), ("a",), write, lambda at: (True, True)).place, "none")
        # One that meets something, not by its turn, is kept: the first such is taken when none is clear.
        alive.clear()
        written.clear()
        kept = where_it_turns(write(None), (), write, lambda at: (True, False))
        self.assertEqual((kept.place, written), (None, [None]))

    def test_a_checked_record_keeps_its_bytes_alone(self):
        chunk = Chunk(b'{"lines": [{"text": "G0 X1"}, {"text": "M30"}]}')
        self.assertEqual(chunk.text, "G0 X1\nM30\n")
        self.assertEqual(set(vars(chunk)), {"raw", "text"})


if __name__ == '__main__':
    unittest.main()
