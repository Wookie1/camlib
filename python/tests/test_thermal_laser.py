"""Laser cutting through the Python API (#305): power and feed per feature,
feed and power ramps at corners, fly cutting. Every program is posted for the
two controllers whose documentation covers a power change on the move, GRBL
1.1 (laser mode) and LinuxCNC 2.9 (M67), and its text is then run here by the
rules of those documents alone, without camlib's decoder: what the beam cut, at
what power and feed, is compared with the drawn geometry."""

import json
import math
import re
import struct
import unittest

import camlib
from camlib.dynamics import MotionPolicy
from camlib.motion import Beam, BeamPower, Motion
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.playback import Cursor, Player
from camlib.post import (
    Chunk,
    GCodeDialect,
    GCodePost,
    LoweringOptions,
    Machine,
    post_events,
    post_job,
    post_job_input,
)
from camlib.posted import OperationEvents
from camlib.simulation import OperationUpdate, Simulation, SimulationError

from test_drill_cycles import example
from test_thermal import circle
from test_thermal_mark import DECLARED, setting

THICKNESS = 1
SHEET = (120, 80)
CELL = 0.25
RAMP = dict(distance_mm=6, feed_percent=40, power="speed", steps=4, min_angle_deg=60)


def rect(x0, y0, x1, y1):
    return Boundary.polygon(((x0, y0), (x1, y0), (x1, y1), (x0, y1)))


def head(kerf=0.2, **limits):
    limits = limits or dict(power_range_percent=(5, 100), feed_range_mm_min=(200, 12000))
    return camlib.LaserHead(
        "laser", kerf_width=kerf, nozzle_diameter=3, nozzle_length=15, body_diameter=25, body_length=80, **limits
    )


def offset(tool):
    """The kerf path's distance from a drawn edge: half the kerf and half of
    ``boundary_tolerance_mm``."""
    return tool.cutter.diameter_mm / 2 + 0.005


CORNERS = tuple((30 + 12 * (k % 4), 25 + 12 * (k // 4)) for k in range(12))


def grid():
    """Twelve 6 mm squares in a plate."""
    holes = tuple(rect(x, y, x + 6, y + 6) for x, y in CORNERS)
    return PlanarRegion("grid", (Component(rect(20, 15, 90, 65), holes),), 0)


def edges(tool):
    """The kerf path of every square: four edges each, corner to corner."""
    out = []
    o = offset(tool)
    for x, y in CORNERS:
        a, b, c, d = x + o, y + o, x + 6 - o, y + 6 - o
        out += [((a, b), (c, b)), ((a, d), (c, d)), ((a, b), (a, d)), ((c, b), (c, d))]
    return out


def job(parts, tool=None, *, feed=6000, power=80, before=(), **cut):
    tool = tool or head()
    values = dict(lead_in=camlib.Lead(1, 1), lead_out=camlib.Lead(0.5, 1), pierce_delay_s=0)
    values.update(cut)
    op = camlib.ThermalCut("cut", tool, parts, feed, 1, power_percent=power, tool_number=1, length_register=1, **values)
    setup = camlib.Setup(
        "sheet",
        stock=camlib.StockSpec((0, 0, 0), (*SHEET, THICKNESS), CELL),
        tools=(tool,),
        operations=(*before, op),
        initial_position_mm=(0, 0, 20),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    )
    return camlib.Job("laser", "1", (setup,))


def grbl(j, **changes):
    module = example("grbl_post")
    tool = j.setups[0].tools[0]
    machine = module.define_machine(
        "GRBL laser",
        setting(j, tool),
        **{
            **dict(
                work_offset_machine_mm=(0, 0, 0),
                initial_machine_mm=(0, 0, 20),
                beam_s_max=1000,
                output_units="mm",
                decimals=6,
                max_feed_mm_min=12000,
                max_spindle_rpm=1000,
                rapid_mm_min=12000,
                flood=False,
                mist=False,
            ),
            **changes,
        },
    )
    return module, dict(
        machine=machine,
        post=module.GrblPost,
        decoder=module.GrblDecoder,
        lowering=LoweringOptions(chord_tolerance_mm=0.001),
    )


ANALOG = dict(
    beam_s_max=100,
    beam_power_moving="analog_output",
    beam_power_output=0,
    beam_power_output_max=10,
    beam_power_delay_s=0.001,
)


def table(j, dialect, **changes):
    tool = j.setups[0].tools[0]
    values = dict(DECLARED, tool_change_position_mode="preserve_tip", flood=False, mist=False, **changes)
    return dict(
        machine=Machine("laser table", (setting(j, tool),), dialect=dialect, **values),
        lowering=LoweringOptions(native_arcs=True),
    )


def linuxcnc(j, **changes):
    return table(j, GCodeDialect.linuxcnc(**ANALOG), **changes)


def definition(j):
    """The cut as the engine gets it."""
    op = j.setups[0].operations[0]
    return getattr(op, "operation", op).to_dict()


def text(j, options):
    return j.post_nc("sheet", accept={"unchecked_machine"}, **options).text.splitlines()


_WORD = re.compile(r"([A-Z])(-?[0-9.]+)")


class Controller:
    """What a program makes the beam do, by the controllers' documents:

    - GRBL 1.1 laser mode ("Laser Mode Operation"): S is the power, from the
      block it is in on; the laser is on only in G1, G2 or G3 with M3 or M4;
      S0 turns it off "for the duration of that motion and future motions
      until set greater than zero". gcode.c step 4: S on a block without a
      move empties the planner, so the machine stops.
    - LinuxCNC 2.9: M67 E Q "will happen at the beginning of the next motion
      command"; M68 "immediately"; the spindle word enables the laser.

    ``moves``: (start, end, G word, feed, power in percent) of every move."""

    def __init__(self, lines, *, s_max=None, q_max=None):
        self.moves = []
        self.stops = []
        mode, on, s, q, queued, feed = None, False, 0.0, 0.0, None, None
        pos = {"X": 0.0, "Y": 0.0, "Z": 20.0}
        for line in lines:
            words = _WORD.findall(line.split(";")[0])
            values = {k: float(v) for k, v in words if k not in "GM"}
            codes = {k + v for k, v in words if k in "GM"}
            axes = {k: values[k] for k in "XYZ" if k in values}
            if "M67" in codes:
                queued = values["Q"]
            if "M68" in codes:
                q = values["Q"]
            if "S" in values and not codes & {"M3", "M4"} and not axes and on:
                self.stops.append(line)
            s = values.get("S", s)
            feed = values.get("F", feed)
            if codes & {"M3", "M4"}:
                on = True
            if "M5" in codes:
                on = False
            mode = next((c for c in codes if c in ("G0", "G1", "G2", "G3")), mode)
            if not axes or codes & {"G43", "G92.1", "G49"}:
                continue
            start = (pos["X"], pos["Y"])
            pos.update(axes)
            if queued is not None:
                q, queued = queued, None
            power = 0.0
            if on and mode != "G0":
                power = s / s_max * 100 if q_max is None else q / q_max * 100
            self.moves.append((start, (pos["X"], pos["Y"]), mode, None if mode == "G0" else feed, power))

    def lit(self):
        return [m for m in self.moves if m[4] > 0]


def near(p, q, tolerance=2e-3):
    return math.dist(p, q) <= tolerance


class FlyCutPostsTest(unittest.TestCase):
    def cut(self, tool=None, feed=6000, **options):
        fly = camlib.FlyCut(acceleration_mm_s2=2000)
        return job(grid(), tool, feed=feed, fly_cut=fly, **options)

    def assert_sweeps(self, controller, tool, feed, run_mm):
        """The beam was on over every edge of every hole, from its first point
        to its last, at the cut's power and feed, and over nothing else in the
        plate; and the head was at speed for all of it."""
        inside = [
            m for m in controller.lit() if all(20 < p[0] < 90 and 15 < p[1] < 65 for p in m[:2])
        ]  # the outline's kerf and leads lie outside the plate
        self.assertEqual(len(inside), 48)
        for a, b in edges(tool):
            found = [m for m in inside if near(m[0], a) and near(m[1], b) or near(m[0], b) and near(m[1], a)]
            self.assertEqual(len(found), 1, (a, b))
        for m in inside:
            self.assertEqual(m[2], "G1")
            self.assertAlmostEqual(m[3], feed, 3)
            self.assertAlmostEqual(m[4], 80, 2)
        # Dark runs are fed at the same feed, never a rapid (GRBL and LinuxCNC
        # both change speed for one), and each sweep has its run-up and
        # run-out.
        moves = controller.moves
        for k, m in enumerate(moves):
            if m not in inside:
                continue
            for other in (moves[k - 1], moves[k + 1]):
                self.assertEqual((other[2], other[4]), ("G1", 0), other)
                self.assertAlmostEqual(other[3], feed, 3)
            if moves[k - 2][2] == "G0":
                self.assertAlmostEqual(math.dist(*moves[k - 1][:2]), run_mm, 3)
            if moves[k + 2][2] == "G0":
                self.assertAlmostEqual(math.dist(*moves[k + 1][:2]), run_mm, 3)
        self.assertEqual(sum(moves[k - 2][2] == "G0" for k, m in enumerate(moves) if m in inside), 14)

    def test_grbl_switches_the_laser_with_the_s_word_of_each_move(self):
        tool = head()
        j = self.cut(tool)
        module, options = grbl(j)
        lines = text(j, options)
        controller = Controller(lines, s_max=1000)
        # 100 mm/s at 2000 mm/s^2: 100^2 / 4000 = 2.5 mm.
        self.assert_sweeps(controller, tool, 6000, 2.5)
        self.assertEqual(controller.stops, [])
        # Armed dark once per sweep, and off after it.
        self.assertEqual(lines.count("M4 S0"), 14)
        self.assertEqual(lines.count("M4 S800"), 1)  # the outline's pierce
        self.assertEqual(lines.count("M5"), 1 + 14 + 1)  # the header's, each sweep's, the outline's
        self.assertTrue(all(len(line) < 80 for line in lines))
        # The S word is written where the power changes, and only there.
        moving = [line for line in lines if line.startswith("G1 ")]
        self.assertEqual(sum(" S" in line for line in moving), 2 * 48)

    def test_linuxcnc_switches_an_output_in_step_with_the_motion(self):
        tool = head()
        # One servo period of 1 ms at 600 mm/min is 0.01 mm, the machine's
        # tolerance.
        j = self.cut(tool, feed=600)
        lines = text(j, linuxcnc(j))
        self.assert_sweeps(Controller(lines, q_max=10), tool, 600, 10**2 / 4000)
        self.assertIn("G61", lines[:16])
        self.assertNotIn("G61.1", lines)
        self.assertEqual(lines.count("M68 E0 Q0"), 14)
        self.assertEqual(lines.count("M67 E0 Q8"), 48)
        self.assertEqual(lines.count("M3 S100"), 15)
        # Each queued change is followed by its move: without one it would
        # not happen.
        for line, after in zip(lines, lines[1:]):
            if line.startswith("M67"):
                self.assertTrue(after.startswith("G1 "), after)

    def test_a_switch_later_than_the_tolerance_is_refused_with_the_feed_that_is_not(self):
        j = self.cut(feed=3000)
        # 50 mm/s for 1 ms: 0.05 mm.
        with self.assertRaisesRegex(SimulationError, r"0\.0500 mm away.*lower the feed.* to 600 mm/min"):
            text(j, linuxcnc(j))
        # Accepted where the owner declares that accuracy.
        text(j, linuxcnc(j, tolerance_mm=0.06))

    def test_the_posted_program_cuts_the_slugs_out_of_the_sheet(self):
        tool = head(1.0)
        j = self.cut(tool)
        _, options = grbl(j)
        with j.post("sheet", **options) as run:
            run.wait()
            player = Player(run)
            player.seek(Cursor(run.status()["available"]))
            heights = player.state.heights.tobytes()

        def cell(x, y):
            index = int(y / CELL) * round(SHEET[0] / CELL) + int(x / CELL)
            return struct.unpack_from("<dd", heights, 16 * index)

        lo, hi = offset(tool), 6 - offset(tool)
        for x, y in CORNERS:
            for n in range(13):
                t = lo + (hi - lo) * n / 12
                for p in ((t, lo), (t, hi), (lo, t), (hi, t)):
                    self.assertEqual(cell(x + p[0], y + p[1])[1], 0, (x, y, p))
            self.assertEqual(cell(x + 3, y + 3), (THICKNESS, THICKNESS))  # the slug
            self.assertEqual(cell(x - 3, y + 3), (THICKNESS, THICKNESS))  # the web

    def test_a_post_that_switches_wrongly_is_refused(self):
        j = self.cut()
        module, options = grbl(j)

        class Alone(module.GrblPost):
            """S on a block of its own: GRBL would stop."""

            def on_beam_power(self, event):
                if getattr(self, "_beam_on", False):
                    self.emit(f"S{event.power_percent * 10:g}")
                else:
                    super().on_beam_power(event)

        class Forgets(module.GrblPost):
            """The beam stays as it was."""

            def on_motion(self, motion):
                self._pending_beam_power = None
                super().on_motion(motion)

        class TooLow(module.GrblPost):
            def on_beam_power(self, event):
                super().on_beam_power(BeamPower(event.power_percent * 0.9))

        class Rapids(module.GrblPost):
            """The webs at the rapid: the head changes speed over each."""

            def on_motion(self, motion):
                super().on_motion(motion)
                if motion.kind == "rapid" and motion.feed_mm_min is not None:
                    line = self._lines.pop()
                    self._lines.append(re.sub(r" F[0-9.]+| S0$", "", line.replace("G1", "G0")))

        for post, message in (
            (Alone, "unused/unsupported NC words"),
            (Forgets, "must be written in this move's block"),
            (TooLow, "at the planned power"),
            (Rapids, ""),
        ):
            with self.subTest(post=post.__name__), self.assertRaisesRegex(Exception, message):
                text(j, {**options, "post": post})

        # On LinuxCNC: the immediate output in place of the queued one.
        j = self.cut(feed=600)
        options = linuxcnc(j)

        class Immediate(GCodePost):
            def on_beam_power(self, event):
                super().on_beam_power(event)
                self._lines = [line.replace("M67", "M68") for line in self._lines]

        with self.assertRaisesRegex(Exception, "only with the beam off"):
            text(j, {**options, "post": Immediate})

    def test_controllers_that_document_no_such_change_refuse_by_name(self):
        j = self.cut()
        plain = table(j, GCodeDialect(beam_s_max=100))
        with self.assertRaisesRegex(SimulationError, "(?s)changes on the move.*beam_power_moving"):
            text(j, plain)
        q = example("qtplasmac_post")
        machine = q.define_machine("table", setting(j, j.setups[0].tools[0]), **DECLARED)
        options = dict(post=q.QtPlasmaCPost, decoder=q.QtPlasmaCDecoder, lowering=LoweringOptions(native_arcs=True))
        with self.assertRaisesRegex(SimulationError, "beam_power_moving"):
            text(j, dict(options, machine=machine))
        # And a plasma controller takes no cutting power from the program.
        with self.assertRaisesRegex(SimulationError, "80 % power, and QtPlasmaC takes no power"):
            text(job(grid()), dict(options, machine=machine))

    def test_feed_scheduling_would_change_the_speed_the_power_belongs_to(self):
        j = self.cut()
        policy = MotionPolicy(tangential_accel_mm_s2=1000, rapid_feed_mm_min=6000)
        dialect = GCodeDialect(beam_s_max=100, beam_power_moving="speed_word").with_commands(exact_stop="G61")
        options = table(j, dialect, motion_policy=policy, schedule_post_feeds=True)
        with self.assertRaisesRegex(SimulationError, "schedule_post_feeds"):
            text(j, options)

    def test_the_checked_chunks_say_what_the_program_does(self):
        # A change read in its move's block is in the retained record with the
        # move, in that order.
        j = self.cut()
        _, options = grbl(j)
        setup = j.compile().setup("sheet")
        source = OperationEvents(Simulation(**setup.simulation_options(None)), reuse_active_tool=True)
        try:
            chunks = list(post_events(setup.program_header(), source, **options))
        finally:
            source.close()
        events = [e for chunk in chunks for e in Chunk(chunk.raw).events]
        self.assertEqual(events, [e for chunk in chunks for e in chunk.events])
        changes = [k for k, e in enumerate(events) if isinstance(e, BeamPower)]
        self.assertEqual(len(changes), 14 + 2 * 48)
        for k in changes:
            self.assertIsInstance(events[k + 1], Motion)
        self.assertEqual(sum(e == Beam(0) for e in events), 15)


class CornerRampPostsTest(unittest.TestCase):
    OUTLINE = (20, 20, 60, 45)

    def cut(self, tool, **ramp):
        parts = PlanarRegion("plate", (Component(rect(*self.OUTLINE), ()),), 0)
        return job(parts, tool, feed=3000, corner_ramp=camlib.CornerRamp(**{**RAMP, **ramp}))

    def assert_profile(self, controller, tool, level):
        """The power and feed at every point of the outline's kerf path, by
        its distance along the path to the nearest corner's arc."""
        x0, y0, x1, y1 = self.OUTLINE
        o = offset(tool)

        def off(p):
            dx, dy = max(x0 - p[0], 0, p[0] - x1), max(y0 - p[1], 0, p[1] - y1)
            return abs(math.hypot(dx, dy) - o)

        lengths = [0.0] * 5
        for start, end, mode, feed, power in controller.lit():
            if off(start) > 1e-4 or off(end) > 1e-4:
                # A lead: at the cut's own.
                self.assertAlmostEqual(power, 80, 2)
                self.assertAlmostEqual(feed, 3000, 3)
                continue
            x, y = (start[0] + end[0]) / 2, (start[1] + end[1]) / 2
            away = min(x - x0, x1 - x) if x0 < x < x1 else min(y - y0, y1 - y) if y0 < y < y1 else 0
            step = int(away / 1.5) if away < 6 else 4
            share = (0.4, 0.55, 0.7, 0.85, 1)[step]
            self.assertAlmostEqual(feed, 3000 * share, 2, (start, end))
            self.assertAlmostEqual(power, 80 * level[step], 2, (start, end))
            if away:
                lengths[step] += math.dist(start, end)
        for own in lengths[:4]:
            self.assertAlmostEqual(own, 12, 2)
        self.assertAlmostEqual(lengths[4], 130 - 48, 2)

    def test_both_controllers_run_the_declared_profile(self):
        for power, level in (("speed", (0.4, 0.55, 0.7, 0.85, 1)), (20, (0.2, 0.4, 0.6, 0.8, 1))):
            with self.subTest(power=power):
                tool = head()
                j = self.cut(tool, power=power)
                _, options = grbl(j)
                controller = Controller(text(j, options), s_max=1000)
                self.assert_profile(controller, tool, level)
                self.assertEqual(controller.stops, [])
                # A step's power stays on, so no delay of an output is held
                # against it: only a beam switched on or off is.
                self.assert_profile(Controller(text(j, linuxcnc(j, decimals=6)), q_max=10), tool, level)

    def test_it_is_refused_where_no_ramp_is_documented_and_reported_where_it_runs(self):
        j = self.cut(head())
        with self.assertRaisesRegex(SimulationError, "(?s)corner_ramp.*beam_power_moving"):
            text(j, table(j, GCodeDialect(beam_s_max=100)))
        with j.regenerate() as run:
            reports = [
                item.update.report
                for item in run
                if isinstance(item.update, OperationUpdate) and item.update.stage == "end"
            ]
        self.assertEqual(reports[0]["corner_ramps"], 4)
        with self.assertRaisesRegex(ValueError, '"speed" or the percentage'):
            camlib.CornerRamp(**{**RAMP, "power": "linear"}).to_dict()


class CutFeaturePostsTest(unittest.TestCase):
    HOLES = (circle((35, 40), 6), rect(50, 30, 64, 44))
    FEATURES = (
        camlib.CutFeature(((0, 1),), power_percent=45, feed_mm_min=1200),
        camlib.CutFeature(((0, None),), power_percent=60, feed_mm_min=2000),
    )

    def cut(self, tool=None, **options):
        parts = PlanarRegion("plate", (Component(rect(20, 20, 100, 60), self.HOLES),), 0)
        return job(parts, tool, feed=3000, **{"features": self.FEATURES, **options})

    def test_every_post_that_writes_power_writes_each_features_own(self):
        j = self.cut()
        programs = {
            "grbl": (text(j, grbl(j)[1]), dict(s_max=1000)),
            "linuxcnc output": (text(j, linuxcnc(j)), dict(q_max=10)),
            "spindle word": (text(j, table(j, GCodeDialect.linuxcnc(beam_s_max=100))), dict(s_max=100)),
        }
        for name, (lines, scale) in programs.items():
            with self.subTest(name):
                seen = set()
                for start, end, _, feed, power in Controller(lines, **scale).lit():
                    x, y = (start[0] + end[0]) / 2, (start[1] + end[1]) / 2
                    if math.dist((x, y), (35, 40)) < 6:
                        expected = (80, 3000)
                    elif 50 < x < 64 and 30 < y < 44:
                        expected = (45, 1200)
                    else:
                        expected = (60, 2000)
                    self.assertAlmostEqual(power, expected[0], 2)
                    self.assertAlmostEqual(feed, expected[1], 3)
                    seen.add(expected)
                self.assertEqual(len(seen), 3)

    def test_values_are_declared_and_held_to_the_heads_limits(self):
        def planned(j):
            with j.regenerate() as run:
                for _ in run:
                    pass

        planned(self.cut())
        with self.assertRaises(TypeError):
            camlib.CutFeature(((0, 1),), power_percent=45)
        low = camlib.CutFeature(((0, 1),), power_percent=4, feed_mm_min=1200)
        with self.assertRaisesRegex(SimulationError, r"cut: features\[0\]: power 4 % is outside .* 5 to 100 %"):
            planned(self.cut(features=(low,)))
        fast = camlib.CutFeature(((0, 1),), power_percent=45, feed_mm_min=12500)
        with self.assertRaisesRegex(SimulationError, r"feed 12500 mm/min is outside .* 200 to 12000 mm/min"):
            planned(self.cut(features=(fast,)))
        bare = camlib.LaserHead(
            "laser", kerf_width=0.2, nozzle_diameter=3, nozzle_length=15, body_diameter=25, body_length=80
        )
        with self.assertRaisesRegex(SimulationError, "features needs the limits .*power_range_percent"):
            planned(self.cut(bare))
        for wrong in (
            dict(power_range_percent=(5, 100)),
            dict(power_range_percent=(0, 100), feed_range_mm_min=(1, 2)),
            dict(power_range_percent=(5, 120), feed_range_mm_min=(1, 2)),
            dict(power_range_percent=(5, 100), feed_range_mm_min=(3, 2)),
        ):
            with self.assertRaises(ValueError):
                head(**wrong)

    def test_what_is_not_asked_for_leaves_the_operation_as_it_was(self):
        bare = camlib.LaserHead(
            "laser", kerf_width=0.2, nozzle_diameter=3, nozzle_length=15, body_diameter=25, body_length=80
        )
        self.assertIsNone(bare.beam_limits)
        self.assertNotIn("beam_limits", head().to_dict())
        plain = definition(job(grid(), bare))
        for key in ("features", "corner_ramp", "fly_cut", "head_limits"):
            self.assertNotIn(key, plain)
        full = definition(self.cut(corner_ramp=camlib.CornerRamp(**RAMP)))
        self.assertEqual(full["head_limits"], {"power_percent": [5, 100], "feed_mm_min": [200, 12000]})
        self.assertEqual(full["features"][1], {"loops": [{"part": 0}], "power_percent": 60, "feed_mm_min": 2000})
        json.dumps(full)


class EngravingPassesTest(unittest.TestCase):
    def test_each_path_is_marked_once_per_pass_at_its_own_power_and_feed(self):
        tool = head()
        parts = grid()
        paths = (
            camlib.TracePath((22, 17), (camlib.TraceLine((40, 17)),)),
            camlib.TracePath((50, 17), (camlib.TraceLine((70, 17)), camlib.TraceLine((70, 20)))),
        )

        def mark(tool=tool, **options):
            return camlib.ThermalMark(
                "engrave",
                tool,
                parts,
                paths,
                4000,
                1,
                power_percent=30,
                mark_width_mm=0.2,
                tool_number=1,
                length_register=1,
                **options,
            )

        passes = (
            camlib.MarkPass(power_percent=20, feed_mm_min=3000),
            camlib.MarkPass(power_percent=10, feed_mm_min=8000),
        )
        j = job(parts, tool, before=(mark(more_passes=passes),))
        lines = text(j, grbl(j, beam_mark="power")[1])
        marks = [m for m in Controller(lines, s_max=1000).lit() if m[0][1] <= 20 and 20 < m[0][0] < 90 and m[0][1] > 15]
        expected = []
        for corners in (((22, 17), (40, 17)), ((50, 17), (70, 17), (70, 20))):
            for power, feed in ((30, 4000), (20, 3000), (10, 8000)):
                expected += [(a, b, "G1", feed, power) for a, b in zip(corners, corners[1:])]
        self.assertEqual(len(marks), len(expected))
        for found, wanted in zip(marks, expected):
            self.assertTrue(near(found[0], wanted[0]) and near(found[1], wanted[1]), (found, wanted))
            self.assertAlmostEqual(found[3], wanted[3], 3)
            self.assertAlmostEqual(found[4], wanted[4], 2)
        with j.regenerate() as run:
            reports = {
                item.update.operation: item.update.report
                for item in run
                if isinstance(item.update, OperationUpdate) and item.update.stage == "end"
            }
        # 18 mm and 23 mm, three times.
        report = reports["engrave"]
        self.assertEqual((report["passes"], report["paths_completed"]), (3, 2))
        self.assertAlmostEqual(report["mark_length_mm"], 3 * 41, 6)
        self.assertAlmostEqual(report["feed_seconds"], 41 * 60 * (1 / 4000 + 1 / 3000 + 1 / 8000), 6)
        # Held to the head's limits like every power.
        for wrong, message in (
            (mark(more_passes=(camlib.MarkPass(power_percent=4, feed_mm_min=3000),)), r"more_passes\[0\]: power 4 %"),
            (
                mark(
                    tool=camlib.LaserHead(
                        "laser", kerf_width=0.2, nozzle_diameter=3, nozzle_length=15, body_diameter=25, body_length=80
                    ),
                    more_passes=passes,
                ),
                "more_passes needs the limits",
            ),
        ):
            with self.assertRaisesRegex(SimulationError, message):
                with job(parts, tool, before=(wrong,)).regenerate() as run:
                    for _ in run:
                        pass


class RustPostParityTest(unittest.TestCase):
    def test_the_rust_post_writes_the_same_laser_programs(self):
        # All three together: swept squares at one setting, a round hole at
        # its own, an outline ramped at its corners.
        holes = (rect(30, 25, 36, 31), rect(42, 25, 48, 31), circle((70, 40), 5))
        parts = PlanarRegion("plate", (Component(rect(20, 15, 90, 65), holes),), 0)
        j = job(
            parts,
            feed=600,
            fly_cut=camlib.FlyCut(acceleration_mm_s2=2000, holes=((0, 0), (0, 1))),
            features=(camlib.CutFeature(((0, 2),), power_percent=50, feed_mm_min=500),),
            corner_ramp=camlib.CornerRamp(**{**RAMP, "feed_percent": 60}),
        )
        word = GCodeDialect(beam_s_max=1000, beam_power_moving="speed_word").with_commands(exact_stop="G61")
        for options in (table(j, word), linuxcnc(j)):
            python = text(j, options)
            rust = post_job(post_job_input(j, "sheet", accept=("unchecked_machine",), **options))
            self.assertTrue(rust["released"], rust.get("refused"))
            self.assertEqual(rust["program"].splitlines(), python)
        with self.assertRaisesRegex(Exception, "beam_power_moving"):
            options = table(j, GCodeDialect(beam_s_max=1000))
            post_job(post_job_input(j, "sheet", accept=("unchecked_machine",), **options))

    def test_the_declaration_is_whole_or_not_at_all(self):
        for wrong in (
            dict(beam_power_moving="m67"),
            dict(beam_power_moving="speed_word", beam_s_max=None),
            dict(beam_power_output=1),
            dict(ANALOG, beam_power_delay_s=None),
            dict(ANALOG, beam_power_delay_s=-1),
            dict(ANALOG, beam_power_output=64),
            dict(ANALOG, beam_power_output_max=0),
            dict(ANALOG, axes=("X", "Y", "E")),
        ):
            with self.subTest(wrong), self.assertRaises(ValueError):
                GCodeDialect(**{"beam_s_max": 100, **wrong})
        j = job(grid())
        with self.assertRaisesRegex(ValueError, "M67"):
            table(j, GCodeDialect(**ANALOG).with_commands(exact_stop="G61"))
        with self.assertRaisesRegex(ValueError, "G61.1 stops"):
            table(j, GCodeDialect(beam_s_max=100, beam_power_moving="speed_word"))


if __name__ == "__main__":
    unittest.main()
