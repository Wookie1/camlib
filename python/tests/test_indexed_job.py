"""Jobs of several setups on one tri-dexel stock, by hand and on a rotary table (#3, #5): the stock each setup leaves
the next, the joint values, the checks on the finished part, playback, and one program for the whole job. The numbers
are worked by hand for the part and the machine described here."""

from dataclasses import replace
import importlib.util
import os
from pathlib import Path
import re
import struct
from tempfile import TemporaryDirectory
import unittest

import camlib
from camlib.export import ExportRefused
from camlib.jobs import CompiledJob, CompiledSetup, dumps, loads
from camlib.motion import Line
from camlib.persistence import open_run, save_run
from camlib.playback import Cursor, Player
from camlib.simulation import ProgressUpdate, SimulationError, Update, VerificationUpdate, stock_state
from camlib.verification import StockContactOptions, StreamChecks

ROOT = Path(__file__).resolve().parents[2]
CHECKS = StreamChecks(stock_contact=StockContactOptions())
START = (-5, 0, 30)
# A 40 mm length of 40 mm square bar about the part's X axis.
BAR = camlib.DexelStockSpec((0, -20, -20), (40, 20, 20), cell_size_mm=0.5)
MILL = camlib.ToolAssembly(
    "mill6",
    camlib.EndMill("em6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
    stickout_mm=40,
    gauge_length_mm=70,
    holders=(camlib.HolderSection(40, 70, 8, 8),),
)


def engine():
    return os.environ.get("CAMLIB_TEST_ENGINE")


def example(name):
    spec = importlib.util.spec_from_file_location("indexed_" + name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def about_x(z):
    """The setup that looks at the bar along ``z``, its X the part's."""
    return camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, z[2], -z[1]), z)


# The table turns about -X, so at A 90 the part's -Y is up.
FACES = [about_x(z) for z in ((0, 0, 1), (0, -1, 0), (0, 0, -1), (0, 1, 0))]


def table(travel_deg=(-10, 370), clamp_codes=None):
    """An A table along X through the part's zero; the spindle's gauge point is at the machine's zero."""
    joint = camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 3600, travel_deg=travel_deg, clamp_codes=clamp_codes)
    return camlib.RotaryMachine(camlib.Kinematics((joint,)), (-100, -100, 0), (100, 100, 200))


def slot(floor=15):
    """A 6 mm slot along the face, from off one end to off the other: 40 * 6 * 5 = 1200 mm3 at floor 15."""
    moves = (
        camlib.ToolpathMove("rapid", Line(START, (-5, 0, floor))),
        camlib.ToolpathMove("cut", Line((-5, 0, floor), (45, 0, floor)), feed_mm_min=600),
        camlib.ToolpathMove("rapid", Line((45, 0, floor), (45, 0, 30))),
    )
    return camlib.SuppliedToolpath(
        "slot", MILL, moves, clearance_z_mm=30, spindle_rpm=8000, coolant="off", tool_number=1, length_register=1
    )


def slotted_bar():
    """The bar with a slot along each face, as the cells of the grid its edges make: every face between a kept cell and
    an empty one, so the facets of neighbours meet edge to edge."""
    lines = (-20, -15, -3, 3, 15, 20)

    def kept(j, k):
        return 0 <= j < 5 and 0 <= k < 5 and (j, k) not in ((2, 0), (2, 4), (0, 2), (4, 2))

    def quad(a, b, c, d):
        return [(a, b, c), (a, c, d)]

    out = []
    for j in range(5):
        for k in range(5):
            if not kept(j, k):
                continue
            (y0, y1), (z0, z1) = lines[j : j + 2], lines[k : k + 2]
            out += quad((0, y0, z0), (0, y0, z1), (0, y1, z1), (0, y1, z0))
            out += quad((40, y0, z0), (40, y1, z0), (40, y1, z1), (40, y0, z1))
            if not kept(j - 1, k):
                out += quad((0, y0, z0), (40, y0, z0), (40, y0, z1), (0, y0, z1))
            if not kept(j + 1, k):
                out += quad((0, y1, z0), (0, y1, z1), (40, y1, z1), (40, y1, z0))
            if not kept(j, k - 1):
                out += quad((0, y0, z0), (0, y1, z0), (40, y1, z0), (40, y0, z0))
            if not kept(j, k + 1):
                out += quad((0, y0, z1), (40, y0, z1), (40, y1, z1), (0, y1, z1))
    return camlib.SurfaceMesh([tuple(tuple(map(float, p)) for p in t) for t in out])


# Where two cut walls meet the rays decide to about a cell's diagonal: 0.71 mm on 0.5 mm cells. The moves are proven
# against the part itself, to a twentieth.
PART = camlib.SolidCheck("bar", "1", slotted_bar(), tolerance_mm=0.8, gouge_tolerance_mm=0.05)


def job(frames=FACES, rotary=None, floors=None, part=PART, index=(20, 0, 150), stock=BAR):
    floors = floors or [15] * len(frames)
    setups = tuple(
        camlib.Setup(
            f"face{k}",
            stock=None,
            tools=(MILL,),
            operations=(camlib.OperationNode(slot(floor), sources=()),),
            initial_position_mm=START,
            frame=frame,
            verification=CHECKS,
            rotary=rotary,
            index_position_mm=index if rotary is not None and k else None,
        )
        for k, (frame, floor) in enumerate(zip(frames, floors))
    )
    return camlib.Job("bar", "1", setups, stock=stock, part=part)


def run(job):
    with job.regenerate(None, executable=engine()) as r:
        for _ in r:
            pass
    return r


class IndexedJob(unittest.TestCase):
    def holds(self, state, exact):
        v = state.volume()
        self.assertLessEqual(v["remaining_lower_mm3"], exact + 1e-6)
        self.assertGreaterEqual(v["remaining_upper_mm3"], exact - 1e-6)

    def test_four_faces_on_a_rotary_table(self):
        done = run(job(rotary=table()))
        self.assertEqual(list(done.results), ["face0", "face1", "face2", "face3"])
        for k, result in enumerate(done.results.values()):
            self.assertEqual(result.findings, (), result.setup)
            self.assertEqual(result.status, "clear")
            self.assertTrue(result.proven)
            # The slots are 5 deep and 3 to either side: none meets another.
            self.holds(result.state, 64000 - 1200 * (k + 1))
            self.assertAlmostEqual(result.rotary["rotary_deg"][0], 90 * k)
            self.assertEqual(result.rotary["index_position_mm"], [20, 0, 150] if k else None)
            # 90 degrees at 3600 degrees a minute.
            self.assertAlmostEqual(result.rotary["index_time_s"], 1.5 if k else 0)
            self.assertTrue(result.rotary["whole_stock_in_travel"])
            # The finished part is compared once, at the end.
            self.assertEqual(result.part["solid"] is None, k < 3)
        self.assertEqual(done.status, "clear")
        self.assertEqual(done.part["status"], "clear", done.part)
        for side in ("gouge", "residual"):
            self.assertEqual(done.part["solid"][side]["assessment"], "within_tolerance", done.part["solid"])

    def test_a_compiled_setup_changed_or_taken_elsewhere_is_whole(self):
        made = job(rotary=table())
        compiled = made.compile()
        self.assertEqual(made.rotary_places(), tuple(s.rotary for s in compiled.setups))
        self.assertEqual([p["rotary_deg"][0] for p in made.rotary_places()], [0, 90, 180, 270])
        self.assertEqual(job(rotary=None, frames=FACES[:1]).rotary_places(), (None,))
        for setup in compiled.setups:
            self.assertEqual(setup.with_config(setup.config), setup)
            there = CompiledSetup.from_dict(loads(dumps(setup.to_dict())))
            self.assertEqual(there, setup)
            config = setup.config
            config["operations"][0]["feed_mm_min"] = 123
            changed = setup.with_config(config)
            self.assertEqual(changed.config, config)
            self.assertNotEqual(changed, setup)
            for name in ("id", "frame", "dependencies", "provenance", "starts_after", "rotary"):
                self.assertEqual(getattr(changed, name), getattr(setup, name), name)
        self.assertEqual([s.starts_after for s in compiled.setups], [None, "face0", "face1", "face2"])
        # One with a field too many, or one missing, is not guessed at.
        said = compiled.setups[1].to_dict()
        for wrong in (dict(said, more=1), {k: v for k, v in said.items() if k != "starts_after"}):
            with self.assertRaisesRegex(ValueError, "has the fields"):
                CompiledSetup.from_dict(wrong)
        # A job of compiled setups, one of them changed, runs as the job does.
        parts = [CompiledSetup.from_dict(s.to_dict()) for s in compiled.setups]
        elsewhere = CompiledJob(compiled.id, compiled.revision, tuple(parts))

        class Ready(camlib.Job):
            def compile(self):
                return elsewhere

        done = run(Ready(compiled.id, compiled.revision, ()))
        self.assertEqual(done.status, "clear")

    def test_the_ids_of_a_job_without_operations(self):
        empty = camlib.Setup("one", stock=None, tools=(MILL,), operations=(), initial_position_mm=START)
        camlib.Job("bar", "1", (empty,)).check_ids()
        for bad, said in (
            (camlib.Job("a bar", "1", (empty,)), "job identifiers"),
            (camlib.Job("bar", "", (empty,)), "job revision"),
            (camlib.Job("bar", "1", (empty, empty)), "duplicate setup id"),
        ):
            with self.assertRaisesRegex(ValueError, said):
                bad.check_ids()

    def test_the_job_starts_from_the_blank_in_the_chuck(self):
        # The same slots in a round bar 40 mm thick: each takes the circle over 6 mm less the 15 mm under its floor,
        # 3 sqrt(400 - 9) + 400 asin(3 / 20) - 90 = 29.5485 mm2, from 1256.6371.
        round_bar = camlib.DexelStockSpec.round_bar(20, 0, 40, 0.5)
        r = run(job(rotary=table(), part=None, stock=round_bar))
        self.assertEqual(r.status, "clear")
        for k in range(4):
            self.holds(r.results[f"face{k}"].state, 40 * (1256.6371 - (k + 1) * 29.5485))
        # And a bar that came with its slots: there is nothing left to cut, and the finished part is there.
        slots = camlib.StockMesh.from_triangles(slotted_bar().triangles)
        made = camlib.DexelStockSpec.from_mesh(slots, 0.5)
        r = run(job(rotary=table(), stock=made))
        self.assertEqual(r.status, "clear")
        self.holds(r.results["face3"].state, 40 * (1600 - 4 * 30))
        self.assertEqual(r.results["face3"].state.volume()["removed_lower_mm3"], 0)

    def test_the_part_set_up_by_hand_is_the_same_stock(self):
        # Top and bottom, the operator turning the bar over between them.
        done = run(job(frames=[FACES[0], FACES[2]], part=None))
        first, second = done.results.values()
        self.assertIsNone(second.rotary)
        self.holds(first.state, 62800)
        self.holds(second.state, 61600)
        # Its Z rays end at both slots' floors: 15 either side. 80 by 80 cells of 0.5; X 20.25, Y 0.25.
        possible, _ = second.state.ray("z", 40 * 80 + 40)
        self.assertEqual(len(possible), 1)
        for value, exact in zip(possible[0], (-15, 15)):
            self.assertAlmostEqual(value, exact, delta=1e-4)
        self.assertIsNone(done.part)

    def test_a_cut_too_deep_is_found_in_the_setup_that_made_it(self):
        done = run(job(rotary=table(), floors=[15, 15, 13, 15]))
        self.assertEqual(
            [r.status for r in done.results.values()], ["clear", "clear", "violation", "violation"], done.part
        )
        # In the third setup, 2 mm into the part, by its move; at the end by the stock as well, though the last
        # setup's own moves are clear.
        self.assertEqual(done.results["face2"].part["moves"]["gouges"], 1)
        self.assertEqual(done.results["face3"].part["moves"]["gouges"], 0)
        self.assertEqual(done.part["solid"]["gouge"]["assessment"], "definite_excess")
        self.assertEqual(done.status, "violation")

    def test_what_the_machine_cannot_do_is_refused_before_anything_runs(self):
        end = camlib.WorkFrame((0, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0))
        for made, said in (
            # The bar's end is on the table's own axis.
            (job(frames=[FACES[0], end], rotary=table()), "setup face1.*no angles of A"),
            (job(rotary=table((-10, 100))), "setup face2.*A would be at.*outside its travel"),
            (job(rotary=table(), index=None), "setup face1.*index_position_mm"),
            (replace(job(rotary=table()), stock=None, part=None), "setup 'face0'.*Job\\(stock="),
        ):
            with self.subTest(said), self.assertRaisesRegex(ValueError, said):
                made.compile()

    def test_a_setup_starts_with_the_tool_that_is_there(self):
        # The table's Z runs to 200. A tip at 125 puts the 70 mm tool's gauge line at 195, and a 90 mm tool's at 215.
        longer = replace(
            MILL, id="long6", stickout_mm=60, gauge_length_mm=90, holders=(camlib.HolderSection(60, 90, 8, 8),)
        )
        made = job(frames=FACES[:2], rotary=table())

        def using(k, *tools, change=None):
            nodes = tuple(
                camlib.OperationNode(replace(slot(), id=f"slot{n}", tool=t), sources=()) for n, t in enumerate(tools)
            )
            return replace(
                made.setups[k],
                tools=(MILL, longer),
                operations=nodes,
                initial_position_mm=(0, 0, 125),
                tool_change=change,
            )

        in_place, away = camlib.ToolChangeInPlace(), camlib.ToolChangePosition(gauge_z_mm=190)
        refused = "setup face(0|1): .*its start puts machine Z at 215"
        for first, second, said in (
            # A spindle that stands still: the first tool of a setup is the one with its tip at the start.
            (using(0, MILL, longer, change=in_place), using(1, MILL, longer, change=in_place), None),
            (using(0, longer, MILL, change=in_place), using(1, MILL, change=in_place), refused),
            (using(0, MILL, change=in_place), using(1, longer, MILL, change=in_place), refused),
            # One that goes away to change: the tool that arrives, whichever comes after it.
            (using(0, MILL, change=away), using(1, longer, change=away), None),
            (using(0, MILL, longer, change=away), using(1, MILL, change=away), refused),
            # A change that leaves the tip where it is: both.
            (using(0, MILL), using(1, longer), refused),
            (using(0, MILL), using(1, MILL, longer), None),
        ):
            with self.subTest([[o.operation.tool.id for o in s.operations] for s in (first, second)]):
                both = replace(made, setups=(first, second))
                if said is None:
                    self.assertEqual([s.rotary["rotary_deg"] for s in both.compile().setups], [[0], [90]])
                else:
                    with self.assertRaisesRegex(ValueError, said):
                        both.compile()

    def test_an_index_move_into_the_bar_is_refused(self):
        # At machine Z 96 the 70 mm tool ends 26 above the axis; the bar's corner passes at 28.28.
        with self.assertRaisesRegex(SimulationError, "index move to setup face1.*may touch the stock"):
            run(job(rotary=table(), index=(20, 0, 96)))

    def test_a_later_setup_is_played_back_and_kept(self):
        made = job(rotary=table(clamp_codes=("M10", "M11")))
        compiled = made.compile()
        with self.assertRaisesRegex(ValueError, "stock_before"):
            compiled.setup("face1").simulation_options()
        done = run(made)
        with self.assertRaisesRegex(ValueError, "its own stock"):
            compiled.setup("face0").simulation_options(stock_before=done.results["face0"])
        with (
            TemporaryDirectory() as directory,
            made.record("face1", rapid_mm_min=6000, executable=engine()) as recorded,
        ):
            recorded.wait()
            player = Player(recorded)
            # Three moves of the slot and five to the next setup: up, over, the turn, back over, down.
            self.assertEqual(recorded.status()["available"], 8)
            start = player.seek(Cursor(0))
            self.assertEqual(start.volume(), done.results["face0"].state.volume())
            self.assertEqual(start.setup_frame, FACES[1])
            before, half, after = (
                player.seek(Cursor(*at)).volume()["remaining_upper_mm3"] for at in ((1,), (1, 0.5), (2,))
            )
            self.assertLess(after, half)
            self.assertLess(half, before)
            # Half way through the turn nothing more is cut.
            self.assertEqual(player.seek(Cursor(5, 0.5)).volume()["remaining_upper_mm3"], after)
            final = player.seek(Cursor(8))
            for value, exact in zip(final.tool_axis, (0, -1, 0)):
                self.assertAlmostEqual(value, exact)
            for axis in range(3):
                left = done.results["face1"].state.rays(axis)
                self.assertEqual([bytes(b) for b in final.rays(axis)], [bytes(b) for b in left])
            # A checkpoint of the second setup restores on its own, with the first setup's slot in it.
            path = Path(directory) / "state.checkpoint.gz"
            final.write_checkpoint(path, compressed=True)
            again = stock_state(recorded.wait_ready())
            again.restore_checkpoint(path, compressed=True)
            self.assertEqual(again.volume(), final.volume())
            self.assertEqual(again.tool_axis, final.tool_axis)
            saved = Path(directory) / "saved"
            save_run(recorded, saved)
            replayed = Player(open_run(saved)).seek(Cursor(8))
            self.assertEqual(replayed.volume(), final.volume())
            # Given what the first setup left, only the second is run.
            with made.record(
                "face1", rapid_mm_min=6000, stock_before=done.results["face0"], executable=engine()
            ) as alone:
                alone.wait()
                self.assertEqual(Player(alone).seek(Cursor(8)).volume(), final.volume())

    def machine(self, setup):
        header = setup.program_header()
        tools = tuple(
            camlib.ToolSetting.for_tool(t, number=n, length_register=n, position_after_mm=header.initial_position_mm)
            for n, t in enumerate(header.tools, 1)
        )
        return tools, dict(example("standalone_job").MACHINE, tool_change_position_mode="preserve_tip")

    def test_a_setup_turned_by_hand_is_posted_as_its_own_program(self):
        made = job(frames=[FACES[0], FACES[2]])
        tools, settings = self.machine(made.compile().setup("face1"))
        machine = camlib.Machine("Test mill", tools, **settings)
        with self.assertRaises(ExportRefused):
            made.post_nc("face1", machine=machine)
        # Two faces of the four: the part's other slots are left standing, which is not a cut into it.
        program = made.post_nc("face1", machine=machine, accept={"unchecked_machine"})
        self.assertRegex(program.text, r"G0?1 .*X45")
        self.assertNotRegex(program.text, r"\bA-?\d")
        # The setup's own coordinates, so the same words as for a bar cut from the top alone; a machine declared for the
        # setup's frame says no more than that. Another frame is another setup's machine.
        top = job(frames=[FACES[0]]).post_nc("face0", machine=machine, accept={"unchecked_machine"})
        self.assertEqual(program.text, top.text)
        same = made.post_nc("face1", machine=replace(machine, frame=FACES[2]), accept={"unchecked_machine"})
        self.assertEqual(same.text, program.text)
        with self.assertRaisesRegex(ValueError, "setup 'face1' and Machine.frame differ"):
            made.post_nc("face1", machine=replace(machine, frame=FACES[1]))
        # The Rust post is given the same: here for the setup the job starts with.
        source = camlib.post.post_job_input(job(frames=[FACES[2]]), "face0", machine=replace(machine, frame=FACES[2]))
        self.assertEqual(source["frame"]["z"], (0, 0, 1))
        self.assertEqual(source["machine"]["frame"]["z"], (0, 0, 1))
        self.assertEqual(tuple(source["manifest"]["indexed"]["frame"]["z"]), (0, 0, -1))

    def test_a_tool_that_stays_in_the_spindle_is_changed_once(self):
        # A change that sends Z to machine 200, above where the table turns (150): a setup that goes on with the same
        # tool starts where that tool arrives, not at the change's pose.
        away = camlib.ToolChangePosition(gauge_z_mm=200)
        made = job(rotary=table())

        def drilling(k, setup):
            drill = camlib.ToolAssembly(
                "drill6",
                camlib.Drill("d6", diameter=6, point_angle=118, flute_length=30, overall_length=60, shank_diameter=6),
                stickout_mm=40,
                gauge_length_mm=70,
                holders=(camlib.HolderSection(40, 70, 8, 8),),
            )
            hole = camlib.Drilling(
                "hole",
                drill,
                ((20, 0),),
                depth_z_mm=14,
                clearance_z_mm=25,
                feed_mm_min=200,
                retract_feed_mm_min=400,
                spindle_rpm=3000,
                coolant="off",
                tool_number=1,
                # The last setup asks for another length register: that is a change.
                length_register=1 if k < 3 else 2,
            )
            return replace(
                setup, tools=(drill,), operations=(camlib.OperationNode(hole, sources=()),), tool_change=away
            )

        setups = tuple(drilling(k, s) for k, s in enumerate(made.setups[:3]))
        made = replace(made, setups=setups, part=None)
        self.assertEqual(
            [s.config["indexed"].get("mounted_tool") for s in made.compile().setups], [None, "drill6", "drill6"]
        )
        other = replace(made, setups=(*setups, drilling(3, job(rotary=table()).setups[3])))
        self.assertIsNone(other.compile().setups[3].config["indexed"].get("mounted_tool"))
        post = example("linuxcnc_rotary_post")
        tools, settings = self.machine(made.compile().setup("face0"))
        del settings["dialect"]
        machine = post.define_machine(
            "Test mill with a table",
            tools,
            made.setups[0].rotary.kinematics,
            post.rotary_words(decimals=3, axis_tolerance_deg=0.01, wrapped=(False,), inverse_time_decimals=3),
            rotary_setup=camlib.RotarySetup(start_rotary_deg=(0,)),
            **dict(settings, tool_change_position_mode="z_home", tool_change_home_z_mm=200),
        )
        program = made.post_program(machine=machine, accept={"unchecked_machine"}, executable=engine())
        self.assertEqual(program.text.count("M6"), 1)
        self.assertEqual(program.findings, ())
        # Alone, a setup is a program that has to fetch its tool.
        alone = made.post_nc("face1", machine=machine, accept={"unchecked_machine"}, executable=engine())
        self.assertEqual(alone.text.count("M6"), 1)

    def turning(self, made):
        """The job's machine: a mill with its table standing at the first setup's angle as the program starts."""
        post = example("linuxcnc_rotary_post")
        tools, settings = self.machine(made.compile().setup("face0"))
        del settings["dialect"]
        return post.define_machine(
            "Test mill with a table",
            tools,
            made.setups[0].rotary.kinematics,
            post.rotary_words(decimals=3, axis_tolerance_deg=0.01, wrapped=(False,), inverse_time_decimals=3),
            rotary_setup=camlib.RotarySetup(start_rotary_deg=(0,)),
            **settings,
        )

    def test_the_program_as_read_back_is_shown_move_by_move(self):
        made = job(rotary=table())
        machine = self.turning(made)
        stock, begun, moves, checks, planned, thought = None, [], [], [], [], []

        def rays(state):
            out = {}
            for axis in range(3):
                counts, values = state.rays(axis)
                counts = struct.unpack(f"<{len(counts) // 4}I", counts)
                values, at = struct.unpack(f"<{len(values) // 8}d", values), 0
                for index, n in enumerate(zip(counts[::2], counts[1::2])):
                    out[axis, index] = (n, values[at : at + 2 * sum(n)])
                    at += 2 * sum(n)
            return out

        def shown(step):
            nonlocal stock
            if step.update is None:
                begun.append((step.setup, step.state.position))
                # The first setup starts with the whole bar, every other one with what the last left.
                stock = stock or rays(step.state)
                self.assertEqual(rays(step.state), stock)
            elif isinstance(step.update, Update):
                heads, values = step.state.changed_rays(step.update)
                heads, at = struct.unpack(f"<{len(heads) // 4}I", heads), 0
                self.assertEqual(len(heads) // 4, step.update.changed_count)
                values = struct.unpack(f"<{len(values) // 8}d", values)
                for axis, index, *n in zip(*[iter(heads)] * 4):
                    stock[axis, index] = (tuple(n), values[at : at + 2 * sum(n)])
                    at += 2 * sum(n)
                moves.append((step.setup, step.update.motion, step.line, step.seconds))
            else:
                self.assertIsInstance(step.update, VerificationUpdate)
                checks.append(step.update.kind)
            if len(moves) % 4 == 0:
                self.assertEqual(rays(step.state), stock)

        options = dict(machine=machine, executable=engine(), on_replay=shown)
        program = made.post_program(
            accept={"unchecked_machine"}, on_operation=planned.append, on_progress=thought.append, **options
        )
        self.assertEqual(program.text, made.post_program(machine=machine, accept={"unchecked_machine"}).text)
        faces = [f"face{k}" for k in range(4)]
        self.assertEqual(list(dict.fromkeys(s for s, _ in begun)), faces)
        self.assertEqual(begun[0][1], START)
        self.assertEqual(len(moves), program.motions)
        self.assertIn("solid", checks)
        for setup, motion, line, seconds in moves:
            text = program.text.splitlines()[line - 1]
            self.assertRegex(text, r"[XYZA]-?\d", (setup, motion))
            if motion["kind"] == "cut":
                self.assertRegex(text, r"X45")
                self.assertAlmostEqual(seconds, 5)
        lines = [line for _, _, line, _ in moves]
        self.assertEqual(lines, sorted(lines))
        # A quarter turn at 3600 degrees a minute.
        turns = [(s, m, t) for s, m, _, t in moves if m.get("axis", {}).get("law") == "joints"]
        turned = [(s, m, t) for s, m, t in turns if m["axis"]["from_rad"] != m["axis"]["to_rad"]]
        self.assertEqual(len(turned), 3)
        for _, _, seconds in turned:
            self.assertGreaterEqual(seconds, 1.5 - 1e-9)
        self.assertEqual(
            [(u.setup, u.update.stage) for u in planned if u.update.stage == "begin"], [(f, "begin") for f in faces]
        )
        self.assertEqual({u.setup for u in thought}, set(faces))
        self.assertTrue(all(isinstance(u.update, ProgressUpdate) for u in thought))

        # A program that is refused was shown all the same.
        stock, count = None, len(moves)
        moves.clear()
        with self.assertRaises(ExportRefused):
            made.post_program(**options)
        self.assertEqual(len(moves), count)

        # And whoever watches can stop it.
        def stop(step):
            raise TimeoutError("enough")

        with self.assertRaisesRegex(TimeoutError, "enough"):
            made.post_program(**dict(options, on_replay=stop))
        with self.assertRaisesRegex(TimeoutError, "enough"):
            made.post_program(machine=machine, executable=engine(), on_operation=stop)

    def test_a_finding_after_a_tool_comes_back_is_at_its_setups_move(self):
        other = replace(MILL, id="other6")

        def pass_at(id, tool, number, points, floor):
            (x0, z0), (x1, z1) = points
            moves = (
                camlib.ToolpathMove("rapid", Line((x0, 0, z0), (x0, 0, floor))),
                camlib.ToolpathMove("cut", Line((x0, 0, floor), (x1, 0, floor)), feed_mm_min=600),
                camlib.ToolpathMove("rapid", Line((x1, 0, floor), (x1, 0, z1))),
            )
            return camlib.SuppliedToolpath(
                id,
                tool,
                moves,
                clearance_z_mm=30,
                spindle_rpm=8000,
                coolant="off",
                tool_number=number,
                length_register=number,
            )

        # The first tool leaves from Z 30 and comes back at Z 35, so the program is run in two stretches.
        nodes = (
            pass_at("one", MILL, 1, ((-5, 30), (45, 30)), 18),
            pass_at("two", other, 2, ((45, 30), (-5, 35)), 17),
            pass_at("three", MILL, 1, ((-5, 35), (45, 30)), 13),
        )
        made = job(frames=[FACES[0]], rotary=table())
        setup = replace(
            made.setups[0],
            tools=(MILL, other),
            operations=tuple(camlib.OperationNode(n, sources=()) for n in nodes),
        )
        made = replace(made, setups=(setup,))
        machine = self.turning(made)
        begun, moves = [], []
        with self.assertRaises(ExportRefused) as refused:
            made.post_program(
                machine=machine,
                accept={"unchecked_machine"},
                executable=engine(),
                on_replay=lambda s: (begun if s.update is None else moves).append(s.update),
            )
        self.assertEqual(len(begun), 2)
        moves = [u for u in moves if isinstance(u, Update)]
        self.assertEqual([m.motion["operation"] for m in moves], ["one"] * 3 + ["two"] * 3 + ["three"] * 3)
        (found,) = [f for f in refused.exception.findings if f["status"] == "violation"]
        self.assertEqual((found["setup"], found["completed"]), ("face0", 9))

    def test_a_floor_below_the_block_is_said_before_anything_is_planned(self):
        made = job(rotary=table())
        region = camlib.PlanarRegion(
            "square", (camlib.Component(camlib.Boundary.polygon(((5, -8), (30, -8), (30, 8), (5, 8)))),)
        )
        deep = camlib.Pocket(
            "through", MILL, region, top_z_mm=20, floor_z_mm=-20.5, stepdown_mm=2, stepover_mm=2.5, clearance_z_mm=30,
            feed_mm_min=600, plunge_mm_min=100, spindle_rpm=6000, coolant="off", tool_number=1, length_register=1,
        )  # fmt: skip
        last = replace(made.setups[-1], operations=(*made.setups[-1].operations, deep))
        wrong = replace(made, setups=(*made.setups[:-1], last))
        started = []
        with self.assertRaisesRegex(
            ValueError, "'face3', operation through: floor_z_mm -20.5 is below the stock bottom -20;"
        ):
            wrong.post_program(machine=self.turning(made), on_operation=started.append)
        self.assertEqual(started, [])

    def test_one_program_turns_the_table_between_the_setups(self):
        made = job(rotary=table())
        machine = self.turning(made)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "bar.ngc"
            with self.assertRaises(ExportRefused):
                made.post_program(machine=machine, path=path)
            self.assertEqual(list(Path(directory).iterdir()), [])
            program = made.post_program(machine=machine, path=path, accept={"unchecked_machine"})
            text = path.read_text(encoding="ascii")
        # What was written, read back and cut on one bar, is the part.
        self.assertEqual(program.findings, ())
        self.assertEqual(program.material["status"], "clear")
        angles = [float(a) for a in re.findall(r"\bA(-?[\d.]+)", text)]
        self.assertEqual(list(dict.fromkeys(a for a in angles if a)), [90, 180, 270])
        # The first setup states where the spindle stands as the machine turns to it: the program goes there before
        # anything else, also where nothing has to turn, and names the table there: run again for the next bar, it stands
        # where the last run left it. It is where the setup was planned from.
        self.assertLess(text.index("T1"), text.index("G53"))
        first = replace(made.setups[0], index_position_mm=(-5, 0, 100))
        opened = replace(made, setups=(first, *made.setups[1:]))
        lines = opened.post_program(machine=machine, accept={"unchecked_machine"}).text.splitlines()
        self.assertEqual(
            lines[lines.index("T1") - 4 : lines.index("T1")], ["G53 G0 Z100", "G53 G0 X-5 Y0", "G0 A0", "G54"]
        )
        self.assertEqual(
            [w for line in lines for w in line.split() if w.startswith("A")], ["A0", "A90", "A180", "A270"]
        )
        # Another machine than the one the setups were planned for.
        with self.assertRaisesRegex(ValueError, "Machine.kinematics"):
            made.post_program(machine=replace(machine, kinematics=table((0, 360)).kinematics))


if __name__ == "__main__":
    unittest.main()
