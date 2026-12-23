"""Jobs of several setups on one tri-dexel stock, by hand and on a rotary table (#3, #5): the stock each setup leaves
the next, the joint values, the checks on the finished part, playback, and one program for the whole job. The numbers
are worked by hand for the part and the machine described here."""

from dataclasses import replace
import importlib.util
import os
from pathlib import Path
import re
from tempfile import TemporaryDirectory
import unittest

import camlib
from camlib.export import ExportRefused
from camlib.motion import Line
from camlib.persistence import open_run, save_run
from camlib.playback import Cursor, Player
from camlib.simulation import SimulationError, stock_state
from camlib.verification import StockContactOptions, StreamChecks

ROOT = Path(__file__).resolve().parents[2]
CHECKS = StreamChecks(stock_contact=StockContactOptions())
START = (-5, 0, 30)
# A 40 mm length of 40 mm square bar about the part's X axis.
BAR = camlib.DexelStockSpec((0, -20, -20), (40, 20, 20), cell_size_mm=0.5)
MILL = camlib.ToolAssembly(
    "mill6",
    camlib.EndMill("em6", diameter=6, flute_length=20, overall_length=60),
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
            camlib.ToolSetting.for_tool(t, number=1, length_register=1, position_after_mm=header.initial_position_mm)
            for t in header.tools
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

    def test_one_program_turns_the_table_between_the_setups(self):
        rotary = table()
        made = job(rotary=rotary)
        post = example("linuxcnc_rotary_post")
        tools, settings = self.machine(made.compile().setup("face0"))
        del settings["dialect"]
        machine = post.define_machine(
            "Test mill with a table",
            tools,
            rotary.kinematics,
            post.rotary_words(decimals=3, axis_tolerance_deg=0.01, wrapped=(False,), inverse_time_decimals=3),
            # The table stands at the first setup's angle as the program starts.
            rotary_setup=camlib.RotarySetup(start_rotary_deg=(0,)),
            **settings,
        )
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
        # Another machine than the one the setups were planned for.
        with self.assertRaisesRegex(ValueError, "Machine.kinematics"):
            made.post_program(machine=replace(machine, kinematics=table((0, 360)).kinematics))


if __name__ == "__main__":
    unittest.main()
