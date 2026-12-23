"""A swarf pass and a five-axis finishing pass through a whole job (#6): planned on tri-dexel stock, lowered for a
trunnion in tool centre point mode, posted, read back, and the program as read back cut and compared with the part.

What was cut is worked out here from the program's own words: every decoded block gives two sets of rotary angles and a
straight tip line, and ``Kinematics.pose``, which only runs joints forward, gives the tool's axis between them."""

from dataclasses import replace
import importlib.util
import math
import os
from pathlib import Path
import unittest

import camlib
from camlib.export import material_status
from camlib.material import Options, SurfaceTarget
from camlib.motion import AxisJoints, Line, Motion
from camlib.multiaxis_post import post_setups
from camlib.simulation import Simulation, VerificationUpdate
from camlib.verification import MaterialCheck, StockContactOptions, StreamChecks
from support import multiaxis_parts as parts
from support import swarf

ROOT = Path(__file__).resolve().parents[2]
CHECKS = StreamChecks(stock_contact=StockContactOptions())


def example(name):
    spec = importlib.util.spec_from_file_location("five_axis_" + name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def trunnion(part):
    """A cradle A along X 50 mm under the part's zero, carrying a table C; ``part`` is where that zero is on it."""
    kinematics = camlib.Kinematics(
        (
            camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, -50), 3000, travel_deg=(-30, 120)),
            camlib.RotaryJoint("C", "work", (0, 0, -1), (0, 0, 0), 6000, wraps=True),
        ),
        part_to_machine=camlib.WorkFrame(part),
    )
    return camlib.RotaryMachine(kinematics, (-300, -300, 0), (300, 300, 400))


def five_axis_job(name, operation, stock, start, part, zero):
    setup = camlib.Setup(
        "top",
        stock=None,
        tools=(operation.tool,),
        operations=(camlib.OperationNode(operation, sources=()),),
        initial_position_mm=start,
        verification=CHECKS,
        rotary=trunnion(zero),
        index_position_mm=(0, 0, 250),
    )
    return camlib.Job(name, "1", (setup,), stock=stock, part=part)


def control(job):
    """The trunnion on LinuxCNC, its tool centre point kinematics switched by M428 and M429."""
    header = job.compile().setup("top").program_header()
    tools = tuple(
        camlib.ToolSetting.for_tool(t, number=1, length_register=1, position_after_mm=header.initial_position_mm)
        for t in header.tools
    )
    settings = dict(example("standalone_job").MACHINE, tool_change_position_mode="preserve_tip")
    del settings["dialect"]
    post = example("linuxcnc_rotary_post")
    words = post.rotary_words(
        decimals=3,
        axis_tolerance_deg=0.02,
        wrapped=(False, False),
        inverse_time_decimals=4,
        tool_centre_words=("M428", "M429"),
        tool_length_wired=True,
    )
    return post.define_machine("Trunnion", tools, job.setups[0].rotary.kinematics, words, **settings)


def poses(kinematics, motion, count):
    """(tip, axis) at ``count + 1`` places of a decoded move: the tip on its line, the rotary joints each in
    proportion."""
    out = []
    for k in range(count + 1):
        s = k / count
        tip = tuple(a + s * (b - a) for a, b in zip(motion.curve.start, motion.curve.end))
        axis = (0.0, 0.0, 1.0)
        if motion.axis is not None:
            assert isinstance(motion.axis, AxisJoints) and motion.axis.tip_line
            angles = [math.degrees(a + s * (b - a)) for a, b in zip(motion.axis.from_rad, motion.axis.to_rad)]
            _, axis = kinematics.pose((0.0, 0.0, 0.0), angles, 0.0)
        out.append((tip, axis))
    return out


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def from_axis(point, pose):
    tip, axis = pose
    d = [a - b for a, b in zip(point, tip)]
    along = dot(d, axis)
    return math.dist(d, [along * a for a in axis])


LENGTH, HEIGHT, BACK = 40, 20, 12
# The head runs away from the foot by this much per mm along the wall: 14 degrees one way at one end, 14 the other at
# the other, upright half way.
TWIST = 0.25


def wall_block():
    """The block behind the hyperbolic paraboloid y = TWIST (x - 20) z / 20, closed, in cells of 1 by 1 mm: a cell's
    two facets leave the wall by a quarter of its twist, 0.25 / 20 / 4 = 0.0031 mm."""

    def wall(i, k):
        return (float(i), TWIST * (i - LENGTH / 2) * k / HEIGHT, float(k))

    def back(i, z):
        return (float(i), float(BACK), float(z))

    out = []

    def quad(a, b, c, d):
        out.extend(((a, b, c), (a, c, d)))

    for i in range(LENGTH):
        for k in range(HEIGHT):
            quad(wall(i, k), wall(i + 1, k), wall(i + 1, k + 1), wall(i, k + 1))
        quad(wall(i, HEIGHT), wall(i + 1, HEIGHT), back(i + 1, HEIGHT), back(i, HEIGHT))
        quad(wall(i + 1, 0), wall(i, 0), back(i, 0), back(i + 1, 0))
        quad(back(i + 1, 0), back(i, 0), back(i, HEIGHT), back(i + 1, HEIGHT))
    for i, turned in ((0, False), (LENGTH, True)):
        fan = [wall(i, k) for k in range(HEIGHT + 1)] + [back(i, HEIGHT)]
        for a, b in zip(fan, fan[1:]):
            out.append((back(i, 0), b, a) if turned else (back(i, 0), a, b))
    return camlib.SurfaceMesh(tuple(out), 0.0032)


def swarf_job():
    mesh = wall_block()
    ends = [TWIST * (x - LENGTH / 2) for x in (0, LENGTH)]
    operation = camlib.Swarf(
        "wall",
        swarf.mill(diameter=10, flute_length=25),
        camlib.GuideWall(
            foot=(Line((0.0, 0.0, 0.0), (40.0, 0.0, 0.0)),),
            head=(Line((0.0, ends[0], 20.0), (40.0, ends[1], 20.0)),),
        ),
        side="right",
        direction="conventional",
        fit="middle",
        wall_tolerance_mm=0.06,
        lead_radius_mm=3,
        clearance_z_mm=30,
        part=mesh,
        tool_number=1,
        length_register=1,
        **dict(swarf.CUT, gouge_tolerance_mm=0.02),
    )
    stock = camlib.DexelStockSpec((0, -6, 0), (LENGTH, BACK, HEIGHT), cell_size_mm=0.5)
    # Deeper than the tolerance of the part the cut goes only where it is certified to: into the wall.
    part = camlib.SolidCheck("block", "1", mesh, tolerance_mm=0.8, gouge_tolerance_mm=0.025)
    return five_axis_job("swarf", operation, stock, (-10, -10, 40), part, (-20, 0, 0))


# docs/multi-axis.md (8.8) for that wall and a cutter of radius 5 square to its middle: the rulings turn by
# 0.25 / 20 = 0.0125 a mm, and the axis' way is sqrt(1 + (5 * 0.0125)^2) of the wall's. At a ruling's ends, 10 mm from
# its middle, the cut is 5 * 10^2 * 0.0125^2 / 2 / 1.0039 deep.
OVERCUT = 0.0389

HALF = 5.0


def dome_job():
    """A cap of the sphere of radius 40 in rows 0.8 mm apart, a tapered ball leading by 15 degrees."""
    grid = parts.steps(-HALF, HALF, 20)
    cutter = camlib.TaperedBallEndMill(
        "taper6", ball_diameter=6, taper_angle=5, flute_length=14, shank_diameter=10, overall_length=75
    )
    operation = camlib.MultiaxisFinish(
        "finish",
        parts.assembly(cutter),
        camlib.SurfaceMesh(parts.height_field(parts.dome_z, grid, grid), parts.DOME_ERROR),
        camlib.ParallelPasses(),
        camlib.SurfaceAxis(lead_deg=15),
        clearance_z_mm=30,
        stepover_mm=0.8,
        one_way=True,
        **parts.CUT,
    )
    stock = camlib.DexelStockSpec((-HALF, -HALF, 0), (HALF, HALF, 14.25), cell_size_mm=0.5)
    solid = camlib.SurfaceMesh(parts.solid_under(parts.dome_z, grid, grid), parts.DOME_ERROR)
    part = camlib.SolidCheck("dome", "1", solid, tolerance_mm=0.8, gouge_tolerance_mm=0.03)
    return five_axis_job("dome", operation, stock, (0, 0, 40), part, (0, 0, 0))


class FiveAxisJob(unittest.TestCase):
    def decoded(self, job, machine):
        """The cuts of the job's program as the decoder reads them."""
        engine = os.environ.get("CAMLIB_TEST_ENGINE")
        done = post_setups(job.programs(executable=engine), machine)
        self.assertIn("M428", done.lines)
        cuts = [e for e in done.setups[0]["events"] if isinstance(e, Motion) and e.kind == "cut"]
        self.assertGreater(len(cuts), 10)
        return cuts

    def released(self, job, machine):
        engine = os.environ.get("CAMLIB_TEST_ENGINE")
        program = job.post_program(machine=machine, accept={"unchecked_machine"}, executable=engine)
        # Nothing about the moves or the part had to be accepted.
        self.assertEqual(program.findings, ())
        self.assertEqual(program.material["status"], "clear", program.material)
        self.assertEqual(program.material["moves"]["gouges"], 0)
        return program

    def test_a_twisted_wall_is_cut_as_deep_as_it_is_certified_and_no_deeper(self):
        job = swarf_job()
        machine = control(job)
        kinematics = job.setups[0].rotary.kinematics
        # At most 0.2 mm apart, so a point beside two of them is taken 0.1^2 / 10 = 0.001 mm too far off at most.
        way = [
            p
            for m in self.decoded(job, machine)
            for p in poses(kinematics, m, max(4, math.ceil(math.dist(m.curve.start, m.curve.end) / 0.2)))
        ]
        self.assertGreater(max(math.degrees(math.acos(min(1.0, axis[2]))) for _, axis in way), 13)

        def deviation(x, z):
            point = (x, TWIST * (x - LENGTH / 2) * z / HEIGHT, z)
            return min(from_axis(point, pose) for pose in way) - 5

        # Half way along the wall, where the closed form is for: at the foot and the head as deep as it says, half way
        # up not at all. The stations take a sixteenth of the tolerance, the words a few micrometres.
        for z, exact in ((0, -OVERCUT), (HEIGHT / 2, 0), (HEIGHT, -OVERCUT)):
            self.assertAlmostEqual(deviation(LENGTH / 2, z), exact, delta=0.008)
        # And nowhere on the wall outside what the operation allows.
        for x in range(2, LENGTH, 4):
            for z in range(0, HEIGHT + 1, 5):
                self.assertTrue(-0.061 <= deviation(x, z) <= 0.008, (x, z, deviation(x, z)))

        program = self.released(job, machine)
        (allowed,) = program.material["deviations"]
        self.assertEqual((allowed["operation"], allowed["wall_tolerance_mm"]), ("wall", 0.06))
        # The certificate: the closed form, the stations' share for their chords and as much for the turns between
        # them, and its own resolution (a fiftieth).
        self.assertGreater(allowed["certified_mm"], OVERCUT * 0.99)
        self.assertLess(allowed["certified_mm"], OVERCUT + 0.06 / 8 + 0.06 / 50)
        # More than the part's own tolerance, so the moves needed it.
        self.assertGreater(allowed["moves"], 0)
        self.assertIn("operation wall is certified", program.material["detail"])

    def test_a_material_check_of_the_wall_allows_the_same(self):
        # The part as a surface seen from above, in a run of the one setup: again no deeper than 0.025 mm anywhere but
        # on the wall, where the moves go 0.0389 in.
        job = swarf_job()
        target = SurfaceTarget("block", "1", wall_block(), 0)
        checks = replace(CHECKS, material=(MaterialCheck(target, options=Options(gouge_tolerance_mm=0.025)),))
        with Simulation(
            job.stock,
            job.setups[0].tools,
            revision="1",
            initial_position_mm=job.setups[0].initial_position_mm,
            operations=(job.setups[0].operations[0].operation,),
            verification=checks,
            executable=os.environ.get("CAMLIB_TEST_ENGINE"),
        ) as sim:
            updates = [u for u in sim.run_operations() if isinstance(u, VerificationUpdate)]
        (check,) = [u.check for u in updates if u.kind == "material"]
        proof = check["sweep_proof"]
        self.assertEqual(proof["unproven_moves"], 0, proof)
        (allowed,) = proof["certified"]
        self.assertEqual((allowed["operation"], allowed["wall_tolerance_mm"]), ("wall", 0.06))
        self.assertGreater(allowed["certified_mm"], OVERCUT * 0.99)
        self.assertGreater(allowed["moves"], 0)
        self.assertEqual(material_status(check["report"], proof), "clear", (check["report"], proof))

    def test_the_checks_of_a_job_are_told_of_every_swarf_wall_cut_so_far(self):
        job = swarf_job()
        first = job.setups[0]
        # The same wall seen by a second setup whose zero is 5 mm along it.
        frame = camlib.WorkFrame((5, 0, 0))
        wall = replace(first.operations[0].operation, id="again")
        second = replace(first, id="again", operations=(camlib.OperationNode(wall, sources=()),), frame=frame)
        told = [s.config["verification"]["swarf"] for s in replace(job, setups=(first, second)).compile().setups]
        named = [[(w["operation"]["id"], w.get("earlier", False), w["frame"]["origin_mm"]) for w in t] for t in told]
        self.assertEqual(
            named, [[("wall", False, [0, 0, 0])], [("wall", True, [0, 0, 0]), ("again", False, [5, 0, 0])]]
        )
        # The part it was planned against is no matter of the certificate.
        self.assertNotIn("part", told[0][0]["operation"])
        self.assertEqual(told[0][0]["tool"]["id"], first.tools[0].id)

    def test_a_dome_is_left_with_the_scallop_of_its_rows(self):
        job = dome_job()
        machine = control(job)
        kinematics = job.setups[0].rotary.kinematics
        centres, rows = [], []
        for motion in self.decoded(job, machine):
            before = None
            for tip, axis in poses(kinematics, motion, 4):
                # From the sphere's centre: the ball's centre is 3 mm up the axis from the tip.
                centre = [t + 3 * a for t, a in zip(tip, axis)]
                centre[2] -= parts.CENTRE
                size = math.hypot(*centre)
                # A ball that touches the sphere has its centre 43 mm out, within the path error, the mesh's and the
                # words'.
                self.assertAlmostEqual(size, 43, delta=0.01)
                if max(abs(centre[0]), abs(centre[1])) < 4:
                    lean = math.degrees(math.acos(min(1.0, dot(centre, axis) / size)))
                    self.assertAlmostEqual(lean, 15, delta=0.6)
                if before is not None and (before[0] <= 0) != (centre[0] <= 0):
                    s = -before[0] / (centre[0] - before[0])
                    rows.append(math.atan2(*(a + s * (b - a) for a, b in zip(before[1:], centre[1:]))))
                centres.append(centre)
                before = centre
        rows = [a for a in sorted(rows) if abs(a) < 4 / 40]
        self.assertGreaterEqual(len(rows), 8)
        for a, b in zip(rows, rows[1:]):
            psi = b - a
            self.assertLessEqual(psi * 40, 0.8 * 1.02)
            # Two balls of radius 3 whose centres are psi apart 43 mm from the sphere's: the ridge between them.
            ridge = 43 * math.cos(psi / 2) - math.sqrt(9 - (43 * math.sin(psi / 2)) ** 2) - 40
            self.assertGreater(ridge, 0.02)
            # And the lowest that any place of any row leaves the material there.
            n = (0.0, math.sin(a + psi / 2), math.cos(a + psi / 2))
            left = math.inf
            for c in centres:
                out = dot(c, n)
                square = 9 - dot(c, c) + out * out
                if square > 0:
                    left = min(left, out - math.sqrt(square) - 40)
            self.assertAlmostEqual(left, ridge, delta=0.01)
        self.released(job, machine)


if __name__ == "__main__":
    unittest.main()
