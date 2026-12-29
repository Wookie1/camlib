"""Bevel cutting through the Python API (#19): how a bevel is declared, a job that cuts one on tri-dexel stock, its
moves measured from their own tips and axes and the sheet from its rays, and its programs for two controls, read here
again by a reader of the test's own."""

from dataclasses import replace
from functools import lru_cache
import math
from pathlib import Path
import re
import sys
import unittest

import camlib
from camlib import Bevel, BevelCut, BevelOn
from camlib.motion import Arc, AxisJoints, Beam, Motion
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.post import RotarySetup, ToolSetting
from camlib.simulation import (
    OperationUpdate,
    ProtocolError,
    Simulation,
    SimulationError,
    Update,
    VerificationUpdate,
)

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "examples"))
try:
    import bevel_head_post as heads
finally:
    sys.path.pop(0)

THICKNESS = 10
TAN30 = math.tan(math.radians(30))


def plate():
    """A 30 x 24 mm plate, its corners at (16, 16) and (46, 40)."""
    outer = Boundary.polygon(((16, 16), (46, 16), (46, 40), (16, 40)))
    return PlanarRegion("plate", (Component(outer, ()),), 0)


def torch():
    # A slim nozzle: what is tilted over the sheet is what must clear it.
    return camlib.Torch("torch", kerf_width=1.5, nozzle_diameter=4, nozzle_length=40, body_diameter=16, body_length=60)


def cut(**changes):
    values = dict(
        bevels=(BevelOn.outlines(Bevel.v(30, drawn="top", feed_mm_min=900)),),
        feed_mm_min=1200,
        cut_height_mm=4,
        pierce_height_mm=6,
        travel_height_mm=25,
        plunge_mm_min=500,
        torch_clearance_mm=1,
        pierce_delay_s=0.5,
        power_percent=100,
        lead_in=camlib.Lead(1, 2),
        lead_out=camlib.Lead(0, 0),
        pierce_clearance_mm=0.5,
        tool_number=1,
        length_register=1,
    )
    values.update(changes)
    return BevelCut("bevel", values.pop("tool", None) or torch(), values.pop("parts", None) or plate(), **values)


def job(operation=None, *, stock=None, cell=0.5):
    operation = operation or cut()
    box = ((0, 0, 0), (62, 56, THICKNESS))
    setup = camlib.Setup(
        "sheet",
        stock=stock or camlib.DexelStockSpec(*box, cell),
        tools=(operation.tool,),
        operations=(camlib.OperationNode(operation, sources=()),),
        initial_position_mm=(0, 0, 40),
    )
    return camlib.Job("bevel", "1", (setup,))


def run(j):
    motions, report = [], None
    with j.regenerate() as r:
        for item in r:
            if isinstance(item.update, Update):
                motions.append(item.update.motion)
            elif isinstance(item.update, OperationUpdate) and item.update.stage == "end":
                report = item.update.report
        return motions, report, r.states["sheet"]


class Declaration(unittest.TestCase):
    def test_every_shape_is_written_with_its_own_numbers(self):
        some = dict(drawn="land", feed_mm_min=700)
        shapes = [
            (Bevel.v(30, **some), dict(kind="v", angle_deg=30)),
            (Bevel.a(30, **some), dict(kind="a", angle_deg=30)),
            (Bevel.y_top(30, land_mm=2, **some), dict(kind="y_top", angle_deg=30, land_mm=2)),
            (Bevel.y_bottom(30, land_mm=2, **some), dict(kind="y_bottom", angle_deg=30, land_mm=2)),
            (
                Bevel.x(30, 45, top_depth_mm=5, **some),
                dict(kind="x", top_angle_deg=30, bottom_angle_deg=45, top_depth_mm=5),
            ),
            (
                Bevel.k(30, 45, top_depth_mm=4, land_mm=2, **some),
                dict(kind="k", top_angle_deg=30, bottom_angle_deg=45, top_depth_mm=4, land_mm=2),
            ),
        ]
        for bevel, shape in shapes:
            self.assertEqual(bevel.to_dict(), dict(shape=shape, drawn="land", feed_mm_min=700))
        # 12 mm of plate at 60 degrees: twice as much for the beam.
        self.assertAlmostEqual(Bevel.v(60, **some).beam_through_mm(12), 24, places=9)
        self.assertAlmostEqual(shapes[4][0].beam_through_mm(10), 10 * math.sqrt(2), places=9)

    def test_edges_are_chosen_by_loop_and_by_point(self):
        bevel = Bevel.v(30, drawn="top", feed_mm_min=900)
        self.assertEqual(BevelOn.loop(bevel, 1, 0).to_dict()["on"], dict(kind="loop", part=1, hole=0))
        self.assertEqual(BevelOn.loop(bevel, 1).to_dict()["on"], dict(kind="loop", part=1))
        straight = BevelOn.edges([(30, 16)], None).to_dict()
        self.assertEqual(straight, dict(on=dict(kind="edges", points_mm=[[30.0, 16.0]])))

    def test_a_wrong_word_is_refused_where_it_is_written(self):
        with self.assertRaisesRegex(ValueError, "drawn"):
            Bevel.v(30, drawn="middle", feed_mm_min=900)
        with self.assertRaisesRegex(ValueError, "pass_order"):
            cut(pass_order=("face",))
        with self.assertRaisesRegex(ValueError, "height_control"):
            cut(height_control=True)
        with self.assertRaisesRegex(ValueError, "slug"):
            cut(slug="gone")
        with self.assertRaisesRegex(ValueError, "head must be"):
            cut(head="turns")


class BevelJob(unittest.TestCase):
    def test_a_v_bevel_is_cut_at_its_angle(self):
        motions, report, state = run(job())
        self.assertEqual(report["strategy"], "bevel_cut")
        self.assertEqual([c["kind"] for c in report["corners"]], ["loop"] * 4)
        self.assertAlmostEqual(report["max_angle_deg"], 30, places=9)
        self.assertAlmostEqual(report["faces"][0]["beam_through_mm"], 10 / math.cos(math.radians(30)), places=9)
        # Along the side at y = 16 the beam leans over the plate: (0, 0.5, cos 30).
        sides = [
            m
            for m in motions
            if m["kind"] == "cut"
            and m["curve"]["start"][1] == m["curve"]["end"][1]
            and m["curve"]["start"][1] < 28
            and abs(m["curve"]["end"][0] - m["curve"]["start"][0]) > 5
        ]
        self.assertTrue(sides)
        for m in sides:
            self.assertEqual(m["axis"]["law"], "turn")
            self.assertEqual(m["axis"]["angle_rad"], 0)
            x, y, z = m["axis"]["start"]
            self.assertAlmostEqual(x, 0, places=12)
            self.assertAlmostEqual(y, 0.5, places=12)
            self.assertAlmostEqual(z, math.sqrt(3) / 2, places=12)
        # The sheet's rays along X through the plate's middle: between the kerfs they are the plate, whose sides stand
        # (10 - z) tan 30 outside x = 16 and x = 46; the beam keeps 0.005 mm square to them.
        grid = state.grid
        cells = grid["cells"]
        row = int(28 / (56 / cells[1]))
        for k in range(cells[2]):
            z = (k + 0.5) * THICKNESS / cells[2]
            o = (THICKNESS - z) * TAN30 + 0.005 / math.cos(math.radians(30))
            possible, certain = state.ray("x", k * cells[1] + row)
            (most,) = [s for s in possible if s[0] < 31 < s[1]]
            (least,) = [s for s in certain if s[0] < 31 < s[1]]
            for side, edge, sign in ((0, 16 - o, -1), (1, 46 + o, 1)):
                self.assertGreaterEqual((most[side] - edge) * sign, -1e-6)
                self.assertLessEqual((least[side] - edge) * sign, 1e-6)
                self.assertLess(abs(most[side] - edge), 0.5)
                self.assertLess(abs(least[side] - edge), 0.5)

    def test_a_height_field_is_refused(self):
        with self.assertRaisesRegex((SimulationError, ProtocolError, ValueError), "tri-dexel stock"):
            run(job(stock=camlib.StockSpec((0, 0, 0), (62, 56, THICKNESS), 0.5)))

    def test_too_low_a_nozzle_says_how_far_to_raise_it(self):
        with self.assertRaisesRegex(SimulationError, "torch_clearance_mm 1.*raise cut_height_mm by at least"):
            run(job(cut(cut_height_mm=1.5)))

    def test_a_body_starts_where_its_nozzle_ends(self):
        """A 60 mm body on a 10 mm nozzle, leaning 30 degrees: the body's low side is the nearest to the sheet. It stands the
        nozzle's whole length up the beam, so (1 + 30 sin 30) / cos 30 - 10 = 8.475 mm of nozzle height is the least that keeps 1 mm."""
        wide = camlib.Torch(
            "torch", kerf_width=1.5, nozzle_diameter=3, nozzle_length=10, body_diameter=60, body_length=120
        )
        self.assertEqual((wide.stickout_mm, wide.gauge_length_mm), (10, 130))
        self.assertEqual([(h.z_min_mm, h.z_max_mm) for h in wide.holders], [(10, 130)])
        with self.assertRaisesRegex(SimulationError, "torch_clearance_mm 1.*raise cut_height_mm by at least 0.00[56]"):
            run(job(cut(tool=wide, cut_height_mm=8.47, pierce_height_mm=9)))
        _, report, _ = run(job(cut(tool=wide, cut_height_mm=8.48, pierce_height_mm=9)))
        self.assertIsNotNone(report)


COS30, SIN30 = math.cos(math.radians(30)), 0.5
# The beam's axis from a V edge at the sheet's top: half the 1.5 mm kerf and the 0.005 mm kept, square to the face.
OFF = 0.755 / COS30
# Where the torch's rotator and tilt meet, over its gauge line.
PIVOT = 150.0


def changed(post, edit):
    """The post with each written line passed through ``edit`` (None drops it)."""

    class Changed(post):
        def emit(self, *parts):
            line = edit(" ".join(str(p) for p in parts if p is not None and p != ""))
            if line is not None:
                super().emit(line)

    return Changed


def once(pattern, new):
    """An edit of the first line that ``pattern`` is found in: its first match becomes ``new``, or, with None, the line
    is dropped."""
    done = []

    def edit(line):
        if done or not re.search(pattern, line):
            return line
        done.append(line)
        return None if new is None else re.sub(pattern, new, line, count=1)

    edit.done = done
    return edit


def shared(operation, kinematics, box, start, *, cell=2, verification=None):
    """A job of one sheet on a machine with a bevel head."""
    setup = camlib.Setup(
        "sheet",
        stock=None,
        tools=(operation.tool,),
        operations=(camlib.OperationNode(operation, sources=()),),
        initial_position_mm=start,
        rotary=camlib.RotaryMachine(kinematics, (-600, -600, -600), (600, 600, 600)),
        index_position_mm=(0, 0, 250),
        verification=verification,
    )
    return camlib.Job("bevel", "1", (setup,), stock=camlib.DexelStockSpec(*box, cell))


def settings(**change):
    values = dict(
        output_units="mm",
        decimals=4,
        max_feed_mm_min=10000,
        rapid_mm_min=9000,
        max_spindle_rpm=1000,
        max_tool_number=9,
        max_length_register=9,
        tool_changes=True,
        arcs=True,
        max_sweep_rad=math.tau,
    )
    return values | change


def words_of(line):
    code = re.sub(r"\([^)]*\)", " ", line)
    return {w: float(v) for w, v in re.findall(r"([A-Z]+)([+-]?[0-9.]+)", code)}


# LinuxCNC.


def bridge_mill(b_travel_deg=(-60, 60)):
    return heads.five_axis_kins(PIVOT, c_rate_deg_min=20000, b_rate_deg_min=20000, b_travel_deg=b_travel_deg)


def linuxcnc(kinematics, **change):
    words = heads.linuxcnc_words(
        decimals=4,
        axis_tolerance_deg=0.05,
        inverse_time_decimals=4,
        kinematics_words=("M428", "M429"),
        tool_length_wired=True,
        w_at_zero=True,
        blend_mm=0.002,
        **change,
    )
    t = torch()
    setting = ToolSetting.for_tool(t, number=1, length_register=1)
    return heads.linuxcnc_machine(
        "bevel table",
        setting,
        kinematics,
        words,
        dwell_max_s=60,
        planes=("xy",),
        helices=False,
        tool_change_position_mode="preserve_tip",
        **settings(),
    )


SMALL = ((0, 0, 0), (62, 56, THICKNESS))


@lru_cache(maxsize=None)
def small_programs(kind="loops"):
    """The planned program of the small plate, once for all that post it."""
    b_travel = (-60, 60)
    changes = {}
    if kind == "repierced":
        changes = dict(corner_loops=False, repierce_corners=True)
    if kind == "upright":
        changes = dict(bevels=upright())
    if kind == "two sides":
        # V along y = 16 and y = 40 alone, on a head that tilts to one side: their beams lean opposite ways.
        b_travel = (-1, 60)
        changes = dict(bevels=(BevelOn.edges([(31, 16), (31, 40)], Bevel.v(30, drawn="top", feed_mm_min=900)),))
    kinematics = bridge_mill(b_travel)
    j = shared(cut(**changes), kinematics, SMALL, (0, 0, 35))
    return linuxcnc(kinematics), j, tuple(j.programs())


def read_linuxcnc(text):
    """The test's own reading of a program: the fed blocks with the beam on as ``((nozzle, C, B), (nozzle, C, B))``, and
    all that happened, in order. In the 5axiskins kinematics X Y Z are the nozzle, and every axis goes linearly from
    where it stands to where the block says."""
    at = dict(X=None, Y=None, Z=None, C=None, B=None)
    centre = beam = False
    fed, story = [], []
    for line in text.splitlines():
        if line in ("M428", "M429"):
            centre = line == "M428"
            at.update(X=None, Y=None, Z=None)
        elif line in ("M3 S1", "M5"):
            beam = line == "M3 S1"
            story.append("on" if beam else "off")
        elif line.startswith(("G0 ", "G1 ")):
            before = dict(at)
            at.update({k: v for k, v in words_of(line).items() if k in at})
            turned = before["C"] is not None and (before["C"], before["B"]) != (at["C"], at["B"])
            if centre:
                story.append(("turn" if turned else "move", line[:2], beam))
            if line.startswith("G1 ") and beam:
                fed.append((before, dict(at)))
    return fed, story


def upright():
    """Bevels for a sheet no edge of which leans."""
    return (BevelOn.all(Bevel.v(1, drawn="top", feed_mm_min=1200)), BevelOn.all(None))


def upright_path(text, on="M3 S1", off="M5"):
    """An upright beam's way by the words alone: ``(from, to, centre, sweep)`` of every fed block between the words
    that fire and stop it, a line with no centre. ``G2`` turns clockwise and ``G3`` the other way about the centre, I and
    J from where the block starts (LinuxCNC g-code.adoc, G2 G3, center format)."""
    at, beam, out = dict(X=None, Y=None, Z=None), False, []
    for line in text.splitlines():
        code = line.split()[0]
        if line in (on, off):
            beam = line == on
        elif code in ("G0", "G1", "G2", "G3") and "SUPA" not in line:
            words = words_of(line)
            to = {k: words.get(k, v) for k, v in at.items()}
            if beam:
                assert code != "G0"
                a, b = (tuple(p[k] for k in "XYZ") for p in (at, to))
                centre, sweep = None, 0.0
                if code != "G1":
                    centre = (a[0] + words.get("I", 0), a[1] + words.get("J", 0))
                    first, last = (math.atan2(p[1] - centre[1], p[0] - centre[0]) for p in (a, b))
                    turn = last - first
                    sweep = turn % math.tau if code == "G3" else -(-turn % math.tau)
                out.append((a, b, centre, sweep))
            at = to
    return out


def planned_path(program):
    """The same of the plan's own moves."""
    out, beam = [], False
    for e in program.events:
        if isinstance(e, Beam):
            beam = e.power_percent > 0
        elif isinstance(e, Motion) and beam:
            c = e.curve
            arc = isinstance(c, Arc)
            out.append((c.start, c.end, tuple(c.center[:2]) if arc else None, c.sweep_rad if arc else 0.0))
    return out


def on_way(leg, s):
    a, b, centre, sweep = leg
    if centre is None:
        return tuple(p + s * (q - p) for p, q in zip(a, b))
    x, y = a[0] - centre[0], a[1] - centre[1]
    c, d = math.cos(s * sweep), math.sin(s * sweep)
    return (centre[0] + x * c - y * d, centre[1] + x * d + y * c, a[2] + s * (b[2] - a[2]))


def farthest(path, other):
    """How far a place of one path is from the other one, at most (each leg at 33 places)."""

    def off(leg, p):
        a, b, centre, sweep = leg
        if centre is None:
            way = [q - r for r, q in zip(a, b)]
            square = sum(v * v for v in way)
            s = 0 if square == 0 else min(1, max(0, sum((x - r) * v for x, r, v in zip(p, a, way)) / square))
            return math.dist(p, on_way(leg, s))
        turn = math.atan2(p[1] - centre[1], p[0] - centre[0]) - math.atan2(a[1] - centre[1], a[0] - centre[0])
        s = (math.copysign(1, sweep) * turn) % math.tau / abs(sweep)
        return min(math.dist(p, on_way(leg, v)) for v in ((0, 1, s) if s <= 1 else (0, 1)))

    return max(min(off(leg, on_way(own, k / 32)) for leg in other) for own in path for k in range(33))


def nozzle_axis(c, b):
    """The torch's axis by LinuxCNC's own formula: the nozzle is at (L sin B cos C, L sin B sin C, L - L cos B) from
    where it hangs upright, so from it to the pivot, over it by L, is this."""
    b, c = math.radians(b), math.radians(c)
    return (-math.sin(b) * math.cos(c), -math.sin(b) * math.sin(c), math.cos(b))


def along(block, s):
    a, b = block
    return {k: a[k] + s * (b[k] - a[k]) for k in a}


def outside_by(nozzle, axis, z, box=(16, 16, 46, 40)):
    """How far the beam's axis at the height ``z`` is outside the finished plate, square to its nearest side: a V drawn
    at the top stands (10 - z) tan 30 out."""
    run = (nozzle[2] - z) / axis[2]
    x, y = nozzle[0] - run * axis[0], nozzle[1] - run * axis[1]
    o = (THICKNESS - z) * TAN30
    x0, y0, x1, y1 = box
    return max(x0 - o - x, x - x1 - o, y0 - o - y, y - y1 - o) * COS30


class LinuxCNCBevel(unittest.TestCase):
    def test_from_the_operation_to_the_simulated_edge(self):
        # The ticket's own part: a V-bevelled rectangle at 30 degrees, 30 x 24 mm in 10 mm of plate.
        kinematics = bridge_mill()
        machine = linuxcnc(kinematics)
        checks = camlib.StreamChecks(stock_contact=camlib.StockContactOptions())
        j = shared(cut(), kinematics, SMALL, (0, 0, 35), cell=0.5, verification=checks)
        ((program, setup),) = j.programs()
        done = heads.post_linuxcnc_bevel([(program, setup)], machine)
        self.assertLess(done.report["max_tip_deviation_mm"], 0.01)
        self.assertLess(done.report["max_axis_deviation_deg"], 0.05)
        self.assertEqual(done.lines[0], "M429")
        self.assertIn("G64 P0.002 Q0", done.lines)
        on = done.lines.index("M428")
        self.assertEqual(done.lines[on : on + 3], ["M428", "G54", "G43 H1"])
        # The words alone. Along the side at y = 16 the beam meets the sheet's top 0.8718 mm outside it, and the nozzle
        # is 4 mm up the beam, which leans over the plate: y = 16 - 0.8718 + 4 sin 30 = 17.1282, z = 10 + 4 cos 30 =
        # 13.4641.
        fed, story = read_linuxcnc(done.text)
        side = [
            b
            for b in fed
            if abs(b[0]["X"] - b[1]["X"]) > 5 and b[0]["Y"] == b[1]["Y"] and b[0]["Y"] < 28 and b[0]["C"] == b[1]["C"]
        ]
        self.assertTrue(side)
        for a, b in side:
            self.assertAlmostEqual(a["Y"], 16 - OFF + 4 * SIN30, delta=0.001)
            self.assertAlmostEqual(a["Z"], 10 + 4 * COS30, delta=0.001)
            for got, want in zip(nozzle_axis(b["C"], b["B"]), (0, SIN30, COS30)):
                self.assertAlmostEqual(got, want, places=5)
        # No fed block's beam comes nearer to the finished plate than half its kerf, at the top, in the middle and at
        # the bottom, by the kinematics module's own formula. (Beside a corner the distance to one side alone is less
        # than the distance to the plate: there it only has to be outside.)
        nearest = {0: math.inf, 5: math.inf, 10: math.inf}
        for block in fed:
            for s in (0, 0.25, 0.5, 0.75, 1):
                p = along(block, s)
                axis = nozzle_axis(p["C"], p["B"])
                for z in nearest:
                    d = outside_by((p["X"], p["Y"], p["Z"]), axis, z)
                    self.assertGreater(d, 0.3)
                    if 24 < p["X"] < 38 or 24 < p["Y"] < 32:
                        nearest[z] = min(nearest[z], d)
        for d in nearest.values():
            self.assertAlmostEqual(d, 0.755, delta=0.003)
        self.assertEqual((story.count("on"), story.count("off")), (1, 2))  # The header stops the beam too.
        self.assertEqual({e[1] for e in story if isinstance(e, tuple) and e[2]}, {"G1"})
        # The program as it was read back, run on the sheet: nothing but the beam touches it.
        config = j.compile().setups[0].simulation_options()
        options = {k: config[k] for k in ("tools", "stock", "revision", "sweep", "indexed", "verification")}
        moves = [e for e in done.setups[0]["events"] if isinstance(e, Motion)]
        with Simulation(**options, initial_position_mm=moves[0].curve.start) as sim:
            checked = [u.status for u in sim.run(moves) if isinstance(u, VerificationUpdate) and u.status is not None]
            state = sim.state.clone()
        self.assertEqual(set(checked), {"clear"})
        cells = state.grid["cells"]
        row = int(28 / (56 / cells[1]))
        for k in range(cells[2]):
            z = (k + 0.5) * THICKNESS / cells[2]
            o = (THICKNESS - z) * TAN30 + 0.005 / COS30
            possible, certain = state.ray("x", k * cells[1] + row)
            (most,) = [s for s in possible if s[0] < 31 < s[1]]
            (least,) = [s for s in certain if s[0] < 31 < s[1]]
            for end, edge, sign in ((0, 16 - o, -1), (1, 46 + o, 1)):
                # The program is within 0.01 mm of the plan; the rays are 0.5 mm apart.
                self.assertGreaterEqual((most[end] - edge) * sign, -0.012)
                self.assertLessEqual((least[end] - edge) * sign, 0.012)
                self.assertLess(abs(most[end] - edge), 0.5)
                self.assertLess(abs(least[end] - edge), 0.5)

    def test_one_wrong_word_is_refused(self):
        machine, _, setups = small_programs()
        for pattern, says in (
            # The tool centre point kinematics never started; the torch's length, and so its pivot, left out.
            ("M428", "in the joints mode"),
            ("G43 H1", "approach ends at"),
        ):
            edit = once(pattern, None)
            with self.subTest(pattern), self.assertRaisesRegex(ValueError, says):
                heads.post_setups(
                    setups, machine, post=changed(heads.LinuxCNCBevelPost, edit), decoder=heads.LinuxCNCBevelDecoder
                )
            self.assertTrue(edit.done)

        def refused(edit, says):
            post = changed(heads.LinuxCNCBevelPost, edit)
            with self.assertRaisesRegex(ValueError, says):
                heads.post_setups(setups, machine, post=post, decoder=heads.LinuxCNCBevelDecoder)

        def tilted(change):
            """The first block that tilts the head, with one of its words changed."""
            done = []

            def edit(line):
                found = re.search(r"B(-?[0-9.]+)", line)
                if done or found is None or float(found[1]) == 0:
                    return line
                done.append(line)
                return change(line)

            return edit

        def flipped(line):
            return re.sub(r"B(-?)([0-9.]+)", lambda m: "B" + ("" if m[1] else "-") + m[2], line)

        def wound(line):
            c = words_of(line)["C"]
            return re.sub(r"C-?[0-9.]+", f"C{c + 360:g}" if c < 0 else f"C{c - 360:g}", line)

        refused(tilted(flipped), "turns B to|planned")
        refused(tilted(wound), "a whole turn away")
        # The cut's own stop, not the header's: left out, and written as a comment, which stops no torch and is only
        # seen where the program is read back.
        for written, says in ((None, "on_beam emitted no blocks"), ("(M5)", "beam")):
            stops = []

            def burning(line, written=written, stops=stops):
                if line == "M5":
                    stops.append(line)
                    if len(stops) == 2:
                        return written
                return line

            with self.subTest(written=written):
                refused(burning, says)

    def test_a_beam_left_on_while_the_head_turns_is_read_from_the_words(self):
        machine, _, setups = small_programs("repierced")
        ((program, setup),) = setups
        lines = heads.post_linuxcnc_bevel(setups, machine).lines

        def decode(lines):
            decoder = heads.LinuxCNCBevelDecoder(machine, program)
            for line in lines:
                decoder.read([line], dict(id=1, operation="bevel", kind="cut"))
            return decoder

        self.assertTrue(decode(lines).ended)
        stop = [k for k, line in enumerate(lines) if line == "M5"][1]
        with self.assertRaisesRegex(ValueError, "with the beam on"):
            decode(lines[:stop] + lines[stop + 1 :])
        # Straight to the block that turns the head to the next side, and as a feed on the spot.
        turn = next(k for k in range(stop, len(lines)) if lines[k].startswith("G0 ") and " C" in lines[k])
        with self.assertRaisesRegex(ValueError, "left on while the head turns at the rapid rate"):
            decode([*lines[:stop], lines[turn]])
        c = next(words_of(line)["C"] for line in reversed(lines[:stop]) if " C" in line)
        with self.assertRaisesRegex(ValueError, "left on while the head turns over one place"):
            decode([*lines[:stop], "G93", f"G1 C{c + 20:g} F60"])

    def test_a_whole_cut_from_pierce_to_pierce(self):
        machine, _, setups = small_programs("repierced")
        done = heads.post_linuxcnc_bevel(setups, machine)
        fed, story = read_linuxcnc(done.text)
        # One firing for each of the four sides; the header stops the beam once more.
        self.assertEqual((story.count("on"), story.count("off")), (4, 5))
        beam = False
        turns = []
        for e in story:
            if isinstance(e, str):
                beam = e == "on"
                if beam:
                    turns.append(0)
                continue
            what, code, on = e
            self.assertEqual(on, beam)
            # Fed with the beam on, at one direction of the torch; rapid with it off, and there the head turns.
            self.assertEqual(code, "G1" if beam else "G0")
            if beam:
                self.assertEqual(what, "move")
        self.assertEqual(len(turns), 4)
        directions = {tuple(round(v, 6) for v in nozzle_axis(a["C"], a["B"])) for a, _ in fed}
        self.assertEqual(directions, {(0, 0.5, 0.866025), (0, -0.5, 0.866025), (0.5, 0, 0.866025), (-0.5, 0, 0.866025)})
        dwells = [line for line in done.lines if line.startswith("G4 ")]
        self.assertEqual(dwells, ["G4 P0.5"] * 4)

    def test_an_upright_cut_gives_the_rotator_its_turn(self):
        # V on two opposite sides, on a head that tilts one way only: between them the rotator turns half round, on the
        # way along the straight side, and never over one place.
        machine, _, setups = small_programs("two sides")
        done = heads.post_linuxcnc_bevel(setups, machine)
        self.assertGreaterEqual(done.report["turned_on_the_way"], 1)
        fed, _ = read_linuxcnc(done.text)
        turned = 0.0
        for a, b in fed:
            run = math.dist([a[k] for k in "XYZ"], [b[k] for k in "XYZ"])
            if a["C"] != b["C"]:
                self.assertGreater(run, 1e-3)
                if a["B"] == b["B"] == 0:
                    turned += abs(b["C"] - a["C"])
        self.assertGreater(turned, 90)

    def test_a_sheet_that_leans_nowhere_is_cut_on_its_arcs(self):
        # Its lead-in ends in a quarter turn of 2 mm: cut off to a line, that is 2 - 2 cos 45 = 0.59 mm from the plan.
        machine, _, setups = small_programs("upright")
        ((program, _),) = setups
        plan = planned_path(program)
        self.assertTrue(any(centre is not None for _, _, centre, _ in plan))
        done = heads.post_linuxcnc_bevel(setups, machine)
        path = upright_path(done.text)
        self.assertEqual(*(sum(centre is not None for _, _, centre, _ in way) for way in (path, plan)))
        self.assertLess(max(farthest(path, plan), farthest(plan, path)), 0.01)
        self.assertNotIn("M428", done.lines)
        moves = [words_of(line) for line in done.lines if re.match(r"G[0-3] ", line)]
        self.assertFalse([w for w in moves if w.get("B") or w.get("C")])
        cut = []

        def straightened(line):
            if cut or not line.startswith(("G2 ", "G3 ")):
                return line
            cut.append(line)
            return re.sub(r" [IJ]-?[0-9.]+", "", "G1" + line[2:])

        with self.assertRaisesRegex(ValueError, "from the planned move"):
            heads.post_setups(
                setups,
                machine,
                post=changed(heads.LinuxCNCBevelPost, straightened),
                decoder=heads.LinuxCNCBevelDecoder,
            )
        self.assertTrue(cut)

    def test_the_program_waits_for_the_arc(self):
        kinematics = bridge_mill()
        machine = linuxcnc(kinematics, arc_ok=(0, 3))
        _, _, setups = small_programs()
        done = heads.post_linuxcnc_bevel(setups, machine)
        k = done.lines.index("M3 S1")
        wait = ["M66 P0 L3 Q3", "O100 IF [#5399 LT 0]", "M5", "(ABORT, camlib: the arc did not transfer)", "O100 ENDIF"]
        self.assertEqual(done.lines[k + 1 : k + 7], [*wait, "G4 P0.5"])
        with self.assertRaisesRegex(ValueError, "waits for the arc"):
            heads.post_setups(
                setups,
                machine,
                post=changed(heads.LinuxCNCBevelPost, once("^M66", None)),
                decoder=heads.LinuxCNCBevelDecoder,
            )

    def test_what_the_configuration_must_say(self):
        with self.assertRaisesRegex(ValueError, "W stands at 0"):
            heads.linuxcnc_words(
                decimals=4,
                axis_tolerance_deg=0.05,
                inverse_time_decimals=4,
                kinematics_words=("M428", "M429"),
                tool_length_wired=True,
                w_at_zero=False,
                blend_mm=0.002,
            )
        machine, _, setups = small_programs()
        with self.assertRaisesRegex(ValueError, "before the kinematics are stated"):
            heads.post_setups(
                setups,
                machine,
                post=changed(heads.LinuxCNCBevelPost, once("^M429$", None)),
                decoder=heads.LinuxCNCBevelDecoder,
            )


# EDGE Connect.

LARGE = ((0, 0, 0), (170, 140, THICKNESS))
WIDE = (50, 45, 110, 85)


def following(**changes):
    """The 60 x 40 mm plate cut by a head that follows its path, as this control's does."""
    x0, y0, x1, y1 = WIDE
    outer = Boundary.polygon(((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
    values = dict(
        parts=PlanarRegion("plate", (Component(outer, ()),), 0),
        head="follows",
        pierce_height_mm=4,
        lead_in=camlib.Lead(4, 8),
        lead_out=camlib.Lead(3, 8),
        pierce_clearance_mm=1.5,
    )
    return cut(**(values | changes))


def rotator(c_travel_deg=None, pivot_beyond_nozzle_mm=4.0, leans="right"):
    return heads.tilt_rotator(
        torch().gauge_length_mm,
        pivot_beyond_nozzle_mm,
        positive_a_leans=leans,
        travel_at_c_zero_deg=0,
        c_rate_deg_min=20000,
        a_rate_deg_min=20000,
        a_travel_deg=(-50, 50),
        c_travel_deg=c_travel_deg,
    )


def edge_connect(kinematics, **change):
    values = dict(
        decimals=3,
        axis_tolerance_deg=0.05,
        process=("M36 T1", "M37 T1", "G59 V509 F11956"),
        height_words="m07",
        plate_top_mm=THICKNESS,
        retract_height_mm=25,
        travel_at_c_zero_deg=0,
        standoff_tolerance_mm=0.05,
    )
    words = heads.edge_connect_words(**(values | change))
    setting = ToolSetting.for_tool(torch(), number=1, length_register=1)
    return heads.edge_connect_machine("shape cutter", setting, kinematics, words, **settings(decimals=3))


@lru_cache(maxsize=None)
def large_programs(kind="loops"):
    changes = {}
    if kind == "repierced":
        changes = dict(corner_loops=False, repierce_corners=True)
    if kind == "mixed":
        changes = dict(
            bevels=(BevelOn.edges([(80, 45), (50, 65)], Bevel.v(30, drawn="top", feed_mm_min=900)),),
            height_control="straight",
        )
    if kind == "pierced high":
        changes = dict(pierce_height_mm=6)
    j = shared(following(**changes), rotator(), LARGE, (0, 0, 35))
    return tuple(j.programs())


def read_edge_connect(text, leans=1):
    """The test's own reading: the program's point from the start at (0, 0), where the torch leans across its way by A,
    and each cut as its points, ``(x, y, heading, tilt, beam)``. ``leans``: 1 where a positive A leans the torch to the
    right of the way it goes."""
    x = y = tilt = 0.0
    beam = False
    cuts, fired = [], 0
    for line in text.splitlines():
        w = words_of(line)
        code = line.split()[0]
        if code == "M07":
            beam, fired = True, fired + 1
        elif code == "M08":
            beam = False
        elif code == "M75":
            tilt = 0.0
        elif code in ("G00", "G01", "G02", "G03"):
            x1, y1, tilt1 = x + w.get("X", 0), y + w.get("Y", 0), w.get("A", tilt)
            if beam:
                if code == "G01":
                    heading = math.atan2(y1 - y, x1 - x)
                    points = [
                        (x + s * (x1 - x), y + s * (y1 - y), heading, (tilt + s * (tilt1 - tilt)) * leans)
                        for s in (k / 8 for k in range(9))
                    ]
                else:
                    i, j = x + w["I"], y + w["J"]
                    way = 1 if code == "G03" else -1
                    a = math.atan2(y - j, x - i)
                    sweep = (way * (math.atan2(y1 - j, x1 - i) - a)) % math.tau
                    r = math.hypot(x - i, y - j)
                    points = [
                        (i + r * math.cos(t), j + r * math.sin(t), t + way * math.pi / 2, tilt * leans)
                        for t in (a + way * sweep * k / 32 for k in range(33))
                    ]
                cuts.append((code, points))
            x, y, tilt = x1, y1, tilt1
    return cuts, fired


def leaning(heading, tilt):
    """The torch's axis when it leans ``tilt`` degrees to the right of its heading."""
    t = math.radians(tilt)
    return (math.sin(heading) * math.sin(t), -math.cos(heading) * math.sin(t), math.cos(t))


class EdgeConnectBevel(unittest.TestCase):
    def check(self, text, box=WIDE, leans=1):
        """Every beam is off the plate by half its kerf or more, and each side is cut at 0.755 mm from its face: the
        program's point is where the beam meets the sheet's top."""
        cuts, fired = read_edge_connect(text, leans)
        nearest = {0: math.inf, 5: math.inf, 10: math.inf}
        for _, points in cuts:
            for x, y, heading, tilt in points:
                for z in nearest:
                    d = outside_by((x, y, THICKNESS), leaning(heading, tilt), z, box)
                    self.assertGreater(d, 0.3)
                    if 62 < x < 98 or 57 < y < 73:
                        nearest[z] = min(nearest[z], d)
        for d in nearest.values():
            self.assertAlmostEqual(d, 0.755, delta=0.005)
        return cuts, fired

    def test_a_v_bevelled_plate_with_looped_corners(self):
        done = heads.post_edge_connect(large_programs(), edge_connect(rotator()))
        lines = done.lines
        self.assertEqual(
            lines[:10],
            [
                *("G21", "G91", "G40", "M50", "M28", "M75", "M76", "M36 T1", "M37 T1", "G59 V509 F11956"),
            ],
        )
        self.assertEqual(lines[-3:], ["M75", "M76", "M02"])
        fire = next(k for k, line in enumerate(lines) if line.startswith("M07"))
        # 4 mm up a beam at 30 degrees is 3.4641 mm above the plate; it pierces at the same height, for 0.5 s.
        self.assertEqual(lines[fire], "M07 CHT3.464 PHT3.464 PTO0.5")
        self.assertEqual([line for line in lines[fire - 4 : fire] if line[0] != "F"], ["G00 A30", "M29", "M90"])
        # G93, G43 and G59 as a mill has them are not in it, nor any word for Z or C.
        self.assertFalse(
            [line for line in lines if re.match(r"G93|G43|G4[12]|G90", line) or re.search(r" [ZC]-?\d", line)]
        )
        cuts, fired = self.check(done.text)
        self.assertEqual((fired, lines.count("M08")), (1, 1))
        # The four sides in one block each but for the one it starts on, and an arc loop of three quarters of a turn at
        # each corner, in two arcs of no more than half a turn.
        arcs = [points for code, points in cuts if code != "G01"]
        turned = sum(abs(p[-1][2] - p[0][2]) for p in arcs)
        # The lead in and the lead out turn a quarter each.
        self.assertAlmostEqual(turned, 4 * 1.5 * math.pi + math.pi, delta=1e-3)
        self.assertLess(done.report["max_tip_deviation_mm"], 0.01)
        self.assertLess(done.report["max_standoff_deviation_mm"], 0.001)

    def test_a_head_that_leans_the_other_way_takes_the_other_sign(self):
        kinematics = rotator(leans="left")
        j = shared(following(), kinematics, LARGE, (0, 0, 35))
        done = heads.post_edge_connect(j.programs(), edge_connect(kinematics))
        self.assertIn("G00 A-30", done.lines)
        self.check(done.text, leans=-1)

    def test_one_wrong_word_is_refused(self):
        machine, setups = edge_connect(rotator()), large_programs()
        for pattern, new, says in (
            ("A30", "A-30", "degrees from"),
            ("^M90$", None, "path turns by .* at once|rotator"),
            ("^M29$", None, "follower off"),
            ("^M08$", None, "end of the beam was read as"),
            ("CHT3.464", "CHT5.464", "along its beam|meets the plate"),
            ("PTO0.5", "PTO0.2", "the pierce takes 0.2 s"),
            ("^G03", "G02", "circle|meets the plate|at once"),
            ("^F", "F1", "mm/min"),
            ("^G91$", "G90", "absolute program"),
        ):
            edit = once(pattern, new)
            with self.subTest(pattern), self.assertRaisesRegex(ValueError, says):
                heads.post_setups(
                    setups, machine, post=changed(heads.EdgeConnectPost, edit), decoder=heads.EdgeConnectDecoder
                )
            self.assertTrue(edit.done, pattern)

    def test_words_that_mean_something_else_here(self):
        machine = edge_connect(rotator())
        ((program, _),) = large_programs()
        for line, says in (
            ("G93 X0.76", "Bevel Pivot Length"),
            ("G43 H1", "a kerf value"),
            ("M90-", "shortest way"),
            ("G59", "process variable"),
        ):
            with self.subTest(line), self.assertRaisesRegex(ValueError, says):
                heads.EdgeConnectDecoder(machine, program).read([line])

    def test_a_beam_left_on_while_the_head_turns_is_read_from_the_words(self):
        machine = edge_connect(rotator())
        ((program, _),) = setups = large_programs("repierced")
        lines = heads.post_edge_connect(setups, machine).lines

        def decode(lines):
            decoder = heads.EdgeConnectDecoder(machine, program)
            for k, line in enumerate(lines):
                # The program's own end is read without a move to give it to.
                last = k >= len(lines) - 3 and line in ("M75", "M76", "M02")
                decoder.read([line], None if last else dict(id=1, operation="bevel", kind="cut"))
            return decoder

        self.assertTrue(decode(lines).ended)
        stop = lines.index("M08")
        with self.assertRaisesRegex(ValueError, "beam on"):
            decode(lines[:stop] + lines[stop + 1 :])
        for line in ("G00 A0", "G00 X5 A0", "M90", "M76"):
            with self.subTest(line), self.assertRaisesRegex(ValueError, "left on while the head turns"):
                decode([*lines[:stop], line])

    def test_a_rotator_whose_travel_the_loops_do_not_fit(self):
        # Round four corners the path turns 4 x 270 degrees, more than -400 to 400 allows; from side to side with the
        # beam off, each starts within it, from home (M76) where it is wound up.
        kinematics = rotator(c_travel_deg=(-400, 400))
        machine = edge_connect(kinematics)

        def programs(**changes):
            return shared(following(**changes), kinematics, LARGE, (0, 0, 35)).programs()

        with self.assertRaisesRegex(ValueError, "outside its travel"):
            heads.post_edge_connect(programs(), machine)
        done = heads.post_edge_connect(programs(corner_loops=False, repierce_corners=True), machine)
        _, fired = self.check(done.text)
        self.assertEqual((fired, done.lines.count("M08")), (4, 4))
        self.assertGreater(done.lines.count("M76"), 2)
        for b in done.setups[0]["blocks"]:
            self.assertLessEqual(max(abs(b.rotary_start[0]), abs(b.rotary_end[0])), 400)

    def test_a_tilt_that_changes_holds_the_rotator(self):
        # V on two sides, the others straight: the tilt comes and goes on the straight stretch before or after an arc,
        # with the follower off for it.
        machine = edge_connect(rotator())
        done = heads.post_edge_connect(large_programs("mixed"), machine)
        lines = done.lines
        tilting = [k for k, line in enumerate(lines) if line.startswith("G01") and " A" in line]
        self.assertTrue(tilting)
        following_on = None
        for k, line in enumerate(lines):
            if line in ("M28", "M29"):
                following_on = line == "M29"
            if k in tilting:
                self.assertFalse(following_on)
        # The pivot is 4 mm down the beam and the nozzle is planned 4 mm up it, so the control holds the nozzle where the
        # plan has it. The tilt is planned in six steps of its tangent, tan 30 / 6 each; the widest turns 5.50 degrees,
        # over which the planned nozzle runs up to 4 (1 - cos 2.75) = 0.0046 mm inside its circle. In one move of 30
        # degrees it would be 0.136 mm.
        self.assertLess(done.report["max_standoff_deviation_mm"], 0.005)
        # Height control over the straight sides alone.
        self.assertIn("M51", lines)
        self.assertEqual(lines.count("M51"), lines.count("M50") - 1)

    def test_the_control_comes_down_to_its_cut_height_straight(self):
        # Pierced 2 mm further up the beam: 2 cos 30 = 1.732 mm higher, which moves a beam at 30 degrees 1 mm sideways.
        setups = large_programs("pierced high")
        with self.assertRaisesRegex(ValueError, r"30\.0 degrees 1\.000 mm over the plate"):
            heads.post_edge_connect(setups, edge_connect(rotator()))
        done = heads.post_edge_connect(setups, edge_connect(rotator(), pierce_shift_mm=1.0))
        self.assertIn("M07 CHT3.464 PHT5.196 PTO0.5", done.lines)

    def test_heights_as_process_variables(self):
        done = heads.post_edge_connect(large_programs(), edge_connect(rotator(), height_words="g59"))
        k = done.lines.index("M07")
        self.assertEqual(done.lines[k - 3 : k], ["G59 V601 F0.5", "G59 V602 F100", "G59 V603 F3.464"])

    def test_a_plan_for_a_free_head_is_refused(self):
        kinematics = rotator()
        free = following(head="free")
        with self.assertRaisesRegex(ValueError, 'head="follows"'):
            heads.post_edge_connect(shared(free, kinematics, LARGE, (0, 0, 35)).programs(), edge_connect(kinematics))

    def test_the_decoded_program_is_the_plan(self):
        ((program, _),) = setups = large_programs()
        done = heads.post_edge_connect(setups, edge_connect(rotator()))
        cut_moves = [e for e in done.setups[0]["events"] if isinstance(e, Motion) and e.kind != "rapid"]
        self.assertTrue(all(isinstance(e.axis, AxisJoints) for e in cut_moves))
        planned = [e["motion"] if "motion" in e else e for e in map(as_dict, program.events)]
        planned = [m for m in planned if "curve" in m and m["kind"] not in ("rapid", "plunge")]
        first, last = planned[0]["curve"]["start"], planned[-1]["curve"]["end"]
        for got, want in ((cut_moves[0].curve.start, first), (cut_moves[-1].curve.end, last)):
            self.assertLess(math.dist(got, want), 0.01)
        # As long a way: the cut, its loops and its leads.
        lengths = [
            sum(math.dist(*ends) for ends in moves)
            for moves in (
                [(e.curve.start, e.curve.end) for e in cut_moves],
                [(m["curve"]["start"], m["curve"]["end"]) for m in planned],
            )
        ]
        self.assertAlmostEqual(lengths[0], lengths[1], delta=0.05)


class WholeProgram(unittest.TestCase):
    """``Job.post_program``, as an application releases a program: planned, written, read back and run on the sheet."""

    def posted(self, operation, kinematics, machine, post, decoder, box, start, index):
        checks = camlib.StreamChecks(stock_contact=camlib.StockContactOptions())
        j = shared(operation, kinematics, box, start, cell=1, verification=checks)
        j = replace(j, setups=(replace(j.setups[0], index_position_mm=index),))
        shown = []

        def show(step):
            if isinstance(step.update, Update):
                shown.append((step.line, step.update.motion))
            self.sheet = step.state

        done = j.post_program(machine=machine, post=post, decoder=decoder, accept={"unchecked_machine"}, on_replay=show)
        # No rapid, plunge or cut of the torch touches the sheet but with its beam.
        self.assertEqual(done.findings, ())
        self.assertEqual(done.accepted, ("unchecked_machine",))
        self.assertEqual(done.motions, len(shown))
        return done, shown

    def edges(self, state, box, y):
        """The sides along X of the plate ``box`` stand (10 - z) tan 30 outside the drawing, on the sheet as the program
        leaves it."""
        x0, _, x1, _ = box
        grid = state.grid
        cells, spec = grid["cells"], grid["spec"]
        row = int((y - spec["min_mm"][1]) / ((spec["max_mm"][1] - spec["min_mm"][1]) / cells[1]))
        middle = (x0 + x1) / 2
        for k in range(cells[2]):
            z = (k + 0.5) * THICKNESS / cells[2]
            o = (THICKNESS - z) * TAN30 + 0.005 / COS30
            possible, certain = state.ray("x", k * cells[1] + row)
            (most,) = [s for s in possible if s[0] < middle < s[1]]
            (least,) = [s for s in certain if s[0] < middle < s[1]]
            for end, edge, sign in ((0, x0 - o, -1), (1, x1 + o, 1)):
                # The program is within 0.01 mm of the plan; the rays are 1 mm apart.
                self.assertGreaterEqual((most[end] - edge) * sign, -0.012)
                self.assertLessEqual((least[end] - edge) * sign, 0.012)
                self.assertLess(abs(most[end] - edge), 1)
                self.assertLess(abs(least[end] - edge), 1)

    def test_linuxcnc_from_where_the_torch_stands_over_its_start(self):
        # The index position is the torch at the setup's start: the program goes there first.
        kinematics, start = bridge_mill(), (0, 0, 35)
        index = kinematics.linear(start, (0, 0), torch().gauge_length_mm)
        posts = heads.LinuxCNCBevelPost, heads.LinuxCNCBevelDecoder
        self.posted(cut(), kinematics, linuxcnc(kinematics), *posts, SMALL, start, index)
        self.edges(self.sheet, (16, 16, 46, 40), 28)

    def test_edge_connect_from_where_the_torch_stands(self):
        # No index position: the control's program has none, and its head stands upright at 0 as it starts.
        kinematics = rotator()
        machine = replace(edge_connect(kinematics), rotary_setup=RotarySetup(start_rotary_deg=(0.0, 0.0)))
        posts = heads.EdgeConnectPost, heads.EdgeConnectDecoder
        done, shown = self.posted(following(), kinematics, machine, *posts, LARGE, (0, 0, 35), None)
        self.edges(self.sheet, WIDE, 65)
        # An arc is read as many chords, more than one checked record holds: each is the arc's own line.
        lines = done.text.splitlines()
        turning = 0
        for line, motion in shown:
            code = lines[line - 1].split()[0]
            if motion["feed_mm_min"] is None:
                continue
            axis = motion["axis"]
            if abs(axis["from_rad"][0] - axis["to_rad"][0]) > 1e-9:
                self.assertIn(code, ("G02", "G03"))
                turning += 1
            else:
                self.assertEqual(code, "G01")
        self.assertGreater(turning, 64)


def as_dict(event):
    return event.to_dict() if hasattr(event, "to_dict") else event


if __name__ == "__main__":
    unittest.main()
