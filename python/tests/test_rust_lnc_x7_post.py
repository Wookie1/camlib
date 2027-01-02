"""Named LNC M5800 / SYIL X7 post parity: single-pass Rust vs two-pass Python."""

from dataclasses import asdict, replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import camlib
from camlib._buffers import native
from camlib.export import ExportRefused
from camlib.jobs import canned_pecks_at_output
from camlib.motion import Arc, Coolant, Helix, Line, Motion, Program, Spindle, ToolChange, WorkFrame, WorkOffset
from camlib.post import LoweringOptions, ToolSetting, post_job, post_job_input
from test_lnc_x7_post import ACCEPT, APPROACH_Z, HOLES, OEM, SETTINGS, job as x7_job, machine as x7_machine
from test_rust_post import ROOT, example, plain


def x7_module():
    return example("lnc_x7_post")


def python_x7_release(job, machine, accept, setup="top", program_number=None):
    x7 = x7_module()
    with TemporaryDirectory() as directory:
        path = Path(directory) / "X7.NC"
        try:
            p = x7.post_x7(
                job,
                setup,
                machine=machine,
                path=path,
                accept=set(accept),
                program_number=program_number,
            )
        except ExportRefused as refused:
            return dict(released=False, statuses=list(refused.statuses), findings=refused.findings)
        return dict(
            released=True,
            text=path.read_text(),
            lines=p.lines,
            motions=p.motions,
            findings=p.findings,
            accepted=list(p.accepted),
            unchecked=list(p.unchecked),
            machine=p.machine,
        )


def machine_for_job(job, **settings):
    x7 = x7_module()
    header = job.compile().setup("top").program_header()
    start = header.initial_position_mm
    # Read declared tool_number / length_register from the setup's operations.
    regs = {}
    for node in job.setups[0].operations:
        op = getattr(node, "operation", node)
        if hasattr(op, "tool") and hasattr(op, "tool_number") and hasattr(op, "length_register"):
            regs.setdefault(op.tool.id, (op.tool_number, op.length_register))
    tools = [
        ToolSetting.for_tool(
            t,
            number=regs.get(t.id, (i, i))[0],
            length_register=regs.get(t.id, (i, i))[1],
            position_after_mm=start,
        )
        for i, t in enumerate(header.tools, 1)
    ]
    if settings.pop("with_wear_d", False):
        tools = [replace(t, diameter_register=50 + i) for i, t in enumerate(tools, 1)]
    values = dict(
        m_codes=settings.pop("m_codes", OEM),
        arc_radius_tolerance_mm=settings.pop("arc_radius_tolerance_mm", 0.002),
        work_to_machine=settings.pop("work_to_machine", WorkFrame()),
        linear_xy_rapids=True,
        **SETTINGS,
    )
    values.update(settings)
    return x7.define_x7_machine("X7 test mill", tuple(tools), **values)


def with_table_changes(job, machine):
    setup = job.setups[0]
    return replace(job, setups=(replace(setup, tool_change=camlib.ToolChangeTable.from_machine(machine)),))


def flat(name, diameter=6.0):
    return camlib.ToolAssembly(
        name,
        camlib.EndMill(
            name,
            name=name,
            diameter=diameter,
            flute_length=20,
            overall_length=60,
            shank_diameter=diameter,
            center_cutting=True,
        ),
        35,
        60,
        (camlib.HolderSection(35, 60, diameter, diameter),),
    )


def program(tools, events, start=(0.0, 0.0, 20.0)):
    """(a program of these events, a machine that holds its tools)."""
    table = tuple(
        ToolSetting.for_tool(t, number=n, length_register=n, position_after_mm=start) for n, t in enumerate(tools, 1)
    )
    m = x7_module().define_x7_machine(
        "X7 program test",
        table,
        m_codes=OEM,
        arc_radius_tolerance_mm=0.002,
        work_to_machine=WorkFrame(),
        linear_xy_rapids=True,
        **{**SETTINGS, "max_tool_number": 99},
    )
    p = Program(
        id="x7",
        revision="1",
        tolerance_mm=0.01,
        frame=WorkFrame(),
        initial_position_mm=start,
        tools=tuple(tools),
        events=tuple(events),
    )
    return p, m


def python_program(p, m):
    """The program of post_x7's two passes, from events."""
    from camlib.post import post_events

    x7 = x7_module()

    def posted(**known):
        post = type("Pass", (x7.X7Post,), known)
        lowering = LoweringOptions(native_arcs=True)
        chunks = post_events(p, p.events, machine=m, post=post, decoder=x7.X7Decoder, lowering=lowering)
        return "".join(c.text for c in chunks)

    ops, spindles = [], []
    draft = posted(tool_zmin={}, record_ops=ops, record_spindles=spindles)
    return posted(tool_zmin=x7.tool_zmin(draft), tool_ops=tuple(ops), tool_spindles=tuple(spindles))


def rust_program(p, m):
    source = dict(program=p.to_dict(), machine=m.to_dict(), lowering=asdict(LoweringOptions(native_arcs=True)))
    return json.loads(native.post_program(json.dumps(source)))["program"]


class RustLncX7PostTest(unittest.TestCase):
    def test_an_operation_inside_one_canned_cycle_has_its_name(self):
        # The spot drill's only hole starts at the approach pose, so every
        # move of the first tool is in its G81: the name is still its own.
        base = x7_job()
        setup = base.setups[0]
        spot = camlib.Drilling(
            "spot",
            setup.tools[0],
            HOLES[:1],
            0.5,
            APPROACH_Z,
            retract_z_mm=11,
            canned_cycle=True,
            feed_mm_min=150,
            retract_feed_mm_min=6000,
            spindle_rpm=6000,
            coolant="flood",
            tool_number=1,
            length_register=1,
        )
        ream = camlib.OperationNode(replace(setup.operations[-1].operation, centers_mm=HOLES[:1]), sources=())
        j = replace(base, setups=(replace(setup, operations=(camlib.OperationNode(spot, sources=()), ream)),))
        m = x7_machine(j)
        text = self.assert_job(with_table_changes(j, m), m)["program"]
        self.assertIn("(SPOT)\nT1 M06 ", text)
        self.assertIn("(REAM)\nM01\nT2 M06 ", text)
        self.assertEqual((text.count("(SPOT)"), text.count("(REAM)")), (1, 1))

    def test_an_arc_in_a_vertical_plane_counts_down_to_its_lowest_point(self):
        import random

        start = (0.0, 0.0, 20.0)
        a, b = flat("a"), flat("b", 8.0)

        def table(n, t):
            return ToolChange(tool=t.id, number=n, length_register=n, position_after_mm=start)

        second = (
            Spindle(0, "cw"),
            table(2, b),
            Spindle(3000, "cw"),
            Motion(90, "flat", "b", Line(start, (0.0, 0.0, 5.0)), kind="rapid"),
            Motion(91, "flat", "b", Line((0.0, 0.0, 5.0), start), kind="rapid"),
            Spindle(0, "cw"),
        )
        half = (
            Motion(1, "groove", "a", Line(start, (0.0, 0.0, 0.0)), 300.0, kind="plunge"),
            Motion(
                2,
                "groove",
                "a",
                Arc((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (5.0, 0.0, 0.0), -math.pi, plane="xz"),
                600.0,
                kind="cut",
            ),
            Motion(3, "out", "a", Line((10.0, 0.0, 0.0), (10.0, 0.0, 20.0)), 3000.0, kind="retract"),
        )
        p, m = program((a, b), (WorkOffset(1), table(1, a), Spindle(6000, "cw"), *half, *second))
        text = python_program(p, m)
        self.assertEqual(rust_program(p, m), text)
        self.assertIn("(T1 D=6. CR=0. - ZMIN=-5. - FLAT END MILL)\n", text)
        # Named where it changes on one tool.
        self.assertIn("G02 X10. Z0. K0. I5. F600.\n(OUT)\nG01 Z20. F3000.\n", text)
        self.assertIn("G53 G00 Z0.\nG49\n(FLAT)\nM01\n", text)

        # Any arc up to a half turn, in both planes and both directions: the
        # two posts agree, and the tool list says what the arc itself reaches.
        rng = random.Random(864)
        for case in range(60):
            plane = rng.choice(("xz", "yz"))
            u, v = (2, 0) if plane == "xz" else (1, 2)
            r, t0 = rng.uniform(1, 9), rng.choice((rng.uniform(0, math.tau), rng.randrange(4) * math.pi / 2))
            sweep = rng.choice((-1, 1)) * rng.choice((rng.uniform(0.2, 3.1), math.pi / 2, math.pi))
            begin, center = (0.0, 0.0, 2.0), [0.0, 0.0, 2.0]
            center[u] -= r * math.cos(t0)
            center[v] -= r * math.sin(t0)

            def at(angle):
                point = list(center)
                point[u] += r * math.cos(angle)
                point[v] += r * math.sin(angle)
                return tuple(point)

            end = at(t0 + sweep)
            moves = (
                Motion(1, "arc", "a", Line(start, begin), 300.0, kind="plunge"),
                Motion(2, "arc", "a", Arc(begin, end, tuple(center), sweep, plane=plane), 600.0, kind="cut"),
                Motion(3, "arc", "a", Line(end, (end[0], end[1], 30.0)), 3000.0, kind="retract"),
            )
            p, m = program((a, b), (WorkOffset(1), table(1, a), Spindle(6000, "cw"), *moves, *second))
            with self.subTest(case=case, plane=plane, sweep=sweep, t0=t0):
                text = python_program(p, m)
                self.assertEqual(rust_program(p, m), text)
                said = float(text.partition("ZMIN=")[2].partition(" ")[0])
                lowest = min(at(t0 + sweep * i / 2000)[2] for i in range(2001))
                self.assertAlmostEqual(said, lowest, delta=0.003)

    def test_the_tool_list_holds_every_tool(self):
        start = (0.0, 0.0, 20.0)
        tools = [flat(f"t{i}") for i in range(90)]
        events = (
            WorkOffset(1),
            ToolChange(tool="t0", number=1, length_register=1, position_after_mm=start),
            Spindle(6000, "cw"),
            Motion(1, "o", "t0", Line(start, (0.0, 0.0, 5.0)), kind="rapid"),
            Spindle(0, "cw"),
        )
        p, m = program(tools, events)
        text = python_program(p, m)
        self.assertEqual(rust_program(p, m), text)
        self.assertEqual(sum(line.startswith("(T") for line in text.splitlines()), 90)

    def assert_job(self, job, machine, accept=("unchecked_machine",), lowering=None):
        if lowering is None:
            lowering = LoweringOptions(native_arcs=True)
        x7 = x7_module()
        python = python_x7_release(job, machine, set(accept))
        planned, _ = canned_pecks_at_output(job, "top", machine)
        source = post_job_input(planned, "top", machine=machine, accept=accept, lowering=lowering)
        rust = post_job(source)
        self.assertEqual(rust["posting"]["definition"]["machine"], plain(machine.to_dict()))
        self.assertEqual(rust["posting"]["definition"]["post_version"], x7.X7Post.version)
        self.assertEqual(rust["posting"]["definition"]["decoder_version"], x7.X7Decoder.version)
        self.assertEqual(rust["released"], python["released"])
        self.assertEqual(rust["findings"], plain(python["findings"]))
        if python["released"]:
            self.assertEqual(rust["program"], python["text"])
            for key in ("lines", "motions", "accepted", "unchecked", "machine"):
                self.assertEqual(rust[key], plain(python[key]), key)
        else:
            self.assertIsNone(rust["program"])
            self.assertEqual(rust["refused"]["statuses"], python["statuses"])
        return rust

    def test_baseline_x7_job_and_release_gate(self):
        m = x7_machine(x7_job())
        j = x7_job(camlib.ToolChangeTable.from_machine(m))
        rust = self.assert_job(j, m)
        self.assertTrue(rust["released"])
        self.assertIn("(T1 D=5. CR=0. TAPER=118DEG - ZMIN=0.5 - DRILL)\n", rust["program"])
        self.assertIn("(T2 D=5.2 CR=0. - ZMIN=4. - FLAT END MILL)\n", rust["program"])
        self.assertIn("G90 G94 G17 G49 G40 G80\nG21\nG61\n", rust["program"])
        self.assertIn("G53 G00 Z0.\nG49\n(REAM)\nM01\nT2 M06 (R52)\n", rust["program"])
        self.assertIn("G04 P3000\n", rust["program"])
        self.assertIn("G28 G91 X0. Y0.\nG90\nM30\n%\n", rust["program"])

        # Without accepting unchecked_machine, nothing is released.
        refused = self.assert_job(j, m, accept=())
        self.assertFalse(refused["released"])
        self.assertIsNone(refused["program"])
        self.assertEqual(refused["refused"]["statuses"], ["unchecked_machine"])

        # Synthetic golden job fixture parity.
        fixture = ROOT / "fixtures/posts/rust/lnc-x7-drill"
        self.assertEqual(rust["program"], fixture.with_suffix(".nc").read_text())
        source = plain(
            post_job_input(
                j, "top", machine=m, accept=("unchecked_machine",), lowering=LoweringOptions(native_arcs=True)
            )
        )
        source["manifest"]["run"]["id"] = "lnc-x7-drill-fixture"
        self.assertEqual(source, json.loads(fixture.with_suffix(".json").read_text()))

    def test_cycles_tapping_compensation_and_native_arcs_parity(self):
        from test_cutter_compensation import job as contour_job
        from test_drill_cycles import boring_job, job as drill_job
        from test_tapping import job as tap_job, tapping

        cases = [
            (drill_job(), {}, "G81 "),
            (drill_job(dwell_s=0.5), dict(dwell_max_s=1e5), "G82 "),
            (drill_job(peck_mm=1.5), dict(peck_return_mm=0.254), "G83 "),
            (drill_job(peck_mm=1.5, peck_mode="chip_break"), dict(chip_break_return_mm=0.254), "G73 "),
            (boring_job(), {}, "G85 "),
            (boring_job(dwell_s=0.4), dict(dwell_max_s=1e5), "G89 "),
            (boring_job(spindle_stop=True), {}, "G86 "),
            (tap_job(tapping), dict(rigid_tapping_m29=True), "M29 S600\nG84 "),
            (tap_job(lambda tap: tapping(tap, hand="left")), dict(rigid_tapping_m29=True), "M29 S600\nG74 "),
            (contour_job(compensation="wear"), dict(with_wear_d=True), "G01 G41 "),
        ]
        for j_raw, opts, snippet in cases:
            with self.subTest(snippet=snippet):
                m = machine_for_job(j_raw, **opts)
                j = with_table_changes(j_raw, m)
                rust = self.assert_job(j, m)
                self.assertTrue(rust["released"])
                self.assertIn(snippet, rust["program"])
                if opts.get("rigid_tapping_m29"):
                    self.assertIn("M28\nG80\n", rust["program"])

        # Helical entry lowering (helices=False) + native XY arcs in a circular pocket.
        from camlib.planar import Boundary, Component, PlanarRegion

        em6 = camlib.ToolAssembly(
            "em6",
            camlib.EndMill(
                "em6",
                diameter=6.0,
                flute_length=20.0,
                overall_length=60.0,
                shank_diameter=6.0,
                center_cutting=True,
            ),
            35.0,
            60.0,
            (camlib.HolderSection(35.0, 60.0, 6.0, 6.0),),
        )
        circ = PlanarRegion("bore", (Component(Boundary.circle((15.0, 15.0), 10.0)),))
        pocket = camlib.Pocket(
            "round_pocket",
            em6,
            circ,
            10.0,
            8.0,
            2.0,
            2.5,
            20.0,
            entry=camlib.HelicalEntry(angle_deg=3.0, radius_mm=2.0),
            feed_mm_min=600.0,
            plunge_mm_min=200.0,
            spindle_rpm=6000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        setup = camlib.Setup(
            "top",
            stock=camlib.StockSpec((0, 0, 0), (30, 30, 10), 0.5),
            tools=(em6,),
            operations=(camlib.OperationNode(pocket, sources=()),),
            initial_position_mm=(15.0, 15.0, 25.0),
        )
        j_circ_raw = camlib.Job("x7-circ", "1", (setup,))
        m_circ = machine_for_job(j_circ_raw)
        j_circ = with_table_changes(j_circ_raw, m_circ)
        rust_circ = self.assert_job(j_circ, m_circ)
        self.assertTrue(rust_circ["released"])
        self.assertGreater(rust_circ["posting"]["arc_output"]["native"], 0)
        self.assertGreater(rust_circ["posting"]["arc_output"]["lines_machine"], 0)
        self.assertTrue("G02 " in rust_circ["program"] or "G03 " in rust_circ["program"])

    def test_program_golden_and_vertical_plane_arcs(self):
        x7 = x7_module()
        drill_holder = (camlib.HolderSection(35, 60, 6, 6),)
        tool = camlib.ToolAssembly(
            "flat6",
            camlib.EndMill(
                "em6",
                name="6 mm flat",
                diameter=6.0,
                flute_length=20,
                overall_length=60,
                shank_diameter=6.0,
                center_cutting=True,
            ),
            35,
            60,
            drill_holder,
        )
        start = (0.0, 0.0, 20.0)
        table = (ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=start),)
        m = x7.define_x7_machine(
            "X7 program test",
            table,
            m_codes=OEM,
            arc_radius_tolerance_mm=0.002,
            work_to_machine=WorkFrame(),
            linear_xy_rapids=True,
            program_number=1001,
            **SETTINGS,
        )
        # Program with vertical rapid, plunge, XY 90° arc (G17), XZ 90° arc (G18),
        # YZ 90° arc (G19), and a full-turn 360° XZ arc split into two native
        # 180° G18 arcs (dipping to Z = -6.0, verifying split-arc ZMIN parity).
        events = (
            WorkOffset(1),
            ToolChange(tool=tool.id, number=1, length_register=1, position_after_mm=start),
            Spindle(6000, "cw"),
            Coolant("flood"),
            Motion(1, "arcs", tool.id, Line(start, (0.0, 0.0, 5.0)), kind="rapid"),
            Motion(2, "arcs", tool.id, Line((0.0, 0.0, 5.0), (0.0, 0.0, 0.0)), 300.0, kind="plunge"),
            Motion(
                3,
                "arcs",
                tool.id,
                Arc((0.0, 0.0, 0.0), (10.0, 10.0, 0.0), (10.0, 0.0, 0.0), -math.pi / 2, plane="xy"),
                600.0,
                kind="cut",
            ),
            Motion(
                4,
                "arcs",
                tool.id,
                Arc((10.0, 10.0, 0.0), (15.0, 10.0, -5.0), (15.0, 10.0, 0.0), -math.pi / 2, plane="xz"),
                600.0,
                kind="cut",
            ),
            Motion(
                5,
                "arcs",
                tool.id,
                Arc((15.0, 10.0, -5.0), (15.0, 15.0, 0.0), (15.0, 10.0, 0.0), math.pi / 2, plane="yz"),
                600.0,
                kind="cut",
            ),
            Motion(
                6,
                "arcs",
                tool.id,
                Arc((15.0, 15.0, 0.0), (15.0, 15.0, 0.0), (21.0, 15.0, 0.0), 2 * math.pi, plane="xz"),
                600.0,
                kind="cut",
            ),
            Motion(7, "arcs", tool.id, Line((15.0, 15.0, 0.0), (15.0, 15.0, 20.0)), 3000.0, kind="retract"),
            Coolant("off"),
            Spindle(0, "cw"),
        )
        p = Program(
            id="lnc-x7-program",
            revision="1",
            tolerance_mm=0.01,
            frame=WorkFrame(),
            initial_position_mm=start,
            tools=(tool,),
            events=events,
        )
        lowering = LoweringOptions(native_arcs=True)
        # Run Python two-pass flow directly via post_events to compare exact bytes.
        from camlib.post import post_events

        ops, spindles = [], []
        first_cls = type("First", (x7.X7Post,), {"tool_zmin": {}, "record_ops": ops, "record_spindles": spindles})
        draft = "".join(
            c.text for c in post_events(p, p.events, machine=m, post=first_cls, decoder=x7.X7Decoder, lowering=lowering)
        )
        zmin = x7.tool_zmin(draft)
        final_cls = type(
            "Final",
            (x7.X7Post,),
            {"tool_zmin": zmin, "tool_ops": tuple(ops), "tool_spindles": tuple(spindles)},
        )
        py_text = "".join(
            c.text for c in post_events(p, p.events, machine=m, post=final_cls, decoder=x7.X7Decoder, lowering=lowering)
        )
        source = dict(program=p.to_dict(), machine=m.to_dict(), lowering=asdict(lowering))
        rust = json.loads(native.post_program(json.dumps(source)))
        self.assertEqual(rust["program"], py_text)
        self.assertIn("G18\n", rust["program"])
        self.assertIn("G19\n", rust["program"])
        self.assertIn("ZMIN=-6.", rust["program"])
        self.assertIn("X27. Z0. K0. I6.\nX15. Z0. K0. I-6.\n", rust["program"])

        fixture = ROOT / "fixtures/posts/rust/lnc-x7-program"
        self.assertEqual(json.loads(fixture.with_suffix(".json").read_text()), plain(source))
        self.assertEqual(fixture.with_suffix(".nc").read_text(), py_text)

        # Also verify lowered-arc ZMIN parity on the same 360° XZ arc when
        # native_arcs is disabled (lowered chords dip to Z = -5.999).
        lowered_opts = LoweringOptions(native_arcs=False)
        ops_l, spindles_l = [], []
        first_l = type("FirstL", (x7.X7Post,), {"tool_zmin": {}, "record_ops": ops_l, "record_spindles": spindles_l})
        draft_l = "".join(
            c.text
            for c in post_events(p, p.events, machine=m, post=first_l, decoder=x7.X7Decoder, lowering=lowered_opts)
        )
        final_l = type(
            "FinalL",
            (x7.X7Post,),
            {"tool_zmin": x7.tool_zmin(draft_l), "tool_ops": tuple(ops_l), "tool_spindles": tuple(spindles_l)},
        )
        py_lowered = "".join(
            c.text
            for c in post_events(p, p.events, machine=m, post=final_l, decoder=x7.X7Decoder, lowering=lowered_opts)
        )
        rust_lowered = json.loads(
            native.post_program(
                json.dumps(dict(program=p.to_dict(), machine=m.to_dict(), lowering=asdict(lowered_opts)))
            )
        )
        self.assertEqual(rust_lowered["program"], py_lowered)
        self.assertIn("ZMIN=-5.999", rust_lowered["program"])

    def test_same_tool_rpm_and_coolant_continuation_parity(self):
        from test_drill_cycles import tools

        drill, _ = tools()
        common = dict(retract_feed_mm_min=6000, tool_number=1, length_register=1)
        ops = (
            camlib.Drilling(
                "first", drill, HOLES[:1], 0.5, 12, feed_mm_min=150, spindle_rpm=6000, coolant="flood", **common
            ),
            camlib.Drilling(
                "faster", drill, HOLES[1:], 0.5, 12, feed_mm_min=150, spindle_rpm=8000, coolant="flood", **common
            ),
            camlib.Drilling(
                "slower_dry", drill, ((14, 6),), 0.5, 12, feed_mm_min=150, spindle_rpm=4000, coolant="off", **common
            ),
            camlib.Drilling(
                "back_flood", drill, ((14, 12),), 0.5, 12, feed_mm_min=150, spindle_rpm=4000, coolant="flood", **common
            ),
        )
        setup = camlib.Setup(
            "top",
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
            tools=(drill,),
            operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
            initial_position_mm=(*HOLES[0], APPROACH_Z),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        )
        j_plain = camlib.Job("x7-same-tool", "1", (setup,))
        m = machine_for_job(j_plain, dwell_max_s=1e5)
        j = with_table_changes(j_plain, m)
        rust = self.assert_job(j, m)
        self.assertIn("S8000 M03\nG04 P3000\n", rust["program"])
        self.assertIn("S4000 M03\nG04 P3000\nM09\n", rust["program"])

    def test_comments_unicode_custom_oem_and_program_number_parity(self):
        cases = [
            (
                "parentheses and symbols",
                '1½" End mill (short) 90° × 20',
                'Fräser 2-¾" / 1\u20442" ±0.01 ⌀5.2 (H7)',
                OEM,
                1001,
            ),
            (
                "Vietnamese, machining units, circled digits, and decomposed Unicode accents",
                "Mũi khoan số 1 Drill 5㎜ Tool ① A\u0341 A\u0340 u\u0344",
                "Mu\u0303i so\u0302\u0301 Fr\u0061\u0308ser o\u0302\u0323 \u212a\u0301 \u212b",
                OEM,
                1001,
            ),
            (
                "custom OEM M codes and program number",
                "A) S9000 (B",
                "Reamer – café naïve ß",
                dict(
                    tool_change="M26",
                    spindle_cw="M13",
                    spindle_ccw="M14",
                    spindle_off="M15",
                    flood="M18",
                    coolant_off="M19",
                ),
                2042,
            ),
        ]
        for label, drill_name, reamer_name, m_codes, prog_no in cases:
            with self.subTest(label):
                j0 = x7_job(drill_name=drill_name, reamer_name=reamer_name)
                m = x7_machine(j0, m_codes=m_codes, program_number=prog_no)
                j = x7_job(
                    camlib.ToolChangeTable.from_machine(m),
                    drill_name=drill_name,
                    reamer_name=reamer_name,
                )
                rust = self.assert_job(j, m)
                self.assertTrue(rust["program"].startswith(f"%\nO{prog_no:04d}\n"))

        # Unrepresentable cutter names (including uncomposed combining marks)
        # refused identically in both Python and Rust.
        for bad_name, pattern in (
            ("End mill\nS9000 M03", r"tool T1 cutter name.*control or line-break"),
            ("End mill\u2028S9000", r"tool T1 cutter name.*control or line-break"),
            ("End mill\u200bS9000", r"tool T1 cutter name.*control or line-break"),
            ("Drill 1\u0301", r"tool T1 cutter name.*U\+0301.*cannot be represented"),
            ("1\u0341", r"tool T1 cutter name.*U\+0301.*cannot be represented"),
            ("1\u0340", r"tool T1 cutter name.*U\+0300.*cannot be represented"),
            ("1\u0344", r"tool T1 cutter name.*U\+0308.*cannot be represented"),
            ("1\u0343", r"tool T1 cutter name.*U\+0313.*cannot be represented"),
            ("x\u0301", r"tool T1 cutter name.*U\+0301.*cannot be represented"),
            ("a\u0301\u0301", r"tool T1 cutter name.*U\+0301.*cannot be represented"),
            ("\u0301", r"tool T1 cutter name.*U\+0301.*cannot be represented"),
            ("End\u0308 mill", r"tool T1 cutter name.*U\+0308.*cannot be represented"),
            ("Drill \U0001ccd6", r"tool T1 cutter name.*U\+1CCD6.*cannot be represented"),
            ("\u2126", r"tool T1 cutter name.*U\+03A9.*cannot be represented"),
            ("エンドミル", r"tool T1 cutter name.*U\+30A8.*cannot be represented"),
            ("A" * 1020, r"tool T1 cutter name.*1024"),
        ):
            with self.subTest(bad_name=bad_name):
                j0 = x7_job(drill_name=bad_name)
                m = x7_machine(j0)
                j = x7_job(camlib.ToolChangeTable.from_machine(m), drill_name=bad_name)
                with self.assertRaisesRegex((ValueError, camlib.SimulationError), pattern):
                    python_x7_release(j, m, ACCEPT)
                with self.assertRaisesRegex(ValueError, pattern):
                    post_job(
                        post_job_input(
                            j, "top", machine=m, accept=tuple(ACCEPT), lowering=LoweringOptions(native_arcs=True)
                        )
                    )

        # Unicode generator repertoire/map stay in sync with examples/lnc_x7_post.py
        # and src/gcode/lnc_x7_unicode.rs reproduces cleanly across verified UCD versions.
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "gen_lnc_x7_unicode", ROOT / "packaging" / "gen_lnc_x7_unicode.py"
        )
        gen = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gen)
        x7 = x7_module()
        self.assertEqual(gen.COMMENT_REPERTOIRE, x7._COMMENT_REPERTOIRE)
        self.assertEqual(gen.CMAP, x7._COMMENT_MAP)
        self.assertEqual(gen.main(["--check"]), 0)

    def test_crash_model_release_gate_parity(self):
        from camlib.machine import Axis, Box, MachineCheckOptions, ToolCalibration, ToolChangeRoute
        from test_machine import model

        j0 = x7_job()
        # Use 0.5 mm stock cells so continuous machine crash check completes within budget.
        j0 = replace(
            j0,
            setups=(replace(j0.setups[0], stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.5)),),
        )
        # WorkFrame at Z=-200 puts machine Z0 (G53 G00 Z0.) well above the stock and tool.
        w2m = WorkFrame(origin_mm=(0.0, 0.0, -200.0))
        m0 = x7_machine(j0, work_to_machine=w2m)
        j = replace(
            j0,
            setups=(replace(j0.setups[0], tool_change=camlib.ToolChangeTable.from_machine(m0)),),
        )
        header = j.compile().setup("top").program_header()
        declared = model(header, m0)
        calibrations = tuple(
            ToolCalibration(
                t.id,
                m0.tools[i].length_register,
                (),
                (0.0, 0.0, t.gauge_length_mm),
                (0.0, 0.0, t.gauge_length_mm),
            )
            for i, t in enumerate(header.tools)
        )
        p = header.initial_position_mm
        t0 = header.tools[0]
        routes = {
            t.id: ToolChangeRoute(
                "synthetic complete indexing enclosure",
                (
                    (None, None, 0.0),
                    (p[0], p[1], 0.0),
                    (p[0], p[1], -200.0 + APPROACH_Z + t.gauge_length_mm),
                ),
                (Box((-30, -30, -t.gauge_length_mm - 5), (30, 30, 5)),),
                ("@tool",),
                (),
            )
            for t in header.tools
        }
        declared = replace(
            declared,
            axes=(Axis("head", -400, 400),) * 3,
            work_to_machine=w2m,
            tools=calibrations,
            tool_change_routes=routes,
            initial_axes_mm=(p[0], p[1], -200.0 + p[2] + t0.gauge_length_mm),
            options=MachineCheckOptions(0.00001, 0.05, 5_000_000, 128, camlib.StockContactOptions()),
        )
        m = replace(m0, crash_model=declared)
        rust = self.assert_job(j, m, accept=())
        self.assertTrue(rust["released"])
        self.assertEqual(rust["machine"]["status"], "clear")
        self.assertEqual(rust["machine"]["decoded_motions"], rust["motions"])

    def test_controller_requires_matching_python_pair(self):
        from camlib.post import GCodePost, NativeGCodeDecoder, PostEngine

        x7 = x7_module()
        m = x7_machine(x7_job())
        j = x7_job(camlib.ToolChangeTable.from_machine(m))
        for post, decoder in (
            (GCodePost, NativeGCodeDecoder),
            (x7.X7Post, NativeGCodeDecoder),
            (GCodePost, x7.X7Decoder),
        ):
            with self.subTest(post=post.__name__, decoder=decoder.__name__):
                with self.assertRaisesRegex(ValueError, "controller 'lnc_x7' requires matching post and decoder"):
                    PostEngine(m, post, decoder=decoder)
        with TemporaryDirectory() as directory:
            target = Path(directory) / "mismatch.nc"
            with self.assertRaisesRegex(ValueError, "requires matching post and decoder"):
                j.post_nc("top", machine=m, path=target, accept=ACCEPT)
            self.assertFalse(target.exists())

    def test_helices_bore_and_g18_lowering_parity(self):
        from camlib.planar import Boundary, Component, PlanarRegion

        em6 = flat("em6", 6.0)
        # 1. Spiral Bore job with opt-in helices=True: full-turn 360° helices
        # and floor circles split into 180° native G02/G03 blocks, byte-for-byte
        # identical between two-pass Python post_x7 and single-pass Rust post_job.
        bore = camlib.Bore(
            "bore_spiral",
            em6,
            ((15.0, 15.0),),
            diameter_mm=10.0,
            floor_z_mm=4.0,
            stepdown_mm=2.0,
            clearance_z_mm=20.0,
            retract_z_mm=15.0,
            feed_mm_min=600.0,
            entry_feed_mm_min=300.0,
            retract_feed_mm_min=3000.0,
            spindle_rpm=6000,
            tool_number=1,
            length_register=1,
            coolant="flood",
            path_strategy="spiral",
        )
        setup_bore = camlib.Setup(
            "top",
            stock=camlib.StockSpec((0, 0, 0), (30, 30, 10), 0.5),
            tools=(em6,),
            operations=(camlib.OperationNode(bore, sources=()),),
            initial_position_mm=(15.0, 15.0, 25.0),
        )
        j_bore_raw = camlib.Job("x7-bore-helix", "1", (setup_bore,))
        m_off = machine_for_job(j_bore_raw)
        m_on = machine_for_job(j_bore_raw, helices=True)
        rs_off = self.assert_job(with_table_changes(j_bore_raw, m_off), m_off)
        rs_on = self.assert_job(with_table_changes(j_bore_raw, m_on), m_on)
        self.assertTrue(rs_on["released"])
        self.assertEqual(rs_on["posting"]["arc_output"]["lines_machine"], 0)
        self.assertGreater(rs_on["posting"]["arc_output"]["native"], 0)
        self.assertGreater(rs_off["posting"]["arc_output"]["lines_machine"], 0)
        self.assertLess(len(rs_on["program"].splitlines()), len(rs_off["program"].splitlines()) // 3)
        self.assertIn("ZMIN=4.", rs_on["program"])
        self.assertTrue(any(ln.startswith(("G02 ", "G03 ")) and " Z" in ln for ln in rs_on["program"].splitlines()))

        # 2. Pocket with HelicalEntry and helices=True: zero lines_machine.
        circ = PlanarRegion("circ", (Component(Boundary.circle((15.0, 15.0), 10.0)),))
        pocket = camlib.Pocket(
            "round_pocket",
            em6,
            circ,
            10.0,
            8.0,
            2.0,
            2.5,
            20.0,
            entry=camlib.HelicalEntry(angle_deg=3.0, radius_mm=2.0),
            feed_mm_min=600.0,
            plunge_mm_min=200.0,
            spindle_rpm=6000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        setup_p = camlib.Setup(
            "top",
            stock=camlib.StockSpec((0, 0, 0), (30, 30, 10), 0.5),
            tools=(em6,),
            operations=(camlib.OperationNode(pocket, sources=()),),
            initial_position_mm=(15.0, 15.0, 25.0),
        )
        j_p_raw = camlib.Job("x7-pocket-helix", "1", (setup_p,))
        m_p_on = machine_for_job(j_p_raw, helices=True)
        rs_p_on = self.assert_job(with_table_changes(j_p_raw, m_p_on), m_p_on)
        self.assertTrue(rs_p_on["released"])
        self.assertEqual(rs_p_on["posting"]["arc_output"]["lines_machine"], 0)
        self.assertGreater(rs_p_on["posting"]["arc_output"]["native"], 0)

        # 3. Synthetic program mixing split descending/ascending G17 helices,
        # pitch-collapse fallback (lines_precision), and G18/G19 helices that
        # lower to chords (lines_machine) while dipping to a new ZMIN.
        start = (0.0, 0.0, 20.0)
        table = (ToolSetting.for_tool(em6, number=1, length_register=1, position_after_mm=start),)
        m_syn = x7_module().define_x7_machine(
            "X7 helix synthetic",
            table,
            m_codes=OEM,
            arc_radius_tolerance_mm=0.002,
            work_to_machine=WorkFrame(),
            linear_xy_rapids=True,
            helices=True,
            **SETTINGS,
        )
        events = (
            WorkOffset(1),
            ToolChange(tool=em6.id, number=1, length_register=1, position_after_mm=start),
            Spindle(6000, "cw"),
            Coolant("flood"),
            Motion(1, "helix", em6.id, Line(start, (5.0, 0.0, 20.0)), kind="rapid"),
            Motion(2, "helix", em6.id, Line((5.0, 0.0, 20.0), (5.0, 0.0, 5.0)), kind="rapid"),
            # Full-turn CCW descending G17 helix -> two modal 180-deg G03 blocks.
            Motion(
                3,
                "helix",
                em6.id,
                Helix((5.0, 0.0, 5.0), (5.0, 0.0, 3.0), (0.0, 0.0, 5.0), math.tau, plane="xy"),
                600.0,
                kind="cut",
            ),
            # Full-turn CW ascending G17 helix -> two modal 180-deg G02 blocks.
            Motion(
                4,
                "helix",
                em6.id,
                Helix((5.0, 0.0, 3.0), (5.0, 0.0, 4.0), (0.0, 0.0, 3.0), -math.tau, plane="xy"),
                600.0,
                kind="cut",
            ),
            # Shallow full-turn G17 helix (0.001 mm total dz -> 0.0005 mm/half
            # collapses to 0.000 at 3 decimals -> lines_precision fallback).
            Motion(
                5,
                "helix",
                em6.id,
                Helix((5.0, 0.0, 4.0), (5.0, 0.0, 3.999), (0.0, 0.0, 4.0), math.tau, plane="xy"),
                600.0,
                kind="cut",
            ),
            # G18 (XZ) helix dipping below every other move (Z = -1.0) -> lowered
            # to checked lines (lines_machine), verifying non-XY lowered helix ZMIN.
            Motion(
                6,
                "helix",
                em6.id,
                Helix((5.0, 0.0, 3.999), (15.0, 2.0, 3.999), (10.0, 0.0, 3.999), math.pi, plane="xz"),
                600.0,
                kind="cut",
            ),
            # G19 (YZ) helix -> also lowered to checked lines (lines_machine).
            Motion(
                7,
                "helix",
                em6.id,
                Helix((15.0, 2.0, 3.999), (16.0, 6.0, 3.999), (15.0, 4.0, 3.999), math.pi, plane="yz"),
                600.0,
                kind="cut",
            ),
            Motion(8, "helix", em6.id, Line((16.0, 6.0, 3.999), (16.0, 6.0, 20.0)), 3000.0, kind="retract"),
            Coolant("off"),
            Spindle(0, "cw"),
        )
        p_syn = Program(
            id="x7-helix-syn",
            revision="1",
            tolerance_mm=0.01,
            frame=WorkFrame(),
            initial_position_mm=start,
            tools=(em6,),
            events=events,
        )
        py_text = python_program(p_syn, m_syn)
        rs_syn = json.loads(
            native.post_program(
                json.dumps(
                    dict(
                        program=p_syn.to_dict(),
                        machine=m_syn.to_dict(),
                        lowering=asdict(LoweringOptions(native_arcs=True)),
                    )
                )
            )
        )
        self.assertEqual(rs_syn["program"], py_text)
        self.assertEqual(rs_syn["arc_output"]["native"], 2)
        self.assertEqual(rs_syn["arc_output"]["lines_machine"], 2)
        self.assertEqual(rs_syn["arc_output"]["lines_precision"], 1)
        self.assertIn("G03 X-5. Y0. Z4. I-5. J0. F600.\nX5. Y0. Z3. I5. J0.\n", rs_syn["program"])
        self.assertIn("G02 X-5. Y0. Z3.5 I-5. J0.\nX5. Y0. Z4. I5. J0.\n", rs_syn["program"])
        self.assertNotIn("G18\n", rs_syn["program"])
        self.assertNotIn("G19\n", rs_syn["program"])

    def test_g18_arc_with_endpoint_gap_matches_python_and_rust_lookahead(self):
        # #895 (3): X7Lookahead::plan_native_curve must reserve the unsplit
        # source curve's endpoint_gap on split pieces just like Engine and
        # PostEngine so the header ZMIN and emitted blocks stay byte-identical.
        em6 = flat("em6", 6.0)
        start = (0.0, 0.0, 20.0)
        arc_start = (5.0, 0.0, 3.0)
        arc_end = (3.503301, 0.0, -0.567475)
        events = (
            WorkOffset(1),
            ToolChange(em6.id, 1, 1, start),
            Spindle(6000, "cw"),
            Coolant("flood"),
            Motion(1, "arc-gap", em6.id, Line(start, (5.0, 0.0, 20.0)), None, kind="rapid"),
            Motion(2, "arc-gap", em6.id, Line((5.0, 0.0, 20.0), arc_start), 1000.0, kind="plunge"),
            Motion(
                3,
                "arc-gap",
                em6.id,
                Arc(arc_start, arc_end, (0.0, 0.0, 3.0), math.radians(45.52), plane="xz"),
                600.0,
                kind="cut",
            ),
            Motion(4, "arc-gap", em6.id, Line(arc_end, (arc_end[0], 0.0, 20.0)), 3000.0, kind="retract"),
            Coolant("off"),
            Spindle(0, "cw"),
        )
        p_gap, _ = program((em6,), events, start=start)
        p_gap = replace(p_gap, tolerance_mm=1e-6)
        x7 = x7_module()
        table = (ToolSetting.for_tool(em6, number=1, length_register=1, position_after_mm=start),)
        m_gap = x7.define_x7_machine(
            "X7 program test",
            table,
            m_codes=OEM,
            arc_radius_tolerance_mm=0.0,
            tolerance_mm=0.001,
            work_to_machine=WorkFrame(),
            linear_xy_rapids=True,
            **{**SETTINGS, "max_tool_number": 99},
        )
        low = LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0005)
        from camlib.post import post_events

        def posted(**known):
            post = type("Pass", (x7.X7Post,), known)
            chunks = post_events(p_gap, p_gap.events, machine=m_gap, post=post, decoder=x7.X7Decoder, lowering=low)
            return "".join(c.text for c in chunks)

        ops, spindles = [], []
        draft = posted(tool_zmin={}, record_ops=ops, record_spindles=spindles)
        py_text = posted(
            tool_zmin=x7.tool_zmin(draft),
            tool_ops=tuple(ops),
            tool_spindles=tuple(spindles),
        )
        rs = json.loads(
            native.post_program(
                json.dumps(
                    dict(
                        program=p_gap.to_dict(),
                        machine=m_gap.to_dict(),
                        lowering=asdict(low),
                    )
                )
            )
        )
        self.assertEqual(rs["program"], py_text)

    def test_refusals_match_python_and_rust(self):
        from test_drill_cycles import job as drill_job
        from test_tapping import job as tap_job, tapping

        for j_raw, settings, message in (
            (tap_job(tapping), {}, "rigid_tapping_m29"),
            (tap_job(lambda tap: tapping(tap, hand="left")), {}, "writes no left-hand tapping cycle"),
            (drill_job(dwell_s=0.5), {}, "dwell_max_s"),
            (drill_job(peck_mm=1.5), dict(peck_return_mm=0.5), "reentry"),
        ):
            m = machine_for_job(j_raw, **settings)
            j = with_table_changes(j_raw, m)
            with self.subTest(message=message):
                with self.assertRaisesRegex(Exception, message):
                    python_x7_release(j, m, ACCEPT)
                with self.assertRaisesRegex(ValueError, message):
                    post_job(
                        post_job_input(
                            j, "top", machine=m, accept=tuple(ACCEPT), lowering=LoweringOptions(native_arcs=True)
                        )
                    )


if __name__ == "__main__":
    unittest.main()
