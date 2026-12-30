"""RegenerationCache reuses non-probe operations across post-only register changes
(tool_number, length_register, work_offset), rebinds prefix events, and still posts,
decodes, and runs full MachineModel checks freshly."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import camlib
from camlib import AdaptivePocket, Bore, Boundary, Component, HelicalEntry, Job, OperationNode, PlanarRegion, Setup
from camlib.jobs import RegenerationCache
from camlib.machine import (
    AllowedContact,
    Axis,
    Box,
    MachineBody,
    MachineCheckOptions,
    MachineModel,
    ToolCalibration,
    ToolChangeRoute,
)
from camlib.motion import WorkFrame
from camlib.post import Machine, ToolSetting
from camlib.postprocessor import GCodeDialect
from camlib.simulation import OperationUpdate, SimulationError, StockSpec
from camlib.tools import EndMill, HolderSection, ProbeTool, ToolAssembly
from camlib.verification import StockContactOptions


def _mill():
    return ToolAssembly(
        "t1",
        EndMill(
            "t1",
            diameter=6.0,
            flute_length=18.0,
            overall_length=60.0,
            shank_diameter=6.0,
            flutes=3,
            center_cutting=True,
        ),
        stickout_mm=30.0,
        gauge_length_mm=60.0,
        holders=(HolderSection(30.0, 60.0, 12.0, 12.0),),
    )


def _job(tool_number=1, length_register=1, work_offset=1, *, depend=False):
    tool = _mill()
    region = PlanarRegion("pocket", (Component(Boundary.polygon([(4, 4), (26, 4), (26, 20), (4, 20)])),))
    adapt = AdaptivePocket(
        "adapt",
        tool,
        region,
        top_z_mm=10.0,
        floor_z_mm=7.0,
        stepdown_mm=3.0,
        stepover_mm=2.0,
        entry=HelicalEntry(angle_deg=2),
        cutting_sense="climb",
        clearance_z_mm=18.0,
        retract_z_mm=14.0,
        feed_z_mm=12.0,
        feed_mm_min=900.0,
        plunge_mm_min=300.0,
        spindle_rpm=8000.0,
        coolant="flood",
        tool_number=tool_number,
        length_register=length_register,
        work_offset=work_offset,
    )
    bore = Bore(
        "bore",
        tool,
        ((15.0, 12.0),),
        diameter_mm=10.0,
        floor_z_mm=5.0,
        stepdown_mm=2.0,
        radial_stepover_mm=1.5,
        path_strategy="spiral",
        clearance_z_mm=18.0,
        retract_z_mm=14.0,
        feed_z_mm=12.0,
        entry_feed_mm_min=400.0,
        feed_mm_min=800.0,
        retract_feed_mm_min=800.0,
        spindle_rpm=8000.0,
        coolant="flood",
        tool_number=tool_number,
        length_register=length_register,
        work_offset=work_offset,
    )
    ops = (OperationNode(adapt), OperationNode(bore, depends_on=("adapt",))) if depend else (adapt, bore)
    setup = Setup("top", StockSpec((0, 0, 0), (30, 24, 10), 0.5), (tool,), ops, (0.0, 0.0, 25.0))
    return Job("register-cache", "1", (setup,))


def _machine(header, *, tool_number, length_register, work_offset, model_length_register=None, model_work_offset=None):
    tool = header.tools[0]
    g = tool.gauge_length_mm
    cal_reg = length_register if model_length_register is None else model_length_register
    cal_wo = work_offset if model_work_offset is None else model_work_offset
    crash_model = MachineModel(
        1,
        "mm",
        "synthetic",
        "1",
        "milling",
        (Axis("head", -200, 200),) * 3,
        cal_wo,
        WorkFrame(),
        (0, 0, 0),
        (0, 0, 0),
        (0, 0, 25 + g),
        None,
        "linear",
        "synthetic exact-stop controller",
        (ToolCalibration(tool.id, cal_reg, (), (0, 0, g), (0, 0, g)),),
        (MachineBody("head", "spindle_head", "head", (Box((-1, -1, 0), (1, 1, 10)),), {}),),
        {"column": "synthetic stand", "table": "remote support", "enclosure": "open stand"},
        (AllowedContact(("head", "@tool"), "tool mounted in spindle"),),
        {
            tool.id: ToolChangeRoute(
                "synthetic complete indexing enclosure", (), (Box((-15, -15, -g - 1), (15, 15, 1)),), ("@tool",), ()
            )
        },
        (),
        MachineCheckOptions(0.00001, 0.05, 1_000_000, 128, StockContactOptions()),
    )
    return Machine(
        "Register test mill",
        (
            ToolSetting.for_tool(
                tool,
                number=tool_number,
                length_register=length_register,
                position_after_mm=header.initial_position_mm,
            ),
        ),
        frame=header.frame,
        work_offset=work_offset,
        dialect=GCodeDialect.linuxcnc(),
        output_units="mm",
        decimals=3,
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        planes=("xy", "xz", "yz"),
        arcs=True,
        helices=True,
        max_sweep_rad=6.283185307179586,
        max_tool_number=99999,
        max_length_register=99999,
        tool_changes=True,
        flood=True,
        mist=True,
        tool_change_position_mode="table",
        rapid_mm_min=6000,
        crash_model=crash_model,
    )


def _regenerate(job, cache):
    begins = {}
    with job.regenerate(cache) as run:
        for event in run:
            update = event.update
            if isinstance(update, OperationUpdate) and update.stage == "begin":
                begins[update.operation] = update.events
        return run.statistics, begins, run.states["top"].heights.tobytes()


class RegenerationRegisterTest(unittest.TestCase):
    def test_compile_dependency_digest_ignores_post_registers_but_revision_changes(self):
        base = _job(1, 1, 1, depend=True).compile()
        changed = _job(7, 9, 2, depend=True).compile()
        self.assertEqual(base.setup("top").dependencies, changed.setup("top").dependencies)
        self.assertNotEqual(base.revision, changed.revision)

        # Wrap operations also strip nested work registers from dependency digests.
        tool = _mill()
        region = PlanarRegion("slot", (Component(Boundary.polygon([(3, -5), (15, -5), (15, 5), (3, 5)])),))
        axis = camlib.RotaryAxis((0, 0, 0), (1, 0, 0), (0, 0, 1))

        def wrap_job(tn, hr, wo):
            return Job(
                "wrap-reg",
                "1",
                (
                    Setup(
                        "top",
                        StockSpec((0, -25, -25), (20, 25, 25), 1.0),
                        (tool,),
                        (
                            camlib.Wrap(
                                camlib.Pocket(
                                    "slot",
                                    tool,
                                    region,
                                    0,
                                    -3,
                                    1.5,
                                    2,
                                    clearance_z_mm=5,
                                    feed_mm_min=500,
                                    plunge_mm_min=100,
                                    spindle_rpm=6000,
                                    coolant="flood",
                                    tool_number=tn,
                                    length_register=hr,
                                    work_offset=wo,
                                ),
                                axis,
                                20,
                            ),
                        ),
                        (0, 0, 30),
                    ),
                ),
            ).compile()

        w1 = wrap_job(1, 1, 1)
        w2 = wrap_job(5, 6, 3)
        self.assertEqual(w1.setup("top").dependencies, w2.setup("top").dependencies)
        self.assertNotEqual(w1.revision, w2.revision)

    def test_register_changes_hit_cache_rebind_events_and_post_identically_with_machine_model(self):
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(Path(directory) / "cache")
            cold_stats, _, cold_heights = _regenerate(_job(1, 1, 1, depend=True), cache)
            self.assertTrue(all(not s["cache_hit"] for s in cold_stats.values()))

            for tn, hr, wo in ((7, 1, 1), (1, 9, 1), (1, 1, 2), (7, 9, 2)):
                with self.subTest(tool_number=tn, length_register=hr, work_offset=wo):
                    job = _job(tn, hr, wo, depend=True)
                    warm_stats, warm_begins, warm_heights = _regenerate(job, cache)
                    self.assertTrue(
                        all(
                            s["cache_hit"] and s["computed_sweeps"] == 0 and s["planned_motions"] == 0
                            for s in warm_stats.values()
                        )
                    )
                    self.assertEqual(warm_heights, cold_heights)
                    for op_id in ("adapt", "bore"):
                        events = warm_begins[op_id]
                        self.assertIn({"kind": "work_offset", "number": wo}, events)
                        tool_changes = [e for e in events if e["kind"] == "tool_change"]
                        self.assertEqual(len(tool_changes), 1)
                        self.assertEqual(tool_changes[0]["number"], tn)
                        self.assertEqual(tool_changes[0]["length_register"], hr)

            # End-to-end post + independent decode + MachineModel crash check on warm cache hit.
            target_job = _job(7, 9, 2, depend=True)
            header = target_job.compile().setup("top").program_header()
            machine = _machine(header, tool_number=7, length_register=9, work_offset=2)
            warm_nc = Path(directory) / "warm.nc"
            ref_nc = Path(directory) / "ref.nc"
            warm_end_reports = []

            def observe(update):
                if isinstance(update, OperationUpdate) and update.stage == "end":
                    warm_end_reports.append(update.report)

            with target_job.post(
                "top", machine=machine, cache=cache, run_id="same-run", on_operation=observe
            ) as warm_post:
                warm_post.wait(timeout=60)
                exported = warm_post.export(warm_nc, timeout=60)
                self.assertNotIn("machine", exported["unchecked"])
                self.assertEqual(exported["findings"], ())
            self.assertEqual(len(warm_end_reports), 2)
            self.assertTrue(
                all(
                    r["regeneration"]["cache_hit"]
                    and r["regeneration"]["computed_sweeps"] == 0
                    and r["regeneration"]["planned_motions"] == 0
                    for r in warm_end_reports
                )
            )
            with target_job.post("top", machine=machine, cache=None, run_id="same-run") as ref_post:
                ref_post.wait(timeout=60)
                ref_post.export(ref_nc, timeout=60)
            raw = warm_nc.read_bytes()
            self.assertEqual(raw, ref_nc.read_bytes())
            self.assertIn(b"G55", raw)
            self.assertIn(b"T7", raw)
            self.assertIn(b"H9", raw)

            # Fail closed: stale MachineModel work_offset or length_register is still refused.
            for bad_args, pattern in (
                (dict(model_work_offset=1), "work offset/frame differs"),
                (dict(model_length_register=1), "calibration register differs"),
            ):
                with self.subTest(bad_model=bad_args):
                    bad_machine = _machine(header, tool_number=7, length_register=9, work_offset=2, **bad_args)
                    bad_path = Path(directory) / f"bad-{next(iter(bad_args))}.nc"
                    with target_job.post("top", machine=bad_machine, cache=cache) as bad_post:
                        bad_post.wait(timeout=60)
                        with self.assertRaisesRegex(ValueError, pattern):
                            bad_post.export(bad_path, timeout=60)
                    self.assertFalse(bad_path.exists())

            # Fail closed: rebound cached prefix events still fail posting/decoding when Machine registers disagree.
            stale_wo = _machine(header, tool_number=7, length_register=9, work_offset=1)
            with self.assertRaisesRegex(SimulationError, "NC work offset differs"):
                with target_job.post("top", machine=stale_wo, cache=cache) as mismatched:
                    mismatched.wait(timeout=60)
            stale_tool = _machine(header, tool_number=1, length_register=1, work_offset=2)
            with self.assertRaisesRegex(SimulationError, "tool"):
                with target_job.post("top", machine=stale_tool, cache=cache) as mismatched:
                    mismatched.wait(timeout=60)

    def test_probe_operations_miss_cache_when_registers_change(self):
        probe = ProbeTool("probe", ball_diameter=4, stem_diameter=3, stylus_length=50, body_diameter=40, body_length=60)

        def probe_job(tn, hr, wo):
            op = camlib.ProbeOutsideCorner(
                "corner",
                probe,
                corner_mm=(0, 0),
                z_mm=5,
                material=(1, 1),
                inset_mm=5,
                clearance_mm=5,
                clearance_z_mm=20,
                search_mm=2,
                position_feed_mm_min=1000,
                measure_feed_mm_min=100,
                return_feed_mm_min=1000,
                tool_number=tn,
                length_register=hr,
                work_offset=wo,
                update_work_offset=1,
            )
            setup = Setup("top", StockSpec((0, 0, 0), (40, 30, 10), 0.5), (probe,), (op,), (0, 0, 50))
            return Job("probe-reg", "1", (setup,))

        base_deps = probe_job(1, 1, 1).compile().setup("top").dependencies
        for tn, hr, wo in ((2, 1, 1), (1, 2, 1), (1, 1, 2)):
            self.assertNotEqual(probe_job(tn, hr, wo).compile().setup("top").dependencies, base_deps)

        with TemporaryDirectory() as directory:
            cache = RegenerationCache(Path(directory) / "cache")
            cold, _, _ = _regenerate(probe_job(1, 1, 1), cache)
            self.assertFalse(cold[("top", "corner")]["cache_hit"])
            warm, _, _ = _regenerate(probe_job(1, 1, 1), cache)
            self.assertTrue(warm[("top", "corner")]["cache_hit"])
            for tn, hr, wo in ((2, 1, 1), (1, 2, 1), (1, 1, 2)):
                miss, _, _ = _regenerate(probe_job(tn, hr, wo), cache)
                self.assertFalse(miss[("top", "corner")]["cache_hit"])


if __name__ == "__main__":
    unittest.main()
