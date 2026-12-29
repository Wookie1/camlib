"""#581: canned pecking cycles (G83/G73) posted in inches with a metric peck.

The control pecks Q at a time from R until Z, reading Q at its input
resolution (FANUC 0i-MB B-63844EN/02 §13.1.6; Haas 96-8210 Rev N G83/G73;
Centroid CNC12 12.35/12.29). 2 mm is Q0.0787 in (1.99898 mm): from R22 to Z8
the control makes eight pecks where a plan with 2 mm pecks makes seven. Job.post
plans the hole with the peck the Q word holds (not deeper than asked) and
reports it; a plan posted with a peck the Q word cannot hold is refused by name.
"""

import importlib.util
import math
from pathlib import Path
import unittest

from camlib import Drill, Drilling, HolderSection, Job, Setup, StockSpec, ToolAssembly
from camlib.motion import WorkFrame
from camlib.post import LoweringOptions, ToolSetting
from camlib.postprocessor import peck_on_output
from camlib.simulation import ToolChangeTable
from camlib.verification import StockContactOptions, StreamChecks

ROOT = Path(__file__).resolve().parents[2]
GAUGE = 114.3  # 4.5 in: exact at 4 decimals of an inch
DRILL = ToolAssembly(
    "dr68",
    Drill("dr68", diameter=6.8, flute_length=60, overall_length=100, point_angle=118, shank_diameter=6.8),
    70,
    GAUGE,
    (HolderSection(70, GAUGE, 17.5, 17.5),),
)
POSE = (0.0, 0.0, 203.2 - GAUGE)
FRAME = WorkFrame(origin_mm=(304.8, 203.2, -406.4))


def example(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def machine(which, units):
    tools = (ToolSetting.for_tool(DRILL, number=3, length_register=3, position_after_mm=POSE),)
    declared = dict(
        output_units=units,
        decimals=4 if units == "inch" else 3,
        max_feed_mm_min=10000,
        max_spindle_rpm=12000,
        max_sweep_rad=math.tau,
        tool_changes=True,
        flood=True,
        tool_change_position_mode="table",
        rapid_mm_min=25000,
    )
    if which == "haas":
        haas = example("haas_ngc_post")
        m = haas.define_machine(
            "Haas",
            tools,
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=FRAME,
            setting_22_mm=0.5,
            setting_52_mm=0,
            **declared,
        )
        return m, haas.HaasNGCPost, haas.HaasNGCDecoder
    if which == "fanuc":
        fanuc = example("fanuc_0imb_post")
        m = fanuc.define_machine(
            "FANUC",
            tools,
            startup_units=units,
            startup_standard_modes=True,
            g92_shift_mm=(0, 0, 0),
            m_codes=dict(
                tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M9", flood="M8"
            ),
            traverse_feed_mm_min=5000,
            work_to_machine=FRAME,
            peck_return_mm=0.5,
            chip_break_return_mm=0.5,
            **declared,
        )
        return m, fanuc.Fanuc0iMBPost, fanuc.Fanuc0iMBDecoder
    centroid = example("centroid_post")
    m = centroid.define_machine(
        "Centroid",
        tools,
        traverse_feed_mm_min=5000,
        work_to_machine=FRAME,
        peck_clearance_mm=0.5,
        chip_break_retract_mm=0.5,
        planes=("xy",),
        arcs=False,
        helices=False,
        max_tool_number=99,
        max_length_register=99,
        mist=False,
        **declared,
    )
    return m, centroid.CentroidPost, centroid.CentroidDecoder


def job(m, peck_mm, mode):
    op = Drilling(
        "peck",
        DRILL,
        ((45.0, 70.0),),
        depth_z_mm=8.0,
        clearance_z_mm=30,
        retract_z_mm=22,
        canned_cycle=True,
        peck_mm=peck_mm,
        peck_mode=mode,
        reentry_clearance_mm=0.5,
        chip_break_lift_mm=0.5,
        feed_mm_min=240,
        retract_feed_mm_min=1000,
        spindle_rpm=2400,
        coolant="flood",
        tool_number=3,
        length_register=3,
    )
    setup = Setup(
        "top",
        StockSpec((0, 0, 0), (100, 80, 20), 0.5),
        (DRILL,),
        (op,),
        POSE,
        tool_change=ToolChangeTable.from_machine(m),
        verification=StreamChecks(stock_contact=StockContactOptions()),
    )
    return Job("inch-peck", "1", (setup,))


class InchCannedPeckTest(unittest.TestCase):
    def test_peck_on_output_is_the_nearest_word_not_deeper(self):
        inch, _, _ = machine("fanuc", "inch")
        mm, _, _ = machine("fanuc", "mm")
        self.assertEqual(peck_on_output(inch, 2.0), float("0.0787") * 25.4)
        # Exact in inches: unchanged (0.08 in), however the float rounds.
        self.assertEqual(peck_on_output(inch, 2.032), float("0.08") * 25.4)
        self.assertEqual(peck_on_output(mm, 2.0), 2.0)
        self.assertEqual(peck_on_output(mm, 0.6667), 0.666)
        self.assertIsNone(peck_on_output(inch, 0.002))
        for peck in (0.3, 1.5, 1.75, 2.0, 2.0337, 3.3, 7.1):
            with self.subTest(peck=peck):
                held = peck_on_output(inch, peck)
                self.assertLessEqual(held, peck)
                self.assertGreater(held, peck - 0.00254)

    def test_metric_pecks_post_in_inches_on_every_controller(self):
        for which in ("haas", "fanuc", "centroid"):
            for mode, code in (("full_retract", "G83"), ("chip_break", "G73")):
                with self.subTest(post=which, cycle=code):
                    m, post, decoder = machine(which, "inch")
                    program = job(m, 2.0, mode).post_nc(
                        "top",
                        machine=m,
                        post=post,
                        decoder=decoder,
                        accept={"unchecked_machine"},
                        lowering=LoweringOptions(),
                    )
                    blocks = [line for line in program.text.splitlines() if line.startswith(code)]
                    self.assertEqual(len(blocks), 1, program.text)
                    self.assertIn(" Q0.0787 ", blocks[0])
                    self.assertEqual(
                        program.adjustments,
                        (
                            dict(
                                operation="peck",
                                field="peck_mm",
                                requested=2.0,
                                planned=float("0.0787") * 25.4,
                                reason="the Q word holds whole steps of 0.0001 inch: planned and posted at the "
                                "nearest peck not deeper",
                            ),
                        ),
                    )

    def test_exact_pecks_are_unchanged(self):
        for which, units, peck, word in (("haas", "mm", 2.0, "Q2."), ("fanuc", "inch", 2.032, "Q0.08")):
            with self.subTest(post=which, units=units):
                m, post, decoder = machine(which, units)
                program = job(m, peck, "full_retract").post_nc(
                    "top",
                    machine=m,
                    post=post,
                    decoder=decoder,
                    accept={"unchecked_machine"},
                    lowering=LoweringOptions(),
                )
                block = next(line for line in program.text.splitlines() if line.startswith("G83"))
                self.assertIn(f" {word} ", block)
                self.assertEqual(program.adjustments, ())

    def test_a_peck_the_q_word_cannot_hold_is_refused_by_name(self):
        """Posting a compiled plan directly (no Job.post) keeps the 2 mm plan:
        the post names the peck, the Q it reads and the peck to set."""
        m, post, decoder = machine("haas", "inch")
        compiled = job(m, 2.0, "full_retract").compile().setup("top")
        with self.assertRaises(Exception) as caught:
            with compiled.post(machine=m, post=post, decoder=decoder, lowering=LoweringOptions()) as run:
                run.export(accept={"unchecked_machine"})
        message = str(caught.exception)
        self.assertIn("peck: G83 hole at X1.7717 Y2.7559: peck_mm 2.0 is not a whole number of output steps", message)
        self.assertIn("the control reads Q0.0787 as 1.99898 mm and makes 8 pecks where the plan makes 7", message)
        self.assertIn("set peck_mm=1.99898 (written Q0.0787", message)
        self.assertIn("canned_cycle=False", message)


if __name__ == "__main__":
    unittest.main()
