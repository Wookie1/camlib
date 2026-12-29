"""#582: an operation that asks for something a controller's post does not
write (cutter compensation in the control, a standalone dwell, a left-hand or
any tap, several tools on a machine without a tool changer) is refused with
the operation, what it asked for, that this post does not write it and what to
change, not with a dialect effect name."""

import importlib.util
import math
from pathlib import Path
import unittest

from camlib import (
    ArcLead,
    Contour,
    Drill,
    Drilling,
    EndMill,
    HolderSection,
    Job,
    Pocket,
    Setup,
    StockSpec,
    Tap,
    Tapping,
    ToolAssembly,
)
from camlib.motion import WorkFrame
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.post import LoweringOptions, ToolSetting
from camlib.simulation import EndPosition, ToolChangeTable
from camlib.verification import StockContactOptions, StreamChecks

ROOT = Path(__file__).resolve().parents[2]
TOP = 200.0
FRAME = WorkFrame(origin_mm=(300, 200, -400))
DECLARED = dict(
    output_units="mm",
    decimals=3,
    max_feed_mm_min=10000,
    max_spindle_rpm=12000,
    max_sweep_rad=math.tau,
    tool_changes=True,
    flood=True,
    tool_change_position_mode="table",
    rapid_mm_min=25000,
)


def example(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def asm(id_, cutter, gauge, stick=45):
    return ToolAssembly(id_, cutter, stick, gauge, (HolderSection(stick, gauge, 17.5, 17.5),))


EM10 = asm(
    "em10", EndMill("em10", diameter=10, flute_length=30, overall_length=75, shank_diameter=10, center_cutting=True), 90
)
EM6 = asm(
    "em6", EndMill("em6", diameter=6, flute_length=18, overall_length=60, shank_diameter=6, center_cutting=True), 75
)
DRILL = asm(
    "dr68",
    Drill("dr68", diameter=6.8, flute_length=60, overall_length=100, point_angle=118, shank_diameter=6.8),
    115,
    70,
)
TAP = asm("tap8", Tap("tap8", drill_diameter=6.8, thread_length=20, overall_length=90, shank_diameter=8), 105, 60)
BOSS = PlanarRegion("boss", (Component(Boundary.polygon(((60, 10), (90, 10), (90, 40), (60, 40)))),))


def pilot(clearance, coolant):
    """The tap's hole, drilled first: a tap is planned only into a hole the stock has open."""
    return Drilling(
        "pilot",
        DRILL,
        ((85.0, 60.0),),
        depth_z_mm=4,
        clearance_z_mm=clearance,
        feed_mm_min=150,
        retract_feed_mm_min=600,
        spindle_rpm=3000,
        tool_number=3,
        length_register=3,
        coolant=coolant,
    )


def table(*tools, reg=None, gauge=TOP):
    return tuple(
        ToolSetting.for_tool(
            a,
            number=t,
            length_register=reg or t,
            position_after_mm=(0, 0, gauge - a.gauge_length_mm),
            diameter_register=20 + t,
        )
        for a, t in tools
    )


def wear_contour(reg=2):
    return Contour(
        "boss_contour",
        EM6,
        BOSS,
        floor_z_mm=16,
        stepdown_mm=4,
        clearance_z_mm=30,
        compensation="wear",
        lead_in_arc=ArcLead(4),
        lead_out_arc=ArcLead(4),
        lead_in_mm=3,
        lead_out_mm=3,
        feed_mm_min=900,
        plunge_mm_min=200,
        spindle_rpm=10000,
        tool_number=2,
        length_register=reg,
        coolant="flood",
    )


def refusal(machine, post, decoder, tools, ops, start, **setup):
    s = Setup(
        "top",
        StockSpec((0, 0, 0), (100, 80, 20), 0.5),
        tools,
        ops,
        start,
        verification=StreamChecks(stock_contact=StockContactOptions()),
        **setup,
    )
    try:
        Job("refusals", "1", (s,)).post_nc(
            "top",
            machine=machine,
            post=post,
            decoder=decoder,
            accept={"unchecked_machine"},
            lowering=LoweringOptions(native_arcs=True),
        )
    except Exception as error:  # noqa: BLE001
        return str(error)
    raise AssertionError("posted, expected a refusal")


class UnwrittenRefusalTest(unittest.TestCase):
    def assertNames(self, message, *parts):
        for part in parts:
            self.assertIn(part, message)
        self.assertNotIn("dialect does not declare", message)
        self.assertNotIn("declares no tapping cycle", message)

    def test_wear_compensation_names_the_operation_and_the_options(self):
        haas = example("haas_ngc_post")
        m = haas.define_machine(
            "Haas",
            table((EM6, 2)),
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=FRAME,
            cutter_compensation=False,
            **DECLARED,
        )
        message = refusal(
            m,
            haas.HaasNGCPost,
            haas.HaasNGCDecoder,
            (EM6,),
            (wear_contour(),),
            (0, 0, TOP - 75),
            tool_change=ToolChangeTable.from_machine(m),
        )
        self.assertNames(
            message,
            "boss_contour: the operation asks for cutter compensation in the control (compensation=\"wear\"",
            "this controller's post (Haas) writes no cutter compensation (G41/G42)",
            "declare cutter_compensation=True on the Haas machine",
            'plan the operation with compensation="computer"',
        )
        s808 = example("siemens808d_post")
        decl = {k: v for k, v in DECLARED.items() if k != "flood"}
        m = s808.define_machine(
            "808D",
            table((EM6, 2), reg=1),
            tool_change="m6",
            coolant_codes={"off": "M9", "flood": "M8"},
            work_to_machine=FRAME,
            **decl,
        )
        message = refusal(
            m,
            s808.Siemens808DPost,
            s808.Siemens808DDecoder,
            (EM6,),
            (wear_contour(reg=1),),
            (0, 0, TOP - 75),
            tool_change=ToolChangeTable.from_machine(m),
        )
        self.assertNames(
            message,
            "boss_contour: the operation asks for cutter compensation",
            "this controller's post (808D) writes no cutter compensation",
            'compensation="computer"',
        )

    def test_standalone_dwell_names_the_operation_and_the_options(self):
        s808 = example("siemens808d_post")
        decl = {k: v for k, v in DECLARED.items() if k != "flood"}
        m = s808.define_machine(
            "808D",
            table((DRILL, 3), reg=1),
            tool_change="m6",
            coolant_codes={"off": "M9", "flood": "M8"},
            work_to_machine=FRAME,
            **decl,
        )
        hole = Drilling(
            "dwell_hole",
            DRILL,
            ((55.0, 75.0),),
            depth_z_mm=8.0,
            clearance_z_mm=30,
            retract_z_mm=22,
            dwell_s=0.5,
            feed_mm_min=240,
            retract_feed_mm_min=1000,
            spindle_rpm=2400,
            tool_number=3,
            length_register=1,
            coolant="flood",
        )
        message = refusal(
            m,
            s808.Siemens808DPost,
            s808.Siemens808DDecoder,
            (DRILL,),
            (hole,),
            (0, 0, TOP - 115),
            tool_change=ToolChangeTable.from_machine(m),
        )
        self.assertNames(
            message,
            "dwell_hole: the operation asks for a dwell of 0.5 s (dwell_s)",
            "this controller's post (808D) writes no standalone dwell (G4)",
            "plan the operation without dwell_s",
        )

    def test_carvera_taps_name_the_operation(self):
        carvera = example("carvera_post")
        frame = WorkFrame(origin_mm=(100, 100, -170))
        decl = dict(DECLARED, flood=False, mist=True, max_tool_number=6, max_length_register=6)
        decl.pop("max_sweep_rad")
        m = carvera.define_machine(
            "Carvera",
            table((DRILL, 3), (TAP, 4), gauge=167.0),
            initial_gauge_length_mm=115,
            unmodified_coordinates=True,
            automatic_tool_length=True,
            work_to_machine=frame,
            **decl,
        )
        for hand, parts in (
            (
                "left",
                (
                    "tap: the operation asks for the spindle turning counter-clockwise (M4)",
                    "this controller's post (Carvera) writes no counter-clockwise (M4) spindle",
                    'a right-hand tap: hand="right"',
                ),
            ),
            (
                "right",
                (
                    "tap: the operation asks for a tapping cycle (Tapping)",
                    "this controller's post (Carvera) writes no tapping cycle",
                    "tap the holes on a machine whose post writes a tapping cycle",
                ),
            ),
        ):
            with self.subTest(hand=hand):
                tapping = Tapping(
                    "tap",
                    TAP,
                    ((85.0, 60.0),),
                    pitch_mm=1.25,
                    depth_z_mm=10,
                    clearance_z_mm=62,
                    retract_z_mm=24,
                    hand=hand,
                    spindle_rpm=500,
                    tool_number=4,
                    length_register=4,
                    coolant="mist",
                )
                message = refusal(
                    m,
                    carvera.CarveraPost,
                    carvera.CarveraDecoder,
                    (DRILL, TAP),
                    (pilot(52, "mist"), tapping),
                    (0, 0, 52),
                    tool_change=ToolChangeTable.from_machine(m),
                    end_position=EndPosition(gauge_z_mm=167.0),
                )
                self.assertNames(message, *parts)

    def test_tapping_without_the_premise_names_the_post_option(self):
        fanuc = example("fanuc_0imb_post")
        m = fanuc.define_machine(
            "FANUC",
            table((DRILL, 3), (TAP, 4)),
            startup_units="mm",
            startup_standard_modes=True,
            g92_shift_mm=(0, 0, 0),
            m_codes=dict(
                tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M9", flood="M8"
            ),
            traverse_feed_mm_min=5000,
            work_to_machine=FRAME,
            **DECLARED,
        )
        tapping = Tapping(
            "tap",
            TAP,
            ((85.0, 60.0),),
            pitch_mm=1.25,
            depth_z_mm=10,
            clearance_z_mm=30,
            retract_z_mm=24,
            spindle_rpm=500,
            tool_number=4,
            length_register=4,
            coolant="flood",
        )
        message = refusal(
            m,
            fanuc.Fanuc0iMBPost,
            fanuc.Fanuc0iMBDecoder,
            (DRILL, TAP),
            (pilot(30, "flood"), tapping),
            (0, 0, TOP - 115),
            tool_change=ToolChangeTable.from_machine(m),
        )
        self.assertNames(
            message,
            "tap: the operation asks for a tapping cycle (Tapping)",
            "this controller's post (FANUC) writes no tapping cycle",
            "rigid_tapping=True if parameter No. 5200#0 is 1, or rigid_tapping_m29=True",
        )

    def test_grbl_two_tools_name_the_tools_and_one_tool_per_program(self):
        grbl = example("grbl_post")
        start = (0.0, 0.0, TOP - 90)
        m = grbl.define_machine(
            "GRBL",
            ToolSetting.for_tool(EM10, number=1, length_register=1, position_after_mm=start),
            work_offset_machine_mm=(300, 200, -400),
            initial_machine_mm=(300 + start[0], 200 + start[1], -400 + start[2]),
            output_units="mm",
            decimals=3,
            max_feed_mm_min=10000,
            max_spindle_rpm=12000,
            flood=True,
            mist=False,
            rapid_mm_min=25000,
        )
        area = PlanarRegion("p", (Component(Boundary.polygon(((10, 10), (50, 10), (50, 40), (10, 40)))),))
        pocket = Pocket(
            "pocket",
            EM10,
            area,
            top_z_mm=20,
            floor_z_mm=17,
            stepdown_mm=3,
            stepover_mm=4,
            clearance_z_mm=30,
            feed_mm_min=1200,
            plunge_mm_min=300,
            spindle_rpm=8000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        contour = Contour(
            "contour",
            EM6,
            BOSS,
            floor_z_mm=16,
            stepdown_mm=4,
            clearance_z_mm=30,
            feed_mm_min=900,
            plunge_mm_min=200,
            spindle_rpm=10000,
            tool_number=2,
            length_register=1,
            coolant="flood",
        )
        message = refusal(m, grbl.GrblPost, grbl.GrblDecoder, (EM10, EM6), (pocket, contour), start)
        self.assertNames(
            message,
            "the machine's tool table does not hold the program's tools em6 (not in the table)",
            "it holds em10 (90 mm)",
            "This machine changes no tools (tool_changes=False): post one tool per program, a setup for each tool",
        )
        self.assertNotIn("does not match program assemblies", message)


if __name__ == "__main__":
    unittest.main()
