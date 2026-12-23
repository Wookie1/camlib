"""LinuxCNC mill-turn post: a lathe whose spindle is also a rotary C axis, and live tools on a second spindle.

Reference: LinuxCNC 2.9 (documentation and source, commit 401819e): docs/src/gcode/g-code.adoc and docs/src/motion/
switchkins.adoc; src/emc/rs274ngc/interp_execute.cc, interp_convert.cc, interp_find.cc; src/emc/task/emccanon.cc. What
the words mean is in docs/multi-axis-controllers.md, section 4. LinuxCNC has no words of its own for a C axis, a polar
or a cylindrical mode: the shipped way to a mill-turn (configs/sim/axis/vismach/millturn) is one spindle that is a joint
for milling and a spindle for turning, changed by M codes the configuration remaps.

Program shape:

    G21 G90 G18 G7 ...             one code a block
    T1 M6 / G43 H1                 a turning tool and its offsets
    G97 S1200 M3 / G95 $0 F0.2     turning, X a diameter (G7)
    M428                           the configuration's words: the spindle is the C axis
    T5 M6 / G43 H5                 a live tool
    M3 S2000 $1                    the live spindle ($ names it)
    G0 C-90 / M110                 C, and the spindle's brake where the configuration has one
    G94 / G1 X-24 F200             a cut with C held: millimetres a minute
    G93 / G1 X18.3 C-41.2 F210     C and X together: the block's time, as its reciprocal in minutes
    G33.1 X10 K1 $1                a rigid tap, synchronized to the live spindle, and back
    M19 R90 Q5 $1                  fine boring: the live spindle stopped at an angle (docs/src/gcode/m-code.adoc, M19:
                                   R the angle, Q how long to wait for it, $ the spindle), then the bar's shift and way
                                   out by G0. G76 is a threading cycle here, so there is no cycle for it
    M429                           the spindle is a spindle again
    M2

Premises (declared, not checked on the machine):
- The words that change between the spindle and the C axis are the configuration's (``to_c_axis``, ``to_turning``: whole
  blocks, in order). In the shipped simulation M428 is milling and M429 turning; other configurations differ, so they
  have no default. After them the program positions C by its own block before anything else.
- X Y Z C are the joints (identity kinematics): X is the tool's distance from the spindle's axis, and with C turning
  every axis of a block moves linearly (emccanon.cc, tc.c: the pose is interpolated, which is then the joints).
- C words are ends on an endless scale, [AXIS_C] WRAPPED_ROTARY = 0 (interp_find.cc 297-305). Declare
  ``wrapped_rotary``: with 1 the same words mean something else, and this post refuses.
- The live spindle is ``live_spindle_number`` ([TRAJ] SPINDLES), with an index encoder if it taps.
- ``live_orient`` needs the live spindle's orientation wired in HAL (M19 waits for spindle.N.is-oriented) and says where
  the bar's edge points at that angle, which depends on how the bar is set.
- G43 changes the offsets and moves nothing, so the new tool's X and Z are said in full after it.
- A G0 with several axes is one coordinated line (emccanon.cc 1038-1062).
"""

from dataclasses import dataclass
import math

from camlib.millturn import MillTurnDecoder, MillTurnMachine, MillTurnPost


class LinuxCNCMillTurnPost(MillTurnPost):
    version = "linuxcnc-millturn-1"
    # interp_arc.cc: an absolute error of the radius up to this, or a relative one of a thousandth.
    arc_radius_tolerance_mm = 0.00127
    arc_relative_tolerance = 0.001

    def begin(self):
        self.plane, self.feed_mode = "xz", self.feed_per_minute
        return [
            "G20" if self.machine.output_units == "inch" else "G21",
            "G90",
            "G91.1",
            "G18",
            "G7" if self.machine.x_diameter else "G8",
            "G94",
            "G97",
            "G40",
            "G49",
            "G80",
            "G92.1",
            "G61",
        ]

    def finish(self):
        return ["M2"]

    def on_tool_change(self, event):
        return [f"T{event['number']} M6", f"G43 H{event['length_register']}"]

    def on_surface_speed(self, event):
        self._speed(event["max_rpm"], self.machine.max_spindle_rpm, "spindle")
        self.rpm = event["max_rpm"]
        speed = event["m_min"] / (0.3048 if self.machine.output_units == "inch" else 1)
        direction = "M3" if event["direction"] == "cw" else "M4"
        return [f"G96 D{round(event['max_rpm'], 3):g} S{round(speed, 3):g} {direction} $0"]

    def on_feed_per_rev(self, event):
        # $0: a feed a revolution follows the spindle a program last named, which may be the live one.
        return [b.replace("G95 ", "G95 $0 ") for b in super().on_feed_per_rev(event)]

    def thread(self, words, lead):
        return [b + " $0" for b in super().thread(words, lead)]

    def spindle_mode(self, mode):
        return list(self.machine.to_c_axis if mode == "c_axis" else self.machine.to_turning)

    def live_spindle(self, live):
        spindle = f"${self.machine.live_spindle_number}"
        if live["rpm"] == 0:
            return [f"M5 {spindle}"]
        return [f"{'M3' if live['direction'] == 'cw' else 'M4'} S{round(live['rpm'], 3):g} {spindle}"]

    def on_spindle_orient(self, event):
        # Q waits for the spindle, so the shift does not begin while it still turns.
        word = self.oriented(event)
        if self.machine.live_orient_wait_s is None:
            raise ValueError("declare live_orient_wait_s: how long M19 waits for the live spindle to stand (its Q)")
        self.live = dict(self.live, rpm=0.0)
        return [f"M19 R{word:g} Q{self.machine.live_orient_wait_s:g} ${self.machine.live_spindle_number}"]

    def clamp_code(self, on):
        if self.machine.brake_codes is None:
            raise ValueError("this machine declares no brake_codes for the spindle clamp the job plans")
        return self.machine.brake_codes[0 if on else 1]

    def tap(self, block):
        # The cycle returns to where it started, so the axes keep their words.
        words, at = dict(self.words), list(self.at)
        end = self.axis_words(block["curve"]["end"])
        self.words, self.at = words, at
        # An index pulse starts it (g-code.adoc, G33.1), so a peck enters the thread already cut.
        pitch = round(self.tap_pitch(block) / self.machine.unit, self.machine.decimals + 2)
        return [" ".join(["G33.1", *end, f"K{pitch:g}", f"${self.machine.live_spindle_number}"])]


class LinuxCNCMillTurnDecoder(MillTurnDecoder):
    ignored = frozenset(("G90", "G91.1", "G49", "G80", "G92.1", "G61"))

    def __init__(self, machine, start):
        super().__init__(machine, start)
        self.selected = None
        self.lathe_mode = None
        # The modes whose declared blocks agree with the last ones read, and how many those are.
        self.changing, self.step = [], 0

    def read(self, line):
        modes = {"c_axis": self.machine.to_c_axis, "turning": self.machine.to_turning}
        among = self.changing or list(modes)
        agree = [m for m in among if self.step < len(modes[m]) and modes[m][self.step] == line]
        if not agree:
            if self.changing:
                raise ValueError(f"the blocks that change the spindle's mode are broken off: {line!r}")
            return super().read(line)
        self.step += 1
        done = [m for m in agree if len(modes[m]) == self.step]
        if not done:
            self.changing = agree
            return []
        self.changing, self.step = [], 0
        self.c_axis = done[0] == "c_axis"
        # The joints keep their places; where C is on its scale is not known until a word says it.
        self.c = None
        return [dict(do="spindle_mode", mode=done[0])]

    def control(self, codes, values):
        m = self.machine
        lathe = self.take(codes, "G7", "G8")
        if lathe:
            if (lathe == "G7") != m.x_diameter:
                raise ValueError(f"{lathe}: the machine's X words are {'diameters' if m.x_diameter else 'radii'}")
            self.lathe_mode = lathe
            return []
        if self.take(codes, "M6"):
            self.selected = int(values.pop("T"))
            return []
        if self.take(codes, "G43"):
            if self.selected is None:
                raise ValueError("G43 before a tool is selected")
            number, self.selected = self.selected, None
            return [dict(do="tool", number=number, offset=int(values.pop("H")))]
        if codes and m.brake_codes and codes[0] in m.brake_codes:
            return [dict(do="clamp", on=codes.pop(0) == m.brake_codes[0])]
        spindle = values.pop("$", None)
        if spindle == m.live_spindle_number:
            if self.take(codes, "G33.1"):
                return self.rigid_tap(values)
            if self.take(codes, "M19"):
                if values.pop("Q", 0) <= 0:
                    raise ValueError("M19 without a wait (Q) goes on while the spindle still turns")
                return self.orient(values.pop("R"))
            on = self.take(codes, "M3", "M4", "M5")
            if on is None:
                raise ValueError(f"${spindle:g} on a block that is not the live spindle's")
            if on != "M5" and not self.c_axis:
                raise ValueError("the live spindle is started while the main spindle is not the C axis")
            rpm = 0.0 if on == "M5" else values.pop("S")
            self.live = dict(rpm=rpm, direction={"M3": "cw", "M4": "ccw", "M5": None}[on])
            return [dict(do="live", **self.live)]
        if spindle not in (None, 0):
            raise ValueError(f"${spindle:g} is neither of this machine's spindles")
        if self.lathe_mode is None and "X" in values:
            raise ValueError("an X word before G7 or G8")
        return None

    def rigid_tap(self, values):
        if not self.live or not self.live["rpm"]:
            raise ValueError("G33.1 with the live spindle stopped")
        start, pitch = tuple(self.at), values.pop("K") * self.machine.unit
        end, c = self.targets(values)
        if c != self.c:
            raise ValueError("G33.1 with a C word")
        end = tuple(end)
        self.at = list(start)
        common = dict(
            do="move",
            role="tap",
            c=(c, c),
            interpolation=dict(self.interpolation),
            pitch=pitch,
            direction=self.live["direction"],
        )
        return [
            dict(common, start=a, end=b, curve=dict(kind="line", start=a, end=b))
            for a, b in ((start, end), (end, start))
        ]


@dataclass(frozen=True, kw_only=True)
class LinuxCNCMillTurnMachine(MillTurnMachine):
    """``to_c_axis`` and ``to_turning`` are the configuration's own blocks; ``brake_codes`` its M codes that set and
    release the spindle's brake, None without one. ``live_orient_wait_s``: how long M19 may wait for the live spindle to
    stand at its angle (fine boring)."""

    to_c_axis: tuple
    to_turning: tuple
    live_spindle_number: int
    wrapped_rotary: bool
    brake_codes: tuple | None = None
    live_orient_wait_s: float | None = None

    post = LinuxCNCMillTurnPost
    decoder = LinuxCNCMillTurnDecoder

    def __post_init__(self):
        super().__post_init__()
        if not self.to_c_axis or not self.to_turning or self.to_c_axis == self.to_turning:
            raise ValueError("to_c_axis and to_turning are the configuration's blocks for each change, and differ")
        n = min(len(self.to_c_axis), len(self.to_turning))
        if self.to_c_axis[:n] == self.to_turning[:n]:
            raise ValueError("to_c_axis and to_turning cannot be told apart: one begins with the other")
        if self.wrapped_rotary:
            raise ValueError(
                "[AXIS_C] WRAPPED_ROTARY = 1 reads a C word's sign as its direction (interp_find.cc 96-108); this post "
                "writes ends on an endless scale: set WRAPPED_ROTARY = 0"
            )
        if self.live_spindle_number < 1:
            raise ValueError("the live spindle is a number above 0, which is the main spindle")
        if self.axes.c.clamped != (self.brake_codes is not None):
            raise ValueError("declare brake_codes exactly when the C axis is clamped=True")
        if self.axes.independent_rapids:
            raise ValueError("a G0 is one coordinated line in LinuxCNC: independent_rapids=False")
        if self.axes.polar_traverse_mm_min or self.axes.cylindrical_traverse_mm_min:
            raise ValueError("LinuxCNC 2.9 has no polar or cylindrical mode (its G-code reference names none)")
        if not math.isfinite(self.max_live_rpm):
            raise ValueError("max_live_rpm must be finite")
