"""Haas lathe (NGC) mill-turn post: C axis, live tools, the polar mode G112 and the cylindrical mode G107.

Reference: Haas Lathe Operator's Manual, Next Generation Control, 96-8910 revision T, March 2023, by printed page (its
December 2018 edition, revision J, for M154 and M155, p. 185 and 362). What the words mean is in
docs/multi-axis-controllers.md, sections 3.5 and 3.6.

Program shape:

    % / O01001 / G21 G18 G40 G80 G97 G98     one code a block
    T0101                                    tool 1 with offset 1
    G97 S1200 M3 / G99 F0.2                  turning, X a diameter
    M154                                     C axis engaged (2018 software; later software engages it by itself)
    T0505 / P2000 M133                       a live tool; P is its speed (p. 426)
    G0 C-90. / M14                           C, and the main spindle's brake (p. 410)
    G98 / G1 X-24. F200.                     a cut with C held
    G17 / G112 ... G113 / G18                the face in X (a radius) and Y (p. 223-224, 367)
    G107 Y0. C0. Q40. ... G107               the diameter in Y and Z, mapped on a cylinder of diameter Q (p. 365-366)
    S500 / G99 / G195 X10. F1. / G80         a radial rigid tap (p. 380-381); axial G95 (p. 362) and G186 (p. 379)
    M219 P90. / G0 Z-10.5 / G0 X40.          fine boring: the live spindle stopped at an angle (p. 235), the bar shifted
                                             off the wall and out. No cycle of the lathe shifts a bar (p. 298-303; its
                                             G76 is a threading cycle), so it is written as its moves
    M15 / M135 / M155                        brake off, live tool off, C axis off
    M30 / %

What the manual rules out, and the post or the planner refuses:
- a path across the spindle's centre line in G112: "Tool paths should never cross the spindle centerline ... Cuts that
  must cross spindle center can be accomplished with two parallel passes" (p. 223);
- C words in G112: "C cannot be used. All X values are in radius" (p. 224);
- C and X (or Z) together at a feed outside those modes: the feed of such a block follows Setting 102 and its rule for
  two axes is not stated, and the lathe has no G93 (G-code list, p. 298-303). Run it in G112 or G107. C alone, under a
  tool on the spindle's centre, turns by G0, as between the cuts on p. 227.

Premises (declared, not checked on the machine):
- ``c_axis_codes``: ("M154", "M155") for software that has them, None for software that engages the C axis by itself.
- ``cylinder_y_positive``: whether a positive Y under G107 turns C positive. The manual does not say; prove it on the
  machine. Needed only for the cylindrical path.
- C words are ends on an endless scale. Every index is made at the start position, clear of the work all round.
- G112 begins at C0 with the tool on the centre line, as both examples of the manual do.
- G0 runs each axis at its own rate, so rapids move one axis; inside G112 and G107 moves across are fed.
- ``live_orient``: M219 is an option of the live tool drive. P is whole degrees, "M219 P270.", and R holds
  two decimals, "M219 R123.45" (Lathe Operator's Manual, 2023, pp. 235-236 and 429). Where the bar's edge points at
  that angle depends on how the bar is set in its holder.
- After T0505 the new tool's X and Z are said in full: its offset puts its tip somewhere else than the last tool's.
- A repeated G195 stroke in one hole is not said to enter the thread already cut: peck tapping is refused.
"""

from dataclasses import dataclass
import math
import re

from camlib.millturn import MillTurnDecoder, MillTurnMachine, MillTurnPost, _number

_BRAKE = ("M14", "M15")


class HaasMillTurnPost(MillTurnPost):
    version = "haas-millturn-1"
    feed_per_minute = "G98"
    feed_per_rev = "G99"
    inverse_time = None
    # G32's feed is the lead, and "in this case set the feedrate to the larger of the two leads" on a taper (p. 323).
    thread_code, thread_word = "G32", "F"
    thread_lead_along_path = False
    decimal_point = True

    def __init__(self, machine, plan):
        super().__init__(machine, plan)
        self.cylinder = None
        self.last_tap = None

    def begin(self):
        self.plane, self.feed_mode = "xz", self.feed_per_minute
        return [
            "%",
            f"O{self.machine.program_number:05d}",
            "G20" if self.machine.output_units == "inch" else "G21",
            "G18",
            "G40",
            "G80",
            "G97",
            "G98",
        ]

    def finish(self):
        return ["M30", "%"]

    def on_tool_change(self, event):
        number, offset = event["number"], event["length_register"]
        if not (1 <= number <= 99 and 1 <= offset <= 99):
            raise ValueError("T<nn><oo> holds tool and offset numbers 1 to 99")
        return [f"T{number:02d}{offset:02d}"]

    def on_surface_speed(self, event):
        self._speed(event["max_rpm"], self.machine.max_spindle_rpm, "spindle")
        self.rpm = event["max_rpm"]
        speed = event["m_min"] / (0.3048 if self.machine.output_units == "inch" else 1)
        return [
            f"G50 S{round(event['max_rpm']):d}",
            f"G96 S{round(speed):d} {'M3' if event['direction'] == 'cw' else 'M4'}",
        ]

    def on_spindle(self, event):
        # Whole revolutions a minute.
        return super().on_spindle(dict(event, rpm=round(event["rpm"]))) if event["rpm"] else super().on_spindle(event)

    def on_coolant(self, event):
        if event["mode"] == "mist":
            raise ValueError("the lathe manual names no mist coolant; use flood")
        return super().on_coolant(event)

    def thread(self, words, lead):
        blocks = self.set_feed_mode(self.feed_per_rev)
        # F was the lead: the next feed says its own again.
        self.feed = None
        return blocks + super().thread(words, lead)

    def spindle_mode(self, mode):
        codes = self.machine.c_axis_codes
        return [] if codes is None else [codes[0 if mode == "c_axis" else 1]]

    def live_spindle(self, live):
        if live["rpm"] == 0:
            return ["M135"]
        if live["tapping"]:
            # "It is not necessary to start the spindle in the correct direction; the control does this" (p. 380).
            return [f"S{round(live['rpm']):d}"]
        return [f"P{round(live['rpm']):d} {'M133' if live['direction'] == 'cw' else 'M134'}"]

    def on_spindle_orient(self, event):
        word = self.oriented(event)
        self.live = dict(self.live, rpm=0.0)
        # P whole degrees, R to two decimals.
        return [f"M219 P{word:.0f}." if word == int(word) else f"M219 R{word:.2f}"]

    def clamp_code(self, on):
        return _BRAKE[0 if on else 1]

    def interpolate(self, before, after):
        # The words of the mode count from other zeros, and X from another scale: all are said again.
        for address in "XY":
            self.words.pop(address, None)
        self.feed = None
        if after["mode"] == "polar":
            self.x_radius, self.plane = True, "xy"
            return ["G17", "G112"]
        if after["mode"] == "cylindrical":
            if self.machine.cylinder_y_positive is None:
                raise ValueError(
                    "the cylindrical path (G107) needs cylinder_y_positive: which way a positive Y turns C is not in "
                    "the manual, so the machine must show it"
                )
            text = self.length(2 * after["radius_mm"])
            self.cylinder = (float(text) * self.machine.unit / 2, self.c)
            return [f"G107 Y0. C0. Q{text}"]
        if before["mode"] == "polar":
            self.x_radius, self.plane = False, "xz"
            self.words["Y"] = self.length(0.0)
            return ["G113", "G18"]
        self.words["Y"] = self.length(0.0)
        self.words.pop("C", None)
        self.cylinder = None
        return ["G107"]

    def polar_block(self, block):
        curve = block["curve"]
        if block["feed_mm_min"] is None:
            words = self.axis_words(curve["end"])
            return ["G0 " + " ".join(words)] if words else []
        if curve["kind"] != "line":
            return self.arc(curve, self.feed_word(block["feed_mm_min"]), self.machine.tolerance_mm)
        words = self.axis_words(curve["end"])
        return [" ".join(["G1", *words, *self.feed_word(block["feed_mm_min"])])] if words else []

    def cylindrical_block(self, block):
        radius, zero = self.cylinder
        sense = 1 if self.machine.cylinder_y_positive else -1
        start, end = block["curve"]["start"], block["curve"]["end"]
        c0, c1 = block["c_rad"]
        words = []
        for address, value in (("X", end[0] * (2 if self.machine.x_diameter else 1)), ("Z", end[2])):
            words += self._changed(address, self.length(value))
        words += self._changed("Y", self.length(sense * (c1 - zero) * radius))
        if not words:
            return []
        if block["feed_mm_min"] is None:
            return ["G0 " + " ".join(words)]
        # F is the speed on the mapped cylinder: the length there in the block's time.
        length = math.hypot(math.dist(start, end), (c1 - c0) * radius)
        return [" ".join(["G1", *words, *self.feed_word(length / block["seconds"] * 60)])]

    def tap(self, block):
        curve = block["curve"]
        axial = curve["start"][0] == curve["end"][0]
        place = (block["operation"], *curve["start"], block["c_rad"][0])
        if self.last_tap == place:
            raise ValueError(
                f"{block['operation']}: this control's live tapping is not said to peck: leave peck_mm out"
            )
        self.last_tap = place
        right = self.live["direction"] == "cw"
        words, at = dict(self.words), list(self.at)
        self.axis_words(curve["end"])
        end = self.words
        self.words, self.at = words, at
        pitch = _number(self.tap_pitch(block) / self.machine.unit, self.machine.decimals + 2, True)
        if axial:
            cycle = f"{'G95' if right else 'G186'} Z{end['Z']} R{self.length(curve['start'][2])} F{pitch}"
        else:
            cycle = f"{'G195' if right else 'G196'} X{end['X']} F{pitch}"
        self.feed_mode, self.feed = self.feed_per_minute, None
        return ["G99", cycle, "G80", "G98"]


class HaasMillTurnDecoder(MillTurnDecoder):
    feed_per_minute = "G98"
    feed_per_rev = "G99"
    inverse_time = None
    thread_code, thread_word = "G32", "F"
    thread_lead_along_path = False
    rapid_one_axis = True

    def __init__(self, machine, start):
        super().__init__(machine, start)
        self.framing = 0
        self.cycle = False
        self.cylinder = None

    def read(self, line):
        if line == "%":
            self.framing += 1
            if self.framing == 1 or (self.framing == 2 and self.ended):
                return []
            raise ValueError("% only opens and closes the program")
        if self.framing != 1:
            raise ValueError("the program begins with %")
        number = re.fullmatch(r"O(\d{5})", line)
        if number:
            if int(number[1]) != self.machine.program_number:
                raise ValueError("the O number is not the machine's program_number")
            return []
        return super().read(line)

    def control(self, codes, values):
        if self.cycle and codes != ["G80"]:
            raise ValueError("a tapping cycle is still on: G80 is missing")
        if self.take(codes, "G80"):
            self.cycle = False
            return []
        if not codes and list(values) == ["T"]:
            word = int(values.pop("T"))
            return [dict(do="tool", number=word // 100, offset=word % 100)]
        if not codes and list(values) == ["S"]:
            self.live = dict(rpm=values.pop("S"), direction=None)
            return [dict(do="live", **self.live)]
        if self.take(codes, "G50"):
            self.css_limit = values.pop("S")
            return []
        live = self.take(codes, "M133", "M134", "M135")
        if live:
            rpm = 0.0 if live == "M135" else values.pop("P")
            self.live = dict(rpm=rpm, direction={"M133": "cw", "M134": "ccw", "M135": None}[live])
            return [dict(do="live", **self.live)]
        if self.take(codes, "M219"):
            if len(values) != 1 or not set(values) <= {"P", "R"}:
                raise ValueError("M219 takes its angle as P or R")
            address, angle = values.popitem()
            if address == "P" and angle != int(angle):
                raise ValueError("M219 P is whole degrees")
            return self.orient(angle)
        brake = self.take(codes, *_BRAKE)
        if brake:
            return [dict(do="clamp", on=brake == _BRAKE[0])]
        axis = self.take(codes, "M154", "M155")
        if axis:
            if self.machine.c_axis_codes is None:
                raise ValueError(f"{axis}: this software has no such code (c_axis_codes is None)")
            self.c_axis, self.c = axis == "M154", None
            return [dict(do="spindle_mode", mode="c_axis" if self.c_axis else "turning")]
        if self.take(codes, "G112"):
            if self.plane != "xy" or self.c is None or abs(self.at[1]) > 1e-9:
                raise ValueError("G112 needs G17, C at zero and the tool on the centre line")
            if abs(self.c - math.tau * round(self.c / math.tau)) > 1e-6:
                raise ValueError("G112 begins with C at zero")
            self.x_radius, self.interpolation = True, dict(mode="polar")
            return [dict(do="interpolation", interpolation=dict(self.interpolation))]
        if self.take(codes, "G113"):
            if self.interpolation["mode"] != "polar":
                raise ValueError("G113 without G112")
            self.x_radius, self.interpolation = False, dict(mode="joints")
            # X and C stand where the last point of the face put them.
            self.at[0], self.at[1] = math.hypot(self.at[0], self.at[1]), 0.0
            return [dict(do="interpolation", interpolation=dict(mode="joints"))]
        if self.take(codes, "G107"):
            return self.cylindrical(values)
        cycle = self.take(codes, "G195", "G196", "G95", "G186")
        if cycle:
            return self.rigid_tap(cycle, values)
        if self.interpolation["mode"] == "polar" and "C" in values:
            raise ValueError("C cannot be used in G112")
        return None

    def cylindrical(self, values):
        if not values:
            if self.interpolation["mode"] != "cylindrical":
                raise ValueError("G107 ends a mapping that is not on")
            self.interpolation, self.cylinder = dict(mode="joints"), None
            return [dict(do="interpolation", interpolation=dict(self.interpolation))]
        if self.interpolation["mode"] != "joints" or self.c is None:
            raise ValueError("G107 starts a mapping with C positioned and no other mode on")
        if values.pop("Y") != 0 or values.pop("C") != 0:
            raise ValueError("G107 maps from Y0 C0")
        if abs(self.c - math.tau * round(self.c / math.tau)) > 1e-6:
            raise ValueError("G107 begins with C at zero")
        radius = values.pop("Q") * self.machine.unit / 2
        self.cylinder = (radius, self.c)
        self.interpolation = dict(mode="cylindrical", radius_mm=radius)
        return [dict(do="interpolation", interpolation=dict(self.interpolation))]

    def spindle(self, codes, values, mode):
        if self.machine.c_axis_codes is None and ("M3" in codes or "M4" in codes):
            # Turning disengages the C axis, and where it stood is lost.
            self.c_axis, self.c = False, None
        return super().spindle(codes, values, mode)

    def targets(self, values):
        if self.cylinder is None:
            if self.machine.c_axis_codes is None and "C" in values:
                # "The lathe automatically engages/disengages the C-Axis when the axis is commanded" (p. 225).
                if self.rpm:
                    raise ValueError("a C word while the main spindle turns")
                self.c_axis = True
            return super().targets(values)
        if "C" in values:
            raise ValueError("under G107 the angle is a Y word")
        radius, zero = self.cylinder
        c = self.c
        if "Y" in values:
            sense = 1 if self.machine.cylinder_y_positive else -1
            c = zero + sense * values.pop("Y") * self.machine.unit / radius
        end, _ = super().targets(values)
        return end, c

    def path_length(self, move):
        if self.cylinder is None:
            return super().path_length(move)
        return math.hypot(math.dist(move["start"], move["end"]), (move["c"][1] - move["c"][0]) * self.cylinder[0])

    def rigid_tap(self, code, values):
        if self.feed_mode != self.feed_per_rev:
            raise ValueError(f"{code} needs G99: its F is the lead")
        if not self.live or not self.live["rpm"]:
            raise ValueError(f"{code} without the live tool's speed")
        start, pitch = tuple(self.at), values.pop("F") * self.machine.unit
        if code in ("G95", "G186"):
            if abs(values.pop("R") * self.machine.unit - start[2]) > 1e-6:
                raise ValueError(f"{code}: R is not where the tool stands")
            only = "Z"
        else:
            only = "X"
        if set(values) != {only}:
            raise ValueError(f"{code}: only {only} moves in this cycle")
        end, c = self.targets(values)
        end = tuple(end)
        self.cycle = True
        common = dict(
            do="move",
            role="tap",
            c=(c, c),
            interpolation=dict(self.interpolation),
            pitch=pitch,
            direction="cw" if code in ("G195", "G95") else "ccw",
        )
        return [
            dict(common, start=a, end=b, curve=dict(kind="line", start=a, end=b))
            for a, b in ((start, end), (end, start))
        ]


@dataclass(frozen=True, kw_only=True)
class HaasMillTurnMachine(MillTurnMachine):
    program_number: int
    c_axis_codes: tuple | None
    cylinder_y_positive: bool | None = None

    post = HaasMillTurnPost
    decoder = HaasMillTurnDecoder

    @property
    def silent_spindle_mode(self):
        return self.c_axis_codes is None

    def __post_init__(self):
        super().__post_init__()
        if type(self.program_number) is not int or not 1 <= self.program_number <= 99999:
            raise ValueError("program_number is 1 to 99999 (O and five digits)")
        if self.c_axis_codes not in (None, ("M154", "M155")):
            raise ValueError('c_axis_codes is ("M154", "M155"), or None for software that engages C by itself')
        if not self.axes.c.clamped:
            raise ValueError("the lathe's C axis has the main spindle's brake (M14, M15): declare CAxis(clamped=True)")
        if not self.axes.independent_rapids:
            raise ValueError("G0 runs each axis at its own rate: declare independent_rapids=True")
