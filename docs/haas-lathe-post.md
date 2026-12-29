# Haas lathe post (Next Generation Control)

[`examples/haas_lathe_post.py`](../examples/haas_lathe_post.py) writes lathe
setup programs for Haas lathes with the Next Generation Control (ST, TL and
similar), two-axis turning: facing, roughing, finishing, grooving, parting
off, threading, and drilling and boring on the centreline, in millimetres or
inches. It reads its own output back for checking.

Page numbers are the printed ones of these Haas documents:

- **LOM**: Lathe Operator's Manual, Next Generation Control, 96-8910
  revision T, March 2023 (haascnc.com, Service, operator's manuals; the
  December 2018 edition, revision J, has the same `G00`, `G04`, `G32`, `G50`,
  `G61`, `T` and M rules).
- **LPW**: [Lathe Programming Workbook](https://haascnc.com/content/dam/haascnc/en/service/reference/programming-workbooks/lathe---programming-workbook.pdf),
  Haas Automation, copyright 2015, for how many decimals each address takes.
- **MOM**: Mill Operator's Manual, Next Generation Control, 96-8210 revision
  T, March 2023, for the unit of `G187`'s E.
- **LOM05**: Lathe Operator's Manual 96-8700 revision L, June 2005, the
  control before this one, for how a tapered thread's leads are measured.

```python
import math
import haas_lathe_post as h
from camlib.turning import TurnToolChange

# No tool's tip is further than 30 mm (radius) and 40 mm (z) from any
# other's on this turret: one statement about the machine, made once.
change = TurnToolChange.carriage_kept(tip_within_mm=(30, 40))
# lathe = camlib.Setup("lathe", tool_change=change, ...)
header = job.compile().setup("lathe").program_header()
tools = tuple(ToolSetting.for_tool(t, number=i, length_register=i)
              for i, t in enumerate(header.tools, 1))
# camlib assumes nothing about the machine: declare it.
declared = dict(
    output_units="mm",
    decimals=3,
    max_feed_mm_min=5000,
    arcs=True,
    helices=False,
    max_sweep_rad=math.tau,
    max_tool_number=12,
    max_length_register=99,
    tool_changes=True,
    flood=True,
    rapid_mm_min=8000,
)
machine = h.define_machine("Lathe", tools, max_spindle_rpm=4000, program_number=1001,
                           tool_change_tip_within_mm=(30, 40), **declared)
nc = job.post_nc("lathe", machine=machine, post=h.HaasLathePost,
                 decoder=h.HaasLatheDecoder).text
```

| Item | Output | From the manual |
| --- | --- | --- |
| Framing | `%`, `O01001` … `M30`, `%` | "the letter O ... followed by a 5-digit number", `%` at both ends (LOM p. 168, 170) |
| Header | `G21 G18 G40 G80 G97 G98 G61`, `M5 M9`, `G54`, one code a block | "Only one M-code is allowed per line of code" (p. 405). No `G90`: it is the turning cycle (p. 358), X and Z are absolute (p. 171) |
| Units | `G21` or `G20` | They check Setting 9, they don't change it: "G20 in a program causes an alarm if Setting 9 is not set to inch" (p. 321) |
| Exact stop | `G61` | Without it the control may round a corner by up to Setting 85, 0.05 in as delivered (p. 452). See [Exact stop](#exact-stop) |
| Tool | `T<nn><oo>` (`T0101`), then `G0 X Z` to the start position | "The Tnnoo code selects the next tool (nn) and offset (oo)" (p. 171). See [Tool change](#tool-change) |
| Spindle | `G97 S<rpm> M3`; `G50 S<max>` then `G96 S<speed> M3`, metres or feet a minute | p. 363. S is a whole number (p. 169). See [The G50 limit](#the-g50-limit) |
| Feeds | `G99 F<per revolution>` with `TurningSetup(feed_per_rev=True)`, else `G98` and `F` per minute | p. 363. F takes six decimals: "on this control you can specify F to six place accuracy" (LPW p. 24) |
| X, Z, I, K | X a diameter, I and K radius values from the start of the arc; 3 decimals of a millimetre, 4 of an inch | Setting 285 (p. 470); p. 313-315; "Minimum programmable dimension" (p. 443), LPW p. 24-26 |
| Decimal points | On every X, Z, I, K and F | Settings 77 and 162 decide what a number without one means (p. 450, 461) |
| Rapids | `G0` along X or Z only | "Generally, rapid motion will not be in a straight line" (p. 305), unless Setting 335 says so (p. 474) |
| Arcs | `G2`, `G3` | X+ up and Z+ to the right for a turret lathe (p. 314); the corner table on p. 310 gives the sense |
| Threads | `G99`, then `G32 X Z F<lead>`, the lead to six decimals (`F0.076923` for 13 threads an inch) | "G99 (Feed per Revolution) must be active" (p. 323). `G76` and `G92` choose their own passes and end in a chamfer from Settings 95 and 96 (p. 346, 359), so the passes are written as they were checked |
| Tapered threads | `F` the lead along Z (`TurnThread` tapers are flatter than 45 degrees, where it is the larger) | "set the feedrate to the larger of the two leads" (p. 323). The one along X is a radius value: "Lx = Lead along X axis (Radius value)", LOM05 p. 128, the same rule and figure with its legend |
| Dwell | `G4 P<seconds>` with its point | "G04 P10. is a dwell of 10 seconds; G04 P10 is a dwell of 10 milliseconds" (p. 316). No longest dwell is stated: declare `dwell_max_s`, or a dwell is refused by name |
| Coolant | `M8`, `M9` | p. 409. The manual names no mist: refused |
| Nose compensation | `TurnFinish(compensation="wear")`: `G1 G42 X Z F` on the entry, `G1 G40 X Z F` on the retract (`G41` inside) | It starts and ends in the block of a straight X or Z move (p. 179); outside is `G42`, inside `G41` (p. 177) |

Holes on the centreline are written as their moves, not as `G81` or `G83`:
what `G83` does between pecks depends on Settings 22 and 52 (p. 352), and
the pecks were planned and checked as moves.

## Tool change

The turret turns where it stands. The manual says so ("you must position X
or Z to a safe location prior to a tool change in order to prevent a crash",
p. 172; "Completes the tool change at this position", p. 385), and that the
new tool's geometry is "added to the work offsets" (p. 171). So no axis moves
at a `T` word, and the new tool's tip is somewhere else than the old one's
was. `define_machine` therefore starts from
`tool_change_position_mode="preserve_carriage"`; camlib still has to be told
one of these:

| At `T<nn><oo>` | Setup | `define_machine(...)` |
|---|---|---|
| The offsets are only in the control's offset table | `TurnToolChange.carriage_kept(tip_within_mm=(radius, z))` | `tool_change_tip_within_mm=(radius, z)`, as above |
| Each tool's offset is stated to camlib too | `TurnToolChange.carriage_kept()` and each `TurnToolSetting.carriage_to_tip_mm` | each `ToolSetting.carriage_to_tip_mm` |
| Settings 337 to 339 (Safe Tool Change Location) are set: the control moves the turret there "for every tool change" (p. 475) | `TurnToolChange.machine_position(tip_at_mm=(radius, z), tip_within_mm=(radius, z))` | `tool_change_position_mode="machine_position"`, `tool_change_tip_at_mm` and `tool_change_tip_within_mm` the same |
| The same, each tool's offset stated to camlib too | `TurnToolChange.machine_position(radius_mm, z_mm)` and each `carriage_to_tip_mm` | `tool_change_position_mode="table"`, each `position_after_mm=change.tip_mm(setting)` |

With a bound, each `T` word is followed by one rapid of X and Z to the
setup's start position (`T0202`, then `G0 X120. Z80.`), checked everywhere the
bound allows ([the carriage kept within a
stated bound](operations/turning-tool-changes.md#the-carriage-kept-within-a-stated-bound), [a machine
position within one](operations/turning-tool-changes.md#a-machine-position-within-a-stated-bound)). Read
back, any other block there is refused.

The first `T` word is followed by the same rapid, whichever way the change is
declared. camlib starts a program with its first tool at the start position;
on a turret that is only so once the tool is brought there. When the program
runs again for the next part, `T0101` turns the turret where the last tool was
put away, and the first tool's tip is off the start position by the difference
of the two offsets. Without the rapid the first moves, one axis at a time,
would run at whatever X (or Z) that happens to be. The first tool is checked over
that way against the new bar, within the bound or from its stated offset, and a
start too close is refused ([the first tool on the next
part](operations/turning-tool-changes.md#the-first-tool-on-the-next-part)). Bring the turret clear of
the work before the first cycle start.

An unclamping turret "moves towards the spindle a tiny amount (perhaps
.1-.2")" (p. 385). camlib does not know it: keep the start position that much
further from the work.

A lathe whose Setting 113 is Tl Post (tools changed by hand) or Gang Tl reads
the same word the same way (p. 458).

## The G50 limit

"The control will not allow the spindle to exceed the S address value
specified in the G50 command", and it is cancelled by "another G50" with "the
maximum spindle RPM for the machine" (p. 326-327). Nothing in the manual
limits that to `G96`. A facing cut held to 1500 rpm would then hold the next
drill to 1500 rpm as well, at a feed per minute meant for 2400. So the post
keeps the limit in mind: before a speed above it, and before the program's
first speed, it writes `G50 S<max_spindle_rpm>`. The decoder refuses a `G97 S`
above the last `G50 S` it read.

Setting 291 (Main Spindle Speed Limit, p. 471) is the shop's own limit and
stays in force over all of it.

## Whole spindle and surface speeds

S has no decimals ("Snnnn", p. 169). A surface speed planned in metres a
minute is rarely whole in feet: 200 m/min is 656.168 ft/min. Such a speed is
refused, naming the nearest (`S656`): plan with
`surface_speed_m_min=656 * 0.3048`, so that the checks and the machine have
the same one.

## Exact stop

Under `G61` every move ends in a stop before the next starts. The manual
warns that "This may cause deeper cutting where the tool stops" (p. 328).

The other choice is `G187 P<smoothness> E<rounding>`, which bounds the corner
rounding instead of removing it (p. 379). E is in the program's unit: the
mill manual of the same control suggests "E0.002 (inch) or E0.05 (metric)"
(MOM p. 334), and the lathe manual lists E with the addresses it reads in
ten-thousandths of an inch or thousandths of a millimetre by Setting 9
(p. 461). The post writes `G61` all the same:

- The path that is checked is the path as written. Each move of it may already
  be off the plan by the declared tolerance, and what `G187` rounds is added to
  that without being checked. `G61` adds nothing.
- An E small enough for a turned part's tolerance gains little: "Changing
  Setting 85 to a low value may make the machine operate as if it is in exact
  stop mode" (p. 379), and at zero it is exact stop (p. 452).

What `G187` would save is the stop where two blocks meet without a corner. A
shop that prefers that on a wide tolerance can subclass the post and write it,
with E taken off the tolerance it declares.

## Premises

Declared by using the post, not checked on the machine:

- Setting 9 is the program's unit. Setting 285 is TRUE (X in diameters, p. 470).
- Settings 45 and 47 are OFF and no `G101` is in force (no mirror image,
  p. 364, 447). No `G391` (p. 402). `G52` is gone after M30, a reset or a power off
  (p. 206); the global coordinate (`G50` with an axis word, p. 327) is what
  it was when the tools were touched off.
- Tools are touched off on a diameter and a face (p. 128-129): the program
  moves each tool's imaginary tip.
- With nose compensation the offset's Radius column holds only the wear and
  Radius Wear stays zero: "If the value of any tool nose radius offset is set
  to zero, no compensation is generated for that tool" (p. 180). Tip
  Direction is 3 outside, 2 inside for right-hand tools (p. 192).
- Offset numbers: the offset page has 99 (p. 123), page 171 says 1 to 50. Use
  the first fifty where the control ends there.
- On a lathe with a gearbox the gear is chosen before the program: page 169
  says the control does not choose it, page 170 that it does. `M41` and
  `M42` are not written.

Arcs need exactly consistent words (`radius_tolerance_mm=0`) within
`min(machine.tolerance_mm, setup.tolerance_mm)`: an arc that cannot be written
within that bound is refused at posting, or becomes checked line segments
with `LoweringOptions(native_arcs=True)`.

## Live tools, C and Y

They are [`examples/haas_millturn_post.py`](../examples/haas_millturn_post.py),
for the same control and from the same manual: see [mill-turn](mill-turn.md).
Both posts write the same header, the same `T` words, `G98`/`G99`, `G50`/`G96`/`G97`
and `G32`.

## Checks

`python/tests/test_haas_lathe_post.py` reads the posted programs with
`python/tests/haas_lathe_reader.py`, which was written from the manual, uses
nothing of camlib and also reads the manual's own sample programs. Two
programs in that test, one in millimetres and one in inches, were worked out
by hand. No program has been run on a real control: verify on the machine
before cutting.
