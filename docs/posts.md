# Postprocessors

A postprocessor turns camlib's typed motion (lines, arcs, helices, tool
changes, spindle, coolant) into G-code for one controller. In camlib it is
ordinary Python: a `Machine` describes the controller and tool table, and a
`GCodePost` subclass decides how each event is written.

Every block a post writes is **decoded again** by an independent reader and
compared with the planned motion before it is accepted. A post that writes the
wrong coordinate, feed, plane or modal state makes the run fail. It cannot
produce a quietly different program.

No post has been proven on a real machine: simulate the posted file in your own
tools, dry-run it above the part and single-block the first run.

- [Machine crash check at export](#machine-crash-check-at-export)
- [Machine](#machine)
- [Dialect](#dialect)
- [What a post writes](#what-a-post-writes)
- [Probing](#probing)
- [Beam power on the move](#beam-power-on-the-move)
- [Beam marking](#beam-marking)
- [Arcs that cannot be written exactly](#arcs-that-cannot-be-written-exactly)
- [Axis words a straight move leaves out](#axis-words-a-straight-move-leaves-out)
- [Writing your own post](#writing-your-own-post)
- [Machines with rotary axes](#machines-with-rotary-axes)
- [Tool changes and the program's end](#tool-changes-and-the-programs-end)
- [Posting without Python (Rust, WebAssembly)](#posting-without-python-rust-webassembly)
- [What a passing post does and does not prove](#what-a-passing-post-does-and-does-not-prove)

## Controller examples

These are ordinary Python files in [`examples/`](../examples). Each targets one
documented controller generation and lists the settings it assumes. Verify
them against your machine before use:

| File | Controller | Notes |
| --- | --- | --- |
| `GCodeDialect.linuxcnc()` | LinuxCNC 2.9 | `GCodeDialect.linuxcnc(beam_s_max=...)` writes a beam as `M3 S`/`M5`, and with `beam_power_moving="analog_output"` its power on an output that changes on the move (`M67`/`M68`); `probing="g38"` writes probing cycles |
| `grbl_post.py` | GRBL 1.1h | Lines only (arcs as checked segments), one preloaded tool, checked with GRBL's own binary32 arithmetic; vertical moves are written with Z only. `define_machine(..., beam_s_max=1000)` (= `$30`) writes a laser as `M4 S` (laser mode `$32=1`), a power change on the move as S in that move's block; with `beam_mark="power"` it also marks, as `M4 S<marking power>`. A pierce delay is written with the beam on: `G1 M3` (with `F` at the declared maximum feed until the program has stated a feed; no move is made at it), `G4 P<s>`, `M4`, since under M4 the laser is off while the machine stands still and is on only in G1/G2/G3 (Grbl v1.1 Laser Mode); the decoder checks the beam is on at every dwell. `grbl_linear.py` is a complete example |
| `carvera_post.py` | Makera Carvera (metric milling) | Python and Rust named pair; [setup and retract premises](carvera-post.md) |
| `haas_ngc_post.py` | Haas NGC (2020 manual) | [setup notes](haas-ngc-post.md) |
| `fanuc_0imb_post.py` | FANUC 0i-MB | [setup notes](fanuc-0imb-post.md); `inspection_plus_fast_feed_mm_min=` posts probing as Renishaw Inspection Plus macros |
| `lnc_mill_post.py` | LNC milling, LNC-M8000 (A-LNC programming manual V01.02) | [setup notes](lnc-mill-post.md); native G2/G3 in G17/G18/G19 checked against parameter 50048; canned cycles and M29 rigid tapping with the declared parameters |
| `lnc_x7_post.py` | LNC M5800 on a SYIL X7 (shop layout over `lnc_mill_post.py`) | [setup notes](lnc-x7-post.md); `G00` rapids with a declared linear X/Y rapid premise, `%`/`O`, tool list, `M01`, `G53`/`G28` at the top, modal words; same decoded checks as the reference |
| `siemens808d_post.py` | SINUMERIK 808D native | [setup notes](siemens808d-post.md); CYCLE84 rigid tapping in both hands with the declared spindle premises |
| `siemens828d_post.py` | SINUMERIK 828D, 840D sl, ONE, three axes | [setup notes](siemens828d-post.md); the 808D's native subset by these controls' manuals: `RTLION`, each control's own words for the 5th and 6th work offset, `COMPOF` where the control has it, `CYCLE84` with its pitch in millimetres |
| `siemens808d_iso_post.py` | SINUMERIK 808D ISO mode | [setup notes](siemens808d-iso-post.md); G84/G74 rigid tapping with the declared GUD settings |
| `centroid_post.py` | Centroid CNC12 mill (Acorn, Oak, ...) | [setup notes](centroid-post.md) |
| `fanuc_30i_rotary_post.py` | FANUC 30i/31i/32i-B, 0i-F, rotary axes | [setup notes](fanuc-rotary-post.md); explicit positions, `G68.2`+`G53.1`, `G43.4`, `G7.1`, `G12.1` |
| `siemens840d_rotary_post.py` | SINUMERIK 840D sl, 828D, ONE, rotary axes | [setup notes](siemens-rotary-post.md); explicit positions, `CYCLE800`, `TRAORI`, `TRACYL`, `TRANSMIT` |
| `haas_rotary_post.py` | Haas NGC, rotary axes | [setup notes](haas-rotary-post.md); explicit positions, `G254`, `G268`, `G234`, `G107` |
| `linuxcnc_rotary_post.py` | LinuxCNC 2.9, rotary axes | [setup notes](linuxcnc-rotary-post.md); explicit positions, tool centre point through switchable kinematics |
| `centroid_rotary_post.py` | Centroid CNC12 mill, rotary axes | [setup notes](centroid-rotary-post.md); explicit positions, `G43.4` |
| `bevel_head_post.py` | LinuxCNC 2.9 with `5axiskins` (plasma or laser), and Hypertherm EDGE Connect with a tilt-rotator (bevel cutting) | [Bevel heads](#bevel-heads); `M428`, `M3`/`M5`, `G93`, for a laser `M67`/`M68` and its gas; or `M29`, `M90`, `G01 X Y A`, `M07`/`M08` |
| `siemens840d_bevel_laser_post.py` | SINUMERIK 840D sl, a laser on a turning and tilting head (bevel cutting) | [Bevel heads](#bevel-heads); `TRAORI`, `$A_OUT`/`$A_OUTA`, `G642`, `CLC(3)` |
| `qtplasmac_post.py` | LinuxCNC 2.9 QtPlasmaC (plasma) | [setup notes](qtplasmac-post.md) |
| `centroid_plasma_post.py` | Centroid CNC12 plasma (Acorn THC) | [setup notes](centroid-plasma-post.md) |
| `wincnc_plasma_post.py` | WinCNC 3.x plasma (WinCNC THC) | [setup notes](wincnc-plasma-post.md) |
| `centroid_lathe_post.py` | Centroid CNC12 lathe (diameter X, T0101, G96/G50, G99, G32) | [setup notes](centroid-lathe-post.md) |
| `fanuc_lathe_post.py` | FANUC lathe, G-code system A (%, O number, decimal points, T0101, G50/G96, G99, G32) | [setup notes](fanuc-lathe-post.md) |
| `linuxcnc_millturn_post.py` | LinuxCNC lathe with a C axis and live tools | [Mill-turn](mill-turn.md#posting) |
| `haas_millturn_post.py` | Haas lathe with a C axis and live tools | [Mill-turn](mill-turn.md#posting) |
| `haas_lathe_post.py` | Haas lathe, Next Generation Control (%, O number, decimal points, T0101, G50/G96, G99, G32, G61) | [setup notes](haas-lathe-post.md) |

Add `examples` to `PYTHONPATH`, or copy the file next to your code. The
controller examples write curves as checked line segments by default.

## Machine crash check at export

`Machine.crash_model` holds a required physical `camlib.machine.MachineModel`
for release through `Job.post_nc` or `PostedRun.export`. Missing checking refuses
by default; `accept={"unchecked_machine"}` is an explicit recorded override.
Both APIs replay actual decoded output against stock before export. See
[the full model contract and limits](machine.md), including mesh fixtures,
head/table axes, lathe equipment, rapid envelopes and tool-change routes.
Low-level `post_events` remains a stockless formatter, not a release gate.

### What is checked before planning, and what on the posted program

A setup's checks (`StreamChecks`, and a job's finished part) are made on the
**posted program**, read back from its G-code: scene, machine limits, stock
contact, the material targets and the finished part, every move and every
stage. Those are the records and findings of a `PostedRun`, and what export
goes by. The planned moves are not checked a second time beside them (#757).
Two kinds of operation are the exception, because the engine plans them only
with checks: drilling with `r_plane_travel` keeps the scene and stock contact
checks while it is planned, and a `SuppliedToolpath` the stock contact check.

`Job.post` and `CompiledSetup.post` refuse the following themselves, before
any move is planned, with the `SimulationError` an ordinary `Simulation` of the
setup gives:

- a starting stock that is not valid, `initial_stock` included;
- checks that are not valid for the setup's operations and stock;
- checks that cannot be prepared: a scene, a target (its mesh or region, and
  what proves each move against it) or a finished part's surface that the
  engine does not take;
- a part that does not lie within its stock (#546). This one comes from
  `post()` too, not from the run it returns.

Preparing is done once for this and let go; the posted program's run prepares
the checks again for itself. `post(cancel=...)` stops it like the rest of
posting (`ValueError`, "post cancelled"), and so does the time limit of
`compare_candidates`.

What an operation's planner refuses, and what the checks find in the program,
comes from the run, as it reaches it.

### Sequential playback journal reading

To export or inspect a posted run's committed prefix (`0..count`) without
reopening journal files on every motion, use `PostedRun.iter_posted_chunks(count=None)`
(yielding `(frame, start_s, end_s, first_nc_line)`) or
`PostedRun.iter_motion_lines(count=None)` (#758). Each referenced post chunk is
verified once while every motion still checks `post-motions.idx`, identity,
digest, source/NC linkage, and committed `motions.bin` cross-binding. Motions
without a dedicated line interval (such as moves inside canned cycles) yield
`None` for `first_nc_line`. Wrap the iterator in `contextlib.closing(...)` when
consuming a prefix or before `run.close()` so journal handles close
deterministically.

## Machine

```python
import math
from camlib.post import GCodeDialect, Machine, ToolSetting

machine = Machine(
    "My mill",
    tools=(ToolSetting.for_tool(tool, number=1, length_register=1,
                                position_after_mm=(0, 0, 50)),),
    # Required: camlib assumes nothing about the machine.
    dialect=GCodeDialect.linuxcnc(),  # the controller's G/M codes
    output_units="mm",          # or "inch"
    decimals=3,                 # what the controller reads (3 mm / 4 inch on FANUC/Haas)
    max_feed_mm_min=10000, max_spindle_rpm=24000, rapid_mm_min=10000,
    planes=("xy", "xz", "yz"), arcs=True, helices=True, max_sweep_rad=math.tau,
    max_tool_number=99, max_length_register=99, tool_changes=True,
    flood=True, mist=False, tool_change_position_mode="table",
    # Optional: engine accuracy and checks.
    tolerance_mm=0.01,          # total allowed deviation of posted vs planned path
    tip_travel_mm=((-100, -100, -100), (100, 100, 100)),  # travel check
)
```

`tip_travel_mm` is the travel of one tool's tip (machine coordinates). With
tools of different gauge lengths declare the machine's own axis travel
instead, `gauge_travel_mm=((x_min, y_min, z_min), (x_max, y_max, z_max))`
(the spindle gauge line, as the controller's soft limits state it): each
tool's decoded moves are then checked against that box lowered by the tool's
gauge length, and `Machine.verification_limits()` gives the planned-move
checks the same limits. See
[Machine travel with tools of different lengths](python.md).

The decoded words are compared with the travel by the same rule as the
planned moves ([the travel rule](python.md#the-travel-rule)): a position on a
limit is inside, a decoded position beyond one is refused however small the
step. Words are rounded to `decimals`, so a planned position on a limit is
written exactly only when the work offset and the limit are multiples of the
output step; otherwise it can round beyond the limit and the post refuses,
naming the axis, the decoded position and the limit.
An arc whose rounded words leave its end off the circle drawn from the start
about the centre (an endpoint gap) must be inside the limit by that gap: an
arc tangent to a travel limit posts only when its words are exact.

Key settings:

- **`tools`**: the machine tool table. `position_after_mm` is where the tool
  tip is after a tool change (`tool_change_position_mode="table"`, which
  requires it; the other modes do not read it and it may be left out); the next
  operation travels at the higher of that height and its clearance before it
  descends (no rapid moves sideways while descending), so the declared pose
  must match the real machine. Plan a multi-tool job with
  `Setup(tool_change=ToolChangeTable.from_machine(machine))` so each new tool
  starts at its table pose (see [Getting started](getting-started.md#more-than-one-tool)). With
  `tool_change_position_mode="preserve_tip"` the tip is instead assumed to
  return to where it was. With `tool_change_position_mode="z_home"` and
  `tool_change_home_z_mm` (the spindle gauge line's machine Z after M6), M6
  sends Z home and leaves X and Y where they were (Centroid CNC12). Plan the
  job with the matching `Setup(tool_change=ToolChangePosition(gauge_z_mm=...))`
  (the same height in work coordinates: home Z minus the work offset Z), so
  each new tool's first move comes down from there and is checked like any
  other rapid. With `tool_change_position_mode="preserve_spindle"` no axis
  moves at the tool change: the spindle gauge line stays, so the new tip is
  the old tip moved along Z by the old gauge length minus the new one. Plan
  with `Setup(tool_change=ToolChangeInPlace())`, or with
  `ToolChangeInPlace(retract_gauge_z_mm=...)` to have the program retract Z
  to a stated height before each change (see
  [LinuxCNC tool changes](#linuxcnc-tool-changes)). On a lathe,
  `tool_change_position_mode="preserve_carriage"` declares a `T<nn><oo>`
  word that moves no axis and only applies the new tool's offset: the
  controlled point moves by the new tool's `ToolSetting.carriage_to_tip_mm`
  (x as a radius, z) minus the old one's, which the mode requires of every
  tool. Plan with `Setup(tool_change=TurnToolChange.carriage_kept())` (see
  [Lathe tool changes](operations/turning-tool-changes.md)). Where the
  offsets are only in the control, `tool_change_tip_within_mm=(x radius, z)`
  on the same mode states one bound instead (how far any tool's controlled
  point on the tool post can be from any other's): no `carriage_to_tip_mm`
  is read, each `T` word is followed by a rapid of X and Z to the start
  position, and the decoder refuses any other block there.
  When `tip_travel_mm` is also declared, the whole regroup region (the box
  about where the previous tool stopped and the rectangle to the start
  position) is checked against `tip_travel_mm` under the travel rule.
  Plan with `TurnToolChange.carriage_kept(tip_within_mm=...)`, the same
  value. `tool_change_position_mode="machine_position"` declares a lathe
  whose control takes the carriage to a place of its own at every `T` word:
  `tool_change_tip_at_mm=(x radius, z)`, where a tool's controlled point is
  there, and `tool_change_tip_within_mm`, how far any other tool's can be
  from it. The same rapid follows every `T` word, and is required. Plan with
  `TurnToolChange.machine_position(tip_at_mm=..., tip_within_mm=...)`
  ([a machine position within a stated
  bound](operations/turning-tool-changes.md#a-machine-position-within-a-stated-bound)). `job.post` and
  `job.post_nc` refuse a setup whose tool-change pose disagrees with the
  machine's, before planning.
- **`diameter_register`** (per `ToolSetting`): the D register holding the
  tool's wear, written with `G41`/`G42` for `Contour(compensation="wear")`.
  `ThermalCut(compensation="control")` writes no register: the dialect's
  `compensation_amount_word` carries the amount.
- **`decimals`**: output precision. 3 mm / 4 inch is what FANUC/Haas-class
  controls accept. LinuxCNC and GRBL accept more.
- **`thread_lead_decimals`**: the decimals of the thread lead word (G32/G33
  `F` or `K`) where the control reads the lead finer than its axis words;
  None (default) writes it at `decimals`. FANUC lathes at increment system
  IS-B read the G32 lead to 4 decimals of a millimetre and 6 of an inch
  ("Metric input 0.0001 to 500.0000 mm, Inch input 0.000001 to 9.999999
  inch", FANUC Series 0i-MODEL F for Lathe System Operator's Manual,
  B-64604EN-1/01, 3.2, Table 3.2 (a), p. 25), so a 1/2-13 UNC lead (1/13
  inch) is `F0.076923`; the FANUC lathe example post declares them for 3
  decimal millimetre and 4 decimal inch output. A Haas lathe reads every `F`
  to 6 decimals (Haas Lathe Programming Workbook, 2015, p. 24), which its
  example post declares. Between `decimals` and 9.
- **Curves**: `arcs`, `helices`, `planes` and `max_sweep_rad` declare which
  G2/G3 moves the controller takes.
- `dialect`: the G/M codes. `GCodeDialect.linuxcnc()` is LinuxCNC 2.9; the
  controller posts in `examples/` declare their own.
- **`rapid_mm_min`**: the machine's rapid rate (nominal time of G0 moves).
- **Frames**: `work_offset` (1 → G54), `frame` (the program frame) and
  `work_to_machine` (where work zero sits in machine coordinates, for the
  travel and Z-home checks).
- **Traverse**: `traverse_feed_mm_min` writes rapids as G1 at that feed, for
  controllers whose G0 does not move in a straight line (Centroid doglegs).
- **Limits**: `max_feed_mm_min`, `max_spindle_rpm`, `max_tool_number`,
  `max_length_register`, `tool_changes` (False: one preloaded tool), `flood`,
  `mist`; `feed_tolerance_mm_min` (0.1) is the allowed feed difference.
  These declared values are the only machine limits a program is held to
  (#429): the motion checks themselves bound nothing but numeric safety
  (finite numbers, signs, coordinates within ±1e6 mm, sweeps up to 1000
  turns). A feed per revolution, a thread lead, a surface speed or a dwell
  has no bound of camlib's own; a feed per revolution is held to
  `max_feed_mm_min` move by move, as mm/rev times the highest rpm along the
  move, and a dwell to the dialect's `dwell_max_s` when it is written. A
  refusal names the operation, the value, the limit and the field it comes
  from, with the event (and move) index after the words, for example
  `face: the programmed feed, the feed per revolution 250 mm/rev at 2500 rpm
  (the highest along the move), 625000 mm/min, is above the machine's
  maximum feed 10000 mm/min (Machine.max_feed_mm_min) (move 3, event 7)`.
- **Path and axis feed limits**: `max_feed_mm_min` is the limit on the feed
  along the path, the controller's coordinated-move limit (LinuxCNC: `[TRAJ]
  MAX_LINEAR_VELOCITY`, "the maximum velocity for any axis or coordinated
  move", INI configuration). `max_axis_feed_mm_min` holds each axis to its own
  limit (LinuxCNC: `[AXIS_<letter>] MAX_VELOCITY`): a move's speed along X, Y
  and Z is checked against X's, Y's and Z's, and a move over one is a
  violation. A machine whose axes have different rates (a mill whose Z is
  slower than X and Y, say) declares them there; declaring the slowest axis's
  rate as `max_feed_mm_min` instead would hold an XY move to the Z axis's limit
  (#496). A move over an axis's limit is refused naming the operation, the
  kind of move, the axis's feed and its limit, and the feed to lower and
  below what (the programmed feed at which that axis reaches its limit;
  a feed exactly on it is refused too, #518), for example `face: a plunge or
  ramp (move 3) feeds Z at 2600 mm/min, faster than the machine's Z axis
  allows (at most 2286 mm/min, Machine.max_axis_feed_mm_min): lower its
  plunge or ramp feed (plunge_mm_min, or the entry's own feed) below 2286
  mm/min`. The posted words can make a move faster than planned: a feed
  rounded up, a line's rounded end, an arc's rounded end and centre. Where
  the plan keeps `max_feed_mm_min`, every axis's limit and
  `max_normal_accel_mm_s2` (an arc's rounded words can make it tighter) and the
  words alone would not, that move is written at the most its words allow, on the next
  lower step of `F`; every other move is written as planned. (5000 mm/min in
  inches at 4 decimals is `F196.8504`, 5000.0002 mm/min; at a limit of 5000 it
  is written `F196.8503`.) A post that writes its own feed instead is still
  refused, saying that it is the written words and that writing more decimals
  is the other fix. A move under compensation by an amount the control applies
  itself is held by the path the control runs. Canned cycles and taps are not
  slowed.
- **Dynamics**: `max_normal_accel_mm_s2` and `max_axis_feed_mm_min` report curve
  feeds the machine cannot reach. On a machine with rotary axes the
  acceleration is the linear axes' own, which a tool centre point move asks for
  too ([multi-axis.md](multi-axis.md), 4.3). `motion_policy=MotionPolicy(
  tangential_accel_mm_s2, rapid_feed_mm_min, junction_mode="exact_stop" or
  "tangent")` enables `machine.schedule(program)` (time estimate, feeds that
  respect the limits) and `schedule_post_feeds=True` (posts the scheduled feeds).
  Optional `per_block_s=0.0` adds caller-declared seconds to every segment ending
  at rest, including rapids. It must be finite and nonnegative.
  Exact-stop mode adds it to every motion block; tangent mode adds it only at
  stops, including the final endpoint. Checked posting reports exact-stop
  source and decoded totals separately, so lowering one source motion into
  several decoded motions can increase the decoded stop cost.
  This term models a fixed stop cost separately from tangential acceleration.
  It does not infer a controller's cost or model speed-dependent settling.
  Zero preserves the previous schedule identity.

  For a synthetic example, consider three consecutive 20 mm lines at
  1200 mm/min with 100 mm/s² tangential acceleration and no feed reserve.
  Each exact-stop line takes 1.2 s: two 0.2 s ramps cover 4 mm, and the
  remaining 16 mm takes 0.8 s. If an example controller spends another
  0.125 s at each stop, `MotionPolicy(100, 6000, feed_reserve_fraction=0,
  per_block_s=0.125)` predicts 3.975 s for the three lines instead of 3.6 s.
  With `junction_mode="tangent"`, the continuous 60 mm path takes 3.2 s plus
  one final stop, giving 3.325 s. The cost is chosen for this example and is
  not a measured controller value. The runnable synthetic case is
  `fixed_stop_cost_matches_synthetic_controller_timeline` in `tests/dynamics.rs`.
- `revision`: your machine definition's version, recorded with the run.

## Dialect

`GCodeDialect` declares what each word means; nothing is guessed:

| Field | Meaning |
| --- | --- |
| `commands` | `Command(effect, code)` pairs; change them with `dialect.with_commands(effect=code or None)` |
| `work_offsets`, `axes`, `centers` | G54.. codes; X Y Z; I J K |
| `tool_word`, `length_word`, `feed_word`, `speed_word` | T, H, F, S |
| `tool_change` | `"m6"` (T then M6) or `"direct_t"` (T changes the tool) |
| `length_activation` | `"explicit"` (G43 H) or `"tool_edge"` (per-tool edge registers) |
| `parentheses_comments` | Whether `( )` are comments (else `;`) |
| `fixed_modes` | Modes the controller always has, so they are not written |
| `radius_tolerance_mm` | Allowed start/end radius mismatch of written arcs (0 to 0.005; default LinuxCNC's 0.00127) |
| `radius_relative_tolerance` | Relative mismatch also allowed up to 100 × `radius_tolerance_mm` (0 to 0.001; default LinuxCNC's 0.001) |
| `arc_word_mismatch_mm` | Start/end radius mismatch the post may *write* (0 to `radius_tolerance_mm`; default 0: exactly consistent words only) |
| `dwell_word`, `dwell_resolution_s`, `dwell_max_s` | Dwell word, step and controller maximum dwell in seconds. `dwell_max_s` has no default (`None`): unless a dialect declares its controller's range, any dwell (G4, G82/G89/G76 P, pierce delay, edge-start delay) is refused by name |
| `cycle_dwell_unit`, `peck_reentry_mm`, `chip_break_lift_mm` | Canned-cycle dwell unit and the controller's peck return amounts |
| `tap_pitch_word` | Lead word of a rigid tapping cycle (Centroid Q), or feed |
| `tap_cycle`, `tap_cycle_left` | Canned rigid tapping, right hand (`G84`) and left hand (`G74`), declared with `with_commands`. The spindle turns in the cycle's direction beforehand (M3 for G84, M4 for G74, FANUC 0i-MB §13.1.2); the decoder refuses a cycle under the other direction. Without `tap_cycle_left` (and without `tap_synchronized` G33.1) a left-hand tap is refused |
| `compensation_word` | D register word of G41/G42 |
| `compensation_with_move` | G41/G42/G40 written in the block of the move that turns compensation on or off (FANUC, Haas), not alone |
| `compensation_amount_word` | The word of a whole compensation amount for `ThermalCut(compensation="control")`: `G41`/`G42` and this word with half the kerf, in output units at the linear resolution, on a block of their own, and `G40` on its own (WinCNC `O`: "G41 O# ... O# is the compensation amount on machines without a tool changer", Users Guide, Controller 3.1, revision 3.1.04, pp. 138-139). The post writes the part side of the planned beam path (`camlib.postprocessor.written_path`); the decoder reads the stretch from `G41`/`G42` to the move after `G40` whole and replays the controller's offset of what was written (`GCodeDecoder.replay_compensation`, `camlib.controller_offset`), each move checked against the plan. None (default): `compensation="control"` is refused. Not with `compensation_with_move` |
| `oriented_edge_deg` | Where the boring bar's edge points after the oriented spindle stop |
| `thread_lead_word` | Lathe threading (`thread_synchronized`, e.g. G33/G32): the word carrying the lead (K for LinuxCNC G33, F for G32) |
| `thread_taper_lead` | How the control reads that word on a threading move that is neither along Z nor along X (a tapered thread, `TurnThread(end_major_radius_mm=...)`, #54). `"path"`: the lead along the move itself (LinuxCNC G33: "K follows the drive line described by X- Y- Z-", LinuxCNC G-code reference, G33). `"long_axis"`: the lead along the axis the move travels farther in (FANUC G32: "F_: Lead of the long axis (always radius programming)", B-64604EN-1/01, 3.2, Fig. 3.2 (b), p. 24; "α≤45° lead is LZ, α≥45° lead is LX", Fig. 3.2 (c), p. 25). None (the default): not declared, and a tapered threading move is refused by the post and by the decoder, naming this field; straight threads post as before. Declare it from the control's manual, with the threading code: `GCodeDialect(thread_taper_lead="path").with_commands(thread_synchronized="G33")` |
| `tool_change="lathe_t"` | Lathe tool words `T<nn><oo>` (tool and offset, T0101) |
| `x_diameter` | Lathes: X words are diameters (arc I stays a radius). LinuxCNC lathes: declare `lathe_radius_mode="G8"` or `lathe_diameter_mode="G7"` to write the mode in the header |
| `css_on`, `css_limit`, `css_limit_word` | Constant surface speed (`SurfaceSpeed` events): `G96 S<m/min>` (ft/min in inch output) with M3/M4, its rpm limit either in the same block (`css_limit_word="D"`: LinuxCNC `G96 D<max> S<speed>`) or as `G50 S<max>` in the block before (`css_limit="G50"`: FANUC, Centroid); exactly one of the two. A `Spindle` after it writes the rpm mode (G97) first |
| `compensation_register` | False for lathes: G41/G42 written without a register word (the T offset holds the nose radius and tip direction) |
| `feed_per_rev` | Feed per revolution (`FeedPerRev` events): `G95 F<mm/rev>` (Centroid/FANUC lathes `G99`, with `feed_per_minute="G98"` and `cycle_return_initial=None`), back to `G94` at 0. The written F must keep the feed within `feed_tolerance_mm_min` at `max_spindle_rpm`, otherwise the post refuses and names the nearest feed the control writes (e.g. a metric feed in inch output: 0.15 mm is `F0.0059`, 0.14986 mm). A thread lead (`thread_synchronized`) is held the same way at the thread's spindle speed (#469), written at `Machine.thread_lead_decimals` where declared: a lead the word cannot hold is refused, never rounded to another thread (#493) |
| `beam_s_max`, `beam_effect` | Plasma/laser: S at full power and the spindle code that fires the beam (`spindle_cw` M3, `spindle_ccw` M4); M5 turns it off. None refuses beam tools. Under `spindle_ccw` (GRBL dynamic laser power) the beam is off while the machine stands still, so the default post refuses a dwell with the beam fired (a pierce delay) and the decoder refuses to read one; the GRBL example post writes it at constant power instead |
| `beam_mark` | How the machine marks with its beam ([`ThermalMark`](operations/marking.md#plasma-and-laser-marking-thermalmark), `BeamMark` events), declared by its owner. `None` (default): a marking program is refused. `"power"`: the beam word at the marking power (a laser; GRBL v1.1 laser mode scales the laser power with S). `"mode"`: the controller has a marking process; its codes are declared with `with_commands(mark_mode="M..", cut_mode="M..")` and written with the beam off before the program's first marking beam, before its first cutting beam, and at every change. camlib knows no such code. See [Beam marking](#beam-marking) |
| `beam_power_moving`, `beam_power_output`, `beam_power_output_max`, `beam_power_delay_s` | How the control changes the beam's power on the move, without stopping (`BeamPower` events: `ThermalCut`'s `corner_ramp` and `fly_cut`). `None` (default): refused. `"speed_word"`: S in the move's own block (GRBL 1.1 laser mode). `"analog_output"`: an output in step with the motion (LinuxCNC `M67 E- Q-`), its number, its value at full power and its longest delay. See [Beam power on the move](#beam-power-on-the-move) |
| `height_control_word` | Word after the `height_control_on`/`off` codes (e.g. `P2` for QtPlasmaC `M63 P2`/`M62 P2`) |
| `probing` | Probing back end: `None` (probing cycles are refused), `"g38"` (LinuxCNC G38.x) or `"inspection_plus"` (Renishaw Inspection Plus macros); see [Probing](#probing) |
| `probe_fast_feed_mm_min`, `probe_switching` | Inspection Plus: the installed fast feed #119 (at most `Machine.max_feed_mm_min`), and whether each cycle switches the probe on and off (`G65 P9832`/`P9833`) |

`LoweringOptions(native_arcs=..., chord_tolerance_mm=0.0025,
max_segments_per_source=..., max_total_segments=...)` bounds the curve-to-line
conversion.

## What a post writes

Each feature is written only where the machine declares it, and is decoded back.

| Feature | Output |
| --- | --- |
| Arcs and helices | G2/G3 where the controller declares them and the rounded words stay within tolerance (spiral mismatch included); otherwise checked line segments |
| Dwell | G4 with the controller's unit and resolution, never shorter |
| Drilling and boring cycles | G81/G82/G83/G73 with G98 or G99; G85/G89/G86 and G76 with G98; G80 cancellation, decoded back into moves and checked |
| Rigid tapping | G33.1 (M3 right, M4 left), or G84 / G74 with feed or lead word; SINUMERIK `CYCLE84` (native posts, signed lead) |
| Lathe threading | G33 K<lead> or G32 F<lead> (spindle-synchronized), decoded back |
| Plasma and laser bevels | [`BevelCut`](operations/bevel-cutting.md) on a turning and tilting head, for LinuxCNC (plasma and laser), Hypertherm EDGE Connect (plasma) and SINUMERIK 840D sl (laser): [Bevel heads](#bevel-heads) |
| Lathe spindle and feed modes | G96 S (with G50 S or D limit) / G97, G95 or G99 F per revolution / G94 or G98, decoded back; per-move feed bounds checked |
| Cutter compensation | G41/G42 with the tool's D register (wear), G40: on their own line (LinuxCNC, Centroid) or in the lead move's block (FANUC, Haas) |
| Oriented spindle stop | M19 (declared per machine) for fine boring |
| Probing | LinuxCNC `G38.3` (protected, with a trip check) and `G38.2` with `#5061`-`#5063` into `G10 L2`/`L10`/`L1`; or Renishaw Inspection Plus `G65 P9810`/`P9811`/`P9812`/`P9814`/`P9815` (FANUC); decoded back into moves and checked |
| Laser power per feature, corner ramps, fly cutting | `ThermalCut(features=..., corner_ramp=..., fly_cut=...)`: chosen loops at their own power and feed; feed and power falling to corners in declared steps, in proportion or on a profile of their own; grids and rows of straight-edged holes cut in straight sweeps with run-up and run-out from the declared acceleration, the beam switched on the move and the finished sweeps read back against the holes' edges. All held to the limits the `LaserHead` declares. Round holes are not fly cut |
| Edge starts (experimental) | [`ThermalCut(edge_starts=EdgeStarts(...))`](operations/sheet-cutting.md#edge-starts-experimental): WinCNC, where the machine declares them. Every other supplied post refuses `BeamStart` |
| Beam on/off, power | Plasma `M3 S1`/`M5`, laser `M4 S<power>` (GRBL laser mode) or `M3 S`, from the declared S at full power |
| Beam power on the move | Only as the control documents it (`beam_power_moving`): S in the move's own block (GRBL 1.1 laser mode) or an analog output in step with the motion (LinuxCNC `M67`/`M68`); every step and switch decoded back at its own move, a switch later than the output tolerance refused |
| Beam marking | Only as the machine declares it (`beam_mark`): the beam word at the marking power (lasers, GRBL laser mode), or the controller's declared marking and cutting process codes; QtPlasmaC: the machine's declared marking and cutting materials (`M190 P`/`M66 P3 L3 Q`). Decoded back, with the cutting process or power proven stated again before every cut |
| Torch height control | Declared on/off codes (e.g. `M63 P2`/`M62 P2`) |
| Tool changes | Table poses, preserved tip, preserved spindle position (the tip moves by the gauge-length difference), or Z home |
| Redundant codes | Omitted only where the tracked state proves them redundant |

## Probing

A probing cycle (`camlib.motion.Probe`, from the [probing
operations](operations/probing.md)) covers its moves. The
post writes the whole cycle as the dialect's probing blocks; the decoder reads
every move back from those blocks alone (only the feature description and the
attribution come from the source), then each decoded move is compared with the
plan, and the program validator checks them against the cycle's layout.

**LinuxCNC (`probing="g38"`)**, from the LinuxCNC 2.9 G-code reference
(`docs/src/gcode/g-code.adoc`, `overview.adoc`):

```
G38.3 Z5 F1000                         ; protected move: stops on a trip...
O100 IF [#5070 NE 0]                   ; ...#5070 = 1 when the probe tripped
(ABORT, camlib: protected probe move obstructed)
O100 ENDIF
G38.2 Y0 F100                          ; measure: errors if nothing is touched
#<probe1> = [#5062 + 2]                ; error against the expected tip Y (-2)
G1 Y-7 F1000                           ; back
...
G10 L2 P1 X[#5221 + #<probe2>] Y[#5222 + #<probe1>]   ; G54 += error
```

`G38.2` ends `search_mm` beyond the expected contact; `#5061`-`#5063` hold
the trip point "in the current work coordinate system", so each error is
offset-independent. A feature measured from both sides averages its two
errors (the centre). `(ABORT,)` stops the program with an error
(`interp_convert.cc`). Tool length: `G10 L10 P<H> Z[#5422 - #<probe1>]`
then `G43 H<H>` (the register then makes the current Z what it truly is);
tool radius: `G10 L1 P<entry> R[<declared radius> + [#<probe1> -
#<probe2>] / 2]`. Premises: a probe input wired to `motion.probe-input`, no
G5x rotation, and a probe (or tool setter) that is the active input when the
cycle runs.

**Renishaw Inspection Plus (`probing="inspection_plus"`)**, from the
*Inspection Plus software programming manual* H-2000-6031 and H-2000-6222
(chapters 5 and 7), for FANUC-style custom macro controls:

| Cycle | Calls |
| --- | --- |
| Protected positioning | `G65 P9810 X Y Z F` |
| Surface | `G65 P9811 X|Y|Z<surface> S<n>. Q<search>.` |
| Outside corner | Two `O9811` calls: the Y face, then the X face |
| Inside corner | `G65 P9815 X<corner> Y<corner> S Q` (no I/J: parallel to the axes) |
| Bore | `G65 P9814 D<diameter> S Q` |
| Pocket | `G65 P9812 X|Y<width> S Q` |

`S1`..`S6` correct G54..G59 ("New work offset = active work offset + error");
`Q` is the overtravel, the search beyond the expected position. The decoder
expands each call into the moves the manual describes: O9811 measures from its
start toward the surface along its axis and returns; O9814 measures +X, -X,
+Y, -Y from the centre; O9812 + and - from the centre; O9815 the Y wall, then
the X wall, and returns. The measuring move runs at 0.6 x the installed fast
feed #119 and the move back at #119 (0.6 x #119 in Z) (chapter 9,
"Feedrates"): the plan must use those feeds, or the post refuses. The gauging
touch at 30 mm/min after the back-off `#506` lies on the same line. A boss or
web (`O9814`/`O9812` with Z and R) and tool setting are refused: their macro
moves are not taken from a source here; post them with `probing="g38"`.
Premises: the macros installed (some controls embed them behind an M code),
the probe calibrated with `O9801`-`O9804`, and the macros restoring the modal
state they change.

## Beam power on the move

`BeamPower(power_percent)` changes the beam's power from the start of the next
move on, without stopping: the steps of `ThermalCut`'s `corner_ramp`, and the
switching of its `fly_cut` (0 is dark; from the beam off it arms the beam dark
for a sweep's run-up). A post writes it only as its controller documents it, so
the dialect declares the way or the post refuses.

```python
# GRBL 1.1 laser mode: examples/grbl_post.py declares it for every laser.
#   M4 S0 / G1 X5 F6000 / G1 X11 F6000 S800 / G1 X17 F6000 S0 ... M5
GCodeDialect(beam_s_max=1000, beam_power_moving="speed_word").with_commands(exact_stop="G61")
# LinuxCNC 2.9: the laser's power on motion.analog-out-00, 0 to 10 at full power.
#   M68 E0 Q0 / M3 S100 / G1 X5 F600 / M67 E0 Q8 / G1 X11 F600 / M67 E0 Q0 / G1 X17 F600 ... M5
GCodeDialect.linuxcnc(beam_s_max=100, beam_power_moving="analog_output", beam_power_output=0,
                      beam_power_output_max=10, beam_power_delay_s=0.001)
```

| Declared | Source | Written and read |
| --- | --- | --- |
| `"speed_word"` | "Grbl will move continuously through consecutive motion commands when programmed with a new S spindle speed (laser power). The spindle PWM pin will be updated instantaneously through each motion without stopping"; `S0` turns the laser off "for the duration of that motion and future motions until set greater than zero" (Grbl v1.1 Laser Mode, gnea/grbl `doc/markdown/laser_mode.md`, *Laser Mode Operation*) | S in the block of the move, only where it changes. Never alone: gcode.c (step 4) empties the planner for an S without a move, so the machine would stop; the decoder refuses such a block |
| `"analog_output"` | `M67`: "The actual change of the specified outputs will happen at the beginning of the next motion command"; `M68` acts at once and "will break blending" (LinuxCNC 2.9 M-code reference). The S word cannot do it: the task waits for the motion before it (emctaskmain.cc `emcTaskCheckPreconditions`) | `M67 E Q` before the move; `M68 E Q` and `M3 S<beam_s_max>` to fire at rest. The power is the output's and S only enables the beam, so `M5` must switch the laser off in the machine's HAL |

Premises and limits:

- The path mode must carry on through points on one line. LinuxCNC's `G61`
  does ("If two sequential moves are exactly co-linear movement will not
  stop"), its `G61.1` stops at every block (G-code reference), so a machine that
  declares `beam_power_moving` with `G61.1` is refused; `GCodeDialect.linuxcnc`
  writes `G61` with `"analog_output"`. GRBL's junction speed on a straight line
  has no limit (planner.c). The dark stretches of a sweep are `G1` moves at the
  sweep's feed on both: a `G0` has another speed, and LinuxCNC does not blend
  one with a feed move (tp.c `handleModeChange`).
- `beam_power_delay_s` is the longest time between the start of a move and its
  power. LinuxCNC sets it in the servo cycle in which the move takes over (tp.c
  `tpHandleSplitCycle`): one `SERVO_PERIOD` (1 ms by default). A beam switched on
  or off is then that time times the feed away from its point, and the posted
  program is refused where that is more than `Machine.tolerance_mm`, with the
  feed that fits: 600 mm/min at 0.01 mm and 1 ms. A power changed between two
  values that both burn is a step of a ramp and has no such edge. GRBL prepares
  each block's power from its first step and documents no delay.
- GRBL: `$32=1`, `$30` equal to `beam_s_max` and `$31=0` (a higher `$31` raises
  every lower S to it).
- The decoded power is held to the planned one within 0.5 % of full power, or a
  twentieth of a power under 10 %; dark must read as dark. A change that is not
  written in its own move's block, or not followed by a fed move, is refused.
- `schedule_post_feeds` is refused with it: it would change the feed the power
  was planned with.

## Beam marking

A `ThermalMark` fires the beam with `BeamMark(power_percent)` and feeds
`mark` moves under it. How a controller marks is not something camlib knows:
the machine declares it, and without a declaration the post refuses.

```python
# A laser: marking is the beam word at the marking power.
laser = GCodeDialect(beam_s_max=1000, beam_mark="power")           # M3 S120 ... M5
# A controller with a marking process: its own codes, declared.
plasma = GCodeDialect(beam_s_max=1, beam_mark="mode").with_commands(mark_mode="M..", cut_mode="M..")
```

| Declared | Written | Decoded |
| --- | --- | --- |
| `"mode"` | `mark_mode`, then the beam word; `cut_mode` before the next cutting beam (and before the program's first cut: the controller may have been left in its marking process) | The decoder tracks the process from `mark_mode`/`cut_mode` alone (only with the beam off). A beam word under the marking process decodes as a marking beam, under the cutting process as a cutting beam, and before any selection is refused |
| `"power"` | The beam word with S at the marking power; every cut's beam word states the cutting power again | The power word is decoded and compared (within 0.5 %). No word tells a marking beam from a cutting one, so its role is the source event's, as a fed move's kind is |

The decoded program then goes through the same typed checks as the plan: a
`mark` move needs the marking beam, a cutting move the cutting beam, fired
again after the marks. So a post that leaves the marking process selected
for a cut, selects the wrong process, or writes the wrong power is refused
(`python/tests/test_thermal_mark.py` posts with such broken posts). The
decoded program is also replayed on the stock, which refuses a mark over cut
sheet.

A marking current, gas or consumable is the controller's (its process or
material table); the program only selects the process. Controllers whose
marking needs more than one code per selection get their own post:
[QtPlasmaC](qtplasmac-post.md) selects the machine's declared marking and
cutting materials.

## Arcs that cannot be written exactly

On a 3-decimal grid some arcs cannot be written with exactly equal start and
end radius. camlib never emits a slightly inconsistent circle. Choose
explicitly how to post with `lowering=`:

| Option | Result |
| --- | --- |
| *(none)* | Error naming the arc, if such an arc occurs |
| `LoweringOptions(native_arcs=True)` | Exact arcs/helices as G2/G3, in the fewest and longest pieces within `max_sweep_rad` that have exact words; the rest as checked line segments within `chord_tolerance_mm` (0.0025). Counts and reasons in `status()["posting"]["arc_output"]` |
| `LoweringOptions()` | Every curve as checked line segments |
| `Machine(decimals=4)` | More precision, if the controller accepts it |

For a turning setup, `Job.post` / `PostedRun` supplies the setup's
`tolerance_mm` to the post as `setup_tolerance_mm` (also available on
`PostEngine`, `stream_program`, `post_events`, `post_program`, and in Rust on
`Engine::begin_with_setup_tolerance` and `camlib::gcode::ProgramInput`). Arc word selection and
chord lowering are bounded by `min(machine.tolerance_mm, setup_tolerance_mm)`
(with `chord_tolerance_mm` capped to at most half that bound after validating
against `machine.tolerance_mm / 2`). The post decodes the written coordinates
and checks the entire arc or each lowered segment against that same bound.
If the controller grid cannot represent the path within tolerance, posting
refuses the program. Other moves retain the machine's output tolerance. An arc that
cannot be written within that bound is refused at posting (naming the arc and
the setup's tolerance), or lowered to checked segments when
`LoweringOptions(native_arcs=True)` is used. When
`machine.tolerance_mm <= setup_tolerance_mm` (or `setup_tolerance_mm` is unset),
output is byte-identical.

Rounded arc words rarely put the end exactly on the start circle. Controllers
accept a small start/end radius mismatch and cut a spiral between the two radii:

| Controller | Documented acceptance |
| --- | --- |
| LinuxCNC | Mismatch ≤ T, or ≤ 0.1 % of the radius while ≤ 100 T, with T = `CENTER_ARC_RADIUS_TOLERANCE_MM` (documented default 0.00127 mm; INI minimum 0.001) (`interp_arc.cc` `arc_data_ijk`) |
| FANUC 0i | Parameter 3410 (machine-specific) |
| Centroid CNC12 | Not documented, so the example post uses `radius_tolerance_mm=0` |

A representable arc end can differ from the planned end by part of a word.
With `native_arcs=True`, an arc's exactly consistent words can move its end
further along the word grid, within `tolerance_mm` of the arc. A curve lowered
to lines right after it starts from that decoded end, and its first chord is
charged with the offset as well as its own sagitta. Where the uniform first
chord would exceed `tolerance_mm` that way, the lowering starts with a shorter
lead chord, of half the sagitta the offset leaves room for, and continues with
the uniform chords (#445). Every chord, the lead included, is still certified
independently against the planned curve within `tolerance_mm`; an offset that
leaves no room is refused.
A full circle (an adaptive orbit, a closed helix turn) always closes exactly:
written as one block, its end word repeats the controller's actual start, so
start and end radius are identical and only the I/J rounding remains (checked
against the planned circle like any arc). On a machine whose `max_sweep_rad` is
below a full turn (for example 180° on LNC or Carvera), `native_arcs=True`
splits the curve into native blocks within `max_sweep_rad`, locking the closing piece's in-plane end to
the controller's actual start; each piece is decoded and certified against its
own source interval. An arc, helix or full circle without exact words as one
block is cut where it has them: the fewest pieces first, each the longest
stretch with exact words from where the controller then is, and the piece
before shortened when the last one has none (#888, #890). Only when no cut into
up to three pieces more than the sweep limit needs is found, within a fixed
number of searches, does the whole curve become checked line segments
(`lines_precision`). When a full circle becomes
line segments instead, the last segment ends on that same start. A straight vertical move that follows (a retract out of the cut, a plunge) keeps
the controller's current XY when that is within half the posting tolerance, so
it never adds a sideways step while leaving or entering a surface; the decoded
block is still checked against its source motion.

`GCodeDialect.radius_tolerance_mm` and `radius_relative_tolerance` set the
mismatch the post may write, with LinuxCNC's rule: at most
`radius_tolerance_mm`, or at most `radius_relative_tolerance` of the radius
while at most 100 × `radius_tolerance_mm`. The defaults are LinuxCNC's
documented ones (0.00127 mm and 0.1 %), so a stock LinuxCNC accepts every
block; declare your INI's `CENTER_ARC_RADIUS_TOLERANCE_MM` if it differs (at
most 0.005 here). `radius_tolerance_mm=0` demands exactly consistent words, as
the controller posts above without a documented tolerance use.

What the controller accepts and what the post writes are declared apart. By
default the post writes only exactly consistent words (start and end radius
equal on the word grid), whatever the controller would accept; an arc that
has none within the posting tolerance at the output's decimals is posted as
checked lines (`native_arcs=True`) or refused. Shallow arcs of a large radius
at four decimals of an inch are the usual case. A dialect that declares
`arc_word_mismatch_mm` (at most `radius_tolerance_mm`) lets the post write
words that differ in radius by up to that much, for arcs of at most half a
turn, so those arcs stay arcs. Such a block is certified with the mismatch
added to its deviation bound: how the controller blends the two radii is not
assumed, only that its path lies between the circle through the start and the
circle through the end about the written centre. The posted program's stock
and machine checks then replay the block as one exact circle, through the
written start and end with its centre moved along the chord onto its
bisector, which lies in that same band.

The radii are decided on the words themselves, so every platform writes the
same program (issue #169). When the start, end and centre offsets are all
words (up to 9 decimals, or half of one for X written as a diameter), the
squared radii are compared as exact integers on the word grid: words with
equal radii have a mismatch of exactly 0, with no epsilon. A start that no
word wrote (a declared tool-change position, for example) is a binary64 value,
and the radii are computed from it with correctly rounded arithmetic only,
never the platform's `hypot`. The post and the decoders use the same rule,
each with its own implementation (the word chooser, the Rust decoders and
the Python decoder), and a test checks that they agree bit for bit.

The certified
deviation of a posted arc
includes the spiral: the start/end radius difference of the written words is
added to the bound before it is compared with the posting tolerance.

## Axis words a straight move leaves out

A straight move (G0/G1) leaves out the word of an axis it does not move
while that axis is still where the controller placed it itself (#367):

- At the program start every axis is where the controller placed it (the
  machine's start pose).
- A tool change whose declared mode moves axes to a machine position places
  them again, from its change block (`M6`, or the `T` word with
  `tool_change="direct_t"`/`"lathe_t"`): Z with
  `tool_change_position_mode="z_home"`, every axis with `"table"`.
  `"preserve_tip"` and `"preserve_spindle"` place none. A lathe's
  `"preserve_carriage"` moves no axis but puts every axis under the new
  tool's offset, at a work position no block has commanded: every axis
  counts as placed after its `T` word.
- An axis leaves that state with the first block that writes its word: a
  move that changes it, an arc or helix (they always name their plane's
  axes), a canned cycle, a tapping or threading block, or a block a
  controller post writes itself (a FANUC `G1 G43 H.. Z..`, a Carvera
  `G53 G0 Z-3`). A probing cycle leaves every axis written, since its macros
  move axes their blocks need not name.
- A block that only sets an offset or a mode, naming axis letters as its
  parameters (`G52 X0 Y0 Z0`, Haas `G100 X0 Y0 Z0`), writes no axis word:
  the decoder reads it as moving no axis (`GCodeDecoder.hold_axes`), and
  the post and the machine check both leave the axes it names placed. A
  block no decoder classifies so counts every axis it names.

An axis word commands the axis to that work coordinate through the
controller's *actual* work offset, even at the value it already has. Where
the controller placed the axis itself, the program's nominal offset and the
real one differ by the calibration interval, so the word would move the axis
by that error; at a travel limit, past it. A mill homed at X 0 and Y 0 (its
travel minimums) facing from its home pose writes

```
G0 Z10
G0 X-24 Y-17.6 Z10
```

and not `G0 X-250 Y-200 Z10` first, which LinuxCNC refuses as beyond the soft
limit when the real offset is 0.02 mm the other way. The word is left out
only when the value the block would write equals the controller's current
position exactly (the vertical-move rule above keeps the current XY, so a
move vertical in the plan qualifies), and never in a block that turns cutter
compensation on or off. A move that would keep no axis word at all (it moves
nothing) is written whole, since a bare `G0` is no motion block. Every decoder reads an absent word as the axis's
current position, and the machine check holds an axis no block has written
exactly at its declared position ([machine coverage](machine.md)), so the
first moves from a pose on a travel limit are checked inside it. Only the
blocks before each axis is first written change; the toolpaths do not.

A cut is made on the part, and the part is where the *actual* work offset has
it. Before a move that cuts, an axis that still stands where the controller
placed it, and that the cut does not move, therefore goes to its work position
in a block of its own. A hole right below the start pose is written

```
G0 Z5
G1 X0 Y0 F100
G1 X0 Y0 Z-5 F100
```

and not `G0 Z5`, `G1 Z-5`, which drills wherever the spindle stands. With the
offset as declared the block moves nothing. An axis at a position its words
cannot write is named in the cut's own block instead. `G41`/`G42` on a block of
its own is joined by the control with the block after it, so the axes are named
before it (`G0 X0 Y0 Z2`, `G41 D1`, then the lead-in).

A plasma or laser head is sent to its X and Y before the beam fires
(`G0 X0 Y0`); from then on its height is the controller's and gets no word. In
a program with a beam tool the start, or a tool table's position, is therefore
read as its X and Y words say it, within half a step of the output (57 mm in
inches is `X2.2441`, 57.00014 mm): the block names the place and moves nothing
(`GCodeDecoder.stand_on_words`; a control with its own arithmetic overrides
`word_place`, as the GRBL reference does).

These blocks stand outside the planned moves, and the decoders read them only
where they name the position the machine is at: one that moves is refused.

### Before the tool first comes down

A program is run again for the next part, and finds the axes where the last
run left them. An X or Y that no block has named by the time the tool first
comes down is then wherever that part ended, over a clamp perhaps, and a rapid
straight down from the declared start would go in there. So before the first
move that goes below the height the tool has stood at, a post names X and Y in
a traverse block at that height (a rapid, or the traverse feed where the
machine's rapids run no straight line):

```
G0 X5 Y0
G0 X5 Y0 Z3
G1 X5 Y0 Z-4 F300
```

On the first run the block moves nothing. On the next it goes level from where
the last run ended to there, at the height the last run ended at (a tool change
that lifts Z first aside), and on a control whose rapids run each axis at its own
rate anywhere in the rectangle between the two. That way is no move of the plan,
and where the last run ended may be below the next blank: it is
[followed and checked](#run-again-for-the-next-part) as the program is released.

A program that goes over the work
first (`G0 X40 Y30`, then `Z3`) names both on the way and is written as it
always was, and so is one that begins with machine positions (`G53`). It holds
after a tool change to a table position too: some controls skip the change, and
its move, when the tool is already in the spindle (a Carvera does, see
[its notes](carvera-post.md)).

The word commands the axis through the actual work offset, for the reason
above, so whether it may be written is decided from what the machine declares.
`Machine.crash_model` states the travel of each axis and the error of the work
offset (`work_error_min_mm`, `work_error_max_mm`). Where the axis stays inside
its travel wherever that error puts it, the word is written. Where it might
not, as on a mill that starts at home, or where no crash model is declared, it
is left out, axis by axis. The program then rests on the machine standing at
that X and Y each time it is run, and says so in
`PostedProgram.premises` (`PostEngine.premises`, `premises` in the Rust post's
report, and `report["premises"]` of a program with rotary axes). Declare the
crash model, or start the setup somewhere that is not straight above its first
cut, and the premise is gone.

The decoded program is held to the same rule: where a word would have been
safe, a program whose tool first comes down over an X or Y no earlier block has
named is refused. A start that no word says (10 mm in inches is `X0.3937`,
9.99998 mm) is read where its words put it, within half a step of the output
(`GCodeDecoder.stand_where_named`). The machine check has it where the machine
is declared to stand until a block names it, and follows the half step the block
then moves it. The pose a tool table gives the program's first tool
(`ToolSetting.position_after_mm`) is read the same way, wherever the setup starts:
the replay's moves set out from where the words have it, and every later change to
that tool leaves it at the pose itself.

A lathe has no such choice to make: after its first tool is in place X and Z go
to the start by their words, always. Run again, the change finds the turret
where the last tool was put away, with that tool's tip at the start position,
and the first tool's is off it by the difference of the two offsets. Both axes
go in one rapid, and whatever their rates the tip stays in the rectangle between
where the change left it and the start: the first tool is checked over it, against
the new bar, before any program is written
([Lathe tool changes](operations/turning-tool-changes.md#the-first-tool-on-the-next-part)). The
decoder refuses any other block there.

```
T0101
G0 X60 Z20
```

A table with a beam has its own rule (above): the head is sent to X and Y before
the beam fires. So have the bevel heads: under LinuxCNC and SINUMERIK 840D sl the
head goes to its index position in machine coordinates, or is told X, Y and Z in
full as the tool centre point mode starts; an EDGE Connect program is incremental:
where the torch stands is where it cuts, and the report's premises say so.

The default post (`GCodePost.on_motion`, and every controller post in
`examples/` built on it), the native default formatter and the Rust posts
(default, Haas NGC, Carvera) apply the rule alike. The state is
`self._placed` (one flag per work axis), kept by `PostProcessor.write_block` from
the blocks each hook writes; a post that writes its own straight-move blocks
can read it.

## Writing your own post

Subclass `GCodePost` and override the hooks you need. Each hook writes lines
with `self.emit(...)` and `self.comment(...)`:

```python
from camlib.post import GCodePost

class MyShopPost(GCodePost):
    version = "my-shop-1"

    def on_tool_change(self, event):
        self.comment(f"Tool {event.number}")
        super().on_tool_change(event)
```

Hooks: `on_begin(program)`, `on_work_offset`, `on_tool_change`,
`on_spindle`, `on_coolant`, `on_stop`, `on_dwell`, `on_motion(motion)`,
`on_cycle`, `on_cutter_compensation`, `on_spindle_orient`, `on_beam`,
`on_beam_mark`, `on_beam_power`, `on_height_control`, `on_surface_speed`, `on_feed_per_rev`, `on_finish()`. The default `on_dwell` writes the dialect's `dwell` code (G4)
with the time in seconds in `dwell_word` (P), rounded up to
`dwell_resolution_s` and checked against `dwell_max_s`. `dwell_max_s` has no
default (`None`): when unset, `on_dwell` and canned-cycle dwells refuse by
name (`<op>: dwell <seconds> s cannot be written: the dialect declares no dwell
range (GCodeDialect.dwell_max_s); declare the controller's longest dwell, from
its manual, as GCodeDialect.dwell_max_s (camlib assumes none for any
controller)`), and when set, a dwell outside
`dwell_resolution_s..dwell_max_s` is refused naming the value, range and
`GCodeDialect.dwell_max_s`.

When an operation asks for something the dialect does not write (cutter
compensation in the control, a standalone dwell, a spindle direction, a
tapping or left-hand tapping cycle), posting refuses with the operation, what
it asked for, that this controller's post does not write it and what to
change (#582), for example `boss_contour: the operation asks for cutter
compensation in the control (compensation="wear": G41/G42, the wear in a D
register), and this controller's post (Haas) writes no cutter compensation
(G41/G42): declare cutter_compensation=True on the Haas machine
(define_machine), with D registers that hold only the wear; or plan the
operation with compensation="computer" (camlib offsets the path by the tool
radius itself)`. A post names its own machine options in the class attribute
`machine_options` (keys `cutter_compensation`, `tapping`, `left_tapping`,
`dwell`; the Haas, FANUC, Centroid and LNC examples fill in theirs). A program
whose tools the machine's tool table does not hold is refused naming each such
tool and the table's; on a machine that changes no tools (`tool_changes=False`,
GRBL) with several tools, it says to post one tool per program, a setup for
each tool.

Plane selection is modal (G17/G18/G19, modal group 2 in the LinuxCNC G-code
reference; FANUC, Haas and Centroid read it the same way), so the program
selects a plane once, in its header, and again only where an arc or a canned
cycle needs another one: a lathe program has one `G18`, and a mill program
with XY arcs only has one `G17`. A post that writes arcs itself calls
`self.select_plane("xy" | "xz" | "yz")` before the arc block; it writes the
dialect's code only when another plane is active (a block that is a plane
code alone, written by any hook, sets the active plane). The decoder keeps
its own plane from the blocks it reads and decodes every arc in it, so a
plane code that was needed and is missing gives an arc that differs from the
plan, and the program is refused.

Arc words come from `circular_values(curve)`: with the standard `number` and
`word` it searches the representable end and centre words for ones whose
start and end radius agree within the dialect's radius tolerance. A post
that overrides `word` or `number` gets the arc's plain rounded values
instead (its own formatter is in control), which at `radius_tolerance_mm=0`
its decoder will usually refuse. If the override keeps every word's value
(it only appends a decimal point, as the FANUC lathe post does), also
override `circular_values` to return `self.exact_circular_values(curve)`.
A curve written as several arcs asks it once per arc, from
`self.position_mm`, the controller's position; on the last arc of a full turn
`self.close_to_mm` is the turn's own start, where that arc must end in the
plane (`None` otherwise). A post that does its own search ends it there; a
post that returns plain rounded values gets checked lines for a full turn its
control cannot take in one block.

Canned drilling cycles (`Drilling(canned_cycle=True)`) are written by
`on_cycle`: `G98` once, then `G81`/`G82`/`G83`/`G73 X Y Z R [Q] [P] F` per
hole and `G80` before the next other block. The dialect declares the codes
(`drill_cycle`, `drill_dwell_cycle`, `peck_cycle`, `chip_break_cycle`,
`cycle_return_initial`), the G82 dwell unit (`cycle_dwell_unit`, `"s"` or
`"ms"`) and the controller's fixed return amounts (`peck_reentry_mm`,
`chip_break_lift_mm`; LinuxCNC 0.254 mm). Cycles drill along Z, so on a
machine that declares G17 the post selects `G17` before a cycle block (drilling,
boring, fine boring or G84/G74 tapping) when an arc left G18 or G19 active, and
the decoder refuses a cycle block outside G17: in G18 LinuxCNC drills along Y
("performed with respect to the currently-selected plane", #183). A cycle block and the hole's moves
it covers are checked in one batch, with or without `lowering=`; a cycle
covering more than 63 events is refused (post that hole with
`canned_cycle=False`). Boring cycles (`Reaming(canned_cycle=True)`)
use `bore_cycle` (G85), `bore_dwell_cycle` (G89) and `bore_stop_cycle` (G86,
whose spindle stop and restart are part of the block); they start at the R
plane so every controller runs them alike. Fine boring needs the machine's
oriented spindle stop: declare `oriented_edge_deg` (where the bar's edge points
after it, work XY degrees) with `spindle_orient` (M19, written before explicit
shift moves) and/or `fine_bore_cycle` (G76 X Y Z R Q [P] F, whose shift
direction parameter must point opposite the edge). LinuxCNC's `G76` is a lathe
threading cycle, so the default dialect declares neither. A cycle the dialect lacks is written
as its explicit moves. The decoder expands each cycle block back into the
controller's moves, and each is checked against the planned motion it covers.
Pass it with `job.post(..., post=MyShopPost)`. See
[`examples/python_post.py`](../examples/python_post.py).

### Same-tool continuation

When posting a setup (`OperationEvents(..., reuse_active_tool=True)`, used by
`Job.post`, `Job.post_nc`, `PostedRun` and Rust `post_job`), an operation's
trailing coolant-off and spindle-stop events are held until the next operation
begins.
If the next operation continues with the **same** tool assignment (`tool`,
`number`, `length_register`), work offset, tip pose and spindle direction
(`cw` or `ccw`), the held stop and the next operation's redundant work-offset
and tool-change events are omitted so the spindle keeps running:

- **Same RPM and coolant**: no spindle or coolant block is written between the
  two operations.
- **Changed RPM (higher or lower)**: only the new spindle block (`M3 S<rpm>` or
  `M4 S<rpm>`, or `S<rpm> M03` followed by `G04 P3000` in `lnc_x7_post.py`) is
  written; the spindle is not stopped first.
- **Changed coolant**: only the coolant transition is written. Turning coolant
  off writes `M9`; switching between two active modes (flood `M8` ↔ mist `M7`)
  writes `M9` before the new mode (`GCodePost.on_coolant` and `src/gcode/post.rs`)
  so both cannot remain on together.
- **Changed RPM and coolant together**: the spindle speed block is written
  first, then the coolant transition.

**Exceptions (full stop and restart are kept):**

- a different tool, tool number or length register;
- a declared tool-change pose reset (`position_after_mm` differs from the
  current position);
- a different work offset (e.g. `G54` → `G55`);
- a spindle direction reversal (`cw` ↔ `ccw`), which always writes `M5` before
  starting the opposite direction;
- non-standard or zero-RPM starts (`spindle_rpm == 0`, constant surface speed
  `G96`, beam or probing operations);
- setup boundaries (rotary indexing and program end always stop coolant and
  spindle first).

Offline staged material checks (`MaterialCheck(..., after_operation=...)`,
which set `OperationEvents.segmented = True`) keep the trailing stop held
across segment boundaries so verification staging never stops the spindle or
alters posted G-code; the material check still runs immediately after the
named operation's last posted motion.

**Controller references and settling premise.** Updating `S` with the active
direction (`M3`/`M4`) while turning in the same direction is supported across
camlib's milling controllers, while reversing direction (`M3` ↔ `M4`) keeps an
explicit `M5` first:

| Controller | Authoritative reference | Notes |
| --- | --- | --- |
| LinuxCNC 2.9 | G-Code Reference, *S: Set Spindle Speed*, *M3, M4, M5*, *M7, M8, M9* | "It is OK to program an S word whether the spindle is turning or not"; `M7` and `M8` can be active simultaneously, so `M9` precedes switching between them. Waiting for new RPM before cutting depends on HAL (`spindle.0.at-speed`) |
| Haas NGC | Mill Operator's Manual, 96-8210 Rev N, Dec 2020, pp. 432–434 | `S` and `M03`/`M04` are modal; a new `S` updates speed while running. On geared spindles, automatic gear selection applies (`M41`/`M42` are not written) |
| FANUC 0i-MB | Operator's Manual, B-63844EN/02, Feb 2003, ch. 9 (S Function) and ch. 11 (pp. 114–116) | `S` is modal (one S code per block); M-codes are builder PMC functions. Keeping `M05` before `M03` ↔ `M04` avoids PMC reversal faults; mechanical gear-range limits are the machine's |
| SINUMERIK 808D | Milling Programming and Operating Manual, 6FC5398-4DP10-0BA7 (07/2018), *Spindle speed S, directions of rotation* | `S` and `M3`/`M4` are modal; by default axis feed waits until the new speed is reached. The manual's example emits `M5` before switching `M3` → `M4`, then updates `S` without `M5` |
| SINUMERIK 828D / 840D sl / ONE | SINUMERIK 840D sl / 828D Fundamentals (6FC5398-1BP40-3BA1, 03/2013) and SINUMERIK 828D NC programming (A5E48764001B AL, 04/2026); see [siemens828d-post.md](siemens828d-post.md) | Same modal `S` and `M3`/`M4`/`M5` language as the 808D profile |
| Centroid CNC12 | Milling Machine Operators Manual (v5.42+), ch. 13 (M-Functions) | `S` and `M3`/`M4` are modal; up-to-speed wait before cutting feed applies where encoder feedback and Parameter 149 are configured |
| LNC M8000 / M5800 (SYIL X7) | A-LNC Milling Machine Series Programming Manual V01.02.000, pp. 3, 9 | M-codes are builder PLC functions (p. 3); `examples/lnc_x7_post.py` writes `G04 P3000` (3 s dwell, p. 9) after every spindle start or speed change |
| GRBL 1.1h | `gnea/grbl` `bfb67f0`, `grbl/gcode.c` (`gc_execute_line` steps 4, 7) and `spindle_control.c` (`spindle_sync`) | In milling mode (`$32=0`), `M3`/`M4` with a new `S` drains the planner buffer (`spindle_sync`) and updates PWM output without `M5`; `M7`/`M8` are independent bits cleared by `M9`. Open-loop PWM spindles have no at-speed feedback |
| Makera Carvera | Community firmware M-code table and `Switch.cpp` | `M3 S<rpm>` updates speed without `M5` (`M4` is unwired and refused); `M7`/`M9` (compressed air) are each preceded by `M400` in the post |

Whether a physical machine pauses until the spindle reaches the new RPM (and
whether a speed change crosses a mechanical gear range) is a property of that
controller and machine configuration; camlib models the commanded speed, not
spindle inertia.

### Run again for the next part

The release of a program (`Job.post_nc`, `PostedRun.export`, the Rust
post) follows its second run from where the first one ends to where both stand at
the same place (`src/second_run.rs`). Nothing of the job is simulated again. The
way is made of what is known already:

- **Where the run ends**: the program's last move, or the setup's
  [`end_position`](#program-end-position), and what the end code moves where the
  machine declares it (`MachineModel.program_end_route_mm`). A post that sends
  the spindle to a machine Z itself after the last move (`G53 G0 Z0`) ends there.
- **Which tool is in the spindle**: the program's last one. The first change of
  the second run puts the first tool there, where the machine's tool change
  leaves it: over the declared route, at Z home, at its table position, or in
  place, higher or lower by the difference of the two gauge lengths. Where both
  are the same tool some controls skip the change and its moves, so the way is
  followed without them too. A retract the post writes itself before the change
  (`G53 G0 Z0`) is run either way.
- **What the first blocks name**, up to the first cut or until X, Y and Z are all
  named: an axis goes where its word sends it, and stays where it is without one.
- **The next blank**: the stock the program began with, not the one it left.

The first tool, its neck, shank and holder, must be clear of the blank and of the
fixtures and the part of the setup's scene, and its cutter of the avoid areas of
the program's first operation, all along that way. So must the last tool where it
stands when the new blank is put in. A finding has the kind and the route
`second_run`, the two things that meet, where, and what to change:

```
run again for the next part, em10 runs into the next blank on its way to where
the program starts: the run before ends with em10 at work X5 Y8 Z12. From X5 Y8
Z12 to X45 Y8 Z12, its cutter is in it with the tip at X25 Y8 Z12. End the
program clear of the next blank and of what holds it:
Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=...)); a gauge_z_mm above
90 is above everything declared
```

With a declared machine (`Machine.crash_model`) it is a violation where the tool
certainly passes there, and `uncertain` otherwise: rapids that run each axis at
its own rate, a change that may be skipped, a body known by its outer envelope
([more](machine.md#the-second-run)). Without one, what the end code moves and how
rapids run are not known, and rapids are taken as straight lines, as by every
other check. What is found is then part of the `unchecked_machine` report
(`PostedProgram.machine["findings"]`): it refuses nothing that
`accept={"unchecked_machine"}` releases, and it is there to read. Such a program
does not name X and Y before it goes down either (see above), so it goes down
where the last run ended and across from there: ending higher does not help it,
and the finding asks for an end over the start.

The program itself is the same whatever is found. Not followed are:

- lathes without a crash model: the planner checks the first tool on the next bar
  ([Operations](operations/turning-tool-changes.md#the-first-tool-on-the-next-part)), and with one the
  machine's other bodies are followed too ([more](machine.md#the-second-run)).
  Mill-turn jobs have [their own check](mill-turn.md#where-a-change-finds-the-new-tool);
- plasma and laser tables: the head runs above the sheet between cuts, at a
  height that is its controller's, and finds the sheet anew at every pierce;
- a program that ends at a machine position of its own (`G53`) which is not where
  its last move ended, without a crash model: only that says where it is beside
  the work;
- a machine with rotary axes without a crash model, since only that says what
  turns with them.

## Machines with rotary axes

A machine with one or two rotary axes, in the table or the head, is declared
with `Machine(kinematics=camlib.Kinematics(...))` and a dialect that says how
its control reads rotary words, `GCodeDialect(rotary_words=RotaryWords(...))`.
The example posts build both from the control's settings
(`<control>.rotary_words(...)`, `<control>.define_machine(...)`). What each
control's words mean is quoted from its manual in
[Multi-axis controllers](multi-axis-controllers.md); the mathematics is in
[Multi-axis machining](multi-axis.md). Whole jobs, and how to check a machine's
signs before it cuts, are in the [multi-axis guide](multi-axis-guide.md). What to
read off a control first is in [Rotary control settings](rotary-control-settings.md).

`post_setups` writes one program from several setups of a part:

```python
from camlib import Kinematics, RotaryJoint
from camlib.motion import WorkFrame
from camlib.post import RotarySetup
from linuxcnc_rotary_post import define_machine, post_linuxcnc, rotary_words

trunnion = Kinematics(
    (
        # Which way a positive word turns the part, and a point on the axis (machine mm).
        RotaryJoint("A", "work", (-1, 0, 0), (0, 10, -50), 3000, travel_deg=(-30, 120)),
        RotaryJoint("C", "work", (0, 0, -1), (5, 0, 0), 6000, wraps=True),
    ),
    part_to_machine=WorkFrame((15, 20, -10)),
)
words = rotary_words(decimals=3, axis_tolerance_deg=0.01, wrapped=(False, True), inverse_time_decimals=4)
machine = define_machine("My trunnion mill", tool_settings, trunnion, words, **declared)

done = post_linuxcnc(
    [
        (top, RotarySetup(start_rotary_deg=(0, 0), index_position_mm=(0, 0, 200))),
        (front, RotarySetup(index_position_mm=(0, 0, 200))),
    ],
    machine,
)
done.text    # the program
done.setups  # each setup's decoded moves, in its own coordinates, and its joint blocks
done.report  # the largest tip and axis errors, the time, the premises it relies on
```

Each `Program` keeps its own coordinates, and `Program.frame` places them in
the part with its Z along the tool. `Job.post_program` does the same for a
job's setups and runs the program, as read back, on their shared stock.

**Where the work offset is.** The stored work offset (`G54`) is the place of
the part's origin on the machine with every rotary axis at 0, its axes along
the machine's: `Kinematics.part_to_machine`. The program never changes it, and
the rotary axes' own offsets are 0. `ToolSetting.position_after_mm` is what the
control shows after the tool change, in those coordinates.

**Turning the machine.** Before the rotary axes move, the spindle goes to
`RotarySetup.index_position_mm`, machine X, Y and Z in `G53` words, Z first; a
setup that has to turn and names no such place is refused. It must be clear of
the part, the fixture and the machine for the whole turn: `Job(stock=...)`
proves that against the stock (see [Operations](operations/setups.md)). With
`rotary_deg` left out the post takes the first angles that point the tool along
the setup's Z. A control whose rapids do not run on a line turns one axis after
the other.

The brakes a program works (`RotaryJoint.clamp_codes`, the code that engages
and the one that releases, each a block of its own: `"M10"`, or `"M64 P0"` for a
digital output) are released for the turn and engaged for a setup that holds its
angles. Each is a `camlib.motion.RotaryClamp` event: the post's
`on_rotary_clamp` writes it, the decoder reads it back from the declared code,
and a program in which one is missing is refused.

`RotarySetup.index_moves` is the way from the setup before as a job planned it
and proved it clear (`Job.programs` gives it). The joints then turn in its
order, the brakes are worked where it works them, and the program read back must
have the tool at the planned places before and after each turn. Where a tool
that turned left the table elsewhere than the way begins, each joint goes to its
place from where it stands, those the way does not turn first; the tool must be
at the planned place after the last turn.

**An operation after one whose tool turned.** An operation is planned from the
setup's own angles, and one whose tool turns ends with the table wherever its cut
left it. Before the next operation of the setup the table is turned back: from
the index position, or, after a tool change at a place of the machine's own
(`tool_change_position_mode` `table` or `z_home`), where the change left the
spindle when the table only turns under the tool. The tool then comes over the
work from there. A joint without an end takes the nearest turn. Without an
index position a table that only turns under an upright tool is turned with the
spindle where it stands, and any other turn is refused.

Where the joints stand as the program starts is a premise:
`RotarySetup.start_rotary_deg`, or the crash model's `initial_rotary_deg`.
Without either the first setup needs its own index position, and the program
turns every axis to it there.

**Run again for the next part**, a program finds the rotary axes where the last
run left them. So it names every one of them before the tool first comes down,
also one that stands there already, a block that moves nothing on the first run
(`G0 A0 C0`). `RotarySetup.opening` says where:

| `opening` | The spindle stands |
| --- | --- |
| `"index"` | at the first setup's `index_position_mm` |
| `"top"` | at the top of Z (the crash model's, or `gauge_travel_mm`'s), over the index position, or where it is when there is none |
| `"tool_change"` | where the first tool change leaves it (`tool_change_position_mode` `table` or `z_home`), when the axes start at the setup's angles |
| `"none"` | the program names none it does not have to turn |

Left out it is the index position, else the top, and nothing where the machine
declares neither. The turn a second run makes there, with a new blank on the
table, is checked with a crash model ([Machine checking](machine.md)), and
`Job.post_program` takes the first of the three places where it is shown clear.
Where there is none, `report["premises"]` says which axis has to be put back
before each run. `Job.post` and `Job.post_nc` choose by the same rule, once the
program is written: they plan it again only where the first place is not clear.

Which way an axis turns back is the control's own reading of the word, and the
check goes that way:

| Control | A table that ends at C1080, and the word for C0 |
| --- | --- |
| LinuxCNC, Haas, Centroid, FANUC without roll-over, Siemens on an axis with limits | the angle on an endless scale: it unwinds three turns |
| LinuxCNC with `WRAPPED_ROTARY = 1` (`C0`), Siemens on an axis that runs round (`C=ACP(0)`) | within a turn, in the positive direction: it stands there already |
| FANUC with roll-over (ROA = 1, RAB = 0) | the shorter way: it stands there already. Half a turn away either way is checked |

**The modes** (`RotarySetup.mode`):

| Mode | What the words are | Use |
| --- | --- | --- |
| `joints` | the machine's own X, Y, Z and the rotary angles, worked out from the declared axis centres. When the part is moved on the table the program is posted again | every control |
| `plane` | the setup's own coordinates on a tilted plane the control knows (`G68.2`, `CYCLE800`, `G268`), or the work offset carried round with the table (`G254`); arcs and drilling cycles stay whole | a tilted setup |
| `tool_centre_point` | the tip on the part, with the angles; the control moves X, Y and Z to keep it there (`G43.4`, `TRAORI`, `G234`, switched kinematics) | a tool that turns while it cuts |
| `cylindrical` | the wall of a cylinder unrolled (`G7.1`, `TRACYL`, `G107`) | wrapped work on one table |
| `polar` | a face, with the turning axis as its second direction (`G12.1`, `TRANSMIT`) | milling on a lathe face |

Left out, a setup is posted in `plane` where the dialect has it (in
`tool_centre_point` when its tool turns while it cuts), else in `joints`.

**Tool length.** `G43` acts along machine Z, which is right only while the
spindle is upright. With a tilted head the plane and tool centre point modes
apply the length along the tool. A head machine without either may carry the
length in the program's own coordinates (`RotaryWords(length_in_program=True)`):
that program fits only the declared gauge lengths, and `report["premises"]`
says so.

**A tool that turns while it cuts** is lowered to straight blocks by
`native.lower_pose_motions`, by the law the control follows between two block
ends, so that tip and axis stay within `Machine.tolerance_mm` and
`RotaryWords.axis_tolerance_deg` over the whole block, and every joint within
its rate. Blocks that turn an axis are timed with `G93` where the control has
it, and otherwise by the control's own rule for `F`. Where the tip stands still
while the tool turns about it, the block is timed so that the spindle's gauge
point keeps the programmed feed.

**What is checked.** The decoder has the program's text and the declared
machine alone. It keeps the control's modes, reads each rotary word by the
control's rule (as it stands, within a turn by the sign, by the shorter way, or
by `ACP`/`ACN`), and gets the tip and the axis from `Kinematics.pose`, which
runs joints forward and never solves for them. Every block's tip, axis, travel,
axis rates and time are compared with the plan over the whole block, the
rounding of the words included. A rotary word that would wind the table a turn
too far, a cancel left out, a plane still active at `M30` and a wrong `G93` time
are each refused. As in three axes this proves the program against the declared
machine, not the declaration: axis directions, centres and settings have to be
those of the machine that runs it.

Programs with rotary words are also run in LinuxCNC's own interpreter
([below](#checked-in-linuxcncs-own-interpreter)). `schedule_post_feeds` is for
three axes; `Machine.schedule` times a program with its rotary joints.

**In Rust** the Haas NGC and Carvera posts, and the default post, write setups
held at an angle by a table in the `joints` mode from the same JSON
(`kinematics`, `rotary_setup`, `rotary_clamp_codes`, `dialect.rotary_words`).
Heads and the other modes are the Python posts'.

### Bevel heads

`examples/bevel_head_post.py` posts [`BevelCut`](operations/bevel-cutting.md#plasma-and-laser-bevel-cutting-bevelcut)
for a torch or a laser on a rotator and a tilt. What the words mean is quoted in
[Multi-axis controllers](multi-axis-controllers.md), sections 2.6, 4 and 6.

A cut is taken as a whole, from the rapids that bring the torch to it to the
end of the beam. The head turns to it with the beam off. Where an upright cut
is followed by a tilted one, the rotator turns on the way along the upright cut;
a head that would have to turn over one place with the beam on is refused, and
so is any program read back with its beam on in a rapid or while the head turns
on the spot.

A sheet no edge of which leans is posted without the tool centre point mode, its
arcs as `G2` and `G3`; with a leaning edge in the program, the arcs of its upright
cuts are short lines. A SINUMERIK's clearance control needs the transformation, so
with `height_control` its program has `TRAORI` either way.

**A plasma torch:**

| | LinuxCNC (`post_linuxcnc_bevel`) | EDGE Connect (`post_edge_connect`) |
| --- | --- | --- |
| Head | `five_axis_kins`: C about Z, B the other way than usual, as the module has it | `tilt_rotator`: C about Z, then A, through one point of the torch's line, no transformation |
| Plan with | either `head` | `head="follows"`, `Lead`s with a radius, `power_percent=100` |
| `X Y (Z)` | the nozzle, between `M428` and `M429` | the pivot point; no Z: the height is the control's |
| Rotator | the word `C` | follows the path (`M29`), aligned before each cut (`M90`) from home (`M76`) where its travel asks for it; held (`M28`) while the tilt changes |
| Pierce | `G4 P` after `M3 S1`, and with `arc_ok` a wait for the arc that aborts | `CHT`, `PHT` and `PTO` on the `M07` line, or `G59 V601`-`V603` |
| Arcs of a tilted cut | short lines | `G02`/`G03` |
| Must be declared | the kinematics words, the pivot length and its pin, W at 0, the `G64` blend | which way a positive A leans, the travel C is 0 for, the pivot's place on the beam, the process blocks, the lift after `M08`, how far the nozzle may move along its beam |

An EDGE Connect program has no offsets: it cuts the sheet from where the torch
stands when it starts, which must be over the setup's `initial_position_mm`. The
report's premises say so, for the operator's setup sheet.

EDGE Connect moves the head straight down from the pierce height to the cut
height, so a tilted beam pierced higher than it cuts comes in from the side:
`pierce_shift_mm` allows it, and that much more belongs in
`pierce_clearance_mm`. A program cannot move the height during a cut, so the pivot
stays at one height while the tilt changes. Where the beam's foot on the plate is
the pivot (the nozzle `cut_height_mm` up the beam from it) the nozzle stays that
far up the beam, as it is planned; on another head it rises or sinks, up to
`standoff_tolerance_mm`. The program's points are placed so that the beam's line
stays the planned one.

**A laser.** Two controls, each with a post and a decoder of its own:

| | LinuxCNC (`post_linuxcnc_laser_bevel`) | SINUMERIK 840D sl (`post_siemens_laser_bevel`, `examples/siemens840d_bevel_laser_post.py`) |
| --- | --- | --- |
| Head | `five_axis_kins` | any `Kinematics` with a rotator about machine Z and a tilt square to it, under `TRAORI` with the rotary axes linear |
| Beam | `M3 S1`, `M5` | `$A_OUT[n]=1`, and `STOPRE` `$A_OUT[n]=0` after the last cut has come to its end |
| Power, each pass its own | `M68 E Q` before the beam, `M67 E Q` with the move it changes at | `$A_OUTA[m]=<mV>` before the beam, `WHEN TRUE DO $A_OUTA[m]=<mV>` with the move |
| Path mode | `G64 P Q0` | `G642` with the beam on, `G60` with it off |
| Assist gas | `gas=("M64 P1", "M65 P1")` or `("M8", "M9")`, opened before the beam and waited for (`gas_flow_s`), shut after it | `gas=("$A_OUT[2]=1", "$A_OUT[2]=0")` or the builder's M codes, likewise |
| Pierce | `G4 P` with the beam on, at the power the plate is then cut at | `G4 F` |
| Height | the program's, `cut_height_mm` up the beam at every tilt. With `height_control` the head's follower works on `M62`/`M63` | the same. With `height_control` clearance control along a vertical vector, `CLC(3)`, let go and held by `CLC_GAIN` |
| Must be declared | `beam_off_when_stopped`, the outputs, the power output's value at full power and its delay (the servo period), the rest as for a torch | `beam_off_when_stopped`, the outputs, `CTOL`, `OTOL` and MD20480, the orientation machine data, `clearance`'s direction axes |

- **A stop inside a cut is the machine's to make safe.** The program fires the beam only with the head standing over
  the pierce, stops it before every rapid and every turn over one place, and says at its start that it is off, the gas
  shut and the height follower let go. No word of it acts once the operator, an alarm or an emergency stop holds it
  inside a cut. LinuxCNC stops the spindle, and so the beam, at an abort, and leaves it on in a pause and with the feed
  held; a SINUMERIK output keeps its value even at a RESET. So the machine's HAL or PLC has to stop the beam then:
  `beam_off_when_stopped=True` says that it does, and without it both posts refuse.
- Which tilt a height sensor reads the sheet at is the head's to say:
  `height_sensor_max_tilt_deg`. A plan whose `height_control` is on over a
  steeper cut is refused, and so is one on a machine that declares no sensor.
- The focus is the head's: it stays where it is from the nozzle, so along the
  beam, at every tilt. Neither control documents a word for it.
- The kerf of each pass is the head's at its angle
  (`LaserHead(leaning_kerfs={30: 0.32})`, [operations](operations/bevel-cutting.md#plasma-and-laser-bevel-cutting-bevelcut)).
- The decoder reads the beam, its power, its gas and its path mode from the
  words alone, and refuses a beam fired without its gas, a power on the way that
  does not belong to a move, a stop at a block end with the beam on, and a move
  to the next cut with the height follower still on. The power read at every
  block is held to the plan's.
- A hole's later passes over an open kerf (`slug="falls"`) are fired like any
  other: a laser needs no plate to start on.

### Writing a post for another control

`camlib.multiaxis_post.RotaryPost` and `RotaryDecoder` are mixed into a
three-axis post and its decoder (`class MyPost(RotaryPost, MyThreeAxisPost)`).
The post's hooks write words: `enter_mode` and `leave_mode` (a mode's start and
end), `on_turn`, `on_rotary_clamp`, `on_machine_move`, `on_straight`,
`on_feed_mode`, `on_law`, `tip_words`. One that writes F on other decimals than
the machine's says so in `feed_rounding`. A post that needs more of the engine
names its own (`engine_type`). The decoder's `mode_block` reads the mode words back, from the
manual and not from the post. `RotaryGCodePost` and `RotaryGCodeDecoder` are
the pair for a control with explicit positions only.

## Tool changes and the program's end

### LinuxCNC tool changes

`GCodeDialect.linuxcnc()` writes a tool change as `T<n> M6` and then
`G43 H<n>`. What the machine does at `M6` is not fixed by the G-code: it is
the machine's configuration, so camlib assumes none and you declare it in
`tool_change_position_mode`. From the LinuxCNC documentation:

- [`M6`](https://linuxcnc.org/docs/stable/html/gcode/m-code.html#mcode:m6):
  "The tool change may include axis motion", "If configured in the INI file
  some axis positions may move when a M6 is issued", and "The tool length
  offset is not changed by M6, use G43 after the M6 to change the tool length
  offset."
- [`[EMCIO]`](https://linuxcnc.org/docs/stable/html/config/ini-config.html):
  `TOOL_CHANGE_POSITION` ("the XYZ location to move to when performing a tool
  change"), `TOOL_CHANGE_QUILL_UP = 1` ("The Z axis will be moved to machine
  zero prior to the tool change") and `TOOL_CHANGE_AT_G30 = 1` move the
  machine at `M6`.
- [`G43`](https://linuxcnc.org/docs/stable/html/gcode/g-code.html#gcode:g43):
  "G43 does not cause any motion. The next time a compensated axis is moved,
  that axis's endpoint is the compensated location."

| Your machine at `M6` | `tool_change_position_mode` | Setup |
|---|---|---|
| None of the `[EMCIO]` moves is set and the tool is changed where the spindle stands (a manual change, or a changer that comes to the spindle) | `"preserve_spindle"` | `ToolChangeInPlace()` |
| `TOOL_CHANGE_QUILL_UP = 1` only: Z goes to machine zero, X and Y stay | `"z_home"` with `tool_change_home_z_mm` (the gauge line's machine Z there) | `ToolChangePosition(gauge_z_mm=...)` |
| `TOOL_CHANGE_POSITION`, `TOOL_CHANGE_AT_G30`, or a remapped `M6` that ends at a fixed pose | `"table"`: each tool's tip at that pose in `position_after_mm` | `ToolChangeTable.from_machine(machine)` |

With `"preserve_spindle"` the spindle stays and only the tool differs, so the
tip moves by the difference of the gauge lengths (`ToolSetting.gauge_length_mm`,
the lengths in the controller's tool table): changing a 75 mm tool for a
115 mm one puts the tip 40 mm lower, and `G43 H` then makes the controller's
Z agree with it without moving. camlib plans, checks and decodes the program
with that pose: an operation whose tool would arrive below its clearance
height is refused with the change named, and the new tool's first moves are
checked against stock and fixtures like any others. The mode needs the work Z axis along machine Z, and is refused
for lathe turrets and for controllers that select a cutting edge with `T`/`D`.

Because M6 moves nothing on such a machine, the program itself must take the
spindle clear before the change when the next tool is longer. State where:
`Setup(tool_change=ToolChangeInPlace(retract_gauge_z_mm=150))` plans, before
every tool change, one rapid of the old tool straight up until the spindle
gauge line is at work Z 150 (the 75 mm tool's tip at Z 75); the 115 mm tool
is then changed in with its tip at Z 35. The post writes that rapid as an
ordinary block before the change (here after an operation that stopped at
Z 12 over X20 Y8), and the decoder reads it back as one:

```
G1 X20 Y8 Z12 F600
G0 X20 Y8 Z75
M9
M5
G54
T2
M6
G43 H2
```

The retract is a planned move like any other: it is streamed with the run,
checked against stock, fixtures and the machine's travel, and compared with
the decoded program. camlib assumes no retract height: without the value the
tool is changed where the last operation stopped, as before, and a job whose
longer tool would then start below its clearance height is refused. A stated
retract only goes up (a value below where an operation leaves the spindle is
refused), and a value too low for the next tool's clearance height is refused
naming the change and the height it needs. The value is a work Z of the
spindle gauge line, so it is the same for every tool; it is not the
controller's `G53`/`G28`/`G30` and no machine-coordinate block is written.

### Program end position

A post ends a program by stopping the spindle and coolant and writing its
end code; it adds no move of its own (the Carvera post writes its
`G53 G0 Z-3` only where the plan already ends at that height, see its
notes), so the tool is left where the last operation retracted to. State where the program should end instead with
`Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=None))`: the planner
adds a Z rapid until the spindle gauge line is at that work Z and, when
`xy_mm` is given, an XY rapid, after the last operation. Every mill post
writes them as its ordinary rapids (`G0`, or `G1` at the declared traverse
feed on a machine that declares one), before the stop and the end code, and
its decoder reads them back like any other block. With the default post
(LinuxCNC dialect), a 60 mm tool and
`EndPosition(gauge_z_mm=100, xy_mm=(-10, 30))`:

```
G1 X20 Y8 Z12 F600
G0 X20 Y8 Z40
G0 X-10 Y30 Z40
M9
M5
G49
M2
```

and without an end position, byte for byte what it was:

```
G1 X20 Y8 Z12 F600
M9
M5
G49
M2
```

The positions are work coordinates of the active work offset, written as
plain `G0` blocks: no `G53`, `G28` or `G30` block is written, since where
those send a machine is its configuration. The moves are checked like any
others (stock contact, fixtures, avoid areas, the declared travel, and the
machine check on the decoded program), and an end position a check refuses
is reported on that move. Lathe posts are unchanged: a lathe program already
ends with the tool at the turret index position the setup starts from.
Plasma and laser setups take no end position.

## Posting without Python (Rust, WebAssembly)

The default post (`GCodePost` with `NativeGCodeDecoder`) also exists in Rust,
for applications without a Python runtime, such as a WebAssembly build of the
engine (issue #120). It is a port of the Python default post and decoder, not a
second design: for the same job and machine it writes the same program, byte
for byte (`python/tests/test_rust_post.py` compares them on the examples and on
jobs with canned cycles, tapping, cutter compensation, dwells, plasma words,
probing cycles on both probing back ends (LinuxCNC G38.x and Inspection Plus
macros, #147), lowering, inch output and traverse feeds). Posts you write in Python stay
Python. The default post, dialects declared as data, and the explicitly named
Haas NGC, Makera Carvera, FANUC 0i-MB and LNC M5800 / SYIL X7 (`lnc_x7`) posts run in Rust. Other controller subclasses remain Python.

The machine and its dialect cross as JSON: `Machine.to_dict()`, the same form
a posted run records as its `definition["machine"]`, with the #116
`crash_model` inside. Every field is required, except the optional settings
`to_dict()` leaves out when unset (`max_normal_accel_mm_s2`,
`max_axis_feed_mm_min`, `motion_policy`, `schedule_post_feeds`, `crash_model`, `controller`, and
`kinematics`, `rotary_setup`, `rotary_clamp_codes` of a [machine with rotary axes](#machines-with-rotary-axes)).
A JSON machine is checked with the Python rules and messages.

| Entry point | What it does |
| --- | --- |
| `camlib::post_job::run(input_json, cancel)` (Rust) | The whole `Job.post_nc` run for one setup: plans and streams its operations, posts them, decodes every block and compares it with its source event, replays the decoded program on the stock with the setup's checks, checks it against the machine model, and applies the export gate. No file, process or thread |
| `cam-post` | The same, as a command: the JSON input on stdin, the JSON report on stdout (errors on stderr, exit status 1). Separate from `cam-sim-stream` |
| `camlib.post.post_job_input(job, setup_id, machine=..., lowering=None, accept=())` | Builds that JSON input from a Python job |
| `camlib.post.post_job(input)` | Runs the Rust post in this process; returns the report |
| `camlib::gcode::post_program(input_json, cancel)` (Rust) | The counterpart of `post_events`: posts an explicit `Program`'s events with the decode-and-compare check, no stock replay and no export gate |

The input is `{"manifest": ..., "program_id": ..., "frame": ..., "machine":
..., "lowering": ..., "accept": [...], "run_id": ...}`: the setup's stream
manifest (what `cam-sim-stream` reads), the setup id and work frame, the
machine, optional `LoweringOptions` fields and the finding kinds accepted for
release (`uncertain`, `violation`, `unchecked_machine`). The report holds
`released`, `program` (the NC text, only when released), `refused` (statuses
and message), `findings` (as `PostedRun.export` lists them: stock contact,
scene and machine limits per move, material, machine model), `accepted`,
`unchecked`, `machine` (the #116 report) and `posting` (run identity,
definition, arc output). A block that does not decode to its planned event is
an error, as in Python: nothing is released.

Not supported yet in Rust, and refused with a message: lathe setups (the
turning replay), `schedule_post_feeds`, and on a machine with rotary axes a head
that swivels, a tool that turns while it cuts, every mode but `joints`, and a
control that reads its rotary words within a turn.

### Named controller posts

`Machine.to_dict()` may include a `controller` object with a required `name`.
Omitting it selects the existing default formatter/decoder and preserves its
program bytes and definition. Unknown names and unknown options are refused.
The first named pair is `"name": "haas_ngc"`: the 2020 reference in
[Haas NGC](haas-ngc-post.md), not a VF-2 machine preset or later firmware alias.
`examples/haas_ngc_post.py`'s `ReferenceMachine.to_dict()` packs its additional
fields into this object, including Setting 22/52, program number, curve policy,
rotation/scaling, tapping and compensation options. All are explicit in JSON;
there are no inferred machine values. Complete synthetic inputs are in
[`fixtures/posts/rust/haas-drill.json`](../fixtures/posts/rust/haas-drill.json)
and [`haas-program.json`](../fixtures/posts/rust/haas-program.json). The base machine and `crash_model` stay
in their existing locations. Rust validates the same reference premises.

[FANUC 0i-MB](fanuc-0imb-post.md) uses `"name": "fanuc_0i_mb"` for the
B-63844EN/02 (February 2003, offset memory A) reference subset.
`examples/fanuc_0imb_post.py`'s `ReferenceMachine.to_dict()` packs its
controller premises (units/standard startup, zero G92, OEM M codes, program
number, optional stop, peck/chip-break/fine-bore parameters, mutually exclusive
`rigid_tapping`/`rigid_tapping_m29`, and Renishaw Inspection Plus settings)
under `definition["machine"]["controller"]`. Synthetic inputs are in
[`fixtures/posts/rust/fanuc-0imb-drill.json`](../fixtures/posts/rust/fanuc-0imb-drill.json)
and [`fanuc-0imb-program.json`](../fixtures/posts/rust/fanuc-0imb-program.json).
As with Haas, calling Python posting with a declared FANUC 0i-MB machine and
omitted or mismatched post/decoder classes refuses before producing any blocks.

The named `"name": "carvera"` pair targets metric Makera Carvera milling.
Its explicit tool-length, coordinate and planned-retract premises are described
in [Carvera setup notes](carvera-post.md). Python requires `CarveraPost` with
`CarveraDecoder`; Rust dispatches the same named pair from the machine JSON.

[LNC M5800 / SYIL X7](lnc-x7-post.md) uses `"name": "lnc_x7"` for the shop
layout built on the A-LNC Milling Programming Manual V01.02.000 reference.
`examples/lnc_x7_post.py`'s `X7Machine.to_dict()` packs its controller premises
(standard startup, zero G92, OEM M codes, parameter 50048 arc radius tolerance,
optional stop, `linear_xy_rapids`, program number, peck/chip-break/fine-bore
parameters and `rigid_tapping_m29`) under `definition["machine"]["controller"]`.
Unlike the Python two-pass `post_x7` helper, Rust `post_job` and `post_program`
pre-scan the event stream once in memory and run a single checked posting pass
producing byte-identical output (`x7-shop-3` / `x7-shop-5`), verified by the
independent Rust `LncX7` decoder. Synthetic inputs are in
[`fixtures/posts/rust/lnc-x7-drill.json`](../fixtures/posts/rust/lnc-x7-drill.json)
and [`lnc-x7-program.json`](../fixtures/posts/rust/lnc-x7-program.json). As
with Haas and FANUC, Python posting with an `X7Machine` refuses an omitted or
mismatched post/decoder pair before writing any blocks.

**Compatibility:** Haas Python posting definitions now record reference-specific
fields under `definition["machine"]["controller"]`, rather than flat under
`definition["machine"]`. For example, `coordinate_system` moves to
`definition["machine"]["controller"]["coordinate_system"]`. Consumers of stored
metadata must update those paths. Base-machine fields stay at their existing
paths; Python machine attributes and the emitted Haas program are unchanged.
Calling Python posting with a declared Haas machine and omitted/default post
classes now refuses instead of emitting a default-post program. The same holds
for `examples/lnc_x7_post.py`: its `X7Machine` records `linear_xy_rapids`,
`program_number`, `oem_m_codes` and its other own fields under
`definition["machine"]["controller"]`.

The name selects controller formatter hooks and an independent actual-word
decoder guard. The Haas formatter extends the common numeric and event hooks;
the Haas decoder parses framing, resets, numeric notation and controller side
effects independently, then uses the common independent motion/cycle reader.
It imports no formatter code. Both use the existing engine, intent checker,
posted-stock replay, machine check and release gate. This extends the #142/#159
posting path, respecting decisions 4–7 and 11; it adds no parallel job or
verification path. Controller-specific program and decoder versions enter the
posting identity from the selected variant. Rust's controller enum lives in
`gcode::controller`; every controller-specific formatter and decoder hook matches
it exhaustively. Adding a variant requires explicit hook and identity choices.

Python classes and user subclasses continue to execute as Python. A declared
controller requires an explicitly matching `post` and `decoder`: both classes
must declare the same `controller_name` as `machine.controller.name`. Python
refuses a default or mismatched pair before producing a posting definition or
any blocks. For Haas use `job.post_nc(..., machine=machine,
post=HaasNGCPost, decoder=HaasNGCDecoder)`. Rust selects the matching pair directly
from the same declaration; its JSON accepts no separate post override. Machines
without a controller continue to use the existing default post. This prevents
the same declared machine from silently using the default in Python and Haas
in Rust. Custom Python subclasses remain Python; the marker declares their
controller contract and is inherited by controller-specific subclasses. Serialization does not compile or dispatch
Python code. To run the shipped Haas reference in Rust, pass its machine's
`to_dict()` through `post_job_input`/`post_job` or `cam-post`; supply explicit
`LoweringOptions()` for the convenience iterator's linear curve policy.
Changes to the reference must keep both ports byte-identical by tests. Moving
all editable Python posts into a mandatory registry would require a separate
issue arguing a change to the documented Python-post contract.

Haas supports G81/G82/G83/G73, G84/G74, G85/G89, dwell and compensation in lead
blocks under its declared settings. It does not declare G86 (#97): as in Python,
stop-boring uses explicit source moves; declaring G86 is refused. No real Haas
machine or controller execution is established by these nominal checks.

## What a passing post does and does not prove

Passing means the emitted words, decoded independently, describe the planned
motion within `tolerance_mm`, with explicit units, plane, offsets and modal
state. It does **not** prove the controller's real settings (work offsets, tool
length table, option parameters, tool-change routine) match the machine
definition. Those are inputs you supply.

### Checked in LinuxCNC's own interpreter

The decoder that checks a posted program is camlib's reading of the
controller's manual. For LinuxCNC there is a second, independent reader: the
controller's own interpreter. CI runs posted LinuxCNC programs through
`rs274`, the standalone interpreter shipped with LinuxCNC (2.9.4, Debian's
`linuxcnc-uspace`), which executes a program and prints the canonical
commands it would send to the machine, and compares those with the plan
(`python/tests/test_linuxcnc_interpreter.py`):

- every planned motion, in order, is executed by interpreter moves that stay
  on its curve and end where it ends, within the post's own deviation bound
  for that motion plus the interpreter's print resolution (0.0001 mm);
- a rapid is a traverse, anything else a feed at the planned rate;
- while it feeds, the spindle, the coolant and the tool are the plan's;
- the interpreter accepts every block and moves nowhere the plan does not.

What runs, and what is compared besides the path:

| | jobs | also compared |
|---|---|---|
| Milling (`GCodeDialect.linuxcnc()`) | facing and pockets, arcs, two tools with a tool change, drilling as G81/G83/G73 cycles and as explicit moves, a contour with G41 wear compensation, G33.1 rigid tapping | spindle speed and direction, coolant, tool |
| Turning (G7 or G8) | facing, roughing, finishing with arcs, grooving and parting off, drilling on the axis, boring, threading outside and inside | X as a diameter or a radius; constant surface speed and its rpm limit (`G96 D S`); feed per revolution (`G95`); each threading pass synchronised (`G33`) with the planned lead |
| Rotary axes (`linuxcnc_rotary_post.py`) | a bar cut on four faces of a table, setups at compound angles on a trunnion, blocks that turn an axis with X Y Z still and moving, a tool centre point pass | where every axis of the machine goes, block by block: the interpreter has the tool's length in its table and the part's place in `G54`, so a `G53` position, a length offset and a work offset are its own to apply; rotary words within a turn (`WRAPPED_ROTARY`) and on an endless scale; the time `G93` gives; the brakes' outputs |
| Plasma (QtPlasmaC post) | a plate with holes and a washer at a fixed height and with programmed heights; marking part numbers, then cutting | the torch on for every cut and lead and off for every rapid (`M3 $0 S1`, `M5 $0`); torch height control on and off where planned (`M63 P2`, `M62 P2`); feed hold (`M52 P1`) |

Each group also has tests that change one word of a program (a coordinate
by 0.01 mm, a surface speed, its limit, a feed, a thread's lead, a torch-off
removed, height control switched the wrong way) and require the comparison to
report it.

Limits, so this is not read as more than it is:

- It is the interpreter, not a machine: it says nothing about a real
  machine's limits, tool table, offsets, kinematics or tool-change routine,
  and for plasma nothing about QtPlasmaC's own components (probing,
  piercing, arc-OK, the height controller itself). No post has been proven on a
  real machine ([#20](https://github.com/stevecad/camlib/issues/20)).
- The interpreter is started at the position the `Machine` declares the
  tool is at when the program begins (a canned cycle takes its initial plane
  from there), with a tool table of zero offsets.
- It runs no kinematics module: it does not know the words that switch the tool
  centre point on (`M428`, `M429`: the configuration's own remaps) and stops at
  them. That pass is run without them, which shows that the interpreter reads
  the tip's place and the angles as they were planned and how long each block
  takes, and nothing of what the module then does.
- A rigid tap's lead (the `K` of `G33.1`) is not in the interpreter's
  output; camlib's decoder checks it.
- QtPlasmaC changes material with `M190`, a script of its configuration and
  not a code of the interpreter: the standalone interpreter stops at it
  (`Unknown m code used: M190`, which a test records). A marking program is
  therefore run without its `M190` blocks. Which material is selected, and
  that the cutting material is restored before the cuts, is checked by
  camlib's decoder only.

The post lifecycle follows FreeCAD CAM's
[postprocessor](https://github.com/FreeCAD/FreeCAD/blob/920d14763241267340e755f3d3b6ece8ef60fa43/src/Mod/CAM/Path/Post/Processor.py)
concepts.
