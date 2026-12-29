# Mill-turn: live tools and a C axis on a lathe

A mill-turn job turns a part and mills it in one chucking: the main spindle
turns the work, or stands as a rotary axis (C) while a driven tool on the
turret cuts. `camlib.millturn.MillTurnJob` runs turning and milling in any
order on one stock. The engine's part is `src/turning/mill.rs`; the
mathematics is [Multi-axis machining](multi-axis.md), 9.1.

```python
import camlib
from camlib.millturn import (
    CAxis, CentrelinePasses, CrashModel, Face, LatheAxes, LiveTool, Mill, MillTurnJob, Radial, bolt_circle,
)

axes = LatheAxes(
    c=CAxis(positive_about_z=True, max_rate_deg_min=36000, clamped=True),
    x_travel_mm=(-30, 150), z_travel_mm=(-300, 200),   # the tool's tip, X a radius
    rapid_mm_min=(10000, 10000, 20000), independent_rapids=False, max_feed_mm_min=5000,
)
job = MillTurnJob(
    id="shaft", stock=stock, turning=turning_setup, tools=(turning_tool,),
    live_tools=(LiveTool(drill, 5, 5, "radial"), LiveTool(mill, 6, 6, "radial"), LiveTool(small, 7, 7, "axial")),
    operations=(
        facing, roughing,                               # camlib.TurnFace(...), camlib.TurnRough(...)
        Mill(camlib.Drilling("cross-hole", "drill", ((0, -10),), depth_z_mm=-12, clearance_z_mm=25, **drilling),
             Radial((90,))),
        CentrelinePasses(id="keyway", tool="mill", angles_deg=(0,), **keyway),
        Mill(camlib.Drilling("bolts", "small", bolt_circle(6, 24), **bolts), Face()),
        finishing,                                      # camlib.TurnFinish(...)
    ),
    initial_position_mm=(80, 50), axes=axes, cell_size_mm=0.25, tolerance_mm=0.005,
    tool_change_position_mm=(120, 80),
    crash_model=CrashModel(lathe, turret),   # the machine itself, with every tool's offset
)
plan = job.plan()                  # every move checked and cut from the stock
program = plan.post(machine)       # written, read back and run again
program.export("shaft.nc")
run = job.record(revision="1")     # the same run, streamed for an application
```

## Coordinates and angles

The part's coordinates are the lathe's with C at zero: Z along the spindle, X
toward the turret, the spindle's centre line at x = y = 0. X is a radius in
every value camlib takes or returns; a diameter is a word of the post.

`CAxis.positive_about_z` says which way a positive C turns the work. Builders
differ, so it has no default. With `True` a feature at angle 90 on the part
comes under the tool at C -90.

## Where an operation runs

`Mill(operation, place)` runs one of camlib's milling operations at a place. Take the
places from `camlib.millturn`: `camlib.Radial` is a surface finishing operation.

| Place | The operation's x, y, z | Notes |
|---|---|---|
| `Face(angles_deg, path)` | the part's x, y, z, turned by the angle | an axial live tool. `path="joints"`: C and X together. `"indexed"`: C held, X and Y (needs Y). `"polar"`: the control's own mode |
| `Radial(angles_deg, z_mm)` | round the part, along the spindle, the radius | a radial live tool, C held and clamped. Off the centre line (x not 0) it needs Y |
| `Round(path)` | as `Radial` at angle 0 | the operations that turn the tool's axis themselves (wrapped work, rotary roughing and finishing), with `SpindleAxis()` as their axis. C turns while the tool cuts; `"cylindrical"` runs it in the control's own mode |

Heights are the operation's own, so on the diameter `clearance_z_mm` and
`depth_z_mm` are radii, and on the face they are Z. An operation is planned
against the stock as it stands then, seen along its tool; `Radial(z_mm=...)`
limits that to a length of the part, so that a wider diameter elsewhere does
not count as stock above the work.

- **Cross holes, tapped cross holes**: `Drilling`, `Tapping` at `Radial`, the
  centre at (0, z).
- **Face holes, bolt circles**: the same at `Face`; `bolt_circle` gives the
  centres. C and X bring each hole under the tool and the spindle is clamped
  while it is drilled.
- **Flats and polygons**: `flat` and `polygon` (a `Pocket` at each side, which
  needs Y), or `CentrelinePasses` where the flat is narrower than its cutter.
- **Keyways**: `CentrelinePasses` with a cutter as wide as the keyway; a
  `Pocket` or `TrochoidalSlot` at `Radial` with Y otherwise.
- **Tapped holes on the face**: `Tapping` at `Face`, both hands, as on the
  diameter.
- **Fine bored holes**: `Reaming(fine_bore=FineBore(shift_mm, edge_angle_deg))`
  with a `BoringBar`. The live spindle stops at an angle, the bar shifts off
  the wall and comes out by rapid. `edge_angle_deg` is where the bar's edge
  points then, in the operation's plane as the tool stands: on the diameter 90
  is along the spindle, on the face 0 is along the lathe's X. Without a Y axis
  only those two (and their opposites) leave the bar on the centre line. On the
  face by C and X each bore is brought under the tool by C and bored with C
  held, so the edge points along X at every one of them.
- **Work wrapped round the diameter**: `camlib.Wrap` at `Round`, its axis
  `SpindleAxis()` (below).
- **Face pockets, contours, engraving**: `Pocket`, `Contour`, `Trace`,
  `VCarve` at `Face`.

```python
drawn = camlib.Trace("mark", engraver, paths, top_z_mm=0, depth_z_mm=-0.2, **engraving)
Mill(camlib.Wrap(drawn, SpindleAxis(), radius_mm=15, stock_radius_mm=20), Round())
```

## On the face by C and X

Without Y the tool reaches a point of the face at its distance from the
centre, with C turned to bring the point there. A straight line is then no
straight move of X and C. camlib cuts it into blocks, each as long as its own
path, X and C linear, is proven within `tolerance_mm` of the line (equation
3.4 of the plan). Where the blocks end depends on the line alone, counted from
its point nearest the centre, so every cut along one line is made of the same
blocks, but where the line itself begins or ends inside one. Cuts that go on
along one line are one line: a wall that every level tells in other parts, a
cut here and a lead there, is cut in the same blocks on all of them, and has no
steps (#744).

Between two cuts that do not repeat each other, such as two operations round
one corner, a block may still be off by twice `tolerance_mm`. Where a shank as
wide as its cutter runs there deeper than the flutes and is not proven clear,
it is refused: use a cutter whose neck is slimmer by four times `tolerance_mm`,
or the polar or the indexed path, which have no such error.

A line through the centre asks C for half a turn there. Where X may pass the
centre (`x_travel_mm` below zero far enough) it is one block with C still.
Where it may not, the tool stops on the axis, C turns the work half round
under it, which cuts nothing new, and the cut goes on.

## Round the centre in the polar mode

A polar mode turns C to follow the tool round the axis, so a path must not run
over the axis itself (Haas lathe manual 96-8910 rev. T, p. 223). camlib takes
such a move round it, on a circle as wide as C needs to keep up with the feed,
at most a quarter of the cutter's diameter (#746):

- a move through the air goes half round;
- a row of a `Pocket` or of `Facing` goes once and a half round, which cuts all
  that the straight row would have. It does so where the pocket's walls, its
  allowances and the operation's limits leave room for it.

Any other cut over the centre is refused: a trace, a contour, an adaptive pass,
a row in a pocket no wider than its cutter, or a hole on the centre itself. Run
it by C and X (`path="joints"`), which takes every one of them, or with C held
(`path="indexed"`) on a lathe with a Y axis.

A control without inverse time (Haas) writes by C and X only what turns C by
itself: holes, and straight cuts to, from or through the centre. Give those an
operation of their own there, and leave the rest to the polar mode.

## One stock

Turning keeps its body of revolution, with its own bounds. At the first
milling move the stock becomes tri-dexel rays (`cell_size_mm`): every ray's
possible span is where some body within the turned bounds may be, its certain
span where every such body is. Milling cuts those rays. Turning afterwards
takes from every ray what the newly turned body no longer allows. The turning
planner itself counts what was milled as still there, which keeps each of its
checks on the safe side.

Every milling operation knows what the ones before it emptied with the tool
standing the same way, whatever was cut in between (#739). So a floor deeper
than the flutes is roughed at every place first and finished after, as in
[one setup](operations/common.md#deeper-than-the-flutes).

`plan.ray(axis, at)` shows the material along a ray, `plan.report()` the
volumes and every operation's report. With `part` (a `SurfaceMesh`) and
`gouge_tolerance_mm` every milling cut is proven not to enter the finished
part, and the final stock is compared with it.

## What is checked

Every event of the program goes through one state machine, planned or read
back from a posted program:

- the spindle turns the work or is the C axis, never both; it and the live
  spindle are stopped, and the tool parked, for each change;
- C is positioned by a move of its own before anything else moves; it does not
  turn while clamped; it stays in its travel;
- the tool stays inside the axes' travel, off the chuck (`chuck_z_mm`, and
  outside `chuck_radius_mm` where declared) and off every `RevolvedBody`, such
  as a tailstock with its centre. These are solids of revolution, so they hold
  at every angle of C; give the chuck's jaws as wide as they sweep;
- a rapid is proven to touch no stock; a cut's shank and holder too;
- a polar path does not cross the spindle's centre line (below).

## Where tools are changed

The program starts and ends at `initial_position_mm`. Every tool is parked at
`tool_change_position_mm` for its change, for an index of C and for the change
between turning and milling; without it that is the start position too. The
first tool is mounted at the start, goes out to the change position, and the
last one comes back. These moves are `travel` events of the program: rapids
with everything stopped, along one axis at a time where the machine's rapids
are independent, and proven to touch neither the stock (wherever the spindle
stopped) nor a body.

A new tool's tip is not where the last one's was, since its offsets are its
own. The program therefore says its X and Z in full after every tool change,
and the decoder refuses one that does not.

### Where a change finds the new tool

That rapid sets out from wherever the change leaves the new tip. The job says where
that is, for turning and live tools alike, as a lathe setup does
([Lathe tool changes](operations/turning-tool-changes.md)):

| The machine at a tool change | `MillTurnJob(tool_change=...)` | Asked of each tool |
|---|---|---|
| The turret turns where it stands | `TurnToolChange.carriage_kept(tip_within_mm=(radius, z))`: no tool's tip is further than that from any other's | nothing |
| The same, placed exactly | `TurnToolChange.carriage_kept()` | `carriage_to_tip_mm` of `TurnToolSetting` and `LiveTool` |
| The control takes the turret to a place of its own first | `TurnToolChange.machine_position(tip_at_mm=(radius, z), tip_within_mm=(radius, z))`: a tool's tip is at the first there, and no other tool's is further than the second from it ([how it is checked](operations/turning-tool-changes.md#a-machine-position-within-a-stated-bound)) | nothing |
| The same, placed exactly | `TurnToolChange.machine_position(radius_mm, z_mm)` | `carriage_to_tip_mm` of `TurnToolSetting` and `LiveTool` |

The whole tool, its holder too, is then checked everywhere between there and where
the program takes it, against the turned body, the chuck and every `RevolvedBody`.
These are the same at every angle of the spindle, and the tool is held to them by
its shape seen along Y, so a Y axis may be off by anything. What was milled off the
bar counts as still there: a change position is clear of the bar all round. Where
the control takes the turret to a place of its own, the tool that was at work is
checked in the same way as it goes there.

The program's first tool is checked too, as the program finds it when it is run
again for the next part: the turret stands where the last tool was put away, at
`initial_position_mm`, before a new bar. A `tool_change_position_mm` further out does
not help there. Start further from the work, or begin and end with one tool.

Without a `tool_change` the plan is made and says nothing of this. A program with
more than one tool is then refused by `plan.post`, unless the job has a `crash_model`:
that turns the turret where it stands with every tool at its calibrated place, on the
second run as on the first, and asks nothing more. Where both state the tools'
offsets they must agree. A `machine_position` known only within a bound is refused
with a `crash_model`: its turret stands at one place, and its tools are measured.

`HaasMillTurnMachine` knows that its turret turns where it stands (lathe manual,
p. 172 and 385). With Settings 337 to 339 set the control goes to its Safe Tool
Change Location "for every tool change" (p. 475): give `tool_change_in_place=False`
and a `machine_position`, in either form; such a machine is asked for it by a
program with one tool too, since the control goes there at the first `T` word. On LinuxCNC `TOOL_CHANGE_POSITION` and
`TOOL_CHANGE_AT_G30` decide, and the job alone says it.

## The declared machine

`crash_model=CrashModel(model, turret)` checks every move, index and tool
change against the lathe itself, as planned and again as posted.

`model` is a `camlib.machine.MachineModel` ([crash checking](machine.md)) with
`process="turning"` and `kinematics=axes.kinematics("radial")`: C, the one
rotary joint, turns the part and every body mounted with `RotaryMount("C")`.
Mount the chuck and its jaws so, give the jaws their real shape, and declare
the tailstock, a steady rest and the enclosure `"fixed"`. Its `tools` calibrate
**every** tool of the job, turning and live: `gauge_offset_*_mm` is the
turret's reference point from the tool's tip, in the lathe's X (a radius), Y
and Z.

`Turret(axis, point_mm, stations_deg)` is how the turret indexes: the line it
turns about (in the model's coordinates with every axis at zero) and the angle
it stands at with each tool at work. camlib puts every tool of the job on it in
its own shape, live tools as their assemblies and lathe tools as their inserts
and holders, so all of them are where they are beside the one that cuts. Bodies
of the components `turret` and `other_tools` mounted on the `"head"` turn with
it. A turret that also holds tools this job does not use must say so: declare
them as an `other_tools` body, or explain in `absent_components` that there are
none. Without a `turret` the tools stand side by side on the cross slide.

What is proven, by [Lemma 3](multi-axis.md#58-holder-head-table-and-fixtures):

- over every move, each pair of bodies on different carriers, and each body and
  the part as it is then, are apart throughout. While C positions the work the
  chuck, the jaws and the part turn as C does; while the spindle turns they are
  taken at every angle;
- at a tool change the turret passes every angle on its way, whichever way it
  goes, where the machine stands, and the new tool then comes from where its
  own offsets put it: the program's first change again where the last tool was put
  away, before a new bar, as the next run finds it;
- the axes stay inside the model's travel over the calibration interval.

A refusal names the two and where: `rough (move 12): tool drill would hit the
part at X 113.4 ...`. The tool at work against the part is the cutting kernels'
to check. What stands on one carrier (two tools of the turret, the jaws and the
chuck) is not compared with itself.

`tool_change_routes`, `program_end_route_mm` and `indexed_solids` belong to
other jobs' models and are refused here: the program states these moves, and
the index is checked as the turn it is. A turret that first lifts off its
coupling along its axis needs that much room in its bodies.

`PostedMillTurn.export(path)` writes the file. Without a `crash_model` it
refuses unless `accept={"unchecked_machine"}`.

## Showing a run

`job.record(revision=...)` plans the job in a process of its own and streams it:
a `RecordedRun` like any other, for `Player`, `cancel()`, `save()` and
`RecordedRun.open`. Its stock is tri-dexel from the first move: the bar as rays,
from which turning and milling take alike.

- Moves are in the part's coordinates. A live tool's move is a line of the
  lathe's joints (`axis` law `joints`, C first), so the tool goes round the
  part; a turn of more than a quarter, and an arc of a radial tool, come in
  pieces. A lathe tool is shown at C 0, since the work turns.
- Each move carries the rays it changed. Between two moves a live tool's cut is
  swept by its own kernel, and a lathe tool's is shown gone as far as the insert
  has come.
- Operation records tell tool changes, the spindle (the live one while a live
  tool is mounted), the brake as `rotary_clamp` of C, coolant and dwells.

The program itself comes from `job.plan()`, which plans the same moves.

## Posting

`MillTurnMachine` subclasses in `examples/` hold a control's words:

| Post | C axis | Face | Diameter with C turning | Live tapping | Fine boring |
|---|---|---|---|---|---|
| `linuxcnc_millturn_post.py` | the configuration's own blocks (`to_c_axis`, `to_turning`), `G93` for C with another axis | `joints`, `indexed` | `joints` | `G33.1 ... $n` | `M19 R Q $n` and its moves |
| `haas_millturn_post.py` | `M154`/`M155`, or none where the control does it by itself; brake `M14`/`M15` | `polar` (`G112`), `indexed`; holes with `joints` | `cylindrical` (`G107`) | `G195`/`G196`, `G95`/`G186` | `M219` and its moves |

Their sources, by page, and what each manual leaves open are in the files and
in [Multi-axis controllers](multi-axis-controllers.md). Five things to know:

- Both posts write `G61`, so that every move is run to its programmed end: a
  Haas may otherwise round a corner by up to Setting 85, 0.05 in as delivered
  ([Exact stop](haas-lathe-post.md#exact-stop)), and LinuxCNC blends corners in
  `G64`. On a Haas it stays in force through `G112`, `G107`, `G32`, `G98`/`G99` and
  the live tools' cycles: only `G64` is in its modal group, 15 (lathe manual, p. 298-303).
  On LinuxCNC it is said again
  after the configuration's own `to_c_axis` and `to_turning` blocks. The
  decoders refuse a program that moves without it.
- In `G112` a Haas lathe reads X as a radius, elsewhere as a diameter.
- The Haas manual does not say which way a positive Y turns C under `G107`:
  `cylinder_y_positive` has no default, and the machine must show it.
- LinuxCNC configurations differ in the words that change between the spindle
  and the C axis; those have no default either.
- Neither control has a cycle that shifts a stopped bar with a live tool (`G76`
  is a threading cycle on both), so fine boring is written as its moves. Where
  the edge points when the live spindle stops depends on how the bar is set in
  its holder: `live_orient=(angle word, edge direction)` declares it, without a
  default.

A program is released only when three checks agree: each planned event is what
the dialect's decoder reads from its blocks; every move ends where it was
planned on the part, by the declared kinematics worked out apart from the
engine; and the program as read runs through every check above from the bar.

Two-axis turning alone on a Haas lathe has a post of its own, for an ordinary
lathe setup: [Haas lathe post](haas-lathe-post.md).

## Not covered

- Cutter compensation in the control (`compensation="wear"`) for live tools;
  turning operations keep theirs.
- A sub-spindle, and a second turret.
