# Lathe tool changes

[All operations](../operations.md) · [turning](turning.md) · what the machine does at a `T` word, and how to
say it. The same declaration serves [mill-turn](../mill-turn.md#where-a-change-finds-the-new-tool).

## Which one is your machine

What a lathe does at a tool change is the machine's own (a turret, a gang
plate, a quick-change tool post; whatever its tool-change macro does), so
camlib assumes none: the setup declares it in `Setup(tool_change=...)` with a
`camlib.turning.TurnToolChange`, and the machine in
`Machine(tool_change_position_mode=...)`. `job.post` and `job.post_nc` refuse
a setup and a machine that declare different changes.

The model: the carriage carries one reference point. A mounted tool's
controlled point is at that point plus the tool's
`TurnToolSetting.carriage_to_tip_mm`, a vector `(radius, z)` along the work
axes, fixed by how the tool is held. A tool change swaps that vector; the
mode says what happens to the carriage meanwhile.

| The machine at a tool change | `Setup(tool_change=...)` | The new tool's controlled point | Machine |
|---|---|---|---|
| The new tool's point arrives where every tool starts | `None` or `TurnToolChange.tip_kept()` (the default) | the start position `initial_position_mm` | `"table"`, each `ToolSetting.position_after_mm` the start position (or `"preserve_tip"`) |
| No axis moves: the T word only applies the new tool's offset, and the holder is swapped where the carriage stands (a quick-change tool post) | `TurnToolChange.carriage_kept()` | old point - old tool's `carriage_to_tip_mm` + new tool's | `"preserve_carriage"`, each `ToolSetting.carriage_to_tip_mm` |
| The same machine, the tools' offsets only in the control's offset table | `TurnToolChange.carriage_kept(tip_within_mm=(radius, z))` | somewhere within the stated bound of the old point; then the start position, by a rapid the program makes ([below](#the-carriage-kept-within-a-stated-bound)) | `"preserve_carriage"` with `tool_change_tip_within_mm=(radius, z)` |
| The carriage goes to one fixed machine position | `TurnToolChange.machine_position(radius_mm, z_mm)` | that position + the new tool's `carriage_to_tip_mm` | `"table"`, each `ToolSetting.position_after_mm` its own point (`change.tip_mm(setting)`) |
| The same, the tools' offsets only in the control's offset table | `TurnToolChange.machine_position(tip_at_mm=(radius, z), tip_within_mm=(radius, z))` | somewhere within the stated bound of `tip_at_mm`; then the start position, by a rapid the program makes ([below](#a-machine-position-within-a-stated-bound)) | `"machine_position"` with `tool_change_tip_at_mm` and `tool_change_tip_within_mm` |

```python
change = camlib.turning.TurnToolChange.carriage_kept()
lathe = camlib.Setup(
    "lathe", stock=stock, operations=operations, initial_position_mm=(30, 0, 20),
    tools=(camlib.TurnToolSetting(turning_tool, 1, 1, carriage_to_tip_mm=(-25, -40)),
           camlib.TurnToolSetting(blade, 2, 2, carriage_to_tip_mm=(-22, -52))),
    tool_change=change, turning=turning)
```

Here the turning tool is put away with its tip at the start (radius 30,
z 20), so the carriage reference is at (55, 60) and stays there; the blade's
tip is then at (55, 60) + (-22, -52) = radius 33, z 8. Its first moves are
planned and checked from that point, against the stock, the part and the
chuck, like every other move: a blade long enough to reach the bar or the
chuck from where the carriage stands is refused before any program is
written. The posted program is read back the same way: the decoder places
the tool after each `T` word by the machine's declaration and the result is
compared with the plan and replayed on the stock.

`carriage_to_tip_mm` is yours to state. camlib never assumes it: a tool
change that reads it refuses a tool without one, by name. Its X is a radius,
whatever the control's X words are.

- With `carriage_kept` only the differences between tools matter: any
  reference point will do, as long as every tool is measured from the same
  one.
- With `machine_position` the reference is the point the stated position
  names, so that position plus a tool's `carriage_to_tip_mm` is that tool's
  controlled point in program coordinates. Where the control stores, for
  each tool, the machine position at which its tip is at the program zero,
  that tool's `carriage_to_tip_mm` is minus that value (X halved if it is a
  diameter), and `machine_position` takes the carriage's machine position at
  the change (X as a radius).

Before a tool change the program puts the old tool away with checked rapids
(outward first, then along Z): at the start position with `tip_kept` and
`carriage_kept`, and with `machine_position` at the tool's own change point
(the carriage at the stated position), so the change itself has nothing left
to move. A `machine_position` setup starts at the first tool's change point
(`initial_position_mm=change.tip_mm(first_setting)`, refused otherwise) and
ends at the last tool's. The path a tool-change macro takes on its own is
never part of the program and is not checked, except where the change is stated
[within a bound](#a-machine-position-within-a-stated-bound).

## The carriage kept within a stated bound

`carriage_kept()` needs every tool's `carriage_to_tip_mm`: on a lathe with a
quick-change tool post that is the control's own offset table, typed a
second time and again after every touch-off. Where that second copy would
not be kept, state what does not change with a touch-off instead: one bound
for the tool post.

```python
change = camlib.turning.TurnToolChange.carriage_kept(tip_within_mm=(30, 40))
lathe = camlib.Setup(
    "lathe", stock=stock, operations=operations, initial_position_mm=(60, 0, 80),
    tools=(camlib.TurnToolSetting(turning_tool, 1, 1), camlib.TurnToolSetting(blade, 2, 2)),
    tool_change=change, turning=turning)
machine = centroid_lathe_post.define_machine(
    "Lathe", tools, tool_change_position_mode="preserve_carriage",
    tool_change_tip_within_mm=(30, 40), **declared)
```

`tip_within_mm=(radius, z)` says: no tool on this tool post has its
controlled point more than `radius` mm (along X, as a radius) or `z` mm
(along the axis) from where any other tool's is. It is a statement about
the machine, made once and generously; camlib never assumes it, never
defaults it and reads no `carriage_to_tip_mm` with it. The setup and the
machine state the same value, or posting is refused.

What follows from it, for every tool that fits the bound:

1. The old tool is put away at the start position, as with every mode.
2. After the `T` word the carriage has not moved, so the new tool's
   controlled point is somewhere in the box `start position ± (radius, z)`.
   Nothing more is known.
3. The program's next block is a rapid of X and Z to the start position
   (`T0202`, then `G0 X120 Z80` on a diameter control). The control moves
   the carriage by whatever the difference of the two offsets is.
4. From the start position on every position is exact, and the program is
   planned and checked as with the tip kept.

The swap and that rapid are checked as one region. Until the rapid ends the
new tool's point is somewhere in the box: where it is after the swap, and
on the way to the start whatever the two axes' rates are (the lathe posts'
premise for `G0`: each axis runs at its own rate, which keeps the point in
the rectangle between where it started and the start position, and that
rectangle is inside the box). camlib sweeps the new tool, its insert and its holder, over the
whole box (the hull of each convex part of the tool at the box's four
corners holds that part at every point of the box) and checks the result
like a rapid: against the stock as the old tool left it, the part, the chuck
face and, with a grip, the jaws behind it. If it is not clear the tool
change is refused before any program is written, naming the two tools, the
bound and the start position. Two things fix it: a start position further
from the work, or a smaller bound if every tool on the post is within it.
The check is a bound: a box can be refused although no tool would in fact
touch anything; a released one is clear for every tool the bound allows.

The posted program is held to the same rule when it is read back. After a
`T` word the decoder knows the point only to be in the box: the next block
must be the rapid of both axes to the start position, and anything else
there (another move, a rapid of one axis, a rapid elsewhere, the spindle)
is refused. The replay of the decoded program on the stock then checks the
box of each tool change again, from where the old tool really stopped.
When the machine also declares `tip_travel_mm`, the whole regroup region
(the box about where the previous tool stopped and the rectangle to the
start position) is checked against `tip_travel_mm` under
[the travel rule](../python.md#the-travel-rule), and refused before any
program is written if any part of it reaches past a travel limit.

The start position is written at the output resolution, like every point
(#424): a start in millimetres posted in inches at 4 decimals moves by up
to 0.00127 mm along X (a diameter word) and 0.00254 mm along Z. The decoder
accepts the regroup within the machine's `tolerance_mm` of the start and
takes the point where the words put it; the read-back program is continuous
through every change (the old tool's last move, the change and the new
tool's first move all at the written point), and the replay checks each
box about the written points. So such a program is released when that box
is clear. Where the rounding takes the box into the work, the replay
refuses before any program is written, saying it checked the program as
read back, and the refusal names the setup's start position, where the
program writes it and the output resolution: give a start the output writes
exactly (on the grid of its decimals), or one further from the work.

Tools may still declare `carriage_to_tip_mm` (they are not read);
two declared offsets further apart than the bound are refused, since the
bound is then false. Without `tip_within_mm`, `carriage_kept()` is the
exact form above and nothing about it changes.

## A machine position within a stated bound

Many lathes' controls take the carriage to a place of their own at every tool
change, before they change the tool: a macro's `G28` or `G30`, LinuxCNC's
`TOOL_CHANGE_AT_G30`, a Haas with its Safe Tool Change Location set.
`machine_position(radius_mm, z_mm)` places every tool there by its measured
`carriage_to_tip_mm`. Where the offsets are only in the control, state where the
tips are instead:

```python
change = camlib.turning.TurnToolChange.machine_position(
    tip_at_mm=(110, 130), tip_within_mm=(30, 40))
lathe = camlib.Setup(
    "lathe", stock=stock, operations=operations, initial_position_mm=(60, 0, 80),
    tools=(camlib.TurnToolSetting(turning_tool, 1, 1), camlib.TurnToolSetting(blade, 2, 2)),
    tool_change=change, turning=turning)
machine = centroid_lathe_post.define_machine(
    "Lathe", tools, tool_change_position_mode="machine_position",
    tool_change_tip_at_mm=(110, 130), tool_change_tip_within_mm=(30, 40), **declared)
```

`tip_at_mm` is where one tool's controlled point is with the carriage there, in the
setup's coordinates (X as a radius): what the control shows right after a change,
with that tool's offset in force. It is a tool's own point, not the carriage
reference of the exact form. `tip_within_mm` is how far any other tool's can be from
it. Neither is assumed. Where a change moves only one axis there, the other is
wherever the program parked it: state a box that holds that too.

At a `T` word three things happen, and each is checked over the whole box, like a
rapid (against the stock as it then is, the part, the chuck face and a grip's
jaws):

1. The control takes the old tool from the start position, where the program put
   it away, to its place. Each axis runs one way, in whatever order and at its own
   rate (a premise about the control), so its point stays in the rectangle that holds
   the start position and the box.
2. The new tool's point is somewhere in the box, and nothing more is known.
3. The program's next block is the rapid of X and Z to the start position. The new
   tool stays in that same rectangle.

The old tool and the new one are each swept over the rectangle whole. The place is
the control's, not where the last tool stopped, so the program's first tool comes
from it as well: on the first run and every other, whether or not the program has a
second tool. Before a new bar the last run's last tool is checked on its way there
too.

Read back, the block after every `T` word must be that rapid and nothing else, and
the replay asks both ways again. The place itself is within the machine's own travel;
`tip_travel_mm` is held to where the program goes. Setup and machine state the same
place and bound, or posting is refused.

A place that is not clear is refused before any program is written, naming the tool
that would meet something. Start further from the work, change tools further from
it, or state a smaller bound if every tool is within it.

## The first tool on the next part

The program's first tool starts with its point at the start position. Its `T`
word is followed by the rapid of X and Z there too, on every lathe and in every
mode ([Before the tool first comes down](../posts.md#before-the-tool-first-comes-down)):
run again for the next part, the change finds the carriage where the last run
left it, with the last tool's point at the start position.

Where the change moves no axis (`carriage_kept`, in either form) the first tool's
point is then off the start position by the difference of the two tools' offsets.
It is checked there like every later tool's, insert and holder, but against the
stock as the setup declares it, which is the new bar, and before anything else is
planned:

- with `carriage_kept()`, from the one point the two `carriage_to_tip_mm` give, over
  the rectangle to the start position (`G0` runs each axis at its own rate);
- with `tip_within_mm`, over the whole box about the start position.

A setup whose first tool is not clear there is refused, naming both tools and the
start position. The replay of the posted program asks it again, from the start
position as the program writes it.

With a declared machine (`Machine.crash_model`) the turret, its other tools, the
tailstock and the rest are followed over the same way ([the second
run](../machine.md#the-second-run)). Live tools have the same rule
([Mill-turn](../mill-turn.md#where-a-change-finds-the-new-tool)).

Nothing is asked where nothing differs: a program that ends with the tool it began
with, a tool change that brings every tool to the start position (`tip_kept`) or the
carriage to its own (`machine_position` by each tool's offset). The very first run begins wherever the
machine stands: bring it clear of the work first.
