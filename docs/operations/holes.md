# Holes and threads

[All operations](../operations.md) · everything made at a list of hole centres.

| Operation | Use it for |
| --- | --- |
| [`Drilling`](#drilling-drilling) | drilled, pecked and spot-drilled holes, counterbores with a flat end mill |
| [`Bore`](#bore-milling-bore) | round holes milled with a helix |
| [`Reaming`](#reaming-and-boring-reaming) | reamed, bored and fine-bored holes over an open pilot |
| [`Tapping`](#tapping-tapping) | rigid tapping, right or left hand |
| [`ThreadMilling`](#thread-milling-threadmilling) | internal and external threads milled on a helix |

See also [spot and pilot preparation](../drilling-preparation.md) and
[declared drilling recommendations](../drilling-cutting-data.md).

## Drilling: `Drilling`

For explicitly declared spot and smaller-pilot prerequisites, see
[spot and pilot preparation](../drilling-preparation.md). The sequence expands into
ordinary drilling operations and retains every existing release check.

### Optional hole ordering

Given center order is preserved by default. For a pattern with no precedence
inside the operation, opt in with `ordering=HoleOrdering(machine, max_work=...)`
(`HoleOrdering` is exported from `camlib`). The supplied `Machine` must have an
explicit `MotionPolicy`. Its existing dynamics settings, including axis-speed
limits and work-to-machine frame, score nominal exact-stop XY rapid travel.
This does not change the machine's posting or feed-scheduling configuration.

```python
from dataclasses import replace
from camlib import HoleOrdering

# machine and drilling already declare this setup, tools and cutting data.
# machine.motion_policy must explicitly declare acceleration and rapid speed.
drilling = replace(drilling, ordering=HoleOrdering(
    machine, max_work=4 * len(drilling.centers_mm) + 100_000,
))
```

The bounded first-improvement 2-opt search keeps the last supplied center fixed,
so its exit pose and the next operation's entry do not change. It preserves
every center, including duplicates, with no changes to depths, pecks, dwells,
feeds or the selected travel policy. It works with explicit and declared canned
cycles. Operation/tool/pilot dependencies remain the caller's ordered operations;
request ordering only where the centers themselves have no precedence.

The report's `ordering` gives the original-index permutation, `given_seconds`,
`ordered_seconds`, `work`, `max_work` and `work_limit_reached`. The given route
is retained unless the complete candidate scores strictly lower; equal-cost
choices do not move. Work counts model evaluations and route summation. At least
four units per center are required, otherwise preparation refuses before motion.
A search that reaches its budget returns its complete best route and says so;
cancellation refuses without publishing a result. This is a heuristic nominal
time estimate, not a global optimum, controller timing or a clearance proof.
All existing stock, fixture, machine and decoded-output checks still run.

Set `HoleOrdering(machine, max_work=100_000, nearest_neighbor=True)` to try an
additional nearest-neighbour starting route. The existing 2-opt result is fully
scored first and retained unless this complete additional route, improved with
the same 2-opt search, scores strictly lower. Both searches share `max_work`;
the extra seed does not take work away from the baseline. Ties choose the first
unused original index, including coincident hole occurrences; the original
last index stays fixed. The optional `ordering.nearest_neighbor` report gives
`baseline_seconds`, `seed_seconds`, `optimized_seconds` and a `status` of
`selected`, `not_better`, `insufficient_budget` or `not_applicable` (under three
holes). Insufficient remaining work returns the complete baseline with null
seed scores and sets `work_limit_reached`; no partial seed is returned.

This deterministic multi-start heuristic follows Rosenkrantz, Stearns and Lewis,
[An Analysis of Several Heuristics for the Traveling Salesman Problem](https://doi.org/10.1137/0206041)
(1977). It supplies no global-optimality or machine-clearance guarantee.

Reference: G. A. Croes, [A Method for Solving Traveling-Salesman Problems](https://doi.org/10.1287/opre.6.6.791)
(1958); the fixed-endpoint 2-opt slice requested in #23/#29. General pass-order
optimization remains separate work.

### R-plane travel and decreasing pecks

Clearance travel and fixed pecks remain the defaults. `r_plane_travel=True`
returns to `retract_z_mm` between holes. The first approach and final exit
retain the original clearance pose. R stays strictly above the material under
the holes (see [the R plane](#the-r-plane) below). The stream requires both `StreamChecks.scene` and `stock_contact`;
every XY rapid must have **Clear** reports from both before it is committed.
Missing checks, obstruction, exhausted proof budgets and uncertain clearance
refuse the run. There is no automatic clearance-route fallback. Correct the
declaration/budget or explicitly choose clearance travel.

In canned mode, the typed `Cycle.return_to_r` selects `G99`, independently
decoded against the actual moves in both Rust and Python. A dialect must
declare `cycle_return_r` to write it; otherwise its existing explicit-motion
path writes the same moves. The operation cancels the last cycle and lifts
to clearance. G98/G99 changes retain the controller series' initial level
until G80; a new source cycle whose intended initial plane differs starts a
new series. This follows [LinuxCNC 2.9, G98/G99](https://linuxcnc.org/docs/2.9/html/gcode/g-code.html#gcode:g98-g99).

For explicit pecks, use `peck_schedule=PeckSchedule(first_mm, decrement_mm,
minimum_mm, max_pecks=10000)` and omit `peck_mm`. All dimensions are caller
cutting data, not recommendations. The first increment is measured from the
stock top (from the R plane when it is over lower, cleared floors); each later increment decreases to the declared minimum. The last
partial increment stops exactly at the original tip/full-diameter target.
`peck_mode` still selects full retract or chip break, with the existing fed
returns/reentry and declared distances. A budget counts pecks per hole;
exhaustion or cancellation refuses preparation, never truncates the hole.
The minimum must exceed `16*tolerance_mm`. Fixed canned peck preparation also
polls cancellation and refuses schedules beyond the existing covered-event
limit before allocating their queue.

The first/decrement/minimum schedule follows the I/J/K practice documented
by [Haas G83](https://haascnc.com/service/codes-settings.type=gcode.machine=mill.value=G83.html).
It is expanded as explicit motion: requesting `canned_cycle=True` with a
decreasing schedule is refused rather than approximated as fixed Q. Drill
point geometry, target depth, final pose, dwell, feeds and all export gates
are unchanged. The report records the requested schedule and candidate
R-plane link count; those fields confer no clearance or machine authority.
Spot/pilot awareness and automatic tool/material peck recommendations remain
outside this slice.

### Depths and cycles

Required: `centers_mm` (list of (x, y)), `depth_z_mm`, `clearance_z_mm`,
`retract_feed_mm_min`.
`depth_reference="tip"` (default) means `depth_z_mm` is the tip;
`"full_diameter"` means it is where the drill reaches full diameter. `peck_mm`
enables pecking (`peck_mode="full_retract"` or `"chip_break"`). Drills or
center-cutting flat mills. `retract_feed_mm_min` is the feed out of the hole
where the move is fed. A tip below the stock bottom is refused unless
`allow_breakthrough_mm` allows that much (through holes); the report gives the
breakthrough. Without `canned_cycle` the moves are written as explicit lines.

`dwell_s` pauses at full depth in each hole, as a G82 cycle does: use it for
spot drilling and for counterbores cut with a flat end mill. The dwell is a
separate event after the last cut into the hole, posted as `G4 P<seconds>`
(rounded up to the controller's dwell resolution, never shorter). Posts whose
dialect declares no dwell refuse the program instead of dropping the pause.

`canned_cycle=True` moves exactly as the controller's canned cycle would, so a
post can write one block per hole:

| Settings | Cycle | Motion |
| --- | --- | --- |
| no `peck_mm` | `G81` | feed to depth, rapid out |
| `dwell_s` | `G82` | feed to depth, dwell, rapid out |
| `peck_mm`, `peck_mode="full_retract"` | `G83` | pecks of `peck_mm` from the R plane (`retract_z_mm`), rapid to R after each, rapid back down to `reentry_clearance_mm` above the last peck |
| `peck_mm`, `peck_mode="chip_break"` | `G73` | pecks from R, rapid up `chip_break_lift_mm` after each |

Cycles default to the clearance height (`G98`); `r_plane_travel=True` selects
the checked R-plane mode (`G99`) above. The return amounts are
controller settings (LinuxCNC: 0.254 mm, i.e. 0.010 in), so set
`reentry_clearance_mm`/`chip_break_lift_mm` to the machine's value; the post
refuses a mismatch. Posts without the cycle write the same moves explicitly.
The stock checks prove each rapid inside a hole clear from the plunge that
drilled it. Pecking with a dwell has no standard cycle and is refused.

The control reads Q at its output resolution and pecks Q at a time from R
until Z (FANUC 0i-MB B-63844EN/02 §13.1.6; Haas 96-8210 Rev N, G83/G73;
Centroid CNC12 Milling Operators Manual 12.35/12.29). A `peck_mm` that is not
a whole number of output steps would make the control peck differently from
the plan: 2 mm in inches at 4 decimals is `Q0.0787` (1.99898 mm), and from R22
to Z8 the control then makes eight pecks where 2 mm pecks make seven (#581).
`Job.post` and `Job.post_nc` therefore plan each G83/G73 hole with the nearest
peck the Q word holds that is **not deeper** than `peck_mm` (here 1.99898 mm,
written `Q0.0787`) and report the change in `PostedProgram.adjustments` (and
the run's `adjustments`): operation, field, requested and planned value, and
why. A peck less than one output step is refused. Holes the machine does not
write as a cycle keep their explicit pecks unchanged. A plan posted another way
(a compiled setup's `post`, the Rust posting path) with a peck the Q word cannot
hold is refused by name with the peck to set; so is a hole whose retract plane
and depth, rounded to the output, would change the number of pecks.

### The R plane

`retract_z_mm` is the R plane: where the rapid down from the clearance height
stops and feeding starts (LinuxCNC G-code reference, canned cycles G81-G89,
"Preliminary and In-Between Motion"). It must be
above the material where the drill comes down, and not above `clearance_z_mm`.
Above the stock top it is always accepted. Below the original stock top (holes
on floors already cleared beside a taller rib, say) it is accepted in a run,
where the operation is planned against the stock the earlier operations left:
the remaining stock under every hole's drill footprint (whole cells, so an
overestimate) must be below it. Otherwise the operation is refused with the
hole, the height of the stock there and the fix (raise `retract_z_mm` above it,
or clear that stock first). Stock only loses material, so a top proven before
the first hole holds for every hole. Pecks, the peck schedule and the flute
length are then measured from the R plane, as the canned cycles measure their
pecks; over the stock top they are measured from the stock top, as before.
Planned against the stock box alone (`DrillingPlan::prepare`), R must be above
the stock top.

Left out, it is a millimetre above the top of the stock. In a setup aslant of a
shared block (`Job(stock=...)`), where that top is only the block's highest corner,
it is a millimetre above what stands under the holes, so depth, flutes and pecks
are counted from the side the holes are in, and high enough for the holder beside
them.

The other hole operations go by the same rule there. The layers of `Bore`, and the
depth `Reaming` and `ThreadMilling` hold to their tools' reach, are counted from
what stands under the holes; the shank and the holder are held to stock that is
higher beside them. With neither `retract_z_mm` nor `feed_z_mm` given, these and
`Tapping` feed from a millimetre above it (a canned reaming cycle, which travels
between the holes at that height, from `clearance_z_mm`). Rapids between the holes
stay over the whole block.

## Bore milling: `Bore`

Required: `centers_mm`, `diameter_mm`, `floor_z_mm`, `stepdown_mm`,
`clearance_z_mm`, `entry_feed_mm_min` (the feed of the helical entry) and
`retract_feed_mm_min` (the feed of a lift that has to be fed). Mills full round holes with a helical path, widening in
`radial_stepover_mm` steps if the hole is much larger than the tool.

`path_strategy` (#30) says how the hole is opened.
- `"rings"` (the default): at each layer a helical turn down at the seed
  radius, a full circle there, then for each wider ring a straight step out
  into the wall and a full circle, and links through the centre to the next
  layer.
- `"spiral"`: one helix down, a turn a layer. The full circle at the seed
  radius is cut only at the floor: on every other layer the next turn removes
  the ramp a turn leaves. Each wider ring is entered on a half circle that
  arrives tangent to the ring, so the width of cut grows from nothing to the
  ring's and no move steps straight into the wall, and the tool goes back to
  the seed radius on a half circle through what the layer has cleared. Every
  cut is an arc; the rings, their radii and the stock removed are the same.
- `finish_allowance_mm` (with `"spiral"`) leaves that much on the wall for one
  finishing circle about the hole's centre, entered and left on tangent half
  circles. It is cut once, at the floor, when the cutter's cutting length
  covers the whole depth, and at every layer otherwise. The circle is a
  single arc, so its roundness is the arc's own accuracy (`tolerance_mm`);
  the report gives `finish_circles`.
- A bore deeper than the flutes is cut in layers within them (see
  [Deeper than the flutes](common.md#deeper-than-the-flutes)). The spiral then cuts the
  full circle at the seed radius at every layer, with a pass through the hole's
  centre: what is over the flutes comes down there in the next turn, and the
  ramp a turn leaves would stand under it.
- Measured on the benchmark's 12 mm bores with a 4 mm end mill, two rings in
  three layers (`thread-milling`'s bore against `bore-spiral`): feed path 185
  to 158 mm, cycle 19.564 to 16.780 s, and 18.829 s with a 0.2 mm finishing
  circle (`bore-spiral-finish`); two such holes (`holes` against
  `holes-bore-spiral`): 39.176 to 33.608 s. A hole of one ring gains most:
  an 8 mm hole with a 6 mm end mill in four layers, 75 to 50 mm of feed path.
  The worst move meets less material: on a 20 mm hole with a 6 mm end mill
  and a 2 mm stepover, 4.9 mm of width at one stepdown on a straight step
  against 4.1 mm on the half circle that replaces it.

## Reaming and boring: `Reaming`

Required: `centers_mm`, `pilot_diameter_mm`, `depth_z_mm`, `clearance_z_mm`,
`retract_feed_mm_min`.
The usual G85 cycle: feed from the R plane (`feed_z_mm`) down to
`depth_z_mm`, then `retract_feed_mm_min` back out. The reamer or boring bar is
modeled as a flat cutter of its diameter (not center-cutting); the stock must
show each pilot hole open below the depth first, or the operation stops with an
error.

| Settings | Cycle | At depth |
| --- | --- | --- |
| default | `G85` | feed back out |
| `dwell_s` | `G89` | dwell, feed back out |
| `spindle_stop=True` | `G86` | stop the spindle, rapid out, restart it |
| `fine_bore=FineBore(shift_mm, edge_angle_deg)` | `G76` | (dwell), oriented spindle stop, shift away from the wall, rapid out, shift back, restart |

`canned_cycle=True` runs each hole from the R plane as the controller's
cycle (the R plane is then also the height between holes, so `feed_z_mm` must
equal `retract_z_mm`; it feeds out at `feed_mm_min`), written as one block per
hole where the machine declares it and as explicit moves elsewhere.

`ordering=HoleOrdering(machine, max_work)` (#31) makes the holes in a bounded
shorter order, by the same routing as `Drilling`'s (see its section): from the
machine's declared motion policy, within `max_work`, the last given center kept
last. Every hole is reamed as before and checked as before; only the order and
the travel between holes change. The report's `ordering` gives the order, the
travel time of the given and the chosen order, and whether the work limit was
reached. Unset, the holes are made in the order given.

### Fine boring

`fine_bore` stops the spindle at depth with the bar's cutting edge pointing
along `edge_angle_deg` (work XY, degrees from +X), moves the bar `shift_mm` the
opposite way so the stopped edge clears the finished wall, rapids out to R,
shifts back over the hole and restarts the spindle. Use a
`camlib.tools.BoringBar(id, diameter=, bar_diameter=, reach=, overall_length=)`:
it is modeled as an insert of the bore diameter on a neck of the bar diameter.
`shift_mm` must leave the bar inside the bore: `shift_mm + bar_diameter/2 <=
diameter/2` (less a small guard). The stock-contact check proves every shift
again: the stopped bar is assumed to lie within its bar diameter except the
cutting edge.

The edge direction is a setup premise. The post compares it with the
machine's `oriented_edge_deg` (where the edge points after the oriented stop)
and refuses a mismatch. Machines without a declared oriented stop cannot post
fine boring. The FANUC example writes `G76` (`fine_bore_edge_deg=`); the
Centroid example writes `M19` and explicit moves (`oriented_edge_deg=`).

## Tapping: `Tapping`

Required: `centers_mm`, `pitch_mm`, `depth_z_mm`, `clearance_z_mm`. Rigid
tapping of drilled holes with a `camlib.tools.Tap(id,
drill_diameter=, thread_length=, overall_length=, shank_diameter=)`. Each hole
is tapped from the R plane (`feed_z_mm`, default the retract height) to
`depth_z_mm` and back at the synchronized feed `pitch_mm` × `spindle_rpm`.

- `hand="right"` (default; a thread is right-hand unless designated LH, ISO
  965-1 / ASME B1.1) turns the spindle clockwise (M3) into the hole;
  `hand="left"` turns it counterclockwise (M4). The controller reverses the
  spindle for the return.
- The post writes one controller cycle per hole and its decoder reads it back
  for checking: `G33.1 Z… K<pitch>` with the default dialect (LinuxCNC),
  or `G84 X… Y… Z… R… F…` followed by `G80` on machines that declare
  `tap_cycle` (the Haas example with `rigid_tapping=True`). Machines that
  declare neither refuse tapping.
- Left-hand taps: `G33.1` under `M4` (LinuxCNC reverses whatever direction
  is running), or `G74 X… Y… Z… R… F…` and `G80` on machines that declare
  `tap_cycle_left` (the FANUC 0i-MB example with `rigid_tapping=True`, or
  `rigid_tapping_m29=True`, which writes `M29 S…` before each cycle).
  Machines with neither refuse a left-hand tap. The decoder reads the hand
  back: `G84` needs the spindle clockwise, `G74` counterclockwise, and the
  decoded spindle direction must match the plan.
- Each hole must already be drilled below the tap depth plus
  `bottom_clearance_mm` (default one pitch: synchronized taps such as G33.1
  overrun while the spindle reverses) in the stock. In a run, thread length,
  upper assembly clearance (neck, shank, holder), `feed_z_mm`, and
  `retract_z_mm` are checked against the remaining stock around the holes and
  tool assembly. The R plane must also be above the tap depth so the
  synchronized stroke starts downward.
- The tap is modeled by its drill diameter, so the stock keeps the thread
  flanks (conservative). Feed limits that would change the synchronized feed
  are refused.
- `retract_z_mm` is the height of the rapid travel between holes (default
  the clearance height). Set at the R plane it saves the climb and descent
  at every hole, and is checked like the R plane against the stock between
  the holes and the whole tool assembly. On the benchmark's two holes under
  a 30 mm clearance height (`tapping-clearance-travel` against
  `tapping-r-plane-travel`): rapid travel 100 to 62 mm, cycle 4.444 to
  3.862 s.
- `peck_mm` (#32, unset by default) taps each hole in steps that deep,
  counted from the stock top around the hole, for a deep thread whose chips
  must come out. Every peck is a whole synchronized stroke from the R plane
  and back to it, so the chips leave with the tap; the next stroke re-enters
  the thread already cut and goes one peck deeper, and the last goes to
  `depth_z_mm`. The report gives `peck_mm` and `strokes`.
  - The tap must re-enter its own thread, so the strokes are written only
    for a controller documented to start every synchronized tapping move at
    the same spindle position. LinuxCNC does: "Spindle-synchronized motions
    wait for spindle index, so multiple passes line up"
    ([G-code reference, G33.1 Rigid Tapping](https://linuxcnc.org/docs/html/gcode/g-code.html)).
    The post writes one `G33.1` for each stroke, and the decoder reads each
    back.
  - A machine that taps with a canned cycle (`tap_cycle`, `G84`/`G74`)
    refuses `peck_mm` by name: nothing it declares says a second cycle in
    the same hole starts in phase with the first.
  - It takes longer, as any peck does: 3.533 to 6.813 s on the benchmark's
    two holes with 2 mm pecks (`tapping` against `tapping-peck`).

## Thread milling: `ThreadMilling`

Required: `centers_mm`, `internal`, `diameter_mm`, `start_diameter_mm`,
`pitch_mm`, `top_z_mm`, `bottom_z_mm`, `clearance_z_mm`. Helical thread
milling with a single-profile thread mill (`camlib.tools.ThreadMill(id,
diameter=, tooth_height=, neck_diameter=, neck_length=, overall_length=)`):

- `diameter_mm` is the final diameter of the tooth tip: the major diameter of
  an internal thread, the minor diameter of an external one (for ISO metric
  external threads, major − 1.2269 × pitch). `start_diameter_mm` is the
  drilled hole or the boss.
- One helical turn per pitch between `bottom_z_mm` and `top_z_mm` (tool tip),
  entered and left on tangent semicircles: from the hole center, or from
  outside the boss.
- `right_hand` (default) and `climb` (default) set the direction, as usual
  for a clockwise spindle: climb milling a right-hand thread runs
  counter-clockwise and bottom-up in a hole, clockwise and top-down around a
  boss.
- `radial_passes` splits the thread depth into equal steps; `spring_passes`
  repeat the final pass.
- `radial_schedule="constant_area"` (#33; `"equal"` is the default) takes
  pass k of n to the depth times the square root of k / n instead. A V
  thread's section grows with the square of its depth, so n equal steps
  remove 1, 3, 5, ... parts of it and the last pass is the heaviest;
  constant-area passes each remove the same section, as single-point
  threading's passes do (`TurnThread`). The report's `pass_area_spread` is
  the largest pass's section over the smallest's: 2n - 1 for equal steps, 1
  for constant area. The turns and heights are the same; only the radii of
  the passes before the last change.
- `full_profile=True` (#33) is for a full-profile (multi-tooth) thread mill,
  a `ThreadMill` whose `tooth_height` is the length its teeth cover. Its
  teeth, one pitch apart, cut the whole thread in one helical turn that
  climbs one pitch from `bottom_z_mm`, instead of one turn for every pitch
  of the length. The cutting length must reach from `bottom_z_mm` to
  `top_z_mm`, and the thread must be at least one pitch long; otherwise the
  operation is refused with those numbers. The stock shows the teeth's
  envelope (one cylinder over the cutting length), as it shows a single
  tooth's. On the benchmark's M14 x 1.5 thread, 4.5 mm long in two passes
  (`thread-milling` against `thread-milling-full-profile`): helical turns 6
  to 2, cycle 28.139 to 15.443 s.

Before the tool goes down, the current stock must show the descent column
open down to the start depth (the hole drilled, or the space beside the
boss cleared); otherwise the operation stops with an error. The neck must
clear the thread crests. The stock model shows the swept tooth: below
material that stays above it (the groove), the top height is unchanged.
If the shared undercut-neck check refuses a move, its diagnostic gives the
neck radius, stock cell half-diagonal, path error and conservative clearance
lower bound at the failing cell. A positive cell-centre clearance also gives
the strict square-cell size threshold at that centre. This is a local
resolution hint, not the exact wall clearance or a guarantee for a new grid:
rerun from the original stock at the finer resolution and check every move.
If the current centre has no positive clearance bound, no local cell-size
threshold is given. New stock bounds may still resolve that uncertain cell.
`feed_mm_min` is the feed at the tool center; the cutting edge moves faster
inside a hole (by diameter / (diameter − tool diameter)).
