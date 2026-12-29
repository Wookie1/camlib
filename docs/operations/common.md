# Settings every operation shares

[All operations](../operations.md) · the parameters, limits, entries and depth rules that more than one
operation follows. An operation's own page says what it adds.

- [Common parameters](#common-parameters): heights, feeds, registers, retracts.
- [Machining limits](#machining-limits-avoid-areas-and-containment): keep off a clamp, stay inside a region.
- [Deeper than the flutes](#deeper-than-the-flutes): when a deep wall is admitted, and typed reach refusals.
- [Ramp entry](#ramp-entry-rampentry): what `RampEntry` does in each operation.
- [Surface mesh inputs](#surface-mesh-inputs): what a `SurfaceMesh` must state.

## Common parameters

Every cutting operation has these. Cutting data (feeds, spindle speed and
coolant) and the tool's T and H numbers depend on the tool, material and
machine, so they have no defaults: pass them as keyword arguments.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `id` | (required) | Unique name in the setup |
| `tool` | (required) | A `ToolAssembly` from the setup's tool list |
| `clearance_z_mm` | (required) | Safe height above everything, clamps included |
| `feed_mm_min` | (required) | Cutting feed |
| `plunge_mm_min` | (required) | Vertical entry feed (not on every operation) |
| `tolerance_mm` | 0.00001 | Numerical geometry tolerance (not a machining accuracy) |
| `spindle_rpm` | (required) | Spindle speed |
| `coolant` | (required) | `"flood"`, `"mist"` or `"off"` |
| `tool_number` | (required) | T number written to the program |
| `length_register` | (required) | H (tool length offset) register |
| `work_offset` | 1 | 1..9 → G54..G59.x |
| `retract_z_mm` | `clearance_z_mm` | Rapid travel height between passes. For [holes](holes.md#the-r-plane) it is the R plane, and left out it is a millimetre above the stock |
| `feed_z_mm` | `retract_z_mm` | Rapid descent stops here and plunge feed begins; leaving a pass, feed changes to rapid here. Adaptive clearing goes on at a rapid where the cuts are proven to have emptied the column, to as near what is left as this height is to the stock's top (`rapid_descent_clearance_mm`) |
| `boundary_tolerance_mm` | 0.01 | Allowed construction error of offset boundaries (Contour, Chamfer, Deburr, Bore, TrochoidalSlot, ThermalCut, BevelCut) |
| `reverse` | off | Run the passes the other way: Facing and Parallel start each pass from the opposite end, Waterline cuts its contours the other way (`None` = from `cutting_sense`), Contour/Chamfer (`None` = from `cutting_sense`) reverse the loop direction |
| `one_way` | off | Parallel: cut every row in the same direction instead of alternating (see [Parallel finishing](surface-finishing.md#parallel-finishing-parallel)); Facing has `mode="one_way"` |

Heights follow the usual CAM convention: an operation starts and ends at
`clearance_z_mm`, travels between passes at `retract_z_mm`, and descends at
rapid only to `feed_z_mm`. Required order: stock top < `feed_z_mm` ≤
`retract_z_mm` ≤ `clearance_z_mm`; since the stock only loses material, rapids
at these heights cannot touch stock. `Undercut`, `SuppliedToolpath` and the
operations whose tool leans or goes round the part do not take `retract_z_mm` and
`feed_z_mm`, and refuse them.

### Retracts

Straight-up retracts out of a cut are rapids by default, as commercial CAM
does. The engine converts a retract only when the stock proves it clear: it
starts exactly where the last cut left the tool, so that pose is already empty,
and the stock has no overhangs, so everything above it is empty too. Any other
retract stays at feed; after an undercut (a necked tool under a ledge) the
proof no longer applies and retracts stay fed. A retract also stays at feed
when the stock's whole-cell bounds alone do not show it clear: some cell
within reach of the tool stands above it where it starts (#430). That is the
case beside a wall the cutter has just cut, such as the end of a pocket's
wall loop or of an adaptive wall pass. The cutter stops short of the wall, so
the cells along it keep the wall's height. A check without the cut history
reads only those bounds: the machine check of an independent-axis rapid (G0
with each axis on its own) could not decide such a lift, and the program
could not be released. The operation then splits the lift (#441): it feeds
until the tool's lowest point is at the highest whole-cell stock bound within
reach of any part of the tool (holder included), and lifts from there to
`feed_z_mm` as a second retract. That one starts above every cell within
reach, so it becomes a rapid, and the machine check decides it. Where the
stock within reach stands at or above `feed_z_mm`, the whole lift stays at
feed. The stock-contact check, when configured, verifies each rapid again.
`Setup(rapid_retracts=False)` keeps every retract at feed, in one move.

### Tools that lean or go round the part

A tool that leans or goes round the part leaves along its own axis: `Wrap`,
`RotaryRoughing`, `RotaryFinishing`, `Swarf`, `MultiaxisFinish` and
`MultiaxisContour`. What stands above it that way, the rays of the
`DexelStockSpec` stock decide. The tool feeds until they show the rest of the
way clear for the whole assembly and one stock cell further, and goes on at
rapid; where they show all of it clear, all of it is a rapid. Under stock that
stands over it (a wide cutter under a ledge) it stays at feed. So does a lift
that ends within two cells of where it comes clear, and one that is not known to
run in a straight line: in a head that swivels, the way out moves two or three
axes, and unless the `crash_model` says `rapid_mode="linear"` each may run at
its own rate. On rotary tables the tool leaves by one axis. The way down to the
work is a rapid only to the feed height, as above; `RotaryRoughing` and the
five-axis passes come nearer where the stock lets them.

## Machining limits: avoid areas and containment

Any operation can be limited to where it may cut:

```python
from camlib import AvoidArea, Limits, OperationNode, Setup

clamp = AvoidArea(clamp_footprint, top_z_mm=18)        # a PlanarRegion and its top
setup = Setup("top", stock, tools, (OperationNode(pocket), OperationNode(finish,
              limits=Limits(contain=window))), initial_position_mm, avoid=(clamp,))
```

- **Avoid areas** (`Setup(avoid=...)` for every operation, or per operation)
  keep the whole cutter out of the area's footprint while its tip is below the
  area's top: clamps, fixtures, features to leave alone.
- **Containment** (`contain=`) keeps the whole cutter inside a region while it
  cuts.

How each operation honours them:

| Operation | Behaviour |
| --- | --- |
| Pocket, adaptive, roughing | The region to clear becomes (region ∩ containment) − avoid areas, so the planner routes around them; a 0.02 mm clearance is kept from their edges |
| Facing | Limits that cannot reach the facing are left out and the native facing runs, move for move: avoid areas whose top is at or below `floor_z_mm`, and any limits every native move is proven clear of (setup jaws beside the stock, say). Limits that reach it keep the facing's own rows and stop each where the limits stop the cutter, link them at depth where a proven link exists, and finish with one climb pass along each limit's edge; every entry is a plunge with the whole cutter `entry_air_gap_mm` clear of the stock (a stretch no such entry or link reaches is refused, never plunged into). See [Facing round limits](facing-and-pockets.md#facing-round-limits). Choose an explicit X or Y axis and zigzag mode. |
| Contour, chamfer, trace | Blocked stretches of a loop are lifted over (to the highest avoid top, at least the retract height); blocked starts, leads and entries are refused, as is lifting with wear compensation |
| Parallel and its patterns, waterline, flat areas | Pass stretches whose cutter is not proven inside the limits are left out; the rest is cut as separate runs. Parallel and its patterns take [`contain_by`](surface-finishing.md#what-a-containment-holds-in-contain_by) |
| Drilling, bore, reaming, tapping, thread milling, slots | A hole or slot whose footprint enters an avoid area or leaves the containment is refused, naming it |

A waterline under a containment contours its levels on the part of the surface
the containment can reach (#669, #784): the surface cut to the containment's
box, grown by more than the cutter's contour reach and error budget (twice the
inflated radius plus shadow, envelope and contour error for flat and bull-nose
cutters, so narrow gaps overlapping the containment keep both walls), so a
small feature on a large plate is not paid for by the plate's rim and its other
features at every level. Inside the containment the level is the same one; its
polyline can differ within `contour_error_mm` from the one the whole surface
gives. Every move is proven inside the limits. A ball's moves are also proven
against the whole surface; a flat or bull-nose level is clear of it by how its
outline is built, and the window is wide enough for that outline to be the whole
surface's. For those cutters `unreached_material` reports only gaps overlapping
the containment. The operation's report says so: `contour_window`
(`xy_mm`, and `facets` of `surface_facets`). A surface wholly inside the window
is contoured as before.

Every rapid and link is checked against the avoid areas; one that passes
through an area below its top is refused (raise the clearance or retract
height). Each check is a proof: samples must clear by at least half their
spacing, so nothing between samples can touch.

## Deeper than the flutes

`Pocket`, `RestPocket`, `Contour`, `TrochoidalSlot`, `Bore`, `Facing`, `Trace`
and `Flat` go deeper than the cutter's cutting length (#727) where every level
cuts within it and what is over the flutes is clear: 24 mm in levels of 8 under
flutes of 10, with a shank as wide as the cutter or a slimmer neck. (Roughing's
layers, `AdaptivePocket`, `Parallel` and `Waterline` have their own words on it.)

- Every feed move is checked against the stock as it is then, before it is
  handed out: at the move's lowest tip, no stock may stand higher than the
  flutes reach within the cutter's radius, nor under the neck, the shank or a
  holder section. It is the check [Parallel](surface-finishing.md#parallel-finishing-parallel)
  makes, whole stock cells first and then the proof by the committed passes
  described under [3D roughing](roughing.md#3d-roughing-roughing-restroughing): a part over
  the flutes may pass exactly where the cutter has been, and nowhere else. The
  report's `reach_proof` says it is in force.
- Where a move runs along a path cut before, it is judged point by point (#732):
  at each point against the height that pass had there, whether it was level,
  went up over a tab or came down a ramp, and whichever part of a corner's arc
  it was. So tabs of any height are cut round in levels up to the flutes'
  length.
- `stepdown_mm` is at most the cutting length; more is refused before any
  motion. At levels as deep as the flutes are long, the shank or neck starts
  exactly on the floor the level above left, or at the stock's top, and is
  proven there. Only what is no wider than the cutter and starts where the
  flutes end may: a holder, or a shank wider than the cutter, has a face that
  would rub, and must stay clear. (The same in `Roughing` and
  `AdaptivePocket`.)
- A pass cuts what stands beside the whole tool, also where it takes only the
  allowance other passes left: one finishing pass at full depth along a wall
  higher than the flutes would leave the allowance above them, or rub it off
  with the shank. Finish such a wall in levels.
- The first move that would meet stock is refused with a typed reach refusal
  naming the operation, the part (the flutes, the neck, the shank or the
  holder section), the move, the stock cell in the way and how high it stands.
  The moves before it have run; the run stops there and no program is written.
  Use a longer stickout or a slimmer holder for a holder that would meet the
  stock's top, and a smaller `stepdown_mm`, longer flutes or a neck otherwise.
- A ball, a bull nose or a chamfer cutter (`Trace`) has its full width only from
  some height over its tip: the ball's radius, the corner radius, the length of
  the cone. Beside each of its passes stock stands that high over the floor it
  cut, and the next level finds it beside the whole tool. So a level may be as
  deep as the flutes less that height: 6 mm for an 8 mm ball with flutes of 10. A
  deeper one meets that corner with the shank or neck, or leaves it hanging, and
  is refused; the message says how deep a level may be.
- The proof reads the passes made in this run, along the tool's axis; in a job
  on one solid stock those of the setup, whichever way it is tilted (#735), and
  of earlier setups that looked along the same axis (#736), whatever their
  origin or their turn about it, so every side may be roughed first and
  finished after. Where the tool turns
  with the part (wrapped work, `RotaryRoughing`, and on a lathe the face by C
  and X, the diameter by C and Z), the passes made about the same line are read
  the same way: a level follows the one above in the joints' own coordinates
  (#739). In a mill-turn job every operation knows what the ones before it
  emptied from the same side. Of what was cut otherwise (before the job began, or from
  another side) only whole stock cells tell: a wall
  in a cell that is partly cut counts at its full height, and so does what
  another setup left hanging over an empty place. Of sloped passes and those of rounded cutters it reads only the
  path itself: a move that crosses from one to another beside them is judged by
  the whole cells there.
- Indexable cutters keep the limits their maker declares
  ([indexable geometry](../indexable-geometry.md)).

A depth the flutes reach is planned without any of this, as before.

**Reach refusals are typed.** When a tool cannot reach the depth an operation
needs, the run raises `camlib.simulation.ReachRefused` (a `SimulationError`)
whose `refusal` is a `ReachRefusal`: `operation`, `tool`, `limit`
(`"cutting_length"`, `"neck"`, `"shank"` or `"holder"`, with
`holder_section`), `depth_needed_mm`, `depth_available_mm`, `top_z_mm` (the
material top the depth is measured from: the operation's top, or the
obstruction's) and `z_mm` (the lowest tip Z needed); `depth_needed_mm =
top_z_mm - z_mm`. Drilling, chamfer, adaptive pocket and roughing layers
refuse their cutting-length depth this way, and pockets the neck, shank and
holder sections that stock beside a low region would meet. The operations under
[Deeper than the flutes](#deeper-than-the-flutes) refuse levels as deep as the
flutes, and then the move whose flutes, neck, shank or holder would meet stock.
Parallel finishing and waterline, when the remaining stock
stands taller than the flutes, refuse a feed move whose neck, shank or holder
section would meet that stock the same way (`z_mm` is the tip height the
obstruction was judged at: the move's lowest tip, or for a straight move the
lowest tip along the stretch of it within reach of the obstruction; the
message gives the obstruction's stock cell, which may hold the part itself:
the stock model does not tell remaining stock from the part). In Rust, `camlib::reach::ReachRefusal::parse` reads it from
the error text.

## Ramp entry: `RampEntry`

`RampEntry(angle_deg, min_length_mm=None, feed_mm_min=None)` enters by
descending along the pass the tool is about to cut, never steeper than
`angle_deg` to the XY plane, at the entry feed (`feed_mm_min`, default the
operation's `plunge_mm_min`). The pass is then cut at full depth, which removes
the sloped floor the ramp left. `angle_deg` is a fact about the tool and
material, so there is no default.

References:

- FreeCAD CAM's Ramp Entry dressup
  ([`Path/Dressup/Gui/RampEntry.py`](https://github.com/FreeCAD/FreeCAD/blob/9623213a59dd3cda20fb573f8295691af23b6b68/src/Mod/CAM/Path/Dressup/Gui/RampEntry.py),
  generator
  [`Path/Base/Generator/ramp_entry.py`](https://github.com/FreeCAD/FreeCAD/blob/9623213a59dd3cda20fb573f8295691af23b6b68/src/Mod/CAM/Path/Base/Generator/ramp_entry.py)):
  a plunge is replaced by a descent along "the path that comes after the
  plunge" over the XY length `plungelen / tan(angle)`. The pocket's one-leg
  ramp is its "Ramp Method 2" ("Travel at start depth along the path, for a
  distance required", then "Ramp backwards along the path at rampangle,
  arriving exactly at the bottom of the plunge"). On a path shorter than that
  length its ramp helper turns round at the end of the path and keeps
  descending ("going back-and-forth"), which is the pocket's zigzag. On a
  closed path its "Helix like path" method descends in whole loops,
  `max(ceil(height / pitch), ceil(height / length / tan(angle)))` of them
  (`pitch`: "Maximum height for each helix turn"), which is the contour's ramp
  with `stepdown_mm` as the pitch.
- Autodesk Fusion,
  [2D Pocket reference](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUID67DC60DE-EE42-4BC4-B50D-B28D938D146E.htm)
  and
  [2D Contour reference](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUID75B6821B-DE26-4E3B-AF10-4A54131CD9E4.htm):
  "Ramp Type" (Zig-Zag, Profile, Helix, Plunge, ...), "Ramping Angle (deg):
  Specifies the maximum ramping angle of the helix during the cut", and
  "Maximum Ramp Stepdown: Specifies the maximum stepdown per revolution on the
  ramping profile. This parameter allows the tool load to be constrained when
  doing full-width cuts during ramping."

Differences from FreeCAD, on purpose: camlib's zigzag gives every leg the whole
path at one equal slope (shallower than the angle) so the last leg ends at the
start of the cut, where FreeCAD keeps the angle and returns to the start at
depth; and camlib never leaves a plunge where no ramp fits (FreeCAD logs "plunge
will remain as such"): it refuses.

- **`Pocket`**: every descent into a level is a ramp (the first pass of the
  level, and every pass reached by a retract rather than a short link at depth).
  The ramp runs along that pass and the passes continuing it without a gap
  (lines, and arcs as helical arcs), and ends at the start of the pass. When
  the path is at least depth / tan(angle) long it is one leg at exactly the
  angle; when it is shorter the tool zigzags back and forth over the whole
  path, every leg at the same, shallower slope.
- **`min_length_mm`** is the shortest span the tool may reverse a ramp on. It
  has no default: neither reference defines one, and camlib assumes no cutting
  data. A one-leg ramp never reverses and does not need it; a pocket where a
  ramp has to reverse is refused until it is declared, and refused where the
  pass is shorter than declared.
- The first level's ramp starts at the pocket top. Each later one starts 0.01
  mm above the level before, at a point of the path that level has cut, and
  the planner requires the simulated stock to show that path cut before it
  descends straight to the start: the straight descent is through air, and
  every move below it is a ramp. The same holds on stock earlier operations
  have cut, and for a pocket whose `top_z_mm` is below the stock top.
- **`Contour`**: each loop is cut in one continuous descent instead of a pass
  per level. The tool comes down to the stock top at the lead-in point, leads
  in there, descends around the closed loop in whole laps to the floor (as many
  as keep the slope within the angle and each lap within `stepdown_mm`), then
  cuts one lap flat at the floor before the lead-out. A closed loop needs no
  reversal, so `min_length_mm` does not apply, and the tool never comes
  straight down into material. With `compensation="wear"` G41/G42 goes on over
  the lead-in at the stock top and stays on down the whole descent.
- In `Pocket` and `Contour`, ramp moves are `plunge` moves at the entry feed,
  swept through the stock like any other move.
- The pocket report gives `ramp_entries` and `max_ramp_angle_deg` (the steepest
  ramp made, never above `angle_deg`).
- **`RestPocket`** (`Pocket` with `rest_tolerance_mm`): what a rest pass cuts
  is known only from the stock, so each ramp is planned when its piece is
  about to be cut. It follows that run of leftover pieces only (a
  cutter-centre path proven inside the region), one leg or a zigzag as
  above: the guide beyond it may already be clear, and a ramp over it would
  run through air. It starts at the lowest height at which the committed
  stock proves the whole tool clear along that path (the committed cuts, or
  the stock's whole-cell bounds): the straight descent to it is through
  air, and the ramp starts no higher than the highest material under it. A
  piece whose path is proven clear down to the level is entered straight
  down. Where nothing is proven the ramp starts at the pocket top. Leftover
  pieces are often short (a corner a larger cutter left), so a rest pocket
  usually needs `min_length_mm`.
- **`AdaptivePocket`, and `Roughing` with `AdaptiveClearing`**
  (`path_strategy="engagement_front"`): the entries from air or from stock
  already cleared come first, as without a ramp. Material that is enclosed,
  which a `HelicalEntry` would bore into, is entered by a ramp instead:
  - along the longest straight path through the most open point of that
    material that keeps the cutter inside the region (directions a degree
    apart are tried; the path is then certified exactly against the region),
    no longer than one leg at the angle needs;
  - from the lowest height at which the committed stock proves the whole
    tool clear along the path, so the straight descent is through air and
    the ramp starts no higher than the highest material under its path: a
    level below one already cut starts on that level's floor, not at the
    pocket top (`ramp_clearance_mm` starts it that far higher, as it does a
    helix); a path proven clear to the level gets a straight descent
    (`air_entries`);
  - one leg where the path is long enough, a zigzag over the whole path
    where it is not (needs `min_length_mm`);
  - then one pass along the path flat at depth, which removes the sloped
    floor;
  - with the tool's sections above the flutes (neck, shank, holder) proven
    clear of the stock along the path at depth: above the stock, under no
    stock cell they could meet, or inside what the committed cuts emptied (a
    shank as wide as the cutter in what the levels above cut);
  - in a pocket barely wider than the cutter, what the pass after the ramp
    leaves beside the slot is cut from the slot at depth (a straight descent
    in the slot, proven clear, and a stroke across no longer than the cutter
    radius and four grid cells), not ramped into again through the air the
    slot left (`slot_side_entries`).

  The ramp and that flat pass are a full-width slot. They are entry moves
  (`lead`) at the entry feed, like a helix and the floor circle under it, and
  are **not** bounded by the engagement limit; the level's report counts
  them (`ramp_entries`, `ramp_legs`, `ramp_slot_mm`, `max_ramp_angle_deg`).
  Every cutting pass after them is proven within the limit, starting from
  the slot. A helix cuts less at full width (Sandvik, same page: "Circular
  ramping is always preferred to linear ramping (full slotting)"), so use a
  ramp where a helix does not fit: a pocket barely wider than the cutter. In
  Fusion's
  [2D Adaptive Clearing](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUIDA73542E9-ED9C-4BD9-A87D-3A0ECA8BEB41.htm)
  the "Ramp Type" ("Specifies how the cutter moves down for each depth
  cut") likewise offers "Zig-Zag" beside "Helix".

### Decisions

Decisions (#219), with the reason:

- **A ramp entry does not lift the need for a center-cutting cutter**, on
  `Pocket` or anywhere else. No move of a ramped pocket comes straight down
  into material, but every ramp ends by turning back along the slope it has
  just cut: the flat pass after it, and each reversal of a zigzag. Sandvik
  Coromant,
  [Ramping: two axis linear and circular](https://www.sandvik.coromant.com/en-gb/knowledge/milling/milling-holes-cavities-pockets/ramping):
  "When feeding the cutter at the maximum ramping angle, it must be lifted
  distance h before changing direction. This prevents damage to the central
  part of the cutter body." That distance belongs to the cutter, and camlib
  has no data for it and assumes none. A flat cutter with
  `center_cutting=False` is refused with a `RampEntry` as it is without one,
  and the message says why.
- **`Roughing` with `OffsetClearing` or `RasterClearing` refuses a ramp
  entry.** Their layers are pockets open to the stock's edge: they enter at
  fitted places (beside the stock, or on a helix) that the order and the
  links of their passes are built on. A ramp along each pass has no such
  place, and it would ramp through the air beside the stock and through the
  air the layers above have cut (a layer's pocket starts at the stock top
  while the flutes span it). Use `AdaptiveClearing` for a ramp.
- **A `Contour` ramp with holding tabs stays refused.** A tab is a lift whose
  far side comes back down into the uncut loop at the tab's own slope (45
  degrees for a triangle, straight down for a rectangle). A tool that needs a
  ramp entry has a ramping limit, and those descents would break it; a tab
  with sides at the ramp angle would be far longer than its width (a 3 mm high
  tab at 3 degrees: 57 mm a side). The same holds for limits that block part
  of a loop.

### What is refused

Refused, before any motion:

- A pocket pass the ramp has to reverse on, with `min_length_mm` not set or
  larger than the pass. camlib does not plunge instead: the message names the
  pocket, the place and the level. A smaller angle does not help; use
  `HelicalEntry`, `entry=None` (plunge), a smaller cutter, or declare
  `min_length_mm` for the tool.
- More than 1000 zigzag legs or laps (an angle far too small for the path).
- A `RampEntry` with a monolithic cutter that is not center cutting, or an
  indexable mill whose `max_ramp_angle_deg` is zero or below the requested
  angle (see the decisions above).
- `RampEntry` on a `Contour` with holding tabs, or with limits that block part
  of a loop: the tool comes back down from a tab or a lift steeper than the
  ramp angle. A `Contour` accepts no other entry type.
- `RampEntry` on `Roughing` with offset or raster clearing (see the
  decisions above).

Refused while running (the run stops and no program is written):

- A rest piece, or enclosed material in adaptive clearing, where no ramp
  fits: the path is shorter than the ramp needs and `min_length_mm` is not
  set, or is longer than the path; or, in adaptive clearing, the tool above
  its flutes is not proven clear along the path. The message names the place
  and the level. These cannot be refused earlier: where they are depends on
  the stock the run has cut by then.
- As a planner defect, should it ever happen: a `Pocket` ramp whose start the
  simulated stock does not show cut by the level above. The planner stops
  rather than descend straight into material.

## Surface mesh inputs

Every operation taking a `SurfaceMesh` (roughing, deburr, flat, parallel,
waterline, steep-and-shallow and the other surface finishing strategies)
requires version 1, millimetres, at least one nondegenerate triangle, and a
finite `surface_error_mm` in **0–0.1 mm, inclusive**. This is the caller's
asserted bound on the mesh's error from the intended surface; 0 means the
facets themselves are authoritative. If the bound exceeds 0.1 mm, supply a
finer mesh with a justified bound; do not reduce the stated error without
improving the mesh. Python checks this range at construction, and the engine
checks it for every mesh input. Preparation errors name the failed check.
