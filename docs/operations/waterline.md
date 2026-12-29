# Waterline finishing

[All operations](../operations.md) · contours at constant height, for steep walls. Pair it with rows or a
spiral on the shallow part with
[`steep_and_shallow`](surface-finishing.md#slope-limits-and-steep-and-shallow).

## Waterline finishing: `Waterline`

Required: `surface`, `floor_z_mm`, `top_z_mm`, `bottom_z_mm`, `stepdown_mm`,
`clearance_z_mm`. Ball end mill contours at constant Z, the complement of
parallel finishing on steep walls. `floor_z_mm` is the machining base, as for
the drop-cutter operations: what the surface has below it is cut away at the
floor and the base plane stands for it, so a part on a block may be given
with the floor at the block's top (the floor `steep_and_shallow` hands to
both of its operations). No level is cut below the floor. A flat end mill's contours are the exact
offset of the part's outline above each level; a bull nose's are built the
same way in thin bands over its corner height, never closer than allowed.
Each band is grown by the largest reach of the corner in it, a few hundredths
of the corner radius more than its least; and it takes the part's outline at
its own lowest height, so on a sloping wall it also stands off by what the
wall moves over the band's height. The bands thin towards the tip, where the
reach changes fastest, and none is taller than twice `contour_error_mm`
(#46), so on a 45 degree wall that is 0.02 mm at the default (measured on a
45 degree cone with a 1 mm corner: 0.06 mm in plan with the stated mesh and
shadow errors of 0.02 mm each, the safety margin and the contour error; 0.1
to 0.14 mm with 24 bands alone). A level's time is its bands': a smaller
contour error costs more of it.

A level round a curved wall follows the mesh's facets: a short line and a
tiny arc for each, in every band, thousands of strokes a loop. Where joining
them at least halves a level's strokes, the level is grown by half of
`contour_error_mm` and its runs of short strokes are joined within the other
half (#46): the tool is never closer to the part than on the exact loops, and
at most the contour error farther. A stretch of four or more of their
vertices that lies on one arc within that half, both ways, is cut as that arc
(#23), up to half a turn; what no arc takes is cut in straight strokes. How
far an arc reaches depends on the mesh: where the facets stand further off
the wall's own circle than the error an arc may take, an arc spans a few
facets. Arcs that are not tiny (a prismatic corner's) stay arcs, and a level
of few strokes is cut on its exact loops, unmoved. The report's
`joined_levels` counts the levels joined.

### Direction

Direction: `cutting_sense` is `"climb"` (the default) or `"conventional"`
milling with a clockwise spindle, round bosses and inside cavities alike. It
sets the engine's `reverse` (`True` runs every contour with the part on the
right of the travel: climb); a program that states `reverse` keeps it, and one
that states both must agree. Before #618 a program that stated neither was
conventional.

### What a containment holds in: `contain_by`

`contain_by` (#618) says what a containment holds in, for every cutting move
of the level: contours, ramps and leads. `"cutter"`, the default, keeps the
whole cutter inside; `"center"` keeps the tool centre inside, proven at the
sample spacing as the cutter is. Parallel's `"contact"` is refused here, and so
is `contain_by` with no containment. Avoid areas always keep the whole cutter
out.

### Stepdown from the finish wanted: `scallop_height_mm`

`scallop_height_mm` (#618) sets the stepdown from the finish wanted on vertical
walls, in place of `stepdown_mm` (leave that 0). Levels a spacing `s` apart
leave a cusp `rc - sqrt(rc^2 - (s/2)^2)` on a vertical wall, with `rc` the
ball's radius or the bull nose's corner radius: the same formula as Parallel's
`scallop_height_mm`. Shallower slopes then get the in-between levels below.
Flat end mills are refused. The report gives `scallop_height_mm` and the
`scallop_stepdown_mm` it set.

### Floor stock apart from wall stock: `axial_stock_to_leave_mm`

`axial_stock_to_leave_mm` (#639) sets the floor stock apart from the walls'
(`stock_to_leave_mm` is then the walls'). Unset, it follows
`stock_to_leave_mm` and the toolpath is unchanged. The tool is offset by the
radial stock sideways and the axial stock downwards:

- A ball's level at tip height z traces the contour of the part offset by the
  radial stock at z − (axial − radial). Every part-clearance proof (contours,
  entries, links, ramps, in-between levels) runs at that height, so the cut is
  the proven path translated by the difference. A vertical wall keeps the
  radial stock, a floor the axial, and a plane at angle θ from the floor
  radial + (axial − radial)·cos θ. The level on a face (the foot level) moves
  by the same difference. A centre moved by d is at most d nearer the part, so
  with less axial than radial stock every cut still keeps the axial stock.
- Flat and bull-nose levels grow the radius and corner by the radial stock and
  lift the tip by the axial stock.
- Both stocks must lie in 0..radius, and the clearance height must clear the
  stock top by the larger. The report gives `axial_stock_to_leave_mm` when it
  differs.

### What a level goes round

The outline a flat or bull-nose level is offset from is the part's shadow at or above the level, the same conservative
region 3D roughing protects its layers with and
[`silhouette_region`](contours-and-slots.md#a-mesh-parts-outline-enginesilhouette_region) returns: facets are
taken from the level less `surface_error_mm` and a numerical reserve
(33 × `tolerance_mm`), facets seen edge-on (vertical walls) are enclosed in a
box of 32 × `tolerance_mm` rather than dropped, and a mesh whose facets the
planar kernel cannot join is refused. The contour is offset from it by the
cutter radius, `stock_to_leave_mm`, `safety_margin_mm` and the shadow's stated
error (its `boundary_error_mm`: the mesh's `surface_error_mm` plus at most
about 80 × `tolerance_mm`, under 0.001 mm at the default tolerance); the
report's `shadow_error_mm` is the largest such error over the levels cut.
A shadow joined from many facets has notches far below the tolerance along
its outline (a round top's ring holds hundreds of reflex vertices within a
micron of its hull), and growing such a ring exactly can leave a boundary
that backtracks. Before it is grown, its outer ring is therefore replaced by
its convex hull wherever the hull lies within 0.002 mm of it (as `Flat` does):
the hull contains the shadow, so the contour only moves away from the part,
by at most that bound (it can leave that much more stock beside a nearly
round outline; it is not an error toward the part, so `shadow_error_mm` does
not include it). If a level's region
still cannot be built, the operation is refused naming that level's Z and
what to change, never with the kernel's vertex list.

A level's contour that lies wholly outside the original stock finishes
nothing: it goes round a wall that is the stock's own face, or along the top
edge of one. Every stroke of it must be further from the stock's rectangle
(exact distance) than the cutter radius plus `tolerance_mm`; for a ball whose
centre stands `dz` above the stock top, than `sqrt((r + tolerance_mm)^2 - dz^2)`
(the ball then misses the stock box in 3D). It is left out and counted in the report's
`outside_stock_loops` (#613); `omit_empty_cuts=False` keeps every contour.

A gap of the part narrower than the cutter (a slot, a notch: narrower than
twice the offset) is closed by the grown shadow, so the level passes over it
and leaves the material in it (#568). Every level measures, for each band
of the cutter (one for a flat end mill, the corner's bands for a bull
nose), the stretches of the shadow's outline farther from that band's own
contour than its offset, beyond the rounding of inside corners every cutter
keeps (the measure `Contour` uses, #545), and lists each gap once in the
report's `unreached_material`, with a `CamWarning`: a box holding it, how
wide the material in it is and its plan area (bounds, counted on a grid
whose cells each hold the test with their half diagonal), how far it
reaches beyond the clearance, and the levels it was found at. Stretches of
one gap (its two walls, or it at other levels) come within the cutter's
diameter of each other and are one entry. The toolpath does not change.

### Path options

`simplify` (default on) removes contour points that are not needed within
`contour_error_mm`; `reverse` cuts the contours the other way;
`safety_margin_mm` and `stock_to_leave_mm` work as for `Parallel`.

### Order and links

Ball end mills cut one island at a time, top to bottom (#46). Every level is
contoured first; its contours (and the runs the in-between levels, slope or
region limits keep) are grouped into stacks: going down, a contour joins the
stack whose contour at that stack's latest level it overlaps (islands grow
downward, holes shrink), a contour overlapping none starts a stack, and one
overlapping several merges them into a new stack cut after them. The tool
finishes a stack before moving to the nearest next one. Where cutting a stack
top to bottom would make a move fail the neck, shank or holder reach check
against the live stock - typically a neighbour's uncut stock the shank would
meet - that stack is deferred and finished last, level by level; the report's
`stacks` and `stacks_level_ordered` count them. No check is relaxed to keep
an order.

Within a stack, a closed loop below a closed loop is reached without a
retract: a short link at the upper level to the nearest point of the lower
loop, a ramp down along that loop to its level, then the whole loop cut flat
from where the ramp ends, so the flat lap passes over the entire ramp again.
The ramp is never steeper than the ramp angle: the level gap over the
tangent of the angle along the loop, and where one lap is too short for
that, as many whole laps as the angle needs, each descending an equal share
(refused by name past 1000 laps). The split onto a loop vertex only ever
lengthens a ramp. Without an `entry` the angle is 3 degrees. Descending moves
use the declared plunge feed unless `RampEntry` supplies its own feed. On an
open run, a declared `min_length_mm` is the minimum travel before reversal.
The link, ramp and loop must all clear the part. Each link's maximum stock
depth over the whole swept cutter is bounded by the larger of the level gap
and the stock the finishing lap is guaranteed to meet at its arrival point,
within the operation tolerance. The planner enters the loop separately when
the live stock bounds cannot establish that limit. The report's `ramp_links` counts the linked levels.

Open runs (the parts of a contour slope or region limits keep) are linked the
same way: from the end of the run just cut to the start of the next one, at
the upper level, then down along the run at the ramp angle to half the level
gap and back to its start (more such passes where the run is too short for
the angle; no ramp at the same level), then the run cut. Where
the straight link would cross the part (the runs of one wall all run the same
way, so the next starts at the far end), the link goes back along the run just
cut, at its level, to its point nearest the next start, then straight to it.
The same proofs and stock bound apply. In a stack the next piece is the
nearest one that is ready - a piece may go before pieces it is more than two
cutter radii from (bounding boxes), unless one of them is a closed loop - so the
separate walls of one contour are cut one after the other, each top to bottom,
instead of switching walls at every level. On an in-between level under
limits, the fragments the scallop rule keeps within one run the limits allow
are cut as one piece when the gaps between them are under four cutter radii
(the gaps are inside the limits).

A ramp along an open run always reverses, so a run shorter than the declared
`min_length_mm` (the shortest span the tool may reverse a ramp on), or too
short for the angle within 1000 passes, has no ramp along itself (#392). Slope
limits near their threshold leave such runs, fractions of a millimetre long.
A link down onto one is not taken (`links_refused_short_run`); the run is
entered after a retract like any run a link cannot reach, as below.

### How a loop is entered

A loop the tool is not already at - the first of a stack, a run, or a
loop a link could not reach - is entered after a retract, never by coming in
from the side into a full cut and never by plunging into material: a side
entry (a plunge beside the loop, at the nearest point `max(r/2, 1)` mm out and
on up to 4 cutter radii on either side of its tangent, then a horizontal lead
onto it) only where the stock under the ball there is at or below the level
and the whole lead meets no stock above the level - pure air; a closed loop
with no such point beside its start is sampled along its whole length and its
start moves to the first one (`moved_entries`). Otherwise the ball plunges at
the loop start to the lowest height the stock under it there is clear at (at
most the feed height, so in air) and ramps down along the loop to the level at
the ramp angle as above; an open run goes along itself to half the depth and
back to its start, at the same angle - then cuts it (`helical_entries`). An
open run too short for that ramp (see above) ramps the same way along the
level's whole contour instead: from the run's start in the cut direction,
through the run and on along the contour, then back to the start, with every
reversal on at least `min_length_mm` (`contour_ramp_entries`, also counted in
`helical_entries`). This is the ramp along "the path that comes after the
plunge" of FreeCAD's ramp entry dressup, whose back-and-forth method turns
round wherever its path ends; the run is one stretch of that contour, and the
slope or region limits that cut it out choose what is finished, not where the
tool may travel above the level. The ramp stays over the contour at or above
its level and carries the same part-clearance and machining-limit proofs as
every entry, so a region limit the contour leaves refuses it by name. Where
the stock under the ball at the run's start is at or below the level, the
plunge comes straight down in air and no ramp is needed. There is no plunge
into material: a contour too short for the ramp as well is refused, naming
the run, the level and the XY; rough or rest-rough there down to the level, or
declare the steeper angle or smaller `min_length_mm` the tool allows. If no entry exists the
operation is refused, naming the level and the XY: rough or rest-rough there
first. Where an entry reaches its level in stock more than three
`stepdown_mm` deep, or a link more than three `stepdown_mm` beyond the level
gap it descends, the report counts it (`deep_stock_entries`) and the
simulation warns: rough or rest-rough first. A rough in steps up to three
times the finishing stepdown, plus its allowance, leaves no more than that
on a slope and does not warn; a raw blank, or a gap the rough tool could not
reach, does. The `waterline`, `waterline-dense` and
`steep-and-shallow` benchmarks run on blanks roughed to 0.1 to 0.3 mm over
the part.

### Continuous descent: `ramp=True`

`ramp=True` (ramp finishing) cuts each level as one continuous descent along
its contour from the level above, instead of a flat lap and a step down; the
lowest level is then cut once more flat. Each ramp follows a contour proven
clear at its own level and stays above that level, so it cannot gouge. For
ball end mills this is what the linking above already does for every island,
so `ramp=True` changes nothing there; flat and bull-nose end mills keep it. A
run the containment or an avoid area cuts out of a level is not closed, so it
goes down along its beginning and back, at 3 degrees or the `RampEntry`'s angle
and as often as its length needs, and is then cut flat from end to end: the next
level starts over material already gone, not over the wedge a single descent
would leave.

### In-between and foot levels

In-between levels: between two main levels a ball end mill's plan adds
sub-levels where the main levels are too far apart along the surface (on a
slope at contact angle t the passes of levels `stepdown_mm` apart are
`stepdown_mm / sin(t)` apart along it) and halving would lower the scallop by
more than the path tolerance `contour_error_mm` — a level is added only where
it lowers the scallop by more than the tolerance the caller already declares.
The bound is the scallop of a vertical wall at this stepdown plus the
tolerance: `scallop_mm = R - sqrt(R^2 - stepdown_mm^2/4) + contour_error_mm`
(R the ball radius; capped at R when `stepdown_mm^2/4 >= R^2`). The widest
spacing along the surface that keeps that bound is
`D = 2 sqrt(R^2 - (R - scallop_mm)^2)`; sub-levels halve their gap (depth 1,
2, ... while the spacing still exceeds the bound) and keep only the parts of
the parent contour whose greatest contact angle satisfies
`sin(t) < P / D - 1e-9`, with `P` the parent level spacing of that gap (so a
short last gap needs fewer levels), which keeps passes at most `D` apart
along the surface. An exactly vertical wall never gets a sub-level (the 1e-9
tie). Under `slope_from_deg` a part is kept only where its greatest contact
angle is at least that angle, so a sub-level whose bound `P / D - 1e-9` is at
most `sin(slope_from_deg)` keeps nothing and is not planned at all (#398): on
the steep half of `steep_and_shallow` only the shallow depths that can still
cut are contoured (the toolpath is the same; the planning time is not spent
on empty levels). The report's `scallop_levels` counts the sub-levels that cut, and
`scallop_from_deg` is the contact angle below which the bound is NOT claimed
(`asin(min(1, stepdown_mm / (2^K D)))`, K the deepest sub-level); ball end
mills only — flat and bull-nose reports have neither field. The cost: at
coarse stepdowns every wall that is not exactly vertical gets extra levels (a
70-degree flank gets depth-1 levels at the gap midpoints), so cycle and
planning time grow on drafted or curved parts; once the stepdown is fine
enough that the wall scallop's gain is under the tolerance, no sub-levels are
added and the cycle is unchanged.

Foot levels (#552), ball end mills: a level whose ball comes within the
contours' clearance (radius plus stock to leave, surface error and margin) of
an upward flat face of the surface (a floor, a plateau) has the face in its
region, so it runs round the face's outline and not round the walls standing
on it. Each flat face in `top_z_mm` .. `bottom_z_mm` that has part above it
therefore gets a main level with the ball on the face by that clearance plus
the half diagonal of the contour grid's finest cell and two 16-tolerance
guards (together under `contour_error_mm`), the least height at which every
grid cell over the face is left out: it follows the walls' feet,
the ball touching wall and face, and the sub-levels above it keep the
scallop bound down to the face. A `bottom_z_mm` on a face (at or above it,
below that height) is raised to it, since there the bottom level would only
trace the face's outline. The report's `foot_levels` counts them and
`last_level_z_mm` is the lowest level cut; a face is found as upward,
exactly horizontal triangles (the same 1e-9 slope test as the sub-levels).
Flat and bull-nose cutters are unchanged.

### Depth

Depth: when the remaining stock stands no higher above `bottom_z_mm` than the
cutting length, every level is within the flutes. Where it stands higher (a
part taller than the flutes, finished from roughed stock, e.g. a mesh stock
from `StockSpec.from_mesh`), each feed move is checked instead, as for
`Parallel`: the levels run top-down, so the levels above have already left
the finished wall (plus stock to leave) beside the tool, and the neck, shank
and holder sections must stay above the committed stock under them. A part
that narrows upward (drafted walls, a cone or dome) is then finished to its
foot with a short tool; beside an undrafted wall taller than the flutes, or
from unroughed stock, the shank or holder would rub, and the first such move
is refused with a typed reach refusal naming the section and the level's Z.
The report's `reach_proof` says when this check is in force. `contour_error_mm` (0.01) bounds the contour
approximation as a *normal* (3D) distance to the surface. Z levels are computed
in parallel. `contour_method="quad_tree"` (default) scales to dense meshes;
`"support"` builds exact per-facet polygons and suits small or convex meshes.

### How contours are found

The quad tree stops at boundary cells about 0.5 mm across (fiber contours,
#46). On each edge of such a cell where the ball's centre passes from
inside the level's offset to outside it - a fiber at the level - the
crossing is found by bracketing the distance to the part to the tolerance,
half the contour error outside the offset. The crossings are joined across
each cell as in marching squares (a cell with four uses its centre to pair
them), and a chord gets exact contour points added until each segment is
proven within `contour_error_mm` of the part (one facet's distance is
convex; a segment over several facets is halved, each half proven on its
own, up to eight pieces) and clear of it at the protected radius. Every
cell is then proven whole: what lies inside its chords is within the
contour error of the part, and what lies beyond them, past a copy moved out
by the contour error, is clear of it at the full offset, so no island or
hole is left out unless it lies within the contour error of a chord. A
level with any cell that cannot be proven is redone on cells half the size,
down to the grid's finest cells, which are traced as before. One case no
halving helps: a contour that crosses a cell's edge at the cell's corner,
since that corner is a corner of every cell it is halved into (a part set on
the middle of its stock puts its levels there). Such a level is contoured on
a grid moved by an irrational part of a cell, up to twice (#46), and the
level's report says so (`grid_moves`); only if the moved grids meet a corner
too is it halved. Convex corners
then move out to 0.85 of the contour error where both their chords stay
proven, before simplification. The report's `finest_cell_mm` is the cell
size the level was finished at. On the `waterline` and `waterline-dense`
benchmarks this plans the contours 3.6 to 3.8 times faster with the same
cycle time to within about 1%; on a 51,000-triangle dome a level takes
about an eighth of the time, with about a third of the contour points.
On a 51,200-triangle dome, contours agreed with OpenCamLib's waterline and kept
0.003 to 0.010 mm normal clearance to the true surface.
