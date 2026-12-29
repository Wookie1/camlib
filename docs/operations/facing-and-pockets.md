# Facing and pockets

[All operations](../operations.md) · clearing flat areas from above.

| Operation | Use it for |
| --- | --- |
| [`Facing`](#facing-facing) | the whole top of rectangular stock |
| [`Pocket`](#pocket-pocket-restpocket) | an area with walls and islands, cut in rows with a pass along the walls |
| [`RestPocket`](#pocket-pocket-restpocket) | what a larger tool left in a pocket |
| [`AdaptivePocket`](#adaptive-pocket-adaptivepocket) | the same area at a bounded radial engagement |

Heights, limits, entries and the depth rules they share are on
[Settings every operation shares](common.md).

## Facing: `Facing`

Required: `floor_z_mm`, `stepdown_mm`, `stepover_mm`, `clearance_z_mm`.
Faces the whole rectangular stock top down to `floor_z_mm`, entering from
outside the stock. Options: `axis` (`"x"`/`"y"`), `mode` (`"zigzag"` or
`"one_way"`), `entry_air_gap_mm` (1), `edge_overlap_mm` (default 10% of the
tool diameter), `reverse`, `cutting_sense`. Rows step toward the high end of
the other axis, so one-way rows have the stock still to cut always on one
side: as with Parallel's one-way rows, along X they cut conventional and
along Y climb (clockwise spindle), and `reverse=True` swaps each.
`cutting_sense="climb"` or `"conventional"` sets `reverse` to match; it needs
`mode="one_way"` (zigzag rows cut both ways) and an explicit axis, and is
refused otherwise. Flat end mills and declared indexable face/high-feed
mills. Indexable rows use the profile's floor-cutting width, and each stepdown
must respect the assembly's maximum depth of cut. See
[indexable geometry and limits](../indexable-geometry.md).

### Stock left on the floor: `bottom_allowance_mm`

`bottom_allowance_mm` (#618) leaves floor stock for a finish pass afterwards,
the same name and meaning as on Pocket, Contour and Roughing. The passes face
down to `floor_z_mm` plus the allowance, which must stay below the stock top.
Stepdowns, the cutting-length check and the limits all use that raised floor.
The report's `target_z_mm` is the raised floor, and `bottom_allowance_mm`
repeats the allowance. None or 0 leaves no floor stock.

### Deep facing

More than the flutes' length can be faced off in levels within them (see
[Deeper than the flutes](common.md#deeper-than-the-flutes)).

### Rows at an angle: `pass_angle_deg`

`pass_angle_deg` (#618) sets the rows' angle in degrees from +X, in place of
`axis`. 0 and 180 are `axis="x"`, and 90 and 270 are `axis="y"`, planned exactly
as those. Any other angle runs the rows along it, taken in 0..180, and steps
them toward the angle plus 90 degrees, as Parallel's angled rows do. One-way
rows then cut conventional and reversed rows climb, as along X.
- Each row spans its line's chord across the stock grown by the cutter radius
  plus `entry_air_gap_mm`, so it enters and leaves with the whole cutter that
  far off the stock, as along an axis.
- Two zigzag rows that meet on one side both run out to the furthest the
  grown stock reaches between them. The side link between them then keeps
  the same clearance.
- The rows cover the stock's extent across them, with `edge_overlap_mm` at
  both ends, as along an axis.
- Limits that reach the passes are planned round at an angle as along an
  axis (#631): the rows are laid out in a frame turned to the angle, stopped
  where the limits stop the cutter, linked at depth where a link is proven,
  and finished by a pass along each limit's edge. Each row's end away from
  the limits is where it crosses the stock grown by the cutter radius, the
  air gap and the guard with square corners, as the rows along an axis end.
  `axis="auto"` with an angle is refused.
- The report gives `pass_angle_deg`.

### The faster of X and Y: `axis="auto"`

`axis="auto"` compares the complete existing X and Y routes (including entry,
retracts, overtravel and returns). Declare a positive `auto_rapid_mm_min` for
scoring rapids. The report gives the selected `axis` and `auto_axis_seconds`
in X, Y order. An unavailable axis has a null score and a reason in
`auto_axis_refusals`. If only one route can be planned, that route is used.
If neither can be planned, the operation reports the refusal. These are
nominal distance/rate estimates, with no acceleration
or controller effects, and a tie within 1 ns selects X. Python still defaults
to X. Automatic mode requires whole rectangular stock, refuses in-plane
limits that reach the facing (see [Machining limits](common.md#machining-limits-avoid-areas-and-containment)), and refuses when either route reaches the 100,000-motion
scoring budget. An explicit axis remains available for larger routes. Only
the selected route streams, through the same independent geometry and posting
checks. Scoring cannot establish fixture or machine clearance.

### Width of cut in a band: `engagement_band`

`engagement_band=(low, high)` (#24, unset by default) declares the band every
row's width of cut must lie in, as fractions of the cutter's floor-cutting
diameter, and lays the rows out for it.
- Without it the rows are `stepover_mm` apart from a first row that cuts the
  diameter less `edge_overlap_mm` (90% of the diameter by default), whatever
  the stepover.
- With it the stock's width across the rows is divided into the fewest rows
  that each cut one equal width, at most `stepover_mm`, the band's top and
  what the cutter still spans together with the edge overlap. The first row
  enters at that width, with the rest of the cutter off the stock; the last
  row, as always, runs `edge_overlap_mm` past the far edge.
- A width below the band's bottom is refused, naming the rows, their width
  and what limits it. Nothing is cut outside the band.
- The report gives `row_engagement_mm` and `row_engagement_fraction`;
  `row_pitch_mm` is then that width.
- It needs rows along X or Y (with a pass angle the rows cross the stock's
  corners at every width) and is refused with limits that reach the passes
  (the rows are stopped there and a pass follows each limit's edge at
  whatever width is left). `axis="auto"` works with it.
- The band is the caller's: camlib assumes no cutter data. A maker's rule for
  a face mill is a cutter diameter 20 to 50% larger than the width of cut
  (a width of 67 to 83% of the diameter), off centre, for a thick chip at
  entry and a thin one at exit ([Sandvik Coromant, Cutter path and chip
  formation in milling](https://www.sandvik.coromant.com/en-us/knowledge/milling/cutter-path-and-chip-formation),
  "Cutter position"). `engagement_band=(0.67, 0.83)` states that rule.

The Rust planner refuses exhausted motion IDs before emitting another move or
changing its position; IDs never wrap to zero during facing.

### Facing round limits

When avoid areas or a containment reach the passes (a clamp over the stock's
edge, say), the facing is planned as direction-parallel (zigzag) area milling
round them, as established practice does it (M. Held, *On the Computational
Geometry of Pocket Machining*, 1991; S. C. Park and B. K. Choi, *Tool-path
planning for direction-parallel area milling*, Computer-Aided Design 32, 2000):

- **Rows.** The plain facing's X or Y rows (same spacing and ends outside the stock), each
  stopped where the whole cutter would come within 0.02 mm of an avoid area
  (or of leaving the containment). Each depth pass goes round only the areas
  whose top is above it: an area lower than a pass's depth does not stop it.
  A stretch along which the whole cutter stays clear of the stock (its distance
  from the stock rectangle at least the cutter radius) cuts nothing and is
  left out, counted as `air_stretches_omitted`.
  With `reverse=True` the first chain at each depth prefers the high end of
  the first reachable row. The climb passes along limits keep their direction.
  Use `mode="zigzag"` and an explicit axis when limits reach the rows.
  One-way returns would leave stretches closed at both ends without the
  neighbouring row links that provide a proven entry.
- **Links.** The tool stays down from one row's stretch to a neighbouring
  row's when a straight step across the rows joins them clear of the limits:
  back along the row just cut to where the step clears them, across, and into
  the next row from its nearer end. A stretch that could also be entered from
  air is linked so only while the travel this adds to a plain zigzag link is no
  longer than the fed part of a retract and re-entry, `(feed_z - z) × (1 +
  feed / plunge)`, the rule pockets link by. Otherwise the tool lifts straight
  up and enters the next stretch from air.
- **Entries.** Every descent is vertical with the whole cutter
  `entry_air_gap_mm` clear of the stock, as in the plain facing. A stretch
  closed off at both ends is reached at depth along a neighbouring row; one
  that nothing reaches is refused with the stretch named.
- **Edges.** After the rows of each depth, the edge of each limit that brings
  the cutter over the stock is followed once with the material on the cutter's
  right (climb milling with a clockwise spindle), cutting what the stopped rows
  leave against it. A row stretch that runs from air up to that edge is cut on
  the way into it instead of with an entry of its own.

Every move is proven inside the limits before it is planned, with the proof
the run's link guard uses. The report's `strategy` is `facing_round_limits`,
and `around_limits` counts what was planned (`row_stretches`, `edge_runs`,
`entries`, `stay_down_links` and what was left out in air).
`unreachable_area_mm2` (also `nominal_uncovered_area_mm2`) is the stock top
area at the floor that no allowed cutter position reaches: the material the
limits leave standing, which a material check against the target reports.

## Pocket: `Pocket`, `RestPocket`

Required: `region`, `top_z_mm`, `floor_z_mm`, `stepdown_mm`, `stepover_mm`
(at most the tool radius), `clearance_z_mm`.

`region` is a `PlanarRegion`: outer boundaries with holes. **Holes are islands
that are kept.** Boundaries are polygons (`Boundary.polygon`) or line/arc loops
(`Boundary.circle`, or bulge vertices). Flat, center-cutting end mills.

Declared [indexable mills](../indexable-geometry.md) also support Pocket (with
exterior air entry, a permitted helix, or a verified linear `RampEntry`) and
raster/offset Roughing (with exterior air entry or a permitted helix). Their
noncutting center prohibits plunging into stock. The material check uses their
actual swept profile, including shoulder and curved-floor residual; planar
guide coverage cannot establish a flat floor. Adaptive clearing refuses
these tools. Contour supports exterior air entry or a verified linear
`RampEntry`, without tabs.

### Options

- Allowances: `radial_allowance_mm`, `bottom_allowance_mm` leave stock on walls/floor.
- Wall passes: `wall_passes=WallPasses(count, stepover_mm)` (#638), as on
  Contour, cuts `count` passes along the walls at every depth after that
  depth's clearing, `stepover_mm` apart, the outermost first and the last at
  `radial_allowance_mm`, to take the wall in light, even cuts. The clearing
  then stops `(count - 1) × stepover_mm` further from the walls. Each later
  pass starts where it comes nearest the end of the one before. The step
  between passes stays at depth only when it is short (at most four
  `stepover_mm`) and proven to keep the cutter off the walls; otherwise the
  tool leaves and enters again as between any other cuts. A pocket, or part
  of one, too narrow for the inset clearing is refused by name. Every pass
  keeps to the walls' check below. `count` is 1 to 64, and `stepover_mm` is
  at most the cutter diameter. None, or one pass, gives the single wall pass.
  The report gives `wall_passes` when there is more than one. `AdaptivePocket`
  refuses them, because it clears its own way to the walls.
- Direction: wall passes are climb milled with a clockwise spindle (pocket walls
  counter-clockwise, islands clockwise); `cutting_sense="conventional"` (or
  the engine's `boundary_clockwise=True`) reverses them. The interior raster
  runs both ways.
- Entry: `entry=None` plunges straight down (center-cutting tool required);
  `HelicalEntry(angle_deg=3, radius_mm=None, ...)` ramps in on a helix, written
  one full turn per G2/G3 block, turning as the walls are cut (counter-clockwise
  for climb unless its own `clockwise` says otherwise; before #618 an unset
  direction turned clockwise, conventional); `StockEdgeEntry()` enters from outside the
  stock where possible, helical otherwise; `RampEntry(angle_deg)` ramps in
  along the cutting path (see [Ramp entry](common.md#ramp-entry-rampentry)), the entry
  for slots and narrow pockets a helix does not fit.
- Heights: `retract_z_mm` (travel between passes) and `feed_z_mm` (where rapid
  approach changes to plunge feed, and where leaving a cut changes from feed to
  rapid). Both default to `clearance_z_mm`, the most conservative behaviour.
  Required order: stock top < `feed_z_mm` ≤ `retract_z_mm` ≤ `clearance_z_mm`.
- `RestPocket` cuts only material left by earlier operations (it reads the
  simulated stock), typically with a smaller tool. `rest_tolerance_mm` (0.01)
  is how much leftover is ignored. A cell that straddles a wall can still
  report material after its lower portion was cut. When a cell check cannot
  omit a stroke, the planner also checks the complete cutter sweep against
  committed cleared columns at the same height allowance. The report counts
  these extra omissions in `rest_history_skipped_strokes`. Unproven strokes
  stay in the plan, including when the clearance query budget runs out.
- An entry comes straight down, or starts its helix or ramp, from the lowest
  height at which the cuts already committed (by this or an earlier
  operation) prove the whole tool clear of stock, so a level cut where an
  earlier operation has been does not come down again from the top. Each
  such proof has a work limit. One that reaches it proves nothing: the entry
  then starts higher than it had to, which costs time and nothing else, and
  the report counts it in `entry_proofs_unresolved` (absent when zero).
- Links between separate regions (longer than ordinary stepovers) stay at
  cutting depth only through stock proven already cleared, and only when that
  is faster than leaving at `feed_z_mm` and plunging again (the default) or up
  to `max_stay_down_mm` (0: always leave). A `feed_z_mm` just above the stock
  makes leaving cheap: in a corner rest pass after a 6 mm pocket it cut
  feed-rate links from 2178 mm to 58 mm.
- `rows_by_area=True` (`Pocket`, off by default; #25) cuts the raster rows
  area by area. By default each row is cut whole before the next, so a row
  an island splits is finished with a lift over the island: one retract and
  one plunge for every such row at every depth. With `rows_by_area`, after
  each row piece the tool steps to the nearest uncut piece a stepover link
  reaches, so the rows beside an island are cut in one stay-down run on each
  side (the zigzag decomposition of M. Held, *On the Computational Geometry
  of Pocket Machining*, LNCS 500, 1991). Where no piece is in reach, the
  next run starts at the first uncut piece in row order.
  - The row pieces cut, their heights and the wall passes are the same;
    only the order and sense of the pieces change, and the stock removed is
    identical.
  - A link is the stepover link every pocket uses: at most four stepovers
    between its ends and inside the region whole (the cutter, the radial
    allowance and the construction guards, from the original boundary).
    Beside a curved island the straight line between two row ends is a chord
    of the wall's offset and would cut into the wall, so there the link goes
    in legs along the axes: back along the row, across, and along the next
    row, each leg checked the same way. A step no such link fits is a
    retract, as before.
  - The report gives `row_runs`, the stay-down runs at each depth.
  - A `RestPocket` and an `AdaptivePocket` order their own passes and refuse
    the option.
  - Measured on the benchmark's pocket round a round island (`pocket`
    against `pocket-rows-by-area`, same build): plunges 48 to 12, retracts
    96 to 24, air cut 240.0 to 66.8 mm, rapid travel 897 to 348 mm, cycle
    530.0 to 366.2 s; at a 0.4 mm stepover and 0.25 mm stepdown
    (`pocket-dense`): plunges 1216 to 128, cycle 12328.7 to 7614.1 s. The
    removed volume and the leftover bounds are the same in both.
- `link_feed_mm_min` (`Pocket` and `RestPocket`, unset by default; #645):
  a horizontal link at depth feeds at this rate where it is proven clear of
  stock. That is either wholly outside the stock's box with the whole tool
  assembly (as raster roughing's exterior links), or a line or XY arc whose
  cutter footprint the committed stock's whole-cell bounds prove clear
  (`Stock::may_remove_material`, with material no thicker than 16 tolerances,
  at most 0.1 mm, counted as none). Every other link keeps its feed, and a
  proof that runs out of work keeps it too. It needs committed stock, as a
  job run has: a plan made without stock refuses it. It must be finite, at
  least `feed_mm_min` and at most 1000000 mm/min. The report counts the
  links as `exterior_links` and `cleared_links`, with `cleared_link_mm`.
  Where it helps: a pocket open through the stock links its passes past the
  stock's ends, and a rest pocket travels along walls the larger tool
  cleared. In a closed pocket each link between passes cuts the step to the
  next pass, so none is proven and those feeds do not change.

Every planned tool-centre path is checked against the original region before
any motion is emitted: if geometry construction ever went wrong, the operation
fails instead of cutting into an island or wall.

### What a pocket cannot get into is refused

This holds for `Pocket`,
`RestPocket` and `AdaptivePocket` on every path strategy (#250). A pocket
operation is asked to clear its region, so it never leaves part of it
without a word:

- **An area no entry reaches refuses the operation.** That is a part of the
  region the cutter fits in, with material in it, that the operation's entry
  cannot bring the cutter down into: no helix of the entry's radii fits
  (`Pocket`, `RestPocket`; a plunge, `entry=None`, always fits); for
  `AdaptivePocket` no place in that connected area of tool centres is clear
  of material to enter from and no helix the entry allows fits (a helix the
  policy forbids, `StockEdgeEntry(helix=None)`, is no way in), or the area is
  tighter than the planner resolves (below). The message names the operation, a tool-centre
  position in the area, the area's extent, what was tried (the helix
  radii and what the area leaves) and the options: another entry
  (`RampEntry`, a plunge, a smaller helix), a smaller cutter, an earlier
  operation that opens a start there, or a region without that area.
- **A region the cutter fits nowhere in refuses the operation**, since it
  can do nothing it was asked to. (This used to be an empty plan with a
  `CamWarning`.) That includes a slot exactly the cutter's width (plus twice
  the radial allowance): the tool centres have only its centre line, no area
  to clear. Established CAM practice cuts a slot the tool's width as one pass
  with the tool centre on the path: cut it with `Trace` along the centre line,
  as the refusal says.
- `Pocket` and `RestPocket` refuse before any
  motion. `AdaptivePocket` plans from the stock, so it
  refuses when a level starts, before that level's first motion: for the
  first level that is before any motion of the operation.
- **Not refused:** a pocket with nothing left to cut, and the parts of a
  region the cutter cannot reach from where it does fit (corners, a part
  narrower than the cutter). Those are left and reported as the residual
  area (`geometric_residual_area_mm2`).

`Roughing` is different on purpose: see
[3D roughing](roughing.md#3d-roughing-roughing-restroughing).

### A top below the remaining stock

For `Pocket` and `AdaptivePocket` (#129), `top_z_mm` may be below the stock's original top when earlier
operations removed the material: the depth (and whether the flutes reach it) is
then measured from `top_z_mm`, and an `AdaptivePocket` plans its first level
from it (#344), so no level is deeper than `stepdown_mm`. Every stock cell
meeting the `region` must be at or below it, within the stock model's band
of 16 x `tolerance_mm`; the run checks this against the committed stock, so a
lower top needs the stock (an `AdaptivePocket` planned without it is refused).
Where stock inside that band stands more than `tolerance_mm` above `top_z_mm`
within the cutter's reach, the depths are measured from the highest of it
instead (`stock_top.reachable_upper_z_mm` in the report, #344), so no depth is
deeper than `stepdown_mm` below the stock model. Stock within `tolerance_mm`
of the top is at the top (#381): a flat cut at a height leaves the model's
upper bound its sweep guard (the run's sweep `tolerance_mm`) above it, and
each depth is placed a stepdown below the tip of the depth above, not below
that guard. So a pocket from a floor faced to exactly `top_z_mm` cuts whole
stepdowns, with no extra, nearly empty last depth. The floor is
checked against the authored top first. If the stock changes before the first motion and
stands higher than the top the depths were planned from, where the cutter
reaches, the run refuses. After the first motion, the next move requires the
complete preceding sweep to have been committed with the matching tool and
stock. A replacement stock may have refilled earlier levels even if its top
and generation still match; plan the operation again against that stock.
Stock may stand higher outside the region, for example a low
pocket beside a tall wall, when the tool assembly clears it:

- Before any motion, the neck, shank and every holder section are checked
  against that stock for every tool centre the cutter can occupy in the region
  and every tip at or above the operation's floor (plus bottom allowance).
  A section that would meet it refuses the operation with a typed reach
  refusal ([Deeper than the flutes](common.md#deeper-than-the-flutes)) naming the section, the obstruction's top and the depth.
- `clearance_z_mm` must then be above all remaining stock, and a planned move
  that leaves the region's tool centres below that height is refused.
- The plan's report gives `stock_top.outside_upper_z_mm` (the highest such
  stock) and `assembly_checked_cells`.

This is conservative (every pose at the lowest tip anywhere in the region);
configure stock-contact checking (`StreamChecks(stock_contact=...)`) to check
every move's assembly against the actual stock independently.

## Adaptive pocket: `AdaptivePocket`

Required, as for `Pocket`: `region`, `top_z_mm`, `floor_z_mm`, `stepdown_mm`,
`stepover_mm` (at most the cutter radius), `clearance_z_mm`.

Same region and depths as `Pocket`, cleared with a bounded radial engagement:
no full-width slotting, for hard materials and high-speed toolpaths.
`retract_z_mm`/`feed_z_mm` work as for `Pocket`.

- **It follows the stock** (`path_strategy="engagement_front"`, the only
  planner; the orbit planners `disk_front` and `stock_front` were removed in
  #190 and their names are refused. A program saved earlier that chose
  `engagement_front` still reads: the orbit fields the earlier serializers
  wrote with it (`orbit_radius_mm` and its siblings as null,
  `boundary_tolerance_mm`, and an adaptive pocket's `clockwise`) are dropped,
  since the engagement front never used them. One saved without a
  `path_strategy` was planned by the old default, `disk_front`, and is refused
  with that reason):
  one depth level at a time, each pass runs along the boundary between cut
  and uncut stock inside the region, so nothing is cut twice. The region's
  boundary is a wall.
- **`stepover_mm` is the radial width of each pass**, at most the cutter
  radius. Its contact angle, `acos(1 - stepover / r)`, is the limit every
  cutting stroke is proven against (see `AdaptiveClearing` under
  [3D roughing](roughing.md#3d-roughing-roughing-restroughing) for the proof and the
  report fields, which each level carries). A `max_engagement_deg` below that
  angle narrows the width further.
- **The passes hold the engagement; the wall pass takes the cusps.** Each
  level ends with one pass round every wall, on the walls' exact offset. The
  passes before it end where they come to a wall instead of running on along
  it with a sliver of engagement, and none is started for the cusp between a
  pass's arc and the wall. So the wall pass meets, beside the skin the
  passes always leave (about 1.9 cells of the steering grid), cusps up to
  0.3 of the stepover deeper, and nowhere more than 0.75 of the stepover:
  on a straight wall it stays within the engagement limit like any pass.
  Where a wall cannot be cut that way (no way onto it, or a
  `max_corner_engagement_deg` it would exceed) the passes clear the cusps
  first. A pocket whose walls need an even skin for the last cut gets it from
  a finishing `Contour`, as after any roughing.
- **A pass starts where it meets material**: the stay-down link before it
  goes straight on to the first contact, or as far towards it as that way is
  proven to meet nothing. No cutting move runs through air from end to end.
  It ends where its contact ends, not at the whole step the steering ran on to.
- **Passes are joined smoothly (#26).** The cutter rolls out of a pass along
  its tangent, travels at depth on lines and arcs that meet along theirs, and
  rolls into the next pass along that one's; corners inside a pass are rounded
  within half the tolerance the path is fitted with. See *Smooth joins* under
  [3D roughing](roughing.md#3d-roughing-roughing-restroughing), which is the same planner.
- **Corner engagement (#25):** for a pocket where a hard angle is required,
  use `AdaptivePocket(..., max_corner_engagement_deg=150)`. The limit
  (1–170 degrees) applies to horizontal cutting and stay-down links, including
  confined clearing and wall cuts handled at entry feed. A limit below the
  angle set by the stepover narrows the steering width. Both queries use the
  committed cleared sweeps. If a stroke cannot be proven within the declared
  limit, the planner refuses the operation. After a corner-cap refusal, the
  planner cannot emit more moves or complete its report, even if called again.
  The report records the requested limit and
  each layer's ordinary and confined upper bounds. Helices and descent ramps
  still use their qualified entry policies. Leave the option unset for the
  default behavior. `Pocket`, `RestPocket`, and the orbit strategies retain
  their own paths.
- **Entry:** each level enters by a helix into uncut material, with `entry`'s
  helix (`HelicalEntry`) or `HelicalEntry`'s defaults when none is given, and
  straight down only through stock the committed cuts prove is gone. With
  `entry=RampEntry(angle_deg)` it ramps in along a straight path instead (see
  [Ramp entry](common.md#ramp-entry-rampentry)): the entry for a pocket too narrow for
  a helix.
- **Areas no entry reaches** are refused as for `Pocket` (see
  [above](#pocket-pocket-restpocket)). Here an area is a connected set of
  tool centres the planner can use. It has a way in where the cutter's
  whole disk is clear of material at one of them (an entry from air or from
  cleared stock, so an earlier operation that opens a start there is one),
  or where a helix the entry *allows* fits at its most open position on
  material; with neither (a slot barely wider than the cutter, or an
  enclosed area whose only way in is a helix `StockEdgeEntry(helix=None)`
  forbids) the level is refused when it starts. The planner admits its own
  entries and says so itself, naming the area, what it needs there and the
  options, rather than being refused by a check of a plan it never cuts.
  `entry=RampEntry(angle_deg)` ramps into such an area instead, and is
  refused by name where no ramp fits.
- **A slot only a little wider than the cutter** leaves it less play than
  the engagement front plans in: it steers on a grid (a twentieth of the
  cutter radius, or a fifth of the stepover if that is finer) and keeps
  tool centres about 1.9 cells further from the walls than the cutter
  radius, 0.19 mm with a 4 mm cutter. An area that tight with stock in it
  and no position the planner can use is refused the same way, with that
  figure; a `Pocket` follows the walls' exact offset and cuts it. A channel
  that tight which opens into a wider part of the region is not such an
  area: the level's wall pass follows the walls' exact offset into it and
  cuts it.
- **Large adaptive layers** use the same stock-aligned steering resolution as
  small ones. Above 64 million cells, the planner first bounds the grid to
  the operation, including arc extrema and the exterior margin. If the
  bounded grid still exceeds that threshold, each front-search tile reads
  enough neighbouring cells to see the entire cutter disk and steering band.
  Uniform cleared heights share storage, and each entry-search tile tracks
  its best candidate. Ties follow the same row and column order as on a
  small layer. The report gives the tiled dimensions and cell size.
  Whole-layer region masks, distance fields and entry connectivity still
  require memory proportional to the bounded footprint. If the estimated
  working set exceeds the available or declared budget, planning refuses
  with `engagement_front steering grid needs about … GiB but only … GiB is
  available`. Split the operation region or provide the required memory.
- **The residual area of a level** (`layers[].clearing`) counts all the
  stock left in the region at that level, from the region and the stock
  (on the steering grid, with the stock's whole-cell bounds), not from
  where the planner could stand. It is what the level's own wall pass left:
  the wall pass marks the skin it cuts cleared as it is queued, like a pass's
  strokes do, so the number is not the deeper hollow the passes before it
  left (#311). A wall pass that is rolled back, skipped or never committed
  marks nothing. `geometric_residual_area_mm2` is the sum
  of `residual_reachable_area_mm2` (within reach of the planner's
  positions: slivers too thin to cut), `residual_unresolved_area_mm2` (the
  cutter reaches it in the region but the planner's positions do not: the
  skin along the walls before the wall pass, a channel tighter than the
  planner resolves) and `residual_unreachable_area_mm2` (beyond the
  cutter's reach: corners, the radial allowance, parts narrower than the
  cutter).
- `cutting_sense`: `"climb"` (default) or `"conventional"` with a clockwise
  spindle.
- **A region of several separate parts** is cut part by part, each through its
  levels before the next (#26), by the rule and with the report fields of
  [3D roughing](roughing.md#3d-roughing-roughing-restroughing) (`area_order`, and
  `region_index` and `component_index` on `layers`, which then has an entry for
  each part of each level). All parts of the first level are looked at for an
  entry before the first motion, so an area no entry reaches still refuses the
  pocket before anything is cut. `region_first=False` cuts every level before the
  next.
- **Links and entries** take the options `Roughing`'s adaptive clearing has
  (described with their proofs under
  [3D roughing](roughing.md#3d-roughing-roughing-restroughing)). The link options change
  feeds only: the path is the same, move for move. The entry options change how
  the cutter comes down, never a cutting pass. The path acceleration changes
  passes and links. Unset, each is off, but for the rapid descents.
  - `link_feed_mm_min`: between passes the cutter returns at depth across
    stock it has already cut (a stay-down link). Without this option those
    links run at `feed_mm_min`. With it, each stretch of a link (at most
    2 mm) proven clear of stock runs at this feed: by the committed stock's
    cell bounds under the whole cutter, or by the committed cuts themselves
    where no stock cell can change either. A stretch that may touch stock
    keeps `feed_mm_min`, and so does the last bit of a link that leads onto
    a cut, whatever is proven: the cutter comes to the material at the feed
    it cuts it with.
    There is no default: declare the feed your machine should reposition at.
    On a 50 x 30 x 8 mm pocket (10 mm cutter, 3 mm stepover, 600 mm/min) the
    links are 705 mm against 1,333 mm of cutting; see
    [benchmarks](../benchmarks.md) for measured cycle times.
  - `link_chip_thinning` (needs `link_feed_mm_min`): stretches that may touch
    stock lightly feed between the two rates, by radial chip thinning from a
    proven bound.
  - `rapid_descent_clearance_mm`: a level below one already cut is entered
    by a rapid down to this far above the height the committed cuts prove
    clear for the whole tool (and above every stock cell bound under it),
    then the plunge feed. Unset, it is the distance between the feed height and
    the top of the stock (#26); 0 feeds every descent from the feed height.
    An entry beside the material it cuts comes down a few stock cells back
    from it and feeds across at depth, which adds a short link.
  - `ramp_clearance_mm`: each helix starts this far above the material it
    meets, never above `feed_z_mm`.
  - `path_acceleration_mm_s2`: the machine's own acceleration along the path
    (GRBL `$120`-`$122`, LinuxCNC `MAX_ACCELERATION`). There is no default:
    unset, no turn is limited. See *Smooth joins*, as above.
  The wall pass is reached like any other pass (a stay-down link, or a
  descent with these options) and enters on its lead-in arc at `feed_mm_min`.
- `max_stay_down_mm` and `rest_tolerance_mm` do not apply and are refused.
  Corners the cutter cannot reach are left and reported as the level's
  residual area.
- **Arcs in the program (#445).** Each pass's steps are fitted as lines and
  XY arcs within a quarter of a steering cell, and every fitted arc is
  certified like any stroke (inside the region, and within the engagement
  limit against the committed cleared sweeps; an arc that bows out of the
  region between its points is cut as its points' lines instead, counted in
  `refitted_arcs`). The report counts them in `arcs`. On a 50 x 30 x 9 mm
  pocket with a 12 mm cutter at a 0.6 mm stepover, 711 of the 1,128 moves are
  arcs. Post them with `LoweringOptions(native_arcs=True)` on a machine that
  takes G2/G3: they are then about 1,200 to 1,600 blocks. With
  `LoweringOptions()`, or a controller post whose curve policy is linear,
  every arc becomes checked chords within `chord_tolerance_mm`, and the same
  program is about 11,400 blocks.
