# 3D roughing

[All operations](../operations.md) · clearing layer by layer above a triangle mesh of the part, with
`Roughing`, or `RestRoughing` for what an earlier tool left.

- [What a layer protects](#what-a-layer-protects)
- [The order of separate areas](#the-order-of-separate-areas)
- [Clearing strategies](#clearing-strategies): raster, offset, [adaptive](#adaptive-clearing-adaptiveclearing)
- [Descents, travel and links](#descents-travel-and-links)
- [Options](#options): air passes, step-up layers, tolerances
- [Deeper than the flutes](#roughing-deeper-than-the-flutes)

## 3D roughing: `Roughing`, `RestRoughing`

Required: `target` (a `SurfaceMesh` of the part, or use
`Roughing.from_solid(...)` with CadQuery), `top_z_mm`, `floor_z_mm`,
`stepdown_mm`, `clearance_z_mm`, `clearing`.

The target follows the [surface mesh input limits](common.md#surface-mesh-inputs),
including the inclusive 0.1 mm `surface_error_mm` maximum.

### Direction

Direction: `cutting_sense` is `"climb"` (the default) or `"conventional"`
milling with a clockwise spindle along the part's walls, as in Pocket and
Contour. Raster and offset clearing run the part's outline clockwise for
climb (the engine's `clockwise=False`); with `AdaptiveClearing` it is the
clearing's own `cutting_sense`, so state it once. `clockwise` is the engine's
word for the same choice (`True` is conventional): a program that states it
keeps it, and one that states both must agree. Before #618 a program that
stated neither was conventional.

### What a layer protects

Clears stock in Z layers while staying above the part surface plus
`radial_allowance_mm`/`bottom_allowance_mm`. Each layer protects the part's
projection above it (its "shadow"), simplified within `contour_tolerance_mm`
(default a quarter of the radial allowance; 0 keeps the exact shadow) and
grown by it, so it still contains the exact shadow while its moves no longer
follow every facet of a fine mesh (at most twice that tolerance more stock
is left; the layer report's `shadow.simplified` gives the tolerance and the
exact shadow's vertex count). Because the simplified shadow is bigger, it can
narrow a gap the cutter still fits until no entry reaches it; that layer then
keeps the exact shadow, as it would with `contour_tolerance_mm` 0, and
`shadow.simplified.reason` says so with the entry refusal it avoided. Holes in that projection smaller than a
disk of half the cutter's radius are protected too, since the cutter cannot
enter them (the layer report's `shadow.filled_holes`).

### The order of separate areas

**Separate areas are finished one at a time (#26).** Where a layer's region
falls into several connected parts (pockets in a plate, the ground round a boss
and the opening in it), cutting layer by layer sends the cutter from one to the
next on every layer. By default each area is cut through all its layers, the
step-up layers included, before the next, for every clearing (raster, offset,
adaptive) and for `RestRoughing`. An area that splits in two deeper down is
finished one branch at a time, and the areas are visited in the order the
search behind `HoleOrdering` finds shortest, measured in XY distance.

The material removed and the clearances are those of the layer-by-layer order:
two parts of layers change places only if

- their regions lie more than two diagonals of a stock cell apart (plus both
  regions' stated errors and 64 `tolerance_mm`), and
- no section of the tool assembly wider than the cutter could reach over: with
  the tip on the later part's floor, each such section stands above the top of
  the operation's stock, or its extra radius is less than what the regions lie
  further apart than that.

So a part always waits for the layers above it, and a short or wide holder that
could meet a neighbour's uncut stock keeps the layers in order.
[`src/area_order.rs`](../../src/area_order.rs) has the proof. Moves are proven and
checked against the committed stock as before, whatever the order.

The report's `area_order` says what was done: `applied`, the number of `areas`
and of `pieces` (the separate parts of all the layers), `held_pairs` (pairs
kept in depth order only for the tool's reach) and, where the layers were kept
in order, the `reason`. With the areas ordered, `layers` has an entry for each
piece in the order they are cut, with its `region_index` (the area, counted in
the order they are cut) and `component_index` (which part of the layer's region
it is), and `completed_layers` and the planning progress count those entries.

`region_first=False` cuts every layer before the next, as was the default before;
`True`, which saved jobs may hold, is the default's order.
`region_first_applied` is reported when either is stated or areas are ordered.

### Seams in the mesh

A target mesh whose faces were tessellated separately has hairline seams
between neighbouring faces (their shared edge is subdivided differently on
each side). A mesh declares how far the part's surface may be from its facets
(`surface_error_mm`), so two facet edges that should be one may lie up to
twice that error apart, and a gap that narrow says nothing about the part.
Every shadow is therefore closed by the mesh's declared error: gaps, channels
and notches narrower than twice the error are protected, concave corners are
rounded to the error, and nothing is removed (the closed shadow contains the
exact one). Its boundary is then simplified at the scale of eight times
`tolerance_mm`, again only by adding area: shorter edges are absorbed (a seam
leaves the two faces' vertices a hair apart along the outline), and a concave
vertex that stands out by less than that is dropped. The layer report's
`shadow.seam_closing` gives the distance and the area it added. Roughing keeps at least the error clear of the shadow
anyway, so its cutter positions are the same as from the exact shadow. A
seam wider than twice the declared error, and any seam of a mesh declaring an
error of 0 (an exact mesh), still makes the layer's topology ambiguous and is
refused with its location: export the mesh with shared edge vertices
(`camlib.cadquery.export_surface_mesh` does), or declare its real error.
Two parts that stand corner to corner touch in one point, at any error: they
are joined there by a square of four `tolerance_mm`, or of up to 0.02 mm where
the notch between them is sharp, reported as a `seam_closing` of half that.

### Clearing strategies

`clearing` is one of:

- `RasterClearing(stepover_mm, routing=None)`: parallel passes;
  `routing="economical"` orders and joins the rows to shorten links,
- `OffsetClearing(stepover_mm, coverage_margin_mm=0.01)`: contour-parallel
  passes, with that much overlap reserved for the coverage proof,
- `AdaptiveClearing(max_radial_engagement_mm)`: engagement-limited clearing,
  described [next](#adaptive-clearing-adaptiveclearing).

### Adaptive clearing: `AdaptiveClearing`

`AdaptiveClearing(max_radial_engagement_mm)`: engagement-limited clearing
that follows the boundary between cut and uncut stock
(`path_strategy="engagement_front"`, the only planner, #190). Passes start from air
beside the stock or from stock already cleared (proven clear by the
committed cuts) and helix only into enclosed material; each pass starts at
the upstream end of the material it cuts; short moves between passes stay
down when the link is clear.
- **The engagement is proven, not estimated.** The declared width `w` on a
  cutter of radius `r` is a contact angle, `acos(1 - w/r)`: the arc of the
  cutter in material in a straight pass of that width. Steering runs on a
  fine grid built from the stock model, and then every cutting and
  stay-down link stroke is proven exactly against the committed cleared
  sweeps: its contact angle, not counting the cutter's own trail, is at
  most that limit. The layer report gives `engagement_limit_deg`,
  `proven_max_engagement_deg` (and its width, `proven_max_engagement_mm`),
  `engagement_proved_strokes` and `engagement_replans`: a pass with an
  unproven stroke is planned again 5% narrower.
- **Confined material is entry motion.** In a pocket barely wider than the
  cutter no step width keeps the contact within the limit, just as the
  helix that opens it cuts a full slot. Strokes still unproven at half the
  declared width are classified by what the wider (180°) query proves: a
  bound past the limit is the confined case — cut as lead moves at the
  entry feed (the helix feed, else the plunge feed) and counted
  (`confined_strokes`, `confined_stroke_mm`, `confined_max_engagement_deg`).
  For a straight stroke whose start pose the preceding motion certified,
  the cutter's own correlated trail proves the whole-stroke
  leading-contact bound is exactly 180° (including the two boundary
  radii); this is an analytic line certificate, not an angular tolerance
  or an endpoint check. Curved strokes still need the ordinary whole-stroke
  query to settle.
  This needs an entry that allows a helix or a ramp. With
  `StockEdgeEntry(helix=None)` a pass that has cut something ends before
  the stroke (`pass_ends_unproven`), and what is left is cut from another
  start: a pass that runs into the mouth between two walls that close in
  has often no proven way on where one that starts beside the remainder
  has. When no stroke is proven from a start either, the operation stops
  and names the place, unless less is left there than one step of a pass
  at half the declared width takes: that is left, and `diagnostics` says
  where and how much. Its
  message says the material *may be* confined, because what it names is a
  stroke the proof could not settle: a proven bound is what shows
  confinement. A stroke whose bound the wider query leaves unresolved is
  never cut and never entered, whatever stopped the query (#309): the
  stroke stays as it was queued, the attempt is rolled back, and the level
  is refused naming both queries' reasons and the proof's counters. Where
  that leaves material a working plan used to cut — corner arcs whose
  certificate does not resolve at default budgets — that is a proof
  limitation, tracked as one: the fix is a proof improvement or an
  independently certified alternative path, not an unproven move.
- **Each layer ends with a pass along the walls**, where stock still
  stands beside them. The front's passes end at a wall a stepover apart,
  which leaves a cusp between every two pass ends, well over the
  `radial_allowance_mm` asked for (0.16 to 0.30 mm along a straight wall
  where 0.1 mm was asked, with a 6 mm cutter at 0.6 mm engagement). The wall pass runs on the wall's exact offset
  (cutter radius plus the allowance), so the walls are left with the
  allowance and the operation after roughing meets even stock. It runs
  only along stretches where the committed cuts do not already prove the
  cutter's path clear (to within 0.01 mm, or 64 `tolerance_mm` if that is
  more): a wall that ends where the stock does is an open run, and a
  step-up layer beside a vertical wall cuts nothing. Two runs are joined
  through the air between them when feeding across takes no longer than
  a new entry's descent at the plunge feed would
  (`feed_mm_min` x (feed height - layer Z) / `plunge_mm_min`). A run is
  reached like any pass and enters on a quarter-arc lead-in; its strokes
  are proven within the engagement limit like any other, and where one is
  not (an inside corner, where the skin is as thick as the corner is
  deep) it is entry motion as above, or with `StockEdgeEntry(helix=None)`
  the run is left out. Reported per layer as `wall_passes` and
  `wall_passes_skipped`.
- **Smooth joins (#26).** A machine slows for a corner in its path, to a stop
  at a sharp one, and holds its feed v round an arc of radius r while
  v²/r is within its acceleration. So:
  - *A link at depth* leaves the pass before along its tangent and meets the
    next pass (or its lead-in) along its own, on a shortest curve of bounded
    curvature: arc-line-arc or three arcs, one of the six words of Dubins, "On
    curves of minimal length with a constraint on average curvature", Amer.
    J. Math. 79, 1957. A link routed round uncut stock or a wall does the
    same from place to place along its route, leaving out the places it can.
    After a descent, where the cutter stands still, it may set out in any
    direction. Radii are tried from the cutter's own down to a tenth of it,
    and of the curves proven the one that takes least time is taken: a
    longer way costs its length, an arc tighter than the machine holds its
    feed round costs what it slows to. A curve that takes longer than the
    straight link with the stops at its corners is not taken, nor one longer
    than a link may be before the cutter lifts instead. Without
    `path_acceleration_mm_s2` the machine is taken to hold its feed round an
    eighth of the cutter's radius for this choice.
  - *What is proven is what a straight link proves, along the curve*: the
    whole of it keeps the cutter inside the region, its contact stays within
    the engagement limit after the cuts committed, what runs at
    `link_feed_mm_min` is empty stretch by stretch, and the pass after it is
    proven again without the straight way it was planned with.
  - *Where no such curve is proven the straight link stands*, with its
    corners. The report counts both, per layer: `smooth_links` (tangent from
    pass to pass within a degree) and `sharp_links`.
  - *A corner between two cuts of a pass* of more than 2 degrees is rounded by
    two arcs tangent to both (a biarc), as large as keeps the path within an
    eighth of a steering cell of its steps, half of what it is fitted to them
    with, and proven
    like any stroke (`rounded_corners`). One that is not proven stays. The
    corners of the part's own walls are not touched: a wall pass turns an
    inside corner where its cutter does.
  - *`path_acceleration_mm_s2`* (opt-in, on `Roughing` with
    `AdaptiveClearing` and on `AdaptivePocket`; the machine's own along the
    path, GRBL `$120`-`$122`, LinuxCNC `MAX_ACCELERATION`; no default) bounds
    how tightly the path turns. Once a pass has cut, it turns towards the
    material no tighter than v²/a at `feed_mm_min`: that only takes load off
    the cutter, and what it leaves is another pass's. Links are tried from
    v²/a at their own feed where that is more than the cutter's radius, and
    chosen by the time they take at that acceleration: a stop at a corner
    costs as long as v²/a of travel. Where the path must turn tighter (the
    engagement limit or a wall turns the front away from the material, a
    link has no room, a corner is rounded within the fit) it is kept and the
    move runs at √(a·r), in whole mm/min rounded down, which is what the
    machine would slow to by itself: so v²/r of every arc and helix is within
    the acceleration given. The report has their number and length per layer
    (`turn_limited_moves`, `turn_limited_mm`). Raster and offset clearing
    refuse the option by name.
  A path of lines and arcs is tangent-continuous (G1); its curvature steps
  where an arc begins, so it is not curvature-continuous (G2). A controller
  that blends moves smooths that within its own tolerance.
- Every cutting and link move is also checked exactly against the layer
  region before it is emitted, and the run fails rather than emit one that
  does not fit. `omit_empty_cuts` does not apply, the entry
  must be `StockEdgeEntry` or `RampEntry`, and the direction is
  `cutting_sense` (`"climb"` by default, `"conventional"`); `clockwise` does
  not apply.
- **`entry=RampEntry(angle_deg)`** enters enclosed material by a ramp along
  a straight path instead of a helix (see
  [Ramp entry](common.md#ramp-entry-rampentry)); entries from beside the stock or
  from cleared stock are used first, as with `StockEdgeEntry`. Offset and
  raster clearing refuse a ramp entry.
- **Areas no entry reaches are listed, not refused** (#250). A roughing
  layer legitimately has material its cutter cannot enter (a rest pass
  with a smaller cutter takes it), so `Roughing` does not follow the
  pocket rule. When a layer starts, each area the cutter fits in that has
  material and no way in (as defined for
  [`AdaptivePocket`](facing-and-pockets.md#adaptive-pocket-adaptivepocket)) is put in the
  layer's report, `layers[].clearing.unentered_areas`: `reason`
  (`no_helix_fits`, `no_helix_allowed` or
  `tighter_than_planner_resolves`), `at_mm`, the extent of its tool
  centres (`min_mm`, `max_mm`), `level_z_mm`, `cutter_radius_mm`,
  `radii_tried_mm`, `needed_mm` and `available_mm`. Its stock is in the
  layer's residual area, which counts all the stock left in the layer's
  region (the three parts described for `AdaptivePocket`). A layer whose
  region the cutter fits nowhere in says so in its diagnostics, as a
  pocket plan does, and all its stock is residual. `no_helix_allowed` is
  the entry policy's answer, not the geometry's: an enclosed area whose
  only way in is a helix that `StockEdgeEntry(helix=None)` forbids is
  listed like this and left for a smaller cutter, a ramp or an earlier
  operation, while the layer cuts everything else it can reach (#310). A
  listed area is out of the entry search from then on: its candidate
  centres are dead, so no start is proposed inside it and no helix is
  tried there again — dead is not cleared, and its stock is counted as
  before.
- **Roughing that would make no motion at all** because of such an area
  is refused, with the first area's place and the options, instead of
  planning nothing. Roughing with nothing left to cut is not an error.
- Offset and raster clearing fit an entry for every area before any
  motion, with helix radii down to 0.1 mm, and refuse the operation where
  an area has none (for example with `StockEdgeEntry(helix=None)` and an
  enclosed area), naming the area, what was tried and the options. They
  leave no area without an entry, so they list none.

### Descents, travel and links

A descent into a column that the committed cuts
prove clear for the whole tool assembly is rapid down to
`rapid_descent_clearance_mm` above the proven height, and only the rest is
fed. Unset (the default, #26) that clearance is the distance between the feed
height (`feed_z_mm`, else `retract_z_mm`, else `clearance_z_mm`) and the top
of the stock, which is how near the job already lets a rapid come to
material; the report gives it. `0` turns it off: every descent then feeds from
the feed height, as one without the proof always does. An entry beside the
material it cuts (where the whole-cell stock bounds still hold that
material) then plunges a few stock cells back, where the bounds let the
rapid come lower, and feeds across at depth.

With `travel_clearance_mm`
(opt-in, on `Roughing`), a rapid between passes leaves the cut straight up
and travels that far above the highest whole-cell stock upper bound any
tool-assembly section can meet over the rectangle its two ends span,
when that is below `retract_z_mm`. The rectangle covers the straight
route and both axis-first doglegs, since how a controller interpolates
G0 varies. A clamp declared as an avoid area (the operation's `limits`) is
crossed above its top by the same clearance whenever that rectangle, grown
by the widest tool section, meets it; with a containment region the
rapids are not lowered at all. Fixtures declared only in the run's
verification scene are not seen by the planner (the run still checks every
move against them, along the straight route): declare a clamp inside the
work area as an avoid area, or leave the option off. Beside the stock,
where no stock bound says anything, the space between two positions the
cutter is allowed at is taken to be free, as it is for the entries that
come down beside the stock. A controller may round the corner between two
consecutive rapids instead of stopping at it (path blending; how far it
may stray is a setting of the controller, to be read from its manual), and
a lowered rapid's corners are only this clearance above the stock: give a
clearance larger than that deviation. Reported per layer as
`lowered_travels`.

A helical entry ramps only
through material: above the height the committed cuts or the stock cell
bounds prove clear over its whole bore it descends straight down, and a
bore that is clear to the layer gets a straight plunge (reported as
`air_entries`). `ramp_clearance_mm` (opt-in, on `Roughing`) starts each
helix that far above the material it meets, never above `feed_z_mm`.

For raster clearing, optional `link_feed_mm_min` applies only to horizontal
links with an entire tool assembly sweep outside the original stock
footprint; since the clearing region reaches only 2 × (cutter radius + helix
radius) past the stock, that takes a holder and shank no wider than that
band. The guide geometry, entry and cutting feeds, and fixture,
machine, and posted checks are retained. The report counts promoted
`exterior_links`.

Inside the stock, the same `link_feed_mm_min` feeds a
horizontal link at depth (a line or XY arc) wherever the committed
stock's whole-cell upper bounds prove the cutter's footprint along the
whole link clear of stock (material within 16 tolerances, at most 0.1 mm,
above the link's depth counts as none, as for engagement-front links); a
link that may touch stock, or whose proof runs out of work, keeps
`feed_mm_min`. Reported per layer as `cleared_links` and
`cleared_link_mm` (#643).

For engagement-front clearing,
`link_feed_mm_min` (opt-in, on `Roughing`) feeds the stay-down links at
that rate wherever the committed stock's whole-cell upper bounds, or the
committed cuts where no cell can change either, prove the cutter's
footprint clear of stock (checked in stretches of at most 2 mm); any
stretch that may touch stock keeps `feed_mm_min`, and so does the last bit
of a link before the cut it leads onto. Reported per layer as
`fast_links` and `fast_link_mm`.

`link_chip_thinning` (opt-in, needs
`link_feed_mm_min`) also speeds up stretches that may touch stock lightly:
a tooth at angle t from the feed direction cuts a chip fz·cos(t) and meets
material only at lateral offset r·sin(t) from the line, so from the
smallest lateral offset s of any stock cell the cutter can reach whose
upper bound is above the link depth (cell extent included), no chip is
thicker than that of a side cut with ae = r − s. The stretch feeds at
`feed_mm_min` · f(engagement) / f(r − s), with f(ae) = 2·√(ae/D − (ae/D)²)
(Sandvik Coromant, radial chip thinning), rounded down to 10 mm/min and
capped at `link_feed_mm_min`, so no chip is thicker than at `feed_mm_min`
and the clearing's radial engagement. Reported as `thinned_links` and
`thinned_link_mm`.

### Options

Default entry is `StockEdgeEntry()` (`RampEntry` with `AdaptiveClearing`
only). `retract_z_mm`/`feed_z_mm` work for raster,
offset and engagement_front clearing. `RestRoughing` machines only what earlier operations left
(`rest_tolerance_mm`, 0.01, is ignored), never repeating strokes proven already
cleared. Further options:

- Raster and offset clearing leave out passes whose whole sweep is proven to cut
  only air (reported); `omit_empty_cuts=False` keeps every pass. A pass is
  proven empty when the cutter's plan-view distance from the original stock
  rectangle exceeds its radius (exact for lines and arcs, so a ring rounding a
  stock corner is left out, #612), or when the committed stock under its whole
  sweep is clear. Each layer's clearing region is the stock outside the part's
  shadow, plus a band beside the stock just as deep as a stock-edge entry needs,
  2 × (cutter radius + helix radius) plus the radial allowance (the helix radius
  is the entry's `radius_mm`, or half the cutter radius when left automatic; a
  ramp entry adds none) (#609). The band runs beside a side of the stock only
  along the stretches where the layer's material reaches that side (material
  a wall of the part keeps from the side cannot be reached from beside it),
  grown by the same depth along it. Where the part's wall is the stock's
  own face nothing is beside it to cut, so no pass or link runs round it: a slot
  open at both ends of the stock is entered at its ends, not reached round the
  outside of the block (#612). From a stock-edge entry a layer goes
  straight to its first pass when that is faster, at the entry feed, than
  following its passes at the cutting feed, and the straight link keeps the
  cutter clear of the part as the entry's own link does; otherwise it follows
  its passes (#616). Material thinner than the
  radial allowance (or the tolerance) between the part and the stock's face is
  left for finishing like any other allowance, and a layer with no material
  outside the part has no passes. `engagement_front` plans
  its passes from the committed stock and takes no such option
  (`omit_empty_cuts=True` is refused).
- `require_part_at_first_depth=True` refuses a first layer above the top of the
  part (face the stock first).
- `clearing_tolerance_mm` sets the allowed construction error of each layer's
  clearing region; the operation fails if it cannot be kept.
- `stepup_mm` adds step-up layers: after each full `stepdown_mm` layer, layers
  at most `stepup_mm` apart climb back up through that layer's depth, each
  clearing only a band next to the part (the layer's shadow grown by three
  times the cutter radius plus radial allowance, which contains every point
  the full layer could not reach). With adaptive clearing a step-up layer goes
  on from where the layer below it ended: the cutter rises to it in the cut
  and links on at depth, and lifts out only where no link leads to its first
  pass (#26; `region_first=False` lifts out after every layer). The stair a full stepdown leaves on sloped
  and stepped walls shrinks to one step-up. Each step-up layer is reported
  with `step_up_of_z_mm`, the full layer it climbs from. Must be positive and
  smaller than `stepdown_mm`. Measured on the roughing test part (2 mm
  stepdowns, a frustum with walls 69 and 76 degrees from the floor): the
  greatest stair on the slopes goes from 2.13 mm to 0.63 mm with
  `stepup_mm=0.5`, for 18% more cycle time with adaptive clearing
  (`roughing-adaptive` against `roughing-adaptive-step-up`). The stair is
  the step-up's whatever the stepdown, so the layers themselves can be deep
  where the cutter and the cut allow it: the same part as one 8 mm adaptive
  layer with the same step-ups keeps the 0.63 mm stair in half the cycle
  time of the 2 mm layers without them (909 s against 1821 s,
  `roughing-adaptive-deep-step-up` against `roughing-adaptive`), with less
  planning time (4.2 s against 7.6 s). Whether a cutter takes its whole
  depth at the adaptive width is the tool's cutting data, which is the
  caller's.

### Roughing deeper than the flutes

Total roughing depth may exceed the flute length: each deeper layer is
prepared for its actual increment below the preceding layer, with a reserve
for conservative stock bounds. Above the flutes, every emitted move must keep
the declared shank and holder clear of committed stock. A move is admitted
when one of these proves each section above the flutes clear over the whole
move:

- whole-cell stock bounds (nothing in reach stands as high as the section);
- the cutter sweeps already committed. The section's sweep, everything within
  its radius of the move's path, must lie inside the union of the sweeps cut
  at or below the section's bottom, or outside the stock. A straight-shank
  end mill (shank as wide as the cutter) is therefore clear wherever the
  layers above cut: on a path that repeats theirs, exactly, with no margin
  (a line may run along several collinear earlier moves; an arc must be the
  same arc), and anywhere between their passes, as on a drafted or stepped
  wall where each layer's passes lie inside those above. Apart from exact
  repeats, the section is grown by the move's path error and every sweep is
  shrunk by its own (both of the order of the stock sweep's `tolerance_mm`);
  no other allowance is made, and nothing is inferred from samples.

A near-repeat is still refused when it cannot be proven by those certificates
(#228). A deeper pass offset by even one nanometre from an earlier path is
not that path: with a shank as wide as the cutter, its outer edge can extend
past the earlier nominal sweep. An offset smaller than the two paths' combined
error does not supply physical clearance. No tolerance is added to admit it,
and the planner does not silently snap or change the requested path.
Resolving such a job needs a proven path/assembly change, not acceptance of
unproven clearance.

Helical entries on deep layers (#562). A layer's helix is fitted on the
boundary of the region its cutter and helix fit in, so its swept disk
touches the outermost pass, the pass the layers above cut along the walls.
On a layer whose tip is the cutting length or more below the stock top
(within a 16-tolerance guard) the shank has to be proven inside that cut,
and a helix tangent to it leaves the proof no margin. There the helix
centres are taken `64 * tolerance_mm` further in, more than the two paths'
errors (each at most a tolerance and a rounding guard), so the committed
sweeps prove the shank; the proof is unchanged. Shallower layers keep the
tangent fit. A deep-layer entry that truly meets stock above the flutes is
still refused.

The same proof decides the stock sweep's cutting-length check and the
stock-contact verification of the shank, so a move the planner admits is not
flagged afterwards. A move whose shank or holder would enter stock that no
layer above removed is refused with a typed reach refusal naming the layer,
the tool part, the stock it would meet and the tip height. A wider shank or
low holder can therefore still prevent reaching the requested floor. In the
terms of Autodesk Fusion's shaft and holder modes (Fusion help, "Shaft and
Holder Modes reference": separate shaft and holder clearances; "Fail on
collision" aborts the toolpath when the safe distance is violated), this is
fail-on-collision with no added clearance, judged against the stock as the
run has cut it: the tool body may pass exactly where the cutter has been, and
nowhere else.
