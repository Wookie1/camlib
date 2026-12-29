# Surface finishing

[All operations](../operations.md) · finishing a mesh with the tool along the setup's Z. For steep walls see
[Waterline](waterline.md); for a tool that leans, [Five-axis](five-axis.md).

| Operation | Passes |
| --- | --- |
| [`Parallel`](#parallel-finishing-parallel) | straight rows |
| [`Morph`](#morph-and-flow-finishing-morph-flow_paths) | between two guide curves |
| [`Flat`](#flat-area-finishing-flat) | horizontal faces at their exact heights |
| [`Spiral`, `Radial`, `Project`](#spiral-radial-and-project-finishing-spiral-radial-project) | a spiral, spokes, or paths you give |
| [`Scallop`](#scallop-scallop) | offsets of the boundary, evenly spaced along the part |
| [`Geodesic`](#geodesic-geodesic) | exact constant distance along the surface |
| [`Pencil`](#pencil-pencil) | along inside corners and valleys |
| [`steep_and_shallow`](#slope-limits-and-steep-and-shallow) | waterline on the steep part, rows or a spiral on the rest |

The settings described under [Parallel finishing](#parallel-finishing-parallel)
(arcs, links, stock to leave, containment, scallop height, air passes, depth and
entries) are the other patterns' too, except where they say otherwise.

## Parallel finishing: `Parallel`

Required: `surface` (`SurfaceMesh`), `floor_z_mm`, `stepover_mm`,
`clearance_z_mm`. Ball end mill raster along `axis` following the surface.
`path_error_mm` (0.005) bounds how far the path may deviate between computed
points; `safety_margin_mm` (0.005) keeps the tool that far above the exact
no-gouge height; `stock_to_leave_mm` leaves material. In a direct comparison
with OpenCamLib's drop-cutter on the same mesh, camlib's tip stayed between
+0.0046 and +0.0099 mm above the exact no-gouge height.

`floor_z_mm` is the lowest Z the finish follows: facets below it are clipped
there, and a flat plane at that height stands for everything below. It may be
the height of a flat face of the part (a dome's base, a pocket's floor).
Tessellators put the vertices of such a face a rounding either side of its
height; where a facet's vertex lies just below the floor, clipping gives two
points on the floor a rounding apart. Those points (both on the floor, at
most `tolerance_mm` apart) are merged, and their distance is added to the
mesh's `surface_error_mm`, which every offset from the surface includes and
the report gives. A clipped piece that would still be below the
`tolerance_mm` resolution is refused, naming the floor and asking to move it
off that height or to supply a mesh that meets it cleanly.

### Arcs and helices: `fit_arcs`, `fit_helices`

Set `fit_arcs=True` on eligible ball-end curved finishing operations such
as `Spiral` to fit constant-depth XY cutting runs. The planner bounds the
distance from the entire line run to each arc in both directions and
rechecks continuous clearance and path excess with that bound. Runs with
slope, rest or machining limits, and cuts requiring live-stock flute-depth
admission continue to use lines. The report counts fitted arcs. A run is at
one depth to within rounding (the heights of a pass lifted onto a level CAD
face come out a few 1e-15 mm apart, and a level facet's own corners likewise;
what they differ by is counted in the arc's band), and one arc takes up to
128 chords: a circle projected on a flat top is three arcs (#23; it was 284
lines). A `Spiral`, `Project` or `Morph` pass is chorded twice from the same
curve: at the whole path error, as without the option, and at 3/16 of it, to
leave room for the arcs. The passes themselves (how many, where, and how they
are linked) are those of `fit_arcs=False`. A pass is cut in the finer chords
only where the arcs make that fewer moves; where none fits, as on a sloping
plane, it is cut move for move as without the option, so `fit_arcs=True` adds
no blocks. Passes cut as arcs beside passes cut as chords are the stepover
apart to within the path error. Where the pass at the whole path error cannot
be planned, the finer one, which is proven on its own, is cut. Beside the
part, where the ball rests on the machining base and on no face, level runs
are fitted as well (#40): the ball cannot go below the base, so there is
nothing more to bound a chord against (a spiral round a 60 x 50 mm block: 209
arcs there for 850 of its 2,350 lines; the rest is where the ball rolls over
the block's edge).

`fit_helices=True` (with `fit_arcs`, #40) also fits runs that climb: a turn of
a spiral on a slope is cut as a helix, a G2/G3 block with a Z word, its
height linear in the angle about the arc's centre. What the run's own heights
are off that line is counted in the arc's band with its distance from the
run in plan, and each climbing chord is bounded against the part by its own
contact, in pieces where one support does not reach its ends. A spiral over a
20 mm dome on a 60 x 50 mm block, 0.5 mm pitch, posts in 379 blocks with it
where its lines were 8,418 (172 helices on the dome). Two things decide how
much is fitted. The mesh: the ball's path follows the facets, and an arc may
be half the path error (0.0025 mm by default) off its run, so on a mesh
coarser than that the path wanders more than a helix can follow (the same
dome meshed to 0.01 mm: 266 helices, and 3,045 of its 8,279 lines left);
give curved faces a mesh as fine as the arc's band if helices are wanted. And
the controller: a helix whose climb is under the post's output resolution is
refused at posting ("helix pitch collapses at output precision"), which is
why this is its own option. The report gives `fitted_helices`.

On `Parallel`, `fit_arcs=True` fits the rows of an axis raster in their own
vertical plane (#39): a row along X over a dome, a fillet or a cylinder is
arcs in the XZ plane (G18), a row along Y in YZ (G19). A row is otherwise
two points, split as it is cut wherever the path error needs it; with the
option it is first given the vertices an arc needs (points a cutter radius
apart, each stretch halved while the ball's height at its middle is more
than a quarter of the arc's band off the chord), and the fit and the proof
are then the same as for the other patterns, in the row's plane. Where no
arc fits the chords are merged again as far as the path error allows, so a
row over a flat is still one line. Measured on a 60 x 50 mm block with a
20 mm dome, 0.5 mm stepover: 9,365 chords to 405 arcs and 1,642 lines, the
dome left as the lines left it (within 0.006 mm); posted, each arc is one
`G2`/`G3` block in G18. Rows at a `pass_angle_deg` off the axes lie in no
machine plane and stay lines, as do rows under slope, rest or machining limits.
To retain G2/G3 where the machine and post precision allow it, use
`LoweringOptions(native_arcs=True)`. Existing stock, machine and
decoded-program verification still apply to the posted output.

### Links between passes: `link_within_mm`

Links between passes: the rows of a to-and-fro `Parallel` raster are joined
at their ends by default (#39), at two stepovers: a row ends a stepover from
where the next begins, and the cut along the part between them takes the
place of a retract, a rapid and a new entry for every row.
`link_within_mm=0` turns that off (every row entered and left on its own),
and a value sets the reach. The other patterns are not linked unless asked:
`link_within_mm=` (#693; on `Parallel`, `Spiral`, `Radial`, `Morph`,
`Project` and `Pencil`) joins a pass to the one before by the straight way
between their ends where they are no farther apart than that, at most two
cutter diameters. The link is then a chord of the pass like any other: lifted
onto the part, split where it needs it, proven for clearance and path error,
and cut at the cutting feed. No link crosses what the slope limits or the
machining limits leave out; one may cross what the rest threshold left out,
where the stock is already down. The rows of a to-and-fro raster (not
`one_way`, whose rows start a row's length from where the last ended) are
also cut in the order that travels least: after each, the piece with an end
nearest, from that end, one a link reaches before one it does not. Rows that
slope limits cut into pieces are then cut piece by piece, down one side of
what divides them and back up the other, instead of row by row across it.
Other patterns keep their order and direction. The report gives
`linked_passes`, and `rows` counts the passes left. Measured: the `parallel`
benchmark's roof with `link_within_mm` at two stepovers, 41 retracts to 6,
427 mm of rapid to 21, cycle time 335 s to 175 s, the same material removed
and left; the shallow half of steep-and-shallow on a dome, 232 passes to 32
and 8.1 m of rapid to 1.0 m. `Scallop` and `Geodesic` link their own passes
and refuse the option.

### Pass direction: `one_way`, `cutting_sense`

Pass direction: rows run along `axis`, stepping from the low to the high end
of the other axis. By default they alternate (zigzag: the first row from the
low end of `axis`, or from the high end with `reverse=True`, the next one
back). `one_way=True` cuts every row in the same direction (the first row's):
after each row the tool leaves the stock, retracts, returns over the part at
`retract_z_mm` with a rapid and enters the next row from the same side. The
return is a link like any other (never a feed move over the surface) and is
checked as one: stock contact, fixtures and machine limits. It applies to
slope-limited and rest finishing rows too, and is refused for the other
patterns, which have their own direction. The rows are zigzag's rows, each
held to the same path error, safety margin and clearance proof (either way a
row lies between the exact no-gouge height and `safety_margin_mm +
path_error_mm` above it), so the surface left is zigzag's within that
tolerance; only the direction and the longer links differ. Other CAM systems
offer the same choice for parallel passes: Autodesk Fusion's Parallel strategy has a Direction parameter "to create only
climb cuts or only conventional cuts"
([Generate a Parallel toolpath](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/3D-PARALLEL-STEPS.htm)),
and FreeCAD CAM's 3D Surface operation separates the `Line` cut pattern (one
direction) from `ZigZag`
([Surface.py](https://github.com/FreeCAD/FreeCAD/blob/920d14763241267340e755f3d3b6ece8ef60fa43/src/Mod/CAM/Path/Op/Surface.py)).
With one-way rows the uncut material is always on the same side of the tool.
The spindle turns clockwise (M3), so material on the right of the travel is
climb milling and on the left conventional: `axis="x"` cuts conventional and
`axis="y"` climb, and `reverse=True` swaps each. `cutting_sense="climb"` or
`"conventional"` sets `reverse` to match (it needs `one_way=True`, and a
`reverse` that disagrees is refused). (On a slope the ball also
cuts uphill or downhill; that depends on the surface, not on this option.)
The report has `one_way: true` when it is set.

### Floor stock apart from wall stock: `axial_stock_to_leave_mm`

`axial_stock_to_leave_mm` (#618) sets the floor stock apart from the walls'
(`stock_to_leave_mm`, which otherwise sets both), as established CAM's axial
and radial stock to leave.
- **Ball:** the ball rests on the part offset by the radial stock, then stands
  the difference higher, or lower. A wall keeps the radial stock, a floor the
  axial, and a plane at angle θ keeps radial + (axial − radial)·cos θ.
- **Proofs:** every clearance and accuracy proof runs on the path at the
  radial stock, exactly as without the option. The path cut is that proven
  path moved up or down by the difference. A centre moved by d is at most d
  nearer the part, so a lowered path still keeps the axial stock.
- **Flat and bull nose:** their radius and corner grow by the radial stock, and
  their tip lifts by the axial.
- Air omission and rest finishing measure heights with the axial stock.
- Arc fitting is not used when the two differ. Its two-ball tube assumes a
  single offset.
- The report gives `axial_stock_to_leave_mm` when it differs.

### What a containment holds in: `contain_by`

`contain_by` (#618) says what a containment (`Limits(contain=...)`) holds in,
as established CAM offers it ("tool inside the boundary", "tool centre on the
boundary", a contact-point boundary for finishing a selected area):
- `"cutter"`, the default, keeps the whole cutter inside.
- `"center"` keeps the tool centre inside, so the cutter may reach a radius
  past the boundary. Each sample's centre clears the boundary by half the
  sample spacing, so the whole stretch between samples is proven inside.
- `"contact"` keeps a ball's contact point with the part inside, so the
  boundary selects the finished area of the surface. The contact point is
  decided at each sample, at most a quarter of the ball radius apart, and must
  clear the boundary by half that spacing. Between samples it moves with the
  surface, and on a sharp concave edge it can jump. It is a selection of where
  to finish; the cut itself is lifted and certified against the part as
  everywhere. Ball end mills only.

Avoid areas always keep the whole cutter out. `contain_by` without a
containment is refused. The report gives `contain_by` when it is not
`"cutter"`.

### Stepover from the finish wanted: `scallop_height_mm`

`scallop_height_mm` (#618) sets the stepover from the finish wanted, in place
of `stepover_mm` (leave that 0), for every pattern that takes a stepover. Two
arcs of the cutter's round, radius `rc`, a spacing `s` apart on a flat leave a
cusp `h = rc - sqrt(rc^2 - (s/2)^2)`, so `s = 2 sqrt(h (2 rc - h))`. Its
first-order form `h ~ s^2 / (8 rc)` is the tool maker's (IMCO, "Adjustments
for Ball Nose End Mills"). A ball's round is its radius. A bull nose's is its
corner radius, which governs on slopes; on a flat its flat bottom leaves less.
Flat end mills leave no round scallop and are refused, as is a height of `rc`
or more. On slopes a raster's cusp grows with the slope, and
`slope_aware_stepover` keeps it. The report gives `scallop_height_mm` and the
`scallop_stepover_mm` it set.

### Pass angle: `pass_angle_deg`

`pass_angle_deg` (#618) sets the raster's pass angle in degrees from +X, in
place of `axis`. 0 and 180 are `axis="x"`, and 90 and 270 are `axis="y"`,
planned exactly as those. Any other angle runs the rows along it, taken in
0..180, and steps them toward the angle plus 90 degrees, to the rows' left.
One-way rows then cut conventional and reversed rows climb, as along X, and
`cutting_sense` sets `reverse` to match. Each row is its line's chord across
the stock grown by the ball radius, the same extent the axis rows have. A row
that only touches a corner's rounding is left out. The rows are cut and entered
as the other patterns' passes are, and `slope_aware_stepover` spaces them by
the slope across them. The angle applies to the raster pattern only, and an
`axis="y"` that disagrees with it is refused. The report gives
`pass_angle_deg` for an angle along neither axis.

`pass_angle_deg="auto"` (#39) has the angle chosen for the part, for the least
time at the same finish. The operation is then planned and checked exactly as if that angle
had been given. It works with everything a raster takes: rest finishing,
machining limits, slope limits, a scallop height, slope-aware stepover, one-way
rows, and flat and bull-nose end mills.

What an angle costs is worked out from the part, without planning a pass:

- **Path.** Where the surface the cutter runs on climbs with gradient `g`, rows
  along the unit vector `u` a stepover `p` apart take
  `A sqrt(1 + (g.u)^2) / p` of path over a plan area `A`. That surface is
  measured once on a grid over what the operation cuts: its containment, avoid
  areas, slope limits and rest stock, judged by the rule its passes are cut by.
- **Finish.** On a facet with unit normal `n` the rows lie
  `p / sqrt(nz^2 + (n.u)^2)` apart: `p` where it slopes along them,
  `p / cos(slope)` where it slopes across them. The ridge goes with the square
  of that. Each angle's time is taken at the stepover that would leave the mean
  ridge the best angle leaves at the stepover given. The mean is over the area
  of the part's facets, as A. Vijayaraghavan, A. M. Hoover, J. Hartnett and D. A.
  Dornfeld take it (*Improving endmilling surface finish by workpiece rotation
  and adaptive toolpath spacing*, International Journal of Machine Tools and
  Manufacture 49, 2009). With `slope_aware_stepover` the rows keep the ridge
  themselves, and each angle is taken with the rows that option gives it.
- **Rows and entries.** The runs the rows are cut in, each ending in a turn,
  follow from the outline of what is cut. The rows are laid over it and joined by
  the rule the plan joins them by. A run that is not linked to the one
  before (`link_within_mm`, one-way rows) costs a plunge from the feed height and
  the lift back, at the operation's feeds.

On one plane every direction costs the same: path and row spacing multiply to
the plane's area whichever way the rows run. A direction is better where it
keeps the spacing even over the whole part, and where it leaves fewer rows to
turn at. So a half cylinder is cut across its axis, a gentle crown and a level
plate along their length, and walls sloping all four ways at 45 degrees to
them. Upright walls do not count: no row is laid over them, and rows parallel to
one leave it stepped by up to the stepover. Finish them with `Waterline`.

Angles within 2% of the least time are not told apart. The estimate treats the
rows as a continuum, and at fifty rows one row more or less is 2%; nor does the
operation know how a machine slows down for a turn. Of those the angles with the
fewest rows are kept (to 2% and one row), of those the ones with the lowest mean
ridge at the stepover given (to 2%), and of those the rows along X, then Y. The
angle is a whole tenth of a degree, the same for the same part, stock and
operation on every platform and any number of cores.

- `stepover_mm` is cut as given: the choice does not change it. The figures for
  an equal finish only compare the angles.
- With `fit_arcs` where arcs can be fitted (a ball without limits or rest), the
  choice is between X and Y, since other rows lie in no machine plane.
- One-way rows cut climb or conventional by their angle, so state
  `cutting_sense`; the engine sets `reverse` once it has the angle. Without it
  the rows run as `reverse` says.
- Refused with an `axis` other than `"x"`, with `cutting_sense` and `reverse`
  together, and off the raster pattern. A part too steep for slope-aware rows at
  every angle is refused as it is at a given one.
- Not counted: rapids, since an operation declares no rapid rate, and the links
  between rows and the last row, which for a convex area come to half its
  outline at any angle.

The report's `pass_direction` gives `angle_deg`, the `reason`, `area_mm2` (the
plan area the rows are laid over), `angles_compared`, and `candidates`: for every
15 degrees and each angle the choice was between, `seconds` and `path_mm` for the
equal finish, `rows`, `entries`, and with an even stepover `mean_ridge_mm` at the
stepover given and `equal_finish_stepover_mm`. An angle whose rows cannot be laid
out has `refused` in place of `seconds`.

### Passes through air: `omit_empty_cuts`

Stretches of a pass that cut nothing are left out (`omit_empty_cuts`, on by
default for Parallel and every pattern; `False` keeps every pass whole). A
3-axis cutter's tip can never be lower than the part's highest facet over its
XY, less the mesh's `surface_error_mm`, plus `stock_to_leave_mm`. Where that is
above the original stock top, the whole cutter is above the stock there. A face
that is the stock's own top finished with stock to leave is the usual case: the
passes would run that far above it. Each facet's height is linear along a pass
segment, so those stretches are exact intervals, not samples. A stretch is
measured along the pass, across the ends of its segments, so a pattern pass made
of short chords loses its air as a raster row does (#626). An air stretch
shorter than the cutter radius is kept, since cutting through it costs less
than a retract. The rest of each pass is cut as its own pass, entered and left
as slope-limited passes are. The report gives `empty_cut_mm` and
`empty_cut_stretches` when any are left out (#613).

### Closer rows on slopes: `slope_aware_stepover`

Set `slope_aware_stepover=True` to use the ball-end raster's `stepover_mm`
as the flat-surface maximum. Each interval is reduced by the cosine of
the greatest cross-track facet slope over its proposed strip and cutter
reach. This follows the [steep-area stepover approach in Autodesk Parallel
finishing](https://help.autodesk.com/view/fusion360/ENU/?contextId=MFG-REF-3D-PARALLEL-CMD).
The report records this option and the maximum generated row pitch.
Whole-target ridge height still requires the independent material check,
including at joins, fillets, and unreachable areas.

### Depth

Depth: when the remaining stock stands no higher above `floor_z_mm` than the
cutting length, every pass is within the flutes. Where it stands higher (a
part taller than the flutes, after roughing), each feed move is checked
instead: the neck, shank and holder sections stay above the committed stock
under them, so only a pass that really cuts deeper than the flutes is refused
with a typed reach refusal naming the section, the obstruction's top and the
tip Z (the message names the move's start and end and the stock cell that
stands in the way). The check is conservative to whole stock cells: a cell
counts when it stands above a section's bottom and any point of it may lie
within the section's radius of the tool axis anywhere on the move. For a
straight move the distance is taken to the cell's own rectangle and the tip
height is the lowest along the stretch of the move that comes within reach
of that cell (both exact bounds); for an arc or helix it is the distance to
the cell's centre less its half diagonal, at the move's lowest tip. A cell
the edge of an earlier cut crosses keeps its full upper bound, so before
refusing, the move is also tried against the cutter sweeps already committed
(the proof described under [3D roughing](roughing.md#3d-roughing-roughing-restroughing)): a
section whose whole sweep lies inside what earlier flat passes cut at or
below its bottom, or outside the stock, meets nothing. That is how a holder
passing a few tenths of a millimetre from a roughed wall, or a shank beside
the stock's outline, is admitted, and a pass that does meet the wall is
still refused, naming the cell. The stock sweep's own cutting-length check
judges straight moves by the same rectangle and tip bounds. `steep_and_shallow`
can then take the part's lowest point as its floor. Waterline is admitted the
same way.

### How a pass is entered

Pass entries: a row (or a pattern pass, or a re-entry after a gap) is entered
by a vertical plunge only where the live stock under the cutter's lower face
stands no more than `tolerance_mm` above the entry. The stock cells bound
that: each cell counts up to its highest point at its nearest point to the
tool axis anywhere in the footprint. A cell whose upper bound is no higher
than the part's own highest point within it (plus `stock_to_leave_mm`) is
stock finished to size, which the cells cannot tell from the part: it is not
counted. That is the bound's resolution, and its cost: a plunge may touch up
to one cell's worth of slope-induced stock (the part's height range across a
cell, about the cell size times the surface slope). The run report gives the
largest such excess as `max_admitted_plunge_mm`. Where stock stands higher,
the pass is first entered from the side: back along its own first segment,
or straight away from the stock's box when it starts beside it, up to four
cutter radii, the cutter plunges where it meets no such stock (in air), the
machining limits allow the plunge and the lead, and the horizontal lead at
the entry height to the pass is proven clear of the part (`side_entries`).
Failing that, the pass is entered by the declared `entry=RampEntry(angle_deg,
min_length_mm=..., feed_mm_min=...)` (as `Flat`, `Pocket` and `Contour` take
it): the cutter comes down through air to the stock's top over the path the
ramp follows (the raster row's line, or the pattern pass's own path), then
zigzags down that path at the declared angle and feed, never below the
part's contact along it, every move proven clear of the protected part; the
report counts them as `ramped_entries`. A Scallop or Geodesic pass that
cannot be entered where it was given to start (a ramp cannot come down along
a path that climbs: the fill pass from a hollow's bottom out to its rim, a
ring that dips into a hollow) is taken from another end before anything is
refused: a ring from its highest point, then from each quarter of the way
round, its direction kept; an open geodesic pass from its other end
(`retaken_passes`). A pass too short for that ramp (it
would have to turn back on a span shorter than `min_length_mm`: a fragment a
fraction of a millimetre long where a pass meets the region's edge, #586), or
whose path has stock above the feed height, is ramped into along its lead-in
line instead, as Waterline enters its runs too short to reverse a ramp on
(#392): the line back along the pass's first segment from its entry (or
straight away from the stock's box when the entry is beside it), the line a
side entry leads in along. That is FreeCAD's ramp entry dressup's "path that
comes after the plunge", here the lead-in followed by the pass. The cutter
comes down through air to the stock's top over that line (at or below the
feed height), runs along it to where the ramp starts, and zigzags down it to
the pass's entry: every leg within the declared angle and, where it turns
back, at least `min_length_mm` long (one leg where the line is long enough;
the line is at most four cutter radii long, so a `min_length_mm` longer than
that leaves only a one-leg ramp), never
below the part's contact, every move proven clear of the protected part, and
the plunge, the move along the line and every leg within the machining
limits. The report counts them as `lead_in_ramps` (also in
`ramped_entries`). There is no fallback to a plunge. The operation is
refused, naming the operation's pattern (`geodesic finishing geo: ...`), the
pass, the stock above it and the fixes, when no entry is declared, when the
pass is one-way (a zigzag would cut back along the row), when the ramp fits
neither down the pass's path nor along its lead-in line, and when a ramp leg
is not clear of the part. Rough or rest-rough the area first so the finishing pass starts in
cleared stock, declare an entry, or use finer stock cells when the cell bound
is pessimistic (next to steep walls coarse cells can overstate the depth).

### Flat and bull-nose end mills

Flat and bull-nose end mills work too (raster and the spiral, radial and
project patterns). Their contact with each triangle is exact (facet, edge and
vertex), and every move between computed points is proven not to gouge: per
triangle, the contact along a straight move is concave, so its highest point
is found exactly and compared with the tool. Their finishing error is sampled
along each move (`max_sampled_path_excess_mm` in the report, where a ball end
mill reports the certified `max_certified_path_excess_mm`). Slope limits, rest
finishing, pencil and scallop passes need a ball end mill and are refused for
other cutters.

## Morph and flow finishing: `Morph`, `flow_paths`

`Morph(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm, from_path,
to_path)` cuts passes interpolated between two XY guide curves (TracePaths,
both followed from their starts), no two neighbouring passes more than
`stepover_mm` apart anywhere: a blend between two edges or rails. Passes are
followed on the surface like `Project`, with the same proofs.

The two paths' directions matter: each pass goes from a point of `from_path`
to the point as far along `to_path`. Give both running the same way (two
rails both left to right). Two open paths that run opposite ways are joined
start to end, so the passes cross between them and the surface beside the
paths is left uncut; a path taken from a CAD edge has whichever direction the
model stores. camlib plans what was asked and says so with a `CamWarning`
naming the operation when the paths' ends are closer joined start to end
than start to start: reverse one path.

The stepover is measured seen from above, where the paths are farthest
apart. Two options change that (#43), both off unless asked for:

- `slope_aware_stepover=True` (ball end mills) measures it along the part,
  through the points the ball touches: more passes where the part slopes
  across them, and in a hollow, where the ball's contact moves farther than
  its centre; fewer on a dome, where it moves less. Between each two
  neighbouring passes the contacts are nowhere more than `stepover_mm`
  apart, and they are that far apart where the part makes them farthest;
  the passes are whole blends between the two paths, so elsewhere they are
  closer, as the part's shape makes them. Measured on a 12 mm hollow with a
  6 mm ball at 0.5 mm, passes across it: 0.67 to 0.86 mm between contacts
  seen from above (21 passes), 0.48 to 0.49 slope-aware (31 passes). Where
  the ball jumps from one face to another (a crease, the foot of a wall) the
  part between its two contacts is not its to cut, and adds no passes. The
  contacts are taken with the contact normal averaged over half the ball's
  radius along the way across, because on a triangle mesh the contact hops
  from facet to facet. The report gives `morph_levels`, the number of
  blends.
- `skip_crowded_passes=True`: where the paths close in, the passes crowd
  (half as far apart where the paths are half as far apart). A pass is then
  left out over the stretches where the passes that stay either side of it
  are within a stepover of each other: every other pass first, then every
  other of those left, and so on. What is cut is nowhere more than a
  stepover from the next pass and, apart from short stretches kept so a pass
  is not broken up (less than two stepovers long), not less than half of
  one. Both paths are always cut whole. Each kept stretch is a pass of its
  own, entered and left like any other. The report gives `morph_left_out`
  (stretches) and `morph_left_out_mm` (their length seen from above). The
  two options work together: the crowding is then judged along the part.

A region with four boundaries takes two more paths (#43):
`start_side_path=` from `from_path`'s start to `to_path`'s start, and
`end_side_path=` from `from_path`'s end to `to_path`'s end (either may be
given running the other way; both or neither; a side that does not join the
paths' ends is refused by name). Every pass then starts on the first side
and ends on the second, blended between all four boundaries: the bilinearly
blended Coons patch (S. A. Coons, *Surfaces for Computer-Aided Design of
Space Forms*, MIT MAC-TR-41, 1967), which moves each straight blend by what
the side curves are off the straight lines between their ends. With straight
sides it is the two-path morph. The stepover is then measured along the
curved lines across the passes, and no two neighbouring passes are more than
`stepover_mm` apart along them. camlib does not check that the four
boundaries enclose a region without folding over: paths that cross give
passes that cross.

`camlib.cadquery.flow_paths(face, stepover_mm=..., ball_radius_mm=..., along="u")`
turns a CAD face's own parameter lines into XY paths at most `stepover_mm`
apart (seen from above), for `Project`: flow finishing that follows the face's
shape. The face only shapes the passes; the surface mesh decides the heights
and the clearance proof. `slope_aware_stepover=True` (#43) measures the gap
between the lines on the face itself instead of seen from above, so they are
at most `stepover_mm` apart along a sloped face (lines that far apart seen
from above are 1 / cos(slope) farther apart on it); with `ball_radius_mm`
the ball touches the face on those lines, so that is the spacing of the cut.

`ball_radius_mm` is required: it says where the ball goes on each line.
`Project` puts the ball's centre on its paths, and on a sloped face the ball
touches the face R x sin(slope) inward of its centre. With the ball's radius
(the Project tool's), each path point is the face point moved out along the
face's outward normal by that radius, so the ball resting there **touches the
face on its line** (contact lines, as `Geodesic`'s contact mode); the passes
then reach the face's lower edge and finish it wherever the ball can reach
(#584: a 51-degree cap's foot was left at the roughing allowance over a band
about 2 mm wide). A face that faces down where a line runs (an undercut), or
has no normal at a sample, is refused by name. Contact lines along a sloped
face's edge lie outside the face seen from above, by up to R x sin(slope):
where the face reaches the stock's edge, such a line is just outside the
stock's XY, and `Project` cuts it as it does any other (a path may run up to
the cutter's radius outside the stock, as the other patterns' passes do; one
that goes farther, where the cutter meets no stock, is refused naming the
point and the stock's extent). `ball_radius_mm=None` keeps
the ball's centre on the lines: a band of about R x sin(slope) along a sloped
face's lower edge is then never touched, and nothing reports it.

## Flat-area finishing: `Flat`

Required: `surface`, `floor_z_mm`, `stepover_mm`, `clearance_z_mm`. Finds the
horizontal faces above `floor_z_mm` (faces within `level_tolerance_mm`, 0.001,
form one level) and finishes each level at its exact height plus
`stock_to_leave_mm`, top level first, with a flat center-cutting end mill in
contour-parallel offset passes, outside in. Every pass is climb milled with a
clockwise spindle: cut outside in, the stock still to cut lies inward of each
ring, so outer loops run clockwise and hole loops counter-clockwise, keeping it
on the right of travel. The region of tool centres resting on a level is the
level's shadow grown by the radius less one stepover (none at a stepover of a
radius or more), so past an open edge the outermost pass runs that far outside
the face and its disk takes one stepover of it like every later pass, minus the
shadow of everything standing above it grown by the radius plus
`radial_stock_to_leave_mm` (default 0) plus its stated errors, so near walls
the tool stays a radius plus the radial stock away and cuts only the horizontal
faces: the walls keep their radial stock for a wall finish. Flat covers small
notches between straight facets of the protective shadow with a
validated outer envelope before expansion. This can only add protection, with
the displacement included in the boundary error, and the cuts are still
checked against the original part. An erosion that fails to advance or leaves
area beyond the component's geometric depth limit refuses the operation.
The inward offsets at
0, `stepover_mm`, 2 `stepover_mm`, ... are the passes; after the last one, a
core deeper than a radius is covered by half-step passes while it lasts, and
where an offset pinches off in a corner between two boundaries of the region
(the surviving ring stretches more than a diameter apart) a half-step pass is
added too, so the disk covers every reachable flat point at stepovers up to the
cutter diameter. An inner pass is planned only while floor remains deeper than
the passes before it reach (more than a sliver thinner than the offset kernel's
stated error, which it cannot tell from a line), and it is cut only along the
stretches whose disk reaches that floor, less what the passes already kept at
its depth sweep. Each kept stretch's sweep is taken as one region, the disk
swept along the whole connected stretch (short arcs by chords within the
planar kernel's chord error, longer arcs on their own by chords of at most
0.01 mm sagitta, the radius reduced by the chords' sagitta), never more than
the disk covers; along a finely faceted wall a stretch has thousands of
strokes.
Floor remaining between those cutter sweeps stays eligible for
subsequent passes, even where the remaining strip is narrow. Where the loops of two sides meet exactly, as in
a channel as wide as a whole number of passes, their offset is a line, which is
no region: the loop is taken up to 48 `tolerance_mm` deeper, where the line is
gone, and strips thinner than the construction can vouch for are left out.

Beside what stands above the level the loops do not always reach the whole
flat: a ledge narrower than the outermost pass hangs out past its open edge has
no centre in the region at all. The floor they leave there is finished by a
pass along the wall (a radius plus the radial stock from it), cut only over
that floor; `ledge_loops` counts them. Any point of the flat that some allowed
centre reaches is thus under a pass. Floor that none reaches, a channel, a
notch or a pocket narrower than the cutter, is listed in the report as
`unreached`: each place's `z_mm`, `min_mm`, `max_mm` and `area_mm2`. (The
rounding a cutter leaves in a corner of 90 degrees or more is not, nor a place
under 0.01 mm².) Use a smaller cutter there.

A gap between two kept stretches is cut through when that
takes no longer than a new entry's descent from the feed height at the plunge
feed, or is at most two stepovers. Offset loops are cut as arcs (the offsets'
cavalier bulges), an arc proven by its chords, each chord held to the same
proof with radius r + sagitta, and emitted as arc blocks when every chord
proves; when a chord fails, the arc's circumscribed polygon (tangent edges
whose vertices stray at most 0.005 mm outside the arc) is tried next, each edge
proven as a straight cut, before falling back to the chords; a chord that
cannot be proven is halved down to a sixteenth of the loop, and what still
fails is dropped into `dropped_length_mm`, the loop continuing as open pieces.
A cut is kept only where the highest point of the part under the tool's swept
disk is not above the cut (computed exactly per facet). Per connected
component, nearest first, the passes are cut at growing offset depth (the
outermost ring first); at the same depth outer boundary loops before hole
loops, then nearest first, and each loop starts at its vertex nearest the tool.
Where the offsets split a level into separate areas (the strips either side of
a boss), each area is finished, outside in, before the tool crosses to the
next: a loop or a kept stretch of one waits only for the shallower ones whose
swept disk overlaps its own, and of those whose turn has come the nearest is
cut next. This order is used when it needs fewer entries than the plain depth
order, or as many with less travel. Kernel artefacts are not cut as moves of
their own: a run of strokes on one circle (straight chords, or chords mixed
with micro-arcs) is refitted as one arc, and a straight stub under 0.005 mm is
absorbed into its straight neighbour. Consecutive pieces join into one chain by
a straight link at the cut height and cutting feed when the link is at most two
stepovers long, passes the same proof and lies inside the machine limits;
otherwise the chain ends (retract, new entry). Where a side of the chain's
first pass has no live stock above the cut (beside an open edge, or floor
earlier passes have finished), the chain is entered by a vertical plunge
through air and a quarter-circle lead-in of the tool's radius, tangent to the
pass at its start: flat at the cut height and cutting feed when the plunge
point lies a radius beside the face, otherwise a helix that stops above the
finished floor (radius × √2 × the tangent of the declared ramp angle) and
descends to the pass at no more than the ramp's angle over its chord, at the
ramp's feed (with no ramp declared that side does not qualify). The arc is
proven clear of the part by its chords at radius r + sagitta and must lie
inside the machine limits. A chain ends with a flat tangent quarter-circle
lead-out of the tool's radius where the disk at its end touches no stock above
the cut; otherwise it retracts at the pass's end. The report counts them as
`arc_lead_ins` and `arc_lead_outs`. Every vertical plunge that lands in air
(side entries, arc lead-ins, plunges at a chain's start) stops a tool radius
higher and a radius back along the move that follows, and turns to horizontal
on a quarter circle of the tool's radius in the vertical plane of that move
(one XZ or YZ arc when the move runs along X or Y, otherwise its chords within
5 microns), at cutting feed; the span is proven clear of the part and of live
stock at the landing height and inside the limits, otherwise the plunge comes
straight down. The report counts these as `rounded_plunges`. Because a rounded
plunge reaches the floor moving sideways, a plunge may also land over the
level's face where no stock stands above the pass: there the arc lead-in is
flat, and a pass start with no stock above it is plunged and turned instead of
ramped. A helical lead-in, or a ramp, is used only where the turn does not fit.
Otherwise a chain is entered beside the level's face where the flat is open
(side entry in air): the tool rapids over a point a quarter to two radii
outside the chain's first loop, away from the region, where no stock stands
within the disk above the cut, plunges vertically through air to the cut height
and leads in at cutting feed. Where no such point exists it plunges vertically
at the chain's start when no live stock stands above its height there (within
`tolerance_mm`). A pass start under no more stock than an arc ramp can take is
entered by one smooth descent along the pass's line, as with a plunge and an
arc lead-in: the tool plunges through air, an arc of its radius turns it to the
declared ramp angle above the stock, a straight leg at that angle goes through
the stock, and an arc of its radius turns it level onto the pass. The stock is
never met steeper than the declared angle, and the whole descent starts at most
four tool radii behind the pass start (about half a millimetre of stock at 3
degrees). On a level deeper than the flutes it is taken where what is over them
is proven clear along the whole of it, and so is the turn of a rounded plunge. Where the stock beside a wall is too tall to ramp along the pass, the
arc ramp comes down beside the pass start on its open side instead and the tool
turns into the pass on a level arc lead-in. A closed lap with no such room at
its start is entered the same way at the middle of one of its straight sides,
and the lap starts and ends there. Deeper stock is ramped along the pass as
follows. Where stock does (roughing left it, or the stock was not cut there
yet), the chain is entered by a ramp, and only if the operation declares
`entry=RampEntry(angle_deg, ...)`: the tool plunges through air to the top of
the live stock over the stretch of the chain's first loop the ramp travels (the
highest cell bound anywhere along that stretch; the whole loop when the ramp
has to reverse on it), then zigzags down along that loop at no more than the
declared angle (over each move's chord, so a leg along an arc descends a little
shallower) and at the entry's `feed_mm_min` (default the plunge feed); a zigzag
that has to reverse needs the entry's `min_length_mm`. Every ramp point lies
above the proven loop, so it clears the part like the loop does; the report
counts ramped chains as `ramped_entries`. Nothing is plunged into stock on any
path: a chain with stock above it and no declared entry, a ramp that does not
fit (too short a loop, an angle too shallow for the loop, or stock above the
feed height) is refused, naming the chain, its length and the stock above it.
The `flat` benchmark runs on a blank roughed to 0.1 mm over the flats and
declares a 3 degree entry. The report gives the levels, `loops` (closed offset
loops planned), `rows` (loops cut, counting the open pieces a split loop
leaves), `runs` (chains), `links_at_depth`, cut length, `runs_completed`,
`ramped_entries`, `arc_ramps` (arc-ramp entries, also counted in
`ramped_entries`), `arc_lead_ins`, `arc_lead_outs`, `rounded_plunges`, and any
length that could not be proven clear (`dropped_length_mm`). `axis` is still
accepted so old jobs load, but no longer orders anything.

### Chosen floors: `floors`

Optional `floors` selects horizontal CAD trims in work coordinates as
`FlatFloor(z_mm, region)` values. The region carries its outer loops,
holes and boundary error. `camlib.cadquery.flat_floors(shape)` exports
upward horizontal faces using the analytic CAD floor exporter. Each
selected height must match a horizontal level on the supplied mesh.
Only the trims are finished: outside them whatever stands as high as the level,
a wall or floor that was not asked for, is kept. Past an open edge the passes
hang out as they do without trims. A loop of a trim that runs along a wall all
the way is followed with its own arcs. Ledges and floor no centre reaches are
treated and reported as without trims.
The mesh remains the clearance authority and supplies a conservative
entry shadow. Omitting `floors` uses the mesh-derived levels.

### Wall passes: `finish_walls`

`finish_walls=True` schedules the outermost contours beside raised walls
after the floor passes at each level. They keep `radial_stock_to_leave_mm`
and the floor's axial allowance. Every contour uses the ordinary tool,
part, limit and live-stock checks. An explicit request with no reachable
wall or with an unproven wall contour refuses.

### Deep flats

A flat deeper below the stock's top than the flutes is finished where roughing
left the tool room (see [Deeper than the flutes](common.md#deeper-than-the-flutes)): keep
`radial_stock_to_leave_mm` at least the radial stock roughing left. Its ramps
then run along the pass, not on an arc in a vertical plane, which the committed
passes do not prove.

## Spiral, radial and project finishing: `Spiral`, `Radial`, `Project`

Same surface engine, parameters and checks as `Parallel` (ball end mill;
every chord between computed points is certified for path error and
continuous clearance), along other XY patterns. All three need `surface`,
`floor_z_mm` and:

- `Spiral(..., stepover_mm, clearance_z_mm, center_mm)`: one Archimedean
  spiral, ring pitch `stepover_mm`, inward by default (`outward=True`,
  `clockwise=True` to change). `inner_radius_mm` (0) and `outer_radius_mm`
  (default: reach the whole stock) bound it. The planner uses portable math
  for the radius, angle increments and XY vertices before clipping the spiral
  to the stock. Suits round, domed areas. `slope_aware_stepover=True` (#40,
  ball end mills) keeps the turns `stepover_mm` apart along the surface: the
  pitch at each radius is the stepover times the least cosine of the
  surface's slope along the radius there, taken from the part's facets
  within the cutter's radius of that ring and never under-estimated, so the
  scallop on a dome's sides is that of its top (measured on a 40 mm dome
  with a 6 mm ball at 0.6 mm: 0.038 mm left on the sides against 0.025 on
  the top with the fixed pitch, 0.020 against 0.024 slope-aware, for 1.4
  times the cutting). The report gives `spiral_least_pitch_mm`; a surface so
  steep along the radius that the pitch falls below the planning tolerance
  is refused by name.
- `Radial(..., clearance_z_mm, center_mm, angular_step_deg)`: straight spokes
  from the center; the step is rounded down so spokes divide 360 evenly,
  starting at `start_angle_deg` (0).
  `inner_radius_mm` avoids overlapping spokes at the center; `alternate`
  (default) runs every other spoke inward to shorten links.
  `max_stepover_mm=` (#41) bounds the spacing between neighbouring spokes,
  measured along the surface: spokes of `angular_step_deg` alone are as far
  apart as the radius makes them, and farther along a surface that slopes
  across them. With the bound, a shorter spoke is added half way between two
  neighbours over the radii where they would be more than `max_stepover_mm`
  apart, and between those again, so `angular_step_deg` is then the coarsest
  spacing (60 or 90 degrees is usual) and no spoke runs where its neighbours
  are already near: the centre is not cut over and over. The slope across
  the spokes is taken from the part's facets and never under-estimated (the
  steepest within the cutter's radius of the wedge between two spokes, over
  rings a `max_stepover_mm` wide), so the bound holds everywhere the ball
  rests; a surface too steep across the spokes for 65,536 times the spokes
  is refused by name (finish it with a waterline, or limit the slope). With
  `alternate` the spokes are then cut as one path, band by band of the
  radius: out along one, across to the next (no farther than the bound), in
  along it. A spoke starts on a ladder of radii 1.19 apart, so a little
  earlier than it needs. The report gives `radial_spokes_added`,
  `radial_halvings` and the bound as `row_pitch_mm`. Measured on a 62 mm
  dome with a 6 mm ball and a 0.5 mm bound, spokes from the dome's top:
  17.8 m of cutting in one path, every reachable point within 0.025 mm of a
  pass; 360 spokes a degree apart cut 14.2 m in 360 passes and are 0.63 mm
  apart at the rim.
- `Project(..., clearance_z_mm, paths)`: `TracePath` lines and arcs followed
  on the surface, with the ball resting on it (plus `stock_to_leave_mm`).
  The paths are not offset by the tool radius and must lie within the stock.

Patterns are clipped to the stock grown by the cutter radius. Each run
starts with a vertical plunge onto the surface at `plunge_mm_min` and ends
with a vertical retract (rows of `Parallel` enter from outside the stock).

The spiral guide's point buffer is checked against the planning memory budget
before allocation. Its angular sampling gets finer as the radius grows; if
the complete buffer does not fit, planning refuses with the memory diagnostic.
Generation also refuses before an append could grow beyond that checked buffer,
including when floating-point stepping exceeds the estimated point count.

## Scallop: `Scallop`

`Scallop(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm)` cuts
offsets of the surface's boundary measured along the part, `stepover_mm`
apart, so the stepover, and with it the scallop, is the same on steep and
shallow areas alike (the usual scallop / constant-stepover strategy). The
passes are the exact iso-curves of the distance along the part from the
boundary of its upward faces: the planner of [`Geodesic`](#geodesic-geodesic)
with `seed="boundary"`, in contact mode, with its certified coverage, fill
passes and report (`report["geodesic"]`), and every chord lifted and checked
like `Parallel`. Only the surface is cut: where the surface mesh has no
faces (stock beyond the part seen from above), the machining base at
`floor_z_mm` is left as it is, as with `Geodesic`; `Parallel` and `Spiral`
cut it.

The stepover is a stepover on the part (#44). Until then it was measured
over a grid of the ball's centres, which is a stepover on the surface the
centre moves on, the part's grown by the ball's radius: on a dome of radius
R the passes were R / (R + r) of the stepover apart on the part (measured
0.4345 mm for 0.5 on a 20 mm dome with a 3 mm ball: 13% more cutting than
asked for), and in a hollow of radius R they were R / (R - r) of it apart
(0.667 mm for 0.5 in a 12 mm hollow), so the scallop there was higher than
the stepover's. Measured now on both, from the cut: the median distance
between neighbouring turns is the stepover to within 0.001 mm; in the hollow
99% of the cut is within 2.5% of it, and the widest is 6% over, in the half
millimetre below the hollow's rim, where the ball rolls over the edge.

Direction: the passes work inward, so the side of each pass further from the
boundary is the surface still to cut. `cutting_sense` is `"climb"` (the
default) or `"conventional"` with a clockwise spindle: that surface on the
cutter's right or on its left, on every pass (round a dome, climb runs
clockwise seen from above). Each pass is turned from the distance on both
sides of it. Holding one sense means an open pass cannot be cut back along
the next one, so there are more links than `Geodesic` makes, which cuts
either way; where a pass cannot be entered as it is turned (stock stands
over its start and its path climbs from there) it is taken from another end
before anything is refused (`retaken_passes`: an open pass is then cut
against the sense).

Set `intrinsic_spacing=True` for the earlier measure along the surface the
ball's centre moves on (the exact distance on the triangulated ball-centre
samples; in Rust, `FinishPattern::ScallopIntrinsic`), with the grid's contour
interpolation. Its stepover is the guide spacing of the tool's centre, not
the spacing on the part: closer than asked on a boss, farther in a hollow.

## Geodesic: `Geodesic`

`Geodesic(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm, seed)`
cuts passes whose contact paths are `stepover_mm` apart measured along the
part's surface (contact mode, as Cimatron and ModuleWorks define geodesic
contact paths), so the stepover, and with it the scallop, stays even on
steep and shallow areas alike. `seed`:

- `"boundary"`: passes work inward from the drive surface's boundary;
- `("point", (x, y))`: rings around the surface point there, the first half
  a stepover out;
- `("curve", ((x, y), ...))`: the curve's surface points are the first pass,
  the others follow it along the surface.

How it is computed:

- **The drive surface** is the target mesh's upward-facing triangles: the
  faces a three-axis ball can touch, welded into one connected mesh. Its
  boundary (open edges, and edges against walls or downward faces) is
  explicit: passes end there, never rolling over an edge. A flat face that
  comes as a fan of long slivers (a floor round the foot of a dome, a top
  with a filleted rim: 64 triangles or more in one plane, half of them
  longer than 32 stepovers) is triangulated again in its own plane with
  triangles about 8 stepovers across (#118): the same surface, so the same
  distances, but a wave front crossing it leaves far fewer windows. The
  report's `flat_fans_remeshed` and `flat_fan_triangles_given` count them.
  On a 120 x 100 mm block with a 15 mm dome at a 0.5 mm stepover this took
  the plan from 152 s to 34 s from a point seed and from 88 s to 24 s from
  the boundary, with the same coverage.
- **The distance** is the exact geodesic distance on that mesh (window
  propagation: Mitchell, Mount and Papadimitriou 1987; Surazhsky et al.
  2005), from polygonal sources (Bommes and Kobbelt 2007). Within a face it
  is the minimum of point-source and line-source distances, each valid in
  its own region, so iso-curves are found exactly; a straight chord through
  the air is never used.
- **The passes** are the exact iso-curves at `(k + 1/2) x stepover` from a
  point seed (`k x stepover` from a boundary or curve seed), as polylines
  within a quarter of `path_error_mm` of the curve (the cutter path's
  smoothing takes another quarter: each pass within half the path error of
  its level, so neighbouring passes are the stepover apart within the path
  error). Smoothing uses the same distance calculation on each platform so
  its chord weights and displacement limit give reproducible vertices for
  the same input polyline. Where an iso-curve turns back
  inside one triangle (it rounds a corner where the nearest source changes)
  the triangle is split until each piece is a simple arc.
- **Coverage** is certified, not estimated: every point of the drive surface
  is proven to lie within half a stepover (plus the path error) of a pass by
  the exact distance from the passes themselves (branch and bound over each
  face's distance functions). Where the levels leave a point farther than
  that (a peak between levels, the sharp corners of offsets from a
  boundary, a ridge), a fill pass is added there, and fills along one ridge
  are chained into a single pass along it (the medial axis of a pocket-like
  region: corner bisectors and a centre line).
- **Cutter positions**: ball centre = contact + R x the surface normal (the
  vertex normals interpolated, so a faceted mesh does not shake the path).
  Where the normal jumps (a convex crease or corner) the ball rolls round the
  point: its centre sweeps the arc between the two normals. Along a crease
  the pass runs on, the normal cone's bisector is used; along the drive
  surface's boundary, the boundary face's own normal. Positions are lifted
  onto the part with the certified ball contact; where the ball cannot touch
  a stretch of a pass (a concave crease narrower than the ball) the pass is
  trimmed exactly there and bridged straight only across a gap no wider than
  the ball, otherwise split.
- **Linking** stays down wherever the dropped ball touches the drive surface
  all along the link: a tangent lane change to the next ring (entered two
  gaps on, a 1:2 slope), else a straight link of at most two stepovers, else
  along the boundary pass or back along the ring just cut; only otherwise a
  retract.

At a near-perpendicular crossing of a facet edge, the pass endpoint retains
its distance along that edge during coverage verification. This prevents
spurious gaps on split faces. In each face subdivision, a lower bound rules
out distance functions that cannot be nearest before clipping their regions.

Cancellation is checked while constructing a level, including subdivision
inside one facet, path chaining and simplification. A cancelled contour returns
an error; its partial paths cannot become a successful plan.

Verification, independent of the distance field, in the operation report
(`geodesic`):

- `spacing_mm` [min, mean, max]: the geodesic spacing between neighbouring
  passes' achieved contacts, computed afresh by dropping the ball along the
  cutter path as cut (at most a quarter stepover apart, not only at its
  vertices), from each pass's contact chains to the next.
- `planned_coverage_mm`: the certified bound above.
- `unreachable_samples`: pass vertices whose intended contact the ball
  cannot touch (the certified drop lifts it above that contact by more than
  the mesh's surface error): a concave crease narrower than the ball. No
  stepover is owed where no position touches, so they are left out of the
  spacing and counted, not hidden; `bridged_spans` counts the trimmed gaps
  bridged.
- `off_drive_samples`: achieved contacts on a wall or the base.
- `over_stepover_samples` and `flat_scallop_estimate_mm`, a flat-surface
  estimate of the scallop at the largest spacing. Convex areas leave more,
  concave areas less, and creases are not modelled. The material check is
  authoritative for residual stock.

Nothing is rescaled to fit. Limits, so that what it cuts is clean:

- **Slope.** The drive surface is the faces within `slope_from_deg` ..
  `slope_to_deg`, and for `Geodesic` `slope_to_deg` defaults to 80 (not 90):
  where the ball touches near its equator (the foot of a fillet into a
  wall), a hair of sideways movement moves it far up or down, and the cutter
  would chatter along the wall. Steeper areas and walls belong to
  `Waterline` (or steep-and-shallow). The passes are planned inside the
  range, not cut afterwards.
- **Mesh.** The surface mesh must be a clean tessellation: triangles thinner
  than a thousandth of its surface error (a tessellator's fan of slivers at a
  sphere's pole, say) are refused with their location, since no distance
  across them is reliable. So is a hole in the upward-facing surface made only
  of triangles narrower than the surface error that do not face up (#583):
  such a triangle's orientation is below the mesh's accuracy, so it is no
  wall, and the hole it would leave would ring the passes round it, start the
  boundary seed there, and make the ball touch hundreds of slivers at once.
  `export_surface_mesh` puts a sphere's pole off its face (see the CadQuery
  adapter): a face within 80 degrees of its pole is meshed on the turned
  sphere, and one that reaches its equator (a hemisphere, a whole sphere) is
  first cut along the circle 45 degrees from the pole (#599). A face it could
  not do that to keeps its pole and is listed, with the reason, in the mesh's
  `source["sphere_poles_kept"]`; repair such a mesh.
- **Memory.** The exact distance fields (the seed's, the fills', and the
  verification's, one per level) are checked against the memory budget
  (`CAMLIB_MEMORY_BUDGET_BYTES`, else the free memory of the system and the
  container) while their sources are inserted and while they propagate; a
  plan that does not fit is refused, never killed part way. A field grows as
  it is built, so the refusal says what there is and how far the field had
  come (`geodesic distance windows outgrew the 1.5 GiB available after
  920000 of 5470648 source pieces`), not a need. The verification's sources
  are the points where the ball touches the surface, one per place it
  touches: on a fan of slivers (a sphere's pole kept on its face) it
  touches once, not every sliver within its tolerance (#599). If the engine process is killed anyway (by the system's
  out-of-memory killer, say), the error says so and names the operation it
  was running.
- **Concave creases** narrower than the ball (a sharp internal corner) cannot
  be reached in contact mode: the passes are trimmed there and bridged
  straight (reported as `unreachable_samples` and `bridged_spans`). For such
  parts use `mode="tool_centre"`, which runs smoothly over them.

`mode="tool_centre"` (explicit; the default is `"contact"`) measures the
stepover along the surface the ball's centre moves on instead of the part's
surface (Cimatron's "tool center", ModuleWorks' geodesic tool-centre paths).
That surface is the certified drop's ball-centre height, sampled a quarter
stepover apart wherever the resting ball touches the drive surface as
contact mode lets it (rolling over the edges between its faces, never off
its boundary), its edge found exactly by bisection, and triangulated; the
same exact distance, certified coverage, fills and links run on it, and the
passes are the cutter path itself. It runs smoothly over internal corners
the ball cannot reach into (a concave crease narrower than the ball), where
contact mode leaves a band. Equal centre spacing is not equal contact
spacing: it differs by (rho +- R) / rho with the curvature (closer contacts
on convex areas, merging in a crease, jumping across it). The report gives
`mode`, `centre_spacing_mm` (measured on that surface, from each level's
passes to the next) and `spacing_mm` (the contact spacing it produces).

To see how a plan was built, set `CAMLIB_GEODESIC_TRACE` to a file path (or
`-` for standard error): it records the planning phases and their times,
each coverage round and the fills it adds, positions that cannot touch their
contact and why, links that retract, and verification samples narrower than
the stepover. It is off by default and costs nothing then.

## Pencil: `Pencil`

`Pencil(id, tool, surface, floor_z_mm, clearance_z_mm, min_angle_deg=20,
sample_mm=None)` follows the concave creases (inside corners, valleys) where
the ball touches two faces at once. On a grid of ball contacts (`sample_mm`,
default a quarter of the tool radius) a crease is where the contact normal
turns by at least `min_angle_deg` and, across it, one contact point lies
above the other side's tangent plane; convex edges, around which the ball
rolls, are not creases. Creases are located by bisection to `path_error_mm`,
linked into polylines, and cut like `Project` paths (every chord lifted and
checked). Creases shorter than the tool radius are skipped.

The grid only finds the creases; it does not place them (#45). Each chord
between two crossings of the grid is refined: the crease is located again on
the line across the chord's middle, and where it lies more than
`path_error_mm` off the chord the point is added and both halves are refined
in turn. A crease is then within `path_error_mm` of where the ball touches
both faces whatever `sample_mm` is (measured on a crease of radius 17 mm:
0.023 mm inside it at `sample_mm=1.5` before, the ball 0.03 mm up the face;
within 0.007 mm at the default 0.35, at 1.5 and at 3 mm now). Beside a wall the crease is held
off the wall by twice `path_error_mm`. `sample_mm` still has to be fine
enough to find a crease at all: one shorter than a cell between two samples
that rest on the same face is not seen. The report gives
`pencil_points_added` and `pencil_unrefined_chords` (chords on which no
crease point was found in between, at a chain's end or where creases meet:
those are as the grid left them).

The chains are cut in the order that travels least: after the first, each
time the one with an end nearest where the last stopped, an open chain from
that end and a closed one from its nearest point.

With `rest_threshold_mm`, an optional `rest_stepover_mm` adds guides on
either side of each crease, `rest_passes` of them a side (1 when not given),
`rest_stepover_mm` apart seen from above: the passes that clean the corner a
larger ball left. The spacing must be positive and at most the ball radius.
They are cut from the farthest in, one side and then the other, and the
crease last, so the crease pass, where the ball bears on two faces at once,
has the least left to cut. Only spans that reach committed remaining stock
pass the existing rest filter, and every flank follows the same entry,
surface and clearance checks as the centre pass. Inside a bend tighter than
its offset a guide is cut short where it would fold back over the passes
nearer the crease. Measured on the corner between a floor and a dome's foot
that a 10 mm ball cannot reach, cut with a 6 mm ball at 0.5 mm: the crease
pass alone leaves 0.13 mm on the floor and 0.11 mm on the dome; with
`rest_passes=2`, 0.023 and 0.031 mm (of which 0.010 to 0.015 is the
planning margin: the ball is planned larger by the mesh's error and the
safety margin). The guides are moved seen from above, so a face the ball cannot
rest on from above gets none: beside a vertical wall the passes clean the
floor, and what the larger ball left on the wall is for `Waterline` with
`rest_threshold_mm`. The material checker still determines remaining stock.

## Rest finishing

`Parallel`, `Spiral`, `Radial`, `Project`, `Pencil`, `Scallop` and `Geodesic` take
`rest_threshold_mm` (off by default). With it, passes are kept only where the
ball would reach more than that far into stock that certainly remains above
the target (plus stock to leave) after the preceding operations: rest
machining from the stock model, whichever tools left the material. It uses
the stock's lower bounds, so detection is limited by the stock cell size
(use a finer stock for finishing). It needs the stock, so it runs in a job
after the operations that left the material.

## Slope limits and steep-and-shallow

`Parallel`, `Spiral`, `Radial`, `Project` and `Waterline` take
`slope_from_deg` (0) and `slope_to_deg` (90): the usual contact-angle limits.
The angle is between the tool axis and the ball's contact normal (0 on flats,
90 against vertical walls). Passes are kept only where it lies within the
limits (located to within a quarter of the tool radius); each kept run starts
with a vertical plunge onto the surface. What the limits leave out of a
pattern is counted in the report, never dropped unsaid (#42):
`skipped_by_slope`, and likewise `skipped_by_rest` (stock already within
the rest threshold) and `skipped_by_limits` (the cutter outside the
machining limits), each with its length along the pattern in plan and its
number of stretches. Over a convex edge the contact
normal turns gradually, so a shallow pass may roll over the edge until the
limit.

The contact is the one the tool has where it is. A drop-cutter pass
(`Parallel`, `Spiral`, `Radial`, `Project`) rests on the part from above, so
its contact is the dropped ball's. A `Waterline` pass is on its level: its
contact is the nearest point of the part to the ball's center at that level,
90 degrees against a vertical wall at any height below the wall's top edge, a
face's own slope on a sloped face, the roll-over angle on an edge. (A ball
dropped at a wall's foot lands on the floor, which would call the wall flat.)
Where the ball touches a wall and a floor at once, as on the level that
finishes a wall down to its floor, both contacts count, and the contour is
kept if either lies within the limits. With both definitions a steep pass
above `t − o` and a shallow pass below `t + o` cover every reachable surface
with the declared overlap.

`camlib.steep_and_shallow(id, tool, surface, floor_z_mm, clearance_z_mm,
top_z_mm=, bottom_z_mm=, stepdown_mm=, stepover_mm=, threshold_deg=45,
overlap_deg=None, shallow="parallel")` returns the two operations of the usual
steep-and-shallow strategy: waterline where the surface is steeper than
`threshold_deg` and parallel (or spiral, with `center_mm`) where it is
shallower.

The two meet on the curve where the ball's contact slope is `threshold_deg`
(#47). Each operation's passes end on that curve wherever its own pattern
meets it, so between their ends the surface would be cut by neither. With
`overlap_deg=None` (the default) the shallow operation cuts one more pass
along the curve itself (`slope_boundary_pass=True` on `Parallel` and
`Spiral`, with `slope_to_deg` below 90; the report gives
`slope_boundary_passes`), cut after its other passes and subject to the rest
threshold and machining limits like them. No band is cut twice. Measured on
a dome whose slope runs from 0 to 51 degrees, 6 mm ball, 0.5 mm steps,
threshold 30, as the distance from the part to the ball at its nearest
(0.0125 mm of it is the planning margin):

| | Left at 28 to 32 degrees | Left either side | Cut by both | Cutting |
|---|---:|---:|---|---:|
| `overlap_deg=5` | 0.023 | 0.022 to 0.026 | all of 25 to 35 degrees | 8,570 mm |
| `overlap_deg=0` | 0.040 | 0.022 to 0.026 | nothing | 8,020 mm |
| `overlap_deg=None` | 0.028 | 0.022 to 0.026 | nothing but the pass | 8,100 mm |

The curve is found on the surface mesh, where the slope changes facet by
facet, so the line where it is exactly the threshold wanders by a facet's
width; the pass is that line smoothed over a ball radius. There is no such
pass where the slope jumps (a crease, the foot of a wall, the part's edge)
or where the ball only rolls over a sharp convex edge: the passes of both
operations end at those themselves.

A number for `overlap_deg` gives the earlier behaviour: waterline above
`threshold_deg − overlap_deg`, the shallow passes below `threshold_deg +
overlap_deg`, the band between cut by both, and no pass along the boundary.

With a ball-end tool assembly and parallel passes, opt into shared spacing
with `transition_scallop_mm=`. This caps the authored waterline stepdown and
parallel stepover using the same ball sagitta. Waterline still adds its usual
slope sublevels and parallel uses slope-aware spacing. The value must be
positive and less than the radius. It is a spacing input. Actual cusp height
also depends on the surface curvature, the handoff between the two sets of
passes and the material left by the posted program. The authored overlap,
or the pass along the boundary when there is none, remains in effect. Check
the posted result before tightening it.
