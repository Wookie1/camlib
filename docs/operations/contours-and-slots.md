# Contours, slots and undercuts

[All operations](../operations.md) · cutting along an edge or a centreline.

| Operation | Use it for |
| --- | --- |
| [`Contour`](#contour-contour) | the walls of a part, outside or in its holes, with leads, tabs and wear compensation |
| [`Engine.silhouette_region`](#a-mesh-parts-outline-enginesilhouette_region) | a mesh part's outline at a depth, as the region for a `Contour` |
| [`TrochoidalSlot`](#trochoidal-slot-trochoidalslot) | a straight or curved slot at bounded engagement |
| [`Undercut`](#undercut-undercut) | T-slots, keyseats, dovetails and grooves under material |

Heights, limits, entries and the depth rules they share are on
[Settings every operation shares](common.md).

## Contour: `Contour`

Required: `region` (the part footprint to **keep**), `floor_z_mm`,
`stepdown_mm`, `clearance_z_mm`. Cuts along the outside (`boundaries="outer"`),
inside of holes (`"holes"`) or both (`"all"`). Optional tangent leads
(`lead_in_mm`, `lead_out_mm`) and allowances. It cuts a band one tool wide
next to the wall, not all the stock outside it.

A wall higher than the flutes is cut in levels within them (see
[Deeper than the flutes](common.md#deeper-than-the-flutes)). Leads, tabs, wall passes and
lifts over avoid areas are checked like the cut. One thing is its own:
- The part to keep and `protect` are known before any motion. A neck, shank or
  holder that would come down on them (the holder over a part it stands beside)
  is refused then, with a typed reach refusal. They are taken to stand as high
  as the committed stock does about them.

### Several passes along the wall: `wall_passes`

`wall_passes=WallPasses(count, stepover_mm)` (#618) cuts `count` passes along
the wall `stepover_mm` apart (at most the cutter diameter), as established
CAM's "multiple passes". At every depth the outermost pass runs first and the
last pass runs at the radial allowance, where a single pass would. Every pass
is checked like the single pass: the part, `protect`, its leads and its
start. The band cut is widened by `(count - 1) × stepover_mm`.
`unreached_material` is measured on the last pass. Tabs with more than one
pass are refused, because each pass would place its tabs along its own loop
and an outer pass would cut through a tab's bridge. The report gives
`wall_passes`.

### Where the cutter does not fit

Where the cutter cannot follow a loop (#545), a notch, slot or inside
corner narrower than the cutter, the path crosses its mouth and the material
in it stands over every pass. Each such stretch is listed in the report's
`unreached_material` and warned (`CamWarning`): the loop and which boundary
it is, a box holding the stretch, its length and opening, how far the
material reaches beyond the radial allowance (sampled, and a bound: at most
the largest sample plus half the sample spacing, which is the cutter
diameter / 64 or `boundary_tolerance_mm`, whichever is larger), its plan
area as bounds (at least, at most: counted on a grid whose cells each hold
the test with its half diagonal), the Z range, and what to change: a cutter
smaller than the opening less the allowance and margins, in a separate
operation. It is measured on the boundary itself against the path, as
`ThermalCut` measures its kerf (#487). The rounding every inside corner
keeps (the cutter's own radius) is expected and not listed, and a loop the
path follows everywhere lists nothing.

### Leads

A lead is a straight line tangent to the path where the loop starts (in) or
ends (out). Where the wall curves towards the cutter there (a round bore, a
rounded pocket corner, a notch) a straight lead leaves it at once and would cut
the part: the operation is then refused before any motion, naming the loop and
the lead, where it would cut, and the longest straight lead that fits there (to
the micrometre), or that none does and the lead should be 0.

An arc lead (#510) fits where a straight one cannot:
`lead_in_arc=ArcLead(radius_mm, sweep_deg=90)` (and `lead_out_arc`) puts a
tangent arc of that radius and sweep (more than 0, at most 180 degrees)
between the loop and the straight lead, on the side away from the part; the
straight part (`lead_in_mm` / `lead_out_mm`, 0 for none) is tangent to the
arc's far end. The lead-in runs the straight part, then the arc onto the
wall; the lead-out the arc, then the straight part. Inside a round bore an
arc of a radius smaller than the tool centre's circle lies within it, where a
straight lead leaves it at once. These are the arc leads of established CAM
(Autodesk Fusion, "2D Contour reference", Linking tab: "Horizontal Lead-In
Radius", "Lead-In Sweep Angle" and the "Linear Lead-In Distance" tangent to
the arc). The arcs are cut as arcs (G2/G3 where the machine has arcs) and
checked like the rest of the path; an arc that would cut the part is refused
before any motion, naming the loop and the lead and either the largest radius
of that sweep that fits or, where the arc fits and its straight part does
not, the longest straight part. `Chamfer` takes the same `lead_in_arc` and
`lead_out_arc`. With `compensation="wear"` the controller turns compensation
on with the lead-in's straight part and off with the lead-out's, after its
arc: compensation is started and cancelled only in a straight move (FANUC
alarm PS0034, "NO CIRC ALLOWED IN ST-UP/EXT BLK": start-up or cancel in
G02/G03), so arc leads need both straight parts there.

The offset can start a loop at a corner of the tool path (a pocket corner
exactly the cutter's radius, a notch the cutter bridges), where no lead of
any shape fits. Where the leads at a loop's own start would cut the part,
the loop starts in the middle of one of its edges instead, the longest
first, where both leads are proven clear by the same check (as a machinist
enters a wall mid-edge); the path is the same and the move is reported in
`diagnostics`. Only a loop with no such edge is refused as above.
`cutting_sense` is `"climb"`
(default) or `"conventional"` for a clockwise spindle; `reverse` overrides it
with an explicit loop direction.

### Cutter compensation: `compensation="wear"`

`compensation="wear"` posts the same tool-center path with cutter compensation
so the operator can trim size at the machine: `G41` (climb) or `G42`
(conventional) with the tool's D register, turned on over the lead-in and off
(`G40`) before the lead-out. Both leads are required and must be longer than
the largest wear. The D register must hold only the wear (the difference from
the programmed diameter), never the full radius. Declare it per tool with
`ToolSetting(..., diameter_register=...)`; `GCodePost` and the controller
examples write it (GRBL has no cutter compensation and refuses it). By default
every compensated move travels in XY (ramps may also change Z).

For controls that support straight Z travel with compensation active, set
`Contour(..., compensation="wear", clearance_wear_mm=0.02)` to switch on and
off at clearance height on every depth pass. The D register must contain only
the radial correction. Declare the largest absolute correction the machine
will use with `ToolSetting(..., diameter_register=7, max_register_wear_mm=0.02)`.
It may be smaller than the operation's bound. Both tangent leads must be
longer than that bound. The planner checks room for the displaced cutter at
the descent and retract, the tool body against stock, and the enlarged tool
against machining limits. A control must declare how many consecutive axial
blocks it supports under compensation. The supported corner construction
trims inside offsets and limits outside tangent extensions to one register
radius. Scene, limit and posted travel checks allow the resulting corner
excursion of up to √2 times the radial wear. This envelope also applies to
neighboring material declared in `protect`. The posted program is decoded against
that limit and the declared machine travel. The stock preview follows the
programmed contour. The physical wall size depends on the D table and the
controller's corner compensation. A full kinematic machine check still
reports uncertainty under controller compensation (see [Machine crash
checks](../machine.md)).

### Holding tabs: `Tabs`

`tabs=Tabs(width_mm, height_mm, count=4)` (or `spacing_mm=...`) leaves holding
tabs on a through-cut part: on passes below the tab top (`floor_z_mm +
height_mm`) the tool rises over each tab, which stays `width_mm` wide on the
part edge. `shape="triangle"` (default) ramps at 45 degrees; `"rectangle"` goes
straight up and over (not allowed with wear compensation). Tabs are spread
evenly along each loop, away from its start; the operation refuses tabs that
do not fit.

`Tabs(..., on_straights=True)` keeps evenly spaced tabs off corners (#28).
Each tab moves the shortest way onto a straight stretch of its loop that holds
the whole tab, its ramps and the tool either side, as CAM systems place tabs
on straight edges (FreeCAD CAM, Tag dressup; Fusion 2D Contour tabs). A tab
moves only inside its own share of the loop (the loop length over the tab
count), so the order, the room between tabs and the room at the loop start
are those the even spacing was checked for. A tab whose share has no straight
stretch with room (a round part, a short edge) stays at its even position and
the report's `diagnostics` name it. Unset, tabs are placed exactly as before.
It cannot be combined with `positions_mm`.

`Tabs(width_mm, height_mm, positions_mm=[(x, y), ...])` puts one tab at each
given point instead, for example to keep tabs off a feature or to hold a part
where it must stay held. This is the "at points" tab positioning of commercial
CAM (Fusion 2D Contour, "Tab Positioning: At points"; the tag positions of the
FreeCAD CAM Tag dressup). Positions are XY points on the part boundary, in the
region's coordinates; arc-length parameters are not accepted, because they
depend on where a loop starts and which way it is cut, and a point does not.

- A point is taken as the nearest point of the boundary when it lies within
  `position_tolerance_mm` (default 0.01) of it. A point farther from every
  selected boundary is refused with its distance; it is never moved further.
  A point within the tolerance of two loops is refused as ambiguous.
- Each loop gets the tabs whose points lie on it. **A loop with no point gets
  no tab**: a hole's slug or a part whose loop has no tab is cut free. The
  operation's report lists every such loop in `diagnostics`.
- The tab is centred where the tool is nearest to the point; a point on a
  convex corner centres the tab on the corner.
- The width, height and shape rules are those of evenly spaced tabs, and so is
  the room a tab needs: tabs whose centres are closer along the tool path than
  the tab width plus the tool diameter (plus both ramps for triangular tabs)
  overlap and are refused, as is a tab that close to the loop start, where the
  tool enters and leaves. Both refusals name the points.
- `positions_mm` cannot be combined with `count` or `spacing_mm`.

### Material beside the contour: `protect`

`protect=` (a planar region) declares material beside the contour that must
stand but is not contoured (#521): a neighbouring pocket's walls, other
islands, or the part's whole section at the floor. Without it the stock beside
the band is the contour's to cut: contouring an island 4 mm from a pocket wall
with a 6 mm cutter cuts 2 mm into the wall, because in the stock model that
wall is uncut stock like the gap. `protect` is taken to stand over the stock's
whole height, and every path and lead is held off it by the same continuous
protected-part admission as `region`. A contour whose cutter would reach into
it is refused before any move, naming the loop, the point and how deep (the
cutter's radius less the exact distance from its path to the protected
boundary), and the largest cutter diameter that fits every loop; a path the
admission cannot prove clear is refused as such ("cannot prove"), as a
`Chamfer` is beside standing stock (#515). `limits` (avoid areas) remain the
way to lift over areas instead.

### Ramp round the loop: `entry=RampEntry(...)`

`entry=RampEntry(angle_deg)` replaces the plunge at the start of each pass by
one continuous ramp around each loop, from the stock top to the floor (see
[Ramp entry](common.md#ramp-entry-rampentry)), at no more than the angle and no more
than `stepdown_mm` per lap, followed by one lap at the floor. Not combined with
tabs or with limits that block part of a loop (both refused before any
motion). Deeper than the flutes, the descent is cut flat round the loop at every
level (each `stepdown_mm`), since what is over the flutes may come down only
where the way was cut flat, and there the tool goes out over the lead-out and
back, which clears it for the levels below. A control does not turn back on a
compensated path: with `compensation="wear"` each level is entered and left on
its own instead (#732). The tool leads in at the stock top, where G41/G42 goes
on, comes down round the loop, cuts the level flat and leads out, where it goes
off, then lifts and travels back. Down to the level before, the loop runs
through what was cut there: one lap at the cutting feed (more only where one
would be steeper than 45 degrees), whatever the entry's angle, which holds from
there down.

### A mesh part's outline: `Engine.silhouette_region`

`Contour` takes a planar region. For a part given as a `SurfaceMesh`,
`camlib.Engine().silhouette_region(surface, z_mm, max_error_mm=...)` returns
its **silhouette at a depth** as such a region: the plan-view shadow of
everything at or above `z_mm`. That is the area a flat end mill with its tip
at `z_mm` must stay beside, since the cutter stands over its tip; it is not
the cross-section at `z_mm` (an overhang above the depth is in it).

```python
with camlib.Engine() as engine:
    out = engine.silhouette_region(mesh, z_mm=5, max_error_mm=0.0025)
region = camlib.PlanarRegion.from_dict(out["region"])
wall = camlib.Contour("wall-z5", tool, region, floor_z_mm=5, stepdown_mm=2, clearance_z_mm=15, **cutting)
```

- At or below the part's lowest point it is the whole part's outline, the
  "silhouette" selection of commercial CAM (Autodesk Fusion: "the boundary of
  the part when viewed from the Z axis of the work coordinate system", also
  for mesh bodies; FreeCAD CAM's Profile of a whole model uses the same
  projected outline). One `Contour` then cuts around the part at every depth.
- Where the outline changes with depth (steps, drafted walls, bosses), make
  one `Contour` per depth, each with that depth's silhouette and floor. A
  silhouette contains the silhouettes of all higher depths, so every pass of
  such a contour, from the stock top down to its floor, stays beside the part.
- To *finish* walls that change with depth, use [`Waterline`](waterline.md#waterline-finishing-waterline)
  with a flat end mill: its level contours are offsets of the part's shadow
  above each level (the constant-Z "Contour" finishing of commercial CAM).
  `silhouette_region` is for the 2D operations and what only they have: wear
  compensation, tabs, leads, or the outline as a pocket or limit region.

**What it guarantees.** The region is conservative. Facets at or above
`z_mm − surface_error_mm − ` a numerical reserve are projected (the report's
`protected_from_z_mm`), facets seen edge-on (vertical walls) are enclosed
rather than dropped, and the pieces are joined by the exact planar kernel. The
region's `boundary_error_mm` (also in the report) states how far the intended
surface at or above `z_mm` may lie outside the region: the mesh's declared
error, the numerical reserve and the enclosure, about 0.0008 mm more than
`surface_error_mm` at the default `tolerance_mm`. `Contour` adds a region's
error to its clearance and refuses a region whose error its
`boundary_tolerance_mm` cannot hold. Its edges are straight (the mesh's
facets); the outline is as fine as the mesh.

A horizontal face within that reserve of `z_mm` is at the depth, so it is in
the silhouette: for the outline of a boss standing on a face at Z3, ask a
little above the face (`z_mm=3.01` with a 0.001 mm mesh) and cut the face
itself with `Flat` or a pocket.

**Refused:** a silhouette whose error exceeds `max_error_mm` (the message
gives its parts; supply a finer mesh), a depth with nothing at or above it,
an invalid mesh, and a mesh whose facets' projections touch within the
construction tolerance without sharing vertices (not watertight) across a
seam wider than twice its declared `surface_error_mm`, as for `Roughing`.
Narrower seams are closed, as for every shadow (see `Roughing`): channels
narrower than twice the declared error are part of the silhouette and its
concave corners are rounded to the error, which the operations' clearance
(they add the region's `boundary_error_mm`) already covers. `max_error_mm`
has no default.

## Trochoidal slot: `TrochoidalSlot`

Required: `start_mm` and `end_mm` (straight), or `path_mm` (along a
centreline; pass `None` for both points), and `width_mm`, `top_z_mm`,
`floor_z_mm`, `stepdown_mm`, `clearance_z_mm` and `entry_feed_mm_min` (the feed of
the entry). `top_z_mm` may lie below the stock's top where earlier cuts took what stood over the slot, or where a tilted
setup's stock is highest elsewhere: as for `Pocket`, that and the tool's way
past what stands beside the slot are proven before any motion, and the report's
`stock_top` says what was found (#735). Slots whose width is more than
the tool diameter and at most twice it, cut with looping low-engagement passes:
orbits at stations along the centreline, joined by links on the centreline's
offset. The first orbit at each depth is a full circle; each later orbit is
D-shaped (a peel loop): its front cuts on the circle, and the back, which
lies inside the disk the previous orbit cleared, returns on a short cut across
the circle with rounded ends.

```python
# An S-shaped slot: two half turns of radius 7, tangent where they meet.
TrochoidalSlot("s", tool, None, None, 6, 10, 8, 1, 12,
               path_mm=((6, 12, 1), (20, 12, -1), (34, 12, 0)),
               entry=HelicalEntry(3), **cutting)
```

- Entry: each depth pass plunges at `entry_feed_mm_min` only through air,
  down to the highest stock the first orbit's disk (orbit radius + tool
  radius) can touch, or to the depth the previous pass already cut there.
  Below that it descends on `entry=HelicalEntry(angle_deg)`: whole turns
  around the first orbit's circle, in the slot's sense, no steeper than the
  angle, at the helix's `feed_mm_min` (default `entry_feed_mm_min`), then the
  first orbit at depth. Leave `radius_mm` and `clockwise` unset (the helix
  runs on the orbit circle in the slot's sense). Other entries are refused.
  With no entry declared, a plunge into stock is refused, naming the pass;
  over stock a previous cut already cleared, every pass plunges through air
  and needs none. A plunge to the pass depth counts as through air only where
  no stock cell under the first orbit's disk stands above the pass, or where
  the committed cuts prove the plunging cutter's footprint clear (a cut
  elsewhere in a cell proves nothing; that proof shares one work budget,
  `plunge_proof_work`, across all passes, and `plunge_proof_work_exhausted`
  says when it ran out). A refusal says which applies and how to go on: a
  `HelicalEntry`, a finer stock `cell_size_mm` over stock already cut to the
  pass depth, or fewer, deeper passes. The report counts `helical_entries` and
  `helix_turns`, and `max_air_plunge_mm` is the deepest plunge below the stock
  top.

- `path_mm` vertices are `(x, y, bulge_to_next)`, bulge = tan(sweep / 4) in
  [-1, 1] (at most a half turn per arc, as in `Boundary`); the last bulge is 0.
- A slot deeper than the flutes is cut in passes within them (see
  [Deeper than the flutes](common.md#deeper-than-the-flutes)). Between its orbits a pass
  leaves cusps on the walls, up to `boundary_tolerance_mm`; the shank clears
  them in the next pass because its orbits are in the same places. So where
  advances are measured against earlier cuts (below), they are measured once,
  for all passes: against what was cut as deep as the slot's floor, which every
  pass over it finds clear too. A shallower cut lengthens none.
- The engagement limit holds on curves too: after each orbit, everything left
  lies outside its disk, and the next link and orbit stay within the chord to
  the next station plus the orbit radius, so `max_engagement_deg` bounds the
  exposed edge angle whatever the curvature.
- The step follows the outside of each bend, where the gap between two orbits'
  disks is widest, so the swept width stays within `boundary_tolerance_mm` of
  the slot width.
- Every vertex gets an orbit. At a corner, a link inside that orbit's disk
  joins the two offsets (`corner_links` in the report). Where the slot turns
  away from the link side (an outer corner) the link is an arc of the vertex
  orbit's own circle, in the orbit's sense, tangent to the orbit before it and
  to the link after it (`corner_arcs`). Where it turns toward the link side, a
  tangent link inside that disk would have to circle 360° minus the turn, so
  the link is the straight chord.
- Where the stock along the rest of a piece (a line or an arc) is already
  clear, one link covers it (`stock_clear_advances`); the next orbit is then a
  full circle.
- Over stock an earlier operation in the setup has cut (any committed cut, not
  only one on this slot's path), each advance is measured against that stock
  instead of taking the closed-form step, so where an earlier cut left less to
  remove the advance can be longer within the same limit. The planner
  tries the longest advance the wall coverage allows (`boundary_tolerance_mm`),
  then half way to it, and keeps the first whose link and the full circle at
  the new station are both proven within `max_engagement_deg` against every
  committed cut (an upper bound, not a sample). Otherwise the advance is the
  closed-form step, as on fresh stock. A slot whose every piece is limited by
  coverage, not engagement, or is shorter than one step has no longer advance
  to try and does not read the earlier cuts. On fresh stock nothing changes. One work budget across the
  slot bounds the proofs (`step_proof_work`; `step_proof_work_exhausted` says
  when it ran out and the remaining advances took the closed-form step). The
  report counts the measured advances (`measured_steps`) and the length they
  added (`measured_extra_mm`); `max_bounded_engagement_deg` includes their
  proven angles.
- Links run on the left of the centreline for `clockwise=True`, on the right
  otherwise. An arc bending toward that side needs a radius above the orbit
  radius (width/2 − tool radius), otherwise the slot is refused, naming the
  radius. Reverse `clockwise`, or use a narrower slot or a larger tool.
- The return: when the orbit at the previous station at the same depth
  cleared a disk of radius orbit radius + tool radius, a cutter centre far
  enough inside that disk (by the guard) keeps the whole cutter inside it. The
  back arc's two ends are such centres; the arc it replaces is shrunk by the
  planning tolerance. The return is three moves: an arc of radius 0.1 × orbit
  radius tangent to the orbit at the first end, a straight line parallel to
  the chord, and a matching arc tangent to the orbit at the second end, so the
  path is tangent throughout and the machine need not stop at either end. All
  three lie between the chord and the arc they replace, inside the disk of
  allowed centres, so the return cuts nothing. A back arc too short for the
  fillets (under 64 guards long) stays an arc. The orbit's cut front, its engagement bound and the swept width
  are those of the full circle. No return follows a seed orbit or a
  stock-clear advance (no adjacent previous orbit). The report counts the
  returns and the path they saved against the arc (`return_chords`,
  `return_chord_saved_mm`).
- `air_feed_mm_min` feeds the returns. It must be finite and at least
  `feed_mm_min`. These moves retain `air` intent through
  posting and independent decoding. Both native and posted stock replay must
  prove their whole cutter sweep inside committed clearance; unresolved
  clearance or rounding into fresh stock refuses the run. Increase output
  precision or disable the optional air feed to resolve a posting refusal.
  The report counts air-fed arcs in `air_fed_arcs`. The total air-fed
  distance in `air_fed_mm` includes both arcs and straight returns. Without it, the returns are cut moves at
  `feed_mm_min`.

### Finishing the walls

The orbits leave the walls scalloped within `boundary_tolerance_mm`. For a
finished wall, cut the slot narrower than drawn by an allowance on each side,
then take the allowance off both walls with a `Contour` on the slot's outline,
a hole in the part's footprint (`boundaries="holes"`). On straight walls the nominal
radial engagement angle is `acos(1 - allowance / tool_radius)` (26 degrees for 0.2 mm with a
4 mm tool). The actual engagement varies with the scallops and around the
rounded ends. The contour uses a declared ramp entry:

```python
# The drawn slot from (x0, y) to (x1, y), width w: its centreline offset by
# w/2 on both sides, with half-circle ends (bulge 1).
outline = Boundary(((x0, y - w / 2, 0), (x1, y - w / 2, 1), (x1, y + w / 2, 0), (x0, y + w / 2, 1)))
plate = PlanarRegion("plate", (Component(plate_outline, (outline,)),))
# cutting holds feed_mm_min, spindle_rpm, tool_number, length_register and coolant.
slot = TrochoidalSlot("slot", tool, (x0, y), (x1, y), w - 2 * allowance, top, floor,
                      stepdown, clearance, entry=HelicalEntry(3), entry_feed_mm_min=entry_feed, **cutting)
walls = Contour("walls", tool, plate, floor, stepdown, clearance, boundaries="holes",
                entry=RampEntry(3), plunge_mm_min=plunge_feed, **cutting)
```

`python/tests/test_slot.py` (`TrochoidalSlotWallFinishTest`) checks this on a
fine stock grid at both straight walls and both rounded ends. It also checks
the removed-volume bounds against the volume of the drawn slot.

## Undercut: `Undercut`

Required: `paths`, `tip_z_mm`, `entry_mm`, `clearance_z_mm`; optional
`exit_mm`. An undercut cutter (`TSlotCutter`, `KeyseatCutter`,
`LollipopCutter`, `DovetailCutter`) follows tool-centre paths (`TracePath`) at
one tip height, under material left by earlier operations: the wide bottom of
a T-slot under a slot milled first, a keyseat in a wall, a dovetail on a slot
or pocket wall. As established practice (Machinery's Handbook, milling
cutters; cutter makers' application guides), the cutter goes down to depth
in open space (`entry_mm`: outside the part, or a cleared pocket), cuts
sideways and goes back up in open space (`exit_mm`, or back along each open
path to its start and the entry). It never plunges into material.

```python
from camlib import TracePath, TraceLine, TSlotCutter, Undercut, DexelStockSpec

cutter = TSlotCutter("tslot", diameter=10, width=2, neck_diameter=3,
                     neck_length=10, overall_length=50, shank_diameter=6)
op = Undercut("t-slot", tool, (TracePath((-8, 10), (TraceLine((38, 10)),)),),
              tip_z_mm=3, entry_mm=(-8, 10), exit_mm=(38, 10), clearance_z_mm=20,
              feed_mm_min=300, plunge_mm_min=100, spindle_rpm=6000,
              coolant="flood", tool_number=2, length_register=2)
```

Undercut operations, and lollipop, dovetail and narrowing barrel cutters in
any operation, need tri-dexel stock (`DexelStockSpec`); a height-field setup
refuses them.
The plan proves, on the run's height view, that the columns where the tool
goes down and up are open for the whole assembly, and refuses otherwise. The
tri-dexel sweep refuses a move whose neck, shank or holder may touch
material (a neck wider than the slot above). Compare the result with the
part with `DexelStockState.compare_solid` (a closed mesh of the part); the
stream's material stages compare the height view, which cannot hold an
undercut.
