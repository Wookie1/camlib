# Plasma and laser cutting

[All operations](../operations.md) · cutting sheet parts with a torch or a laser head.

| Operation | Use it for |
| --- | --- |
| [`ThermalCut`](#plasma-and-laser-cutting-thermalcut) | square-edged parts and holes |
| [`BevelCut`](bevel-cutting.md) | weld preparations on a tilting head |
| [`ThermalMark`](marking.md) | part numbers and lines, marked before the cut |

To place parts on a sheet first, see [nesting](../nesting.md).

## Plasma and laser cutting: `ThermalCut`

Required: `parts` (a `PlanarRegion`: each component is a part to keep, with its
holes), `feed_mm_min`, `cut_height_mm`, `pierce_delay_s`, `power_percent`, and a
beam tool, `camlib.Torch(id, ...)` or `camlib.LaserHead(id, ...)`. Every size of it is required: `kerf_width` (the
beam's diameter), and the nozzle and body, which are collision geometry:
`nozzle_diameter`, `nozzle_length` from the tip up to
where the body starts, `body_diameter`, `body_length` from there to the mount.
The setup's stock is the sheet (its top and thickness).

`parts` can come from [`camlib.Nest`](../nesting.md), which places copies of
parts on a sheet with declared spacing, margin and rotations and proves the
layout.

```python
torch = camlib.Torch("torch", kerf_width=1.5, nozzle_diameter=6, nozzle_length=20,
                     body_diameter=30, body_length=150)  # your torch's drawing
cut = camlib.ThermalCut("plasma", torch, parts, feed_mm_min=2500, cut_height_mm=1.5,
                        lead_in=camlib.Lead(length_mm=2, radius_mm=3),
                        lead_out=camlib.Lead(length_mm=1, radius_mm=2),
                        overcut_mm=-0.5, pierce_delay_s=0.5, power_percent=100,
                        height_control=True, small_holes=camlib.SmallHoles(feed_percent=60),
                        tool_number=1, length_register=1)
```

### Kerf compensation

The beam center runs half a kerf (plus half of
`boundary_tolerance_mm`) outside each part. `compensation="wear"` posts the
same path with G41/G42 (G41 for the usual direction: the controller offsets
toward the scrap, on the left of travel; G42 with `reverse=True`), turned on
over the straight lead-in and off over the straight lead-out, so the
operator can trim the kerf at the controller. The parts' own boundary
error (the CAD export's `max_error_mm`, or the largest gap a DXF join
closed) must fit the tolerance: `boundary_tolerance_mm` holds twice the
error twice plus 16 x `tolerance_mm`, and a refusal names the error and the
`boundary_tolerance_mm` it needs. A hole nowhere wider than the kerf path's
width, or two parts closer than that, is refused naming the hole or parts
and the width.

### Kerf proof

Every kerf path, lead, link and pierce point is proven
clear of every part (a cylinder the kerf wide, the pierce clearance for a
pierce) before any motion is planned. A kerf path runs only half of
`boundary_tolerance_mm` from its part along its whole length, and a lead
ends tangent to it, so each piece of a move is decided by its distance to
every boundary segment of the part at once, not only by bisecting it to
that margin (#451): a full sheet of parts with many holes is decided. What
is not proven clear is refused, naming the part and loop, the move
(lead-in, lead-out, kerf path or pierce point), the part it meets and
where, what the proof found (a cut into it, a pass too close to separate,
or no decision within its work budget) and what to change.

### Controller kerf

`compensation="control"` (#384) is for controllers that
apply the whole kerf themselves (plasma tables whose nesting software is
set to "in control"). The program carries the part side of the kerf path,
the part outline beyond the boundary margin, and turns the controller's
offset on with half the declared kerf before the straight lead-in and off
before the straight lead-out (WinCNC: `G41 O<kerf/2>` and `G40`, each on a
block of its own; WinCNC Users Guide, Controller 3.1, revision 3.1.04,
pp. 138-139; ShopSabre's own plasma post for these tables writes it so).
The side is the scrap side: G41 for outlines clockwise and holes
counter-clockwise, G42 with `reverse=True`. A post whose controller has no
amount word (`GCodeDialect.compensation_amount_word`) refuses it.
- What is planned is where the beam then runs. Along the edges it is the
  same kerf path; at an outside corner, whose part side is a corner the
  controller turns itself, the beam path is the controller's intersection
  join (WinCNC: arcs and lines are offset and "a new intersection point"
  calculated, Versions Information List 3.1.01a): the two edges' kerf paths
  run on to where they meet, r / sin(θ/2) from the written corner. The arc
  join a controller could use instead (an arc of half a kerf about the
  written corner) lies inside it, and both are proven clear of every part,
  the extended corner against the neighbouring parts too. Inside corners
  are where the controller's offsets overlap and are trimmed: one place.
  A loop whose first vertex is an outside corner starts in the middle of
  the edge after it (the leads meet a straight edge).
- The pierce is on the written path, half a kerf to the part side of the
  planned lead, and keeps `pierce_clearance_mm`; the entry move (offset
  off to on) runs straight from it to the start of the lead arc and the
  cancel move from the end of the lead-out arc to the written end, both
  checked as leads. Both leads need a straight part and an arc
  (`radius_mm > 0`), so the written lead runs tangent into the cut: where
  a controller ends its start-up at a corner differs between controllers.
- The posted program is decoded and the controller's offset replayed from
  the written words (`camlib.controller_offset`, independent of the
  planner and the post), move by move against the plan.
- Refused: with `common_line` (a part on both sides), `micro_joints` (the
  beam stops inside the loop), `corner_loops` (a path that crosses
  itself), `edge_starts`; leads without a straight part or an arc; a loop
  the controller cannot form from its part side: a slot or gap narrower
  than the kerf (its kerf path bridges it), an element whose part side
  its corners trim away, a kerf path that turns sharply toward the part
  or crosses itself, or a written part outline that doubles back or crosses
  itself (including a second intersection between consecutive edges); an
  outside corner whose extended join is not clear
  of the parts (an acute point near a neighbour).

### Order

Holes before their part's outline; a part lying in another part's
hole before that hole. Among parts at the same depth `part_order` chooses the
next one: `"nearest"` (default: the part whose outline starts nearest to
where the last loop started, the shortest travel), `"given"` (the order of
`parts`, for an order planned elsewhere), or `SpreadHeat(min_distance_mm)`:
the nearest part whose outline starts at least that far from the last one,
so two parts cut one after the other are not neighbours and the heat is
spread over the sheet (when every remaining part is nearer, the farthest of
them). The distance is the shop's for the plate; none is assumed. The rules
above are checked on the finished order whichever is chosen. The report
lists the `order`, the least distance between consecutive parts
(`min_part_step_mm`) and the travel with the beam off (`rapid_length_mm`).

### Parts already cut

A part or a hole's slug that is cut free can tilt
between the table's slats and stand above the sheet, where the torch hits it
on a later traverse. `avoid_cut_parts=AvoidCutParts(clearance_mm)` keeps
every rapid between cuts that distance (from the beam centre: include the
torch body's radius; no default) from every piece cut free earlier, going
round them over the corners of their boxes. A hole's slug is free once the
hole is cut and a part once its outline is, unless micro-joints hold it. The
first leg away from a cut may leave across the slug the torch stands over,
and may pass nearer than the clearance to the part it has just cut round,
never across it. A rapid with no way round is refused with its end points
(use a smaller clearance, more part spacing or another `part_order`); the
final rapids are checked again against the freed pieces apart from the
routing, and the report counts the `rerouted_rapids`. Not planned together
with `common_line`.

### Features under the kerf

Every boundary of every part is measured
against its own kerf path, point by point. Inside corners keep the kerf's
rounding (the circle of the kerf path's offset tangent to both edges; turns
closer together than their roundings reach, such as a curve drawn as short
lines, round as one corner). Any other material left is a notch, slot or
gap narrower than the kerf, or an arm of a hole likewise, that the path
would cross at its mouth and leave uncut: it is refused, naming the loop,
where, the material left, the opening and the width to draw instead.

### Direction

Outlines clockwise, holes counter-clockwise (the part on the
right of travel, the good side of a plasma arc with clockwise swirl);
`reverse=True` swaps both.

### Leads

A lead-in runs from the pierce point onto the loop, a lead-out
from the loop into the scrap; one `Lead` describes either, read from the cut
outward, and both lie in the scrap. The shapes are those cutting CAM offers
(#400):
- `Lead(length_mm, radius_mm)`: a straight part square to the edge, then a
  quarter-turn arc tangent to the cut (either may be zero). Its programs
  are what they were before the other shapes.
- `Lead.line(length_mm, angle_deg)`: straight, at `angle_deg` to the edge's
  tangent, from 0 (in line with the edge, along its extension) to 90 (square
  to it) for a lead-in, and from 0 up to below 180 for a lead-out. A
  lead-out angle above 90 turns back into the scrap as a dogleg (for example
  120 degrees); 180 would run straight back along the cut and is refused.
  A dogleg turns back towards the loop's own lead-in. It may cross the
  lead-in's kerf, and must end in uncut skeleton (Hypertherm, *Thick metal
  cutting techniques*, white paper 807850 r2: p. 3 turns about 120 degrees
  "into the skeleton" so the molten metal "melts the tab"; p. 6 cuts the
  segment after the turn fast for the arc "to reattach to the opposite side
  of the kerf"). So, from where its kerf has left the loop's
  (`kerf / sin(angle_deg)` along it), each stretch of its centre line
  inside the lead-in's kerf must cross the lead-in's centre line exactly
  once, taking no longer over it than a crossing at that angle does
  (`kerf / sin` of the angle), and its last kerf width must lie outside the
  lead-in's kerf and the pierce crater (half a kerf and
  `pierce_clearance_mm` round the pierce). A dogleg that runs back along the
  lead-in (60 degrees in, 120 out ends on the pierce point) is refused,
  naming the loop and what to change (#486). Every lead-out shape is held
  to the same rule (#524): a square `Lead.line` back along a square lead-in,
  a `Lead.arc` half turn mirroring the lead-in's (ending on its pierce
  point), or a lead-out shortened to fit a small hole whose end lies in the
  pierce crater is refused, saying how much further it must end. The arc's
  "kerf has left the loop's" point is where its centre line is a kerf from
  the loop's tangent; a lead-out that never gets that far is held only to
  the pierce crater, over its last kerf width. In a hole whose leads the
  planner fitted to it (shortened to the hole, or pierced at its centre),
  a lead-out that still cannot end on plate has its straight part
  shortened (to 3/4, 1/2, 1/4 or 1/10: a part of the lead-out already
  proven clear) until it does; where none does, the hole is cut without
  one (Hypertherm FAQ "How can I cut better holes?": "Don't program a
  lead-out; instead, use an overburn technique ... staying on the hole
  radius"). Both are reported in `diagnostics`. The overburn is
  `overcut_mm`, never added by the planner: the report of a hole cut
  without a lead-out says whether it overburns, and where `overcut_mm` is
  0 or less, that none was cut, with the FAQ's figure ("go 0.100″ past the
  lead-in kerf, staying on the hole radius": `overcut_mm` 2.54 mm and half
  the kerf, the lead-in's kerf ending half a kerf past the loop's start)
  as the setting that adds one (#544). With cutter compensation,
  which goes off over the lead-out's straight part, a hole with no such
  lead-out is refused. A lead-out as declared
  (an outline, or a hole large enough for its leads) is refused, saying
  what to change; in a hole, `lead_out=Lead(0, 0)` programs none. An
  in-line lead-out is the
  in-line overrun along the cut. An in-line lead-in belongs at a corner (below): on a straight edge its pierce would lie on
  the kerf path, against the part, and is refused by the pierce clearance.
- `Lead.arc(radius_mm, sweep_deg)`: a tangent arc of that sweep, more than 0
  and at most 180 degrees (beyond a half turn the arc turns back towards the
  cut).
- `Lead.line_arc(length_mm, radius_mm, sweep_deg=90)`: a straight part
  tangent to an arc of that sweep: the lead-in runs the line, then the arc
  onto the cut. `Lead.arc_line(radius_mm, length_mm, sweep_deg=90)` is the
  same shape as a lead-out reads it, arc off the cut, then the line.
  With the default quarter turn its leads are `Lead(length_mm, radius_mm)`'s.

Sources: Aerotech CADFusion 3.00.000 help, "Lead Moves" ("A lead move can be
a line or it can be a circular arc": a line with its angle and length, an
arc with the "full angle that the lead move sweeps through" and its radius);
Autodesk Fusion, "2D Contour reference", Linking tab (Lead-In Sweep Angle,
Horizontal Lead-In Radius, the Linear Lead-In Distance tangent to the arc
that the controller switches compensation on over, and the lead-out alike);
eCam, "Generic cutting module" (tangent arc, perpendicular, slant line and
"Extension", which puts the leads at a corner). How long: Hypertherm,
*Thick metal cutting techniques*, white paper 807850 r2, p. 8 ("as a general
rule lead-in length should be equal to the material thickness"); its p. 3
"dogleg" lead-out turns about 120 degrees into the skeleton, which a
lead-out `Lead.line` accepts with angles above 90 up to below 180 (lead-ins
stay 0 to 90). None is assumed: the lengths, radii, angles and sweeps are
the caller's.

- **At a corner**: an in-line lead-in that meets the loop at a corner of the
  kerf path (the arc the offset puts round a drawn outside corner, or its
  end) starts the loop where that arc ends and comes in along the next
  edge's extension, past the corner, through the scrap. With an in-line
  lead-out too, the corner's arc is not cut: the lead-out runs on along the
  previous edge's extension, and the two straight kerfs cross beyond the
  corner. Each must run at least half a kerf past where the two edges' kerf
  paths meet, so the corner is cut through, or the cut is refused naming the
  lengths needed; `overcut_mm` must be 0 there (the lead-out is the overrun),
  and wear or control compensation is refused with it (the path crosses
  itself). A rectangle started at a corner with `Lead.line(6, 0)` both ways
  cuts a square corner: lead-in along the bottom edge's extension, lead-out
  down the side edge's.
- **Placement**: every shape is placed and proven like the plain lead: its
  kerf clear of every part and its pierce keeping `pierce_clearance_mm`, at
  the loop's start, at the start `lead_placement` chooses or at a declared
  start (`starts=`), refused by name where it is not clear. A loop starts at
  its first vertex; where the leads there would leave the scrap (a corner
  of a straight-edged hole), they move to the middle of the longest edge
  whose leads are clear, or, for an in-line lead-in, to the first of the
  loop's corners where they are (reported). In a hole too small for its leads only
  `Lead(length_mm, radius_mm)` moves its pierce to the hole's centre; a
  shape of its own is refused there, by name. A common line is entered
  straight along its line, `lead_in.length_mm` long, whatever the shape.
- **Compensation**: `compensation="wear"` turns G41/G42 on over the lead-in's
  straight part and off over the lead-out's, so both need one (`Lead.arc`
  has none and is refused). Both `compensation="wear"` and
  `compensation="control"` refuse a dogleg lead-out (`Lead.line` with
  `angle_deg` above 90). `compensation="control"` also needs the written
  lead to run tangent into the cut: a straight part and an arc, so
  `Lead.line` is refused there; its lead arcs are cut in pieces of at most a
  quarter turn, like the loop's arcs.
- **Overcut and overrun**: `overcut_mm` cuts on round the loop past the
  start (the loop's own path: on a straight edge, in line with it); a
  negative value starts the lead-out that far before the loop closes
  (negative overburn: Hypertherm, "Troubleshooting cut quality problems: hole
  quality", a radiused lead-in "with a very small or negative lead-out"; a
  short straight lead-in with "a small leadout (positive overburn)";
  Hypertherm FAQ "How can I cut better holes?": "Don't program a lead-out;
  instead, use an overburn technique ... staying on the hole radius").
  The beam must stop where its kerf still meets the kerf cut at the
  loop's start (its lead-in, or the start itself), so the loop is cut
  through: the plasma off command "issued before crossing the kerf",
  with the slug dropping as the arc extinguishes (Hypertherm, "Techniques
  to improve small hole cut quality on carbon steel with a CNC plasma
  system", 2001, "Kerf crossing point"). A negative overcut that stops
  further back, or before half the loop, is refused: it would leave a
  tab, and tabs are `micro_joints`. Any stop within one kerf along the
  loop always meets it. The report lists each loop cut short with its
  uncut length (`stopped_short`: part, hole, `uncut_mm`).
  `Lead.line(length_mm, 0)` as the lead-out is the straight overrun: at a
  straight edge it continues along the cut, at a corner along the previous
  edge's extension.

### Pierce

Each pierce point keeps `pierce_clearance_mm` (default one kerf)
beyond half a kerf from every part. In a hole too small for the leads, the
pierce moves to the hole center (reported).

### On the sheet

The sheet is the setup's stock box. Every pierce point and
every lead-in and lead-out lies on it with its kerf (half a kerf inside each
edge, within `tolerance_mm`), so the torch is never fired beside the plate:
a pierce needs the plate under it (Hypertherm, *Thick metal cutting
techniques*, white paper 807850 r2, p. 8: the torch is positioned "over the
pierce location" for its initial height sensing, and the arc must "transfer
to the surface of the plate"). A loop whose leads would leave the sheet at
its own start is started where they are on it and clear of the parts: the
middle of its longest straight edge that allows it, or the next start
`lead_placement` allows, with the lead-out measured where it leaves the
loop after `overcut_mm` (reported in the diagnostics). A loop with no such
start, or a start declared with `starts=` whose leads leave the sheet, is
refused before any move, naming the loop, the point furthest out, the
sheet's edge and by how much its kerf is past it: move the start
(`lead_placement`), shorten the lead or use a larger sheet. Chain links and
a common line's pierce and lead are held to the same rule. Not held to it,
because they are meant to start or end beyond an edge: the lead-in of an
edge start (`edge_starts`), the crop cut and the skeleton cut-up, whose
ends the caller places. The loop's own cut is held to it too (#517): the
kerf path runs half a kerf outside the part, so a part drawn on the
sheet's edge would be cut there with its whole kerf off the plate, the
beam on (a plasma arc loses its transfer, a laser cuts the table). Such a
cut is refused before any move, naming the loop, the point furthest out,
the sheet's edge, and how far to move the part in from it (at least the
kerf, so the whole kerf lands on the plate), or use a larger sheet. A nest keeps this
room and its edge margin for every part ([nesting](../nesting.md)); the cut
itself knows the stock box only, not a remnant's outline or holes.

### Small holes

`small_holes=SmallHoles(feed_percent=60, max_diameter_mm=None,
height_control_off=True)`: holes up to `max_diameter_mm` (default 1.5 ×
the sheet thickness, Hypertherm's definition) are cut at the reduced feed,
with torch height control off.

### Heights

`height_mode="fixed"` (default) holds one Z, the cut height above
the sheet top: the controller handles probing, pierce height and height
control (QtPlasmaC, lasers). `height_mode="program"` writes the moves itself:
up to `travel_height_mm`, down to `pierce_height_mm`, beam on, `pierce_delay_s`,
down to `cut_height_mm` at `plunge_mm_min`.
The pierce delay is a dwell with the beam on. On a GRBL laser (M4, dynamic
power, off while the machine stands still) the GRBL post holds the beam on
for it at constant power (`G1 M3`, `G4`, `M4`); a post that cannot is
refused rather than writing a dwell with the beam off.

### Posts

Generic G-code (`M3 S`/`M5`, declared THC words), GRBL laser
(`M4 S`, [examples/grbl_post.py](../../examples/grbl_post.py)), [QtPlasmaC](../qtplasmac-post.md), [Centroid CNC12
plasma](../centroid-plasma-post.md) and [WinCNC plasma](../wincnc-plasma-post.md).
Torch height control itself runs in the controller (arc voltage); posts
only switch it on and off where the controller takes that from the
program (QtPlasmaC `M63/M62 P2`), and leave it to the material setup on
Centroid and WinCNC.

### Height control

`height_control=True` turns torch height control on after
the lead-in and off before the lead-out of each loop.

### Micro-joints

`MicroJoints(width_mm, count=... or spacing_mm=...,
holes=False)` leave uncut bridges on outlines; the beam turns off over each
and fires again after it (no pierce clearance there). Not with wear or
control compensation.

- `power_percent` is the laser power (posted as S). Power and feed per loop,
  ramps at corners and fly cutting:
  [Laser](#laser-power-per-feature-corner-ramps-and-fly-cutting).

### Lead placement

`lead_placement=camlib.LeadPlacement(keep_off, keep_off_distance_mm=...,
prefer=...)` says where loops may start, and so where their leads go (a
lead leaves a small mark where it meets the cut). `keep_off` holds the
stretches of outline that must not carry a lead (a seen, sealed or welded
edge), as `TracePath` lines and arcs along the drawn edges in the sheet's
coordinates; a start stays `keep_off_distance_mm` along the outline from
them (no default). `prefer` is `"as_drawn"` (the loop's own start, then the
middle of its longest straight edges), `"corner"` (a corner of the loop,
the sharpest first; on an outline the lead meets the middle of the arc the
kerf path makes round the corner) or a direction `(dx, dy)` (the start
furthest that way). Each loop starts at the first place, in that order,
that is off the kept-off edges and whose leads and pierce are proven clear
of the parts; a loop with no place off them is refused by name. The report
counts the loops moved (`leads_moved`). For nested parts declare the edges
on the part, `NestPart(no_lead=...)`, and pass the nest's `result.no_lead`
as `keep_off` ([nesting](../nesting.md)). Not planned together with
`common_line`. `starts=...` declares where loops start: points on the
parts' drawn edges, in the sheet's coordinates. A loop whose edge passes
through one starts there, whatever else is declared, and is refused, never
moved, when its leads are not clear there. A nest planned with
`lead_room="at_leads"` kept room for the leads at those places only and
gives them as `result.lead_starts`.

### Corner loops

`corner_loops=camlib.CornerLoops(overshoot_mm,
min_angle_deg=..., max_angle_deg=...)` cuts a loop into the scrap at the
parts' outside corners. A plasma arc trails the torch and a machine slows
to turn, so a corner cut in one pass comes out rounded or undercut; with a
loop the cut runs `overshoot_mm` straight on past the corner, turns round
in the scrap and comes back onto the next edge the same distance before
the corner, so both edges are cut straight through it at full feed. With
`t` the change of direction at the corner, the loop is a circle of radius
`overshoot_mm / tan(t / 2)` tangent to both edges, written as arcs of a
quarter turn (a square corner: three quarter arcs of radius
`overshoot_mm`). Corners turning by `min_angle_deg` to `max_angle_deg` get
one; there are no defaults. Inside corners (and a hole's) get none, nor
does the corner a loop starts at: the leads are there. Every loop is
proven clear of every part like a lead, and a loop that is not refuses
the cut, naming the kerf path; `Nest.for_cut` keeps room for the loops
([nesting](../nesting.md)) and `Nest.remnant` counts what they cut. Micro-joints
are never placed in a loop. Not planned together with `common_line` or
wear compensation. The report counts them (`corner_loops`); their length is
in `cut_length_mm`.

### Corner slow-down

`corner_slowdown=camlib.CornerSlowdown(distance_mm,
feed_percent=..., min_angle_deg=..., height_control_off=True)` cuts from
`distance_mm` before a corner to `distance_mm` after it at `feed_percent`
of the feed, so the arc catches up with the torch. A corner is a change of
direction of at least `min_angle_deg`: a sharp join (an inside corner), or
the tight arc the kerf offset puts round a drawn outside corner. Drawn
fillets and circles larger than that are no corners, a small hole keeps
its `small_holes` feed, and a corner with a loop needs no slow-down and
gets none. There are no defaults. The slow-down is posted as ordinary feed
words. With `height_control=True` torch height control is held off over
each slowed stretch (the arc voltage rises as the torch slows, and a
control that follows it would dive); that is posted only by a post whose
controller switches height control from the program (QtPlasmaC's
`M62 P2`/`M63 P2`), and refused by the others as `height_control` is. Set
`height_control_off=False` where the controller holds it itself (a
velocity anti-dive). Not planned together with `common_line`. The report
counts the slowed stretches (`corner_slowdowns`), and `feed_seconds`
includes them at their feed. A laser's ramp of feed and power is
[`corner_ramp`](#laser-power-per-feature-corner-ramps-and-fly-cutting).

### Chain cutting

`chain=camlib.ChainCutting(max_link_mm)` joins the
outlines of parts cut one after the other by a straight cut through the
scrap, from the end of one outline's lead-out to the start of the next
one's lead-in: the beam stays on, and the next part needs no pierce and no
pierce delay (Amada AP100US, "Chain and Bridge Cutting": one continuous cut
for the part boundaries, holes cut on their own, a longest chain length).
A link is cut only where it is no longer than `max_link_mm` (no default),
its kerf is proven clear of every part like a lead and, with
`avoid_cut_parts`, it keeps that clearance from the pieces already cut
free; where it is not, the beam goes off and the next outline is pierced
as before. Holes are always pierced. Parts cut one after the other, equally
deep, whose outlines start within `max_link_mm` of each other form a
chain: its holes are cut first, then its outlines, so every hole is still
cut before its own outline and nested parts before the parts round them.
Which parts follow each other is `part_order`'s. A chained outline starts
where a link reaches it: of its corners, stroke ends and edge middles
(less any edge `lead_placement` keeps free of leads), the one with the
shortest clear link whose leads are clear too; `leads_moved` counts it
when `lead_placement` is declared. Where none is reachable the outline
starts as it otherwise would and is pierced. A link is fed at the cut's feed with height control off,
like a lead, and posted as an ordinary feed move with the torch on. Not
planned together with `common_line`. The report counts the links
(`chain_links`) and their length (`chain_length_mm`, not in
`cut_length_mm`); `pierces` and `dwell_seconds` drop accordingly.

### Bridges between parts

`bridges=camlib.Bridges(width_mm,
max_length_mm=..., max_parts=...)` keeps neighbouring parts joined to each
other by an uncut strip of the scrap between them, so small parts do not
tilt or drop between the slats and come off the table together, to be
broken apart afterwards (Amada AP100US, "Chain and Bridge Cutting": bridge
size and the greatest distance between parts allowed for one). Where two
parts at the same nesting depth have straight edges facing each other, no
more than `max_length_mm` apart and overlapping by the bridge and a kerf
either side, each outline's kerf path is opened over the bridge and the two
openings are joined by two cuts across the gap. The two outlines are then
one closed loop round both parts, cut on one pierce; the strip between the
crossing cuts, `width_mm` wide between the kerfs' edges, is never cut. The
nearest pairs are bridged first. A pair gets one bridge and a group is a
tree of at most `max_parts` parts: two bridges between one pair, or a ring
of bridged parts, would enclose a window of scrap needing a pierce of its
own. Parts with no facing neighbour in reach keep their own outline. There
are no defaults. The crossing cuts are proven clear of every part like any
kerf; the group's holes are cut before its loop; with `avoid_cut_parts`
the group comes free as one piece. Leads, micro-joints, corner treatment
and chain cutting apply to the group's loop as to any outline. Not planned
together with `common_line`. The report lists each bridge (`bridges`: its
two parts, its middle and the distance it spans) and the groups
(`bridged_groups`); `order` names every part of a group at its loop.

### Skeleton cut-up

`skeleton=camlib.SkeletonCutUp(max_piece_mm,
part_clearance_mm=..., run_off_mm=..., area_mm=(x0, y0, x1, y1))` cuts
the lace left round the parts into pieces small enough to lift off the
table, after every part is cut and before a crop cut (Hypertherm, ProNest
"Skeleton Cut-Up": dedicated cuts that make the skeleton easy to remove).
The cuts are straight lines on an even grid over `area_mm` (the sheet, or
the part of it the nest used, e.g. `NestResult.used_bounds_mm` out to the
sheet's edges; there is no default, as the planner does not know which
edges are the sheet's), no further apart than `max_piece_mm` each way. A
line is cut only where it is over the lace: it stops `part_clearance_mm`
short of every part's kerf (0: it runs into the kerf, so the piece is
severed there), and it never runs over a hole, where there is no plate
under the torch. Each stretch is pierced once, at its end nearer a part
and the pierce clearance from every part, and cut straight to its other
end; where that is the area's edge it runs `run_off_mm` past it. The short
neck left at a pierced end that faces a part holds the piece until the
lace is lifted. Every pierce crater and every kerf is proven clear of
the parts like a crop cut's; height control is off over these cuts (they
cross kerfs already cut). With `avoid_cut_parts` every part is a freed
piece by then: the pierces and the ends of the cuts also keep that
clearance from every part, so the lines stop that much shorter. The report counts them (`skeleton_cuts`,
`skeleton_length_mm`); each is one of `pierces` and their length is in
`cut_length_mm`. `Nest.remnant(..., skeleton=...)` removes the area it
divides from the remnant ([nesting](../nesting.md)).

### Crop cut

`crop=camlib.CropCut(((x0, y0), (x1, y1)))` (or three points
for an L) adds a last cut that frees the usable offcut from the skeleton.
The points are the kerf's centre line in the sheet's coordinates. The beam
is pierced at the first point and follows them at the cut's feed and
height, with no leads and no kerf offset. Nothing is assumed about the
sheet's edges: put the ends on the edge, or past it by the run-off your
shop uses (the machine's travel is checked as for any move). Its pierce
crater and its kerf are proven clear of every part, and with
`avoid_cut_parts` the travel to it goes round the pieces already cut. The
report gives `crop_length_mm`; `Nest.remnant(..., crop=...)` then returns
the offcut as a piece of its own ([nesting](../nesting.md)).

### Crop and skeleton cuts with `compensation="control"`

(#718): the
controller offsets these cuts as it does a loop, so each is planned and
written as one compensated stretch. Its offset turns on over the first of
the line (the lead-in's `length_mm`) and off over the last of it (the
lead-out's `length_mm`); between them the kerf runs on the line asked for.
The pierce, and the end, are half a kerf beside the line, on the side away
from the controller's offset (the right of travel, the left with
`reverse=True`), and the kerf's path from and to them is what is proven
clear of every part. A line too short to turn the offset on and off is
refused with the length it needs; the skeleton cut-up leaves such a
stretch uncut and keeps half a kerf more from the parts.

Every lead and kerf path is proven not to touch any part, and every pierce
crater to stay clear of them, before any motion is produced. The simulated
sheet is cut through wherever the kerf passes. Not modeled: tipped-up parts
after they are cut free (plan travel heights accordingly). Bevelled edges are
[`BevelCut`](bevel-cutting.md#plasma-and-laser-bevel-cutting-bevelcut)'s.

## Common-line cutting

`common_line=camlib.CommonLine(min_length_mm=...)` cuts the shared straight
edge of two parts once instead of twice. It is off unless set.

```python
cut = camlib.ThermalCut("plasma", torch, parts, feed_mm_min=2500, cut_height_mm=1.5,
                        lead_in=camlib.Lead(length_mm=3, radius_mm=3),
                        common_line=camlib.CommonLine(min_length_mm=10), **cutting)
gap = cut.common_line_spacing_mm()   # place the parts this far apart
```

- **Spacing**: a common line is one cut between two parts placed a kerf apart
  (Autodesk Fabrication CAMduct, *Common Line Cutting*: the margin between
  parts is the kerf, along straight edges; Hypertherm ProNest, *Common Line
  Cutting*). In camlib the kerf path runs the applied offset (half a kerf plus
  the boundary allowance) outside every part, so the spacing is exactly twice
  that: `common_line_spacing_mm()` (the kerf plus `boundary_tolerance_mm`, plus
  twice the parts' `boundary_error_mm`). The one cut is then the ordinary
  compensated path of both parts, and the kerf proof covers both sides of it.
- **Detection is exact**: the kerf paths of the two parts must coincide, to
  the operation's `tolerance_mm`, along a complete straight edge of both, at
  least `min_length_mm` long, ending at outside corners where the two parts
  are flush (their neighbouring edges in line). That covers pairs, rows and
  rectangular grids of parts.
- **Grids**: where four parts meet, the common lines one way and the other
  cross. The shared edges that lie in one line are then one cut, from the
  group's outline on one side to its outline on the other, each shared edge
  cut once; the lines across are cut the same way and cross them. All of
  them come before the group's outline, so every part is held by the sheet
  until the outline frees the group. The report's `common_lines` lists each
  such cut once, with `pairs`: every pair of parts it separates.
- **Refused, never cut twice**: kerf paths that coincide in any other way
  (part of an edge, parts not flush, a shorter edge than `min_length_mm`,
  parts staggered so that a common line ends where only one of its two parts
  has another beyond it, a part against a hole wall, arcs), and facing edges closer than the spacing. The message names the parts
  and the spacing. Facing edges further apart are cut separately as always;
  where their kerfs overlap this is reported. With no common line at all the
  operation plans exactly as without the option, and says so in the report.
- **Order**: the holes of the parts first, then each common line, then the one
  outline of the group, so every part is held by the sheet until its last edge
  (Kinetic PrimeCut, *Common Line and Common Crop Cutting*: "Holes in the
  parts are always cut before the common lines"). The outline runs straight
  across each end of a common line as one move.
- **Pierce and lead**: each common line is pierced in the scrap on its own
  extension, `lead_in.length_mm` beyond the outline, and entered straight along
  the line (no arc); it ends on the outline without a lead-out. The pierce
  keeps `pierce_clearance_mm` from both parts and the lead is proven clear of
  them, or the operation refuses and asks for a longer lead. The outline is
  pierced and led as any outline. It crosses the
  lead-in kerf of each common line, which suits plasma and laser (PrimeCut
  advises against cuts that cross gaps for flame cutting only).
- **Kerf paths apart**: parts with common lines are offset one by one, so
  what the offset of the whole sheet proves in an ordinary job is proven here
  by exact line and arc distances: outside the declared common lines no two
  parts' kerf paths touch or cross, and none runs inside another part's
  applied offset (a curved stretch closer than the spacing is refused).
- **Leads and earlier kerfs**: in a job with common lines every pierce lies
  in uncut sheet and every lead-in and lead-out keeps a full kerf width from
  the center of every kerf cut before it, so no lead runs over an open slot;
  otherwise the operation refuses, naming the lead. Only the group's outline
  meets earlier kerfs, at the ends of its common lines.
- **Kerf side**: a common line has a part on both sides, so one of the two is
  on the poorer side of a plasma arc ("it is impossible to preserve the kerf
  side", PrimeCut) and the controller cannot trim the kerf: `compensation="wear"`
  is refused with `common_line`. So are `micro_joints`.
- **Report**: `common_lines` lists each one in cutting order (`parts`,
  `start_mm`, `end_mm`, `shared_length_mm`); `pierces` counts them, `loops` and
  `order` the closed loops (a group's outline is listed under its first part).

## Laser: power per feature, corner ramps and fly cutting

Three options of `ThermalCut` for lasers. All of them hold their values to
what the head is run at, which its owner declares; camlib knows no value for
any head:

```python
head = camlib.LaserHead("laser", kerf_width=0.2,
                        nozzle_diameter=3, nozzle_length=15, body_diameter=25, body_length=80,
                        power_range_percent=(5, 100),    # the least power the source stays lit at, the most
                        feed_range_mm_min=(200, 12000))  # what the table follows
cut = camlib.ThermalCut("laser", head, parts, 6000, 1, pierce_delay_s=0, power_percent=80,
                        lead_in=camlib.Lead(1, 1), lead_out=camlib.Lead(0.5, 1),
                        features=(camlib.CutFeature(((0, 3),), power_percent=45, feed_mm_min=1200),),
                        corner_ramp=camlib.CornerRamp(6, feed_percent=40, power="speed", steps=4, min_angle_deg=60),
                        fly_cut=camlib.FlyCut(acceleration_mm_s2=2000, holes=((0, 0), (0, 1), (0, 2))),
                        tool_number=1, length_register=1)
```

With declared limits every power and feed of the operation is held to them
(the cut's own, `small_holes`, `corner_slowdown`, every pass of a
`ThermalMark`), and one outside is refused by name with the limits. A head that
declares none works as before, without these three options.

**Power and feed per feature.** `features=(CutFeature(loops, power_percent=...,
feed_mm_min=...), ...)` cuts the named loops, `(part, hole)` or `(part, None)`
for a part's outline, at exactly the power and feed given for them, leads
included. Both are declared, never derived: `small_holes` does not slow a named
loop. Every other loop runs at the cut's own. A loop named twice, one the
parts do not have, and the outlines of one bridged group at different settings
are refused. A chain link joins only outlines cut at one setting. The order of
cutting does not change. The report counts the named loops
(`feature_loops`). Not with `common_line`. The beam is fired at each loop's own
power, so every post that writes a power writes these (generic G-code, GRBL,
LinuxCNC); the plasma posts, whose controllers take no power from the program,
refuse anything but 100 % by name. Engraving at reduced power, in one pass or
several, is [`ThermalMark`](marking.md#plasma-and-laser-marking-thermalmark) with
`more_passes`.

**Ramps at corners.** A machine slows down to turn a sharp corner; a beam left
at full power there burns it. `corner_ramp=CornerRamp(distance_mm,
feed_percent=..., power=..., steps=..., min_angle_deg=...)` brings feed and
power down together over `distance_mm` before each corner and up again after
it, in `steps` equal steps on each side. Step `k` of `n` from the corner runs
at the corner's share plus `k / n` of what is missing to the whole; the corner
itself (and the tight arc the kerf offset puts round a drawn outside corner)
at the declared share. `power="speed"` keeps the power in proportion to the
feed, so each millimetre gets the same energy; a number is the percentage of
the loop's power at the corner, a profile of its own. What a corner is is as
for `corner_slowdown`. Between two corners nearer than twice the distance each
point belongs to the nearer one. Nothing has a default.

The profile is a staircase because that is what the controllers document: a
power word holds from the start of its move to the start of the next. What
the beam does inside a move is the controller's:

| Controller | Between moves | Inside a move |
| --- | --- | --- |
| GRBL 1.1, laser mode, `M4` | A new `S` with a move is taken "instantaneously through each motion without stopping" (Grbl v1.1 Laser Mode, *Laser Mode Operation*); each planner block starts with its own (stepper.c `st_prep_buffer`) | The power follows the real speed over the programmed one, "Dynamic Laser Power Mode"; so while the machine brakes into the slower step the energy per millimetre stays the step's |
| GRBL 1.1, laser mode, `M3` | The same | Constant |
| LinuxCNC 2.9, `M67` | "The actual change of the specified outputs will happen at the beginning of the next motion command" (M-code reference, *M67 Analog Output, Synchronized*) | The output holds its value, also while the machine brakes; scaling it by the speed is the machine's own HAL |

The decoder reads every step back, power and feed, and compares it with the
plan. Not planned with `corner_slowdown`, `common_line`, `height_control`
(a plasma torch's corners are `corner_slowdown`'s) or wear and control
compensation. Small holes keep their reduced feed, and a hole cut in sweeps has
no ramp: it is cut at one speed. The report counts the corners
(`corner_ramps`).

**Fly cutting.** In thin sheet the beam cuts through at once, so a grid of
holes needs no pierce, no leads and no stop at each corner:
`fly_cut=FlyCut(acceleration_mm_s2, holes=None, max_gap_mm=None)` runs the head
straight along every line that carries hole edges, at the cut's feed, with the
beam on over the edges and off over the webs. All edges on one line, cut at one
power and feed, are one sweep; a web longer than `max_gap_mm` ends it, and
the head goes on at the rapid. Lines of one direction follow each other across
the sheet, each from its nearer end.

- *What can be cut so*: holes with straight edges only, at any angle, whose
  corners point out of the hole: squares, rectangles, triangles, hexagons.
  Each edge is one straight stretch of the kerf path and is cut from corner to
  corner, so two sweeps cross at every corner and the slug comes free.
- *What cannot*, and is refused by name: a round hole, a slot with round ends,
  or a hole with a corner that sticks into it (the kerf path goes round that
  corner on an arc). A straight sweep only touches a circle; following it on
  the move needs a curved path from hole to hole, which is not planned. Also a
  hole with another part in it (that part comes first, the sweeps come before
  every part), an edge too short to switch the beam over, and a corner on an
  edge `lead_placement` keeps free of starts. `holes` names the ones to cut;
  the others are pierced as usual. Without it every hole must qualify.
- *Run-up and run-out*: each sweep starts `v² / 2a` before its first edge and
  ends as far past its last, beam off, `v` the feed and `a` the declared
  acceleration, the machine's own along the sweep (GRBL `$120`-`$122`, mm/s²;
  LinuxCNC `MAX_ACCELERATION`). 6000 mm/min at 2000 mm/s² is 2.5 mm. The head
  passes over neighbouring holes, webs and the sheet's edge there; the
  machine's travel is checked when the program is posted.
- *On and off points* are the edges' own ends. The beam comes on at a corner
  of the hole at full speed: there is no pierce and no pierce delay, so the
  power and feed must cut this sheet at once, and that is the caller's to
  know. Neither controller documents a switching delay a program could take
  back, so none is compensated. LinuxCNC sets the output in the servo cycle
  its move starts in: the machine declares that time (`beam_power_delay_s`),
  and a feed at which it is more than the output tolerance is refused with the
  highest feed that is not.
- *Order*: the swept holes are cut before everything else, so no part is free
  yet. The sweeps do run over slugs of this same cut that are already free,
  which is why `avoid_cut_parts` is refused with it. Also refused with
  `common_line`, `height_control`, `micro_joints` on holes, and wear or control
  compensation.
- *Checked*: the finished moves are read back on their own (where the beam is
  on, at what power and feed, the distance before and after) and compared with
  the holes' edges; every stretch is proven clear of the parts as a kerf
  path; the stock is cut by exactly the moves the beam is on over. After
  posting, the decoded program is compared with the plan point by point and
  cuts the stock again.

The report's `fly_cut` gives `holes`, `sweeps`, `switched_on`, `cut_length_mm`
and `dark_length_mm`; the holes are in `loops` and `order`, not in `pierces`.
A ramp and a sweep need a post whose controller documents a power change
without a stop ([Posts](../posts.md#beam-power-on-the-move)); every other post
refuses them by name.

## Edge starts (experimental)

`ThermalCut(edge_starts=camlib.EdgeStarts(run_on_mm, max_lead_mm=...,
from_kerfs=False, delay_s=0))` opts into starting loops in open material.
The planner extends a straight lead to beyond the stock box by `run_on_mm`,
or, with `from_kerfs=True`, to an earlier straight kerf in this operation.
It chooses the shortest candidate within `max_lead_mm` whose lead clears
all kept parts. Loops without such a candidate use their ordinary pierce.
This option does not make a thickness beyond the torch's piercing capacity
safe to program: some loops can still need piercing.

The beam starts at cut height with a distinct `BeamStart` event, followed
by the declared `delay_s`, without a pierce-height move or pierce delay.
The report counts `edge_starts` separately from `pierces`. Before releasing
the start event, the planner checks that its position is outside the sheet
or its stock cell is completely cut through. Possible remaining material
is refused. Stock checks use conservative bounds, so a narrow kerf may
require a finer stock grid to prove it open.

References: Hypertherm, *Thick metal cutting techniques*, white paper
807850 (torch at cut height off the plate edge, motion delay, then entry);
US patent 10,195,682 (starts over previously cut paths).

The [WinCNC plasma post](../wincnc-plasma-post.md) supports `BeamStart` when
the machine declares `edge_start_cut_z_mm` and program-controlled THC.
It uses WinCNC's published cut-height and native torch-on primitives,
independently decodes the sequence, and keeps ordinary pierces distinct.
Other supplied posts refuse an edge start unless they implement and check
a documented controller sequence.
