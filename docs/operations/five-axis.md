# Five-axis milling

[All operations](../operations.md) · passes whose tool axis turns while it cuts. They need tri-dexel stock
(`DexelStockSpec`) and a post that drives rotary axes. Start with the
[multi-axis guide](../multi-axis-guide.md): it declares a machine and runs a
whole job of each kind.

| Operation | Use it for |
| --- | --- |
| [`MultiaxisFinish`](#five-axis-finishing-multiaxisfinish-multiaxiscontour) | curved faces |
| [`MultiaxisContour`](#along-an-edge-multiaxiscontour) | edges, half-round grooves, engraving and V grooves on a curved face |
| [`Swarf`](#swarf-milling-swarf) | ruled walls, cut with the side of the cutter |

## Five-axis finishing: `MultiaxisFinish`, `MultiaxisContour`

A cutter led over a surface, or along an edge, while the tool's axis turns.
You say where the cutter touches the part (`passes=`), which way the tool
points there (`axis=`) and how far apart the passes are. camlib sets the
cutter on every contact, keeps the cutter, neck, shank and holder off the
part, smooths the axis for the machine and proves every move. The
mathematics, with every derivation, is [multi-axis.md](../multi-axis.md),
section 8.

```python
from camlib import (DexelStockSpec, GeodesicPasses, MultiaxisFinish,
                    SurfaceAxis, SurfaceMesh)

finish = MultiaxisFinish(
    "dome", tool, SurfaceMesh(facets, surface_error_mm=0.002),
    GeodesicPasses(),                  # inward from the surface's edge
    SurfaceAxis(lead_deg=15),
    clearance_z_mm=60,
    scallop_height_mm=0.005,
    part=rest_of_the_part,             # and any clamp to keep off
    clearance_mm=1, retract_mm=2,
    avoid_tilt_deg=30, max_deviation_deg=3,
    feed_mm_min=1500, plunge_mm_min=400, spindle_rpm=12000,
    tool_number=3, length_register=3, coolant="flood",
)
```

It needs tri-dexel stock (`DexelStockSpec`) and a post that drives rotary
axes. In a `Setup` with `rotary=` the operation is smoothed for that
machine, and its rotary joints are turned back before they run out: out of the
way between two cuts, over the direction where the joint next to the work may
turn to any angle. A cut that asks for more than the joint has left is broken
there and goes on once it has turned back (`rewinds` in the report). Machining limits (avoid areas, containment) are two-dimensional and
do not apply to a tool that leans: put clamps into `part`.

### The surface

`surface` holds the faces to finish, their facets counterclockwise seen from
outside the material. Facets that disagree about the outside are refused.
A mesh's own normals jump from facet to facet, and a tool axis taken from
them would jump too, so the normal used is that of the smooth surface the
mesh stands for: averaged round each corner without crossing a crease and
interpolated between. `surface_error_mm` decides what a crease is, an edge
that bends more than a smooth surface within that error could. **Declare the
error your tessellation has.** A mesh declared exact is finished as the
polyhedron it is, with the tool swinging at every edge.

`part` is everything else the tool must not touch.

From a CAD solid both come of one mesh, with its error:
`surface, part = camlib.cadquery.export_face_surfaces(solid, faces)`. They
share their points along every edge between them, so no gap or overlap is
left there. When several operations finish different faces of one solid,
`whole = camlib.cadquery.SolidSurface(solid)` meshes it once and
`whole.split(faces)` gives each its two.

### Choosing the axis

| `axis=` | The tool | Use it for |
| --- | --- | --- |
| `SurfaceAxis(lead_deg, tilt_deg)` | leans from the surface's normal: `lead_deg` toward the feed, `tilt_deg` to its left | open surfaces: domes, blades, moulds without deep walls |
| `FixedAxis(axis)` | one direction | areas one tilted setup reaches; the smoothest motion there is |
| `PointAxis(point, lean="toward")` | runs through a point above | cavities and ports reached through an opening: the point in the opening |
| `PointAxis(point, lean="away")` | points at a point inside | bosses and domes |
| `CurveAxis(points, lean=...)` | runs through the nearest point of a curve | long slots (the curve over the middle), blades (the camber line) |
| `InterpolatedAxis(guides)` | takes given directions at given points and blends between | what the others do not fit: one guide wherever the tool has to pass something |

**Lead.** With the tool along the normal a ball touches at its tip, where it
does not turn: the cutting speed there is zero. Leaning by an angle `a` moves
the contact out to the radius `R sin a`, so the speed is
`2 pi n R sin a`: a quarter of the cutter's nominal speed at 15 degrees,
a third at 20. Lead also decides which side cuts. A positive lead leans the
spindle forward and drags the tip; a negative one pushes it. With a flat or
bull-nose cutter lead is what makes it fit the surface: across the feed the
cutter's curvature is `sin a / R` (flat) or `sin a / (R - r + r sin a)` (bull
nose, corner `r`), so the smaller the lead, the flatter the cutter and the
wider the passes, until its heel digs into a hollow part. Take the least lead
that keeps `sin a / R` above the curvature of the hollowest place across and
along the feed, and some to spare.

**Tilt.** Tilt does the same across the feed. Use it to keep the tool clear
of a wall beside the pass, and to lay a barrel cutter on its flank: a barrel
touches with its flank arc only between the angles its profile covers
(for a flank radius `F`, widest at height `h` above the tip, contact at height
`z` needs a tilt whose cosine is `(h - z) / F`). At a smaller tilt it cuts
with its corner, which leaves the scallops of a small ball.

**Staying clear.** `avoid_tilt_deg` allows the tool to be turned from the
field's axis where the assembly would touch the part. It is turned by the
least angle that clears, to within 0.1 degree: rings 2 degrees apart are tried
in directions no more than 2 degrees apart, and in the first ring that clears,
and the one after it, each way out is followed down between the directions. That
holds wherever the way out is at least 2 degrees wide 2 degrees farther on; a
narrower slot between obstacles may be passed over for a larger turn. The
turn is spread over the contacts beside
it. Allow what the job needs: a collision that needs more is reported with
its place, not cut. A field that already leans the right way needs no turning
and gives a steadier motion.

On a setup whose `RotaryMachine` has a `crash_model` the machine's bodies count too:
the tool is set only where the spindle head, the tool, the table and what holds the
part are clear of each other by `clearance_mm` (a swarf cut's `holder_clearance_mm`), by
the rule the finished program is checked with. How
far the tool may lie over is then found from the tool's length and where the part
stands. Where no allowed axis is clear the operation says which two bodies would meet
and at which joint angles; a longer tool or holder, or the part placed elsewhere,
clears them. A swarf cut has its axis from the wall, so it is refused at once. The
moves between are left to the check of the finished program.

**Smoothing.** `max_deviation_deg` lets smoothing move the axis by that much
from where the field (and turning away) put it. On a known machine it is done
in the rotary joints, until their declared rates and accelerations hold at
the programmed feed; elsewhere, and where the operation gives it, until the axis
turns no faster than `max_turn_deg_mm` along the path. What a limit still exceeds within the
allowance is met by the feed when the program is lowered for the machine
(`steps_left_to_the_feed` in the report counts it). Near the direction where
the tool stands along the outer rotary axis that joint has to swing far for
a small change of the tool: a few degrees of allowance there save most of
the slowing down, and a field a few degrees off that direction avoids it.

### Choosing the passes

| `passes=` | Contact path |
| --- | --- |
| `ParallelPasses(angle_deg)` | rows, the surface's cuts by parallel planes; `across=` for planes of any direction. A face square to that direction is refused: no row runs over it |
| `GeodesicPasses(...)` | constant distance along the surface: inward from its edge, or outward from a seed point or curve |
| `MorphPasses(from_mm, to_mm)` | evenly from one guide curve on the surface to another |
| `FlowPasses(curves)` | the curves you give; `flow_curves(face, stepover_mm=...)` makes a CadQuery face's own parameter lines |

`stepover_mm` is measured along the surface. `scallop_height_mm` sets it from
the curvature of the gap the cutter leaves, the cutter's and the part's
together, so a barrel or a leading bull nose gets the wide passes it earns;
rows vary with the surface, the evenly spaced patterns take the least anywhere.
It is a planning rule, second order in the pass distance. What the surface
keeps is measured by comparing the stock with the part.

Round a corner of a pass the tool turns about the contact, which stays where it
is; where a pass turns straight back (the tip of a spur that constant-stepover
passes run into a corner) a leading tool turns half round it.

### What is proven, and what is left

- Every cutting, plunge and retract move is proven against the part for the
  whole assembly while the axis turns (8.4): the cutter stays within
  `path_error_mm` of the mesh, the neck, shank and holder `clearance_mm` off
  it. A move that is not proven is cut finer until it is.
- A pass is cut only if the tool can come to its ends and leave them
  straight along its axis.
- Between passes the tool backs off by `retract_mm` and goes straight over
  where that is proven clear of the part and of all stock that may remain.
  Otherwise it leaves the box holding both and turns outside it.
- `feed_mm_min` is the most the tip moves at, and the most the contact moves
  over the part at: where the axis swings about a tip that hardly moves, the
  feed is lowered in proportion.
- A place no allowed axis can cut refuses the operation, with the place and
  the reason. `unreachable="leave"` finishes the rest and reports how many
  places, how many millimetres of pass and the first one. An inside corner
  tighter than the cutter is such a place: the cutter goes from the last
  contact on one side to the first on the other.
- `rest_threshold_mm` cuts only where the stock may still stand more than
  that above the finished surface. The stock is known to its cells, and rest
  thinner than a cell's rise on a slope is not seen.

A drill, a chamfer mill, a dovetail and an indexable cutter have no round or
rim to set on a surface and are refused; a chamfer mill or V-bit cuts
[grooves](#engraving-and-v-grooves-depth_mm) instead. A cutter that does not cut at its
centre is refused where its centre would come down in stock.

### Along an edge: `MultiaxisContour`

`MultiaxisContour(..., curves=...)` leads the cutter along curves on
`surface`, the face being cut, with the same axes, proofs and refusals. The
normal is that face's. On a sharp edge to be broken there is none between the
two faces, so give it: `ContactCurve(points, normals)` with the direction
halfway between them. With `rest_threshold_mm` it cleans the inside corners a
larger cutter left.

A pass that runs along a sharp edge without normals of its own, in either operation,
keeps to one side of it: the side it began on, until the other is nearer by more than
the mesh's own error.

A half-round groove is cut whole in one pass by a ball of its own radius: the
curve down its bottom, `SurfaceAxis()`, and the normals given
(`ContactCurve(points, normals)`), for the ones a mesh gives are not exact enough
for a cutter that touches both walls. The mesh's facets stand in such a ball by up to
their error, and that is allowed for, measured square to the wall
([8.4](../multi-axis.md#84-the-global-check)); a ball too large for the groove by more
than that and a quarter of `path_error_mm` is refused with how deep it would cut. Give the
mesh a `surface_error_mm` of half of `path_error_mm` or less.

### Engraving and V grooves: `depth_mm`

```python
line = MultiaxisContour(
    "scale", v60, surface,         # a ToolAssembly whose cutter is ChamferMill(angle=60, tip_diameter=0.1, diameter=6)
    curves=[points_on_the_surface],
    axis=SurfaceAxis(),            # square to the surface all along
    depth_mm=0.3, width_error_mm=0.03,
    clearance_z_mm=60, part=rest_of_the_part, clearance_mm=1, retract_mm=2, **cutting,
)
```

With `depth_mm` the curves are cut into the surface as grooves, with a pointed
cutter (`ChamferMill`: a V-bit, an engraving or a chamfer mill, sharp or with a
small flat). Its lowest point runs `depth_mm` under the surface, measured square
to it. `axis` leans it as it leans any other tool; `SurfaceAxis()` stands it
square to the surface.

The groove meant is the one that cutter leaves in a flat face at that depth and
lean: `tip_diameter + 2 depth tan(angle / 2)` wide when it stands square. What is
proven of the one cut (the mathematics is [8.7](../multi-axis.md#87-multi-axis-contouring)):

- **Depth**: within `path_error_mm`, and the mesh's own `surface_error_mm`, all along,
  between the contacts too.
- **Width**: each edge within `width_error_mm` of where it is in the flat face, measured
  from the line the tool follows (within `path_error_mm` of the curve), and
  all of the surface between them gone. You have to give it: where a surface bends
  across the groove its edges come nearer (over a round) or farther (in a hollow),
  by about `x^2 tan(angle / 2) / 2R` at `x` from the middle, and only you know what
  the engraving can bear. A place that needs more is refused with the number it
  needs. It must be less than half the groove's width.
- **Nothing else**: the cutter goes through that opening of the surface and stays
  off the rest of the surface and `part`; neck, shank and holder keep `clearance_mm`.
  A groove may run out through the side of the part. Where that side leans under the
  surface farther than the cutter's point leans out, lead the curve out to the edge and
  square to it: the groove is cut where all of it goes out over the edge, and refused where
  it would come out through the side and leave some of the edge standing. It may not come
  out at the far side of a thin part, cut what stands under such a side, or run into a wall beside
  it. `part`'s facets too are counterclockwise seen from outside: that tells its sides
  from its far side.

At the ends of a curve, and on the outside of a corner in it, the groove has the
round of the cutter. A tool that leads or trails opens it to its full width a
little beside its point, so its ends are narrower by that much.

Refused by name: a cutter without a point; a groove deeper than the cone
reaches; a tool leaning so far that the side of its point lies on the surface or
one side of the groove would lean under it; a surface hollow along the curve as
tightly as the groove is deep; `stock_to_leave_mm`, `rest_threshold_mm`,
`link_within_mm` and normals of the curves' own, which say nothing of a groove.
With `avoid_tilt_deg` or smoothing the tool turns only as far as the edges stay
within `width_error_mm`. `unreachable="leave"` cuts the rest and reports what it
left, as ever.

The groove is cut in one pass; for a deep one give the operation more than once,
deeper each time. The report's `groove` has the width (least and greatest, as the
tool leans) and the most the depth and the edges are off. A finished part
(`SolidCheck`) that the stock is compared with needs the groove in it: against one
without, the groove is a gouge.

## Swarf milling: `Swarf`

Required: `walls`, `direction`, `wall_tolerance_mm`, `lead_radius_mm`,
`clearance_z_mm`, `gouge_tolerance_mm`, `holder_clearance_mm`, `approach_mm`,
and for guide walls `side`. A ruled wall is cut in one pass with the side of
the cutter, the tool's axis following the wall's rulings. The mathematics is
in [multi-axis.md](../multi-axis.md), 8.6.

```python
from camlib import DexelStockSpec, FloorEnd, GuideWall, Swarf
from camlib.motion import Line

wall = GuideWall(foot=(Line((0, 0, 0), (40, 0, 0)),),
                 head=(Line((0, -1.2, 16), (40, 1.2, 16)),))
op = Swarf("wall", tool, (wall,), side="right", direction="climb",
           wall_tolerance_mm=0.02, lead_radius_mm=3, clearance_z_mm=30,
           end=FloorEnd((0, 0, 0), clearance_mm=0.05), part=part_mesh,
           gouge_tolerance_mm=0.01, holder_clearance_mm=0.5, approach_mm=2,
           feed_mm_min=600, plunge_mm_min=300, spindle_rpm=8000,
           coolant="flood", tool_number=1, length_register=1)
```

**Walls.** `GuideWall(foot, head, pairing, error_mm)` runs between two guide
curves, the head toward the spindle. A guide is a sequence of
`camlib.motion` lines, arcs and helices, or of points whose chords are within
`error_mm` of the curve that is meant. `pairing="segments"` joins equal
shares of equal segments, `"length"` equal shares of the whole length.
`FaceWall(surface, ruled_tolerance_mm, up)` is a face of the part as a mesh
with its triangles facing out of the material: the rulings are found on it,
and a face further than `ruled_tolerance_mm` from the ruled surface that fits
it best is refused with that distance. It needs four corners, or two edges
when it closes on itself; `up` (default +Z) is about the way the tool stands.

Several walls are one pass when each begins at the ruling where the one
before it ends. Round an outside corner the cutter rolls about the corner's
ruling. At an inside corner it stops where it touches both walls; the corner
keeps the cutter's own radius, and the report lists it (`inside_corners`,
with the most that stands before the ruling). Walls that end where they
begin are cut all round, starting in the middle of a wall.

`side` is where the tool is, `"left"` or `"right"`, seen from the head and
looking along the guides. `direction` is `"climb"` (the material on the
tool's right) or `"conventional"`, for a clockwise spindle.

**Cutters.** Flat, bull-nose, ball, tapered (`ChamferMill` with a small
angle) and tapered-ball end mills cut with their straight flank. Drills,
barrel cutters and undercut cutters are refused.

**Placement.** Where the rulings of a wall twist, a straight flank cannot lie
on all of the wall. `fit="middle"` sets the cutter square to the middle of
the wall: nothing is left and the foot and head are cut into. `"balanced"`
moves it out by half of that. `"best"` (the default) also turns the axis on
every ruling so that the largest deviation is least. Each is taken over the
one before it only where it gains more than the deviation is measured to, so an
upright wall is cut with the tool upright, at every depth (#741).

The report's `deviation_mm` holds the least and the greatest distance of the
cut from the wall, negative into the part. It is a bound proven between the
samples, for the moves as planned, with the error of the guides or of the
face included (`wall_error_mm`, `ruled_error_mm`). Above `wall_tolerance_mm`
the operation is refused with the number. The deviation falls with the
cutter's diameter and with the square of the height cut in one pass; several
depths only help with flutes no longer than one of them, because longer ones
cut into the wall above. The certificate is for the planned moves: a post
that runs them through rotary joints adds its own axis tolerance.

**The cutter's end.** `end=FootEnd(below_mm=0)` holds the tip that far below
the wall's foot, measured up the tool's axis (negative: above it).
`end=FloorEnd(point_mm, normal, clearance_mm)` holds the cutter's lowest point
over a plane: the far edge of a tilted flat end is lower than its contact with
the wall. What the flank does not reach over the foot (a corner radius, a
ball, a raised end) is reported as `uncut_foot_mm`.

**Depths.** A wall higher than the flutes reach, or than `depth_mm`, is cut in
depths of one height, the topmost first. `allowance_mm` leaves stock on the
wall; deviations are then from the wall with it.

**Leads and links.** The cutter comes onto the wall and leaves it on an arc of
`lead_radius_mm` through `lead_angle_deg` (at most 90), tangent to the cut, so
it neither stops nor turns on the wall. On a closed wall the arc also follows
the wall, and over a floor it stays level with the floor. A lead that cuts deeper than the tolerance is refused.

In a `Setup` with `rotary=` a pass is parted where a rotary joint runs out,
as on a table of one turn that goes all the way round a part. The tool leaves the
wall there, by the same arc or straight off where the arc would cut into a wall
that twists, the joint turns back, and the cut goes on at the same place
(`rewinds` in the report). The certificate is for the parted cut.

 Down to the
lead and back up the tool moves along its own axis: down at feed inside the
stock's box, and up at feed until the stock is shown clear of it
([Common parameters](common.md#common-parameters)). It travels over the stock at
`approach_mm` or more from the box, turning its axis there, and starts and ends
upright at or above `clearance_z_mm`.
`feed_mm_min` is the speed of the faster end of the flutes: where the axis
turns the tip's feed is lower.

**Proof.** Every move is proven against `part` (a `SurfaceMesh`; without it,
against the walls alone). The cutting part may come `gouge_tolerance_mm` into
it; on the wall itself, and nowhere else, the certified deviation is added.
The neck, shank and holder keep `holder_clearance_mm`. A move that comes
deeper refuses the operation, naming the place. A move whose proof runs out
of work is counted (`unproven_moves`, `first_unproven`) and left to the run's
own checks.

**In the run's checks.** The checks of the finished part (`Job(part=...)`,
`SolidCheck`, a surface `MaterialCheck`) allow the same: the moves and the stock
may go into the wall's own faces by the certified deviation beyond the check's
`gouge_tolerance_mm`, never by more than `wall_tolerance_mm`; a cut as deep
anywhere else is a gouge. It holds for the moves as planned, for the posted
program read back, and for the setups after it on a shared stock. The part's
report lists it in `deviations`: `operation`, `certified_mm`,
`wall_tolerance_mm`, how many `moves` needed it, and `earlier` for an operation
of a setup before. `allowance_mm` is taken off first: a wall left with more stock
than it is cut into is allowed nothing. Export does not ask for these moves to be
accepted, and `PostedProgram.material["deviations"]` names them.

A wall whose tool stands upright runs like any three-axis operation. Any
other needs tri-dexel stock (`DexelStockSpec`) and a machine with the rotary
joints. Avoid areas and containment do not apply to a tilted tool and are
refused, whether they are the operation's or the setup's: put what to keep off
into `part`.
