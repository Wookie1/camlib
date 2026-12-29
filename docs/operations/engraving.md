# Engraving

[All operations](../operations.md) · lines, letters and patterns cut into a flat face. To engrave a curved
face square to it, use
[`MultiaxisContour` with `depth_mm`](five-axis.md#engraving-and-v-grooves-depth_mm).

| Operation | Use it for |
| --- | --- |
| [`VCarve`](#v-carve-vcarve) | letters and logos with sharp corners, carved with a V bit |
| [`Trace`](#trace--engrave-trace) | the tool centre on a line, or the cutter beside an open one |
| [`mondrian_trace`, `mondrian_mark`](#perfect-mondrian-partition-panel-mondrian_trace-mondrian_mark) | a decorative panel |

## V-carve: `VCarve`

Required: `region` (letters or a logo as a `PlanarRegion`), `top_z_mm`,
`clearance_z_mm`, and a V bit (`ChamferMill`). For each point of the outline
the bit goes to the largest disk inside the region that touches it, as deep as
its cone must be to be that wide at `top_z_mm`, so the walls are sharp: convex
corners run out to the surface, concave corners are swept around. Every
interior point lies in one of those disks, so the region is cleared; between
outline samples (`sample_mm`, 0.05) the carve is checked against the outline
and refined where it would cross it. Samples that lie on one straight line
in space (along a straight wall, a channel of even width, a corner's
bisector) are joined into one move, each sample left out within the planning
tolerance of it and its cone still fitting the region there (#37: an
L-shaped letter went from 1,986 moves to 639, a rectangle's border from
2,007 to 22; the report counts `joined_samples`). Parts narrower than a flat-tipped bit's
tip are left (reported). `max_depth_mm` limits the depth; a region too wide
for it is refused, since its middle needs a flat clearing tool.

Flat-bottom V-carving (#37) is that clearing tool and the carve together,
for large letters and logos. `flat_bottom=True` (with `max_depth_mm`) carves
a wide region's border at the depth limit, the bit's centre the cone's
radius there inside the outline so that the cone is on the outline at the
top surface; corners and narrow parts are carved as deep as they are wide,
as before. `camlib.v_carve_flat_bottom(id, v_bit, flat_tool, region,
top_z_mm, clearance_z_mm, max_depth_mm=, stepdown_mm=, stepover_mm=, ...)`
returns the two operations to add to a setup: a `Pocket` with the flat tool
that clears the middle to `top_z_mm - max_depth_mm`, its walls left the
cone's radius inside the outline (where the cone meets the floor), and the
`VCarve`. Settings for one of them go in `pocket=` and `carve=` (tool and
length numbers); the rest go to both. The report gives `flat_offset_mm`
(that radius) and `flat_border_mm` (the carve's length at the limit). The
end mill leaves the floor's inside corners at its own radius, which the
material check reports; a smaller end mill leaves less. Measured on a
30 x 20 mm rectangle with a 90 degree bit, 2 mm deep: the cone is within
0.002 mm of the outline at every point of the carve, and the stock
afterwards is as deep as each point is far from the outline, 2 mm at most,
to the stock model's 0.1 mm cells.

## Trace / engrave: `Trace`

Required: `paths`, `top_z_mm`, `depth_z_mm`, `stepdown_mm`, `clearance_z_mm`.
The tool center follows each path with no radius offset (text and logo
engraving with a chamfer tool, edge breaks, slots along a path), or runs
beside it with [`side_offset`](#cutter-on-one-side-of-an-open-path-side_offset). Depth passes
run from `top_z_mm` (at most the stock top) to the tool tip at `depth_z_mm`.

```python
from camlib import Trace, TracePath, TraceLine, TraceArc

path = TracePath((4, 4), (TraceLine((14, 4)), TraceArc((14, 7), 180)))
op = Trace("engrave", tool, (path,), top_z_mm=6, depth_z_mm=5.5,
           stepdown_mm=0.5, clearance_z_mm=8, feed_mm_min=400, plunge_mm_min=100,
           spindle_rpm=18000, coolant="off", tool_number=3, length_register=3)
```

A `TraceArc(center, sweep_deg)` is given by its center and sweep in degrees
(positive is counter-clockwise), so its end point and radius are always consistent. A path
is closed when its last segment ends on its start. Arcs stay native G2/G3
where the controller and precision allow. Nothing protects the part except the
configured checks, since the path is the programmer's. Supports
`retract_z_mm`/`feed_z_mm`.

### Ramp down around closed paths: `entry=RampEntry(angle_deg)`

By default every depth pass plunges straight down at the path's start, which
leaves a mark there at each level and takes a retract and a rapid between
passes. With `entry=RampEntry(angle_deg)` each closed path is cut in one
continuous descent around itself instead, from `top_z_mm` to `depth_z_mm`: no
lap steeper than the angle and none deeper than `stepdown_mm`, at the entry's
feed (default `plunge_mm_min`), then one flat lap at the depth that cuts the
sloped floor away. This is the ramp `Contour` uses on its loops (FreeCAD
CAM's helix ramp on a closed path: whole laps, bound by the angle and by a
pitch per turn). The angle has no default: declare what the tool and material
take.

More than the flutes' length below the stock's top (a deep groove in levels, or
an engraving on a floor cleared before it), every move is checked as under
[Deeper than the flutes](common.md#deeper-than-the-flutes), and a ramp is cut flat round
the path at every level.

Every path must be closed. An open path is refused by name (it has no lap to
descend around): trace open paths in their own `Trace` without the entry. A
helical or stock-edge entry is refused, as is a ramp together with limits that
block part of a path.

### Cutter on one side of an open path: `side_offset`

`side_offset=TraceSideOffset(side, radial_allowance_mm=0)` keeps a flat end
mill beside each path instead of on it: the tool centre runs at the cutter
radius plus the allowance to the `"left"` or `"right"` of the direction of
travel. This is a contour along an open chain of edges (an open edge, a step),
which `Contour` cannot take because it needs a closed region. It is the
sideways compensation of commercial CAM: Autodesk Fusion's Trace offsets "to
the left and right of the selected contours" as its 2D Contour does ("Trace
milling strategy" and "Side Compensation with Trace reference" in the Fusion
help), and FreeCAD CAM's Profile cuts beside open edges, stopping at their
ends.

```python
from camlib import Trace, TracePath, TraceLine, TraceArc, TraceSideOffset

edge = TracePath((6, 10), (TraceLine((20, 10)), TraceLine((20, 18)), TraceArc((24, 18), -90)))
op = Trace("step", tool, (edge,), top_z_mm=10, depth_z_mm=8.5,
           stepdown_mm=0.5, clearance_z_mm=12, feed_mm_min=400, plunge_mm_min=100,
           spindle_rpm=12000, coolant="off", tool_number=1, length_register=1,
           side_offset=TraceSideOffset("left", radial_allowance_mm=0.2))
```

- The offset path is exact: lines move parallel, arcs keep their centre, a
  joint that turns away from the cutter is rounded by an arc about it (the
  cutter rolls around the corner, staying in contact), and a joint that turns
  towards the cutter is trimmed where the neighbouring offsets meet. Arcs stay
  arcs.
- The path starts and ends on the normals through the path's two ends: the
  cutter does not wrap around them. Extend the path if the cut should run past
  an end.
- With a clockwise spindle (M3), `"left"` is climb milling and `"right"`
  conventional, as with G41 and G42.
- Refused, with the path and segment named, rather than cut differently: an
  arc curving towards the cutter that is not larger than the offset; a segment
  the cutter cannot reach at this offset (a notch or corner tighter than the
  cutter) by more than 16 times `tolerance_mm`; a path that folds back on itself or passes closer to itself than
  the offset; a closed path (use `Contour`); a cutter that is not a flat end
  mill; a negative allowance. Use a smaller tool or allowance, or split the
  path.
- The run's report gives `side` and `side_offset_mm` (radius plus allowance).
  Without `side_offset` the operation and its serialisation are unchanged.
- Controller wear compensation (G41/G42) is not available on Trace; `Contour`
  has it for closed profiles.

## Perfect Mondrian partition panel: `mondrian_trace`, `mondrian_mark`

A pattern, not a machining strategy: a square panel divided into 42
rectangles that all have the same area, no two of them the same shape. The
lines are engraved with [`Trace`](#trace--engrave-trace) (`mondrian_trace`) or
marked on sheet with [`ThermalMark`](marking.md#plasma-and-laser-marking-thermalmark)
(`mondrian_mark`).

**Source and proof.** A Mondrian partition cuts a square into rectangles with
whole-number sides, no two congruent. It is *perfect* when the rectangles also
have equal area. The partition used here is the one written out and proven in
<https://github.com/skyho0526/perfect-mondrian-partition> (Apache-2.0,
`PerfectMondrian/Final.lean`, `exampleRects`, commit
`17e4caa35884f07043b6e4f767c47334f754e091`): a machine-checked proof that the square of
side 1,366,041,600 is cut into 42 such rectangles, each of area
44,430,229,831,680,000. camlib copies that table of whole numbers
(`camlib.mondrian.RECTANGLES`; notice in
[THIRD_PARTY_NOTICES.md](../../THIRD_PARTY_NOTICES.md)) and its tests check it
again in exact integers: 42 rectangles inside the square, equal areas that add
up to the square's, no overlap, the square covered, all shapes different.

**What it does not give.** The source proves that this one partition exists.
It is not a cutting optimisation and says nothing about path length, cycle
time, finish, tool load or material use. camlib claims no machining benefit
from it. The toolpaths are ordinary `Trace` and `ThermalMark` runs with their
usual checks.

```python
import camlib

# Engrave a 200 mm panel 0.3 mm deep with a V bit, lower-left corner at (10, 10).
op = camlib.mondrian_trace("panel", vbit, (10, 10), 200, top_z_mm=6, depth_z_mm=5.7,
                           stepdown_mm=0.5, clearance_z_mm=10, feed_mm_min=600, plunge_mm_min=150,
                           spindle_rpm=18000, coolant="off", tool_number=3, length_register=3)

# Mark the same panel on a plate before it is cut out.
mark = camlib.mondrian_mark("panel", torch, parts, (10, 10), 200, feed_mm_min=4000,
                            mark_height_mm=2.5, power_percent=100, mark_width_mm=0.8,
                            tool_number=1, length_register=1)
```

| Function | Returns |
| --- | --- |
| `perfect_mondrian_rectangles(origin_mm, side_mm)` | The 42 rectangles as `(x0, y0, x1, y1)` in mm, in the source's order |
| `perfect_mondrian_paths(origin_mm, side_mm, border=True)` | The lines as `TracePath`s |
| `mondrian_trace(id, tool, origin_mm, side_mm, top_z_mm, depth_z_mm, stepdown_mm, clearance_z_mm, border=True, ...)` | A `Trace` over those paths |
| `mondrian_mark(id, tool, parts, origin_mm, side_mm, feed_mm_min, mark_height_mm, border=True, ...)` | A `ThermalMark` over those paths |

| Parameter | Meaning |
| --- | --- |
| `origin_mm` | The square's lower-left corner (x, y) in the setup's frame |
| `side_mm` | The square's side. The pattern only scales: at 100 mm the narrowest rectangle is 2.49 mm wide and the widest is 95.5 mm long |
| `border` | `True` (default) also traces the square's outline. `False` traces the 41 inner lines only, for a panel whose edge is cut or already there |
| everything else | Passed to `Trace` or `ThermalMark` unchanged. Feeds, speeds, heights, power, mark width and tool numbers have no default here either |

- **Each line once.** Edges shared by neighbouring rectangles, and edges that
  continue each other in a straight line, are merged into whole straight
  lines in exact integer arithmetic before anything is scaled. No stretch is
  traced twice and no straight line is cut in pieces. In all there are 22.53
  sides of line: the outline (4 sides) and 41 inner lines (18.53 sides).
- **Exact joints.** Each coordinate is one of the source's whole numbers
  scaled by one division, so the same line has the same coordinate wherever it
  is used, and lines meet exactly.
- **Order.** The outline comes first as one closed path, counter-clockwise
  from `origin_mm`. The inner lines follow as one open path each, starting
  from `origin_mm` and always taking the line with the nearest end next. The
  order is the same on every run and keeps travel short (2.95 sides of rapid
  travel between the inner lines); it is not claimed to be the shortest.
- **Engraving.** The tool centre runs on the lines, so the groove's width is
  the tool's. Choose the tool and depth for the narrowest rectangle at your
  size. The inner lines are open paths, so `entry=RampEntry(...)` is refused
  as for any open path.
- **Marking.** `ThermalMark` proves every mark's width inside one part, and
  the inner lines run out to the square's sides. Keep the square inside the
  part by at least half the mark width plus `edge_clearance_mm`, with or
  without the border; a square on the part's own outline is refused. Cut the
  part out afterwards with `ThermalCut`.
- **Refused** with a `ValueError` naming the argument and its value: an
  `origin_mm` that is not two finite numbers, a `side_mm` that is not a finite
  number above 0 or is too small for the lines to stay apart at that origin,
  a `border` that is not `True` or `False`.
- A relief panel (each rectangle pocketed to its own depth) is not provided:
  a cutter confined to each rectangle leaves material standing in every
  corner, so it needs more than one `Pocket` per rectangle to be right.
