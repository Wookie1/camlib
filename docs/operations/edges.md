# Chamfers and deburring

[All operations](../operations.md) · breaking edges.

| Operation | Use it for |
| --- | --- |
| [`Chamfer`](#chamfer-chamfer) | the top edges of a planar region, to a stated width |
| [`Deburr`](#deburr-deburr) | every edge of a finished part mesh that faces up, flat, sloped or upright |

## Chamfer: `Chamfer`

Required: `region`, `top_z_mm`, `width_mm`, `clearance_z_mm`. Chamfers the
top edges of a region with a chamfer mill (`ChamferMill`). The depth comes from
the tool's angle and tip. `boundaries` selects outer edges, holes or both.
`cutting_sense` is `"climb"` (default) or `"conventional"`; `reverse` overrides
it. Wider chamfers are cut in steps of `width_step_mm` (default: one pass).
`tip_clearance_mm` (0.5) cuts the chamfer's lower edge that far out along the
cone from the tool's tip (radially), so the flank cuts, not the point. `lead_in_mm`/`lead_out_mm` add tangent
leads. A tool that does not cut at its center needs its entry proven cleared
in the stock first.

The tip must be within the flutes' reach of the stock top. In a run, planned
against the stock the earlier operations left, a chamfer on an edge of a lower
floor already cleared (deeper below the original stock top than the flutes
reach, though the cutter meets only the stock at that floor) is instead checked
move by move, as `Parallel` and `Waterline` are (#161): the parts above the
flutes (neck, shank, holder) must stay above the committed stock within their
reach, or the move is refused naming the part, the stock's top and the tip.

Before a streamed chamfer starts, the planner checks the cone along the
entire loop and its leads against remaining stock above `top_z_mm`. A wall
or boss can meet the wide end of the cone even when the tip clears the edge.
If the stock proves contact, the refusal names the loop, location and depth.
If the stock bounds allow contact but cannot establish its depth, the refusal
names the location and possible depth. Clear the obstruction or use a smaller
cone. Finer stock bounds can resolve an uncertain result.
Standalone planning with only a `StockSpec` cannot check a previously cut
wall or boss. Use a streamed setup to check the remaining stock.

Before any chamfer starts (standalone or streamed), the planner also checks
every loop's `contour`, `lead-in` and `lead-out` with two beveled-target
clearance checks, and refusals identify the operation, loop index, component
and outer/hole boundary, motion phase, failing check and verification status:

- **Axis-tube clearance check**: tests a cylinder of the planned axis offset
  (`tip_diameter_mm / 2 + tip_clearance_mm`) against that loop's own boundary.
  A `Violation` means the tool axis comes closer to this loop's own edge than
  planned — for example, a straight tangent `lead_in_mm` or `lead_out_mm` on a
  circular hole moving outward toward the wall — rather than a collision with a
  neighboring feature.
- **Neighboring-part clearance check**: tests the real tool assembly (cutter,
  neck, shank and holder) against every other component in the region, naming
  the neighboring component and offending tool part when refused.

When verification proves a `Violation` with a localized witness, the refusal
includes the witness tip position and lower bound on the margin. An `Uncertain`
refusal reports only that clearance was not proven along the move's search span
and does not imply a proven collision; reduce leads or `tip_clearance_mm`, use
a smaller chamfer mill, or tighten `boundary_tolerance_mm` / `tolerance_mm`.

**Inside corners (#35).** The tool axis runs on the boundary's offset. Round
a convex corner of the part that is an arc, and the chamfer is whole. Inside a
corner of the part the axis turns on the spot and the cone cannot follow the
walls in, so the chamfer's top edge there is rounder than the walls' edges
meeting. The report lists every such corner in `inside_corners`: the `loop`,
`at_mm` (where the axis turns), `angle_deg` (the angle of the corner) and
`unreached_mm`, and gives the greatest as `max_unreached_corner_mm` (0 for a
part without inside corners).
- `unreached_mm` is how far the edge the straight walls get lies beyond the
  cone in the corner: the farthest point of that edge from the axis' corner,
  less the cone's radius at the chamfer's top. It is computed exactly from
  the boundary's lines and arcs, not from the stock.
- For two straight walls meeting at `angle_deg` it is the axis offset
  (`applied_axis_offset_mm`) times (1 / sin(angle / 2) − 1): 0.31 mm in a
  square corner with a 0.5 mm tip flat and the default 0.5 mm tip clearance.
  A smaller `tip_clearance_mm` or a sharper tip brings the axis nearer the
  wall and the amount down in proportion.
- An inside corner filleted with a radius the axis offset fits inside is not a
  corner of the path and leaves nothing; a smaller fillet leaves its share
  ((offset − radius) times the same factor for straight walls).

`feed_z_mm` (the height where the rapid descent ends and the plunge feed
begins; default the clearance height) matters most on a short operation like
a chamfer. On the benchmark's annulus (`chamfer` against
`chamfer-feed-height`, 0.5 mm above the stock): the chamfer's cycle goes
from 11.197 to 10.217 s with the same material removed.

## Deburr: `Deburr`

Required: `surface` (the finished part as a `SurfaceMesh`), `levels`, the
break size, `clearance_z_mm`, and a chamfer mill (`ChamferMill`), ball-end
mill (`BallEndMill`) or bull-nose mill (`BullEndMill`; vertical edges alone
also a flat end mill, `EndMill`). Breaks the horizontal
edges of a finished part (every boundary of every upward-facing planar face)
and, given the part's convex `edges`, sloped edges with a ball-end mill,
accounting for every convex edge.
`camlib.cadquery.deburr_levels(solid)` makes the levels (the faces at each
height, exported exactly):

```python
from camlib import Deburr
from camlib.cadquery import deburr_levels, export_surface_mesh

op = Deburr("deburr", c90, export_surface_mesh(part), deburr_levels(part), 0.5, 30,
            feed_mm_min=600, plunge_mm_min=200, spindle_rpm=10000,
            tool_number=2, length_register=2, coolant="flood")
```

- The tool axis runs on the outward offset of each face boundary, so the
  break is the tool's own profile seen across the edge, whatever the edge's
  curvature. A face point s inside the boundary is at least the offset plus
  s from the path (exactly that on a convex stretch).
- **Chamfer mill:** the cone breaks the edge `width_mm` wide on the face and
  the chamfer depth down a vertical wall (`wall_depth_mm` in the report:
  equal for 90 degrees). The axis is `tip_clearance_mm` (0.5) beyond the
  tip's flat, which keeps the point out of the cut.
- **Ball-end or bull-nose mill:** the break is a concave arc of the tool's
  corner radius rc (`break_profile` "arc"). Across the edge, the corner's
  circle has its centre c outward of the wall and c above the face, on the
  edge's outward bisector. The tool tip is then rc - c below the face and
  the axis r - rc + c outward of the boundary (r the tool radius). Because
  c >= 0, only the corner arc reaches the part: the flat bottom stays
  outside the wall and the body above the corner stays above the face. Give
  the size in one of two ways:
  - `width_mm` L, the leg: equal legs L on the face and down a vertical
    wall, c = (sqrt(2 rc^2 - L^2) - L) / 2. L is at most rc.
  - `break_radius_mm` rho (with `width_mm=None`): the largest break that
    stays inside a fillet of radius rho. The corner circle touches the
    fillet's circle, c = rc / sqrt(2) - rho (1 - 1 / sqrt(2)), and rho is at
    most rc (1 + sqrt(2)). The legs are then L = sqrt(rc^2 - c^2) - c, less
    than rho.

  The report gives the legs (`face_width_mm`, `wall_depth_mm`), the axis
  offset (`axis_offset_mm`) and `fillet_radius_mm`: the smallest fillet
  radius whose fillet contains the break. Checking the stock against the
  part filleted with that radius shows no gouge. The break's lower edge
  must be at least `tip_clearance_mm` out from the end of the tool's flat
  (c >= `tip_clearance_mm`, the ball's centre line for a ball), so the
  point does not cut. A larger break is refused.
- **Drafted walls** (chamfer mill): a planar wall hanging off the boundary
  at draft beta below alpha, the cone's half angle, is found in the part
  mesh. Each of its points is depth tan(beta) out from the boundary. The
  cone ends the break on it at depth h = width / (tan alpha - tan beta),
  the slant leg h / cos beta. The level's axis moves out by h tan(beta) for
  the steepest such wall, so the break's lower edge there keeps the tip
  clearance and the width on the face stays exact (`level_details`:
  `axis_offset_mm`, `tip_z_mm`, `max_wall_draft_deg`). The proof excludes
  such a wall only down to that depth. The cone reaches a point at depth d
  only if d (tan alpha - tan beta) < width (plus the proof's margins), so
  nothing deeper is cut. A wall drafted too steeply for the cone, at or near
  its half angle or beyond its radius, stays an obstacle, and the stretch is
  reported with that reason. With a ball-end or bull-nose mill, drafted
  walls stay obstacles and are reported (use a chamfer mill).
- **Fillets:** `deburr_levels` lists the boundary edges where a face meets
  a fillet tangentially (`DeburrLevel.broken_edges`, from OpenCascade's
  `BRepOffset_Analyse`). There is no sharp edge there, so the stretch is
  reported as already broken (`already_broken_length_mm`), not unreachable.
- Nothing else is touched, by an exact proof for the whole tool (cone or
  corner arc, neck, shank and holder) against the part above the face,
  below the break and anything in the break's height band that is not the
  face, a vertical wall under its boundary or (to the depth above) a drafted
  wall hanging off it. The arc's contact is a
  concave maximisation like the cone's. It is bounded without a slope
  bound, because a full quarter arc is vertical at its rim, and tested
  against dense sampling. The proof allows for the mesh's `surface_error_mm`,
  and for what is over the flutes, which must not touch stock at all, two stock
  cell diagonals more.
- A stretch that cannot be proven is not cut. The tool retracts and
  re-enters where cutting can be proven again (entries and exits are proven
  too). Each stretch is reported in `skipped`: concave stretches, where a
  wall rises from the face, in `concave_length_mm` (nothing to break); convex
  edges the tool cannot reach in `unreachable_length_mm`.
- The stock must already be machined to the part. A non-center-cutting
  tool enters only where the stock is proven clear under its tip.
- **Every convex edge** (`edges`, from `camlib.cadquery.deburr_edges`, which
  lists each convex edge as horizontal, vertical or sloped with its faces'
  normals; convexity from OpenCascade's `BRepOffset_Analyse`): the report's
  `edges` accounts for each one as `cut`, `partly cut` or `skipped`, with
  the reasons for what was not cut. A horizontal edge on a level's boundary
  takes the level's result.
- **Sloped edges** (and horizontal edges under a face that is not level),
  straight or curved (#752), are broken with a ball-end mill. The ball's centre
  runs on the edge moved s out along the outward bisector b of the faces'
  normals (cos g = b . n), which leaves a cylindrical cove with equal legs
  L = sqrt(R^2 - s^2 cos^2 g) - s sin g along both faces, whatever the
  slope. `width_mm` gives L; `break_radius_mm` rho gives s = R + rho -
  rho / cos g, the cove touching a rho fillet. For a 90 degree edge these
  are the horizontal formulas. The proof is against the part with the two
  faces' strips along the edge replaced by the cove itself (radius R plus
  the proof's margins), so the whole assembly may touch nothing else. That
  matters for the shank on a steep edge. At a corner of the part the break runs
  out through the next face, so edges that meet there are broken up to it. At an
  end where a wall rises, the last of the path stays unproven and is reported.
  A curved edge, or one beside a curved face, is broken the same way section by
  section, by both faces' normals at each of its points and where the faces lie
  beside it there, up to `reach_mm` away (`deburr_edges` lists them, close enough
  that nothing turns by a tenth of a radian between two): a leg ends on the bent
  face, and the fillet is the
  one between the two bent faces, kept to within 0.01 mm for the chords between
  sections. Edges that run smoothly into one another (a
  slot's straight sides and its round ends) are broken in one pass, whatever
  their order in the list. Where the ball does not fit the edge's curve, that
  stretch is left and reported.
- **Vertical edges** are broken with the side of a flat, ball-end or bull-nose
  mill (#750): one straight pass past the corner, square to the bisector of its two
  faces, which leaves a flat with equal legs. `width_mm` L gives the legs;
  `break_radius_mm` rho the largest flat inside that fillet, h = rho / cos g -
  rho deep. The tool comes down beside the corner and goes up beyond it, clear
  of both faces. An edge taller than the flutes is cut in passes from the top
  where what is over the flutes is slimmer than the cutter by the proof's
  margins, else as far down as the flutes reach. The cutter's side starts above
  its round end: over a floor, or at the bottom of the stock, the last
  `corner_radius` (a ball's radius) of the edge is left. Such an edge is
  reported `partly cut`, with the length and the reason. A flat end mill
  (`EndMill`) has no round end: its side breaks the edge down to the floor, to
  within the proof's margin (the surface's error and 16 `tolerance_mm`). It
  breaks nothing else, so its operation lists vertical edges alone and no
  levels. The proof is the one
  above, with only the corner the flat takes off removed from the part; what
  ends the edge at its top (a chamfer, a round) is passed at the same depth.
- Skipped with a reason: edges with a face facing down (break them in a setup
  that turns the part so that they face up, see
  [multi-axis-guide.md](../multi-axis-guide.md)), and edges off the levels with a
  chamfer mill, or, but for vertical ones, a bull-nose mill.
