# Work round a rotary axis

[All operations](../operations.md) · four-axis work: the part turns while the tool cuts. A whole job is in
the [multi-axis guide](../multi-axis-guide.md#5-round-one-axis-rotary-and-wrapped).
On a lathe with a C axis the same operations run at `Round`
([mill-turn](../mill-turn.md#where-an-operation-runs)).

| Operation | Use it for |
| --- | --- |
| [`Wrap`](#wrapped-work-wrap) | a flat drawing (pocket, contour, trace, chamfer, V-carve) on a cylinder |
| [`RotaryRoughing`](#rotary-roughing-rotaryroughing) | clearing a mesh round its axis |
| [`RotaryFinishing`](#rotary-finishing-rotaryfinishing) | finishing it, in rings, a helix or passes along the axis |

## Round a rotary axis: `Wrap`, `RotaryRoughing`, `RotaryFinishing`

The part turns about a line of it while the tool, along the line's radius,
cuts (#4). The mathematics, with every proof, is
[section 7 of the multi-axis plan](../multi-axis.md#7-continuous-4-axis-4).

```python
# The axis along the part's X at z = 0; angles from +Z. Given in the setup's coordinates: RotaryAxis(...).in_setup(frame)
# takes one given in the part's, `frame` being the setup's.
axis = camlib.RotaryAxis(point_mm=(0, 0, 0), direction=(1, 0, 0), zero=(0, 0, 1))
```

The axis must be square to the setup's tool axis (one rotary joint keeps the
tool square to it). Seen from outside with `direction` to the right, angles
grow upward: a drawing with x along the axis and y round it reads on the part
as drawn, and a cutter climbs where it climbs on a flat. Every operation
starts with the tool along the setup's +Z, at or above its clearance, and ends
so, over the axis. One that starts higher goes along the axis to the work first,
past whatever holds the part, and comes down there. Rapids run at the clearance and approach along the radius;
a retract is straight out along the tool.

A straight move of the drawing is a straight move of the machine's linear axes
and its rotary joint. It is planned as a chain of moves with a straight tip
line and a turning tool axis, cut so finely that the tip is within a quarter of
`tolerance_mm` of it, at equal steps of the joints. A post for a machine with
one rotary joint writes it as **one block**, however far round it goes: the
lowering finds the chain again (`rotary::straight_runs` in Rust), and writes
the block only where it holds the whole chain within the post's own tolerance,
piece by piece. Its feed is along the path over the part, not from end to end:
a whole turn ends where it began and still takes its time. In tool centre
point mode, and with two rotary joints, the pieces stay.

In a job whose setups share one stock, a setup turned round the part reads that
stock where the part has it, whichever way the setup lies.

Avoid areas and containments of the setup are regions of its XY plane and say
nothing of a tool that turns: they are refused on these operations. Limits
drawn in a wrapped operation's own plane belong to that operation.

### Wrapped work: `Wrap`

```python
slot = camlib.Pocket("slot", tool, region, top_z_mm=0, floor_z_mm=-3, stepdown_mm=1.5, stepover_mm=2,
                     clearance_z_mm=5, **cutting)
op = camlib.Wrap(slot, axis, radius_mm=20)
```

`work` is a `Pocket`, `AdaptivePocket`, `Contour`, `Trace`, `Chamfer` or
`VCarve` drawn in the unwrapped plane: x along the axis from its point, y round
it as arc length at `radius_mm`, z outward from that radius (0.2 mm deep is
z -0.2). It is planned by its own planner. y may cross any angle and run past a
whole turn; there is no seam, on an axis with an end neither (below).

- `stock_radius_mm`: the stock's greatest distance from the axis (default
  `radius_mm`). On `DexelStockSpec` stock the plan starts from what the run
  has left, its depths measured from the highest of it over the work;
  otherwise from a full bar of it. Where that may stand above a pocket's top
  (the flat of a square bar, a cell's own size), the depths start from there,
  and the report gives it as `work_top_mm`. `stock_x_mm`: the stock's ends
  along the axis, where the work meets them (needed by a stock-edge entry).
- **Outlines are never overcut.** A cutter over the axis reaches further round
  than its radius (3 mm of radius reach 3.0114 mm on a 40 mm bar), so y is
  planned at the smaller radius the report gives as `planning_radius_mm`. Walls
  along and round the part are exact; slanted ones keep at most
  `oblique_wall_stock_mm`. A pointed cutter's cone needs no such correction and
  the drawing is used as it is: it reaches less far round than along, so a
  groove along the part is narrower than drawn, by `oblique_wall_stock_mm` at
  the cutter's full width (0.188 mm for 3 mm of radius at 90 degrees on a 40 mm
  bar) and by next to nothing at an engraving's.
- **Walls.** A cutter over the axis leaves walls parallel to itself, not along
  radii. `ParallelWalls(held_at="surface")` (the default) holds the outline at
  `radius_mm`, `held_at="floor"` at the floor; the report's
  `wall_deviation_mm` is how far the other end of the wall is off the radial
  plane, positive into the material: a 6 mm cutter 3 mm deep on a 40 mm bar
  gives 0.4561 mm. With `tolerance_mm` a larger one is refused.
  `RadialWalls(lead_mm, tolerance_mm)` cuts the floor held clear of the walls
  and then finishes them in one pass at full depth with the cutter beside the
  axis, its side on each wall's own radius (a flat end mill; `Pocket`,
  `AdaptivePocket` and `Contour`). Walls higher than the flutes are finished
  in equal levels no deeper than the work's `stepdown_mm` (#739). Walls along and round the part are then
  exact. A slanted wall twists, and the pass is off it by up to
  `wall_deviation_mm`, half too much and half too little; so is one along an
  inside arc hardly wider than the cutter, which stands a little off it. Beyond
  the tolerance either is refused with the number. In an inside corner the pass
  comes to touch both walls and leaves the cutter's own radius
  (`wall_corner_stock_mm`, from the corner to the cutter). A short wall between
  two corners, which the cutter has no room to run beside upright, is cut while
  it turns from the one corner to the other, and once more a little higher where
  that does not reach it all the way. Material that still stays on a wall between
  its corners, or where a curve drawn as lines bends, more than
  `wall_deviation_mm` and `path_error_mm`, is told as that: `wall_stock` is the
  most there is and where (`stock_mm`, `x_mm`, `turn_rad`, `radius_mm`), never
  less than what stands. Above the walls' tolerance `diagnostics` says it in
  words too. A smaller cutter takes it.
- **Floors.** Every place the cutter's centre passes over is at the drawn
  depth. A flat end leaves a flat beside walls that run along the axis.
- **`Wrap.target(x_mm, error_mm=0.02, after=())`** is the solid the work leaves
  of a round bar between two ends, as a closed mesh with its stated error:
  check the stock against it with `DexelStockState.compare_solid`. It is in the
  setup's coordinates, the stock in the part's. `after=(slot, ...)` names the
  wrapped works done before, for one target of them all: the pocket whose edge
  is chamfered, say.
  - **The stated error is proven, not measured**: every point farther than
    `error_mm` from the mesh is on its right side, whatever the work, walls and
    floors alike. The mesh is shown, facet by facet and over the whole of each,
    to stay out of the cutter at every place it goes and to miss nothing it
    leaves; a facet that is not shown is made finer. Why that is a bound is
    [section 7.7 of the multi-axis plan](../multi-axis.md#77-the-target-and-its-error).
  - Where the cutter goes comes from the drawing for a pocket and for a trace
    on its lines. A contour (its kerf, leads and tabs), a chamfer, a V-carve, a
    trace beside its paths and radial walls go to places the drawing does not
    give. Those come from the plan, which is first held to the drawing: one
    that cuts into what the drawing keeps, or stays off an edge the cutter fits
    against, by more than its tolerances is refused with the place and the
    amount.
  - Refused: a fin or a notch so sharp that no mesh within the error can be
    proven to have it, once the budget of cells is spent; the message names the
    place where it can. A piece the work cuts loose all round falls off, and is
    not part of the target.
  - A smaller `error_mm` takes more facets, about in inverse proportion.
- What the plan would run at rapid, or as proven air, through its own cuts is
  fed: a flat end leaves the floor of a level in facets.

Refused: a cutter as wide as the part where the outline is held; a floor at or
past the axis; cutter compensation (G41/G42 offsets in a plane square to the
tool, which turns); corners too tight for a radial pass; an entry from the
stock's edge without `stock_x_mm`.

### Rotary roughing: `RotaryRoughing`

Required: `surface`, `axis`, `x_mm` (the two ends along the axis),
`stock_radius_mm`, `floor_radius_mm`, `stepdown_mm`, `stepover_mm` and
`clearance_radius_mm` (the distance from the axis that rapids travel at).

Levels of distance from the axis, `stepdown_mm` apart, from `stock_radius_mm`
to `floor_radius_mm`. At each level the cutter runs `rows` of `"rings"` round
the part or `"along"` the axis; it rides at the level, or over the part and
`allowance_mm` where it does not fit so deep, so the last level leaves the
allowance everywhere a centred cutter reaches. It cuts only where stock may
still stand: with `DexelStockSpec` stock, what the operations before it left
(the report's `stock_read`). Approaches are rapid to as far above the stock
under the cutter as `feed_radius_mm` is above all of it. Stock is entered by a
plunge, or with `ramp_angle_deg` down a ramp to and fro along the row; the few
places where the part climbs steeper than the ramp are plunged and counted
(`plunged_entries`).

On a machine whose axis turns only so far (`RotaryJoint.travel_deg`; a job
knows it, and where the axis starts, from its setup's `rotary=`), the work stays
between the axis's ends: rings go to and fro, one ring back over the turn the
last one made; rows along the axis go round one way on one level and back on the
next; work is reached the way there is room for it, the short one where there is
a choice; a whole turn begins where the room does, if there is none from the
start; and every operation, a wrapped one too, leaves the axis where it found
it. So an axis that has the room for one turn has it for every level and for the
operations after. An axis without an end winds on and takes the short way every
time.

Work that lies across the end of the axis is cut all the same. A wrapped one is
broken off where the axis runs out: the tool leaves the cut along its own axis
(a radial wall first off to the side, as it leads in), the axis turns back, and
the cut goes on at the same place (`rewinds` in the report). What lies between
two retracts to the clearance is cut on the nearest turn that has the room for
all of it, if there is one.
Rings over a part of the turn (`turn_deg`) that lies there are cut in two parts,
which meet where the axis ends; passes along the axis beyond it a turn back.

A finishing helix winds on, a turn for every step and one at each end. An
axis with an end cuts it in stretches of as many whole turns as it has the room
for: the tool lifts off, the axis turns back, and the helix goes on where it was
left, the same way round (`rewinds` in the report counts them). With room for one
turn it lifts after every one, and rings, which never lift, take less time.

### Rotary finishing: `RotaryFinishing`

Required: `surface`, `axis`, `x_mm`, `stepover`, `floor_radius_mm` and
`clearance_radius_mm`.

The tip rides at the least distance from the axis at which the cutter clears
the mesh, its stated error and `allowance_mm`: in `"rings"`, in one `"helix"`
with a whole ring at each end, or in passes `"along"` the axis, in one
stay-down run. The path never takes the cutter into the part and leaves it at
most `tolerance_mm` off. Where a wall comes to the cutter's side the distance
jumps: the cutter goes up, across and down. Every move is proven clear of the
mesh; one that is not is halved and planned again, and what still is not is
counted (`unproven_moves`) and named by the run's own check.

`stepover` is `PassDistance(mm)` along the surface, or `PassScallop(mm)`: the
ridge the cutter's own profile leaves between two passes. Between rings that is
the profile seen along the pass, on the slope the part has there; between
passes along the axis it is where two neighbouring cutters meet, for a flat end
`r (1 / cos(step / 2) - 1)`. Rings are never more than the cutter's radius
apart.

Both take any closed mesh and any centre-cutting cutter that does not narrow
toward the spindle. What no radius sees stays as stock, and the material check
shows it.
