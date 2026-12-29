# Plasma and laser bevel cutting

[All operations](../operations.md) · V, A, Y, X and K weld preparations.

## Plasma and laser bevel cutting: `BevelCut`

Weld preparations cut by tilting the torch: V, A, Y, X and K bevels on chosen
edges of sheet parts, on a machine whose head turns and tilts
(`Kinematics`: a rotator, then a tilt). The setup's stock is
`DexelStockSpec`, because a tilted kerf leans under the sheet's top.

```python
from camlib import Bevel, BevelCut, BevelOn

cut = BevelCut("bevel", torch, parts,
               bevels=(BevelOn.outlines(Bevel.y_top(30, land_mm=3, drawn="land", feed_mm_min=1400)),
                       BevelOn.edges([(60, 25)], None)),      # this edge stays straight
               pass_order=("top", "land"),
               feed_mm_min=1900, cut_height_mm=6, pierce_height_mm=9, travel_height_mm=40,
               plunge_mm_min=1000, torch_clearance_mm=1, pierce_delay_s=0.4, power_percent=100,
               lead_in=camlib.Lead(6, 4), lead_out=camlib.Lead(4, 4),
               tool_number=1, length_register=1)
```

- **Shapes** (the usual names: Hypertherm, EDGE Connect Installation and
  Setup Manual 809340 r1, "Types of bevel cuts", pp. 247-248, and "Plasma
  Bevel Cutting FAQs"). Angles are from the vertical, depths and lands
  straight down through the sheet. `Bevel.v`: the top edge cut back through
  the whole sheet, so the part is widest at the bottom. `Bevel.a`: the bottom
  edge cut back. `Bevel.y_top`, `Bevel.y_bottom`: the same down to, or up to,
  a vertical land. `Bevel.x`: both, to a knife edge `top_depth_mm` below the
  top. `Bevel.k`: both, to a land.
- **The drawn size** is on the face `drawn` names: the sheet's `"top"` or
  `"bottom"`, or the `"land"` (the knife edge of a bevel without one). The
  other face stands `depth * tan(angle)` from it.
- **Which edges**: `BevelOn.all`, `outlines`, `holes`, `loop(bevel, part,
  hole)` or `edges(points, bevel)`, each point on one edge. Later entries take
  edges from earlier ones, and `None` is a straight cut. Lines in line with
  each other, and arcs of one circle, are one edge.
- **Passes.** Each face is one pass, in `pass_order`, which an edge with more
  than one face needs. There is no default, since the order shows on the part
  (809340 r1, p. 250: a land cut first can leave the edge above it rounded).
  A part is cut free by its outline's first pass and cut on where it lies.
- **Cutting data.** A beam tilted by `a` goes through `thickness / cos(a)` of
  plate; `Bevel.beam_through_mm(thickness)` and the report's
  `beam_through_mm` give it. Take the kerf, heights and the bevel's own
  `feed_mm_min` for that thickness. The feed is along the sheet's top: on an
  arc the nozzle, on another radius, is given the feed that makes it so.
- **One kerf or one for each angle.** A beam that leans goes through more
  plate, and a laser's kerf there is not the upright one's.
  `LaserHead(kerf_width=0.25, leaning_kerfs={30: 0.32, 45: 0.41})` (and
  `Torch`) declares the kerf by the beam's angle from the vertical, square to
  the beam: each pass is offset by its own, every move is proven clear with the
  widest it has on the way, and the simulated sheet is cut by the same. With any
  declared, a pass at an angle without one is refused by name. Where the head
  turns from one angle to another, at corners, the kerf is taken to go evenly
  between the declared ones. In an inside corner the beam leans further than
  its two faces (39.2 degrees between two of 30), and that angle needs a kerf at
  it or beyond it too. None declared: `kerf_width` at every angle, and the cut
  is as it was.
- **Power, for a laser.** `power_percent` is the straight cuts'. A `Bevel`
  states its own (`power_percent`), and an X or K bevel another feed and power
  for its bottom face (`bottom_feed_mm_min`, `bottom_power_percent`).
  `features=(CutFeature(loops, power_percent=, feed_mm_min=),)` gives the
  straight cuts of chosen loops theirs, as in
  [`ThermalCut`](sheet-cutting.md#laser-power-per-feature-corner-ramps-and-fly-cutting). The
  plate is pierced at the power of the pass. Where one firing goes from a bevel
  to a straight edge at another power, the power changes on the move
  (`BeamPower`), and the loop between them runs at the slower edge's feed and
  power. Everything is held to the limits the `LaserHead` declares. The report's
  `faces` give each pass's `kerf_mm`, `feed_mm_min` and `power_percent`.
- **The kerf in three dimensions.** The kerf is square to the
  beam. Across the edge it is `kerf / cos(a)` at both faces of the sheet, and
  the beam's axis runs `(kerf / 2 + allowance) / cos(a)` off the finished
  face, on arcs (where it sweeps a cone) as on lines. The allowance is the
  parts' `boundary_error_mm` and half `boundary_tolerance_mm`, square to the
  face. The report's `faces` give the offsets at the top and the bottom.
- **Outside corners.** The head turns and tilts on a loop in the scrap ("a
  corner loop is used by the CAM software to reposition the bevel head",
  809340 r5.2, p. 270). It leaves the one edge on past the corner, square out
  of the kerf or between the two, comes to the next edge likewise, each by a
  size of its own, and the head turns on the stretch across: about the
  vertical at one tilt, or by the beam's shortest turn. They are all tried
  from the shortest on, and the first whose whole beam, through the whole
  sheet, is proven clear of every part and avoid area, with its kerf on the
  sheet, is cut: so a loop goes past a clamp or a neighbour, or round it. A
  pass's own start needs none when it begins at a corner
  (`Lead.line(length, 0)`). Corners of up to 10 degrees between edges of one
  bevel, a curve drawn as short lines, are rolled round where that is clear.
- **Inside corners** have no scrap beyond them. The beam leans, within the
  face it is cutting, until it stands along the line the two faces meet in,
  and leans back along the next face, so both are cut to the corner at every
  depth but for the kerf's own rounding. For two 30 degree bevels at a square
  corner that line leans 39.2 degrees; the head must reach it, and the report
  gives every corner's `angle_deg`.
- **No room for a loop**: the cut is refused naming the corner.
  `repierce_corners=True` stops past the corner instead, turns the head above
  the sheet and pierces again beside the next edge. With `corner_loops=False`
  it does so at every outside corner: for a rotator whose cables do not allow
  a loop at each.
- **A head that follows the path**: `head="follows"`, for a control whose
  rotator keeps square to the path by itself (Hypertherm EDGE Connect). The
  head then turns only as the path does, at one tilt round every curve: leads
  need a radius or run in line with the edge, a corner loop is an arc that
  goes the long way round and crosses its own kerf once (the manual's "arc
  corner loop"), and the tilt changes on a straight stretch before or after
  it, at least as long as `thickness` times the change of the angle's tangent, in
  steps that keep the nozzle `cut_height_mm` up the beam within half of
  `boundary_tolerance_mm`. A
  lead's radius on a wide V has to clear the foot of the leaning beam,
  `thickness * tan(angle)` further out than the cut at the top. A sharp inside
  corner between bevels is refused: round it in the drawing. Leave it `"free"`
  on a control that moves both joints as it is told.
- **Leads and pierces** tilt with the cut they belong to. The pierce keeps
  half the kerf and `pierce_clearance_mm` from every part along its whole
  tilted length, stands on the sheet, and stands on plate that no earlier
  kerf has opened at any depth. A later pass of the same edge is therefore
  pierced beyond the kerf of the pass before it, with its lead-in made longer
  where it has to be: in fixed order over the lead's shape and the places round
  the loop, the shortest that is proven clear of every part. It is refused only
  where none of them ends on whole plate.
  In a hole the leads are shortened, or the pierce moved to about the middle,
  where they do not fit; the report's `diagnostics` say so.
- **Crossing an open kerf.** A later pass runs over the earlier kerf with the
  beam on, and there the arc has no plate under it for a moment, where a plasma
  arc can stretch or go out: once on its way in, once on its way out, and at
  every sharp corner at least twice, as it runs on past the part and comes back.
  Pierced past a corner, it crosses on the cut itself and not on its lead. The
  report's `kerf_crossings` counts them all, for each firing at the face of the
  sheet where there are more; without a lead-out (`lead_out=Lead(0, 0)`) there
  is one less on an edge, and `pass_order` says which pass goes first.
- **Holes in several passes.** The first pass cuts the slug free. `slug` says
  what your table does with it: `"stays"` (the later passes pierce it) or
  `"falls"` (they fire in the open hole with `BeamStart`, which only some
  posts have a word for). There is no default.
- **The torch above the sheet.** `cut_height_mm` and `pierce_height_mm` are
  along the beam. Tilted, the nozzle's low side comes down: a nozzle 20 mm
  across at 30 degrees reaches 5 mm lower than its centre. The gap from every
  part of the declared nozzle and body to the sheet is at least
  `torch_clearance_mm`, while cutting, piercing and turning at
  `travel_height_mm`, or the cut is refused with the height that clears it.
  What an earlier pass has cut away is taken to be still there.
- **Height control** is `"off"` unless set: `"straight"` turns it on over the
  cuts whose beam is vertical, `"all"` over tilted ones too. A control that
  follows the arc voltage moves the torch along Z, which shifts a tilted cut
  sideways: use `"all"` only where the controller's manual documents height
  control for bevels (EDGE Connect does: 809340 r1, p. 134).

Every fed move is proven clear of the finished side faces of every part, by
the beam's cylinder through the whole sheet, before any motion is produced.
The sheet is then cut by that cylinder (`docs/multi-axis.md` 5.7, 9.2), so the
simulated edge has its bevel.

**Posting.** The moves are planned with the beam's direction on each
(`motion["axis"]`). `examples/bevel_head_post.py` lowers them to the head's
joints and writes them for LinuxCNC with `5axiskins`, plasma or laser, and for
Hypertherm EDGE Connect; `examples/siemens840d_bevel_laser_post.py` writes a
laser's for a SINUMERIK 840D sl. Each reads the program back from its words and
compares every block's nozzle and tilt, and a laser's power, with the plan
([Posts](../posts.md#bevel-heads)). `Job.post_program`
of a job with a shared stock (`Job(stock=DexelStockSpec(...))`, the head in
`Setup.rotary`) then cuts the sheet with the program as it was read back.

Not included: leads kept off chosen edges, nesting room for bevels, common
lines, bridges, micro-joints and chains; a straight sheet's `ThermalCut` has
them and may cut other parts of the same sheet in the same run.
