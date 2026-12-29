# Turning tools

[All operations](../operations.md) · [turning](turning.md) · declaring an insert, its holder and its seat, and
what the checks do with them.

`TurningTool(id, insert=, side=, hand=, holder=, nose_radius_mm=)`,
every value required (a missing one is refused by name; nothing stands in
for a tool that isn't yours). Geometry is in the tool's XZ frame: x away
from the spindle axis, z along it, drawn as an outside, right-hand tool
cutting toward -z (camlib mirrors it for `side="inner"` and
`hand="left"`).

## Inserts

`InsertOutline(outline, corner, cutting, programming_point_mm)`
for any shape (round, trigon, a real insert's back edge or wiper):
`outline` is `turning.Outline(start_mm, segments)` of `turning.Line(to_mm)`
and `turning.Arc(center_mm, radius_mm, start_deg, end_deg)` (closed, not
crossing itself); `corner` is the index of the arc that is the cutting
corner (its center the nose center, its radius the nose radius, a circle
that must lie in the insert); `cutting` the indices of the segments that
may cut (every other segment is checked to stay clear of the stock when
it leads, like an insert's back); `programming_point_mm` the point offsets
are touched off with (the imaginary tip). Constructors:
`TurningInsert.iso(included_angle_deg=, approach_angle_deg=,
edge_length_mm=, nose_radius_mm=)` (camlib's wedge: nose, two edges,
straight back) and `TurningInsert.iso_code(code, approach_angle_deg= |
holder=)` (the whole insert, every corner rounded, from an ISO 1832
designation: shapes C, D, V, S, T, W negative, R; the approach angle from
an ISO 5608 holder style letter). `GrooveInsert(width, depth)`,
`FaceGrooveInsert(width, depth)`, `ThreadInsert(profile_angle, depth)`
and `DrillInsert(diameter, point_angle, flute_length)` keep their
parameters (their operations plan from them) and take `nose_radius_mm`.

## Holders

`TurningHolder(outline, bar=None, y_mm=)`, an outline in the
same frame, anywhere relative to the insert (a head ahead of it, a
stepped head), its extent across the centre plane `y_mm=(low, high)`,
and for a boring bar a `TurningBar(diameter_mm, axis_x_mm, z_mm,
axis_y_mm, min_bore_diameter_mm=None)`. `min_bore_diameter_mm` is the
minimum bore its catalogue page gives for the bar with its insert:
where it is given, a cutting move that would leave a smaller bore
where the nose cuts is refused, naming the bar, the bore and the
minimum, besides the checks of the bar's shape (#593).
`TurningHolder.rectangle(insert=, nose_radius_mm=, side=,
width_mm=, length_mm=, offset_mm=, y_mm=)` builds camlib's rectangle:
outside, a shank behind the insert's reach (for a grooving blade, as
wide as the blade: it cannot show the body behind a blade, whose
declared depth is the bound instead, #491); boring, an axial bar
`width_mm` across, its top `offset_mm` under the nose center,
`length_mm` out of the bore.

Holders from the maker's model (#110): `TurningHolder.from_model(model)`
with a `TurningToolModel`; see [Tool bodies from a model](#tool-bodies-from-a-model).

## The body off the centre plane

This is required for every tool. A point of the tool at x out and y across the plane lies at radius
√(x² + y²), so in a bore a thick insert's heel reaches past its
outline. `TurningTool(..., seat=TurningSeat(rake_deg, inclination_deg),
insert_thickness_mm=, insert_clearance_deg=, edge_deg=,
curved_for_diameter_mm=, insert_front_clearance_deg=,
insert_side_clearance_deg=, insert_size_tolerance_mm=)`:
- `seat`: the holder seat's orthogonal rake and inclination (ISO 3002-1,
  about the major cutting edge), from the holder maker (ISO 5608 codes
  do not carry them; ISO 5610 gives only recommended values).
  `TurningSeat(0, 0)` for a flat seat. Not for a drill.
- The insert's thickness below its cutting face and its normal clearance
  (its sides taper inward by thickness x tan(clearance)). From
  `TurningInsert.iso_code` they default to the code's worst case: ISO
  1832:1985 §3.6 gives the thickness symbol as the thickness in mm
  "disregarding any decimals" (T1, T3 for 1.98, 3.97 mm), so `04` is
  4.00 to 5.00 mm, plus the tolerance class's ±0.025 or ±0.13 mm
  (§3.3); the clearance letter is §3.2's (N 0, A 3, B 5, C 7, P 11,
  D 15, E 20, F 25, G 30 degrees; O must be declared). Declare the
  insert's catalogue thickness to tighten it.
- `insert_front_clearance_deg`, `insert_side_clearance_deg`: a grooving
  blade's (`GrooveInsert`, `FaceGrooveInsert`) own clearance below its
  front edge and below its sides, e.g. 10 degrees at the front and 3 at
  the sides. ISO 1832 gives an indexable insert one normal clearance,
  so every other insert takes `insert_clearance_deg` alone (per-flank
  angles on one are refused); a grooving blade is not an ISO 1832
  shape, and its maker lists its relief per face (Kaiser Tool Company's
  THINBIT catalogue pages "O.D./I.D. Grooving Inserts" and "Parting
  Inserts" give "side clearance" and "back clearance" per insert, "both
  sides"), and a face grooving insert's two sides may differ (US
  10,780,505 B2, Sandvik: its two side clearance surfaces, "the second
  clearance angle is larger than the first"). Declared as one angle,
  such a blade must take its least, and a groove its front clears is
  refused. Give the two together, from the catalogue, instead of
  `insert_clearance_deg`: the side value is one angle for both sides or
  a pair, for a `GrooveInsert` (the side at its leading corner, toward
  -Z for a right-hand tool; the other side), for a `FaceGrooveInsert`
  (the inner side, toward the axis; the outer side). Each flank then
  recedes below the face at its own angle; the rounded corners between
  them recede at the least of the three (`insert_clearance_deg` is then
  that least: left out, or given as exactly it; another value is
  refused as a contradiction), so the checked body contains the real
  one whatever blend is ground there. Nothing is assumed: a blade
  declared with one angle is checked with that angle on every side, as
  before. A refusal names the flank whose body reaches the material
  (`the blade's front flank, 3 degrees of clearance`, `outer side
  flank`, `side flank toward -Z`). Where it matters: the front in an
  inside groove (below the centre plane it reaches √(x² + y²) toward
  the groove's bottom), the outer side of a straight face grooving
  blade at the groove's outer wall (it needs sin(2 x clearance) ≥
  thickness / wall radius), the sides of a blade on an inclined seat.
- `edge_deg`: the major edge's direction (the rake's axis), known for
  ISO, grooving, threading and face grooving inserts; declared for a
  drawn `InsertOutline`.
- `curved_for_diameter_mm`: a face grooving blade curved to follow the
  groove, its maker's (min, max) diameter range for the first cut: the
  least diameter of its inner wall and the greatest of its outer one.
  Its first plunge must lie in the range; later plunges may lie outside
  it, where the side that does not fit is in the groove already cut.
  Without it the blade is checked as straight.
- A drill on the axis is a solid of revolution: its outline is its exact
  section, so it takes no seat or insert body (its holder's `y_mm`
  still).

### The seat's angles

The seat's angles are the holder catalogue's, with its signs: a negative
P-clamp holder is `TurningSeat(-6, -6)`. Negative rake tilts the face up away
from the edge and negative inclination makes the nose the lowest point of the
major edge; together they back both flanks of a negative insert off the work.
The other sign of either puts a flank into the stock, and the cut is refused
as a rub. So is an ordinary cut along the work with a negative insert (ISO
clearance letter N) declared on a flat seat, `TurningSeat(0, 0)`: with no
clearance of its own its straight sides rub by the feed alone, 0.011 mm at
0.25 mm a turn, 5 mm below the edge at radius 18. Declare the seat its holder
has.

## How the body is checked in the cut

The checks use the body's convex pieces: their XZ projection against
material outside the tool's radius (outside turning: a point's radius
is at least its |x|), and the radial image (z, √(x² + y²)) of their
vertices against material beyond it (in a bore; the radius is convex, so
exact at the vertices and never under-reporting).

During a cutting move only the insert's cutting face (its nose and
edges, on the centre plane) may be where stock is. Every other part of
the tool, the insert's body below its face, the holder and the bar,
must at every instant of the move be clear of the stock as it is at
that instant: the stock the move found, less what the cutting face has
swept by then (#220). Material the same move cuts later is still there
when another part of the tool arrives first. So a part may be where
the move found stock only while it is in the space the face has
cleared: where the face is or has been on this move. Everything else
must be out of the stock the move found, within `tolerance_mm`. (The
space on the face's open side, outward of it outside and toward the
axis in a bore, was counted as cleared too until #252: a holder's head
over the nose, in front of a 95 degree edge that leans back from it,
stood in the uncut bar and was planned.)
The feed counts too: the work beside a point of the body met the
cutting face the part of a turn before that it has turned since, with
the tool that much of the feed back, and what is above the face (a
clamp) up to a whole turn before. So a side needs a little clearance
against the feed (0.0075 mm, 3 mm below the edge at radius 16 and
0.25 mm a turn), and a holder over the insert must stand a whole feed
behind the edge. A move toward the axis needs neither below the face:
the work's own radius clears it, to within 0.001 mm down to about a
millimetre from the axis.
A straight move is decided exactly, in closed form, with nothing
sampled along it. An arc is checked in pieces, each against everything
the face has swept since that piece began (#252): along the piece's
chord, with the arc's sagitta (at most a quarter of `tolerance_mm`)
taken against the tool both ways, so a part is admitted only where it
is proven clear and nothing is allowed for.

A face grooving blade is held, below the front face, to the ring that
stands outside and inside each plunge: all but the groove its earlier
plunges have cut (`stock["rings"]`). A straight blade's outer side
reaches out below its edge (√(r² + y²)) and needs its clearance there,
not only at the groove's wall.

On a threading pass the crests stay, so what counts as cleared is the
groove as it climbs with the lead (#252). The work turns down past the
insert, so the material beside a point below its face met the face a
part of a turn earlier, when the tool was that part of the lead back (a
point 5 mm below the centre plane at radius 15 met it 0.05 of a turn
earlier: on a 12 mm lead, 0.6 mm back). Each point of the insert's body,
its seat and its holder is held to the groove where it is on that
helix, one, two, ... whole turns back as well, at the depth of each
pass, for both hands (the pass's direction), any number of starts (the
lead is the pitch times the starts), outside and in a bore, with the
insert seated as declared. So on a lead that is steep for its diameter
an insert with little flank clearance is refused ("the insert's body
below its cutting face would rub the stock"), with the angle the thread
climbs at: 12 mm a turn at radius 13.4 is 8.1 degrees. Give the insert
more clearance on its flanks, or a seat that tilts it by that angle, as
threading holders take shims for (`TurningSeat.inclination_deg`). A
part of the holder that reaches into the groove a lead behind is
admitted; one that stands over a crest, or is ahead of the tooth, is
refused ("the holder would hit the stock"). Refused on other moves, for
example:
- a heel ahead of or beside its cutting edge (a seat whose rake or
  inclination swings the body past the insert's clearance): "the
  insert's body below its cutting face would rub the stock";
- a head or bar ahead of or beside the insert, lower than the uncut
  stock: "the holder would hit stock the cutting edge has not yet cut
  away", however completely the pass removes that stock afterwards;
- a solid boring bar's head away from its cutting edge, where the hole
  is not yet open.

A refusal that only the feed makes says so, with the feed a turn (250 mm a
turn, a feed a minute given as one a turn, puts the holder in bar no turn
has cut yet).

Each refusal names the part and the move (`moving to r, z`: the nose
center's end) and gives the depth in the stock as the move found it.
A bar or shank that follows its insert through what the pass has
already cut is admitted. The stock a move finds keeps, per z bin
(`cell_mm`), the most material the bin can still hold, lowered over
the part of the bin an earlier cutting move certainly cleared, whatever
cut it: the nose, a straight side or a blade's flat, on a line or an
arc, outside or in a bore, or a drill's point (#509, #252). So where a
pass stopped inside a bin, a part of the tool beside the face is held
to what that pass left there: the wall where the insert's front was,
and the bin's old surface beyond it. Where a pass's edge leans back
from its nose (a side angle past 90 degrees), the bar still hangs over
the nose where the pass stopped, by the lean times the height above the
nose: 0.09 mm per mm at 95 degrees. A bin that overhang is in keeps the
old surface as its bound (until #252 it was taken as cut to the nose),
and what the pass opened beside it is recorded. The recorded removal
lies wholly inside the space the face swept (in steps under its curved
end, on the refusing side) and is credited only where it reaches the
surface: the overhang, and the space under it, count as stock for the
body, the holder and rapids until a later cut takes it; the bin is then
as low as the cuts together left it. (A rapid that
leaves the wall straight after a cut may pass through what that cut
swept.) For example, when inch rounding leaves a groove wall 0.001 mm
inside a bin, the shoulder keeps its full height at that wall (#509).
The records are part of the stock: they come with each move,
checkpoints keep them, and a move shown partway or replayed is checked
against them. Whether a finish's exit stands beside stock still takes
each bin at its bounds; a smaller `cell_mm` narrows those.

## Turning insert premises

The catalogue code supplies the nominal outline. The planner uses its
nose radius to offset the path around tapers and fillets. To plan with
a measured profile, supply its `InsertOutline` and programming point.
X and Z touch-off locate the tool. Circles with different radii can touch
the same two gauge lines and still cut a taper differently.
See the [LinuxCNC lathe guide, sections 4 and 7](https://linuxcnc.org/docs/stable/html/lathe/lathe-user.html).
Finishing in wear mode applies the controller's wear offset to the planned path.

[The size envelope](#the-inserts-size-tolerance) assumes fixed side directions and a fixed cutting
radius. It covers the stated d/m measurement models. For rhombic and
trigon inserts, the vee-block reading is a geometric assumption. Rotating
a side about a corner changes clearance at the far end. The model only
bounds parallel side displacements. On a round insert, varying the diameter
changes the cutting radius by half that amount. camlib supports a declared
round outline and refuses a nonzero size tolerance on it.

## An insert known only within a range

`CompiledSetup.insert_range_bounds`
takes the posted program and, per tool, the nose radii and side directions
the insert may have (`TurnInsertRange`: your measured limits, how the
offsets were established and how the values were measured). For every
move and every insert of the range it bounds the stock certainly removed
and possibly left, the clearance and the gouge, rubbing below the cutting
face, and the deviation left on the drawing's tapers and fillets. The run
and the program are unchanged by it.

```python
ranges = {
    "cnmg": camlib.TurnInsertRange(
        nose_radius_mm=(0.75, 0.85),
        major_side_deg=(-0.25, 0.25), minor_side_deg=(-0.25, 0.25),
        datum="touch_off",
        measured_by="ten inserts of the box on an optical comparator",
    ),
}
chunks = list(post_program(program, machine=machine))
report = setup.insert_range_bounds(chunks, ranges)
for move in report["moves"]:
    for surface in move["surfaces"]:
        print(move["operation"], surface["deviation_mm"])
```

What each bound covers, how it is derived and which way it errs:
[insert-ranges.md](../insert-ranges.md).

## A straight taper with a round insert

For a straight XZ finishing move
with tool compensation calculated by camlib, `CompiledSetup.taper_section` bounds the
cutting edge's radial reach at a drawing station. Supply the measured
radius limits and a chunk from the checked post. The compiled setup
supplies the programmed datum, tool and drawing.

```python
section = setup.taper_section(
    chunk, motion_index=i, profile_segment=1,  # zero-based indices
    nose_radius_range_mm=(3.9, 4.1), z_mm=-20,
)
low, high = section["radial_error_mm"]
```

A negative error means a smaller radius than drawn. On an outside
taper that is overcut, while in a bore it means material left. The
interval includes posting roundoff present in the decoded coordinates.
It covers the flank of this move at the requested Z. Stock already
absent, neighbouring cuts, body contact and controller wear require
separate checks. This diagnostic does not authorize export.

For slope `q = ΔX/ΔZ`, the circle tangent to the line reaches
`r sqrt(1+q²)` radially from its centre line at fixed Z. Tip programming
translates that centre line in both X and Z with the same radius r.
The resulting flank radius is affine in r. camlib evaluates it using
outward-rounded intervals and checks that all tangent points occur
within the programmed move. Facing moves, end caps, arcs, noncircular
inserts and sweeps reaching the spindle axis are outside this query.

## The insert's size tolerance

An insert is not exactly
its nominal size: its ISO 1832 tolerance class (the code's third
letter) bounds its inscribed circle d and its corner dimension m, as
well as its thickness. `TurningInsert.iso_code` reads the class and
the tool is then checked as **the largest insert the tolerance allows,
relative to its measured nose**; `insert_size_tolerance_mm=(d, m)` on
the `TurningTool` (or `size_tolerance_mm=` on `iso_code`) states the ±
tolerances instead (the insert maker's values; `(0, 0)` for an insert
measured to be exactly its outline).
- What d and m are (ISO 1832:2017, 5.3, figures 1 and 2): d is the
  diameter of the inscribed circle; m, for an insert with an odd number
  of sides (triangle), is the distance from a corner's tip to the side
  opposite it, and for an even number of sides (square, rhombic, the
  80 degree hexagon W) the distance along the corner's bisector from
  the inscribed circle to the corner's tip. The class does not
  tolerance the corner radius or the corner angles: the nose radius is
  the tool's declared value, and the sides keep their directions.
- The values (ISO 1832:2017 tables 3, 4 and 5, ± mm on d / m):
  classes A 0.025 / 0.005, F 0.013 / 0.005, C 0.025 / 0.013,
  H 0.013 / 0.013, E and G 0.025 / 0.025; J, K, L: d by size, m 0.005,
  0.013, 0.025; M and N: d and m by size; U: d and m by size. By
  inscribed circle, for shapes S, T, C, W (table 4; d for J to N, d
  for U, m for M and N, m for U): 4.76 to 10 mm 0.05, 0.08, 0.08,
  0.13; 12.7 mm 0.08, 0.13, 0.13, 0.2; 15.875 and 19.05 mm 0.1, 0.18,
  0.15, 0.27; 25.4 mm 0.13, 0.25, 0.18, 0.38; 31.75 mm 0.15, 0.25,
  0.2, 0.38. For classes M and N of shape D (table 5; d, m): 5.56 to
  9.525 mm 0.05, 0.11; 12.7 mm 0.08, 0.15; 15.875 and 19.05 mm 0.1,
  0.18; of shape V: 6.35 to 9.525 mm 0.05, 0.16; 12.7 mm 0.08, 0.25.
  Where the standard gives no value (D and V in classes J, K, L and U;
  a size not in its table), the code is refused, naming
  `size_tolerance_mm`: camlib does not guess one.
- Why the tolerance is not a growth of the outline. The tool is
  measured at its nose (presetting, touch-off): the program moves the
  nose's imaginary tip (or its centre, `controlled_point`), and the
  operator's offsets put the real nose there whatever the insert's
  size. The seat locates the insert by its flanks, so the two cutting
  edges at the nose keep their lines. Relative to the measured nose,
  the nose arc and the two edge lines are therefore fixed, and a
  larger insert reaches farther back along those lines: only the far
  sides and far corners move. The cut (the nose, the edges, the
  material they remove, the posted program) is the same as without the
  tolerance; a finishing pass with the edge along the profile is
  accepted as before.
- How m is measured, and what that leaves open. ISO 1832's figures
  draw an insert of perfect form, whose inscribed circle touches every
  side. ISO 883:1985 annex B (triangular and square inserts) gives the
  method: a triangular insert lies on a surface plate on the side
  opposite the corner, and a dial gauge reads the corner's tip (B.1);
  a square insert rests in a 90 degree vee-block on the two sides of
  the corner opposite, and the dial gauge, zeroed on a precision roller
  of the nominal d lying in the same vee, reads the corner's tip
  (B.2). For rhombic and hexagonal inserts no such annex was read. On
  a real insert, then, figure 2's circle can be the insert's own
  largest circle or a nominal roller against the two opposite sides,
  and the two give different bounds. The envelope must never be
  smaller than the real insert, so it is the **union of every
  reading**, for every shape; it may be tightened only with a source
  that settles the measurement for the shape in question.
- The envelope (derivation and tests in `src/turning/size.rs`). With u
  the nose's bisector into the insert, ε its corner angle, a = n·u for
  a far side of outward normal n and c = b·u for a far corner of
  bisector b, three readings are taken:
  - (A) Size: a true-to-form insert of inscribed circle d ± Δd is the
    nominal one scaled about the point where the edge lines meet, so
    the side moves out Δd (a / sin(ε/2) + 1)/2 (Δd for a rhombic or
    square insert's far sides, whose distance from the edge lines is
    d; 1.5 Δd for a triangle's). The scaled inserts are nested: their
    union is the largest.
  - (B) m from the insert's own inscribed circle (for the triangle:
    from the opposite side, exactly ISO 883 B.1). The nose is a corner
    m checks and is where the tool is measured, so a nose standing Δm
    farther from its datum puts the insert's body Δm farther back.
    Even number of sides (the far sides tangent to the circle): the
    side moves out up to |a| Δm + (1 + a) Δd/2, and a far corner like
    the nose has its tip up to (|c| + 1) Δm + (1 + c) Δd/2 beyond
    nominal (never beyond the sharp corner of its sides). Triangle:
    the far side moves out up to Δm, and each far corner's tip,
    measured from the fixed edge line opposite it, up to Δm.
  - (C) m by vee-block and roller (ISO 883 B.2; applied to rhombic and
    hexagonal inserts by analogy, a vee of the opposite corner's
    angle). Each far side has its own displacement (a rhombic insert's
    two widths need not be equal: d moves a far side, and m at the
    corners moves it further). The inscribed circle is at least
    d - Δd, and at every corner like the nose the dial reads within
    ±Δm: the corner's tip less the roller's top, each moving with the
    two sides it touches. These conditions are linear in the
    displacements, and the largest displacement of each side and tip
    is found exactly. For a rhombic or square insert: one far side up
    to 2 Δm sin(ε/2) + Δd out (the other Δd in), the far corner's tip
    up to Δm.
  - The union: each far side is moved out by the largest of the three;
    far corners unlike the nose keep their rounding between the moved
    sides; a far corner like the nose is the sharp corner of its moved
    sides cut off square at the farthest its tip can be under any
    reading (m locates the tip, not the corner's form). For a CNMG1204
    of class M (d ±0.08, m ±0.13): far sides (A) 0.08, (B) 0.149, (C)
    0.247 mm, so 0.247; the far 80 degree corner's tip (A) 0.124, (B)
    0.34, (C) 0.13 mm, so 0.34. The tests sample inserts admissible
    under each reading, built from the shape's angles and the
    definitions above alone, and compare: every one lies inside the
    envelope, and each far side and checked corner of the envelope is
    reached by one.
  - Not bounded by d and m, and so assumed: the sides keep their
    directions (the class does not tolerance the corner angles; a side
    that tilts about an obtuse corner of a rhombic insert, which m
    does not check, has no bound from the designation), and the
    corner radius is the code's.
- What uses it. The insert's body (its taper, thickness and seat as
  under [The body off the centre plane](#the-body-off-the-centre-plane)) is built on the envelope and checked against the part, the
  bore, the chuck and the stock; a refusal that the nominal insert
  would not have caused says so and names the tolerance. An insert at
  the small end of its tolerance has its far corner nearer the nose:
  the bands the far sides and corners can lie in, between the least
  and the largest insert, must be clear of the stock where they lead
  (the depth of cut must end short of where the least insert's cutting
  edge ends). The stock model follows: material is certainly cut only
  by what every insert of the tolerance has (the nose, and the two
  edges at it as far as the least insert's reach), and may be cut
  wherever the largest insert's sides sweep.
- Covered: outlines of the ISO form (straight sides each tangent to
  the inscribed circle, rounded corners) with three, four or six
  sides: C, D, V, S, T and W from `iso_code`, and a drawn
  `InsertOutline` of that form (the 75 and 86 degree rhombic E and M,
  the hexagon H) with a declared tolerance. Not covered, and refused
  by name when a tolerance is declared for them: the pentagon (P) and
  the octagon (O), outlines with a side that is not tangent to the
  inscribed circle (parallelograms A, B, K, rectangles L, wiper edges,
  `TurningInsert.iso`'s wedge), and round inserts (R): a round
  insert's d is its nose diameter, so its tolerance is a nose radius
  error, which changes the cut itself and is not a matter of the far
  side of the body; `iso_code` gives a round insert no size tolerance.
  A drawn outline, a grooving, face grooving or threading blade and a
  drill have no class: they are checked as declared, so state the
  largest outline (width, diameter) the tool can have.
- Sources: the tolerance tables and the figures defining m, ISO
  1832:2017 5.3 as shown in the standard's public preview
  (standards.iteh.ai, "ISO 1832:2017" sample; the ISO 1832:1991
  preview, 4.3, gives the same values, without shape V); the method
  of measuring m, ISO 883:1985 annex B with its figures 2 and 3, as
  shown in that standard's public preview (standards.iteh.ai, "ISO
  883:1985" sample); the same
  class table and class M values by shape and inscribed circle in
  Mitsubishi Materials' technical information "3. Symbol for
  Tolerance Class" (turning insert identification); the same class
  table in Kyocera's general catalogue, section B "Turning Indexable
  Inserts Identification System".

## Solid boring bars: `SolidBarHead`

A solid carbide boring bar, a
brazed tool or a ground HSS bar has no insert and no seat; its tip is
ground into the end of a round bar. Declared as an insert body (a prism
of the head's outline as deep as the head, clearance 0) it is sound but
keeps its full-width corners at full depth, and is refused in the small
bores these tools are made for. Declare the head instead:
`TurningTool(id, insert=InsertOutline(...), side="inner", hand=,
holder=, solid_bar=SolidBarHead(diameter_mm=, axis_x_mm=, axis_y_mm=,
clearance_deg=, min_bore_diameter_mm=, max_bore_depth_mm=))`, with no
seat and no insert thickness or clearance. `insert` is the head's
outline at its cutting face (convex: the head only; its nose arc, the
side and end cutting edges in `cutting`), and the holder is what lies
behind the head (the plain bar as a `TurningBar`, the sleeve as the
outline).
- The body below the cutting face is the cylinder of `diameter_mm`
  about the axis (`axis_x_mm` in the outline's frame, `axis_y_mm`
  across the centre plane, the cutting face at 0), cut by the cutting
  face and by the ground face below each segment of the outline, which
  recedes under the face at that segment's `clearance_deg` (each angle
  declares that the whole head lies behind that plane; a rounded
  corner's angle applies to every tangent plane of the corner, so it
  must be at most that of the two straight sides it joins, or 0, and
  anything else is refused). It is
  convex, so the checks above apply unchanged. They need vertices, so
  the cylinder is checked as the prism of a polygon circumscribed about
  its circle in 2 degree steps (every side tangent, the corners
  1 / cos 1° = 1.00015 radii out: it contains the cylinder and stands
  at most 0.000076 x the diameter outside it), like the round bar of a
  holder and the nose arcs of every insert.
- Catalogue values (KYOCERA, "EZ Bar: Series for Small Internal
  Machining" catalogue, 2022: p. 12 "EZ Bar Dimensions" tabulates DMIN,
  DCON, H, LF, LU, WF, WF2 and RE per bar, e.g. EZBR 055050ST-008H:
  5.5, 5.0, 4.80, 58.2, 25.0, 2.44, 0.33, 0.08 mm; p. 8 "Bar
  Tolerances" gives the offset (WF), the cutting edge height (Y, e.g.
  "+0.06 / 0 mm") and "Min. Bore Dia.: Same as Shank Dia." for the HP
  bars, "Different from Shank Dia." for the ST bars):

  | Catalogue | Declared as |
  |---|---|
  | Minimum bore diameter (DMIN) | `min_bore_diameter_mm` |
  | Usable length, maximum bore depth (LU) | `max_bore_depth_mm`, from the head's front end |
  | Offset from the bar's centreline to the cutting edge (WF, f) | `axis_x_mm` = the edge's x in the outline + WF |
  | Cutting edge height above the bar's centre (Y) | `axis_y_mm` = -Y (its tolerance's worst case) |
  | Shank diameter (DCON) | the holder's `TurningBar`; `diameter_mm` where the head keeps the bar's surface |
  | Corner radius (RE) | the outline's corner arc |

  The tables give neither the head's outline nor the clearance angles
  of its ground faces (the drawings show them, e.g. a 5 degree end
  cutting edge angle): they are declared, from the tool's drawing or by
  measuring. An angle that is not known is declared 0, and a head whose
  section is not known is declared as the catalogue's promise itself:
  `diameter_mm` = DMIN, the axis DMIN / 2 from the cutting edge at the
  cutting face's height, every clearance 0 (the head enters a bore of
  DMIN with its edge on the wall, so it lies in that cylinder). Both
  contain the real head.
- The catalogue's premises are held besides the geometry: a cutting
  move that leaves a bore below `min_bore_diameter_mm` where the corner
  cuts, and any move with the head's front end more than
  `max_bore_depth_mm` behind the front of the stock, are refused. A
  declaration that contradicts itself is refused too: an outline that
  reaches off the bar's section at the cutting face, and a minimum
  bore the declared head cannot enter with its edge on the wall (the
  message gives the least bore it does enter). A body point `a` behind
  the edge and `y` below the face enters a bore of diameter
  (a² + y²) / a, so a face receding at the angle α clears the bore's
  curvature only down to (bore radius) x sin 2α below the face: the
  rest must be the bar's own round or a steeper face.
- The polygon stands outside the true cylinder by up to 0.000076 x its
  diameter: a head declared exactly tangent to the bore it cuts (no
  relief, the edge on the bar's surface, a bore of the bar's own
  diameter) is planned only with a `tolerance_mm` of at least that.
- Boring only (`TurnBoreRough`, `TurnBoreFinish`, and any operation
  that takes a boring tool with an `InsertOutline`): solid grooving,
  face grooving and threading bars are refused as solid heads; declare
  such a blade as a `GrooveInsert`, `FaceGrooveInsert` or `ThreadInsert`
  with its insert body.

## Where the ISO values come from

Shapes and corner angles from ISO 1832:1991 section 4.1
table 1; size codes (inscribed circle per shape) and corner radius codes
from the Sumitomo Electric Hardmetal general catalog, section B
"Indexable Insert Identification Code", tables 5 and 7, p. B3, which
reproduce ISO 1832's designations (edge length from the inscribed circle
by each shape's geometry, matching the tabulated lengths); holder styles
(cutting edge angle) from ISO 5608:1995 section 4.3 table 3. Round
sizes 12 and 25 each name two diameters and are refused (give an
outline).

## Tool bodies from a model

A grooving blade's carrier, a modified boring bar, a holder with a clamp or
a coolant block that sticks out: no outline or code describes them, and
their maker's 3D model is the body to check. `TurningToolModel` is that
body; the tool takes it as its holder (`TurningHolder.from_model(model)`),
and every check that used the holder outline's body (against the part, its
bore, the chuck and the stock left after each cut) uses the model's.

```python
import camlib
from camlib.cadquery import step_solids, tool_body_from_step

# Which solids of the file are the insert? (order of step_solids(path))
model = tool_body_from_step(
    "holder.step",
    max_error_mm=0.005,
    placement=camlib.TurningModelPlacement(
        nose_center_mm=(100, 50, 20),   # the model point of the nose centre
        x_axis=(0, -1, 0),              # the lathe's +X in the model
        z_axis=(1, 0, 0),               # the lathe's +Z in the model
    ),
    axial_resolution_mm=0.25,
    insert_solids=(2,),
    corner_region_mm=1.0,
    position_tolerance_mm=0.02,
    nose_radius_tolerance_mm=0.02,
    edge_angle_tolerance_deg=0.25,
)
tool = camlib.TurningTool("groove2", insert=camlib.GrooveInsert(2, 22), nose_radius_mm=0.2,
                          side="outer", hand="right",
                          holder=camlib.TurningHolder.from_model(model),
                          seat=camlib.TurningSeat(0, 0), insert_thickness_mm=3,
                          insert_clearance_deg=7)
tool.validate()   # the meshes, the placement and the insert cross-check
```

- **The engine takes a mesh, never STEP.** `TurningToolModel(body=,
  placement=, axial_resolution_mm=, insert_check=)`: `body` is a
  `SurfaceMesh` (the input type of parts) in the model's own coordinates.
  `camlib.cadquery.tool_body_from_step` (and `tool_body_from_shape` for
  CadQuery solids) reads the file with CadQuery/OpenCascade and tessellates
  each solid within `max_error_mm`; a mesh from any other kernel works the
  same way.
- **What the model is.** `body` is the tool away from the cut: holder, bar,
  shim, clamp, coolant block, without the insert. The insert stays the
  declared one (ISO code, outline or blade, with its thickness, clearance
  and seat): its exact outline is what cuts, and a mesh known only to its
  error cannot certify a contact at the cutting edge more closely than that
  error. Before any move, its body enclosure must exclude the declared
  insert's nose centre on the cutting face. A complete insert fused into
  the body is refused by name: split it in CAD and name its solids in
  `insert_solids`. This is an enclosure conflict, not automatic recognition
  or subtraction of CAD features; for a separate body check its placement
  or refine `axial_resolution_mm`. The ordinary stock check still refuses
  other non-cutting body contact.
- **Placing a model.** A maker's model has its origin and axes anywhere, so
  the placement is declared and nothing is assumed or fitted:
  `TurningModelPlacement(nose_center_mm=, x_axis=, z_axis=)` gives the
  model point that is the nose centre on the cutting face (a drill: its tip
  on the axis) and the model's unit directions of the lathe's +X (radial,
  away from the spindle axis on the tool's side) and +Z, as the tool is
  mounted. Y completes the right-handed frame (Y = Z x X): the cutting face
  looks toward +Y. A frame given at the theoretical tip (the sharp corner
  the offsets are touched off with) is one nose radius from the nose centre
  along X and along Z. A left-hand or boring tool is placed as it really
  sits: no mirroring is applied to a model.
- **The cross-check.** A model placed wrongly is checked in the wrong
  place. Where the model has the insert (`insert_solids`, or
  `TurningModelInsertCheck(insert=mesh, ...)`), its cutting corner must
  agree with the declared insert's body, both measured the same way within
  `corner_region_mm` of the nose centre along X and Z (at least two nose
  radii; small enough that only the insert is in it), on the declared
  insert's cutting face as its seat tilts it (so the model must be drawn
  on its seat, and the comparison does not depend on the insert's thickness
  or clearance below the face):
  - the nose radius, from three supports across the nose arc, within
    `nose_radius_tolerance_mm`;
  - the direction of each straight edge at the corner, from the model's
    reach across the edge at two stations along it, within
    `edge_angle_tolerance_deg`;
  - the position of the corner, from its reach in every direction in which
    the declared corner is outermost, along the cutting face and raised 45
    degrees from it (the centre height), within `position_tolerance_mm`.

  A model outside one is refused before any move, with what was measured
  ("its model's cutting corner is 0.5000 mm beyond the declared insert's
  toward (X ..., Y ..., Z ...)"): it is misplaced or a different insert,
  and camlib does not align it. The tolerances have no defaults and must
  cover the insert mesh's own error. A model without its insert cannot be
  compared: `without_insert_reason=` (`TurningModelWithoutInsert(reason=)`)
  states where its placement comes from, and the check is then the
  caller's.
  The engine compares the projection of the model's triangles with the
  declared insert pieces in both directions. It checks whole triangles across
  piece boundaries, including the sides of notches and projected openings.
  It refuses a discrepancy outside the allowance or a comparison it cannot
  certify. Relief hidden behind the projected surface still needs the separate
  assembly collision check.
  Its allowance propagates the same
  declared position and edge-angle bounds to the full insert's extent
  (`position_tolerance_mm + 2 R sin(edge_angle_tolerance_deg / 2)`). Nothing
  is fitted. Round inserts need no straight edges; a sharp corner uses the
  whole declared body to locate its cutting-face plane before the same
  corner/radius/position checks.
- **The errors a model adds**, all on the safe side (the checked body
  contains the real one; a tight fit may be refused, never passed):
  - `surface_error_mm`: every point of the real surface lies within it of
    the mesh. The body is grown by a cube of that half-size, so it reaches
    up to that much farther along X, Y and Z (up to √3 times it at a
    corner).
  - `axial_resolution_mm`: the body is checked in slices across Z of this
    width. In a bore each slice is as large across as the body gets
    anywhere in it (its convex section, which loses nothing: only the
    largest radius can meet a bore wall); outside, each slice is the convex
    hull of its projection on XZ. The body is over-estimated along Z by
    less than one slice (inside), or by the hollows of its underside within
    one slice (outside). A neck, a relief behind the head or a block far
    along the bar stay as they are: the model is not replaced by its hull.
  - The mesh must be a closed surface. Faces tessellated separately need
    not share vertices: an edge with no face on its other side within
    twice the mesh's error is refused as open; camlib does not repair it.
    A triangle with zero area before or after placement is refused by its zero-based
    index, for body and insert models alike. Repair or export that facet
    again; it is never silently dropped. No area tolerance is added.
    Seam mating is continuous: each sub-edge's two endpoints must lie in
    one reverse edge's radius-`2 surface_error_mm` capsule, whose convexity
    proves the whole sub-edge covered. Isolated samples never certify a
    seam. Unresolved floating-point or excessively fragmented cases refuse
    and need a watertight re-export.
  - The stated error is the caller's: `export_surface_mesh` bounds it for
    planar, analytic and B-spline faces and refuses surfaces it cannot bound.
  - Optional `max_hull_error_mm` opts into bounded slice hulls. The engine
    retains at most 32 original hull vertices, computes the largest distance
    of the original hull to that inner polygon, and grows it by a square
    that contains that distance's disk. The result contains the exact hull
    and adds at most the declared outward error (independently of the
    existing axial enclosure); its mesh error is grown on top. The final
    section has at most 36 vertices, or 72 per prism. A budget too small
    refuses; omit it to retain exact hulls. Bounds include this additional
    error, operation reports record `max_model_hull_error_mm`, and the
    option/mesh remain in saved runs. All prisms and collision checks stay.

    Measure this tradeoff with the Release driver using
    `python bench/model_bodies.py --output /path/to/result.json --repeat 3`.
    It builds the public-API `model-body-cost` example in Release, uses the
    existing bore with an explicit 0.015 mm pass depth (hundreds of moves), runs
    controls sequentially on the same host and requires identical motions
    and stock. Input decoding is outside the native timer; cold native
    planning includes reduction, while warm complete plans measure the
    per-move work with every check. Short streamed runs mix delivery/startup
    into operation timings and are not a native per-move measurement.
    Results describe those inputs and that host, not a timing guarantee.
- The checks run on the slices, not the triangles. A model is reduced once
  (and kept: a run asks for a tool's body at every operation); consecutive
  slices of one section are one prism, so a straight bar is a single piece
  however many triangles run along it. A move's work then grows with the
  prisms' vertices: the facets round each distinct section. A coarser
  `axial_resolution_mm` or tessellation gives fewer.
