# Turning

[All operations](../operations.md) · a lathe job is an ordinary `Setup` with `turning=TurningSetup(...)`.
This page is the setup, its checks and its program. The rest:

- [Turning operations](turning-operations.md): facing, roughing, finishing, boring, grooving, threading, drilling.
- [Turning tools](turning-tools.md): inserts, holders, boring bars, seats, size tolerance, models.
- [Lathe tool changes](turning-tool-changes.md): what the machine does at a `T` word.
- [Second chucking](second-chucking.md): turning a part end for end.
- [Mill-turn](../mill-turn.md): live tools and a C axis on the same stock.

## Coordinates

Lathe coordinates: x is the radius from the spindle axis, z runs along it.
Programs move each tool's imaginary tip (`controlled_point="tip"`, the
default): the nose center one nose radius toward the diameter (toward the
axis outside, away from it in a bore) and toward the face it cuts toward
(-z for right-hand tools; threading inserts on their center line). That is
the point offsets touched off on a diameter and a face measure, so a finish
along a diameter is posted at that diameter. `controlled_point="nose_center"`
posts the nose center instead. The start position `initial_position_mm`
(radius, 0, z) names the controlled point: the first tool's starts there,
and each later tool's too unless the setup declares another tool change
(see [Lathe tool changes](turning-tool-changes.md)).
The part is its half-section `profile`: points `(radius, z, bulge)` from the
front face (on the axis) toward the chuck; the bulge is tan(sweep/4) of the
arc to the next point (positive: G3). A part with a hole also declares its
`bore`: the hole's half-section `(radius, z, bulge)` from the front face to
its deepest point (a drill point included). Drills and boring tools are
checked to stay inside it, on both sides of the axis.

## A lathe setup

A lathe setup is an ordinary `camlib.Setup` whose stock is a
`TurnStockSpec`, tools `TurnToolSetting`, operations the `Turn*` operations,
with its turning definition in `turning=camlib.TurningSetup(...)`. It runs,
plays back, posts and exports like any other setup: each operation is planned
when the run reaches it, every move is checked as it is planned and streamed
with the exact stock change it makes (`Simulation`, `RecordedRun`/`Player`,
`Job.post`, `Job.post_nc`, `run.export`).

```python
# Every tool value is stated: an ISO 1832 insert on an ISO 5608 holder style,
# and camlib's rectangular holder (or your holder's outline), with its body
# off the centre plane: the shank's height (25 mm below the cutting face, its
# clamp 3 mm above) and the seat's rake and inclination from the holder's
# catalogue page (-6/-6 for a typical negative P-clamp holder: check yours).
insert = camlib.TurningInsert.iso_code("CNMG120408", holder="PCLNR2525M12")  # style L: 95 degrees
holder = camlib.TurningHolder.rectangle(insert=insert, nose_radius_mm=insert.nose_radius_mm, side="outer",
                                        width_mm=25, length_mm=150, offset_mm=0, y_mm=(-25, 3))
tool = camlib.TurningTool("cnmg", insert=insert, side="outer", hand="right", holder=holder,
                          seat=camlib.TurningSeat(rake_deg=-6, inclination_deg=-6))
lathe = camlib.Setup(
    "lathe",
    stock=camlib.TurnStockSpec(z_min_mm=-60, z_max_mm=2, outer_radius_mm=20),
    tools=(camlib.TurnToolSetting(tool, number=1, offset=1),),
    # Feeds per revolution and speeds have no defaults: set them for the insert.
    operations=(camlib.TurnFace("face", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("rough", "cnmg", depth_of_cut_mm=2, allowance_mm=0.3,
                                 feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200)),
    initial_position_mm=(30, 0, 20),
    turning=camlib.TurningSetup(
        profile=((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0)),
        chuck_z_mm=-50, clearance_mm=2, tolerance_mm=1e-3))
job = camlib.Job("shaft", "1", (lathe,))
with job.record("lathe", rapid_mm_min=6000) as run:   # playback: Player(run)
    run.wait()
program = job.post_nc("lathe", machine=machine)        # checked NC text
```

## The part and its stock

The part must lie within the stock: a setup whose part reaches in front of
the stock's end, behind its chuck-side end, or to a radius the stock does
not have anywhere along its length is refused before any move, with the
values (`the part reaches radius 15 between z -40 and z -39.75, more than
the stock's radius 12 there`). Stock that is not a bar (sections, or what an
earlier chucking left) is compared stretch by stretch, with the setup's
`tolerance_mm`. Inside likewise: over the length of the part's `bore`, a
bore certainly smaller than the hole the stock already has there (a tube
whose hole is larger than the part's bore) is refused before any move (`the
part's bore is radius 12.5 between z -30 and z -29.75, but the stock already
has a hole of radius 14 there`): no cut fills it. Where the part is solid
on the axis, so is the stock to be (#483): a part with no `bore` has no hole
open at its front face, and a `bore` that ends on the axis in front of the
back face (a drill point, a flat or round bottom) is a blind hole, solid
behind its deepest point. A stock hole certainly open just behind the front
face, or just behind that deepest point, more than `tolerance_mm` across
where the part is solid, is refused before any move (`the part declares no
bore, so it is solid across the axis behind its front face (z 0) out to
radius 20, but the stock already has a hole of radius 5 between z -0.25 and
z 0`). Only that is certain: the one hole a setup cannot declare, one bored
from the part's other end (`turning_section(...).back_bore`, turned in the
chucking that holds this end), opens at the back face and ends behind solid
material, so stock carrying such a hole (a second chucking after the hole
was bored) is not refused for it. A `bore` whose last point is off the axis
in front of the back face does not say what lies behind that point; the
stock is not compared there (the tools' checks still treat it as closed).

A `bore` whose deepest point is on the part's back face (within the setup's
`tolerance_mm`) goes through the part: past it there is no part, so a
boring bar or a drill may run out through the back face into the stock that
is parted off (a through bore bored to `z_end_mm` at the back face). A bore
that ends in front of the back face is a blind hole, solid past its bottom.

An outside operation (`TurnFace`, `TurnRough`, `TurnFinish`) with a boring
tool (`side="inner"`) is refused by name before any move: the bar cuts only
inside a bore (`TurnBoreRough`, `TurnBoreFinish`).

## The profile from CAD

From CAD: `camlib.cadquery.turning_section(solid)` returns the `profile` and
`bore` of a solid turned about its Z axis (front face toward +Z), lines and
arcs kept exact. It refuses a solid that is not a solid of revolution (its
volume differs from the half-section revolved: flats, cross holes, keyways),
closed voids, chambers on the axis open to neither end, undercuts and
other curve types. Rectangular grooves in the front face come back as
`s.face_grooves` (`TurningSetup.from_section(s, ...)` takes all three). A
hole in the chuck-side end, which this side cannot turn, comes back as
`s.back_bore` ([second chucking](second-chucking.md)).

```python
s = camlib.cadquery.turning_section(part.val())
turning = camlib.TurningSetup.from_section(s, chuck_z_mm=-50, clearance_mm=2, tolerance_mm=1e-3)
```

## What is checked

On every move: the swept insert body against the part (a
tolerance of touching allowed), so a move along a profile the insert's
trailing edge cannot follow is refused (roughing and finishing plan no
such move: they go over or bridge it, and report what they leave); drills and boring tools inside the `bore` on both sides of the
axis; the holder (outline and bar, swept like the insert, in convex
pieces when it is not convex) against the part, its bore and the stock
left after the move; non-cutting insert segments that lead against the
stock; rapids
against the stock (inside tools: within the hole the stock certainly has
open); nothing past the chuck face. The turning stock (outer and inner
radius bounds per z bin) is updated by each cut and returned.

The turning stock is removed by everything the insert sweeps: its nose
exactly and its straight sides. Material may reach an insert only through
its cutting edges: a move whose back (non-cutting) side leads into stock is
refused, and stock beyond the edges' reach is left for the holder check, so
a depth of cut beyond the cutting edge is refused.

### Tolerance

A lathe setup's `tolerance_mm` is what every move may be into the part, the
posted program's moves included: `Job.post` reads the program back and checks
it with the same tolerance. When posting a turning setup, `PostedRun` passes
the setup's `tolerance_mm` as `setup_tolerance_mm` so arc word selection and
chord lowering are bounded by `min(machine.tolerance_mm, setup.tolerance_mm)`:
- an arc that has no consistent words within that bound is refused at posting
  (naming the arc, the setup's tolerance and the fixes), or lowered to checked
  line segments when `lowering=LoweringOptions(native_arcs=True)` is used;
- chord lowering caps `chord_tolerance_mm` to at most half that bound while
  still validating it against `machine.tolerance_mm / 2`;
- `machine.tolerance_mm` keeps its meaning for position matching, output
  comparison and other machine checks, and when `machine.tolerance_mm <=
  setup.tolerance_mm` the posted program is unchanged.

If plain word rounding at the control's decimals still pushes a move past the
setup's tolerance, the read-back check refuses it by name: use more decimals
if the controller accepts them, or raise the setup's `tolerance_mm`. A lathe
program has no Y words.

### Material left

Each operation's end report carries `material`, the stock
after it compared with the part (`state.material()` for any committed
stock; `PostedProgram.material` and `run.export(...)["material"]` for the
program's final stock). Gouges are excluded per move: every insert position
is checked against the part and bore as it is made (`gouge.proof`), so a
gouge stops planning or replay. Leftover material is compared per z bin of
the stock (its radius bounds against the part's radius range over the bin,
outside and in the bore; definite or possible) and per declared face groove
(its bottom corners keep the blade's nose radii). Leftover material is
reported, not refused: a sharp inside corner keeps the nose radius, a
roughing setup its allowance.

## Speeds and feeds

Each operation runs at `rpm` (G97), or at constant
surface speed with `surface_speed_m_min` (G96) and `rpm` as its spindle
limit (G50). Feeds are per minute (`feed_mm_rev × rpm`) unless the setup sets
`TurningSetup(feed_per_rev=True)` (G95), which constant surface speed needs. Each feed
move then carries the per-revolution feed times the highest spindle speed
along it (the move's least radius), which the program validator
recomputes. Threading and drilling run at a fixed rpm.

## Playback

Playback seeks to any point, within a move too: the stock shown partway
through a move is the planner's move kernel on that first part of the move,
from the stock at its start (as milling and thermal runs sweep the cutter to
that fraction). The stock is the per-z radius bounds of the outside and of
the bore, plus removed rings (`state.stock()`). `Job.post` replays the
posted program on the stock with the planner's own move kernel, so a posted
move is checked exactly like a planned one.

## Posting

A lathe setup posts (`job.post_nc`, `job.post`) with any `Machine` whose `planes` include `"xz"`: arcs
are written in G18. `GCodeDialect(x_diameter=True)` writes X as a diameter
(arc I stays a radius, as on FANUC and Centroid lathes); for LinuxCNC declare
`lathe_radius_mode="G8"` (radius X) with `with_commands`.
Arc direction follows the coordinates, not the picture: camlib's x is the
radius on the tool's side of the axis, and an arc turning from +Z toward +X
is `G3`, the other way `G2` (counterclockwise and clockwise seen from +Y of
a right-handed X, Y, Z: LinuxCNC G-code reference, G2/G3; FANUC operator's
manual, circular interpolation in the ZpXp plane). A front-turret machine
drawn with X downward shows the same arcs mirrored, with the same words.
Premise: the machine's X+ points from the spindle axis toward the tool; a
machine cutting at negative X is not modelled. Finishing a profile with arcs
therefore needs a machine with `arcs=True` and exactly writable arc words,
or an explicit `lowering=` choice ([Arcs that cannot be written
exactly](../posts.md#arcs-that-cannot-be-written-exactly)):
`LoweringOptions(native_arcs=True)` keeps the writable arcs and turns the
rest into checked line segments, `LoweringOptions()` every arc. A chord of
an arc round a convex feature passes inside the arc, toward the part, by up
to `chord_tolerance_mm` (0.0025), and the posted program's replay checks
the insert against the part with the setup's `tolerance_mm`: keep the chord
tolerance below it, or the lowered program is refused as cutting into the
part. The [Centroid CNC12 lathe post](../centroid-lathe-post.md)
is a complete controller example (diameter X, T0101, G96/G50, G99, G32), as
are the [FANUC lathe post](../fanuc-lathe-post.md) (G-code system A) and the
[Haas lathe post](../haas-lathe-post.md) (Next Generation Control).
