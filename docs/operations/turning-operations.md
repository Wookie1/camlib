# Turning operations

[All operations](../operations.md) · [the setup they run in](turning.md) · [their tools](turning-tools.md)

| Operation | Use it for |
| --- | --- |
| [`TurnFace`](#facing-turnface) | the front face |
| [`TurnRough`](#roughing-turnrough) | the outside, in axial passes |
| [`TurnFinish`](#finishing-turnfinish) | the outside profile |
| [`TurnBoreRough`, `TurnBoreFinish`](#boring-turnborerough-turnborefinish) | a bore that is already open |
| [`TurnDrill`](#drilling-on-the-axis-turndrill) | a hole on the axis |
| [`TurnGroove`, `TurnPartOff`](#grooving-and-parting-off-turngroove-turnpartoff) | outside and inside grooves, parting off |
| [`TurnFaceGroove`](#face-grooving-turnfacegroove) | a ring in the front face |
| [`TurnThread`](#threading-turnthread) | outside and inside threads |

## Facing: `TurnFace`

`TurnFace(z_mm, stepdown_mm)` divides the facing allowance into equal rough
passes within the specified maximum depth. To reserve stock for a finishing
pass, supply both `finish_depth_mm` and `finish_feed_mm_rev`. The final radial
cut uses that feed and the insert withdraws axially off the finished face.
With constant surface speed, feed per revolution maintains the declared pitch
as the spindle reaches its RPM limit. The operation uses the setup's existing
spindle limit throughout. See [Haas lathe G72 and G70](https://www.haascnc.com/service/codes-settings.type=gcode.machine=lathe.value=G72.html).

## Roughing: `TurnRough`

`TurnRough(depth_of_cut_mm, allowance_mm, retract_mm)`: axial passes (G71
type I; type II behind a larger front, below), each ending where the part
plus allowance is reached, retracting
at 45 degrees. Besides the depth-of-cut steps there is a pass at every
diameter of the profile, so each one is left at the allowance (never up
to a depth of cut more). A diameter's own pass runs along it and ends
where the profile leaves it: at a shoulder, or at the start of a taper
or of a fillet tangent to the diameter. A taper is therefore left in
steps, each pass ending on the taper plus the nose radius and the
allowance ("Each roughing pass is stopped before it intersects the
programmed tool path allowing for both roughing and finishing
allowances": Haas lathe, "G71 O.D./I.D. Stock Removal Cycle", Type I
details, in Haas Lathe Programming Manual, Haas Factory Outlet, rev.
12/2024, p. 32); `TurnFinish` takes the steps off.

### Behind a larger front

Behind a front larger than what follows (a barrel tapered toward the
chuck, a hollow or a falling taper behind a collar), a pass stopped by
the front goes on as a stock removal cycle of type II does ("after each
pass along the Z axis, the tool will follow the path defined by PQ": the
same manual, Type II, p. 32): at feed along the part plus allowance and
the nose radius, over the front and down its far side to the pass's
level, then along that level toward the chuck until the profile rises
above it again (over which it goes the same way) or the operation's end.
It then retracts at 45 degrees and goes out to the safe radius before
returning to where the passes start. No rapid enters the material behind
the front, and each pass removes at most a depth of cut there: the stretch
above the previous pass was taken by that pass's own way down. Passes that
meet no such front (a profile that does not get smaller toward the chuck)
are planned exactly as before.

### How steeply the tool follows the profile down

How steeply the tool follows the profile down comes from its insert as
declared (its outline and body on the centre plane): the side trailing
the nose must stay above the part (an ISO insert's trailing edge, at 180
degrees less the approach and included angles: 5 degrees for an 80 degree
insert on a 95 degree holder, 52 for a 35 degree one on 93); rising, the
side leading it. A pass goes over a front only where the tool can follow
all of it down to the pass. Where the far side is steeper (a chamfer or
a thread relief falling toward the chuck faster than the insert trails,
and always a wall facing the chuck, as behind a collar), no pass goes
over it: planning one would cut into the part. The passes stop at the
front as type I passes do, and what lies behind it below the front's top
is left, for a sharper insert (a finishing pass with a 35 degree one, a
second rough), a groove or the part's other chucking. It is reported in
`left_for_another_tool_z_mm` (#458), not with the profile outside the
operation's stretch: another chucking does not reach a groove either.

### A dip the insert cannot follow

A dip on the way down that the insert cannot follow (a round or narrow
groove in a taper behind the front) does not stop the pass (#463). Its
steep wall is bridged as `TurnFinish` bridges it: from where the path
starts falling too steeply, along the line falling at the insert's limit
to where the dip's far wall comes back up to that line (and, mirrored,
for a far wall rising more steeply than the leading side allows). The
pass follows that bridge and goes on down the profile behind the dip, so
only the dip is left; the profile under the bridge is reported in
`left_for_another_tool_z_mm`, for a grooving tool. A bridge is made only
over a dip: where the line comes down on a stretch that does not rise
(a step down to a smaller diameter, a steep taper ending on one) or on
nothing, the steep stretch is a descent the insert cannot follow, and
the pass stops at the front as above. A pass is planned along a bridge
only when the plain path stops it; every other pass is planned as before.
And only when every one of its moves passes the move checks (#466): a
pass along a bridge that the checks would refuse anywhere (behind a
front-facing shoulder, the insert's body under its trailing side can
meet the stock its own descent at the insert's limit left) is planned on
the plain path instead, exactly as before #463, and what lies behind the
rise it stops at is reported in `left_for_another_tool_z_mm`.
The passes start from the stock in hand over the stretch, not from the
bar it was cut from, and a pass that would leave the stock as it is (one
stopped in front of the faced end, or over what an earlier operation
turned down) is not made (#468). Along a pass too (#50): where material
stands above a pass only further back, as on a stepped, cast or forged
blank (`TurnStockSpec(sections=...)`) or behind a front an earlier
operation turned down, the tool goes at rapid, at the pass's level, to
a clearance in front of that material and feeds from there, where every
check passes that rapid (else it feeds from where the passes start). So
a near-net blank is roughed without feeding through air: measured on the
stepped shaft from a blank 2 mm over size (`lathe-shaft-near-net`). Behind a rise no pass gets over, the
report lists the stretches where the profile lies below the rise's top,
each from the profile's corner where it falls to the one where it is
back; a diameter running on at the top's own level is turned by the
passes at that level and is not listed.

## Finishing: `TurnFinish`

`TurnFinish(allowance_mm)`: the profile from the front face, the nose
center a nose radius (plus allowance) outside it: rounded at convex
corners, trimmed at concave ones. Tangent offset segments share one
represented endpoint, so rounding at their join does not introduce a tiny
connecting move (#242). A feature too small for the nose (a step lower
than the nose radius plus allowance, a groove narrower than twice it, a
fillet tighter than it) is passed over (#467): the nose center keeps to
the boundary of where it can be (the same offsets and corner arcs, cut
where they cross), and the stretch of the profile between the two points
the nose touches on either side of the feature is reported in
`left_for_another_tool_z_mm`. `TurnRough`, `TurnBoreRough` and
`TurnBoreFinish` take the same path and report the same stretch. Only a
profile whose own ends have no room for the nose is refused. Where the
insert cannot follow that path (#458), it is
bridged: where the path falls toward the chuck more steeply than the
insert trails its nose (180 degrees less the approach and included
angles for an ISO insert: 5 degrees for an 80 degree insert on a 95
degree holder, 32 for a 55 degree one on 93), or rises more steeply than
it leads, the nose centre leaves it along the line at that steepest
angle, from where the path first becomes too steep, and comes down on
it again where the path meets that line (the falling line from in front
and the rising one from behind meeting where they cross). The angles
are those `TurnRough` goes over a front with, derived from the insert
and its body as the move checks model them: across such a line the nose
is the insert's lowest point, so a nose centre on or above every such
line drawn from the path keeps the whole insert out of the part. Each
bridge is laid a little shallower than that angle (#526): the program
states its ends to within the setup's `tolerance_mm` on each axis, which
can turn a bridge of length L by up to asin(2 √2 tolerance / L), so it is
planned that much shallower and its posted words never describe a steeper
descent (or climb) than the insert follows; planned at exactly the angle,
a bridge rounded a hair steeper was refused in the posted program's
replay for the insert's back. With a 1 µm tolerance that is under 0.02
degrees for a bridge 10 mm long; it leaves a little more of the profile
under the bridge, reported as the rest. Where no such angle above the
axis exists (a bridge no longer than 2 √2 tolerance, or an insert that
follows less than that turn), the bridge runs parallel to the axis: its
ends have the same radius, posted as the same word. A straight stretch
of the path that itself falls (or climbs) at the insert's angle (below a
right angle) counts as too steep (#541): followed, its posted words could describe a descent
a hair steeper, which the replay refused for the insert's back just as
#526's bridge; it is bridged from its start, shallower than itself, and
the profile under it (a few micrometres of the stretch) is reported as
the rest. Measured for `TurnRough`'s bridges over a groove (#463, laid at
exactly the angle): the replay takes them, rounded so, and they are
planned as before. That
takes the posted words to be within the setup's tolerance, as the
posted program's replay does where it refuses a move for the control's
resolution ("use more decimals"). The
bridge never passes below the path, and every move is still checked,
with no tolerance relaxed. A groove, an undercut or a wall facing the
chuck under a bridge is left: the report lists the profile's z ranges
under the bridges in `left_for_another_tool_z_mm` (ascending, joined),
for a sharper insert or a grooving tool; another chucking would not
reach them either, so they are not in `left_for_another_setup_z_mm`.
For an outside insert on a tilted seat, a closed relief that still holds
stock above its target can be crossed at the land radius. The finisher
resumes the profile at its first intersection with that axial line,
including the wall of a following shoulder. The report names those
intervals in `solid_reliefs_crossed_z_mm`. An already-cleared groove
keeps the original angled path. Both paths undergo the same insert,
holder, stock and chuck checks.
A path the insert follows wholly is planned exactly as before.
Arcs of that path are planned as arcs and posted as one G2/G3
block each (G18): the profile's own arcs, offset by the nose radius (a
fillet of radius R is followed at R - nose radius, a ball end or convex
radius at R + nose radius), and the nose rolling round each sharp convex
corner. The program's point (the imaginary tip) is the nose center moved
by a fixed offset, so its arcs have the same radius and sweep. An arc move
is checked like the chords it replaces: in pieces within a quarter of the
setup tolerance of the arc, each piece's insert, holder and body against
the part, the chuck and the stock left by the pieces before it, and the
stock is bounded on both sides of the arc. These stay chords within a
quarter of the tolerance, as lines: an arc flatter than that over its
whole length, an arc crossing the end of the cut (the chuck clearance, or
`z_end_mm` in a bore), and any arc followed with a grooving blade.
Roughing passes are straight and unchanged. `compensation="wear"` (also on `TurnBoreFinish`) posts the same
path with tool-nose radius compensation on (G42 outside, G41 inside,
cutting toward the chuck), turned on over the straight entry and off
over the retract, so the control applies only the wear in its offset's
nose radius (tip direction from the offset).
The path's exit is a feed move along X, never a rapid: one `clearance_mm`
off the last diameter, or, where the path ends against stock that still
stands there (the wall roughing leaves at `z_to_mm`, or at the chuck
clearance, when the bar is well over the finished diameter), on up that
wall to the safe radius (`clearance_mm` above the stock's outer radius),
as one block. Only then does the tool rapid away. A finishing contour
leaves the work in its own last block at feed, and the rapid comes after
it: the control runs the ending (Q) block of the contour and then rapids
back to the start position, and that block is the one whose X may pass
the start position's (Haas lathe, "G70 Finishing Cycle" and "G71
O.D./I.D. Stock Removal Cycle", in Haas Lathe Programming Manual, Haas
Factory Outlet, rev. 12/2024, pp. 30-32). The feed out is checked as a
cut (it may skim the wall); no rapid runs along the wall. Which of the
two it is, is decided by the rapid check itself: the feed goes on to the
safe radius exactly where a rapid from one clearance out would be refused
for touching the stock.

### The feed for a finish wanted

`TurnFinish.for_roughness(id, tool, peak_to_valley_um, rpm=...)` and
`TurnBoreFinish.for_roughness(id, tool, z_end_mm, peak_to_valley_um,
rpm=...)` make the operation with its feed worked out, and
`camlib.turning.finishing_feed_mm_rev(nose_radius_mm, peak_to_valley_um)`
gives the feed alone. `tool` is the `TurningTool` itself: its nose radius
sets the feed. A round nose of radius r fed f every revolution leaves a
row of arcs of that radius f apart, which meet in ridges
r − sqrt(r² − (f/2)²) above their lowest points: the surface's theoretical
peak-to-valley height, by geometry alone. The feed is that solved for f,
2 sqrt(h (2r − h)) (for a small h, the usual sqrt(8 r h)): the largest
feed whose ridges are no higher than asked. With a 0.8 mm nose, 3.2 µm
gives 0.143 mm/rev and 1.6 µm gives 0.101 mm/rev. `feed_limit_mm_rev` caps
it (an insert's chip breaker has its own range). Material, wear, vibration
and a wiper flat are not in the rule: a measured finish is the judge, and
this the starting feed.

## Boring: `TurnBoreRough`, `TurnBoreFinish`

`TurnBoreRough(z_end_mm, depth_of_cut_mm=1.5, allowance_mm=0.2,
retract_mm=0.5)`: inside roughing with a boring tool: axial passes opening
the hole already there (stock bore or drilled) by at most the depth of
cut, with a pass at every bore diameter, each from the front to where the
bore less the allowance is reached or `z_end_mm`, retracting at 45 degrees
toward the axis. As outside, a bore diameter's own pass ends where the
bore leaves that diameter (a step, or the start of a taper or fillet).
`TurnBoreFinish(z_end_mm, allowance_mm=0)`: along the
bore from the front face to `z_end_mm` (arcs as arcs, like `TurnFinish`),
then out at 45 degrees and along the axis, backed off the wall by
`clearance_mm`. Where the bar has less room than that in the bore (its far
side would meet the opposite wall: a bore just above the bar's smallest
bore, #493), it backs off to the middle of the room it has instead (half
the largest back-off the move checks admit for that exit and the way
out), and the moves are checked as every move is. The operation's report
then has `exit_back_off`: the back-off used (`back_off_mm`), the
clearance asked (`clearance_mm`), the room found (`room_mm`) and why
(`reason`); with the full clearance it has none. Where the insert cannot follow
the bore (#475: a relief groove behind an internal thread, an undercut,
any stretch that opens out toward the chuck more steeply than the insert
trails its nose, or closes in more steeply than it leads), the path is
bridged as `TurnFinish` bridges an outside profile (#458): the nose
leaves the wall along the steepest line the insert follows (less the turn
the posted words' rounding could give it, as `TurnFinish`'s, #526; a straight stretch that itself opens out at exactly that angle is bridged too, #541) and
comes back to the bore where that line meets it, never outside the path. The angles
are the insert's own, with its body below the cutting face taken as the
move checks take it in a bore (its radial image). The bore under a bridge
is left for another tool (a grooving tool) and listed in
`left_for_another_tool_z_mm`; a bore the insert follows wholly is planned
as before. The planner keeps the original bore path when the installed
tool passes the move checks along it. The report includes only the portion of a relief reached
before `z_end_mm`. Every move still passes the insert and holder checks.

### A boring bar's depth of cut: `BarDepthOfCut`

`BarDepthOfCut(((overhang_ratio,
depth_of_cut_mm), ...))` is the bar's own model, as its maker or the shop's
record gives it: up to each overhang, in bar diameters, the deepest cut it
takes (ratios rising, depths not). `TurnBoreRough.for_bar(id, tool,
z_end_mm, model, ...)` makes the roughing with its depth of cut held to
it: `tool` is the boring tool itself, and its overhang is its round
`TurningBar`'s length (`z_mm`) over its diameter. With no `depth_of_cut_mm`
it cuts as deep as the model allows there; a depth given is kept, and
refused with both numbers where it is deeper. A bar hanging out past the
model's last overhang has no depth declared and is refused. camlib assumes
no bar data: a long bar chatters at a depth a short one takes, and only
the bar's own table says where.

## Drilling on the axis: `TurnDrill`

`TurnDrill(depth_z_mm, peck_mm=None)`: a `DrillInsert(diameter_mm,
point_angle_deg, flute_length_mm)` tool on the axis, its tip to
`depth_z_mm`, in full-retract pecks if set (back in to just above the last
depth; the first peck counts from the face in hand on the axis, #468).
The point and body stay inside the `bore`, the holder clear of the
stock; the stock's hole (inner bounds, cone at the bottom) is updated.
Use `peck_schedule=PeckSchedule(first_mm, decrement_mm, minimum_mm)` for
progressively shorter pecks with a declared minimum. Both modes normally
withdraw to clearance between pecks. If the setup's ordinary flood-on command
supplies coolant through the drill, declare `through_tool_flood=True` and
`chip_break_lift_mm` to withdraw by that distance between cuts. The final
retract always clears the hole. Select these depths for the installed drill,
material and coolant delivery. Each peck is written as checked motion.
See the [Haas lathe G83 cycle](https://www.haascnc.com/service/codes-settings.type=gcode.machine=lathe.value=G83.html)
and [Haas high-speed peck guidance](https://www.haascnc.com/reference-container/haas-tooling-references/PLP/High-Speed_Peck_Drilling_banner/High-Speed_Peck_Drilling.html).
`TurnDrill.conical_spot(id, tool, face_z_mm, diameter_mm, feed_mm_rev=..., rpm=...)`
sets the tip depth from the included point angle. The planner checks that
depth and diameter against the drill installed in the job. This geometry
applies to a single cone, including a spot drill. A pilot plus countersink
requires a tool model that represents both cutting surfaces.

## Grooving and parting off: `TurnGroove`, `TurnPartOff`

`TurnGroove(z_from_mm, z_to_mm, bottom_radius_mm, peck_mm=None,
overlap_mm=0.2)`: plunges of a `GrooveInsert` tool across a groove that is
in the profile (internal grooves with a `side="inner"` tool: in the
`bore`, plunging outward from inside the open hole, entered and left
along the axis); `TurnPartOff(z_mm)`: the blade's +z side at the part's back
face, plunged to the axis (the blade must be deeper than the stock radius;
the holder is checked). A blade is held to its declared depth (#491): the
`depth_mm` of its `GrooveInsert` (or `FaceGrooveInsert`) is how deep it
reaches below the walls it cuts, measured from its tip at the bottom of
each plunge to the highest stock in hand over the blade's width and in the
stock bins touching it on both sides (for a face groove, the face in hand
beside it; inside a bore, the bore beside it). A grooving, parting or face
grooving operation with a plunge deeper than that is refused before any
move, naming the depth asked and the blade's; parting off counts to the
blade's tip, a nose radius past the axis. This holds whatever holder is
declared: `TurningHolder.rectangle` for a blade is as wide as the blade
and follows it down its own groove, so it bounds nothing. A rapid back
out along the plunge it just made is
clear by construction. A full-radius blade (`GrooveInsert` exactly two
nose radii wide, its front one round edge) is a blade like any other: a
round groove of its radius, `z_from_mm`..`z_to_mm` the arc's centre ±
that radius and `bottom_radius_mm` its lowest radius, is one plunge with
the nose on the arc. Its moves are lines, as every blade's are.
For a wide radial groove, `alternate_plunges=True` cuts the even-numbered
stations before removing the ribs between them. To machine the floor with
axial passes instead, declare the installed blade's allowable radial depth
for cuts toward +Z using `GrooveInsert(..., side_turn_depth_mm=...)` and
set `TurnGroove(..., side_turn_feed_mm_rev=...)`. Each layer starts with a
radial plunge at the operation's normal feed. The far wall is plunged first
so the axial cut ends in its open kerf. Each axial pass returns at
clearance. Both walls and the floor are checked against the declared profile.
[Sandvik Coromant Turning Handbook, external grooving](https://www.sandvik.coromant.com/api/publications/view?fileName=C-1020-18.pdf&url=92df68b7-b8c0-494d-b290-e27f540b5885.pdf#page=24).
With `finish_edges=True` each groove wall must meet its adjacent land
through a chamfer or a convex radius in the part profile (bore profile
for internal grooves). Once the channel is open, the corner on each
side of the blade follows that edge at the plunge feed. Rounded portions
use tangent segments on the open side, checked to half the setup
tolerance. The full blade and holder are checked on each move.
Each plunge (grooving and parting off) feeds from one `clearance_mm` over
the stock in hand under the blade, where a rapid down to there from over
the bar passes every rapid's checks (otherwise from over the bar, as
before), and its pecks count from that stock: none is fed in air above a
diameter an earlier operation turned (#468).
For a reduced parting feed near the axis, supply both `center_radius_mm`
(workpiece radius at the cutting edge) and `center_feed_mm_rev`. The latter
must be below the main parting feed. The tool retracts along its kerf after
the plunge and supports the existing chip-breaking pecks.
`back_chamfer=True` uses the blade's part-facing nose to cut the straight
chamfer at the back of the declared profile before separation. Its path
includes the installed nose radius and is checked against the part, stock,
blade reach and chuck.
[Sandvik Coromant, parting off](https://www.sandvik.coromant.com/en-us/knowledge/parting-and-grooving/parting-off).

## Face grooving: `TurnFaceGroove`

`TurnFaceGroove(inner_radius_mm, outer_radius_mm, bottom_z_mm,
peck_mm=None, overlap_mm=0.2)`: axial plunges of a
`FaceGrooveInsert(width_mm, depth_mm)` tool (blade pointing -z, its
reference the inner corner) across an annular groove in the front face.
The groove is declared on the setup, `TurningSetup(face_grooves=(FaceGroove(r_in,
r_out, bottom_z),))`, within the flat front face; below the face the blade
is checked to stay inside it and clear of the ring standing beside each
plunge (#252). The plunges go from the inner wall outward where that is
clear; where the blade's outer side would rub in the ring outside its
first plunge, from the outer wall inward, the usual practice ("Always
start at the largest diameter and work inward": Sandvik Coromant, [Face
grooving](https://www.sandvik.coromant.com/en-us/knowledge/parting-and-grooving/face-grooving));
and with a curved blade that fits neither end, from the largest plunge it
fits, inward and then outward. A groove with no plunge the blade's curve
can enter first is refused, with the least and greatest diameters it can.
The stock records the ring as removed
(`state.stock()["rings"]`; its radius bounds still count it as possible
material, which keeps other tools' checks conservative). Each plunge
feeds from one `clearance_mm` in front of the face in hand under the
blade (the bar's end may have been faced off), and its pecks count from
that face (#468).

## Threading: `TurnThread`

`TurnThread(z_start_mm, z_end_mm, major_radius_mm, pitch_mm, depth_mm,
passes=6, infeed_angle_deg=29.5, spring_passes=1)`: single-point threading
with a `ThreadInsert` tool, spindle-synchronized passes of constant chip
area. `infeed_angle_deg` is at most the thread's flank, half the insert's
profile angle (30 for a 60 degree insert): radial infeed (0), flank
infeed (the half angle) or modified flank infeed between them, which
threading-insert makers recommend 1 to 5 degrees less than the flank
(ISCAR, "General Thread" technical information, "Infeed Methods"). A
steeper infeed would put every pass but the last outside the finished
thread form, and is refused before any move, naming both angles (#490).
A thread deeper (`depth_mm`) than the insert's tooth forms, from its tip
to where its flanks end (`ThreadInsert` depth plus the nose), is refused
before any move too: its crests would stand against the insert's body.
The refusal gives both depths and, for a 60 degree insert, the form's
depth for that pitch (external 0.61343 P, ISO 965-1 and ASME B1.1;
internal 0.54127 P, ISO 68-1), so a depth typed as a diameter or a pitch
too coarse for the insert shows as such (#519).
`starts` (#54) cuts a multi-start thread: the lead is `pitch_mm` times
the starts, and each start's passes begin one pitch further out along Z.
A synchronized pass starts at the same spindle angle every time, so a
start one pitch (a share of the lead) further out cuts its groove that
share of a turn round from the last; `passes` and `spring_passes` are each
start's, and the approach is two leads long.
`alternate_flanks=True` (#54) steps the passes down the two flanks in
turn, by `infeed_angle_deg` (alternating flank infeed, for coarse pitches:
both edges of the insert wear alike; ISCAR's "Infeed Methods" lists it
with radial, flank and modified flank). A pass at depth `d` of a thread
`D` deep stands `(D - d) tan(infeed)` off the thread's center, on
alternate sides, which keeps it inside the finished form; the last pass
and the spring passes are on the center. With a radial infeed (0) there
is no flank to alternate, and it is refused.
`end_major_radius_mm` (#54) cuts a tapered thread: the major radius at
`z_end_mm`, with `major_radius_mm` the major radius at `z_start_mm`.
Every pass runs along the taper, `depth_mm` below it, and `pitch_mm`
stays along the axis (the synchronized feed is that pitch along the
move's own length). The taper is flatter than 45 degrees; steeper is a
scroll thread, which this operation does not cut. The checks are the
straight thread's, along the taper: the stock it must meet and the relief
it is allowed are taken in 64 lengths, each at the deepest the thread is
within it. Posting a tapered thread needs the dialect's
`thread_taper_lead` (see [posts](../posts.md)): controls read a tapered
move's lead word differently, and camlib assumes none.
The thread must start where the diameter starts (the passes run
through everything before it), and its run-out (depth × tan of half the
profile angle) must be free of shoulders. The stock keeps its crests (only
its solid bound moves to the root). The thread must cut the work (#492):
before any move, its deepest pass (outside, the root at `major_radius_mm
- depth_mm`; inside, the major radius) is held against the stock in hand
over `z_end_mm`..`z_start_mm`. A thread that meets no stock there (a
major diameter above the turned diameter, an internal thread in a bore
already past it) is refused, naming its major diameter, the diameter its
deepest pass reaches and the stock's. Where it meets the stock over only
part of its length, the report lists the stretches it does not cut in
`thread_uncut_z_mm` (a relief groove it runs out into, a diameter turned
below its root). With a boring-side tool
(`side="inner"`) the thread is internal: the `bore` is its minor
diameter, the passes cut out to `major_radius_mm`, pull out toward the
axis and leave along it inside the crests; a blind bore needs room past
`z_end_mm` for the run-out. The post writes `G33 Z… K<lead>` (LinuxCNC)
or `G32 Z… F<lead>` where the dialect declares `thread_synchronized` and
`thread_lead_word`.
