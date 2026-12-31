# Declared machine crash checking

`Machine.crash_model` is a `camlib.machine.MachineModel`. `PostedRun.export`
and `Job.post_nc` refuse output without it unless the caller explicitly passes
`accept={"unchecked_machine"}`. This acceptance is recorded in `accepted` and
`unchecked`, and the result's `machine` report states that no machine check ran.
Accepting `uncertain` does not accept a missing model or a definite collision.

`Job.post_nc` now uses the same actual decoded-output stock replay as `Job.post`.
Rounding that passes the post's geometric comparison can still cut into the
part; replay can refuse it. Material checks work through either export API.
The low-level `post_events`/`post_program` APIs are formatters with independent
intent checking. They have no stock or machine release gate and do not produce
a machine-clearance certificate.

As JSON, the model is the machine's `crash_model` in `Machine.to_dict()`, the
form the Rust post reads ([posts](posts.md#posting-without-python-rust-webassembly)).

## Declaration contract

Every `MachineModel` field is required. Physical values come from the owner,
machine builder and controller documentation; camlib supplies no machine.
All coordinates and geometry are in mm, including for inch NC output.
`version=1` and `units="mm"` identify the schema. See
`python/tests/test_machine.py` for complete **synthetic test** declarations of
a mill and a lathe, not dimensions suitable for a real machine.

| Input | Meaning |
| --- | --- |
| `id`, `revision`, `controller_reference` | Stable model identity and the manual/settings that establish its controller behavior |
| `process` | `milling` or `turning`; thermal equipment is refused |
| `axes` | Three `Axis(drive, min_mm, max_mm)`, XYZ machine-axis travel, limits included ([the travel rule](python.md#the-travel-rule)). Drive is `head`, `table` or `fixed`; a fixed axis has equal limits |
| `work_offset`, `work_to_machine` | Selected G54..G59.3 and the physical work-to-machine frame, matching the bound post definition. Work X/Y may rotate about upright Z; turning uses upright XZ. `Machine.frame` identifies the CAD/setup frame, not a second physical transform. With `kinematics` the part is placed by `Kinematics.part_to_machine` instead and any setup frame is accepted ([rotary joints](#rotary-joints)) |
| `kinematics`, `initial_rotary_deg` | Optional: the machine's rotary joints (`camlib.Kinematics`) and where they stand at the start (None: every one at its zero). Without them the model is written and checked as a three-axis one ([rotary joints](#rotary-joints)) |
| `work_error_min_mm`, `work_error_max_mm` | A common calibration interval around the declared work frame, enclosing zero. Stock, fixtures and commanded work coordinates share this error; it cancels in relative checks where appropriate. On a machine with rotary joints the part's share turns with the table; the axes' does only where the control turns the offset too ([multi-axis.md](multi-axis.md), 6.4). An axis at a machine position (the start, a tool change, `G53`) has none |
| `initial_axes_mm`, `initial_tool` | Actual expected initial machine-axis coordinates and preloaded tool ID, or explicit `None` for an empty spindle/turret station |
| `tools` | One `ToolCalibration` per program assembly: ID, H/edge register, `body_solids`, and ordered gauge-to-controlled-point XYZ bounds. Milling offsets are axial and contain the assembly gauge length. Lathe offsets are physical turret calibration, never the milling proxy's fake gauge geometry |
| `bodies` | `MachineBody(id, component, mount, solids, indexed_solids)` rigid convex unions. `Box` or closed outward-wound `ConvexMesh`; concave meshes must be decomposed by the caller. Open, degenerate, inconsistent or nonconvex meshes are refused |
| `absent_components` | Explicit reason for each machine component not fitted. It cannot also have a body |
| `allowed_contacts` | Pairs of IDs with a reason, for mechanical joints or clamping. No implicit exclusions, including for co-moving bodies. Contact between `@tool` and `@stock` cannot be excluded; declared clamping contacts such as chuck/stock may be allowed. A `workpiece` body allowed to touch `@stock` (a vise jaw, a clamp) must meet the stock the setup starts from: one with no stock within `options.tolerance_mm` of its bounding box is a `fixture_grip` violation naming it, the stock beside it and what to change (#547). How much of its face must grip is the shop's number: declare it as `min_contact_mm2` on the contact (#561). Then the largest area of any face of the body over which the starting stock may have material within the tolerance (an upper bound on the grip, from the box, whole-cell upper bounds or a mesh stock's columns less their certainly empty stretches) must reach it. A body that certainly grips less is a `fixture_grip` violation naming both areas. Without it, any contact will do |
| `rapid_mode` | `linear`, or `axis_independent` for monotone independent-axis G0. The latter checks the entire endpoint XYZ box, and with rotary joints every combination of their angles too. Any possible collision is uncertain and refuses export. G1 feed traverses remain linear even if their source role is rapid |
| `tool_change_routes` | A `ToolChangeRoute` for every tool, including the first assignment: reference, absolute machine-axis waypoints before/after indexing, complete `index_envelopes`, and all body IDs those envelopes replace (including `@tool`) |
| `program_end_route_mm` | Absolute machine-axis waypoints for any controller-internal end/retract motion; an empty tuple explicitly declares none |
| `options` | Required numerical tolerance, spatial resolution, per-stage axis-test budget, finding cap (`max_findings`) and native `StockContactOptions`. A full list does not end the check: what it has already is counted in the report's `unlisted` (status, kind, bodies, route, `count`, first and last motion) and the first of anything else is still listed, so one collision met on a thousand moves hides no other. More different things than the cap end the check as incomplete. Exhaustion or cancellation means incomplete and uncertain, never clear |

A mount is `fixed` (machine zero frame), `head` (moving carrier zero-axis frame),
`table` (moving table zero-axis frame), or `workpiece` (setup-local coordinates,
transformed by `work_to_machine` and carried by table axes). Positive table
motion moves the work negatively relative to the head. All body pairs are
checked unless expressly allowed. Bodies can include fixtures, vise jaws,
clamps, protected targets and auxiliary equipment as well as machine castings.
Do not omit the target part or a fixture because it was not configured in the
older optional prism checker.

### Rotary joints

`MachineModel(..., kinematics=Kinematics(...))` declares the rotary joints: for
each the direction and a point of its axis, its side (work or head), travel and
rate ([the mathematics](multi-axis.md#2-kinematics)). What turns with a joint is
said by its mount:

| Mount | Turns with |
| --- | --- |
| `fixed`, `head`, `table` | Nothing: the frame, and the slides of either side |
| `RotaryMount("A")` | Joint A and every joint that carries it: a cradle, a platter or chuck, a swivelling head |
| `workpiece` | The last work side joint, with the stock: vise jaws, clamps, protected targets |
| the tool assembly | The last head side joint |

Bodies are given in machine coordinates with every joint, linear and rotary, at
zero; `workpiece` bodies in the **part's** coordinates, which
`Kinematics.part_to_machine` places on the machine at rotary zero, so one
declaration serves every setup. The gauge point at zero is
`Kinematics.gauge_mm`, and `ToolChangeRoute.index_envelopes` are declared
around it as the bodies are; they turn with what carries the tool. A machine
with a swivelling head usually mounts its `spindle_head` body with
`RotaryMount`.

```python
crash = MachineModel(
    ...,
    bodies=(
        MachineBody("ram", "spindle_head", "head", ram, {}),
        MachineBody("cradle", "auxiliary", RotaryMount("A"), cradle, {}),
        MachineBody("platter", "table", RotaryMount("C"), platter, {}),
        MachineBody("vise", "fixture", "workpiece", jaws, {}),
    ),
    kinematics=trunnion,  # the Kinematics the posting Machine has
    initial_rotary_deg=(0, 0),
)
```

The posting machine and the crash model must declare the same joints: a post
that turned the axes by another declaration would be checked against a machine
that does not exist. A route (`before_index_mm`, `program_end_route_mm`) moves
the linear axes only; the rotary joints stay where the program left them. A
lathe model (`process="turning"`) with a C joint also checks milling setups with
its live tools, and with its turret a whole mill-turn program
([the declared machine](mill-turn.md#the-declared-machine)). In its turning setups the work side joint is the spindle, and
bodies mounted on it are checked at every angle, since it turns.

Mills must declare a spindle/head, column, table and enclosure, or explicitly
explain each absence; spindle/head geometry is mandatory. Lathes must declare
or explicitly exclude turret, other tools, chuck, tailstock, quill, steady rest,
bed and enclosure; chuck geometry is mandatory. Turret and other-tool states
can vary with selection: `indexed_solids` maps **every** tool ID and the empty
state `""` to geometry, added to common `solids`. Put every changing body in
`replaces`. These bodies must be head-mounted. Include even an indexing body
that returns to the same final pose: its intermediate sweep still matters.

Waypoints contain three axis values; `None` retains that axis. Before-index
motion carries the old assembly; after-index motion carries the new one.
Index envelopes are a **caller-certified complete sweep**, including both tool
assemblies and all changing machine bodies. Endpoint containment is checked,
but does not prove that the intermediate indexing mechanism stays inside the
envelope. Camlib does not infer it from sampled rotary positions. The declared
route must finish at the independently decoded tool-change tip/gauge pose.

A waypoint puts its axis exactly there. An axis a route keeps, and every axis where
the route begins, stands where the program's last words put it: off by the work
offset's error, turned or not as 6.4 of [multi-axis.md](multi-axis.md) has it, and
by the length of the tool that was at work. That length still counts once the next
tool is in its place, until a block names the axis.

Milling tool/holder outer enclosures come from the existing `ToolAssembly`;
`body_solids` must be empty (a holder given as a model reaches the assembly as
its swept envelope: `camlib.tools.holder_sections_from_mesh`). Native turning
geometry shares the planner's hand,
seat, bore and controlled-point transforms: a turning tool is checked as the
convex solids it is made of, the insert with its clearance as its seat tilts it,
the holder's outline over its width and a bar, or each slice of a holder given as a
model ([Tool bodies from a model](operations/turning-tools.md#tool-bodies-from-a-model)). Each
solid encloses its piece and passes none of its faces by more than
`options.spatial_resolution_mm` (0.001 mm at the finest), so straight edges are where
they are and a nose or a round insert has a few planes round it. A drill is its half
section turned about the axis, and its chuck, drawn from the axis out, stands on both
sides of it. For curved face-grooving tools,
whose axisymmetric stock envelope does not locate the physical blade in 3D,
supply a complete tip-relative convex `body_solids` enclosure. Such custom
bodies are checked against stock conservatively too: their overlap cannot be
assumed to be permitted cutting contact. Controller wear compensation has no
declared physical displacement bound here and makes the check incomplete;
use computer compensation for a proven nominal path.

For a lathe whose carriage stays in place during indexing, a full machine check
requires measured `carriage_to_tip_mm` offsets and a complete declared route
for each tool. With only `tip_within_mm`, the tool-and-stock check can bound
the new tip's rapid back to the start. The machine model needs the carriage
position to sweep the turret and its other tools along that rapid, so this
combination is refused before posting, and so is a `machine_position` stated
only within a bound.

## What is checked

The model is copied into the post definition and its identity, saved with the
owned journal and checked again on reopening. The checker reads retained
**actual decoded controls and motions**, not source events or display meshes.
It owns a fresh native stock replay; wire deltas cannot grant geometric proof.

The initial pose, every line/arc/helix, rapid envelope, tool change and declared
end route are checked against machine-axis travel, all body pairs and evolving
stock. Cutting uses the existing milling or turning stock kernel; non-cutting
machine bodies must clear stock. Report findings name both bodies and the
motion ID/event index or controller route. For independent-axis envelopes, the
fraction is an enclosure parameter, not a reconstructed controller time. A
later incomplete phase preserves
any definite collision already found.

**Axis travel** is decided by [the travel rule](python.md#the-travel-rule),
the same one the planned-move check and the posted-program check use: the
travel is closed (a position on a limit is inside) and a decoded position is
exact. `options.tolerance_mm` plays no part in it. A decoded move's axis
position is known to the declared calibration interval (`work_error_*_mm` and
the tool's gauge-offset bounds), so it is an interval on each axis: `clear`
only if the whole interval is inside, a `violation` only if the whole interval
is beyond a limit, `uncertain` while it straddles one; the finding states the
interval and the limit. With no calibration interval a position is inside or
a violation, never uncertain. The initial position and route waypoints are
declared machine-axis positions: no interval, compared exactly. The interval
is between commanded work coordinates and the axes, so it enters an axis only
once a posted block commands it: an axis no block has commanded since the
start pose or a waypoint set it is still exactly there, at the start of every
move and along any move that does not command it. A mill homed on its limits
(X 0 of travel [0, 508], say) therefore starts its first moves inside. A block
commands an axis by writing its word, even one equal to the current position,
or by moving along it, but not by naming it as a parameter of an offset or
mode setting its decoder reads as moving nothing (the Haas and FANUC header's
`G52 X0 Y0 Z0`). A canned-cycle block (G81-G89 with the hole's X and Y) moves
no axis itself: the controller runs the cycle's moves from where the machine
stands, first to the hole at the initial level, so its words command their
axes from its first move on, as a move's own block does, and that move starts
exactly where the machine is (#496: a program whose first hole is a G81 or G83
straight from a home on the X minimum was refused as uncertain at X 0). The
exact rule is in
[the travel rule](python.md#the-travel-rule). A decoded arc
whose words leave an endpoint gap is known to that gap either side of its
nominal circle.

Continuous separation uses convex face normals and edge cross products.
Linear relative translation is clipped over the whole time interval; curves
use interval displacement bounds and bounded subdivision. Point evaluations
can establish collision witnesses, never whole-path clearance. Tool prisms
circumscribe the native rotational sections; curved profiles and the planes round
a turning tool's arcs may enclose extra space. Lathe machine-body/stock checks
enclose the bar, over each length of one radius, with the prism round it (in strips
across Y on a machine with rotary joints), including its bore and any removed ring:
these conservative bounds can refuse a physically clear case. They cannot prove a
physical collision merely because their outer bounds overlap. Milling stock
lower bounds can establish definite machine-body penetration. Unresolved
contact, tangency and budget exhaustion are uncertain and refused by default.

One case is decided rather than left to the outer bounds (#412): a decoded
line or independent-axis rapid that only lifts the tool (its work and machine
X and Y unchanged, its Z rising, the work frame's Z the machine Z exactly)
does not touch a milling stock cell whose upper bound is at or below the
tool's lowest point where the move starts, plus the stock replay's own vertical
guard on a floor it cut (a cell cut flat at Z keeps the bound Z +
`SweepOptions.tolerance_mm`). Each cell bounds its material by a
column up to that bound, the lift raises every pose the calibration interval
allows, and so the only overlap is the interval reaching below the floor the
tool already stood on: the overlap the move that brought it there made, and
that move's own check (or cut). A cell above that point under or beside the
tool, a lift that moves sideways at all, an arc, a route between declared
machine positions and a lathe are checked as before. Lifting straight up off
a faced or pocketed floor is therefore clear, while a lift out of a hole past
its walls, or out of stock it started in, is still found.

A lift beside a wall the tool has just cut is one of the cases checked as
before. The cutter stops short of the wall, so the cells along the wall are
not wholly cut and keep the wall's height. The interval reaches into them, so
an independent-axis rapid lift there cannot be decided. The run therefore
plans no such rapid: with `Setup(rapid_retracts=True)` a retract becomes a
rapid only where the whole-cell bounds show it clear too, and a lift beside a
wall feeds through the stock beside it (#430). It feeds until the tool's
lowest point is at the highest cell bound within reach of the tool, and the
rest of the lift, which starts above every one of those cells, is a rapid
that this rule decides (#441; see
[Common parameters](operations/common.md#common-parameters)). A feed lift's cutter
contact is decided by the exact stock kernel.

Stock simulation reuses the existing native stock and turning kernels.

### On a machine with rotary joints

A decoded position is taken to the joints the machine has there: the program's
frame, the part's place, and the rotary joints as they stand (equation 2.4 of
[the mathematics](multi-axis.md)). Setups may therefore be in any frame of the
part. Moves checked are those that hold the rotary joints (lines, arcs,
helices), those that keep the tip on a line while the joints turn, and those in
which every joint, linear and rotary, moves linearly: index moves and rapids.

Turning bodies are proven apart by Lemma 3 of
[section 5.8](multi-axis.md#58-holder-head-table-and-fixtures). For a piece of a
move, two convex solids are separated in the pose at its middle by some gap; no
point of either moves farther from there than the slides travel plus, for each
joint that turns one and not the other, half the piece's angle times its
distance from that joint's axis. A gap larger than that is clear for the whole
piece, otherwise the piece is halved. Two joints that a control does not bring
in together (`rapid_mode="axis_independent"`) are halved each on its own, over
the whole rectangle of angles. Balls round the bodies are tested first, the
distances from the joints' axes are computed once, and each piece starts from
the direction that separated its neighbour.

A pose in which two bodies overlap is reported as their first contact along the
move, with the axes' positions and the rotary angles. It is a `violation` when
the machine certainly passes that pose and both bodies are declared solids;
with the tool's or an index envelope's enclosing solids, with stock that is only
possibly there, or between axes that move on their own, it is `uncertain`. A
pair that passes closer than `options.spatial_resolution_mm` without
overlapping is `uncertain`, and so is a check that runs out of
`options.max_axis_tests`.

The tool against the stock is decided by the stock kernel that knows its
profile, along whatever direction the tool has, and by the cut that emptied its
way; the rest of the machine against the stock by its boxes: shared tri-dexel
stock by the possible material of its rays, holes left open.

Linear travel holds for the whole move, also where the axes swing past both
ends of it because a joint turns. Rotary travel is closed like the linear one:
an angle on a limit is inside. A fed move that would turn a joint faster than
its declared rate is a `machine_rate` violation: in the time its posted blocks
state (inverse time, or degrees a minute), or, for a record that states none, at
its feed along the tip's path. A turn with the tip still and no stated time is
`uncertain`. The calibration interval of
the work frame and of the gauge offset turn with what carries them. The axes
themselves (their directions, points and squareness) are taken as declared.

The program states where its setup is in the part (`Program.frame`, the
`program_frame` of its definition), so a tilted setup posted alone is checked
where the machine holds it. Blocks before the program has a tool, the retract
and the first turn, are checked as machine positions, from `initial_axes_mm`
and `initial_rotary_deg`: declare where the spindle and the joints stand as the
program starts, and `initial_tool=None` when the first block that changes the
tool is not the first that moves.

`Job.post_program` runs a whole job's program through one check, from its first
block to its last: the machine stands in each setup where the one before left
it, index moves included, on the stock the setups share.

`Model::check_joint_move` (Rust) answers the same question for one move of the
joints before there is a program: index moves are refused by it, naming the two
bodies and the angles.

### The second run

After the last block and the declared end route the check follows the program as
it is run again for the next part ([posts.md](posts.md#run-again-for-the-next-part)
says what the way is made of). The machine stands where the first run left it,
with that run's last tool, and the stock is the one the program began with:

- That tool, the head and the other bodies must be clear of the new blank as they
  stand there.
- The change to the first tool runs over its declared route from there. Its index
  envelope is examined where it is changed. The envelope of the first change need
  not hold the program's last tool: that one is examined itself, on its way there. On
  a lathe it swings away with the turret, so the envelope of its own change is
  examined there too.
- Every opening block runs from where the machine stands to the axes it names. All
  body pairs are examined over it like a route between machine positions, in the
  whole box of its ends with `rapid_mode="axis_independent"`. The tool is held to
  the blank by its own profile, and to the scene's bodies and the first
  operation's avoid areas, which no crash model has.

A lathe is followed the same way. Its turret stands where the last run put its last
tool away, and turns there: the first tool's tip is off the start position by the
difference of the two tools' offsets, and the program's first block takes it there
([Operations](operations/turning-tool-changes.md#the-first-tool-on-the-next-part)). The declared route
and index envelope are examined from there, and over that rapid every body: the
turret with its other tools, what the slide carries, the tailstock, a steady rest,
guards. The planner has held the tool's own shape to the new bar, the part and the
chuck. Here its enclosing solids are held to the bar, as over any rapid of a lathe.
What is found asks for a start further from the work, since a lathe setup ends
where it starts.

`program_end_route_mm` is what M30 moves: a control that sends Z home at the end
of the program is clear by that. The work offset's error counts on an axis that
stands at a machine position, until a block names it, and both tools' lengths where
another one's put the spindle. An axis the program's own words sent somewhere is
beside the work as exactly as on the first run, so a clamp that run passed closely
is passed as closely again.

On a table that is turned the part is off by the offset's error turned with it. The
axes are off by the error as it was measured where the offset stands still, so the
tool is off the part by up to twice the error (nothing at zero, all of it at half a
turn), and by the turned one where the control turns the offset (tool centre point,
`G254`), so nothing is left. Which it is comes from the posted block
([Multi-axis machining](multi-axis.md), 6.4); where that is not known either is
allowed for. An axis that such a control placed before the table turned on keeps the
error as it was turned then, until a block names it. The machine's bodies, the
scene and the avoid areas are all held to the same bound.
Findings are in the report with the route `second_run` and no motion ID. They are
gated like the others: a violation where the machine certainly passes there, else
`uncertain`.

With rotary joints the same is done from the angles the program ends at, over the
machine positions (`G53`) and the turns it makes before its first tool. A program
that begins with those is brought to one place whatever it finds, but the way
there, and the turn back with a new blank on the table, are the second run's own.
The posts name every rotary axis there for that (`RotarySetup.opening`, see
[Postprocessors](posts.md)), and each word is followed the way the control turns
the axis for it: unwinding whole turns, the shorter way (both ways where it is
half a turn), or one way round. A program that does not turn them all back is not
followed: they stand where the operator puts them, and the program's premises say
so.

Not covered: what an operator moves by hand between two parts, and the change to
a tool other than the program's own last one, when another program ran between.

## Limits and external premises

- The actual machine, work offset, H/D tables, tool lengths, fixture positions,
  clamping and controller options must match the declaration. Camlib cannot
  measure setup mistakes. Decoding checks declared register identities.
- This is the nominal, exact-stop geometric path. Servo following error,
  controller blending, flex, breakage, unmodelled attachments and non-monotone
  overshoot are not inferred; real-machine post qualification remains #20.
- Explicit G28/G30/homing blocks are unsupported and refused by the
  independent decoder; they cannot bypass the check, and nor can G53, which
  only the decoders for rotary machines read, as the machine position it names.
  Internal M6/end motion
  must be fully represented by the declared absolute routes and envelopes.
- A tool changer or turret is not part of the rotary chain: its indexing is
  covered only by the complete declared swept envelope above.
- The calibration of the rotary axes (where a centre of rotation really is) has
  no declared interval; measure it, and leave fixtures the room it needs.
- Height-field stock cannot represent material under an overhang (#1). Model
  such material as protected convex solids or use a different stock engine;
  a height-field result is no proof beneath an omitted overhang.
- Camlib does not establish that input solids cover the real machine. A clear
  result applies to the declared geometry, calibration intervals, controller
  semantics and native stock model, not arbitrary imported NC or actual setup.

Sources: Eberly, [Method of Separating Axes](https://www.geometrictools.com/Documentation/MethodOfSeparatingAxes.pdf),
sections 4 and 6 (convex solids and continuous translation);
[LinuxCNC G-code](https://www.linuxcnc.org/docs/stable/html/gcode/g-code.html)
(G0 coordinated motion, G28 saved positions, G53 machine coordinates);
[Haas G00](https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG00.html)
(independent-axis positioning). Controller behavior must be established for
the actual declared controller and its settings.
