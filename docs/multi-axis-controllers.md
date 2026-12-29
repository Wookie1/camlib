# Multi-axis controllers: what their words mean

> **Reference for post authors.** To use a post, read its own page and
> [Rotary control settings](rotary-control-settings.md), which says what to read off
> your control. This page is where those come from.

This page is the reference for posting and decoding rotary, tilted-plane,
tool-centre-point, cylindrical and polar programs, and bevel heads. It
fills the entries that the multi-axis plan (`docs/multi-axis.md`, "the
plan" below) marks UNVERIFIED or Assumed. Every statement is quoted from
the maker's own manual, or from the controller's own source, with document
number, edition and page.

How to read an entry:

- the quotation, then **[source, printed page]** (the sources are in
  section 9, with the offset from printed page to PDF page);
- **Decoder:** what the decoder must do with the word;
- **Not stated:** the manual does not say it. A dialect declares it from
  the machine's own documents, or the word is not posted;
- **Derived:** it follows from the quotations by arithmetic, which is
  shown. **Inferred:** the best reading of an example, not a statement.

Pose laws are the plan's (its 3.1): **P1** fixed tool axis; **P2** tip on
a line, tool axis on the great circle at a constant rate; **P3** tip on a
line, rotary joints linear; **P4** all joints linear.

Rotations: `Rx(θ)`, `Ry(θ)`, `Rz(θ)` turn a vector by the right-hand rule
about the fixed X, Y, Z. `ex ey ez` are the unit vectors.

## Contents

1. [FANUC 30i/31i/32i-MODEL B (and 0i-MODEL F)](#1-fanuc-30i31i32i-model-b-and-0i-model-f)
2. [Siemens SINUMERIK 840D sl, 828D, ONE](#2-siemens-sinumerik-840d-sl-828d-one)
3. [Haas NGC](#3-haas-ngc)
4. [LinuxCNC 2.9](#4-linuxcnc-29)
5. [Centroid CNC12](#5-centroid-cnc12)
6. [Bevel heads: Hypertherm EDGE Connect / Phoenix](#6-bevel-heads-hypertherm-edge-connect--phoenix)
7. [Where the plan is contradicted or completed](#7-where-the-plan-is-contradicted-or-completed)
8. [What a dialect must declare](#8-what-a-dialect-must-declare)
9. [Sources](#9-sources)
10. [The table](#10-the-table)

---

## 1. FANUC 30i/31i/32i-MODEL B (and 0i-MODEL F)

Pages are of **[F30]**, B-64484EN/03, unless another source is named. In a
lathe system (T) the tool-length word is `D`, not `H`, the tool centre
point functions need bit 3 (TCT) of parameter 5040 = 1, and `G69` for the
tilted plane is `G69.1` [F30, 738, 743, 789].

**Not on 0i-F.** The G code list of the 0i-F machining centre manual
(**[F0F-M]** 13-15) has `G53.1`, `G53.6`, `G68.2`, `G68.3`, `G68.4`,
`G07.1` and `G93`. It has no `G43.4`, `G43.5`, `G43.1`, `G54.2` or `G12.1`
(the lathe manual F0F-T has `G12.1`), and
its list of codes allowed in the tilted plane leaves `G43.4/G43.5` out.
*Decoder:* a 0i-F dialect refuses `G43.4` and `G43.5`. That edition is
/01; a later 0i-F edition was not read.

### 1.1 G43.4: tool centre point control, type 1

    G43.4 IP_ α_ β_ H_ P_ ;     start (type 1)
    IP_ α_ β_ ;
    G49 IP_ α_ β_ ;             cancel

| Word | Meaning | Range, default |
|---|---|---|
| `IP` | tip end point (G90) or tip travel (G91) | |
| `α β` | rotary end point (G90) or travel (G91), degrees | |
| `H` | tool offset number (`D` in T) | |
| `P` | 0 posture control off, 1 on, 3 smooth control | omitted: parameters, 1.2 |
| `L` | 1: "rotation axes compensation" (high-speed smooth TCP) | omitted: parameter 10485#0 |

Group 08, modal until `G49`.

1. "exerts control so that the tool center point moves along the specified
   path" and "While performing interpolation for the rotary axes, the CNC
   controls the control points so that the tool center point moves along a
   straight line with respect to the table (workpiece)." [F30, 682, 686]
   **Decoder:** X Y Z are the tip; between block ends the tip runs the
   straight line in the workpiece.
2. "Movement to the position specified by the G43.4 block (startup) does
   not constitute tool center point control. Only tool length compensation
   is performed." [F30, 686]
   **Decoder:** the motion of the `G43.4` block itself is not P2 or P3.
   The length compensation is applied along the tool axis at the block's
   end; between the ends treat it as P4. Post it clear of the work and
   with no rotary word.
3. "When tool center point control is started (G43.4/G43.5) or canceled
   (G49), the tool moves by a tool offset value." [F30, 703]
   **Decoder:** a bare `G43.4 H1` or `G49` is a move of the machine by the
   offset. The exception is the shift type: "If no move command is
   specified together with the G43, G44, or G49 command, the tool will not
   move along the axis" with bit 6 (TOS) of parameter 5006 = 1
   [F0F-M, 187]. The dialect declares TOS.
4. After `G49`, `IP` is "the coordinate value of the end point of the tool
   control point movement" and "The G49 command must be executed in G00 or
   G01 mode." [F30, 693-694]
   **Decoder:** from the `G49` block on, X Y Z are the control point (no
   length compensation), not the tip.
5. The frame of X Y Z. "If bit 5 (WKP) of parameter No. 19696 is set to
   '0', the workpiece coordinate system fixed on the table is the
   programming coordinate system. This coordinate system rotates with the
   rotation of the table." With WKP = 1 "the programming coordinate system
   does not rotate with the rotation of the table"; the end point is given
   "as seen from the workpiece coordinate system after the rotation of the
   table". The path relative to the workpiece is a straight line either
   way. [F30, 695, 698]
   **Decoder:** WKP is a required declaration. WKP = 0: the words are in
   the frame turning with the table. WKP = 1: the block's end point must
   first be turned back by the table's end angles.
6. When the frame is tied to the table. INZ, bit 5 of parameter 19754:
   = 0, "the workpiece coordinate system is fixed on the table in the
   state in which tool center point control is started" (after any table
   move in the start block); = 1, "in the state in which the position of
   the table rotation axis is 0, regardless of the position of the table
   rotation axis at the start". [F30, 695, 697]
   **Decoder:** INZ is a required declaration. With INZ = 0 a start at
   C90 gives a different part position from a start at C0. The post starts
   the mode with every table axis at 0, where the two agree ("the position
   of the table rotation axis must be set to 0 at the start ... each time
   it is turned on", 696).
7. Rapid traverse. `G00` is allowed and follows the tip line, but only
   with linear rapids: "Bit 1 (LRP) of parameter No.1401=1 : Linear rapid
   traverse ... If they are not specified, alarm PS5420 or PS5011 is
   generated" (702). With TRC, bit 7 of parameter 11260 = 1, "it is possible
   to disable tool center point control to only the tool path ... the path
   of control points from the block start point to the end point is linear"
   (709).
   **Decoder:** `G00` in the mode is P3 with TRC = 0 and P4 with TRC = 1.
   TRC is a required declaration, or traverses are posted as `G01`.
8. The tip may leave the line. "the rotary axis moves faster so that the
   tool center point moves at the specified speed, possibly resulting in
   the tool center point traveling on an inadequate path." Bit 6 (CRS) of
   parameter 19746 = 1 lowers the speed to keep the deviation within
   parameter 19751 (rapid) or 19752 (cutting); a value of 0 means the
   least input increment, a negative value switches the control off.
   [F30, 703, 706, 2121-2122]
   **Decoder:** the tip deviation is parameter 19752 with CRS = 1. With
   CRS = 0 the manual gives no bound: declare CRS and 19752, add the value
   to the tip tolerance, and refuse the mode without them.
9. "During tool center point control, stored limit check before move is
   disabled." [F30, 737] **Decoder:** the control does not warn in time;
   the program's own travel check is the only one before motion.
10. A canned drilling cycle "operates in the direction of the program
    coordinate system. It does not always operates in the current tool
    axis direction." [F30, 707] **Decoder:** the cycle runs along the
    programming Z. Write cycles as their moves in this mode.
11. `G53` "cannot be used. However, G53 can be specified singly to
    suppress look-ahead operation." [F30, 736] **Decoder:** retract with
    `G53` only after `G49`.

**Allowed in the mode** (anything else is alarm PS5421) [F30, 737]: G00,
G01, G02/G03, G04, G05.1 Q0/Q1, G09, G10, G10.6, G11, G17-G19, G40,
G41.2/G42.2/G41.4/G42.4/G41.5/G42.5, G49, G50/G51, G50.1/G51.1, G53
alone, G64, G65-G67, G68.2/G68.3/G68.4, G69, G90, G91, G93, G94, G95,
G98, G99, and `G92`/`G92.1` on machines whose rotary axes are both in the
head. So `G41`/`G42`, `G54`-`G59` and `G43` are forbidden: work offset and
plane cutter compensation are set or cancelled before the mode.

**The mode may be started** only in G13.1, G15, G20/G21, G50.2, G54-G59,
G80, G97, or a state of the list above [F30, 738].

**Machine declaration** the control works from [F30, 2109-2119]:
parameter 19680 (2: both rotary axes in the head, 12: both in the table,
21: one each); 19681-19690 the two axes; 19684/19689 the direction, "0:
Clockwise direction as viewed from the negative to positive direction of
the axis ... (right-hand thread rotation) 1: Counterclockwise direction ...
(left-hand thread rotation) Normally, 0 is set for a tool rotation axis,
and 1 is set for a table rotation axis"; 19697 the tool axis at zero;
19700-19705 the table's centres; 19709-19714 the head's offsets; 19666 the
tool holder offset. **Decoder:** direction 0 is the plan's `u` = +axis,
direction 1 is `u` = −axis, both seen on the body the joint carries. In a
table pair the first axis (master) carries the second.

**Test vectors** (the manual's own pairs of type 1 and type 2 programs,
721-725; **Derived** by hand with the plan's (2.3)):

| Machine | Angles | `a` by (2.3) | The manual's I J K |
|---|---|---|---|
| Head C (master), B, both direction 0 | B45 C60 | `Rz(60) Ry(45) ez` = (0.354, 0.612, 0.707) | 1.0 1.732 2.0 |
| Table A (master), B, both direction 1 | A60 B−45 | `Ry(−45) Rx(60) ez` = (−0.354, −0.866, 0.354) | −1.0 −2.449 1.0 |
| Table A direction 1, head B direction 0 | A−60 B45 | `Rx(−60) Ry(45) ez` = (0.707, 0.612, 0.354) | 2.0 1.732 1.0 |

All three agree. They fix the sense of I J K (from the tip toward the
spindle) and confirm the standard table axis of the plan's 2.1 (`u = −X`
for an A table).

### 1.2 What the tool axis does between block ends

1. "Under tool center point control, the tool tip moves along a specified
   path even when the tool direction relative to the workpiece changes.
   Usually, however, the two rotary axes are controlled independently of
   each other, and the posture of the tool is not controlled. Under tool
   posture control, the present tool posture is controlled so that it can
   operate on the plane made up of the tool postures at the block start
   and end points ... in positioning or linear interpolation." [F30, 766]
2. With posture control on: "The angle which the tool length compensation
   vector at the block start point makes with the momentary tool length
   compensation vector is the angle obtained by proportionally dividing
   the angle ..." and, in the figure, θ/Θ = l/L, with l the tip's travel
   and L the block's length. [F30, 768-769]
3. Rotary timing with it off: "the feedrate of rotary axes is determined
   as the axes motions of a block ends at the time calculated by EQ1".
   [F30, 720]
4. Who chooses: "Tool posture control is enabled when P1 is specified or
   disabled when P0 is specified in the G43.4 and G43.5 blocks. The
   behavior taken when the address P command is not present can be selected
   by bit 0 (TPC) of parameter No. 19604. The setting ... is kept until
   the tool center point control cancellation command (G49)". [F30, 767]
   With TPC = 1, parameter 11775#0 (TP2) chooses between posture control
   (0) and smooth control (1) when `P` is omitted. [F30, 743, 2067]

**Decoder:**

| Start block | Law |
|---|---|
| `P1` | **P2**, exactly: great circle, angle in proportion to tip travel |
| `P0` | **P3**: each rotary axis runs to its own end, all ending with the block. The manual does not write the word "linear" for the two axes; the proportional reading is **Inferred** from 1 and 3 |
| `P3`, or `L1` | neither: the control moves the tool axis (and with `P3` the tip) within a tolerance of its own ("the tool posture vector is compensated", 739). Do not post |
| `P` omitted | unknown from the program. **Always post `P0` or `P1`**; the decoder refuses `G43.4`/`G43.5` without `P`, and refuses `L` other than 0. Post `L0` where the high-speed smooth option is fitted, because 10485#0 decides an omitted `L` |

Posture control has rules of its own:

- Type 1 end angles must be reachable by the great circle: "alarm PS5421
  is issued ... if the program-specified rotary axis angular displacement
  does not result", for instance (B90 C0) to (B−90 C−90). [F30, 774]
  **Decoder:** with `P1`, the block's end pose must be on the same branch
  as the start.
- "If ... the tool posture directions at the start point and end point of
  a block match each other (either the same direction or the opposite
  direction) ... tool posture control in that block is temporarily
  disabled." [F30, 775] **Decoder:** such a block is P3. If its rotary
  words change while the directions match (a turn at the pole), it is P3
  with those words.
- Near the singular direction, type 2 only: "the tool posture at that
  block end point is changed (the rotation axis angle is changed) so that
  the posture passes through the singular point posture" when closer than
  parameter 19738; "if the value of parameter No. 19738 is 0, the tool
  posture at the block end point is not changed." [F30, 772] **Decoder:**
  declare 19738; anything but 0 lets the control change the programmed
  tool axis. `G43.4` with angles is not subject to it.
- "This function is optional." [F30, 766] `P1` needs the option.

### 1.3 G43.5: type 2

    G43.5 IP_ H_ Q_ P_ ;     IP_ I_ J_ K_ ;

- "I, J, K : Tool axis direction at the block end point as seen from the
  programming coordinate system"; any length. "If one or two of the I, J,
  and K values are omitted, the omitted value or values are considered to
  be 0" and "In a block in which I, J, and K are all omitted, the compensation
  vector of the preceding block is used." [F30, 686-687] **Decoder:** one
  given component means the other two are zero, not modal.
- "Specifying I,J,K in the G43.5 block with a table rotation type or
  composite type machine causes alarm PS5421." [F30, 686]
- "Q : Inclination angle of the tool (in degrees)" toward the direction of
  travel [F30, 686, 694]. **Decoder:** the axis then depends on the path.
  Do not post `Q`.
- WKP must be 0, both rotary axes must be real, and rotary words are
  alarm PS5421 [F30, 687, 703].
- The control chooses the angles: "the computed rotary axis angle pair
  whose master axis (first rotary axis) moving angle is smaller", then the
  slave's, then the master nearer 0, then the slave nearer 0. On a
  head-table machine the table comes first, then the tool. PRI, bit 5 of
  parameter 19608, reverses the first two. Parameters 19741-19744 limit
  the ranges; both 0 is no limit. At a singular end "the master axis does
  not move from the current angle." [F30, 712-717, 2103]
- The angles are chosen per block; the law between ends is 1.2.
- In circular blocks only `R` gives the arc, and no full circle. [F30, 690]

**Decoder:** apply the rule above with declared PRI and ranges. Posting
`G43.4` with explicit angles avoids the choice and is preferred.

### 1.4 Arcs under tool centre point control

- "While performing interpolation for the rotary axes, the CNC controls
  the control points so that the tool center point moves along an arc with
  respect to the table (workpiece)"; planes G17-G19 are those "of the
  table coordinate system"; `F` is the tangential speed. [F30, 688]
- With WKP = 1 only a table axis normal to the plane may turn during the
  arc, and the others must be where they were at the start of the mode
  (alarm PS5421). [F30, 699-701]
- Helix: F is tangential in the plane with HTG (bit 5 of parameter 1403) =
  0, along the helix with 1. [F30, 691]
- "Any command that does not move the tool center point with respect to the
  workpiece ... must be executed in G00 or G01 mode." [F30, 688]
- Under posture control an arc's tool axis follows its own rule (the
  angles to the centre and to the travel direction vary linearly, 770).

**Decoder:** an arc with a fixed tool axis is P1. An arc with rotary words
is none of P1 to P4; the post lowers it to lines.

### 1.5 Feed under tool centre point control

- "The feedrate is specified by the tangential speed relative to the
  workpiece" [F30, 702] and dt = √(dX² + dY² + dZ²) / F with X Y Z the
  tip's travel. "If rotary axis should be included in commanded feedrate,
  set parameter ADXx(No.11268#0)": then dt = √(dX² + dY² + dZ² + dA² + …)
  / F. [F30, 720]
  **Decoder:** G94: T = tip length / F. ADX must be declared 0, else the
  degrees count as millimetres in the root.
- A block that turns the axes and keeps the tip still: "the maximum
  cutting speed (parameter No.1432) is assumed as the feedrate of the
  rotary axis when bit 6 (RFC) of parameter No.19696 is 0, and the speed
  specified by F is assumed when ... 1." [F30, 703]
  **Decoder:** with RFC = 0 the F word of such a block is ignored and it
  runs at the machine's maximum. The plan's `Reposition` move needs RFC
  declared, or `G93`.
- G93: FRN = 1 / time (min) = "Movement speed of the tool center point" /
  "Movement distance of the tool center point"; "If the tool center point
  does not move ... the 'movement distance of the tool center point' is
  the amount of travel along the rotation axis." [F30, 706]
  **Decoder:** T = 1/F minutes in both cases.
- **A trap.** "In a tool rotation type machine, to perform inverse time
  feed during tool center point control, bit 7 (TIT) of parameter No.
  19605 must be set to 0" [F30, 706]; with 1, "It operates as tool length
  compensation in tool axis direction" [F30, 2101], that is `G43.1` (1.8),
  under which the tip does not stay on the line. The same holds for G95.
  **Decoder:** on a machine of type 2 a program with `G93` in the mode is
  P4 unless TIT = 0 is declared. "For the composite and table rotary
  types" the parameter has no effect.

### 1.6 G68.2: the tilted plane, every form

`G68.2` sets the feature coordinate system: "The commands in all
subsequent blocks are assumed to be specified in the feature coordinate
system until G69 appears." [F30, 786] Group 16. It moves nothing.

Write a point of the workpiece frame as `w = T + M v`, with `v` the
programmed X Y Z and `M` the rotation. `M` for each form:

**(a) Euler angles**: `G68.2 X_ Y_ Z_ Iα Jβ Kγ`

"Let the coordinate system obtained by rotating the workpiece coordinate
system around the Z-axis by an angle of α degrees be coordinate system 1
... rotating coordinate system 1 around the X'-axis by an angle of β be
coordinate system 2 ... rotating coordinate system 2 around the Z''-axis
through an angle of γ degrees ... shifting ... from the workpiece
coordinate system origin by (Xo, Yo, Zo)." [F30, 789]

    M = Rz(α) Rx(β) Rz(γ),   T = (X, Y, Z)

Omitted X Y Z are 0. `I0 J0 K0` is alarm PS5457 unless ATW, bit 1 of
parameter 13451, is 1 (then `M` is the identity). [F30, 789-790]
Check: the manual calls `I90. J-30. K-90.` "rotation by -30 degrees about
the Y-axis" (840), and `Rz(90) Rx(−30) Rz(−90) = Ry(−30)`.

**(b) Roll, pitch, yaw**: `G68.2 P1 Qq X_ Y_ Z_ Iα Jβ Kγ`

"coordinate system conversion by rotation about the X-axis, Y-axis, and
Z-axis of a workpiece coordinate system in this order"; I about X, J about
Y, K about Z; `Q` is the order: 123, 132, 213, 231, 312, 321 (1 = X, 2 =
Y, 3 = Z), omitted = 123, any other PS5457. [F30, 793]

The rotations are about the **fixed** workpiece axes: for order `Q abc`

    M = R_c R_b R_a          (Q123: M = Rz(γ) Ry(β) Rx(α))

The prose of page 794 could be read as moving axes; the worked example
settles it. The manual gives one plane in four forms (795, 798, 801, 804):
origin (200, 0, 50), X direction (0, 1, 0), Z direction (100, 0, 173.205),
and for this form `P1 Q123 I30.0 J0 K90.0`. **Derived:** fixed axes:
`Rz(90) Rx(30) ez` = (0.5, 0, 0.866), which is the stated Z. Moving axes:
`Rx(30) Rz(90) ez` = (0, −0.5, 0.866), which is not.

**(c) Three points**: consecutive blocks

    G68.2 P2 Q0 X_ Y_ Z_ R_ ;   shift of the origin, turn about Z (optional)
    G68.2 P2 Q1 X_ Y_ Z_ ;      first point: origin
    G68.2 P2 Q2 X_ Y_ Z_ ;      second point
    G68.2 P2 Q3 X_ Y_ Z_ ;      third point

Xc runs from point 1 to point 2; Yc is in the plane of the points, normal
to Xc, on the side of point 3; Zc = Xc × Yc. The Q0 shift is "in the
feature coordinate system"; `R` "is positive for clockwise rotation viewed
in the Z-axis direction", which is right-handed about +Zc. Interrupting
the blocks, coincident or collinear points, or a third point nearer the
line than parameter 11220 is PS5457. [F30, 796-797]
**Not stated:** whether the turn `R` or the shift Q0 is applied first when
both are given. Do not post Q0.

**(d) Two vectors**: consecutive blocks

    G68.2 P3 Q1 X_ Y_ Z_ I_ J_ K_ ;    origin and Xc direction
    G68.2 P3 Q2 I_ J_ K_ ;             Zc direction

If they are not square, Zc is the part of the second vector normal to the
first; more than 5 degrees off square, or a zero vector, is PS5457.
Yc = Zc × Xc. [F30, 799-800]
**Decoder:** X is kept exactly, Z is corrected.

**(e) Projection angles**: `G68.2 P4 X_ Y_ Z_ Iα Jβ Kγ`

A = workpiece X turned by α about workpiece Y; B = workpiece Y turned by β
about workpiece X; Zc along A × B; Xc = A turned by γ about Zc. A and B
within 1 degree of parallel is PS5457. [F30, 802-803]

    A = Ry(α) ex,  B = Rx(β) ey,  Zc = A × B / |A × B|,  Xc = Rot(Zc, γ) A

Check: `P4 I30.0 J0 K90.0` gives Zc = (0.5, 0, 0.866), Xc = (0, 1, 0), the
example's plane. So α is right-handed about +Y (positive α tips +X down).

**(f) From the tool**: `G68.3 X_ Y_ Z_ Rα` makes Zc the present tool axis;
`Xc = P × Zc` with P the "vertical axis" of parameter 12321, a table of
directions when they are parallel. `G68.3 P1` turns the frame with the
head axes. Omitted X Y Z use the present position; omitting one or two is
PS5457. [F30, 805-808] **Decoder:** the frame depends on two parameters
and the live angles. Do not post.

**(g) On top of another**: with MTW, bit 0 of parameter 11221 = 1, a
second `G68.2` replaces the first (its origin is again in the workpiece
frame), and `G68.4` (same forms) composes: "Specify the origin of a
feature coordinate system in the immediately preceding feature coordinate
system." [F30, 815, 817] **Decoder:** `G68.4`: `T' = T + M T4`,
`M' = M M4`. Post `G69` between planes instead.

The angle words have a least unit of 0.001 degree "regardless of the
increment system", or 0.00001 with bit 2 of parameter 11630 = 1.
[F30, 791] **Decoder:** round I J K R to that unit before building `M`.
The two-vector form has no angle and so no such rounding: prefer (d).

**What moves with the table.** "If the table rotates by the tool axis
direction control command (G53.1), the feature coordinate system ...
rotates as much as the table rotates ... Once G53.1 is specified, the
subsequent machining commands are assumed to be specified in the second
feature coordinate system." [F30, 827, 830]
**Decoder:** after `G53.1` the words are still `v` of the plane on the
workpiece: tip = `T + M v` in the part, law P1. The table's rotation
cancels out of the part-frame result.

**Rotary words in the mode.** "When movement is made with the rotary axis
specified directly, the movement of the rotary axis is not considered in
the movement of the linear axis. Do not specify the movement of the rotary
axis during execution of the tilted working plane indexing" [F30, 835].
**Decoder:** refuse a rotary word between `G68.2` and `G69` unless tool
centre point control is active too (1.9).

**Work offset in the mode.** `G54`-`G59` is alarm PS5462 with bit 6 (3TW)
of parameter 1205 = 0; with 1 it changes the offset and keeps the plane's
shift. [F30, 790] **Decoder:** the offset is selected before `G68.2`.

**Rapids:** "Linear rapid traverse (bit 1 (LRP) of parameter No. 1401 = 1)
must be set." [F30, 844] In a drilling cycle, rapid moves along the hole
run in cutting feed mode unless bit 1 (D3R) of parameter 11221 is 1 [F30,
289]. `G28`, `G30`, `G53` "operate in the machine coordinate system rather
than the feature coordinate system" [F30, 844].

**Nesting:** cutter compensation, length compensation, mirror and canned
cycles "must have nesting relationships with G68.2 ... first issue G68.2
when the modes mentioned above are off, turn the modes on and off, then
issue G69." [F30, 845] The one exception is length compensation (1.7).

**Allowed** [F30, 845-846]: G00-G04, G09-G11, G17-G19, G28-G31, G40-G44,
G43.4/G43.5, G49, G53, G53.1, G54-G59, G61-G67, G69, G73, G74, G76,
G80-G89, G90, G91, G94-G99, G50.1/G51.1. `G93` is allowed as the mode in
force when `G68.2` is given, not as a command in the mode.

### 1.7 G53.1, G53.6, G69

**`G53.1`**, alone in its block, after `G68.2`, in a block of its own:

- "automatically specifies the +Z direction of the feature coordinate
  system as the tool axis direction" [F30, 786]; "The rotary axis moves at
  the maximum rapid traverse" in rapid mode "and at the specified" feed in
  cutting feed [F30, 789].
- **It moves only the rotary axes.** The figures show the control point
  standing still while the head turns, and the operation notes say of
  that block "Exerts automatic control over the rotary axes" and nothing
  else [F30,
  820-822]. **Decoder:** a P4 move with constant linear joints. The tip
  swings, on a table machine the part swings past the tool. It is the
  plan's index move and is checked as one. Post it only at the retract
  position.
- The angles come from the rule of 1.3 (master or table first, least
  movement; ranges from 19741-19744) [F30, 831-834]. The 30i page does not
  repeat PRI here; the 0i-F page does: "when bit 5 (PRI) of parameter
  No.19608 is 1, the movement judgements ... are made in reverse order"
  [F0F-M, 158]. **Decoder:** the solution depends on where the axes
  stand. The post computes the pair the rule gives from the known start
  angles and compares it with the setup's pair; if they differ it moves
  the axes there first, before `G68.2`.
- At a singular end only the first axis turns with CFW, bit 4 of
  parameter 11221 = 0; "the X- and Y-directions of the feature coordinate
  system depend on the second rotation axis immediately before". With 1
  the second axis is brought to line the plane up. [F30, 835-836]
- With a holder offset or axes that do not intersect, the offsets take
  effect at the next `G43` [F30, 822].

**`G53.6 H_ R_`**, one-shot, alone, in G49, G40 and G00 or G01, G94 or
G95: turns to the plane "while retaining the tool center point on the
workpiece"; `R` (a radius value) puts the centre of turning that far from
the tip. `H` omitted uses the modal one; H0 is PS5458. "For the feedrate,
the movement speed of the rotation axis is applied." [F30, 836-837]
**Decoder:** the tip stays at its point of the part, so this is a P3 move
of zero length, with all linear axes following. Page 843 allows it in G43
as well ("can be executed in tool length compensation"), which contradicts
caution 1 of page 837 (G49 only): post it only in G49. On 0i-F it also
takes X Y Z, the tip's end point in the plane, moved at the same time
[F0F-M, 162].

**`G69`** (T: `G69.1`) cancels the plane. "After G69 operation in tool
length compensation, the tool length compensation vector represents the Z
direction of the workpiece coordinate system regardless of the position of
the rotation axis." [F30, 843] **Decoder:** with a head axis tilted,
`G69` in `G43` changes what Z means. Post `G49` with a retract, then
`G69`, then the rotary move.

**Order to post** (from 820 and 845):

    G49 G40 G80 ; G53 retract ; G54
    G68.2 P3 Q1 X_ Y_ Z_ I_ J_ K_ ;
    G68.2 P3 Q2 I_ J_ K_ ;
    G53.1 ;
    G43 H_ X_ Y_ Z_ ;      first move in the plane
    ... G17 arcs, drilling cycles, G41/G42 as in three axes ...
    G40 ; G80 ; G49 Z_ ; G69 ; G53 retract

**Length offset in the plane:** `G43` after `G53.1` compensates along the
feature Z, for head and table machines: "Performs tool length compensation
in the feature coordinate system." [F30, 820] This lifts the plan's
restriction on a head-rotary machine. `G68.2` *inside* `G43` (page 840)
exists; whether a given control has it is **Not stated** on this page as
an option bit: do not use it.

### 1.8 G43.1 and G54.2

**`G43.1 Hn`** "tool axis direction tool length compensation", cancelled
by `G49`, for two axes in the head. "When the command specifies movement
on a rotation axis only, the position of the tool tip is the same both
before and after execution of the command. (During rotation axis movement,
however, the tool tip moves.)" and "When linear interpolation is
specified, for example, this control point moves linearly." [**[F30-M]**
267, 273] **Decoder:** the words are the tip at block ends; between them
**P4**. It is a five-axis length function in the plan's sense (10.2), not
tool centre point control.

**`G54.2 Pn`** rotary table dynamic fixture offset, n = 1 to 8, `P0`
cancels (group 23). "If the rotary table rotates, the system automatically
obtains a current fixture offset from the angular displacement of the
rotary table"; "When a command to move the tool about a rotation axis ...
is specified in the G54.2 mode, the coordinates about the rotation axis at
the end of the block are used to calculate a vector." [F30-M, 261-262]

- The offset `F0` measured at the reference angles is turned back to zero
  and on to the present angles, `F = Rz(φ) Ry(θ) FA` for the B, C pair of
  the example, axis planes and senses from parameters 7580-7588; the work
  origin is `W + F` [F30-M, 262-264].
- **Only the origin turns.** X Y Z stay parallel to the machine axes
  (example on 266). **Decoder:** the word is the rotated setup's
  coordinate in machine directions, the same meaning as the plan gives
  Haas `G254`.
- FTP, bit 0 of parameter 7570: 0, a change of the offset moves the
  machine; 1, it does not [F30-M, 263]. Between ends P4. No multi-path, no
  G68, no G12.1 on the same axis [F30-M, 265].

### 1.9 G68.2 and G43.4 together

Allowed, with either first, "But the one commanded later must be canceled
earlier" (PS5421). `G53.1`/`G53.6` are then forbidden, rotary words are
allowed and mean angles **in the feature frame**: "the rotary axes
positions are converted so that machining can be performed in the tool
direction for the workpiece considered in the program coordinate system".
TOS (parameter 5006#6) must be 1; INZ is taken as 1. [F30, 718-720]
**Decoder:** the angle words no longer are the joints. Do not post the
combination: a continuous program is written in the workpiece frame.

### 1.10 Feed outside tool centre point control

- G94, linear and rotary together: `L = √(α² + β² + γ² + ζ²)`, each axis
  `F × its travel / L`; "This changes the unit of the C axis from 40.0 deg
  to 40mm with metric input." A rotary-only block: "Feedrate is 300
  deg/min" for F300. [F30, 44-45]
  **Decoder:** `T = √(Σ mm² + Σ deg²) / F` minutes. This differs from
  LinuxCNC, which leaves the rotary axes out when a linear axis moves.
  **Not stated** for inch input: the same words would count 1 degree as 1
  inch.
- An alternative by parameter: RFDx, bit 0 of parameter 1408 = 1, counts
  a rotary axis at the radius of parameter 1465, `(π r ΔC/180)`; radius 0
  leaves it out, and then a rotary-only block "occurs at the maximum
  cutting feedrate". G01 only; not with G93, G95, G07.1, G12.1 or tool
  centre point control. [F30, 140-143] **Decoder:** RFD is a required
  declaration for G94.
- G93: "Specify the inverse time (FRN)", 0.001 to 9999.999 per minute,
  "an F code is not handled as a modal code and therefore needs to be
  specified in each block" (PS1202); F0 is PS0011. [F30, 132]
  **Decoder:** G01: `T = 1/F` minutes whatever moves. Largest F
  **9999.999**, against Haas's 45000: short blocks are merged sooner.
- **Arcs in G93 are not `1/F`.** "In the case of circular interpolation,
  the feedrate is calculated not from the actual amount of movement in the
  block but from the arc radius." FRN = feedrate / arc radius. [F30,
  132-133] **Decoder:** the speed is `F × r`, the time is
  `arc length / (F r)`. Post `F = v / r` for an arc.
- Write a decimal point: `F1` may mean 0.001 [F30, 132].

### 1.11 Rotary words: which way the axis turns

- Parameter 1006: ROT, ROS = 1, 0 rotary axis type A ("Machine coordinate
  values are rounded in 0 to 360"); 1, 1 type B ("linear axis type ...
  Cannot be used with the rotary axis roll-over function"). [F30, 1834]
- Parameter 1008 bit 0 ROA = 1 switches roll-over on; bit 1 RAB: "In the
  absolute programming, the axis rotates in the direction 0: In which the
  distance to the target is shorter. 1: Specified by the sign of command
  value." Parameter 1260 is the travel of one turn, 360. [F30, 1835, 1841]
- Rotary axis control (an option): bit 3 (RAA) of parameter 1007 = 1:
  "The sign and absolute value of the value specified in the command
  represent the direction of rotation and the end position". [F30, 618]
  Page 618 says RAB is then ignored; page 1834 says RAA is valid only with
  RAB = 0. Declare the two together and refuse RAA = 1 with RAB = 1.
- G91: "the tool moves the angle specified in the command." [F30, 617]

**Decoder**, for an absolute word `w` at position `c`:

| Setting | Reading |
|---|---|
| ROA = 0 | linear: the joint goes to `w`, the long way if so |
| ROA = 1, RAB = 0, RAA = 0 | target `w mod 360`, the shorter way; at most 180 |
| ROA = 1, RAB = 1, or RAA = 1 | target `|w| mod 360`, direction the sign of `w` |

For RAB = 1 the manual says only that the direction is that of the sign;
that the target is then `|w|` is stated for RAA = 1 alone. Treat RAB = 1
with a negative word as **Not stated** and do not post it.
**Test vector** (RAB = 0, from A0) [F30, 618]: G90 A−150 moves −150, reads
210; A540 moves −30, reads 180; A−620 moves −80, reads 100; G91 A380 moves
+380, reads 120; G91 A−840 moves −840, reads 0.
A turn of exactly 180 has no stated direction. A turn of more than 180 in
one block cannot be written in G90 with RAB = 0: split it, or use G91.

### 1.12 G07.1 (G107): cylindrical interpolation

    G07.1 C r ;     start: rotary address, radius r > 0
    G07.1 C 0 ;     cancel

Each alone in a block. One rotary axis. [F30, 66-67]

- "the amount of movement of a rotary axis specified by angle is converted
  to the amount of movement on the circumference to allow linear
  interpolation and circular interpolation with another axis." [F30, 66]
- **The C word stays in degrees** by default. DTO, bit 2 of parameter
  3454 = 1 (an option): "the rotation axis is specified by distance on an
  expanded plane". [F30, 70, 1897] **Decoder:** arc length `v = r C π/180`
  with DTO = 0, `v = C` with 1. DTO is a required declaration.
- "A feedrate specified in the cylindrical interpolation mode is the
  feedrate on the circumference." [F30, 66] **Decoder:** F is the speed in
  the unwrapped plane at radius `r`, whatever the tool's depth.
- **Arcs:** "Circular interpolation can be performed between the rotary
  axis set for cylindrical interpolation and another linear axis"; "an arc
  radius cannot be specified with word address I, J, or K", so `R` only,
  in mm or inch. [F30, 66-67]
- **Plane:** the rotary axis is given a place by parameter 1022. With 5
  (parallel to X): `G18 Z_ C_ ; G02 (G03) Z_ C_ R_ ;`. With 6 (parallel to
  Y): `G19 C_ Z_ ; G02 (G03) Z_ C_ R_ ;` [F30, 66-67].
  **Decoder:** declare 1022. The sense is that of the plane with C in the
  place of X (G18: from Z toward C is counterclockwise) or of Y (G19: from
  C toward Z is counterclockwise). Check on the manual's program (69),
  r = 57.299 so 1 degree = 1 mm, G18: from Z120 C30, `G03 Z90 C60 R30` has
  its centre at (Z90, C30) and turns from +Z toward +C: it agrees.
- The Z and infeed words are unchanged. The infeed axis is not part of the
  mapping: the tool stays on the radius it was fed to.
- Rounding: C travel "is rounded to a least input increment" of length and
  turned back to an angle [F30, 67].
- **Forbidden:** `G00` and everything that contains one ("positioning
  operations (including those that produce rapid traverse cycles such as
  G28, G53, G73, G74, G76, G80 to G89) cannot be specified"), starting it
  in G00, coordinate changes G92, G52-G59 (T: G50), changing a tool
  offset, and starting in G41/G42 (compensation starts and ends inside).
  [F30, 67-68]
- "the roll-over function is automatically disabled in the cylindrical
  interpolation mode" and rotary axis control too [F30, 67-68].
  **Decoder:** in the mode the C word is linear whatever 1.11 says.
- Cutting point interpolation (4.10, 71) is a different option under the
  same `G07.1`, which adds Y moves. **Decoder:** the dialect declares it
  off.

Law: a line of the plane is P4 (the plan's 7.1).

### 1.13 G12.1 (G112): polar coordinate interpolation

    G12.1 ;  ...  G13.1 ;       each alone. T and M: G112, G113

- "places the system in the polar coordinate interpolation mode, and
  selects a plane ... formed by one linear axis and a hypothetical axis
  intersecting the linear axis at right angles." The axes are parameters
  5460 and 5461. G17-G19 is suspended and comes back at G13.1. [F30, 58-59]
- **The C word is a length.** "The unit for coordinates on the
  hypothetical axis is the same as the unit for the linear axis (mm/inch)
  ... The axis address for the rotary axis is used as the axis address for
  the second axis (hypothetical axis)." [F30, 59]
- **Diameter or radius: the manuals disagree with themselves.** The rule:
  "Whether a diameter or radius is specified for the first axis in the
  plane is the same as for the rotary axis regardless of the specification
  for the first axis in the plane." [F30, 59; **[F0F-T]** 17; **[F0D-T]**
  22] By that rule X would be a radius. The lathe example of the same
  0i-D manual: "The X-axis is by diameter programming; the C-axis is by
  radius programming" with `X40.0`, then `G03 X20.0 C20.0 R10.0` [F0D-T,
  28], and the 16i/18i lathe manual: "Even when diameter programming is
  used for the linear axis (X-axis), radius programming is applied to the
  rotary axis (C-axis)" [**[F16]** 60-61]. The later manuals print the
  same part with `X20.0` and `R10.0` and do not say which X is [F30, 65;
  F0F-T, 23]. On 0i-D, PDI, bit 0 of parameter 5450, chooses radius (0)
  or diameter (1) for the second axis [F0D-T, 438]; the 30i and 0i-F
  pages list no PDI.
  **Decoder:** two required declarations, X and C each radius or diameter
  inside `G12.1`, taken from the machine and proved on it. No default: a
  wrong one doubles or halves the figure.
- **The zero of C.** "The hypothetical axis is at coordinate 0 immediately
  after G12.1 is specified. Polar interpolation is started assuming the
  rotation angle of 0 for the position of the tool when G12.1 is
  specified." [F30, 59] **Decoder:** the plane's first axis is the radius
  the tool is on when `G12.1` is read, at whatever C angle. The figure is
  turned with the spindle by the start angle: index C before `G12.1`.
  Which way the hypothetical axis points for a positive C word is **Not
  stated**: declare it.
- "before G12.1 is specified, a local coordinate system (or workpiece
  coordinate system) where the center of the rotary axis is the origin of
  the coordinate system must be set." [F30, 60] **Decoder:** the X offset
  must put X0 on the spindle axis; refuse otherwise. (`G12.1 X_ C_` with
  PLS, 5450#2, shifts the origin; do not post. Parameter 5464 is an error
  of the axis height; declare it 0 or its value.)
- **Allowed:** G01, G02/G03 (also G02.2/G03.2), G04, G40-G42, G65-G67,
  G90/G91, G94/G95 [F30, 60]. So **no `G00` and no `G93`**, no G54-G59,
  G52, G53, G92 [F30, 61], no change of tool or length offset [F30, 62].
- **Arc centre words:** I and J when the linear axis is X, J and K when it
  is Y, K and I when it is Z; or `R` [F30, 60]. **Decoder:** the centre
  in the C direction is `J` on an X-C lathe.
- "The polar coordinate interpolation mode ... cannot be started or
  terminated in the tool radius/tool nose radius compensation mode"; to
  end compensation "be sure to specify the polar coordinate axis" [F30,
  62].
- F is "tangential to the polar coordinate interpolation plane" [F30, 59].
  Near the centre the control slows by itself (parameters 1430, 5463)
  [F30, 63]. A line through the centre is allowed: the manual's own case
  runs X10 to X−10 at C0.1 [F30, 64]. What C does on a line exactly
  through the centre is **Not stated**: do not post it.
- "The tool moves along such axes normally, independent of polar
  coordinate interpolation" for Z and others [F30, 60].

Law: the tip on a line or arc of the face; X and C follow from it. Not P1
to P4: it is the plan's `polar` mode.

### 1.14 C axis and live tool words

- Spindle positioning (an option): entered by "a given M code (set with a
  parameter)" 4960, cancelled by 4961; positions by `C` in G00 only, in
  degrees, or by M codes from parameter 4962 in steps of 4963. In G code
  system A `C` is absolute and `H` incremental. Least command increment
  0.088 degrees. The shorter way with ROA = 1, RAB = 0. The C word is
  alone in its block. [F30, 191-195]
  **Decoder:** it indexes; it cannot feed.
- Cs contouring control turns the spindle into a feed axis. The operator's
  manual names it (27, 194) and gives **no** word for switching: the M
  codes are the builder's.
- Clamp in drilling cycles: parameter 5110 holds the clamp M code α, "The
  CNC issues the M code for C-axis unclamp (the M code for C-axis clamp
  +1)" [**[F30-T]** 75-76]. `G83 X_ C_ Z_ R_ Q_ P_ F_ K_ M_` drills the
  face, `G87 Z_ C_ X_ ...` the side; `R` "Always handled as a radius"
  [F30-T, 76].
- Live tool start, stop and speed: **Not stated**: the builder's.
- `G93` in a T system: exists in group 05 [F30, 129-130].

**Decoder:** every mode word of a FANUC mill-turn is declared from the
builder's manual.

---

## 2. Siemens SINUMERIK 840D sl, 828D, ONE

The 2013 pair of the plan is **[SPGA]** and **[SPG]**. Newer: **[S840]**
840D sl 12/2019, **[SONE]** ONE 07/2022, **[S828]** 828D 04/2026,
**[STRF]** Function Manual Transformations 06/2019. `CYCLE800`'s
semantics are in the older cycles manual **[SCYC]** 11/2006 and the
operating manual **[SBHF]** 07/2010; its argument list is the same in the
2013 and the 2026 manual.

### 2.1 CYCLE800

    CYCLE800(_FR, _TC, _ST, _MODE, _X0, _Y0, _Z0, _A, _B, _C,
             _X1, _Y1, _Z1, _DIR, _FR_I, _DMODE)

[SPGA, 712-714; S828, 994-997]

| No. | Name | Type | Values |
|---|---|---|---|
| 1 | `_FR` | INT | retraction before the swivel: 0 none; 1 machine axis Z; 2 Z and then X Y; 3 reserved; 4 maximum in tool direction; 5 incremental in tool direction |
| 2 | `_TC` | STRING[32] | swivel data record; `""` if there is only one; `"0"` "Deselect swivel data record (delete the swivel frames)" |
| 3 | `_ST` | INT | by decimal digit, below |
| 4 | `_MODE` | INT | by bit, below |
| 5-7 | `_X0 _Y0 _Z0` | REAL | "Reference point X prior to rotation" |
| 8-10 | `_A _B _C` | REAL | first, second, third rotation "acc. to setting in _MODE" |
| 11-13 | `_X1 _Y1 _Z1` | REAL | "Reference point X after rotation" |
| 14 | `_DIR` | INT | −1 smaller value of the reference rotary axis (default); +1 larger; 0 do not turn, "merely calculate swivel frame" |
| 15 | `_FR_I` | REAL | incremental retraction in tool direction |
| 16 | `_DMODE` | INT | units: 0 the plane in force stays; 1 G17, 2 G18, 3 G19 "only active in the cycle"; tens: display only |

`_ST` digits: units 0 new, 1 additive. Tens 0 do not track the tool tip,
1 track it (needs TRAORI). Hundreds 0 swivel the plane, 1 to 3 approach or
align a tool. Thousands internal. Ten-thousands, with `_DIR` = 0 only: 1
minus, 2 plus. Hundred-thousands 0 compatibility, 1 or 2 direction
selection minus or plus "optimized" (which also picks a side at the pole).

`_MODE` bits 7, 6: 00 axis by axis, 01 solid angle, 10 projection angle,
11 rotary axes directly. Bits 1-0, 3-2, 5-4: the axis of `_A`, `_B`, `_C`,
01 = X, 10 = Y, 11 = Z.

- **Order, axis by axis:** "the coordinate system is rotated about each
  axis in turn, with each rotation starting from the previous rotation"
  [SBHF, 419]. "Coding example: Axis-by-axis rotation, rotary sequence ZYX
  Binary: 00011011 Decimal: 27"; "rotary sequence around ZXZ is not
  permitted" [S828, 997]. The usual 57 = 00111001 is X, then Y, then Z.
  "Swiveling ... always involves 3 steps: Shifting the WCS before rotation
  / Rotating the WCS / Shifting the WCS after rotation" [SBHF, 417].
  **Decoder:** moving axes, so

      w = P0 + R1(_A) R2(_B) R3(_C) (P1 + v)       (57: Rx Ry Rz)

  with `P0 = (_X0,_Y0,_Z0)`, `P1 = (_X1,_Y1,_Z1)`, `v` the programmed
  words and `w` in the work offset's frame. Positive angles right-handed:
  the manuals say only "The positive direction of each rotation ... is
  shown in the help displays" [SBHF, 420]; it is the sense of `ROT`.
  **Not the same as FANUC `P1`**, which uses fixed axes.
- Solid angle: "the tool is first rotated about the Z axis and then about
  the Y axis. The second rotation starts from the first." [SBHF, 419]
  `Rz(_A) Ry(_B)`; bits 0 to 5 have no meaning. Projection and direct
  modes: do not post (the first is only described by a figure, the second
  "machine-dependent" [SCYC, 214]). Solid, projection and direct exist
  only if the builder enabled them.
- **Range:** about the first geometry axis −180 to +180, the second −90 to
  +90, the third −180 to +180 [SCYC, 217]. **Decoder:** refuse outside.
- **Which solution:** "The NC calculates two possible solutions ... 'Minus'
  → Lower rotary axis value, 'Plus' → Higher rotary axis value ... The
  reference is the rotary axis that was set as direction reference when
  commissioning"; "If one of the two positions cannot be reached for
  mechanical reasons, the alternative position is automatically selected
  irrespective of the setting of the 'Direction' parameter." [SBHF, 420]
  **Decoder:** declare the reference axis (1, 2 or none) and the travels;
  solve both, choose by `_DIR`, fall back as stated. Test vectors: head B
  ±90, table C 0-360, reference B, 10 degrees about X: minus B−10 C90,
  plus B+10 C270 [SCYC, 211]. Head A −30 to +90, table C, 20 about X:
  minus A−20 C180, plus A20 C0; 45 about X: A45 C0 for both [SCYC, 246].
- **What moves:** retraction by `_FR` first, "always executed prior to
  swiveling the rotary axes" [SCYC, 222], then the rotary axes, through
  the builder's cycle TOOLCARR. The retract positions of 1 and 2 are the
  builder's; 4 runs to the software limit. With `_ST` tens = 1 the tip is
  tracked. **Decoder:** a P4 index move at the retracted position. Feed
  or rapid of the turn: **Not stated**.
- **Afterwards:** "In the swivel cycle, the work offset (WO) as well as
  the shifts and rotations of the parameters of the CYCLE800 are converted
  ... The work offset is kept. Shifts and rotations are saved in system
  frames": `$P_TOOLFRAME`, `$P_PARTFRAME`, `$P_WPFRAME` [SBHF, 417]. On "new"
  "Previous swivel frames and programmed frames are deleted" [SBHF, 419].
  **Decoder:** `_ST` units = 0 replaces every earlier swivel and TRANS,
  ROT, ATRANS, AROT. Then X Y Z are `v`, tool along plane Z, G17 arcs and
  cycles as in three axes, law P1; the tool length acts along the swivelled
  Z (the tool carrier function), on head machines too.
- **It stays on:** "The last swivel plane remains active after a program
  reset or when the power fails. The behavior at reset and power on can be
  set using machine data." and "Every main program must begin with a
  swivel cycle with the new swivel plane" [SBHF, 417, 419].
  **Decoder:** a program's start state is unknown until it says so.
- **Reset:** `CYCLE800()`: "The swivel data record can be deselected and
  the swivel frame (WPFRAME, PARTFRAME, TOOLFRAME) can be deleted" [SCYC,
  216]; "N10 CYCLE800() ; Resetting of the swiveled plane" [SPG, 46]. It
  removes the frames; that it moves the rotary axes is **Not stated**. To
  drive to the basic position: a swivel by zero,
  `CYCLE800(1,"",0,57,0,0,0,0,0,0,0,0,0,1,0,1)` [SBHF, 416].
- **Rotary axes** "are exclusively positioned using CYCLE800" while
  swivelled [SCYC, 216]. **Decoder:** refuse a rotary word in the mode.
- Before `TRAORI`: `TCARR=0`, `PAROTOF`, `TOROTOF`, `TRAORI`, `G54` [SCYC,
  216]; post `CYCLE800()` with a zero swivel before it instead.
- A tool with an edge D > 0 and a work offset must be active before the
  first call [SBHF, 416]. On 828D the cycle is in software SW26x and SW28x,
  not in SW24x [S828, 1150].

### 2.2 TRAORI and what the tool axis does

- "the positional data (X, Y, Z) always relates to the tip of the tool.
  Changing the positions of the rotary axes involved in the transformation
  causes compensating motion ... the position of the tool tip remains
  unchanged." [SPGA, 310] Off with `TRAFOOF`.
- "The direction vector points from the tool tip toward the tool adapter."
  (`A3= B3= C3=`; components not programmed are zero.) [SPGA, 313, 318]
- **MD21104 `$MC_ORI_IPO_WITH_G_CODE`:** "= FALSE: The reference is
  provided by the G functions ORIWKS and ORIMKS. = TRUE: The reference is
  provided by the G functions in the 51st group (ORIAXES, ORIVECT,
  ORIPLANE, etc.)." [SPGA, 321; SONE, 669] Group 25: ORIWKS (standard),
  ORIMKS. Group 51: ORIVECT (standard), ORIAXES, ORIPATH, ORIPLANE,
  ORICON.., ORICURVE. [S840, 1255, 1262] The machine data's default is
  **Not stated** in the manuals read.
- "ORIAXES: Linear interpolation of the orientation axes via the shortest
  path. ORIAXESFR: Linear interpolation of the orientation axes to the
  programmed positions without consideration of the shortest path.
  ORIVECT: Large-circle interpolation (identical to ORIPLANE)." [SONE,
  672]; the 2013 and 2019 manuals have no ORIAXESFR and do not mention
  the shortest path [SPGA, 324; S840, 677].
- ORIMKS: "linear interpolation takes place between the rotary axis
  positions." ORIWKS: "the tool moves in the plane set up by the start and
  end vectors." [SPGA, 322]
- **When the great circle really runs:** "Large-radius circular
  interpolation is performed under the following conditions:" (1)
  MD21104 = 0, "ORIWKS is active", "The orientation is programmed using
  vectors (with A3, B3, C3 or A2, B2, C2)"; (2) MD21104 = 1, "ORIVECT
  or ORIPLANE is active", "The tool orientation can be programmed either as
  a direction vector or with rotary axis positions." [SONE, 693; SPGA, 343]

**Decoder:**

| MD21104 | In force | Orientation words | Law |
|---|---|---|---|
| 0 | ORIWKS | `A3 B3 C3` or `A2 B2 C2` | **P2** |
| 0 | ORIWKS | `A B C` (rotary positions) | **P3** |
| 0 | ORIMKS | any | **P3** |
| 1 | ORIVECT or ORIPLANE | any | **P2** |
| 1 | ORIAXES, ORIAXESFR | any | **P3** |

The second row is **Derived** (the listed condition is not met; without a
great circle the "change in orientation is represented in the usual way by
axial polynomials for the rotary axes", SPGA 343). Post both G codes every
time (`ORIWKS` with `ORIVECT` and `A3= B3= C3=`, or `ORIMKS` with
`ORIAXES`): the pair gives the same law for either setting of MD21104.

- With ORIAXES on a control whose manual says "via the shortest path", a
  rotary word's turns are lost: `A45 C-270` from A45 C−90 ends at A−45
  C−90 [SONE, 673]. **Decoder:** ORIAXES: the axes may take the *other
  solution*, not the words. ORIAXESFR: the words. Post `ORIAXESFR` with
  `A B C` where it exists.
- **Selecting a transformation drops the work offset.** "The control
  deselects the current frame active before the transformation"; TRAFOOF
  "deactivates all active transformations and frames ... Frames required
  after this must be activated by renewed programming." Also G40 first,
  tool length "is included in the transformation". [SPGA, 370-371; S828,
  667-668] **Decoder:** after `TRAORI`, `TRACYL`, `TRANSMIT` and
  `TRAFOOF` there is no work offset until the program writes `G54` again
  ("analog G500" [STRF, 55]). The manuals' own TRANSMIT and TRACYL
  examples do not write it again, so what stays is unclear: post `G54` in
  the next block, where both readings agree, and refuse a move before it.
- "Programming of the tool orientation must be initialized after each
  TRAORI call or the call of an adjustable work offset" [S828, 672]:
  write every rotary position after `TRAORI` and `G54`.
- **828D:** "the maximum number of axes interpolating with each other (4)
  is not exceeded ... will be rejected with alarm 8100" [S828, 672], and
  ORIVECT and ORIPLANE are not available on any version [S828, 1162,
  1189]; the text gives only `A B C` with ORIAXES/ORIAXESFR [S828, 675].
  `TRAORI` itself exists only on software SW28x, as an option [S828, 1168].
  **Decoder:** on 828D a block moves at most four of X Y Z and the rotary
  axes, law P3. No five-axis simultaneous program can be posted.
- **Near the pole the law changes.** With
  `$MC_TRAFO5_POLE_LIMIT` (on 828D `$NT_POLE_LIMIT`): end inside the
  circle: "the first axis comes to a standstill and the second axis moves
  until the difference between target and actual orientation is minimal ...
  the orientation will generally deviate from the programmed value". Path
  through the circle, end outside: "the end point is approached with axis
  interpolation ... Path deviations from the programmed setpoint
  orientation are thus unavoidable." [STRF, 189-190] **Decoder:** a P2
  block whose axis passes within the limit of the pole runs **P3** (the
  deviation is not bounded by the limit), and an end inside the limit is
  off by up to the limit. Declare the limit.
- Limits on a rotary axis can do the same: MD21180 = 1 or 2 lets the
  control change the end angles, and "the system switches to rotary axis
  interpolation" [STRF, 193]. Declare MD21180 = 0.
- Do not post ORISON, COMPCAD, COMPSURF or CYCLE832: they change the tool
  axis within a tolerance [SPGA, 342-346].

**Feed in TRAORI.** The tip's speed with F on the geometry axes. If the
orientation axes are in FGROUP: with rotary interpolation each counts at
its own FGREF; with vector interpolation at the root of the product of
the two [S840, 112]. **Decoder:** post `FGROUP(X,Y,Z)`. The time of a
block that only turns the tool is then **Not stated**: post it in G93,
where `F` is "the time required to execute the motion commands in a
block" as 1/min [SPG, 7.1].

### 2.3 TRACYL

`TRACYL(d)`, `TRACYL(d,n)`, `TRACYL(d,n,k)`; `TRAFOOF` ends it. d "Reference
or working **diameter**. The value must be greater than 1"; n data set 1 or
2; k only for type 514: "k = 0: without groove side correction, k = 1:
with groove side correction" [S828, 678]. (The 2013 manual prints k = 0
for both [SPGA, 350]: a misprint.)

- "The path of the grooves is programmed with reference to the unwrapped,
  level surface of the cylinder"; Y is the circumference, X radial, Z
  along the axis [SPGA, 349, 353]. **Decoder:** Y in mm (or inch) at
  diameter d: angle = `2Y/d` rad. X in the examples is the distance from
  the axis: d 40, floor at `X15` or `X20` [SPGA, 352; STRF, 62]. Sign of
  the turn: MD24810 = TRUE "If the direction of rotation of the rotary
  axis on the x-y plane is counterclockwise when viewed against the z
  axis"; zero: MD24800 [STRF, 49-50]. Declare both.
- **Type 512, without groove side offset:** X, Z and the rotary axis move;
  the tool stays radial through the axis. "the edges of the groove
  longitudinal to the rotary axis are only parallel if the groove width
  corresponds to the tool diameter" [SPGA, 355]. Law P4.
- **Type 513, with it:** a Y axis moves as well so the walls are parallel.
  The centre line is programmed, `OFFN=` half the groove width, and it
  "acts only when the tool radius compensation is active"; "In order that
  the tool travels to the left of the groove side, statement G42 must be
  programmed instead of G41" [S828, 679-680]. **Decoder:** the machine's Y
  comes from the control, not the program, and G41/G42 are reversed. In
  type 512 OFFN is only an allowance. Declare the type; post for 512 (or
  514 with `k` = 0) with the tool centre path and G40.
- After TRAFOOF "OFFN should be reset to zero" [SPGA, 356]. Before: Y of
  the compensation axis at zero, G40, spline ended; the frame is dropped
  as in 2.2 [STRF, 55].
- **Arcs:** the examples hold only lines, in G19. That `G2`/`G3` run in
  the unwrapped Y-Z plane is **Inferred** from "Machining of grooves with
  any path on cylindrical bodies" [SPGA, 300] and from Y being a geometry
  axis. Post lines only, or declare arcs after a proof on the machine.
- F: **Not stated** for TRACYL. Path feed "is generally composed of the
  individual speed components of all geometry axes" [S840, 107], so the
  speed on the surface at diameter d (**Inferred**).

### 2.4 TRANSMIT

`TRANSMIT`, `TRANSMIT(n)`, n 1 or 2; `TRAFOOF`.

- "A Cartesian coordinate system can be used to program these machining
  operations"; X and Y on the face, Z along the axis, mm; the control
  makes X and C [STRF, 19]. X in the examples is a radius; under diameter
  programming **Not stated**: post `DIAMOF`. Rotary zero MD24900, sign
  MD24910 [STRF, 32].
- **Arcs and compensation:** "There are no restrictions with respect to
  programmable traversing commands or active tool radius compensations."
  [STRF, 20] **Decoder:** G1, G2, G3, G41, G42 in the X-Y plane (G17).
- **The pole**, MD24911/MD24951: 0 "Pole crossing. The tool center point
  path (linear axis) must cross the pole on a continuous path"; 1
  "Rotation around the pole", X stays positive; 2, X stays negative. With
  1 or 2: "1 Linear axis traverses into pole, 2 Rotary axis turns through
  180, the other axes ... remain stationary, 3 ... exits from the pole".
  [STRF, 22-23] A corner in the pole with 0: "The control system inserts a
  traversing block ... the smallest possible rotation". [STRF, 24]
  **Decoder:** the tip's path on the face is the program in every case;
  declare the value to know the machine's motion (it is the plan's
  through-the-pole and turn-in-place pair of 2.5).
- Near the pole "the control system automatically reduces the feedrate"
  [STRF, 23]: the block takes longer than F says.
- If the tool cannot reach the axis, a cylinder around it is closed:
  alarm 21619 [STRF, 26-27].
- "If the rotary axis without transformation is used as a spindle, it must
  be switched to position-controlled mode with SPOS before the
  transformation is selected." [STRF, 34] **Decoder:** require `SPOS=`
  (and the retract) before `TRANSMIT` and `TRACYL`.
- `G0` runs along the straight line unless PTP or PTPG0 is active, when
  "the machine axes are traversed linearly" [SPGA, 366]. Do not post PTP.

### 2.5 SPOS, C axis, rotary words

- `SPOS=`, `SPOS[n]=`: "The NC block is only enabled once the position has
  been reached"; `SPOSA=` does not wait (`WAITS(n)`). Values AC, IC, DC,
  ACP, ACN; "=<value>: as DC(<value>)", 0 to 359.9999. They "induce a
  temporary switchover to position-controlled mode until the next
  M3/M4/M5/M41 to M45". `M70` / `Mn=70` "switches the spindle directly to
  axis mode"; writing the axis name also does. [S840, 117-120]
  **Decoder:** `SPOS=90` is the shorter way from standstill; from a
  turning spindle it goes on in the direction it has [S840, 121]. Post
  `SPOS=ACP()` or `ACN()`.
- Rotary axis: `DC` shortest, at most 180; `ACP` positive ("counter-
  clockwise"), `ACN` negative; 0 to 360; more than a turn with G91 or IC;
  the sense of positive is machine data [S840, 157]. The name of the C
  axis and the live tool's spindle number are the builder's: `M3 S…`,
  `M2=3 S2=…` with declared numbers.

### 2.6 A laser under TRAORI (840D sl)

**[SFB2]** Extended Functions, 09/2011; **[SSF]** Special Functions, 08/2018;
**[SSYN]** Synchronized Actions, 07/2021.

| Word | Meaning | Source |
|---|---|---|
| `$A_OUT[n]=1`, `=0` | digital NC output, "can be set block-synchronously in the part program" | [SFB2, 30, 35; SSF, 748] |
| `$A_OUTA[n]=v` | analog NC output: "the corresponding voltage value in millivolts"; these outputs "are used in particular for grinding and laser machines" | [SFB2, 31, 43, 46] |
| `WHEN TRUE DO $A_OUTA[n]=v` | the same with the next block: a synchronized action without `ID` "applies as long as the main run block following the synchronized action is active"; `WHEN`: "the action is executed once" | [SSYN, 20, 21; form as SPG, 356] |
| `G642`, `CTOL=`, `OTOL=` | the path runs on, rounded "within the maximum permissible path deviation"; contour and orientation tolerance in mm and degrees "until they are reprogrammed" | [SPG, 309, 315; SPGA, 488-489] |
| `STOPRE` | "The preceding block is halted in exact stop (as with G9)" | [SPGA, 467] |
| `G4 F_` | dwell in seconds | [SPG, 387] |
| `CLC(1)`, `(2)`, `(3)`, `(0)`, `(-1)` | clearance control on along the tool, on along a programmed vector, off, off with its offset taken back | [SSF, 739-740] |
| `CLC_GAIN=` | multiplies its gain; 0 holds the offset it has; acts from the next block | [SSF, 744-745] |
| `CC_FASTON(..)`, `CC_FASTOFF` | a digital output switched by `G0` and `G1` themselves, at the point to a fraction of a cycle | [SSF, 890-900] |

**Decoder:**

- "The axis stops between the two blocks" when "the following block does not
  contain a path movement" [SPG, 316]: with the beam on, an output on a block of
  its own would burn there. The power that changes on the way is a synchronized
  action directly before its move; with one active even a block without movement
  "is included and also executed" [SPG, 317], so nothing stands between.
- `G642` keeps `CTOL` and `OTOL` only where MD20480 $MC_SMOOTHING_MODE says so, with
  the option "Polynomial interpolation" [SPG, 309, 315]: declare it. Both are
  counted in every block. With `G60`, as a milling program has it, the head
  would stand still at every block end.
- **A leaning head and its height sensor.** Along the tool, the usual way, "the
  machining point on the workpiece surface is shifted during compensation
  movements" once "the tool orientation is no longer perpendicular to the
  workpiece surface"; along a vector square to the sheet it is not [SSF, 729].
  Post `CLC(3)` with the three direction axes (MD62528) at 0, 0, 1. The largest
  angle between the vector and the tool is MD65520 [SSF, 735]; up to which tilt
  the sensor reads the sheet at all is **Not stated**, it is the sensor's:
  declare it.
- `CLC( )` with the beam on "will induce a drop in velocity"; "if necessary,
  clearance control can be blocked and then re-enabled via the programmed gain
  factor" [SSF, 740]. Post `CLC(3)` with `CLC_GAIN=0` before the beam is fired,
  the gain over the cuts it is wanted on, and `CLC(-1)` after the beam.
- `CLC(3)`: "The evaluation of the sensor collision signal is deactivated"
  [SSF, 739]. The machine has to stop for it by other means.
- An output keeps its value when the program is stopped: "At the end of the
  program or on RESET, a specific default value can be assigned by the PLC user
  program to every digital output" [SFB2, 36]. A modal synchronized action does
  not help, a RESET aborts it [SSYN, 130]. The PLC has to take the beam's output
  back in an NC stop, at a RESET and at an alarm (DB10 DBB4, "disable digital NCK
  outputs" [SFB2, 35]); a fault of the NCU sets it to 0 V [SFB2, 32]. Declare it.
- `CC_FASTON` "will only run correctly with deactivated transformation. There
  is no monitoring function." [SSF, 902] Do not post it under `TRAORI`.
- Which outputs the beam, its power and its gas are on is the builder's; so are
  M codes for them.

---

## 3. Haas NGC

**[HM20]** and **[HM23]** Mill Operator's Manual 2020 and March 2023
(96-8210 rev. T), **[HU20]** UMC supplement 2020, **[HL23]** Lathe
Operator's Manual March 2023 (96-8910 rev. T), **[HL18]** the same,
December 2018 rev. J. Haas's web pages for single codes refused the
request and were not read.

### 3.1 G234

    G234 H_ [X_ Y_ Z_]      group 08, modal

- "TCPC makes sure that this coordinate system remains fixed relative to
  the table; when the rotary axes rotate, the linear coordinate system
  rotates with them." [HM23, 395] **Decoder:** X Y Z are the tip in the
  active work offset, turning with the table.
- "TCPC G-code is programmed from the tool tip ... maintains a static tool
  tip position through **rotary feed moves**. NOTE: Tool tip position is
  **not maintained during rapid rotary moves**. Do not program rapid moves
  while TCPC is active." [HM23, 395; HL23, 387]
  **Decoder:** `G00` with a rotary word under G234 is not P3; treat it as
  P4 with independent axes. The post writes no `G00` with a rotary word
  under G234. (The same manual starts the mode with linear-only rapids:
  "The example below has a rapid G00 XYZ move after the G234 H code", 396.)
- **The start angles.** "NOTE: The rotary axes must be at 0 before
  commanding G234." stands in the sections for the VR and GM-2-5AX [HM23,
  395] and the VMT [HL23, 387]. The UMC section does not have it, and the
  2020 example starts at `B47.137 C116.354` [HM20, 396; HU20, 19].
  **Decoder:** post the start at rotary zero, which satisfies both.
- "An H-code must ... be placed on the same block"; needs a work offset;
  not with G254; G28, G29, G53, M06 ignore it [HM23, 399-400]. Cancelled
  by G43, G44, G49, M02, M30, reset, hand jog, emergency stop, program
  list [HM23, 399]. Page 395 says "G49, G42, and G44": do not use cutter
  compensation in the mode.
- After G234 the first move re-states the position: "it is safest to
  establish a new XYZ" [HM23, 396]. Whether the G234 block itself moves
  when it has no axis word is **Not stated**.
- **Between block ends the tool axis is Not stated** in any of the five
  manuals. What is: "However, a linear move at a high feed rate forces the
  axes to arrive at the commanded position at the same time" [HM20, 244],
  "All axes will start and finish motion at the same time" for G01 [HL23,
  306], and the program gives rotary angles. **P3** therefore, still
  **Assumed**, as the plan has it.
- Feed: "if your mill supports Tool Center Point Control (G234), you may
  use G94 (feed per minute)"; else "G93 inverse time feed mode must be in
  effect for simultaneous 4- or 5-axis motion"; "maximum G93 F value of
  45000" [HM20, 244]. Whether F in G94 under G234 is the tip's speed on
  the part is **Not stated**; post G93.

### 3.2 G254, G255

As the plan's 6.4, confirmed in the 2020 and 2023 editions [HM20, 398-401;
HM23, 400-404]. One contradiction inside the manual: note 5 says "Cancel
G254 with G255 immediately after use and before ANY rotary motion", but
the example turns `B90. C-90.` after `G53 Z0.` with G254 active [HM20,
400]. **Decoder:** follow the note.

### 3.3 G268, G269, G253: the tilted plane

The plan does not have these; they are in the same mill manuals.

    G268 X_ Y_ Z_ [I_ J_ K_ Q_]     G269 cancel     G253 (alone)

"X - Feature coordinate system origin X coordinate in the WCS ... *I -
Rotation of feature coordinate system about working coordinate system X
axis [J: Y, K: Z] ... *Q - Qnnn is used to define the order ... The
default value used if Q is omitted, Q321 rotates about Z, then Y, then X.
Q123 rotates about X, then Y, then Z." [HM20, 402; HM23, 405]

- Group 02 on the mill, 14 on the lathe [HM23, 405; HL23, 402].
  **Decoder:** on the mill it shares the group of G17-G19: what a `G17`
  inside does is **Not stated**. Post none between G268 and G269; use G17
  arcs with the plane set before.
- **Fixed axes** (**Inferred**): the angles are "about working coordinate
  system" axes, and the examples set the spindle by `B30. C45.` for `I0
  J30. K45. Q123` [HM20, 404]. With the standard table senses the tool
  axis at B30 C45 is `Rz(45) Ry(30) ez`; fixed axes give the same, moving
  axes `Ry(30) Rz(45) ez` do not. So Q123 is `M = Rz(K) Ry(J) Rx(I)`, and
  the default Q321 is `M = Rx(I) Ry(J) Rz(K)`. **Always post Q.** The
  default differs from FANUC's (Q123).
- "Before activating G268, G43 Tool Length Compensation, must be
  activated. ... Calling G268 only establishes the feature coordinate
  system. It does not cause motion in any axis. After calling G268 the
  current position of the spindle must be recalled." [HM20, 403]
  **Decoder:** the order is the reverse of FANUC's (length first). The
  block after it gives X Y Z.
- "Canned cycles and G-codes work normally within the feature coordinate
  system." [HM20, 403]
- Without I J K: "The feature coordinate system plane will be the plane
  normal to the spindle axis at the moment G268 is called" [HM20, 403];
  its X direction is **Not stated**: do not post that form.
- `G253` "used to orient the spindle normal the feature coordinate system.
  This code can only be used while G268 is active" [HM20, 397]. Which
  solution it takes, at what speed, and what the linear axes do: **Not
  stated**. Do not post it; position B and C before G268, as the second
  form does.

### 3.4 G107 on the mill

`G107 [A_] [Y_] [Q_ | R_]`: R radius, Q diameter, group 00; `G107` alone
cancels [HM23, 372, 337]. "translates all programmed motion occurring in a
specified linear axis into the equivalent motion along the surface of a
cylinder". **Decoder:** `G107 A0. Y0. R0.75`: Y words become A by `Y/R`
rad; the word stays a length. "**all** programmed motion ... An existing
linear-axis G-code program can be cylindrically mapped": arcs are included
by those words, and the lathe manual shows them (3.5). Which way positive
Y turns the axis: **Not stated**. Feed: "can either be synchronized with
or be independent of" Settings 34 and 79: the rule is **Not stated**, use
G93 or the wrapped joints.

### 3.5 Lathe: G107, G112

**`G107 Y_ C_ Q_|R_`**: "Enable G107 mode with Y-axis as linear and C-axis
as rotary axis. If address code R or Q is not specified, an alarm is
generated. G107 R/Q; change the radius of the mapping cylinder. G107;
Disables the G107 mode." [HL23, 365]
**Arcs run:** "The following program O00555 use I,J and K for the arc
center point for the 0.500" radius in the corners. Program O00556 uses the
R". Both use G41 and `G03 Z-5. Y-0.5 J0.5` [HL23, 365-366].
**Decoder:** Y a length on the cylinder of diameter Q, `C = 2Y/Q` rad;
arcs in the Y-Z plane by J K or R. **Derived** from the example: from
(Y−1, Z−4.5) round the centre (−0.5, −4.5) to (−0.5, −5), Y toward Z is
counterclockwise = G03, the sense of G19. The example writes no G19; post
it. X stays an ordinary (diameter) word. G98 feed; brake released (`M15`)
before.

**`G112`** … **`G113`** (group 04), XY to XC:

- "Once G112 is active, all motions are programmed with XYZ and **C cannot
  be used. All X values are in radius** when using G112." [HL23, 224]
  **Decoder:** the second word is `Y`, not C as on FANUC. X is a radius
  only between G112 and G113.
- "the control uses the G17 XY for G01 linear XY strokes and G02 and G03
  for circular motion" [HL23, 367]; arcs in G17, G18, G19 and G40-G42 are
  available [HL23, 223-224]. Post `G17` before and `G18` after, as both
  examples do.
- `G98` "must be selected" [HL23, 224].
- "Programmed moves should always position the tool centerline. Tool paths
  should **never cross the spindle centerline**." [HL23, 223]
  **Decoder:** refuse a block that meets X0 Y0. Two parallel passes
  instead.
- The start position is given in X and C (`X2.35 C0.`) before G112; the
  examples start at C0. What another start angle does: **Not stated**;
  start at C0.

### 3.6 Lathe: C axis, live tool, Y

- 2018: "M154 engages the C-Axis and M155 disengages the C-Axis." [HL18,
  185, 362] 2023: no M154 or M155 anywhere; "The lathe automatically
  engages/disengages the C-Axis when the axis is commanded or jogged."
  [HL23, 225] **Decoder:** accept both; the dialect declares which the
  software has.
- C absolute, `H` incremental [HL23, 225]. Modulo or shortest way: **Not
  stated**; the plan's linear reading stands.
- Feed in G98 with C: "the control must know the diameter of the part
  being worked in the C-axis": Setting 102, so that "the surface feed rate
  on a spindle cut will be exactly the feed rate programmed" [HL23, 456,
  306]. **Decoder:** declare Setting 102, `s = D/2 × ΔC`. The 2023 lathe
  G-code list has **no G93** [HL23, 298-303].
- `M14`/`M15` spindle brake on, off; `M114`/`M115` for the second spindle
  [HL23, 410, 423]. "The brake unclamps automatically any time C-Axis
  motion for positioning is commanded." [HL23, 293]
- `M133`/`M134`/`M135` live tool forward, reverse, stop, `P` = rpm (not
  S) [HL23, 426]. "The live tool drive automatically turns itself off when
  a tool change is commanded." 6000 rpm maximum [HL23, 233].
- `M19 P_` whole degrees or `R_` two decimals, 0 to 360, a negative value
  goes to 0 [HL23, 411]. `M219` the same for the live tool [HL23, 235].
- Y: no activation word; "Mill type cutter compensation can be applied in
  both G17 and G19 planes"; the Y axis goes to centre after a tool change;
  `G28 U0` with Y above centre is alarm 560 [HL23, 291-293]. Post `G53 X0
  Y0`, then `G53 Z0`.
- Cycles: G81-G89, G95, G186 axial; G241-G249, G195, G196 radial [HL23,
  293, 304].

---

## 4. LinuxCNC 2.9

Branch 2.9 at commit `401819e856a393cc26a677067687d0584f37f9a2`. Paths
are in the repository; line numbers are of that commit.

### 4.1 Switching kinematics

- "Kinematics switching is controlled by the motion module input HAL pin
  *motion.switchkins-type*. The floating point pin value is truncated to
  integer and used to select one of the provided kinematics types. The
  zero startup value selects the type0 default kinematics type."
  [`docs/src/motion/switchkins.adoc`, "HAL Pins"]
- "When a kinematics type is changed, the G-code must also issue commands
  to *force synchronization* of the interpreter and motion parts of
  LinuxCNC. Typically, a HAL pin 'read' command (M66 E0 L0) is used
  immediately after" [the same, lines 33-37]. The pair is

      M68 E3 Q1     (motion.analog-out-03, wired to the pin in HAL)
      M66 E0 L0

- **What the number means depends on the module's `sparm`.** By default
  type 0 is the module's own (tool-centre-point) kinematics and 1 is
  identity; `KINEMATICS = xyzac-trt-kins sparm=identityfirst` exchanges
  them [the same, "Switchable Kinematic Modules"].
- **What M428 and M429 mean depends on the configuration.** The document
  "suggests" M428 = type 0, M429 = type 1. In the shipped configurations
  (`configs/sim/axis/vismach/...`):

  | Configuration | M428 | M429 | M430 |
  |---|---|---|---|
  | `5axis/table-rotary-tilting` (xyzac, xyzbc; `identityfirst`) | type 1: tool centre point | type 0: identity | type 2: user |
  | `5axis/bridgemill` (5axiskins) | type 0: tool centre point | type 1: identity | type 2 |
  | `millturn` | type 0: **mill** | type 1: **turn** | |

  They are remaps to `428remap.ngc` and so on, each `M68`, `M66 E0 L0` and
  a check of the pin (`HAL_PIN_VARS = 1`).
  **Decoder:** the plan's declared command pair is right (its Q6). Declare
  per machine: the word, the mode it selects, and the mode at program
  start (tool centre point by default, identity with `identityfirst`).
  Never read the meaning from the number.
- At the switch the joints do not move; the pose is recomputed:
  `kinematicsForward(joint_pos..., &carte_pos_cmd)`, `tpSetPos(...)`
  [`src/emc/motion/control.c`, 297-344]. **Decoder:** X Y Z jump to the
  new meaning at the same joints. The post writes a full absolute
  position after the switch.
- "coordinate system offsets (G92, G10L2, G10L20, G43, etc) are generally
  applicable only for the type 0 default startup kinematics type. When
  switching kinematics types, it may be *important* to either reset all
  offsets prior to switching or update offsets" [switchkins.adoc, "Offset
  considerations"]. Axis limits too are those of one type. **Decoder:**
  the work offset stays in force and is applied in the new meaning. The
  post switches at a retracted position with the rotary joints at 0, where
  both kinematics agree up to the rotation point offsets, and re-states
  `G54` and `G43`.
- The kinematics' tool length is a pin. In the shipped trunnion files
  `motion.tooloffset.z` drives `xyzac-trt-kins.tool-offset`
  [`xyzac-trt.ini`], used as `dz + dt` [`trtfuncs.c`, 207-240].
  **Decoder:** tool centre point needs `G43 H_` active; without it the
  length in the kinematics is zero.
- `M66` "updates the #5399 variable".

### 4.2 The pose is interpolated, not the joints: P3

This was **Assumed** in the plan's 3.1. It is so:

- The planner's line holds three parts, X Y Z, A B C, U V W, each from
  start pose to end pose: `pmLine9Init` [`src/emc/tp/tc.c`, 683-707],
  built by `tpAddLine` from the goal pose [`src/emc/tp/tp.c`, 2047-2086].
- The position at a given progress: `pmCartLinePoint(&line.xyz, progress *
  line.xyz.tmag / tc->target, &xyz)` and the same with `line.abc` [`tc.c`,
  406-416]. Both are proportional to the same progress. **Derived:** tip
  linear, rotary angles linear, in the same parameter: **P3 exactly**, at
  any speed profile.
- The block's length `target` is the X Y Z length if not zero, else U V W,
  else A B C [`tc.c`, 600-611].
- Each servo cycle: `tpRunCycle`, `tpGetPos(..., &carte_pos_cmd)`,
  `kinematicsInverse(&carte_pos_cmd, positions, ...)`, then
  `cubicAddPoint` per joint [`control.c`, 1335-1372]; the joints are
  splined only between those points [1385-1390].
- With identity kinematics the same line is linear in the joints: P4.
- An arc: X Y Z on the arc, A B C linear in arc length [`tc.c`, 417-430].
- `G0` is the same line [`src/emc/task/emccanon.cc`, 1038-1062]: P3 or P4,
  coordinated.

**Blending.** In G64 the pose is rounded between blocks. "If we have any
rotary axis motion, then don't create a blend arc" [`tp.c`, 1644-1646], so
rotary blocks use the older parabolic blend. The merging of near-straight
blocks (G64 with a tolerance) skips blocks that change A B C
[`emccanon.cc`, 969-1026]. **Decoder:** declare the path mode; post `G61`,
or `G64 P_ Q_` with P inside the tolerance.

### 4.3 Rotary words

- Unwrapped: the word is the end position on an endless scale [`src/emc/
  rs274ngc/interp_find.cc`, 297-305]. Linear, as the plan has it.
- `WRAPPED_ROTARY = 1`, absolute mode [`interp_find.cc`, 96-108]:

      neg    = the word's sign bit is set        (so A-0 is negative)
      error if word <= -360 or word >= 360
      result = |word| + 360 floor(current/360)
      if not neg and result < current: result += 360
      if neg     and result > current: result -= 360

  **Decoder:** use exactly this. A word equal to the present angle does
  not move. `A-90` from 0 turns −270 (to the angle 90), not −90. In `G91`
  the word is added without any of it [365-372].
- `G53` takes rotary words as machine angles; a wrapped axis there uses
  the sign of the word as given [202-212].

### 4.4 Feed

- G94: any X Y Z (or U V W) travel: the length is X Y Z alone, rotary axes
  left out: "a combnation move is handled like a linear move, except that
  the angular axes are allowed sufficient time" [`emccanon.cc`, 821-855].
  Rotary only: `√(da² + db² + dc²)` degrees at F degrees per minute
  [807-819]. **Decoder:** as the plan's 4.4. Under tool centre point
  kinematics X Y Z is the tip, so F is the tip feed (now **Read**).
- The speed is cut so that no *axis* passes its `[AXIS_L] MAX_VELOCITY`
  [785-855]; that is the pose's axes, not the joints. **Decoder:** the
  joints' limits under tool centre point kinematics must be kept by the
  program's own feed.
- G93: `rate = length × F` with the same length rule [`interp_inverse.cc`,
  93-135; `interp_find.cc`, 644-671], so `T = 1/F` minutes for lines,
  arcs, and rotary-only blocks alike. F on every G1, G2, G3.
- G94 after G93 sets the feed to zero [`interp_convert.cc`, 2255-2262]:
  write F.

### 4.5 A head-head machine: `5axiskins`

"kinematics for XYZBC 5 axis bridge mill"
[`src/emc/kinematics/5axiskins.c`, 1-48, 71-122].

- With `L` = the pin `5axiskins.pivot-length` plus the joint W, the pose is
  `X = JX + L sin B cos C`, `Y = JY + L sin B sin C`, `Z = JZ + L − L cos B`
  (`fiveaxis_KinematicsForward`, with `s2r(L, C, 180 − B)`).
- "The direction of the tilt axis is the opposite of the conventional axis
  direction" (its note 10). **Derived:** the tool's axis is `(−sin B cos C,
  −sin B sin C, cos B)`: C turns about +Z, B about **−Y**.
- "pivot_length hal pin must agree with mechanical design ... and augmented
  with current tool z offset (typ: mechanical_pivot_length +
  motion.tooloffset.z)" (note 1). **Derived:** with `P` the distance from the
  gauge line up to the pivot, the pose is the tool's tip with its length added
  to Z, which `G43` takes off again: X Y Z in the program are the tip.
- W is required (`REQUIRED_COORDINATES "XYZBCW"`) and lengthens the pivot.
  **Decoder:** W stands at 0 and is not written; declare it.
- Type 0, at startup, is `5axiskins` itself unless `sparm=identityfirst`
  (`switchkinsSetup`). **Decoder:** a program that moves joints first states
  the identity type before anything else.

**A torch.** "Torch On (output) ... Usually connected to `spindle.0.on`", "Arc OK
(input) ... Usually connected to one of the motion.digital-<nn> pins for use
from G-code with M66" [`docs/src/plasma/plasma-cnc-primer.adoc`, "I/O Pins For
Plasma Controllers"]: `M3 S1`, `M5`, `M66 P_ L3 Q_`. "If the timeout is exceeded,
the wait is interrupt, and the variable #5399 will be holding the value -1"
[`docs/src/gcode/m-code.adoc`, M66].

**`G64 P_`**: "the actual path will be no more than P- away from the programmed
endpoint"; "Set Q to zero to disable the 'Naive CAM Detector'"
[`docs/src/gcode/g-code.adoc`, G64].

**A laser.** The outputs of `docs/src/gcode/m-code.adoc`; what they are wired to
is the machine's HAL.

| Word | Meaning | Lines |
|---|---|---|
| `M68 E_ Q_` | "set an analog output immediately"; it "will break blending" | 478-500 |
| `M67 E_ Q_` | "set an analog output synchronized with motion": "The actual change of the specified outputs will happen at the beginning of the next motion command" | 451-476 |
| `M64 P_`, `M65 P_` | a digital output on, off at once, breaking blending | 365-397 |
| `M62 P_`, `M63 P_` | on, off with the next motion command; "If there is no subsequent motion command, the queued output changes won't happen" | 365-388 |
| `M7`, `M8`, `M9` | coolant outputs, which "can be used to turn on any output via G-code" | 203-212 |

**Decoder:** the power is `M68` with the beam off and `M67` directly on the way;
`M3 S1` and `M5` let the beam out and stop it. The S word cannot carry the power on
the way: the task waits for the motion before it (`src/emc/task/emctaskmain.cc`,
`emcTaskCheckPreconditions`). A height follower is let go with `M62`, held with
`M63`, and stopped for certain with `M65` once the beam is off, since after the
last cut no motion command follows the `M63` but the way up. An abort stops the
spindle, and so the beam (`emcSpindleAbort`, `src/emc/task/emctask.cc` and
`emctaskmain.cc`), and leaves the digital outputs: `M65` for the gas and the
follower stand at the program's start. A pause and a held feed stop neither: the HAL
has to stop the beam then. The documentation has no word for a height sensor,
its tilt, or a focus: the first two are declared, the focus stays where the head
holds it.

### 4.6 No tilted plane, cylinder, polar or C-axis words

The 2.9 G-code reference (`docs/src/gcode/g-code.adoc`) contains no G68.2,
G43.4, G53.1, G7.1 or G12.1. The `millturn` simulation shows the shipped
way to a mill-turn: a rotary joint A "can be used as an axis and as a
spindle", `M428` for milling, `M429` for turning, each also loading limits
and a work offset (G59.1, G59.2) [`configs/sim/axis/vismach/millturn/
README`]. **Decoder:** declared per configuration.

---

## 5. Centroid CNC12

**[C420]** mill v4.20, **[C542M]** mill and **[C542L]** lathe v5.42+.

- **G43.3** "applies positive tool length compensation ... just like G43,
  but also with additional X and Z compensations due to 5th-axis tilt ...
  available only on those machines configured with a triangular rotary
  5th-axis (see Parameter 166) ... equivalent to G43 as long as the
  5th-axis is not tilted (i.e. local position is 0). G49 cancels this
  compensation mode." [C542M, 249] **Decoder:** length along the tool for
  a B tilt about Y. Between block ends **P4** (no tip path is promised).
- **G43.4** "any feed move (G1) will be made such that the tip of the tool
  moves in a straight line (this typically causes the Z-axis to move up
  and down during the move). G43.3 Compensation applies in this mode."
  [C542M, 250] That is the whole text, the same in v4.20. **Not stated:**
  the tool axis between block ends; whether G0, G2, G3 are covered; the
  frame of X Y Z when a table axis turns; what cancels it; the feed.
  Assumed: **P3**; cancel with G49 (stated for G43.3); post G1 only and
  G93.
- **G68.1, TWCS: a plane function exists.** "G68.1 turns on Transformed
  Work Coordinate System during a job. G69 turns it off." [C542M, 256;
  C420, 225] "This section only applies to Articulated Head machines with
  the TWCS feature enabled via Parameter 166 ... the shown positions are
  transformed based on the position of the B-axis (5th-axis) ... Ordinary
  three-axis move types ... will be automatically transformed": G0-G3, the
  drilling cycles, M25, coordinate rotation and cutter compensation; not
  M91, M92, M105, M106, M128 [C542M, 59]. It can also be on by the WCS
  table (`TWCS=Yes`) without a word in the program. Parameter 166 = 17665
  [C542L, 319; C542M, 369].
  **Decoder:** the plane is X-Z turned by B about Y; words are tip
  coordinates in it, P1. The place of the origin, the sign, and the length
  offset to combine with are **Not stated**: do not post it. The dialect
  must declare that the selected WCS has `TWCS=No`.
- Tilted head, no TWCS: using G73-G89 "when the B-axis is not 0 is an
  error and will cancel the job";
  G173, G174, G176, G181-G185, G189 drill along the tilted tool [C542M,
  259, 274]. **Decoder:** refuse G81 with B ≠ 0; post the moves.
- **Rotary words.** The only settings are display: parameter 91-94 and
  166-169 bit 0 rotary (degrees, not converted by G20/G21), bit 1
  "Wrap-around" "is shown on the DRO" [C542M, 345]. No shortest-way rule
  exists in either manual. `M151 /A` "will reset a specified rotary axis
  position to less than one revolution" of the machine position [C542L,
  252]. **Decoder:** linear, still **Assumed** (absence of a rule). After
  M151 the position is modulo 360.
- **G93** `T = 1/F` minutes, modal to G94, or 1/F seconds with bit 3 of
  parameter 56 [C542M, 272; C542L, 290]. **G93.1** replaces the program's
  F when smoothing is on (P220 = 1): not posted. Parameter 86 > 0 merges
  short moves [C542M, 344]: declare 0.
- **Lathe C axis:** `M51` enable, `M50` disable, a locked option, axis 3
  or 4 labelled C with bit 4 of its parameter; "usually modified using a
  custom" macro that stops the spindle and unwinds with M151 [C542L,
  242-243]. No G112, G12.1, G7.1 or G107 in v4.20 or v5.42; live tool
  words are the builder's. The C axis is off outside a program unless
  parameter 458 is 1 [C542L, 331]. **Decoder:** degrees, P4, wrapped
  joints or short lines only.

---

## 6. Bevel heads: Hypertherm EDGE Connect / Phoenix

**[HYP]** EDGE Connect Programmer Reference, 809550 rev. 6.1; **[HYPI]**
Phoenix 9.76.0 Installation and Setup, 806410 rev. 11. QtPlasmaC's manual
has no bevel head. WinCNC 3.0 has only "A# sets the torch bevel angle" in
`L38` (torch on) [WinCNC Users Guide rev. 3.14, 157], with no motion
words, sign or path rule: not enough to post.

**The heads.** "Phoenix calls this type of bevel head a Dual Tilting
Rotator" (ABXYZ: tilts A about X and B about Y) and "a Tilt-Rotator" (AC:
C about Z, then the tilt A) [HYPI, 54]. "In a standard orientation, the A
axis rotates about the X axis, the B axis rotates about the Y axis, and
the C axis rotates about the Z axis" [HYPI, 53]; the positive senses are
only drawn. The transformation is per machine [HYP, 74].

| Word | Meaning | Source |
|---|---|---|
| `G00 A_` | "Sets tilt angle as a preparatory command", degrees | [HYP, 68, 76] |
| `G01 X_ Y_ A_`, G02, G03 | "BACF allows the tilt axis to change position in parallel with X and Y motion ... The A angle is reached at the end of the segment." | [HYP, 76] |
| `G01 X_ Y_ C_` | "RACF allows rotate angle change on the fly interpolated along with X, Y motion"; described for tube | [HYP, 76] |
| `G01 A_ F_`, `G01 C_ F_` | tilt or rotate alone, "F in RPM. F is required" | [HYP, 9-10] |
| `G00 C180-`, `C-180-` | "Rotate Axis offset 180 degrees will continue to rotate in the proper direction" | [HYP, 9] |
| `M29`, `M28` | follower on, off: "enable automatic control of C axis" | [HYP, 13] |
| `M90`, `M90-` | "Aligns Rotator to Tangent angle of next cut segment"; `M90-` "when not using shortest path motion" | [HYP, 68] |
| `M75`, `M76` | tilt, rotate to home, rapid | [HYP, 15] |
| `G93 X_` | "Bevel consumable correction. Adds or subtracts a value from the Bevel Pivot Length parameter used only with ABXYZ bevel heads" | [HYP, 12] |
| `G41 Dn`, `G42 Dn`, `G43 Dn`, `G59 Dn X_` | kerf from a table of 200, changed between passes | [HYP, 11, 76] |
| `FA_` | ms by which C may lag at a corner with the follower on | [HYP, 9] |
| `M07`, `M08` | cut on, off | [HYP, 13] |

**Decoder:**

- **`G93` is not inverse time here**, `G43` is not tool length and `G59`
  is not a work offset. A decoder shared with a mill dialect must not read
  them.
- With the follower on, C is a function of the path: the tangent of the
  segment. The tilt A is then the bevel angle across the cut: the
  geometry of the plan's 9.2 with `φ = |A|`. Which side a positive A
  leans to, left or right of travel, is **Not stated**: declare it.
- With `M28` C is modal and moves only by its word.
- The tilt is linear in the segment: "Performs Linear Interpolation of
  Tilt angle along line segment" [HYP, 9]. On a straight segment C is
  constant and A linear: the tool axis turns in one plane at a constant
  rate, which is P2 and P3 at once. On an arc with the follower C turns
  with the tangent: neither.
- X Y are the torch centre point. On a tilt-rotator without
  transformation that holds because "the torch center point is directly in
  line with the tilt and rotate axes" [HYP, 74]; on ABXYZ the control
  moves X, Y and Z "to maintain the tool point when positioning the bevel
  head" [HYPI, 112] with the Bevel Pivot Length. Whether that point is at
  the plate's top surface depends on the height set-up: declare it.
- "BACF is not supported for dual tilting bevel mechanical designs" [HYP,
  76]: there `A` is set with G00 between cuts only.
- F is mm or inch per minute for a segment with X Y, and **rpm** for a
  tilt or rotate alone.
- "a corner loop is used by the CAM software to reposition the bevel head
  when the cutting angle changes between two cuts" [EDGE Connect
  Installation and Setup, 809340 rev. 1, 249]: the plan's corner loops
  are what the maker expects. The tilt changes on the loop, or with the
  arc off.
- No word moves the height during a cut: `G00 Z T`, the only Z word, is
  "Manual mode only" [HYP, 9], and the cut height is set before or by `M07`
  [HYP, 49, 59]. **Derived:** the pivot stays at one height while `A` changes.
  "The A angle is reached at the end of the segment" [HYP, 76], so a change can
  be spread over several segments, each with its own `A`; they place the pivot
  in X and Y and do not change its height.
- Height control on a tilted torch: only V600 and V607 are named as
  supported in bevel cutting on XPR, after `M07` [HYP, 60]; their use is
  the cut chart's.

**The program round a cut.**

| Word | Meaning | Source |
|---|---|---|
| `M36 T_`, `M37 T_` | process and station select | [HYP, 14] |
| `G59 V5xx F_` | selects the cut chart; `V509 F<record>` for XPR | [HYP, 31, 57] |
| `M07 CHT_ PHT_ PTO_` | XPR: cut height (0.02 to 2 in), pierce height (50 % to 400 % of it, "specified as an absolute value"), pierce time (0.001 to 10 s); "remain in effect until the next M07" | [HYP, 59-60] |
| `G59 V603`, `V602`, `V601` | Plasma 1 on other supplies: cut height (to 1 in), pierce height factor (50 to 400 %), pierce time (to 9 s) | [HYP, 49] |
| `M50`, `M51` | disable, enable torch height control | [HYP, 14] |
| `G91` | incremental; every sample program is, with I J from the arc's start | [HYP, 33-34, 65-66] |
| `M02` | end of program | [HYP, 12] |

- `M07` starts "an initial height sense (IHS), then retracts to the Transfer
  Height ... then the torch moves to the Pierce Height for the duration of the
  Pierce Time" [809340 rev. 5.2, 143]. It touches the plate, so there is no
  start over an open kerf. After `M08` "the THC raises the torch to the retract
  height" [the same, 176]. **Decoder:** the program has no Z; the
  heights are the words', the lift is declared.
- **Derived:** the lifter moves the head straight up and down. From pierce
  height to cut height a beam at `φ` moves `Δh tan φ` over the plate.
- "The G41 (Enable Left Kerf Compensation) or G42 ... must immediately precede
  the M07" [HYP, 33] is for programs the control offsets. The sample marking
  program fires without either [HYP, 66]. An XPR loads the kerf from the chart
  at `M07` [HYP, 57], so a program that carries the beam's own path is written
  with `G40` and no `G41`.
- I J in `G90` is **Not stated**: post `G91`.
- An A word with a rotator word in one block is **Not stated**, and `C_` in a
  cut is described for tube only [HYP, 76]: post the follower instead.
- `M90` "Aligns rotator to tangent angle of next cut segment"; `M90-` is for
  "when not using shortest path motion" [HYP, 68]. **Derived:** `M90` takes the
  shortest way; which way round for exactly half a turn is **Not stated**.
- "Two types of corner loops": linear and arc [809340 rev. 5.2, 270]. With the
  follower on, a corner in the path asks the rotator to jump; on an arc it
  turns with the path.

**The pivot point.** On an AC head it is "typically located at the tip of the
torch (or the end of the shield) in many bevel heads"; for one torch it is best
6.96 mm beyond the shield, which "minimizes process shift". On an ABXYZ head
adding the cut height to the pivot length moves it to the top of the plate
[True Bevel technology, white paper 807830 r1, 7-12]. The sign of the angles
depends on "whether the top angle (V cut) is considered to be positive or
negative by the bevel head" [the same, 6]. **Decoder:** declare the place and the
sign.

---

## 7. Where the plan is contradicted or completed

| Plan | What was found |
|---|---|
| 3.1, 4.4, 6.4, 10.3, 12.3, 13 Q1 (FANUC UNVERIFIED) | Read: section 1 |
| 3.1 (LinuxCNC law Assumed) | Read in source: P3 exactly (4.2) |
| 3.1, 10.3 (Siemens: ORIWKS is P2) | Only if the axis is given by vector (`A3=`) with MD21104 = 0. With `A= B= C=` it is P3 (2.2) |
| 3.1, 10.3 (Siemens 840D sl and 828D as one) | 828D: four axes at a time, no ORIVECT: no simultaneous five-axis (2.2) |
| 3.3 ("the tip deviation from the plan is zero" in P3) | FANUC: only within parameter 19752 with CRS = 1, unbounded without (1.1, 8) |
| 6.4 (`CYCLE800` parameters "in the cycles manual, not opened") | They are in the 2013 programming manual the plan cites, 712-714; meaning in 2.1 |
| 6.4 (Haas: `G254` only); 12.3 ("only Haas G254 could be read") | The same mill manual has a true tilted plane, G268/G269/G253 (3.3) |
| 6.4 (Centroid: TWCS "programming is not described there") | `G68.1` / `G69`, v4.20 page 225 and chapter 4.5 (5); still not enough to post |
| 6.4, 10.2 (head rotary machine: no plain length offset in a plane) | FANUC `G43` after `G53.1`, and `CYCLE800`, compensate along the plane's Z on head machines |
| 10.3 (Siemens: `ACP`/`ACN` keep the direction) | Under TRAORI with ORIAXES newer software takes the shortest way, even the other solution; ORIAXESFR keeps the words (2.2) |
| 10.3 (`TRAFO5_POLE_LIMIT`: axis changed "by up to that limit") | Passing through, the block changes to axis interpolation and the deviation is not bounded by the limit (2.2) |
| 10.3 (Siemens modes) | TRAORI, TRACYL, TRANSMIT, TRAFOOF drop the work offset (2.2) |
| 10.3 (Haas G234 words) | Not in `G00` rotary moves; start at rotary zero on some machines (3.1) |
| 10.3, 10.4 (Haas `G107`: arcs not said, lines only) | The lathe manual shows arcs with I J K, with R, and G41 (3.5) |
| 10.3 (rotary-only block time) | FANUC in tool centre point mode ignores F with RFC = 0 (1.5) |
| 4.4 ("Inverse time ... T = 1/F" for all) | FANUC arcs: time from the radius (1.10). Hypertherm: `G93` is no feed word (6) |
| 13 Q2 (Haas, Centroid axis law) | Still open: no manual of either says it. P3 stays Assumed |
| 13 Q6 (kinematics switch) | Read: a declared pair is the only safe way, M428/M429 differ between shipped files (4.1) |
| 13 Q10 (bevel controllers) | Hypertherm read (6) |

Plane functions differ in the order of turning; a table for the tests, the
same angles 10, 20, 30 in X, Y, Z:

| Word | `M` |
|---|---|
| FANUC `G68.2 P1 Q123 I10 J20 K30`; Haas `G268 I10 J20 K30 Q123` | `Rz(30) Ry(20) Rx(10)` |
| FANUC `P1 Q321`; Haas with Q omitted | `Rx(10) Ry(20) Rz(30)` |
| Siemens `_MODE` 57, `_A` 10 `_B` 20 `_C` 30 | `Rx(10) Ry(20) Rz(30)` |
| Siemens `_MODE` 27, `_A` 30 `_B` 20 `_C` 10 | `Rz(30) Ry(20) Rx(10)` |
| FANUC `G68.2 I10 J20 K30` (Euler) | `Rz(10) Rx(20) Rz(30)` |

## 8. What a dialect must declare

No defaults: a missing value refuses the words that need it.

- **FANUC, tool centre point:** option present; 19680-19714 as the machine
  model; WKP 19696#5, INZ 19754#5, TRC 11260#7, CRS 19746#6 with 19751 and
  19752, ADX 11268#0, RFC 19696#6, TIT 19605#7 (head machines), 19738,
  TOS 5006#6, LRP 1401#1, the posture control option for `P1`.
- **FANUC, plane:** PRI 19608#5, 19741-19744, CFW 11221#4, ATW 13451#1,
  angle unit 11630#2, LRP.
- **FANUC, rotary words and feed:** per axis ROA, RAB, RAA, 1260; RFD
  1408#0 with 1465; the largest F of G93.
- **FANUC, lathe:** 1022 of the C axis, DTO 3454#2, X and C radius or
  diameter in G12.1, the sense of the hypothetical axis, 5464, all M codes.
- **Siemens:** control family and version (828D limit, ORIAXESFR),
  MD21104, pole limit, MD21180, `CYCLE800` direction reference and rotary
  travels, its data record name, its retract positions, TRACYL type,
  MD24800/24810, MD24900/24910/24911, spindle numbers and C axis name.
- **Haas:** G234 start-at-zero machine or not, software with or without
  M154/M155, Setting 102, Settings 34 and 79 where G94 is used.
- **LinuxCNC:** words of the switch and the mode at start, `WRAPPED_ROTARY`
  per axis, path mode, the wiring of the tool length pin; for a laser the
  outputs of its power, its gas and its height follower, the tilt its
  height sensor reads at, and that the HAL stops the beam in a pause and a
  feed hold.
- **Siemens, a laser:** the NC outputs of the beam, its power and its gas,
  MD20480, `CTOL` and `OTOL`, the direction axes of the clearance control,
  the tilt the height sensor reads at, and that the PLC stops the beam where
  the program is stopped or reset.
- **Centroid:** 166, 220, 86, 56 bit 3, `TWCS=No` of the offset used.
- **Hypertherm:** head type, transformation mode, side of positive A,
  follower state at start ("Follower Initially" is a machine setting
  [HYPI, 59]), pivot length.

What no manual read says, and a machine must show: Haas G234's and
Centroid G43.4's tool axis between ends; the axis X is counted in inside
FANUC G12.1 on 30i and 0i-F; arcs in TRACYL; what Haas G253 moves; the
place of Centroid's TWCS origin.

## 9. Sources

Every document is the maker's own. Copies on other hosts are marked. "+n":
PDF page = printed page + n.

| Mark | Document | Where | |
|---|---|---|---|
| F30 | FANUC 30i/31i/32i-MODEL B, Common to Lathe / Machining Center, Operator's Manual, **B-64484EN/03** | servicetex.ru (copy), CNC library, 30i-MB, "common" manual | +30 |
| F30-M | the same, Machining Center System, **B-64484EN-2/03** | servicetex.ru (copy) | +14 |
| F30-T | the same, Lathe System, **B-64484EN-1/03** | servicetex.ru (copy) | +14 |
| F0F-M | FANUC 0i-MODEL F, Machining Center System, **B-64604EN-2/01** | drivesul.com.br (copy) | +14 |
| F0F-T | FANUC 0i-MODEL F, Lathe System, **B-64604EN-1/01** | 5.imimg.com (copy) | +14 |
| F0D-T | FANUC 0i-MODEL D, Lathe System, **B-64304EN-1/01** | forums.autodesk.com attachment (copy) | +24 |
| F16 | FANUC 16i/18i-TB, Operator's Manual, **B-63524EN/01** | douglasrudd.org (copy) | +26 |
| SPGA | SINUMERIK 840D sl / 828D Job Planning, 03/2013, 6FC5398-2BP40-3BA1 | cache.industry.siemens.com, PGAsl_0313 | 0 |
| SPG | the same, Fundamentals, 03/2013, 6FC5398-1BP40-3BA1 | cache.industry.siemens.com, PGsl_0313 | 0 |
| S840 | SINUMERIK 840D sl NC programming, 12/2019, 6FC5398-2EP40-0BA0 | …/files/937/109777937 | 0 |
| SONE | SINUMERIK ONE NC programming, 07/2022, A5E48054250B AE | …/files/241/109812241 | 0 |
| S828 | SINUMERIK 828D NC programming, 04/2026, A5E48764001B AL | …/files/132/110002132 | 0 |
| STRF | SINUMERIK 840D sl Function Manual Transformations, 06/2019, A5E47435470B AA | …/files/453/109767453 | 0 |
| SFB2 | SINUMERIK 840D sl / 828D Function Manual Extended Functions, 09/2011, 6FC5397-1BP40-2BA0 | …/files/510/56950510 | 0 |
| SSF | SINUMERIK 840D sl / 828D Function Manual Special Functions, 08/2018, 6FC5397-2BP40-6BA2 | …/files/807/109760807 | 0 |
| SSYN | SINUMERIK 840D sl Function Manual Synchronized Actions, 07/2021, 6FC5397-5BP40-6BA5 | …/files/193/109801193 | 0 |
| SCYC | SINUMERIK 840D sl/840D/840Di sl/810D Cycles, 11/2006, 6FC5398-3BP20-0BA0 | …/files/633/109443633 | 0 |
| SBHF | SINUMERIK 828D Milling, Operating Manual, 07/2010, 6FC5398-7CP40-0BA0 | …/files/402/48019402 | 0 |
| HM20 | Haas Mill Operator's Manual NGC, 2020 | haascnc.com | +22 |
| HM23 | the same, 96-8210 rev. T, March 2023 | haascnc.com | +22 |
| HU20 | Haas UMC Series Operator's Manual Supplement NGC, 2020 | haascnc.com | +18 |
| HL23 | Haas Lathe Operator's Manual NGC, 96-8910 rev. T, March 2023 | haascnc.com | +22 |
| HL18 | the same, rev. J, December 2018 | haascnc.com | +22 |
| C420 | Centroid M-Series Mill Operators Manual, CNC12 v4.20 | centroidcnc.com | +1 |
| C542M, C542L | Centroid CNC12 Mill, Lathe Operators Manual, v5.42+ | centroidcnc.com/centroid_diy/downloads/operator_manuals | +1 |
| HYP | Hypertherm EDGE Connect Programmer Reference, 809550 rev. 6.1 | hypertherm.com, fileId HYP171321 | 0 |
| HYPI | Hypertherm Phoenix 9 Series Installation and Setup Manual, 806410 rev. 11 | hypertherm.com, fileId HYP104318 | 0 |
| | Hypertherm EDGE Connect Installation and Setup Manual, 809340 rev. 1 | irp-cdn.multiscreensite.com (copy) | 0 |
| | the same, rev. 5.2 | xnet.hypertherm.com/Xnet/library/download, file HYP171324 | 0 |
| | Hypertherm True Bevel technology, bevel compensation cut charts, white paper 807830 rev. 1 | hypertherm.com/globalassets/learn-about-cutting/articles/wp_807830r1.pdf | 0 |
| | WinCNC Users Guide, Controller 3.0, revision 3.14 | wincnc.net | 0 |
| | LinuxCNC 2.9 source and documentation, commit `401819e` | github.com/LinuxCNC/linuxcnc | |

Not read: FANUC's separate parameter manual (B-64490EN; every copy found
was a web page or refused; the parameters above are from the appendix of
F30), any 30i-B edition after /03, any 0i-F edition after /01, the
builder's manual of any machine, ISO 841. Of laser controls: FANUC's operator's
manual for the 30i-LB and 31i-LB (no public copy was found), Fagor's
programming manual for the 8070 laser and Beckhoff's laser functions (not
opened).

## 10. The table

Status: **Read** quoted above and enough to post and decode; **Read,
declare** enough once section 8 is declared; **Assumed** the manual is
silent on the named point; **Do not post**.

| Controller | Mode | Linear words mean | Axis law between ends | Feed rule | Cancelled by | Status |
|---|---|---|---|---|---|---|
| FANUC 30i-B | `G43.4 P1` | tip; frame turns with the table (WKP 0) | P2 | G94 tip speed; G93 1/F min (TIT 0 on head machines) | `G49` | Read, declare |
| FANUC 30i-B | `G43.4 P0` | the same | P3 | the same; tip still: 1432 or F by RFC | `G49` | Read, declare ("linear" inferred) |
| FANUC 30i-B | `G43.4` without P, with `P3` or `L1` | tip | parameter, or smoothed | | `G49` | Do not post |
| FANUC 30i-B | `G43.5 P0/P1`, I J K | tip; axis by vector | P3 / P2 | as G43.4 | `G49` | Read, declare; angles chosen by the control |
| FANUC 30i-B | `G43.4`, G00 with TRC 1 | tip at ends | P4 | rapid | | Read, declare |
| FANUC 30i-B | `G43.1` | tip at ends | P4 | G94 √(mm² + deg²); G93 | `G49` | Read |
| FANUC 30i-B, 0i-F | `G68.2` + `G53.1` | tip in the plane `T + M v` | P1 | as three axes; no G93 command in the mode | `G69` (T `G69.1`) | Read, declare |
| FANUC 30i-B | the `G53.1` block | none | P4, linear joints still | rapid, or F on the rotary axes | one-shot | Read |
| FANUC 30i-B, 0i-F | `G53.6` | none (0i-F: tip) | P3, tip still | speed of the rotary axis | one-shot | Read |
| FANUC 30i-B | `G54.2 Pn` | rotated setup, machine directions | P4 | G94 √(mm² + deg²) | `G54.2 P0` | Read |
| FANUC all | no mode | control point | P4 | G94 √(mm² + deg²) or RFD; G93 1/F, arcs F r | | Read, declare |
| FANUC all | `G07.1 C r` | axial mm; C degrees (or mm, DTO) | P4; arcs with R only | speed on the surface at r | `G07.1 C0` | Read, declare |
| FANUC 30i-B, 0i-F lathe | `G12.1` | face X; C a length | polar | speed on the face; no G93 | `G13.1`, reset | Read, declare (radius or diameter; sense) |
| Siemens 840D sl, ONE | `TRAORI` + `ORIVECT` + `ORIWKS`, vectors | tip | P2; P3 near the pole | geometry axes; G93 1/F | `TRAFOOF` | Read, declare |
| Siemens 840D sl, ONE | `TRAORI` + `ORIAXES`(`FR`) + `ORIMKS`, A B C | tip | P3 | the same | `TRAFOOF` | Read, declare |
| Siemens 828D | `TRAORI`, A B C | tip | P3, four axes at most | the same | `TRAFOOF` | Read, declare |
| Siemens 840D sl | `TRAORI` with a laser: `$A_OUT`, `$A_OUTA`, `G642` | nozzle | P3 | G94 its speed; G93 1/F | `TRAFOOF` | Read, declare (outputs, smoothing) |
| Siemens all | `CYCLE800` | tip in the swivelled plane | P1 | as three axes | `CYCLE800()`, or a new swivel | Read, declare |
| Siemens all | `TRACYL(d)` type 512 | X radius, Y mm on diameter d, Z | P4 | surface speed (inferred) | `TRAFOOF` | Read, declare; arcs not stated |
| Siemens all | `TRANSMIT` | face X Y, Z | polar | F on the face, slowed near the pole | `TRAFOOF` | Read, declare |
| Haas mill | `G234 H` | tip; frame turns with the table | P3 (G01 only) | G93; G94 allowed | `G49`, `G43`, `G44`, M30 | Assumed (axis law) |
| Haas mill | `G254` | rotated setup, machine directions | P1 | as three axes | `G255` | Read |
| Haas | `G268` + I J K Q | tip in the plane | P1 | as three axes | `G269` | Read (fixed axes inferred); `G253` do not post |
| Haas mill | `G107` | mapped axis mm on R or Q | P4 | not stated: G93 | `G107` | Read; sense to declare |
| Haas lathe | `G107 Y0 C0 Q` | Y mm on Q, Z; X diameter | P4; arcs J K or R | G98 | `G107` | Read; sense to declare |
| Haas lathe | `G112` | X **radius**, Y, Z; no C | polar | G98 on the face; not across the centre | `G113` | Read |
| Haas lathe | C, no mode | joints | P4 | G98 at Setting 102; no G93 | | Read, declare |
| LinuxCNC | tool centre point kinematics | tip | **P3** | G94 tip speed; rotary only deg/min; G93 1/F | the declared word (`M429`, …) | Read in source |
| LinuxCNC | identity kinematics | joints | P4 | G94 XYZ length; rotary only deg/min; G93 1/F | the declared word | Read in source |
| Centroid mill | `G43.4` | tip at ends and between (G1) | P3 | G93 1/F min | `G49` | Assumed (axis law, cancel, frame) |
| Centroid mill | `G43.3` | tip at ends | P4 | G93 | `G49` | Read |
| Centroid mill | `G68.1` (TWCS) | tip in the plane turned by B | P1 | as three axes | `G69` | Do not post (origin, sign not stated) |
| Centroid lathe | `M51`, C | joints | P4 | G93 | `M50` | Read; words per builder |
| Hypertherm | `M29`, `G01 X Y A` | torch point | P2 = P3 on lines (C on the tangent, A linear) | F mm or in/min; rpm for A or C alone | `M28` | Read, declare (side of A, height) |
| QtPlasmaC, WinCNC | bevel | | | | | No words in the manual |
