# Multi-axis machining: the mathematics and the delivery plan

> **Design notes.** Nothing here is needed to use camlib. To write a job, read the
> [multi-axis guide](multi-axis-guide.md); for an operation, [Several setups on one
> stock](operations/setups.md), [Work round a rotary axis](operations/rotary.md) and
> [Five-axis milling](operations/five-axis.md); for a control,
> [Rotary control settings](rotary-control-settings.md).

This is the plan for 3+1, 3+2, continuous 4-axis and simultaneous 5-axis
work in camlib, with mill-turn and bevel cutting as they follow from it
(issues #2, #3, #4, #5, #6, #15, #19). It is written to be built from
without deriving anything again. Every formula is derived here or cited to
a source that was opened; every result the engine will rely on has a
numeric check under [`multi-axis-checks/`](multi-axis-checks/), and
section 14 reports what each printed.

Code is cited as `file:line` at commit `00210db`. Each result carries one of
three marks:

- **Proven**: derived in the text; the script is a second, independent look.
- **Checked**: confirmed numerically only (a leading-order estimate, or a
  statement about floating point).
- **Assumed**: a premise the machine's owner declares, or a controller
  behaviour taken from its manual. What each maker's manual says, quoted
  with its page, is in [multi-axis-controllers.md](multi-axis-controllers.md);
  where it corrects a table here (its section 7), it holds.

Units: mm, radians (degrees only in controller words), mm/min for feeds.
Vectors are columns in right-handed frames. `Rot(u, t)` is the rotation by
angle `t` about the unit vector `u` by the right-hand rule:
`Rot(u, t) x = x cos t + (u × x) sin t + u (u · x)(1 − cos t)`.

## Contents

1. [What exists](#1-what-exists)
2. [Kinematics](#2-kinematics)
3. [Motion between samples](#3-motion-between-samples)
4. [Feeds and dynamics](#4-feeds-and-dynamics)
5. [Swept volume and stock](#5-swept-volume-and-stock)
6. [3+1 and 3+2 (#3, #5)](#6-31-and-32-3-5)
7. [Continuous 4-axis (#4)](#7-continuous-4-axis-4)
8. [5-axis simultaneous (#6)](#8-5-axis-simultaneous-6)
9. [Mill-turn (#15) and bevel cutting (#19)](#9-mill-turn-15-and-bevel-cutting-19)
10. [Posting and decoding](#10-posting-and-decoding)
11. [Verification](#11-verification)
12. [What we deliver, in order](#12-what-we-deliver-in-order)
13. [Open questions](#13-open-questions)
14. [What was run](#14-what-was-run)
15. [Sources](#15-sources)

---

## 1. What exists

*This section is the engine as the plan found it, at commit `00210db`. What it
lists as missing or refused has been built since (#2, #3, #4, #5, #6, #15,
#19); what a job can do now is in [operations](operations.md).*

The engine is a three-axis engine whose tool axis is the setup's +Z. That
is a sound base for indexed work, because an indexed setup is a three-axis
job in a turned frame, but four things an indexed job needs are missing or
refused today. "3+x is in decent shape" is true of the planners and false
of everything that touches the machine or carries stock between setups.

### 1.1 Carries over unchanged to a rotated setup

Everything that works in setup coordinates and never asks where the machine
is:

| What | Where | Why it carries over |
|---|---|---|
| Every milling planner (pocket, adaptive, roughing, finishing, waterline, holes, chamfer, deburr, trace, v-carve, slots, facing) | `src/operation.rs` (`OperationPlan`), `src/pocket.rs` (`Operation`), `src/finishing.rs`, `src/roughing.rs` | They plan tip curves in setup coordinates with the tool along setup +Z. A rotated setup gives them a part and a stock expressed in that setup. |
| Tip curves | `src/motion.rs:45-64` (`Curve`: line, arc, helix), `:459-496` (`position`) | Pure geometry in the program frame. |
| Height-field stock and its sweep | `src/stock.rs:228` (`HeightBounds`), `:1919` (`preview_sweep`) | A height field along the setup's own Z. |
| Tri-dexel stock, tool along a signed stock axis | `src/dexel/sweep.rs:42-68` (`Axis`: ±X, ±Y, ±Z as signed permutations), `:427-435` (`preview_sweep_axis`) | The kernel already removes a cutter whose axis is any of the six signed axes; `tests/dexel.rs:501` exercises +X. |
| Material check against a solid, undercuts included | `src/dexel/material.rs:423` (`compare_solid`) | Works on the three ray grids; no tool axis in it. |
| Per-move gouge proof against a surface target | `src/material/sweep_proof.rs`, `src/flat.rs` (`sections_chord_clear_budget`, `bull_chord_bound_clear_budget`) | In setup coordinates with the tool along +Z: valid per setup. |
| Travel check in a rotated work frame | `src/travel.rs:226-262` (rows of `work_to_machine` give each machine axis), `src/motion.rs:288-345` (`nominal_axis_feed` with a frame) | Already general in the rotation of the work frame, as long as the frame does not move during the program. |
| Posting of lines, arcs, helices and cycles; the intent session; the independent decoder | `src/post_intent.rs`, `src/gcode/`, `python/camlib/postprocessor.py` | The words inside one setup are three-axis words. |
| Stream, frames, checkpoints, playback, export gate | `src/stream.rs`, `python/camlib/export.py` | Per setup. A tri-dexel run already has its own frame kind (11). |
| A setup's placement in the part | `src/motion.rs:871-912` (`WorkFrame`: origin and orthonormal right-handed x, y, z; `to_design`), `python/camlib/jobs.py:150` (`Setup.frame`) | The data needed to say "this setup's tool axis is this direction of the part" is already declared and validated. |

### 1.2 Assumes +Z or three linear axes: each place

These are the places that must change. The first group **refuses** a
rotated or rotary setup today (correctly: the code behind them is
three-axis); the second group silently has no notion of it.

**Refusals to lift, each with the code that must exist first**

| # | Where | What it says today |
|---|---|---|
| R1 | `src/motion.rs:1147-1152` (`ProgramValidator::new`) | With machine capabilities, a program whose `frame.z` is not `[0,0,1]` is refused: "three-axis profile does not support tilted tool axis". Every post goes through this. |
| R2 | `src/machine.rs:228-234` (`Model::prepare`) | The declared machine model requires `work_to_machine.z == [0,0,1]`: "tilted/rotary kinematics require #2/#5". Export requires a machine model (`docs/machine.md`), so no rotated setup can be exported as checked. |
| R3 | `src/machine.rs:122` (`axes: [Axis; 3]`), `:462-480` (`coefficients`) | Machine bodies only translate: a body's motion is a ±1 or 0 coefficient per linear axis. `src/machine.rs:5-6`: "rotating index mechanisms require caller-declared complete swept envelopes, not sampled rotary poses (#2)". |
| R4 | `python/camlib/postprocessor.py:371`, `:517-518` (`GCodeDialect`) | "three Cartesian axes ... required": a dialect cannot name a rotary word, so no post can write A/B/C and no decoder can read one. |
| R5 | `python/camlib/postprocessor.py:4397` | `program.frame != m.frame` is refused: one program frame per machine declaration, so two setups at different angles cannot post to one machine. |
| R6 | `src/post_intent.rs:488-489`, `src/verification.rs:596-599`, `src/gcode/machine.rs:827`, `:856`, `:863`, `python/camlib/postprocessor.py:965-966`, `:992-993` | Gauge-line travel, `preserve_spindle` and `z_home` tool changes need work Z along machine Z: "the tip is the gauge line lowered by the gauge length along the spindle axis". True; with a head rotary the lowering is along the turned spindle axis (2.7). |
| R7 | `src/gcode/haas.rs:74-76`, `src/gcode/carvera.rs:32-34` | The Haas and Carvera posts require an identity `work_to_machine`. |
| R8 | `src/dexel/sweep.rs:450-455`, `:482-484` | Indexable cutters and air moves are refused off +Z; the height view's proof records are +Z only (`:597-607`, `:667`, `:708`); `proves_clear` is +Z only (`:784-805`). |
| R9 | `src/stream.rs:538-545` | "tri-dexel stock starts from its box": a tri-dexel run takes no initial stock, so stock cannot be carried into it from an earlier setup. |
| R10 | `python/camlib/preparation.py:140-141` | Blank registration takes upright frames only. |

**No notion of it at all**

| # | Where | Gap |
|---|---|---|
| G1 | `src/motion.rs:587-594` (`Motion`) | A motion is `id, operation, tool, kind, curve, feed`. There is no tool axis; `src/motion.rs:1` says "tip motion". |
| G2 | `src/motion.rs:613-626` (`validate_feed`), `:501-554` (`MoveKind`) | "air motion requires a horizontal line or XY arc" compares index 2; `Tap`, `Shift`, drilling cycles (`:703-732`: `center_mm: [f64; 2]`, `z_mm`, `r_mm`) are defined along Z. Correct inside a setup; they need the setup's axis when the stock is not in the setup's frame. |
| G3 | `src/dexel/sweep.rs:1-2` | "for a fixed tool axis along a signed stock axis": an oblique fixed axis (3+2 at a compound angle) and a varying axis are not swept. |
| G4 | `src/verification.rs:154-160` (`Scene.bodies: Vec<Prism>`) | Fixtures and protected parts in the per-move check are prisms along setup Z. |
| G5 | `src/stock.rs:243` (`source_to_setup`: "Recorded placement only"), `python/camlib/jobs.py:178` | Stock reaches a later setup as whole-cell height bounds the caller computes in the new frame (`StockState.stock_mesh()`, `StockMesh.transformed`, `StockSpec.from_mesh`). That is sound (undercuts become possible material) but it is the caller's work, it loses what the first setup cut under an overhang as seen from the second, and nothing checks the two frames against a machine. |
| G6 | `src/dynamics.rs:441` | "no jerk or axis-acceleration model"; limits are a path feed, a normal acceleration and three axis feeds (`src/dynamics.rs:36-41`). No rotary rate. |
| G7 | `src/tool.rs:21-63` (`CutterShape`) | Flat, ball, bull, drill, chamfer, beam, probe, lollipop, dovetail, indexable. No barrel and no tapered ball cutter. |
| G8 | `src/dexel/sweep.rs:125-129`, `src/stream.rs:549-557` | Beam tools are refused on tri-dexel stock, which bevel cutting needs. |
| G9 | `src/machine/session.rs:281-283` | The machine report's scope says: upright three-axis mill or XZ lathe; indexing only by caller-certified envelopes. |

### 1.3 Verdict on 3+1 and 3+2

Ready: planning inside each setup, the stream, the per-setup checks, the
tri-dexel kernel for the six axis-aligned tool directions, the material
comparison.

Not ready, and blocking: R1, R2 and R4 stop any rotated setup at posting
and at the machine check; R3 means no rotating body can be checked, so an
index move cannot be proven clear; G3 stops a compound-angle setup from
cutting one shared stock; R9 and G5 mean stock is not carried by the engine.
A square part cut on four faces at 0, 90, 180 and 270 degrees is close: the
kernel's signed axes cover it once a run can name its tool axis. A hole
normal to a compound-angle face needs the general sweep of section 5.

---

## 2. Kinematics

### 2.1 Conventions

**Machine coordinates.** Right-handed X, Y, Z. The linear joints
`q = (x, y, z)` are the controller's machine positions and are defined as
the position of the tool side relative to the work side: an axis that moves
the table carries the sign that makes this true. This is the programming
convention of RS274/NGC and of every controller here: "Clockwise or
counterclockwise is from the point of view of the workpiece" [NIST, 2.1.2.2]
is the same rule for rotary axes, and `src/machine.rs:462-480` already gives
table-driven linear axes the coefficient −1 for it.

**Rotary joints.** A rotary joint is declared as `(u, p, side)`: for a
positive joint value the body it carries turns by the right-hand rule about
the unit vector `u` through the point `p`, both in machine coordinates with
every joint at zero. `side` is `work` (between the machine base and the
workpiece) or `head` (between the base and the tool). The joint's word
letter (A, B, C) is a separate field: it names the word, it defines nothing.

Nothing is assumed from the letter, because practice differs:

- The standard: "the direction of positive rotation is counterclockwise
  when viewed from the positive end of the corresponding X, Y, or Z-axis
  ... Clockwise or counterclockwise is from the point of view of the
  workpiece" [NIST, 2.1.2.2; LinuxCNC machining-center, "Rotational Axes",
  the same words]. So a table that carries the work has `u = −X` for a
  standard A axis: the table turns clockwise so that the tool appears to
  turn counterclockwise.
- LinuxCNC's own five-axis kinematics do the opposite, and say so: "with
  these kinematics, the rotational axes move in the opposite direction of
  what the convention is" [LinuxCNC 5-axis]. From the source
  (`trtfuncs.c`, `xyzacKinematicsForward`), the work point is
  `Rz(−c) Rx(−a)` of the machine point: the table turns by `+a` about +X
  and `+c` about +Z, so `u_A = +X`, `u_C = +Z`. In `5axiskins.c` the head's
  C is `u = +Z` and its B is `u = −Y`.
- Siemens: "The positive direction of rotation (clockwise or
  counter-clockwise) is set in the machine data" [Siemens PG, 8.3.4].

ISO 841 itself was not opened (it is sold, not published); the text above
is NIST's statement of the same rule and is what the engine cites.

**Tool axis.** `a` is the unit vector from the tool tip toward the spindle,
in work coordinates. `k0` is the same direction in machine coordinates with
every rotary joint at zero (declared; +Z on an upright spindle).

**Work coordinates.** A point `w` of the program is placed on the last work
side body by a rigid map `F(w) = Fr w + Ft` (rotation `Fr`, shift `Ft`):
the machine coordinates of that point with every joint at zero. `F` is the
existing `work_to_machine` (`python/camlib/postprocessor.py:771`), now
measured at rotary zero.

**The tool.** `g0` is the machine position of the spindle gauge point with
every joint at zero; `L` is the gauge length (`ToolAssembly::gauge_length_mm`).
The tip at zero is `τ = g0 − L k0`.

### 2.2 The machine, in one formulation

Work side joints `W1 … Wm` in order from the base to the workpiece, head
side joints `H1 … Hn` from the base to the tool, `m + n ≤ 2`. Write
`A_J(θ) x = p_J + Rot(u_J, θ)(x − p_J)` for the motion of joint `J` and

    R_W = A_W1 ∘ A_W2          (base side outermost)
    R_H = A_H1 ∘ A_H2

with rotation parts `Rw`, `Rh`. Two premises, declared and checked when the
machine is declared:

- **K-a.** Every linear joint is between the base and the rotary joints of
  its side. (A linear slide carried by a rotary joint, such as a quill in a
  swivelling head, changes direction with that joint; such a machine is
  refused at declaration with that reason. It is a different formulation,
  not an impossible one; see 13.)
- **K-b.** The three linear axes are orthogonal. Squareness errors are the
  machine's compensation, not the program's.

Then a point `w` of the work and the tool tip coincide when

    R_W(F(w)) = q + R_H(τ)                                        (2.1)

and the tool axis satisfies

    Rw Fr a = Rh k0                                               (2.2)

Both sides of (2.1) are the point's position in the frame of the linear
slides. (2.1)-(2.2) cover every configuration:

| Machine | `work` | `head` |
|---|---|---|
| Table-table (trunnion A/C, B/C) | tilt, then rotary | none |
| Head-table | table rotary | head tilt |
| Head-head (fork, nutating) | none | rotary, then tilt |
| Single rotary on the table (4th axis) | one | none |
| Single rotary in the head | none | one |
| Nutating (non-orthogonal) | any `u`, for instance `(0, 1, 1)/√2` | |
| Centre offsets, axes that do not intersect | any `p` | |

**Forward** (joints to pose). **Proven** by solving (2.1)-(2.2):

    a = Frᵀ Rwᵀ Rh k0
    w = F⁻¹( R_W⁻¹( q + R_H(τ) ) )                                (2.3)

**Inverse, linear part.** Once the rotary angles are known (2.4), (2.1)
gives the linear joints with no further choice:

    q = R_W(F(w)) − R_H(τ)                                        (2.4)

### 2.3 Inverse, rotary part: closed form with every branch

Write `t = Fr a` (the tool axis as the table sees it at zero). From (2.2),
`t = Rwᵀ Rh k0`. List the rotations acting on `k0`, outermost first: the
work joints from the workpiece back to the base, each with angle `−θ`, then
the head joints from the base to the tool, each with `+θ`:

    t = Rot(u_Wm, −θ_Wm) … Rot(u_W1, −θ_W1) Rot(u_H1, θ_H1) … Rot(u_Hn, θ_Hn) k0

With two rotary joints this is always

    Rot(e1, φ1) Rot(e2, φ2) k0 = t                                (2.5)

| Machine | `e1`, `φ1` | `e2`, `φ2` |
|---|---|---|
| Table-table | `u_W2`, `−θ_W2` (the joint that carries the work) | `u_W1`, `−θ_W1` (the tilt) |
| Head-table | `u_W1`, `−θ_W1` | `u_H1`, `θ_H1` |
| Head-head | `u_H1`, `θ_H1` | `u_H2`, `θ_H2` (the joint that carries the tool) |

`e2` is always the joint next to the tool in the chain from tool to work,
`e1` the joint next to the work.

**Solution.** Let `c = Rot(e2, φ2) k0`; then also `c = Rot(e1, −φ1) t`. A
rotation about `e` keeps the component along `e`, so

    e2 · c = e2 · k0 =: β        e1 · c = e1 · t =: α        |c| = 1

Let `μ = e1 · e2` (`|μ| < 1`: the two axes are not parallel; parallel axes
are refused at declaration, since they give the tool one degree of freedom
twice). Write `c = x e1 + y e2 + z (e1 × e2)`. The two linear conditions
give

    x = (α − μβ) / (1 − μ²)        y = (β − μα) / (1 − μ²)

and `|c| = 1`, with `|e1 × e2|² = 1 − μ²`, gives

    z² = (1 − x² − y² − 2μxy) / (1 − μ²)
       = [ (1 − μ²) − (α² + β² − 2μαβ) ] / (1 − μ²)²              (2.6)

- **Existence.** A solution exists if and only if
  `α² + β² − 2μαβ ≤ 1 − μ²`. With `μ = cos γ` (the angle between the two
  rotary axes) and `β = cos δ` (between the tool and the joint that carries
  it), this is `cos(γ + δ) ≤ α ≤ cos(γ − δ)`: the tool axis can make any
  angle with `e1` from `|γ − δ|` to `γ + δ` (to `2π − γ − δ` when
  `γ + δ > π`). An orthogonal machine (`γ = δ = 90°`) reaches every
  direction; a 45° nutating head with `δ = 45°` reaches from 0° to 90° off
  `e1`, a half sphere, as its maker says [Siemens PGA, 6.1.1].
- **Branches.** `z = ±√(z²)`: two solutions `c₊`, `c₋`, one when `z² = 0`
  (the edge of the reachable set).
- **Angles.** For each `c`:

      φ2 = atan2( e2 · (k0 × c),  k0 · c − β² )
      φ1 = atan2( e1 · (c × t),   c · t − α² )                    (2.7)

  the angle about `e` from `v` to `v'` being
  `atan2(e · (v × v'), v · v' − (e · v)(e · v'))`.
- **Joints.** `θ = ±φ + 2πk` with the sign of the table above and every
  integer `k` that puts `θ` inside the joint's travel; a joint declared
  `wraps` has no travel limit and `k` is free.

So a pose has, in the generic case, two rotary solutions modulo full turns,
and (2.4) gives one `q` for each.

**Singular direction.** `φ1` in (2.7) is undefined exactly when both
arguments vanish: `t` parallel to `e1` (then `c = t` and any `φ1` leaves it
there). On a table-table machine that is the tool along the axis of the
joint that carries the work; on a head-head machine, the tool along the
first head joint. It is reachable only if `|γ − δ| = 0` or `γ + δ = π`; on
every orthogonal machine it is, and it is the pose of ordinary three-axis
work (A = 0 on a trunnion). There the pose has a one-parameter family of
solutions: `φ2` is fixed, `φ1` is free.

`φ2` is undefined when `k0` is parallel to `e2`: the joint that carries the
tool spins it about its own axis and cannot tilt it. Such a declaration has
one useful rotary joint, not two; it is accepted as a single-rotary machine
whose second joint only indexes (a C axis under a vertical spindle), and
its inverse reports the free joint the same way.

**One rotary joint.** `Rot(e, φ) k0 = t` has a solution if and only if
`e · t = e · k0`, then `φ = atan2(e · (k0 × t), k0 · t − (e · k0)²)`, one
solution modulo full turns. On the usual 4th axis (`k0 ⊥ e`) the reachable
tool axes are exactly those square to the rotary axis.

All of 2.2-2.3 is **Proven**; `kinematics.py` K1-K3 check it on eleven
machines, against LinuxCNC's source for three of them (K2), and against a
brute-force search of both angles for the existence condition (K3).

**Numerical note (Checked).** Near the edge of the reachable set, which on
an orthogonal machine is the singular direction, `z` is the square root of
a difference of nearly equal numbers and keeps half the digits. K4 measures
it: within 1e-3 to 1e-9 rad of the singular direction the pose rebuilt from
the closed-form joints was off by up to 2.6e-8 (mm, and as a unit-vector
difference). The engine therefore computes `z²` without that difference:

    z² = 4 sin((ρ+γ−δ)/2) sin((ρ−γ+δ)/2) sin((γ+δ+ρ)/2) sin((γ+δ−ρ)/2) / (1 − μ²)²

with `ρ` the angle between `t` and `e1`, every angle an `atan2`
(**Proven**: `(1−μ²) − (α²+β²−2μαβ) = (cos(γ−δ) − α)(α − cos(γ+δ))`, and
`cos a − cos b = 2 sin((a+b)/2) sin((b−a)/2)`). Both solutions are then
found down to the 1e-9 rad inside which the outer joint is free
(`tests/kinematics.rs`). It finishes each solution with a Newton
step on (2.2) and checks the residual of (2.3) against `1e-9`; a solution
that does not meet it is an internal error, never passed on.

### 2.4 Tool length and pivot length

With a head joint `(u, p)`, (2.1) reads
`q = R_W(F(w)) − p − Rot(u, θ)(g0 − p − L k0)`. The linear joints follow a
circle whose radius is the distance of the tip from the joint's axis. For a
tool along `k0 ⊥ u` whose line meets the axis, that radius is `D + L`,
where the **pivot length** `D = (p − g0) · k0` is the distance from the
gauge point up to the joint's axis. It is not a separate parameter: it is
`g0` and `p`. LinuxCNC's `pivot_length` is this `D + L` in one number
("pivot_length hal pin must agree with mechanical pivot length + tool
offset", `5axiskins.c:14-17`).

With table joints only, `R_H` is the identity and the tool length enters
(2.4) as `−τ = L k0 − g0`: a plain shift along the spindle, as in
three-axis work. That is why a table-table machine can run a rotated
program with an ordinary length offset and a head machine cannot (10.2).

### 2.5 Singular poses: how near is near, and what happens

Let `ρ` be the angle between `t` and `e1`. Differentiating (2.5) along a
path of the tool axis, the outer joint turns at

    |dφ1/dσ| = sin χ / sin ρ                                      (2.8)

per radian `σ` of tool-axis motion, where `χ` is the angle between the
direction of that motion and the great circle through `e1` and `t`.
**Proven**: `φ1` is the longitude of `t` about `e1`, and the component of
the motion along the parallel of latitude, `sin χ dσ`, is `sin ρ dφ1`.

So there is no cone inside which the machine misbehaves and outside which
it does not. Nearness has two measurable consequences, and each has its own
rule:

1. **The outer joint's rate.** A path that passes the singular direction at
   closest angle `ρ_min` swings the outer joint through the angle (3.7),
   which approaches a half turn as `ρ_min → 0`, over a tip distance that
   does not grow. The feed the joint allows follows from 4.3; the engine
   computes it per block and reports the lowest. Nothing is refused for
   being slow.
2. **Interpolation error.** A controller that interpolates rotary angles
   moves the tool axis off the planned great circle by at most (3.6), which
   depends on the joint angles turned in the block, not on `ρ`. Passing the
   singular direction therefore costs a number of blocks that does not
   depend on how near the path passes (3.5; I4 measured 78 to 108 blocks
   for misses from 0.1 to 0.0001 rad at 0.02°).

What happens at the singular direction itself:

- **A pose at it.** The free joint keeps the angle it has (at program
  start: the declared start angle). This is every three-axis move on a
  trunnion; it is not an error and nothing is reported beyond the pose's
  `singular` flag.
- **A path through it.** If the tilt joint may change sign (travel on both
  sides of zero), the path continues on the other branch: the tilt passes
  through zero and the outer joint does not move. I3 measured zero axis
  error for this. If the tilt joint is one-sided, the outer joint must turn
  half a turn at the pole. With the tool axis along that joint this turn
  changes neither the tip nor the axis: it is a move in place, planned as
  such (a `Reposition` move: zero tip length, a time from the joint's rate,
  4.4), swept and collision-checked like any move. It is allowed while
  cutting, since the cutter does not move in the work; the surface shows a
  dwell, which the operation report states. It is refused only when no
  travel allows it, or when the machine check finds the turning table or
  head would hit something.
- **A path that passes near it** is subdivided by 3.4 and slowed by 4.3.
  A strategy may instead move the axis field off the pole or through it
  (8.5); that changes the cut, so it is the strategy's choice, never the
  post's.

### 2.6 Wrap, travel, and the choice of branch along a path

For each sample `i` of a path the candidates are the solutions of 2.3,
each with every `k` its travel allows: a finite set `S_i` (a wrapping joint
contributes the two nearest turns to each candidate of `S_{i−1}`, which is
enough because a longer way round is never cheaper below).

**Cost.** Between consecutive samples, with joint rates `ω_j` (4.1) and
tip chord `l_i`,

    T(θ, θ') = max( l_i / F ,  max_j |θ'_j − θ_j| / ω_j )

the least time the move can take at the programmed feed `F`: the time of
the move if no joint limits it, else the time of the slowest joint.

**Optimisation.** Choose one candidate per sample minimising
`Σ_i T(θ_i, θ_{i+1})`, subject to every joint inside its travel (already
true of the candidates) and to the branch rule: inside one cutting pass the
sign `±` of 2.3 may change only at a sample where `z² = 0` (the two
branches meet there; anywhere else a change is a jump of the tool between
two different machine poses, which is a reposition and is planned as one
between passes).

**Algorithm.** Shortest path through the layered graph whose layers are
the `S_i`: dynamic programming, `best_i(s) = min over s' in S_{i−1} of
best_{i−1}(s') + T(s', s)`, kept with its predecessor; the answer is read
back from the cheapest state of the last layer. It is exact, deterministic
(ties broken by the declared preference, then by the lower joint value) and
costs `O(N K²)` for `N` samples and `K` candidates a sample (two branches
times the turns inside travel). If some layer has
no candidate, the path is refused naming the sample, its tool axis and the
joint whose travel excludes it: that pose is out of the machine's reach.

For an indexed setup the path is one sample, and the cost is the move from
the previous setup's angles (6.3).

### 2.7 Travel of the linear joints

With (2.4), a tip position and tool axis give `q`; the soft limits act on
`q`. Today's rule "the tip box is the gauge box lowered by the gauge length
along Z" (`src/verification.rs:68-80`) is (2.4) with no rotary joint. The
general rule replaces it: a move is inside travel when `q(s)` is, for all
`s`; `q(s)` is bounded over a block by its end values and (4.2), and the
existing interval rule of `src/travel.rs` decides clear, violation or
uncertain from that enclosure.

---

## 3. Motion between samples

A program is a list of blocks. What the machine does inside a block
depends on what its controller interpolates. This section fixes the four
laws a block can follow, bounds each against the plan with every constant,
and gives the subdivision rule.

### 3.1 The four pose laws

`s ∈ [0, 1]` is the block's own parameter. All four are exact descriptions
of a motion; the stock sweep, the collision checks and the decoder work on
them, not on samples.

| Law | Tip | Tool axis | Who runs it |
|---|---|---|---|
| **P1** fixed | any `Curve` (line, arc, helix) | constant | three-axis and indexed work |
| **P2** great circle | straight line, linear in `s` | `a(s) = Rot(ν, sΩ) a0`: a turn at constant rate about a fixed unit vector `ν` (`ν ⊥ a0` gives the great circle from `a0` to `a1`) | the plan; a controller with vector interpolation in tool-centre-point mode |
| **P3** tip line, joints | straight line, linear in `s` | the tool axis of rotary joints linear in `s`: `a(s) = Frᵀ Rw(θ(s))ᵀ Rh(θ(s)) k0` | a controller in tool-centre-point mode that interpolates its rotary axes |
| **P4** joints | (2.3) with all joints linear in `s` | the same | a controller with no tool-centre-point mode, and any rapid |

`Motion` (`src/motion.rs:587-594`) gains `axis: AxisLaw` with `Fixed`
(default: the setup's +Z, so every existing motion is unchanged and
serialises as before), `Turn { start, about, angle_rad }`,
`Joints { start_rad, end_rad }`, and `Curve` gains
`Joints { start: [q, θ], end: [q, θ] }` for P4. P3 and P4 name joints, so a
motion carrying them is bound to a machine's kinematics by its digest, as a
posted program is bound to its machine today.

Planners produce P1 and P2. Posting lowers P2 to what the controller
interpolates (P2 itself, P3 or P4), as arcs are lowered to checked segments
today. **The lowered motion is what is verified**: the planned run sweeps
P2, and the replay of the decoded program sweeps the law the controller
runs, so the stock, gouge and machine checks of the released program see
the machine's real motion and the bounds below only decide how finely to
cut the plan, never whether a check may be skipped.

What each controller interpolates (10 gives the modes and words):

| Controller | Tool-centre-point mode | Law | Source |
|---|---|---|---|
| LinuxCNC | a kinematics module with tool-centre-point mathematics (`xyzac-trt`, `xyzbc-trt`, `5axiskins`), selected in the machine's configuration | P3: coordinated linear motion moves the programmed X Y Z and A B C so that "each axis moves at constant speed and all axes move from their starting positions to their end positions at the same time", and the module's inverse turns each programmed pose into joints (`trtfuncs.c`). That the pose, not the joints, is what the planner interpolates was not read in the motion controller's source: **Assumed** | [LinuxCNC machining-center, "Coordinated Linear Motion"]; `trtfuncs.c` |
| LinuxCNC | identity kinematics | P4 | the same |
| Siemens | `TRAORI` with `ORIVECT`/`ORIPLANE`, or `ORIWKS` | P2: "With an orientation change with a fixed tool tip, the tool moves in the plane set up by the start and end vectors"; `ORIVECT`: "Large-circle interpolation" | [Siemens PGA, 6.2.6, 6.2.7] |
| Siemens | `TRAORI` with `ORIAXES`, or `ORIMKS` | P3: "linear interpolation takes place between the rotary axis positions" | [Siemens PGA, 6.2.6] |
| Haas | `G234` | tip line: "maintains a static tool tip position through rotary feed moves"; the axis law between block ends is not stated. Taken as P3 (the program gives rotary angles). **Assumed** | [Haas UMC, ch. 4] |
| Centroid | `G43.4` | tip line: "the tip of the tool moves in a straight line"; axis law not stated. Taken as P3. **Assumed** | [Centroid mill, 12.17] |
| FANUC 30i-B | `G43.4` | with posture control (`P1`) the great circle, P2; without (`P0`) linear rotary axes, P3; the tip is on the line within parameter 19752 with CRS = 1 | [multi-axis-controllers.md](multi-axis-controllers.md), 1 |
| any, without the mode | none | P4 | |

An assumed law is not a risk left open: the decoder rebuilds the block with
the declared law, and P3 is the law with the larger deviation from the
plan, so a controller that in fact runs P2 stays inside the same bound.

### 3.2 P4: all joints linear

Let the block's joint changes be `Δq` and `Δ_J` (the absolute change of
rotary joint `J`), and build the tip in the order the chain does. Start
from the constant point `x = τ`. Apply the head joints from the tool
outward, add `q`, then undo the work joints from the base outward. Each
step is

    y(s) = p + Rot(u, ±θ(s)) (x(s) − p),     θ linear in s, |θ' | = Δ

Differentiating twice, with `K = [u]×` (so `Rot' = ±Δ K Rot`,
`Rot'' = Δ² K² Rot`, `|K v| ≤ |v|`, and `|K² v|` is the distance of `v`
from the axis):

    y'  = ±Δ K Rot (x − p) + Rot x'
    y'' = Δ² K² Rot (x − p) ± 2Δ K Rot x' + Rot x''

    |y' | ≤ Δ D + V                                               (3.1)
    |y''| ≤ Δ² D + 2 Δ V⊥ + A                                     (3.2)

where `V ≥ sup |x'|`, `V⊥ ≥ sup |K x'|`, `A ≥ sup |x''|` and
`D ≥ sup_s dist(x(s), axis)`: `Rot` turns about `u`, so `|K Rot x'| = |K x'|`,
the part of `x'` across the axis. `V⊥ ≤ V` always; for the first work joint,
which meets the linear joints' way as it is, `V⊥` is the head joints' `V` plus
`|K Δq|`. A move along a table's axis while it turns bends nothing. The
distance to the axis changes only by what is across it, at most `V⊥` per unit
`s`, so from the two end distances `D0`, `D1`:

    D ≤ (D0 + D1 + V⊥) / 2                                        (3.3)

(the larger of `D0 + sV⊥` and `D1 + (1−s)V⊥` is least at their crossing).
The step that adds `q` adds `|Δq|` to `V` and nothing to `A`. Run the
steps with `V = A = 0` at the start; call the final values `V_tip`,
`A_tip`. The work frame `F` is rigid and changes neither.

The straight line through the block's two end tips is the linear
interpolant of `w(s)`. For any unit `n`, the scalar `n · w(s)` differs from
its linear interpolant by at most `s(1−s)/2 · sup |n · w''|` (the error of
linear interpolation), so:

> **Tip bound (Proven).** `|w(s) − ((1−s) w0 + s w1)| ≤ A_tip / 8` for all
> `s`, with `A_tip` from (3.1)-(3.3).                               (3.4)

For one rotary joint and a point at distance `D` from its axis this is the
familiar `Δ² D / 8` plus `Δ |K Δq| / 4`.

The same argument gives the tip's speed: `w'(s) − (w1 − w0)` is
`∫ (w'(s) − w'(σ)) dσ`, at most `A_tip ∫ |s − σ| dσ ≤ A_tip / 2`:

> **Tip speed bound (Proven).** `|w'(s) − (w1 − w0)| ≤ A_tip / 2`.   (3.5)

**Axis.** The tool axis is `k0` under the same rotations without the
shifts: (3.2) with `D = 1` and no `q` gives `|a''| ≤ (Σ_J Δ_J)²`. The
great-circle interpolation `σ(s)` of the block's end axes, `Ω` apart, has
`|σ''| = Ω²`. Both are unit vectors and agree at the ends, so
`|a(s) − σ(s)| ≤ ((ΣΔ)² + Ω²)/8`, and two unit vectors a chord `c` apart
are `2 asin(c/2)` apart in angle:

> **Axis bound (Proven).** The angle between the tool axis and the
> great-circle interpolation of its end values, at the same `s`, is at most
> `2 asin( ((Σ_J Δ_J)² + Ω²) / 16 )`.                               (3.6)

`Ω ≤ ΣΔ` always (the great circle is the shortest way), so `(ΣΔ)²/4` in
chord is a simpler, looser form.

### 3.3 P3: tip line, rotary joints linear

The tip is on its chord by the controller's own definition, so the tip
deviation from the plan is zero and the bound is (3.6) alone. The cutter is
a body, not a point: a point of the tool at distance `ϱ` from the tip is
off its planned place by at most `2 ϱ sin(ε/2)` when the axis is off by
`ε`. That is what section 5 adds to the sweep.

`interpolation.py` I1 and I2 compare (3.4)-(3.6) with dense sampling of the
forward kinematics on five machines: the largest ratio of true deviation to
bound was 0.999 (tip), 0.997 (tip speed) and 0.487 (axis), so the tip bound
is attained and never exceeded.

### 3.4 The subdivision rule

Given a planned block (P2: tip chord, axis great circle) and the
tolerances `tol_tip`, `tol_axis` the lowering may spend:

1. Solve both ends (2.3, 2.6). Compute the bound for the target law: (3.4)
   and (3.6) for P4, (3.6) for P3, nothing for P2.
2. If both are within tolerance, emit the block.
3. Otherwise split the **plan** at its middle (`s = 1/2`: the midpoint of
   the chord, the middle of the great circle), solve the new pose, and
   recurse on both halves, carrying the joint angles forward so each half
   starts where the last ended.
4. Stop at a declared depth (42: a block 2⁻⁴² of the original, which reaches
   the half turn of a path that misses the pole by the 1e-9 rad inside which
   the outer joint is free; 24 stops about 1e-6 rad short of it). A half that
   still fails there is refused, naming the pose.
5. Join neighbours of one planned block that one block also holds: halving
   leaves up to twice the blocks the bound needs, and near the pole a ladder
   of ever shorter ones.

Splitting the plan, not the joint path, is what keeps the result on the
plan: the new end point is exact, and each half's own bound is evaluated
from its own joint ends. Away from the singular direction the joint angles
of a half are about half the parent's, so every term of (3.2) falls by four
and the number of blocks is about `√(bound / tolerance)`.

The decoder's comparison then holds each decoded block to the plan at the
same `s` within `tol_tip` and `tol_axis` plus the rounding of the words
(10.6), which is the existing rule for lowered arcs.

### 3.5 Near the singular direction

(3.6) does not contain `ρ`. A block is small enough when
`(ΣΔ)² + Ω² ≤ 16 sin(tol_axis/2)`, so the outer joint may turn about
`√(8 · 2 sin(tol_axis/2))` in a block whatever the distance from the pole,
and a pass that swings it through `Φ` needs about
`Φ / √(16 sin(tol_axis/2))` blocks. For a great-circle path that reaches
`λ` either side of its closest point, at angle `ρ_min` from the pole, a
right spherical triangle gives the swing

    Φ = 2 atan( tan λ / sin ρ_min )                               (3.7)

which tends to π as `ρ_min → 0`. So the block count is bounded as the path
approaches the pole (I4: 78, 108, 108, 106 blocks for `ρ_min` of 0.1 to
0.0001 rad at 0.02°, with swings of 143.1° to 180.0°, where (3.7) gives
143.2° for the first; the uniform estimate above is 59.4 for a half turn,
and bisection lands within a factor of two of it). What does shrink is the
tip distance covered by those blocks, and with it the feed (4.3).

A path through the pole itself is 2.5: continuous when the tilt joint can
change sign (I3: 16 blocks, zero axis error), otherwise the rule above
does not converge, because the outer joint's half turn is not made smaller
by cutting the path (I3: refused at depth 24, with the joint 180.000° from
where it must be). The lowering detects that case before recursing: both
ends reachable, the middle singular, and no branch that keeps the outer
joint; it then emits the path up to the pole, the `Reposition` move of 2.5,
and the rest.

---

## 4. Feeds and dynamics

### 4.1 What is declared

Added to the machine declaration, next to `max_feed_mm_min` and
`max_axis_feed_mm_min` (`python/camlib/postprocessor.py:785`, `:813`): for
each rotary joint its rate limit `ω_J` (rad/s; LinuxCNC `[JOINT_n]
MAX_VELOCITY` in angular machine units per second [LinuxCNC INI]) and
acceleration limit `α_J` (`MAX_ACCELERATION`). The scheduler
(`src/dynamics.rs`) has one tangential acceleration and no jerk
(`src/dynamics.rs:441`); joint acceleration is added as a limit on the same
footing, and jerk stays out because the engine has no jerk model to hold it
against.

### 4.2 Tip feed and joint rates

Let a block have tip chord `l`, programmed tip feed `F` and so nominal time
`T = l / F`.

**Rotary joints** (P3, P4): linear in `s`, so joint `J` turns at
`Δ_J / T` throughout the block. **Proven** (definition).

**Linear joints in tool-centre-point mode** (P2, P3): from (2.4),
`q(s) = R_W(F(w(s))) − R_H(τ)` with `w` on its chord. By (3.1) applied to
both chains,

    |q'(s)| ≤ l + Σ_work Δ_J D_J + Σ_head Δ_J D_J  =: V_q          (4.1)

with each `D_J` from (3.3): the distance from the work point (for a work
joint) or the tool tip (for a head joint) to that joint's axis, at the
block's ends. The speed of the linear joints is at most `V_q / T`.
**Proven**; I2 measured a largest ratio of 0.992.

**Tip speed without tool-centre-point mode** (P4): by (3.5) the tip's speed
is within `A_tip / (2T)` of `l / T = F`: a relative error of at most
`A_tip / (2 l) = 4 E / l`, with `E` the deviation bound (3.4). So the
block rule that holds the tip on its path to `E` also holds the feed to
`4E / l`, and nothing more needs checking for it.

### 4.3 The feed a block may have

    T ≥ max( l / F,                       the programmed feed
             l / F_max,                   the machine's path feed limit
             max_J Δ_J / ω_J,             each rotary joint's rate
             max_k |Δq_k| / v_k           (P4: each linear joint is linear)
          or V_q / min_k v_k,             (P2, P3: by (4.1), every linear
                                           joint's speed is at most V_q / T)
             √(max |q''| / a_n) )         the linear joints' acceleration

**`max_normal_accel_mm_s2`, `a_n`, is taken on the linear joints' own path**,
not on the tip's in the work: it is what the axes push. It is the acceleration
they need to follow the block's path `q(s)` at its steady rate, `|q''(s)| / T²`:

- the rotary joints held (every fixed-axis move, at any angle): `q` is a rigid
  image of the tip's path, so an arc of radius `R` asks for `v² / R`, as on a
  machine without rotary joints;
- a joint-linear block (P4, and the cylinder modes, where the control moves the
  joints): the linear joints run straight and need none; the rotary joints have
  their own limits;
- a tool-centre-point block (P2, P3): a tip at rest `D` from a joint that turns
  at `ω` has the linear joints go round it at `ω² D`. `|q''|` is the greatest
  second difference of `q` over pieces in which the joints turn at most 0.05 rad
  together, short of the greatest value by less than a thousandth; a short block
  has its own mean;
- the face (polar) modes: machine X runs the radius `r` of the figure, and the
  table the rest: `r''`, exactly. For a line passing `d` from the axis it is
  `v² d² / r³`; for an arc of radius `R` round a point `D` from the axis
  `|r - (D² - R²)² / r³| / 4` per radian of it squared, greatest where the arc is
  nearest to the axis or farthest from it, and none round the axis itself.

An arc is held as planned, before any chords are made of it. The joins between
blocks are the scheduler's, as in three axes. The lowering, `machine.schedule`
and the posts' checks (of the words as read back) all take it so. A plan over
the limit is refused where its feed is given (a fixed axis, a block given in
joints) and slowed where the lowering sets the feed; rounding alone slows the
block (4.4).

The largest block feed that meets all of them is the block's feed; where it is
below the programmed feed the block is **limited**, and the run reports
the lowest ratio and where. Acceleration: between consecutive blocks joint
`J`'s rate changes by `|Δ_J/T − Δ'_J/T'|`; the scheduler's junction rule
(`src/dynamics.rs:384-423`) takes the extra limit that this change be
reachable within the two blocks at `α_J`, as it already does for the
tangential acceleration: `|Δ_J/T − Δ'_J/T'| ≤ α_J (T + T')/2`. (**Proven**
to be needed: the two mean rates differ by the acceleration averaged over
corresponding instants of the two blocks, which are `(T + T')/2` apart on
average. Taking the whole `T + T'` would let a joint alternate between rates
it cannot reach.) These are checks of the nominal motion, as
`src/dynamics.rs:441` says of the existing ones; a controller's own
look-ahead is not modelled.

### 4.4 What the F word means, per controller

| Controller | Mode | The F word | Source |
|---|---|---|---|
| all | `G93` inverse time | `F = 1/T` with `T` in minutes: "an F word means the move should be completed in [one divided by the F number] minutes" (LinuxCNC); "the time (in seconds) to complete the programmed motion using G93 is, 60 (seconds) divided by the F value" (Haas); "the inverse time feedrate is the inverse of the amount of time that a move is allowed to take" (Centroid); "The inverse-time feedrate specifies the time required to execute the motion commands in a block" (Siemens) | [LinuxCNC G-code, G93; Haas mill, p. 366; Centroid mill, 12.40; Siemens PG, 7.1] |
| LinuxCNC | `G94`, a block that moves any of X Y Z | units per minute "in the XYZ cartesian system, and all other axes (ABCUVW) move so as to start and stop in coordinated fashion" | [LinuxCNC machining-center, "Feed Rate"] |
| LinuxCNC | `G94`, a block of rotary axes only | "the F word is in rotary units in the ABC 'pseudo-cartesian' system": degrees per minute of `√(ΔA² + ΔB² + ΔC²)` | the same |
| Haas | `G94` with `G234` | allowed: "if your mill supports Tool Center Point Control (G234), you may use G94 (feed per minute)" | [Haas mill, p. 244] |
| Haas | without `G234` | "G93 inverse time feed mode must be in effect for simultaneous 4- or 5-axis motion"; at most `F45000`; an F on every block | [Haas mill, p. 244, p. 366] |
| Haas | `G94`, one rotary axis | the control turns mm/min into an angular rate with Setting 34, "4th Axis Diameter" | [Haas mill, p. 448] |
| Siemens | `G94` with rotary axes in `FGROUP` | path feed in the linear unit, a rotary axis counted at its reference radius `FGREF` (default: 1 degree = 1 mm, radius 57.296 mm) | [Siemens PG, 7.1] |
| Centroid | `G93` | minutes by default; bit 3 of machine parameter 56 selects inverse seconds | [Centroid mill, 12.40, 15.3.41] |
| FANUC 30i-B | `G93`, `G94` | inverse time in minutes, which is what is posted for a block that turns an axis; per minute takes millimetres and degrees in one root | [multi-axis-controllers.md](multi-axis-controllers.md), 1 |

Rules that follow, each **Proven** from the quoted definition:

- **Inverse time.** `F = 1 / T` with the planned time of the block,
  `T = l / F_tip` for a planned tip length `l`, or longer where a joint's
  rate asks for it. It is written on every block (required by LinuxCNC,
  Haas and Centroid) and says the time whatever the position words round
  to. A joint that the plan turns at its greatest rate has the time for the
  turn its rounded words ask, up to one step of the word more. So has a
  block planned at the machine's highest path feed or axis speed, for the
  way between its rounded words. The dialect declares the largest F
  (Haas: 45000) and a block shorter than `F_tip / F_max` is merged or, if
  it cannot be, written with that F, which runs it slower than planned (10.5).
- **Tool-centre-point mode, `G94`.** `F = F_tip`: the controlled point is
  the tip and the feed is its speed in the programmed coordinates. This is
  the definition for LinuxCNC (the programmed XYZ are work coordinates
  under tool-centre-point kinematics) and stated for Haas; for Siemens it
  holds when the path group is the geometry axes (`FGROUP()` default).
  A block that turns no joint is written so, whatever its words round to,
  and slower only where they would take an axis beyond its speed. So is a
  move whose tool axis is fixed, a line by its rounded end and an arc by its
  rounded end and centre.
  One that turns a joint is written for its planned time, as with inverse
  time: `F = l' / T`, `l'` the length between the *rounded* points, which
  is the one the control times.
- **No tool-centre-point mode, LinuxCNC `G94`.** If the block moves X, Y or
  Z: `F = |Δq| / T`, the speed of the linear joints; else
  `F = √(Σ Δ_J²) / T` in degrees per minute (reading "pseudo-cartesian" as
  the Euclidean length of the rotary words' changes). Posts use `G93` instead
  wherever it exists, because this rule changes with which words a rounded
  block happens to contain; it is given so the decoder can read programs
  that use it.
- **A `Reposition` move** (2.5) has `l = 0`: its time is
  `T = max_J Δ_J / ω_J` at a declared fraction of the joint rate, written
  as inverse time or as a rotary-only block.

What is checked: for every decoded block, the time its F word gives under
the controller's rule against the planned time, or against `l' / F_tip`
where no joint turns. Under each rule above a block's time and its F are
inversely proportional, so the F that would be exact is `F` times the one
time over the other, and the written one may differ from it by its own
rounding alone: half a step in feed per minute, a step down in inverse time
(`RotaryPost.feed_rounding`). Where the nearest step of a feed per minute
would take the block over a feed, axis speed or joint rate that the plan
keeps, the next lower step is written, and for that block alone up to one
step down is allowed and nothing up. The speed it gives must also be within
`feed_tolerance_mm_min`. The joint rates and accelerations of 4.3 are held to
the declared limits.

---

## 5. Swept volume and stock

### 5.1 What must be bounded, and in which direction

For a move with pose `(w(s), a(s))` and a tool that is a solid of
revolution `T = { h k + r n : r ≤ R(h) }` about its axis, the true sweep is
`Σ = ∪_s g(s) T`, with `g(s)` the pose as a rigid map. The tri-dexel stock
(`src/dexel.rs`) keeps for each ray possible and certain material and needs
two sets per move:

| Use | Set | Direction | What it changes |
|---|---|---|---|
| Removing certain material; a definite contact or gouge of certain material | **outer** `O ⊇ Σ` of the cutting part | may be too large | `certain −= O`: never claims material that the cutter may have reached |
| Removing possible material; remaining stock; proving a later move clear | **inner** `I ⊆ Σ` of the cutting part | may be too small | `possible −= I`: never claims a void the cutter may not have made |
| Collision of neck, shank, holder, head | **outer** of the non-cutting part | may be too large | must miss possible material, else the move is refused as today (`src/dexel/sweep.rs:690-724`) |
| Gouge of the part | **outer** of the cutting part against the target grown by its error | may be too large | must stay within the tolerance, else the move is unproven (8.4) |

This is the existing contract (`src/dexel/sweep.rs:8-32`), which already
carries a path error `e` per chord. What is new is a tool axis that is
neither a stock axis nor constant.

### 5.2 The pose lemma

> **Lemma 1 (Proven).** Let `g`, `g̃` be two poses and `B ⊆ T` a part of
> the tool, and suppose every point `y` of `B` satisfies
> `|g(y) − g̃(y)| ≤ ε`. Then `g(B) ⊆ g̃(B) ⊕ ball(ε)`, and
> `g̃(B ⊖ ε) ⊆ g(T)`, where `B ⊖ ε = { y ∈ B : ball(y, ε) ⊆ T }`.

Proof. The first is the hypothesis. For the second take `y ∈ B ⊖ ε` and
put `y' = g⁻¹ g̃ (y)`. `g` is an isometry, so
`|y' − y| = |g̃(y) − g(y)| ≤ ε`, hence `y' ∈ T` and `g̃(y) = g(y') ∈ g(T)`.

Taking the union over `s`: if a reference motion `g̃(s)` stays within `ε`
of the true one on `B`, then the sweep of `B` grown by `ε` under `g̃`
contains the true sweep of `B`, and the sweep of `B` shrunk by `ε` under
`g̃` is inside the true sweep. The true motion is then replaced by pieces
whose sweep has a closed form.

A ray is a prism, not a line: with half-diagonal `r` of its cross-section,
a cross-section at `x` meets a set only if the centre line's point is
within `r` of it, and lies inside a set if the centre point is inside the
set shrunk by `r`. So `r` adds to `ε` on both sides, exactly as
`src/dexel/sweep.rs:10-16` does today.

**Whole-tool pieces.** Cut `[0,1]` into pieces; in a piece let the
reference be the tool at the piece's middle axis `ā`, its tip moving on
the chord of the piece's two end tips. With `e_tip` the tip's distance
from that chord and `δ` the largest angle between `a(s)` and `ā`, a point
at distance `ϱ` from the tip is displaced by at most

    ε = e_tip + 2 ϱ sin(δ/2)                                      (5.1)

(a rotation by `δ` about the tip moves it `2ϱ sin(δ/2)`). This is correct
and simple, and it is first order in the piece: with `ϱ` the tool's
length, a tolerance `g` needs pieces of `g/ϱ` rad. It is the fallback.

### 5.3 Windows: second order where it can be, first order only at the ends

> **Lemma 2 (Proven).** Let `c` be a point on the true tool axis at height
> `h̄`, `a` the true axis, and let a reference point `c̃` and unit vector
> `ā` satisfy `|c − c̃| ≤ e` and `∠(a, ā) ≤ δ < π/2`. For `U, ρ > 0`:
>
> (a) the reference cylinder
> `{ c̃ + u ā + r m : |u| ≤ U, r ≤ ρ, m ⊥ ā }` lies inside the true region
> `{ |height − h̄| ≤ e + U + ρ sin δ, radius ≤ ρ + e + U sin δ }`;
>
> (b) the true window `{ |height − h̄| ≤ U, radius ≤ ρ }` lies inside the
> reference cylinder of half-height `U + e + ρ sin δ` and radius
> `ρ + e + U sin δ`.

Proof of (a). For `x = c̃ + u ā + r m`, `x − c = (c̃ − c) + u ā + r m`. Its
component along `a` is at most `e + |u| + r |m · a|` in size, and
`|m · a| ≤ sin δ` because `m ⊥ ā`. Its component across `a` is at most
`e + |u| sin δ + r`, because the part of `ā` across `a` has length
`sin ∠(a, ā) ≤ sin δ`. (b) is the same with the roles exchanged.

Consequences, for a window of the tool between heights `h̄ ± U` where the
cutter's radius is between `R_min` and `R_max` over the heights (a) names:

- **Inner.** The reference cylinder of radius
  `R_min − e − U sin δ` and half-height `U` is inside the true tool,
  provided the heights `h̄ ± (e + U + ρ sin δ)` are inside the tool.
- **Outer.** The window is inside the reference cylinder of radius
  `R_max + e + U sin δ` and half-height `U + e + R_max sin δ`.

Now let each window follow **its own** chord: `c̃(s)` on the straight line
between the window centre's two end positions. The centre is
`c(s) = w(s) + h̄ a(s)`, so by the interpolation bound of 3.2

    e ≤ e_tip + h̄ sup |a''| / 8  =  e_tip + h̄ Ω_p² / 8           (5.2)

for a piece in which the axis turns `Ω_p` on a great circle (P2), and
`δ = Ω_p / 2` with `ā` the middle axis. For P3 and P4, `sup |a''|` is
`(ΣΔ)²` and `e_tip` is (3.4), both per piece.

The error budget of a window is then

    across the axis:   e + U sin δ     = e_tip + h̄ Ω_p²/8 + U Ω_p/2
    along the axis:    e + R sin δ     (matters only at an end face)

The flank of the tool is covered by overlapping windows, and a window's
error along the axis only slides it over its neighbours; so on the flank
the first-order term is `U Ω_p / 2`, which the window's own height
controls, not the tool's length. Only where the tool really ends (its
bottom face, a bull-nose corner, the top of the cutting length) does the
first-order term `R sin δ` show, and only for the windows that hold those
ends. So each window takes its own number of pieces: few for the flank,
more for the two end windows, and the many small pieces of an end window
touch only the rays its thin sweep reaches.

Inner windows are made a quarter taller than their spacing (radius reduced
for the taller `U`), so the inner sets of neighbours overlap: adjacent
reference cylinders have different chords and are offset sideways by up to
`2U sin δ`, and without the overlap a ray could cross a crack between them.

### 5.4 Cutter shapes in windows

A window needs `R_min` and `R_max` of the profile over a height range,
which `PreparedCutter::radius_at`, `heights_at_radius` and `widest_height`
(`src/tool.rs:318-336`) already give for unimodal profiles and the kernel
already uses (`src/dexel/sweep.rs:193-203`). A profile that changes within
the window (a taper, a barrel's flank, a bull-nose corner) is bounded by
frusta, not cylinders: the sweep primitive of 5.6 takes a linear radius
`A + m h`, and the bounds of Lemma 2 apply with `R_min`, `R_max` replaced
by lines that lie inside and outside the profile over the widened heights.
A point within the window is displaced by at most `e + U sin δ` across the
axis and `e + ρ sin δ` along it, so a line `r ≤ A + m h` is moved by
`(e + U sin δ) + |m| (e + ρ sin δ)` (**Proven**: if `r ≤ A + m h` then
`r' ≤ A + m h' + |m| |h' − h| + |r' − r|`). The number of frusta
for an arc of radius `ρ_c` to a tolerance `g` is about
`arc length / √(8 ρ_c g)`.

Non-cutting parts (neck, shank, holder sections: `Profile.pieces`,
`src/dexel/sweep.rs:84-181`) are frusta already and use the outer bound
only.

### 5.5 Balls: no first-order term at all

A ball has no orientation. If the cutter contains a ball of radius `R_b`
centred on its axis at height `h_b` (a ball end: `h_b = R_b = R`; a
lollipop: its sphere), the ball's sweep is the sweep of a ball whose centre
follows `c(s) = w(s) + h_b a(s)`, and by Lemma 1 with (5.2):

> the capsule of radius `R_b − e` about the centre's chord is inside the
> true sweep, and the capsule of radius `R_b + e` contains the ball's
> sweep, with `e = e_tip + h_b Ω_p² / 8`. **Proven.**

This is second order in the piece, and it is the part of a ball-end cutter
that makes the finished surface. The same holds for any ball inside the
cutter: a cylinder of radius `R` contains the balls of radius `R` centred
on its axis between `R` and `H − R`, so a chain of them `Δh` apart is an
inner set for the flank with error `e + Δh²/(8R)`, second order in both
the piece and the spacing. The inner bound of a flank is the union of the
windows' and the chain's.

`sweep.py` V2 samples Lemma 2 directly (largest coordinate over allowed:
0.9991 inner, 0.9992 outer, so the lemma is tight and holds). V3 and V4
run a flat and a ball cutter along a tip line with the axis turning 28.8°
and test 240 lines each against dense sampling of the true motion: no
point of the true sweep outside the outer set, no point of the inner set
that the true motion does not cut, for whole-tool pieces, windows, windows
with a ball chain, and the ball's capsules. Section 14 gives the widths.

### 5.6 The primitive: a line against a frustum moved along a chord

Every piece above is: a frustum `{ b + h k + r n : h0 ≤ h ≤ h1,
r ≤ A + m h }` (fixed unit axis `k`; `m = 0` for a cylinder) whose base
point moves `b(s) = b0 + s d`, against the line `c + x e`. Put
`P = c + x e − b0 − s d`, split along and across `k`:

    h = α + β x − γ s,       α = (c − b0)·k,  β = e·k,  γ = d·k
    P⊥ = U + x E − s D,      U, E, D the parts of c − b0, e, d across k

The point is in the sweep when, for some `s`,

    0 ≤ s ≤ 1,   h0 ≤ h ≤ h1,   A + m h ≥ 0,
    Q(x, s) = |U + x E − s D|² − (A + m (α + β x − γ s))² ≤ 0

`Q = a11 x² + 2 a12 x s + a22 s² + 2 b1 x + 2 b2 s + c0` with

    a11 = E·E − m² β²        a12 = −E·D + m² β γ      a22 = D·D − m² γ²
    b1  = U·E − m β W        b2  = −U·D + m γ W       c0  = U·U − W²
    W   = A + m α

The feasible set in the `(x, s)` plane is the preimage of a convex body
under an affine map, so it is convex and its shadow on the `x` axis is one
interval. Its two ends are among finitely many candidates:

1. where the conic `Q = 0` has its tangent along `s`: `∂Q/∂s = 0`, that is
   `s = −(a12 x + b2)/a22`, put into `Q = 0` (a quadratic in `x`);
2. where the conic meets each boundary line `s = 0`, `s = 1`, `h = h0`,
   `h = h1` (a quadratic along each line);
3. the corners of those lines.

The interval is the least and greatest `x` among the candidates that
satisfy every inequality. **Proven**: an extreme point of a compact convex
set in a direction lies on its boundary, where either the conic alone is
active (1), the conic and a line (2), two lines (3), or one line that is
itself at constant `x`, whose end points are among (2) and (3).

A ball moved along a chord is the capsule; its interval is the least and
greatest of the line's crossings with the two end spheres and with the
cylinder about the chord where the foot is on the chord.

`sweep.py` V1 compares the frustum interval with brute force on 171 random
cases with cylinders and cones, lines along and square to the axis, plunges
and zero-length chords: no brute-force point outside the closed form, and
both ends of every closed-form interval satisfy the frustum's own
inequalities at the `s` they name.

For rays along a stock axis and a tool along a stock axis, this reduces to
the kernel's present stadium and column tests; those stay, as the exact
fast path (`src/dexel/sweep.rs:597-619`).

### 5.7 The kernel

`DexelStock::preview_sweep_pose(tool, motion, fraction, options)`:

1. Build the pieces. For P1 with an oblique axis there is one piece per
   existing chord and `δ = 0`: Lemma 2 with `e` the chord's error, exact up
   to the profile's frusta. For P2-P4, choose per window the number of
   pieces from its budget in 5.3 and the declared
   `SweepOptions.axis_error_mm` (new, beside `chord_error_mm`).
2. For each of the three grids, visit the rays whose prisms meet a piece's
   bounding box; for each, the outer and inner intervals from 5.6 with
   `ε` grown by the ray's half-diagonal and the numeric guard.
3. `certain −= outer`, `possible −= inner`, as now
   (`src/dexel/sweep.rs:633-661`).
4. The non-cutting pieces' outer intervals must miss possible material in
   one grid (`grid_clear`, `:728-778`), else the move is refused with the
   existing message.

Budgets, cancellation, the changed-ray delta and the receiver's re-check
are unchanged. The work is bounded by `max_cell_visits` as now; a move
that exhausts it is refused, not approximated.

As built (`src/dexel/pose.rs`), three things are done per ray rather than
per move, each by the results above:

- **Windows.** The heights a ray's own possible material can see of the
  tool are read off the interval of a first, wider bound, and the window of
  5.3 is cut down to them, centred on its own chord. No fixed windows, and
  no cracks between them: the whole window is one convex body on one chord,
  its curved parts frusta within `chord_error_mm`.
- **Pieces.** A piece is halved for a ray only while its error is above
  `axis_error_mm` and its halves can still move that ray's bounds by more.
  The end faces' first-order term is so paid only by the rays that see
  them, and a ball chain (5.5) is not needed: the window's own height is
  already what sets the flank's error. The tip's ball keeps its capsule.
- **The ray's width.** `r` on both sides is exact only where a surface is
  seen edge on. The sweep `C` of a convex body on a chord is convex, so a
  cross-section is inside `C` where its four corners are; and the largest
  `x` of `C` over the cross-section, a concave function `f` of the place in
  it, is at most `2 f(centre) − min f(corners)`, since
  `f(δ) + f(−δ) ≤ 2 f(0)`. Both are exact for a plane. Where a corner
  misses `C`, `r` stays. (**Proven**.)

Lemma 2's two displacements hold point by point: a point `u` along the
reference axis and `ρ` across it is off by at most `e + |u| sin δ` across
the true axis and `e + ρ sin δ + |u| (1 − cos δ)` along it.

### 5.8 Holder, head, table and fixtures

Two different questions, answered by two mechanisms that already exist
separately:

- **Tool assembly against stock**: 5.7, in work coordinates, for every
  move including rapids and index moves (the assembly's cutting part
  counted as non-cutting on a rapid, as `proves_clear` does,
  `src/dexel/sweep.rs:784-883`).
- **Machine bodies against each other, the fixtures and the stock**: the
  declared machine model (`src/machine/`), in machine coordinates. Its
  bodies gain a mount on a rotary joint (`Mount::Joint(id)`), and its
  separation test gains rotation by the same idea as Lemma 1.

> **Lemma 3 (Proven).** Over a piece of a block, a point of a body carried
> by joints with changes `Δ_J` moves at most
> `d = |Δq_piece| + Σ_J Δ_J D_J` from where it is at the piece's start,
> `D_J` the body's largest distance from joint `J`'s axis (from (3.1) and
> (3.3) applied to the body's vertices). If two convex bodies, placed at
> the piece's start, are separated along some axis by more than
> `d_1 + d_2`, they are disjoint throughout the piece.

The checker tests separation at the piece's start with the existing convex
test (`src/machine/geometry.rs`), accepts the piece when the gap exceeds
`d_1 + d_2` plus the calibration interval, and bisects the piece otherwise,
within `Options.max_axis_tests`; exhaustion is `uncertain`, as now
(`docs/machine.md`, "What is checked"). Stock against machine bodies uses
the same lemma with each stock cell's box as the convex body, which is how
`check_stock` (`src/machine/session.rs:795-900`) places stock today, now
turned by the work joints.

This replaces "caller-certified complete swept envelope" for rotary index
moves. Tool-change envelopes stay as they are: a tool changer is not part
of the kinematic chain.

---

## 6. 3+1 and 3+2 (#3, #5)

An indexed job is three-axis work between index moves. Nothing in the
planners changes; what is new is where the stock lives, how the machine is
turned, and how the program says so.

### 6.1 One stock for the job

A job with more than one setup keeps **one tri-dexel stock in the part's
own frame** for all of them. A setup's `WorkFrame` (`src/motion.rs:871`)
already places it in that frame: `to_design` maps setup coordinates to the
part, and the setup's tool axis in the part is `frame.z`. Each move of a
setup is swept into the shared stock as law P1 with the axis `frame.z` and
the tip `to_design(tip)`: with the existing signed-axis kernel when
`frame.z` is a stock axis (every 90° index), with 5.7 otherwise. Stock is
therefore carried with no transfer and no loss between setups, undercuts
included, and the material check against the part
(`DexelStock::compare_solid`) is made once, in the part's frame.

The planners still read a height field in their own setup. Each setup
gets a **height view**: a `Stock` in setup coordinates that bounds the
shared stock from above along the setup's Z.

> **View rule (Proven).** Every possible span of a ray is a box (the
> ray's cell times the span). Material lies inside the possible sets of
> all three grids, so the boxes of any one grid cover it. For a setup
> column (a cell of the setup's grid, extended along setup Z), the highest
> setup-Z of the part of any such box that lies inside the column (the
> box clipped by the column's four planes) is an upper bound on the
> material in the column. The view's upper bound is the least of the three
> grids' values.

The bound is exact when the setup's axes are signed stock axes and the
grids share cells; otherwise it is high by no more than a tilted box
rises across one cell of each grid. The view's lower bound (certain
material) is claimed only where a setup column's prism below a height lies
inside one grid's certain boxes; elsewhere it is the stock's bottom, which
claims nothing. During the setup the view is cut by the existing
height-field kernel with the setup's own moves, which keeps it an upper
bound of the material (that kernel lowers a cell only where the cutter's
sweep covers the whole cell). Findings come from the shared
stock; the view only steers planning, as the tri-dexel run's view does
today (`src/dexel.rs:396-399`).

This lifts R8 and R9 of 1.2: indexable cutters and air moves take their
admission from the setup's view in the setup's own frame, where the tool
is along +Z.

### 6.2 The index move

Between two setups the job plans, as moves of the earlier setup's
operation (the way `regeneration::after_operation` adds the retract before
a tool change):

1. a retract to the declared index position (`Setup.index_position`:
   machine linear joints, declared, like a tool-change position);
2. the rotary move: law P4, a rapid, the linear joints held;
3. the approach to the next setup's start, in that setup.

From a table that a turning tool left elsewhere than the setup's own angles the
post goes the same way from where the joints stand, and the replay proves it (6.4).

A head that leans (`IndexedSetup::leans`) has its setup's Z aslant of the
machine's. From the start, or a tool change, at the top of the machine's
travel, a way over the work that is level in the setup climbs on the
machine, where there is no room. Where the operation's first move leaves
the travel so, the run first goes over at the machine's own height to the
line along the tool through that move's end, and the operation is planned
from there: down along the tool
(`StreamProducer::over_the_work`). The move is proven clear of the stock
as an index move is.

A tool changer with a place of its own (`ToolChangePosition` with `xy_mm`)
leaves the tool beside the work, where an operation that comes down to its
clearance height before it goes over would cross what stands there: a rotary
table's platter reaches higher than the stock's clearance. The run brings the
tool over at the height the change left it, and the operation is planned from
there (`StreamProducer::over_from_the_changer`).

with `RotaryClamp { joint, on }` events where the machine declares clamps
(Haas: "M10/M11 engages/disengages the fourth axis brake. M12/M13
engages/disengages the fifth axis brake" [Haas mill, p. 245]).

Proof that the index move is clear, both parts required:

- the tool assembly against the shared stock, by 5.7 on the P4 move in
  work coordinates (the stock turning past the tool is the tool moving
  round the stock);
- every machine body pair, the fixtures and the stock cells against the
  machine bodies, by Lemma 3.

Where the controller moves its axes independently in a rapid ("the axes
arrive at the programmed position at different times" [Haas mill,
p. 244]; `rapid_mode: axis_independent`, `docs/machine.md`), two rotary
joints may each be anywhere between their ends: Lemma 3 is applied over
that rectangle of angles, bisected in both. A move that may touch is
refused naming the two bodies and the angle, before any NC is written.
This is #3's "Index moves that would hit the part or a declared fixture
are refused".

### 6.3 Which solution

For a setup whose tool axis is `a = frame.z`, 2.3 gives up to two rotary
solutions, each with the turns its travel allows. The choice, in order:

1. inside the travel of every joint, with the whole setup's `q` range
   inside the linear travel (2.7). None: the setup is refused before any
   motion, naming the axis and the joint ("An unreachable plane ... is
   refused before any motion", #5);
2. the declared preference (`Kinematics.prefer`: a sign for the tilt
   joint), if it leaves one;
3. the least index time `max_J |Δθ_J| / ω_J` from the previous setup.

The setup's report states the solution taken and the one not taken.

The tool axis fixes two degrees of freedom; the setup's X direction about
it is the third. On a machine with two rotary joints the pair turns the
setup's X to a fixed direction in machine coordinates, at an angle `ψ`
about the tool axis from machine X. `ψ` is computed, not chosen:
`(cos ψ, sin ψ)` are the machine X and Y components of
`Rhᵀ Rw Fr frame.x`.

### 6.4 Posting

Two ways, declared per dialect; the decoder reads both.

**By explicit rotary positions.** The program positions the rotary joints,
then writes linear words for (2.4). During the setup the angles are fixed,
so `q(s) = Rw Fr w(s) + constant`: a rigid image of the setup's tip curve.

- *Table rotaries only.* `Rh = I`, so (2.2) puts the tool axis on machine
  `k0`: the setup's Z is the machine's Z and its XY plane is the machine's
  XY plane turned by `ψ`. Lines stay lines, XY arcs stay `G17` arcs,
  drilling cycles along Z stay cycles, and the length offset acts along
  the spindle as always (2.4). The words are `q` less the work offset: the
  setup's coordinates turned by `ψ` and shifted by `R_W(F(0))`, which
  moves with the angles. The post writes that shift into the words (the
  work offset is not touched), so the program is right for the declared
  rotary centres and work offset, which are premises of the machine model
  with their calibration interval, as `work_to_machine` is today.
  With `e` the error of the work offset, the axes are off by `e` at every
  angle, and the part, which is where the offset was measured with the
  table at zero, by `R e` (`R` the work joints' rotation): the tool is off
  the part by `(R − I) e`, nothing at zero and `2|e|` at half a turn. A
  mode in which the control turns the offset with the table (tool centre
  point, `G254`) has the axes off by `R e`, and nothing is left between
  the two. The machine check bounds what the posted block's mode does
  (`Checked.offset_turns`), and either where it is not known.
- *After a tool that turned.* With the tool along the setup's Z on a table
  about that direction the table's angle is free, and an operation whose axis
  turned leaves it where its cut ended (2.5). The next operation is planned,
  and held to the travel, at the setup's own angles. A tip at the distance `r`
  from the table's axis is `2 r sin(Δ/2)` elsewhere on the machine for an angle
  `Δ` off: from a changer 300 mm away and 67° off, 331 mm, beyond the end of
  an axis. The post therefore turns the joints back to the setup's angles
  before each operation (`RotaryPostEngine._back_to_setup`): the linear axes
  stand while they turn, so they leave no travel, and the way over the work is
  the planned one. Upright moves of the turning operation itself stay on the table
  as it stands and are read as moves of the joints held there (`AxisJoints` with
  equal ends), so that the replay holds them to the travel where they are made.
- *Machine positions.* A `G53` block names the axes' own positions: no
  offset has a part in it, so the axis stands there exactly
  (`Checked.machine_mm`) until a block commands it to a work position. The
  post therefore writes no word for an axis that such a block, or a tool
  change, has placed and that the next move keeps. At the end of its
  travel the word would ask for a place that may be beyond it. A way over
  the work names X and Y both, and before a cut every axis is sent to its
  work position ([posts.md](posts.md)): the part is where the offset has it.
- *A head rotary.* The tool axis is not machine Z. A plain length offset
  compensates along machine Z, so the controller must either have a
  tilted-plane or tool-centre-point function, or the program must carry
  the tool length: the words are the gauge point's positions from (2.4)
  with `L` inside. That is opt-in on the machine
  (`length_in_program=True`), posts with the length offset cancelled, and
  the export states that the program is valid only for the declared gauge
  lengths. Arcs and cycles are not in a principal plane then: arcs are
  lowered to checked lines and cycles written as their moves, both
  existing mechanisms.

**By the controller's plane function.** The program states the plane and
the controller does the rest.

| Controller | Function | What the words then mean | Status |
|---|---|---|---|
| Haas | `G254` after positioning the rotaries, `G255` to cancel | X Y Z are in the active work offset, "the appropriate offsets" applied for the table's angles: the word is `Rw Fr w` (the work point from the offset's origin, in machine directions at the table's angles), and the controller adds where the origin went. Rules: "All rotary motion must be complete before G254 is commanded"; "After G254 is invoked, you must specify an X-, Y-, and Z-Axis position prior to any cutting command", X and Y in one block and Z in another; "Cancel G254 with G255 immediately after use and before ANY rotary motion"; "The B-Axis value of the work offset ... MUST be zero"; retract with `G53` before rotary motion | Read [Haas UMC, ch. 5] |
| Siemens | `CYCLE800` (swivel), `CYCLE800()` to cancel | the plane by its point and three turns; the control turns the tables | Read [multi-axis-controllers.md](multi-axis-controllers.md), 2.1 |
| FANUC 30i-B | `G68.2` with `G53.1`, `G69` | the plane by two vectors (`P3`); `G53.1` turns the tool square to it | Read [multi-axis-controllers.md](multi-axis-controllers.md), 1 |
| Haas mill | `G268`, `G269` | a true tilted plane, for heads and for controls that have it | Read [multi-axis-controllers.md](multi-axis-controllers.md), 3.3 |
| LinuxCNC | none in the 2.9 G-code reference (no `G68.2`, `G53.1` or tilted-plane word in it) | explicit positions only | Read [LinuxCNC G-code] |
| Centroid | "TWCS (Transformed WCS)" for articulated-head machines is named in the parameter list; its programming is not described there | explicit positions | Partly read [Centroid mill, 15.3.67] |

A plane function is declared with its semantics from the manual, cited
(rule 1 of AGENTS.md); the FANUC, Siemens and Haas posts write theirs. The
explicit way covers every other controller.

**Decoding.** The decoder keeps the rotary joints as modal state. For each
block it forms `q` from the linear words and the active offsets, then the
tip and axis by (2.3), and compares with the plan in the part's frame.
Under `G254` it first maps the words back with the offset rule of the
table. It never reads the post's own angles.

### 6.5 What is refused

| Case | Reason |
|---|---|
| A setup whose tool axis no rotary solution reaches | geometrically impossible on that machine (2.3 existence, or travel) |
| An index move that may touch | would hit the machine or the part |
| `G254` on a work offset with a nonzero B value; rotary motion while it is active | the controller's manual rules it out |
| A head-rotary machine with neither a tool-centre-point or plane function nor `length_in_program` | would gouge or hit: a length offset along machine Z is wrong for a tilted spindle (2.4) |

---

## 7. Continuous 4-axis (#4)

One rotary joint `e` on the work side, turning while the tool cuts. By 2.3
the reachable tool axes are those with `e · t = e · k0`: on the usual
machine, every axis square to the rotary axis, at any tip position. Take
the rotary axis as work X for the formulas; the engine uses the declared
`e` and `p`.

### 7.1 Wrapping is exact for straight lines

The unwrapped plane has coordinates `(u, v)`: `u` along the axis, `v` arc
length at the wrap radius `ρ_w`. A point at depth `d` is at radius
`r = ρ_w − d`, angle `v/ρ_w` from the direction angles are measured from
(work Z here):

    W(u, v, r) = ( u,  r sin(v/ρ_w),  r cos(v/ρ_w) )

and the tool on centre has its axis along the radius there.

The map keeps the hand of the drawing. At `v = 0`, where `r = ρ_w`, its
derivatives along `u`, `v` and `r` are work X, Y and Z: `u`, `v` and
outward are right-handed there, and so everywhere, for a turn about X
carries the three along together. Someone outside the part with `u` to
their right sees `v` go up, so text reads as it was drawn and a cutter
climbs where it climbs in the plane. (Angles thus grow *against* the
right-hand rule about `e`. With the sine and the cosine exchanged the
drawing comes out mirrored.)

> **Proven.** A straight segment of the unwrapped plane, with the depth
> linear along it, is run exactly by linearly interpolated X, Z and rotary
> joints with Y on centre: the tip is on the wrapped segment and the tool
> axis is radial throughout.

Proof. On centre, (2.3) gives tip radius equal to Z less the tool length,
and axial position X. A table that a positive joint value `φ` turns about
`+e` by the right-hand rule brings the radius at angle `φ` under the tool
(`t = Rot(e, −φ) k0 = (0, sin φ, cos φ)`): the angle is the joint plus a
constant; for one that turns about `−e`, as the standard's A axis does
(positive is the tool's turn as the work sees it), it is minus the joint.
`u`, `v` and `r` are linear along the segment, so X, the joint and Z are. This is law P4, and in work coordinates it is a helix whose radius
changes linearly. `wrap.py` W1 runs it through the general inverse and
forward kinematics, assuming neither Y = 0 nor the joint's sign: tip off
the wrapped line by at most 5.1e-14 mm.

So wrapped work without a controller mode needs no linearisation of
straight moves at all, and each is one block however far it goes round
(`src/pose_lowering.rs`, on a machine with one rotary joint; a whole turn
ends where it began and is still a block, with its feed along the path and
not from end to end). An arc of the plan is either written natively under
the controller's cylindrical mapping (10.4) or lowered to chords in the
plane; a chord error `e` in the plane is at most `e` on the cylinder at any
radius up to `ρ_w`, because the wrap never stretches there (W2: largest
ratio 1.000000).

### 7.2 The cutter's footprint is not a disc

On centre at radius `r`, a cylindrical cutter of radius `R < r` cuts the
points whose distance from the radial line is at most `R`. In unwrapped
coordinates at that radius (arc length `v = rθ` from the tool):

    u² + r² sin²(v / r) ≤ R²                                      (7.1)

an oval: `R` along the axis and `r asin(R/r)` round the cylinder.

> **Proven.** disc(`R`) ⊆ footprint ⊆ disc(`r asin(R/r)`), since
> `r |sin(v/r)| ≤ |v|`, and `R² + r²(t² − sin² t)` increases in `t` up to
> `t = asin(R/r)` where it equals `(r asin(R/r))²`.

So a planar toolpath offset by `R` and wrapped **cuts into walls that face
round the cylinder** by `r asin(R/r) − R ≈ R³/(6r²)` (W3: 0.01137 mm for
`R` = 3 at `r` = 20). The ticket's "plan in the unwrapped plane ... the
new part is the mapping" misses this.

The fix is exact on the safe side and costs nothing: **plan with the
effective wrap radius**

    ρ_eff(r) = R / asin(R / r)                                    (7.2)

that is, scale arc length by `κ = sin t / t`, `t = asin(R/r)`, before
planning. In the scaled plane the footprint is inside the disc of radius
`R` and touches it on both axes:

> **Proven.** `r sin(v/r) ≥ κ v` on `[0, r t]` (a concave function above
> its chord), so (7.1) implies `u² + (κ v)² ≤ R²`. The planning disc
> exceeds the footprint, measured round the cylinder, by at most
> `r (tan φ − φ)` with `cos φ = κ`, reached at half-chord
> `r √(1 − κ²)`.

W7: no cut point outside the planning disc; the excess equals the bound;
0.00439 mm for `R` = 3 at `r` = 20. So walls along and round the cylinder
are exact, oblique walls keep at most that much stock, and nothing is
gouged. The existing planar planners run unchanged in the scaled plane.

### 7.3 Walls are not radial, and what is done about it

The planning radius `r` of 7.2 is one radius; the cutter cuts at all
depths. On centre its flank is the plane at distance `R` from the radial
line, so the wall it leaves is **parallel to the tool axis**, not radial.
Relative to the radial plane through the wall's edge at `r_top`:

    wall(r) = r sin( asin(R/r) − asin(R/r_top) )                  (7.3)

into the material, growing with depth (**Proven**: the flank meets the
circle of radius `r` at angle `asin(R/r)`; W4 confirms, and prints
0.4561 mm for `R` = 3, `r_top` = 20, 3 mm deep, and 0.0010 mm for an
engraving cutter of radius 0.1 at 0.2 mm). Siemens says the same of its
own cylinder transformation: with "a tool, whose diameter is less than the
groove width, the same groove wall geometry is not generated as with a
tool whose diameter is the same as the groove width" [Siemens PGA, 6.8.2].

Both kinds of wall are delivered:

- **Parallel walls** (`walls="parallel"`, on centre). The region is held at
  a declared reference radius (`top` or `floor`); the operation report
  states (7.3) at the other, and the material check is made against the
  solid an on-centre cutter makes, which the operation builds as its
  target: the wrapped region swept along the tool direction, not along
  radii. This is what engraving, shallow pockets and keyways want.
  How that solid is made, and why its stated error is a bound, is 7.7.
- **Radial walls** (`walls="radial"`). The wall is a ruled surface whose
  rulings are radii. A cylindrical cutter whose axis is parallel to the
  ruling and `R` off it along the wall's normal has its flank on the
  ruling: this is swarf milling (8.6) with tool axes square to the rotary
  axis, which one rotary joint reaches. The machine stands off centre by
  exactly `R` (W5: the general inverse kinematics give the Y offset, depth
  and flank distance to 2.1e-14 mm). Along a straight axial wall the cut is
  exact; along a wall that turns, the rulings twist and 8.6 gives the
  deviation. The cutter's flat end is then not at one radius (it spans `r`
  to `√(r² + 4R²)`: 1.5407 mm for `R` = 4, `r` = 20), so radial walls are a
  finishing pass after the floor is cut on centre.
  At an inside corner the cutter beside the one wall and beside the other
  stands parallel to two radii. For a wall round the axis and one along it at
  angle `θ_w` it touches both all the way between them where
  `s(θ) = R − r_f tan(θ_w − θ)` beside its radius, `r_f` the foot's: from
  `s = 0` to `s = R`, a concave curve. A straight move between the ends cuts
  the wall (`R` = 3, `r_f` = 17: 0.0115 mm in the middle), so the pass follows
  the curve in pieces that are clear, and the corner keeps the cutter's radius
  (`wall_corner_stock_mm`). An arc the cutter is inside of is a row of such
  corners, small ones: what stays there is counted in `wall_deviation_mm`.
  A wall between two corners may be too short for the cutter to stand beside
  it parallel to its own radii. It can still be touched: turned by `δ` from
  the radius of a point at `r` and `r sin δ` beside it the cutter's side is at
  that point, and its end, `r cos δ` from the axis, passes over the feet of the
  walls next to it that it would cut upright. So the pass turns from the one
  corner to the other leaning on the wall, and where it has to leave it on the
  way, runs the stretch again with its end just so much higher that it need
  not. (12 mm of wall at `ρ_w` = 20 between corners of 90° and 45°, 6 deep,
  `R` = 6: upright the cutter stays 0.23 mm off at best over the whole height;
  leaning it cuts all but the last tenth of a millimetre at the foot, where
  0.07 mm stays.)
  What stays on a straight wall is measured against the drawing. In the
  section at each `r` a corner takes `R tan(β/2)` of the wall, `β` the bend
  there; between its two corners (or where the two meet, if they do) nothing
  should stay. The distance to a cutter at one place is convex, so over a flat
  patch it is greatest at a corner of it; the least of that over the places,
  the patch's bow round the axis `r Δθ²/8` and the path's own chords added, is
  a bound for the patch, and patches are halved until none can keep more than
  an eighth of the path's tolerance above a place that is known. Above the stated deviation it is `wall_stock`:
  how much, and where (`src/wrap/left.rs`).

### 7.4 Floors

On centre, a pass round the cylinder leaves the floor at exactly the tip's
radius: every point of the floor passes under the cutter's centre line. A
pass along the axis leaves a flat, and passes an angle `Δθ` apart leave
cusps of

    r ( sec(Δθ/2) − 1 )                                           (7.4)

when the cutter is wide enough to reach the cusp (`R ≥ r tan(Δθ/2)`).
**Proven** (the flats are tangent planes to the cylinder of radius `r`);
W6: relative difference 2.9e-11. The angular stepover for a cusp `h` is
`Δθ = 2 acos(r/(r + h))`. A ball end leaves the scallop of 8.3 with the
floor as a convex surface of radius `r`.

### 7.5 Rotary roughing and finishing

The part is a closed mesh about the rotary axis. The planners work in
`(x, θ, r)`.

- **The radial drop.** `H(x, θ)`: the least tip radius at which the
  cutter, on centre and radial at angle `θ`, clears the part. It is the
  existing drop-cutter with the mesh seen from direction `θ`: the
  triangles near the tool's line are taken from a spatial index of the
  mesh, turned into the tool's frame, and the per-triangle contact of
  `src/surface.rs` applied. This "contact along an arbitrary axis" query
  is the one new surface primitive; 8.4 uses the same one.
- **Finishing along the axis** at fixed angles: each pass is a three-axis
  parallel pass in the setup turned to that angle, kept on the centre
  line: the certified chords of today, with (7.4) for the stepover.
- **Finishing round the part** (rings or one helix): samples
  `(x_i, θ_i, H)`, joined by P4 moves (7.1 makes a move between two
  samples exact as a path; whether it clears the part between them is the
  gouge proof of 8.4, not an assumption). `H` is not continuous in `θ`
  (a wall turning into the cutter's side raises it at once), so no
  interpolation bound is claimed; the proof decides each move and a move
  that fails is split at its middle sample.
- **Roughing** by radial levels: at level `r_k` the region to clear is
  `{ (x, θ) : H(x, θ) ≤ r_k − allowance }` less what the stock no longer
  holds, a planar region in the unwrapped plane at that radius, cleared by
  the existing pocket and adaptive planners through 7.2. Levels step down
  as Z levels do.

Feeds are section 4: the tip's speed over the work, as inverse time or
through the controller's own rule.

### 7.6 Tools, parts, refusals

Any cutter of revolution. Parts: any closed mesh; what a radial tool
cannot see (a surface hidden from every radial line) stays as stock, and
the material check reports it as remaining, which is the truth.

| Case | Reason |
|---|---|
| Cutter radius `R ≥ r` at the planning radius | (7.1) has no on-centre footprint: the cutter is wider than the cylinder there; geometrically impossible on centre |
| A tool axis not square to the rotary axis | not reachable with one rotary joint (2.3) |
| A target that cannot be proven at the error asked for within its budget of cells | 7.7: a fin or a sharp notch thinner than the error can hold apart; the message gives the place, or asks for a larger error |
| `walls="parallel"` where (7.3) exceeds the tolerance against a target that has radial walls | an on-centre cutter cannot make that wall; the message gives (7.3) and names `walls="radial"` |

### 7.7 The target and its error

What the stock is compared with (`wrap::target`) is a closed triangle mesh
of what the cutter leaves of the bar, with one number: `ε`, the error asked
for. The number is a bound, for every kind of wrapped work and every part of
the solid, floors included:

> **Proven, for each target made.** Every point farther than `ε` from the
> mesh is inside it if the work leaves it, and outside if the work takes it.
> (A piece the work cuts loose all round falls off; nothing is claimed of
> it.)

The mesh is made by dual contouring and then judged without regard to how it
was made (`src/wrap/envelope.rs`). Let `K` run over the cutters at every
place of their centres, and `t` be a tolerance. Two facts are shown of every
facet, whole:

1. it touches no *core* of a `K`: a solid inside `K` with every point of `K`
   within `t` of it; and it is at most `t` outside the bar;
2. with every corner of the mesh moved once by at most `t`, the moved facet
   lies wholly inside cutters or outside the bar.

*A taken point `x` farther than `t` from the mesh.* `x` is in a `K`, so a
point of its core is within `t`, reached without crossing the mesh. From
there the way out along the cutter's axis stays in the core, crosses no facet
by (1), and ends outside the bar by more than `t`, where there is no mesh. So
the mesh does not go round `x`.

*A left point `x` farther than `t` from the mesh.* Let every corner glide to
its moved place: no point of the mesh moves more than `t`, so none passes
`x`, and the moved mesh goes round `x` as often as the mesh does. The moved
mesh has no point in what is left, by (2); what is left hangs together with
the bar's middle; so along a path in it from `x` to the middle the number
stays the same. At the middle it is 1, found from the solid angles of the
facets (a whole number, so rounding cannot hide in it).

Neither fact is sampled. The distance to a convex cutter is convex: the three
corners of a facet inside one `K` put all of it there (2), and a plane with
the facet on one side and the core on the other keeps them apart (1), one
plane for a whole piece of a straight move, since in the cutter's own frame
the corners run straight lines. Where neither is found the facet is halved,
for the proof only; where the facet is wrong its cubes are divided and made
again, until all are proven or the budget of cells is spent.

A facet's corners, and any other places one cares to look at, may be exactly
right with the solid somewhere else between them: across two V grooves whose
bottoms are 0.02 rad apart at radius 19, a facet with its three corners and
its middle on the grooves' sides passes 0.1301 mm under the ridge between
(worked out in the tests). It fails (2): moved, it runs through the ridge.

`ε` also holds what the places themselves are off by. Along a piece of a move
that turns by `Δ` a point at radius `r` leaves its straight line in the
cutter's frame by at most `r Δ²/8`; the pieces are cut until that is `ε/32`,
which counts on both sides, so `t = ε (1 − 3/32)`. Lines the centres run are
chords within `ε/32` at the bar's skin, and (2) asks that much more depth.
The area a pocket's centres fill is not treated so: where two of its sides
all but meet, a small error of the drawing moves the area's tip by any
multiple of it. It is made twice, with the cutter's radius less and plus what
the construction states it is off by; the true area lies between, and (1) is
shown for the larger, (2) for the smaller.

The places come from the drawing for a pocket and for a trace on its lines,
and from the work's own plan where the work chooses them (leads, tabs, the
carve of a V, paths beside a line, the pass round radial walls). Such a plan
is first held to the drawing at places a quarter of a millimetre apart. That
is an audit of the plan, and no part of `ε`: the target is then exactly, to
`ε`, what that plan leaves.

---

## 8. 5-axis simultaneous (#6)

### 8.1 From cutter contact to cutter location

At a contact point `p` of the part let `n` be the unit normal pointing out
of the material, `f` the unit feed direction (tangent), `b = n × f`. The
tool axis from **lead** `α` and **tilt** `β`:

    a = sin α · f + cos α ( cos β · n + sin β · b )               (8.1)

`α > 0` leans the tool's top toward the feed, `β > 0` toward `b`; `|a| = 1`.
The inclination `κ` between the tool and the normal has
`cos κ = n · a = cos α cos β`.

The cutter is a solid of revolution with profile pieces in the `(r, h)`
half-plane, tip at the origin. Where the cutter touches the part its
outward normal is `−n`. Split `−n` along and across the tool:

    N_h = −(n · a)          e = −( n − (n · a) a ) / sin κ        (8.2)

`e` is the unit radial direction of the contact, `N_r = sin κ ≥ 0`.

> **Arc piece (Proven).** For a profile arc of radius `ρ` centred at
> `(r_c, h_c)`, used where the axial part of its normal is `N_h`, the tip
> is at
>
>     T = p + ρ n − h_c a − r_c e                                 (8.3)

Proof. The profile point with normal `(N_r, N_h)` is
`(r_c + ρ N_r, h_c + ρ N_h)`, so the surface point is
`T + (h_c + ρN_h) a + (r_c + ρN_r) e`, and `N_h a + N_r e = −n` by (8.2).
Setting it equal to `p` gives (8.3).

| Cutter | `ρ`, `(r_c, h_c)`, range of `N_h` | Tip |
|---|---|---|
| Ball, radius `R` | `R`, `(0, R)`, `[−1, 0]` | `p + R (n − a)` |
| Bull, radius `R`, corner `r` | `r`, `(R − r, r)`, `[−1, 0]` | `p + r (n − a) − (R − r) e` |
| Flat, radius `R` | `0`, `(R, 0)`, `[−1, 0]` | `p − R e` |
| Barrel flank, arc `ρ_b` centred `(r_c, h_c)` | the arc's own range | `p + ρ_b n − h_c a − r_c e` |
| Tapered ball: ball `R`, flank half-angle `γ` | ball: `R`, `(0, R)`, `[−1, −sin γ]` | `p + R (n − a)` on the ball |

Outside every arc's range the contact is on a straight piece: a cone's
flank (`N_h = −sin γ` exactly), which is a line contact and belongs to 8.6,
or a flat face (`κ = 0`), where the tip is `p` moved anywhere within the
face. At `κ = 0` a ball needs no `e` (`r_c = 0`); a flat or bull cutter
has none: the contact is the flat
face and the strategy places the cutter by the feed direction (the face's
leading edge on `p`).

`contact.py` C1 places all five cutters under random lead and tilt and
samples the cutter's surface: the contact point is on the cutter to
8.4e-14 mm, no sample is below the tangent plane, and the lowest sample is
at the contact.

### 8.2 Local gouge: the curvature condition

Measure heights along `n` over the tangent plane at `p`. To second order
the part is `½ xᵀ S x` and the cutter is `½ xᵀ C x`, with `S`, `C` their
second fundamental forms with respect to `n` (positive curvature: bending
toward `+n`; a dome has negative curvature, a bowl positive).

> **Condition (Proven to second order).** The cutter does not cut into
> the part near `p` if `C − S` is positive definite, and does if it has a
> negative eigenvalue.

The cutter's form at an arc contact has principal directions along the
meridian (`t_m = t_l × n`) and along the parallel of latitude
(`t_l = a × e`), with curvatures

    k_m = 1/ρ          k_l = N_r / (r_c + ρ N_r)                  (8.4)

(the meridian is the arc; the latitude circle has radius `r_c + ρN_r` and
its plane makes the angle whose cosine is `N_r` with the normal: Meusnier).
For a ball both are `1/R`; for a flat end `k_m` is infinite and
`k_l = sin κ / R`, the familiar effective radius `R / sin κ` of a tilted
flat cutter; for a bull `k_l = sin κ / ((R − r) + r sin κ)`.

This is the standard second-order condition of five-axis machining; no
paper was opened for it, it is derived here, and C2 tests it
against a brute-force patch of the cutter on 1086 random contacts with a
ball, a bull and a barrel on paraboloids of both signs: no disagreement
where the least eigenvalue is at least 5 % of the larger tool curvature.
Between, the contact is too nearly second-order tangent to decide from
curvature and the global check (8.4) decides.

### 8.3 Scallop height and stepover

Along a pass the cutter leaves the envelope of its positions. To second
order the gap between cutter and part is `½ xᵀ M x`, `M = C − S`; taking
the least over positions along the feed leaves, at distance `y` across it,

    gap(y) = ½ k_eff y²,       k_eff = det M / (fᵀ M f)           (8.5)

(**Proven** to second order: minimise `½ (x − ξ f)ᵀ M (x − ξ f)` over
`ξ`.) Two passes `L` apart leave a scallop of

    h ≈ k_eff L² / 8,          L = √(8 h / k_eff)                 (8.6)

For a ball on a plane `k_eff = 1/R`; on a part whose radius of curvature
across the feed is `ρ_s`, `1/R + 1/ρ_s` on a convex part and `1/R − 1/ρ_s`
in a concave one. The exact values for a ball are

    plane:    h = R − √(R² − L²/4)
    convex:   h = (ρ_s + R) cos(ψ/2) − √(R² − (ρ_s + R)² sin²(ψ/2)) − ρ_s
    concave:  h = ρ_s − (ρ_s − R) cos(ψ/2) − √(R² − (ρ_s − R)² sin²(ψ/2))

with `ψ = L/ρ_s` the angle between the passes (**Proven**: two circles of
radius `R` with centres `ρ_s ± R` from the part's centre). C4: exact
against a brute-force section to 4.0e-10 relative. C3: (8.5) for a bull
cutter under lead and tilt against the brute-force envelope of the cutter
seen along the feed, within 0.08 %.

(8.6) sets the stepover. It is a planning rule: what the finished surface
actually keeps is measured by the material check, which does not use it.

### 8.4 The global check

Local curvature says nothing about the cutter's heel, its flank, the
holder or the next wall. Every move is proven against the part by the
sweep of section 5, in the form the existing per-move proof has
(`src/material/sweep_proof.rs`): the cutting part, as the **outer** set of
5.3-5.5 shrunk by the gouge tolerance less the target's declared error,
must not meet the part's mesh. With `B` that budget and `ε` the piece's
error (5.3), the reference frustum is tested at its radius plus `ε − B`;
the proof's pieces are cut until `ε ≤ B/2`, so the test always has room.
Per piece and window this is "a frustum moved along a chord against
triangles": the triangles near the piece come
from a spatial index of the mesh, are turned into the window's frame, and
tested with the chord tests of `src/flat.rs`. The non-cutting part of the
assembly must clear the part and the possible stock with no shrinking.

A move that is not proven is reported as today (`unproven`, with its
reason); it is never dropped. Proven and unproven are per move of the law
the controller runs (3.1).

**Setting the cutter on a mesh** (`Placer::seat`, `src/multiaxis/field.rs`).
The tip of (8.3) comes from the smooth normal, the proof is against the
facets, and these lie off the smooth surface by up to the mesh's error `e`.
So a cutter that fits may have facets standing in it, and one that has
something standing in it may be cutting the part. What tells them apart is
how deep it is, square to the surface, and not how far it would have to be
raised along its axis:

> **The lift is no measure of the depth (Proven).** A plane whose normal is at
> the angle `φ` to the axis and that a ball enters by `d` is cleared by a lift
> of `d / cos φ`, without bound toward a wall along the axis. In a half-round
> groove a ball of the groove's own radius `R` meets walls all the way to 90
> degrees. A facet `d` inside the ball there is cleared only by
>
>     lift = √(2 R d − d²)                                        (8.6a)

Proof. The plane: the lift moves the ball off it by `lift · cos φ`. The
groove: the facet's point is `R − d` from the ball's centre, square to the
axis; raised by `l` the centre is `√((R − d)² + l²)` from it, which is `R` at
(8.6a). With `R = 3` and a facet 0.003 mm in, the lift is 0.134 mm: 45 times
the depth.

The *depth* `D` is the greatest distance from a point of the mesh inside the
cutter to the cutter's side (`ObliqueSurface::depth`; with stock to leave, the
cutter grown by it). Let `p` be `path_error_mm`.

1. *What is refused is a cut.* Every point of the mesh is within `e` of the
   part's surface and a distance changes no faster than its point moves, so the
   part itself is cut at least `D − e` deep. The facets explain `e`, and setting
   the contact on its pass a quarter of `p`: with `D > e + p/4` the cutter is in
   the part, on a level bottom and on a steep wall alike, and the refusal gives `D`.
2. *What is accepted is proven as before.* The cutter may stand with
   `D <= min(e + p/4, 0.9 p)`. That is less than `p`, which is all that the
   proof above lets into the mesh; and that proof is made of every such pose and of every
   move between them, unchanged. This rule accepts nothing by itself. Where the
   mesh is too coarse for `p`, so that `0.9 p < D <= e + p/4`, the place is refused
   for that reason.
3. *Nothing more is left standing.* Where a lift of at most `p + e` takes
   the cutter out of the mesh altogether it is raised by that. Where it would
   need more it is raised only until 2 holds, by `p + e` at most, and not at all
   where 2 holds already: a ball in its own groove stays on the bottom. (Between
   once and twice `p + e` the lift goes evenly from the one rule to the other, for a
   step in it would be a step in the pass.)

At a sharp corner of the cutter `D` is less than how far the corner itself is
under the surface, by up to `√2` at a right angle. Nothing is accepted on it: 2 is
decided on the cutter's core, as the proof is, which takes a corner by its whole depth.

What a mesh cannot give is the normal to better than its facets do, and a
normal off by `δ` moves the ball sideways by `R δ`, into the wall of a groove
that is its own size. A curve down such a groove has its normals given.

### 8.5 Tool-axis fields and their smoothing

A field gives each contact sample a wanted axis `a*`:

| Field | Input | `a*` |
|---|---|---|
| Relative to the surface | lead `α`, tilt `β` | (8.1) from `n` and `f` |
| Through a point | a point `P`, toward or away | the unit vector along `±(P − p)` |
| Through a curve | a curve `c(t)`, toward or away | as a point, at the curve's nearest point to `p` (or at the pass's own parameter) |
| Fixed | a direction | that direction (3+2 as a special case) |
| Collision-driven | a base field and the assembly | the base axis turned, in whichever direction needs least, by the least angle at which 8.4 holds: to within 0.1 degree of it wherever the way out is at least 2 degrees wide 2 degrees farther on (`Placer::avoid`, `src/multiaxis/field.rs`) |

Smoothing is done **in the joints**, because that is where the limits
are and where the singular direction shows:

1. Solve every sample (2.3) and choose branches (2.6): joint sequences
   `θ_J[i]` with nominal times `t[i]` from the tip path at the programmed
   feed.
2. For each joint, replace `θ[i]` by the minimiser of

       Σ_i (θ[i] − θ*[i])² + λ Σ_i ( (θ[i+1] − θ[i])/Δt_i − (θ[i] − θ[i−1])/Δt_{i−1} )²

   a banded linear system, solved exactly. `λ` is the least value from a
   fixed increasing list for which the rates and accelerations of 4.3
   hold. The axis may move from `a*` by at most the field's declared
   `max_deviation_rad`; at the largest `λ` that keeps it, any limit still
   exceeded is met by the feed (4.3), never by leaving the cone.
3. Recompute every sample's axis from the smoothed joints (2.3 forward)
   and its tip from the contact point by (8.3). For a ball the centre
   `p + R n` does not move and only the tip does; for every other cutter
   the tip and the contact geometry change with the axis.
4. Re-test 8.2 at every sample. Where it fails the sample's axis goes
   back toward `a*` by bisection until it holds.
5. Lower to the controller's law (3.4), then prove every move (8.4).

Nothing here needs its own proof: the motion that results is checked by
8.4 and by the decoded replay, whatever the smoothing did.

(The ticket says of this stage that "the tip path stays the existing
certified one". It does not, for any cutter: with a ball the centre path
stays and the tip is `centre − R a`; with a flat or bull cutter the
contact moves round the cutter as the axis turns. The existing certified
chords are the centre path of a three-axis ball pass and are reused as
that.)

### 8.6 Swarf milling

A wall is a ruled surface `S(u, λ) = C(u) + λ t(u)`, `C` the middle curve,
`t` the unit ruling, `|λ| ≤ l/2`, with normal `n(u, λ)` out of the
material. The cutter is a cylinder of radius `R` whose axis is the line
`M(u) + λ t_A(u)`.

> **The cut surface (Proven).** A cylinder is the envelope of the balls of
> radius `R` centred on its axis, so the swept volume is every point
> within `R` of the surface `Σ_A` the axis sweeps, and the cut surface is
> the offset of `Σ_A` by `R` on the part's side (where `R` is below the
> reach of `Σ_A`, so the offset has no self-intersection). The deviation
> of a point `X` of the designed wall is exactly
>
>     ε(X) = dist(X, Σ_A) − R                                     (8.7)
>
> negative when `X` is cut away (overcut by `−ε`), positive when material
> is left.

`swarf.py` S1: 81 points of the predicted cut surface on each of two
walls are at distance `R` from the nearest axis position to 1.2e-9 mm.

**Placement at the middle normal.** `M(u) = C(u) + R n(u, 0)`,
`t_A = t`. Each ruling is then a line parallel to its axis at distance
`R`, so it lies on the cylinder: `dist(X, Σ_A) ≤ R`, and
**the wall is never left with material; it is overcut wherever its normal
twists** (S2: largest material left 0 and 6e-15 mm).

How much: let `τ = n(u,0) · t'(u)` (the twist of the rulings per unit
`u`), `P(u, λ) = M(u) + λ t(u)`, `P⊥_u` the part of `P_u` across `t`.
Expanding `|X − P(u + δ, λ + μ)|²` about `X = P − R n0` to second order
and minimising over `μ`, then `δ`:

    overcut(u, λ) ≈ R λ² τ² / (2 G)                               (8.8)
    G = |P⊥_u|² + R n0·P_uu − 2 R τ (P_u·t) − R² τ²

(**Checked**: a second-order expansion; S2 has it within 0.00001 mm of the
exact 0.01077 mm and within 0.000002 mm of 0.00569 mm.) The textbook
`R (1 − cos φ)`, with `φ` the twist of the wall's normal along the ruling,
is (8.8) without the last three terms of `G`: S2 found it right to
0.000002 mm on a hyperbolic paraboloid and wrong by 0.00041 mm in 0.00569
(7 %) on a wall between two arcs. The engine uses neither as its answer;
(8.7) is evaluated.

**Balanced placement.** Moving the axis out by half the largest overcut
makes the deviation run from minus to plus that half (S3: 0.01077 to
0.00540 mm, and 0.00569 to 0.00285 mm). **Proven** to first order in the
shift (a shift `σ` along `n0` adds `σ cos` of a small angle to
`dist(X, Σ_A)`).

**Best placement.** Per station the axis has three freedoms that matter:
a shift along `n0`, a turn about `n0` and a turn about `t × n0` (a slide
along `t` does nothing, and a shift across the rulings is a change of
station). The delivered strategy starts from the balanced
placement and minimises the largest `|ε|` over the wall by Gauss-Newton on
those three per station with a smoothness term between stations, using
(8.7) on a grid of the wall. It stops when no step reduces it. Whatever it
finds is then **stated, not trusted**: the reported deviation is

    sup |ε|  ≤  max over the grid of |ε| + grid spacing             (8.9)

since `ε` is 1-Lipschitz in `X` (a distance), with `dist(X, Σ_A)` itself
taken as a certified minimum over `u` (the distance to a moving line is
Lipschitz in `u` with constant `sup |P_u|`). (8.9) is sound but falls only
with the spacing itself: 0.01 mm would take a grid of 0.01 mm. The engine
evaluates two bounds of the same supremum that fall with its square, from
the hulls of the corners of a cell of the wall and of the motion; they are
derived in `src/multiaxis/swarf/certify.rs`. The pass is refused when that
bound exceeds the operation's stated tolerance, and the message gives the
number: a smaller or tapered cutter, or two passes over half the height,
reduce it (8.8 falls as `λ²`).

**Conical cutters.** A cone of half-angle `γ` is the envelope of balls
centred on its axis whose radius is linear along it: at axial position
`μ`, `ρ(μ) = r(μ) cos γ` with `r` the cone's radius there. Placing a
generator on a ruling with the cone's outward normal `−n0`:

    k = cos γ · t + sin γ · n0                       (the axis direction)
    A0 = C + r_mid ( cos γ · n0 − sin γ · t )        (the axis point for λ = 0)
    c(u, μ) = A0(u) + μ k(u),    λ = μ / cos γ

(**Proven**: the point `A0 + μ k + r(μ) e_r`, `e_r = −cos γ n0 + sin γ t`,
is `C + (μ/cos γ) t`.) The cut surface is the envelope of the two-parameter
family of balls; its points are `c − ρ N` with

    N · k = sin γ,          N · c_u = 0                           (8.10)

(the envelope conditions of `|X − c(u, μ)| = ρ(μ)` in `μ` and `u`), and
the deviation of a wall point is
`ε(X) = min over (u, μ) of |X − c(u, μ)| − ρ(μ)`: again never positive at
this placement. S4: 49 predicted envelope points per wall on the envelope
to 1.3e-9 mm; the wall never left with material; overcut 0.01134 and
0.00414 mm on the two test walls with a 4° cutter. Balanced and best
placement are as for the cylinder with (8.7) replaced by this minimum.

The cutter's end is kept off the floor and its reach along the ruling is
checked by 8.4 like any move; the pass is P2 between stations and is
lowered by 3.4.

### 8.7 Multi-axis contouring

A curve on the part (an edge, a flow line) with an axis field of 8.5.
Samples along the curve are contact points; the tip is (8.3) with the
normal of the face being cut; chords are P2 and lowered by 3.4. Rest
machining is the same strategy run where the shared stock's possible
material is above the part by more than the allowance, read from the
stock as rest machining reads the height field today.

**Grooves.** A pointed cutter has no place in (8.3): at an inclination `κ`
below `90° - h`, `h` half its angle, the only point whose normals hold `-n` is the
point itself, and set on the surface it cuts nothing. Its curve is cut into the
surface instead (`src/multiaxis/groove.rs`): the tip's centre is

    T = p - D n,        D = d - t sin κ                           (8.11)

for the depth `d` and a flat of radius `t`, whose rim is the lowest point.

*The declared groove* is what it leaves in the tangent plane. Across the cut, seen
along the feed `f`, the cone is a wedge. Its flank toward the unit vector `s`
(`± n x f`) has the outward normal `u = sin θ s - cos θ n` with `u · a = -sin h`:

    cos(θ + φ) = sin h / ρ,     (ρ sin φ, ρ cos φ) = (a · s, a · n)
    edge = (t cos h + D cos θ) / sin θ                            (8.12)

(**Proven**: a cone's supporting planes have their outward normal at `90° + h`
from the axis, and the support of the flat's rim there is `t cos h`.) Upright it is
`t + d tan h`. `θ` within 0 to 90 degrees on both sides is the condition that the
tool lies on neither side of its groove and undercuts none.

Four things are proven of the groove cut, against the mesh:

1. *Nothing else is cut.* For each move take the box on the surface that is the
   declared groove and the stated error (less the mesh's own) wide on either side,
   and as long as the move and what the cone reaches before and behind it. Where the
   normal turns about the curve the two ends of a move have the groove on either side
   of the tip's line, and the box is as wide as both allow. The facets are parted along
   its planes. The whole cutter, not shrunk, stays more than the mesh's error off
   every piece outside (8.4's proof), so whatever it opens is inside. A wall that
   stands up in the box counts as outside from where it is higher than the surface
   may be there, and so does the far side of a thin part. Faces that go down from
   the surface's edge may be cut, where a groove runs out; of those that lean under
   the surface, such as lean by less than `h - κ`. From a point of such a face
   inside the cone the way up the face, at most `h` from the tool's axis, stays inside
   it, so the face is open up to the surface. One that leans farther is held to 4.
2. *The depth.* The tip's line is straight and the facets are flat: the height of
   the one over the other is linear between the edges it crosses, so its ends give
   the greatest error, held to `path_error_mm` and the mesh's error.
3. *The width.* The surface inside the declared groove less the stated error is cut
   into cells along the curve, and each cell has a place of the cut at which all its
   corners are inside the cutter by the mesh's error. The cutter is convex, so the cell is; so the
   surface there is gone. Where the tool leads, its cone is widest beside its point,
   and the place is taken from the move that has it there.
4. *No edge is left standing.* Through a face that leans under by more than `h - κ`
   the point comes out before the edge over it is cut. Say the face `F` rises along `w`,
   its steepest way, one up for each `w_s` across the cut and `w_f` along it.
   The groove may run out through `F` where, on the whole cut,

   - `w` stays between the flanks, `- cot θ_right <= w_s <= cot θ_left`, and
   - every cell of `F` within the declared section less the stated error has a place of
     the cut at which it is inside the cutter, as in 3.

   **Proven**: a point of `F` in the section, on the side `s` at the height `z` over the
   tip's centre, is within `edge(z) = (t cos h + z cos θ) / sin θ` of the cut's line, and
   `edge` grows by `cot θ` for each mm up; so the way up from it along `w` stays in the
   section, and by the second it is cut all the way to the surface. The opening
   in `F` is therefore the groove's own section and has no edge over it. Behind it nothing
   is gone but what lies straight under the opening in the surface: with `κ < h` the cone holds
   all that is straight above a point of it, so of what the sweep takes every column goes up
   through the groove. Under `F` there is air; a facet farther down, that has air between it
   and `F`, is another part of the work and counts as outside. A cut that ends short of the
   edge fails the second at the edge's own cells, one along the edge the first, one
   that crosses it askew the second at the corner the round of the cone does not reach.
   A face within 37 degrees of lying along the surface is no side but the far side of a
   thin part, and is not cut at all.

Where the surface has the curvature `1/R` across the cut the edge at `x` is off by
about `x² cot θ / 2R` (**Checked**): nearer on a round, farther in a hollow. That is
why the error is the caller's to state.

### 8.8 The strategies

| Strategy | Inputs | Algorithm | Proof obligation | Refused |
|---|---|---|---|---|
| Surface finishing with an axis field (parallel, scallop, flow, morph passes) | part mesh, cutter, pattern, field, scallop or stepover, feed | existing passes give contact points and normals; stepover by (8.6); axis by 8.5; tip by (8.3) | every move by 8.4; stock against the part by `compare_solid`; decoded replay | a contact whose axis no solution reaches (geometry); a move 8.4 cannot prove after the field's full deviation (would gouge) |
| Swarf | ruled wall (two guide curves, or a face tested as ruled within tolerance), cylinder or cone, tolerance | 8.6: placement, exact deviation (8.9), stations by 3.4 | (8.9) stated and within tolerance; every move by 8.4 with the wall's allowance set to the stated deviation; replay | stated deviation above tolerance (geometry: that cutter cannot make that wall); wall not ruled within tolerance |
| Multi-axis contour and rest | curve, face, cutter, field | 8.7 | as finishing | as finishing |
| Groove along a curve | curve, face, pointed cutter, field, depth, width error | 8.7 | the move through its own opening alone; depth and width (8.7) | an edge off by more than the width error; a lean that undercuts or lies down; an edge left standing over a side it comes out through; anything else in the way |
| Rotary (section 7) | as 7.5 | 7.1-7.5 | as finishing | 7.6 |

---

## 9. Mill-turn (#15) and bevel cutting (#19)

### 9.1 Mill-turn

A lathe with a C axis is section 2 with one work joint: `e` the spindle
axis (work Z), the live tool's direction `k0` declared per tool station:
**radial** (`k0 ⊥ e`, work on the diameter) or **axial** (`k0 ∥ e`, work
on the face). The linear joints are X (and Z, and Y where the machine has
it), with X a radius in the formulas whatever the word (`x_diameter`,
`python/camlib/postprocessor.py:482`). The words needed are the rotary and
feed words of 10.3; LinuxCNC's were read, so the mill-turn dialect of the
acceptance is a LinuxCNC lathe with C as a rotary axis, its mode-change
codes declared by the machine.

- **On the diameter, radial tool.** This is section 7 with the rotary axis
  along Z: wrapped operations, parallel or radial walls, cross holes as
  drilling along the tool in an indexed C position (section 6). A flat is
  a face milled in an indexed position, or with Y.
- **On the face, axial tool.** The tool cannot tilt (2.3: `k0 ∥ e`); C
  places the work under it. Without Y, a work point `(x_w, y_w)` of the
  face is reached at `X = √(x_w² + y_w²)`, `C = ∓atan2(y_w, x_w)` plus a
  constant (the sign from the joint's declared `u`): a straight line on the face is not linear in X and C. It is
  law P4 between samples with the bound (3.4), which here is
  `Δ_C² X / 8 + Δ_C |ΔX| / 4`; or the controller's polar mode, in which the
  program gives the line (10.4).
  The spindle axis is this configuration's singular place: a line through
  the centre asks C for a half turn at `X = 0`. It is handled as 2.5: the
  cutter's centre standing on the axis is turned in place (the cutter is
  a body of revolution about the same axis there, so the turn cuts
  nothing new), or, where X can cross zero, the line continues with X
  negative and C unchanged.
- **Stock.** Turning stock is one radius interval per Z bin
  (`src/turning/stock.rs`) and cannot hold a cross hole. At the first
  milling operation the setup's stock becomes tri-dexel: each ray's
  possible span is where it can meet the bins' outer bound less their
  certainly removed bore, its certain span where it must lie inside the
  certain material. The conversion is conservative, not exact (the ticket
  says "exact: a solid of revolution is a dexel set"; a dexel ray has a
  cell's width and the bins have their own bounds, so both carry over as
  bounds), and it is proven the same way as the view rule of 6.1. Milling
  then cuts it with 5.7.
- **Mode changes** are events with the dialect's words and the decoder's
  state: spindle to C-axis mode and back, live spindle on and off, polar
  or cylindrical mode on and off.

Turning **after** milling in the same setup needs the turning tool's cut
on tri-dexel stock: a ray against a solid of revolution, a closed form of
the same kind as 5.6. #15's acceptance (a cross hole and a flat on a
turned shaft) does not need it; 13, Q4 recommends building it with the
rest.

### 9.2 Bevel cutting

A torch or laser head with two rotary joints is a head-head machine of
section 2 (a rotator about the vertical and a tilt), the "tool axis" the
beam.

- **Geometry.** Along an edge with unit direction `f` in the sheet's
  plane, sheet normal `z` and `b = z × f` pointing into the scrap, a bevel
  of angle `φ` (from the vertical) has the beam along
  `a = cos φ · z ∓ sin φ · b`. The cut face is the plane through the edge
  containing `f` and `a`. On a sheet of thickness `s` the top and bottom
  contours of the part differ by `s tan φ` across the edge; which of them
  carries the drawn dimension (the knife edge, the land's corner) is
  declared per edge, and the other follows.
- **Kerf.** The beam removes a cylinder of the kerf's width `k` about its
  axis, through the sheet. The beam's axis is offset from the cut face by
  `k/2` **across the beam**, that is by `k/(2 cos φ)` measured in the
  sheet's plane. The cut's length through the sheet is `s / cos φ`, which
  is what the declared cutting data must be for. `k` may be declared by
  `φ`: a laser's kerf through `s / cos φ` of plate is not the upright one.
  Each pass then has its own `k`, a move that changes the tilt is proven
  with the widest it comes by (between two declared angles `k` goes evenly
  from the one to the other), and the stock asks for `k` by the beam's own
  angle, so a program read back cuts it by the same rule. Into an inside
  corner the offsets grow with `k`, to that of the line both faces meet in.
- **Y and K bevels** (with a land) are two or three passes on one edge: a
  vertical pass and one or two bevel passes, each placed by the rule
  above with its own top or bottom reference; the order is declared.
- **Corners.** Where two edges meet at exterior angle `θ_c`, the beam's
  direction must change from one bevel plane to the other. The head makes
  that change on a loop in the scrap: the path leaves along the first
  edge's line, turns the rotator and tilt while clear of the part, and
  enters along the second edge's line. The loop's moves are P2 or P4 moves
  like any other and are proven clear of the part by 8.4 with the beam's
  cylinder as the tool (through the sheet, on both sides of the tip), as
  leads are proven today (`src/thermal/leads.rs`).
- **Stock.** The sheet is a tri-dexel stock; the beam is a cylinder from
  above the sheet to below it along `a`, swept by 5.7 (a cylinder has no
  end face inside the sheet, so the sweep has no first-order term: 5.3).
  The simulated edge then has the bevel at top and bottom within the
  stock's bounds, which is #19's acceptance. This lifts G8 of 1.2.
- **Posting** is section 10 for a head-head machine: tool-centre-point
  mode where the controller has it, the pivot's positions from (2.4)
  otherwise.

What stays the controller's and the owner's: pierce height, arc voltage
or height control on a tilted torch, and the cutting data for the tilted
thickness. camlib posts what the dialect declares and has no defaults for
them (DECISIONS 4).

---

## 10. Posting and decoding

The decoder's job is unchanged: read the words, rebuild the motion with
its own code, compare with the plan. It has the forward map (2.3) and
never the inverse: the post solves for joints, the decoder only evaluates
them, so the two share no code path.

### 10.1 What the decoder keeps

Modal state added to today's (`python/camlib/postprocessor.py`,
`GCodeDecoder`; `src/gcode/decode.rs`):

| State | Values | Set by |
|---|---|---|
| each rotary joint's position | degrees, unwrapped | its word, read by the dialect's rule (10.3) |
| kinematic mode | `joints`, `tool_centre_point`, `plane` (6.4), `cylindrical`, `polar` | the dialect's words for each |
| orientation law in tool-centre-point mode | P2 or P3 | declared, or the controller's words (Siemens) |
| feed mode | per minute, inverse time, per revolution | `G93`/`G94`/`G95` |
| length compensation | off, along machine Z, along the tool (tool-centre-point), carried by the program | the dialect's words |
| clamp of each rotary joint | on, off | the declared M codes |

From these, every block gives a pose law of 3.1 in the part's frame:

| Mode | Linear words are | Law of the block |
|---|---|---|
| `joints` | `q` less the offsets | P4 (P1 when no rotary joint moves) |
| `tool_centre_point` | the tip in the work offset's frame, turning with the table | P2 or P3 |
| `plane` | the tip in the turned offset frame (6.4) | P1 |
| `cylindrical` | unwrapped coordinates | P4 by 7.1 |
| `polar` | the face's Cartesian coordinates | tip line on the face, C and X from it |

### 10.2 Tool length

- Table rotaries only: ordinary length compensation along machine Z is
  exact in every mode (2.4).
- A head rotary: compensation must follow the tool. The dialect declares
  one of: tool-centre-point mode (which includes it), a five-axis length
  function, or `length_in_program` (6.4). A program for a head-rotary
  machine that selects plain Z compensation while a head joint is off zero
  is refused by the decoder as well as by the post.

### 10.3 The controllers

What was read, where, and what the dialect must still declare from the
machine's own manual. "Linear" for a rotary word means: the word is the
target angle on an unbounded scale and the joint goes straight there, the
long way if that is what the numbers say.

**LinuxCNC 2.9** [LinuxCNC G-code; machining-center; INI; 5-axis]

- Rotary words A B C in degrees; "wrapped linear axes ... the angular
  position increases without limit". Reading: linear. With
  `[AXIS_L] WRAPPED_ROTARY = 1` instead: "the axis will move 0-359.999
  degrees. Positive Numbers will move the axis in a positive direction and
  negative numbers ... in the negative direction": the word is a target
  modulo 360 and its sign the direction. The dialect declares which
  (`rotary_word="linear"` or `"wrapped_signed"`).
- Modes: `joints` with identity kinematics; `tool_centre_point` when the
  machine runs a kinematics module with that mathematics (`xyzac-trt`,
  `xyzbc-trt`, `5axiskins`; 2.1 gives their axis vectors, K2 checks
  them). The M codes a configuration uses to switch between the two were
  not read (they belong to the configuration): **Assumed**, declared.
- No tilted-plane word in the G-code reference. No cylindrical or polar
  mode.
- Feed: 4.4. `G93` needs an F on every `G1`/`G2`/`G3` line.
- "Rotary axis words are not allowed in canned cycles."
- A `G0` is a coordinated move, as `docs/machine.md` already takes it,
  "rounded at direction changes"; the documentation's "each rotary axis makes less than one full
  turn" optimisation is commented out in the source as unconfirmed, so it
  is not relied on.

**Haas (NGC, 2020)** [Haas mill; Haas UMC]

- Rotary words linear: the manual's own example is `C960.` turning 960
  degrees, with unwinding only on an incremental `G28` under Setting 108.
- `G234` tool-centre-point: group 08; "invokes TCPC and cancels G43"; "An
  H-code must ... be placed on the same block as G234"; cancelled by
  `G49`, `G43`, `G44`, `M02`, `M30`, reset; ignored by `G28`, `G29`,
  `G53`, `M06`; needs an active work offset; "cannot be used at the same
  time as G254". Words: "programmed from the tool tip", in the work
  offset, turning with the table.
- `G254`/`G255`: 6.4.
- `G107` cylindrical mapping exists, with a radius `R` or diameter `Q`
  and one rotary axis: "translates all programmed motion occurring in a
  specified linear axis into the equivalent motion along the surface of a
  cylinder". The manual read does not say how arcs are run in it, so only
  lines are posted under it: **partly read**.
- Feed: 4.4. `G93` at most `F45000`.
- Brakes `M10`/`M11`, `M12`/`M13`. Rapids are axis-independent.

**Siemens SINUMERIK 840D sl / 828D (03/2013)** [Siemens PGA; Siemens PG]

- Rotary positions: modulo axes take `DC` ("directly on the shortest
  path ... a maximum range of 180°"), `ACP` (positive direction), `ACN`
  (negative), value 0-360; the post writes `ACP`/`ACN` so the direction is
  the plan's, never `DC`. "The positive direction of rotation ... is set
  in the machine data."
- `TRAORI` / `TRAFOOF`: tool-centre-point. Orientation as machine axis
  positions `A= B= C=`, or vectors `A3= B3= C3=`; law by `ORIAXES` (P3) or
  `ORIVECT`/`ORIPLANE` (P2), or by `ORIMKS`/`ORIWKS` where machine data
  `MD21104` says those govern. The dialect declares `MD21104`'s setting.
- **A machine setting that moves the path.** "the transformation can be
  parameterized in such a way that orientation movements close to the
  pole are put through the pole" (`$MC_TRAFO5_POLE_LIMIT`). With it set,
  the control itself changes the tool axis near the pole by up to that
  limit. The dialect declares the limit; the lowering spends it from the
  axis tolerance of every block that passes within it (a path through the
  pole itself is where the control would put it, and spends nothing), and a
  declaration of "unknown" refuses blocks near the pole.
- `TRACYL(d)` cylinder transformation, `TRANSMIT` face transformation,
  both ended by `TRAFOOF`.
- Feed: `G93` "Inverse-time feedrate"; `G94` with `FGROUP`/`FGREF` (4.4).
- `CYCLE800`: the tilted plane (6.4).

**Centroid CNC12 v4.20, mill** [Centroid mill]

- `G43.4`: "any feed move (G1) will be made such that the tip of the tool
  moves in a straight line"; "G43.3 Compensation applies in this mode".
  Only `G1`: rapids under it are not described, so the post writes
  traverses as `G1`, as the Centroid post already does for doglegging
  rapids (`docs/posts.md`, Traverse).
- `G93` modal until `G94`; `G93.1` replaces the posted inverse-time values
  with a set tip feed when smoothing is on: not posted (the feed must be
  what the program says).
- Rotary words: the manual read describes the display (wrap-around or
  rotations shown) but not a shortest-path rule. Reading: linear,
  **Assumed**.
- No plane function read.

**FANUC 30i-B**: `G43.4` with and without posture control, `G68.2` with
`G53.1`, `G93`/`G94` with rotary axes and the parameters each depends on are
read, with pages, in [multi-axis-controllers.md](multi-axis-controllers.md) 1,
and written by the [FANUC post](fanuc-rotary-post.md). `G43.5` (the axis by a
vector) says nothing `G43.4` does not, and is not written.

### 10.4 Cylindrical and polar modes

They are conveniences, never needed: 7.1 and 9.1 post the same motion as
P4 blocks. Where a dialect declares the mode with its semantics read
(Siemens `TRACYL`, `TRANSMIT`; Haas `G107` for lines), the post may write
the unwrapped or face coordinates, and the decoder maps them back with
the wrap of 7.1 at the declared diameter or the polar map of 9.1 and
compares with the plan like any block.

### 10.5 What cannot be posted

The cases, why, and what is done in each: refused, written as something else, or
written slower. They are in [Rotary control settings](rotary-control-settings.md#what-cannot-be-posted).

### 10.6 Rounding

A posted word is within half a unit of its value. For linear unit `u` and
rotary unit `u_r` (radians):

    joints mode:            tip moves ≤ (√3/2) u + Σ_J D_J u_r / 2
    tool-centre-point mode: tip moves ≤ (√3/2) u; a tool point ϱ from the
                            tip moves ≤ that + ϱ Σ_J u_r / 2

(**Proven**: (3.1) with the rounding as the joint change.) With 0.001° and
a work point 200 mm from a table axis, the rotary term alone is 0.0017 mm
in joints mode, more than the linear rounding of a 0.001 mm word. So the
dialect declares the rotary decimals, the decoder compares the decoded
pose with the plan as it does today, and a program whose rounding exceeds
the machine's tolerance is refused naming the joint and the radius, not
passed.

---

## 11. Verification

Each claim the engine will make, the check that does not trust the code
making it, and a test whose answer is known.

| # | Claim | Independent check | Analytic case |
|---|---|---|---|
| V-1 | The joints posted put the tip and axis where planned | the decoder's forward map (2.3), written separately from the post's inverse; LinuxCNC's own formulas as a third opinion in tests | `kinematics.py` K1-K2; a trunnion at A = 30°, C = 45° with hand-computed centre offsets |
| V-2 | Every reachable pose is solved, every unreachable one refused | existence condition against a search of both angles | K3; a 45° nutating head at 0°, 45°, 90° and 91° off its first axis |
| V-3 | A block's real path is within tolerance of the plan | the decoder recomputes (3.4)-(3.6) from the decoded joints with its own code and compares ends at equal `s` | one table joint turning 90° with the work point 100 mm out: sagitta `100 (1 − cos 45°)` = 29.289 mm against the bound `(π/2)² · 100 / 8` = 30.843 mm; `interpolation.py` I1-I3 |
| V-4 | Stock after a move bounds the truth | receivers re-check every ray change (existing); volume bounds against closed forms | a flat cutter fed along its own oblique axis: `π R² L`; a ball whose centre is fixed while its axis swings: the ball's volume plus the shank's sweep; an on-centre flat cutter turned once round a bar: `π (ρ² − r²) · 2R`; `sweep.py` V1-V4 |
| V-5 | No move cuts the part deeper than the tolerance | the per-move proof (8.4) on the decoded motion; `compare_solid` on the final stock, which uses no toolpath code | a ball finishing a sphere with lead 15°: stock within tolerance of the sphere and scallops by 8.3's exact form; a ball in a cone with the axis through the apex |
| V-6 | The stated swarf deviation is the cut's | (8.7) with a certified minimum, and separately the stock against the wall by `compare_solid` | a hyperbolic paraboloid: `swarf.py` S1-S4; a plane wall and a cylinder wall (deviation zero) |
| V-7 | A wrapped cut is where the plane said | the decoder's wrap (7.1) and the stock against the wrapped target | a straight groove along and round a bar: floor radius, width, (7.3) and (7.4) to the stock's bounds; `wrap.py` W1-W8 |
| V-8 | An index or reposition move touches nothing | Lemma 3 in the machine check on the decoded program; 5.7 against the stock | a box on a table turning beside a fixed post: first contact at the angle where the box's corner circle meets the post, clear below it and refused above |
| V-9 | The feed words give the planned times, and no joint exceeds its limit | the decoder's time from the F word by the controller's rule (4.4), against the plan; rates from decoded joints | a pure table rotation of 90° at inverse time `F2`: 30 s, 3°/s; a tool-centre-point block with the tip 100 mm from the axis |
| V-10 | The setup's view bounds the stock | the view rule (6.1) against the rays directly, in tests | a sphere of stock seen from random directions: every column's upper bound at or above the sphere's height there |
| V-11 | Stock carries across setups | one stock; the final `compare_solid` in the part's frame | a cube pocketed on four faces: volume bounds enclose the block less four pockets less their overlaps |
| V-12 | A bevelled edge is at its angle | the stock's rays at the top and bottom faces against the edge planes | a 30° V bevel on a rectangle: top and bottom contours `s tan 30°` apart |
| V-13 | A cross hole and a flat are in a turned shaft | `compare_solid` against the shaft's solid | a cross hole of the shaft's own radius: removed volume `16 r³ / 3` |

Who checks whom: the post solves the inverse and the decoder evaluates
the forward map; the planner places the cutter by (8.3) and the proof of
8.4 tests the swept cutter against the mesh without it; the sweep changes
rays and the receiver re-checks each change; the strategies choose
stepovers and placements by 8.3 and 8.6 and `compare_solid` measures the
stock against the part with no toolpath in hand.

---

## 12. What we deliver, in order

Everything in #2, #3, #4, #5, #6, #15 and #19 is built. Sizes are
relative (S, M, L, XL); risk is the chance the package needs rework after
review. No dates. Every package carries its tests, its `docs/` changes
and, for toolpaths, its benchmark workload (AGENTS.md).

### 12.1 Work packages

| # | Package | Needs | Files | Acceptance | Size | Risk | Ticket |
|---|---|---|---|---|---|---|---|
| 1 | **Kinematics core.** `Kinematics` declaration (joints `(u, p, side, word, travel, wraps, rate, accel)`, `k0`, `g0`, `prefer`), forward (2.3), inverse with all branches (2.3-2.4), existence, singular flag, Newton finish, the block bounds (3.1)-(3.6), (4.1) | none | new `src/kinematics.rs`; `src/lib.rs`; Python `camlib/kinematics.py`, `__init__.py` | Rust port of K1-K4 and I1-I2 (same machines, LinuxCNC formulas included); refusals for parallel joints and premise K-a | M | low | #2 |
| 2 | **Pose laws on motions.** `AxisLaw` and `Curve::Joints` (3.1); validation; serialisation that leaves a fixed +Z motion's bytes as they are; stream frames and playback carry the law | 1 | `src/motion.rs`, `src/stream.rs`, `src/supplied.rs`, `python/camlib/motion.py`, `playback.py`, `simulation.py` | existing runs and posts byte-identical (the benchmark's toolpath data and `test_rust_post.py`); round-trip of each law through a stream and a saved run | M | medium: every consumer of `Motion` is touched | #2 |
| 3 | **Rotary words, joints mode, decoder.** Dialect rotary words and their reading (10.3), clamps, rotary travel and rate limits on `Machine`, explicit rotary positions for a fixed-axis program (6.4), decoder with (2.3); lifts R1, R4-R7 for table machines | 1, 2 | `python/camlib/postprocessor.py`, `src/gcode/*`, `src/post_intent.rs`, `src/travel.rs`, `src/verification.rs`, `examples/linuxcnc_post.py`, `examples/haas_post.py` | #2's: a table-table and a head-table machine declared in Python; a fixed-axis program posts the right rotary positions; the decoder reproduces the tip path within tolerance; three-axis posts byte-identical | L | medium | closes #2 |
| 4 | **Rotating bodies in the machine model.** Joint mounts, Lemma 3, rotary travel; lifts R2, R3, G9 | 1 | `src/machine.rs`, `src/machine/geometry.rs`, `src/machine/session.rs`, `python/camlib/machine.py`, `docs/machine.md` | V-8's analytic case; an index move into a declared fixture refused, the same move clear of it passed; existing machine tests unchanged | L | medium: the subdivision budget on real machine models | #3 |
| 5 | **Job stock and setup views.** One tri-dexel stock per job in the part's frame; each setup swept as P1 with a signed stock axis (the existing kernel); the view rule (6.1); lifts R8, R9 | 2 | `src/stream.rs`, `src/regeneration.rs`, `src/dexel.rs`, `src/dexel/sweep.rs`, `python/camlib/jobs.py`, `dexel_state.py` | V-10; a two-setup job (top, then turned 90°) whose second setup's rest roughing sees the first's cuts; single-setup tri-dexel runs unchanged | L | medium | #3 |
| 6 | **Index moves and 3+1.** `Setup.index_position`, the planned retract / rotary / approach, clamp events, solution choice (6.3), LinuxCNC and Haas posts | 3, 4, 5 | `src/regeneration.rs`, `python/camlib/jobs.py`, `postprocessor.py`, examples, `docs/operations.md` | #3's three points: a square part pocketed on four faces in one job with the stock carried; LinuxCNC and Haas output decoded to the planned tips with rotary words and clamps; a hitting index move refused | M | low | closes #3 |
| 7 | **Sweep primitives and oblique fixed axis.** 5.6 (frustum, capsule), 5.2-5.4 for P1 with any axis; `preview_sweep_pose`; clearance of the non-cutting part; lifts G3 | 5 | `src/dexel/sweep.rs`, new `src/dexel/pose.rs`, `tests/dexel.rs`, `bench/` | Rust port of V1; V-4's oblique plunge (`π R² L` inside the bounds); for each signed axis the new kernel's bounds contain the existing kernel's result; benchmark against the signed-axis kernel on the same moves | L | high: speed and the robustness of the conic's candidates | #5 |
| 8 | **3+2.** Compound-angle setups on the shared stock; `Haas G254` (6.4) and explicit positions; `length_in_program` for head machines; the per-move gouge proof in the setup's frame (unchanged) | 6, 7 | `postprocessor.py`, `src/gcode/*`, `examples/`, `python/camlib/jobs.py` | #5's three points: holes normal to two compound-angle faces in one job, decoded for LinuxCNC and Haas to the planned positions and axes; an unreachable plane refused before motion; stock reflects earlier setups | M | medium | closes #5 |
| 9 | **Sweep of a turning axis.** Windows, ball capsules and chains (5.3-5.5) for P2-P4; per-window piece counts; `SweepOptions.axis_error_mm` | 7 | `src/dexel/pose.rs`, `src/dexel/sweep.rs`, `src/stock.rs` (`SweepOptions`) | Rust port of V2-V4; V-4's swinging ball and rotary ring; benchmark | XL | high: speed | #4, #6 |
| 10 | **Contact along any axis, and the gouge proof on pose laws.** Spatial index of the mesh, per-triangle contact in the tool's frame (7.5), the proof of 8.4 | 9 | new `src/surface/oblique.rs`, `src/material/sweep_proof.rs`, `src/flat.rs` | V-5's cases; for +Z the new query equals the existing drop-cutter on the benchmark's surfaces; a deliberately gouging move reported with its place | L | high: speed on fine meshes | #4, #6 |
| 11 | **Lowering, tool-centre-point posting, feeds.** 3.4, 3.5 with the `Reposition` move, P2/P3 posting for LinuxCNC kinematics modules, Haas `G234`, Siemens `TRAORI`, Centroid `G43.4`; `G93`; joint limits in the scheduler (4.3); rounding rule (10.6) | 3, 9 | `src/post_lowering.rs`, `src/dynamics.rs`, `src/post_intent.rs`, `postprocessor.py`, `src/gcode/*`, examples | Rust port of I3-I4; V-3 and V-9; decoded tip and axis within tolerance for LinuxCNC and one of the others | L | medium | #4, #6 |
| 12 | **Wrapped operations.** `Wrap` of pocket, contour and trace with the effective radius (7.2), parallel walls with their target (7.3), floors (7.4); `G107`/`TRACYL` for lines | 9, 11 | new `src/wrap.rs`, `src/pocket.rs` (`Operation`), `operation.rs`, `python/camlib/operations.py`, `docs/operations.md`, `bench/workloads.py` | #4's first point as reworded in 12.3: wrapped text engraved at constant depth, the material check against the parallel-wall target passing; W-forms in Rust | M | medium | #4 |
| 13 | **Rotary roughing and finishing.** 7.5; radial walls by swarf arrive with package 16 | 10, 12 | new `src/rotary.rs`, `operation.rs`, Python, docs, bench | #4's second and third points: a cam finished within its stated tolerance of the analytic profile; decoded rotary moves on the planned tips and block times | L | medium | closes #4 |
| 14 | **Barrel and tapered-ball cutters.** Two `CutterShape`s with their profiles, sweeps and contact | 7 | `src/tool.rs`, `src/tool/rotational.rs`, `python/camlib/tools.py`, `docs/operations.md` | C1 in Rust for both; sweep bounds enclose analytic volumes | S | low | #6 |
| 15 | **Axis fields and five-axis finishing.** (8.1)-(8.6), the fields and smoothing of 8.5 on parallel, scallop, flow and morph passes | 10, 11, 14 | new `src/multiaxis/` (`contact.rs`, `field.rs`, `smooth.rs`), `src/finishing.rs`, Python, docs, bench | #6's second and third points: a dome finished with a tilting axis inside its limits and no gouge by the material check; decoded tip and axis within tolerance on one tool-centre-point controller; Rust ports of C1-C4 | XL | high: the interplay of smoothing, limits and the proof | #6 |
| 16 | **Swarf.** 8.6 for cylinders and cones, exact deviation, balanced and best placement; radial wrapped walls (7.3) | 15 | new `src/multiaxis/swarf.rs`, Python, docs, bench | #6's first point: a swarf pass on a ruled wall within tolerance with the stated deviation reported; S1-S4 in Rust; a twisted wall beyond tolerance refused with its number | L | medium | #6 |
| 17 | **Multi-axis contour and rest.** 8.7 | 15 | `src/multiaxis/contour.rs`, Python, docs | an edge followed with a tilted ball; rest passes only where the shared stock holds material | M | low | closes #6 |
| 18 | **Mill-turn.** Lathe kinematics with C (and Y), the turned stock as tri-dexel (9.1), cross holes and flats in indexed C, wrapped and face milling, mode events; one dialect | 8, 12 | `src/turning/stock.rs`, `src/regeneration.rs`, `src/stream.rs`, `python/camlib/turning.py`, `postprocessor.py`, examples, docs | #15's: a turned shaft with a cross hole and a flat in one job, both in the stock (V-13); decoded for one mill-turn dialect | L | medium | closes #15 |
| 19 | **Bevel cutting.** Beam on tri-dexel stock (lifts G8), bevel edges with top/bottom references and kerf (9.2), corner loops proven clear, head-head posting | 9, 10, 11 | `src/thermal.rs`, new `src/thermal/bevel.rs`, `src/dexel/sweep.rs`, Python, docs, bench | #19's: a 30° V-bevelled rectangle whose simulated edge is the bevel at top and bottom within tolerance (V-12), corners proven clear, decoded to the planned torch positions and tilts | L | medium | closes #19 |

Order: 1, 2, 3 (closes #2); 4, 5, 6 (closes #3); 7, 8 (closes #5); 9, 10,
11, 12, 13 (closes #4); 14, 15, 16, 17 (closes #6); 18 (closes #15); 19
(closes #19). Packages 4 and 5 can run beside 3; 14 beside 9-11; 18 and 19
beside 15-17.

### 12.2 The hard items, their obstacle and how it is overcome

| Item | Obstacle | How |
|---|---|---|
| Sweeping a cutter that turns | no closed form for the envelope of a turning solid of revolution; sampling proves nothing | Lemmas 1-2: every piece is a frustum or ball moved along a chord, with the error added on the side that keeps the bound; windows keep the error second order except at real end faces; balls have no first-order term |
| Cost of that sweep | pieces times windows times rays | a window's sweep meets only the rays at its height; the end windows, which need the fine pieces, are thin; the axis-aligned kernel stays as the fast path; measured on the benchmark before any claim |
| Passing the singular direction | the outer joint's rate is unbounded and a cut path cannot make a half turn smaller | rate and error are separated (2.5): error by (3.6), which does not grow near the pole; rate by the feed; the half turn at the pole itself is a move in place, which changes no geometry |
| Carrying stock between tilted setups | a height field cannot be turned without loss | one stock in the part's frame, never transferred; each setup reads a view with a proven bound |
| Gouge proof with a turning tool | the existing proof is for +Z | the same proof per window in the window's frame: triangles are turned, the chord tests are reused |
| Wrapped pockets cutting into walls | the on-centre footprint is an oval | plan in a plane scaled to the effective radius (7.2): the planners are unchanged and the result is on the safe side by a proven amount |
| Radial walls on a 4th axis | an on-centre cutter cannot make them | they are swarf cuts with the machine off centre (7.3), which one rotary joint reaches |
| Swarf on a twisted wall | the cylinder cannot lie on a twisted wall | the cut is the offset of the axis surface exactly (8.7); the deviation is computed and stated, placement is optimised against that exact number, and the pass is refused only when the number exceeds the tolerance |
| Controllers whose multi-axis behaviour was not read | a wrong word crashes a machine | nothing unread is posted; every ticket's acceptance is met with controllers that were read (LinuxCNC, Haas, Siemens, Centroid) |

### 12.3 Tickets whose acceptance is wrong or impossible as written

Only these. Each with the reason and the exact replacement.

**#2, second point.** "singular poses are refused with a clear message."
Wrong: on a trunnion the pose with the tilt at zero is singular (2.3), and
it is the pose of all ordinary three-axis work. Replace with:

> Inverse kinematics round-trips against forward kinematics for random
> poses. At a singular pose the free rotary joint keeps the angle it has
> and the solution says so; a pose no joint angles reach is refused with a
> message naming the tool axis and the limiting joint.

**#4, third point.** "inverse-time feeds give the planned tip feed."
Impossible exactly where the controller interpolates joints: the tip's
speed varies inside a block (3.5). Replace with:

> Posted rotary moves decode back to the planned tip path; each block's
> inverse-time feed gives the planned time of the block, and the tip's
> speed inside the block is within `4E/l` of the planned feed (`E` the
> block's path deviation bound, `l` its length).

**#4, first point.** "the material check against the wrapped target
passes." Impossible if "wrapped target" means radial walls: an on-centre
cutter leaves walls parallel to the tool (7.3; 0.4561 mm at 3 mm depth
with a 6 mm cutter on a 40 mm bar). Replace with:

> Text wrapped onto a cylinder engraves at constant depth within
> tolerance; the material check passes against the wrapped target with
> walls parallel to the tool (what an on-centre cutter makes), or with
> radial walls when the operation is run with `walls="radial"`.

Two statements in the tickets' *approach* sections are wrong and do not
affect acceptance: #6 "The tip path stays the existing certified one"
(8.5), and #15 "exact: a solid of revolution is a dexel set" (9.1). #4's
"plan in the unwrapped plane ... the new part is the mapping" needs 7.2.
#3 and #5 name "the controller's own frame rotation" and `G68.2`,
`CYCLE800`: read and posted (6.4).

### 12.4 In, refused, out

**In**: everything in 12.1.

**Refused with a message** (each reason is one of: geometrically
impossible; would hit the machine or gouge the part; the controller's
manual rules it out): the tables of 6.5, 7.6, 8.8 and 10.5, and any move
the machine check, the stock contact check or the gouge proof cannot
prove, which is today's rule.

**Out**, and why:

- Machines outside premise K-a or with more than two rotary joints: no
  ticket asks for them (13, Q3).
- A jerk limit: the engine has no jerk model for any axis (4.1).

---

## 13. Open questions

| # | Question | Recommendation |
|---|---|---|
| Q1 | FANUC's five-axis and rotary functions. | Answered: read in the 30i-B manuals ([multi-axis-controllers.md](multi-axis-controllers.md), 1) and posted. |
| Q2 | Haas `G234` and Centroid `G43.4` say the tip moves in a line; neither says how the tool axis moves between block ends. | Declare P3 for both. It is the law with the larger deviation, so the plan stays inside the proven bound either way; confirm on a machine under #20. |
| Q3 | Machines with a linear slide carried by a rotary joint (premise K-a), or with three rotary joints. | Not in any ticket. The formulation extends (the carried slide's direction becomes `Rot · d` in (2.1), still solved for `q` after the angles), so add it when a machine is declared that needs it; refuse such a declaration by name until then. |
| Q4 | Turning after milling in one mill-turn setup. | Built: turning cuts the milled stock (9.1). |
| Q5 | Siemens `$MC_TRAFO5_POLE_LIMIT` lets the control change the tool axis near the pole. | Make it a required dialect field for `TRAORI`; 10.3 states how it is used. |
| Q6 | How LinuxCNC configurations switch between identity and tool-centre-point kinematics was not read (it is per configuration). | A declared dialect command pair; refuse tool-centre-point posting when it is not declared. |
| Q7 | How the tolerance is shared. | Checks run on the lowered motion (3.1), so the lowering tolerance is not part of the gouge budget; it only decides the plan's fidelity. Keep three separate declared values: `Machine.tolerance_mm` (decode and lowering), `SweepOptions.axis_error_mm` (stock bounds), `Options.gouge_tolerance_mm` (the proof). |
| Q8 | Rotary word decimals. | A required dialect field; 10.6 makes the post refuse a program whose rounding exceeds the tolerance, so a coarse rotary word is found before export. |
| Q9 | The speed of the general sweep and proof. | Built, and measured by the benchmark workloads of each package (`bench/`), which every change is judged on (AGENTS.md rule 7). |
| Q10 | Bevel heads' controllers. | Answered for EDGE Connect ([multi-axis-controllers.md](multi-axis-controllers.md), 6) and LinuxCNC, and for a laser head on a SINUMERIK 840D sl ([posts.md](posts.md), "Bevel heads"); all are posted. Another control needs its own manual. |
| Q11 | ISO 841 was not opened. | The engine cites NIST's statement of the same convention and declares every axis vector explicitly, so nothing depends on the standard's text. Buy it only if a customer contract names it. |

---

## 14. What was run

Each script ran alone in `python:3.12-slim` with numpy, scipy and sympy
installed, 2 CPUs and 2 GB:

    docker run --rm --memory 2g --cpus 2 -v <worktree>:/repo -w /repo \
      python:3.12-slim sh -c "pip install -q numpy sympy scipy && \
      python docs/multi-axis-checks/<script>.py"

Every check printed PASS; every script ended `ALL PASS`. The numbers
below are the scripts' own output.

**`kinematics.py`** (section 2)

- K1, round trips on 4000 random poses each: worst pose error from
  2.5e-13 to 1.1e-12 (mm or unit vector) over table-table A/C and B/C,
  head-table B/C and A/B, head-head C/B, head-head with a 45° nutating
  joint, table-table with a 45° nutating joint, table-table with skew
  axes, single A table, single B head; two solutions for every pose with
  two joints, one with one; worst joint mismatch 1.1e-9. A C table under a
  vertical tool: singular for every pose, as it must be.
- K2, against LinuxCNC's source: xyzac-trt forward 2.4e-13 mm, inverse
  2.3e-13 mm, axis 0; xyzbc-trt forward 2.5e-13 mm; 5axiskins forward
  3.6e-13 mm, axis 1.6e-16.
- K3, existence against brute force: 0 disagreements on all seven
  two-joint machines tested.
- K4, at 1e-3 to 1e-9 rad from the singular direction: reported singular
  at it on every machine; worst pose error near it 2.3e-9 to 2.6e-8.

**`interpolation.py`** (sections 3, 4)

- I1, joints linear, largest true/bound over 120 blocks a machine: tip
  0.934 to 0.999, axis 0.000 to 0.487, tip speed 0.931 to 0.997.
- I2, tool-centre-point mode: axis 0.000 to 0.454; linear joint speed
  0.966 to 0.992.
- I3, subdivision near the singular direction, tolerances 0.002 mm and
  0.02°: joints mode 11111 blocks over 24 paths, largest true/tolerance
  0.445 (tip), 0.051 (axis); tool-centre-point mode 2436 blocks, 0.370
  (axis); none refused. Through the pole: 16 blocks and 0.000 with the
  tilt free to change sign; refused with a one-sided tilt, the outer joint
  180.000° away.
- I4, blocks to pass the pole at 0.02°: 78, 108, 108, 106 for misses of
  0.1, 0.01, 0.001, 0.0001 rad (swings 143.1°, 176.2°, 179.6°, 180.0°);
  the uniform estimate for a half turn is 59.4.

**`sweep.py`** (section 5)

- V1, 171 cases: no brute-force point outside the closed-form interval;
  interval ends violate the frustum's inequalities by at most 9.0e-10.
  The closed form reached up to 0.581 mm beyond the brute-force grid in
  one thin sliver the grid could not resolve; its end was confirmed a
  true point of the sweep by direct evaluation.
- V2, window lemma: largest coordinate/allowed 0.9991 (inner), 0.9992
  (outer).
- V3, flat cutter (radius 5, length 20) turning 28.8° over 30 mm, 240
  lines: 0 failures of either kind for whole-tool pieces, windows, and
  windows with a ball chain. Mean length between outer and inner along a
  line: 0.3816 mm with 96 whole-tool pieces (error 0.0540 mm); 0.1159 mm
  with 16 windows of 12 pieces and 48 at the ends (side error 0.0203 mm,
  end-face error 0.0265 mm); 0.1020 mm with balls every 0.5 mm inside.
- V4, ball end (radius 4), 6 pieces: 0 failures; centre's chord error at
  most 0.00351 mm; mean outer-inner length on the ball 0.02091 mm.

**`wrap.py`** (section 7)

- W1 5.1e-14 mm; W2 largest ratio 1.000000; W3 0 and 0 violations,
  over-reach 0.01137 mm for R 3 at r 20; W4 worst difference 8.9e-06 mm
  (grid), examples 0.4561 mm and 0.001000 mm; W5 2.1e-14 mm, end span
  1.5407 mm; W6 2.9e-11; W7 0 gouging points, excess/bound 1.000000,
  0.00439 mm for R 3 at r 20; W8 1.0000 (the map as it is in 7.1).

**`contact.py`** (section 8.1-8.3)

- C1, 60 poses a cutter (48 for the barrel): contact point on the cutter
  to at most 8.4e-14 mm; deepest sample below the tangent plane at most
  6.5e-16 mm; lowest sample within 0.011 mm of the contact.
- C2: 378, 380, 328 contacts decided for ball, bull, barrel; 0
  disagreements.
- C3: 40 poses, worst relative difference 0.0008.
- C4: 4.0e-10 relative; plane R 2.51 step 0.755: exact 0.028501 against
  0.028339 by (8.6); convex R 5.69, ρ 49.9, step 3.626: 0.333557 against
  0.321670; concave R 6.33, ρ 58.9, step 1.554: 0.042673 against 0.042561.

**`swarf.py`** (section 8.6)

- S1: 1.2e-9 and 3.2e-11 mm. S2 (cylinder R 6): material left 0 and
  6.2e-15 mm; deepest overcut 0.01077 and 0.00569 mm; (8.8) off by
  0.000010 and 0.000002 mm; `R (1 − cos twist)` with the wall's twist off
  by 0.000002 and 0.000409 mm. S3: largest deviation 0.00540 against
  0.01077 mm, and 0.00285 against 0.00569 mm. S4 (cone, 4°): envelope to
  1.3e-9 and 3.4e-11 mm; material left never positive; overcut 0.01134
  and 0.00414 mm.

What the scripts do not cover: the view rule (6.1), Lemma 3 and the
rounding bound (10.6) are proven in the text and have no script; the
strategies of 7.5, 8.5 and 8.7 are algorithms whose results are verified
by the checks of section 11, not bounds.

---

## 15. Sources

Opened and read; quotations in the text are from these editions.

- **[NIST]** T. R. Kramer, F. M. Proctor, E. Messina, *The NIST RS274NGC
  Interpreter - Version 3*, NISTIR 6556, 17 August 2000, sections 2.1.2.2
  (rotational axes), 2.1.2.3 (controlled point).
  https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=823374
- **[LinuxCNC G-code]** LinuxCNC 2.9 documentation, `docs/src/gcode/g-code.adoc`,
  sections G0, G93-G95, canned cycles.
  https://github.com/LinuxCNC/linuxcnc/blob/2.9/docs/src/gcode/g-code.adoc
- **[LinuxCNC machining-center]** the same, `docs/src/gcode/machining-center.adoc`,
  "Rotational Axes", "Coordinated Linear Motion", "Feed Rate".
  https://github.com/LinuxCNC/linuxcnc/blob/2.9/docs/src/gcode/machining-center.adoc
- **[LinuxCNC INI]** the same, `docs/src/config/ini-config.adoc`, `[TRAJ]`,
  `[AXIS_<letter>]` (`WRAPPED_ROTARY`), `[JOINT_<num>]`.
  https://github.com/LinuxCNC/linuxcnc/blob/2.9/docs/src/config/ini-config.adoc
- **[LinuxCNC 5-axis]** the same, `docs/src/motion/5-axis-kinematics.adoc`,
  and the source `src/emc/kinematics/trtfuncs.c` (lines 151-353) and
  `src/emc/kinematics/5axiskins.c` (lines 14-17, 73-154), branch 2.9.
  https://github.com/LinuxCNC/linuxcnc/tree/2.9/src/emc/kinematics
- **[Haas mill]** Haas Automation, *Mill Operator's Manual, Next
  Generation Control*, 2020, printed pages 244-245 (five-axis notes,
  brakes), 366 (G93), 371 (G107), 448 (Setting 34).
  https://haascnc.com/content/dam/haascnc/en/service/manual/operator/english---mill-ngc---operator%27s-manual---2020.pdf
- **[Haas UMC]** Haas Automation, *UMC Series Operator's Manual
  Supplement, Next Generation Control*, 2020, chapters 4 (G234, pages
  17-20), 5 (G254, pages 21-24), 7 (rotary unwind, page 33).
  https://haascnc.com/content/dam/haascnc/en/service/manual/supplement/english---umc-operator's-manual-supplement---2020.pdf
- **[Siemens PGA]** Siemens, *SINUMERIK 840D sl / 828D Job Planning,
  Programming Manual*, 03/2013, 6FC5398-2BP40-3BA1: 6.1 (pages 304-305),
  6.2.6 (pages 321-323), 6.2.7 (page 324), 6.8.1 (page 347), 6.8.2 (pages
  349-356).
  https://cache.industry.siemens.com/dl/files/038/70265038/att_80019/v1/PGAsl_0313_en_en-US.pdf
- **[Siemens PG]** Siemens, *SINUMERIK 840D sl / 828D Fundamentals,
  Programming Manual*, 03/2013, 6FC5398-1BP40-3BA1: 7.1 (pages 101-108),
  8.3.4 (pages 163-164).
  https://cache.industry.siemens.com/dl/files/554/74475554/att_56792/v1/PGsl_0313_en_en-US.pdf
- **[Centroid mill]** Centroid, *M-Series Mill Operators Manual, CNC12
  version 4.20*: 12.17 (page 219), 12.40-12.42 (pages 241-242), 15.3.4
  (pages 283-284), 15.3.41 (pages 293-294), 15.3.67 (pages 299-300).
  https://www.centroidcnc.com/centroid_diy/downloads/CNC12-v420_operator_manuals/centroid-cnc12-oak-allin1dc-mill-operator-manual-v4.20.pdf

Not opened, and so not relied on: ISO 841; any FANUC manual for rotary or
five-axis functions; the Siemens cycles manual (`CYCLE800`); any paper on
five-axis machining. The geometry of sections 5, 7 and 8 is derived in
the text; where a result is a known one (the effective radius of a tilted
flat cutter, `R (1 − cos φ)` for swarf, scallop height) it is named as
such and re-derived or measured, not cited.
