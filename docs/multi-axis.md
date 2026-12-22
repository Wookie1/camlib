# Multi-axis machining: the mathematics and the delivery plan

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
  behaviour taken from its manual. **UNVERIFIED** marks one that could not
  be read in the maker's own manual.

Units: mm, radians (degrees only in controller words), mm/min for feeds.
Vectors are columns in right-handed frames. `Rot(u, t)` is the rotation by
angle `t` about the unit vector `u` by the right-hand rule:
`Rot(u, t) x = x cos t + (u × x) sin t + u (u · x)(1 − cos t)`.

## Contents

1. What exists
2. Kinematics
3. Motion between samples
4. Feeds and dynamics
5. Swept volume and stock
6. 3+1 and 3+2 (#3, #5)
7. Continuous 4-axis (#4)
8. 5-axis simultaneous (#6)
9. Mill-turn (#15) and bevel cutting (#19)
10. Posting and decoding
11. Verification
12. What we deliver, in order
13. Open questions
14. What was run
15. Sources

---

## 1. What exists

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
| Every milling planner (pocket, adaptive, roughing, finishing, waterline, holes, chamfer, deburr, trace, v-carve, slots, facing) | `src/operation.rs`, `src/pocket.rs:` `Operation`, `src/finishing.rs`, `src/roughing.rs` | They plan tip curves in setup coordinates with the tool along setup +Z. A rotated setup gives them a part and a stock expressed in that setup. |
| Tip curves | `src/motion.rs:45-64` (`Curve`: line, arc, helix), `:459-496` (`position`) | Pure geometry in the program frame. |
| Height-field stock and its sweep | `src/stock.rs:228` (`HeightBounds`), `:1919` (`preview_sweep`) | A height field along the setup's own Z. |
| Tri-dexel stock, tool along a signed stock axis | `src/dexel/sweep.rs:42-68` (`Axis`: ±X, ±Y, ±Z as signed permutations), `:427-435` (`preview_sweep_axis`) | The kernel already removes a cutter whose axis is any of the six signed axes; `tests/dexel.rs:501` exercises +X. |
| Material check against a solid, undercuts included | `src/dexel/material.rs:423` (`compare_solid`) | Works on the three ray grids; no tool axis in it. |
| Per-move gouge proof against a surface target | `src/material/sweep_proof.rs`, `src/flat.rs` (`sections_chord_clear`, `bull_chord_bound_clear`) | In setup coordinates with the tool along +Z: valid per setup. |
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
difference). The engine therefore finishes each solution with one Newton
step on (2.2) and checks the residual of (2.3) against `1e-9`; a solution
that does not meet it is an internal error, never passed on.

### 2.4 Tool length and pivot length

With a head joint `(u, p)`, (2.1) reads
`q = R_W(F(w)) − p − Rot(u, θ)(g0 − p − L k0)`. The linear joints follow a
circle whose radius is the distance of the tip from the joint's axis. For a
tool along `k0 ⊥ u` whose line meets the axis, that radius is `D + L`,
where the **pivot length** `D = (g0 − p) · k0` is the distance from the
joint's axis to the gauge point. It is not a separate parameter: it is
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
   closest angle `ρ_min` swings the outer joint through
   `Φ = 2 atan(l / tan ρ_min)`-like angles approaching π, over a tip
   distance that does not grow. The feed the joint allows is bounded by
   (4.3); the engine computes it per block and reports the lowest. Nothing
   is refused for being slow.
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
costs `O(N K²)` for `N` samples and `K ≤ 4` candidates. If some layer has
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
| LinuxCNC | a kinematics module with tool-centre-point mathematics (`xyzac-trt`, `xyzbc-trt`, `5axiskins`), selected in the machine's configuration | P3: the planner moves X Y Z and A B C "at constant speed ... all axes move from their starting positions to their end positions at the same time" in the programmed coordinates, and the kinematics turn those into joints every servo cycle | [LinuxCNC machining-center, "Coordinated Linear Motion"]; `trtfuncs.c` |
| LinuxCNC | identity kinematics | P4 | the same |
| Siemens | `TRAORI` with `ORIVECT`/`ORIPLANE`, or `ORIWKS` | P2: "With an orientation change with a fixed tool tip, the tool moves in the plane set up by the start and end vectors"; `ORIVECT`: "Large-circle interpolation" | [Siemens PGA, 6.2.6, 6.2.7] |
| Siemens | `TRAORI` with `ORIAXES`, or `ORIMKS` | P3: "linear interpolation takes place between the rotary axis positions" | [Siemens PGA, 6.2.6] |
| Haas | `G234` | tip line: "maintains a static tool tip position through rotary feed moves"; the axis law between block ends is not stated. Taken as P3 (the program gives rotary angles). **Assumed** | [Haas UMC, ch. 4] |
| Centroid | `G43.4` | tip line: "the tip of the tool moves in a straight line"; axis law not stated. Taken as P3. **Assumed** | [Centroid mill, 12.17] |
| FANUC | `G43.4`, `G43.5` | **UNVERIFIED**: no FANUC manual for a five-axis control could be opened from FANUC | 13, Q1 |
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
    |y''| ≤ Δ² D + 2 Δ V + A                                      (3.2)

where `V ≥ sup |x'|`, `A ≥ sup |x''|` and `D ≥ sup_s dist(x(s), axis)`.
The distance to a line is 1-Lipschitz and `x` moves at most `V` per unit
`s`, so from the two end distances `D0`, `D1`:

    D ≤ (D0 + D1 + V) / 2                                         (3.3)

(the larger of `D0 + sV` and `D1 + (1−s)V` is least at their crossing).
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
familiar `Δ² D / 8` plus `Δ |Δq| / 4`.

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
4. Stop at a declared depth (24: a block 2⁻²⁴ of the original). A half that
   still fails there is refused, naming the pose.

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

    T ≥ max( l / F,
             max_J Δ_J / ω_J,
             max_k |q-axis k| speed bound / v_k,
             l / F_path_max )

The first block feed that meets all four is the block's feed; where it is
below the programmed feed the block is **limited**, and the run reports
the lowest ratio and where. Acceleration: between consecutive blocks joint
`J`'s rate changes by `|Δ_J/T − Δ'_J/T'|`; the scheduler's junction rule
(`src/dynamics.rs:384-423`) takes the extra limit that this change be
reachable within the two blocks at `α_J`, as it already does for the
tangential acceleration. These are checks of the nominal motion, as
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
| Centroid | `G93` | minutes by default; machine parameter bit selects inverse seconds | [Centroid mill, 12.40, 15.3.44] |
| FANUC | any | **UNVERIFIED** | 13, Q1 |

Rules that follow, each **Proven** from the quoted definition:

- **Inverse time.** `F = F_tip / l` per minute for a block of tip length
  `l`: then `T = l / F_tip`. It is written on every block (required by
  LinuxCNC, Haas and Centroid) from the *decoded* length of the rounded
  block, so the time is right for the words the controller reads. The
  dialect declares the largest F (Haas: 45000) and a block shorter than
  `F_tip / F_max` is merged or, if it cannot be, refused by name.
- **Tool-centre-point mode, `G94`.** `F = F_tip`: the controlled point is
  the tip and the feed is its speed in the programmed coordinates. This is
  the definition for LinuxCNC (the programmed XYZ are work coordinates
  under tool-centre-point kinematics) and stated for Haas; for Siemens it
  holds when the path group is the geometry axes (`FGROUP()` default).
- **No tool-centre-point mode, LinuxCNC `G94`.** If the block moves X, Y or
  Z: `F = |Δq| / T`, the speed of the linear joints; else
  `F = √(Σ Δ_J²) / T` in degrees per minute. Posts use `G93` instead
  wherever it exists, because this rule changes with which words a rounded
  block happens to contain; it is given so the decoder can read programs
  that use it.
- **A `Reposition` move** (2.5) has `l = 0`: its time is
  `T = max_J Δ_J / ω_J` at a declared fraction of the joint rate, written
  as inverse time or as a rotary-only block.

What is checked: for every decoded block, the time its F word gives under
the controller's rule against the planned time (the existing
`feed_tolerance_mm_min`, applied to `l/T`), and the joint rates and
accelerations of 4.3 against the declared limits.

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
> `g̃(B ⊖ ε) ⊆ g(T)`, where `B ⊖ ε = { y : ball(y, ε) ⊆ T }`.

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
by lines that lie inside and outside the profile over the widened heights,
moved by `(e + U sin δ) √(1 + m²)` across the axis. The number of frusta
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
