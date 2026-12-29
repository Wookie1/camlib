# Turning with an insert known only within a range

A program is planned for one insert. The insert in the holder has a nose radius
and side directions known only within what somebody measured. This page states
what camlib bounds for every insert of a declared range, the mathematics behind
each bound, and which way each bound errs. The code is `src/turning/range.rs`;
the Python entry is `CompiledSetup.insert_range_bounds`.

Nothing here plans or posts. A run, a posted program and a saved file do not
change when a range is declared: the range is given to the check, not to the
tool.

## What the caller declares

`TurnInsertRange`, per tool:

| Value | Meaning |
|---|---|
| `nose_radius_mm=(least, most)` | The cutting corner's radius; a round insert's radius (half its diameter). It must contain the tool's own radius, which the program was planned with. |
| `major_side_deg=(least, most)`, `minor_side_deg=(least, most)` | How far each cutting side may be turned from its drawn direction, in degrees. Positive opens the corner (the side turned away from the insert's body), negative closes it. `(0, 0)` for a side known to be as drawn. The major side is the one facing the feed (toward -Z for a right-hand tool). A round insert has no sides and takes neither. |
| `datum` | How the offsets were established: `"touch_off"` (the insert touched on a diameter and on a face) or `"nose_center"` (the centre of the nose circle measured, for example on a presetter). |
| `measured_by` | The method and its source, in the caller's words. Required, and repeated in the report. |

camlib supplies no value for any of these: no standard's tolerance, no maker's
limit, no default. A standard's tolerance class does not state the nose radius
or the side angles (see [operations.md](operations/turning-tools.md#turning-insert-premises)).

Declared premises about the rest of the insert:

- The insert is convex, and its two cutting sides are straight and tangent to
  the nose circle.
- Everything beyond the cutting sides (far sides and corners) is as drawn and
  turns with the cutting side it is nearer to; a corner about as far from both
  may turn with either. It keeps its place relative to the nose circle or
  relative to the sharp corner of the two sides, whichever reaches farther.
  A far corner that can itself stand elsewhere is the size tolerance's
  (`insert_size_tolerance_mm`), which adds to the range.
- Thickness, clearance and seat are the tool's declared values. The holder
  stands where the sharp corner of the two sides puts it, or where it stands
  for the drawn insert, or anywhere between.

## Frame and notation

Everything is in the tool's drawing: `x` away from the workpiece's cut surface,
`z` along the spindle, cutting toward `-z`. A left-hand tool mirrors `z`, a
boring tool mirrors `x`, so one derivation covers them all. Turned stock is a
height over `z`: material is at lower `x`, and whatever the insert passes is
open from there toward `+x`.

`r0` is the drawn radius, `r` the real one in `[a, b]`; `α`, `β` the turns of
the major and minor side; `n`, `t` a side's outward normal and its direction
away from the nose. The nose circle's centre is the path point plus `c(r)`:

- touch-off: the circle still touches the same two gauge lines, so
  `c(r) = (r - r0)(1, 1)`;
- nose centre: `c(r) = 0`.

Touching on a face or a diameter needs the nose there, for every insert of the
range. When a side can reach the gauge first (an approach angle under 90
degrees, or a side that may open past it), where the nose stands is not
determined by the touch, and the touch-off datum is refused; measure the nose
centre instead.

## How the outline moves

The insert is the convex hull of the nose disc and of the vertices beyond it.

- **Nose disc.** `D(r)`: centre `c(r)`, radius `r`. Both are affine in `r`.
- **A vertex carried by a side** turned by `δ`: `c(r) + R(δ)p + (r - r0) n(δ) + λ t(δ)`,
  `λ` between 0 and `r0 cot(ε0/2) - r cot(ε/2)` (`ε` the corner angle): the two
  ways a vertex keeps its place, above. For a fixed turn this is affine in `r`
  and in `λ`. In `δ` it is an arc of radius `ρ`, the vertex's distance from the nose
  centre. Between the two ends of a range `W` wide the arc stands at most
  `ρ(1 - cos(W/2))` off the chord. That is 0.0005 mm at 12 mm for one degree.

So in `r` and `λ` a point's extreme in any direction is at a corner of the
range. In the turns it is at a corner up to the arc's height, which is added.

## Material possibly removed

A sweep commutes with a union: `path ⊕ (I1 ∪ I2) = (path ⊕ I1) ∪ (path ⊕ I2)`.
Requiring one insert throughout the move changes nothing here, so the union of
all inserts may be swept as one shape:

- For any `r` between, `D(r) = (1-k) D(a) + k D(b)` as a Minkowski sum, because
  centre and radius are affine. The union over the range is exactly the
  hull of the two end discs.
- Vertices: the hull of their values at the range's corners, each grown by its
  arc's height.

Material outside that sweep is certainly left. The bound errs toward more
removed (the stock's lower outer radius, or a bore's upper radius).

## Material certainly removed

Here "one insert throughout" matters. Sweeping what all inserts have in common
is needlessly small. Take discs touched off on the same diameter: each cuts
exactly that diameter, but their common part touches it nowhere, because they
touch it at different `z`. What is certainly removed is what every sweep
removes, so the bound on the material left at station `z` is

```text
U(z) = max over the range of L(r, α, β; z),   L = the sweep's lower boundary.
```

**The turns.** Near the nose the inserts are nested: with
`Z >= r sin θ` the distance along `z` from the centre, a side sloping up at
`θ` lies at `Z tan θ - r / cos θ`, whose derivative in `θ` is
`(Z - r sin θ) / cos² θ >= 0`. Opening a side only adds insert. The least insert is
therefore the one with both sides closed: the maximum over `α` and `β` is at that corner.
Its sides are credited only as far as every insert of the range contains them.
A side of real length `l`, drawn `w` inside the real one, stays inside the
insert up to

```text
(l - r(1 - cos W) cot γ) / (1 + sin W cot γ)
```

with `γ` the angle at the side's far end toward the other side's far end (the
smallest the range allows; `cot γ` no less than 0).

**The radius, straight moves.** `{(r, p) : |p - c(r)| <= r}` is a convex
set, since `c` is affine. The least insert `T(r)` is the hull of the disc and the ends
of its two closed sides. The major side's end is `c + r n + l t`, affine in `r`. The minor's is taken
where the line from the major's end, in one fixed direction, meets its side, which
is affine in `r` too and no farther than the side goes. Whatever `r`, the same feature
is then the extreme one in each direction, so `T` of a radius between two others is the
same mixture of theirs, and `{(r, p) : p in T(r)}` is convex. Adding a straight path
keeps it so. Two things follow. `L(r; z)` is convex in `(r, z)` together, and
its maximum over a radius range and a stock bin is **at a corner**: four
evaluations, exact. And whatever both end radii sweep, every radius between
sweeps. The sides are credited only when both cut and the nose lies behind the
line joining their ends; otherwise the disc alone is used.

**What stands over the nose.** The sweep has a top as well as a floor. An edge that
leans back from the nose (a side angle past 90 degrees) has not reached the bar over the
nose where a pass stops. A bin is lowered only where the certain sweeps go
through its whole length from its old surface down; beside an overhang the part
certainly cleared is recorded inside the bin, on a straight outside cut.

**The radius, arcs.** The surface behind an arc path is a circle of radius
`ρ + r` in a fillet and `ρ - r` round a convex corner, about the shifted centre.
In a fillet `L` is still convex in `r`. Round a convex corner it is concave: the
maximum can be **between** the ends. The radius range is therefore cut into
cells `δ` wide. For any `r` of a cell and any piece `k` of the path,
`L(r) = min_k L_k(r) <= min_k max(L_k at the cell's ends)`. That is a bound whatever `δ`
is, and it is loose by the order of `δ²/r`. `δ` is chosen so that this is about a
quarter of the setup's tolerance. A piece's chord replaces the arc by shrinking the nose
by the chord's sagitta and pulling the sides' ends in proportionally.

The bound errs toward less removed. Together the two bounds go into the
ordinary turning stock cells, so later moves are checked against the most
material that can be left.

## Clearance and gouge

- **Greatest gouge, least clearance**: the union's sweep (with the body below
  the face) against the part. It errs toward more gouge.
- **Least gouge, greatest clearance**: at a station `u`, every insert reaches
  at least down to `U(u)`, so every insert cuts at least `part(u) - U(u)` deep.
  It errs toward less gouge.

`gouge_mm` is the least allowance (a square of that half-size, the measure the
setup's `tolerance_mm` uses) that would admit the move. `part_clearance_mm` is
the run report's own measure: along the radius, against the part shrunk by
`tolerance_mm`.

## Narrow bores

In a bore a body point at `(X, y)` off the axis stands at radius `√(X² + y²)`.
The radius is a convex function and 1-Lipschitz. Over a hull of
vertices it is greatest at a vertex, and a vertex grown by `s` in space
reaches at most `s` farther in the image. The hull of the vertices at the range's
corners, imaged radially at both ends of the move, therefore bounds every
insert's reach toward the bore's wall and toward the opposite wall. The errors
are outward.

Below the face the section at depth `y` is the outline pulled in by
`d = y tan(clearance)`: the disc `r - d`, or the point where the pulled-in
sides meet once `d > r`. The vertices on the cutting sides are pulled in with them; far
corners are left where they are, which is outward.

## Rubbing below the cutting face

A part of the body may be where stock was found only while it is behind the
cutting face **of the same insert** at that moment, or in what that face has
swept (`src/turning/rub.rs`). Two shortcuts are both wrong. Comparing the
largest body with the smallest face reports every insert as rubbing along its
own edge by the width of the range. Counting everything over the face as
clear misses the bar an edge that leans back has yet to cut.

The body is behind its own face when, for every normal `n` all round the face,

```text
n·(body point - centre) <= support of the face along n + guard.
```

Two tests, and either is enough, for each kind of vertex on its own: the
nose's, those under the nose, and those on and under what each side carries.
A body is behind a normal when all its vertices are, and near the axis no
single test holds for them all. There the nose 3 mm below the face is 3 mm out,
too far for the offsets, while a side as long as its insert may have it ends
past the shortest one's support, too far for the places.

- **By offsets.** A body point `s` below the face is a point `p` of the face
  pulled in by the taper, `d = s tan(clearance)`, then moved: by the seat's tilt, and to its
  distance from the axis, `√(X² + s²)`. Pulled in, `p` has `n·p <= support - d` for
  every unit `n`, whatever the outline. So `n·(offset) <= d + guard` for the
  offsets of the outline's vertices puts every insert of the range behind its own
  face, however long its sides and wherever its far corners stand.
- **By places.** Nose normals: the support is `r`. Other normals: the end of the
  nearer side, `r cos ψ + l sin ψ` at `ψ` from the side's normal. Both sides of the
  inequality are affine in `r`, so the two ends are enough, each with its own
  `r`. Half the known slack `d` may be taken off as well.

A side turns with its insert, and so do the points it carries. In
`n(δ)·M p(δ)` only the seat's small foreshortening and tilt change with
`δ`: the second derivative is bounded by `4|M - 1||p| + |tilt|`, and the value
between the ends by the ends plus `W²/8` of that. The distance from the axis
adds its own second derivative, bounded the same way. Any other point is taken at both
ends of both turns, and what it can change by over half their widths is added. The
normals are taken in steps `h`; between two of them a value grows by at most a
factor `1 / cos(h/2)`, which is added.

The feed counts as it does for one insert: material `s` below the face met it
up to `s / (2πv)` of a turn before, `v` its distance from the axis, with the
tool that share of the feed back. The feed is the operation's greatest, and
for a move of no operation the greatest any of them states. That much is added
along the move; toward the axis the material's own radius falls behind by more,
and nothing is added.

Where every normal passes, no insert has anything exposed, and nothing is
reported. Beyond a normal that fails, how far each vertex stands out is taken
at each corner of the range **from that corner's own face**. That height is linear
over the range and along the move up to the same small terms, so the exposed
part is in the hull of the vertices beyond and of the crossings between them and
the others. It holds the vertices beyond and lies in the whole body, so the
crossings, up to a million and more near the axis, are worked out only where
those two do not reach equally deep into the stock. The whole body never
stands in for the part: an insert backing off a face it has cut to the axis
would be reported in the core it left.

The space the face has swept is discounted as a straight move goes; along an
arc only the face where it is at that moment counts. The part's depth in the
stock the move found is reported. It errs toward more rubbing.

The holder is held to what every insert's face has in common, `T(a) ∩ T(b)`, and a
whole feed behind it.

Not decided here: which insert left the stock a move finds. Between moves the
stock cells carry the bounds, not the insert, so a pass over a surface the
same tool cut earlier may show possible contact of the size of the range. Only
a rapid that starts where the same tool's cut has just ended is treated as the
same insert: it stands in the space it has cleared, and only what leaves that
space is compared with the stock.

## The surface left on a taper or a fillet

For a cut that follows a line or an arc of the drawing, at a drawing point with
normal `N` toward the tool, the deviation is the distance from the drawing to
the surface left, along `N`. Positive is metal left, negative is cut past
the drawing; the sign means the same outside and in a bore.

- **Straight.** `c(r)·N - r + r0`: affine in `r`, extremes at the ends. With
  touch-off on a taper at angle `φ` from the axis, growing toward the chuck, that is
  `(r - r0)(sin φ + cos φ - 1)`. It is zero on a diameter or a face and greatest at
  45 degrees, 0.41 of the radius error. On a taper falling toward the chuck it is
  `(r - r0)(cos φ - sin φ - 1)`. With the nose centre as datum it is `-(r - r0)`
  everywhere.
- **Arc.** With `v` from the shifted centre to the drawing's, and `R` the drawn
  radius, a fillet gives `e = R - v·N - √((ρ + r)² - |v|² + (v·N)²)` and a convex arc
  `e = -R - v·N + √((ρ - r)² - |v|² + (v·N)²)`.
  - Along the arc, `e` falls as `v·N` grows. Its extremes are at the stretch's ends,
    or where `N` points along `v`: at 45 degrees for touch-off, usually
    inside the arc. That point is evaluated.
  - Over the radius, the root is `√(A² - B²)` with `A`, `B` affine and
    `A > |B|`, which is concave. A fillet's most metal left and a convex arc's
    deepest cut are at the range's ends. A fillet's deepest cut and a
    convex arc's most metal left can lie **between** them; the range is cut in 16,
    and the greatest second derivative times an eighth of the step squared is added.

The bounds hold over the stretch of the drawing that this move's nose cuts for
every insert of the range. It ends short of the arc or line by the distance
the contact can shift. Closer to a corner the neighbouring move cuts for some
inserts; the stock and gouge bounds cover that. A drawn arc so small that the range's
shift of the centre exceeds it is listed without a value.

## Hand-worked example

Radius 0.8 ± 0.1 mm, touched off. On a 45 degree chamfer: `0.1 (√2 - 1) = 0.0414` mm.
A 0.9 mm nose leaves 0.0414 mm of metal and a 0.7 mm nose cuts 0.0414 mm past the drawing. On the
45 degree point of a fillet the values are the same, `c·N - (r - r0)`. On the diameters
and faces beside them: zero.

## A range of no width

For a tool whose range is a single insert (`least == most` everywhere) the moves'
stock changes, refusals and rings are the ones the ordinary replay of the
program gives, byte for byte: they come from it. Tools without a range are
replayed the same way.

## Limits

- Grooving, face grooving and threading blades, drills and solid boring bars
  take no range. Their size is the declared width, profile or head; state the
  tool's largest and smallest and check each.
- Measuring errors of the datum itself are not in the range: the touch or the
  presetter is taken as exact.
- Wear offsets entered at the control move the whole insert and are not seen
  in the program.
- A boring bar's catalogue minimum bore is held by the run, not repeated here.
- The stock is kept in bins (`cell_mm`), as in every lathe run: on a curved
  surface a bin's bounds span what the surface does across it.
