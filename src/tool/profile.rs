//! The convex solid of revolution a cutting part, a shank or a holder
//! section is, by its profile in the `(r, h)` half-plane (radius from the
//! tool axis, height above the tip), and where such a cutter touches a part
//! (`docs/multi-axis.md`, 8.1-8.4, whose equation numbers are cited here).
//!
//! A convex profile is its rounds and corners in the order their outward
//! normal turns from straight down, over outward, to straight up; what lies
//! between two of them is straight and square to the normal they share. A
//! corner is a round of radius 0. That one form gives everything asked of a
//! cutter in closed form: its support (how far it reaches along a
//! direction), its signed distance to a point, the cutter grown by an
//! allowance and the cutter shrunk by a tolerance.
use super::{Cutter, CutterShape, PreparedCutter};
use crate::motion::Vec3;

/// A point or a direction in the `(r, h)` half-plane.
type Pair = [f64; 2];

const DOWN: Pair = [0., -1.];
const OUT: Pair = [1., 0.];
const UP: Pair = [0., 1.];
/// Numeric safety: two directions nearer than this (radians) are one where a
/// contact normal is matched with a straight piece's own.
const SAME_DIRECTION: f64 = 1e-9;
/// Numeric safety: a straight piece shorter than this (mm) is a rounding of
/// two rounds that meet tangentially.
const NO_LENGTH_MM: f64 = 1e-9;

fn dot(a: Pair, b: Pair) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
/// Positive when `b` is a turn from `a` toward "up" (counterclockwise).
fn turn(a: Pair, b: Pair) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn between(a: Pair, b: Pair) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    dot(d, d).sqrt()
}
/// The direction the profile runs in where its outward normal is `n`.
fn onward(n: Pair) -> Pair {
    [-n[1], n[0]]
}
/// Where the lines `x . n1 = d1` and `x . n2 = d2` meet.
fn meet(n1: Pair, d1: f64, n2: Pair, d2: f64) -> Option<Pair> {
    let det = turn(n1, n2);
    (det > SAME_DIRECTION).then(|| {
        [
            (d1 * n2[1] - d2 * n1[1]) / det,
            (n1[0] * d2 - n2[0] * d1) / det,
        ]
    })
}

fn dot3(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
/// `a + k b`.
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
/// `v` less its part along the unit vector `axis`, and its length.
fn across(v: Vec3, axis: Vec3) -> (Vec3, f64) {
    let p = along(v, axis, -dot3(v, axis));
    (p, dot3(p, p).sqrt())
}
/// A unit vector square to the unit vector `axis`.
pub(crate) fn square_to(axis: Vec3) -> Vec3 {
    let least = (0..3)
        .min_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
        .unwrap_or(0);
    let mut e = [0.; 3];
    e[least] = 1.;
    let (p, length) = across(e, axis);
    p.map(|v| v / length)
}

/// One piece of a cutter's profile, in `(r, h)`: radius from the tool axis
/// and height above the tip, in mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProfilePiece {
    /// An arc of the profile: centre, radius, and the range of the axial part
    /// of its outward normal. A sharp edge is an arc of radius 0.
    Arc {
        center: [f64; 2],
        radius: f64,
        normal_h: [f64; 2],
    },
    /// A straight flank from one `(r, h)` to another; its outward normal's
    /// axial part is constant. The flat face of a flat or bull-nose cutter is
    /// one too, from the axis outward at height 0 (its normal points straight
    /// down).
    Cone { from: [f64; 2], to: [f64; 2] },
}

/// A round of a convex profile between two outward unit normals; a corner
/// when its radius is 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Round {
    pub center: Pair,
    pub radius: f64,
    pub from: Pair,
    pub to: Pair,
}
impl Round {
    fn sharp(center: Pair, from: Pair, to: Pair) -> Self {
        Self {
            center,
            radius: 0.,
            from,
            to,
        }
    }
    /// The point of the round whose outward normal is `n`.
    fn point(&self, n: Pair) -> Pair {
        [
            self.center[0] + self.radius * n[0],
            self.center[1] + self.radius * n[1],
        ]
    }
    /// How far the profile reaches along `n`, one of the round's normals.
    fn support(&self, n: Pair) -> f64 {
        dot(self.center, n) + self.radius
    }
}

/// The most rounds and corners any profile here has.
const ROUNDS: usize = 4;

/// A convex solid of revolution about the tool axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Solid {
    rounds: [Round; ROUNDS],
    count: usize,
}

/// One attempt at `Solid::core`.
enum Shrunk {
    /// The shrunk solid, and how far a point of the solid is from it at most.
    Core(Solid, f64),
    /// A corner, round or face too small for the shrink is gone: a solid
    /// around this one without it, to shrink instead.
    Around(Solid),
}

impl Solid {
    fn new(rounds: &[Round]) -> Self {
        let mut all = [Round::sharp([0.; 2], DOWN, UP); ROUNDS];
        all[..rounds.len()].copy_from_slice(rounds);
        Self {
            rounds: all,
            count: rounds.len(),
        }
    }
    /// The filled frustum of radius `r[0]` at height `z[0]` to `r[1]` at
    /// `z[1]` (`z[0] < z[1]`).
    pub(crate) fn frustum(z: Pair, r: Pair) -> Self {
        let (dz, dr) = (z[1] - z[0], r[1] - r[0]);
        let length = (dz * dz + dr * dr).sqrt();
        let flank = [dz / length, -dr / length];
        Self::new(&[
            Round::sharp([r[0], z[0]], DOWN, flank),
            Round::sharp([r[1], z[1]], flank, UP),
        ])
    }
    fn rounds(&self) -> &[Round] {
        &self.rounds[..self.count]
    }
    fn at_normal(&self, n: Pair) -> &Round {
        let all = self.rounds();
        all.iter()
            .find(|c| turn(n, c.to) >= 0.)
            .unwrap_or(&all[self.count - 1])
    }
    /// How far the solid reaches along the unit direction `n`, from the tip.
    pub(crate) fn support(&self, n: Pair) -> f64 {
        self.at_normal(n).support(n)
    }
    /// A point of the solid that reaches that far.
    pub(crate) fn support_point(&self, n: Pair) -> Pair {
        self.at_normal(n).point(n)
    }
    /// Its lowest and highest points' heights.
    pub(crate) fn heights(&self) -> Pair {
        [-self.support(DOWN), self.support(UP)]
    }
    /// Its points whose outward normal is `n`: two where that is a straight
    /// piece's own, the piece's ends.
    pub(crate) fn points_facing(&self, n: Pair) -> [Option<Pair>; 2] {
        let mut out = [None; 2];
        let facing = self
            .rounds()
            .iter()
            .filter(|c| turn(c.from, n) >= -1e-12 && turn(n, c.to) >= -1e-12);
        for (point, round) in out.iter_mut().zip(facing) {
            *point = Some(round.point(n));
        }
        out
    }
    /// The solid grown by `by` in every direction.
    pub(crate) fn grown(&self, by: f64) -> Self {
        let mut out = *self;
        for round in &mut out.rounds {
            round.radius += by;
        }
        out
    }
    /// Its largest radius.
    pub(crate) fn rim(&self) -> f64 {
        self.support(OUT)
    }

    /// The signed distance from the solid to the point `p` (negative inside:
    /// how deep) and the unit direction it is measured along. The distance is
    /// the largest of `p . n - support(n)` over all directions, each a
    /// supporting plane; it is reached at a straight piece's normal or, for a
    /// round, on the ray from its centre.
    pub(crate) fn separation(&self, p: Pair) -> (f64, Pair) {
        let first = &self.rounds[0];
        let mut best = (dot(p, first.from) - first.support(first.from), first.from);
        for c in self.rounds() {
            let plane = dot(p, c.to) - c.support(c.to);
            if plane > best.0 {
                best = (plane, c.to);
            }
            let d = [p[0] - c.center[0], p[1] - c.center[1]];
            if turn(c.from, d) >= 0. && turn(d, c.to) >= 0. {
                let length = dot(d, d).sqrt();
                if length > 0. && length - c.radius > best.0 {
                    best = (length - c.radius, [d[0] / length, d[1] / length]);
                }
            }
        }
        best
    }

    /// The height of the solid's lower side at radius `r`, at most its rim.
    pub(crate) fn lower_height(&self, r: f64) -> f64 {
        for c in self.rounds() {
            let last = c.to[1] >= 0.;
            if !last && r > c.point(c.to)[0] {
                continue;
            }
            let start = c.point(c.from);
            if r < start[0] {
                // On the straight piece that leads to this round.
                return start[1] + (start[0] - r) * c.from[0] / c.from[1];
            }
            let u = (r - c.center[0]).min(c.radius);
            return c.center[1] - ((c.radius - u) * (c.radius + u)).max(0.).sqrt();
        }
        self.heights()[0]
    }
    /// Its radius at height `h`, within its heights.
    fn radius_at(&self, h: f64) -> f64 {
        let mut below = self.rounds[0].point(self.rounds[0].from);
        for c in self.rounds() {
            let (start, end) = (c.point(c.from), c.point(c.to));
            if h < start[1] {
                let share = (h - below[1]) / (start[1] - below[1]);
                return below[0] + share * (start[0] - below[0]);
            }
            if h <= end[1] {
                let v = h - c.center[1];
                return c.center[0] + ((c.radius - v) * (c.radius + v)).max(0.).sqrt();
            }
            below = end;
        }
        below[0]
    }
    /// The outward normal of the lower side at radius `r`. A corner has many:
    /// the one of slope `steep` (its radial part over its downward part), or
    /// the nearest the corner has to it.
    pub(crate) fn lower_normal(&self, r: f64, steep: f64) -> Pair {
        let same = 1e-9 * (1. + self.rim());
        for c in self.rounds() {
            let last = c.to[1] >= 0.;
            let to = if last { OUT } else { c.to };
            if !last && r > c.point(to)[0] + same {
                continue;
            }
            if r < c.point(c.from)[0] - same {
                return c.from;
            }
            if c.radius > 0. {
                let u = (r - c.center[0]).clamp(0., c.radius);
                let v = ((c.radius - u) * (c.radius + u)).sqrt();
                return [u / c.radius, -v / c.radius];
            }
            if !steep.is_finite() {
                return to;
            }
            let length = (1. + steep * steep).sqrt();
            let n = [steep / length, -1. / length];
            return if turn(c.from, n) < 0. {
                c.from
            } else if turn(n, to) < 0. {
                to
            } else {
                n
            };
        }
        DOWN
    }

    /// A straight line rises by `m >= 0` per mm across the tool axis and
    /// passes it at the distance `w` (at most the rim). How far along the
    /// line from its nearest point the solid rests on it from above.
    ///
    /// The height of the line less that of the lower side is concave along
    /// the line, and greatest where the side is as steep, along the line, as
    /// the line itself: with `n` the side's normal at radius `r = sqrt(w^2 +
    /// s^2)`, where `n_r s = m (-n_h) r`. Each piece of the profile is
    /// steeper than the one before, so the first whose far end is steep
    /// enough holds the point: closed form on a corner, a straight piece and
    /// a round about the axis; a bracketed root on any other round (a torus,
    /// of the fourth degree), whose error enters the height squared.
    pub(crate) fn rest_on_line(&self, w: f64, m: f64) -> f64 {
        if m <= 0. {
            return 0.;
        }
        let reach = |r: f64| ((r - w) * (r + w)).max(0.).sqrt();
        let steep = |n: Pair, r: f64, s: f64| n[0] * s >= m * (-n[1]).max(0.) * r;
        let mut before = 0.;
        for c in self.rounds() {
            let start = c.point(c.from)[0];
            if start > w {
                let s = reach(start);
                if steep(c.from, start, s) {
                    if w == 0. {
                        return before;
                    }
                    let q = m * -c.from[1] / c.from[0];
                    let at = w * q / ((1. - q) * (1. + q)).max(0.).sqrt();
                    return at.min(s).max(before);
                }
                before = s;
            }
            let last = c.to[1] >= 0.;
            let to = if last { OUT } else { c.to };
            let end = c.point(to)[0];
            if end <= w && !last {
                continue;
            }
            let s = reach(end);
            if !last && !steep(to, end, s) {
                before = s;
                continue;
            }
            if c.radius == 0. {
                return s;
            }
            if c.center[0] == 0. {
                let at = reach(c.radius) * m / (1. + m * m).sqrt();
                return at.min(s).max(before);
            }
            let excess = |u: f64| {
                let r = c.center[0] + u;
                u * reach(r) - m * ((c.radius - u) * (c.radius + u)).max(0.).sqrt() * r
            };
            let low = (c.radius * c.from[0]).max(w - c.center[0]);
            let u = root(excess, low, c.radius * to[0]);
            return reach(c.center[0] + u);
        }
        before
    }

    /// A solid inside this one, for a proof that may take the cutter smaller
    /// by `within`: every point of this solid is within `within` of it. It is
    /// this solid with every side moved in by one distance, its top by
    /// `top_share` of that distance. That distance is `within` where the
    /// solid is round, and less where a corner is, for a corner moves farther
    /// than its sides: `sqrt(2)` times at a right angle. A corner, round or
    /// face smaller than the shrink is first taken out by a solid around
    /// this one. None: nothing solid is left.
    pub(crate) fn core(&self, within: f64, top_share: f64) -> Option<Self> {
        self.core_from(within, within, None, top_share)
    }
    /// As `core`, for a wall that the cutter's side is let into by `within`
    /// where its end may come only `end` deep. A square corner that is moved
    /// in alike on both its sides leaves each `1 / sqrt(2)` of the way; here a
    /// flat end face is moved in no farther than `core(end)` has it, and the
    /// sides get nearly all of `within`. It lies inside `core(end)`.
    pub(crate) fn side_core(&self, within: f64, end: f64, top_share: f64) -> Option<Self> {
        let first = self.rounds[0];
        if first.radius > 0. || first.center[0] == 0. {
            // No flat end with a corner to pay for.
            return self.core(within, top_share);
        }
        let raised = self.core(end, top_share)?.heights()[0] - self.heights()[0];
        // The corner moves by both, square to each other.
        let by = ((within - raised) * (within + raised)).max(0.).sqrt();
        self.core_from(
            within,
            by.max(raised) * (1. - 1e-12),
            Some(raised),
            top_share,
        )
        .or_else(|| self.core(within, top_share))
    }
    fn core_from(
        &self,
        within: f64,
        mut by: f64,
        end: Option<f64>,
        top_share: f64,
    ) -> Option<Self> {
        let mut outer = *self;
        for _ in 0..16 {
            match outer.shrunk(by, by * top_share, end.unwrap_or(by))? {
                Shrunk::Core(core, moved) if moved <= within => return Some(core),
                Shrunk::Core(_, moved) => by *= within / moved * (1. - 1e-9),
                Shrunk::Around(wider) => outer = wider,
            }
        }
        None
    }
    fn replaced(&self, at: usize, drop: usize, round: Round) -> Self {
        let mut out = *self;
        out.rounds[at] = round;
        out.count -= drop;
        out.rounds[at + 1..out.count].copy_from_slice(&self.rounds[at + 1 + drop..self.count]);
        out
    }
    /// Its sides moved in by `by`, its top face by `top` and a flat end face by
    /// `end`.
    fn shrunk(&self, by: f64, top: f64, end: f64) -> Option<Shrunk> {
        for (i, c) in self.rounds().iter().enumerate() {
            if c.radius > 0. && c.radius < by {
                let at = meet(c.from, c.support(c.from), c.to, c.support(c.to))?;
                return Some(Shrunk::Around(self.replaced(
                    i,
                    0,
                    Round::sharp(at, c.from, c.to),
                )));
            }
        }
        // Where a side of normal `n` through `p` is once moved in.
        let moved_in = |p: Pair, n: Pair| {
            dot(p, n)
                - if n == UP {
                    top
                } else if n == DOWN {
                    end
                } else {
                    by
                }
        };
        let mut out = *self;
        for (i, c) in self.rounds().iter().enumerate() {
            if c.radius > 0. {
                out.rounds[i].radius -= by;
            } else if i == 0 && c.center[0] == 0. {
                // A point on the axis: its sides are the one flank all round.
                if c.to[1] >= 0. {
                    return None;
                }
                out.rounds[0].center[1] += by / -c.to[1];
            } else {
                out.rounds[i].center = meet(
                    c.from,
                    moved_in(c.center, c.from),
                    c.to,
                    moved_in(c.center, c.to),
                )?;
            }
        }
        let first = self.rounds[0];
        if out.rounds[0].center[0] < 0. {
            // The face is narrower than the shrink: a point instead.
            if first.to[1] >= 0. {
                return None;
            }
            let tip = first.support(first.to) / first.to[1];
            return Some(Shrunk::Around(self.replaced(
                0,
                0,
                Round::sharp([0., tip], DOWN, first.to),
            )));
        }
        let mut moved = by;
        let mut i = 0;
        while i + 1 < out.count {
            let (a, b) = (out.rounds[i], out.rounds[i + 1]);
            let n = a.to;
            let (p, q) = (a.point(n), b.point(n));
            if dot([q[0] - p[0], q[1] - p[1]], onward(n)) >= -NO_LENGTH_MM {
                i += 1;
                continue;
            }
            // The straight piece between the two is gone.
            let (was_a, was_b) = (self.rounds[i], self.rounds[i + 1]);
            match (was_a.radius > 0., was_b.radius > 0.) {
                (false, false) => {
                    let at = meet(
                        was_a.from,
                        was_a.support(was_a.from),
                        was_b.to,
                        was_b.support(was_b.to),
                    )?;
                    return Some(Shrunk::Around(self.replaced(
                        i,
                        1,
                        Round::sharp(at, was_a.from, was_b.to),
                    )));
                }
                (true, false) => {
                    // The corner is where the round meets its other side.
                    let side = moved_in(was_b.center, b.to) - dot(a.center, b.to);
                    if side >= a.radius {
                        if b.to != UP {
                            return None;
                        }
                        moved = moved.max(between(was_b.center, a.center) - a.radius);
                        out.rounds[i].to = UP;
                        out.count = i + 1;
                        break;
                    }
                    let half = ((a.radius - side) * (a.radius + side)).max(0.).sqrt();
                    let t = onward(b.to);
                    let from_center = [side * b.to[0] - half * t[0], side * b.to[1] - half * t[1]];
                    let n = from_center.map(|v| v / a.radius);
                    if turn(a.from, n) <= 0. {
                        return None;
                    }
                    out.rounds[i].to = n;
                    out.rounds[i + 1].from = n;
                    out.rounds[i + 1].center =
                        [a.center[0] + from_center[0], a.center[1] + from_center[1]];
                }
                (false, true) => {
                    let side = moved_in(was_a.center, a.from) - dot(b.center, a.from);
                    if side >= b.radius {
                        return None;
                    }
                    let half = ((b.radius - side) * (b.radius + side)).max(0.).sqrt();
                    let t = onward(a.from);
                    let from_center = [
                        side * a.from[0] + half * t[0],
                        side * a.from[1] + half * t[1],
                    ];
                    let n = from_center.map(|v| v / b.radius);
                    if turn(n, b.to) <= 0. {
                        return None;
                    }
                    out.rounds[i].to = n;
                    out.rounds[i].center =
                        [b.center[0] + from_center[0], b.center[1] + from_center[1]];
                    out.rounds[i + 1].from = n;
                }
                (true, true) => return None,
            }
            i += 1;
        }
        for (new, old) in out.rounds().iter().zip(self.rounds()) {
            if old.radius == 0. {
                if new.center[0] < 0. {
                    return None;
                }
                moved = moved.max(between(new.center, old.center));
            }
        }
        Some(Shrunk::Core(out, moved))
    }
}

/// The root of `f`, which goes from negative to positive over `[a, b]`:
/// false position, halving the weight of an end that stays (the Illinois
/// rule), so both ends close in.
fn root(f: impl Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let (mut fa, mut fb) = (f(a), f(b));
    if fa >= 0. {
        return a;
    }
    if fb <= 0. {
        return b;
    }
    let mut at = b;
    let mut kept = 0i8;
    for _ in 0..80 {
        let mut u = (a * fb - b * fa) / (fb - fa);
        if !(u > a && u < b) {
            u = (a + b) / 2.;
        }
        let step = (u - at).abs();
        at = u;
        let fu = f(u);
        if fu == 0. || step <= 1e-13 * (1. + u.abs()) {
            break;
        }
        if fu < 0. {
            (a, fa) = (u, fu);
            if kept == 1 {
                fb /= 2.;
            }
            kept = 1;
        } else {
            (b, fb) = (u, fu);
            if kept == -1 {
                fa /= 2.;
            }
            kept = -1;
        }
    }
    at
}

/// The outward normal of a cone that widens upward by `slope` mm of radius
/// per mm of height.
fn cone_normal(slope: f64) -> Pair {
    let length = (1. + slope * slope).sqrt();
    [1. / length, -slope / length]
}

/// The barrel's corner round, tangent to the tip plane and, from inside, to
/// the flank arc: the radius its centre is at, and the normal the two arcs
/// share. `radius` is the cutter's largest.
pub(crate) fn barrel_corner(
    radius: f64,
    flank: f64,
    corner: f64,
    widest_height: f64,
) -> Option<(f64, Pair)> {
    let between = flank - corner;
    let down = widest_height - corner;
    if !(corner > 0. && between > 0. && down >= 0. && down < between) {
        return None;
    }
    let out = ((between - down) * (between + down)).sqrt();
    let center = radius - flank + out;
    // A corner round about the axis (a ball tip) is a rounding either side.
    (center >= -1e-9).then_some((center.max(0.), [out / between, -down / between]))
}

/// The cutting part of a validated cutter, but a beam's and an indexable
/// one's: neither is a filled solid.
pub(super) fn cutting_solid(
    cutter: &Cutter,
    radius: f64,
    tip_height: f64,
    slope: f64,
) -> Option<Solid> {
    let top = cutter.cutting_length_mm;
    let round = |center, radius, from, to| Round {
        center,
        radius,
        from,
        to,
    };
    let rim = Round::sharp([radius, top], OUT, UP);
    // A tip that widens along a cone to the full diameter, then a cylinder,
    // unless the cutting part ends where the cone does.
    let cone = |tip: Round, flank: Pair| {
        if top - tip_height > NO_LENGTH_MM {
            Solid::new(&[tip, Round::sharp([radius, tip_height], flank, OUT), rim])
        } else {
            Solid::new(&[tip, Round::sharp([radius, top], flank, UP)])
        }
    };
    Some(match cutter.shape {
        CutterShape::Beam | CutterShape::Indexable { .. } => return None,
        CutterShape::Flat => Solid::new(&[Round::sharp([radius, 0.], DOWN, OUT), rim]),
        CutterShape::Ball | CutterShape::Probe => {
            Solid::new(&[round([0., radius], radius, DOWN, OUT), rim])
        }
        CutterShape::Bull {
            corner_radius_mm: c,
        } => Solid::new(&[round([radius - c, c], c, DOWN, OUT), rim]),
        CutterShape::Drill { .. } => {
            let flank = cone_normal(slope);
            cone(Round::sharp([0.; 2], DOWN, flank), flank)
        }
        CutterShape::Chamfer {
            tip_diameter_mm, ..
        } => {
            let flank = cone_normal(slope);
            cone(Round::sharp([tip_diameter_mm / 2., 0.], DOWN, flank), flank)
        }
        CutterShape::Lollipop => {
            let v = top - radius;
            let end = [
                ((radius - v) * (radius + v)).max(0.).sqrt() / radius,
                v / radius,
            ];
            Solid::new(&[
                round([0., radius], radius, DOWN, end),
                Round::sharp([radius * end[0], top], end, UP),
            ])
        }
        CutterShape::Dovetail { .. } => {
            let length = (1. + slope * slope).sqrt();
            let flank = [slope / length, 1. / length];
            Solid::new(&[
                Round::sharp([radius, 0.], DOWN, flank),
                Round::sharp([radius - top / slope, top], flank, UP),
            ])
        }
        CutterShape::Barrel {
            flank_radius_mm: flank,
            corner_radius_mm: corner,
            widest_height_mm: widest,
        } => {
            let (center, shared) = barrel_corner(radius, flank, corner, widest)?;
            let v = top - widest;
            let out = ((flank - v) * (flank + v)).max(0.).sqrt();
            let end = [out / flank, v / flank];
            Solid::new(&[
                round([center, corner], corner, DOWN, shared),
                round([radius - flank, widest], flank, shared, end),
                Round::sharp([radius - flank + out, top], end, UP),
            ])
        }
        CutterShape::TaperedBall {
            ball_radius_mm: ball,
            ..
        } => {
            let flank = cone_normal(slope);
            cone(round([0., ball], ball, DOWN, flank), flank)
        }
    })
}

/// Where a cutter touches a part of a given normal.
struct Touch {
    round: Round,
    /// The radial part of the cutter's outward normal, `sin kappa` of 8.1.
    radial: f64,
    /// The radial direction of the contact (`e` of (8.2)); none where the
    /// normal is the axis.
    out: Option<Vec3>,
    /// The normal is also a straight piece's: the contact is a line.
    straight: bool,
}

impl PreparedCutter {
    /// The cutting part as a solid; none for a beam and an indexable cutter.
    pub(crate) fn solid(&self) -> Option<&Solid> {
        self.solid.as_ref()
    }
    /// How much of the shrink of `Solid::core` its top takes. None where what
    /// is above is as wide, for that part is proven clear itself. Where the
    /// neck or shank is narrower the top cuts too (a lollipop, a T-slot
    /// cutter): the whole shrink on a cutter with a square tip, whose corners
    /// limit it already, and less on a round one, whose tip then keeps
    /// nearly all of it.
    pub(crate) fn top_share(&self) -> f64 {
        let Some(solid) = &self.solid else {
            return 0.;
        };
        let c = &self.definition;
        let above = c
            .neck
            .as_ref()
            .map_or(c.shank_diameter_mm, |n| n.diameter_mm)
            / 2.;
        let top = solid.rounds[solid.count - 1].center[0];
        if top <= above + 1e-9 {
            0.
        } else if solid.rounds[0].radius > 0. {
            0.3
        } else {
            1.
        }
    }
    /// The lower side's height at a radius and the radius at a height, read
    /// from the solid (barrel and tapered-ball cutters).
    pub(super) fn solid_height(&self, radius_mm: f64) -> Option<f64> {
        self.solid.as_ref().map(|s| s.lower_height(radius_mm))
    }
    pub(super) fn solid_radius(&self, z_mm: f64) -> Option<f64> {
        self.solid.as_ref().map(|s| s.radius_at(z_mm))
    }

    /// The cutting part's profile, tip upward: arcs (a sharp edge is one of
    /// radius 0) and the straight pieces between them, the flat face of a
    /// flat or bull-nose cutter first. Neighbours share the end of their
    /// normals' ranges. The rim where the cutting part ends below the neck or
    /// shank is not a piece: the part above it does not cut. Empty for a beam
    /// and an indexable cutter, which have no filled profile.
    pub fn profile_pieces(&self) -> Vec<ProfilePiece> {
        let Some(solid) = &self.solid else {
            return vec![];
        };
        let mut out = vec![];
        let mut end = [0., solid.heights()[0]];
        for (i, c) in solid.rounds().iter().enumerate() {
            let start = c.point(c.from);
            if between(end, start) > NO_LENGTH_MM {
                out.push(ProfilePiece::Cone {
                    from: end,
                    to: start,
                });
            }
            if i + 1 < solid.count {
                out.push(ProfilePiece::Arc {
                    center: c.center,
                    radius: c.radius,
                    normal_h: [c.from[1], c.to[1]],
                });
            }
            end = c.point(c.to);
        }
        out
    }

    fn touch(&self, normal: Vec3, axis: Vec3) -> Option<Touch> {
        let solid = self.solid.as_ref()?;
        let up = dot3(normal, axis);
        let (outward, radial) = across(normal, axis);
        let n = [radial, -up];
        // Not the rim: above it nothing cuts.
        let cutting = &solid.rounds()[..solid.count - 1];
        let i = cutting
            .iter()
            .position(|c| turn(n, c.to) >= -SAME_DIRECTION)?;
        let round = cutting[i];
        let joins = |a: &Round, b: &Round| between(a.point(a.to), b.point(b.from)) > NO_LENGTH_MM;
        let straight = (turn(n, round.to) <= SAME_DIRECTION && joins(&round, &solid.rounds[i + 1]))
            || (i > 0
                && turn(round.from, n) <= SAME_DIRECTION
                && joins(&solid.rounds[i - 1], &round));
        Some(Touch {
            round,
            radial,
            out: (radial > SAME_DIRECTION).then(|| outward.map(|v| -v / radial)),
            straight,
        })
    }

    /// The tool tip for a contact at `point`, where the part's outward unit
    /// normal is `normal`, with the tool along the unit vector `axis`, by
    /// (8.2) and (8.3).
    ///
    /// Where the normal is a straight flank's own, which touches along a
    /// line, the contact is the lower end of that flank. Where it is the
    /// axis and the cutter has a flat face, the face's edge toward `feed` is
    /// put on the point (its centre, without a feed across the axis): `feed`
    /// decides nothing else.
    ///
    /// None: no point of the cutting part has that normal (steeper than a
    /// tapered flank, or a face above the tool), or the cutter has no filled
    /// profile (a beam, an indexable cutter).
    pub fn tip_for_contact(
        &self,
        point: Vec3,
        normal: Vec3,
        axis: Vec3,
        feed: Vec3,
    ) -> Option<Vec3> {
        let touch = self.touch(normal, axis)?;
        let c = touch.round;
        let tip = along(along(point, normal, c.radius), axis, -c.center[1]);
        let out = touch.out.or_else(|| {
            let (forward, length) = across(feed, axis);
            (c.center[0] > 0. && length > SAME_DIRECTION).then(|| forward.map(|v| v / length))
        });
        Some(match out {
            Some(e) => along(tip, e, -c.center[0]),
            None => tip,
        })
    }

    /// The cutter's principal curvatures at that contact (8.4), along its
    /// meridian and along its parallel (1/mm; infinite at a sharp edge), and
    /// the unit direction of the parallel. On a line or face contact the
    /// curvature along the straight piece is 0: the least of the two sides
    /// where a round runs into it, so a gouge test on it is on the safe side.
    pub fn curvature_at_contact(&self, normal: Vec3, axis: Vec3) -> Option<([f64; 2], Vec3)> {
        let touch = self.touch(normal, axis)?;
        let c = touch.round;
        let Some(e) = touch.out else {
            let k = if c.center[0] > 0. { 0. } else { 1. / c.radius };
            return Some(([k; 2], square_to(axis)));
        };
        let meridian = if touch.straight { 0. } else { 1. / c.radius };
        let parallel = touch.radial / (c.center[0] + c.radius * touch.radial);
        let direction = [
            axis[1] * e[2] - axis[2] * e[1],
            axis[2] * e[0] - axis[0] * e[2],
            axis[0] * e[1] - axis[1] * e[0],
        ];
        Some(([meridian, parallel], direction))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every point of a solid lies within the tolerance of its core, and the
    /// core inside the solid: by sampled boundaries, not by the corners the
    /// core was made from.
    #[test]
    fn a_core_is_inside_and_within_the_tolerance_of_every_point() {
        let barrel = {
            let (center, shared) = barrel_corner(5., 60., 1., 8.).unwrap();
            let out = (60f64 * 60. - 6. * 6.).sqrt();
            let end = [out / 60., 0.1];
            Solid::new(&[
                Round {
                    center: [center, 1.],
                    radius: 1.,
                    from: DOWN,
                    to: shared,
                },
                Round {
                    center: [-55., 8.],
                    radius: 60.,
                    from: shared,
                    to: end,
                },
                Round::sharp([-55. + out, 14.], end, UP),
            ])
        };
        let ball = Solid::new(&[
            Round {
                center: [0., 3.],
                radius: 3.,
                from: DOWN,
                to: OUT,
            },
            Round::sharp([3., 12.], OUT, UP),
        ]);
        let lollipop = Solid::new(&[
            Round {
                center: [0., 5.],
                radius: 5.,
                from: DOWN,
                to: [0.8, 0.6],
            },
            Round::sharp([4., 8.], [0.8, 0.6], UP),
        ]);
        let flank = cone_normal(0.2);
        let engraver = Solid::new(&[
            Round::sharp([0.002, 0.], DOWN, flank),
            Round::sharp([2., (2. - 0.002) / 0.2], flank, OUT),
            Round::sharp([2., 12.], OUT, UP),
        ]);
        for (name, solid) in [
            ("barrel", barrel),
            ("ball", ball),
            ("lollipop", lollipop),
            ("engraver", engraver),
            ("holder", Solid::frustum([2., 9.], [6., 4.])),
        ] {
            for (within, top_share) in [(0.01, 0.), (0.05, 1.), (0.5, 0.3), (1.2, 0.3)] {
                let core = solid.core(within, top_share).unwrap();
                for k in 0..=400 {
                    let angle = std::f64::consts::PI * (k as f64 / 400. - 0.5);
                    let n = [angle.cos().max(0.), angle.sin()];
                    // Support points are the boundary, corners included.
                    let (depth, _) = solid.separation(core.support_point(n));
                    // A core made from a solid around this one may stand out
                    // of it by no more than the corner that was taken out.
                    if within < 0.05 && name != "engraver" {
                        assert!(depth <= 1e-9, "{name} {within}: {depth}");
                    }
                    let (gap, _) = core.separation(solid.support_point(n));
                    assert!(gap <= within * (1. + 1e-9), "{name} {within}: {gap}");
                }
                for c in solid.rounds() {
                    for n in [c.from, c.to] {
                        let (gap, _) = core.separation(c.point(n));
                        assert!(gap <= within * (1. + 1e-9), "{name} {within}: {gap}");
                    }
                }
            }
        }
        // A 0.1 mm radius pin has no core 0.2 mm in.
        let pin = Solid::frustum([0., 5.], [0.1, 0.1]);
        assert!(pin.core(0.2, 0.).is_none());
        // The shrink itself: a round loses the whole tolerance, a right-angled
        // corner's sides lose it over sqrt(2).
        let shrunk = ball.core(0.01, 0.).unwrap();
        assert!((shrunk.support(DOWN) - (ball.support(DOWN) - 0.01)).abs() < 1e-9);
        let block = Solid::frustum([0., 5.], [3., 3.]).core(0.01, 0.).unwrap();
        assert!((block.support(OUT) - (3. - 0.01 / 2f64.sqrt())).abs() < 1e-9);
        assert_eq!(block.support(UP), 5.);
    }

    #[test]
    fn a_side_core_gives_a_square_corner_its_whole_depth_on_the_side() {
        // Let in by 0.07 mm where the end may come 0.015: the end is moved in
        // by 0.015 / sqrt(2) = 0.010607, as for the rest of the part, and the
        // sides by sqrt(0.07^2 - 0.010607^2) = 0.069192, not 0.07 / sqrt(2) =
        // 0.0495.
        let (within, end) = (0.07, 0.015);
        let block = Solid::frustum([0., 5.], [3., 3.]);
        let core = block.side_core(within, end, 0.).unwrap();
        assert!((core.support(OUT) - (3. - 0.069_191_8)).abs() < 1e-6);
        assert!((core.support(DOWN) + end / 2f64.sqrt()).abs() < 1e-9);
        let taper = Solid::frustum([0., 20.], [3., 4.4]);
        let ball = Solid::new(&[
            Round {
                center: [0., 3.],
                radius: 3.,
                from: DOWN,
                to: OUT,
            },
            Round::sharp([3., 12.], OUT, UP),
        ]);
        for solid in [block, taper, ball] {
            for (within, end) in [(0.07, 0.015), (0.02, 0.01), (0.0101, 0.01)] {
                let core = solid.side_core(within, end, 0.).unwrap();
                let rest = solid.core(end, 0.).unwrap();
                for k in 0..=400 {
                    let angle = std::f64::consts::PI * (k as f64 / 400. - 0.5);
                    let n = [angle.cos().max(0.), angle.sin()];
                    // No point of the solid is farther from it than allowed,
                    // and it lies inside the core for the rest of the part.
                    let (gap, _) = core.separation(solid.support_point(n));
                    assert!(gap <= within * (1. + 1e-9), "{within} {end}: {gap}");
                    let (depth, _) = rest.separation(core.support_point(n));
                    assert!(depth <= 1e-9, "{within} {end}: {depth}");
                }
                let gain = solid.support(OUT) - core.support(OUT);
                assert!(gain >= within * 0.7, "{within} {end}: {gain}");
            }
        }
    }

    /// The signed distance against the least distance to a finely sampled
    /// boundary, inside and out.
    #[test]
    fn separation_is_the_distance_to_the_boundary() {
        let (center, shared) = barrel_corner(4., 40., 1.5, 6.).unwrap();
        let solid = Solid::new(&[
            Round {
                center: [center, 1.5],
                radius: 1.5,
                from: DOWN,
                to: shared,
            },
            Round {
                center: [-36., 6.],
                radius: 40.,
                from: shared,
                to: OUT,
            },
            Round::sharp([4., 6.], OUT, UP),
        ]);
        let mut boundary = vec![];
        for k in 0..=4000 {
            let x = k as f64 / 4000.;
            boundary.push([x * center, 0.]);
            boundary.push([x * 4., 6.]);
            // Both arcs, written out.
            let bottom = -std::f64::consts::FRAC_PI_2;
            let turn_at = shared[1].asin();
            let a = bottom + x * (turn_at - bottom);
            boundary.push([center + 1.5 * a.cos(), 1.5 + 1.5 * a.sin()]);
            let a = turn_at * (1. - x);
            boundary.push([-36. + 40. * a.cos(), 6. + 40. * a.sin()]);
        }
        for p in [
            [0., -2.],
            [3., 0.5],
            [4.2, -0.3],
            [6., 4.],
            [1., 3.],
            [3.9, 5.],
            [5., 7.],
            [2., 9.],
        ] {
            let near = boundary
                .iter()
                .map(|q| between(p, *q))
                .fold(f64::INFINITY, f64::min);
            let (signed, n) = solid.separation(p);
            assert!((signed.abs() - near).abs() < 2e-3, "{p:?}: {signed} {near}");
            assert!((dot(n, n) - 1.).abs() < 1e-12);
            let inside = p == [1., 3.] || p == [3.9, 5.] || p == [3., 0.5];
            assert_eq!(signed < 0., inside, "{p:?}");
        }
    }
}
