//! Conservative removal of a tool with any axis, fixed or turning, from
//! tri-dexel stock (docs/multi-axis.md, section 5, whose numbers are cited).
//!
//! The move is cut into pieces (`PoseMove::piece`). In a piece the tool is
//! read as a rigid body at the piece's middle axis whose point on the tool
//! axis, at a height of the reader's choice, runs its own chord; Lemma 2 says
//! how far, across the axis and along it, the true tool is from that body for
//! the window of heights around that point. The body grown by it (and a
//! numeric guard) holds the piece's true sweep, the body shrunk by it lies
//! inside. A convex body moved along a chord sweeps a convex set, so a line
//! meets it in one interval, which 5.6 gives in closed form.
//!
//! What a ray needs of that:
//!
//! - It is a prism, not a line. A point of its cross-section is off its
//!   centre line by at most `Cell::spread`, so the centre line against the
//!   body grown by it decides whether the prism is met at all. Where the four
//!   corner lines and the centre line all meet a convex body the prism's own
//!   bounds are far tighter: the whole cross-section is inside where all four
//!   corners are; and the largest `x` over the cross-section is at most twice
//!   the centre's less the least corner's, because it is a concave function
//!   of the place in the cross-section. A flat wall across the ray is then
//!   met where it is, not half a cell early.
//! - Only the part of the tool near the ray's own material matters, so the
//!   window is cut down to the heights the ray can see there. Its error
//!   across the axis falls with it.
//! - A ball has no orientation: only its centre's chord counts (5.5).
//! - A piece is halved for a ray only while its error is above
//!   `SweepOptions::axis_error_mm` and the halves can still move the ray's
//!   bounds, so the few rays at the edge of the cut pay for the accuracy.
//!
//! Then certain material loses every outer interval and possible material
//! every inner one, and the neck, shank and holder must miss possible
//! material in one grid, exactly as in `super::sweep`.
mod shown;
pub use shown::{Shown, ShownEnd, ShownLine, ShownSpan};

use super::{
    DexelDelta, DexelGrid, DexelStock, DexelSweepStats, Ray, RayChange, Spans, intersect,
    setup::SetupDelta,
    subtract,
    sweep::{Axis, Piece, Profile, assembly_contact, placed_curve},
};
use crate::{
    engagement::cover::Floor,
    kinematics::{PoseMove, PosePiece},
    motion::{AxisLaw, Curve, Motion, MoveKind, Vec3, WorkFrame},
    stock::{CancelSignal, Signal, SweepOptions, cancelled},
    tool::{CutterShape, PreparedAssembly, ProfilePiece, rotational::ProfileRegion, valid_id},
};
use std::f64::consts::FRAC_PI_2;

/// Numeric safety: a stretch of a profile of less height than this (mm) is a
/// face across the axis or the rounding where two stretches meet.
const NO_HEIGHT_MM: f64 = 1e-9;
/// Numeric safety: two directions of a profile nearer than this (rad) are one.
const SAME_DIRECTION: f64 = 1e-6;
/// Numeric safety: a stretch of a profile whose radius changes by less than
/// this per mm of height is a cylinder's.
const UPRIGHT: f64 = 1e-9;
/// Halvings of one piece of a move: a piece 2^-24 of another is far below
/// any path a machine runs.
const MAX_DEPTH: u32 = 24;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
/// `a + k b`.
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn hull(a: Option<[f64; 2]>, b: [f64; 2]) -> Option<[f64; 2]> {
    Some(a.map_or(b, |a| [a[0].min(b[0]), a[1].max(b[1])]))
}
/// Whether one of the sorted `spans` shares a stretch with `s`.
fn meets(spans: &[[f64; 2]], s: [f64; 2]) -> bool {
    spans.iter().any(|p| p[0] < s[1] && s[0] < p[1])
}
/// Add an interval to a sorted, disjoint list.
fn add(list: &mut Vec<[f64; 2]>, mut s: [f64; 2]) {
    if s[0] >= s[1] {
        return;
    }
    let from = list.iter().position(|p| p[1] >= s[0]).unwrap_or(list.len());
    let mut to = from;
    while to < list.len() && list[to][0] <= s[1] {
        s = [s[0].min(list[to][0]), s[1].max(list[to][1])];
        to += 1;
    }
    if from == to {
        list.insert(from, s);
    } else {
        list[from] = s;
        list.drain(from + 1..to);
    }
}
/// The length of `s` that no interval of a sorted, disjoint list covers.
fn uncovered(list: &[[f64; 2]], s: [f64; 2]) -> f64 {
    let covered: f64 = list
        .iter()
        .map(|p| (p[1].min(s[1]) - p[0].max(s[0])).max(0.))
        .sum();
    (s[1] - s[0]).max(0.) - covered
}
/// How much of the material `spans` within `s` no interval of `list` covers.
fn missing(spans: &[[f64; 2]], list: &[[f64; 2]], s: [f64; 2]) -> f64 {
    spans
        .iter()
        .map(|p| uncovered(list, [p[0].max(s[0]), p[1].min(s[1])]))
        .sum()
}
/// Add `s` less `hole`.
fn add_less(list: &mut Vec<[f64; 2]>, s: [f64; 2], hole: Option<[f64; 2]>) {
    match hole {
        Some(h) if h[0] < s[1] && s[0] < h[1] => {
            add(list, [s[0], h[0]]);
            add(list, [h[1], s[1]]);
        }
        _ => add(list, s),
    }
}

// ---------------------------------------------------------------------------
// 5.6: a line against a body moved along a chord.

/// Both roots of `a x^2 + 2 b x + c`, not a number where there is none; the
/// second alone when the square term vanishes.
fn roots(a: f64, b: f64, c: f64) -> [f64; 2] {
    let square = b * b - a * c;
    // A double root's own rounding.
    let square = if square < 0. && square > -1e-13 * (b * b).max((a * c).abs()) {
        0.
    } else {
        square
    };
    let q = -(b + square.sqrt().copysign(b));
    [q / a, c / q]
}

/// A piece of the move: where the tool's axis is at its two ends, the axis
/// the body is read at, and the bounds of the truth around it.
#[derive(Clone, Copy, Debug)]
struct Node {
    tip: [Vec3; 2],
    axis: [Vec3; 2],
    k: Vec3,
    tip_error: f64,
    bow: f64,
    /// Sine, and one less the cosine, of the largest angle from `k`.
    sin: f64,
    versine: f64,
}
impl Node {
    fn new(p: &PosePiece) -> Self {
        let angle = p.axis_error_rad.min(FRAC_PI_2);
        let half = metallic::sin(angle / 2.);
        Self {
            tip: [p.start.tip, p.end.tip],
            axis: [p.start.axis, p.end.axis],
            k: p.axis,
            tip_error: p.tip_error_mm,
            bow: p.axis_bow,
            sin: metallic::sin(angle),
            versine: 2. * half * half,
        }
    }
    /// How far the point of the tool axis at `height` is from its chord (5.2).
    fn chord_error(&self, height: f64) -> f64 {
        self.tip_error + height.abs() * self.bow
    }
}

/// A straight piece of a body's outline between two heights, its radius
/// linear in the height.
#[derive(Clone, Copy, Debug)]
struct Cone {
    h: [f64; 2],
    r: [f64; 2],
    slope: f64,
}
impl Cone {
    fn new(h: [f64; 2], r: [f64; 2]) -> Self {
        Self {
            h,
            r,
            slope: (r[1] - r[0]) / (h[1] - h[0]),
        }
    }
    fn at(&self, h: f64) -> f64 {
        self.r[0] + self.slope * (h - self.h[0])
    }
    /// The same line over other heights, where its radius is not negative.
    fn over(&self, h: [f64; 2]) -> Option<Self> {
        let mut h = h;
        if h[0] >= h[1] {
            return None;
        }
        let r = h.map(|h| self.at(h));
        if r[0] < 0. && r[1] < 0. {
            return None;
        }
        let zero = self.h[0] - self.r[0] / self.slope;
        if r[0] < 0. {
            h[0] = zero.clamp(h[0], h[1]);
        } else if r[1] < 0. {
            h[1] = zero.clamp(h[0], h[1]);
        }
        (h[0] < h[1]).then(|| Self {
            h,
            r: h.map(|h| self.at(h).max(0.)),
            slope: self.slope,
        })
    }
    fn moved(&self, up: f64, out: f64) -> Self {
        Self {
            h: self.h.map(|h| h + up),
            r: self.r.map(|r| r + out),
            slope: self.slope,
        }
    }
}

/// A body at a fixed axis `k` whose axis point at `height` runs a chord, as
/// the rays of one grid (its own axis, then its two cross axes) see it.
struct Slide {
    grid: [usize; 3],
    height: f64,
    base: Vec3,
    /// The chord's direction and length; both zero for a body that stands.
    dir: Vec3,
    len: f64,
    k: Vec3,
    /// The ray's and the chord's parts along `k`, and across it.
    beta: f64,
    gamma: f64,
    e: Vec3,
    d: Vec3,
    ee: f64,
    ed: f64,
    dd: f64,
}
/// One line of the grid, relative to a slide's base.
struct Line {
    q: Vec3,
    alpha: f64,
    p: Vec3,
    pe: f64,
    pd: f64,
    pp: f64,
}
impl Slide {
    /// A chord shorter than `still` is one the guard already holds.
    fn new(node: &Node, height: f64, grid: [usize; 3], still: f64) -> Self {
        let ends = [0, 1].map(|i| along(node.tip[i], node.axis[i], height));
        Self::between(ends, height, node.k, grid, still)
    }
    fn between(ends: [Vec3; 2], height: f64, k: Vec3, grid: [usize; 3], still: f64) -> Self {
        let d = along(ends[1], ends[0], -1.);
        let length = dot(d, d).sqrt();
        let (dir, len) = if length > still {
            (d.map(|v| v / length), length)
        } else {
            ([0.; 3], 0.)
        };
        let mut e = [0.; 3];
        e[grid[0]] = 1.;
        let (beta, gamma) = (k[grid[0]], dot(dir, k));
        let (e, d) = (along(e, k, -beta), along(dir, k, -gamma));
        Self {
            grid,
            height,
            base: ends[0],
            dir,
            len,
            k,
            beta,
            gamma,
            ee: dot(e, e),
            ed: dot(e, d),
            dd: dot(d, d),
            e,
            d,
        }
    }
    /// The body standing at the start or the end of its chord.
    fn standing(&self, end: bool) -> Self {
        let at = along(self.base, self.dir, if end { self.len } else { 0. });
        Self::between([at, at], self.height, self.k, self.grid, 0.)
    }
    fn line(&self, c: [f64; 2]) -> Line {
        let [_, u, v] = self.grid;
        let mut q = [0.; 3];
        q[u] = c[0] - self.base[u];
        q[v] = c[1] - self.base[v];
        let alpha = dot(q, self.k);
        let p = along(q, self.k, -alpha);
        Line {
            q,
            alpha,
            pe: dot(p, self.e),
            pd: dot(p, self.d),
            pp: dot(p, p),
            p,
        }
    }

    /// Where a line is in the sweep of a frustum (heights and radii of
    /// `cone`, heights relative to the sliding point), by 5.6. The parameter
    /// along the chord is a length here, so every coefficient is of order
    /// one or a tool's size.
    ///
    /// The ends are the least and greatest candidate that is a point of the
    /// frustum to within `slack` at the place on the chord it names. A caller
    /// that wants an outer bound grows the frustum by at least four times the
    /// slack: whatever rounding does to a candidate is then inside what was
    /// added. One that wants an inner bound shrinks it by as much: every end
    /// kept is then a true point of the sweep, and so is all between them.
    fn cone(&self, l: &Line, cone: &Cone, slack: f64) -> Option<[f64; 2]> {
        let (h, m) = (cone.h, cone.slope);
        let radius = cone.r[0] - m * h[0];
        let (beta, gamma, len) = (self.beta, self.gamma, self.len);
        let w = radius + m * l.alpha;
        let a11 = self.ee - m * m * beta * beta;
        let a12 = -self.ed + m * m * beta * gamma;
        let a22 = self.dd - m * m * gamma * gamma;
        let b1 = l.pe - m * beta * w;
        let b2 = -l.pd + m * gamma * w;
        let c0 = l.pp - w * w;
        let edge = 1e-9 * (1. + len);
        let mut out = [f64::INFINITY, f64::NEG_INFINITY];
        // A candidate that is not a number passes no comparison.
        let mut take = |x: f64, s: f64| {
            if (x < out[0] || x > out[1]) && s >= -edge && s <= len + edge {
                let s = s.clamp(0., len);
                let height = l.alpha + beta * x - gamma * s;
                if height >= h[0] - slack && height <= h[1] + slack {
                    let reach = radius + m * height.clamp(h[0], h[1]) + slack;
                    let p: Vec3 = std::array::from_fn(|i| l.p[i] + x * self.e[i] - s * self.d[i]);
                    if reach >= 0. && dot(p, p) <= reach * reach {
                        out = [out[0].min(x), out[1].max(x)];
                    }
                }
            }
        };
        // The conic on the chord's two ends.
        for x in roots(a11, b1, c0) {
            take(x, 0.);
        }
        if len > 0. {
            for x in roots(a11, a12 * len + b1, (a22 * len + 2. * b2) * len + c0) {
                take(x, len);
            }
            // The conic where its tangent is along the chord. Where its
            // square term is this small the conic does not bend between the
            // chord's ends by more than the slack, and the ends decide.
            let still = slack / len;
            let bends = (1e-14 * (self.dd + m * m * gamma * gamma)).max(still * still);
            if a22.abs() > bends {
                for x in roots(
                    a11 * a22 - a12 * a12,
                    b1 * a22 - a12 * b2,
                    c0 * a22 - b2 * b2,
                ) {
                    take(x, -(a12 * x + b2) / a22);
                }
            }
        }
        // The conic, and the chord's ends, at the frustum's two heights. No
        // point of the frustum is further along the ray than this.
        let far = 2. * (h[0].abs().max(h[1].abs()) + cone.r[0].max(cone.r[1]) + slack + len);
        for face in h {
            let kappa = face - l.alpha;
            take(kappa / beta, 0.);
            if len > 0. {
                take((kappa + gamma * len) / beta, len);
            }
            // The line of that height in the plane of ray and chord, by the
            // coordinate it runs along.
            if beta.abs() >= gamma.abs() {
                let (p, q) = (gamma / beta, kappa / beta);
                if q.abs() <= far {
                    for s in roots(
                        (a11 * p + 2. * a12) * p + a22,
                        (a11 * q + b1) * p + a12 * q + b2,
                        (a11 * q + 2. * b1) * q + c0,
                    ) {
                        take(p * s + q, s);
                    }
                }
            } else {
                let (p, q) = (beta / gamma, -kappa / gamma);
                if q.abs() <= far {
                    for x in roots(
                        (a22 * p + 2. * a12) * p + a11,
                        (a22 * q + b2) * p + a12 * q + b1,
                        (a22 * q + 2. * b2) * q + c0,
                    ) {
                        take(x, p * x + q);
                    }
                }
            }
        }
        (out[0] <= out[1]).then_some(out)
    }

    /// Where a line is in the sweep of a ball centred on the sliding point:
    /// the capsule. The slack is as for `cone`.
    fn ball(&self, l: &Line, radius: f64, slack: f64) -> Option<[f64; 2]> {
        if radius <= 0. {
            return None;
        }
        let a = self.grid[0];
        let (foot, toward) = (dot(l.q, self.dir), self.dir[a]);
        let reach = (radius + slack) * (radius + slack);
        let mut out = [f64::INFINITY, f64::NEG_INFINITY];
        let mut take = |x: f64| {
            if x < out[0] || x > out[1] {
                let s = (foot + x * toward).clamp(0., self.len);
                let mut p = along(l.q, self.dir, -s);
                p[a] += x;
                if dot(p, p) <= reach {
                    out = [out[0].min(x), out[1].max(x)];
                }
            }
        };
        for s in [0., self.len] {
            let p = along(l.q, self.dir, -s);
            for x in roots(1., p[a], dot(p, p) - radius * radius) {
                take(x);
            }
        }
        let p = along(l.q, self.dir, -foot);
        let across: f64 = (0..3)
            .filter(|k| *k != a)
            .map(|k| self.dir[k] * self.dir[k])
            .sum();
        for x in roots(across, p[a], dot(p, p) - radius * radius) {
            take(x);
        }
        (out[0] <= out[1]).then_some(out)
    }
}

// ---------------------------------------------------------------------------
// The tool as convex bodies.

/// A convex solid of revolution: frusta that widen from the tip, a cylinder
/// at the widest, frusta that narrow.
#[derive(Clone, Debug)]
struct Solid {
    lower: Vec<Cone>,
    upper: Vec<Cone>,
    ends: [f64; 2],
    widest: [f64; 2],
    radius: f64,
}
impl Solid {
    fn cylinder(h: [f64; 2], radius: f64) -> Self {
        Self {
            lower: vec![],
            upper: vec![],
            ends: h,
            widest: h,
            radius,
        }
    }
    /// From an outline's `(r, h)` points, tip upward. None: it has no height.
    fn new(points: &[[f64; 2]], outside: bool) -> Option<Self> {
        let mut cones = vec![];
        for w in points.windows(2) {
            let (h, mut r) = ([w[0][1], w[1][1]], [w[0][0], w[1][0]]);
            if h[1] - h[0] <= NO_HEIGHT_MM {
                continue;
            }
            if (r[1] - r[0]).abs() <= UPRIGHT * (h[1] - h[0]) {
                // Upright up to its rounding, taken to the safe side.
                let (low, high) = (r[0].min(r[1]), r[0].max(r[1]));
                r = [if outside { high } else { low }; 2];
            }
            cones.push(Cone::new(h, r));
        }
        let ends = [cones.first()?.h[0], cones.last()?.h[1]];
        let radius = cones.iter().map(|c| c.r[0].max(c.r[1])).fold(0., f64::max);
        let part = |narrows: bool| -> Vec<Cone> {
            cones
                .iter()
                .filter(|c| if narrows { c.slope < 0. } else { c.slope > 0. })
                .copied()
                .collect()
        };
        let (lower, upper) = (part(false), part(true));
        Some(Self {
            widest: [
                lower.last().map_or(ends[0], |c| c.h[1]),
                upper.first().map_or(ends[1], |c| c.h[0]),
            ],
            lower,
            upper,
            ends,
            radius,
        })
    }
    /// The largest radius over the heights `w`, which the solid has.
    fn wide(&self, w: [f64; 2]) -> f64 {
        let at = |cones: &[Cone], h: f64| {
            cones
                .iter()
                .find(|c| h <= c.h[1])
                .or(cones.last())
                .map_or(self.radius, |c| c.at(h))
        };
        if w[1] < self.widest[0] {
            at(&self.lower, w[1])
        } else if w[0] > self.widest[1] {
            at(&self.upper, w[0])
        } else {
            self.radius
        }
    }
    fn clip(&self, w: [f64; 2]) -> Option<[f64; 2]> {
        let w = [w[0].max(self.ends[0]), w[1].min(self.ends[1])];
        (w[0] <= w[1]).then_some(w)
    }
    /// A line against the cylinder around the window `w` of the solid, grown
    /// by `by` (across the axis, along it).
    fn around(
        &self,
        s: &Slide,
        l: &Line,
        w: [f64; 2],
        by: [f64; 2],
        slack: f64,
    ) -> Option<[f64; 2]> {
        let w = self.clip(w)?;
        let radius = self.wide(w) + by[0];
        let h = [w[0] - by[1] - s.height, w[1] + by[1] - s.height];
        s.cone(
            l,
            &Cone {
                h,
                r: [radius; 2],
                slope: 0.,
            },
            slack,
        )
    }
    /// A line against the window `w` of the solid grown by `by` (across the
    /// axis, along it): the part that widens moved down, the part that
    /// narrows moved up, the widest section between them.
    fn grown(
        &self,
        s: &Slide,
        l: &Line,
        w: [f64; 2],
        by: [f64; 2],
        slack: f64,
    ) -> Option<[f64; 2]> {
        let w = self.clip(w)?;
        let mut out = self.widest_grown(s, l, w, by, slack);
        for (cones, up) in [(&self.lower, -by[1]), (&self.upper, by[1])] {
            for c in cones {
                let h = [c.h[0].max(w[0]), c.h[1].min(w[1])];
                if h[0] < h[1]
                    && let Some(c) = c.over(h)
                    && let Some(x) = s.cone(l, &c.moved(up - s.height, by[0]), slack)
                {
                    out = hull(out, x);
                }
            }
        }
        out
    }
    fn widest_grown(
        &self,
        s: &Slide,
        l: &Line,
        w: [f64; 2],
        by: [f64; 2],
        slack: f64,
    ) -> Option<[f64; 2]> {
        let at = self.widest.map(|h| h.clamp(w[0], w[1]));
        self.around(s, l, at, by, slack)
    }
    /// A line against the solid shrunk by `by`, within the heights `w` around
    /// the sliding point: the parts moved toward each other. None also where
    /// so much is taken off that they pass each other.
    fn shrunk(
        &self,
        s: &Slide,
        l: &Line,
        w: [f64; 2],
        by: [f64; 2],
        slack: f64,
    ) -> Option<[f64; 2]> {
        let within = [
            (self.ends[0] + by[1]).max(w[0]),
            (self.ends[1] - by[1]).min(w[1]),
        ];
        let middle = [self.widest[0] + by[1], self.widest[1] - by[1]];
        if !self.lower.is_empty() && !self.upper.is_empty() && middle[0] > middle[1] {
            return None;
        }
        let mut out = None;
        let mut piece = |c: Cone| {
            let h = [c.h[0].max(within[0]), c.h[1].min(within[1])];
            if let Some(c) = c.over(h)
                && let Some(x) = s.cone(l, &c.moved(-s.height, 0.), slack)
            {
                out = hull(out, x);
            }
        };
        if middle[0] < middle[1] {
            piece(Cone {
                h: middle,
                r: [self.radius - by[0]; 2],
                slope: 0.,
            });
        }
        for (cones, up) in [(&self.lower, by[1]), (&self.upper, -by[1])] {
            for c in cones {
                piece(c.moved(up, -by[0]));
            }
        }
        out
    }
}

/// The open middle of a ring of inserts, over the ring's heights.
#[derive(Clone, Debug)]
struct Hole {
    /// The ring's inner outline: inside it nothing cuts.
    bore: Cone,
    /// A line through the ring's own section: whatever crosses it is cut.
    through: Cone,
    /// How much of the section lies outside `through`.
    room: Room,
}
#[derive(Clone, Copy, Debug)]
enum Room {
    /// Linear between the widths at the ring's two ends.
    Straight([f64; 2]),
    /// Outside the centre of a circle at this height, of this radius.
    Round { height: f64, radius: f64 },
}
impl Hole {
    /// The heights at which `need` of the ring's section is outside the line
    /// `through`.
    fn heights(&self, need: f64) -> Option<[f64; 2]> {
        let h = self.through.h;
        match self.room {
            Room::Straight(width) => {
                let width = Cone::new(h, width);
                if width.slope == 0. {
                    return (width.r[0] >= need).then_some(h);
                }
                let at = h[0] + (need - width.r[0]) / width.slope;
                let h = if width.slope > 0. {
                    [h[0].max(at), h[1]]
                } else {
                    [h[0], h[1].min(at)]
                };
                (h[0] < h[1]).then_some(h)
            }
            Room::Round { height, radius } => {
                let half = ((radius - need) * (radius + need)).max(0.).sqrt();
                let h = [h[0].max(height - half), h[1].min(height + half)];
                (h[0] < h[1]).then_some(h)
            }
        }
    }
    /// Where a line is inside `cone` at both ends of the slide, and so all
    /// along it.
    fn both_ends(s: &Slide, c: [f64; 2], cone: Option<Cone>, slack: f64) -> Option<[f64; 2]> {
        let cone = cone?.moved(-s.height, 0.);
        let mut out = [f64::NEG_INFINITY, f64::INFINITY];
        for end in [false, true] {
            let s = s.standing(end);
            let x = s.cone(&s.line(c), &cone, slack)?;
            let base = s.base[s.grid[0]];
            out = [out[0].max(x[0] + base), out[1].min(x[1] + base)];
        }
        (out[0] < out[1]).then_some(out)
    }
}

#[derive(Clone, Debug)]
enum Form {
    /// A ball on the tool axis, at the body's height: a radius it certainly
    /// has, and one that holds it.
    Ball { radius: [f64; 2] },
    /// A solid that holds the part, and one inside the cutting part (none for
    /// a part that does not cut).
    Turned { outer: Solid, inner: Option<Solid> },
}
/// A convex part of the assembly.
#[derive(Clone, Debug)]
struct Body {
    form: Form,
    hole: Option<Hole>,
    /// The heights it is read over.
    heights: [f64; 2],
    /// Whether its lower and upper end is a face of the tool, rather than a
    /// place where its next part begins.
    faces: [bool; 2],
}

/// One ray's cross-section.
#[derive(Clone, Copy)]
struct Cell {
    /// The ray's axis and its two cross axes.
    grid: [usize; 3],
    center: [f64; 2],
    half: [f64; 2],
    diagonal: f64,
}
impl Cell {
    /// How far, at most, a point of the cross-section is from its centre
    /// across the direction `k`, and along it.
    fn spread(&self, k: Vec3) -> [f64; 2] {
        let [_, u, v] = self.grid;
        let (p, q) = ((self.half[0] * k[u]).abs(), (self.half[1] * k[v]).abs());
        [
            (self.diagonal * self.diagonal - (p - q) * (p - q))
                .max(0.)
                .sqrt(),
            p + q,
        ]
    }
    fn corners(&self) -> [[f64; 2]; 4] {
        let ([x, y], [p, q]) = (self.center, self.half);
        [
            [x - p, y - q],
            [x + p, y - q],
            [x + p, y + q],
            [x - p, y + q],
        ]
    }
}

/// A body in a piece of the move, for a window of its heights.
struct Seen {
    slide: Slide,
    /// The truth is within this of the slide, across the axis and along it:
    /// Lemma 2, point by point. A point `u` along the axis from the sliding
    /// one is `u cos` of the angle along the other axis, so along it the
    /// window's own height adds its versine.
    error: [f64; 2],
    half: f64,
}

/// Numeric growth: every bound is grown or shrunk by the guard, and a
/// candidate of `Slide::cone` may be off by the slack, a quarter of it.
#[derive(Clone, Copy)]
struct Guard {
    mm: f64,
    slack: f64,
}
impl Guard {
    fn new(mm: f64) -> Self {
        Self { mm, slack: mm / 4. }
    }
}

impl Body {
    fn turned(outer: Solid, inner: Option<Solid>, faces: [bool; 2]) -> Self {
        Self {
            heights: outer.ends,
            form: Form::Turned { outer, inner },
            hole: None,
            faces,
        }
    }
    /// A frustum that does not cut.
    fn part(piece: &Piece) -> Option<Self> {
        let points = [0, 1].map(|i| [piece.r[i], piece.h[i]]);
        Some(Self::turned(Solid::new(&points, true)?, None, [true; 2]))
    }
    fn reach(&self) -> f64 {
        match &self.form {
            Form::Ball { radius } => radius[1],
            Form::Turned { outer, .. } => outer.radius,
        }
    }
    fn seen(&self, n: &Node, w: [f64; 2], cell: &Cell, guard: Guard) -> Seen {
        let (height, half) = ((w[0] + w[1]) / 2., (w[1] - w[0]) / 2.);
        let e = n.chord_error(height);
        Seen {
            slide: Slide::new(n, height, cell.grid, guard.slack / 4.),
            error: [
                e + half * n.sin,
                e + self.reach() * n.sin + half * n.versine,
            ],
            half,
        }
    }
    /// What the error of a window costs: across the axis always, along it
    /// where the window holds a face of the tool or a sloping part. A ball
    /// has only its centre's.
    fn cost(&self, seen: &Seen, w: [f64; 2]) -> f64 {
        let Form::Turned { outer, .. } = &self.form else {
            return seen.error[0];
        };
        let low = w[0] <= outer.widest[0] && (self.faces[0] || !outer.lower.is_empty());
        let high = w[1] >= outer.widest[1] && (self.faces[1] || !outer.upper.is_empty());
        seen.error[0] + if low || high { seen.error[1] } else { 0. }
    }
    /// The body, grown by its error, the guard and `spread`, against one line.
    /// `roughly`: the cylinder around the window instead of its outline.
    fn outer(
        &self,
        seen: &Seen,
        w: [f64; 2],
        c: [f64; 2],
        spread: [f64; 2],
        roughly: bool,
        guard: Guard,
    ) -> Option<[f64; 2]> {
        let s = &seen.slide;
        let l = s.line(c);
        let by = [0, 1].map(|i| seen.error[i] + guard.mm + spread[i]);
        let x = match &self.form {
            Form::Ball { radius } => s.ball(&l, radius[1] + by[0], guard.slack),
            Form::Turned { outer, .. } if roughly => outer.around(s, &l, w, by, guard.slack),
            Form::Turned { outer, .. } => outer.grown(s, &l, w, by, guard.slack),
        }?;
        let base = s.base[s.grid[0]];
        Some([x[0] + base, x[1] + base])
    }
    /// Whether the cylinder around the body is the body.
    fn plain(&self) -> bool {
        match &self.form {
            Form::Ball { .. } => true,
            Form::Turned { outer, .. } => outer.lower.is_empty() && outer.upper.is_empty(),
        }
    }
    /// Where the whole cross-section is inside the body shrunk by its error
    /// and the guard; less, for a ring, where it may stay in the open middle.
    fn inner(
        &self,
        seen: &Seen,
        n: &Node,
        w: [f64; 2],
        cell: &Cell,
        guard: Guard,
        found: &mut Vec<[f64; 2]>,
    ) {
        let s = &seen.slide;
        let spread = cell.spread(n.k);
        let mut out = [f64::NEG_INFINITY, f64::INFINITY];
        let mut hole = None;
        match &self.form {
            Form::Ball { radius } => {
                let radius = radius[0] - seen.error[0] - guard.mm;
                for c in cell.corners() {
                    let Some(x) = s.ball(&s.line(c), radius, guard.slack) else {
                        return;
                    };
                    out = [out[0].max(x[0]), out[1].min(x[1])];
                }
            }
            Form::Turned { inner: None, .. } => return,
            Form::Turned {
                inner: Some(inner), ..
            } => {
                // The corners reach a little beyond the centre line's window.
                let mut w = [w[0] - spread[1], w[1] + spread[1]];
                let mut by = [
                    seen.error[0] + spread[1] * n.sin + guard.mm,
                    seen.error[1] + spread[1] * n.versine + guard.mm,
                ];
                if let Some(h) = &self.hole {
                    // A point the ring passes over is cut when it is outside
                    // the line through the ring's section at either end: it
                    // crosses that line on the way, at some height the ring
                    // has there.
                    let climb = s.gamma.abs() * s.len;
                    by[0] += climb * n.sin;
                    by[1] += climb * n.versine;
                    let m = h.through.slope.abs();
                    let error = by[0] + m * by[1];
                    let Some(room) = h.heights(2. * error) else {
                        return;
                    };
                    by[1] += climb;
                    w = [w[0].max(room[0] + by[1]), w[1].min(room[1] - by[1])];
                    let grown = [h.through.h[0] - spread[1], h.through.h[1] + spread[1]];
                    hole = Hole::both_ends(
                        s,
                        cell.center,
                        h.through
                            .moved(0., error + spread[0] + m * spread[1])
                            .over(grown),
                        guard.slack,
                    );
                }
                if w[0] >= w[1] {
                    return;
                }
                for c in cell.corners() {
                    let Some(x) = inner.shrunk(s, &s.line(c), w, by, guard.slack) else {
                        return;
                    };
                    out = [out[0].max(x[0]), out[1].min(x[1])];
                }
            }
        }
        let base = s.base[s.grid[0]];
        add_less(found, [out[0] + base, out[1] + base], hole);
    }
    /// Where the whole cross-section certainly stays in the open middle of a
    /// ring.
    fn spared(&self, seen: &Seen, n: &Node, cell: &Cell, guard: Guard) -> Option<[f64; 2]> {
        let hole = self.hole.as_ref()?;
        let spread = cell.spread(n.k);
        let by = [0, 1].map(|i| seen.error[i] + guard.mm + spread[i]);
        let bore = hole
            .bore
            .moved(0., -(by[0] + hole.bore.slope.abs() * by[1]));
        let more = by[1] + seen.slide.gamma.abs() * seen.slide.len;
        Hole::both_ends(
            &seen.slide,
            cell.center,
            bore.over([bore.h[0] - more, bore.h[1] + more]),
            guard.slack,
        )
    }
}

/// A stretch of a cutter's outline.
#[derive(Clone, Copy)]
enum Stretch {
    /// Centre `(r, h)`, radius, and the angles of its outward normal above
    /// the plane across the axis.
    Arc {
        center: [f64; 2],
        radius: f64,
        turn: [f64; 2],
    },
    Straight {
        from: [f64; 2],
        to: [f64; 2],
    },
}
impl Stretch {
    fn arc(center: [f64; 2], radius: f64, normal_h: [f64; 2]) -> Option<Self> {
        let turn = normal_h.map(|n| metallic::asin(n.clamp(-1., 1.)));
        (radius > NO_HEIGHT_MM && turn[0] < turn[1]).then_some(Self::Arc {
            center,
            radius,
            turn,
        })
    }
    fn straight(from: [f64; 2], to: [f64; 2]) -> Option<Self> {
        (to[1] - from[1] > NO_HEIGHT_MM).then_some(Self::Straight { from, to })
    }
    /// The angles of the outward normal at its two ends.
    fn turn(&self) -> [f64; 2] {
        match *self {
            Self::Arc { turn, .. } => turn,
            Self::Straight { from, to } => [metallic::atan2(from[0] - to[0], to[1] - from[1]); 2],
        }
    }
    fn heights(&self) -> [f64; 2] {
        match *self {
            Self::Arc {
                center,
                radius,
                turn,
            } => turn.map(|t| center[1] + radius * metallic::sin(t)),
            Self::Straight { from, to } => [from[1], to[1]],
        }
    }
    /// The straight pieces that hold it (`outside`) or that it holds, within
    /// `error` of it.
    fn points(&self, error: f64, outside: bool, out: &mut Vec<[f64; 2]>) {
        let (center, radius, turn) = match *self {
            Self::Straight { from, to } => {
                out.extend([from, to]);
                return;
            }
            Self::Arc {
                center,
                radius,
                turn,
            } => (center, radius, turn),
        };
        let at = |t: f64, scale: f64| {
            let (sin, cos) = metallic::sincos(t);
            [
                center[0] + radius * scale * cos,
                center[1] + radius * scale * sin,
            ]
        };
        // The sagitta of a chord that turns by 2 t is r (1 - cos t).
        let widest = 2. * metallic::asin((error / (2. * radius)).min(0.25).sqrt());
        let mut run = |from: f64, to: f64| {
            if from >= to {
                out.push(at(to, 1.));
                return;
            }
            let count = ((to - from) / (2. * widest)).ceil().max(1.) as usize;
            let step = (to - from) / count as f64;
            out.push(at(from, 1.));
            for i in 0..count {
                if outside {
                    // Where the tangents at the two ends of the step meet.
                    out.push(at(
                        from + (i as f64 + 0.5) * step,
                        1. / metallic::cos(step / 2.),
                    ));
                } else if i + 1 < count {
                    out.push(at(from + (i + 1) as f64 * step, 1.));
                }
            }
            out.push(at(to, 1.));
        };
        if turn[0] < 0. && turn[1] > 0. {
            // The widest section gets a piece of its own, so what is taken
            // off along the axis has a cylinder to come out of.
            let half = if outside {
                0.
            } else {
                widest.min(-turn[0]).min(turn[1])
            };
            run(turn[0], -half);
            run(half, turn[1]);
        } else {
            run(turn[0], turn[1]);
        }
    }
}

/// The solid of a convex outline, held (`outside`) or holding.
fn solid(outline: &[Stretch], error: f64, outside: bool) -> Option<Solid> {
    let mut points = vec![];
    for s in outline {
        s.points(error, outside, &mut points);
    }
    Solid::new(&points, outside)
}

/// The ball an outline begins with, when all of it lies inside the solid: its
/// height, a radius it certainly has and the one that holds it.
fn tip_ball(outline: &[Stretch], ends: [f64; 2]) -> Option<(f64, [f64; 2])> {
    let Some(&Stretch::Arc { center, radius, .. }) = outline.first() else {
        return None;
    };
    if center[0].abs() > NO_HEIGHT_MM {
        return None;
    }
    let height = center[1];
    let mut inside = radius.min(height - ends[0]).min(ends[1] - height);
    for s in &outline[1..] {
        inside = inside.min(match *s {
            Stretch::Arc {
                center: c,
                radius: r,
                ..
            } => r - metallic::hypot(c[0], c[1] - height),
            Stretch::Straight { from, to } => {
                let slope = (to[0] - from[0]) / (to[1] - from[1]);
                (from[0] + slope * (height - from[1])) / (1. + slope * slope).sqrt()
            }
        });
    }
    // Tangent stretches meet the ball at its own radius, up to rounding.
    (inside >= radius - NO_HEIGHT_MM * (1. + radius)).then_some((height, [inside, radius]))
}

/// A solid cutter's outline, from the tip up over its cutting length and
/// `open` more.
fn cutter_outline(tool: &PreparedAssembly, open: f64) -> Result<Vec<Stretch>, String> {
    let cutter = tool.cutter();
    let mut outline: Vec<Stretch> = cutter
        .profile_pieces()
        .into_iter()
        .filter_map(|piece| match piece {
            ProfilePiece::Arc {
                center,
                radius,
                normal_h,
            } => Stretch::arc(center, radius, normal_h),
            ProfilePiece::Cone { from, to } => Stretch::straight(from, to),
        })
        .collect();
    let id = &cutter.definition().id;
    let top = cutter.definition().cutting_length_mm;
    let mut end = 0.;
    for s in &outline {
        let h = s.heights();
        if (h[0] - end).abs() > SAME_DIRECTION * (1. + top) {
            return Err(format!(
                "cutter {id}: its profile has a gap at height {end:.6} mm"
            ));
        }
        end = h[1];
    }
    if outline.is_empty() || (end - top).abs() > SAME_DIRECTION * (1. + top) {
        return Err(format!(
            "cutter {id}: its profile ends at height {end:.6} mm, not its cutting length {top:.6} mm"
        ));
    }
    if outline
        .windows(2)
        .any(|w| w[1].turn()[0] < w[0].turn()[1] - SAME_DIRECTION)
    {
        return Err(format!(
            "cutter {id}: the stock sweep takes convex cutting profiles only"
        ));
    }
    if open > 0. {
        let radius = cutter.radius_at(top).map_or(0., |s| s.radius_mm);
        outline.extend(Stretch::straight([radius, top], [radius, top + open]));
    }
    Ok(outline)
}

/// The cutting part, curved stretches within `error`. `open`: how far over
/// it nothing stands, so that a cut leaves its footprint empty there too.
fn cutting_bodies(tool: &PreparedAssembly, error: f64, open: f64) -> Result<Vec<Body>, String> {
    let cutter = tool.cutter();
    if let Some(geometry) = cutter.indexable() {
        return geometry
            .cutting()
            .definition()
            .regions
            .iter()
            .map(|region| ring_body(region, error))
            .collect();
    }
    let top = cutter.definition().cutting_length_mm;
    let outline = cutter_outline(tool, open)?;
    let inner = solid(&outline, error, false);
    let Some((height, radius)) = tip_ball(&outline, [0., top + open]) else {
        let outer = solid(&outline, error, true).ok_or("a cutter without height")?;
        return Ok(vec![Body::turned(outer, inner, [true; 2])]);
    };
    let mut bodies = vec![Body {
        form: Form::Ball { radius },
        hole: None,
        heights: [height; 2],
        faces: [false; 2],
    }];
    if let Some(outer) = solid(&outline[1..], error, true) {
        // Its lower end is where the ball's outline ends: not a face.
        bodies.push(Body::turned(outer, inner, [false, true]));
    }
    Ok(bodies)
}

/// One region of an indexable cutter's cutting profile.
fn ring_body(region: &ProfileRegion, error: f64) -> Result<Body, String> {
    let (outline, hole) = match *region {
        ProfileRegion::AnnularFrustum {
            z_mm: z,
            inner_radius_mm: inner,
            outer_radius_mm: outer,
        } => {
            let bore = Cone::new(z, inner);
            (
                Stretch::straight([outer[0], z[0]], [outer[1], z[1]]),
                (inner != [0.; 2]).then(|| Hole {
                    bore,
                    through: bore,
                    room: Room::Straight([outer[0] - inner[0], outer[1] - inner[1]]),
                }),
            )
        }
        ProfileRegion::CircularRing {
            center_rz_mm: [r, height],
            radius_mm: radius,
            z_mm: z,
        } => {
            let z = [z[0].max(height - radius), z[1].min(height + radius)];
            (
                Stretch::arc([r, height], radius, z.map(|z| (z - height) / radius)),
                Some(Hole {
                    bore: Cone::new(z, [r - radius; 2]),
                    through: Cone::new(z, [r; 2]),
                    room: Room::Round { height, radius },
                }),
            )
        }
    };
    let outline = [outline.ok_or("an insert profile region without height")?];
    let outer = solid(&outline, error, true).ok_or("an insert profile region without height")?;
    Ok(Body {
        hole,
        ..Body::turned(outer, solid(&outline, error, false), [true; 2])
    })
}

/// The parts that do not cut.
fn assembly_bodies(pieces: &[Piece]) -> Vec<Body> {
    pieces.iter().filter_map(Body::part).collect()
}

// ---------------------------------------------------------------------------
// Pieces of the move, made as rays ask for them.

struct Pieces<'a> {
    pose: &'a PoseMove,
    fraction: f64,
    /// For each of the move's first pieces, its halves, quarters, ... in heap
    /// order (the piece itself at 1, the halves of `n` at `2n` and `2n + 1`).
    held: Vec<Vec<Option<Node>>>,
    depth: u32,
}
impl<'a> Pieces<'a> {
    /// As many first pieces as keep a curved path within `chord_error_mm`,
    /// or a turning tool's bodies grown by no more than a part of their own
    /// width, so that a first look rejects most rays.
    fn new(
        pose: &'a PoseMove,
        fraction: f64,
        bodies: &[Body],
        options: SweepOptions,
    ) -> Result<Self, String> {
        let whole = pose.piece(0., fraction)?;
        let count: f64 = if pose.fixed_axis() {
            (whole.tip_error_mm / options.chord_error_mm).sqrt()
        } else {
            let turn = 2. * whole.axis_error_rad;
            bodies.iter().fold(2. * turn, |count, b| {
                let (height, reach) = (b.heights[0].abs().max(b.heights[1].abs()), b.reach());
                count
                    .max((b.heights[1] - b.heights[0]) * turn / reach)
                    .max(turn * (height / (2. * reach)).sqrt())
                    .max((4. * whole.tip_error_mm / reach).sqrt())
            })
        };
        let count = count.ceil().max(1.);
        if count > options.max_segments as f64 {
            return Err("sweep segment budget exceeded".into());
        }
        let count = count as usize;
        Ok(Self {
            pose,
            fraction,
            held: vec![vec![]; count],
            depth: (options.max_segments / count).ilog2().min(MAX_DEPTH),
        })
    }
    fn get(&mut self, root: usize, place: usize) -> Result<Node, String> {
        if let Some(Some(node)) = self.held[root].get(place) {
            return Ok(*node);
        }
        let width = 1usize << place.ilog2();
        let count = (self.held.len() * width) as f64;
        let first = root * width + (place - width);
        let at = |i: usize| i as f64 / count * self.fraction;
        let node = Node::new(&self.pose.piece(at(first), at(first + 1))?);
        let held = &mut self.held[root];
        if held.len() <= place {
            held.resize(2 * width, None);
        }
        held[place] = Some(node);
        Ok(node)
    }
}

/// What the cutting part takes from one ray: where it may touch, and where it
/// certainly covers the whole cross-section.
#[derive(Default)]
struct Found {
    outer: Vec<[f64; 2]>,
    inner: Vec<[f64; 2]>,
}

struct Kernel<'a> {
    pieces: Pieces<'a>,
    guard: Guard,
    /// A piece is good enough for a ray at this error.
    limit: f64,
}
impl Kernel<'_> {
    /// The window of a body that a ray's possible material can see in a
    /// piece, and where the prism may meet it; none where it cannot.
    fn look(
        &self,
        body: &Body,
        n: &Node,
        mut w: [f64; 2],
        cell: &Cell,
        possible: &[[f64; 2]],
    ) -> Option<(Seen, [f64; 2], [f64; 2])> {
        let material = [possible.first()?[0], possible.last()?[1]];
        let spread = match body.form {
            Form::Ball { .. } => [cell.diagonal, 0.],
            Form::Turned { .. } => cell.spread(n.k),
        };
        let mut rough = true;
        loop {
            let seen = body.seen(n, w, cell, self.guard);
            let x = body.outer(&seen, w, cell.center, spread, rough, self.guard)?;
            if !meets(possible, x) {
                return None;
            }
            if !rough
                || matches!(body.form, Form::Ball { .. })
                || (body.plain() && seen.half * n.sin <= self.limit / 4.)
            {
                return Some((seen, w, x));
            }
            rough = false;
            // The heights of the tool that can be where the ray has material.
            let s = &seen.slide;
            let (alpha, base) = (s.line(cell.center).alpha, s.base[s.grid[0]]);
            let rise = [x[0].max(material[0]), x[1].min(material[1])].map(|x| s.beta * (x - base));
            let climb = s.gamma * s.len;
            let level = s.height + alpha;
            let margin = seen.error[1] + self.guard.mm + spread[1];
            let next = [
                w[0].max(level + rise[0].min(rise[1]) - climb.max(0.) - margin),
                w[1].min(level + rise[0].max(rise[1]) - climb.min(0.) + margin),
            ];
            if next[0] > next[1] {
                return None;
            }
            if next[1] - next[0] < 0.8 * (w[1] - w[0]) {
                w = next;
            } else if body.plain() {
                return Some((seen, w, x));
            }
        }
    }

    /// The prism's bound on where the body may be, from the centre line and
    /// the corners, and where the cross-section is inside the grown body.
    fn tight(
        &self,
        body: &Body,
        seen: &Seen,
        w: [f64; 2],
        cell: &Cell,
        x: [f64; 2],
    ) -> ([f64; 2], Option<[f64; 2]>) {
        let mut all = [f64::NEG_INFINITY, f64::INFINITY];
        for c in cell.corners() {
            let Some(s) = body.outer(seen, w, c, [0.; 2], false, self.guard) else {
                return (x, None);
            };
            all = [all[0].max(s[0]), all[1].min(s[1])];
        }
        let Some(mid) = body.outer(seen, w, cell.center, [0.; 2], false, self.guard) else {
            return (x, None);
        };
        (
            [
                x[0].max(2. * mid[0] - all[0] - self.guard.slack),
                x[1].min(2. * mid[1] - all[1] + self.guard.slack),
            ],
            (all[0] < all[1]).then_some(all),
        )
    }

    fn too_fine(&self) -> String {
        format!(
            "sweep segment budget exceeded: the tool's turn cannot be followed within axis_error_mm {} mm; shorten the move or raise max_segments",
            self.limit
        )
    }

    /// A cutting body's intervals on one ray over a piece and its halves.
    #[allow(clippy::too_many_arguments)]
    fn cut(
        &mut self,
        body: &Body,
        root: usize,
        place: usize,
        w: [f64; 2],
        cell: &Cell,
        ray: &Ray,
        found: &mut Found,
    ) -> Result<(), String> {
        let n = self.pieces.get(root, place)?;
        let possible = ray.possible.as_slice();
        let Some((seen, w, x)) = self.look(body, &n, w, cell, possible) else {
            return Ok(());
        };
        let mut tight = None;
        if body.cost(&seen, w) > self.limit {
            let (outer, inside) = self.tight(body, &seen, w, cell, x);
            if !meets(possible, outer) {
                return Ok(());
            }
            if missing(ray.certain.as_slice(), &found.outer, outer) > self.limit
                || inside.is_some_and(|s| missing(possible, &found.inner, s) > self.limit)
            {
                if place.ilog2() >= self.pieces.depth {
                    return Err(self.too_fine());
                }
                // The half that reaches further first: the other then often
                // has nothing to add.
                let mut halves = [2 * place, 2 * place + 1];
                if self.length(body, root, halves[1], w, cell)?
                    > self.length(body, root, halves[0], w, cell)?
                {
                    halves.reverse();
                }
                for half in halves {
                    self.cut(body, root, half, w, cell, ray, found)?;
                }
                return Ok(());
            }
            tight = Some(outer);
        }
        body.inner(&seen, &n, w, cell, self.guard, &mut found.inner);
        // Certain material that is not wholly cut may still be touched.
        let touched = ray.certain.as_slice().iter().any(|s| {
            let s = [s[0].max(x[0]), s[1].min(x[1])];
            s[0] < s[1] && !found.inner.iter().any(|i| i[0] <= s[0] && s[1] <= i[1])
        });
        if touched {
            let outer = tight.unwrap_or_else(|| self.tight(body, &seen, w, cell, x).0);
            let spared = body.spared(&seen, &n, cell, self.guard);
            add_less(&mut found.outer, outer, spared);
        }
        Ok(())
    }
    /// The length of the ray's centre line in the body, for choosing between
    /// two halves of a piece.
    fn length(
        &mut self,
        body: &Body,
        root: usize,
        place: usize,
        w: [f64; 2],
        cell: &Cell,
    ) -> Result<f64, String> {
        let n = self.pieces.get(root, place)?;
        let seen = body.seen(&n, w, cell, self.guard);
        Ok(body
            .outer(&seen, w, cell.center, [0.; 2], true, self.guard)
            .map_or(0., |x| x[1] - x[0]))
    }

    /// Whether a body may touch the ray's possible material in a piece.
    fn touches(
        &mut self,
        body: &Body,
        root: usize,
        place: usize,
        w: [f64; 2],
        cell: &Cell,
        possible: &[[f64; 2]],
    ) -> Result<bool, String> {
        let n = self.pieces.get(root, place)?;
        let Some((seen, w, x)) = self.look(body, &n, w, cell, possible) else {
            return Ok(false);
        };
        if !meets(possible, self.tight(body, &seen, w, cell, x).0) {
            return Ok(false);
        }
        if body.cost(&seen, w) <= self.limit {
            return Ok(true);
        }
        if place.ilog2() >= self.pieces.depth {
            return Err(self.too_fine());
        }
        Ok(self.touches(body, root, 2 * place, w, cell, possible)?
            || self.touches(body, root, 2 * place + 1, w, cell, possible)?)
    }
}

// ---------------------------------------------------------------------------
// The rays a sweep can meet.

/// A body's sweep over one of the move's first pieces, seen along a grid's
/// rays: within `reach` of the hull of the four ends of its axis (the axis
/// point of 5.2 is that near the straight lines between them).
struct Shadow {
    root: usize,
    body: usize,
    points: [[f64; 2]; 4],
    reach: f64,
    /// Its range along the rays.
    depth: [f64; 2],
}
impl Shadow {
    fn new(n: &Node, root: usize, index: usize, body: &Body, grid: [usize; 3], guard: f64) -> Self {
        let [a, u, v] = grid;
        let ends: [Vec3; 4] =
            std::array::from_fn(|i| along(n.tip[i / 2], n.axis[i / 2], body.heights[i % 2]));
        let far = body.heights[0].abs().max(body.heights[1].abs());
        let reach = body.reach() + n.chord_error(far) + guard;
        let along_ray = |f: fn(f64, f64) -> f64| ends.iter().map(|p| p[a]).reduce(f).unwrap_or(0.);
        Self {
            root,
            body: index,
            points: ends.map(|p| [p[u], p[v]]),
            reach,
            depth: [along_ray(f64::min) - reach, along_ray(f64::max) + reach],
        }
    }
    /// Its extent across a row of cells, `y` the row's own range: the convex
    /// hull's outline is made of the points' circles and the lines beside
    /// their joins, so its furthest points in the row are on one of them.
    fn row(&self, y: [f64; 2]) -> Option<[f64; 2]> {
        let mut out: Option<[f64; 2]> = None;
        for (i, p) in self.points.iter().enumerate() {
            let off = (y[0] - p[1]).max(p[1] - y[1]).max(0.);
            if off <= self.reach {
                let half = ((self.reach - off) * (self.reach + off)).sqrt();
                out = hull(out, [p[0] - half, p[0] + half]);
            }
            for q in &self.points[i + 1..] {
                let d = [q[0] - p[0], q[1] - p[1]];
                let length = (d[0] * d[0] + d[1] * d[1]).sqrt();
                if length == 0. {
                    continue;
                }
                let n = [-d[1] / length * self.reach, d[0] / length * self.reach];
                for side in [1., -1.] {
                    let from = [p[0] + side * n[0], p[1] + side * n[1]];
                    let mut t = [0., 1.];
                    if d[1] == 0. {
                        if from[1] < y[0] || from[1] > y[1] {
                            continue;
                        }
                    } else {
                        let at = y.map(|y| (y - from[1]) / d[1]);
                        t = [at[0].min(at[1]).max(0.), at[0].max(at[1]).min(1.)];
                        if t[0] > t[1] {
                            continue;
                        }
                    }
                    for t in t {
                        let x = from[0] + t * d[0];
                        out = hull(out, [x, x]);
                    }
                }
            }
        }
        out
    }
}

/// How many rays a sweep may still look at.
pub(super) struct Budget {
    pub visits: u64,
    pub most: u64,
}

/// The rows between the first and the last that any shadow reaches.
fn all_rows(rows: &[Option<[usize; 2]>]) -> Option<[usize; 2]> {
    rows.iter()
        .flatten()
        .copied()
        .reduce(|a, b| [a[0].min(b[0]), a[1].max(b[1])])
}

/// The most threads one sweep is shared out to.
const MOST_WORKERS: usize = 16;
/// Rows of a turning tool's sweep that one worker cuts at a time: each ray in
/// them is halved many times, so these are a millisecond's work or more.
const ROWS: usize = 4;
fn workers() -> usize {
    static WORKERS: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *WORKERS.get_or_init(|| {
        std::thread::available_parallelism().map_or(1, |n| n.get().min(MOST_WORKERS))
    })
}
/// What some rows of a sweep come to.
#[derive(Default)]
struct Rows {
    changes: Vec<RayChange>,
    /// The cutting part may have met material.
    contact: bool,
    visits: u64,
}

impl DexelStock {
    fn cells_between(&self, k: usize, lo: f64, hi: f64) -> Option<[usize; 2]> {
        let (from, to) = (self.spec.min_mm[k], self.spec.max_mm[k]);
        if hi < from || lo > to {
            return None;
        }
        let cell = |x: f64| {
            ((x - from) / self.grid.step_mm[k])
                .floor()
                .clamp(0., (self.grid.cells[k] - 1) as f64) as usize
        };
        Some([cell(lo), cell(hi)])
    }

    /// The rows of cells of grid `a` each shadow reaches.
    fn shadow_rows(&self, a: usize, shadows: &[Shadow]) -> Vec<Option<[usize; 2]>> {
        let [_, v] = DexelGrid::cross(a);
        shadows
            .iter()
            .map(|s| {
                let y = s.points.map(|p| p[1]);
                let lo = y.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                self.cells_between(v, lo - s.reach, hi + s.reach)
            })
            .collect()
    }
    /// Visit, in index order, the rays of grid `a` that a shadow covers where
    /// they hold possible material, with the shadows that do; only those in
    /// the rows `within`, where it is given. `f` ends the visit by returning
    /// false.
    fn shadowed(
        &self,
        a: usize,
        shadows: &[Shadow],
        within: Option<[usize; 2]>,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
        mut f: impl FnMut(&Cell, usize, &[usize]) -> Result<bool, String>,
    ) -> Result<(), String> {
        let [u, v] = DexelGrid::cross(a);
        let step = self.grid.step_mm;
        let half = [step[u] / 2., step[v] / 2.];
        let rows = self.shadow_rows(a, shadows);
        let Some([first, last]) = all_rows(&rows) else {
            return Ok(());
        };
        let [first, last] = within.map_or([first, last], |w| [first.max(w[0]), last.min(w[1])]);
        let mut in_row: Vec<([usize; 2], usize)> = Vec::with_capacity(shadows.len());
        let mut here: Vec<usize> = Vec::with_capacity(shadows.len());
        for iv in first..=last {
            cancelled(cancel)?;
            let y = self.spec.min_mm[v] + (iv as f64 + 0.5) * step[v];
            in_row.clear();
            for (i, (shadow, rows)) in shadows.iter().zip(&rows).enumerate() {
                if rows.is_some_and(|r| r[0] <= iv && iv <= r[1])
                    && let Some(x) = shadow.row([y - half[1], y + half[1]])
                    && let Some(cells) = self.cells_between(u, x[0], x[1])
                {
                    in_row.push((cells, i));
                }
            }
            let Some([from, to]) = in_row
                .iter()
                .map(|(cells, _)| *cells)
                .reduce(|a, b| [a[0].min(b[0]), a[1].max(b[1])])
            else {
                continue;
            };
            for iu in from..=to {
                let index = iv * self.grid.cells[u] + iu;
                let possible = self.rays[a][index].possible.as_slice();
                here.clear();
                for (cells, i) in &in_row {
                    if cells[0] <= iu && iu <= cells[1] {
                        budget.visits += 1;
                        if budget.visits.is_multiple_of(1024) {
                            cancelled(cancel)?;
                        }
                        if budget.visits > budget.most {
                            return Err("dexel sweep ray-visit budget exceeded".into());
                        }
                        if meets(possible, shadows[*i].depth) {
                            here.push(*i);
                        }
                    }
                }
                if here.is_empty() {
                    continue;
                }
                let cell = Cell {
                    grid: [a, u, v],
                    center: [self.spec.min_mm[u] + (iu as f64 + 0.5) * step[u], y],
                    half,
                    diagonal: (half[0] * half[0] + half[1] * half[1]).sqrt(),
                };
                if !f(&cell, index, &here)? {
                    return Ok(());
                }
            }
        }
        Ok(())
    }

    fn shadows(kernel: &mut Kernel, bodies: &[Body], a: usize) -> Result<Vec<Shadow>, String> {
        let [u, v] = DexelGrid::cross(a);
        let roots = kernel.pieces.held.len();
        let mut out = Vec::with_capacity(roots * bodies.len());
        for root in 0..roots {
            let n = kernel.pieces.get(root, 1)?;
            for (i, body) in bodies.iter().enumerate() {
                out.push(Shadow::new(&n, root, i, body, [a, u, v], kernel.guard.mm));
            }
        }
        Ok(out)
    }

    fn pose_kernel<'a>(
        &self,
        pose: &'a PoseMove,
        fraction: f64,
        bodies: &[Body],
        options: SweepOptions,
    ) -> Result<Kernel<'a>, String> {
        let pieces = Pieces::new(pose, fraction, bodies, options)?;
        let whole = pose.piece(0., fraction)?;
        let magnitude = self
            .spec
            .min_mm
            .iter()
            .chain(&self.spec.max_mm)
            .chain(&whole.start.tip)
            .chain(&whole.end.tip)
            .map(|v| v.abs())
            .fold(1., f64::max)
            + whole.tip_error_mm;
        Ok(Kernel {
            pieces,
            guard: Guard::new(options.tolerance_mm.max(512. * f64::EPSILON * magnitude)),
            limit: if pose.fixed_axis() {
                f64::INFINITY
            } else {
                options.axis_error_mm
            },
        })
    }

    /// Whether one grid shows the sweep of every body clear of possible
    /// material.
    fn bodies_clear(
        &self,
        bodies: &[Body],
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        if bodies.is_empty() {
            return Ok(true);
        }
        let mut kernel = self.pose_kernel(pose, fraction, bodies, options)?;
        // The rays nearest the tool's own axis meet the fewest cells and see
        // over the stock at once.
        let k = kernel.pieces.get(0, 1)?.k;
        let mut grids = [2, 0, 1];
        grids.sort_by(|x: &usize, y: &usize| k[*y].abs().total_cmp(&k[*x].abs()));
        for a in grids {
            let shadows = Self::shadows(&mut kernel, bodies, a)?;
            let mut clear = true;
            self.shadowed(a, &shadows, None, budget, cancel, |cell, index, here| {
                let possible = self.rays[a][index].possible.as_slice();
                for i in here {
                    let s = &shadows[*i];
                    let body = &bodies[s.body];
                    if kernel.touches(body, s.root, 1, body.heights, cell, possible)? {
                        clear = false;
                        return Ok(false);
                    }
                }
                Ok(true)
            })?;
            if clear {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether the parts of the assembly wider than its cutter are clear of
    /// possible material along the whole of `pose`.
    pub(super) fn wide_parts_clear(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let profile = Profile::new(tool)?;
        let mut bodies = assembly_bodies(&profile.pieces);
        bodies.retain(|b| b.reach() > profile.radius);
        let mut budget = Budget {
            visits: 0,
            most: options.max_cell_visits,
        };
        self.bodies_clear(&bodies, pose, 1., options, &mut budget, cancel)
    }

    /// How far down its own axis a beam that starts at the tip leaves the
    /// stock's box, wherever it is on the move.
    fn beam_depth(&self, pose: &PoseMove, fraction: f64, radius: f64) -> Result<f64, String> {
        let whole = pose.piece(0., fraction)?;
        let lean = whole.axis_error_rad;
        let tips = [whole.start.tip, whole.end.tip];
        let mut depth = f64::INFINITY;
        for k in 0..3 {
            // The beam's rate along this stock axis, at the least.
            let rate = whole.axis[k].abs() - lean;
            if rate > 0.1 {
                let side = if whole.axis[k] > 0. {
                    tips[0][k].max(tips[1][k]) - self.spec.min_mm[k]
                } else {
                    self.spec.max_mm[k] - tips[0][k].min(tips[1][k])
                };
                depth = depth.min((side + whole.tip_error_mm + 2. * radius).max(radius) / rate);
            }
        }
        if depth.is_finite() {
            return Ok(depth);
        }
        // A beam that turns right round: past every corner of the box.
        let far = |tip: Vec3| -> f64 {
            (0..3)
                .map(|k| {
                    (tip[k] - self.spec.min_mm[k])
                        .abs()
                        .max((tip[k] - self.spec.max_mm[k]).abs())
                })
                .map(|d| d * d)
                .sum::<f64>()
                .sqrt()
        };
        Ok(far(tips[0]).max(far(tips[1])) + whole.tip_error_mm + 2. * radius)
    }

    /// The bodies of a tool: what cuts, and what does not.
    fn tool_bodies(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
    ) -> Result<[Vec<Body>; 2], String> {
        let def = tool.definition();
        let c = &def.cutter;
        if !matches!(c.shape, CutterShape::Beam { .. }) {
            return Ok([
                cutting_bodies(tool, options.chord_error_mm, 0.)?,
                assembly_bodies(&Profile::new(tool)?.pieces),
            ]);
        }
        // A plasma arc or laser beam cuts below the tip, right through; the
        // nozzle and everything above it does not. A sheet's normal is the
        // stock's +Z: a leaning beam may have a kerf of its own.
        let radius = if c.shape.leaning_kerfs().is_empty() {
            c.diameter_mm / 2.
        } else {
            c.kerf_mm(pose.lean_deg(fraction)?) / 2.
        };
        let depth = self.beam_depth(pose, fraction, radius)?;
        let beam = Solid::cylinder([-depth, 0.], radius);
        let mut pieces = vec![Piece {
            h: [0., c.cutting_length_mm],
            r: [radius; 2],
        }];
        let mut h = c.cutting_length_mm;
        if let Some(neck) = &c.neck {
            pieces.push(Piece {
                h: [h, h + neck.length_mm],
                r: [neck.diameter_mm / 2.; 2],
            });
            h += neck.length_mm;
        }
        pieces.push(Piece {
            h: [h, def.stickout_mm],
            r: [c.shank_diameter_mm / 2.; 2],
        });
        pieces.extend(def.holders.iter().map(|s| Piece {
            h: [s.z_min_mm, s.z_max_mm],
            r: [s.radius_min_mm, s.radius_max_mm],
        }));
        Ok([
            vec![Body::turned(beam.clone(), Some(beam), [false, true])],
            assembly_bodies(&pieces),
        ])
    }

    /// The stock change of the first `fraction` of a move whose tool may have
    /// any axis, fixed or turning: `pose` in stock (part) coordinates;
    /// `motion` gives attribution and kind. Nothing changes until the delta
    /// is applied.
    ///
    /// A tool upright in its setup whose axis is a signed stock axis takes the
    /// kernel of `preview_sweep_axis`, unchanged. The height view (`view`)
    /// stays an upper bound of the material; no proof about the space above a
    /// cut is drawn in it from a tool along another axis.
    pub fn preview_sweep_pose(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<DexelDelta, String> {
        cancelled(cancel)?;
        options.validate()?;
        if !fraction.is_finite()
            || !(0.0..=1.0).contains(&fraction)
            || !valid_id(&motion.operation)
            || motion.tool != tool.definition().id
            || self.generation == u64::MAX
        {
            return Err(
                "invalid sweep prefix, motion attribution or exhausted stock generation".into(),
            );
        }
        motion.validate_pose_feed(None)?;
        let beam = matches!(tool.cutter().definition().shape, CutterShape::Beam { .. });
        let setup = pose.upright().map(|(curve, frame)| {
            (
                Motion {
                    curve: curve.curve().clone(),
                    axis: AxisLaw::Fixed,
                    ..motion.clone()
                },
                frame.clone(),
            )
        });
        if let Some((local, frame)) = &setup
            && !beam
            && let Some(axis) = Axis::of(frame)
            && let Some(curve) = placed_curve(&local.curve, frame)
        {
            let placed = Motion {
                curve,
                ..local.clone()
            };
            return self.preview_sweep_axis(tool, &placed, fraction, axis, options, cancel);
        }
        self.sweep_pose(
            tool,
            motion,
            setup.as_ref(),
            pose,
            fraction,
            options,
            cancel,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn sweep_pose(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        setup: Option<&(Motion, WorkFrame)>,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<DexelDelta, String> {
        let mut stats = DexelSweepStats::default();
        let mut proven = SetupDelta::default();
        let indexable = tool.cutter().definition().shape.indexable();
        let mut changes = vec![];
        let mut emptied = false;
        if fraction > 0. && motion.kind == MoveKind::Mark {
            return Err(format!(
                "marking move {} of operation {}: a mark is made on whole sheet, which only height-field stock checks; mark in a flat-sheet setup before the cuts on tri-dexel stock",
                motion.id, motion.operation
            ));
        }
        if fraction > 0. && motion.kind == MoveKind::Air {
            let (local, frame) = setup.ok_or("an air move needs a tool upright in its setup")?;
            self.require_setup_air(tool, local, frame, options, cancel)?;
        } else if fraction > 0. && (motion.kind.cuts() || indexable.is_some()) {
            if indexable.is_some()
                && let Some((local, frame)) = setup
            {
                proven = self.admit_indexable(tool, local, frame, fraction, options, cancel)?;
            }
            let [mut cutting, still] = self.tool_bodies(tool, pose, fraction, options)?;
            let mut budget = Budget {
                visits: 0,
                most: options.max_cell_visits,
            };
            // The setup's heights already hold an upright indexable cutter's
            // body, shank and holder clear.
            if (indexable.is_none() || setup.is_none())
                && !self.bodies_clear(&still, pose, fraction, options, &mut budget, cancel)?
                && !self.pose_follows_its_cut(tool, pose, fraction, options, &mut budget, cancel)?
            {
                self.clear_in_passes(
                    tool,
                    motion,
                    setup,
                    still,
                    pose,
                    fraction,
                    options,
                    &mut budget,
                    cancel,
                )?;
            }
            stats.clearance_rays = budget.visits;
            if motion.kind.cuts() {
                // What stands over the flutes is asked before the cut: where
                // nothing does, the pass leaves its footprint empty to the
                // top, and no layer as thin as the tolerance at the end of
                // the flutes, under which a column would read as uncut (#743).
                let mut open = false;
                if fraction == 1. && tool.cutter().full_radius_from().is_some() {
                    if let Some((local, frame)) = setup
                        && self.nothing_above(
                            tool,
                            local,
                            frame,
                            pose,
                            options,
                            &mut budget,
                            cancel,
                        )?
                    {
                        open = true;
                        self.record_clearance(&mut proven, tool, local, frame, options);
                    }
                    let wide = self.record_round(
                        &mut proven,
                        tool,
                        motion,
                        pose,
                        options,
                        &mut budget,
                        cancel,
                    )?;
                    emptied = wide.is_some();
                    open |= wide.is_some_and(|r| r >= tool.cutter().definition().diameter_mm / 2.);
                }
                if open {
                    // (Two cells: the layer is in the one the flutes end in.)
                    let cell = self.grid.step_mm.into_iter().fold(0., f64::max);
                    cutting = cutting_bodies(tool, options.chord_error_mm, 2. * cell)?;
                }
                let contact = self.cut_rays(
                    &cutting,
                    pose,
                    fraction,
                    options,
                    &mut budget,
                    &mut stats,
                    &mut changes,
                    cancel,
                )?;
                if contact
                    && setup.is_none()
                    && let Some(limits) = indexable
                {
                    self.admit_turning(
                        tool,
                        motion,
                        limits.max_depth_of_cut_mm,
                        cutting,
                        pose,
                        fraction,
                        options,
                        &mut budget,
                        cancel,
                    )?;
                }
            }
            stats.visited_rays = budget.visits;
        }
        stats.changed_rays = changes.len();
        let (view_changes, _) = self.validate(&changes)?;
        // The view is along the stock's +Z: a tool along another axis leaves
        // material above its cut there, and the view may prove nothing by it.
        let mut view = self.view.derived_delta(
            tool,
            motion,
            fraction,
            view_changes,
            false,
            false,
            u64::from(!changes.is_empty()),
            options.tolerance_mm,
        );
        view.receipt = None;
        if emptied
            && let Some(full_from) = tool.cutter().full_radius_from()
            && let Some((line, error)) = self.straightened(motion, pose)
        {
            // Nothing stood over it (`record_round`): a section of the
            // cutter's radius less twice the error, on the true way, holds
            // what is within the radius less the error of the line.
            let radius = tool.cutter().definition().diameter_mm / 2. - error;
            view.empties(&line, radius, full_from, options.tolerance_mm);
        }
        cancelled(cancel)?;
        Ok(DexelDelta {
            base_generation: self.generation,
            motion_id: motion.id,
            operation: motion.operation.clone(),
            fraction,
            changes,
            view,
            stats,
            setup: proven,
        })
    }

    /// The rays the cutting part changes, in (axis, index) order. Returns
    /// whether it may have met material at all.
    #[allow(clippy::too_many_arguments)]
    fn cut_rays(
        &self,
        bodies: &[Body],
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        budget: &mut Budget,
        stats: &mut DexelSweepStats,
        changes: &mut Vec<RayChange>,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let mut kernel = self.pose_kernel(pose, fraction, bodies, options)?;
        stats.segments = kernel.pieces.held.len();
        let mut contact = false;
        for a in 0..3 {
            let shadows = Self::shadows(&mut kernel, bodies, a)?;
            let Some([first, last]) = all_rows(&self.shadow_rows(a, &shadows)) else {
                continue;
            };
            // A ray is cut by itself, so rows may be shared out and are put
            // together in order: the same changes whatever the threads. A tool
            // that does not turn costs less than starting them.
            let parts = (last + 1 - first).div_ceil(ROWS);
            let most = budget.most.saturating_sub(budget.visits);
            let done = if pose.fixed_axis() || parts < 2 || workers() < 2 {
                let part = self.cut_rows(
                    (a, [first, last]),
                    (bodies, &shadows),
                    &mut kernel,
                    options,
                    most,
                    cancel,
                )?;
                vec![part]
            } else {
                crate::roughing::parallel::ordered(
                    parts,
                    workers(),
                    cancel,
                    |i, stop: &dyn CancelSignal| {
                        let from = first + i * ROWS;
                        self.cut_rows(
                            (a, [from, (from + ROWS - 1).min(last)]),
                            (bodies, &shadows),
                            &mut self.pose_kernel(pose, fraction, bodies, options)?,
                            options,
                            most,
                            &Signal(stop),
                        )
                    },
                    |_| Ok(()),
                )
                .map_err(|e| e.replace("roughing layer", "dexel sweep"))?
            };
            for mut part in done {
                budget.visits += part.visits;
                contact |= part.contact;
                changes.append(&mut part.changes);
            }
            if budget.visits > budget.most {
                return Err("dexel sweep ray-visit budget exceeded".into());
            }
            if changes.len() > options.max_changed_cells {
                return Err("sweep changed-ray budget exceeded".into());
            }
        }
        for root in 0..stats.segments {
            let error = kernel.pieces.get(root, 1)?.tip_error;
            stats.max_path_error_mm = stats.max_path_error_mm.max(error);
        }
        Ok(contact)
    }

    /// `cut_rays` for some rows of one grid.
    fn cut_rows(
        &self,
        (a, rows): (usize, [usize; 2]),
        (bodies, shadows): (&[Body], &[Shadow]),
        kernel: &mut Kernel,
        options: SweepOptions,
        most: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Rows, String> {
        let mut budget = Budget { visits: 0, most };
        let mut found = Found::default();
        let mut out = Rows::default();
        let within = Some(rows);
        self.shadowed(
            a,
            shadows,
            within,
            &mut budget,
            cancel,
            |cell, index, here| {
                let before = &self.rays[a][index];
                found.outer.clear();
                found.inner.clear();
                for i in here {
                    let s = &shadows[*i];
                    let body = &bodies[s.body];
                    kernel.cut(body, s.root, 1, body.heights, cell, before, &mut found)?;
                }
                let touched =
                    |list: &[[f64; 2]], cut: &[[f64; 2]]| cut.iter().any(|s| meets(list, *s));
                if !touched(before.possible.as_slice(), &found.inner)
                    && !touched(before.certain.as_slice(), &found.outer)
                {
                    return Ok(true);
                }
                out.contact = true;
                let possible = subtract(before.possible.as_slice(), &found.inner);
                let certain = subtract(
                    &subtract(before.certain.as_slice(), &found.outer),
                    &found.inner,
                );
                let certain = intersect(&certain, &possible);
                if possible.as_slice() == before.possible.as_slice()
                    && certain.as_slice() == before.certain.as_slice()
                {
                    return Ok(true);
                }
                if out.changes.len() >= options.max_changed_cells {
                    return Err("sweep changed-ray budget exceeded".into());
                }
                out.changes.push(RayChange {
                    axis: a as u8,
                    index: index as u32,
                    before: before.clone(),
                    after: Ray {
                        possible: Spans::from_vec(possible),
                        certain: Spans::from_vec(certain),
                    },
                });
                Ok(true)
            },
        )?;
        out.visits = budget.visits;
        Ok(out)
    }

    /// Whether a straight feed down the tool's own axis, whichever way that
    /// points, takes its neck only into the bore it cuts itself
    /// (`Profile::following`), and the rays show the rest clear.
    fn pose_follows_its_cut(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        /// The start alone, as a piece of the move: this share of it, over
        /// which a part clear of the stock was clear at the start.
        const START: f64 = 1e-6;
        if !pose.fixed_axis()
            || matches!(tool.cutter().definition().shape, CutterShape::Beam { .. })
        {
            return Ok(false);
        }
        let whole = pose.piece(0., fraction)?;
        // A curve is not a feed down an axis.
        if whole.tip_error_mm > options.tolerance_mm {
            return Ok(false);
        }
        let run = along(whole.end.tip, whole.start.tip, -1.);
        let down = dot(run, whole.axis);
        if down >= 0. {
            return Ok(false);
        }
        let off = along(run, whole.axis, -down);
        let aside = dot(off, off).sqrt() + 4. * options.tolerance_mm;
        let Some([at_start, beside]) = Profile::new(tool)?.following(aside) else {
            return Ok(false);
        };
        let (at_start, beside) = (assembly_bodies(&at_start), assembly_bodies(&beside));
        let start = START * fraction;
        Ok(
            self.bodies_clear(&at_start, pose, start, options, budget, cancel)?
                && self.bodies_clear(&beside, pose, fraction, options, budget, cancel)?,
        )
    }

    /// Where the rays leave the neck, shank and holder unproven: a tool
    /// upright in its setup may run inside passes cut there before (the same
    /// rule as along +Z), and then only what is wider than the cutter needs
    /// the rays.
    #[allow(clippy::too_many_arguments)]
    fn clear_in_passes(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        setup: Option<&(Motion, WorkFrame)>,
        still: Vec<Body>,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let c = tool.cutter().definition();
        if matches!(c.shape, CutterShape::Beam { .. }) {
            return Err(assembly_contact(motion));
        }
        // Each part by itself, as wide as it is and from where it starts: one
        // over all the stock, one no wider than the cutter in what passes
        // emptied, any other by the rays.
        for part in still {
            let size = [part.reach(), part.heights[0]];
            if self.beyond_stock(pose, size[1], options.tolerance_mm)? {
                continue;
            }
            let work = budget.most.saturating_sub(budget.visits);
            let emptied = size[0] <= c.diameter_mm / 2.
                && size[1] >= c.cutting_length_mm
                && (match setup {
                    Some((local, frame)) => self.cleared_above(local, frame, size, work, cancel)?,
                    None => false,
                } || self.cleared_round(pose, size, work, cancel)?
                    || self.cleared_beside(motion, pose, size, work, cancel)?);
            if !emptied && !self.bodies_clear(&[part], pose, fraction, options, budget, cancel)? {
                return Err(assembly_contact(motion));
            }
        }
        Ok(())
    }

    /// Add what a pass emptied to what is known round the line its tool turns
    /// about (`dexel::round`), as wide as nothing stands over its flutes. Told
    /// how wide that is; None: there is nothing to tell.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn record_round(
        &self,
        proven: &mut SetupDelta,
        tool: &PreparedAssembly,
        motion: &Motion,
        pose: &PoseMove,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<Option<f64>, String> {
        let c = tool.cutter().definition();
        let (radius, cutting) = (c.diameter_mm / 2., c.cutting_length_mm);
        let Some(full_from) = tool.cutter().full_radius_from() else {
            return Ok(None);
        };
        let straight = self.straightened(motion, pose);
        let pass = |radius: f64| self.round_pass(pose, radius, full_from);
        if self.round.is_none() || pass(radius).is_none() && straight.is_none() {
            return Ok(None);
        }
        let work = budget.most.saturating_sub(budget.visits);
        // No place of the stock is farther along the tool than from its tip.
        let ends = [pose.pose(0.)?.tip, pose.pose(1.)?.tip];
        let far = (0..8usize)
            .flat_map(|corner| {
                let p: Vec3 = std::array::from_fn(|k| {
                    [self.spec.min_mm[k], self.spec.max_mm[k]][(corner >> k) & 1]
                });
                ends.map(|tip| along(p, tip, -1.))
            })
            .map(|d| dot(d, d).sqrt())
            .fold(cutting, f64::max);
        let above = [Body::turned(
            Solid::cylinder([cutting, far + 1.], radius),
            None,
            [true; 2],
        )];
        let mut wide = None;
        if self.beyond_stock(pose, cutting, options.tolerance_mm)?
            || self.cleared_round(pose, [radius, cutting], work, cancel)?
            || self.cleared_beside(motion, pose, [radius, cutting], work, cancel)?
            || self.bodies_clear(&above, pose, 1., options, budget, cancel)?
        {
            wide = Some(radius);
        } else if let Some((_, error)) = straight {
            // Between passes that were told by straight lines the way is as
            // much narrower as they are off them (`straightened`).
            let less = radius - 2. * error;
            if less > 0. && self.cleared_beside(motion, pose, [less, cutting], work, cancel)? {
                wide = Some(less);
            }
        }
        proven.round = wide.and_then(pass);
        Ok(wide)
    }

    /// A move of a tool that stays along the stock's +Z while the part turns
    /// under it (a face by C and X), as the straight line between its ends,
    /// and how far it may be from that. Its passes and sections are discs in
    /// the plane like any other's there: a pass holds what is within its
    /// radius less that distance of the line, and a section all that is
    /// within its own and that distance more.
    fn straightened(&self, motion: &Motion, pose: &PoseMove) -> Option<(Motion, f64)> {
        self.round.as_ref()?;
        if pose.fixed_axis() {
            return None;
        }
        let whole = pose.piece(0., 1.).ok()?;
        // Turning about its own axis' direction alone leaves it there.
        let up = [0., 0., 1.];
        let upright = |k: Vec3| k[2] > 0. && metallic::hypot(k[0], k[1]) <= super::round::SQUARE;
        pose.turns_round([0.; 3], up)?;
        if !upright(whole.start.axis) || !upright(whole.end.axis) {
            return None;
        }
        // Turned back to the part, a level move's ends differ in their last
        // digits: one height, as everywhere where heights are compared.
        let (start, mut end) = (whole.start.tip, whole.end.tip);
        if (end[2] - start[2]).abs() <= super::round::last_digits(start[2].abs()) {
            end[2] = start[2];
        }
        let line = Motion {
            curve: Curve::Line { start, end },
            axis: AxisLaw::Fixed,
            ..motion.clone()
        };
        Some((line, whole.tip_error_mm))
    }
    /// Whether passes seen from above, whatever way they ran, hold a section
    /// of such a move clear.
    fn cleared_beside(
        &self,
        motion: &Motion,
        pose: &PoseMove,
        [radius, height]: [f64; 2],
        mut work: u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let Some((line, error)) = self.straightened(motion, pose) else {
            return Ok(false);
        };
        self.view.cut_clearance(
            &line,
            radius + error,
            height,
            Floor::FlutesEnd,
            &mut work,
            cancel,
        )
    }

    /// Whether nothing stands above the cutting part in the footprint of a
    /// pass, along the tool.
    #[allow(clippy::too_many_arguments)]
    fn nothing_above(
        &self,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        pose: &PoseMove,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let c = tool.cutter().definition();
        let (radius, cutting) = (c.diameter_mm / 2., c.cutting_length_mm);
        let lowest = local.curve.prepare(options.tolerance_mm)?.bounds().min[2];
        let top = self.setup_box(frame, None).max_mm[2] - lowest;
        if top <= cutting || self.beyond_stock(pose, cutting, options.tolerance_mm)? {
            return Ok(true);
        }
        let work = budget.most.saturating_sub(budget.visits);
        if self.cleared_above(local, frame, [radius, cutting], work, cancel)? {
            return Ok(true);
        }
        let above = Body::turned(Solid::cylinder([cutting, top], radius), None, [true; 2]);
        self.bodies_clear(&[above], pose, 1., options, budget, cancel)
    }

    /// The operating limits of an indexable cutter whose axis turns while it
    /// is in the material, where no setup's heights can state them: no
    /// material above its depth of cut, and no feeding down its own axis.
    #[allow(clippy::too_many_arguments)]
    fn admit_turning(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        max_depth_of_cut_mm: f64,
        mut cutting: Vec<Body>,
        pose: &PoseMove,
        fraction: f64,
        options: SweepOptions,
        budget: &mut Budget,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let id = &tool.definition().id;
        cutting.retain_mut(|b| {
            b.heights[0] = b.heights[0].max(max_depth_of_cut_mm + options.tolerance_mm);
            b.heights[0] < b.heights[1]
        });
        if !self.bodies_clear(&cutting, pose, fraction, options, budget, cancel)? {
            return Err(format!(
                "indexable tool {id}: stock engagement may exceed max_depth_of_cut_mm {max_depth_of_cut_mm} on motion {}; reduce stepdown, refine the stock bounds or clear the higher stock first",
                motion.id
            ));
        }
        let mut kernel = self.pose_kernel(pose, fraction, &cutting, options)?;
        for root in 0..kernel.pieces.held.len() {
            cancelled(cancel)?;
            let n = kernel.pieces.get(root, 1)?;
            let d = along(n.tip[1], n.tip[0], -1.);
            let length = dot(d, d).sqrt();
            if dot(d, n.k) < -(length * n.sin + kernel.guard.mm) {
                return Err(format!(
                    "indexable tool {id}: motion {} feeds down the tool's own axis, which an indexable cutter's noncutting center cannot follow; lean the tool toward its feed so its trailing edge is raised, or enter from outside the stock",
                    motion.id
                ));
            }
        }
        Ok(())
    }

    /// Whether the rays prove the whole assembly, cutting part included,
    /// clear of possible material along `pose` (stock coordinates): a rapid,
    /// a link or an index move that touches no stock. `false` means not
    /// proven, never a contact.
    pub fn proves_clear_pose(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        cancelled(cancel)?;
        options.validate()?;
        let def = tool.definition();
        if let Some((curve, frame)) = pose.upright()
            && !matches!(def.cutter.shape, CutterShape::Beam { .. })
            && let Some(axis) = Axis::of(frame)
            && let Some(curve) = placed_curve(curve.curve(), frame)
        {
            // Only the path is read.
            let placed = Motion {
                id: 0,
                operation: "clearance".into(),
                tool: def.id.clone(),
                kind: MoveKind::Rapid,
                curve,
                feed_mm_min: None,
                axis: AxisLaw::Fixed,
            };
            return self.proves_clear_axis(tool, &placed, axis, options, cancel);
        }
        let mut bodies = if matches!(def.cutter.shape, CutterShape::Beam { .. }) {
            // The beam is off; the nozzle is among the parts that do not cut.
            let [_, still] = self.tool_bodies(tool, pose, 1., options)?;
            still
        } else {
            let mut bodies = assembly_bodies(&Profile::new(tool)?.pieces);
            if tool.cutter().indexable().is_some() {
                // A cylinder around the inserts.
                bodies.push(Body::turned(
                    Solid::cylinder(
                        [0., def.cutter.cutting_length_mm],
                        def.cutter.diameter_mm / 2.,
                    ),
                    None,
                    [true; 2],
                ));
            } else {
                bodies.extend(cutting_bodies(tool, options.chord_error_mm, 0.)?);
            }
            bodies
        };
        // Ordered tip first: where a clearance fails, it fails there.
        bodies.sort_by(|a, b| a.heights[0].total_cmp(&b.heights[0]));
        let mut budget = Budget {
            visits: 0,
            most: options.max_cell_visits,
        };
        self.bodies_clear(&bodies, pose, 1., options, &mut budget, cancel)
    }
}

#[cfg(test)]
mod tests;
