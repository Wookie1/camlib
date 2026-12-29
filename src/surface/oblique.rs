//! A cutter against a mesh from any direction: where it comes to rest along
//! an axis (`docs/multi-axis.md`, 7.5), and the proof that a move whose axis
//! may turn does not gouge (8.4).
//!
//! **Contact.** In the tool's frame (its axis up, through the origin) the
//! cutter rests where the part's height less the cutter's lower profile at
//! that radius is greatest. Over a triangle that is concave: the greatest is
//! at a vertex, on an edge, or in the facet where the cutter's normal is the
//! facet's, each in closed form (`tool::profile::Solid`). This is the
//! per-triangle contact of `surface.rs` for every profile instead of a ball.
//!
//! **Proof.** The claim for a move, gouge tolerance `t` and the mesh's
//! declared error `e`: no point the cutting part sweeps lies deeper than `t`
//! in the true part. With `E` the cutter's core (`Solid::core`: every point
//! of the cutter is within `t` of it), it is enough that `E` stays more than
//! `e` from the mesh throughout, and outside it: a cutter point deeper than
//! `t` would have a point of `E` within `t` of it, still in the part, so
//! within `e` of the solid under the mesh. The neck, shank and holder stay
//! more than `e` and the declared clearance away, unshrunk.
//!
//! Over a stretch of the move `kinematics::PosePiece` puts every point of the
//! tool axis within a second-order error of its own chord (5.2). A triangle
//! and a solid are apart throughout when one plane parts them, and a plane is
//! checked, not trusted, however it was found:
//!
//! - *A plane that stays* (`Stretch::fixed_plane`): the solid's support along
//!   the plane's normal, over every tilt between the ends. Its error is
//!   second order but for the real swing of the solid toward the plane.
//! - *A plane that turns with the tool* (`Stretch::turning_plane`): the
//!   support is constant and the obstacle's own size and distance from the
//!   axis point it is seen from give the error, first order in them and not
//!   in the tool's length (Lemma 2's windows, one for each obstacle).
//!
//! The same two tests on a node's box and on the slab its facets lie in
//! dismiss most of a fine mesh; a pass that touches the part leaves the few
//! facets at the contact. A stretch not proven is halved, until it is proven
//! or the tool standing at its middle is itself too near: then the move is
//! unproven there, or a gouge where the mesh lies deeper in the cutter than
//! the tolerance and the mesh's error.
use super::{SurfaceMesh, add, cross, dot, mul, sub};
use crate::{
    kinematics::{Pose, PoseMove, PosePiece},
    motion::Vec3,
    stock::CancelSignal,
    tool::{
        PreparedAssembly, PreparedCutter,
        profile::{Solid, square_to},
    },
};
use robust::{Coord, orient2d};
use std::sync::OnceLock;

pub(crate) mod opening;

/// The most facets in a leaf of the index.
const LEAF: usize = 4;
/// A traversal holds at most one waiting node a level, and the index halves
/// fewer than 2^32 facets.
const DEPTH: usize = 64;
/// Numeric safety: a stretch turning more than this (radians) either side of
/// its middle axis is halved without a test; the bounds are for less.
const MOST_TURN_RAD: f64 = 0.25;
/// Numeric safety: a stretch shorter than this share of the move is not
/// halved again; what is not proven by then is not proven.
const LEAST_SHARE: f64 = 1e-9;
/// Tries of `Stretch::parts` for a plane before a stretch counts as not
/// proven there (it settles within a few dozen).
const PLANE_TRIES: usize = 64;
/// Positions of a failed move at which its gouge is measured first.
const SAMPLES: usize = 32;
/// How much deeper than the depth reported for a pose (mm) any point of the
/// surface may still be.
const DEPTH_SLACK: f64 = 1e-8;
/// Numeric safety: the most cuts `ObliqueSurface::deepest` makes in one facet.
/// Each takes at least a third of what is left, so some sixty settle any.
const MOST_CUTS: usize = 256;

fn length(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
/// `v` along the unit vector `axis`, and its length across it.
fn split(v: Vec3, axis: Vec3) -> (f64, f64) {
    let h = dot(v, axis);
    (h, length(sub(v, mul(axis, h))))
}
fn unit(a: Vec3, what: &str) -> Result<Vec3, String> {
    let n = length(a);
    if !n.is_finite() || (n - 1.).abs() > 1e-9 {
        return Err(format!("{what} must be a unit vector, not {a:?}"));
    }
    Ok(mul(a, 1. / n))
}

/// The tool's frame: its axis up, the origin on it.
struct Frame {
    origin: Vec3,
    axes: [Vec3; 3],
}
impl Frame {
    /// A right-handed frame on a unit vector, the identity for +Z
    /// (T. Duff et al., "Building an Orthonormal Basis, Revisited", JCGT
    /// 6(1), 2017).
    fn new(origin: Vec3, w: Vec3) -> Self {
        let sign = 1f64.copysign(w[2]);
        let a = -1. / (sign + w[2]);
        let b = w[0] * w[1] * a;
        Self {
            origin,
            axes: [
                [1. + sign * w[0] * w[0] * a, sign * b, -sign * w[0]],
                [b, sign + w[1] * w[1] * a, -w[1]],
                w,
            ],
        }
    }
    fn local(&self, p: Vec3) -> Vec3 {
        let d = sub(p, self.origin);
        self.axes.map(|a| dot(d, a))
    }
    fn direction(&self, d: Vec3) -> Vec3 {
        add(
            add(mul(self.axes[0], d[0]), mul(self.axes[1], d[1])),
            mul(self.axes[2], d[2]),
        )
    }
    /// The half extents along the frame of a box of half extents `half`.
    fn extents(&self, half: Vec3) -> Vec3 {
        self.axes.map(|a| extent(a, half))
    }
}
/// Half the width of a box of half extents `half` along `n`.
fn extent(n: Vec3, half: Vec3) -> f64 {
    n[0].abs() * half[0] + n[1].abs() * half[1] + n[2].abs() * half[2]
}

#[derive(Clone, Copy)]
struct Node {
    center: Vec3,
    half: Vec3,
    /// Every vertex below lies between two planes of this normal, the
    /// facets' mean one.
    normal: Vec3,
    span: [f64; 2],
    /// A leaf's first facet; of an inner node (`count` 0), whose first child
    /// follows it, the second child.
    first: u32,
    count: u32,
}

/// A spatial index over a [`SurfaceMesh`], in the mesh's coordinates, for a
/// tool along any axis.
pub struct ObliqueSurface {
    triangles: Vec<[Vec3; 3]>,
    nodes: Vec<Node>,
    surface_error: f64,
    /// The largest coordinate, for the rounding guard.
    scale: f64,
    closed: OnceLock<bool>,
}

/// Where a cutter comes to rest on the surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObliqueContact {
    /// How far along the axis from the base point the tip rests.
    pub lift_mm: f64,
    /// The point of the surface it rests on.
    pub point: Vec3,
    /// The surface's unit normal there, toward the cutter: a facet's own; on
    /// an edge or a vertex the opposite of the cutter's outward normal.
    pub normal: Vec3,
}

/// What `ObliqueSurface::check_move` found.
#[derive(Clone, Debug, PartialEq)]
pub enum PoseClearance {
    /// Proven for the whole move.
    Clear,
    /// At the fraction `at` of the move the surface at `point` lies
    /// `depth_mm` inside the tool: beyond the gouge tolerance and the mesh's
    /// error for the cutting part, beyond the mesh's error for the neck,
    /// shank and holder. The tool must move back by at least that much.
    Gouge { at: f64, depth_mm: f64, point: Vec3 },
    /// Not proven from the fraction `at` on, and why.
    Unproven { at: f64, reason: String },
}

/// The cutting part as a filled solid.
fn filled(cutter: &PreparedCutter) -> Result<&Solid, String> {
    cutter.solid().ok_or_else(|| {
        format!(
            "cutter {}: a beam or an indexable cutter has no filled profile to rest on a surface; use a flat, ball, bull-nose, barrel or tapered ball cutter",
            cutter.definition().id
        )
    })
}

fn cancelled(cancel: &impl CancelSignal) -> Result<(), String> {
    if cancel.is_cancelled() {
        Err("surface check along a tool axis cancelled".into())
    } else {
        Ok(())
    }
}

struct Builder<'a> {
    mesh: &'a [[Vec3; 3]],
    order: Vec<u32>,
    centers: Vec<Vec3>,
    normals: Vec<Vec3>,
    nodes: Vec<Node>,
    guard: f64,
}
impl Builder<'_> {
    fn build(
        &mut self,
        range: std::ops::Range<usize>,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        cancelled(cancel)?;
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let mut middle = [min, max];
        let mut normal = [0.; 3];
        for &t in &self.order[range.clone()] {
            for p in self.mesh[t as usize] {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
            }
            let c = self.centers[t as usize];
            for k in 0..3 {
                middle[0][k] = middle[0][k].min(c[k]);
                middle[1][k] = middle[1][k].max(c[k]);
            }
            // Facets may face either way: add each to the side of the sum.
            let n = self.normals[t as usize];
            normal = if dot(normal, n) < 0. {
                sub(normal, n)
            } else {
                add(normal, n)
            };
        }
        let size = length(normal);
        let normal = if size > 0. {
            mul(normal, 1. / size)
        } else {
            [0., 0., 1.]
        };
        let mut span = [f64::INFINITY, f64::NEG_INFINITY];
        for &t in &self.order[range.clone()] {
            for p in self.mesh[t as usize] {
                let h = dot(p, normal);
                span = [span[0].min(h), span[1].max(h)];
            }
        }
        let at = self.nodes.len();
        let guard = self.guard;
        self.nodes.push(Node {
            center: std::array::from_fn(|k| (min[k] + max[k]) / 2.),
            half: std::array::from_fn(|k| (max[k] - min[k]) / 2. + guard),
            normal,
            span: [span[0] - guard, span[1] + guard],
            first: range.start as u32,
            count: range.len() as u32,
        });
        if range.len() <= LEAF {
            // The order within a leaf decides which of two equal contacts is
            // reported.
            self.order[range].sort_unstable();
            return Ok(());
        }
        let axis = (0..3)
            .max_by(|&i, &j| {
                (middle[1][i] - middle[0][i]).total_cmp(&(middle[1][j] - middle[0][j]))
            })
            .unwrap_or(0);
        let half = range.len() / 2;
        let centers = &self.centers;
        self.order[range.clone()].select_nth_unstable_by(half, |&a, &b| {
            centers[a as usize][axis]
                .total_cmp(&centers[b as usize][axis])
                .then(a.cmp(&b))
        });
        self.build(range.start..range.start + half, cancel)?;
        self.nodes[at].first = self.nodes.len() as u32;
        self.nodes[at].count = 0;
        self.build(range.start + half..range.end, cancel)
    }
}

/// The highest rest found so far, in the tool's frame.
struct Rest {
    lift: f64,
    point: Vec3,
    kind: RestKind,
}
#[derive(Clone, Copy)]
enum RestKind {
    Facet(Vec3),
    /// On an edge or a vertex: the slope a sharp corner of the cutter is met
    /// at (`Solid::lower_normal`).
    Edge(f64),
}

impl Rest {
    fn take(&mut self, lift: f64, point: Vec3, kind: RestKind) {
        if lift > self.lift {
            *self = Self { lift, point, kind };
        }
    }
    /// Raise the cutter to rest on the triangle `t`, given in its frame.
    fn raise(&mut self, solid: &Solid, rim: f64, lowest: f64, t: [Vec3; 3]) {
        // The cutter is nowhere lower than at its axis.
        if t[0][2].max(t[1][2]).max(t[2][2]) - lowest <= self.lift {
            return;
        }
        for v in t {
            let r = (v[0] * v[0] + v[1] * v[1]).sqrt();
            if r <= rim {
                self.take(v[2] - solid.lower_height(r), v, RestKind::Edge(0.));
            }
        }
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let run = (d[0] * d[0] + d[1] * d[1]).sqrt();
            if run == 0. {
                continue;
            }
            let d = d.map(|v| v / run);
            // The edge from its point nearest the tool axis, `w` from it.
            let from = a[0] * d[0] + a[1] * d[1];
            let w = (a[0] * d[1] - a[1] * d[0]).abs();
            if w > rim {
                continue;
            }
            let reach = ((rim - w) * (rim + w)).sqrt();
            let (low, high) = (from.max(-reach), (from + run).min(reach));
            if low > high {
                continue;
            }
            let slope = (b[2] - a[2]) / run;
            let best = solid.rest_on_line(w, slope.abs());
            let s = if slope < 0. { -best } else { best };
            // Concave along the edge: the nearest point of it is its best.
            let s = s.max(low).min(high);
            let r = (w * w + s * s).sqrt().min(rim);
            let share = ((s - from) / run).clamp(0., 1.);
            let p = add(a, mul(sub(b, a), share));
            let steep = if slope == 0. {
                0.
            } else {
                slope.abs() * r / s.abs()
            };
            self.take(p[2] - solid.lower_height(r), p, RestKind::Edge(steep));
        }
        let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let size = length(n);
        if size == 0. {
            return;
        }
        let n = mul(n, if n[2] < 0. { -1. / size } else { 1. / size });
        // A facet along the axis is met at its edges.
        if n[2] <= 1e-9 {
            return;
        }
        let across = (n[0] * n[0] + n[1] * n[1]).sqrt();
        let uphill = if across > 0. {
            [-n[0] / across, -n[1] / across]
        } else {
            [0.; 2]
        };
        // Where a straight piece of the profile lies in the facet, both of
        // its ends touch: each is tried.
        for p in solid.points_facing([across, -n[2]]).into_iter().flatten() {
            let q = uphill.map(|v| v * p[0]);
            let side = |i: usize| {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])
            };
            let s = [side(0), side(1), side(2)];
            if !(s.iter().all(|v| *v >= 0.) || s.iter().all(|v| *v <= 0.)) {
                continue;
            }
            let z = t[0][2] - ((q[0] - t[0][0]) * n[0] + (q[1] - t[0][1]) * n[1]) / n[2];
            self.take(z - p[1], [q[0], q[1], z], RestKind::Facet(n));
        }
    }
}

/// The tool over one stretch of a move, relative to the tip at its start.
struct Stretch {
    origin: Vec3,
    /// The tip at the end.
    travel: Vec3,
    /// The axes at the two ends and in the middle.
    ends: [Vec3; 2],
    axis: Vec3,
    /// Whether the axis turns at all.
    turns: bool,
    /// The largest angle from the middle axis.
    turn: f64,
    /// The tip's distance from its chord, and what each mm along the axis
    /// adds to it.
    tip_error: f64,
    bow: f64,
}

impl Stretch {
    fn new(piece: &PosePiece, fixed: bool, guard: f64) -> Self {
        Self {
            origin: piece.start.tip,
            travel: sub(piece.end.tip, piece.start.tip),
            ends: [piece.start.axis, piece.end.axis],
            axis: piece.axis,
            turns: !fixed,
            turn: if fixed { 0. } else { piece.axis_error_rad },
            tip_error: piece.tip_error_mm + guard,
            bow: if fixed { 0. } else { piece.axis_bow },
        }
    }
    /// The tool standing at one pose.
    fn still(pose: &Pose, guard: f64) -> Self {
        Self {
            origin: pose.tip,
            travel: [0.; 3],
            ends: [pose.axis; 2],
            axis: pose.axis,
            turns: false,
            turn: 0.,
            tip_error: guard,
            bow: 0.,
        }
    }
    /// The chord of the axis point `height` above the tip.
    fn chord(&self, height: f64) -> [Vec3; 2] {
        [
            mul(self.ends[0], height),
            add(self.travel, mul(self.ends[1], height)),
        ]
    }

    /// At least this far apart, throughout: the moving solid, and everything
    /// at `n . x >= lowest` for the unit vector `n`.
    ///
    /// The solid reaches `n . c + S(N) - h N` along `n`: `c` its axis point
    /// at a height `h`, `N = n . a` the part of `n` along its axis, `S` the
    /// support in that direction. `c` is within an error of its chord and `N`
    /// between its values at the ends, but for the bow of the axis. As a
    /// function of the angle from the axis, `S - h N` is the support of a
    /// convex profile seen from that axis point; between two angles such a
    /// support is at most what one point would give that reaches the larger
    /// of the two values at both: that value over the cosine of half the
    /// angle between them (a negative one is its own bound).
    fn fixed_plane(&self, solid: &Solid, n: Vec3, lowest: f64) -> f64 {
        if !self.turns {
            let (h, r) = split(n, self.axis);
            let reach = dot(n, self.travel).max(0.) + solid.support([r, h]);
            return lowest - reach - self.tip_error;
        }
        let at = self.ends.map(|a| dot(n, a));
        let low = (at[0].min(at[1]) - self.bow).clamp(-1., 1.);
        let high = (at[0].max(at[1]) + self.bow).clamp(-1., 1.);
        let across = |h: f64| ((1. - h) * (1. + h)).max(0.).sqrt();
        let (r_low, r_high) = (across(low), across(high));
        let support = [solid.support([r_low, low]), solid.support([r_high, high])];
        // The height that gives both ends the same value: about where the
        // solid touches the plane, whose own chord is then followed.
        let [bottom, top] = solid.heights();
        let height = if high - low > 1e-15 {
            ((support[1] - support[0]) / (high - low)).clamp(bottom, top)
        } else {
            bottom
        };
        let mut most = (support[0] - height * low).max(support[1] - height * high);
        if most > 0. {
            let whole = (low * high + r_low * r_high).clamp(-1., 1.);
            most /= ((1. + whole) / 2.).sqrt();
        }
        let chord = self.chord(height);
        let travel = dot(n, chord[0]).max(dot(n, chord[1]));
        lowest - travel - most - self.tip_error - height.abs() * self.bow
    }

    /// As `fixed_plane`, for a plane of normal `n` at the middle axis that
    /// turns with the tool, and an obstacle within `spread` of `points` and
    /// at `n . x >= lowest`.
    ///
    /// Turned with the axis, the solid's support along the normal does not
    /// change. A point `x` at `y = x - c` from the axis point at `height` is
    /// seen by the turned normal at `n . y` changed by at most
    /// `sin d (|N_h| r + N_r u) + (1 - cos d) |y|`: `d` the turn, `u` and `r`
    /// the parts of `y` along and across the axis (the first-order change of
    /// `n` is square to the turn's axis, which is square to the tool's).
    fn turning_plane(
        &self,
        solid: &Solid,
        n: Vec3,
        height: f64,
        lowest: f64,
        points: &[Vec3],
        spread: f64,
    ) -> f64 {
        let (h, r) = split(n, self.axis);
        let error = self.tip_error + height.abs() * self.bow;
        let chord = self.chord(height);
        let (mut up, mut out) = (0f64, 0f64);
        for p in points {
            for c in chord {
                let (u, v) = split(sub(*p, c), self.axis);
                (up, out) = (up.max(u.abs()), out.max(v));
            }
        }
        (up, out) = (up + spread + error, out + spread + error);
        let sway = self.turn * (h.abs() * out + r * up);
        let lean = self.turn * self.turn / 2. * (up + out);
        let travel = dot(n, chord[0]).max(dot(n, chord[1]));
        lowest - travel - (solid.support([r, h]) - height * h) - error - sway - lean
    }

    /// The direction from the solid, where on its way it is nearest `p`, to
    /// `p`: a good normal for a plane between them.
    fn toward(&self, solid: &Solid, p: Vec3) -> Vec3 {
        let (a, d) = (self.axis, self.travel);
        let along = dot(d, a);
        let across = dot(d, d) - along * along;
        let share = if across > 1e-18 {
            (dot(p, d) - dot(p, a) * along) / across
        } else if along != 0. {
            let [bottom, top] = solid.heights();
            (dot(p, a) - (bottom + top) / 2.) / along
        } else {
            0.
        };
        let q = sub(p, mul(d, share.clamp(0., 1.)));
        let (h, r) = split(q, a);
        let (_, n) = solid.separation([r, h]);
        let out = if r > 1e-12 {
            mul(sub(q, mul(a, h)), 1. / r)
        } else {
            square_to(a)
        };
        add(mul(out, n[0]), mul(a, n[1]))
    }
    /// A point of the solid on its axis, halfway along the stretch.
    fn inside(&self, solid: &Solid) -> Vec3 {
        let [bottom, top] = solid.heights();
        add(mul(self.travel, 0.5), mul(self.axis, (bottom + top) / 2.))
    }

    /// Everything below `node` stays more than `need` from the solid.
    fn node_clear(&self, solid: &Solid, need: f64, node: &Node) -> bool {
        let c = sub(node.center, self.origin);
        let toward = self.toward(solid, c);
        let lowest = dot(toward, c) - extent(toward, node.half);
        if self.fixed_plane(solid, toward, lowest) > need {
            return true;
        }
        let at = dot(node.normal, self.origin);
        let span = node.span.map(|v| v - at);
        let beyond = dot(node.normal, self.inside(solid)) > (span[0] + span[1]) / 2.;
        let (n, lowest_slab) = if beyond {
            (mul(node.normal, -1.), -span[1])
        } else {
            (node.normal, span[0])
        };
        if self.fixed_plane(solid, n, lowest_slab) > need {
            return true;
        }
        if !self.turns {
            return false;
        }
        let height = dot(sub(c, mul(self.travel, 0.5)), self.axis);
        let spread = length(node.half);
        self.turning_plane(solid, toward, height, lowest, &[c], spread) > need
            || self.turning_plane(solid, n, height, lowest_slab, &[c], spread) > need
    }

    /// The triangle stays more than `need` from the solid.
    fn triangle_clear(&self, solid: &Solid, need: f64, t: &[Vec3; 3]) -> bool {
        let t = t.map(|p| sub(p, self.origin));
        let middle = mul(add(add(t[0], t[1]), t[2]), 1. / 3.);
        let height = dot(sub(middle, mul(self.travel, 0.5)), self.axis);
        let parts = |n: Vec3| {
            let lowest = dot(n, t[0]).min(dot(n, t[1])).min(dot(n, t[2]));
            self.fixed_plane(solid, n, lowest) > need
                || (self.turns && self.turning_plane(solid, n, height, lowest, &t, 0.) > need)
        };
        let inside = self.inside(solid);
        let facet = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let size = length(facet);
        if size > 0. {
            let side = dot(facet, sub(inside, t[0]));
            if parts(mul(facet, if side > 0. { -1. / size } else { 1. / size })) {
                return true;
            }
        }
        if parts(self.toward(solid, middle)) {
            return true;
        }
        // The shortest way between the two (E. G. Gilbert, D. W. Johnson and
        // S. S. Keerthi, IEEE J. Robotics and Automation 4(2), 1988), on the
        // solid at the middle axis along its chord: each step's direction is
        // tried as the normal, and the least distance so far, once within
        // `need`, ends it.
        let [bottom, top] = solid.heights();
        let seen = height.clamp(bottom, top);
        let chord = self.chord(seen).map(|c| sub(c, mul(self.axis, seen)));
        let mut simplex = [sub(middle, inside); 4];
        let mut count = 1;
        let mut v = simplex[0];
        let mut distance = f64::INFINITY;
        for _ in 0..PLANE_TRIES {
            let now = length(v);
            // Also refuses a distance that is not a number.
            if !(now > need && now < distance) {
                return false;
            }
            distance = now;
            let n = mul(v, 1. / now);
            if parts(n) {
                return true;
            }
            let near = t
                .into_iter()
                .min_by(|a, b| dot(n, *a).total_cmp(&dot(n, *b)))
                .unwrap_or(t[0]);
            let (h, r) = split(n, self.axis);
            let p = solid.support_point([r, h]);
            let out = if r > 1e-12 {
                mul(sub(n, mul(self.axis, h)), 1. / r)
            } else {
                square_to(self.axis)
            };
            let tip = if dot(n, chord[1]) > dot(n, chord[0]) {
                chord[1]
            } else {
                chord[0]
            };
            let far = add(tip, add(mul(out, p[0]), mul(self.axis, p[1])));
            simplex[count] = sub(near, far);
            count += 1;
            v = nearest_origin(&mut simplex, &mut count);
        }
        false
    }
}

/// The point nearest the origin of the segment, triangle or tetrahedron of
/// the first `count` points, which are cut down to those that hold it (all
/// four when the origin is inside).
fn nearest_origin(points: &mut [Vec3; 4], count: &mut usize) -> Vec3 {
    let (v, kept) = match *count {
        1 => (points[0], 1),
        2 => {
            let (a, b) = (points[0], points[1]);
            let d = sub(b, a);
            let t = -dot(a, d) / dot(d, d);
            if t >= 1. {
                (b, 2)
            } else if t > 0. {
                (add(a, mul(d, t)), 3)
            } else {
                (a, 1)
            }
        }
        3 => nearest_on_triangle([points[0], points[1], points[2]]),
        _ => {
            let mut best: Option<(f64, Vec3, u8)> = None;
            for [i, j, k, other] in [[0, 1, 2, 3], [0, 1, 3, 2], [0, 2, 3, 1], [1, 2, 3, 0]] {
                let t = [points[i], points[j], points[k]];
                let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
                let (origin, corner) = (-dot(t[0], n), dot(sub(points[other], t[0]), n));
                // The origin is beyond this face, or the four are flat.
                if origin * corner < 0. || corner == 0. {
                    let (v, kept) = nearest_on_triangle(t);
                    let mut named = 0u8;
                    for (bit, name) in [i, j, k].into_iter().enumerate() {
                        named |= ((kept >> bit) & 1) << name;
                    }
                    let size = dot(v, v);
                    if best.is_none_or(|(least, _, _)| size < least) {
                        best = Some((size, v, named));
                    }
                }
            }
            match best {
                Some((_, v, kept)) => (v, kept),
                None => ([0.; 3], 15),
            }
        }
    };
    let mut to = 0;
    for from in 0..*count {
        if (kept >> from) & 1 == 1 {
            points[to] = points[from];
            to += 1;
        }
    }
    *count = to;
    v
}

/// The point of a triangle nearest the origin, and the corners that hold it
/// as bits (C. Ericson, "Real-Time Collision Detection", 5.1.5).
fn nearest_on_triangle([a, b, c]: [Vec3; 3]) -> (Vec3, u8) {
    let (ab, ac) = (sub(b, a), sub(c, a));
    let (d1, d2) = (-dot(ab, a), -dot(ac, a));
    if d1 <= 0. && d2 <= 0. {
        return (a, 1);
    }
    let (d3, d4) = (-dot(ab, b), -dot(ac, b));
    if d3 >= 0. && d4 <= d3 {
        return (b, 2);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        return (add(a, mul(ab, d1 / (d1 - d3))), 3);
    }
    let (d5, d6) = (-dot(ab, c), -dot(ac, c));
    if d6 >= 0. && d5 <= d6 {
        return (c, 4);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        return (add(a, mul(ac, d2 / (d2 - d6))), 5);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && d4 >= d3 && d5 >= d6 {
        let t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (add(b, mul(sub(c, b), t)), 6);
    }
    let whole = 1. / (va + vb + vc);
    (add(a, add(mul(ab, vb * whole), mul(ac, vc * whole))), 7)
}

/// The depth under a plane beside a solid, at points given from the tool's tip.
/// The solid lies wholly on the plane's inner side, so no point is deeper in
/// the solid than under the plane.
#[derive(Clone, Copy)]
struct Under {
    normal: Vec3,
    at_tip: f64,
}
impl Under {
    fn depth(&self, p: Vec3) -> f64 {
        self.at_tip - dot(self.normal, p)
    }
    /// At least as deep as every point of the surface below `node`: they are
    /// in its box, and in its slab, whose normal's share of the plane's own is
    /// taken from the slab and only the rest from the box. The slab tells of
    /// a wall that lies in the plane, however large it is.
    fn node(&self, node: &Node, tip: Vec3) -> f64 {
        let center = sub(node.center, tip);
        let boxed = self.depth(center) + extent(self.normal, node.half);
        let along = dot(self.normal, node.normal);
        let rest = sub(self.normal, mul(node.normal, along));
        let near = node.span[usize::from(along <= 0.)] - dot(node.normal, tip);
        let slab = self.at_tip - along * near - dot(rest, center) + extent(rest, node.half);
        boxed.min(slab)
    }
}

/// What of a facet may still be deeper than the deepest point found: a convex
/// polygon in the shares `[s, t]` of the point `a + s (b - a) + t (c - a)`.
/// A facet without area has them too.
struct Left {
    corners: Vec<[f64; 2]>,
    cut: Vec<[f64; 2]>,
}
impl Left {
    /// Cut it down to what is deeper than `least` under a plane, given the
    /// depths under it at the facet's corners.
    fn keep(&mut self, [a, b, c]: Vec3, least: f64) {
        let over = |[s, t]: [f64; 2]| a + s * (b - a) + t * (c - a) - least;
        self.cut.clear();
        let Some(&last) = self.corners.last() else {
            return;
        };
        let (mut from, mut was) = (last, over(last));
        for &to in &self.corners {
            let is = over(to);
            if (was > 0.) != (is > 0.) {
                let share = was / (was - is);
                self.cut
                    .push(std::array::from_fn(|k| from[k] + share * (to[k] - from[k])));
            }
            if is > 0. {
                self.cut.push(to);
            }
            (from, was) = (to, is);
        }
        std::mem::swap(&mut self.corners, &mut self.cut);
    }
    /// Its centre of gravity: a cut through there leaves at most 1 - 1/e of a
    /// convex area (B. Gruenbaum, "Partitions of mass-distributions and of
    /// convex bodies by hyperplanes", Pacific J. Math. 10(4), 1960).
    fn center(&self) -> [f64; 2] {
        let first = self.corners[0];
        let (mut area, mut sum, mut mean, mut reach) = (0f64, [0.; 2], [0.; 2], 0f64);
        for w in self.corners.windows(2) {
            let [p, q] = [w[0], w[1]].map(|v| [v[0] - first[0], v[1] - first[1]]);
            let part = p[0] * q[1] - p[1] * q[0];
            area += part;
            reach = reach.max(q[0] * q[0] + q[1] * q[1]);
            for k in 0..2 {
                sum[k] += part * (p[k] + q[k]) / 3.;
                mean[k] += q[k] / self.corners.len() as f64;
            }
        }
        // Too thin for its area to be told from rounding: its corners' mean.
        let from = if area.abs() > 1e-12 * reach {
            sum.map(|v| v / area)
        } else {
            mean
        };
        [first[0] + from[0], first[1] + from[1]]
    }
}

/// One solid of the assembly in a proof.
struct Body<'a> {
    name: &'a str,
    /// The solid as it is.
    real: Solid,
    /// The solid the proof moves: for the cutting part, its core.
    proven: Solid,
    /// It stays more than this from the mesh.
    need: f64,
    /// How deep in the part it may be: the gouge tolerance, for the cutting
    /// part only.
    tolerance: Option<f64>,
    /// `real` is the tool's own shape, not a solid around it.
    exact: bool,
}

/// Where a proof stopped.
struct Stop {
    at: f64,
    /// The work limit, not the tool, stopped it.
    spent: bool,
}

/// What the proofs of a move's bodies against the facets came to.
enum Apart {
    /// Nothing the tool sweeps meets a facet; the lowest and highest height
    /// over the tip of what was proven of its cutting part.
    Proven([f64; 2]),
    Stopped(PoseClearance),
    /// A proof stopped and the caller asked only whether the move is clear.
    NotClear,
}

/// Some of a part's facets, and how deep the cutting part may come into them.
pub(crate) struct PartPiece<'a> {
    pub name: &'static str,
    pub surface: &'a ObliqueSurface,
    pub depth_mm: f64,
    /// For a wall that the cutter's side is let into: how deep its end may
    /// come, which is what the rest of the part allows. None: `depth_mm` holds
    /// for the whole cutting part.
    pub end_mm: Option<f64>,
}
impl PartPiece<'_> {
    /// The proof of `check_move` that nothing the tool sweeps meets a facet.
    fn apart(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Apart, String> {
        self.apart_inner(tool, pose, clearance_mm, max_tests, cancel, true)
    }

    fn apart_inner(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
        explain: bool,
    ) -> Result<Apart, String> {
        let (surface, gouge_tolerance_mm) = (self.surface, self.depth_mm);
        if !(gouge_tolerance_mm.is_finite() && gouge_tolerance_mm > 0.) {
            return Err(format!(
                "gouge_tolerance_mm {gouge_tolerance_mm} must be finite and positive"
            ));
        }
        if !(clearance_mm.is_finite() && clearance_mm >= 0.) {
            return Err(format!(
                "clearance_mm {clearance_mm} must be finite and not negative"
            ));
        }
        let definition = tool.definition();
        let start = pose.pose(0.)?;
        let mut check = Check {
            pose,
            fixed: pose.fixed_axis(),
            guard: surface
                .guard(start.tip)
                .max(surface.guard(pose.pose(1.)?.tip)),
            tests: 0,
            max_tests,
            cancel,
        };
        let error = surface.surface_error;
        let cutting = |real: Solid, top_share: f64, exact: bool| Body {
            name: "cutting part",
            real,
            // Without a core the cutter is proven as it is: clear of the
            // part it still may be, touching it not.
            proven: self
                .end_mm
                .map_or_else(
                    || real.core(gouge_tolerance_mm, top_share),
                    |end| real.side_core(gouge_tolerance_mm, end, top_share),
                )
                .unwrap_or(real),
            need: error,
            tolerance: Some(gouge_tolerance_mm),
            exact,
        };
        let core;
        if let Some(real) = tool.cutter().solid() {
            let body = cutting(*real, tool.cutter().top_share(), true);
            if let Some(stop) = surface.prove(&body, &mut check)? {
                return if explain {
                    Ok(Apart::Stopped(surface.explain(&body, stop, &check)?))
                } else {
                    cancelled(check.cancel)?;
                    Ok(Apart::NotClear)
                };
            }
            core = body.proven;
        } else if let Some(shape) = tool.cutter().indexable() {
            // Its inserts leave the middle uncut: filled cylinders around
            // what they sweep prove it clear, and never a gouge.
            for region in &shape.cutting().definition().regions {
                let [r, z] = region.bounds();
                let body = cutting(Solid::frustum(z, [r[1]; 2]), 1., false);
                if let Some(stop) = surface.prove(&body, &mut check)? {
                    return if explain {
                        Ok(Apart::Stopped(surface.explain(&body, stop, &check)?))
                    } else {
                        cancelled(check.cancel)?;
                        Ok(Apart::NotClear)
                    };
                }
            }
            let radius = definition.cutter.diameter_mm / 2.;
            core = Solid::frustum(shape.cutting().bounds()[1], [radius; 2]);
        } else {
            return Err(format!(
                "tool {}: a plasma arc or laser beam cuts through the part and has no solid cutter to prove clear of it",
                definition.id
            ));
        }
        if let Some((body, stop)) = surface.assembly_stops(tool, clearance_mm, &mut check)? {
            return if explain {
                Ok(Apart::Stopped(surface.explain(&body, stop, &check)?))
            } else {
                cancelled(check.cancel)?;
                Ok(Apart::NotClear)
            };
        }
        Ok(Apart::Proven(core.heights()))
    }
}

/// What the parts of one check share.
struct Check<'a, C> {
    pose: &'a PoseMove,
    fixed: bool,
    guard: f64,
    tests: usize,
    max_tests: usize,
    cancel: &'a C,
}

impl ObliqueSurface {
    /// Index `mesh`. Facets may face either way; those without area still
    /// count, as the edges they are.
    pub fn new(mesh: &SurfaceMesh, cancel: &impl CancelSignal) -> Result<Self, String> {
        mesh.validate_input(0., 1.)?;
        let count = mesh.triangles.len();
        if count > u32::MAX as usize / 2 {
            return Err(format!(
                "surface mesh triangle count {count} is more than the index holds; use a coarser mesh"
            ));
        }
        let vector = std::mem::size_of::<Vec3>() as u128;
        // A mesh of more than one leaf has at least LEAF / 2 facets in each,
        // so no more nodes than facets.
        crate::resources::check_memory(
            (count as u128 + 1) * (5 * vector + std::mem::size_of::<Node>() as u128 + 4),
            "surface index",
        )?;
        let mut scale = 1f64;
        let mut centers = Vec::with_capacity(count);
        let mut normals = Vec::with_capacity(count);
        for (i, t) in mesh.triangles.iter().enumerate() {
            if i % 65536 == 0 {
                cancelled(cancel)?;
            }
            for v in t.iter().flatten() {
                if !v.is_finite() || v.abs() > 1e6 {
                    return Err("surface vertices must be finite and within 1e6 mm".into());
                }
                scale = scale.max(v.abs());
            }
            centers.push(mul(add(add(t[0], t[1]), t[2]), 1. / 3.));
            normals.push(cross(sub(t[1], t[0]), sub(t[2], t[0])));
        }
        let mut builder = Builder {
            mesh: &mesh.triangles,
            order: (0..count as u32).collect(),
            centers,
            normals,
            nodes: Vec::with_capacity(count),
            guard: 64. * f64::EPSILON * scale,
        };
        builder.build(0..count, cancel)?;
        Ok(Self {
            triangles: builder
                .order
                .iter()
                .map(|&t| mesh.triangles[t as usize])
                .collect(),
            nodes: builder.nodes,
            surface_error: mesh.surface_error_mm,
            scale,
            closed: OnceLock::new(),
        })
    }

    /// The mesh's declared error, which `drop` leaves to its caller.
    pub fn surface_error_mm(&self) -> f64 {
        self.surface_error
    }

    /// The least `lift` at which the cutter, its tip at `base + lift * axis`
    /// and the unit vector `axis` from its tip to the spindle, keeps
    /// `allowance_mm` off the surface as meshed (add the mesh's own error to
    /// it where the part is meant). As with any drop cutter the tool comes
    /// down the axis from outside: the cutting part counts as reaching up
    /// without end, so nothing above the contact is in its way. None: the
    /// surface is nowhere below or above it.
    pub fn drop(
        &self,
        cutter: &PreparedCutter,
        base: Vec3,
        axis: Vec3,
        allowance_mm: f64,
    ) -> Result<Option<ObliqueContact>, String> {
        let solid = filled(cutter)?;
        if !(allowance_mm.is_finite() && (0. ..=1e6).contains(&allowance_mm)) {
            return Err(format!(
                "allowance_mm {allowance_mm} must be finite and not negative"
            ));
        }
        if base.iter().any(|v| !v.is_finite() || v.abs() > 1e6) {
            return Err("the base point must be finite and within 1e6 mm".into());
        }
        let axis = unit(axis, "the tool axis")?;
        let solid = solid.grown(allowance_mm);
        let (rim, lowest) = (solid.rim(), solid.heights()[0]);
        let frame = Frame::new(base, axis);
        let guard = self.guard(base);
        // No facet below the node can lift the cutter higher than this.
        let bound = |node: &Node| {
            let c = frame.local(node.center);
            let e = frame.extents(node.half);
            let gap = [(c[0].abs() - e[0]).max(0.), (c[1].abs() - e[1]).max(0.)];
            let near = (gap[0] * gap[0] + gap[1] * gap[1]).sqrt();
            if near > rim {
                return f64::NEG_INFINITY;
            }
            let top = c[2] + e[2] - solid.lower_height(near);
            // Nor than the plane over all of them, where that is not steep.
            let up = dot(node.normal, axis);
            if up.abs() < 0.05 {
                return top;
            }
            let (n, height) = if up > 0. {
                (node.normal, node.span[1])
            } else {
                (mul(node.normal, -1.), -node.span[0])
            };
            let across = ((1. - up) * (1. + up)).max(0.).sqrt();
            let rest = height - dot(n, base) + solid.support([across, -up.abs()]);
            top.min(rest / up.abs())
        };
        let mut rest = Rest {
            lift: f64::NEG_INFINITY,
            point: [0.; 3],
            kind: RestKind::Edge(0.),
        };
        let mut stack = [(0u32, 0f64); DEPTH];
        stack[0].1 = bound(&self.nodes[0]);
        let mut waiting = 1;
        while waiting > 0 {
            waiting -= 1;
            let (at, most) = stack[waiting];
            if most == f64::NEG_INFINITY || most + guard <= rest.lift {
                continue;
            }
            let node = &self.nodes[at as usize];
            if node.count > 0 {
                let first = node.first as usize;
                for t in &self.triangles[first..first + node.count as usize] {
                    rest.raise(&solid, rim, lowest, t.map(|p| frame.local(p)));
                }
                continue;
            }
            let pair = [at + 1, node.first].map(|i| (i, bound(&self.nodes[i as usize])));
            // The higher first: it cuts off the most.
            let [low, high] = if pair[0].1 > pair[1].1 {
                [pair[1], pair[0]]
            } else {
                pair
            };
            stack[waiting] = low;
            stack[waiting + 1] = high;
            waiting += 2;
        }
        if rest.lift == f64::NEG_INFINITY {
            return Ok(None);
        }
        let normal = match rest.kind {
            RestKind::Facet(n) => n,
            RestKind::Edge(steep) => {
                let p = rest.point;
                let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
                let n = solid.lower_normal(r, steep);
                if r > 0. {
                    [-n[0] * p[0] / r, -n[0] * p[1] / r, -n[1]]
                } else {
                    [0., 0., 1.]
                }
            }
        };
        Ok(Some(ObliqueContact {
            lift_mm: rest.lift,
            point: add(base, frame.direction(rest.point)),
            normal: frame.direction(normal),
        }))
    }

    /// Whether the cutting part, standing at `pose` and grown by
    /// `allowance_mm`, comes no deeper than `depth_mm` into the surface as
    /// meshed, measured square to its own side. Decided as `check_move`
    /// decides it, on the core of the grown cutter: at a sharp corner that
    /// asks for more (`Solid::core`), never for less.
    pub(crate) fn admits(
        &self,
        cutter: &PreparedCutter,
        pose: &PoseMove,
        allowance_mm: f64,
        depth_mm: f64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let real = filled(cutter)?.grown(allowance_mm);
        let error = self.surface_error;
        let body = Body {
            name: "cutting part",
            real,
            proven: real
                .core(depth_mm + error, cutter.top_share())
                .unwrap_or(real),
            need: error,
            tolerance: Some(depth_mm + error),
            exact: true,
        };
        let mut check = Check {
            pose,
            fixed: pose.fixed_axis(),
            guard: self.guard(pose.pose(0.)?.tip),
            tests: 0,
            max_tests: usize::MAX,
            cancel,
        };
        Ok(self.prove(&body, &mut check)?.is_none())
    }

    /// How deep the surface as meshed comes into the cutting part, grown by
    /// `allowance_mm`, with its tip at `tip`: the greatest distance of a point
    /// of the surface from the cutter's side. Negative: how near it comes.
    pub(crate) fn depth(
        &self,
        cutter: &PreparedCutter,
        tip: Vec3,
        axis: Vec3,
        allowance_mm: f64,
    ) -> Result<f64, String> {
        let axis = unit(axis, "the tool axis")?;
        let solid = filled(cutter)?.grown(allowance_mm);
        Ok(self.deepest(&solid, &Pose { tip, axis }, None).0)
    }

    fn guard(&self, near: Vec3) -> f64 {
        let scale = near.iter().fold(self.scale, |s, v| s.max(v.abs()));
        1024. * f64::EPSILON * scale
    }

    /// The proof of 8.4 over the whole of `pose`, which is in the mesh's
    /// coordinates: the cutting part comes no deeper than
    /// `gouge_tolerance_mm` into the part, the mesh's declared error counted
    /// against it, and the neck, shank and holder stay more than
    /// `clearance_mm` and that error away. The surface is a closed solid's,
    /// or the top of one: a tool wholly inside is a gouge.
    ///
    /// `max_tests` bounds the work: the stretches of the move and the
    /// triangles tested one by one. A move that uses it up is unproven.
    pub fn check_move(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        gouge_tolerance_mm: f64,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<PoseClearance, String> {
        let every = PartPiece {
            name: "part",
            surface: self,
            depth_mm: gouge_tolerance_mm,
            end_mm: None,
        };
        self.check_pieces(&[every], tool, pose, clearance_mm, max_tests, cancel)
            .map(|(found, _)| found)
    }

    /// Whether `check_move` proves the move clear, without running failure
    /// diagnostics (`explain`/`deepest`) when a proof stops.
    ///
    /// Enforces the exact same validation, cancellation, proof budget, and
    /// `outside` checks as `check_move`: returns `Ok(true)` if and only if
    /// `check_move` returns `Ok(PoseClearance::Clear)`.
    pub fn is_clear(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        gouge_tolerance_mm: f64,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let every = PartPiece {
            name: "part",
            surface: self,
            depth_mm: gouge_tolerance_mm,
            end_mm: None,
        };
        let Apart::Proven(heights) =
            every.apart_inner(tool, pose, clearance_mm, max_tests, cancel, false)?
        else {
            return Ok(false);
        };
        self.outside_clear(tool, pose, heights)
    }

    /// `check_move` where some faces of the part allow a deeper cut than the
    /// others: `pieces` are the part's facets, sorted, and `self` is all of
    /// them, which says on which side of the part the tool is. A gouge in any
    /// piece is one of the move; short of that a piece that is not proven
    /// leaves it unproven. With what was found, the name of its piece.
    ///
    /// The claim is the module's for each piece: the core for a wall's side
    /// lies inside the core for the rest of the part (`Solid::side_core`), so
    /// that one core stays off every facet.
    pub(crate) fn check_pieces(
        &self,
        pieces: &[PartPiece<'_>],
        tool: &PreparedAssembly,
        pose: &PoseMove,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(PoseClearance, &'static str), String> {
        let mut unproven = None;
        let mut proven = None;
        for piece in pieces {
            match piece.apart(tool, pose, clearance_mm, max_tests, cancel)? {
                Apart::Proven(heights) => proven = Some(heights),
                Apart::Stopped(found @ PoseClearance::Gouge { .. }) => {
                    return Ok((found, piece.name));
                }
                Apart::Stopped(found) => {
                    unproven.get_or_insert((found, piece.name));
                }
                Apart::NotClear => {
                    return Err("internal error: explain disabled in check_pieces".into());
                }
            }
        }
        match (unproven, proven) {
            (Some(found), _) => Ok(found),
            (None, Some(heights)) => Ok((self.outside(tool, pose, heights)?, "part")),
            (None, None) => Err("a part in pieces needs at least one".into()),
        }
    }

    /// Prove the neck, shank and holder `clearance_mm` and the mesh's error
    /// off every facet over the whole move, or say which of them stops where.
    fn assembly_stops<C: CancelSignal>(
        &self,
        tool: &PreparedAssembly,
        clearance_mm: f64,
        check: &mut Check<C>,
    ) -> Result<Option<(Body<'static>, Stop)>, String> {
        let (parts, around) = tool.noncutting_solids();
        let blunt = |name: &'static str, solid: &Solid| Body {
            name,
            real: *solid,
            proven: *solid,
            need: clearance_mm + self.surface_error,
            tolerance: None,
            exact: true,
        };
        // Usually one cylinder around all of it is far enough away. It has a
        // small share of the work, so that a close one costs little.
        let (spent, most) = (check.tests, check.max_tests);
        check.max_tests = most.min(spent.saturating_add(256));
        let whole = self.prove(&blunt("holder", around), check)?.is_none();
        (check.tests, check.max_tests) = (spent, most);
        if !whole {
            for part in parts {
                let body = blunt(part.name, &part.solid);
                if let Some(stop) = self.prove(&body, check)? {
                    return Ok(Some((body, stop)));
                }
            }
        }
        Ok(None)
    }

    fn outside_clear(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        [bottom, top]: [f64; 2],
    ) -> Result<bool, String> {
        let start = pose.pose(0.)?;
        let (_, around) = tool.noncutting_solids();
        let middle = (bottom + top) / 2.;
        let (crossings, first) = self.crossings(&start, middle);
        Ok(crossings % 2 == 0 && first >= around.heights()[1])
    }

    /// The other half of `check_move`: a tool whose every sweep is clear of
    /// the facets, its cutting part proven between two `heights` over the
    /// tip, is outside the part and not wholly inside it.
    fn outside(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        [bottom, top]: [f64; 2],
    ) -> Result<PoseClearance, String> {
        let definition = tool.definition();
        let start = pose.pose(0.)?;
        let (_, around) = tool.noncutting_solids();
        // Nothing the tool swept meets the surface, so all of it is on one
        // side: the part's, when the way out along the axis crosses the
        // surface an odd number of times.
        let middle = (bottom + top) / 2.;
        let (crossings, first) = self.crossings(&start, middle);
        if crossings % 2 == 1 {
            if self.is_closed()? {
                return Ok(PoseClearance::Gouge {
                    at: 0.,
                    depth_mm: first,
                    point: start.tip,
                });
            }
            return Ok(PoseClearance::Unproven {
                at: 0.,
                reason: format!(
                    "tool {} is under the surface along its own axis, and the mesh is not closed, so which side is the part cannot be told; give a closed mesh of the part",
                    definition.id
                ),
            });
        }
        if first < around.heights()[1] {
            return Ok(PoseClearance::Unproven {
                at: 0.,
                reason: format!(
                    "the surface passes through tool {} where its cutting part ends, {first:.4} mm above the tip; use a longer cutting length or neck",
                    definition.id
                ),
            });
        }
        Ok(PoseClearance::Clear)
    }

    /// A triangle below that is not proven to stay `need` from the solid.
    fn blocking<C: CancelSignal>(
        &self,
        stretch: &Stretch,
        body: &Body,
        check: &mut Check<C>,
    ) -> Result<Option<u32>, String> {
        let mut stack = [0u32; DEPTH];
        let mut waiting = 1;
        let mut visits = 0u32;
        while waiting > 0 {
            waiting -= 1;
            let at = stack[waiting];
            visits = visits.wrapping_add(1);
            if visits.is_multiple_of(1024) {
                cancelled(check.cancel)?;
            }
            let node = &self.nodes[at as usize];
            if stretch.node_clear(&body.proven, body.need, node) {
                continue;
            }
            if node.count == 0 {
                stack[waiting] = node.first;
                stack[waiting + 1] = at + 1;
                waiting += 2;
                continue;
            }
            for t in node.first..node.first + node.count {
                check.tests += 1;
                if !stretch.triangle_clear(&body.proven, body.need, &self.triangles[t as usize]) {
                    return Ok(Some(t));
                }
            }
        }
        Ok(None)
    }

    /// Prove `body` clear over the whole move, or say where that stops.
    fn prove<C: CancelSignal>(
        &self,
        body: &Body,
        check: &mut Check<C>,
    ) -> Result<Option<Stop>, String> {
        // Stretches still to prove, the earliest last, each with a triangle
        // that stopped the stretch it is half of.
        let mut stack = [(0f64, 0f64, u32::MAX); DEPTH];
        stack[0] = (0., 1., u32::MAX);
        let mut waiting = 1;
        while waiting > 0 {
            waiting -= 1;
            let (from, to, suspect) = stack[waiting];
            cancelled(check.cancel)?;
            check.tests += 1;
            let middle = from + (to - from) / 2.;
            let piece = check.pose.piece(from, to)?;
            let standing =
                check.fixed && piece.start.tip == piece.end.tip && piece.tip_error_mm == 0.;
            let blocked = if !check.fixed && piece.axis_error_rad > MOST_TURN_RAD {
                None
            } else {
                let stretch = Stretch::new(&piece, check.fixed, check.guard);
                let again = suspect != u32::MAX
                    && !stretch.triangle_clear(
                        &body.proven,
                        body.need,
                        &self.triangles[suspect as usize],
                    );
                let blocked = if again {
                    Some(suspect)
                } else {
                    self.blocking(&stretch, body, check)?
                };
                if blocked.is_none() {
                    continue;
                }
                blocked
            };
            if let Some(t) = blocked
                && (standing
                    || to - from < LEAST_SHARE
                    || !Stretch::still(&check.pose.pose(middle)?, check.guard).triangle_clear(
                        &body.proven,
                        body.need,
                        &self.triangles[t as usize],
                    ))
            {
                return Ok(Some(Stop {
                    at: middle,
                    spent: false,
                }));
            }
            if check.tests >= check.max_tests {
                return Ok(Some(Stop {
                    at: from,
                    spent: true,
                }));
            }
            let suspect = blocked.unwrap_or(suspect);
            stack[waiting] = (middle, to, suspect);
            stack[waiting + 1] = (from, middle, suspect);
            waiting += 2;
        }
        Ok(None)
    }

    /// How deep the surface comes into `solid` at a pose, and the point that
    /// does; negative, how near it comes. At least that deep: a point of the
    /// surface is there; and nowhere more than `DEPTH_SLACK` deeper. `known`:
    /// a point of the surface to begin with, such as the deepest at a pose
    /// close by, which leaves little to search.
    ///
    /// Depth is the least of the depths under all planes beside the solid
    /// (`Solid::separation`), so the plane met at any point bounds it
    /// everywhere. A node or a facet that some plane says is no deeper than
    /// the point found is done with. In a facet that is not, the planes met
    /// cut away what is no deeper, each at the middle of what the others
    /// left, until nothing is left (Levin's method of central sections).
    fn deepest(&self, solid: &Solid, pose: &Pose, known: Option<Vec3>) -> (f64, Vec3) {
        let frame = Frame::new(pose.tip, pose.axis);
        // How deep a point is, and the plane that says so.
        let look = |p: Vec3| {
            #[cfg(test)]
            tests::LOOKS.with(|n| n.set(n.get() + 1));
            let [x, y, h] = frame.local(p);
            let r = (x * x + y * y).sqrt();
            let (apart, n) = solid.separation([r, h]);
            let way = if r > 0. { [x / r, y / r] } else { [1., 0.] };
            let under = Under {
                normal: frame.direction([n[0] * way[0], n[0] * way[1], n[1]]),
                at_tip: n[0] * r + n[1] * h - apart,
            };
            (-apart, under)
        };
        let mut point = known.unwrap_or(self.triangles[0][0]);
        let (mut deep, mut plane) = look(point);
        let mut left = Left {
            corners: Vec::with_capacity(16),
            cut: Vec::with_capacity(16),
        };
        let bound = |node: &Node, plane: &Under, least: f64| {
            let most = plane.node(node, pose.tip);
            if most <= least {
                return most;
            }
            most.min(look(node.center).1.node(node, pose.tip))
        };
        let mut stack = [(0u32, 0f64); DEPTH];
        stack[0].1 = f64::INFINITY;
        let mut waiting = 1;
        while waiting > 0 {
            waiting -= 1;
            let (at, most) = stack[waiting];
            let node = &self.nodes[at as usize];
            // The plane may be a later one than the node was put by with.
            if most.min(plane.node(node, pose.tip)) <= deep + DEPTH_SLACK {
                continue;
            }
            if node.count == 0 {
                let least = deep + DEPTH_SLACK;
                let pair = [at + 1, node.first]
                    .map(|i| (i, bound(&self.nodes[i as usize], &plane, least)));
                // The deeper first: it cuts off the most.
                let [low, high] = if pair[0].1 > pair[1].1 {
                    [pair[1], pair[0]]
                } else {
                    pair
                };
                for next in [low, high] {
                    if next.1 > least {
                        stack[waiting] = next;
                        waiting += 1;
                    }
                }
                continue;
            }
            let first = node.first as usize;
            for t in &self.triangles[first..first + node.count as usize] {
                let corners = t.map(|p| sub(p, pose.tip));
                let under = |plane: &Under| corners.map(|p| plane.depth(p));
                let depths = under(&plane);
                if depths.iter().all(|d| *d <= deep + DEPTH_SLACK) {
                    continue;
                }
                let mut met = [depths; 4];
                for (p, met) in t.iter().zip(&mut met[1..]) {
                    let (d, beside) = look(*p);
                    *met = under(&beside);
                    if d > deep {
                        (deep, point, plane) = (d, *p, beside);
                    }
                }
                left.corners.clear();
                left.corners.extend([[0., 0.], [1., 0.], [0., 1.]]);
                for depths in met {
                    left.keep(depths, deep + DEPTH_SLACK);
                }
                for _ in 0..MOST_CUTS {
                    if left.corners.is_empty() {
                        break;
                    }
                    let [u, v] = left.center();
                    let p = add(t[0], add(mul(sub(t[1], t[0]), u), mul(sub(t[2], t[0]), v)));
                    let (d, beside) = look(p);
                    if d > deep {
                        (deep, point, plane) = (d, p, beside);
                    }
                    left.keep(under(&beside), deep + DEPTH_SLACK);
                }
            }
        }
        (deep, point)
    }

    /// What a proof that stopped says: a gouge, where the tool at some
    /// position of the move is certainly in the part, or why it is unproven.
    fn explain<C: CancelSignal>(
        &self,
        body: &Body,
        stop: Stop,
        check: &Check<C>,
    ) -> Result<PoseClearance, String> {
        if stop.spent {
            return Ok(PoseClearance::Unproven {
                at: stop.at,
                reason: format!(
                    "the {}: the work limit of {} tests was used up before the move was proven; raise it, or split the move",
                    body.name, check.max_tests
                ),
            });
        }
        let mut worst = (
            stop.at,
            self.deepest(&body.real, &check.pose.pose(stop.at)?, None),
        );
        // Each pose begins with the deepest point of the one before it.
        let mut near = worst.1.1;
        // A tool that stands is as deep at any one share of its move as at
        // another: a third and a half of the way tell it from a full circle.
        let start = check.pose.pose(0.)?;
        let mut stands = check.fixed;
        for share in [1. / 3., 0.5, 1.] {
            stands &= check.pose.pose(share)?.tip == start.tip;
        }
        for i in (0..=SAMPLES).filter(|_| !stands) {
            cancelled(check.cancel)?;
            let s = i as f64 / SAMPLES as f64;
            let found = self.deepest(&body.real, &check.pose.pose(s)?, Some(near));
            near = found.1;
            if found.0 > worst.1.0 {
                worst = (s, found);
            }
        }
        // Between the positions either side of the deepest one.
        let reach = 1. / SAMPLES as f64;
        let (mut low, mut high) = ((worst.0 - reach).max(0.), (worst.0 + reach).min(1.));
        for _ in (0..24).filter(|_| !stands) {
            cancelled(check.cancel)?;
            let third = (high - low) / 3.;
            let tries = [low + third, high - third];
            let mut depths = [0.; 2];
            for (depth, s) in depths.iter_mut().zip(tries) {
                let found = self.deepest(&body.real, &check.pose.pose(s)?, Some(near));
                near = found.1;
                *depth = found.0;
                if found.0 > worst.1.0 {
                    worst = (s, found);
                }
            }
            if depths[0] < depths[1] {
                low = tries[0];
            } else {
                high = tries[1];
            }
        }
        let (at, (depth_mm, point)) = worst;
        let error = self.surface_error;
        if body.exact && depth_mm > body.tolerance.unwrap_or(0.) + error + check.guard {
            return Ok(PoseClearance::Gouge {
                at,
                depth_mm,
                point,
            });
        }
        let reason = match body.tolerance {
            None => format!(
                "the {} comes within {:.4} mm of the part, nearer than its clearance {:.4} mm and the mesh's error {error} mm; use a longer stickout or a slimmer holder, or tilt the tool away",
                body.name,
                (-depth_mm).max(0.),
                body.need - error
            ),
            Some(_) if !body.exact => format!(
                "the cylinders around the inserts come {:.4} mm past the part's surface; an indexable cutter's own cut is not proven along a turning or tilted axis: use a solid cutter there",
                depth_mm.max(0.)
            ),
            Some(tolerance) => format!(
                "the cutting part comes {:.4} mm past the part's surface, too near the gouge tolerance {tolerance} mm to prove with the mesh's error {error} mm (a sharp corner counts for sqrt(2) times its depth or more); use a mesh with a smaller surface_error_mm or a larger gouge tolerance, or move the tool off the part",
                depth_mm.max(0.)
            ),
        };
        Ok(PoseClearance::Unproven { at, reason })
    }

    /// How many times the tool axis crosses the surface above the height
    /// `from` over the tip, and the least height it does at. Decided exactly
    /// on the vertices as projected along the axis, a crossing on a shared
    /// edge or vertex counted once.
    fn crossings(&self, pose: &Pose, from: f64) -> (usize, f64) {
        let frame = Frame::new(pose.tip, pose.axis);
        let (mut count, mut first) = (0, f64::INFINITY);
        let mut stack = [0u32; DEPTH];
        let mut waiting = 1;
        while waiting > 0 {
            waiting -= 1;
            let at = stack[waiting];
            let node = &self.nodes[at as usize];
            let c = frame.local(node.center);
            let e = frame.extents(node.half);
            // Rounded alike, a vertex on the box's side may project outside.
            let slack = self.guard(pose.tip);
            if c[0].abs() > e[0] + slack || c[1].abs() > e[1] + slack || c[2] + e[2] < from - slack
            {
                continue;
            }
            if node.count == 0 {
                stack[waiting] = node.first;
                stack[waiting + 1] = at + 1;
                waiting += 2;
                continue;
            }
            let start = node.first as usize;
            for t in &self.triangles[start..start + node.count as usize] {
                let t = t.map(|p| frame.local(p));
                let around = |a: Vec3, b: Vec3| {
                    orient2d(
                        Coord { x: a[0], y: a[1] },
                        Coord { x: b[0], y: b[1] },
                        Coord { x: 0., y: 0. },
                    )
                };
                let mut inside = false;
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    if (a[1] > 0.) != (b[1] > 0.) {
                        let (low, high) = if a[1] > 0. { (b, a) } else { (a, b) };
                        inside ^= around(low, high) > 0.;
                    }
                }
                let shares = [around(t[1], t[2]), around(t[2], t[0]), around(t[0], t[1])];
                let whole = shares[0] + shares[1] + shares[2];
                if !inside || whole == 0. {
                    continue;
                }
                let height =
                    (shares[0] * t[0][2] + shares[1] * t[1][2] + shares[2] * t[2][2]) / whole;
                if height > from {
                    count += 1;
                    first = first.min(height);
                }
            }
        }
        (count, first)
    }

    /// Whether every edge of the mesh is shared: by an even number of facets,
    /// facing either way. Asked once, and only when a tool's side of the
    /// surface depends on it.
    fn is_closed(&self) -> Result<bool, String> {
        if let Some(closed) = self.closed.get() {
            return Ok(*closed);
        }
        crate::resources::check_memory(
            self.triangles.len() as u128 * 3 * std::mem::size_of::<[[u64; 3]; 2]>() as u128,
            "surface edges",
        )?;
        let mut edges = Vec::with_capacity(self.triangles.len() * 3);
        for t in &self.triangles {
            // One zero, whatever its sign.
            let corners = t.map(|p| p.map(|v| (v + 0.).to_bits()));
            for k in 0..3 {
                let (a, b) = (corners[k], corners[(k + 1) % 3]);
                edges.push(if a < b { [a, b] } else { [b, a] });
            }
        }
        edges.sort_unstable();
        let closed = edges
            .chunk_by(|a, b| a == b)
            .all(|same| same.len().is_multiple_of(2));
        Ok(*self.closed.get_or_init(|| closed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tool::*;

    std::thread_local! {
        /// Points whose depth `deepest` worked out.
        pub(super) static LOOKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    fn index(triangles: Vec<[Vec3; 3]>) -> ObliqueSurface {
        let mesh = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: triangles.into(),
            surface_error_mm: 0.003,
            source: serde_json::Value::Null,
        };
        ObliqueSurface::new(&mesh, &|| false).unwrap()
    }
    fn cutter(shape: CutterShape) -> Cutter {
        Cutter {
            id: "cutter".into(),
            name: "test".into(),
            shape,
            diameter_mm: 6.,
            cutting_length_mm: 12.,
            overall_length_mm: 60.,
            shank_diameter_mm: 6.,
            flutes: 2,
            center_cutting: true,
            material: "carbide".into(),
            neck: None,
        }
    }
    fn shapes() -> Vec<Solid> {
        let mut all: Vec<_> = [
            CutterShape::Flat,
            CutterShape::Ball,
            CutterShape::Bull {
                corner_radius_mm: 1.,
            },
        ]
        .into_iter()
        .map(|shape| *cutter(shape).prepare().unwrap().solid().unwrap())
        .collect();
        all.push(Solid::frustum([0., 9.], [0.5, 4.]));
        all
    }

    /// The greatest value of a concave function on `[lo, hi]`, by golden
    /// section.
    fn peak(mut f: impl FnMut(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
        let share = (5f64.sqrt() - 1.) / 2.;
        let mut best = f(lo).max(f(hi));
        for _ in 0..44 {
            let [a, b] = [hi - share * (hi - lo), lo + share * (hi - lo)];
            let [y, z] = [f(a), f(b)];
            best = best.max(y).max(z);
            if y < z {
                lo = a;
            } else {
                hi = b;
            }
        }
        best
    }
    fn depth(solid: &Solid, pose: &Pose, p: Vec3) -> f64 {
        let (h, r) = split(sub(p, pose.tip), pose.axis);
        -solid.separation([r, h]).0
    }

    /// Against a search of every facet by itself, which knows nothing of
    /// planes, nodes or what was found before: over random facets, large and
    /// thin and without area, and round and flat cutters inside and beside
    /// them, from no point, a point far off and the deepest itself.
    #[test]
    fn the_deepest_point_is_the_deepest_of_every_facet() {
        let mut state = 0x5eed_0007u64;
        let mut r = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 52) as f64 - 1.
        };
        let (mut inside, mut beside) = (0, 0);
        for case in 0..100 {
            let mut facets = vec![];
            for k in 0..12 {
                let mut at = || [8. * r(), 8. * r(), 8. * r()];
                let a = at();
                let size = [1., 0.05, 4.][k % 3];
                let b = add(a, mul(at(), size));
                let c = match k % 4 {
                    // Without area, and a wall square to an upright tool.
                    0 => add(a, mul(sub(b, a), 0.3)),
                    1 => [b[0], b[1], a[2] + 5.],
                    _ => add(a, mul(at(), size)),
                };
                facets.push([a, b, c]);
            }
            let surface = index(facets.clone());
            let axis = [0.3 * r(), 0.3 * r(), 1.];
            // Every other tool stands upright, square on to the walls.
            let axis = if case % 2 == 0 { [0., 0., 1.] } else { axis };
            let pose = Pose {
                tip: [4. * r(), 4. * r(), 4. * r() - 3.],
                axis: mul(axis, 1. / length(axis)),
            };
            for (i, solid) in shapes().iter().enumerate() {
                let most = facets
                    .iter()
                    .map(|[a, b, c]| {
                        let on = |s: f64, t: f64| {
                            let p = add(mul(sub(*b, *a), s - t), mul(sub(*c, *a), t));
                            depth(solid, &pose, add(*a, p))
                        };
                        peak(|s| peak(|t| on(s, t), 0., s), 0., 1.)
                    })
                    .fold(f64::NEG_INFINITY, f64::max);
                let (found, point) = surface.deepest(solid, &pose, None);
                assert!(found > most - 1.1e-8, "{case} {i}: {found} {most}");
                // No deeper than there is: that point is on a facet.
                assert!((depth(solid, &pose, point) - found).abs() < 1e-12);
                let off = facets
                    .iter()
                    .map(|t| length(nearest_on_triangle(t.map(|p| sub(p, point))).0))
                    .fold(f64::INFINITY, f64::min);
                assert!(off < 1e-12, "{case} {i}: {point:?} is {off} off");
                for known in [facets[case % facets.len()][2], point] {
                    let again = surface.deepest(solid, &pose, Some(known)).0;
                    assert!(
                        (again - found).abs() < 1.1e-8,
                        "{case} {i}: {again} {found}"
                    );
                }
                if found > 0. {
                    inside += 1;
                } else {
                    beside += 1;
                }
            }
        }
        assert!(inside > 60 && beside > 30, "{inside} {beside}");
    }

    /// The time a refusal takes, as points looked at: a flat cutter 1 mm into
    /// the wall of a groove round a bar, whose long facets all but touch the
    /// line where it is deepest: a search of each by itself takes thousands
    /// of points a facet.
    #[test]
    fn a_cut_too_deep_is_measured_in_few_points() {
        let at = |[x, r]: [f64; 2], k: usize| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / 200.).sin_cos();
            [x, r * c, r * s]
        };
        let outline = [
            [0., 23.],
            [8., 23.],
            [8., 18.],
            [24., 18.],
            [24., 23.],
            [50., 23.],
        ];
        let mut facets = vec![];
        for k in 0..200 {
            for w in outline.windows(2) {
                facets.push([at(w[0], k), at(w[1], k), at(w[0], k + 1)]);
                facets.push([at(w[1], k), at(w[1], k + 1), at(w[0], k + 1)]);
            }
        }
        let surface = index(facets);
        let solid = shapes()[0];
        for (x, radius) in [(10., 18.), (11., 17.)] {
            let mut near = None;
            LOOKS.with(|n| n.set(0));
            for k in 0..90 {
                let (s, c) = (k as f64 / 90.).sin_cos();
                let pose = Pose {
                    tip: [x, radius * c, radius * s],
                    axis: [0., c, s],
                };
                let (deep, point) = surface.deepest(&solid, &pose, near);
                assert!((0.9975..1.0001).contains(&deep), "{x} {k}: {deep}");
                near = Some(point);
            }
            let looks = LOOKS.with(|n| n.get());
            assert!(looks < 90 * 1000, "{x}: {looks} points");
        }
    }
}
