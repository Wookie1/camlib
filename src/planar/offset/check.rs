//! The check of an offset against its source, by none of the kernel's code.
//!
//! The kernel offsets each loop by itself, cuts the results where they cross,
//! drops the slices whose midpoints are too near another loop and joins the
//! rest by their ends. A slice it judges wrongly, or an end it finds no
//! partner for, is closed by a straight line across the gap: a well-formed
//! region that is not the offset. So the result is measured here.
//!
//! **Claim.** For a source `S`, the distance `d` and the tolerance `t`, let
//! `D(p)` be the distance from `p` to the source's outline, on the side the
//! offset goes to (inside `S` for an erosion, outside for a growth). The
//! offset meant is where `D > d`, or for a growth what is left of the plane.
//! Then the result `R` holds every point of its side with `D > d + 5 t`, and
//! none with `D < d - t`.
//!
//! **Proof.** Three things are measured.
//!
//! 1. *The outline of `R` lies in the band* `d - t <= D <= d + t`, whole
//!    pieces of it and not samples: below, by the least distance of each piece
//!    from every piece of the source near it (`segment_distance`); above, by
//!    the farthest point of it from one piece of the source, which is at one
//!    of a few places that can be written down (`Edge::farthest`), the piece
//!    halved until one source piece serves. Each loop is on the offset's side.
//!    So no part of the set `D < d - t`, and none of `D > d + t`, is cut by
//!    the outline: each connected part of them is all in `R` or all out.
//! 2. *Nothing nearer is in it.* From any point with `D < d - t` the way
//!    straight to the source's outline has `D` falling, and then runs along
//!    that loop: one point of each source loop tells for all of them.
//! 3. *Nothing is missing.* A part of `D > e`, `e = d + 5 t`, is bounded by
//!    lines at `e` from a piece of the source: beside a straight one, about
//!    the centre of an arc, round a corner. Along each of those lines, a point
//!    is either nearer than `e` to another piece, so it bounds nothing; or
//!    the outline of `R` runs past the same place of that source piece with
//!    `R` on the far side of it. Then it is in `R`: were the outline crossed
//!    again on the way out to it, that would be at a piece of it whose source
//!    faces the other way and is within `d + t` of it, so nearer than `e` to
//!    the point. What neither shows is asked itself: whether it is in `R`, for
//!    as long a stretch as the outline of `R` does not cross.
use super::super::{
    Boundary, Component, Point,
    segment_distance::{Piece, lower_distance},
};
use crate::pocket::Stroke;
pub(in crate::planar) mod combined;
pub(in crate::planar) mod cover;
pub(in crate::planar) mod run;

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn norm(a: Point) -> f64 {
    dot(a, a).sqrt()
}
fn along(p: Point, d: Point, t: f64) -> Point {
    [p[0] + t * d[0], p[1] + t * d[1]]
}
fn unit(a: Point) -> Point {
    let size = norm(a);
    [a[0] / size, a[1] / size]
}
/// The unit vector `m` turned by twice the angle whose tangent is `half`.
fn turned(m: Point, half: f64) -> Point {
    let size = 1. + half * half;
    let (c, s) = ((1. - half * half) / size, 2. * half / size);
    [c * m[0] - s * m[1], s * m[0] + c * m[1]]
}
/// The tangent of half the angle from the unit vector `m` to `w`: it grows with
/// that all the way round to the other side of `m`.
fn half_turn(m: Point, w: Point) -> f64 {
    let (across, on) = (cross(m, w), dot(m, w));
    let size = norm(w);
    if size == 0. {
        0.
    } else if on >= 0. {
        across / (size + on)
    } else {
        (size - on) / across
    }
}

/// A piece of an outline: a straight line or an arc of at most half a turn.
///
/// Shares of an arc run evenly in the tangent of half the angle from its middle,
/// which is its bulge at its end: no angle is needed, and its arithmetic is the
/// same on every host.
#[derive(Clone, Copy, Debug)]
struct Edge {
    a: Point,
    b: Point,
    arc: Option<Arc>,
}
#[derive(Clone, Copy, Debug)]
struct Arc {
    centre: Point,
    radius: f64,
    /// The tangent of a quarter of its sweep, counterclockwise positive.
    bulge: f64,
    /// Toward its middle, and the cosine of half its sweep.
    middle: Point,
    cos_half: f64,
}
impl Arc {
    fn new(centre: Point, radius: f64, middle: Point, bulge: f64) -> Self {
        let size = bulge * bulge;
        Self {
            centre,
            radius,
            bulge,
            middle,
            cos_half: (1. - size) / (1. + size),
        }
    }
    /// Toward its point at the share `t`.
    fn toward(&self, t: f64) -> Point {
        turned(self.middle, (2. * t - 1.) * self.bulge)
    }
    /// The share of it in the direction `w`.
    fn share(&self, w: Point) -> f64 {
        0.5 + 0.5 * half_turn(self.middle, w) / self.bulge
    }
}

impl Edge {
    fn line(a: Point, b: Point) -> Self {
        Self { a, b, arc: None }
    }
    /// From a vertex `[x, y, bulge]` to the next point.
    fn new(v: [f64; 3], b: Point) -> Self {
        let a = [v[0], v[1]];
        if v[2] == 0. {
            return Self::line(a, b);
        }
        let chord = sub(b, a);
        // The centre stands off the chord's middle by (1 - k^2) / 4k of it, to
        // the left of a counterclockwise arc.
        let k = v[2];
        let off = (1. - k * k) / (4. * k);
        let centre = [
            (a[0] + b[0]) / 2. - off * chord[1],
            (a[1] + b[1]) / 2. + off * chord[0],
        ];
        let length = norm(chord);
        let side = k.signum() / length;
        let radius = length * (1. + k * k) / (4. * k.abs());
        let middle = [side * chord[1], -side * chord[0]];
        Self {
            a,
            b,
            arc: Some(Arc::new(centre, radius, middle, k)),
        }
    }
    /// About a centre, whole.
    fn about(arc: Arc) -> Self {
        let at = |t: f64| along(arc.centre, arc.toward(t), arc.radius);
        Self {
            a: at(0.),
            b: at(1.),
            arc: Some(arc),
        }
    }
    fn piece(&self) -> Piece {
        match self.arc {
            None => Piece::Line {
                a: self.a,
                b: self.b,
            },
            Some(arc) => {
                let start = sub(self.a, arc.centre);
                Piece::Arc {
                    a: self.a,
                    b: self.b,
                    center: arc.centre,
                    radius: arc.radius,
                    angle: metallic::atan2(start[1], start[0]),
                    sweep: 4. * metallic::atan(arc.bulge),
                }
            }
        }
    }
    /// The part of it from `from` to `to`, shares of its length.
    fn part(&self, from: f64, to: f64) -> Self {
        match self.arc {
            None => {
                let d = sub(self.b, self.a);
                let end = |t: f64, own: f64, p: Point| {
                    if t == own { p } else { along(self.a, d, t) }
                };
                Self::line(end(from, 0., self.a), end(to, 1., self.b))
            }
            Some(arc) => {
                // Half of the angle from the one place to the other, and the
                // angle to halfway between them, as tangents of their halves.
                let [u, v] = [from, to].map(|t| (2. * t - 1.) * arc.bulge);
                let (lift, size) = (v - u, 1. + u * v);
                let quarter = lift / (size + (size * size + lift * lift).sqrt());
                let middle = turned(turned(arc.middle, u), quarter);
                let mut part = Self::about(Arc::new(arc.centre, arc.radius, middle, quarter));
                if from == 0. {
                    part.a = self.a;
                }
                if to == 1. {
                    part.b = self.b;
                }
                part
            }
        }
    }
    fn at(&self, t: f64) -> Point {
        match self.arc {
            None => along(self.a, sub(self.b, self.a), t),
            Some(arc) => along(arc.centre, arc.toward(t), arc.radius),
        }
    }
    fn middle(&self) -> Point {
        match self.arc {
            None => [(self.a[0] + self.b[0]) / 2., (self.a[1] + self.b[1]) / 2.],
            Some(arc) => along(arc.centre, arc.middle, arc.radius),
        }
    }
    /// The way it goes at the share `t` of it, not of unit length.
    fn way(&self, t: f64) -> Point {
        match self.arc {
            None => sub(self.b, self.a),
            Some(arc) => {
                let u = arc.toward(t);
                [-arc.bulge * u[1], arc.bulge * u[0]]
            }
        }
    }
    /// How far from its middle it goes. It is no more than half a turn: its
    /// ends are farthest.
    fn half(&self, middle: Point) -> f64 {
        norm(sub(self.a, middle)).max(norm(sub(self.b, middle)))
    }
    /// A box that holds it: `[low x, low y, high x, high y]`.
    fn extent(&self) -> [f64; 4] {
        let bow = self.arc.map_or(0., |arc| {
            // The middle of the arc is this far off the middle of its chord.
            arc.radius * (1. - arc.cos_half)
        });
        [
            self.a[0].min(self.b[0]) - bow,
            self.a[1].min(self.b[1]) - bow,
            self.a[0].max(self.b[0]) + bow,
            self.a[1].max(self.b[1]) + bow,
        ]
    }
    /// The distance from `p` to it.
    fn distance(&self, p: Point) -> f64 {
        match self.arc {
            None => {
                let (d, w) = (sub(self.b, self.a), sub(p, self.a));
                let size = dot(d, d);
                let t = if size > 0. {
                    (dot(w, d) / size).clamp(0., 1.)
                } else {
                    0.
                };
                norm([w[0] - t * d[0], w[1] - t * d[1]])
            }
            Some(arc) => {
                let w = sub(p, arc.centre);
                let r = norm(w);
                if dot(w, arc.middle) >= r * arc.cos_half {
                    (r - arc.radius).abs()
                } else {
                    norm(sub(p, self.a)).min(norm(sub(p, self.b)))
                }
            }
        }
    }
    /// The share of its length at which it is nearest to `p`.
    fn foot(&self, p: Point) -> f64 {
        match self.arc {
            None => {
                let d = sub(self.b, self.a);
                let size = dot(d, d);
                if size > 0. {
                    (dot(sub(p, self.a), d) / size).clamp(0., 1.)
                } else {
                    0.
                }
            }
            Some(arc) => {
                let w = sub(p, arc.centre);
                if dot(w, arc.middle) < norm(w) * arc.cos_half {
                    let nearer = norm(sub(p, self.a)) <= norm(sub(p, self.b));
                    return if nearer { 0. } else { 1. };
                }
                arc.share(w).clamp(0., 1.)
            }
        }
    }
    /// How far the farthest point of `self` is from `other`.
    ///
    /// Along `self` that distance is smooth but where the nearer end of an arc
    /// changes, on the line through its centre and its middle. So it is
    /// greatest at an end of `self`, where that line crosses it, or where it
    /// neither grows nor falls: for a straight `self` at the foot of the arc's
    /// centre (the distance from a point or a line is convex along it), for an
    /// arc in line with its own centre and what is measured from.
    fn farthest(&self, other: &Edge) -> f64 {
        let mut most = other.distance(self.a).max(other.distance(self.b));
        match (self.arc, other.arc) {
            (None, None) => {}
            (None, Some(arc)) => {
                let d = sub(self.b, self.a);
                let size = dot(d, d);
                let (w, across) = (sub(arc.centre, self.a), cross(arc.middle, d));
                for t in [dot(w, d) / size, cross(arc.middle, w) / across] {
                    if t > 0. && t < 1. {
                        most = most.max(other.distance(along(self.a, d, t)));
                    }
                }
            }
            (Some(own), _) => {
                let mut ask = |way: Point| {
                    let size = norm(way);
                    // On the arc, or beside its ends: that is measured too,
                    // and is no farther than it says.
                    if size > 0. && dot(way, own.middle) >= size * (own.cos_half - 1e-12) {
                        let p = along(own.centre, way, own.radius / size);
                        most = most.max(other.distance(p));
                    }
                };
                for end in [other.a, other.b] {
                    ask(sub(own.centre, end));
                }
                match other.arc {
                    None => {
                        let d = sub(other.b, other.a);
                        ask([-d[1], d[0]]);
                        ask([d[1], -d[0]]);
                    }
                    Some(arc) => {
                        let w = sub(own.centre, arc.centre);
                        ask(w);
                        ask([-w[0], -w[1]]);
                        // Where the circle crosses the other's middle line.
                        let off = cross(arc.middle, w);
                        let half = own.radius * own.radius - off * off;
                        if half >= 0. {
                            let foot = [off * arc.middle[1], -off * arc.middle[0]];
                            for side in [1., -1.] {
                                ask(along(foot, arc.middle, side * half.sqrt()));
                            }
                        }
                    }
                }
            }
        }
        most
    }
}

/// The outline of a region, with a tree of boxes over its pieces. They are in
/// the order the loops run, so neighbours in it lie near each other.
struct Outline {
    edges: Vec<Edge>,
    /// Where each loop's pieces begin, and their end.
    loops: Vec<usize>,
    /// It is one run of pieces from a start to an end, and no loop.
    open: bool,
    /// The boxes: node `i` holds nodes `2 i` and `2 i + 1`.
    boxes: Vec<[f64; 4]>,
}
const NOWHERE: [f64; 4] = [
    f64::INFINITY,
    f64::INFINITY,
    f64::NEG_INFINITY,
    f64::NEG_INFINITY,
];
/// How far two boxes are apart, squared.
fn apart(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let gap = |k: usize| (a[k] - b[k + 2]).max(b[k] - a[k + 2]).max(0.);
    let (x, y) = (gap(0), gap(1));
    x * x + y * y
}

impl Outline {
    fn new(components: &[Component]) -> Self {
        let (mut edges, mut loops) = (vec![], vec![0]);
        for Boundary { vertices } in components
            .iter()
            .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        {
            for (i, &v) in vertices.iter().enumerate() {
                let next = vertices[(i + 1) % vertices.len()];
                edges.push(Edge::new(v, [next[0], next[1]]));
            }
            loops.push(edges.len());
        }
        Self::of(edges, loops, false)
    }
    fn of(edges: Vec<Edge>, loops: Vec<usize>, open: bool) -> Self {
        let leaves = edges.len().next_power_of_two();
        let mut boxes = vec![NOWHERE; 2 * leaves];
        for (i, edge) in edges.iter().enumerate() {
            boxes[leaves + i] = edge.extent();
        }
        for i in (1..leaves).rev() {
            let (a, b) = (boxes[2 * i], boxes[2 * i + 1]);
            boxes[i] = [
                a[0].min(b[0]),
                a[1].min(b[1]),
                a[2].max(b[2]),
                a[3].max(b[3]),
            ];
        }
        Self {
            edges,
            loops,
            open,
            boxes,
        }
    }
    /// The piece after `i` on its loop.
    fn next(&self, i: usize) -> usize {
        let k = self.loops.partition_point(|&start| start <= i);
        if i + 1 == self.loops[k] {
            self.loops[k - 1]
        } else {
            i + 1
        }
    }
    fn before(&self, i: usize) -> usize {
        let k = self.loops.partition_point(|&start| start <= i);
        if i == self.loops[k - 1] {
            self.loops[k] - 1
        } else {
            i - 1
        }
    }
    /// The line at `level` from piece `i`, on its left where `side` is 1, on
    /// its right where it is -1. None where an arc has none on that side.
    fn beside(&self, i: usize, level: f64, side: f64) -> Option<Edge> {
        let s = &self.edges[i];
        match s.arc {
            None => {
                let d = sub(s.b, s.a);
                let off = side * level / norm(d);
                let n = [-off * d[1], off * d[0]];
                Some(Edge::line(along(s.a, n, 1.), along(s.b, n, 1.)))
            }
            Some(arc) => {
                // The left of a counterclockwise arc is its inside.
                let radius = arc.radius - side * arc.bulge.signum() * level;
                (radius > 0.).then(|| Edge::about(Arc { radius, ..arc }))
            }
        }
    }
    /// The round at `radius` from the end of piece `i`, on the side `side` of
    /// the outline. None where the corner turns to that side, and at an end.
    fn corner(&self, i: usize, radius: f64, side: f64) -> Option<Arc> {
        if self.open && i + 1 == self.edges.len() {
            return None;
        }
        let edge = &self.edges[i];
        let (u, v) = (edge.way(1.), self.edges[self.next(i)].way(0.));
        let (across, on) = (cross(u, v), dot(u, v));
        // A corner that turns right back turns both ways.
        if side * across >= 0. && on > -1e9 * across.abs() {
            return None;
        }
        // The tangents of a half and of a quarter of what it turns.
        let half = -side * half_turn(unit(u), v).abs();
        let quarter = half / (1. + (1. + half * half).sqrt());
        let quarter = if half.is_finite() { quarter } else { -side };
        let start = unit([-side * u[1], side * u[0]]);
        Some(Arc::new(edge.b, radius, turned(start, quarter), quarter))
    }
    /// The piece nearest to `p` and its distance; `near` is a guess at it.
    fn nearest(&self, p: Point, near: usize) -> (usize, f64) {
        let leaves = self.boxes.len() / 2;
        let at = [p[0], p[1], p[0], p[1]];
        let mut best = (near, self.edges[near].distance(p));
        let mut stack = [(0usize, 0f64); 64];
        stack[0] = (1, apart(&self.boxes[1], &at));
        let mut depth = 1;
        while depth > 0 {
            depth -= 1;
            let (i, gap) = stack[depth];
            if gap >= best.1 * best.1 {
                continue;
            }
            if i >= leaves {
                let distance = self.edges[i - leaves].distance(p);
                if distance < best.1 {
                    best = (i - leaves, distance);
                }
                continue;
            }
            let (a, b) = (2 * i, 2 * i + 1);
            let (x, y) = (apart(&self.boxes[a], &at), apart(&self.boxes[b], &at));
            // The nearer of the two is looked at first.
            let two = if x <= y {
                [(b, y), (a, x)]
            } else {
                [(a, x), (b, y)]
            };
            for node in two {
                if node.1 < best.1 * best.1 {
                    stack[depth] = node;
                    depth += 1;
                }
            }
        }
        best
    }
    /// Whether every piece whose box is within `reach` of `extent` passes.
    fn all_near(
        &self,
        extent: &[f64; 4],
        reach: f64,
        mut passes: impl FnMut(usize, &Edge) -> bool,
    ) -> bool {
        let leaves = self.boxes.len() / 2;
        let mut stack = [0usize; 64];
        stack[0] = 1;
        let mut depth = 1;
        while depth > 0 {
            depth -= 1;
            let i = stack[depth];
            if apart(&self.boxes[i], extent) > reach * reach {
                continue;
            }
            if i >= leaves {
                if !passes(i - leaves, &self.edges[i - leaves]) {
                    return false;
                }
                continue;
            }
            stack[depth] = 2 * i + 1;
            stack[depth + 1] = 2 * i;
            depth += 2;
        }
        true
    }
    /// How often the outline runs round `p`, counterclockwise positive.
    fn winding(&self, p: Point) -> i32 {
        let mut turns = 0;
        // Only what reaches the height of `p` to the right of it counts.
        let leaves = self.boxes.len() / 2;
        let mut stack = [0usize; 64];
        stack[0] = 1;
        let mut depth = 1;
        while depth > 0 {
            depth -= 1;
            let i = stack[depth];
            let [_, low, right, high] = self.boxes[i];
            if !(low <= p[1] && p[1] <= high && p[0] <= right) {
                continue;
            }
            if i < leaves {
                stack[depth] = 2 * i + 1;
                stack[depth + 1] = 2 * i;
                depth += 2;
                continue;
            }
            let e = &self.edges[i - leaves];
            let d = sub(e.b, e.a);
            // On the chord itself `p` counts as a hair to the right of it, or
            // over a level one, as the crossings below take it.
            let left = match cross(d, sub(p, e.a)) {
                0. if d[1] != 0. => -d[1],
                0. => d[0],
                left => left,
            };
            if (e.a[1] <= p[1]) != (e.b[1] <= p[1]) {
                if e.a[1] <= p[1] {
                    turns += i32::from(left > 0.);
                } else {
                    turns -= i32::from(left < 0.);
                }
            }
            // Between an arc and its chord it runs round once more.
            if let Some(arc) = e.arc
                && norm(sub(p, arc.centre)) < arc.radius
                && left * arc.bulge < 0.
            {
                turns += if arc.bulge > 0. { 1 } else { -1 };
            }
        }
        turns
    }
}

/// What an offset is checked for.
#[derive(Clone, Copy, Debug)]
pub(in crate::planar) struct Asked {
    /// Positive: eroded.
    pub offset: f64,
    /// How far its outline may be from the exact one.
    pub tolerance: f64,
}

/// Why a result is not the offset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::planar) struct Miss {
    pub what: &'static str,
    pub at: Point,
    /// How far from the source's outline that is.
    pub distance: f64,
}
impl std::fmt::Display for Miss {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} at ({:.6}, {:.6}), {:.6} mm from the outline it was made from",
            self.what, self.at[0], self.at[1], self.distance
        )
    }
}
pub(in crate::planar) const NEARER: &str = "it comes too near";
pub(in crate::planar) const FARTHER: &str = "it strays too far";
pub(in crate::planar) const OTHER_SIDE: &str = "it lies on the wrong side";
pub(in crate::planar) const MISSING: &str = "a piece of it is missing";

/// No point of `edge` nearer to `source` than `least`.
fn no_nearer(source: &Outline, edge: &Edge, least: f64, guard: f64) -> bool {
    let piece = edge.piece();
    let extent = edge.extent();
    let middle = edge.middle();
    let half = edge.half(middle);
    source.all_near(&extent, least, |_, s| {
        if s.distance(middle) - half >= least {
            return true;
        }
        if let (Some(one), Some(other)) = (edge.arc, s.arc)
            && norm(sub(one.centre, other.centre)) <= guard
        {
            // About one centre, but not the same way from it: nearest at an
            // end. The bound takes such two as if they were whole circles.
            // Neither end of one is on the other, and so none of it.
            let on = |arc: Arc, p: Point| {
                let w = sub(p, arc.centre);
                dot(w, arc.middle) >= norm(w) * (arc.cos_half - 1e-9)
            };
            let share = [edge.a, edge.b].into_iter().any(|p| on(other, p))
                || [s.a, s.b].into_iter().any(|p| on(one, p));
            if !share {
                let ends = [edge.a, edge.b].map(|p| s.distance(p));
                let others = [s.a, s.b].map(|p| edge.distance(p));
                return ends.into_iter().chain(others).all(|d| d >= least - guard);
            }
        }
        lower_distance(&piece, &s.piece(), guard) >= least - guard
    })
}

struct Check<'a> {
    source: &'a Outline,
    result: &'a Outline,
    /// The offset's size, and 1 for an erosion, -1 for a growth.
    size: f64,
    side: f64,
    tolerance: f64,
    /// Of the arithmetic.
    guard: f64,
    /// What the result's outline runs past: a piece of the source, or its end
    /// (`source.edges.len()` more), and from where to where along it.
    past: Vec<(usize, [f64; 2])>,
}

impl Check<'_> {
    fn miss(&self, what: &'static str, at: Point, distance: f64) -> Miss {
        Miss { what, at, distance }
    }
    /// Of a piece `q` of the result: whether it keeps to the band by the
    /// source's piece `i` alone, and what of that it runs past.
    fn runs_past(&mut self, q: &Edge, i: usize) {
        let s = &self.source.edges[i];
        let feet = [s.foot(q.a), s.foot(q.b)];
        // Past an end of it: round that corner.
        for (end, corner) in [(0., self.source.before(i)), (1., i)] {
            if feet == [end; 2]
                && let Some(round) = self.source.corner(corner, self.size, self.side)
            {
                let shares = [q.a, q.b].map(|p| round.share(sub(p, round.centre)));
                self.past
                    .push((self.source.edges.len() + corner, ordered(shares)));
            }
        }
        if feet[0] != feet[1] {
            self.past.push((i, ordered(feet)));
        }
    }

    /// Claim 1 for one piece of the result.
    fn in_band(&mut self, whole: &Edge, near: &mut usize) -> Result<(), Miss> {
        let (least, most) = (self.size - self.tolerance, self.size + self.tolerance);
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = if (from, to) == (0., 1.) {
                *whole
            } else {
                whole.part(from, to)
            };
            let m = q.middle();
            let (i, distance) = self.source.nearest(m, *near);
            *near = i;
            if distance < least - self.guard {
                return Err(self.miss(NEARER, m, distance));
            }
            if distance > most + self.guard {
                return Err(self.miss(FARTHER, m, distance));
            }
            let half = q.half(m);
            let small = half <= self.tolerance / 64. || to - from < 1e-9;
            let below =
                distance - half >= least || no_nearer(self.source, &q, least, self.guard) || small;
            let above = below
                && (distance + half <= most
                    || q.farthest(&self.source.edges[i]) <= most + self.guard
                    || small);
            if !above {
                let middle = (from + to) / 2.;
                stack.extend([(middle, to), (from, middle)]);
                continue;
            }
            // The region is on the left of its outline, as on the source's:
            // both go the same way where one is the other's offset. Between
            // two sides just that far apart either is the nearer.
            let way = q.way(0.5);
            let faces = |j: usize, s: &Edge| {
                let t = s.foot(m);
                if t > 0. && t < 1. {
                    // Which side of a run it is on is asked here: there is no
                    // inside to ask of.
                    let on = s.way(t);
                    let beside = || self.side * cross(on, sub(m, s.at(t))) > 0.;
                    dot(on, way) > 0. && (!self.source.open || beside())
                } else if self.source.open
                    && (t == 0. && j == 0 || t > 0. && j + 1 == self.source.edges.len())
                {
                    // Nothing goes round an end of a run.
                    false
                } else {
                    // Round a corner: square to the way from it.
                    let v = if t == 0. { s.a } else { s.b };
                    self.side * cross(sub(m, v), way) < 0.
                }
            };
            if faces(i, &self.source.edges[i]) {
                self.runs_past(&q, i);
                continue;
            }
            let at = [m[0], m[1], m[0], m[1]];
            let alone = self.source.all_near(&at, most + self.guard, |j, s| {
                s.distance(m) > most + self.guard || !faces(j, s)
            });
            if alone && !small {
                return Err(self.miss(OTHER_SIDE, m, distance));
            }
        }
        Ok(())
    }

    /// Whether the result holds `p`, which is off its outline.
    fn holds(&self, p: Point) -> bool {
        if self.result.edges.is_empty() {
            return false;
        }
        // On the left of the piece it is nearest to, where that is not at an
        // end of it.
        let (i, _) = self.result.nearest(p, 0);
        let edge = &self.result.edges[i];
        let t = edge.foot(p);
        if t > 1e-6 && t < 1. - 1e-6 {
            let foot = edge.at(t);
            return cross(edge.way(t), sub(p, foot)) > 0.;
        }
        self.result.winding(p) != 0
    }

    /// Claim 3 for the line at `level` from one piece of the source or its
    /// corner, where the result was not found to run past it.
    fn none_missing(&self, line: &Edge, level: f64, near: usize) -> Result<(), Miss> {
        // Mostly the next piece takes it from where the outline turns to it.
        if [self.source.next(near), self.source.before(near)]
            .into_iter()
            .any(|k| line.farthest(&self.source.edges[k]) < level - self.guard)
        {
            return Ok(());
        }
        let short = self.tolerance;
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = line.part(from, to);
            let m = q.middle();
            let (k, distance) = self.source.nearest(m, near);
            let half = q.half(m);
            if distance + half < level || q.farthest(&self.source.edges[k]) < level - self.guard {
                continue;
            }
            // Its middle bounds nothing, but some of it may.
            let split = distance < level - self.guard && half > short;
            let whole = split
                || half <= short
                || self.result.edges.is_empty()
                || no_nearer(self.result, &q, self.guard, 0.);
            if whole && !split {
                // On one side of the result's outline, or too short to tell.
                if distance < level - half - self.guard || self.holds(m) == (self.side > 0.) {
                    continue;
                }
                // Past the other side of a narrow place it is no longer on the
                // offset's side at all.
                if (self.source.winding(m) != 0) != (self.side > 0.) {
                    continue;
                }
                return Err(self.miss(MISSING, m, distance));
            }
            let middle = (from + to) / 2.;
            stack.extend([(middle, to), (from, middle)]);
        }
        Ok(())
    }

    fn missing(&mut self) -> Result<(), Miss> {
        let level = self.size + 5. * self.tolerance;
        let count = self.source.edges.len();
        let mut past = std::mem::take(&mut self.past);
        past.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1[0].total_cmp(&b.1[0])));
        let mut at = 0;
        for i in 0..2 * count {
            let begin = at;
            while at < past.len() && past[at].0 == i {
                at += 1;
            }
            let line = if i < count {
                let Some(line) = self.source.beside(i, level, self.side) else {
                    continue;
                };
                line
            } else {
                let Some(round) = self.source.corner(i - count, level, self.side) else {
                    continue;
                };
                Edge::about(round)
            };
            // What is left of it between the places the outline runs past.
            // Less than the tolerance to either side of one is as good as it:
            // on the way there nothing is as near as the outline may be.
            // (A share of an arc is at most so much of four bulges of it.)
            let length = line.arc.map_or_else(
                || norm(sub(line.b, line.a)),
                |arc| 4. * arc.radius * arc.bulge.abs(),
            );
            if length <= 0. {
                continue;
            }
            let slack = self.tolerance / length;
            let mut done = 0.;
            for &[from, to] in past[begin..at].iter().map(|p| &p.1).chain([&[1., 1.]]) {
                if from > done + slack {
                    self.none_missing(&line.part(done, from), level, i % count)?;
                }
                done = f64::max(done, to);
            }
        }
        Ok(())
    }
}
fn ordered([a, b]: [f64; 2]) -> [f64; 2] {
    if a <= b { [a, b] } else { [b, a] }
}

/// Whether `result` is `source` offset as asked (this module's claim).
pub(in crate::planar) fn offset(
    source: &[Component],
    result: &[Component],
    asked: Asked,
) -> Result<(), Miss> {
    let (source, result) = (Outline::new(source), Outline::new(result));
    if source.edges.is_empty() {
        return Ok(());
    }
    let size = asked.offset.abs();
    let mut check = Check {
        source: &source,
        result: &result,
        size,
        side: asked.offset.signum(),
        tolerance: asked.tolerance,
        guard: guard(&source),
        past: Vec::with_capacity(2 * result.edges.len()),
    };
    let mut near = 0;
    for q in &result.edges {
        check.in_band(q, &mut near)?;
    }
    // Nearer than the tolerance either side is the same.
    if size > 2. * asked.tolerance {
        for pair in result.loops.windows(2) {
            let p = result.edges[pair[0]].a;
            if (source.winding(p) != 0) != (check.side > 0.) {
                return Err(check.miss(OTHER_SIDE, p, source.nearest(p, 0).1));
            }
        }
        for pair in source.loops.windows(2) {
            let p = source.edges[pair[0]].a;
            if (result.winding(p) != 0) == (check.side > 0.) {
                return Err(check.miss(NEARER, p, 0.));
            }
        }
    }
    check.missing()
}

/// Whether no point of `result`'s outline is nearer than `least` to
/// `source`'s.
pub(in crate::planar) fn keeps_off(
    source: &[Component],
    result: &[Component],
    least: f64,
) -> Result<(), Miss> {
    let (source, result) = (Outline::new(source), Outline::new(result));
    if source.edges.is_empty() {
        return Ok(());
    }
    let guard = guard(&source);
    let mut near = 0;
    for q in &result.edges {
        let m = q.middle();
        let (i, distance) = source.nearest(m, near);
        near = i;
        if distance - q.half(m) < least && !no_nearer(&source, q, least, guard) {
            return Err(Miss {
                what: NEARER,
                at: m,
                distance,
            });
        }
    }
    Ok(())
}
/// What the arithmetic may be off by, at these coordinates and radii.
fn guard(outline: &Outline) -> f64 {
    let most = outline.boxes[1].iter().fold(1f64, |m, v| m.max(v.abs()));
    let radii = outline.edges.iter().filter_map(|e| Some(e.arc?.radius));
    64. * f64::EPSILON * radii.fold(most, f64::max)
}

#[cfg(test)]
pub(in crate::planar) mod tests {
    use super::super::super::{ConstructionOptions, PlanarRegion, PreparedRegion};
    use super::*;
    use std::f64::consts::{FRAC_PI_8, TAU};

    const OPTIONS: ConstructionOptions = ConstructionOptions { tolerance_mm: 1e-5 };

    pub(in crate::planar) fn region(loops: &[Vec<[f64; 3]>]) -> PlanarRegion {
        let boundary = |v: &Vec<[f64; 3]>| Boundary {
            vertices: v.clone(),
        };
        PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "check".into(),
            boundary_error_mm: 0.,
            components: vec![Component {
                outer: boundary(&loops[0]),
                holes: loops[1..].iter().map(boundary).collect(),
            }],
            source: serde_json::Value::Null,
        }
    }
    fn asked(offset: f64) -> Asked {
        Asked {
            offset,
            tolerance: 1e-5,
        }
    }
    /// Two rooms 10 square and a way between them 2 wide, a round hole in the
    /// first; and that eroded by 1.5, which parts it in two, each reaching a
    /// little into the way between its corners.
    fn rooms() -> (Vec<Component>, Vec<Component>) {
        let source = region(&[
            [
                [0., 0.],
                [10., 0.],
                [10., 4.],
                [14., 4.],
                [14., 0.],
                [24., 0.],
                [24., 10.],
                [14., 10.],
                [14., 6.],
                [10., 6.],
                [10., 10.],
                [0., 10.],
            ]
            .map(|[x, y]| [x, y, 0.])
            .to_vec(),
            vec![[4., 5., -1.], [6., 5., -1.]],
        ])
        .components;
        // Round each corner of the way until halfway across it.
        let round = -(f64::asin(1. / 1.5) / 4.).tan();
        let far = f64::sqrt(1.5 * 1.5 - 1.);
        let room = |vertices: Vec<[f64; 3]>, holes: Vec<Boundary>| Component {
            outer: Boundary { vertices },
            holes,
        };
        let result = vec![
            room(
                vec![
                    [1.5, 1.5, 0.],
                    [8.5, 1.5, 0.],
                    [8.5, 4., round],
                    [10. - far, 5., round],
                    [8.5, 6., 0.],
                    [8.5, 8.5, 0.],
                    [1.5, 8.5, 0.],
                ],
                vec![Boundary {
                    vertices: vec![[2.5, 5., -1.], [7.5, 5., -1.]],
                }],
            ),
            room(
                vec![
                    [15.5, 1.5, 0.],
                    [22.5, 1.5, 0.],
                    [22.5, 8.5, 0.],
                    [15.5, 8.5, 0.],
                    [15.5, 6., round],
                    [14. + far, 5., round],
                    [15.5, 4., 0.],
                ],
                vec![],
            ),
        ];
        (source, result)
    }

    #[test]
    fn an_offset_worked_out_by_hand_passes_and_every_fault_in_it_is_found() {
        let (source, right) = rooms();
        assert_eq!(offset(&source, &right, asked(1.5)), Ok(()));
        // The tolerance is what is allowed and no more.
        let moved = |by: f64| {
            let mut result = right.clone();
            result[1].outer.vertices[1][0] += by;
            result[1].outer.vertices[2][0] += by;
            offset(&source, &result, asked(1.5)).map_err(|m| m.what)
        };
        assert_eq!([moved(9e-6), moved(-9e-6)], [Ok(()); 2]);
        assert_eq!([moved(1.2e-5), moved(-1.2e-5)], [Err(NEARER), Err(FARTHER)]);

        type Fault = fn(&mut Vec<Component>);
        let faults: [(&str, Fault, &str); 8] = [
            // A gap in the outline closed by a straight line.
            (
                "a corner cut off",
                |r| {
                    r[1].outer.vertices.remove(2);
                },
                FARTHER,
            ),
            (
                "a corner cut off past the hole",
                |r| {
                    r[0].outer.vertices.remove(1);
                },
                NEARER,
            ),
            ("a hole lost", |r| r[0].holes.clear(), NEARER),
            ("a part lost", |r| drop(r.remove(1)), MISSING),
            ("all of it lost", |r| r.clear(), MISSING),
            (
                "one corner off by 3 tolerances",
                |r| r[0].outer.vertices[0][1] -= 3e-5,
                NEARER,
            ),
            (
                "the round of the hole as a chord",
                |r| r[0].holes[0].vertices[0][2] = -0.9,
                NEARER,
            ),
            (
                "nothing left of a part but a strip along its outline",
                |r| {
                    let outer = &r[1].outer.vertices;
                    let n = outer.len();
                    // Round the other way, 6e-6 in from it.
                    let back = (0..n).map(|i| {
                        let ([x, y, _], before) = (outer[n - 1 - i], outer[(2 * n - 2 - i) % n]);
                        let into = |v: f64, middle: f64| v - 6e-6 * (v - middle).signum();
                        [into(x, 19.), into(y, 5.), -before[2]]
                    });
                    let vertices = back.collect();
                    r[1].holes.push(Boundary { vertices });
                },
                OTHER_SIDE,
            ),
        ];
        for (name, fault, what) in faults {
            let mut wrong = right.clone();
            fault(&mut wrong);
            let found = offset(&source, &wrong, asked(1.5)).map_err(|m| m.what);
            assert_eq!(found, Err(what), "{name}");
        }
        // Another offset's outline, and this one's asked as a growth.
        assert!(offset(&source, &right, asked(1.4)).is_err());
        assert!(offset(&source, &right, asked(-1.5)).is_err());
    }

    #[test]
    fn a_growth_goes_round_its_corners_and_leaves_no_hole_open_that_closes() {
        // A square of 10 with a hole of radius 1, grown by 2.
        let source = region(&[
            [[0., 0.], [10., 0.], [10., 10.], [0., 10.]]
                .map(|[x, y]| [x, y, 0.])
                .to_vec(),
            vec![[4., 5., -1.], [6., 5., -1.]],
        ])
        .components;
        let round = FRAC_PI_8.tan();
        let right = region(&[vec![
            [0., -2., 0.],
            [10., -2., round],
            [12., 0., 0.],
            [12., 10., round],
            [10., 12., 0.],
            [0., 12., round],
            [-2., 10., 0.],
            [-2., 0., round],
        ]])
        .components;
        assert_eq!(offset(&source, &right, asked(-2.)), Ok(()));
        // Its corners not gone round, or a hole in it where there is none.
        let mut sharp = right.clone();
        for v in &mut sharp[0].outer.vertices {
            v[2] = 0.;
        }
        let found = offset(&source, &sharp, asked(-2.)).map_err(|m| m.what);
        assert_eq!(found, Err(NEARER));
        let mut open = right.clone();
        open[0].holes = source[0].holes.clone();
        assert!(offset(&source, &open, asked(-2.)).is_err());
        // Two squares 4 apart grown by 1, one of them forgotten.
        let square = |x: f64| {
            region(&[[[x, 0.], [x + 4., 0.], [x + 4., 4.], [x, 4.]]
                .map(|[x, y]| [x, y, 0.])
                .to_vec()])
            .components
            .remove(0)
        };
        let two = vec![square(0.), square(8.)];
        let one = PlanarRegion {
            components: vec![square(0.)],
            ..region(&[vec![[0.; 3]]])
        };
        let grown = one.prepare(OPTIONS).unwrap().offset(-1.).unwrap().region;
        let found = offset(&two, &grown.components, asked(-1.)).map_err(|m| m.what);
        assert_eq!(found, Err(NEARER));
    }

    #[test]
    fn the_farthest_point_of_a_piece_is_found_exactly() {
        let mut r = Random(0x2545_f491_4f6c_dd1d);
        for case in 0..4000 {
            let mut edge = |bowed: bool| {
                let bulge = if bowed { r.within(-1., 1.) } else { 0. };
                let mut at = || [r.within(-3., 3.), r.within(-3., 3.)];
                let (a, b) = (at(), at());
                Edge::new([a[0], a[1], bulge], b)
            };
            let (q, s) = (edge(case % 2 == 0), edge(case % 4 < 2));
            let sampled = (0..=2000)
                .map(|k| {
                    let t = f64::from(k) / 2000.;
                    s.distance(q.part(t / 2., 1. - t / 2.).a)
                        .max(s.distance(q.part(t / 2., 1. - t / 2.).b))
                })
                .fold(0., f64::max);
            let found = q.farthest(&s);
            assert!(found >= sampled - 1e-9, "{case}: {found} < {sampled}");
            assert!(found <= sampled + 0.01, "{case}: {found} > {sampled}");
        }
    }

    /// A repeatable sequence in 0..1.
    pub(in crate::planar) struct Random(pub u64);
    impl Random {
        pub fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        pub fn within(&mut self, low: f64, high: f64) -> f64 {
            low + (high - low) * self.next()
        }
        /// A loop round `centre`, its corners at uneven angles and distances,
        /// some of its sides bowed.
        pub fn star(
            &mut self,
            centre: Point,
            size: f64,
            corners: usize,
            bowed: f64,
        ) -> Vec<[f64; 3]> {
            let mut angle = self.within(0., TAU);
            (0..corners)
                .map(|_| {
                    angle += TAU / corners as f64 * self.within(0.6, 1.);
                    let far = size * self.within(0.5, 1.);
                    let bulge = if self.next() < bowed {
                        self.within(-0.3, 0.3)
                    } else {
                        0.
                    };
                    let u = [angle.cos(), angle.sin()];
                    [centre[0] + far * u[0], centre[1] + far * u[1], bulge]
                })
                .collect()
        }
    }

    #[test]
    fn what_passes_holds_every_point_it_should_and_none_it_should_not() {
        // Uneven regions with up to 3 holes, offset either way by 0.001 to 10:
        // points all over are asked, against distances worked out here.
        let mut r = Random(0x9e37_79b9_7f4a_7c15);
        let (mut passed, mut asked_for) = (0, [0usize; 2]);
        for case in 0..400 {
            let bowed = if case % 2 == 0 { 0. } else { 0.5 };
            let corners = 3 + (r.next() * 40.) as usize;
            let mut loops = vec![r.star([0.; 2], 20., corners, bowed)];
            for _ in 0..case % 4 {
                let centre = [r.within(-7., 7.), r.within(-7., 7.)];
                let (size, corners) = (r.within(0.3, 3.), 3 + (r.next() * 12.) as usize);
                loops.push(r.star(centre, size, corners, bowed));
            }
            let Ok(source) = region(&loops).prepare(OPTIONS) else {
                continue;
            };
            let size = 10f64.powf(r.within(-3., 1.));
            let delta = if r.next() < 0.5 { size } else { -size };
            // `offset_prepared` asks this module.
            let Ok(result) = source.offset_prepared(delta) else {
                continue;
            };
            passed += 1;
            let stated = result.report().region.boundary_error_mm;
            for _ in 0..300 {
                let p = [r.within(-30., 30.), r.within(-30., 30.)];
                let from = source.query(p).unwrap().signed_clearance_mm.unwrap();
                // How far inside the exact offset.
                let inside = from - delta;
                if inside.abs() <= 4. * stated {
                    continue;
                }
                let found = result.region().query(p).unwrap().signed_clearance_mm;
                assert_eq!(
                    found.is_some_and(|d| d > 0.),
                    inside > 0.,
                    "{case}: {p:?}, {delta}: {from} {found:?}"
                );
                asked_for[usize::from(inside > 0.)] += 1;
            }
        }
        assert!(passed > 250, "{passed}");
        assert!(asked_for.into_iter().all(|n| n > 5000), "{asked_for:?}");
    }

    /// An outline as a sliced mesh gives it: many short facets round a waved
    /// oval, its corners rounded to a file's decimals, some with noise.
    pub(in crate::planar) fn sliced(r: &mut Random, case: i32) -> PreparedRegion {
        let facets = 20 + (r.next() * 1500.) as usize;
        let round = 10f64.powi(3 + case % 4);
        let noise = [0., 1e-6, 1e-5, 1e-4][(case % 4) as usize];
        let (a, b) = (r.within(3., 40.), r.within(3., 40.));
        let (waves, wave) = (f64::from(2 + case % 5), r.within(0., 0.3));
        let points = (0..facets)
            .map(|i| {
                let t = i as f64 / facets as f64 * TAU;
                let far = 1. + wave * (waves * t).cos();
                let p = [a * far * t.cos(), b * far * t.sin()];
                let [x, y] = p.map(|v| ((v + r.within(-1., 1.) * noise) * round).round() / round);
                [x, y, 0.]
            })
            .collect();
        region(&[points]).prepare(OPTIONS).unwrap()
    }

    #[test]
    fn an_offset_the_kernel_gets_wrong_is_made_again_and_right() {
        // Of 26674 offsets of such outlines, and of their offsets, 67 came out
        // of the kernel wrong, most by millimetres and well formed. Of those:
        // one 1e-4 off, one 14 mm, one that runs through the outline itself,
        // two made right by chords alone, and one with a hole of nothing.
        let (mut wrong, mut chords) = (0, 0);
        for (seed, case) in [
            (0x468f_75f6_91b3_9d02, 3914),
            (0x258b_d924_e472_5bfb, 3605),
            (0x50a2_bda0_756a_600e, 8541),
            (0x1f74_fa61_2209_fb8c, 4256),
            (0x93ea_d2e5_b65c_06e2, 7348),
        ] {
            let mut r = Random(seed);
            let mut source = sliced(&mut r, case);
            for step in 0..3 {
                let size = 10f64.powf(r.within(-2., 1.));
                let delta = if r.next() < 0.5 { size } else { -size };
                let first = super::super::offset_components(
                    &source.shape,
                    delta,
                    source.epsilon,
                    source.origin,
                )
                .and_then(|c| source.finish(c, "", 0., None, 0., 0.));
                let right = first.is_ok_and(|made| {
                    let made = &made.region().definition.components;
                    offset(&source.definition.components, made, asked(delta)).is_ok()
                });
                wrong += usize::from(!right);

                let made = source.offset_prepared(delta).unwrap();
                chords += usize::from(made.report().backend.contains("chorded"));
                let stated = made.report().region.boundary_error_mm;
                let mut points = Random(7);
                for _ in 0..400 {
                    let p = [points.within(-60., 60.), points.within(-60., 60.)];
                    let from = source.query(p).unwrap().signed_clearance_mm.unwrap();
                    if (from - delta).abs() <= 4. * stated {
                        continue;
                    }
                    let found = made.region().query(p).unwrap().signed_clearance_mm;
                    assert_eq!(
                        found.is_some_and(|d| d > 0.),
                        from > delta,
                        "{case}, {step}: {p:?}, {delta}: {from} {found:?}"
                    );
                }
                source = made.into_parts().1;
                if source.definition().components.is_empty() {
                    break;
                }
            }
        }
        // Another host's cosines round the outlines otherwise in places.
        assert!(wrong > 2, "{wrong} wrong at first, {chords} made of chords");
    }
}
