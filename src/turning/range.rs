//! What a turning program does with every insert of a declared range of nose
//! radii and side directions (#336).
//!
//! A program is planned for one insert. This module takes its moves (planned,
//! or read back from the post) and bounds, for every insert of the range:
//! the stock certainly removed and possibly left, the clearance from the
//! part, the gouge, the rubbing of the body below the cutting face, and the
//! surface left on the drawing's lines and arcs. Nothing is planned, posted
//! or allowed here. The mathematics, with the direction every bound errs in,
//! is docs/insert-ranges.md; the notes below name its steps.
//!
//! Frame. Everything is computed in the tool's drawing, (x, z): x away from
//! the material, z along the spindle, an outside right-hand tool. The work's
//! (u, v) = (z, r) is (s·z, m·x), with s the hand and m the side, so a boring
//! tool's material also lies at lower x. The nose circle's centre is the
//! path's point plus `Family::center`.
use super::ops::{
    ControlledPoint, TurnDelta, TurnReplay, TurningJob, feed_a_turn, hull, regroup_region,
    tool_geometry,
};
use super::profile::{Envelope, Seg};
use super::stock::{TurnChange, TurnSide, TurnStock};
use super::tool::{Hand, Insert, Segment, TurningTool, convex_pieces};
use crate::motion::{Curve, Motion, MoveKind, Plane};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

type P2 = [f64; 2];
type P3 = [f64; 3];
/// What the least insert sweeps along each chord of a path (None: nothing
/// there is certainly cut).
type Chords = Vec<Option<Swept>>;
/// A stretch of the drawing, and the deviation's bounds on it.
type Surface = ([P2; 2], Option<[f64; 2]>);

/// Added outward to every bound (mm): binary64 rounding at lathe sizes.
const NOISE: f64 = 1e-9;
/// How far a shape is extended toward its open side (mm): past any stock.
const OPEN: f64 = 1e4;

/// How the tool's offsets were established: where the real nose stands when
/// the program puts the tool at a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RangeDatum {
    /// The insert touched on a diameter and on a face: whatever its radius,
    /// the nose circle touches the two gauge lines the drawn one would.
    TouchOff,
    /// The centre of the nose circle was measured.
    NoseCenter,
}

/// How far each cutting side may be turned from its drawn direction
/// (degrees, [least, most]): positive opens the corner, negative closes it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SideTurns {
    /// The side facing the feed (toward -z for a right-hand tool).
    pub major_deg: [f64; 2],
    pub minor_deg: [f64; 2],
}

/// The inserts a tool may hold. Every value is the caller's.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InsertRange {
    /// The cutting corner's radius (a round insert's radius), [least, most].
    pub nose_radius_mm: [f64; 2],
    /// Required for an insert with sides, refused for a round one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sides: Option<SideTurns>,
    pub datum: RangeDatum,
    /// The measuring method and its source, in the caller's words.
    pub measured_by: String,
}

impl InsertRange {
    /// Whether the range is a single insert.
    pub fn exact(&self) -> bool {
        self.nose_radius_mm[0] == self.nose_radius_mm[1]
            && self.sides.is_none_or(|s| {
                s.major_deg[0] == s.major_deg[1] && s.minor_deg[0] == s.minor_deg[1]
            })
    }
}

/// The surface one cut leaves on a line or an arc of the drawing.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Deviation {
    /// Index of the drawing's segment (the part's profile, or the bore's for
    /// a boring tool).
    pub profile_segment: usize,
    /// The stretch of it the bounds hold on: [radius, z] at both ends.
    pub from_mm: [f64; 2],
    pub to_mm: [f64; 2],
    /// Distance from the drawing to the surface left, along the drawing's
    /// normal, [least, most]: positive is metal left, negative is cut past
    /// the drawing. None: the drawn arc is smaller than the range's shift of
    /// the nose, and has no such surface.
    pub deviation_mm: Option<[f64; 2]>,
}

/// What one move does with every insert of its tool's range. The values are
/// None where there is nothing to measure (no part, stock or chuck in reach)
/// and for a tool without a range.
#[derive(Clone, Debug, Serialize)]
pub struct MoveBounds {
    pub motion_id: u64,
    pub operation: String,
    pub tool: String,
    pub kind: MoveKind,
    /// The stock change: each cell's bounds hold for every insert.
    pub stock: TurnDelta,
    /// The insert's distance from the part along the radius, as the run
    /// report measures it, [least, most].
    pub part_clearance_mm: Option<[f64; 2]>,
    /// The least allowance that would admit the move, [least, most].
    pub gouge_mm: Option<[f64; 2]>,
    /// The holder's least distance from the part and from the stock.
    pub holder_clearance_mm: Option<f64>,
    /// How far, at most, the insert's body below its face reaches into stock
    /// its cutting face has not cleared (0: it stays clear).
    pub rub_mm: Option<f64>,
    /// The same for the holder.
    pub holder_rub_mm: Option<f64>,
    /// How far, at most, stock is met beyond the cutting edges.
    pub beyond_edges_mm: Option<f64>,
    /// How far, at most, a rapid reaches into the stock.
    pub rapid_contact_mm: Option<f64>,
    /// The tool's least distance from the chuck face.
    pub chuck_clearance_mm: Option<f64>,
    pub surfaces: Vec<Deviation>,
    /// What an insert of the range can do that the setup does not allow.
    pub findings: Vec<String>,
}

fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn plus(a: P2, b: P2) -> P2 {
    [a[0] + b[0], a[1] + b[1]]
}
fn mix(a: P2, ka: f64, b: P2, kb: f64) -> P2 {
    [ka * a[0] + kb * b[0], ka * a[1] + kb * b[1]]
}
fn norm(a: P2) -> f64 {
    metallic::hypot(a[0], a[1])
}
fn direction(angle: f64) -> P2 {
    let (sin, cos) = metallic::sincos(angle);
    [cos, sin]
}
fn cot(angle: f64) -> f64 {
    let (sin, cos) = metallic::sincos(angle);
    cos / sin
}
/// The two ends of a range, once when they are the same.
fn ends(range: [f64; 2]) -> Vec<f64> {
    if range[0] == range[1] {
        vec![range[0]]
    } else {
        range.to_vec()
    }
}
/// A convex shape carried over `points`: the hull of its poses there.
fn carried(shape: &[P2], points: &[P2]) -> Vec<P2> {
    hull(
        points
            .iter()
            .flat_map(|c| shape.iter().map(|p| plus(*p, *c)))
            .collect(),
    )
}
/// Points whose hull holds the disc of radius `by` about `p`.
fn grown(p: P2, by: f64) -> Vec<P2> {
    if by == 0. {
        return vec![p];
    }
    [[by, by], [by, -by], [-by, by], [-by, -by]]
        .iter()
        .map(|d| plus(p, *d))
        .collect()
}
/// The side of the points' hull facing the material: its least x over z, as
/// points in rising z.
fn floor(mut points: Vec<P2>) -> Vec<P2> {
    points.sort_by(|a, b| a[1].total_cmp(&b[1]).then(a[0].total_cmp(&b[0])));
    let mut chain: Vec<P2> = vec![];
    for p in points {
        if chain.last().is_some_and(|q| q[1] == p[1]) {
            continue;
        }
        while let [.., a, b] = chain[..] {
            if (b[0] - a[0]) * (p[1] - a[1]) < (p[0] - a[0]) * (b[1] - a[1]) {
                break;
            }
            chain.pop();
        }
        chain.push(p);
    }
    chain
}
/// A floor's x at the station z (None: it does not reach there).
fn floor_at(chain: &[P2], z: f64) -> Option<f64> {
    let (first, last) = (chain.first()?, chain.last()?);
    if z < first[1] || z > last[1] {
        return None;
    }
    let i = chain.partition_point(|p| p[1] < z);
    let q = chain[i];
    if q[1] == z || i == 0 {
        return Some(q[0]);
    }
    let p = chain[i - 1];
    Some(p[0] + (z - p[1]) / (q[1] - p[1]) * (q[0] - p[0]))
}
/// A convex region by its two sides over z: its least x, and the negative of
/// its greatest.
#[derive(Clone, Debug)]
struct Swept {
    floor: Vec<P2>,
    top: Vec<P2>,
}
impl Swept {
    fn of(points: &[P2]) -> Self {
        Self {
            floor: floor(points.to_vec()),
            top: floor(points.iter().map(|p| [-p[0], p[1]]).collect()),
        }
    }
    /// The region carried from `p` to `q`.
    fn along(&self, p: P2, q: P2) -> Self {
        let by = |chain: &[P2], sign: f64| {
            floor(
                chain
                    .iter()
                    .flat_map(|x| [p, q].map(|c| [x[0] + sign * c[0], x[1] + c[1]]))
                    .collect(),
            )
        };
        Self {
            floor: by(&self.floor, 1.),
            top: by(&self.top, -1.),
        }
    }
    /// The x it covers at every station from `a` to `b` (its floor is convex
    /// and its top concave: at the two ends).
    fn covers(&self, a: f64, b: f64) -> Option<P2> {
        Some([
            floor_near(&self.floor, a)?.max(floor_near(&self.floor, b)?),
            -floor_near(&self.top, a)?.max(floor_near(&self.top, b)?),
        ])
    }
    /// The stations where it reaches up to `x`.
    fn reaching(&self, x: f64) -> Option<P2> {
        let mut out = [f64::INFINITY, f64::NEG_INFINITY];
        let mut take = |z: f64| out = [out[0].min(z), out[1].max(z)];
        for (i, p) in self.top.iter().enumerate() {
            if p[0] <= -x {
                take(p[1]);
            }
            if let Some(q) = self.top.get(i + 1)
                && (p[0] <= -x) != (q[0] <= -x)
            {
                take(p[1] + (-x - p[0]) / (q[0] - p[0]) * (q[1] - p[1]));
            }
        }
        (out[0] < out[1]).then_some(out)
    }
}
/// `floor_at`, a station a rounding error past an end taken as the end: a
/// face at a bin's boundary covers that bin.
fn floor_near(chain: &[P2], z: f64) -> Option<f64> {
    let (first, last) = (chain.first()?[1], chain.last()?[1]);
    let near = 1e-12 * (1. + z.abs());
    if z < first - near || z > last + near {
        return None;
    }
    floor_at(chain, z.clamp(first, last))
}
/// The higher of two floors where both reach (empty: nowhere).
fn higher(a: &[P2], b: &[P2]) -> Vec<P2> {
    let ([a0, .., a1], [b0, .., b1]) = (a, b) else {
        return vec![];
    };
    let (lo, hi) = (a0[1].max(b0[1]), a1[1].min(b1[1]));
    if lo >= hi {
        return vec![];
    }
    let mut stations = vec![lo, hi];
    stations.extend(
        a.iter()
            .chain(b)
            .map(|p| p[1])
            .filter(|z| lo < *z && *z < hi),
    );
    stations.sort_by(f64::total_cmp);
    stations.dedup();
    let mut out: Vec<P2> = vec![];
    let mut before: Option<(f64, f64, f64)> = None;
    for z in stations {
        let (Some(xa), Some(xb)) = (floor_at(a, z), floor_at(b, z)) else {
            continue;
        };
        if let Some((pz, pa, pb)) = before
            && (pa - pb) * (xa - xb) < 0.
        {
            let k = (pa - pb) / ((pa - pb) - (xa - xb));
            out.push([pa + k * (xa - pa), pz + k * (z - pz)]);
        }
        out.push([xa.max(xb), z]);
        before = Some((z, xa, xb));
    }
    out
}
/// Everything above a floor, as a convex polygon.
fn above(floor: &[P2]) -> Vec<P2> {
    match floor {
        [first, .., last] => {
            let mut points = floor.to_vec();
            points.push([first[0] + OPEN, first[1]]);
            points.push([last[0] + OPEN, last[1]]);
            hull(points)
        }
        _ => floor.to_vec(),
    }
}
/// At most about `most` points of a floor, its ends and lowest point kept:
/// what is above them is above the floor.
fn thinned(floor: &[P2], most: usize) -> Vec<P2> {
    let step = floor.len().div_ceil(most).max(1);
    let lowest = (0..floor.len()).min_by(|a, b| floor[*a][0].total_cmp(&floor[*b][0]));
    floor
        .iter()
        .enumerate()
        .filter(|(i, _)| i % step == 0 || i + 1 == floor.len() || Some(*i) == lowest)
        .map(|(_, p)| *p)
        .collect()
}
/// The hull of points given one at a time. Most of a great many lie within
/// what the ones before them span, and are not kept.
struct Span {
    corners: Vec<P2>,
    fresh: Vec<P2>,
}
impl Span {
    fn new(points: Vec<P2>) -> Self {
        Self {
            corners: hull(points),
            fresh: vec![],
        }
    }
    /// Whether `p` lies in the hull known so far (counter-clockwise).
    fn holds(&self, p: P2) -> bool {
        let c = &self.corners;
        let n = c.len();
        if n < 3 {
            return false;
        }
        let from = |q: P2| sub(q, c[0]);
        let d = from(p);
        if cross(from(c[1]), d) < 0. || cross(from(c[n - 1]), d) > 0. {
            return false;
        }
        // The triangle about the first corner that has its direction.
        let i = 1 + c[2..n - 1].partition_point(|q| cross(from(*q), d) >= 0.);
        cross(sub(c[i + 1], c[i]), sub(p, c[i])) >= 0.
    }
    fn add(&mut self, p: P2) {
        if self.holds(p) {
            return;
        }
        self.fresh.push(p);
        if self.fresh.len() == 1024 {
            self.settle();
        }
    }
    fn settle(&mut self) {
        let mut points = std::mem::take(&mut self.corners);
        points.append(&mut self.fresh);
        self.corners = hull(points);
    }
    fn polygon(mut self) -> Vec<P2> {
        self.settle();
        self.corners
    }
}

/// The common part of two convex polygons, counter-clockwise as `hull`
/// gives them (empty when they have none with area).
fn common(a: &[P2], b: &[P2]) -> Vec<P2> {
    if a.len() < 3 || b.len() < 3 {
        return vec![];
    }
    let mut out = a.to_vec();
    for i in 0..b.len() {
        let (p, q) = (b[i], b[(i + 1) % b.len()]);
        let d = sub(q, p);
        let side = |x: P2| cross(d, sub(x, p));
        let mut next = vec![];
        for k in 0..out.len() {
            let (x, y) = (out[k], out[(k + 1) % out.len()]);
            let (sx, sy) = (side(x), side(y));
            if sx >= 0. {
                next.push(x);
            }
            if (sx >= 0.) != (sy >= 0.) {
                next.push(plus(x, mix(sub(y, x), sx / (sx - sy), [0., 0.], 0.)));
            }
        }
        if next.len() < 3 {
            return vec![];
        }
        out = next;
    }
    hull(out)
}
/// The vertices beyond the nose, from one cutting side's end round the back
/// to the other's, with the many short sides of a rounded corner replaced by
/// a few longer ones that contain them.
fn coarse(chain: &[P2]) -> Vec<P2> {
    let n = chain.len();
    if n < 4 {
        return chain.to_vec();
    }
    let sides: Vec<P2> = chain.windows(2).map(|w| sub(w[1], w[0])).collect();
    let total: f64 = sides.iter().map(|d| norm(*d)).sum();
    let mut kept = vec![0];
    for i in 1..sides.len() {
        let last = sides[kept[kept.len() - 1]];
        let turn = metallic::atan2(cross(last, sides[i]), dot(last, sides[i])).abs();
        let needed = i + 1 == sides.len() || norm(sides[i]) > 0.02 * total || turn > PI / 22.;
        if needed && turn > 1e-6 {
            kept.push(i);
        }
    }
    let mut out = vec![chain[0]];
    for w in kept.windows(2) {
        let (p, d) = (chain[w[0]], sides[w[0]]);
        let (q, e) = (chain[w[1]], sides[w[1]]);
        out.push(plus(p, mix(d, cross(sub(q, p), e) / cross(d, e), d, 0.)));
    }
    out.push(chain[n - 1]);
    out
}

/// A cutting side at the nose.
#[derive(Clone, Debug)]
struct Edge {
    /// Outward unit normal, and the unit direction away from the nose.
    normal: P2,
    along: P2,
    /// Its drawn length from the nose, and the least a size tolerance leaves.
    length: f64,
    least: f64,
    cuts: bool,
    /// How far it may be turned (radians; positive: opened).
    turn: [f64; 2],
}

impl Edge {
    /// The normal and direction after a turn.
    fn turned(&self, by: f64) -> (P2, P2) {
        let (sin, cos) = metallic::sincos(by);
        (
            mix(self.normal, cos, self.along, -sin),
            mix(self.along, cos, self.normal, sin),
        )
    }
    fn width(&self) -> f64 {
        self.turn[1] - self.turn[0]
    }
    /// Where the drawn vertex `p` (from the nose centre) is, from the nose
    /// centre, on an insert whose radius is `grow` larger, this side turned
    /// `by`, the vertex slid `slide` along it.
    fn carry(&self, p: P2, grow: f64, by: f64, slide: f64) -> P2 {
        let (normal, along) = self.turned(by);
        mix(
            normal,
            dot(p, self.normal) + grow,
            along,
            dot(p, self.along) + slide,
        )
    }
}

/// Which cutting sides may carry a drawn vertex beyond the nose: the nearer
/// one, or both when it is about as far from each.
fn carriers(edges: &[Edge; 2], drawn: f64, p: P2) -> Vec<usize> {
    let gap = [0, 1].map(|k: usize| drawn - dot(edges[k].normal, p));
    if gap[0] <= 1e-6 {
        vec![0]
    } else if gap[1] <= 1e-6 {
        vec![1]
    } else if gap[0] <= gap[1] / 2. {
        vec![0]
    } else if gap[1] <= gap[0] / 2. {
        vec![1]
    } else {
        vec![0, 1]
    }
}

/// What carries a point of the insert.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Carry {
    /// The nose circle.
    Nose,
    /// A cutting side, at an end of its turn (0 or 1).
    Side(usize, usize),
    /// Both sides (where they meet below the face).
    Corner,
}

/// A vertex of the insert's body at a corner of the range.
#[derive(Clone, Debug)]
struct Sample {
    /// Seated, from the nose centre: (x, z, y).
    at: P3,
    /// On the cutting face before seating, pulled in by the taper.
    drawn: P2,
    /// Depth below the face, and the insert's radius.
    depth: f64,
    radius: f64,
    carry: Carry,
    /// How far such a point can be off the corners' hull between them.
    spread: f64,
}

/// The kinds of vertices a body has (`Sample::kind`).
const KINDS: usize = 6;

impl Sample {
    /// Which of its vertices this is. Each vertex of an insert between the
    /// range's corners is between the corners' of the same kind: on the nose,
    /// under it (down its cone to where the sides meet), and on or under what
    /// each side carries.
    fn kind(&self) -> usize {
        let under = usize::from(self.depth > 0.);
        match self.carry {
            Carry::Nose | Carry::Corner => under,
            Carry::Side(k, _) => 2 + 2 * k + under,
        }
    }
}

/// A group of normals of the cutting face: those of the nose from
/// `turns[0]` to `turns[1]` past a side's normal, or (`end`) as far the other
/// way from it, round the insert's back, where the side's end is taken for
/// the face's support.
#[derive(Clone, Copy, Debug)]
struct Facet {
    side: usize,
    turns: [f64; 2],
    end: bool,
}

/// What an insert of the range has of a body vertex's class: the vertices of
/// one radius and depth carried alike, by radius, their hull.
struct Cluster {
    radius: f64,
    depth: f64,
    carry: Carry,
    points: Vec<P2>,
}

/// The nose centre (the drawn insert's) at an instant.
struct Pose {
    center: P2,
    /// Where the face's cleared space is counted from, and the share of the
    /// move done by then.
    origin: P2,
    time: f64,
    /// What the result is relative to.
    shown: P2,
}

/// The space an insert's face has cleared, as a move goes.
struct Space<'a> {
    /// The move.
    by: P2,
    /// Whether what the face sweeps on it is cleared.
    cutting: bool,
    /// Back to where the same insert's cut before it began.
    before: P2,
    lag: &'a Lag,
}

/// How far ahead of a body vertex the feed moves what it must keep clear of
/// (`rub.rs`, #252): material beside a point `s` below the face met the face
/// at most s / (2π·v) of a turn before, v its distance from the axis, with
/// the tool that share of the feed back.
struct Lag {
    /// The directions the move has.
    ways: Vec<P2>,
    /// The advance in a turn, and the share of it per mm of depth.
    feed: f64,
    share: f64,
    /// Which way along x is outward from the spindle axis. Toward the axis
    /// the material's own radius falls behind by more than the feed.
    outward: f64,
}
impl Lag {
    fn none() -> Self {
        Self {
            ways: vec![],
            feed: 0.,
            share: 0.,
            outward: 1.,
        }
    }
    /// How far along `normal`, per mm of depth, at most.
    fn ahead(&self, normal: P2) -> f64 {
        self.ways
            .iter()
            .map(|w| {
                let out = if w[0] * self.outward > 0. {
                    (normal[0] * w[0]).max(0.)
                } else {
                    0.
                };
                out + normal[1] * w[1]
            })
            .fold(0., f64::max)
            * self.feed
            * self.share
    }
}

/// Material beyond `normal·p - rate·t > bound` is outside the space the face
/// keeps clear at the instant t (0..1).
#[derive(Clone, Copy, Debug)]
struct Plane2 {
    normal: P2,
    rate: f64,
    bound: f64,
}

/// The parts of a shape moving from `from` (t = 0) to `to` (t = 1), both by
/// vertices, beyond a plane: every point beyond it, and where a line between
/// two points crosses it.
fn beyond(from: &[P2], to: &[P2], plane: &Plane2) -> Vec<P2> {
    let height = |p: &P2, t: f64| (*p, dot(plane.normal, *p) - t * plane.rate - plane.bound);
    let all = from
        .iter()
        .map(|p| height(p, 0.))
        .chain(to.iter().map(|p| height(p, 1.)));
    let (out, rest): (Vec<_>, Vec<_>) = all.partition(|(_, h)| *h > 0.);
    let mut points: Vec<P2> = out.iter().map(|(p, _)| *p).collect();
    for (p, hp) in &out {
        for (q, hq) in &rest {
            points.push(plus(*p, mix(sub(*q, *p), hp / (hp - hq), [0., 0.], 0.)));
        }
    }
    hull(points)
}

/// A line or an arc of the drawing, in the tool's frame.
#[derive(Clone, Copy, Debug)]
enum Drawn {
    /// Its ends and the unit normal toward the tool.
    Line { a: P2, b: P2, normal: P2 },
    /// Its centre, radius, the angle of its first point (from +x toward +z)
    /// and sweep; `convex` 1 where the part bulges, -1 in a fillet.
    Arc {
        center: P2,
        radius: f64,
        start: f64,
        sweep: f64,
        convex: f64,
    },
}

/// A piece of a move: the nose centre of the drawn insert stays in the hull
/// of `points`.
struct Piece {
    points: Vec<P2>,
    /// Chords, and how far the path can be from each (and each from it).
    chords: Vec<(P2, P2, f64)>,
    straight: bool,
}

/// Where the least insert's sides end, from its nose centre, its nose shrunk
/// to `radius` and its sides to `part` of their length: the major side's end,
/// and the minor's on the line through it of the fixed direction. None: past
/// what the minor side has.
fn least_ends(least: &Least, sides: [(P2, P2); 2], radius: f64, part: f64) -> Option<[P2; 2]> {
    let [(n0, t0), (n1, t1)] = sides;
    let major = least.major * part;
    let minor = (radius * cross(least.line, sub(n0, n1)) + major * cross(least.line, t0))
        / cross(least.line, t1);
    (minor > 0. && minor <= least.minor * part)
        .then(|| [mix(n0, radius, t0, major), mix(n1, radius, t1, minor)])
}

/// The two cutting sides of the least insert, turned fully closed: how far
/// each is certainly inside every insert of the range, and the direction of
/// the line joining their ends, the same whatever the radius.
#[derive(Clone, Copy, Debug)]
struct Least {
    major: f64,
    minor: f64,
    line: P2,
}

/// Every insert of a tool's range.
struct Family {
    inner: bool,
    /// The work's (u, v) is (hand·z, side·x).
    hand: f64,
    side: f64,
    /// The controlled point from the drawn nose centre, (u, v).
    tip: P2,
    drawn: f64,
    radii: [f64; 2],
    touch: bool,
    round: bool,
    exact: bool,
    guard: f64,
    /// The major side, then the minor; a round insert's two halves.
    edges: [Edge; 2],
    /// How far a vertex can slide along its side (see `carry`).
    slide: [f64; 2],
    /// The nose arc's angle, least and most over the range.
    nose_arc: [f64; 2],
    /// Directions round the nose, evenly spaced, and their number.
    circle: usize,
    /// The least insert's two sides, when they are credited.
    least: Option<Least>,
    samples: Vec<Sample>,
    /// Hulls of every insert's cutting face and (outside) of its body's
    /// projection, and of both; the face's vertices beyond the nose.
    face: Vec<P2>,
    body: Vec<P2>,
    whole: Vec<P2>,
    far: Vec<P2>,
    facets: Vec<Facet>,
    /// Each side's turns, no farther apart than a facet's normals.
    turns: [Vec<f64>; 2],
    /// The farthest a vertex is from the nose centre, the lowest x one is at,
    /// and the most one can be off the hull of the range's corners.
    reach: f64,
    lowest: f64,
    spread: f64,
    /// The taper's tangent; bounds on how the seat changes a point with a
    /// turn (docs/insert-ranges.md, "Rubbing").
    taper: f64,
    thickness: f64,
    shrink: f64,
    lift: f64,
    sway: f64,
    holder: Vec<Vec<P3>>,
    /// What every insert's cutting face has.
    shield: Vec<P2>,
    /// What must not lead into the stock, and its outward normals.
    back: Vec<(Vec<P2>, Vec<P2>)>,
    /// The sine of the largest turn from the drawn directions.
    swing: f64,
    drawing: Vec<Drawn>,
}

impl Family {
    /// The nose centre of an insert of radius `r` from the drawn one's.
    fn center(&self, r: f64) -> P2 {
        if self.touch {
            [r - self.drawn; 2]
        } else {
            [0., 0.]
        }
    }
    fn to_work(&self, p: P2) -> P2 {
        [self.hand * p[1], self.side * p[0]]
    }
    fn in_tool(&self, p: P2) -> P2 {
        [self.side * p[1], self.hand * p[0]]
    }
    fn work(&self, polygon: &[P2]) -> Vec<P2> {
        polygon.iter().map(|p| self.to_work(*p)).collect()
    }

    fn new(tool: &TurningTool, range: &InsertRange, job: &TurningJob) -> Result<Self, String> {
        let id = &tool.id;
        let fail = |what: &str| Err(format!("turning tool {id:?}: its insert range: {what}"));
        let Insert::Outline {
            outline,
            corner,
            cutting,
            programming_point_mm,
        } = &tool.insert
        else {
            return fail(
                "a nose radius and side range is an outline insert's; a grooving, threading or drilling tool's size is its declared width, profile or diameter: check the program with the largest and with the smallest it can have",
            );
        };
        // Everything the ordinary checks refuse, first and in their words.
        let geometry = tool_geometry(tool, job.controlled_point)?;
        let shape = tool.shape()?;
        let body = match tool.body.as_ref() {
            Some(body) if body.solid_bar.is_some() => {
                return fail(
                    "a solid boring bar has no insert to vary; declare its head's outline as measured",
                );
            }
            Some(body) => body.insert.as_ref(),
            None => None,
        };
        let Some(body) = body else {
            return fail("the tool declares no insert body");
        };
        let drawn = tool.nose_radius_mm;
        let radii = range.nose_radius_mm;
        if !(radii
            .iter()
            .all(|r| r.is_finite() && (0. ..=50.).contains(r))
            && radii[0] <= radii[1])
        {
            return fail("nose_radius_mm is the least and the most radius, 0..50 mm");
        }
        if !(radii[0]..=radii[1]).contains(&drawn) {
            return fail(&format!(
                "nose radii {} to {} mm do not contain {drawn} mm, the radius the tool declares and the program is planned with; correct one of them",
                radii[0], radii[1]
            ));
        }
        if range.measured_by.trim().is_empty() {
            return fail(
                "measured_by must say how the radius and sides were measured, or which document states them",
            );
        }
        let touch = range.datum == RangeDatum::TouchOff;
        if touch
            && job.controlled_point == ControlledPoint::Tip
            && programming_point_mm
                .iter()
                .any(|v| (v + drawn).abs() > 1e-9 * (1. + drawn))
        {
            return fail(
                "a touch-off on a diameter and a face finds the point one nose radius from the nose centre along both, and the insert's programming point is another: move the programming point there, or measure the nose centre (datum nose_center)",
            );
        }
        let nose = match outline.segments.get(*corner) {
            Some(Segment::Arc { center_mm, .. }) => *center_mm,
            _ => return fail("the insert's corner must be an arc"),
        };
        let round = outline.segments.iter().all(|s| {
            matches!(s, Segment::Arc { center_mm, radius_mm, .. }
                if norm(sub(*center_mm, nose)) <= 1e-9 && (radius_mm - drawn).abs() <= 1e-9)
        });
        let turns = match (range.sides, round) {
            (Some(_), true) => {
                return fail("a round insert has no sides: give its radius only");
            }
            (None, false) => {
                return fail(
                    "say how far each side may be turned from its drawn direction (0, 0 for a side known to be as drawn)",
                );
            }
            (None, true) => [[0., 0.]; 2],
            (Some(s), false) => [s.major_deg, s.minor_deg],
        };
        if turns
            .iter()
            .any(|t| !(t.iter().all(|v| v.is_finite()) && (t[0]..=t[1]).contains(&0.)))
        {
            return fail(
                "each side's turn is the least and the most, in degrees, with the drawn direction (0) between them",
            );
        }
        let turns = turns.map(|t| t.map(f64::to_radians));
        if convex_pieces(&shape.insert).len() != 1 {
            return fail(
                "the insert's outline is not convex; the bounds are worked out for convex inserts",
            );
        }

        // The two cutting sides.
        let mut edges = if round {
            // The half of the circle facing the material, and the other.
            [-1., 1.].map(|z| Edge {
                normal: [0., z],
                along: [-z, 0.],
                length: 0.,
                least: 0.,
                cuts: false,
                turn: [0., 0.],
            })
        } else {
            let count = outline.segments.len();
            let all = outline.ends();
            let before = (corner + count - 1) % count;
            let after = (corner + 1) % count;
            let mut sides = vec![];
            for (index, far, near) in [
                (before, all[before].0, all[before].1),
                (after, all[after].1, all[after].0),
            ] {
                if !matches!(outline.segments[index], Segment::Line { .. }) {
                    return fail(
                        "the outline next to the nose must be straight cutting sides (their directions are what the range turns)",
                    );
                }
                let (far, near) = (sub(far, nose), sub(near, nose));
                let length = norm(sub(far, near));
                if length <= 1e-9 {
                    return fail("a side at the nose has no length");
                }
                let along = mix(sub(far, near), 1. / length, near, 0.);
                sides.push((along, near, far, cutting.contains(&index)));
            }
            let mut found = vec![];
            for [(along, near, far, cuts), (other, ..)] in
                [[sides[0], sides[1]], [sides[1], sides[0]]]
            {
                let mut normal = [along[1], -along[0]];
                if dot(normal, other) > 0. {
                    normal = [-normal[0], -normal[1]];
                }
                if norm(sub(near, mix(normal, drawn, normal, 0.))) > 1e-6 {
                    return fail("the sides at the nose must be tangent to it");
                }
                let on = |p: P2| (dot(normal, p) - drawn).abs() <= 1e-6;
                let least = shape
                    .edges
                    .iter()
                    .filter(|e| on(e[0]) && on(e[1]))
                    .map(|e| dot(along, e[0]).max(dot(along, e[1])))
                    .fold(0., f64::max);
                let length = dot(along, far);
                found.push(Edge {
                    normal,
                    along,
                    length,
                    least: least.min(length),
                    cuts,
                    turn: [0., 0.],
                });
            }
            let second = found.remove(1);
            let first = found.remove(0);
            // The major side faces the feed.
            if first.normal[1] <= second.normal[1] {
                [first, second]
            } else {
                [second, first]
            }
        };
        for (edge, turn) in edges.iter_mut().zip(turns) {
            edge.turn = turn;
        }

        // The corner angle, drawn and at the range's ends.
        let angle = if round {
            0.
        } else {
            let (a, b) = (edges[0].along, edges[1].along);
            metallic::atan2(cross(a, b).abs(), dot(a, b))
        };
        let angles = [0, 1].map(|i: usize| angle + edges[0].turn[i] + edges[1].turn[i]);
        let mut slide = [0f64; 2];
        if !round {
            let limit = 1f64.to_radians();
            if angles[0] < limit
                || angles[1] > PI - limit
                || edges.iter().any(|e| e.width() > PI / 6.)
            {
                return fail(
                    "the sides' turns leave no insert: its corner must stay between 1 and 179 degrees, each side's range within 30 degrees",
                );
            }
            for r in radii {
                for e in angles {
                    let v = drawn * cot(angle / 2.) - r * cot(e / 2.);
                    slide = [slide[0].min(v), slide[1].max(v)];
                }
            }
            if touch {
                // The gauge must meet the nose, not a side, on every insert.
                let (_, major) = edges[0].turned(edges[0].turn[1]);
                let (_, minor) = edges[1].turned(edges[1].turn[1]);
                if major[1] < -1e-12 || minor[0] < -1e-12 {
                    return fail(
                        "a gauge on a face or a diameter can meet one of the insert's sides before its nose, so the touch does not say where the nose is; measure the nose centre (datum nose_center)",
                    );
                }
            }
        }

        // Directions round the nose close enough that a polygon through or
        // around it is within a small part of the tolerance.
        let guard = job.tolerance_mm;
        let step = (guard / (4. * radii[1].max(1e-3))).sqrt();
        let circle = (((TAU / step / 8.).ceil() as usize) * 8).clamp(64, 2880);
        let step = TAU / circle as f64;
        let hand = if tool.hand == Hand::Left { -1. } else { 1. };
        let side = if tool.side == TurnSide::Inner {
            -1.
        } else {
            1.
        };

        // The seat, as a linear map of (x, z, y): a rotation.
        let columns = {
            let [x, z] = super::body::seated_axes(tool, &shape.insert);
            let y = [
                x[1] * z[2] - x[2] * z[1],
                x[2] * z[0] - x[0] * z[2],
                x[0] * z[1] - x[1] * z[0],
            ];
            [x, z, y]
        };
        let seated = |p: P2, depth: f64| -> P3 {
            std::array::from_fn(|i| {
                p[0] * columns[0][i] + p[1] * columns[1][i] - depth * columns[2][i]
            })
        };
        let taper = metallic::tan(body.insert_clearance_deg.to_radians());
        let thickness = body.insert_thickness_mm;

        // The vertices beyond the nose.
        let far = if round {
            vec![]
        } else {
            let polygon = hull(shape.insert.clone());
            let n = polygon.len();
            // `tool::circumscribed` keeps the nose's own within this.
            let near = |p: P2| norm(p) <= drawn * 1.0002 + 1e-9;
            let Some(start) = (0..n).find(|&i| near(polygon[i]) && !near(polygon[(i + 1) % n]))
            else {
                return fail("the insert's outline has no nose");
            };
            let chain: Vec<P2> = (1..n)
                .map(|k| polygon[(start + k) % n])
                .take_while(|p| !near(*p))
                .collect();
            coarse(&chain)
        };
        let on_side = |p: P2, k: usize| !round && (drawn - dot(edges[k].normal, p)).abs() <= 1e-6;

        // The body at the range's corners: rings at the depths where its
        // section changes form, by half as many points as the face.
        let ring = circle / 2;
        let deep = thickness * taper;
        let mut nodes = ends(radii);
        if radii[0] < deep && deep < radii[1] {
            nodes.push(deep);
        }
        let around = 1. / metallic::cos(step);
        let widest = edges[0].width().max(edges[1].width());
        let mut samples: Vec<Sample> = vec![];
        for &r in &nodes {
            let mut depths = vec![0., thickness];
            if taper > 0. && r < deep {
                depths.push(r / taper);
            }
            for depth in depths {
                let left = r - depth * taper;
                if left.abs() <= 1e-9 {
                    samples.push(Sample {
                        at: seated([0., 0.], depth),
                        drawn: [0., 0.],
                        depth,
                        radius: r,
                        carry: Carry::Nose,
                        spread: 0.,
                    });
                } else if left > 0. {
                    for k in 0..ring {
                        let d = direction((k as f64 + 0.5) * 2. * step);
                        let p = mix(d, left * around, d, 0.);
                        samples.push(Sample {
                            at: seated(p, depth),
                            drawn: p,
                            depth,
                            radius: r,
                            carry: Carry::Nose,
                            spread: 0.,
                        });
                    }
                } else if !round {
                    // Deeper than the nose: where the pulled-in sides meet,
                    // (r - d)·(n1 + n2)/(1 + n1·n2) from the centre. Its
                    // second derivative in the turns is under 3/sin³(ε/2).
                    let (sin, _) = metallic::sincos(angles[0] / 2.);
                    let spread = 0.2 * widest * widest * left.abs() / (sin * sin * sin);
                    for a in ends(edges[0].turn) {
                        for b in ends(edges[1].turn) {
                            let (n1, n2) = (edges[0].turned(a).0, edges[1].turned(b).0);
                            let k = left / (1. + dot(n1, n2));
                            let p = mix(n1, k, n2, k);
                            samples.push(Sample {
                                at: seated(p, depth),
                                drawn: p,
                                depth,
                                radius: r,
                                carry: Carry::Corner,
                                spread,
                            });
                        }
                    }
                }
            }
            for &p in &far {
                for k in carriers(&edges, drawn, p) {
                    let edge = &edges[k];
                    for (end, by) in ends(edge.turn).into_iter().enumerate() {
                        for along in ends(slide) {
                            for depth in [0., thickness] {
                                // The taper pulls a point on the side in with
                                // it; a far corner is left out (larger).
                                let inset = if on_side(p, k) { depth * taper } else { 0. };
                                let q = edge.carry(p, r - drawn - inset, by, along);
                                let (_, cos) = metallic::sincos(edge.width() / 2.);
                                samples.push(Sample {
                                    at: seated(q, depth),
                                    drawn: q,
                                    depth,
                                    radius: r,
                                    carry: Carry::Side(k, end),
                                    spread: norm(q) * (1. - cos),
                                });
                            }
                        }
                    }
                }
            }
        }

        // How far the seat is from leaving the face as it is drawn.
        let shrink = [
            columns[0][0] - 1.,
            columns[0][1],
            columns[1][0],
            columns[1][1] - 1.,
        ]
        .iter()
        .map(|v| v * v)
        .sum::<f64>()
        .sqrt();
        let mut family = Family {
            inner: tool.side == TurnSide::Inner,
            hand,
            side,
            tip: geometry.tip,
            drawn,
            radii,
            touch,
            round,
            exact: range.exact(),
            guard,
            slide,
            nose_arc: if round {
                [TAU, TAU]
            } else {
                [PI - angles[1], PI - angles[0]]
            },
            circle,
            least: None,
            reach: samples
                .iter()
                .map(|s| norm(s.drawn).max(norm([s.at[0], s.at[1]])))
                .fold(0., f64::max),
            lowest: 0.,
            spread: samples.iter().map(|s| s.spread).fold(0., f64::max),
            samples,
            face: vec![],
            body: vec![],
            whole: vec![],
            far: vec![],
            facets: vec![],
            turns: [0, 1].map(|k: usize| {
                let [lo, hi] = edges[k].turn;
                let n = ((hi - lo) / (2. * step)).ceil() as usize;
                if n == 0 {
                    vec![lo]
                } else {
                    (0..=n)
                        .map(|i| {
                            if i == n {
                                hi
                            } else {
                                lo + (hi - lo) * i as f64 / n as f64
                            }
                        })
                        .collect()
                }
            }),
            taper,
            thickness,
            shrink,
            lift: metallic::hypot(columns[2][0], columns[2][1]),
            sway: metallic::hypot(columns[0][2], columns[1][2]),
            holder: vec![],
            shield: vec![],
            back: vec![],
            swing: metallic::sin(
                edges
                    .iter()
                    .flat_map(|e| e.turn)
                    .fold(0., |m: f64, t| m.max(t.abs())),
            ),
            drawing: drawing(job, tool.side == TurnSide::Inner, hand, side)?,
            edges,
        };
        family.lowest = family
            .samples
            .iter()
            .map(|s| family.center(s.radius)[0] + s.at[0])
            .fold(f64::INFINITY, f64::min);
        family.least = family.credit(angles);
        family.outlines();
        family.facets = family.normals(2. * step);
        let faces: Vec<Vec<P2>> = ends(radii)
            .into_iter()
            .filter_map(|r| family.certain_face(r, 0., &[]))
            .collect();
        family.shield = match &faces[..] {
            [one] => one.clone(),
            [a, b] => common(a, b),
            _ => vec![],
        };
        // The holder goes with the corner where the sides meet, or stays
        // where the drawn insert has it, or anywhere between.
        let mut offsets = vec![[0., 0.]];
        if round {
            for r in ends(radii) {
                offsets.extend(grown(family.center(r), (r - drawn).abs()));
            }
        } else {
            let sharp = |a: f64, b: f64, r: f64| {
                let (n1, n2) = (family.edges[0].turned(a).0, family.edges[1].turned(b).0);
                let k = r / (1. + dot(n1, n2));
                mix(n1, k, n2, k)
            };
            let home = sharp(0., 0., drawn);
            let (sin, _) = metallic::sincos(angles[0] / 2.);
            let spread = 0.2 * widest * widest * radii[1] / (sin * sin * sin);
            for r in ends(radii) {
                for a in ends(family.edges[0].turn) {
                    for b in ends(family.edges[1].turn) {
                        let at = plus(family.center(r), sub(sharp(a, b, r), home));
                        offsets.extend(grown(at, spread));
                    }
                }
            }
        }
        let offsets = hull(offsets);
        family.holder = geometry
            .holder_body
            .iter()
            .map(|piece| {
                piece
                    .iter()
                    .flat_map(|p| {
                        let q = family.in_tool([p[0], p[1]]);
                        let y = p[2];
                        offsets.iter().map(move |o| [q[0] + o[0], q[1] + o[1], y])
                    })
                    .collect()
            })
            .collect();
        // The non-cutting sides and corners wherever they can be, and the
        // stretch of each cutting side some insert of the range lacks.
        let mut back = vec![];
        for (points, normals) in shape.back.iter().flatten() {
            let mut zone = vec![];
            for r in ends(radii) {
                let center = family.center(r);
                for &p in points {
                    if round {
                        zone.push(plus(center, mix(p, r / drawn, p, 0.)));
                        continue;
                    }
                    for k in carriers(&family.edges, drawn, p) {
                        let edge = &family.edges[k];
                        let (_, cos) = metallic::sincos(edge.width() / 2.);
                        for by in ends(edge.turn) {
                            for along in ends(slide) {
                                let q = edge.carry(p, r - drawn, by, along);
                                zone.extend(grown(plus(center, q), norm(q) * (1. - cos)));
                            }
                        }
                    }
                }
            }
            back.push((hull(zone), normals.clone()));
        }
        for edge in family.edges.iter().filter(|e| e.cuts) {
            let stretch = [(edge.least + slide[0]).max(0.), edge.length + slide[1]];
            if stretch[1] - stretch[0] <= 1e-12 {
                continue;
            }
            let (_, cos) = metallic::sincos(edge.width() / 2.);
            let mut zone = vec![];
            for r in ends(radii) {
                for by in ends(edge.turn) {
                    let (normal, along) = edge.turned(by);
                    for l in stretch {
                        let q = mix(normal, r, along, l);
                        zone.extend(grown(plus(family.center(r), q), norm(q) * (1. - cos)));
                    }
                }
            }
            back.push((hull(zone), vec![edge.normal]));
        }
        family.back = back;
        Ok(family)
    }

    /// The sides turned fully closed: each one's normal and direction.
    fn closed(&self) -> [(P2, P2); 2] {
        [0, 1].map(|k: usize| self.edges[k].turned(self.edges[k].turn[0]))
    }

    /// The least insert's sides ("The turns"): how far each, turned fully
    /// closed, lies inside every insert of the range, and the line joining
    /// their ends. None: not both cut, or too short for the nose to lie
    /// behind that line.
    fn credit(&self, angles: [f64; 2]) -> Option<Least> {
        if self.round {
            return None;
        }
        let [r0, r1] = self.radii;
        let within = |k: usize| -> Option<f64> {
            let (edge, other) = (&self.edges[k], &self.edges[1 - k]);
            let least = edge.least + self.slide[0];
            if !edge.cuts || least <= 0. {
                return None;
            }
            // From the sharp corner: this side at its longest, the other at
            // its shortest, give the narrowest angle at this side's end.
            let long = edge.length + self.slide[1] + r1 * cot(angles[0] / 2.);
            let short = (other.least + self.slide[0]).max(0.) + r0 * cot(angles[1] / 2.);
            if short <= 0. {
                return None;
            }
            let worst = angles.iter().fold(0., |w: f64, e| {
                let (sin, cos) = metallic::sincos(*e);
                w.max((long / short - cos) / sin)
            });
            let (sin, cos) = metallic::sincos(edge.width());
            let l = (least - r1 * (1. - cos) * worst) / (1. + sin * worst);
            (l > 0.).then_some(l)
        };
        let (major, minor) = (within(0)?, within(1)?);
        let [(n0, t0), (n1, t1)] = self.closed();
        // The line as it is at one end of the radius range, the minor side a
        // little short of its end so that it has room at the other.
        [r1, r0]
            .into_iter()
            .map(|r| Least {
                major,
                minor,
                line: sub(mix(n1, r, t1, 0.99 * minor), mix(n0, r, t0, major)),
            })
            .find(|least| {
                [r0, r1].into_iter().all(|r| {
                    least_ends(least, self.closed(), r, 1.).is_some_and(|[a, _]| {
                        // The nose behind the line, seen from beyond it.
                        let l = norm(least.line);
                        let away = [least.line[1] / l, -least.line[0] / l];
                        let away = if dot(away, plus(t0, t1)) < 0. {
                            [-away[0], -away[1]]
                        } else {
                            away
                        };
                        dot(away, a) >= r
                    })
                })
            })
    }

    /// The hulls of every insert's face and body.
    fn outlines(&mut self) {
        let step = TAU / self.circle as f64;
        let around = 1. / metallic::cos(step / 2.);
        let mut face = vec![];
        for r in ends(self.radii) {
            let center = self.center(r);
            for k in 0..self.circle {
                let d = direction((k as f64 + 0.5) * step);
                face.push(plus(center, mix(d, r * around, d, 0.)));
            }
        }
        let mut far = vec![];
        let mut body = vec![];
        for s in &self.samples {
            let center = self.center(s.radius);
            if s.depth == 0. && matches!(s.carry, Carry::Side(..)) {
                far.extend(grown(plus(center, s.drawn), s.spread));
            }
            if !self.inner {
                body.extend(grown(plus(center, [s.at[0], s.at[1]]), s.spread));
            }
        }
        face.extend(&far);
        self.face = hull(face);
        self.far = hull(far);
        self.whole = hull(self.face.iter().chain(&body).copied().collect());
        self.body = hull(body);
    }

    /// The normals of the cutting face, all round it, in groups.
    fn normals(&self, step: f64) -> Vec<Facet> {
        let mut out = vec![];
        for k in 0..2 {
            let mut group = |span: f64, end: bool| {
                if span > 0. {
                    let n = (span / step).ceil() as usize;
                    out.extend((0..n).map(|i| Facet {
                        side: k,
                        turns: [span * i as f64 / n as f64, span * (i + 1) as f64 / n as f64],
                        end,
                    }));
                }
            };
            // Half the nose, from this side's normal, and the other way half
            // of what is round the back.
            group(self.nose_arc[1] / 2., false);
            group((TAU - self.nose_arc[0]) / 2., true);
        }
        out
    }

    /// What every insert of radius `r` (whatever its sides' turns) cuts with
    /// anywhere within `slack` of where it is: a polygon inside it, from the
    /// drawn nose centre. `extra`: directions its nose is met exactly in.
    fn certain_face(&self, r: f64, slack: f64, extra: &[P2]) -> Option<Vec<P2>> {
        let left = r - slack;
        if left < 0. || (slack > 0. && self.radii[0] <= slack) {
            return None;
        }
        let center = self.center(r);
        let step = TAU / self.circle as f64;
        let mut points: Vec<P2> = (0..self.circle)
            .map(|k| direction(k as f64 * step))
            .chain(extra.iter().copied())
            .map(|d| plus(center, mix(d, left, d, 0.)))
            .collect();
        // Shrunk about its end, a side keeps the slack all along it.
        let part = if slack > 0. {
            1. - slack / self.radii[0]
        } else {
            1.
        };
        if let Some(least) = &self.least {
            let sides = self.closed();
            // For every radius of the range, or for none: the inserts between
            // two radii then have what both have.
            let all = self
                .radii
                .iter()
                .all(|r| least_ends(least, sides, r - slack, part).is_some());
            if let (true, Some(ends)) = (all, least_ends(least, sides, left, part)) {
                points.extend(ends.map(|p| plus(center, p)));
                points.extend(sides.map(|(n, _)| plus(center, mix(n, left, n, 0.))));
            }
        }
        Some(hull(points))
    }

    /// Where a body vertex is by radius, as x, the drawn nose centre at x =
    /// `c`: its distance from the axis (with it), and its place on the centre
    /// plane, which no point between vertices is nearer the axis than.
    fn by_radius(&self, s: &Sample, c: f64) -> Vec<(f64, Option<f64>)> {
        let x = c + self.center(s.radius)[0] + s.at[0];
        if s.at[2] == 0. {
            // On the plane of the axis.
            return vec![(x, None)];
        }
        let radius = metallic::hypot(x, s.at[2]);
        if self.inner {
            // Past the axis the least radius is the axis itself.
            vec![(-radius, Some(radius)), (x.min(0.), None)]
        } else {
            vec![(radius, Some(radius)), (x, None)]
        }
    }

    /// Everywhere an insert of the range has its body, the drawn nose centre
    /// at `c`.
    fn body_at(&self, c: P2) -> Vec<P2> {
        if self.inner {
            hull(
                self.samples
                    .iter()
                    .flat_map(|s| {
                        let z = c[1] + self.center(s.radius)[1] + s.at[1];
                        self.by_radius(s, c[0])
                            .into_iter()
                            .flat_map(move |(x, _)| grown([x, z], s.spread))
                    })
                    .collect(),
            )
        } else {
            self.body.iter().map(|p| plus(*p, c)).collect()
        }
    }

    /// The facets some insert's body is not certainly behind while its own
    /// face is there, the drawn nose centre's x anywhere in `centers`
    /// ("Rubbing below the cutting face").
    fn exposed_facets(&self, centers: P2, lag: &Lag) -> Vec<usize> {
        struct Image {
            sample: usize,
            at: P2,
            /// How much more a value can be between the ends of the turns: for
            /// the side that carries the point; for any other normal, of the
            /// point's place and of its distance from its place on the face.
            own: f64,
            place: f64,
            offset: f64,
        }
        let widths = [self.edges[0].width(), self.edges[1].width()];
        let turn = widths[0] + widths[1];
        let mut images = vec![];
        for (i, s) in self.samples.iter().enumerate() {
            for c in ends(centers) {
                let base = c + self.center(s.radius)[0];
                for (x, radius) in self.by_radius(s, c) {
                    if radius.is_none() && c != centers[0] && !(self.inner && x == 0.) {
                        // On the plane it goes with the nose: the same.
                        continue;
                    }
                    let at = [x - base, s.at[1]];
                    let reach = norm(s.drawn).max(norm(at)).max(norm([s.at[0], s.at[1]]));
                    // How fast a radius changes with the turns.
                    let slope = radius.map_or(0., |h| {
                        let y = s.at[2].abs() + turn / 2. * self.sway * reach;
                        let h = h - turn / 2. * (1. + self.sway) * reach;
                        if h > 0. {
                            y / h * (1. + self.sway) * reach
                        } else {
                            f64::INFINITY
                        }
                    });
                    let own = match s.carry {
                        Carry::Side(k, _) if widths[k] > 0. => {
                            let w = widths[k];
                            let mut second = 4. * self.shrink * reach + s.depth * self.lift;
                            if let Some(h) = radius {
                                // The radius's own second derivative.
                                let y = s.at[2].abs() + w / 2. * self.sway * reach;
                                let h = h - w / 2. * (1. + self.sway) * reach;
                                second += if h > 0. {
                                    let bend = (y + self.sway * h) * reach / h;
                                    bend * bend / h + 3. * slope + y
                                } else {
                                    f64::INFINITY
                                };
                            }
                            (w * w / 8. * second).min(4. * w * reach)
                        }
                        _ => 0.,
                    };
                    // The nose stays as the sides turn (its normals are all
                    // taken). Any other point is taken at the ends of both
                    // turns, no farther than half their widths away; nothing
                    // changes faster than by the turn times the reach.
                    let (place, offset) = if turn > 0. && s.carry != Carry::Nose {
                        let off = norm(sub(at, s.drawn));
                        let most = 2. * turn * (reach + s.depth);
                        let rate = off + self.shrink * reach + slope;
                        // Where the sides meet below the face, off the hull of
                        // the ends by this besides.
                        let meet = if s.carry == Carry::Corner {
                            2. * s.spread
                        } else {
                            0.
                        };
                        (most + meet, (turn / 2. * rate).min(most) + meet)
                    } else {
                        (0., 0.)
                    };
                    images.push(Image {
                        sample: i,
                        at,
                        own,
                        place,
                        offset,
                    });
                }
            }
        }
        // A body is behind a normal when each of its vertices is, so either
        // test will do for each kind of them. The first: a body point is its
        // place on the face and an offset (the seat's tilt, the radius off
        // the plane, less the taper). Where the offsets are behind every
        // normal, so are the points, whatever the outline. Few differ: by
        // what carries them and their depth.
        struct Offsets {
            kind: usize,
            depth: f64,
            carry: Carry,
            points: Vec<P2>,
            pad: f64,
        }
        let mut offsets: Vec<Offsets> = vec![];
        for image in &images {
            let s = &self.samples[image.sample];
            let off = sub(image.at, s.drawn);
            let pad = match s.carry {
                Carry::Side(..) => image.own.max(image.offset),
                _ => image.offset,
            };
            match offsets
                .iter_mut()
                .find(|o| o.depth == s.depth && o.carry == s.carry)
            {
                Some(o) => {
                    o.points.push(off);
                    o.pad = o.pad.max(pad);
                }
                None => offsets.push(Offsets {
                    kind: s.kind(),
                    depth: s.depth,
                    carry: s.carry,
                    points: vec![off],
                    pad,
                }),
            }
        }
        for o in &mut offsets {
            o.points = hull(std::mem::take(&mut o.points));
        }
        let deep = self.thickness * self.taper;
        let mut out = vec![];
        for (index, facet) in self.facets.iter().enumerate() {
            let edge = &self.edges[facet.side];
            let turns = &self.turns[facet.side];
            let last = turns.len() - 1;
            // Each turn's two normals, and how much the feed adds along them.
            let normals: Vec<[(P2, f64); 2]> = turns
                .iter()
                .map(|by| {
                    facet.turns.map(|t| {
                        let normal = edge.turned(if facet.end { by - t } else { by + t }).0;
                        (normal, lag.ahead(normal))
                    })
                })
                .collect();
            // Between two normals of the group a value is larger by this.
            let wide = facet.turns[1] - facet.turns[0];
            let round_up =
                (1. / metallic::cos(wide / 2.) - 1.) * (self.radii[1] + deep + self.guard);
            let mut behind = [true; KINDS];
            for o in &offsets {
                behind[o.kind] &= normals.iter().flatten().all(|(normal, ahead)| {
                    let most = o
                        .points
                        .iter()
                        .map(|p| dot(*normal, *p))
                        .fold(f64::NEG_INFINITY, f64::max);
                    most - o.depth * (self.taper - ahead) + o.pad + round_up <= self.guard
                });
            }
            if behind == [true; KINDS] {
                continue;
            }
            // The other kinds by their points' places: no farther than the
            // face's own support, less a share of what the taper takes off.
            let length = (edge.least + self.slide[0]).max(0.);
            let supports = facet.turns.map(|t| {
                let (sin, cos) = metallic::sincos(t);
                if facet.end {
                    (cos, length * sin)
                } else {
                    (1., 0.)
                }
            });
            let shares = [0., 0.5];
            let mut worst = [[f64::NEG_INFINITY; 2]; KINDS];
            for image in &images {
                let s = &self.samples[image.sample];
                if behind[s.kind()] {
                    continue;
                }
                let worst = &mut worst[s.kind()];
                let mut take = |pair: &[(P2, f64); 2], own: bool| {
                    for ((normal, ahead), (scale, more)) in pair.iter().zip(supports) {
                        let support = scale * s.radius + more;
                        let value = dot(*normal, image.at) - support + s.depth * ahead;
                        let slack = dot(*normal, s.drawn) + s.depth * self.taper - support;
                        for (w, k) in worst.iter_mut().zip(shares) {
                            let pad = if own {
                                image.own
                            } else {
                                (1. - k) * image.place + k * image.offset
                            };
                            *w = w.max(value - k * slack + pad);
                        }
                    }
                };
                match s.carry {
                    Carry::Nose => normals.iter().for_each(|pair| take(pair, false)),
                    // Carried by this side, a point turns with its normals;
                    // any other is taken at both ends of the turn.
                    Carry::Side(k, end) if k == facet.side => {
                        take(&normals[if end == 0 { 0 } else { last }], true);
                    }
                    _ => {
                        take(&normals[0], false);
                        take(&normals[last], false);
                    }
                }
            }
            let beyond = |w: &f64| w + round_up > self.guard;
            if worst.iter().any(|kind| kind.iter().all(beyond)) {
                out.push(index);
            }
        }
        out
    }

    /// The body's vertices with the drawn nose centre at `c`, by class.
    fn clusters(&self, c: P2) -> Vec<Cluster> {
        let mut out: Vec<Cluster> = vec![];
        for s in &self.samples {
            let z = c[1] + self.center(s.radius)[1] + s.at[1];
            let points = self.by_radius(s, c[0]).into_iter().map(|(x, _)| [x, z]);
            match out
                .iter_mut()
                .find(|o| o.radius == s.radius && o.depth == s.depth && o.carry == s.carry)
            {
                Some(o) => o.points.extend(points),
                None => out.push(Cluster {
                    radius: s.radius,
                    depth: s.depth,
                    carry: s.carry,
                    points: points.collect(),
                }),
            }
        }
        for o in &mut out {
            o.points = hull(std::mem::take(&mut o.points));
        }
        out
    }

    /// The deepest `reach` finds the parts of some insert's body beyond the
    /// normals of `facets` of the space its own face has cleared, over `poses`
    /// (the ends of a straight move, or places of their own). `reach`: how far
    /// a convex polygon goes into the stock, no farther than one that holds
    /// it. Not above 0: nothing is reached.
    ///
    /// How far a vertex is beyond a normal is taken at each corner of the
    /// range from that corner's own face, never from another insert's: the
    /// height is then a linear function of the range up to `bend`, and the
    /// part beyond is in the hull of the vertices beyond and of the crossings
    /// between those and the others.
    fn bare(
        &self,
        facets: &[usize],
        poses: &[Pose],
        space: &Space,
        reach: impl Fn(&[P2]) -> f64,
    ) -> f64 {
        let clusters: Vec<(&Pose, Cluster)> = poses
            .iter()
            .flat_map(|pose| {
                self.clusters(pose.center)
                    .into_iter()
                    .map(move |cluster| (pose, cluster))
            })
            .collect();
        let mut facets = facets.to_vec();
        facets.sort_unstable();
        facets.dedup();
        // Neighbouring facets share a normal.
        let mut runs: Vec<(Facet, Vec<f64>, usize)> = vec![];
        for index in facets {
            let facet = self.facets[index];
            match runs.last_mut() {
                Some((first, angles, last))
                    if *last + 1 == index && first.side == facet.side && first.end == facet.end =>
                {
                    angles.push(facet.turns[1]);
                    *last = index;
                }
                _ => runs.push((facet, facet.turns.to_vec(), index)),
            }
        }
        let shifts: Vec<P2> = std::iter::once([0., 0.])
            .chain(space.lag.ways.iter().map(|w| {
                let k = space.lag.feed * space.lag.share * self.thickness;
                let out = if w[0] * space.lag.outward > 0. {
                    w[0]
                } else {
                    0.
                };
                [k * out, k * w[1]]
            }))
            .collect();
        let depth = |region: &[P2]| {
            let region = region.iter().flat_map(|p| grown(*p, self.spread));
            reach(&carried(&hull(region.collect()), &shifts))
        };
        let mut deepest = f64::NEG_INFINITY;
        for (facet, angles, _) in runs {
            let edge = &self.edges[facet.side];
            let length = (edge.least + self.slide[0]).max(0.);
            let turns = ends(edge.turn);
            let normals: Vec<Vec<P2>> = angles
                .iter()
                .map(|t| {
                    turns
                        .iter()
                        .map(|by| edge.turned(if facet.end { by - t } else { by + t }).0)
                        .collect()
                })
                .collect();
            // How far the cleared space goes on along `v`: between two
            // normals, or two turns, no less than the least of theirs.
            let along = |i: usize, v: P2| {
                normals[i.saturating_sub(1)..(i + 2).min(normals.len())]
                    .iter()
                    .flatten()
                    .map(|n| dot(*n, v).max(0.))
                    .fold(f64::INFINITY, f64::min)
            };
            let wide = angles.windows(2).map(|w| w[1] - w[0]).fold(0., f64::max);
            let bend = edge.width() * edge.width() / 8.;
            let round_up = 1. / metallic::cos(wide / 2.) - 1.;
            for (i, turn) in angles.iter().enumerate() {
                let rate = if space.cutting {
                    along(i, space.by)
                } else {
                    0.
                };
                let before = along(i, space.before);
                let more = rate + before + self.radii[1] + self.thickness * self.taper;
                let guard =
                    self.guard - round_up * (self.guard + more) - bend * (self.reach + length);
                let (sin, cos) = metallic::sincos(*turn);
                let (mut points, mut rest) = (vec![], vec![]);
                for (pose, cluster) in &clusters {
                    let support = if facet.end {
                        cluster.radius * cos + length * sin
                    } else {
                        cluster.radius
                    };
                    let origin = plus(pose.origin, self.center(cluster.radius));
                    for (e, normal) in normals[i].iter().enumerate() {
                        // Carried by this side, a vertex goes with its own.
                        if let Carry::Side(k, end) = cluster.carry
                            && k == facet.side
                            && end != e
                        {
                            continue;
                        }
                        let bound = dot(*normal, origin)
                            + support
                            + before
                            + guard
                            + pose.time * (rate - bend * norm(space.by))
                            - cluster.depth * space.lag.ahead(*normal);
                        for p in &cluster.points {
                            let height = dot(*normal, *p) - bound;
                            let shown = sub(*p, pose.shown);
                            if height > 0. {
                                points.push((shown, height));
                            } else {
                                rest.push((shown, height));
                            }
                        }
                    }
                }
                if points.is_empty() {
                    continue;
                }
                // The part beyond holds the vertices beyond, and lies in the
                // whole body. Where the two do not settle how deep it goes,
                // by every crossing between them: near the axis the whole
                // body reaches over the nose into the core and the face the
                // cut leaves, and what is beyond a normal there does not.
                let body = points.iter().chain(&rest).map(|(p, _)| *p);
                let whole = depth(&hull(body.collect()));
                if whole <= deepest.max(0.) {
                    continue;
                }
                let mut region = Span::new(points.iter().map(|(p, _)| *p).collect());
                if depth(&region.corners) >= whole - NOISE {
                    deepest = whole;
                    continue;
                }
                rest.retain(|(q, _)| !region.holds(*q));
                for (p, hp) in &points {
                    for (q, hq) in &rest {
                        region.add(plus(*p, mix(sub(*q, *p), hp / (hp - hq), *p, 0.)));
                    }
                }
                deepest = deepest.max(depth(&region.polygon()));
            }
        }
        deepest
    }

    /// The half-planes beyond the space the certain face keeps clear.
    fn shield_planes(&self, by: Option<P2>) -> Vec<Plane2> {
        let mut normals: Vec<P2> = vec![[0., 1.], [0., -1.], [1., 0.], [-1., 0.]];
        let n = self.shield.len();
        for i in 0..n {
            let d = sub(self.shield[(i + 1) % n], self.shield[i]);
            let l = norm(d);
            if l > 1e-12 {
                normals.push([d[1] / l, -d[0] / l]);
            }
        }
        if let Some(d) = by {
            let l = norm(d);
            if l > 0. {
                normals.push([d[1] / l, -d[0] / l]);
                normals.push([-d[1] / l, d[0] / l]);
            }
        }
        normals
            .into_iter()
            .map(|normal| Plane2 {
                normal,
                rate: by.map_or(0., |d| dot(normal, d).max(0.)),
                bound: self
                    .shield
                    .iter()
                    .map(|p| dot(normal, *p))
                    .fold(f64::NEG_INFINITY, f64::max)
                    + self.guard,
            })
            .collect()
    }

    /// The pieces a move of the drawn nose centre is checked in.
    fn pieces(&self, from: P2, to: P2, arc: Option<(P2, f64)>) -> Result<Vec<Piece>, String> {
        let Some((center, sweep)) = arc else {
            return Ok(vec![Piece {
                points: vec![from, to],
                chords: vec![(from, to, 0.)],
                straight: true,
            }]);
        };
        let r = norm(sub(from, center));
        if !(r.is_finite() && r >= 1e-6 && (1e-12..=TAU).contains(&sweep.abs())) {
            return Err(
                "a lathe arc needs a radius of at least 1e-6 mm and a sweep of at most one turn"
                    .into(),
            );
        }
        let a0 = metallic::atan2(from[1] - center[1], from[0] - center[0]);
        let on = |a: f64, radius: f64| plus(center, mix(direction(a), radius, [0., 0.], 0.));
        // An end off the circle (rounded words): the control's path is
        // somewhere between the two radii.
        let slack = norm(sub(on(a0 + sweep, r), to));
        if slack > self.guard || slack.is_nan() {
            return Err(format!(
                "the arc's end is {slack:.6} mm off its circle and sweep, over the tolerance {}",
                self.guard
            ));
        }
        let last = norm(sub(to, center));
        let n = ((sweep.abs() * (r / (2. * self.guard)).sqrt()).ceil() as usize)
            .max((sweep.abs() / FRAC_PI_2).ceil() as usize)
            .clamp(1, 4096);
        let step = sweep / n as f64;
        let cos = metallic::cos(step.abs() / 2.);
        let sag = r * (1. - cos);
        Ok((0..n)
            .map(|k| {
                let (a, b) = (a0 + step * k as f64, a0 + step * (k + 1) as f64);
                let p = if k == 0 { from } else { on(a, r) };
                let q = on(b, r);
                let middle = (a + b) / 2.;
                let mut points = vec![p, on(middle, r / cos), q];
                let mut chords = vec![(p, q, sag + slack)];
                if last != r {
                    points.extend([on(a, last), on(middle, last / cos), on(b, last)]);
                }
                if k + 1 == n && q != to {
                    points.push(to);
                    chords.push((q, to, slack));
                }
                Piece {
                    points,
                    chords,
                    straight: false,
                }
            })
            .collect())
    }

    /// What every insert certainly sweeps. For some radii across the range
    /// (the first index), the least insert's sweep along each chord (the
    /// second). An insert whose radius lies between two neighbouring ones
    /// sweeps, along every chord, all that both of them sweep ("Material
    /// certainly removed").
    fn certain_floors(&self, pieces: &[Piece]) -> Vec<Chords> {
        let [r0, r1] = self.radii;
        let straight = pieces.iter().all(|p| p.straight);
        let cells = if straight || r0 == r1 {
            1
        } else {
            // Along an arc the bound is loose by about (cell width)²/radius.
            let width = (self.guard * r0.max(1e-3) / 4.).sqrt();
            (((r1 - r0) / width).ceil() as usize).clamp(1, 16)
        };
        let mut nodes: Vec<f64> = (0..cells)
            .map(|i| r0 + (r1 - r0) * i as f64 / cells as f64)
            .collect();
        if r1 > r0 {
            nodes.push(r1);
        }
        nodes
            .into_iter()
            .map(|r| {
                // The pieces of an arc share one shape.
                let mut shape: Option<(f64, Option<Swept>)> = None;
                let least = |slack: f64, extra: &[P2]| {
                    self.certain_face(r, slack, extra)
                        .map(|face| Swept::of(&face))
                };
                pieces
                    .iter()
                    .flat_map(|p| p.chords.iter().map(move |c| (p.straight, c)))
                    .map(|(straight, (p, q, slack))| {
                        let d = sub(*q, *p);
                        let l = norm(d);
                        let face = if straight && l > 0. {
                            // The flank's own direction: a taper's surface
                            // is then exact.
                            let m = [d[1] / l, -d[0] / l];
                            least(*slack, &[m, [-m[0], -m[1]]])
                        } else {
                            match &shape {
                                Some((known, face)) if known == slack => face.clone(),
                                _ => {
                                    let face = least(*slack, &[]);
                                    shape = Some((*slack, face.clone()));
                                    face
                                }
                            }
                        };
                        face.map(|face| face.along(*p, *q))
                    })
                    .collect()
            })
            .collect()
    }

    /// The polygons every insert sweeps, closed toward the open side (for the
    /// part, which has none there), one list per cell of the radius range (all
    /// of a cell's are swept, by any insert of that cell). Along an arc some of
    /// them, by fewer points: a part of what is swept.
    fn certain_shapes(floors: &[Chords], straight: bool) -> Vec<Vec<Vec<P2>>> {
        let pairs: Vec<_> = if floors.len() == 1 {
            vec![(&floors[0], &floors[0])]
        } else {
            floors.windows(2).map(|w| (&w[0], &w[1])).collect()
        };
        pairs
            .into_iter()
            .map(|(a, b)| {
                let step = if straight { 1 } else { a.len().div_ceil(16) };
                a.iter()
                    .zip(b)
                    .step_by(step.max(1))
                    .filter_map(|(a, b)| Some(higher(&a.as_ref()?.floor, &b.as_ref()?.floor)))
                    .filter(|f| f.len() >= 2)
                    .map(|f| above(&if straight { f } else { thinned(&f, 32) }))
                    .collect()
            })
            .collect()
    }

    /// The surface this move leaves on the drawing's segments it follows.
    fn surfaces(&self, from: P2, to: P2, arc: Option<(P2, f64)>) -> Vec<Deviation> {
        self.drawing
            .iter()
            .enumerate()
            .filter_map(|(segment, drawn)| {
                let (stretch, deviation) = match (*drawn, arc) {
                    (Drawn::Line { a, b, normal }, None) => {
                        self.line_surface(from, to, a, b, normal)?
                    }
                    (Drawn::Arc { .. }, Some((center, sweep))) => {
                        self.arc_surface(from, to, center, sweep, drawn)?
                    }
                    _ => return None,
                };
                let [first, second] = stretch.map(|p| {
                    let [z, r] = self.to_work(p);
                    [r, z]
                });
                Some(Deviation {
                    profile_segment: segment,
                    from_mm: first,
                    to_mm: second,
                    deviation_mm: deviation,
                })
            })
            .collect()
    }

    fn line_surface(&self, p: P2, q: P2, a: P2, b: P2, normal: P2) -> Option<Surface> {
        let l = norm(sub(q, p));
        if l < 1e-9 {
            return None;
        }
        let d = mix(sub(q, p), 1. / l, p, 0.);
        let mut m = [d[1], -d[0]];
        if dot(m, normal) < 0. {
            m = [-m[0], -m[1]];
        }
        let straight = dot(m, normal);
        // The move follows the segment (within the posted words' rounding).
        if straight < 0.9999 {
            return None;
        }
        let along = |x: P2| dot(sub(x, p), d);
        let shifts = self.radii.map(|r| dot(self.center(r), d));
        let (sa, sb) = (along(a), along(b));
        let lo = sa.min(sb).max(shifts[0].max(shifts[1]));
        let hi = sa.max(sb).min(l + shifts[0].min(shifts[1]));
        if hi - lo < 1e-6 {
            return None;
        }
        let stretch = [lo, hi].map(|s| plus(a, mix(sub(b, a), (s - sa) / (sb - sa), a, 0.)));
        let value = |x: P2, r: f64| (dot(sub(p, x), m) + dot(self.center(r), m) - r) / straight;
        if stretch
            .iter()
            .any(|x| value(*x, self.drawn).abs() > 4. * self.guard)
        {
            return None;
        }
        let mut bounds = [f64::INFINITY, f64::NEG_INFINITY];
        // A side opened past the surface reaches below the nose.
        let reach = self
            .far
            .iter()
            .map(|f| -dot(*f, m))
            .fold(f64::NEG_INFINITY, f64::max);
        for x in stretch {
            for r in self.radii {
                let v = value(x, r);
                bounds = [bounds[0].min(v), bounds[1].max(v)];
            }
            bounds[0] = bounds[0].min((dot(sub(p, x), m) - reach) / straight);
        }
        Some((stretch, Some([bounds[0] - NOISE, bounds[1] + NOISE])))
    }

    fn arc_surface(
        &self,
        from: P2,
        to: P2,
        center: P2,
        sweep: f64,
        drawn: &Drawn,
    ) -> Option<Surface> {
        let Drawn::Arc {
            center: home,
            radius,
            start,
            sweep: drawn_sweep,
            convex,
        } = *drawn
        else {
            return None;
        };
        let path = norm(sub(from, center));
        let surface = |r: f64| path - convex * r;
        let shift = |r: f64| sub(home, plus(center, self.center(r)));
        if norm(shift(self.drawn)) > 4. * self.guard
            || (surface(self.drawn) - radius).abs() > 4. * self.guard
        {
            return None;
        }
        let far = self.radii.map(|r| norm(shift(r)));
        let far = far[0].max(far[1]);
        let least = self.radii.map(surface);
        let (least, most) = (least[0].min(least[1]), least[0].max(least[1]));
        // Angular intervals as [low, high].
        let interval = |start: f64, sweep: f64| {
            let end = start + sweep;
            [start.min(end), start.max(end)]
        };
        let meet = |a: P2, b: P2| {
            let turns = ((a[0] + a[1] - b[0] - b[1]) / 2. / TAU).round() * TAU;
            [a[0].max(b[0] + turns), a[1].min(b[1] + turns)]
        };
        let path_start = metallic::atan2(from[1] - center[1], from[0] - center[0]);
        let mut over = meet(interval(start, drawn_sweep), interval(path_start, sweep));
        let point = |w: f64| plus(home, mix(direction(w), radius, home, 0.));
        if over[1] - over[0] < 1e-6 {
            return None;
        }
        if least <= 1.01 * far + 1e-6 {
            return Some((over.map(point), None));
        }
        // The contact stands up to this angle from the drawing's point.
        let margin = metallic::asin((far / least).min(1.));
        let reached = interval(path_start, sweep);
        over = meet(over, [reached[0] + margin, reached[1] - margin]);
        if !self.round {
            // Where the nose, and not a side, is what touches on every
            // insert: the nose arc of the most open one.
            let (normal, along) = self.edges[0].turned(self.edges[0].turn[1]);
            let turn = if cross(normal, [-along[0], -along[1]]) > 0. {
                self.nose_arc[0]
            } else {
                -self.nose_arc[0]
            };
            let first = metallic::atan2(normal[1], normal[0]) + if convex > 0. { PI } else { 0. };
            over = meet(over, interval(first, turn));
        }
        if over[1] - over[0] < 1e-6 {
            return None;
        }
        // The extremes along the arc for one radius: at the stretch's ends
        // or where the normal points along the shift.
        let at_radius = |r: f64| {
            let v = shift(r);
            let size = norm(v);
            let toward = metallic::atan2(v[1], v[0]);
            let mut along = [f64::INFINITY, f64::NEG_INFINITY];
            let mut take = |x: f64| along = [along[0].min(x), along[1].max(x)];
            for w in over {
                take(convex * dot(v, direction(w)));
            }
            for (w, value) in [(toward, size), (toward + PI, -size)] {
                let k = ((over[0] - w) / TAU).ceil();
                if w + k * TAU <= over[1] {
                    take(convex * value);
                }
            }
            let rest = surface(r).powi(2) - size * size;
            along.map(|q| -q + convex * (rest + q * q).sqrt() - convex * radius)
        };
        let [r0, r1] = self.radii;
        let cells = if r0 == r1 { 1 } else { 16 };
        let width = (r1 - r0) / cells as f64;
        let mut bounds = [f64::INFINITY, f64::NEG_INFINITY];
        for i in 0..=cells {
            let r = if i == cells {
                r1
            } else {
                r0 + width * i as f64
            };
            // `along` rises where the deviation falls.
            let [high, low] = at_radius(r);
            bounds = [bounds[0].min(low), bounds[1].max(high)];
        }
        // Between two radii the root bends away from its chord: up round a
        // convex arc, and so the deviation down in a fillet.
        let moves = if self.touch { 2f64.sqrt() } else { 0. };
        let bend = (moves * most + far).powi(2) / (least * least - far * far).powf(1.5);
        let bulge = width * width / 8. * bend;
        let slack = (norm(sub(to, center)) - path).abs() + NOISE;
        bounds[0] -= slack + if convex < 0. { bulge } else { 0. };
        bounds[1] += slack + if convex > 0. { bulge } else { 0. };
        Some((over.map(point), Some(bounds)))
    }
}

/// The drawing's segments a tool works to, in its frame.
fn drawing(job: &TurningJob, inner: bool, hand: f64, side: f64) -> Result<Vec<Drawn>, String> {
    let profile = if inner {
        match &job.bore {
            Some(bore) => bore,
            None => return Ok(vec![]),
        }
    } else {
        &job.part
    };
    let map = |p: P2| [side * p[1], hand * p[0]];
    Ok(profile
        .segments()?
        .into_iter()
        .map(|s| match s {
            Seg::Line { a, b } => {
                // The part is on the left of an outside profile's travel, on
                // the right of a bore's.
                let t = s.tangent(false);
                let air = if inner { [-t[1], t[0]] } else { [t[1], -t[0]] };
                Drawn::Line {
                    a: map(a),
                    b: map(b),
                    normal: map(air),
                }
            }
            Seg::Arc { a, c, sweep, .. } => {
                let (from, center) = (map(a), map(c));
                Drawn::Arc {
                    center,
                    radius: norm(sub(from, center)),
                    start: metallic::atan2(from[1] - center[1], from[0] - center[0]),
                    // Swapping the axes turns every angle the other way.
                    sweep: -hand * side * sweep,
                    convex: if (sweep > 0.) != inner { 1. } else { -1. },
                }
            }
        })
        .collect())
}

/// The least allowance t with `reach(shape, t) <= 0` for every shape, within
/// [low, high].
fn allowance(shapes: &[Vec<P2>], reach: impl Fn(&[P2], f64) -> f64, first: f64) -> [f64; 2] {
    let mut found = [0., NOISE];
    for shape in shapes {
        if reach(shape, found[1]) <= 0. {
            continue;
        }
        let (mut low, mut high) = (found[1], first.max(2. * found[1]));
        while reach(shape, high) > 0. && high < 1e5 {
            low = high;
            high *= 2.;
        }
        for _ in 0..40 {
            let middle = (low + high) / 2.;
            if reach(shape, middle) > 0. {
                low = middle;
            } else {
                high = middle;
            }
        }
        found = [low, high];
    }
    found
}

/// The deepest reaches found over a move (mm into something; negative:
/// clear by that).
struct Reaches {
    holder: f64,
    rub: f64,
    holder_rub: f64,
    beyond: f64,
    contact: f64,
    /// The tool's lowest z.
    lowest: f64,
}

/// The cut a tool with a range has just made.
#[derive(Clone, Copy)]
struct Cut {
    tool: usize,
    /// Its start when it was straight, and its end (the drawn nose centre in
    /// the tool's frame).
    from: Option<P2>,
    to: P2,
}

/// Replays a program's moves for every insert of the declared ranges.
pub struct RangeReplay {
    job: TurningJob,
    /// The ordinary replay, for the moves of tools without a range (or with
    /// one of no width), and whether it made the move before: then it knows
    /// what that one cut, which a way back out of a hole or a thread goes by.
    replay: TurnReplay,
    replayed: bool,
    /// By the setup's tools.
    families: Vec<Option<Family>>,
    stock: TurnStock,
    part: Envelope,
    bore: Option<Envelope>,
    /// The tool of the last move and the controlled point ([radius, z]).
    last: Option<(String, [f64; 2])>,
    /// The move before, when a tool with a range cut with it.
    last_cut: Option<Cut>,
}

impl RangeReplay {
    /// `ranges`: by tool id. A tool without one is the insert it declares.
    pub fn new(job: TurningJob, ranges: &BTreeMap<String, InsertRange>) -> Result<Self, String> {
        for id in ranges.keys() {
            if !job.tools.iter().any(|t| t.tool.id == *id) {
                return Err(format!(
                    "an insert range is given for tool {id:?}, which the setup does not have"
                ));
            }
        }
        let replay = TurnReplay::new(job.clone())?;
        let families = job
            .tools
            .iter()
            .map(|t| {
                ranges
                    .get(&t.tool.id)
                    .map(|range| Family::new(&t.tool, range, &job))
                    .transpose()
            })
            .collect::<Result<Vec<_>, _>>()?;
        // The part with its arcs a small part of the tolerance larger.
        let sag = job.tolerance_mm / 16.;
        let bore = match &job.bore {
            Some(b) => {
                let envelope = b.envelope(sag)?;
                // A bore ending on the part's back face goes through it.
                Some(
                    if b.z_range()[0] <= job.part.z_range()[0] + job.tolerance_mm {
                        envelope.through()
                    } else {
                        envelope
                    },
                )
            }
            None => None,
        };
        Ok(Self {
            replay,
            replayed: true,
            families,
            stock: TurnStock::new(job.stock.clone())?,
            part: job.part.envelope(sag)?,
            bore,
            last: None,
            last_cut: None,
            job,
        })
    }

    /// The stock after the moves so far: its bounds hold for every insert.
    pub fn stock(&self) -> &TurnStock {
        &self.stock
    }

    /// How far a polygon (in the tool's frame) reaches into the part, shrunk
    /// by `allowed`.
    fn part_reach(&self, family: &Family, polygon: &[P2], allowed: f64) -> f64 {
        let work = family.work(polygon);
        if !family.inner {
            return self.part.penetration(&work, allowed);
        }
        self.bore
            .as_ref()
            .map_or(f64::NEG_INFINITY, |bore| both_sides(bore, &work, allowed))
    }

    /// The same for a polygon every insert sweeps, open side included.
    fn certain_part_reach(&self, family: &Family, polygon: &[P2], allowed: f64) -> f64 {
        let work = family.work(polygon);
        if !family.inner {
            return self.part.penetration(&work, allowed);
        }
        self.bore
            .as_ref()
            .map_or(f64::NEG_INFINITY, |bore| bore.excess(&work, allowed))
    }

    fn stock_reach(family: &Family, stock: &Envelope, polygon: &[P2]) -> f64 {
        if polygon.is_empty() {
            return f64::NEG_INFINITY;
        }
        let work = family.work(polygon);
        if family.inner {
            both_sides(stock, &work, family.guard)
        } else {
            stock.penetration(&work, family.guard)
        }
    }

    /// The most material the stock can have, on the tool's side, with what is
    /// recorded inside a bin.
    fn envelope(family: &Family, stock: &TurnStock) -> Envelope {
        let steps = if family.inner {
            stock.inner_open()
        } else {
            stock.outer_top()
        };
        let mut points: Vec<P2> = vec![];
        for [a, b, r] in steps {
            match points.len() {
                n if n >= 2 && points[n - 1][1] == r => points[n - 1][0] = b,
                _ => points.extend([[a, r], [b, r]]),
            }
        }
        Envelope::new(points)
    }

    /// Take off what every insert of the range certainly removes: in a cell
    /// of the radius range all that every chord's sweep has goes, and which
    /// cell the insert is of is not known. A bin is lowered only where the
    /// sweeps, together, go through from its old surface: over the nose an
    /// edge that leans back leaves the bar standing where a pass stops.
    fn remove_certain(
        family: &Family,
        stock: &mut TurnStock,
        floors: &[Chords],
    ) -> Result<(), String> {
        let reach = floors
            .iter()
            .flatten()
            .flatten()
            .filter_map(|s| Some([s.floor.first()?[1], s.floor.last()?[1]]))
            .fold([f64::INFINITY, f64::NEG_INFINITY], |e, f| {
                [e[0].min(f[0]), e[1].max(f[1])]
            });
        let mut changes = vec![];
        for (index, cell) in stock.cells().iter().enumerate() {
            let [a, b] = stock.bin(index).map(|u| family.hand * u);
            if a.min(b) < reach[0] - 1e-9 || a.max(b) > reach[1] + 1e-9 {
                continue;
            }
            let surface = if family.inner {
                -cell.inner.lower_mm
            } else {
                cell.outer.upper_mm
            };
            // Each radius and chord: what it covers all along the bin.
            let covered: Vec<Vec<Option<P2>>> = floors
                .iter()
                .map(|chords| chords.iter().map(|s| s.as_ref()?.covers(a, b)).collect())
                .collect();
            let down = |low: &[Option<P2>], high: &[Option<P2>]| {
                let spans: Vec<P2> = low
                    .iter()
                    .zip(high)
                    .filter_map(|(x, y)| {
                        let (x, y) = ((*x)?, (*y)?);
                        Some([x[0].max(y[0]), x[1].min(y[1])])
                    })
                    .collect();
                // From the surface down through every sweep that reaches it.
                let mut left = surface;
                loop {
                    let next = spans
                        .iter()
                        .filter(|s| s[1] >= left - NOISE)
                        .map(|s| s[0])
                        .fold(left, f64::min);
                    if next >= left {
                        return left;
                    }
                    left = next;
                }
            };
            let most = if covered.len() == 1 {
                down(&covered[0], &covered[0])
            } else {
                covered
                    .windows(2)
                    .map(|w| down(&w[0], &w[1]))
                    .fold(f64::NEG_INFINITY, f64::max)
            };
            if most >= surface {
                continue;
            }
            let mut after = *cell;
            if family.inner {
                let open = (-most - NOISE).min(cell.outer.upper_mm);
                after.inner.lower_mm = after.inner.lower_mm.max(open);
                after.inner.upper_mm = after.inner.upper_mm.max(after.inner.lower_mm);
            } else {
                let top = (most + NOISE).max(cell.inner.lower_mm);
                after.outer.upper_mm = after.outer.upper_mm.min(top);
                after.outer.lower_mm = after.outer.lower_mm.min(after.outer.upper_mm);
            }
            if after != *cell {
                changes.push(TurnChange {
                    index,
                    before: *cell,
                    after,
                });
            }
        }
        stock.apply(&changes)
    }

    /// What every insert certainly clears in the bins a straight outside cut
    /// goes through only in part (as `TurnStock::line_rings` for one insert):
    /// from the certain floor to the bin's surface.
    fn rings(
        family: &Family,
        stock: &TurnStock,
        floors: &[Chords],
        piece: &Piece,
    ) -> Vec<[f64; 4]> {
        if family.inner || !piece.straight {
            return vec![];
        }
        let mut sweeps: Vec<&Swept> = vec![];
        for chords in floors {
            let [Some(swept)] = &chords[..] else {
                return vec![];
            };
            sweeps.push(swept);
        }
        let mut rings = vec![];
        for (i, cell) in stock.cells().iter().enumerate() {
            let [za, zb] = stock.bin(i);
            let surface = cell.outer.upper_mm;
            if surface <= cell.outer.lower_mm {
                continue;
            }
            // Where all of them reach the surface.
            let mut span = [f64::NEG_INFINITY, f64::INFINITY];
            for swept in &sweeps {
                match swept.reaching(surface) {
                    Some(s) => span = [span[0].max(s[0] + NOISE), span[1].min(s[1] - NOISE)],
                    None => span = [0., 0.],
                }
            }
            let work = span.map(|z| family.hand * z);
            let lo = za.max(work[0].min(work[1]));
            let hi = zb.min(work[0].max(work[1]));
            if span[0] >= span[1] || hi <= lo || (lo == za && hi == zb) {
                continue;
            }
            let low = [lo, hi]
                .iter()
                .flat_map(|u| {
                    sweeps.iter().map(move |s| {
                        floor_at(&s.floor, family.hand * u).unwrap_or(f64::INFINITY) + NOISE
                    })
                })
                .fold(cell.outer.lower_mm, f64::max);
            if low < surface {
                rings.push([lo, hi, low, surface]);
            }
        }
        rings
    }

    /// The body below the face against the stock a piece finds. `failing`:
    /// the facets it is not certainly behind.
    fn rub(family: &Family, piece: &Piece, found: &Envelope, failing: &[usize], lag: &Lag) -> f64 {
        if failing.is_empty() {
            return f64::NEG_INFINITY;
        }
        if let (true, [a, b]) = (piece.straight, &piece.points[..]) {
            let poses = [(*a, 0.), (*b, 1.)].map(|(center, time)| Pose {
                center,
                origin: *a,
                time,
                shown: [0., 0.],
            });
            let space = Space {
                by: sub(*b, *a),
                cutting: true,
                before: [0., 0.],
                lag,
            };
            return family.bare(failing, &poses, &space, |region| {
                Self::stock_reach(family, found, region)
            });
        }
        // Along an arc piece: beyond the face where it is, carried along.
        let poses: Vec<Pose> = piece
            .points
            .iter()
            .map(|c| Pose {
                center: *c,
                origin: *c,
                time: 0.,
                shown: *c,
            })
            .collect();
        let space = Space {
            by: [0., 0.],
            cutting: false,
            before: [0., 0.],
            lag,
        };
        family.bare(failing, &poses, &space, |region| {
            Self::stock_reach(family, found, &carried(region, &piece.points))
        })
    }

    /// A rapid from where the same insert's cut ended: only what leaves the
    /// space its face stood in there, and `before` it back to where that cut
    /// began (the bins hold the stock beside it less sharply), against the
    /// stock.
    fn leaving(family: &Family, piece: &Piece, found: &Envelope, before: P2) -> f64 {
        let [a, b] = piece.points[..] else {
            return f64::INFINITY;
        };
        let lag = Lag::none();
        let by = sub(b, a);
        let mut facets = family.exposed_facets([a[0].min(b[0]), a[0].max(b[0])], &lag);
        // Past every normal the move has a component along, too.
        facets.extend((0..family.facets.len()).filter(|&i| {
            let facet = &family.facets[i];
            let edge = &family.edges[facet.side];
            ends(edge.turn).into_iter().any(|turn| {
                facet.turns.iter().any(|t| {
                    let total = if facet.end { turn - t } else { turn + t };
                    dot(edge.turned(total).0, by) > 0.
                })
            })
        }));
        let poses = [(a, 0.), (b, 1.)].map(|(center, time)| Pose {
            center,
            origin: a,
            time,
            shown: [0., 0.],
        });
        let space = Space {
            by,
            cutting: false,
            before,
            lag: &lag,
        };
        family.bare(&facets, &poses, &space, |region| {
            Self::stock_reach(family, found, region)
        })
    }

    /// How far the parts of a shape beyond any of `planes` reach into the
    /// stock a piece finds; `poses`: the shape at each of the piece's points.
    fn exposed(
        family: &Family,
        piece: &Piece,
        found: &Envelope,
        poses: &[Vec<P2>],
        planes: impl Fn(Option<P2>) -> Vec<Plane2>,
    ) -> f64 {
        let mut worst = f64::NEG_INFINITY;
        if let (true, [a, b], [from, to]) = (piece.straight, &piece.points[..], poses) {
            for mut plane in planes(Some(sub(*b, *a))) {
                plane.bound += dot(plane.normal, *a);
                let region = beyond(from, to, &plane);
                worst = worst.max(Self::stock_reach(family, found, &region));
            }
            return worst;
        }
        // Along an arc: the shape as the nose centre sees it, less where the
        // face is at that moment, carried along the piece.
        let local = hull(
            piece
                .points
                .iter()
                .zip(poses)
                .flat_map(|(c, pose)| pose.iter().map(|p| sub(*p, *c)))
                .collect(),
        );
        for plane in planes(None) {
            let region = beyond(&local, &[], &plane);
            if !region.is_empty() {
                let swept = carried(&region, &piece.points);
                worst = worst.max(Self::stock_reach(family, found, &swept));
            }
        }
        worst
    }

    /// The insert's sides beyond its cutting edges, where they lead, against
    /// the stock a piece finds.
    fn beyond_edges(family: &Family, piece: &Piece, found: &Envelope) -> f64 {
        let mut worst = f64::NEG_INFINITY;
        for (zone, normals) in &family.back {
            let leads = piece.points.windows(2).any(|w| {
                let d = sub(w[1], w[0]);
                normals
                    .iter()
                    .any(|n| dot(*n, d) + family.swing * norm(*n) * norm(d) > 0.)
            });
            if leads {
                let swept = carried(zone, &piece.points);
                worst = worst.max(Self::stock_reach(family, found, &swept));
            }
        }
        worst
    }

    /// The holder's images at each of a piece's points.
    fn holder_poses(family: &Family, holder: &[P3], piece: &Piece) -> Vec<Vec<P2>> {
        piece
            .points
            .iter()
            .map(|c| {
                hull(
                    holder
                        .iter()
                        .flat_map(|p| {
                            // By radius, and on the centre plane (`by_radius`).
                            let (x, z) = (c[0] + p[0], c[1] + p[1]);
                            let radius = metallic::hypot(x, p[2]);
                            if family.inner {
                                [[-radius, z], [x.min(0.), z]]
                            } else {
                                [[radius, z], [x, z]]
                            }
                        })
                        .collect(),
                )
            })
            .collect()
    }

    /// Everything the insert covers over a piece.
    fn swept(family: &Family, piece: &Piece) -> Vec<P2> {
        if !family.inner {
            return carried(&family.whole, &piece.points);
        }
        let mut points: Vec<P2> = piece
            .points
            .iter()
            .flat_map(|c| family.body_at(*c))
            .collect();
        points.extend(carried(&family.face, &piece.points));
        hull(points)
    }

    /// The insert's checks over one piece but the part's, against the stock it
    /// `found`; what may be removed is taken off `cut` (None: a rapid, then
    /// `leaving` how far back the same insert's cut began, when it ended where
    /// the rapid starts).
    fn piece(
        family: &Family,
        piece: &Piece,
        found: &Envelope,
        cut: Option<(&mut TurnStock, &[usize], &Lag)>,
        leaving: Option<P2>,
        reaches: &mut Reaches,
    ) -> Result<(), String> {
        let side = if family.inner {
            TurnSide::Inner
        } else {
            TurnSide::Outer
        };
        let swept = Self::swept(family, piece);
        if let Some((stock, failing, lag)) = cut {
            reaches.rub = reaches
                .rub
                .max(Self::rub(family, piece, found, failing, lag));
            reaches.beyond = reaches.beyond.max(Self::beyond_edges(family, piece, found));
            for (p, q, slack) in &piece.chords {
                let mut points = carried(&family.face, &[*p, *q]);
                points = hull(
                    points
                        .iter()
                        .flat_map(|x| grown(*x, slack + NOISE))
                        .collect(),
                );
                let changes = stock.preview_polygon(&family.work(&points), side, f64::INFINITY);
                stock.apply(&changes)?;
            }
        } else {
            let mut contact = Self::stock_reach(family, found, &swept);
            if let Some(before) = leaving
                && contact > 0.
            {
                contact = contact.min(Self::leaving(family, piece, found, before));
            }
            reaches.contact = reaches.contact.max(contact);
        }
        for p in family.work(&swept) {
            reaches.lowest = reaches.lowest.min(p[0]);
        }
        Ok(())
    }

    /// The holder against the part and against the stock `after` a piece,
    /// and (cutting) against the stock it `found`, but where every insert's
    /// face has passed.
    fn holder(
        &self,
        family: &Family,
        piece: &Piece,
        found: Option<(&Envelope, &Lag)>,
        after: &Envelope,
        reaches: &mut Reaches,
    ) {
        for part in &family.holder {
            let poses = Self::holder_poses(family, part, piece);
            let swept = hull(poses.iter().flatten().copied().collect());
            reaches.holder = reaches
                .holder
                .max(self.part_reach(family, &swept, family.guard))
                .max(Self::stock_reach(family, after, &swept));
            for p in family.work(&swept) {
                reaches.lowest = reaches.lowest.min(p[0]);
            }
            if let Some((found, lag)) = found {
                // What is beside a holder over the face was cut up to a turn
                // before: it is held a whole feed behind the edge.
                let shifts: Vec<P2> = std::iter::once([0., 0.])
                    .chain(lag.ways.iter().map(|w| [lag.feed * w[0], lag.feed * w[1]]))
                    .collect();
                let poses: Vec<Vec<P2>> = poses.iter().map(|p| carried(p, &shifts)).collect();
                let swept = hull(poses.iter().flatten().copied().collect());
                let whole = Self::stock_reach(family, found, &swept);
                let reach = if whole <= 0. || family.shield.len() < 3 {
                    whole
                } else {
                    Self::exposed(family, piece, found, &poses, |by| family.shield_planes(by))
                };
                reaches.holder_rub = reaches.holder_rub.max(reach);
            }
        }
    }

    /// Bound one move of a program (a line or an arc in the XZ plane, in
    /// program coordinates). The stock moves on by the bounds. An error is a
    /// move that cannot be bounded, or one a tool without a range is refused
    /// (`TurnReplay::motion`); findings about a range are in the result.
    pub fn motion(&mut self, motion: &Motion) -> Result<MoveBounds, String> {
        let index = self
            .job
            .tools
            .iter()
            .position(|t| t.tool.id == motion.tool)
            .ok_or_else(|| {
                format!(
                    "{}: tool {:?} is not in the setup",
                    motion.operation, motion.tool
                )
            })?;
        let family = self.families[index].as_ref();
        let mut bounds = MoveBounds {
            motion_id: motion.id,
            operation: motion.operation.clone(),
            tool: motion.tool.clone(),
            kind: motion.kind,
            stock: TurnDelta {
                motion_id: motion.id,
                changes: vec![],
                rings: vec![],
                nose_rings: vec![],
            },
            part_clearance_mm: None,
            gouge_mm: None,
            holder_clearance_mm: None,
            rub_mm: None,
            holder_rub_mm: None,
            beyond_edges_mm: None,
            rapid_contact_mm: None,
            chuck_clearance_mm: None,
            surfaces: vec![],
            findings: vec![],
        };
        let mut cut = None;
        if let Some(family) = family {
            cut = self.bound(index, family, motion, &mut bounds)?;
        }
        let ordinary = family.is_none_or(|f| f.exact);
        if ordinary {
            // One insert: the ordinary replay's own change and refusals.
            if !self.replayed {
                self.replay.resume(self.stock.clone(), self.last.clone());
            }
            bounds.stock = self.replay.motion(motion).map_err(|error| {
                if self.families.iter().flatten().any(|f| !f.exact) {
                    format!(
                        "{error} (checked on the stock the other tools' insert ranges can leave)"
                    )
                } else {
                    error
                }
            })?;
        }
        self.stock.apply_with_nose(
            &bounds.stock.changes,
            &bounds.stock.rings,
            &bounds.stock.nose_rings,
        )?;
        self.last_cut = cut;
        self.replayed = ordinary;
        let (Curve::Line { end, .. } | Curve::Arc { end, .. } | Curve::Helix { end, .. }) =
            motion.curve;
        self.last = Some((motion.tool.clone(), [end[0], end[2]]));
        Ok(bounds)
    }

    /// How far ahead the feed of the operation `op` moves what the body must
    /// be clear of, on a cut between two places of the drawn nose centre
    /// (along `arc`: its centre and sweep) whose x and z stay within `extent`.
    /// A move of no operation of the setup: the greatest feed any of them has.
    fn lag(
        &self,
        family: &Family,
        op: &str,
        [from, to]: [P2; 2],
        arc: Option<(P2, f64)>,
        [centers, along]: [P2; 2],
    ) -> Lag {
        let feed = feed_a_turn(&self.job.operations, op);
        let by = sub(to, from);
        let length = norm(by);
        let ways = match arc {
            None if length > 0. => vec![mix(by, 1. / length, by, 0.)],
            None => vec![],
            // The directions along an arc lie within the hull of its first,
            // its last and the corners of the tangents between.
            Some((center, sweep)) => {
                let start = metallic::atan2(from[1] - center[1], from[0] - center[0])
                    + sweep.signum() * FRAC_PI_2;
                let n = (sweep.abs() / (PI / 4.)).ceil().max(1.) as usize;
                let step = sweep / n as f64;
                let corner = 1. / metallic::cos(step / 2.);
                let middles = (0..n).map(|k| {
                    let d = direction(start + (k as f64 + 0.5) * step);
                    mix(d, corner, d, 0.)
                });
                [direction(start), direction(start + sweep)]
                    .into_iter()
                    .chain(middles)
                    .collect()
            }
        };
        if !(feed.is_finite() && feed > 0.) || ways.is_empty() {
            return Lag::none();
        }
        // The least distance from the axis, along the face's plane, of
        // anything beside the body: less what the plane's tilt takes off it.
        let near = if family.inner {
            let hole = self
                .stock
                .cells()
                .iter()
                .enumerate()
                .filter(|(i, cell)| {
                    let [a, b] = self.stock.bin(*i).map(|u| family.hand * u);
                    cell.outer.upper_mm > cell.inner.lower_mm
                        && a.max(b) >= along[0] - family.reach
                        && a.min(b) <= along[1] + family.reach
                })
                .map(|(_, cell)| cell.inner.lower_mm)
                .fold(f64::INFINITY, f64::min);
            if hole.is_finite() {
                (hole * hole - family.thickness * family.thickness)
                    .max(0.)
                    .sqrt()
            } else {
                0.
            }
        } else {
            centers[0] + family.lowest
        };
        let near = near - family.sway * (family.thickness + feed);
        Lag {
            ways,
            feed,
            // Within a nose radius of the axis, or a feed, as if there.
            share: 1. / (TAU * near.max(family.radii[1]).max(feed)),
            outward: family.side,
        }
    }

    /// Fill in one move's bounds; returns the cut it was.
    fn bound(
        &self,
        index: usize,
        family: &Family,
        motion: &Motion,
        out: &mut MoveBounds,
    ) -> Result<Option<Cut>, String> {
        let op = &motion.operation;
        let (start, end, arc) = match motion.curve {
            Curve::Line { start, end } => (start, end, None),
            Curve::Arc {
                start,
                end,
                center,
                plane: Plane::Xz,
                sweep_rad,
            } => (start, end, Some((center, sweep_rad))),
            _ => {
                return Err(format!(
                    "{op}: lathe moves are lines and arcs in the XZ plane"
                ));
            }
        };
        let cutting = motion.kind != MoveKind::Rapid;
        if motion.kind == MoveKind::Thread || (arc.is_some() && !cutting) {
            return Err(format!(
                "{op}: an insert range bounds rapids, and cutting lines and arcs; it has no meaning for a thread, and an arc cannot be a rapid"
            ));
        }
        let values = start.iter().chain(&end).chain(
            arc.iter()
                .flat_map(|(c, s)| c.iter().chain(std::iter::once(s))),
        );
        if !values.into_iter().all(|v| v.is_finite())
            || start[1] != 0.
            || end[1] != 0.
            || arc.is_some_and(|(c, _)| c[1] != 0.)
        {
            return Err(format!(
                "{op}: lathe moves lie in the XZ plane (y 0) and are finite"
            ));
        }
        if family.inner && self.bore.is_none() {
            return Err(format!("{op}: boring needs the part's bore"));
        }
        // The program's point to the drawn nose centre, in the tool's frame.
        let place = |p: P3| family.in_tool([p[2] - family.tip[0], p[0] - family.tip[1]]);
        let (from, to) = (place(start), place(end));
        let arc = arc.map(|(c, sweep)| (place(c), -family.hand * family.side * sweep));
        let pieces = family
            .pieces(from, to, arc)
            .map_err(|e| format!("{op}: {e}"))?;

        let mut reaches = Reaches {
            holder: f64::NEG_INFINITY,
            rub: f64::NEG_INFINITY,
            holder_rub: f64::NEG_INFINITY,
            beyond: f64::NEG_INFINITY,
            contact: f64::NEG_INFINITY,
            lowest: f64::INFINITY,
        };
        // Leaving a cut, the insert, the same one, stands in what it has
        // just cleared; straight back along the cut it stays in it.
        let leaving = self
            .last_cut
            .filter(|cut| cut.tool == index && cut.to == from);
        let retraces = leaving.is_some_and(|cut| {
            cut.from.is_some_and(|start| {
                let (d, e) = (sub(from, start), sub(to, from));
                cross(d, e).abs()
                    <= 1e-12 * (1. + d[0].abs() + d[1].abs()) * (1. + e[0].abs() + e[1].abs())
                    && dot(d, e) < 0.
            })
        });
        let points = || pieces.iter().flat_map(|p| &p.points);
        let centers = points().fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
            [e[0].min(p[0]), e[1].max(p[0])]
        });
        let lag = if cutting {
            let along = points().fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
                [e[0].min(p[1]), e[1].max(p[1])]
            });
            self.lag(family, op, [from, to], arc, [centers, along])
        } else {
            Lag::none()
        };
        let failing = if cutting {
            family.exposed_facets(centers, &lag)
        } else {
            vec![]
        };
        let mut after = self.stock.clone();
        let floors = family.certain_floors(&pieces);
        for piece in &pieces {
            let found = Self::envelope(family, &after);
            Self::piece(
                family,
                piece,
                &found,
                cutting.then_some((&mut after, &failing[..], &lag)),
                leaving.map(|cut| cut.from.map_or([0., 0.], |start| sub(start, from))),
                &mut reaches,
            )?;
            if cutting {
                let here = family.certain_floors(std::slice::from_ref(piece));
                Self::remove_certain(family, &mut after, &here)?;
                for ring in Self::rings(family, &after, &here, piece) {
                    after.record_nose_ring(ring);
                }
            }
            let left = Self::envelope(family, &after);
            self.holder(
                family,
                piece,
                cutting.then_some((&found, &lag)),
                &left,
                &mut reaches,
            );
        }
        if cutting && pieces.len() > 1 {
            // Over the whole arc one insert, not another in every piece.
            Self::remove_certain(family, &mut after, &floors)?;
        }
        if retraces {
            reaches.contact = f64::NEG_INFINITY;
        }
        let mut shapes: Vec<Vec<P2>> = pieces.iter().map(|p| Self::swept(family, p)).collect();
        // A tool change that keeps the carriage within a stated bound: the
        // tool anywhere from its T word to where this move, its first, starts.
        if let (Some(bound), Some((previous, old))) =
            (self.job.tool_change.tip_within(), &self.last)
            && *previous != motion.tool
        {
            let region = Piece {
                points: regroup_region(*old, bound, [start[0], start[2]])
                    .map(|c| place([c[0], 0., c[1]]))
                    .to_vec(),
                chords: vec![],
                straight: false,
            };
            let left = Self::envelope(family, &self.stock);
            Self::piece(family, &region, &left, None, None, &mut reaches)?;
            self.holder(family, &region, None, &left, &mut reaches);
            shapes.push(Self::swept(family, &region));
        }

        // Against the part: every insert's sweep at most, and what every
        // insert sweeps at least.
        let guard = family.guard;
        let most = |shape: &[P2], allowed: f64| self.part_reach(family, shape, allowed);
        let least = |shape: &[P2], allowed: f64| self.certain_part_reach(family, shape, allowed);
        let certain = Family::certain_shapes(&floors, arc.is_none());
        let deepest = allowance(&shapes, most, guard);
        let shallowest = if deepest[1] > NOISE {
            certain
                .iter()
                .map(|cell| allowance(cell, least, guard)[0])
                .fold(f64::INFINITY, f64::min)
        } else {
            0.
        };
        // The checked part is up to a sixteenth of the tolerance larger than
        // the drawing on its arcs.
        let shallowest = (shallowest - guard / 16.).clamp(0., deepest[1]);
        out.gouge_mm = Some([shallowest, deepest[1]]);
        let clear = |shapes: &[Vec<P2>], reach: &dyn Fn(&[P2], f64) -> f64| {
            let worst = shapes
                .iter()
                .map(|shape| reach(shape, guard))
                .fold(f64::NEG_INFINITY, f64::max);
            -worst - guard
        };
        let nearest = clear(&shapes, &most);
        if nearest.is_finite() {
            let farthest = certain
                .iter()
                .map(|cell| clear(cell, &least))
                .fold(f64::NEG_INFINITY, f64::max);
            out.part_clearance_mm = Some([nearest, farthest.max(nearest)]);
        }
        let known = |v: f64| v.is_finite().then_some(v);
        let depth = |v: f64| Some(v.max(0.));
        out.holder_clearance_mm = known(-reaches.holder - guard);
        let chuck = reaches.lowest - self.job.chuck_z_mm;
        out.chuck_clearance_mm = known(chuck);
        if cutting {
            out.rub_mm = depth(reaches.rub);
            out.holder_rub_mm = depth(reaches.holder_rub);
            out.beyond_edges_mm = depth(reaches.beyond);
            out.surfaces = family.surfaces(from, to, arc);
            out.stock = TurnDelta {
                motion_id: motion.id,
                changes: self.stock.changes_to(&after),
                rings: vec![],
                nose_rings: after.nose_rings()[self.stock.nose_rings().len()..].to_vec(),
            };
        } else {
            out.rapid_contact_mm = depth(reaches.contact);
        }

        // In the operator's words.
        let mut say = |what: String| out.findings.push(what);
        if shallowest > guard {
            say(format!(
                "every insert of the range cuts at least {shallowest:.4} mm into the part, and one can cut {:.4} mm; plan with a radius and sides nearer the inserts in use",
                deepest[1]
            ));
        } else if deepest[1] > guard {
            say(format!(
                "an insert of the range can cut {:.4} mm into the part; use inserts held to a closer range, or leave stock for a pass with a measured insert",
                deepest[1]
            ));
        }
        if reaches.holder > 0. {
            say(format!(
                "with an insert of the range the holder can reach {:.4} mm into the part or the stock left",
                reaches.holder
            ));
        }
        if chuck < guard {
            say(format!(
                "with an insert of the range the tool comes within {chuck:.4} mm of the chuck face"
            ));
        }
        if cutting && reaches.rub > 0. {
            say(format!(
                "below its cutting face an insert of the range can rub stock its edge has not cut yet, at most {:.4} mm deep; give it more clearance here",
                reaches.rub
            ));
        }
        if cutting && reaches.holder_rub > 0. {
            say(format!(
                "with an insert of the range the holder can meet stock the edge has not cut yet, at most {:.4} mm deep; take less per pass",
                reaches.holder_rub
            ));
        }
        if cutting && reaches.beyond > 0. {
            say(format!(
                "an insert of the range can meet stock beyond its cutting edges, at most {:.4} mm deep; take less per pass",
                reaches.beyond
            ));
        }
        if !cutting && reaches.contact > 0. {
            say(format!(
                "with an insert of the range the rapid can touch the stock, at most {:.4} mm deep; keep it farther off",
                reaches.contact
            ));
        }
        Ok(cutting.then_some(Cut {
            tool: index,
            from: arc.is_none().then_some(from),
            to,
        }))
    }
}

/// How far a polygon reaches outside a bore on either side of the axis.
fn both_sides(bore: &Envelope, polygon: &[P2], allowed: f64) -> f64 {
    let across: Vec<P2> = polygon.iter().map(|p| [p[0], -p[1]]).collect();
    bore.excess(polygon, allowed)
        .max(bore.excess(&across, allowed))
}

/// A whole program's moves with every insert of the ranges.
#[derive(Debug, Serialize)]
pub struct RangeReport {
    /// The declared ranges, as given.
    pub ranges: BTreeMap<String, InsertRange>,
    pub moves: Vec<MoveBounds>,
    /// The stock left against the part (`material_report`), its cells
    /// bounding every insert's.
    pub material: serde_json::Value,
    /// Whether no insert of the ranges does anything a finding names.
    pub admitted: bool,
}

/// Bound `motions`, a setup's whole program in order, for every insert of
/// `ranges` (by tool id; none: the ordinary replay). Returns the report and
/// the stock left.
pub fn bounds(
    job: &TurningJob,
    motions: &[Motion],
    ranges: &BTreeMap<String, InsertRange>,
) -> Result<(RangeReport, TurnStock), String> {
    let mut replay = RangeReplay::new(job.clone(), ranges)?;
    let moves = motions
        .iter()
        .map(|m| replay.motion(m))
        .collect::<Result<Vec<_>, _>>()?;
    let mut material = super::ops::material_report(job, &replay.stock)?;
    // The ordinary report's proof that nothing is cut into the part is about
    // one insert: replaced by the bounds.
    let deepest = moves
        .iter()
        .filter_map(|m| m.gouge_mm)
        .fold(0., |d: f64, g| d.max(g[1]));
    material["gouge"] = serde_json::json!({
        "assessment": if deepest > job.tolerance_mm { "possible_gouge" } else { "within_tolerance" },
        "most_mm": deepest,
        "proof": "every move bounded for every insert of the declared ranges",
    });
    Ok((
        RangeReport {
            ranges: ranges.clone(),
            admitted: moves.iter().all(|m| m.findings.is_empty()),
            moves,
            material,
        },
        replay.stock,
    ))
}
