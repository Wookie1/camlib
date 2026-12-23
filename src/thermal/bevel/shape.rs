//! The part a bevel cut makes: each edge's profile through the sheet, and
//! the part's side faces, which every beam is proven clear of.
//!
//! An edge is a line or an arc of the drawing. The finished face over it is
//! measured by one number at each height: how far it stands from the drawn
//! edge toward the scrap (negative: cut back into the part). For the bevels
//! made here that number is concave in the height (a top bevel, a land, a
//! bottom bevel), so every pass's cut face, carried on through the whole
//! sheet, stays in the scrap: a beam that runs along one of them never
//! enters the part anywhere else on that edge.
//!
//! Over a line the face is a plane and over an arc a cone about the arc's
//! centre, and the part's contour at any height is the drawing with each
//! edge moved by its own amount. Corners are where moved neighbours meet. An
//! edge that shrinks to nothing on the way through the sheet (a short edge
//! between two that lean over it) leaves the contour there, and its
//! neighbours meet instead.
use super::{Bevel, BevelShape, Drawn};
use crate::{motion::Vec3, pocket::Stroke};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

pub(super) type P2 = [f64; 2];

/// Edges that meet at a smaller angle than this (rad) run on into each
/// other. Over a sheet's thickness it moves nothing by a micrometre.
pub(super) const SMOOTH_RAD: f64 = 1e-4;
/// Numeric safety: an edge or a radius below this has shrunk to nothing.
const GONE_MM: f64 = 1e-6;

/// One of the faces an edge is cut to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CutFace {
    /// The vertical face: the whole edge of a straight cut, the land of a Y
    /// or K bevel.
    Land,
    /// The bevel that cuts the top edge back.
    Top,
    /// The bevel that cuts the bottom edge back.
    Bottom,
}

/// A cut face carried on through the whole sheet: its place from the drawn
/// edge, toward the scrap, at the height `z` above the sheet's bottom.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Plane {
    pub face: CutFace,
    pub bottom: f64,
    pub slope: f64,
}
impl Plane {
    pub fn at(&self, z: f64) -> f64 {
        self.bottom + self.slope * z
    }
    /// The cosine of the beam's angle to the vertical.
    pub fn cos(&self) -> f64 {
        1. / metallic::hypot(1., self.slope)
    }
}

/// An edge's finished face through the sheet.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Profile {
    thickness: f64,
    /// The tangent of the top bevel's angle and how deep it goes.
    top: Option<(f64, f64)>,
    /// The bottom bevel's, and how high it reaches.
    bottom: Option<(f64, f64)>,
    land: bool,
    /// Where the land, or the knife edge without one, stands.
    base: f64,
}
impl Profile {
    pub fn straight(thickness: f64) -> Self {
        Self {
            thickness,
            top: None,
            bottom: None,
            land: true,
            base: 0.,
        }
    }
    pub fn new(bevel: &Bevel, thickness: f64) -> Result<Self, String> {
        let slope = |angle: f64, what: &str| -> Result<f64, String> {
            if !(angle.is_finite() && angle > 0. && angle < 90.) {
                return Err(format!(
                    "{what} {angle} must be more than 0 and less than 90 degrees from the vertical (leave the edge out of the bevels for a straight cut)"
                ));
            }
            Ok(metallic::tan(angle.to_radians()))
        };
        let inside = |depth: f64, what: &str| -> Result<f64, String> {
            if !(depth.is_finite() && depth > 0. && depth < thickness) {
                return Err(format!(
                    "{what} {depth} must be more than 0 and less than the sheet's thickness, {thickness} mm"
                ));
            }
            Ok(depth)
        };
        let (top, bottom, land) = match bevel.shape {
            BevelShape::V { angle_deg } => (
                Some((slope(angle_deg, "angle_deg")?, thickness)),
                None,
                false,
            ),
            BevelShape::A { angle_deg } => (
                None,
                Some((slope(angle_deg, "angle_deg")?, thickness)),
                false,
            ),
            BevelShape::YTop { angle_deg, land_mm } => (
                Some((
                    slope(angle_deg, "angle_deg")?,
                    thickness - inside(land_mm, "land_mm")?,
                )),
                None,
                true,
            ),
            BevelShape::YBottom { angle_deg, land_mm } => (
                None,
                Some((
                    slope(angle_deg, "angle_deg")?,
                    thickness - inside(land_mm, "land_mm")?,
                )),
                true,
            ),
            BevelShape::X {
                top_angle_deg,
                bottom_angle_deg,
                top_depth_mm,
            } => {
                let depth = inside(top_depth_mm, "top_depth_mm")?;
                (
                    Some((slope(top_angle_deg, "top_angle_deg")?, depth)),
                    Some((
                        slope(bottom_angle_deg, "bottom_angle_deg")?,
                        thickness - depth,
                    )),
                    false,
                )
            }
            BevelShape::K {
                top_angle_deg,
                bottom_angle_deg,
                top_depth_mm,
                land_mm,
            } => {
                let depth = inside(top_depth_mm, "top_depth_mm")?;
                let land = inside(land_mm, "land_mm")?;
                (
                    Some((slope(top_angle_deg, "top_angle_deg")?, depth)),
                    Some((
                        slope(bottom_angle_deg, "bottom_angle_deg")?,
                        inside(
                            thickness - depth - land,
                            "a K bevel's bottom depth (the thickness less top_depth_mm and land_mm)",
                        )?,
                    )),
                    true,
                )
            }
        };
        let back = |side: Option<(f64, f64)>| side.map_or(0., |(t, d)| t * d);
        Ok(Self {
            thickness,
            top,
            bottom,
            land,
            base: match bevel.drawn {
                Drawn::Top => back(top),
                Drawn::Bottom => back(bottom),
                Drawn::Land => 0.,
            },
        })
    }
    /// The finished face's place at height `z`.
    pub fn at(&self, z: f64) -> f64 {
        let mut place = self.base;
        if let Some((slope, depth)) = self.top {
            place -= slope * (z - (self.thickness - depth)).max(0.);
        }
        if let Some((slope, depth)) = self.bottom {
            place -= slope * (depth - z).max(0.);
        }
        place
    }
    /// The heights where the face bends, inside the sheet.
    pub fn breaks(&self) -> Vec<f64> {
        [
            self.top.map(|(_, d)| self.thickness - d),
            self.bottom.map(|(_, d)| d),
        ]
        .into_iter()
        .flatten()
        .filter(|z| *z > 0. && *z < self.thickness)
        .collect()
    }
    /// The cut that makes one of its faces; none where it has no such face.
    pub fn plane(&self, face: CutFace) -> Option<Plane> {
        let (bottom, slope) = match face {
            CutFace::Land => self.land.then_some((self.base, 0.))?,
            CutFace::Top => {
                let (slope, depth) = self.top?;
                (self.base + slope * (self.thickness - depth), -slope)
            }
            CutFace::Bottom => {
                let (slope, depth) = self.bottom?;
                (self.base - slope * depth, slope)
            }
        };
        Some(Plane {
            face,
            bottom,
            slope,
        })
    }
}

/// An edge's course in the drawing, in the direction of travel.
#[derive(Clone, Copy, Debug)]
pub(super) enum Course {
    Line {
        from: P2,
        way: P2,
        length: f64,
    },
    /// `turn` is signed: counter-clockwise positive.
    Arc {
        center: P2,
        radius: f64,
        from: f64,
        turn: f64,
    },
}

/// An edge of a part. A place on it is given by how far along it is: mm on
/// a line, radians turned on an arc (both from its start and never
/// negative within it).
#[derive(Clone, Debug)]
pub(super) struct Edge {
    pub course: Course,
    /// 1 where the scrap is on the left of travel, -1 on the right.
    pub scrap: f64,
    pub profile: Profile,
}
impl Edge {
    pub fn extent(&self) -> f64 {
        match self.course {
            Course::Line { length, .. } => length,
            Course::Arc { turn, .. } => turn.abs(),
        }
    }
    pub fn is_line(&self) -> bool {
        matches!(self.course, Course::Line { .. })
    }
    pub fn tangent(&self, q: f64) -> P2 {
        match self.course {
            Course::Line { way, .. } => way,
            Course::Arc { from, turn, .. } => {
                let (sin, cos) = metallic::sincos(from + turn.signum() * q);
                [-sin * turn.signum(), cos * turn.signum()]
            }
        }
    }
    /// The direction into the scrap.
    pub fn normal(&self, q: f64) -> P2 {
        let t = self.tangent(q);
        [-self.scrap * t[1], self.scrap * t[0]]
    }
    /// An arc's radius when moved `d` into the scrap: negative past its
    /// centre. The scrap is toward the centre when it is on the side the arc
    /// turns to.
    pub fn radius_at(&self, d: f64) -> f64 {
        match self.course {
            Course::Line { .. } => f64::INFINITY,
            Course::Arc { radius, turn, .. } => radius - turn.signum() * self.scrap * d,
        }
    }
    /// The point `q` along the edge moved `d` into the scrap.
    pub fn at(&self, q: f64, d: f64) -> P2 {
        match self.course {
            Course::Line { from, way, .. } => {
                let n = self.normal(q);
                [
                    from[0] + q * way[0] + d * n[0],
                    from[1] + q * way[1] + d * n[1],
                ]
            }
            Course::Arc {
                center, from, turn, ..
            } => {
                let (sin, cos) = metallic::sincos(from + turn.signum() * q);
                let r = self.radius_at(d);
                [center[0] + r * cos, center[1] + r * sin]
            }
        }
    }
    /// How far the drawn edge is from a point.
    pub fn distance(&self, p: P2) -> f64 {
        let to = |q: P2| metallic::hypot(p[0] - q[0], p[1] - q[1]);
        match self.course {
            Course::Line { from, way, length } => {
                let along = (p[0] - from[0]) * way[0] + (p[1] - from[1]) * way[1];
                to(self.at(along.clamp(0., length), 0.))
            }
            Course::Arc {
                center,
                radius,
                from,
                turn,
            } => {
                let angle = metallic::atan2(p[1] - center[1], p[0] - center[0]);
                if ((angle - from) * turn.signum()).rem_euclid(TAU) <= turn.abs() {
                    (to(center) - radius).abs()
                } else {
                    to(self.at(0., 0.)).min(to(self.at(turn.abs(), 0.)))
                }
            }
        }
    }
    /// How many mm the moved edge covers per unit along it.
    pub fn speed(&self, d: f64) -> f64 {
        match self.course {
            Course::Line { .. } => 1.,
            Course::Arc { .. } => self.radius_at(d),
        }
    }
}

/// A loop's edges as drawn: lines that run on in line and arcs of one
/// circle are one edge each, however the drawing cuts them up.
pub(super) fn courses(strokes: &[Stroke]) -> Vec<Course> {
    let joins = |a: &Stroke, b: &Stroke| match (a.arc, b.arc) {
        (None, None) => {
            let (t, u) = (a.tangent(true), b.tangent(false));
            super::cross(t, u).abs() <= 1e-9 && t[0] * u[0] + t[1] * u[1] > 0.
        }
        (Some((c, s)), Some((d, w))) => {
            let r = metallic::hypot(a.a[0] - c[0], a.a[1] - c[1]);
            let p = metallic::hypot(b.a[0] - d[0], b.a[1] - d[1]);
            s.signum() == w.signum()
                && metallic::hypot(c[0] - d[0], c[1] - d[1]) <= 1e-6
                && (r - p).abs() <= 1e-6
                && s.abs() + w.abs() <= TAU + 1e-9
        }
        _ => false,
    };
    let n = strokes.len();
    // Start where the edges on the two sides differ, so that the first and
    // the last edge are whole.
    let first = (0..n)
        .find(|&k| !joins(&strokes[(k + n - 1) % n], &strokes[k]))
        .unwrap_or(0);
    let mut merged: Vec<Stroke> = vec![];
    for k in 0..n {
        let s = strokes[(first + k) % n];
        match merged.last_mut() {
            Some(last) if joins(last, &s) => {
                last.b = s.b;
                if let (Some((_, sweep)), Some((_, more))) = (&mut last.arc, s.arc) {
                    *sweep += more;
                }
            }
            _ => merged.push(s),
        }
    }
    let whole = merged.len() == 1;
    merged
        .into_iter()
        .map(|s| match s.arc {
            None => {
                let d = [s.b[0] - s.a[0], s.b[1] - s.a[1]];
                let length = metallic::hypot(d[0], d[1]);
                Course::Line {
                    from: s.a,
                    way: [d[0] / length, d[1] / length],
                    length,
                }
            }
            Some((center, sweep)) => Course::Arc {
                center,
                radius: metallic::hypot(s.a[0] - center[0], s.a[1] - center[1]),
                from: metallic::atan2(s.a[1] - center[1], s.a[0] - center[0]),
                turn: if whole { TAU * sweep.signum() } else { sweep },
            },
        })
        .collect()
}

/// Where one edge moved by `d[0]` and the next moved by `d[1]` meet, near
/// `start` (how far along each), by Newton's method: at once for two lines.
fn meet(a: &Edge, b: &Edge, d: [f64; 2], start: (f64, f64)) -> Option<(f64, f64)> {
    let (mut q, mut u) = start;
    let mut off = f64::INFINITY;
    for _ in 0..40 {
        let (p, r) = (a.at(q, d[0]), b.at(u, d[1]));
        let gap = [r[0] - p[0], r[1] - p[1]];
        off = metallic::hypot(gap[0], gap[1]);
        if off <= 1e-11 {
            break;
        }
        let (s, t) = (a.speed(d[0]), b.speed(d[1]));
        let (v, w) = (a.tangent(q).map(|x| x * s), b.tangent(u).map(|x| x * t));
        let det = super::cross(v, w);
        if det.abs() <= 1e-12 || det.is_nan() {
            break;
        }
        let limit = |step: f64, e: &Edge| {
            if e.is_line() {
                step
            } else {
                step.clamp(-0.5, 0.5)
            }
        };
        q += limit(super::cross(gap, w) / det, a);
        u += limit(super::cross(gap, v) / det, b);
        if !(q.is_finite() && u.is_finite()) {
            return None;
        }
    }
    (off <= 1e-8).then_some((q, u))
}

/// As [`meet`], from the corner as drawn (neither edge moved), followed as
/// both move: the meeting point that belongs to this corner.
pub(super) fn corner(a: &Edge, b: &Edge, d: [f64; 2]) -> Option<(f64, f64)> {
    const STEPS: usize = 8;
    let mut at = (a.extent(), 0.);
    for k in 1..=STEPS {
        let share = k as f64 / STEPS as f64;
        at = meet(a, b, [d[0] * share, d[1] * share], at)?;
    }
    Some(at)
}

/// The angle from the end of one edge to the start of the next, signed.
pub(super) fn bend(t: P2, u: P2) -> f64 {
    metallic::atan2(super::cross(t, u), t[0] * u[0] + t[1] * u[1])
}

/// A flat piece of a side face (four corners, two at each of two heights),
/// and how far the face strays from their hull.
#[derive(Clone, Debug)]
pub(super) struct Facet {
    pub corners: [Vec3; 4],
    pub error: f64,
    pub low: Vec3,
    pub high: Vec3,
}

/// The side faces of one loop of a part.
#[derive(Clone, Debug, Default)]
pub(super) struct Wall {
    pub facets: Vec<Facet>,
    /// The contour at the sheet's top, for telling inside from outside.
    pub rim: Vec<[P2; 2]>,
    pub low: Vec3,
    pub high: Vec3,
}

/// A loop's contour at one height: the edges still there, and between each
/// and the next how far along they meet.
#[derive(Clone, Debug)]
struct Contour {
    live: Vec<usize>,
    joints: Vec<Joint>,
}
#[derive(Clone, Copy, Debug)]
struct Joint {
    end: f64,
    start: f64,
    /// The edges run on into each other here, whatever they are moved by.
    smooth: bool,
}

type Offsets<'a> = &'a dyn Fn(usize, f64) -> f64;

struct Walls<'a> {
    edges: &'a [Edge],
    bottom: f64,
    tolerance: f64,
    facets: Vec<Facet>,
}

impl Contour {
    fn drawn(edges: &[Edge]) -> Self {
        let n = edges.len();
        Self {
            live: (0..n).collect(),
            joints: (0..n)
                .map(|k| {
                    let (a, b) = (&edges[k], &edges[(k + 1) % n]);
                    Joint {
                        end: a.extent(),
                        start: 0.,
                        smooth: bend(a.tangent(a.extent()), b.tangent(0.)).abs() <= SMOOTH_RAD,
                    }
                })
                .collect(),
        }
    }
    /// What is left of the `k`th live edge: from and to, along it.
    fn span(&self, k: usize) -> (f64, f64) {
        let n = self.live.len();
        (self.joints[(k + n - 1) % n].start, self.joints[k].end)
    }
    /// The `k`th live edge has shrunk to nothing (or less, with a negative
    /// `slack`) where it is moved by `d`.
    fn gone(&self, edges: &[Edge], k: usize, d: f64, slack: f64) -> bool {
        let edge = &edges[self.live[k]];
        let (from, to) = self.span(k);
        if edge.is_line() {
            to - from <= slack
        } else {
            let r = edge.radius_at(d);
            r <= slack || (to - from) * r <= slack
        }
    }
    /// The contour as the offsets go from `from` to `to`; none when two
    /// edges no longer meet or one has turned inside out on the way.
    fn walk(&self, edges: &[Edge], offset: Offsets, from: f64, to: f64) -> Option<Self> {
        const STEPS: usize = 8;
        let mut next = self.clone();
        let n = next.live.len();
        for step in 1..=STEPS {
            let at = from + (to - from) * step as f64 / STEPS as f64;
            for k in 0..n {
                if next.joints[k].smooth {
                    continue;
                }
                let (a, b) = (next.live[k], next.live[(k + 1) % n]);
                let joint = next.joints[k];
                let (end, start) = meet(
                    &edges[a],
                    &edges[b],
                    [offset(a, at), offset(b, at)],
                    (joint.end, joint.start),
                )?;
                next.joints[k] = Joint {
                    end,
                    start,
                    smooth: false,
                };
            }
            if (0..n).any(|k| next.gone(edges, k, offset(next.live[k], at), -1e-9)) {
                return None;
            }
        }
        Some(next)
    }
    /// Takes the edges that have shrunk to nothing out. False: none has.
    fn drop_gone(&mut self, edges: &[Edge], offset: Offsets, at: f64) -> bool {
        let mut dropped = false;
        while self.live.len() > 1
            && let Some(k) = (0..self.live.len())
                .find(|&k| self.gone(edges, k, offset(self.live[k], at), GONE_MM))
        {
            let n = self.live.len();
            let before = (k + n - 1) % n;
            let (end, start) = (self.joints[before].end, self.joints[k].start);
            let (a, b) = (&edges[self.live[before]], &edges[self.live[(k + 1) % n]]);
            self.joints[before] = Joint {
                end,
                start,
                smooth: bend(a.tangent(end), b.tangent(start)).abs() <= SMOOTH_RAD,
            };
            self.live.remove(k);
            self.joints.remove(k);
            dropped = true;
        }
        dropped
    }
    /// Whether the edges left can still enclose anything.
    fn closed(&self, edges: &[Edge]) -> bool {
        self.live.len() > 2 || self.live.iter().any(|&k| !edges[k].is_line())
    }
}

impl Walls<'_> {
    /// Follows the contour through `stops`, handing each stretch on which
    /// the same edges are there to `emit`.
    fn sweep(
        &mut self,
        contour: &mut Contour,
        offset: Offsets,
        stops: &[f64],
        emit: bool,
    ) -> Result<(), String> {
        for w in stops.windows(2) {
            let (mut at, to) = (w[0], w[1]);
            loop {
                if let Some(next) = contour.walk(self.edges, offset, at, to) {
                    if emit {
                        self.facets(contour, at, &next, to, offset, 0);
                    }
                    *contour = next;
                    break;
                }
                let (mut good, mut bad, mut last) = (at, to, contour.clone());
                for _ in 0..60 {
                    let mid = (good + bad) / 2.;
                    match contour.walk(self.edges, offset, at, mid) {
                        Some(next) => (good, last) = (mid, next),
                        None => bad = mid,
                    }
                }
                if emit && good != at {
                    self.facets(contour, at, &last, good, offset, 0);
                }
                let dropped = last.drop_gone(self.edges, offset, good);
                if !dropped || !last.closed(self.edges) {
                    return Err(format!(
                        "at {:.3} mm above the sheet's bottom",
                        if emit { good } else { to }
                    ));
                }
                (*contour, at) = (last, good);
            }
        }
        Ok(())
    }
    /// The faces between two heights, as flat pieces.
    fn facets(&mut self, a: &Contour, za: f64, b: &Contour, zb: f64, offset: Offsets, depth: u32) {
        if za == zb {
            return;
        }
        let edges = self.edges;
        let n = a.live.len();
        // How far the corners stray from straight lines between the two
        // heights: not at all between planes, a little at an arc's cone.
        let mut bow = 0.;
        if a.live.iter().any(|&k| !edges[k].is_line()) && !a.joints.iter().all(|j| j.smooth) {
            let zm = (za + zb) / 2.;
            let Some(mid) = a.walk(edges, offset, za, zm) else {
                // `walk` over the whole stretch went through here: only
                // rounding at its very end can say otherwise.
                return self.piece(a, za, b, zb, offset, 0.);
            };
            for k in 0..n {
                let i = a.live[k];
                let at = |c: &Contour, z: f64| edges[i].at(c.joints[k].end, offset(i, z));
                let (p, q, m) = (at(a, za), at(b, zb), at(&mid, zm));
                bow = f64::max(
                    bow,
                    metallic::hypot(m[0] - (p[0] + q[0]) / 2., m[1] - (p[1] + q[1]) / 2.),
                );
            }
            if bow > self.tolerance / 8. && depth < 12 {
                self.facets(a, za, &mid, zm, offset, depth + 1);
                self.facets(&mid, zm, b, zb, offset, depth + 1);
                return;
            }
        }
        // A corner's course is a conic: it bends one way only, so nowhere is
        // it twice as far from its chord as in the middle.
        self.piece(a, za, b, zb, offset, 2. * bow);
    }
    fn piece(&mut self, a: &Contour, za: f64, b: &Contour, zb: f64, offset: Offsets, bow: f64) {
        let (edges, bottom) = (self.edges, self.bottom);
        let n = a.live.len();
        for k in 0..n {
            let i = a.live[k];
            let edge = &edges[i];
            let (da, db) = (offset(i, za), offset(i, zb));
            let ((a0, a1), (b0, b1)) = (a.span(k), b.span(k));
            let point = |q: f64, d: f64, z: f64| {
                let p = edge.at(q, d);
                [p[0], p[1], bottom + z]
            };
            if edge.is_line() {
                let corners = [
                    point(a0, da, za),
                    point(a1, da, za),
                    point(b0, db, zb),
                    point(b1, db, zb),
                ];
                self.push(corners, bow);
            } else {
                // Each piece of the cone spans an angle whose chord strays
                // by r a^2 / 8 at most, once for the arc and once for its
                // ends lying at other angles above and below.
                let r = edge.radius_at(da).max(edge.radius_at(db));
                let share = 2. * (self.tolerance / r.max(self.tolerance)).sqrt();
                let share = share.min(PI / 8.);
                let count = ((a1 - a0).max(b1 - b0) / share).ceil().max(1.) as usize;
                for m in 0..count {
                    let f = [m as f64 / count as f64, (m + 1) as f64 / count as f64];
                    let q = f.map(|f| (a0 + f * (a1 - a0), b0 + f * (b1 - b0)));
                    let angles = [q[0].0, q[0].1, q[1].0, q[1].1];
                    let high = angles.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                    let low = angles.iter().copied().fold(f64::INFINITY, f64::min);
                    let corners = [
                        point(q[0].0, da, za),
                        point(q[1].0, da, za),
                        point(q[0].1, db, zb),
                        point(q[1].1, db, zb),
                    ];
                    self.push(corners, bow + r * (high - low) * (high - low) / 4.);
                }
            }
            // Edges that run on into each other but are cut back by other
            // amounts leave a step between them, square to both.
            if a.joints[k].smooth {
                let j = a.live[(k + 1) % n];
                let next = &edges[j];
                let step = |c: &Contour, z: f64| {
                    let (p, q) = (
                        edge.at(c.joints[k].end, offset(i, z)),
                        next.at(c.joints[k].start, offset(j, z)),
                    );
                    [[p[0], p[1], bottom + z], [q[0], q[1], bottom + z]]
                };
                let (below, above) = (step(a, za), step(b, zb));
                let wide = |s: &[Vec3; 2]| metallic::hypot(s[1][0] - s[0][0], s[1][1] - s[0][1]);
                if wide(&below).max(wide(&above)) > 1e-9 {
                    self.push([below[0], below[1], above[0], above[1]], bow);
                }
            }
        }
    }
    fn push(&mut self, corners: [Vec3; 4], error: f64) {
        self.facets.push(Facet {
            low: std::array::from_fn(|k| {
                corners.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min)
            }),
            high: std::array::from_fn(|k| {
                corners
                    .iter()
                    .map(|p| p[k])
                    .fold(f64::NEG_INFINITY, f64::max)
            }),
            corners,
            error,
        });
    }
}

/// The side faces of a loop whose sheet stands on `bottom`, as flat pieces
/// within `tolerance` of the true ones. The error says at which height the
/// loop comes to nothing.
pub(super) fn wall(
    edges: &[Edge],
    thickness: f64,
    bottom: f64,
    tolerance: f64,
) -> Result<Wall, String> {
    let mut stops: Vec<f64> = edges
        .iter()
        .flat_map(|e| e.profile.breaks())
        .chain([0., thickness])
        .collect();
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|b, a| *b - *a <= 1e-9);
    // Numeric safety: the last stop is the sheet's own top.
    if let Some(last) = stops.last_mut() {
        *last = thickness;
    }
    let place = |k: usize, z: f64| edges[k].profile.at(z);
    let most = |z: f64| {
        (0..edges.len())
            .map(|k| place(k, z).abs())
            .fold(0., f64::max)
    };
    // Begin at the height nearest the drawing, the drawing's own contour
    // moved to it, and follow the contour up and down from there.
    let start = (0..stops.len())
        .min_by(|&a, &b| most(stops[a]).total_cmp(&most(stops[b])))
        .unwrap_or(0);
    let mut walls = Walls {
        edges,
        bottom,
        tolerance,
        facets: vec![],
    };
    let mut contour = Contour::drawn(edges);
    let z = stops[start];
    walls
        .sweep(
            &mut contour,
            &|k, share| share * place(k, z),
            &[0., 1.],
            false,
        )
        .map_err(|_| format!("at {z:.3} mm above the sheet's bottom"))?;
    let mut down: Vec<f64> = stops[..=start].to_vec();
    down.reverse();
    let mut below = contour.clone();
    walls.sweep(&mut below, &place, &down, true)?;
    walls.sweep(&mut contour, &place, &stops[start..], true)?;
    // The contour at the top, its arcs as chords as fine as the faces.
    let mut rim = vec![];
    let n = contour.live.len();
    for k in 0..n {
        let i = contour.live[k];
        let edge = &edges[i];
        let d = place(i, thickness);
        let (from, to) = contour.span(k);
        let count = if edge.is_line() {
            1
        } else {
            let r = edge.radius_at(d).max(tolerance);
            ((to - from) / (2. * (tolerance / r).sqrt()).min(PI / 8.))
                .ceil()
                .max(1.) as usize
        };
        let at = |m: usize| edge.at(from + (to - from) * m as f64 / count as f64, d);
        rim.extend((0..count).map(|m| [at(m), at(m + 1)]));
        let j = contour.live[(k + 1) % n];
        rim.push([
            edge.at(contour.joints[k].end, d),
            edges[j].at(contour.joints[k].start, place(j, thickness)),
        ]);
    }
    let facets = walls.facets;
    Ok(Wall {
        low: std::array::from_fn(|k| {
            facets
                .iter()
                .map(|f| f.low[k])
                .fold(f64::INFINITY, f64::min)
        }),
        high: std::array::from_fn(|k| {
            facets
                .iter()
                .map(|f| f.high[k])
                .fold(f64::NEG_INFINITY, f64::max)
        }),
        facets,
        rim,
    })
}
