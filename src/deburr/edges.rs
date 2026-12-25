//! Deburr's convex-edge list (#94): every convex edge of the part, as the
//! CAD adapter lists it (`camlib.cadquery.deburr_edges`), is accounted for in
//! the report, cut or skipped with a reason. Edges that no level covers
//! (sloped edges, and horizontal edges under a face that is not level),
//! straight or curved, are broken with a ball-end mill.
//!
//! A ball of radius R whose centre runs on the line E(t) + s b, b the unit
//! outward bisector of the faces' normals n1, n2 (cos g = b . n1), removes
//! exactly the points within R of that line: a cylindrical cove with equal
//! legs L = sqrt(R^2 - s^2 cos^2 g) - s sin g along both faces, whatever the
//! edge's slope. `width_mm` gives L (s = sqrt(R^2 - L^2 cos^2 g) - L sin g),
//! `break_radius_mm` the fillet rho to stay inside (the fillet's centre is
//! rho / cos g from the edge on the same line, so tangency gives
//! s = R + rho - rho / cos g). With cos g = 1 / sqrt(2) these are the
//! horizontal edge's formulas.
//!
//! Proof: the part's mesh with the two faces' strips along the edge (where
//! the cove cuts them) replaced by the cove itself, of radius R + the mesh's
//! error + band, so the tool grown by that error may touch nothing there (over
//! the flutes it is grown by two diagonals of a stock cell more, as what must
//! not touch stock at all); every other triangle
//! stays an obstacle, but where the break runs out at an end of the edge. There
//! the cove, going on as the edge bends, takes the corner on from it up to where
//! the part ends, at a face that faces that way: of such faces, and of the two
//! beside the edge, what lies in it goes. Whatever stands beyond begins with a
//! face that faces back, and that stays. The whole assembly (ball, shank,
//! holder) is proven clear of all this, so the tool removes only material inside
//! the cove. A straight sweep of the ball removes the cove exactly; the shank
//! above it is what the proof is for (on a steep edge it can reach the faces
//! uphill).
//!
//! A curved edge, or one beside a curved face (#752), is the same section by
//! section, held to the faces where they are (`roll`): a leg ends on the bent
//! face, and the fillet's centre is rho deep under both (a hole's wall bends
//! towards it, and between flat planes the fillet would lie as much too deep).
//! At a sharp corner that is far from the edge, so the faces' heights beside it
//! are given, and not their curvature alone.
//! The centre runs from section to section, and the cove is swept between them,
//! its circles square to the centre's path (which leans on the edge where the
//! bisector turns about it). Edges that go on into one another, in direction
//! and with the same normals, are one path (`Rim`): cut each for itself, the
//! ball would stop short of the next one's corner at every joint.
//! Between two sections the centre runs on a chord, so the cove stands off by
//! what the sections lose to that, at most `SKEW`; where the ball does not fit
//! the edge's curve it meets the cove of its neighbours, and that stretch is
//! not cut. A curved face's strip is its mesh where it leaves the edge as an
//! arc does: at a distance a, turned by t, it is a tan(t / 2) off the face's
//! plane at the edge.
//!
//! A vertical edge (#750) is broken with the cutter's side: one straight pass
//! past the corner, square to the bisector b, its axis R - h out from the edge
//! along b. It leaves a flat h deep, with equal legs L = h / sin g along both
//! faces. `width_mm` gives L; `break_radius_mm` the fillet rho to stay inside,
//! which the flat touches: h = rho / cos g - rho. Proof as above, with the
//! corner the flat takes off removed from the part's mesh.
use super::roll::{Hold, Ribbon, Side};
use super::{UNPROVEN, clip_half, stroke_distance};
use crate::{
    motion::{Curve, Vec3},
    pocket::Stroke,
};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// One convex edge of the part (from the CAD model).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DeburrEdge {
    pub id: String,
    /// "horizontal", "vertical" or "sloped".
    pub kind: String,
    /// Points along the edge, in order: a polyline within `error_mm` of it
    /// (the two ends of a straight edge).
    pub points: Vec<Vec3>,
    pub error_mm: f64,
    /// A straight edge (a line).
    pub straight: bool,
    /// The two faces' outward unit normals at the edge's midpoint.
    pub normals: [Vec3; 2],
    /// Whether each face is planar.
    pub planar: [bool; 2],
    /// The two faces' outward unit normals at each of the points, for a curved
    /// edge or one beside a curved face.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_normals: Vec<[Vec3; 2]>,
    /// Where each face lies there, with `face_normals`: its heights over the
    /// plane square to its normal at the point, on that normal's side, at each of
    /// `height_distances` away from the edge in that plane, square to the edge.
    /// As many as the face goes on that way (over smooth joints into the next),
    /// or none for a flat one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_heights: Vec<[Vec<f64>; 2]>,
    /// Growing distances from the edge (mm).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub height_distances: Vec<f64>,
}

#[derive(Clone, Debug, Serialize)]
pub struct DeburrEdgeReport {
    pub id: String,
    pub kind: String,
    pub length_mm: f64,
    /// "cut", "partly cut" or "skipped".
    pub status: &'static str,
    pub cut_length_mm: f64,
    /// Why the rest was not cut (empty when all of it was).
    pub reasons: Vec<&'static str>,
}

pub(super) const VERTICAL: &str = "a vertical edge is broken with the side of a flat, ball-end or bull-nose mill (a cone has none)";
pub(super) const TALL: &str = "the edge is taller than the flutes, and what is over them is not slimmer than the cutter by the proof's margins: use longer flutes or a slimmer neck";
pub(super) const ABOVE_FLOOR: &str = "the cutter's side starts above its round end, and the end cannot go lower there (a floor, or the bottom of the stock): a flat end mill's side reaches it, and a smaller corner radius leaves less";
pub(super) const CURVED: &str = "a curved edge, or one beside a curved face, needs both faces' normals and heights along it, the normals a tenth of a radian apart at most (camlib.cadquery.deburr_edges lists them)";
pub(super) const FAR: &str = "the break reaches farther along a face than that goes on, or than its heights beside the edge are given (camlib.cadquery.deburr_edges: reach_mm)";
pub(super) const DOWN: &str = "a face next to the edge faces down (or the edge's outward bisector does): a vertical tool cannot break it: break it in a setup that turns the part so that the edge faces up";
pub(super) const TOOL: &str = "an edge not on an upward-facing planar face is broken with a ball-end mill only (a chamfer or bull-nose end swept along it leaves no fixed break)";
pub(super) const SIZE: &str =
    "the requested break does not fit the ball on this edge (its faces' angle)";
pub(super) const TIP: &str =
    "the break on this edge would be cut within tip_clearance_mm of the ball's tip";

pub(super) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
pub(super) fn add(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] + b[k])
}
pub(super) fn scale(a: Vec3, s: f64) -> Vec3 {
    a.map(|v| v * s)
}
pub(super) fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(super) fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
pub(super) fn unit(a: Vec3) -> Vec3 {
    scale(a, 1. / norm(a))
}

pub(super) fn validate(edges: &[DeburrEdge]) -> Result<(), String> {
    for e in edges {
        let finite = e
            .points
            .iter()
            .flatten()
            .chain(
                e.normals
                    .iter()
                    .chain(e.face_normals.iter().flatten())
                    .flatten(),
            )
            .chain(e.face_heights.iter().flatten().flatten())
            .chain(&e.height_distances)
            .all(|v| v.is_finite());
        if !matches!(e.kind.as_str(), "horizontal" | "vertical" | "sloped")
            || e.points.len() < 2
            || !finite
            || !(0. ..=0.1).contains(&e.error_mm)
            || e.normals
                .iter()
                .chain(e.face_normals.iter().flatten())
                .any(|n| (norm(*n) - 1.).abs() > 1e-6)
            || !(e.face_normals.is_empty() || e.face_normals.len() == e.points.len())
            || e.face_heights.len() != e.face_normals.len()
            || (e.face_heights.iter().flatten()).any(|h| h.len() > e.height_distances.len())
            || e.height_distances.first().is_some_and(|x| *x <= 0.)
            || e.height_distances.windows(2).any(|x| x[1] <= x[0])
        {
            return Err(format!(
                "deburr edge {:?}: needs kind horizontal, vertical or sloped, at least two finite points, error_mm within 0..0.1 and unit face normals (in face_normals and face_heights none, or a pair for every point, with a height at most for each of the growing height_distances)",
                e.id
            ));
        }
    }
    Ok(())
}

pub(super) fn polyline_length(points: &[Vec3]) -> f64 {
    points.windows(2).map(|w| norm(sub(w[1], w[0]))).sum()
}

/// The most the cove may stand off for the chords between a curved edge's
/// sections (mm).
const SKEW: f64 = 0.008;

/// An edge's ball break: the tool tip's path along the edge, and the part with
/// the cove in place of the faces' strips.
pub(super) struct BallBreak {
    /// The tip at each section.
    pub tips: Vec<Vec3>,
    /// From a section to the next: the edge it is on, its length there, and why
    /// the break is not made.
    pub steps: Vec<(usize, f64, Option<&'static str>)>,
    pub closed: bool,
    pub obstacles: Vec<[Vec3; 3]>,
}

/// The break square to the edge at one of its points.
#[derive(Clone)]
struct Section {
    /// The edge's point and direction, the bisector of the faces' normals.
    e: Vec3,
    v: Vec3,
    b: Vec3,
    centre: Vec3,
    /// The plane the ball cuts in, square to its centre's path: b in it, and
    /// across.
    plane: [Vec3; 2],
    /// The centre over the edge: out along b, over each face's plane, and along
    /// each face away from the edge.
    out: f64,
    over: [f64; 2],
    along: [f64; 2],
    /// The faces' normals, and along each away from the edge.
    n: [Vec3; 2],
    f: [Vec3; 2],
    /// How fast each face may rise off its plane there: its bend at the most.
    rise: [f64; 2],
    /// Its curvature across the edge.
    bend: [f64; 2],
}

impl Section {
    /// At point `i` of the edge, `e`, between the faces' planes `n` there.
    fn new(
        ribbon: &Ribbon,
        i: usize,
        e: Vec3,
        n: [Vec3; 2],
        r: f64,
        hold: Hold,
        tip_clearance: f64,
    ) -> Result<Self, &'static str> {
        let (v, sum) = (ribbon.along(i).ok_or(SIZE)?, add(n[0], n[1]));
        if norm(sum) < 1e-6 {
            return Err(SIZE);
        }
        let b = unit(sum);
        if n[0][2] < -1e-9 || n[1][2] < -1e-9 || b[2] <= 0. {
            return Err(DOWN);
        }
        let ball = ribbon.ball(i as f64, r, hold)?;
        let way = ribbon.way(i, r, hold).unwrap_or(ball.along);
        let c = ball.centre;
        let f = n.map(|n| {
            let f = unit(cross(n, v));
            if dot(f, b) > 0. { scale(f, -1.) } else { f }
        });
        let section = Self {
            e,
            v,
            b,
            centre: add(e, c),
            plane: {
                let b = unit(sub(b, scale(way, dot(b, way))));
                [b, cross(way, b)]
            },
            out: dot(b, c),
            over: n.map(|n| dot(n, c)),
            along: f.map(|f| dot(f, c)),
            n,
            f,
            rise: [0.; 2],
            bend: [0.; 2],
        };
        // The centre outside the corner, and the ball reaching both faces.
        if !(section.out >= 0. && section.over.iter().all(|h| (0. ..r).contains(h)))
            || (0..2).any(|k| section.leg(k, r) <= 0.)
        {
            return Err(SIZE);
        }
        let bends = [0, 1].map(|k| ribbon.bend(i, k, section.leg(k, r)));
        let section = Self {
            rise: bends.map(|b| b[0]),
            bend: bends.map(|b| b[1]),
            ..section
        };
        // Tip clearance: the ball cuts along the great circle normal to its
        // travel; over the arc between the break's two ends (through -b), the
        // contact's distance from the tool axis must stay at least
        // tip_clearance.
        let [a1, a2] = section.arc(r, [0.; 2]).ok_or(SIZE)?;
        if !(a1 < std::f64::consts::PI && std::f64::consts::PI < a2) {
            return Err(SIZE);
        }
        for i in 0..=2000 {
            let w = section.toward(a1 + (a2 - a1) * i as f64 / 2000.);
            if r * w[0].hypot(w[1]) < tip_clearance {
                return Err(TIP);
            }
        }
        Ok(section)
    }

    /// How far along face `k` a ball of radius `rho` here reaches.
    fn leg(&self, k: usize, rho: f64) -> f64 {
        (rho * rho - self.over[k] * self.over[k]).sqrt() + self.along[k]
    }

    /// How far past here along the edge it reaches on that face, beside the
    /// edge's own line.
    fn past(&self, k: usize, rho: f64) -> f64 {
        let back = self.along[k].min(0.);
        (rho * rho - self.over[k] * self.over[k] - back * back)
            .max(0.)
            .sqrt()
    }

    /// The two angles, about the centre from b, at which a circle of radius
    /// `rho` leaves the faces' planes, or `over` above them.
    /// The lower one first.
    fn arc(&self, rho: f64, over: [f64; 2]) -> Option<[f64; 2]> {
        let mut at = [0.; 2];
        for (k, at) in at.iter_mut().enumerate() {
            let (n, f) = (self.n[k], self.f[k]);
            // n . (centre + rho (cos a p + sin a q)) = n . e + over.
            let [p, q] = self.plane.map(|w| rho * dot(n, w));
            let far = ((over[k] - self.over[k]) / p.hypot(q))
                .clamp(-1., 1.)
                .acos();
            let turn = q.atan2(p);
            *at = [turn - far, turn + far]
                .into_iter()
                .map(|a| a.rem_euclid(std::f64::consts::TAU))
                .max_by(|a, b| {
                    let along = |a: f64| dot(f, self.toward(a));
                    along(*a).total_cmp(&along(*b))
                })?;
        }
        at.sort_by(f64::total_cmp);
        at.iter().all(|a| a.is_finite()).then_some(at)
    }

    fn toward(&self, a: f64) -> Vec3 {
        add(scale(self.plane[0], a.cos()), scale(self.plane[1], a.sin()))
    }
}

/// Edges broken in one path: each one's points and the faces there, in order, joined
/// where one goes on into the next.
pub(super) struct Rim {
    points: Vec<Vec3>,
    /// The faces at each, their heights at the distances `far`.
    faces: Vec<[Side; 2]>,
    far: Arc<Vec<f64>>,
    /// Of each step from a point to the next: the edge it is on, and whether
    /// each face there is planar.
    steps: Vec<(usize, [bool; 2])>,
    straight: bool,
    error: f64,
}

impl Rim {
    fn of(at: usize, edge: &DeburrEdge) -> Result<Self, &'static str> {
        let far = &edge.height_distances;
        let of: Vec<(Vec3, [Side; 2])> = if edge.face_normals.is_empty() {
            if !edge.straight || !edge.planar[0] || !edge.planar[1] {
                return Err(CURVED);
            }
            let flat = edge.normals.map(|n| Side::new(n, far, &[]));
            let last = *edge.points.last().unwrap();
            vec![(edge.points[0], flat.clone()), (last, flat)]
        } else {
            let sides = edge.face_normals.iter().zip(&edge.face_heights);
            let sides = sides.map(|(n, h)| [0, 1].map(|k| Side::new(n[k], far, &h[k])));
            edge.points.iter().copied().zip(sides).collect()
        };
        // (Repeated points say nothing.)
        let mut kept: Vec<(Vec3, [Side; 2])> = vec![];
        for (p, f) in of {
            if kept.last().is_none_or(|q| norm(sub(p, q.0)) > 1e-9) {
                kept.push((p, f));
            }
        }
        if kept.len() < 2 {
            return Err(CURVED);
        }
        let steps = vec![(at, edge.planar); kept.len() - 1];
        let (points, faces) = kept.into_iter().unzip();
        Ok(Self {
            points,
            faces,
            far: Arc::new(far.clone()),
            steps,
            straight: edge.straight,
            error: if edge.straight { 0. } else { edge.error_mm },
        })
    }

    /// Its edges' places in the report.
    pub(super) fn edges(&self) -> Vec<usize> {
        let mut on: Vec<usize> = vec![];
        for (edge, _) in &self.steps {
            if !on.contains(edge) {
                on.push(*edge);
            }
        }
        on
    }

    fn reversed(mut self) -> Self {
        self.points.reverse();
        self.faces.reverse();
        self.steps.reverse();
        self
    }

    fn closed(&self) -> bool {
        self.points.len() > 3 && norm(sub(self.points[0], *self.points.last().unwrap())) <= JOINT
    }

    fn normals(&self, i: usize) -> [Vec3; 2] {
        [0, 1].map(|k| self.faces[i][k].n)
    }

    /// Which way it runs at its end.
    fn heading(&self) -> Vec3 {
        let [.., p, q] = self.points[..] else {
            return [0.; 3];
        };
        let [n1, n2] = self.normals(self.faces.len() - 1);
        let v = cross(n1, n2);
        let chord = unit(sub(q, p));
        if norm(v) < 1e-6 {
            return chord;
        }
        scale(unit(v), if dot(v, chord) < 0. { -1. } else { 1. })
    }

    /// Goes on with `next`, if that starts where this ends, the same way and
    /// between the same planes. Err: `next` back.
    fn join(&mut self, next: Self) -> Result<(), Self> {
        let near = |a: Vec3, b: Vec3, by: f64| norm(sub(a, b)) <= by;
        let end = self.points.len() - 1;
        if !near(self.points[end], next.points[0], JOINT) {
            return Err(next);
        }
        let ([m1, m2], [n1, n2]) = (self.normals(end), next.normals(0));
        let same = near(m1, n1, TURN) && near(m2, n2, TURN);
        let crossed = near(m1, n2, TURN) && near(m2, n1, TURN);
        let back = Self {
            points: next.points[..2].iter().rev().copied().collect(),
            faces: next.faces[..2].iter().rev().cloned().collect(),
            far: next.far.clone(),
            steps: vec![],
            straight: true,
            error: 0.,
        };
        let flat = |rim: &Self| rim.faces.iter().flatten().all(|f| f.rows.is_empty());
        let alike = self.far == next.far || flat(self) || flat(&next);
        if !alike || !(same || crossed) || !near(self.heading(), scale(back.heading(), -1.), TURN) {
            return Err(next);
        }
        if flat(self) {
            self.far = next.far;
        }
        self.points.extend(&next.points[1..]);
        self.faces.extend(next.faces.into_iter().skip(1).map(
            |[a, b]| {
                if same { [a, b] } else { [b, a] }
            },
        ));
        self.steps.extend(
            next.steps
                .iter()
                .map(|&(e, [a, b])| (e, if same { [a, b] } else { [b, a] })),
        );
        self.straight = false;
        self.error = self.error.max(next.error);
        Ok(())
    }
}

/// How far apart the ends of edges that meet may be (mm), and by how much the
/// faces and the direction may turn from a section to the next (radians).
pub(super) const JOINT: f64 = 1e-4;
const TURN: f64 = 0.1 + 1e-6;

/// The edges as paths, each edge in one (its place in `edges`), and those that
/// make none with the reason.
#[allow(clippy::type_complexity)]
pub(super) fn rims(edges: &[(usize, &DeburrEdge)]) -> (Vec<Rim>, Vec<(usize, &'static str)>) {
    let (mut left, mut out, mut not) = (vec![], vec![], vec![]);
    for (at, edge) in edges {
        match Rim::of(*at, edge) {
            Ok(rim) => left.push(rim),
            Err(why) => not.push((*at, why)),
        }
    }
    left.reverse();
    while let Some(mut rim) = left.pop() {
        // On from its end, then from its start.
        for _ in 0..2 {
            let mut going = true;
            while going && !rim.closed() {
                going = false;
                for i in (0..left.len()).rev() {
                    let next: Rim = left.remove(i);
                    match rim.join(next).or_else(|n| rim.join(n.reversed())) {
                        Ok(()) => {
                            going = true;
                            break;
                        }
                        Err(n) => left.insert(i, n),
                    }
                }
            }
            if !rim.closed() {
                rim = rim.reversed();
            }
        }
        out.push(rim);
    }
    (out, not)
}

/// A triangle's area (mm2).
fn area(t: &[Vec3; 3]) -> f64 {
    norm(cross(sub(t[1], t[0]), sub(t[2], t[0]))) / 2.
}

/// A piece of a triangle with no width to speak of (1e-5 mm, a sixteenth of the
/// proof's margin at the default tolerance): what clipping leaves on a plane
/// through a corner or along a side. Its neighbours hold its points that
/// nearly.
fn flat(t: &[Vec3; 3]) -> bool {
    let long = [(0, 1), (1, 2), (2, 0)].map(|(i, j)| norm(sub(t[i], t[j])));
    2. * area(t) <= 1e-5 * long[0].max(long[1]).max(long[2])
}

pub(super) fn segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let (d, q) = (sub(b, a), sub(p, a));
    let l2 = dot(d, d);
    let t = if l2 > 0. {
        (dot(q, d) / l2).clamp(0., 1.)
    } else {
        0.
    };
    norm(sub(q, scale(d, t)))
}

/// The ball break of edges no level covers (Err: the reason all of them are
/// skipped).
#[allow(clippy::too_many_arguments)]
pub(super) fn ball_break(
    rim: Rim,
    r: f64,
    width: Option<f64>,
    radius: Option<f64>,
    tip_clearance: f64,
    climb: bool,
    triangles: &[[Vec3; 3]],
    surface_error: f64,
    cove_margin: f64,
    band: f64,
) -> Result<BallBreak, &'static str> {
    let closed = rim.closed();
    let Rim {
        mut points,
        mut faces,
        far,
        steps: mut on,
        straight,
        error,
    } = rim;
    // How long each step is, and whether the edge or a face turns too far in it
    // to be known between the listed points.
    let v: Vec<Vec3> = faces.iter().map(|f| cross(f[0].n, f[1].n)).collect();
    let mut long: Vec<(f64, bool)> = (1..points.len())
        .map(|i| {
            let turned = |a: Vec3, b: Vec3| norm(sub(a, b)) > TURN;
            let (p, q) = (&faces[i - 1], &faces[i]);
            let way = norm(v[i - 1]) > 0. && norm(v[i]) > 0.;
            let coarse =
                (0..2).any(|k| turned(p[k].n, q[k].n)) || way && turned(unit(v[i - 1]), unit(v[i]));
            (norm(sub(points[i], points[i - 1])), coarse)
        })
        .collect();
    let count = points.len();
    if closed {
        points[count - 1] = points[0];
        faces[count - 1] = faces[0].clone();
    }
    let hold = match (width, radius) {
        (Some(leg), None) => Hold::Leg(leg),
        (None, Some(rho)) => Hold::Fillet(rho),
        _ => return Err(SIZE),
    };
    let mut ribbon = Ribbon::new(&points, &faces, far.clone(), closed);
    let splits = ribbon.splits(r, hold, SKEW / 8.);
    if !splits.is_empty() {
        let listed = std::mem::take(&mut points)
            .into_iter()
            .zip(std::mem::take(&mut faces));
        let (steps, whole) = (std::mem::take(&mut on), std::mem::take(&mut long));
        let mut splits = splits.into_iter().peekable();
        for (i, (e, sides)) in listed.enumerate() {
            points.push(e);
            faces.push(sides);
            let mut from = i as f64;
            while let Some(u) = splits.next_if(|u| *u < (i + 1) as f64) {
                let (e, sides) = ribbon.between(u).ok_or(SIZE)?;
                points.push(e);
                faces.push(sides);
                on.push(steps[i]);
                long.push(((u - from) * whole[i].0, whole[i].1));
                from = u;
            }
            if i < steps.len() {
                on.push(steps[i]);
                long.push((((i + 1) as f64 - from) * whole[i].0, whole[i].1));
            }
        }
        ribbon = Ribbon::new(&points, &faces, far, closed);
    }
    let count = points.len();
    let mut sections: Vec<Result<Section, &'static str>> = (0..count)
        .map(|i| {
            let n = [0, 1].map(|k| faces[i][k].n);
            Section::new(&ribbon, i, points[i], n, r, hold, tip_clearance)
        })
        .collect();
    if closed {
        // (To the last digit, or the path would break off at the seam.)
        sections[count - 1] = sections[0].clone();
    }
    // (Within its legs of a joint a section has both faces.)
    let rises: Vec<Option<(Vec3, [f64; 2])>> = sections
        .iter()
        .map(|s| s.as_ref().ok().map(|s| (s.e, s.rise)))
        .collect();
    for s in sections.iter_mut().flatten() {
        let near = 2. * s.leg(0, r).max(s.leg(1, r));
        for (e, rise) in rises.iter().flatten() {
            if norm(sub(*e, s.e)) < near {
                s.rise = [0, 1].map(|k| s.rise[k].max(rise[k]));
            }
        }
    }
    // Climb with M3: the part on the right of the travel.
    let sense: f64 = sections
        .windows(2)
        .filter_map(|w| match w {
            [Ok(p), Ok(q)] => {
                let d = sub(q.e, p.e);
                Some(p.b[1] * d[0] - p.b[0] * d[1])
            }
            _ => None,
        })
        .sum();
    let turned = (sense < 0.) == climb && sense.abs() > 1e-9;
    if turned {
        sections.reverse();
        points.reverse();
        on.reverse();
        long.reverse();
        for s in sections.iter_mut().flatten() {
            s.v = scale(s.v, -1.);
        }
    }
    let steps: Vec<(usize, f64, Option<&'static str>)> = sections
        .windows(2)
        .zip(&long)
        .zip(&on)
        .map(|((w, &(long, coarse)), &(edge, _))| {
            let why = match w {
                [Err(why), _] | [_, Err(why)] => Some(*why),
                _ => coarse.then_some(CURVED),
            };
            (edge, long, why)
        })
        .collect();
    if steps.iter().all(|s| s.2.is_some()) {
        return Err(steps[0].2.unwrap());
    }
    let made: Vec<([&Section; 2], [bool; 2])> = sections
        .windows(2)
        .zip(&steps)
        .zip(&on)
        .filter_map(|((w, step), &(_, planar))| match (w, step.2) {
            ([Ok(p), Ok(q)], None) => Some(([p, q], planar)),
            _ => None,
        })
        .collect();
    // The cove for the proof: radius rho_c, its chords outside it, its two
    // ends on the face lines, or past them where a face curves away.
    let rho = r + cove_margin;
    let gap = surface_error + 1e-9 + error;
    // Past the plane's end by what a curved face may rise.
    let around = |s: &Section, planar: [bool; 2], rho: f64| {
        let over = [0, 1].map(|k| {
            let leg = s.leg(k, rho);
            if planar[k] {
                0.
            } else {
                gap + (0.6 * s.rise[k] * leg * leg).min(0.1 * leg)
            }
        });
        s.arc(rho, over)
    };
    let mut skew = 0f64;
    for (i, ([p, q], planar)) in made.iter().enumerate() {
        let (at, bt) = (
            around(p, *planar, rho).ok_or(SIZE)?,
            around(q, *planar, rho).ok_or(SIZE)?,
        );
        for j in 0..=8 {
            let on = |s: &Section, a: [f64; 2], j: usize| {
                let a = a[0] + (a[1] - a[0]) * j as f64 / 8.;
                add(s.centre, scale(s.toward(a), rho))
            };
            let (x, y) = (on(p, at, j), on(q, bt, j));
            let mut near = |w: Vec3, [p, q]: [&Section; 2]| {
                skew = skew.max(rho - segment_distance(w, p.centre, q.centre));
            };
            let diagonal = (j < 8).then(|| on(q, bt, j + 1));
            near(x, [p, q]);
            near(y, [p, q]);
            near(scale(add(x, y), 0.5), [p, q]);
            for (o, _) in &made[i.saturating_sub(4)..(i + 5).min(made.len())] {
                near(x, *o);
                near(y, *o);
            }
            // Across the two triangles between them, less what a chord loses.
            if let Some(z) = diagonal {
                let bent = rho * (1. - ((bt[1] - bt[0]) / 16.).cos());
                let over = scale(add(x, z), 0.5);
                skew = skew.max(rho - bent - segment_distance(over, p.centre, q.centre));
            }
        }
    }
    let skew = if skew > 1e-9 { skew.min(SKEW) } else { 0. };
    let rho_c = rho + skew;
    // (Many sections: fewer, slightly wider chords.)
    let band = if straight { band } else { band.max(SKEW / 5.) };
    let mut widest = 0f64;
    for (pair, planar) in &made {
        for s in pair {
            let [a1, a2] = around(s, *planar, rho_c).ok_or(SIZE)?;
            widest = widest.max(a2 - a1);
        }
    }
    let step = 2. * (rho_c / (rho_c + band)).acos();
    let rho_v = |n: usize| rho_c / (widest / n as f64 / 2.).cos();
    let mut n = (widest / step).ceil().max(1.) as usize;
    while rho_v(n) - rho_c > band {
        n += 1;
    }
    let rho_v = rho_v(n);
    let off = |u: f64, planar: bool| if planar { 0. } else { 0.1 * u };
    let mut obstacles = Vec::with_capacity(triangles.len() + 2 * n * made.len());
    // The strips the cove covers: between the sections' planes, from the edge
    // as far as the cove goes on the face. Else the mesh stays.
    struct Strip {
        planes: [(Vec3, f64); 2],
        e: Vec3,
        n: Vec3,
        f: Vec3,
        u: f64,
        off: f64,
        planar: bool,
        bend: f64,
        lo: Vec3,
        hi: Vec3,
    }
    // (Past an end of the break as far as the ball there reaches: a face goes on
    // beside it where the corner is a wide one, and one that leans on the
    // section goes on over another face's strip. The ball, and the shank up to
    // where it leaves the ball's sweep, takes no more there than the edge's
    // break would if the edge went straight on.)
    let ended: Vec<Vec3> = (0..count)
        .filter(|&i| {
            // (Or where the break ends short of that.)
            let made = |s: usize| steps[s].2.is_none();
            i == 0 || i == count - 1 || on[i - 1].0 != on[i].0 || made(i - 1) != made(i)
        })
        .map(|i| points[i])
        .collect();
    let strips: Vec<Strip> = made
        .iter()
        .flat_map(|([p, q], planar)| {
            [0, 1].map(|k| {
                let u = p.leg(k, rho_v).max(q.leg(k, rho_v));
                let off = off(u, planar[k]);
                let u = u + 2. * off;
                let past = |s: &Section| {
                    if ended.contains(&s.e) {
                        u.max(s.past(k, rho_v))
                    } else {
                        0.
                    }
                };
                let (from, to) = (past(p), past(q));
                let room = u.max(from).max(to) + off + gap + 1e-6;
                Strip {
                    planes: [
                        (p.v, dot(p.v, p.e) - from),
                        (scale(q.v, -1.), -dot(q.v, q.e) - to),
                    ],
                    e: p.e,
                    n: unit(add(p.n[k], q.n[k])),
                    f: unit(add(p.f[k], q.f[k])),
                    u,
                    off,
                    planar: planar[k],
                    bend: (p.bend[k] + q.bend[k]) / 2.,
                    lo: std::array::from_fn(|i| p.e[i].min(q.e[i]) - 2. * room),
                    hi: std::array::from_fn(|i| p.e[i].max(q.e[i]) + 2. * room),
                }
            })
        })
        .collect();
    let clip = |of: Vec<[Vec3; 3]>, n: Vec3, c: f64| -> Vec<[Vec3; 3]> {
        of.into_iter().flat_map(|q| clip_half(q, n, c)).collect()
    };
    // Where the path ends, the break runs out of the part, or into the rest of the edge. What the cove takes
    // there, going on straight, is the corner between the two faces, up to where
    // the part ends: on from the edge that is at a face that faces that way. What
    // stands beyond begins with one that faces back, and that stays, but for the
    // two faces themselves, which may bend that way.
    struct End {
        /// The edge's point there, by its place in `ribbon`.
        point: usize,
        n: [Vec3; 2],
        out: Vec3,
        sides: Vec<(Vec3, f64)>,
        near: f64,
        /// How near each of the two what is of it lies.
        of: [f64; 2],
        /// The planes of such faces here.
        on: Vec<(Vec3, f64)>,
    }
    let last = count - 1;
    // (Also where it stops short on the way.)
    let goes = |step: Option<usize>| step.is_some_and(|s| steps[s].2.is_none());
    let mut ends: Vec<End> = (0..last)
        .filter(|step| goes(Some(*step)))
        .flat_map(|step| {
            let before = step.checked_sub(1).or(closed.then_some(last - 1));
            let after = (step + 1 < last)
                .then_some(step + 1)
                .or(closed.then_some(0));
            [
                (!goes(before)).then_some((step, step, -1.)),
                (!goes(after)).then_some((step + 1, step, 1.)),
            ]
        })
        .flatten()
        .filter_map(|(i, step, way)| {
            let s = sections[i].as_ref().ok()?;
            let u = [s.leg(0, rho_v), s.leg(1, rho_v)];
            let (flat, near) = (gap, gap + 0.1 * u[0].max(u[1]));
            // Going on, the edge would bend as it does here, and what is beside
            // it with it.
            let before = sections[if i == step { i + 1 } else { step }]
                .as_ref()
                .ok()?;
            let bend = norm(sub(s.v, before.v)) / norm(sub(s.e, before.e));
            let stray = 0.5 * bend * rho_v * rho_v;
            let (gap, wide) = (gap + stray, near + stray);
            let within = |n: Vec3, c: f64| (scale(n, -1.), -(dot(n, s.e) + c));
            let out = scale(s.v, way);
            let ahead = dot(out, sub(s.centre, s.e));
            // Behind the cove, by its chords.
            let [a1, a2] = around(s, on[step].1, rho_v)?;
            let half = (a2 - a1) / n as f64 / 2.;
            let chords = (0..n).map(|i| {
                let w = s.toward(a1 + (2 * i + 1) as f64 * half);
                let c = dot(w, sub(s.centre, s.e)) + rho_v * half.cos();
                within(w, c + wide)
            });
            Some(End {
                point: if turned { last - i } else { i },
                n: s.n,
                out,
                sides: [
                    within(s.n[0], gap),
                    within(s.n[1], gap),
                    // (A curved edge comes to its end from beside its line.)
                    within(s.f[0], u[0] + wide),
                    within(s.f[1], u[1] + wide),
                    // As far on as the ball reaches there, and as far back.
                    within(out, ahead + rho_v),
                    within(scale(out, -1.), rho_v - ahead),
                ]
                .into_iter()
                .chain(chords)
                .collect(),
                near,
                of: on[step].1.map(|planar| if planar { flat } else { near }),
                on: vec![],
            })
        })
        .collect();
    // A triangle's normal, and whether it is a sliver: its own errors tilt that
    // any way, so it is held to lie by the face.
    let lies = |t: &[Vec3; 3]| -> Option<(Vec3, bool)> {
        let across = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let long = [(0, 1), (1, 2), (2, 0)].map(|(i, j)| norm(sub(t[i], t[j])));
        let long = long[0].max(long[1]).max(long[2]);
        (norm(across) > 0.).then(|| {
            let sliver = norm(across) < (10. * surface_error + 1e-6) * long;
            (unit(across), sliver)
        })
    };
    for s in &mut ends {
        for t in triangles {
            let Some((m, false)) = lies(t) else { continue };
            let on = dot(m, t[0]);
            if dot(m, s.out) >= 0.
                && !s
                    .sides
                    .iter()
                    .fold(vec![*t], |of, &(n, c)| clip(of, n, c))
                    .is_empty()
            {
                s.on.push((m, on));
            }
        }
    }
    for t in triangles {
        let low: Vec3 = std::array::from_fn(|i| t.iter().map(|p| p[i]).fold(f64::MAX, f64::min));
        let high: Vec3 = std::array::from_fn(|i| t.iter().map(|p| p[i]).fold(f64::MIN, f64::max));
        let Some((m, sliver)) = lies(t) else {
            obstacles.push(*t);
            continue;
        };
        let mut left = vec![*t];
        for s in &strips {
            if (0..3).any(|i| low[i] > s.hi[i] || high[i] < s.lo[i])
                || !sliver && dot(m, s.n).abs() < 0.5
            {
                continue;
            }
            let m = scale(m, dot(m, s.n).signum());
            // Where a face that has turned from n to m by here lies.
            let level = if sliver && !s.planar {
                // (To the end of the strip, as the face bends.)
                add(s.n, scale(s.f, -s.bend * s.u / 2.))
            } else if s.planar {
                if t.iter().any(|p| dot(sub(*p, s.e), s.n).abs() > gap) {
                    continue;
                }
                s.n
            } else {
                let turned = dot(m, s.f).atan2(dot(m, s.n));
                add(s.n, scale(s.f, (turned / 2.).tan()))
            };
            let near = gap + s.off;
            let (at, on) = (dot(s.f, s.e), dot(level, s.e));
            let sides = [
                s.planes[0],
                s.planes[1],
                (scale(s.f, -1.), -(at + s.u)),
                // (The edge itself lies up to its error off the chord.)
                (s.f, at - if straight { gap } else { 2. * gap }),
                (level, on - near),
                (scale(level, -1.), -(on + near)),
            ];
            let mut rest = vec![];
            for p in left {
                // Split only where the strip takes some of it, however thin it
                // is itself: more than a touch along a side.
                let inside = sides.iter().fold(vec![p], |of, &(n, c)| clip(of, n, c));
                if inside.iter().map(area).sum::<f64>() <= 1e-12 {
                    rest.push(p);
                    continue;
                }
                let mut inside = vec![p];
                for (n, c) in sides {
                    let out = clip(inside.clone(), scale(n, -1.), -c);
                    rest.extend(out.into_iter().filter(|q| !flat(q)));
                    inside = clip(inside, n, c);
                }
            }
            left = rest;
        }
        for s in &ends {
            let within =
                |of: &[Vec3; 3]| s.sides.iter().fold(vec![*of], |of, &(n, c)| clip(of, n, c));
            let taken: Vec<[Vec3; 3]> = left.iter().flat_map(within).collect();
            if taken.is_empty() {
                continue;
            }
            // (Which way a sliver faces its own errors may turn; one that lies by
            // such a face is of it, and any other as narrow as it is.)
            let by = |&(m, on): &(Vec3, f64)| t.iter().all(|p| (dot(m, *p) - on).abs() <= s.near);
            let of = |k: usize| {
                let mut points = taken.iter().flatten();
                (sliver || dot(m, s.n[k]) > 0.5)
                    && points.all(|p| {
                        let deep = ribbon.depth(k, *p, s.point);
                        deep.is_some_and(|d| d.abs() <= s.of[k])
                    })
            };
            if dot(m, s.out) < 0. && !(sliver && s.on.iter().any(by)) && !of(0) && !of(1) {
                continue;
            }
            let mut rest = vec![];
            for p in left {
                let mut inside = vec![p];
                for &(n, c) in &s.sides {
                    let out = clip(inside.clone(), scale(n, -1.), -c);
                    rest.extend(out.into_iter().filter(|q| !flat(q)));
                    inside = clip(inside, n, c);
                }
            }
            left = rest;
        }
        obstacles.extend(left);
    }
    for ([p, q], planar) in &made {
        let arc = |s: &Section| -> Vec<Vec3> {
            let [a1, a2] = around(s, *planar, rho_v).unwrap_or([std::f64::consts::PI; 2]);
            (0..=n)
                .map(|i| {
                    let a = a1 + (a2 - a1) * i as f64 / n as f64;
                    add(s.centre, scale(s.toward(a), rho_v))
                })
                .collect()
        };
        let (x, y) = (arc(p), arc(q));
        for i in 0..n {
            obstacles.push([x[i], x[i + 1], y[i + 1]]);
            obstacles.push([x[i], y[i + 1], y[i]]);
        }
    }
    let tips = sections
        .iter()
        .zip(&points)
        .map(|(s, p)| match s {
            Ok(s) => sub(s.centre, [0., 0., r]),
            Err(_) => *p,
        })
        .collect();
    Ok(BallBreak {
        tips,
        steps,
        closed,
        obstacles,
    })
}

/// A vertical edge's break with the cutter's side: where its axis starts and
/// ends, by how far off the faces that is, the farthest first, and the part
/// without the corner the flat takes off.
pub(super) struct SideBreak {
    pub passes: [[[f64; 2]; 2]; 4],
    pub bottom: f64,
    pub top: f64,
    pub obstacles: Vec<[Vec3; 3]>,
}

/// The flat break of a vertical edge with a cutter of radius `r` (Err: the
/// reason it is skipped). `margin` is what the proof grows the flutes by,
/// `beside` how far off the faces the tool best comes down, and `band` the slack.
#[allow(clippy::too_many_arguments)]
pub(super) fn side_break(
    edge: &DeburrEdge,
    r: f64,
    width: Option<f64>,
    radius: Option<f64>,
    climb: bool,
    triangles: &[[Vec3; 3]],
    surface_error: f64,
    [margin, beside]: [f64; 2],
    band: f64,
) -> Result<SideBreak, &'static str> {
    let (e0, e1) = (edge.points[0], *edge.points.last().unwrap());
    let (bottom, top) = (e0[2].min(e1[2]), e0[2].max(e1[2]));
    let [n1, n2] = edge.normals;
    let sum = add(n1, n2);
    if !edge.straight || top <= bottom || norm(sum) < 1e-9 {
        return Err(DOWN);
    }
    if n1[2].abs() > 1e-6 || n2[2].abs() > 1e-6 {
        return Err(DOWN);
    }
    let b = unit([sum[0], sum[1], 0.]);
    let cos_g = dot(b, n1).clamp(-1., 1.);
    let sin_g = (1. - cos_g * cos_g).sqrt();
    if sin_g < 1e-6 || cos_g < 1e-6 {
        return Err(SIZE);
    }
    let h = match (width, radius) {
        (Some(leg), None) => leg * sin_g,
        (None, Some(rho)) => rho / cos_g - rho,
        _ => return Err(SIZE),
    };
    if !(h > 0. && h < r) {
        return Err(SIZE);
    }
    // Climb with M3: the part on the right of the travel.
    let along = if climb { [b[1], -b[0]] } else { [-b[1], b[0]] };
    // It comes down, and goes up, clear of the face there: by what the stock's
    // grid can tell, or where there is no room for that by less.
    let off = [1., 0.5, 0.25, 0.1].map(|part| {
        let clear = r + margin.max(part * beside) + 2. * band;
        (clear - (r - h) * cos_g) / sin_g
    });
    let at =
        |t: f64| -> [f64; 2] { std::array::from_fn(|k| e0[k] + (r - h) * b[k] + t * along[k]) };
    // What the flat takes off, set back by the margins: the wedge between the
    // two faces and a plane `deep` behind the edge. Only the faces themselves
    // are taken out of the proof there, with what ends the edge above and
    // below it; any other wall inside the wedge (the back of a thin one) stays.
    let deep = h + margin + band;
    let gap = surface_error + 1e-9;
    // A face that curves away from its plane at the edge does so by less.
    let near = |k: usize| {
        if edge.planar[k] {
            gap
        } else {
            gap + 0.1 * deep / sin_g
        }
    };
    let mut obstacles = Vec::with_capacity(triangles.len() + 2);
    for t in triangles {
        let mut inside = vec![*t];
        for (n, c) in [
            (n1, dot(n1, e0) + gap),
            (n2, dot(n2, e0) + gap),
            (scale(b, -1.), deep - dot(b, e0)),
            ([0., 0., -1.], gap - bottom),
        ] {
            let mut rest = vec![];
            for p in inside {
                obstacles.extend(clip_half(p, n, c));
                rest.extend(clip_half(p, scale(n, -1.), -c));
            }
            inside = rest;
        }
        // What ends the edge, level or sloping: a face through its end.
        let across = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let ends = norm(across) > 0.
            && [top, bottom].iter().any(|z| {
                let to = sub([e0[0], e0[1], *z], t[0]);
                across[2].abs() > 1e-6 * norm(across) && dot(unit(across), to).abs() <= gap
            });
        for p in inside {
            if ends || p.iter().all(|q| q[2] >= top - gap) {
                continue;
            }
            for q in clip_half(p, scale(n1, -1.), near(0) - dot(n1, e0)) {
                obstacles.extend(clip_half(q, scale(n2, -1.), near(1) - dot(n2, e0)));
            }
        }
    }
    let side = |s: f64, z: f64| -> Vec3 {
        [
            e0[0] - deep * b[0] + s * deep * cos_g / sin_g * along[0],
            e0[1] - deep * b[1] + s * deep * cos_g / sin_g * along[1],
            z,
        ]
    };
    let flat = [
        side(-1., bottom),
        side(1., bottom),
        side(1., top),
        side(-1., top),
    ];
    obstacles.push([flat[0], flat[1], flat[2]]);
    obstacles.push([flat[0], flat[2], flat[3]]);
    Ok(SideBreak {
        passes: off.map(|t| [at(-t), at(t)]),
        bottom,
        top,
        obstacles,
    })
}

/// "cut", "partly cut" or "skipped" from the cut length.
pub(super) fn status(cut: f64, total: f64, tolerance: f64) -> &'static str {
    if cut >= total - tolerance {
        "cut"
    } else if cut <= tolerance {
        "skipped"
    } else {
        "partly cut"
    }
}

/// XY distance from `q` to a path piece (a line or an XY arc).
fn piece_distance(q: [f64; 2], curve: &Curve) -> f64 {
    let xy = |p: Vec3| [p[0], p[1]];
    match *curve {
        Curve::Arc {
            start,
            end,
            center,
            sweep_rad,
            ..
        } => stroke_distance(
            q,
            &Stroke {
                a: xy(start),
                b: xy(end),
                arc: Some((xy(center), sweep_rad)),
            },
        ),
        Curve::Line { start, end } | Curve::Helix { start, end, .. } => {
            stroke_distance(q, &Stroke::line(xy(start), xy(end)))
        }
    }
}

/// The point at arc length `at` along a polyline.
fn point_at(points: &[Vec3], at: f64) -> Vec3 {
    let mut left = at;
    for w in points.windows(2) {
        let l = norm(sub(w[1], w[0]));
        if left <= l && l > 0. {
            return add(w[0], scale(sub(w[1], w[0]), left / l));
        }
        left -= l;
    }
    *points.last().unwrap()
}

/// A horizontal edge on a level's boundary, from that level's pieces: each
/// sample of the edge (every 0.1 mm, at least 16) takes the status of the
/// nearest path piece of the level (the path runs on the boundary's
/// outward offset, so the nearest piece is the one cutting there).
pub(super) fn account_level(
    edge: &DeburrEdge,
    total: f64,
    level: usize,
    record: &[(usize, Curve, Option<&'static str>)],
) -> DeburrEdgeReport {
    let pieces: Vec<_> = record.iter().filter(|r| r.0 == level).collect();
    let n = ((total / 0.1).ceil() as usize).max(16);
    let (mut cut, mut reasons) = (0usize, vec![]);
    for i in 0..n {
        let q = point_at(&edge.points, (i as f64 + 0.5) / n as f64 * total);
        let q = [q[0], q[1]];
        let nearest = pieces
            .iter()
            .min_by(|a, b| piece_distance(q, &a.1).total_cmp(&piece_distance(q, &b.1)));
        match nearest.map(|p| p.2) {
            Some(None) => cut += 1,
            Some(Some(reason)) => {
                if !reasons.contains(&reason) {
                    reasons.push(reason);
                }
            }
            None => {
                if !reasons.contains(&UNPROVEN) {
                    reasons.push(UNPROVEN);
                }
            }
        }
    }
    DeburrEdgeReport {
        id: edge.id.clone(),
        kind: edge.kind.clone(),
        length_mm: total,
        status: if cut == n {
            "cut"
        } else if cut == 0 {
            "skipped"
        } else {
            "partly cut"
        },
        cut_length_mm: total * cut as f64 / n as f64,
        reasons,
    }
}
