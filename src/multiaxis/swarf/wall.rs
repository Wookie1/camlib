//! The wall as rulings: from two guide curves, or found on a face of the
//! part, which is refused if it is not ruled (`docs/multi-axis.md` 8.6).
use super::{SwarfGuide, SwarfPairing, along, cross, dot, lerp, norm, sub, unit};
use crate::{
    motion::{Curve, PreparedCurve, Vec3},
    stock::CancelSignal,
    surface::{SurfaceMesh, segment_triangle_sq},
};
use std::{collections::BTreeMap, ops::Range};

/// Numeric safety: points nearer than this are one point.
const SAME_MM: f64 = 1e-9;

/// A ruled wall: the rulings from foot to head, in order along it. Between
/// two of them it is the straight mixture of both.
#[derive(Clone, Debug)]
pub(super) struct Wall {
    pub rulings: Vec<[Vec3; 2]>,
    /// The tool's side, seen from the heads along the way the rulings run:
    /// 1 the left, -1 the right.
    pub side: f64,
    /// The wall that was asked for is within this of the one the rulings
    /// make.
    pub error_mm: f64,
    /// Of that, how far a face of the part is from a ruled surface.
    pub ruled_error_mm: f64,
}

/// How finely a wall is cut into rulings.
#[derive(Clone, Copy, Debug)]
pub(super) struct Fineness {
    /// A guide may leave its chords by this.
    pub chord_mm: f64,
    /// An arc of a guide turns by at most this between rulings.
    pub turn_rad: f64,
}

pub(super) fn up_of(ruling: &[Vec3; 2]) -> Vec3 {
    let d = sub(ruling[1], ruling[0]);
    unit(d).unwrap_or(d)
}

// Guide curves.

enum Piece {
    Line([Vec3; 2]),
    Curve(Box<PreparedCurve>),
}
impl Piece {
    fn at(&self, t: f64) -> Result<Vec3, String> {
        match self {
            Self::Line([a, _]) if t <= 0. => Ok(*a),
            Self::Line([_, b]) if t >= 1. => Ok(*b),
            Self::Line([a, b]) => Ok(lerp(*a, *b, t)),
            Self::Curve(c) => c.position(t.clamp(0., 1.)),
        }
    }
    fn length(&self) -> f64 {
        match self {
            Self::Line([a, b]) => norm(sub(*b, *a)),
            Self::Curve(c) => c.length_mm(),
        }
    }
    /// Into how many parts a stretch of it is cut.
    fn parts(&self, share: f64, fine: &Fineness) -> f64 {
        match self {
            Self::Line(_) => 1.,
            Self::Curve(c) => {
                let turn = match c.curve() {
                    Curve::Line { .. } => 0.,
                    Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. } => {
                        sweep_rad.abs()
                    }
                };
                (c.chord_error(share) / fine.chord_mm)
                    .sqrt()
                    .max(turn * share / fine.turn_rad)
                    .ceil()
                    .max(1.)
            }
        }
    }
    fn error(&self, share: f64) -> f64 {
        match self {
            Self::Line(_) => 0.,
            Self::Curve(c) => c.chord_error(share),
        }
    }
}

struct Rail {
    pieces: Vec<Piece>,
    /// The parameter where each piece begins, and 1.
    ends: Vec<f64>,
    error_mm: f64,
}
impl Rail {
    fn of(
        guide: &SwarfGuide,
        pairing: SwarfPairing,
        tolerance_mm: f64,
        name: &str,
    ) -> Result<Self, String> {
        let (pieces, error_mm) = match guide {
            SwarfGuide::Points {
                points_mm,
                error_mm,
            } => {
                if points_mm.len() < 2
                    || points_mm
                        .iter()
                        .flatten()
                        .any(|v| !v.is_finite() || v.abs() > 1e6)
                {
                    return Err(format!(
                        "the {name} guide needs at least two finite points within ±1e6 mm"
                    ));
                }
                if !error_mm.is_finite() || !(0. ..=0.1).contains(error_mm) {
                    return Err(format!(
                        "the {name} guide's error_mm {error_mm} must be in 0..=0.1 mm; give more points"
                    ));
                }
                (
                    points_mm
                        .windows(2)
                        .map(|w| Piece::Line([w[0], w[1]]))
                        .collect::<Vec<_>>(),
                    *error_mm,
                )
            }
            SwarfGuide::Curves { curves } => {
                let mut pieces = vec![];
                let mut last: Option<Vec3> = None;
                // Tolerated gaps, and arcs whose ends are off their circles.
                let mut slack = 0f64;
                for (i, curve) in curves.iter().enumerate() {
                    let gap = last.map_or(0., |end| norm(sub(curve.start(), end)));
                    if gap > tolerance_mm {
                        return Err(format!(
                            "the {name} guide has a gap of {gap:.6} mm before curve {i}; each curve starts where the one before it ends"
                        ));
                    }
                    let arc = !matches!(curve, Curve::Line { .. });
                    slack = slack.max(gap + if arc { tolerance_mm } else { 0. });
                    last = Some(curve.end());
                    pieces.push(Piece::Curve(Box::new(
                        curve
                            .prepare(tolerance_mm)
                            .map_err(|e| format!("the {name} guide's curve {i}: {e}"))?,
                    )));
                }
                (pieces, slack)
            }
        };
        if pieces.is_empty() {
            return Err(format!("the {name} guide is empty"));
        }
        let total: f64 = pieces.iter().map(Piece::length).sum();
        let mut ends = vec![0.];
        let mut sum = 0.;
        for (i, piece) in pieces.iter().enumerate() {
            sum += piece.length();
            ends.push(match pairing {
                SwarfPairing::Segments => (i + 1) as f64 / pieces.len() as f64,
                // A guide that is one point is there for the whole way.
                SwarfPairing::Length if total <= SAME_MM => (i + 1) as f64 / pieces.len() as f64,
                SwarfPairing::Length => sum / total,
            });
        }
        if let Some(end) = ends.last_mut() {
            *end = 1.;
        }
        Ok(Self {
            pieces,
            ends,
            error_mm,
        })
    }
    /// The piece that holds a stretch between two breaks, and its shares.
    fn stretch(&self, from: f64, to: f64) -> (&Piece, [f64; 2]) {
        let middle = (from + to) / 2.;
        let i = self
            .ends
            .partition_point(|&end| end <= middle)
            .clamp(1, self.pieces.len())
            - 1;
        let (a, b) = (self.ends[i], self.ends[i + 1]);
        (
            &self.pieces[i],
            [from, to].map(|u| ((u - a) / (b - a)).clamp(0., 1.)),
        )
    }
}

/// Every value of two rising lists, once.
fn merged(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut all: Vec<f64> = a.iter().chain(b).copied().collect();
    all.sort_by(f64::total_cmp);
    all.dedup_by(|x, y| *x - *y <= 1e-12);
    if let Some(last) = all.last_mut() {
        *last = 1.;
    }
    all
}

pub(super) fn from_guides(
    foot: &SwarfGuide,
    head: &SwarfGuide,
    pairing: SwarfPairing,
    side: f64,
    fine: &Fineness,
    tolerance_mm: f64,
) -> Result<Wall, String> {
    let foot = Rail::of(foot, pairing, tolerance_mm, "foot")?;
    let head = Rail::of(head, pairing, tolerance_mm, "head")?;
    if pairing == SwarfPairing::Segments && foot.pieces.len() != head.pieces.len() {
        return Err(format!(
            "the foot guide has {} segments and the head guide {}: pairing segment by segment needs as many on both; pair them by length, or split the guides where the rulings go",
            foot.pieces.len(),
            head.pieces.len()
        ));
    }
    let mut rulings = vec![];
    let mut chord = 0f64;
    let breaks = merged(&foot.ends, &head.ends);
    for w in breaks.windows(2) {
        let ((f, fs), (h, hs)) = (foot.stretch(w[0], w[1]), head.stretch(w[0], w[1]));
        let parts = f
            .parts(fs[1] - fs[0], fine)
            .max(h.parts(hs[1] - hs[0], fine));
        chord = chord
            .max(f.error((fs[1] - fs[0]) / parts))
            .max(h.error((hs[1] - hs[0]) / parts));
        let parts = parts as usize;
        for k in 0..=parts {
            if k == 0 && !rulings.is_empty() {
                continue;
            }
            let at = |s: [f64; 2]| {
                if k == parts {
                    s[1]
                } else {
                    s[0] + (s[1] - s[0]) * k as f64 / parts as f64
                }
            };
            rulings.push([f.at(at(fs))?, h.at(at(hs))?]);
        }
    }
    Ok(Wall {
        rulings,
        side,
        // A point of the wall is a mixture of one point of each guide.
        error_mm: chord + foot.error_mm.max(head.error_mm),
        ruled_error_mm: 0.,
    })
}

// The nearest point of a wall.

#[derive(Clone, Copy, Debug)]
pub(super) struct Foot {
    pub patch: usize,
    /// The share of the way from the patch's first ruling to its second.
    pub s: f64,
    pub point: Vec3,
    pub distance: f64,
}

fn mixture(patch: &[[Vec3; 2]], s: f64, v: f64) -> Vec3 {
    lerp(
        lerp(patch[0][0], patch[1][0], s),
        lerp(patch[0][1], patch[1][1], s),
        v,
    )
}

/// The place of a patch, continued past its edges, nearest `x`: Gauss-Newton
/// on a bilinear patch, whose twist is small against its sides.
fn project(patch: &[[Vec3; 2]], x: Vec3) -> [f64; 2] {
    let (mut s, mut v) = (0.5, 0.5);
    for _ in 0..12 {
        let r = sub(x, mixture(patch, s, v));
        let ds = lerp(
            sub(patch[1][0], patch[0][0]),
            sub(patch[1][1], patch[0][1]),
            v,
        );
        let dv = lerp(up_side(patch, 0), up_side(patch, 1), s);
        let (a, b, c) = (dot(ds, ds), dot(ds, dv), dot(dv, dv));
        let (p, q) = (dot(ds, r), dot(dv, r));
        let det = a * c - b * b;
        if det <= 1e-18 * a.max(1e-18) * c {
            // No width here: only the ruling's own share is decided.
            v += q / c.max(1e-300);
            break;
        }
        let (es, ev) = ((c * p - b * q) / det, (a * q - b * p) / det);
        s += es;
        v += ev;
        if !s.is_finite() || !v.is_finite() || (es.abs() < 1e-14 && ev.abs() < 1e-14) {
            break;
        }
    }
    [s, v]
}
fn up_side(patch: &[[Vec3; 2]], i: usize) -> Vec3 {
    sub(patch[i][1], patch[i][0])
}
fn on_segment(a: Vec3, b: Vec3, x: Vec3) -> f64 {
    let d = sub(b, a);
    (dot(sub(x, a), d) / dot(d, d).max(1e-300)).clamp(0., 1.)
}

/// The nearest point to `x` of the patches `range` of a wall.
pub(super) fn nearest(rulings: &[[Vec3; 2]], range: Range<usize>, x: Vec3) -> Option<Foot> {
    let mut best: Option<Foot> = None;
    for i in range {
        let patch = &rulings[i..i + 2];
        let middle = mixture(patch, 0.5, 0.5);
        let reach = patch
            .iter()
            .flatten()
            .fold(0f64, |m, &p| m.max(norm(sub(p, middle))));
        if best.is_some_and(|b| norm(sub(x, middle)) - reach >= b.distance) {
            continue;
        }
        let mut try_at = |s: f64, v: f64| {
            let point = mixture(patch, s, v);
            let distance = norm(sub(x, point));
            if best.is_none_or(|b| distance < b.distance) {
                best = Some(Foot {
                    patch: i,
                    s,
                    point,
                    distance,
                });
            }
        };
        let [s, v] = project(patch, x);
        if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&v) {
            try_at(s, v);
        }
        for end in [0, 1] {
            let share = end as f64;
            try_at(share, on_segment(patch[end][0], patch[end][1], x));
            try_at(on_segment(patch[0][end], patch[1][end], x), share);
        }
    }
    best
}

// Faces of the part.

/// A polyline by its share of length.
struct Line {
    points: Vec<Vec3>,
    at: Vec<f64>,
}
impl Line {
    fn new(points: Vec<Vec3>) -> Result<Self, String> {
        let mut at = vec![0.];
        let mut sum = 0.;
        for w in points.windows(2) {
            sum += norm(sub(w[1], w[0]));
            at.push(sum);
        }
        if sum <= SAME_MM {
            return Err("an edge of the face is a point; a wall needs a foot and a head with length: give it by two guide curves".into());
        }
        for v in &mut at {
            *v /= sum;
        }
        if let Some(last) = at.last_mut() {
            *last = 1.;
        }
        Ok(Self { points, at })
    }
    fn point(&self, u: f64) -> Vec3 {
        let i = self
            .at
            .partition_point(|&a| a <= u)
            .clamp(1, self.at.len() - 1)
            - 1;
        let (a, b) = (self.at[i], self.at[i + 1]);
        lerp(
            self.points[i],
            self.points[i + 1],
            ((u - a) / (b - a)).clamp(0., 1.),
        )
    }
}

/// Triangles in boxes, for the distance to the nearest.
struct Facets<'a> {
    triangles: &'a [[Vec3; 3]],
    order: Vec<usize>,
    boxes: Vec<FacetBox>,
}
struct FacetBox {
    min: Vec3,
    max: Vec3,
    range: Range<usize>,
    children: Option<[usize; 2]>,
}
impl<'a> Facets<'a> {
    fn new(triangles: &'a [[Vec3; 3]]) -> Self {
        let mut facets = Self {
            triangles,
            order: (0..triangles.len()).collect(),
            boxes: vec![],
        };
        facets.build(0..triangles.len());
        facets
    }
    /// The box of a range, its children before it: the last is the root.
    fn build(&mut self, range: Range<usize>) -> usize {
        let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for &t in &self.order[range.clone()] {
            for p in &self.triangles[t] {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
            }
        }
        let children = (range.len() > 4).then(|| {
            let widest = (0..3)
                .max_by(|&a, &b| (max[a] - min[a]).total_cmp(&(max[b] - min[b])))
                .unwrap_or(0);
            let triangles = self.triangles;
            let middle = |t: usize| triangles[t].iter().map(|p| p[widest]).sum::<f64>();
            self.order[range.clone()].sort_by(|&a, &b| middle(a).total_cmp(&middle(b)));
            let half = range.start + range.len() / 2;
            [self.build(range.start..half), self.build(half..range.end)]
        });
        self.boxes.push(FacetBox {
            min,
            max,
            range,
            children,
        });
        self.boxes.len() - 1
    }
    fn distance_sq(&self, x: Vec3) -> f64 {
        let away = |b: &FacetBox| {
            (0..3)
                .map(|k| (b.min[k] - x[k]).max(x[k] - b.max[k]).max(0.).powi(2))
                .sum::<f64>()
        };
        let mut best = f64::INFINITY;
        let mut stack = vec![self.boxes.len() - 1];
        while let Some(i) = stack.pop() {
            let b = &self.boxes[i];
            if away(b) >= best {
                continue;
            }
            if let Some([l, r]) = b.children {
                let left_first = away(&self.boxes[l]) <= away(&self.boxes[r]);
                stack.extend(if left_first { [r, l] } else { [l, r] });
                continue;
            }
            for &t in &self.order[b.range.clone()] {
                best = best.min(segment_triangle_sq(x, x, self.triangles[t]));
            }
        }
        best
    }
}

/// The foot and head edges of a face, both along the wall with the material
/// behind and the heads up, and whether they close.
fn edges(
    triangles: &[[Vec3; 3]],
    up: Vec3,
    ruled_tolerance_mm: f64,
) -> Result<(Vec<Vec3>, Vec<Vec3>, bool), String> {
    // -0 and 0 are one coordinate.
    let key = |p: Vec3| p.map(|v| (v + 0.).to_bits());
    let mut ids: BTreeMap<[u64; 3], usize> = BTreeMap::new();
    let mut points: Vec<Vec3> = vec![];
    let mut sides: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for t in triangles {
        let id = t.map(|p| {
            *ids.entry(key(p)).or_insert_with(|| {
                points.push(p);
                points.len() - 1
            })
        });
        for k in 0..3 {
            *sides.entry((id[k], id[(k + 1) % 3])).or_default() += 1;
        }
    }
    let mut next: BTreeMap<usize, usize> = BTreeMap::new();
    for (&(a, b), &count) in &sides {
        if count > 1 {
            return Err("the face's triangles do not all face the same way, or overlap; give the triangles of one face with their normals out of the material".into());
        }
        if !sides.contains_key(&(b, a)) && next.insert(a, b).is_some() {
            return Err(
                "the face touches itself at a point; give the triangles of one face".into(),
            );
        }
    }
    let mut loops: Vec<Vec<Vec3>> = vec![];
    while let Some((&start, _)) = next.iter().next() {
        let mut points_of = vec![];
        let mut at = start;
        while let Some(to) = next.remove(&at) {
            points_of.push(points[at]);
            at = to;
        }
        if at != start {
            return Err("the face's edge does not close; give the triangles of one face".into());
        }
        loops.push(points_of);
    }
    let height = |l: &[Vec3]| l.iter().map(|&p| dot(p, up)).sum::<f64>() / l.len() as f64;
    match loops.len() {
        // Seen from outside the material the edge runs with the face on its
        // left: along the foot forward, along the head back.
        2 => {
            let (a, b) = (loops.swap_remove(0), loops.swap_remove(0));
            let (mut foot, mut head) = if height(&a) <= height(&b) {
                (a, b)
            } else {
                (b, a)
            };
            head.reverse();
            foot.push(foot[0]);
            head.push(head[0]);
            Ok((foot, head, true))
        }
        1 => {
            let edge = loops.swap_remove(0);
            let n = edge.len();
            let turn = |i: usize| {
                let (a, b) = (
                    sub(edge[i], edge[(i + n - 1) % n]),
                    sub(edge[(i + 1) % n], edge[i]),
                );
                metallic::atan2(norm(cross(a, b)), dot(a, b))
            };
            let mut corners: Vec<(f64, usize)> = (0..n).map(|i| (turn(i), i)).collect();
            corners.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
            corners.truncate(4);
            // A corner of less than 20 degrees is not one of the four of a
            // wall's edge: it cannot be told from the bend of a coarse mesh.
            if corners.len() < 4 || corners[3].0 < 20f64.to_radians() {
                return Err("the face does not have four corners, so its rulings cannot be found: a wall runs between a foot and a head edge from one end ruling to the other; give it by two guide curves".into());
            }
            let mut at: Vec<usize> = corners.iter().map(|c| c.1).collect();
            at.sort_unstable();
            let side = |k: usize| -> Vec<Vec3> {
                let (from, to) = (at[k % 4], at[(k + 1) % 4]);
                let count = (to + n - from) % n;
                (0..=count).map(|j| edge[(from + j) % n]).collect()
            };
            let rise = |s: &[Vec3]| dot(sub(s[s.len() - 1], s[0]), up);
            let sides: [Vec<Vec3>; 4] = std::array::from_fn(side);
            let rises = sides.each_ref().map(|s| rise(s));
            // The two end rulings are the opposite pair that runs up and
            // down.
            let first = if (rises[0] - rises[2]).abs() >= (rises[1] - rises[3]).abs() {
                0
            } else {
                1
            };
            let (go_up, go_down) = if rises[first] >= rises[first + 2] {
                (first, first + 2)
            } else {
                (first + 2, first)
            };
            if rises[go_up] <= 0. || rises[go_down] >= 0. {
                return Err("the face's end edges do not run up toward the spindle, so its foot and head cannot be told apart; give up the way the tool stands, or the wall by two guide curves".into());
            }
            for k in [go_up, go_down] {
                let s = &sides[k];
                let bent = s.iter().fold(0f64, |m, &p| {
                    let (a, b) = (s[0], s[s.len() - 1]);
                    m.max(norm(sub(p, lerp(a, b, on_segment(a, b, p)))))
                });
                if bent > ruled_tolerance_mm {
                    return Err(format!(
                        "the face is not ruled: its end edge is {bent:.4} mm from straight, and ruled_tolerance_mm allows {ruled_tolerance_mm}; cut it with the tip of a ball or bull-nose cutter, or raise the tolerance"
                    ));
                }
            }
            let foot = sides[(go_up + 3) % 4].clone();
            let mut head = sides[(go_up + 1) % 4].clone();
            head.reverse();
            Ok((foot, head, false))
        }
        count => Err(format!(
            "the face has {count} edges round it; a wall has one, or two if it closes on itself: a face with an opening is given by two guide curves"
        )),
    }
}

/// The rulings that join two edges at the given pairs of shares, with one
/// at every corner of either.
fn joined(foot: &Line, head: &Line, pairs: &[[f64; 2]], head_start: f64) -> Vec<[Vec3; 2]> {
    let head_at = |b: f64| {
        let u = b + head_start;
        head.point(if u > 1. { u - 1. } else { u })
    };
    let mut rulings = vec![];
    for w in pairs.windows(2) {
        let ([a0, b0], [a1, b1]) = (w[0], w[1]);
        let (da, db) = (a1 - a0, b1 - b0);
        let mut shares = vec![0.];
        if da > 1e-12 {
            let inside = foot.at.iter().filter(|&&a| a > a0 && a < a1);
            shares.extend(inside.map(|a| (a - a0) / da));
        }
        if db > 1e-12 {
            for lap in [0., 1.] {
                let own = head.at.iter().map(|a| a - head_start + lap);
                shares.extend(own.filter(|&b| b > b0 && b < b1).map(|b| (b - b0) / db));
            }
        }
        shares.sort_by(f64::total_cmp);
        rulings.extend(
            shares
                .iter()
                .map(|s| [foot.point(a0 + s * da), head_at(b0 + s * db)]),
        );
    }
    if let Some([a, b]) = pairs.last() {
        rulings.push([foot.point(*a), head_at(*b)]);
    }
    distinct(rulings)
}

/// Rulings without repeats.
pub(super) fn distinct(rulings: Vec<[Vec3; 2]>) -> Vec<[Vec3; 2]> {
    let mut out: Vec<[Vec3; 2]> = vec![];
    for r in rulings {
        let same = |had: &[Vec3; 2]| {
            norm(sub(had[0], r[0])) <= SAME_MM && norm(sub(had[1], r[1])) <= SAME_MM
        };
        if !out.last().is_some_and(same) {
            out.push(r);
        }
    }
    out
}

/// The part of a polygon on one side of a plane, and the rest.
fn cut(polygon: &[Vec3], at: Vec3, normal: Vec3) -> [Vec<Vec3>; 2] {
    let mut out = [vec![], vec![]];
    let side = |p: Vec3| dot(sub(p, at), normal);
    for (i, &p) in polygon.iter().enumerate() {
        let q = polygon[(i + 1) % polygon.len()];
        let (a, b) = (side(p), side(q));
        if a <= 0. {
            out[0].push(p);
        }
        if a >= 0. {
            out[1].push(p);
        }
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            let x = lerp(p, q, a / (a - b));
            out[0].push(x);
            out[1].push(x);
        }
    }
    out
}

/// How far a face is from the wall its rulings make, certified: the largest
/// distance of any of its points, and near which.
///
/// Each triangle is cut along the rulings it crosses, and along their height
/// until the wall's twist does not matter. A piece whose corners `X_k` lie
/// nearest the places `(s_k, v_k)` of one patch has every point `Σ w_k X_k`
/// within `max |X_k - W(s_k, v_k)| + Δs Δv |T| / 4` of the patch, `T` its
/// twist: `Σ w_k W(s_k, v_k)` and `W(Σ w_k s_k, Σ w_k v_k)` differ by
/// `T` times a covariance. A place past the patch's edge is off the wall by
/// as much more as it is past it.
fn ruled_error(
    triangles: &[[Vec3; 3]],
    rulings: &[[Vec3; 2]],
    closed: bool,
    resolution_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<(f64, Vec3), String> {
    let count = rulings.len() - 1;
    let mut worst = (0f64, rulings[0][0]);
    // The plane that holds a ruling and stands square to the way along the
    // wall there.
    let plane = |j: usize| {
        let before = if j > 0 {
            j - 1
        } else if closed {
            count - 1
        } else {
            0
        };
        let after = if j < count {
            j + 1
        } else if closed {
            1
        } else {
            count
        };
        let way = |i: usize| lerp(rulings[i][0], rulings[i][1], 0.5);
        let up = up_of(&rulings[j]);
        let d = sub(way(after), way(before));
        (way(j), along(d, up, -dot(d, up)))
    };
    for (i, t) in triangles.iter().enumerate() {
        if i % 256 == 0 && cancel.is_cancelled() {
            return Err("ruled face check cancelled".into());
        }
        let mut found = vec![];
        for x in t
            .iter()
            .copied()
            .chain([std::array::from_fn(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.)])
        {
            if let Some(foot) = nearest(rulings, 0..count, x) {
                found.push(foot.patch);
            }
        }
        let (Some(&low), Some(&high)) = (found.iter().min(), found.iter().max()) else {
            continue;
        };
        // Round a closed wall the shorter way.
        let (low, high) = if closed && high - low > count / 2 {
            let late = found.iter().copied().filter(|&p| p > count / 2).min();
            let early = found.iter().copied().filter(|&p| p <= count / 2).max();
            (late.unwrap_or(low), early.unwrap_or(high) + count)
        } else {
            (low, high)
        };
        let mut rest: Vec<Vec3> = t.to_vec();
        for j in low..=high {
            let own = if j == high {
                std::mem::take(&mut rest)
            } else {
                let (at, way) = plane((j + 1) % count);
                let [behind, ahead] = cut(&rest, at, way);
                rest = ahead;
                behind
            };
            piece_error(
                &own,
                &rulings[j % count..j % count + 2],
                resolution_mm,
                &mut worst,
            );
        }
    }
    Ok(worst)
}
fn piece_error(polygon: &[Vec3], patch: &[[Vec3; 2]], resolution_mm: f64, worst: &mut (f64, Vec3)) {
    let twist = sub(up_side(patch, 1), up_side(patch, 0));
    let slabs = (norm(twist) / (4. * resolution_mm)).ceil().clamp(1., 1024.) as usize;
    let middle = [
        lerp(patch[0][0], patch[1][0], 0.5),
        lerp(patch[0][1], patch[1][1], 0.5),
    ];
    let up = up_of(&middle);
    let mut rest = polygon.to_vec();
    for k in 1..=slabs {
        let own = if k == slabs {
            std::mem::take(&mut rest)
        } else {
            let at = lerp(middle[0], middle[1], k as f64 / slabs as f64);
            let [below, above] = cut(&rest, at, up);
            rest = above;
            below
        };
        if own.is_empty() {
            continue;
        }
        let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut far = (0f64, own[0]);
        for &x in &own {
            let at = project(patch, x);
            let past = |v: f64| (-v).max(v - 1.).max(0.);
            let width =
                norm(sub(patch[1][0], patch[0][0])).max(norm(sub(patch[1][1], patch[0][1])));
            let height = norm(up_side(patch, 0)).max(norm(up_side(patch, 1)));
            let off = norm(sub(x, mixture(patch, at[0], at[1])))
                + past(at[0]) * width
                + past(at[1]) * height;
            if off > far.0 {
                far = (off, x);
            }
            for a in 0..2 {
                low[a] = low[a].min(at[a]);
                high[a] = high[a].max(at[a]);
            }
        }
        let bound = far.0 + (high[0] - low[0]) * (high[1] - low[1]) * norm(twist) / 4.;
        if bound > worst.0 {
            *worst = (bound, far.1);
        }
    }
}

/// The pairs of shares whose rulings lie closest to the face, in order: the
/// least sum, over steps along the foot, of the squared distances from the
/// face at a quarter, half and three quarters of each ruling.
fn matched(
    facets: &Facets,
    foot: &Line,
    head: &Line,
    closed: bool,
    tolerance_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<(Vec<[f64; 2]>, f64), String> {
    const FOOT: usize = 32;
    const HEAD: usize = 128;
    let cost = |a: f64, b: f64, start: f64| {
        let u = b + start;
        let (p, q) = (foot.point(a), head.point(if u > 1. { u - 1. } else { u }));
        let off: f64 = [0.25, 0.5, 0.75]
            .iter()
            .map(|&v| facets.distance_sq(lerp(p, q, v)))
            .sum();
        // On a plane every pairing lies on the face: the even one is taken.
        off + (0.1 * tolerance_mm * (b - a)).powi(2)
    };
    let share = |k: usize, of: usize| k as f64 / of as f64;
    let mut start = 0.;
    if closed {
        // The head's point nearest across from the foot's first.
        let from = foot.point(0.);
        let mut best = f64::INFINITY;
        for m in 0..HEAD {
            let u = share(m, HEAD);
            let length = norm(sub(head.point(u), from));
            let off = cost(0., 0., u) + 1e-6 * tolerance_mm * length;
            if off < best {
                best = off;
                start = u;
            }
        }
    }
    let mut sums = vec![f64::INFINITY; HEAD + 1];
    sums[0] = 0.;
    let mut came: Vec<Vec<usize>> = vec![];
    for i in 1..=FOOT {
        if cancel.is_cancelled() {
            return Err("ruling search cancelled".into());
        }
        let (mut best, mut from) = (f64::INFINITY, 0);
        let mut row = vec![0; HEAD + 1];
        let mut now = vec![f64::INFINITY; HEAD + 1];
        for m in 0..=HEAD {
            if sums[m] < best {
                best = sums[m];
                from = m;
            }
            row[m] = from;
            if best.is_finite() && (i < FOOT || m == HEAD) {
                now[m] = best + cost(share(i, FOOT), share(m, HEAD), start);
            }
        }
        sums = now;
        came.push(row);
    }
    let mut chosen = vec![0.; FOOT + 1];
    let mut m = HEAD;
    for i in (1..=FOOT).rev() {
        chosen[i] = share(m, HEAD);
        m = came[i - 1][m];
    }
    let mut step = share(1, HEAD);
    for _ in 0..12 {
        step /= 2.;
        for i in 1..FOOT {
            let a = share(i, FOOT);
            for b in [chosen[i] - step, chosen[i] + step] {
                if b >= chosen[i - 1]
                    && b <= chosen[i + 1]
                    && cost(a, b, start) < cost(a, chosen[i], start)
                {
                    chosen[i] = b;
                }
            }
        }
    }
    let pairs = chosen
        .iter()
        .enumerate()
        .map(|(i, &b)| [share(i, FOOT), b])
        .collect();
    Ok((pairs, start))
}

/// The wall of a face, tool on the side its triangles face.
pub(super) fn from_face(
    surface: &SurfaceMesh,
    up: Vec3,
    ruled_tolerance_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<Wall, String> {
    surface.validate_input(-1e6, 1e-9)?;
    let up = unit(up).ok_or("up must be a direction: the way the tool stands, from its tip")?;
    if surface
        .triangles
        .iter()
        .flatten()
        .flatten()
        .any(|v| !v.is_finite() || v.abs() > 1e6)
    {
        return Err("the face's points must be finite, within ±1e6 mm".into());
    }
    let triangles = &surface.triangles[..];
    let (foot, head, closed) = edges(triangles, up, ruled_tolerance_mm)?;
    let (foot, head) = (Line::new(foot)?, Line::new(head)?);
    let resolution = (ruled_tolerance_mm / 20.).max(1e-6);
    // Rulings at equal shares of both edges, which is how most ruled faces
    // are made; the search only where that is not it.
    let mut best: Option<(Vec<[Vec3; 2]>, f64, Vec3)> = None;
    if !closed {
        let rulings = joined(&foot, &head, &[[0., 0.], [1., 1.]], 0.);
        let (off, at) = ruled_error(triangles, &rulings, closed, resolution, cancel)?;
        best = Some((rulings, off, at));
    }
    if best.as_ref().is_none_or(|b| b.1 > ruled_tolerance_mm / 4.) {
        let facets = Facets::new(triangles);
        let (pairs, start) = matched(&facets, &foot, &head, closed, ruled_tolerance_mm, cancel)?;
        let rulings = joined(&foot, &head, &pairs, start);
        let (off, at) = ruled_error(triangles, &rulings, closed, resolution, cancel)?;
        if best.as_ref().is_none_or(|b| off < b.1) {
            best = Some((rulings, off, at));
        }
    }
    let (rulings, off, at) = best.ok_or("the face has no rulings")?;
    if off > ruled_tolerance_mm {
        return Err(format!(
            "the face is not ruled: near ({:.3}, {:.3}, {:.3}) it is {off:.4} mm from the straight lines that fit it best, and ruled_tolerance_mm allows {ruled_tolerance_mm}; cut it with the tip of a ball or bull-nose cutter, or raise the tolerance if that much may be left or cut",
            at[0], at[1], at[2]
        ));
    }
    Ok(Wall {
        rulings,
        // The edges run with the tool's side on their right.
        side: -1.,
        error_mm: off + surface.surface_error_mm,
        ruled_error_mm: off,
    })
}

// Several walls, one after another.

/// The walls joined end to end, turned round where that makes them meet, and
/// whether the last meets the first.
pub(super) fn chain(mut walls: Vec<Wall>, gap_mm: f64) -> Result<(Wall, bool), String> {
    let apart = |a: &[Vec3; 2], b: &[Vec3; 2]| norm(sub(a[0], b[0])).max(norm(sub(a[1], b[1])));
    let ends = |w: &Wall| (w.rulings[0], w.rulings[w.rulings.len() - 1]);
    for (i, wall) in walls.iter_mut().enumerate() {
        wall.rulings = distinct(std::mem::take(&mut wall.rulings));
        if wall.rulings.len() < 2 {
            return Err(format!("wall {i} has no width"));
        }
        for r in &wall.rulings {
            let length = norm(sub(r[1], r[0]));
            // Numeric safety: a shorter ruling has no direction.
            if length < 1e-3 {
                return Err(format!(
                    "wall {i} has a ruling {length:e} mm high near ({:.3}, {:.3}, {:.3}): its foot and head meet there, and the side of a cutter has no line to follow",
                    r[0][0], r[0][1], r[0][2]
                ));
            }
        }
    }
    let mut walls = walls.into_iter();
    let mut whole = walls.next().ok_or("at least one wall is needed")?;
    let mut error = whole.error_mm;
    for (i, mut wall) in walls.enumerate() {
        let i = i + 1;
        let (first, last) = ends(&whole);
        let (from, to) = ends(&wall);
        if i == 1 && apart(&last, &from).min(apart(&last, &to)) > gap_mm {
            // The first wall may run the other way.
            if apart(&first, &from).min(apart(&first, &to)) <= gap_mm {
                whole = reversed(whole);
            }
        }
        let (_, last) = ends(&whole);
        if apart(&last, &from) > gap_mm && apart(&last, &to) <= gap_mm {
            wall = reversed(wall);
        }
        let gap = apart(&last, &wall.rulings[0]);
        if gap > gap_mm {
            return Err(format!(
                "wall {i} does not meet wall {}: the nearest end rulings are {gap:.4} mm apart, and {gap_mm:.4} mm is allowed; give the walls in order along the cut, each beginning at the ruling where the one before it ends",
                i - 1
            ));
        }
        if wall.side != whole.side {
            return Err(format!(
                "wall {i} is cut from the other side than wall {}: one pass keeps the tool on one side; turn that wall's guides or triangles round, or cut it in an operation of its own",
                i - 1
            ));
        }
        error = error.max(wall.error_mm + gap);
        whole.ruled_error_mm = whole.ruled_error_mm.max(wall.ruled_error_mm);
        whole.rulings.extend(wall.rulings.drain(1..));
    }
    let (first, last) = ends(&whole);
    let gap = apart(&first, &last);
    let closed = whole.rulings.len() > 3 && gap <= gap_mm;
    if closed {
        error = error.max(whole.error_mm + gap);
        let n = whole.rulings.len();
        whole.rulings[n - 1] = first;
    }
    whole.error_mm = error;
    Ok((whole, closed))
}
pub(super) fn reversed(mut wall: Wall) -> Wall {
    wall.rulings.reverse();
    wall.side = -wall.side;
    wall
}

/// Which way the wall faces between two rulings, at the share `v` of their
/// height; none where it has no width.
pub(super) fn facing(a: &[Vec3; 2], b: &[Vec3; 2], s: f64, v: f64, side: f64) -> Option<Vec3> {
    let way = lerp(sub(b[0], a[0]), sub(b[1], a[1]), v);
    let up = lerp(sub(a[1], a[0]), sub(b[1], b[0]), s);
    if norm(way) <= SAME_MM {
        return None;
    }
    unit(cross(up, way)).map(|n| n.map(|c| c * side))
}

/// More rulings on the same wall, so that between two of them the ruling
/// turns by at most `up_rad` and the wall's normal by at most `normal_rad`.
pub(super) fn refined(
    rulings: &[[Vec3; 2]],
    up_rad: f64,
    normal_rad: f64,
) -> Result<Vec<[Vec3; 2]>, String> {
    // A station is a few hundred bytes and a few microseconds of proof.
    const MOST: f64 = 200_000.;
    let mut out = vec![rulings[0]];
    let mut total = 0.;
    for w in rulings.windows(2) {
        let turn = crate::kinematics::angle_between(up_of(&w[0]), up_of(&w[1]));
        let mut parts = (turn / up_rad).ceil().max(1.);
        for v in [0., 0.5, 1.] {
            let ends = [0., 1.].map(|s| facing(&w[0], &w[1], s, v, 1.));
            if let [Some(a), Some(b)] = ends {
                // Between rulings of unlike heights the normal turns
                // unevenly over equal steps.
                let widths = [w[0], w[1]].map(|r| norm(sub(r[1], r[0])));
                let uneven = (widths[0] / widths[1]).max(widths[1] / widths[0]);
                let turn = uneven * crate::kinematics::angle_between(a, b);
                parts = parts.max((turn / normal_rad).ceil());
            }
        }
        total += parts;
        if total > MOST {
            return Err(format!(
                "the wall needs more than {MOST} rulings to be followed this closely; cut it in shorter stretches, or allow a larger tolerance_mm"
            ));
        }
        let parts = parts as usize;
        for k in 1..=parts {
            out.push(if k == parts {
                w[1]
            } else {
                let s = k as f64 / parts as f64;
                [lerp(w[0][0], w[1][0], s), lerp(w[0][1], w[1][1], s)]
            });
        }
    }
    Ok(out)
}

/// One more ruling in the middle of the widest gap between two.
pub(super) fn halve_widest(rulings: &mut Vec<[Vec3; 2]>) {
    let middle = |r: &[Vec3; 2]| lerp(r[0], r[1], 0.5);
    let mut widest = (0, 0f64);
    for (i, w) in rulings.windows(2).enumerate() {
        let width = norm(sub(middle(&w[1]), middle(&w[0])));
        // The first of equals.
        if width > widest.1 + 1e-6 {
            widest = (i, width);
        }
    }
    let i = widest.0;
    let (a, b) = (rulings[i], rulings[i + 1]);
    rulings.insert(i + 1, [lerp(a[0], b[0], 0.5), lerp(a[1], b[1], 0.5)]);
}
