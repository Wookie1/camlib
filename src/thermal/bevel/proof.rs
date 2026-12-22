//! The proof that a beam stays out of the parts, move by move
//! (`docs/multi-axis.md` 9.2, 8.4).
//!
//! The beam is a cylinder about its axis, from the nozzle down through the
//! sheet and on. A move is cut into stretches of the path and of the beam's
//! length; in each, every point of the axis lies within a stated error of
//! the hull of four points (`PosePiece`, equation 5.2), and each side face
//! of a part within its own of the hull of four more. A direction that
//! separates the two hulls gives a distance the truth cannot undercut
//! whatever way it was found, so a move is clear only where such a direction
//! is in hand for every stretch and face.
//!
//! Only side faces are measured. The axis runs from above the sheet to below
//! it, so at every height within the sheet it is one point, moving without a
//! jump; it starts outside the parts' contour (`Parts::inside`), and it could
//! only come inside through a side face. A cylinder whose axis is outside
//! and at least its radius from every side face does not touch the top or the
//! bottom face either: it would have to cross their rim, which is an edge of
//! a side face.
use super::shape::{P2, Wall};
use crate::{
    kinematics::{PoseMove, PosePiece},
    motion::Vec3,
    stock::CancelSignal,
};

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
fn along(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    std::array::from_fn(|k| a[k] + t * b[k])
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// The point nearest the origin on a point, a segment or a triangle of
/// `points`, and the corners it lies between.
fn nearest(points: &[Vec3]) -> (Vec3, Vec<Vec3>) {
    let mut best = (points[0], vec![points[0]]);
    let mut keep = |p: Vec3, of: &[Vec3]| {
        if dot(p, p) < dot(best.0, best.0) {
            best = (p, of.to_vec());
        }
    };
    for (i, &a) in points.iter().enumerate() {
        keep(a, &[a]);
        for (j, &b) in points.iter().enumerate().skip(i + 1) {
            let u = sub(b, a);
            let (uu, au) = (dot(u, u), dot(a, u));
            if uu > 0. {
                let t = -au / uu;
                if t > 0. && t < 1. {
                    keep(along(a, u, t), &[a, b]);
                }
            }
            for &c in points.iter().skip(j + 1) {
                let v = sub(c, a);
                let (vv, uv, av) = (dot(v, v), dot(u, v), dot(a, v));
                let det = uu * vv - uv * uv;
                if det <= 1e-14 * uu * vv {
                    // In one line: the segments decide.
                    continue;
                }
                let s = (uv * av - vv * au) / det;
                let t = (uv * au - uu * av) / det;
                if s > 0. && t > 0. && s + t < 1. {
                    keep(along(along(a, u, s), v, t), &[a, b, c]);
                }
            }
        }
    }
    best
}

/// Bounds of the distance between the hulls of two sets of points, below
/// and above. The lower one is the gap a found direction leaves between
/// them, so it holds whether or not the search came to its end.
pub(super) fn separation(a: &[Vec3], b: &[Vec3]) -> (f64, f64) {
    let (low, high, _) = apart_along(a, b);
    (low, high)
}
/// [`separation`], and the way from the second hull's nearest point to the
/// first's (as long as the greater of the two distances).
pub(crate) fn apart_along(a: &[Vec3], b: &[Vec3]) -> (f64, f64, Vec3) {
    // The corner of the difference of the two hulls furthest against `v`.
    let furthest = |v: Vec3| {
        let least = |set: &[Vec3], sign: f64| {
            let mut best = (f64::INFINITY, set[0]);
            for p in set {
                let along = sign * dot(*p, v);
                if along < best.0 {
                    best = (along, *p);
                }
            }
            best.1
        };
        sub(least(a, 1.), least(b, -1.))
    };
    let mut v = sub(a[0], b[0]);
    let mut simplex = vec![v];
    let mut low = 0_f64;
    for _ in 0..64 {
        let n = norm(v);
        if n <= 1e-12 {
            return (0., n, v);
        }
        let w = furthest(v);
        let gap = dot(w, v) / n;
        low = low.max(gap);
        if n - gap <= 1e-10 || simplex.contains(&w) {
            break;
        }
        simplex.push(w);
        let (point, corners) = nearest(&simplex);
        if norm(point) >= n {
            break;
        }
        (v, simplex) = (point, corners);
    }
    (low, norm(v), v)
}

/// The side faces of every part, by part and loop.
pub(super) struct Parts {
    pub walls: Vec<Vec<Wall>>,
}

/// Where a beam comes too near a part.
#[derive(Clone, Copy, Debug)]
pub(super) struct Near {
    pub part: usize,
    pub at: Vec3,
    /// The beam's axis is no further than this from the part there.
    pub distance: f64,
    /// False: it could not be told, within the work a move may take.
    pub decided: bool,
}

/// The most stretches one move's proof may look at: numeric safety, far
/// above what a move along a face or round a corner takes.
const MOST_STRETCHES: usize = 400_000;

/// How a beam's points between two depths below the nozzle lie over one
/// stretch of a move: four points and the error of their hull.
fn hull(piece: &PosePiece, depth: [f64; 2]) -> ([Vec3; 4], f64) {
    let at = |p: &crate::kinematics::Pose, l: f64| along(p.tip, p.axis, -l);
    (
        [
            at(&piece.start, depth[0]),
            at(&piece.start, depth[1]),
            at(&piece.end, depth[0]),
            at(&piece.end, depth[1]),
        ],
        piece.tip_error_mm + depth[1] * piece.axis_bow,
    )
}

fn bounds(points: &[Vec3]) -> (Vec3, Vec3) {
    (
        std::array::from_fn(|k| points.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min)),
        std::array::from_fn(|k| {
            points
                .iter()
                .map(|p| p[k])
                .fold(f64::NEG_INFINITY, f64::max)
        }),
    )
}
/// Whether two boxes are further apart than `d` along some axis.
fn apart(a: &(Vec3, Vec3), low: &Vec3, high: &Vec3, d: f64) -> bool {
    (0..3).any(|k| a.0[k] - high[k] > d || low[k] - a.1[k] > d)
}

impl Parts {
    /// The part whose contour at the sheet's top `p` lies in, if any.
    pub fn inside(&self, p: P2) -> Option<usize> {
        self.walls.iter().position(|loops| {
            let mut inside = false;
            for [a, b] in loops.iter().flat_map(|w| &w.rim) {
                if (a[1] > p[1]) != (b[1] > p[1])
                    && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
                {
                    inside = !inside;
                }
            }
            inside
        })
    }

    /// The nearest thing to a proof failing: `points` (the hull of a beam's
    /// axis over a stretch, within `error`) comes closer than `needed` to a
    /// face. The faces that may be so near.
    fn close(
        &self,
        points: &[Vec3],
        error: f64,
        needed: f64,
    ) -> impl Iterator<Item = (usize, &super::shape::Facet)> {
        let own = bounds(points);
        let reach = needed + error;
        self.walls
            .iter()
            .enumerate()
            .flat_map(move |(part, loops)| {
                loops
                    .iter()
                    .filter(move |w| !apart(&own, &w.low, &w.high, reach + 1.))
                    .flat_map(|w| &w.facets)
                    .filter(move |f| !apart(&own, &f.low, &f.high, reach + f.error))
                    .map(move |f| (part, f))
            })
    }

    /// A beam that stands still, its axis from `a` to `b`, keeps `needed`
    /// from every part.
    pub fn still(&self, a: Vec3, b: Vec3, needed: f64) -> Result<(), Near> {
        for (part, facet) in self.close(&[a, b], 0., needed) {
            let (low, high) = separation(&[a, b], &facet.corners);
            if low < needed + facet.error {
                return Err(Near {
                    part,
                    at: a,
                    distance: high + facet.error,
                    decided: true,
                });
            }
        }
        Ok(())
    }

    /// The beam's axis, over the whole move and down to `floor` (a height
    /// below the sheet), keeps `needed` from every part. `fine` is the error
    /// below which a stretch is not divided any further.
    pub fn clear(
        &self,
        pose: &PoseMove,
        floor: f64,
        needed: f64,
        fine: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Result<(), Near>, String> {
        let ends = [pose.pose(0.)?, pose.pose(1.)?];
        // Between two directions of the upper half space the shortest turn
        // never leans further than the more leaning of the two, and a turn
        // about the vertical keeps the lean: these are the only moves the
        // planner makes.
        let upright = ends[0].axis[2].min(ends[1].axis[2]);
        if upright <= 0.01 {
            return Err("a beam must point down at the sheet".into());
        }
        let top = ends[0].tip[2].max(ends[1].tip[2]);
        let length = (top - floor) / upright;
        let mut stack = vec![([0., 1.], [0., length])];
        let mut work = 0_usize;
        while let Some((s, l)) = stack.pop() {
            work += 1;
            if work.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("bevel cut planning cancelled".into());
            }
            let piece = pose.piece(s[0], s[1])?;
            let (points, error) = hull(&piece, l);
            let mut worst: Option<(usize, Vec3, f64)> = None;
            for (part, facet) in self.close(&points, error, needed) {
                let (low, high) = separation(&points, &facet.corners);
                if low >= needed + error + facet.error {
                    continue;
                }
                // The axis itself, in the middle of the stretch: a point of
                // it nearer than allowed settles the matter.
                let mid = pose.pose((s[0] + s[1]) / 2.)?;
                let p = along(mid.tip, mid.axis, -(l[0] + l[1]) / 2.);
                let reached = separation(&[p], &facet.corners).1;
                if reached < needed - facet.error {
                    return Ok(Err(Near {
                        part,
                        at: p,
                        distance: reached,
                        decided: true,
                    }));
                }
                if worst.is_none_or(|w| high < w.2) {
                    worst = Some((part, p, high));
                }
            }
            let Some((part, at, distance)) = worst else {
                continue;
            };
            // What the hull adds to the surface the axis sweeps: its error,
            // and a quarter of the twist between its two ends.
            let turn = norm(sub(piece.end.axis, piece.start.axis));
            let twist = (l[1] - l[0]) * turn / 4.;
            let stalled = work > MOST_STRETCHES;
            if stalled || error + twist <= fine {
                return Ok(Err(Near {
                    part,
                    at,
                    distance,
                    decided: !stalled,
                }));
            }
            let run = norm(sub(piece.end.tip, piece.start.tip)) + l[1] * turn;
            if error > twist || run >= l[1] - l[0] {
                let m = (s[0] + s[1]) / 2.;
                stack.push(([m, s[1]], l));
                stack.push(([s[0], m], l));
            } else {
                let m = (l[0] + l[1]) / 2.;
                stack.push((s, [m, l[1]]));
                stack.push((s, [l[0], m]));
            }
        }
        Ok(Ok(()))
    }
}

/// The hulls of a beam's axis over a move, within the sheet (`sheet`: its
/// bottom and top), and the error of each.
fn swept(pose: &PoseMove, sheet: [f64; 2], fine: f64) -> Result<Vec<([Vec3; 4], f64)>, String> {
    let mut found = vec![];
    let mut stack = vec![[0., 1.]];
    while let Some(s) = stack.pop() {
        let piece = pose.piece(s[0], s[1])?;
        let upright = piece.start.axis[2].min(piece.end.axis[2]).max(0.01);
        let (a, b) = (piece.start.tip[2], piece.end.tip[2]);
        // Along the beam it is no shorter to the sheet than straight down:
        // the hull begins at its top or a little above, not at the nozzle,
        // which stands over other plate than its beam cuts.
        let depth = [
            (a.min(b) - sheet[1]).max(0.),
            (a.max(b) - sheet[0]) / upright,
        ];
        let (points, error) = hull(&piece, depth);
        if error > fine {
            let m = (s[0] + s[1]) / 2.;
            stack.push([m, s[1]]);
            stack.push([s[0], m]);
        } else {
            found.push((points, error));
        }
    }
    Ok(found)
}

/// How often two paths of short lines cross. A point on a line counts to its
/// left, so a path through a corner of the other crosses it once.
fn met(a: &[P2], b: &[P2]) -> usize {
    let left =
        |p: P2, q: P2, r: P2| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]) >= 0.;
    let extent = |t: &[P2], k: usize| {
        t.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
            [e[0].min(p[k]), e[1].max(p[k])]
        })
    };
    let apart = |k: usize| {
        let (u, v) = (extent(a, k), extent(b, k));
        u[0] > v[1] || v[0] > u[1]
    };
    if apart(0) || apart(1) {
        return 0;
    }
    a.windows(2)
        .map(|s| {
            b.windows(2)
                .filter(|t| {
                    left(s[0], s[1], t[0]) != left(s[0], s[1], t[1])
                        && left(t[0], t[1], s[0]) != left(t[0], t[1], s[1])
                })
                .count()
        })
        .sum()
}

/// The kerfs already cut, as the hulls of their beams' axes within the
/// sheet: where there may be no plate left to pierce.
#[derive(Default)]
pub(super) struct Kerfs {
    hulls: Vec<([Vec3; 4], f64)>,
    /// Where each firing's axis ran, at the sheet's top and at its bottom.
    tracks: Vec<[Vec<P2>; 2]>,
}
impl Kerfs {
    pub fn is_empty(&self) -> bool {
        self.hulls.is_empty()
    }
    /// A move just cut.
    pub fn add(&mut self, pose: &PoseMove, sheet: [f64; 2], fine: f64) -> Result<(), String> {
        self.hulls.extend(swept(pose, sheet, fine)?);
        Ok(())
    }
    /// The whole way of a firing just cut, at the sheet's top and bottom.
    pub fn keep(&mut self, track: [Vec<P2>; 2]) {
        self.tracks.push(track);
    }
    /// How often a firing runs across the kerfs before it, at the face of the
    /// sheet where that is more often. (A tilted pass runs along the kerf of
    /// the one before it all the way, the one above the other: at neither face
    /// does it cross it there.)
    pub fn crossings(&self, track: &[Vec<P2>; 2]) -> usize {
        let at = |face: usize| -> usize {
            self.tracks
                .iter()
                .map(|t| met(&t[face], &track[face]))
                .sum()
        };
        at(0).max(at(1))
    }
    /// No kerf's axis comes within `needed` of the beam from `a` to `b`, the
    /// part of it that is in the sheet.
    pub fn clear(&self, a: Vec3, b: Vec3, needed: f64) -> bool {
        let own = bounds(&[a, b]);
        self.hulls.iter().all(|(points, error)| {
            let (low, high) = bounds(points);
            apart(&own, &low, &high, needed + error)
                || separation(&[a, b], points).0 >= needed + error
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{met, separation};

    #[test]
    fn paths_cross_as_often_as_drawn() {
        let zigzag = [[0., 0.], [2., 2.], [4., 0.], [6., 2.]];
        assert_eq!(met(&zigzag, &[[0., 1.], [6., 1.]]), 3);
        assert_eq!(met(&zigzag, &[[0., 3.], [6., 3.]]), 0);
        // Beside its end, and through a corner of a straight path: once.
        assert_eq!(met(&zigzag, &[[0., 1.], [0.5, 1.]]), 0);
        let straight = [[0., 0.], [1., 0.], [2., 0.]];
        assert_eq!(met(&straight, &[[1., -1.], [1., 1.]]), 1);
        assert_eq!(met(&[[1., 1.], [1., -1.]], &straight), 1);
        // Along each other they do not cross.
        assert_eq!(met(&straight, &[[0., 0.5], [2., 0.5]]), 0);
    }

    #[test]
    fn the_distance_between_hulls_is_the_hand_worked_one() {
        // Two skew segments: the x axis from 0 to 4, and the line x = 2,
        // z = 3 along y from -1 to 1: 3 apart, over (2, 0).
        let (low, high) = separation(
            &[[0., 0., 0.], [4., 0., 0.]],
            &[[2., -1., 3.], [2., 1., 3.]],
        );
        assert!((low - 3.).abs() < 1e-9 && (high - 3.).abs() < 1e-9);
        // A point beside a square's corner: (3, 4) beyond it, so 5.
        let square = [[0., 0., 0.], [2., 0., 0.], [0., 2., 0.], [2., 2., 0.]];
        let (low, high) = separation(&[[5., 6., 0.]], &square);
        assert!((low - 5.).abs() < 1e-9 && (high - 5.).abs() < 1e-9);
        // A segment through the square touches it.
        let (low, high) = separation(&[[1., 1., -1.], [1., 1., 1.]], &square);
        assert!(low == 0. && high < 1e-9);
    }

    #[test]
    fn the_lower_bound_never_passes_the_true_distance() {
        // Against points sampled in both hulls (weights on a grid), from a
        // fixed sequence of corners.
        let mut state = 7_u64;
        let mut next = || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (state >> 33) as f64 / (1_u64 << 31) as f64
        };
        for case in 0..60_i32 {
            let lift = 0.6 * f64::from(case % 4);
            let mut set = |z: f64| -> [[f64; 3]; 4] {
                std::array::from_fn(|_| [2. * next(), 2. * next(), z + next()])
            };
            let (a, b) = (set(0.), set(lift));
            let (low, high) = separation(&a, &b);
            let mut sampled = f64::INFINITY;
            let points = |p: &[[f64; 3]; 4]| {
                let mut out = vec![];
                for i in 0..=6_i32 {
                    for j in 0..=6 - i {
                        for k in 0..=6 - i - j {
                            let w = [i, j, k, 6 - i - j - k].map(|v| f64::from(v) / 6.);
                            let at: [f64; 3] =
                                std::array::from_fn(|c| (0..4).map(|m| w[m] * p[m][c]).sum());
                            out.push(at);
                        }
                    }
                }
                out
            };
            let (pa, pb) = (points(&a), points(&b));
            for p in &pa {
                for q in &pb {
                    let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
                    sampled = sampled.min((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
                }
            }
            assert!(low <= sampled + 1e-9, "case {case}: {low} > {sampled}");
            // The samples come within 0.4 of any point of either hull, so the
            // lower bound is no further than twice that under them.
            assert!(high >= low - 1e-12, "case {case}");
            assert!(
                sampled - low <= 0.8,
                "case {case}: {low} far under {sampled}"
            );
        }
    }
}
