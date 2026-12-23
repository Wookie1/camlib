//! What a pass beside radial walls leaves on them (`docs/multi-axis.md` 7.3),
//! measured from the drawing to the cutter at the places it goes: in the
//! corners, where a round cutter leaves its own radius, round arcs, and on the
//! walls between their corners, where nothing should stay.
use super::{
    WrapOperation, WrapWork, chords,
    radial::{Pass, Wall},
};
use crate::{Point, contour::Boundaries, pocket::Stroke, rotary::Station};
use serde::Serialize;
use std::f64::consts::PI;

/// The most material a radial wall keeps, away from its corners.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct WallStock {
    /// Where: along the axis, round it, and the distance from it.
    pub x_mm: f64,
    pub turn_rad: f64,
    pub radius_mm: f64,
    /// No less than what stays, beyond the allowance.
    pub stock_mm: f64,
}

/// An outline the pass finishes: which way its inside is, and its strokes.
struct Ring {
    /// 1 where the cutter is to the left of the strokes, -1 to the right.
    side: f64,
    strokes: Vec<Stroke>,
}
fn rings(op: &WrapOperation) -> Vec<Ring> {
    let (region, which) = match &*op.work {
        WrapWork::Contour(p) => (&p.region, p.boundaries),
        work => match work.pocket() {
            Some(p) => (&p.region, Boundaries::All),
            None => return vec![],
        },
    };
    let inside = !matches!(&*op.work, WrapWork::Contour(_));
    let mut out = vec![];
    for c in &region.components {
        let outer = std::iter::once((&c.outer, false)).filter(|_| which != Boundaries::Holes);
        let holes = c.holes.iter().map(|h| (h, true));
        for (ring, hole) in outer.chain(holes.filter(|_| which != Boundaries::Outer)) {
            let strokes = Stroke::from_boundary(ring);
            let area: f64 = strokes
                .iter()
                .flat_map(|s| {
                    // Coarse chords: only the sign is asked.
                    let ends = [s.a, crate::profiles::stroke_point(s, 0.5), s.b];
                    [[ends[0], ends[1]], [ends[1], ends[2]]]
                })
                .map(|[a, b]| a[0] * b[1] - a[1] * b[0])
                .sum();
            // The region is to the left of an outer ring that runs
            // counterclockwise, and of a hole that runs clockwise.
            let left = (area > 0.) != hole;
            out.push(Ring {
                side: if left == inside { 1. } else { -1. },
                strokes,
            });
        }
    }
    out
}

/// The most that stays where the cutter comes nearest, beyond the allowance:
/// round the drawing's arcs where the cutter fits beside them in the plane,
/// and in its corners.
pub(super) struct Corners {
    pub corners: f64,
    pub arcs: f64,
    /// Where the drawing's lines bend so little that the pass goes round them
    /// as round an arc (`shallow`).
    pub bends: Option<WallStock>,
}
/// Whether two ways along the outline bend so little that a cutter beside both
/// leaves no more between them than the walls may be off by.
pub(super) fn shallow(u: Point, v: Point, radius: f64, allowed: f64) -> bool {
    let bend = metallic::atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]).abs();
    radius * (1. / metallic::cos(bend / 2.).max(1e-9) - 1.) <= allowed
}
/// Looked for at every corner of the outline, of which the chords make an arc
/// a row, at the foot, the middle and the head of the wall. The places are the
/// pass' own corners, so it is no less than what stays there.
pub(super) fn in_corners(op: &WrapOperation, w: &Wall, passes: &[Pass], allowed: f64) -> Corners {
    let mut left = Corners {
        corners: 0.,
        arcs: 0.,
        bends: None,
    };
    let near = |p: Point, r: f64| {
        passes
            .iter()
            .flat_map(|pass| &pass.round)
            .filter(|s| (s.x - p[0]).abs() <= 4. * w.radius)
            .filter_map(|s| {
                let (sin, cos) = metallic::sincos(p[1] / op.radius_mm - s.turn);
                // Beside the cutter, not under its end.
                (r * cos >= s.r - 1e-9).then(|| metallic::hypot(p[0] - s.x, r * sin - s.side))
            })
            .fold(f64::INFINITY, f64::min)
    };
    // `more`: by how much farther off a bend of the lines it stands.
    let fits = |p: Point, more: f64| {
        let p = [p[0], p[1] * w.middle / op.radius_mm];
        passes.iter().any(|pass| {
            pass.ring.iter().any(|s| {
                crate::profiles::stroke_nearest(s, p, 0.).0 <= pass.gap + 2. * w.chord + more
            })
        })
    };
    for ring in rings(op) {
        let count = ring.strokes.len();
        for (at, s) in ring.strokes.iter().enumerate() {
            let next = &ring.strokes[(at + 1) % count];
            let round = shallow(ahead(s, true), ahead(next, false), w.radius, allowed);
            let points = chords(s, w.chord);
            for (k, p) in points.iter().enumerate() {
                let arc = k + 1 < points.len();
                let beside = if arc {
                    fits(*p, 0.)
                } else {
                    round && fits(*p, allowed)
                };
                for r in [w.r[0], w.middle, w.r[1]] {
                    let near = near(*p, r);
                    if near > 4. * w.radius {
                        continue;
                    }
                    let stays = near - w.radius - w.allowance;
                    if !beside {
                        left.corners = left.corners.max(stays);
                    } else if arc {
                        left.arcs = left.arcs.max(stays);
                    } else if left.bends.is_none_or(|b| stays > b.stock_mm) {
                        left.bends = Some(WallStock {
                            x_mm: p[0],
                            turn_rad: p[1] / op.radius_mm,
                            radius_mm: r,
                            stock_mm: stays,
                        });
                    }
                }
            }
        }
    }
    left
}

/// A straight wall of the drawing in (along the axis, angle), and the way the
/// outline comes to it and goes on from it.
struct Straight {
    from: Point,
    to: Point,
    before: Point,
    after: Point,
    side: f64,
    /// The cutter's radius and the allowance.
    radius: f64,
}
impl Straight {
    /// The shares of the wall between its corners at a distance from the
    /// axis: in the section there the cutter's round touches it between
    /// them. Where the rounds of its two corners meet before they come to it,
    /// the one place they share.
    fn between_corners(&self, r: f64) -> [f64; 2] {
        let along = [self.to[0] - self.from[0], r * (self.to[1] - self.from[1])];
        let length = metallic::hypot(along[0], along[1]);
        let round = |u: Point, v: Point| {
            let bend = metallic::atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]);
            // The way back into the outline turns by half a turn at most.
            let bend = (self.side * bend).clamp(0., PI - 1e-6);
            self.radius * metallic::tan(bend / 2.) / length
        };
        let low = round([self.before[0], r * self.before[1]], along);
        let high = round(along, [self.after[0], r * self.after[1]]);
        if low + high > 1. {
            [low / (low + high); 2]
        } else {
            [low, 1. - high]
        }
    }
    fn at(&self, share: f64) -> Point {
        std::array::from_fn(|k| self.from[k] + share * (self.to[k] - self.from[k]))
    }
}
/// The way a stroke runs at its start or its end.
fn ahead(s: &Stroke, end: bool) -> Point {
    match s.arc {
        None => [s.b[0] - s.a[0], s.b[1] - s.a[1]],
        Some((c, sweep)) => {
            let p = if end { s.b } else { s.a };
            [
                -(p[1] - c[1]) * sweep.signum(),
                (p[0] - c[0]) * sweep.signum(),
            ]
        }
    }
}

/// A patch of a wall: a stretch of heights and one of shares, and the places of the cutter that may be nearest to some of it.
struct Patch {
    r: [f64; 2],
    share: [f64; 2],
    near: Vec<Station>,
}

/// Where the most stays on a straight wall between its corners, if that is
/// above `stated` anywhere. `slack`: what the cutter may be off its places by.
///
/// No place is sampled. The distance to a cutter at one place is convex, so
/// over a patch that is flat it is greatest at one of the four corners; round
/// the axis the patch leaves the flat by its bow, which is added. The least of
/// that over the places bounds what stays on the whole patch, and a patch that
/// does not say enough is halved.
pub(super) fn on_walls(
    op: &WrapOperation,
    w: &Wall,
    passes: &[Pass],
    stated: f64,
    slack: f64,
) -> Option<WallStock> {
    // Between two places so far apart the cutter's side is off the wall it
    // runs along by a quarter of the tolerance.
    let step = (2. * w.radius * op.tolerance_mm).sqrt();
    let mut places: Vec<Station> = vec![];
    for pass in passes {
        let mut from = pass.start;
        places.push(from);
        for to in &pass.round {
            let way = metallic::hypot(
                to.x - from.x,
                w.r[1] * (to.turn - from.turn).abs() + (to.side - from.side).abs(),
            );
            let count = (way / step).ceil().clamp(1., 1e5);
            places.extend((1..=count as usize).map(|k| from.toward(to, k as f64 / count)));
            from = *to;
        }
    }
    // The distance of a point (along, angle, from the axis) from the cutter.
    let distance = |[x, turn, r]: [f64; 3], s: &Station| {
        let (sin, cos) = metallic::sincos(turn - s.turn);
        metallic::hypot(
            (metallic::hypot(x - s.x, r * sin - s.side) - w.radius).max(0.),
            (s.r - r * cos).max(0.),
        )
    };
    // The number is no nearer to the truth than this, but for the slack.
    let fine = op.tolerance_mm / 8.;
    // The most that some place on the walls is known to keep and where, once
    // that may be too much; and the greatest bound of all that was let go.
    let mut certain = stated - slack - fine;
    let mut place: Option<[f64; 3]> = None;
    let mut bound = f64::NEG_INFINITY;
    for ring in rings(op) {
        let count = ring.strokes.len();
        for (k, s) in ring.strokes.iter().enumerate() {
            let angle = |p: Point| [p[0], p[1] / op.radius_mm];
            if s.arc.is_some() || s.a == s.b {
                continue;
            }
            let wall = Straight {
                from: angle(s.a),
                to: angle(s.b),
                before: angle(ahead(&ring.strokes[(k + count - 1) % count], true)),
                after: angle(ahead(&ring.strokes[(k + 1) % count], false)),
                side: ring.side,
                radius: w.radius + w.allowance,
            };
            let turns = (wall.to[1] - wall.from[1]).abs();
            let long = metallic::hypot(wall.to[0] - wall.from[0], w.r[1] * turns);
            // The shares that are between the corners somewhere in a stretch
            // of heights.
            let shares = |[a, b]: [f64; 2]| {
                [a, (a + b) / 2., b]
                    .map(|r| wall.between_corners(r))
                    .into_iter()
                    .fold([1f64, 0f64], |[low, high], [a, b]| {
                        [low.min(a), high.max(b)]
                    })
            };
            let mut open = vec![Patch {
                r: w.r,
                share: shares(w.r),
                near: places.clone(),
            }];
            while let Some(patch) = open.pop() {
                let corners: [[f64; 3]; 4] = std::array::from_fn(|k| {
                    let [x, turn] = wall.at(patch.share[k & 1]);
                    [x, turn, patch.r[k >> 1]]
                });
                let [x, turn] = wall.at((patch.share[0] + patch.share[1]) / 2.);
                let middle = [x, turn, (patch.r[0] + patch.r[1]) / 2.];
                let wide = long * (patch.share[1] - patch.share[0]);
                let high = patch.r[1] - patch.r[0];
                let mut whole = f64::INFINITY;
                let mut centres = Vec::with_capacity(patch.near.len());
                for s in &patch.near {
                    whole = whole.min(corners.iter().map(|p| distance(*p, s)).fold(0., f64::max));
                    centres.push(distance(middle, s));
                }
                let bend = turns * (patch.share[1] - patch.share[0]);
                let whole = whole + patch.r[1] * bend * bend / 8. - w.allowance;
                // The place of the patch' middle height that is on the wall
                // between its corners there: a patch may take in some of a
                // corner's round.
                let [first, last] = wall.between_corners(middle[2]);
                let share = ((patch.share[0] + patch.share[1]) / 2.).clamp(first, last);
                if whole > certain + fine && (patch.share[0]..=patch.share[1]).contains(&share) {
                    let [x, turn] = wall.at(share);
                    let at = [x, turn, middle[2]];
                    let keeps = patch
                        .near
                        .iter()
                        .map(|s| distance(at, s))
                        .fold(f64::INFINITY, f64::min)
                        - w.allowance;
                    if keeps > certain {
                        (certain, place) = (keeps, Some(at));
                    }
                }
                // It cannot change the number by more than `fine`.
                if whole <= certain + fine || metallic::hypot(wide, high) <= fine {
                    if whole + slack > stated && whole > bound {
                        bound = whole;
                        place.get_or_insert(middle);
                    }
                    continue;
                }
                // Nearer to all of the patch than these is another place.
                let reach = metallic::hypot(wide, high) / 2.;
                let near: Vec<Station> = patch
                    .near
                    .iter()
                    .zip(&centres)
                    .filter(|(_, d)| **d <= whole + w.allowance + reach)
                    .map(|(s, _)| *s)
                    .collect();
                let halves = if high > wide {
                    [[patch.r[0], middle[2]], [middle[2], patch.r[1]]].map(|r| {
                        let [low, high] = shares(r);
                        (r, [patch.share[0].max(low), patch.share[1].min(high)])
                    })
                } else {
                    let half = (patch.share[0] + patch.share[1]) / 2.;
                    [[patch.share[0], half], [half, patch.share[1]]].map(|s| (patch.r, s))
                };
                for (r, share) in halves {
                    if share[0] <= share[1] {
                        open.push(Patch {
                            r,
                            share,
                            near: near.clone(),
                        });
                    }
                }
            }
        }
    }
    place
        .filter(|_| bound + slack > stated)
        .map(|[x_mm, turn_rad, radius_mm]| WallStock {
            x_mm,
            turn_rad,
            radius_mm,
            stock_mm: bound + slack,
        })
}
