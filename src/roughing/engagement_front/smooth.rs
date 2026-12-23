//! Joins without corners (#26): the links at depth between passes, and the
//! corners between the strokes of one pass.
//!
//! A machine stops, or nearly so, where its path turns a corner, and holds its
//! feed round an arc of radius r while v^2 / r is within its acceleration.
//! Established practice in adaptive clearing is therefore to roll out of a
//! cut, travel on a smooth curve and roll into the next one.
//!
//! The curve between two directed points here is a shortest one of bounded
//! curvature: arc-line-arc or arc-arc-arc, one of six words (Dubins, L. E., "On
//! curves of minimal length with a constraint on average curvature, and with
//! prescribed initial and terminal positions and tangents", American Journal of
//! Mathematics 79, 1957). Its curvature steps where an arc begins: a path of
//! lines and arcs, which is what a controller is given, is tangent-continuous
//! (G1) and cannot be curvature-continuous (G2).
//!
//! The curves only propose. What a straight link proves is proven along them
//! by the same code, exactly: the cutter stays in the region, its contact stays
//! within the engagement limit, and only what is proven empty is fed fast.
//! Nothing here decides what a pass cuts: a pass is planned and proven first,
//! and where a smooth join is not proven it stands as it was.
use super::*;

/// Two moves meet along their tangents when they turn by no more than this.
pub(super) const TANGENT_DEG: f64 = 1.;
/// A corner between two cuts sharper than this is rounded where it can be.
const CORNER_DEG: f64 = 2.;
/// How far a rounded corner may leave the path, as a share of the tolerance the
/// path is fitted to its steps with. The steering grid is cleared along the
/// steps, so what is planned next is true to the stock only as far as the path
/// is to them.
pub(super) const CORNER_SHARE: f64 = 0.5;
/// The shortest move a smooth join is made with (mm).
const SHORTEST: f64 = 0.01;
/// The smallest radius of a link's arc, as a share of the cutter's radius, and
/// the ratio of each radius tried to the one before.
const LEAST_TURN: f64 = 0.1;
const TURN_STEP: f64 = 0.7;
/// The radius a machine is taken to hold the link's feed round where no path
/// acceleration says so, as a share of the cutter's radius: what weighs a
/// longer way against a tighter turn (`Weigh`). Of the shares from a fiftieth to
/// one this takes the least time on the benchmark's adaptive parts, or close to
/// it, at every feed from 600 to 6000 mm/min at 500 and 1000 mm/s^2.
const HELD_TURN: f64 = 0.125;
/// The curves of one link looked at against the region, and those of them
/// proven against the committed cuts, at most: for all of it, and to one place
/// on it while there is a nearer one to go to instead.
const LINK_LOOKS: usize = 800;
const LINK_PROOFS: usize = 64;
const PLACE_PROOFS: usize = 3;
/// The work the proof of one proposed stroke may take. A proof that runs out
/// proves nothing, and the join stands as it was.
const PROPOSAL: (u64, u64) = (20_000, 1_000_000);

/// A point and the unit direction of travel through it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Pose {
    pub(super) p: Point,
    pub(super) t: Point,
}

/// Lines and arcs that lead from one place to another, and their length.
#[derive(Clone, Debug)]
pub(super) struct Way {
    pub(super) length: f64,
    pub(super) strokes: Vec<Stroke>,
}

/// What ways at depth are compared by: the time they take, as the length
/// travelled in it at the link's feed v.
///
/// A machine of acceleration a holds v on arcs of radius v^2 / a, `held`, and
/// more. Round a tighter one it goes at sqrt(a r), so its length counts
/// sqrt(held / r) times; at a corner it stops and starts again, which costs it
/// v / a, or `held` of travel. A smooth way is worth taking where it weighs
/// less than the corners it saves.
#[derive(Clone, Copy, Debug)]
pub(super) struct Weigh {
    held: f64,
}
impl Weigh {
    fn stroke(self, s: Stroke) -> f64 {
        let slower = s.arc.map_or(1., |(c, _)| {
            let r = metallic::hypot(s.a[0] - c[0], s.a[1] - c[1]);
            (self.held / r).max(1.).sqrt()
        });
        slower * stroke_length(s)
    }
    fn way(self, strokes: &[Stroke]) -> f64 {
        strokes.iter().map(|s| self.stroke(*s)).sum()
    }
}

/// The angle between two unit directions, 0 to pi.
pub(super) fn turn(u: Point, v: Point) -> f64 {
    let cross = u[0] * v[1] - u[1] * v[0];
    metallic::atan2(cross.abs(), u[0] * v[0] + u[1] * v[1])
}

/// The angle from `u` to `v` turning to the left (`side` 1) or to the right
/// (-1): 0 up to a whole turn. What rounding leaves of a whole turn is none.
fn turned(side: f64, u: Point, v: Point) -> f64 {
    let cross = u[0] * v[1] - u[1] * v[0];
    let angle = metallic::atan2(side * cross, u[0] * v[0] + u[1] * v[1]);
    let angle = if angle < 0. { angle + TAU } else { angle };
    if angle > TAU - 1e-9 { 0. } else { angle }
}

/// The distance from `p` to a stroke, in closed form.
pub(super) fn distance(p: Point, s: Stroke) -> f64 {
    if s.arc.is_some() {
        crate::pocket::point_arc(p, s)
    } else {
        crate::pocket::point_segment(p, s.a, s.b)
    }
}

/// The way over `pieces` (each an arc's centre and sweep, or a line, and where
/// it ends) from `a`, left in the direction `leaves` if there is one, to `b`.
///
/// A piece of no length is left out, and an arc beside a line that turns less
/// than half a degree is left to the line. `None`: a piece is shorter than a
/// move should be, or two moves do not meet along their tangents then (within
/// half the tolerance, so that two ways meet within it).
fn way(
    a: Point,
    leaves: Option<Point>,
    b: Pose,
    pieces: &[(Option<(Point, f64)>, Point)],
) -> Option<Way> {
    let half = 0.5 * TANGENT_DEG.to_radians();
    let mut strokes = vec![];
    let mut at = a;
    for &(arc, end) in pieces {
        strokes.push(Stroke { a: at, b: end, arc });
        at = end;
    }
    let line = strokes
        .iter()
        .any(|s| s.arc.is_none() && stroke_length(*s) >= SHORTEST);
    strokes.retain(|s| match s.arc {
        Some((_, sweep)) => sweep.abs() >= if line { half } else { 1e-9 },
        None => stroke_length(*s) >= 1e-7,
    });
    let mut at = a;
    for s in &mut strokes {
        s.a = at;
        at = s.b;
    }
    strokes.last_mut()?.b = b.p;
    if strokes.iter().any(|s| stroke_length(*s) < SHORTEST) {
        return None;
    }
    let tangent = |u: Point, v: Point| turn(u, v) <= half;
    let joined = strokes
        .windows(2)
        .all(|w| tangent(w[0].tangent(true), w[1].tangent(false)));
    let leaves = leaves.is_none_or(|t| tangent(t, strokes[0].tangent(false)));
    let arrives = tangent(strokes.last()?.tangent(true), b.t);
    (joined && leaves && arrives).then(|| Way {
        length: strokes.iter().map(|s| stroke_length(*s)).sum(),
        strokes,
    })
}

/// The centre of the circle of `radius` that `q` runs along with it on its
/// left (`side` 1) or right (-1).
fn centre(q: Pose, side: f64, radius: f64) -> Point {
    [
        q.p[0] - side * radius * q.t[1],
        q.p[1] + side * radius * q.t[0],
    ]
}
/// The point where the circle about `c` is run along in the direction `u`.
fn on_circle(c: Point, u: Point, side: f64, radius: f64) -> Point {
    [c[0] + side * radius * u[1], c[1] - side * radius * u[0]]
}

/// Every way of one of Dubins' six words from `a` to `b` on arcs of `radius`,
/// the shortest first: arc-line-arc with each arc to either side, and three
/// arcs to alternate sides.
///
/// Arc-line-arc: with c1 and c2 the centres of the two circles and s = 1 or -1
/// for an arc to the left or the right, the line's direction u, with n to its
/// left, leaves the first circle at c1 - s1 r n and meets the second at
/// c2 - s2 r n. Their difference runs along u, so (c2 - c1) . n = (s2 - s1) r,
/// which gives u, and the line's length is (c2 - c1) . u.
///
/// Three arcs: the middle circle touches both others, so its centre is 2 r
/// from c1 and from c2, on one side or the other of the line between them.
pub(super) fn curves(a: Pose, b: Pose, radius: f64) -> Vec<Way> {
    let mut ways = vec![];
    for (s1, s2) in [(1., 1.), (1., -1.), (-1., 1.), (-1., -1.)] {
        let (c1, c2) = (centre(a, s1, radius), centre(b, s2, radius));
        let v = [c2[0] - c1[0], c2[1] - c1[1]];
        let d = metallic::hypot(v[0], v[1]);
        let across: f64 = (s2 - s1) * radius;
        if d < across.abs() {
            continue;
        }
        let u = if d < 1e-9 {
            // One circle: no line, and any direction will do.
            a.t
        } else {
            let along = ((d - across) * (d + across)).max(0.).sqrt();
            [
                (v[0] * along + v[1] * across) / (d * d),
                (v[1] * along - v[0] * across) / (d * d),
            ]
        };
        ways.extend(way(
            a.p,
            Some(a.t),
            b,
            &[
                (
                    Some((c1, s1 * turned(s1, a.t, u))),
                    on_circle(c1, u, s1, radius),
                ),
                (None, on_circle(c2, u, s2, radius)),
                (Some((c2, s2 * turned(s2, u, b.t))), b.p),
            ],
        ));
    }
    for s in [1., -1.] {
        let (c1, c3) = (centre(a, s, radius), centre(b, s, radius));
        let v = [c3[0] - c1[0], c3[1] - c1[1]];
        let d = metallic::hypot(v[0], v[1]);
        if !(1e-9..=4. * radius).contains(&d) {
            continue;
        }
        let high = ((2. * radius - d / 2.) * (2. * radius + d / 2.))
            .max(0.)
            .sqrt();
        for side in [1., -1.] {
            let c2 = [
                (c1[0] + c3[0]) / 2. - side * high * v[1] / d,
                (c1[1] + c3[1]) / 2. + side * high * v[0] / d,
            ];
            // Where two circles touch, and the direction there.
            let touch = |c: Point| {
                let p = [(c[0] + c2[0]) / 2., (c[1] + c2[1]) / 2.];
                let e = [(p[0] - c[0]) / radius, (p[1] - c[1]) / radius];
                (p, [-s * e[1], s * e[0]])
            };
            let ((p1, u1), (p2, u2)) = (touch(c1), touch(c3));
            ways.extend(way(
                a.p,
                Some(a.t),
                b,
                &[
                    (Some((c1, s * turned(s, a.t, u1))), p1),
                    (Some((c2, -s * turned(-s, u1, u2))), p2),
                    (Some((c3, s * turned(s, u2, b.t))), b.p),
                ],
            ));
        }
    }
    ways.sort_by(|x, y| x.length.total_cmp(&y.length));
    ways
}

/// The ways from `a`, left in any direction, to `b`: a line and an arc of
/// `radius` it runs into, to either side; the shortest first.
pub(super) fn arrivals(a: Point, b: Pose, radius: f64) -> Vec<Way> {
    let mut ways = vec![];
    for side in [1., -1.] {
        let c = centre(b, side, radius);
        let v = [c[0] - a[0], c[1] - a[1]];
        let d = metallic::hypot(v[0], v[1]);
        if d < radius {
            continue;
        }
        let across = side * radius;
        let along = ((d - radius) * (d + radius)).max(0.).sqrt();
        let u = [
            (v[0] * along + v[1] * across) / (d * d),
            (v[1] * along - v[0] * across) / (d * d),
        ];
        ways.extend(way(
            a,
            None,
            b,
            &[
                (None, on_circle(c, u, side, radius)),
                (Some((c, side * turned(side, u, b.t))), b.p),
            ],
        ));
    }
    ways.sort_by(|x, y| x.length.total_cmp(&y.length));
    ways
}

/// The arc (or the line) from `p`, left along the unit direction `t`, to `q`.
/// `None`: they are one point, or `q` lies straight behind.
fn arc_along(p: Point, t: Point, q: Point) -> Option<Stroke> {
    let d = [q[0] - p[0], q[1] - p[1]];
    let length = metallic::hypot(d[0], d[1]);
    let (cross, dot) = (t[0] * d[1] - t[1] * d[0], t[0] * d[0] + t[1] * d[1]);
    if length < 1e-9 || (cross.abs() <= 1e-9 * length && dot <= 0.) {
        return None;
    }
    if cross.abs() <= 1e-9 * length {
        return Some(Stroke::line(p, q));
    }
    let s = length * length / (2. * cross);
    Some(Stroke {
        a: p,
        b: q,
        arc: Some((
            [p[0] - s * t[1], p[1] + s * t[0]],
            2. * metallic::atan2(cross, dot),
        )),
    })
}

/// Two arcs (one, where one does it) that leave `a` and arrive at `b` along
/// their directions: the biarc whose two control triangles have equal sides
/// (Bolton, K. M., "Biarc curves", Computer-Aided Design 7, 1975). With d the
/// side, a.p + d a.t and b.p - d b.t are 2 d apart, and the arcs meet half-way
/// between them.
pub(super) fn biarc(a: Pose, b: Pose) -> Option<Vec<Stroke>> {
    let v = [b.p[0] - a.p[0], b.p[1] - a.p[1]];
    let t = [a.t[0] + b.t[0], a.t[1] + b.t[1]];
    let (vv, vt) = (v[0] * v[0] + v[1] * v[1], v[0] * t[0] + v[1] * t[1]);
    // 2 (1 - ta . tb) d^2 + 2 (v . t) d - v . v = 0, solved without taking
    // near numbers from each other where the directions are alike.
    let e = (a.t[0] - b.t[0]) * (a.t[0] - b.t[0]) + (a.t[1] - b.t[1]) * (a.t[1] - b.t[1]);
    let root = (vt * vt + e * vv).sqrt();
    if vv == 0. || vt + root <= 0. {
        return None;
    }
    let d = vv / (vt + root);
    let m = [
        0.5 * (a.p[0] + b.p[0] + d * (a.t[0] - b.t[0])),
        0.5 * (a.p[1] + b.p[1] + d * (a.t[1] - b.t[1])),
    ];
    let first = arc_along(a.p, a.t, m)?;
    let second = arc_along(b.p, [-b.t[0], -b.t[1]], m)?.reversed();
    if let (Some((c, s1)), Some((k, s2))) = (first.arc, second.arc)
        && s1 * s2 > 0.
        && metallic::hypot(c[0] - k[0], c[1] - k[1]) < 1e-9
    {
        return Some(vec![Stroke {
            a: a.p,
            b: b.p,
            arc: Some((c, s1 + s2)),
        }]);
    }
    Some(vec![first, second])
}

/// The direction a move leaves the cutter going in, if it is a feed move at one
/// height that cuts, links or leads.
pub(super) fn flat_heading(curve: &Curve, kind: MoveKind) -> Option<Point> {
    (matches!(kind, MoveKind::Cut | MoveKind::Link | MoveKind::Lead)
        && curve.start()[2] == curve.end()[2])
        .then(|| flat_stroke(curve))
        .flatten()
        .and_then(|s| end_tangent(&s))
}

/// One corner between two cuts rounded: how much of the stroke before and of
/// the one after it takes the place of (mm), the arcs, and how far from the
/// corner what is left out reaches.
struct Rounding {
    before: f64,
    after: f64,
    strokes: Vec<Stroke>,
    corner: Point,
    reach: f64,
}

impl EngagementFrontPlan {
    /// The radius of the tightest turn the machine holds `feed_mm_min` round,
    /// v^2 / a. `None`: no path acceleration was declared.
    pub(super) fn turning_radius(&self, feed_mm_min: f64) -> Option<f64> {
        let speed = feed_mm_min / 60.;
        self.path_acceleration.map(|a| speed * speed / a)
    }
    /// The feed of a move that asks for `feed`: on an arc of radius r no more
    /// than sqrt(a r), in whole mm/min rounded down, which is what the machine
    /// would slow to by itself.
    pub(super) fn held_feed(&self, curve: &Curve, feed: f64) -> f64 {
        let (
            Some(a),
            Curve::Arc {
                start,
                center,
                plane: crate::motion::Plane::Xy,
                ..
            }
            | Curve::Helix {
                start,
                center,
                plane: crate::motion::Plane::Xy,
                ..
            },
        ) = (self.path_acceleration, curve)
        else {
            return feed;
        };
        let radius = metallic::hypot(start[0] - center[0], start[1] - center[1]);
        let most = 60. * (a * radius).sqrt();
        if feed <= most * (1. + 1e-9) {
            feed
        } else if most >= 1. {
            most.floor()
        } else {
            most
        }
    }
    /// The end of a link that leads onto a cut and keeps the cutting feed.
    pub(super) fn onto_mm(&self) -> f64 {
        self.step_mm(self.layer.as_ref().unwrap().g.c)
    }
    /// The planner stands where the queue ends.
    pub(super) fn stand(&mut self) {
        if let Some((curve, kind, _)) = self.pending.back() {
            self.position = curve.end();
            self.heading = flat_heading(curve, *kind);
        }
    }
    /// The queued move `i` as a stroke, if it is a feed move at this level.
    fn stroke_at(&self, i: usize) -> Option<Stroke> {
        let (curve, kind, _) = self.pending.get(i)?;
        (matches!(kind, MoveKind::Cut | MoveKind::Link | MoveKind::Lead)
            && curve.start()[2] == self.z
            && curve.end()[2] == self.z)
            .then(|| flat_stroke(curve))
            .flatten()
    }
    /// The bound the exact proof finds for the contact along `s`, if it is
    /// within `limit`, with what `scene` holds cleared.
    fn bound_along(
        &self,
        scene: &EngagementScene,
        s: Stroke,
        kind: MoveKind,
        limit: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<f64>, String> {
        let motion = Motion {
            kind,
            ..self.link_motion(s)
        };
        #[cfg(test)]
        if super::tests::review_reasons(&motion).is_some() {
            return Ok(None);
        }
        let options = EngagementOptions {
            max_nodes: PROPOSAL.0,
            max_work: PROPOSAL.1,
            ..Default::default()
        };
        let report = scene.check_leading(&motion, self.r, limit, options, cancel)?;
        Ok((report.status == EngagementStatus::Bounded).then_some(report.upper_angle_deg))
    }
    /// The limit every cutting and link stroke is proven within (degrees).
    fn contact_limit(&self) -> f64 {
        let corner = self.max_corner_engagement_deg.unwrap_or(180.);
        self.report.engagement_limit_deg.min(corner)
    }
    /// Count a bound proven for a queued stroke.
    fn count_bound(&mut self, upper: f64) {
        if upper > self.report.proven_max_engagement_deg {
            self.report.proven_max_engagement_deg = upper;
            self.report.proven_max_engagement_mm = self.r * (1. - upper.to_radians().cos());
        }
    }

    /// Finish the pass queued since `from` (its points `pts`): end it where
    /// its contact ends, and round its corners.
    pub(super) fn smooth_pass(
        &mut self,
        stock: &Stock,
        from: usize,
        pts: &[Point],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        self.end_at_contact(stock, from, cancel)?;
        self.smooth_corners(stock, from, pts, cancel)
    }

    /// End the pass queued since `from` where the exact proof last finds
    /// contact. The steering grid ends it at a whole step, up to one beyond
    /// that, and what it runs on through air brings it closer to a wall or to
    /// uncut stock for nothing: the link that leaves it has the less room to
    /// turn. What is left out meets nothing, so it cleared nothing, and what is
    /// left of the last stroke is a part of a stroke that was proven.
    fn end_at_contact(
        &mut self,
        stock: &Stock,
        from: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        const MOST_LEFT_OUT: usize = 4;
        let all = self.pending.len();
        let Some(first) = (from..all).find(|&i| self.pending[i].1 == MoveKind::Cut) else {
            return Ok(());
        };
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        // What is cleared before each of the last strokes.
        let mut before = VecDeque::new();
        for i in from..all {
            before.push_back(scene.mark());
            if before.len() > MOST_LEFT_OUT + 1 {
                before.pop_front();
            }
            if let Some(s) = self.stroke_at(i) {
                self.sweep_along(&mut scene, s)?;
            }
        }
        let mut end = all;
        let mut last = None;
        while let Some(mark) = before.pop_back() {
            let i = end - 1;
            if self.pending[i].1 != MoveKind::Cut {
                break;
            }
            let Some(s) = self.stroke_at(i) else { break };
            scene.restore(mark);
            if self.meets_nothing(&scene, s, cancel)? {
                if i == first {
                    break;
                }
                end = i;
                continue;
            }
            // How much of it is needed: halved down to a sixty-fourth.
            let (mut short, mut enough) = (0., 1.);
            for _ in 0..6 {
                let middle = 0.5 * (short + enough);
                let mark = scene.mark();
                self.sweep_along(&mut scene, stroke_part(s, 0., middle))?;
                if self.meets_nothing(&scene, stroke_part(s, middle, 1.), cancel)? {
                    enough = middle;
                } else {
                    short = middle;
                }
                scene.restore(mark);
            }
            let length = stroke_length(s);
            if (1. - enough) * length > 0.01 * self.r && enough * length >= SHORTEST {
                last = Some(stroke_part(s, 0., enough));
            }
            break;
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        for (curve, _, _) in self.pending.drain(end..) {
            self.report.certified_strokes -= 1;
            self.report.engagement_proved_strokes -= 1;
            if matches!(curve, Curve::Arc { .. }) {
                self.report.arcs -= 1;
            }
        }
        if let Some(s) = last {
            self.pending[end - 1].0 = s.curve(self.z);
        }
        Ok(())
    }

    /// The corner where `next` begins rounded by a biarc from a point of the
    /// stroke `before` it (`None`: a move that stays whole, which arrives in
    /// the direction `heading`) to one of `next`, as large as keeps the path
    /// within half the tolerance it is fitted to its points with (`CORNER_SHARE`).
    ///
    /// A corner of angle w cut off at the distance t each way leaves its tip
    /// t tan(w/4) away, which is how t is chosen; the points the strokes stand
    /// for are then held to the tolerance themselves, and the arcs to the
    /// strokes they replace. `None`: no such arcs, or none inside the region.
    fn rounding(
        &self,
        before: Option<Stroke>,
        heading: Point,
        next: Stroke,
        pts: &[Point],
    ) -> Option<Rounding> {
        let c = self.layer.as_ref().unwrap().g.c;
        let tolerance = CORNER_SHARE * FIT_FRACTION * c;
        let corner = next.a;
        let angle = turn(heading, next.tangent(false));
        // Something of a stroke is left between the corners at its two ends.
        let room = |s: Stroke| 0.45 * (stroke_length(s) - 2. * SHORTEST);
        let most = before
            .map_or(f64::INFINITY, room)
            .min(room(next))
            .min(tolerance / metallic::tan(angle / 4.));
        for share in [1., 0.5, 0.25, 0.125] {
            let t = share * most;
            if t < SHORTEST {
                return None;
            }
            let kept = before.map(|s| stroke_part(s, 0., 1. - t / stroke_length(s)));
            let rest = stroke_part(next, t / stroke_length(next), 1.);
            let from = Pose {
                p: kept.map_or(corner, |s| s.b),
                t: kept.map_or(heading, |s| s.tangent(true)),
            };
            let to = Pose {
                p: rest.a,
                t: rest.tangent(false),
            };
            let Some(strokes) = biarc(from, to) else {
                continue;
            };
            let near = |p: Point, of: &[Stroke]| {
                of.iter()
                    .any(|s| distance(p, *s) <= tolerance * (1. + 1e-9))
            };
            let old: Vec<Stroke> = before.into_iter().chain([next]).collect();
            let new: Vec<Stroke> = kept
                .into_iter()
                .chain(strokes.clone())
                .chain([rest])
                .collect();
            let good = |s: &Stroke| {
                stroke_length(*s) >= SHORTEST
                    && s.arc.is_none_or(|(k, _)| {
                        metallic::hypot(s.a[0] - k[0], s.a[1] - k[1]) >= 0.5 * c
                    })
                    && (1..8).all(|i| near(stroke_part(*s, 0., i as f64 / 8.).b, &old))
                    && self.guides.stroke_geometry_fits_radius(*s, self.r)
            };
            let held = |p: &Point| {
                metallic::hypot(p[0] - corner[0], p[1] - corner[1]) > t + tolerance
                    || near(*p, &new)
            };
            if strokes.iter().all(good) && pts.iter().all(held) {
                return Some(Rounding {
                    before: if before.is_some() { t } else { 0. },
                    after: t,
                    strokes,
                    corner,
                    reach: t,
                });
            }
        }
        None
    }

    /// Round the corners between the cuts queued since `from`, whose points
    /// are `pts`, within half the tolerance the path is fitted with.
    ///
    /// A pass is steered by steps and fitted with lines and arcs as long as its
    /// points allow, so a stroke can overrun the point where the path begins to
    /// turn, and the next then leaves at an angle; so does one that follows a
    /// stretch planned again. Neither is a corner of the part: a wall pass,
    /// whose corners are, is not looked at here.
    ///
    /// The strokes left change by what they no longer pass over at a corner.
    /// Every arc put in is proven within the engagement limit, and so is every
    /// stroke that comes near enough to a corner left out before it for its
    /// proof to have used it (as in `proven_without`). Where one is not, the
    /// corner before it stays, and the pass is proven on from there. A pass with
    /// entry motion in it, whose wider bound rests on what was cleared before
    /// it, stays as it is.
    pub(super) fn smooth_corners(
        &mut self,
        stock: &Stock,
        from: usize,
        pts: &[Point],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let all = self.pending.len();
        let Some(first) = (from..all).find(|&i| self.pending[i].1 == MoveKind::Cut) else {
            return Ok(());
        };
        let Some(cuts) = (first..all)
            .map(|i| {
                let plain = self.pending[i].1 == MoveKind::Cut && self.pending[i].2.is_none();
                plain.then(|| self.stroke_at(i)).flatten()
            })
            .collect::<Option<Vec<Stroke>>>()
        else {
            return Ok(());
        };
        // The entry motion the pass goes on from, a helix's floor say, stays
        // whole. (A link is joined to the pass by `smooth_way`.)
        let lead = first
            .checked_sub(1)
            .filter(|&i| i >= from && self.pending[i].1 == MoveKind::Lead)
            .and_then(|i| self.stroke_at(i))
            .filter(|s| s.b == cuts[0].a)
            .and_then(|s| end_tangent(&s));
        let mut corners: Vec<Option<Rounding>> = vec![];
        for (j, &next) in cuts.iter().enumerate() {
            if j.is_multiple_of(64) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let before = j.checked_sub(1).map(|i| cuts[i]);
            let heading = before.map_or(lead, |s| end_tangent(&s));
            corners.push(
                heading
                    .filter(|t| turn(*t, next.tangent(false)) > CORNER_DEG.to_radians())
                    .and_then(|t| self.rounding(before, t, next, pts)),
            );
        }
        if corners.iter().all(Option::is_none) {
            return Ok(());
        }
        // What is left of stroke `j`.
        let left = |corners: &[Option<Rounding>], j: usize| {
            let length = stroke_length(cuts[j]);
            let start = corners[j].as_ref().map_or(0., |k| k.after);
            let end = corners
                .get(j + 1)
                .and_then(Option::as_ref)
                .map_or(0., |k| k.before);
            if start == 0. && end == 0. {
                cuts[j]
            } else {
                stroke_part(cuts[j], start / length, 1. - end / length)
            }
        };
        let tolerance = self.op.tolerance_mm;
        let near = 2. * self.r + 64. * tolerance;
        let limit = self.contact_limit();
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        for i in from..first {
            if let Some(s) = self.stroke_at(i) {
                self.sweep_along(&mut scene, s)?;
            }
        }
        let mut marks = vec![];
        let (mut j, mut upper) = (0, 0f64);
        // Each corner is given up at most once; the work that may cost is
        // bounded as well.
        let mut proofs = 4 * cuts.len() + 64;
        while j < cuts.len() {
            marks.push(scene.mark());
            let arcs = corners[j].as_ref().map_or(&[][..], |k| &k.strokes);
            let rest = left(&corners, j);
            let mut proven = true;
            for (n, &s) in arcs.iter().chain([&rest]).enumerate() {
                let bounds = s.curve(0.).prepare(tolerance)?.bounds();
                let used = n < arcs.len()
                    || corners[..=j].iter().flatten().any(|k| {
                        (0..2).all(|x| {
                            bounds.min[x] <= k.corner[x] + k.reach + near
                                && k.corner[x] - k.reach <= bounds.max[x] + near
                        })
                    });
                if used {
                    if proofs == 0 {
                        scene.restore(committed);
                        self.proof = Some((scene, cursor));
                        return Ok(());
                    }
                    proofs -= 1;
                    match self.bound_along(&scene, s, MoveKind::Cut, limit, cancel)? {
                        Some(bound) => upper = upper.max(bound),
                        None => {
                            proven = false;
                            break;
                        }
                    }
                }
                self.sweep_along(&mut scene, s)?;
            }
            if proven {
                j += 1;
                continue;
            }
            // Back to before the last corner rounded: it stays one.
            let Some(k) = (0..=j).rev().find(|&k| corners[k].is_some()) else {
                scene.restore(committed);
                self.proof = Some((scene, cursor));
                return Ok(());
            };
            corners[k] = None;
            j = k.saturating_sub(1);
            marks.truncate(j + 1);
            scene.restore(marks.pop().expect("a mark for every stroke so far"));
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        let rounded = corners.iter().flatten().count();
        if rounded == 0 {
            return Ok(());
        }
        let z = self.z;
        self.pending.truncate(first);
        for j in 0..cuts.len() {
            for &s in corners[j].iter().flat_map(|k| &k.strokes) {
                self.report.certified_strokes += 1;
                self.report.engagement_proved_strokes += 1;
                self.report.arcs += usize::from(s.arc.is_some());
                self.pending.push_back((s.curve(z), MoveKind::Cut, None));
            }
            let rest = left(&corners, j);
            self.pending.push_back((rest.curve(z), MoveKind::Cut, None));
        }
        self.report.rounded_corners += rounded;
        self.count_bound(upper);
        Ok(())
    }

    /// The area of material on the steering grid a cutter going along
    /// `strokes` takes that it does not cover where it sets out (mm2).
    fn grid_takes(&self, strokes: &[Stroke]) -> f64 {
        let layer = self.layer.as_ref().unwrap();
        let (r, c) = (self.r, layer.g.c);
        let step = self.step_mm(c);
        let mut cells = vec![];
        let mut taken = 0.;
        for &s in strokes {
            let n = (stroke_length(s) / step).ceil().max(1.) as usize;
            let mut before = s.a;
            for i in 1..=n {
                let p = stroke_part(s, 0., i as f64 / n as f64).b;
                layer.gather(p, r + c, &mut cells);
                taken += fresh_cells(&cells, before, p, r, c) * c * c;
                before = p;
            }
        }
        taken
    }

    /// Whether a way may be inside the region, by the steering grid: near every
    /// point of it, a few cells apart, is a centre the grid allows. The grid
    /// keeps its centres about two cells further from the walls than the cutter
    /// needs, so a way right along one passes, and one that leaves the region
    /// by more does not: it need not be asked of every wall.
    fn grid_admits(&self, strokes: &[Stroke]) -> bool {
        let layer = self.layer.as_ref().unwrap();
        let c = layer.g.c;
        let near = |p: Point| {
            let d = 4. * c;
            [[0., 0.], [d, 0.], [-d, 0.], [0., d], [0., -d]]
                .iter()
                .any(|o| layer.allowed_at([p[0] + o[0], p[1] + o[1]]))
        };
        strokes.iter().all(|&s| {
            let n = (stroke_length(s) / (4. * c)).ceil().max(1.) as usize;
            (0..=n).all(|i| near(stroke_part(s, 0., i as f64 / n as f64).b))
        })
    }

    /// A way from `from` (left in the direction it holds, if any) through
    /// `through`, or as few of its places as need be, to the last of them, on
    /// arcs of `radii`: no longer than `most`, weighing no more than `worth`,
    /// inside the region, and proven within the engagement limit after what
    /// `scene` holds cleared.
    /// With `clear_only` the steering grid must have nothing on it either.
    /// Returns the way and the largest bound proven; `scene` is left as it was.
    ///
    /// Each piece goes on to the farthest place one is proven to (a link found
    /// round a corner of uncut stock need not pass the places it was found
    /// over), by the way that weighs least of those proven.
    #[allow(clippy::too_many_arguments)]
    fn smooth_through(
        &self,
        scene: &mut EngagementScene,
        from: (Point, Option<Point>),
        through: &[Pose],
        radii: &[f64],
        (most, weigh, worth): (f64, Weigh, f64),
        clear_only: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Vec<Stroke>, f64)>, String> {
        let limit = self.contact_limit();
        let set_out = scene.mark();
        let goal = through.last().expect("a place to go to").p;
        let (mut looks, mut proofs) = (LINK_LOOKS / 2, LINK_PROOFS / 2);
        let (mut at, mut heading) = from;
        let mut found: Vec<Stroke> = vec![];
        let (mut length, mut weight, mut upper) = (0., 0., 0f64);
        let mut next = 0;
        while next < through.len() {
            let mut taken = None;
            'places: for i in (next..through.len()).rev() {
                let to = through[i];
                let left = metallic::hypot(goal[0] - to.p[0], goal[1] - to.p[1]);
                let mut here = if i > next { PLACE_PROOFS } else { usize::MAX };
                if cancel.is_cancelled() {
                    return Err("engagement_front planning cancelled".into());
                }
                let mut ways: Vec<(f64, Way)> = radii
                    .iter()
                    .flat_map(|&radius| match heading {
                        Some(t) => curves(Pose { p: at, t }, to, radius),
                        None => arrivals(at, to, radius),
                    })
                    .map(|way| (weigh.way(&way.strokes), way))
                    .filter(|(w, way)| {
                        length + way.length + left <= most && weight + w + left <= worth
                    })
                    .collect();
                ways.sort_by(|x, y| x.0.total_cmp(&y.0));
                for (_, way) in ways {
                    if looks == 0 || proofs == 0 {
                        break 'places;
                    }
                    if here == 0 {
                        continue 'places;
                    }
                    if !self.grid_admits(&way.strokes) {
                        continue;
                    }
                    looks -= 1;
                    let fits = |s: &Stroke| self.guides.stroke_geometry_fits_radius(*s, self.r);
                    if !way.strokes.iter().all(fits)
                        || (clear_only && self.grid_takes(&way.strokes) > 0.)
                    {
                        continue;
                    }
                    proofs -= 1;
                    here -= 1;
                    let before = scene.mark();
                    let mut bound = Some(0f64);
                    for &s in &way.strokes {
                        let one = self.bound_along(scene, s, MoveKind::Link, limit, cancel)?;
                        bound = bound.zip(one).map(|(a, b)| a.max(b));
                        if bound.is_none() {
                            break;
                        }
                        self.sweep_along(scene, s)?;
                    }
                    if let Some(bound) = bound {
                        upper = upper.max(bound);
                        taken = Some((i, way));
                        break 'places;
                    }
                    scene.restore(before);
                }
            }
            let Some((i, way)) = taken else {
                scene.restore(set_out);
                return Ok(None);
            };
            length += way.length;
            weight += weigh.way(&way.strokes);
            found.extend(way.strokes);
            (at, heading) = (through[i].p, Some(through[i].t));
            next = i + 1;
        }
        scene.restore(set_out);
        Ok(Some((found, upper)))
    }

    /// Replace the straight links at depth that lead to the pass queued since
    /// `base` by lines and arcs that leave the pass before along its tangent
    /// and meet this one along its own (`curves`; after a descent, left in any
    /// direction, `arrivals`). `pts` are the points the pass was planned over,
    /// which mark the grid again after the way to it.
    ///
    /// **Which curve.** The one that takes least time (`Weigh`; round a corner,
    /// for each piece of the way) of those proven, on radii from the cutter's
    /// own, or v^2 / a at the link's feed where a path acceleration is declared
    /// and that is more, down to a tenth of the cutter's, or to v^2 / a where
    /// that is less: first of those that take nothing off the steering grid,
    /// then of those that graze stock within the limit, as a straight link may.
    /// None is taken that takes longer than the straight one with its stops,
    /// and none longer than a link may be at all before the cutter lifts
    /// instead (`choose_approach`). An arc tighter than v^2 / a runs at the
    /// feed the machine holds round it (`held_feed`).
    ///
    /// **What is proven** is what a straight link proves, along the curve: the
    /// whole of it keeps the cutter in the region, its contact is within the
    /// engagement limit after the cuts committed, what `link` feeds fast is
    /// empty, and the pass after it is proven again without the straight way
    /// where it comes near that (`proven_without`). The grid is marked along
    /// the way that is queued, not along the one it replaced.
    ///
    /// Where no curve is proven the straight links stand and are counted
    /// (`sharp_links`). What an error leaves is the caller's to roll back.
    pub(super) fn smooth_way(
        &mut self,
        stock: &Stock,
        base: &PassMark,
        pts: &[Point],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let r = self.r;
        let cuts = |kind: MoveKind| matches!(kind, MoveKind::Cut | MoveKind::Lead);
        let Some(first) = (base.pending..self.pending.len())
            .find(|&i| cuts(self.pending[i].1) && self.stroke_at(i).is_some())
        else {
            return Ok(());
        };
        let mut at = first;
        while at > base.pending && self.pending[at - 1].1 == MoveKind::Link {
            at -= 1;
        }
        // The straight legs, whole: a link feed splits them.
        let mut legs: Vec<Stroke> = vec![];
        for s in (at..first).filter_map(|i| self.stroke_at(i)) {
            match legs.last_mut() {
                Some(leg) if turn(leg.tangent(true), s.tangent(false)) < 1e-9 => leg.b = s.b,
                _ => legs.push(s),
            }
        }
        let (Some(way_in), Some(leg)) = (self.stroke_at(first), legs.first()) else {
            return Ok(());
        };
        let start = leg.a;
        // After a descent the cutter stands still: it may leave in any direction.
        let heading = self.heading.filter(|_| at == base.pending);
        let goal = Pose {
            p: way_in.a,
            t: way_in.tangent(false),
        };
        let tangent = |u: Point, v: Point| turn(u, v) <= TANGENT_DEG.to_radians();
        if heading.is_none_or(|t| tangent(t, leg.tangent(false)))
            && legs
                .windows(2)
                .all(|w| tangent(w[0].tangent(true), w[1].tangent(false)))
            && tangent(legs[legs.len() - 1].tangent(true), goal.t)
        {
            self.report.smooth_links += 1;
            return Ok(());
        }
        // The grid as it is when the link is made.
        self.layer.as_mut().unwrap().undo(base.journal);
        let mut through: Vec<Pose> = legs
            .windows(2)
            .filter_map(|w| {
                let (u, v) = (w[0].tangent(true), w[1].tangent(false));
                let sum = [u[0] + v[0], u[1] + v[1]];
                let l = metallic::hypot(sum[0], sum[1]);
                (l > 1e-3).then(|| Pose {
                    p: w[1].a,
                    t: [sum[0] / l, sum[1] / l],
                })
            })
            .collect();
        through.push(goal);
        let straight: f64 = legs.iter().map(|s| stroke_length(*s)).sum();
        let held = self.turning_radius(self.link_feed.unwrap_or(self.op.feed_mm_min));
        let weigh = Weigh {
            held: held.unwrap_or(HELD_TURN * r),
        };
        // The corners a smooth way saves: where the links begin, between them
        // and where the pass does.
        let arrives = legs[1..].iter().map(|s| s.tangent(false)).chain([goal.t]);
        let corners = heading
            .iter()
            .map(|t| turn(*t, legs[0].tangent(false)))
            .chain(
                legs.iter()
                    .zip(arrives)
                    .map(|(s, t)| turn(s.tangent(true), t)),
            )
            .filter(|angle| *angle > TANGENT_DEG.to_radians())
            .count();
        let worth = straight + corners as f64 * weigh.held;
        let most = (18. * r).max(straight);
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        for i in base.pending..at {
            if let Some(s) = self.stroke_at(i) {
                self.sweep_along(&mut scene, s)?;
            }
        }
        // Entry motion in the pass rests on what was cleared before it: the
        // straight way may only go where it cleared nothing.
        let mut replace = true;
        if (first..self.pending.len()).any(|i| self.pending[i].1 == MoveKind::Lead) {
            let mark = scene.mark();
            for &leg in &legs {
                replace = replace && self.meets_nothing(&scene, leg, cancel)?;
                self.sweep_along(&mut scene, leg)?;
            }
            scene.restore(mark);
        }
        let mut found = None;
        if replace {
            let from = (start, heading);
            let least = held.map_or(LEAST_TURN * r, |turn| {
                turn.min(LEAST_TURN * r).max(SHORTEST)
            });
            // (No wider than a pass's own arcs: beyond that an arc is a line.)
            let mut radii = vec![held.map_or(r, |turn| turn.clamp(r, 1000. * r))];
            while radii[radii.len() - 1] > least {
                radii.push((TURN_STEP * radii[radii.len() - 1]).max(least));
            }
            for clear_only in [true, false] {
                found = self.smooth_through(
                    &mut scene,
                    from,
                    &through,
                    &radii,
                    (most, weigh, worth),
                    clear_only,
                    cancel,
                )?;
                if found.is_some() {
                    break;
                }
            }
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        let mut smooth = false;
        if let Some((strokes, upper)) = found {
            let report = self.report.clone();
            let rest = self.pending.split_off(first);
            let old = self.pending.split_off(at);
            // Each leg was certified once, and each move of one proven.
            self.report.certified_strokes -= if self.link_feed.is_none() {
                old.len()
            } else {
                legs.len()
            };
            self.report.engagement_proved_strokes -= old.len();
            for (curve, _, feed) in &old {
                let length = flat_stroke(curve).map_or(0., stroke_length);
                self.count_link_feed(*feed, length, -1.);
            }
            // The last step before the cut, over as many strokes as it takes,
            // keeps the cutting feed.
            let mut onto = self.onto_mm();
            let ends: Vec<f64> = strokes
                .iter()
                .rev()
                .map(|s| {
                    let share = onto.min(stroke_length(*s));
                    onto -= share;
                    share
                })
                .collect();
            for (s, onto) in strokes.iter().zip(ends.into_iter().rev()) {
                self.report.certified_strokes += 1;
                self.report.arcs += usize::from(s.arc.is_some());
                self.link(stock, *s, onto, cancel)?;
            }
            let links = self.pending.len();
            self.report.engagement_proved_strokes += links - at;
            self.count_bound(upper);
            self.pending.extend(rest.iter().cloned());
            smooth = self.proven_without(stock, base.pending, links, &legs, cancel)?;
            if !smooth {
                self.pending.truncate(at);
                self.pending.extend(old);
                self.pending.extend(rest);
                self.report = report;
            }
        }
        if smooth {
            self.report.smooth_links += 1;
        } else {
            self.report.sharp_links += 1;
        }
        let links: Vec<Curve> = self
            .pending
            .iter()
            .skip(at)
            .take_while(|(_, kind, _)| *kind == MoveKind::Link)
            .map(|(curve, _, _)| curve.clone())
            .collect();
        self.mark_along(&links, cancel)?;
        let layer = self.layer.as_mut().unwrap();
        for (i, p) in pts.iter().enumerate().skip(1) {
            if i.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            layer.cut(*p, r);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// xorshift64*: values in 0 to 1, the same on every machine.
    struct Random(u64);
    impl Random {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
        }
        fn pose(&mut self) -> Pose {
            let angle = TAU * self.next();
            Pose {
                p: [12. * self.next(), 12. * self.next()],
                t: [angle.cos(), angle.sin()],
            }
        }
    }

    /// A pose moved `angle` along a circle of `radius` to the `side`.
    fn along(q: Pose, side: f64, radius: f64, angle: f64) -> Pose {
        let c = [
            q.p[0] - side * radius * q.t[1],
            q.p[1] + side * radius * q.t[0],
        ];
        let (sin, cos) = (side * angle).sin_cos();
        let spin = |v: Point| [v[0] * cos - v[1] * sin, v[0] * sin + v[1] * cos];
        let e = spin([q.p[0] - c[0], q.p[1] - c[1]]);
        Pose {
            p: [c[0] + e[0], c[1] + e[1]],
            t: spin(q.t),
        }
    }
    /// The angle from `u` to `v` turning to the `side`, by whole angles.
    fn swing(side: f64, u: Point, v: Point) -> f64 {
        (side * (v[1].atan2(v[0]) - u[1].atan2(u[0]))).rem_euclid(TAU)
    }
    /// The zeros of `f` between 0 and a whole turn, by scan and bisection.
    fn zeros(f: impl Fn(f64) -> f64) -> Vec<f64> {
        const STEPS: usize = 20_000;
        let at = |i: usize| TAU * i as f64 / STEPS as f64;
        let mut found = vec![];
        for i in 0..STEPS {
            let (mut low, mut high) = (at(i), at(i + 1));
            let sign = f(low);
            if sign * f(high) > 0. {
                continue;
            }
            for _ in 0..60 {
                let middle = 0.5 * (low + high);
                if sign * f(middle) > 0. {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            found.push(0.5 * (low + high));
        }
        found
    }
    /// Every way of the six words from `a` to `b`, as the three lengths of its
    /// pieces, found without their closed forms: the first arc is scanned for
    /// where the rest fits.
    fn by_scan(a: Pose, b: Pose, r: f64) -> Vec<[f64; 3]> {
        let mut found = vec![];
        for (s1, s2) in [(1., 1.), (1., -1.), (-1., 1.), (-1., -1.)] {
            let c = [b.p[0] - s2 * r * b.t[1], b.p[1] + s2 * r * b.t[0]];
            // How far the last circle's centre is to the left of the line,
            // which must be its radius to the side it turns.
            let left = |t: f64| {
                let q = along(a, s1, r, t);
                (c[1] - q.p[1]) * q.t[0] - (c[0] - q.p[0]) * q.t[1] - s2 * r
            };
            for t in zeros(left) {
                let q = along(a, s1, r, t);
                let line = (c[0] - q.p[0]) * q.t[0] + (c[1] - q.p[1]) * q.t[1];
                if line >= 0. {
                    found.push([r * t, line, r * swing(s2, q.t, b.t)]);
                }
            }
        }
        for s in [1., -1.] {
            let c = [b.p[0] - s * r * b.t[1], b.p[1] + s * r * b.t[0]];
            let middle = |t: f64| {
                let q = along(a, s, r, t);
                [q.p[0] + s * r * q.t[1], q.p[1] - s * r * q.t[0]]
            };
            let gap = |t: f64| (middle(t)[0] - c[0]).hypot(middle(t)[1] - c[1]) - 2. * r;
            for t in zeros(gap) {
                let q = along(a, s, r, t);
                let m = middle(t);
                // The direction where the middle circle meets the last.
                let e = [(c[0] - m[0]) / (2. * r), (c[1] - m[1]) / (2. * r)];
                let u = [s * e[1], -s * e[0]];
                found.push([r * t, r * swing(-s, q.t, u), r * swing(s, u, b.t)]);
            }
        }
        found
    }

    /// A way as asked for: connected end to end from `a` to `b`, tangent at
    /// both ends (`leaves`: in this direction) and between its moves, and its
    /// arcs of this radius.
    fn is_joined(way: &Way, a: Point, leaves: Option<Point>, b: Pose, radius: f64) {
        let s = &way.strokes;
        assert_eq!((s[0].a, s[s.len() - 1].b), (a, b.p));
        let degree = 1f64.to_radians();
        for w in s.windows(2) {
            assert_eq!(w[0].b, w[1].a);
            assert!(turn(w[0].tangent(true), w[1].tangent(false)) <= degree);
        }
        if let Some(t) = leaves {
            assert!(turn(t, s[0].tangent(false)) <= degree, "{way:?}");
        }
        assert!(turn(s[s.len() - 1].tangent(true), b.t) <= degree, "{way:?}");
        for s in s {
            assert!(stroke_length(*s) >= SHORTEST);
            s.curve(0.).prepare(1e-6).unwrap();
            if let Some((c, _)) = s.arc {
                assert!(((s.a[0] - c[0]).hypot(s.a[1] - c[1]) - radius).abs() < 1e-6);
            }
        }
        let length: f64 = s.iter().map(|s| stroke_length(*s)).sum();
        assert!((length - way.length).abs() < 1e-9);
    }

    #[test]
    fn the_curves_are_the_shortest_of_the_six_words() {
        // A way with a piece too short to be a move (or an arc of under half a
        // degree, left to the line beside it) is given up or straightened, so
        // the shortest is asked for among those with none, and allowed to be
        // no shorter than the shortest of all but for that.
        let mut random = Random(0x9E37_79B9_7F4A_7C15);
        let mut words = [0; 2];
        for _ in 0..120 {
            let (a, b) = (random.pose(), random.pose());
            let radius = 0.4 + 3.6 * random.next();
            let found = curves(a, b, radius);
            for way in &found {
                is_joined(way, a.p, Some(a.t), b, radius);
            }
            assert!(found.windows(2).all(|w| w[0].length <= w[1].length));
            let scanned = by_scan(a, b, radius);
            let total = |w: &[f64; 3]| w.iter().sum::<f64>();
            let plain = 2. * SHORTEST + radius * 1f64.to_radians();
            let least = |all: &mut dyn Iterator<Item = &[f64; 3]>| {
                all.map(total).fold(f64::INFINITY, f64::min)
            };
            let any = least(&mut scanned.iter());
            let clean = least(&mut scanned.iter().filter(|w| w.iter().all(|l| *l > plain)));
            let best = found[0].length;
            assert!(
                best <= clean + 1e-6,
                "{best} over {clean}: {a:?} {b:?} {radius}"
            );
            assert!(best >= any - 1e-2 * radius, "{best} under {any}");
            words[usize::from(found[0].strokes.iter().all(|s| s.arc.is_some()))] += 1;
        }
        // Both kinds came up as the shortest.
        assert!(words.iter().all(|n| *n > 0), "{words:?}");
    }

    #[test]
    fn an_arrival_from_rest_is_the_shorter_line_and_arc() {
        let mut random = Random(77);
        let mut found = 0;
        for _ in 0..200 {
            let (a, b) = (random.pose().p, random.pose());
            let radius = 0.4 + 3.6 * random.next();
            let ways = arrivals(a, b, radius);
            for way in &ways {
                is_joined(way, a, None, b, radius);
            }
            // Back from `b` along either circle to where the line from `a`
            // runs along it.
            let mut least = f64::INFINITY;
            for side in [1., -1.] {
                let back = |q: f64| along(b, side, radius, -q);
                let off = |q: f64| {
                    let p = back(q);
                    (p.p[0] - a[0]) * p.t[1] - (p.p[1] - a[1]) * p.t[0]
                };
                for q in zeros(off) {
                    let p = back(q);
                    let line = (p.p[0] - a[0]) * p.t[0] + (p.p[1] - a[1]) * p.t[1];
                    let plain = 2. * SHORTEST + radius * 1f64.to_radians();
                    if line > plain && radius * q > plain {
                        least = least.min(line + radius * q);
                    }
                }
            }
            let Some(best) = ways.first() else {
                assert!(least.is_infinite(), "{least}: {a:?} {b:?} {radius}");
                continue;
            };
            assert!(best.length <= least + 1e-6, "{} over {least}", best.length);
            found += 1;
        }
        assert!(found > 100, "{found}");
    }

    #[test]
    fn a_straight_way_on_is_a_line_and_a_u_turn_costs_its_loops() {
        let east = [1., 0.];
        let a = Pose {
            p: [0., 0.],
            t: east,
        };
        let ahead = &curves(
            a,
            Pose {
                p: [5., 0.],
                t: east,
            },
            1.,
        )[0];
        assert_eq!(ahead.strokes.len(), 1);
        assert!(ahead.strokes[0].arc.is_none() && ahead.length == 5.);
        // To the place 2 r to the side, facing back: half a circle.
        let back = &curves(
            a,
            Pose {
                p: [0., 2.],
                t: [-1., 0.],
            },
            1.,
        )[0];
        assert_eq!(back.strokes.len(), 1, "{back:?}");
        assert!((back.length - PI).abs() < 1e-9);
        // To a place behind, facing the same way: round both ends, a turn and
        // twice the way between the circles less once.
        let behind = &curves(
            a,
            Pose {
                p: [-5., 0.],
                t: east,
            },
            0.5,
        )[0];
        assert!((behind.length - (5. + PI)).abs() < 1e-9, "{behind:?}");
    }

    #[test]
    fn a_biarc_joins_two_directions_and_cuts_a_corner_by_a_quarter_angle() {
        // Between two lines that meet at an angle w, the same distance t from
        // the corner on each: one arc, t tan(w/4) from the corner.
        for degrees in [3f64, 20., 60., 90., 140.] {
            let w = degrees.to_radians();
            let t = 0.7;
            let (a, b) = (
                Pose {
                    p: [-t, 0.],
                    t: [1., 0.],
                },
                Pose {
                    p: [t * w.cos(), t * w.sin()],
                    t: [w.cos(), w.sin()],
                },
            );
            let arcs = biarc(a, b).unwrap();
            assert_eq!(arcs.len(), 1, "{degrees}: {arcs:?}");
            let off = distance([0., 0.], arcs[0]);
            assert!((off - t * (w / 4.).tan()).abs() < 1e-9, "{degrees}: {off}");
        }
        // Between any two poses that face each other within a right angle.
        let mut random = Random(5);
        for _ in 0..500 {
            let turn_by = |v: f64| (v - 0.5) * PI;
            let (u, v) = (turn_by(random.next()), turn_by(random.next()));
            let (a, b) = (
                Pose {
                    p: [0., 0.],
                    t: [u.cos(), u.sin()],
                },
                Pose {
                    p: [2., 0.],
                    t: [v.cos(), v.sin()],
                },
            );
            let arcs = biarc(a, b).unwrap();
            assert_eq!((arcs[0].a, arcs[arcs.len() - 1].b), (a.p, b.p));
            assert!(turn(a.t, arcs[0].tangent(false)) < 1e-6);
            assert!(turn(arcs[arcs.len() - 1].tangent(true), b.t) < 1e-6);
            for w in arcs.windows(2) {
                assert_eq!(w[0].b, w[1].a);
                assert!(turn(w[0].tangent(true), w[1].tangent(false)) < 1e-6);
            }
        }
    }
}
