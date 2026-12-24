//! What passes emptied whose tool turns with the part about one line (#739):
//! wrapped work, and a lathe's live tools with C and X moving together.
//!
//! # The coordinates
//!
//! Such a tool keeps its direction in the axes of the machine's slides, which
//! turn with it about the line. A place of it is a *station*: where its axis
//! stands across itself in those axes (two lengths), the angle they are turned
//! by, and the height of its tip along itself.
//!
//! - A tool square to the line stands at `x` along the line and `side` beside
//!   the radius it is parallel to; its tip is `r` from the line, measured
//!   along that radius.
//! - A tool along the line stands at `rho` from it, at an angle. (With C and X
//!   moving and no Y, the slide it is on runs through the line.) Its tip's
//!   height is along the line.
//!
//! A straight move of the joints, all in proportion, is a straight line in
//! those coordinates, whatever curve the tip makes in the part.
//!
//! # The claim, and its proof
//!
//! A pass whose tip was at the height `z` at a station, with nothing standing
//! over its flutes, left everything within the cutter's radius `r` of the
//! tool's axis empty from `H = z + c` outward, `c` being where its full radius
//! begins. A section of radius `R <= r` whose bottom is at `B >= H` at the
//! *same* station lies in it: both are round the same line. So a section is
//! clear if at each point of its way there is a pass through that station with
//! `H <= B`. This is certificate 5 of `engagement::cover` with one coordinate
//! more, and is decided as it is there: on a common stretch of two straight
//! ways `B - H` is linear, and the stretches must cover the way from end to
//! end, to the last digits of the coordinates.
//!
//! A tool square to the line has nothing round it but air from the greatest
//! distance on that the stock's material is from the line: a place `h` along
//! the tool is at least `h` from it. So a section is clear too wherever its
//! bottom is no lower than that. (A bar's cells show it a little thicker than
//! it is, and the shank of a tool cut in to the end of its flutes stands right
//! on it.)
//!
//! Angles are compared as arc lengths at the stock's farthest place from the
//! line, so that no place in the stock is off by more than the digits allow,
//! and passes a whole turn apart are at one place. The digits are those of the
//! angles as the joints hold them, however often they have turned.
//!
//! # Moves told by a straight tip
//!
//! A run without a machine tells a straight move of the joints in pieces with
//! a straight tip line each and the tool turning evenly (law P2,
//! `rotary::Writer`), within a stated tolerance of it. The planned motion is
//! the joints' (`docs/multi-axis.md` 7.1), so the way compared is theirs: a
//! pass and a section on one way share that error, as those on one arc do
//! (certificate 1 there), however either is cut in pieces. A piece that is
//! farther from the joints' move than the run states is not told here. With
//! its turn `d` from `(r0, u0)` to `(r1, u1)` (height and side), it is off by
//! at most
//!
//! ```text
//! along the tool   r d^2 / 8 + d |u1 - u0| / 4 + |u| d^3 / 62
//! aside            |u| d^2 / 8 + d |r1 - r0| / 4 + r d^3 / 62
//! ```
//!
//! since on `s` in `[0, 1]`: `s (1 - s) <= 1/4`, and
//! `|s sin((1 - s) d) - (1 - s) sin(s d)| <= d^3 max s (1 - s) |2 s - 1| / 6 =
//! d^3 / (36 sqrt 3)`. Neither is more than the `((r + |u|) d^2 +
//! 2 (|r1 - r0| + |u1 - u0|) d) / 8` that `rotary::Writer` cuts them by.
use super::{DexelStock, blank::DexelBlank};
use crate::{
    kinematics::PoseMove,
    motion::Vec3,
    rotary::RoundAxis,
    stock::{CancelSignal, cancelled},
};
use std::{f64::consts::TAU, sync::Arc};

/// Numeric safety: a tool this near to square to the line, or along it
/// (sine), is.
pub(super) const SQUARE: f64 = 1e-14;
/// Numeric safety: two angles nearer than this (rad) are one. A joint that
/// has turned some hundred times holds its angle to no more than this, and a
/// level cut a number of turns after the one above differs from it by that
/// (#744). At a metre from the line it is a millionth of a micrometre.
const SAME_ANGLE: f64 = 1e-12;
/// As many passes are kept as of any setup.
const MOST: usize = crate::stock::MAX_COMMITTED_COLUMNS;

/// The last digits of coordinates up to `scale` (`engagement::cover`).
pub(super) fn last_digits(scale: f64) -> f64 {
    64. * f64::EPSILON * (1. + scale)
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// Where the material of a turned body is at most.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Extent {
    /// Its greatest distance from the line the part turns about,
    pub outer_mm: f64,
    /// and its two ends along it.
    pub along_mm: [f64; 2],
}

/// A move as its stations tell it.
#[derive(Clone, Debug)]
pub(super) struct Way {
    /// Its two ends: across the tool twice, and the angle as an arc length.
    ends: [Vec3; 2],
    /// The tip's height along the tool there.
    tip: [f64; 2],
    /// Whether the tool is square to the line, or along it.
    square: bool,
}
impl Way {
    fn length(&self) -> f64 {
        norm(sub(self.ends[1], self.ends[0]))
    }
}

/// What one pass emptied.
#[derive(Clone, Debug)]
pub(crate) struct RoundPass {
    way: Way,
    /// Empty from here up at its two ends.
    from: [f64; 2],
    radius: f64,
}

#[derive(Debug)]
struct Node {
    low: Vec3,
    high: Vec3,
    lowest: f64,
    size: usize,
    kind: Kind,
}
#[derive(Debug)]
enum Kind {
    Leaf(RoundPass),
    Branch([Arc<Node>; 2]),
}

/// The passes made about one line, as a persistent forest (`stock::passes`).
#[derive(Clone, Debug)]
pub(super) struct Round {
    axis: RoundAxis,
    /// How far from the joints' move one told by its tip may be.
    apart_mm: f64,
    /// The stock's farthest place from the line.
    reach: f64,
    /// No material is farther from it than this,
    outer: f64,
    /// nor, along it, outside of these.
    along: Option<[f64; 2]>,
    roots: Vec<Arc<Node>>,
    count: usize,
    /// The longest any pass turned (as an arc length).
    longest: f64,
}

impl Round {
    fn new(axis: RoundAxis, apart_mm: f64, known: Option<Extent>, stock: &DexelStock) -> Self {
        let ends = [stock.spec().min_mm, stock.spec().max_mm];
        let reach = (0..8usize)
            .map(|c| axis.locate(std::array::from_fn(|k| ends[(c >> k) & 1][k]))[2])
            .fold(1., f64::max);
        let bar = match &stock.spec().blank {
            Some(DexelBlank::RoundBar {
                axis: bar,
                point_mm,
                radius_mm,
            }) => {
                let mut along = [0.; 3];
                along[*bar as usize] = 1.;
                let same = 1. - dot(along, axis.direction()).abs() <= f64::EPSILON
                    && axis.locate(*point_mm)[2] <= last_digits(reach);
                same.then_some(*radius_mm)
            }
            _ => None,
        };
        Self {
            outer: known
                .map(|k| k.outer_mm)
                .or(bar)
                .map_or(reach, |r| r.min(reach)),
            along: known.map(|k| k.along_mm),
            axis,
            apart_mm,
            reach,
            roots: vec![],
            count: 0,
            longest: 0.,
        }
    }

    /// The stations of a move; None when it is no straight way in them.
    pub(super) fn way(&self, pose: &PoseMove) -> Option<Way> {
        let along = self.axis.direction();
        let about = pose.turns_round(self.axis.point(), along)?;
        let (from, to) = (pose.pose(0.).ok()?, pose.pose(1.).ok()?);
        let place = |p: Vec3| sub(p, self.axis.point());
        let (p, q) = (place(from.tip), place(to.tip));
        let lean = dot(from.axis, along);
        let last = last_digits(self.reach);
        if lean.abs() <= SQUARE {
            let start = self.axis.angle(from.axis);
            let turns = [start, start + about.turn];
            if norm(sub(self.axis.outward(turns[1]), to.axis)) * self.reach > last {
                return None;
            }
            let [a, b] = [(p, turns[0]), (q, turns[1])].map(|(p, t)| {
                [
                    dot(p, along),
                    dot(p, self.axis.round(t)),
                    dot(p, self.axis.outward(t)),
                ]
            });
            let d = about.turn.abs();
            // (Pieces are often cut to exactly what is stated, up to the
            // rounding of their angles.)
            if !about.joints && apart(a, b, d) > self.apart_mm * (1. + 1e-9) {
                return None;
            }
            return Some(Way {
                ends: [
                    [a[0], a[1], turns[0] * self.reach],
                    [b[0], b[1], turns[1] * self.reach],
                ],
                tip: [a[2], b[2]],
                square: true,
            });
        }
        // Along the line.
        if norm(sub(from.axis, along.map(|v| lean * v))) > SQUARE || !about.joints {
            return None;
        }
        let across = |p: Vec3| {
            let [x, y] = [self.axis.outward(0.), self.axis.round(0.)].map(|e| dot(p, e));
            (metallic::hypot(x, y), metallic::atan2(y, x))
        };
        let ((rho, angle), (end, end_angle)) = (across(p), across(q));
        let start = match (rho > last, end > last) {
            (true, _) => angle,
            (false, true) => end_angle - about.turn,
            (false, false) => return None,
        };
        // The slide runs through the line and stays on one side of it.
        let turns = [start, start + about.turn];
        let off = |p: Vec3, rho: f64, t: f64| {
            let to: Vec3 = self.axis.outward(t).map(|v| rho * v);
            norm(sub(sub(p, along.map(|v| dot(p, along) * v)), to))
        };
        if off(p, rho, turns[0]).max(off(q, end, turns[1])) > last {
            return None;
        }
        Some(Way {
            ends: [
                [rho, 0., turns[0] * self.reach],
                [end, 0., turns[1] * self.reach],
            ],
            tip: [dot(p, from.axis), dot(q, from.axis)],
            square: false,
        })
    }

    /// What a cutter whose full `radius` begins `full_from` over its tip
    /// emptied along `way`; None for a move straight along the tool.
    pub(super) fn pass(&self, way: Way, radius: f64, full_from: f64) -> Option<RoundPass> {
        (way.length() > last_digits(self.reach)).then(|| RoundPass {
            from: way.tip.map(|z| z + full_from),
            way,
            radius,
        })
    }

    pub(super) fn append(&mut self, mut pass: RoundPass) {
        if self.count == MOST {
            // One proof less later on, never a wrong one.
            return;
        }
        // Brought into the first turn.
        let whole = TAU * self.reach;
        let ends = &mut pass.way.ends;
        let turns = (ends[0][2].min(ends[1][2]) / whole).floor();
        for e in ends.iter_mut() {
            e[2] -= turns * whole;
        }
        let ends = *ends;
        self.longest = self.longest.max((ends[1][2] - ends[0][2]).abs());
        let mut node = Arc::new(Node {
            low: std::array::from_fn(|k| ends[0][k].min(ends[1][k])),
            high: std::array::from_fn(|k| ends[0][k].max(ends[1][k])),
            lowest: pass.from[0].min(pass.from[1]),
            size: 1,
            kind: Kind::Leaf(pass),
        });
        while self.roots.last().is_some_and(|r| r.size == node.size) {
            let Some(left) = self.roots.pop() else { break };
            node = Arc::new(Node {
                low: std::array::from_fn(|k| left.low[k].min(node.low[k])),
                high: std::array::from_fn(|k| left.high[k].max(node.high[k])),
                lowest: left.lowest.min(node.lowest),
                size: 2 * node.size,
                kind: Kind::Branch([left, node]),
            });
        }
        self.roots.push(node);
        self.count += 1;
    }

    /// Whether the passes prove a section clear along `way`: everything
    /// within `radius` of the tool's axis from `height` over the tip up. Out
    /// of `work`, or not proven: `false`.
    pub(super) fn holds(
        &self,
        way: &Way,
        radius: f64,
        height: f64,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let bottom = way.tip.map(|z| z + height);
        let scale = way
            .ends
            .iter()
            .flatten()
            .chain(&bottom)
            .fold(self.reach, |a, v| a.max(v.abs()));
        let digits = last_digits(scale);
        let last = digits + SAME_ANGLE * self.reach;
        let whole = TAU * self.reach;
        let highest = bottom[0].max(bottom[1]) + last;
        let mut proven: Vec<[f64; 2]> = vec![];
        if way.square {
            let over = bottom.map(|b| b - self.outer + digits);
            proven.extend(positive([0., 1.], over));
        }
        // Passes begin in the first turn: this way's turns that may meet one.
        let (lo, hi) = (
            way.ends[0][2].min(way.ends[1][2]),
            way.ends[0][2].max(way.ends[1][2]),
        );
        let (first, final_turn) = (
            ((lo - last - whole - self.longest) / whole).floor() as i64,
            ((hi + last) / whole).floor() as i64,
        );
        for turn in first..=final_turn {
            let ends = way.ends.map(|e| [e[0], e[1], e[2] - turn as f64 * whole]);
            let low: Vec3 = std::array::from_fn(|k| ends[0][k].min(ends[1][k]) - last);
            let high: Vec3 = std::array::from_fn(|k| ends[0][k].max(ends[1][k]) + last);
            let mut stack: Vec<&Node> = self.roots.iter().map(AsRef::as_ref).collect();
            while let Some(node) = stack.pop() {
                cancelled(cancel)?;
                if *work == 0 {
                    return Ok(false);
                }
                *work -= 1;
                if node.lowest > highest
                    || (0..3).any(|k| node.low[k] > high[k] || node.high[k] < low[k])
                {
                    continue;
                }
                match &node.kind {
                    Kind::Branch([left, right]) => stack.extend([left.as_ref(), right.as_ref()]),
                    Kind::Leaf(pass) if radius <= pass.radius && way.square == pass.way.square => {
                        proven.extend(over(pass, ends, bottom, last));
                    }
                    Kind::Leaf(_) => {}
                }
            }
        }
        let length = way.length().hypot(way.tip[1] - way.tip[0]);
        let gap = if way.length() > last {
            last / length
        } else {
            0.
        };
        proven.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut covered = 0.;
        for [from, to] in proven {
            if from > covered + gap {
                return Ok(false);
            }
            covered = to.max(covered);
        }
        Ok(covered >= 1. - gap)
    }
}

/// How far a piece with a straight tip, turning by `d` from `a` to `b` (along
/// the line, side, height), may be from the joints' move between them.
fn apart(a: Vec3, b: Vec3, d: f64) -> f64 {
    let (r, u) = (a[2].abs().max(b[2].abs()), a[1].abs().max(b[1].abs()));
    let (climb, across) = ((b[2] - a[2]).abs(), (b[1] - a[1]).abs());
    let cube = d * d * d / 62.;
    let along = r * d * d / 8. + d * across / 4. + u * cube;
    let aside = u * d * d / 8. + d * climb / 4. + r * cube;
    along.max(aside)
}

/// The part of a way (its ends a number of whole turns on, `ends`) that lies
/// on the pass's own with its bottom, from `bottom[0]` to `bottom[1]`, no lower than the pass
/// emptied.
fn over(pass: &RoundPass, ends: [Vec3; 2], bottom: [f64; 2], last: f64) -> Option<[f64; 2]> {
    let [a, b] = pass.way.ends;
    let length = pass.way.length();
    let unit = sub(b, a).map(|v| v / length);
    let at = ends.map(|p| dot(sub(p, a), unit));
    let run = at[1] - at[0];
    let t = if run.abs() <= last {
        // A move straight along the tool, over one place.
        if at[0].min(at[1]) < -last || at[0].max(at[1]) > length + last {
            return None;
        }
        [0., 1.]
    } else {
        let share = |k: f64| (k - at[0]) / run;
        let (s, e) = (share(0.), share(length));
        let slack = last / run.abs();
        let (s, e) = (s.min(e) - slack, s.max(e) + slack);
        let t = [s.max(0.), e.min(1.)];
        if t[0] > t[1] {
            return None;
        }
        t
    };
    // One way as far as they share it, to the last digits: a short pass drawn
    // out to a long way's ends would tell of its rounding, not of its place.
    let apart = t.iter().any(|t| {
        let k = at[0] + t * run;
        let off: Vec3 = std::array::from_fn(|i| {
            ends[0][i] + t * (ends[1][i] - ends[0][i]) - (a[i] + k * unit[i])
        });
        norm(off) > last
    });
    if apart {
        return None;
    }
    // On a ramp a place is as high as the last digits of where it is let one
    // tell.
    let rise = (pass.from[1] - pass.from[0]).abs() / length * last;
    let clear = t.map(|t| {
        let k = ((at[0] + t * run) / length).clamp(0., 1.);
        let emptied = pass.from[0] + k * (pass.from[1] - pass.from[0]);
        let b = bottom[0] + t * (bottom[1] - bottom[0]);
        b - emptied + rise + last_digits(b.abs().max(emptied.abs()))
    });
    positive(t, clear)
}

/// The part of `t` where what runs in a straight line from `v[0]` at its start
/// to `v[1]` at its end is not negative.
fn positive(t: [f64; 2], v: [f64; 2]) -> Option<[f64; 2]> {
    let zero = || t[0] + (t[1] - t[0]) * (v[0] / (v[0] - v[1]));
    match v.map(|v| v >= 0.) {
        [true, true] => Some(t),
        [true, false] => Some([t[0], zero()]),
        [false, true] => Some([zero(), t[1]]),
        [false, false] => None,
    }
}

impl DexelStock {
    /// The moves to come turn about `axis` (stock coordinates), within
    /// `apart_mm` of straight joint moves where they are told by their tips.
    /// What was emptied about the same line before stays known. `known`:
    /// where the material is at most, where the caller knows it better than
    /// the stock's own blank tells.
    pub(crate) fn turns_about(&mut self, axis: RoundAxis, apart_mm: f64, known: Option<Extent>) {
        match &mut self.round {
            Some(round) if round.axis == axis => round.apart_mm = apart_mm,
            _ => self.round = Some(Round::new(axis, apart_mm, known, self)),
        }
    }
    /// Whether everything of the tool from `height` over its tip up stays
    /// beyond the stock's own limits along `pose`: the blank's box, a bar's
    /// skin, a turned body's face. Exactly there, too: the shank of a cutter
    /// taken in from the stock's top to the end of its flutes stands on it.
    pub(super) fn beyond_stock(
        &self,
        pose: &PoseMove,
        height: f64,
        tolerance_mm: f64,
    ) -> Result<bool, String> {
        let (up, lowest) = if let Some((curve, frame)) = pose.upright() {
            let bounds = curve.curve().prepare(tolerance_mm)?.bounds();
            (frame.z, bounds.min[2] + dot(frame.origin_mm, frame.z))
        } else {
            let (from, to) = (pose.pose(0.)?, pose.pose(1.)?);
            // A tool that keeps its direction, turning about it or not.
            // (Along a curve the ends would not tell the lowest.)
            let one = pose.turns_round(from.tip, from.axis).is_some();
            let round = self.round.as_ref().is_some_and(|r| {
                pose.turns_round(r.axis.point(), r.axis.direction())
                    .is_some_and(|t| t.joints)
                    && norm(sub(
                        from.axis,
                        r.axis
                            .direction()
                            .map(|v| dot(from.axis, r.axis.direction()) * v),
                    )) <= SQUARE
            });
            if !(one || round) {
                return Ok(false);
            }
            let up = from.axis;
            (up, dot(from.tip, up).min(dot(to.tip, up)))
        };
        let ends = [self.spec().min_mm, self.spec().max_mm];
        let mut top = (0..3)
            .map(|k| (ends[0][k] * up[k]).max(ends[1][k] * up[k]))
            .sum::<f64>();
        if let Some(round) = &self.round {
            let along = round.axis.direction();
            let (lean, at) = (dot(up, along), dot(round.axis.point(), up));
            if lean.abs() <= SQUARE {
                top = top.min(at + round.outer);
            } else if let Some([low, high]) = round.along
                && norm(sub(up, along.map(|v| lean * v))) <= SQUARE
            {
                top = top.min(at + (low * lean).max(high * lean));
            }
        }
        let scale = lowest.abs().max(top.abs()).max(height);
        Ok(lowest + height >= top - last_digits(scale))
    }
    /// Whether what turned with the part before holds a section of the tool
    /// clear along `pose` (`Round::holds`).
    pub(super) fn cleared_round(
        &self,
        pose: &PoseMove,
        [radius, height]: [f64; 2],
        mut work: u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let Some((round, way)) = self.round.as_ref().and_then(|r| Some((r, r.way(pose)?))) else {
            return Ok(false);
        };
        round.holds(&way, radius, height, &mut work, cancel)
    }
    /// What a cutter empties along `pose`, where nothing stands over it.
    pub(super) fn round_pass(
        &self,
        pose: &PoseMove,
        radius: f64,
        full_from: f64,
    ) -> Option<RoundPass> {
        let round = self.round.as_ref()?;
        round.pass(round.way(pose)?, radius, full_from)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dexel::DexelStockSpec,
        kinematics::{Kinematics, RotaryJoint, Side},
        motion::{AxisLaw, Curve, Motion, MoveKind, WorkFrame},
        rotary::{RotaryAxis, Station},
        stock::NEVER,
    };

    const APART: f64 = 1.25e-3;

    /// Along X through (0, 2, -3).
    fn axis() -> RoundAxis {
        RotaryAxis {
            point_mm: [0., 2., -3.],
            direction: [1., 0., 0.],
            zero: [0., 0., 1.],
        }
        .prepare()
        .unwrap()
    }
    fn round() -> Round {
        let spec: DexelStockSpec = serde_json::from_value(serde_json::json!({
            "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": [0., -38., -43.],
            "max_mm": [60., 42., 37.], "cell_size_mm": 2., "max_rays": 1_000_000, "max_intervals": 4_000_000,
        }))
        .unwrap();
        Round::new(axis(), APART, None, &DexelStock::new(spec).unwrap())
    }
    fn at(x: f64, turn: f64, r: f64, side: f64) -> Station {
        Station { x, turn, r, side }
    }
    fn motion(curve: Curve, law: AxisLaw) -> Motion {
        Motion {
            id: 1,
            operation: "o".into(),
            tool: "t".into(),
            kind: MoveKind::Cut,
            curve,
            feed_mm_min: Some(100.),
            axis: law,
        }
    }
    /// A piece as `rotary::Writer` writes it: a straight tip, an even turn.
    fn tip(a: Station, b: Station) -> PoseMove {
        let axis = axis();
        let m = motion(
            Curve::Line {
                start: axis.tip(&a),
                end: axis.tip(&b),
            },
            AxisLaw::Turn {
                start: axis.outward(a.turn),
                about: axis.direction().map(|v| -v),
                angle_rad: b.turn - a.turn,
            },
        );
        PoseMove::of(&m, &WorkFrame::identity(), 1e-5, None).unwrap()
    }
    /// The move from `a` to `b` in `n` such pieces.
    fn chain(a: Station, b: Station, n: usize) -> Vec<PoseMove> {
        let at = |k: usize| a.toward(&b, k as f64 / n as f64);
        (0..n).map(|k| tip(at(k), at(k + 1))).collect()
    }
    fn holds(round: &Round, pose: &PoseMove, radius: f64, height: f64) -> bool {
        // (A move that is no way would be "not proven" whatever was cut.)
        let way = round.way(pose).unwrap();
        round
            .holds(&way, radius, height, &mut 1_000_000, &NEVER)
            .unwrap()
    }
    fn cut(round: &mut Round, pose: &PoseMove, radius: f64, full: f64) {
        let way = round.way(pose).unwrap();
        let pass = round.pass(way, radius, full).unwrap();
        round.append(pass);
    }

    #[test]
    fn a_level_follows_the_one_above_however_either_is_cut_in_pieces() {
        let mut round = round();
        let (a, b) = (at(10., -0.4, 32., 0.), at(35., 0.9, 32., 0.));
        for p in chain(a, b, 97) {
            cut(&mut round, &p, 4., 0.);
        }
        let below = |deeper: f64, x: f64, turns: f64| {
            let on = |s: Station| at(s.x + x, s.turn + turns * TAU, s.r - deeper, s.side);
            chain(on(a), on(b), 71)
        };
        let all = |poses: &[PoseMove], radius, height| {
            poses.iter().all(|p| holds(&round, p, radius, height))
        };
        // 8 deeper with flutes of 10, at a whole turn on or back, too.
        for turns in [-2., 0., 1., 41., -300.] {
            assert!(all(&below(8., 0., turns), 4., 10.));
        }
        // As deep as the flutes, and no deeper.
        assert!(all(&below(10., 0., 0.), 4., 10.));
        assert!(
            !below(10. + 1e-6, 0., 0.)
                .iter()
                .any(|p| holds(&round, p, 4., 10.))
        );
        // A nanometre beside it, or wider: not proven.
        assert!(
            !below(8., 1e-6, 0.)
                .iter()
                .any(|p| holds(&round, p, 4., 10.))
        );
        assert!(
            !below(8., 0., 0.)
                .iter()
                .any(|p| holds(&round, p, 4.0001, 10.))
        );
        // Down the tool at a place it passed, and at one it did not.
        let down = |x: f64, turn: f64| tip(at(x, turn, 32., 0.), at(x, turn, 24., 0.));
        assert!(holds(
            &round,
            &down(10. + 25. * 0.5, -0.4 + 1.3 * 0.5),
            4.,
            10.
        ));
        assert!(!holds(&round, &down(10. + 25. * 0.5, 0.4), 4., 10.));
        // Past its end.
        let past = tip(at(10., -0.4, 24., 0.), at(9.75, -0.413, 24., 0.));
        assert!(!holds(&round, &past, 4., 10.));
    }

    #[test]
    fn outside_the_bar_there_is_nothing() {
        let mut round = round();
        round.outer = 40.;
        let at_depth = |r: f64| tip(at(10., 0., r, 2.), at(20., 0.001, r, 2.));
        // To the end of the flutes in the bar, and a hair deeper.
        assert!(holds(&round, &at_depth(30.), 9., 10.));
        assert!(!holds(&round, &at_depth(30. - 1e-6), 9., 10.));
        // Down a ramp: over the bar first, then where a level was cut.
        let ramp = tip(at(10., 0., 32., 2.), at(20., 0.001, 28., 2.));
        assert!(!holds(&round, &ramp, 4., 10.));
        cut(&mut round, &at_depth(33.), 4., 0.);
        assert!(holds(&round, &ramp, 4., 10.));
    }

    #[test]
    fn pieces_as_long_as_the_tolerance_allows_are_told() {
        let round = round();
        // 16 mm out, turning 0.025: 0.00125 mm off at most, as stated.
        for k in 0..2000 {
            let t = -3. + 0.003 * f64::from(k);
            assert!(
                round
                    .way(&tip(at(5., t, 16., 0.), at(9., t + 0.025, 16., 0.)))
                    .is_some()
            );
        }
        assert!(
            round
                .way(&tip(at(5., 0., 16., 0.), at(9., 0.02501, 16., 0.)))
                .is_none()
        );
    }

    #[test]
    fn a_gap_in_the_level_above_is_no_proof() {
        let mut round = round();
        let (a, b) = (at(10., 0., 32., 3.), at(10., 1., 32., 3.));
        for (k, p) in chain(a, b, 80).iter().enumerate() {
            if k != 40 {
                cut(&mut round, p, 4., 0.);
            }
        }
        let low = |s: Station| Station { r: s.r - 7., ..s };
        let clear: Vec<bool> = chain(low(a), low(b), 60)
            .iter()
            .map(|p| holds(&round, p, 4., 10.))
            .collect();
        assert_eq!(clear.iter().filter(|c| !**c).count(), 1);
        assert!(!clear[30]);
    }

    #[test]
    fn a_ramp_is_judged_point_by_point_and_a_ball_from_its_full_width() {
        let mut round = round();
        let (a, b) = (at(10., 0., 36., 0.), at(40., 0.5, 30., 0.));
        for p in chain(a, b, 60) {
            cut(&mut round, &p, 4., 4.);
        }
        let low = |by: f64| chain(at(10., 0., 36. - by, 0.), at(40., 0.5, 30. - by, 0.), 37);
        // The ball's full width begins 4 up.
        assert!(low(6.).iter().all(|p| holds(&round, p, 4., 10.)));
        assert!(!low(6. + 1e-6).iter().any(|p| holds(&round, p, 4., 10.)));
        // A level way under it is clear only where the ramp was low enough.
        let level = chain(at(10., 0., 28., 0.), at(40., 0.5, 28., 0.), 60);
        let clear: Vec<bool> = level.iter().map(|p| holds(&round, p, 4., 10.)).collect();
        // 28 + 10 >= r + 4 from r = 34 down: a third of the way along.
        assert!((0..60).all(|k| clear[k] == (k >= 21)) || (0..60).all(|k| clear[k] == (k >= 20)));
    }

    #[test]
    fn a_straight_tip_is_no_farther_from_the_joint_move_than_stated() {
        let axis = axis();
        let mut state = 7u64;
        let mut random = |lo: f64, hi: f64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            lo + (hi - lo) * ((state >> 33) as f64 / (1u64 << 31) as f64)
        };
        let round = Round {
            apart_mm: 1e3,
            ..round()
        };
        for _ in 0..400 {
            let a = at(
                random(0., 60.),
                random(-7., 7.),
                random(5., 40.),
                random(-8., 8.),
            );
            let b = at(
                random(0., 60.),
                a.turn + random(-0.6, 0.6),
                a.r + random(-3., 3.),
                a.side + random(-3., 3.),
            );
            let pose = tip(a, b);
            assert!(round.way(&pose).is_some());
            let [p, q] = [a, b].map(|s| [s.x, s.side, s.r]);
            let most = apart(p, q, (b.turn - a.turn).abs());
            for k in 0..=50 {
                let s = k as f64 / 50.;
                let (true_tip, on) = (pose.pose(s).unwrap().tip, a.toward(&b, s));
                let off = sub(true_tip, axis.tip(&on));
                let (up, side) = (
                    dot(off, axis.outward(on.turn)),
                    dot(off, axis.round(on.turn)),
                );
                assert!(
                    up.abs().max(side.abs()) <= most + 1e-9,
                    "{up} {side} {most}"
                );
                assert!(dot(off, axis.direction()).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn nothing_stands_beyond_the_stock_whichever_way_the_tool_does() {
        let spec: DexelStockSpec = serde_json::from_value(serde_json::json!({
            "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": [-20., -20., 0.],
            "max_mm": [20., 20., 30.], "cell_size_mm": 2., "max_rays": 1_000_000, "max_intervals": 4_000_000,
        }))
        .unwrap();
        let mut stock = DexelStock::new(spec).unwrap();
        let frame = |t: f64| WorkFrame {
            origin_mm: [1., -2., 3.],
            x: [1., 0., 0.],
            y: [0., t.cos(), t.sin()],
            z: [0., -t.sin(), t.cos()],
        };
        for t in [0f64, 0.3, 1.2] {
            // The box's highest corner along the tool, in the frame.
            let top = 22. * t.sin() + 27. * t.cos() - 4. * t.sin();
            let arc = Curve::Arc {
                start: [-5., 0., top - 8.],
                end: [5., 0., top - 8.],
                center: [0., 0., top - 8.],
                plane: crate::motion::Plane::Xy,
                sweep_rad: std::f64::consts::PI,
            };
            let line = Curve::Line {
                start: [-5., 0., top],
                end: [5., 0., top - 8.],
            };
            for curve in [arc, line] {
                let m = motion(curve, AxisLaw::Fixed);
                let pose = PoseMove::of(&m, &frame(t), 1e-5, None).unwrap();
                assert!(stock.beyond_stock(&pose, 8., 1e-5).unwrap(), "{t}");
                assert!(!stock.beyond_stock(&pose, 7.999, 1e-5).unwrap());
            }
        }
        // A turned body in the box: its face and its skin are nearer.
        let spindle = RotaryAxis {
            point_mm: [0.; 3],
            direction: [0., 0., 1.],
            zero: [1., 0., 0.],
        };
        let body = Extent {
            outer_mm: 18.,
            along_mm: [0., 28.],
        };
        stock.turns_about(spindle.prepare().unwrap(), APART, Some(body));
        let face = joints([0., 0., 1.], ([5., 0., 20.], 0.), ([9., 0., 20.], 0.4));
        assert!(stock.beyond_stock(&face, 8., 1e-5).unwrap());
        assert!(!stock.beyond_stock(&face, 7.999, 1e-5).unwrap());
        let skin = joints([1., 0., 0.], ([10., 3., 5.], 0.4), ([10., 3., 9.], 0.4));
        assert!(stock.beyond_stock(&skin, 8., 1e-5).unwrap());
        assert!(!stock.beyond_stock(&skin, 7.999, 1e-5).unwrap());
    }

    /// A lathe's spindle, and joint moves of a tool along or across it.
    fn spindle(tool_axis: Vec3) -> Kinematics {
        Kinematics {
            joints: vec![RotaryJoint {
                word: "C".into(),
                side: Side::Work,
                axis: [0., 0., 1.],
                point_mm: [0.; 3],
                travel_rad: None,
                wraps: true,
                max_rate_rad_s: 10.,
                max_acceleration_rad_s2: None,
            }],
            tool_axis,
            gauge_mm: [0.; 3],
            part_to_machine: WorkFrame::identity(),
            prefer: None,
        }
    }
    fn joints(tool_axis: Vec3, from: (Vec3, f64), to: (Vec3, f64)) -> PoseMove {
        let machine = spindle(tool_axis).prepare().unwrap();
        let tip = |(linear_mm, c): (Vec3, f64)| {
            machine
                .forward(
                    &crate::kinematics::Joints {
                        linear_mm,
                        rotary_rad: [c, 0.],
                    },
                    0.,
                )
                .tip
        };
        let m = motion(
            Curve::Line {
                start: tip(from),
                end: tip(to),
            },
            AxisLaw::Joints {
                from_rad: [from.1, 0.],
                to_rad: [to.1, 0.],
            },
        );
        PoseMove::of(&m, &WorkFrame::identity(), 1e-5, Some((&machine, 0.))).unwrap()
    }

    #[test]
    fn a_lathes_blocks_are_straight_ways_on_the_face_and_on_the_diameter() {
        let about = RotaryAxis {
            point_mm: [0.; 3],
            direction: [0., 0., 1.],
            zero: [1., 0., 0.],
        }
        .prepare()
        .unwrap();
        let empty = Round {
            axis: about,
            ..round()
        };
        // Along the spindle: X and C together, Z down from level to level.
        let mut face = empty.clone();
        let along = [0., 0., 1.];
        let block = |z: f64, c: [f64; 2]| joints(along, ([20., 0., z], c[0]), ([31., 0., z], c[1]));
        let way = face.way(&block(-8., [0.2, 0.9])).unwrap();
        assert!((way.ends[1][0] - 31.).abs() < 1e-12 && way.ends[0][1] == 0.);
        assert!(((way.ends[1][2] - way.ends[0][2]).abs() - 0.7 * face.reach).abs() < 1e-11);
        cut(&mut face, &block(-8., [0.2, 0.9]), 4., 0.);
        assert!(holds(&face, &block(-16., [0.2, 0.9]), 4., 10.));
        assert!(holds(&face, &block(-16., [0.2 - TAU, 0.9 - TAU]), 4., 10.));
        // However often C has turned since: its last digits are coarser then.
        for turns in [-1000, -42, -21, 5, 19, 40, 333] {
            for k in 0..200 {
                let c = [0.2, 0.9].map(|c| c + 1e-3 * f64::from(k));
                let mut face = empty.clone();
                cut(&mut face, &block(-8., c), 4., 0.);
                let on = c.map(|c| c + f64::from(turns) * TAU);
                assert!(holds(&face, &block(-16., on), 4., 10.), "{turns} {k}");
            }
        }
        assert!(!holds(&face, &block(-16., [0.2, 0.9 + 1e-9]), 4., 10.));
        assert!(!holds(&face, &block(-16., [0.2, 0.8]), 4., 10.));
        assert!(!holds(&face, &block(-19., [0.2, 0.9]), 4., 10.));
        // The other side of the spindle with C half round is the same place.
        let other = joints(
            along,
            ([-20., 0., -16.], 0.2 + std::f64::consts::PI),
            ([-31., 0., -16.], 0.9 + std::f64::consts::PI),
        );
        assert!(holds(&face, &other, 4., 10.));
        // Through the middle, or with Y off it, it is no straight way here.
        assert!(
            face.way(&joints(along, ([5., 0., 0.], 0.), ([-5., 0., 0.], 0.3)))
                .is_none()
        );
        assert!(
            face.way(&joints(along, ([5., 1., 0.], 0.), ([9., 1., 0.], 0.3)))
                .is_none()
        );
        // Across it: Z and C, X down, and Y beside the middle.
        let mut wide = empty;
        let across = [1., 0., 0.];
        let block = |x: f64, y: f64| joints(across, ([x, y, 5.], 1.), ([x, y, 9.], 2.5));
        cut(&mut wide, &block(32., 2.), 4., 0.);
        assert!(holds(&wide, &block(22., 2.), 4., 10.));
        assert!(!holds(&wide, &block(22., 2.001), 4., 10.));
        assert!(!holds(&wide, &block(21.9, 2.), 4., 10.));
    }
}
