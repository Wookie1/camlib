//! Planned moves of a turning tool axis brought to what a controller runs
//! (`docs/multi-axis.md` 2.6, 3.4, 3.5, 4, 10.6, whose equation numbers are
//! cited here).
//!
//! A planner states where the tip and the tool axis are. A controller runs
//! one of three laws between the ends of a block (3.1), and the machine's
//! rotary joints follow. [`lower`] chooses the joints, splits the *plan* until
//! each block's own law is within tolerance of it, and times the blocks by
//! what the joints can do. [`RotaryTrack`] follows a program that is already
//! made of such blocks, for the checks of what was posted.
use crate::{
    dynamics::{JointDemand, RotaryLimits, RotaryProgram, settle_rates},
    kinematics::{Joints, Pose, PoseMove, PreparedKinematics, Side, angle_between, rotate},
    motion::{
        AxisLaw, Curve, MIN_LINE_MM, Motion, MoveKind, PreparedCurve, Program, Vec3, WorkFrame,
    },
    stock::CancelSignal,
    travel::{ArcGap, Calibration, Outside, Travel},
};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    f64::consts::{FRAC_PI_2, PI, TAU},
    ops::Range,
};

/// Numeric safety: nearer than this (rad) the tool axis is on the outer
/// joint's own axis, which then does not decide the joint's angle: the
/// kinematics' own limit (`kinematics::FREE_RAD`).
const AT_POLE: f64 = 1e-9;
/// Halvings of one planned move at most. The nearest a path passes the pole
/// without being on it is `AT_POLE`; there the outer joint makes its half
/// turn within about `AT_POLE` of axis travel, which a block of 0.01 rad of
/// joint turn cuts to 1e-11 rad: a move of a whole turn is halved
/// log2(2 pi / 1e-11) = 39 times to get there. (3.4 states 24, which stops
/// 1e-6 rad short of the pole.)
const MAX_DEPTH: u32 = 42;
/// Halvings when a joint's angle is carried along a path; past this the
/// stretch is shorter than a coordinate's own rounding.
const LIFT_DEPTH: u32 = 50;
/// Numeric safety for a difference of two cosines.
const SLACK: f64 = 1e-12;
/// Numeric safety: two values of a joint nearer than this (rad) are one. The
/// tool axis they give differs by no more.
const SAME_RAD: f64 = 1e-7;
/// Numeric safety at a joint's travel limit (rad), as `reach_axis` takes it.
const TRAVEL_RAD: f64 = 1e-9;
/// How far the declared start of the rotary joints may be from the angles of
/// the first tool axis (rad): the rounding of posted words (0.001 degrees is
/// 1.7e-5 rad), far less than any other solution is away.
const START_RAD: f64 = 1e-4;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn norm(a: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0], a[1]), a[2])
}
/// A direction already known to be one, to its last digit.
fn unit(a: Vec3) -> Vec3 {
    let n = norm(a);
    a.map(|v| v / n)
}
/// `v` of a frame's coordinates as a direction of the ones it is placed in.
fn placed(frame: &WorkFrame, v: Vec3) -> Vec3 {
    std::array::from_fn(|i| v[0] * frame.x[i] + v[1] * frame.y[i] + v[2] * frame.z[i])
}
/// A direction of the coordinates a frame is placed in, in the frame's own.
fn within(frame: &WorkFrame, v: Vec3) -> Vec3 {
    [frame.x, frame.y, frame.z].map(|a| dot(a, v))
}
/// A point of a straight line, its ends exactly.
fn on_line(ends: &[Vec3; 2], s: f64) -> Vec3 {
    if s == 0. {
        ends[0]
    } else if s == 1. {
        ends[1]
    } else {
        std::array::from_fn(|i| ends[0][i] + s * (ends[1][i] - ends[0][i]))
    }
}
fn mix(ends: &[[f64; 2]; 2], s: f64) -> [f64; 2] {
    if s == 1. {
        ends[1]
    } else {
        std::array::from_fn(|k| ends[0][k] + s * (ends[1][k] - ends[0][k]))
    }
}
/// `v` and as many whole turns as bring it nearest to `to`.
fn nearest(v: f64, to: f64) -> f64 {
    v + TAU * ((to - v) / TAU).round()
}
/// `nearest`, and where two turns are equally near the lower one.
fn nearest_low(v: f64, to: f64) -> f64 {
    v + TAU * ((to - v) / TAU - 0.5).ceil()
}
fn cancelled(cancel: &impl CancelSignal) -> Result<(), String> {
    if cancel.is_cancelled() {
        Err("lowering cancelled; no block committed".into())
    } else {
        Ok(())
    }
}
fn pose_words(tip: Vec3, axis: Vec3) -> String {
    format!(
        "tip ({:.4}, {:.4}, {:.4}), tool axis ({:.5}, {:.5}, {:.5}) in the part",
        tip[0], tip[1], tip[2], axis[0], axis[1], axis[2]
    )
}

/// What the controller interpolates in a block (3.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BlockLaw {
    /// P2: tool centre point mode with vector interpolation.
    GreatCircle,
    /// P3: tool centre point mode, the rotary joints linear.
    TipLine,
    /// P4: no such mode; every joint linear.
    Joints,
}

/// How far a block may be from its plan, and what the controller does.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoweringOptions {
    pub law: BlockLaw,
    /// The tip is held this near to its planned place at equal parameter.
    pub tip_tolerance_mm: f64,
    /// The tool axis is held this near to its planned direction.
    pub axis_tolerance_rad: f64,
    /// How far the control itself may move the tool axis when a move in tool
    /// centre point mode passes nearer than this to the pole (Siemens:
    /// "the transformation can be parameterized in such a way that
    /// orientation movements close to the pole are put through the pole",
    /// SINUMERIK 840D sl / 828D Job Planning 03/2013, 6.2; machine data
    /// $MC_TRAFO5_POLE_LIMIT). Zero: it never does. It is spent from
    /// `axis_tolerance_rad`.
    pub pole_limit_rad: f64,
    /// The share of a rotary joint's rate it turns at in place (2.5).
    pub reposition_rate_share: f64,
}
impl LoweringOptions {
    fn validate(&self) -> Result<(), String> {
        // Numeric safety below (the guards of the bounds are 1e-9); above,
        // the coarsest tolerance a curve is prepared to.
        if !(1e-7..=0.1).contains(&self.tip_tolerance_mm) {
            return Err(format!(
                "lowering tip_tolerance_mm {} must be in 1e-7..0.1 mm",
                self.tip_tolerance_mm
            ));
        }
        if !(1e-7..=0.1).contains(&self.axis_tolerance_rad) {
            return Err(format!(
                "lowering axis_tolerance_rad {} must be in 1e-7..0.1 rad",
                self.axis_tolerance_rad
            ));
        }
        if !(self.pole_limit_rad.is_finite() && self.pole_limit_rad >= 0.) {
            return Err("lowering pole_limit_rad must be finite and not negative (0 for a control that never moves the tool axis itself)".into());
        }
        if !(self.reposition_rate_share > 0. && self.reposition_rate_share <= 1.) {
            return Err(format!(
                "lowering reposition_rate_share {} must be above 0, at most 1",
                self.reposition_rate_share
            ));
        }
        Ok(())
    }
}

/// One block for the controller.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LoweredBlock {
    /// In setup coordinates, with the id of the planned motion it is part of
    /// (several blocks may share one; one that stands for a chain of planned
    /// motions has the first one's) and the feed the block may have.
    pub motion: Motion,
    pub joints: [Joints; 2],
    /// How far the tip goes over the part: what the feed is a feed along.
    /// Under law P4 round a rotary joint it is more than the way from end to
    /// end, which for a whole turn is none.
    pub path_mm: f64,
    /// The least time the block takes: at its feed, or in place at the
    /// joints' rates.
    pub seconds: f64,
    /// A machine limit makes the block slower than its programmed feed.
    pub limited: bool,
    /// The outer joint turns in place at the pole: the tip and the tool axis
    /// stand still in the work (2.5).
    pub reposition: bool,
}

/// The block that runs at the least share of its programmed feed (4.3).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SlowestBlock {
    pub block: usize,
    pub motion_id: u64,
    /// The block's feed over the programmed one.
    pub ratio: f64,
    pub feed_mm_min: f64,
    pub programmed_mm_min: f64,
    /// Where it starts, in setup coordinates.
    pub tip_mm: Vec3,
}
/// The lowest feed ratio of a lowered path and where it is; none when no
/// block is limited. The first of equals.
pub fn slowest(motions: &[Motion], blocks: &[LoweredBlock]) -> Option<SlowestBlock> {
    let planned: BTreeMap<u64, f64> = motions
        .iter()
        .filter_map(|m| Some((m.id, m.feed_mm_min?)))
        .collect();
    let mut worst: Option<SlowestBlock> = None;
    for (block, b) in blocks.iter().enumerate().filter(|(_, b)| b.limited) {
        let (Some(&programmed), Some(feed)) = (planned.get(&b.motion.id), b.motion.feed_mm_min)
        else {
            continue;
        };
        let ratio = feed / programmed;
        if worst.is_none_or(|w| ratio < w.ratio) {
            worst = Some(SlowestBlock {
                block,
                motion_id: b.motion.id,
                ratio,
                feed_mm_min: feed,
                programmed_mm_min: programmed,
                tip_mm: b.motion.curve.start(),
            });
        }
    }
    worst
}

/// A tool axis turning at a constant rate about a fixed direction, in part
/// coordinates: law P2, and with no angle one fixed axis.
#[derive(Clone, Copy, Debug)]
struct Swing {
    start: Vec3,
    about: Vec3,
    angle: f64,
}
impl Swing {
    fn at(&self, s: f64) -> Vec3 {
        if self.angle == 0. {
            self.start
        } else {
            rotate(self.about, s * self.angle, self.start)
        }
    }
    /// The radius (on the unit sphere) of the circle the axis runs.
    fn radius(&self) -> f64 {
        norm(cross(self.about, self.start))
    }
    /// How far the axis goes over the unit sphere.
    fn path(&self) -> f64 {
        self.angle.abs() * self.radius()
    }
    /// The turn about `about` that brings the axis nearest to `pole`.
    fn phase(&self, pole: Vec3) -> f64 {
        let height = dot(pole, self.about) * dot(self.about, self.start);
        metallic::atan2(
            dot(pole, cross(self.about, self.start)),
            dot(pole, self.start) - height,
        )
    }
    /// How near the whole circle comes to `pole`.
    fn closest(&self, pole: Vec3) -> f64 {
        angle_between(rotate(self.about, self.phase(pole), self.start), pole)
    }
    /// The parameters in [0, 1] where the angle to `pole` stops falling or
    /// rising: two in each turn.
    fn extremes(&self, pole: Vec3) -> Vec<f64> {
        if self.angle == 0. {
            return vec![];
        }
        let first = self.phase(pole);
        let mut out: Vec<f64> = (-3..=3)
            .map(|k| (first + f64::from(k) * PI) / self.angle)
            .filter(|s| (-1e-9..=1. + 1e-9).contains(s))
            .map(|s| s.clamp(0., 1.))
            .collect();
        out.sort_by(f64::total_cmp);
        out
    }
    /// The least and the greatest angle to `pole` over a stretch.
    fn range(&self, pole: Vec3, s: [f64; 2]) -> [f64; 2] {
        let mut out = [f64::INFINITY, 0.];
        for at in s.into_iter().chain(
            self.extremes(pole)
                .into_iter()
                .filter(|e| s[0] < *e && *e < s[1]),
        ) {
            let angle = angle_between(self.at(at), pole);
            out = [out[0].min(angle), out[1].max(angle)];
        }
        out
    }
}
/// The tool axis of a planned motion over its length, in the part; none for a
/// motion given by its joints.
fn swing_of(motion: &Motion, frame: &WorkFrame) -> Option<Swing> {
    match motion.axis {
        AxisLaw::Fixed => Some(Swing {
            start: unit(frame.z),
            about: unit(frame.z),
            angle: 0.,
        }),
        AxisLaw::Turn {
            start,
            about,
            angle_rad,
        } => Some(Swing {
            start: unit(placed(frame, start)),
            about: unit(placed(frame, about)),
            angle: angle_rad,
        }),
        AxisLaw::TipLine { .. } | AxisLaw::Joints { .. } => None,
    }
}

/// How a machine's rotary joints turn its tool, from the declaration.
#[derive(Clone, Debug)]
enum Wrist {
    /// No joint tilts the tool.
    Still,
    /// One joint does, about `axis` (part coordinates), the tool `lever`
    /// (the sine of its angle to that axis) off it. Another joint may spin
    /// the tool about itself; it keeps its value.
    One {
        joint: usize,
        axis: Vec3,
        lever: f64,
    },
    /// Two do: (2.5), with e1 the outer joint's axis. `pole` is e1 in part
    /// coordinates, `mu` = e1 . e2, `beta` = e2 . k0, and `reach` the
    /// cosines of the largest and least angle the tool makes with e1.
    Two {
        outer: usize,
        inner: usize,
        pole: Vec3,
        mu: f64,
        beta: f64,
        reach: [f64; 2],
    },
}
impl Wrist {
    fn of(machine: &PreparedKinematics) -> Self {
        let declared = machine.declared();
        let tool = unit(declared.tool_axis);
        let axes: Vec<Vec3> = declared.joints.iter().map(|j| unit(j.axis)).collect();
        let lever = |k: usize| norm(cross(axes[k], tool));
        let in_part = |v: Vec3| unit(within(&declared.part_to_machine, v));
        let one = |k: usize| {
            if lever(k) > AT_POLE {
                Self::One {
                    joint: k,
                    axis: in_part(axes[k]),
                    lever: lever(k),
                }
            } else {
                Self::Still
            }
        };
        match axes.len() {
            0 => Self::Still,
            1 => one(0),
            _ => {
                // The joint next to the work is e1: the second of two work
                // side joints, else the first joint of all.
                let outer = usize::from(declared.joints[1].side == Side::Work);
                let inner = 1 - outer;
                if lever(inner) <= AT_POLE {
                    return one(outer);
                }
                let (e1, e2) = (axes[outer], axes[inner]);
                let (between, off) = (angle_between(e1, e2), angle_between(e2, tool));
                Self::Two {
                    outer,
                    inner,
                    pole: in_part(e1),
                    mu: dot(e1, e2),
                    beta: dot(e2, tool),
                    reach: [metallic::cos(between + off), metallic::cos(between - off)],
                }
            }
        }
    }
    /// Whether the tool lies along the outer joint, either way round.
    fn at_pole(&self, axis: Vec3) -> bool {
        let Self::Two { pole, .. } = self else {
            return false;
        };
        let angle = angle_between(axis, *pole);
        angle <= AT_POLE || PI - angle <= AT_POLE
    }
    /// The most each rotary joint turns per unit of a stretch's own
    /// parameter while the axis runs a stretch of a swing.
    ///
    /// With t the axis, n the direction it turns about by W a stretch and
    /// alpha = e1 . t: the longitude of t about e1 runs at
    /// `W (n.e1 - alpha n.t) / (1 - alpha^2)`, in partial fractions
    /// `W/2 ((n.e1 - n.t)/(1 - alpha) + (n.e1 + n.t)/(1 + alpha))`, each
    /// term largest at an end of alpha's range. The tilt runs at
    /// `alpha' / sqrt((cos(g-d) - alpha)(alpha - cos(g+d)))` (2.6), and
    /// `alpha'^2 = W^2 (a1 - alpha)(alpha - a0)` with a0, a1 the least and
    /// greatest alpha of the whole circle, so its square is a product of two
    /// ratios monotone in alpha. The outer joint turns by the longitude of t
    /// less that of c = Rot(e2, phi2) k0, which runs at
    /// `(mu - alpha beta) / (1 - alpha^2)` per radian of tilt.
    fn rates(&self, swing: &Swing, s: [f64; 2]) -> [f64; 2] {
        let turn = swing.angle.abs() * (s[1] - s[0]);
        let mut out = [0.; 2];
        if turn == 0. {
            return out;
        }
        match self {
            Self::Still => {}
            Self::One { joint, lever, .. } => out[*joint] = turn * swing.radius() / lever,
            Self::Two {
                outer,
                inner,
                pole,
                mu,
                beta,
                reach,
            } => {
                let [least, most] = swing.range(*pole, s);
                // 1 - alpha and 1 + alpha at their least, without the
                // difference of nearly equal numbers.
                let below = 2. * metallic::sin(least / 2.).powi(2);
                let above = 2. * metallic::cos(most / 2.).powi(2);
                // A path through the pole itself has no longitude to run
                // there: the numerator is zero with the denominator.
                let term = |n: f64, d: f64, on_it: bool| {
                    if on_it { 0. } else { n.abs() / (2. * d) }
                };
                let (rise, height) = (dot(swing.about, swing.start), dot(swing.about, *pole));
                let longitude = term(height - rise, below, least <= AT_POLE)
                    + term(height + rise, above, PI - most <= AT_POLE);
                let middle = height * rise;
                let radius = metallic::hypot(
                    dot(*pole, swing.start) - middle,
                    dot(*pole, cross(swing.about, swing.start)),
                );
                let (low, high) = (metallic::cos(most), metallic::cos(least));
                let upper = if middle + radius <= reach[1] + SLACK {
                    1.
                } else {
                    (middle + radius - high) / (reach[1] - high).max(0.)
                };
                let lower = if middle - radius >= reach[0] - SLACK {
                    1.
                } else {
                    (low - middle + radius) / (low - reach[0]).max(0.)
                };
                let tilt = turn * (upper * lower).sqrt();
                let own = term(mu - beta, below, (mu - beta).abs() <= SLACK)
                    + term(mu + beta, above, (mu + beta).abs() <= SLACK);
                out[*inner] = tilt;
                out[*outer] = turn * longitude + if own == 0. { 0. } else { own * tilt };
            }
        }
        out
    }
}

/// A stretch of a swing between two poles or ends.
#[derive(Clone, Copy, Debug)]
struct Stretch {
    s: [f64; 2],
    /// Which of its ends are at the pole.
    pole: [bool; 2],
    /// The axis stays at the pole throughout.
    held: bool,
}

/// A machine's rotary joints carried along the tool axis.
#[derive(Clone, Debug)]
struct Follower {
    machine: PreparedKinematics,
    wrist: Wrist,
}
impl Follower {
    fn new(machine: &PreparedKinematics) -> Self {
        Self {
            machine: machine.clone(),
            wrist: Wrist::of(machine),
        }
    }
    /// The joints that give an axis on one branch; a joint it does not decide
    /// keeps `keep`.
    fn solve(&self, axis: Vec3, branch: i8, keep: [f64; 2]) -> Result<[f64; 2], String> {
        self.machine
            .solve_axis(axis, keep)?
            .into_iter()
            .find(|s| s.branch == 0 || s.branch == branch)
            .map(|s| s.rotary_rad)
            .ok_or_else(|| self.machine.unreachable(axis))
    }
    /// The branch whose joints are nearest `near`, and how far they are.
    fn branch(&self, axis: Vec3, near: [f64; 2]) -> Result<(i8, f64), String> {
        let mut best: Option<(i8, f64)> = None;
        for s in self.machine.solve_axis(axis, near)? {
            let away = (0..2)
                .map(|k| (nearest(s.rotary_rad[k], near[k]) - near[k]).abs())
                .fold(0., f64::max);
            if best.is_none_or(|b| away < b.1) {
                best = Some((s.branch, away));
            }
        }
        best.ok_or_else(|| self.machine.unreachable(axis))
    }
    /// Refuses a swing that leaves what the joints reach. The reachable axes
    /// are the ones between two angles from the outer joint (2.3), so the
    /// places to look are its ends and where that angle is extreme.
    fn reachable(&self, swing: &Swing) -> Result<(), (f64, String)> {
        let mut places = match &self.wrist {
            Wrist::Still => vec![0.5],
            Wrist::One { axis, .. } => swing.extremes(*axis),
            Wrist::Two { pole, .. } => swing.extremes(*pole),
        };
        places.extend([0., 1.]);
        if swing.angle == 0. {
            places = vec![0.];
        }
        for s in places {
            let axis = swing.at(s);
            match self.machine.solve_axis(axis, [0.; 2]) {
                Ok(found) if !found.is_empty() => {}
                Ok(_) => return Err((s, self.machine.unreachable(axis))),
                Err(e) => return Err((s, e)),
            }
        }
        Ok(())
    }
    /// A swing cut where it runs through the pole.
    fn stretches(&self, swing: &Swing) -> Vec<Stretch> {
        let ends = [0., 1.].map(|s| self.wrist.at_pole(swing.at(s)));
        let path = swing.path();
        if ends[0] && path <= AT_POLE {
            return vec![Stretch {
                s: [0., 1.],
                pole: [true; 2],
                held: true,
            }];
        }
        let mut cuts = vec![0.];
        if let Wrist::Two { pole, .. } = &self.wrist {
            for s in swing.extremes(*pole) {
                // A cut on an end, or on the cut before, is that one.
                let clear = |other: f64| path * (s - other).abs() > 4. * AT_POLE;
                if self.wrist.at_pole(swing.at(s)) && clear(1.) && cuts.iter().all(|c| clear(*c)) {
                    cuts.push(s);
                }
            }
        }
        cuts.push(1.);
        let last = cuts.len() - 2;
        cuts.windows(2)
            .enumerate()
            .map(|(i, w)| Stretch {
                s: [w[0], w[1]],
                pole: [i > 0 || ends[0], i < last || ends[1]],
                held: false,
            })
            .collect()
    }
    /// The joints at the end of a stretch, carried from its start without a
    /// jump: a step is taken only where neither joint can turn as far as half
    /// a turn in it, so the nearest whole turn is the one arrived at.
    fn lift(
        &self,
        swing: &Swing,
        s: [f64; 2],
        from: [f64; 2],
        branch: i8,
        depth: u32,
    ) -> Result<[f64; 2], String> {
        if swing.angle == 0. || s[0] == s[1] {
            return Ok(from);
        }
        let rates = self.wrist.rates(swing, s);
        if depth < LIFT_DEPTH && !rates.iter().all(|r| *r <= 3.) {
            let middle = (s[0] + s[1]) / 2.;
            let at = self.lift(swing, [s[0], middle], from, branch, depth + 1)?;
            return self.lift(swing, [middle, s[1]], at, branch, depth + 1);
        }
        let found = self.solve(swing.at(s[1]), branch, from)?;
        Ok(std::array::from_fn(|k| nearest(found[k], from[k])))
    }
    /// Two parameters near the pole at `pole`, on the side of `other`: where
    /// the outer joint's value at the pole is read from. One when the
    /// stretch is too short for two.
    fn beside(swing: &Swing, pole: f64, other: f64) -> (Option<f64>, f64) {
        let length = other - pole;
        let step = 1e-5 / swing.path();
        if 4. * step <= length.abs() {
            let step = step.copysign(length);
            (Some(pole + 2. * step), pole + step)
        } else {
            (None, pole + length / 2.)
        }
    }
    /// The joints at the pole, given the two places beside it: the outer
    /// joint's limit there (its error falls with the square of the distance),
    /// the inner one as the pole decides it.
    fn at_pole(
        &self,
        swing: &Swing,
        pole: f64,
        far: Option<[f64; 2]>,
        near: [f64; 2],
    ) -> Result<[f64; 2], String> {
        let Wrist::Two { outer, .. } = &self.wrist else {
            return Err("internal error: only two rotary joints have a pole".into());
        };
        // Whichever solution: at the pole the two have one inner joint.
        let axis = swing.at(pole);
        let found = self
            .machine
            .solve_axis(axis, near)?
            .first()
            .map(|s| s.rotary_rad)
            .ok_or_else(|| self.machine.unreachable(axis))?;
        let mut out: [f64; 2] = std::array::from_fn(|k| nearest(found[k], near[k]));
        out[*outer] = far.map_or(near[*outer], |f| 2. * near[*outer] - f[*outer]);
        Ok(out)
    }
    /// The joints as the axis leaves the pole at the start of a stretch on a
    /// branch, some whole turn of them.
    fn leave(&self, swing: &Swing, s: [f64; 2], branch: i8) -> Result<[f64; 2], String> {
        let (far, near) = Self::beside(swing, s[0], s[1]);
        let near = self.solve(swing.at(near), branch, [0.; 2])?;
        let far = far
            .map(|s| self.solve(swing.at(s), branch, near))
            .transpose()?
            .map(|f| std::array::from_fn(|k| nearest(f[k], near[k])));
        self.at_pole(swing, s[0], far, near)
    }
    /// The joints at the end of a stretch, which may be at the pole.
    fn arrive(
        &self,
        swing: &Swing,
        stretch: &Stretch,
        from: [f64; 2],
        branch: i8,
    ) -> Result<[f64; 2], String> {
        let s = stretch.s;
        if swing.angle == 0. {
            return Ok(from);
        }
        if !stretch.pole[1] {
            return self.lift(swing, s, from, branch, 0);
        }
        let (far, near) = Self::beside(swing, s[1], s[0]);
        let (far, near) = match far {
            Some(far) => {
                let at = self.lift(swing, [s[0], far], from, branch, 0)?;
                (Some(at), self.lift(swing, [far, near], at, branch, 0)?)
            }
            None => (None, self.lift(swing, [s[0], near], from, branch, 0)?),
        };
        self.at_pole(swing, s[1], far, near)
    }
    /// `bend_mm` of a stretch of a swing the joints start at `from`, the tip
    /// on a line between `part` meanwhile.
    fn swing_bend(
        &self,
        swing: &Swing,
        s: [f64; 2],
        from: [f64; 2],
        part: &[Vec3; 2],
        gauge_length_mm: f64,
    ) -> Result<f64, String> {
        let start = swing.at(s[0]);
        let turned = self.wrist.rates(swing, s).iter().sum();
        bend_mm(&self.machine, gauge_length_mm, turned, |u| {
            let on = Swing {
                start,
                angle: swing.angle * (s[1] - s[0]) * u,
                ..*swing
            };
            Ok((on_line(part, u), self.carry(&on, from)?))
        })
    }
    /// The way out of the pole for which the outer joint turns least from
    /// where it stands, and its angle there.
    fn leave_nearest(
        &self,
        swing: &Swing,
        s: [f64; 2],
        at: [f64; 2],
        outer: usize,
    ) -> Result<(i8, f64), String> {
        let [one, other] = [1, -1].map(|branch| {
            let leaves = self.leave(swing, s, branch)?;
            Ok::<_, String>((branch, nearest(leaves[outer], at[outer])))
        });
        let (one, other) = (one?, other?);
        let away = |way: (i8, f64)| (way.1 - at[outer]).abs();
        Ok(if away(other) < away(one) { other } else { one })
    }
    /// The joints at the end of a swing run without stopping: through the
    /// pole the outer joint keeps its angle and the tilt goes on.
    fn carry(&self, swing: &Swing, from: [f64; 2]) -> Result<[f64; 2], String> {
        if swing.angle == 0. {
            return Ok(from);
        }
        self.reachable(swing).map_err(|e| e.1)?;
        let mut at = from;
        for stretch in self.stretches(swing) {
            if stretch.held {
                continue;
            }
            let branch = if let (true, Wrist::Two { outer, .. }) = (stretch.pole[0], &self.wrist) {
                let (branch, leaves) = self.leave_nearest(swing, stretch.s, at, *outer)?;
                if (leaves - at[*outer]).abs() > START_RAD {
                    return Err("the tool axis leaves the outer rotary joint's own axis in a direction that joint is not turned to: it must turn in place first (lower the planned move for this machine)".into());
                }
                branch
            } else {
                match self.branch(swing.at(stretch.s[0]), at)?.0 {
                    // At the edge of reach either branch leaves from the same
                    // joints; the first is taken.
                    0 => 1,
                    branch => branch,
                }
            };
            at = self.arrive(swing, &stretch, at, branch)?;
        }
        Ok(at)
    }
}

/// The linear joints with the rotary joints held, as a rigid image of a
/// setup's coordinates (2.4): `to_design` of a tip is the machine position.
pub(crate) fn joint_frame(
    machine: &PreparedKinematics,
    frame: &WorkFrame,
    rotary: &[f64; 2],
    gauge_length_mm: f64,
) -> WorkFrame {
    let declared = machine.declared();
    let turned = |v: Vec3| {
        let mut v = placed(&declared.part_to_machine, placed(frame, v));
        for (k, joint) in declared.joints.iter().enumerate().rev() {
            if joint.side == Side::Work {
                v = rotate(unit(joint.axis), rotary[k], v);
            }
        }
        v
    };
    let x = unit(turned([1., 0., 0.]));
    let z = unit(cross(x, turned([0., 1., 0.])));
    WorkFrame {
        origin_mm: machine.linear(frame.to_design([0.; 3]), rotary, gauge_length_mm),
        x,
        y: cross(z, x),
        z,
    }
}

/// Where a setup's coordinates are on the machine with the rotary joints at
/// `rotary`: the `work_to_machine` of an indexed setup. Every three-axis rule
/// (the gauge line's travel, a Z home tool change, axis feeds) then holds as
/// it stands, because rotary tables leave the spindle upright and the tool
/// length along it (2.4). With a joint in the head it does not, and there is
/// no such frame.
pub fn indexed_frame(
    machine: &PreparedKinematics,
    frame: &WorkFrame,
    rotary: [f64; 2],
) -> Result<WorkFrame, String> {
    frame.validate()?;
    let declared = machine.declared();
    if let Some(j) = declared.joints.iter().find(|j| j.side == Side::Head) {
        return Err(format!(
            "rotary joint {} turns the head: the tool length is not along machine Z, so no one work frame places this setup on the machine",
            j.word
        ));
    }
    let mut out = joint_frame(machine, frame, &rotary, 0.);
    for i in 0..3 {
        out.origin_mm[i] += declared.gauge_mm[i];
    }
    Ok(out)
}

/// The most the linear joints move, per unit of parameter, while the tip runs
/// a straight line in the part and each rotary joint turns at most `rates`
/// (4.1): `PreparedKinematics::linear_speed_bound` for joints that do not
/// turn at a constant rate.
fn swing_speed(
    machine: &PreparedKinematics,
    tips: &[Vec3; 2],
    rotary: &[[f64; 2]; 2],
    rates: [f64; 2],
    gauge_length_mm: f64,
) -> f64 {
    let declared = machine.declared();
    let tool = unit(declared.tool_axis);
    let run = |side: Side, mut speed: f64, mut ends: [Vec3; 2]| {
        for (k, joint) in declared.joints.iter().enumerate().rev() {
            if joint.side != side {
                continue;
            }
            let axis = unit(joint.axis);
            let off = |p: Vec3| norm(cross(axis, sub(p, joint.point_mm)));
            speed += rates[k] * (off(ends[0]) + off(ends[1]) + speed) / 2.;
            for (end, angles) in ends.iter_mut().zip(rotary) {
                let turned = rotate(axis, angles[k], sub(*end, joint.point_mm));
                *end = std::array::from_fn(|i| joint.point_mm[i] + turned[i]);
            }
        }
        speed
    };
    let tip: Vec3 = std::array::from_fn(|i| declared.gauge_mm[i] - gauge_length_mm * tool[i]);
    let place = &declared.part_to_machine;
    run(Side::Head, 0., [tip; 2])
        + run(
            Side::Work,
            norm(sub(tips[1], tips[0])),
            tips.map(|p| place.to_design(p)),
        )
        // Numeric safety, as in the kinematics' own bound.
        + 1e-9
}

/// The most the rotary joints turn, together, between two of the places
/// where `bend_mm` looks (rad).
const BEND_STEP_RAD: f64 = 0.05;

/// How fast the linear joints' velocity changes over a move at a steady rate,
/// per unit of its parameter twice: over the square of the move's time it is
/// the acceleration they need to follow its path (4.3). `at` gives the tip
/// (part coordinates) and the rotary joints along the move, over which those
/// turn `turned` in all.
///
/// The second difference of the joints' positions over two neighbouring
/// pieces is the mean of that acceleration over them, weighted to the middle.
/// Over pieces in which the joints turn at most a twentieth of a radian the
/// greatest of them is short of the greatest value by less than a thousandth.
/// A short move has one, its own mean. (Near the outer joint's own axis, where
/// a turn of over 50 rad per unit is asked for, the pieces are that fiftieth.)
fn bend_mm(
    machine: &PreparedKinematics,
    gauge_length_mm: f64,
    turned: f64,
    at: impl Fn(f64) -> Result<(Vec3, [f64; 2]), String>,
) -> Result<f64, String> {
    if turned <= SAME_RAD {
        return Ok(0.);
    }
    let parts = (turned.min(50.) / BEND_STEP_RAD - 1e-9).ceil().max(2.);
    let place = |k: usize| -> Result<Vec3, String> {
        let (tip, rotary) = at(k as f64 / parts)?;
        Ok(machine.linear(tip, &rotary, gauge_length_mm))
    };
    let (mut a, mut b) = (place(0)?, place(1)?);
    let mut most = 0f64;
    for k in 2..=parts as usize {
        let c = place(k)?;
        most = most.max(norm(std::array::from_fn(|i| c[i] - 2. * b[i] + a[i])));
        (a, b) = (b, c);
    }
    Ok(most * parts * parts)
}
/// `bend_mm` of a tip curve the rotary joints hold still over: the linear
/// joints run a rigid image of it.
fn held_bend_mm(path: &PreparedCurve) -> Result<f64, String> {
    // At a feed of 60 mm/min the acceleration is of 1 mm/s.
    Ok(path.nominal_normal_acceleration(60.)? * path.length_mm().powi(2))
}

/// How far the tip goes in the part while every joint runs straight: the
/// chord, but for a block that takes a rotary joint far round, as one that
/// stands for a chain of planned moves does (`Lowering::chained`; it needs a
/// machine with one rotary joint). There it is added up over chords of at
/// most a twentieth of a radian: short by a ten thousandth of it at most
/// (`1 - sin(x) / x` at half that angle).
fn joint_path_mm(
    machine: &PreparedKinematics,
    ends: &[Joints; 2],
    gauge_length_mm: f64,
    chord: f64,
) -> f64 {
    let turn = (ends[1].rotary_rad[0] - ends[0].rotary_rad[0]).abs();
    let parts = (turn / 0.05).ceil();
    if machine.rotary() != 1 || parts <= 1. || !parts.is_finite() {
        return chord;
    }
    let mut last = machine.forward(&ends[0], gauge_length_mm).tip;
    let mut length = 0.;
    for k in 1..=parts as u64 {
        let at = machine
            .forward(&joints_between(ends, k as f64 / parts), gauge_length_mm)
            .tip;
        length += norm(sub(at, last));
        last = at;
    }
    length
}
/// Every joint a share of the way, its ends exactly.
fn joints_between(ends: &[Joints; 2], s: f64) -> Joints {
    Joints {
        linear_mm: on_line(&ends.map(|j| j.linear_mm), s),
        rotary_rad: if s == 0. {
            ends[0].rotary_rad
        } else {
            mix(&ends.map(|j| j.rotary_rad), s)
        },
    }
}

/// What a move asks of the machine (4.2), by the law it runs.
enum Runs<'a> {
    /// The rotary joints hold: the linear ones run a rigid image of the curve.
    Held(&'a PreparedCurve),
    Joints,
    TipLine,
    Swing(&'a Swing, [f64; 2]),
}
fn demand_of(
    follow: &Follower,
    frame: &WorkFrame,
    gauge_length_mm: f64,
    tips: &[Vec3; 2],
    rotary: &[[f64; 2]; 2],
    runs: &Runs<'_>,
) -> Result<JointDemand, String> {
    let machine = &follow.machine;
    let part = tips.map(|p| frame.to_design(p));
    let mut tip_mm = norm(sub(tips[1], tips[0]));
    let mut turned: [f64; 2] = std::array::from_fn(|k| (rotary[1][k] - rotary[0][k]).abs());
    let linear_mm = match runs {
        Runs::Held(path) => {
            let place = joint_frame(machine, frame, &rotary[0], gauge_length_mm);
            // At a feed of 60 mm/min the axis feeds are the axes' shares of
            // the path, times 60.
            let share = path.nominal_axis_feed(60., &place)?;
            return Ok(JointDemand {
                tip_mm: path.length_mm(),
                rotary_rad: [0.; 2],
                linear_mm: share.map(|v| v / 60. * path.length_mm()),
            });
        }
        Runs::Joints => {
            let ends = [0, 1].map(|i| Joints {
                linear_mm: machine.linear(part[i], &rotary[i], gauge_length_mm),
                rotary_rad: rotary[i],
            });
            tip_mm = joint_path_mm(machine, &ends, gauge_length_mm, tip_mm);
            std::array::from_fn(|i| (ends[1].linear_mm[i] - ends[0].linear_mm[i]).abs())
        }
        Runs::TipLine => {
            let pose = |i: usize| Pose {
                tip: part[i],
                axis: machine.axis(&rotary[i]),
            };
            [machine.linear_speed_bound(
                &pose(0),
                &pose(1),
                [&rotary[0], &rotary[1]],
                gauge_length_mm,
            ); 3]
        }
        Runs::Swing(swing, s) => {
            turned = follow.wrist.rates(swing, *s);
            [swing_speed(machine, &part, rotary, turned, gauge_length_mm); 3]
        }
    };
    Ok(JointDemand {
        tip_mm,
        rotary_rad: turned,
        linear_mm,
    })
}

/// One planned motion, ready to be split.
struct Piece<'a> {
    motion: &'a Motion,
    /// The tip's ends in setup coordinates.
    tips: [Vec3; 2],
    swing: Swing,
    /// The tip's curve while the axis stays along the setup's Z.
    fixed: Option<PreparedCurve>,
}
impl Piece<'_> {
    /// A rapid the controller runs at its own speed: some run it joint by
    /// joint whatever the mode (3.1), so it is kept near its plan both ways.
    fn free_rapid(&self) -> bool {
        self.motion.kind.is_rapid() && self.motion.feed_mm_min.is_none()
    }
}
/// A stretch of a piece between two sets of rotary values, or the whole of
/// the pieces from `piece` to `through`, one straight joint move.
#[derive(Clone, Copy, Debug)]
struct Step {
    piece: usize,
    through: usize,
    s: [f64; 2],
    rotary: [[f64; 2]; 2],
    reposition: bool,
}
/// The stretches between two visits to the pole.
struct Group {
    stretches: Vec<(usize, Stretch)>,
    /// The axis is at the pole throughout.
    held: bool,
    from_pole: bool,
}
/// A group followed on one branch, up to whole turns of the joints.
struct Run {
    start: [f64; 2],
    steps: Vec<Step>,
    low: [f64; 2],
    high: [f64; 2],
    seconds: f64,
}
/// One way to have come through a group.
#[derive(Clone, Copy)]
struct State {
    cost: f64,
    /// The rotary joints at its end.
    at: [f64; 2],
    shift: [f64; 2],
    run: Option<usize>,
    back: usize,
    preferred: bool,
}
/// Whether a cost is less by more than its rounding, so that equal choices
/// are told apart by their order and not by the last digit.
fn cheaper(a: f64, b: f64) -> bool {
    a < b - 1e-12 * (1. + b.abs())
}

struct Draft {
    motion: Motion,
    joints: [Joints; 2],
    demand: JointDemand,
    /// `bend_mm`; zero where no limit asks for it.
    bend_mm: f64,
    reposition: bool,
}

struct Lowering<'a, C> {
    follow: Follower,
    frame: &'a WorkFrame,
    gauge_length_mm: f64,
    limits: &'a RotaryLimits,
    options: &'a LoweringOptions,
    pieces: Vec<Piece<'a>>,
    /// The pieces that are one straight joint move together, in order and
    /// all of them (`rotary::straight_runs`). Empty where the controller or
    /// the machine runs no such move.
    chains: Vec<Range<usize>>,
    cancel: &'a C,
}
impl<C: CancelSignal> Lowering<'_, C> {
    fn named(&self, piece: usize, s: f64, why: &str) -> String {
        let p = &self.pieces[piece];
        format!(
            "{}, move {} at {}: {why}",
            p.motion.operation,
            p.motion.id,
            pose_words(self.frame.to_design(on_line(&p.tips, s)), p.swing.at(s))
        )
    }
    fn joints(&self, tip: Vec3, rotary: [f64; 2]) -> Joints {
        Joints {
            linear_mm: self.follow.machine.linear(
                self.frame.to_design(tip),
                &rotary,
                self.gauge_length_mm,
            ),
            rotary_rad: rotary,
        }
    }
    fn demand(
        &self,
        p: &Piece<'_>,
        s: [f64; 2],
        rotary: &[[f64; 2]; 2],
    ) -> Result<JointDemand, String> {
        let runs = match (&p.fixed, self.options.law) {
            (Some(path), _) => Runs::Held(path),
            (None, BlockLaw::Joints) => Runs::Joints,
            (None, BlockLaw::TipLine) => Runs::TipLine,
            (None, BlockLaw::GreatCircle) => Runs::Swing(&p.swing, s),
        };
        demand_of(
            &self.follow,
            self.frame,
            self.gauge_length_mm,
            &s.map(|s| on_line(&p.tips, s)),
            rotary,
            &runs,
        )
    }
    fn seconds(&self, p: &Piece<'_>, s: [f64; 2], rotary: &[[f64; 2]; 2]) -> Result<f64, String> {
        let demand = self.demand(p, s, rotary)?;
        Ok(self.least_seconds(p.motion, &demand, rotary))
    }
    /// `bend_mm` of a turning block, where a limit asks for it. A control
    /// that moves joints runs the linear ones straight.
    fn bend(
        &self,
        p: &Piece<'_>,
        s: [f64; 2],
        rotary: &[[f64; 2]; 2],
        law: BlockLaw,
    ) -> Result<f64, String> {
        if self.limits.max_normal_accel_mm_s2.is_none() || law == BlockLaw::Joints {
            return Ok(0.);
        }
        let part = s.map(|s| self.frame.to_design(on_line(&p.tips, s)));
        if law == BlockLaw::GreatCircle {
            return self
                .follow
                .swing_bend(&p.swing, s, rotary[0], &part, self.gauge_length_mm);
        }
        let turned = (0..2).map(|k| (rotary[1][k] - rotary[0][k]).abs()).sum();
        bend_mm(&self.follow.machine, self.gauge_length_mm, turned, |u| {
            Ok((on_line(&part, u), mix(rotary, u)))
        })
    }
    /// The least time of a block (4.3). Where the tip of a fed one stands
    /// still while the tool turns about it, the feed says nothing of the tip:
    /// the tool's gauge point is held to it, the point farthest from the tip,
    /// so that no part of the cutter outruns the programmed feed.
    fn least_seconds(&self, motion: &Motion, demand: &JointDemand, rotary: &[[f64; 2]; 2]) -> f64 {
        let least = self.limits.least_seconds(
            demand,
            motion.feed_mm_min,
            motion.kind.is_rapid(),
            &self.follow.machine,
        );
        match motion.feed_mm_min {
            Some(feed) if demand.tip_mm < MIN_LINE_MM => {
                let [a, b] = rotary.map(|r| self.follow.machine.axis(&r));
                least.max(60. * angle_between(a, b) * self.gauge_length_mm / feed)
            }
            _ => least,
        }
    }

    /// How far the control may itself move the tool axis over a stretch
    /// (`LoweringOptions::pole_limit_rad`). A path that already runs through
    /// the pole is where the control would put it.
    fn control_moves(&self, piece: usize, s: [f64; 2]) -> Result<f64, String> {
        let (limit, p) = (self.options.pole_limit_rad, &self.pieces[piece]);
        let Wrist::Two { outer, pole, .. } = &self.follow.wrist else {
            return Ok(0.);
        };
        if limit == 0. || p.swing.angle == 0. {
            return Ok(0.);
        }
        for side in [*pole, pole.map(|v| -v)] {
            if p.swing.closest(side) <= AT_POLE || p.swing.range(side, s)[0] > limit {
                continue;
            }
            if limit >= self.options.axis_tolerance_rad {
                return Err(self.named(
                    piece,
                    s[0],
                    &format!(
                        "the tool axis passes within {:.4}° of rotary joint {}'s own axis, where the control moves it by up to its pole limit of {:.4}°, more than the {:.4}° allowed: lower the control's pole limit, allow for it in the axis tolerance, or keep the tool axis farther from that joint's axis",
                        limit.to_degrees(),
                        self.follow.machine.declared().joints[*outer].word,
                        limit.to_degrees(),
                        self.options.axis_tolerance_rad.to_degrees()
                    ),
                ));
            }
            return Ok(limit);
        }
        Ok(0.)
    }

    /// Whether a planned axis turns about the one joint that tilts the tool.
    /// The joint running straight then turns it at a constant rate about the
    /// same line as the plan: where they agree at both ends they agree.
    fn turns_with_joint(&self, swing: &Swing) -> bool {
        matches!(&self.follow.wrist, Wrist::One { axis, .. }
            if norm(cross(*axis, swing.about)) <= AT_POLE)
    }

    /// Whether one block between these joints holds its plan (3.4, step 1).
    fn fits(&self, piece: usize, s: [f64; 2], rotary: &[[f64; 2]; 2]) -> Result<bool, String> {
        let p = &self.pieces[piece];
        if p.fixed.is_some() {
            return Ok(true);
        }
        let machine = &self.follow.machine;
        let law = self.options.law;
        let ends = [0, 1]
            .map(|i| angle_between(machine.axis(&rotary[i]), p.swing.at(s[i])))
            .into_iter()
            .fold(0., f64::max);
        let mut room = self.options.axis_tolerance_rad - ends;
        if law != BlockLaw::Joints {
            room -= self.control_moves(piece, s)?;
        }
        if room < 0. {
            return Ok(false);
        }
        let by_joints = law == BlockLaw::Joints || p.free_rapid();
        if (by_joints || law == BlockLaw::TipLine) && !self.turns_with_joint(&p.swing) {
            // (3.6) against the plan itself: the joints' axis and the plan's
            // agree at the ends, and their second derivatives are at most
            // the square of the turned angles and turn^2 times the radius of
            // the plan's circle.
            let turned: f64 = (0..2).map(|k| (rotary[1][k] - rotary[0][k]).abs()).sum();
            let turn = p.swing.angle * (s[1] - s[0]);
            let bend = turned * turned + turn * turn * p.swing.radius();
            if 2. * metallic::asin((bend / 16.).min(1.)) > room {
                return Ok(false);
            }
        }
        if by_joints {
            let [a, b] = [0, 1].map(|i| self.joints(on_line(&p.tips, s[i]), rotary[i]));
            if machine.block_bounds(&a, &b, self.gauge_length_mm).tip_mm
                > self.options.tip_tolerance_mm
            {
                return Ok(false);
            }
        }
        Ok(law != BlockLaw::GreatCircle || self.steady(p, s, rotary))
    }
    /// For a controller that runs the great circle itself no block is off its
    /// plan. It is split where one short stretch near the pole would hold the
    /// whole block to its feed (by more than a tenth of the time), and where
    /// a joint would swing out past its ends unseen.
    fn steady(&self, p: &Piece<'_>, s: [f64; 2], rotary: &[[f64; 2]; 2]) -> bool {
        let wrist = &self.follow.wrist;
        let joints = &self.follow.machine.declared().joints;
        let rates = wrist.rates(&p.swing, s);
        let unseen = |k: usize| (rates[k] - (rotary[1][k] - rotary[0][k]).abs()) / 2.;
        if !(0..2).all(|k| unseen(k) <= 0.01) {
            return false;
        }
        let need = |rates: [f64; 2]| {
            joints
                .iter()
                .zip(rates)
                .map(|(j, r)| r / j.max_rate_rad_s)
                .fold(0., f64::max)
        };
        let whole = need(rates);
        let tip = norm(sub(p.tips[1], p.tips[0])) * (s[1] - s[0]);
        if whole <= p.motion.feed_mm_min.map_or(0., |f| 60. * tip / f) {
            return true;
        }
        let part = (s[1] - s[0]) / 4.;
        let quarters: f64 = (0..4)
            .map(|i| {
                let from = s[0] + f64::from(i) * part;
                need(wrist.rates(&p.swing, [from, from + part]))
            })
            .sum();
        whole <= 1.1 * quarters
    }

    /// Splits the plan at its middle until every block holds (3.4).
    fn split(
        &self,
        piece: usize,
        branch: i8,
        s: [f64; 2],
        rotary: [[f64; 2]; 2],
        depth: u32,
        out: &mut Vec<Step>,
    ) -> Result<(), String> {
        cancelled(self.cancel)?;
        if self.fits(piece, s, &rotary)? {
            out.push(Step {
                piece,
                through: piece,
                s,
                rotary,
                reposition: false,
            });
            return Ok(());
        }
        if depth == MAX_DEPTH {
            let turned: Vec<String> = self
                .follow
                .machine
                .words()
                .map(|(k, word)| {
                    format!(
                        "{word} from {:.4}° to {:.4}°",
                        rotary[0][k].to_degrees(),
                        rotary[1][k].to_degrees()
                    )
                })
                .collect();
            return Err(self.named(
                piece,
                s[0],
                &format!(
                    "no block is short enough to hold the tool within {} mm and {:.4}° of its plan here ({}): allow more, or move the tool axis off this place",
                    self.options.tip_tolerance_mm,
                    self.options.axis_tolerance_rad.to_degrees(),
                    turned.join(", ")
                ),
            ));
        }
        let middle = (s[0] + s[1]) / 2.;
        let swing = &self.pieces[piece].swing;
        let at = self
            .follow
            .lift(swing, [s[0], middle], rotary[0], branch, 0)
            .map_err(|e| self.named(piece, middle, &e))?;
        self.split(
            piece,
            branch,
            [s[0], middle],
            [rotary[0], at],
            depth + 1,
            out,
        )?;
        self.split(
            piece,
            branch,
            [middle, s[1]],
            [at, rotary[1]],
            depth + 1,
            out,
        )
    }

    /// The path cut at every visit to the pole.
    fn groups(&self) -> Result<Vec<Group>, String> {
        let mut all: Vec<(usize, Stretch)> = vec![];
        for (i, p) in self.pieces.iter().enumerate() {
            cancelled(self.cancel)?;
            self.follow
                .reachable(&p.swing)
                .map_err(|(s, e)| self.named(i, s, &e))?;
            all.extend(self.follow.stretches(&p.swing).into_iter().map(|s| (i, s)));
        }
        // Two moves meet at one axis: both ends are at the pole, or neither.
        for i in 1..all.len() {
            let meet = all[i - 1].1.pole[1] || all[i].1.pole[0];
            all[i - 1].1.pole[1] = meet;
            all[i].1.pole[0] = meet;
        }
        let mut groups: Vec<Group> = vec![];
        for (piece, stretch) in all {
            match groups.last_mut() {
                Some(g) if (g.held && stretch.held) || (!stretch.pole[0] && !g.held) => {
                    g.stretches.push((piece, stretch));
                }
                _ => groups.push(Group {
                    held: stretch.held,
                    from_pole: stretch.pole[0],
                    stretches: vec![(piece, stretch)],
                }),
            }
        }
        Ok(groups)
    }
    fn run(&self, group: &Group, branch: i8, start: Option<[f64; 2]>) -> Result<Run, String> {
        let (piece, first) = &group.stretches[0];
        let start = match start {
            Some(at) => at,
            None => self
                .follow
                .leave(&self.pieces[*piece].swing, first.s, branch)
                .map_err(|e| self.named(*piece, first.s[0], &e))?,
        };
        let mut run = Run {
            start,
            steps: vec![],
            low: start,
            high: start,
            seconds: 0.,
        };
        let mut at = start;
        for (piece, stretch) in &group.stretches {
            let p = &self.pieces[*piece];
            let end = self
                .follow
                .arrive(&p.swing, stretch, at, branch)
                .map_err(|e| self.named(*piece, stretch.s[1], &e))?;
            let before = run.steps.len();
            self.split(*piece, branch, stretch.s, [at, end], 0, &mut run.steps)?;
            for step in &run.steps[before..] {
                run.seconds += self.seconds(p, step.s, &step.rotary)?;
                // The joints are linear in a block but for a controller that
                // runs the great circle: there they pass their ends by at
                // most half of what they turn beyond the difference.
                let rates = if self.options.law == BlockLaw::GreatCircle {
                    self.follow.wrist.rates(&p.swing, step.s)
                } else {
                    [0.; 2]
                };
                for (k, rate) in rates.into_iter().enumerate() {
                    let [a, b] = [step.rotary[0][k], step.rotary[1][k]];
                    let out = ((rate - (b - a).abs()) / 2.).max(0.);
                    run.low[k] = run.low[k].min(a.min(b) - out);
                    run.high[k] = run.high[k].max(a.max(b) + out);
                }
            }
            at = end;
        }
        Ok(run)
    }

    /// The whole turns a run may be taken with, coming from `at`.
    fn shifts(&self, run: &Run, at: [f64; 2], from_pole: bool) -> Vec<[f64; 2]> {
        let joints = &self.follow.machine.declared().joints;
        let holds = |k: usize, shift: f64| {
            joints
                .get(k)
                .and_then(|j| j.travel_rad)
                .is_none_or(|[low, high]| {
                    run.low[k] + shift >= low - TRAVEL_RAD
                        && run.high[k] + shift <= high + TRAVEL_RAD
                })
        };
        let (true, Wrist::Two { outer, inner, .. }) = (from_pole, &self.follow.wrist) else {
            // It goes on from joints already standing.
            return if holds(0, 0.) && holds(1, 0.) {
                vec![[0.; 2]]
            } else {
                vec![]
            };
        };
        // The tilt goes on from where it is: a whole turn of it would swing
        // the tool round.
        let tilt = nearest(run.start[*inner], at[*inner]) - run.start[*inner];
        if (run.start[*inner] + tilt - at[*inner]).abs() > START_RAD || !holds(*inner, tilt) {
            return vec![];
        }
        let turns = match joints[*outer].travel_rad {
            // Without an end a longer way round is never less.
            None => vec![nearest_low(run.start[*outer], at[*outer]) - run.start[*outer]],
            Some([low, high]) => {
                let first = ((low - TRAVEL_RAD - run.low[*outer]) / TAU).ceil();
                (0..)
                    .map(|n| TAU * (first + f64::from(n)))
                    .take_while(|shift| run.high[*outer] + shift <= high + TRAVEL_RAD)
                    .collect()
            }
        };
        turns
            .into_iter()
            .map(|turn| {
                let mut shift = [0.; 2];
                shift[*outer] = turn;
                shift[*inner] = tilt;
                shift
            })
            .collect()
    }
    /// The seconds the outer joint takes to turn in place.
    fn reposition_seconds(&self, from: [f64; 2], to: [f64; 2]) -> f64 {
        let Wrist::Two { outer, .. } = &self.follow.wrist else {
            return 0.;
        };
        let turn = (to[*outer] - from[*outer]).abs();
        if turn <= SAME_RAD {
            0.
        } else {
            turn / (self.follow.machine.declared().joints[*outer].max_rate_rad_s
                * self.options.reposition_rate_share)
        }
    }
    /// Whether the joint the machine prefers a sign for has it where the run
    /// turns it farthest.
    fn preferred(&self, run: &Run, shift: [f64; 2]) -> bool {
        let machine = &self.follow.machine;
        machine.declared().prefer.as_ref().is_none_or(|p| {
            machine.words().any(|(k, word)| {
                let (low, high) = (run.low[k] + shift[k], run.high[k] + shift[k]);
                word == p.word
                    && if p.positive {
                        high.abs() >= low.abs()
                    } else {
                        low.abs() >= high.abs()
                    }
            })
        })
    }
    /// Why a run fits no whole turn of its joints: the first place where a
    /// joint is past its travel.
    fn past_travel(&self, run: &Run, at: [f64; 2]) -> String {
        let machine = &self.follow.machine;
        let joints = &machine.declared().joints;
        let shift: [f64; 2] = std::array::from_fn(|k| nearest(run.start[k], at[k]) - run.start[k]);
        for step in &run.steps {
            for i in 0..2 {
                for (k, word) in machine.words() {
                    let v = step.rotary[i][k] + shift[k];
                    if let Some([low, high]) = joints[k].travel_rad
                        && !(low - TRAVEL_RAD..=high + TRAVEL_RAD).contains(&v)
                    {
                        let axis = self.pieces[step.piece].swing.at(step.s[i]);
                        let why = match machine.reach_axis(axis, at) {
                            Ok(found) if found.is_empty() => machine.unreachable(axis),
                            _ => format!(
                                "followed from its start, {word} would turn to {:.3}°, outside its travel {:.3}° to {:.3}°: start with {word} a whole turn away, divide the pass where the tool can lift off, or place the part turned",
                                v.to_degrees(),
                                low.to_degrees(),
                                high.to_degrees()
                            ),
                        };
                        return self.named(step.piece, step.s[i], &why);
                    }
                }
            }
        }
        let (piece, s) = run
            .steps
            .first()
            .map_or((0, 0.), |step| (step.piece, step.s[0]));
        self.named(
            piece,
            s,
            "the rotary joints' travel leaves no way to follow the tool axis from here: divide the pass, or place the part turned",
        )
    }

    /// The rotary joints along the whole path: least time over the branch and
    /// the whole turns taken at each visit to the pole, the only places where
    /// they may change (2.6).
    fn choose(&self, start: [f64; 2]) -> Result<Vec<Step>, String> {
        let groups = self.groups()?;
        let Some(first) = groups.first() else {
            return Ok(vec![]);
        };
        // The joints must stand where the first move begins.
        let (piece, stretch) = &first.stretches[0];
        let axis = self.pieces[*piece].swing.at(stretch.s[0]);
        let (branch, away) = self
            .follow
            .branch(axis, start)
            .map_err(|e| self.named(*piece, stretch.s[0], &e))?;
        if away > START_RAD {
            return Err(self.named(
                *piece,
                stretch.s[0],
                &format!(
                    "the rotary joints stand at {}, which does not point the tool along this axis: position them before the path begins",
                    self.angles(start)
                ),
            ));
        }
        for (k, word) in self.follow.machine.words() {
            if let Some([low, high]) = self.follow.machine.declared().joints[k].travel_rad
                && !(low - TRAVEL_RAD..=high + TRAVEL_RAD).contains(&start[k])
            {
                return Err(format!(
                    "rotary joint {word} is said to start at {:.4}°, outside its travel {:.4}° to {:.4}°",
                    start[k].to_degrees(),
                    low.to_degrees(),
                    high.to_degrees()
                ));
            }
        }
        let mut states = vec![State {
            cost: 0.,
            at: start,
            shift: [0.; 2],
            run: None,
            back: 0,
            preferred: true,
        }];
        let mut passed: Vec<(Vec<Run>, Vec<State>)> = vec![];
        for (g, group) in groups.iter().enumerate() {
            cancelled(self.cancel)?;
            let mut runs = vec![];
            let mut next: Vec<State> = vec![];
            if group.held {
                next.extend(states.iter().enumerate().map(|(back, s)| State {
                    run: None,
                    back,
                    ..*s
                }));
            } else {
                // Whole turns of a joint without an end do not matter to what
                // follows: one way through stands for them all.
                let endless = |k: usize| {
                    matches!(&self.follow.wrist, Wrist::Two { outer, .. } if *outer == k)
                        && self.follow.machine.declared().joints[k]
                            .travel_rad
                            .is_none()
                };
                let alike = |a: &State, b: &State| {
                    a.run == b.run
                        && (0..2).all(|k| endless(k) || (a.shift[k] - b.shift[k]).abs() < 1.)
                };
                let mut refused = None;
                let ways: Vec<(i8, Option<[f64; 2]>)> = if group.from_pole {
                    vec![(1, None), (-1, None)]
                } else {
                    // Only the first group can begin off the pole. At the edge
                    // of the machine's reach its two solutions are one, and
                    // the path may leave on either.
                    debug_assert_eq!(g, 0);
                    match &self.follow.wrist {
                        Wrist::Two { .. } if branch == 0 => {
                            vec![(1, Some(start)), (-1, Some(start))]
                        }
                        _ => vec![(branch, Some(start))],
                    }
                };
                for (branch, from) in ways {
                    match self.run(group, branch, from) {
                        Ok(run) => runs.push(run),
                        Err(e) => {
                            cancelled(self.cancel)?;
                            refused.get_or_insert(e);
                        }
                    }
                }
                for (r, run) in runs.iter().enumerate() {
                    let end = run.steps.last().map_or(run.start, |s| s.rotary[1]);
                    for (back, s) in states.iter().enumerate() {
                        for shift in self.shifts(run, s.at, group.from_pole) {
                            let enter = std::array::from_fn(|k| run.start[k] + shift[k]);
                            let state = State {
                                cost: s.cost + self.reposition_seconds(s.at, enter) + run.seconds,
                                at: std::array::from_fn(|k| end[k] + shift[k]),
                                shift,
                                run: Some(r),
                                back,
                                preferred: self.preferred(run, shift),
                            };
                            match next.iter_mut().find(|n| alike(n, &state)) {
                                Some(n) if cheaper(state.cost, n.cost) => *n = state,
                                Some(_) => {}
                                None => next.push(state),
                            }
                        }
                    }
                }
                if next.is_empty() {
                    return Err(match runs.first() {
                        Some(run) => self.past_travel(run, states[0].at),
                        None => refused.unwrap_or_else(|| "no way along the path".into()),
                    });
                }
                next.sort_by(|a, b| {
                    b.preferred
                        .cmp(&a.preferred)
                        .then(a.at[0].total_cmp(&b.at[0]))
                        .then(a.at[1].total_cmp(&b.at[1]))
                });
            }
            passed.push((runs, next.clone()));
            states = next;
        }
        let mut best = 0;
        for (i, s) in states.iter().enumerate() {
            if cheaper(s.cost, states[best].cost) {
                best = i;
            }
        }
        let mut way = vec![0; passed.len()];
        for g in (0..passed.len()).rev() {
            way[g] = best;
            best = passed[g].1[best].back;
        }
        Ok(self.assemble(&groups, &passed, &way, start))
    }
    fn angles(&self, rotary: [f64; 2]) -> String {
        self.follow
            .machine
            .words()
            .map(|(k, w)| format!("{w} {:.4}°", rotary[k].to_degrees()))
            .collect::<Vec<_>>()
            .join(", ")
    }
    fn assemble(
        &self,
        groups: &[Group],
        passed: &[(Vec<Run>, Vec<State>)],
        way: &[usize],
        start: [f64; 2],
    ) -> Vec<Step> {
        let joints = &self.follow.machine.declared().joints;
        let inside = |mut v: [f64; 2]| {
            for (value, joint) in v.iter_mut().zip(joints) {
                if let Some([low, high]) = joint.travel_rad {
                    *value = value.clamp(low, high);
                }
            }
            v
        };
        let mut at = start;
        let mut out: Vec<Step> = vec![];
        for (group, ((runs, states), &chosen)) in groups.iter().zip(passed.iter().zip(way)) {
            let state = &states[chosen];
            let Some(run) = state.run.map(|r| &runs[r]) else {
                for (piece, stretch) in &group.stretches {
                    out.push(Step {
                        piece: *piece,
                        through: *piece,
                        s: stretch.s,
                        rotary: [at; 2],
                        reposition: false,
                    });
                }
                continue;
            };
            let turned = |v: [f64; 2]| inside(std::array::from_fn(|k| v[k] + state.shift[k]));
            let enter = turned(run.start);
            if let (true, Wrist::Two { outer, .. }) = (group.from_pole, &self.follow.wrist)
                && (enter[*outer] - at[*outer]).abs() > SAME_RAD
            {
                let (piece, stretch) = &group.stretches[0];
                let mut to = at;
                to[*outer] = enter[*outer];
                out.push(Step {
                    piece: *piece,
                    through: *piece,
                    s: [stretch.s[0]; 2],
                    rotary: [at, to],
                    reposition: true,
                });
                at = to;
            }
            for step in &run.steps {
                let to = turned(step.rotary[1]);
                // Holding still is holding still, to the last digit.
                let to = if step.rotary[0] == step.rotary[1] {
                    at
                } else {
                    to
                };
                out.push(Step {
                    rotary: [at, to],
                    ..*step
                });
                at = to;
            }
        }
        out
    }
    /// Joins neighbours that one block holds as well: halving leaves up to
    /// twice the blocks a path needs, and a posted program holds only what
    /// the controller needs.
    fn join(&self, steps: Vec<Step>) -> Result<Vec<Step>, String> {
        let mut out: Vec<Step> = Vec::with_capacity(steps.len());
        for step in steps {
            cancelled(self.cancel)?;
            if let Some(last) = out.last_mut()
                && last.piece == step.piece
                && !last.reposition
                && !step.reposition
                && self.pieces[step.piece].fixed.is_none()
            {
                let (s, rotary) = ([last.s[0], step.s[1]], [last.rotary[0], step.rotary[1]]);
                if self.fits(step.piece, s, &rotary)? {
                    (last.s, last.rotary) = (s, rotary);
                    continue;
                }
            }
            out.push(step);
        }
        if self.chains.is_empty() {
            return Ok(out);
        }
        // A planner writes a straight move round a rotary axis as a chain of
        // moves (`crate::rotary`); by 7.1 the joints run it in one block.
        let mut steps = out.as_slice();
        let mut joined = Vec::with_capacity(steps.len());
        for chain in &self.chains {
            let (own, rest) = steps.split_at(steps.partition_point(|s| s.piece < chain.end));
            self.chained(chain.clone(), own, &mut joined)?;
            steps = rest;
        }
        Ok(joined)
    }
    /// The blocks of a chain: one where that holds the plan, else those of
    /// its two halves. `own`: its pieces' own.
    fn chained(
        &self,
        chain: Range<usize>,
        own: &[Step],
        out: &mut Vec<Step>,
    ) -> Result<(), String> {
        cancelled(self.cancel)?;
        let (Some(first), Some(last)) = (own.first(), own.last()) else {
            return Ok(());
        };
        if chain.len() == 1 {
            out.extend_from_slice(own);
            return Ok(());
        }
        let rotary = [first.rotary[0], last.rotary[1]];
        if self.chain_fits(chain.clone(), &rotary) {
            out.push(Step {
                piece: chain.start,
                through: chain.end - 1,
                s: [0., 1.],
                rotary,
                reposition: false,
            });
            return Ok(());
        }
        let middle = chain.start + chain.len() / 2;
        let (before, after) = own.split_at(own.partition_point(|s| s.piece < middle));
        self.chained(chain.start..middle, before, out)?;
        self.chained(middle..chain.end, after, out)
    }
    /// The joints at the two ends of a chain.
    fn chain_ends(&self, chain: &Range<usize>, rotary: &[[f64; 2]; 2]) -> [Joints; 2] {
        [
            self.joints(self.pieces[chain.start].tips[0], rotary[0]),
            self.joints(self.pieces[chain.end - 1].tips[1], rotary[1]),
        ]
    }
    /// `fits` for one block over a chain, whose pieces are equal shares of
    /// it: over each piece the block's share is held to that piece's own tip
    /// line and tool axis. It does not meet the plan at the piece's ends to
    /// begin with, so how far it is off there counts too.
    fn chain_fits(&self, chain: Range<usize>, rotary: &[[f64; 2]; 2]) -> bool {
        let machine = &self.follow.machine;
        let ends = self.chain_ends(&chain, rotary);
        let count = chain.len() as f64;
        self.pieces[chain].iter().enumerate().all(|(k, p)| {
            let share = [k, k + 1].map(|k| joints_between(&ends, k as f64 / count));
            let (mut tip, mut axis) = (0f64, 0f64);
            for (joints, (at, s)) in share.iter().zip(p.tips.iter().zip([0., 1.])) {
                let pose = machine.forward(joints, self.gauge_length_mm);
                tip = tip.max(norm(sub(pose.tip, self.frame.to_design(*at))));
                axis = axis.max(angle_between(pose.axis, p.swing.at(s)));
            }
            // As in `fits`: the joints' tip against its chord (3.4). The axis
            // needs no more than its ends: a chain turns about the joint.
            self.turns_with_joint(&p.swing)
                && tip
                    + machine
                        .block_bounds(&share[0], &share[1], self.gauge_length_mm)
                        .tip_mm
                    <= self.options.tip_tolerance_mm
                && axis <= self.options.axis_tolerance_rad
        })
    }

    fn axis_law(&self, p: &Piece<'_>, s: [f64; 2], rotary: [[f64; 2]; 2], still: bool) -> AxisLaw {
        let [from_rad, to_rad] = rotary;
        match (p.motion.axis, self.options.law) {
            (AxisLaw::Fixed, _) => AxisLaw::Fixed,
            (_, BlockLaw::Joints) => AxisLaw::Joints { from_rad, to_rad },
            (
                AxisLaw::Turn {
                    start,
                    about,
                    angle_rad,
                },
                BlockLaw::GreatCircle,
            ) if !still => AxisLaw::Turn {
                start: if s[0] == 0. {
                    start
                } else {
                    unit(rotate(about, s[0] * angle_rad, start))
                },
                about,
                angle_rad: if s == [0., 1.] {
                    angle_rad
                } else {
                    angle_rad * (s[1] - s[0])
                },
            },
            _ => AxisLaw::TipLine { from_rad, to_rad },
        }
    }
    /// The outer joint turned in place (2.5). Without tool centre point mode
    /// the linear joints follow the work round, a chord at a time.
    fn reposition(&self, step: &Step, out: &mut Vec<Draft>) -> Result<(), String> {
        let p = &self.pieces[step.piece];
        let tip = on_line(&p.tips, step.s[0]);
        let machine = &self.follow.machine;
        let by_joints = self.options.law == BlockLaw::Joints || p.free_rapid();
        let part =
            |n: u32, i: u32| [i, i + 1].map(|i| mix(&step.rotary, f64::from(i) / f64::from(n)));
        let holds = |n: u32| {
            (0..n).all(|i| {
                let [a, b] = part(n, i).map(|r| self.joints(tip, r));
                machine.block_bounds(&a, &b, self.gauge_length_mm).tip_mm
                    <= self.options.tip_tolerance_mm
            })
        };
        let mut n = 1;
        while by_joints && !holds(n) {
            cancelled(self.cancel)?;
            n += n.div_ceil(8);
            if n > 1 << 20 {
                return Err(self.named(
                    step.piece,
                    step.s[0],
                    "turning the outer rotary joint in place takes over a million blocks at this tip tolerance: allow more",
                ));
            }
        }
        for i in 0..n {
            let rotary = part(n, i);
            let joints = rotary.map(|r| self.joints(tip, r));
            let runs = if by_joints {
                Runs::Joints
            } else {
                Runs::TipLine
            };
            let law = if by_joints {
                BlockLaw::Joints
            } else {
                BlockLaw::TipLine
            };
            let bend_mm = self.bend(p, [step.s[0]; 2], &rotary, law)?;
            let mut demand = demand_of(
                &self.follow,
                self.frame,
                self.gauge_length_mm,
                &[tip; 2],
                &rotary,
                &runs,
            )?;
            demand.rotary_rad = demand
                .rotary_rad
                .map(|v| v / self.options.reposition_rate_share);
            out.push(Draft {
                motion: Motion {
                    curve: Curve::Line {
                        start: tip,
                        end: tip,
                    },
                    axis: self.axis_law(p, step.s, rotary, true),
                    ..p.motion.clone()
                },
                joints,
                demand,
                bend_mm,
                reposition: true,
            });
        }
        Ok(())
    }
    /// A tip curve with the axis held. A line stays one block. An arc or
    /// helix stays one where the program's words are the linear joints and
    /// its plane is one of the machine's (G17-G19). Otherwise the mode has no
    /// plane for it: tool centre point modes are described for straight feed
    /// moves (Centroid CNC12 v4.20 mill manual, 12.17, G43.4: "any feed move
    /// (G1)"), and a tilted plane has no word. It is written as chords, each
    /// within the tip tolerance of the arc at equal parameter.
    fn held(&self, path: &PreparedCurve, step: &Step, out: &mut Vec<Draft>) -> Result<(), String> {
        let p = &self.pieces[step.piece];
        let rotary = step.rotary;
        let mut push = |curve: Curve| -> Result<(), String> {
            let tips = [curve.start(), curve.end()];
            let prepared = curve.prepare(self.options.tip_tolerance_mm)?;
            // A chord of an arc is held as the arc it stands for.
            let share = prepared.length_mm() / path.length_mm();
            out.push(Draft {
                bend_mm: held_bend_mm(path)? * share * share,
                demand: demand_of(
                    &self.follow,
                    self.frame,
                    self.gauge_length_mm,
                    &tips,
                    &rotary,
                    &Runs::Held(&prepared),
                )?,
                joints: tips.map(|t| self.joints(t, rotary[0])),
                motion: Motion {
                    curve,
                    ..p.motion.clone()
                },
                reposition: false,
            });
            Ok(())
        };
        let (Curve::Arc {
            plane, sweep_rad, ..
        }
        | Curve::Helix {
            plane, sweep_rad, ..
        }) = path.curve()
        else {
            return push(path.curve().clone());
        };
        let place = joint_frame(
            &self.follow.machine,
            self.frame,
            &rotary[0],
            self.gauge_length_mm,
        );
        let normal = [place.x, place.y, place.z][plane.axes()[2]];
        let principal =
            (0..3).any(|k| metallic::hypot(normal[(k + 1) % 3], normal[(k + 2) % 3]) <= AT_POLE);
        if self.options.law == BlockLaw::Joints && principal {
            return push(path.curve().clone());
        }
        // The declared end may be off the circle by its gap, which the last
        // chord then takes on top of its own error.
        let room = self.options.tip_tolerance_mm - crate::post::endpoint_gap(path.curve());
        let count = (path.chord_error(1.) / room)
            .sqrt()
            .max(sweep_rad.abs() / FRAC_PI_2)
            .ceil();
        if !(room > 0. && count <= 1e6) {
            return Err(self.named(
                step.piece,
                0.,
                &format!(
                    "this arc cannot be written as lines within {} mm: allow more, or plan it to a finer tolerance",
                    self.options.tip_tolerance_mm
                ),
            ));
        }
        let mut n = count as u32;
        while path.chord_error(1. / f64::from(n)) > room {
            n += 1;
        }
        let mut from = path.position(0.)?;
        for i in 1..=n {
            cancelled(self.cancel)?;
            let to = path.position(f64::from(i) / f64::from(n))?;
            push(Curve::Line {
                start: from,
                end: to,
            })?;
            from = to;
        }
        Ok(())
    }

    fn blocks(&self, steps: &[Step]) -> Result<Vec<LoweredBlock>, String> {
        let mut drafts: Vec<Draft> = Vec::with_capacity(steps.len());
        for step in steps {
            cancelled(self.cancel)?;
            let p = &self.pieces[step.piece];
            if step.reposition {
                self.reposition(step, &mut drafts)?;
            } else if step.through > step.piece {
                let chain = step.piece..step.through + 1;
                let joints = self.chain_ends(&chain, &step.rotary);
                let run = &self.pieces[chain];
                drafts.push(Draft {
                    motion: Motion {
                        curve: Curve::Line {
                            start: p.tips[0],
                            end: self.pieces[step.through].tips[1],
                        },
                        axis: self.axis_law(p, step.s, step.rotary, false),
                        ..p.motion.clone()
                    },
                    // The feed is along the planned path, not from end to end.
                    demand: JointDemand {
                        tip_mm: run.iter().map(|p| norm(sub(p.tips[1], p.tips[0]))).sum(),
                        rotary_rad: std::array::from_fn(|k| {
                            (step.rotary[1][k] - step.rotary[0][k]).abs()
                        }),
                        linear_mm: std::array::from_fn(|i| {
                            (joints[1].linear_mm[i] - joints[0].linear_mm[i]).abs()
                        }),
                    },
                    joints,
                    bend_mm: 0.,
                    reposition: false,
                });
            } else if let Some(path) = &p.fixed {
                self.held(path, step, &mut drafts)?;
            } else {
                let tips = step.s.map(|s| on_line(&p.tips, s));
                drafts.push(Draft {
                    motion: Motion {
                        curve: Curve::Line {
                            start: tips[0],
                            end: tips[1],
                        },
                        axis: self.axis_law(p, step.s, step.rotary, false),
                        ..p.motion.clone()
                    },
                    joints: [0, 1].map(|i| self.joints(tips[i], step.rotary[i])),
                    demand: self.demand(p, step.s, &step.rotary)?,
                    bend_mm: self.bend(p, step.s, &step.rotary, self.options.law)?,
                    reposition: false,
                });
            }
        }
        let machine = &self.follow.machine;
        let mut seconds: Vec<f64> = drafts
            .iter()
            .map(|d| {
                let bend = match self.limits.max_normal_accel_mm_s2 {
                    Some(limit) => (d.bend_mm / limit).sqrt(),
                    None => 0.,
                };
                self.least_seconds(&d.motion, &d.demand, &d.joints.map(|j| j.rotary_rad))
                    .max(bend)
            })
            .collect();
        let turned: Vec<[f64; 2]> = drafts
            .iter()
            .map(|d| std::array::from_fn(|k| d.joints[1].rotary_rad[k] - d.joints[0].rotary_rad[k]))
            .collect();
        let declared = &machine.declared().joints;
        let accelerations =
            std::array::from_fn(|k| declared.get(k).and_then(|j| j.max_acceleration_rad_s2));
        settle_rates(&turned, &mut seconds, accelerations);
        drafts
            .into_iter()
            .zip(seconds)
            .map(|(d, seconds)| {
                let mut motion = d.motion;
                let mut limited = false;
                if let Some(feed) = motion.feed_mm_min
                    && d.demand.tip_mm > 0.
                {
                    let programmed = 60. * d.demand.tip_mm / feed;
                    // Longer by more than the rounding of two quotients.
                    limited = seconds > programmed * (1. + 1e-12);
                    if limited {
                        if matches!(motion.kind, MoveKind::Tap | MoveKind::Thread) {
                            return Err(format!(
                                "{}, move {}: the feed is synchronized to the spindle, and the machine's axis limits would lower it from {feed} mm/min: lower the spindle speed",
                                motion.operation, motion.id
                            ));
                        }
                        motion.feed_mm_min = Some(60. * d.demand.tip_mm / seconds);
                    }
                }
                Ok(LoweredBlock {
                    motion,
                    joints: d.joints,
                    path_mm: d.demand.tip_mm,
                    seconds,
                    limited,
                    reposition: d.reposition,
                })
            })
            .collect()
    }
}

/// One tool's consecutive planned motions, in setup coordinates (`frame`
/// places them in the part), as the blocks a controller runs. `start` is where
/// the rotary joints stand; they must already point the tool along the first
/// motion's axis.
///
/// Between visits to the pole (the tool along the outer rotary joint, 2.5) the
/// joints follow the axis one way only. At the pole the path goes on through
/// it with the tilt changing sign, or turns the outer joint in place; the
/// least time over the whole path decides, within every joint's travel.
///
/// On a machine with one rotary joint, under law P4, a chain of motions that
/// is one straight joint move (7.1, `rotary::straight_runs`) is one block.
#[allow(clippy::too_many_arguments)]
pub fn lower(
    motions: &[Motion],
    frame: &WorkFrame,
    machine: &PreparedKinematics,
    gauge_length_mm: f64,
    start: [f64; 2],
    limits: &RotaryLimits,
    options: &LoweringOptions,
    cancel: &impl CancelSignal,
) -> Result<Vec<LoweredBlock>, String> {
    options.validate()?;
    limits.validate()?;
    frame.validate()?;
    if !gauge_length_mm.is_finite() || !start.iter().all(|v| v.is_finite()) {
        return Err("lowering needs a finite gauge length and finite rotary start angles".into());
    }
    let mut pieces: Vec<Piece<'_>> = Vec::with_capacity(motions.len());
    for m in motions {
        let refuse = |why: String| Err(format!("{}, move {}: {why}", m.operation, m.id));
        if let Err(e) = m.validate_pose_feed(None) {
            return refuse(e);
        }
        let Some(swing) = swing_of(m, frame) else {
            return refuse(
                "it is given by its rotary joints already: lower the planned moves, not lowered ones"
                    .into(),
            );
        };
        let tips = [m.curve.start(), m.curve.end()];
        let fixed = if m.axis.is_fixed() {
            match m.curve.prepare(options.tip_tolerance_mm) {
                Ok(path) => Some(path),
                Err(e) => return refuse(e),
            }
        } else {
            // Numeric safety, as `Curve::prepare` holds a line's ends.
            if !tips
                .iter()
                .flatten()
                .all(|v| v.is_finite() && v.abs() <= 1e6)
            {
                return refuse("motion endpoints must be finite, within ±1e6 mm".into());
            }
            if tips[0] == tips[1] && swing.path() <= SLACK {
                return refuse("neither the tip nor the tool axis moves".into());
            }
            None
        };
        if let Some(p) = pieces.last() {
            if p.motion.tool != m.tool {
                return refuse(format!(
                    "its tool is {}, not {}: lower one tool's moves at a time",
                    m.tool, p.motion.tool
                ));
            }
            if p.tips[1] != tips[0] {
                return refuse(format!("it does not start where move {} ends", p.motion.id));
            }
            // The rounding of a turn, and of the vectors planned from it.
            let jump = angle_between(p.swing.at(1.), swing.start);
            if jump > 1e-8 {
                return refuse(format!(
                    "its tool axis starts {:.6}° from where move {} leaves it",
                    jump.to_degrees(),
                    p.motion.id
                ));
            }
        }
        pieces.push(Piece {
            motion: m,
            tips,
            swing,
            fixed,
        });
    }
    let mut lowering = Lowering {
        follow: Follower::new(machine),
        frame,
        gauge_length_mm,
        limits,
        options,
        pieces,
        chains: vec![],
        cancel,
    };
    let steps = lowering.choose(start)?;
    // Only a controller that moves joints runs a straight joint move in a
    // block, and round one axis only one rotary joint is.
    if options.law == BlockLaw::Joints && machine.rotary() == 1 {
        lowering.chains = crate::rotary::straight_runs(motions, frame, machine, gauge_length_mm)?;
    }
    let steps = lowering.join(steps)?;
    lowering.blocks(&steps)
}

/// The input of [`lower`] as JSON: its arguments by name.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LoweringInput {
    motions: Vec<Motion>,
    frame: WorkFrame,
    machine: crate::kinematics::Kinematics,
    gauge_length_mm: f64,
    start: [f64; 2],
    limits: RotaryLimits,
    options: LoweringOptions,
}
/// [`lower`] from JSON to JSON: the list of blocks.
pub fn lower_json(input: &str, cancel: &impl CancelSignal) -> Result<String, String> {
    let i: LoweringInput = serde_json::from_str(input).map_err(|e| format!("lowering: {e}"))?;
    let blocks = lower(
        &i.motions,
        &i.frame,
        &i.machine.prepare()?,
        i.gauge_length_mm,
        i.start,
        &i.limits,
        &i.options,
        cancel,
    )?;
    serde_json::to_string(&blocks).map_err(|e| e.to_string())
}

/// One joint value per pose along a path of tool axes (part coordinates):
/// the least total time `sum max(seconds, joint turn / joint rate)` over the
/// solutions of each axis and every whole turn inside the joints' travel
/// (2.6).
///
/// `seconds` has the time the tip takes from each pose to the next at its
/// feed: one fewer than the poses, or as many when the first is the time from
/// `start` to the first pose. From `start` any solution may be taken; after
/// that the two solutions of 2.3 change into each other only at a pose where
/// they meet. A joint an axis leaves free takes one of the values the path
/// gives it before or after (or `start`'s). Equal times are decided by the
/// declared preference, then by the lower joint values.
pub fn choose_joints(
    axes: &[Vec3],
    seconds: &[f64],
    machine: &PreparedKinematics,
    start: [f64; 2],
) -> Result<Vec<[f64; 2]>, String> {
    let n = axes.len();
    if seconds.len() != n && seconds.len() + 1 != n {
        return Err(format!(
            "{n} tool axes need the times between them: {} or {n}, not {}",
            n.saturating_sub(1),
            seconds.len()
        ));
    }
    if !seconds.iter().all(|t| t.is_finite() && *t >= 0.) || !start.iter().all(|v| v.is_finite()) {
        return Err("times between poses are finite and not negative, start angles finite".into());
    }
    let joints = &machine.declared().joints;
    let lead = n - seconds.len().min(n);
    // Whole turns of a joint without an end do not matter to what follows:
    // one value stands for them all, and each step takes the nearest.
    let endless = |k: usize| joints.get(k).is_some_and(|j| j.travel_rad.is_none());
    #[derive(Clone, Copy)]
    struct Choice {
        rotary: [f64; 2],
        branch: i8,
    }
    let mut decided: Vec<[Vec<f64>; 2]> = Vec::with_capacity(n);
    for axis in axes {
        let mut own: [Vec<f64>; 2] = [vec![], vec![]];
        for s in machine.reach_axis(*axis, start)? {
            for (k, own) in own.iter_mut().enumerate() {
                if !s.free[k] && !own.contains(&s.rotary_rad[k]) {
                    own.push(s.rotary_rad[k]);
                }
            }
        }
        decided.push(own);
    }
    // The nearest poses on either side that decide each joint.
    let mut before: Vec<[Option<usize>; 2]> = vec![[None; 2]; n];
    let mut after = before.clone();
    for i in 0..n {
        for k in 0..2 {
            before[i][k] = if decided[i][k].is_empty() {
                i.checked_sub(1).and_then(|p| before[p][k])
            } else {
                Some(i)
            };
        }
    }
    for i in (0..n).rev() {
        for k in 0..2 {
            after[i][k] = if decided[i][k].is_empty() {
                after.get(i + 1).and_then(|a| a[k])
            } else {
                Some(i)
            };
        }
    }
    let preferred = |c: &Choice| {
        machine.declared().prefer.as_ref().is_none_or(|p| {
            machine.words().any(|(k, w)| {
                w == p.word
                    && if p.positive {
                        c.rotary[k] >= -AT_POLE
                    } else {
                        c.rotary[k] <= AT_POLE
                    }
            })
        })
    };
    // The best way to each choice of the pose before: its cost, its joints
    // as reached, its branch.
    let mut reached: Vec<(f64, [f64; 2], i8)> = vec![(0., start, 0)];
    let mut history: Vec<(Vec<[f64; 2]>, Vec<usize>)> = Vec::with_capacity(n);
    for (i, axis) in axes.iter().enumerate() {
        let mut choices: Vec<Choice> = vec![];
        let mut keeps: [Vec<f64>; 2] = [vec![start[0]], vec![start[1]]];
        for (k, keep) in keeps.iter_mut().enumerate() {
            // A joint this pose decides needs no value to keep.
            if !decided[i][k].is_empty() {
                continue;
            }
            for from in [before[i][k], after[i][k]].into_iter().flatten() {
                for v in &decided[from][k] {
                    if !keep.contains(v) {
                        keep.push(*v);
                    }
                }
            }
        }
        for a in &keeps[0] {
            for b in &keeps[1] {
                for s in machine.reach_axis(*axis, [*a, *b])? {
                    let rotary: [f64; 2] = std::array::from_fn(|k| {
                        if endless(k) {
                            s.rotary_rad[k] - TAU * (s.rotary_rad[k] / TAU).round()
                        } else {
                            s.rotary_rad[k]
                        }
                    });
                    let same = |c: &Choice| {
                        c.branch == s.branch
                            && (0..2).all(|k| {
                                let off = c.rotary[k] - rotary[k];
                                off.abs() <= SLACK || endless(k) && (off.abs() - TAU).abs() <= SLACK
                            })
                    };
                    if !choices.iter().any(same) {
                        choices.push(Choice {
                            rotary,
                            branch: s.branch,
                        });
                    }
                }
            }
        }
        if choices.is_empty() {
            return Err(format!("pose {i}: {}", machine.unreachable(*axis)));
        }
        choices.sort_by(|a, b| {
            preferred(b)
                .cmp(&preferred(a))
                .then(a.rotary[0].total_cmp(&b.rotary[0]))
                .then(a.rotary[1].total_cmp(&b.rotary[1]))
        });
        let least = if i < lead { 0. } else { seconds[i - lead] };
        let mut next = vec![];
        let mut backs = vec![];
        for c in &choices {
            let mut best: Option<(f64, [f64; 2], usize)> = None;
            for (back, (cost, at, branch)) in reached.iter().enumerate() {
                if *branch != 0 && c.branch != 0 && *branch != c.branch {
                    continue;
                }
                let to: [f64; 2] = std::array::from_fn(|k| {
                    if endless(k) {
                        nearest_low(c.rotary[k], at[k])
                    } else {
                        c.rotary[k]
                    }
                });
                let cost = cost + least.max(machine.index_time_s(at, &to));
                if best.is_none_or(|b| cheaper(cost, b.0)) {
                    best = Some((cost, to, back));
                }
            }
            if let Some((cost, to, back)) = best {
                next.push((cost, to, c.branch));
                backs.push(back);
            }
        }
        if next.is_empty() {
            // The pose has solutions, on the other branch only.
            let branch = reached[0].2;
            let mut why = vec![];
            for s in machine.solve_axis(*axis, start)? {
                for (k, word) in machine.words().filter(|_| s.branch == branch) {
                    let v = s.rotary_rad[k];
                    if let Some([low, high]) = joints[k].travel_rad
                        && ((low - TRAVEL_RAD - v) / TAU).ceil()
                            > ((high + TRAVEL_RAD - v) / TAU).floor()
                    {
                        why.push(format!(
                            "{word} would be at {:.3}°, outside its travel {:.3}° to {:.3}°",
                            v.to_degrees(),
                            low.to_degrees(),
                            high.to_degrees()
                        ));
                    }
                }
            }
            return Err(format!(
                "pose {i}: the tool axis ({:.4}, {:.4}, {:.4}) cannot be followed from the pose before: {}; the machine reaches it only turned over, which it can do only with the tool along the outer rotary joint: divide the path here",
                axis[0],
                axis[1],
                axis[2],
                why.join(", ")
            ));
        }
        history.push((next.iter().map(|s| s.1).collect(), backs));
        reached = next;
    }
    let mut best = 0;
    for (i, s) in reached.iter().enumerate() {
        if cheaper(s.0, reached[best].0) {
            best = i;
        }
    }
    let mut out = vec![[0.; 2]; n];
    for i in (0..n).rev() {
        let (values, backs) = &history[i];
        out[i] = values[best];
        best = backs[best];
    }
    Ok(out)
}

/// A proven bound on how far two moves are apart at equal parameter: the tip
/// (mm) and the tool axis (rad). Over a stretch each tip is within its
/// `tip_error_mm` of its chord and each axis within its `axis_bow` of the
/// straight line between its ends, and two straight lines are farthest apart
/// at an end. The stretches are shortened until the bound is within the
/// tolerances, or no longer worth shortening: over 4096 of them two joints
/// turning a whole turn each add under 3e-6 rad to it.
pub fn pose_deviation(
    plan: &PoseMove,
    run: &PoseMove,
    tip_tolerance_mm: f64,
    axis_tolerance_rad: f64,
) -> Result<(f64, f64), String> {
    let mut parts = 1u32;
    loop {
        let (mut tip, mut axis) = (0f64, 0f64);
        for i in 0..parts {
            let s = [i, i + 1].map(|i| f64::from(i) / f64::from(parts));
            let (a, b) = (plan.piece(s[0], s[1])?, run.piece(s[0], s[1])?);
            let far = |p: Vec3, q: Vec3| norm(sub(p, q));
            tip = tip.max(
                far(a.start.tip, b.start.tip).max(far(a.end.tip, b.end.tip))
                    + a.tip_error_mm
                    + b.tip_error_mm,
            );
            let chord = far(a.start.axis, b.start.axis).max(far(a.end.axis, b.end.axis))
                + a.axis_bow
                + b.axis_bow;
            axis = axis.max(2. * metallic::asin((chord / 2.).min(1.)));
        }
        if tip <= tip_tolerance_mm && axis <= axis_tolerance_rad || parts == 4096 {
            return Ok((tip, axis));
        }
        parts *= 4;
    }
}

/// How far rounding a block's words to the controller's decimals moves the
/// tool (10.6).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct RoundingBound {
    pub tip_mm: f64,
    /// A point of the tool this far (`reach_mm`) from the tip moves at most
    /// this.
    pub tool_mm: f64,
    pub axis_rad: f64,
    /// How far the tip is from each rotary joint's axis.
    pub radius_mm: [f64; 2],
}
/// The rounding rule (10.6) at one position of the joints: every word is
/// within half a unit of its value. Without tool centre point mode the
/// rotary words' rounding carries the tip round their joints: (3.1) with the
/// rounding as the joint change, each joint's radius taken where the
/// rounding of the ones before may have left the tip.
pub fn rounding_bound(
    machine: &PreparedKinematics,
    at: &Joints,
    gauge_length_mm: f64,
    law: BlockLaw,
    linear_unit_mm: f64,
    rotary_unit_rad: f64,
    reach_mm: f64,
) -> Result<RoundingBound, String> {
    for (v, what) in [
        (linear_unit_mm, "linear unit"),
        (rotary_unit_rad, "rotary unit"),
        (reach_mm, "tool reach"),
    ] {
        if !(v.is_finite() && v >= 0.) {
            return Err(format!("the {what} must be finite and not negative"));
        }
    }
    let declared = machine.declared();
    let half = rotary_unit_rad / 2.;
    let slide = 3f64.sqrt() / 2. * linear_unit_mm;
    let tool = unit(declared.tool_axis);
    let mut p: Vec3 = std::array::from_fn(|i| declared.gauge_mm[i] - gauge_length_mm * tool[i]);
    let (mut moved, mut radius_mm) = (0., [0.; 2]);
    let mut turn = |k: usize, sign: f64, p: &mut Vec3, moved: &mut f64| {
        let (axis, point) = (unit(declared.joints[k].axis), declared.joints[k].point_mm);
        radius_mm[k] = norm(cross(axis, sub(*p, point)));
        *moved += half * (radius_mm[k] + *moved);
        let turned = rotate(axis, sign * at.rotary_rad[k], sub(*p, point));
        *p = std::array::from_fn(|i| point[i] + turned[i]);
    };
    let side = |k: usize| declared.joints[k].side;
    for k in (0..declared.joints.len()).rev() {
        if side(k) == Side::Head {
            turn(k, 1., &mut p, &mut moved);
        }
    }
    moved += slide;
    p = std::array::from_fn(|i| p[i] + at.linear_mm[i]);
    for k in 0..declared.joints.len() {
        if side(k) == Side::Work {
            turn(k, -1., &mut p, &mut moved);
        }
    }
    let axis_rad = half * declared.joints.len() as f64;
    let tip_mm = if law == BlockLaw::Joints {
        moved
    } else {
        slide
    };
    Ok(RoundingBound {
        tip_mm,
        tool_mm: tip_mm + reach_mm * axis_rad,
        axis_rad,
        radius_mm,
    })
}
/// [`rounding_bound`], refused when the tool may move by more than
/// `tolerance_mm`, naming the joint that moves it most and its radius.
#[allow(clippy::too_many_arguments)]
pub fn check_rounding(
    machine: &PreparedKinematics,
    at: &Joints,
    gauge_length_mm: f64,
    law: BlockLaw,
    linear_unit_mm: f64,
    rotary_unit_rad: f64,
    reach_mm: f64,
    tolerance_mm: f64,
) -> Result<RoundingBound, String> {
    let bound = rounding_bound(
        machine,
        at,
        gauge_length_mm,
        law,
        linear_unit_mm,
        rotary_unit_rad,
        reach_mm,
    )?;
    if bound.tool_mm <= tolerance_mm {
        return Ok(bound);
    }
    let joint = machine
        .words()
        .fold(None, |best: Option<(usize, &str)>, (k, word)| match best {
            Some((b, _)) if bound.radius_mm[b] >= bound.radius_mm[k] => best,
            _ => Some((k, word)),
        });
    Err(match joint {
        Some((k, word)) if law == BlockLaw::Joints => format!(
            "rounding the words to {linear_unit_mm} mm and {:.6}° may move the tip {:.6} mm, more than the {tolerance_mm} mm allowed: the tip is {:.3} mm from rotary joint {word}'s axis; write more decimals for {word}, or place the part nearer that axis",
            rotary_unit_rad.to_degrees(),
            bound.tool_mm,
            bound.radius_mm[k]
        ),
        Some((_, word)) => format!(
            "rounding the words to {linear_unit_mm} mm and {:.6}° may move a point of the tool {reach_mm} mm from the tip by {:.6} mm, more than the {tolerance_mm} mm allowed: write more decimals for {word} and the other axes",
            rotary_unit_rad.to_degrees(),
            bound.tool_mm
        ),
        None => format!(
            "rounding the words to {linear_unit_mm} mm may move the tip {:.6} mm, more than the {tolerance_mm} mm allowed: write more decimals",
            bound.tool_mm
        ),
    })
}

/// The direction of the tool as a program on a rotary machine goes by: every
/// move begins with the tool as the move before left it.
#[derive(Clone, Debug)]
pub(crate) struct Pointing {
    machine: PreparedKinematics,
    frame: WorkFrame,
    tolerance_rad: f64,
    /// In setup coordinates.
    axis: Vec3,
    /// The rotary joints, where the moves state them.
    rotary: Option<[f64; 2]>,
}
impl Pointing {
    pub fn new(frame: &WorkFrame, program: &RotaryProgram) -> Result<Self, String> {
        let machine = program.prepare()?;
        let mut out = Self {
            machine,
            frame: frame.clone(),
            tolerance_rad: program.axis_tolerance_rad,
            axis: [0., 0., 1.],
            rotary: Some(program.start_rad),
        };
        out.axis = out.of(&program.start_rad);
        Ok(out)
    }
    fn of(&self, rotary: &[f64; 2]) -> Vec3 {
        within(&self.frame, self.machine.axis(rotary))
    }
    pub fn follow(&mut self, motion: &Motion) -> Result<(), String> {
        let (start, end, rotary) = match motion.axis {
            AxisLaw::Fixed => ([0., 0., 1.], self.axis, self.rotary),
            AxisLaw::Turn {
                start,
                about,
                angle_rad,
            } => (
                start,
                rotate(about, angle_rad, start),
                if angle_rad == 0. { self.rotary } else { None },
            ),
            AxisLaw::TipLine { from_rad, to_rad } | AxisLaw::Joints { from_rad, to_rad } => {
                if let Some(at) = self.rotary
                    && (0..2).any(|k| (at[k] - from_rad[k]).abs() > AT_POLE)
                {
                    return Err(format!(
                        "the rotary joints jump from ({:.6}°, {:.6}°) to ({:.6}°, {:.6}°) before this move",
                        at[0].to_degrees(),
                        at[1].to_degrees(),
                        from_rad[0].to_degrees(),
                        from_rad[1].to_degrees()
                    ));
                }
                (self.of(&from_rad), self.of(&to_rad), Some(to_rad))
            }
        };
        let off = angle_between(self.axis, start);
        if off > self.tolerance_rad {
            let axis = placed(&self.frame, start);
            if self.machine.reach_axis(axis, [0.; 2])?.is_empty() {
                return Err(self.machine.unreachable(axis));
            }
            return Err(format!(
                "the tool is {:.5}° off the axis this move needs, more than the {:.5}° allowed: position the rotary joints first",
                off.to_degrees(),
                self.tolerance_rad.to_degrees()
            ));
        }
        (self.axis, self.rotary) = (end, rotary);
        Ok(())
    }
}

/// The joints of a rotary machine as a program's moves go by: what each move
/// asks of them, and whether it stays inside their travel (2.7).
#[derive(Clone, Debug)]
pub(crate) struct RotaryTrack {
    follow: Follower,
    frame: WorkFrame,
    gauge_lengths: BTreeMap<String, f64>,
    pub rotary: [f64; 2],
    pub axis_tolerance_rad: f64,
}
impl RotaryTrack {
    pub fn new(program: &Program, rotary: &RotaryProgram) -> Result<Self, String> {
        let machine = rotary.prepare()?;
        Ok(Self {
            follow: Follower::new(&machine),
            frame: program.frame.clone(),
            gauge_lengths: program
                .tools
                .iter()
                .map(|t| (t.id.clone(), t.gauge_length_mm))
                .collect(),
            rotary: rotary.start_rad,
            axis_tolerance_rad: rotary.axis_tolerance_rad,
        })
    }
    pub fn machine(&self) -> &PreparedKinematics {
        &self.follow.machine
    }
    pub fn gauge_length(&self, tool: &str) -> Result<f64, String> {
        self.gauge_lengths
            .get(tool)
            .copied()
            .ok_or_else(|| format!("tool {tool} is not a program tool"))
    }
    /// The rotary joints at the two ends of a move.
    fn ends(&self, motion: &Motion) -> Result<[[f64; 2]; 2], String> {
        Ok(match motion.axis {
            AxisLaw::Fixed => [self.rotary; 2],
            AxisLaw::TipLine { from_rad, to_rad } | AxisLaw::Joints { from_rad, to_rad } => {
                [from_rad, to_rad]
            }
            AxisLaw::Turn { .. } => {
                let swing = self.swing(motion)?;
                [self.rotary, self.follow.carry(&swing, self.rotary)?]
            }
        })
    }
    fn swing(&self, motion: &Motion) -> Result<Swing, String> {
        swing_of(motion, &self.frame).ok_or_else(|| "internal error: no swing".into())
    }
    pub fn advance(&mut self, motion: &Motion) -> Result<(), String> {
        self.rotary = self.ends(motion)?[1];
        Ok(())
    }
    /// Turns the outer joint in place where a planned move leaves the pole in
    /// a direction it is not turned to, as `lower` does there with a block of
    /// its own (2.5): how far each joint turns for it.
    pub fn turn_in_place(&mut self, motion: &Motion) -> Result<[f64; 2], String> {
        let mut turned = [0.; 2];
        if let (AxisLaw::Turn { .. }, Wrist::Two { outer, .. }) = (&motion.axis, &self.follow.wrist)
        {
            let outer = *outer;
            let swing = self.swing(motion)?;
            if let Some(first) = self.follow.stretches(&swing).first()
                && first.pole[0]
                && !first.held
            {
                let (_, leaves) = self
                    .follow
                    .leave_nearest(&swing, first.s, self.rotary, outer)?;
                turned[outer] = (leaves - self.rotary[outer]).abs();
                self.rotary[outer] = leaves;
            }
        }
        Ok(turned)
    }
    /// How each rotary joint turns over a move, with its sign.
    pub fn turned(&self, motion: &Motion) -> Result<[f64; 2], String> {
        let [a, b] = self.ends(motion)?;
        Ok(std::array::from_fn(|k| b[k] - a[k]))
    }
    pub fn demand(&self, motion: &Motion, tolerance_mm: f64) -> Result<JointDemand, String> {
        let (path, swing);
        let runs = match motion.axis {
            AxisLaw::Fixed => {
                path = motion.curve.prepare(tolerance_mm)?;
                Runs::Held(&path)
            }
            // The joints stand while the tip runs an arc.
            AxisLaw::Joints { .. } if !matches!(motion.curve, Curve::Line { .. }) => {
                path = motion.curve.prepare(tolerance_mm)?;
                Runs::Held(&path)
            }
            AxisLaw::TipLine { .. } => Runs::TipLine,
            AxisLaw::Joints { .. } => Runs::Joints,
            AxisLaw::Turn { .. } => {
                swing = self.swing(motion)?;
                Runs::Swing(&swing, [0., 1.])
            }
        };
        demand_of(
            &self.follow,
            &self.frame,
            self.gauge_length(&motion.tool)?,
            &[motion.curve.start(), motion.curve.end()],
            &self.ends(motion)?,
            &runs,
        )
    }
    /// `bend_mm` of a move: over the square of its time, the acceleration
    /// the linear joints need to follow it at its steady feed. None where
    /// the move is a straight one of the joints.
    pub fn bend(&self, motion: &Motion, tolerance_mm: f64) -> Result<f64, String> {
        if motion.axis.is_fixed() || !matches!(motion.curve, Curve::Line { .. }) {
            return held_bend_mm(&motion.curve.prepare(tolerance_mm)?);
        }
        let ends = self.ends(motion)?;
        let part = [motion.curve.start(), motion.curve.end()].map(|p| self.frame.to_design(p));
        let length = self.gauge_length(&motion.tool)?;
        match motion.axis {
            AxisLaw::Turn { .. } => {
                let swing = self.swing(motion)?;
                self.follow
                    .swing_bend(&swing, [0., 1.], ends[0], &part, length)
            }
            AxisLaw::TipLine { .. } => {
                let turned = (0..2).map(|k| (ends[1][k] - ends[0][k]).abs()).sum();
                bend_mm(&self.follow.machine, length, turned, |u| {
                    Ok((on_line(&part, u), mix(&ends, u)))
                })
            }
            AxisLaw::Fixed | AxisLaw::Joints { .. } => Ok(0.),
        }
    }
    /// The tool's whole motion in the part.
    pub fn pose(&self, motion: &Motion, tolerance_mm: f64) -> Result<PoseMove, String> {
        PoseMove::of(
            motion,
            &self.frame,
            tolerance_mm,
            Some((&self.follow.machine, self.gauge_length(&motion.tool)?)),
        )
    }
    /// The tool axis where the joints now stand, in the part.
    pub fn axis(&self) -> Vec3 {
        self.follow.machine.axis(&self.rotary)
    }
    /// A setup's coordinates as the linear joints' positions, the rotary
    /// joints where they now stand.
    pub fn place(&self, tool: &str) -> Result<WorkFrame, String> {
        Ok(joint_frame(
            &self.follow.machine,
            &self.frame,
            &self.rotary,
            self.gauge_length(tool)?,
        ))
    }
    /// A setup's coordinates on the machine with the rotary joints as they
    /// stand, where only the table turns (`indexed_frame`).
    pub fn tip_frame(&self) -> Result<WorkFrame, String> {
        indexed_frame(&self.follow.machine, &self.frame, self.rotary)
    }
    /// The linear joints' own travel from that of a point on the spindle's
    /// line `below_mm` under its gauge point, the head's rotary joints at
    /// zero: (2.4) puts the gauge point at the joints plus `gauge_mm`.
    pub fn joint_travel(&self, travel: [Vec3; 2], below_mm: f64) -> [Vec3; 2] {
        let declared = self.follow.machine.declared();
        let tool = unit(declared.tool_axis);
        travel.map(|p| std::array::from_fn(|i| p[i] - declared.gauge_mm[i] + below_mm * tool[i]))
    }
    /// Numeric safety for a machine position worked out through the joints: a
    /// product and a sum for each of three coordinates in each of at most
    /// four rigid maps, each rounded to half a unit in the last place of the
    /// largest coordinate in play.
    fn guard_mm(&self, tips: &[Vec3], gauge_length_mm: f64) -> f64 {
        let declared = self.follow.machine.declared();
        let scale = tips
            .iter()
            .chain([
                &self.frame.origin_mm,
                &declared.part_to_machine.origin_mm,
                &declared.gauge_mm,
            ])
            .chain(declared.joints.iter().map(|j| &j.point_mm))
            .map(|p| p.iter().map(|v| v.abs()).sum::<f64>())
            .sum::<f64>();
        64. * f64::EPSILON * (scale + gauge_length_mm.abs())
    }
    /// The first place where a tip position of `tool`, with the rotary joints
    /// as they stand, puts a linear joint outside `travel` (its own values).
    pub fn point_outside(
        &self,
        travel: [Vec3; 2],
        point: Vec3,
        tool: &str,
    ) -> Result<Option<Outside>, String> {
        let length = self.gauge_length(tool)?;
        let at = self
            .follow
            .machine
            .linear(self.frame.to_design(point), &self.rotary, length);
        let guard = self.guard_mm(&[point], length);
        Ok(crate::travel::joints_outside(
            &Travel::joints(travel[0], travel[1], guard),
            0.,
            at,
        ))
    }
    /// The same for a whole move: exactly where every linear joint runs a
    /// line or a rigid image of the tip's curve, and proven from the speed
    /// bound (4.1) where the tip runs a line and the rotary joints turn.
    pub fn outside(
        &self,
        travel: [Vec3; 2],
        motion: &Motion,
        tolerance_mm: f64,
        wear_mm: f64,
    ) -> Result<Option<Outside>, String> {
        let length = self.gauge_length(&motion.tool)?;
        let tips = [motion.curve.start(), motion.curve.end()];
        let travel = Travel::joints(travel[0], travel[1], self.guard_mm(&tips, length));
        let machine = &self.follow.machine;
        let part = tips.map(|p| self.frame.to_design(p));
        let ends = self.ends(motion)?;
        // An arc has its joints standing, whatever law states them.
        if motion.axis.is_fixed() || !matches!(motion.curve, Curve::Line { .. }) {
            let place = self.place(&motion.tool)?;
            return crate::travel::curve_calibrated(
                &place,
                &travel,
                &Calibration::lateral(&place, wear_mm),
                &motion.curve.prepare(tolerance_mm)?,
                ArcGap::Executed,
            );
        }
        let swing = match motion.axis {
            AxisLaw::Joints { .. } => {
                return Ok([0, 1].into_iter().find_map(|i| {
                    let at = machine.linear(part[i], &ends[i], length);
                    crate::travel::joints_outside(&travel, i as f64, at)
                }));
            }
            AxisLaw::Fixed | AxisLaw::TipLine { .. } => None,
            AxisLaw::Turn { .. } => Some(self.swing(motion)?),
        };
        let rotary = |s: f64| match &swing {
            None => Ok(mix(&ends, s)),
            Some(swing) => self.follow.carry(
                &Swing {
                    angle: swing.angle * s,
                    ..*swing
                },
                ends[0],
            ),
        };
        crate::travel::turning_outside(
            &travel,
            |s| Ok(machine.linear(on_line(&part, s), &rotary(s)?, length)),
            |s| {
                let (tips, turned) = (s.map(|s| on_line(&part, s)), [rotary(s[0])?, rotary(s[1])?]);
                let rates = match &swing {
                    None => std::array::from_fn(|k| (turned[1][k] - turned[0][k]).abs()),
                    Some(swing) => self.follow.wrist.rates(swing, s),
                };
                Ok(swing_speed(machine, &tips, &turned, rates, length))
            },
        )
    }
}
