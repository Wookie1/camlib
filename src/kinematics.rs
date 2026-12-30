//! Rotary machine kinematics and the rigid motion of a tool whose axis turns
//! (#2; the mathematics, with every derivation, is `docs/multi-axis.md`,
//! sections 2 and 3, whose equation numbers are cited here).
//!
//! A machine is three orthogonal linear axes and up to two rotary joints,
//! each on the work side (between the base and the workpiece) or on the head
//! side (between the base and the tool). A joint is declared by the direction
//! its positive turn is about and a point on its axis, in machine
//! coordinates with every joint at zero. Nothing is taken from its letter:
//! controllers differ in which way A, B and C turn (2.1).
//!
//! Two coordinate systems: the machine's, and the part's, which
//! `part_to_machine` places on the machine with every rotary joint at zero.
//! A tool axis is the unit vector from the tip toward the spindle.
use crate::motion::{AxisLaw, Curve, Motion, PreparedCurve, Vec3, WorkFrame};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// Numeric safety: a tool axis nearer than this (radians) to a joint's own
/// axis does not decide that joint's angle, which then keeps the value it
/// has. The axis reached is off by at most this.
const FREE_RAD: f64 = 1e-9;
/// Numeric safety: the largest error of a tool axis rebuilt from the joints
/// found for it. A larger one is an internal error, never passed on.
const RESIDUAL: f64 = 2e-9;
/// Numeric safety added to every bound: far above the rounding of a chain of
/// two rotations at coordinates within ±1e6 mm, far below any tolerance.
const GUARD_MM: f64 = 1e-9;
const GUARD_RAD: f64 = 1e-12;
/// Numeric safety: what the rounding of a turn's sine and cosine leaves
/// across an axis that comes to +Z, a few units of the last digit.
const UPRIGHT: f64 = 4. * f64::EPSILON;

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
/// `a + k b`.
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    along(a, b, -1.)
}
fn norm(a: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0], a[1]), a[2])
}
fn unit(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n.is_finite() && n > 0.).then(|| a.map(|v| v / n))
}
/// `v` turned by `angle` about the unit vector `about`, right-handed.
pub fn rotate(about: Vec3, angle: f64, v: Vec3) -> Vec3 {
    let (sin, cos) = metallic::sincos(angle);
    let (c, k) = (cross(about, v), dot(about, v) * (1. - cos));
    std::array::from_fn(|i| v[i] * cos + c[i] * sin + about[i] * k)
}
/// The angle between two unit vectors, accurate at 0 and at a half turn.
pub fn angle_between(a: Vec3, b: Vec3) -> f64 {
    metallic::atan2(norm(cross(a, b)), dot(a, b))
}
/// The turn about `about` that takes `from` to `to` (both at one height
/// along it), in (-pi, pi]. From their parts across `about`, which keep their
/// digits however near `about` the two are; `from · to` less its part along
/// `about` would lose them.
fn turn_about(about: Vec3, from: Vec3, to: Vec3) -> f64 {
    let (p, q) = (cross(about, from), cross(about, to));
    metallic::atan2(dot(about, cross(p, q)), dot(p, q))
}

/// Which side of the machine a rotary joint is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    /// Between the machine's base and the workpiece (a rotary table).
    Work,
    /// Between the machine's base and the tool (a swivelling head).
    Head,
}

/// A rotary joint, as the machine's owner declares it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryJoint {
    /// The word that commands it (A, B or C). It names the joint and says
    /// nothing about its direction.
    pub word: String,
    pub side: Side,
    /// The direction a positive joint value turns its body about, by the
    /// right-hand rule, in machine coordinates at rotary zero.
    pub axis: Vec3,
    /// A point on the joint's axis, in machine coordinates at rotary zero.
    pub point_mm: Vec3,
    /// Travel limits; none only for a joint that wraps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub travel_rad: Option<[f64; 2]>,
    /// The joint turns without end.
    #[serde(default)]
    pub wraps: bool,
    pub max_rate_rad_s: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_acceleration_rad_s2: Option<f64>,
}

/// The solution preferred where a tool axis has two: the sign of one joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Preference {
    pub word: String,
    pub positive: bool,
}

/// A machine's rotary kinematics, as declared.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Kinematics {
    /// The work side joints from the base to the workpiece, then the head
    /// side joints from the base to the tool; at most two in all.
    pub joints: Vec<RotaryJoint>,
    /// The tool axis (tip toward spindle) in machine coordinates with every
    /// rotary joint at zero.
    pub tool_axis: Vec3,
    /// The spindle's gauge point in machine coordinates with every joint,
    /// linear ones included, at zero.
    #[serde(default)]
    pub gauge_mm: Vec3,
    /// The part's coordinates placed in machine coordinates at rotary zero.
    pub part_to_machine: WorkFrame,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prefer: Option<Preference>,
}

/// Every joint's value: machine X, Y, Z (mm) and the declared rotary joints
/// in their declared order (rad; zero where there is none).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Joints {
    pub linear_mm: Vec3,
    pub rotary_rad: [f64; 2],
}

/// A tool's place: its tip and its axis (unit, tip toward spindle).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Pose {
    pub tip: Vec3,
    pub axis: Vec3,
}

/// Rotary joint values that give a tool axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct RotarySolution {
    pub rotary_rad: [f64; 2],
    /// Which of the two solutions (2.6): 1 or -1; 0 where they meet, or with
    /// fewer than two rotary joints.
    pub branch: i8,
    /// The joints that may take any value: the tool axis lies along them
    /// (2.3, the singular direction). They hold the value asked for.
    pub free: [bool; 2],
}

/// Bounds of one block with every joint linear in its parameter
/// `s` in [0, 1], section 3.2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlockBounds {
    /// The tip is within this of the straight line between the block's end
    /// tips, at equal `s` (3.4).
    pub tip_mm: f64,
    /// The tip's speed (per unit `s`) is within this of the chord's (3.5).
    pub tip_speed_mm: f64,
    /// The tool axis is within this angle of the great circle between its
    /// end values, at equal `s` (3.6).
    pub axis_rad: f64,
}

#[derive(Clone, Copy, Debug)]
struct Joint {
    side: Side,
    axis: Vec3,
    point: Vec3,
    travel: Option<[f64; 2]>,
    rate: f64,
}
impl Joint {
    fn turn(&self, angle: f64, p: Vec3) -> Vec3 {
        let turned = rotate(self.axis, angle, sub(p, self.point));
        std::array::from_fn(|i| self.point[i] + turned[i])
    }
    fn distance(&self, p: Vec3) -> f64 {
        norm(cross(self.axis, sub(p, self.point)))
    }
    /// Positive when the joint turns the tool as seen from the work.
    fn sign(&self) -> f64 {
        match self.side {
            Side::Work => -1.,
            Side::Head => 1.,
        }
    }
}

/// A validated [`Kinematics`].
#[derive(Clone, Debug)]
pub struct PreparedKinematics {
    declared: Kinematics,
    joints: Vec<Joint>,
    /// How many of `joints` are on the work side (they come first).
    work: usize,
    tool_axis: Vec3,
}

impl Kinematics {
    pub fn prepare(&self) -> Result<PreparedKinematics, String> {
        let bounded = |p: Vec3| p.iter().all(|v| v.is_finite() && v.abs() <= 1e6);
        self.part_to_machine
            .validate()
            .map_err(|e| format!("kinematics part_to_machine: {e}"))?;
        if !bounded(self.gauge_mm) {
            return Err("kinematics gauge_mm must be finite, within ±1e6 mm".into());
        }
        if self.joints.len() > 2 {
            return Err(format!(
                "kinematics declares {} rotary joints; a tool axis needs two at most",
                self.joints.len()
            ));
        }
        let unit_of = |v: Vec3, what: &str| -> Result<Vec3, String> {
            match unit(v) {
                Some(u) if bounded(v) && (norm(v) - 1.).abs() <= 1e-6 => Ok(u),
                _ => Err(format!("{what} must be a unit vector")),
            }
        };
        let tool_axis = unit_of(self.tool_axis, "kinematics tool_axis")?;
        let mut joints = Vec::with_capacity(self.joints.len());
        for (k, j) in self.joints.iter().enumerate() {
            let name = &j.word;
            if !matches!(name.as_str(), "A" | "B" | "C") {
                return Err(format!(
                    "rotary joint word {name:?} must be A, B or C (the word the controller reads)"
                ));
            }
            if self.joints[..k].iter().any(|o| o.word == *name) {
                return Err(format!("two rotary joints have the word {name}"));
            }
            if j.side == Side::Work && self.joints[..k].iter().any(|o| o.side == Side::Head) {
                return Err(
                    "kinematics joints are listed with the work side first (base to workpiece), then the head side (base to tool)"
                        .into(),
                );
            }
            if !bounded(j.point_mm) {
                return Err(format!(
                    "rotary joint {name} point_mm must be finite, within ±1e6 mm"
                ));
            }
            let travel = match (j.travel_rad, j.wraps) {
                (None, true) => None,
                (Some([low, high]), false)
                    if low.is_finite()
                        && high.is_finite()
                        && low < high
                        && low.abs().max(high.abs()) <= 1e6 =>
                {
                    Some([low, high])
                }
                (Some(_), true) => {
                    return Err(format!(
                        "rotary joint {name} either wraps (no end) or has travel limits, not both"
                    ));
                }
                (None, false) => {
                    return Err(format!(
                        "rotary joint {name} needs travel limits (travel_rad), or wraps=True when it turns without end"
                    ));
                }
                _ => {
                    return Err(format!(
                        "rotary joint {name} travel_rad must be two finite angles, low before high"
                    ));
                }
            };
            for (value, what) in [
                (Some(j.max_rate_rad_s), "max_rate_rad_s"),
                (j.max_acceleration_rad_s2, "max_acceleration_rad_s2"),
            ] {
                if value.is_some_and(|v| !(v.is_finite() && v > 0.)) {
                    return Err(format!(
                        "rotary joint {name} {what} must be positive and finite"
                    ));
                }
            }
            joints.push(Joint {
                side: j.side,
                axis: unit_of(j.axis, &format!("rotary joint {name} axis"))?,
                point: j.point_mm,
                travel,
                rate: j.max_rate_rad_s,
            });
        }
        if let [a, b] = joints[..]
            && norm(cross(a.axis, b.axis)) < 1e-6
        {
            return Err(
                "the two rotary joints' axes are parallel: they turn the tool the same way, so together they cannot tilt it; declare one of them"
                    .into(),
            );
        }
        if let Some(p) = &self.prefer
            && !self.joints.iter().any(|j| j.word == p.word)
        {
            return Err(format!(
                "kinematics prefers a sign for {}, which is not one of its rotary joints",
                p.word
            ));
        }
        Ok(PreparedKinematics {
            work: joints.iter().filter(|j| j.side == Side::Work).count(),
            declared: self.clone(),
            joints,
            tool_axis,
        })
    }
}

impl PreparedKinematics {
    pub fn declared(&self) -> &Kinematics {
        &self.declared
    }
    /// The number of rotary joints.
    pub fn rotary(&self) -> usize {
        self.joints.len()
    }
    /// The index and declared word of each rotary joint.
    pub fn words(&self) -> impl Iterator<Item = (usize, &str)> {
        self.declared
            .joints
            .iter()
            .enumerate()
            .map(|(k, j)| (k, j.word.as_str()))
    }
    /// The same machine with the part placed elsewhere on it.
    pub fn with_part(&self, part_to_machine: WorkFrame) -> Result<Self, String> {
        part_to_machine
            .validate()
            .map_err(|e| format!("kinematics part_to_machine: {e}"))?;
        let mut moved = self.clone();
        moved.declared.part_to_machine = part_to_machine;
        Ok(moved)
    }
    fn part_axes(&self) -> [Vec3; 3] {
        let f = &self.declared.part_to_machine;
        [f.x, f.y, f.z]
    }
    /// A direction of the machine in part coordinates.
    fn direction_to_part(&self, v: Vec3) -> Vec3 {
        self.part_axes().map(|a| dot(a, v))
    }
    fn direction_to_machine(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.part_axes();
        std::array::from_fn(|i| v[0] * x[i] + v[1] * y[i] + v[2] * z[i])
    }
    /// The tip in machine coordinates with every joint at zero.
    fn tip_at_zero(&self, gauge_length_mm: f64) -> Vec3 {
        along(self.declared.gauge_mm, self.tool_axis, -gauge_length_mm)
    }
    /// A point carried by the head side joints (base side outermost).
    fn head(&self, rotary: &[f64; 2], mut p: Vec3) -> Vec3 {
        for k in (self.work..self.joints.len()).rev() {
            p = self.joints[k].turn(rotary[k], p);
        }
        p
    }
    /// A point carried by the work side joints (base side outermost).
    fn table(&self, rotary: &[f64; 2], mut p: Vec3) -> Vec3 {
        for k in (0..self.work).rev() {
            p = self.joints[k].turn(rotary[k], p);
        }
        p
    }
    fn undo_table(&self, rotary: &[f64; 2], mut p: Vec3) -> Vec3 {
        for k in 0..self.work {
            p = self.joints[k].turn(-rotary[k], p);
        }
        p
    }
    /// The line the work side joint `k` turns about, in part coordinates: a
    /// point of it and its direction. The joints between it and the part
    /// carry it; `rotary` are their values.
    fn work_line(&self, k: usize, rotary: &[f64; 2]) -> (Vec3, Vec3) {
        let joint = &self.joints[k];
        let (mut at, mut axis) = (joint.point, joint.axis);
        for j in k + 1..self.work {
            at = self.joints[j].turn(-rotary[j], at);
            axis = rotate(self.joints[j].axis, -rotary[j], axis);
        }
        (
            self.direction_to_part(sub(at, self.declared.part_to_machine.origin_mm)),
            self.direction_to_part(axis),
        )
    }
    /// The tool axis in part coordinates at these rotary values (2.3).
    pub fn axis(&self, rotary: &[f64; 2]) -> Vec3 {
        let mut v = self.tool_axis;
        for k in (self.work..self.joints.len()).rev() {
            v = rotate(self.joints[k].axis, rotary[k], v);
        }
        for k in 0..self.work {
            v = rotate(self.joints[k].axis, -rotary[k], v);
        }
        self.direction_to_part(v)
    }
    /// Joints to pose (2.3), in part coordinates, for a tool this long from
    /// the gauge point to its tip.
    pub fn forward(&self, joints: &Joints, gauge_length_mm: f64) -> Pose {
        let tip = self.head(&joints.rotary_rad, self.tip_at_zero(gauge_length_mm));
        let at = self.undo_table(&joints.rotary_rad, along(tip, joints.linear_mm, 1.));
        Pose {
            tip: self.direction_to_part(sub(at, self.declared.part_to_machine.origin_mm)),
            axis: self.axis(&joints.rotary_rad),
        }
    }
    /// The linear joints that put the tip at `tip` (part coordinates) with
    /// the rotary joints as given (2.4).
    pub fn linear(&self, tip: Vec3, rotary: &[f64; 2], gauge_length_mm: f64) -> Vec3 {
        sub(
            self.table(rotary, self.declared.part_to_machine.to_design(tip)),
            self.head(rotary, self.tip_at_zero(gauge_length_mm)),
        )
    }
    /// The two rotations of (2.5), work end first: (joint index, joint).
    fn chain(&self) -> Vec<(usize, &Joint)> {
        (0..self.work)
            .rev()
            .chain(self.work..self.joints.len())
            .map(|k| (k, &self.joints[k]))
            .collect()
    }

    /// Every pair of rotary values, each in (-pi, pi], that points the tool
    /// along `axis` (part coordinates), before travel: none, one or two
    /// (2.3). A joint the axis does not decide holds `keep`.
    pub fn solve_axis(&self, axis: Vec3, keep: [f64; 2]) -> Result<Vec<RotarySolution>, String> {
        let axis = match unit(axis) {
            Some(u) if (norm(axis) - 1.).abs() <= 1e-6 => u,
            _ => return Err("a tool axis must be a unit vector".into()),
        };
        let (t, k0) = (self.direction_to_machine(axis), self.tool_axis);
        let chain = self.chain();
        let near = |a: Vec3, b: Vec3| norm(cross(a, b)) <= FREE_RAD;
        let mut found: Vec<RotarySolution> = vec![];
        match chain[..] {
            [] => {
                if angle_between(k0, t) <= FREE_RAD {
                    found.push(RotarySolution {
                        rotary_rad: [0.; 2],
                        branch: 0,
                        free: [false; 2],
                    });
                }
            }
            [(i, j)] => {
                let mut s = RotarySolution {
                    rotary_rad: [0.; 2],
                    branch: 0,
                    free: [false; 2],
                };
                if near(k0, j.axis) {
                    // The joint spins the tool about itself.
                    if angle_between(k0, t) <= FREE_RAD {
                        s.rotary_rad[i] = keep[i];
                        s.free[i] = true;
                        found.push(s);
                    }
                } else if (dot(j.axis, t) - dot(j.axis, k0)).abs() <= RESIDUAL {
                    s.rotary_rad[i] = j.sign() * turn_about(j.axis, k0, t);
                    found.push(s);
                }
            }
            [(i1, j1), (i2, j2)] => {
                let (e1, e2) = (j1.axis, j2.axis);
                let (mu, alpha, beta) = (dot(e1, e2), dot(e1, t), dot(e2, k0));
                let s2 = dot(cross(e1, e2), cross(e1, e2));
                let (x, y) = ((alpha - mu * beta) / s2, (beta - mu * alpha) / s2);
                // (2.6), with 1 - mu^2 - alpha^2 - beta^2 + 2 mu alpha beta
                // written as (cos(g - d) - cos r)(cos r - cos(g + d)), and
                // each difference of cosines as a product of sines: exact
                // where the two solutions meet, where (2.6) as it stands
                // subtracts nearly equal numbers and loses them.
                let (g, d, r) = (
                    angle_between(e1, e2),
                    angle_between(e2, k0),
                    angle_between(e1, t),
                );
                let half = |a: f64| metallic::sin(a / 2.);
                let z2 = 4. * half(r + g - d) * half(r - g + d) * half(g + d + r) * half(g + d - r)
                    / (s2 * s2);
                // Outside the reachable set by more than rounding: none
                // (the pose's own residual below decides at the edge).
                if z2 >= -1e-9 {
                    let z = z2.max(0.).sqrt();
                    let n = cross(e1, e2);
                    let meet = z <= FREE_RAD;
                    for branch in if meet { &[0i8][..] } else { &[1, -1][..] } {
                        let c: Vec3 = std::array::from_fn(|i| {
                            x * e1[i] + y * e2[i] + f64::from(*branch) * z * n[i]
                        });
                        let Some(c) = unit(c) else { continue };
                        let mut s = RotarySolution {
                            rotary_rad: [0.; 2],
                            branch: *branch,
                            free: [false; 2],
                        };
                        s.free[i2] = near(k0, e2);
                        s.free[i1] = near(t, e1);
                        let mut phi = [
                            if s.free[i1] {
                                j1.sign() * keep[i1]
                            } else {
                                turn_about(e1, c, t)
                            },
                            if s.free[i2] {
                                j2.sign() * keep[i2]
                            } else {
                                turn_about(e2, k0, c)
                            },
                        ];
                        finish(&mut phi, [s.free[i1], s.free[i2]], e1, e2, k0, t);
                        s.rotary_rad[i1] = j1.sign() * phi[0];
                        s.rotary_rad[i2] = j2.sign() * phi[1];
                        found.push(s);
                    }
                }
            }
            _ => unreachable!("prepare admits two rotary joints at most"),
        }
        // Only what the forward map confirms is a solution.
        found.retain(|s| angle_between(self.axis(&s.rotary_rad), axis) <= RESIDUAL);
        Ok(found)
    }

    /// The solutions of [`Self::solve_axis`] a machine can take: every whole
    /// turn that stays inside each joint's travel, or for a joint that wraps
    /// the turns nearest `from`. Ordered by the declared preference, then the
    /// least index time from `from`, then the joint values.
    pub fn reach_axis(&self, axis: Vec3, from: [f64; 2]) -> Result<Vec<RotarySolution>, String> {
        let mut out = vec![];
        for s in self.solve_axis(axis, from)? {
            let turns = |k: usize| -> Vec<f64> {
                let Some(j) = self.joints.get(k) else {
                    return vec![0.];
                };
                let v = s.rotary_rad[k];
                match j.travel {
                    None => {
                        let near = v + TAU * ((from[k] - v) / TAU).round();
                        if s.free[k] {
                            vec![near]
                        } else {
                            // The nearest turn, and the one on its other side.
                            vec![near, near + if near > from[k] { -TAU } else { TAU }]
                        }
                    }
                    // A joint left free holds its value, brought inside.
                    Some([low, high]) if s.free[k] => vec![from[k].clamp(low, high)],
                    Some([low, high]) => {
                        let first = ((low - GUARD_RAD - v) / TAU).ceil();
                        (0..)
                            .map(|n| v + TAU * (first + f64::from(n)))
                            .take_while(|v| *v <= high + GUARD_RAD)
                            .map(|v| v.clamp(low, high))
                            .collect()
                    }
                }
            };
            for a in turns(0) {
                for b in turns(1) {
                    out.push(RotarySolution {
                        rotary_rad: [a, b],
                        ..s
                    });
                }
            }
        }
        let preferred = |s: &RotarySolution| {
            self.declared.prefer.as_ref().is_some_and(|p| {
                self.words().any(|(k, w)| {
                    w == p.word
                        && if p.positive {
                            s.rotary_rad[k] >= -FREE_RAD
                        } else {
                            s.rotary_rad[k] <= FREE_RAD
                        }
                })
            })
        };
        out.sort_by(|a, b| {
            preferred(b)
                .cmp(&preferred(a))
                .then(
                    self.index_time_s(&from, &a.rotary_rad)
                        .total_cmp(&self.index_time_s(&from, &b.rotary_rad)),
                )
                .then(a.rotary_rad[0].total_cmp(&b.rotary_rad[0]))
                .then(a.rotary_rad[1].total_cmp(&b.rotary_rad[1]))
        });
        Ok(out)
    }

    /// The least time the rotary joints need between two sets of values, at
    /// their declared rates.
    pub fn index_time_s(&self, from: &[f64; 2], to: &[f64; 2]) -> f64 {
        self.joints
            .iter()
            .enumerate()
            .map(|(k, j)| (to[k] - from[k]).abs() / j.rate)
            .fold(0., f64::max)
    }

    /// Why no solution of a tool axis can be taken, in an operator's words.
    pub fn unreachable(&self, axis: Vec3) -> String {
        let at = format!("({:.4}, {:.4}, {:.4})", axis[0], axis[1], axis[2]);
        match self.solve_axis(axis, [0.; 2]) {
            Ok(all) if !all.is_empty() => {
                let mut why: Vec<String> = vec![];
                for s in &all {
                    for (k, word) in self.words() {
                        let v = s.rotary_rad[k];
                        if let Some([low, high]) = self.joints[k].travel
                            && !s.free[k]
                            && (((low - v) / TAU).ceil() - ((high - v) / TAU).floor()) > 0.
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
                why.dedup();
                format!(
                    "the machine cannot point the tool along {at}: {}",
                    why.join("; or ")
                )
            }
            Ok(_) if self.joints.is_empty() => {
                format!("the machine has no rotary joint and cannot point the tool along {at}")
            }
            Ok(_) => format!(
                "no angles of {} point the tool along {at} on this machine",
                self.words()
                    .map(|(_, w)| w.to_string())
                    .collect::<Vec<_>>()
                    .join(" and ")
            ),
            Err(e) => e,
        }
    }

    /// Whether the shortest turn from one tool axis to another (part
    /// coordinates) passes through the singular direction, where the two
    /// solutions meet and a path may go from one to the other (2.5).
    pub fn passes_singular(&self, from: Vec3, to: Vec3) -> bool {
        let chain = self.chain();
        let [(_, outer), _] = chain[..] else {
            return false;
        };
        let pole = self.direction_to_part(outer.axis);
        [pole, pole.map(|v| -v)].iter().any(|p| {
            let (a, b) = (angle_between(from, *p), angle_between(*p, to));
            (a + b - angle_between(from, to)).abs() <= 1e-9
        })
    }

    /// Runs the second-order bounds (3.1)-(3.3) of a point through the chain:
    /// the joints turned from the tool outward, the linear joints, and the
    /// table undone from the base outward. Returns the speed and
    /// acceleration bounds per unit of block parameter.
    fn travel_of(&self, from: &Joints, to: &Joints, tip: Vec3) -> (f64, f64) {
        let (mut v, mut a, mut ends) = (0., 0., [tip, tip]);
        // `across`: the most of the speed that is across the joint's axis. What is
        // along it neither turns with the joint nor changes the distance from it.
        let turn =
            |k: usize, sign: f64, across: f64, v: &mut f64, a: &mut f64, ends: &mut [Vec3; 2]| {
                let j = &self.joints[k];
                let d = (to.rotary_rad[k] - from.rotary_rad[k]).abs();
                let reach = (j.distance(ends[0]) + j.distance(ends[1]) + across) / 2.;
                *a += d * d * reach + 2. * d * across;
                *v += d * reach;
                *ends = [
                    j.turn(sign * from.rotary_rad[k], ends[0]),
                    j.turn(sign * to.rotary_rad[k], ends[1]),
                ];
            };
        for k in (self.work..self.joints.len()).rev() {
            let across = v;
            turn(k, 1., across, &mut v, &mut a, &mut ends);
        }
        let (head, slide) = (v, sub(to.linear_mm, from.linear_mm));
        v += norm(slide);
        ends = [
            along(ends[0], from.linear_mm, 1.),
            along(ends[1], to.linear_mm, 1.),
        ];
        for (k, joint) in self.joints[..self.work].iter().enumerate() {
            // The first table joint meets the linear joints' way as it is; what
            // reaches the next one has turned with this.
            let across = if k == 0 {
                head + norm(cross(joint.axis, slide))
            } else {
                v
            };
            turn(k, -1., across, &mut v, &mut a, &mut ends);
        }
        (v, a)
    }

    /// The bounds of a block whose joints all move linearly (3.4)-(3.6).
    pub fn block_bounds(&self, from: &Joints, to: &Joints, gauge_length_mm: f64) -> BlockBounds {
        let (_, a) = self.travel_of(from, to, self.tip_at_zero(gauge_length_mm));
        BlockBounds {
            tip_mm: a / 8. + GUARD_MM,
            tip_speed_mm: a / 2. + GUARD_MM,
            axis_rad: self.axis_bound(&from.rotary_rad, &to.rotary_rad),
        }
    }

    /// How far the tool axis strays from the great circle between its ends
    /// while the rotary joints move linearly (3.6).
    pub fn axis_bound(&self, from: &[f64; 2], to: &[f64; 2]) -> f64 {
        let sum = (to[0] - from[0]).abs() + (to[1] - from[1]).abs();
        let arc = angle_between(self.axis(from), self.axis(to));
        2. * metallic::asin(((sum * sum + arc * arc) / 16.).min(1.)) + GUARD_RAD
    }

    /// The most any linear joint moves, per unit of block parameter, while
    /// the tip runs a straight line and the rotary joints move linearly
    /// (4.1).
    pub fn linear_speed_bound(
        &self,
        from: &Pose,
        to: &Pose,
        rotary: [&[f64; 2]; 2],
        gauge_length_mm: f64,
    ) -> f64 {
        let chord = norm(sub(to.tip, from.tip));
        let (mut head, mut table) = (0., chord);
        let mut ends = [self.tip_at_zero(gauge_length_mm); 2];
        for k in (self.work..self.joints.len()).rev() {
            let (j, d) = (&self.joints[k], (rotary[1][k] - rotary[0][k]).abs());
            head += d * (j.distance(ends[0]) + j.distance(ends[1]) + head) / 2.;
            ends = [j.turn(rotary[0][k], ends[0]), j.turn(rotary[1][k], ends[1])];
        }
        let place = &self.declared.part_to_machine;
        let mut ends = [place.to_design(from.tip), place.to_design(to.tip)];
        for k in (0..self.work).rev() {
            let (j, d) = (&self.joints[k], (rotary[1][k] - rotary[0][k]).abs());
            table += d * (j.distance(ends[0]) + j.distance(ends[1]) + table) / 2.;
            ends = [j.turn(rotary[0][k], ends[0]), j.turn(rotary[1][k], ends[1])];
        }
        head + table + GUARD_MM
    }
}

/// Newton's method on (2.5), for the last digits of the closed form. A step
/// is kept only when it brings the axis nearer.
fn finish(phi: &mut [f64; 2], free: [bool; 2], e1: Vec3, e2: Vec3, k0: Vec3, t: Vec3) {
    let place = |p: &[f64; 2]| rotate(e1, p[0], rotate(e2, p[1], k0));
    let mut off = norm(sub(t, place(phi)));
    for _ in 0..4 {
        if off <= 1e-15 {
            return;
        }
        let v = place(phi);
        let r = sub(t, v);
        let mut j1 = cross(e1, v);
        let mut j2 = rotate(e1, phi[0], cross(e2, rotate(e2, phi[1], k0)));
        if free[0] {
            j1 = [0.; 3];
        }
        if free[1] {
            j2 = [0.; 3];
        }
        let (a, b, c) = (dot(j1, j1), dot(j1, j2), dot(j2, j2));
        let (u, w) = (dot(j1, r), dot(j2, r));
        let det = a * c - b * b;
        let step = if det > 1e-24 {
            [(c * u - b * w) / det, (a * w - b * u) / det]
        } else if a >= c && a > 0. {
            [u / a, 0.]
        } else if c > 0. {
            [0., w / c]
        } else {
            return;
        };
        let next = [phi[0] + step[0], phi[1] + step[1]];
        let moved = norm(sub(t, place(&next)));
        if moved >= off {
            return;
        }
        (*phi, off) = (next, moved);
    }
}

/// Numeric safety: two lines nearer than this (sine, and per mm of the
/// coordinates in play) are one.
const SAME_LINE: f64 = 1e-14;

/// How a move turns the tool about a line (`PoseMove::turns_round`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct TurnRound {
    /// The angle, growing as a `rotary::RoundAxis` counts it (rad).
    pub turn: f64,
    /// Every joint moves in proportion; false where the tip runs a straight
    /// line while the tool turns.
    pub joints: bool,
}

/// The tool's rigid motion over one move, in one of the laws of section 3.1,
/// in the coordinates of a caller's choice.
#[derive(Clone, Debug)]
pub struct PoseMove {
    law: Law,
    /// The law's own coordinates (the program's, or for a law of the joints
    /// the part's) placed in the coordinates poses are given in.
    frame: WorkFrame,
    /// How far along the tool's axis from the law's tip the point given as
    /// the tip is ([`PoseMove::from_tip`]).
    from_tip_mm: f64,
}
#[derive(Clone, Debug)]
enum Law {
    /// P1: a tip curve with one axis.
    Fixed {
        curve: Box<PreparedCurve>,
        axis: Vec3,
    },
    /// P2: a straight tip line, the axis turning at a constant rate about a
    /// fixed direction.
    Turn {
        tip: [Vec3; 2],
        start: Vec3,
        about: Vec3,
        angle: f64,
    },
    /// P3: a straight tip line, the rotary joints linear.
    TipLine {
        tip: [Vec3; 2],
        rotary: [[f64; 2]; 2],
        machine: Box<PreparedKinematics>,
    },
    /// P4: every joint linear.
    Joints {
        joints: [Joints; 2],
        gauge_length: f64,
        machine: Box<PreparedKinematics>,
    },
}

/// A stretch of a [`PoseMove`] as the sweep and the clearance checks take it
/// (section 5): the tip on a chord, the tool at one axis, and how far the
/// truth is from both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PosePiece {
    /// The poses at its two ends.
    pub start: Pose,
    pub end: Pose,
    /// The axis in the middle of the stretch.
    pub axis: Vec3,
    /// The tip is within this of the chord of the end tips, at equal
    /// parameter.
    pub tip_error_mm: f64,
    /// The tool axis is within this angle of `axis` throughout.
    pub axis_error_rad: f64,
    /// A point of the tool's axis `h` from the tip is within
    /// `tip_error_mm + h * axis_bow` of its own chord (5.2).
    pub axis_bow: f64,
}

impl PoseMove {
    /// The motion of `motion`, whose program frame `frame` places in the
    /// part, in part coordinates. `machine` is the kinematics (placed on the
    /// same part) with the tool's gauge length: only a law of the joints
    /// needs it.
    pub fn of(
        motion: &Motion,
        frame: &WorkFrame,
        tolerance_mm: f64,
        machine: Option<(&PreparedKinematics, f64)>,
    ) -> Result<Self, String> {
        motion.validate_axis()?;
        frame.validate()?;
        let ends = [motion.curve.start(), motion.curve.end()];
        let of_joints = |law: &str| {
            machine.ok_or_else(|| {
                format!(
                    "motion {}: a {law} move needs the machine's kinematics",
                    motion.id
                )
            })
        };
        let law = match motion.axis {
            AxisLaw::Fixed => Law::Fixed {
                curve: Box::new(motion.curve.prepare(tolerance_mm)?),
                axis: [0., 0., 1.],
            },
            AxisLaw::Turn {
                start,
                about,
                angle_rad,
            } => Law::Turn {
                tip: ends,
                start,
                about,
                angle: angle_rad,
            },
            AxisLaw::TipLine { from_rad, to_rad } => {
                let (machine, _) = of_joints("tip line")?;
                return Ok(Self {
                    law: Law::TipLine {
                        tip: ends.map(|p| frame.to_design(p)),
                        rotary: [from_rad, to_rad],
                        machine: Box::new(machine.clone()),
                    },
                    frame: WorkFrame::identity(),
                    from_tip_mm: 0.,
                });
            }
            // The machine stands off the program's +Z by the rounding of its
            // rotary words while the tip runs an arc: one axis, not quite Z.
            AxisLaw::Joints { from_rad, to_rad }
                if from_rad == to_rad && !matches!(motion.curve, Curve::Line { .. }) =>
            {
                let (machine, _) = of_joints("joint")?;
                let axis = machine.axis(&from_rad);
                Law::Fixed {
                    curve: Box::new(motion.curve.prepare(tolerance_mm)?),
                    axis: [frame.x, frame.y, frame.z].map(|e| dot(e, axis)),
                }
            }
            AxisLaw::Joints { from_rad, to_rad } => {
                let (machine, gauge_length) = of_joints("joint")?;
                let at = |tip: Vec3, rotary_rad: [f64; 2]| Joints {
                    linear_mm: machine.linear(frame.to_design(tip), &rotary_rad, gauge_length),
                    rotary_rad,
                };
                return Ok(Self {
                    law: Law::Joints {
                        joints: [at(ends[0], from_rad), at(ends[1], to_rad)],
                        gauge_length,
                        machine: Box::new(machine.clone()),
                    },
                    frame: WorkFrame::identity(),
                    from_tip_mm: 0.,
                });
            }
        };
        Ok(Self {
            law,
            frame: frame.clone(),
            from_tip_mm: 0.,
        })
    }

    /// The tip from one pose straight to another as the axis turns evenly:
    /// None where the axis would turn right round.
    pub(crate) fn between_poses(from: &Pose, to: &Pose, tolerance_mm: f64) -> Option<Self> {
        let about = cross(from.axis, to.axis);
        let law = match unit(about) {
            Some(about) if norm(cross(from.axis, to.axis)) > 1e-12 => Law::Turn {
                tip: [from.tip, to.tip],
                start: from.axis,
                about,
                angle: metallic::atan2(norm(cross(from.axis, to.axis)), dot(from.axis, to.axis)),
            },
            _ if dot(from.axis, to.axis) < 0. => return None,
            _ => Law::Fixed {
                curve: Box::new(
                    Curve::Line {
                        start: from.tip,
                        end: to.tip,
                    }
                    .prepare(tolerance_mm)
                    .ok()?,
                ),
                axis: from.axis,
            },
        };
        Some(Self {
            law,
            frame: WorkFrame::identity(),
            from_tip_mm: 0.,
        })
    }

    /// Whether the law's own tip runs a line or its joints run evenly: no
    /// drawn curve.
    pub(crate) fn plain(&self) -> bool {
        !matches!(&self.law, Law::Fixed { curve, .. } if !matches!(curve.curve(), Curve::Line { .. }))
    }

    /// The same motion told of another point of the tool's axis: the one
    /// `distance_mm` from the tip toward the spindle (negative: beyond the
    /// tip). A beam cuts beyond its nozzle, so its cylinder's own tip is
    /// there.
    pub fn from_tip(&self, distance_mm: f64) -> Self {
        let mut moved = self.clone();
        moved.from_tip_mm += distance_mm;
        moved
    }

    /// The same motion in the coordinates that `frame` places its present
    /// ones in.
    pub fn placed(&self, frame: &WorkFrame) -> Result<Self, String> {
        frame.validate()?;
        let place = |v: Vec3| sub(frame.to_design(v), frame.origin_mm);
        Ok(Self {
            law: self.law.clone(),
            frame: WorkFrame {
                origin_mm: frame.to_design(self.frame.origin_mm),
                x: place(self.frame.x),
                y: place(self.frame.y),
                z: place(self.frame.z),
            },
            from_tip_mm: self.from_tip_mm,
        })
    }

    /// Whether the tool keeps one axis throughout.
    pub fn fixed_axis(&self) -> bool {
        match &self.law {
            Law::Fixed { .. } => true,
            Law::Turn { angle, .. } => *angle == 0.,
            Law::TipLine { rotary, .. } => rotary[0] == rotary[1],
            Law::Joints { joints, .. } => joints[0].rotary_rad == joints[1].rotary_rad,
        }
    }

    /// How the move turns the tool about the line through `point` along the
    /// unit vector `along` (in the coordinates poses are given in), if that is
    /// all its rotary joints do: None when they do anything else, or the tip
    /// runs a curve that no straight joint move gives.
    pub(crate) fn turns_round(&self, point: Vec3, along: Vec3) -> Option<TurnRound> {
        let turned = |v: Vec3| sub(self.frame.to_design(v), self.frame.origin_mm);
        let one_way =
            |v: Vec3| (norm(cross(v, along)) <= SAME_LINE).then(|| dot(v, along).signum());
        let still = TurnRound {
            turn: 0.,
            joints: true,
        };
        // Angles grow against the right-hand rule about the line
        // (`rotary::RoundAxis`); a joint that turns the work by `d` about its
        // own axis takes the tool the other way round it.
        let by_joint = |a: &[f64; 2], b: &[f64; 2], machine: &PreparedKinematics| {
            let moved: Vec<usize> = (0..2).filter(|&k| a[k] != b[k]).collect();
            let k = match moved[..] {
                [] => return Some(0.),
                [k] if k < machine.work => k,
                _ => return None,
            };
            let (at, axis) = machine.work_line(k, a);
            let away = sub(self.frame.to_design(at), point);
            let off = norm(cross(away, along));
            let scale = away.iter().fold(1., |m: f64, v| m.max(v.abs()));
            if off > SAME_LINE * scale {
                return None;
            }
            Some((b[k] - a[k]) * one_way(turned(axis))?)
        };
        match &self.law {
            Law::Fixed { curve, .. } => {
                matches!(curve.curve(), Curve::Line { .. }).then_some(still)
            }
            Law::Turn { angle, .. } if *angle == 0. => Some(still),
            Law::Turn { about, angle, .. } => Some(TurnRound {
                turn: -angle * one_way(turned(*about))?,
                joints: false,
            }),
            Law::TipLine {
                rotary, machine, ..
            } => {
                let turn = by_joint(&rotary[0], &rotary[1], machine)?;
                Some(TurnRound {
                    turn,
                    joints: turn == 0.,
                })
            }
            Law::Joints {
                joints, machine, ..
            } => Some(TurnRound {
                turn: by_joint(&joints[0].rotary_rad, &joints[1].rotary_rad, machine)?,
                joints: true,
            }),
        }
    }

    /// For a tool along the program's +Z throughout (three-axis and indexed
    /// work): its tip curve in the program's coordinates, and the frame that
    /// places them.
    pub fn upright(&self) -> Option<(&PreparedCurve, &WorkFrame)> {
        match &self.law {
            Law::Fixed { curve, axis } if *axis == [0., 0., 1.] => Some((curve, &self.frame)),
            _ => None,
        }
    }

    fn own_axis(&self, s: f64) -> Vec3 {
        match &self.law {
            Law::Fixed { axis, .. } => *axis,
            Law::Turn {
                start,
                about,
                angle,
                ..
            } => {
                let axis = rotate(*about, s * angle, *start);
                // A move without a turn is along +Z exactly, so one that
                // comes to +Z ends there and not a rounding beside it.
                if axis[2] > 0. && metallic::hypot(axis[0], axis[1]) <= UPRIGHT {
                    [0., 0., 1.]
                } else {
                    axis
                }
            }
            Law::TipLine {
                rotary, machine, ..
            } => machine.axis(&between(&rotary[0], &rotary[1], s)),
            Law::Joints {
                joints, machine, ..
            } => machine.axis(&between(&joints[0].rotary_rad, &joints[1].rotary_rad, s)),
        }
    }
    fn own_tip(&self, s: f64) -> Result<Vec3, String> {
        Ok(match &self.law {
            Law::Fixed { curve, .. } => curve.position(s)?,
            Law::Turn { tip, .. } | Law::TipLine { tip, .. } => line_at(tip, s),
            Law::Joints {
                joints,
                gauge_length,
                machine,
            } => machine.forward(&joints_at(joints, s), *gauge_length).tip,
        })
    }

    /// The pose at `s` in [0, 1].
    pub fn pose(&self, s: f64) -> Result<Pose, String> {
        if !(0.0..=1.0).contains(&s) {
            return Err("motion fraction must be finite, in [0,1]".into());
        }
        let axis = sub(self.frame.to_design(self.own_axis(s)), self.frame.origin_mm);
        let axis = unit(axis).ok_or("a tool axis must be a unit vector")?;
        let tip = self.frame.to_design(self.own_tip(s)?);
        Ok(Pose {
            tip: if self.from_tip_mm == 0. {
                tip
            } else {
                along(tip, axis, self.from_tip_mm)
            },
            axis,
        })
    }

    /// The least and the greatest angle (degrees) of the axis to the +Z of
    /// the coordinates the move is in, over its first `fraction`, looked at
    /// in 33 places.
    pub(crate) fn lean_deg(&self, fraction: f64) -> Result<[f64; 2], String> {
        const STEPS: u32 = 32;
        let mut lean = [f64::INFINITY, f64::NEG_INFINITY];
        for k in 0..=STEPS {
            let axis = self.pose(fraction * f64::from(k) / f64::from(STEPS))?.axis;
            let angle = metallic::acos(axis[2].clamp(-1., 1.)).to_degrees();
            lean = [lean[0].min(angle), lean[1].max(angle)];
        }
        Ok(lean)
    }

    /// The stretch from `from` to `to` and its bounds. Every bound falls by
    /// four when the stretch is halved, but `axis_error_rad`, which falls by
    /// two.
    pub fn piece(&self, from: f64, to: f64) -> Result<PosePiece, String> {
        if from.partial_cmp(&to) != Some(std::cmp::Ordering::Less) {
            return Err("a stretch of a move must run forward".into());
        }
        let share = to - from;
        let (start, end) = (self.pose(from)?, self.pose(to)?);
        let axis = self.pose(from + share / 2.)?.axis;
        // How fast the axis turns over the stretch, at most (rad).
        let (turn, tip_error) = match &self.law {
            Law::Fixed { curve, .. } => (0., curve.chord_error(share)),
            Law::Turn { angle, .. } => (angle.abs() * share, 0.),
            Law::TipLine { rotary, .. } => (turned(&rotary[0], &rotary[1]) * share, 0.),
            Law::Joints {
                joints,
                gauge_length,
                machine,
            } => {
                let ends = [joints_at(joints, from), joints_at(joints, to)];
                (
                    turned(&joints[0].rotary_rad, &joints[1].rotary_rad) * share,
                    machine
                        .block_bounds(&ends[0], &ends[1], *gauge_length)
                        .tip_mm,
                )
            }
        };
        Ok(PosePiece {
            start,
            end,
            axis,
            // A point off the law's tip strays from its own chord as a point
            // of the axis does (5.2).
            tip_error_mm: tip_error + self.from_tip_mm.abs() * turn * turn / 8. + GUARD_MM,
            axis_error_rad: turn / 2. + GUARD_RAD,
            axis_bow: turn * turn / 8. + GUARD_RAD,
        })
    }
}

fn line_at(tip: &[Vec3; 2], s: f64) -> Vec3 {
    if s == 1. {
        return tip[1];
    }
    along(tip[0], sub(tip[1], tip[0]), s)
}
fn between(a: &[f64; 2], b: &[f64; 2], s: f64) -> [f64; 2] {
    if s == 1. {
        return *b;
    }
    [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]
}
fn joints_at(joints: &[Joints; 2], s: f64) -> Joints {
    Joints {
        linear_mm: line_at(&[joints[0].linear_mm, joints[1].linear_mm], s),
        rotary_rad: between(&joints[0].rotary_rad, &joints[1].rotary_rad, s),
    }
}
fn turned(a: &[f64; 2], b: &[f64; 2]) -> f64 {
    (b[0] - a[0]).abs() + (b[1] - a[1]).abs()
}

/// The law of a turn at constant rate from one tool axis to another by the
/// shortest way, for a planner's moves. Opposite axes have no shortest way.
pub fn turn_between(from: Vec3, to: Vec3) -> Result<AxisLaw, String> {
    let (Some(from), Some(to)) = (unit(from), unit(to)) else {
        return Err("a tool axis must be a unit vector".into());
    };
    let angle = angle_between(from, to);
    if PI - angle <= FREE_RAD {
        return Err(
            "a tool axis cannot turn to its opposite by a shortest way; give a way round".into(),
        );
    }
    let about = match unit(cross(from, to)) {
        Some(n) if angle > GUARD_RAD => n,
        // One axis: any direction square to it, and no turn.
        _ => {
            let least = (0..3)
                .min_by(|&i, &j| from[i].abs().total_cmp(&from[j].abs()))
                .unwrap_or(0);
            let mut e = [0.; 3];
            e[least] = 1.;
            unit(cross(from, e)).ok_or("a tool axis must be a unit vector")?
        }
    };
    Ok(AxisLaw::Turn {
        start: from,
        about,
        angle_rad: if angle > GUARD_RAD { angle } else { 0. },
    })
}

/// A move whose tip runs `start` to `end` in a straight line.
pub fn tip_line(start: Vec3, end: Vec3) -> Curve {
    Curve::Line { start, end }
}
