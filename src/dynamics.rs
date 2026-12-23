//! Nominal path timing and explicit feed scheduling; not a controller emulator.
use crate::{
    kinematics::{Kinematics, PreparedKinematics},
    motion::{Curve, Event, MIN_LINE_MM, Motion, Program, ProgramValidator, Vec3, WorkFrame},
    pose_lowering::RotaryTrack,
    stock::CancelSignal,
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JunctionMode {
    ExactStop,
    Tangent,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Policy {
    pub tangential_accel_mm_s2: f64,
    pub rapid_feed_mm_min: f64,
    pub junction_mode: JunctionMode,
    /// Reserve on configured speed/normal-acceleration caps, not geometry error.
    pub feed_reserve_fraction: f64,
    /// Seconds added to every segment that ends at rest: a controller's
    /// per-stop cost that tangential acceleration does not model, such as
    /// acceleration/deceleration after interpolation, block processing and
    /// in-position checking. Zero (the default) is omitted from identity.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub per_block_s: f64,
}
fn is_zero(x: &f64) -> bool {
    *x == 0.
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Settings {
    pub policy: Policy,
    pub max_feed_mm_min: f64,
    pub max_normal_accel_mm_s2: Option<f64>,
    pub max_axis_feed_mm_min: Option<Vec3>,
    pub work_to_machine: WorkFrame,
    /// Output feed quantum in mm/min; scheduled feeds round downward.
    pub feed_quantum_mm_min: f64,
    pub adjust_feeds: bool,
    /// The rotary machine the program runs on. `work_to_machine` is then not
    /// used: the joints give where each move is on the machine. Left out of
    /// the written form without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary: Option<RotaryProgram>,
}
/// A program on a machine with rotary joints (#2).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryProgram {
    /// The machine, with the part placed on it (`part_to_machine`); the
    /// program's `frame` places the program in the part.
    pub kinematics: Kinematics,
    /// Where the rotary joints stand at the program's first event (rad): the
    /// setup's index angles, which its opening blocks have commanded.
    pub start_rad: [f64; 2],
    /// How far the tool axis may be from its planned direction (rad).
    pub axis_tolerance_rad: f64,
}
impl RotaryProgram {
    pub(crate) fn prepare(&self) -> Result<PreparedKinematics, String> {
        if !self.start_rad.iter().all(|v| v.is_finite()) {
            return Err("rotary start_rad must be finite angles".into());
        }
        // Numeric safety below, as the bounds' guards; above, the coarsest
        // angle a move is lowered to.
        if !(1e-9..=0.1).contains(&self.axis_tolerance_rad) {
            return Err(format!(
                "rotary axis_tolerance_rad {} must be in 1e-9..0.1 rad",
                self.axis_tolerance_rad
            ));
        }
        self.kinematics.prepare()
    }
}

/// What a machine lets a block of a turning tool axis run at (4.3 of
/// `docs/multi-axis.md`), next to its rotary joints' declared rates and
/// accelerations (`kinematics::RotaryJoint`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryLimits {
    /// The machine's highest path feed (`Machine.max_feed_mm_min`).
    pub max_feed_mm_min: f64,
    /// The path speed of a rapid without a feed; without one it is bounded
    /// as a feed is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rapid_feed_mm_min: Option<f64>,
    /// Each linear joint's highest speed (`Machine.max_axis_feed_mm_min`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_axis_feed_mm_min: Option<Vec3>,
    /// The acceleration the linear joints may need to follow a block's path
    /// at its steady feed (`Machine.max_normal_accel_mm_s2`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_normal_accel_mm_s2: Option<f64>,
}
/// How far a block moves the tip and each joint: over a block whose joints
/// turn at a constant rate the distance itself, otherwise the fastest rate
/// per unit of its parameter (4.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDemand {
    pub tip_mm: f64,
    pub rotary_rad: [f64; 2],
    pub linear_mm: Vec3,
}
impl RotaryLimits {
    pub fn validate(&self) -> Result<(), String> {
        for (value, what) in [
            (Some(self.max_feed_mm_min), "max_feed_mm_min"),
            (self.rapid_feed_mm_min, "rapid_feed_mm_min"),
        ] {
            if value.is_some_and(|v| !(v.is_finite() && v > 0.)) {
                return Err(format!("rotary limits: {what} must be positive and finite"));
            }
        }
        if self
            .max_axis_feed_mm_min
            .is_some_and(|v| v.iter().any(|v| !(v.is_finite() && *v > 0.)))
        {
            return Err(
                "rotary limits: max_axis_feed_mm_min must be three positive finite speeds".into(),
            );
        }
        if self
            .max_normal_accel_mm_s2
            .is_some_and(|v| !(v.is_finite() && v > 0.))
        {
            return Err("rotary limits: max_normal_accel_mm_s2 must be positive and finite".into());
        }
        Ok(())
    }
    /// The least time a block may take (4.3), in seconds.
    pub fn least_seconds(
        &self,
        demand: &JointDemand,
        feed_mm_min: Option<f64>,
        rapid: bool,
        machine: &PreparedKinematics,
    ) -> f64 {
        let path = match self.rapid_feed_mm_min {
            Some(rate) if rapid && feed_mm_min.is_none() => rate,
            _ => self.max_feed_mm_min,
        };
        let mut minutes = demand.tip_mm / feed_mm_min.map_or(path, |f| f.min(path));
        for (moved, rate) in demand
            .linear_mm
            .iter()
            .zip(self.max_axis_feed_mm_min.iter().flatten())
        {
            minutes = minutes.max(moved / rate);
        }
        machine
            .declared()
            .joints
            .iter()
            .zip(demand.rotary_rad)
            .map(|(joint, turned)| turned / joint.max_rate_rad_s)
            .fold(60. * minutes, f64::max)
    }
}

/// Lengthens blocks until no rotary joint changes its rate between two of
/// them faster than its acceleration (4.3). `turned` is how far each joint
/// turns in each block, with its sign.
///
/// The mean rates of two neighbouring blocks are apart by the acceleration
/// integrated over the time between corresponding places in them, so by at
/// most `a (T + T') / 2`: a joint that cannot make that change cannot run the
/// blocks in those times. Of two blocks the one whose joint turns faster is
/// slowed, to the time at which the change is just reached. A block slowed
/// for one neighbour is still the faster of the two in that direction, so a
/// pass each way settles one joint; two joints share a block's time, and the
/// passes repeat until neither changes.
pub fn settle_rates(turned: &[[f64; 2]], seconds: &mut [f64], acceleration: [Option<f64>; 2]) {
    let limits: Vec<(usize, f64)> = acceleration
        .iter()
        .enumerate()
        .filter_map(|(k, a)| Some((k, (*a)?)))
        .collect();
    let last = turned.len().min(seconds.len());
    if limits.is_empty() || last < 2 {
        return;
    }
    let settle = |i: usize, seconds: &mut [f64]| {
        let mut changed = false;
        for &(k, a) in &limits {
            let rate = |j: usize| {
                if turned[j][k] == 0. {
                    0.
                } else {
                    turned[j][k] / seconds[j]
                }
            };
            let (r, q) = (rate(i), rate(i + 1));
            let window = (seconds[i] + seconds[i + 1]) / 2.;
            // Written with <= so a block at the limit is left as it is.
            if (r - q).abs() <= a * window * (1. + 1e-12) {
                continue;
            }
            let (fast, slow) = if r.abs() >= q.abs() {
                (i, i + 1)
            } else {
                (i + 1, i)
            };
            // |d| / T - c = a (T + S) / 2, with c the slower block's rate in
            // the faster one's direction and S its time: a quadratic with one
            // positive root.
            let d = turned[fast][k].abs();
            let c = rate(slow) * turned[fast][k].signum();
            let b = a * seconds[slow] / 2. + c;
            let root = (b * b + 2. * a * d).sqrt();
            let time = if b >= 0. {
                2. * d / (b + root)
            } else {
                (root - b) / a
            };
            if time > seconds[fast] {
                seconds[fast] = time;
                changed = true;
            }
        }
        changed
    };
    for _ in 0..64 {
        let mut changed = false;
        for i in (0..last - 1).rev() {
            changed |= settle(i, seconds);
        }
        for i in 0..last - 1 {
            changed |= settle(i, seconds);
        }
        if !changed {
            return;
        }
    }
    // Two joints pulling one another down: slow everything alike, by which
    // each change falls and each window grows in proportion.
    let mut square = 1f64;
    for i in 0..last - 1 {
        for &(k, a) in &limits {
            let change = (turned[i][k] / seconds[i] - turned[i + 1][k] / seconds[i + 1]).abs();
            square = square.max(change / (a * (seconds[i] + seconds[i + 1]) / 2.));
        }
    }
    for t in seconds.iter_mut() {
        *t *= square.sqrt();
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct Segment {
    pub event_index: usize,
    pub motion_id: u64,
    pub length_mm: f64,
    pub original_feed_mm_min: Option<f64>,
    pub scheduled_feed_mm_min: Option<f64>,
    pub speed_cap_mm_s: f64,
    pub entry_mm_s: f64,
    pub exit_mm_s: f64,
    pub peak_mm_s: f64,
    pub seconds: f64,
    pub rapid_estimate: bool,
}
#[derive(Debug, Serialize)]
pub struct Report {
    pub version: u32,
    pub identity: String,
    pub settings: Settings,
    pub motion_seconds: f64,
    pub feed_limited_motions: usize,
    pub unmodeled_state_events: usize,
    pub segments: Vec<Segment>,
    pub scope: &'static str,
}

impl Settings {
    pub fn validate(&self) -> Result<(), String> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        // Numeric safety only: these values are the machine's declarations
        // (#433).
        if !positive(self.policy.tangential_accel_mm_s2) {
            return Err(format!(
                "motion policy: tangential_accel_mm_s2 {} must be positive and finite (MotionPolicy.tangential_accel_mm_s2)",
                self.policy.tangential_accel_mm_s2
            ));
        }
        if !positive(self.policy.rapid_feed_mm_min) {
            return Err(format!(
                "motion policy: rapid_feed_mm_min {} must be positive and finite (MotionPolicy.rapid_feed_mm_min)",
                self.policy.rapid_feed_mm_min
            ));
        }
        if !positive(self.max_feed_mm_min) {
            return Err(format!(
                "motion policy: max_feed_mm_min {} must be positive and finite (Machine.max_feed_mm_min)",
                self.max_feed_mm_min
            ));
        }
        // Definition: a fraction in [0, 1) so (1 - reserve) stays positive.
        if !self.policy.feed_reserve_fraction.is_finite()
            || !(0.0..1.0).contains(&self.policy.feed_reserve_fraction)
        {
            return Err(format!(
                "motion policy: feed_reserve_fraction {} must be finite and in [0, 1) (MotionPolicy.feed_reserve_fraction)",
                self.policy.feed_reserve_fraction
            ));
        }
        // Numeric safety only: finite and nonnegative (#433).
        if !(self.policy.per_block_s.is_finite() && self.policy.per_block_s >= 0.) {
            return Err(format!(
                "motion policy: per_block_s {} must be finite and nonnegative (MotionPolicy.per_block_s)",
                self.policy.per_block_s
            ));
        }
        // Numeric safety only: positive and finite (derived from
        // Machine.output_units and Machine.decimals); quantization checks that
        // the resulting scheduled feed is finite and positive.
        if !positive(self.feed_quantum_mm_min) {
            return Err(format!(
                "motion policy: feed_quantum_mm_min {} must be positive and finite",
                self.feed_quantum_mm_min
            ));
        }
        if let Some(x) = self.max_normal_accel_mm_s2
            && !positive(x)
        {
            return Err(format!(
                "motion policy: max_normal_accel_mm_s2 {x} must be positive and finite (Machine.max_normal_accel_mm_s2)"
            ));
        }
        if let Some(v) = self.max_axis_feed_mm_min {
            for (k, x) in v.into_iter().enumerate() {
                if !positive(x) {
                    return Err(format!(
                        "motion policy: max_axis_feed_mm_min[{k}] {x} must be positive and finite (Machine.max_axis_feed_mm_min)"
                    ));
                }
            }
        }
        self.work_to_machine.validate()
    }
}
fn cancelled(cancel: &impl CancelSignal) -> Result<(), String> {
    if cancel.is_cancelled() {
        Err("motion scheduling cancelled; no result committed".into())
    } else {
        Ok(())
    }
}
fn tangent(curve: &Curve, end: bool, length: f64) -> Vec3 {
    let (a, b) = (curve.start(), curve.end());
    match curve {
        Curve::Line { .. } => std::array::from_fn(|k| (b[k] - a[k]) / length),
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            center,
            plane,
            sweep_rad,
            ..
        } => {
            let [u, v, w] = plane.axes();
            let angle =
                (a[v] - center[v]).atan2(a[u] - center[u]) + if end { *sweep_rad } else { 0. };
            let radius = (a[u] - center[u]).hypot(a[v] - center[v]);
            let (s, c) = angle.sin_cos();
            let mut t = [0.; 3];
            t[u] = -s * radius * sweep_rad / length;
            t[v] = c * radius * sweep_rad / length;
            t[w] = (b[w] - a[w]) / length;
            t
        }
    }
}

/// The radius of an arc or a helix; a line has none that is short.
fn turn_radius(curve: &Curve) -> f64 {
    match curve {
        Curve::Line { .. } => f64::INFINITY,
        Curve::Arc {
            start,
            center,
            plane,
            ..
        }
        | Curve::Helix {
            start,
            center,
            plane,
            ..
        } => {
            let [u, v, _] = plane.axes();
            (start[u] - center[u]).hypot(start[v] - center[v])
        }
    }
}

/// Shared per-motion cap: callers validate settings once and keep state atomic.
pub(crate) fn capped_segment(
    motion: &Motion,
    event_index: usize,
    tolerance: f64,
    settings: &Settings,
) -> Result<Segment, String> {
    motion.validate_feed(None)?;
    let path = motion.curve.prepare(tolerance)?;
    let length = path.length_mm();
    let original = motion.feed_mm_min;
    let mut cap = if original.is_some() {
        settings.max_feed_mm_min
    } else {
        settings.policy.rapid_feed_mm_min
    };
    if let Some(limit) = settings.max_normal_accel_mm_s2 {
        let at_unit = path.nominal_normal_acceleration(60.)?;
        if at_unit > 0. {
            let ratio = limit / at_unit;
            let max_speed = if ratio.is_normal() {
                ratio.sqrt()
            } else {
                limit.sqrt() / at_unit.sqrt()
            };
            cap = cap.min(60. * max_speed);
        }
    }
    if let Some(limits) = settings.max_axis_feed_mm_min {
        let peaks = path.nominal_axis_feed(60., &settings.work_to_machine)?;
        for k in 0..3 {
            if peaks[k] > 0. {
                let scaled = 60. * limits[k];
                let max_feed = if scaled.is_finite() {
                    scaled / peaks[k]
                } else {
                    limits[k] / (peaks[k] / 60.)
                };
                cap = cap.min(max_feed);
            }
        }
    }
    let accel = settings.policy.tangential_accel_mm_s2;
    capped(motion, event_index, length, cap, accel, settings)
}
/// The segment of a motion this long whose path feed may not exceed `cap`,
/// timed from rest to rest at `accel`.
fn capped(
    motion: &Motion,
    event_index: usize,
    length: f64,
    mut cap: f64,
    accel: f64,
    settings: &Settings,
) -> Result<Segment, String> {
    let original = motion.feed_mm_min;
    let requested = original.unwrap_or(settings.policy.rapid_feed_mm_min);
    cap *= 1. - settings.policy.feed_reserve_fraction;
    let mut feed = requested;
    if requested > cap {
        if original.is_some() && !settings.adjust_feeds {
            return Err(format!(
                "motion {} feed exceeds configured scheduling cap; enable adjust_feeds",
                motion.id
            ));
        }
        if original.is_some() {
            // Leave one word quantum below an active limit for independent
            // decoded-word checks. Geometry rounding remains independently checked.
            feed =
                ((cap / settings.feed_quantum_mm_min).floor() - 1.) * settings.feed_quantum_mm_min;
        } else {
            feed = cap;
        }
    }
    let speed = feed / 60.;
    if !speed.is_finite() || speed <= 0. {
        return Err(format!(
            "motion {} has no representable positive scheduled feed",
            motion.id
        ));
    }
    let mut segment = Segment {
        event_index,
        motion_id: motion.id,
        length_mm: length,
        original_feed_mm_min: original,
        scheduled_feed_mm_min: original.map(|_| feed),
        speed_cap_mm_s: speed,
        entry_mm_s: 0.,
        exit_mm_s: 0.,
        peak_mm_s: 0.,
        seconds: 0.,
        rapid_estimate: original.is_none(),
    };
    time_segment(&mut segment, 0., 0., accel);
    segment.seconds = add_seconds(segment.seconds, settings.policy.per_block_s, motion.id)?;
    Ok(segment)
}

/// The time joints that turn this far take from rest to rest, each at its
/// declared rate and acceleration, all starting and stopping together.
fn turning_seconds(turned: [f64; 2], machine: &PreparedKinematics) -> f64 {
    machine
        .declared()
        .joints
        .iter()
        .zip(turned)
        .map(|(joint, turned)| {
            let rate = joint.max_rate_rad_s;
            match joint.max_acceleration_rad_s2 {
                None => turned / rate,
                // Short of its rate: a triangle, half the turn each way.
                Some(a) if turned * a <= rate * rate => 2. * (turned / a).sqrt(),
                Some(a) => turned / rate + rate / a,
            }
        })
        .fold(0., f64::max)
}
/// The path acceleration that keeps every rotary joint within its own: the
/// joints turn in proportion to the path travelled.
fn path_accel(length: f64, turned: [f64; 2], machine: &PreparedKinematics, accel: f64) -> f64 {
    machine
        .declared()
        .joints
        .iter()
        .zip(turned)
        .filter_map(|(joint, turned)| Some((joint.max_acceleration_rad_s2?, turned)))
        .filter(|(_, turned)| *turned > 0.)
        .map(|(a, turned)| a * length / turned)
        .fold(accel, f64::min)
}
/// The highest path feed at which a move is within the machine's linear and
/// rotary joints, and the path acceleration it may have.
struct RotaryCap {
    length: f64,
    turned: [f64; 2],
    /// The least time the linear joints' own acceleration leaves the move.
    bend_seconds: f64,
    feed_mm_min: f64,
    accel: f64,
}
fn rotary_cap(
    motion: &Motion,
    tolerance: f64,
    settings: &Settings,
    track: &RotaryTrack,
) -> Result<RotaryCap, String> {
    motion.validate_pose_feed(None)?;
    let demand = track.demand(motion, tolerance)?;
    let limits = RotaryLimits {
        max_feed_mm_min: settings.max_feed_mm_min,
        rapid_feed_mm_min: Some(settings.policy.rapid_feed_mm_min),
        max_axis_feed_mm_min: settings.max_axis_feed_mm_min,
        max_normal_accel_mm_s2: settings.max_normal_accel_mm_s2,
    };
    let machine = track.machine();
    let seconds = limits.least_seconds(&demand, None, motion.feed_mm_min.is_none(), machine);
    // A feed set from this same limit is on it but for the last digit.
    let mut feed_mm_min = 60. * demand.tip_mm / seconds * (1. + 1e-12);
    // Taken on the linear joints' own path (4.3): with the rotary joints held
    // it is the tip's, and the limit the plain v^2 / R.
    let mut bend_seconds = 0.;
    if let Some(limit) = settings.max_normal_accel_mm_s2 {
        bend_seconds = (track.bend(motion, tolerance)? / limit).sqrt();
        if bend_seconds > 0. {
            feed_mm_min = feed_mm_min.min(60. * demand.tip_mm / bend_seconds);
        }
    }
    Ok(RotaryCap {
        length: demand.tip_mm,
        turned: demand.rotary_rad,
        bend_seconds,
        feed_mm_min,
        accel: path_accel(
            demand.tip_mm,
            demand.rotary_rad,
            machine,
            settings.policy.tangential_accel_mm_s2,
        ),
    })
}
/// A move with the tip still: only the rotary joints' time counts, and there
/// is no path feed to schedule.
fn turning_segment(
    motion: &Motion,
    event_index: usize,
    cap: &RotaryCap,
    settings: &Settings,
    track: &RotaryTrack,
) -> Result<Segment, String> {
    let seconds = turning_seconds(cap.turned, track.machine()).max(cap.bend_seconds);
    Ok(Segment {
        event_index,
        motion_id: motion.id,
        length_mm: 0.,
        original_feed_mm_min: motion.feed_mm_min,
        scheduled_feed_mm_min: motion.feed_mm_min,
        speed_cap_mm_s: 0.,
        entry_mm_s: 0.,
        exit_mm_s: 0.,
        peak_mm_s: 0.,
        seconds: add_seconds(seconds, settings.policy.per_block_s, motion.id)?,
        rapid_estimate: motion.feed_mm_min.is_none(),
    })
}
/// `capped_segment` for a program on a rotary machine whose joints stand as
/// `track` says; with it the path acceleration the move may have.
fn rotary_segment(
    motion: &Motion,
    event_index: usize,
    tolerance: f64,
    settings: &Settings,
    track: &RotaryTrack,
) -> Result<(Segment, f64), String> {
    let cap = rotary_cap(motion, tolerance, settings, track)?;
    let segment = if cap.length < MIN_LINE_MM {
        turning_segment(motion, event_index, &cap, settings, track)?
    } else {
        capped(
            motion,
            event_index,
            cap.length,
            cap.feed_mm_min,
            cap.accel,
            settings,
        )?
    };
    Ok((segment, cap.accel))
}
/// `capped_segment` with the rotary joints counted where the program has any.
pub(crate) fn tracked_segment(
    motion: &Motion,
    event_index: usize,
    tolerance: f64,
    settings: &Settings,
    track: Option<&RotaryTrack>,
) -> Result<Segment, String> {
    match track {
        None => capped_segment(motion, event_index, tolerance, settings),
        Some(track) => rotary_segment(motion, event_index, tolerance, settings, track).map(|s| s.0),
    }
}

/// Check the computed duration, including sums of individually finite blocks.
pub(crate) fn add_seconds(prior: f64, increment: f64, motion_id: u64) -> Result<f64, String> {
    let seconds = prior + increment;
    if !seconds.is_finite() {
        return Err(format!(
            "motion {motion_id}: motion time exceeds the finite seconds range; check the motion policy and per_block_s"
        ));
    }
    Ok(seconds)
}

/// Euclidean norm of the speed terms in v² = u² + 2as, without
/// squaring a large speed or underflowing the square of a small one.
fn speed_norm(x: f64, y: f64, z: f64) -> f64 {
    let scale = x.max(y).max(z);
    if scale == 0. {
        return 0.;
    }
    scale * ((x / scale).powi(2) + (y / scale).powi(2) + (z / scale).powi(2)).sqrt()
}

pub(crate) fn time_segment(s: &mut Segment, u: f64, v: f64, a: f64) {
    // The uncapped peak satisfies vp² = aL + (u² + v²)/2.
    let peak = speed_norm(
        a.sqrt() * s.length_mm.sqrt(),
        u * std::f64::consts::FRAC_1_SQRT_2,
        v * std::f64::consts::FRAC_1_SQRT_2,
    )
    .min(s.speed_cap_mm_s)
    .max(u.max(v));
    let accel_s = (peak - u).max(0.) / a;
    let decel_s = (peak - v).max(0.) / a;
    // Each ramp covers its duration times its mean speed.
    let ramps = accel_s * ((peak + u) * 0.5) + decel_s * ((peak + v) * 0.5);
    s.entry_mm_s = u;
    s.exit_mm_s = v;
    s.peak_mm_s = peak;
    s.seconds = accel_s + decel_s + (s.length_mm - ramps).max(0.) / peak;
}

/// Use the actual decoded feed, without applying a scheduling reserve twice.
pub(crate) fn decoded_seconds(
    motion: &Motion,
    tolerance: f64,
    settings: &Settings,
    track: Option<&RotaryTrack>,
) -> Result<f64, String> {
    if motion.feed_mm_min.is_none() {
        return Ok(tracked_segment(motion, 0, tolerance, settings, track)?.seconds);
    }
    let mut accel = settings.policy.tangential_accel_mm_s2;
    let length_mm = if let Some(track) = track {
        let cap = rotary_cap(motion, tolerance, settings, track)?;
        if cap.length < MIN_LINE_MM {
            return Ok(turning_segment(motion, 0, &cap, settings, track)?.seconds);
        }
        accel = cap.accel;
        cap.length
    } else {
        motion.curve.prepare(tolerance)?.length_mm()
    };
    let mut segment = Segment {
        event_index: 0,
        motion_id: motion.id,
        length_mm,
        original_feed_mm_min: motion.feed_mm_min,
        scheduled_feed_mm_min: motion.feed_mm_min,
        speed_cap_mm_s: motion.feed_mm_min.unwrap() / 60.,
        entry_mm_s: 0.,
        exit_mm_s: 0.,
        peak_mm_s: 0.,
        seconds: 0.,
        rapid_estimate: false,
    };
    time_segment(&mut segment, 0., 0., accel);
    add_seconds(segment.seconds, settings.policy.per_block_s, motion.id)
}

/// O(n) forward/backward lookahead on one complete, validated program. Returns
/// feeds and timing indexed to original events; it never edits curves or events.
/// Rapid speeds are estimates only and are never converted into programmed feeds.
pub fn schedule(
    program: &Program,
    settings: Settings,
    cancel: &impl CancelSignal,
) -> Result<Report, String> {
    cancelled(cancel)?;
    settings.validate()?;
    if program.events.len() > 1_000_000 {
        return Err("motion scheduling exceeds one million events".into());
    }
    let mut validator = ProgramValidator::for_machine(program, None, settings.rotary.as_ref())?;
    let mut track = settings
        .rotary
        .as_ref()
        .map(|rotary| RotaryTrack::new(program, rotary))
        .transpose()?;
    // Validation/cancellation in bounded chunks, without cloning the whole job.
    for chunk in program.events.chunks(256) {
        cancelled(cancel)?;
        validator.consume(chunk)?;
    }
    let mut segments: Vec<Segment> = Vec::with_capacity(validator.summary.motions);
    let mut joins = Vec::with_capacity(validator.summary.motions + 1);
    joins.push(0.);
    // The path acceleration of each segment, and how far its rotary joints
    // turn for each millimetre of path.
    let mut accels: Vec<f64> = Vec::with_capacity(validator.summary.motions);
    let mut bent = [0.; 2];
    let mut previous: Option<(usize, Vec3)> = None;
    let mut limited = 0;
    let mut unmodeled = 0;
    // The turns in place that lead into a segment, as time.
    let mut in_place: Vec<(usize, f64)> = vec![];
    let mut identity = Sha256::new();
    identity.update(b"camlib-motion-policy-v1\0");
    identity.update(serde_json::to_vec(&settings).map_err(|e| e.to_string())?);
    // Header identity without duplicating retained events.
    identity.update(
        serde_json::to_vec(&(
            program.version,
            &program.id,
            &program.revision,
            &program.units,
            program.tolerance_mm,
            &program.frame,
            program.initial_position_mm,
            &program.tools,
        ))
        .map_err(|e| e.to_string())?,
    );
    for (index, event) in program.events.iter().enumerate() {
        cancelled(cancel)?;
        identity.update(serde_json::to_vec(event).map_err(|e| e.to_string())?);
        if matches!(event, Event::BeamPower { .. }) {
            // A laser's power change belongs to the start of the next move
            // and stops nothing: GRBL 1.1 takes it "without stopping" (Grbl
            // v1.1 Laser Mode), LinuxCNC 2.9 queues it with the motion (M67).
            continue;
        }
        let Event::Motion { motion } = event else {
            previous = None;
            unmodeled += 1;
            continue;
        };
        if let Some(track) = &mut track {
            let turned = track.turn_in_place(motion)?;
            if turned != [0.; 2] {
                previous = None;
                let seconds = turning_seconds(turned, track.machine());
                in_place.push((
                    segments.len(),
                    add_seconds(seconds, settings.policy.per_block_s, motion.id)?,
                ));
            }
        }
        let (segment, accel) = match &track {
            None => (
                capped_segment(motion, index, program.tolerance_mm, &settings)?,
                settings.policy.tangential_accel_mm_s2,
            ),
            Some(track) => rotary_segment(motion, index, program.tolerance_mm, &settings, track)?,
        };
        let length = segment.length_mm;
        let prior_bent = bent;
        if let Some(track) = &mut track {
            bent = track.turned(motion)?.map(|v| v / length);
            track.advance(motion)?;
        }
        let original = segment.original_feed_mm_min;
        let speed = segment.speed_cap_mm_s;
        limited += usize::from(original.is_some() && original != segment.scheduled_feed_mm_min);
        let start_tangent = tangent(&motion.curve, false, length);
        if settings.policy.junction_mode == JunctionMode::Tangent
            && original.is_some()
            && let Some((prior_index, end_tangent)) = previous
        {
            let Event::Motion { motion: prior } = &program.events[prior_index] else {
                unreachable!()
            };
            // Numerical equality only, not a user machining/blend tolerance.
            // Non-tangent corners always stop; no unmodeled corner rounding.
            // A direction is worked out from coordinates rounded to their last
            // digit, over the length of a block or the radius of an arc: the
            // shorter that is, the more of a direction the rounding makes.
            let scale = [&prior.curve, &motion.curve]
                .into_iter()
                .flat_map(|curve| [curve.start(), curve.end()])
                .flatten()
                .fold(1f64, |v, x| v.max(x.abs()));
            let short = length
                .min(segments.last().unwrap().length_mm)
                .min(turn_radius(&prior.curve))
                .min(turn_radius(&motion.curve));
            let same = 64. * f64::EPSILON * (1. + scale / short);
            if prior.feed_mm_min.is_some()
                && prior.tool == motion.tool
                && prior.curve.end() == motion.curve.start()
                && (0..3).all(|k| (start_tangent[k] - end_tangent[k]).abs() <= same)
            {
                let mut join = speed.min(segments.last().unwrap().speed_cap_mm_s);
                if let Some(track) = &track {
                    // At path speed v a joint's rate changes by v times the
                    // difference of its turn per millimetre, within the time
                    // from the middle of one block to the middle of the next
                    // (`settle_rates`).
                    let window = (length + segments.last().unwrap().length_mm) / 2.;
                    for (k, joint) in track.machine().declared().joints.iter().enumerate() {
                        let change = (bent[k] - prior_bent[k]).abs();
                        if let Some(a) = joint.max_acceleration_rad_s2
                            && change > 0.
                        {
                            join = join.min((a * window / change).sqrt());
                        }
                    }
                }
                *joins.last_mut().unwrap() = join;
            }
        }
        previous = Some((index, tangent(&motion.curve, true, length)));
        segments.push(segment);
        accels.push(accel);
        joins.push(0.);
    }
    for i in (0..segments.len()).rev() {
        cancelled(cancel)?;
        joins[i] = joins[i].min(speed_norm(
            joins[i + 1],
            accels[i].sqrt() * (2. * segments[i].length_mm).sqrt(),
            0.,
        ));
    }
    for i in 0..segments.len() {
        cancelled(cancel)?;
        joins[i + 1] = joins[i + 1].min(speed_norm(
            joins[i],
            accels[i].sqrt() * (2. * segments[i].length_mm).sqrt(),
            0.,
        ));
    }
    let mut seconds = 0.;
    let mut in_place = in_place.into_iter().peekable();
    for (i, s) in segments.iter_mut().enumerate() {
        cancelled(cancel)?;
        // A move of the rotary joints alone has its whole time already.
        if s.length_mm > 0. {
            time_segment(s, joins[i], joins[i + 1], accels[i]);
            if joins[i + 1] == 0. {
                s.seconds = add_seconds(s.seconds, settings.policy.per_block_s, s.motion_id)?;
            }
        }
        if let Some((_, turn)) = in_place.next_if(|(at, _)| *at == i) {
            s.seconds = add_seconds(s.seconds, turn, s.motion_id)?;
        }
        seconds = add_seconds(seconds, s.seconds, s.motion_id)?;
        identity.update(s.scheduled_feed_mm_min.unwrap_or(0.).to_le_bytes());
    }
    cancelled(cancel)?;
    Ok(Report {
        version: 1,
        identity: format!("{:x}", identity.finalize()),
        settings,
        motion_seconds: seconds,
        feed_limited_motions: limited,
        unmodeled_state_events: unmodeled,
        segments,
        scope: if track.is_some() {
            "Nominal tip path of a program on a rotary machine; constant scalar tangential acceleration lowered to each rotary joint's own, every linear and rotary joint's declared rate, no jerk or linear axis-acceleration model. Stops at state events, rapid boundaries and non-tangent corners; each stop adds the policy's per-block seconds. A move of the rotary joints alone takes their rest-to-rest time, as does the outer joint's turn in place where a planned tool axis leaves that joint's own axis, counted with the move it leads into. Rapid speed is an authored estimate. Excludes tool-change/spindle/operator dwell, endpoint correction and controller behavior; not physical cycle time."
        } else {
            "Nominal line/arc/helix path; constant scalar tangential acceleration, optional separate normal/axis-speed limits, no jerk or axis-acceleration model. Stops at state events (a beam power change on the move is none), rapid boundaries and non-tangent corners; each stop adds the policy's per-block seconds. Rapid speed is an authored estimate. Excludes tool-change/spindle/operator dwell, endpoint correction and controller behavior; not physical cycle time."
        },
    })
}
