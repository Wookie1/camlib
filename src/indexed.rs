//! One stock for a job of several setups (#3, #5; `docs/multi-axis.md`
//! section 6, whose section numbers are cited here).
//!
//! A setup of such a job plans in its own coordinates with the tool along its
//! own +Z, as any three-axis setup does. `IndexedSetup::frame` places those
//! coordinates in the part, where the job's one tri-dexel stock is: every
//! move is swept there, so a later setup starts from exactly what the ones
//! before it left, undercuts included. Nothing is turned or resampled on the
//! way ([`CarriedStock`] keeps every ray's intervals as they are).
//!
//! On a machine with rotary joints ([`RotaryMachine`]) the setup also states
//! which joint values give its tool axis ([`plan_setups`], 6.3), every move is
//! held to the linear joints' travel at those values, and the move that turns
//! the machine to the next setup is planned here and proven to touch nothing
//! (6.2) before the run makes it.
use crate::{
    dexel::{Axis, DexelDelta, DexelStock, DexelStockSpec, Ray, Spans},
    dynamics::RotaryLimits,
    kinematics::{Joints, Kinematics, Pose, PoseMove, PreparedKinematics, Side, rotate},
    machine::{Model, RapidMode},
    motion::{AxisLaw, Curve, Event, MIN_LINE_MM, Motion, MoveKind, Plane, Vec3, WorkFrame},
    pose_lowering::{BlockLaw, LoweringOptions, lower},
    stock::{CancelSignal, Stock, StockSnapshot, StockSpec, SweepOptions},
    tool::{PreparedAssembly, ToolAssembly, valid_id},
    travel::{ArcGap, Calibration, Travel, curve_calibrated},
    turning::mill::MillTurnJob,
};
use serde::{Deserialize, Serialize};
use std::{collections::HashMap, sync::Arc};

/// Numeric safety for positions that went through the machine's kinematics
/// and back: far above the rounding of two rotations at coordinates within
/// ±1e6 mm, far below any tolerance.
const GUARD_MM: f64 = 1e-9;
/// Numeric safety: two tool axes nearer than this (radians) are one. The
/// rotary solutions of a tool axis are good to 2e-9 (`crate::kinematics`).
const SAME_AXIS_RAD: f64 = 1e-7;
/// A setup whose axes are not stock axes gets this much room round its view
/// of the stock, so the rounding of the turned corners stays inside it.
const VIEW_ROOM_MM: f64 = 1e-6;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
/// `a + k b`.
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    along(a, b, -1.)
}
fn length(a: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0], a[1]), a[2])
}
fn point_ok(p: Vec3) -> bool {
    p.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
}
/// A point of the part in the coordinates `frame` places there.
pub(crate) fn into_setup(frame: &WorkFrame, p: Vec3) -> Vec3 {
    let d = sub(p, frame.origin_mm);
    [dot(d, frame.x), dot(d, frame.y), dot(d, frame.z)]
}
/// A direction of the part in the coordinates `frame` places there.
fn direction_into_setup(frame: &WorkFrame, v: Vec3) -> Vec3 {
    [dot(v, frame.x), dot(v, frame.y), dot(v, frame.z)]
}
fn corners(lo: Vec3, hi: Vec3) -> [Vec3; 8] {
    std::array::from_fn(|i| std::array::from_fn(|k| if (i >> k) & 1 == 0 { lo[k] } else { hi[k] }))
}
/// The stock axis (index and sign) a direction is, when it is one exactly.
fn stock_axis(v: Vec3) -> Option<(usize, f64)> {
    let mut found = None;
    for (k, c) in v.into_iter().enumerate() {
        if c == 0. {
            continue;
        }
        if c.abs() != 1. || found.is_some() {
            return None;
        }
        found = Some((k, c));
    }
    found
}

/// A tri-dexel stock as one setup leaves it for the next: every ray's
/// intervals, to the last bit, in grid order X, Y, Z. Runs of equal rays are
/// written once. The text is the hexadecimal form of, per run: the count, the
/// numbers of possible and of certain intervals (u32), then the intervals'
/// ends (f64), all little-endian.
///
/// `emptied` is what the passes of the setups so far emptied, each in the
/// coordinates they were made in. A setup that looks at the part the same way
/// knows it from the start (#736): stock is only ever lost, so it is still
/// empty there. `digest` binds it to these rays.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CarriedStock {
    pub rays: Arc<str>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub emptied: Vec<Emptied>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub digest: Option<String>,
}

/// What passes made in one frame emptied, in that frame's coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Emptied {
    pub frame: WorkFrame,
    /// A checkpoint's column section (`crate::stream`), in hexadecimal.
    #[serde(with = "hexadecimal")]
    pub passes: Arc<[u8]>,
}
impl Emptied {
    pub(crate) fn put(&self, out: &mut Vec<u8>) -> Result<(), String> {
        let f = &self.frame;
        for v in [f.origin_mm, f.x, f.y, f.z].iter().flatten() {
            out.extend_from_slice(&v.to_le_bytes());
        }
        let n = u32::try_from(self.passes.len()).map_err(|_| "a setup's passes exceed u32")?;
        out.extend_from_slice(&n.to_le_bytes());
        out.extend_from_slice(&self.passes);
        Ok(())
    }
    pub(crate) fn take(body: &mut crate::stream::Decoder<'_>) -> Result<Self, String> {
        let frame = WorkFrame {
            origin_mm: body.vec3()?,
            x: body.vec3()?,
            y: body.vec3()?,
            z: body.vec3()?,
        };
        frame.validate()?;
        let n = body.u32()? as usize;
        let passes: Arc<[u8]> = body.take(n)?.into();
        crate::stream::read_clearance_record(&passes)?;
        Ok(Self { frame, passes })
    }
}

fn hex_of(bytes: &[u8], text: &mut String) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    for b in bytes {
        text.push(char::from(HEX[usize::from(b >> 4)]));
        text.push(char::from(HEX[usize::from(b & 15)]));
    }
}
fn bytes_of(text: &str) -> Option<Vec<u8>> {
    let digit = |b: u8| char::from(b).to_digit(16).map(|d| d as u8);
    let (pairs, rest) = text.as_bytes().as_chunks::<2>();
    if !rest.is_empty() {
        return None;
    }
    pairs
        .iter()
        .map(|[a, b]| Some((digit(*a)? << 4) | digit(*b)?))
        .collect()
}
mod hexadecimal {
    use super::Arc;
    use serde::{Deserialize, Deserializer, Serializer, de::Error};
    pub fn serialize<S: Serializer>(bytes: &Arc<[u8]>, s: S) -> Result<S::Ok, S::Error> {
        let mut text = String::with_capacity(2 * bytes.len());
        super::hex_of(bytes, &mut text);
        s.serialize_str(&text)
    }
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Arc<[u8]>, D::Error> {
        let text = std::borrow::Cow::<str>::deserialize(d)?;
        super::bytes_of(&text)
            .map(Into::into)
            .ok_or_else(|| D::Error::custom("not hexadecimal"))
    }
}

impl CarriedStock {
    /// The stock alone: what its cells do not show is not known.
    pub fn of(stock: &DexelStock) -> Result<Self, String> {
        Self::with_emptied(stock, vec![])
    }
    pub(crate) fn with_emptied(stock: &DexelStock, emptied: Vec<Emptied>) -> Result<Self, String> {
        let mut text = String::new();
        let mut put = |bytes: &[u8]| hex_of(bytes, &mut text);
        for axis in 0..3 {
            for run in stock.rays(axis).chunk_by(|a, b| a == b) {
                let ray = &run[0];
                for n in [run.len(), ray.possible.len(), ray.certain.len()] {
                    let n = u32::try_from(n).map_err(|_| "carried stock count exceeds u32")?;
                    put(&n.to_le_bytes());
                }
                for s in ray
                    .possible
                    .as_slice()
                    .iter()
                    .chain(ray.certain.as_slice())
                    .flatten()
                {
                    put(&s.to_le_bytes());
                }
            }
        }
        let mut carried = Self {
            rays: text.into(),
            emptied,
            digest: None,
        };
        if !carried.emptied.is_empty() {
            carried.digest = Some(carried.digest_of()?);
        }
        Ok(carried)
    }
    fn digest_of(&self) -> Result<String, String> {
        use sha2::{Digest, Sha256};
        let mut hash = Sha256::new();
        hash.update(b"camlib-carried-stock-v1");
        hash.update(self.rays.as_bytes());
        let mut bytes = vec![];
        for e in &self.emptied {
            bytes.clear();
            e.put(&mut bytes)?;
            hash.update(&bytes);
        }
        let mut text = String::new();
        hex_of(&hash.finalize(), &mut text);
        Ok(text)
    }
    /// The stock this holds, on the grid of `spec`, as a run starts with it.
    pub fn restore(&self, spec: &DexelStockSpec) -> Result<DexelStock, String> {
        let bad = || {
            "the stock carried from the setup before is damaged, or is not on this job's stock grid"
                .to_string()
        };
        if (!self.emptied.is_empty() || self.digest.is_some())
            && self.digest != Some(self.digest_of()?)
        {
            return Err(bad());
        }
        let bytes = bytes_of(&self.rays).ok_or_else(bad)?;
        let mut left = bytes.as_slice();
        let mut take = |n: usize| -> Result<&[u8], String> {
            let (part, rest) = left.split_at_checked(n).ok_or_else(bad)?;
            left = rest;
            Ok(part)
        };
        let grid = spec.grid()?;
        crate::resources::check_memory(
            grid.total_rays() as u128 * std::mem::size_of::<Ray>() as u128,
            "carried dexel stock",
        )?;
        let mut rays: [Vec<Ray>; 3] = Default::default();
        for (axis, list) in rays.iter_mut().enumerate() {
            let count = grid.rays(axis);
            list.reserve_exact(count);
            while list.len() < count {
                let mut number = || -> Result<usize, String> {
                    let b: [u8; 4] = take(4)?.try_into().map_err(|_| bad())?;
                    Ok(u32::from_le_bytes(b) as usize)
                };
                let (run, possible, certain) = (number()?, number()?, number()?);
                if run == 0 || run > count - list.len() {
                    return Err(bad());
                }
                let mut spans = |n: usize| -> Result<Spans, String> {
                    let bytes = take(n.checked_mul(16).ok_or_else(bad)?)?;
                    let ends = bytes
                        .as_chunks::<8>()
                        .0
                        .iter()
                        .map(|b| f64::from_le_bytes(*b))
                        .collect::<Vec<_>>();
                    Ok(Spans::from_vec(ends.as_chunks::<2>().0.to_vec()))
                };
                let ray = Ray {
                    possible: spans(possible)?,
                    certain: spans(certain)?,
                };
                list.extend(std::iter::repeat_n(ray, run));
            }
        }
        if !left.is_empty() {
            return Err(bad());
        }
        let mut stock = DexelStock::from_parts(spec.clone(), 0, rays)?;
        for e in &self.emptied {
            e.frame.validate()?;
            stock.know_emptied(
                &e.frame,
                &crate::stream::read_clearance_record(&e.passes).map_err(|_| bad())?,
            )?;
        }
        Ok(stock)
    }
}

/// The machine a setup runs on, turned to it.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryMachine {
    pub kinematics: Kinematics,
    /// Travel of the linear joints: machine X, Y, Z.
    pub min_mm: Vec3,
    pub max_mm: Vec3,
    /// The rotary joints throughout the setup, in their declared order.
    pub rotary_rad: [f64; 2],
    /// The words of the rotary joints whose brake the program works.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clamps: Vec<String>,
    /// The machine's bodies, for the index move.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model: Option<Box<Model>>,
}

/// The setup the machine is turned to after the last operation.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NextSetup {
    pub setup: String,
    pub frame: WorkFrame,
    pub rotary_rad: [f64; 2],
    /// Machine X, Y, Z of the linear joints while the rotary joints turn.
    pub index_position_mm: Vec3,
    /// Where the next setup starts, in its own coordinates.
    pub start_mm: Vec3,
    /// The gauge length of the next setup's first tool, when the machine
    /// changes tools where the spindle stands: the tool in the spindle then
    /// arrives so that the new one's tip, not its own, is at `start_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_gauge_mm: Option<f64>,
}

/// A setup of a job whose stock is shared.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IndexedSetup {
    /// Places the setup's coordinates in the part; its z is the tool axis.
    pub frame: WorkFrame,
    /// The height grid the setup plans on, in its own coordinates.
    pub view: StockSpec,
    /// The stock as the setup before left it. None: the whole box.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_before: Option<CarriedStock>,
    /// None: the part is moved by hand between setups.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<RotaryMachine>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub next: Option<NextSetup>,
    /// The tool the setup before leaves in the spindle, when the first
    /// operation uses it as it is (the same number and length register): it
    /// is not changed, so the setup starts where the tool arrives and not at
    /// its tool-change pose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mounted_tool: Option<String>,
    /// Which way the tool points as the run starts, in the setup's
    /// coordinates, when not along its +Z: a program read back, whose first
    /// moves turn the machine from the setup before.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_axis: Option<Vec3>,
    /// A mill-turn run (`crate::turning::mill`): the job it plans, turning
    /// and milling on one stock. The frame is the part's own, the stock
    /// starts as the job's bar, and a law of the joints is told in the
    /// lathe's X, Y, Z and C with the tool on its station.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill_turn: Option<Arc<MillTurnJob>>,
}

/// A direction of the part in the frame of the linear slides, with the work
/// side joints at `rotary`: `Rw Fr v` of (2.4).
fn slide_direction(machine: &PreparedKinematics, rotary: &[f64; 2], v: Vec3) -> Vec3 {
    let declared = machine.declared();
    let f = &declared.part_to_machine;
    let mut d: Vec3 = std::array::from_fn(|i| v[0] * f.x[i] + v[1] * f.y[i] + v[2] * f.z[i]);
    for (k, j) in declared.joints.iter().enumerate().rev() {
        if j.side == Side::Work {
            let n = length(j.axis);
            d = rotate(j.axis.map(|c| c / n), rotary[k], d);
        }
    }
    d
}
/// The linear joints as a rigid image of a setup's coordinates while the
/// rotary joints stand still (6.4).
fn slides(
    machine: &PreparedKinematics,
    rotary: &[f64; 2],
    frame: &WorkFrame,
    gauge_mm: f64,
) -> WorkFrame {
    WorkFrame {
        origin_mm: machine.linear(frame.origin_mm, rotary, gauge_mm),
        x: slide_direction(machine, rotary, frame.x),
        y: slide_direction(machine, rotary, frame.y),
        z: slide_direction(machine, rotary, frame.z),
    }
}
/// Rotary values in the machine's words, for a person: "A 30.000°, C 45.000°".
pub(crate) fn angles(kinematics: &Kinematics, rotary: &[f64; 2]) -> String {
    kinematics
        .joints
        .iter()
        .zip(rotary)
        .map(|(j, v)| format!("{} {:.3}°", j.word, v.to_degrees()))
        .collect::<Vec<_>>()
        .join(", ")
}
/// The first linear joint outside its travel, and where it would be.
fn outside(q: Vec3, travel: [Vec3; 2]) -> Option<String> {
    (0..3).find_map(|k| {
        (q[k] < travel[0][k] - GUARD_MM || q[k] > travel[1][k] + GUARD_MM).then(|| {
            format!(
                "machine {} at {:.3} mm, outside its travel {} to {} mm",
                ["X", "Y", "Z"][k],
                q[k],
                travel[0][k],
                travel[1][k]
            )
        })
    })
}
fn rotary_in_travel(kinematics: &Kinematics, rotary: &[f64; 2]) -> Result<(), String> {
    for (j, v) in kinematics.joints.iter().zip(rotary) {
        if let Some([low, high]) = j.travel_rad
            && !(low - GUARD_MM..=high + GUARD_MM).contains(v)
        {
            return Err(format!(
                "{} at {:.3}° is outside its travel {:.3}° to {:.3}°",
                j.word,
                v.to_degrees(),
                low.to_degrees(),
                high.to_degrees()
            ));
        }
    }
    Ok(())
}

impl RotaryMachine {
    /// Every linear joint inside its travel throughout `motion` (2.7), else
    /// a refusal naming the axis. A planned turn of the tool axis names no
    /// joint yet: it is checked as lowered.
    fn check_travel(
        &self,
        frame: &WorkFrame,
        tool: &ToolAssembly,
        motion: &Motion,
        tolerance_mm: f64,
    ) -> Result<(), String> {
        let machine = self.kinematics.prepare()?;
        let gauge = tool.gauge_length_mm;
        let travel = [self.min_mm, self.max_mm];
        let refuse = |what: String, rotary: &[f64; 2]| {
            Err(format!(
                "motion {} of operation {}: with {} tool {} needs {what}: move the part on the machine, or the setup's start or the operation, so the machine reaches it",
                motion.id,
                motion.operation,
                angles(&self.kinematics, rotary),
                tool.id
            ))
        };
        let joints = |tip: Vec3, rotary: &[f64; 2]| machine.linear(tip, rotary, gauge);
        let ends = [motion.curve.start(), motion.curve.end()].map(|p| frame.to_design(p));
        // The joints the machine stands at: the setup's, or those an arc of a
        // program read back states.
        let standing = match motion.axis {
            AxisLaw::Fixed => Some(self.rotary_rad),
            AxisLaw::Joints { from_rad, to_rad }
                if from_rad == to_rad && !matches!(motion.curve, Curve::Line { .. }) =>
            {
                rotary_in_travel(&self.kinematics, &from_rad)
                    .map_err(|e| format!("motion {}: {e}", motion.id))?;
                Some(from_rad)
            }
            _ => None,
        };
        if let Some(held) = standing {
            // A position on a limit is inside; the joints here are computed,
            // so it may come out a rounding beyond it.
            let box_mm = Travel::tip(
                self.min_mm.map(|v| v - GUARD_MM),
                self.max_mm.map(|v| v + GUARD_MM),
            );
            let found = curve_calibrated(
                &slides(&machine, &held, frame, gauge),
                &box_mm,
                &Calibration::NONE,
                &motion.curve.prepare(tolerance_mm)?,
                ArcGap::Planned,
            )?;
            return match found {
                None => Ok(()),
                Some(f) => refuse(
                    outside(f.machine_mm, travel).unwrap_or_else(|| {
                        format!("machine {} beyond its travel", ["X", "Y", "Z"][f.axis])
                    }),
                    &held,
                ),
            };
        }
        match motion.axis {
            AxisLaw::Fixed | AxisLaw::Turn { .. } => Ok(()),
            AxisLaw::Joints { from_rad, to_rad } | AxisLaw::TipLine { from_rad, to_rad } => {
                for (tip, rotary) in ends.into_iter().zip([from_rad, to_rad]) {
                    rotary_in_travel(&self.kinematics, &rotary)
                        .map_err(|e| format!("motion {}: {e}", motion.id))?;
                    if let Some(what) = outside(joints(tip, &rotary), travel) {
                        return refuse(what, &rotary);
                    }
                }
                if matches!(motion.axis, AxisLaw::Joints { .. }) {
                    // Each joint runs straight between two values inside.
                    return Ok(());
                }
                // The tip runs its line, so the linear joints do not: a
                // stretch is inside when its middle is, by more than the
                // joints can move in half of it (4.1).
                let poses = [0, 1].map(|k| Pose {
                    tip: ends[k],
                    axis: machine.axis(&[from_rad, to_rad][k]),
                });
                let speed =
                    machine.linear_speed_bound(&poses[0], &poses[1], [&from_rad, &to_rad], gauge);
                let mut stack = vec![(0., 1.)];
                let mut stretches = 0;
                while let Some((a, b)) = stack.pop() {
                    let s: f64 = (a + b) / 2.;
                    stretches += 1;
                    let rotary: [f64; 2] =
                        std::array::from_fn(|k| from_rad[k] + s * (to_rad[k] - from_rad[k]));
                    let q = joints(along(ends[0], sub(ends[1], ends[0]), s), &rotary);
                    if let Some(what) = outside(q, travel) {
                        return refuse(what, &rotary);
                    }
                    let slack = speed * (b - a) / 2.;
                    let inside = (0..3)
                        .all(|k| q[k] - slack >= travel[0][k] && q[k] + slack <= travel[1][k]);
                    // Within a millionth of a millimetre of a pose that is
                    // inside: on the limit, which is inside.
                    if !inside && slack > 1e-6 {
                        if stretches > 100_000 {
                            return refuse(
                                "a linear axis to run along its travel limit, where it is not shown to stay inside"
                                    .into(),
                                &rotary,
                            );
                        }
                        stack.extend([(s, b), (a, s)]);
                    }
                }
                Ok(())
            }
        }
    }
}

impl IndexedSetup {
    /// The kinematics a law of the joints is told in for `tool`, and the
    /// gauge length it counts the tool by. None: the setup has no machine.
    fn joints_of(
        &self,
        tool: &str,
        gauge_length_mm: f64,
    ) -> Result<Option<(PreparedKinematics, f64)>, String> {
        if let Some(job) = &self.mill_turn {
            return Ok(Some((job.tool_kinematics(tool)?, 0.)));
        }
        self.machine
            .as_ref()
            .map(|m| Ok((m.kinematics.prepare()?, gauge_length_mm)))
            .transpose()
    }
    /// Whether a rapid along a standing tool runs a straight line on the
    /// setup's machine, the tool along `axis` (setup coordinates): its rapids
    /// are lines, or only one linear axis moves whichever way the rotary
    /// joints point the tool there. A model that does not say moves each axis
    /// at its own rate, as for the index moves. A setup without a machine has
    /// no joints to say anything of.
    pub(crate) fn runs_straight(&self, axis: Vec3) -> bool {
        let Some(m) = &self.machine else {
            return true;
        };
        if m.model
            .as_ref()
            .is_some_and(|b| b.rapid_mode == RapidMode::Linear)
        {
            return true;
        }
        let Ok(machine) = m.kinematics.prepare() else {
            return false;
        };
        let f = &self.frame;
        let out = std::array::from_fn(|k| axis[0] * f.x[k] + axis[1] * f.y[k] + axis[2] * f.z[k]);
        machine.solve_axis(out, m.rotary_rad).is_ok_and(|ways| {
            !ways.is_empty()
                && ways.iter().all(|way| {
                    let moved = slide_direction(&machine, &way.rotary_rad, out);
                    moved.iter().filter(|v| v.abs() > SAME_AXIS_RAD).count() == 1
                })
        })
    }
    /// Whether the setup's machine holds the tool aslant of its linear axes (a
    /// head that swivels): a line along the tool is then rounded in more than
    /// one word, and is read back a little off that way.
    pub(crate) fn leans(&self) -> bool {
        self.machine.as_ref().is_some_and(|m| {
            m.kinematics.prepare().is_ok_and(|machine| {
                let way = slide_direction(&machine, &m.rotary_rad, self.frame.z);
                way.iter().filter(|v| v.abs() > SAME_AXIS_RAD).count() > 1
            })
        })
    }
    /// Whether the setup looks at the stock's box aslant, so that the top of
    /// the setup's own box is a corner or an edge of it and no face.
    pub(crate) fn slanted(&self) -> bool {
        stock_axis(self.frame.z).is_none()
    }
    /// Whether the setup's coordinates and grid are the stock's own, so the
    /// stock's height view is the setup's.
    pub(crate) fn upright(&self, stock: &DexelStockSpec) -> bool {
        self.frame == WorkFrame::identity() && stock.view_spec().is_ok_and(|v| v == self.view)
    }
    pub(crate) fn validate(&self, stock: &DexelStockSpec) -> Result<(), String> {
        self.frame.validate()?;
        self.view.grid()?;
        if self.mill_turn.is_some()
            && (!self.upright(stock)
                || self.stock_before.is_some()
                || self.machine.is_some()
                || self.next.is_some()
                || self.start_axis.is_some())
        {
            return Err("a mill-turn run is in the part's own coordinates, from its job's bar on its job's lathe: it states no other frame, stock, machine or next setup".into());
        }
        if let Some(a) = self.start_axis {
            let square = dot(a, a);
            if !square.is_finite() || (square - 1.).abs() > 1e-9 {
                return Err("start_axis must be a unit vector".into());
            }
        }
        if let Some(p) = corners(stock.min_mm, stock.max_mm)
            .map(|c| into_setup(&self.frame, c))
            .into_iter()
            .find(|p| {
                (0..3).any(|k| {
                    p[k] < self.view.min_mm[k] - GUARD_MM || p[k] > self.view.max_mm[k] + GUARD_MM
                })
            })
        {
            return Err(format!(
                "the setup's planning grid must cover the whole stock: its corner at {p:?} (setup coordinates) is outside the grid {:?} to {:?}",
                self.view.min_mm, self.view.max_mm
            ));
        }
        let Some(m) = &self.machine else {
            return if self.next.is_some() {
                Err("turning the machine to the next setup needs its rotary kinematics".into())
            } else {
                Ok(())
            };
        };
        let machine = m.kinematics.prepare()?;
        if !point_ok(m.min_mm) || !point_ok(m.max_mm) || (0..3).any(|k| m.min_mm[k] >= m.max_mm[k])
        {
            return Err(
                "a rotary machine needs the finite travel of X, Y and Z, low before high".into(),
            );
        }
        if let Some(word) = m
            .clamps
            .iter()
            .enumerate()
            .find(|(k, w)| {
                m.clamps[..*k].contains(w) || !m.kinematics.joints.iter().any(|j| j.word == **w)
            })
            .map(|(_, w)| w)
        {
            return Err(format!(
                "clamp {word} names no rotary joint of the machine, or names one twice"
            ));
        }
        if m.model
            .as_ref()
            .is_some_and(|b| b.kinematics.as_ref() != Some(&m.kinematics))
        {
            return Err("the machine model's kinematics differ from the setup's: declare the same Kinematics in both".into());
        }
        let points = |rotary: &[f64; 2], frame: &WorkFrame, what: &str| -> Result<(), String> {
            if rotary.iter().any(|v| !v.is_finite()) {
                return Err(format!("{what}: rotary joint values must be finite"));
            }
            rotary_in_travel(&m.kinematics, rotary).map_err(|e| format!("{what}: {e}"))?;
            if crate::kinematics::angle_between(machine.axis(rotary), frame.z) > SAME_AXIS_RAD {
                return Err(format!(
                    "{what}: {} does not point the tool along the setup's +Z",
                    angles(&m.kinematics, rotary)
                ));
            }
            Ok(())
        };
        points(&m.rotary_rad, &self.frame, "setup")?;
        if let Some(n) = &self.next {
            n.frame.validate()?;
            if !valid_id(&n.setup)
                || !point_ok(n.start_mm)
                || n.first_gauge_mm
                    .is_some_and(|g| !(g.is_finite() && g > 0. && g <= 1e6))
            {
                return Err("the next setup needs its id, a finite start and tool length".into());
            }
            let what = format!("next setup {}", n.setup);
            points(&n.rotary_rad, &n.frame, &what)?;
            if !point_ok(n.index_position_mm) {
                return Err(format!("{what}: index_position_mm must be finite"));
            }
            if let Some(e) = outside(n.index_position_mm, [m.min_mm, m.max_mm]) {
                return Err(format!("{what}: index_position_mm puts {e}"));
            }
        }
        Ok(())
    }
    /// The setup's height view of the shared stock (6.1), as the run's
    /// planners and checks read it, at the run's cursor `generation`.
    pub(crate) fn view_of(
        &self,
        stock: &DexelStock,
        generation: u64,
        contact: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Stock, String> {
        let seen = stock.setup_view(&self.view, &self.frame, cancel)?;
        // The view claims no history: material may hang over an empty place
        // that an earlier setup cut from another side. Its cells hold that
        // material too, so what the setup's own passes empty is known, unless
        // the setup's box leaves some of the stock out of sight.
        let snapshot = StockSnapshot {
            spec: self.view.clone(),
            generation,
            cells: seen.cells().to_vec(),
        };
        let mut view = if self.sees_all(stock) {
            let mut view = Stock::holding(snapshot)?;
            // Nor does it claim what is not told: earlier setups' passes that
            // were made looking the same way are carried with the stock.
            if let Some(passes) = stock.known_in(&self.frame) {
                view.know_emptied(&passes.clearance_state());
            }
            view
        } else {
            Stock::from_snapshot(snapshot)?
        };
        if contact {
            view.enable_contact_queries(cancel)?;
        }
        Ok(view)
    }
    /// Whether the setup's box holds the whole stock's in plan (what stands
    /// over its top is refused when the view is made).
    fn sees_all(&self, stock: &DexelStock) -> bool {
        const SLACK_MM: f64 = 1e-9;
        let spec = stock.spec();
        corners(spec.min_mm, spec.max_mm).into_iter().all(|c| {
            let p = into_setup(&self.frame, c);
            (0..2).all(|k| {
                p[k] >= self.view.min_mm[k] - SLACK_MM && p[k] <= self.view.max_mm[k] + SLACK_MM
            })
        })
    }
    /// A second view of the same material beside the one the run holds: each
    /// is an upper bound, so the lower of the two is. What the setup's own
    /// passes emptied stays known.
    pub(crate) fn view_refreshed(
        &self,
        held: &Stock,
        stock: &DexelStock,
        cancel: &impl CancelSignal,
    ) -> Result<Stock, String> {
        let seen = stock.setup_view(&self.view, &self.frame, cancel)?;
        if seen.cells().len() != held.cells().len() {
            return Err("the setup's view does not match its grid".into());
        }
        let cells = held
            .cells()
            .iter()
            .zip(seen.cells())
            .map(|(a, b)| {
                let upper_mm = a.upper_mm.min(b.upper_mm);
                crate::stock::HeightBounds {
                    lower_mm: a.lower_mm.max(b.lower_mm).min(upper_mm),
                    upper_mm,
                }
            })
            .collect();
        let mut view = held.known_better(cells)?;
        if held.contact_index().is_some() {
            view.enable_contact_queries(cancel)?;
        }
        Ok(view)
    }
    pub(crate) fn check_travel(
        &self,
        tool: &ToolAssembly,
        motion: &Motion,
        tolerance_mm: f64,
    ) -> Result<(), String> {
        match &self.machine {
            Some(m) => m.check_travel(&self.frame, tool, motion, tolerance_mm),
            None => Ok(()),
        }
    }
    /// Whether the linear axes have the travel for these planned moves of a
    /// turning tool, one after the other from the setup's own angles. It
    /// chooses between ways to plan them, and proves none: the moves are held to the
    /// travel as they were lowered (`check_travel`). So a way the joints cannot take
    /// is no worse than another here, and the post names the place.
    pub(crate) fn has_travel_for(
        &self,
        tool: &ToolAssembly,
        moves: &[Motion],
        cancel: &impl CancelSignal,
    ) -> bool {
        let Some(m) = &self.machine else {
            return true;
        };
        let Ok(machine) = m.kinematics.prepare() else {
            return true;
        };
        // Neither changes where the joints go; coarse, for few blocks.
        let limits = RotaryLimits {
            max_feed_mm_min: 1000.,
            rapid_feed_mm_min: None,
            max_axis_feed_mm_min: None,
            max_normal_accel_mm_s2: None,
        };
        let options = LoweringOptions {
            law: BlockLaw::Joints,
            tip_tolerance_mm: 0.05,
            axis_tolerance_rad: 1e-3,
            pole_limit_rad: 0.,
            reposition_rate_share: 1.,
        };
        let gauge = tool.gauge_length_mm;
        lower(
            moves,
            &self.frame,
            &machine,
            gauge,
            m.rotary_rad,
            &limits,
            &options,
            cancel,
        )
        .map_or(true, |blocks| {
            blocks
                .iter()
                .flat_map(|b| b.joints)
                .all(|j| outside(j.linear_mm, [m.min_mm, m.max_mm]).is_none())
        })
    }
    /// Where the table that carries the part turns about the setup's Z, in the
    /// setup's coordinates: there it turns under a tool that stands still. None
    /// on a machine without such a table, or tilted.
    pub(crate) fn table_axis(&self) -> Option<[f64; 2]> {
        let kinematics = &self.machine.as_ref()?.kinematics;
        // The work side's joints come first, from the base to the workpiece.
        let joint = (kinematics.joints.iter()).rfind(|j| j.side == Side::Work)?;
        let part = &kinematics.part_to_machine;
        let way = direction_into_setup(&self.frame, direction_into_setup(part, joint.axis));
        let at = into_setup(&self.frame, into_setup(part, joint.point_mm));
        let aside = metallic::hypot(way[0], way[1]);
        (aside <= SAME_AXIS_RAD * length(way)).then_some([at[0], at[1]])
    }
    /// Down along the tool from `end`: the first point at which every linear
    /// axis that is out of its travel at `end` is back where it is at
    /// `start`. None where there is no such point.
    pub(crate) fn corner_within(
        &self,
        tool: &ToolAssembly,
        start: Vec3,
        end: Vec3,
    ) -> Result<Option<Vec3>, String> {
        let Some(m) = &self.machine else {
            return Ok(None);
        };
        let machine = m.kinematics.prepare()?;
        let joints =
            |p: Vec3| machine.linear(self.frame.to_design(p), &m.rotary_rad, tool.gauge_length_mm);
        let (here, there) = (joints(start), joints(end));
        let up = slide_direction(&machine, &m.rotary_rad, self.frame.z);
        let mut down: f64 = 0.;
        for k in 0..3 {
            if (m.min_mm[k] - GUARD_MM..=m.max_mm[k] + GUARD_MM).contains(&there[k]) {
                continue;
            }
            let way = (there[k] - here[k]) / up[k];
            // (Not a number, or no way at all, where the axis stands still
            // along the tool.)
            if !(way.is_finite() && way > 0.) {
                return Ok(None);
            }
            down = down.max(way);
        }
        Ok(Some([end[0], end[1], end[2] - down]))
    }
    /// The moves that turn the machine to the next setup (6.2), each proven
    /// to touch neither the stock nor, where the machine's bodies are
    /// declared, any of them; none when no setup follows on this machine.
    /// `position`: the tip of `tool`, in the setup's coordinates.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn index_steps(
        &self,
        operation: &str,
        tool: &PreparedAssembly,
        position: Vec3,
        first_id: u64,
        stock: &DexelStock,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<IndexStep>, String> {
        let (Some(machine), Some(next)) = (&self.machine, &self.next) else {
            return Ok(vec![]);
        };
        let prepared = machine.kinematics.prepare()?;
        let (from, to) = (machine.rotary_rad, next.rotary_rad);
        // A control that moves its axes each at its own rate in a rapid
        // takes two rotary joints through angles no line describes: they
        // then turn one after the other, and the path is certain. So also
        // where the machine's model does not say.
        let together = machine
            .model
            .as_ref()
            .is_some_and(|m| m.rapid_mode == RapidMode::Linear);
        let one = |k: usize| {
            let mut middle = from;
            middle[k] = to[k];
            vec![from, middle, to]
        };
        let paths = if from == to {
            vec![vec![from]]
        } else if from[0] != to[0] && from[1] != to[1] && !together {
            vec![one(0), one(1)]
        } else {
            vec![vec![from, to]]
        };
        let mut refusal = None;
        for path in paths {
            let made = self.index_path(
                (operation, tool, position, first_id),
                (machine, &prepared, next),
                &path,
                stock,
                options,
                cancel,
            );
            match made {
                Ok(steps) => return Ok(steps),
                Err(e) if cancel.is_cancelled() => return Err(e),
                Err(e) => {
                    refusal.get_or_insert(e);
                }
            }
        }
        Err(refusal.unwrap_or_else(|| "the index move has no path".into()))
    }
    fn index_path(
        &self,
        (operation, tool, position, first_id): (&str, &PreparedAssembly, Vec3, u64),
        (machine, prepared, next): (&RotaryMachine, &PreparedKinematics, &NextSetup),
        path: &[[f64; 2]],
        stock: &DexelStock,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<IndexStep>, String> {
        let gauge = tool.definition().gauge_length_mm;
        let (from, to) = (machine.rotary_rad, next.rotary_rad);
        let clear_of = next.index_position_mm;
        let tip_at = |rotary: [f64; 2]| {
            let joints = Joints {
                linear_mm: clear_of,
                rotary_rad: rotary,
            };
            into_setup(&self.frame, prepared.forward(&joints, gauge).tip)
        };
        // Each move: what it is, where the tip ends, and the rotary joints
        // over it (none: the setup's own, the tool along its +Z).
        type Leg = (String, Vec3, Option<[[f64; 2]; 2]>);
        let mut legs: Vec<Leg> = vec![];
        // Out along the tool first, then across.
        let q = prepared.linear(self.frame.to_design(position), &from, gauge);
        let up = dot(
            sub(clear_of, q),
            slide_direction(prepared, &from, self.frame.z),
        );
        let mut over = tip_at(from);
        if up > MIN_LINE_MM {
            let raised = [position[0], position[1], position[2] + up];
            over[2] = raised[2];
            legs.push(("the retract".into(), raised, None));
        }
        legs.push(("the move to the index position".into(), over, None));
        for pair in path.windows(2) {
            legs.push((
                format!(
                    "turning from {} to {}",
                    angles(&machine.kinematics, &pair[0]),
                    angles(&machine.kinematics, &pair[1])
                ),
                tip_at(pair[1]),
                Some([pair[0], pair[1]]),
            ));
        }
        // To the next setup's start: across, then in along its tool axis.
        let lift = next.first_gauge_mm.map_or(0., |g| g - gauge);
        let arrive = next
            .frame
            .to_design(along(next.start_mm, [0., 0., 1.], lift));
        let q = prepared.linear(arrive, &to, gauge);
        let down = dot(
            sub(clear_of, q),
            slide_direction(prepared, &to, next.frame.z),
        );
        let held = Some([to, to]);
        if down > MIN_LINE_MM {
            let above = along(arrive, next.frame.z, down);
            legs.push((
                "the move over the next setup's start".into(),
                into_setup(&self.frame, above),
                held,
            ));
        }
        legs.push((
            "the approach to the next setup's start".into(),
            into_setup(&self.frame, arrive),
            held,
        ));

        let turning: Vec<&String> = machine
            .kinematics
            .joints
            .iter()
            .enumerate()
            .filter(|(k, j)| from[*k] != to[*k] && machine.clamps.contains(&j.word))
            .map(|(_, j)| &j.word)
            .collect();
        let brakes = |on: bool| {
            IndexStep::Events(
                turning
                    .iter()
                    .map(|word| Event::RotaryClamp {
                        joint: (*word).clone(),
                        on,
                    })
                    .collect(),
            )
        };
        let (mut start, mut id) = (position, first_id);
        let mut steps = vec![];
        let mut released = false;
        for (what, end, rotary) in legs {
            let turns = rotary.is_some_and(|[a, b]| a != b);
            if !turns && length(sub(end, start)) <= MIN_LINE_MM {
                continue;
            }
            if turns != released && !turning.is_empty() {
                steps.push(brakes(!turns));
                released = turns;
            }
            let motion = Motion {
                id,
                operation: operation.into(),
                tool: tool.definition().id.clone(),
                kind: MoveKind::Rapid,
                curve: Curve::Line { start, end },
                feed_mm_min: None,
                axis: rotary.map_or(AxisLaw::Fixed, |[from_rad, to_rad]| AxisLaw::Joints {
                    from_rad,
                    to_rad,
                }),
            };
            self.prove_index_move(&motion, tool, machine, prepared, stock, options, cancel)
                .map_err(|e| {
                    if cancel.is_cancelled() {
                        e
                    } else {
                        format!("index move to setup {}: {what}: {e}", next.setup)
                    }
                })?;
            steps.push(IndexStep::Move {
                what,
                motion: Box::new(motion),
            });
            start = end;
            id = id.checked_add(1).ok_or("motion ID overflow")?;
        }
        if released {
            steps.push(brakes(true));
        }
        Ok(steps)
    }
    /// The tool against the stock in the part's coordinates, where the stock
    /// turning past the tool is the tool moving round the stock, and every
    /// declared body of the machine against the others, the fixtures and the
    /// stock.
    #[allow(clippy::too_many_arguments)]
    fn prove_index_move(
        &self,
        motion: &Motion,
        tool: &PreparedAssembly,
        machine: &RotaryMachine,
        prepared: &PreparedKinematics,
        stock: &DexelStock,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        const FIX: &str = "state an index_position_mm farther from the part and what holds it, end the setup higher above the stock, or start the next one higher";
        let gauge = tool.definition().gauge_length_mm;
        machine.check_travel(&self.frame, tool.definition(), motion, options.tolerance_mm)?;
        let pose = PoseMove::of(
            motion,
            &self.frame,
            options.tolerance_mm,
            Some((prepared, gauge)),
        )?;
        if !stock.proves_clear_pose(tool, &pose, options, cancel)? {
            return Err(format!(
                "tool {} may touch the stock on the way: {FIX}",
                tool.definition().id
            ));
        }
        let Some(model) = &machine.model else {
            return Ok(());
        };
        let rotary = match motion.axis {
            AxisLaw::Joints { from_rad, to_rad } => [from_rad, to_rad],
            _ => [machine.rotary_rad; 2],
        };
        let [a, b] = [
            (motion.curve.start(), rotary[0]),
            (motion.curve.end(), rotary[1]),
        ]
        .map(|(tip, rotary_rad)| Joints {
            linear_mm: prepared.linear(self.frame.to_design(tip), &rotary_rad, gauge),
            rotary_rad,
        });
        let report = model.check_joint_move(&a, &b, gauge, tool, Some(stock), false, cancel)?;
        if let Some(c) = report.contact {
            return Err(format!(
                "{} and {} may touch at {}: {FIX}",
                c.first,
                c.second,
                angles(&machine.kinematics, &c.rotary_rad)
            ));
        }
        if let Some(why) = report.uncertain {
            return Err(format!("not shown clear of the machine ({why}): {FIX}"));
        }
        Ok(())
    }
}

/// One step of the way to the next setup.
pub(crate) enum IndexStep {
    Move { what: String, motion: Box<Motion> },
    Events(Vec<Event>),
}

/// The tool's motion in the stock's coordinates.
pub(crate) fn stock_pose(
    setup: Option<&IndexedSetup>,
    tool: &ToolAssembly,
    motion: &Motion,
    tolerance_mm: f64,
) -> Result<PoseMove, String> {
    // Only a law of the joints needs the machine.
    let machine = match (motion.axis, setup) {
        (AxisLaw::TipLine { .. } | AxisLaw::Joints { .. }, Some(s)) => {
            s.joints_of(&tool.id, tool.gauge_length_mm)?
        }
        _ => None,
    };
    let plain = WorkFrame::identity();
    PoseMove::of(
        motion,
        setup.map_or(&plain, |s| &s.frame),
        tolerance_mm,
        machine.as_ref().map(|(m, gauge)| (m, *gauge)),
    )
}
/// The tool's motion in the setup's own coordinates.
pub(crate) fn setup_pose(
    setup: Option<&IndexedSetup>,
    tool: &ToolAssembly,
    motion: &Motion,
    tolerance_mm: f64,
) -> Result<PoseMove, String> {
    let pose = stock_pose(setup, tool, motion, tolerance_mm)?;
    match setup {
        Some(s) if s.frame != WorkFrame::identity() => pose.placed(&inverse(&s.frame)),
        _ => Ok(pose),
    }
}
/// The frame that places the part in the setup's coordinates.
pub(crate) fn inverse(frame: &WorkFrame) -> WorkFrame {
    let row = |k: usize| [frame.x[k], frame.y[k], frame.z[k]];
    WorkFrame {
        origin_mm: into_setup(frame, [0.; 3]),
        x: row(0),
        y: row(1),
        z: row(2),
    }
}
/// The tool axis at the two ends of a move, in the setup's coordinates.
pub(crate) fn axis_ends(
    setup: Option<&IndexedSetup>,
    motion: &Motion,
) -> Result<[Vec3; 2], String> {
    match motion.axis {
        AxisLaw::Fixed => Ok([[0., 0., 1.]; 2]),
        AxisLaw::Turn {
            start,
            about,
            angle_rad,
        } => Ok([start, rotate(about, angle_rad, start)]),
        AxisLaw::TipLine { from_rad, to_rad } | AxisLaw::Joints { from_rad, to_rad } => {
            let of = match setup {
                Some(s) => s.joints_of(&motion.tool, 0.)?.map(|(m, _)| (&s.frame, m)),
                None => None,
            };
            let (frame, machine) = of.ok_or_else(|| {
                format!(
                    "motion {}: a move of the rotary joints needs the setup's machine kinematics",
                    motion.id
                )
            })?;
            Ok([from_rad, to_rad].map(|r| direction_into_setup(frame, machine.axis(&r))))
        }
    }
}
/// Whether two tool axes are one, up to the solution of a machine's joints.
pub(crate) fn same_axis(a: Vec3, b: Vec3) -> bool {
    crate::kinematics::angle_between(a, b) <= SAME_AXIS_RAD
}

/// `motion` in stock coordinates and the stock axis its tool is along, when
/// every axis of `frame` is a stock axis exactly: a curve stays a line, arc
/// or helix of a principal plane then, and the signed-axis kernel sweeps it.
pub(crate) fn on_stock_axes(motion: &Motion, frame: &WorkFrame) -> Option<(Motion, Axis)> {
    let axes = [
        stock_axis(frame.x)?,
        stock_axis(frame.y)?,
        stock_axis(frame.z)?,
    ];
    let axis = match axes[2] {
        (0, s) if s > 0. => Axis::PosX,
        (0, _) => Axis::NegX,
        (1, s) if s > 0. => Axis::PosY,
        (1, _) => Axis::NegY,
        (_, s) if s > 0. => Axis::PosZ,
        _ => Axis::NegZ,
    };
    let place = |p: Vec3| frame.to_design(p);
    // The plane square to where its normal goes. A right-handed turn about
    // the normal stays one, so against a negative stock axis its sign flips.
    let turned = |plane: Plane, sweep_rad: f64| {
        let (k, sign) = axes[plane.axes()[2]];
        ([Plane::Yz, Plane::Xz, Plane::Xy][k], sign * sweep_rad)
    };
    let curve = match motion.curve {
        Curve::Line { start, end } => Curve::Line {
            start: place(start),
            end: place(end),
        },
        Curve::Arc {
            start,
            end,
            center,
            plane,
            sweep_rad,
        } => {
            let (plane, sweep_rad) = turned(plane, sweep_rad);
            Curve::Arc {
                start: place(start),
                end: place(end),
                center: place(center),
                plane,
                sweep_rad,
            }
        }
        Curve::Helix {
            start,
            end,
            center,
            plane,
            sweep_rad,
        } => {
            let (plane, sweep_rad) = turned(plane, sweep_rad);
            Curve::Helix {
                start: place(start),
                end: place(end),
                center: place(center),
                plane,
                sweep_rad,
            }
        }
    };
    Some((
        Motion {
            curve,
            ..motion.clone()
        },
        axis,
    ))
}

/// The stock change of `fraction` of `motion` (6.1): by the signed-axis
/// kernel where the tool stands along a stock axis, by the general one
/// otherwise.
pub(crate) fn sweep(
    setup: Option<&IndexedSetup>,
    stock: &DexelStock,
    tool: &PreparedAssembly,
    motion: &Motion,
    fraction: f64,
    options: SweepOptions,
    cancel: &impl CancelSignal,
) -> Result<DexelDelta, String> {
    if motion.axis.is_fixed() {
        let plain = WorkFrame::identity();
        let frame = setup.map_or(&plain, |s| &s.frame);
        if *frame == plain {
            return stock.preview_sweep(tool, motion, fraction, options, cancel);
        }
        if let Some((placed, axis)) = on_stock_axes(motion, frame) {
            // An arc round the tool's own direction keeps its height: its
            // chords are as long as the chord error allows.
            let level = matches!(
                motion.curve,
                Curve::Arc {
                    plane: Plane::Xy,
                    ..
                }
            );
            let options = SweepOptions {
                max_tip_step_mm: if level { 10. } else { options.max_tip_step_mm },
                ..options
            };
            return stock.preview_sweep_axis(tool, &placed, fraction, axis, options, cancel);
        }
    }
    let pose = stock_pose(setup, tool.definition(), motion, options.tolerance_mm)?;
    stock.preview_sweep_pose(tool, motion, &pose, fraction, options, cancel)
}

/// What the setup's own cuts along the tool axis have emptied. A stock that
/// was cut from other sides is no height field, so "nothing above an empty
/// place" does not hold; these two facts do:
///
/// - a tool that goes where its own cut along the same line already took it
///   touches nothing: the cut removed what the cutting part met, the rest of
///   the assembly was proven clear, and stock is only ever lost. From where
///   a cut left it, it goes straight up into nothing but what stands above it
///   there, which the setup's height view or the rays decide;
/// - a flat cutter of radius `R` fed along its axis from tip height `d` to
///   `c` leaves the cylinder of radius `R` from `c` to `d` plus its cutting
///   length empty, and a bar inside that cylinder touches nothing.
///
/// The positions of a program read back went through the machine's joints and
/// back, so two lines within `GUARD_MM` of one another are one line here. A
/// program whose rotary words round the tool's direction runs its holes off
/// the setup's Z by that much: the first fact holds for them along the last
/// line cut.
#[derive(Clone, Debug, Default)]
pub(crate) struct Bored {
    /// Tip heights reached by cuts of one tool along lines of the setup's Z,
    /// each with its place, by the cell of `CELL_MM` that place is in.
    cuts: HashMap<(String, [i64; 2]), Vec<Bore>>,
    /// The last straight cut with the machine standing.
    line: Option<Retrace>,
    /// The bore the oriented-spindle shifts of the moment are in.
    shift: Option<(String, [f64; 2])>,
    /// The tool and its tip where the last move ended, when that was a cut
    /// with the tool along the setup's Z.
    stands: Option<(String, Vec3)>,
}
#[derive(Clone, Copy, Debug)]
struct Bore {
    xy: [f64; 2],
    /// The lowest and the highest tip.
    heights: [f64; 2],
}
#[derive(Clone, Debug)]
struct Retrace {
    tool: String,
    /// The law it was cut under: the same rotary joints throughout.
    axis: AxisLaw,
    ends: [Vec3; 2],
}
impl Retrace {
    /// How far along the line from its first end a point is, and how far
    /// from the line.
    fn place(&self, p: Vec3) -> [f64; 2] {
        let run = sub(self.ends[1], self.ends[0]);
        let u = run.map(|v| v / length(run));
        let from = sub(p, self.ends[0]);
        let t = dot(from, u);
        [t, length(along(from, u, -t))]
    }
    fn holds(&self, motion: &Motion) -> bool {
        self.tool == motion.tool && self.axis == motion.axis
    }
}
/// The side of the cells bores are kept by.
const CELL_MM: f64 = 1e-3;
impl Bored {
    /// The cells a place may have been kept under: more than one only within
    /// `GUARD_MM` of a cell's edge.
    fn cells(p: Vec3) -> Vec<[i64; 2]> {
        let cell = |v: f64| (v / CELL_MM).floor() as i64;
        let near = |v: f64| {
            let (a, b) = (cell(v - GUARD_MM), cell(v + GUARD_MM));
            if a == b { vec![a] } else { vec![a, b] }
        };
        let ys = near(p[1]);
        near(p[0])
            .into_iter()
            .flat_map(|x| ys.iter().map(move |y| [x, *y]))
            .collect()
    }
    fn at(bore: &Bore, p: Vec3) -> bool {
        (0..2).all(|k| (bore.xy[k] - p[k]).abs() <= GUARD_MM)
    }
    fn held(&self, tool: &str, p: Vec3) -> Option<[f64; 2]> {
        Self::cells(p).into_iter().find_map(|cell| {
            self.cuts
                .get(&(tool.to_string(), cell))?
                .iter()
                .find(|bore| Self::at(bore, p))
                .map(|bore| bore.heights)
        })
    }
    fn axial(motion: &Motion) -> Option<[Vec3; 2]> {
        match motion.curve {
            Curve::Line { start, end }
                if motion.axis.is_fixed()
                    && (0..2).all(|k| (start[k] - end[k]).abs() <= GUARD_MM) =>
            {
                Some([start, end])
            }
            _ => None,
        }
    }
    /// The ends of a straight move with the machine standing.
    fn standing(motion: &Motion) -> Option<[Vec3; 2]> {
        let still = match motion.axis {
            AxisLaw::Fixed => true,
            AxisLaw::Joints { from_rad, to_rad } => from_rad == to_rad,
            AxisLaw::Turn { .. } | AxisLaw::TipLine { .. } => false,
        };
        match motion.curve {
            Curve::Line { start, end } if still && length(sub(end, start)) > MIN_LINE_MM => {
                Some([start, end])
            }
            _ => None,
        }
    }
    /// The bore a shift from `start` begins in.
    fn bore(&self, tool: &str, start: Vec3) -> Option<[f64; 2]> {
        match &self.shift {
            Some((t, xy)) => (t == tool).then_some(*xy),
            None => self
                .held(tool, start)
                .is_some_and(|[c, d]| (c..=d).contains(&start[2]))
                .then_some([start[0], start[1]]),
        }
    }
    pub(crate) fn record(&mut self, motion: &Motion) {
        if motion.kind == MoveKind::Shift {
            if self.shift.is_none() {
                self.shift = self
                    .bore(&motion.tool, motion.curve.start())
                    .map(|xy| (motion.tool.clone(), xy));
            }
            return;
        }
        self.shift = None;
        self.stands = None;
        if !motion.kind.cuts() {
            return;
        }
        if motion.axis.is_fixed() {
            self.stands = Some((motion.tool.clone(), motion.curve.end()));
        }
        if let Some([a, b]) = Self::axial(motion) {
            let cut = [a[2].min(b[2]), a[2].max(b[2])];
            let cells = Self::cells(a);
            let known = cells.iter().find(|cell| {
                self.cuts
                    .get(&(motion.tool.clone(), **cell))
                    .is_some_and(|bores| bores.iter().any(|bore| Self::at(bore, a)))
            });
            // A new one is kept in its own cell: every search of a place
            // within `GUARD_MM` of this one looks there too.
            let own = [a[0], a[1]].map(|v| (v / CELL_MM).floor() as i64);
            let cell = *known.unwrap_or(&own);
            let bores = self.cuts.entry((motion.tool.clone(), cell)).or_default();
            match bores.iter_mut().find(|bore| Self::at(bore, a)) {
                Some(bore) => {
                    let held = &mut bore.heights;
                    *held = if cut[0] <= held[1] && held[0] <= cut[1] {
                        [cut[0].min(held[0]), cut[1].max(held[1])]
                    } else {
                        cut
                    };
                }
                None => bores.push(Bore {
                    xy: [a[0], a[1]],
                    heights: cut,
                }),
            }
        }
        if let Some(cut) = Self::standing(motion) {
            self.line = Some(match self.line.take() {
                Some(line) if line.holds(motion) => {
                    Self::joined(&line, cut).unwrap_or(Retrace { ends: cut, ..line })
                }
                _ => Retrace {
                    tool: motion.tool.clone(),
                    axis: motion.axis,
                    ends: cut,
                },
            });
        }
    }
    /// A cut that goes on along the last one, or back into it, and that one.
    fn joined(line: &Retrace, cut: [Vec3; 2]) -> Option<Retrace> {
        let run = length(sub(line.ends[1], line.ends[0]));
        let [a, b] = cut.map(|p| line.place(p));
        let off = a[1].max(b[1]);
        let (low, high) = (a[0].min(b[0]), a[0].max(b[0]));
        if off > GUARD_MM || low > run + GUARD_MM || high < -GUARD_MM {
            return None;
        }
        let mut ends = line.ends;
        for (p, t) in cut.into_iter().zip([a[0], b[0]]) {
            if t < 0. && t == low {
                ends[0] = p;
            } else if t > run && t == high {
                ends[1] = p;
            }
        }
        Some(Retrace {
            ends,
            ..line.clone()
        })
    }
    /// Whether a move back along the last cut is clear. None: it is not on
    /// that line, or none of it is.
    fn retraced(
        &self,
        motion: &Motion,
        prove: &impl Fn(&Motion) -> Result<bool, String>,
    ) -> Result<Option<bool>, String> {
        let (Some(line), Some([start, end])) = (&self.line, Self::standing(motion)) else {
            return Ok(None);
        };
        if !line.holds(motion) {
            return Ok(None);
        }
        let run = length(sub(line.ends[1], line.ends[0]));
        let places = [start, end].map(|p| line.place(p));
        if places.iter().any(|[_, off]| *off > GUARD_MM) {
            return Ok(None);
        }
        let (low, high) = (
            places[0][0].min(places[1][0]),
            places[0][0].max(places[1][0]),
        );
        if low > run || high < 0. {
            return Ok(None);
        }
        // Beyond the cut's own ends the stock's rays decide.
        let outer = |t: f64| if places[0][0] == t { start } else { end };
        for (beyond, from, to) in [
            (-low, line.ends[0], outer(low)),
            (high - run, line.ends[1], outer(high)),
        ] {
            if beyond > MIN_LINE_MM
                && !prove(&Motion {
                    curve: Curve::Line {
                        start: from,
                        end: to,
                    },
                    ..motion.clone()
                })?
            {
                return Ok(Some(false));
            }
        }
        Ok(Some(true))
    }
    /// Whether the whole assembly is shown clear of the stock along
    /// `motion`. `ceiling_mm`: no stock above this height (setup
    /// coordinates). `open`: no stock stands above the assembly with its tip
    /// at a place, by the setup's height view (`Lifts::bounds_clear`).
    /// `prove` shows a move clear from the stock's rays.
    pub(crate) fn clear(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        ceiling_mm: f64,
        tolerance_mm: f64,
        open: impl Fn(Vec3) -> Result<bool, String>,
        prove: impl Fn(&Motion) -> Result<bool, String>,
    ) -> Result<bool, String> {
        if motion.kind == MoveKind::Shift {
            return Ok(self.shift_clear(tool, motion, ceiling_mm, tolerance_mm)? || prove(motion)?);
        }
        let Some([a, b]) = Self::axial(motion) else {
            return Ok(self.retraced(motion, &prove)? == Some(true) || prove(motion)?);
        };
        let (low, high) = (a[2].min(b[2]), a[2].max(b[2]));
        let place = match self.held(&motion.tool, a) {
            Some([c, d]) if c <= low && high <= d => return Ok(true),
            // Along the cut as far as it goes.
            Some([c, d]) if c <= low && low <= d + GUARD_MM => d,
            _ if a[2] <= b[2] && self.stands_at(&motion.tool, a) => a[2],
            _ => return prove(motion),
        };
        // From there up. The place itself is empty, and what the tool enters
        // above it is what stands above it. It may stand on a face it has cut,
        // or level with the stock's own beside it, which the errors of any
        // proof reach into: the rays are asked from clear of those, a few
        // tolerances up, where the tool holds all that it has entered on the
        // way.
        let from = place + 4. * tolerance_mm;
        Ok(open([a[0], a[1], place])?
            || prove(&Motion {
                curve: Curve::Line {
                    start: [a[0], a[1], from],
                    // Never too short to be a line.
                    end: [a[0], a[1], high.max(from + 1e-6)],
                },
                ..motion.clone()
            })?)
    }
    /// Whether the tool's last cut ended with its tip here.
    fn stands_at(&self, tool: &str, p: Vec3) -> bool {
        self.stands
            .as_ref()
            .is_some_and(|(t, at)| t == tool && length(sub(p, *at)) <= GUARD_MM)
    }
    fn shift_clear(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        ceiling_mm: f64,
        tolerance_mm: f64,
    ) -> Result<bool, String> {
        let (start, end) = (motion.curve.start(), motion.curve.end());
        let Some(xy) = self.bore(&motion.tool, start) else {
            return Ok(false);
        };
        let Some([bottom, top]) = self.held(&motion.tool, [xy[0], xy[1], 0.]) else {
            return Ok(false);
        };
        let cutter = tool.cutter().definition();
        let radius = cutter.diameter_mm / 2.;
        // The full radius from the tip up, or the bottom is not a cylinder.
        if tool.cutter().tip_height_at_radius(radius) != Some(0.) || start[2].min(end[2]) < bottom {
            return Ok(false);
        }
        let emptied = top + cutter.cutting_length_mm;
        let offset = [start, end]
            .map(|p| metallic::hypot(p[0] - xy[0], p[1] - xy[1]))
            .into_iter()
            .fold(0., f64::max);
        let guard = crate::verification::path_error(motion, tolerance_mm);
        // The stopped bar is within its neck but for the edge, which points
        // back toward the bore's axis (the motion validator keeps it so).
        let bar = cutter
            .neck
            .as_ref()
            .map_or(cutter.diameter_mm, |n| n.diameter_mm)
            / 2.;
        let (lowest, highest) = (start[2].min(end[2]), start[2].max(end[2]));
        Ok(crate::verification::parts(tool)?.iter().all(|p| {
            let r = if p.kind == crate::verification::ToolPart::Cutter {
                bar
            } else {
                p.radius.max_over(p.min, p.max)
            };
            // A shank or holder that stays above the stock is wider than the
            // bore and touches nothing.
            lowest + p.min >= ceiling_mm + guard
                || r + offset <= radius - guard
                    && (highest + p.max <= emptied || ceiling_mm <= emptied)
        }))
    }
}

/// What a job's setups need chosen before any of them runs.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JobRequest {
    pub stock: DexelStockSpec,
    pub setups: Vec<SetupRequest>,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetupRequest {
    pub id: String,
    pub frame: WorkFrame,
    /// The planning grid; None: the stock's extent as this setup sees it, at
    /// the stock's cell size.
    #[serde(default)]
    pub view: Option<StockSpec>,
    /// Where the setup starts, in its own coordinates.
    pub start_mm: Vec3,
    /// The gauge lengths of the tools it uses.
    pub gauges_mm: Vec<f64>,
    /// The gauge lengths of the tools whose tip is at the start: the one that
    /// arrives there, and the first one used where the change to it leaves
    /// the tip or puts it there. Empty: any of the setup's tools.
    #[serde(default)]
    pub start_gauges_mm: Vec<f64>,
    #[serde(default)]
    pub rotary: Option<RotaryRequest>,
    /// Machine X, Y, Z while the machine turns to this setup.
    #[serde(default)]
    pub index_position_mm: Option<Vec3>,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryRequest {
    pub kinematics: Kinematics,
    pub min_mm: Vec3,
    pub max_mm: Vec3,
    /// The person's own choice of rotary values.
    #[serde(default)]
    pub rotary_rad: Option<[f64; 2]>,
}
#[derive(Clone, Debug, Serialize)]
pub struct SetupChoice {
    pub setup: String,
    pub view: StockSpec,
    pub rotary: Option<RotaryChoice>,
    /// The machine turns to this setup from the one before (the part stays
    /// where it is held).
    pub indexed: bool,
}
/// The rotary values a setup runs at (6.3), and why.
#[derive(Clone, Debug, Serialize)]
pub struct RotaryChoice {
    pub rotary_rad: [f64; 2],
    /// The least time from the setup before, by the declared joint rates.
    pub index_time_s: f64,
    /// The range of machine X, Y, Z over the setup's stock and start.
    pub linear_mm: [Vec3; 2],
    /// That whole range is inside the travel. Otherwise only the setup's
    /// start is, and each move is checked as it is planned.
    pub whole_stock_in_travel: bool,
    /// The turn of the setup's X from machine X, about the tool.
    pub x_turn_rad: f64,
    /// The solutions not taken.
    pub others: Vec<RotaryAlternative>,
}
#[derive(Clone, Debug, Serialize)]
pub struct RotaryAlternative {
    pub rotary_rad: [f64; 2],
    pub index_time_s: f64,
    pub linear_mm: [Vec3; 2],
    pub reason: String,
}

/// The stock's extent in a setup's coordinates.
fn view_box(stock: &DexelStockSpec, frame: &WorkFrame) -> StockSpec {
    let aligned = [frame.x, frame.y, frame.z]
        .into_iter()
        .all(|v| stock_axis(v).is_some());
    let room = if aligned { 0. } else { VIEW_ROOM_MM };
    let all = corners(stock.min_mm, stock.max_mm).map(|c| into_setup(frame, c));
    let extreme = |pick: fn(f64, f64) -> f64, from: f64, room: f64| -> Vec3 {
        std::array::from_fn(|k| all.iter().map(|p| p[k]).fold(from, pick) + room)
    };
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: extreme(f64::min, f64::INFINITY, -room),
        max_mm: extreme(f64::max, f64::NEG_INFINITY, room),
        cell_size_mm: stock.cell_size_mm,
        max_cells: stock.max_rays,
    }
}

/// Choose every setup's planning grid and rotary values, in order (6.3), or
/// refuse the job, naming the setup, before anything moves.
pub fn plan_setups(job: &JobRequest) -> Result<Vec<SetupChoice>, String> {
    job.stock.grid()?;
    let mut out: Vec<SetupChoice> = vec![];
    let mut before: Option<(&SetupRequest, &RotaryRequest, [f64; 2])> = None;
    for setup in &job.setups {
        let named = |e: String| format!("setup {}: {e}", setup.id);
        setup.frame.validate().map_err(named)?;
        if !point_ok(setup.start_mm)
            || setup.gauges_mm.is_empty()
            || (setup.gauges_mm.iter())
                .chain(&setup.start_gauges_mm)
                .any(|g| !g.is_finite() || *g <= 0.)
        {
            return Err(named(
                "it needs a finite start and the gauge lengths of its tools".into(),
            ));
        }
        let view = setup
            .view
            .clone()
            .unwrap_or_else(|| view_box(&job.stock, &setup.frame));
        view.grid().map_err(named)?;
        let mut indexed = false;
        let rotary = match &setup.rotary {
            None => {
                if setup.index_position_mm.is_some() {
                    return Err(named("index_position_mm is where a machine's linear axes stand while its rotary joints turn: state the machine too (Setup.rotary)".into()));
                }
                before = None;
                None
            }
            Some(r) => {
                // The part stays held and the machine turns, or it is
                // another machine or another holding, set up by hand.
                let same = before.filter(|(_, b, _)| b.kinematics == r.kinematics);
                if let Some((previous, _, _)) = same {
                    indexed = true;
                    if setup.index_position_mm.is_none() {
                        return Err(named(format!(
                            "the machine turns to it from setup {}: state index_position_mm, the machine X, Y, Z where the tool is clear of the part, its fixture and the turning table or head",
                            previous.id
                        )));
                    }
                }
                let choice = choose(r, setup, &view, same.map_or([0.; 2], |(_, _, at)| at))
                    .map_err(named)?;
                before = Some((setup, r, choice.rotary_rad));
                Some(choice)
            }
        };
        out.push(SetupChoice {
            setup: setup.id.clone(),
            view,
            rotary,
            indexed,
        });
    }
    Ok(out)
}
fn choose(
    r: &RotaryRequest,
    setup: &SetupRequest,
    view: &StockSpec,
    from: [f64; 2],
) -> Result<RotaryChoice, String> {
    let machine = r.kinematics.prepare()?;
    if !point_ok(r.min_mm) || !point_ok(r.max_mm) || (0..3).any(|k| r.min_mm[k] >= r.max_mm[k]) {
        return Err(
            "a rotary machine needs the finite travel of X, Y and Z, low before high".into(),
        );
    }
    let axis = setup.frame.z;
    let mut found: Vec<[f64; 2]> = vec![];
    for s in machine.reach_axis(axis, from)? {
        if !found.contains(&s.rotary_rad) {
            found.push(s.rotary_rad);
        }
    }
    if found.is_empty() {
        return Err(machine.unreachable(axis));
    }
    if let Some(own) = r.rotary_rad {
        rotary_in_travel(&r.kinematics, &own)?;
        if own.iter().any(|v| !v.is_finite()) || !same_axis(machine.axis(&own), axis) {
            return Err(format!(
                "the stated rotary_deg ({}) does not point the tool along the setup's +Z; {} does",
                angles(&r.kinematics, &own),
                angles(&r.kinematics, &found[0])
            ));
        }
        found.retain(|f| *f != own);
        found.insert(0, own);
    }
    let travel = [r.min_mm, r.max_mm];
    // The linear joints are a rigid image of the tip while the rotary ones
    // stand (6.4), and move with the tool's length along one line: over a box
    // and a range of lengths they are extreme at its corners.
    let range = |rotary: &[f64; 2], points: &[Vec3], gauges: &[f64]| -> [Vec3; 2] {
        let mut out = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        for gauge in gauges {
            for p in points {
                let q = machine.linear(setup.frame.to_design(*p), rotary, *gauge);
                for k in 0..3 {
                    out[0][k] = out[0][k].min(q[k]);
                    out[1][k] = out[1][k].max(q[k]);
                }
            }
        }
        out
    };
    let beyond = |[low, high]: [Vec3; 2]| outside(low, travel).or_else(|| outside(high, travel));
    let room = corners(view.min_mm, view.max_mm);
    let at_start = if setup.start_gauges_mm.is_empty() {
        &setup.gauges_mm
    } else {
        &setup.start_gauges_mm
    };
    struct Candidate {
        rotary: [f64; 2],
        linear: [Vec3; 2],
        whole: Option<String>,
        start: Option<String>,
    }
    let candidates: Vec<Candidate> = found
        .iter()
        .map(|rotary| {
            let over = range(rotary, &room, &setup.gauges_mm);
            let start = range(rotary, &[setup.start_mm], at_start);
            let linear = [
                std::array::from_fn(|k| over[0][k].min(start[0][k])),
                std::array::from_fn(|k| over[1][k].max(start[1][k])),
            ];
            Candidate {
                rotary: *rotary,
                linear,
                whole: beyond(linear),
                start: beyond(start),
            }
        })
        .collect();
    let stated = r.rotary_rad.is_some();
    let taken = if stated {
        candidates[0].start.is_none().then_some(0)
    } else {
        candidates
            .iter()
            .position(|c| c.whole.is_none())
            .or_else(|| candidates.iter().position(|c| c.start.is_none()))
    };
    let Some(taken) = taken else {
        let why: Vec<String> = candidates
            .iter()
            .take(if stated { 1 } else { candidates.len() })
            .map(|c| {
                format!(
                    "with {} its start puts {}",
                    angles(&r.kinematics, &c.rotary),
                    c.start.as_deref().unwrap_or("nothing outside")
                )
            })
            .collect();
        return Err(format!(
            "the machine cannot reach it: {}: move the part on the machine, or the setup's start",
            why.join("; ")
        ));
    };
    let time = |rotary: &[f64; 2]| machine.index_time_s(&from, rotary);
    let others = candidates
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != taken)
        .map(|(_, c)| RotaryAlternative {
            rotary_rad: c.rotary,
            index_time_s: time(&c.rotary),
            linear_mm: c.linear,
            reason: match (&c.start, &c.whole) {
                _ if stated => "another was stated".into(),
                (Some(why), _) => format!("the setup's start puts {why}"),
                (None, Some(why)) if candidates[taken].whole.is_none() => {
                    format!("over the whole stock it puts {why}")
                }
                _ if r.kinematics.prefer.is_some() => {
                    "comes after the preferred joint sign and the shorter index".into()
                }
                _ => "a longer index".into(),
            },
        })
        .collect();
    let c = &candidates[taken];
    // The setup's X as the spindle sees it (6.3).
    let mut x = slide_direction(&machine, &c.rotary, setup.frame.x);
    for (k, j) in r.kinematics.joints.iter().enumerate() {
        if j.side == Side::Head {
            let n = length(j.axis);
            x = rotate(j.axis.map(|v| v / n), -c.rotary[k], x);
        }
    }
    Ok(RotaryChoice {
        rotary_rad: c.rotary,
        index_time_s: time(&c.rotary),
        linear_mm: c.linear,
        whole_stock_in_travel: c.whole.is_none(),
        x_turn_rad: metallic::atan2(x[1], x[0]),
        others,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// A tool that leans by 30 degrees leaves a part on a rotary table by the
    /// machine's Z alone, whatever the table's angle. In a swivelling head it
    /// leaves by X and Z together, sin 30 and cos 30 of the way: a rapid of
    /// each axis at its own rate is no line, unless the head stands upright.
    #[test]
    fn a_rapid_along_the_tool_is_a_line_where_one_axis_makes_it() {
        let setup = |side: &str, joint: Vec3| -> IndexedSetup {
            serde_json::from_value(json!({
                "frame": WorkFrame::identity(),
                "view": {"version": 1, "units": "mm", "min_mm": [0., 0., 0.], "max_mm": [10., 10., 10.],
                    "cell_size_mm": 1., "max_cells": 1000},
                "machine": {
                    "kinematics": {
                        "joints": [{"word": "B", "side": side, "axis": joint, "point_mm": [0., 0., 0.],
                            "travel_rad": [-2., 2.], "max_rate_rad_s": 1.}],
                        "tool_axis": [0., 0., 1.], "part_to_machine": WorkFrame::identity(),
                    },
                    "min_mm": [-200., -200., -200.], "max_mm": [200., 200., 200.], "rotary_rad": [0., 0.],
                },
            }))
            .unwrap()
        };
        let (up, leaning) = ([0., 0., 1.], [0.5, 0., 0.75f64.sqrt()]);
        let table = setup("work", [0., -1., 0.]);
        assert!(table.runs_straight(up) && table.runs_straight(leaning));
        let head = setup("head", [0., 1., 0.]);
        assert!(head.runs_straight(up) && !head.runs_straight(leaning));
        // Where no joint can point it nothing is known of the way.
        assert!(!table.runs_straight([0., 0.5, 0.75f64.sqrt()]));
        let mut by_hand = head;
        by_hand.machine = None;
        assert!(by_hand.runs_straight(leaning));
    }
}
