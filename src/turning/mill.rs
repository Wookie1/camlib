//! Mill-turn (#15; the mathematics is `docs/multi-axis.md`, 9.1, whose
//! equation numbers are cited here): live tools on a lathe whose spindle is
//! also a rotary axis, and turning, in one job on one stock.
//!
//! Coordinates are the part's, which are the lathe's with C at zero: Z along
//! the spindle, the spindle's centre line at x = y = 0, X toward the turret.
//! X is a radius everywhere in the engine; a diameter is a word of a dialect.
//!
//! The machine is [`crate::kinematics`] with one work side joint, C, about the
//! spindle. A live tool stands **radially** (across the spindle, for work on
//! the diameter) or **axially** (along it, for work on the face); each has
//! its own kinematics, which differ in the tool's direction only.
//!
//! Milling operations are the engine's own planar operations, planned in a
//! frame of the part ([`Place`]) and lowered to blocks of the lathe's joints:
//!
//! - on the diameter with C held, the tool's plane is square to the radius;
//! - round the diameter, [`crate::wrap`] and [`crate::rotary`] plan moves
//!   whose tool axis turns about the spindle; each chain of them that is one
//!   straight move of X, Y, Z and C (7.1) becomes one block;
//! - on the face with C held and Y moving, the plan is the program;
//! - on the face by C and X, a line is cut into blocks that keep within the
//!   tolerance of it (3.4), or run by the control's polar mode.
//!
//! The spindle's axis is the singular place of the face: there C turns the
//! work under a cutter that stands still on the axis, which cuts nothing new.
//!
//! One stock: turning keeps its body of revolution, and from the first
//! milling move on the material is that body less what was milled, held on
//! tri-dexel rays. Taking away is the same in any order, so turning may
//! follow milling (`TurnStock::turned_rays`).
//!
//! [`plan`] writes [`MillTurnEvent`]s; [`replay`] runs a list of them, such as
//! a posted program read back, through the same checks from the start; and a
//! streamed run ([`MillTurnJob::manifest`]) plans them the same way and shows
//! every move with the stock it takes.
//!
//! With a [`CrashModel`] every move, index and tool change is also checked on
//! the declared machine: the chuck, its jaws, the tailstock, and the turret
//! with every tool on it, beside the part as it is then.
use super::{
    ops::{TurnOperation, TurnSession, TurningJob},
    stock::TurnStock,
};
use crate::{
    dexel::DexelStock,
    holes::ReamingOperation,
    kinematics::{Joints, Kinematics, PreparedKinematics, RotaryJoint, Side},
    machine::Model,
    motion::{
        AxisLaw, Coolant, Curve, Event, Motion, MoveKind, Plane, PreparedCurve, SpindleDirection,
        Vec3, WorkFrame,
    },
    operation::OperationPlan,
    pocket::Operation,
    stock::{CancelSignal, HeightBounds, Stock, StockSpec, SweepOptions},
    surface::SurfaceMesh,
    tool::ToolAssembly,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, VecDeque},
    f64::consts::{FRAC_PI_2, PI, TAU},
};

mod centre;
mod check;
mod clear;
mod follow;
use check::Checker;
pub(crate) use follow::Follower;

/// Numeric safety: two places nearer than this (mm) are one place, and two
/// angles nearer than this (rad) one angle.
const SAME: f64 = 1e-9;
/// A block of C and X this short (mm) is part of the one beside it: far under
/// what any of them is off by.
const SHORT_BLOCK_MM: f64 = 1e-5;
/// Numeric safety: a line is halved at most this often before it is refused.
const HALVINGS: i32 = 24;

/// How a live tool stands on its turret station.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Station {
    /// Across the spindle: work on the diameter.
    Radial,
    /// Along the spindle: work on the face.
    Axial,
}

/// A driven tool and its place on the turret.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiveTool {
    pub tool: ToolAssembly,
    pub number: u32,
    pub offset: u32,
    pub station: Station,
}

/// The spindle as a rotary axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CAxis {
    /// Whether a positive C turns the work by the right-hand rule about +Z.
    /// Builders differ: it is declared, never assumed.
    pub positive_about_z: bool,
    /// Its limits; none when it turns without end.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub travel_rad: Option<[f64; 2]>,
    pub max_rate_rad_s: f64,
    /// The program works a spindle brake: on for cuts with C held, off
    /// before C moves.
    #[serde(default)]
    pub clamped: bool,
}

/// A mode of the control that takes coordinates of the work and moves C itself:
/// polar (the face's own X and Y) or cylindrical (arc length and Z).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FedMode {
    /// The feed of moves across between cuts: rapids have no stated path in
    /// such a mode.
    pub traverse_feed_mm_min: f64,
}

/// A solid of revolution about the spindle that no tool may enter, such as a
/// tailstock's quill and centre. The spindle turning does not move it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RevolvedBody {
    pub name: String,
    pub sections: Vec<BodySection>,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodySection {
    pub z_mm: [f64; 2],
    /// The radius at each end of `z_mm`.
    pub radius_mm: [f64; 2],
}

/// The lathe as mill-turn needs it. Every value is the machine's own.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LatheAxes {
    pub c: CAxis,
    /// Where the tool's tip may go: X (a radius; below zero is past the
    /// spindle's centre), Y when there is one, and Z.
    pub x_travel_mm: [f64; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_travel_mm: Option<[f64; 2]>,
    pub z_travel_mm: [f64; 2],
    /// Rapid rates of X (radius), Y and Z.
    pub rapid_mm_min: [f64; 3],
    /// A rapid runs each axis at its own rate, so its path between the ends
    /// is not a line: rapids are then written one axis at a time.
    #[serde(default)]
    pub independent_rapids: bool,
    pub max_feed_mm_min: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polar: Option<FedMode>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cylindrical: Option<FedMode>,
    /// The chuck with its jaws, as wide as they sweep when it turns. None:
    /// no tool goes behind the chuck's face at any radius.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck_radius_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bodies: Vec<RevolvedBody>,
}

impl LatheAxes {
    /// The lathe with a tool on this kind of station: one work side joint
    /// about the spindle. The linear joints are the tool's tip in the
    /// lathe's axes, as its offsets make them, so the gauge length is zero.
    pub fn kinematics(&self, station: Station) -> Kinematics {
        Kinematics {
            joints: vec![RotaryJoint {
                word: "C".into(),
                side: Side::Work,
                axis: [0., 0., self.sign()],
                point_mm: [0.; 3],
                travel_rad: self.c.travel_rad,
                wraps: self.c.travel_rad.is_none(),
                max_rate_rad_s: self.c.max_rate_rad_s,
                max_acceleration_rad_s2: None,
            }],
            tool_axis: match station {
                Station::Radial => [1., 0., 0.],
                Station::Axial => [0., 0., 1.],
            },
            gauge_mm: [0.; 3],
            part_to_machine: WorkFrame::identity(),
            prefer: None,
        }
    }
    fn sign(&self) -> f64 {
        if self.c.positive_about_z { 1. } else { -1. }
    }
    fn validate(&self) -> Result<(), String> {
        let range = |r: [f64; 2]| r[0].is_finite() && r[1].is_finite() && r[0] < r[1];
        if !range(self.x_travel_mm)
            || !range(self.z_travel_mm)
            || !self.y_travel_mm.is_none_or(range)
        {
            return Err(
                "the lathe's x_travel_mm, y_travel_mm and z_travel_mm are each two finite places of the tool's tip, low before high"
                    .into(),
            );
        }
        let modes = [self.polar, self.cylindrical];
        for rate in [self.max_feed_mm_min]
            .into_iter()
            .chain(self.rapid_mm_min)
            .chain(modes.into_iter().flatten().map(|m| m.traverse_feed_mm_min))
        {
            if !(rate.is_finite() && rate > 0.) {
                return Err("the lathe's rapid rates and feeds must be positive and finite".into());
            }
        }
        for mode in modes.into_iter().flatten() {
            if mode.traverse_feed_mm_min > self.max_feed_mm_min {
                return Err(format!(
                    "traverse_feed_mm_min {} is above the lathe's max_feed_mm_min {}",
                    mode.traverse_feed_mm_min, self.max_feed_mm_min
                ));
            }
        }
        if self
            .chuck_radius_mm
            .is_some_and(|r| !(r.is_finite() && r > 0.))
        {
            return Err("chuck_radius_mm must be positive and finite".into());
        }
        for body in &self.bodies {
            if body.sections.is_empty()
                || body.sections.iter().any(|s| {
                    !range(s.z_mm) || s.radius_mm.iter().any(|r| !(r.is_finite() && *r >= 0.))
                })
            {
                return Err(format!(
                    "{}: every section needs z_mm low before high and finite radii, not negative",
                    body.name
                ));
            }
        }
        Ok(())
    }
}

/// A turret: it takes a tool to work by turning about an axis of its own.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Turret {
    /// The direction it indexes about, and a point of that line, in the
    /// machine model's coordinates with every axis at zero.
    pub axis: Vec3,
    pub point_mm: Vec3,
    /// The angle it stands at with each tool of the job at work.
    pub stations_rad: BTreeMap<String, f64>,
}

/// The machine a program is checked on ([`crate::machine`]).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CrashModel {
    pub model: Box<Model>,
    /// None: every tool stands on the cross slide, side by side.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turret: Option<Turret>,
}

/// How the face is reached.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FacePath {
    /// C held, X and Y moving.
    Indexed,
    /// C and X together, each line cut into blocks that stay on it.
    Joints,
    /// The control's polar mode.
    Polar,
}

/// How work round the diameter is run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "path", rename_all = "snake_case", deny_unknown_fields)]
pub enum RoundPath {
    /// C and the linear axes together.
    Joints,
    /// The control's cylindrical mode, mapping arc length on this radius.
    Cylindrical { radius_mm: f64 },
}

/// Where on the part a planar operation is run, and what its coordinates
/// are there.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "on", rename_all = "snake_case", deny_unknown_fields)]
pub enum Place {
    /// On the face, once at each angle: the plan's axes are the part's,
    /// turned by the angle about Z.
    Face {
        angles_rad: Vec<f64>,
        path: FacePath,
    },
    /// On the diameter with C held, once at each angle: the plan's x runs
    /// round the part (toward greater angles), its y along the spindle and
    /// its z is the radius. `z_mm` limits the stock the operation is planned
    /// against to a length of the part, so a wider shoulder elsewhere does
    /// not count as stock above it.
    Radial {
        angles_rad: Vec<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z_mm: Option<[f64; 2]>,
    },
    /// Round the diameter with C turning: an operation that plans its own
    /// turning axis (wrapped work, rotary roughing and finishing). Its
    /// coordinates are those of `Radial` at angle zero: x round the part, y
    /// along the spindle and z the part's X, so the spindle is its y axis.
    Round { path: RoundPath },
}

/// Passes along the spindle with the tool on the spindle's centre line: a
/// keyway as wide as its cutter, or a flat narrower than it. Needs no Y.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CentrelinePasses {
    pub id: String,
    pub tool: String,
    pub angles_rad: Vec<f64>,
    /// Where the tool's centre starts and ends.
    pub z_from_mm: f64,
    pub z_to_mm: f64,
    /// The surface the first pass starts from, and the floor, as radii.
    pub top_radius_mm: f64,
    pub floor_radius_mm: f64,
    pub stepdown_mm: f64,
    /// The radius of moves across, above the stock.
    pub clearance_radius_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_feed_mm_min: f64,
    /// Down each level at this angle along the pass instead of straight.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_angle_rad: Option<f64>,
    pub spindle_rpm: f64,
    pub coolant: Coolant,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MillTurnOperation {
    Turn {
        operation: Box<TurnOperation>,
    },
    Mill {
        operation: Box<Operation>,
        at: Place,
    },
    Centreline {
        operation: CentrelinePasses,
    },
}
impl MillTurnOperation {
    pub fn id(&self) -> &str {
        match self {
            Self::Turn { operation } => operation.id(),
            Self::Mill { operation, .. } => operation.id(),
            Self::Centreline { operation } => &operation.id,
        }
    }
    pub fn tool(&self) -> &str {
        match self {
            Self::Turn { operation } => operation.tool(),
            Self::Mill { operation, .. } => operation.tool(),
            Self::Centreline { operation } => &operation.tool,
        }
    }
}

/// The finished part, for the check that no cut goes into it.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TargetPart {
    pub surface: SurfaceMesh,
    pub gouge_tolerance_mm: f64,
    /// The most tests one move's proof may take.
    pub max_tests: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MillTurnJob {
    /// The lathe setup; its own `operations` stay empty.
    pub turning: TurningJob,
    pub machine: LatheAxes,
    pub live_tools: Vec<LiveTool>,
    pub operations: Vec<MillTurnOperation>,
    /// The tri-dexel stock milling works on.
    pub cell_size_mm: f64,
    pub max_rays: usize,
    pub max_intervals: usize,
    #[serde(default)]
    pub sweep: SweepOptions,
    /// How far a block may stray from the line it is cut from.
    pub tolerance_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<TargetPart>,
    /// Where tools are changed, C is indexed and the spindle changes to the C
    /// axis and back, [radius, z]: a place where the whole turret is clear.
    /// None: the turning setup's start position, where the program starts and
    /// ends.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_change_position_mm: Option<[f64; 2]>,
    /// The machine's own bodies, for the check of every move against them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crash_model: Option<CrashModel>,
}

impl MillTurnJob {
    /// [radius, z] of the place every tool is parked at between operations.
    pub fn change_position(&self) -> [f64; 2] {
        self.tool_change_position_mm
            .unwrap_or(self.turning.initial_position_mm)
    }
    pub fn validate(&self) -> Result<(), String> {
        self.machine.validate()?;
        if !self.turning.operations.is_empty() {
            return Err(
                "a mill-turn job lists every operation, turning included, in its own operations"
                    .into(),
            );
        }
        if !self.turning.tool_change.is_tip_kept() {
            return Err("a mill-turn job parks every tool at one position for its change (tool_change_position_mm): leave the turning setup's tool_change out".into());
        }
        if self
            .change_position()
            .iter()
            .any(|v| !(v.is_finite() && v.abs() <= 1e6))
        {
            return Err("the tool change position is a finite radius and z".into());
        }
        if !(1e-6..=0.1).contains(&self.tolerance_mm) {
            return Err("mill-turn tolerance_mm must be 1e-6..0.1".into());
        }
        if let Some(p) = &self.part
            && !(p.gouge_tolerance_mm.is_finite() && p.gouge_tolerance_mm > 0. && p.max_tests > 0)
        {
            return Err("the target part needs a positive gouge_tolerance_mm and max_tests".into());
        }
        if self.operations.is_empty() {
            return Err("a mill-turn job needs an operation".into());
        }
        for (k, op) in self.operations.iter().enumerate() {
            if self.operations[..k].iter().any(|o| o.id() == op.id()) {
                return Err(format!("two operations have the id {:?}", op.id()));
            }
        }
        let ids = self
            .turning
            .tools
            .iter()
            .map(|t| (t.tool.id.as_str(), t.number))
            .chain(
                self.live_tools
                    .iter()
                    .map(|t| (t.tool.id.as_str(), t.number)),
            )
            .collect::<Vec<_>>();
        for (k, (id, number)) in ids.iter().enumerate() {
            if ids[..k].iter().any(|(other, _)| other == id) {
                return Err(format!("two tools have the id {id:?}"));
            }
            if ids[..k].iter().any(|(_, other)| other == number) {
                return Err(format!(
                    "tool {id:?}: turret station {number} already holds another tool"
                ));
            }
        }
        Ok(())
    }
    fn live_tool(&self, op: &str, tool: &str) -> Result<&LiveTool, String> {
        self.live_tools
            .iter()
            .find(|t| t.tool.id == tool)
            .ok_or_else(|| format!("{op}: {tool:?} is not one of the job's live tools"))
    }
    /// The turning operations of each unbroken run of turning, in order.
    fn turning_runs(&self) -> Vec<Vec<TurnOperation>> {
        let mut runs: Vec<Vec<TurnOperation>> = vec![];
        let mut open = false;
        for op in &self.operations {
            match op {
                MillTurnOperation::Turn { operation } => {
                    if !open {
                        runs.push(vec![]);
                    }
                    open = true;
                    if let Some(run) = runs.last_mut() {
                        run.push((**operation).clone());
                    }
                }
                _ => open = false,
            }
        }
        runs
    }
    /// The lathe job of one run of turning on the stock it finds.
    fn turning_job(
        &self,
        operations: Vec<TurnOperation>,
        stock: &TurnStock,
    ) -> Result<TurningJob, String> {
        // The bar itself as declared; later what the runs before left. The
        // bounds are the turned body's: what was milled off it is still
        // counted, which keeps every check on the safe side.
        let spec = if stock.generation() == 0 && stock.spec() == &self.turning.stock {
            self.turning.stock.clone()
        } else {
            stock.carried(false, 0.)?
        };
        Ok(TurningJob {
            stock: spec,
            operations,
            initial_position_mm: self.change_position(),
            ..self.turning.clone()
        })
    }
}

/// What the main spindle is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpindleMode {
    /// It turns the work at a speed.
    Turning,
    /// It is the C axis.
    CAxis,
}

/// What the words of a milling block are.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum Interpolation {
    /// The lathe's own axes, X, Y, Z and C.
    Joints,
    /// The face's X and Y as they lie with C at zero.
    Polar,
    /// Arc length on this radius and Z.
    Cylindrical { radius_mm: f64 },
}

/// A mill-turn program, in order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MillTurnEvent {
    /// A turning move or an event turning and milling share. Turning moves
    /// have x a radius and y zero.
    Program {
        event: Event,
    },
    /// The mounted tool, its spindle and the work's stopped, by rapid between
    /// the start position and the tool change position.
    Travel {
        motion: Motion,
    },
    /// The spindle to C axis and back.
    SpindleMode {
        mode: SpindleMode,
    },
    /// The live spindle, off at zero. `tapping`: the blocks that follow are
    /// synchronized to it.
    LiveSpindle {
        rpm: f64,
        direction: SpindleDirection,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        tapping: bool,
    },
    /// The spindle's brake.
    Clamp {
        on: bool,
    },
    Interpolation {
        interpolation: Interpolation,
    },
    Block {
        block: MillBlock,
    },
}

/// One milling move of the lathe. Every joint moves linearly, except in the
/// polar mode, where the tip runs `curve` on the face and X and C follow.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MillBlock {
    pub id: u64,
    pub operation: String,
    pub tool: String,
    pub kind: MoveKind,
    /// The tool's tip: the lathe's X (a radius), Y and Z; in the polar mode
    /// the face's X and Y as they lie with C at zero, and Z.
    pub curve: Curve,
    /// C at both ends, unwrapped.
    pub c_rad: [f64; 2],
    /// The speed of the tip over the work. None for a rapid, and for C
    /// turning the work under a cutter that stands on the spindle's axis.
    pub feed_mm_min: Option<f64>,
    pub seconds: f64,
    /// The tip at both ends in the part's coordinates.
    pub tip_mm: [Vec3; 2],
}

/// A planned or replayed program and what it leaves.
pub struct MillTurnRun {
    pub events: Vec<MillTurnEvent>,
    pub reports: Vec<Value>,
    /// The body turning made, as if nothing had been milled.
    pub turned: TurnStock,
    /// The stock; None while nothing was milled.
    pub stock: Option<DexelStock>,
}
impl MillTurnRun {
    /// What the run shows of its stock and against the target part.
    pub fn report(&self, job: &MillTurnJob, cancel: &impl CancelSignal) -> Result<Value, String> {
        let mut report = json!({
            "operations": self.reports,
            "turning": super::ops::material_report(&job.turning, &self.turned)?,
            "turned_volume_mm3": self.turned.volume(),
            // Whether the declared machine's bodies were checked.
            "machine_checked": job.crash_model.is_some(),
        });
        if let Some(stock) = &self.stock {
            let v = stock.volume();
            report["remaining_volume_mm3"] = json!([v.remaining_lower_mm3, v.remaining_upper_mm3]);
            if let Some(part) = &job.part {
                let compared = stock.compare_solid(
                    &part.surface.triangles,
                    part.surface.surface_error_mm,
                    part.gouge_tolerance_mm,
                    cancel,
                )?;
                report["material"] = serde_json::to_value(compared).map_err(|e| e.to_string())?;
            }
        }
        Ok(report)
    }
}

/// A curve of the part (or of a plan) turned by `angle` about Z. A circle
/// that is not square to Z has no word after the turn: its caller cuts it
/// into lines first.
fn turned_curve(curve: &Curve, angle: f64) -> Curve {
    if angle == 0. {
        return curve.clone();
    }
    mapped(curve, |p| turned(p, angle), |plane| plane)
}
/// Sine and cosine, exactly 0 and ±1 where the angle is a quarter turn's
/// nearest number: a frame along the stock's own axes is then one to the last
/// digit.
fn quarter_exact(angle: f64) -> (f64, f64) {
    let (sin, cos) = metallic::sincos(angle);
    let near = |v: f64, w: f64| {
        if v.abs() < 1e-15 {
            0.
        } else if w.abs() < 1e-15 {
            v.signum()
        } else {
            v
        }
    };
    (near(sin, cos), near(cos, sin))
}
fn turned(p: Vec3, angle: f64) -> Vec3 {
    if angle == 0. {
        return p;
    }
    let (sin, cos) = quarter_exact(angle);
    [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos, p[2]]
}
/// The plan's axes on the diameter to the lathe's: round the part is Y,
/// along it Z and out of it X. A turn of the axes among themselves, so
/// circles stay circles of the same sense.
fn on_diameter(curve: &Curve) -> Curve {
    mapped(
        curve,
        |p| [p[2], p[0], p[1]],
        |plane| match plane {
            Plane::Xy => Plane::Yz,
            Plane::Yz => Plane::Xz,
            Plane::Xz => Plane::Xy,
        },
    )
}
/// [`on_diameter`] back.
fn off_diameter(curve: &Curve) -> Curve {
    mapped(
        curve,
        |p| [p[1], p[2], p[0]],
        |plane| match plane {
            Plane::Yz => Plane::Xy,
            Plane::Xz => Plane::Yz,
            Plane::Xy => Plane::Xz,
        },
    )
}
fn mapped(curve: &Curve, point: impl Fn(Vec3) -> Vec3, planes: impl Fn(Plane) -> Plane) -> Curve {
    match *curve {
        Curve::Line { start, end } => Curve::Line {
            start: point(start),
            end: point(end),
        },
        Curve::Arc {
            start,
            end,
            center,
            plane,
            sweep_rad,
        } => Curve::Arc {
            start: point(start),
            end: point(end),
            center: point(center),
            plane: planes(plane),
            sweep_rad,
        },
        Curve::Helix {
            start,
            end,
            center,
            plane,
            sweep_rad,
        } => Curve::Helix {
            start: point(start),
            end: point(end),
            center: point(center),
            plane: planes(plane),
            sweep_rad,
        },
    }
}
fn flat_circle(curve: &Curve) -> bool {
    match curve {
        Curve::Line { .. } => true,
        Curve::Arc { plane, .. } | Curve::Helix { plane, .. } => *plane == Plane::Xy,
    }
}
fn distance(a: Vec3, b: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2])
}
/// `angle` moved by whole turns to the one nearest `near`.
fn nearest_turn(angle: f64, near: f64) -> f64 {
    angle + TAU * ((near - angle) / TAU).round()
}
/// The least distance from the spindle's axis over a line.
fn nearest_to_axis(a: Vec3, b: Vec3) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0] * d[0] + d[1] * d[1];
    let t = if l > 0. {
        (-(a[0] * d[0] + a[1] * d[1]) / l).clamp(0., 1.)
    } else {
        0.
    };
    metallic::hypot(a[0] + t * d[0], a[1] + t * d[1])
}
/// The number of equal pieces of a curve whose chords stay within
/// `tolerance` of it.
fn chords(curve: &PreparedCurve, tolerance: f64) -> Result<usize, String> {
    let n = (curve.chord_error(1.) / tolerance).sqrt().ceil().max(1.);
    if n > 1e6 {
        return Err(
            "a circle would need more than a million lines to stay within tolerance_mm".into(),
        );
    }
    Ok(n as usize)
}

/// Plan the job: every operation in order on one stock, checked move by move.
pub fn plan<C: CancelSignal>(job: &MillTurnJob, cancel: &C) -> Result<MillTurnRun, String> {
    run(job, cancel, None)
}

/// [`plan`], telling `follower` of every operation, event and move with the
/// stock it takes as it is made.
pub(crate) fn follow<C: CancelSignal>(
    job: &MillTurnJob,
    cancel: &C,
    follower: &mut dyn Follower,
) -> Result<(), String> {
    run(job, cancel, Some(follower)).map(|_| ())
}

fn run<'a, C: CancelSignal>(
    job: &'a MillTurnJob,
    cancel: &'a C,
    follower: Option<&'a mut (dyn Follower + 'a)>,
) -> Result<MillTurnRun, String> {
    job.validate()?;
    let mut planner = Planner {
        job,
        cancel,
        check: Checker::new(job, cancel, follower.is_some())?,
        follower,
        current: None,
        events: vec![],
        reports: vec![],
        told: 0,
        next_id: 1,
        home: job.change_position(),
        coolant: Coolant::Off,
        live: (0., SpindleDirection::Cw, false),
        run: None,
        way: None,
        beside: centre::Beside::default(),
    };
    planner.push(MillTurnEvent::Program {
        event: Event::WorkOffset { number: 1 },
    })?;
    let mut k = 0;
    while k < job.operations.len() {
        if let MillTurnOperation::Turn { .. } = &job.operations[k] {
            let run: Vec<TurnOperation> = job.operations[k..]
                .iter()
                .map_while(|o| match o {
                    MillTurnOperation::Turn { operation } => Some((**operation).clone()),
                    _ => None,
                })
                .collect();
            let count = run.len();
            planner.turn(run, k)?;
            k += count;
            continue;
        }
        let next = job.operations.get(k + 1);
        planner.begin(k)?;
        planner.mill(&job.operations[k])?;
        if !next.is_some_and(|n| n.tool() == job.operations[k].tool()) {
            planner.put_away()?;
        }
        planner.end(k)?;
        k += 1;
    }
    planner.mode(SpindleMode::Turning)?;
    planner.check.finish()?;
    let (turned, stock) = planner.check.into_stock();
    Ok(MillTurnRun {
        events: planner.events,
        reports: planner.reports,
        turned,
        stock,
    })
}

/// Run a program given as events, such as a posted one read back, through
/// every check from the job's own stock.
pub fn replay<C: CancelSignal>(
    job: &MillTurnJob,
    events: Vec<MillTurnEvent>,
    cancel: &C,
) -> Result<MillTurnRun, String> {
    job.validate()?;
    let mut check = Checker::new(job, cancel, false)?;
    for event in &events {
        check.event(event, true)?;
    }
    check.finish()?;
    let (turned, stock) = check.into_stock();
    Ok(MillTurnRun {
        events,
        reports: vec![],
        turned,
        stock,
    })
}

struct Planner<'a, C: CancelSignal> {
    job: &'a MillTurnJob,
    cancel: &'a C,
    check: Checker<'a, C>,
    follower: Option<&'a mut (dyn Follower + 'a)>,
    /// The operation being planned.
    current: Option<String>,
    events: Vec<MillTurnEvent>,
    reports: Vec<Value>,
    /// How many of `reports` came before the present operation.
    told: usize,
    next_id: u64,
    /// The tool change position, [radius, z].
    home: [f64; 2],
    coolant: Coolant,
    live: (f64, SpindleDirection, bool),
    run: Option<Run>,
    way: Option<FaceWay>,
    /// Where the operation being planned may go round the spindle's centre.
    beside: centre::Beside,
}

/// Moves round the diameter that are one straight move of the joints so far.
struct Run {
    kind: MoveKind,
    feed_mm_min: Option<f64>,
    /// X, Y, Z and C where the last of them ends.
    to: [f64; 4],
    length: f64,
}

/// Level cuts on the face by C and X that go on along one line, so far as they
/// are planned. They are cut in the blocks of that line (`face_places`),
/// wherever one ends and the next begins: a wall is told in other parts on
/// every level, by what is left to cut along it (#744).
struct FaceWay {
    start: Vec3,
    end: Vec3,
    /// The side of the spindle the tool is on: 1 or -1.
    side: f64,
    /// How far from `start` the tool is.
    done: f64,
    /// The cuts not yet made to their ends, in order.
    parts: VecDeque<WayPart>,
}
struct WayPart {
    kind: MoveKind,
    feed_mm_min: f64,
    /// Where it ends, from the start of the way.
    to: f64,
}
impl FaceWay {
    fn length(&self) -> f64 {
        distance(self.start, self.end)
    }
    fn at(&self, along: f64) -> Vec3 {
        let length = self.length();
        if along >= length {
            return self.end;
        }
        let share = along / length;
        std::array::from_fn(|k| self.start[k] + share * (self.end[k] - self.start[k]))
    }
    /// Whether the cut from `a` to `b` goes on along it.
    fn goes_on(&self, a: Vec3, b: Vec3) -> bool {
        let (whole, last) = (distance(self.start, b), self.end);
        let (u, v) = (
            [b[0] - self.start[0], b[1] - self.start[1]],
            [last[0] - self.start[0], last[1] - self.start[1]],
        );
        distance(last, a) < SAME
            && (b[2] - self.start[2]).abs() <= SAME
            && whole > self.length()
            && (u[0] * v[1] - u[1] * v[0]).abs() <= SAME * whole
            && u[0] * v[0] + u[1] * v[1] > 0.
    }
}

/// A fine bored hole as an operation of its own, where C turns each hole under
/// the tool; none where the operation is planned whole.
type OwnBore = Option<Box<Operation>>;

/// One placement of a milling operation while its moves are lowered.
struct Seat<'a> {
    tool: &'a LiveTool,
    operation: String,
    lay: Lay,
    /// Holes: the spindle is clamped for each move along the tool.
    holes: bool,
}
#[derive(Clone, Copy)]
enum Lay {
    /// On the diameter with C held.
    Radial,
    /// On the diameter, C following the tool axis the plan turns.
    Round(RoundPath),
    /// The plan is turned by `angle` on the face.
    Face { angle: f64, path: FacePath },
}

impl<'a, C: CancelSignal> Planner<'a, C> {
    fn push(&mut self, event: MillTurnEvent) -> Result<(), String> {
        self.check.event(&event, false)?;
        self.show()?;
        if self.current.is_some()
            && let Some(follower) = &mut self.follower
            && let Some(shown) = follow::shown_event(&event)
        {
            follower.event(shown)?;
        }
        self.events.push(event);
        Ok(())
    }
    /// The moves made since the last call, to whoever follows the run.
    fn show(&mut self) -> Result<(), String> {
        if let Some(follower) = &mut self.follower {
            for (motion, changes) in self.check.take_shown() {
                follower.motion(motion, changes)?;
            }
        }
        Ok(())
    }
    /// Operation `k` begins; the first one on the way from the start.
    fn begin(&mut self, k: usize) -> Result<(), String> {
        let id = self.job.operations[k].id();
        self.told = self.reports.len();
        if let Some(follower) = &mut self.follower {
            follower.begin(id, k)?;
        }
        self.current = Some(id.to_string());
        if k == 0 {
            self.arrive()?;
        }
        Ok(())
    }
    /// Operation `k` is done; the last one brings the tool back.
    fn end(&mut self, k: usize) -> Result<(), String> {
        if k + 1 == self.job.operations.len() {
            self.travel(self.job.turning.initial_position_mm)?;
        }
        self.current = None;
        if let Some(follower) = &mut self.follower {
            let of = |v: &Value| v.get("report").unwrap_or(v).clone();
            let made = &self.reports[self.told..];
            follower.end(match made {
                [one] => of(one),
                all => json!({"placements": all.iter().map(of).collect::<Vec<_>>()}),
            })?;
        }
        Ok(())
    }
    /// From the start position to the tool change position with the first
    /// tool, which is mounted where the program starts.
    fn arrive(&mut self) -> Result<(), String> {
        let job = self.job;
        let start = job.turning.initial_position_mm;
        if start == self.home {
            return Ok(());
        }
        let op = &job.operations[0];
        let turning = job.turning.tools.iter().find(|t| t.tool.id == op.tool());
        let (number, offset) = match turning {
            Some(t) => (t.number, t.offset),
            None => {
                let t = job.live_tool(op.id(), op.tool())?;
                self.mode(SpindleMode::CAxis)?;
                (t.number, t.offset)
            }
        };
        self.change(op.tool(), number, offset, start)?;
        self.travel(self.home)
    }
    fn change(&mut self, tool: &str, number: u32, offset: u32, at: [f64; 2]) -> Result<(), String> {
        self.push(MillTurnEvent::Program {
            event: Event::ToolChange {
                tool: tool.into(),
                number,
                length_register: offset,
                position_after_mm: [at[0], 0., at[1]],
            },
        })
    }
    /// The parked tool by rapid to `to`, [radius, z]: where the machine's
    /// rapids run each axis at its own rate, out first and in last.
    fn travel(&mut self, to: [f64; 2]) -> Result<(), String> {
        let (from, end) = (self.check.tip(), [to[0], 0., to[1]]);
        let mut ends = vec![end];
        if self.job.machine.independent_rapids && from[0] != end[0] && from[2] != end[2] {
            ends.insert(
                0,
                if end[0] > from[0] {
                    [end[0], 0., from[2]]
                } else {
                    [from[0], 0., end[2]]
                },
            );
        }
        for end in ends {
            let start = self.check.tip();
            if distance(start, end) < SAME {
                continue;
            }
            let motion = Motion {
                id: self.next_id,
                operation: self.current.clone().unwrap_or_default(),
                tool: self.check.tool().unwrap_or_default().to_string(),
                kind: MoveKind::Rapid,
                curve: straight(start, end),
                feed_mm_min: None,
                axis: AxisLaw::Fixed,
            };
            self.next_id += 1;
            self.push(MillTurnEvent::Travel { motion })?;
        }
        Ok(())
    }
    fn mode(&mut self, mode: SpindleMode) -> Result<(), String> {
        if self.check.mode() != mode {
            self.push(MillTurnEvent::SpindleMode { mode })?;
        }
        Ok(())
    }

    /// An unbroken run of turning operations, planned by the lathe planner on
    /// the turned body so far; `first` is its first one's place in the job.
    /// It starts and ends at the tool change position with the spindle
    /// stopped.
    fn turn(&mut self, operations: Vec<TurnOperation>, first: usize) -> Result<(), String> {
        let job = self.job.turning_job(operations, self.check.turned())?;
        let mut session = TurnSession::new(&job, self.cancel)?;
        let count = job.operations.len();
        for (k, op) in job.operations.iter().enumerate() {
            self.begin(first + k)?;
            if k == 0 {
                self.mode(SpindleMode::Turning)?;
                self.check.begin_run(&job)?;
            }
            session.operation(op, job.operations.get(k + 1).map(|o| o.tool()))?;
            if k + 1 == count {
                session.finish()?;
            }
            let events = session.take_events();
            let mut deltas = session.take_deltas().into_iter();
            for event in events {
                match event {
                    // One work offset for the whole program, stated at its
                    // start.
                    Event::WorkOffset { .. } => {}
                    // Mounted at the start position.
                    Event::ToolChange { tool, .. } if self.check.tool() == Some(tool.as_str()) => {}
                    Event::Motion { mut motion } => {
                        motion.id = self.next_id;
                        self.next_id += 1;
                        let delta = deltas
                            .next()
                            .ok_or("internal error: a turning move without its stock change")?;
                        self.push(MillTurnEvent::Program {
                            event: Event::Motion {
                                motion: motion.clone(),
                            },
                        })?;
                        self.check.turned_by(&motion, &delta)?;
                        self.show()?;
                    }
                    event => self.push(MillTurnEvent::Program { event })?,
                }
            }
            let report = session
                .reports()
                .last()
                .ok_or("internal error: a turning operation without its report")?;
            self.reports
                .push(serde_json::to_value(report).map_err(|e| e.to_string())?);
            if k + 1 == count {
                self.check.end_run()?;
            }
            self.end(first + k)?;
        }
        Ok(())
    }

    /// One milling operation, at every angle it is asked for.
    fn mill(&mut self, op: &MillTurnOperation) -> Result<(), String> {
        let id = op.id();
        let tool = self.job.live_tool(id, op.tool())?;
        let place = match op {
            MillTurnOperation::Turn { .. } => return Err(format!("{id}: not a milling operation")),
            MillTurnOperation::Mill { at, .. } => at.clone(),
            MillTurnOperation::Centreline { operation } => Place::Radial {
                angles_rad: operation.angles_rad.clone(),
                z_mm: None,
            },
        };
        let (needs, angles) = match &place {
            Place::Face { angles_rad, .. } => (Station::Axial, angles_rad.clone()),
            Place::Radial { angles_rad, .. } => (Station::Radial, angles_rad.clone()),
            Place::Round { .. } => (Station::Radial, vec![0.]),
        };
        if tool.station != needs {
            return Err(match needs {
                Station::Axial => format!(
                    "{id}: work on the face needs an axial live tool, and {:?} is on a radial station; use an axial one, or work on the diameter",
                    tool.tool.id
                ),
                Station::Radial => format!(
                    "{id}: work on the diameter needs a radial live tool, and {:?} is on an axial station; use a radial one, or work on the face",
                    tool.tool.id
                ),
            });
        }
        if angles.is_empty() || angles.iter().any(|a| !(a.is_finite() && a.abs() <= 1e6)) {
            return Err(format!("{id}: give at least one finite angle"));
        }
        self.mode(SpindleMode::CAxis)?;
        if self.check.tool() != Some(tool.tool.id.as_str()) {
            self.change(&tool.tool.id, tool.number, tool.offset, self.home)?;
        }
        for (angle, bore) in self.seats(op, &place, &angles)? {
            let lay = match &place {
                Place::Face { path, .. } => Lay::Face {
                    angle,
                    path: if bore.is_some() {
                        FacePath::Indexed
                    } else {
                        *path
                    },
                },
                Place::Radial { .. } => Lay::Radial,
                Place::Round { path } => Lay::Round(*path),
            };
            let seat = Seat {
                tool,
                operation: id.to_string(),
                lay,
                holes: matches!(op, MillTurnOperation::Mill { operation, .. }
                    if matches!(**operation, Operation::Drilling(_) | Operation::Tapping(_) | Operation::Reaming(_))),
            };
            // C to where the work begins, with the tool at the change
            // position. The control's own modes begin at C0 (Haas lathe
            // manual 96-8910 rev. T, p. 224 and 366: both start at C0).
            let c = match lay {
                Lay::Face {
                    path: FacePath::Polar,
                    ..
                } => 0.,
                _ => -self.job.machine.sign() * angle,
            };
            self.index(&seat, c)?;
            let held = matches!(
                lay,
                Lay::Radial
                    | Lay::Face {
                        path: FacePath::Indexed,
                        ..
                    }
            );
            let mode = match lay {
                Lay::Face {
                    path: FacePath::Polar,
                    ..
                } => {
                    if self.job.machine.polar.is_none() {
                        return Err(format!(
                            "{id}: the lathe declares no polar mode; use the joints path, or indexed with a Y axis"
                        ));
                    }
                    Interpolation::Polar
                }
                Lay::Round(RoundPath::Cylindrical { radius_mm }) => {
                    if self.job.machine.cylindrical.is_none() {
                        return Err(format!(
                            "{id}: the lathe declares no cylindrical mode; use the joints path"
                        ));
                    }
                    if !(radius_mm.is_finite() && radius_mm > 0.) {
                        return Err(format!(
                            "{id}: the cylindrical mode maps a positive finite radius, not {radius_mm}"
                        ));
                    }
                    Interpolation::Cylindrical { radius_mm }
                }
                _ => Interpolation::Joints,
            };
            if held {
                self.clamp(true)?;
            }
            let end = match op {
                MillTurnOperation::Mill { operation, .. } => {
                    let operation = bore.as_deref().unwrap_or(operation);
                    self.planar(operation, &place, &seat, mode)?
                }
                MillTurnOperation::Centreline { operation } => self.centreline(operation, &seat)?,
                MillTurnOperation::Turn { .. } => unreachable!("refused above"),
            };
            self.go_home(&seat, end)?;
            if mode != Interpolation::Joints {
                self.push(MillTurnEvent::Interpolation {
                    interpolation: Interpolation::Joints,
                })?;
            }
            self.clamp(false)?;
        }
        Ok(())
    }

    /// The angles an operation runs at. A bar that is bored with and then
    /// shifted off the wall has its edge where its own spindle stopped, in
    /// the lathe's axes and not the part's: on the face by C and X each bore
    /// is an operation of its own then, brought under the tool by C.
    fn seats(
        &self,
        op: &MillTurnOperation,
        place: &Place,
        angles: &[f64],
    ) -> Result<Vec<(f64, OwnBore)>, String> {
        let whole = || angles.iter().map(|a| (*a, None)).collect();
        let Some(bore) = fine_bored(op) else {
            return Ok(whole());
        };
        let Some(shift) = &bore.fine_bore else {
            return Ok(whole());
        };
        let id = &bore.id;
        let (sin, cos) = metallic::sincos(shift.edge_angle_deg.to_radians());
        let no_y = self.job.machine.y_travel_mm.is_none();
        match place {
            Place::Radial { .. } => {
                if no_y && (shift.shift_mm * cos).abs() > SAME {
                    return Err(format!(
                        "{id}: the bar would shift round the part, and the lathe has no Y axis: set the bar so that its edge points along the spindle (edge_angle_deg 90 or -90)"
                    ));
                }
                Ok(whole())
            }
            Place::Round { .. }
            | Place::Face {
                path: FacePath::Polar,
                ..
            } => Err(format!(
                "{id}: fine boring needs the work held: bore on the diameter with a radial place, or on the face with the joints or indexed path"
            )),
            Place::Face { path, .. } => {
                if no_y && (shift.shift_mm * sin).abs() > SAME {
                    return Err(format!(
                        "{id}: the bar would shift along Y, and the lathe has no Y axis: set the bar so that its edge points along X (edge_angle_deg 0 or 180)"
                    ));
                }
                if *path == FacePath::Indexed {
                    return Ok(whole());
                }
                if bore.ordering.is_some() {
                    return Err(format!(
                        "{id}: bores on the face are made in the order given, each with C held: leave ordering out"
                    ));
                }
                Ok(angles
                    .iter()
                    .flat_map(|angle| {
                        bore.centers_mm.iter().map(move |c| {
                            let r = metallic::hypot(c[0], c[1]);
                            let at = if r < SAME {
                                0.
                            } else {
                                metallic::atan2(c[1], c[0])
                            };
                            let one = Operation::Reaming(ReamingOperation {
                                centers_mm: vec![[r, 0.]],
                                ..bore.clone()
                            });
                            (angle + at, Some(Box::new(one)))
                        })
                    })
                    .collect())
            }
        }
    }

    fn clamp(&mut self, on: bool) -> Result<(), String> {
        if self.job.machine.c.clamped && self.check.clamped() != on {
            self.push(MillTurnEvent::Clamp { on })?;
        }
        Ok(())
    }

    /// The live spindle and the coolant off, before another tool, turning or
    /// the program's end.
    fn put_away(&mut self) -> Result<(), String> {
        if self.coolant != Coolant::Off {
            self.coolant = Coolant::Off;
            self.push(MillTurnEvent::Program {
                event: Event::Coolant { mode: Coolant::Off },
            })?;
        }
        if self.live.0 != 0. {
            self.live.0 = 0.;
            self.push(MillTurnEvent::LiveSpindle {
                rpm: 0.,
                direction: self.live.1,
                tapping: false,
            })?;
        }
        Ok(())
    }

    /// C to a new angle by rapid, the tool standing where it is.
    fn index(&mut self, seat: &Seat, c: f64) -> Result<(), String> {
        let from = self.check.c();
        let to = match self.job.machine.c.travel_rad {
            None => nearest_turn(c, from),
            Some([low, high]) => {
                let c = nearest_turn(c, from.clamp(low, high));
                [c, c - TAU, c + TAU]
                    .into_iter()
                    .find(|v| (low - SAME..=high + SAME).contains(v))
                    .ok_or_else(|| {
                        format!(
                            "{}: C would have to go to {:.3}°, outside its travel {:.3}° to {:.3}°",
                            seat.operation,
                            c.to_degrees(),
                            low.to_degrees(),
                            high.to_degrees()
                        )
                    })?
            }
        };
        if to == from && self.check.c_known() {
            return Ok(());
        }
        let at = self.check.tip();
        self.block(seat, MoveKind::Rapid, straight(at, at), [from, to], None)
    }

    /// Emits one block; its time is the feed's, or longer where C cannot
    /// keep up.
    fn block(
        &mut self,
        seat: &Seat,
        kind: MoveKind,
        curve: Curve,
        c_rad: [f64; 2],
        fed: Option<(f64, f64)>,
    ) -> Result<(), String> {
        // An air move is proven to touch nothing against the plan's view; here
        // it is a fed move like a link, swept through the stock.
        let kind = if kind == MoveKind::Air {
            MoveKind::Link
        } else {
            kind
        };
        if c_rad[0] != c_rad[1] {
            self.clamp(false)?;
        }
        let machine = &self.job.machine;
        let turn = (c_rad[1] - c_rad[0]).abs() / machine.c.max_rate_rad_s;
        let (seconds, feed_mm_min) = match fed {
            // (length over the work, asked feed)
            Some((length, feed)) => {
                let seconds = (length / feed * 60.).max(turn);
                (seconds, Some(length / seconds * 60.))
            }
            None => {
                let (a, b) = (curve.start(), curve.end());
                let linear = (0..3)
                    .map(|k| (b[k] - a[k]).abs() / machine.rapid_mm_min[k] * 60.)
                    .fold(0., f64::max);
                (linear.max(turn), None)
            }
        };
        let polar = self.check.interpolation() == Interpolation::Polar;
        let ends = [curve.start(), curve.end()];
        let tip_mm = if polar {
            ends
        } else {
            let kinematics = self.check.kinematics(seat.tool.station);
            [0, 1].map(|k| {
                kinematics
                    .forward(
                        &Joints {
                            linear_mm: ends[k],
                            rotary_rad: [c_rad[k], 0.],
                        },
                        0.,
                    )
                    .tip
            })
        };
        let block = MillBlock {
            id: self.next_id,
            operation: seat.operation.clone(),
            tool: seat.tool.tool.id.clone(),
            kind,
            curve,
            c_rad,
            feed_mm_min,
            seconds,
            tip_mm,
        };
        self.next_id += 1;
        self.push(MillTurnEvent::Block { block })
    }

    /// A rapid of the joints, one axis at a time where the machine's rapids
    /// run each axis at its own rate: the tool's own axis first when it
    /// leaves the work, last when it comes to it.
    fn rapid(&mut self, seat: &Seat, kind: MoveKind, to: Vec3, c: f64) -> Result<(), String> {
        let (from, c0) = (self.check.tip(), self.check.c());
        if from == to && c0 == c {
            return Ok(());
        }
        if !self.job.machine.independent_rapids {
            return self.block(seat, kind, straight(from, to), [c0, c], None);
        }
        let tool = match seat.tool.station {
            Station::Radial => 0,
            Station::Axial => 2,
        };
        let mut order: Vec<usize> = (0..4).filter(|k| *k != tool).collect();
        if to[tool] > from[tool] {
            order.insert(0, tool);
        } else {
            order.push(tool);
        }
        for k in order {
            let at = self.check.tip();
            let now = self.check.c();
            if k == 3 {
                if now != c {
                    self.block(seat, kind, straight(at, at), [now, c], None)?;
                }
            } else if at[k] != to[k] {
                let mut next = at;
                next[k] = to[k];
                self.block(seat, kind, straight(at, next), [now, now], None)?;
            }
        }
        Ok(())
    }

    /// An event the planner of a milling operation sends beside its moves.
    fn side_event(&mut self, op: &str, event: Event, tapping: bool) -> Result<(), String> {
        match event {
            // The tool and the offset are the turret's; a cycle's moves
            // follow as they are.
            Event::WorkOffset { .. } | Event::ToolChange { .. } | Event::Cycle { .. } => Ok(()),
            Event::Spindle { rpm, direction } => {
                if self.live == (rpm, direction, tapping && rpm != 0.) {
                    return Ok(());
                }
                // Another way round: stopped first.
                if self.live.0 != 0. && rpm != 0. && self.live.1 != direction {
                    self.push(MillTurnEvent::LiveSpindle {
                        rpm: 0.,
                        direction: self.live.1,
                        tapping: false,
                    })?;
                }
                self.live = (rpm, direction, tapping && rpm != 0.);
                self.push(MillTurnEvent::LiveSpindle {
                    rpm,
                    direction,
                    tapping: tapping && rpm != 0.,
                })
            }
            Event::Coolant { mode } => {
                if self.coolant == mode {
                    return Ok(());
                }
                self.coolant = mode;
                self.push(MillTurnEvent::Program {
                    event: Event::Coolant { mode },
                })
            }
            Event::Dwell { .. } | Event::Stop { .. } => self.push(MillTurnEvent::Program { event }),
            Event::SpindleOrient { .. } => {
                // It stands at its angle: what comes next is a start.
                self.live.0 = 0.;
                self.push(MillTurnEvent::Program { event })
            }
            Event::CutterCompensation { .. } => Err(format!(
                "{op}: cutter compensation in the control is not written for live tools; use compensation=\"computer\""
            )),
            other => Err(format!(
                "{op}: a live tool cannot run this event of the operation: {other:?}"
            )),
        }
    }

    /// The stock an operation is planned against as a height field, in the
    /// plan's own coordinates.
    fn view(&self, seat: &Seat, place: &Place, id: &str) -> Result<Stock, String> {
        let solid = self
            .check
            .stock()
            .ok_or_else(|| format!("{id}: internal error: no milling stock"))?;
        // Cells that are the stock's own, so that a tool along one of its
        // axes sees every cut as sharply as the rays hold it.
        let (low, high) = (solid.spec().min_mm, solid.spec().max_mm);
        let step = solid.grid().step_mm;
        let margin = seat.tool.tool.cutter.diameter_mm / 2. + 2. * step[0].max(step[2]);
        let beside = (margin / step[0]).ceil() * step[0];
        let window = match place {
            Place::Radial { z_mm, .. } => *z_mm,
            _ => None,
        };
        let along = |k: f64| low[2] + k * step[2];
        let [z0, z1] = match window {
            None => {
                let k = (margin / step[2]).ceil();
                [low[2] - k * step[2], high[2] + k * step[2]]
            }
            Some([a, b]) if a.is_finite() && b.is_finite() && a < b => [
                along(((a - margin - low[2]) / step[2]).floor()),
                along(((b + margin - low[2]) / step[2]).ceil()),
            ],
            Some(z) => {
                return Err(format!(
                    "{id}: z_mm {z:?} must be two finite places, low before high"
                ));
            }
        };
        // The highest the turned body stands anywhere under the box: its
        // widest there, or its front.
        let tops = self.check.turned().outer_top();
        let holds = |p: &&[f64; 3]| p[2] > 0. && p[0] < z1 && p[1] > z0;
        let wide = tops.iter().filter(holds).map(|p| p[2]).fold(0., f64::max);
        let front = tops
            .iter()
            .filter(holds)
            .map(|p| p[1])
            .fold(low[2], f64::max);
        if wide <= 0. {
            return Err(format!(
                "{id}: there is no stock between z {z0:.3} and {z1:.3}"
            ));
        }
        let (min_mm, max_mm) = match seat.lay {
            Lay::Face { .. } => (
                [low[0] - beside, low[1] - beside, low[2]],
                [high[0] + beside, high[1] + beside, front],
            ),
            Lay::Radial | Lay::Round(_) => {
                ([low[1] - beside, z0, -wide], [high[1] + beside, z1, wide])
            }
        };
        let spec = StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm,
            max_mm,
            // Not one cell more for the rounding of a whole number of them.
            cell_size_mm: step[0].max(step[2]) * (1. + SAME),
            max_cells: self.job.max_rays,
        };
        let frame = match seat.lay {
            // Such work reads the solid stock itself; of this it takes the
            // cell only.
            Lay::Round(_) => return Stock::new(spec),
            Lay::Radial => self.check.held_frame(Station::Radial),
            Lay::Face { angle, .. } => check::turned_frame(angle),
        };
        // The rays bound the stock by their cells, whose corners stand out
        // of a round bar by up to a cell's diagonal where C is not at a
        // quarter turn. All of it is inside the turned body too, so each
        // column ends at the lower of the two, and the box at the body's top.
        let tall = StockSpec {
            max_mm: [
                max_mm[0],
                max_mm[1],
                metallic::hypot(high[0], high[1]).max(max_mm[2]) + step[0],
            ],
            ..spec.clone()
        };
        let seen = solid.setup_view(&tall, &frame, self.cancel)?;
        let [nx, _] = seen.dimensions();
        let widths = seen.cell_widths_mm();
        let cells = seen
            .cells()
            .iter()
            .enumerate()
            .map(|(index, h)| {
                let cell = |k: usize, i: usize| {
                    let at = min_mm[k] + i as f64 * widths[k];
                    [at, at + widths[k]]
                };
                let top = match seat.lay {
                    Lay::Face { .. } => front,
                    Lay::Radial | Lay::Round(_) => {
                        body_top(&tops, cell(0, index % nx), cell(1, index / nx))
                    }
                };
                let upper_mm = h.upper_mm.min(top).clamp(min_mm[2], max_mm[2]);
                HeightBounds {
                    lower_mm: h.lower_mm.min(upper_mm),
                    upper_mm,
                }
            })
            .collect();
        let mut view = Stock::from_initial_cells(spec, cells)?;
        // The cells do not tell a wall that stands partly in one: what the
        // operations before emptied, looking the same way, does (#739).
        view.know_emptied(&solid.emptied_along(&frame));
        Ok(view)
    }

    /// Plans one of the engine's planar operations here and lowers its moves,
    /// entering the control's mode once the tool runs. Returns where the plan
    /// ends.
    fn planar(
        &mut self,
        op: &Operation,
        place: &Place,
        seat: &Seat,
        mode: Interpolation,
    ) -> Result<Vec3, String> {
        let id = op.id().to_string();
        self.check.milled_stock()?;
        self.check.look_along(seat.tool.station)?;
        let prepared = seat.tool.tool.prepare()?;
        let mut view = self.view(seat, place, &id)?;
        let start = self.plan_home(seat);
        let mut plan = OperationPlan::prepare_with_stock(
            op.clone(),
            &seat.tool.tool,
            &view,
            start,
            1,
            self.cancel,
        )
        .map_err(|e| {
            if e.contains(id.as_str()) {
                e
            } else {
                format!("{id}: {e}")
            }
        })?;
        let tapping = matches!(op, Operation::Tapping(_));
        if tapping
            && matches!(
                seat.lay,
                Lay::Round(_)
                    | Lay::Face {
                        path: FacePath::Polar,
                        ..
                    }
            )
        {
            return Err(format!(
                "{id}: a tap runs with the spindle held: tap on the diameter with a radial place, or on the face with the joints or indexed path"
            ));
        }
        self.beside = centre::Beside::of(op, &seat.tool.tool, self.job.sweep.tolerance_mm)?;
        for event in plan.prefix_events() {
            self.side_event(&id, event, tapping)?;
        }
        if mode != Interpolation::Joints {
            self.push(MillTurnEvent::Interpolation {
                interpolation: mode,
            })?;
        }
        for event in plan.take_events() {
            self.side_event(&id, event, tapping)?;
        }
        let mut at = start;
        if let Lay::Round(_) = seat.lay {
            if let Some(solid) = self.check.stock() {
                let frame = self.check.held_frame(Station::Radial);
                plan.read_solid(solid, &frame, self.cancel)?;
            }
            while let Some(motion) = plan.next_motion_with_stock(&view, self.cancel)? {
                self.round(&motion, seat)?;
                at = motion.curve.end();
                let events = plan.take_events();
                if !events.is_empty() {
                    self.end_run(seat)?;
                }
                for event in events {
                    self.side_event(&id, event, tapping)?;
                }
            }
            self.end_run(seat)?;
        } else {
            while let Some(motion) = plan.next_motion_with_stock(&view, self.cancel)? {
                motion.validate_feed(None)?;
                if let Some(guard) = &self.beside.guard {
                    guard.check(&motion)?;
                }
                self.lower(&motion, seat)?;
                at = motion.curve.end();
                let delta =
                    view.preview_sweep(&prepared, &motion, 1., self.job.sweep, self.cancel)?;
                view.apply_delta(&delta)?;
                let events = plan.take_events();
                if !events.is_empty() {
                    self.end_way(seat)?;
                    self.off_the_centre(seat)?;
                }
                for event in events {
                    self.side_event(&id, event, tapping)?;
                }
            }
            self.end_way(seat)?;
        }
        // The way home is not the plan's.
        self.beside.guard = None;
        plan.finish_report(self.cancel)?;
        self.reports.push(json!({
            "id": id,
            "report": serde_json::to_value(plan.report()).map_err(|e| e.to_string())?,
        }));
        Ok(at)
    }

    /// The start position in the plan's coordinates.
    fn plan_home(&self, seat: &Seat) -> Vec3 {
        let [r, z] = self.home;
        match seat.lay {
            Lay::Radial | Lay::Round(_) => [0., z, r],
            Lay::Face { angle, path } => match path {
                // C0 brings the part's own X under the tool.
                FacePath::Polar => turned([r, 0., z], -angle),
                _ => [r, 0., z],
            },
        }
    }

    /// Out of the work along the tool and back to the start position.
    fn go_home(&mut self, seat: &Seat, from: Vec3) -> Result<(), String> {
        let home = self.plan_home(seat);
        let lifted = [from[0], from[1], home[2].max(from[2])];
        for (start, end) in [(from, lifted), (lifted, home)] {
            if distance(start, end) >= SAME {
                let motion = Motion {
                    id: 1,
                    operation: seat.operation.clone(),
                    tool: seat.tool.tool.id.clone(),
                    kind: MoveKind::Rapid,
                    curve: straight(start, end),
                    feed_mm_min: None,
                    axis: AxisLaw::Fixed,
                };
                self.lower(&motion, seat)?;
            }
        }
        self.end_run(seat)
    }

    /// One planned move as blocks of the lathe.
    fn lower(&mut self, motion: &Motion, seat: &Seat) -> Result<(), String> {
        let curve = &motion.curve;
        if matches!(curve, Curve::Line { start, end } if distance(*start, *end) < SAME) {
            return Ok(());
        }
        let feed = motion.feed_mm_min;
        match seat.lay {
            Lay::Radial => self.held(motion, seat, on_diameter(curve)),
            Lay::Face {
                path: FacePath::Indexed,
                ..
            } => self.held(motion, seat, curve.clone()),
            Lay::Face {
                angle,
                path: FacePath::Joints,
            } => match feed {
                None => {
                    self.end_way(seat)?;
                    let to = turned(curve.end(), angle);
                    let (x, c) = self.face_joints(seat, to, self.check.c(), 1.)?;
                    self.rapid(seat, MoveKind::Rapid, [x, 0., to[2]], c)
                }
                Some(feed) => {
                    // Circles square to Z turn with the plan; others have no
                    // plane left and become lines first.
                    if angle == 0. || flat_circle(curve) {
                        self.face_cut(motion, seat, &turned_curve(curve, angle), feed)
                    } else {
                        for (a, b) in self.as_lines(curve)? {
                            let line = straight(turned(a, angle), turned(b, angle));
                            self.face_cut(motion, seat, &line, feed)?;
                        }
                        Ok(())
                    }
                }
            },
            Lay::Face {
                angle,
                path: FacePath::Polar,
            } => {
                if angle == 0. || flat_circle(curve) {
                    self.toward_the_centre(motion, seat, turned_curve(curve, angle))
                } else {
                    for (a, b) in self.as_lines(curve)? {
                        self.toward_the_centre(
                            motion,
                            seat,
                            straight(turned(a, angle), turned(b, angle)),
                        )?;
                    }
                    Ok(())
                }
            }
            Lay::Round(_) => self.round(motion, seat),
        }
    }

    /// A curve as lines within the tolerance of it: itself when it is one.
    fn as_lines(&self, curve: &Curve) -> Result<Vec<(Vec3, Vec3)>, String> {
        if let Curve::Line { start, end } = *curve {
            return Ok(vec![(start, end)]);
        }
        let prepared = curve.prepare(self.job.sweep.tolerance_mm)?;
        let n = chords(&prepared, self.job.tolerance_mm)?;
        let mut lines = Vec::with_capacity(n);
        let mut from = curve.start();
        for k in 1..=n {
            let to = prepared.position(if k == n { 1. } else { k as f64 / n as f64 })?;
            if distance(from, to) >= SAME {
                lines.push((from, to));
                from = to;
            }
        }
        Ok(lines)
    }

    /// A move with C held: the plan is the lathe's own, moved among its axes.
    fn held(&mut self, motion: &Motion, seat: &Seat, curve: Curve) -> Result<(), String> {
        let c = self.check.c();
        let curve = match curve {
            // Without a Y axis a last digit beside the centre line is none.
            Curve::Line { start, end }
                if self.job.machine.y_travel_mm.is_none()
                    && start[1].abs() <= SAME
                    && end[1].abs() <= SAME =>
            {
                straight([start[0], 0., start[2]], [end[0], 0., end[2]])
            }
            curve => curve,
        };
        if matches!(curve, Curve::Line { start, end } if distance(start, end) < SAME) {
            return Ok(());
        }
        let prepared = curve.prepare(self.job.sweep.tolerance_mm)?;
        let b = prepared.bounds();
        if self.job.machine.y_travel_mm.is_none() && b.min[1].abs().max(b.max[1].abs()) > SAME {
            return Err(match seat.tool.station {
                Station::Radial => format!(
                    "{}: this cut leaves the spindle's centre line sideways (to Y {:.3}), and the lathe has no Y axis. Use a cutter as wide as the cut on the centre line, wrap the work round the diameter, or cut it from the end with an axial tool",
                    seat.operation,
                    if b.max[1].abs() > b.min[1].abs() {
                        b.max[1]
                    } else {
                        b.min[1]
                    }
                ),
                Station::Axial => format!(
                    "{}: with C held this cut needs a Y axis, which the lathe does not have; run the face by C and X (the joints path, or the polar path for work that keeps off the spindle's centre)",
                    seat.operation
                ),
            });
        }
        match motion.feed_mm_min {
            None => self.rapid(seat, motion.kind, curve.end(), c),
            Some(feed) => {
                let length = prepared.length_mm();
                self.block(seat, motion.kind, curve, [c, c], Some((length, feed)))
            }
        }
    }

    /// X (on the side `side`: 1 or -1) and C that put the tool over a point
    /// of the face, C on the turn nearest `near`. On the axis itself any C
    /// serves: it stays.
    fn face_joints(
        &self,
        seat: &Seat,
        p: Vec3,
        near: f64,
        side: f64,
    ) -> Result<(f64, f64), String> {
        let r = metallic::hypot(p[0], p[1]);
        if r < SAME {
            return Ok((0., near));
        }
        let angle = metallic::atan2(p[1], p[0]);
        let c = -self.job.machine.sign() * angle + if side < 0. { PI } else { 0. };
        let c = nearest_turn(c, near);
        if let Some([low, high]) = self.job.machine.c.travel_rad
            && !(low - SAME..=high + SAME).contains(&c)
        {
            return Err(format!(
                "{}: C runs out of its travel ({:.3}° to {:.3}°) at {:.3}°; start the cut at another angle, or split it",
                seat.operation,
                low.to_degrees(),
                high.to_degrees(),
                c.to_degrees()
            ));
        }
        Ok((side * r, c))
    }

    /// C turned under the tool, which stands on the spindle's axis.
    fn turn_in_place(&mut self, seat: &Seat, c: f64) -> Result<(), String> {
        let (at, from) = (self.check.tip(), self.check.c());
        if (c - from).abs() <= SAME {
            return Ok(());
        }
        self.block(seat, MoveKind::Link, straight(at, at), [from, c], None)
    }

    /// The side of the spindle the tool stands on: 1 or -1.
    fn side(&self) -> f64 {
        if self.check.tip()[0] < -SAME { -1. } else { 1. }
    }

    /// A level cut along a line of the face: the next of the ones before it
    /// where it goes on along theirs. What is certain of its blocks is cut.
    fn along_the_way(
        &mut self,
        kind: MoveKind,
        seat: &Seat,
        a: Vec3,
        b: Vec3,
        feed_mm_min: f64,
    ) -> Result<(), String> {
        if !self.way.as_ref().is_some_and(|way| way.goes_on(a, b)) {
            self.end_way(seat)?;
        }
        let side = self.side();
        let way = self.way.get_or_insert_with(|| FaceWay {
            start: a,
            end: a,
            side,
            done: 0.,
            parts: VecDeque::new(),
        });
        way.end = b;
        way.parts.push_back(WayPart {
            kind,
            feed_mm_min,
            to: way.length(),
        });
        self.cut_way(seat, false)
    }

    /// Cuts what is left of the line the last cuts ran along: no other goes on
    /// along it.
    fn end_way(&mut self, seat: &Seat) -> Result<(), String> {
        self.cut_way(seat, true)?;
        self.way = None;
        Ok(())
    }

    /// The blocks of the line the tool is on up to the last of its places that
    /// the planned cuts pass, or (`whole`) to their end.
    fn cut_way(&mut self, seat: &Seat, whole: bool) -> Result<(), String> {
        let Some(way) = &self.way else {
            return Ok(());
        };
        let (length, done) = (way.length(), way.done);
        let kinematics = self.check.kinematics(Station::Axial).clone();
        let places = face_places(&kinematics, way.start, way.end, self.job.tolerance_mm)?;
        let ends = places
            .into_iter()
            .map(|share| share * length)
            .chain(whole.then_some(length));
        for end in ends.filter(|end| *end > done + SHORT_BLOCK_MM) {
            while let Some(way) = &self.way
                && way.done < end
            {
                self.way_block(seat, &kinematics, end)?;
            }
        }
        Ok(())
    }

    /// One straight move of X and C along the line the tool is on, to `end` or
    /// as near to it as the tolerance lets one: a block for each cut it is a
    /// part of. Where one of them ends inside it, the tool is where that move
    /// has it and not on the line itself, so the move is the same wherever,
    /// and whether, it is split.
    fn way_block(
        &mut self,
        seat: &Seat,
        kinematics: &PreparedKinematics,
        end: f64,
    ) -> Result<(), String> {
        let Some(mut way) = self.way.take() else {
            return Ok(());
        };
        let from = Joints {
            linear_mm: self.check.tip(),
            rotary_rad: [self.check.c(), 0.],
        };
        let (mut most, mut halved) = (end, 0);
        let to = loop {
            let p = way.at(most);
            let (x, c) = self.face_joints(seat, p, from.rotary_rad[0], way.side)?;
            let to = Joints {
                linear_mm: [x, 0., p[2]],
                rotary_rad: [c, 0.],
            };
            if kinematics.block_bounds(&from, &to, 0.).tip_mm <= self.job.tolerance_mm {
                break to;
            }
            halved += 1;
            if halved > HALVINGS {
                return Err(self.no_block(seat, p));
            }
            most = (way.done + most) / 2.;
        };
        let turn = to.rotary_rad[0] - from.rotary_rad[0];
        while let Some(part) = way.parts.front() {
            let last = part.to >= most - SHORT_BLOCK_MM;
            let stop = if last { most } else { part.to };
            if stop - way.done > SHORT_BLOCK_MM || last {
                let joints = if last {
                    to
                } else {
                    let (_, c) =
                        self.face_joints(seat, way.at(stop), from.rotary_rad[0], way.side)?;
                    let share = ((c - from.rotary_rad[0]) / turn).clamp(0., 1.);
                    Joints {
                        linear_mm: std::array::from_fn(|k| {
                            from.linear_mm[k] + share * (to.linear_mm[k] - from.linear_mm[k])
                        }),
                        rotary_rad: [c, 0.],
                    }
                };
                let (tip, c) = (self.check.tip(), self.check.c());
                self.block(
                    seat,
                    part.kind,
                    straight(tip, joints.linear_mm),
                    [c, joints.rotary_rad[0]],
                    Some((stop - way.done, part.feed_mm_min)),
                )
                .map_err(|e| self.beside_a_block(seat, e))?;
                way.done = stop;
            }
            if part.to <= most + SHORT_BLOCK_MM {
                way.parts.pop_front();
            }
            if last {
                break;
            }
        }
        self.way = Some(way);
        Ok(())
    }

    /// Why a cut on the face cannot be made of blocks.
    fn no_block(&self, seat: &Seat, p: Vec3) -> String {
        format!(
            "{}: no block of C and X stays within {} mm of the cut at ({:.3}, {:.3}); a larger tolerance_mm or another path is needed",
            seat.operation, self.job.tolerance_mm, p[0], p[1]
        )
    }

    /// A cut on the face by C and X (9.1). `curve` is in the part.
    fn face_cut(
        &mut self,
        motion: &Motion,
        seat: &Seat,
        curve: &Curve,
        feed: f64,
    ) -> Result<(), String> {
        let (a, b) = (curve.start(), curve.end());
        if let Curve::Line { .. } = curve
            && (b[2] - a[2]).abs() <= SAME
            && !along_a_radius(a, b)
        {
            return self.along_the_way(motion.kind, seat, a, b, feed);
        }
        self.end_way(seat)?;
        let (ra, rb) = (metallic::hypot(a[0], a[1]), metallic::hypot(b[0], b[1]));
        let side = self.side();
        if let Curve::Line { .. } = curve {
            let across = metallic::hypot(b[0] - a[0], b[1] - a[1]);
            if along_a_radius(a, b) {
                // Along the tool, or straight in or out: C stays, but on the
                // axis it first brings the line under the tool.
                if ra < SAME && rb >= SAME {
                    let (_, c) = self.face_joints(seat, b, self.check.c(), side)?;
                    self.turn_in_place(seat, c)?;
                }
                if seat.holes && across < SAME {
                    self.clamp(true)?;
                }
                let (from, c) = (self.check.tip(), self.check.c());
                let through = ra >= SAME && rb >= SAME && a[0] * b[0] + a[1] * b[1] < 0.;
                let far = if through { -side * rb } else { side * rb };
                let length = distance(a, b);
                if through && far < self.job.machine.x_travel_mm[0] {
                    // X cannot follow past the centre: in to it, the work
                    // turned half round under the tool, and out again.
                    let share = ra / (ra + rb);
                    let centre = [0., 0., a[2] + share * (b[2] - a[2])];
                    self.block(
                        seat,
                        motion.kind,
                        straight(from, centre),
                        [c, c],
                        Some((length * share, feed)),
                    )?;
                    let (x, c) = self.face_joints(seat, b, c, side)?;
                    self.turn_in_place(seat, c)?;
                    return self.block(
                        seat,
                        motion.kind,
                        straight(centre, [x, 0., b[2]]),
                        [c, c],
                        Some((length * (1. - share), feed)),
                    );
                }
                let to = [if rb < SAME { 0. } else { far }, 0., b[2]];
                return self.block(
                    seat,
                    motion.kind,
                    straight(from, to),
                    [c, c],
                    Some((length, feed)),
                );
            }
        }
        // The lathe's own path, X and C linear, keeps to the curve: (3.4) and
        // the curve's distance from its chord. A line is cut where every line
        // along it is (`face_places`); what still strays is halved.
        let prepared = curve.prepare(self.job.sweep.tolerance_mm)?;
        let kinematics = self.check.kinematics(Station::Axial).clone();
        let mut places = match curve {
            Curve::Line { .. } => face_places(&kinematics, a, b, self.job.tolerance_mm)?,
            _ => vec![],
        }
        .into_iter()
        .peekable();
        let (mut s, mut share) = (0., 1.);
        while s < 1. {
            let from = Joints {
                linear_mm: self.check.tip(),
                rotary_rad: [self.check.c(), 0.],
            };
            let (end, to) = loop {
                let most = places.peek().copied().unwrap_or(1.);
                let end = if s + share >= most { most } else { s + share };
                let p = prepared.position(end)?;
                let (x, c) = self.face_joints(seat, p, from.rotary_rad[0], side)?;
                let to = Joints {
                    linear_mm: [x, 0., p[2]],
                    rotary_rad: [c, 0.],
                };
                let strays =
                    kinematics.block_bounds(&from, &to, 0.).tip_mm + prepared.chord_error(end - s);
                if strays <= self.job.tolerance_mm {
                    break (end, to);
                }
                share /= 2.;
                if share < 2f64.powi(-HALVINGS) {
                    return Err(self.no_block(seat, p));
                }
            };
            let length = prepared.length_mm() * (end - s);
            self.block(
                seat,
                motion.kind,
                straight(from.linear_mm, to.linear_mm),
                [from.rotary_rad[0], to.rotary_rad[0]],
                Some((length, feed)),
            )
            .map_err(|e| self.beside_a_block(seat, e))?;
            s = end;
            if places.next_if(|p| *p <= s).is_some() {
                share = 1.;
            } else {
                share *= 2.;
            }
        }
        Ok(())
    }

    /// Why a shank as wide as its cutter may be refused in a block of C and X.
    fn beside_a_block(&self, seat: &Seat, why: String) -> String {
        let cutter = &seat.tool.tool.cutter;
        let shank = cutter
            .neck
            .as_ref()
            .map_or(cutter.shank_diameter_mm, |n| n.diameter_mm);
        let room = 2. * self.job.tolerance_mm;
        if shank <= cutter.diameter_mm - 2. * room || !why.contains("neck, shank or holder") {
            return why;
        }
        format!(
            "{why}. A block of C and X runs up to tolerance_mm {} beside the cut it is a part of, so above its flutes this tool may rub by twice that on what another cut left: use a cutter whose neck is {} mm slimmer, or the polar or the indexed path, which have no such error",
            self.job.tolerance_mm,
            2. * room
        )
    }

    /// One block in the control's polar mode, which keeps off the spindle's
    /// centre: a move that passes it was taken round it (`centre`, #746), or
    /// is refused here. `curve` is on the face as it lies with C at zero.
    fn polar_block(&mut self, motion: &Motion, seat: &Seat, curve: Curve) -> Result<(), String> {
        let mode = self.job.machine.polar.ok_or("no polar mode is declared")?;
        // C follows the point round the axis: by its angle, over pieces that
        // the axis lies outside of.
        let lines = self.as_lines(&curve)?;
        let mut c = self.check.c();
        let from = c;
        for (a, b) in &lines {
            let near = nearest_to_axis(*a, *b);
            if near <= centre::NEAR * self.job.tolerance_mm {
                let (what, why) = if seat.holes {
                    ("a hole lies on", "")
                } else {
                    (
                        "a cut passes",
                        ", and nothing says that the tool may go round it here, as a row of a pocket does with room to its walls",
                    )
                };
                return Err(format!(
                    "{}: {what} the spindle's centre line (within {near:.4} mm), which a polar mode must not cross (Haas lathe manual 96-8910 rev. T, p. 223: \"Tool paths should never cross the spindle centerline\"){why}; run the operation by C and X (path=\"joints\"), or with C held (path=\"indexed\") on a lathe with a Y axis",
                    seat.operation
                ));
            }
            c = self.face_joints(seat, *b, c, 1.)?.1;
        }
        let length = curve.prepare(self.job.sweep.tolerance_mm)?.length_mm();
        let across = metallic::hypot(
            curve.end()[0] - curve.start()[0],
            curve.end()[1] - curve.start()[1],
        ) > SAME;
        let fed = match motion.feed_mm_min {
            Some(feed) => Some((length, feed)),
            // Straight along the tool a rapid's path is certain.
            None if !across => None,
            None => Some((length, mode.traverse_feed_mm_min)),
        };
        self.block(seat, motion.kind, curve, [from, c], fed)
    }

    /// A move round the diameter as the plan states it, a straight tip line
    /// with the tool's axis turning about the spindle: the joints at its end,
    /// added to the run of moves that is one straight move of the joints.
    fn round(&mut self, motion: &Motion, seat: &Seat) -> Result<(), String> {
        motion.validate_pose_feed(None)?;
        let id = &seat.operation;
        // The plan's z is the tool with C at zero (`Place::Round`).
        let axis = match motion.axis {
            AxisLaw::Fixed => [0., 0., 1.],
            AxisLaw::Turn {
                start,
                about,
                angle_rad,
            } => crate::kinematics::rotate(about, angle_rad, start),
            _ => return Err(format!("{id}: a planned move names no joints")),
        };
        let part = |v: Vec3| [v[2], v[0], v[1]];
        let (axis, tip) = (part(axis), part(motion.curve.end()));
        if axis[2].abs() > SAME {
            return Err(format!(
                "{id}: the tool would lean along the spindle, and C alone cannot make it: the operation's rotary axis must be the spindle (its own y axis)"
            ));
        }
        if !matches!(motion.curve, Curve::Line { .. }) {
            return Err(format!(
                "{id}: a move round the spindle has a straight tip line"
            ));
        }
        let (from, c0) = match &self.run {
            Some(run) => ([run.to[0], run.to[1], run.to[2]], run.to[3]),
            None => (self.check.tip(), self.check.c()),
        };
        let angle = metallic::atan2(axis[1], axis[0]);
        let c = nearest_turn(-self.job.machine.sign() * angle, c0);
        let mut at = turned(tip, -angle);
        if at[1].abs() < SAME {
            at[1] = 0.;
        }
        let to = [at[0], at[1], at[2], c];
        let length = distance(motion.curve.start(), motion.curve.end());
        let (start, start_c) = (self.check.tip(), self.check.c());
        let begin = [start[0], start[1], start[2], start_c];
        // One straight move so far while the last end lies on the line from
        // where it began to the new end.
        let one = self.run.as_ref().is_some_and(|run| {
            let share = |i: usize| (to[i] - begin[i], run.to[i] - begin[i]);
            let (whole, part) = (0..4)
                .map(share)
                .max_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
                .unwrap_or((0., 0.));
            let t = if whole == 0. { 0. } else { part / whole };
            run.kind == motion.kind
                && run.feed_mm_min == motion.feed_mm_min
                && (0. ..1.).contains(&t)
                && (0..4).all(|i| {
                    let (whole, part) = share(i);
                    (t * whole - part).abs() <= 100. * SAME
                })
        });
        if one {
            if let Some(run) = &mut self.run {
                run.to = to;
                run.length += length;
            }
            return Ok(());
        }
        self.end_run(seat)?;
        if from == [to[0], to[1], to[2]] && c0 == c {
            return Ok(());
        }
        self.run = Some(Run {
            kind: motion.kind,
            feed_mm_min: motion.feed_mm_min,
            to,
            length,
        });
        Ok(())
    }

    /// Writes the run of moves round the diameter as one block.
    fn end_run(&mut self, seat: &Seat) -> Result<(), String> {
        let Some(run) = self.run.take() else {
            return Ok(());
        };
        let (from, c0) = (self.check.tip(), self.check.c());
        let ([x, y, z, c], end) = (run.to, [run.to[0], run.to[1], run.to[2]]);
        if y != 0. && self.job.machine.y_travel_mm.is_none() {
            return Err(format!(
                "{}: the tool stands {y:.3} mm beside the spindle's centre line here (a radial wall is finished so), and the lathe has no Y axis; leave the walls parallel to the tool",
                seat.operation
            ));
        }
        // In the control's mode a rapid's path across is not stated: such a
        // move is fed. Along the tool it is certain.
        let across = z != from[2] || c != c0 || y != from[1];
        let traverse = match seat.lay {
            Lay::Round(RoundPath::Cylindrical { .. }) if across => self.job.machine.cylindrical,
            _ => None,
        };
        let feed = run.feed_mm_min.or(traverse.map(|m| m.traverse_feed_mm_min));
        match feed {
            Some(feed) => {
                let length = if run.length > 0. {
                    run.length
                } else {
                    (x - from[0]).abs()
                };
                self.block(
                    seat,
                    run.kind,
                    straight(from, end),
                    [c0, c],
                    Some((length, feed)),
                )
            }
            None => self.rapid(seat, MoveKind::Rapid, end, c),
        }
    }

    /// [`CentrelinePasses`]: down and along, level by level, from the end
    /// each level finishes at. Returns where it ends in the plan.
    fn centreline(&mut self, op: &CentrelinePasses, seat: &Seat) -> Result<Vec3, String> {
        let id = &op.id;
        let cutter = &seat.tool.tool.cutter;
        let numbers = [
            op.z_from_mm,
            op.z_to_mm,
            op.top_radius_mm,
            op.floor_radius_mm,
            op.stepdown_mm,
            op.clearance_radius_mm,
        ];
        if numbers.iter().any(|v| !(v.is_finite() && v.abs() <= 1e6)) {
            return Err(format!("{id}: every length must be finite"));
        }
        let depth = op.top_radius_mm - op.floor_radius_mm;
        let run = (op.z_to_mm - op.z_from_mm).abs();
        for (wrong, why) in [
            (depth <= 0., "floor_radius_mm must be below top_radius_mm"),
            (op.stepdown_mm <= 0., "stepdown_mm must be positive"),
            (run <= SAME, "z_from_mm and z_to_mm must differ"),
            (
                op.clearance_radius_mm <= op.top_radius_mm,
                "clearance_radius_mm must be above top_radius_mm",
            ),
            (
                self.home[0] < op.clearance_radius_mm,
                "the start position's radius must be at or above clearance_radius_mm",
            ),
            (
                depth > cutter.cutting_length_mm,
                "the depth from top_radius_mm to floor_radius_mm is more than the cutter's cutting length",
            ),
            (
                !(op.feed_mm_min.is_finite() && op.feed_mm_min > 0.)
                    || !(op.plunge_feed_mm_min.is_finite() && op.plunge_feed_mm_min > 0.)
                    || !(op.spindle_rpm.is_finite() && op.spindle_rpm > 0.),
                "feeds and spindle_rpm must be positive and finite",
            ),
            (
                op.ramp_angle_rad
                    .is_some_and(|a| !(a.is_finite() && a > 0. && a < FRAC_PI_2)),
                "the ramp angle must be between 0 and 90 degrees",
            ),
        ] {
            if wrong {
                return Err(format!("{id}: {why}"));
            }
        }
        self.check.milled_stock()?;
        self.check.look_along(seat.tool.station)?;
        self.side_event(
            id,
            Event::Spindle {
                rpm: op.spindle_rpm,
                direction: SpindleDirection::Cw,
            },
            false,
        )?;
        self.side_event(id, Event::Coolant { mode: op.coolant }, false)?;
        // Each entry: where to, how, and at what feed.
        let mut moves: Vec<(Vec3, MoveKind, Option<f64>)> = vec![
            ([0., op.z_from_mm, self.home[0]], MoveKind::Rapid, None),
            (
                [0., op.z_from_mm, op.clearance_radius_mm],
                MoveKind::Rapid,
                None,
            ),
        ];
        let ends = [op.z_from_mm, op.z_to_mm];
        let mut here = 0;
        let levels = (depth / op.stepdown_mm - SAME).ceil().max(1.) as usize;
        let (cut, plunge) = (Some(op.feed_mm_min), Some(op.plunge_feed_mm_min));
        let mut height = op.top_radius_mm;
        if op.ramp_angle_rad.is_some() {
            moves.push(([0., ends[here], height], MoveKind::Plunge, plunge));
        }
        for level in 1..=levels {
            let floor = if level == levels {
                op.floor_radius_mm
            } else {
                op.top_radius_mm - depth * level as f64 / levels as f64
            };
            match op.ramp_angle_rad {
                None => moves.push(([0., ends[here], floor], MoveKind::Plunge, plunge)),
                Some(angle) => {
                    let drop = height - floor;
                    let slopes =
                        (drop / (run * metallic::tan(angle)) - SAME).ceil().max(1.) as usize;
                    for k in 1..=slopes {
                        here = 1 - here;
                        let at = if k == slopes {
                            floor
                        } else {
                            height - drop * k as f64 / slopes as f64
                        };
                        moves.push(([0., ends[here], at], MoveKind::Cut, cut));
                    }
                }
            }
            // Along the level's floor.
            here = 1 - here;
            moves.push(([0., ends[here], floor], MoveKind::Cut, cut));
            height = floor;
        }
        moves.push((
            [0., ends[here], op.clearance_radius_mm],
            MoveKind::Retract,
            cut,
        ));
        let mut at = self.plan_home(seat);
        for (to, kind, feed_mm_min) in moves {
            if distance(at, to) < SAME {
                continue;
            }
            if kind == MoveKind::Plunge
                && !cutter.center_cutting
                && op.ramp_angle_rad.is_none()
                && !self
                    .check
                    .clear_of_stock(seat.tool.station, &on_diameter(&straight(at, to)))?
            {
                return Err(format!(
                    "{id}: {:?} does not cut at its centre, so it cannot plunge into the stock at z {:.3}: give a ramp angle, or start the passes off the part",
                    seat.tool.tool.id, to[1]
                ));
            }
            let motion = Motion {
                id: 1,
                operation: id.clone(),
                tool: op.tool.clone(),
                kind,
                curve: straight(at, to),
                feed_mm_min,
                axis: AxisLaw::Fixed,
            };
            self.lower(&motion, seat)?;
            at = to;
        }
        self.reports.push(json!({
            "id": id,
            "report": {
                "strategy": "centreline_passes",
                "levels": levels,
                "depth_mm": depth,
                "width_mm": cutter.diameter_mm,
            },
        }));
        Ok(at)
    }
}

/// The highest a body of revolution stands over a cell of a plan on the
/// diameter: `across` the spindle's centre line and `along` the spindle.
/// `tops` are its [z0, z1, radius] (`TurnStock::outer_top`). A circle of
/// radius r is sqrt(r^2 - d^2) high at the distance d from its middle.
fn body_top(tops: &[[f64; 3]], across: [f64; 2], along: [f64; 2]) -> f64 {
    let near = if across[0] <= 0. && across[1] >= 0. {
        0.
    } else {
        across[0].abs().min(across[1].abs())
    };
    tops.iter()
        .filter(|t| t[2] >= near && t[0] < along[1] + SAME && t[1] > along[0] - SAME)
        // One place up: the root of a square may round below its side.
        .map(|t| ((t[2] - near) * (t[2] + near)).sqrt().next_up())
        .fold(f64::NEG_INFINITY, f64::max)
}
/// The operation as fine boring, when it is that.
fn fine_bored(op: &MillTurnOperation) -> Option<&ReamingOperation> {
    match op {
        MillTurnOperation::Mill { operation, .. } => match &**operation {
            Operation::Reaming(bore) if bore.fine_bore.is_some() => Some(bore),
            _ => None,
        },
        _ => None,
    }
}

/// Whether the line from `a` to `b` runs along the tool, or straight to or
/// from the spindle's axis: C stays.
fn along_a_radius(a: Vec3, b: Vec3) -> bool {
    let across = metallic::hypot(b[0] - a[0], b[1] - a[1]);
    across < SAME || (a[0] * b[1] - a[1] * b[0]).abs() <= SAME * across
}

/// Where along the line from `a` to `b` on the face the blocks of C and X that
/// keep within `tolerance` of it end: shares of it, in order, without its own
/// ends. They are places of the line itself, counted from its point nearest
/// the spindle, each as far from the last as the tolerance lets it. So every
/// cut along one line, whichever part of it and whichever way, is made of the
/// same blocks, but for the first and the last: a level runs where the one
/// above ran, and a wall cut in levels has no steps.
fn face_places(
    kinematics: &PreparedKinematics,
    a: Vec3,
    b: Vec3,
    tolerance: f64,
) -> Result<Vec<f64>, String> {
    let length = metallic::hypot(b[0] - a[0], b[1] - a[1]);
    let way = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
    let apart = (a[0] * b[1] - a[1] * b[0]).abs() / length;
    // Places of `a` and `b` from the nearest point.
    let [from, to] = [a, b].map(|p| p[0] * way[0] + p[1] * way[1]);
    let at = |t: f64| Joints {
        linear_mm: [metallic::hypot(apart, t), 0., 0.],
        rotary_rad: [metallic::atan2(t, apart), 0.],
    };
    // (A hair less, so that no rounding makes one of them stray.)
    let tolerance = tolerance * (1. - 1e-6);
    let strays = |t: f64, u: f64| kinematics.block_bounds(&at(t), &at(u), 0.).tip_mm > tolerance;
    let farthest = from.abs().max(to.abs());
    let (mut places, mut t) = (vec![0.], 0f64);
    while t < farthest {
        // The first step is one the tolerance allows wherever the line is.
        let mut step = 1e-3 * apart.max(t);
        let mut halved = 0;
        while strays(t, t + step) {
            step /= 2.;
            halved += 1;
            if halved > HALVINGS {
                return Ok(vec![]);
            }
        }
        while t + step < 2. * farthest + apart && !strays(t, t + 2. * step) {
            step *= 2.;
        }
        let (mut low, mut high) = (step, 2. * step);
        for _ in 0..40 {
            let middle = (low + high) / 2.;
            if strays(t, t + middle) {
                high = middle;
            } else {
                low = middle;
            }
        }
        t += low;
        places.push(t);
    }
    // The same both ways from the middle, in the order the cut meets them.
    let mut shares: Vec<f64> = places
        .iter()
        .flat_map(|t| [*t, -*t])
        .filter(|t| t - from > SHORT_BLOCK_MM && to - t > SHORT_BLOCK_MM)
        .map(|t| (t - from) / (to - from))
        .collect();
    shares.sort_by(f64::total_cmp);
    shares.dedup();
    Ok(shares)
}

fn straight(start: Vec3, end: Vec3) -> Curve {
    Curve::Line { start, end }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_cut_along_one_line_of_the_face_has_the_same_blocks() {
        let lathe: LatheAxes = serde_json::from_value(json!({
            "c": {"positive_about_z": true, "max_rate_rad_s": 10.}, "x_travel_mm": [-50., 200.],
            "z_travel_mm": [-100., 100.], "rapid_mm_min": [1e4, 1e4, 1e4], "max_feed_mm_min": 5e3,
        }))
        .unwrap();
        let machine = lathe.kinematics(Station::Axial).prepare().unwrap();
        let tolerance = 0.005;
        for (apart, angle) in [(12., 0.), (0.3, 1.1), (45., -2.), (1e-3, 0.4)] {
            let (s, c) = f64::sin_cos(angle);
            let at = |t: f64| [t * c - apart * s, t * s + apart * c, -5.];
            // Where the blocks end, as places of the line.
            let ends = |from: f64, to: f64| -> Vec<f64> {
                face_places(&machine, at(from), at(to), tolerance)
                    .unwrap()
                    .iter()
                    .map(|share| from + share * (to - from))
                    .collect()
            };
            let whole = ends(-30., 40.);
            assert!(whole.iter().any(|t| t.abs() < 1e-9), "{whole:?}");
            assert!(whole.windows(2).all(|w| w[0] < w[1]));
            for (from, to) in [(-30., 3.), (-7.3, 21.), (40., -30.), (12., 5.), (2., 40.)] {
                let (lo, hi) = (f64::min(from, to), f64::max(from, to));
                let mut part = ends(from, to);
                part.sort_by(f64::total_cmp);
                let of_whole: Vec<f64> = whole
                    .iter()
                    .copied()
                    .filter(|t| *t > lo && *t < hi)
                    .collect();
                assert_eq!(part.len(), of_whole.len(), "{from} {to}");
                assert!(
                    part.iter()
                        .zip(&of_whole)
                        .all(|(a, b)| (a - b).abs() < 1e-9)
                );
            }
            // Each within the tolerance, and none shorter than it need be.
            let strays = |a: f64, b: f64| {
                let joints = |t: f64| Joints {
                    linear_mm: [metallic::hypot(apart, t), 0., 0.],
                    rotary_rad: [metallic::atan2(t, apart), 0.],
                };
                machine.block_bounds(&joints(a), &joints(b), 0.).tip_mm
            };
            for w in whole.windows(2) {
                let off = strays(w[0], w[1]);
                assert!(off <= tolerance && off > 0.99 * tolerance, "{w:?} {off}");
            }
        }
    }
}
