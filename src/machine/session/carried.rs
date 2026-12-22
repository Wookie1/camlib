//! The posted program on a machine with rotary joints (#3).
//!
//! The program is in its setup's coordinates, which `Program.frame` places in
//! the part's, tilted or not. The part, its fixtures and its stock ride on
//! the last work side joint and the tool on the last head side joint, so a
//! decoded position is the linear joints that `docs/multi-axis.md` (2.4)
//! gives at the rotary joints' present values. Every pair of bodies is then
//! proven apart over the whole move by `machine::rotary`, whatever the law
//! the controller runs: axes held, the tip on a line while the axes turn,
//! every joint linear, or each axis on its own in a rapid.
use super::*;
use crate::machine::{
    geometry::cross,
    rotary::{
        Loose, Meeting, Query, Rigid, Role, STILL_MM, STILL_RAD, StockTree, Target, Track, between,
        corners, mapped, norm, place_of,
    },
};
use crate::{
    dexel::DexelStock,
    indexed::Bored,
    kinematics::{Joints, Kinematics, PoseMove, Side, angle_between},
    motion::AxisLaw,
    travel::{ArcGap, Calibration, Outside, Travel},
};
use serde::de::DeserializeOwned;
use serde_json::Value;
use std::f64::consts::TAU;

/// Numeric safety: a decoded move starts at the rotary position the last one
/// ended at, up to the rounding of a conversion from degrees.
const JOINED_RAD: f64 = 1e-9;

/// What the rotary joints add to a session.
pub(super) struct Carried {
    /// The setup's coordinates in the part's.
    frame: WorkFrame,
    /// The run cuts the stock its job's setups share, in the part's
    /// coordinates. Otherwise the stock is in the setup's.
    shared: bool,
    /// What the setup's cuts along the tool axis have emptied of it.
    bored: Bored,
    /// The tool's own coordinates in the machine's at rotary zero.
    tool: Rigid,
    rotary: [f64; 2],
    /// A turning run: the work side joints are its spindle, which turns.
    spinning: bool,
    /// How far a decoded feed may be from the planned one.
    feed_tolerance: f64,
    /// The time the posted blocks give the move being checked, when they
    /// state one.
    seconds: Option<f64>,
    /// The stock's enclosing boxes and how many moves were made before them.
    tree: Option<(u64, StockTree)>,
}
/// A finding before it is attributed.
struct Draft {
    status: Status,
    kind: &'static str,
    bodies: [String; 2],
    fraction: f64,
    detail: String,
}
/// Where a move leaves the machine.
struct Reached {
    axes: Vec3,
    exact: [Option<f64>; 3],
    rotary: [f64; 2],
}
/// One way the machine may run a move, and how loosely it is known.
struct Run<'a> {
    track: Track<'a>,
    loose: Loose,
}
/// A decoded move in joints.
struct Decoded<'a> {
    motion: &'a Motion,
    /// The tip's curve, where the joints are held and it runs an arc or the
    /// tool stands along the setup's Z. (A move that only turns may have a
    /// tip that stands still, which is no curve.)
    curve: Option<&'a PreparedCurve>,
    joints: [Joints; 2],
    law: Law,
    exact: [[Option<f64>; 3]; 2],
    gauge: Vec3,
    /// The axes move independently (a rapid that is so declared).
    free: bool,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Law {
    Fixed,
    TipLine,
    Joints,
}
impl Decoded<'_> {
    fn rotary(&self) -> [[f64; 2]; 2] {
        self.joints.map(|j| j.rotary_rad)
    }
    fn ends(&self) -> [Vec3; 2] {
        [self.motion.curve.start(), self.motion.curve.end()]
    }
}

fn read<T: DeserializeOwned>(value: &Value, key: &str) -> Option<T> {
    serde_json::from_value(value.get(key)?.clone()).ok()
}
/// The post turned the axes by its own declaration of the machine. A check
/// against another one would prove nothing.
fn same_kinematics(posted: &Value, declared: &Kinematics) -> Result<(), String> {
    let differ = |what: String| {
        Err(format!(
            "the posting machine's kinematics differ from the crash model's in {what}: declare the same Kinematics in both"
        ))
    };
    let joints = posted
        .get("joints")
        .and_then(Value::as_array)
        .map_or(&[][..], Vec::as_slice);
    if joints.len() != declared.joints.len() {
        return differ("the number of rotary joints".into());
    }
    for (p, d) in joints.iter().zip(&declared.joints) {
        let same = read::<String>(p, "word").as_ref() == Some(&d.word)
            && read::<Side>(p, "side") == Some(d.side)
            && read::<Vec3>(p, "axis") == Some(d.axis)
            && read::<Vec3>(p, "point_mm") == Some(d.point_mm);
        if !same {
            return differ(format!("rotary joint {}", d.word));
        }
    }
    if read::<Vec3>(posted, "tool_axis") != Some(declared.tool_axis) {
        return differ("tool_axis".into());
    }
    if read::<Vec3>(posted, "gauge_mm").unwrap_or([0.; 3]) != declared.gauge_mm {
        return differ("gauge_mm".into());
    }
    if read::<WorkFrame>(posted, "part_to_machine").as_ref() != Some(&declared.part_to_machine) {
        return differ("part_to_machine".into());
    }
    Ok(())
}

impl Carried {
    /// None for a machine without declared kinematics.
    pub fn new(
        prepared: &Prepared,
        frame: &WorkFrame,
        shared: bool,
        turning: bool,
        machine: &Value,
    ) -> Result<Option<Self>, String> {
        let (model, rig) = (&prepared.model, &prepared.rig);
        let Some(declared) = &model.kinematics else {
            return Ok(None);
        };
        if let Some(posted) = machine.get("kinematics").filter(|v| !v.is_null()) {
            same_kinematics(posted, declared)?;
        }
        if turning {
            // The turned stock is a body of revolution about the setup's Z.
            let placed = rig.place.after(&Rigid::of(frame));
            for t in &rig.turns[..rig.work] {
                if t.distance(placed.shift) > model.options.tolerance_mm
                    || norm(cross(t.axis, placed.turn[2])) > 1e-9
                {
                    return Err(format!(
                        "a turning setup turns about its Z, and rotary joint {} does not: place the setup on the spindle's axis",
                        t.word
                    ));
                }
            }
        }
        // Where the joints stand at the start: the model's word, or the
        // posted setup's. Two that differ are a mistake in one of them.
        let posted: Option<[f64; 2]> = machine
            .get("rotary_setup")
            .and_then(|s| read::<Vec<f64>>(s, "start_rotary_deg"))
            .map(|v| std::array::from_fn(|k| v.get(k).map_or(0., |a| a.to_radians())));
        let start = match (model.initial_rotary_rad, posted) {
            (Some(a), Some(b)) => {
                if (0..2).any(|k| (a[k] - b[k]).abs() > JOINED_RAD) {
                    return Err(format!(
                        "the crash model starts at {} and the posted program at {}: declare one start",
                        rig.angles(&a),
                        rig.angles(&b)
                    ));
                }
                a
            }
            (a, b) => a.or(b).unwrap_or([0.; 2]),
        };
        Ok(Some(Self {
            frame: frame.clone(),
            shared,
            bored: Bored::default(),
            tool: if turning { Rigid::identity() } else { rig.tool },
            rotary: start,
            spinning: turning && rig.work > 0,
            feed_tolerance: read::<f64>(machine, "feed_tolerance_mm_min").unwrap_or(0.),
            seconds: None,
            tree: None,
        }))
    }
    pub fn tool(&self) -> &Rigid {
        &self.tool
    }
    /// Where the rotary joints stand.
    pub fn rotary(&self) -> [f64; 2] {
        self.rotary
    }
    /// The time the next move's blocks state.
    pub fn state_time(&mut self, seconds: Option<f64>) -> Result<(), String> {
        if seconds.is_some_and(|t| !t.is_finite() || t <= 0.) {
            return Err("a posted move's time must be positive and finite".into());
        }
        self.seconds = seconds;
        Ok(())
    }
    /// The linear joints as a rigid image of the program's coordinates with
    /// the rotary joints at `rotary`, and what the tool adds.
    fn placed(&self, prepared: &Prepared, rotary: &[f64; 2], gauge: Vec3) -> (WorkFrame, Vec3) {
        let rig = &prepared.rig;
        rig.placement(&self.frame, rotary, rig.tip_zero(&self.tool, gauge))
    }
    pub fn placement(&self, prepared: &Prepared, gauge: Vec3) -> (WorkFrame, Vec3) {
        self.placed(prepared, &self.rotary, gauge)
    }
    /// The calibration interval of commanded positions, rotary joints held.
    fn error(&self, prepared: &Prepared, rotary: &[f64; 2], gauge: [Vec3; 2]) -> [Vec3; 2] {
        let m = &prepared.model;
        Loose::position(
            &[m.work_error_min_mm, m.work_error_max_mm],
            &gauge,
            &prepared.rig.held(&self.tool, rotary),
        )
    }
    pub fn position_error(&self, prepared: &Prepared, gauge: [Vec3; 2]) -> [Vec3; 2] {
        self.error(prepared, &self.rotary, gauge)
    }
    /// A shape of a body carried by `from` in the coordinates of what the
    /// tool rides on, as the machine stands.
    pub fn beside_tool(&self, prepared: &Prepared, from: Carrier, shape: &Shape) -> Shape {
        let rig = &prepared.rig;
        let into = rig
            .turned(rig.spindle(), &self.rotary)
            .inverse()
            .after(&rig.turned(from, &self.rotary));
        shape.transformed(|p| into.point(p), |v| into.direction(v))
    }
}

/// What a report on a machine with rotary joints covers.
pub(super) fn scope() -> Vec<String> {
    vec![
        "Declared machine with rotary joints, nominal decoded paths: setups in any frame of the part, moves whose tool axis is held, whose tip runs a line while the rotary joints turn, or whose joints are all linear; rotary travel and rates against the declaration".into(),
        "Convex body unions translate and turn with their declared joints; fixtures and stock ride on the last work side joint. Every pair is proven apart over the whole move from its place in the middle of a piece and a bound on how far the piece moves it. Tool solids and lathe stock use conservative outer enclosures; unresolved enclosure contact refuses export".into(),
        "Rapids and index moves follow the declared rapid_mode: with axis_independent every combination of axis positions between their ends is examined, rotary axes included".into(),
        "The joints' axes, points and the tool's direction are taken as declared: their calibration is not part of the declared interval. Tool changers are covered only by caller-certified complete swept envelopes; actual setup mistakes and servo/blending deviations are not inferred".into(),
        "Rotary rates of a fed move are held to the time its posted blocks state (inverse time, or degrees a minute), or to its feed along the tip's path; a fed turn that states neither is uncertain. G53 is read as the machine position it names; G28/G30 and controller homing blocks are rejected by the independent decoder; controller-internal tool-change/end motion holds the rotary joints and must be fully declared in the bound routes".into(),
    ]
}

/// The model with its fixtures in the setup's coordinates, where a
/// height-field stock is, for the check that they grip it.
pub(super) fn in_setup(model: &Model, frame: &WorkFrame) -> Result<Model, String> {
    let mut model = model.clone();
    if *frame == WorkFrame::identity() {
        return Ok(model);
    }
    let back = Rigid::of(frame).inverse();
    // Numeric safety: a quarter turn's entries are 0 and 1 up to rounding.
    let square = back
        .turn
        .iter()
        .flatten()
        .all(|v| v.abs() <= 1e-12 || (v.abs() - 1.).abs() <= 1e-12);
    for b in &mut model.bodies {
        if b.mount != Mount::Workpiece {
            continue;
        }
        let asks = model
            .allowed_contacts
            .iter()
            .any(|a| a.min_contact_mm2.is_some() && a.bodies.contains(&b.id));
        if asks && !square {
            return Err(format!(
                "{} declares min_contact_mm2, which is measured along the setup's axes, and this setup is not square to the part it is declared in: check the grip in a setup that is",
                b.id
            ));
        }
        for s in b
            .solids
            .iter_mut()
            .chain(b.indexed_solids.values_mut().flatten())
        {
            let vertices = match s {
                Solid::Box { min_mm, max_mm } => corners(*min_mm, *max_mm).to_vec(),
                Solid::ConvexMesh { vertices_mm, .. } => vertices_mm.clone(),
            };
            // Only the bounds are read, and those of a square setup's boxes
            // are the boxes themselves.
            *s = Solid::ConvexMesh {
                vertices_mm: vertices.into_iter().map(|p| back.point(p)).collect(),
                triangles: vec![],
            };
        }
    }
    Ok(model)
}

impl Session {
    fn carried(&self) -> Result<&Carried, String> {
        self.carried
            .as_ref()
            .ok_or_else(|| "the machine declares no kinematics".into())
    }
    fn attribute(&mut self, drafts: Vec<Draft>, at: &Attribution) -> Result<(), String> {
        for d in drafts {
            self.finding(d.status, d.kind, d.bodies, d.fraction, d.detail, at)?;
        }
        Ok(())
    }
    /// Take the stock's boxes out while a check that may renew them runs.
    fn take_tree(&mut self) -> Option<(u64, StockTree)> {
        self.carried.as_mut().and_then(|c| c.tree.take())
    }
    fn keep_tree(&mut self, tree: Option<(u64, StockTree)>) {
        if let Some(c) = &mut self.carried {
            c.tree = tree;
        }
    }

    /// One decoded move on a machine with rotary joints.
    pub(super) fn carried_motion(
        &mut self,
        motion: Motion,
        mut at: Attribution,
        commanded: [bool; 3],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        at.motion = Some(motion.id);
        let mut drafts = vec![];
        let mut tree = self.take_tree();
        let reached = self.examine(&motion, commanded, &mut tree, &mut drafts, cancel);
        self.keep_tree(tree);
        // What was found before a check ran out is still found.
        self.attribute(drafts, &at)?;
        let reached = reached?;
        if self.replay.manifest().turning.is_some() {
            self.replay.push_turn_replayed(motion, LIMIT, cancel)?;
        } else {
            self.replay
                .push_checked_motion(motion.clone(), LIMIT, cancel)?;
            if let Some(c) = &mut self.carried {
                c.bored.record(&motion);
            }
        }
        self.axes = reached.axes;
        self.exact = reached.exact;
        if let Some(c) = &mut self.carried {
            c.rotary = reached.rotary;
            c.seconds = None;
        }
        self.report.decoded_motions += 1;
        Ok(())
    }

    /// A route between declared machine positions, or (`bodies` given) those
    /// bodies as the machine stands. The rotary joints are held.
    pub(super) fn carried_route(
        &mut self,
        to: Vec3,
        independent: bool,
        bodies: Option<Vec<Placed>>,
        at: &Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let held = self.carried()?.rotary;
        self.carried_joints(to, held, independent, bodies, at, cancel)
    }
    /// The same with the rotary joints turning to `rotary`.
    fn carried_joints(
        &mut self,
        to: Vec3,
        rotary: [f64; 2],
        independent: bool,
        bodies: Option<Vec<Placed>>,
        at: &Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let mut drafts = vec![];
        let mut tree = self.take_tree();
        let result = self.examine_route(
            (to, rotary),
            independent,
            bodies,
            &mut tree,
            &mut drafts,
            cancel,
        );
        self.keep_tree(tree);
        self.attribute(drafts, at)?;
        result
    }
    /// Blocks in machine coordinates before the program has a tool: the
    /// retract and the first turn, from where the model says the machine
    /// stands.
    pub(super) fn axis_move(
        &mut self,
        to: &crate::post::AxisMove,
        at: &Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        self.failed = true;
        let (c, m) = (self.carried()?, &self.prepared.model);
        let (from, held) = (self.axes, c.rotary);
        let linear: Vec3 = std::array::from_fn(|k| to.linear_mm[k].unwrap_or(from[k]));
        let rotary: [f64; 2] = std::array::from_fn(|k| to.rotary_rad[k].unwrap_or(held[k]));
        if linear.iter().chain(&rotary).any(|v| !v.is_finite()) {
            return Err("a move in machine coordinates needs finite positions".into());
        }
        if (0..2).any(|k| k >= self.prepared.rig.turns.len() && rotary[k] != 0.) {
            return Err(
                "the program turns a rotary joint the crash model's kinematics do not declare"
                    .into(),
            );
        }
        if c.spinning && rotary != held {
            return Err(
                "the program positions a rotary joint during turning, while the spindle turns it"
                    .into(),
            );
        }
        let independent = to.independent || m.rapid_mode == RapidMode::AxisIndependent;
        self.carried_joints(linear, rotary, independent, None, at, cancel)?;
        for (exact, declared) in self.exact.iter_mut().zip(to.linear_mm) {
            if declared.is_some() {
                *exact = declared;
            }
        }
        self.axes = linear;
        if let Some(c) = &mut self.carried {
            c.rotary = rotary;
        }
        self.failed = false;
        Ok(())
    }
    fn examine_route(
        &self,
        (to, turned): (Vec3, [f64; 2]),
        independent: bool,
        bodies: Option<Vec<Placed>>,
        tree: &mut Option<(u64, StockTree)>,
        out: &mut Vec<Draft>,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let (c, rig, m) = (self.carried()?, &self.prepared.rig, &self.prepared.model);
        let mut work = Budget {
            remaining: m.options.max_axis_tests,
            cancel,
        };
        let joints = [(self.axes, c.rotary), (to, turned)].map(|(linear_mm, rotary_rad)| Joints {
            linear_mm,
            rotary_rad,
        });
        if bodies.is_none() {
            // Declared machine-axis positions: exact, no calibration.
            let travel = self.axis_travel(0.);
            let found = [(0., self.axes), (1., to)]
                .into_iter()
                .find_map(|(s, axes)| {
                    crate::travel::axes_outside(&travel, axes).map(|found| Outside {
                        fraction: s,
                        ..found
                    })
                });
            out.extend(found.map(|f| self.travel_draft(&f)));
            if turned != c.rotary {
                out.extend(self.rotary_travel(&[c.rotary, turned]));
            }
        }
        let gauge = match &self.active {
            Some(t) => gauge_error(self.calibration(t)?),
            None => [[0.; 3]; 2],
        };
        let mut track = Track::joints(&joints[0], &joints[1], independent);
        let mut rotary = [c.rotary, turned];
        if c.spinning {
            track = track.spinning(rig);
            rotary = [[0.; 2], [TAU; 2]];
        }
        let loose = Loose::new(
            rig,
            &c.tool,
            &rotary,
            [m.work_error_min_mm, m.work_error_max_mm],
            gauge,
            [0.; 3],
            true,
            false,
        );
        let moving = to != self.axes || turned != c.rotary;
        let bodies = match bodies {
            Some(b) => b,
            None => self.bodies()?,
        };
        let run = Run { track, loose };
        self.examine_bodies(&bodies, &run, moving, true, tree, out, &mut work)
    }

    fn examine(
        &self,
        motion: &Motion,
        commanded: [bool; 3],
        tree: &mut Option<(u64, StockTree)>,
        out: &mut Vec<Draft>,
        cancel: &impl CancelSignal,
    ) -> Result<Reached, String> {
        let (c, rig, m) = (self.carried()?, &self.prepared.rig, &self.prepared.model);
        motion.validate_pose_feed(None)?;
        if self.active.as_deref() != Some(&motion.tool) {
            return Err("decoded motion has no matching active machine tool".into());
        }
        let gauge_mm = gauge(self.calibration(&motion.tool)?);
        let (law, rotary) = match motion.axis {
            AxisLaw::Fixed => (Law::Fixed, [c.rotary; 2]),
            // An arc with the joints held: the replay cuts it along the
            // tool's own axis, not the setup's Z.
            AxisLaw::Joints { from_rad, to_rad }
                if from_rad == to_rad && !matches!(motion.curve, Curve::Line { .. }) =>
            {
                (Law::Fixed, [from_rad, to_rad])
            }
            AxisLaw::TipLine { from_rad, to_rad } => (Law::TipLine, [from_rad, to_rad]),
            AxisLaw::Joints { from_rad, to_rad } => (Law::Joints, [from_rad, to_rad]),
            AxisLaw::Turn { .. } => {
                return Err(format!(
                    "decoded motion {} turns the tool axis by no joint: a posted move states the machine's rotary joints",
                    motion.id
                ));
            }
        };
        if law != Law::Fixed && c.spinning {
            return Err(format!(
                "decoded motion {} positions a rotary joint during turning, while the spindle turns it",
                motion.id
            ));
        }
        if rotary
            .iter()
            .any(|r| r[rig.turns.len()..].iter().any(|v| *v != 0.))
        {
            return Err(format!(
                "decoded motion {} turns a rotary joint the crash model's kinematics do not declare",
                motion.id
            ));
        }
        if (0..2).any(|k| (rotary[0][k] - c.rotary[k]).abs() > JOINED_RAD) {
            return Err(format!(
                "decoded motion {} starts at {}, and the machine stands at {}",
                motion.id,
                rig.angles(&rotary[0]),
                rig.angles(&c.rotary)
            ));
        }
        let ends = [motion.curve.start(), motion.curve.end()];
        let placed = rotary.map(|r| c.placed(&self.prepared, &r, gauge_mm));
        let joints: [Joints; 2] = std::array::from_fn(|e| Joints {
            linear_mm: add(transform(&placed[e].0, ends[e]), placed[e].1),
            rotary_rad: rotary[e],
        });
        let apart = |k: usize| (self.axes[k] - joints[0].linear_mm[k]).abs();
        if (0..3).any(|k| apart(k) > m.options.tolerance_mm) {
            return Err(
                "decoded motion is not contiguous with machine axes after its declared route"
                    .into(),
            );
        }
        if motion.axis.is_fixed() && !c.spinning {
            // The replay cuts along the setup's Z. The machine has to hold
            // the tool there: off it, the far end of the tool is elsewhere.
            let tool = rig
                .turned(rig.spindle(), &c.rotary)
                .direction(c.tool.turn[2]);
            let off = angle_between(tool, placed[0].0.z);
            let length = self
                .tools
                .get(&motion.tool)
                .ok_or("machine tool missing")?
                .definition()
                .gauge_length_mm;
            if off * length > m.options.spatial_resolution_mm {
                return Err(format!(
                    "decoded motion {} is cut along the setup's Z, and at {} the tool points {:.4}° away from it: index the machine to the setup's tool axis first",
                    motion.id,
                    rig.angles(&c.rotary),
                    off.to_degrees()
                ));
            }
        }
        let line = matches!(motion.curve, Curve::Line { .. });
        let free = motion.kind.is_rapid()
            && motion.feed_mm_min.is_none()
            && m.rapid_mode == RapidMode::AxisIndependent;
        if free && !line {
            return Err("independent-axis rapid must decode as a line endpoint command".into());
        }
        // The axes this move commands: those its blocks name, those it moves
        // and those of an arc's plane, whose extremes are on commanded
        // coordinates. A tip held to its line commands every axis.
        let mut moved = self.affected(commanded);
        for (k, moved) in moved.iter_mut().enumerate() {
            *moved |= law == Law::TipLine
                || (joints[1].linear_mm[k] - joints[0].linear_mm[k]).abs() > STILL_MM;
            if let Curve::Arc { plane, .. } | Curve::Helix { plane, .. } = &motion.curve {
                let f = &placed[0].0;
                let [u, v, _] = plane.axes();
                *moved |= [u, v].iter().any(|&a| [f.x, f.y, f.z][a][k].abs() > 1e-12);
            }
        }
        let rest = std::array::from_fn(|k| self.exact[k].filter(|_| !moved[k]));
        let curve = (law == Law::Fixed)
            .then(|| motion.curve.prepare(m.options.tolerance_mm))
            .transpose()?;
        let d = Decoded {
            motion,
            curve: curve.as_ref(),
            joints,
            law,
            exact: [self.exact, rest],
            gauge: gauge_mm,
            free,
        };
        let mut work = Budget {
            remaining: m.options.max_axis_tests,
            cancel,
        };
        self.examine_travel(&d, out, &mut work)?;
        let runs = self.runs(&d)?;
        let tool_stock = self.examine_tool_stock(&d, &runs, out, cancel)?;
        let bodies = self.bodies()?;
        for run in &runs {
            let before = out.len();
            self.examine_bodies(&bodies, run, true, tool_stock, tree, out, &mut work)?;
            if out.len() > before {
                break;
            }
        }
        Ok(Reached {
            axes: joints[1].linear_mm,
            exact: rest,
            rotary: rotary[1],
        })
    }

    /// The ways the machine may run the move. One, but for a rapid with the
    /// tip held to a line on a machine whose rapids move each axis on its
    /// own: either may be what it does.
    fn runs<'a>(&'a self, d: &Decoded<'a>) -> Result<Vec<Run<'a>>, String> {
        let (c, rig, m) = (self.carried()?, &self.prepared.rig, &self.prepared.model);
        let raw = crate::verification::path_error(d.motion, m.options.tolerance_mm);
        let rotary = d.rotary();
        let gauge_range = gauge_error(self.calibration(&d.motion.tool)?);
        let straight = d.law == Law::Joints
            || d.law == Law::Fixed && matches!(d.motion.curve, Curve::Line { .. });
        let mut out = vec![];
        let mut run = |track: Track<'a>, path: Vec3, lags: bool| {
            let (track, rotary) = if c.spinning {
                (track.spinning(rig), [[0.; 2], [TAU; 2]])
            } else {
                (track, rotary)
            };
            let mut loose = Loose::new(
                rig,
                &c.tool,
                &rotary,
                [m.work_error_min_mm, m.work_error_max_mm],
                gauge_range,
                path,
                false,
                !track.certain(),
            );
            if !lags || c.spinning {
                loose.lag = 0.;
            }
            out.push(Run { track, loose });
        };
        if straight || d.free {
            let [from, to] = &d.joints;
            // A coordinate that is not commanded to move is exact.
            let path = std::array::from_fn(|k| {
                if (to.linear_mm[k] - from.linear_mm[k]).abs() <= STILL_MM {
                    0.
                } else {
                    raw
                }
            });
            run(Track::joints(from, to, d.free), path, true);
        }
        if !straight && let Some(curve) = d.curve {
            let (frame, offset) = c.placed(&self.prepared, &rotary[0], d.gauge);
            let position = move |s: f64| -> Result<Vec3, String> {
                Ok(add(transform(&frame, curve.position(s)?), offset))
            };
            // The declared frame is a rotation up to 1e-12.
            let speed = curve.length_mm() * 1.00000001;
            run(
                Track::along(&rotary, Box::new(position), speed),
                [raw; 3],
                false,
            );
        } else if !straight {
            let tips = d.ends().map(|p| transform(&c.frame, p));
            let tip = rig.tip_zero(&c.tool, d.gauge);
            let (_, speed, _) = rig.tip_line(tips, &rotary, tip);
            let position = move |s: f64| -> Result<Vec3, String> {
                Ok(rig.tip_line_at(&tips, &rotary, tip, s).linear_mm)
            };
            run(
                Track::along(&rotary, Box::new(position), speed),
                [raw; 3],
                false,
            );
        }
        Ok(out)
    }

    /// Whether the replayed height stock is in the program's coordinates. A
    /// shared tri-dexel stock is the part's: its own view reads along the
    /// part's Z, not the tool, unless the run keeps the setup's view of it.
    fn view_along_tool(&self) -> Result<bool, String> {
        let c = self.carried()?;
        Ok(match self.replay.run_stock() {
            RunStock::Height(_) => true,
            RunStock::Turn(_) => false,
            RunStock::Dexel(stock) => {
                !c.shared
                    || c.frame == WorkFrame::identity()
                    || !std::ptr::eq(self.replay.stock()?, stock.view())
            }
        })
    }
    /// The whole assembly shown clear of tri-dexel stock by the kernel that
    /// knows its profile, or by the cut that emptied its way. False: not
    /// shown (its own budget spent included), and other checks decide.
    fn shown_clear(
        &self,
        d: &Decoded<'_>,
        stock: &DexelStock,
        tool: &PreparedAssembly,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let (c, m) = (self.carried()?, &self.prepared.model);
        let machine = self.prepared.rig.prepared.as_ref();
        let sweep = self.replay.manifest().sweep;
        let prove = |motion: &Motion| -> Result<bool, String> {
            let pose = PoseMove::of(
                motion,
                &c.frame,
                m.options.tolerance_mm,
                machine.map(|k| (k, d.gauge[2])),
            )?;
            let pose = if c.shared {
                pose
            } else {
                pose.placed(&Rigid::of(&c.frame).inverse().frame())?
            };
            stock.proves_clear_pose(tool, &pose, sweep, cancel)
        };
        let ceiling = self.replay.stock()?.spec().max_mm[2];
        let lifts = crate::lift::Lifts::new(tool.definition(), sweep.tolerance_mm);
        let open =
            |tip: Vec3| -> Result<bool, String> {
                let view = self.replay.stock()?;
                Ok(self.view_along_tool()?
                    && lifts.as_ref().is_some_and(|l| l.bounds_clear(view, tip)))
            };
        Ok(c.bored
            .clear(tool, d.motion, ceiling, m.options.tolerance_mm, open, prove)
            .unwrap_or(false))
    }
    /// The tool against the stock by the kernels that know its profile.
    /// Returns whether it is still to be examined by its enclosing solids.
    fn examine_tool_stock(
        &self,
        d: &Decoded<'_>,
        runs: &[Run<'_>],
        out: &mut Vec<Draft>,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let m = &self.prepared.model;
        let motion = d.motion;
        // A declared body in place of the assembly is checked by its solids.
        let declared = !self.calibration(&motion.tool)?.body_solids.is_empty();
        let together = !d.free || runs.len() == 1 && runs[0].track.certain();
        if self.replay.manifest().turning.is_some() {
            // The turning kernel checks the insert and holder as it replays.
            return Ok(declared || d.free);
        }
        let tool = self.tools.get(&motion.tool).ok_or("machine tool missing")?;
        let whole = crate::stock_contact::checks_cutter(motion.kind);
        if together {
            if whole
                && let RunStock::Dexel(stock) = self.replay.run_stock()
                && self.shown_clear(d, stock, tool, cancel)?
            {
                return Ok(declared);
            }
            if motion.axis.is_fixed() && self.view_along_tool()? {
                let check = crate::stock_contact::check(
                    self.replay.stock()?,
                    tool,
                    motion,
                    m.options.stock_contact,
                    cancel,
                )?;
                let bodies = || ["@tool".to_string(), "@stock".to_string()];
                for f in check.findings {
                    out.push(Draft {
                        status: f.finding.status,
                        kind: "tool_stock_contact",
                        bodies: bodies(),
                        fraction: 0.,
                        detail: serde_json::to_string(&f).map_err(|e| e.to_string())?,
                    });
                }
                if !check.fully_examined {
                    out.push(Draft {
                        status: Status::Uncertain,
                        kind: "tool_stock_incomplete",
                        bodies: bodies(),
                        fraction: 0.,
                        detail: "native continuous stock check incomplete".into(),
                    });
                }
                return Ok(declared);
            }
        }
        // A cutting move's neck, shank and holder are the sweep kernel's to
        // refuse as it replays the move.
        Ok(declared || whole)
    }

    fn travel_draft(&self, found: &Outside) -> Draft {
        let (status, detail) = self.travel_text(found);
        Draft {
            status,
            kind: "machine_travel",
            bodies: [
                format!("axis_{}", ["x", "y", "z"][found.axis]),
                "travel_limit".into(),
            ],
            fraction: found.fraction,
            detail,
        }
    }
    /// Every joint against its travel, and the rotary ones against their
    /// rates in a fed move of the tip.
    fn examine_travel(
        &self,
        d: &Decoded<'_>,
        out: &mut Vec<Draft>,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<(), String> {
        let (c, rig) = (self.carried()?, &self.prepared.rig);
        let range = gauge_error(self.calibration(&d.motion.tool)?);
        let rotary = d.rotary();
        let travel = self.axis_travel(STILL_MM);
        let interval = |e: [Vec3; 2], offset_mm: Vec3| Calibration {
            offset_mm,
            low_mm: e[0],
            high_mm: e[1],
        };
        work.tick()?;
        let found = match d.law {
            Law::Fixed => {
                let curve = d.curve.ok_or("a held tool needs a tip curve")?;
                let (frame, offset) = c.placed(&self.prepared, &rotary[0], d.gauge);
                let e = c.error(&self.prepared, &rotary[0], range);
                crate::travel::curve_calibrated_exact(
                    &frame,
                    &travel,
                    &interval(e, offset),
                    curve,
                    ArcGap::Executed,
                    d.exact[0],
                    d.exact[1],
                )?
            }
            // Every axis is monotone between its ends, together or not.
            Law::Joints => {
                let mut found: Option<Outside> = None;
                for (e, fraction) in [0., 1.].into_iter().enumerate() {
                    let error = c.error(&self.prepared, &rotary[e], range);
                    let at = crate::travel::point_calibrated_exact(
                        &WorkFrame::identity(),
                        &travel,
                        &interval(error, [0.; 3]),
                        d.joints[e].linear_mm,
                        d.exact[e],
                    );
                    if let Some(at) = at
                        && found.is_none_or(|f| at.certain && !f.certain)
                    {
                        found = Some(Outside { fraction, ..at });
                    }
                }
                found
            }
            Law::TipLine => self.tip_line_travel(d, &travel, range, work)?,
        };
        out.extend(found.map(|f| self.travel_draft(&f)));
        out.extend(self.rotary_travel(&rotary));
        let length = norm(sub(d.ends()[1], d.ends()[0]));
        let Some(feed) = d.motion.feed_mm_min else {
            return Ok(());
        };
        for (k, joint) in rig.turns.iter().enumerate() {
            let turn = (rotary[1][k] - rotary[0][k]).abs();
            if turn <= STILL_RAD {
                continue;
            }
            let (rate, how) = match c.seconds {
                // What the blocks themselves say, whatever the tip does.
                Some(t) => (turn / t, format!("in {t:.6} s")),
                // The slowest feed the posted word may stand for.
                None if length > 0. => (
                    turn * (feed - c.feed_tolerance).max(0.) / length / 60.,
                    format!("in {length:.4} mm at {feed} mm/min"),
                ),
                None => {
                    out.push(Draft {
                        status: Status::Uncertain,
                        kind: "machine_rate",
                        bodies: [format!("axis_{}", joint.word.to_lowercase()), "rate_limit".into()],
                        fraction: 0.,
                        detail: format!(
                            "axis {} turns {:.3}° with the tip still, and the posted blocks state no time for it: its rate is not shown to be within its declared {:.3}°/min",
                            joint.word,
                            turn.to_degrees(),
                            (joint.rate * 60.).to_degrees()
                        ),
                    });
                    continue;
                }
            };
            // A stated time is read from an F word at its last digit.
            let slack = if c.seconds.is_some() { 1e-6 } else { 1e-9 };
            if rate > joint.rate * (1. + slack) {
                out.push(Draft {
                    status: Status::Violation,
                    kind: "machine_rate",
                    bodies: [format!("axis_{}", joint.word.to_lowercase()), "rate_limit".into()],
                    fraction: 0.,
                    detail: format!(
                        "axis {} would turn {:.3}° {how}: {:.3}°/min, above its declared {:.3}°/min; feed this move slower",
                        joint.word,
                        turn.to_degrees(),
                        (rate * 60.).to_degrees(),
                        (joint.rate * 60.).to_degrees()
                    ),
                });
            }
        }
        Ok(())
    }
    /// The rotary joints at the two ends of a move against their travel;
    /// each turns one way between them.
    fn rotary_travel(&self, rotary: &[[f64; 2]; 2]) -> Vec<Draft> {
        let mut out = vec![];
        for (k, joint) in self.prepared.rig.turns.iter().enumerate() {
            let Some([low, high]) = joint.travel else {
                continue;
            };
            // Numeric safety: the rounding of a conversion from degrees.
            let guard = 1e-12 * (1. + low.abs().max(high.abs()));
            let beyond = [(0., rotary[0][k]), (1., rotary[1][k])]
                .into_iter()
                .find(|(_, v)| *v < low - guard || *v > high + guard);
            if let Some((fraction, v)) = beyond {
                out.push(Draft {
                    status: Status::Violation,
                    kind: "machine_travel",
                    bodies: [
                        format!("axis_{}", joint.word.to_lowercase()),
                        "travel_limit".into(),
                    ],
                    fraction,
                    detail: format!(
                        "axis {} at {:.6}° exceeds declared [{:.6}°, {:.6}°] rotary travel",
                        joint.word,
                        v.to_degrees(),
                        low.to_degrees(),
                        high.to_degrees()
                    ),
                });
            }
        }
        out
    }
    /// The linear axes while the tip runs its line and the rotary joints
    /// turn: between two instants each is within an eighth of its
    /// acceleration bound of the line between its two values.
    fn tip_line_travel(
        &self,
        d: &Decoded<'_>,
        travel: &Travel,
        gauge: [Vec3; 2],
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<Option<Outside>, String> {
        let (c, rig, m) = (self.carried()?, &self.prepared.rig, &self.prepared.model);
        let size = |r: &[Vec3; 2]| norm(std::array::from_fn(|k| r[0][k].abs().max(r[1][k].abs())));
        // The calibration error as the joints turn it, whichever way.
        let e = size(&[m.work_error_min_mm, m.work_error_max_mm]) + size(&gauge);
        let interval = Calibration {
            offset_mm: [0.; 3],
            low_mm: [-e; 3],
            high_mm: [e; 3],
        };
        let tips = d.ends().map(|p| transform(&c.frame, p));
        let tip = rig.tip_zero(&c.tool, d.gauge);
        let rotary = d.rotary();
        let identity = WorkFrame::identity();
        let mut uncertain: Option<Outside> = None;
        let mut stack = vec![[0., 1.]];
        while let Some([a, b]) = stack.pop() {
            work.tick()?;
            let ends = [a, b].map(|s| rig.tip_line_at(&tips, &rotary, tip, s));
            for (s, at) in [a, b].into_iter().zip(&ends) {
                let exact = if s == 0. { d.exact[0] } else { d.exact[1] };
                let q = at.linear_mm;
                let found =
                    crate::travel::point_calibrated_exact(&identity, travel, &interval, q, exact)
                        .map(|f| Outside { fraction: s, ..f });
                match found {
                    Some(f) if f.certain => return Ok(Some(f)),
                    Some(f) => {
                        uncertain.get_or_insert(f);
                    }
                    None => {}
                }
            }
            let part = [a, b].map(|s| between(&tips[0], &tips[1], s));
            let turned = [ends[0].rotary_rad, ends[1].rotary_rad];
            let (q, _, bend) = rig.tip_line(part, &turned, tip);
            let bow = bend / 8.;
            let inside = (0..3).all(|k| {
                q[0][k].min(q[1][k]) - bow - e >= travel.min[k]
                    && q[0][k].max(q[1][k]) + bow + e <= travel.max[k]
            });
            if inside
                || bow <= STILL_MM
                || uncertain.is_some() && bow <= m.options.spatial_resolution_mm
            {
                continue;
            }
            let mid = (a + b) / 2.;
            stack.extend([[mid, b], [a, mid]]);
        }
        Ok(uncertain)
    }

    fn stock_boxes(&self, cancel: &impl CancelSignal) -> Result<StockTree, String> {
        match self.replay.run_stock() {
            RunStock::Dexel(stock) => StockTree::dexel(stock, cancel),
            RunStock::Height(stock) => StockTree::height(stock, cancel),
            RunStock::Turn(stock) => StockTree::turn(stock, cancel),
        }
    }
    /// Every pair of bodies, and the stock, over one run of a move. In a move
    /// (`moving`) two bodies on one carrier stay as they were found at the
    /// start or after the tool change, and stock is only ever removed.
    #[allow(clippy::too_many_arguments)]
    fn examine_bodies<C: CancelSignal>(
        &self,
        bodies: &[Placed],
        run: &Run<'_>,
        moving: bool,
        tool_stock: bool,
        tree: &mut Option<(u64, StockTree)>,
        out: &mut Vec<Draft>,
        work: &mut Budget<'_, C>,
    ) -> Result<(), String> {
        let (c, rig, m) = (self.carried()?, &self.prepared.rig, &self.prepared.model);
        let query = Query {
            rig,
            track: &run.track,
            tolerance: m.options.tolerance_mm,
            resolution: m.options.spatial_resolution_mm,
        };
        let certain = run.track.certain();
        // The shared stock is the part's; the others are the setup's. A
        // turned bar looks the same however its spindle stands.
        let place = if c.shared {
            rig.place
        } else {
            rig.place.after(&Rigid::of(&c.frame))
        };
        let carrier = rig.mount(match self.replay.run_stock() {
            RunStock::Turn(_) => Mount::Table,
            RunStock::Height(_) | RunStock::Dexel(_) => Mount::Workpiece,
        });
        let stock_role = Role {
            slide: rig.slide(carrier),
            workpiece: true,
            tip: false,
        };
        let detail = |found: &Meeting, enclosed: bool| {
            let what = if found.overlap {
                format!(
                    "continuous body overlap, first at {}; guaranteed penetration bound {} mm",
                    place_of(rig, &found.joints),
                    found.margin_mm
                )
            } else {
                format!(
                    "the bodies are not shown apart near {}: they pass closer than the check resolves ({} mm)",
                    place_of(rig, &found.joints),
                    m.options.spatial_resolution_mm
                )
            };
            let note = if enclosed {
                " (outer tool/index enclosure: physical contact unproven)"
            } else if found.overlap && !certain {
                " (the axes move independently and may pass there)"
            } else {
                ""
            };
            what + note
        };
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                if self.prepared.allows(&a.id, &b.id) || moving && a.carrier == b.carrier {
                    continue;
                }
                let error = run.loose.between(Role::of(a), Role::of(b));
                let target = Target::Body(b);
                let Some(found) = query.meet(a, &target, error, f64::INFINITY, work)? else {
                    continue;
                };
                let enclosed = a.enclosure_only || b.enclosure_only;
                out.push(Draft {
                    status: if found.overlap && certain && !enclosed {
                        Status::Violation
                    } else {
                        Status::Uncertain
                    },
                    kind: "machine_contact",
                    bodies: [a.id.clone(), b.id.clone()],
                    fraction: found.share,
                    detail: detail(&found, enclosed),
                });
            }
            if self.prepared.allows(&a.id, "@stock")
                || a.id == "@tool" && !tool_stock
                || moving && a.carrier == carrier
            {
                continue;
            }
            let error = run.loose.between(Role::of(a), stock_role);
            let made = self.report.decoded_motions;
            let mut found = None;
            // Boxes made before some of the cuts still enclose the stock. Only
            // where they do not show a body clear are they made again.
            for renew in [false, true] {
                if renew && tree.as_ref().is_some_and(|(at, _)| *at == made) {
                    break;
                }
                if renew || tree.is_none() {
                    *tree = Some((made, self.stock_boxes(work.cancel)?));
                }
                let Some((_, boxes)) = tree.as_ref() else {
                    break;
                };
                let target = Target::Stock {
                    tree: boxes,
                    place,
                    carrier,
                };
                found = query.meet(a, &target, error, f64::INFINITY, work)?;
                if found.is_none() {
                    break;
                }
            }
            if let Some(found) = found {
                out.push(Draft {
                    status: if found.overlap && found.certain && certain && !a.enclosure_only {
                        Status::Violation
                    } else {
                        Status::Uncertain
                    },
                    kind: "machine_stock_contact",
                    bodies: [a.id.clone(), "@stock".into()],
                    fraction: found.share,
                    detail: format!(
                        "body swept into evolving stock; outer bounds that overlap are refused even when exact physical contact is unresolved: {}",
                        detail(&found, a.enclosure_only)
                    ),
                });
            }
        }
        Ok(())
    }
}

/// The gauge offset's error as the tool carries it, in machine directions.
pub(super) fn tool_error(tool: &Rigid, error: [Vec3; 2]) -> [Vec3; 2] {
    mapped(&tool.turn, &error)
}
