mod again;
mod carried;

use super::geometry::{Contact, Pair, dot, mul};
use super::*;
use crate::{
    motion::{Curve, Event, Motion, PreparedCurve},
    stream::{RunStock, StreamManifest, StreamProducer},
    tool::PreparedAssembly,
};

use super::rotary::{Command, Follows};
use again::Again;
use carried::{Carried, Stands};

const LIMIT: usize = 64 * 1024 * 1024;

struct Path {
    from: Vec3,
    to: Vec3,
    curve: Option<PreparedCurve>,
    /// The decoded move in work coordinates (a line too), for the travel
    /// rule; `None` for a route between declared machine-axis positions.
    work: Option<PreparedCurve>,
    frame: WorkFrame,
    gauge: Vec3,
    speed: f64,
    dogleg: bool,
    /// What each axis was put there by at its ends (`Stands::over`), and how
    /// far it may be off along the way for more than the two calibrations.
    command: Command,
    error: Vec3,
    /// For a decoded move, the machine axes still at a declared machine-axis
    /// position at its start, and those still there for the rest of it
    /// (`travel::curve_calibrated_exact`); the travel rule holds them
    /// exactly, without the calibration interval.
    exact_start: [Option<f64>; 3],
    exact_rest: [Option<f64>; 3],
}
impl Path {
    /// A route of the axes that stand as the first of `ends` has it, and
    /// then as the other.
    fn route(from: Vec3, to: Vec3, dogleg: bool, ends: &[Stands; 2]) -> Self {
        let (command, error) = Stands::over(ends);
        Self {
            from,
            to,
            curve: None,
            work: None,
            frame: WorkFrame::identity(),
            gauge: [0.; 3],
            speed: sub(to, from).into_iter().map(f64::abs).sum(),
            dogleg,
            command,
            error,
            exact_start: [None; 3],
            exact_rest: [None; 3],
        }
    }
    fn position(&self, t: f64) -> Result<Vec3, String> {
        if let Some(c) = &self.curve {
            Ok(add(transform(&self.frame, c.position(t)?), self.gauge))
        } else {
            Ok(add(self.from, mul(sub(self.to, self.from), t)))
        }
    }
}
#[derive(Clone, Default)]
struct Attribution {
    motion: Option<u64>,
    event: Option<usize>,
    route: Option<String>,
}

/// An owned, fail-closed replay of actual decoded events. No imported stock
/// deltas are trusted: the existing native stock kernel recomputes every cut.
/// Any error poisons the session, so an incomplete prefix cannot be released.
pub struct Session {
    prepared: Prepared,
    /// On a machine with rotary joints: how the setup, the stock and the
    /// tool ride on them.
    carried: Option<Carried>,
    replay: StreamProducer,
    tools: BTreeMap<String, PreparedAssembly>,
    tool_shapes: BTreeMap<String, Vec<Shape>>,
    /// Each tool's lowest point along the tool axis, in its own frame (tip
    /// at the origin), before the gauge offset (`Session::floor_rise`).
    tool_low_z: BTreeMap<String, f64>,
    /// The stock replay's vertical guard on a floor it cuts: a cell cut flat
    /// at Z keeps the upper bound Z + this (`SweepOptions.tolerance_mm`).
    floor_guard_mm: f64,
    active: Option<String>,
    axes: Vec3,
    /// Each machine axis still at the declared machine-axis position that
    /// last set it (the start pose, a route waypoint), because no posted
    /// block has commanded it in work coordinates since: `None` once one may
    /// have (see `Session::chunk`).
    exact: [Option<f64>; 3],
    /// Half a step of the program's X and Y words, and the work axes a posted
    /// block has named. Until one names it, an axis stands where it was
    /// declared (`axes`), and the decoder has it where its word will put it
    /// (`GCodeDecoder.stand_where_named`): up to that much beside. 10 mm is
    /// X0.3937 in inches at four decimals, 9.99998 mm.
    word_mm: f64,
    named: [bool; 3],
    /// What put each machine axis where it stands, and so what its place
    /// carries of the calibrations' errors: a machine position where `exact`
    /// has one, else the work offset and a tool's length.
    how: Stands,
    /// The bound post's axis word addresses (`Dialect.axes`) and whether
    /// parentheses are comments, to find which axes a posted block commands.
    /// `None` when the definition does not state them: then every block is
    /// taken to command every axis.
    axis_letters: Option<[u8; 3]>,
    parentheses_comments: bool,
    /// A canned-cycle block's event and the work axes it names, until the
    /// first move it runs (see `Session::chunk`).
    cycle_axes: Option<(usize, [bool; 3])>,
    report: Report,
    failed: bool,
    finished: bool,
    last_event: Option<usize>,
    /// The bound post definition, which every setup of the program is
    /// checked against (`next_setup`).
    definition: serde_json::Value,
    /// What the program's second run is followed from (`Session::run_again`).
    again: Option<Again>,
}
impl Session {
    pub fn new(
        model: Model,
        mut manifest: StreamManifest,
        definition: &serde_json::Value,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        // The next run begins as this one did, on another blank. Of the
        // setup's own checks it is held to the scene.
        let scene = (manifest.verification.take())
            .and_then(|checks| checks.scene)
            .map(|check| check.scene);
        let again = Again::new(definition, &manifest, scene);
        let mut session = Self::open(model, manifest, definition, cancel)?;
        if let Some(mut again) = again {
            again.begins(&session);
            session.again = Some(again);
        }
        Ok(session)
    }
    fn open(
        model: Model,
        mut manifest: StreamManifest,
        definition: &serde_json::Value,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let prepared = model.prepare(cancel)?;
        // A lathe with declared rotary joints also mills: its live tools run
        // milling setups with the spindle held.
        let turning = manifest.turning.is_some();
        if turning && model.process != Process::Turning
            || !turning && model.process == Process::Turning && model.kinematics.is_none()
        {
            return Err("machine process differs from posted stock/setup".into());
        }
        if let Some(turning) = &manifest.turning {
            turning.tool_change.check_machine_route()?;
        }
        let machine = definition
            .get("machine")
            .ok_or("machine check needs bound posting definition")?;
        // A machine with rotary axes posts programs in any frame of the part:
        // the program itself says which.
        let own = definition.get("program_frame").filter(|v| !v.is_null());
        let frame: WorkFrame = serde_json::from_value(
            own.or_else(|| machine.get("frame"))
                .cloned()
                .ok_or("posting frame missing")?,
        )
        .map_err(|e| e.to_string())?;
        // Program.frame identifies the CAD/setup frame. NC and replay stock
        // are local to that setup; work_to_machine is the physical placement.
        frame.validate()?;
        let posted_frame: WorkFrame = serde_json::from_value(
            machine
                .get("work_to_machine")
                .cloned()
                .ok_or("posting machine frame missing")?,
        )
        .map_err(|e| e.to_string())?;
        if posted_frame != model.work_to_machine
            || machine.get("work_offset").and_then(|v| v.as_u64()) != Some(model.work_offset as u64)
        {
            return Err(
                "machine crash model work offset/frame differs from the bound post definition"
                    .into(),
            );
        }

        // A setup of a job with shared stock states its own place in the part.
        let shared = manifest.indexed.is_some();
        let frame = match &manifest.indexed {
            Some(setup) if own.is_some() && setup.frame != frame => {
                return Err(
                    "the posted program's frame differs from its setup's place in the part".into(),
                );
            }
            Some(setup) => setup.frame.clone(),
            None => frame,
        };
        let carried = Carried::new(&prepared, &frame, shared, turning, machine)?;
        let table = machine
            .get("tools")
            .and_then(|v| v.as_array())
            .ok_or("posting tool table missing")?;
        if model.tools.len() != manifest.tools.len()
            || model
                .tools
                .iter()
                .any(|t| !manifest.tools.iter().any(|u| u.id == t.tool))
        {
            return Err("machine calibrations must match exactly the posted assemblies".into());
        }
        let mut work = Budget {
            remaining: model.options.max_axis_tests,
            cancel,
        };
        let mut tools = BTreeMap::new();
        let mut tool_shapes = BTreeMap::new();
        let mut tool_low_z = BTreeMap::new();
        for t in &manifest.tools {
            let c = model
                .tools
                .iter()
                .find(|c| c.tool == t.id)
                .ok_or("tool calibration missing")?;
            if !table.iter().any(|v| {
                v.get("tool").and_then(|v| v.as_str()) == Some(&t.id)
                    && v.get("length_register").and_then(|v| v.as_u64())
                        == Some(c.length_register as u64)
            }) {
                return Err(format!(
                    "tool {} calibration register differs from post",
                    t.id
                ));
            }
            let p = t.prepare()?;
            let mut shapes = vec![];
            if matches!(t.cutter.shape, crate::tool::CutterShape::Beam { .. }) {
                return Err("thermal machinery needs its own physical process model; this checker covers milling and turning".into());
            }
            if !c.body_solids.is_empty() {
                for solid in &c.body_solids {
                    shapes.push(solid.prepare(model.options.tolerance_mm, &mut work)?);
                }
            } else if let Some(turning) = &manifest.turning {
                let setting = turning
                    .tools
                    .iter()
                    .find(|s| s.tool.id == t.id)
                    .ok_or("turning tool missing")?;
                shapes = super::lathe::turning_shapes(
                    &setting.tool,
                    turning.controlled_point,
                    model.options.spatial_resolution_mm,
                    cancel,
                )?;
            } else {
                if c.gauge_offset_min_mm[0] != 0.
                    || c.gauge_offset_max_mm[0] != 0.
                    || c.gauge_offset_min_mm[1] != 0.
                    || c.gauge_offset_max_mm[1] != 0.
                    || t.gauge_length_mm < c.gauge_offset_min_mm[2]
                    || t.gauge_length_mm > c.gauge_offset_max_mm[2]
                {
                    return Err(format!(
                        "milling tool {} needs axial gauge bounds containing its assembly gauge length",
                        t.id
                    ));
                }
                shapes = assembly_shapes(&p, model.options.spatial_resolution_mm, &mut work)?;
            }
            tool_low_z.insert(
                t.id.clone(),
                shapes
                    .iter()
                    .flat_map(|s| s.vertices.iter().map(|v| v[2]))
                    .fold(f64::INFINITY, f64::min),
            );
            let g = gauge(c);
            let shapes = shapes
                .into_iter()
                .map(|s| match &carried {
                    None => s.transformed(|v| sub(v, g), |v| v),
                    Some(c) => {
                        let tool = c.tool();
                        let tip = prepared.rig.tip_zero(tool, g);
                        s.transformed(|v| add(tip, tool.direction(v)), |v| tool.direction(v))
                    }
                })
                .collect();
            tools.insert(t.id.clone(), p);
            tool_shapes.insert(t.id.clone(), shapes);
        }
        manifest.verification = None;
        // Declared stock contacts against the stock the setup starts from
        // (#547): a fixture that meets no stock holds nothing.
        // A height-field stock is in the setup's coordinates, and so are the
        // fixtures of a machine without rotary joints.
        let ungripped = if carried.is_some() && manifest.stock.dexel().is_none() {
            crate::fixture_grip::check(&carried::in_setup(&model, &frame)?, &manifest, cancel)?
        } else {
            crate::fixture_grip::check(&model, &manifest, cancel)?
        };
        let floor_guard_mm = manifest.sweep.tolerance_mm;
        // This replay consumes checked events, not the manifest's planner operations.
        let mut replay = StreamProducer::new(manifest)?;
        if !turning {
            replay.enable_contact_queries(cancel)?;
        }
        let mut report=Report{algorithm:"declared-machine-continuous-v1",model_sha256:prepared.digest.clone(),status:Status::Clear,complete:false,decoded_motions:0,tool_changes:0,findings:vec![],unlisted:vec![],allowed_contacts:model.allowed_contacts.clone(),scope:vec![
            "Declared upright three-axis mill or XZ lathe, nominal exact-stop decoded paths; common work calibration and correctly matched tool/register gauge ranges".into(),
            "Convex body unions translate continuously. Tool solids and lathe stock use conservative outer enclosures; unresolved enclosure contact refuses export".into(),
            "Indexing is covered only by caller-certified complete swept envelopes; rotary kinematics (#2), overhang stock (#1), actual setup mistakes and servo/blending deviations are not inferred".into(),
            "G28/G30/G53 and controller homing blocks are rejected by the independent decoder; controller-internal tool-change/end motion must be fully declared in the bound routes".into(),
        ]};
        if carried.is_some() {
            report.algorithm = "declared-machine-rotary-v1";
            report.scope = carried::scope();
        }
        let dialect = machine.get("dialect");
        let axis_letters = dialect
            .and_then(|d| d.get("axes"))
            .and_then(|a| a.as_array())
            .and_then(|a| {
                let letters: Vec<u8> = a
                    .iter()
                    .filter_map(|v| v.as_str())
                    .filter(|v| v.len() == 1 && v.as_bytes()[0].is_ascii_uppercase())
                    .map(|v| v.as_bytes()[0])
                    .collect();
                <[u8; 3]>::try_from(letters).ok()
            })
            .filter(|l| l[0] != l[1] && l[1] != l[2] && l[0] != l[2]);
        let parentheses_comments = dialect
            .and_then(|d| d.get("parentheses_comments"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        // A lathe starts where its words put it, and a program with rotary
        // axes names machine positions.
        let word_mm = if turning || carried.is_some() {
            0.
        } else {
            half_word(machine)
        };
        let mut s = Self {
            axes: model.initial_axes_mm,
            exact: model.initial_axes_mm.map(Some),
            word_mm,
            named: [false; 3],
            how: Stands::MACHINE,
            axis_letters,
            parentheses_comments,
            cycle_axes: None,
            active: model.initial_tool.clone(),
            prepared,
            carried,
            replay,
            tools,
            tool_shapes,
            tool_low_z,
            floor_guard_mm,
            report,
            failed: true,
            finished: false,
            last_event: None,
            definition: definition.clone(),
            again: None,
        };
        if let Some(t) = &s.active {
            let (frame, offset) = s.placement(t)?;
            let expected = add(transform(&frame, s.replay.position()), offset);
            if s.off_its_words(expected).is_none() {
                return Err(
                    "initial machine axes do not match decoded initial tip and calibrated tool"
                        .into(),
                );
            }
        }
        for grip in ungripped {
            s.finding(
                Status::Violation,
                "fixture_grip",
                [grip.body, "@stock".into()],
                0.,
                grip.detail,
                &Attribution {
                    route: Some("initial_pose".into()),
                    ..Default::default()
                },
            )?;
        }
        s.check_route(
            s.axes,
            false,
            Stands::MACHINE,
            Attribution {
                route: Some("initial_pose".into()),
                ..Default::default()
            },
            cancel,
        )?;
        s.failed = false;
        Ok(s)
    }
    /// The program goes on in another setup of the part, on the stock
    /// `manifest` starts with. The machine stands where the last setup left
    /// it, with its tool, and what was found so far stays found.
    pub fn next_setup(
        &mut self,
        manifest: StreamManifest,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        self.failed = true;
        let Some(standing) = self.carried.as_ref().map(Carried::rotary) else {
            return Err("one program for several setups needs the machine's rotary joints (MachineModel.kinematics)".into());
        };
        if manifest.indexed.is_none() {
            return Err("the next setup of a program states its place in the part, on the stock the setups share".into());
        }
        let pending = self.cycle_axes.take();
        self.flush_cycle(pending, cancel)?;
        let mut model = self.prepared.model.clone();
        // A position on a limit may come out a rounding beyond it.
        model.initial_axes_mm = std::array::from_fn(|k| {
            let (at, axis) = (self.axes[k], &model.axes[k]);
            let inside = at.clamp(axis.min_mm, axis.max_mm);
            if (at - inside).abs() <= super::rotary::STILL_MM {
                inside
            } else {
                at
            }
        });
        model.initial_rotary_rad = Some(standing);
        model.initial_tool = self.active.clone();
        // The program's own start and frame were its first setup's.
        let mut definition = self.definition.clone();
        if let Some(d) = definition.as_object_mut() {
            d.remove("program_frame");
            if let Some(m) = d.get_mut("machine").and_then(|m| m.as_object_mut()) {
                m.remove("rotary_setup");
            }
        }
        let mut next = Self::open(model, manifest, &definition, cancel)?;
        next.again = self.again.take();
        if let Some(again) = &mut next.again {
            again.opening.settle();
        }
        let found = std::mem::replace(&mut next.report, self.report.clone());
        if found.status == Status::Violation || next.report.status == Status::Clear {
            next.report.status = found.status;
        }
        next.report.findings.extend(found.findings);
        for more in found.unlisted {
            next.report.count_unlisted(more);
        }
        next.exact = self.exact;
        next.how = self.how;
        next.last_event = self.last_event;
        *self = next;
        Ok(())
    }
    fn calibration(&self, id: &str) -> Result<&ToolCalibration, String> {
        self.prepared
            .model
            .tools
            .iter()
            .find(|t| t.tool == id)
            .ok_or_else(|| format!("undeclared machine tool {id}"))
    }
    /// The machine position of a program position, as the rotary joints
    /// stand: a rigid placement, and what the tool's gauge offset adds.
    fn placement(&self, tool: &str) -> Result<(WorkFrame, Vec3), String> {
        let g = gauge(self.calibration(tool)?);
        Ok(match &self.carried {
            None => (self.prepared.model.work_to_machine.clone(), g),
            Some(c) => c.placement(&self.prepared, g),
        })
    }
    /// How far along the work axes the machine stands from `decoded`, where
    /// the program's decoder has its axes: nothing within the declared
    /// tolerance, and up to half a step of the output in X and in Y while no
    /// block has named them (`word_mm`). `None`: farther, two different places.
    fn off_its_words(&self, decoded: Vec3) -> Option<Vec3> {
        let tolerance = self.prepared.model.options.tolerance_mm;
        let by = sub(self.axes, decoded);
        if by.iter().all(|v| v.abs() <= tolerance) {
            return Some([0.; 3]);
        }
        let f = &self.prepared.model.work_to_machine;
        let along = [dot(by, f.x), dot(by, f.y), dot(by, f.z)];
        let near = |j: usize| {
            let word = if j < 2 && !self.named[j] {
                self.word_mm
            } else {
                0.
            };
            along[j].abs() <= word + tolerance
        };
        (self.word_mm > 0. && (0..3).all(near)).then_some([along[0], along[1], 0.])
    }
    /// The part of a distance along the work axes that is along `these`, in
    /// machine axes.
    fn along(&self, by: Vec3, these: [bool; 3]) -> Vec3 {
        let f = &self.prepared.model.work_to_machine;
        vector(
            f,
            std::array::from_fn(|j| if these[j] { by[j] } else { 0. }),
        )
    }
    /// The declared axis travel, `slack` wider each way (the rounding of a
    /// position rebuilt through the rotary joints; zero without them).
    fn axis_travel(&self, slack: f64) -> crate::travel::Travel {
        let axes = &self.prepared.model.axes;
        crate::travel::Travel::tip(
            std::array::from_fn(|k| axes[k].min_mm - slack),
            std::array::from_fn(|k| axes[k].max_mm + slack),
        )
    }
    /// A straight route of the linear axes from where they stand to `to`,
    /// which leaves them as `goal` says: a declared machine position is one
    /// exactly, and the place it sets out from may be one the work offset
    /// and a tool's length put them at.
    fn check_route(
        &mut self,
        to: Vec3,
        dogleg: bool,
        goal: Stands,
        at: Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.carried.is_some() {
            return self.carried_route(to, dogleg, None, goal, &at, cancel);
        }
        let path = Path::route(self.axes, to, dogleg, &[self.how, goal]);
        self.check_path(&path, at, false, cancel)
    }
    fn bodies(&self) -> Result<Vec<Placed>, String> {
        let mut bodies = self.prepared.state(self.active.as_deref().unwrap_or(""))?;
        if let Some(id) = &self.active {
            let shapes = self
                .tool_shapes
                .get(id)
                .ok_or("machine tool shapes missing")?;
            bodies.push(self.prepared.tool_body(shapes.clone()));
        }
        Ok(bodies)
    }
    fn allowed(&self, a: &str, b: &str) -> bool {
        self.prepared.allows(a, b)
    }
    fn finding(
        &mut self,
        status: Status,
        kind: &str,
        bodies: [String; 2],
        fraction: f64,
        detail: String,
        at: &Attribution,
    ) -> Result<(), String> {
        if status == Status::Clear {
            return Ok(());
        }
        let most = self.prepared.model.options.max_findings;
        if self.report.findings.len() >= most {
            // A full list doesn't end the check: what it has already is
            // counted, so a head that goes through one clamp on a thousand
            // moves can't hide the vise it meets after. The second run tells
            // each pair once itself, and makes a doubtful one certain
            // (`Session::known`): it is given all it finds.
            let again = at.route.as_deref() == Some(crate::second_run::KIND);
            let route = at.route.as_deref();
            if !again
                && (self.report.findings.iter()).any(|f| f.is_of(status, kind, &bodies, route))
            {
                self.report.count_unlisted(Unlisted {
                    status,
                    kind: kind.into(),
                    bodies,
                    route: at.route.clone(),
                    count: 1,
                    first_motion_id: at.motion,
                    last_motion_id: at.motion,
                });
                return Ok(());
            }
            if self.report.findings.len() >= 2 * most || self.report.different() >= most {
                return Err("machine finding cap reached; program check incomplete".into());
            }
        }
        if status == Status::Violation || self.report.status == Status::Clear {
            self.report.status = status;
        }
        self.report.findings.push(Finding {
            status,
            kind: kind.into(),
            bodies,
            motion_id: at.motion,
            event_index: at.event,
            route: at.route.clone(),
            fraction,
            detail,
        });
        Ok(())
    }
    fn error(&self, a: &Placed, b: &Placed, path: &Path) -> Result<[Vec3; 2], String> {
        let diff = sub(b.coefficients, a.coefficients);
        let w = f64::from(b.workpiece) - f64::from(a.workpiece);
        let tip = f64::from(b.tip) - f64::from(a.tip);
        let range = [
            self.prepared.model.work_error_min_mm,
            self.prepared.model.work_error_max_mm,
        ];
        let gauge = match &self.active {
            Some(t) => gauge_error(self.calibration(t)?),
            None => [[0.; 3]; 2],
        };
        // An axis a block sent to a work position carries both errors, and
        // they cancel on what else carries them. One at a machine position
        // carries neither, and one another tool's length put there nothing
        // of this one's.
        let c = &path.command;
        let e: [[f64; 2]; 3] = std::array::from_fn(|k| {
            let scaled = |by: f64, range: &[Vec3; 2]| {
                let ends = range.map(|v| by * v[k]);
                [ends[0].min(ends[1]), ends[0].max(ends[1])]
            };
            let own = !(c.always[k] || c.lent_always[k]);
            [
                (own, diff[k] + w, diff[k] - tip),
                (c.exact[k], w, -tip),
                (c.lent[k], diff[k] + w, -tip),
            ]
            .into_iter()
            .filter(|(may, ..)| *may)
            .map(|(_, work, length)| {
                let (work, length) = (scaled(work, &range), scaled(length, &gauge));
                [work[0] + length[0], work[1] + length[1]]
            })
            .reduce(super::rotary::hull)
            .unwrap_or([0.; 2])
        });
        let e: [Vec3; 2] = std::array::from_fn(|s| std::array::from_fn(|k| e[k][s]));
        let p = std::array::from_fn(|k| diff[k].abs() * path.error[k]);
        Ok([sub(e[0], p), add(e[1], p)])
    }
    fn contact(
        &self,
        a: &Placed,
        b: &Placed,
        sa: &Shape,
        sb: &Shape,
        path: &Path,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<Contact, String> {
        let c = sub(b.coefficients, a.coefficients);
        let e = self.error(a, b, path)?;
        // The boxes round the two first, which is three directions instead of
        // hundreds: a turning tool's solids have many faces, and most moves
        // are nowhere near.
        if self.prepared.model.process == Process::Turning
            && sa.normals.len() + sb.normals.len() > 6
        {
            let pair = Pair::new(
                &Shape::around(&sa.vertices),
                &Shape::around(&sb.vertices),
                work,
            )?;
            let hit = self.over(&pair, c, e, path, work)?;
            if hit.status == Status::Clear {
                return Ok(hit);
            }
        }
        self.over(&Pair::new(sa, sb, work)?, c, e, path, work)
    }
    /// One pair of solids over a path, `c` being how far the axes take the one
    /// against the other and `e` the error of their places.
    fn over(
        &self,
        pair: &Pair,
        c: Vec3,
        e: [Vec3; 2],
        path: &Path,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<Contact, String> {
        let map = |q: Vec3| std::array::from_fn(|k| q[k] * c[k]);
        let o = &self.prepared.model.options;
        if path.dogleg {
            let lo = std::array::from_fn(|k| (c[k] * path.from[k]).min(c[k] * path.to[k]));
            let hi = std::array::from_fn(|k| (c[k] * path.from[k]).max(c[k] * path.to[k]));
            let mid = mul(add(lo, hi), 0.5);
            let e = [add(e[0], sub(lo, mid)), add(e[1], sub(hi, mid))];
            let mut hit = pair.linear(mid, mid, e, o.tolerance_mm, work)?;
            if hit.status != Status::Clear {
                hit.status = Status::Uncertain;
            }
            Ok(hit)
        } else if path.curve.is_none() {
            pair.linear(map(path.from), map(path.to), e, o.tolerance_mm, work)
        } else {
            pair.curved(
                |t| Ok(map(path.position(t)?)),
                path.speed,
                e,
                o.tolerance_mm,
                o.spatial_resolution_mm,
                work,
            )
        }
    }
    /// Machine-axis travel of one path, by the one travel rule
    /// (`crate::travel`, docs/python.md "The travel rule"): the axis travel
    /// is closed, a declared position is exact up to the evaluation bound,
    /// and no tolerance enters the decision.
    ///
    /// A decoded move's axis position is its transformed position plus the
    /// tool's expected gauge offset, known to the declared calibration
    /// interval (work frame and gauge offset): inside only if the whole
    /// interval is inside, a violation only if the whole interval is beyond
    /// a limit, uncertain otherwise. An axis no posted block has commanded
    /// since a declared machine-axis position is still there exactly, with
    /// no interval (`Path::exact_start`, `Session::chunk`). A route between declared machine-axis
    /// positions has no interval, so it is inside or a violation. A decoded
    /// arc's nominal circle is known to its endpoint gap either side, as in
    /// the posted-output check.
    ///
    /// Every axis is extreme at an end of the path or where an arc's
    /// coordinate is stationary (an independent-axis rapid moves each axis
    /// monotonically between its ends), so those points decide the path.
    fn travel(
        &mut self,
        path: &Path,
        at: &Attribution,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<(), String> {
        use crate::travel::{ArcGap, Calibration};
        let m = &self.prepared.model;
        let travel = self.axis_travel(0.);
        work.tick()?;
        let found = if let Some(curve) = &path.work {
            let mut e = [m.work_error_min_mm, m.work_error_max_mm];
            if let Some(t) = &self.active {
                e = interval_add(e, gauge_error(self.calibration(t)?));
            }
            let calibration = Calibration {
                offset_mm: path.gauge,
                low_mm: e[0],
                high_mm: e[1],
            };
            // An axis no block has commanded since a declared machine-axis
            // position is still there exactly: the interval is between
            // commanded work coordinates and the axes, so it enters an axis
            // only with a command (`travel::curve_calibrated_exact`).
            crate::travel::curve_calibrated_exact(
                &path.frame,
                &travel,
                &calibration,
                curve,
                ArcGap::Executed,
                path.exact_start,
                path.exact_rest,
            )?
        } else {
            // Declared machine-axis positions: exact, no calibration.
            [(0., path.from), (1., path.to)]
                .into_iter()
                .find_map(|(fraction, axes)| {
                    crate::travel::axes_outside(&travel, axes).map(|mut found| {
                        found.fraction = fraction;
                        found
                    })
                })
        };
        self.travel_finding(found, at)
    }
    /// The machine axes the active tool's position commands to the decoded
    /// work position without moving (a block whose words equal it): as a
    /// decoded move's end, the interval on every axis not still `exact`.
    fn travel_point(
        &mut self,
        at: &Attribution,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<(), String> {
        use crate::travel::Calibration;
        let Some(t) = self.active.clone() else {
            return Ok(());
        };
        let m = &self.prepared.model;
        work.tick()?;
        let g = gauge_error(self.calibration(&t)?);
        let (e, slack) = match &self.carried {
            None => (
                interval_add([m.work_error_min_mm, m.work_error_max_mm], g),
                0.,
            ),
            Some(c) => (c.position_error(&self.prepared, g), super::rotary::STILL_MM),
        };
        let travel = self.axis_travel(slack);
        let (frame, offset_mm) = self.placement(&t)?;
        let calibration = Calibration {
            offset_mm,
            low_mm: e[0],
            high_mm: e[1],
        };
        let found = crate::travel::point_calibrated_exact(
            &frame,
            &travel,
            &calibration,
            self.replay.position(),
            self.exact,
        );
        self.travel_finding(found, at)
    }
    fn travel_finding(
        &mut self,
        found: Option<crate::travel::Outside>,
        at: &Attribution,
    ) -> Result<(), String> {
        let Some(found) = found else {
            return Ok(());
        };
        let (status, detail) = self.travel_text(&found);
        self.finding(
            status,
            "machine_travel",
            [
                format!("axis_{}", ["x", "y", "z"][found.axis]),
                "travel_limit".into(),
            ],
            found.fraction,
            detail,
            at,
        )
    }
    fn travel_text(&self, found: &crate::travel::Outside) -> (Status, String) {
        let m = &self.prepared.model;
        let k = found.axis;
        let name = ["X", "Y", "Z"][k];
        let (min, max) = (m.axes[k].min_mm, m.axes[k].max_mm);
        let side = if found.low { "minimum" } else { "maximum" };
        let [low, high] = found.interval_mm;
        let gap = found.nominal_gap_mm.map_or(String::new(), |gap| {
            format!(
                "; a point of a decoded arc's nominal circle, which the executed path may differ from by its endpoint gap {gap:.3e} mm"
            )
        });
        if found.certain {
            (
                Status::Violation,
                format!(
                    "axis {name} at {:.6} mm (calibration interval {low:.6} to {high:.6} mm) exceeds declared [{min}, {max}] machine travel: the whole interval is beyond the {side} {:.6} mm, by at least {:.3e} mm{gap}",
                    found.machine_mm[k], found.limit_mm, found.beyond_mm
                ),
            )
        } else {
            (
                Status::Uncertain,
                if low == high {
                    // No calibration interval: only a decoded arc's gap.
                    format!(
                        "axis {name} at {low:.6} mm is not shown inside the {side} {:.6} mm of declared [{min}, {max}] machine travel{gap}",
                        found.limit_mm
                    )
                } else {
                    format!(
                        "axis {name} calibration interval {low:.6} to {high:.6} mm (expected position {:.6} mm) straddles the {side} {:.6} mm of declared [{min}, {max}] machine travel: not shown inside{gap}",
                        found.machine_mm[k], found.limit_mm
                    )
                },
            )
        }
    }
    fn check_path(
        &mut self,
        path: &Path,
        at: Attribution,
        cutting: bool,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let mut work = Budget {
            remaining: self.prepared.model.options.max_axis_tests,
            cancel,
        };
        self.travel(path, &at, &mut work)?;
        let bodies = self.bodies()?;
        self.check_bodies(&bodies, path, &at, cutting, &mut work)
    }
    fn check_bodies(
        &mut self,
        bodies: &[Placed],
        path: &Path,
        at: &Attribution,
        cutting: bool,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<(), String> {
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                if self.allowed(&a.id, &b.id) {
                    continue;
                }
                let mut result = None;
                for sa in &a.shapes {
                    for sb in &b.shapes {
                        let mut hit = self.contact(a, b, sa, sb, path, work)?;
                        if hit.status == Status::Violation && (a.enclosure_only || b.enclosure_only)
                        {
                            hit.status = Status::Uncertain;
                        }
                        if hit.status != Status::Clear
                            && result.is_none_or(|r: Contact| r.status != Status::Violation)
                        {
                            result = Some(hit);
                        }
                    }
                }
                if let Some(hit) = result {
                    self.finding(
                        hit.status,
                        "machine_contact",
                        [a.id.clone(), b.id.clone()],
                        hit.fraction,
                        format!(
                            "continuous body overlap; guaranteed penetration bound {} mm{}",
                            hit.margin_mm,
                            if a.enclosure_only || b.enclosure_only {
                                " (outer tool/index enclosure: physical contact unproven)"
                            } else {
                                ""
                            }
                        ),
                        at,
                    )?;
                }
            }
            let native_tool_stock = a.id == "@tool"
                && cutting
                && self
                    .active
                    .as_ref()
                    .is_some_and(|t| self.calibration(t).is_ok_and(|t| t.body_solids.is_empty()));
            if !self.allowed(&a.id, "@stock") && !native_tool_stock {
                self.check_stock(a, path, at, work)?;
            }
        }
        Ok(())
    }
    /// For a decoded move that only lifts the tool along the tool axis (#412):
    /// the work Z of the tool's lowest point where the move starts, plus the
    /// stock replay's own vertical guard on a floor it cut (a cell cut flat
    /// at Z keeps the bound Z + `SweepOptions.tolerance_mm`). A height-field
    /// cell whose upper bound is at or below it is the floor the tool already
    /// stood on: the move touches it only within the calibration interval
    /// and that guard, as the move that brought the tool there did, so it is
    /// decided clear.
    ///
    /// Why: each cell bounds its material by the column from the stock bottom
    /// up to its upper bound. The move translates the tool rigidly by +Z
    /// only (work and machine XY are unchanged, and the work frame's Z is the
    /// machine Z exactly), and the calibration interval is the same box at
    /// every instant, so every pose the tool may take during the move is a
    /// pose it may take at the start, raised. The column's top therefore
    /// never comes nearer the tool than at the start, where it is no higher
    /// than the guard above the tool's lowest point: any overlap is the one
    /// the tool had where the move began, a band at its bottom no deeper than
    /// the interval and the guard, which is the end of the move that brought
    /// it there and was checked (or cut) as that move. Everything else is
    /// checked as before: a cell above that (material beside or above the
    /// tool's start), any XY change, an arc, a route between declared
    /// machine positions, a rotated work frame or a lathe.
    fn floor_rise(&self, body: &Placed, path: &Path) -> Option<f64> {
        let f = &self.prepared.model.work_to_machine;
        if !body.tip
            || path.curve.is_some()
            || f.x[2] != 0.
            || f.y[2] != 0.
            || f.z != [0., 0., 1.]
            || path.from[0] != path.to[0]
            || path.from[1] != path.to[1]
        {
            return None;
        }
        let Curve::Line { start, end } = *path.work.as_ref()?.curve() else {
            return None;
        };
        if start[0] != end[0]
            || start[1] != end[1]
            || end[2].partial_cmp(&start[2]) != Some(std::cmp::Ordering::Greater)
        {
            return None;
        }
        let low = *self.tool_low_z.get(self.active.as_deref()?)?;
        // Never above the exact sum (a tip-low tool adds nothing).
        let z = if low == 0. {
            start[2]
        } else {
            (start[2] + low).next_down()
        };
        let z = z + self.floor_guard_mm;
        z.is_finite().then_some(z)
    }
    fn check_stock(
        &mut self,
        body: &Placed,
        path: &Path,
        at: &Attribution,
        work: &mut Budget<'_, impl CancelSignal>,
    ) -> Result<(), String> {
        let m = &self.prepared.model;
        let stock_body = |shape: Shape| Placed {
            id: "@stock".into(),
            shapes: vec![shape.transformed(
                |p| transform(&m.work_to_machine, p),
                |p| vector(&m.work_to_machine, p),
            )],
            carrier: self.prepared.rig.mount(Mount::Workpiece),
            measures: vec![],
            coefficients: m.coefficients(Mount::Workpiece),
            workpiece: true,
            tip: false,
            enclosure_only: true,
        };
        let mut cells = vec![];
        match self.replay.run_stock() {
            // A tri-dexel run's height view is a valid height-field bound of
            // its material: its cells enclose the stock as a height field's do.
            RunStock::Height(_) | RunStock::Dexel(_) => {
                // In the program's coordinates (a setup's view of shared
                // stock), which `work_to_machine` places.
                let stock = self.replay.stock()?;
                crate::resources::check_memory(
                    stock.cells().len() as u128 * 96,
                    "machine stock enclosures",
                )?;
                let spec = stock.spec();
                let broad = stock_body(Shape::aabb(spec.min_mm, spec.max_mm));
                if body
                    .shapes
                    .iter()
                    .map(|sa| self.contact(body, &broad, sa, &broad.shapes[0], path, work))
                    .collect::<Result<Vec<_>, _>>()?
                    .iter()
                    .all(|c| c.status == Status::Clear)
                {
                    return Ok(());
                }
                let (nx, _, _) = spec.grid()?;
                let widths = stock.cell_widths_mm();
                let floor = self.floor_rise(body, path);
                for (i, h) in stock.cells().iter().enumerate() {
                    work.tick()?;
                    if h.upper_mm <= spec.min_mm[2] || floor.is_some_and(|z| h.upper_mm <= z) {
                        continue;
                    }
                    let lo = [
                        spec.min_mm[0] + (i % nx) as f64 * widths[0],
                        spec.min_mm[1] + (i / nx) as f64 * widths[1],
                        spec.min_mm[2],
                    ];
                    let hi = [
                        (lo[0] + widths[0]).min(spec.max_mm[0]),
                        (lo[1] + widths[1]).min(spec.max_mm[1]),
                        h.upper_mm,
                    ];
                    cells.push((lo, hi, Some(h.lower_mm)));
                }
            }
            RunStock::Turn(stock) => {
                for (i, c) in stock.cells().iter().enumerate() {
                    work.tick()?;
                    let [z0, z1] = stock.bin(i);
                    let r = c.outer.upper_mm;
                    if r <= c.inner.lower_mm {
                        continue;
                    }
                    // Bins of one radius side by side are one bar.
                    match cells.last_mut() {
                        Some((_, hi, _)) if hi[0] == r && (hi[2] - z0).abs() < 1e-9 => hi[2] = z1,
                        _ => cells.push(([-r, -r, z0], [r, r, z1], None)),
                    }
                }
            }
        }
        let mut result = None;
        for (lo, hi, lower) in cells {
            let b = stock_body(Shape::aabb(lo, hi));
            for shape in &body.shapes {
                let mut hit = self.contact(body, &b, shape, &b.shapes[0], path, work)?;
                if hit.status == Status::Clear {
                    continue;
                }
                if lower.is_none() {
                    // The box's corners are no part of a turned bar.
                    let bar = Shape::cylinder(
                        hi[0],
                        [lo[2], hi[2]],
                        m.options.spatial_resolution_mm,
                        work,
                    )?;
                    let bar = stock_body(bar);
                    hit = self.contact(body, &bar, shape, &bar.shapes[0], path, work)?;
                    if hit.status == Status::Clear {
                        continue;
                    }
                }
                hit.status = Status::Uncertain;
                if !body.enclosure_only
                    && let Some(z) = lower
                    && z > lo[2]
                {
                    let b = stock_body(Shape::aabb(lo, [hi[0], hi[1], z]));
                    let inner = self.contact(body, &b, shape, &b.shapes[0], path, work)?;
                    if inner.status == Status::Violation {
                        hit = inner;
                    }
                }
                if result.is_none_or(|r: Contact| r.status != Status::Violation) {
                    result = Some(hit);
                }
            }
            // Nothing about a turned bar is certain, so its first contact is
            // the finding.
            if result.is_some_and(|c| lower.is_none() || c.status == Status::Violation) {
                break;
            }
        }
        if let Some(hit) = result {
            self.finding(hit.status,"machine_stock_contact",[body.id.clone(),"@stock".into()],hit.fraction,"body swept into evolving stock; outer bounds that overlap are refused even when exact physical contact is unresolved".into(),at)?;
        }
        Ok(())
    }
    /// One decoded event, without the posted blocks it came from. Which axes
    /// the blocks commanded is then unknown: every axis is taken to carry
    /// the calibration interval from here on, at both ends of every move
    /// (`chunk` holds axes no block commanded exactly).
    pub fn event(
        &mut self,
        event: Event,
        event_index: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if !(self.failed || self.finished) {
            self.exact = [None; 3];
            self.named = [true; 3];
            let how = self.how.sent([true; 3], &[None; 3], Follows::Unknown);
            self.how.put = how.put;
            self.cycle_axes = None;
            // Nor what they name on a second run.
            self.again = None;
        }
        self.dispatch(event, event_index, [true; 3], cancel)
    }
    /// The work axes a posted block may command: those whose word address
    /// appears in it outside a comment. Every decoder reads a block only
    /// before its first `;` and, where the dialect makes them comments,
    /// outside parentheses (`Decoder::read_full`, the Haas and Carvera
    /// readers, `post_decode`), and an axis moves to a work position only by
    /// its own word or by a decoded move along it. An address anywhere else
    /// (in a keyword, an unrelated word) only counts an axis as commanded,
    /// which is never less safe. Unbalanced parentheses, which no decoder
    /// accepts, or an undeclared dialect count every axis.
    fn axis_words(&self, text: &str) -> [bool; 3] {
        let Some(letters) = self.axis_letters else {
            return [!text.trim().is_empty(); 3];
        };
        let body = text.split(';').next().unwrap_or("");
        let mut depth = 0usize;
        let mut words = [false; 3];
        for b in body.bytes() {
            match b {
                b'(' if self.parentheses_comments => depth += 1,
                b')' if self.parentheses_comments => {
                    if depth == 0 {
                        return [true; 3];
                    }
                    depth -= 1;
                }
                _ if depth == 0 => {
                    let b = b.to_ascii_uppercase();
                    for k in 0..3 {
                        words[k] |= b == letters[k];
                    }
                }
                _ => {}
            }
        }
        if depth != 0 { [true; 3] } else { words }
    }
    /// The work axes a posted block may command: none for a block the
    /// independent decoder read as setting an offset or a mode without
    /// moving any axis (`Line::holds_axes`: its axis letters are parameters,
    /// such as the shift of `G52 X0 Y0 Z0`), else `axis_words`. Only the
    /// decoder's own reading holds a block; any other block that names an
    /// axis commands it.
    fn line_words(&self, line: &crate::post::Line) -> [bool; 3] {
        if line.holds_axes {
            [false; 3]
        } else {
            self.axis_words(&line.text)
        }
    }
    /// The machine axes a command of the `work` axes may move: those whose
    /// row of the rigid work-to-machine frame depends on one of them.
    fn affected(&self, work: [bool; 3]) -> [bool; 3] {
        let f = &self.prepared.model.work_to_machine;
        std::array::from_fn(|k| {
            let row = [f.x[k], f.y[k], f.z[k]];
            (0..3).any(|j| work[j] && row[j] != 0.)
        })
    }
    /// Blocks that may command the `work` axes: the machine axes they may
    /// move are no longer at a declared position. Without a decoded move the
    /// machine still goes to the commanded work position, the decoded one:
    /// with `check`, an axis that leaves its declared position there is held
    /// to travel with its interval (a following move's start would hold the
    /// same point, so a block before a move in its own record skips it).
    fn commanded(
        &mut self,
        work: [bool; 3],
        check: bool,
        at: &Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let moved = self.affected(work);
        // From where it was declared to where its word says, half a step of
        // the output at most: the block's own move, which the decoder reads
        // as none.
        if self.word_mm > 0.
            && let Some(tool) = self.active.clone()
        {
            let (frame, offset) = self.placement(&tool)?;
            let decoded = add(transform(&frame, self.replay.position()), offset);
            let off = self.off_its_words(decoded).unwrap_or_default();
            if (0..3).any(|j| work[j] && off[j] != 0.) {
                let to = sub(self.axes, self.along(off, work));
                let goal = self.how.sent(moved, &[None; 3], Follows::Unknown);
                if let Err(e) = self.check_route(to, false, goal, at.clone(), cancel) {
                    self.failed = true;
                    return Err(e);
                }
                self.axes = to;
            }
            self.named = std::array::from_fn(|j| self.named[j] || work[j]);
        }
        let mut left = false;
        for (exact, moved) in self.exact.iter_mut().zip(moved) {
            if moved && exact.is_some() {
                *exact = None;
                left = true;
            }
        }
        let follows = self
            .carried
            .as_ref()
            .map_or(Follows::Unknown, Carried::follows);
        self.how = self.how.sent(moved, &[None; 3], follows);
        if left && check {
            let mut budget = Budget {
                remaining: self.prepared.model.options.max_axis_tests,
                cancel,
            };
            if let Err(e) = self.travel_point(at, &mut budget) {
                self.failed = true;
                return Err(e);
            }
        }
        Ok(())
    }
    /// One retained posted chunk: its decoded records in order, with the
    /// posted blocks they came from (`Chunk.lines`, by `line_interval`).
    ///
    /// The calibration interval is an unknown constant between commanded
    /// work coordinates and machine axes. A machine axis last set by a
    /// declared machine-axis position (the start pose, a route waypoint)
    /// that no block has since commanded is at that position exactly; a
    /// block that writes an axis word commands that axis to a work position,
    /// even one equal to the decoded current position (that block decodes
    /// to no move, yet the machine goes to the commanded position, which the
    /// interval places), so it is held with the interval from then on. A
    /// block the decoder read as moving no axis (`line_words`: `G52 X0 Y0
    /// Z0` and the like) writes no axis word.
    ///
    /// For a decoded move: its start is exact on every axis still exact
    /// before its record's blocks (except the last one, which may be the
    /// move's own block, its words reaching only the end) and its control
    /// effects; the rest of it carries the interval on every axis its
    /// record's blocks name or the move changes in work coordinates (an arc
    /// or helix always its plane's two axes), mapped to machine axes through
    /// the frame. A record whose lines are not all in `lines` counts every
    /// axis. A block between records, or a record without a decoded move,
    /// commands the axes it names at the decoded position, which is then
    /// held to travel with the interval on them.
    ///
    /// A canned-cycle block (`Checked::opens_cycle`: G81-G89 with the
    /// hole's X Y in its words) moves no axis itself: the controller runs
    /// the cycle's moves from where the machine stands, first to the hole
    /// at the initial level (LinuxCNC G-code reference, canned cycles
    /// G81-G89, "Preliminary and In-Between Motion"; `holes::canned_moves`).
    /// The axes its words name are those its first move commands, as a
    /// move's own block commands its axes: the move starts where the
    /// machine is (exactly, on an axis no block has commanded yet) and
    /// carries the interval on them from there (#496). A cycle with no move
    /// of its own commands them at the decoded position.
    pub fn chunk(
        &mut self,
        lines: &[crate::post::Line],
        checked: &[crate::post::Checked],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        if let Some(again) = &mut self.again {
            again.opening.take(lines, checked);
        }
        let mut next = 0;
        for check in checked {
            let at = Attribution {
                event: Some(check.event_index),
                ..Default::default()
            };
            let [start, end] = check.line_interval;
            // A cycle block's axes reach only its first move.
            let cycle_axes = match self.cycle_axes.take() {
                Some((cycle, axes)) if check.cycle_event_index == Some(cycle) => Some(axes),
                pending => {
                    self.flush_cycle(pending, cancel)?;
                    None
                }
            };
            let (before, all) = if check.cycle_event_index.is_some() || end < start {
                ([false; 3], cycle_axes.unwrap_or([false; 3]))
            } else {
                while next < lines.len() && lines[next].number < start {
                    let words = self.line_words(&lines[next]);
                    let between = Attribution {
                        event: self.last_event,
                        ..Default::default()
                    };
                    self.commanded(words, true, &between, cancel)?;
                    next += 1;
                }
                let mut own = vec![];
                let mut complete = true;
                while next < lines.len() && lines[next].number <= end {
                    complete &= lines[next].number == start + own.len();
                    own.push(self.line_words(&lines[next]));
                    next += 1;
                }
                if !complete || own.len() != end - start + 1 {
                    ([true; 3], [true; 3])
                } else {
                    let union = |words: &[[bool; 3]]| {
                        words
                            .iter()
                            .fold([false; 3], |a, w| std::array::from_fn(|k| a[k] | w[k]))
                    };
                    (union(&own[..own.len() - 1]), union(&own))
                }
            };
            for event in check.control_effects.clone().unwrap_or_default() {
                self.dispatch(event, check.event_index, all, cancel)?;
            }
            if let Some(to) = &check.axis_move {
                self.axis_move(to, &at, cancel)?;
                continue;
            }
            if let Some(c) = &mut self.carried {
                c.state_time(check.seconds)?;
                c.state_offset(check.offset_turns, check.machine_mm);
            } else if check.machine_mm.is_some() {
                return Err(
                    "only a machine with rotary joints is checked with machine positions in the program"
                        .into(),
                );
            }
            match &check.motion {
                Some(motion) => {
                    self.commanded(before, false, &at, cancel)?;
                    self.dispatch(
                        Event::Motion {
                            motion: motion.clone(),
                        },
                        check.event_index,
                        all,
                        cancel,
                    )?
                }
                None if check.opens_cycle => {
                    self.cycle_axes = Some((check.event_index, all));
                }
                None => self.commanded(all, true, &at, cancel)?,
            }
            if let Some(c) = &mut self.carried {
                c.state_offset(None, None);
            }
        }
        while next < lines.len() {
            let words = self.line_words(&lines[next]);
            let between = Attribution {
                event: self.last_event,
                ..Default::default()
            };
            self.commanded(words, true, &between, cancel)?;
            next += 1;
        }
        Ok(())
    }
    /// A canned-cycle block whose moves never came: its axes are commanded
    /// at the decoded position, as any block without a move.
    fn flush_cycle(
        &mut self,
        pending: Option<(usize, [bool; 3])>,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let Some((cycle, axes)) = pending else {
            return Ok(());
        };
        let at = Attribution {
            event: Some(cycle),
            ..Default::default()
        };
        self.commanded(axes, true, &at, cancel)
    }
    /// `commanded`: the work axes the event's posted blocks may command
    /// (for a move, besides those it changes).
    fn dispatch(
        &mut self,
        event: Event,
        event_index: usize,
        commanded: [bool; 3],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        self.failed = true;
        // One source cycle can have several checked decoded motions; order is nondecreasing.
        if self.last_event.is_some_and(|i| event_index < i) {
            return Err("machine decoded events are out of order".into());
        }
        self.last_event = Some(event_index);
        let at = Attribution {
            event: Some(event_index),
            ..Default::default()
        };
        match event {
            Event::Motion { motion } => self.motion(motion, at, commanded, cancel)?,
            Event::ToolChange {
                tool,
                length_register,
                position_after_mm,
                ..
            } => {
                if self.calibration(&tool)?.length_register != length_register {
                    return Err(
                        "decoded tool length register differs from machine calibration".into(),
                    );
                }
                self.change_tool(&tool, position_after_mm, at, cancel)?;
            }
            Event::WorkOffset { number } => {
                if number != self.prepared.model.work_offset {
                    return Err("machine crash checking requires a separate model/setup for each work offset".into());
                }
            }
            Event::CutterCompensation { side, .. }
                if side != crate::motion::CompensationSide::Off =>
            {
                return Err("machine clearance under controller cutter compensation (wear, or the controller's whole kerf) is unproven; use computer compensation with declared geometry or explicitly accept uncertainty".into());
            }
            Event::Beam { .. }
            | Event::BeamStart { .. }
            | Event::BeamMark { .. }
            | Event::BeamPower { .. }
            | Event::HeightControl { .. } => {
                return Err(
                    "machine crash model covers milling and turning, not thermal machinery".into(),
                );
            }
            _ => {}
        }
        self.failed = false;
        Ok(())
    }
    fn motion(
        &mut self,
        motion: Motion,
        mut at: Attribution,
        commanded: [bool; 3],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.carried.is_some() {
            return self.carried_motion(motion, at, commanded, cancel);
        }
        // The work axes this move commands: those its blocks name, those it
        // changes, and an arc's or helix's plane axes (its extremes are on
        // commanded coordinates even where an end coincides).
        let (start, end) = (motion.curve.start(), motion.curve.end());
        let mut command: [bool; 3] = std::array::from_fn(|j| commanded[j] || start[j] != end[j]);
        if let Curve::Arc { plane, .. } | Curve::Helix { plane, .. } = &motion.curve {
            let [u, v, _] = plane.axes();
            command[u] = true;
            command[v] = true;
        }
        let moved = self.affected(command);
        let exact_start = self.exact;
        let exact_rest: [Option<f64>; 3] =
            std::array::from_fn(|k| exact_start[k].filter(|_| !moved[k]));
        let goal = self.how.sent(moved, &[None; 3], Follows::Unknown);
        let (stands, apart) = Stands::over(&[self.how, goal]);
        if self.active.as_deref() != Some(&motion.tool) {
            return Err("decoded motion has no matching active machine tool".into());
        }
        let m = &self.prepared.model;
        let g = gauge(self.calibration(&motion.tool)?);
        let curve = motion.curve.prepare(m.options.tolerance_mm)?;
        let from = add(transform(&m.work_to_machine, motion.curve.start()), g);
        let to = add(transform(&m.work_to_machine, motion.curve.end()), g);
        let Some(off) = self.off_its_words(from) else {
            return Err(
                "decoded motion is not contiguous with machine axes after its declared route"
                    .into(),
            );
        };
        // An axis no block has named yet sets out from where it stands, and
        // one this move does not name stays there.
        let stays = command.map(|named| !named);
        let own = if off == [0.; 3] {
            None
        } else if matches!(motion.curve, Curve::Line { .. }) {
            let beside = std::array::from_fn(|j| if stays[j] { off[j] } else { 0. });
            Some(Motion {
                curve: Curve::Line {
                    start: add(start, off),
                    end: add(end, beside),
                },
                ..motion.clone()
            })
        } else {
            return Err(
                "the program's first move is an arc from a start its words do not say exactly: start the setup on a step of the output, or go over the work first"
                    .into(),
            );
        };
        let from = add(from, self.along(off, [true; 3]));
        let to = add(to, self.along(off, stays));
        at.motion = Some(motion.id);
        let dogleg = motion.kind.is_rapid()
            && motion.feed_mm_min.is_none()
            && m.rapid_mode == RapidMode::AxisIndependent;
        if dogleg && !matches!(motion.curve, Curve::Line { .. }) {
            return Err("independent-axis rapid must decode as a line endpoint command".into());
        }
        let error = crate::verification::path_error(&motion, m.options.tolerance_mm);
        let b = curve.bounds();
        let coordinate_error: Vec3 = std::array::from_fn(|k| {
            // A stationary commanded coordinate is exact, including a lathe's
            // fixed Y. Endpoint/circle tolerance cannot invent motion on it.
            let row = [
                m.work_to_machine.x[k],
                m.work_to_machine.y[k],
                m.work_to_machine.z[k],
            ];
            if (0..3).all(|j| row[j] == 0. || b.min[j] == b.max[j]) {
                0.
            } else {
                error
            }
        });
        let path = Path {
            from,
            to,
            speed: curve.length_mm()
                * m.work_to_machine
                    .x
                    .iter()
                    .chain(&m.work_to_machine.y)
                    .chain(&m.work_to_machine.z)
                    .map(|v| v * v)
                    .sum::<f64>()
                    .sqrt()
                    .next_up()
                * 1.00000001,
            work: Some(curve.clone()),
            curve: if matches!(motion.curve, Curve::Line { .. }) {
                None
            } else {
                Some(curve)
            },
            frame: m.work_to_machine.clone(),
            gauge: g,
            dogleg,
            command: stands,
            error: add(coordinate_error, apart),
            exact_start,
            exact_rest,
        };
        // The native rotational assembly/stock checker handles exact cutter
        // engagement rules. A dogleg rapid instead checks its full XYZ envelope.
        let milling = m.process == Process::Milling;
        if milling && !dogleg {
            let check = crate::stock_contact::check(
                self.replay.stock()?,
                &self.tools[&motion.tool],
                own.as_ref().unwrap_or(&motion),
                m.options.stock_contact,
                cancel,
            )?;
            for f in check.findings {
                self.finding(
                    f.finding.status,
                    "tool_stock_contact",
                    ["@tool".into(), "@stock".into()],
                    0.,
                    serde_json::to_string(&f).map_err(|e| e.to_string())?,
                    &at,
                )?;
            }
            if !check.fully_examined {
                self.finding(
                    Status::Uncertain,
                    "tool_stock_incomplete",
                    ["@tool".into(), "@stock".into()],
                    0.,
                    "native continuous stock check incomplete".into(),
                    &at,
                )?;
            }
        }
        // Skip tool/stock only where the exact milling or turning kernel checks it.
        self.check_path(&path, at, !dogleg, cancel)?;
        if milling {
            self.replay.push_checked_motion(motion, LIMIT, cancel)?;
        } else {
            self.replay.push_turn_replayed(motion, LIMIT, cancel)?;
        }
        self.axes = to;
        self.exact = exact_rest;
        self.named = std::array::from_fn(|j| self.named[j] || command[j]);
        self.how = goal;
        self.report.decoded_motions += 1;
        Ok(())
    }
    fn waypoints(
        &mut self,
        points: &[[Option<f64>; 3]],
        at: &Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        for p in points {
            let to = std::array::from_fn(|k| p[k].unwrap_or(self.axes[k]));
            let dogleg = self.prepared.model.rapid_mode == RapidMode::AxisIndependent;
            let goal = self.how.sent(p.map(|v| v.is_some()), p, Follows::Unknown);
            self.check_route(to, dogleg, goal, at.clone(), cancel)?;
            self.how = goal;
            self.axes = to;
            // A declared waypoint puts an axis at that machine position; an
            // axis it retains stays as it was.
            for (exact, declared) in self.exact.iter_mut().zip(p) {
                if declared.is_some() {
                    *exact = *declared;
                }
            }
        }
        Ok(())
    }
    /// The declared route of a change to `tool` from where the machine
    /// stands, which leaves it in the spindle: its waypoints, and the index
    /// envelope where the tool is changed. `again`: on a second run, whose
    /// envelope is declared for the change the program begins with, not for
    /// the tool it ends with. A mill's is examined itself, where it goes; a
    /// lathe's swings away with the turret, in the envelope of its own change.
    fn mount(
        &mut self,
        tool: &str,
        at: &mut Attribution,
        again: bool,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let r = self
            .prepared
            .model
            .tool_change_routes
            .get(tool)
            .ok_or("decoded tool has no declared complete route")?
            .clone();
        at.route = Some(format!("tool_change:{tool}:before_index"));
        self.waypoints(&r.before_index_mm, at, cancel)?;
        at.route = Some(format!("tool_change:{tool}:index"));
        let mut work = Budget {
            remaining: self.prepared.model.options.max_axis_tests,
            cancel,
        };
        let mut bodies = self.bodies()?;
        bodies.retain(|b| !r.replaces.contains(&b.id));
        let mut envelopes = r.index_envelopes.clone();
        if again
            && self.replay.manifest().turning.is_some()
            && let Some(last) = self.active.as_ref()
            && let Some(own) = self.prepared.model.tool_change_routes.get(last)
        {
            for solid in &own.index_envelopes {
                if !envelopes.contains(solid) {
                    envelopes.push(solid.clone());
                }
            }
        }
        let shapes = envelopes
            .iter()
            .map(|s| s.prepare(self.prepared.model.options.tolerance_mm, &mut work))
            .collect::<Result<Vec<_>, _>>()?;
        // With rotary joints the envelope is declared, as the bodies are,
        // with every joint at zero, and turns with what carries the tool.
        let carrier = self.prepared.rig.spindle();
        let envelope = Placed {
            id: "@index".into(),
            measures: measures(&self.prepared.rig, &shapes, carrier),
            shapes,
            carrier,
            coefficients: self.prepared.model.coefficients(Mount::Head),
            workpiece: false,
            tip: false,
            enclosure_only: true,
        };
        // Reject an envelope that contradicts even an endpoint assembly. A
        // complete sweep between endpoints remains an explicit caller premise.
        let old = self.bodies()?;
        let saved = self.active.clone();
        self.active = Some(tool.into());
        let new = self.bodies();
        self.active = saved.clone();
        for (state, bodies) in [(saved.clone(), old), (Some(tool.into()), new?)] {
            for b in bodies {
                if again || !r.replaces.contains(&b.id) {
                    continue;
                }
                let error = if b.tip {
                    let e = gauge_error(
                        self.calibration(state.as_deref().ok_or("index endpoint tool missing")?)?,
                    );
                    let e = [mul(e[1], -1.), mul(e[0], -1.)];
                    match &self.carried {
                        None => e,
                        Some(c) => carried::tool_error(c.tool(), e),
                    }
                } else {
                    [[0.; 3]; 2]
                };
                for shape in &b.shapes {
                    let turned = self
                        .carried
                        .as_ref()
                        .filter(|_| b.carrier != carrier)
                        .map(|c| c.beside_tool(&self.prepared, b.carrier, shape));
                    let shape = turned.as_ref().unwrap_or(shape);
                    if !envelope.shapes.iter().any(|s| {
                        s.contains(
                            shape,
                            [0.; 3],
                            error,
                            self.prepared.model.options.tolerance_mm,
                        )
                    }) {
                        return Err(format!(
                            "index envelope for {tool} does not enclose endpoint body {} with calibration margins",
                            b.id
                        ));
                    }
                }
            }
        }
        // Envelope shares only contacts explicitly allowed for every body it replaces.
        let mut retained = vec![];
        for b in &bodies {
            if !r.replaces.iter().all(|id| self.allowed(id, &b.id)) {
                retained.push(b.clone());
            }
        }
        retained.push(envelope);
        if self.carried.is_some() {
            self.carried_route(self.axes, false, Some(retained), self.how, at, cancel)?;
        } else {
            let path = Path::route(self.axes, self.axes, false, &[self.how; 2]);
            self.check_bodies(&retained, &path, at, false, &mut work)?;
        }
        self.active = Some(tool.into());
        self.lend(saved.as_deref(), tool)?;
        at.route = Some(format!("tool_change:{tool}:after_index"));
        self.waypoints(&r.after_index_mm, at, cancel)
    }
    fn change_tool(
        &mut self,
        tool: &str,
        tip: Vec3,
        mut at: Attribution,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        self.mount(tool, &mut at, false, cancel)?;
        let (frame, offset) = self.placement(tool)?;
        let expected = add(transform(&frame, tip), offset);
        if self.off_its_words(expected).is_none() {
            return Err(format!(
                "declared route for {tool} does not end at decoded post-change tip/gauge position"
            ));
        }
        self.replay.change_tool(tool)?;
        let tolerance = self.prepared.model.options.tolerance_mm;
        let apart = sub(self.replay.position(), tip);
        let near = |j: usize, word: f64| apart[j].abs() <= word + tolerance;
        if (0..3).any(|j| {
            let word = j < 2 && !self.named[j];
            !near(j, if word { self.word_mm } else { 0. })
        }) {
            return Err("decoded change differs from bound stock-replay tool-change pose".into());
        }
        // (However little beside: the next move starts exactly there.)
        if self.word_mm > 0. && (0..2).any(|j| !self.named[j] && apart[j] != 0.) {
            self.replay.stand_at(tip);
        }
        self.check_route(self.axes, false, self.how, at, cancel)?;
        self.report.tool_changes += 1;
        Ok(())
    }
    /// Keep definite findings when a later budget, cancellation or route
    /// failure leaves the remainder unproven. Uncertainty never downgrades a
    /// collision already established in an earlier decoded prefix.
    pub fn incomplete(&self, reason: String) -> Report {
        let mut report = self.report.clone();
        report.complete = false;
        if report.status == Status::Clear {
            report.status = Status::Uncertain;
        }
        report.findings.push(Finding {
            status: Status::Uncertain,
            kind: "machine_check_incomplete".into(),
            bodies: ["machine".into(), "program".into()],
            motion_id: None,
            event_index: self.last_event,
            route: None,
            fraction: 0.,
            detail: reason,
        });
        report
    }
    /// What the program meets as it is run again from where a run is known to
    /// leave the machine, its opening blocks given so far: to choose where
    /// they turn its rotary joints before all of it is checked. `finish` checks
    /// the same with the rest. The session is of no more use then.
    pub fn opens_again(
        &mut self,
        axes: Vec3,
        rotary_rad: [f64; 2],
        tool: &str,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Finding>, String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        self.failed = true;
        self.calibration(tool)?;
        let mark = self.report.findings.len();
        self.axes = axes;
        self.exact = [None; 3];
        self.how = (self.how).sent([true; 3], &[None; 3], Follows::Unknown);
        self.active = Some(tool.into());
        if let Some(c) = &mut self.carried {
            c.stand_at(rotary_rad);
        }
        let route = self.prepared.model.program_end_route_mm.clone();
        let at = Attribution {
            route: Some("program_end".into()),
            ..Default::default()
        };
        self.waypoints(&route, &at, cancel)?;
        self.run_again(cancel)?;
        Ok(self.report.findings.split_off(mark))
    }
    pub fn finish(
        &mut self,
        expected_motions: u64,
        cancel: &impl CancelSignal,
    ) -> Result<&Report, String> {
        if self.failed || self.finished {
            return Err("machine session is failed or finished".into());
        }
        self.failed = true;
        if expected_motions != self.report.decoded_motions {
            return Err("machine check did not cover every decoded posted motion".into());
        }
        let pending = self.cycle_axes.take();
        self.flush_cycle(pending, cancel)?;
        let route = self.prepared.model.program_end_route_mm.clone();
        self.waypoints(
            &route,
            &Attribution {
                route: Some("program_end".into()),
                ..Default::default()
            },
            cancel,
        )?;
        self.run_again(cancel)?;
        self.report.complete = true;
        self.finished = true;
        self.failed = false;
        Ok(&self.report)
    }
}
/// Half a step of a program's X and Y words, from its machine's output units
/// and decimals; nothing where the definition does not state them.
fn half_word(machine: &serde_json::Value) -> f64 {
    let unit = match machine.get("output_units").and_then(|u| u.as_str()) {
        Some("inch") => 25.4,
        Some("mm") => 1.,
        _ => return 0.,
    };
    match machine.get("decimals").and_then(|d| d.as_i64()) {
        Some(decimals @ 0..=12) => 0.5 * unit * 10f64.powi(-(decimals as i32)),
        _ => 0.,
    }
}
