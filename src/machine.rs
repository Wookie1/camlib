//! Declared machine crash checking of decoded programs (#116).
//!
//! Physical dimensions, calibration bounds, axis ownership and controller
//! routes are supplied by the caller. This module never controls a machine.
//! Convex solids translate continuously, and turn with the rotary joints the
//! machine's kinematics declare (`rotary`, #3). Tool changers are not part of
//! that chain: they need caller-declared complete swept envelopes.
mod geometry;
mod lathe;
mod rotary;
mod session;
pub(crate) use lathe::{Lathe, LathePath, LatheStock, LatheTool, WorkSpindle};
pub use rotary::{JointContact, JointMoveReport};
pub use session::Session;

use crate::{
    kinematics::{Kinematics, Side},
    motion::{Vec3, WorkFrame},
    stock::CancelSignal,
    tool::PreparedAssembly,
    verification::Status,
};
pub use geometry::Solid;
use geometry::{Budget, Shape, add, point, sub};
use rotary::{Carrier, Measure, Rig, measures};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Process {
    Milling,
    Turning,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Drive {
    Head,
    Table,
    Fixed,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Mount {
    Fixed,
    Head,
    Table,
    Workpiece,
    /// Turns with the declared rotary joint `joint` (its place in
    /// `Kinematics::joints`) and with every joint that carries that one.
    Rotary {
        joint: usize,
    },
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum RapidMode {
    Linear,
    AxisIndependent,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Axis {
    pub drive: Drive,
    pub min_mm: f64,
    pub max_mm: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Body {
    pub id: String,
    pub component: String,
    pub mount: Mount,
    pub solids: Vec<Solid>,
    /// All shapes for an indexed body, keyed by selected tool ("" is empty).
    /// Empty means the geometry does not change at tool selection.
    pub indexed_solids: BTreeMap<String, Vec<Solid>>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolCalibration {
    pub tool: String,
    pub length_register: u32,
    /// Complete physical tool-body enclosure relative to the controlled point.
    /// Empty uses the native assembly. Required for curved face-grooving tools
    /// whose axisymmetric stock envelope does not locate their body in 3D.
    pub body_solids: Vec<Solid>,
    /// Expected correctly calibrated gauge-to-controlled-point offset. The
    /// controller's register and physical tool are assumed to agree within
    /// this declared range; actual setup mistakes cannot be measured here.
    pub gauge_offset_min_mm: Vec3,
    pub gauge_offset_max_mm: Vec3,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllowedContact {
    pub bodies: [String; 2],
    pub reason: String,
    /// A body allowed to touch `@stock`: the least area (mm²) of one of its
    /// faces that must meet the stock as the setup starts, the shop's number
    /// for how much grip the part needs (#561). Absent: any contact will do.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_contact_mm2: Option<f64>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolRoute {
    pub reference: String,
    /// Absolute machine-axis waypoints. None explicitly retains that axis.
    pub before_index_mm: Vec<[Option<f64>; 3]>,
    /// Complete enclosure of all changing bodies and both tool assemblies
    /// throughout indexing, in the carrier's zero-axis frame.
    pub index_envelopes: Vec<Solid>,
    pub replaces: Vec<String>,
    pub after_index_mm: Vec<[Option<f64>; 3]>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Options {
    pub tolerance_mm: f64,
    pub spatial_resolution_mm: f64,
    pub max_axis_tests: u64,
    pub max_findings: usize,
    pub stock_contact: crate::stock_contact::Options,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model {
    pub version: u32,
    pub units: String,
    pub id: String,
    pub revision: String,
    pub process: Process,
    pub axes: [Axis; 3],
    pub work_offset: u8,
    pub work_to_machine: WorkFrame,
    /// Calibration uncertainty of the common work/fixture/stock frame.
    pub work_error_min_mm: Vec3,
    pub work_error_max_mm: Vec3,
    pub initial_axes_mm: Vec3,
    pub initial_tool: Option<String>,
    pub rapid_mode: RapidMode,
    pub controller_reference: String,
    pub tools: Vec<ToolCalibration>,
    pub bodies: Vec<Body>,
    /// Explicit absence, with a reason, for components the machine lacks.
    pub absent_components: BTreeMap<String, String>,
    pub allowed_contacts: Vec<AllowedContact>,
    pub tool_change_routes: BTreeMap<String, ToolRoute>,
    pub program_end_route_mm: Vec<[Option<f64>; 3]>,
    pub options: Options,
    /// The machine's rotary joints. With them the work's coordinates are the
    /// part's: `workpiece` bodies and shared stock are placed by
    /// `Kinematics::part_to_machine` and turn with the last work side joint.
    /// Left out of the written form when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kinematics: Option<Kinematics>,
    /// Where the rotary joints stand at the start, beside
    /// `initial_axes_mm`. Absent: every one at its zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_rotary_rad: Option<[f64; 2]>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Finding {
    pub status: Status,
    pub kind: String,
    pub bodies: [String; 2],
    pub motion_id: Option<u64>,
    pub event_index: Option<usize>,
    pub route: Option<String>,
    pub fraction: f64,
    pub detail: String,
}
impl Finding {
    /// Whether this is about the same thing met on the same way, wherever in
    /// the program: its status, its kind, its two bodies whichever is named
    /// first, and its route.
    fn is_of(&self, status: Status, kind: &str, bodies: &[String; 2], route: Option<&str>) -> bool {
        self.status == status
            && self.kind == kind
            && self.route.as_deref() == route
            && same_pair(&self.bodies, bodies)
    }
}
fn same_pair(a: &[String; 2], b: &[String; 2]) -> bool {
    a == b || (a[0] == b[1] && a[1] == b[0])
}
/// What a full list of findings has once or more already, and was met again:
/// how often more, and at which first and last motion of those.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Unlisted {
    pub status: Status,
    pub kind: String,
    pub bodies: [String; 2],
    pub route: Option<String>,
    pub count: u64,
    pub first_motion_id: Option<u64>,
    pub last_motion_id: Option<u64>,
}
#[derive(Clone, Debug, Serialize)]
pub struct Report {
    pub algorithm: &'static str,
    pub model_sha256: String,
    pub status: Status,
    pub complete: bool,
    pub decoded_motions: u64,
    pub tool_changes: u64,
    /// At most `Options::max_findings`, and past those the first of each
    /// different thing that is met later.
    pub findings: Vec<Finding>,
    /// What was met more often than `findings` lists. Left out of the written
    /// form when every finding is listed.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub unlisted: Vec<Unlisted>,
    pub allowed_contacts: Vec<AllowedContact>,
    pub scope: Vec<String>,
}

impl Report {
    /// How many different things `findings` lists.
    fn different(&self) -> usize {
        let mut seen = std::collections::BTreeSet::new();
        for f in &self.findings {
            let [a, b] = &f.bodies;
            let pair = if a <= b { (a, b) } else { (b, a) };
            seen.insert((f.status == Status::Violation, &f.kind, &f.route, pair));
        }
        seen.len()
    }
    fn count_unlisted(&mut self, more: Unlisted) {
        let same = |u: &&mut Unlisted| {
            u.status == more.status
                && u.kind == more.kind
                && u.route == more.route
                && same_pair(&u.bodies, &more.bodies)
        };
        if let Some(u) = self.unlisted.iter_mut().find(same) {
            u.count += more.count;
            u.first_motion_id = u.first_motion_id.or(more.first_motion_id);
            u.last_motion_id = more.last_motion_id.or(u.last_motion_id);
        } else {
            self.unlisted.push(more);
        }
    }
}

fn range_ok(a: Vec3, b: Vec3) -> bool {
    point(a) && point(b) && (0..3).all(|k| a[k] <= 0. && b[k] >= 0.)
}
fn text(s: &str) -> bool {
    !s.trim().is_empty() && s.len() <= 4096
}
fn gauge(t: &ToolCalibration) -> Vec3 {
    std::array::from_fn(|k| (t.gauge_offset_min_mm[k] + t.gauge_offset_max_mm[k]) / 2.)
}
fn gauge_error(t: &ToolCalibration) -> [Vec3; 2] {
    let g = gauge(t);
    [sub(t.gauge_offset_min_mm, g), sub(t.gauge_offset_max_mm, g)]
}
fn interval_add(a: [Vec3; 2], b: [Vec3; 2]) -> [Vec3; 2] {
    [add(a[0], b[0]), add(a[1], b[1])]
}
fn vector(frame: &WorkFrame, p: Vec3) -> Vec3 {
    std::array::from_fn(|k| frame.x[k] * p[0] + frame.y[k] * p[1] + frame.z[k] * p[2])
}
fn transform(frame: &WorkFrame, p: Vec3) -> Vec3 {
    add(vector(frame, p), frame.origin_mm)
}

/// The sections of a tool assembly as enclosing prisms, tip at the origin.
fn assembly_shapes<C: CancelSignal>(
    tool: &PreparedAssembly,
    resolution: f64,
    work: &mut Budget<'_, C>,
) -> Result<Vec<Shape>, String> {
    crate::verification::parts(tool)?
        .iter()
        .map(|part| {
            let r = part.radius.max_over(part.min, part.max);
            Shape::cylinder(r, [part.min, part.max], resolution, work)
        })
        .collect()
}

#[derive(Clone)]
pub(crate) struct Placed {
    id: String,
    shapes: Vec<Shape>,
    /// What carries it, and the whole body's and each shape's measure.
    carrier: Carrier,
    measures: Vec<Measure>,
    coefficients: Vec3,
    workpiece: bool,
    tip: bool,
    enclosure_only: bool,
}
pub struct Prepared {
    model: Model,
    bodies: BTreeMap<String, Vec<Placed>>,
    allowed: BTreeSet<[String; 2]>,
    digest: String,
    rig: Rig,
}
impl Prepared {
    /// [`Self::standing`] within a work limit of its own.
    pub(crate) fn stand(
        &self,
        gauge_length_mm: f64,
        tool: &PreparedAssembly,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Placed>, String> {
        let mut work = Budget {
            remaining: self.model.options.max_axis_tests,
            cancel,
        };
        self.standing(gauge_length_mm, tool, &mut work)
    }
    fn allows(&self, a: &str, b: &str) -> bool {
        let mut p = [a.to_string(), b.to_string()];
        p.sort();
        self.allowed.contains(&p)
    }
    /// Every declared body as it is with `tool` selected ("" for none).
    fn state(&self, tool: &str) -> Result<Vec<Placed>, String> {
        let mut bodies = vec![];
        for (id, variants) in &self.bodies {
            let variant = if variants.len() == 1
                && self
                    .model
                    .bodies
                    .iter()
                    .find(|b| &b.id == id)
                    .unwrap()
                    .indexed_solids
                    .is_empty()
            {
                &variants[0]
            } else {
                variants
                    .iter()
                    .find(|b| b.id == tool)
                    .ok_or("indexed body state missing")?
            };
            let mut b = variant.clone();
            b.id = id.clone();
            bodies.push(b);
        }
        Ok(bodies)
    }
    /// The tool assembly as a body, its shapes placed with every joint at
    /// zero.
    fn tool_body(&self, shapes: Vec<Shape>) -> Placed {
        let carrier = self.rig.spindle();
        Placed {
            id: "@tool".into(),
            measures: measures(&self.rig, &shapes, carrier),
            shapes,
            carrier,
            coefficients: self.model.coefficients(Mount::Head),
            workpiece: false,
            tip: true,
            enclosure_only: true,
        }
    }
}
impl Model {
    pub fn prepare(&self, cancel: &impl CancelSignal) -> Result<Prepared, String> {
        let o = &self.options;
        if self.version != 1
            || self.units != "mm"
            || !crate::tool::valid_id(&self.id)
            || !text(&self.revision)
            || !(1..=9).contains(&self.work_offset)
            || !text(&self.controller_reference)
            || !o.tolerance_mm.is_finite()
            || !(1e-7..=0.1).contains(&o.tolerance_mm)
            || !o.spatial_resolution_mm.is_finite()
            || !(o.tolerance_mm..=1.).contains(&o.spatial_resolution_mm)
            || !(1..=100_000_000).contains(&o.max_axis_tests)
            || !(1..=1024).contains(&o.max_findings)
        {
            return Err("machine model needs version 1, mm, identities, work offset, controller reference and finite positive checking budgets".into());
        }
        self.work_to_machine.validate()?;
        if self.kinematics.is_none()
            && (self.work_to_machine.z != [0., 0., 1.]
                || self.process == Process::Turning
                    && (self.work_to_machine.x != [1., 0., 0.]
                        || self.work_to_machine.y != [0., 1., 0.]))
        {
            return Err("a tilted work frame needs the machine's rotary joints: declare MachineModel.kinematics. Without them the model covers upright three-axis milling and XZ turning".into());
        }
        let rig = Rig::new(self)?;
        if let Some(start) = self.initial_rotary_rad {
            for (k, &at) in start.iter().enumerate() {
                let Some(joint) = rig.turns.get(k) else {
                    if at != 0. {
                        return Err(
                            "initial_rotary_rad gives an angle for a rotary joint the kinematics do not declare".into(),
                        );
                    }
                    continue;
                };
                if !at.is_finite()
                    || at.abs() > 1e6
                    || joint.travel.is_some_and(|[lo, hi]| at < lo || at > hi)
                {
                    return Err(format!(
                        "rotary joint {} starts at {:.3}°, outside its declared travel",
                        joint.word,
                        at.to_degrees()
                    ));
                }
            }
        }
        if !range_ok(self.work_error_min_mm, self.work_error_max_mm) || !point(self.initial_axes_mm)
        {
            return Err("machine calibration error bounds must be finite and enclose zero".into());
        }
        for (k, a) in self.axes.iter().enumerate() {
            if !a.min_mm.is_finite()
                || !a.max_mm.is_finite()
                || a.min_mm.abs() > 1e6
                || a.max_mm.abs() > 1e6
                || a.min_mm > a.max_mm
                || (a.drive == Drive::Fixed) != (a.min_mm == a.max_mm)
            {
                return Err(format!(
                    "machine axis {} needs ordered travel and an initial position inside it; fixed axes have equal limits",
                    ["X", "Y", "Z"][k]
                ));
            }
        }
        // The start position by the travel rule (`crate::travel`): a declared
        // machine-axis position, compared exactly; on a limit is inside.
        if let Some(found) = crate::travel::axes_outside(
            &crate::travel::Travel::tip(
                std::array::from_fn(|k| self.axes[k].min_mm),
                std::array::from_fn(|k| self.axes[k].max_mm),
            ),
            self.initial_axes_mm,
        ) {
            return Err(format!(
                "machine axis {} needs ordered travel and an initial position inside it; fixed axes have equal limits",
                ["X", "Y", "Z"][found.axis]
            ));
        }
        o.stock_contact.validate()?;
        let mut tool_ids = BTreeSet::new();
        for t in &self.tools {
            if self.process == Process::Milling && !t.body_solids.is_empty() {
                return Err("milling body_solids must be empty: physical assemblies come from ToolAssembly; model spindle accessories as machine bodies".into());
            }
            if !crate::tool::valid_id(&t.tool)
                || !tool_ids.insert(t.tool.clone())
                || t.length_register == 0
                || !point(t.gauge_offset_min_mm)
                || !point(t.gauge_offset_max_mm)
                || (0..3).any(|k| t.gauge_offset_min_mm[k] > t.gauge_offset_max_mm[k])
            {
                return Err("machine tool calibrations need unique tool IDs, registers and finite ordered gauge bounds".into());
            }
            if !self.tool_change_routes.contains_key(&t.tool) {
                return Err(format!(
                    "machine tool {} needs a complete declared tool-change route",
                    t.tool
                ));
            }
        }
        if self.tools.is_empty()
            || self
                .initial_tool
                .as_ref()
                .is_some_and(|t| !tool_ids.contains(t))
            || self
                .tool_change_routes
                .keys()
                .any(|t| !tool_ids.contains(t))
        {
            return Err("machine model has missing or foreign tool calibration/route".into());
        }
        let components: &[&str] = match self.process {
            Process::Milling => &["spindle_head", "column", "table", "enclosure"],
            Process::Turning => &[
                "turret",
                "other_tools",
                "chuck",
                "tailstock",
                "quill",
                "steady_rest",
                "bed",
                "enclosure",
            ],
        };
        let present: BTreeSet<_> = self.bodies.iter().map(|b| b.component.as_str()).collect();
        for c in components {
            if present.contains(c) == self.absent_components.contains_key(*c) {
                return Err(format!(
                    "machine component {c} must be modelled or explicitly declared absent, once"
                ));
            }
        }
        if self
            .absent_components
            .iter()
            .any(|(k, v)| !components.contains(&k.as_str()) || !text(v))
        {
            return Err("unknown or unexplained absent machine component".into());
        }
        if self.process == Process::Milling && !present.contains("spindle_head")
            || self.process == Process::Turning && !present.contains("chuck")
        {
            return Err("machine must include its spindle/head or lathe chuck geometry".into());
        }
        let mut ids = BTreeSet::new();
        let mut work = Budget {
            remaining: o.max_axis_tests,
            cancel,
        };
        let mut bodies = BTreeMap::new();
        for b in &self.bodies {
            if !crate::tool::valid_id(&b.id)
                || b.id.starts_with('@')
                || !ids.insert(b.id.clone())
                || b.solids.is_empty() && b.indexed_solids.is_empty()
            {
                return Err("machine bodies need unique IDs and nonempty solid geometry".into());
            }
            if !components.contains(&b.component.as_str())
                && !["fixture", "protected_target", "auxiliary", "tool_carrier"]
                    .contains(&b.component.as_str())
            {
                return Err(format!("unknown machine body component {}", b.component));
            }
            if !b.indexed_solids.is_empty()
                && tool_ids
                    .iter()
                    .chain(std::iter::once(&String::new()))
                    .any(|id| !b.indexed_solids.contains_key(id))
            {
                return Err(format!(
                    "indexed body {} needs every tool state and the empty state",
                    b.id
                ));
            }
            if let Mount::Rotary { joint } = b.mount
                && joint >= rig.turns.len()
            {
                return Err(format!(
                    "machine body {} is mounted on rotary joint {joint}, and the model's kinematics declare {} (counted from 0)",
                    b.id,
                    rig.turns.len()
                ));
            }
            let carrier = rig.mount(b.mount);
            let mut variants = vec![];
            let states: Vec<_> = if b.indexed_solids.is_empty() {
                vec![(String::new(), &b.solids)]
            } else {
                b.indexed_solids
                    .iter()
                    .map(|(k, v)| (k.clone(), v))
                    .collect()
            };
            for (state, extra) in states {
                let mut shapes = vec![];
                let parts: Vec<_> = if b.indexed_solids.is_empty() {
                    extra.iter().collect()
                } else {
                    b.solids.iter().chain(extra).collect()
                };
                if parts.is_empty() {
                    return Err(format!(
                        "indexed machine body {} has an empty geometry state",
                        b.id
                    ));
                }
                for s in parts {
                    let shape = s.prepare(o.tolerance_mm, &mut work)?;
                    shapes.push(if b.mount == Mount::Workpiece {
                        let place = rig.place.frame();
                        shape.transformed(|p| transform(&place, p), |p| vector(&place, p))
                    } else {
                        shape
                    });
                }
                variants.push(Placed {
                    id: state,
                    measures: measures(&rig, &shapes, carrier),
                    shapes,
                    carrier,
                    coefficients: self.coefficients(b.mount),
                    workpiece: b.mount == Mount::Workpiece,
                    tip: false,
                    enclosure_only: false,
                });
            }
            bodies.insert(b.id.clone(), variants);
        }
        ids.insert("@tool".into());
        ids.insert("@stock".into());
        let mut allowed = BTreeSet::new();
        for a in &self.allowed_contacts {
            let mut pair = a.bodies.clone();
            pair.sort();
            if pair[0] == pair[1]
                || pair.iter().any(|id| !ids.contains(id))
                || !text(&a.reason)
                || pair == ["@stock".to_string(), "@tool".to_string()]
                || !allowed.insert(pair)
            {
                return Err("allowed contacts must name distinct existing bodies with a reason; tool/stock contact is checked by the cutting kernel".into());
            }
        }
        for (id, r) in &self.tool_change_routes {
            if !text(&r.reference)
                || r.index_envelopes.is_empty()
                || !r.replaces.iter().any(|id| id == "@tool")
                || r.replaces
                    .iter()
                    .any(|id| !ids.contains(id) || id == "@stock")
                || r.replaces.iter().collect::<BTreeSet<_>>().len() != r.replaces.len()
            {
                return Err(format!(
                    "tool-change route {id} needs a reference, complete index envelopes and explicit replaced bodies including @tool"
                ));
            }
            for s in &r.index_envelopes {
                s.prepare(o.tolerance_mm, &mut work)?;
            }
            for p in r.before_index_mm.iter().chain(&r.after_index_mm) {
                validate_waypoint(p)?;
            }
            for b in &self.bodies {
                if r.replaces.contains(&b.id) && rig.mount(b.mount).side != Some(Side::Head) {
                    return Err(format!("route {id} may only replace head-mounted bodies"));
                }
                if !b.indexed_solids.is_empty() && !r.replaces.contains(&b.id) {
                    return Err(format!("route {id} must enclose indexed body {}", b.id));
                }
            }
        }
        for p in &self.program_end_route_mm {
            validate_waypoint(p)?;
        }
        Ok(Prepared {
            model: self.clone(),
            bodies,
            allowed,
            digest: crate::verification::identity(self)?,
            rig,
        })
    }
    fn coefficients(&self, mount: Mount) -> Vec3 {
        let side = match mount {
            Mount::Fixed => None,
            Mount::Head => Some(Side::Head),
            Mount::Table | Mount::Workpiece => Some(Side::Work),
            Mount::Rotary { joint } => self
                .kinematics
                .as_ref()
                .and_then(|k| k.joints.get(joint))
                .map(|j| j.side),
        };
        std::array::from_fn(|k| match (side, self.axes[k].drive) {
            (Some(Side::Head), Drive::Head | Drive::Fixed) => 1.,
            (Some(Side::Work), Drive::Table) => -1.,
            _ => 0.,
        })
    }
}
fn validate_waypoint(p: &[Option<f64>; 3]) -> Result<(), String> {
    if p.iter().flatten().any(|v| !v.is_finite() || v.abs() > 1e6) || p.iter().all(Option::is_none)
    {
        Err(
            "machine route waypoint needs finite axis positions and at least one commanded axis"
                .into(),
        )
    } else {
        Ok(())
    }
}
