//! A lathe whose spindle is also the C axis, its turret and every tool on it
//! (#15), over the moves of a mill-turn program.
//!
//! The declaration is [`Model`] with one rotary joint, C, that turns the work
//! with the chuck and its jaws. The turret is one joint more on the tool's
//! side ([`Rig::with_turret`]): a [`crate::kinematics::Kinematics`] cannot
//! hold it, since it tilts no tool but takes another into its place, and its
//! axis is as a rule the spindle's. Every tool of the job is a body on it by
//! the tool's own id, placed by its measured offset at the angle the turret
//! has when that tool works. So the tools beside the one at work are where
//! they are, and a refusal names the one that would meet the part.
//!
//! Every pair of bodies on different carriers, and every body and the stock,
//! is proven apart over the whole move by [`Query`]; anything else refuses
//! it. The tool at work and the stock are the cutting kernels' to check.
use super::{
    Drive, Model, Mount, Placed, Prepared, Process, RapidMode, Solid, ToolRoute, assembly_shapes,
    gauge, gauge_error,
    geometry::{Budget, Shape, add, sub},
    rotary::{
        Loose, Meeting, Query, Rig, Rigid, Role, STILL_MM, StockTree, Target, Track, along,
        measures, norm, place_of,
    },
};
use crate::{
    dexel::DexelStock,
    kinematics::{Joints, RotaryJoint, Side},
    motion::{PreparedCurve, Vec3},
    stock::CancelSignal,
    tool::PreparedAssembly,
    turning::{
        mill::Turret,
        ops::{ControlledPoint, tool_geometry},
        stock::TurnStock,
        tool::{Insert, TurningTool},
    },
};
use std::f64::consts::TAU;

/// Two directions, or two angles, nearer than this are one (up to the
/// rounding of a conversion from degrees).
const SAME: f64 = 1e-9;
/// The turret's place among the rotary joints: after C.
const TURRET: usize = 1;

/// A tool on the turret.
pub(crate) enum LatheTool<'a> {
    Turning {
        tool: &'a TurningTool,
        controlled_point: ControlledPoint,
    },
    /// `axis`: from the tip along the tool, in the lathe's directions.
    Live {
        tool: &'a PreparedAssembly,
        axis: Vec3,
    },
}
impl LatheTool<'_> {
    fn id(&self) -> &str {
        match self {
            Self::Turning { tool, .. } => &tool.id,
            Self::Live { tool, .. } => &tool.definition().id,
        }
    }
}

/// What stands in the chuck.
#[derive(Clone, Copy)]
pub(crate) enum LatheStock<'a> {
    Turned(&'a TurnStock),
    Milled(&'a DexelStock),
}
/// Where the main spindle is during a move.
#[derive(Clone, Copy)]
pub(crate) enum WorkSpindle {
    /// C goes from one angle to the other.
    At([f64; 2]),
    /// It turns, or stopped where nobody knows.
    Any,
}
/// How the tip runs, in the lathe's own coordinates.
pub(crate) enum LathePath<'a> {
    /// Every axis straight from its one end to the other, together or
    /// (`independent`) each on its own.
    Line {
        ends: [Vec3; 2],
        independent: bool,
    },
    /// A circle, C held.
    Curve(&'a PreparedCurve),
}

struct Station {
    id: String,
    gauge: Vec3,
    /// The calibration interval of `gauge` about it.
    error: [Vec3; 2],
    /// The turret's angle with this tool at work.
    angle: f64,
}
/// Boxes round the stock as it was after `made` moves. Stock is only ever
/// removed, so they enclose it afterwards too.
struct Boxes {
    made: u64,
    turned: bool,
    tree: StockTree,
}

pub(crate) struct Lathe {
    prepared: Prepared,
    /// The declared bodies, then the tools in the order of `stations`.
    bodies: Vec<Placed>,
    stations: Vec<Station>,
    turret: bool,
    boxes: Option<Boxes>,
}

/// A turning tool as a box round each of its pieces, the controlled point at
/// the origin, in the lathe's directions.
pub(super) fn turning_shapes(
    tool: &TurningTool,
    controlled_point: ControlledPoint,
) -> Result<Vec<Shape>, String> {
    let geometry = tool_geometry(tool, controlled_point)?;
    if tool
        .body
        .as_ref()
        .and_then(|b| b.insert.as_ref())
        .is_some_and(|b| b.curved_for_diameter_mm.is_some())
    {
        return Err(format!(
            "curved face-grooving tool {} needs complete ToolCalibration.body_solids: its axisymmetric stock envelope cannot locate the physical body in 3D",
            tool.id
        ));
    }
    let mut shapes = vec![];
    for (i, pieces) in [geometry.insert_body, geometry.holder_body]
        .into_iter()
        .enumerate()
    {
        for piece in pieces {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for v in piece {
                let v = [v[1] - geometry.tip[1], v[2], v[0] - geometry.tip[0]];
                for k in 0..3 {
                    lo[k] = lo[k].min(v[k]);
                    hi[k] = hi[k].max(v[k]);
                }
            }
            if i == 0
                && let Insert::Drill { diameter_mm, .. } = tool.insert
            {
                for k in 0..2 {
                    lo[k] = -diameter_mm / 2.;
                    hi[k] = diameter_mm / 2.;
                }
            }
            shapes.push(Shape::aabb(lo, hi));
        }
    }
    Ok(shapes)
}

/// The greatest size anything in the box has.
fn size(range: &[Vec3; 2]) -> f64 {
    norm(std::array::from_fn(|k| {
        range[0][k].abs().max(range[1][k].abs())
    }))
}

/// The declaration fits the job's lathe: one C axis, turning the same way
/// about the same line, and nothing that belongs to another kind of check.
fn agrees(model: &Model, c: &RotaryJoint, independent_rapids: bool) -> Result<(), String> {
    if model.process != Process::Turning {
        return Err("the machine model of a mill-turn job is a lathe's (process \"turning\")".into());
    }
    let declared = model
        .kinematics
        .as_ref()
        .filter(|k| k.joints.len() == 1 && k.joints[0].side == Side::Work)
        .ok_or("the machine model of a mill-turn job needs its C axis: kinematics with that one work side joint (LatheAxes.kinematics gives it)")?;
    let joint = &declared.joints[0];
    let near = |a: f64, b: f64| (a - b).abs() <= SAME * (1. + a.abs());
    let same_travel = match (joint.travel_rad, c.travel_rad) {
        (None, None) => true,
        (Some(a), Some(b)) => near(a[0], b[0]) && near(a[1], b[1]),
        _ => false,
    };
    if joint.word != c.word
        || (0..3).any(|k| !near(joint.axis[k], c.axis[k]))
        || !same_travel
        || !near(joint.max_rate_rad_s, c.max_rate_rad_s)
    {
        return Err(
            "the machine model's C axis is not the job's: declare the same direction, travel and rate in both"
                .into(),
        );
    }
    let place = &declared.part_to_machine;
    if [place.x, place.y, place.z] != [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
        return Err(
            "the machine model turns the part against the lathe's axes: part_to_machine of a lathe only shifts it"
                .into(),
        );
    }
    let off = [0, 1].map(|k| place.origin_mm[k] - joint.point_mm[k]);
    if metallic::hypot(off[0], off[1]) > model.options.tolerance_mm {
        return Err(
            "the machine model's C axis does not pass through the part's own axis (x = y = 0)"
                .into(),
        );
    }
    if (model.rapid_mode == RapidMode::AxisIndependent) != independent_rapids {
        return Err(
            "the machine model's rapid_mode and the lathe's independent_rapids say different things of a rapid"
                .into(),
        );
    }
    if !model.tool_change_routes.is_empty() || !model.program_end_route_mm.is_empty() {
        return Err("a mill-turn program states every move to and from a tool change itself, and the index is checked as the turret's turn: leave tool_change_routes and program_end_route_mm out of its machine model".into());
    }
    if let Some(b) = model.bodies.iter().find(|b| !b.indexed_solids.is_empty()) {
        return Err(format!(
            "machine body {}: on a mill-turn lathe the turret turns its bodies, so they have one shape: leave indexed_solids out",
            b.id
        ));
    }
    Ok(())
}

impl Lathe {
    pub fn new(
        declared: &Model,
        turret: Option<&Turret>,
        c: &RotaryJoint,
        independent_rapids: bool,
        tools: &[(u32, LatheTool<'_>)],
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        agrees(declared, c, independent_rapids)?;
        if let Some(t) = turret {
            if !t.point_mm.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
                || (norm(t.axis) - 1.).abs() > SAME
            {
                return Err("the turret needs a unit axis and a finite point of it".into());
            }
            if let Some(id) = t
                .stations_rad
                .keys()
                .find(|id| !tools.iter().any(|(_, tool)| tool.id() == **id))
            {
                return Err(format!(
                    "the turret has a station for {id:?}, which is no tool of the job: declare what else it holds as bodies of the machine model (component other_tools)"
                ));
            }
        }
        if let Some(t) = declared
            .tools
            .iter()
            .find(|t| !tools.iter().any(|(_, tool)| tool.id() == t.tool))
        {
            return Err(format!(
                "the machine model calibrates {:?}, which is no tool of the job",
                t.tool
            ));
        }
        let mut model = declared.clone();
        // The index is checked as the turn it is ([`Lathe::change`]), so no
        // envelope stands for it: `Model::prepare` reads this one only as a
        // solid.
        model.tool_change_routes = declared
            .tools
            .iter()
            .map(|t| {
                let route = ToolRoute {
                    reference: "the turret's declared axis".into(),
                    before_index_mm: vec![],
                    index_envelopes: vec![Solid::Box {
                        min_mm: [-1.; 3],
                        max_mm: [1.; 3],
                    }],
                    replaces: vec!["@tool".into()],
                    after_index_mm: vec![],
                };
                (t.tool.clone(), route)
            })
            .collect();
        let mut prepared = model.prepare(cancel)?;
        if let Some(t) = turret {
            prepared.rig = prepared.rig.with_turret(t.axis, t.point_mm);
        }
        let rig = &prepared.rig;
        let mut bodies = prepared.state("")?;
        for b in &mut bodies {
            let on_turret = turret.is_some()
                && b.carrier == rig.mount(Mount::Head)
                && model.bodies.iter().any(|d| {
                    d.id == b.id && matches!(d.component.as_str(), "turret" | "other_tools")
                });
            if on_turret {
                b.carrier = rig.spindle();
            }
            b.measures = measures(rig, &b.shapes, b.carrier);
        }
        let mut work = Budget {
            remaining: model.options.max_axis_tests,
            cancel,
        };
        let mut stations = vec![];
        for (offset, tool) in tools {
            let id = tool.id();
            let calibration = model.tools.iter().find(|t| t.tool == id).ok_or_else(|| {
                format!("the machine model has no calibration of tool {id:?}: every tool on the turret is part of the check, so each needs its measured offset")
            })?;
            if calibration.length_register != *offset {
                return Err(format!(
                    "tool {id:?}: the machine model calibrates offset {}, and the job calls offset {offset}",
                    calibration.length_register
                ));
            }
            if bodies.iter().any(|b| b.id == id) {
                return Err(format!(
                    "{id:?} is both a tool of the job and a body of the machine model: the tool is checked by its own shape, so leave the body out"
                ));
            }
            let angle = match turret {
                None => 0.,
                Some(t) => *t.stations_rad.get(id).ok_or_else(|| {
                    format!("the turret has no station for tool {id:?}: give the angle it stands at with that tool at work")
                })?,
            };
            if !(angle.is_finite() && angle.abs() <= 1e6) {
                return Err(format!("the turret's angle for tool {id:?} must be finite"));
            }
            let shapes = if calibration.body_solids.is_empty() {
                match tool {
                    LatheTool::Turning {
                        tool,
                        controlled_point,
                    } => turning_shapes(tool, *controlled_point)?,
                    LatheTool::Live { tool, axis } => {
                        let stand = along(*axis);
                        assembly_shapes(tool, model.options.spatial_resolution_mm, &mut work)?
                            .iter()
                            .map(|s| {
                                s.transformed(|p| stand.point(p), |v| stand.direction(v))
                            })
                            .collect()
                    }
                }
            } else {
                calibration
                    .body_solids
                    .iter()
                    .map(|s| s.prepare(model.options.tolerance_mm, &mut work))
                    .collect::<Result<_, _>>()?
            };
            let station = Station {
                id: id.to_string(),
                gauge: gauge(calibration),
                error: gauge_error(calibration),
                angle,
            };
            let tip = rig.tip_zero(&Rigid::identity(), station.gauge);
            // From where it works back to the turret's own zero.
            let back = at_zero(rig, angle);
            let shapes: Vec<Shape> = shapes
                .iter()
                .map(|s| s.transformed(|p| back.point(add(tip, p)), |v| back.direction(v)))
                .collect();
            let carrier = rig.spindle();
            bodies.push(Placed {
                id: station.id.clone(),
                measures: measures(rig, &shapes, carrier),
                shapes,
                carrier,
                coefficients: model.coefficients(Mount::Head),
                workpiece: false,
                tip: false,
                enclosure_only: true,
            });
            stations.push(station);
        }
        Ok(Self {
            prepared,
            bodies,
            stations,
            turret: turret.is_some(),
            boxes: None,
        })
    }

    fn station(&self, tool: &str) -> Result<usize, String> {
        self.stations
            .iter()
            .position(|s| s.id == tool)
            .ok_or_else(|| format!("tool {tool:?} is not on the machine model's turret"))
    }
    /// Every joint with a tool's tip at a place of the lathe.
    fn joints(&self, k: usize, tip: Vec3, c: f64) -> Joints {
        let (rig, s) = (&self.prepared.rig, &self.stations[k]);
        Joints {
            linear_mm: sub(
                rig.place.point(tip),
                rig.tip_zero(&Rigid::identity(), s.gauge),
            ),
            rotary_rad: [c, s.angle],
        }
    }

    /// The linear axes, over the box from `lo` to `hi`, inside the travel the
    /// model declares, whatever the calibration is within its interval.
    fn travel(&self, k: usize, lo: Vec3, hi: Vec3) -> Result<(), String> {
        let m = &self.prepared.model;
        let work = size(&[m.work_error_min_mm, m.work_error_max_mm]);
        let error = self.stations[k].error;
        for (axis, name) in ["X", "Y", "Z"].into_iter().enumerate() {
            let a = &m.axes[axis];
            let inside = if a.drive == Drive::Fixed {
                [lo, hi]
                    .iter()
                    .all(|q| (q[axis] - a.min_mm).abs() <= m.options.tolerance_mm)
            } else {
                lo[axis] + error[0][axis] - work >= a.min_mm - STILL_MM
                    && hi[axis] + error[1][axis] + work <= a.max_mm + STILL_MM
            };
            if !inside {
                return Err(format!(
                    "machine axis {name} would run {:.3} to {:.3} with {:?}, outside the machine model's travel {} to {}",
                    lo[axis], hi[axis], self.stations[k].id, a.min_mm, a.max_mm
                ));
            }
        }
        Ok(())
    }

    /// One move with `tool` at work: every pair of bodies and the stock.
    /// `on_stock`: no kernel has shown the tool itself clear of the stock.
    /// `made` numbers the move; it only rises.
    #[allow(clippy::too_many_arguments)]
    pub fn check<C: CancelSignal>(
        &mut self,
        tool: &str,
        path: &LathePath<'_>,
        spindle: WorkSpindle,
        stock: LatheStock<'_>,
        on_stock: bool,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let k = self.station(tool)?;
        let [c0, c1] = match spindle {
            WorkSpindle::At(c) => c,
            WorkSpindle::Any => [0.; 2],
        };
        let angle = self.stations[k].angle;
        let rotary = [[c0, angle], [c1, angle]];
        let track = match path {
            LathePath::Line { ends, independent } => {
                let [from, to] = [
                    self.joints(k, ends[0], c0),
                    self.joints(k, ends[1], c1),
                ];
                let (p, q) = (from.linear_mm, to.linear_mm);
                self.travel(
                    k,
                    std::array::from_fn(|i| p[i].min(q[i])),
                    std::array::from_fn(|i| p[i].max(q[i])),
                )?;
                Track::joints(&from, &to, *independent)
            }
            LathePath::Curve(curve) => {
                let curve: &PreparedCurve = curve;
                let bounds = curve.bounds();
                let at = |p: Vec3| self.joints(k, p, c0).linear_mm;
                self.travel(k, at(bounds.min), at(bounds.max))?;
                // The lathe's coordinates only shift into the machine's.
                let shift = at([0.; 3]);
                let position =
                    move |s: f64| -> Result<Vec3, String> { Ok(add(curve.position(s)?, shift)) };
                Track::along(&rotary, Box::new(position), curve.length_mm() * 1.00000001)
            }
        };
        self.apart(
            Some(k),
            track,
            rotary,
            matches!(spindle, WorkSpindle::Any),
            stock,
            on_stock,
            made,
            cancel,
        )
    }

    /// The turret indexed from one tool to another where the machine stands,
    /// whichever way it turns, and the new tool's tip then brought to `tip`,
    /// from where its own offset has put it. `from`: the tool before it and
    /// its tip; none at the start, where the model says how the machine
    /// stands.
    #[allow(clippy::too_many_arguments)]
    pub fn change<C: CancelSignal>(
        &mut self,
        from: Option<(&str, Vec3)>,
        to: &str,
        tip: Vec3,
        c: Option<f64>,
        stock: LatheStock<'_>,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let k = self.station(to)?;
        let any = c.is_none();
        let c = c.unwrap_or(0.);
        let m = &self.prepared.model;
        let (independent, start) = (
            m.rapid_mode == RapidMode::AxisIndependent,
            m.initial_axes_mm,
        );
        let mut before = None;
        let stands = match (from, &m.initial_tool) {
            (Some((tool, at)), _) => {
                let j = self.station(tool)?;
                before = Some(j);
                self.joints(j, at, c).linear_mm
            }
            (None, Some(tool)) => {
                let j = self.station(tool)?;
                before = Some(j);
                let expected = self.joints(j, tip, c).linear_mm;
                if norm(sub(expected, start)) > m.options.tolerance_mm {
                    return Err(format!(
                        "the machine model starts at {start:?} with {tool:?}, whose tip is then not at the job's start position"
                    ));
                }
                start
            }
            (None, None) => start,
        };
        if self.turret && before != Some(k) {
            let here = Joints {
                linear_mm: stands,
                rotary_rad: [c, 0.],
            };
            let track = Track::joints(&here, &here, false).round(TURRET);
            self.apart(
                None,
                track,
                [[c, 0.], [c, TAU]],
                any,
                stock,
                true,
                made,
                cancel,
            )
            .map_err(|e| {
                format!("indexing the turret to {to:?} where it stands: {e}; declare a tool_change_position_mm farther from the work")
            })?;
        }
        let there = self.joints(k, tip, c);
        self.travel(k, there.linear_mm, there.linear_mm)?;
        let from = Joints {
            linear_mm: stands,
            ..there
        };
        let angle = self.stations[k].angle;
        self.apart(
            Some(k),
            Track::joints(&from, &there, independent),
            [[c, angle]; 2],
            any,
            stock,
            true,
            made,
            cancel,
        )
        .map_err(|e| {
            format!("bringing {to:?} to the tool change position after the index: {e}")
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn apart<C: CancelSignal>(
        &mut self,
        active: Option<usize>,
        mut track: Track<'_>,
        mut rotary: [[f64; 2]; 2],
        any: bool,
        stock: LatheStock<'_>,
        on_stock: bool,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let Self {
            prepared,
            bodies,
            stations,
            boxes,
            ..
        } = self;
        let (rig, m) = (&prepared.rig, &prepared.model);
        if any {
            track = track.spinning(rig);
            (rotary[0][0], rotary[1][0]) = (0., TAU);
        }
        // A gauge offset is measured in the lathe's directions, with its tool
        // at work.
        let measured = Rigid {
            shift: [0.; 3],
            ..at_zero(rig, rotary[0][TURRET])
        };
        let mut loose = Loose::new(
            rig,
            &measured,
            &rotary,
            [m.work_error_min_mm, m.work_error_max_mm],
            active.map_or([[0.; 3]; 2], |k| stations[k].error),
            [0.; 3],
            false,
            !track.certain(),
        );
        if any || active.is_none() {
            // The slides run nowhere while the spindle or the turret turns
            // by itself.
            loose.lag = 0.;
        }
        let query = Query {
            rig,
            track: &track,
            tolerance: m.options.tolerance_mm,
            resolution: m.options.spatial_resolution_mm,
        };
        let mut work = Budget {
            remaining: m.options.max_axis_tests,
            cancel,
        };
        let working = |b: &Placed| active.is_some_and(|k| stations[k].id == b.id);
        let role = |b: &Placed| Role {
            tip: working(b),
            ..Role::of(b)
        };
        // Another tool than the one the program positions is as far off as
        // its own calibration allows.
        let own = |b: &Placed| {
            stations
                .iter()
                .find(|s| s.id == b.id && !working(b))
                .map_or(0., |s| size(&s.error))
        };
        let wider = |e: [Vec3; 2], by: f64| [e[0].map(|v| v - by), e[1].map(|v| v + by)];
        let is_tool = |id: &str| stations.iter().any(|s| s.id == id);
        let refuse = |a: &str, b: &str, found: &Meeting| {
            let name = |id: &str| {
                if id == "@stock" {
                    "the part".to_string()
                } else if is_tool(id) {
                    format!("tool {id}")
                } else {
                    id.to_string()
                }
            };
            let beside = [a, b]
                .into_iter()
                .find(|id| is_tool(id) && active.is_none_or(|k| stations[k].id != **id));
            format!(
                "{} {} {} at {}{}",
                name(a),
                if found.overlap {
                    "would hit"
                } else {
                    "is not shown clear of"
                },
                name(b),
                place_of(rig, &found.joints),
                beside.map_or(String::new(), |id| format!(
                    ". Take {id} out of the turret for this job or put it on another station, or use a longer tool here"
                ))
            )
        };
        let (table, carried) = (rig.mount(Mount::Table), rig.mount(Mount::Workpiece));
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                // What stands on one carrier does not move against itself.
                if a.carrier == b.carrier || prepared.allows(&a.id, &b.id) {
                    continue;
                }
                let error = wider(loose.between(role(a), role(b)), own(a) + own(b));
                let target = Target::Body(b);
                if let Some(found) = query.meet(a, &target, error, f64::INFINITY, &mut work)? {
                    return Err(refuse(&a.id, &b.id, &found));
                }
            }
            if a.carrier == carried
                || prepared.allows(&a.id, "@stock")
                || working(a) && !on_stock
            {
                continue;
            }
            for renew in [false, true] {
                if renew && boxes.as_ref().is_some_and(|b| b.made == made) {
                    break;
                }
                if renew || boxes.is_none() {
                    *boxes = Some(Boxes::of(stock, made, cancel)?);
                }
                let Some(held) = boxes.as_ref() else { break };
                // A turned body looks the same however its spindle stands.
                let carrier = if held.turned { table } else { carried };
                if a.carrier == carrier {
                    break;
                }
                let target = Target::Stock {
                    tree: &held.tree,
                    place: rig.place,
                    carrier,
                };
                let part = Role {
                    slide: rig.slide(carrier),
                    workpiece: true,
                    tip: false,
                };
                let error = wider(loose.between(role(a), part), own(a));
                let Some(found) = query.meet(a, &target, error, f64::INFINITY, &mut work)? else {
                    break;
                };
                if renew || held.made == made {
                    return Err(refuse(&a.id, "@stock", &found));
                }
            }
        }
        Ok(())
    }
}
impl Boxes {
    fn of(stock: LatheStock<'_>, made: u64, cancel: &impl CancelSignal) -> Result<Self, String> {
        let (turned, tree) = match stock {
            LatheStock::Turned(s) => (true, StockTree::round(s, cancel)?),
            LatheStock::Milled(s) => (false, StockTree::dexel(s, cancel)?),
        };
        Ok(Self { made, turned, tree })
    }
}
/// What takes a body from its place with the turret at `angle` to its place
/// with the turret at zero.
fn at_zero(rig: &Rig, angle: f64) -> Rigid {
    rig.turned(rig.spindle(), &[0., angle]).inverse()
}
