//! Planar work wrapped onto a cylinder (#4; `docs/multi-axis.md` 7.1-7.4,
//! whose equation numbers are cited here).
//!
//! The work is drawn, and planned by the ordinary planners, in the unwrapped
//! plane: x along the rotary axis, y round it as arc length at the wrap
//! radius, z outward from the wrap radius. (x, y, z) is right-handed and seen
//! from outside, so what is drawn reads the same on the part and a cutter
//! climbs where it would climb on a flat.
//!
//! The cutter stands on centre: its axis is the radius it is over. What is
//! different from a flat is where it cuts:
//!
//! - **Round the cylinder it reaches further than its radius** (7.1). A plan
//!   that keeps the cutter's radius from a wall would cut into the wall by
//!   `r asin(R/r) - R`. The y axis is therefore planned shortened, so that
//!   the cutter's oval footprint lies inside the planner's disc (7.2): walls
//!   along and round the cylinder are exact, oblique ones keep at most
//!   `r (tan f - f)`, `cos f = sin t / t`, `t = asin(R/r)`, and nothing is
//!   gouged.
//! - **Its flank is parallel to its axis, not to the radius at the wall**
//!   (7.3). The outline is held at one radius and the wall departs from the
//!   radial plane by a stated amount at the other; or a last pass stands the
//!   cutter off centre, parallel to the wall's own radius ([`Walls`]).
//! - **A pointed cutter needs no shortening.** A cone of slope `T` (radius
//!   per height) that is `E` wide where it leaves the surface cuts a point
//!   there `v = r a` round only if
//!   `E >= r (sin a + T (1 - cos a))`, and for `a <= T` that is at least
//!   `r (sin a + a (1 - cos a)) >= r a`: inside the disc of `E`. (The same
//!   with a distance along the axis, both sides squared.) So wherever the
//!   cutter's half width round the part is at most `T` radians the plane is
//!   used as drawn, and an outline is never overcut.
//!
//! There is no seam: angles are not brought into one turn, so work may cross
//! any line along the part and go round it more than once.
use crate::{
    Point,
    adaptive::AdaptivePocketOperation,
    chamfer::ChamferOperation,
    contour::{Compensation, ContourOperation},
    dexel::DexelStock,
    limits::{Limits, LinkGuard},
    motion::{Coolant, Event, Motion, MoveKind, Vec3, WorkFrame},
    operation::OperationPlan,
    planar::{Boundary, Component, PlanarRegion},
    pocket::{Operation, PocketEntry, PocketOperation, ResidualStatus, Stroke},
    rotary::{
        Aside, NO_LIMITS, RadialStock, RotaryAxis, RoundAxis, Station, Writer, clears,
        start_events, starts_clear, stop_events,
    },
    stock::{CancelSignal, HeightBounds, Stock, StockSpec, SweepOptions},
    tool::{CutterShape, PreparedAssembly, PreparedCutter, ToolAssembly},
    trace::{TraceOperation, TracePath, TraceSegment},
    vcarve::VCarveOperation,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

mod centres;
mod envelope;
mod left;
mod radial;
mod target;
pub use left::WallStock;
pub use target::{target, target_after};

/// The work, in the unwrapped plane (z = 0 on the wrap radius).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[allow(clippy::large_enum_variant)]
pub enum WrapWork {
    Pocket(PocketOperation),
    AdaptivePocket(AdaptivePocketOperation),
    Contour(ContourOperation),
    Trace(TraceOperation),
    Chamfer(ChamferOperation),
    VCarve(VCarveOperation),
}

/// Where a parallel wall is where it was drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HeldAt {
    /// At the wrap radius. Below it the wall leans under the edge.
    Surface,
    /// At the work's floor. Above it material stands into the opening.
    Floor,
}
/// The walls the work leaves.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Walls {
    /// Parallel to the cutter that made them (on centre).
    Parallel {
        held_at: HeldAt,
        /// The most the wall may be off the radial plane through its edge.
        /// None: whatever (7.3) gives, which the report states.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tolerance_mm: Option<f64>,
    },
    /// Along radii: after the floor is cut on centre, one pass at full depth
    /// with the cutter off centre, parallel to the wall's radius at each
    /// place. `Pocket`, `AdaptivePocket` and `Contour`.
    Radial {
        /// The most the pass may be off the drawn wall where the wall turns
        /// as it goes (8.6).
        tolerance_mm: f64,
        /// How far from the wall the pass is entered and left.
        lead_mm: f64,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WrapOperation {
    /// The work's own identifier and tool.
    pub id: String,
    pub tool: String,
    pub work: Box<WrapWork>,
    pub axis: RotaryAxis,
    /// The radius at which the plane's y is arc length, and its z is zero.
    pub radius_mm: f64,
    /// The stock's greatest distance from the axis.
    pub stock_radius_mm: f64,
    /// Where the stock ends along the axis. None: the work meets no end.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_x_mm: Option<[f64; 2]>,
    pub walls: Walls,
    /// How far the path may be from the planned one: arcs are run as chords
    /// and moves round the part are written in pieces. Outlines are planned
    /// further off by as much, so none is overcut.
    pub tolerance_mm: f64,
    /// How far the machine's axis turns back (not above 0) and on from where
    /// the operation finds it, when it has an end (a job says it from its
    /// machine): the work is placed within, and leaves the axis where it was.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_room_rad: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<Limits>,
}
impl WrapOperation {
    pub fn work_offset(&self) -> u8 {
        self.work.common().work_offset
    }
    pub fn tool_number(&self) -> u32 {
        self.work.common().numbers[0]
    }
    pub fn length_register(&self) -> u32 {
        self.work.common().numbers[1]
    }
}

/// What every kind of work states.
struct Common<'a> {
    id: &'a str,
    tool: &'a str,
    clearance_z: f64,
    feed: f64,
    plunge: f64,
    rpm: f64,
    work_offset: u8,
    numbers: [u32; 2],
    coolant: Coolant,
}
macro_rules! common {
    ($p:expr) => {
        Common {
            id: &$p.id,
            tool: &$p.tool,
            clearance_z: $p.clearance_z_mm,
            feed: $p.feed_mm_min,
            plunge: $p.plunge_mm_min,
            rpm: $p.spindle_rpm,
            work_offset: $p.work_offset,
            numbers: [$p.tool_number, $p.length_register],
            coolant: $p.coolant,
        }
    };
}
impl WrapWork {
    fn common(&self) -> Common<'_> {
        match self {
            Self::Pocket(p) => common!(p),
            Self::AdaptivePocket(p) => common!(p.pocket),
            Self::Contour(p) => common!(p),
            Self::Trace(p) => common!(p),
            Self::Chamfer(p) => common!(p),
            Self::VCarve(p) => common!(p),
        }
    }
    /// The pocket of a planned work, to plan it from a higher top.
    fn pocket_of(op: &mut Operation) -> Option<&mut PocketOperation> {
        match op {
            Operation::Pocket(p) => Some(p),
            Operation::AdaptivePocket(p) => Some(&mut p.pocket),
            _ => None,
        }
    }
    fn pocket(&self) -> Option<&PocketOperation> {
        match self {
            Self::Pocket(p) => Some(p),
            Self::AdaptivePocket(p) => Some(&p.pocket),
            _ => None,
        }
    }
    /// The tip's lowest z, for work that states it.
    fn floor(&self) -> Option<f64> {
        match self {
            Self::Pocket(_) | Self::AdaptivePocket(_) => {
                self.pocket().map(|p| p.floor_z_mm + p.bottom_allowance_mm)
            }
            Self::Contour(p) => Some(p.floor_z_mm + p.bottom_allowance_mm),
            Self::Trace(p) => Some(p.depth_z_mm),
            Self::Chamfer(_) | Self::VCarve(_) => None,
        }
    }
    /// The most the work cuts down at once, for work that states it.
    fn stepdown(&self) -> Option<f64> {
        match self {
            Self::Contour(p) => Some(p.stepdown_mm),
            _ => self.pocket().map(|p| p.stepdown_mm),
        }
    }
    /// The z the tool comes down to at rapid.
    fn feed_z(&self) -> f64 {
        let (feed, retract, clearance) = match self {
            Self::Pocket(p) => return p.feed_z(),
            Self::AdaptivePocket(p) => return p.pocket.feed_z(),
            Self::Contour(p) => (p.feed_z_mm, p.retract_z_mm, p.clearance_z_mm),
            Self::Trace(p) => (p.feed_z_mm, p.retract_z_mm, p.clearance_z_mm),
            Self::Chamfer(p) => (p.feed_z_mm, p.retract_z_mm, p.clearance_z_mm),
            Self::VCarve(p) => (p.feed_z_mm, p.retract_z_mm, p.clearance_z_mm),
        };
        feed.or(retract).unwrap_or(clearance)
    }
    /// The z the work starts from; a contour starts from the stock's top.
    fn top(&self, stock: f64) -> f64 {
        match self {
            Self::Pocket(_) | Self::AdaptivePocket(_) => {
                self.pocket().map_or(stock, |p| p.top_z_mm)
            }
            Self::Contour(_) => stock,
            Self::Trace(p) => p.top_z_mm,
            Self::Chamfer(p) => p.top_z_mm,
            Self::VCarve(p) => p.top_z_mm,
        }
    }
    /// Whether the cutter's side makes the drawing: a trace on its paths'
    /// centre lines has no wall to hold.
    fn has_outline(&self) -> bool {
        !matches!(self, Self::Trace(p) if p.side_offset.is_none())
    }
    /// How far beyond its drawing the cutter's centre may go: its passes,
    /// leads and entries, with a cutter's width over.
    fn beyond(&self, diameter: f64) -> f64 {
        let arc = |a: &Option<crate::contour::ArcLead>| a.map_or(0., |a| 2. * a.radius_mm);
        let passes = |w: &Option<crate::contour::WallPasses>| {
            w.map_or(0., |w| f64::from(w.count) * w.stepover_mm)
        };
        2. * diameter
            + match self {
                Self::Pocket(_) | Self::AdaptivePocket(_) => 0.,
                Self::Contour(p) => {
                    p.lead_in_mm.max(p.lead_out_mm)
                        + arc(&p.lead_in_arc)
                        + arc(&p.lead_out_arc)
                        + passes(&p.wall_passes)
                        + p.radial_allowance_mm
                }
                Self::Trace(p) => p.side_offset.map_or(0., |s| s.radial_allowance_mm),
                Self::Chamfer(p) => {
                    p.lead_in_mm.max(p.lead_out_mm)
                        + arc(&p.lead_in_arc)
                        + arc(&p.lead_out_arc)
                        + p.width_mm
                }
                Self::VCarve(_) => 0.,
            }
    }
    /// The drawing's strokes.
    fn strokes(&self) -> Result<Vec<Stroke>, String> {
        let region = |r: &PlanarRegion| -> Vec<Stroke> {
            r.components
                .iter()
                .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
                .flat_map(Stroke::from_boundary)
                .collect()
        };
        Ok(match self {
            Self::Pocket(_) | Self::AdaptivePocket(_) => {
                self.pocket().map(|p| region(&p.region)).unwrap_or_default()
            }
            Self::Contour(p) => region(&p.region),
            Self::Chamfer(p) => region(&p.region),
            Self::VCarve(p) => region(&p.region),
            Self::Trace(p) => {
                let mut out = vec![];
                for path in &p.paths {
                    out.extend(crate::trace::strokes(path, 16. * p.tolerance_mm)?.0);
                }
                out
            }
        })
    }
    /// The same work with y shortened by `scale` (at most 1), arcs as chords
    /// within `chord` of them. `slack` is what else the path may be off by:
    /// both are added to what the planner keeps from the outline.
    fn scaled(&self, scale: f64, chord: f64, slack: f64) -> Result<Operation, String> {
        let shorten = |r: &PlanarRegion| -> PlanarRegion {
            let mut out = if scale == 1. {
                r.clone()
            } else {
                scaled_region(r, scale, chord)
            };
            out.boundary_error_mm += slack;
            out
        };
        let limits = |l: &Option<Limits>| -> Option<Limits> {
            l.as_ref().map(|l| Limits {
                contain: l.contain.as_ref().map(shorten),
                avoid: l
                    .avoid
                    .iter()
                    .map(|a| crate::limits::AvoidArea {
                        region: shorten(&a.region),
                        top_z_mm: a.top_z_mm,
                    })
                    .collect(),
            })
        };
        Ok(match self.clone() {
            Self::Pocket(mut p) => {
                p.region = shorten(&p.region);
                p.limits = limits(&p.limits);
                Operation::Pocket(p)
            }
            Self::AdaptivePocket(mut p) => {
                p.pocket.region = shorten(&p.pocket.region);
                p.pocket.limits = limits(&p.pocket.limits);
                Operation::AdaptivePocket(p)
            }
            Self::Contour(mut p) => {
                p.region = shorten(&p.region);
                p.protect = p.protect.as_ref().map(shorten);
                p.limits = limits(&p.limits);
                if let Some(at) = p.tabs.as_mut().and_then(|t| t.positions_mm.as_mut()) {
                    for q in at {
                        q[1] *= scale;
                    }
                }
                Operation::Contour(p)
            }
            Self::Trace(mut p) => {
                if scale != 1. {
                    let guard = 16. * p.tolerance_mm;
                    let paths = std::mem::take(&mut p.paths);
                    for path in paths {
                        let (strokes, _) = crate::trace::strokes(&path, guard)?;
                        p.paths.push(TracePath {
                            start_mm: [path.start_mm[0], path.start_mm[1] * scale],
                            segments: strokes
                                .iter()
                                .flat_map(|s| chords(s, chord))
                                .map(|q| TraceSegment::Line {
                                    end_mm: [q[0], q[1] * scale],
                                })
                                .collect(),
                        });
                    }
                }
                if let Some(side) = &mut p.side_offset {
                    side.radial_allowance_mm += slack + if scale == 1. { 0. } else { chord };
                }
                p.limits = limits(&p.limits);
                Operation::Trace(p)
            }
            Self::Chamfer(mut p) => {
                p.region = shorten(&p.region);
                p.limits = limits(&p.limits);
                Operation::Chamfer(p)
            }
            Self::VCarve(mut p) => {
                p.region = shorten(&p.region);
                p.limits = limits(&p.limits);
                Operation::VCarve(p)
            }
        })
    }
}
/// The points of a stroke after its start, close enough that the chords
/// between them are within `chord` of it.
fn chords(s: &Stroke, chord: f64) -> Vec<Point> {
    let Some((centre, sweep)) = s.arc else {
        return vec![s.b];
    };
    let r = metallic::hypot(s.a[0] - centre[0], s.a[1] - centre[1]);
    let half = metallic::acos((1. - chord / r).clamp(0., 1.));
    let count = (sweep.abs() / (2. * half)).ceil().max(1.) as usize;
    (1..=count)
        .map(|k| crate::profiles::stroke_point(s, k as f64 / count as f64))
        .collect()
}
fn scaled_region(r: &PlanarRegion, scale: f64, chord: f64) -> PlanarRegion {
    let mut arcs = false;
    let mut boundary = |b: &Boundary| Boundary {
        vertices: Stroke::from_boundary(b)
            .iter()
            .flat_map(|s| {
                arcs |= s.arc.is_some();
                chords(s, chord)
            })
            .map(|p| [p[0], p[1] * scale, 0.])
            .collect(),
    };
    let components = r
        .components
        .iter()
        .map(|c| Component {
            outer: boundary(&c.outer),
            holes: c.holes.iter().map(&mut boundary).collect(),
        })
        .collect();
    PlanarRegion {
        version: r.version,
        units: r.units.clone(),
        name: r.name.clone(),
        // What a chord is off by is drawn out with it.
        boundary_error_mm: r.boundary_error_mm + if arcs { chord * scale.max(1.) } else { 0. },
        components,
        source: r.source.clone(),
    }
}

/// (7.3): how far a wall parallel to a cutter of radius `radius` on centre is
/// off the radial plane through its edge at `held`, at another radius.
/// Positive: into the material.
pub fn wall_deviation(radius: f64, held: f64, at: f64) -> f64 {
    at * metallic::sin(metallic::asin(radius / at) - metallic::asin(radius / held))
}
/// How much less far round than its half width `width` at radius `r` a cone of
/// slope `slope` (radius per height) on centre there cuts: up to the angle
/// `a` with `width = r (sin a + slope (1 - cos a))`, so by `width - r a`.
pub fn cone_shortfall(width: f64, r: f64, slope: f64) -> f64 {
    let (mut low, mut high) = (0., width / r);
    for _ in 0..60 {
        let a = (low + high) / 2.;
        let (sin, cos) = metallic::sincos(a);
        if r * (sin + slope * (1. - cos)) < width {
            low = a;
        } else {
            high = a;
        }
    }
    width - r * low
}
/// (7.2): the radius the plane's y is planned at, so that a cutter of radius
/// `radius`, on centre at `r`, cuts nothing outside the planner's disc; and
/// the most it leaves on a wall that runs neither along the axis nor round.
pub fn planning_radius(radius: f64, r: f64) -> [f64; 2] {
    let t = metallic::asin(radius / r);
    let slant = metallic::acos((metallic::sin(t) / t).min(1.));
    [radius / t, r * (metallic::tan(slant) - slant)]
}

#[derive(Debug, Serialize)]
pub struct WrapReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub radius_mm: f64,
    /// The radius y is planned at (7.2): below the one it is held at where
    /// the cutter's footprint is an oval, the wrap radius where the drawing
    /// is used as it is.
    pub planning_radius_mm: f64,
    /// Where the outline is where it was drawn; none for paths run on their
    /// centre lines.
    pub held_radius_mm: Option<f64>,
    pub floor_radius_mm: Option<f64>,
    pub walls: &'static str,
    /// Parallel walls: how far they are off the radial plane through their
    /// edge at the other end of the wall (7.3), positive into the material.
    /// Radial walls: the most the pass is off the drawn wall, but for its
    /// corners.
    pub wall_deviation_mm: Option<f64>,
    /// The most material left on walls that run neither along the axis nor
    /// round it, beyond the work's own allowances. Under a pointed cutter,
    /// which is planned as drawn: beside all but the walls that run round the
    /// part, most beside those along the axis, at its full width.
    pub oblique_wall_stock_mm: f64,
    /// Radial walls, once they are cut: the most that stays in their inside
    /// corners, from the corner to the cutter (its own radius stays).
    pub wall_corner_stock_mm: Option<f64>,
    /// Radial walls, once they are cut: where the most stays on a wall between
    /// its corners, or where a curve drawn as lines bends, and how much. None:
    /// nowhere more than `wall_deviation_mm` and the path's error.
    pub wall_stock: Option<WallStock>,
    /// What whoever cuts it should know.
    pub diagnostics: Vec<String>,
    pub path_error_mm: f64,
    /// The least and greatest angle of the drawing (rad).
    pub turn_rad: [f64; 2],
    /// The stock was read from the run's solid stock, not taken as a full
    /// bar of the stated radius.
    pub stock_read: bool,
    /// Where the depths of a pocket start, when that is above its drawn top:
    /// the highest the run's stock may reach over it.
    pub work_top_mm: Option<f64>,
    /// How often a cut was broken off for an axis with an end to turn back.
    pub rewinds: usize,
    pub moves: usize,
    pub machining_scope: &'static str,
    /// The planar plan's own report, in the unwrapped plane with y at the
    /// planning radius.
    pub work: serde_json::Value,
}

/// A straight joint move to a place, not yet written.
type Step = (Station, MoveKind, Option<f64>);

struct Inner {
    plan: Box<OperationPlan>,
    stock: Stock,
    guard: Option<LinkGuard>,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    Start,
    Work,
    Walls,
    Home,
    Done,
}
pub struct WrapPlan {
    op: WrapOperation,
    /// The work as it is planned.
    flat: Operation,
    axis: RoundAxis,
    assembly: ToolAssembly,
    tool: PreparedAssembly,
    writer: Writer,
    initial: Vec3,
    /// The radius the planned y is arc length at.
    plane: f64,
    /// Chord error allowed the plan's arcs.
    chord: f64,
    /// The drawing's box in the planned plane.
    extent: [f64; 4],
    solid: Option<RadialStock>,
    inner: Option<Inner>,
    /// What the tool does from one time it is clear of the part to the next, to
    /// be cut on the turn of the axis that is nearest and has the room for it.
    gathered: Vec<Step>,
    stage: Stage,
    report: WrapReport,
}

impl Aside {
    fn of(op: &WrapOperation) -> Self {
        let common = op.work.common();
        Self {
            clear: op.radius_mm + common.clearance_z,
            near: op.radius_mm + op.work.feed_z(),
            feed: common.feed,
            plunge: common.plunge,
        }
    }
}
fn refuse<T>(id: &str, why: String) -> Result<T, String> {
    Err(format!("wrap {id}: {why}"))
}

impl WrapPlan {
    pub fn prepare(
        op: WrapOperation,
        assembly: &ToolAssembly,
        initial: Vec3,
        first_id: u64,
    ) -> Result<Self, String> {
        let tool = assembly.prepare()?;
        let cutter = tool.cutter();
        let id = op.id.clone();
        let common = op.work.common();
        let clear = op.radius_mm + common.clearance_z;
        let numbers = [
            op.radius_mm,
            op.stock_radius_mm,
            op.tolerance_mm,
            common.clearance_z,
        ];
        let checks = [
            (
                common.id == op.id && common.tool == op.tool && op.tool == assembly.id,
                "id and tool are the work's own, and the tool the assembly's".to_string(),
            ),
            (
                op.limits.as_ref().is_none_or(Limits::is_empty),
                format!(
                    "{NO_LIMITS}; limits drawn in the unwrapped plane belong to the work itself"
                ),
            ),
            (
                numbers.iter().all(|v| v.is_finite() && v.abs() <= 1e6),
                "all numeric parameters must be finite".into(),
            ),
            (
                op.radius_mm > 0.,
                format!("radius_mm {} must be positive", op.radius_mm),
            ),
            (
                op.stock_radius_mm > 0.,
                format!("stock_radius_mm {} must be positive", op.stock_radius_mm),
            ),
            (
                (1e-4..=0.1).contains(&op.tolerance_mm),
                format!(
                    "tolerance_mm {} must be within 0.0001..0.1",
                    op.tolerance_mm
                ),
            ),
            (
                clear > op.stock_radius_mm,
                format!(
                    "the work's clearance_z_mm {} is {clear} mm from the axis, not above stock_radius_mm {}: z is measured outward from the wrap radius {}",
                    common.clearance_z, op.stock_radius_mm, op.radius_mm
                ),
            ),
            (
                op.stock_x_mm
                    .is_none_or(|[a, b]| a.is_finite() && b.is_finite() && a < b),
                "stock_x_mm must be the stock's two ends along the axis, the lower first".into(),
            ),
        ];
        if let Some((_, why)) = checks.into_iter().find(|c| !c.0) {
            return refuse(&id, why);
        }
        if let WrapWork::Contour(p) = &*op.work
            && p.compensation != Compensation::Computer
        {
            // docs/multi-axis.md 10.5.
            return refuse(
                &id,
                "cutter compensation (G41/G42) offsets in a plane square to the tool, and here the tool turns; leave compensation at \"computer\"".into(),
            );
        }
        if let Some(floor) = op.work.floor()
            && op.radius_mm + floor <= 0.
        {
            return refuse(
                &id,
                format!(
                    "the work's floor z {floor} is at or beyond the rotary axis, {} mm below the wrap radius",
                    op.radius_mm
                ),
            );
        }
        if let Some(PocketEntry::StockEdge(_) | PocketEntry::StockEdgeOrHelix(_)) =
            op.work.pocket().and_then(|p| p.entry.as_ref())
            && op.stock_x_mm.is_none()
        {
            return refuse(
                &id,
                "an entry from the stock's edge needs stock_x_mm: round the axis the stock has no edge".into(),
            );
        }
        let (plane, slant, held) = Self::plane(&op, cutter)?;
        let slack = Self::share(&op);
        let extent = centres::extent(&op)?;
        let scale = plane / op.radius_mm;
        let flat = op.work.scaled(scale, slack, slack)?;
        let axis = op.axis.prepare().map_err(|e| format!("wrap {id}: {e}"))?;
        let writer = Writer::new(
            axis.clone(),
            &op.id,
            &op.tool,
            op.tolerance_mm / 4.,
            first_id,
            initial,
        )?
        .within(op.axis_room_rad)?;
        starts_clear(&id, &writer, clear)?;
        let floor_radius = op.work.floor().map(|z| op.radius_mm + z);
        let deviation = Self::check_walls(&op, cutter, held, floor_radius)?;
        let report = WrapReport {
            strategy: "wrap",
            geometric_residual_status: ResidualStatus::Pending,
            radius_mm: op.radius_mm,
            planning_radius_mm: plane,
            held_radius_mm: op.work.has_outline().then_some(held),
            floor_radius_mm: floor_radius,
            walls: match op.walls {
                Walls::Parallel { .. } => "parallel",
                Walls::Radial { .. } => "radial",
            },
            wall_deviation_mm: deviation,
            oblique_wall_stock_mm: slant,
            wall_corner_stock_mm: None,
            wall_stock: None,
            diagnostics: vec![],
            path_error_mm: op.tolerance_mm,
            turn_rad: [extent[1] / op.radius_mm, extent[3] / op.radius_mm],
            stock_read: false,
            work_top_mm: None,
            rewinds: 0,
            moves: 0,
            machining_scope: "the work as drawn in the unwrapped plane, cut by a cutter on centre; its walls stand as `walls` states",
            work: serde_json::Value::Null,
        };
        Ok(Self {
            flat,
            axis,
            assembly: assembly.clone(),
            tool,
            writer,
            initial,
            plane,
            chord: slack,
            extent: [extent[0], extent[1] * scale, extent[2], extent[3] * scale],
            solid: None,
            inner: None,
            gathered: vec![],
            stage: Stage::Start,
            report,
            op,
        })
    }
    /// The chord error of the drawing's arcs, and of the path's: a quarter of
    /// the tolerance each, less where the work keeps a budget of its own.
    fn share(op: &WrapOperation) -> f64 {
        let own = match &*op.work {
            WrapWork::Contour(p) => p.boundary_tolerance_mm / 64.,
            WrapWork::Chamfer(p) => p.boundary_tolerance_mm / 64.,
            _ => f64::INFINITY,
        };
        (op.tolerance_mm / 4.).min(own)
    }
    /// The radius y is planned at, what it may leave on oblique walls, and
    /// the radius the drawing is held at.
    fn plane(op: &WrapOperation, cutter: &PreparedCutter) -> Result<(f64, f64, f64), String> {
        let surface = op.radius_mm;
        if !op.work.has_outline() {
            return Ok((surface, 0., surface));
        }
        let radius = cutter.definition().diameter_mm / 2.;
        let floor = match op.walls {
            Walls::Parallel {
                held_at: HeldAt::Surface,
                ..
            } => false,
            Walls::Parallel { .. } | Walls::Radial { .. } => true,
        };
        let held = match (floor, op.work.floor()) {
            (false, _) => surface,
            (true, Some(z)) => surface + z,
            (true, None) => {
                return refuse(
                    &op.id,
                    "a chamfer and a V-carve are drawn on the surface: hold them there (parallel walls held at the surface)".into(),
                );
            }
        };
        if let CutterShape::Chamfer {
            included_angle_rad, ..
        } = cutter.definition().shape
            && metallic::asin((radius / held).min(1.)) <= metallic::tan(included_angle_rad / 2.)
        {
            let slope = metallic::tan(included_angle_rad / 2.);
            return Ok((surface, cone_shortfall(radius, held, slope), held));
        }
        if radius >= held {
            return refuse(
                &op.id,
                format!(
                    "the cutter's radius {radius} mm is not below the radius the outline is held at, {held} mm: on centre it is wider than the part there and no wall of its is where it was drawn; use a smaller cutter, or hold the outline further out"
                ),
            );
        }
        // y of the drawing is arc length at the wrap radius, so an angle is
        // y / radius_mm whatever radius the outline is held at.
        let [plane, slant] = planning_radius(radius, held);
        Ok((plane, slant, held))
    }
    /// What the walls are off the radial plane by, refused where the stated
    /// tolerance is less.
    fn check_walls(
        op: &WrapOperation,
        cutter: &PreparedCutter,
        held: f64,
        floor: Option<f64>,
    ) -> Result<Option<f64>, String> {
        let radius = cutter.definition().diameter_mm / 2.;
        match op.walls {
            Walls::Parallel {
                held_at,
                tolerance_mm,
            } => {
                let (Some(floor), true) = (
                    floor,
                    op.work.has_outline() && matches!(cutter.definition().shape, CutterShape::Flat),
                ) else {
                    return Ok(None);
                };
                let other = match held_at {
                    // The flank starts at the flat end's rim, which is no
                    // nearer the axis than the cutter's radius.
                    HeldAt::Surface if floor > radius => floor,
                    HeldAt::Surface => metallic::hypot(floor, radius),
                    HeldAt::Floor => op.radius_mm + op.work.top(op.stock_radius_mm - op.radius_mm),
                };
                let off = wall_deviation(radius, held, other);
                if let Some(most) = tolerance_mm
                    && off.abs() > most
                {
                    return refuse(
                        &op.id,
                        format!(
                            "a cutter on centre leaves walls parallel to itself: held at radius {held:.4} mm they are {:.4} mm {} the radial plane at radius {other:.4} mm, above the {most} mm allowed; use a smaller cutter, or walls=\"radial\" to finish them with the cutter off centre",
                            off.abs(),
                            if off > 0. {
                                "into the material beyond"
                            } else {
                                "short of"
                            }
                        ),
                    );
                }
                Ok(Some(off))
            }
            Walls::Radial { .. } => radial::deviation(op, cutter).map(Some),
        }
    }
    pub fn report(&self) -> &WrapReport {
        &self.report
    }
    pub fn progress(&self) -> Option<crate::progress::Planned> {
        self.inner.as_ref().and_then(|i| i.plan.progress())
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        let c = self.op.work.common();
        start_events(
            c.tool,
            c.numbers,
            c.work_offset,
            self.initial,
            c.rpm,
            c.coolant,
        )
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        stop_events()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("wrap report cancelled".into());
        }
        if self.stage != Stage::Done {
            return Err("drain committed wrapped motions first".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Unknown;
        Ok(())
    }
    pub(crate) fn about(&self) -> (&RoundAxis, f64) {
        self.writer.about()
    }
    /// The run made two moves of the retract handed out last.
    pub(crate) fn retract_split(&mut self) -> Result<(), String> {
        self.report.moves += 1;
        self.writer.split()
    }
    /// Plan against the run's solid stock, not a full bar.
    pub(crate) fn read_solid(
        &mut self,
        stock: &DexelStock,
        frame: &WorkFrame,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.stage != Stage::Start {
            return refuse(
                &self.op.id,
                "the stock is read before the first move".into(),
            );
        }
        let read = RadialStock::read(stock, &self.axis.placed(frame), cancel)?;
        let clear = self.op.radius_mm + self.op.work.common().clearance_z;
        clears(&self.op.id, clear, read.highest(), "the stock")?;
        // A cell's corner may stand out of the material by its diagonal.
        let stated = self.op.stock_radius_mm + 3f64.sqrt() * stock.spec().cell_size_mm;
        let reach = self.op.work.beyond(self.assembly.cutter.diameter_mm);
        let e = self.extent;
        let highest = read.highest_within(
            [e[0] - reach, e[2] + reach],
            [(e[1] - reach) / self.plane, (e[3] + reach) / self.plane],
        );
        if highest > stated {
            return refuse(
                &self.op.id,
                format!(
                    "the stock reaches {highest:.4} mm from the rotary axis at the work, beyond stock_radius_mm {}; state the stock's greatest distance from the axis",
                    self.op.stock_radius_mm
                ),
            );
        }
        self.solid = Some(read);
        self.report.stock_read = true;
        Ok(())
    }
    fn station(&self, p: Vec3) -> Station {
        Station::on_centre(p[0], p[1] / self.plane, self.op.radius_mm + p[2])
    }
    /// The stock unrolled into the planned plane, the first moves, and the
    /// planar plan against that stock.
    fn begin(&mut self, cell: f64, cancel: &impl CancelSignal) -> Result<(), String> {
        let beyond = self.op.work.beyond(self.assembly.cutter.diameter_mm);
        let e = self.extent;
        let mut min = [e[0] - beyond, e[1] - beyond, -self.op.radius_mm];
        let mut max = [
            e[2] + beyond,
            e[3] + beyond,
            self.op.stock_radius_mm - self.op.radius_mm,
        ];
        if let Some([a, b]) = self.op.stock_x_mm {
            min[0] = min[0].max(a);
            max[0] = max[0].min(b);
            if min[0] >= max[0] {
                return refuse(
                    &self.op.id,
                    format!(
                        "the work lies off the stock: x {} to {} against the stock's {a} to {b}",
                        e[0], e[2]
                    ),
                );
            }
        }
        // The plan's stock ends where the run's own does over this work, not
        // where the bar is widest somewhere else: a groove on a turned
        // diameter is as deep as it is drawn, however wide the bar was. It
        // holds the drawing's own top all the same. Work whose stock is all
        // gone keeps the stated radius.
        if let Some(solid) = &self.solid {
            let highest = solid
                .highest_within([min[0], max[0]], [min[1] / self.plane, max[1] / self.plane])
                - self.op.radius_mm;
            if highest > self.op.work.floor().unwrap_or(min[2]) {
                max[2] = max[2].min(highest.max(self.op.work.top(highest)));
            }
        }
        // As fine as the run's own stock, up to four million cells.
        let area = (max[0] - min[0]) * (max[1] - min[1]);
        let cell = cell.max((area / 4e6).sqrt());
        let cells = |k: usize| ((max[k] - min[k]) / cell).ceil().max(1.) as usize + 1;
        let spec = StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: min,
            max_mm: max,
            cell_size_mm: cell,
            max_cells: cells(0) * cells(1),
        };
        let mut stock = Stock::new(spec.clone())?;
        let mut flat = self.flat.clone();
        if let Some(solid) = &self.solid {
            let ([nx, ny], [dx, dy]) = (stock.dimensions(), stock.cell_widths_mm());
            let mut bounds = Vec::with_capacity(nx * ny);
            for j in 0..ny {
                let y = min[1] + j as f64 * dy;
                for i in 0..nx {
                    let x = min[0] + i as f64 * dx;
                    let top =
                        solid.highest_within([x, x + dx], [y / self.plane, (y + dy) / self.plane]);
                    bounds.push(HeightBounds {
                        lower_mm: min[2],
                        upper_mm: (top - self.op.radius_mm).clamp(min[2], max[2]),
                    });
                }
            }
            stock = Stock::from_initial_cells(spec, bounds)?;
            // The stock is known to its cells, and the face of a bar that is
            // not round, or a cell's corner, stands above the wrap radius.
            // The depths start from there: the first is no deeper than a
            // stepdown wherever material may be.
            if let Some(pocket) = WrapWork::pocket_of(&mut flat) {
                let top = stock.highest_within_box([e[0], e[1]], [e[2], e[3]], 0., cancel)?;
                if top > pocket.top_z_mm {
                    pocket.top_z_mm = top;
                    self.report.work_top_mm = Some(top);
                }
            }
        }
        // Onto the centre at the tool's height, then to the turn of the angle
        // nearest the middle of the work, or the nearest one an axis with an end
        // has the room to work from.
        self.writer.rapid(Station {
            side: 0.,
            ..self.writer.at
        })?;
        // A contour, a trace and a chamfer come down to the clearance before
        // they travel. From where the machine starts, or changes the tool, that
        // is beside the part, and the way along the axis at that height leads
        // past the platter or the chuck that holds it, which reach farther out
        // than the work: along at the tool's own height first.
        let clear = self.op.radius_mm + self.op.work.common().clearance_z;
        if matches!(
            &*self.op.work,
            WrapWork::Contour(_) | WrapWork::Trace(_) | WrapWork::Chamfer(_)
        ) && self.writer.at.r > clear
        {
            self.writer.rapid(Station {
                x: self.writer.at.x.clamp(e[0], e[2]),
                ..self.writer.at
            })?;
        }
        let turns = if self.op.axis_room_rad.is_some() {
            let round = |out: f64| [(e[1] - out) / self.plane, (e[3] + out) / self.plane];
            // A pocket's cutter stays its radius inside the walls it holds
            // parallel; radial ones are finished with its axis on the drawing.
            let inside = match (&*self.op.work, self.op.walls) {
                (WrapWork::Pocket(_) | WrapWork::AdaptivePocket(_), Walls::Parallel { .. }) => {
                    -(self.assembly.cutter.diameter_mm / 2.).min((e[3] - e[1]) / 2.)
                }
                _ => 0.,
            };
            let less = [round(0.), round(inside)];
            -self.writer.placed(round(beyond), &less) / TAU
        } else {
            let middle = (e[1] + e[3]) / 2. / self.plane;
            (middle - self.writer.at.turn) / TAU
        };
        self.writer.renumber(turns.round());
        let at = self.writer.at;
        let start = [at.x, at.turn * self.plane, at.r - self.op.radius_mm];
        let mut plan = Box::new(OperationPlan::prepare_with_stock(
            flat,
            &self.assembly,
            &stock,
            start,
            1,
            cancel,
        )?);
        if !plan.take_events().is_empty() {
            return refuse(
                &self.op.id,
                "the work has controller events of its own, which a wrapped plan cannot place"
                    .into(),
            );
        }
        self.report.work = serde_json::to_value(plan.report()).map_err(|e| e.to_string())?;
        self.inner = Some(Inner {
            plan,
            stock,
            guard: LinkGuard::new(self.flat.limits(), &self.assembly, self.chord.min(0.01))?,
        });
        Ok(())
    }
    /// The next move of the planar plan, committed to the unrolled stock and
    /// written round the axis. False when there is none left.
    fn work(&mut self, cancel: &impl CancelSignal) -> Result<bool, String> {
        let inner = self
            .inner
            .as_mut()
            .ok_or("the wrapped work is not planned")?;
        let Some(m) = inner.plan.next_motion_with_stock(&inner.stock, cancel)? else {
            inner.plan.finish_report(cancel)?;
            self.report.work =
                serde_json::to_value(inner.plan.report()).map_err(|e| e.to_string())?;
            self.cut_gathered()?;
            return Ok(false);
        };
        if let Some(guard) = &inner.guard {
            guard.check(&m)?;
        }
        let options = SweepOptions {
            max_cell_visits: 1_000_000_000,
            ..Default::default()
        };
        let delta = inner
            .stock
            .preview_sweep(&self.tool, &m, 1., options, cancel)?;
        inner.stock.apply_delta(&delta)?;
        if !inner.plan.take_events().is_empty() {
            return refuse(
                &self.op.id,
                "the work has controller events of its own, which a wrapped plan cannot place"
                    .into(),
            );
        }
        let spec = inner.stock.spec();
        let (top, round) = (spec.max_mm[2], [spec.min_mm[1], spec.max_mm[1]]);
        self.write(&m, top, round)?;
        Ok(true)
    }
    fn write(&mut self, m: &Motion, top: f64, round: [f64; 2]) -> Result<(), String> {
        let (start, end) = (m.curve.start(), m.curve.end());
        let straight = start[0] == end[0] && start[1] == end[1];
        let common = self.op.work.common();
        let (cut, plunge) = (common.feed, common.plunge);
        let low = start[2].min(end[2]) < top;
        let (kind, feed) = match m.kind {
            // Flat ends leave the floor in facets of the level's radius, and
            // the unrolled stock knows them as level: what the plan runs
            // through the work's own cuts at rapid, or as proven air, is fed.
            // Straight out along the tool is the tool's own column.
            MoveKind::Rapid if low && !(straight && end[2] > start[2]) => {
                if straight {
                    (MoveKind::Plunge, Some(plunge))
                } else {
                    (MoveKind::Link, Some(cut))
                }
            }
            MoveKind::Air => (MoveKind::Link, m.feed_mm_min),
            kind => (kind, m.feed_mm_min),
        };
        // From above the work (where a tool change left the tool, say) it is a
        // rapid as far as a rapid comes down over the stock, and only the rest
        // is fed.
        let near = self.op.work.feed_z().max(top);
        if m.kind == MoveKind::Rapid && kind == MoveKind::Plunge && start[2] > near {
            let place = self.station([start[0], start[1], near]);
            self.gathered.push((place, MoveKind::Rapid, None));
        }
        let curve = m.curve.prepare(self.op.tolerance_mm.min(0.1))?;
        let reach = self.assembly.cutter.diameter_mm / 2.;
        let bounds = curve.bounds();
        if low && (bounds.min[1] - reach < round[0] || bounds.max[1] + reach > round[1]) {
            // Beyond it the plan would take for air what is the bar's other
            // side.
            return refuse(
                &self.op.id,
                format!(
                    "a move of the work at y {:.4} to {:.4} leaves the unrolled stock; shorten its leads",
                    bounds.min[1] * self.op.radius_mm / self.plane,
                    bounds.max[1] * self.op.radius_mm / self.plane
                ),
            );
        }
        let count = (curve.chord_error(1.) / self.chord).sqrt().ceil().max(1.) as usize;
        for k in 1..=count {
            let place = self.station(curve.position(k as f64 / count as f64)?);
            self.gathered.push((place, kind, feed));
        }
        // Up at the clearance after a cut: what comes next may be cut on
        // another turn of the axis.
        let clear = self.op.radius_mm + common.clearance_z - 1e-9;
        let up = |step: &Step| step.0.r >= clear;
        if self.gathered.last().is_some_and(up) && !self.gathered.iter().all(up) {
            self.cut_gathered()?;
        }
        Ok(())
    }
    /// Writes what was gathered, on the nearest turn of the axis that has the room
    /// for it, or broken where the axis runs out.
    fn cut_gathered(&mut self) -> Result<(), String> {
        let steps = std::mem::take(&mut self.gathered);
        let aside = Aside::of(&self.op);
        let mut low = steps.iter().filter(|s| s.0.r < aside.clear - 1e-9);
        if let Some((first, ..)) = low.next() {
            let work = low.fold([first.turn; 2], |[a, b], s| {
                [a.min(s.0.turn), b.max(s.0.turn)]
            });
            let begins = first.turn;
            self.writer.settle(work, begins);
            let mut down = false;
            for (mut place, kind, feed) in steps {
                if !down && place.r < aside.clear - 1e-9 {
                    // Clear of the part to the turn it begins on, whatever way
                    // the plan came to this place, and only then down.
                    down = true;
                    if self.writer.at.r < aside.clear {
                        self.writer.radial(aside.clear, MoveKind::Rapid, None)?;
                    }
                    self.writer.rapid(Station {
                        turn: begins,
                        ..self.writer.at
                    })?;
                } else if !down && place.turn != begins {
                    // On the way there the axis turns nowhere else first.
                    place.turn = self.writer.at.turn;
                }
                self.writer
                    .go_on(place, kind, feed, work, &aside, |here| *here)?;
            }
        } else {
            for (place, kind, feed) in steps {
                self.writer.go(place, kind, feed)?;
            }
        }
        self.report.rewinds = self.writer.rewinds;
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        view: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        loop {
            if cancel.is_cancelled() {
                return Err("wrapped planning cancelled".into());
            }
            if let Some(m) = self.writer.next() {
                self.report.moves += 1;
                return Ok(Some(m));
            }
            let clear = self.op.radius_mm + self.op.work.common().clearance_z;
            self.stage = match self.stage {
                Stage::Start => {
                    self.begin(view.spec().cell_size_mm, cancel)?;
                    Stage::Work
                }
                Stage::Work => {
                    if self.work(cancel)? {
                        Stage::Work
                    } else if matches!(self.op.walls, Walls::Radial { .. }) {
                        Stage::Walls
                    } else {
                        Stage::Home
                    }
                }
                Stage::Walls => {
                    let left = radial::cut(
                        &self.op,
                        self.tool.cutter(),
                        &mut self.writer,
                        clear,
                        cancel,
                    )?;
                    self.report.rewinds = self.writer.rewinds;
                    self.report.wall_corner_stock_mm = Some(left.corners);
                    // Round an inside arc the cutter is held off by the walls
                    // on either side, which are along other radii than it is.
                    let off = &mut self.report.wall_deviation_mm;
                    *off = off.map(|off| off.max(left.arcs));
                    // Up to what the walls may be off by it is told, and no
                    // reason to warn.
                    let allowed = match self.op.walls {
                        Walls::Radial { tolerance_mm, .. } => tolerance_mm,
                        _ => 0.,
                    };
                    if let Some(s) = left.wall.filter(|s| s.stock_mm > allowed) {
                        self.report.diagnostics.push(format!(
                            "a wall keeps up to {:.4} mm of material near x {:.4}, {:.3}° round, {:.4} mm from the rotary axis: beside the walls next to it the cutter is too wide to come to it there. Finish it with a smaller cutter, or leave the stock where it does no harm",
                            s.stock_mm,
                            s.x_mm,
                            s.turn_rad.to_degrees(),
                            s.radius_mm
                        ));
                    }
                    self.report.wall_stock = left.wall;
                    Stage::Home
                }
                Stage::Home => {
                    self.writer.home(clear)?;
                    Stage::Done
                }
                Stage::Done => return Ok(None),
            };
        }
    }
}
