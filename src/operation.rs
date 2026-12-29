//! Shared dispatch for native operations; motion/stock streaming stays common.
use crate::{
    chamfer::{ChamferPlan, ChamferReport},
    contour::{ContourPlan, ContourReport},
    deburr::{DeburrPlan, DeburrReport},
    facing::{FacingPlan, FacingReport},
    finishing::{ParallelPlan, ParallelReport},
    flat::{FlatPlan, FlatReport},
    holes::{
        BorePlan, BoreReport, DrillingPlan, DrillingReport, ReamingPlan, ReamingReport,
        TappingPlan, TappingReport, ThreadMillPlan, ThreadMillReport,
    },
    motion::{Event, Motion, Vec3},
    pocket::{Operation, PocketPlan, PocketReport},
    roughing::{RoughingPlan, RoughingReport},
    slot::{SlotPlan, SlotReport},
    stock::{CancelSignal, Signal, Stock, StockSpec},
    tool::ToolAssembly,
    trace::{TracePlan, TraceReport},
    undercut::{UndercutPlan, UndercutReport},
    waterline::{WaterlinePlan, WaterlineReport},
};
use serde::Serialize;

#[derive(Serialize)]
#[serde(untagged)]
pub enum OperationReport<'a> {
    Roughing(&'a RoughingReport),
    AdaptiveFront(&'a crate::pocket_front::PocketFrontReport),
    Pocket(&'a PocketReport),
    Slot(&'a SlotReport),
    Facing(&'a FacingReport),
    Contour(&'a ContourReport),
    Drilling(&'a DrillingReport),
    Bore(&'a BoreReport),
    Chamfer(&'a ChamferReport),
    Deburr(&'a DeburrReport),
    Parallel(&'a ParallelReport),
    Waterline(&'a WaterlineReport),
    Trace(&'a TraceReport),
    Undercut(&'a UndercutReport),
    Multiaxis(&'a crate::multiaxis::finish::MultiaxisReport),
    ThreadMill(&'a ThreadMillReport),
    Tapping(&'a TappingReport),
    Reaming(&'a ReamingReport),
    Flat(&'a FlatReport),
    VCarve(&'a crate::vcarve::VCarveReport),
    ThermalCut(&'a crate::thermal::ThermalCutReport),
    ThermalMark(&'a crate::thermal_mark::ThermalMarkReport),
    BevelCut(&'a crate::thermal::bevel::BevelCutReport),
    Probe(&'a crate::probe::ProbeReport),
    SuppliedToolpath(&'a crate::supplied::SuppliedToolpathReport),
    Swarf(&'a crate::multiaxis::swarf::SwarfReport),
    Wrap(&'a crate::wrap::WrapReport),
    RotaryRough(&'a crate::rotary::RotaryRoughReport),
    RotaryFinish(&'a crate::rotary::RotaryFinishReport),
}
pub enum OperationPlan {
    Roughing(Box<RoughingPlan>),
    /// An adaptive pocket cleared by the engagement front (#190).
    AdaptiveFront(Box<crate::pocket_front::PocketFrontPlan>),
    Pocket(Box<PocketPlan>),
    Slot(Box<SlotPlan>),
    Facing(Box<FacingPlan>),
    Contour(Box<ContourPlan>),
    Drilling(Box<DrillingPlan>),
    Bore(Box<BorePlan>),
    Chamfer(Box<ChamferPlan>),
    Deburr(Box<DeburrPlan>),
    Parallel(Box<ParallelPlan>),
    Waterline(Box<WaterlinePlan>),
    Trace(Box<TracePlan>),
    Undercut(Box<UndercutPlan>),
    /// Finishing and contouring with the tool's axis turning (#6).
    Multiaxis(Box<crate::multiaxis::finish::MultiaxisPlan>),
    ThreadMill(Box<ThreadMillPlan>),
    Tapping(Box<TappingPlan>),
    Reaming(Box<ReamingPlan>),
    Flat(Box<FlatPlan>),
    VCarve(Box<crate::vcarve::VCarvePlan>),
    ThermalCut(Box<crate::thermal::ThermalCutPlan>),
    ThermalMark(Box<crate::thermal_mark::ThermalMarkPlan>),
    BevelCut(Box<crate::thermal::bevel::BevelCutPlan>),
    Probe(Box<crate::probe::ProbePlan>),
    /// The caller's own moves, run unchanged (#157).
    SuppliedToolpath(Box<crate::supplied::SuppliedToolpathPlan>),
    Swarf(Box<crate::multiaxis::swarf::SwarfPlan>),
    /// Work round a rotary axis (#4).
    Wrap(Box<crate::wrap::WrapPlan>),
    RotaryRough(Box<crate::rotary::RotaryRoughPlan>),
    RotaryFinish(Box<crate::rotary::RotaryFinishPlan>),
}
/// Holes take no part of their footprint into an avoid area or out of the
/// containment: such a hole is refused, never skipped.
fn hole_limits(op: Operation, tool: &ToolAssembly) -> Result<Operation, String> {
    use crate::limits::check_holes;
    let r = tool.cutter.diameter_mm / 2.;
    Ok(match op {
        Operation::Drilling(mut p) => {
            check_holes(
                p.limits.take(),
                &p.centers_mm,
                r,
                p.depth_z_mm,
                p.tolerance_mm,
                "drilling",
            )?;
            Operation::Drilling(p)
        }
        Operation::Bore(mut p) => {
            let radius = p.diameter_mm / 2.;
            check_holes(
                p.limits.take(),
                &p.centers_mm,
                radius,
                p.floor_z_mm,
                p.tolerance_mm,
                "bore",
            )?;
            Operation::Bore(p)
        }
        Operation::Reaming(mut p) => {
            check_holes(
                p.limits.take(),
                &p.centers_mm,
                r,
                p.depth_z_mm,
                p.tolerance_mm,
                "reaming",
            )?;
            Operation::Reaming(p)
        }
        Operation::Tapping(mut p) => {
            check_holes(
                p.limits.take(),
                &p.centers_mm,
                r,
                p.depth_z_mm,
                p.tolerance_mm,
                "tapping",
            )?;
            Operation::Tapping(p)
        }
        Operation::ThreadMill(mut p) => {
            let radius = p.diameter_mm / 2. + if p.internal { 0. } else { 2. * r };
            check_holes(
                p.limits.take(),
                &p.centers_mm,
                radius,
                p.bottom_z_mm,
                p.tolerance_mm,
                "thread milling",
            )?;
            Operation::ThreadMill(p)
        }
        Operation::TrochoidalSlot(mut p) => {
            // The whole slot (its width around the centerline) at full depth.
            if let Some(limits) = p.limits.take().filter(|l| !l.is_empty()) {
                let prepared =
                    crate::limits::PreparedLimits::new(&limits, p.width_mm / 2., p.tolerance_mm)?;
                for curve in crate::slot::centerline_curves(&p, p.floor_z_mm)? {
                    if !prepared.allows_curve(&curve, true)? {
                        return Err(format!(
                            "slot {}: the slot reaches into an avoid area or out of the containment",
                            p.id
                        ));
                    }
                }
            }
            Operation::TrochoidalSlot(p)
        }
        other => other,
    })
}
/// A refusal of the operation `id`, naming it (#480): a run of several
/// operations stops at one of them, and a refusal of its own values
/// ("invalid pocket parameters: ...") does not say which. One that already
/// names it ("operation {id} ...", "slot {id}: ...") is kept as it is.
fn named_refusal(id: &str, refusal: String) -> String {
    let word = |c: char| c.is_alphanumeric() || c == '_';
    let names = refusal.match_indices(id).any(|(at, _)| {
        let before = &refusal[..at];
        let after = &refusal[at + id.len()..];
        let starts = !before.chars().next_back().is_some_and(word);
        let ends = !after.chars().next().is_some_and(word);
        starts && ends && (after.starts_with(':') || before.ends_with("operation "))
    });
    if names {
        refusal
    } else {
        format!("operation {id}: {refusal}")
    }
}
/// A probe never cuts: only probing operations use it.
fn probe_only_probes(op: &Operation, tool: &ToolAssembly) -> Result<(), String> {
    if tool.cutter.shape.indexable().is_some()
        && !matches!(
            op,
            Operation::Facing(_)
                | Operation::Pocket(_)
                | Operation::Roughing(_)
                | Operation::Contour(_)
                | Operation::SuppliedToolpath(_)
        )
    {
        return Err(format!(
            "operation {}: indexable milling supports Facing, Pocket, raster/offset Roughing, exterior-entry Contour and checked supplied toolpaths; this strategy does not support the insert profile",
            op.id()
        ));
    }
    if matches!(tool.cutter.shape, crate::tool::CutterShape::Probe)
        && !matches!(op, Operation::Probe(_))
    {
        return Err(format!(
            "operation {}: tool {} is a probe, which never cuts; only probing operations use it",
            op.id(),
            tool.id
        ));
    }
    Ok(())
}
impl OperationPlan {
    pub fn prepare_with_stock(
        op: Operation,
        tool: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let cancel = &Signal(cancel);
        let op = hole_limits(op, tool)?;
        probe_only_probes(&op, tool)?;
        match op {
            Operation::Parallel(p) => Ok(Self::Parallel(Box::new(
                ParallelPlan::prepare_with_stock(p, tool, stock, initial, first_id, cancel)?,
            ))),
            Operation::Waterline(p) => Ok(Self::Waterline(Box::new(
                WaterlinePlan::prepare_with_stock(p, tool, stock, initial, first_id, cancel)?,
            ))),
            Operation::Pocket(p) => {
                let plan =
                    PocketPlan::prepare_with_stock(p, tool, stock, initial, first_id, cancel)?;
                plan.refuse_no_cutter_position()?;
                Ok(Self::Pocket(Box::new(plan)))
            }
            Operation::TrochoidalSlot(p) => Ok(Self::Slot(Box::new(SlotPlan::prepare_with_stock(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::AdaptivePocket(p) => Ok(Self::AdaptiveFront(Box::new(
                crate::pocket_front::PocketFrontPlan::prepare_with_stock(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::Roughing(p) => Ok(Self::Roughing(Box::new(
                RoughingPlan::prepare_with_stock(p, tool, stock, initial, first_id, cancel)?,
            ))),
            Operation::Tapping(p) => Ok(Self::Tapping(Box::new(TappingPlan::prepare_with_stock(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            // A mark is planned against the stock: its parts must not be cut yet.
            Operation::ThermalMark(p) => Ok(Self::ThermalMark(Box::new(
                crate::thermal_mark::ThermalMarkPlan::prepare_with_stock(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            // An R plane over lower, cleared floors is proven on the stock
            // (#496); the hole limits are checked first, as in `prepare`.
            Operation::Drilling(p) => Ok(Self::Drilling(Box::new(
                DrillingPlan::prepare_with_stock(p, tool, stock, initial, first_id, cancel)?,
            ))),
            // A chamfer on a lower, cleared floor is held to the stock its
            // shank meets, move by move (#496).
            Operation::Chamfer(p) => Ok(Self::Chamfer(Box::new(ChamferPlan::prepare_with_stock(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            // Deeper than the flutes, a contour reads how high the material it
            // keeps stands from the stock (#727).
            Operation::Contour(p) => Ok(Self::Contour(Box::new(ContourPlan::prepare_with_stock(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            // Rest finishing reads the stock left by the operations before.
            Operation::MultiaxisFinish(p) => Ok(Self::Multiaxis(Box::new(
                crate::multiaxis::finish::MultiaxisPlan::prepare_with_stock(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::MultiaxisContour(p) => Ok(Self::Multiaxis(Box::new(p.plan(
                tool,
                stock.spec(),
                Some(stock),
                initial,
                first_id,
                cancel,
            )?))),
            other => Self::prepare(other, tool, stock.spec(), initial, first_id, cancel),
        }
    }
    /// `prepare_with_stock` for holes with no stock over `top` in them, in a
    /// setup where stock stands higher beside them (`crate::holes::under`).
    fn prepare_on_side(
        op: Operation,
        tool: &ToolAssembly,
        stock: &Stock,
        top: f64,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let cancel = &Signal(cancel);
        let (op, spec, top) = (hole_limits(op, tool)?, stock.spec(), Some(top));
        probe_only_probes(&op, tool)?;
        match op {
            Operation::Bore(p) => Ok(Self::Bore(Box::new(BorePlan::prepare_from(
                p, tool, spec, top, initial, first_id, cancel,
            )?))),
            Operation::Reaming(p) => Ok(Self::Reaming(Box::new(ReamingPlan::prepare_from(
                p, tool, spec, top, initial, first_id, cancel,
            )?))),
            Operation::ThreadMill(p) => Ok(Self::ThreadMill(Box::new(
                ThreadMillPlan::prepare_from(p, tool, spec, top, initial, first_id, cancel)?,
            ))),
            // Drilling and tapping are held to the stock itself.
            other => Self::prepare_with_stock(other, tool, stock, initial, first_id, cancel),
        }
    }
    /// Resolve declared drilling dependencies from the complete source run.
    pub(crate) fn prepare_in_run(
        manifest: &crate::stream::StreamManifest,
        index: usize,
        (stock, solid): (&Stock, Option<&crate::dexel::DexelStock>),
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let mut op = manifest
            .operations
            .get(index)
            .ok_or("operation index missing")?
            .clone();
        let report = crate::holes::preparation_on(manifest, index, Some((stock, solid)), cancel)?;
        let tool = manifest
            .tools
            .iter()
            .find(|t| t.id == op.tool())
            .ok_or("operation tool missing")?;
        if let Operation::Drilling(d) = &mut op {
            d.preparation = None;
        }
        // Holes in a side the block is tilted for start from that side.
        let under = (manifest.indexed.as_ref())
            .filter(|s| s.slanted())
            .and_then(|_| crate::holes::under(&op, tool, stock));
        if let Some(under) = under {
            op.feed_from(under.plane);
        }
        let lifts = manifest.lifts(&op);
        let id = op.id().to_string();
        let made = match op {
            Operation::Swarf(p) => crate::multiaxis::swarf::SwarfPlan::prepare_in(
                p,
                tool,
                stock.spec(),
                (initial, first_id),
                manifest.indexed.as_ref(),
                &Signal(cancel),
            )
            .map(|plan| Self::Swarf(Box::new(plan))),
            op => match under {
                Some(under) => {
                    Self::prepare_on_side(op, tool, stock, under.top, initial, first_id, cancel)
                }
                None => Self::prepare_with_stock(op, tool, stock, initial, first_id, cancel),
            },
        };
        let mut plan = made.map_err(|refusal| {
            // A cancelled plan is no refusal of the operation.
            if cancel.is_cancelled() {
                refusal
            } else {
                named_refusal(&id, refusal)
            }
        })?;
        if let Self::Drilling(d) = &mut plan {
            d.set_preparation_report(report);
        }
        if let Some(lifts) = lifts {
            plan.split_lifts(lifts);
        }
        Ok(plan)
    }
    /// Split every straight-up retract out of a cut where the stock beside
    /// the tool ends (#441): feed to the highest whole-cell bound within
    /// reach of the tool, then lift the rest, which the run's retract policy
    /// makes a rapid. Operations that declare their retract feed (hole
    /// cycles, supplied moves) and plans that never lift out of a cut in a
    /// height field (thermal, probing, lathe, undercut) keep their retracts.
    /// A tool that leans or turns leaves along itself, which the stock's rays
    /// decide as the run makes the move (`StreamProducer::leave_along_tool`).
    pub(crate) fn split_lifts(&mut self, lifts: crate::lift::Lifts) {
        match self {
            Self::Roughing(p) => p.split_lifts(lifts),
            Self::AdaptiveFront(p) => p.split_lifts(lifts),
            Self::Pocket(p) => p.split_lifts(lifts),
            Self::Slot(p) => p.split_lifts(lifts),
            Self::Facing(p) => p.split_lifts(lifts),
            Self::Contour(p) => p.split_lifts(lifts),
            Self::Chamfer(p) => p.split_lifts(lifts),
            Self::Deburr(p) => p.split_lifts(lifts),
            Self::Parallel(p) => p.split_lifts(lifts),
            Self::Waterline(p) => p.split_lifts(lifts),
            Self::Trace(p) => p.split_lifts(lifts),
            Self::ThreadMill(p) => p.split_lifts(lifts),
            Self::Flat(p) => p.split_lifts(lifts),
            Self::VCarve(p) => p.split_lifts(lifts),
            Self::Drilling(_)
            | Self::Bore(_)
            | Self::Tapping(_)
            | Self::Reaming(_)
            | Self::Undercut(_)
            | Self::ThermalCut(_)
            | Self::ThermalMark(_)
            | Self::BevelCut(_)
            | Self::Probe(_)
            | Self::SuppliedToolpath(_)
            // Their retracts run along a turned tool, which is no straight-up
            // lift out of the setup's height field.
            | Self::Multiaxis(_)
            | Self::Swarf(_)
            | Self::Wrap(_)
            | Self::RotaryRough(_)
            | Self::RotaryFinish(_) => {}
        }
    }
    /// The run made two moves of the retract it was handed last
    /// (`StreamProducer::leave_along_tool`): the moves to come have ids one
    /// higher, and the report counts one more.
    pub(crate) fn retract_split(&mut self) -> Result<(), String> {
        match self {
            Self::Multiaxis(p) => p.retract_split(),
            Self::Swarf(p) => p.retract_split(),
            Self::Wrap(p) => p.retract_split(),
            Self::RotaryRough(p) => p.retract_split(),
            Self::RotaryFinish(p) => p.retract_split(),
            _ => Err("this operation splits its own retracts".into()),
        }
    }
    pub fn prepare(
        op: Operation,
        tool: &ToolAssembly,
        stock: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let cancel = &Signal(cancel);
        let op = hole_limits(op, tool)?;
        probe_only_probes(&op, tool)?;
        match op {
            Operation::Probe(p) => Ok(Self::Probe(Box::new(crate::probe::ProbePlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::SuppliedToolpath(p) => Ok(Self::SuppliedToolpath(Box::new(
                crate::supplied::SuppliedToolpathPlan::prepare(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::Swarf(p) => Ok(Self::Swarf(Box::new(
                crate::multiaxis::swarf::SwarfPlan::prepare(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::Wrap(p) => Ok(Self::Wrap(Box::new(crate::wrap::WrapPlan::prepare(
                p, tool, initial, first_id,
            )?))),
            Operation::RotaryRough(p) => Ok(Self::RotaryRough(Box::new(
                crate::rotary::RotaryRoughPlan::prepare(p, tool, initial, first_id, cancel)?,
            ))),
            Operation::RotaryFinish(p) => Ok(Self::RotaryFinish(Box::new(
                crate::rotary::RotaryFinishPlan::prepare(p, tool, initial, first_id, cancel)?,
            ))),
            Operation::Roughing(p) => Ok(Self::Roughing(Box::new(RoughingPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::AdaptivePocket(p) => Ok(Self::AdaptiveFront(Box::new(
                crate::pocket_front::PocketFrontPlan::prepare(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::Waterline(p) => Ok(Self::Waterline(Box::new(WaterlinePlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Parallel(p) => Ok(Self::Parallel(Box::new(ParallelPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Chamfer(p) => Ok(Self::Chamfer(Box::new(ChamferPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Drilling(p) => Ok(Self::Drilling(Box::new(DrillingPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Bore(p) => Ok(Self::Bore(Box::new(BorePlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Contour(p) => Ok(Self::Contour(Box::new(ContourPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Undercut(p) => Ok(Self::Undercut(Box::new(UndercutPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::MultiaxisFinish(p) => Ok(Self::Multiaxis(Box::new(
                crate::multiaxis::finish::MultiaxisPlan::prepare(
                    p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::MultiaxisContour(p) => Ok(Self::Multiaxis(Box::new(
                p.plan(tool, stock, None, initial, first_id, cancel)?,
            ))),
            Operation::Trace(p) => Ok(Self::Trace(Box::new(TracePlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::ThreadMill(p) => Ok(Self::ThreadMill(Box::new(ThreadMillPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Reaming(p) => Ok(Self::Reaming(Box::new(ReamingPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Flat(p) => Ok(Self::Flat(Box::new(FlatPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Deburr(p) => Ok(Self::Deburr(Box::new(DeburrPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::ThermalCut(p) => Ok(Self::ThermalCut(Box::new(
                crate::thermal::ThermalCutPlan::prepare(p, tool, stock, initial, first_id, cancel)?,
            ))),
            Operation::BevelCut(p) => Ok(Self::BevelCut(Box::new(
                crate::thermal::bevel::BevelCutPlan::prepare(
                    *p, tool, stock, initial, first_id, cancel,
                )?,
            ))),
            Operation::ThermalMark(p) => Err(format!(
                "thermal mark {}: marking is planned against the stock (its parts must not be cut yet); use OperationPlan::prepare_with_stock",
                p.id
            )),
            Operation::VCarve(p) => Ok(Self::VCarve(Box::new(crate::vcarve::VCarvePlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Tapping(p) => Ok(Self::Tapping(Box::new(TappingPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Facing(p) => Ok(Self::Facing(Box::new(FacingPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
            Operation::Pocket(p) => {
                let plan = PocketPlan::prepare(p, tool, stock, initial, first_id, cancel)?;
                plan.refuse_no_cutter_position()?;
                Ok(Self::Pocket(Box::new(plan)))
            }
            Operation::TrochoidalSlot(p) => Ok(Self::Slot(Box::new(SlotPlan::prepare(
                p, tool, stock, initial, first_id, cancel,
            )?))),
        }
    }
    pub fn report(&self) -> OperationReport<'_> {
        match self {
            Self::Roughing(p) => OperationReport::Roughing(p.report()),
            Self::AdaptiveFront(p) => OperationReport::AdaptiveFront(p.report()),
            Self::Pocket(p) => OperationReport::Pocket(p.report()),
            Self::Slot(p) => OperationReport::Slot(p.report()),
            Self::Facing(p) => OperationReport::Facing(p.report()),
            Self::Contour(p) => OperationReport::Contour(p.report()),
            Self::Drilling(p) => OperationReport::Drilling(p.report()),
            Self::Bore(p) => OperationReport::Bore(p.report()),
            Self::Chamfer(p) => OperationReport::Chamfer(p.report()),
            Self::Deburr(p) => OperationReport::Deburr(p.report()),
            Self::Parallel(p) => OperationReport::Parallel(p.report()),
            Self::Waterline(p) => OperationReport::Waterline(p.report()),
            Self::Trace(p) => OperationReport::Trace(p.report()),
            Self::Undercut(p) => OperationReport::Undercut(p.report()),
            Self::Multiaxis(p) => OperationReport::Multiaxis(p.report()),
            Self::ThreadMill(p) => OperationReport::ThreadMill(p.report()),
            Self::Tapping(p) => OperationReport::Tapping(p.report()),
            Self::Reaming(p) => OperationReport::Reaming(p.report()),
            Self::Flat(p) => OperationReport::Flat(p.report()),
            Self::VCarve(p) => OperationReport::VCarve(p.report()),
            Self::ThermalCut(p) => OperationReport::ThermalCut(p.report()),
            Self::ThermalMark(p) => OperationReport::ThermalMark(p.report()),
            Self::BevelCut(p) => OperationReport::BevelCut(p.report()),
            Self::Probe(p) => OperationReport::Probe(p.report()),
            Self::SuppliedToolpath(p) => OperationReport::SuppliedToolpath(p.report()),
            Self::Swarf(p) => OperationReport::Swarf(p.report()),
            Self::Wrap(p) => OperationReport::Wrap(p.report()),
            Self::RotaryRough(p) => OperationReport::RotaryRough(p.report()),
            Self::RotaryFinish(p) => OperationReport::RotaryFinish(p.report()),
        }
    }
    /// Planning progress (#198): where the planner stands in its own
    /// counts, after `prepare` or after any motion. `None` for an operation
    /// with nothing honest to count (never an estimate).
    pub fn progress(&self) -> Option<crate::progress::Planned> {
        match self {
            Self::Roughing(p) => Some(p.progress()),
            Self::AdaptiveFront(p) => Some(p.progress()),
            Self::Pocket(p) => Some(p.progress()),
            Self::Contour(p) => Some(p.progress()),
            Self::Chamfer(p) => Some(p.progress()),
            Self::Parallel(p) => Some(p.progress()),
            Self::Waterline(p) => Some(p.progress()),
            Self::Wrap(p) => p.progress(),
            Self::RotaryRough(p) => Some(p.progress()),
            Self::RotaryFinish(p) => Some(p.progress()),
            _ => None,
        }
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        match self {
            Self::Roughing(p) => p.prefix_events(),
            Self::AdaptiveFront(p) => p.prefix_events(),
            Self::Pocket(p) => p.prefix_events(),
            Self::Slot(p) => p.prefix_events(),
            Self::Facing(p) => p.prefix_events(),
            Self::Contour(p) => p.prefix_events(),
            Self::Drilling(p) => p.prefix_events(),
            Self::Bore(p) => p.prefix_events(),
            Self::Chamfer(p) => p.prefix_events(),
            Self::Deburr(p) => p.prefix_events(),
            Self::Parallel(p) => p.prefix_events(),
            Self::Waterline(p) => p.prefix_events(),
            Self::Trace(p) => p.prefix_events(),
            Self::Undercut(p) => p.prefix_events(),
            Self::Multiaxis(p) => p.prefix_events(),
            Self::ThreadMill(p) => p.prefix_events(),
            Self::Tapping(p) => p.prefix_events(),
            Self::Reaming(p) => p.prefix_events(),
            Self::Flat(p) => p.prefix_events(),
            Self::VCarve(p) => p.prefix_events(),
            Self::ThermalCut(p) => p.prefix_events(),
            Self::ThermalMark(p) => p.prefix_events(),
            Self::BevelCut(p) => p.prefix_events(),
            Self::Probe(p) => p.prefix_events(),
            Self::SuppliedToolpath(p) => p.prefix_events(),
            Self::Swarf(p) => p.prefix_events(),
            Self::Wrap(p) => p.prefix_events(),
            Self::RotaryRough(p) => p.prefix_events(),
            Self::RotaryFinish(p) => p.prefix_events(),
        }
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        match self {
            Self::Roughing(p) => p.suffix_events(),
            Self::AdaptiveFront(p) => p.suffix_events(),
            Self::Pocket(p) => p.suffix_events(),
            Self::Slot(p) => p.suffix_events(),
            Self::Facing(p) => p.suffix_events(),
            Self::Contour(p) => p.suffix_events(),
            Self::Drilling(p) => p.suffix_events(),
            Self::Bore(p) => p.suffix_events(),
            Self::Chamfer(p) => p.suffix_events(),
            Self::Deburr(p) => p.suffix_events(),
            Self::Parallel(p) => p.suffix_events(),
            Self::Waterline(p) => p.suffix_events(),
            Self::Trace(p) => p.suffix_events(),
            Self::Undercut(p) => p.suffix_events(),
            Self::Multiaxis(p) => p.suffix_events(),
            Self::ThreadMill(p) => p.suffix_events(),
            Self::Tapping(p) => p.suffix_events(),
            Self::Reaming(p) => p.suffix_events(),
            Self::Flat(p) => p.suffix_events(),
            Self::VCarve(p) => p.suffix_events(),
            Self::ThermalCut(p) => p.suffix_events(),
            Self::ThermalMark(p) => p.suffix_events(),
            Self::BevelCut(p) => p.suffix_events(),
            Self::Probe(p) => p.suffix_events(),
            Self::SuppliedToolpath(p) => p.suffix_events(),
            Self::Swarf(p) => p.suffix_events(),
            Self::Wrap(p) => p.suffix_events(),
            Self::RotaryRough(p) => p.suffix_events(),
            Self::RotaryFinish(p) => p.suffix_events(),
        }
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        let cancel = &Signal(cancel);
        match self {
            Self::Roughing(p) => p.next_motion_with_stock(stock, cancel),
            Self::AdaptiveFront(p) => p.next_motion_with_stock(stock, cancel),
            Self::Pocket(p) => p.next_motion_with_stock(stock, cancel),
            Self::Slot(p) => p.next_motion_with_stock(stock, cancel),
            Self::Facing(p) => p.next_motion_with_stock(stock, cancel),
            Self::Contour(p) => p.next_motion_with_stock(stock, cancel),
            Self::Drilling(p) => p.next_motion_with_stock(stock, cancel),
            Self::Bore(p) => p.next_motion_with_stock(stock, cancel),
            Self::Chamfer(p) => p.next_motion_with_stock(stock, cancel),
            Self::Deburr(p) => p.next_motion_with_stock(stock, cancel),
            Self::Parallel(p) => p.next_motion_with_stock(stock, cancel),
            Self::Waterline(p) => p.next_motion_with_stock(stock, cancel),
            Self::Trace(p) => p.next_motion_with_stock(stock, cancel),
            Self::Undercut(p) => p.next_motion_with_stock(stock, cancel),
            Self::Multiaxis(p) => p.next_motion_with_stock(stock, cancel),
            Self::ThreadMill(p) => p.next_motion_with_stock(stock, cancel),
            Self::Tapping(p) => p.next_motion_with_stock(stock, cancel),
            Self::Reaming(p) => p.next_motion_with_stock(stock, cancel),
            Self::Flat(p) => p.next_motion_with_stock(stock, cancel),
            Self::VCarve(p) => p.next_motion_with_stock(stock, cancel),
            Self::ThermalCut(p) => p.next_motion_with_stock(stock, cancel),
            Self::ThermalMark(p) => p.next_motion_with_stock(stock, cancel),
            Self::BevelCut(p) => p.next_motion_with_stock(stock, cancel),
            Self::Probe(p) => p.next_motion_with_stock(stock, cancel),
            Self::SuppliedToolpath(p) => p.next_motion_with_stock(stock, cancel),
            Self::Swarf(p) => p.next_motion_with_stock(stock, cancel),
            Self::Wrap(p) => p.next_motion_with_stock(stock, cancel),
            Self::RotaryRough(p) => p.next_motion_with_stock(stock, cancel),
            Self::RotaryFinish(p) => p.next_motion_with_stock(stock, cancel),
        }
    }
    /// Work round a rotary axis meets stock no height field shows. A run with
    /// tri-dexel stock hands it over before the first motion; `frame` places
    /// the operation's coordinates in the stock's. Without it such work is
    /// planned for a full bar of the radius it states. Every other operation
    /// reads the height field it is given and ignores this.
    pub fn read_solid(
        &mut self,
        stock: &crate::dexel::DexelStock,
        frame: &crate::motion::WorkFrame,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let cancel = &Signal(cancel);
        match self {
            Self::Wrap(p) => p.read_solid(stock, frame, cancel),
            Self::RotaryRough(p) => p.read_solid(stock, frame, cancel),
            Self::RotaryFinish(p) => p.read_solid(stock, frame, cancel),
            _ => Ok(()),
        }
    }
    /// The line the operation's tool turns about, in the operation's
    /// coordinates, and how far its moves may be from straight joint moves.
    pub(crate) fn about(&self) -> Option<(&crate::rotary::RoundAxis, f64)> {
        match self {
            Self::Wrap(p) => Some(p.about()),
            Self::RotaryRough(p) => Some(p.about()),
            Self::RotaryFinish(p) => Some(p.about()),
            _ => None,
        }
    }
    /// Events due after the motion just handed out (e.g. a dwell at the
    /// bottom of a hole). Streams send them before the next motion.
    pub fn take_events(&mut self) -> Vec<Event> {
        match self {
            Self::Drilling(p) => p.take_events(),
            Self::Reaming(p) => p.take_events(),
            Self::Contour(p) => p.take_events(),
            Self::ThermalCut(p) => p.take_events(),
            Self::ThermalMark(p) => p.take_events(),
            Self::BevelCut(p) => p.take_events(),
            Self::Probe(p) => p.take_events(),
            _ => vec![],
        }
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let cancel = &Signal(cancel);
        match self {
            Self::Roughing(p) => p.finish_report(cancel),
            Self::AdaptiveFront(p) => p.finish_report(cancel),
            Self::Pocket(p) => {
                p.finish_report(cancel)?;
                Ok(())
            }
            Self::Slot(p) => p.finish_report(cancel),
            Self::Facing(p) => p.finish_report(cancel),
            Self::Contour(p) => p.finish_report(cancel),
            Self::Drilling(p) => p.finish_report(cancel),
            Self::Bore(p) => p.finish_report(cancel),
            Self::Chamfer(p) => p.finish_report(cancel),
            Self::Deburr(p) => p.finish_report(cancel),
            Self::Parallel(p) => p.finish_report(cancel),
            Self::Waterline(p) => p.finish_report(cancel),
            Self::Trace(p) => p.finish_report(cancel),
            Self::Undercut(p) => p.finish_report(cancel),
            Self::Multiaxis(p) => p.finish_report(cancel),
            Self::ThreadMill(p) => p.finish_report(cancel),
            Self::Tapping(p) => p.finish_report(cancel),
            Self::Reaming(p) => p.finish_report(cancel),
            Self::Flat(p) => p.finish_report(cancel),
            Self::VCarve(p) => p.finish_report(cancel),
            Self::ThermalCut(p) => p.finish_report(cancel),
            Self::ThermalMark(p) => p.finish_report(cancel),
            Self::BevelCut(p) => p.finish_report(cancel),
            Self::Probe(p) => p.finish_report(cancel),
            Self::SuppliedToolpath(p) => p.finish_report(cancel),
            Self::Swarf(p) => p.finish_report(cancel),
            Self::Wrap(p) => p.finish_report(cancel),
            Self::RotaryRough(p) => p.finish_report(cancel),
            Self::RotaryFinish(p) => p.finish_report(cancel),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::named_refusal;

    #[test]
    fn a_refusal_names_its_operation_once() {
        // #480: a refusal of the operation's own values did not say which
        // operation of the run it was.
        assert_eq!(
            named_refusal(
                "plate_rough",
                "invalid pocket parameters: stepdown_mm 60 exceeds the cutting length 19.05".into()
            ),
            "operation plate_rough: invalid pocket parameters: stepdown_mm 60 exceeds the cutting length 19.05"
        );
        // The operation's id as part of another word names nothing.
        assert_eq!(
            named_refusal("pocket", "invalid pocket parameters: stepover".into()),
            "operation pocket: invalid pocket parameters: stepover"
        );
        assert_eq!(
            named_refusal("p1", "tool p10: too long".into()),
            "operation p1: tool p10: too long"
        );
        // Already named: kept word for word.
        for said in [
            "operation p1: indexable milling supports Facing",
            "operation p1 cannot start after its tool change (start Z 1 is below clearance_z_mm 5)",
            "slot p1: the slot reaches into an avoid area or out of the containment",
        ] {
            assert_eq!(named_refusal("p1", said.into()), said);
        }
    }
}
