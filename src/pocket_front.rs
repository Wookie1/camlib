//! An adaptive pocket cleared by the engagement front (issue #190): the
//! stock-driven planner `Roughing` uses (`roughing::engagement_front`), one
//! depth level at a time, inside the pocket's region.
//!
//! The region's boundary is a wall: cutter centres stay the cutter radius
//! and the radial allowance inside it, exactly certified stroke by stroke.
//! Material is what the committed stock holds, so nothing is cut twice: a
//! level starts with a helix into uncut material (or straight down through
//! stock an earlier operation removed, where the committed cuts prove it
//! air), and every cutting stroke is proven within the contact angle of the
//! declared width, acos(1 - w/r).
//!
//! A region of several separate parts is cut part by part, each through its
//! levels before the next (`crate::area_order`), unless `region_first` is
//! off or the tool could reach a part still standing.
use crate::{
    adaptive::{AdaptivePocketOperation, CuttingSense},
    area_order::{self, AreaOrderReport},
    entry::PocketEntry,
    motion::{Event, Motion, Vec3},
    planar::{ConstructionOptions, PlanarRegion},
    pocket::ResidualStatus,
    roughing::{EngagementFrontPlan, Leave},
    stock::{CancelSignal, Stock, StockSpec},
    tool::ToolAssembly,
};
use serde::Serialize;
use std::collections::VecDeque;

fn none(n: &usize) -> bool {
    *n == 0
}
#[derive(Clone, Debug, Serialize)]
pub struct PocketFrontReport {
    pub strategy: &'static str,
    pub clearing: &'static str,
    pub target_z_mm: f64,
    /// The radial width (the operation's `stepover_mm`, narrowed by a
    /// `max_engagement_deg` below its own angle) and the contact angle of a
    /// straight pass that wide, acos(1 - w/r): the limit every cutting
    /// stroke is proven against.
    pub max_radial_engagement_mm: f64,
    pub max_engagement_deg: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_corner_engagement_deg: Option<f64>,
    /// Each depth level's tip height and its `EngagementFrontReport`, in the
    /// order they are cut: with the areas ordered, one for each area of each
    /// level.
    pub layers: Vec<PocketFrontLayer>,
    pub completed_layers: usize,
    pub active_layer: usize,
    pub motions: usize,
    pub stock_edge_entries: usize,
    pub helical_entries: usize,
    /// Ramp entries made (`RampEntry`) and the steepest ramp leg in degrees
    /// (never above the entry's angle); each level's report has the rest.
    #[serde(skip_serializing_if = "none")]
    pub ramp_entries: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_ramp_angle_deg: Option<f64>,
    pub geometric_residual_status: ResidualStatus,
    /// How the region's separate areas were ordered (None: it has one, or
    /// one level, or `region_first` is off).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub area_order: Option<AreaOrderReport>,
    /// How near a rapid descent comes to a height the committed cuts prove
    /// clear (`rapid_descent_clearance_mm`, resolved).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rapid_descent_clearance_mm: Option<f64>,
    pub diagnostics: Vec<String>,
    /// A `top_z_mm` below the stock's top, proven against the committed
    /// stock as for `Pocket` (`crate::pocket::StockTop`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock_top: Option<crate::pocket::StockTopReport>,
}
#[derive(Clone, Debug, Serialize)]
pub struct PocketFrontLayer {
    pub tip_z_mm: f64,
    /// With the areas ordered: the separate area, counted in the order they
    /// are cut, and which part of the region it is.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub region_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub component_index: Option<usize>,
    pub clearing: serde_json::Value,
}
/// One level of the region, or of one area of it.
struct Level {
    level: usize,
    z: f64,
    /// The stock envelope it is planned in.
    spec: StockSpec,
}

pub struct PocketFrontPlan {
    plans: VecDeque<EngagementFrontPlan>,
    prefix: Vec<Event>,
    suffix: Vec<Event>,
    /// The depth level of each of the report's layers.
    levels: Vec<usize>,
    /// The areas of the first level are looked at for an entry before any of
    /// them is cut, as a level cut whole is when it starts (#250).
    entries_checked: bool,
    activated: bool,
    position: Vec3,
    next_id: u64,
    generation: Option<u64>,
    // A declined whole-operation cap cannot be salvaged by advancing a layer.
    corner_refusal: Option<String>,
    spec: StockSpec,
    /// A lower top's proof: checked before any motion, rescanned on stock
    /// it did not see committed, and each motion admitted against it.
    stock_top: Option<crate::pocket::StockTop>,
    report: PocketFrontReport,
}

impl PocketFrontPlan {
    pub fn prepare(
        op: AdaptivePocketOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let pocket = &op.pocket;
        if pocket.max_stay_down_mm.is_some() || pocket.rest_tolerance_mm.is_some() {
            return Err("engagement_front links through its own proven-clear moves and plans from the committed stock; leave max_stay_down_mm and rest_tolerance_mm unset".into());
        }
        // Entry and link options, by Roughing's rules (one validator).
        let mut motion = op.front_motion_options();
        motion.validate(&format!("adaptive pocket {}", pocket.id), None)?;
        let r = tool.prepare()?.cutter().definition().diameter_mm / 2.;
        // The radial width is the operation's stepover: how far each pass
        // steps into the material.
        let stepover = pocket.stepover_mm;
        if !op.max_engagement_deg.is_finite() || !(1. ..=170.).contains(&op.max_engagement_deg) {
            return Err(format!(
                "adaptive pocket {}: max_engagement_deg must be within 1..170",
                pocket.id
            ));
        }
        // A contact angle limit below the stepover's own narrows the width.
        if let Some(angle) = op.max_corner_engagement_deg
            && !(1. ..=170.).contains(&angle)
        {
            return Err(format!(
                "adaptive pocket {}: max_corner_engagement_deg must be within 1..170",
                pocket.id
            ));
        }
        let angle = op
            .max_engagement_deg
            .min(op.max_corner_engagement_deg.unwrap_or(180.));
        let width = if angle < 90. {
            stepover.min(r * (1. - metallic::cos(angle.to_radians())))
        } else {
            stepover
        };
        if !stepover.is_finite() || stepover <= 0. || stepover > r {
            return Err(format!(
                "adaptive pocket {}: stepover_mm {stepover} is the radial engagement of each pass; it must be positive and at most the cutter radius {r} mm",
                pocket.id
            ));
        }
        // A top below the stock's top is only proven against committed
        // stock (`prepare_with_stock`); here the stock is the whole blank, so
        // its first level would cut from the blank's top, deeper than a
        // stepdown (#190 follow-up). Refused, as `Pocket` refuses it.
        if pocket.top_z_mm < spec.max_mm[2] {
            return Err(format!(
                "adaptive pocket {}: top_z_mm {} is below the stock top {}; plan it against the committed stock after the operation that removed the stock above it, or raise the operation top",
                pocket.id, pocket.top_z_mm, spec.max_mm[2]
            ));
        }
        let floor = pocket.floor_z_mm + pocket.bottom_allowance_mm;
        if !(pocket.stepdown_mm.is_finite() && pocket.stepdown_mm > 0.) || floor >= pocket.top_z_mm
        {
            return Err(format!(
                "adaptive pocket {}: needs a positive stepdown and a floor below its top",
                pocket.id
            ));
        }
        // A pocket is enclosed: a helical entry policy means a helix where
        // there is material and a straight descent only through stock the
        // committed cuts prove gone, which is what the planner does.
        // With no entry given, the helix is HelicalEntry's own default: an
        // adaptive pocket has no plunge into uncut material.
        // A `RampEntry` replaces the helix: where there is material the
        // cutter ramps down along a straight path (#219,
        // `EngagementFrontPlan::ramp_pass`).
        let entry = Some(match pocket.entry.clone() {
            Some(PocketEntry::Helix(h)) => PocketEntry::StockEdgeOrHelix(h),
            Some(other) => other,
            None => PocketEntry::StockEdgeOrHelix(crate::entry::HelicalEntry::default()),
        });
        let climb = op.cutting_sense.unwrap_or(CuttingSense::Climb) == CuttingSense::Climb;
        let guard = 16. * pocket.tolerance_mm;
        motion.resolve_descent(
            pocket.clearance_z_mm,
            pocket.retract_z_mm,
            pocket.feed_z_mm,
            spec.max_mm[2].max(pocket.top_z_mm),
            guard,
        );
        let levels = ((pocket.top_z_mm - floor) / pocket.stepdown_mm)
            .ceil()
            .max(1.) as usize;
        let mut depths = vec![];
        let mut above: Option<f64> = None;
        for level in 0..levels {
            if cancel.is_cancelled() {
                return Err("adaptive pocket preparation cancelled".into());
            }
            let z = (pocket.top_z_mm - (level + 1) as f64 * pocket.stepdown_mm).max(floor);
            // Earlier levels clear the space above this one. Keep the stock
            // top while the flutes span it; deeper levels admit only their
            // own increment below the level above (as roughing layers do).
            let mut layer_spec = spec.clone();
            if spec.max_mm[2] - z > tool.cutter.cutting_length_mm
                && let Some(above) = above
            {
                layer_spec.max_mm[2] = above + guard;
            }
            depths.push(Level {
                level,
                z,
                spec: layer_spec,
            });
            above = Some(z);
        }
        // Level `at` of `region`: the operation's, or one area of it.
        let plan_level = |at: &Level,
                          region: &PlanarRegion|
         -> Result<EngagementFrontPlan, String> {
            let Level { level, z, spec } = at;
            let cut_depth = spec.max_mm[2] - z;
            // (The guard over the level above is not depth of cut, #611.)
            if cut_depth - guard
                > tool.cutter.cutting_length_mm + crate::pocket::reserve_slack(guard)
            {
                return Err(crate::reach::ReachRefusal::cutting_length(
                    &pocket.id,
                    &tool.id,
                    spec.max_mm[2],
                    *z,
                    tool.cutter.cutting_length_mm,
                )
                .error(format_args!(
                    "adaptive pocket {} level {level} at Z{z}: cut depth {cut_depth} mm exceeds cutting length {} mm; use a smaller stepdown or longer flutes",
                    pocket.id, tool.cutter.cutting_length_mm
                )));
            }
            let mut layer = pocket.clone();
            layer.region = region.clone();
            layer.top_z_mm = spec.max_mm[2];
            layer.floor_z_mm = *z;
            layer.stepdown_mm = spec.max_mm[2] - z;
            layer.bottom_allowance_mm = 0.;
            layer.entry = entry.clone();
            Ok(EngagementFrontPlan::prepare_layer(
                layer, tool, spec, initial, width, climb, guard, cancel,
            )
            .map_err(|e| format!("adaptive pocket level {level} at Z{z}: {e}"))?
            // A pocket's walls are finished surfaces.
            .with_wall_pass(true)
            .with_corner_engagement_limit(op.max_corner_engagement_deg)
            // A pocket is asked to clear its whole region: an area of it
            // no entry reaches refuses the level, as `Pocket` refuses one
            // (#250, `crate::entry::UnenteredArea`).
            .with_unentered_refused(true)
            // Each level proves its own rapid descents and fast links from
            // the stock committed when it plans them, as a roughing layer
            // does: the level's operation is built the same way (its top the
            // stock top, or just above the level before it).
            .with_motion_options(motion))
        };
        // The cutter fits nowhere in the region: the pocket can do nothing it
        // was asked to (#250).
        let fits_nowhere = || {
            crate::pocket::cutter_fits_nowhere(
                &format!("adaptive pocket {}", pocket.id),
                r,
                pocket.radial_allowance_mm,
            )
        };
        let mut plans = VecDeque::new();
        let mut layers = vec![];
        let mut area_order = None;
        // The region area by area, each through its levels.
        let by_area = || -> Result<Option<(Vec<_>, AreaOrderReport)>, String> {
            let options = ConstructionOptions {
                tolerance_mm: pocket.tolerance_mm,
            };
            let reach = r + pocket.radial_allowance_mm;
            let parts = area_order::split(&pocket.region, reach, options, |part| {
                let Some(limits) = &pocket.limits else {
                    return Ok(false);
                };
                // A part the limits take at every level is never cut.
                let taken = depths
                    .iter()
                    .filter(|at| {
                        limits
                            .restrict_region(part.definition(), at.z, pocket.tolerance_mm)
                            .is_err()
                    })
                    .count();
                if taken == 0 || taken == depths.len() {
                    return Ok(taken > 0);
                }
                Err("the limits leave nothing of one area at some of its levels".into())
            })?;
            if parts.len() < 2 {
                return Ok(None);
            }
            let pieces: Vec<_> = depths
                .iter()
                .flat_map(|at| {
                    (0..parts.len()).map(|area| area_order::Piece {
                        area,
                        layer: at.level,
                        floor_mm: at.z,
                    })
                })
                .collect();
            let top = spec.max_mm[2].max(pocket.top_z_mm) + guard;
            let rule = area_order::Rule::new(&tool.prepare()?, spec, top, pocket.tolerance_mm)?;
            let (areas, parts): (Vec<_>, Vec<_>) = parts
                .into_iter()
                .map(|p| (p.area, (p.component, p.region)))
                .unzip();
            let start = [initial[0], initial[1]];
            let order = area_order::order(&areas, &pieces, &rule, start, cancel)?;
            if !order.changes(&pieces) {
                return Ok(Some((vec![], order.report(false))));
            }
            let mut plans = Vec::with_capacity(pieces.len());
            for &i in &order.sequence {
                if cancel.is_cancelled() {
                    return Err("adaptive pocket preparation cancelled".into());
                }
                let (component, region) = &parts[pieces[i].area];
                let at = &depths[pieces[i].layer];
                plans.push((
                    at,
                    Some((order.group[i], *component)),
                    plan_level(at, region)?,
                ));
            }
            // One steering grid for every area, so that each hands on what
            // it knows of the stock.
            let bounds = plans
                .iter()
                .filter_map(|(_, _, p)| p.region_bounds())
                .reduce(|a, b| {
                    [
                        a[0].min(b[0]),
                        a[1].min(b[1]),
                        a[2].max(b[2]),
                        a[3].max(b[3]),
                    ]
                });
            let last = plans.iter().rposition(|(_, _, p)| p.cutter_fits());
            for (k, (_, _, plan)) in plans.iter_mut().enumerate() {
                plan.steer_within(bounds);
                plan.leave_for_next(if !plan.cutter_fits() {
                    Leave::Stay
                } else if last == Some(k) {
                    Leave::Clearance
                } else {
                    Leave::Retract
                });
            }
            Ok(Some((plans, order.report(true))))
        };
        let mut planned = vec![];
        if op.region_first != Some(false) && depths.len() > 1 {
            match by_area() {
                Ok(Some((plans, report))) => {
                    planned = plans;
                    area_order = Some(report);
                }
                Ok(None) => (),
                // No pocket is refused for the order of its areas: what stops
                // it by area either stops the whole levels too, below, or is
                // no reason to refuse them.
                Err(_) if cancel.is_cancelled() => {
                    return Err("adaptive pocket preparation cancelled".into());
                }
                Err(reason) => {
                    area_order = Some(AreaOrderReport {
                        applied: false,
                        areas: 0,
                        pieces: 0,
                        held_pairs: 0,
                        reason: Some(reason.chars().take(240).collect()),
                    });
                }
            }
        }
        if planned.is_empty() {
            for at in &depths {
                if cancel.is_cancelled() {
                    return Err("adaptive pocket preparation cancelled".into());
                }
                let plan = plan_level(at, &pocket.region)?;
                if !plan.cutter_fits() {
                    return Err(fits_nowhere());
                }
                planned.push((at, None, plan));
            }
        } else if depths.iter().any(|at| {
            !planned
                .iter()
                .any(|(level, _, plan)| level.level == at.level && plan.cutter_fits())
        }) {
            return Err(fits_nowhere());
        }
        let mut in_level = vec![];
        let entries_checked = planned.iter().all(|(_, at, _)| at.is_none());
        for (level, at, plan) in planned {
            in_level.push(level.level);
            layers.push(PocketFrontLayer {
                tip_z_mm: level.z,
                region_index: at.map(|(area, _)| area),
                component_index: at.map(|(_, component)| component),
                clearing: serde_json::to_value(plan.report()).unwrap(),
            });
            plans.push_back(plan);
        }
        let mut diagnostics = vec![
            "Each depth level follows the boundary between cut and uncut stock inside the pocket region; every cutting stroke is proven within max_engagement_deg = acos(1 - stepover/r) against the committed cleared sweeps".into(),
        ];
        if let Some(order) = &area_order {
            diagnostics.push(match &order.reason {
                None => format!(
                    "{} separate areas, each finished through its levels before the next",
                    order.areas
                ),
                Some(reason) => format!("kept level by level: {reason}"),
            });
        }
        let prefix = plans.front().map_or_else(Vec::new, |p| p.prefix_events());
        let suffix = plans.front().map_or_else(Vec::new, |p| p.suffix_events());
        Ok(Self {
            plans,
            prefix,
            suffix,
            levels: in_level,
            entries_checked,
            activated: false,
            position: initial,
            next_id: first_id,
            generation: None,
            corner_refusal: None,
            spec: spec.clone(),
            stock_top: None,
            report: PocketFrontReport {
                strategy: "adaptive_pocket",
                clearing: "engagement_front",
                target_z_mm: floor,
                max_radial_engagement_mm: width,
                max_engagement_deg: (1. - width / r).acos().to_degrees(),
                max_corner_engagement_deg: op.max_corner_engagement_deg,
                layers,
                completed_layers: 0,
                active_layer: 0,
                motions: 0,
                stock_edge_entries: 0,
                helical_entries: 0,
                ramp_entries: 0,
                max_ramp_angle_deg: None,
                geometric_residual_status: ResidualStatus::Pending,
                stock_top: None,
                diagnostics,
                area_order,
                rapid_descent_clearance_mm: motion.rapid_descent_clearance_mm.filter(|d| *d > 0.),
            },
        })
    }
    pub fn prepare_with_stock(
        op: AdaptivePocketOperation,
        tool: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        // A top below the stock's top is the caller's statement that
        // earlier operations removed the stock above it: proven here, as
        // for `Pocket` (#129), before any motion. The levels are then
        // planned from that top, each at most a stepdown deep.
        let pocket = &op.pocket;
        let scope = crate::pocket::ReachScope {
            operation: &pocket.id,
            tool,
            area: crate::pocket::ReachArea::Region(&pocket.region),
            lowest_tip_z: pocket.floor_z_mm + pocket.bottom_allowance_mm,
            clearance_z: pocket.clearance_z_mm,
            boundary_slack_mm: 0.,
        };
        let (envelope, bound) = crate::pocket::StockTop::prepare(
            stock,
            pocket.top_z_mm,
            pocket.tolerance_mm,
            &scope,
            cancel,
        )
        .map_err(|e| format!("adaptive {e}"))?;
        // The levels start from the top `StockTop` planned (#344).
        let mut op = op;
        if let Some(b) = &bound {
            op.pocket.top_z_mm = b.planned_top();
        }
        let mut plan = Self::prepare(op, tool, &envelope, initial, first_id, cancel)?;
        plan.spec = stock.spec().clone();
        if let Some(bound) = bound {
            plan.report.stock_top = Some(bound.report.clone());
            plan.stock_top = Some(bound);
        }
        Ok(plan)
    }
    /// Split each layer's straight-up retracts where the stock beside the
    /// tool ends (#441, `OperationPlan::split_lifts`).
    pub(crate) fn split_lifts(&mut self, lifts: crate::lift::Lifts) {
        for plan in &mut self.plans {
            plan.split_lifts(lifts.clone());
        }
    }
    pub fn report(&self) -> &PocketFrontReport {
        &self.report
    }
    /// Planning progress (#198): depth levels done of those planned and the
    /// active level's reachable material area.
    pub fn progress(&self) -> crate::progress::Planned {
        crate::progress::Planned::Area {
            layers_done: self.report.completed_layers,
            layers: self.report.layers.len(),
            area_mm2: self.plans.front().and_then(|front| front.area_mm2()),
        }
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        self.prefix.clone()
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        self.suffix.clone()
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if let Some(error) = &self.corner_refusal {
            return Err(error.clone());
        }
        if cancel.is_cancelled() {
            return Err("adaptive pocket planning cancelled".into());
        }
        if stock.spec() != &self.spec
            || stock.generation() == u64::MAX
            || self.generation.is_some_and(|g| g != stock.generation())
        {
            return Err(
                "commit preceding adaptive pocket motion to matching stock before planning".into(),
            );
        }
        if let Some(bound) = &mut self.stock_top {
            bound.validate(stock, cancel)?;
        }
        let refused = |error: String, level: usize, z: f64| {
            format!("{error}; adaptive pocket level {level} at Z{z}")
        };
        if !self.entries_checked {
            for (k, plan) in self.plans.iter_mut().enumerate() {
                let (level, z) = (self.levels[k], self.report.layers[k].tip_z_mm);
                if level == 0 {
                    plan.check_entries(stock, cancel)
                        .map_err(|error| refused(error, level, z))?;
                }
            }
            self.entries_checked = true;
        }
        loop {
            let Some(plan) = self.plans.front_mut() else {
                return Ok(None);
            };
            if !self.activated {
                plan.activate_layer(self.position, self.next_id, &self.spec)?;
                self.activated = true;
            }
            let layer = self.report.active_layer;
            let before = (
                plan.report().stock_edge_entries,
                plan.report().helical_entries,
                plan.report().ramp_entries,
            );
            let motion = match plan.next_motion_with_stock(stock, cancel) {
                Ok(motion) => motion,
                Err(error) => {
                    let error = refused(
                        error,
                        self.levels[layer],
                        self.report.layers[layer].tip_z_mm,
                    );
                    if plan.corner_cap_refused() {
                        self.corner_refusal = Some(error.clone());
                    }
                    return Err(error);
                }
            };
            if let Some(m) = motion {
                if let Some(bound) = &mut self.stock_top {
                    bound.admit(&m)?;
                    bound.expect_commit(&m);
                }
                self.report.stock_edge_entries += plan.report().stock_edge_entries - before.0;
                self.report.helical_entries += plan.report().helical_entries - before.1;
                self.report.ramp_entries += plan.report().ramp_entries - before.2;
                if plan.report().ramp_entries > 0 {
                    let angle = plan.report().max_ramp_angle_deg;
                    self.report.max_ramp_angle_deg = Some(
                        self.report
                            .max_ramp_angle_deg
                            .map_or(angle, |a| a.max(angle)),
                    );
                }
                self.position = m.curve.end();
                self.next_id = m.id + 1;
                self.generation = Some(stock.generation() + 1);
                self.report.motions += 1;
                return Ok(Some(m));
            }
            plan.finish_report(cancel)?;
            self.report.layers[layer].clearing = serde_json::to_value(plan.report()).unwrap();
            self.report.completed_layers += 1;
            self.report.active_layer += 1;
            let memory = self
                .plans
                .pop_front()
                .and_then(|mut done| done.take_memory());
            if let (Some(memory), Some(next)) = (memory, self.plans.front_mut()) {
                next.give_memory(memory);
            }
            self.activated = false;
        }
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if let Some(error) = &self.corner_refusal {
            return Err(error.clone());
        }
        if cancel.is_cancelled() {
            return Err("adaptive pocket report cancelled".into());
        }
        if self.plans.is_empty() {
            self.report.geometric_residual_status = ResidualStatus::Estimated;
        }
        Ok(())
    }
}
