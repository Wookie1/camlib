//! Typed reach refusals: why a tool assembly cannot reach the depth an
//! operation needs, as data rather than prose (issue #129).
//!
//! Planning errors travel as text (through `Result<_, String>` and the
//! stream's stderr). A reach refusal keeps its human message unchanged and
//! appends one line, [`MARKER`] followed by the refusal as JSON, so callers
//! can recover it with [`ReachRefusal::parse`] (Rust) or as
//! `camlib.ReachRefused.refusal` (Python) instead of parsing the prose.
use serde::{Deserialize, Serialize};

/// Starts the machine-readable line a reach refusal appends to its message.
pub const MARKER: &str = "camlib-reach-refusal: ";

/// The part of the tool assembly whose reach was exceeded.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReachLimit {
    /// The flutes: material would stand above the cutting length.
    CuttingLength,
    /// The reduced neck above the flutes.
    Neck,
    /// The shank above the flutes (or the neck).
    Shank,
    /// A holder section (`holder_section` gives which).
    Holder,
}

/// One reach refusal. Depths are measured down from `top_z_mm`, the top of
/// the material the limit must clear (the operation's top for the cutting
/// length; the obstruction's top for a neck, shank or holder section), to
/// `z_mm`, the lowest tip Z the operation needs: `depth_needed_mm` is
/// `top_z_mm - z_mm`. `depth_available_mm` is how far below that material
/// top the tip can go before the limiting part meets it (the cutting length,
/// or the height of the part's bottom above the tip).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReachRefusal {
    pub operation: String,
    pub tool: String,
    pub limit: ReachLimit,
    pub holder_section: Option<usize>,
    pub depth_needed_mm: f64,
    pub depth_available_mm: f64,
    pub top_z_mm: f64,
    pub z_mm: f64,
}

impl ReachRefusal {
    pub fn cutting_length(
        operation: &str,
        tool: &str,
        top_z_mm: f64,
        z_mm: f64,
        cutting_length_mm: f64,
    ) -> Self {
        Self {
            operation: operation.into(),
            tool: tool.into(),
            limit: ReachLimit::CuttingLength,
            holder_section: None,
            depth_needed_mm: top_z_mm - z_mm,
            depth_available_mm: cutting_length_mm,
            top_z_mm,
            z_mm,
        }
    }
    /// The error text of a `stepdown` that is refused, saying `message`: of
    /// levels deeper than the `flutes`, where the depth is too, it is a
    /// refusal of the tool's reach (`depths`: the top and the target).
    pub(crate) fn of_stepdown(
        operation: &str,
        tool: &str,
        [top, target]: [f64; 2],
        stepdown: f64,
        flutes: f64,
        message: impl std::fmt::Display,
    ) -> String {
        if stepdown > flutes && top - target > flutes {
            Self::cutting_length(operation, tool, top, target, flutes).error(message)
        } else {
            message.to_string()
        }
    }
    /// The error text: `message`, then the marker line with this refusal.
    /// A refusal that cannot be encoded (a non-finite value) keeps the
    /// message alone rather than inventing values.
    pub fn error(&self, message: impl std::fmt::Display) -> String {
        let finite = [
            self.depth_needed_mm,
            self.depth_available_mm,
            self.top_z_mm,
            self.z_mm,
        ]
        .iter()
        .all(|v| v.is_finite());
        match serde_json::to_string(self) {
            Ok(json) if finite => format!("{message}\n{MARKER}{json}"),
            _ => message.to_string(),
        }
    }
    /// The refusal carried by an error text, if any (the last marker wins).
    pub fn parse(error: &str) -> Option<Self> {
        let at = error.rfind(MARKER)? + MARKER.len();
        let mut values = serde_json::Deserializer::from_str(&error[at..]).into_iter::<Self>();
        values.next()?.ok()
    }
}

/// The parameters `[t0, t1]` (within `0..=1`) of the part of the segment
/// `a`-`b` inside the closed box `lo`..`hi`, if any (Liang-Barsky).
pub(crate) fn clip_segment(
    a: [f64; 2],
    b: [f64; 2],
    lo: [f64; 2],
    hi: [f64; 2],
) -> Option<[f64; 2]> {
    let (mut t0, mut t1) = (0f64, 1f64);
    for k in 0..2 {
        let d = b[k] - a[k];
        if d == 0. {
            if a[k] < lo[k] || a[k] > hi[k] {
                return None;
            }
            continue;
        }
        let (u, v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
        t0 = t0.max(u.min(v));
        t1 = t1.min(u.max(v));
    }
    (t0 <= t1).then_some([t0, t1])
}

/// The distance from the segment `a`-`b` to the closed box `lo`..`hi`:
/// zero where they meet, else attained at an end of the segment or a corner
/// of the box (two disjoint convex sets, one a segment).
pub(crate) fn segment_rectangle_distance(
    a: [f64; 2],
    b: [f64; 2],
    lo: [f64; 2],
    hi: [f64; 2],
) -> f64 {
    if clip_segment(a, b, lo, hi).is_some() {
        return 0.;
    }
    let to_box = |p: [f64; 2]| {
        ((lo[0] - p[0]).max(p[0] - hi[0]).max(0.)).hypot((lo[1] - p[1]).max(p[1] - hi[1]).max(0.))
    };
    let to_segment = |p: [f64; 2]| {
        let e = [b[0] - a[0], b[1] - a[1]];
        let l = e[0] * e[0] + e[1] * e[1];
        let t = if l > 0. {
            (((p[0] - a[0]) * e[0] + (p[1] - a[1]) * e[1]) / l).clamp(0., 1.)
        } else {
            0.
        };
        (p[0] - a[0] - t * e[0]).hypot(p[1] - a[1] - t * e[1])
    };
    [
        [lo[0], lo[1]],
        [hi[0], lo[1]],
        [hi[0], hi[1]],
        [lo[0], hi[1]],
    ]
    .into_iter()
    .map(to_segment)
    .chain([to_box(a), to_box(b)])
    .fold(f64::INFINITY, f64::min)
}

/// A tool part above the flutes (neck, shank or a holder section), or the
/// flutes' own end (`MoveDepth::for_levels`).
#[derive(Clone, Copy)]
struct Section {
    limit: ReachLimit,
    holder: Option<usize>,
    /// Its bottom and top, height above the tip.
    bottom: f64,
    top: f64,
    radius: crate::verification::Radius,
}
impl Section {
    /// Its largest radius from its bottom up to `height` above the tip
    /// (profiles are constant or linear, so the ends bound it).
    fn radius_to(&self, height: f64) -> f64 {
        self.radius
            .at(self.bottom)
            .max(self.radius.at(height.clamp(self.bottom, self.top)))
    }
    fn name(&self) -> String {
        match self.holder {
            Some(h) => format!("holder section {h}"),
            None if self.limit == ReachLimit::CuttingLength => "flutes".into(),
            None => format!("{:?}", self.limit).to_lowercase(),
        }
    }
}

/// How an operation deeper than the flutes is admitted (a plan's report).
pub(crate) const REACH_PROOF: &str = "every feed move cuts within the flutes, with the neck, shank and holder above the committed stock under them, at the move's lowest tip";

/// The depth a feed move actually cuts (issue #161, as #88 for parallel
/// finishing): where the remaining stock stands higher above an operation's
/// lowest level than the flutes reach, an operation is admitted move by move
/// instead of by the stock top. Every section above the flutes must stay
/// above the committed stock under it over the whole move, judged at the
/// move's lowest tip; otherwise the move is refused with a typed
/// [`ReachRefusal`] naming the section, the obstruction's top and the tip Z.
///
/// Whole-cell bounds keep it conservative: a cell counts when its upper
/// bound stands above a section's bottom and some point of it may lie within
/// the section's radius of the tool axis anywhere on the move (the distance
/// from the cell centre to the path, exact for lines and XY arcs and helices,
/// less the cell's half diagonal). The flutes' own reach stays with the stock
/// sweep, which refuses stock above the cutting length within the cutter.
///
/// An operation that cuts its own way down in levels (`for_levels`, #727:
/// `Pocket`, `Contour`, `TrochoidalSlot`, `Bore`, `Facing`, `Trace`, `Flat`)
/// asks it of the flutes too, before the move is handed out. Under a slimmer
/// neck or shank the flutes could pass below standing material without
/// anything over them touching it, and would leave it hanging there: such an
/// operation is asked to cut it. Its moves are judged by all the passes
/// emptied (`Stock::cut_clearance`, #732): it cuts one path level after level,
/// over tabs, down ramps, with a rounded cutter. The other operations, some of
/// which take one order or another by this answer, read the level passes of
/// flat cutters alone, as they always have.
#[derive(Clone)]
pub(crate) struct MoveDepth {
    operation: String,
    tool: String,
    cutting_length: f64,
    cutter_radius: f64,
    /// The height over the tip from which the cutter has its full radius: how
    /// much stands beside a pass over its floor (`for_levels`; else 0).
    end: f64,
    sections: Vec<Section>,
    tolerance: f64,
    /// Whether the operation cuts down in levels of its own (`for_levels`).
    levels: bool,
    /// Whether sloped passes and those of rounded cutters count too.
    every_pass: bool,
}
impl MoveDepth {
    /// The check of an operation that cuts down in levels: every part over
    /// the flutes, and the flutes' own end as wide as the cutter where no
    /// part as wide starts there.
    pub(crate) fn for_levels(
        operation: &str,
        tool: &crate::tool::ToolAssembly,
        tolerance: f64,
    ) -> Result<Self, String> {
        let mut depth = Self::new(operation, tool, tolerance)?;
        let radius = tool.cutter.diameter_mm / 2.;
        let end = depth.cutting_length;
        if !depth
            .sections
            .iter()
            .any(|s| s.bottom <= end && s.radius.at(s.bottom) >= radius)
        {
            depth.sections.push(Section {
                limit: ReachLimit::CuttingLength,
                holder: None,
                bottom: end,
                top: end,
                radius: crate::verification::Radius::Constant(radius),
            });
        }
        depth.levels = true;
        depth.every_pass = true;
        depth.end = tool.cutter.prepare()?.full_radius_from().unwrap_or(0.);
        Ok(depth)
    }
    pub(crate) fn new(
        operation: &str,
        tool: &crate::tool::ToolAssembly,
        tolerance: f64,
    ) -> Result<Self, String> {
        use crate::verification::ToolPart;
        let prepared = tool.prepare()?;
        let sections = crate::verification::parts(&prepared)?
            .into_iter()
            .filter_map(|p| {
                let limit = match p.kind {
                    ToolPart::Cutter => return None,
                    ToolPart::Neck => ReachLimit::Neck,
                    ToolPart::Shank => ReachLimit::Shank,
                    ToolPart::Holder => ReachLimit::Holder,
                };
                Some(Section {
                    limit,
                    holder: p.holder,
                    bottom: p.min,
                    top: p.max,
                    radius: p.radius,
                })
            })
            .collect();
        Ok(Self {
            operation: operation.into(),
            tool: tool.id.clone(),
            cutting_length: tool.cutter.cutting_length_mm,
            cutter_radius: tool.cutter.diameter_mm / 2.,
            sections,
            tolerance,
            levels: false,
            every_pass: false,
            end: 0.,
        })
    }
    /// Refuse `motion` if a section above the flutes would meet the stock
    /// committed before it. Rapids are left to the clearance heights and
    /// the stream's own checks.
    pub(crate) fn check(
        &self,
        motion: &crate::motion::Motion,
        stock: &crate::stock::Stock,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<(), String> {
        if motion.kind.is_rapid() || self.sections.is_empty() {
            return Ok(());
        }
        let path = motion.curve.prepare(self.tolerance)?;
        let bounds = path.bounds();
        let tip = bounds.min[2];
        let guard = 16. * self.tolerance + crate::verification::path_error(motion, self.tolerance);
        let axis = crate::verification::AxisSpan::new(motion, &path, [0., 1.]);
        // A lower bound on the XY distance from `c` to the path.
        let distance = |c: [f64; 2]| match &axis {
            Some(axis) => axis.distance(c),
            None => ((bounds.min[0] - c[0]).max(c[0] - bounds.max[0]).max(0.))
                .hypot((bounds.min[1] - c[1]).max(c[1] - bounds.max[1]).max(0.)),
        };
        let spec = stock.spec();
        let [dx, dy] = stock.cell_widths_mm();
        let [nx, ny] = stock.dimensions();
        let half = dx.hypot(dy) / 2.;
        let reach = self
            .sections
            .iter()
            .map(|s| s.radius.at(s.bottom).max(s.radius.at(s.top)))
            .fold(0., f64::max);
        let lowest = self
            .sections
            .iter()
            .map(|s| s.bottom)
            .fold(f64::INFINITY, f64::min);
        let pad = reach + half + 2. * guard;
        let index = |v: f64, k: usize, n: usize, w: f64| {
            (((v - spec.min_mm[k]) / w).floor().max(0.) as usize).min(n)
        };
        let x0 = index(bounds.min[0] - pad, 0, nx, dx);
        let y0 = index(bounds.min[1] - pad, 1, ny, dy);
        let x1 = (index(bounds.max[0] + pad, 0, nx, dx) + 1).min(nx);
        let y1 = (index(bounds.max[1] + pad, 1, ny, dy) + 1).min(ny);
        // A straight move's XY segment and its tip heights at either end:
        // its distance to a cell is taken to the cell's rectangle, not to
        // the disk round it, and a cell is judged at the lowest tip along
        // the stretch of the move that comes within reach of it rather than
        // at the move's lowest tip (#554). Both are exact bounds (the
        // material a cell bounds lies in its closed rectangle, and a line's
        // tip height is linear along it); arcs and helices keep the disk
        // and the move's lowest tip.
        let line = match motion.curve {
            crate::motion::Curve::Line { start, end } => Some((start, end)),
            _ => None,
        };
        // Per section: the highest committed upper bound in its reach, the
        // tip height it was judged at, and the cell holding it.
        let mut blocked: Vec<Option<(f64, f64, [usize; 2])>> = vec![None; self.sections.len()];
        for y in y0..y1 {
            if cancel.is_cancelled() {
                return Err(format!("{}: reach check cancelled", self.operation));
            }
            for x in x0..x1 {
                let upper = stock.cells()[y * nx + x].upper_mm;
                if upper <= spec.min_mm[2] || upper - tip <= lowest - guard {
                    continue;
                }
                let lo = [
                    spec.min_mm[0] + x as f64 * dx,
                    spec.min_mm[1] + y as f64 * dy,
                ];
                let hi = [lo[0] + dx, lo[1] + dy];
                let (near, low) = match line {
                    Some((a, b)) => {
                        // The stretch of the move within the section's
                        // largest radius (and the guards) of the cell's
                        // rectangle lies within the rectangle grown by
                        // that much: its lowest tip is at an end of it.
                        let grow = reach + 2. * guard;
                        let Some([t0, t1]) = clip_segment(
                            [a[0], a[1]],
                            [b[0], b[1]],
                            [lo[0] - grow, lo[1] - grow],
                            [hi[0] + grow, hi[1] + grow],
                        ) else {
                            continue;
                        };
                        let z = |t: f64| a[2] + t * (b[2] - a[2]);
                        (
                            segment_rectangle_distance([a[0], a[1]], [b[0], b[1]], lo, hi) - guard,
                            z(t0).min(z(t1)).max(tip),
                        )
                    }
                    None => {
                        let c = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2.];
                        (distance(c) - half - guard, tip)
                    }
                };
                let above = upper - low;
                for (k, s) in self.sections.iter().enumerate() {
                    if above > s.bottom - guard
                        && near < s.radius_to(above) + guard
                        && blocked[k].is_none_or(|(h, l, _)| above > h - l)
                    {
                        blocked[k] = Some((upper, low, [x, y]));
                    }
                }
            }
        }
        // Whole cells cannot tell where in a cell the material stands: a
        // cell the cut boundary crosses keeps its upper bound, so a section
        // passing beside a wall cut above (or the stock's own outline) meets
        // it within a cell's diagonal. Before refusing, the cutter sweeps
        // already committed may prove the section's whole sweep clear: the
        // same proof the roughing planner, the stock sweep's cutting-length
        // check and the stock-contact verification use (#160, #200, #554;
        // `engagement::cover`). It is exact geometry with only the paths'
        // own errors, never a tolerance added to admit the move. Lines and
        // XY arcs and helices: their lowest tip is at an end, which the proof
        // takes as the section's bottom. Of the others, arcs in a vertical
        // plane, at their lowest tip (`cut_clearance`).
        use crate::engagement::cover::Floor;
        use crate::motion::{Curve, Plane};
        let provable = match motion.curve {
            Curve::Line { .. } => true,
            Curve::Arc { plane, .. } => plane == Plane::Xy || self.every_pass,
            Curve::Helix { plane, .. } => plane == Plane::Xy,
        };
        let mut work = u64::MAX;
        for (s, b) in self.sections.iter().zip(blocked.iter_mut()) {
            if b.is_none() || !provable {
                continue;
            }
            let radius = s.radius.at(s.bottom).max(s.radius.at(s.top));
            let at_flutes_end = s.bottom == self.cutting_length && radius <= self.cutter_radius;
            let clear = match (self.every_pass, at_flutes_end) {
                (true, true) => {
                    let on = Floor::FlutesEnd;
                    stock.cut_clearance(motion, radius, s.bottom, on, &mut work, cancel)?
                }
                (true, false) => {
                    let on = Floor::Clear;
                    stock.cut_clearance(motion, radius, s.bottom, on, &mut work, cancel)?
                }
                (false, true) => {
                    stock.flutes_end_clearance(motion, radius, s.bottom, &mut work, cancel)?
                }
                (false, false) => {
                    stock.history_clearance(motion, radius, s.bottom, &mut work, cancel)?
                }
            };
            if clear {
                *b = None;
            }
        }
        let Some((s, (top, tip, [x, y]))) = self
            .sections
            .iter()
            .zip(&blocked)
            .find_map(|(s, h)| h.map(|h| (s, h)))
        else {
            return Ok(());
        };
        let refusal = ReachRefusal {
            operation: self.operation.clone(),
            tool: self.tool.clone(),
            limit: s.limit,
            holder_section: s.holder,
            depth_needed_mm: top - tip,
            depth_available_mm: s.bottom,
            top_z_mm: top,
            z_mm: tip,
        };
        let (from, to) = (motion.curve.start(), motion.curve.end());
        let cell = |i: usize, k: usize, w: f64| spec.min_mm[k] + i as f64 * w;
        let part = s.name();
        let meets = if s.limit == ReachLimit::CuttingLength {
            "would pass under"
        } else {
            "would meet"
        };
        // What stands beside a pass of a rounded or pointed cutter, over its
        // floor, is stock the level below it finds beside the whole tool.
        // (As a number to read: a cone's length is worked out from its angle.)
        let shown = |v: f64| (v * 1e6).round() / 1e6;
        let deepest = shown(self.cutting_length - self.end);
        let within = if self.end == 0. {
            "no deeper than the flutes".to_string()
        } else if deepest > 0. {
            format!(
                "no deeper than {deepest} mm (the flutes less the {} mm over the tip where this cutter first has its full width: a pass leaves its corner standing that high beside the next)",
                shown(self.end)
            )
        } else {
            format!(
                "within the flutes with a cutter that has its full width lower than {} mm over the tip (a pass leaves its corner standing that high beside the next)",
                shown(self.end)
            )
        };
        let help = match (self.levels, s.limit) {
            (false, ReachLimit::CuttingLength) => {
                "remove that stock first (roughing), or use a tool whose flutes reach deeper".into()
            }
            (false, _) => format!(
                "remove that stock first (roughing), or use a tool whose flutes reach deeper or whose {part} stands higher or is slimmer"
            ),
            (true, ReachLimit::CuttingLength) => format!(
                "a pass cuts what stands beside the whole tool, also where it takes only the allowance other passes left: cut it down in levels {within} (a smaller stepdown_mm), remove that stock first (roughing), or use a tool whose flutes reach deeper"
            ),
            (true, ReachLimit::Holder) => format!(
                "remove that stock first (roughing), or use an assembly whose {part} stands higher (a longer stickout) or is slimmer"
            ),
            (true, _) => format!(
                "a pass cuts what stands beside the whole tool, also where it takes only the allowance other passes left: cut it down in levels {within} (a smaller stepdown_mm), remove that stock first (roughing), or use a tool whose flutes reach deeper or whose {part} is slimmer than the cutter"
            ),
        };
        Err(refusal.error(format_args!(
            "{}: the pass from X{:.3} Y{:.3} Z{:.3} to X{:.3} Y{:.3} Z{:.3} cuts deeper than the cutting length {}: the tool {} {part} (from {} mm above the tip) {meets} remaining stock up to Z{top:.3}, {:.3} mm above the tip, within X{:.3}..{:.3} Y{:.3}..{:.3} (the stock cell holding it; that material may be the part itself); {help}",
            self.operation,
            from[0],
            from[1],
            from[2],
            to[0],
            to[1],
            to[2],
            self.cutting_length,
            self.tool,
            s.bottom,
            top - tip,
            cell(x, 0, dx),
            cell(x + 1, 0, dx),
            cell(y, 1, dy),
            cell(y + 1, 1, dy),
        )))
    }
}

/// The per-move depth check of a plan that hands out one move at a time
/// (#727). A move it refuses, or that a cancelled check did not judge, is not
/// lost: it stays the next one, so nothing after it can be handed out in its
/// place.
#[derive(Clone)]
pub(crate) struct DepthGate {
    depth: MoveDepth,
    /// The move not admitted, and the stock it was planned against.
    held: Option<(crate::motion::Motion, u64)>,
}
impl DepthGate {
    /// A gate for an operation cutting from `top` to `target` where that is
    /// deeper than its flutes (less `guard`), else none: its plan then hands
    /// out its moves unchecked, as every part over the flutes stays above
    /// the stock.
    pub(crate) fn deeper_than_the_flutes(
        operation: &str,
        tool: &crate::tool::ToolAssembly,
        [top, target]: [f64; 2],
        guard: f64,
        tolerance: f64,
    ) -> Result<Option<Self>, String> {
        if top - target <= tool.cutter.cutting_length_mm - guard {
            return Ok(None);
        }
        Ok(Some(Self {
            depth: MoveDepth::for_levels(operation, tool, tolerance)?,
            held: None,
        }))
    }
    /// A gate for the parts of the tool from `reach` over the tip alone: what
    /// is below is known to fit where it goes.
    pub(crate) fn over(
        operation: &str,
        tool: &crate::tool::ToolAssembly,
        reach: f64,
        tolerance: f64,
    ) -> Result<Self, String> {
        let mut depth = MoveDepth::new(operation, tool, tolerance)?;
        depth.sections.retain(|s| s.bottom >= reach - tolerance);
        Ok(Self { depth, held: None })
    }
    /// The same gate for an operation that finishes what others roughed, in
    /// no levels of its own (`Flat`): a refusal then says to rough first.
    pub(crate) fn after_roughing(mut self) -> Self {
        self.depth.levels = false;
        self
    }
    /// The move held back before, if any: to be admitted before another one
    /// is planned.
    pub(crate) fn held(
        gate: &mut Option<Self>,
        stock: &crate::stock::Stock,
    ) -> Result<Option<crate::motion::Motion>, String> {
        let Some(gate) = gate else {
            return Ok(None);
        };
        match gate.held.take() {
            Some((motion, identity)) if identity == stock.identity() => Ok(Some(motion)),
            Some(held) => {
                gate.held = Some(held);
                Err(format!(
                    "{}: the stock changed while a move waited to be admitted; plan the operation again against this stock",
                    gate.depth.operation
                ))
            }
            None => Ok(None),
        }
    }
    /// Whether moves along `curves` would all be handed out against this
    /// stock, one that only cutting could change since: for a plan with more
    /// than one way to choose from. A cancelled check is an error, a refusal
    /// is `false`.
    pub(crate) fn clears(
        &self,
        curves: &[crate::motion::Curve],
        stock: &crate::stock::Stock,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<bool, String> {
        for curve in curves {
            let motion = crate::motion::Motion {
                id: 1,
                operation: self.depth.operation.clone(),
                tool: self.depth.tool.clone(),
                kind: crate::motion::MoveKind::Plunge,
                curve: curve.clone(),
                feed_mm_min: Some(1.),
                axis: Default::default(),
            };
            match self.depth.check(&motion, stock, cancel) {
                Ok(()) => {}
                Err(why) if ReachRefusal::parse(&why).is_some() => return Ok(false),
                Err(why) => return Err(why),
            }
        }
        Ok(true)
    }
    /// Hands out `motion` if nothing over the flutes would meet the stock
    /// (without a gate: as it is).
    pub(crate) fn admit(
        gate: &mut Option<Self>,
        motion: Option<crate::motion::Motion>,
        stock: &crate::stock::Stock,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<Option<crate::motion::Motion>, String> {
        let (Some(gate), Some(motion)) = (gate, &motion) else {
            return Ok(motion);
        };
        match gate.depth.check(motion, stock, cancel) {
            Ok(()) => Ok(Some(motion.clone())),
            Err(why) => {
                gate.held = Some((motion.clone(), stock.identity()));
                Err(why)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::motion::{Curve, Motion, MoveKind};
    use crate::stock::{HeightBounds, Stock, StockSnapshot, StockSpec, SweepOptions};
    use crate::tool::{Cutter, CutterShape, HolderSection, ToolAssembly};

    /// A flat end mill of `radius` with `flutes` of cutting length, its
    /// shank as wide as the cutter, and a holder of `holder` radius from
    /// `stickout` above the tip.
    fn tool(id: &str, radius: f64, flutes: f64, stickout: f64, holder: f64) -> ToolAssembly {
        ToolAssembly {
            id: id.into(),
            cutter: Cutter {
                id: format!("{id}-cutter"),
                name: id.into(),
                shape: CutterShape::Flat,
                diameter_mm: 2. * radius,
                cutting_length_mm: flutes,
                overall_length_mm: stickout + 20.,
                shank_diameter_mm: 2. * radius,
                flutes: 3,
                center_cutting: true,
                material: "carbide".into(),
                neck: None,
            },
            stickout_mm: stickout,
            gauge_length_mm: stickout + 60.,
            holders: vec![HolderSection {
                z_min_mm: stickout,
                z_max_mm: stickout + 60.,
                radius_min_mm: holder,
                radius_max_mm: holder,
            }],
        }
    }
    /// A stock `size` (mm, from the origin) in cells of `cell`, each cell's
    /// committed top given by `top` at its centre.
    fn stock(size: [f64; 3], cell: f64, top: impl Fn([f64; 2]) -> f64) -> Stock {
        let spec = StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0.; 3],
            max_mm: size,
            cell_size_mm: cell,
            max_cells: 1 << 22,
        };
        let mut snapshot: StockSnapshot = Stock::new(spec).unwrap().snapshot();
        let nx = (size[0] / cell).round() as usize;
        for (i, h) in snapshot.cells.iter_mut().enumerate() {
            let z = top([
                (i % nx) as f64 * cell + cell / 2.,
                (i / nx) as f64 * cell + cell / 2.,
            ]);
            *h = HeightBounds {
                lower_mm: z,
                upper_mm: z,
            };
        }
        Stock::from_snapshot(snapshot).unwrap()
    }
    fn cut(tool: &str, start: [f64; 3], end: [f64; 3]) -> Motion {
        Motion {
            id: 1,
            operation: "finish".into(),
            tool: tool.into(),
            kind: MoveKind::Cut,
            feed_mm_min: Some(600.),
            curve: Curve::Line { start, end },
            axis: Default::default(),
        }
    }

    #[test]
    fn a_shank_beside_the_stocks_outline_is_judged_by_the_cells_rectangle() {
        // #554 (d30): a contour round the outside of an uncut 80 x 80 x 30
        // block, 0.016 mm off its corner, tip 12 mm (the cutting length)
        // below its top. The shank, as wide as the cutter, stands exactly
        // on the top's plane beside the block: it meets nothing. The disk
        // round the corner cell reached 0.35 mm past the block.
        let block = stock([80., 80., 30.], 0.5, |_| 30.);
        let t = tool("ball6s", 3., 12., 40., 17.5);
        let depth = MoveDepth::new("wl", &t, 1e-5).unwrap();
        let pass = cut("ball6s", [80.405, -4.495, 18.], [80.195, -3.010, 18.]);
        depth.check(&pass, &block, &crate::stock::NEVER).unwrap();
        // The stock sweep's own cutting-length check asks the same of the
        // flutes, by the same bound.
        let prepared = t.prepare().unwrap();
        let sweep = |m: &Motion| {
            block.preview_sweep(
                &prepared,
                m,
                1.,
                SweepOptions::default(),
                &crate::stock::NEVER,
            )
        };
        sweep(&pass).unwrap();
        // 0.01 mm into the block's outline and as deep as the flutes are
        // long: they cut it, the shank ends at its top (#727).
        let level = cut("ball6s", [80.405, -4.495, 18.], [80.195, -2.990, 18.]);
        depth.check(&level, &block, &crate::stock::NEVER).unwrap();
        sweep(&level).unwrap();
        // A hundredth deeper: refused, naming the corner cell.
        let into = cut("ball6s", [80.405, -4.495, 17.99], [80.195, -2.990, 17.99]);
        let reach = sweep(&into).unwrap_err();
        assert!(reach.contains("cutting length cannot span"), "{reach}");
        let error = depth
            .check(&into, &block, &crate::stock::NEVER)
            .unwrap_err();
        assert!(
            error.contains(
                "shank (from 12 mm above the tip) would meet remaining stock up to Z30.000"
            ),
            "{error}"
        );
        assert!(
            error.contains("within X79.500..80.000 Y0.000..0.500"),
            "{error}"
        );
        assert_eq!(
            ReachRefusal::parse(&error).unwrap().limit,
            ReachLimit::Shank
        );
    }

    #[test]
    fn a_rising_pass_is_judged_at_its_tip_where_it_passes_each_cell() {
        // #554 (d03): a flat 10 mm end mill climbs a 30-degree ramp beside
        // the stock, from Z10.04 to Z44.65. Roughing left a step to the
        // stock top (Z45) beside the high end only. The shank there stands
        // 30 mm above a tip near Z41; judged at the pass's lowest tip
        // (Z10.04) it was refused.
        let ramp = |p: [f64; 2]| {
            if p[0] > 63. {
                45.
            } else {
                (10. + (p[0] - 10.).max(0.) * 30f64.to_radians().tan() + 0.5).min(45.)
            }
        };
        let t = tool("em10", 5., 30., 45., 17.5);
        let depth = MoveDepth::new("finish", &t, 1e-5).unwrap();
        let pass = cut("em10", [9.844, -5., 10.044], [69.844, -5., 44.646]);
        let high = stock([80., 60., 45.], 1., ramp);
        depth.check(&pass, &high, &crate::stock::NEVER).unwrap();
        let prepared = t.prepare().unwrap();
        let sweep = |m: &Motion, s: &Stock| {
            s.preview_sweep(
                &prepared,
                m,
                1.,
                SweepOptions::default(),
                &crate::stock::NEVER,
            )
        };
        sweep(&pass, &high).unwrap();
        // The same step beside the low end, where the shank stands at
        // Z40.04: refused, judged at the tip there.
        let low = stock(
            [80., 60., 45.],
            1.,
            |p| if p[0] < 13. { 45. } else { ramp(p) },
        );
        let reach = sweep(&pass, &low).unwrap_err();
        assert!(reach.contains("cutting length cannot span"), "{reach}");
        let error = depth.check(&pass, &low, &crate::stock::NEVER).unwrap_err();
        let refusal = ReachRefusal::parse(&error).unwrap();
        assert_eq!(refusal.limit, ReachLimit::Shank);
        assert_eq!(refusal.top_z_mm, 45.);
        assert!((refusal.z_mm - 10.044).abs() < 1e-9, "{refusal:?}");
    }

    #[test]
    fn a_holder_beside_a_wall_cut_by_earlier_sweeps_is_proven_by_them() {
        // #554 (d28): earlier flat passes (6 mm cutter at Z5, lines along Y
        // every 2 mm up to X30) cut the stock to a wall at X33, which stands
        // to the stock top Z40. A finishing pass along Y at Z5 whose holder
        // (R10 from 12 mm above the tip) reaches X32.8 passes 0.2 mm from
        // the wall. The cells the cut's edge crosses keep the top, so whole
        // cells refused it; the committed sweeps prove it clear.
        // A fresh stock: one rebuilt from a snapshot carries no proof by
        // committed sweeps.
        let mut block = Stock::new(StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0.; 3],
            max_mm: [60., 40., 40.],
            cell_size_mm: 1.,
            max_cells: 1 << 22,
        })
        .unwrap();
        let rougher = tool("rougher", 3., 50., 60., 17.5).prepare().unwrap();
        let mut x = -5.;
        let mut id = 1;
        while x <= 30. {
            let mut m = cut("rougher", [x, -5., 5.], [x, 45., 5.]);
            m.id = id;
            m.operation = "rough".into();
            let delta = block
                .preview_sweep(
                    &rougher,
                    &m,
                    1.,
                    SweepOptions::default(),
                    &crate::stock::NEVER,
                )
                .unwrap();
            block.apply_delta(&delta).unwrap();
            x += 2.5;
            id += 1;
        }
        let t = tool("em6", 3., 6., 12., 10.);
        let depth = MoveDepth::new("finish", &t, 1e-5).unwrap();
        let beside = cut("em6", [22.8, 2., 5.], [22.8, 38., 5.]);
        depth.check(&beside, &block, &crate::stock::NEVER).unwrap();
        // 0.2 mm into the wall: refused at the wall, by the holder.
        let into = cut("em6", [23.2, 2., 5.], [23.2, 38., 5.]);
        let error = depth
            .check(&into, &block, &crate::stock::NEVER)
            .unwrap_err();
        let refusal = ReachRefusal::parse(&error).unwrap();
        assert_eq!(refusal.limit, ReachLimit::Holder);
        assert_eq!(refusal.top_z_mm, 40.);
        assert!(
            error.contains("within X33.000..34.000") || error.contains("within X32.000..33.000"),
            "{error}"
        );
    }

    #[test]
    fn a_pass_taking_the_allowance_at_full_depth_is_refused_though_nothing_rubs() {
        // #727: flat passes cut the stock to a wall at X33, Z5 to Z40. A
        // finishing pass 0.3 mm into it, its flutes 6 mm long under a shank
        // 0.5 mm slimmer a side: the shank clears the wall by 0.2 mm, and
        // the flutes would cut a groove at its foot and leave the rest of
        // the allowance hanging over it. An operation that cuts down in
        // levels is refused, naming the flutes and the place.
        let mut block = Stock::new(StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0.; 3],
            max_mm: [60., 40., 40.],
            cell_size_mm: 1.,
            max_cells: 1 << 22,
        })
        .unwrap();
        let rougher = tool("rougher", 3., 50., 60., 17.5).prepare().unwrap();
        for i in 0..15 {
            let x = -5. + 2.5 * i as f64;
            let mut m = cut("rougher", [x, -5., 5.], [x, 45., 5.]);
            m.id = i + 1;
            m.operation = "rough".into();
            let delta = block
                .preview_sweep(
                    &rougher,
                    &m,
                    1.,
                    SweepOptions::default(),
                    &crate::stock::NEVER,
                )
                .unwrap();
            block.apply_delta(&delta).unwrap();
        }
        let mut slim = tool("em6", 3., 6., 12., 2.5);
        slim.cutter.shank_diameter_mm = 5.;
        let into = cut("em6", [30.3, 2., 5.], [30.3, 38., 5.]);
        MoveDepth::new("finish", &slim, 1e-5)
            .unwrap()
            .check(&into, &block, &crate::stock::NEVER)
            .unwrap();
        let levels = MoveDepth::for_levels("finish", &slim, 1e-5).unwrap();
        let error = levels
            .check(&into, &block, &crate::stock::NEVER)
            .unwrap_err();
        let refusal = ReachRefusal::parse(&error).unwrap();
        assert_eq!(refusal.limit, ReachLimit::CuttingLength);
        assert_eq!((refusal.top_z_mm, refusal.z_mm), (40., 5.));
        assert_eq!(refusal.depth_available_mm, 6.);
        assert!(
            error.contains("flutes") && error.contains("a smaller stepdown_mm"),
            "{error}"
        );
        assert!(
            error.contains("within X33.000..34.000") || error.contains("within X32.000..33.000"),
            "{error}"
        );
        // Along the wall as it is, they clear it.
        let beside = cut("em6", [29.9, 2., 5.], [29.9, 38., 5.]);
        levels.check(&beside, &block, &crate::stock::NEVER).unwrap();
        // A shank as wide as the cutter starts where the flutes end: it is
        // the one named.
        let full = tool("em6", 3., 6., 12., 3.);
        let error = MoveDepth::for_levels("finish", &full, 1e-5)
            .unwrap()
            .check(&into, &block, &crate::stock::NEVER)
            .unwrap_err();
        assert_eq!(
            ReachRefusal::parse(&error).unwrap().limit,
            ReachLimit::Shank
        );
    }

    #[test]
    fn a_move_not_admitted_stays_the_next_one() {
        let block = stock([80., 80., 30.], 0.5, |_| 30.);
        let t = tool("ball6s", 3., 12., 40., 17.5);
        let gate =
            |top: f64| DepthGate::deeper_than_the_flutes("wl", &t, [top, 18.], 0., 1e-5).unwrap();
        // Within the flutes there is nothing to ask.
        assert!(gate(30.).is_none());
        let mut gate = gate(30.5);
        let never = &crate::stock::NEVER;
        assert!(DepthGate::held(&mut gate, &block).unwrap().is_none());
        let into = cut("ball6s", [80.405, -4.495, 17.99], [80.195, -2.990, 17.99]);
        DepthGate::admit(&mut gate, Some(into.clone()), &block, never).unwrap_err();
        // It is held for the same stock alone, and refused again.
        let other = stock([80., 80., 30.], 0.5, |_| 30.);
        assert!(
            DepthGate::held(&mut gate, &other)
                .unwrap_err()
                .contains("the stock changed")
        );
        let held = DepthGate::held(&mut gate, &block).unwrap().unwrap();
        assert_eq!(held.curve.end(), into.curve.end());
        DepthGate::admit(&mut gate, Some(held), &block, never).unwrap_err();
        // Without a gate a move is handed out as it is.
        assert!(
            DepthGate::admit(&mut None, Some(into), &block, never)
                .unwrap()
                .is_some()
        );
    }

    #[test]
    fn refusal_round_trips_through_wrapped_error_text() {
        let r = ReachRefusal::cutting_length("pocket-1", "em6", 8., 4., 3.);
        let text = format!(
            "invalid pocket parameters: {}",
            r.error("pocket depth 4 exceeds")
        );
        assert!(text.starts_with("invalid pocket parameters: pocket depth 4 exceeds\n"));
        let parsed = ReachRefusal::parse(&text).unwrap();
        assert_eq!(parsed, r);
        assert_eq!(parsed.depth_needed_mm, 4.);
        // Text appended after the JSON does not hide it.
        assert_eq!(ReachRefusal::parse(&format!("{text}; then more")), Some(r));
        assert_eq!(ReachRefusal::parse("pocket depth 4 exceeds"), None);
        let bad = ReachRefusal::cutting_length("p", "t", f64::NAN, 0., 1.);
        assert_eq!(bad.error("plain"), "plain");
    }
}
