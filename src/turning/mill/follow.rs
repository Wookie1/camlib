//! A mill-turn run as it is made: the moves and the stock each one takes, for
//! a stream (`crate::regeneration::run_mill_turn`) that an application plays
//! back, cancels and saves like any other run's.
//!
//! The stream is a tri-dexel run in the part's own coordinates
//! ([`MillTurnJob::manifest`]). The bar is its stock from the first move, so
//! turning takes from the same rays milling does. A live tool's move with C
//! is told as the law it is, every joint linear, C first; a turning tool is
//! shown where the lathe has it with C at zero, since the work turns.
use super::{MillTurnEvent, MillTurnJob, Station};
use crate::{
    dexel::{DexelGrid, DexelStock, DexelStockSpec, Ray, RayChange, Spans, normalize, subtract},
    kinematics::PreparedKinematics,
    motion::{Curve, Event, Motion, Vec3, WorkFrame},
    stock::CancelSignal,
    stream::{RunIdentity, RunStockSpec, StreamManifest},
    tool::ToolAssembly,
    turning::{
        ops::{hull, proxy, tool_geometry},
        stock::TurnStock,
    },
};
use std::{f64::consts::PI, sync::Arc};

/// Numeric safety: a parked tool's place on the part went through a turn of C.
const PARKED: f64 = 1e-6;
/// An arc is shown in steps no longer than this: fine enough to the eye.
const SHOWN_STEP: f64 = PI / 32.;

/// Whoever is told of a run while it is planned.
pub(crate) trait Follower {
    fn begin(&mut self, operation: &str, index: usize) -> Result<(), String>;
    /// Something other than a move, before the move that comes next.
    fn event(&mut self, event: Event) -> Result<(), String>;
    /// A move in the part's coordinates and every ray it changed.
    fn motion(&mut self, motion: Motion, changes: Vec<RayChange>) -> Result<(), String>;
    fn end(&mut self, report: serde_json::Value) -> Result<(), String>;
}

/// An event of the program as other runs tell it. The live spindle is the
/// spindle while a live tool is mounted. None: a move, which is told as one,
/// or a change of the control's own mode, which a run shows by its moves.
pub(super) fn shown_event(event: &MillTurnEvent) -> Option<Event> {
    match event {
        MillTurnEvent::Program {
            event: Event::Motion { .. },
        }
        | MillTurnEvent::Block { .. }
        | MillTurnEvent::Travel { .. }
        | MillTurnEvent::SpindleMode { .. }
        | MillTurnEvent::Interpolation { .. } => None,
        MillTurnEvent::Program { event } => Some(event.clone()),
        MillTurnEvent::LiveSpindle { rpm, direction, .. } => Some(Event::Spindle {
            rpm: *rpm,
            direction: *direction,
        }),
        MillTurnEvent::Clamp { on } => Some(Event::RotaryClamp {
            joint: "C".into(),
            on: *on,
        }),
    }
}

impl MillTurnJob {
    /// The tri-dexel box milling works in, which is the bar's.
    pub fn dexel_spec(&self) -> DexelStockSpec {
        self.turning
            .stock
            .dexel_spec(self.cell_size_mm, self.max_rays, self.max_intervals)
    }
    /// The bar as rays: what a streamed run starts from.
    pub(crate) fn starting_stock(&self, cancel: &impl CancelSignal) -> Result<DexelStock, String> {
        TurnStock::new(self.turning.stock.clone())?.to_dexel(
            self.cell_size_mm,
            self.max_rays,
            self.max_intervals,
            cancel,
        )
    }
    pub(crate) fn turns_with(&self, tool: &str) -> bool {
        self.turning.tools.iter().any(|t| t.tool.id == tool)
    }
    /// The lathe as a live tool's moves are told on it.
    pub(crate) fn tool_kinematics(&self, tool: &str) -> Result<PreparedKinematics, String> {
        let station: Station = self
            .live_tools
            .iter()
            .find(|t| t.tool.id == tool)
            .map(|t| t.station)
            .ok_or_else(|| format!("{tool:?} is not one of the job's live tools"))?;
        self.machine.kinematics(station).prepare()
    }
    /// Whether a tool whose tip is at `tip` of the part stands where the job
    /// parks its tools, however C is turned.
    pub(crate) fn parked(&self, tip: Vec3) -> bool {
        let r = metallic::hypot(tip[0], tip[1]);
        [self.turning.initial_position_mm, self.change_position()]
            .iter()
            .any(|p| (r - p[0].abs()).abs() <= PARKED && (tip[2] - p[1]).abs() <= PARKED)
    }
    /// The tools of a stream: the turning ones as every lathe run names them,
    /// then the live ones.
    fn stream_tools(&self) -> Vec<ToolAssembly> {
        self.turning
            .tools
            .iter()
            .map(|t| proxy(&t.tool))
            .chain(self.live_tools.iter().map(|t| t.tool.clone()))
            .collect()
    }

    /// The manifest of a stream that plans this job.
    pub fn manifest(&self, run: RunIdentity) -> Result<StreamManifest, String> {
        self.validate()?;
        let stock = self.dexel_spec();
        let [r, z] = self.turning.initial_position_mm;
        let manifest = StreamManifest {
            version: 1,
            run,
            initial_stock: None,
            tools: self.stream_tools(),
            initial_position_mm: [r, 0., z],
            sweep: self.sweep,
            operations: vec![],
            verification: None,
            tool_change: None,
            rapid_retracts: false,
            turning: None,
            end_position: None,
            indexed: Some(crate::indexed::IndexedSetup {
                frame: WorkFrame::identity(),
                view: stock.view_spec()?,
                stock_before: None,
                machine: None,
                next: None,
                start_axis: None,
                mill_turn: Some(Arc::new(self.clone())),
            }),
            stock: RunStockSpec::Dexel(stock),
        };
        manifest.validate()?;
        Ok(manifest)
    }
    /// A manifest that names this job says of the run what the job does.
    pub(crate) fn check_manifest(&self, manifest: &StreamManifest) -> Result<(), String> {
        self.validate()?;
        let [r, z] = self.turning.initial_position_mm;
        let sweep = |s: &crate::stock::SweepOptions| serde_json::to_value(s).ok();
        let wrong = [
            (
                manifest.version != 1
                    || !manifest.operations.is_empty()
                    || manifest.turning.is_some()
                    || manifest.verification.is_some()
                    || manifest.tool_change.is_some()
                    || manifest.end_position.is_some(),
                "operations, checks and positions of its own",
            ),
            (
                manifest.stock.dexel() != Some(&self.dexel_spec()),
                "another stock",
            ),
            (manifest.tools != self.stream_tools(), "other tools"),
            (
                manifest.initial_position_mm != [r, 0., z],
                "another start position",
            ),
            (
                sweep(&manifest.sweep) != sweep(&self.sweep),
                "other sweep options",
            ),
        ];
        match wrong.iter().find(|(wrong, _)| *wrong) {
            Some((_, what)) => Err(format!(
                "the manifest of a mill-turn run states {what} than its job: make it with MillTurnJob::manifest"
            )),
            None => Ok(()),
        }
    }

    /// The part of a turning move's `changes` that its insert has reached
    /// after `fraction` of `motion`, for a display between two moves: each
    /// ray's loss inside the region the insert has swept so far. The move's
    /// whole change is what its own kernel proved.
    pub(crate) fn turned_so_far(
        &self,
        stock: &DexelStock,
        motion: &Motion,
        changes: &[RayChange],
        fraction: f64,
    ) -> Result<Vec<RayChange>, String> {
        if !(0. ..=1.).contains(&fraction) {
            return Err("partial move fraction must be in [0, 1]".into());
        }
        if fraction == 1. {
            return Ok(changes.to_vec());
        }
        let tool = self
            .turning
            .tools
            .iter()
            .find(|t| t.tool.id == motion.tool)
            .ok_or("partial tool missing")?;
        let geometry = tool_geometry(&tool.tool, self.turning.controlled_point)?;
        let curve = motion.curve.prepare(self.sweep.tolerance_mm)?;
        let steps = match motion.curve {
            Curve::Line { .. } => 1,
            Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. } => {
                ((sweep_rad * fraction).abs() / SHOWN_STEP).ceil().max(1.) as usize
            }
        };
        let places = (0..=steps)
            .map(|k| curve.position(fraction * k as f64 / steps as f64))
            .collect::<Result<Vec<_>, _>>()?;
        // (z, r), from where the insert is to where it goes next.
        let mut swept = vec![];
        for piece in &geometry.insert_body {
            let at = |p: &Vec3| -> Vec<[f64; 2]> {
                piece
                    .iter()
                    .map(|v| {
                        [
                            v[0] - geometry.tip[0] + p[2],
                            v[1] - geometry.tip[1] + p[0],
                        ]
                    })
                    .collect()
            };
            for pair in places.windows(2) {
                swept.push(hull([at(&pair[0]), at(&pair[1])].concat()));
            }
        }
        let cells = stock.grid().cells;
        let middle =
            |w: usize, i: usize| (stock.cell_bound(w, i) + stock.cell_bound(w, i + 1)) / 2.;
        let mut out = vec![];
        for change in changes {
            let axis = usize::from(change.axis);
            let [u, v] = DexelGrid::cross(axis);
            let index = change.index as usize;
            let mut p = [0.; 3];
            p[u] = middle(u, index % cells[u]);
            p[v] = middle(v, index / cells[u]);
            let mut gone = vec![];
            for region in &swept {
                if axis == 2 {
                    gone.extend(across(region, 1, metallic::hypot(p[0], p[1])));
                } else if let Some([near, far]) = across(region, 0, p[2]) {
                    // Two spans, one on either side of the spindle's axis.
                    let beside = p[1 - axis];
                    let half = |r: f64| (r * r - beside * beside).max(0.).sqrt();
                    let (near, far) = (half(near.max(0.)), half(far.max(0.)));
                    gone.extend([[-far, -near], [near, far]]);
                }
            }
            let gone = normalize(gone);
            let left = |before: &Spans, after: &Spans| {
                let mut spans = subtract(before.as_slice(), &gone);
                spans.extend_from_slice(after.as_slice());
                Spans::from_vec(normalize(spans))
            };
            let after = Ray {
                possible: left(&change.before.possible, &change.after.possible),
                certain: left(&change.before.certain, &change.after.certain),
            };
            if after != change.before {
                out.push(RayChange {
                    axis: change.axis,
                    index: change.index,
                    before: change.before.clone(),
                    after,
                });
            }
        }
        Ok(out)
    }
}

/// The span of a convex polygon where its coordinate `k` is `value`, along
/// its other coordinate.
fn across(polygon: &[[f64; 2]], k: usize, value: f64) -> Option<[f64; 2]> {
    let mut span: Option<[f64; 2]> = None;
    for (i, p) in polygon.iter().enumerate() {
        let q = polygon[(i + 1) % polygon.len()];
        let (a, b) = (p[k] - value, q[k] - value);
        if a * b > 0. {
            continue;
        }
        let other = 1 - k;
        let ends = if a == b {
            [p[other], q[other]]
        } else {
            [p[other] + a / (a - b) * (q[other] - p[other]); 2]
        };
        for x in ends {
            span = Some(span.map_or([x, x], |s| [s[0].min(x), s[1].max(x)]));
        }
    }
    span
}
