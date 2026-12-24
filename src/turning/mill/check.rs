//! What every event of a mill-turn program is held to, planned or read back:
//! the machine's modes, its travel, the tool clear of the chuck, the tailstock
//! and the stock, the declared machine's bodies clear of each other, and the
//! stock itself, cut move by move.
use super::{
    FRAC_PI_2, Interpolation, MillBlock, MillTurnEvent, MillTurnJob, PI, SAME, SpindleMode,
    Station, TAU, chords, clear, distance, flat_circle, nearest_to_axis, nearest_turn,
    off_diameter, quarter_exact, straight, turned_curve,
};
use crate::{
    dexel::{DexelStock, Extent, RayChange},
    indexed::Bored,
    kinematics::{Joints, PoseMove, PreparedKinematics},
    machine::{Lathe, LathePath, LatheStock, LatheTool, WorkSpindle},
    motion::{
        AxisLaw, Curve, Event, MIN_LINE_MM, Motion, MoveKind, PreparedCurve, Vec3, WorkFrame,
    },
    rotary::RotaryAxis,
    stock::CancelSignal,
    surface::oblique::{ObliqueSurface, PoseClearance},
    tool::PreparedAssembly,
    turning::{
        ops::{TurnDelta, TurnOperation, TurnReplay, TurningJob, hull, tool_geometry},
        stock::TurnStock,
    },
};

/// Numeric safety: how far the end of one block and the start of the next,
/// or a block's joints and its stated tip, may differ (mm, and rad).
const JOINED: f64 = 1e-6;
/// How often a move is halved to show it clear of a body.
const HALVED: u32 = 10;
/// The most C turns (rad) over a piece of a path in the control's polar mode,
/// whose X and C are then taken as anywhere between their ends.
const POLAR_PIECE: f64 = PI / 12.;

struct Live {
    station: Station,
    tool: PreparedAssembly,
    pieces: Vec<clear::Piece>,
    /// The widest any part of it is.
    reach: f64,
}
/// A lathe tool as it stands about its controlled point: convex pieces,
/// (z, r) from it.
struct Fixed {
    id: String,
    pieces: Vec<Vec<[f64; 2]>>,
}
/// A stretch of a milling move over the work.
struct Stretch {
    /// In the coordinates of `frame`, or (`plain`) the part's.
    motion: Motion,
    frame: WorkFrame,
    pose: PoseMove,
    /// Three-axis work along the part's Z.
    plain: bool,
    /// The same move as a stream tells it, in the part's coordinates.
    shown: Motion,
}

pub(super) struct Checker<'a, C: CancelSignal> {
    job: &'a MillTurnJob,
    cancel: &'a C,
    radial: PreparedKinematics,
    axial: PreparedKinematics,
    live_tools: Vec<Live>,
    lathe_tools: Vec<Fixed>,
    bodies: Vec<clear::Body>,
    surface: Option<ObliqueSurface>,

    turned: TurnStock,
    milled: Option<DexelStock>,
    /// The turned body's largest radius and its front, for quick answers.
    extent: [f64; 2],

    mode: SpindleMode,
    interpolation: Interpolation,
    clamped: bool,
    live_rpm: f64,
    spindle: bool,
    c: f64,
    c_known: bool,
    /// The tip: the lathe's X, Y and Z, or in the polar mode the face's.
    tip: Vec3,
    tool: Option<String>,
    last_id: u64,
    last_turn: Option<Motion>,
    /// The live spindle stands at an angle, for a shift off the wall.
    oriented: bool,
    /// What the mounted live tool's cuts along itself have emptied, with C
    /// where it is.
    bored: Bored,

    /// The declared machine, and how many moves it was asked about.
    lathe: Option<Lathe>,
    asked: u64,

    /// Someone follows the run: every move is told with the rays it changed.
    showing: bool,
    shown: Vec<(Motion, Vec<RayChange>)>,
    /// The tool and place the last of them ended with, and its number.
    shown_at: Option<(String, Vec3)>,
    shown_id: u64,

    /// The job's runs of turning, the one a replay is in, and its state.
    runs: Vec<Vec<TurnOperation>>,
    run: usize,
    replay: Option<TurnReplay>,
}

/// The part's frame turned by `angle` about the spindle.
pub(super) fn turned_frame(angle: f64) -> WorkFrame {
    let (s, c) = quarter_exact(angle);
    WorkFrame {
        origin_mm: [0.; 3],
        x: [c, s, 0.],
        y: [-s, c, 0.],
        z: [0., 0., 1.],
    }
}

fn extent_of(stock: &TurnStock) -> [f64; 2] {
    let tops = stock.outer_top();
    [
        tops.iter().map(|p| p[2]).fold(0., f64::max),
        tops.iter()
            .rev()
            .find(|p| p[2] > 0.)
            .map_or(f64::NEG_INFINITY, |p| p[1]),
    ]
}

impl<'a, C: CancelSignal> Checker<'a, C> {
    pub(super) fn new(job: &'a MillTurnJob, cancel: &'a C, showing: bool) -> Result<Self, String> {
        let turned = TurnStock::new(job.turning.stock.clone())?;
        let [r, z] = job.turning.initial_position_mm;
        let mut live_tools = vec![];
        for t in &job.live_tools {
            let tool = t.tool.prepare()?;
            let pieces = clear::pieces(&tool);
            live_tools.push(Live {
                station: t.station,
                reach: pieces.iter().map(|p| p.r).fold(0., f64::max),
                pieces,
                tool,
            });
        }
        let mut lathe_tools = vec![];
        for t in &job.turning.tools {
            let geometry = tool_geometry(&t.tool, job.turning.controlled_point)?;
            // From the nose centre to the controlled point.
            let tip = geometry.tip;
            lathe_tools.push(Fixed {
                id: t.tool.id.clone(),
                pieces: geometry
                    .insert_body
                    .iter()
                    .chain(&geometry.holder_body)
                    .map(|piece| {
                        piece
                            .iter()
                            .map(|p| [p[0] - tip[0], p[1] - tip[1]])
                            .collect()
                    })
                    .collect(),
            });
        }
        let lathe = match &job.crash_model {
            None => None,
            Some(declared) => {
                let turning = job.turning.tools.iter().map(|t| {
                    let tool = LatheTool::Turning {
                        tool: &t.tool,
                        controlled_point: job.turning.controlled_point,
                    };
                    (t.offset, tool)
                });
                let live = job.live_tools.iter().zip(&live_tools).map(|(t, prepared)| {
                    let tool = LatheTool::Live {
                        tool: &prepared.tool,
                        axis: job.machine.kinematics(t.station).tool_axis,
                    };
                    (t.offset, tool)
                });
                let tools: Vec<_> = turning.chain(live).collect();
                Some(Lathe::new(
                    &declared.model,
                    declared.turret.as_ref(),
                    &job.machine.kinematics(Station::Radial).joints[0],
                    job.machine.independent_rapids,
                    &tools,
                    cancel,
                )?)
            }
        };
        let mut check = Self {
            radial: job.machine.kinematics(Station::Radial).prepare()?,
            axial: job.machine.kinematics(Station::Axial).prepare()?,
            live_tools,
            lathe_tools,
            bodies: clear::bodies(&job.machine, job.turning.chuck_z_mm),
            surface: job
                .part
                .as_ref()
                .map(|p| ObliqueSurface::new(&p.surface, cancel))
                .transpose()?,
            extent: extent_of(&turned),
            turned,
            milled: None,
            mode: SpindleMode::Turning,
            interpolation: Interpolation::Joints,
            clamped: false,
            live_rpm: 0.,
            spindle: false,
            c: 0.,
            c_known: false,
            tip: [r, 0., z],
            tool: None,
            last_id: 0,
            last_turn: None,
            oriented: false,
            bored: Bored::default(),
            lathe,
            asked: 0,
            showing,
            shown: vec![],
            shown_at: None,
            shown_id: 0,
            runs: job.turning_runs(),
            run: 0,
            replay: None,
            job,
            cancel,
        };
        if showing {
            // A stream has one stock from its first move.
            check.milled_stock()?;
        }
        Ok(check)
    }

    pub(super) fn mode(&self) -> SpindleMode {
        self.mode
    }
    pub(super) fn interpolation(&self) -> Interpolation {
        self.interpolation
    }
    pub(super) fn clamped(&self) -> bool {
        self.clamped
    }
    pub(super) fn c(&self) -> f64 {
        self.c
    }
    pub(super) fn c_known(&self) -> bool {
        self.c_known
    }
    pub(super) fn tip(&self) -> Vec3 {
        self.tip
    }
    pub(super) fn tool(&self) -> Option<&str> {
        self.tool.as_deref()
    }
    pub(super) fn turned(&self) -> &TurnStock {
        &self.turned
    }
    pub(super) fn stock(&self) -> Option<&DexelStock> {
        self.milled.as_ref()
    }
    pub(super) fn into_stock(self) -> (TurnStock, Option<DexelStock>) {
        (self.turned, self.milled)
    }
    pub(super) fn kinematics(&self, station: Station) -> &PreparedKinematics {
        match station {
            Station::Radial => &self.radial,
            Station::Axial => &self.axial,
        }
    }

    /// The stock milling works on, made from the turned body the first time.
    pub(super) fn milled_stock(&mut self) -> Result<(), String> {
        if self.milled.is_none() {
            let mut stock = self.turned.to_dexel(
                self.job.cell_size_mm,
                self.job.max_rays,
                self.job.max_intervals,
                self.cancel,
            )?;
            // Every turn of the work is about the spindle.
            let spindle = RotaryAxis {
                point_mm: [0.; 3],
                direction: [0., 0., 1.],
                zero: [1., 0., 0.],
            };
            let mut body = Extent {
                outer_mm: 0.,
                along_mm: [f64::INFINITY, f64::NEG_INFINITY],
            };
            for [z0, z1, r] in self.turned.outer_top() {
                if r > 0. {
                    body.outer_mm = body.outer_mm.max(r);
                    let [low, high] = body.along_mm;
                    body.along_mm = [low.min(z0), high.max(z1)];
                }
            }
            stock.turns_about(spindle.prepare()?, self.job.tolerance_mm, Some(body));
            self.milled = Some(stock);
        }
        Ok(())
    }

    /// An operation begins with its live tool at `station` and C where it is:
    /// what earlier ones emptied that stood the same way is known to it (#739).
    pub(super) fn look_along(&mut self, station: Station) -> Result<(), String> {
        let frame = self.held_frame(station);
        match &mut self.milled {
            Some(stock) => stock.begin_in(&frame),
            None => Ok(()),
        }
    }

    /// A run of turning begins, on the body it was given.
    pub(super) fn begin_run(&mut self, job: &TurningJob) -> Result<(), String> {
        self.turned = TurnStock::new(job.stock.clone())?;
        Ok(())
    }
    /// One turning move's cut on the turned body, and where the run is shown
    /// on the rays it reached.
    pub(super) fn turned_by(&mut self, motion: &Motion, delta: &TurnDelta) -> Result<(), String> {
        let mut changes = vec![];
        let rings = || delta.rings.iter().chain(&delta.nose_rings);
        if !delta.changes.is_empty() || rings().next().is_some() {
            self.turned
                .apply_with_nose(&delta.changes, &delta.rings, &delta.nose_rings)?;
            self.extent = extent_of(&self.turned);
            if self.showing {
                // The length and the radii the move changed anything at.
                let mut reach = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
                let mut take = |z: [f64; 2], r: [f64; 2]| {
                    for (of, by) in reach.iter_mut().zip([z, r]) {
                        *of = [of[0].min(by[0]), of[1].max(by[1])];
                    }
                };
                for c in &delta.changes {
                    let (a, b) = (c.before, c.after);
                    let z = self.turned.bin(c.index);
                    if a.outer != b.outer {
                        take(z, [b.outer.lower_mm, a.outer.upper_mm]);
                    }
                    if a.inner != b.inner {
                        take(z, [a.inner.lower_mm, b.inner.upper_mm]);
                    }
                }
                for r in rings() {
                    take([r[0], r[1]], [r[2], r[3]]);
                }
                let stock = self
                    .milled
                    .as_mut()
                    .ok_or("internal error: no stock to show")?;
                changes = self
                    .turned
                    .turned_rays_in(stock, Some(reach), self.cancel)?;
                if !changes.is_empty() {
                    stock.apply_changes(motion, 1., &changes)?;
                }
            }
        }
        self.show(motion.clone(), changes)
    }
    /// The run of turning is over: what it turned away is gone from the
    /// milled stock too.
    pub(super) fn end_run(&mut self) -> Result<(), String> {
        if self.showing {
            return Ok(());
        }
        if let Some(milled) = &mut self.milled {
            let changes = self.turned.turned_rays(milled, self.cancel)?;
            if !changes.is_empty() {
                let motion = self
                    .last_turn
                    .as_ref()
                    .ok_or("internal error: turning changed the stock without a move")?;
                milled.apply_changes(motion, 1., &changes)?;
            }
        }
        Ok(())
    }

    /// Close the run of turning a replay is in.
    fn settle(&mut self) -> Result<(), String> {
        if self.replay.take().is_some() {
            self.run += 1;
            self.end_run()?;
        }
        Ok(())
    }

    /// The moves made since the last call and the rays each changed.
    pub(super) fn take_shown(&mut self) -> Vec<(Motion, Vec<RayChange>)> {
        std::mem::take(&mut self.shown)
    }
    /// A move for whoever follows the run, beginning to the last digit where
    /// the one before it ended.
    fn show(&mut self, mut motion: Motion, changes: Vec<RayChange>) -> Result<(), String> {
        if !self.showing {
            return Ok(());
        }
        if motion.feed_mm_min.is_none() && !motion.kind.is_rapid() {
            // C turning the work under a tool that stands on its axis.
            motion.kind = MoveKind::Rapid;
        }
        if let Some((tool, at)) = &self.shown_at
            && *tool == motion.tool
            && motion.curve.start() != *at
        {
            match &mut motion.curve {
                Curve::Line { start, .. } if distance(*start, *at) <= JOINED => *start = *at,
                _ => {
                    return Err("internal error: a move is not shown from where the tool is".into());
                }
            }
        }
        let still = match motion.curve {
            Curve::Line { start, end } => distance(start, end) < MIN_LINE_MM,
            _ => false,
        };
        let held = match motion.axis {
            AxisLaw::Joints { from_rad, to_rad } => from_rad == to_rad,
            _ => true,
        };
        if still && held && changes.is_empty() {
            return Ok(());
        }
        self.shown_id += 1;
        motion.id = self.shown_id;
        self.shown_at = Some((motion.tool.clone(), motion.curve.end()));
        self.shown.push((motion, changes));
        Ok(())
    }

    /// At a place where tools are parked, up to what the words were rounded
    /// by.
    fn at_home(&self, what: &str) -> Result<(), String> {
        let places = [
            self.job.change_position(),
            self.job.turning.initial_position_mm,
        ];
        let off = places
            .iter()
            .map(|[r, z]| distance(self.tip, [*r, 0., *z]))
            .fold(f64::INFINITY, f64::min);
        if off > self.job.tolerance_mm + JOINED {
            let [r, z] = places[0];
            return Err(format!(
                "{what} with the tool at X {:.3} (radius), Y {:.3}, Z {:.3}: it must be parked at the tool change position (radius {r}, z {z}) or the start position first",
                self.tip[0], self.tip[1], self.tip[2]
            ));
        }
        Ok(())
    }

    /// Check one event and take it in. `replay`: turning moves are replayed
    /// by the lathe's own kernel; the planner's have been.
    pub(super) fn event(&mut self, event: &MillTurnEvent, replay: bool) -> Result<(), String> {
        if self.cancel.is_cancelled() {
            return Err("mill-turn run cancelled; no result".into());
        }
        match event {
            MillTurnEvent::Program { event } => self.program(event, replay),
            MillTurnEvent::Travel { motion } => self
                .travel(motion)
                .map_err(|e| format!("{} (move {}): {e}", motion.operation, motion.id)),
            MillTurnEvent::SpindleMode { mode } => {
                if *mode == self.mode {
                    return Err("the spindle is already in the mode asked for".into());
                }
                if self.spindle || self.live_rpm != 0. {
                    return Err(
                        "stop the main and the live spindle before the spindle changes to or from the C axis"
                            .into(),
                    );
                }
                if self.clamped || self.interpolation != Interpolation::Joints {
                    return Err(
                        "release the spindle and leave the polar or cylindrical mode before the spindle changes to or from the C axis"
                            .into(),
                    );
                }
                self.at_home("the spindle changes to or from the C axis")?;
                self.settle()?;
                self.mode = *mode;
                // Where the spindle stopped is not known: C is what the
                // first index makes it.
                (self.c, self.c_known) = (0., false);
                Ok(())
            }
            MillTurnEvent::LiveSpindle { rpm, .. } => {
                if !(rpm.is_finite() && *rpm >= 0.) {
                    return Err(format!(
                        "live spindle speed {rpm} must be finite, not negative"
                    ));
                }
                if self.mode != SpindleMode::CAxis {
                    return Err("a live tool runs with the spindle as the C axis".into());
                }
                if *rpm > 0. && self.live().is_none() {
                    return Err("select a live tool before its spindle starts".into());
                }
                self.live_rpm = *rpm;
                self.oriented = false;
                Ok(())
            }
            MillTurnEvent::Clamp { on } => {
                if !self.job.machine.c.clamped {
                    return Err(
                        "this lathe declares no spindle brake for the program to work".into(),
                    );
                }
                if self.mode != SpindleMode::CAxis
                    || (*on && self.interpolation != Interpolation::Joints)
                {
                    return Err(
                        "the spindle is clamped at an angle of the C axis, outside the polar and cylindrical modes"
                            .into(),
                    );
                }
                self.clamped = *on;
                Ok(())
            }
            MillTurnEvent::Interpolation { interpolation } => self.interpolate(*interpolation),
            MillTurnEvent::Block { block } => self
                .block(block)
                .map_err(|e| format!("{} (block {}): {e}", block.operation, block.id)),
        }
    }

    fn live(&self) -> Option<usize> {
        let id = self.tool.as_deref()?;
        self.job.live_tools.iter().position(|t| t.tool.id == id)
    }

    fn interpolate(&mut self, to: Interpolation) -> Result<(), String> {
        if to == self.interpolation {
            return Err("the control is already in the interpolation mode asked for".into());
        }
        let station = self
            .live()
            .map(|k| self.live_tools[k].station)
            .ok_or("a polar or cylindrical mode needs a live tool")?;
        if to == Interpolation::Joints {
            if self.interpolation == Interpolation::Polar {
                if self.tip[1].abs() > JOINED || self.tip[0] <= 0. {
                    return Err(format!(
                        "the polar mode ends at Y {:.4}: it must end on its own X axis, where C is back at zero",
                        self.tip[1]
                    ));
                }
                self.tip[1] = 0.;
            }
        } else {
            if self.interpolation != Interpolation::Joints {
                return Err("leave one mode of the control before entering another".into());
            }
            let (declared, needs, name) = match to {
                Interpolation::Polar => (self.job.machine.polar.is_some(), Station::Axial, "polar"),
                _ => (
                    self.job.machine.cylindrical.is_some(),
                    Station::Radial,
                    "cylindrical",
                ),
            };
            if !declared {
                return Err(format!("this lathe declares no {name} mode"));
            }
            if station != needs || self.mode != SpindleMode::CAxis || self.clamped {
                return Err(format!(
                    "the {name} mode needs the C axis free and {} live tool",
                    if needs == Station::Axial {
                        "an axial"
                    } else {
                        "a radial"
                    }
                ));
            }
            let zero = (self.c - TAU * (self.c / TAU).round()).abs();
            if !self.c_known || zero > JOINED || self.tip[1].abs() > JOINED || self.tip[0] <= 0. {
                return Err(format!(
                    "the {name} mode must begin with C at zero and the tool on the centre line, not at C {:.4}°, Y {:.4}",
                    self.c.to_degrees(),
                    self.tip[1]
                ));
            }
        }
        self.interpolation = to;
        Ok(())
    }

    fn program(&mut self, event: &Event, replay: bool) -> Result<(), String> {
        match event {
            Event::Motion { motion } => self
                .turning(motion, replay)
                .map_err(|e| format!("{} (move {}): {e}", motion.operation, motion.id)),
            Event::ToolChange {
                tool,
                position_after_mm,
                ..
            } => {
                if self.spindle || self.live_rpm != 0. {
                    return Err(format!("tool change to {tool:?}: stop the spindles first"));
                }
                if self.interpolation != Interpolation::Joints {
                    return Err(format!(
                        "tool change to {tool:?}: leave the polar or cylindrical mode first"
                    ));
                }
                self.at_home(&format!("tool change to {tool:?}"))?;
                let turning = self.job.turning.tools.iter().any(|t| t.tool.id == *tool);
                let live = self.job.live_tools.iter().any(|t| t.tool.id == *tool);
                if !(turning && self.mode == SpindleMode::Turning
                    || live && self.mode == SpindleMode::CAxis)
                {
                    return Err(format!(
                        "tool change to {tool:?}: {}",
                        if turning || live {
                            "a turning tool works with the spindle turning, and a live tool with the C axis"
                        } else {
                            "the job has no such tool"
                        }
                    ));
                }
                let before = self.tool.replace(tool.clone());
                let from = std::mem::replace(&mut self.tip, *position_after_mm);
                self.at_home(&format!("tool change to {tool:?}"))?;
                (self.oriented, self.bored) = (false, Bored::default());
                let c = (self.mode == SpindleMode::CAxis && self.c_known).then_some(self.c);
                let tip = self.tip;
                self.on_machine(|lathe, stock, made, cancel| {
                    let before = before.as_deref().map(|t| (t, from));
                    lathe.change(before, tool, tip, c, stock, made, cancel)
                })
                .map_err(|e| format!("tool change to {tool:?}: {e}"))
            }
            Event::SpindleOrient { .. } => {
                if self.live().is_none()
                    || self.mode != SpindleMode::CAxis
                    || self.interpolation != Interpolation::Joints
                {
                    return Err("only a live tool's spindle is stopped at an angle here, with the work held".into());
                }
                (self.live_rpm, self.oriented) = (0., true);
                Ok(())
            }
            Event::Spindle { rpm, .. } => {
                if *rpm > 0. && self.mode != SpindleMode::Turning {
                    return Err(
                        "the main spindle cannot turn at a speed while it is the C axis".into(),
                    );
                }
                self.spindle = *rpm > 0.;
                Ok(())
            }
            Event::SurfaceSpeed { .. } => {
                if self.mode != SpindleMode::Turning {
                    return Err(
                        "the main spindle cannot turn at a speed while it is the C axis".into(),
                    );
                }
                self.spindle = true;
                Ok(())
            }
            Event::CutterCompensation { .. } if self.mode == SpindleMode::Turning => Ok(()),
            Event::FeedPerRev { .. } if self.mode == SpindleMode::Turning => Ok(()),
            Event::WorkOffset { .. }
            | Event::Coolant { .. }
            | Event::Stop { .. }
            | Event::Dwell { .. } => Ok(()),
            other => Err(format!(
                "a mill-turn program has no place for {other:?} here"
            )),
        }
    }

    fn number(&mut self, id: u64) -> Result<(), String> {
        if id <= self.last_id {
            return Err(format!(
                "move numbers must rise: {id} follows {}",
                self.last_id
            ));
        }
        self.last_id = id;
        Ok(())
    }
    fn within(&self, axis: &str, travel: [f64; 2], at: [f64; 2]) -> Result<(), String> {
        let slack = self.job.sweep.tolerance_mm;
        if at[0] < travel[0] - slack || at[1] > travel[1] + slack {
            return Err(format!(
                "{axis} would run {:.3} to {:.3}, outside its travel {} to {}",
                at[0], at[1], travel[0], travel[1]
            ));
        }
        Ok(())
    }

    /// One turning move, x a radius and y zero.
    fn turning(&mut self, motion: &Motion, replay: bool) -> Result<(), String> {
        self.number(motion.id)?;
        if self.mode != SpindleMode::Turning {
            return Err("a turning move needs the spindle turning, not the C axis".into());
        }
        if self.tool.as_deref() != Some(motion.tool.as_str()) {
            return Err(format!("tool {:?} is not the one mounted", motion.tool));
        }
        if motion.kind.cuts() && !self.spindle {
            return Err("a cutting move with the spindle stopped".into());
        }
        let (start, end) = (motion.curve.start(), motion.curve.end());
        if distance(start, self.tip) > JOINED {
            return Err("the move does not start where the one before it ended".into());
        }
        let bounds = motion
            .curve
            .prepare(self.job.sweep.tolerance_mm.max(1e-3))?
            .bounds();
        self.within(
            "X",
            self.job.machine.x_travel_mm,
            [bounds.min[0], bounds.max[0]],
        )?;
        self.within(
            "Z",
            self.job.machine.z_travel_mm,
            [bounds.min[2], bounds.max[2]],
        )?;
        // The chuck is the lathe planner's own check.
        self.lathe_tool_clear(motion, 1, false)?;
        let rapid = motion.kind.is_rapid() && self.job.machine.independent_rapids;
        let apart = rapid && start[0] != end[0] && start[2] != end[2];
        let curve = motion
            .curve
            .prepare(self.job.sweep.tolerance_mm.max(1e-3))?;
        self.on_machine(|lathe, stock, made, cancel| {
            let path = match motion.curve {
                Curve::Line { .. } => LathePath::Line {
                    ends: [start, end],
                    independent: apart,
                },
                _ => LathePath::Curve(&curve),
            };
            lathe.check(
                &motion.tool,
                &path,
                WorkSpindle::Any,
                stock,
                apart,
                made,
                cancel,
            )
        })?;
        // Before the cut: the milled stock is changed in its name.
        self.last_turn = Some(motion.clone());
        if replay {
            if self.replay.is_none() {
                let ops = self
                    .runs
                    .get(self.run)
                    .cloned()
                    .ok_or("the job turns nothing more here")?;
                let job = self.job.turning_job(ops, &self.turned)?;
                self.begin_run(&job)?;
                self.replay = Some(TurnReplay::new(job)?);
            }
            let known = self
                .runs
                .get(self.run)
                .is_some_and(|run| run.iter().any(|op| op.id() == motion.operation));
            if !known {
                return Err("the operation is not one of this run of turning".into());
            }
            if let Some(replay) = &mut self.replay {
                let delta = replay.motion(motion)?;
                self.turned_by(motion, &delta)?;
            }
        }
        self.tip = end;
        Ok(())
    }

    /// A turning tool clear of the bodies about the spindle from the `first`
    /// on, and (`stock`) of the turned body, however the work stands.
    fn lathe_tool_clear(&self, motion: &Motion, first: usize, stock: bool) -> Result<(), String> {
        let Some(tool) = self.lathe_tools.iter().find(|t| t.id == motion.tool) else {
            return Ok(());
        };
        if self.bodies.len() <= first && !stock {
            return Ok(());
        }
        let (start, end) = (motion.curve.start(), motion.curve.end());
        // Every place of the move lies in the hull of these.
        let places: Vec<[f64; 2]> = match motion.curve {
            Curve::Line { .. } => vec![[start[2], start[0]], [end[2], end[0]]],
            _ => {
                let bounds = motion
                    .curve
                    .prepare(self.job.sweep.tolerance_mm.max(1e-3))?
                    .bounds();
                vec![
                    [bounds.min[2], bounds.min[0]],
                    [bounds.min[2], bounds.max[0]],
                    [bounds.max[2], bounds.min[0]],
                    [bounds.max[2], bounds.max[0]],
                ]
            }
        };
        let tops = if stock {
            self.turned.outer_top()
        } else {
            vec![]
        };
        for piece in &tool.pieces {
            let swept = hull(
                places
                    .iter()
                    .flat_map(|c| piece.iter().map(move |p| [p[0] + c[0], p[1] + c[1]]))
                    .collect(),
            );
            let meets = |z: [f64; 2], r: f64| {
                clear::least_radius(&swept, z).is_some_and(|near| near < r + self.job.tolerance_mm)
            };
            for body in self.bodies.iter().skip(first) {
                if meets(body.z, body.r) {
                    // The chuck has no near end.
                    let at = if body.z[0] < -1e6 {
                        body.z[1]
                    } else {
                        body.z[0]
                    };
                    return Err(format!(
                        "the tool would touch {} near z {at:.3} moving to radius {:.3}, z {:.3}",
                        body.name, end[0], end[2]
                    ));
                }
            }
            if let Some([z, ..]) = tops.iter().find(|t| t[2] > 0. && meets([t[0], t[1]], t[2])) {
                return Err(format!(
                    "the tool would touch the stock near z {z:.3} moving to radius {:.3}, z {:.3}",
                    end[0], end[2]
                ));
            }
        }
        Ok(())
    }

    /// The parked tool between the start and the tool change position:
    /// everything stopped, and clear of all of it.
    fn travel(&mut self, motion: &Motion) -> Result<(), String> {
        self.number(motion.id)?;
        if self.tool.as_deref() != Some(motion.tool.as_str()) {
            return Err(format!("tool {:?} is not the one mounted", motion.tool));
        }
        if self.spindle || self.live_rpm != 0. || self.interpolation != Interpolation::Joints {
            return Err("the spindles stop, and the polar or cylindrical mode ends, before a tool travels to or from its change".into());
        }
        let Curve::Line { start, end } = motion.curve else {
            return Err("a tool travels to its change in a line".into());
        };
        if motion.kind != MoveKind::Rapid || motion.feed_mm_min.is_some() {
            return Err("a tool travels to its change by rapid".into());
        }
        if distance(start, self.tip) > JOINED {
            return Err("the move does not start where the one before it ended".into());
        }
        if start[1].abs().max(end[1].abs()) > SAME {
            return Err("a tool travels to its change on the spindle's centre line".into());
        }
        let machine = &self.job.machine;
        if machine.independent_rapids && start[0] != end[0] && start[2] != end[2] {
            return Err(
                "a rapid runs each axis at its own rate, and this one moves X and Z".into(),
            );
        }
        let span = |k: usize| [start[k].min(end[k]), start[k].max(end[k])];
        self.within("X", machine.x_travel_mm, span(0))?;
        self.within("Z", machine.z_travel_mm, span(2))?;
        let known = self.mode == SpindleMode::CAxis && self.c_known;
        let mut shown = motion.clone();
        match self.live() {
            None => self.lathe_tool_clear(motion, 0, true)?,
            Some(k) => {
                let station = self.live_tools[k].station;
                self.off_bodies(k, station, &[[start, end]])?;
                self.milled_stock()?;
                let b = MillBlock {
                    id: motion.id,
                    operation: motion.operation.clone(),
                    tool: motion.tool.clone(),
                    kind: MoveKind::Rapid,
                    curve: motion.curve.clone(),
                    c_rad: [self.c; 2],
                    feed_mm_min: None,
                    seconds: 0.,
                    tip_mm: [[0.; 3]; 2],
                };
                let clear = if known {
                    self.clear(k, &b, station)?
                } else {
                    self.clear_all_round(k, [start, end])
                };
                if !clear {
                    return Err(format!(
                        "the rapid to X {:.3} (radius), Z {:.3} may touch the stock: choose another tool change position",
                        end[0], end[2]
                    ));
                }
                if let Some(stretch) = self.stretches(&b, station)?.pop() {
                    shown = stretch.shown;
                }
            }
        }
        let spindle = if known {
            WorkSpindle::At([self.c; 2])
        } else {
            WorkSpindle::Any
        };
        self.on_machine(|lathe, stock, made, cancel| {
            let path = LathePath::Line {
                ends: [start, end],
                independent: false,
            };
            lathe.check(&motion.tool, &path, spindle, stock, false, made, cancel)
        })?;
        self.tip = end;
        self.show(shown, vec![])
    }

    /// The declared machine asked about one move, beside the stock as it is.
    fn on_machine(
        &mut self,
        ask: impl FnOnce(&mut Lathe, LatheStock<'_>, u64, &C) -> Result<(), String>,
    ) -> Result<(), String> {
        let Some(lathe) = &mut self.lathe else {
            return Ok(());
        };
        self.asked += 1;
        // While the spindle turns the turned body is the one that is cut move
        // by move; it still counts what was milled off it.
        let stock = match &self.milled {
            Some(milled) if self.mode == SpindleMode::CAxis => LatheStock::Milled(milled),
            _ => LatheStock::Turned(&self.turned),
        };
        ask(lathe, stock, self.asked, self.cancel)
    }

    /// The tool along the part's X at this angle of C, as a frame whose z is
    /// the tool: x round the part toward greater angles, y along the spindle.
    fn radial_frame(&self, c: f64) -> WorkFrame {
        let f = turned_frame(self.part_angle(c));
        WorkFrame {
            origin_mm: [0.; 3],
            x: f.y,
            y: [0., 0., 1.],
            z: f.x,
        }
    }
    /// The angle of the part that stands under the lathe's X at this C, and
    /// the C that brings an angle of the part there: each is the other's.
    fn part_angle(&self, c: f64) -> f64 {
        if self.job.machine.c.positive_about_z {
            -c
        } else {
            c
        }
    }
    /// The frame of an indexed plan with C where it is.
    pub(super) fn held_frame(&self, station: Station) -> WorkFrame {
        match station {
            Station::Radial => self.radial_frame(self.c),
            Station::Axial => turned_frame(self.part_angle(self.c)),
        }
    }

    /// A curve as lines close to it, for the checks that take lines.
    fn lines(&self, curve: &Curve) -> Result<Vec<[Vec3; 2]>, String> {
        if let Curve::Line { start, end } = *curve {
            return Ok(vec![[start, end]]);
        }
        let prepared = curve.prepare(self.job.sweep.tolerance_mm)?;
        let n = chords(&prepared, self.job.tolerance_mm)?;
        let at = |k: usize| prepared.position(k as f64 / n as f64);
        (0..n).map(|k| Ok([at(k)?, at(k + 1)?])).collect()
    }

    /// The tool's own motion over the work, in stretches C turns a quarter at
    /// most in.
    fn stretches(&self, b: &MillBlock, station: Station) -> Result<Vec<Stretch>, String> {
        let motion = |curve: Curve, axis: AxisLaw| Motion {
            id: b.id,
            operation: b.operation.clone(),
            tool: b.tool.clone(),
            kind: b.kind,
            curve,
            feed_mm_min: b.feed_mm_min,
            axis,
        };
        let tolerance = self.job.sweep.tolerance_mm;
        let polar = self.interpolation == Interpolation::Polar;
        let held = (b.c_rad[1] - b.c_rad[0]).abs() <= SAME;
        if polar || held {
            let angle = if polar {
                0.
            } else {
                self.part_angle(b.c_rad[0])
            };
            if station == Station::Axial && (angle == 0. || flat_circle(&b.curve)) {
                let motion = motion(turned_curve(&b.curve, angle), AxisLaw::Fixed);
                let frame = WorkFrame::identity();
                return Ok(vec![Stretch {
                    pose: PoseMove::of(&motion, &frame, tolerance, None)?,
                    frame,
                    plain: true,
                    shown: motion.clone(),
                    motion,
                }]);
            }
            let (curve, frame, axis) = match station {
                Station::Radial => {
                    let c = [b.c_rad[0], 0.];
                    let axis = AxisLaw::Joints {
                        from_rad: c,
                        to_rad: c,
                    };
                    (off_diameter(&b.curve), self.radial_frame(b.c_rad[0]), axis)
                }
                Station::Axial => (b.curve.clone(), turned_frame(angle), AxisLaw::Fixed),
            };
            // A circle in a plane the part's axes do not span has no word in
            // the part's coordinates: it is shown, and then cut, in arcs whose
            // chords are within the tolerance of it.
            let mut pieces = vec![curve.clone()];
            if self.showing && !matches!(curve, Curve::Line { .. }) {
                let prepared = curve.prepare(tolerance)?;
                let n = chords(&prepared, self.job.tolerance_mm)?;
                pieces = (0..n)
                    .map(|k| part_of(&prepared, k as f64 / n as f64, (k + 1) as f64 / n as f64))
                    .collect::<Result<_, _>>()?;
            }
            return pieces
                .into_iter()
                .map(|curve| {
                    let chord =
                        straight(frame.to_design(curve.start()), frame.to_design(curve.end()));
                    let motion = motion(curve, AxisLaw::Fixed);
                    Ok(Stretch {
                        pose: PoseMove::of(&motion, &frame, tolerance, None)?,
                        frame: frame.clone(),
                        plain: false,
                        shown: Motion {
                            curve: chord,
                            axis,
                            ..motion.clone()
                        },
                        motion,
                    })
                })
                .collect();
        }
        let kinematics = self.kinematics(station);
        let (p, q) = (b.curve.start(), b.curve.end());
        let n = ((b.c_rad[1] - b.c_rad[0]).abs() / FRAC_PI_2).ceil().max(1.) as usize;
        let at = |k: usize| {
            if k == n {
                return Joints {
                    linear_mm: q,
                    rotary_rad: [b.c_rad[1], 0.],
                };
            }
            let t = k as f64 / n as f64;
            Joints {
                linear_mm: std::array::from_fn(|i| p[i] + t * (q[i] - p[i])),
                rotary_rad: [b.c_rad[0] + t * (b.c_rad[1] - b.c_rad[0]), 0.],
            }
        };
        (0..n)
            .map(|k| {
                let (from, to) = (at(k), at(k + 1));
                let motion = motion(
                    straight(
                        kinematics.forward(&from, 0.).tip,
                        kinematics.forward(&to, 0.).tip,
                    ),
                    AxisLaw::Joints {
                        from_rad: from.rotary_rad,
                        to_rad: to.rotary_rad,
                    },
                );
                let frame = WorkFrame::identity();
                Ok(Stretch {
                    pose: PoseMove::of(&motion, &frame, tolerance, Some((kinematics, 0.)))?,
                    frame,
                    plain: false,
                    shown: motion.clone(),
                    motion,
                })
            })
            .collect()
    }

    /// Whether the tool is certainly outside the turned body by where it
    /// stands alone.
    fn outside(&self, tool: &Live, lines: &[[Vec3; 2]]) -> bool {
        let margin = self.job.tolerance_mm;
        let [radius, front] = self.extent;
        lines.iter().all(|[a, b]| {
            let z = a[2].min(b[2]);
            match tool.station {
                Station::Radial => {
                    a[0].min(b[0]) >= radius + margin || z - tool.reach >= front + margin
                }
                Station::Axial => {
                    z >= front + margin || nearest_to_axis(*a, *b) >= radius + tool.reach + margin
                }
            }
        })
    }

    /// Whether the mounted live tool, C held, certainly touches no stock
    /// along `curve` (the lathe's axes).
    pub(super) fn clear_of_stock(&self, station: Station, curve: &Curve) -> Result<bool, String> {
        let k = self.live().ok_or("no live tool is mounted")?;
        let b = MillBlock {
            id: self.last_id + 1,
            operation: "clearance".into(),
            tool: self.job.live_tools[k].tool.id.clone(),
            kind: MoveKind::Rapid,
            curve: curve.clone(),
            c_rad: [self.c; 2],
            feed_mm_min: None,
            seconds: 0.,
            tip_mm: [[0.; 3]; 2],
        };
        self.clear(k, &b, station)
    }
    fn clear(&self, k: usize, b: &MillBlock, station: Station) -> Result<bool, String> {
        let tool = &self.live_tools[k];
        if b.kind != MoveKind::Shift && self.outside(tool, &self.lines(&b.curve)?) {
            return Ok(true);
        }
        let Some(stock) = &self.milled else {
            return Ok(false);
        };
        let sweep = self.job.sweep;
        let ceiling = self.ceiling(tool, &self.lines(&b.curve)?);
        for s in self.stretches(b, station)? {
            let clear = if s.motion.axis.is_fixed() {
                // Back out of a bore, or beside its wall with the bar
                // shifted: by the cut that emptied it, then by the rays.
                self.bored.clear(
                    &tool.tool,
                    &s.motion,
                    ceiling,
                    sweep.tolerance_mm,
                    // A mill-turn stock has no height view along the tool.
                    |_| Ok(false),
                    |m: &Motion| {
                        if s.plain {
                            return stock.proves_clear(&tool.tool, m, sweep, self.cancel);
                        }
                        let pose = PoseMove::of(m, &s.frame, sweep.tolerance_mm, None)?;
                        stock.proves_clear_pose(&tool.tool, &pose, sweep, self.cancel)
                    },
                )? || stock.over_cut_floor(&tool.tool, &s.motion, &s.frame, sweep, self.cancel)?
            } else {
                stock.proves_clear_pose(&tool.tool, &s.pose, sweep, self.cancel)?
            };
            if !clear {
                return Ok(false);
            }
        }
        Ok(true)
    }
    /// How far out along the tool there may be stock anywhere beside it.
    fn ceiling(&self, tool: &Live, lines: &[[Vec3; 2]]) -> f64 {
        let reach = tool.reach + self.job.tolerance_mm;
        let bins = self.turned.outer_top();
        let tops = bins.iter().filter(|t| t[2] > 0.);
        match tool.station {
            Station::Radial => {
                let along = || lines.iter().flatten().map(|p| p[2]);
                let near = along().fold(f64::INFINITY, f64::min);
                let far = along().fold(f64::NEG_INFINITY, f64::max);
                tops.filter(|t| t[1] > near - reach && t[0] < far + reach)
                    .map(|t| t[2])
                    .fold(f64::NEG_INFINITY, f64::max)
            }
            Station::Axial => {
                let near = lines
                    .iter()
                    .map(|[a, b]| nearest_to_axis(*a, *b))
                    .fold(f64::INFINITY, f64::min);
                tops.filter(|t| t[2] > near - reach)
                    .map(|t| t[1])
                    .fold(f64::NEG_INFINITY, f64::max)
            }
        }
    }
    /// Whether a live tool's line is clear of the turned body wherever the
    /// spindle stands: each part of it past the front or past the radius.
    fn clear_all_round(&self, k: usize, line: [Vec3; 2]) -> bool {
        let mut stack = vec![(line, 0)];
        while let Some(([p, q], halved)) = stack.pop() {
            if self.outside(&self.live_tools[k], &[[p, q]]) {
                continue;
            }
            if halved == HALVED {
                return false;
            }
            let m = std::array::from_fn(|i| (p[i] + q[i]) / 2.);
            stack.extend([([p, m], halved + 1), ([m, q], halved + 1)]);
        }
        true
    }

    /// The live tool clear of the chuck and the other bodies of revolution.
    fn off_bodies(&self, k: usize, station: Station, lines: &[[Vec3; 2]]) -> Result<(), String> {
        let tool = &self.live_tools[k];
        for body in &self.bodies {
            let clear = lines.iter().all(|[p, q]| {
                tool.pieces.iter().all(|piece| {
                    clear::clear_of(
                        piece,
                        body,
                        station,
                        *p,
                        *q,
                        2. * self.job.tolerance_mm,
                        HALVED,
                    )
                })
            });
            if !clear {
                let to = lines.last().map_or([0.; 3], |l| l[1]);
                return Err(format!(
                    "the tool may touch {} moving to X {:.3} (radius), Y {:.3}, Z {:.3}",
                    body.name, to[0], to[1], to[2]
                ));
            }
        }
        Ok(())
    }

    /// A milling block on the declared machine.
    fn block_on_machine(&mut self, b: &MillBlock, lines: &[[Vec3; 2]]) -> Result<(), String> {
        if self.lathe.is_none() {
            return Ok(());
        }
        if self.interpolation == Interpolation::Polar {
            let bow = if matches!(b.curve, Curve::Line { .. }) {
                0.
            } else {
                self.job.tolerance_mm
            };
            for piece in self.polar_pieces(lines, bow, b.c_rad[0]) {
                self.on_machine(|lathe, stock, made, cancel| {
                    let path = LathePath::Line {
                        ends: piece.0,
                        independent: true,
                    };
                    let spindle = WorkSpindle::At(piece.1);
                    lathe.check(&b.tool, &path, spindle, stock, false, made, cancel)
                })?;
            }
            return Ok(());
        }
        let ends = [b.curve.start(), b.curve.end()];
        let moving = (0..3).filter(|i| ends[0][*i] != ends[1][*i]).count()
            + usize::from(b.c_rad[0] != b.c_rad[1]);
        let apart = self.job.machine.independent_rapids
            && b.kind.is_rapid()
            && b.feed_mm_min.is_none()
            && moving > 1;
        let spindle = if self.c_known {
            WorkSpindle::At(b.c_rad)
        } else {
            WorkSpindle::Any
        };
        let curve: Option<PreparedCurve> = match b.curve {
            Curve::Line { .. } => None,
            _ => Some(b.curve.prepare(self.job.sweep.tolerance_mm)?),
        };
        self.on_machine(|lathe, stock, made, cancel| {
            let path = match &curve {
                Some(curve) => LathePath::Curve(curve),
                None => LathePath::Line {
                    ends,
                    independent: apart,
                },
            };
            lathe.check(&b.tool, &path, spindle, stock, apart, made, cancel)
        })
    }
    /// The X and C of a path in the control's polar mode, in pieces over each
    /// of which both run one way: X, Y and Z at its ends, and C. `bow` is how
    /// far the path may be from `lines`.
    #[allow(clippy::type_complexity)]
    fn polar_pieces(
        &self,
        lines: &[[Vec3; 2]],
        bow: f64,
        start: f64,
    ) -> Vec<([Vec3; 2], [f64; 2])> {
        let mut c = start;
        let mut out = vec![];
        let radius = |p: Vec3| metallic::hypot(p[0], p[1]);
        for [a, b] in lines {
            let at = |t: f64| -> Vec3 { std::array::from_fn(|i| a[i] + t * (b[i] - a[i])) };
            // Nearest the axis X turns back.
            let d = [b[0] - a[0], b[1] - a[1]];
            let l = d[0] * d[0] + d[1] * d[1];
            let foot = if l > 0. {
                (-(a[0] * d[0] + a[1] * d[1]) / l).clamp(0., 1.)
            } else {
                0.
            };
            let mut stack = vec![[foot, 1.], [0., foot]];
            while let Some([s, t]) = stack.pop() {
                if t <= s {
                    continue;
                }
                let (p, q) = (at(s), at(t));
                let under = |p: Vec3| self.part_angle(metallic::atan2(p[1], p[0]));
                let from = nearest_turn(under(p), c);
                let to = nearest_turn(under(q), from);
                if (to - from).abs() > POLAR_PIECE && t - s > SAME {
                    let m = (s + t) / 2.;
                    stack.extend([[m, t], [s, m]]);
                    continue;
                }
                let (r0, r1) = (radius(p), radius(q));
                // asin(x) <= x pi / 2.
                let slack = (FRAC_PI_2 * bow / r0.min(r1)).min(PI);
                let way = |v: f64| if v >= 0. { 1. } else { -1. };
                let (x, turn) = (way(r1 - r0) * bow, way(to - from) * slack);
                out.push((
                    [[r0 - x, 0., p[2]], [r1 + x, 0., q[2]]],
                    [from - turn, to + turn],
                ));
                c = to;
            }
        }
        out
    }

    fn block(&mut self, b: &MillBlock) -> Result<(), String> {
        self.number(b.id)?;
        if self.mode != SpindleMode::CAxis {
            return Err("a milling move needs the spindle as the C axis".into());
        }
        let k = self
            .live()
            .filter(|k| self.job.live_tools[*k].tool.id == b.tool)
            .ok_or_else(|| format!("live tool {:?} is not the one mounted", b.tool))?;
        let station = self.live_tools[k].station;
        let machine = &self.job.machine;
        let polar = self.interpolation == Interpolation::Polar;
        let (from, to) = (b.curve.start(), b.curve.end());
        let [c0, c1] = b.c_rad;
        if ![c0, c1, b.seconds]
            .iter()
            .all(|v| v.is_finite() && v.abs() <= 1e6)
            || b.seconds < 0.
        {
            return Err("its angles and time must be finite".into());
        }
        let turns = (c1 - c0).abs() > SAME;
        let still = distance(from, to) < SAME;
        if distance(from, self.tip) > JOINED {
            return Err("it does not start where the one before it ended".into());
        }
        if self.c_known {
            // Whole turns apart is the same place of the spindle.
            if (nearest_turn(c0, self.c) - self.c).abs() > JOINED {
                return Err(format!(
                    "it starts at C {:.4}°, and C stands at {:.4}°",
                    c0.to_degrees(),
                    self.c.to_degrees()
                ));
            }
        } else if !(still && b.kind.is_rapid() && self.interpolation == Interpolation::Joints) {
            return Err(
                "C must be positioned by a rapid of its own before anything else moves".into(),
            );
        }
        if turns && self.clamped {
            return Err("C cannot turn while the spindle is clamped".into());
        }
        let line = matches!(b.curve, Curve::Line { .. });
        if turns && !polar && !line {
            return Err("with C turning, every axis moves in a line".into());
        }
        match b.feed_mm_min {
            Some(feed) if !(feed.is_finite() && feed > 0.) => {
                return Err(format!("feed {feed} must be positive and finite"));
            }
            Some(feed) if feed > machine.max_feed_mm_min * (1. + SAME) => {
                return Err(format!(
                    "feed {feed:.1} mm/min is above the lathe's max_feed_mm_min {}",
                    machine.max_feed_mm_min
                ));
            }
            None if !b.kind.is_rapid() && !(still && turns) => {
                return Err("a move that is not a rapid needs a feed".into());
            }
            _ => {}
        }
        if b.kind.cuts() && self.live_rpm == 0. {
            return Err("a cutting move with the live spindle stopped".into());
        }
        if (b.kind == MoveKind::Shift) != self.oriented {
            return Err(if self.oriented {
                "the live spindle stands at its angle: only a shift off the wall and back runs before it is started again".into()
            } else {
                "a shift off the wall needs the live spindle stopped at its angle first".into()
            });
        }
        if b.kind == MoveKind::Shift && turns {
            return Err("C cannot turn during a shift off the wall".into());
        }

        // Where the axes go.
        let lines = self.lines(&b.curve)?;
        let points = || lines.iter().flatten();
        let span = |v: &dyn Fn(&Vec3) -> f64| {
            points().fold([f64::INFINITY, f64::NEG_INFINITY], |r, p| {
                [r[0].min(v(p)), r[1].max(v(p))]
            })
        };
        if polar {
            let radius = span(&|p| metallic::hypot(p[0], p[1]));
            self.within("X", machine.x_travel_mm, radius)?;
            let near = lines
                .iter()
                .map(|[a, b]| nearest_to_axis(*a, *b))
                .fold(f64::INFINITY, f64::min);
            if near <= self.job.tolerance_mm {
                return Err(
                    "a polar mode must not run the tool across the spindle's centre line".into(),
                );
            }
            // C follows the tip round the axis.
            let mut c = c0;
            for [_, p] in &lines {
                let under = metallic::atan2(p[1], p[0]);
                c = nearest_turn(self.part_angle(under), c);
            }
            if (c - c1).abs() > JOINED {
                return Err(format!(
                    "C ends at {:.5}°, and the tip's place on the face puts it at {:.5}°",
                    c1.to_degrees(),
                    c.to_degrees()
                ));
            }
        } else {
            self.within("X", machine.x_travel_mm, span(&|p| p[0]))?;
            let y = span(&|p| p[1]);
            match machine.y_travel_mm {
                Some(travel) => self.within("Y", travel, y)?,
                None if y[0].abs().max(y[1].abs()) > SAME => {
                    return Err("the lathe has no Y axis".into());
                }
                None => {}
            }
        }
        self.within("Z", machine.z_travel_mm, span(&|p| p[2]))?;
        if let Some([low, high]) = machine.c.travel_rad
            && (c0.min(c1) < low - JOINED || c0.max(c1) > high + JOINED)
        {
            return Err(format!(
                "C would run {:.3}° to {:.3}°, outside its travel {:.3}° to {:.3}°",
                c0.to_degrees(),
                c1.to_degrees(),
                low.to_degrees(),
                high.to_degrees()
            ));
        }
        if let Interpolation::Cylindrical { .. } = self.interpolation
            && (!line || lines.iter().flatten().any(|p| p[1].abs() > SAME))
        {
            return Err(
                "in the cylindrical mode the tool stays on the centre line and moves in lines"
                    .into(),
            );
        }
        // The joints and the stated tip are one place.
        let ends = if polar {
            [from, to]
        } else {
            let kinematics = self.kinematics(station);
            [(from, c0), (to, c1)].map(|(p, c)| {
                kinematics
                    .forward(
                        &Joints {
                            linear_mm: p,
                            rotary_rad: [c, 0.],
                        },
                        0.,
                    )
                    .tip
            })
        };
        if (0..2).any(|i| distance(ends[i], b.tip_mm[i]) > JOINED) {
            return Err("its joints and its stated tip on the part are not one place".into());
        }

        // The chuck and the other bodies about the spindle, and the rest of
        // the declared machine.
        self.off_bodies(k, station, &lines)?;
        self.block_on_machine(b, &lines)?;

        // The stock and the part. The cutter turning on the spindle's own
        // axis is a body of revolution about it: the work turning under it
        // meets nothing it has not met.
        let on_axis = still
            && turns
            && station == Station::Axial
            && metallic::hypot(from[0], from[1]) <= JOINED;
        let mut told: Vec<(Motion, Vec<RayChange>)> = vec![];
        let on_axis_shown = on_axis && self.showing;
        if !on_axis {
            self.milled_stock()?;
        }
        if on_axis_shown || !on_axis && b.kind.is_rapid() {
            if !on_axis {
                // Before C's place is known it may turn any way to get there.
                let whole;
                let b = if self.c_known {
                    b
                } else {
                    whole = MillBlock {
                        c_rad: [c1 - TAU, c1],
                        ..b.clone()
                    };
                    &whole
                };
                if !self.clear(k, b, station)? {
                    return Err(format!(
                        "the rapid to X {:.3} (radius), Y {:.3}, Z {:.3}, C {:.3}° may touch the stock: raise the clearance, or remove that stock first",
                        to[0],
                        to[1],
                        to[2],
                        c1.to_degrees()
                    ));
                }
            }
            // C said where it already is moves nothing.
            let made = if still && !turns {
                vec![]
            } else {
                self.stretches(b, station)?
            };
            for s in made {
                if s.motion.axis.is_fixed() {
                    self.bored.record(&s.motion);
                }
                told.push((s.shown, vec![]));
            }
        } else if !on_axis {
            let stretches = self.stretches(b, station)?;
            let ceiling = self.ceiling(&self.live_tools[k], &lines);
            let tool = &self.live_tools[k].tool;
            if let (Some(surface), Some(part)) = (&self.surface, &self.job.part) {
                for s in &stretches {
                    match surface.check_move(
                        tool,
                        &s.pose,
                        part.gouge_tolerance_mm,
                        self.job.tolerance_mm,
                        part.max_tests,
                        self.cancel,
                    )? {
                        PoseClearance::Clear => {}
                        PoseClearance::Gouge {
                            depth_mm, point, ..
                        } => {
                            return Err(format!(
                                "it would cut {depth_mm:.4} mm into the finished part at ({:.3}, {:.3}, {:.3})",
                                point[0], point[1], point[2]
                            ));
                        }
                        PoseClearance::Unproven { reason, .. } => {
                            return Err(format!(
                                "it is not proven clear of the finished part: {reason}"
                            ));
                        }
                    }
                }
            }
            let stock = self
                .milled
                .as_mut()
                .ok_or("internal error: no milling stock")?;
            for s in stretches {
                let sweep = self.job.sweep;
                // Wholly inside what this tool has just cut along the same
                // line, such as a feed back out of its bore: nothing is left
                // there to take or to touch.
                if s.motion.axis.is_fixed()
                    && self.bored.clear(
                        tool,
                        &s.motion,
                        ceiling,
                        sweep.tolerance_mm,
                        |_| Ok(false),
                        |_| Ok(false),
                    )?
                {
                    self.bored.record(&s.motion);
                    told.push((s.shown, vec![]));
                    continue;
                }
                let delta = if s.plain {
                    stock.preview_sweep(tool, &s.motion, 1., sweep, self.cancel)?
                } else {
                    stock.preview_sweep_pose(tool, &s.motion, &s.pose, 1., sweep, self.cancel)?
                };
                stock.apply_delta(&delta)?;
                if s.motion.axis.is_fixed() {
                    self.bored.record(&s.motion);
                }
                if self.showing {
                    told.push((s.shown, delta.changes().to_vec()));
                }
            }
        }
        for (motion, changes) in told {
            self.show(motion, changes)?;
        }
        if turns {
            // The bores it made are under another angle now.
            self.bored = Bored::default();
        }
        self.tip = to;
        self.c = c1;
        self.c_known = true;
        Ok(())
    }

    /// The program's end: everything stopped, the spindle a spindle again.
    pub(super) fn finish(&mut self) -> Result<(), String> {
        self.settle()?;
        if self.spindle
            || self.live_rpm != 0.
            || self.mode != SpindleMode::Turning
            || self.interpolation != Interpolation::Joints
            || self.clamped
        {
            return Err(
                "the program ends with a spindle running, the spindle clamped, or one of the control's modes still on"
                    .into(),
            );
        }
        let [r, z] = self.job.turning.initial_position_mm;
        if distance(self.tip, [r, 0., z]) > self.job.tolerance_mm + JOINED {
            return Err(format!(
                "the program ends with the tool at X {:.3} (radius), Z {:.3}, not at its start position (radius {r}, z {z})",
                self.tip[0], self.tip[2]
            ));
        }
        Ok(())
    }
}

/// A curve's stretch between two shares of it.
fn part_of(whole: &PreparedCurve, from: f64, to: f64) -> Result<Curve, String> {
    let (start, end) = (whole.position(from)?, whole.position(to)?);
    Ok(match *whole.curve() {
        Curve::Line { .. } => straight(start, end),
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        } => Curve::Arc {
            start,
            end,
            center,
            plane,
            sweep_rad: sweep_rad * (to - from),
        },
        Curve::Helix {
            mut center,
            plane,
            sweep_rad,
            ..
        } => {
            let along = plane.axes()[2];
            center[along] = start[along];
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad: sweep_rad * (to - from),
            }
        }
    })
}
