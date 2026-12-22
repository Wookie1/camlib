//! What every event of a mill-turn program is held to, planned or read back:
//! the machine's modes, its travel, the tool clear of the chuck, the tailstock
//! and the stock, and the stock itself, cut move by move.
use super::{
    FRAC_PI_2, Interpolation, MillBlock, MillTurnEvent, MillTurnJob, SAME, SpindleMode, Station,
    TAU, chords, clear, distance, flat_circle, nearest_to_axis, nearest_turn, off_diameter,
    quarter_exact, turned_curve,
};
use crate::{
    dexel::DexelStock,
    kinematics::{Joints, PoseMove, PreparedKinematics},
    motion::{AxisLaw, Curve, Event, Motion, MoveKind, Vec3, WorkFrame},
    stock::CancelSignal,
    surface::oblique::{ObliqueSurface, PoseClearance},
    tool::PreparedAssembly,
    turning::{
        ops::{TurnOperation, TurnReplay, hull, tool_geometry},
        stock::TurnStock,
    },
};

/// Numeric safety: how far the end of one block and the start of the next,
/// or a block's joints and its stated tip, may differ (mm, and rad).
const JOINED: f64 = 1e-6;
/// How often a move is halved to show it clear of a body.
const HALVED: u32 = 10;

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

    /// The job's runs of turning, the one a replay is in, and its state.
    runs: Vec<Vec<TurnOperation>>,
    run: usize,
    replay: Option<(TurnReplay, TurnStock)>,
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
    pub(super) fn new(job: &'a MillTurnJob, cancel: &'a C) -> Result<Self, String> {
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
        if !job.machine.bodies.is_empty() {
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
        }
        Ok(Self {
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
            runs: job.turning_runs(),
            run: 0,
            replay: None,
            job,
            cancel,
        })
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
            self.milled = Some(self.turned.to_dexel(
                self.job.cell_size_mm,
                self.job.max_rays,
                self.job.max_intervals,
                self.cancel,
            )?);
        }
        Ok(())
    }

    /// The turned body as a run of turning leaves it, cut from what milling
    /// left.
    pub(super) fn adopt(&mut self, stock: TurnStock) -> Result<(), String> {
        if let Some(milled) = &mut self.milled {
            let changes = stock.turned_rays(milled, self.cancel)?;
            if !changes.is_empty() {
                let motion = self
                    .last_turn
                    .as_ref()
                    .ok_or("internal error: turning changed the stock without a move")?;
                milled.apply_changes(motion, 1., &changes)?;
            }
        }
        self.extent = extent_of(&stock);
        self.turned = stock;
        Ok(())
    }

    /// Close the run of turning a replay is in.
    fn settle(&mut self) -> Result<(), String> {
        if let Some((_, stock)) = self.replay.take() {
            self.run += 1;
            self.adopt(stock)?;
        }
        Ok(())
    }

    /// At the start position, up to what the words were rounded by.
    fn at_home(&self, what: &str) -> Result<(), String> {
        let [r, z] = self.job.turning.initial_position_mm;
        let off = distance(self.tip, [r, 0., z]);
        if off > self.job.tolerance_mm + JOINED {
            return Err(format!(
                "{what} with the tool at X {:.3} (radius), Y {:.3}, Z {:.3}: it must be parked at the start position (radius {r}, z {z}) first",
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
                self.tool = Some(tool.clone());
                self.tip = *position_after_mm;
                self.at_home(&format!("tool change to {tool:?}"))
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
        if let Some(tool) = self.lathe_tools.iter().find(|t| t.id == motion.tool) {
            // Every place of the move lies in the hull of these.
            let places: Vec<[f64; 2]> = match motion.curve {
                Curve::Line { .. } => vec![[start[2], start[0]], [end[2], end[0]]],
                _ => vec![
                    [bounds.min[2], bounds.min[0]],
                    [bounds.min[2], bounds.max[0]],
                    [bounds.max[2], bounds.min[0]],
                    [bounds.max[2], bounds.max[0]],
                ],
            };
            for piece in &tool.pieces {
                let swept = hull(
                    places
                        .iter()
                        .flat_map(|c| piece.iter().map(move |p| [p[0] + c[0], p[1] + c[1]]))
                        .collect(),
                );
                // The chuck is the lathe planner's own check.
                for body in self.bodies.iter().skip(1) {
                    if clear::least_radius(&swept, body.z)
                        .is_some_and(|r| r < body.r + self.job.tolerance_mm)
                    {
                        return Err(format!(
                            "the tool would touch {} near z {:.3} moving to radius {:.3}, z {:.3}",
                            body.name, body.z[0], end[0], end[2]
                        ));
                    }
                }
            }
        }
        if replay {
            if self.replay.is_none() {
                let ops = self
                    .runs
                    .get(self.run)
                    .cloned()
                    .ok_or("the job turns nothing more here")?;
                let job = self.job.turning_job(ops, &self.turned)?;
                let stock = TurnStock::new(job.stock.clone())?;
                self.replay = Some((TurnReplay::new(job)?, stock));
            }
            let known = self
                .runs
                .get(self.run)
                .is_some_and(|run| run.iter().any(|op| op.id() == motion.operation));
            if !known {
                return Err("the operation is not one of this run of turning".into());
            }
            if let Some((replay, stock)) = &mut self.replay {
                let delta = replay.motion(motion)?;
                stock.apply_with_nose(&delta.changes, &delta.rings, &delta.nose_rings)?;
            }
        }
        self.tip = end;
        self.last_turn = Some(motion.clone());
        Ok(())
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
    /// most in: the move, its pose, and whether it is plain three-axis work
    /// along the part's Z.
    fn stretches(
        &self,
        b: &MillBlock,
        station: Station,
    ) -> Result<Vec<(Motion, PoseMove, bool)>, String> {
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
            let (curve, frame, plain) = match station {
                Station::Radial => (off_diameter(&b.curve), self.radial_frame(b.c_rad[0]), false),
                Station::Axial if angle == 0. || flat_circle(&b.curve) => {
                    (turned_curve(&b.curve, angle), WorkFrame::identity(), true)
                }
                Station::Axial => (b.curve.clone(), turned_frame(angle), false),
            };
            let motion = motion(curve, AxisLaw::Fixed);
            let pose = PoseMove::of(&motion, &frame, tolerance, None)?;
            return Ok(vec![(motion, pose, plain)]);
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
                    Curve::Line {
                        start: kinematics.forward(&from, 0.).tip,
                        end: kinematics.forward(&to, 0.).tip,
                    },
                    AxisLaw::Joints {
                        from_rad: from.rotary_rad,
                        to_rad: to.rotary_rad,
                    },
                );
                let pose = PoseMove::of(
                    &motion,
                    &WorkFrame::identity(),
                    tolerance,
                    Some((kinematics, 0.)),
                )?;
                Ok((motion, pose, false))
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
        if self.outside(tool, &self.lines(&b.curve)?) {
            return Ok(true);
        }
        let Some(stock) = &self.milled else {
            return Ok(false);
        };
        for (motion, pose, plain) in self.stretches(b, station)? {
            let clear = if plain {
                stock.proves_clear(&tool.tool, &motion, self.job.sweep, self.cancel)?
            } else {
                stock.proves_clear_pose(&tool.tool, &pose, self.job.sweep, self.cancel)?
            };
            if !clear {
                return Ok(false);
            }
        }
        Ok(true)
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

        // The chuck and the other bodies about the spindle.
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
                return Err(format!(
                    "the tool may touch {} moving to X {:.3} (radius), Y {:.3}, Z {:.3}",
                    body.name, to[0], to[1], to[2]
                ));
            }
        }

        // The stock and the part. The cutter turning on the spindle's own
        // axis is a body of revolution about it: the work turning under it
        // meets nothing it has not met.
        let on_axis = still
            && turns
            && station == Station::Axial
            && metallic::hypot(from[0], from[1]) <= JOINED;
        if !on_axis {
            self.milled_stock()?;
            if b.kind.is_rapid() {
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
            } else {
                let stretches = self.stretches(b, station)?;
                let tool = &self.live_tools[k].tool;
                if let (Some(surface), Some(part)) = (&self.surface, &self.job.part) {
                    for (_, pose, _) in &stretches {
                        match surface.check_move(
                            tool,
                            pose,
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
                for (motion, pose, plain) in &stretches {
                    let delta = if *plain {
                        stock.preview_sweep(tool, motion, 1., self.job.sweep, self.cancel)?
                    } else {
                        stock.preview_sweep_pose(
                            tool,
                            motion,
                            pose,
                            1.,
                            self.job.sweep,
                            self.cancel,
                        )?
                    };
                    stock.apply_delta(&delta)?;
                }
            }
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
        Ok(())
    }
}
