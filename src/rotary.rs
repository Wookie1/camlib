//! Work round a rotary axis with the tool along the axis' radius: the
//! geometry every such operation shares, and the operations that read a mesh
//! (#4; `docs/multi-axis.md` 7.1 and 7.4-7.6, whose equation numbers are
//! cited here).
//!
//! A place of the tool is a [`Station`]: how far along the axis, the angle
//! round it, the tip's distance from it, and how far the tool stands beside
//! the radius it is parallel to. A straight move in those four is a straight
//! move of a machine's linear axes and one rotary joint (7.1). In the part it
//! is a helix with a turning tool axis, and it is written as a chain of moves
//! with a straight tip line and an axis turning at a constant rate
//! ([`AxisLaw::Turn`]), at equal shares of the straight move:
//!
//! - the ends of every piece are on the helix, so the joints there step
//!   equally and lowering finds the one straight joint move again;
//! - the tool axis turns at a constant rate about the rotary axis in both,
//!   so it is the same at every instant;
//! - only the tip is off, by at most the error of linear interpolation:
//!   an eighth of the largest second derivative over the piece. With the tip
//!   at `x e + r a(t) + s t'(t)` (outward `a`, round `t' = a'`), a piece that
//!   turns by `d` while `r` and `s` change by `dr` and `ds` has
//!   `|p''| <= (r + |s|) d^2 + 2 (|dr| + |ds|) d`. The pieces are cut until
//!   an eighth of that is within the stated chord error.
use crate::{
    dexel::{DexelGrid, DexelStock},
    kinematics::{PoseMove, PreparedKinematics},
    motion::{
        AxisLaw, Coolant, Curve, Event, MIN_LINE_MM, Motion, MoveKind, SpindleDirection, Vec3,
        WorkFrame,
    },
    pocket::ResidualStatus,
    stock::{CancelSignal, Stock},
    surface::{
        SurfaceMesh,
        oblique::{ObliqueSurface, PoseClearance},
    },
    tool::{CutterShape, PreparedAssembly, PreparedCutter, ToolAssembly, valid_id},
};
use serde::{Deserialize, Serialize};
use std::{
    collections::VecDeque,
    f64::consts::{FRAC_PI_2, TAU},
};

/// A stretch of a pass between two points of it, (along the axis, angle).
type Span = [[f64; 2]; 2];

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0], a[1]), a[2])
}
fn unit(a: Vec3) -> Vec3 {
    let n = norm(a);
    a.map(|v| v / n)
}

/// The line a part turns about, in the setup's coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryAxis {
    /// A point of the line: where distances along it are measured from.
    pub point_mm: Vec3,
    /// The line's unit direction: distances along it grow this way.
    pub direction: Vec3,
    /// The unit direction, square to the line, that angles are measured
    /// from.
    pub zero: Vec3,
}

/// A place of the tool round an axis (see the module's description).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Station {
    /// Along the axis from its point (mm).
    pub x: f64,
    /// The angle of the radius the tool is parallel to (rad), not brought
    /// into one turn.
    pub turn: f64,
    /// The tip's distance from the axis, measured along that radius (mm).
    pub r: f64,
    /// How far the tool stands beside that radius (mm, the way angles grow).
    pub side: f64,
}
impl Station {
    pub fn on_centre(x: f64, turn: f64, r: f64) -> Self {
        Self {
            x,
            turn,
            r,
            side: 0.,
        }
    }
    /// The place `s` of the way to `to` along the straight joint move.
    pub fn toward(&self, to: &Self, s: f64) -> Self {
        let mix = |a: f64, b: f64| a + s * (b - a);
        Self {
            x: mix(self.x, to.x),
            turn: mix(self.turn, to.turn),
            r: mix(self.r, to.r),
            side: mix(self.side, to.side),
        }
    }
}

/// A checked [`RotaryAxis`]. Angles grow so that (along the axis, round it,
/// outward) is right-handed: seen from outside, a plane drawn with x along
/// the axis and y round it reads as drawn, and a cutter climbs where it would
/// climb in the plane.
#[derive(Clone, Debug, PartialEq)]
pub struct RoundAxis {
    point: Vec3,
    along: Vec3,
    zero: Vec3,
    /// The direction angles grow in at angle zero.
    round: Vec3,
}

impl RotaryAxis {
    pub fn prepare(&self) -> Result<RoundAxis, String> {
        let numbers = [self.point_mm, self.direction, self.zero];
        if numbers
            .iter()
            .flatten()
            .any(|v| !v.is_finite() || v.abs() > 1e6)
        {
            return Err("the rotary axis needs a finite point and directions".into());
        }
        if [self.direction, self.zero]
            .iter()
            .any(|v| (norm(*v) - 1.).abs() > 1e-6)
            || dot(self.direction, self.zero).abs() > 1e-6
        {
            return Err(
                "the rotary axis needs a unit direction, and a unit zero direction square to it"
                    .into(),
            );
        }
        let along = unit(self.direction);
        let lean = dot(self.zero, along);
        let zero = unit(std::array::from_fn(|i| self.zero[i] - lean * along[i]));
        Ok(RoundAxis {
            point: self.point_mm,
            along,
            zero,
            round: unit(cross(zero, along)),
        })
    }
}
impl RoundAxis {
    /// The unit direction away from the axis at an angle: the tool's axis
    /// there, tip toward spindle.
    pub fn outward(&self, turn: f64) -> Vec3 {
        let (sin, cos) = metallic::sincos(turn);
        unit(std::array::from_fn(|i| {
            cos * self.zero[i] + sin * self.round[i]
        }))
    }
    /// A point of the axis.
    pub fn point(&self) -> Vec3 {
        self.point
    }
    /// The angle of a direction away from the axis.
    pub(crate) fn angle(&self, out: Vec3) -> f64 {
        metallic::atan2(dot(out, self.round), dot(out, self.zero))
    }
    /// The unit direction of the axis.
    pub fn direction(&self) -> Vec3 {
        self.along
    }
    /// The unit direction angles grow in, at an angle.
    pub fn round(&self, turn: f64) -> Vec3 {
        let (sin, cos) = metallic::sincos(turn);
        unit(std::array::from_fn(|i| {
            cos * self.round[i] - sin * self.zero[i]
        }))
    }
    /// The tip at a station.
    pub fn tip(&self, s: &Station) -> Vec3 {
        let (out, round) = (self.outward(s.turn), self.round(s.turn));
        std::array::from_fn(|i| {
            self.point[i] + s.x * self.along[i] + s.r * out[i] + s.side * round[i]
        })
    }
    /// The angle at which the tool is along the setup's +Z, where every
    /// setup starts and every operation here ends.
    fn up(&self) -> Result<f64, String> {
        if self.along[2].abs() > 1e-9 {
            return Err(format!(
                "the rotary axis is not square to the setup's tool axis (it leans {:.4}° to it): with one rotary joint the tool stays square to the axis, so give the setup a frame whose Z is square to it",
                metallic::asin(self.along[2].abs().min(1.)).to_degrees()
            ));
        }
        Ok(metallic::atan2(self.round[2], self.zero[2]))
    }
    /// The station of a tip with the tool along the setup's +Z.
    fn upright(&self, tip: Vec3) -> Result<Station, String> {
        let turn = self.up()?;
        let from = std::array::from_fn(|i| tip[i] - self.point[i]);
        Ok(Station {
            x: dot(from, self.along),
            turn,
            r: dot(from, self.outward(turn)),
            side: dot(from, self.round(turn)),
        })
    }
    /// Along the axis, the angle, and the distance from it of a point.
    pub fn locate(&self, p: Vec3) -> [f64; 3] {
        let from = std::array::from_fn(|i| p[i] - self.point[i]);
        let (a, b) = (dot(from, self.zero), dot(from, self.round));
        [
            dot(from, self.along),
            metallic::atan2(b, a),
            metallic::hypot(a, b),
        ]
    }
    /// The same line in the coordinates that `frame` places these in.
    pub(crate) fn placed(&self, frame: &WorkFrame) -> Self {
        let turn = |v: Vec3| -> Vec3 {
            let p = frame.to_design(v);
            std::array::from_fn(|i| p[i] - frame.origin_mm[i])
        };
        Self {
            point: frame.to_design(self.point),
            along: turn(self.along),
            zero: turn(self.zero),
            round: turn(self.round),
        }
    }
}

/// Writes straight joint moves round an axis as motions.
pub(crate) struct Writer {
    axis: RoundAxis,
    operation: String,
    tool: String,
    /// The tip is within this of the straight joint move.
    chord_mm: f64,
    next_id: u64,
    position: Vec3,
    pub(crate) at: Station,
    out: VecDeque<Motion>,
}
impl Writer {
    /// `initial`: the tip where the operation starts, the tool along +Z.
    pub(crate) fn new(
        axis: RoundAxis,
        operation: &str,
        tool: &str,
        chord_mm: f64,
        first_id: u64,
        initial: Vec3,
    ) -> Result<Self, String> {
        if first_id == 0 {
            return Err("motion ID budget exhausted".into());
        }
        if initial.iter().any(|v| !v.is_finite() || v.abs() > 1e6) {
            return Err(format!(
                "operation {operation}: start position must be finite"
            ));
        }
        let at = axis
            .upright(initial)
            .map_err(|e| format!("operation {operation}: {e}"))?;
        Ok(Self {
            axis,
            operation: operation.into(),
            tool: tool.into(),
            chord_mm,
            next_id: first_id,
            position: initial,
            at,
            out: VecDeque::new(),
        })
    }
    /// The line it writes round, and how far a move's straight tip may be
    /// from the straight joint move it is a piece of.
    pub(crate) fn about(&self) -> (&RoundAxis, f64) {
        (&self.axis, self.chord_mm)
    }
    fn law(&self, from: f64, to: f64) -> AxisLaw {
        let start = self.axis.outward(from);
        // Numeric safety: along +Z up to the rounding of a unit vector is
        // the program's own axis.
        if from == to && start[2] > 0. && metallic::hypot(start[0], start[1]) <= 1e-12 {
            return AxisLaw::Fixed;
        }
        // Angles grow against the right-hand rule about the axis (they grow
        // with it about its reverse).
        AxisLaw::Turn {
            start,
            about: self.axis.along.map(|v| -v),
            angle_rad: to - from,
        }
    }
    /// The motions of the straight joint move to `to`, not yet written.
    fn pieces(
        &self,
        to: &Station,
        kind: MoveKind,
        feed: Option<f64>,
    ) -> Result<Vec<Motion>, String> {
        let from = self.at;
        let turn = (to.turn - from.turn).abs();
        let shift = (to.r - from.r).abs() + (to.side - from.side).abs();
        let reach = from.r.abs().max(to.r.abs()) + from.side.abs().max(to.side.abs());
        let bend = reach * turn * turn + 2. * shift * turn;
        // A piece turns a quarter at most: far under the half turn at which
        // the shortest way from one tool axis to the next is not decided.
        let count = (bend / (8. * self.chord_mm))
            .sqrt()
            .max(turn / FRAC_PI_2)
            .ceil()
            .max(1.);
        if !count.is_finite() || count > 1e7 {
            return Err(format!(
                "operation {}: a move round the axis needs more than 10,000,000 pieces at a chord error of {} mm; raise tolerance_mm",
                self.operation, self.chord_mm
            ));
        }
        let count = count as usize;
        let mut out = Vec::with_capacity(count);
        let (mut start, mut turned) = (self.position, from.turn);
        for k in 1..=count {
            let place = if k == count {
                *to
            } else {
                from.toward(to, k as f64 / count as f64)
            };
            let end = self.axis.tip(&place);
            let step: Vec3 = std::array::from_fn(|i| end[i] - start[i]);
            // A line has a direction only above this length.
            if norm(step) < 2. * MIN_LINE_MM {
                continue;
            }
            out.push(Motion {
                id: self.next_id + out.len() as u64,
                operation: self.operation.clone(),
                tool: self.tool.clone(),
                kind,
                curve: Curve::Line { start, end },
                feed_mm_min: feed,
                axis: self.law(turned, place.turn),
            });
            start = end;
            turned = place.turn;
        }
        Ok(out)
    }
    fn take(&mut self, moves: Vec<Motion>, to: &Station) -> Result<(), String> {
        if let Some(last) = moves.last() {
            self.position = last.curve.end();
            self.next_id = last.id.checked_add(1).ok_or("motion ID budget exhausted")?;
            self.at = *to;
        }
        self.out.extend(moves);
        Ok(())
    }
    pub(crate) fn go(
        &mut self,
        to: Station,
        kind: MoveKind,
        feed: Option<f64>,
    ) -> Result<(), String> {
        let moves = self.pieces(&to, kind, feed)?;
        self.take(moves, &to)
    }
    pub(crate) fn rapid(&mut self, to: Station) -> Result<(), String> {
        self.go(to, MoveKind::Rapid, None)
    }
    /// The tip straight along the tool, to a distance from the axis.
    pub(crate) fn radial(
        &mut self,
        r: f64,
        kind: MoveKind,
        feed: Option<f64>,
    ) -> Result<(), String> {
        self.go(Station { r, ..self.at }, kind, feed)
    }
    /// The tool back along the setup's +Z over the axis, the short way round
    /// and no lower than `clear`.
    pub(crate) fn home(&mut self, clear: f64) -> Result<(), String> {
        if self.at.r < clear {
            self.radial(clear, MoveKind::Rapid, None)?;
        }
        let up = self.axis.up()?;
        self.rapid(Station {
            turn: up + TAU * ((self.at.turn - up) / TAU).round(),
            side: 0.,
            ..self.at
        })
    }
    /// Counts the tool's present angle whole turns on: the same place.
    pub(crate) fn renumber(&mut self, turns: f64) {
        self.at.turn += TAU * turns;
    }
    pub(crate) fn next(&mut self) -> Option<Motion> {
        self.out.pop_front()
    }
    /// The run made two moves of the one handed out last: those to come have
    /// ids one higher.
    pub(crate) fn split(&mut self) -> Result<(), String> {
        self.next_id = self
            .next_id
            .checked_add(1)
            .ok_or("motion ID budget exhausted")?;
        // Every one of them is below `next_id`.
        for m in &mut self.out {
            m.id += 1;
        }
        Ok(())
    }
}

/// The stretches of a program that are one straight move of a one-rotary
/// machine's joints each: a move of the tool round its axis is written as a
/// chain of moves at equal shares of it (the module's description), and this
/// finds the chain again from what it does to the joints. `frame` places the
/// program in the part; `gauge_length_mm` is the tool's. A move with a fixed
/// axis is a stretch of its own.
///
/// The joints at both ends of a stretch, joined by law P4, are the planned
/// motion itself (7.1), so a controller that moves joints needs one block for
/// it.
pub fn straight_runs(
    motions: &[Motion],
    frame: &WorkFrame,
    machine: &PreparedKinematics,
    gauge_length_mm: f64,
) -> Result<Vec<std::ops::Range<usize>>, String> {
    if machine.rotary() != 1 {
        return Err(format!(
            "a chain of moves round one axis is one straight joint move on a machine with one rotary joint; this one has {}",
            machine.rotary()
        ));
    }
    // What each move does to the linear joints and turns by: equal for the
    // moves of one chain.
    let steps = motions
        .iter()
        .map(|m| {
            let AxisLaw::Turn {
                about, angle_rad, ..
            } = m.axis
            else {
                return Ok(None);
            };
            let pose = PoseMove::of(m, frame, 0.1, None)?;
            let at = |s: f64| -> Result<Vec3, String> {
                let p = pose.pose(s)?;
                let solved = machine.solve_axis(p.axis, [0.; 2])?;
                let rotary = solved
                    .first()
                    .ok_or_else(|| machine.unreachable(p.axis))?
                    .rotary_rad;
                Ok(machine.linear(p.tip, &rotary, gauge_length_mm))
            };
            let (from, to) = (at(0.)?, at(1.)?);
            let shift: Vec3 = std::array::from_fn(|i| to[i] - from[i]);
            Ok(Some((about, angle_rad, shift)))
        })
        .collect::<Result<Vec<_>, String>>()?;
    let mut out: Vec<std::ops::Range<usize>> = vec![];
    for (k, step) in steps.iter().enumerate() {
        let goes_on = k > 0
            && match (step, &steps[k - 1]) {
                (Some((a, turn, shift)), Some((b, last, before))) => {
                    let (m, n) = (&motions[k], &motions[k - 1]);
                    // Numeric safety: the rounding of the kinematics at
                    // coordinates within a metre or so.
                    a == b
                        && *turn != 0.
                        && (turn - last).abs() <= 1e-9
                        && (0..3).all(|i| (shift[i] - before[i]).abs() <= 1e-8)
                        && m.kind == n.kind
                        && m.feed_mm_min == n.feed_mm_min
                        && m.operation == n.operation
                        && m.tool == n.tool
                        && m.curve.start() == n.curve.end()
                }
                _ => false,
            };
        match out.last_mut() {
            Some(run) if goes_on => run.end = k + 1,
            _ => out.push(k..k + 1),
        }
    }
    Ok(out)
}

pub(crate) fn start_events(
    tool: &str,
    [tool_number, length_register]: [u32; 2],
    work_offset: u8,
    position_after_mm: Vec3,
    rpm: f64,
    coolant: Coolant,
) -> Vec<Event> {
    vec![
        Event::WorkOffset {
            number: work_offset,
        },
        Event::ToolChange {
            tool: tool.into(),
            number: tool_number,
            length_register,
            position_after_mm,
        },
        Event::Spindle {
            rpm,
            direction: SpindleDirection::Cw,
        },
        Event::Coolant { mode: coolant },
    ]
}
pub(crate) fn stop_events() -> Vec<Event> {
    vec![
        Event::Coolant { mode: Coolant::Off },
        Event::Spindle {
            rpm: 0.,
            direction: SpindleDirection::Cw,
        },
    ]
}

/// The least distance from the axis at which a cutter on centre, its tip
/// `tip` from the axis, covers the radial line `turn` round from the tool's
/// and `x` along from it. None: the cutter does not reach that line.
///
/// The point at distance `r` on the line is `r cos(turn) - tip` above the tip
/// and `hypot(x, r sin(turn))` from the tool's axis. Its height less the
/// cutter's profile there is concave in `r` (the profile of a cutter that
/// widens upward is convex and does not fall), so it changes sign once
/// before its largest value.
pub(crate) fn covered_from(cutter: &PreparedCutter, tip: f64, x: f64, turn: f64) -> Option<f64> {
    let radius = cutter.definition().diameter_mm / 2.;
    let (x, turn) = (x.abs(), turn.abs());
    if x > radius || turn >= FRAC_PI_2 || tip <= 0. {
        return None;
    }
    let (sin, cos) = metallic::sincos(turn);
    let low = tip / cos;
    if metallic::hypot(x, low * sin) > radius {
        return None;
    }
    let over = |r: f64| {
        let across = metallic::hypot(x, r * sin).min(radius);
        r * cos - tip - cutter.tip_height_at_radius(across).unwrap_or(f64::INFINITY)
    };
    if over(low) >= 0. {
        return Some(low);
    }
    let widest = (tip + cutter.widest_height()) / cos;
    let side = if sin > 0. {
        ((radius - x) * (radius + x)).max(0.).sqrt() / sin
    } else {
        f64::INFINITY
    };
    let mut high = widest.min(side);
    if over(high) < 0. {
        // The line leaves the cutter's side below its full width: the
        // largest value of a concave function.
        let (mut a, mut b) = (low, high);
        for _ in 0..80 {
            let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
            if over(m) < over(n) {
                a = m;
            } else {
                b = n;
            }
        }
        high = (a + b) / 2.;
        if over(high) < 0. {
            return None;
        }
    }
    let mut under = low;
    for _ in 0..60 {
        let m = (under + high) / 2.;
        if over(m) >= 0. {
            high = m;
        } else {
            under = m;
        }
    }
    Some(high)
}

/// How far material may reach from a rotary axis, cell by cell of distance
/// along it and angle round it: an upper bound. What stands over empty space
/// is taken to fill it, as a height field does.
#[derive(Clone, Debug)]
pub struct RadialStock {
    start: f64,
    step: f64,
    columns: usize,
    turns: usize,
    top: Vec<f64>,
}
impl RadialStock {
    fn empty(x: [f64; 2], step: f64, reach: f64) -> Result<Self, String> {
        let columns = ((x[1] - x[0]) / step).ceil().max(1.);
        let turns = (TAU * reach / step).ceil().clamp(64., 7200.);
        if !(columns * turns).is_finite() || columns * turns > 1e9 {
            return Err("the stock round the rotary axis has too many cells; use a larger stock cell_size_mm".into());
        }
        let (columns, turns) = (columns as usize, turns as usize);
        crate::resources::check_memory(columns as u128 * turns as u128 * 8, "stock round an axis")?;
        Ok(Self {
            start: x[0],
            step,
            columns,
            turns,
            top: vec![0.; columns * turns],
        })
    }
    /// A full bar of a radius.
    fn bar(x: [f64; 2], step: f64, radius: f64) -> Result<Self, String> {
        let mut bar = Self::empty(x, step, radius)?;
        bar.top.fill(radius);
        Ok(bar)
    }
    /// The possible material of a run's solid stock, in whose coordinates
    /// `axis` is given. A cell counts only where all three ray grids allow
    /// material in it; it reaches as far as its farthest corner.
    pub(crate) fn read(
        stock: &DexelStock,
        axis: &RoundAxis,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let (grid, spec) = (stock.grid(), stock.spec());
        let (mut x, mut reach) = ([f64::INFINITY, f64::NEG_INFINITY], 0f64);
        for corner in 0..8 {
            let p = std::array::from_fn(|k| {
                if (corner >> k) & 1 == 1 {
                    spec.max_mm[k]
                } else {
                    spec.min_mm[k]
                }
            });
            let [along, _, r] = axis.locate(p);
            x = [x[0].min(along), x[1].max(along)];
            reach = reach.max(r);
        }
        let mut out = Self::empty(x, spec.cell_size_mm, reach)?;
        let [nx, ny, nz] = grid.cells;
        let half = grid.step_mm.map(|s| s / 2.);
        let wide = norm(half);
        let along_half: f64 = (0..3).map(|k| axis.along[k].abs() * half[k]).sum();
        let holds = |a: usize, index: usize, lo: f64, hi: f64| {
            stock.rays(a)[index]
                .possible
                .as_slice()
                .iter()
                .any(|s| s[0] < hi && s[1] > lo)
        };
        debug_assert_eq!(DexelGrid::cross(0), [1, 2]);
        for i in 0..nx {
            if cancel.is_cancelled() {
                return Err("reading the stock round the rotary axis cancelled".into());
            }
            let xs = [stock.cell_bound(0, i), stock.cell_bound(0, i + 1)];
            for j in 0..ny {
                let ys = [stock.cell_bound(1, j), stock.cell_bound(1, j + 1)];
                for k in 0..nz {
                    let zs = [stock.cell_bound(2, k), stock.cell_bound(2, k + 1)];
                    if !holds(2, j * nx + i, zs[0], zs[1])
                        || !holds(0, k * ny + j, xs[0], xs[1])
                        || !holds(1, i * nz + k, ys[0], ys[1])
                    {
                        continue;
                    }
                    let centre = [
                        (xs[0] + xs[1]) / 2.,
                        (ys[0] + ys[1]) / 2.,
                        (zs[0] + zs[1]) / 2.,
                    ];
                    let [along, turn, r] = axis.locate(centre);
                    // The distance from a line is convex: greatest at a
                    // corner.
                    let far = (0..8)
                        .map(|c| axis.locate([xs[c & 1], ys[(c >> 1) & 1], zs[(c >> 2) & 1]])[2])
                        .fold(0., f64::max);
                    let spread = if r > wide {
                        metallic::asin(wide / r)
                    } else {
                        TAU
                    };
                    out.raise(
                        [along - along_half, along + along_half],
                        [turn - spread, turn + spread],
                        far,
                    );
                }
            }
        }
        Ok(out)
    }
    fn columns_in(&self, x: [f64; 2]) -> std::ops::Range<usize> {
        let at = |v: f64| ((v - self.start) / self.step).floor();
        let lo = at(x[0]).max(0.);
        let hi = (at(x[1]) + 1.).min(self.columns as f64);
        if hi <= lo {
            return 0..0;
        }
        lo as usize..hi as usize
    }
    /// The angular cells that meet a range of angles, as indices to take
    /// modulo a turn.
    fn turns_in(&self, turn: [f64; 2]) -> std::ops::RangeInclusive<i64> {
        let w = TAU / self.turns as f64;
        let lo = (turn[0] / w).floor() as i64;
        let hi = (turn[1] / w).floor() as i64;
        lo..=hi.min(lo + self.turns as i64 - 1)
    }
    fn index(&self, column: usize, turn: i64) -> usize {
        column * self.turns + turn.rem_euclid(self.turns as i64) as usize
    }
    fn raise(&mut self, x: [f64; 2], turn: [f64; 2], to: f64) {
        for c in self.columns_in(x) {
            for t in self.turns_in(turn) {
                let i = self.index(c, t);
                self.top[i] = self.top[i].max(to);
            }
        }
    }
    /// The farthest material may reach within a patch.
    pub(crate) fn highest_within(&self, x: [f64; 2], turn: [f64; 2]) -> f64 {
        let mut top = 0f64;
        for c in self.columns_in(x) {
            for t in self.turns_in(turn) {
                top = top.max(self.top[self.index(c, t)]);
            }
        }
        top
    }
    pub(crate) fn highest(&self) -> f64 {
        self.top.iter().copied().fold(0., f64::max)
    }
    /// A cutter at a station reaches the cells within this angle.
    fn spread(cutter: &PreparedCutter, r: f64) -> f64 {
        metallic::asin((cutter.definition().diameter_mm / 2. / r.max(1e-9)).min(1.))
    }
    /// Whether the cutter on centre at `at` may cut material deeper than
    /// `guard`.
    fn cut_by(&self, cutter: &PreparedCutter, at: &Station, guard: f64) -> bool {
        let radius = cutter.definition().diameter_mm / 2.;
        let spread = Self::spread(cutter, at.r);
        let w = TAU / self.turns as f64;
        for c in self.columns_in([at.x - radius, at.x + radius]) {
            let middle = self.start + (c as f64 + 0.5) * self.step;
            let x = ((middle - at.x).abs() - self.step / 2.).max(0.);
            for t in self.turns_in([at.turn - spread, at.turn + spread]) {
                let top = self.top[self.index(c, t)];
                if top <= at.r + guard {
                    continue;
                }
                let turn = (((t as f64 + 0.5) * w - at.turn).abs() - w / 2.).max(0.);
                if covered_from(cutter, at.r, x, turn).is_some_and(|low| top > low + guard) {
                    return true;
                }
            }
        }
        false
    }
    /// Lowers every cell the cutter covers whole on its way from `from` to
    /// `to`, both on centre: to where its profile stands over the cell's
    /// farthest corner at one place of the way (any place gives a bound; the
    /// nearest is taken).
    fn cut(&mut self, cutter: &PreparedCutter, from: &Station, to: &Station) {
        let radius = cutter.definition().diameter_mm / 2.;
        let r = from.r.min(to.r);
        let spread = Self::spread(cutter, r);
        let w = TAU / self.turns as f64;
        let d = [to.x - from.x, r * (to.turn - from.turn)];
        let length = d[0] * d[0] + d[1] * d[1];
        let columns = self.columns_in([from.x.min(to.x) - radius, from.x.max(to.x) + radius]);
        let turns = self.turns_in([
            from.turn.min(to.turn) - spread,
            from.turn.max(to.turn) + spread,
        ]);
        for c in columns {
            let x = self.start + (c as f64 + 0.5) * self.step;
            for t in turns.clone() {
                let turn = (t as f64 + 0.5) * w;
                let s = if length > 0. {
                    (((x - from.x) * d[0] + r * (turn - from.turn) * d[1]) / length).clamp(0., 1.)
                } else {
                    0.
                };
                let at = from.toward(to, s);
                let low = covered_from(
                    cutter,
                    at.r,
                    (x - at.x).abs() + self.step / 2.,
                    (turn - at.turn).abs() + w / 2.,
                );
                if let Some(low) = low {
                    let i = self.index(c, t);
                    self.top[i] = self.top[i].min(low);
                }
            }
        }
    }
}

/// How far apart neighbouring finishing passes run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RotaryStepover {
    /// Along the surface from pass to pass.
    Distance { distance_mm: f64 },
    /// The ridge the cutter's own profile leaves between two passes, square
    /// to the surface.
    Scallop { height_mm: f64 },
}

/// The passes of rotary finishing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RotaryPattern {
    /// Round the part, one ring after another along the axis.
    Rings,
    /// Round the part in one continuous descent along the axis, with a whole
    /// ring at each end.
    Helix,
    /// Along the axis, one pass after another round the part.
    Along,
}
/// The rows of rotary roughing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RotaryRows {
    Rings,
    Along,
}

/// Finishing a closed mesh round a rotary axis, the cutter on centre
/// (7.5): the tip rides at the least distance from the axis at which the
/// cutter clears the part.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryFinishOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    pub surface: G,
    pub axis: RotaryAxis,
    pub pattern: RotaryPattern,
    pub stepover: RotaryStepover,
    /// Where the tool's centre runs along the axis.
    pub x_mm: [f64; 2],
    /// Where it runs round the axis. None: all the way round.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn_rad: Option<[f64; 2]>,
    /// The other way round (or along) for the first pass.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub reverse: bool,
    /// The tip goes no nearer the axis than this.
    pub floor_radius_mm: f64,
    pub allowance_mm: f64,
    /// How far above the part (and its allowance) the path may leave the
    /// cutter; it never takes it below.
    pub tolerance_mm: f64,
    /// Rapids round the part run at this distance from the axis.
    pub clearance_radius_mm: f64,
    /// Rapid approaches stop at this distance from the axis. None: at the
    /// clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_radius_mm: Option<f64>,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
}
impl<G> RotaryFinishOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<RotaryFinishOperation<H>, E> {
        Ok(RotaryFinishOperation {
            id: self.id,
            tool: self.tool,
            surface: f(self.surface)?,
            axis: self.axis,
            pattern: self.pattern,
            stepover: self.stepover,
            x_mm: self.x_mm,
            turn_rad: self.turn_rad,
            reverse: self.reverse,
            floor_radius_mm: self.floor_radius_mm,
            allowance_mm: self.allowance_mm,
            tolerance_mm: self.tolerance_mm,
            clearance_radius_mm: self.clearance_radius_mm,
            feed_radius_mm: self.feed_radius_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
            limits: self.limits,
        })
    }
}

/// Roughing a closed mesh round a rotary axis by levels of distance from it,
/// the cutter on centre (7.5). At a level the cutter runs at that distance,
/// or rides over the part where it does not fit so deep, and only where
/// stock may stand above it.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryRoughOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    pub surface: G,
    pub axis: RotaryAxis,
    pub rows: RotaryRows,
    /// Between neighbouring rows, at the stock's radius.
    pub stepover_mm: f64,
    /// Between levels, along the radius.
    pub stepdown_mm: f64,
    /// Where the tool's centre runs along the axis.
    pub x_mm: [f64; 2],
    /// Where it runs round the axis. None: all the way round.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn_rad: Option<[f64; 2]>,
    /// The other way round (or along) for the first row.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub reverse: bool,
    /// The stock's greatest distance from the axis: the first level is a
    /// stepdown below it.
    pub stock_radius_mm: f64,
    /// The tip goes no nearer the axis than this.
    pub floor_radius_mm: f64,
    pub allowance_mm: f64,
    /// How far above the part (and its allowance) the path may leave the
    /// cutter; it never takes it below.
    pub tolerance_mm: f64,
    pub clearance_radius_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_radius_mm: Option<f64>,
    /// The steepest the tool may ramp down along a row into material, to and
    /// fro. None: it plunges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_angle_rad: Option<f64>,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
}
impl<G> RotaryRoughOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<RotaryRoughOperation<H>, E> {
        Ok(RotaryRoughOperation {
            id: self.id,
            tool: self.tool,
            surface: f(self.surface)?,
            axis: self.axis,
            rows: self.rows,
            stepover_mm: self.stepover_mm,
            stepdown_mm: self.stepdown_mm,
            x_mm: self.x_mm,
            turn_rad: self.turn_rad,
            reverse: self.reverse,
            stock_radius_mm: self.stock_radius_mm,
            floor_radius_mm: self.floor_radius_mm,
            allowance_mm: self.allowance_mm,
            tolerance_mm: self.tolerance_mm,
            clearance_radius_mm: self.clearance_radius_mm,
            feed_radius_mm: self.feed_radius_mm,
            ramp_angle_rad: self.ramp_angle_rad,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
            limits: self.limits,
        })
    }
}

/// Why an avoid area or a containment is no use to a tool that turns.
pub(crate) const NO_LIMITS: &str = "an avoid area or a containment is a region of the setup's XY plane, which says nothing of a tool that turns round the part; leave the limits out here and keep the tool off by where it runs along and round the axis (clamps and chuck jaws are the machine model's to check)";

/// What both mesh operations check of their numbers.
struct Basics<'a> {
    what: &'static str,
    id: &'a str,
    tool: &'a str,
    x_mm: [f64; 2],
    turn_rad: Option<[f64; 2]>,
    floor: f64,
    allowance: f64,
    tolerance: f64,
    clearance: f64,
    feed_radius: Option<f64>,
    rates: [f64; 3],
    work_offset: u8,
    numbers: [u32; 2],
    limits: Option<&'a crate::limits::Limits>,
}
impl Basics<'_> {
    /// The distance from the axis where rapid approaches stop.
    fn check(&self, assembly: &ToolAssembly) -> Result<f64, String> {
        let cutter = &assembly.cutter;
        let feed = self.feed_radius.unwrap_or(self.clearance);
        let values = [
            self.x_mm[0],
            self.x_mm[1],
            self.floor,
            self.allowance,
            self.tolerance,
            self.clearance,
            feed,
        ];
        crate::heights::require(
            self.what,
            [
                (
                    valid_id(self.id),
                    format!("id {:?} is not a valid identifier", self.id),
                ),
                (
                    self.tool == assembly.id,
                    format!(
                        "tool {:?} does not match the assembly {:?}",
                        self.tool, assembly.id
                    ),
                ),
                (
                    self.limits.is_none_or(crate::limits::Limits::is_empty),
                    NO_LIMITS.into(),
                ),
                (
                    cutter.center_cutting
                        && cutter.shape.indexable().is_none()
                        && !cutter.shape.undercuts()
                        && !matches!(cutter.shape, CutterShape::Beam | CutterShape::Probe),
                    "the tool must be a centre-cutting milling cutter that does not narrow toward the spindle: it is fed straight down its own axis onto the part".into(),
                ),
                (
                    values.iter().all(|v| v.is_finite() && v.abs() <= 1e6),
                    "all numeric parameters must be finite".into(),
                ),
                (
                    self.x_mm[0] < self.x_mm[1],
                    format!("x_mm {:?} must be two distances along the axis, the lower first", self.x_mm),
                ),
                (
                    self.turn_rad.is_none_or(|t| {
                        t.iter().all(|v| v.is_finite() && v.abs() <= 1e4)
                            && t[0] < t[1]
                            && t[1] - t[0] <= TAU
                    }),
                    format!("turn_rad {:?} must be two angles, the lower first, at most a turn apart; leave it out for the whole way round", self.turn_rad),
                ),
                (
                    self.floor > 0.,
                    format!("floor_radius_mm {} must be positive: the tool may not reach the axis itself, where it has no direction", self.floor),
                ),
                (
                    self.allowance >= 0.,
                    "allowance_mm must not be negative".into(),
                ),
                (
                    (1e-4..=0.1).contains(&self.tolerance),
                    format!("tolerance_mm {} must be within 0.0001..0.1", self.tolerance),
                ),
                (
                    feed > self.floor && feed <= self.clearance,
                    format!("feed_radius_mm {feed} must be above floor_radius_mm {} and not above clearance_radius_mm {}", self.floor, self.clearance),
                ),
                (
                    self.rates.iter().all(|v| v.is_finite() && *v > 0.),
                    "feed_mm_min, plunge_mm_min and spindle_rpm must be positive".into(),
                ),
                (
                    (1..=9).contains(&self.work_offset),
                    format!("work_offset {} must be 1..9", self.work_offset),
                ),
                (
                    self.numbers.iter().all(|n| *n > 0),
                    "tool_number and length_register must be positive".into(),
                ),
            ],
        )?;
        Ok(feed)
    }
}

/// The tool, the mesh and the axis, and the least distance of the tip from
/// the axis anywhere.
struct Shape {
    surface: ObliqueSurface,
    tool: PreparedAssembly,
    axis: RoundAxis,
    /// Kept between the cutter and the mesh: the allowance, the mesh's own
    /// error, and half the tolerance, which the path's interpolation spends.
    keep: f64,
    floor: f64,
    tolerance: f64,
    /// The part's greatest distance from the axis.
    reach: f64,
}
/// A line of (along, angle) with the tip's distance from the axis at shares
/// of it. Two points at one share are a move along the tool.
type Profile = Vec<[f64; 2]>;

impl Shape {
    fn new(
        mesh: &SurfaceMesh,
        assembly: &ToolAssembly,
        axis: RoundAxis,
        allowance: f64,
        floor: f64,
        tolerance: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let reach = mesh
            .triangles
            .iter()
            .flatten()
            .map(|p| axis.locate(*p)[2])
            .fold(0., f64::max)
            + mesh.surface_error_mm;
        Ok(Self {
            surface: ObliqueSurface::new(mesh, cancel)?,
            tool: assembly.prepare()?,
            axis,
            keep: allowance + mesh.surface_error_mm + tolerance / 2.,
            floor,
            tolerance,
            reach,
        })
    }
    fn radius(&self) -> f64 {
        self.tool.cutter().definition().diameter_mm / 2.
    }
    /// The radial drop of 7.5 (never below the floor).
    fn height(&self, [x, turn]: [f64; 2]) -> Result<f64, String> {
        let base = self.axis.tip(&Station::on_centre(x, turn, 0.));
        let hit =
            self.surface
                .drop(self.tool.cutter(), base, self.axis.outward(turn), self.keep)?;
        Ok(hit.map_or(self.floor, |c| c.lift_mm.max(self.floor)))
    }
    /// No longer than the pass is on the stock.
    fn length(&self, from: [f64; 2], to: [f64; 2]) -> f64 {
        metallic::hypot(
            to[0] - from[0],
            self.reach.max(self.floor) * (to[1] - from[1]),
        )
    }
    /// The drop along a line of (along, angle), as straight moves within a
    /// quarter of the tolerance of it: halved until the middle of a stretch
    /// lies on the straight move twice running. The drop jumps where a wall
    /// comes to the cutter's side; a stretch that is short and still off is
    /// gone over, up on the low side and down on the other.
    fn follow(
        &self,
        from: [f64; 2],
        to: [f64; 2],
        cancel: &impl CancelSignal,
    ) -> Result<Profile, String> {
        let length = self.length(from, to);
        let count = (length / (self.radius() / 2.)).ceil().clamp(2., 1e6) as usize;
        let mut points = vec![[0., self.height(from)?]];
        for k in 0..count {
            if cancel.is_cancelled() {
                return Err("rotary planning cancelled".into());
            }
            let s = (k + 1) as f64 / count as f64;
            let end = [s, self.height(mix(from, to, s))?];
            let start = points[points.len() - 1];
            self.refine([from, to], length, [start, end], false, &mut points)?;
        }
        Ok(join(&points, self.tolerance / 8.))
    }
    fn refine(
        &self,
        line: [[f64; 2]; 2],
        length: f64,
        [a, b]: [[f64; 2]; 2],
        passed: bool,
        out: &mut Profile,
    ) -> Result<(), String> {
        let s = (a[0] + b[0]) / 2.;
        let m = [s, self.height(mix(line[0], line[1], s))?];
        let on = (m[1] - (a[1] + b[1]) / 2.).abs() <= self.tolerance / 8.;
        let short = (b[0] - a[0]) * length <= self.tolerance;
        if on && (passed || short) {
            out.push(b);
        } else if short {
            let top = a[1].max(b[1]).max(m[1]);
            if top > a[1] {
                out.push([a[0], top]);
            }
            if top > b[1] {
                out.push([b[0], top]);
            }
            out.push(b);
        } else {
            self.refine(line, length, [a, m], on, out)?;
            self.refine(line, length, [m, b], on, out)?;
        }
        Ok(())
    }
}
fn mix(from: [f64; 2], to: [f64; 2], s: f64) -> [f64; 2] {
    if s == 1. {
        return to;
    }
    [
        from[0] + s * (to[0] - from[0]),
        from[1] + s * (to[1] - from[1]),
    ]
}
/// The fewest of the points whose straight moves pass within `tolerance` of
/// all of them (each move is as long as it can be made from its start). A
/// move along the tool is kept as it is.
fn join(points: &[[f64; 2]], tolerance: f64) -> Profile {
    let mut out = vec![points[0]];
    let mut i = 0;
    while i + 1 < points.len() {
        let a = points[i];
        let mut last = i + 1;
        let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
        let mut k = i + 1;
        while k < points.len() && points[k][0] > points[k - 1][0] {
            let run = points[k][0] - a[0];
            let slope = (points[k][1] - a[1]) / run;
            if slope >= low && slope <= high {
                last = k;
            }
            low = low.max((points[k][1] - tolerance - a[1]) / run);
            high = high.min((points[k][1] + tolerance - a[1]) / run);
            if low > high {
                break;
            }
            k += 1;
        }
        out.push(points[last]);
        i = last;
    }
    out
}

/// The ridge two passes leave between them, square to the surface: the
/// cutter's lower profile seen along the pass, at one place and `step` along
/// and `rise` up from it, over the line that touches both from below. Each
/// profile is convex, so the two cross once between the places they touch the
/// line.
fn ridge(cutter: &PreparedCutter, step: f64, rise: f64) -> f64 {
    let radius = cutter.definition().diameter_mm / 2.;
    let slope = rise / step;
    let profile = |y: f64| {
        if y.abs() > radius {
            f64::INFINITY
        } else {
            cutter
                .tip_height_at_radius(y.abs())
                .unwrap_or(f64::INFINITY)
        }
    };
    // Where the line touches the first place's profile.
    let above = |y: f64| profile(y) - slope * y;
    let (mut a, mut b) = (-radius, radius);
    for _ in 0..80 {
        let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
        if above(m) <= above(n) {
            b = n;
        } else {
            a = m;
        }
    }
    let touch = (a + b) / 2.;
    let base = above(touch);
    // Where the two profiles cross: the first rises over the second.
    let (mut a, mut b) = (touch, touch + step);
    for _ in 0..80 {
        let m = (a + b) / 2.;
        if profile(m) <= profile(m - step) + rise {
            a = m;
        } else {
            b = m;
        }
    }
    // Where a profile jumps (a flat end's flank) the ridge is the higher side.
    let top = |y: f64| profile(y).min(profile(y - step) + rise) - slope * y;
    ((top(a).max(top(b)) - base) / metallic::hypot(1., slope)).max(0.)
}
/// The largest value up to `most` for which `fits` holds, `fits` failing for
/// good above it.
fn largest(most: f64, fits: impl Fn(f64) -> bool) -> f64 {
    if fits(most) {
        return most;
    }
    let (mut low, mut high) = (0., most);
    for _ in 0..60 {
        let m = (low + high) / 2.;
        if fits(m) {
            low = m;
        } else {
            high = m;
        }
    }
    low
}

#[derive(Debug, Serialize)]
pub struct RotaryFinishReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub passes: usize,
    /// The widest step between passes: mm along the axis, or radians round
    /// it for passes along it.
    pub largest_step: f64,
    /// The tip's least and greatest distance from the axis over the cuts.
    pub tip_radius_mm: [f64; 2],
    pub moves: usize,
    /// Moves the planner could not prove clear of the part; the run's own
    /// check names each.
    pub unproven_moves: usize,
    pub machining_scope: &'static str,
}
pub struct RotaryFinishPlan {
    op: RotaryFinishOperation,
    shape: Shape,
    writer: Writer,
    initial: Vec3,
    feed_radius: f64,
    /// Straight lines of (along, angle), in order.
    passes: Vec<[[f64; 2]; 2]>,
    next: usize,
    drained: bool,
    report: RotaryFinishReport,
}
/// A failed proof halves its move at most this many times (each half with
/// its own drop in the middle).
const PROOF_SPLITS: u32 = 6;
/// The proof's budget for one move.
const PROOF_TESTS: usize = 200_000;

impl RotaryFinishPlan {
    pub fn prepare(
        op: RotaryFinishOperation,
        assembly: &ToolAssembly,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let feed_radius = Basics {
            what: "rotary finishing",
            id: &op.id,
            tool: &op.tool,
            x_mm: op.x_mm,
            turn_rad: op.turn_rad,
            floor: op.floor_radius_mm,
            allowance: op.allowance_mm,
            tolerance: op.tolerance_mm,
            clearance: op.clearance_radius_mm,
            feed_radius: op.feed_radius_mm,
            rates: [op.feed_mm_min, op.plunge_mm_min, op.spindle_rpm],
            work_offset: op.work_offset,
            numbers: [op.tool_number, op.length_register],
            limits: op.limits.as_ref(),
        }
        .check(assembly)?;
        let axis = op.axis.prepare().map_err(|e| format!("{}: {e}", op.id))?;
        let writer = Writer::new(
            axis.clone(),
            &op.id,
            &op.tool,
            op.tolerance_mm / 4.,
            first_id,
            initial,
        )?;
        let shape = Shape::new(
            &op.surface,
            assembly,
            axis,
            op.allowance_mm,
            op.floor_radius_mm,
            op.tolerance_mm,
            cancel,
        )?;
        starts_clear(&op.id, &writer, op.clearance_radius_mm)?;
        clears(&op.id, feed_radius, shape.reach + shape.keep, "the part")?;
        let (passes, largest_step) = Self::passes(&op, &shape, writer.at.turn, cancel)?;
        Ok(Self {
            report: RotaryFinishReport {
                strategy: match op.pattern {
                    RotaryPattern::Rings => "rotary_finish_rings",
                    RotaryPattern::Helix => "rotary_finish_helix",
                    RotaryPattern::Along => "rotary_finish_along",
                },
                geometric_residual_status: ResidualStatus::Pending,
                passes: passes.len(),
                largest_step,
                tip_radius_mm: [f64::INFINITY, 0.],
                moves: 0,
                unproven_moves: 0,
                machining_scope: "the part as a tool along the rotary axis' radius reaches it; what no radius sees stays as stock",
            },
            op,
            shape,
            writer,
            initial,
            feed_radius,
            passes,
            next: 0,
            drained: false,
        })
    }
    /// The lines the passes follow, and the widest step between them.
    fn passes(
        op: &RotaryFinishOperation,
        shape: &Shape,
        up: f64,
        cancel: &impl CancelSignal,
    ) -> Result<(Vec<Span>, f64), String> {
        let cutter = shape.tool.cutter();
        let radius = shape.radius();
        let whole = op.turn_rad.is_none();
        let [t0, t1] = op.turn_rad.unwrap_or([up, up + TAU]);
        let [x0, x1] = op.x_mm;
        let refuse = |why: String| Err(format!("{}: {why}", op.id));
        match op.stepover {
            RotaryStepover::Distance { distance_mm }
                if !(distance_mm > op.tolerance_mm && distance_mm <= 2. * radius) =>
            {
                return refuse(format!(
                    "stepover distance_mm {distance_mm} must be above the tolerance and at most the cutter's diameter {}",
                    2. * radius
                ));
            }
            RotaryStepover::Scallop { height_mm } if !(height_mm > 0. && height_mm < radius) => {
                return refuse(format!(
                    "stepover height_mm {height_mm} must be positive and below the cutter's radius {radius}"
                ));
            }
            _ => {}
        }
        // Samples across a pass decide how far the next one may be.
        const ACROSS: usize = 48;
        let reach = shape.reach.max(op.floor_radius_mm);
        let mut widest = 0f64;
        // Steps from one pass to the next until every sample fits; a wall
        // the passes run along never does, and is stepped to at a sixteenth
        // of the full step.
        let mut stations = |range: [f64; 2],
                            full: f64,
                            line: &dyn Fn(f64, f64) -> [f64; 2],
                            fits: &dyn Fn(f64, f64) -> bool|
         -> Result<Vec<f64>, String> {
            let heights = |at: f64| {
                (0..ACROSS)
                    .map(|k| shape.height(line(at, (k as f64 + 0.5) / ACROSS as f64)))
                    .collect::<Result<Vec<f64>, String>>()
            };
            let mut at = range[0];
            let mut here = heights(at)?;
            let mut out = vec![at];
            while at < range[1] {
                if cancel.is_cancelled() {
                    return Err("rotary planning cancelled".into());
                }
                let left = range[1] - at;
                let mut step = full.min(left);
                let next = loop {
                    let there = heights(at + step)?;
                    let fit = here.iter().zip(&there).all(|(a, b)| fits(step, b - a));
                    if fit || step <= full / 16. {
                        break there;
                    }
                    step = (step * 0.75).max(full / 16.);
                };
                widest = widest.max(step);
                // The last step ends the range exactly.
                at = if step == left { range[1] } else { at + step };
                here = next;
                out.push(at);
            }
            Ok(out)
        };
        let way = |a: f64, b: f64, back: bool| if back { [b, a] } else { [a, b] };
        let mut out = vec![];
        match op.pattern {
            RotaryPattern::Rings | RotaryPattern::Helix => {
                if op.pattern == RotaryPattern::Helix && !whole {
                    return refuse(
                        "a helix goes all the way round: leave turn_rad out, or finish the part of the turn in rings".into(),
                    );
                }
                let line = |x: f64, s: f64| [x, t0 + s * (t1 - t0)];
                let xs = match op.stepover {
                    RotaryStepover::Distance { distance_mm } => {
                        stations([x0, x1], distance_mm, &line, &|step, rise| {
                            // Up to the rounding of the drops.
                            metallic::hypot(step, rise) <= distance_mm * (1. + 1e-9)
                        })?
                    }
                    RotaryStepover::Scallop { height_mm } => {
                        // A flat end leaves no ridge between rings a whole
                        // diameter apart; a cutter radius keeps them lapped,
                        // the rule every pocket here has.
                        let full = largest(radius, |d| ridge(cutter, d, 0.) <= height_mm);
                        stations([x0, x1], full, &line, &|step, rise| {
                            ridge(cutter, step, rise) <= height_mm * (1. + 1e-6)
                        })?
                    }
                };
                let sense = if op.reverse { -TAU } else { TAU };
                if op.pattern == RotaryPattern::Helix {
                    let mut turn = t0;
                    out.push([[xs[0], turn], [xs[0], turn + sense]]);
                    for pair in xs.windows(2) {
                        turn += sense;
                        out.push([[pair[0], turn], [pair[1], turn + sense]]);
                    }
                    turn += sense;
                    let last = xs[xs.len() - 1];
                    out.push([[last, turn], [last, turn + sense]]);
                } else {
                    for (k, x) in xs.iter().enumerate() {
                        let [a, b] = if whole {
                            // Every ring the same way: the angle keeps
                            // growing and nothing is unwound.
                            let start = t0 + k as f64 * sense;
                            [start, start + sense]
                        } else {
                            way(t0, t1, (k % 2 == 1) != op.reverse)
                        };
                        out.push([[*x, a], [*x, b]]);
                    }
                }
            }
            RotaryPattern::Along => {
                let line = |turn: f64, s: f64| [x0 + s * (x1 - x0), turn];
                let full = match op.stepover {
                    RotaryStepover::Distance { distance_mm } => distance_mm / reach,
                    // (7.4) for a flat end, and the crossing of any other
                    // profile with the radius half way between two passes.
                    RotaryStepover::Scallop { height_mm } => {
                        let most = 2. * metallic::asin((radius / reach).min(1.));
                        largest(most, |step| {
                            covered_from(cutter, reach, 0., step / 2.)
                                .is_some_and(|r| r - reach <= height_mm)
                        })
                    }
                };
                if full <= 0. {
                    return refuse(
                        "no step round the part leaves so low a ridge with this cutter".into(),
                    );
                }
                let mut turns = stations([t0, t1], full, &line, &|step, rise| {
                    metallic::hypot(reach * step, rise) <= reach * full * (1. + 1e-9)
                })?;
                if whole {
                    // The pass a turn on is the first one.
                    turns.pop();
                }
                for (k, turn) in turns.iter().enumerate() {
                    let [a, b] = way(x0, x1, (k % 2 == 1) != op.reverse);
                    out.push([[a, *turn], [b, *turn]]);
                }
            }
        }
        Ok((out, widest))
    }
    pub fn report(&self) -> &RotaryFinishReport {
        &self.report
    }
    pub fn progress(&self) -> crate::progress::Planned {
        crate::progress::Planned::Passes {
            done: self.next,
            total: self.passes.len(),
        }
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        start_events(
            &self.op.tool,
            [self.op.tool_number, self.op.length_register],
            self.op.work_offset,
            self.initial,
            self.op.spindle_rpm,
            self.op.coolant,
        )
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        stop_events()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("rotary report cancelled".into());
        }
        if !self.drained {
            return Err("drain committed rotary finishing motions first".into());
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
    /// The run's solid stock: nothing of it may stand where the rapids run.
    pub(crate) fn read_solid(
        &mut self,
        stock: &DexelStock,
        frame: &WorkFrame,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let read = RadialStock::read(stock, &self.shape.axis.placed(frame), cancel)?;
        clears(&self.op.id, self.feed_radius, read.highest(), "the stock")
    }
    /// Cuts to a station, each written piece proven clear of the part; a
    /// move that is not is halved, with the drop at its middle.
    fn proven(
        &mut self,
        to: Station,
        splits: u32,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let moves = self
            .writer
            .pieces(&to, MoveKind::Cut, Some(self.op.feed_mm_min))?;
        let from = self.writer.at;
        // A move along the tool itself has no middle to drop at.
        let whole = splits == 0 || (from.x == to.x && from.turn == to.turn);
        let mut unproven = 0;
        for m in &moves {
            let pose = PoseMove::of(m, &WorkFrame::identity(), self.op.tolerance_mm, None)?;
            let found = self.shape.surface.check_move(
                &self.shape.tool,
                &pose,
                self.op.tolerance_mm,
                0.,
                PROOF_TESTS,
                cancel,
            )?;
            if !matches!(found, PoseClearance::Clear) {
                unproven += 1;
                if !whole {
                    break;
                }
            }
        }
        if unproven == 0 || whole {
            self.report.unproven_moves += unproven;
            for s in [&from, &to] {
                let [low, high] = self.report.tip_radius_mm;
                self.report.tip_radius_mm = [low.min(s.r), high.max(s.r)];
            }
            return self.writer.take(moves, &to);
        }
        let middle = from.toward(&to, 0.5);
        let r = self.shape.height([middle.x, middle.turn])?.max(middle.r);
        self.proven(Station { r, ..middle }, splits - 1, cancel)?;
        self.proven(to, splits - 1, cancel)
    }
    fn follow(
        &mut self,
        from: [f64; 2],
        to: [f64; 2],
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        for [s, r] in self.shape.follow(from, to, cancel)? {
            let [x, turn] = mix(from, to, s);
            self.proven(Station::on_centre(x, turn, r), PROOF_SPLITS, cancel)?;
        }
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        _stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        loop {
            if cancel.is_cancelled() {
                return Err("rotary finishing cancelled".into());
            }
            if let Some(m) = self.writer.next() {
                self.report.moves += 1;
                return Ok(Some(m));
            }
            if self.next > self.passes.len() {
                self.drained = true;
                return Ok(None);
            }
            let feed = Some(self.op.feed_mm_min);
            if self.next == self.passes.len() {
                self.writer
                    .radial(self.feed_radius, MoveKind::Retract, feed)?;
                self.writer
                    .radial(self.op.clearance_radius_mm, MoveKind::Rapid, None)?;
                self.writer.home(self.op.clearance_radius_mm)?;
            } else {
                let [from, to] = self.passes[self.next];
                if self.next == 0 {
                    over(&mut self.writer, from, self.op.clearance_radius_mm)?;
                    self.writer
                        .radial(self.feed_radius, MoveKind::Rapid, None)?;
                    let r = self.shape.height(from)?;
                    self.writer
                        .radial(r, MoveKind::Plunge, Some(self.op.plunge_mm_min))?;
                } else {
                    let at = [self.writer.at.x, self.writer.at.turn];
                    if at != from {
                        self.follow(at, from, cancel)?;
                    }
                }
                self.follow(from, to, cancel)?;
            }
            self.next += 1;
        }
    }
}

/// The tool must start above the clearance, as every operation does.
pub(crate) fn starts_clear(id: &str, writer: &Writer, clearance: f64) -> Result<(), String> {
    if writer.at.r < clearance {
        return Err(format!(
            "operation {id}: the tool starts {:.4} mm above the rotary axis, below the clearance radius {clearance}: start the setup higher, or lower the clearance radius (never below the stock's greatest distance from the axis)",
            writer.at.r
        ));
    }
    Ok(())
}
/// Rapids keep outside `reach`.
pub(crate) fn clears(id: &str, rapid: f64, reach: f64, what: &str) -> Result<(), String> {
    if rapid <= reach {
        return Err(format!(
            "operation {id}: {what} reaches {reach:.4} mm from the rotary axis, and rapid moves come as near as {rapid} mm; raise the clearance radius (and the feed radius, when given) above it"
        ));
    }
    Ok(())
}
/// Rapid to above a place: onto the centre at the tool's present height, then
/// along and round, then down to the clearance.
pub(crate) fn over(writer: &mut Writer, [x, turn]: [f64; 2], clearance: f64) -> Result<(), String> {
    let r = writer.at.r.max(clearance);
    if writer.at.r < r {
        writer.radial(r, MoveKind::Rapid, None)?;
    }
    writer.rapid(Station {
        side: 0.,
        ..writer.at
    })?;
    writer.rapid(Station::on_centre(x, turn, r))?;
    writer.radial(clearance, MoveKind::Rapid, None)
}

#[derive(Debug, Serialize)]
pub struct RotaryRoughReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub rows: usize,
    pub levels: usize,
    pub lowest_level_radius_mm: f64,
    /// The stock was read from the run's solid stock, not taken as a full
    /// bar of the stated radius.
    pub stock_read: bool,
    pub cuts: usize,
    /// Cuts entered straight down the tool into stock: all of them without a
    /// ramp angle, and with one those where the part climbs steeper than the
    /// ramp may fall.
    pub plunged_entries: usize,
    pub moves: usize,
    pub machining_scope: &'static str,
}
struct Row {
    from: [f64; 2],
    to: [f64; 2],
    length: f64,
    drop: Profile,
}
pub struct RotaryRoughPlan {
    op: RotaryRoughOperation,
    shape: Shape,
    writer: Writer,
    initial: Vec3,
    feed_radius: f64,
    stock: Option<RadialStock>,
    rows: Vec<Row>,
    /// The level being cut and its next row.
    level: f64,
    next: usize,
    /// The cutter fits below the present level somewhere.
    deeper: bool,
    stage: Stage,
    report: RotaryRoughReport,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    Start,
    Rows,
    End,
    Done,
}

impl RotaryRoughPlan {
    pub fn prepare(
        op: RotaryRoughOperation,
        assembly: &ToolAssembly,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let feed_radius = Basics {
            what: "rotary roughing",
            id: &op.id,
            tool: &op.tool,
            x_mm: op.x_mm,
            turn_rad: op.turn_rad,
            floor: op.floor_radius_mm,
            allowance: op.allowance_mm,
            tolerance: op.tolerance_mm,
            clearance: op.clearance_radius_mm,
            feed_radius: op.feed_radius_mm,
            rates: [op.feed_mm_min, op.plunge_mm_min, op.spindle_rpm],
            work_offset: op.work_offset,
            numbers: [op.tool_number, op.length_register],
            limits: op.limits.as_ref(),
        }
        .check(assembly)?;
        let radius = assembly.cutter.diameter_mm / 2.;
        let cutting = assembly.cutter.cutting_length_mm;
        crate::heights::require(
            "rotary roughing",
            [
                (
                    op.stepover_mm > op.tolerance_mm && op.stepover_mm <= radius,
                    format!(
                        "stepover_mm {} must be positive and not exceed the tool radius {radius}",
                        op.stepover_mm
                    ),
                ),
                (
                    op.stepdown_mm > op.tolerance_mm && op.stepdown_mm <= cutting,
                    format!(
                        "stepdown_mm {} must be positive and at most the cutting length {cutting}",
                        op.stepdown_mm
                    ),
                ),
                (
                    op.stock_radius_mm.is_finite() && op.stock_radius_mm > op.floor_radius_mm,
                    format!(
                        "stock_radius_mm {} must be above floor_radius_mm {}",
                        op.stock_radius_mm, op.floor_radius_mm
                    ),
                ),
                (
                    op.ramp_angle_rad
                        .is_none_or(|a| a.is_finite() && a > 0. && a < FRAC_PI_2),
                    "ramp_angle_rad must be above 0 and below a quarter turn".into(),
                ),
            ],
        )?;
        clears(&op.id, feed_radius, op.stock_radius_mm, "the stock")?;
        let axis = op.axis.prepare().map_err(|e| format!("{}: {e}", op.id))?;
        let writer = Writer::new(
            axis.clone(),
            &op.id,
            &op.tool,
            op.tolerance_mm / 4.,
            first_id,
            initial,
        )?;
        starts_clear(&op.id, &writer, op.clearance_radius_mm)?;
        let shape = Shape::new(
            &op.surface,
            assembly,
            axis,
            op.allowance_mm,
            op.floor_radius_mm,
            op.tolerance_mm,
            cancel,
        )?;
        clears(&op.id, feed_radius, shape.reach + shape.keep, "the part")?;
        let rows = Self::rows(&op, &shape, writer.at.turn, cancel)?;
        Ok(Self {
            report: RotaryRoughReport {
                strategy: match op.rows {
                    RotaryRows::Rings => "rotary_rough_rings",
                    RotaryRows::Along => "rotary_rough_along",
                },
                geometric_residual_status: ResidualStatus::Pending,
                rows: rows.len(),
                levels: 0,
                lowest_level_radius_mm: op.stock_radius_mm,
                stock_read: false,
                cuts: 0,
                plunged_entries: 0,
                moves: 0,
                machining_scope: "levels of distance from the axis, the cutter riding over the part where it does not fit so deep; what no radius sees stays as stock",
            },
            level: op.stock_radius_mm,
            op,
            shape,
            writer,
            initial,
            feed_radius,
            stock: None,
            rows,
            next: 0,
            deeper: true,
            stage: Stage::Start,
        })
    }
    fn rows(
        op: &RotaryRoughOperation,
        shape: &Shape,
        up: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Row>, String> {
        let whole = op.turn_rad.is_none();
        let [t0, t1] = op.turn_rad.unwrap_or([up, up + TAU]);
        let [x0, x1] = op.x_mm;
        let mut lines = vec![];
        let way = |a: f64, b: f64, back: bool| if back { [b, a] } else { [a, b] };
        match op.rows {
            RotaryRows::Rings => {
                let count = ((x1 - x0) / op.stepover_mm).ceil().max(1.) as usize;
                for k in 0..=count {
                    let x = x0 + (x1 - x0) * k as f64 / count as f64;
                    // Whole rings all run one way; parts of one to and fro.
                    let back = if whole {
                        op.reverse
                    } else {
                        (k % 2 == 1) != op.reverse
                    };
                    let [a, b] = way(t0, t1, back);
                    lines.push([[x, a], [x, b]]);
                }
            }
            RotaryRows::Along => {
                // At the stock's radius, where rows are farthest apart.
                let step = op.stepover_mm / op.stock_radius_mm;
                let count = ((t1 - t0) / step).ceil().max(1.) as usize;
                for k in 0..count + usize::from(!whole) {
                    let turn = t0 + (t1 - t0) * k as f64 / count as f64;
                    let [a, b] = way(x0, x1, (k % 2 == 1) != op.reverse);
                    lines.push([[a, turn], [b, turn]]);
                }
            }
        }
        lines
            .into_iter()
            .map(|[from, to]| {
                Ok(Row {
                    from,
                    to,
                    length: shape.length(from, to),
                    drop: shape.follow(from, to, cancel)?,
                })
            })
            .collect()
    }
    pub fn report(&self) -> &RotaryRoughReport {
        &self.report
    }
    pub fn progress(&self) -> crate::progress::Planned {
        let total = ((self.op.stock_radius_mm - self.op.floor_radius_mm) / self.op.stepdown_mm)
            .ceil()
            .max(1.) as usize;
        crate::progress::Planned::Layers {
            done: if self.stage == Stage::Done {
                total
            } else {
                self.report.levels.saturating_sub(1).min(total)
            },
            total,
        }
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        start_events(
            &self.op.tool,
            [self.op.tool_number, self.op.length_register],
            self.op.work_offset,
            self.initial,
            self.op.spindle_rpm,
            self.op.coolant,
        )
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        stop_events()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("rotary report cancelled".into());
        }
        if self.stage != Stage::Done {
            return Err("drain committed rotary roughing motions first".into());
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
    /// Rough what is left of the run's solid stock, not a full bar.
    pub(crate) fn read_solid(
        &mut self,
        stock: &DexelStock,
        frame: &WorkFrame,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.stage != Stage::Start {
            return Err(format!(
                "{}: the stock is read before the first move",
                self.op.id
            ));
        }
        let read = RadialStock::read(stock, &self.shape.axis.placed(frame), cancel)?;
        // A cell's corner may stand out of the material by the cell's own
        // diagonal.
        let stated = self.op.stock_radius_mm + 3f64.sqrt() * stock.spec().cell_size_mm;
        if read.highest() > stated {
            return Err(format!(
                "{}: the stock reaches {:.4} mm from the rotary axis, beyond stock_radius_mm {}: the first level would be cut deeper than stepdown_mm; state the stock's greatest distance from the axis",
                self.op.id,
                read.highest(),
                self.op.stock_radius_mm
            ));
        }
        clears(&self.op.id, self.feed_radius, read.highest(), "the stock")?;
        self.stock = Some(read);
        self.report.stock_read = true;
        Ok(())
    }
    /// A row at the present level: the drop, no nearer the axis than the
    /// level, in pieces at most a quarter of the cutter's width long.
    fn at_level(&mut self, row: usize) -> Vec<Station> {
        let level = self.level;
        let row = &self.rows[row];
        let mut points: Profile = vec![];
        for (k, p) in row.drop.iter().enumerate() {
            if p[1] < level - self.op.tolerance_mm {
                self.deeper = true;
            }
            if k > 0 {
                let q = row.drop[k - 1];
                // Where the drop crosses the level.
                if (q[1] - level) * (p[1] - level) < 0. && p[0] > q[0] {
                    let s = (level - q[1]) / (p[1] - q[1]);
                    points.push([q[0] + s * (p[0] - q[0]), level]);
                }
            }
            points.push([p[0], p[1].max(level)]);
        }
        let place = |p: [f64; 2]| {
            let [x, turn] = mix(row.from, row.to, p[0]);
            Station::on_centre(x, turn, p[1])
        };
        let piece = self.shape.radius() / 2.;
        let mut out = vec![place(points[0])];
        for pair in points.windows(2) {
            let (a, b) = (place(pair[0]), place(pair[1]));
            if a == b {
                continue;
            }
            let count = ((pair[1][0] - pair[0][0]) * row.length / piece)
                .ceil()
                .max(1.) as usize;
            for k in 1..count {
                out.push(a.toward(&b, k as f64 / count as f64));
            }
            out.push(b);
        }
        out
    }
    /// The stretches of a row that may cut something. Gaps the tool may as
    /// well run through (two cutters wide) are run through.
    fn stretches(&self, stations: &[Station]) -> Vec<[usize; 2]> {
        let Some(stock) = &self.stock else {
            return vec![];
        };
        let cutter = self.shape.tool.cutter();
        // A cell the cutter covered whole keeps the rounding of its bound.
        let guard = self.op.tolerance_mm;
        let hits: Vec<bool> = stations
            .iter()
            .map(|s| stock.cut_by(cutter, s, guard))
            .collect();
        let mut out: Vec<[usize; 2]> = vec![];
        // Pieces are half a radius long: eight to two cutters.
        const GAP: usize = 8;
        for k in 0..stations.len() - 1 {
            if !hits[k] && !hits[k + 1] {
                continue;
            }
            match out.last_mut() {
                Some(last) if k <= last[1] + GAP => last[1] = k + 1,
                _ => out.push([k, k + 1]),
            }
        }
        out
    }
    /// Down onto the first station of a stretch.
    fn enter(&mut self, stretch: &[Station], stock: &RadialStock) -> Result<(), String> {
        let first = stretch[0];
        let plunge = Some(self.op.plunge_mm_min);
        // The widest the tool is, at the greatest angle material no nearer
        // the axis than its tip can meet it.
        let wide = self
            .shape
            .radius()
            .max(self.shape.tool.definition().cutter.shank_diameter_mm / 2.);
        let spread = metallic::asin((wide / first.r).min(1.));
        let top = stock.highest_within(
            [first.x - wide, first.x + wide],
            [first.turn - spread, first.turn + spread],
        );
        // Approaches keep off the stock what the feed radius keeps off all
        // of it.
        let gap = self.feed_radius - self.op.stock_radius_mm;
        self.writer.rapid(Station::on_centre(
            first.x,
            first.turn,
            self.writer.at.r.max(self.feed_radius),
        ))?;
        let stop = (top.max(first.r) + gap).min(self.feed_radius);
        self.writer.radial(stop, MoveKind::Rapid, None)?;
        let drop = top - first.r;
        if let Some(angle) = self.op.ramp_angle_rad
            && drop > self.op.tolerance_mm
        {
            // Lengths over the stretch, square to the tool: what the row
            // itself climbs is no way to come down on. No longer than the
            // tool goes, which is never nearer the axis than the row.
            let mut far = vec![0.];
            for pair in stretch.windows(2) {
                let d = metallic::hypot(
                    pair[1].x - pair[0].x,
                    pair[0].r.min(pair[1].r) * (pair[1].turn - pair[0].turn),
                );
                far.push(far[far.len() - 1] + d);
            }
            let fall = metallic::tan(angle);
            // As far as the row climbs no steeper than the ramp may fall, so
            // every way back comes down to where the cut starts.
            let room = stretch
                .iter()
                .zip(&far)
                .take_while(|(s, l)| s.r <= first.r + **l * fall + 1e-9)
                .count();
            let (stretch, far) = (&stretch[..room], &far[..room]);
            let total = far[room - 1];
            if total <= self.op.tolerance_mm {
                self.report.plunged_entries += 1;
                return self.writer.go(first, MoveKind::Plunge, plunge);
            }
            let run = drop / fall;
            // To and fro in whole pairs of legs, so the ramp ends where the
            // cut starts.
            let pairs = (run / (2. * total)).ceil().max(1.);
            if !pairs.is_finite() || pairs > 1000. {
                return Err(format!(
                    "{}: a ramp of {:.3}° into {drop:.3} mm of stock near X{:.3} has only {total:.3} mm to run to and fro on; allow a steeper ramp_angle_rad, or leave it out to plunge",
                    self.op.id,
                    angle.to_degrees(),
                    first.x
                ));
            }
            self.writer.radial(top, MoveKind::Plunge, plunge)?;
            let leg = (run / (2. * pairs)).min(total);
            let at = |l: f64| {
                let past = far.partition_point(|f| *f <= l);
                let k = past.clamp(1, far.len() - 1);
                let share = (l - far[k - 1]) / (far[k] - far[k - 1]).max(1e-12);
                let mut place = stretch[k - 1].toward(&stretch[k], share.clamp(0., 1.));
                // Where the row goes along the tool, over the top of it.
                for s in &stretch[far.partition_point(|f| *f < l)..past] {
                    place.r = place.r.max(s.r);
                }
                place
            };
            let mut stops: Vec<f64> = far.iter().copied().filter(|f| *f < leg).collect();
            stops.push(leg);
            let (mut r, mut last) = (top, 0.);
            for _ in 0..pairs as usize {
                for l in stops.iter().chain(stops.iter().rev()).copied() {
                    let place = at(l);
                    r = (r - (l - last).abs() * fall).max(place.r);
                    last = l;
                    self.writer
                        .go(Station { r, ..place }, MoveKind::Plunge, plunge)?;
                }
            }
        } else if drop > self.op.tolerance_mm {
            self.report.plunged_entries += 1;
        }
        self.writer.go(first, MoveKind::Plunge, plunge)
    }
    fn cut_row(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let stations = self.at_level(self.next);
        for [a, b] in self.stretches(&stations) {
            if cancel.is_cancelled() {
                return Err("rotary roughing cancelled".into());
            }
            // The same places, by the turn the tool is at.
            let at = self.writer.at;
            let shift = TAU * ((at.turn - stations[a].turn) / TAU).round();
            let stretch: Vec<Station> = stations[a..=b]
                .iter()
                .map(|s| Station {
                    turn: s.turn + shift,
                    ..*s
                })
                .collect();
            let feed = Some(self.op.feed_mm_min);
            let mut stock = self.stock.take().ok_or("rotary roughing has no stock")?;
            let near = self
                .shape
                .length([at.x, at.turn], [stretch[0].x, stretch[0].turn])
                <= 2. * self.shape.radius();
            if at.r < self.feed_radius && near {
                // Across to the next row over the part, at this level.
                let (from, to) = ([at.x, at.turn], [stretch[0].x, stretch[0].turn]);
                for [s, r] in self.shape.follow(from, to, cancel)? {
                    let [x, turn] = mix(from, to, s);
                    let next = Station::on_centre(x, turn, r.max(self.level));
                    let last = self.writer.at;
                    self.writer.go(next, MoveKind::Cut, feed)?;
                    stock.cut(self.shape.tool.cutter(), &last, &next);
                }
            } else {
                if at.r < self.feed_radius {
                    self.writer
                        .radial(self.feed_radius, MoveKind::Retract, feed)?;
                }
                self.enter(&stretch, &stock)?;
            }
            for next in &stretch {
                let last = self.writer.at;
                self.writer.go(*next, MoveKind::Cut, feed)?;
                stock.cut(self.shape.tool.cutter(), &last, next);
            }
            self.report.cuts += 1;
            self.stock = Some(stock);
        }
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        view: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        loop {
            if cancel.is_cancelled() {
                return Err("rotary roughing cancelled".into());
            }
            if let Some(m) = self.writer.next() {
                self.report.moves += 1;
                return Ok(Some(m));
            }
            match self.stage {
                Stage::Start => {
                    if self.stock.is_none() {
                        let r = self.shape.radius();
                        self.stock = Some(RadialStock::bar(
                            [self.op.x_mm[0] - r, self.op.x_mm[1] + r],
                            view.spec().cell_size_mm,
                            self.op.stock_radius_mm,
                        )?);
                    }
                    let first = self.rows[0].from;
                    over(&mut self.writer, first, self.op.clearance_radius_mm)?;
                    self.writer
                        .radial(self.feed_radius, MoveKind::Rapid, None)?;
                    self.stage = Stage::Rows;
                    self.next = self.rows.len();
                }
                Stage::Rows if self.next == self.rows.len() => {
                    if !self.deeper || self.level <= self.op.floor_radius_mm {
                        self.stage = Stage::End;
                        continue;
                    }
                    // Down to a level is an entry, never a cut.
                    if self.writer.at.r < self.feed_radius {
                        self.writer.radial(
                            self.feed_radius,
                            MoveKind::Retract,
                            Some(self.op.feed_mm_min),
                        )?;
                    }
                    self.deeper = false;
                    self.next = 0;
                    self.level = (self.level - self.op.stepdown_mm).max(self.op.floor_radius_mm);
                    self.report.levels += 1;
                    self.report.lowest_level_radius_mm = self.level;
                }
                Stage::Rows => {
                    self.cut_row(cancel)?;
                    self.next += 1;
                }
                Stage::End => {
                    if self.writer.at.r < self.feed_radius {
                        self.writer.radial(
                            self.feed_radius,
                            MoveKind::Retract,
                            Some(self.op.feed_mm_min),
                        )?;
                    }
                    self.writer.home(self.op.clearance_radius_mm)?;
                    self.stage = Stage::Done;
                }
                Stage::Done => return Ok(None),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{Kinematics, RotaryJoint, Side, angle_between};
    use crate::tool::Cutter;

    fn cutter(shape: CutterShape, diameter: f64) -> PreparedCutter {
        Cutter {
            id: "c".into(),
            name: String::new(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: 20.,
            overall_length_mm: 60.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        }
        .prepare()
        .unwrap()
    }
    /// A rotary axis along +X through (0, 0, 5), angles from +Z.
    fn axis() -> RoundAxis {
        RotaryAxis {
            point_mm: [0., 0., 5.],
            direction: [1., 0., 0.],
            zero: [0., 0., 1.],
        }
        .prepare()
        .unwrap()
    }

    #[test]
    fn seen_from_outside_the_plane_is_not_mirrored() {
        // (along, round, outward) is right-handed: from above, +X along the
        // axis, +Y round it, so a small angle moves the tip to +Y.
        let a = axis();
        let p = a.tip(&Station::on_centre(2., 0.1, 10.));
        assert!((p[0] - 2.).abs() < 1e-12);
        assert!((p[1] - 10. * 0.1f64.sin()).abs() < 1e-12, "{p:?}");
        assert!((p[2] - 5. - 10. * 0.1f64.cos()).abs() < 1e-12);
        let [x, turn, r] = a.locate(p);
        assert!((x - 2.).abs() < 1e-12 && (turn - 0.1).abs() < 1e-12 && (r - 10.).abs() < 1e-12);
        assert!(
            RotaryAxis {
                point_mm: [0.; 3],
                direction: [1., 0., 0.],
                zero: [0.6, 0., 0.8],
            }
            .prepare()
            .is_err()
        );
        let leaning = RotaryAxis {
            point_mm: [0.; 3],
            direction: [0.8, 0., 0.6],
            zero: [-0.6, 0., 0.8],
        }
        .prepare()
        .unwrap();
        assert!(leaning.up().unwrap_err().contains("36.8699"));
    }

    #[test]
    fn a_straight_joint_move_is_chained_within_its_chord_error() {
        // Along, round, in and beside, all at once. Between the ends of each
        // written piece the true place is known: every coordinate of the
        // station is linear, so the joints of a one-rotary machine are.
        let machine = Kinematics {
            joints: vec![RotaryJoint {
                word: "A".into(),
                side: Side::Work,
                axis: [-1., 0., 0.],
                point_mm: [0., 0., 5.],
                travel_rad: None,
                wraps: true,
                max_rate_rad_s: 1.,
                max_acceleration_rad_s2: None,
            }],
            tool_axis: [0., 0., 1.],
            gauge_mm: [0.; 3],
            part_to_machine: WorkFrame::identity(),
            prefer: None,
        }
        .prepare()
        .unwrap();
        let (from, to) = (
            Station {
                x: 3.,
                turn: 0.4,
                r: 21.,
                side: 2.,
            },
            Station {
                x: -9.,
                turn: -7.5,
                r: 17.,
                side: -1.5,
            },
        );
        let mut w = Writer::new(axis(), "op", "t", 0.004, 7, [0., 0., 40.]).unwrap();
        w.rapid(from).unwrap();
        while w.next().is_some() {}
        let first = w.position;
        w.go(to, MoveKind::Cut, Some(300.)).unwrap();
        let mut moves = vec![];
        while let Some(m) = w.next() {
            m.validate_pose_feed(None).unwrap();
            moves.push(m);
        }
        let n = moves.len();
        assert_eq!(moves[0].curve.start(), first);
        // The chain is found again as the one straight joint move it is.
        assert_eq!(
            straight_runs(&moves, &WorkFrame::identity(), &machine, 60.).unwrap(),
            std::iter::once(0..n).collect::<Vec<_>>()
        );
        let (mut worst, mut joints) = (0f64, vec![]);
        for (k, m) in moves.iter().enumerate() {
            let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-6, None).unwrap();
            for j in 0..=8 {
                let s = f64::from(j) / 8.;
                let truth = from.toward(&to, (k as f64 + s) / n as f64);
                let p = pose.pose(s).unwrap();
                let q = axis().tip(&truth);
                worst = worst.max(norm(std::array::from_fn(|i| p.tip[i] - q[i])));
                assert!(angle_between(p.axis, axis().outward(truth.turn)) < 1e-9);
            }
            // One rotary joint puts the tool there: its value and the three
            // linear ones at the piece's end.
            let p = pose.pose(1.).unwrap();
            let s = machine.solve_axis(p.axis, [0.; 2]).unwrap()[0].rotary_rad;
            joints.push((s[0], machine.linear(p.tip, &s, 60.)));
        }
        assert!(worst <= 0.004 && worst > 0.002, "{worst}");
        // The joints step equally: the chain is one straight joint move.
        let step = |k: usize| {
            let (a, b) = (&joints[k], &joints[k + 1]);
            let turn = (b.0 - a.0).sin().atan2((b.0 - a.0).cos());
            [turn, b.1[0] - a.1[0], b.1[1] - a.1[1], b.1[2] - a.1[2]]
        };
        let one = step(0);
        for k in 1..n - 1 {
            for (a, b) in one.iter().zip(step(k)) {
                assert!((a - b).abs() < 1e-9, "piece {k}: {a} {b}");
            }
        }
        // Back over the axis the short way: a whole number of turns on.
        w.home(30.).unwrap();
        let mut last = None;
        while let Some(m) = w.next() {
            last = Some(m);
        }
        assert_eq!(w.at.turn, -TAU);
        let end = last.unwrap().curve.end();
        assert!(end[1].abs() < 1e-9 && (end[2] - 35.).abs() < 1e-9);
    }

    #[test]
    fn a_cutter_on_centre_covers_a_radius_from_its_profile_up() {
        // Flat: the plane at the tip, r / cos; nothing past the flank.
        let flat = cutter(CutterShape::Flat, 6.);
        let low = covered_from(&flat, 17., 0., 0.1).unwrap();
        assert!((low - 17. / 0.1f64.cos()).abs() < 1e-12);
        // 3 / 17 is the tangent of the last angle the end reaches.
        let last = (3f64 / 17.).atan();
        assert!(covered_from(&flat, 17., 0., last - 1e-9).is_some());
        assert!(covered_from(&flat, 17., 0., last + 1e-9).is_none());
        assert!(covered_from(&flat, 17., 3.1, 0.).is_none());
        // A ball: the near crossing of the line with a sphere of radius 3
        // whose centre is 20 from the axis.
        let ball = cutter(CutterShape::Ball, 6.);
        for (x, turn) in [(0f64, 0.05f64), (1.5, 0.08), (2.9, 0.01), (0., 0.1499)] {
            let c = 20. * turn.cos();
            let near = c - (9. - x * x - (20. * turn.sin()).powi(2)).sqrt();
            let low = covered_from(&ball, 17., x, turn).unwrap();
            assert!((low - near).abs() < 1e-9, "{x} {turn}: {low} {near}");
        }
        // 3 / 20 is the sine of the last angle the sphere reaches; beyond
        // it the shank above does not come lower than the profile allows.
        assert!(covered_from(&ball, 17., 0., 0.1506).is_none());
    }

    #[test]
    fn ridges_have_their_closed_forms() {
        // A ball on a flat: R - sqrt(R^2 - L^2 / 4). On a slope the step
        // along the surface is what counts, whichever way it rises.
        let ball = cutter(CutterShape::Ball, 6.);
        let h = |l: f64| 3. - (9. - l * l / 4.).sqrt();
        assert!((ridge(&ball, 1., 0.) - h(1.)).abs() < 1e-9);
        for rise in [0.75, -0.75] {
            assert!((ridge(&ball, 1., rise) - h(1.25)).abs() < 1e-7, "{rise}");
        }
        // A flat end up a slope b leaves steps: L sin b cos b, L the step
        // along it. Flat ends lapped on the level leave nothing.
        let flat = cutter(CutterShape::Flat, 6.);
        assert_eq!(ridge(&flat, 2., 0.), 0.);
        let (sin, cos) = (0.6, 0.8);
        assert!((ridge(&flat, cos, sin) - sin * cos).abs() < 1e-9);
        assert_eq!(ridge(&flat, 6.5, 0.), f64::INFINITY);
    }

    #[test]
    fn joined_points_stay_within_the_tolerance_and_keep_steps() {
        let mut points: Profile = (0..=100)
            .map(|k| {
                let s = f64::from(k) / 100.;
                [s, 10. + (3. * s).sin()]
            })
            .collect();
        // A wall in the middle: up along the tool at one place.
        points.insert(51, [0.5, 14.]);
        points.insert(52, [0.51, 14.]);
        let out = join(&points, 0.01);
        assert!(out.len() < 40);
        assert!(out.contains(&[0.5, 14.]) && out.contains(&[0.51, 14.]));
        for p in &points {
            let near = out
                .windows(2)
                .filter(|w| w[0][0] <= p[0] && p[0] <= w[1][0])
                .map(|w| {
                    if w[1][0] == w[0][0] {
                        let (a, b) = (w[0][1].min(w[1][1]), w[0][1].max(w[1][1]));
                        (a - p[1]).max(p[1] - b).max(0.)
                    } else {
                        let s = (p[0] - w[0][0]) / (w[1][0] - w[0][0]);
                        (w[0][1] + s * (w[1][1] - w[0][1]) - p[1]).abs()
                    }
                })
                .fold(f64::INFINITY, f64::min);
            assert!(near <= 0.01 + 1e-12, "{p:?} {near}");
        }
    }

    #[test]
    fn stock_round_the_axis_is_read_and_cut_as_bounds() {
        use crate::dexel::{DexelModel, DexelStockSpec};
        // A 20 x 20 bar along X, the axis through its middle.
        let stock = DexelStock::new(DexelStockSpec {
            version: 1,
            units: "mm".into(),
            model: DexelModel::TriDexel,
            min_mm: [0., -10., -5.],
            max_mm: [12., 10., 15.],
            cell_size_mm: 1.,
            max_rays: 100_000,
            max_intervals: 1_000_000,
            blank: None,
        })
        .unwrap();
        let mut s = RadialStock::read(&stock, &axis(), &crate::stock::NEVER).unwrap();
        // Never below the square, and above it by less than a cell and a
        // half (a cell's own corner, over the width of the cells it meets).
        for k in 0..720 {
            let turn = f64::from(k).to_radians() / 2.;
            let square = 10. / turn.sin().abs().max(turn.cos().abs());
            let top = s.highest_within([6., 6.], [turn, turn]);
            assert!(top >= square - 1e-9, "{k}: {top} {square}");
            assert!(top <= square + 2.5, "{k}: {top} {square}");
        }
        assert!((s.highest() - 200f64.sqrt()).abs() < 1e-9);
        assert_eq!(s.highest_within([13.5, 14.], [0., 1.]), 0.);
        // A flat cutter once along the top at radius 8: cells under its
        // middle come down to it, nothing comes below it, the bottom stays.
        let flat = cutter(CutterShape::Flat, 6.);
        let (a, b) = (
            Station::on_centre(-4., 0., 8.),
            Station::on_centre(16., 0., 8.),
        );
        assert!(s.cut_by(&flat, &Station::on_centre(6., 0., 8.), 0.01));
        s.cut(&flat, &a, &b);
        let top = s.highest_within([6., 6.], [0., 0.]);
        assert!((8. ..8.1).contains(&top), "{top}");
        assert!(s.top.iter().all(|t| *t >= 8.));
        assert!(s.highest_within([6., 6.], [3.1, 3.1]) >= 10.);
    }
}
