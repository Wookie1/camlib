//! Round the spindle's centre in the control's polar mode (#746).
//!
//! There C follows the tool round the axis: a path over the axis itself asks
//! it for half a turn on the spot, and the control's maker forbids it (Haas
//! lathe manual 96-8910 rev. T, p. 223: "Tool paths should never cross the
//! spindle centerline"). A path that passes the centre goes round it instead,
//! on a circle about it, wherever that is free:
//!
//! - a move through the air goes half round, the shorter way, and so does
//!   one that falls to a level through what the level then clears;
//! - a row that clears an area (a pocket's, a facing's) goes once and a half
//!   round. The cutter, of radius `r`, then sweeps all within `r + e` of the
//!   centre, `e` the circle's radius and `e <= r`: every place within `r` of
//!   the part of the row it replaces is, for that part lies within `e` of the
//!   centre. So nothing is left that the straight row would have cut, and it
//!   goes round only where the walls, their allowance and the operation's
//!   limits are farther from the centre than `r + e`.
//!
//! A path may turn on the centre too, or be let down there. The tool then
//! waits on the circle, goes down on it, and goes round to where the path
//! leaves it.
//!
//! Any other cut has a line of its own to keep, and is refused.
use super::{Lay, Planner, SAME, Seat, distance, nearest_to_axis, straight, turned, turned_curve};
use crate::{
    limits::{Limits, LinkGuard},
    motion::{Curve, Motion, Plane, Vec3},
    planar::{ConstructionOptions, PlanarRegion},
    pocket::Operation,
    stock::CancelSignal,
    tool::ToolAssembly,
};
use std::f64::consts::{PI, TAU};

/// A path this near the centre, in the job's tolerances, passes it: a block
/// is known to within one tolerance, and the checker asks for one more.
pub(super) const NEAR: f64 = 2.;
/// The least circle about the centre, in the job's tolerances: its chords,
/// one tolerance inside it, still keep off the centre by more than `NEAR`.
const LEAST: f64 = 4.;
/// The radius (mm) of the area an operation without walls may use.
const OPEN: f64 = 1e4;

/// Where an operation that clears an area may go round the centre.
#[derive(Default)]
pub(super) struct Beside {
    area: Option<Area>,
    /// The cutter's radius.
    radius: f64,
    /// The areas its moves between cuts keep out of.
    pub guard: Option<LinkGuard>,
    /// Moves that end on the centre, until one leaves it.
    held: Passage,
}
struct Area {
    region: PlanarRegion,
    limits: Option<Limits>,
    /// How far the cutter's centre keeps from the region's edge.
    inset: f64,
    tolerance_mm: f64,
    clockwise: bool,
}

impl Beside {
    pub fn of(op: &Operation, tool: &ToolAssembly, tolerance_mm: f64) -> Result<Self, String> {
        let radius = tool.cutter.diameter_mm / 2.;
        let area = match op {
            Operation::Pocket(op) => Some(Area {
                region: op.region.clone(),
                limits: op.limits.clone(),
                // What the passes along the walls are left is not touched.
                inset: radius
                    + op.radial_allowance_mm
                    + op.wall_passes
                        .as_ref()
                        .map_or(0., |w| w.count.saturating_sub(1) as f64 * w.stepover_mm),
                tolerance_mm,
                clockwise: op.boundary_clockwise.unwrap_or(false),
            }),
            // A plane with no walls: only the limits stand in the way.
            Operation::Facing(op) => Some(Area {
                region: PlanarRegion::circle(&op.id, [0., 0.], OPEN)?,
                limits: op.limits.clone(),
                inset: radius,
                tolerance_mm,
                clockwise: false,
            }),
            _ => None,
        };
        Ok(Self {
            area,
            radius,
            guard: LinkGuard::new(op.limits(), tool, tolerance_mm)?,
            held: vec![],
        })
    }

    /// How far from the centre the cutter's centre may go anywhere at `z`.
    fn room(&self, z: f64) -> Result<Option<(f64, bool)>, String> {
        let Some(area) = &self.area else {
            return Ok(None);
        };
        let options = ConstructionOptions {
            tolerance_mm: area.tolerance_mm,
        };
        // Limits that leave nothing here leave no room either.
        let region = match &area.limits {
            Some(limits) => limits.restrict_region(&area.region, z, area.tolerance_mm),
            None => Ok(area.region.clone()),
        };
        let Ok(region) = region else {
            return Ok(None);
        };
        let q = region.prepare(options)?.query([0., 0.])?;
        Ok(q.signed_clearance_mm
            .map(|d| (d - q.uncertainty_mm - area.inset, area.clockwise)))
    }
}

fn away(p: Vec3) -> f64 {
    metallic::hypot(p[0], p[1])
}

/// The part of a line, or of a circle square to Z, between two shares of it.
fn part(curve: &Curve, from: f64, to: f64) -> Curve {
    let at = |s: f64| place(curve, s);
    match *curve {
        Curve::Line { .. } => straight(at(from), at(to)),
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        } => Curve::Arc {
            start: at(from),
            end: at(to),
            center,
            plane,
            sweep_rad: sweep_rad * (to - from),
        },
        Curve::Helix {
            center,
            plane,
            sweep_rad,
            ..
        } => {
            let start = at(from);
            Curve::Helix {
                start,
                end: at(to),
                center: [center[0], center[1], start[2]],
                plane,
                sweep_rad: sweep_rad * (to - from),
            }
        }
    }
}
fn place(curve: &Curve, s: f64) -> Vec3 {
    let (a, b) = (curve.start(), curve.end());
    if s <= 0. {
        return a;
    }
    if s >= 1. {
        return b;
    }
    let z = a[2] + s * (b[2] - a[2]);
    match *curve {
        Curve::Line { .. } => [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), z],
        Curve::Arc {
            center, sweep_rad, ..
        }
        | Curve::Helix {
            center, sweep_rad, ..
        } => {
            let (sin, cos) = metallic::sincos(s * sweep_rad);
            let v = [a[0] - center[0], a[1] - center[1]];
            [
                center[0] + v[0] * cos - v[1] * sin,
                center[1] + v[0] * sin + v[1] * cos,
                z,
            ]
        }
    }
}

/// Whether a curve passes within `near` of the axis, where it does so in a
/// way the circle about the axis can replace: a line, or a circle square to Z
/// that is not about the axis itself.
fn passes(curve: &Curve, near: f64) -> bool {
    !inside(curve, near).is_empty()
}

/// The parts of a curve (shares of it, in order) that lie within `e` of the
/// axis. A circle that turns more than once comes by more than once. None for
/// a circle in another plane, or no wider than `e`.
fn inside(curve: &Curve, e: f64) -> Vec<[f64; 2]> {
    let clipped = |from: f64, to: f64| {
        let (from, to) = (from.max(0.), to.min(1.));
        (from <= to).then_some([from, to])
    };
    match *curve {
        Curve::Line { start: a, end: b } => {
            let off = nearest_to_axis(a, b);
            if off > e {
                return vec![];
            }
            let d = [b[0] - a[0], b[1] - a[1]];
            let length = metallic::hypot(d[0], d[1]);
            // Straight along the axis, beside it.
            if length < SAME {
                return vec![[0., 1.]];
            }
            let foot = -(a[0] * d[0] + a[1] * d[1]) / (length * length);
            let line = (a[0] * d[1] - a[1] * d[0]).abs() / length;
            let half = (e * e - line * line).max(0.).sqrt() / length;
            clipped(foot - half, foot + half).into_iter().collect()
        }
        Curve::Arc {
            start,
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            start,
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        } => {
            let v = [start[0] - center[0], start[1] - center[1]];
            let (radius, far) = (
                metallic::hypot(v[0], v[1]),
                metallic::hypot(center[0], center[1]),
            );
            // (A circle about the axis runs round it, never over it.)
            if (radius - far).abs() > e || radius <= e || far <= e || sweep_rad == 0. {
                return vec![];
            }
            let toward = metallic::atan2(-center[1], -center[0]) - metallic::atan2(v[1], v[0]);
            let first = (toward * sweep_rad.signum()).rem_euclid(TAU) - TAU;
            let cos = (radius * radius + far * far - e * e) / (2. * radius * far);
            let half = metallic::acos(cos.clamp(-1., 1.));
            let whole = sweep_rad.abs();
            let times = ((whole - first + half) / TAU).floor() as usize;
            (0..=times)
                .filter_map(|k| {
                    let at = first + k as f64 * TAU;
                    clipped((at - half) / whole, (at + half) / whole)
                })
                .collect()
        }
        _ => vec![],
    }
}

/// The circle's own path about the axis from `a` to `b`, both on it, turning
/// `sweep` from the one to the other: arcs of less than half a turn, falling
/// or rising evenly.
fn about(a: Vec3, b: Vec3, sweep: f64) -> Vec<Curve> {
    let n = (sweep.abs() / (0.75 * PI)).ceil().max(1.) as usize;
    let level = (b[2] - a[2]).abs() < SAME;
    let at = |k: usize| -> Vec3 {
        if k == 0 {
            return a;
        }
        if k == n {
            return b;
        }
        let s = k as f64 / n as f64;
        let p = turned(a, s * sweep);
        [p[0], p[1], a[2] + s * (b[2] - a[2])]
    };
    (0..n)
        .map(|k| {
            let (start, end) = (at(k), at(k + 1));
            let (plane, sweep_rad) = (Plane::Xy, sweep / n as f64);
            let center = [0., 0., start[2]];
            if level {
                Curve::Arc {
                    start,
                    end,
                    center,
                    plane,
                    sweep_rad,
                }
            } else {
                Curve::Helix {
                    start,
                    end,
                    center,
                    plane,
                    sweep_rad,
                }
            }
        })
        .collect()
}

/// The moves of one passage over the centre: the last of them alone ends off
/// it. (A helix may start on the centre, or a row of a pocket turn there.)
pub(super) type Passage = Vec<(Motion, Curve)>;

impl<C: CancelSignal> Planner<'_, C> {
    /// Take the next move in the polar mode. One that ends on the centre waits
    /// for those that follow, until one leaves it.
    pub(super) fn toward_the_centre(
        &mut self,
        motion: &Motion,
        seat: &Seat,
        curve: Curve,
    ) -> Result<(), String> {
        let least = LEAST * self.job.tolerance_mm;
        let waits = away(curve.end()) < least;
        self.beside.held.push((motion.clone(), curve));
        if waits {
            return Ok(());
        }
        let passage = std::mem::take(&mut self.beside.held);
        match self.circle(&passage)? {
            Some((e, clockwise)) => self.round_the_centre(seat, &passage, e, clockwise),
            // Off the centre, or refused for being on it.
            None => passage
                .into_iter()
                .try_for_each(|(motion, curve)| self.polar_block(&motion, seat, curve)),
        }
    }

    /// Nothing may be left waiting on the centre: what follows is no move.
    pub(super) fn off_the_centre(&mut self, seat: &Seat) -> Result<(), String> {
        std::mem::take(&mut self.beside.held)
            .into_iter()
            .try_for_each(|(motion, curve)| self.polar_block(&motion, seat, curve))
    }

    /// The circle that a passage goes round the centre on, and which way its
    /// cuts do. None where it does not pass, or may not go round.
    fn circle(&self, passage: &Passage) -> Result<Option<(f64, bool)>, String> {
        let tolerance = self.job.tolerance_mm;
        let (near, least) = (NEAR * tolerance, LEAST * tolerance);
        if !passage.iter().any(|(_, curve)| passes(curve, near)) {
            return Ok(None);
        }
        let mode = self.job.machine.polar.ok_or("no polar mode is declared")?;
        // Both ends of the passage are off the circle, or on it.
        let ends = [passage[0].1.start(), passage[passage.len() - 1].1.end()].map(away);
        // The cutter still covers the middle of it.
        let mut e = ends[0].min(ends[1]).min(self.beside.radius / 2.);
        let mut clockwise = false;
        for (motion, curve) in passage {
            // On this circle C keeps up with the feed.
            let feed = motion.feed_mm_min.unwrap_or(mode.traverse_feed_mm_min);
            e = e.min((feed / 60. / self.job.machine.c.max_rate_rad_s).max(least));
            if let Curve::Arc { start, center, .. } | Curve::Helix { start, center, .. } = curve {
                // A turn that comes to the centre stays a turn outside it.
                e = e.min(distance([start[0], start[1], center[2]], *center) / 2.);
            }
            if motion.feed_mm_min.is_some() {
                let z = curve.start()[2].min(curve.end()[2]);
                let Some((room, way)) = self.beside.room(z)? else {
                    return Ok(None);
                };
                (e, clockwise) = (e.min(room), way);
            }
        }
        Ok((e >= least).then_some((e, clockwise)))
    }

    /// A passage over the centre, round it on the circle of radius `e`.
    fn round_the_centre(
        &mut self,
        seat: &Seat,
        passage: &Passage,
        e: f64,
        clockwise: bool,
    ) -> Result<(), String> {
        // Where the tool stands on the circle while the plan is inside it, and
        // the level cut that came in there and has not gone round yet.
        let mut waits: Option<(Vec3, Option<&Motion>)> = None;
        for (motion, curve) in passage {
            let mut from = 0.;
            for [s, t] in inside(curve, e) {
                if waits.is_none() {
                    self.polar_part(motion, seat, curve, from, s)?;
                }
                let (a, b) = (place(curve, s), place(curve, t));
                let (at, mut cut) = waits.take().unwrap_or((a, None));
                from = t;
                let level = (b[2] - a[2]).abs() < SAME;
                if motion.feed_mm_min.is_some() && level {
                    cut = Some(motion);
                } else if let Some(cut) = cut.take() {
                    // What was cut on this level is cut all round before the
                    // tool leaves it.
                    let whole = if clockwise { -TAU } else { TAU };
                    for piece in about(at, at, whole) {
                        self.polar_block(cut, seat, piece)?;
                    }
                }
                if t >= 1. && away(b) < e - SAME {
                    // It goes on inside. What it does straight up or down, the
                    // tool does where it stands.
                    let to = [at[0], at[1], b[2]];
                    if !level {
                        self.polar_block(motion, seat, straight(at, to))?;
                    }
                    waits = Some((to, cut));
                    break;
                }
                for piece in self.way_round(motion, seat, at, b, cut.is_some(), clockwise)? {
                    self.polar_block(motion, seat, piece)?;
                }
            }
            if waits.is_none() {
                self.polar_part(motion, seat, curve, from, 1.)?;
            }
        }
        Ok(())
    }

    fn polar_part(
        &mut self,
        motion: &Motion,
        seat: &Seat,
        curve: &Curve,
        from: f64,
        to: f64,
    ) -> Result<(), String> {
        let piece = part(curve, from, to);
        // (A whole turn ends where it starts.)
        let still = match piece {
            Curve::Line { start, end } => distance(start, end) < SAME,
            Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. } => sweep_rad.abs() < SAME,
        };
        if still {
            return Ok(());
        }
        self.polar_block(motion, seat, piece)
    }

    /// Round the circle from `a` to `b`: a level cut once and a half, or as
    /// near it as `b` lies, any other move the shorter way that is free.
    fn way_round(
        &self,
        motion: &Motion,
        seat: &Seat,
        a: Vec3,
        b: Vec3,
        level: bool,
        clockwise: bool,
    ) -> Result<Vec<Curve>, String> {
        let turn = (metallic::atan2(b[1], b[0]) - metallic::atan2(a[1], a[0])).rem_euclid(TAU);
        if level {
            let sweep = if clockwise {
                turn - 2. * TAU
            } else {
                turn + TAU
            };
            return Ok(about(a, b, sweep));
        }
        let ways = if turn <= PI {
            [turn, turn - TAU]
        } else {
            [turn - TAU, turn]
        };
        let [short, long] = ways.map(|sweep| about(a, b, sweep));
        match self.keeps_out(motion, seat, &short) {
            Ok(()) => Ok(short),
            Err(why) => self
                .keeps_out(motion, seat, &long)
                .map(|()| long)
                .map_err(|_| why),
        }
    }

    /// The way round is a move like the one it replaces: out of the areas to
    /// avoid, which lie as the plan has them.
    fn keeps_out(&self, motion: &Motion, seat: &Seat, way: &[Curve]) -> Result<(), String> {
        let (Some(guard), Lay::Face { angle, .. }) = (&self.beside.guard, seat.lay) else {
            return Ok(());
        };
        way.iter().try_for_each(|piece| {
            guard.check(&Motion {
                curve: turned_curve(piece, -angle),
                ..motion.clone()
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arc(start: Vec3, center: Vec3, sweep_rad: f64, fall: f64) -> Curve {
        let v = [start[0] - center[0], start[1] - center[1], 0.];
        let end = turned(v, sweep_rad);
        let end = [center[0] + end[0], center[1] + end[1], start[2] - fall];
        if fall == 0. {
            Curve::Arc {
                start,
                end,
                center,
                plane: Plane::Xy,
                sweep_rad,
            }
        } else {
            Curve::Helix {
                start,
                end,
                center,
                plane: Plane::Xy,
                sweep_rad,
            }
        }
    }

    #[test]
    fn a_path_over_the_centre_is_left_and_joined_on_the_circle_about_it() {
        let e = 0.7;
        let curves = [
            straight([-9., 1e-3, -2.], [6., 1e-3, -2.]),
            straight([3., 4., -1.], [-6., -8., -3.]),
            // Circles through the centre, both ways round, one falling.
            arc([10., 0., -2.], [5., 0., -2.], 1.5 * PI, 0.),
            arc([5., -5., -2.], [5., 0., -2.], -1.2 * PI, 0.),
            arc([10., 0., 0.], [5., 0., 0.], 1.5 * PI, 3.),
        ];
        for curve in &curves {
            assert!(passes(curve, 0.01), "{curve:?}");
            let spans = inside(curve, e);
            assert_eq!(spans.len(), 1, "{curve:?}");
            let [s, t] = spans[0];
            assert!(0. < s && s < t && t < 1., "{curve:?} {s} {t}");
            for share in [s, t] {
                assert!((away(place(curve, share)) - e).abs() < 1e-9, "{curve:?}");
            }
            // Between them it runs inside the circle, and nowhere else.
            for k in 0..=200 {
                let at = k as f64 / 200.;
                let inside = away(place(curve, at)) < e;
                assert_eq!(inside, s < at && at < t, "{curve:?} at {at}");
            }
            // The parts are curves of their own that meet there.
            let (first, rest) = (part(curve, 0., s), part(curve, t, 1.));
            for piece in [&first, &rest] {
                piece.prepare(1e-3).unwrap();
            }
            assert_eq!(first.start(), curve.start());
            assert_eq!(rest.end(), curve.end());
            for sweep in [2.5 * PI, -0.5 * PI] {
                let (p, q) = (first.end(), turned(first.end(), sweep));
                let q = [q[0], q[1], p[2] - 0.2];
                let circle = about(p, q, sweep);
                assert_eq!(circle[0].start(), p);
                assert_eq!(circle.last().unwrap().end(), q);
                for (one, next) in circle.iter().zip(&circle[1..]) {
                    assert_eq!(one.end(), next.start());
                }
                for piece in &circle {
                    let prepared = piece.prepare(1e-3).unwrap();
                    for k in 0..=20 {
                        let p = prepared.position(k as f64 / 20.).unwrap();
                        assert!((away(p) - e).abs() < 1e-9);
                    }
                }
            }
        }
    }

    #[test]
    fn a_path_beside_the_centre_or_about_it_is_left_alone() {
        for curve in [
            straight([-9., 0.02, 0.], [6., 0.02, 0.]),
            straight([-9., 0., 0.], [-3., 0., 0.]),
            // Up and down, away from it.
            straight([3., 0., 0.], [3., 0., -2.]),
            arc([2., 0., 0.], [0., 0., 0.], TAU, 0.),
            arc([10., 0., 0.], [5.1, 0., 0.], 1.5 * PI, 0.),
            // The circle passes the centre, this part of it does not.
            arc([10., 0., 0.], [5., 0., 0.], 0.5 * PI, 0.),
        ] {
            assert!(!passes(&curve, 0.01), "{curve:?}");
        }
    }

    #[test]
    fn a_helix_that_starts_on_the_centre_comes_by_once_a_turn() {
        let helix = arc([0., 0., 0.], [-1., 0., 0.], 3. * TAU, 3.);
        let spans = inside(&helix, 0.5);
        assert_eq!(spans.len(), 4);
        assert_eq!((spans[0][0], spans[3][1]), (0., 1.));
        for k in 0..=3000 {
            let at = k as f64 / 3000.;
            let within = spans.iter().any(|[s, t]| (*s..=*t).contains(&at));
            assert_eq!(within, away(place(&helix, at)) <= 0.5, "{at}");
        }
        // Straight down on the centre it stays inside.
        assert_eq!(
            inside(&straight([0., 1e-4, 1.], [0., 1e-4, -1.]), 0.5),
            [[0., 1.]]
        );
    }
}
