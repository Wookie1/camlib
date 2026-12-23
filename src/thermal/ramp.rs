//! Feed and power ramps at corners, for a laser.
//!
//! A machine cannot turn a sharp corner at full feed: it slows down, and a
//! beam left at full power there puts more heat into the corner than into
//! the edges. The remedy is declared here: over `distance_mm` on either side
//! of a corner the feed falls to a declared share of the cut's, and the power
//! with it, in proportion to the feed or to a declared share of its own.
//!
//! Both fall in equal steps, because that is what a controller can be told:
//! a power word holds from the start of its move to the next one's. GRBL 1.1
//! takes a new `S` with each move "without stopping" and applies it "through
//! each motion" (Grbl v1.1 Laser Mode, doc/markdown/laser_mode.md, "Laser
//! Mode Operation"; stepper.c st_prep_buffer updates the output at every
//! planner block); LinuxCNC 2.9 changes an `M67` output "at the beginning of
//! the next motion command" (M-code reference, "M67 Analog Output,
//! Synchronized"). Neither draws a line between two powers, so none is
//! claimed: the plan is the staircase, and the decoded program is compared
//! with it step by step. What a GRBL laser fired with `M4` adds is documented
//! too: within each move the power follows the real speed over the
//! programmed one, so the heat per millimetre stays the step's own while the
//! machine speeds up or brakes.
//!
//! Step `k` of `n`, counted from the corner, runs from `k d / n` to
//! `(k + 1) d / n` along the path; its feed is the corner's share plus `k / n`
//! of what is missing to the whole, so the corner itself has the declared
//! share, and the first move beyond `d` the cut's own.
use super::corners::corner_spans;
use crate::{motion::Curve, pocket::Stroke};
use serde::{Deserialize, Serialize};

/// The most steps on one side of a corner (a tag of a move holds its step).
const MAX_STEPS: u32 = 32;

/// How the power falls with the feed.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RampPower {
    /// In proportion to the feed: the same energy per millimetre of cut.
    Speed,
    /// To this share of the loop's power at the corner.
    Corner { percent: f64 },
}

/// Feed and power ramps at corners. Every value is the caller's.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CornerRamp {
    /// How far before a corner the ramp starts, and how far after it ends.
    pub distance_mm: f64,
    /// The feed at the corner, as a percentage of the loop's feed.
    pub feed_percent: f64,
    pub power: RampPower,
    /// Equal steps on each side of a corner.
    pub steps: u32,
    /// Corners whose direction changes by at least this much are ramped.
    pub min_angle_deg: f64,
}

impl CornerRamp {
    pub(crate) fn validate(&self, guard: f64) -> Result<(), String> {
        let share = |v: f64| v.is_finite() && v > 0. && v <= 100.;
        if !(self.distance_mm.is_finite() && self.distance_mm > 0. && self.distance_mm <= 1e6) {
            return Err(format!(
                "corner_ramp: distance_mm {} must be positive (how far either side of a corner the feed and power are ramped)",
                self.distance_mm
            ));
        }
        if !share(self.feed_percent) {
            return Err(format!(
                "corner_ramp: feed_percent {} must be above 0, at most 100 (the feed at the corner, percent of the loop's)",
                self.feed_percent
            ));
        }
        let level = match self.power {
            RampPower::Speed => self.feed_percent,
            RampPower::Corner { percent } => percent,
        };
        if !share(level) {
            return Err(format!(
                "corner_ramp: power {level} must be \"speed\" or a percentage of the loop's power above 0, at most 100"
            ));
        }
        if self.feed_percent == 100. && level == 100. {
            return Err(
                "corner_ramp: 100 percent feed and power at the corner is no ramp; lower one or leave corner_ramp out"
                    .into(),
            );
        }
        if !(1..=MAX_STEPS).contains(&self.steps) {
            return Err(format!(
                "corner_ramp: steps {} must be 1 to {MAX_STEPS} (equal steps on each side of a corner)",
                self.steps
            ));
        }
        if self.distance_mm / f64::from(self.steps) <= 8. * guard {
            return Err(format!(
                "corner_ramp: {} steps over {} mm are too short to be separate moves: use fewer steps or a longer distance_mm",
                self.steps, self.distance_mm
            ));
        }
        if !(self.min_angle_deg.is_finite() && self.min_angle_deg > 0. && self.min_angle_deg < 180.)
        {
            return Err(format!(
                "corner_ramp: min_angle_deg {} must be above 0 and below 180",
                self.min_angle_deg
            ));
        }
        Ok(())
    }

    /// The feed and power of a step (0: at the corner) of a loop cut at
    /// `feed` and `power`.
    pub(crate) fn at(&self, step: u32, feed: f64, power: f64) -> (f64, f64) {
        let along = f64::from(step) / f64::from(self.steps);
        let share = |percent: f64| {
            let corner = percent / 100.;
            corner + (1. - corner) * along
        };
        let speed = share(self.feed_percent);
        let level = match self.power {
            RampPower::Speed => speed,
            RampPower::Corner { percent } => share(percent),
        };
        (feed * speed, power * level)
    }
}

/// A piece of a cut move at one feed and power.
pub(crate) struct Piece {
    /// The move it is a piece of (its index among those given).
    pub source: usize,
    pub curve: Curve,
    /// Its step of a ramp (0 at the corner), or none: the loop's own.
    pub step: Option<u32>,
}

/// A loop's cut moves, in order, split where a ramp's step changes, and the
/// number of corners ramped. The arguments are `corners::slow_down`'s, and so
/// is what a corner is; between two corners nearer than twice the distance
/// each stretch belongs to the nearer one, so the feed never jumps back up.
pub(crate) fn pieces(
    cuts: &[Curve],
    strokes: &[Stroke],
    in_loop: &[bool],
    ramp: &CornerRamp,
    offset: f64,
    guard: f64,
    tolerance: f64,
) -> Result<(Vec<Piece>, usize), String> {
    let min = ramp.min_angle_deg.to_radians() - 1e-12;
    let (corners, period) = corner_spans(strokes, in_loop, min, offset, guard);
    let width = ramp.distance_mm / f64::from(ramp.steps);
    // The way along the loop to the nearest corner, either way round.
    let to_corner = |along: f64| {
        corners
            .iter()
            .map(|&(a, b)| {
                let after = (along - a).rem_euclid(period);
                if after <= b - a {
                    0.
                } else {
                    (after - (b - a)).min(period - after)
                }
            })
            .fold(f64::INFINITY, f64::min)
    };
    let step_at = |along: f64| {
        let away = to_corner(along);
        (away < ramp.distance_mm).then(|| ((away / width) as u32).min(ramp.steps - 1))
    };
    let mut marks: Vec<f64> = vec![];
    for &(a, b) in &corners {
        for k in 0..=ramp.steps {
            let reach = f64::from(k) * width;
            for m in [
                (a - reach).rem_euclid(period),
                (b + reach).rem_euclid(period),
            ] {
                if step_at(m - guard) != step_at(m + guard) {
                    marks.push(m);
                }
            }
        }
    }
    marks.sort_by(f64::total_cmp);
    marks.dedup_by(|x, y| (*x - *y).abs() <= guard);
    // The moves may run on past the loop's start (the overcut).
    let again: Vec<f64> = marks.iter().map(|m| m + period).collect();
    marks.extend(again);
    let mut out = vec![];
    let mut s0 = 0.;
    for (source, c) in cuts.iter().enumerate() {
        let length = c.prepare(tolerance)?.length_mm();
        let s1 = s0 + length;
        // No sliver moves: not within a guard of the move's ends.
        let from = marks.partition_point(|m| *m <= s0 + guard);
        let to = marks.partition_point(|m| *m < s1 - guard).max(from);
        let mut at = 0.;
        for next in marks[from..to]
            .iter()
            .map(|m| (m - s0) / length)
            .chain(std::iter::once(1.))
        {
            out.push(Piece {
                source,
                curve: if at == 0. && next == 1. {
                    c.clone()
                } else {
                    super::part_of(c, at, next)
                },
                step: step_at(s0 + 0.5 * (at + next) * length),
            });
            at = next;
        }
        s0 = s1;
    }
    Ok((out, corners.len()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(steps: u32) -> CornerRamp {
        CornerRamp {
            distance_mm: 4.,
            feed_percent: 50.,
            power: RampPower::Speed,
            steps,
            min_angle_deg: 60.,
        }
    }

    /// A 20 x 10 rectangle from the middle of its bottom edge.
    fn rectangle() -> Vec<Stroke> {
        [
            [10., 0.],
            [20., 0.],
            [20., 10.],
            [0., 10.],
            [0., 0.],
            [10., 0.],
        ]
        .windows(2)
        .map(|w| Stroke::line(w[0], w[1]))
        .collect()
    }

    #[test]
    fn the_steps_are_the_declared_shares() {
        let r = ramp(4);
        // 50 % at the corner, then + 1/4 of the missing half each step.
        for (k, share) in [(0, 0.5), (1, 0.625), (2, 0.75), (3, 0.875)] {
            assert_eq!(r.at(k, 2000., 80.), (2000. * share, 80. * share));
        }
        // A profile of its own: 20 % power at the corner, + 1/4 of 80 %.
        let own = CornerRamp {
            power: RampPower::Corner { percent: 20. },
            ..r
        };
        for (k, share) in [(0, 0.2), (1, 0.4), (2, 0.6), (3, 0.8)] {
            let (_, power) = own.at(k, 2000., 100.);
            assert!((power - 100. * share).abs() < 1e-9);
        }
    }

    #[test]
    fn every_point_has_the_step_of_its_distance_to_the_nearest_corner() {
        let strokes = rectangle();
        let cuts: Vec<Curve> = strokes.iter().map(|s| s.curve(0.)).collect();
        for steps in [1, 3, 4] {
            let r = ramp(steps);
            let (out, count) = pieces(&cuts, &strokes, &[false; 5], &r, 0., 1e-4, 1e-6).unwrap();
            assert_eq!(count, 4);
            let mut at = [10., 0.];
            for p in &out {
                let (a, b) = (p.curve.start(), p.curve.end());
                assert!((a[0] - at[0]).hypot(a[1] - at[1]) < 1e-9);
                at = [b[0], b[1]];
                let m = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
                // On a rectangle's edges the way along the path to the
                // nearest corner is the straight distance to it.
                let away = [[0., 0.], [20., 0.], [20., 10.], [0., 10.]]
                    .iter()
                    .map(|c: &[f64; 2]| (m[0] - c[0]).hypot(m[1] - c[1]))
                    .fold(f64::INFINITY, f64::min);
                let width = 4. / f64::from(steps);
                let expected = (away < 4.).then(|| (away / width).floor() as u32);
                assert_eq!(p.step, expected, "{m:?}");
            }
            // Each of the four corners has `steps` pieces on either side;
            // between them one full-feed piece per edge, the bottom one in
            // two halves about the start.
            assert_eq!(out.len(), 8 * steps as usize + 5);
        }
    }

    #[test]
    fn corners_nearer_than_twice_the_distance_share_the_stretch_between_them() {
        // The 10 mm sides with 8 mm ramps: 5 mm from a corner the other one
        // is as near, so no piece there is at the full feed.
        let r = CornerRamp {
            distance_mm: 8.,
            ..ramp(4)
        };
        let strokes = rectangle();
        let cuts: Vec<Curve> = strokes.iter().map(|s| s.curve(0.)).collect();
        let (out, _) = pieces(&cuts, &strokes, &[false; 5], &r, 0., 1e-4, 1e-6).unwrap();
        let side: Vec<Option<u32>> = out
            .iter()
            .filter(|p| p.curve.start()[0] == 20. && p.curve.end()[0] == 20.)
            .map(|p| p.step)
            .collect();
        // 0-2, 2-4, 4-6 (one piece across the middle), 6-8, 8-10 mm.
        assert_eq!(side, [Some(0), Some(1), Some(2), Some(1), Some(0)]);
    }

    #[test]
    fn an_overcut_keeps_the_ramp_of_the_corner_it_reaches() {
        let strokes = rectangle();
        let mut cuts: Vec<Curve> = strokes.iter().map(|s| s.curve(0.)).collect();
        // 9 mm on past the start: the ramp of the first corner begins at 6.
        cuts.push(Curve::Line {
            start: [10., 0., 0.],
            end: [19., 0., 0.],
        });
        let (out, _) = pieces(&cuts, &strokes, &[false; 5], &ramp(2), 0., 1e-4, 1e-6).unwrap();
        let last: Vec<(f64, Option<u32>)> = out
            .iter()
            .filter(|p| p.source == 5)
            .map(|p| (p.curve.end()[0], p.step))
            .collect();
        assert_eq!(last.len(), 3);
        let expected = [(16., None), (18., Some(1)), (19., Some(0))];
        for ((x, step), (want, level)) in last.iter().zip(expected) {
            assert!((x - want).abs() < 1e-9);
            assert_eq!(*step, level);
        }
    }

    #[test]
    fn values_that_are_no_ramp_are_refused_by_name() {
        let bad = |change: &dyn Fn(&mut CornerRamp)| {
            let mut r = ramp(4);
            change(&mut r);
            r.validate(1.6e-4).unwrap_err()
        };
        assert!(ramp(4).validate(1.6e-4).is_ok());
        assert!(ramp(32).validate(1.6e-4).is_ok());
        assert!(bad(&|r| r.distance_mm = 0.).contains("distance_mm"));
        assert!(bad(&|r| r.feed_percent = 0.).contains("feed_percent"));
        assert!(bad(&|r| r.feed_percent = 100.).contains("no ramp"));
        assert!(bad(&|r| r.power = RampPower::Corner { percent: 120. }).contains("power 120"));
        assert!(bad(&|r| r.steps = 0).contains("steps 0"));
        assert!(bad(&|r| r.steps = 33).contains("steps 33"));
        assert!(bad(&|r| r.distance_mm = 0.004).contains("too short"));
        assert!(bad(&|r| r.min_angle_deg = 180.).contains("min_angle_deg"));
    }
}
