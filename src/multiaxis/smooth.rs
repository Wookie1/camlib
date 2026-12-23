//! The axes along a pass, smoothed (`docs/multi-axis.md` 8.5, steps 1-3).
//!
//! With a machine the smoothing is done in its rotary joints, where the
//! limits are: joint values `x*[i]` a time `t[i]` apart are replaced by the
//! minimiser of
//!
//! ```text
//! sum (x[i] - x*[i])^2
//!   + lambda sum ((x[i+1] - x[i]) / t[i] - (x[i] - x[i-1]) / t[i-1])^2
//! ```
//!
//! for the least `lambda` of a fixed list at which the joint's rate and
//! acceleration hold. Without a machine the same is done to the axis vector
//! itself along the path's length, against the most it may turn per
//! millimetre.
//!
//! Smoothing never takes the axis further from where it was wanted than the
//! caller allows. What limit is then still exceeded is met by the feed, when
//! the moves are lowered for the machine; the count is reported.
use super::unit;
use crate::{kinematics::angle_between, motion::Vec3};

/// What one rotary joint can do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimit {
    pub rate_rad_s: f64,
    pub acceleration_rad_s2: Option<f64>,
}

/// A smoothed pass and how far the smoothing went.
#[derive(Clone, Debug, PartialEq)]
pub struct Smoothed<T> {
    pub values: Vec<T>,
    /// The weight used, in units of the mean spacing squared; 0: untouched.
    pub weight: f64,
    /// Every limit holds.
    pub held: bool,
}

/// The weights tried, in units of the squared mean spacing: none, then from
/// one that changes little in steps of four to one that leaves next to a
/// straight line over a thousand samples.
fn weights() -> impl Iterator<Item = f64> {
    std::iter::once(0.).chain((0..24).map(|k| 4f64.powi(k - 2)))
}

/// The minimiser above, for one sequence: a symmetric system with two
/// diagonals either side, factored as `L D L^T` and solved exactly.
pub(crate) fn least_bend(target: &[f64], spacing: &[f64], weight: f64) -> Vec<f64> {
    let n = target.len();
    if n < 3 || weight == 0. {
        return target.to_vec();
    }
    let mut diagonal = vec![1.; n];
    let mut next = vec![0.; n];
    let mut second = vec![0.; n];
    for i in 1..n - 1 {
        let (a, c) = (1. / spacing[i - 1], 1. / spacing[i]);
        let b = -(a + c);
        diagonal[i - 1] += weight * a * a;
        diagonal[i] += weight * b * b;
        diagonal[i + 1] += weight * c * c;
        next[i - 1] += weight * a * b;
        next[i] += weight * b * c;
        second[i - 1] += weight * a * c;
    }
    // d[i] the pivots, e[i] and f[i] the factor's two diagonals below.
    let (mut d, mut e, mut f) = (vec![0.; n], vec![0.; n], vec![0.; n]);
    for (i, &pivot) in diagonal.iter().enumerate() {
        d[i] = pivot;
        let mut below = next[i];
        if i >= 1 {
            d[i] -= e[i - 1] * e[i - 1] * d[i - 1];
            below -= f[i - 1] * d[i - 1] * e[i - 1];
        }
        if i >= 2 {
            d[i] -= f[i - 2] * f[i - 2] * d[i - 2];
        }
        e[i] = below / d[i];
        f[i] = second[i] / d[i];
    }
    let mut x = target.to_vec();
    for i in 0..n {
        if i >= 1 {
            x[i] -= e[i - 1] * x[i - 1];
        }
        if i >= 2 {
            x[i] -= f[i - 2] * x[i - 2];
        }
    }
    for (x, d) in x.iter_mut().zip(&d) {
        *x /= d;
    }
    for i in (0..n).rev() {
        if i + 1 < n {
            x[i] -= e[i] * x[i + 1];
        }
        if i + 2 < n {
            x[i] -= f[i] * x[i + 2];
        }
    }
    x
}

/// How many of the steps and turns of a joint's sequence exceed its limits.
pub fn over_limit(values: &[f64], seconds: &[f64], limit: &JointLimit) -> usize {
    // Numeric safety: a rate equal to the limit is not over it.
    const SLACK: f64 = 1. + 1e-9;
    let rates: Vec<f64> = values
        .windows(2)
        .zip(seconds)
        .map(|(w, t)| (w[1] - w[0]) / t)
        .collect();
    let fast = rates
        .iter()
        .filter(|r| r.abs() > limit.rate_rad_s * SLACK)
        .count();
    let hard = limit.acceleration_rad_s2.map_or(0, |most| {
        rates
            .windows(2)
            .zip(seconds.windows(2))
            .filter(|(r, t)| (r[1] - r[0]).abs() > most * SLACK * (t[0] + t[1]) / 2.)
            .count()
    });
    fast + hard
}

/// The rotary joints along a pass, smoothed. `seconds[i]` is the time from
/// sample `i` to the next at the programmed feed, positive. A joint whose
/// limits hold is left alone. `admits` says whether the axes these joints
/// give are still near enough to the wanted ones.
pub fn joints(
    wanted: &[[f64; 2]],
    seconds: &[f64],
    limits: &[JointLimit],
    admits: impl Fn(&[[f64; 2]]) -> bool,
) -> Smoothed<[f64; 2]> {
    let mean = seconds.iter().sum::<f64>() / seconds.len().max(1) as f64;
    let column = |k: usize| -> Vec<f64> { wanted.iter().map(|v| v[k]).collect() };
    let over = |values: &[[f64; 2]]| -> usize {
        limits
            .iter()
            .enumerate()
            .map(|(k, limit)| {
                let one: Vec<f64> = values.iter().map(|v| v[k]).collect();
                over_limit(&one, seconds, limit)
            })
            .sum()
    };
    let busy: Vec<bool> = (0..limits.len())
        .map(|k| over_limit(&column(k), seconds, &limits[k]) > 0)
        .collect();
    let mut kept = Smoothed {
        values: wanted.to_vec(),
        weight: 0.,
        held: false,
    };
    for weight in weights() {
        let mut values = wanted.to_vec();
        for (k, _) in busy.iter().enumerate().filter(|(_, busy)| **busy) {
            let one = least_bend(&column(k), seconds, weight * mean * mean);
            for (v, x) in values.iter_mut().zip(one) {
                v[k] = x;
            }
        }
        if weight > 0. && !admits(&values) {
            break;
        }
        let held = over(&values) == 0;
        kept = Smoothed {
            values,
            weight,
            held,
        };
        if held {
            break;
        }
    }
    kept
}

/// Tool axes along a path, smoothed so the axis turns by no more than
/// `most` radians per millimetre. `lengths[i]` is the path from sample `i` to
/// the next, positive.
pub fn axes(
    wanted: &[Vec3],
    lengths: &[f64],
    most: f64,
    admits: impl Fn(&[Vec3]) -> bool,
) -> Smoothed<Vec3> {
    let mean = lengths.iter().sum::<f64>() / lengths.len().max(1) as f64;
    let mut kept = Smoothed {
        values: wanted.to_vec(),
        weight: 0.,
        held: false,
    };
    for weight in weights() {
        let mut values = wanted.to_vec();
        for k in 0..3 {
            let one: Vec<f64> = wanted.iter().map(|v| v[k]).collect();
            for (v, x) in values
                .iter_mut()
                .zip(least_bend(&one, lengths, weight * mean * mean))
            {
                v[k] = x;
            }
        }
        for (v, w) in values.iter_mut().zip(wanted) {
            *v = unit(*v).unwrap_or(*w);
        }
        if weight > 0. && !admits(&values) {
            break;
        }
        let held = over_turn(&values, lengths, most) == 0;
        kept = Smoothed {
            values,
            weight,
            held,
        };
        if held {
            break;
        }
    }
    kept
}

/// How many steps turn the axis by more than `most` radians per millimetre.
pub fn over_turn(values: &[Vec3], lengths: &[f64], most: f64) -> usize {
    values
        .windows(2)
        .zip(lengths)
        .filter(|(w, l)| angle_between(w[0], w[1]) > most * (1. + 1e-9) * **l)
        .count()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_banded_solution_satisfies_the_normal_equations() {
        // The gradient of the sum, term by term from its definition: zero
        // at the minimiser, for uneven spacing.
        let target = [0., 1., -2., 3., 0.5, 4., 4.];
        let t = [1., 0.5, 2., 0.25, 1., 3.];
        let w = 0.7;
        let x = least_bend(&target, &t, w);
        let sum = |x: &[f64]| {
            let a: f64 = x.iter().zip(&target).map(|(a, b)| (a - b) * (a - b)).sum();
            let b: f64 = (1..6)
                .map(|i| {
                    let r = (x[i + 1] - x[i]) / t[i] - (x[i] - x[i - 1]) / t[i - 1];
                    r * r
                })
                .sum();
            a + w * b
        };
        for i in 0..7 {
            let (mut up, mut down) = (x.clone(), x.clone());
            up[i] += 1e-4;
            down[i] -= 1e-4;
            // The sum is quadratic: the central difference is its gradient
            // but for rounding.
            let slope = (sum(&up) - sum(&down)) / 2e-4;
            assert!(slope.abs() < 1e-9, "{i}: {slope}");
        }
        // A straight line bends nowhere: it is its own minimiser.
        let line: Vec<f64> = [0., 1., 1.5, 3.5, 3.75, 4.75, 7.75].to_vec();
        for (a, b) in least_bend(&line, &t, 1e3).iter().zip(&line) {
            assert!((a - b).abs() < 1e-9);
        }
    }

    #[test]
    fn a_step_is_spread_until_the_joint_can_follow_and_no_further_than_allowed() {
        // A step of 0.2 rad in 0.1 s is 2 rad/s; the joint makes 1 rad/s.
        // The other joint stands still and is not touched.
        let wanted: Vec<[f64; 2]> = (0..41)
            .map(|i| [if i < 20 { 0. } else { 0.2 }, 0.3])
            .collect();
        let seconds = vec![0.1; 40];
        let limits = [
            JointLimit {
                rate_rad_s: 1.,
                acceleration_rad_s2: Some(20.),
            },
            JointLimit {
                rate_rad_s: 1.,
                acceleration_rad_s2: None,
            },
        ];
        let free = joints(&wanted, &seconds, &limits, |_| true);
        assert!(free.held && free.weight > 0.);
        for w in free.values.windows(2) {
            assert!((w[1][0] - w[0][0]).abs() <= 0.1 * (1. + 1e-9));
        }
        for w in free.values.windows(3) {
            let bend = (w[2][0] - 2. * w[1][0] + w[0][0]).abs() / 0.01;
            assert!(bend <= 20. * (1. + 1e-9), "{bend}");
        }
        assert!(free.values.iter().all(|v| v[1] == 0.3));
        // Held within 0.02 rad of what was wanted it cannot meet the rate:
        // the step leaves at least 0.16 rad to one move.
        let near = |v: &[[f64; 2]]| {
            v.iter()
                .zip(&wanted)
                .all(|(a, b)| (a[0] - b[0]).abs() <= 0.02)
        };
        let tight = joints(&wanted, &seconds, &limits, near);
        assert!(!tight.held);
        assert!(near(&tight.values));
        // Within the limits already: returned as it is.
        let slow: Vec<[f64; 2]> = (0..41).map(|i| [0.01 * i as f64, 0.3]).collect();
        let same = joints(&slow, &seconds, &limits, |_| true);
        assert_eq!((same.values, same.weight, same.held), (slow, 0., true));
    }

    #[test]
    fn an_axis_turns_no_faster_along_the_path_than_asked() {
        let wanted: Vec<Vec3> = (0..31)
            .map(|i| {
                let a = if i < 15 { 0f64 } else { 0.3 };
                [a.sin(), 0., a.cos()]
            })
            .collect();
        let lengths = vec![0.5; 30];
        let got = axes(&wanted, &lengths, 0.1, |_| true);
        assert!(got.held);
        for w in got.values.windows(2) {
            assert!(angle_between(w[0], w[1]) <= 0.05 * (1. + 1e-9));
        }
        assert_eq!(over_turn(&wanted, &lengths, 0.1), 1);
    }
}
