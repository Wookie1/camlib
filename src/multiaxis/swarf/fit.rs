//! Where the cutter stands along a smooth stretch of wall: at the middle
//! normal, balanced, or best (`docs/multi-axis.md` 8.6).
//!
//! The best placement gives every ruling three freedoms: a shift along the
//! normal, a turn about it, and a turn in the plane of the normal and the
//! ruling. The largest deviation is brought down by weighted least squares:
//! Gauss-Newton steps on the sampled deviations, whose weights grow where the
//! deviation is largest (Lawson's rule for a minimax fit), with a term that
//! keeps neighbouring rulings alike. A step is taken only if it helps; the
//! search ends when none does. What it finds is stated, not trusted: every
//! candidate is certified, and the one certified best is used, so a balanced
//! placement is never worse than the middle one, nor the best one than either.
use super::{
    SwarfFit,
    certify::{Near, Of, Patch, Sweep},
    cross, dot,
    flank::{Body, Seat, turned},
    norm, sub,
};
use crate::{kinematics::Pose, motion::Vec3, stock::CancelSignal};

/// Rows of samples over the band that is cut, and beyond each of its ends
/// where the wall goes on.
const BAND_ROWS: usize = 7;
const BEYOND_ROWS: usize = 3;
/// Steps tried in all, and in a row without a gain.
const STEPS: usize = 40;
const MISSES: usize = 6;
/// How strongly neighbouring rulings are kept alike: a change along the wall
/// over more than a tenth of the band's half height is free, a quicker one is
/// smoothed away.
const ALIKE: f64 = 0.01;

/// A smooth stretch of wall. Patch `i` lies between seats `i` and `i + 1`;
/// on a closed one the last patch leads back to the first seat.
pub(super) struct Run {
    pub seats: Vec<Seat>,
    pub patches: Vec<Patch>,
    pub closed: bool,
    /// Half the height of the band, to measure turns by (mm).
    pub half: f64,
}
impl Run {
    /// The cutter on every seat, and on the first again if it is closed.
    pub fn poses(&self, body: &Body, x: &[[f64; 3]]) -> Vec<Pose> {
        let mut poses: Vec<Pose> = self
            .seats
            .iter()
            .zip(x)
            .map(|(seat, &x)| body.pose(seat, x))
            .collect();
        if self.closed
            && let Some(&first) = poses.first()
        {
            poses.push(first);
        }
        poses
    }
    fn after(&self, seat: usize) -> usize {
        (seat + 1) % self.seats.len()
    }
}

struct Sample {
    x: Vec3,
    patch: usize,
    /// In the band: material may not be left there either.
    both: bool,
}

fn samples(run: &Run) -> Vec<Sample> {
    let mut out = vec![];
    let last = run.patches.len() - 1;
    for (i, patch) in run.patches.iter().enumerate() {
        let [low, high] = patch.band;
        let mut rows: Vec<(f64, bool)> = (0..BAND_ROWS)
            .map(|k| {
                let share = k as f64 / (BAND_ROWS - 1) as f64;
                (low + share * (high - low), true)
            })
            .collect();
        for (from, to) in [(0., low), (1., high)] {
            if f64::abs(to - from) > 1e-9 {
                rows.extend((0..BEYOND_ROWS).map(|k| {
                    let share = k as f64 / BEYOND_ROWS as f64;
                    (from + share * (to - from), false)
                }));
            }
        }
        let ends: &[f64] = if i == last && !run.closed {
            &[0., 0.5, 1.]
        } else {
            &[0., 0.5]
        };
        for &s in ends {
            out.extend(rows.iter().map(|&(v, both)| Sample {
                x: patch.at(s, v),
                patch: i,
                both,
            }));
        }
    }
    out
}

/// A placement with its sampled deviations.
#[derive(Clone)]
struct State {
    /// The freedoms, the turns times [`Run::half`]: all mm.
    x: Vec<[f64; 3]>,
    near: Vec<Near>,
    off: Vec<f64>,
    /// The largest deviation of each patch.
    worst: Vec<f64>,
    largest: f64,
    mean: f64,
}

fn state(
    body: &Body,
    run: &Run,
    samples: &[Sample],
    x: Vec<[f64; 3]>,
    cancel: &impl CancelSignal,
) -> Result<State, String> {
    if cancel.is_cancelled() {
        return Err("wall placement cancelled".into());
    }
    let poses = run.poses(body, &radians(run, &x));
    let sweep = Sweep::new(body, &[&poses])?;
    let near: Vec<Near> = samples
        .iter()
        .map(|p| sweep.nearest(Of::Whole, p.x, p.patch))
        .collect();
    let off: Vec<f64> = samples
        .iter()
        .zip(&near)
        .map(|(p, n)| if p.both { n.gap } else { n.gap.min(0.) })
        .collect();
    let mut worst = vec![0f64; run.patches.len()];
    for (p, e) in samples.iter().zip(&off) {
        worst[p.patch] = worst[p.patch].max(e.abs());
    }
    let largest = worst.iter().copied().fold(0., f64::max);
    let mean = worst.iter().sum::<f64>() / worst.len() as f64;
    Ok(State {
        x,
        near,
        off,
        worst,
        largest,
        mean,
    })
}
fn radians(run: &Run, x: &[[f64; 3]]) -> Vec<[f64; 3]> {
    x.iter()
        .map(|x| [x[0], x[1] / run.half, x[2] / run.half])
        .collect()
}
fn extremes(samples: &[Sample], state: &State) -> [f64; 2] {
    let mut found = [f64::INFINITY, f64::NEG_INFINITY];
    for (p, n) in samples.iter().zip(&state.near) {
        found[0] = found[0].min(n.gap);
        if p.both {
            found[1] = found[1].max(n.gap);
        }
    }
    found
}

type Block = [[f64; 3]; 3];

/// The normal equations: symmetric, each ruling coupled to the next.
struct Equations {
    own: Vec<Block>,
    next: Vec<Block>,
    right: Vec<[f64; 3]>,
}
impl Equations {
    #[allow(clippy::needless_range_loop)] // Rows and columns of 3 x 3 blocks.
    fn apply(&self, run: &Run, x: &[[f64; 3]]) -> Vec<[f64; 3]> {
        let mut out = vec![[0.; 3]; x.len()];
        for (j, (own, next)) in self.own.iter().zip(&self.next).enumerate() {
            let k = run.after(j);
            for a in 0..3 {
                for b in 0..3 {
                    out[j][a] += own[a][b] * x[j][b] + next[a][b] * x[k][b];
                    out[k][b] += next[a][b] * x[j][a];
                }
            }
        }
        out
    }
    /// Conjugate gradients, each unknown scaled by its own diagonal.
    #[allow(clippy::needless_range_loop)] // One index into three vectors.
    fn solve(&self, run: &Run) -> Vec<[f64; 3]> {
        let n = self.own.len();
        let inner = |a: &[[f64; 3]], b: &[[f64; 3]]| -> f64 {
            a.iter()
                .zip(b)
                .map(|(a, b)| a[0] * b[0] + a[1] * b[1] + a[2] * b[2])
                .sum()
        };
        let scaled = |r: &[[f64; 3]]| -> Vec<[f64; 3]> {
            r.iter()
                .zip(&self.own)
                .map(|(r, own)| std::array::from_fn(|a| r[a] / own[a][a]))
                .collect()
        };
        let mut x = vec![[0.; 3]; n];
        let mut r = self.right.clone();
        let mut z = scaled(&r);
        let mut p = z.clone();
        let mut rz = inner(&r, &z);
        let enough = rz * 1e-20;
        for _ in 0..200 {
            if rz <= enough || rz <= 0. {
                break;
            }
            let ap = self.apply(run, &p);
            let step = rz / inner(&p, &ap);
            for j in 0..n {
                for a in 0..3 {
                    x[j][a] += step * p[j][a];
                    r[j][a] -= step * ap[j][a];
                }
            }
            z = scaled(&r);
            let next = inner(&r, &z);
            let back = next / rz;
            rz = next;
            for (p, z) in p.iter_mut().zip(&z) {
                *p = std::array::from_fn(|a| z[a] + back * p[a]);
            }
        }
        x
    }
}

#[allow(clippy::needless_range_loop)] // Rows and columns of 3 x 3 blocks.
fn equations(run: &Run, samples: &[Sample], state: &State, weights: &[f64]) -> Equations {
    let n = run.seats.len();
    let mut e = Equations {
        own: vec![[[0.; 3]; 3]; n],
        next: vec![[[0.; 3]; 3]; n],
        right: vec![[0.; 3]; n],
    };
    let turns = radians(run, &state.x);
    // How the deviation answers to one ruling's freedoms: by the motion of
    // the nearest ball's centre along the direction to it (the ball's own
    // place on the axis is at a minimum, so it adds nothing).
    let answer = |seat: usize, centre: Vec3, toward: Vec3| -> [f64; 3] {
        let s = &run.seats[seat];
        let arm = sub(centre, super::along(s.point, s.normal, turns[seat][0]));
        let (up, normal) = turned(s, [0., turns[seat][1], 0.]);
        let across = cross(up, normal);
        [
            dot(toward, s.normal),
            dot(toward, cross(s.normal, arm)) / run.half,
            dot(toward, cross(across, arm)) / run.half,
        ]
    };
    for (((p, near), &off), &weight) in samples.iter().zip(&state.near).zip(&state.off).zip(weights)
    {
        let d = sub(near.centre, p.x);
        let length = norm(d);
        if weight == 0. || length < 1e-12 {
            continue;
        }
        let toward = d.map(|v| v / length);
        let (j, k) = (near.step, run.after(near.step));
        let a = answer(j, near.centre, toward).map(|v| v * (1. - near.t));
        let b = answer(k, near.centre, toward).map(|v| v * near.t);
        for r in 0..3 {
            e.right[j][r] -= weight * off * a[r];
            e.right[k][r] -= weight * off * b[r];
            for c in 0..3 {
                e.own[j][r][c] += weight * a[r] * a[c];
                e.own[k][r][c] += weight * b[r] * b[c];
                e.next[j][r][c] += weight * a[r] * b[c];
            }
        }
    }
    for j in 0..run.patches.len() {
        let k = run.after(j);
        let gap = norm(sub(run.seats[k].point, run.seats[j].point)).max(run.half / 50.);
        let stiff = ALIKE * (run.half / gap) * (run.half / gap);
        for a in 0..3 {
            let apart = state.x[k][a] - state.x[j][a];
            e.own[j][a][a] += stiff;
            e.own[k][a][a] += stiff;
            e.next[j][a][a] -= stiff;
            e.right[j][a] += stiff * apart;
            e.right[k][a] -= stiff * apart;
        }
    }
    // A turn that changes nothing (a plane has two) stays where it is.
    for own in &mut e.own {
        for (a, row) in own.iter_mut().enumerate() {
            row[a] += 1e-6;
        }
    }
    e
}

fn best(
    body: &Body,
    run: &Run,
    samples: &[Sample],
    start: State,
    cancel: &impl CancelSignal,
) -> Result<State, String> {
    let mut now = start;
    let mut weights: Vec<f64> = samples
        .iter()
        .map(|p| if p.both { 1. } else { 0. })
        .collect();
    let mut misses = 0;
    for _ in 0..STEPS {
        // The weights of each patch grow where its deviation is largest and
        // always add up to one.
        let mut sums = vec![0.; run.patches.len()];
        for ((w, p), off) in weights.iter_mut().zip(samples).zip(&now.off) {
            let share = off.abs() / now.worst[p.patch].max(1e-12);
            let had = if *w == 0. && share > 0. { 0.1 } else { *w };
            *w = had * (share + 0.01);
            sums[p.patch] += *w;
        }
        for (w, p) in weights.iter_mut().zip(samples) {
            *w /= sums[p.patch].max(1e-300);
        }
        let step = equations(run, samples, &now, &weights).solve(run);
        let size = step
            .iter()
            .flatten()
            .fold(0f64, |m: f64, v: &f64| m.max(v.abs()));
        if !size.is_finite() || size < 1e-9 {
            break;
        }
        let mut share = (run.half / (10. * size)).min(1.);
        let mut taken = false;
        for _ in 0..5 {
            let x = now
                .x
                .iter()
                .zip(&step)
                .map(|(x, d)| std::array::from_fn(|a| x[a] + share * d[a]))
                .collect();
            let next = state(body, run, samples, x, cancel)?;
            let gain = 1e-4 * now.largest;
            if next.largest < now.largest - gain
                || (next.largest <= now.largest && next.mean < now.mean - gain)
            {
                now = next;
                taken = true;
                break;
            }
            share /= 2.;
        }
        misses = if taken { 0 } else { misses + 1 };
        if misses == MISSES {
            break;
        }
    }
    Ok(now)
}

/// The freedoms of every ruling of `run`, turns in radians, by `fit`.
pub(super) fn place(
    body: &Body,
    run: &Run,
    fit: SwarfFit,
    resolution_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<[f64; 3]>, String> {
    let middle = vec![[0.; 3]; run.seats.len()];
    if fit == SwarfFit::Middle {
        return Ok(middle);
    }
    let samples = samples(run);
    let mut candidates = vec![state(body, run, &samples, middle, cancel)?];
    // The deviation runs as far to one side as to the other: a shift adds
    // itself to every distance but for the cosine of a small angle, so twice
    // is enough.
    let mut balanced = 0.;
    for _ in 0..2 {
        let found = extremes(&samples, &candidates[candidates.len() - 1]);
        balanced -= (found[0] + found[1]) / 2.;
        candidates.truncate(1);
        candidates.push(state(
            body,
            run,
            &samples,
            vec![[balanced, 0., 0.]; run.seats.len()],
            cancel,
        )?);
    }
    if fit == SwarfFit::Best {
        let start = candidates[1].clone();
        candidates.push(best(body, run, &samples, start, cancel)?);
    }
    let mut chosen: Option<(f64, usize)> = None;
    for (i, candidate) in candidates.iter().enumerate() {
        let poses = run.poses(body, &radians(run, &candidate.x));
        let bounds = Sweep::new(body, &[&poses])?.certify(
            &run.patches,
            extremes(&samples, candidate),
            resolution_mm,
            cancel,
        )?;
        let worst = bounds[0].abs().max(bounds[1].abs());
        // The simpler hold stays where another gains less than the deviation
        // is measured to: an upright wall keeps the tool upright.
        if chosen.is_none_or(|(had, _)| worst < had - resolution_mm) {
            chosen = Some((worst, i));
        }
    }
    let (_, index) = chosen.ok_or("a wall has no placement")?;
    Ok(radians(run, &candidates[index].x))
}
