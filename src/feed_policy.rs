//! Explicit engagement/load caps, reusing committed native stock.
//!
//! Angular contact is not enough to prove chip thinning or spindle load.
//! Only proved outside-original-stock air may use a declared higher cap.
//! Caps and unresolved behavior
//! are caller declarations, not inferred cutting data. A final machine schedule
//! and independent posted replay are still required.
use crate::{
    engagement::{
        ClearedSweep, EngagementOptions, EngagementScene, EngagementStatus, UnresolvedReason,
    },
    motion::{Curve, Event, MoveKind, Plane, Program},
    stock::{CancelSignal, InitialStock, StockSpec, SweepOptions},
    stream::{DEFAULT_FRAME_LIMIT, RunIdentity, StreamManifest, StreamProducer},
    tool::CutterShape,
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FeedBand {
    pub at_least_angle_deg: f64,
    pub max_feed_mm_min: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UnresolvedPolicy {
    Refuse,
    Preserve,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FeedPolicy {
    pub bands: Vec<FeedBand>,
    pub unresolved: UnresolvedPolicy,
    #[serde(default)]
    pub options: EngagementOptions,
    #[serde(default)]
    pub air_feed_mm_min: Option<f64>,
    #[serde(default)]
    pub tool_limits: Vec<ToolLoadLimit>,
    /// Feed a long move in pieces, each by its own contact (#23): a move has
    /// one feed, set by its largest contact, so one that runs from a light
    /// cut into a heavy one is slow and thin-chipped along the light part.
    /// A bounded move at least twice this long is split along coarse pieces no
    /// shorter than this, each bounded as a move of its own on the stock the
    /// prefix before it leaves; feed-band transitions are refined within coarse
    /// pieces, neighbours that take the same feed are joined again, and short
    /// runs are conservatively coalesced so no emitted piece is shorter than
    /// `split_moves_mm`. The pieces lie on the move's own line or circle. Off
    /// unless declared: it changes the program's blocks.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub split_moves_mm: Option<f64>,
}
/// One piece of a split move (`FeedPolicy::split_moves_mm`), in order.
#[derive(Clone, Debug, Serialize)]
pub struct FeedPiece {
    pub curve: Curve,
    pub upper_angle_deg: f64,
    pub requested_feed_mm_min: f64,
}
/// The most pieces one move is cut into.
const MOST_PIECES: usize = 1024;
/// Binary-search steps used to refine a feed-band transition between adjacent pieces.
const TRANSITION_STEPS: usize = 4;

/// The point at fraction `t` along `curve`: its own start at `t <= 0`, its own
/// end at `t >= 1`, and between them a point on the circle of its start about
/// its centre (arc) or on the line (anything else).
fn point_at(curve: &Curve, t: f64) -> [f64; 3] {
    if t <= 0. {
        return curve.start();
    }
    if t >= 1. {
        return curve.end();
    }
    let (start, end) = (curve.start(), curve.end());
    match *curve {
        Curve::Arc {
            center, sweep_rad, ..
        } => {
            let (x, y) = (start[0] - center[0], start[1] - center[1]);
            let (sin, cos) = (sweep_rad * t).sin_cos();
            [
                center[0] + x * cos - y * sin,
                center[1] + x * sin + y * cos,
                start[2],
            ]
        }
        _ => std::array::from_fn(|i| start[i] + (end[i] - start[i]) * t),
    }
}
/// The part of `curve` from fraction `t0` to fraction `t1`, with the given
/// endpoints: an arc of the same circle and plane, or a line.
fn sub_curve(curve: &Curve, start: [f64; 3], end: [f64; 3], t0: f64, t1: f64) -> Curve {
    match *curve {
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
            sweep_rad: sweep_rad * (t1 - t0),
        },
        _ => Curve::Line { start, end },
    }
}
/// The smallest band threshold whose cap is below `feed`, if any band caps a
/// feed that low.
fn threshold_below_feed(policy: &FeedPolicy, feed: f64) -> Option<f64> {
    policy
        .bands
        .iter()
        .filter(|band| {
            band.at_least_angle_deg.is_finite()
                && band.at_least_angle_deg > 0.
                && band.at_least_angle_deg <= 360.
                && band.max_feed_mm_min < feed
        })
        .map(|band| band.at_least_angle_deg)
        .fold(None, |best: Option<f64>, angle| {
            Some(match best {
                Some(b) if b <= angle => b,
                _ => angle,
            })
        })
}
/// The feed for a bound at `upper_angle_deg`: `motion_feed` capped by every
/// band that applies at that angle and by the tool's load limits, never below
/// `floor_feed`.
fn feed_for_bound(
    motion_feed: f64,
    upper_angle_deg: f64,
    policy: &FeedPolicy,
    limits: Option<&ToolLoadLimit>,
    floor_feed: f64,
) -> f64 {
    let mut feed = motion_feed;
    for band in &policy.bands {
        if band.at_least_angle_deg.is_finite()
            && band.at_least_angle_deg >= 0.
            && band.at_least_angle_deg <= 360.
            && band.at_least_angle_deg <= upper_angle_deg
        {
            feed = feed.min(band.max_feed_mm_min);
        }
    }
    if let Some(limits) = limits {
        feed = feed.min(limits.max_cut_feed_mm_min);
    }
    feed.max(floor_feed)
}
/// `n + 1` points along a horizontal line or XY arc that cut it into `n`
/// equal pieces: its own start and end, and between them points on the line
/// or on the circle of its start about its centre.
fn piece_points(curve: &Curve, n: usize) -> Vec<[f64; 3]> {
    let mut points = Vec::with_capacity(n + 1);
    for k in 0..=n {
        points.push(point_at(curve, k as f64 / n as f64));
    }
    points
}
/// The part of `curve` from `points[from]` to `points[to]` of `n` pieces.
#[cfg(test)]
fn piece_curve(curve: &Curve, points: &[[f64; 3]], from: usize, to: usize, n: usize) -> Curve {
    sub_curve(
        curve,
        points[from],
        points[to],
        from as f64 / n as f64,
        to as f64 / n as f64,
    )
}
/// The smallest positive band threshold whose cap is at most `feed` (the band
/// that caps `feed`): proving contact under this threshold is necessary and
/// sufficient to obtain a feed strictly above `feed`.
fn threshold_at_or_below_feed(policy: &FeedPolicy, feed: f64) -> Option<f64> {
    policy
        .bands
        .iter()
        .filter(|band| {
            band.at_least_angle_deg.is_finite()
                && band.at_least_angle_deg >= 0.
                && band.at_least_angle_deg <= 360.
                && band.max_feed_mm_min <= feed
        })
        .map(|band| band.at_least_angle_deg)
        .fold(None, |best: Option<f64>, angle| {
            Some(match best {
                Some(b) if b <= angle => b,
                _ => angle,
            })
        })
}
/// Sorted unique positive band thresholds in `(0, 360]`.
fn policy_thresholds(policy: &FeedPolicy) -> Vec<f64> {
    let mut thresholds: Vec<f64> = policy
        .bands
        .iter()
        .map(|band| band.at_least_angle_deg)
        .filter(|a| a.is_finite() && *a > 0. && *a <= 360.)
        .collect();
    thresholds.sort_by(f64::total_cmp);
    thresholds.dedup();
    thresholds
}
/// The leading contact of a move, bounded at the policy's own thresholds.
///
/// The contact that makes the chip is on the leading side: behind the cutter
/// is its own trail (#23). A check proves a bound under the limit it is asked
/// for and looks no closer, so asked for 360 degrees it answers with its
/// first coarse bound (the whole rim of a cutter in the slot it has just
/// cut). The bands' own thresholds are asked instead, by bisection: the
/// lowest the contact is proven under decides the feed.
fn leading_bound(
    scene: &mut EngagementScene,
    motion: &crate::motion::Motion,
    radius: f64,
    thresholds: &[f64],
    policy: &FeedPolicy,
    last_idx: &mut Option<usize>,
    cancel: &impl CancelSignal,
) -> Result<crate::engagement::EngagementReport, String> {
    // Consecutive moves along a clearing pass usually sit in the same band.
    // Probe the previous move's winning threshold first to skip the 360-degree
    // probe and most of the binary search on steady passes; if that fails, fall
    // back to the 360-degree probe so unresolved status/reasons are preserved.
    if !thresholds.is_empty()
        && let Some(idx) = (*last_idx).filter(|&i| i < thresholds.len())
    {
        let probe = scene.check_leading(
            motion,
            radius,
            thresholds[idx] * (1. - 1e-12),
            policy.options,
            cancel,
        )?;
        if matches!(probe.status, EngagementStatus::Bounded) {
            let mut report = probe;
            // Fast path: if the threshold just below `idx` fails (or `idx == 0`),
            // `idx` is already the exact lowest proven threshold.
            if idx == 0 {
                *last_idx = Some(0);
                return Ok(report);
            }
            if report.upper_angle_deg >= thresholds[idx - 1] {
                let below = scene.check_leading(
                    motion,
                    radius,
                    thresholds[idx - 1] * (1. - 1e-12),
                    policy.options,
                    cancel,
                )?;
                if !matches!(below.status, EngagementStatus::Bounded) {
                    *last_idx = Some(idx);
                    return Ok(report);
                }
                report = below;
            }
            let (mut low, mut high) = (0, idx - 1);
            while low < high {
                let middle = (low + high) / 2;
                if report.upper_angle_deg < thresholds[middle] {
                    high = middle;
                    continue;
                }
                let under = thresholds[middle] * (1. - 1e-12);
                let tighter = scene.check_leading(motion, radius, under, policy.options, cancel)?;
                if matches!(tighter.status, EngagementStatus::Bounded) {
                    report = tighter;
                    high = middle;
                } else {
                    low = middle + 1;
                }
            }
            *last_idx = Some(high);
            return Ok(report);
        }
        // Contact was not proven under `thresholds[idx]`: run the full 360-degree
        // probe (preserving exact unresolved errors) and bisect strictly above `idx`.
        let mut report = scene.check_leading(motion, radius, 360., policy.options, cancel)?;
        if matches!(report.status, EngagementStatus::Bounded) {
            let (mut low, mut high) = (idx + 1, thresholds.len());
            while low < high {
                let middle = (low + high) / 2;
                if report.upper_angle_deg < thresholds[middle] {
                    high = middle;
                    continue;
                }
                let under = thresholds[middle] * (1. - 1e-12);
                let tighter = scene.check_leading(motion, radius, under, policy.options, cancel)?;
                if matches!(tighter.status, EngagementStatus::Bounded) {
                    report = tighter;
                    high = middle;
                } else {
                    low = middle + 1;
                }
            }
            *last_idx = (high < thresholds.len()).then_some(high);
        }
        return Ok(report);
    }

    let mut report = scene.check_leading(motion, radius, 360., policy.options, cancel)?;
    if matches!(report.status, EngagementStatus::Bounded) {
        let (mut low, mut high) = (0, thresholds.len());
        while low < high {
            let middle = (low + high) / 2;
            if report.upper_angle_deg < thresholds[middle] {
                high = middle;
                continue;
            }
            // Under the threshold, so that its band does not apply (a band
            // applies from its angle up).
            let under = thresholds[middle] * (1. - 1e-12);
            let tighter = scene.check_leading(motion, radius, under, policy.options, cancel)?;
            if matches!(tighter.status, EngagementStatus::Bounded) {
                report = tighter;
                high = middle;
            } else {
                low = middle + 1;
            }
        }
        *last_idx = (high < thresholds.len()).then_some(high);
    }
    Ok(report)
}
/// Bound a piece of a move whose whole-move bound `(whole_upper, whole)` is
/// already proven: tests `whole`'s own capping threshold first so pieces that
/// cannot beat `whole` finish in a single `check_leading` call instead of a
/// full 360-degree probe plus binary search.
#[allow(clippy::too_many_arguments)]
fn leading_bound_above(
    scene: &mut EngagementScene,
    part: &crate::motion::Motion,
    radius: f64,
    thresholds: &[f64],
    whole_thresh: f64,
    whole_upper: f64,
    whole: f64,
    motion_feed: f64,
    policy: &FeedPolicy,
    limits: Option<&ToolLoadLimit>,
    cancel: &impl CancelSignal,
) -> Result<(f64, f64), String> {
    let under = whole_thresh * (1. - 1e-12);
    let mut report = scene.check_leading(part, radius, under, policy.options, cancel)?;
    if !matches!(report.status, EngagementStatus::Bounded) {
        return Ok((whole_upper, whole));
    }
    // `part` is proven under `whole_thresh`; bisect only the thresholds below it.
    let mut low = 0;
    let mut high = thresholds.partition_point(|&a| a < whole_thresh);
    while low < high {
        let middle = (low + high) / 2;
        if report.upper_angle_deg < thresholds[middle] {
            high = middle;
            continue;
        }
        let tighter = scene.check_leading(
            part,
            radius,
            thresholds[middle] * (1. - 1e-12),
            policy.options,
            cancel,
        )?;
        if matches!(tighter.status, EngagementStatus::Bounded) {
            report = tighter;
            high = middle;
        } else {
            low = middle + 1;
        }
    }
    let feed = feed_for_bound(motion_feed, report.upper_angle_deg, policy, limits, whole);
    Ok((report.upper_angle_deg, feed))
}
#[derive(Clone, Debug)]
struct PieceRun {
    start_t: f64,
    start_pt: [f64; 3],
    end_t: f64,
    end_pt: [f64; 3],
    upper_angle_deg: f64,
    feed: f64,
}

/// Conservatively coalesce runs shorter than `min_len` so transition
/// refinement never emits micro-blocks below `split_moves_mm`. Every merge or
/// boundary shift strictly preserves or lowers feed on the affected interval,
/// so no piece can ever exceed its proven contact-band cap.
fn coalesce_short_runs(curve: &Curve, runs: &mut Vec<PieceRun>, length: f64, min_len: f64) {
    let tol = 1e-9;
    loop {
        // Merge any adjacent runs that share the same feed.
        let mut w = 0;
        for r in 0..runs.len() {
            if w > 0 && runs[w - 1].feed == runs[r].feed {
                runs[w - 1].end_t = runs[r].end_t;
                runs[w - 1].end_pt = runs[r].end_pt;
                runs[w - 1].upper_angle_deg =
                    runs[w - 1].upper_angle_deg.max(runs[r].upper_angle_deg);
            } else {
                if w != r {
                    runs[w] = runs[r].clone();
                }
                w += 1;
            }
        }
        runs.truncate(w);
        if runs.len() <= 1 {
            return;
        }
        // Find the shortest run strictly below `min_len`.
        let mut shortest: Option<(usize, f64)> = None;
        for (i, run) in runs.iter().enumerate() {
            let run_len = (run.end_t - run.start_t) * length;
            if run_len < min_len - tol && shortest.is_none_or(|(_, best)| run_len < best) {
                shortest = Some((i, run_len));
            }
        }
        let Some((i, run_len)) = shortest else {
            return;
        };
        let left = i.checked_sub(1);
        let right = (i + 1 < runs.len()).then_some(i + 1);
        let feed = runs[i].feed;

        // Case A: at least one neighbor is slower (or equal) — absorb this
        // short faster run into the fastest slower neighbor (minimal slowdown).
        let slower_neighbor = [left, right]
            .into_iter()
            .flatten()
            .filter(|&j| runs[j].feed <= feed)
            .max_by(|&a, &b| runs[a].feed.total_cmp(&runs[b].feed));
        if let Some(target) = slower_neighbor {
            let short = runs.remove(i);
            if target < i {
                runs[target].end_t = short.end_t;
                runs[target].end_pt = short.end_pt;
                runs[target].upper_angle_deg =
                    runs[target].upper_angle_deg.max(short.upper_angle_deg);
            } else {
                // `target` shifted down by 1 after removing `i`.
                let t = target - 1;
                runs[t].start_t = short.start_t;
                runs[t].start_pt = short.start_pt;
                runs[t].upper_angle_deg = runs[t].upper_angle_deg.max(short.upper_angle_deg);
            }
            continue;
        }

        // Case B: all neighbors are strictly faster — conservatively widen the
        // slow run up to `min_len` by borrowing from the slowest faster
        // neighbor (or absorbing it if borrowing would make it shorter than
        // `min_len`).
        let deficit = min_len - run_len;
        let borrow_from = [left, right]
            .into_iter()
            .flatten()
            .min_by(|&a, &b| runs[a].feed.total_cmp(&runs[b].feed))
            .unwrap();
        let neighbor_len = (runs[borrow_from].end_t - runs[borrow_from].start_t) * length;
        if neighbor_len - deficit >= min_len - tol {
            let dt = deficit / length;
            if borrow_from < i {
                let new_t = (runs[i].start_t - dt).max(runs[borrow_from].start_t);
                let new_pt = point_at(curve, new_t);
                runs[borrow_from].end_t = new_t;
                runs[borrow_from].end_pt = new_pt;
                runs[i].start_t = new_t;
                runs[i].start_pt = new_pt;
                runs[i].upper_angle_deg = runs[i]
                    .upper_angle_deg
                    .max(runs[borrow_from].upper_angle_deg);
            } else {
                let new_t = (runs[i].end_t + dt).min(runs[borrow_from].end_t);
                let new_pt = point_at(curve, new_t);
                runs[borrow_from].start_t = new_t;
                runs[borrow_from].start_pt = new_pt;
                runs[i].end_t = new_t;
                runs[i].end_pt = new_pt;
                runs[i].upper_angle_deg = runs[i]
                    .upper_angle_deg
                    .max(runs[borrow_from].upper_angle_deg);
            }
        } else {
            // Absorbing the faster neighbor into the slower run strictly lowers
            // feed on the neighbor's span and guarantees termination.
            let absorbed = runs.remove(borrow_from);
            let idx = if borrow_from < i { i - 1 } else { i };
            if borrow_from < i {
                runs[idx].start_t = absorbed.start_t;
                runs[idx].start_pt = absorbed.start_pt;
            } else {
                runs[idx].end_t = absorbed.end_t;
                runs[idx].end_pt = absorbed.end_pt;
            }
            runs[idx].upper_angle_deg = runs[idx].upper_angle_deg.max(absorbed.upper_angle_deg);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn split_move(
    scene: &mut EngagementScene,
    motion: &crate::motion::Motion,
    radius: f64,
    length: f64,
    split: f64,
    whole_upper: f64,
    whole: f64,
    motion_feed: f64,
    thresholds: &[f64],
    sweep: SweepOptions,
    policy: &FeedPolicy,
    limits: Option<&ToolLoadLimit>,
    cancel: &impl CancelSignal,
) -> Result<Vec<FeedPiece>, String> {
    let Some(whole_thresh) = threshold_at_or_below_feed(policy, whole) else {
        return Ok(Vec::new());
    };
    if whole_thresh <= 0. {
        return Ok(Vec::new());
    }
    let n = ((length / split).floor() as usize).min(MOST_PIECES);
    let points = piece_points(&motion.curve, n);
    let mark = scene.mark();
    let mut runs: Vec<PieceRun> = Vec::new();
    let mut prev_piece_start_t = 0.;
    let start_pt = motion.curve.start();

    // Represent the swept prefix [0, t] as a single support in `scene` rather
    // than `k` separate pieces, keeping BVH query cost O(1) per piece.
    let set_prefix = |scene: &mut EngagementScene, t: f64, pt: [f64; 3]| -> Result<(), String> {
        scene.restore(mark.clone());
        if t > 0. {
            let mut prefix = motion.clone();
            prefix.curve = sub_curve(&motion.curve, start_pt, pt, 0., t);
            scene.append(ClearedSweep::from_motion(
                &prefix,
                radius,
                sweep.tolerance_mm,
            )?)?;
        }
        Ok(())
    };

    for k in 0..n {
        if cancel.is_cancelled() {
            scene.restore(mark);
            return Err("engagement feed analysis cancelled".into());
        }
        let t_k = k as f64 / n as f64;
        let t_next = (k + 1) as f64 / n as f64;
        let (pt_k, pt_next) = (points[k], points[k + 1]);
        set_prefix(scene, t_k, pt_k)?;
        let mut part = motion.clone();
        part.curve = sub_curve(&motion.curve, pt_k, pt_next, t_k, t_next);
        let (piece_upper, piece_feed) = leading_bound_above(
            scene,
            &part,
            radius,
            thresholds,
            whole_thresh,
            whole_upper,
            whole,
            motion_feed,
            policy,
            limits,
            cancel,
        )?;

        match runs.last().map(|r| r.feed) {
            None => {
                runs.push(PieceRun {
                    start_t: t_k,
                    start_pt: pt_k,
                    end_t: t_next,
                    end_pt: pt_next,
                    upper_angle_deg: piece_upper,
                    feed: piece_feed,
                });
                prev_piece_start_t = t_k;
            }
            Some(prev_feed) if prev_feed == piece_feed => {
                let prev = runs.last_mut().unwrap();
                prev.end_t = t_next;
                prev.end_pt = pt_next;
                prev.upper_angle_deg = prev.upper_angle_deg.max(piece_upper);
                prev_piece_start_t = t_k;
            }
            Some(prev_feed) if prev_feed > piece_feed => {
                // Fast-to-slow transition: binary-search inside [t_k, t_next] to
                // extend the faster run right up to the contact-band jump.
                let mut shifted = false;
                if let Some(thresh) = threshold_below_feed(policy, prev_feed)
                    && (t_next - t_k) * length >= 2. * sweep.tolerance_mm
                {
                    let (mut lo, mut hi) = (t_k, t_next);
                    let mut lo_pt = pt_k;
                    let mut lo_upper = 0.0_f64;
                    let under = thresh * (1. - 1e-12);
                    for _ in 0..TRANSITION_STEPS {
                        if cancel.is_cancelled() {
                            scene.restore(mark);
                            return Err("engagement feed analysis cancelled".into());
                        }
                        let mid = 0.5 * (lo + hi);
                        let mid_pt = point_at(&motion.curve, mid);
                        let mut probe = motion.clone();
                        probe.curve = sub_curve(&motion.curve, pt_k, mid_pt, t_k, mid);
                        let rep =
                            scene.check_leading(&probe, radius, under, policy.options, cancel)?;
                        if matches!(rep.status, EngagementStatus::Bounded) {
                            lo = mid;
                            lo_pt = mid_pt;
                            lo_upper = rep.upper_angle_deg;
                        } else {
                            hi = mid;
                        }
                    }
                    if lo > t_k {
                        let prev = runs.last_mut().unwrap();
                        prev.end_t = lo;
                        prev.end_pt = lo_pt;
                        prev.upper_angle_deg = prev.upper_angle_deg.max(lo_upper);
                        set_prefix(scene, lo, lo_pt)?;
                        prev_piece_start_t = lo;

                        let mut rem = motion.clone();
                        rem.curve = sub_curve(&motion.curve, lo_pt, pt_next, lo, t_next);
                        let (rem_upper, rem_feed) = leading_bound_above(
                            scene,
                            &rem,
                            radius,
                            thresholds,
                            whole_thresh,
                            whole_upper,
                            whole,
                            motion_feed,
                            policy,
                            limits,
                            cancel,
                        )?;
                        if rem_feed == prev_feed {
                            let prev = runs.last_mut().unwrap();
                            prev.end_t = t_next;
                            prev.end_pt = pt_next;
                            prev.upper_angle_deg = prev.upper_angle_deg.max(rem_upper);
                        } else {
                            runs.push(PieceRun {
                                start_t: lo,
                                start_pt: lo_pt,
                                end_t: t_next,
                                end_pt: pt_next,
                                upper_angle_deg: rem_upper,
                                feed: rem_feed,
                            });
                        }
                        shifted = true;
                    }
                }
                if !shifted {
                    runs.push(PieceRun {
                        start_t: t_k,
                        start_pt: pt_k,
                        end_t: t_next,
                        end_pt: pt_next,
                        upper_angle_deg: piece_upper,
                        feed: piece_feed,
                    });
                    prev_piece_start_t = t_k;
                }
            }
            Some(_) => {
                // Slow-to-fast transition: binary-search inside
                // [prev_piece_start_t, t_k] to start the faster run as soon as
                // contact drops into its band.
                let mut shifted = false;
                if let Some(thresh) = threshold_below_feed(policy, piece_feed)
                    && (t_k - prev_piece_start_t) * length >= 2. * sweep.tolerance_mm
                {
                    let (mut lo, mut hi) = (prev_piece_start_t, t_k);
                    let mut hi_pt = pt_k;
                    let mut hi_upper = 0.0_f64;
                    let mut found = false;
                    let under = thresh * (1. - 1e-12);
                    for _ in 0..TRANSITION_STEPS {
                        if cancel.is_cancelled() {
                            scene.restore(mark);
                            return Err("engagement feed analysis cancelled".into());
                        }
                        let mid = 0.5 * (lo + hi);
                        let mid_pt = point_at(&motion.curve, mid);
                        set_prefix(scene, mid, mid_pt)?;
                        let mut probe = motion.clone();
                        probe.curve = sub_curve(&motion.curve, mid_pt, pt_k, mid, t_k);
                        let rep =
                            scene.check_leading(&probe, radius, under, policy.options, cancel)?;
                        if matches!(rep.status, EngagementStatus::Bounded) {
                            hi = mid;
                            hi_pt = mid_pt;
                            hi_upper = rep.upper_angle_deg;
                            found = true;
                        } else {
                            lo = mid;
                        }
                    }
                    if found && hi > prev_piece_start_t && hi < t_k {
                        let prev = runs.last_mut().unwrap();
                        prev.end_t = hi;
                        prev.end_pt = hi_pt;
                        runs.push(PieceRun {
                            start_t: hi,
                            start_pt: hi_pt,
                            end_t: t_next,
                            end_pt: pt_next,
                            upper_angle_deg: hi_upper.max(piece_upper),
                            feed: piece_feed,
                        });
                        prev_piece_start_t = t_k;
                        shifted = true;
                    }
                }
                if !shifted {
                    runs.push(PieceRun {
                        start_t: t_k,
                        start_pt: pt_k,
                        end_t: t_next,
                        end_pt: pt_next,
                        upper_angle_deg: piece_upper,
                        feed: piece_feed,
                    });
                    prev_piece_start_t = t_k;
                }
            }
        }
    }

    // The prefix sweeps were premises for this move's pieces only:
    // the move itself is committed below.
    scene.restore(mark);
    coalesce_short_runs(&motion.curve, &mut runs, length, split);
    if runs.len() > 1 {
        Ok(runs
            .into_iter()
            .map(|run| FeedPiece {
                curve: sub_curve(
                    &motion.curve,
                    run.start_pt,
                    run.end_pt,
                    run.start_t,
                    run.end_t,
                ),
                upper_angle_deg: run.upper_angle_deg,
                requested_feed_mm_min: run.feed,
            })
            .collect())
    } else {
        Ok(Vec::new())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolLoadLimit {
    pub tool: String,
    pub max_axial_mm: f64,
    pub max_radial_mm: f64,
    pub max_cut_feed_mm_min: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct Observation {
    pub event_index: usize,
    pub motion_id: u64,
    pub stock_generation: u64,
    pub status: String,
    pub upper_angle_deg: Option<f64>,
    pub original_feed_mm_min: Option<f64>,
    pub requested_feed_mm_min: Option<f64>,
    pub shape: CutterShape,
    pub radial_upper_mm: Option<f64>,
    pub axial_upper_mm: Option<f64>,
    pub outside_original_stock: bool,
    pub reason: Option<String>,
    /// The move in pieces with their own feeds, when the policy splits moves
    /// and the pieces do not all take one feed; `requested_feed_mm_min` is
    /// then the whole move's (the least a piece could be given).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pieces: Vec<FeedPiece>,
}
#[derive(Clone, Debug, Serialize)]
pub struct FeedReport {
    pub identity: String,
    pub revision: String,
    pub observations: Vec<Observation>,
    pub scope: String,
}

pub fn apply(
    program: &Program,
    stock: StockSpec,
    initial_stock: Option<InitialStock>,
    sweep: SweepOptions,
    policy: &FeedPolicy,
    cancel: &impl CancelSignal,
) -> Result<FeedReport, String> {
    program.validate(None)?;
    if program
        .tools
        .iter()
        .any(|t| t.cutter.shape == CutterShape::Beam)
    {
        return Err("engagement feed policy supports milling, not beam cutters".into());
    }
    stock.grid()?;
    sweep.validate()?;
    policy.options.validate()?;
    if policy
        .air_feed_mm_min
        .is_some_and(|v| !v.is_finite() || v <= 0.)
        || policy.tool_limits.iter().enumerate().any(|(i, l)| {
            !program.tools.iter().any(|t| t.id == l.tool)
                || policy.tool_limits[..i].iter().any(|old| old.tool == l.tool)
                || [l.max_axial_mm, l.max_radial_mm, l.max_cut_feed_mm_min]
                    .iter()
                    .any(|v| !v.is_finite() || *v <= 0.)
        })
    {
        return Err(
            "feed policy needs positive finite air/tool limits and distinct known tool IDs".into(),
        );
    }
    if policy
        .split_moves_mm
        .is_some_and(|v| !v.is_finite() || v < sweep.tolerance_mm)
    {
        return Err(
            "split_moves_mm must be a finite length of at least the sweep tolerance: \
             a shorter piece is not told from its neighbour"
                .into(),
        );
    }
    if policy.bands.is_empty()
        || policy.bands.iter().any(|b| {
            !b.at_least_angle_deg.is_finite()
                || !(0. ..=360.).contains(&b.at_least_angle_deg)
                || !b.max_feed_mm_min.is_finite()
                || b.max_feed_mm_min <= 0.
        })
        || policy.bands.windows(2).any(|b| {
            b[0].at_least_angle_deg >= b[1].at_least_angle_deg
                || b[0].max_feed_mm_min < b[1].max_feed_mm_min
        })
    {
        return Err("feed bands need increasing contact-angle thresholds and positive nonincreasing feed caps".into());
    }
    if program.events.iter().any(|e| {
        matches!(
            e,
            Event::SurfaceSpeed { .. }
                | Event::FeedPerRev { .. }
                | Event::Beam { .. }
                | Event::BeamMark { .. }
                | Event::BeamStart { .. }
                | Event::BeamPower { .. }
                | Event::HeightControl { .. }
        ) || matches!(e, Event::Motion {motion} if motion.kind == MoveKind::Thread)
    }) {
        return Err("engagement feed policy supports milling with per-minute feeds, not turning or thermal controls".into());
    }
    let bytes = serde_json::to_vec(&(program, &stock, &initial_stock, sweep, policy))
        .map_err(|e| e.to_string())?;
    let identity = format!("{:x}", Sha256::digest(bytes));
    let revision = format!("engagement@{identity}");
    let mut replay = StreamProducer::new(StreamManifest {
        version: 2,
        run: RunIdentity {
            id: program.id.clone(),
            revision: revision.clone(),
        },
        stock: stock.clone().into(),
        initial_stock,
        tools: program.tools.clone(),
        initial_position_mm: program.initial_position_mm,
        sweep,
        operations: vec![],
        verification: None,
        tool_change: None,
        rapid_retracts: false,
        turning: None,
        end_position: None,
        indexed: None,
    })?;
    // Initial irregular stock is enclosed by its StockSpec box here. Missing
    // material can only overstate engagement. Supports are added exclusively
    // after their matching native stock transaction has committed.
    let mut scene = EngagementScene::new(stock, vec![])?;
    let thresholds = policy_thresholds(policy);
    let mut last_threshold_idx = None;
    let mut observations = Vec::new();
    let mut cycle_until = None;
    for (index, event) in program.events.iter().enumerate() {
        if cancel.is_cancelled() {
            return Err("engagement feed analysis cancelled".into());
        }
        if let Event::Cycle { covers, .. } = event {
            cycle_until = Some(index.saturating_add(*covers as usize));
            continue; // metadata; the authoritative covered motions follow
        }
        if let Event::Motion { motion } = event {
            let tool = program
                .tools
                .iter()
                .find(|t| t.id == motion.tool)
                .ok_or("unknown feed-policy tool")?;
            let horizontal = motion.curve.start()[2] == motion.curve.end()[2]
                && matches!(
                    motion.curve,
                    Curve::Line { .. }
                        | Curve::Arc {
                            plane: Plane::Xy,
                            ..
                        }
                );
            let supported = tool.cutter.shape == CutterShape::Flat && horizontal;
            let general = !policy.tool_limits.is_empty() && tool.cutter.shape != CutterShape::Beam;
            let synchronized =
                cycle_until.is_some_and(|end| index <= end) || motion.kind == MoveKind::Tap;
            let mut observation = Observation {
                event_index: index,
                motion_id: motion.id,
                stock_generation: replay.stock()?.generation(),
                status: "unchanged_role".into(),
                upper_angle_deg: None,
                original_feed_mm_min: motion.feed_mm_min,
                requested_feed_mm_min: motion.feed_mm_min,
                shape: tool.cutter.shape.clone(),
                radial_upper_mm: None,
                axial_upper_mm: None,
                outside_original_stock: false,
                reason: None,
                pieces: Vec::new(),
            };
            if synchronized {
                observation.status = "unchanged_cycle".into();
            } else if motion.kind == MoveKind::Cut || general && motion.kind == MoveKind::Plunge {
                let radius = tool.cutter.diameter_mm / 2.;
                let air = replay.stock()?.sweep_misses_stock_envelope(
                    motion,
                    radius,
                    sweep.tolerance_mm,
                    cancel,
                )?;
                observation.outside_original_stock = air;
                let limits = policy.tool_limits.iter().find(|l| l.tool == tool.id);
                let mut load_ok = true;
                if general || air && policy.air_feed_mm_min.is_some() {
                    let bounds = motion.curve.prepare(sweep.tolerance_mm)?.bounds();
                    let state = replay.stock()?;
                    let spec = state.spec();
                    let [nx, ny] = state.dimensions();
                    let step = state.cell_widths_mm();
                    let pad = radius + crate::verification::path_error(motion, sweep.tolerance_mm);
                    let range = |k: usize, n: usize| {
                        let lo = ((bounds.min[k] - pad - spec.min_mm[k]) / step[k]).floor();
                        let hi = ((bounds.max[k] + pad - spec.min_mm[k]) / step[k]).floor();
                        if hi < 0. || lo >= n as f64 {
                            0..0
                        } else {
                            lo.max(0.) as usize..((hi as usize).min(n - 1) + 1)
                        }
                    };
                    let xs = range(0, nx);
                    let ys = range(1, ny);
                    if !air && xs.len().saturating_mul(ys.len()) as u64 > policy.options.max_work {
                        load_ok = false;
                        observation.reason = Some("load_bound_work_limit".into());
                    } else {
                        let mut top = spec.min_mm[2];
                        if !air {
                            for y in ys {
                                for x in xs.clone() {
                                    if cancel.is_cancelled() {
                                        return Err("engagement load analysis cancelled".into());
                                    }
                                    top = top.max(state.cells()[y * nx + x].upper_mm);
                                }
                            }
                        }
                        let axial = if air {
                            0.
                        } else {
                            (top - bounds.min[2]
                                + crate::verification::path_error(motion, sweep.tolerance_mm))
                            .max(0.)
                            .min(tool.cutter.cutting_length_mm)
                        };
                        let radial = if air { 0. } else { tool.cutter.diameter_mm };
                        observation.axial_upper_mm = Some(axial);
                        observation.radial_upper_mm = Some(radial);
                        observation.upper_angle_deg = Some(if air { 0. } else { 360. });
                        if !policy.tool_limits.is_empty()
                            && limits
                                .is_none_or(|l| axial > l.max_axial_mm || radial > l.max_radial_mm)
                        {
                            load_ok = false;
                            observation.reason =
                                Some("approved_load_limit_missing_or_exceeded".into());
                        }
                    }
                }
                if !load_ok {
                    observation.status = "unresolved".into();
                    if matches!(policy.unresolved, UnresolvedPolicy::Refuse) {
                        let detail = if observation.reason.as_deref()
                            == Some("load_bound_work_limit")
                        {
                            format!(
                                "load analysis exceeded the declared work budget of {}; increase the analysis budget or simplify the requested sweep",
                                policy.options.max_work
                            )
                        } else if let Some(l) = limits {
                            let exceeded: Vec<_> = [
                                ("axial", observation.axial_upper_mm, l.max_axial_mm),
                                ("radial", observation.radial_upper_mm, l.max_radial_mm),
                            ]
                            .into_iter()
                            .filter_map(|(axis, upper, limit)| {
                                upper.filter(|v| *v > limit).map(|upper| {
                                    format!("{axis} load bound {upper} mm exceeds approved maximum {limit} mm")
                                })
                            })
                            .collect();
                            format!(
                                "{}; revise the operation or supply reviewed tool load limits; reducing feed alone does not reduce these geometric bounds",
                                exceeded.join("; ")
                            )
                        } else {
                            "approved tool load limits are missing; declare ToolLoadLimit with reviewed maximum axial depth (mm), radial width (mm) and cutting feed (mm/min) for this tool".into()
                        };
                        return Err(format!(
                            "motion {} (tool '{}'): {detail} [{}]",
                            motion.id,
                            tool.id,
                            observation.reason.as_deref().unwrap_or("unresolved_load")
                        ));
                    }
                } else if air && policy.air_feed_mm_min.is_some() {
                    observation.status = "proven_air".into();
                    observation.requested_feed_mm_min = Some(
                        policy
                            .air_feed_mm_min
                            .unwrap()
                            .min(limits.map_or(f64::INFINITY, |l| l.max_cut_feed_mm_min)),
                    );
                } else if !supported && !general {
                    observation.status = "unsupported".into();
                    if matches!(policy.unresolved, UnresolvedPolicy::Refuse) {
                        return Err(format!(
                            "motion {}: engagement policy needs a flat cutter and horizontal line/XY arc",
                            motion.id
                        ));
                    }
                } else if !supported {
                    observation.status = "bounded_load".into();
                    let mut feed = motion.feed_mm_min.ok_or("cut has no feed")?;
                    for band in &policy.bands {
                        if observation.upper_angle_deg.unwrap_or(360.) >= band.at_least_angle_deg {
                            feed = feed.min(band.max_feed_mm_min);
                        }
                    }
                    observation.requested_feed_mm_min =
                        Some(feed.min(limits.unwrap().max_cut_feed_mm_min));
                } else {
                    let radius = tool.cutter.diameter_mm / 2.;
                    let report = leading_bound(
                        &mut scene,
                        motion,
                        radius,
                        &thresholds,
                        policy,
                        &mut last_threshold_idx,
                        cancel,
                    )?;
                    if matches!(report.status, EngagementStatus::Unresolved) {
                        observation.status = "unresolved".into();
                        if matches!(policy.unresolved, UnresolvedPolicy::Refuse) {
                            let detail = match report.reason {
                                Some(UnresolvedReason::Work) => format!(
                                    "work/node budget exhausted (max_work={}, max_nodes={}); increase the declared analysis budget",
                                    policy.options.max_work, policy.options.max_nodes
                                ),
                                Some(UnresolvedReason::Resolution) => format!(
                                    "contact resolution {} mm reached; refine the declared analysis resolution",
                                    policy.options.resolution_mm
                                ),
                                Some(UnresolvedReason::Depth) => format!(
                                    "subdivision depth limit {} reached; increase the declared analysis depth",
                                    policy.options.max_depth
                                ),
                                None => "contact bound remains unproven; review the declared analysis limits".into(),
                            };
                            return Err(format!(
                                "motion {} (tool '{}'): engagement bound unresolved: {detail}",
                                motion.id, tool.id
                            ));
                        }
                    } else {
                        observation.status = "bounded".into();
                        observation.upper_angle_deg = Some(report.upper_angle_deg);
                        let mut feed = motion.feed_mm_min.ok_or("cut has no feed")?;
                        for band in &policy.bands {
                            if report.upper_angle_deg >= band.at_least_angle_deg {
                                feed = feed.min(band.max_feed_mm_min);
                            }
                        }
                        observation.requested_feed_mm_min = Some(feed);
                        if let Some(l) = limits {
                            observation.requested_feed_mm_min =
                                Some(feed.min(l.max_cut_feed_mm_min));
                        }
                        let whole = observation.requested_feed_mm_min.unwrap_or(feed);
                        let length = motion.curve.prepare(sweep.tolerance_mm)?.length_mm();
                        let most = motion
                            .feed_mm_min
                            .unwrap_or(f64::INFINITY)
                            .min(limits.map_or(f64::INFINITY, |l| l.max_cut_feed_mm_min));
                        // Nothing to gain on a move already at the most any
                        // piece of it could be given.
                        if let Some(split) = policy.split_moves_mm
                            && length >= 2. * split
                            && whole < most
                        {
                            let motion_feed = motion.feed_mm_min.ok_or("cut has no feed")?;
                            observation.pieces = split_move(
                                &mut scene,
                                motion,
                                radius,
                                length,
                                split,
                                report.upper_angle_deg,
                                whole,
                                motion_feed,
                                &thresholds,
                                sweep,
                                policy,
                                limits,
                                cancel,
                            )?;
                        }
                    }
                }
            }
            // Replay the original geometry/feed. Declared feed revisions
            // cannot alter geometric removal; the final program is rechecked.
            replay.push_motion(motion.clone(), DEFAULT_FRAME_LIMIT, cancel)?;
            if supported && !motion.kind.is_rapid() {
                scene.append(ClearedSweep::from_motion(
                    motion,
                    tool.cutter.diameter_mm / 2.,
                    sweep.tolerance_mm,
                )?)?;
            }
            observations.push(observation);
        } else {
            replay.push_control(event.clone(), DEFAULT_FRAME_LIMIT, cancel)?;
        }
    }
    Ok(FeedReport {identity, revision, observations,
        scope: "Conditional angular bounds and conservative whole-curve axial/radial bounds from committed stock. Explicit air increases require analytic separation from original stock. No chip-thinning, force, power or torque guarantee; machine scheduling and independent posted verification remain required.".into()})
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pieces of an arc are arcs of the same circle, end to end from its
    /// start to its end, their sweeps adding up to its sweep; of a line, parts
    /// of the line.
    #[test]
    fn pieces_lie_on_the_move_they_are_cut_from() {
        for sweep_rad in [0.3, 2.9, -1.7, 5.5] {
            let center = [3., -2., 1.5];
            let radius = 7.25;
            let at = |angle: f64| {
                [
                    center[0] + radius * angle.cos(),
                    center[1] + radius * angle.sin(),
                    1.5,
                ]
            };
            let arc = Curve::Arc {
                start: at(0.4),
                end: at(0.4 + sweep_rad),
                center,
                plane: Plane::Xy,
                sweep_rad,
            };
            let whole = arc.prepare(1e-9).unwrap().length_mm();
            for n in [2, 3, 7, 64] {
                let points = piece_points(&arc, n);
                assert_eq!(points.len(), n + 1);
                assert_eq!((points[0], points[n]), (arc.start(), arc.end()));
                let mut length = 0.;
                for k in 0..n {
                    let piece = piece_curve(&arc, &points, k, k + 1, n);
                    // Closing within a nanometre: the same circle, the piece's share of the sweep.
                    length += piece.prepare(1e-9).unwrap().length_mm();
                    assert_eq!(piece.start(), points[k]);
                    assert_eq!(piece.end(), points[k + 1]);
                    let r = (points[k][0] - center[0]).hypot(points[k][1] - center[1]);
                    assert!((r - radius).abs() < 1e-12 && points[k][2] == 1.5);
                }
                assert!((length - whole).abs() < 1e-9);
                // Pieces joined again are one arc of their sweeps together.
                let joined = piece_curve(&arc, &points, 0, n, n);
                assert_eq!(joined, arc);
            }
        }
        let line = Curve::Line {
            start: [1., 2., 3.],
            end: [9., -4., 3.],
        };
        let points = piece_points(&line, 5);
        assert_eq!((points[0], points[5]), (line.start(), line.end()));
        for k in 0..5 {
            let piece = piece_curve(&line, &points, k, k + 1, 5);
            assert!((piece.prepare(1e-9).unwrap().length_mm() - 2.).abs() < 1e-12);
        }
        assert_eq!(piece_curve(&line, &points, 0, 5, 5), line);
    }

    /// Sub-curves cut at uneven fractions still meet exactly end to end, stay
    /// on the circle of an arc, and add up to the whole move's length.
    #[test]
    fn non_uniform_sub_curves_close_and_sum_to_whole() {
        let ts = [0.0, 0.13, 0.625, 1.0];
        let center = [3., -2., 1.5];
        let radius = 7.25;
        let sweep_rad = 2.9;
        let at = |angle: f64| {
            [
                center[0] + radius * angle.cos(),
                center[1] + radius * angle.sin(),
                1.5,
            ]
        };
        let arc = Curve::Arc {
            start: at(0.4),
            end: at(0.4 + sweep_rad),
            center,
            plane: Plane::Xy,
            sweep_rad,
        };
        let whole = arc.prepare(1e-9).unwrap().length_mm();
        let mut length = 0.;
        for w in ts.windows(2) {
            let (t0, t1) = (w[0], w[1]);
            let piece = sub_curve(&arc, point_at(&arc, t0), point_at(&arc, t1), t0, t1);
            assert_eq!(piece.start(), point_at(&arc, t0));
            assert_eq!(piece.end(), point_at(&arc, t1));
            for p in [piece.start(), piece.end()] {
                let r = (p[0] - center[0]).hypot(p[1] - center[1]);
                assert!((r - radius).abs() < 1e-12 && p[2] == 1.5);
            }
            length += piece.prepare(1e-9).unwrap().length_mm();
        }
        assert_eq!(point_at(&arc, 0.0), arc.start());
        assert_eq!(point_at(&arc, 1.0), arc.end());
        assert!((length - whole).abs() < 1e-9);

        let line = Curve::Line {
            start: [1., 2., 3.],
            end: [9., -4., 3.],
        };
        let whole = line.prepare(1e-9).unwrap().length_mm();
        let mut length = 0.;
        for w in ts.windows(2) {
            let (t0, t1) = (w[0], w[1]);
            let piece = sub_curve(&line, point_at(&line, t0), point_at(&line, t1), t0, t1);
            assert_eq!(piece.start(), point_at(&line, t0));
            assert_eq!(piece.end(), point_at(&line, t1));
            length += piece.prepare(1e-9).unwrap().length_mm();
        }
        assert_eq!(point_at(&line, 0.0), line.start());
        assert_eq!(point_at(&line, 1.0), line.end());
        assert!((length - whole).abs() < 1e-9);
    }

    /// Coalescing short runs never speeds up any span: a short faster sliver is
    /// absorbed into its slower neighbour, a short slow spike borrows only from
    /// the faster neighbour, and a lone fast sliver collapses into the slow run.
    #[test]
    fn coalesce_short_runs_enforces_min_length_conservatively() {
        let line = Curve::Line {
            start: [0., 0., 0.],
            end: [10., 0., 0.],
        };
        let length = 10.0;
        let min_len = 1.0;
        let make = |segments: &[(f64, f64, f64)]| -> Vec<PieceRun> {
            segments
                .iter()
                .map(|&(t0, t1, feed)| PieceRun {
                    start_t: t0,
                    start_pt: point_at(&line, t0),
                    end_t: t1,
                    end_pt: point_at(&line, t1),
                    upper_angle_deg: 0.0,
                    feed,
                })
                .collect()
        };
        // Original feed at a position, from the pre-coalesce segments.
        let orig_feed = |segments: &[(f64, f64, f64)], x: f64| -> f64 {
            segments
                .iter()
                .find(|&&(t0, t1, _)| x >= t0 - 1e-12 && x <= t1 + 1e-12)
                .map(|&(_, _, feed)| feed)
                .expect("position covered by an original segment")
        };
        // Every coalesced run is long enough, endpoints are continuous, and no
        // sampled point is fed faster than its original run.
        let check = |runs: &[PieceRun], segments: &[(f64, f64, f64)]| {
            for run in runs {
                assert!((run.end_t - run.start_t) * length >= min_len - 1e-9);
                assert_eq!(run.start_pt, point_at(&line, run.start_t));
                assert_eq!(run.end_pt, point_at(&line, run.end_t));
                for k in 0..8 {
                    let x = run.start_t + (run.end_t - run.start_t) * ((k as f64 + 0.5) / 8.0);
                    assert!(
                        run.feed <= orig_feed(segments, x) + 1e-9,
                        "point {x} fed {} faster than original {}",
                        run.feed,
                        orig_feed(segments, x)
                    );
                }
            }
            for w in runs.windows(2) {
                assert_eq!(w[0].end_t, w[1].start_t);
                assert_eq!(w[0].end_pt, w[1].start_pt);
            }
            assert_eq!(runs.first().unwrap().start_t, 0.0);
            assert_eq!(runs.last().unwrap().end_t, 1.0);
        };

        // 1. Short faster sliver absorbed into the slower left neighbour.
        let segments = [(0.0, 0.3, 1000.0), (0.3, 0.32, 1500.0), (0.32, 1.0, 2500.0)];
        let mut runs = make(&segments);
        coalesce_short_runs(&line, &mut runs, length, min_len);
        assert_eq!(runs.len(), 2);
        assert_eq!(
            (runs[0].start_t, runs[0].end_t, runs[0].feed),
            (0.0, 0.32, 1000.0)
        );
        assert_eq!(
            (runs[1].start_t, runs[1].end_t, runs[1].feed),
            (0.32, 1.0, 2500.0)
        );
        check(&runs, &segments);

        // 2. Short slow end spike borrows conservatively from the faster run.
        let segments = [(0.0, 0.99, 1500.0), (0.99, 1.0, 600.0)];
        let mut runs = make(&segments);
        coalesce_short_runs(&line, &mut runs, length, min_len);
        assert_eq!(runs.len(), 2);
        assert_eq!(
            (runs[0].start_t, runs[0].end_t, runs[0].feed),
            (0.0, 0.9, 1500.0)
        );
        assert_eq!(
            (runs[1].start_t, runs[1].end_t, runs[1].feed),
            (0.9, 1.0, 600.0)
        );
        check(&runs, &segments);

        // 3. Lone fast sliver collapses into the single slow run.
        let short_line = Curve::Line {
            start: [0., 0., 0.],
            end: [2., 0., 0.],
        };
        let segments = [(0.0, 0.05, 2000.0), (0.05, 1.0, 600.0)];
        let mut runs: Vec<PieceRun> = segments
            .iter()
            .map(|&(t0, t1, feed)| PieceRun {
                start_t: t0,
                start_pt: point_at(&short_line, t0),
                end_t: t1,
                end_pt: point_at(&short_line, t1),
                upper_angle_deg: 0.0,
                feed,
            })
            .collect();
        coalesce_short_runs(&short_line, &mut runs, 2.0, min_len);
        assert_eq!(runs.len(), 1);
        assert_eq!(
            (runs[0].start_t, runs[0].end_t, runs[0].feed),
            (0.0, 1.0, 600.0)
        );
        assert_eq!(runs[0].start_pt, short_line.start());
        assert_eq!(runs[0].end_pt, short_line.end());
    }
}
