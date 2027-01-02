//! Bounded source-to-linear lowering and independently checked source intervals.
use crate::{
    motion::{Curve, Event, Motion, Plane, PreparedCurve, Vec3},
    post::{self, Chunk},
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Options {
    pub chord_tolerance_mm: f64,
    pub max_segments_per_source: u64,
    pub max_total_segments: u64,
    /// Keep an arc/helix as native G2/G3 block(s) when the machine accepts
    /// it and exact words exist, in the fewest pieces within `max_sweep_rad`
    /// that have them (`longest_pieces`); lower only the others (per-move
    /// fallback, like CAM post processors' linearize). Every block is still
    /// decoded and certified against the source curve.
    #[serde(default, skip_serializing_if = "is_false")]
    pub native_arcs: bool,
}
fn is_false(value: &bool) -> bool {
    !*value
}
impl Default for Options {
    fn default() -> Self {
        Self {
            chord_tolerance_mm: 0.0025,
            max_segments_per_source: 1_000_000,
            max_total_segments: 10_000_000,
            native_arcs: false,
        }
    }
}
impl Options {
    pub(crate) fn validate(&self, tolerance: f64) -> Result<(), String> {
        if !self.chord_tolerance_mm.is_finite()
            || self.chord_tolerance_mm <= 0.
            || self.chord_tolerance_mm > tolerance / 2.
        {
            return Err(
                "chord_tolerance_mm must be positive and at most half the output tolerance_mm"
                    .into(),
            );
        }
        if self.max_segments_per_source == 0
            || self.max_segments_per_source > 1_000_000
            || self.max_total_segments == 0
            || self.max_total_segments > 10_000_000
        {
            return Err("invalid bounded lowering/chord budget".into());
        }
        Ok(())
    }
}
#[derive(Debug, Serialize, Deserialize)]
pub struct Mapping {
    pub event_index: usize,
    pub source_event_sha256: String,
    pub source_motion_id: Option<u64>,
    pub posted_motion_id: Option<u64>,
    pub source_fraction_interval: Option<[f64; 2]>,
    pub line_interval: [usize; 2],
    pub deviation_bound_mm: Option<f64>,
}
#[derive(Debug, Serialize)]
pub struct Progress {
    pub run_id: String,
    pub source_events_started: usize,
    pub source_events_completed: usize,
    pub posted_motions: u64,
    pub pending_source_fraction: Option<f64>,
}
#[derive(Debug, Serialize)]
pub struct Output {
    #[serde(flatten)]
    pub output: Chunk,
    pub mappings: Vec<Mapping>,
    pub progress: Progress,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lowering_policy: Option<Options>,
}
#[derive(Clone)]
pub(crate) struct SourceCursor {
    pub event: Event,
    pub hash: String,
    pub event_index: usize,
    pub prepared: Option<PreparedCurve>,
    pub total: Option<u64>,
    pub emitted: u64,
    pub next: f64,
    pub actual_start: Vec3,
    /// Emit the source curve as native G2/G3 arc/helix block(s) (1 block where
    /// its words are exact within `max_sweep_rad`, else one per piece).
    pub whole: bool,
    /// The end of every native block (`longest_pieces`); empty for a uniform
    /// plan.
    pub cuts: Vec<f64>,
    /// A shorter first interval [0, lead] before the uniform plan, for an
    /// arc or helix whose decoded start lies further from its planned start
    /// than the uniform first chord leaves room for (`lead_fraction`).
    pub lead: Option<f64>,
}

impl SourceCursor {
    pub fn new(
        event: Event,
        event_index: usize,
        tolerance: f64,
        total: Option<u64>,
        actual_start: Vec3,
    ) -> Result<Self, String> {
        // A move whose tool axis turns goes out whole: `pose_lowering` has
        // already split it into blocks the controller runs.
        let prepared = if let Event::Motion { motion } = &event
            && motion.axis.is_fixed()
        {
            Some(motion.curve.prepare(tolerance)?)
        } else {
            None
        };
        let hash = format!(
            "{:x}",
            Sha256::digest(serde_json::to_vec(&event).map_err(|e| e.to_string())?)
        );
        Ok(Self {
            event,
            hash,
            event_index,
            prepared,
            total,
            emitted: 0,
            next: 0.,
            actual_start,
            whole: false,
            cuts: Vec::new(),
            lead: None,
        })
    }
    /// The segments this cursor emits in all: the uniform plan, and the
    /// lead interval before it if there is one.
    pub fn segments(&self) -> Result<u64, String> {
        let total = self.total.ok_or("cursor has no generated uniform plan")?;
        Ok(total + u64::from(self.lead.is_some()))
    }
    pub fn ranges(&self, limit: usize) -> Result<Vec<[f64; 2]>, String> {
        if !(1..=64).contains(&limit) {
            return Err("cursor preview needs 1..64 segments".into());
        }
        let total = self.total.ok_or("cursor has no generated uniform plan")?;
        // Boundary k of the plan: k / total, or with a lead, 0, the lead,
        // then (k - 1) / total (its second interval is the rest of the
        // uniform first one). Native blocks end where they were cut.
        let boundary = |k: u64| match self.lead {
            _ if k == 0 => 0.,
            _ if !self.cuts.is_empty() => self.cuts[k as usize - 1],
            Some(lead) if k == 1 => lead,
            Some(_) => (k - 1) as f64 / total as f64,
            None => k as f64 / total as f64,
        };
        let n = (self.segments()? - self.emitted).min(limit as u64);
        Ok((0..n)
            .map(|i| {
                [
                    if i == 0 {
                        self.next
                    } else {
                        boundary(self.emitted + i)
                    },
                    boundary(self.emitted + i + 1),
                ]
            })
            .collect())
    }
    pub fn event_for(&self, range: [f64; 2], posted_id: u64) -> Result<Event, String> {
        let [a, b] = range;
        if !a.is_finite() || !b.is_finite() || a < 0. || b <= a || b > 1. {
            return Err("invalid source interval".into());
        }
        if let Event::Motion { motion } = &self.event
            && let Some(curve) = &self.prepared
        {
            let mut motion = motion.clone();
            motion.id = posted_id;
            if self.whole {
                if a == 0. && b == 1. {
                    return Ok(Event::Motion { motion });
                }
                motion.curve = native_sub_curve(curve, range)?;
                return Ok(Event::Motion { motion });
            }
            let mut end = curve.position(b)?;
            if b == 1.
                && let Some([u, v]) = closed_axes(&motion.curve)
            {
                // A closed source's chain ends where it began: the decoded
                // start, not the source end rounded on its own (which differs
                // whenever an earlier block's words moved the start).
                // `certify` still bounds this endpoint against the source.
                end[u] = self.actual_start[u];
                end[v] = self.actual_start[v];
            }
            motion.curve = Curve::Line {
                start: curve.position(a)?,
                end,
            };
            Ok(Event::Motion { motion })
        } else if a == 0. && b == 1. {
            let mut event = self.event.clone();
            if let Event::Motion { motion } = &mut event {
                motion.id = posted_id;
            }
            Ok(event)
        } else {
            Err(
                "a control source, or a move whose tool axis turns, requires the whole interval"
                    .into(),
            )
        }
    }
}
fn circular(curve: &Curve) -> Option<(f64, f64, Plane, Vec3)> {
    if let Curve::Arc {
        start,
        center,
        plane,
        sweep_rad,
        ..
    }
    | Curve::Helix {
        start,
        center,
        plane,
        sweep_rad,
        ..
    } = curve
    {
        let [u, v, _] = plane.axes();
        Some((
            (start[u] - center[u]).hypot(start[v] - center[v]),
            *sweep_rad,
            *plane,
            *center,
        ))
    } else {
        None
    }
}
/// Pieces a curve without exact words may take beyond the fewest its sweep
/// limit needs, before it becomes lines.
pub const MORE_NATIVE_PIECES: u64 = 3;
/// Stretches tried for a piece, from the longest down in equal steps.
const STRETCHES: u32 = 32;
/// Failed or backtracked word searches spent per piece count: a fixed count,
/// so the answer is the same on every computer and monotonic in `most`.
const WORD_SEARCHES: u32 = 256;
pub(crate) fn native_arc_segments(sweep_rad: f64, max_sweep_rad: f64) -> Result<u64, String> {
    if !sweep_rad.is_finite() || !max_sweep_rad.is_finite() || max_sweep_rad <= 0. {
        return Err("invalid circular sweep or machine max_sweep_rad".into());
    }
    let cap = max_sweep_rad.min(TAU);
    let span = sweep_rad.abs();
    if span <= cap {
        return Ok(1);
    }
    let count = (span / cap).ceil();
    if !count.is_finite() || count < 2. || count > 1_000_000. {
        return Err("lowering segment work budget exceeded before output".into());
    }
    let mut k = count as u64;
    while span / (k as f64) > cap {
        k = k
            .checked_add(1)
            .filter(|&v| v <= 1_000_000)
            .ok_or("lowering segment work budget exceeded before output")?;
    }
    Ok(k)
}
pub(crate) fn native_sub_curve(prepared: &PreparedCurve, range: [f64; 2]) -> Result<Curve, String> {
    let [a, b] = range;
    if !a.is_finite() || !b.is_finite() || a < 0. || b <= a || b > 1. {
        return Err("invalid source interval".into());
    }
    if a == 0. && b == 1. {
        return Ok(prepared.curve().clone());
    }
    let (center, plane, sweep_rad, helix) = match *prepared.curve() {
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        } => (center, plane, sweep_rad, false),
        Curve::Helix {
            center,
            plane,
            sweep_rad,
            ..
        } => (center, plane, sweep_rad, true),
        Curve::Line { .. } => return Err("native circular split requires an arc or helix".into()),
    };
    let start = prepared.position(a)?;
    let end = prepared.position(b)?;
    let [_, _, axial] = plane.axes();
    let mut sub_center = center;
    sub_center[axial] = start[axial];
    let sub_sweep = sweep_rad * (b - a);
    Ok(if helix {
        Curve::Helix {
            start,
            end,
            center: sub_center,
            plane,
            sweep_rad: sub_sweep,
        }
    } else {
        Curve::Arc {
            start,
            end,
            center: sub_center,
            plane,
            sweep_rad: sub_sweep,
        }
    })
}
/// The stretch `range` (fractions of the sweep) of a circular curve, by pinned
/// `PreparedCurve::position` math: Rust and Python take bit-identical pieces.
pub fn native_piece(curve: &Curve, range: [f64; 2], tolerance_mm: f64) -> Result<Curve, String> {
    native_sub_curve(&curve.prepare(tolerance_mm)?, range)
}
/// Source endpoint gap (`post::endpoint_gap`) for circular word search reserve.
pub fn curve_endpoint_gap(curve: &Curve) -> f64 {
    post::endpoint_gap(curve)
}
/// Outcome of planning native circular blocks (`plan_native_pieces`).
#[derive(Clone, Debug, PartialEq)]
pub enum NativePieces {
    /// Native blocks ending at these fractions of the sweep (last is 1.0).
    Cuts(Vec<f64>),
    /// More native blocks are needed within `max_sweep_rad` (capped at one
    /// turn) than `most` allows (`lines_machine`).
    ExceedsSweepLimit,
    /// Within the sweep limit, no sequence of pieces had exact words within
    /// the search budget (`lines_precision`).
    NoExactWords,
}
/// Plan native circular block cuts (`longest_pieces`), distinguishing a
/// machine sweep-limit refusal (`ExceedsSweepLimit`) from a word-precision
/// fallback (`NoExactWords`) so Rust and Python report the same reason.
pub fn plan_native_pieces(
    sweep_rad: f64,
    max_sweep_rad: f64,
    most: u64,
    start: Vec3,
    mut written: impl FnMut([f64; 2], Vec3, bool) -> Result<Option<Vec3>, String>,
) -> Result<NativePieces, String> {
    if !sweep_rad.is_finite() || !max_sweep_rad.is_finite() || max_sweep_rad <= 0. {
        return Err("invalid circular sweep or machine max_sweep_rad".into());
    }
    let cap = max_sweep_rad.min(TAU);
    if most == 0 || sweep_rad.abs() / cap > most as f64 {
        return Ok(NativePieces::ExceedsSweepLimit);
    }
    let fewest = native_arc_segments(sweep_rad, max_sweep_rad)?;
    if fewest > most {
        return Ok(NativePieces::ExceedsSweepLimit);
    }
    let last = most.min(fewest + MORE_NATIVE_PIECES);
    let mut search = PieceSearch {
        // The longest stretch the sweep limit allows; the written sweep of a
        // block is held to the limit by the word search itself.
        longest: if fewest == 1 {
            1.
        } else {
            (cap / sweep_rad.abs()).max(1. / fewest as f64)
        },
        written: &mut written,
    };
    // Each piece count gets its own fixed retry budget (independent of `most`,
    // so raising `max_segments_per_source` can never degrade an earlier count).
    for pieces in fewest..=last {
        let mut cuts = Vec::new();
        let mut left = WORD_SEARCHES;
        let mut altered = false;
        if search.cut(start, pieces, true, &mut left, &mut altered, &mut cuts)? {
            return Ok(NativePieces::Cuts(cuts));
        }
        // Run the unmodified pure 32-step search whenever the equal-aware DFS
        // exhausted its retry budget OR snapped/omitted any pure-32 grid point
        // (e.g. a 1-ULP snap crossing a decimal rounding boundary).
        if left == 0 || altered {
            cuts.clear();
            let mut pure_left = WORD_SEARCHES;
            let mut unused = false;
            if search.cut(start, pieces, false, &mut pure_left, &mut unused, &mut cuts)? {
                return Ok(NativePieces::Cuts(cuts));
            }
        }
        if left == 0 && pieces > 1 {
            cuts.clear();
            if search.equal_split(start, pieces, &mut cuts)? {
                return Ok(NativePieces::Cuts(cuts));
            }
        }
    }
    Ok(NativePieces::NoExactWords)
}
/// Where to cut a circular curve into native blocks (#890): the end of every
/// piece as a fraction of the sweep, the last one 1. The fewest pieces that
/// have exact words, each the longest stretch that has them from where the
/// piece before it ended; when what is left has none, the piece before is
/// shortened. None when no more than `most` pieces do (or the search is spent):
/// the curve becomes lines.
///
/// `written(range, position, closing)` writes the words of a stretch from the
/// controller's position and gives the position after it, or None without exact
/// words; `closing` marks the last of several pieces. An error ends the search.
pub fn longest_pieces(
    sweep_rad: f64,
    max_sweep_rad: f64,
    most: u64,
    start: Vec3,
    written: impl FnMut([f64; 2], Vec3, bool) -> Result<Option<Vec3>, String>,
) -> Result<Option<Vec<f64>>, String> {
    match plan_native_pieces(sweep_rad, max_sweep_rad, most, start, written)? {
        NativePieces::Cuts(cuts) => Ok(Some(cuts)),
        NativePieces::ExceedsSweepLimit | NativePieces::NoExactWords => Ok(None),
    }
}
struct PieceFrame {
    from: f64,
    position: Vec3,
    pieces: u64,
    /// Exact equal-subdivision series `(origin_from, origin_pieces, steps_taken)`
    /// so long uniform chains compute `k / pieces` directly without accumulating
    /// repeated-addition floating-point drift.
    equal_series: (f64, u64, u64),
    /// Index in `candidates[..count]` that continues `equal_series`, if present.
    equal_index: Option<usize>,
    candidates: [f64; STRETCHES as usize + 1],
    count: usize,
    next: usize,
}
struct PieceSearch<'a, W> {
    longest: f64,
    written: &'a mut W,
}
impl<W: FnMut([f64; 2], Vec3, bool) -> Result<Option<Vec3>, String>> PieceSearch<'_, W> {
    const ROUNDING: f64 = 1e-12;

    fn frame(
        &self,
        from: f64,
        position: Vec3,
        pieces: u64,
        equal_series: (f64, u64, u64),
        include_equal: bool,
        altered: &mut bool,
    ) -> PieceFrame {
        let rest = 1. - from;
        let all = rest <= self.longest + Self::ROUNDING;
        let top = if all { rest } else { self.longest };
        let max_left = (pieces - 1) as f64 * (self.longest + Self::ROUNDING);
        let mut candidates = [0.; STRETCHES as usize + 1];
        let mut count = 0usize;
        if !include_equal {
            for step in 0..STRETCHES {
                let to = if all && step == 0 {
                    1.
                } else {
                    from + top * (1. - f64::from(step) / f64::from(STRETCHES))
                };
                // Shorter stretches leave more than the other pieces can take.
                if 1. - to > max_left {
                    break;
                }
                candidates[count] = to;
                count += 1;
            }
            return PieceFrame {
                from,
                position,
                pieces,
                equal_series,
                equal_index: None,
                candidates,
                count,
                next: 0,
            };
        }
        // Include the equal subdivision of the remaining sweep in descending
        // (longest-first) order so both uniform splits and equal tails after
        // unequal pieces are tried without weakening longest-first preference.
        let equal = (pieces > 1).then(|| {
            let (orig_from, orig_pieces, taken) = equal_series;
            if orig_from == 0. {
                (taken + 1) as f64 / orig_pieces as f64
            } else {
                orig_from + (1. - orig_from) * ((taken + 1) as f64 / orig_pieces as f64)
            }
        });
        let mut equal_done = equal.is_none();
        let mut equal_index = None;
        let push = |candidates: &mut [f64; STRETCHES as usize + 1],
                    count: &mut usize,
                    to: f64|
         -> Option<usize> {
            let valid = if to == 1. {
                to > from
            } else {
                to > from + Self::ROUNDING && to < 1. - Self::ROUNDING
            };
            if valid
                && 1. - to <= max_left
                && (*count == 0 || (candidates[*count - 1] - to).abs() > Self::ROUNDING)
            {
                let idx = *count;
                candidates[idx] = to;
                *count += 1;
                Some(idx)
            } else {
                None
            }
        };
        for step in 0..STRETCHES {
            let to = if all && step == 0 {
                1.
            } else {
                from + top * (1. - f64::from(step) / f64::from(STRETCHES))
            };
            if let Some(eq) = equal
                && !equal_done
                && eq >= to - Self::ROUNDING
            {
                if eq <= from + top + Self::ROUNDING {
                    // Use exact `eq` (snapping any grid sample within ROUNDING
                    // to `eq`) so long uniform chains do not drift.
                    if let Some(idx) = push(&mut candidates, &mut count, eq) {
                        equal_index = Some(idx);
                    }
                }
                equal_done = true;
                if (eq - to).abs() <= Self::ROUNDING {
                    if 1. - to > max_left {
                        break;
                    }
                    if equal_index.is_none() || eq != to {
                        *altered = true;
                    }
                    continue;
                }
            }
            // Shorter stretches leave more than the other pieces can take.
            if 1. - to > max_left {
                break;
            }
            if push(&mut candidates, &mut count, to).is_none() {
                *altered = true;
            }
        }
        if let Some(eq) = equal
            && !equal_done
            && eq <= from + top + Self::ROUNDING
            && let Some(idx) = push(&mut candidates, &mut count, eq)
        {
            equal_index = Some(idx);
        }
        PieceFrame {
            from,
            position,
            pieces,
            equal_series,
            equal_index,
            candidates,
            count,
            next: 0,
        }
    }

    /// Iteratively cut the curve from `0.` into at most `pieces` pieces.
    /// First-time forward progress to a new piece depth does not consume `left`,
    /// so long helices complete while failed or thrashing searches stay bounded.
    fn cut(
        &mut self,
        start: Vec3,
        pieces: u64,
        include_equal: bool,
        left: &mut u32,
        altered: &mut bool,
        cuts: &mut Vec<f64>,
    ) -> Result<bool, String> {
        let mut stack =
            vec![self.frame(0., start, pieces, (0., pieces, 0), include_equal, altered)];
        let mut reached = 0usize;
        while let Some(frame) = stack.last_mut() {
            if frame.next >= frame.count {
                stack.pop();
                cuts.pop();
                continue;
            }
            let cand_idx = frame.next;
            let to = frame.candidates[cand_idx];
            frame.next += 1;
            let from = frame.from;
            let position = frame.position;
            let rem_pieces = frame.pieces;
            let next_equal = if frame.equal_index == Some(cand_idx) {
                (
                    frame.equal_series.0,
                    frame.equal_series.1,
                    frame.equal_series.2 + 1,
                )
            } else {
                (to, rem_pieces - 1, 0)
            };
            if *left == 0 {
                return Ok(false);
            }
            let depth = cuts.len();
            match (self.written)([from, to], position, to == 1. && from > 0.)? {
                Some(end) => {
                    if depth == reached {
                        reached += 1;
                    } else {
                        *left -= 1;
                    }
                    cuts.push(to);
                    if to == 1. {
                        return Ok(true);
                    }
                    stack.push(self.frame(
                        to,
                        end,
                        rem_pieces - 1,
                        next_equal,
                        include_equal,
                        altered,
                    ));
                }
                None => {
                    *left -= 1;
                }
            }
        }
        Ok(false)
    }

    /// Straight-line check of the exact equal subdivision `[1/pieces, ..., 1.0]`.
    fn equal_split(
        &mut self,
        start: Vec3,
        pieces: u64,
        cuts: &mut Vec<f64>,
    ) -> Result<bool, String> {
        let mut from = 0.;
        let mut position = start;
        for k in 1..=pieces {
            let to = if k == pieces {
                1.
            } else {
                k as f64 / pieces as f64
            };
            let Some(end) = (self.written)([from, to], position, k == pieces && from > 0.)? else {
                return Ok(false);
            };
            cuts.push(to);
            from = to;
            position = end;
        }
        Ok(true)
    }
}
/// The sweeps of these cuts keep the limit, in no more pieces than
/// `longest_pieces` gives: what the checker asks of a post's choice.
pub(crate) fn check_cuts(sweep_rad: f64, max_sweep_rad: f64, cuts: &[f64]) -> Result<(), String> {
    let fewest = native_arc_segments(sweep_rad, max_sweep_rad)?;
    let most = (fewest + MORE_NATIVE_PIECES) as usize;
    let limit = max_sweep_rad.min(TAU) * (1. + 1e-9);
    let mut from = 0.;
    let kept = cuts.len() <= most
        && cuts.last() == Some(&1.)
        && cuts.iter().all(|&to| {
            let ok = to > from && (to - from) * sweep_rad.abs() <= limit;
            from = to;
            ok
        });
    if kept {
        Ok(())
    } else {
        Err("a native arc's pieces must cover it in order, each within the machine's max_sweep_rad, with at most three more than that needs".into())
    }
}
pub(crate) fn segment_count(curve: &Curve, budget: f64) -> Result<u64, String> {
    if let Some((radius, sweep, _, _)) = circular(curve) {
        let budget = budget.min(radius / 16.);
        let angle = (4. * (budget / (2. * radius)).sqrt().min(1.).asin()).min(FRAC_PI_2);
        let count = (sweep.abs() / angle).ceil().max(1.);
        if !count.is_finite() || count > 1_000_000. {
            return Err("lowering segment work budget exceeded before output".into());
        }
        Ok(count as u64)
    } else {
        Ok(1)
    }
}
/// The end of a shorter first interval for an arc or helix lowered in
/// `total` uniform chords from a decoded `start` away from its planned
/// start, or None when the uniform plan's first chord already fits.
///
/// The decoded start is where the controller is: the end of the block
/// before, whose words may lie anywhere within the output tolerance of its
/// own curve (a native arc's exactly consistent words move its end along
/// the word grid, `post_rounding::circular_words`). `certify` charges the
/// first chord with that start offset on top of its sagitta, so a uniform
/// first chord, sized for the chord tolerance alone, can exceed the output
/// tolerance. A lead chord whose sagitta is half the room the offset
/// leaves takes it instead; the rest of the curve keeps its uniform plan.
/// Nothing is relaxed: `certify` still bounds every interval
/// independently, and refuses where even a lead does not fit (an offset
/// that leaves no room). Pinned math (`metallic`), so every platform plans
/// the same intervals.
pub(crate) fn lead_fraction(curve: &Curve, start: Vec3, total: u64, tolerance: f64) -> Option<f64> {
    let (radius, sweep, plane, center) = circular(curve)?;
    let planned = curve.start();
    let offset = metallic::hypot(
        metallic::hypot(start[0] - planned[0], start[1] - planned[1]),
        start[2] - planned[2],
    );
    let sagitta = |angle: f64| 2. * radius * metallic::sin(angle / 4.).powi(2);
    // The source end's own gap from its centre and sweep (`endpoint_gap`).
    let [u, v, _] = plane.axes();
    let end = curve.end();
    let angle = metallic::atan2(planned[v] - center[v], planned[u] - center[u]) + sweep;
    let gap = metallic::hypot(
        center[u] + radius * metallic::cos(angle) - end[u],
        center[v] + radius * metallic::sin(angle) - end[v],
    );
    if sagitta(sweep.abs() / total as f64) + offset + gap <= tolerance {
        return None;
    }
    let room = (tolerance - offset - gap) / 2.;
    if room <= 0. || total == 0 {
        return None;
    }
    let lead = 4. * metallic::asin((room / (2. * radius)).sqrt().min(1.)) / sweep.abs();
    (lead > 0. && lead < 1. / total as f64).then_some(lead)
}
/// Independent full-interval bound. Does not trust the generator's segment count,
/// angular-step choice, chord endpoints or claimed bound.
pub fn certify(
    source: &Motion,
    range: [f64; 2],
    decoded: &Motion,
    tolerance: f64,
) -> Result<f64, String> {
    certify_with_limit(source, range, decoded, tolerance, None)
}
pub(crate) fn certify_with_limit(
    source: &Motion,
    range: [f64; 2],
    decoded: &Motion,
    tolerance: f64,
    output_limit: Option<f64>,
) -> Result<f64, String> {
    let [a, b] = range;
    if !a.is_finite() || !b.is_finite() || a < 0. || b > 1. || b <= a {
        return Err("invalid source interval".into());
    }
    if source.tool != decoded.tool
        || source.operation != decoded.operation
        || source.kind != decoded.kind
    {
        return Err("lowered motion attribution/kind mismatch".into());
    }
    if !source.axis.is_fixed() || !decoded.axis.is_fixed() {
        return Err(
            "this certificate compares tip curves with the tool axis fixed; a turning axis is compared pose by pose (pose_lowering::pose_deviation)"
                .into(),
        );
    }
    let Curve::Line { start, end } = &decoded.curve else {
        return Err("lowering certificate requires decoded line".into());
    };
    decoded.curve.prepare(tolerance)?;
    let prepared = source.curve.prepare(tolerance)?;
    let distance = |x: Vec3, y: Vec3| (x[0] - y[0]).hypot(x[1] - y[1]).hypot(x[2] - y[2]);
    let endpoint_error =
        distance(*start, prepared.position(a)?).max(distance(*end, prepared.position(b)?));
    let bounds = prepared.bounds();
    let scale = bounds
        .min
        .iter()
        .chain(bounds.max.iter())
        .chain(start.iter())
        .chain(end.iter())
        .fold(1f64, |v, x| v.max(x.abs()));
    let scale = if let Some((_, _, _, center)) = circular(&source.curve) {
        center.iter().fold(scale, |v, x| v.max(x.abs()))
    } else {
        scale
    };
    let scale = if let Some((radius, sweep, _, _)) = circular(&source.curve) {
        scale.max(radius * (1. + sweep.abs()))
    } else {
        scale
    };
    let numeric = 1024. * f64::EPSILON * scale;
    let (sagitta, radius_limit) =
        if let Some((radius, sweep, plane, center)) = circular(&source.curve) {
            let angle = sweep.abs() * (b - a);
            if angle > FRAC_PI_2 + 64. * f64::EPSILON {
                return Err("source interval exceeds certified angular span".into());
            }
            let [u, v, _] = plane.axes();
            let original_start = source.curve.start();
            let mid_angle = (original_start[v] - center[v]).atan2(original_start[u] - center[u])
                + sweep * (a + b) / 2.;
            let forward = ((end[u] - start[u]) * (-mid_angle.sin())
                + (end[v] - start[v]) * mid_angle.cos())
                * sweep.signum();
            if forward <= numeric {
                return Err("lowered circular progress reversed/collapsed".into());
            }
            (2. * radius * (angle / 4.).sin().powi(2), radius / 4.)
        } else {
            (0., f64::INFINITY)
        };
    let guard = post::endpoint_gap(&source.curve) + numeric;
    let mut bound = sagitta + endpoint_error + guard;
    if output_limit.is_some_and(|limit| bound > limit)
        && let Some((radius, sweep, _, _)) = circular(&source.curve)
    {
        // Bound the same written line on eight subintervals. Linear
        // interpolation of its endpoint errors costs at most the larger
        // endpoint norm. Between those endpoints the source's interpolation
        // error is <= max |p''| * dt^2 / 8. The circular component gives
        // |p''| = radius * sweep^2 and the helical axis is linear.
        let mut worst = endpoint_error;
        for i in 1..8 {
            let t = f64::from(i) / 8.;
            let point = std::array::from_fn(|k| start[k] + t * (end[k] - start[k]));
            worst = worst.max(distance(point, prepared.position(a + t * (b - a))?));
        }
        let angle = sweep * ((b - a) / 8.);
        bound = bound.min(worst + radius * angle * angle / 8. + guard);
    }
    if bound > radius_limit {
        return Err("lowered circular path cannot preserve radius-relative winding bound".into());
    }
    Ok(bound)
}
/// The in-plane axes of an arc or helix whose source start and end coincide
/// in its plane (a full turn), or None.
pub(crate) fn closed_axes(curve: &Curve) -> Option<[usize; 2]> {
    let (_, _, plane, _) = circular(curve)?;
    let [u, v, _] = plane.axes();
    let (a, b) = (curve.start(), curve.end());
    (a[u] == b[u] && a[v] == b[v]).then_some([u, v])
}
pub(crate) fn check_closure(curve: &Curve, start: Vec3, end: Vec3) -> Result<(), String> {
    if let Some([u, v]) = closed_axes(curve)
        && (start[u] != end[u] || start[v] != end[v])
    {
        return Err(format!(
            "lowering cannot preserve declared planar closure at controller precision: \
             closed source starts at {start:?} but its output ends at {end:?}"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn equal_subdivision_is_tried_between_stretch_samples() {
        // Semicircle with 150-degree machine limit: longest = 5/6, so the 32
        // equal stretch steps skip 0.5 (90 degrees). The equal subdivision
        // must still be tried while preserving longest-first preference.
        let max_sweep = 150_f64.to_radians();
        let mut asked = Vec::new();
        let planned = plan_native_pieces(PI, max_sweep, 100, [0., 0., 0.], |[a, b], _, _| {
            asked.push((a, b));
            Ok(
                ((a == 0. && (b - 0.5).abs() < 1e-12) || ((a - 0.5).abs() < 1e-12 && b == 1.))
                    .then_some([b, 0., 0.]),
            )
        })
        .unwrap();
        assert_eq!(planned, NativePieces::Cuts(vec![0.5, 1.]));
        // Longest stretch is still attempted first.
        assert!((asked[0].1 - 5. / 6.).abs() < 1e-12);

        // When the longest stretch itself succeeds, equal subdivision does not
        // preempt it.
        let longest_first = plan_native_pieces(PI, max_sweep, 100, [0., 0., 0.], |[_, b], _, _| {
            Ok(Some([b, 0., 0.]))
        })
        .unwrap();
        let NativePieces::Cuts(cuts) = longest_first else {
            panic!("expected Cuts, got {longest_first:?}");
        };
        assert_eq!(cuts.len(), 2);
        assert!((cuts[0] - 5. / 6.).abs() < 1e-12);
        assert_eq!(cuts[1], 1.);

        // Near-boundary case where step=1 is geometrically infeasible (90.1 deg
        // limit on a semicircle) must still try equal=0.5.
        let tight = plan_native_pieces(
            PI,
            90.1_f64.to_radians(),
            100,
            [0., 0., 0.],
            |[a, b], _, _| {
                Ok(
                    ((a == 0. && (b - 0.5).abs() < 1e-12) || ((a - 0.5).abs() < 1e-12 && b == 1.))
                        .then_some([b, 0., 0.]),
                )
            },
        )
        .unwrap();
        assert_eq!(tight, NativePieces::Cuts(vec![0.5, 1.]));

        // Even when DFS backtracking on early angles exhausts the DFS retry
        // budget (110-deg full circle, fewest=4), the reserved equal-split
        // fallback must still find the four equal 90-degree pieces.
        let max_110 = 110_f64.to_radians();
        let equal_four = plan_native_pieces(TAU, max_110, 4, [0., 0., 0.], |[a, b], _, _| {
            let on_quarters = (a * 4. - (a * 4.).round()).abs() < 1e-12
                && (b * 4. - (b * 4.).round()).abs() < 1e-12;
            Ok((b < 1. || on_quarters).then_some([b, 0., 0.]))
        })
        .unwrap();
        assert_eq!(equal_four, NativePieces::Cuts(vec![0.25, 0.5, 0.75, 1.]));

        // Even if DFS and equal_split(4) both fail after exhausting DFS, the
        // reserved slot for equal_split(5) still runs and succeeds.
        let equal_five = plan_native_pieces(TAU, max_110, 10, [0., 0., 0.], |[a, b], _, _| {
            let on_fifths = (a * 5. - (a * 5.).round()).abs() < 1e-12
                && (b * 5. - (b * 5.).round()).abs() < 1e-12;
            Ok((b < 1. || on_fifths).then_some([b, 0., 0.]))
        })
        .unwrap();
        assert_eq!(equal_five, NativePieces::Cuts(vec![0.2, 0.4, 0.6, 0.8, 1.]));

        // Conversely, an equal-angle branch that traps DFS and exhausts its
        // retries must not starve a valid pure 32-step split at a shorter angle.
        // For sweep=TAU, max_sweep=110 deg (longest=110/360), pieces=4:
        // equal=0.25 sits above step=7 (110/360 * 25/32 ≈ 0.2387). Trap the
        // 0.25 branch with dead-end subtrees while allowing the pure-32 step=7
        // branch to succeed cleanly.
        let step7 = (110. / 360.) * (25. / 32.);
        let pure32 = plan_native_pieces(TAU, max_110, 4, [0., 0., 0.], |[a, b], pos, _| {
            if a == 0. && (b - 0.25).abs() < 1e-12 {
                return Ok(Some([b, 1., 0.]));
            }
            if a == 0. && (b - step7).abs() < 1e-12 {
                return Ok(Some([b, 2., 0.]));
            }
            if pos[1] == 1. {
                // Trapped equal branch: expands until retries exhaust, never closes.
                return Ok((b < 1.).then_some([b, 1., 0.]));
            }
            if pos[1] == 2. {
                // Valid pure-32 branch succeeds cleanly.
                return Ok(Some([b, 2., 0.]));
            }
            Ok(None)
        })
        .unwrap();
        let NativePieces::Cuts(cuts) = pure32 else {
            panic!("expected pure-32 fallback to succeed, got {pure32:?}");
        };
        assert_eq!(cuts.len(), 4);
        assert!((cuts[0] - step7).abs() < 1e-12, "cuts={cuts:?}");

        // Even when retries remain (left > 0), snapping a 1-ULP grid point to
        // `eq` (0.6000000000000001 -> 0.6 on a 5-piece split) must still trigger
        // the unmodified pure 32-step fallback when the snapped value fails.
        let snapped_fallback = plan_native_pieces(5. * PI, PI, 5, [0., 0., 0.], |[_, b], _, _| {
            Ok((b != 0.6).then_some([b, 0., 0.]))
        })
        .unwrap();
        let NativePieces::Cuts(cuts) = snapped_fallback else {
            panic!("expected pure-32 fallback on snapped ULP tie, got {snapped_fallback:?}");
        };
        assert_eq!(cuts.len(), 5);
        assert_ne!(cuts[2], 0.6);
    }

    #[test]
    fn long_helix_does_not_exhaust_search_budget() {
        // 256-turn helix at 180-degree machine limit requires 512 pieces,
        // exceeding WORD_SEARCHES (256). Forward construction must succeed.
        let sweep = 256. * TAU;
        let planned = plan_native_pieces(sweep, PI, 600, [0., 0., 0.], |[_, b], _, _| {
            Ok(Some([b, 0., 0.]))
        })
        .unwrap();
        let NativePieces::Cuts(cuts) = planned else {
            panic!("expected 512-piece Cuts, got {planned:?}");
        };
        assert_eq!(cuts.len(), 512);
        assert_eq!(cuts.last(), Some(&1.));
        check_cuts(sweep, PI, &cuts).unwrap();

        // If 512 fails only on its closing piece, unwinding 511 zero-slack
        // pieces must not burn the retry budget so 513 still succeeds.
        let recovered = plan_native_pieces(sweep, PI, 600, [0., 0., 0.], |[a, b], _, _| {
            if b == 1. && (a - 511. / 512.).abs() < 1e-12 {
                Ok(None)
            } else {
                Ok(Some([b, 0., 0.]))
            }
        })
        .unwrap();
        let NativePieces::Cuts(cuts) = recovered else {
            panic!("expected 513-piece recovery, got {recovered:?}");
        };
        assert_eq!(cuts.len(), 513);
        check_cuts(sweep, PI, &cuts).unwrap();

        // All-failing search remains bounded by WORD_SEARCHES.
        let mut calls = 0u32;
        let failed = plan_native_pieces(TAU, PI, 100, [0., 0., 0.], |_, _, _| {
            calls += 1;
            Ok(None)
        })
        .unwrap();
        assert_eq!(failed, NativePieces::NoExactWords);
        assert!(calls <= WORD_SEARCHES, "calls={calls}");

        // Backtracking bomb on a 512-piece curve stays bounded by the per-count
        // forward pass + WORD_SEARCHES retries + optional equal_split pass.
        let mut bomb_calls = 0usize;
        let bomb = plan_native_pieces(sweep, PI, 600, [0., 0., 0.], |[_, b], _, _| {
            bomb_calls += 1;
            Ok((b < 1.).then_some([b, 0., 0.]))
        })
        .unwrap();
        assert_eq!(bomb, NativePieces::NoExactWords);
        // pieces=512 (zero slack): 512 calls; pieces=513..=515: at most
        // (equal-aware DFS + pure-32 DFS + straight-line equal_split) each.
        assert!(
            bomb_calls <= 512 + 3 * (3 * 515 + 2 * WORD_SEARCHES as usize),
            "bomb_calls={bomb_calls}"
        );

        // 1,000-turn helix (2,000 pieces, non-power-of-two step 1/2000) must
        // produce bit-exact k / 2000 boundaries with zero accumulation drift.
        let sweep_1000 = 1000. * TAU;
        let planned_2000 =
            plan_native_pieces(sweep_1000, PI, 2000, [0., 0., 0.], |[_, b], _, _| {
                Ok(Some([b, 0., 0.]))
            })
            .unwrap();
        let NativePieces::Cuts(cuts_2000) = planned_2000 else {
            panic!("expected 2000-piece Cuts, got {planned_2000:?}");
        };
        assert_eq!(cuts_2000.len(), 2000);
        for (i, &c) in cuts_2000.iter().enumerate() {
            let expected = if i + 1 == 2000 {
                1.
            } else {
                (i + 1) as f64 / 2000.
            };
            assert_eq!(c, expected, "piece {}", i + 1);
        }
    }

    #[test]
    fn exceeds_sweep_limit_is_distinguished_from_no_exact_words() {
        let mut calls = 0u32;
        let limited = plan_native_pieces(0.05, 0.03, 1, [0., 0., 0.], |_, _, _| {
            calls += 1;
            Ok(Some([1., 0., 0.]))
        })
        .unwrap();
        assert_eq!(limited, NativePieces::ExceedsSweepLimit);
        assert_eq!(calls, 0);

        // max_sweep_rad above TAU is capped at one full turn (TAU).
        let capped = plan_native_pieces(3. * PI, 10., 1, [0., 0., 0.], |_, _, _| {
            calls += 1;
            Ok(Some([1., 0., 0.]))
        })
        .unwrap();
        assert_eq!(capped, NativePieces::ExceedsSweepLimit);
        assert_eq!(calls, 0);

        let precision = plan_native_pieces(0.05, 0.05, 1, [0., 0., 0.], |_, _, _| {
            calls += 1;
            Ok(None)
        })
        .unwrap();
        assert_eq!(precision, NativePieces::NoExactWords);
        assert!(calls > 0);
    }

    #[test]
    fn circular_words_with_reserve_accepts_minimum_tolerance_with_fp_endpoint_gap() {
        let semi = Curve::Arc {
            start: [5., 0., 3.],
            end: [-5., 0., 3.],
            center: [0., 0., 3.],
            plane: Plane::Xy,
            sweep_rad: PI,
        };
        let gap = curve_endpoint_gap(&semi);
        assert!(gap > 0. && gap < 1e-14, "gap={gap}");
        let piece1 = native_piece(&semi, [0., 0.5], 1e-6).unwrap();
        let (end1, _) = crate::post_rounding::circular_words_with_reserve(
            &piece1,
            [5., 0., 3.],
            1.0,
            9,
            1e-6,
            1e-9,
            crate::post_rounding::RadiusTolerance::default(),
            PI / 2.,
            None,
            gap,
        )
        .unwrap();
        assert_eq!(end1, [0., 5., 3.]);

        // Reserve strictly above output_tolerance is refused immediately.
        let refused = crate::post_rounding::circular_words_with_reserve(
            &piece1,
            [5., 0., 3.],
            1.0,
            9,
            1e-6,
            1e-9,
            crate::post_rounding::RadiusTolerance::default(),
            PI / 2.,
            None,
            2e-9,
        );
        assert!(refused.is_err());
    }
}
