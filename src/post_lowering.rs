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
/// Word searches spent on one curve: a count, so the answer is the same on
/// every computer.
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
    mut written: impl FnMut([f64; 2], Vec3, bool) -> Result<Option<Vec3>, String>,
) -> Result<Option<Vec<f64>>, String> {
    let fewest = native_arc_segments(sweep_rad, max_sweep_rad)?;
    let mut search = PieceSearch {
        // The longest stretch the sweep limit allows; the written sweep of a
        // block is held to the limit by the word search itself.
        longest: if fewest == 1 {
            1.
        } else {
            (max_sweep_rad.min(TAU) / sweep_rad.abs()).max(1. / fewest as f64)
        },
        left: WORD_SEARCHES,
        written: &mut written,
    };
    for pieces in fewest..=most.min(fewest + MORE_NATIVE_PIECES) {
        let mut cuts = Vec::new();
        if search.cut(0., start, pieces, &mut cuts)? {
            return Ok(Some(cuts));
        }
        if search.left == 0 {
            break;
        }
    }
    Ok(None)
}
struct PieceSearch<'a, W> {
    longest: f64,
    left: u32,
    written: &'a mut W,
}
impl<W: FnMut([f64; 2], Vec3, bool) -> Result<Option<Vec3>, String>> PieceSearch<'_, W> {
    /// Cut what is left after `from` into at most `pieces` pieces.
    fn cut(
        &mut self,
        from: f64,
        position: Vec3,
        pieces: u64,
        cuts: &mut Vec<f64>,
    ) -> Result<bool, String> {
        const ROUNDING: f64 = 1e-12;
        let rest = 1. - from;
        let all = rest <= self.longest + ROUNDING;
        let top = if all { rest } else { self.longest };
        for step in 0..STRETCHES {
            let to = if all && step == 0 {
                1.
            } else {
                from + top * (1. - f64::from(step) / f64::from(STRETCHES))
            };
            // Shorter stretches leave more than the other pieces can take.
            if 1. - to > (pieces - 1) as f64 * (self.longest + ROUNDING) {
                return Ok(false);
            }
            if self.left == 0 {
                return Ok(false);
            }
            self.left -= 1;
            let Some(end) = (self.written)([from, to], position, to == 1. && from > 0.)? else {
                continue;
            };
            cuts.push(to);
            if to == 1. || self.cut(to, end, pieces - 1, cuts)? {
                return Ok(true);
            }
            cuts.pop();
        }
        Ok(false)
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
