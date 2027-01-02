//! Choose representable circular words; the separate decoder still reads NC.
use crate::{
    motion::{Curve, Vec3},
    post::{curve_difference, format_number},
};
use std::f64::consts::{PI, TAU};

/// A controller's accepted mismatch between the start and end radius of
/// circular words (LinuxCNC `arc_data_ijk`, interp_arc.cc): accepted when
/// the absolute error is at most `absolute_mm`, or when the relative error
/// (to the larger radius) is at most `relative` and the absolute error at
/// most 100 x `absolute_mm`. `relative` 0 leaves only the absolute bound;
/// `absolute_mm` 0 demands exactly consistent words.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RadiusTolerance {
    pub absolute_mm: f64,
    #[serde(default)]
    pub relative: f64,
    /// The mismatch the post may write (0: exactly consistent words only,
    /// whatever the controller accepts; at most `absolute_mm`). Declared by
    /// a dialect whose controller documents its tolerance and whose arcs
    /// are to stay arcs at the output's decimals.
    #[serde(default)]
    pub written_mm: f64,
}
impl RadiusTolerance {
    pub fn valid(&self) -> bool {
        self.absolute_mm.is_finite()
            && (0. ..=0.005).contains(&self.absolute_mm)
            && self.relative.is_finite()
            && (0. ..=0.001).contains(&self.relative)
            && self.written_mm.is_finite()
            && (0. ..=self.absolute_mm).contains(&self.written_mm)
    }
    pub fn accepts(&self, r1: f64, r2: f64) -> bool {
        self.accepts_error((r1 - r2).abs(), r1.max(r2))
    }
    /// The same rule for a radius mismatch `error` computed elsewhere
    /// (`ArcRadii`), `larger` being the larger radius.
    pub fn accepts_error(&self, error: f64, larger: f64) -> bool {
        error <= self.absolute_mm
            || (error <= 100. * self.absolute_mm && error <= self.relative * larger)
    }
    /// Whether the controller accepts circular words with these radii.
    pub fn accepts_arc(&self, radii: &ArcRadii) -> bool {
        self.accepts_error(radii.error, radii.start.max(radii.end))
    }
}

/// The value a decoder reads from `value` written with `decimals` decimals:
/// `format_number(value, decimals)` parsed, without the text when the digit
/// the rounding turns on is clear.
///
/// With `scaled = value * 10^decimals` under 1e9 in size (so its rounding
/// error is under 2e-7) and more than 1e-3 from a half, the text's last digit
/// is `k = round(scaled)` whichever way a tie would go, and the text parses
/// to the binary64 nearest k / 10^decimals, which is what the division gives
/// (k and 10^decimals are exact, and division is correctly rounded). A zero
/// word is written without a sign. Anything else takes the text.
fn word_value(value: f64, decimals: usize) -> Result<f64, String> {
    if !value.is_finite() || value.abs() > 1e6 {
        return Err("invalid post number".into());
    }
    let power = 10f64.powi(decimals as i32);
    let scaled = value * power;
    if decimals <= 9 && scaled.abs() < 1e9 && ((scaled - scaled.floor()) - 0.5).abs() > 1e-3 {
        let k = scaled.round();
        return Ok(if k == 0. { 0. } else { k / power });
    }
    format_number(value, decimals)?
        .parse::<f64>()
        .map_err(|e| e.to_string())
}

/// Start and end radius (mm) of circular words, and their mismatch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcRadii {
    pub start: f64,
    pub end: f64,
    pub error: f64,
}

/// Word grid used to decide arc radii exactly: 1/(2 x 10^9) output units
/// holds every word of up to 9 decimals, and half of one (lathe X words
/// written as diameters).
const WORD_GRID: f64 = 2e9;

/// The integer `k` such that `mm` is the value a decoder gets from the word
/// k / WORD_GRID (parsed, then scaled by `unit`), or None when no such word
/// exists. k / WORD_GRID is exactly rounded, as parsing the word's text is.
fn on_word_grid(mm: f64, unit: f64) -> Option<i128> {
    let k = (mm / unit * WORD_GRID).round_ties_even();
    (k.abs() <= 9e15 && k / WORD_GRID * unit == mm).then_some(k as i128)
}

/// Radii of circular words in the plane `(u, v)`: `start` and `end` are the
/// positions (mm), `offset` the centre offset words times `unit`.
///
/// Decided without the platform's libm, so every platform, and the Python
/// decoder, gets the same answer (issue #169: glibc's `hypot` and macOS's
/// disagreed by one bit and flipped a zero-tolerance check):
/// - When every value is a word (`on_word_grid`), the squared radii are exact
///   integers on the word grid, so words with exactly equal radii have error
///   exactly 0, and a zero tolerance stays strict without an epsilon. Other
///   errors are |A - B| / (sqrt A + sqrt B), from correctly rounded operations.
/// - When the start is a position no word wrote (e.g. a declared tool-change
///   position), it is a binary64 value: the radii are computed from it as a
///   controller does (centre = start + offset), with correctly rounded
///   operations only.
pub fn arc_radii(start: [f64; 2], end: [f64; 2], offset: [f64; 2], unit: f64) -> ArcRadii {
    let grid = |mm: f64| on_word_grid(mm, unit);
    if let (Some(su), Some(sv), Some(eu), Some(ev), Some(iu), Some(iv)) = (
        grid(start[0]),
        grid(start[1]),
        grid(end[0]),
        grid(end[1]),
        grid(offset[0]),
        grid(offset[1]),
    ) {
        // |values| <= 9e15, so each squared radius is below 1.5e33 < i128::MAX.
        let a = iu * iu + iv * iv;
        let (x, y) = (eu - su - iu, ev - sv - iv);
        let b = x * x + y * y;
        let scale = unit / WORD_GRID;
        let (ra, rb) = ((a as f64).sqrt(), (b as f64).sqrt());
        let error = if a == b {
            0.
        } else {
            (a - b).abs() as f64 / (ra + rb) * scale
        };
        return ArcRadii {
            start: ra * scale,
            end: rb * scale,
            error,
        };
    }
    let center = [start[0] + offset[0], start[1] + offset[1]];
    let (x, y) = (start[0] - center[0], start[1] - center[1]);
    let (ex, ey) = (end[0] - center[0], end[1] - center[1]);
    let (r1, r2) = ((x * x + y * y).sqrt(), (ex * ex + ey * ey).sqrt());
    ArcRadii {
        start: r1,
        end: r2,
        error: (r1 - r2).abs(),
    }
}

fn gcd_u128(mut a: u128, mut b: u128) -> u128 {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a
}

/// Bit-exact cache key for `circular_words`, avoiding per-call `String`
/// formatting while preserving `-0.0` vs `+0.0` and distinct float bit patterns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Question {
    kind: u8,
    source_start: [u64; 3],
    source_end: [u64; 3],
    source_center: [u64; 3],
    plane: u8,
    sweep_rad: u64,
    start: [u64; 3],
    unit: u64,
    decimals: usize,
    geometry_tolerance: u64,
    output_tolerance: u64,
    error_reserve_mm: u64,
    radius_tolerance: [u64; 3],
    max_sweep_rad: u64,
    close_to: Option<[u64; 3]>,
}

impl Question {
    #[allow(clippy::too_many_arguments)]
    fn new(
        source: &Curve,
        start: Vec3,
        unit: f64,
        decimals: usize,
        geometry_tolerance: f64,
        output_tolerance: f64,
        radius_tolerance: RadiusTolerance,
        max_sweep_rad: f64,
        close_to: Option<Vec3>,
        error_reserve_mm: f64,
    ) -> Self {
        let plane_id = |p: crate::motion::Plane| match p {
            crate::motion::Plane::Xy => 0,
            crate::motion::Plane::Xz => 1,
            crate::motion::Plane::Yz => 2,
        };
        let (kind, source_start, source_end, source_center, plane, sweep_rad) = match *source {
            Curve::Line { start, end } => (
                0,
                start.map(f64::to_bits),
                end.map(f64::to_bits),
                [0; 3],
                0,
                0,
            ),
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => (
                1,
                start.map(f64::to_bits),
                end.map(f64::to_bits),
                center.map(f64::to_bits),
                plane_id(plane),
                sweep_rad.to_bits(),
            ),
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => (
                2,
                start.map(f64::to_bits),
                end.map(f64::to_bits),
                center.map(f64::to_bits),
                plane_id(plane),
                sweep_rad.to_bits(),
            ),
        };
        Self {
            kind,
            source_start,
            source_end,
            source_center,
            plane,
            sweep_rad,
            start: start.map(f64::to_bits),
            unit: unit.to_bits(),
            decimals,
            geometry_tolerance: geometry_tolerance.to_bits(),
            output_tolerance: output_tolerance.to_bits(),
            error_reserve_mm: error_reserve_mm.to_bits(),
            radius_tolerance: [
                radius_tolerance.absolute_mm.to_bits(),
                radius_tolerance.relative.to_bits(),
                radius_tolerance.written_mm.to_bits(),
            ],
            max_sweep_rad: max_sweep_rad.to_bits(),
            close_to: close_to.map(|v| v.map(f64::to_bits)),
        }
    }
}

/// Quantize `value_mm` to the output decimal grid (in mm) and return its exact
/// `WORD_GRID` integer coordinate without re-running `on_word_grid` on the fast path.
fn quantize_with_grid(
    value_mm: f64,
    unit: f64,
    decimals: usize,
    power: f64,
    mult: i128,
) -> Result<(f64, Option<i128>), String> {
    let value = value_mm / unit;
    if !value.is_finite() || value.abs() > 1e6 {
        return Err("invalid post number".into());
    }
    let scaled = value * power;
    if decimals <= 9 && scaled.abs() < 1e9 && ((scaled - scaled.floor()) - 0.5).abs() > 1e-3 {
        let k = scaled.round();
        if k == 0. {
            return Ok((0., Some(0)));
        }
        let mm = (k / power) * unit;
        // For unit == 1.0, (k * mult) / WORD_GRID == k / power for all |value| <= 1e6.
        // For unit == 25.4, keep |value| <= 2e5 so round-trip division by 25.4 stays
        // well within 0.5 ticks on WORD_GRID; fall back to `on_word_grid` above that.
        let grid = if unit == 1. || value.abs() <= 2e5 {
            Some((k as i128) * mult)
        } else {
            on_word_grid(mm, unit)
        };
        return Ok((mm, grid));
    }
    let word = format_number(value, decimals)?
        .parse::<f64>()
        .map_err(|e| e.to_string())?;
    let mm = word * unit;
    Ok((mm, on_word_grid(mm, unit)))
}

#[inline]
fn radii_from_grid(a: i128, b: i128, scale: f64) -> ArcRadii {
    let (ra, rb) = ((a as f64).sqrt(), (b as f64).sqrt());
    let error = if a == b {
        0.
    } else {
        (a - b).abs() as f64 / (ra + rb) * scale
    };
    ArcRadii {
        start: ra * scale,
        end: rb * scale,
        error,
    }
}

/// `max_sweep_rad`: the largest sweep the machine accepts in one block;
/// candidates whose written sweep exceeds it are not taken.
///
/// A post asks for an arc's words twice running, once to decide how the arc
/// is written and once to write it: the last answer is kept per thread and
/// given again for the same question, compared bit for bit.
#[allow(clippy::too_many_arguments)]
pub fn circular_words(
    source: &Curve,
    start: Vec3,
    unit: f64,
    decimals: usize,
    geometry_tolerance: f64,
    output_tolerance: f64,
    radius_tolerance: RadiusTolerance,
    max_sweep_rad: f64,
) -> Result<(Vec3, Vec3), String> {
    circular_words_closing(
        source,
        start,
        unit,
        decimals,
        geometry_tolerance,
        output_tolerance,
        radius_tolerance,
        max_sweep_rad,
        None,
    )
}

/// Like `circular_words`, with an optional `close_to` target: when `Some(p)`
/// (the closing piece of a split closed arc/helix), the written in-plane
/// endpoint is held at `p` so planar closure (`check_closure`) is exact.
#[allow(clippy::too_many_arguments)]
pub fn circular_words_closing(
    source: &Curve,
    start: Vec3,
    unit: f64,
    decimals: usize,
    geometry_tolerance: f64,
    output_tolerance: f64,
    radius_tolerance: RadiusTolerance,
    max_sweep_rad: f64,
    close_to: Option<Vec3>,
) -> Result<(Vec3, Vec3), String> {
    circular_words_with_reserve(
        source,
        start,
        unit,
        decimals,
        geometry_tolerance,
        output_tolerance,
        radius_tolerance,
        max_sweep_rad,
        close_to,
        0.,
    )
}

/// Like `circular_words_closing`, also reserving `error_reserve_mm` (the
/// unsplit source curve's `endpoint_gap`, charged by `IntentChecker` on split
/// native pieces) against `output_tolerance`: accepted candidates satisfy
/// `error + error_reserve_mm <= output_tolerance` while keeping
/// `output_tolerance` itself at the machine's configured tolerance.
#[allow(clippy::too_many_arguments)]
pub fn circular_words_with_reserve(
    source: &Curve,
    start: Vec3,
    unit: f64,
    decimals: usize,
    geometry_tolerance: f64,
    output_tolerance: f64,
    radius_tolerance: RadiusTolerance,
    max_sweep_rad: f64,
    close_to: Option<Vec3>,
    error_reserve_mm: f64,
) -> Result<(Vec3, Vec3), String> {
    let error_reserve_mm = if error_reserve_mm == 0. {
        0.
    } else {
        error_reserve_mm
    };
    type Answer = Result<(Vec3, Vec3), String>;
    thread_local! {
        static LAST: std::cell::RefCell<Option<(Question, Answer)>> = const { std::cell::RefCell::new(None) };
    }
    let question = Question::new(
        source,
        start,
        unit,
        decimals,
        geometry_tolerance,
        output_tolerance,
        radius_tolerance,
        max_sweep_rad,
        close_to,
        error_reserve_mm,
    );
    if let Some(answer) = LAST.with(|last| {
        last.borrow()
            .as_ref()
            .and_then(|(asked, answer)| (*asked == question).then(|| answer.clone()))
    }) {
        return answer;
    }
    let answer = choose_circular_words(
        source,
        start,
        unit,
        decimals,
        geometry_tolerance,
        output_tolerance,
        radius_tolerance,
        max_sweep_rad,
        close_to,
        error_reserve_mm,
    );
    LAST.with(|last| *last.borrow_mut() = Some((question, answer.clone())));
    answer
}

#[allow(clippy::too_many_arguments)]
fn choose_circular_words(
    source: &Curve,
    start: Vec3,
    unit: f64,
    decimals: usize,
    geometry_tolerance: f64,
    output_tolerance: f64,
    radius_tolerance: RadiusTolerance,
    max_sweep_rad: f64,
    close_to: Option<Vec3>,
    error_reserve_mm: f64,
) -> Result<(Vec3, Vec3), String> {
    if ![1., 25.4].contains(&unit)
        || !(2..=9).contains(&decimals)
        || !output_tolerance.is_finite()
        || !(1e-9..=0.1).contains(&output_tolerance)
        || !error_reserve_mm.is_finite()
        || error_reserve_mm < 0.
        || !radius_tolerance.valid()
        || start.iter().any(|v| !v.is_finite() || v.abs() > 1e6)
    {
        return Err("invalid circular word rounding parameters".into());
    }
    if error_reserve_mm > output_tolerance {
        return Err("source endpoint gap exceeds output tolerance for split circular piece".into());
    }
    source.prepare(geometry_tolerance)?;
    let (center, plane, sweep, helix) = match source {
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        } => (*center, *plane, *sweep_rad, false),
        Curve::Helix {
            center,
            plane,
            sweep_rad,
            ..
        } => (*center, *plane, *sweep_rad, true),
        _ => return Err("circular words require an arc or helix".into()),
    };
    if sweep.abs() > TAU {
        return Err("split multi-turn circular output before formatting".into());
    }
    let [u, v, a] = plane.axes();
    let power = 10f64.powi(decimals as i32);
    let mult = 2_000_000_000_i128 / 10_i128.pow(decimals as u32);
    let scale = unit / WORD_GRID;
    let quantize = |value: f64| word_value(value / unit, decimals).map(|word| word * unit);
    let source_end = source.end();
    let mut end = source_end;
    for value in &mut end {
        *value = quantize(*value)?;
    }
    // A source closed in its plane (a full turn: adaptive orbits, helical
    // bores) is written as a full circle: the end word repeats the actual
    // start, which is already representable (it is the decoded position).
    // That makes the start and end radii identical whatever the centre words,
    // so radius consistency is exact; only the I/J rounding remains, and the
    // independent comparison below bounds it against the source. Rounding the
    // source end instead would open the circle whenever the start was moved
    // by an earlier block's word choice. (LinuxCNC G2/G3 "full circle" when
    // the end equals the start with I/J offsets; FANUC/Haas likewise with
    // I/J, never R.)
    let closed = {
        let (a0, a1) = (source.start(), source_end);
        a0[u] == a1[u] && a0[v] == a1[v]
    };
    if closed {
        end[u] = start[u];
        end[v] = start[v];
    } else if let Some(target) = close_to {
        if target.iter().any(|v| !v.is_finite() || v.abs() > 1e6) {
            return Err("invalid circular word rounding parameters".into());
        }
        // Final piece of a split closed orbit: hold the in-plane end at the
        // orbit's actual decoded start so planar closure is exact.
        end[u] = target[u];
        end[v] = target[v];
    }
    if !helix {
        end[a] = start[a];
    }
    if helix && end[a] == start[a] {
        return Err(
            "helix pitch collapses at output precision; increase decimals or use bounded lowering"
                .into(),
        );
    }
    let mut offsets = [0.; 3];
    for k in [u, v] {
        offsets[k] = quantize(center[k] - start[k])?;
    }
    let closes_most = radius_tolerance
        .written_mm
        .max((geometry_tolerance * 0.5).max(1e-9));
    let assess_with_radii = |end: Vec3, offsets: Vec3, radii: ArcRadii| -> Option<f64> {
        if radii.start < 1e-6 || !radius_tolerance.accepts_arc(&radii) {
            return None;
        }
        // The arc below sweeps from the start to the direction of the end at
        // the start radius, so it misses the end by the radius mismatch, and
        // `prepare` refuses it beyond `closes_within` (at most `closes_most`).
        // Words further apart than that, with a margin a thousand times the
        // rounding of either computation, are refused here without building
        // the arc: nearly every candidate of the searches below.
        if radii.error > closes_most + 1e-9 {
            return None;
        }
        let mut c = start;
        for k in [u, v] {
            c[k] += offsets[k];
        }
        let x = start[u] - c[u];
        let y = start[v] - c[v];
        let ex = end[u] - c[u];
        let ey = end[v] - c[v];
        let angle = (x * ey - y * ex).atan2(x * ex + y * ey);
        let mut w = if sweep > 0. {
            angle.rem_euclid(TAU)
        } else {
            -(-angle).rem_euclid(TAU)
        };
        if w == 0. {
            w = sweep.signum() * TAU;
        }
        // The arc as written, not as planned, is what the controller runs: a
        // half turn whose rounded words span a hair more than the machine's
        // largest sweep is not one it accepts.
        if w.abs() > max_sweep_rad {
            return None;
        }
        let curve = if helix {
            Curve::Helix {
                start,
                end,
                center: c,
                plane,
                sweep_rad: w,
            }
        } else {
            Curve::Arc {
                start,
                end,
                center: c,
                plane,
                sweep_rad: w,
            }
        };
        // The written arc as the decoder will read it: from the start round
        // the written centre, so its end misses the written end by the
        // words' radius mismatch. Words are exactly consistent (the arc
        // closes within half the source tolerance) unless the dialect
        // declares a mismatch it may write (`written_mm`, within what the
        // controller accepts): then the session that certifies the block
        // prepares the decoded arc at the output tolerance,
        // `curve_difference` below charges the mismatch to the error (the
        // controller's path between the two radii is not known closer), and
        // the block is replayed as one circle (`post::replay_curve`), which
        // is proven to stay between the two radii for at most half a turn:
        // a longer arc keeps exactly consistent words.
        let exact = (geometry_tolerance * 0.5).max(1e-9);
        let closes_within = if w.abs() <= PI {
            radius_tolerance.written_mm.max(exact)
        } else {
            exact
        };
        curve.prepare(closes_within).ok()?;
        let error = curve_difference(source, &curve, geometry_tolerance).ok()?;
        (error + error_reserve_mm <= output_tolerance).then_some(error)
    };
    let assess = |end: Vec3, offsets: Vec3| -> Option<f64> {
        let radii = arc_radii(
            [start[u], start[v]],
            [end[u], end[v]],
            [offsets[u], offsets[v]],
            unit,
        );
        assess_with_radii(end, offsets, radii)
    };
    if assess(end, offsets).is_some() {
        return Ok((end, offsets));
    }
    let step = unit * 10f64.powi(-(decimals as i32));
    if closed {
        // The end stays the start (a closed curve must close exactly); only
        // the centre words may move. Search the representable centres next to
        // the authored one, keeping the smallest independently assessed error.
        let mut best: Option<(f64, Vec3)> = None;
        for iu in -2..=2 {
            for iv in -2..=2 {
                let mut o = [0.; 3];
                o[u] = quantize(center[u] - start[u] + iu as f64 * step)?;
                o[v] = quantize(center[v] - start[v] + iv as f64 * step)?;
                if let Some(error) = assess(end, o)
                    && best.as_ref().is_none_or(|b| error < b.0)
                {
                    best = Some((error, o));
                }
            }
        }
        return best.map(|(_, o)| (end, o)).ok_or_else(|| {
            "no full-circle centre words within the error budget at configured precision; \
             increase decimals or use bounded lowering"
                .into()
        });
    }
    let start_grid = match (on_word_grid(start[u], unit), on_word_grid(start[v], unit)) {
        (Some(su), Some(sv)) => Some((su, sv)),
        _ => None,
    };
    // Every accepted candidate satisfies `radii.error <= max_err`.
    let max_err = if radius_tolerance.absolute_mm == 0. {
        0.
    } else if radius_tolerance.relative == 0. {
        (closes_most + 1e-9).min(radius_tolerance.absolute_mm)
    } else {
        (closes_most + 1e-9).min(100. * radius_tolerance.absolute_mm)
    };
    let axial_end_delta = (source_end[a] - end[a]).abs();
    let end_distance = |eu: f64, ev: f64| {
        (source_end[u] - eu)
            .hypot(source_end[v] - ev)
            .hypot(axial_end_delta)
    };
    // Upper bound (in mm) within which every quantized candidate offset stays
    // strictly inside `1e6` output units (never triggering `invalid post number`)
    // AND strictly inside the `WORD_GRID` exact-roundtrip band (`2e5` in for inch).
    let grid_cap = if unit == 1. { 9.9e5 } else { 2e5 * 25.4 };
    let mut best: Option<(f64, Vec3, Vec3)> = None;
    // At most 625 candidates. Project the authored centre onto each rounded
    // chord's bisector, then test nearby representable IJK words. Nothing in
    // the decoder is adjusted: these corrected words are what will be emitted.
    let mut eu_local = [(0., None); 5];
    let mut ev_local = [(0., None); 5];
    let (eu_local_slice, ev_local_slice) = if close_to.is_some() {
        eu_local[0] = (end[u], on_word_grid(end[u], unit));
        ev_local[0] = (end[v], on_word_grid(end[v], unit));
        (&eu_local[..1], &ev_local[..1])
    } else {
        for (idx, d) in (-2..=2).enumerate() {
            eu_local[idx] =
                quantize_with_grid(end[u] + d as f64 * step, unit, decimals, power, mult)?;
            ev_local[idx] =
                quantize_with_grid(end[v] + d as f64 * step, unit, decimals, power, mult)?;
        }
        (&eu_local[..], &ev_local[..])
    };
    for &(eu, eu_g) in eu_local_slice {
        for &(ev, ev_g) in ev_local_slice {
            let mut e = end;
            e[u] = eu;
            e[v] = ev;
            let dx = eu - start[u];
            let dy = ev - start[v];
            let length2 = dx * dx + dy * dy;
            if length2 == 0. {
                continue;
            }
            let shift = ((center[u] - (start[u] + eu) * 0.5) * dx
                + (center[v] - (start[v] + ev) * 0.5) * dy)
                / length2;
            let projected = [
                center[u] - shift * dx - start[u],
                center[v] - shift * dy - start[v],
            ];
            let inner_safe = projected[0].abs().max(projected[1].abs()) + 3. * step < grid_cap;
            // `curve_difference` is bounded below by `distance(source.end(), e)`
            // (`post::curve_difference_model`), so an endpoint already past the
            // output budget or current best cannot improve `best`.
            if inner_safe {
                let d_end = end_distance(eu, ev);
                if d_end + error_reserve_mm > output_tolerance
                    || best.as_ref().is_some_and(|b| d_end >= b.0)
                {
                    continue;
                }
            }
            if let (Some((su, sv)), Some(eu_g), Some(ev_g)) = (start_grid, eu_g, ev_g)
                && inner_safe
            {
                let dx_g = eu_g - su;
                let dy_g = ev_g - sv;
                let c_g = dx_g * dx_g + dy_g * dy_g;
                let r_start_max =
                    (projected[0].abs() + 3. * step).hypot(projected[1].abs() + 3. * step) / scale;
                let diff_limit = if max_err == 0. {
                    0.
                } else {
                    (max_err / scale) * (2. * r_start_max + max_err / scale) * 1.01 + 1.
                };
                // Every quantized offset lies on `mult` ticks, so `2*(dx_g*iu + dy_g*iv)`
                // is a multiple of `g = 2 * mult * gcd(|dx_g|, |dy_g|)`.
                let g = (2 * mult as u128) * gcd_u128(dx_g.unsigned_abs(), dy_g.unsigned_abs());
                if g > 0 {
                    let rem = c_g.unsigned_abs() % g;
                    let min_diff = rem.min(g - rem);
                    if (max_err == 0. && min_diff > 0) || (min_diff as f64) > diff_limit {
                        continue;
                    }
                }
                let mut ou_local = [(0., None); 5];
                let mut ov_local = [(0., None); 5];
                for (idx, i) in (-2..=2).enumerate() {
                    ou_local[idx] = quantize_with_grid(
                        projected[0] + i as f64 * step,
                        unit,
                        decimals,
                        power,
                        mult,
                    )?;
                    ov_local[idx] = quantize_with_grid(
                        projected[1] + i as f64 * step,
                        unit,
                        decimals,
                        power,
                        mult,
                    )?;
                }
                for (ou, iu_g) in ou_local {
                    for (ov, iv_g) in ov_local {
                        let mut o = [0.; 3];
                        o[u] = ou;
                        o[v] = ov;
                        let error = if let (Some(iu), Some(iv)) = (iu_g, iv_g) {
                            let delta = 2 * (dx_g * iu + dy_g * iv) - c_g;
                            let diff = delta.unsigned_abs();
                            if (max_err == 0. && diff != 0) || (diff as f64) > diff_limit {
                                continue;
                            }
                            let a_sq = iu * iu + iv * iv;
                            let b_sq = a_sq - delta;
                            assess_with_radii(e, o, radii_from_grid(a_sq, b_sq, scale))
                        } else {
                            assess(e, o)
                        };
                        if let Some(error) = error
                            && best.as_ref().is_none_or(|b| error < b.0)
                        {
                            best = Some((error, e, o));
                        }
                    }
                }
                continue;
            }
            for iu in -2..=2 {
                for iv in -2..=2 {
                    let mut o = [0.; 3];
                    o[u] = quantize(projected[0] + iu as f64 * step)?;
                    o[v] = quantize(projected[1] + iv as f64 * step)?;
                    if let Some(error) = assess(e, o)
                        && best.as_ref().is_none_or(|b| error < b.0)
                    {
                        best = Some((error, e, o));
                    }
                }
            }
        }
    }
    if best.is_none() {
        // A short local square around the projected centre can miss every
        // sufficiently radius-consistent grid point. Search along the chord's
        // bisector instead: quantize one centre word, solve the equal-radius
        // equation for the other, then quantize and independently assess it.
        // Keep already successful output unchanged. This fallback is at most
        // 169 * 129 candidates, regardless of coordinate magnitude/precision.
        // Coarse grids (e.g. 3-decimal mm) need a wider endpoint neighbourhood:
        // radius-consistent lattice pairs are sparse, but within the output
        // budget there are typically many. Every candidate is still assessed
        // against the full source curve and output tolerance.
        let room = (output_tolerance - error_reserve_mm).max(0.);
        let steps = (4. * room / step).ceil().clamp(2., 64.) as i32;
        let reach = (room / step).ceil().clamp(2., 6.) as i32;
        let span = (2 * reach + 1) as usize;
        let mut eu_wide = [(0., None); 13];
        let mut ev_wide = [(0., None); 13];
        let (eu_wide_slice, ev_wide_slice) = if close_to.is_some() {
            eu_wide[0] = (end[u], on_word_grid(end[u], unit));
            ev_wide[0] = (end[v], on_word_grid(end[v], unit));
            (&eu_wide[..1], &ev_wide[..1])
        } else {
            for (idx, d) in (-reach..=reach).enumerate() {
                eu_wide[idx] =
                    quantize_with_grid(end[u] + d as f64 * step, unit, decimals, power, mult)?;
                ev_wide[idx] =
                    quantize_with_grid(end[v] + d as f64 * step, unit, decimals, power, mult)?;
            }
            (&eu_wide[..span], &ev_wide[..span])
        };
        for &(eu, eu_g) in eu_wide_slice {
            for &(ev, ev_g) in ev_wide_slice {
                let mut e = end;
                e[u] = eu;
                e[v] = ev;
                let d = [eu - start[u], ev - start[v]];
                let length2 = d[0] * d[0] + d[1] * d[1];
                if length2 == 0. {
                    continue;
                }
                let original = [center[u] - start[u], center[v] - start[v]];
                let shift = (original[0] * d[0] + original[1] * d[1] - length2 / 2.) / length2;
                let projected = [original[0] - shift * d[0], original[1] - shift * d[1]];
                let solved = usize::from(d[1].abs() > d[0].abs());
                let free = 1 - solved;
                let pad = (steps + 2) as f64 * step;
                let inner_safe = projected[0].abs().max(projected[1].abs()) + pad < grid_cap;
                if inner_safe {
                    let d_end = end_distance(eu, ev);
                    if d_end + error_reserve_mm > output_tolerance
                        || best.as_ref().is_some_and(|b| d_end >= b.0)
                    {
                        continue;
                    }
                }
                if let (Some((su, sv)), Some(eu_g), Some(ev_g)) = (start_grid, eu_g, ev_g)
                    && inner_safe
                {
                    let dx_g = eu_g - su;
                    let dy_g = ev_g - sv;
                    let c_g = dx_g * dx_g + dy_g * dy_g;
                    let r_start_max =
                        (projected[0].abs() + pad).hypot(projected[1].abs() + pad) / scale;
                    let diff_limit = if max_err == 0. {
                        0.
                    } else {
                        (max_err / scale) * (2. * r_start_max + max_err / scale) * 1.01 + 1.
                    };
                    let g = (2 * mult as u128) * gcd_u128(dx_g.unsigned_abs(), dy_g.unsigned_abs());
                    if g > 0 {
                        let rem = c_g.unsigned_abs() % g;
                        let min_diff = rem.min(g - rem);
                        if (max_err == 0. && min_diff > 0) || (min_diff as f64) > diff_limit {
                            continue;
                        }
                    }
                    let (d_free_g, d_solved_g) = if free == 0 {
                        (dx_g, dy_g)
                    } else {
                        (dy_g, dx_g)
                    };
                    let den = (2 * mult as u128) * d_solved_g.unsigned_abs();
                    // Check if `projected[free] + n * step` stays strictly clear of
                    // half-step ties for every `n in -steps..=steps`, so `k_free(n) = k0 + n`.
                    let base_free_val = projected[free] / unit;
                    let base_free_scaled = base_free_val * power;
                    let base_frac = base_free_scaled - base_free_scaled.floor();
                    let linear_free = decimals <= 9
                        && (base_free_scaled.abs() + steps as f64 + 1.) < 1e9
                        && (base_free_val.abs() + (steps as f64 + 1.) / power)
                            <= if unit == 1. { 9.9e5 } else { 2e5 }
                        && (base_frac - 0.5).abs() > 2e-3;
                    if linear_free && den > 0 {
                        // For every integer `k_solved`, `2*(d_free_g*ifree + d_solved_g*(k_solved*mult)) - c_g`
                        // is congruent to `-num (mod den)` where `num = c_g - 2*d_free_g*ifree`,
                        // so `|a - b| >= min(num mod den, den - (num mod den))` regardless of rounding.
                        let k0 = base_free_scaled.round() as i128;
                        let den_i = den as i128;
                        let ifree_start = (k0 - steps as i128) * mult;
                        let mut r = (c_g - 2 * d_free_g * ifree_start).rem_euclid(den_i) as u128;
                        let step_rem = (-2 * d_free_g * mult).rem_euclid(den_i) as u128;
                        for n in -steps..=steps {
                            let min_diff = r.min(den - r);
                            let next_r = r + step_rem;
                            r = if next_r >= den { next_r - den } else { next_r };
                            if (max_err == 0. && min_diff != 0) || (min_diff as f64) > diff_limit {
                                continue;
                            }
                            let k_free = k0 + n as i128;
                            let ifree = k_free * mult;
                            let p_free = if k_free == 0 {
                                0.
                            } else {
                                (k_free as f64 / power) * unit
                            };
                            let raw_solved = (length2 / 2. - d[free] * p_free) / d[solved];
                            let (p_solved, g_solved) =
                                quantize_with_grid(raw_solved, unit, decimals, power, mult)?;
                            let mut pair = [0.; 2];
                            pair[free] = p_free;
                            pair[solved] = p_solved;
                            let mut o = [0.; 3];
                            o[u] = pair[0];
                            o[v] = pair[1];
                            let error = if let Some(isolved) = g_solved {
                                let delta = 2 * (d_free_g * ifree + d_solved_g * isolved) - c_g;
                                let diff = delta.unsigned_abs();
                                if (max_err == 0. && diff != 0) || (diff as f64) > diff_limit {
                                    continue;
                                }
                                let a_sq = ifree * ifree + isolved * isolved;
                                let b_sq = a_sq - delta;
                                assess_with_radii(e, o, radii_from_grid(a_sq, b_sq, scale))
                            } else {
                                assess(e, o)
                            };
                            if let Some(error) = error
                                && best.as_ref().is_none_or(|b| error < b.0)
                            {
                                best = Some((error, e, o));
                            }
                        }
                        continue;
                    }
                    for n in -steps..=steps {
                        let (p_free, g_free) = quantize_with_grid(
                            projected[free] + n as f64 * step,
                            unit,
                            decimals,
                            power,
                            mult,
                        )?;
                        let raw_solved = (length2 / 2. - d[free] * p_free) / d[solved];
                        let (p_solved, g_solved) = if let Some(ifree) = g_free {
                            let val_s = raw_solved / unit;
                            let scaled_s = val_s * power;
                            if decimals <= 9 && scaled_s.abs() < 1e9 {
                                let frac = scaled_s - scaled_s.floor();
                                if (frac - 0.5).abs() > 1e-3 {
                                    let k_s = scaled_s.round();
                                    let isolved = (k_s as i128) * mult;
                                    let delta = 2 * (d_free_g * ifree + d_solved_g * isolved) - c_g;
                                    let diff = delta.unsigned_abs();
                                    if (max_err == 0. && diff != 0) || (diff as f64) > diff_limit {
                                        continue;
                                    }
                                    let mm = if k_s == 0. { 0. } else { (k_s / power) * unit };
                                    (mm, Some(isolved))
                                } else {
                                    // Near a half-step tie: bound both adjacent ticks before
                                    // paying for decimal formatting/parsing.
                                    let k_lo = scaled_s.floor() as i128;
                                    let k_hi = k_lo + 1;
                                    let diff_lo =
                                        (2 * (d_free_g * ifree + d_solved_g * (k_lo * mult)) - c_g)
                                            .unsigned_abs();
                                    let diff_hi =
                                        (2 * (d_free_g * ifree + d_solved_g * (k_hi * mult)) - c_g)
                                            .unsigned_abs();
                                    let best_diff = diff_lo.min(diff_hi);
                                    if (max_err == 0. && best_diff != 0)
                                        || (best_diff as f64) > diff_limit
                                    {
                                        continue;
                                    }
                                    quantize_with_grid(raw_solved, unit, decimals, power, mult)?
                                }
                            } else {
                                quantize_with_grid(raw_solved, unit, decimals, power, mult)?
                            }
                        } else {
                            quantize_with_grid(raw_solved, unit, decimals, power, mult)?
                        };
                        let mut pair = [0.; 2];
                        pair[free] = p_free;
                        pair[solved] = p_solved;
                        let mut o = [0.; 3];
                        o[u] = pair[0];
                        o[v] = pair[1];
                        let error = if let (Some(ifree), Some(isolved)) = (g_free, g_solved) {
                            let delta = 2 * (d_free_g * ifree + d_solved_g * isolved) - c_g;
                            let diff = delta.unsigned_abs();
                            if (max_err == 0. && diff != 0) || (diff as f64) > diff_limit {
                                continue;
                            }
                            let a_sq = ifree * ifree + isolved * isolved;
                            let b_sq = a_sq - delta;
                            assess_with_radii(e, o, radii_from_grid(a_sq, b_sq, scale))
                        } else {
                            assess(e, o)
                        };
                        if let Some(error) = error
                            && best.as_ref().is_none_or(|b| error < b.0)
                        {
                            best = Some((error, e, o));
                        }
                    }
                    continue;
                }
                for n in -steps..=steps {
                    let mut pair = [0.; 2];
                    pair[free] = quantize(projected[free] + n as f64 * step)?;
                    pair[solved] = quantize((length2 / 2. - d[free] * pair[free]) / d[solved])?;
                    let mut o = [0.; 3];
                    o[u] = pair[0];
                    o[v] = pair[1];
                    if let Some(error) = assess(e, o)
                        && best.as_ref().is_none_or(|b| error < b.0)
                    {
                        best = Some((error, e, o));
                    }
                }
            }
        }
    }
    best.map(|(_,e,o)|(e,o)).ok_or_else(||"no radius-consistent circular words at configured precision and error budget; increase decimals or use bounded lowering".into())
}

#[cfg(test)]
mod tests {
    const ABS_0_005: RadiusTolerance = RadiusTolerance {
        absolute_mm: 0.005,
        relative: 0.,
        written_mm: 0.,
    };
    /// The same, and the post may write that mismatch.
    const WRITES_0_005: RadiusTolerance = RadiusTolerance {
        absolute_mm: 0.005,
        relative: 0.,
        written_mm: 0.005,
    };
    /// The quick word value is the written text's, bit for bit: random
    /// values of every size and precision, values on and next to a rounding
    /// tie, zeros of both signs, and the range's ends.
    #[test]
    fn a_word_value_is_what_its_text_parses_to() {
        let text = |value: f64, decimals: usize| {
            format_number(value, decimals).map(|t| t.parse::<f64>().unwrap().to_bits())
        };
        let mut seed = 0x2545_f491_4f6c_dd1d_u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let mut checked = 0;
        for case in 0..400_000 {
            let decimals = 2 + case % 8;
            let step = 10f64.powi(-(decimals as i32));
            let size = [1e-4, 1., 50., 1e3, 1e6][case % 5];
            let base = ((next() % 2_000_001) as f64 / 1e6 - 1.) * size;
            let value = match case % 6 {
                // On a tie of the last decimal, and a few bits either side.
                0 | 1 => {
                    let tie = ((base / step).floor() + 0.5) * step;
                    f64::from_bits(tie.to_bits().wrapping_add(next() % 9).wrapping_sub(4))
                }
                // On a word, and a few bits either side.
                2 => {
                    let word = (base / step).round() * step;
                    f64::from_bits(word.to_bits().wrapping_add(next() % 9).wrapping_sub(4))
                }
                3 => [0., -0., 1e6, -1e6, step / 2., -step / 2., 1e-300, -1e-300][case / 6 % 8],
                _ => base,
            };
            assert_eq!(
                word_value(value, decimals).map(f64::to_bits),
                text(value, decimals),
                "{value:e} at {decimals} decimals"
            );
            checked += 1;
        }
        assert_eq!(checked, 400_000);
        assert!(word_value(1.000_000_1e6, 3).is_err() && word_value(f64::NAN, 3).is_err());
    }

    /// LinuxCNC 2.9 interp_arc.cc: rejected when abs > 100 T, or when
    /// rel > R and abs > T (T = CENTER_ARC_RADIUS_TOLERANCE_MM, R = 0.001).
    #[test]
    fn radius_tolerance_follows_linuxcnc_arc_data_ijk() {
        let linuxcnc = RadiusTolerance {
            absolute_mm: 0.00127,
            relative: 0.001,
            written_mm: 0.,
        };
        assert!(linuxcnc.accepts(2., 2.00127));
        // r = 2: 0.005 is 0.25 % and above T: LinuxCNC refuses it.
        assert!(!linuxcnc.accepts(2., 2.005));
        // r = 10: 0.005 is 0.05 %: accepted by the relative rule.
        assert!(linuxcnc.accepts(10., 10.005));
        // r = 200: 0.15 is within 0.1 % but above 100 T = 0.127.
        assert!(!linuxcnc.accepts(200., 200.15));
        assert!(linuxcnc.accepts(200., 200.12));
        let exact = RadiusTolerance {
            absolute_mm: 0.,
            relative: 0.001,
            written_mm: 0.,
        };
        assert!(exact.accepts(5., 5.) && !exact.accepts(5., 5.000001));
        assert!(
            !RadiusTolerance {
                absolute_mm: 0.006,
                relative: 0.,
                written_mm: 0.,
            }
            .valid()
        );
        assert!(
            !RadiusTolerance {
                absolute_mm: 0.001,
                relative: 0.002,
                written_mm: 0.,
            }
            .valid()
        );
    }

    use super::*;
    use crate::motion::Plane;

    /// Regression: an ordinary pocket arc around an r=4 island (Ø6 cutter).
    /// The previous segment's endpoint was already rounded (Y21.99983). At 3
    /// decimals no exactly radius-consistent words exist within the budget
    /// (chord lattice too coarse), which is why the generic Machine now
    /// defaults to 4 mm decimals; that must find words.
    #[test]
    fn four_decimal_island_arc_finds_consistent_words() {
        let source = Curve::Arc {
            start: [20.068992753242778, 21.99983, 8.5],
            end: [27.00017, 15.0, 8.5],
            center: [20.0, 15.000000000000002, 8.5],
            plane: Plane::Xy,
            sweep_rad: -1.5609402989751604,
        };
        assert!(
            circular_words(
                &source,
                [20.069, 22.0, 8.5],
                1.,
                3,
                1e-5,
                0.01,
                ABS_0_005,
                f64::INFINITY
            )
            .is_err()
        );
        let start = [20.069, 21.9998, 8.5];
        let (end, offsets) =
            circular_words(&source, start, 1., 4, 1e-5, 0.01, ABS_0_005, f64::INFINITY)
                .expect("representable words");
        // Decode the emitted words as a controller would (clockwise G2).
        let (x, y) = (-offsets[0], -offsets[1]);
        let (ex, ey) = (
            end[0] - start[0] - offsets[0],
            end[1] - start[1] - offsets[1],
        );
        let posted = Curve::Arc {
            start,
            end,
            center: [start[0] + offsets[0], start[1] + offsets[1], 8.5],
            plane: Plane::Xy,
            sweep_rad: -(-(x * ey - y * ex).atan2(x * ex + y * ey)).rem_euclid(TAU),
        };
        // Words must be exactly consistent at the engine's own tolerance...
        let r0 = offsets[0].hypot(offsets[1]);
        let r1 = (end[0] - start[0] - offsets[0]).hypot(end[1] - start[1] - offsets[1]);
        assert!(
            (r0 - r1).abs() <= 5e-6,
            "radius mismatch {}",
            (r0 - r1).abs()
        );
        for value in end.iter().chain(&offsets) {
            assert!((value * 1e4 - (value * 1e4).round()).abs() < 1e-6);
        }
        // ...and stay inside the output budget against the source arc.
        assert!(curve_difference(&source, &posted, 1e-5).unwrap() <= 0.01);
    }

    /// #58: a full orbit whose decoded start was moved off its rounded source
    /// start (by an earlier block's word choice) is still one full circle: the
    /// end word is the start, so the radii agree exactly, and the posted
    /// circle stays within the budget of the source.
    #[test]
    fn full_circle_words_close_on_a_moved_start() {
        for (plane, sweep) in [(Plane::Xy, TAU), (Plane::Xy, -TAU), (Plane::Xz, TAU)] {
            let [u, v, a] = plane.axes();
            let mut center = [0.; 3];
            center[u] = 7.5;
            center[a] = 3.;
            let mut point = center;
            point[u] += 1.764 * 0.2_f64.cos();
            point[v] += 1.764 * 0.2_f64.sin();
            let source = Curve::Arc {
                start: point,
                end: point,
                center,
                plane,
                sweep_rad: sweep,
            };
            let mut start = point;
            // Two grid steps away from the source start rounded alone.
            start[u] = (point[u] * 1e3).round() / 1e3 - 0.002;
            start[v] = (point[v] * 1e3).round() / 1e3 + 0.001;
            let (end, offsets) = circular_words(
                &source,
                start,
                1.,
                3,
                1e-5,
                0.01,
                RadiusTolerance::default(),
                f64::INFINITY,
            )
            .expect("full-circle words");
            assert_eq!(end, start);
            for value in offsets {
                assert!((value * 1e3 - (value * 1e3).round()).abs() < 1e-9);
            }
            let mut c = start;
            c[u] += offsets[u];
            c[v] += offsets[v];
            let posted = Curve::Arc {
                start,
                end,
                center: c,
                plane,
                sweep_rad: sweep,
            };
            assert!(curve_difference(&source, &posted, 1e-5).unwrap() <= 0.01);
        }
    }

    #[test]
    fn spiral_arc_words_add_their_radius_mismatch() {
        // Same circle; the posted end word sits 0.004 mm outside it, so the
        // controller cuts a spiral that strays up to 0.004 mm from the source.
        let arc = |end_radius: f64| Curve::Arc {
            start: [10., 0., 0.],
            end: [0., end_radius, 0.],
            center: [0.; 3],
            plane: Plane::Xy,
            sweep_rad: PI / 2.,
        };
        let exact = curve_difference(&arc(10.), &arc(10.), 1e-5).unwrap();
        let spiral = curve_difference(&arc(10.), &arc(10.004), 1e-5).unwrap();
        assert!(exact < 1e-4, "{exact}");
        assert!(spiral >= 0.004 + exact, "{spiral}");
    }

    #[test]
    fn anchored_bound_covers_entire_short_major_and_full_curves() {
        for plane in [Plane::Xy, Plane::Xz, Plane::Yz] {
            let [u, v, a] = plane.axes();
            for w in [0.001, 0.1, PI, 5.9, TAU] {
                for sign in [-1., 1.] {
                    for origin in [0., 100_000.] {
                        for helix in [false, true] {
                            let make = |shift: f64, sweep: f64| {
                                let mut center = [0.; 3];
                                center[u] = origin + shift;
                                center[v] = -origin;
                                center[a] = 3.;
                                let mut start = center;
                                let radius = 123.45 - shift;
                                start[u] += radius;
                                let mut end = center;
                                end[u] += radius * sweep.cos();
                                end[v] += radius * sweep.sin();
                                if helix {
                                    end[a] += 0.8 + shift * 0.01;
                                    Curve::Helix {
                                        start,
                                        end,
                                        center,
                                        plane,
                                        sweep_rad: sweep,
                                    }
                                } else {
                                    Curve::Arc {
                                        start,
                                        end,
                                        center,
                                        plane,
                                        sweep_rad: sweep,
                                    }
                                }
                            };
                            let source = make(0., sign * w);
                            let posted = make(0.02, sign * (w + if w == TAU { 0. } else { 1e-6 }));
                            let bound = curve_difference(&source, &posted, 1e-5).unwrap();
                            if w == 0.001 {
                                assert!(bound < 0.001);
                            }
                            // Independent analytic coordinates sampled densely are a
                            // regression oracle, not the continuous certificate.
                            let point = |shift: f64, sweep: f64, t: f64| {
                                [
                                    origin + shift + (123.45 - shift) * (sweep * t).cos(),
                                    -origin + (123.45 - shift) * (sweep * t).sin(),
                                    3. + if helix { (0.8 + shift * 0.01) * t } else { 0. },
                                ]
                            };
                            for i in 0..=2000 {
                                let t = i as f64 / 2000.;
                                let x = point(0., sign * w, t);
                                let y =
                                    point(0.02, sign * (w + if w == TAU { 0. } else { 1e-6 }), t);
                                let distance = (x[0] - y[0]).hypot(x[1] - y[1]).hypot(x[2] - y[2]);
                                assert!(distance <= bound, "distance {distance} > bound {bound}");
                            }
                        }
                    }
                }
            }
        }
    }

    const EXACT: RadiusTolerance = RadiusTolerance {
        absolute_mm: 0.,
        relative: 0.,
        written_mm: 0.,
    };

    /// Issue #169: X29.999 Y20 I10.002 J0.006 from (9.995, 20) has exactly
    /// equal radii on the word grid. Rebuilt in binary64, the radius vectors
    /// differ in the last bit and glibc's hypot calls them unequal (macOS's
    /// equal); decided on the words, the error is exactly 0 everywhere.
    #[test]
    fn equal_radius_words_are_decided_exactly_on_the_word_grid() {
        let radii = arc_radii([9.995, 20.], [29.999, 20.], [10.002, 0.006], 1.);
        assert_eq!(radii.error, 0.);
        assert_eq!(radii.start, radii.end);
        assert!(EXACT.accepts_arc(&radii));
        // Inch words: positions are word x 25.4 in mm, as the decoders hold them.
        let inch = |w: f64| w * 25.4;
        let radii = arc_radii(
            [inch(9.995), inch(20.)],
            [inch(29.999), inch(20.)],
            [inch(10.002), inch(0.006)],
            25.4,
        );
        assert_eq!(radii.error, 0.);
        // A lathe X word written as a diameter decodes to half of it.
        let radii = arc_radii([10.001 * 0.5, 0.], [30.001 * 0.5, 0.], [5., 0.], 1.);
        assert_eq!(radii.error, 0.);
        // One grid unit off is a real mismatch: a zero tolerance refuses it.
        let radii = arc_radii([9.995, 20.], [29.999, 20.001], [10.002, 0.006], 1.);
        assert!(radii.error > 0. && !EXACT.accepts_arc(&radii));
        assert!(ABS_0_005.accepts_arc(&radii));
    }

    /// A start no word wrote is a binary64 value: the radii come from it with
    /// correctly rounded operations only (no libm), as a controller computes
    /// them (centre = start + offset).
    #[test]
    fn a_start_off_the_word_grid_is_decided_in_binary64() {
        let start = [0.1 + 0.2, 20.];
        assert!(on_word_grid(start[0], 1.).is_none());
        let radii = arc_radii(start, [10.3, 20.], [5., 0.], 1.);
        let c = [start[0] + 5., start[1]];
        let (x, ex) = (start[0] - c[0], 10.3 - c[0]);
        assert_eq!(radii.start, (x * x).sqrt());
        assert_eq!(radii.end, (ex * ex).sqrt());
        assert_eq!(radii.error, (radii.start - radii.end).abs());
    }

    /// Shallow arcs of a large radius at four decimals of an inch: few have
    /// words whose radii are equal on the word grid, so a controller with no
    /// documented radius tolerance gets most of them as checked lines.
    /// Where the dialect declares the mismatch it may write, every one has
    /// words whose mismatch the controller accepts, and both circles the words describe (through the
    /// start and through the end) stay within the output tolerance of the
    /// planned arc.
    #[test]
    fn a_declared_radius_tolerance_keeps_shallow_inch_arcs_as_arcs() {
        let (cx, cy, r, sweep) = (33.337, 47.219, 60.3, 0.3);
        let mut kept = [0, 0];
        let mut widest = 0f64;
        for k in 0..64 {
            let a0 = 0.1 + k as f64 * 0.37;
            let a1 = a0 + sweep;
            let quantize = |v: f64| (v / 25.4 * 1e4).round() / 1e4 * 25.4;
            // The controller stands where the last block ended: the planned
            // start, rounded to a word.
            let planned = [cx + r * a0.cos(), cy + r * a0.sin(), 0.];
            let start = [quantize(planned[0]), quantize(planned[1]), 0.];
            let source = Curve::Arc {
                start: planned,
                end: [cx + r * a1.cos(), cy + r * a1.sin(), 0.],
                center: [cx, cy, 0.],
                plane: Plane::Xy,
                sweep_rad: sweep,
            };
            for (i, tolerance) in [EXACT, WRITES_0_005].into_iter().enumerate() {
                let Ok((end, offsets)) =
                    circular_words(&source, start, 25.4, 4, 1e-5, 0.01, tolerance, PI)
                else {
                    continue;
                };
                kept[i] += 1;
                let radii = arc_radii(
                    [start[0], start[1]],
                    [end[0], end[1]],
                    [offsets[0], offsets[1]],
                    25.4,
                );
                assert!(tolerance.accepts_arc(&radii), "{radii:?}");
                widest = widest.max(radii.error);
                let c = [start[0] + offsets[0], start[1] + offsets[1]];
                let from = (start[1] - c[1]).atan2(start[0] - c[0]);
                let to = (end[1] - c[1]).atan2(end[0] - c[0]);
                let turned = (to - from).rem_euclid(TAU);
                for j in 0..=64 {
                    let angle = from + turned * j as f64 / 64.;
                    for radius in [radii.start, radii.end] {
                        let p = [c[0] + radius * angle.cos(), c[1] + radius * angle.sin()];
                        // Off the planned arc: off its circle, or past its ends.
                        let at = (p[1] - cy).atan2(p[0] - cx);
                        let along = (at - a0).rem_euclid(TAU);
                        let off = if along <= sweep {
                            ((p[0] - cx).hypot(p[1] - cy) - r).abs()
                        } else {
                            let s = source.start();
                            let e = source.end();
                            (p[0] - s[0])
                                .hypot(p[1] - s[1])
                                .min((p[0] - e[0]).hypot(p[1] - e[1]))
                        };
                        assert!(off <= 0.01, "{off} at {angle}");
                    }
                }
            }
        }
        assert!(kept[1] == 64 && kept[0] < 32, "{kept:?}");
        // The tolerance was needed: some words differ in radius.
        assert!(widest > 1e-4 && widest <= 0.005, "{widest}");
    }

    /// The word chooser keeps exactly consistent authored words at zero
    /// radius tolerance (before #169 was fixed, glibc rejected these).
    #[test]
    fn zero_radius_tolerance_keeps_exactly_consistent_words() {
        let source = Curve::Arc {
            start: [9.995, 20., 0.],
            end: [29.999, 20., 0.],
            center: [19.997, 20.006, 0.],
            plane: Plane::Xy,
            sweep_rad: 3.1403928936857164,
        };
        let (end, offsets) = circular_words(
            &source,
            [9.995, 20., 0.],
            1.,
            3,
            1e-5,
            0.01,
            EXACT,
            f64::INFINITY,
        )
        .unwrap();
        assert_eq!((end[0], end[1]), (29.999, 20.));
        assert_eq!((offsets[0], offsets[1]), (10.002, 0.006));
    }

    /// The decoders decide radii with their own code (`post_decode::arc_radii`),
    /// so a mistake in the chooser's is not repeated there. The two must still
    /// give the same bits, or a program the chooser writes could be refused
    /// when it is decoded again. Words are parsed from text as a decoder does:
    /// mm and inch, lathe diameters, exactly equal radii nudged by -1, 0 or +1
    /// in the last decimal, unrelated ends, and starts no word wrote.
    #[test]
    fn decoder_and_chooser_agree_on_arc_radii() {
        let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
        let mut next = |n: i64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % (2 * n as u64 + 1)) as i64 - n
        };
        let (mut exact_equal, mut exact_unequal, mut binary64) = (0, 0, 0);
        for case in 0..20_000 {
            let unit = [1., 25.4][case % 2];
            let decimals = (case / 2) % 5;
            let scale = 10_i64.pow(decimals as u32);
            // The value a decoder holds for the word n / 10^decimals.
            let half = if case % 7 == 0 { 0.5 } else { 1. };
            let mm = |n: i64| {
                let text = format!("{}{}", if n < 0 { "-" } else { "" }, n.unsigned_abs());
                let text = if decimals == 0 {
                    text
                } else {
                    let digits = format!("{:0>w$}", n.unsigned_abs(), w = decimals + 1);
                    let (int, frac) = digits.split_at(digits.len() - decimals);
                    format!("{}{int}.{frac}", if n < 0 { "-" } else { "" })
                };
                text.parse::<f64>().unwrap() * unit * half
            };
            let range = 500 * scale;
            let (s, i) = ([next(range), next(range)], [next(range), next(range)]);
            let c = [s[0] + i[0], s[1] + i[1]];
            let e = match case % 4 {
                // Start rotated by 90, 180 or 270 degrees about the centre.
                0..=2 => {
                    let (x, y) = (s[0] - c[0], s[1] - c[1]);
                    let (x, y) = [(-y, x), (-x, -y), (y, -x)][case % 4];
                    [c[0] + x + next(1), c[1] + y + next(1)]
                }
                _ => [next(range), next(range)],
            };
            let mut start = [mm(s[0]), mm(s[1])];
            if case % 11 == 0 {
                start[0] = f64::from_bits(start[0].to_bits() + 1);
            }
            let end = [mm(e[0]), mm(e[1])];
            let offset = [mm(i[0]), mm(i[1])];
            let chooser = arc_radii(start, end, offset, unit);
            let (r1, r2, error) = crate::post_decode::arc_radii(start, end, offset, unit);
            let bits = |r: [f64; 3]| r.map(f64::to_bits);
            assert_eq!(
                bits([chooser.start, chooser.end, chooser.error]),
                bits([r1, r2, error]),
                "{start:?} {end:?} {offset:?} unit {unit}"
            );
            match on_word_grid(start[0], unit) {
                None => binary64 += 1,
                Some(_) if error == 0. => exact_equal += 1,
                Some(_) => exact_unequal += 1,
            }
        }
        // Every branch of the rule was exercised.
        assert!(exact_equal > 1000 && exact_unequal > 1000 && binary64 > 1000);
    }

    #[test]
    fn quantize_with_grid_matches_word_value_and_on_word_grid() {
        let mut seed = 0x7a34_6018_229d_4332_u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        for case in 0..200_000 {
            let unit = [1., 25.4][case % 2];
            let decimals = 2 + (case / 2) % 8;
            let power = 10f64.powi(decimals as i32);
            let mult = 2_000_000_000_i128 / 10_i128.pow(decimals as u32);
            let step = unit / power;
            let size = [1e-4, 1., 50., 1e4, 2.5e5, 9.99999e5][case % 6];
            let base = ((next() % 2_000_001) as f64 / 1e6 - 1.) * size * unit;
            let value_mm = match case % 5 {
                0 => {
                    let tie = ((base / step).floor() + 0.5) * step;
                    f64::from_bits(tie.to_bits().wrapping_add(next() % 9).wrapping_sub(4))
                }
                1 => {
                    let word = (base / step).round() * step;
                    f64::from_bits(word.to_bits().wrapping_add(next() % 9).wrapping_sub(4))
                }
                2 => [0., -0., step * 0.5, -step * 0.5, 1e6 * unit, -1e6 * unit][case / 5 % 6],
                _ => base,
            };
            let got = quantize_with_grid(value_mm, unit, decimals, power, mult);
            let expected = word_value(value_mm / unit, decimals).map(|w| {
                let mm = w * unit;
                (mm, on_word_grid(mm, unit))
            });
            match (got, expected) {
                (Ok((gm, gg)), Ok((em, eg))) => {
                    assert_eq!(
                        gm.to_bits(),
                        em.to_bits(),
                        "mm mismatch for {value_mm} u={unit} d={decimals}"
                    );
                    assert_eq!(gg, eg, "grid mismatch for {value_mm} u={unit} d={decimals}");
                }
                (Err(_), Err(_)) => {}
                (g, e) => panic!("mismatch {g:?} vs {e:?} for {value_mm} u={unit} d={decimals}"),
            }
        }
    }

    #[test]
    fn cache_key_distinguishes_signed_zero_and_all_fields() {
        let base = Curve::Arc {
            start: [1., 0., 0.],
            end: [0., 1., 0.],
            center: [0., 0., 0.],
            plane: Plane::Xy,
            sweep_rad: PI / 2.,
        };
        let q0 = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            None,
            0.,
        );
        let q_neg0 = Question::new(
            &base,
            [1., -0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            None,
            0.,
        );
        assert_ne!(q0, q_neg0);
        let q_dec = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            4,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            None,
            0.,
        );
        assert_ne!(q0, q_dec);
        let q_tol = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            WRITES_0_005,
            PI,
            None,
            0.,
        );
        assert_ne!(q0, q_tol);
        let q_close = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            Some([1., 0., 0.]),
            0.,
        );
        assert_ne!(q0, q_close);
        let q_reserve = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            None,
            1e-6,
        );
        assert_ne!(q0, q_reserve);
        let q_same = Question::new(
            &base,
            [1., 0., 0.],
            1.,
            3,
            1e-5,
            0.01,
            ABS_0_005,
            PI,
            None,
            0.,
        );
        assert_eq!(q0, q_same);
    }

    /// Direct brute-force reference implementation of `choose_circular_words`
    /// without integer-grid screening or endpoint distance pruning.
    #[allow(clippy::too_many_arguments)]
    fn reference_choose_circular_words(
        source: &Curve,
        start: Vec3,
        unit: f64,
        decimals: usize,
        geometry_tolerance: f64,
        output_tolerance: f64,
        radius_tolerance: RadiusTolerance,
        max_sweep_rad: f64,
    ) -> Result<(Vec3, Vec3), String> {
        if ![1., 25.4].contains(&unit)
            || !(2..=9).contains(&decimals)
            || !output_tolerance.is_finite()
            || !(1e-9..=0.1).contains(&output_tolerance)
            || !radius_tolerance.valid()
            || start.iter().any(|v| !v.is_finite() || v.abs() > 1e6)
        {
            return Err("invalid circular word rounding parameters".into());
        }
        source.prepare(geometry_tolerance)?;
        let (center, plane, sweep, helix) = match source {
            Curve::Arc {
                center,
                plane,
                sweep_rad,
                ..
            } => (*center, *plane, *sweep_rad, false),
            Curve::Helix {
                center,
                plane,
                sweep_rad,
                ..
            } => (*center, *plane, *sweep_rad, true),
            _ => return Err("circular words require an arc or helix".into()),
        };
        if sweep.abs() > TAU {
            return Err("split multi-turn circular output before formatting".into());
        }
        let [u, v, a] = plane.axes();
        let quantize = |value: f64| word_value(value / unit, decimals).map(|word| word * unit);
        let mut end = source.end();
        for value in &mut end {
            *value = quantize(*value)?;
        }
        let closed = {
            let (a0, a1) = (source.start(), source.end());
            a0[u] == a1[u] && a0[v] == a1[v]
        };
        if closed {
            end[u] = start[u];
            end[v] = start[v];
        }
        if !helix {
            end[a] = start[a];
        }
        if helix && end[a] == start[a] {
            return Err("helix pitch collapses".into());
        }
        let mut offsets = [0.; 3];
        for k in [u, v] {
            offsets[k] = quantize(center[k] - start[k])?;
        }
        let closes_most = radius_tolerance
            .written_mm
            .max((geometry_tolerance * 0.5).max(1e-9));
        let assess = |end: Vec3, offsets: Vec3| -> Option<f64> {
            let mut c = start;
            for k in [u, v] {
                c[k] += offsets[k];
            }
            let x = start[u] - c[u];
            let y = start[v] - c[v];
            let ex = end[u] - c[u];
            let ey = end[v] - c[v];
            let radii = arc_radii(
                [start[u], start[v]],
                [end[u], end[v]],
                [offsets[u], offsets[v]],
                unit,
            );
            if radii.start < 1e-6 || !radius_tolerance.accepts_arc(&radii) {
                return None;
            }
            if radii.error > closes_most + 1e-9 {
                return None;
            }
            let angle = (x * ey - y * ex).atan2(x * ex + y * ey);
            let mut w = if sweep > 0. {
                angle.rem_euclid(TAU)
            } else {
                -(-angle).rem_euclid(TAU)
            };
            if w == 0. {
                w = sweep.signum() * TAU;
            }
            if w.abs() > max_sweep_rad {
                return None;
            }
            let curve = if helix {
                Curve::Helix {
                    start,
                    end,
                    center: c,
                    plane,
                    sweep_rad: w,
                }
            } else {
                Curve::Arc {
                    start,
                    end,
                    center: c,
                    plane,
                    sweep_rad: w,
                }
            };
            let exact = (geometry_tolerance * 0.5).max(1e-9);
            let closes_within = if w.abs() <= PI {
                radius_tolerance.written_mm.max(exact)
            } else {
                exact
            };
            curve.prepare(closes_within).ok()?;
            let error = curve_difference(source, &curve, geometry_tolerance).ok()?;
            (error <= output_tolerance).then_some(error)
        };
        if assess(end, offsets).is_some() {
            return Ok((end, offsets));
        }
        let step = unit * 10f64.powi(-(decimals as i32));
        if closed {
            let mut best: Option<(f64, Vec3)> = None;
            for iu in -2..=2 {
                for iv in -2..=2 {
                    let mut o = [0.; 3];
                    o[u] = quantize(center[u] - start[u] + iu as f64 * step)?;
                    o[v] = quantize(center[v] - start[v] + iv as f64 * step)?;
                    if let Some(error) = assess(end, o)
                        && best.as_ref().is_none_or(|b| error < b.0)
                    {
                        best = Some((error, o));
                    }
                }
            }
            return best.map(|(_, o)| (end, o)).ok_or_else(|| "none".into());
        }
        let mut best: Option<(f64, Vec3, Vec3)> = None;
        for du in -2..=2 {
            for dv in -2..=2 {
                let mut e = end;
                e[u] = quantize(end[u] + du as f64 * step)?;
                e[v] = quantize(end[v] + dv as f64 * step)?;
                let dx = e[u] - start[u];
                let dy = e[v] - start[v];
                let length2 = dx * dx + dy * dy;
                if length2 == 0. {
                    continue;
                }
                let shift = ((center[u] - (start[u] + e[u]) * 0.5) * dx
                    + (center[v] - (start[v] + e[v]) * 0.5) * dy)
                    / length2;
                let projected = [
                    center[u] - shift * dx - start[u],
                    center[v] - shift * dy - start[v],
                ];
                for iu in -2..=2 {
                    for iv in -2..=2 {
                        let mut o = [0.; 3];
                        o[u] = quantize(projected[0] + iu as f64 * step)?;
                        o[v] = quantize(projected[1] + iv as f64 * step)?;
                        if let Some(error) = assess(e, o)
                            && best.as_ref().is_none_or(|b| error < b.0)
                        {
                            best = Some((error, e, o));
                        }
                    }
                }
            }
        }
        if best.is_none() {
            let steps = (4. * output_tolerance / step).ceil().clamp(2., 64.) as i32;
            let reach = (output_tolerance / step).ceil().clamp(2., 6.) as i32;
            for du in -reach..=reach {
                for dv in -reach..=reach {
                    let mut e = end;
                    e[u] = quantize(end[u] + du as f64 * step)?;
                    e[v] = quantize(end[v] + dv as f64 * step)?;
                    let d = [e[u] - start[u], e[v] - start[v]];
                    let length2 = d[0] * d[0] + d[1] * d[1];
                    if length2 == 0. {
                        continue;
                    }
                    let original = [center[u] - start[u], center[v] - start[v]];
                    let shift = (original[0] * d[0] + original[1] * d[1] - length2 / 2.) / length2;
                    let projected = [original[0] - shift * d[0], original[1] - shift * d[1]];
                    let solved = usize::from(d[1].abs() > d[0].abs());
                    let free = 1 - solved;
                    for n in -steps..=steps {
                        let mut pair = [0.; 2];
                        pair[free] = quantize(projected[free] + n as f64 * step)?;
                        pair[solved] = quantize((length2 / 2. - d[free] * pair[free]) / d[solved])?;
                        let mut o = [0.; 3];
                        o[u] = pair[0];
                        o[v] = pair[1];
                        if let Some(error) = assess(e, o)
                            && best.as_ref().is_none_or(|b| error < b.0)
                        {
                            best = Some((error, e, o));
                        }
                    }
                }
            }
        }
        best.map(|(_, e, o)| (e, o)).ok_or_else(|| "none".into())
    }

    #[test]
    fn fast_choose_circular_words_matches_brute_force_bit_for_bit() {
        let mut seed = 0x15c9_67db_96c4_4245_u64;
        let mut next_u64 = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let mut next_f64 = || (next_u64() as f64) / (u64::MAX as f64);
        let linuxcnc = RadiusTolerance {
            absolute_mm: 0.00127,
            relative: 0.001,
            written_mm: 0.,
        };
        let tols = [EXACT, linuxcnc, ABS_0_005, WRITES_0_005];
        let planes = [Plane::Xy, Plane::Xz, Plane::Yz];
        let (mut ok_count, mut err_count) = (0usize, 0usize);
        for case in 0..1200 {
            let unit = [1., 25.4][case % 2];
            let decimals = [2, 3, 4, 5][case / 2 % 4];
            let tol = tols[case / 8 % tols.len()];
            let plane = planes[case / 32 % 3];
            let [u, v, a] = plane.axes();
            let helix = case % 7 == 0;
            let scale = [1., 15., 120., 5000., 90_000.][case % 5];
            let cx = (next_f64() * 2. - 1.) * scale;
            let cy = (next_f64() * 2. - 1.) * scale;
            let radius = [0.05, 0.25, 1.37, 4.82, 19.3, 85.7][case % 6] * (0.8 + 0.4 * next_f64());
            let a0 = if case % 11 == 0 {
                // Axis-aligned / 45-degree starts to exercise high-gcd chords & half-step ties.
                (case % 8) as f64 * (PI / 4.)
            } else {
                next_f64() * TAU
            };
            let raw_sweep = [0.01, 0.05, 0.35, 1.2, PI * 0.99, 4.7, TAU - 0.05][case / 3 % 7];
            let sweep = if case % 2 == 0 { raw_sweep } else { -raw_sweep };
            let mut center = [0.; 3];
            center[u] = cx;
            center[v] = cy;
            center[a] = 3.25;
            let mut s = center;
            s[u] += radius * a0.cos();
            s[v] += radius * a0.sin();
            let mut e = center;
            e[u] += radius * (a0 + sweep).cos();
            e[v] += radius * (a0 + sweep).sin();
            if helix {
                e[a] += 0.5;
            }
            let source = if helix {
                Curve::Helix {
                    start: s,
                    end: e,
                    center,
                    plane,
                    sweep_rad: sweep,
                }
            } else {
                Curve::Arc {
                    start: s,
                    end: e,
                    center,
                    plane,
                    sweep_rad: sweep,
                }
            };
            let step = unit * 10f64.powi(-(decimals as i32));
            let mut actual = s;
            if case % 13 == 0 {
                // Deliberately off the word grid.
                actual[u] += 0.1 + 0.2;
            } else {
                actual[u] = (s[u] / step).round() * step;
                actual[v] = (s[v] / step).round() * step;
                actual[a] = (s[a] / step).round() * step;
            }
            let out_tol = [0.005, 0.01, 0.02][case % 3];
            let max_sweep = [PI, TAU][case % 2];
            let fast = choose_circular_words(
                &source, actual, unit, decimals, 1e-5, out_tol, tol, max_sweep, None, 0.,
            );
            let brute = reference_choose_circular_words(
                &source, actual, unit, decimals, 1e-5, out_tol, tol, max_sweep,
            );
            match (fast, brute) {
                (Ok((fe, fo)), Ok((be, bo))) => {
                    assert_eq!(
                        (fe.map(f64::to_bits), fo.map(f64::to_bits)),
                        (be.map(f64::to_bits), bo.map(f64::to_bits)),
                        "case {case}: unit={unit} dec={decimals} tol={tol:?} source={source:?} actual={actual:?}"
                    );
                    ok_count += 1;
                }
                (Err(_), Err(_)) => err_count += 1,
                (f, b) => panic!(
                    "case {case} decision mismatch: fast={f:?} vs brute={b:?} unit={unit} dec={decimals} tol={tol:?}"
                ),
            }
        }
        assert!(
            ok_count > 300 && err_count > 50,
            "ok={ok_count} err={err_count}"
        );
    }

    #[test]
    fn shallow_large_radius_arcs_near_grid_cap_match_brute_force() {
        let tols = [EXACT, ABS_0_005, WRITES_0_005];
        // Exercise shallow large-radius arcs whose `projected[solved]` sits near
        // or crosses `grid_cap` / `1e6 * unit` (both mm and inch output).
        let cases: &[(f64, usize, f64, f64, f64)] = &[
            (1., 3, 9.85e5, 2.0e-5, 0.),
            (1., 3, 9.99e5, 2.0e-5, 1000.),
            (1., 4, 9.9999e5, 1.0e-5, 2000.),
            (25.4, 4, 9.5e5, 2.0e-5, 0.),
            (25.4, 4, 9.99e5, 1.0e-5, 1000.),
            (25.4, 3, 9.9e5, 5.0e-5, 5000.),
        ];
        for &(unit, decimals, radius, sweep, y_shift) in cases {
            let step = unit * 10f64.powi(-(decimals as i32));
            let center = [0., -radius + y_shift, 0.];
            let a0 = PI / 2. - sweep * 0.5;
            let a1 = PI / 2. + sweep * 0.5;
            let s = [
                center[0] + radius * a0.cos(),
                center[1] + radius * a0.sin(),
                0.,
            ];
            let e = [
                center[0] + radius * a1.cos(),
                center[1] + radius * a1.sin(),
                0.,
            ];
            let source = Curve::Arc {
                start: s,
                end: e,
                center,
                plane: Plane::Xy,
                sweep_rad: -sweep,
            };
            let actual = [
                (s[0] / step).round() * step,
                (s[1] / step).round() * step,
                0.,
            ];
            for tol in tols {
                let fast = choose_circular_words(
                    &source, actual, unit, decimals, 1e-5, 0.01, tol, PI, None, 0.,
                );
                let brute = reference_choose_circular_words(
                    &source, actual, unit, decimals, 1e-5, 0.01, tol, PI,
                );
                match (fast, brute) {
                    (Ok((fe, fo)), Ok((be, bo))) => assert_eq!(
                        (fe.map(f64::to_bits), fo.map(f64::to_bits)),
                        (be.map(f64::to_bits), bo.map(f64::to_bits)),
                        "unit={unit} dec={decimals} r={radius} tol={tol:?}"
                    ),
                    (Err(fe), Err(_)) => {
                        // Both failed (either no candidate or `invalid post number`).
                        assert!(!fe.is_empty());
                    }
                    (f, b) => panic!(
                        "shallow-arc mismatch unit={unit} dec={decimals} r={radius} tol={tol:?}: fast={f:?} vs brute={b:?}"
                    ),
                }
            }
        }
    }

    #[test]
    fn closing_piece_holds_in_plane_endpoint_at_actual_start() {
        // Second half of a split closed orbit whose actual start moved 0.001 mm
        // off the source start: `close_to` locks the written in-plane endpoint
        // to `actual_start` while selecting exact equal-radius center offsets.
        let center = [7.5, 0.0, 3.0];
        let orbit_start = [7.146189078076751, -1.728965827171787, 3.0];
        let actual_start = [7.147, -1.729, 3.0];
        let source = Curve::Arc {
            start: orbit_start,
            end: orbit_start,
            center,
            plane: Plane::Xy,
            sweep_rad: TAU,
        };
        let pieces = [[0., 0.5], [0.5, 1.]]
            .map(|range| crate::post_lowering::native_piece(&source, range, 1e-6).unwrap());
        let (mid, _o1) =
            circular_words_closing(&pieces[0], actual_start, 1., 3, 1e-6, 0.01, EXACT, PI, None)
                .unwrap();
        let (end, o2) = circular_words_closing(
            &pieces[1],
            mid,
            1.,
            3,
            1e-6,
            0.01,
            EXACT,
            PI,
            Some(actual_start),
        )
        .unwrap();
        assert_eq!(end[0], actual_start[0]);
        assert_eq!(end[1], actual_start[1]);
        assert_eq!(
            arc_radii([mid[0], mid[1]], [end[0], end[1]], [o2[0], o2[1]], 1.).error,
            0.0
        );
    }
}
