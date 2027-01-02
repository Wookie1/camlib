//! Named controller contract for the LNC M5800 shop layout (SYIL X7),
//! matching `examples/lnc_x7_post.py` built on `examples/lnc_mill_post.py`
//! (A-LNC Milling Machine Series Programming Manual V01.02.000, 4408230009;
//! see `docs/lnc-x7-post.md`).
use super::machine::{Machine, ToolSetting};
use crate::motion::{Curve, Event, MoveKind, Plane, Program, SpindleDirection, Vec3};
use crate::post_lowering::{self, Options as LoweringOptions};
use crate::tool::{CutterShape, ToolAssembly};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

pub const SPINDLE_WAIT_MS: u64 = 3000;
pub const MAX_BLOCK_CHARS: usize = 1024;

const OEM_KEYS: [&str; 6] = [
    "coolant_off",
    "flood",
    "spindle_ccw",
    "spindle_cw",
    "spindle_off",
    "tool_change",
];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LncX7 {
    pub startup_standard_modes: bool,
    pub g92_shift_mm: [f64; 3],
    pub oem_m_codes: Vec<[String; 2]>,
    pub arc_radius_tolerance_mm: f64,
    pub optional_stop_enabled: bool,
    #[serde(deserialize_with = "required_option")]
    pub peck_return_mm: Option<f64>,
    #[serde(deserialize_with = "required_option")]
    pub chip_break_return_mm: Option<f64>,
    #[serde(deserialize_with = "required_option")]
    pub fine_bore_edge_deg: Option<f64>,
    pub rigid_tapping_m29: bool,
    pub linear_xy_rapids: bool,
    pub program_number: u32,
    pub reference: String,
}

fn required_option<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Option<f64>, D::Error> {
    Option::deserialize(d)
}

fn valid_oem_m_code(code: &str, rigid_tapping_m29: bool, fine_bore_edge_deg: Option<f64>) -> bool {
    let Some(digits) = code.strip_prefix('M') else {
        return false;
    };
    if digits.is_empty()
        || digits.len() > 3
        || digits.starts_with('0')
        || !digits.bytes().all(|b| b.is_ascii_digit())
    {
        return false;
    }
    let Ok(n) = digits.parse::<u32>() else {
        return false;
    };
    if matches!(n, 0 | 1 | 2 | 30 | 98 | 99) {
        return false;
    }
    if rigid_tapping_m29 && matches!(n, 28 | 29) {
        return false;
    }
    if fine_bore_edge_deg.is_some() && n == 19 {
        return false;
    }
    true
}

fn opt_eq(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => x == y,
        _ => false,
    }
}

impl LncX7 {
    pub fn validate(&self, m: &Machine) -> Result<(), String> {
        let d = &m.dialect;
        let require = |ok: bool, message: &str| if ok { Ok(()) } else { Err(message.to_string()) };

        require(
            m.output_units == "mm" && m.decimals <= 3,
            "the LNC manual documents metric input at 0.001 mm (G21, p.18): mm, at most 3 decimals",
        )?;
        require(
            self.startup_standard_modes && self.g92_shift_mm == [0.; 3],
            "declare standard startup (G49, G40, G15, G50, G50.1, G69, G67, G64) and a zero G92 shift",
        )?;
        require(
            self.optional_stop_enabled,
            "this post writes M01 between tools: declare optional_stop_enabled=True",
        )?;
        require(
            self.linear_xy_rapids,
            "declare linear_xy_rapids=True only for a control whose G00 moves X and Y together in a straight line (observed on the machine); otherwise use lnc_mill_post.py, which writes traverses as G01",
        )?;
        require(
            (1..=9999).contains(&self.program_number),
            "program_number must be an integer in 1..9999",
        )?;
        require(
            m.traverse_feed_mm_min.is_none(),
            "this post writes rapids as G0 (no traverse feed)",
        )?;
        require(
            !m.helices || m.arcs,
            "LNC X7 native helices require arcs=True",
        )?;
        require(
            !(m.arcs || m.helices) || m.max_sweep_rad <= std::f64::consts::PI,
            "LNC native arcs and helices are limited to 180 degrees per block (max_sweep_rad <= pi)",
        )?;
        require(
            m.tool_change_position_mode == "table",
            "declare physical post-M6 tip poses in the tool table",
        )?;
        require(
            m.max_length_register <= 400,
            "H registers are 1..400 (p.38)",
        )?;
        require(
            m.work_to_machine.x == [1., 0., 0.]
                && m.work_to_machine.y == [0., 1., 0.]
                && m.work_to_machine.z == [0., 0., 1.],
            "stored work offset requires Cartesian translation",
        )?;

        let mut oem: BTreeMap<&str, &str> = BTreeMap::new();
        let mut oem_values: BTreeSet<&str> = BTreeSet::new();
        for [k, v] in &self.oem_m_codes {
            oem.insert(k.as_str(), v.as_str());
            oem_values.insert(v.as_str());
        }
        require(
            self.oem_m_codes.len() == OEM_KEYS.len()
                && oem.len() == OEM_KEYS.len()
                && OEM_KEYS.iter().all(|k| oem.contains_key(k))
                && oem_values.len() == OEM_KEYS.len(),
            "bind distinct builder M functions for tool change, spindle CW/CCW/off, flood and coolant off",
        )?;
        require(
            oem.values()
                .all(|c| valid_oem_m_code(c, self.rigid_tapping_m29, self.fine_bore_edge_deg)),
            "builder functions need M codes 1..999 other than M0/M1/M2/M30/M98/M99 (and M28/M29 with rigid tapping, M19 with fine boring)",
        )?;
        require(
            self.arc_radius_tolerance_mm.is_finite()
                && (0.0..=0.1).contains(&self.arc_radius_tolerance_mm),
            "declare parameter 50048 (G02/G03 end-point radius error) in mm, 0..0.1",
        )?;

        let mut expected: Vec<(&str, &str)> = vec![
            ("rapid", "G0"),
            ("linear", "G1"),
            ("arc_cw", "G2"),
            ("arc_ccw", "G3"),
            ("units_mm", "G21"),
            ("absolute", "G90"),
            ("plane_xy", "G17"),
            ("plane_xz", "G18"),
            ("plane_yz", "G19"),
            ("feed_per_minute", "G94"),
            ("radius_off", "G40"),
            ("radius_left", "G41"),
            ("radius_right", "G42"),
            ("length_off", "G49"),
            ("cycles_off", "G80"),
            ("frame_reset", "G52"),
            ("exact_stop", "G61"),
            ("length_on", "G43"),
            ("spindle_cw", oem["spindle_cw"]),
            ("spindle_ccw", oem["spindle_ccw"]),
            ("spindle_off", oem["spindle_off"]),
            ("tool_change", oem["tool_change"]),
            ("flood", oem["flood"]),
            ("coolant_off", oem["coolant_off"]),
            ("stop", "M0"),
            ("optional_stop", "M1"),
            ("end", "M30"),
            ("drill_cycle", "G81"),
            ("drill_dwell_cycle", "G82"),
            ("cycle_return_initial", "G98"),
            ("bore_cycle", "G85"),
            ("bore_dwell_cycle", "G89"),
            ("bore_stop_cycle", "G86"),
        ];
        if self.peck_return_mm.is_some() {
            expected.push(("peck_cycle", "G83"));
        }
        if self.chip_break_return_mm.is_some() {
            expected.push(("chip_break_cycle", "G73"));
        }
        if self.fine_bore_edge_deg.is_some() {
            expected.push(("fine_bore_cycle", "G76"));
        }
        if self.rigid_tapping_m29 {
            expected.extend([("tap_cycle", "G84"), ("tap_cycle_left", "G74")]);
        }

        let dialect_ok = !m.mist
            && d.commands.len() == expected.len()
            && expected
                .iter()
                .all(|(e, c)| d.code(e).is_ok_and(|v| v == *c))
            && d.work_offsets == ["G54", "G55", "G56", "G57", "G58", "G59"]
            && d.axes == ["X", "Y", "Z"]
            && d.centers == ["I", "J", "K"]
            && d.tool_word == "T"
            && d.length_word == "H"
            && d.feed_word == "F"
            && d.speed_word == "S"
            && d.parentheses_comments
            && d.tool_change == "m6"
            && d.length_activation == "explicit"
            && d.radius_tolerance_mm == self.arc_radius_tolerance_mm
            && d.radius_relative_tolerance == 0.
            && d.arc_word_mismatch_mm == 0.
            && d.fixed_modes == ["center_incremental", "rpm_mode", "frame_reset"]
            && d.tap_pitch_word.is_none()
            && d.compensation_word == "D"
            && d.compensation_with_move
            && d.compensated_axial_blocks == Some(8)
            && d.compensation_register
            && d.compensation_amount_word.is_none()
            && d.dwell_word == "P"
            && d.dwell_resolution_s == 0.001
            && d.cycle_dwell_unit == "ms"
            && opt_eq(d.peck_reentry_mm, self.peck_return_mm)
            && opt_eq(d.chip_break_lift_mm, self.chip_break_return_mm)
            && opt_eq(d.oriented_edge_deg, self.fine_bore_edge_deg)
            && d.beam_s_max.is_none()
            && d.beam_effect == "spindle_cw"
            && d.beam_mark.is_none()
            && d.beam_power_moving.is_none()
            && d.beam_power_output.is_none()
            && d.beam_power_output_max.is_none()
            && d.beam_power_delay_s.is_none()
            && d.thread_taper_lead.is_none()
            && !d.x_diameter
            && d.thread_lead_word == "K"
            && d.height_control_word.is_none()
            && d.css_limit_word.is_none()
            && d.probing.is_none()
            && d.probe_fast_feed_mm_min.is_none()
            && !d.probe_switching
            && d.rotary_words.is_none();
        require(
            dialect_ok,
            "dialect differs from the LNC subset with G0 rapids (x7_dialect)",
        )?;

        let factor = 10_f64.powi(m.decimals as i32);
        for tool in &m.tools {
            let pose = tool
                .position_after_mm
                .ok_or("declare physical post-M6 tip poses in the tool table")?;
            for value in pose {
                let rounded = (value * factor).round() / factor;
                if (rounded - value).abs() > 1e-9 {
                    return Err("tool table poses must be representable at output precision".into());
                }
            }
        }
        Ok(())
    }
}

pub fn dotted(text: &str) -> String {
    if text.contains('.') {
        text.to_string()
    } else {
        format!("{text}.")
    }
}

/// Format display text for an LNC parenthesized comment (`examples/lnc_x7_post.py::_comment_text`).
pub fn comment_text(raw: &str, field: &str, max_len: usize) -> Result<String, String> {
    use super::lnc_x7_unicode::{
        Folded, fold_non_ascii, in_comment_repertoire, is_control_or_line_break, normalize_nfc,
    };

    for ch in raw.chars() {
        if is_control_or_line_break(ch) {
            return Err(format!(
                "{field} {raw:?} contains control or line-break character {ch:?} (U+{:04X}), which is not allowed in an LNC comment",
                ch as u32
            ));
        }
    }
    for ch in raw.chars() {
        if !in_comment_repertoire(ch) {
            return Err(format!(
                "{field} {raw:?} contains character {ch:?} (U+{:04X}) that cannot be represented in an ASCII LNC comment",
                ch as u32
            ));
        }
    }
    let mut out = String::with_capacity(raw.len());
    let mut prev_fraction = false;
    for ch in normalize_nfc(raw) {
        let mut byte_buf = [0u8; 1];
        let (piece, is_fraction): (&str, bool) = match ch {
            '(' => ("[", false),
            ')' => ("]", false),
            ' '..='~' => {
                byte_buf[0] = (ch as u8).to_ascii_uppercase();
                (std::str::from_utf8(&byte_buf).unwrap(), false)
            }
            _ => match fold_non_ascii(ch) {
                Some(Folded::Byte(b)) => {
                    byte_buf[0] = b;
                    (std::str::from_utf8(&byte_buf).unwrap(), false)
                }
                Some(Folded::Str(s, frac)) => (s, frac),
                None => {
                    return Err(format!(
                        "{field} {raw:?} contains character {ch:?} (U+{:04X}) that cannot be represented in an ASCII LNC comment",
                        ch as u32
                    ));
                }
            },
        };
        if piece.is_empty() || piece.bytes().any(|b| !(0x20..=0x7E).contains(&b)) {
            return Err(format!(
                "{field} {raw:?} contains character {ch:?} (U+{:04X}) that cannot be represented in an ASCII LNC comment",
                ch as u32
            ));
        }
        if (is_fraction && out.bytes().last().is_some_and(|b| b.is_ascii_digit()))
            || (prev_fraction && piece.bytes().next().is_some_and(|b| b.is_ascii_digit()))
        {
            out.push(' ');
        }
        out.push_str(piece);
        prev_fraction = is_fraction;
    }
    if out.contains('(') || out.contains(')') {
        return Err(format!(
            "{field} {raw:?} cannot be safely encoded in an LNC comment"
        ));
    }
    if out.len() > max_len {
        return Err(format!(
            "{field} exceeds the {MAX_BLOCK_CHARS}-character LNC physical block limit ({} > {max_len} comment characters)",
            out.len()
        ));
    }
    Ok(out)
}

fn format_number_plain(value: f64, decimals: u32) -> Result<String, String> {
    let text = crate::post::format_number(value, decimals as usize)?;
    let trimmed = text.trim_end_matches('0').trim_end_matches('.');
    Ok(if trimmed.is_empty() || trimmed == "-0" {
        "0".into()
    } else {
        trimmed.into()
    })
}

/// `(list text after D=, tool type, description)` matching `examples/lnc_x7_post.py::_describe`.
pub fn describe_tool(
    tool: &ToolAssembly,
    decimals: u32,
) -> Result<(String, String, String), String> {
    let c = &tool.cutter;
    let d = dotted(&format_number_plain(c.diameter_mm, decimals)?);
    let corner_radius = match c.shape {
        CutterShape::Bull { corner_radius_mm }
        | CutterShape::Barrel {
            corner_radius_mm, ..
        } => corner_radius_mm,
        _ => 0.0,
    };
    let cr = dotted(&format_number_plain(corner_radius, decimals)?);
    let mut extra = format!(" CR={cr}");
    if let CutterShape::Drill { point_angle_rad } = c.shape {
        let deg = point_angle_rad.to_degrees().round_ties_even() as i64;
        extra.push_str(&format!(" TAPER={deg}DEG"));
    }
    let kind_label = match c.shape {
        CutterShape::Flat => "FLAT END MILL",
        CutterShape::Ball => "BALL END MILL",
        CutterShape::Bull { .. } => "BULLNOSE END MILL",
        CutterShape::Drill { .. } => "DRILL",
        CutterShape::Chamfer { .. } => "CHAMFER",
        CutterShape::Beam { .. } => "BEAM",
        CutterShape::Probe => "PROBE",
        CutterShape::Lollipop => "LOLLIPOP",
        CutterShape::Dovetail { .. } => "DOVETAIL",
        CutterShape::Barrel { .. } => "BARREL",
        CutterShape::TaperedBall { .. } => "TAPERED_BALL",
        CutterShape::Indexable { .. } => "INDEXABLE",
    };
    let label = if c.name.to_ascii_lowercase().starts_with("tap") {
        "TAP"
    } else {
        kind_label
    };
    Ok((format!("{d}{extra}"), label.to_string(), c.name.clone()))
}

fn is_word_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// Pad single-digit G0..G9 / M0..M9 to G00..G09 / M00..M09 outside comments
/// (`_SHORT_CODE = re.compile(r'\b([GM])([0-9])\b(?!\.)')`).
pub fn format_short_codes(line: &str) -> String {
    let (code, comment) = match line.find('(') {
        Some(idx) => (&line[..idx], Some(&line[idx..])),
        None => (line, None),
    };
    let bytes = code.as_bytes();
    let mut out = String::with_capacity(line.len() + 4);
    let mut i = 0;
    while i < bytes.len() {
        let prev_ok = i == 0 || !is_word_byte(bytes[i - 1]);
        if prev_ok
            && i + 1 < bytes.len()
            && matches!(bytes[i], b'G' | b'M')
            && bytes[i + 1].is_ascii_digit()
        {
            let next = bytes.get(i + 2).copied();
            let next_ok = next.is_none_or(|b| !is_word_byte(b) && b != b'.');
            if next_ok {
                out.push(bytes[i] as char);
                out.push('0');
                out.push(bytes[i + 1] as char);
                i += 2;
                continue;
            }
        }
        out.push(bytes[i] as char);
        i += 1;
    }
    if let Some(c) = comment {
        out.push_str(c);
    }
    out
}

#[derive(Clone, Default)]
pub struct X7ModalState {
    last_motion: Option<String>,
    last_feed: Option<String>,
    last_words: [Option<String>; 3],
}

impl X7ModalState {
    pub fn reset(&mut self, axes: bool) {
        self.last_motion = None;
        self.last_feed = None;
        if axes {
            self.last_words = [None, None, None];
        }
    }

    /// Omit modal motion, axis and feed words already in effect (`X7Post._modal_line`).
    pub fn apply(&mut self, line: String) -> String {
        let (code, comment) = match line.find('(') {
            Some(idx) => (&line[..idx], Some(&line[idx..])),
            None => (line.as_str(), None),
        };
        let tokens: Vec<&str> = code.split_whitespace().collect();
        if tokens.is_empty() {
            return line;
        }
        let gs: Vec<&str> = tokens
            .iter()
            .copied()
            .filter(|t| t.starts_with('G'))
            .collect();
        let motion = gs
            .first()
            .copied()
            .filter(|g| matches!(*g, "G00" | "G01" | "G02" | "G03"));
        if motion.is_none()
            || gs.contains(&"G43")
            || gs.contains(&"G49")
            || gs.contains(&"G53")
            || gs.contains(&"G28")
        {
            if gs.contains(&"G80") {
                self.reset(false);
            } else if gs.iter().any(|g| {
                matches!(
                    *g,
                    "G81" | "G82" | "G83" | "G73" | "G74" | "G76" | "G84" | "G85" | "G86" | "G89"
                )
            }) {
                let z = self.last_words[2].clone();
                self.reset(true);
                for &t in &tokens {
                    if t.starts_with('X') {
                        self.last_words[0] = Some(t.to_string());
                    } else if t.starts_with('Y') {
                        self.last_words[1] = Some(t.to_string());
                    }
                }
                self.last_words[2] = z;
            } else if gs.contains(&"G43") {
                let x = self.last_words[0].clone();
                let y = self.last_words[1].clone();
                self.reset(true);
                self.last_words[0] = x;
                self.last_words[1] = y;
                for &t in &tokens {
                    if t.starts_with('Z') {
                        self.last_words[2] = Some(t.to_string());
                    }
                }
            } else if (!gs.is_empty() || tokens[0].starts_with(['M', 'T']))
                && gs.iter().any(|g| matches!(*g, "G49" | "G53" | "G28"))
            {
                self.reset(true);
            }
            return line;
        }
        let motion = motion.unwrap();
        let arc = matches!(motion, "G02" | "G03");
        let mut out: Vec<&str> = Vec::with_capacity(tokens.len());
        if !(self.last_motion.as_deref() == Some(motion) && gs.len() == 1) {
            out.push(motion);
        }
        for &t in &tokens {
            if t == motion {
                continue;
            }
            match t.as_bytes()[0] {
                b'X' | b'Y' | b'Z' => {
                    let idx = (t.as_bytes()[0] - b'X') as usize;
                    if !arc && self.last_words[idx].as_deref() == Some(t) {
                        continue;
                    }
                    self.last_words[idx] = Some(t.to_string());
                }
                b'F' => {
                    if self.last_feed.as_deref() == Some(t) {
                        continue;
                    }
                    self.last_feed = Some(t.to_string());
                }
                _ => {}
            }
            out.push(t);
        }
        if !out
            .iter()
            .any(|t| matches!(t.as_bytes()[0], b'X' | b'Y' | b'Z'))
        {
            out = tokens;
        }
        self.last_motion = Some(motion.to_string());
        let body = out.join(" ");
        match comment {
            Some(c) => format!("{body} {c}"),
            None => body,
        }
    }
}

/// Pre-scanned per-tool summary enabling single-pass X7 posting without a draft pass.
#[derive(Clone, Debug, Default)]
pub struct X7Lookahead {
    pub tool_zmin: BTreeMap<u32, f64>,
    pub tool_ops: Vec<Option<String>>,
    pub tool_spindles: Vec<Option<(f64, SpindleDirection)>>,
}

fn round_z(z: f64, decimals: u32) -> Option<f64> {
    crate::post::format_number(z, decimals as usize)
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
}

fn round_vec3(v: Vec3, decimals: u32) -> Vec3 {
    let factor = 10_f64.powi(decimals as i32);
    [
        (v[0] * factor).round_ties_even() / factor,
        (v[1] * factor).round_ties_even() / factor,
        (v[2] * factor).round_ties_even() / factor,
    ]
}

/// The lowest Z of an arc in XZ or YZ of at most a half turn, as written, or
/// `None` when it is one of its ends (`examples/lnc_x7_post.py::_arc_bottom`).
///
/// The circle's lowest point is on the arc when it lies ahead of the start and
/// not past the end; in the plane's own axes (Z to X in G18, Y to Z in G19)
/// both are the sign of X (Y) from the centre.
fn arc_bottom(plane: Plane, ccw: bool, start: Vec3, end: Vec3, offsets: Vec3) -> Option<f64> {
    let (axis, along) = match plane {
        Plane::Xz => (0, 1.),
        Plane::Yz => (1, -1.),
        Plane::Xy => return None,
    };
    let side = if ccw { along } else { -along };
    let (h, k) = (offsets[axis], offsets[2]);
    if side * -h < 0. || side * (end[axis] - (start[axis] + h)) > 0. {
        return None;
    }
    Some(start[2] + k - (h * h + k * k).sqrt())
}

/// The written start, end, centre offsets and sweep of every block of an arc or
/// helix written natively; None where it becomes lines (`Engine::arc_reason`).
fn plan_native_curve(
    c: &Curve,
    start: Vec3,
    machine: &Machine,
    geometry_tolerance: f64,
    tol: f64,
    rad_tol: crate::post_rounding::RadiusTolerance,
    most: u64,
) -> Option<Vec<(Vec3, Vec3, Vec3, f64)>> {
    let (Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. }) = *c else {
        return None;
    };
    let prepared = c.prepare(geometry_tolerance).ok()?;
    let closed = post_lowering::closed_axes(c).is_some();
    let source_gap = crate::post::endpoint_gap(c);
    let words = |range: [f64; 2], position: Vec3, closing: bool| {
        let piece_tol = if range == [0., 1.] {
            tol
        } else {
            post_lowering::remaining_tolerance(tol, source_gap).ok_or_else(|| {
                "source endpoint gap leaves no output tolerance for split circular piece"
                    .to_string()
            })?
        };
        crate::post_rounding::circular_words_closing(
            &post_lowering::native_sub_curve(&prepared, range)?,
            position,
            1.0,
            machine.decimals as usize,
            geometry_tolerance,
            piece_tol,
            rad_tol,
            machine.max_sweep_rad,
            (closed && closing).then_some(start),
        )
    };
    let cuts = post_lowering::longest_pieces(
        sweep_rad,
        machine.max_sweep_rad,
        most,
        start,
        |range, position, closing| Ok(words(range, position, closing).ok().map(|(end, _)| end)),
    )
    .ok()??;
    let (mut from, mut position) = (0., start);
    cuts.iter()
        .map(|&to| {
            let (end, offsets) = words([from, to], position, to == 1. && from > 0.).ok()?;
            let block = (position, end, offsets, sweep_rad * (to - from));
            (from, position) = (to, end);
            Some(block)
        })
        .collect()
}

impl X7Lookahead {
    /// Scan the program's event sequence once before posting begins to recover
    /// the exact `(tool_ops, tool_spindles, tool_zmin)` that Python's two-pass
    /// `post_x7` collects on its draft pass.
    pub fn compute<'a>(
        events: impl IntoIterator<Item = &'a Event>,
        header: &Program,
        machine: &Machine,
        lowering: Option<&LoweringOptions>,
        setup_tolerance_mm: Option<f64>,
    ) -> Self {
        let d = &machine.dialect;
        let decimals = machine.decimals;
        let step = 10_f64.powi(-(decimals as i32));
        let tol = setup_tolerance_mm.map_or(machine.tolerance_mm, |s| machine.tolerance_mm.min(s));
        let chord_tol = lowering.map(|opts| {
            let cap = setup_tolerance_mm.map_or(opts.chord_tolerance_mm, |s| {
                if s < machine.tolerance_mm {
                    opts.chord_tolerance_mm.min(s / 2.)
                } else {
                    opts.chord_tolerance_mm
                }
            });
            cap.max(1e-12)
        });
        let rad_tol = crate::post_rounding::RadiusTolerance {
            absolute_mm: d.radius_tolerance_mm,
            relative: d.radius_relative_tolerance,
            written_mm: d.arc_word_mismatch_mm,
        };

        let mut tool_zmin: BTreeMap<u32, f64> = BTreeMap::new();
        let mut tool_ops: Vec<Option<String>> = Vec::new();
        let mut tool_spindles: Vec<Option<(f64, SpindleDirection)>> = Vec::new();

        let mut current_tool: Option<u32> = None;
        let mut pos: Vec3 = header.initial_position_mm;
        let mut g43_z: Option<f64> = None;
        let mut left_g43_z = false;
        let mut awaiting_op = false;
        let mut awaiting_spindle = false;
        let mut covered: u32 = 0;

        let record_z = |zmin: &mut BTreeMap<u32, f64>, tool: Option<u32>, z: f64| {
            let Some(t) = tool else {
                return;
            };
            if let Some(rz) = round_z(z, decimals) {
                zmin.entry(t)
                    .and_modify(|cur| {
                        if rz < *cur {
                            *cur = rz;
                        }
                    })
                    .or_insert(rz);
            }
        };

        for event in events {
            if covered > 0 {
                covered -= 1;
                // The moves a canned cycle carries are the operation's too: a
                // tool whose first moves are all in it has its name here.
                if awaiting_op
                    && let Event::Motion { motion } = event
                    && let Some(slot) = tool_ops.last_mut()
                {
                    awaiting_op = false;
                    *slot = Some(motion.operation.clone());
                }
                continue;
            }
            match event {
                Event::ToolChange {
                    number,
                    position_after_mm,
                    ..
                } => {
                    current_tool = Some(*number);
                    pos = *position_after_mm;
                    g43_z = round_z(position_after_mm[2], decimals);
                    left_g43_z = false;
                    tool_ops.push(None);
                    tool_spindles.push(None);
                    awaiting_op = true;
                    awaiting_spindle = true;
                }
                Event::Spindle { rpm, direction } => {
                    if awaiting_spindle {
                        awaiting_spindle = false;
                        if *rpm != 0.
                            && let Some(slot) = tool_spindles.last_mut()
                        {
                            *slot = Some((*rpm, *direction));
                        }
                    }
                }
                Event::Cycle {
                    cycle,
                    center_mm,
                    z_mm,
                    r_mm,
                    initial_z_mm,
                    return_to_r,
                    covers,
                    ..
                } => {
                    let effect = super::post::cycle_effect(*cycle);
                    let return_effect = if *return_to_r {
                        "cycle_return_r"
                    } else {
                        "cycle_return_initial"
                    };
                    if d.declares(effect) && d.declares(return_effect) && d.declares("cycles_off") {
                        record_z(&mut tool_zmin, current_tool, *z_mm);
                        pos = [
                            center_mm[0],
                            center_mm[1],
                            if *return_to_r { *r_mm } else { *initial_z_mm },
                        ];
                        covered = *covers;
                    }
                }
                Event::Motion { motion } => {
                    if awaiting_op {
                        awaiting_op = false;
                        if let Some(slot) = tool_ops.last_mut() {
                            *slot = Some(motion.operation.clone());
                        }
                    }
                    let c = &motion.curve;
                    if motion.kind == MoveKind::Tap {
                        let (start, end) = (c.start(), c.end());
                        if end[2] < start[2] {
                            record_z(&mut tool_zmin, current_tool, end[2]);
                        }
                        pos = round_vec3(end, decimals);
                        continue;
                    }
                    match c {
                        Curve::Line { end, .. } => {
                            if !left_g43_z {
                                if let Some(rz) = round_z(end[2], decimals)
                                    && Some(rz) != g43_z
                                {
                                    left_g43_z = true;
                                    record_z(&mut tool_zmin, current_tool, end[2]);
                                }
                            } else if current_tool
                                .and_then(|t| tool_zmin.get(&t).copied())
                                .is_none_or(|cur| end[2] <= cur + step)
                            {
                                record_z(&mut tool_zmin, current_tool, end[2]);
                            }
                            pos = round_vec3(*end, decimals);
                        }
                        Curve::Arc {
                            plane,
                            sweep_rad,
                            end,
                            ..
                        } => {
                            // Native piece list: (piece_start, written_end, offsets, sub_sweep).
                            let native: Option<Vec<(Vec3, Vec3, Vec3, f64)>> = match lowering {
                                None => Some(vec![{
                                    let (written_end, offsets) =
                                        crate::post_rounding::circular_words(
                                            c,
                                            pos,
                                            1.0,
                                            decimals as usize,
                                            header.tolerance_mm,
                                            tol,
                                            rad_tol,
                                            machine.max_sweep_rad,
                                        )
                                        .unwrap_or_else(|_| (round_vec3(*end, decimals), [0.; 3]));
                                    (pos, written_end, offsets, *sweep_rad)
                                }]),
                                Some(opts) if !opts.native_arcs => None,
                                Some(opts) => {
                                    if machine.arcs && machine.planes.contains(plane) {
                                        plan_native_curve(
                                            c,
                                            pos,
                                            machine,
                                            header.tolerance_mm,
                                            tol,
                                            rad_tol,
                                            opts.max_segments_per_source,
                                        )
                                    } else {
                                        None
                                    }
                                }
                            };
                            if let Some(pieces) = native {
                                for (piece_start, written_end, offsets, sub_sweep) in pieces {
                                    if *plane != Plane::Xy {
                                        // G02/G03 in XZ/YZ always writes Z (not modal-suppressed).
                                        left_g43_z = true;
                                        record_z(&mut tool_zmin, current_tool, written_end[2]);
                                        if let Some(z) = arc_bottom(
                                            *plane,
                                            sub_sweep > 0.,
                                            piece_start,
                                            written_end,
                                            offsets,
                                        ) {
                                            record_z(&mut tool_zmin, current_tool, z);
                                        }
                                    }
                                    pos = written_end;
                                }
                            } else if *plane == Plane::Xy {
                                if !left_g43_z {
                                    if let Some(rz) = round_z(end[2], decimals)
                                        && Some(rz) != g43_z
                                    {
                                        left_g43_z = true;
                                        record_z(&mut tool_zmin, current_tool, end[2]);
                                    }
                                } else if current_tool
                                    .and_then(|t| tool_zmin.get(&t).copied())
                                    .is_none_or(|cur| end[2] <= cur + step)
                                {
                                    record_z(&mut tool_zmin, current_tool, end[2]);
                                }
                                pos = round_vec3(*end, decimals);
                            } else {
                                if let (Some(budget), Ok(prepared)) =
                                    (chord_tol, c.prepare(header.tolerance_mm))
                                    && let Ok(total) = post_lowering::segment_count(c, budget)
                                {
                                    if let Some(lead) =
                                        post_lowering::lead_fraction(c, pos, total, tol)
                                        && let Ok(p) = prepared.position(lead)
                                        && (left_g43_z || round_z(p[2], decimals) != g43_z)
                                    {
                                        left_g43_z = true;
                                        record_z(&mut tool_zmin, current_tool, p[2]);
                                    }
                                    for k in 1..=total {
                                        if let Ok(p) = prepared.position(k as f64 / total as f64)
                                            && (left_g43_z || round_z(p[2], decimals) != g43_z)
                                        {
                                            left_g43_z = true;
                                            record_z(&mut tool_zmin, current_tool, p[2]);
                                        }
                                    }
                                } else if left_g43_z || round_z(end[2], decimals) != g43_z {
                                    left_g43_z = true;
                                    record_z(&mut tool_zmin, current_tool, end[2]);
                                }
                                pos = round_vec3(*end, decimals);
                            }
                        }
                        Curve::Helix {
                            plane,
                            sweep_rad,
                            end,
                            ..
                        } => {
                            let native: Option<Vec<(Vec3, Vec3, Vec3, f64)>> = match lowering {
                                None if machine.helices
                                    && *plane == Plane::Xy
                                    && machine.planes.contains(plane) =>
                                {
                                    Some(vec![{
                                        let (written_end, offsets) =
                                            crate::post_rounding::circular_words(
                                                c,
                                                pos,
                                                1.0,
                                                decimals as usize,
                                                header.tolerance_mm,
                                                tol,
                                                rad_tol,
                                                machine.max_sweep_rad,
                                            )
                                            .unwrap_or_else(|_| {
                                                (round_vec3(*end, decimals), [0.; 3])
                                            });
                                        (pos, written_end, offsets, *sweep_rad)
                                    }])
                                }
                                Some(opts)
                                    if opts.native_arcs
                                        && machine.helices
                                        && *plane == Plane::Xy
                                        && machine.planes.contains(plane) =>
                                {
                                    plan_native_curve(
                                        c,
                                        pos,
                                        machine,
                                        header.tolerance_mm,
                                        tol,
                                        rad_tol,
                                        opts.max_segments_per_source,
                                    )
                                }
                                _ => None,
                            };
                            if let Some(pieces) = native {
                                // Native G17 helix always writes Z (not modal-suppressed).
                                for (_, written_end, _, _) in pieces {
                                    left_g43_z = true;
                                    record_z(&mut tool_zmin, current_tool, written_end[2]);
                                    pos = written_end;
                                }
                            } else if *plane == Plane::Xy {
                                // Lowered G17 helix: Z varies linearly along t in (0, 1].
                                if let (Some(budget), Ok(prepared)) =
                                    (chord_tol, c.prepare(header.tolerance_mm))
                                    && let Ok(total) = post_lowering::segment_count(c, budget)
                                {
                                    let first_t = post_lowering::lead_fraction(c, pos, total, tol)
                                        .unwrap_or(1.0 / total as f64);
                                    for t in [first_t, 1.0] {
                                        if let Ok(p) = prepared.position(t)
                                            && (left_g43_z || round_z(p[2], decimals) != g43_z)
                                        {
                                            left_g43_z = true;
                                            record_z(&mut tool_zmin, current_tool, p[2]);
                                        }
                                    }
                                } else if left_g43_z || round_z(end[2], decimals) != g43_z {
                                    left_g43_z = true;
                                    record_z(&mut tool_zmin, current_tool, end[2]);
                                }
                                pos = round_vec3(*end, decimals);
                            } else {
                                // Lowered G18/G19 helix: Z is a circular axis.
                                if let (Some(budget), Ok(prepared)) =
                                    (chord_tol, c.prepare(header.tolerance_mm))
                                    && let Ok(total) = post_lowering::segment_count(c, budget)
                                {
                                    if let Some(lead) =
                                        post_lowering::lead_fraction(c, pos, total, tol)
                                        && let Ok(p) = prepared.position(lead)
                                        && (left_g43_z || round_z(p[2], decimals) != g43_z)
                                    {
                                        left_g43_z = true;
                                        record_z(&mut tool_zmin, current_tool, p[2]);
                                    }
                                    for k in 1..=total {
                                        if let Ok(p) = prepared.position(k as f64 / total as f64)
                                            && (left_g43_z || round_z(p[2], decimals) != g43_z)
                                        {
                                            left_g43_z = true;
                                            record_z(&mut tool_zmin, current_tool, p[2]);
                                        }
                                    }
                                } else if left_g43_z || round_z(end[2], decimals) != g43_z {
                                    left_g43_z = true;
                                    record_z(&mut tool_zmin, current_tool, end[2]);
                                }
                                pos = round_vec3(*end, decimals);
                            }
                        }
                    }
                }
                _ => {}
            }
        }

        Self {
            tool_zmin,
            tool_ops,
            tool_spindles,
        }
    }
}

/// Formatter state for `Controller::LncX7`, stored boxed on `DefaultPost` so
/// non-X7 posts pay no extra size and per-batch clones share `lookahead` in O(1).
#[derive(Clone)]
pub(super) struct X7PostState {
    pub tools: Arc<Vec<ToolAssembly>>,
    pub lookahead: Arc<X7Lookahead>,
    pub modal: X7ModalState,
    pub first_tool: bool,
    pub active_tool: Option<ToolSetting>,
    pub changes: usize,
    pub early_spindle: Option<(f64, SpindleDirection)>,
    /// The operation whose name was written last.
    pub written_operation: Option<String>,
    pub tool_names: BTreeMap<u32, String>,
}

impl X7PostState {
    pub fn new(tools: Vec<ToolAssembly>, lookahead: X7Lookahead) -> Self {
        Self {
            tools: Arc::new(tools),
            lookahead: Arc::new(lookahead),
            modal: X7ModalState::default(),
            first_tool: true,
            active_tool: None,
            changes: 0,
            early_spindle: None,
            written_operation: None,
            tool_names: BTreeMap::new(),
        }
    }
}

#[cfg(test)]
mod unicode_comment_tests {
    use super::*;

    #[test]
    fn comment_text_matches_python_nfc_nfkd_acceptance_and_refusal() {
        for (raw, expected) in [
            ("Mũi khoan số 1", "MUI KHOAN SO 1"),
            ("Mu\u{0303}i khoan so\u{0302}\u{0301} 1", "MUI KHOAN SO 1"),
            ("Fr\u{0061}\u{0308}ser 90° × 20", "FRASER 90DEG X 20"),
            ("o\u{0302}\u{0323}", "O"),
            ("ô\u{0323}", "O"),
            ("\u{212A}\u{0301}", "K"),
            ("\u{212B}", "A"),
            ("A\u{0341}", "A"),
            ("A\u{0340}", "A"),
            ("u\u{0344}", "U"),
            ("Op \u{2162}…", "OP III..."),
            ("Drill 5㎜", "DRILL 5MM"),
            ("Tool ①", "TOOL 1"),
            ("1½\" drill (short)", "1 1/2\" DRILL [SHORT]"),
            ("café naïve ß", "CAFE NAIVE SS"),
        ] {
            assert_eq!(
                comment_text(raw, "cutter", 1022).unwrap(),
                expected,
                "raw={raw:?}"
            );
        }

        // Uncomposed combining marks (no NFC composition with preceding char)
        // and code points outside the pinned Unicode 15.0.0 comment repertoire
        // (such as Unicode 16.0 astral legacy-computing glyphs) must be refused.
        for bad in [
            "Drill 1\u{0301}",
            "1\u{0341}",
            "1\u{0340}",
            "1\u{0344}",
            "1\u{0343}",
            "x\u{0301}",
            "a\u{0301}\u{0301}",
            "\u{0301}",
            " \u{0301}",
            "-\u{0301}",
            "End\u{0308} mill",
            "Drill \u{1CCD6}",
            "\u{2126}",
            "エンドミル",
        ] {
            let err = comment_text(bad, "cutter", 1022).unwrap_err();
            assert!(
                err.contains("cannot be represented"),
                "bad={bad:?}: got {err:?}"
            );
        }

        // Control, format, and Unicode line/paragraph separator characters refused.
        for bad in ["A\nB", "A\u{2028}B", "A\u{200B}B", "A\u{FEFF}B"] {
            let err = comment_text(bad, "cutter", 1022).unwrap_err();
            assert!(
                err.contains("control or line-break"),
                "bad={bad:?}: got {err:?}"
            );
        }
    }
}
