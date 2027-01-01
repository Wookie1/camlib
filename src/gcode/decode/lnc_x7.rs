//! Independent LNC M5800 / SYIL X7 actual-word decoder, ported from
//! `LNCMillDecoder` and `X7Decoder` (`x7-shop-5`). Never imports the formatter.
//! The common reader (`super::Decoder::read_base`) reconstructs all motions and
//! canned cycles once X7 framing, approach, dwell and modal rules are verified.
use super::*;

const SPINDLE_WAIT_MS: u64 = 3000;
const LENGTH_BLOCK_FEED: u32 = 3000;
const HEADER: &str = "G90 G94 G17 G49 G40 G80";

#[derive(Clone, Copy, PartialEq, Eq)]
enum LengthMode {
    None,
    Header,
    Explicit,
}

#[derive(Clone, Default)]
pub(super) struct LncX7State {
    opened: bool,
    numbered: bool,
    end_seen: bool,
    closed: bool,
    blocks_without_xy: usize,
    /// M29 S read; the next block must be the G84/G74 it selects.
    rigid_armed: bool,
    /// A G84/G74 rigid cycle is open: M28 must come before its G80.
    rigid_open: bool,
    at_top: bool,
    top_xy: Option<[f64; 2]>,
    early_spindle: Option<String>,
    pending_spindle: Option<String>,
    homed: bool,
    g90_restored: bool,
    changed: bool,
    g49_due: bool,
    /// Modal motion code in effect (`G0`..`G3`) for blocks that omit it.
    motion: Option<String>,
    /// Modal feed word in effect (`F...`) for feed moves that omit it.
    feed: Option<String>,
}

fn is_word_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// Normalize two-digit `G00`..`G09` / `M00`..`M09` to `G0`..`G9` / `M0`..`M9`
/// (`_LONG_CODE = re.compile(r'\b([GM])0([0-9])\b(?!\.)')`).
fn normalize_long_codes(body: &str) -> String {
    if !body.contains("G0") && !body.contains("M0") {
        return body.to_string();
    }
    let bytes = body.as_bytes();
    let mut out = String::with_capacity(body.len());
    let mut i = 0;
    while i < bytes.len() {
        let prev_ok = i == 0 || !is_word_byte(bytes[i - 1]);
        if prev_ok
            && i + 2 < bytes.len()
            && matches!(bytes[i], b'G' | b'M')
            && bytes[i + 1] == b'0'
            && bytes[i + 2].is_ascii_digit()
        {
            let next = bytes.get(i + 3).copied();
            let next_ok = next.is_none_or(|b| !is_word_byte(b) && b != b'.');
            if next_ok {
                out.push(bytes[i] as char);
                out.push(bytes[i + 2] as char);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i] as char);
        i += 1;
    }
    out
}

/// Strip one trailing single-level `(...)` comment and any whitespace before it
/// (`_TRAIL_COMMENT = re.compile(r'\s*\([^()]*\)$')`).
fn strip_trailing_comment(body: &str) -> String {
    let Some(rest) = body.strip_suffix(')') else {
        return body.to_string();
    };
    let Some(open) = rest.rfind('(') else {
        return body.to_string();
    };
    if rest[open + 1..].contains(')') {
        return body.to_string();
    }
    rest[..open].trim_end().to_string()
}

/// Whether the entire block is one single-level `(...)` comment (`_FULL_COMMENT`).
fn is_full_comment(body: &str) -> bool {
    body.strip_prefix('(')
        .and_then(|s| s.strip_suffix(')'))
        .is_some_and(|inner| !inner.contains('(') && !inner.contains(')'))
}

fn parse_signed_number(text: &str) -> Option<f64> {
    if text.is_empty() {
        return None;
    }
    let body = text.strip_prefix(['+', '-']).unwrap_or(text);
    if body.is_empty() {
        return None;
    }
    let ok = match body.split_once('.') {
        Some((int, frac)) => {
            (!int.is_empty() || !frac.is_empty())
                && int.bytes().all(|b| b.is_ascii_digit())
                && frac.bytes().all(|b| b.is_ascii_digit())
        }
        None => body.bytes().all(|b| b.is_ascii_digit()),
    };
    if ok { text.parse::<f64>().ok() } else { None }
}

fn parse_lnc_pieces(compact: &str) -> Result<Vec<(char, &str, f64)>, String> {
    let bytes = compact.as_bytes();
    let mut idx = 0usize;
    let mut pieces = Vec::new();
    while idx < bytes.len() {
        let address = bytes[idx] as char;
        if !address.is_ascii_uppercase() {
            return Err("unsupported LNC words".into());
        }
        idx += 1;
        let start = idx;
        if idx < bytes.len() && matches!(bytes[idx], b'+' | b'-') {
            idx += 1;
        }
        let mut dots = 0usize;
        while idx < bytes.len() {
            let b = bytes[idx];
            if b.is_ascii_digit() {
                idx += 1;
            } else if b == b'.' && dots == 0 {
                dots += 1;
                idx += 1;
            } else {
                break;
            }
        }
        let text = &compact[start..idx];
        let Some(value) = parse_signed_number(text) else {
            return Err("unsupported LNC words".into());
        };
        pieces.push((address, text, value));
    }
    Ok(pieces)
}

/// X7 word validation (`X7Decoder._check_words`).
fn check_x7_words(compact: &str) -> Result<Vec<(char, &str, f64)>, String> {
    let pieces = parse_lnc_pieces(compact)?;
    let mut seen = BTreeSet::new();
    for &(word, _, _) in &pieces {
        if word != 'G' && !seen.insert(word) {
            return Err("duplicate LNC words".into());
        }
    }
    for &(word, text, value) in &pieces {
        if "XYZIJKFRQ".contains(word) {
            let Some((_, frac)) = text.split_once('.') else {
                return Err(
                    "LNC dimensional words need a decimal point, at most 0.001 mm resolution"
                        .into(),
                );
            };
            if frac.len() > 3 || value.abs() >= 1e5 {
                return Err(
                    "LNC dimensional words need a decimal point, at most 0.001 mm resolution"
                        .into(),
                );
            }
        } else if word == 'P' {
            if text.contains('.') || !(1.0..=99_999_999.0).contains(&value) {
                return Err(
                    "P is whole milliseconds without a decimal point, 1..99999999 (p.9)".into(),
                );
            }
        } else if "STHM".contains(word) && (text.contains('.') || text.starts_with(['-', '+'])) {
            return Err(format!(
                "{word} is a whole number without a sign or decimal point"
            ));
        }
    }
    Ok(pieces)
}

/// Match `^G0 X(-?[0-9.]+) Y(-?[0-9.]+)$` (`_TOP_XY`).
fn parse_top_xy(body: &str) -> Option<[f64; 2]> {
    let rest = body.strip_prefix("G0 ")?;
    let mut parts = rest.split(' ');
    let x_tok = parts.next()?;
    let y_tok = parts.next()?;
    if parts.next().is_some() {
        return None;
    }
    let x_str = x_tok.strip_prefix('X')?;
    let y_str = y_tok.strip_prefix('Y')?;
    let valid_chars = |s: &str| {
        let s = s.strip_prefix('-').unwrap_or(s);
        !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit() || b == b'.')
    };
    if !valid_chars(x_str) || !valid_chars(y_str) {
        return None;
    }
    let x = x_str.parse::<f64>().ok()?;
    let y = y_str.parse::<f64>().ok()?;
    (x.is_finite() && y.is_finite()).then_some([x, y])
}

/// Match `^G0 G43 Z(-?[0-9]+\.[0-9]*) H([0-9]+)$` (`_APPLY_LENGTH`).
fn parse_apply_length(body: &str) -> Option<(&str, &str)> {
    let rest = body.strip_prefix("G0 G43 ")?;
    let mut parts = rest.split(' ');
    let z_tok = parts.next()?;
    let h_tok = parts.next()?;
    if parts.next().is_some() {
        return None;
    }
    let z_str = z_tok.strip_prefix('Z')?;
    let h_str = h_tok.strip_prefix('H')?;
    let z_unsigned = z_str.strip_prefix('-').unwrap_or(z_str);
    let (z_int, z_frac) = z_unsigned.split_once('.')?;
    if z_int.is_empty()
        || !z_int.bytes().all(|b| b.is_ascii_digit())
        || !z_frac.bytes().all(|b| b.is_ascii_digit())
        || h_str.is_empty()
        || !h_str.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    Some((z_str, h_str))
}

/// Match `^G4 P([0-9]+)$` (`_G4_P`).
fn parse_g4_p(body: &str) -> Option<u64> {
    let p = body.strip_prefix("G4 P")?;
    if p.is_empty() || !p.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    p.parse::<u64>().ok()
}

/// Match `^(T[0-9]+) (M[0-9]+)$` (`_TOOL_M`).
fn parse_tool_m(body: &str) -> Option<(&str, &str)> {
    let (t_tok, m_tok) = body.split_once(' ')?;
    let t_digits = t_tok.strip_prefix('T')?;
    let m_digits = m_tok.strip_prefix('M')?;
    if t_digits.is_empty()
        || !t_digits.bytes().all(|b| b.is_ascii_digit())
        || m_digits.is_empty()
        || !m_digits.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    Some((t_tok, m_tok))
}

/// Match `^G([0-3])\b` (`_G03`).
fn leading_g03(body: &str) -> Option<char> {
    let bytes = body.as_bytes();
    if bytes.len() >= 2
        && bytes[0] == b'G'
        && matches!(bytes[1], b'0'..=b'3')
        && bytes.get(2).copied().is_none_or(|b| !is_word_byte(b))
    {
        Some(bytes[1] as char)
    } else {
        None
    }
}

/// Whether `body` contains any canned cycle G-code (`G73/G74/G76/G80/G81/G82/G83/G84/G85/G86/G89`).
fn contains_cycle_g(body: &str) -> bool {
    let bytes = body.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'G' {
            let start = i + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            if end > start
                && matches!(
                    &body[start..end],
                    "73" | "74" | "76" | "80" | "81" | "82" | "83" | "84" | "85" | "86" | "89"
                )
            {
                return true;
            }
            i = end;
        } else {
            i += 1;
        }
    }
    false
}

/// Find `\bF[0-9.]+` in `body` (`_FEED_WORD`).
fn find_feed_word(body: &str) -> Option<&str> {
    let bytes = body.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let prev_ok = i == 0 || !is_word_byte(bytes[i - 1]);
        if prev_ok && bytes[i] == b'F' {
            let mut end = i + 1;
            while end < bytes.len() && (bytes[end].is_ascii_digit() || bytes[end] == b'.') {
                end += 1;
            }
            if end > i + 1 {
                return Some(&body[i..end]);
            }
        }
        i += 1;
    }
    None
}

fn parse_m_code_number(code: &str) -> Option<u32> {
    code.strip_prefix('M')
        .filter(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
        .and_then(|d| d.parse::<u32>().ok())
}

impl Decoder {
    pub(super) fn lnc_x7_initialized(&self) -> Result<(), String> {
        if !self.lnc_x7.opened || !self.lnc_x7.numbered {
            return Err("LNC X7 percent/O framing is missing".into());
        }
        Ok(())
    }

    pub(super) fn read_lnc_x7(
        &mut self,
        x7: &crate::gcode::lnc_x7::LncX7,
        line: &str,
        context: Option<&Context>,
    ) -> Result<Vec<Event>, String> {
        if line.len() > 1024
            || line
                .bytes()
                .any(|b| !(b == b'\t' || (0x20..=0x7e).contains(&b)))
        {
            return Err("invalid LNC physical block".into());
        }
        let mut body = normalize_long_codes(&line.trim().to_ascii_uppercase());
        if body.contains('(') {
            if !body.starts_with('(') {
                body = strip_trailing_comment(&body);
            } else if !self.lnc_x7.end_seen && is_full_comment(&body) {
                return Ok(vec![]);
            }
        }
        let is_g0 = body.starts_with("G0 ");
        let top_xy = if is_g0 { parse_top_xy(&body) } else { None };
        let apply_length = if is_g0 {
            parse_apply_length(&body).map(|(z, h)| (z.to_string(), h.to_string()))
        } else {
            None
        };
        if self.lnc_x7.early_spindle.is_some() {
            if self.length.is_some() {
                if body != format!("G4 P{SPINDLE_WAIT_MS}") {
                    return Err(
                        "tool approach requires the spindle wait immediately after G43".into(),
                    );
                }
            } else if self.lnc_x7.top_xy.is_none() {
                if top_xy.is_none() {
                    return Err(
                        "tool approach requires the X/Y rapid immediately after spindle start"
                            .into(),
                    );
                }
            } else if apply_length.is_none() {
                return Err(
                    "tool approach requires the G43 descent immediately after the X/Y rapid".into(),
                );
            }
        }
        if self.lnc_x7.top_xy.is_some() && apply_length.is_none() {
            return Err(
                "tool approach requires the G43 descent immediately after the X/Y rapid".into(),
            );
        }
        if self.lnc_x7.pending_spindle.is_some() {
            if body != format!("G4 P{SPINDLE_WAIT_MS}") {
                return Err(format!(
                    "spindle start or speed change requires G04 P{SPINDLE_WAIT_MS} immediately after"
                ));
            }
            let pending = self.lnc_x7.pending_spindle.take().unwrap();
            return self.read_lnc_mill(x7, &pending, context, LengthMode::None);
        }
        if body == "%" {
            if !self.lnc_x7.opened {
                self.lnc_x7.opened = true;
            } else if self.lnc_x7.end_seen {
                if self.lnc_x7.closed {
                    return Err("one % after M30".into());
                }
                self.lnc_x7.closed = true;
                self.ended = true;
            } else {
                return Err("closing percent requires M30".into());
            }
            return Ok(vec![]);
        }
        if self.lnc_x7.end_seen {
            return Err("only % may follow M30".into());
        }
        if !self.lnc_x7.opened {
            return Err("invalid LNC X7 program framing: expected opening %".into());
        }
        if body.contains('(') || body.contains(')') || body.contains(';') || body.contains('%') {
            return Err("unsupported LNC comment or block syntax".into());
        }
        if body.is_empty() {
            if self.lnc_x7.homed {
                return Err(if self.lnc_x7.g90_restored {
                    "only M30 may follow G28 G91 X0. Y0. and G90".into()
                } else {
                    "G90 must immediately follow G28 G91 X0. Y0.".into()
                });
            }
            return Ok(vec![]);
        }
        let o_num = body
            .strip_prefix('O')
            .filter(|n| (1..=4).contains(&n.len()) && n.bytes().all(|b| b.is_ascii_digit()))
            .and_then(|n| n.parse::<u32>().ok());
        if let Some(number) = o_num {
            if self.lnc_x7.homed {
                return Err(if self.lnc_x7.g90_restored {
                    "only M30 may follow G28 G91 X0. Y0. and G90".into()
                } else {
                    "G90 must immediately follow G28 G91 X0. Y0.".into()
                });
            }
            if self.lnc_x7.numbered || number != x7.program_number {
                return Err("unexpected O number".into());
            }
            self.lnc_x7.numbered = true;
            return Ok(vec![]);
        }
        if !self.lnc_x7.numbered {
            return Err("LNC X7 O number required".into());
        }

        let compact: String = body.chars().filter(|c| !c.is_whitespace()).collect();
        let pieces = check_x7_words(&compact)?;
        if self.lnc_x7.g49_due && body != "G49" {
            return Err(
                "G49 must immediately follow G53 G00 Z0. when tool length offset is active".into(),
            );
        }
        if self.lnc_x7.homed {
            if !self.lnc_x7.g90_restored {
                if body == "G90" {
                    self.lnc_x7.g90_restored = true;
                    return Ok(vec![]);
                }
                return Err("G90 must immediately follow G28 G91 X0. Y0.".into());
            }
            if body != "M30" {
                return Err("only M30 may follow G28 G91 X0. Y0. and G90".into());
            }
        }
        if body == HEADER {
            let mut out = Vec::new();
            for code in body.split_whitespace() {
                out.extend(self.read_lnc_mill(x7, code, context, LengthMode::Header)?);
            }
            return Ok(out);
        }
        if body == "G53 G0 Z0." {
            if self.rpm != 0. || self.coolant != Coolant::Off {
                return Err("G53 Z0 only with spindle and coolant off".into());
            }
            self.lnc_x7.at_top = true;
            self.lnc_x7.top_xy = None;
            self.lnc_x7.changed = false;
            self.lnc_x7.g49_due = self.length.is_some();
            self.lnc_x7.motion = None;
            self.lnc_x7.feed = None;
            return Ok(vec![]);
        }
        if body == "G49" && self.lnc_x7.g49_due {
            self.lnc_x7.g49_due = false;
            self.lnc_x7.motion = None;
            self.lnc_x7.feed = None;
            let active = self
                .active
                .as_ref()
                .ok_or("length cancellation without active tool")?;
            let z =
                ((self.position[2] + active.gauge_length_mm) * 1000.0).round_ties_even() / 1000.0;
            return self.read_lnc_mill(
                x7,
                &format!("G1 G49 Z{z:.3} F{LENGTH_BLOCK_FEED}."),
                context,
                LengthMode::Explicit,
            );
        }
        if let Some((z_str, h_str)) = apply_length {
            if !self.lnc_x7.changed || self.lnc_x7.top_xy.is_none() {
                return Err("G43 comes after M6 and the X/Y move at machine Z0".into());
            }
            let pose = self
                .active
                .as_ref()
                .and_then(|t| t.position_after_mm)
                .ok_or("G43 requires active tool table pose")?;
            let top_xy = self.lnc_x7.top_xy.unwrap();
            if (pose[0] - top_xy[0]).abs() > 1e-9 || (pose[1] - top_xy[1]).abs() > 1e-9 {
                return Err(
                    "the X/Y move at the top must end at the tool table pose of the new tool"
                        .into(),
                );
            }
            self.lnc_x7.at_top = false;
            self.lnc_x7.changed = false;
            self.lnc_x7.top_xy = None;
            self.lnc_x7.motion = None;
            self.lnc_x7.feed = None;
            return self.read_lnc_mill(
                x7,
                &format!("G1 G43 H{h_str} Z{z_str} F{LENGTH_BLOCK_FEED}."),
                context,
                LengthMode::Explicit,
            );
        }
        if let Some(xy) = top_xy
            && self.lnc_x7.changed
            && self.lnc_x7.at_top
            && self.length.is_none()
        {
            if self.lnc_x7.top_xy.is_some() {
                return Err("one X/Y move at machine Z0 after M6".into());
            }
            self.lnc_x7.top_xy = Some(xy);
            return Ok(vec![]);
        }
        if body == "G28 G91 X0. Y0." {
            if !self.lnc_x7.at_top
                || self.length.is_some()
                || self.rpm != 0.
                || self.coolant != Coolant::Off
            {
                return Err(
                    "G28 X/Y only at machine Z0 with spindle, coolant and length offset off".into(),
                );
            }
            self.lnc_x7.homed = true;
            self.lnc_x7.g90_restored = false;
            return Ok(vec![]);
        }
        if body == "M1" {
            if self.rpm != 0.
                || self.coolant != Coolant::Off
                || !self.lnc_x7.at_top
                || self.length.is_some()
            {
                return Err(
                    "M1 only at the top with spindle, coolant and length offset off".into(),
                );
            }
            return Ok(vec![]);
        }
        if pieces.iter().any(|&(w, _, v)| w == 'M' && v == 30.0)
            && (!self.lnc_x7.homed
                || !self.lnc_x7.g90_restored
                || !self.lnc_x7.at_top
                || self.length.is_some())
        {
            return Err("M30 requires G53 G00 Z0., G49, G28 G91 X0. Y0. and G90 first".into());
        }
        if pieces.len() == 2
            && pieces.iter().any(|(w, _, _)| *w == 'S')
            && pieces.iter().any(|(w, _, _)| *w == 'M')
        {
            let m_num = pieces
                .iter()
                .find(|(w, _, _)| *w == 'M')
                .and_then(|(_, t, _)| t.parse::<u32>().ok());
            let cw_num = parse_m_code_number(self.machine.dialect.code("spindle_cw")?);
            let ccw_num = parse_m_code_number(self.machine.dialect.code("spindle_ccw")?);
            if m_num.is_some() && (m_num == cw_num || m_num == ccw_num) {
                if self.lnc_x7.changed && self.lnc_x7.at_top && self.length.is_none() {
                    if self.lnc_x7.top_xy.is_some() {
                        return Err(
                            "early spindle start must precede the X/Y rapid at machine Z0".into(),
                        );
                    }
                    self.lnc_x7.early_spindle = Some(body);
                    return Ok(vec![]);
                }
                self.lnc_x7.pending_spindle = Some(body);
                return Ok(vec![]);
            }
        }
        if let Some(wait_ms) = parse_g4_p(&body) {
            if wait_ms != SPINDLE_WAIT_MS {
                return Err(format!(
                    "the spindle wait is G04 P{SPINDLE_WAIT_MS} (3 s, p.9)"
                ));
            }
            if let Some(early) = self.lnc_x7.early_spindle.take() {
                return self.read_lnc_mill(x7, &early, context, LengthMode::None);
            }
            return Err("the spindle wait G4 P follows a spindle start".into());
        }
        if body.starts_with('T')
            && let Some((t_tok, m_tok)) = parse_tool_m(&body)
        {
            let tc = self.machine.dialect.code("tool_change")?.to_string();
            if m_tok != tc {
                return Err(format!("a tool number on a line is written with {tc} only"));
            }
            if !self.lnc_x7.at_top {
                return Err("change tools only at machine Z0 (after G53 G00 Z0.)".into());
            }
            self.lnc_x7.changed = true;
            let mut events = self.read_lnc_mill(x7, t_tok, context, LengthMode::None)?;
            events.extend(self.read_lnc_mill(x7, m_tok, context, LengthMode::None)?);
            return Ok(events);
        }

        let mut is_cycle = false;
        if let Some(digit) = leading_g03(&body) {
            self.lnc_x7.motion = Some(format!("G{digit}"));
        } else if body.starts_with(['X', 'Y', 'Z']) {
            let motion = self
                .lnc_x7
                .motion
                .as_deref()
                .ok_or("a move without G00-G03 needs one in effect")?;
            body = format!("{motion} {body}");
        } else if body.contains('G') && contains_cycle_g(&body) {
            is_cycle = true;
            self.lnc_x7.motion = None;
            self.lnc_x7.feed = None;
        }
        if matches!(leading_g03(&body), Some('1' | '2' | '3')) {
            if let Some(f_word) = find_feed_word(&body) {
                self.lnc_x7.feed = Some(f_word.to_string());
            } else {
                let feed = self
                    .lnc_x7
                    .feed
                    .as_deref()
                    .ok_or("a feed move without F needs one in effect")?;
                body = format!("{body} {feed}");
            }
        }
        if leading_g03(&body).is_some() {
            self.lnc_x7.at_top = false;
        }

        let before = self.position;
        let events = self.read_lnc_mill(x7, &body, context, LengthMode::None)?;
        let after = self.position;
        if leading_g03(&body) == Some('0') && before[..2] != after[..2] && before[2] != after[2] {
            // p.5: G00 moves each axis at its own rate, and the manual does
            // not say that the path is straight or where the tool passes.
            return Err(
                "a G00 that moves X/Y and Z together has no known path: the manual gives each axis its own rate and does not say it is a straight line (p.5)"
                    .into(),
            );
        }
        for event in &events {
            if let Event::Motion { motion } = event {
                match motion.curve {
                    Curve::Helix {
                        plane, sweep_rad, ..
                    } => {
                        if !self.machine.helices {
                            return Err("LNC X7 native helices require helices=True".into());
                        }
                        if plane != Plane::Xy {
                            return Err(
                                "LNC X7 native helices are verified in G17 (XY) only".into()
                            );
                        }
                        if sweep_rad.abs() > self.machine.max_sweep_rad {
                            return Err(
                                "LNC native arcs and helices are limited to 180 degrees per block (max_sweep_rad <= pi)"
                                    .into(),
                            );
                        }
                    }
                    Curve::Arc { sweep_rad, .. }
                        if sweep_rad.abs() > self.machine.max_sweep_rad =>
                    {
                        return Err(
                            "LNC native arcs and helices are limited to 180 degrees per block (max_sweep_rad <= pi)"
                                .into(),
                        );
                    }
                    _ => {}
                }
            }
        }
        if !is_cycle
            && events
                .iter()
                .any(|e| matches!(e, Event::Spindle { rpm, .. } if *rpm > 0.))
        {
            return Err(format!(
                "spindle start or speed change must be a standalone block followed by G04 P{SPINDLE_WAIT_MS}"
            ));
        }
        Ok(events)
    }

    /// Reference LNC block reader (`LNCMillDecoder.read_line` + `_read_block`).
    fn read_lnc_mill(
        &mut self,
        x7: &crate::gcode::lnc_x7::LncX7,
        line: &str,
        context: Option<&Context>,
        length_mode: LengthMode,
    ) -> Result<Vec<Event>, String> {
        if self.lnc_x7.end_seen
            || line.len() > 1024
            || line
                .bytes()
                .any(|b| !(b == b'\t' || (0x20..=0x7e).contains(&b)))
        {
            return Err("invalid LNC physical block, or a block after M30".into());
        }
        let body = line.trim().to_ascii_uppercase();
        if body.contains('(') || body.contains(')') || body.contains(';') || body.contains('%') {
            return Err("unsupported LNC comment or block syntax".into());
        }
        if body.is_empty() {
            return Ok(vec![]);
        }
        let was_compensated = self.compensation != CompensationSide::Off;
        let events = self.read_lnc_mill_block(x7, &body, context, length_mode)?;
        if was_compensated && self.compensation != CompensationSide::Off {
            let xy_motion = events.iter().any(|e| match e {
                Event::Motion { motion } => {
                    motion.curve.start()[..2] != motion.curve.end()[..2]
                        || matches!(
                            motion.curve,
                            Curve::Arc {
                                plane: Plane::Xy,
                                ..
                            } | Curve::Helix {
                                plane: Plane::Xy,
                                ..
                            }
                        )
                }
                _ => false,
            });
            self.lnc_x7.blocks_without_xy = if xy_motion {
                0
            } else {
                self.lnc_x7.blocks_without_xy + 1
            };
            if let Some(limit) = self.machine.dialect.compensated_axial_blocks
                && self.lnc_x7.blocks_without_xy > limit as usize
            {
                return Err(
                    "LNC cutter compensation exceeds eight consecutive blocks without XY motion"
                        .into(),
                );
            }
        } else {
            self.lnc_x7.blocks_without_xy = 0;
        }
        Ok(events)
    }

    fn read_lnc_mill_block(
        &mut self,
        x7: &crate::gcode::lnc_x7::LncX7,
        body: &str,
        context: Option<&Context>,
        length_mode: LengthMode,
    ) -> Result<Vec<Event>, String> {
        let compact: String = body.chars().filter(|c| !c.is_whitespace()).collect();
        let pieces = parse_lnc_pieces(&compact)?;
        let mut gs: Vec<f64> = Vec::new();
        let mut values: BTreeMap<char, f64> = BTreeMap::new();
        for &(address, _, value) in &pieces {
            if address == 'G' {
                gs.push(value);
            } else if values.insert(address, value).is_some() {
                return Err("duplicate or nonfinite LNC words".into());
            }
        }
        if values.values().any(|v| !v.is_finite() || v.abs() > 1e9) {
            return Err("duplicate or nonfinite LNC words".into());
        }
        if gs.contains(&53.0) {
            return Err(
                "G53 cancels tool length compensation (p.50); the LNC reference does not write G53"
                    .into(),
            );
        }
        let tapping = gs == [84.0] || gs == [74.0];
        if self.lnc_x7.rigid_armed && !tapping {
            return Err(
                "M29 S must be directly followed by its G84/G74 rigid tapping block".into(),
            );
        }
        if x7.rigid_tapping_m29 && values.get(&'M') == Some(&29.0) {
            if !gs.is_empty() || values.len() != 2 || !values.contains_key(&'S') {
                return Err("write M29 S alone in the block before G84/G74".into());
            }
            if self.cycle_active || self.rpm <= 0. || values[&'S'] != self.rpm {
                return Err(
                    "M29 S must repeat the running spindle speed, outside a canned cycle".into(),
                );
            }
            self.lnc_x7.rigid_armed = true;
            return Ok(vec![]);
        }
        if x7.rigid_tapping_m29 && values.get(&'M') == Some(&28.0) {
            if !gs.is_empty() || values.len() != 1 || !self.lnc_x7.rigid_open {
                return Err(
                    "M28 cancels an open G84/G74 rigid tapping cycle, alone in its block".into(),
                );
            }
            self.lnc_x7.rigid_open = false;
            return Ok(vec![]);
        }
        if tapping {
            if x7.rigid_tapping_m29 && !self.lnc_x7.rigid_armed {
                return Err("rigid tapping needs M29 S in the block before G84/G74 (p.76)".into());
            }
            self.lnc_x7.rigid_armed = false;
        }
        if gs == [80.0] && x7.rigid_tapping_m29 && self.lnc_x7.rigid_open {
            return Err("M28 must cancel rigid tapping before G80 (p.76)".into());
        }
        for &(word, text, value) in &pieces {
            if "XYZIJKFRQ".contains(word) {
                let Some((_, frac)) = text.split_once('.') else {
                    return Err(
                        "LNC dimensional words need a decimal point, at most 0.001 mm resolution"
                            .into(),
                    );
                };
                if frac.len() > 3 || value.abs() >= 1e5 {
                    return Err(
                        "LNC dimensional words need a decimal point, at most 0.001 mm resolution"
                            .into(),
                    );
                }
            }
            if word == 'P' && (text.contains('.') || !(1.0..=99_999_999.0).contains(&value)) {
                return Err(
                    "P is whole milliseconds without a decimal point, 1..99999999 (p.9)".into(),
                );
            }
        }
        if length_mode == LengthMode::None && gs.iter().any(|g| matches!(*g, 43.0 | 44.0 | 49.0)) {
            return Err("X7 uses G53 G00 Z0. / G49 and G00 G43 Z H, not G1 G43 / G1 G49".into());
        }
        if gs == [1.0, 43.0] || gs == [1.0, 49.0] {
            if length_mode != LengthMode::Explicit {
                return Err(
                    "X7 uses G53 G00 Z0. / G49 and G00 G43 Z H, not G1 G43 / G1 G49".into(),
                );
            }
            let activating = gs[1] == 43.0;
            let keys_ok = if activating {
                values.len() == 3
                    && values.contains_key(&'H')
                    && values.contains_key(&'Z')
                    && values.contains_key(&'F')
            } else {
                values.len() == 2 && values.contains_key(&'Z') && values.contains_key(&'F')
            };
            let (Some(active), Some(units)) = (self.active.as_ref(), self.units) else {
                return Err("invalid explicit length compensation block".into());
            };
            if !keys_ok {
                return Err("invalid explicit length compensation block".into());
            }
            let feed = values[&'F'];
            if self.rpm != 0.
                || self.coolant != Coolant::Off
                || feed <= 0.
                || feed * units > self.machine.max_feed_mm_min
            {
                return Err(
                    "compensation transition needs stopped spindle/coolant and valid feed".into(),
                );
            }
            if !(1.0..=400.0).contains(&values.get(&'H').copied().unwrap_or(1.0)) {
                return Err("H is 1..400 (p.38)".into());
            }
            self.validate_initialized()?;
            if self.offset != Some(self.machine.work_offset) {
                return Err("work offset required before length activation".into());
            }
            let expected = if activating {
                self.position[2]
            } else {
                self.position[2] + active.gauge_length_mm
            };
            if (values[&'Z'] * units - expected).abs() > 1e-9 {
                return Err("length compensation block would move the physical tip".into());
            }
            if activating {
                return Ok(vec![self.length(Some(values[&'H']))?]);
            }
            if self.length.is_none() {
                return Err("length cancellation without active offset".into());
            }
            return self.read_base("G49", context);
        }
        if gs.len() == 2 && gs[0] == 1.0 && [40.0, 41.0, 42.0].contains(&gs[1]) {
            return self.read_base(body, context);
        }
        if gs.len() > 1 {
            return Err("unsupported combined G functions".into());
        }
        let g = gs.first().copied();
        if matches!(g, Some(43.0 | 44.0)) || (g == Some(49.0) && self.length.is_some()) {
            return Err(
                "length compensation needs the explicit G1 G43 H Z F / G1 G49 Z F block".into(),
            );
        }
        if g == Some(52.0) {
            if values.len() != 3 || !['X', 'Y', 'Z'].iter().all(|a| values.get(a) == Some(&0.)) {
                return Err("only an explicit all-axis G52 zero is supported".into());
            }
            self.ready.insert("frame_reset".into());
            self.hold_axes();
            return Ok(vec![]);
        }
        let tc_code = self.machine.dialect.code("tool_change")?;
        let tc_num =
            f64::from(parse_m_code_number(tc_code).ok_or("invalid LNC tool_change M code")?);
        if let Some(m_val) = values.get(&'M').copied()
            && (m_val == 0.0 || m_val == 1.0 || m_val == tc_num)
        {
            if self.rpm != 0. || self.coolant != Coolant::Off {
                return Err(
                    "stop the spindle and coolant before a program stop or tool change".into(),
                );
            }
            if m_val == tc_num && self.length.is_some() {
                return Err("cancel length compensation explicitly before M6".into());
            }
            if m_val == 1.0 && !x7.optional_stop_enabled {
                return Err("optional stop disabled".into());
            }
        }
        if values.get(&'S').is_some_and(|v| v.fract() != 0.) {
            return Err("RPM must be integral".into());
        }
        let result = self.read_base(body, context)?;
        if tapping && x7.rigid_tapping_m29 {
            self.lnc_x7.rigid_open = true;
        }
        if values.get(&'M') == Some(&30.0) {
            self.lnc_x7.end_seen = true;
            self.ended = false;
        }
        Ok(result)
    }
}
