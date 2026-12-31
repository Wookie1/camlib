"""Generate or verify `src/gcode/lnc_x7_unicode.rs` from Python's `unicodedata`.

    python packaging/gen_lnc_x7_unicode.py          # regenerate
    python packaging/gen_lnc_x7_unicode.py --check  # verify committed file matches

Source data: Unicode Character Database (UCD) 15.0.0 baseline (matching CI's
Python 3.12), verified byte-identical across UCD 15.0.0–16.0.0 over the frozen
`COMMENT_REPERTOIRE` and `Cc`/`Cf`/`Zl`/`Zp` control categories (licensed under
Unicode License v3; see `THIRD_PARTY_NOTICES.md` and `licenses/Unicode-3.0.txt`).
"""

from pathlib import Path
import sys
import unicodedata

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / "src" / "gcode" / "lnc_x7_unicode.rs"

PINNED_UCD_BASELINE = "15.0.0"
VERIFIED_UCD_VERSIONS = ("15.0.0", "15.1.0", "16.0.0")

# Explicit, version-invariant Unicode 15.0.0 repertoire mirrored verbatim with
# `examples/lnc_x7_post.py::_COMMENT_REPERTOIRE`: covers all 2,086 ASCII-foldable
# characters and NFC combining sequences from UCD 15.0.0 (Python 3.12) with
# zero unassigned code points in UCD 15.0.0.
COMMENT_REPERTOIRE: tuple[tuple[int, int], ...] = (
    (0x0020, 0x0344),
    (0x037A, 0x037E),
    (0x0384, 0x0385),
    (0x1D2C, 0x1EF9),
    (0x1FBD, 0x1FC1),
    (0x1FCD, 0x1FCF),
    (0x1FDD, 0x1FEF),
    (0x1FFD, 0x1FFE),
    (0x2000, 0x205F),
    (0x2070, 0x2071),
    (0x2074, 0x208E),
    (0x2090, 0x209C),
    (0x20A8, 0x20A8),
    (0x2100, 0x2189),
    (0x2212, 0x2300),
    (0x2460, 0x2A76),
    (0x2C7C, 0x2C7D),
    (0x3000, 0x3000),
    (0x309B, 0x309C),
    (0x3250, 0x33FF),
    (0xA7F2, 0xA7F4),
    (0xFB00, 0xFB06),
    (0xFB29, 0xFB29),
    (0xFC5E, 0xFC63),
    (0xFE10, 0xFE19),
    (0xFE30, 0xFE52),
    (0xFE54, 0xFE66),
    (0xFE68, 0xFE6B),
    (0xFE70, 0xFE74),
    (0xFE76, 0xFE7E),
    (0xFF01, 0xFF5E),
    (0xFFE3, 0xFFE3),
    (0x107A5, 0x107A5),
    (0x1D400, 0x1D454),
    (0x1D456, 0x1D49C),
    (0x1D49E, 0x1D49F),
    (0x1D4A2, 0x1D4A2),
    (0x1D4A5, 0x1D4A6),
    (0x1D4A9, 0x1D4AC),
    (0x1D4AE, 0x1D4B9),
    (0x1D4BB, 0x1D4BB),
    (0x1D4BD, 0x1D4C3),
    (0x1D4C5, 0x1D505),
    (0x1D507, 0x1D50A),
    (0x1D50D, 0x1D514),
    (0x1D516, 0x1D51C),
    (0x1D51E, 0x1D539),
    (0x1D53B, 0x1D53E),
    (0x1D540, 0x1D544),
    (0x1D546, 0x1D546),
    (0x1D54A, 0x1D550),
    (0x1D552, 0x1D6A4),
    (0x1D7CE, 0x1D7FF),
    (0x1F100, 0x1F190),
    (0x1FBF0, 0x1FBF9),
)

CMAP = str.maketrans(
    {
        "(": "[",
        ")": "]",
        "×": "X",
        "°": "DEG",
        "±": "+/-",
        "–": "-",
        "—": "-",
        "−": "-",
        "‘": "'",
        "’": "'",
        "“": '"',
        "”": '"',
        "\u2044": "/",
        "⌀": "D",
    }
)


def _rust_str(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _repertoire_codepoints() -> list[int]:
    return [cp for lo, hi in COMMENT_REPERTOIRE for cp in range(lo, hi + 1)]


def generate() -> str:
    if unicodedata.unidata_version not in VERIFIED_UCD_VERSIONS:
        raise RuntimeError(
            f"unsupported Unicode Character Database version {unicodedata.unidata_version!r}; "
            f"pinned baseline is {PINNED_UCD_BASELINE} "
            f"(verified versions: {', '.join(VERIFIED_UCD_VERSIONS)})"
        )

    repertoire = _repertoire_codepoints()
    for cp in repertoire:
        if unicodedata.category(chr(cp)) == "Cn":
            raise RuntimeError(f"COMMENT_REPERTOIRE contains unassigned code point U+{cp:04X}")

    ctrl_ranges: list[tuple[int, int]] = []
    for cp in range(0, 0x110000):
        if unicodedata.category(chr(cp)) in ("Cc", "Cf", "Zl", "Zp"):
            if ctrl_ranges and ctrl_ranges[-1][1] + 1 == cp:
                ctrl_ranges[-1] = (ctrl_ranges[-1][0], cp)
            else:
                ctrl_ranges.append((cp, cp))

    single_fold: list[tuple[int, int]] = []
    multi_fold: list[tuple[int, str, bool]] = []
    acc_set = set(range(0x20, 0x7F))
    for cp in repertoire:
        if cp < 0x80:
            continue
        ch = chr(cp)
        if unicodedata.category(ch) in ("Cc", "Cf", "Zl", "Zp", "Cs"):
            continue
        folded = "".join(c for c in unicodedata.normalize("NFKD", ch) if not unicodedata.combining(c))
        is_frac = "\u2044" in folded and ch != "\u2044"
        piece = folded.translate(CMAP).upper()
        if piece and all(" " <= c <= "~" for c in piece):
            acc_set.add(cp)
            if not is_frac and len(piece) == 1:
                single_fold.append((cp, ord(piece)))
            else:
                multi_fold.append((cp, piece, is_frac))

    nfc_pairs: set[tuple[int, int, int]] = set()
    nfc_decomp: dict[int, tuple[int, int]] = {}
    for cp in sorted(acc_set):
        if cp < 0x80:
            continue
        nfd = unicodedata.normalize("NFD", chr(cp))
        if len(nfd) > 1 and unicodedata.normalize("NFC", nfd) == chr(cp):
            cur = nfd[0]
            for c in nfd[1:]:
                nxt = unicodedata.normalize("NFC", cur + c)
                assert len(nxt) == 1
                nfc_pairs.add((ord(cur), ord(c), ord(nxt)))
                nfc_decomp[ord(nxt)] = (ord(cur), ord(c))
                cur = nxt

    # Canonical exclusions and singletons in COMMENT_REPERTOIRE where
    # NFC(ch) != ch (combining tone marks U+0340/U+0341/U+0343/U+0344 and
    # canonical singletons). Using NFC(ch) preserves exact error code points
    # while decompose_into recurses into NFC_DECOMPOSE for composed targets
    # like U+00C5 (Angstrom -> A + ring) and U+0385.
    extra_decomp: list[tuple[int, tuple[int, ...]]] = []
    for cp in repertoire:
        if cp < 0x80:
            continue
        ch = chr(cp)
        if unicodedata.category(ch) in ("Cc", "Cf", "Zl", "Zp", "Cs"):
            continue
        nfc = unicodedata.normalize("NFC", ch)
        if nfc != ch:
            extra_decomp.append((cp, tuple(ord(c) for c in nfc)))

    ccc_ranges: list[tuple[int, int, int]] = []
    for cp in repertoire:
        ccc = unicodedata.combining(chr(cp))
        if ccc:
            if ccc_ranges and ccc_ranges[-1][1] + 1 == cp and ccc_ranges[-1][2] == ccc:
                ccc_ranges[-1] = (ccc_ranges[-1][0], cp, ccc)
            else:
                ccc_ranges.append((cp, cp, ccc))

    nfc_pairs_list = sorted(nfc_pairs)
    nfc_decomp_list = sorted(nfc_decomp.items())

    lines = [
        f"//! Unicode {PINNED_UCD_BASELINE} baseline NFC + NFKD ASCII-folding tables for LNC X7 comments.",
        "//!",
        "//! Generated by `packaging/gen_lnc_x7_unicode.py` from the Unicode Character",
        f"//! Database (UCD {PINNED_UCD_BASELINE} baseline, verified byte-identical across UCD",
        f"//! {VERIFIED_UCD_VERSIONS[0]}–{VERIFIED_UCD_VERSIONS[-1]}; Unicode License v3 — see `THIRD_PARTY_NOTICES.md` and",
        "//! `licenses/Unicode-3.0.txt`) over the frozen `COMMENT_REPERTOIRE` shared",
        "//! with `examples/lnc_x7_post.py::_comment_text`.",
        "",
        "/// Unicode categories Cc, Cf, Zl, Zp rejected in single-line LNC comments.",
        "#[rustfmt::skip]",
        "const CONTROL_RANGES: &[(u32, u32)] = &[",
    ]
    for i in range(0, len(ctrl_ranges), 4):
        chunk = ", ".join(f"(0x{lo:04X}, 0x{hi:04X})" for lo, hi in ctrl_ranges[i : i + 4])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Explicit, version-invariant Unicode repertoire accepted before NFC folding.")
    lines.append("#[rustfmt::skip]")
    lines.append("const REPERTOIRE_RANGES: &[(u32, u32)] = &[")
    for i in range(0, len(COMMENT_REPERTOIRE), 4):
        chunk = ", ".join(f"(0x{lo:04X}, 0x{hi:04X})" for lo, hi in COMMENT_REPERTOIRE[i : i + 4])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Additional canonical decompositions (singletons and combining tone marks).")
    lines.append("#[rustfmt::skip]")
    lines.append("const EXTRA_DECOMPOSE: &[(u32, &[u32])] = &[")
    for src, dsts in extra_decomp:
        elems = ", ".join(f"0x{d:04X}" for d in dsts)
        lines.append(f"    (0x{src:04X}, &[{elems}]),")
    lines.append("];")
    lines.append("")
    lines.append("/// Non-zero Unicode Canonical Combining Classes inside `REPERTOIRE_RANGES`.")
    lines.append("#[rustfmt::skip]")
    lines.append("const CCC_RANGES: &[(u32, u32, u8)] = &[")
    for i in range(0, len(ccc_ranges), 4):
        chunk = ", ".join(f"(0x{lo:04X}, 0x{hi:04X}, {c})" for lo, hi, c in ccc_ranges[i : i + 4])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Pairwise UAX #15 canonical compositions `(base, comb, composed)` into ASCII-foldable chars.")
    lines.append("#[rustfmt::skip]")
    lines.append("const NFC_COMPOSE: &[(u32, u32, u32)] = &[")
    for i in range(0, len(nfc_pairs_list), 4):
        chunk = ", ".join(f"(0x{b:04X}, 0x{c:04X}, 0x{r:04X})" for b, c, r in nfc_pairs_list[i : i + 4])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Canonical binary decomposition `(composed, base, comb)` for accepted precomposed chars.")
    lines.append("#[rustfmt::skip]")
    lines.append("const NFC_DECOMPOSE: &[(u32, u32, u32)] = &[")
    for i in range(0, len(nfc_decomp_list), 4):
        chunk = ", ".join(f"(0x{r:04X}, 0x{b:04X}, 0x{c:04X})" for r, (b, c) in nfc_decomp_list[i : i + 4])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Non-ASCII code points folding to a single printable ASCII uppercase byte.")
    lines.append("#[rustfmt::skip]")
    lines.append("const SINGLE_FOLD: &[(u32, u8)] = &[")
    for i in range(0, len(single_fold), 6):
        chunk = ", ".join(f"(0x{cp:04X}, 0x{b:02X})" for cp, b in single_fold[i : i + 6])
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append("")
    lines.append("/// Non-ASCII code points folding to multi-byte ASCII or Unicode vulgar fractions.")
    lines.append("#[rustfmt::skip]")
    lines.append("const MULTI_FOLD: &[(u32, &str, bool)] = &[")
    for i in range(0, len(multi_fold), 3):
        chunk = ", ".join(
            f"(0x{cp:04X}, {_rust_str(piece)}, {'true' if is_frac else 'false'})"
            for cp, piece, is_frac in multi_fold[i : i + 3]
        )
        lines.append(f"    {chunk},")
    lines.append("];")
    lines.append(
        """
fn in_ranges(cp: u32, ranges: &[(u32, u32)]) -> bool {
    ranges
        .binary_search_by(|&(lo, hi)| {
            if cp < lo {
                std::cmp::Ordering::Greater
            } else if cp > hi {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Equal
            }
        })
        .is_ok()
}

pub(super) fn is_control_or_line_break(ch: char) -> bool {
    in_ranges(ch as u32, CONTROL_RANGES)
}

pub(super) fn in_comment_repertoire(ch: char) -> bool {
    in_ranges(ch as u32, REPERTOIRE_RANGES)
}

fn combining_class(cp: u32) -> u8 {
    CCC_RANGES
        .binary_search_by(|&(lo, hi, _)| {
            if cp < lo {
                std::cmp::Ordering::Greater
            } else if cp > hi {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Equal
            }
        })
        .map_or(0, |idx| CCC_RANGES[idx].2)
}

fn decompose_into(cp: u32, out: &mut Vec<u32>) {
    if let Ok(idx) = NFC_DECOMPOSE.binary_search_by_key(&cp, |&(r, _, _)| r) {
        let (_, base, comb) = NFC_DECOMPOSE[idx];
        decompose_into(base, out);
        out.push(comb);
    } else if let Ok(idx) = EXTRA_DECOMPOSE.binary_search_by_key(&cp, |&(src, _)| src) {
        for &elem in EXTRA_DECOMPOSE[idx].1 {
            decompose_into(elem, out);
        }
    } else {
        out.push(cp);
    }
}

fn compose_pair(base: u32, comb: u32) -> Option<u32> {
    NFC_COMPOSE
        .binary_search_by_key(&(base, comb), |&(b, c, _)| (b, c))
        .ok()
        .map(|idx| NFC_COMPOSE[idx].2)
}

/// Apply UAX #15 NFC canonical normalization for characters in `REPERTOIRE_RANGES`.
pub(super) fn normalize_nfc(text: &str) -> Vec<char> {
    if text.is_ascii() {
        return text.chars().collect();
    }
    let mut seq: Vec<u32> = Vec::with_capacity(text.len());
    for ch in text.chars() {
        decompose_into(ch as u32, &mut seq);
    }
    let mut i = 0;
    while i < seq.len() {
        if combining_class(seq[i]) == 0 {
            i += 1;
            continue;
        }
        let start = i;
        while i < seq.len() && combining_class(seq[i]) != 0 {
            i += 1;
        }
        seq[start..i].sort_by_key(|&cp| combining_class(cp));
    }
    let mut out: Vec<u32> = Vec::with_capacity(seq.len());
    let mut starter_idx: Option<usize> = None;
    let mut last_ccc: u8 = 0;
    for cp in seq {
        let ccc = combining_class(cp);
        if let Some(s_idx) = starter_idx {
            let blocked = last_ccc != 0 && last_ccc >= ccc;
            if !blocked && let Some(composed) = compose_pair(out[s_idx], cp) {
                out[s_idx] = composed;
                continue;
            }
        }
        if ccc == 0 {
            starter_idx = Some(out.len());
            last_ccc = 0;
        } else {
            last_ccc = ccc;
        }
        out.push(cp);
    }
    out.into_iter().filter_map(char::from_u32).collect()
}

pub(super) enum Folded {
    Byte(u8),
    Str(&'static str, bool),
}

pub(super) fn fold_non_ascii(ch: char) -> Option<Folded> {
    let cp = ch as u32;
    if let Ok(idx) = SINGLE_FOLD.binary_search_by_key(&cp, |&(k, _)| k) {
        return Some(Folded::Byte(SINGLE_FOLD[idx].1));
    }
    if let Ok(idx) = MULTI_FOLD.binary_search_by_key(&cp, |&(k, _, _)| k) {
        let (_, piece, is_fraction) = MULTI_FOLD[idx];
        return Some(Folded::Str(piece, is_fraction));
    }
    None
}"""
    )
    return "\n".join(lines) + "\n"


def main(argv: list[str]) -> int:
    text = generate()
    if argv == ["--check"]:
        current = TARGET.read_text(encoding="utf-8") if TARGET.exists() else ""
        if current != text:
            print(f"{TARGET} is out of date; regenerate with `python packaging/gen_lnc_x7_unicode.py`", file=sys.stderr)
            return 1
        return 0
    if argv:
        print(__doc__, file=sys.stderr)
        return 2
    TARGET.write_text(text, encoding="utf-8")
    print(f"Wrote {TARGET} ({text.count(chr(10))} lines)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
