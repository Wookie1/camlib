//! Golden fixtures, contract refusals and independent decoder tamper checks
//! for the named LNC M5800 / SYIL X7 single-pass Rust post (`controller.name = "lnc_x7"`).
use camlib::gcode::{Machine, controller::Controller, decode::Decoder};
use serde_json::Value;
use std::{collections::BTreeSet, sync::atomic::AtomicBool};

const INPUT: &str = include_str!("../fixtures/posts/rust/lnc-x7-program.json");
const NC: &str = include_str!("../fixtures/posts/rust/lnc-x7-program.nc");

#[test]
fn python_lnc_x7_fixture_is_byte_identical() {
    let text = camlib::gcode::post_program(INPUT, &AtomicBool::new(false)).unwrap();
    let result: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(result["program"], NC);
    assert_eq!(result["lines"], NC.lines().count());
    assert!(result["motions"].as_u64().unwrap() > 0);
    assert_eq!(
        result["definition"]["post_version"],
        camlib::gcode::post::LNC_X7_VERSION
    );
    assert_eq!(
        result["definition"]["decoder_version"],
        camlib::gcode::decode::LNC_X7_VERSION
    );
}

fn machine() -> Machine {
    let input: Value = serde_json::from_str(INPUT).unwrap();
    serde_json::from_value(input["machine"].clone()).unwrap()
}

fn decoder_for(m: &Machine) -> Decoder {
    Decoder::new(m, [0., 0., 20.], BTreeSet::new()).unwrap()
}

/// Decoder initialized through the header, work offset, tool change, approach,
/// spindle settling wait and flood coolant on.
fn ready_for_moves(m: &Machine) -> Decoder {
    let mut d = decoder_for(m);
    for line in NC.lines().take(17) {
        d.read_line(line, None).unwrap();
    }
    d.validate_initialized().unwrap();
    d
}

#[test]
fn independent_decoder_rejects_tampered_framing_comments_words_and_approach() {
    let m = machine();
    let ctx = camlib::gcode::decode::Context {
        id: 1,
        operation: "tamper".into(),
        kind: camlib::motion::MoveKind::Cut,
    };

    // Omitting any required framing or header line breaks initialization or parsing.
    for omitted in [
        "%",
        "O1001",
        "G90 G94 G17 G49 G40 G80",
        "G21",
        "G61",
        "M05",
        "M09",
    ] {
        let mut d = decoder_for(&m);
        let result = NC
            .lines()
            .take(8)
            .filter(|l| *l != omitted)
            .try_for_each(|l| d.read_line(l, None).map(|_| ()));
        assert!(
            result.is_err() || d.validate_initialized().is_err(),
            "omitting {omitted:?} should fail"
        );
    }

    // Wrong O number rejected.
    let mut d = decoder_for(&m);
    d.read_line("%", None).unwrap();
    assert!(
        d.read_line("O1002", None)
            .unwrap_err()
            .contains("unexpected O")
    );

    // Physical block, comment breakout, word format and modal refusals.
    let overlong = format!("({})", "A".repeat(1023));
    for (line, message) in [
        ("G01 X10 Z5. F300.", "decimal point"),
        ("G01 X10.0001 Z5. F300.", "0.001 mm"),
        ("G01 X100000. Z5. F300.", "0.001 mm"),
        ("G04 P3000.", "whole milliseconds"),
        ("G04 P0", "whole milliseconds"),
        ("G04 P3000", "follows a spindle start"),
        ("G04 P1000", "G04 P3000"),
        ("M03 S6000.5", "whole number"),
        ("T1 M08", "written with M6 only"),
        ("G53 G00 Z0.", "spindle and coolant off"),
        ("G28 G91 X0. Y0.", "machine Z0"),
        ("M01", "M1 only at the top"),
        ("%", "requires M30"),
        ("O1001", "unexpected O"),
        ("G01 X10. ; comment", "comment or block syntax"),
        ("(PLAIN (1))", "comment or block syntax"),
        ("(PLAIN) S9000 M03", "comment or block syntax"),
        ("T1 M06 (END MILL (SHORT))", "comment or block syntax"),
        ("T1 M06 (A) S9000 (B)", "comment or block syntax"),
        ("T1 M06 (FRÄSER)", "invalid LNC physical block"),
        ("T1 M06 (END\nS9000 M03)", "invalid LNC physical block"),
        (overlong.as_str(), "invalid LNC physical block"),
    ] {
        let err = ready_for_moves(&m).read_line(line, Some(&ctx)).unwrap_err();
        assert!(err.contains(message), "{line:?}: got {err:?}");
    }

    // Strict 3-block approach after early spindle start at machine Z0.
    let at_tool_change = |m: &Machine| {
        let mut d = decoder_for(m);
        for line in NC.lines().take(12) {
            d.read_line(line, None).unwrap();
        }
        d
    };
    let at_early_spindle = |m: &Machine| {
        let mut d = decoder_for(m);
        for line in NC.lines().take(13) {
            d.read_line(line, None).unwrap();
        }
        d
    };
    // Swapped approach (XY rapid before early spindle start) must be refused.
    let mut d = at_tool_change(&m);
    d.read_line("G00 X0. Y0.", None).unwrap();
    assert!(
        d.read_line("S6000 M03", None)
            .unwrap_err()
            .contains("G43 descent immediately after the X/Y rapid")
    );
    // Valid Pass-1 non-early approach (spindle start after G43, followed by G04 P3000) still works.
    let mut d = at_tool_change(&m);
    d.read_line("G00 X0. Y0.", None).unwrap();
    d.read_line("G00 G43 Z20. H1", None).unwrap();
    d.read_line("S6000 M03", None).unwrap();
    assert_eq!(d.read_line("G04 P3000", None).unwrap().len(), 1);
    assert!(
        at_early_spindle(&m)
            .read_line("M01", None)
            .unwrap_err()
            .contains("X/Y rapid immediately after spindle start")
    );
    let mut d = at_early_spindle(&m);
    d.read_line("G00 X0. Y0.", None).unwrap();
    assert!(
        d.read_line("G04 P3000", None)
            .unwrap_err()
            .contains("G43 descent immediately after the X/Y rapid")
    );
    let mut d = at_early_spindle(&m);
    d.read_line("G00 X1. Y1.", None).unwrap();
    assert!(
        d.read_line("G00 G43 Z20. H1", None)
            .unwrap_err()
            .contains("tool table pose")
    );
    let mut d = at_early_spindle(&m);
    d.read_line("G00 X0. Y0.", None).unwrap();
    d.read_line("G00 G43 Z20. H1", None).unwrap();
    assert!(
        d.read_line("G53 G00 Z0.", None)
            .unwrap_err()
            .contains("spindle wait immediately after G43")
    );

    // In-place spindle speed change requires immediate G04 P3000 across all
    // whitespace/code-order variants.
    for variant in [
        "S8000 M03",
        "S8000  M03",
        "S8000M03",
        "S8000\tM03",
        "M03S8000",
        "S8000M3",
    ] {
        let mut d = ready_for_moves(&m);
        d.read_line(variant, None).unwrap();
        assert!(
            d.read_line("G00 Z5.", Some(&ctx))
                .unwrap_err()
                .contains("requires G04 P3000 immediately after"),
            "variant {variant:?} should refuse missing settling wait"
        );
        let mut d = ready_for_moves(&m);
        d.read_line(variant, None).unwrap();
        assert!(
            d.read_line("G04 P1000", None)
                .unwrap_err()
                .contains("requires G04 P3000 immediately after"),
            "variant {variant:?} should refuse shortened wait"
        );
        let mut d = ready_for_moves(&m);
        d.read_line(variant, None).unwrap();
        let evs = d.read_line("G04 P3000", None).unwrap();
        assert_eq!(evs.len(), 1, "variant {variant:?} + G04 P3000 should decode");
    }

    // End framing: every required block (G53 G00 Z0., G49, G28 G91 X0. Y0.,
    // G90, M30, %) is enforced; omitting any block or substituting G1 G49 is refused.
    let stopped = |m: &Machine| {
        let mut d = ready_for_moves(m);
        d.read_line("M09", None).unwrap();
        d.read_line("M05", None).unwrap();
        d
    };
    // Raw G1 G49 / G1 G43 bypass of G53 G00 Z0. / G49 and G00 G43 is refused,
    // including when G1 (and F) are supplied modally from a prior feed move.
    assert!(
        stopped(&m)
            .read_line("G1 G49 Z80. F3000.", None)
            .unwrap_err()
            .contains("not G1 G43 / G1 G49")
    );
    assert!(
        at_tool_change(&m)
            .read_line("G1 G43 H1 Z20. F3000.", None)
            .unwrap_err()
            .contains("not G1 G43 / G1 G49")
    );
    let stopped_after_feed = |m: &Machine| {
        let mut d = ready_for_moves(m);
        d.read_line("G01 Z12. F6000.", Some(&ctx)).unwrap();
        d.read_line("M09", None).unwrap();
        d.read_line("M05", None).unwrap();
        d.read_line("G54", None).unwrap();
        d
    };
    for modal_bypass in [
        "Z72. G49 F3000.",
        "Z72. G49",
        "G49 Z72. F3000.",
        "Z20. G43 H1 F3000.",
    ] {
        assert!(
            stopped_after_feed(&m)
                .read_line(modal_bypass, None)
                .unwrap_err()
                .contains("not G1 G43 / G1 G49"),
            "modal bypass {modal_bypass:?} should be refused"
        );
    }
    // Bare G49 without G53 G00 Z0. is refused.
    assert!(stopped(&m).read_line("G49", None).is_err());
    // Omitting G49 after G53 G00 Z0. is refused immediately on G28.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    assert!(
        d.read_line("G28 G91 X0. Y0.", None)
            .unwrap_err()
            .contains("G49 must immediately follow G53 G00 Z0.")
    );
    // Omitting G28 G91 X0. Y0. (G53 -> G49 -> G90 -> M30) is refused.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    d.read_line("G49", None).unwrap();
    d.read_line("G90", None).unwrap();
    assert!(
        d.read_line("M30", None)
            .unwrap_err()
            .contains("M30 requires G53 G00 Z0., G49, G28 G91 X0. Y0. and G90")
    );
    // Omitting G90 after G28 G91 X0. Y0. is refused.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    d.read_line("G49", None).unwrap();
    d.read_line("G28 G91 X0. Y0.", None).unwrap();
    assert!(
        d.read_line("M30", None)
            .unwrap_err()
            .contains("G90 must immediately follow G28 G91 X0. Y0.")
    );
    // Omitting M30 before closing % is refused.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    d.read_line("G49", None).unwrap();
    d.read_line("G28 G91 X0. Y0.", None).unwrap();
    d.read_line("G90", None).unwrap();
    assert!(
        d.read_line("%", None)
            .unwrap_err()
            .contains("closing percent requires M30")
    );
    // Duplicate G90 after G28 G91 X0. Y0. is refused.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    d.read_line("G49", None).unwrap();
    d.read_line("G28 G91 X0. Y0.", None).unwrap();
    d.read_line("G90", None).unwrap();
    assert!(
        d.read_line("G90", None)
            .unwrap_err()
            .contains("only M30 may follow G28 G91 X0. Y0. and G90")
    );
    // Full valid ending: missing closing % keeps ended=false until % arrives.
    let mut d = stopped(&m);
    d.read_line("G53 G00 Z0.", None).unwrap();
    d.read_line("G49", None).unwrap();
    d.read_line("G28 G91 X0. Y0.", None).unwrap();
    assert!(
        d.read_line("G00 Z10.", Some(&ctx))
            .unwrap_err()
            .contains("G90 must immediately follow G28 G91 X0. Y0.")
    );
    d.read_line("G90", None).unwrap();
    d.read_line("M30", None).unwrap();
    assert!(!d.ended);
    assert!(
        d.read_line("G00 Z10.", Some(&ctx))
            .unwrap_err()
            .contains("only % may follow M30")
    );
    d.read_line("%", None).unwrap();
    assert!(d.ended);
    assert!(
        d.read_line("%", None)
            .unwrap_err()
            .contains("one % after M30")
    );
}

#[test]
fn independent_decoder_enforces_m29_m28_rigid_tapping_and_comp_axial_limit() {
    let mut m = machine();
    if let Some(Controller::LncX7(x)) = &mut m.controller {
        x.rigid_tapping_m29 = true;
    }
    m.tools[0].diameter_register = Some(51);
    m.dialect.commands.extend([
        camlib::gcode::Command {
            effect: "tap_cycle".into(),
            code: "G84".into(),
        },
        camlib::gcode::Command {
            effect: "tap_cycle_left".into(),
            code: "G74".into(),
        },
    ]);
    m.validate().unwrap();

    let tap_ctx = camlib::gcode::decode::Context {
        id: 1,
        operation: "tap".into(),
        kind: camlib::motion::MoveKind::Tap,
    };

    // G84 without M29 S refused.
    assert!(
        ready_for_moves(&m)
            .read_line("G84 X0. Y0. Z-5. R20. F600.", Some(&tap_ctx))
            .unwrap_err()
            .contains("needs M29 S")
    );
    // M29 S wrong speed refused.
    assert!(
        ready_for_moves(&m)
            .read_line("M29 S6001", None)
            .unwrap_err()
            .contains("repeat the running spindle speed")
    );
    // Intervening block between M29 S and G84 refused.
    let mut d = ready_for_moves(&m);
    d.read_line("M29 S6000", None).unwrap();
    assert!(
        d.read_line("G00 Z20.", Some(&tap_ctx))
            .unwrap_err()
            .contains("directly followed by its G84/G74")
    );
    // G80 without M28 refused.
    let mut d = ready_for_moves(&m);
    d.read_line("M29 S6000", None).unwrap();
    d.read_line("G84 X0. Y0. Z-5. R20. F600.", Some(&tap_ctx))
        .unwrap();
    assert!(
        d.read_line("G80", Some(&tap_ctx))
            .unwrap_err()
            .contains("M28 must cancel rigid tapping before G80")
    );
    // Valid M29 S -> G84 -> M28 -> G80 succeeds.
    let mut d = ready_for_moves(&m);
    d.read_line("M29 S6000", None).unwrap();
    d.read_line("G84 X0. Y0. Z-5. R20. F600.", Some(&tap_ctx))
        .unwrap();
    d.read_line("M28", None).unwrap();
    d.read_line("G80", Some(&tap_ctx)).unwrap();

    // Eight consecutive non-XY blocks under G41 allowed; 9th refused.
    let cut_ctx = camlib::gcode::decode::Context {
        id: 2,
        operation: "comp".into(),
        kind: camlib::motion::MoveKind::Cut,
    };
    let mut d = ready_for_moves(&m);
    d.read_line("G01 G41 D51 X5. Y0. F300.", Some(&cut_ctx))
        .unwrap();
    for i in 1..=8 {
        d.read_line(&format!("Z{}.", 20 - i), Some(&cut_ctx))
            .unwrap();
    }
    assert!(
        d.read_line("Z11.", Some(&cut_ctx))
            .unwrap_err()
            .contains("eight consecutive blocks without XY motion")
    );
}

#[test]
fn machine_contract_refuses_invalid_lnc_x7_premises_and_diagonal_rapid() {
    let cancel = AtomicBool::new(false);
    let check_err = |mutate: &dyn Fn(&mut Value), expected: &str| {
        let mut input: Value = serde_json::from_str(INPUT).unwrap();
        mutate(&mut input);
        let err = camlib::gcode::post_program(&input.to_string(), &cancel).unwrap_err();
        assert!(err.contains(expected), "expected {expected:?}, got {err:?}");
    };

    check_err(
        &|v| v["machine"]["controller"]["name"] = "unknown".into(),
        "unknown variant",
    );
    check_err(
        &|v| v["machine"]["output_units"] = "inch".into(),
        "metric input at 0.001 mm",
    );
    check_err(
        &|v| v["machine"]["decimals"] = 4.into(),
        "at most 3 decimals",
    );
    check_err(
        &|v| v["machine"]["controller"]["startup_standard_modes"] = false.into(),
        "standard startup",
    );
    check_err(
        &|v| v["machine"]["controller"]["g92_shift_mm"] = serde_json::json!([0.5, 0.0, 0.0]),
        "zero G92",
    );
    check_err(
        &|v| v["machine"]["controller"]["optional_stop_enabled"] = false.into(),
        "optional_stop_enabled=True",
    );
    check_err(
        &|v| v["machine"]["controller"]["linear_xy_rapids"] = false.into(),
        "linear_xy_rapids=True",
    );
    check_err(
        &|v| v["machine"]["controller"]["program_number"] = 0.into(),
        "1..9999",
    );
    check_err(
        &|v| v["machine"]["controller"]["program_number"] = 10000.into(),
        "1..9999",
    );
    check_err(
        &|v| v["machine"]["traverse_feed_mm_min"] = 3000.0.into(),
        "no traverse feed",
    );
    check_err(
        &|v| {
            v["machine"]["arcs"] = false.into();
            v["machine"]["helices"] = true.into();
        },
        "require arcs=True",
    );
    check_err(
        &|v| {
            v["machine"]["helices"] = true.into();
            v["machine"]["max_sweep_rad"] = 4.0.into();
        },
        "180 degrees per block",
    );
    check_err(
        &|v| v["machine"]["max_sweep_rad"] = 4.0.into(),
        "180 degrees per block",
    );
    check_err(
        &|v| v["machine"]["max_length_register"] = 401.into(),
        "H registers are 1..400",
    );
    check_err(
        &|v| v["machine"]["controller"]["arc_radius_tolerance_mm"] = 0.2.into(),
        "parameter 50048",
    );
    check_err(
        &|v| v["machine"]["tools"][0]["position_after_mm"] = serde_json::json!([0.0001, 0.0, 20.0]),
        "representable at output precision",
    );
    check_err(
        &|v| {
            for pair in v["machine"]["controller"]["oem_m_codes"]
                .as_array_mut()
                .unwrap()
            {
                if pair[0] == "tool_change" {
                    pair[1] = "M30".into();
                }
            }
        },
        "builder functions need M codes",
    );
    check_err(
        &|v| {
            v["machine"]["controller"]["rigid_tapping_m29"] = true.into();
            for pair in v["machine"]["controller"]["oem_m_codes"]
                .as_array_mut()
                .unwrap()
            {
                if pair[0] == "flood" {
                    pair[1] = "M29".into();
                }
            }
        },
        "M28/M29 with rigid tapping",
    );
    check_err(
        &|v| {
            v["machine"]["dialect"]["commands"]
                .as_array_mut()
                .unwrap()
                .push(serde_json::json!({"effect": "dwell", "code": "G4"}));
        },
        "x7_dialect",
    );
    // Diagonal XY+Z rapid refused by formatter.
    check_err(
        &|v| {
            v["program"]["events"][4]["motion"]["curve"]["end"] =
                serde_json::json!([5.0, 0.0, 5.0]);
            v["program"]["events"][5]["motion"]["curve"]["start"] =
                serde_json::json!([5.0, 0.0, 5.0]);
        },
        "must be level or straight up/down",
    );
}

/// p.5: G00 moves each axis at its own rate. The formatter refuses to write
/// such a rapid, and the decoder, which shares nothing with it, to read one.
#[test]
fn decoder_refuses_a_rapid_that_moves_xy_and_z_together() {
    let m = machine();
    let ctx = camlib::gcode::decode::Context {
        id: 1,
        operation: "rapid".into(),
        kind: camlib::motion::MoveKind::Rapid,
    };
    for line in ["G00 X5. Y5. Z3.", "G00 X5. Z25.", "G00 Y-1. Z19.999"] {
        let err = ready_for_moves(&m).read_line(line, Some(&ctx)).unwrap_err();
        assert!(err.contains("has no known path"), "{line}: {err}");
    }
    // The motion code left out, as the program writes it.
    let mut d = ready_for_moves(&m);
    d.read_line("G00 Z30.", Some(&ctx)).unwrap();
    assert!(d.read_line("X5. Z25.", Some(&ctx)).is_err());
    // Level, and straight up or down, with or without the words that stay.
    let mut d = ready_for_moves(&m);
    for line in ["G00 X5. Y5.", "G00 X5. Y5. Z25.", "G00 X1. Y2. Z25."] {
        d.read_line(line, Some(&ctx)).unwrap();
    }
}

/// The tool list, the operations' names and the spindle starts come from the
/// events, so an engine begun without them would write another program.
#[test]
fn an_engine_begun_without_its_events_is_refused() {
    let input: Value = serde_json::from_str(INPUT).unwrap();
    let mut header: camlib::motion::Program =
        serde_json::from_value(input["program"].clone()).unwrap();
    header.events.clear();
    let lowering = serde_json::from_value(input["lowering"].clone()).unwrap();
    let err = camlib::gcode::Engine::begin(
        &header,
        machine(),
        Some(lowering),
        "run".into(),
        &AtomicBool::new(false),
    )
    .err()
    .unwrap();
    assert!(err.contains("needs its events before it begins"), "{err}");
}

#[test]
fn lnc_x7_job_replays_and_applies_the_gate() {
    let source = include_str!("../fixtures/posts/rust/lnc-x7-drill.json");
    let result = camlib::post_job::run(source, &AtomicBool::new(false)).unwrap();
    let report: Value = serde_json::from_str(&result).unwrap();
    assert_eq!(report["released"], true);
    assert_eq!(
        report["program"],
        include_str!("../fixtures/posts/rust/lnc-x7-drill.nc")
    );
    assert_eq!(report["motions"], report["posting"]["checked_motions"]);
    assert_eq!(
        report["posting"]["definition"]["post_version"],
        camlib::gcode::post::LNC_X7_VERSION
    );
    assert_eq!(
        report["posting"]["definition"]["decoder_version"],
        camlib::gcode::decode::LNC_X7_VERSION
    );

    let mut input: Value = serde_json::from_str(source).unwrap();
    input["accept"] = serde_json::json!([]);
    let result = camlib::post_job::run(&input.to_string(), &AtomicBool::new(false)).unwrap();
    let report: Value = serde_json::from_str(&result).unwrap();
    assert_eq!(report["released"], false);
    assert!(report["program"].is_null());
    assert_eq!(
        report["refused"]["statuses"],
        serde_json::json!(["unchecked_machine"])
    );
}

#[test]
fn controller_declaration_cannot_be_overridden_by_a_default_post_or_dialect() {
    let cancel = AtomicBool::new(false);
    let mut input: Value = serde_json::from_str(INPUT).unwrap();
    input["post"] = "default".into();
    assert!(
        camlib::gcode::post_program(&input.to_string(), &cancel)
            .unwrap_err()
            .contains("unknown field `post`")
    );
    let mut input: Value = serde_json::from_str(INPUT).unwrap();
    let default: Value =
        serde_json::from_str(include_str!("../fixtures/posts/rust/standalone-rest.json")).unwrap();
    input["machine"]["dialect"] = default["machine"]["dialect"].clone();
    assert!(
        camlib::gcode::post_program(&input.to_string(), &cancel)
            .unwrap_err()
            .contains("x7_dialect")
    );
}

#[test]
fn opt_in_g17_helices_split_and_reject_unverified_planes() {
    let cancel = AtomicBool::new(false);
    let mut input: Value = serde_json::from_str(INPUT).unwrap();
    input["machine"]["helices"] = true.into();
    input["program"]["events"] = serde_json::json!([
        {"kind": "work_offset", "number": 1},
        {"kind": "tool_change", "tool": "flat6", "number": 1, "length_register": 1, "position_after_mm": [0.0, 0.0, 20.0]},
        {"kind": "spindle", "rpm": 6000.0, "direction": "cw"},
        {"kind": "coolant", "mode": "flood"},
        {"kind": "motion", "motion": {"id": 1, "operation": "helix", "tool": "flat6", "kind": "rapid", "curve": {"kind": "line", "start": [0.0, 0.0, 20.0], "end": [5.0, 0.0, 20.0]}}},
        {"kind": "motion", "motion": {"id": 2, "operation": "helix", "tool": "flat6", "kind": "rapid", "curve": {"kind": "line", "start": [5.0, 0.0, 20.0], "end": [5.0, 0.0, 5.0]}}},
        {"kind": "motion", "motion": {"id": 3, "operation": "helix", "tool": "flat6", "kind": "cut", "feed_mm_min": 600.0, "curve": {"kind": "helix", "start": [5.0, 0.0, 5.0], "end": [5.0, 0.0, 3.0], "center": [0.0, 0.0, 5.0], "plane": "xy", "sweep_rad": std::f64::consts::TAU}}},
        {"kind": "motion", "motion": {"id": 4, "operation": "helix", "tool": "flat6", "kind": "cut", "feed_mm_min": 600.0, "curve": {"kind": "helix", "start": [5.0, 0.0, 3.0], "end": [5.0, 0.0, 4.0], "center": [0.0, 0.0, 3.0], "plane": "xy", "sweep_rad": -std::f64::consts::TAU}}},
        {"kind": "motion", "motion": {"id": 5, "operation": "helix", "tool": "flat6", "kind": "cut", "feed_mm_min": 600.0, "curve": {"kind": "helix", "start": [5.0, 0.0, 4.0], "end": [5.0, 0.0, 3.999], "center": [0.0, 0.0, 4.0], "plane": "xy", "sweep_rad": std::f64::consts::TAU}}},
        {"kind": "motion", "motion": {"id": 6, "operation": "helix", "tool": "flat6", "kind": "cut", "feed_mm_min": 600.0, "curve": {"kind": "helix", "start": [5.0, 0.0, 3.999], "end": [15.0, 2.0, 3.999], "center": [10.0, 0.0, 3.999], "plane": "xz", "sweep_rad": std::f64::consts::PI}}},
        {"kind": "motion", "motion": {"id": 7, "operation": "helix", "tool": "flat6", "kind": "retract", "feed_mm_min": 3000.0, "curve": {"kind": "line", "start": [15.0, 2.0, 3.999], "end": [15.0, 2.0, 20.0]}}},
        {"kind": "coolant", "mode": "off"},
        {"kind": "spindle", "rpm": 0.0, "direction": "cw"}
    ]);
    let text = camlib::gcode::post_program(&input.to_string(), &cancel).unwrap();
    let result: Value = serde_json::from_str(&text).unwrap();
    let program = result["program"].as_str().unwrap();
    assert_eq!(result["arc_output"]["native"], 2);
    assert_eq!(result["arc_output"]["lines_machine"], 1);
    assert_eq!(result["arc_output"]["lines_precision"], 1);
    assert!(program.contains("G03 X-5. Y0. Z4. I-5. J0. F600.\nX5. Y0. Z3. I5. J0.\n"));
    assert!(program.contains("G02 X-5. Y0. Z3.5 I-5. J0.\nX5. Y0. Z4. I5. J0.\n"));
    assert!(!program.contains("G18\n"));

    // Direct posting (no lowering) of a G18 helix is refused even with helices=true.
    let mut direct = input.clone();
    direct.as_object_mut().unwrap().remove("lowering");
    direct["program"]["events"] = serde_json::json!([
        {"kind": "work_offset", "number": 1},
        {"kind": "tool_change", "tool": "flat6", "number": 1, "length_register": 1, "position_after_mm": [0.0, 0.0, 20.0]},
        {"kind": "spindle", "rpm": 6000.0, "direction": "cw"},
        {"kind": "coolant", "mode": "flood"},
        {"kind": "motion", "motion": {"id": 1, "operation": "helix", "tool": "flat6", "kind": "rapid", "curve": {"kind": "line", "start": [0.0, 0.0, 20.0], "end": [5.0, 0.0, 20.0]}}},
        {"kind": "motion", "motion": {"id": 2, "operation": "helix", "tool": "flat6", "kind": "rapid", "curve": {"kind": "line", "start": [5.0, 0.0, 20.0], "end": [5.0, 0.0, 5.0]}}},
        {"kind": "motion", "motion": {"id": 3, "operation": "helix", "tool": "flat6", "kind": "cut", "feed_mm_min": 600.0, "curve": {"kind": "helix", "start": [5.0, 0.0, 5.0], "end": [0.0, 1.0, 0.0], "center": [0.0, 0.0, 5.0], "plane": "xz", "sweep_rad": std::f64::consts::FRAC_PI_2}}},
        {"kind": "coolant", "mode": "off"},
        {"kind": "spindle", "rpm": 0.0, "direction": "cw"}
    ]);
    assert!(
        camlib::gcode::post_program(&direct.to_string(), &cancel)
            .unwrap_err()
            .contains("G17")
    );

    // Independent Rust decoder tamper tests: G17 helix with helices=false,
    // G18/G19 helix with helices=true, and >180-degree blocks are all refused.
    let ctx = camlib::gcode::decode::Context {
        id: 1,
        operation: "tamper".into(),
        kind: camlib::motion::MoveKind::Cut,
    };
    let mut m_off = machine();
    m_off.helices = false;
    let mut m_on = machine();
    m_on.helices = true;
    let prep = |m: &Machine| {
        let mut d = ready_for_moves(m);
        d.read_line("G00 Z5.", Some(&ctx)).unwrap();
        d.read_line("G01 X5. Y0. F600.", Some(&ctx)).unwrap();
        d
    };
    assert!(
        prep(&m_off)
            .read_line("G03 X-5. Y0. Z4. I-5. J0. F600.", Some(&ctx))
            .unwrap_err()
            .contains("helices=True")
    );
    let mut d_g18 = prep(&m_on);
    d_g18.read_line("G18", None).unwrap();
    assert!(
        d_g18
            .read_line("G03 X0. Y1. Z0. K0. I-5. F600.", Some(&ctx))
            .unwrap_err()
            .contains("G17")
    );
    let mut d_g19 = prep(&m_on);
    d_g19.read_line("G19", None).unwrap();
    assert!(
        d_g19
            .read_line("G03 X6. Y5. Z0. J0. K-5. F600.", Some(&ctx))
            .unwrap_err()
            .contains("G17")
    );
    assert!(
        prep(&m_on)
            .read_line("G03 X5. Y0. Z4. I-5. J0. F600.", Some(&ctx))
            .unwrap_err()
            .contains("180 degrees per block")
    );
    assert!(
        prep(&m_on)
            .read_line("G03 X5. Y0. I-5. J0. F600.", Some(&ctx))
            .unwrap_err()
            .contains("180 degrees per block")
    );
}
