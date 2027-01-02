//! The Rust default post (issue #120) without Python: the program it posts for
//! a fixture job equals, byte for byte, the program the Python default post
//! wrote for it (fixtures/posts/rust/*.nc, produced by `Job.post_nc`;
//! python/tests/test_rust_post.py keeps the Python side equal to it), and
//! the same gate withholds it.
use camlib::gcode::Machine;
use camlib::gcode::decode::{Context, Decoder};
use camlib::motion::MoveKind;
use serde_json::Value;
use std::sync::atomic::AtomicBool;

const INPUT: &str = include_str!("../fixtures/posts/rust/standalone-rest.json");
const PROGRAM: &str = include_str!("../fixtures/posts/rust/standalone-rest.nc");

fn post(input: &Value) -> Result<Value, String> {
    let report = camlib::post_job::run(&input.to_string(), &AtomicBool::new(false))?;
    Ok(serde_json::from_str(&report).unwrap())
}
fn fixture() -> Value {
    serde_json::from_str(INPUT).unwrap()
}

#[test]
fn g99_and_g98_keep_the_cycle_series_initial_plane_until_cancelled() {
    let mut input = fixture();
    input["machine"]["dialect"]["commands"].as_array_mut().unwrap().push(
        serde_json::json!({"effect":"cycle_return_r","code":"G99"})
    );
    for tool in input["machine"]["tools"].as_array_mut().unwrap() {
        tool["position_after_mm"] = serde_json::json!([0,0,12]);
    }
    let number = input["machine"]["tools"][0]["number"].as_u64().unwrap();
    let length = input["machine"]["tools"][0]["length_register"].as_u64().unwrap();
    let machine: Machine = serde_json::from_value(input["machine"].clone()).unwrap();
    let mut decoder = Decoder::new(&machine, [0.,0.,12.], Default::default()).unwrap();
    let mut prelude: Vec<String> = ["G21","G90","G91.1","G17","G94","G97","G40","G49","G80","G92.1","G61.1","M5","M9","G54"].iter().map(|s| s.to_string()).collect();
    prelude.extend([format!("T{number}"), "M6".into(), format!("G43 H{length}"), "M3 S6000".into(), "M8".into()]);
    decoder.read(&prelude, None).unwrap();
    decoder.validate_initialized().unwrap();
    let mut id = 1;
    for (mode, x, end_z, kinds) in [
        ("G99",8.,11.,vec![MoveKind::Rapid,MoveKind::Rapid,MoveKind::Plunge,MoveKind::Rapid]),
        ("G98",20.,12.,vec![MoveKind::Rapid,MoveKind::Plunge,MoveKind::Rapid]),
        ("G99",8.,11.,vec![MoveKind::Rapid,MoveKind::Rapid,MoveKind::Plunge,MoveKind::Rapid]),
    ] {
        decoder.read(&[mode.into(),format!("G81 X{x} Y8 Z4 R11 F150")],None).unwrap();
        let mut last = None;
        for kind in kinds {
            let events = decoder.read(&[], Some(&Context {id,operation:"holes".into(),kind})).unwrap();
            let camlib::motion::Event::Motion {motion} = &events[0] else {panic!("cycle motion")};
            last = Some(motion.curve.end());
            id += 1;
        }
        assert_eq!(last,Some([x,8.,end_z]));
    }
    decoder.read(&["G80".into()],None).unwrap();
}

#[test]
fn posts_the_python_program_byte_for_byte() {
    let report = post(&fixture()).unwrap();
    assert_eq!(report["released"], true);
    assert_eq!(report["program"].as_str().unwrap(), PROGRAM);
    assert_eq!(report["lines"], PROGRAM.lines().count());
    assert_eq!(report["accepted"], serde_json::json!(["unchecked_machine"]));
    assert_eq!(
        report["unchecked"],
        serde_json::json!(["scene", "material", "machine"])
    );
    assert_eq!(report["machine"]["status"], "unchecked_machine");
    // Every planned motion was decoded back and replayed.
    assert_eq!(report["motions"], report["posting"]["checked_motions"]);
}

#[test]
fn withholds_the_program_unless_findings_are_accepted() {
    let mut input = fixture();
    input["accept"] = serde_json::json!([]);
    let report = post(&input).unwrap();
    assert_eq!(report["released"], false);
    assert!(report["program"].is_null());
    assert_eq!(
        report["refused"]["statuses"],
        serde_json::json!(["unchecked_machine"])
    );
    input["accept"] = serde_json::json!(["everything"]);
    assert!(post(&input).unwrap_err().contains("accept takes"));
}

#[test]
fn the_machine_json_states_every_field_and_is_checked() {
    for (change, message) in [
        ("decimals", "missing field `decimals`"),
        ("rapid_mm_min", "missing field `rapid_mm_min`"),
    ] {
        let mut input = fixture();
        input["machine"].as_object_mut().unwrap().remove(change);
        assert!(post(&input).unwrap_err().contains(message), "{change}");
    }
    let mut input = fixture();
    input["machine"]["decimals"] = 1.into();
    assert!(
        post(&input)
            .unwrap_err()
            .contains("invalid machine output units/precision")
    );
    let mut input = fixture();
    input["machine"]["dialect"]["axes"] = serde_json::json!(["X", "Y", "X"]);
    assert!(
        post(&input)
            .unwrap_err()
            .contains("distinct uppercase letters")
    );
    let mut input = fixture();
    input["manifest"]["turning"] = serde_json::json!({});
    assert!(post(&input).is_err());
}

#[test]
fn a_declared_probing_back_end_is_validated_and_changes_no_other_output() {
    // The dialect states its probing back end (#7); a job without probing
    // posts the same program whatever is declared.
    let mut input = fixture();
    input["machine"]["dialect"]["probing"] = "g38".into();
    let report = post(&input).unwrap();
    assert_eq!(report["program"].as_str().unwrap(), PROGRAM);
    for (probing, feed, switching, message) in [
        ("renishaw", Value::Null, false, "probing must be None"),
        (
            "inspection_plus",
            Value::Null,
            false,
            "probe_fast_feed_mm_min",
        ),
        ("g38", Value::Null, true, "probe_switching exactly"),
        ("inspection_plus", (-1.).into(), false, "positive feed"),
    ] {
        let mut input = fixture();
        let d = &mut input["machine"]["dialect"];
        d["probing"] = probing.into();
        d["probe_fast_feed_mm_min"] = feed;
        d["probe_switching"] = switching.into();
        assert!(post(&input).unwrap_err().contains(message), "{probing}");
    }
    let mut input = fixture();
    input["machine"]["dialect"]
        .as_object_mut()
        .unwrap()
        .remove("probing");
    assert!(
        post(&input)
            .unwrap_err()
            .contains("missing field `probing`")
    );
}

#[test]
fn the_decoder_reads_only_declared_words() {
    let machine = Machine::from_json(fixture()["machine"].clone()).unwrap();
    let mut decoder = Decoder::new(&machine, [0., 0., 8.], Default::default()).unwrap();
    let lines: Vec<String> = [
        "G21", "G90", "G91.1", "G17", "G94", "G97", "G40", "G49", "G80", "G92.1", "G61.1", "M5",
        "M9",
    ]
    .map(String::from)
    .into();
    assert!(
        decoder
            .read(&lines, None)
            .unwrap()
            .iter()
            .all(|e| !matches!(e, camlib::motion::Event::Motion { .. }))
    );
    decoder.validate_initialized().unwrap();
    let context = Context {
        id: 1,
        operation: "op".into(),
        kind: MoveKind::Cut,
    };
    for (line, message) in [
        ("G5 X1", "undeclared controller command"),
        ("G1 X1 Q2 F100", "unused/unsupported NC words"),
        ("G1 X1 X2 F100", "duplicate NC word"),
        (
            "G0 X1",
            "NC motion with unknown attribution/tool/length/offset",
        ),
    ] {
        let error = decoder
            .clone()
            .read(&[line.to_string()], Some(&context))
            .unwrap_err();
        assert!(error.contains(message), "{line}: {error}");
    }
}

#[test]
fn a_work_offset_other_than_the_machine_setups_names_both_and_the_fix() {
    // #549: the program selects G55, the machine setup is on work offset 1.
    let machine = Machine::from_json(fixture()["machine"].clone()).unwrap();
    assert_eq!(machine.work_offset, 1);
    let mut decoder = Decoder::new(&machine, [0., 0., 8.], Default::default()).unwrap();
    let prelude: Vec<String> = [
        "G21", "G90", "G91.1", "G17", "G94", "G97", "G40", "G49", "G80", "G92.1", "G61.1", "M5",
        "M9",
    ]
    .map(String::from)
    .into();
    decoder.read(&prelude, None).unwrap();
    let error = decoder.read(&["G55".to_string()], None).unwrap_err();
    assert!(
        error.contains(
            "NC work offset differs from machine setup: the program selects work offset 2 (G55), the machine setup it is posted for is on work offset 1 (G54); declare the machine setup on work offset 2 (its Machine work_offset), or put the operations on work offset 1 (their work_offset)"
        ),
        "{error}"
    );
}

#[test]
fn only_a_table_machine_needs_measured_tip_positions() {
    // #177: a tool table states the tip after each change only where the
    // machine is declared by it ("table"); a z_home machine derives each tip
    // from the gauge line's home Z and the tool's gauge length.
    let mut machine = fixture()["machine"].clone();
    for tool in machine["tools"].as_array_mut().unwrap() {
        tool["position_after_mm"] = Value::Null;
    }
    machine["tool_change_position_mode"] = "table".into();
    let error = Machine::from_json(machine.clone()).unwrap_err();
    assert!(
        error.contains("position_after_mm") && error.contains("z_home"),
        "{error}"
    );
    machine["tool_change_position_mode"] = "z_home".into();
    machine["tool_change_home_z_mm"] = 80.0.into();
    let machine = Machine::from_json(machine).unwrap();
    let gauge = machine.tools[0].gauge_length_mm;
    let number = machine.tools[0].number;
    let mut decoder = Decoder::new(&machine, [1., 2., 8.], Default::default()).unwrap();
    decoder
        .read(&[format!("T{number}"), "M6".to_string()], None)
        .unwrap();
    let z = 80. - machine.work_to_machine.origin_mm[2] - gauge;
    assert_eq!(decoder.position, [1., 2., z]);
}

#[test]
fn canned_cycles_are_refused_outside_g17() {
    // #183: in G18 LinuxCNC drills along Y; camlib's cycles drill along Z.
    let machine = Machine::from_json(fixture()["machine"].clone()).unwrap();
    let header = [
        "G21", "G90", "G91.1", "G17", "G94", "G97", "G40", "G49", "G80", "G92.1", "G61.1", "M5",
        "M9",
    ]
    .map(String::from);
    for plane in ["G18", "G19"] {
        let mut decoder = Decoder::new(&machine, [0., 0., 8.], Default::default()).unwrap();
        decoder.read(&header, None).unwrap();
        decoder.read(&[plane.to_string()], None).unwrap();
        let error = decoder
            .read(&["G81 X1 Y1 Z-1 R1 F100".to_string()], None)
            .unwrap_err();
        assert!(error.contains("G17"), "{plane}: {error}");
    }
}

/// An explicit program on the fixture machine: arcs in XY, XY, XZ, XZ, YZ and
/// XY again (the planes named per arc).
fn plane_program() -> (Value, Vec<&'static str>) {
    use std::f64::consts::FRAC_PI_2;
    let f = fixture();
    let arc = |id: u64, start: [f64; 3], end: [f64; 3], center: [f64; 3], sweep: f64, plane: &str| {
        serde_json::json!({"kind": "motion", "motion": {
            "id": id, "operation": "arcs", "tool": "mill4", "kind": "cut", "feed_mm_min": 300,
            "curve": {"kind": "arc", "start": start, "end": end, "center": center,
                      "sweep_rad": sweep, "plane": plane}}})
    };
    let events = serde_json::json!([
        {"kind": "work_offset", "number": 1},
        {"kind": "tool_change", "tool": "mill4", "number": 7, "length_register": 9,
         "position_after_mm": [0, 0, 8]},
        {"kind": "spindle", "rpm": 12000, "direction": "cw"},
        {"kind": "motion", "motion": {"id": 1, "operation": "arcs", "tool": "mill4", "kind": "cut",
            "feed_mm_min": 300,
            "curve": {"kind": "line", "start": [0, 0, 8], "end": [5, 0, 8]}}},
        arc(2, [5., 0., 8.], [0., 5., 8.], [0., 0., 8.], FRAC_PI_2, "xy"),
        arc(3, [0., 5., 8.], [5., 0., 8.], [0., 0., 8.], -FRAC_PI_2, "xy"),
        arc(4, [5., 0., 8.], [10., 0., 13.], [10., 0., 8.], FRAC_PI_2, "xz"),
        arc(5, [10., 0., 13.], [5., 0., 8.], [10., 0., 8.], -FRAC_PI_2, "xz"),
        arc(6, [5., 0., 8.], [5., 5., 13.], [5., 5., 8.], -FRAC_PI_2, "yz"),
        arc(7, [5., 5., 13.], [0., 10., 13.], [0., 5., 13.], FRAC_PI_2, "xy"),
    ]);
    let input = serde_json::json!({
        "machine": f["machine"],
        "program": {
            "version": 1, "id": "planes", "revision": "1", "units": "mm", "tolerance_mm": 1e-6,
            "frame": f["frame"], "initial_position_mm": [0, 0, 8],
            "tools": [f["manifest"]["tools"][0]], "events": events,
        },
    });
    (input, vec!["xy", "xy", "xz", "xz", "yz", "xy"])
}

#[test]
fn a_plane_is_selected_once_and_again_only_when_it_changes() {
    // #204: plane selection is modal (G17/G18/G19, modal group 2: LinuxCNC
    // G-code reference, "Modal Groups"), so a plane code per arc is a
    // redundant block.
    let (input, planes) = plane_program();
    let report: Value = serde_json::from_str(
        &camlib::gcode::post_program(&input.to_string(), &AtomicBool::new(false)).unwrap(),
    )
    .unwrap();
    let program = report["program"].as_str().unwrap();
    let lines: Vec<&str> = program.lines().collect();
    let codes: Vec<&str> = lines
        .iter()
        .copied()
        .filter(|l| ["G17", "G18", "G19"].contains(l))
        .collect();
    // The header's G17 covers both XY arcs; then each change, once.
    assert_eq!(codes, ["G17", "G18", "G19", "G17"], "{program}");
    assert_eq!(
        lines.iter().filter(|l| l.starts_with("G2 ") || l.starts_with("G3 ")).count(),
        planes.len(),
        "{program}"
    );

    // The decoder, reading the program alone, has the plane of every arc.
    let machine = Machine::from_json(input["machine"].clone()).unwrap();
    let decode = |lines: &[&str]| -> Result<Vec<&'static str>, String> {
        let mut decoder = Decoder::new(&machine, [0., 0., 8.], Default::default())?;
        let context = Context {
            id: 1,
            operation: "arcs".into(),
            kind: MoveKind::Cut,
        };
        let mut out = vec![];
        for line in lines {
            for event in decoder.read_line(line, Some(&context))? {
                if let camlib::motion::Event::Motion { motion } = event
                    && let camlib::motion::Curve::Arc { plane, .. } = motion.curve
                {
                    out.push(camlib::gcode::decode::plane_name(plane));
                }
            }
        }
        Ok(out)
    };
    assert_eq!(decode(&lines).unwrap(), planes);
    // Without a plane code that changes the plane, the arcs after it are not
    // the planned ones: the block is refused or read in the old plane.
    for code in ["G18", "G19"] {
        let at = lines.iter().position(|l| *l == code).unwrap();
        let mut broken = lines.clone();
        broken.remove(at);
        assert!(decode(&broken).map_or(true, |got| got != planes), "{code}");
    }
    // The last G17 (after the YZ arc) is needed as well.
    let at = lines.iter().rposition(|l| *l == "G17").unwrap();
    let mut broken = lines.clone();
    broken.remove(at);
    assert!(decode(&broken).map_or(true, |got| got != planes));
}

#[test]
fn cam_post_command_reports_on_stdout() {
    use std::io::Write;
    use std::process::{Command, Stdio};
    let mut child = Command::new(env!("CARGO_BIN_EXE_cam-post"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(INPUT.as_bytes())
        .unwrap();
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(report["program"].as_str().unwrap(), PROGRAM);
    let failed = Command::new(env!("CARGO_BIN_EXE_cam-post"))
        .arg("--help")
        .output()
        .unwrap();
    assert_eq!(failed.status.code(), Some(1));
}

/// The fixture's two-tool job on a machine whose tool change leaves the
/// spindle where it stands (#168): `first`/`second` are the gauge lengths of
/// the first and second tool used.
fn in_place(first: f64, second: f64) -> Value {
    let mut input = fixture();
    input["machine"]["tool_change_position_mode"] = "preserve_spindle".into();
    input["manifest"]["tool_change"] = serde_json::json!({"in_place": true});
    for (tool, gauge) in [("mill4", first), ("mill2", second)] {
        for t in input["manifest"]["tools"].as_array_mut().unwrap() {
            if t["id"] == tool {
                t["gauge_length_mm"] = gauge.into();
                t["holders"][0]["z_max_mm"] = gauge.into();
            }
        }
        for t in input["machine"]["tools"].as_array_mut().unwrap() {
            if t["tool"] == tool {
                t["gauge_length_mm"] = gauge.into();
            }
        }
    }
    input
}

#[test]
fn a_tool_change_in_place_moves_the_tip_by_the_gauge_length_difference() {
    // 115 mm then 75 mm: the spindle stays, so the shorter tool's tip is
    // 40 mm higher. The program posts, decodes and replays with that pose.
    let input = in_place(115., 75.);
    let report = post(&input).unwrap();
    assert_eq!(report["released"], true, "{report}");
    assert_eq!(report["motions"], report["posting"]["checked_motions"]);
    let program = report["program"].as_str().unwrap();
    // The first tool stops at X6 Y6 Z8; the second comes down from Z48.
    let after: Vec<&str> = program
        .lines()
        .skip_while(|l| *l != "T8")
        .take(7)
        .collect();
    assert_eq!(
        after,
        [
            "T8",
            "M6",
            "G43 H10",
            "M3 S12000",
            "M8",
            "G0 X5 Y5.375 Z48",
            "G0 X5 Y5.375 Z6.5"
        ]
    );
    // The decoder places each tool from the machine's declaration alone.
    let poses = |mode: &str| {
        let mut machine = input["machine"].clone();
        machine["tool_change_position_mode"] = mode.into();
        let machine = Machine::from_json(machine).unwrap();
        let mut decoder = Decoder::new(&machine, [0., 0., 8.], Default::default()).unwrap();
        let mut poses = vec![];
        for line in program.lines() {
            let context = Context {
                id: 1,
                operation: "op".into(),
                kind: MoveKind::Rapid,
            };
            if line == "T8" {
                // Where the first tool stopped.
                assert_eq!(decoder.position, [6., 6., 8.]);
            }
            for e in decoder.read(&[line.to_string()], Some(&context)).unwrap() {
                if let camlib::motion::Event::ToolChange {
                    tool,
                    position_after_mm,
                    ..
                } = e
                {
                    poses.push((tool, position_after_mm));
                }
            }
            if poses.len() == 2 {
                break;
            }
        }
        poses
    };
    assert_eq!(
        poses("preserve_spindle"),
        [
            ("mill4".to_string(), [0., 0., 8.]),
            ("mill2".to_string(), [6., 6., 48.])
        ]
    );
    assert_eq!(poses("preserve_tip")[1].1, [6., 6., 8.]);
    // The same plan on a machine that keeps the tip is refused before posting.
    let mut other = input.clone();
    other["machine"]["tool_change_position_mode"] = "preserve_tip".into();
    let error = post(&other).unwrap_err();
    assert!(
        error.contains("ToolChangeInPlace") && error.contains("preserve_spindle"),
        "{error}"
    );
    // And a plan that keeps the tip is refused on this machine.
    let mut other = input.clone();
    other["manifest"]
        .as_object_mut()
        .unwrap()
        .remove("tool_change");
    let error = post(&other).unwrap_err();
    assert!(
        error.contains("plan with Setup(tool_change=ToolChangeInPlace())"),
        "{error}"
    );
}

#[test]
fn a_longer_tool_changed_in_place_into_the_stock_is_found() {
    // 75 mm then 115 mm: the first tool stops at Z8, 2 mm above the stock,
    // so the longer tool changed in there would reach 32 mm below Z0.
    let error = post(&in_place(75., 115.)).unwrap_err();
    assert!(
        error.contains("start Z -32 is below clearance_z_mm 8")
            && error.contains("leaves the spindle where it stands")
            && error.contains("40 mm below the Z 8 where mill4 stopped"),
        "{error}"
    );
}

#[test]
fn preserve_spindle_is_refused_where_it_is_not_modelled() {
    let mut machine = in_place(115., 75.)["machine"].clone();
    Machine::from_json(machine.clone()).unwrap();
    machine["work_to_machine"]["z"] = serde_json::json!([0, 1, 0]);
    machine["work_to_machine"]["y"] = serde_json::json!([0, 0, -1]);
    let error = Machine::from_json(machine).unwrap_err();
    assert!(error.contains("work Z axis along machine Z"), "{error}");
}

/// A lathe whose T word moves no axis and whose tool post states only a
/// bound (#421): `preserve_carriage` with `tool_change_tip_within_mm`.
/// fixtures/posts/rust/lathe-regroup.json is the program and machine
/// python/tests/test_rust_post.py posts with both posts.
const LATHE_REGROUP: &str = include_str!("../fixtures/posts/rust/lathe-regroup.json");

#[test]
fn a_t_word_within_a_stated_bound_must_be_followed_by_its_regroup_rapid() {
    let report = camlib::gcode::post_program(LATHE_REGROUP, &AtomicBool::new(false)).unwrap();
    let report: Value = serde_json::from_str(&report).unwrap();
    let program: Vec<String> = report["program"]
        .as_str()
        .unwrap()
        .lines()
        .map(String::from)
        .collect();
    // Each T word, then the rapid of X (a diameter) and Z to the start
    // position (radius 20, z 5): run again, the first one finds the turret
    // with the last tool's tip there.
    let change = program.iter().position(|l| l == "T0404").unwrap();
    assert_eq!(program[change + 1], "G0 X40 Z5");
    let first = program.iter().position(|l| l == "T0203").unwrap();
    assert_eq!(program[first + 1..first + 3], ["G0 X40 Z5", "M3 S800"]);

    // The decoder alone, on the same blocks as far as the T word.
    let input: Value = serde_json::from_str(LATHE_REGROUP).unwrap();
    let machine = Machine::from_json(input["machine"].clone()).unwrap();
    let context = Context {
        id: 1,
        operation: "op".into(),
        kind: MoveKind::Rapid,
    };
    let mut decoder = Decoder::new(&machine, [20., 0., 5.], Default::default()).unwrap();
    let read = |decoder: &mut Decoder, lines: &[String]| {
        decoder
            .read(lines, Some(&context))
            .unwrap_or_else(|e| panic!("{lines:?}: {e}"));
    };
    for line in &program[..first] {
        read(&mut decoder, std::slice::from_ref(line));
    }
    // The first T word alone, or with another block after it, is refused.
    for blocks in [&["T0203"][..], &["T0203", "M3 S800"], &["T0203", "G0 Z5"]] {
        let lines: Vec<String> = blocks.iter().map(|b| b.to_string()).collect();
        let error = decoder.clone().read(&lines, Some(&context)).unwrap_err();
        assert!(
            error.contains("the first T word is followed by the rapid of X and Z to the program's start position, radius 20, z 5 mm"),
            "{blocks:?}: {error}"
        );
    }
    read(&mut decoder, &program[first..first + 2]);
    for line in &program[first + 2..change] {
        read(&mut decoder, std::slice::from_ref(line));
    }
    let after = |blocks: &[&str]| {
        let lines: Vec<String> = blocks.iter().map(|b| b.to_string()).collect();
        decoder.clone().read(&lines, Some(&context))
    };
    // The post's own two blocks: one tool change, complete at the start.
    let events = after(&["T0404", "G0 X40 Z5"]).unwrap();
    assert!(
        matches!(
            events.as_slice(),
            [camlib::motion::Event::ToolChange { tool, position_after_mm, .. }]
                if tool == "t2" && *position_after_mm == [20., 0., 5.]
        ),
        "{events:?}"
    );
    // Anything else after the T word is refused: the position is not known.
    for (blocks, problem) in [
        (&["T0404"][..], "the tool change was written without it"),
        (&["T0404", "G0 X40"], "this block is not that rapid"),
        (&["T0404", "G0 Z5"], "this block is not that rapid"),
        (&["T0404", "G1 X40 Z5 F100"], "this block is not that rapid"),
        (&["T0404", "M3 S600"], "this block is not that rapid"),
        (&["T0404", "M8", "G0 X40 Z5"], "this block is not that rapid"),
        (
            &["T0404", "G0 X30 Z5"],
            "this rapid goes to radius 15, z 5 mm instead",
        ),
    ] {
        let error = after(blocks).unwrap_err();
        assert!(
            error.contains(
                "after the tool change to \"t2\" its tip is only known to be within radius ±5 mm, z ±5 mm"
            ) && error.contains("the start position, radius 20, z 5 mm")
                && error.contains(problem),
            "{blocks:?}: {error}"
        );
    }

    // The machine's declaration: the bound belongs to preserve_carriage and
    // stands in for the offsets there; without it each tool states its own.
    let mut bare = input["machine"].clone();
    bare.as_object_mut()
        .unwrap()
        .remove("tool_change_tip_within_mm");
    let error = Machine::from_json(bare).unwrap_err();
    assert!(
        error.contains("needs each ToolSetting.carriage_to_tip_mm")
            && error.contains("tool_change_tip_within_mm"),
        "{error}"
    );
    let mut table = input["machine"].clone();
    table["tool_change_position_mode"] = "preserve_tip".into();
    assert!(
        Machine::from_json(table)
            .unwrap_err()
            .contains("belongs to tool_change_position_mode \"preserve_carriage\"")
    );
    let mut negative = input["machine"].clone();
    negative["tool_change_tip_within_mm"] = serde_json::json!([-1.0, 5.0]);
    assert!(
        Machine::from_json(negative)
            .unwrap_err()
            .contains("two finite distances")
    );
}

/// The same lathe where the control takes the carriage to a place of its own
/// at every T word: a tool's tip is then within the bound of (60, 80).
fn at_its_own_place() -> Value {
    let mut input: Value = serde_json::from_str(LATHE_REGROUP).unwrap();
    input["machine"]["tool_change_position_mode"] = "machine_position".into();
    input["machine"]["tool_change_tip_at_mm"] = serde_json::json!([60.0, 80.0]);
    input
}

#[test]
fn a_t_word_that_goes_to_a_place_of_its_own_must_be_followed_by_the_rapid_to_the_start() {
    let never = AtomicBool::new(false);
    let input = at_its_own_place();
    let text = |input: &Value| {
        camlib::gcode::post_program(&input.to_string(), &never).map(|report| {
            let report: Value = serde_json::from_str(&report).unwrap();
            report["program"].as_str().unwrap().to_string()
        })
    };
    // Block for block the program of a bound about the last tool.
    let program = text(&input).unwrap();
    assert_eq!(
        program,
        text(&serde_json::from_str(LATHE_REGROUP).unwrap()).unwrap()
    );
    let program: Vec<String> = program.lines().map(String::from).collect();
    let machine = Machine::from_json(input["machine"].clone()).unwrap();
    let context = Context {
        id: 1,
        operation: "op".into(),
        kind: MoveKind::Rapid,
    };
    // Every T word, the first too, owes the rapid of X and Z to the start.
    for (word, tool) in [("T0203", "t1"), ("T0404", "t2")] {
        let mut decoder = Decoder::new(&machine, [20., 0., 5.], Default::default()).unwrap();
        let at = program.iter().position(|l| l == word).unwrap();
        // (A T word and its rapid are read in one call, as the post writes them.)
        let mut i = 0;
        while i < at {
            let n = if program[i].starts_with('T') { 2 } else { 1 };
            decoder.read(&program[i..i + n], Some(&context)).unwrap();
            i += n;
        }
        let after = |blocks: &[&str]| {
            let lines: Vec<String> = blocks.iter().map(|b| b.to_string()).collect();
            decoder.clone().read(&lines, Some(&context))
        };
        let events = after(&[word, "G0 X40 Z5"]).unwrap();
        assert!(
            matches!(
                events.as_slice(),
                [camlib::motion::Event::ToolChange { tool: read, position_after_mm, .. }]
                    if read == tool && *position_after_mm == [20., 0., 5.]
            ),
            "{events:?}"
        );
        for blocks in [
            &[word][..],
            &[word, "G0 X40"],
            &[word, "G0 Z5"],
            &[word, "G1 X40 Z5 F100"],
            &[word, "M3 S600"],
            &[word, "G0 X30 Z5"],
        ] {
            let error = after(blocks).unwrap_err();
            assert!(
                error.contains(&format!("after the tool change to {tool:?}"))
                    && error.contains("±5 mm, z ±5 mm (tool_change_tip_within_mm) of radius 60, z 80 mm")
                    && error.contains("the start position, radius 20, z 5 mm"),
                "{blocks:?}: {error}"
            );
        }
    }

    // The control's place is within its own travel, whatever the bound about
    // it: the program is held to it where it goes itself (X 12..20, Z 2..5).
    let mut travel = at_its_own_place();
    travel["machine"]["tip_travel_mm"] = serde_json::json!([[0., -10., 0.], [20., 10., 5.]]);
    text(&travel).unwrap();
    travel["machine"]["tip_travel_mm"] = serde_json::json!([[0., -10., 0.], [19.9, 10., 5.]]);
    assert!(text(&travel).unwrap_err().contains("travel"));

    // Said whole, and of such a machine only.
    for (key, value, said) in [
        ("tool_change_tip_at_mm", Value::Null, "tool_change_tip_at_mm is (x radius, z)"),
        ("tool_change_tip_within_mm", Value::Null, "camlib assumes neither"),
        (
            "tool_change_position_mode",
            "preserve_carriage".into(),
            "needs it, and only it",
        ),
    ] {
        let mut machine = input["machine"].clone();
        machine[key] = value;
        let error = Machine::from_json(machine).unwrap_err();
        assert!(error.contains(said), "{key}: {error}");
    }
}

#[test]
fn setup_tolerance_bounds_arc_words_and_chord_lowering() {
    // #464: a turning arc (the front corner of the grooved barrel) has exact
    // 3-decimal diameter words within the machine's 0.01 mm tolerance, but
    // none within a 0.001 mm setup tolerance. setup_tolerance_mm bounds both
    // circular_words and chord lowering to min(machine.tolerance_mm, setup).
    let mut input: Value = serde_json::from_str(LATHE_REGROUP).unwrap();
    input["machine"]["tool_change_position_mode"] = "table".into();
    input["machine"]
        .as_object_mut()
        .unwrap()
        .remove("tool_change_tip_within_mm");
    input["machine"]["decimals"] = 3.into();
    input["machine"]["tolerance_mm"] = 0.01.into();
    input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
    input["machine"]["tools"] = serde_json::json!([
        {
            "tool": "t1",
            "number": 1,
            "length_register": 1,
            "gauge_length_mm": 60.0,
            "position_after_mm": [40.0, 0.0, 30.0],
            "diameter_register": null
        }
    ]);
    let tool = input["program"]["tools"][0].clone();
    let end = [13.999680383488716, 0.0, -0.41598721533954863];
    input["program"] = serde_json::json!({
        "version": 1,
        "id": "lathe-arc-tol",
        "revision": "r1",
        "units": "mm",
        "tolerance_mm": 1e-5,
        "frame": input["program"]["frame"],
        "initial_position_mm": [40.0, 0.0, 30.0],
        "tools": [tool],
        "events": [
            {"kind": "work_offset", "number": 1},
            {"kind": "tool_change", "tool": "t1", "number": 1, "length_register": 1, "position_after_mm": [40.0, 0.0, 30.0]},
            {"kind": "spindle", "rpm": 1500.0, "direction": "cw"},
            {"kind": "coolant", "mode": "flood"},
            {"kind": "motion", "motion": {"id": 1, "operation": "finish", "tool": "t1", "curve": {"kind": "line", "start": [40.0, 0.0, 30.0], "end": [13.6, 0.0, 0.0]}, "feed_mm_min": null, "kind": "rapid"}},
            {"kind": "motion", "motion": {"id": 2, "operation": "finish", "tool": "t1", "curve": {"kind": "arc", "start": [13.6, 0.0, 0.0], "end": end, "center": [13.6, 0.0, -0.4], "sweep_rad": 1.6107750139181867, "plane": "xz"}, "feed_mm_min": 150.0, "kind": "cut"}},
            {"kind": "motion", "motion": {"id": 3, "operation": "finish", "tool": "t1", "curve": {"kind": "line", "start": end, "end": [40.0, 0.0, 30.0]}, "feed_mm_min": null, "kind": "rapid"}},
            {"kind": "spindle", "rpm": 0.0, "direction": "cw"},
            {"kind": "coolant", "mode": "off"}
        ]
    });
    let cancel = AtomicBool::new(false);
    let run = |v: &Value| camlib::gcode::post_program(&v.to_string(), &cancel);

    // Without setup_tolerance_mm (or with setup >= machine), the arc is written
    // as G3 and output is byte-identical.
    let bare: Value = serde_json::from_str(&run(&input).unwrap()).unwrap();
    let bare_nc = bare["program"].as_str().unwrap();
    assert!(bare_nc.contains("G3 X28.004 Z-0.416"), "{bare_nc}");
    for tol in [0.01, 0.02] {
        let mut same = input.clone();
        same["setup_tolerance_mm"] = tol.into();
        let out: Value = serde_json::from_str(&run(&same).unwrap()).unwrap();
        assert_eq!(out["program"].as_str().unwrap(), bare_nc);
    }

    // With setup_tolerance_mm = 0.001 and no lowering: refused at posting by name.
    let mut tight = input.clone();
    tight["setup_tolerance_mm"] = 0.001.into();
    let error = run(&tight).unwrap_err();
    assert!(
        error.contains("setup's tolerance_mm (0.001 mm)")
            && error.contains("native_arcs=true")
            && error.contains("decimals 4")
            && error.contains("larger setup tolerance_mm"),
        "{error}"
    );

    // Lowered (default chord_tolerance_mm 0.0025): with native_arcs the arc is
    // written as shorter arcs that have words within 0.001 mm; without, it
    // becomes checked lines. chord_tolerance_mm is capped to 0.0005 either way.
    let mut lowered = tight.clone();
    lowered["lowering"] = serde_json::json!({
        "chord_tolerance_mm": 0.0025,
        "max_segments_per_source": 1_000_000,
        "max_total_segments": 10_000_000,
        "native_arcs": true
    });
    let out: Value = serde_json::from_str(&run(&lowered).unwrap()).unwrap();
    assert_eq!(out["arc_output"]["native"], 1);
    let arcs = |o: &Value| {
        let nc = o["program"].as_str().unwrap();
        nc.lines().filter(|l| l.contains(" I") || l.contains(" K")).count()
    };
    assert!(arcs(&out) > 1, "{out}");
    lowered["lowering"]["native_arcs"] = false.into();
    let lines: Value = serde_json::from_str(&run(&lowered).unwrap()).unwrap();
    assert_eq!(lines["arc_output"]["lines_policy"], 1);
    assert_eq!(arcs(&lines), 0);
    assert_eq!(
        lines["chunks"][0]["lowering_policy"]["chord_tolerance_mm"],
        0.0005
    );
    assert_eq!(
        out["chunks"][0]["lowering_policy"]["chord_tolerance_mm"],
        0.0005
    );
    assert!(!lines["program"].as_str().unwrap().contains("G3 "));

    // The arc's end cannot lie on the controller grid within 0.00005 mm.
    // Checking only mathematical chord sag accepts these rounded segments.
    let mut unrepresentable = lowered.clone();
    unrepresentable["setup_tolerance_mm"] = 0.00005.into();
    let error = run(&unrepresentable).unwrap_err();
    assert!(error.contains("continuous lowering error"), "{error}");

    // Invalid setup_tolerance_mm or chord_tolerance_mm > machine.tolerance_mm / 2 is refused.
    for bad in [0.0, -0.001, 0.5] {
        let mut invalid = input.clone();
        invalid["setup_tolerance_mm"] = bad.into();
        let err = run(&invalid).unwrap_err();
        assert!(err.contains("setup_tolerance_mm"), "{err}");
    }
    let mut bad_chord = lowered.clone();
    bad_chord["lowering"]["chord_tolerance_mm"] = 0.006.into();
    let err = run(&bad_chord).unwrap_err();
    assert!(
        err.contains("at most half the output tolerance_mm"),
        "{err}"
    );
}

#[test]
fn a_dwell_under_a_beam_fired_by_m4_is_refused_written_and_read() {
    // #488. A beam fired with M4 (beam_effect "spindle_ccw") is GRBL's
    // dynamic laser power: "When not in motion, M4 dynamic mode turns off
    // the laser" (Grbl v1.1 Laser Mode). A pierce delay written as a G4
    // after it dwells with the beam off. The default post refuses to write
    // one and the decoder refuses to read one; under M3 the beam stays on
    // and the same blocks are read as before.
    use camlib::gcode::post::{DefaultPost, Hook};
    use camlib::motion::Event;
    let laser = |effect: &str| {
        let mut machine = fixture()["machine"].clone();
        machine["dialect"]["beam_s_max"] = 1000.into();
        machine["dialect"]["beam_effect"] = effect.into();
        Machine::from_json(machine).unwrap()
    };
    let read = |effect: &str, blocks: &[&str]| {
        let machine = laser(effect);
        let tool = machine.tools[0].clone();
        let mut decoder =
            Decoder::new(&machine, [0., 0., 8.], [tool.tool.clone()].into()).unwrap();
        let mut prelude: Vec<String> = [
            "G21", "G90", "G91.1", "G17", "G94", "G97", "G40", "G49", "G80", "G92.1", "G61.1",
            "M5", "M9", "G54",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        prelude.extend([
            format!("T{}", tool.number),
            "M6".into(),
            format!("G43 H{}", tool.length_register),
        ]);
        decoder.read(&prelude, None).unwrap();
        let blocks: Vec<String> = blocks.iter().map(|s| s.to_string()).collect();
        decoder.read(&blocks, None)
    };
    // Read: the beam's state during the dwell decides.
    let error = read("spindle_ccw", &["M4 S1000", "G4 P0.2"]).unwrap_err();
    assert!(
        error.contains("dwell 0.2 s with the beam fired by M4")
            && error.contains("off while the machine stands still")
            && error.contains("pierce_delay_s=0"),
        "{error}"
    );
    let events = read("spindle_cw", &["M3 S1000", "G4 P0.2"]).unwrap();
    assert!(matches!(
        events[..],
        [
            Event::Beam { power_percent },
            Event::Dwell { seconds }
        ] if power_percent == 100. && seconds == 0.2
    ));
    // With the beam off again a dwell is an ordinary one.
    let events = read("spindle_ccw", &["M4 S1000", "M5", "G4 P0.2"]).unwrap();
    assert!(matches!(events[..], [_, _, Event::Dwell { .. }]));

    // Written: the same refusal, before any block.
    let write = |effect: &str, events: &[Event]| {
        let mut post = DefaultPost::new(laser(effect));
        let mut lines = vec![];
        for event in events {
            lines.extend(post.call(Hook::Event(event), 8)?);
        }
        Ok::<_, String>(lines)
    };
    let on = Event::Beam { power_percent: 100. };
    let off = Event::Beam { power_percent: 0. };
    let dwell = Event::Dwell { seconds: 0.2 };
    let error = write("spindle_ccw", &[on.clone(), dwell.clone()]).unwrap_err();
    assert!(
        error.contains("dwell 0.2 s with the beam fired by M4")
            && error.contains("examples/grbl_post.py"),
        "{error}"
    );
    assert_eq!(
        write("spindle_cw", &[on.clone(), dwell.clone()]).unwrap(),
        ["M3 S1000", "G4 P0.2"]
    );
    assert_eq!(
        write("spindle_ccw", &[on, off, dwell]).unwrap(),
        ["M4 S1000", "M5", "G4 P0.2"]
    );
}

/// The fixture's machine as a laser, with changes to its dialect, and its
/// tool's program prelude.
fn laser_machine(changes: Value) -> (Value, Vec<String>) {
    let mut machine = fixture()["machine"].clone();
    let dialect = &mut machine["dialect"];
    dialect["beam_s_max"] = 1000.into();
    for command in dialect["commands"].as_array_mut().unwrap() {
        if command["effect"] == "exact_stop" {
            command["code"] = "G61".into();
        }
    }
    for (key, value) in changes.as_object().unwrap() {
        if key == "commands" {
            dialect["commands"]
                .as_array_mut()
                .unwrap()
                .extend(value.as_array().unwrap().iter().cloned());
        } else {
            dialect[key] = value.clone();
        }
    }
    let tool = &machine["tools"][0];
    let mut prelude: Vec<String> = [
        "G21", "G90", "G91.1", "G17", "G94", "G97", "G40", "G49", "G80", "G92.1", "G61", "M5",
        "M9", "G54",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    prelude.extend([
        format!("T{}", tool["number"]),
        "M6".into(),
        format!("G43 H{}", tool["length_register"]),
    ]);
    (machine, prelude)
}
fn analog(delay: Value) -> Value {
    serde_json::json!({
        "beam_power_moving": "analog_output", "beam_power_output": 2, "beam_power_output_max": 10.,
        "beam_power_delay_s": delay,
        "commands": [{"effect": "beam_power_synchronized", "code": "M67"},
                     {"effect": "beam_power_immediate", "code": "M68"}]
    })
}

#[test]
fn a_power_change_on_the_move_is_written_and_read_as_the_control_documents_it() {
    // #305. GRBL 1.1 takes S in the block of a move without stopping (laser
    // mode); LinuxCNC sets an output with M67 at the start of the next move,
    // and with M68 at once.
    use camlib::gcode::post::{DefaultPost, Hook};
    use camlib::motion::{Curve, Event, Motion};
    let tool = fixture()["machine"]["tools"][0]["tool"].as_str().unwrap().to_string();
    let start = [0., 0., 8.];
    let motion = |id: u64, from: f64, to: f64, kind: MoveKind| Event::Motion {
        motion: Motion {
            id,
            operation: "cut".into(),
            tool: tool.clone(),
            kind,
            curve: Curve::Line { start: [from, 0., 8.], end: [to, 0., 8.] },
            feed_mm_min: Some(600.),
            axis: Default::default(),
        },
    };
    let power = |power_percent: f64| Event::BeamPower { power_percent };
    let beam = |power_percent: f64| Event::Beam { power_percent };
    // A sweep over one edge, and a fired beam brought down for a corner.
    let events = [
        power(0.),
        motion(1, 0., 5., MoveKind::Rapid),
        power(80.),
        motion(2, 5., 9., MoveKind::Cut),
        power(0.),
        motion(3, 9., 14., MoveKind::Rapid),
        beam(0.),
        beam(50.),
        power(12.5),
        motion(4, 14., 20., MoveKind::Cut),
        beam(0.),
    ];
    // What each event's blocks are, and that they read back as the events:
    // where the word is the move's, the change is read with the move.
    let round_trip = |changes: Value| {
        let (machine, prelude) = laser_machine(changes);
        let machine = Machine::from_json(machine).unwrap();
        let mut post = DefaultPost::new(machine.clone());
        let mut decoder = Decoder::new(&machine, start, [tool.clone()].into()).unwrap();
        decoder.read(&prelude, None).unwrap();
        let mut lines = vec![];
        let mut read = vec![];
        for event in &events {
            post.position_mm = Some(decoder.position);
            let blocks = post.call(Hook::Event(event), 8).unwrap();
            let context = match event {
                Event::Motion { motion } => Some(Context {
                    id: motion.id,
                    operation: motion.operation.clone(),
                    kind: motion.kind,
                }),
                _ => None,
            };
            read.extend(decoder.read(&blocks, context.as_ref()).unwrap());
            lines.extend(blocks);
        }
        assert_eq!(read, events);
        lines
    };
    assert_eq!(
        round_trip(serde_json::json!({"beam_power_moving": "speed_word"})),
        [
            "M3 S0",
            "G1 X5 Y0 Z8 F600",
            "G1 X9 Y0 Z8 F600 S800",
            "G1 X14 Y0 Z8 F600 S0",
            "M5",
            "M3 S500",
            "G1 X20 Y0 Z8 F600 S125",
            "M5",
        ]
    );
    assert_eq!(
        round_trip(analog(0.001.into())),
        [
            "M68 E2 Q0",
            "M3 S1000",
            "G1 X5 Y0 Z8 F600",
            "M67 E2 Q8",
            "G1 X9 Y0 Z8 F600",
            "M67 E2 Q0",
            "G1 X14 Y0 Z8 F600",
            "M5",
            "M68 E2 Q5",
            "M3 S1000",
            "M67 E2 Q1.25",
            "G1 X20 Y0 Z8 F600",
            "M5",
        ]
    );
    // A control that documents no such change writes none.
    let (machine, prelude) = laser_machine(serde_json::json!({}));
    let machine = Machine::from_json(machine).unwrap();
    let error = DefaultPost::new(machine.clone())
        .call(Hook::Event(&power(0.)), 8)
        .unwrap_err();
    assert!(error.contains("beam_power_moving") && error.contains("fly_cut"), "{error}");
    let cut = Context { id: 9, operation: "cut".into(), kind: MoveKind::Cut };
    let read = |machine: &Machine, prelude: &[String], blocks: &[&str]| {
        let mut decoder = Decoder::new(machine, start, [tool.clone()].into()).unwrap();
        decoder.read(prelude, None)?;
        let blocks: Vec<String> = blocks.iter().map(|s| s.to_string()).collect();
        decoder.read(&blocks, Some(&cut))
    };
    // Nor is one read: S in a move, or a beam fired at S0.
    assert!(read(&machine, &prelude, &["M3 S500", "G1 X5 F600 S100"]).is_err());
    assert!(read(&machine, &prelude, &["M3 S0"]).is_err());
    // What the documented forms do not allow is refused when read.
    let (machine, prelude) = laser_machine(serde_json::json!({"beam_power_moving": "speed_word"}));
    let machine = Machine::from_json(machine).unwrap();
    for (blocks, message) in [
        (vec!["G1 X5 F600 S100"], "fired or armed"),
        (vec!["M3 S500", "G0 X5 S100"], "fed move"),
        (vec!["M3 S500", "G1 X5 F600 S1001"], "0..beam_s_max"),
        // Armed dark is not off: the program cannot end so.
        (vec!["M3 S0", "G49", "M2"], "program end requires stopped spindle"),
    ] {
        let error = read(&machine, &prelude, &blocks).unwrap_err();
        assert!(error.contains(message), "{blocks:?}: {error}");
    }
    assert!(read(&machine, &prelude, &["M3 S0", "M5", "G49", "M2"]).is_ok());
    let (machine, prelude) = laser_machine(analog(0.001.into()));
    let machine = Machine::from_json(machine).unwrap();
    for (blocks, message) in [
        (vec!["M3 S1000"], "before its analog output is set"),
        (vec!["M68 E2 Q5", "M3 S500"], "0..beam_s_max"),
        (vec!["M67 E2 Q5"], "in step with the motion"),
        (vec!["M68 E2 Q5", "M3 S1000", "M68 E2 Q0"], "only with the beam off"),
        (vec!["M68 E1 Q5"], "beam_power_output"),
        (vec!["M68 E2 Q11"], "0..beam_power_output_max"),
        // After the beam goes off its power is stated again.
        (vec!["M68 E2 Q5", "M3 S1000", "M5", "M3 S1000"], "before its analog output is set"),
    ] {
        let error = read(&machine, &prelude, &blocks).unwrap_err();
        assert!(error.contains(message), "{blocks:?}: {error}");
    }
}

#[test]
fn how_the_power_changes_on_the_move_is_declared_whole() {
    let error = |changes: Value| Machine::from_json(laser_machine(changes).0).err().unwrap();
    assert!(Machine::from_json(laser_machine(analog(0.001.into())).0).is_ok());
    assert!(error(serde_json::json!({"beam_power_moving": "m67"})).contains("beam_power_moving must be"));
    assert!(error(serde_json::json!({"beam_power_moving": "speed_word", "beam_s_max": null})).contains("beam_s_max"));
    assert!(error(serde_json::json!({"beam_power_output": 1})).contains("analog_output"));
    assert!(error(analog(Value::Null)).contains("servo period"));
    assert!(error(analog(2.into())).contains("0..1 s"));
    let mut no_codes = analog(0.001.into());
    no_codes["commands"] = serde_json::json!([]);
    assert!(error(no_codes).contains("beam_power_synchronized='M67'"));
    // A path mode that stops at every block cannot carry a change on the move.
    let mut stops = laser_machine(serde_json::json!({"beam_power_moving": "speed_word"})).0;
    for command in stops["dialect"]["commands"].as_array_mut().unwrap() {
        if command["effect"] == "exact_stop" {
            command["code"] = "G61.1".into();
        }
    }
    assert!(Machine::from_json(stops).err().unwrap().contains("G61"));
}

/// The lathe fixture with a 1/2-13 UNC pass (lead 1/13 inch) in inch
/// output at 4 decimals, the lead word K at `lead_decimals` (#493).
fn inch_thread(lead_decimals: Option<u32>) -> Value {
    let mut input: Value = serde_json::from_str(LATHE_REGROUP).unwrap();
    let machine = &mut input["machine"];
    machine["dialect"]["commands"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"effect": "thread_synchronized", "code": "G33"}));
    machine["output_units"] = "inch".into();
    if let Some(places) = lead_decimals {
        machine["thread_lead_decimals"] = places.into();
    }
    let lead = 25.4 / 13.;
    let events = input["program"]["events"].as_array_mut().unwrap();
    let motion = |id: u64, start: [f64; 3], end: [f64; 3], feed: Option<f64>, kind: &str| {
        serde_json::json!({"kind": "motion", "motion": {"id": id, "operation": "thread", "tool": "t2",
            "curve": {"kind": "line", "start": start, "end": end}, "feed_mm_min": feed, "kind": kind}})
    };
    let last = events.pop().unwrap();
    events.truncate(events.len() - 2);
    events.extend([
        motion(5, [20., 0., 5.], [20., 0., 3.], None, "rapid"),
        motion(6, [20., 0., 3.], [20., 0., -10.], Some(lead * 600.), "thread"),
        motion(7, [20., 0., -10.], [25., 0., -10.], None, "rapid"),
        motion(8, [25., 0., -10.], [25., 0., 5.], None, "rapid"),
        motion(9, [25., 0., 5.], [20., 0., 5.], None, "rapid"),
        last,
    ]);
    input
}

#[test]
fn a_thread_lead_is_written_to_the_decimals_the_control_reads_it_to() {
    // FANUC lathes at IS-B read the G32 lead to 6 inch decimals, their axis
    // words to 4 (B-64604EN-1/01, Table 3.2 (a)): 1/13 inch is K0.076923,
    // within 0.000002 mm of the lead asked.
    let report = camlib::gcode::post_program(
        &inch_thread(Some(6)).to_string(),
        &AtomicBool::new(false),
    )
    .unwrap();
    let report: Value = serde_json::from_str(&report).unwrap();
    let program = report["program"].as_str().unwrap();
    let line = program.lines().find(|l| l.starts_with("G33")).unwrap();
    assert_eq!(line, "G33 X1.5748 Z-0.3937 K0.076923", "{program}");
    // At the axis words' 4 decimals the word is K0.0769, a lead 0.03 % short:
    // refused, naming the declaration that writes the real one.
    let error =
        camlib::gcode::post_program(&inch_thread(None).to_string(), &AtomicBool::new(false))
            .unwrap_err();
    assert!(
        error.contains("is written K0.0769")
            && error.contains("a thread of another lead")
            && error.contains("Machine.thread_lead_decimals"),
        "{error}"
    );
    // Fewer than the axis words' decimals, or more than nine: not a
    // control's lead word.
    for places in [3, 10] {
        let error = Machine::from_json(inch_thread(Some(places))["machine"].clone()).unwrap_err();
        assert!(error.contains("thread_lead_decimals"), "{places}: {error}");
    }
}

#[test]
fn arc_piece_search_regressions_issue_895() {
    use std::f64::consts::{PI, TAU};

    let make_input = |curve: Value, end: [f64; 3], geom_tol: f64| -> Value {
        let f = fixture();
        let mut events = vec![
            serde_json::json!({"kind": "work_offset", "number": 1}),
            serde_json::json!({"kind": "tool_change", "tool": "mill4", "number": 7, "length_register": 9,
             "position_after_mm": [0., 0., 8.]}),
            serde_json::json!({"kind": "spindle", "rpm": 12000., "direction": "cw"}),
            serde_json::json!({"kind": "motion", "motion": {"id": 1, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200.,
                "curve": {"kind": "line", "start": [0., 0., 8.], "end": [5., 0., 3.]}}}),
            serde_json::json!({"kind": "motion", "motion": {"id": 2, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200., "curve": curve}}),
        ];
        if end != [5., 0., 3.] {
            events.push(serde_json::json!({"kind": "motion", "motion": {"id": 3, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200.,
                "curve": {"kind": "line", "start": end, "end": [5., 0., 3.]}}}));
        }
        serde_json::json!({
            "machine": f["machine"],
            "program": {
                "version": 1, "id": "issue-895", "revision": "1", "units": "mm",
                "tolerance_mm": geom_tol, "frame": f["frame"],
                "initial_position_mm": [0., 0., 8.],
                "tools": [f["manifest"]["tools"][0]], "events": events,
            },
        })
    };
    let run = |input: &Value| -> Value {
        let raw = camlib::gcode::post_program(&input.to_string(), &AtomicBool::new(false)).unwrap();
        serde_json::from_str(&raw).unwrap()
    };

    // 1. 5 mm semicircle, 150-degree machine limit, 3 decimals, zero radius tolerance,
    //    0.001 mm output tolerance: must find the 2-arc equal split for both chord budgets.
    for chord_tol in [0.0001, 0.0005] {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [-5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": PI
            }),
            [-5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.001.into();
        input["machine"]["max_sweep_rad"] = 150_f64.to_radians().into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": chord_tol,
            "max_segments_per_source": 1000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(arc_lines, 2, "chord_tol={chord_tol}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }

    // 2. 256-turn helix, 180-degree machine limit, max_segments_per_source=600 -> 512 native blocks.
    {
        let mut input = make_input(
            serde_json::json!({
                "kind": "helix", "start": [5., 0., 3.], "end": [5., 0., -22.6],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": 256. * TAU
            }),
            [5., 0., -22.6],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.01.into();
        input["machine"]["max_sweep_rad"] = PI.into();
        input["machine"]["helices"] = true.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0025,
            "max_segments_per_source": 600,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let helix_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(helix_lines, 512);
        assert_eq!(report["arc_output"]["native"], 1);
    }

    // 3. 45.52-degree arc with endpoint gap at 3 decimals and 0.001 mm tolerance:
    //    must reserve endpoint_gap so accepted pieces never fail certification.
    {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [3.503301, 3.567475, 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": 45.52_f64.to_radians()
            }),
            [3.503301, 3.567475, 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.001.into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0005,
            "max_segments_per_source": 1000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        assert!(report["program"].as_str().is_some());
    }
    // Larger endpoint gap where no split native piece fits within tol - gap:
    // falls back cleanly to certified lines instead of failing certification.
    {
        let angle = 45.52_f64.to_radians();
        let end = [5. * angle.cos() + 0.0006, 5. * angle.sin() + 0.0005, 3.];
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": end,
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": angle
            }),
            end,
            0.001,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.002.into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0001,
            "max_segments_per_source": 1000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        assert_eq!(report["arc_output"]["lines_precision"], 1);
        assert_eq!(report["arc_output"]["native"], 0);
    }

    // 4. 0.05 rad arc, 0.03 rad machine limit, 1 permitted segment -> lines_machine.
    {
        let end = [5. * 0.05_f64.cos(), 5. * 0.05_f64.sin(), 3.];
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": end,
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": 0.05
            }),
            end,
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.01.into();
        input["machine"]["max_sweep_rad"] = 0.03.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0025,
            "max_segments_per_source": 1,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        assert_eq!(report["arc_output"]["lines_machine"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
        assert_eq!(report["arc_output"]["native"], 0);
    }

    // 5. 5 mm full circle, 42-degree sweep limit, 3 decimals, 0.002 mm tol,
    //    0.0001 mm chord tol: equal candidates must not starve the 10-arc DFS.
    for budget in [10u64, 600] {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": TAU
            }),
            [5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.002.into();
        input["machine"]["max_sweep_rad"] = 42_f64.to_radians().into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0001,
            "max_segments_per_source": budget,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(arc_lines, 10, "budget={budget}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }

    // 6. 5 mm semicircle, 90-degree sweep limit, 9 decimals, minimum 1e-9 mm
    //    tolerance: fp endpoint gap (6.12e-16) must not reject valid native arcs.
    {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [-5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": PI
            }),
            [-5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 9.into();
        input["machine"]["tolerance_mm"] = 1e-9.into();
        input["machine"]["max_sweep_rad"] = 90_f64.to_radians().into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 5e-10,
            "max_segments_per_source": 1000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(arc_lines, 2, "{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }

    // 7. 5 mm full circle, 110-degree sweep limit, 3 decimals, zero radius tol,
    //    0.005 mm output tol: reserved equal-split fallback finds 4 equal 90-deg arcs.
    for budget in [4u64, 600] {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": TAU
            }),
            [5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.005.into();
        input["machine"]["max_sweep_rad"] = 110_f64.to_radians().into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0001,
            "max_segments_per_source": budget,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(arc_lines, 4, "budget={budget}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }

    // 8. Monotonicity in max_segments_per_source: 2 mm full circle, 66-degree
    //    limit, 3 decimals, 0.002 mm tol, 0.0001 mm chord tol -> identical 7
    //    native arcs for budgets 7, 8, 9, and 600.
    {
        let mut expected_program: Option<String> = None;
        for budget in [7u64, 8, 9, 600] {
            let f = fixture();
            let events = serde_json::json!([
                {"kind": "work_offset", "number": 1},
                {"kind": "tool_change", "tool": "mill4", "number": 7, "length_register": 9,
                 "position_after_mm": [0., 0., 8.]},
                {"kind": "spindle", "rpm": 12000., "direction": "cw"},
                {"kind": "motion", "motion": {"id": 1, "operation": "arcs", "tool": "mill4", "kind": "cut",
                    "feed_mm_min": 1200.,
                    "curve": {"kind": "line", "start": [0., 0., 8.], "end": [2., 0., 3.]}}},
                {"kind": "motion", "motion": {"id": 2, "operation": "arcs", "tool": "mill4", "kind": "cut",
                    "feed_mm_min": 1200.,
                    "curve": {"kind": "arc", "start": [2., 0., 3.], "end": [2., 0., 3.],
                              "center": [0., 0., 3.], "plane": "xy", "sweep_rad": TAU}}},
            ]);
            let mut input = serde_json::json!({
                "machine": f["machine"],
                "program": {
                    "version": 1, "id": "issue-895-mono", "revision": "1", "units": "mm",
                    "tolerance_mm": 1e-6, "frame": f["frame"],
                    "initial_position_mm": [0., 0., 8.],
                    "tools": [f["manifest"]["tools"][0]], "events": events,
                },
            });
            input["machine"]["decimals"] = 3.into();
            input["machine"]["tolerance_mm"] = 0.002.into();
            input["machine"]["max_sweep_rad"] = 66_f64.to_radians().into();
            input["lowering"] = serde_json::json!({
                "chord_tolerance_mm": 0.0001,
                "max_segments_per_source": budget,
                "max_total_segments": 10000,
                "native_arcs": true
            });
            let report = run(&input);
            let program = report["program"].as_str().unwrap();
            let arc_lines = program
                .lines()
                .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
                .count();
            assert_eq!(arc_lines, 7, "budget={budget}:\n{program}");
            assert_eq!(report["arc_output"]["native"], 1);
            if let Some(prev) = &expected_program {
                assert_eq!(program, prev.as_str(), "budget={budget} diverged");
            } else {
                expected_program = Some(program.to_string());
            }
        }
    }

    // 9. Intermediate equal subdivision after unequal pieces: 5 mm full circle,
    //    39-degree limit, 3 decimals, zero radius tol, 0.001 mm tol -> 11 native arcs.
    for budget in [11u64, 600] {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": TAU
            }),
            [5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.001.into();
        input["machine"]["max_sweep_rad"] = 39_f64.to_radians().into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0001,
            "max_segments_per_source": budget,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(arc_lines, 11, "budget={budget}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
    }

    // 10. 1,000-turn helix at 180 deg, 9 decimals, 1e-9 mm tol, 2,000-segment
    //     budget -> 2,000 certified native helix blocks without fp drift.
    {
        let mut input = make_input(
            serde_json::json!({
                "kind": "helix", "start": [5., 0., 3.], "end": [5., 0., -97.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": 1000. * TAU
            }),
            [5., 0., -97.],
            1e-6,
        );
        input["machine"]["decimals"] = 9.into();
        input["machine"]["tolerance_mm"] = 1e-9.into();
        input["machine"]["max_sweep_rad"] = PI.into();
        input["machine"]["helices"] = true.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 5e-10,
            "max_segments_per_source": 2000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let helix_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(helix_lines, 2000);
        assert_eq!(report["arc_output"]["native"], 1);
    }

    // 11. Longest-first preference: 5 mm semicircle, 118-degree limit, 3 decimals,
    //     zero radius tol, 0.001 mm tol -> 90 + 90 deg (through X0 Y5), not 73.74 + 106.26.
    {
        let mut input = make_input(
            serde_json::json!({
                "kind": "arc", "start": [5., 0., 3.], "end": [-5., 0., 3.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": PI
            }),
            [-5., 0., 3.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.001.into();
        input["machine"]["max_sweep_rad"] = 118_f64.to_radians().into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0001,
            "max_segments_per_source": 1000,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let arc_lines: Vec<&str> = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .collect();
        assert_eq!(arc_lines.len(), 2, "{program}");
        assert!(
            arc_lines[0].contains("X0") && arc_lines[0].contains("Y5"),
            "expected 90+90 longest-first split, got {arc_lines:?}"
        );
    }

    // 12. Equal-angle branches must not starve a valid pure 32-step split:
    //     25-turn helix, 210-degree max sweep, 3 decimals, zero radius tol,
    //     0.01 mm tol, 0.0025 mm chord tol -> 44 certified native blocks for
    //     budgets 44, 600, and 10,000.
    for budget in [44u64, 600, 10_000] {
        let mut input = make_input(
            serde_json::json!({
                "kind": "helix", "start": [5., 0., 3.], "end": [5., 0., -2.],
                "center": [0., 0., 3.], "plane": "xy", "sweep_rad": 25. * TAU
            }),
            [5., 0., -2.],
            1e-6,
        );
        input["machine"]["decimals"] = 3.into();
        input["machine"]["tolerance_mm"] = 0.01.into();
        input["machine"]["max_sweep_rad"] = 210_f64.to_radians().into();
        input["machine"]["helices"] = true.into();
        input["machine"]["dialect"]["radius_tolerance_mm"] = 0.0.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0025,
            "max_segments_per_source": budget,
            "max_total_segments": 20_000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let helix_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(helix_lines, 44, "budget={budget}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }

    // 13. Snapping 0.6000000000000001 -> 0.6 on a 2.5-turn helix at 2 decimals
    //     crosses a Z rounding tie; the unmodified pure 32-step fallback must
    //     still run even when retries remain (5 native blocks for budget 5 & 6).
    for budget in [5u64, 6] {
        let f = fixture();
        let events = serde_json::json!([
            {"kind": "work_offset", "number": 1},
            {"kind": "tool_change", "tool": "mill4", "number": 7, "length_register": 9,
             "position_after_mm": [0., 0., 8.]},
            {"kind": "spindle", "rpm": 12000., "direction": "cw"},
            {"kind": "motion", "motion": {"id": 1, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200.,
                "curve": {"kind": "line", "start": [0., 0., 8.], "end": [5., 0., 0.005]}}},
            {"kind": "motion", "motion": {"id": 2, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200.,
                "curve": {"kind": "helix", "start": [5., 0., 0.005], "end": [-5., 0., 0.055],
                          "center": [0., 0., 0.005], "plane": "xy", "sweep_rad": 2.5 * TAU}}},
            {"kind": "motion", "motion": {"id": 3, "operation": "arcs", "tool": "mill4", "kind": "cut",
                "feed_mm_min": 1200.,
                "curve": {"kind": "line", "start": [-5., 0., 0.055], "end": [5., 0., 3.]}}},
        ]);
        let mut input = serde_json::json!({
            "machine": f["machine"],
            "program": {
                "version": 1, "id": "issue-895-ulp", "revision": "1", "units": "mm",
                "tolerance_mm": 1e-6, "frame": f["frame"],
                "initial_position_mm": [0., 0., 8.],
                "tools": [f["manifest"]["tools"][0]], "events": events,
            },
        });
        input["machine"]["decimals"] = 2.into();
        input["machine"]["tolerance_mm"] = 0.01.into();
        input["machine"]["max_sweep_rad"] = PI.into();
        input["machine"]["helices"] = true.into();
        input["lowering"] = serde_json::json!({
            "chord_tolerance_mm": 0.0025,
            "max_segments_per_source": budget,
            "max_total_segments": 10000,
            "native_arcs": true
        });
        let report = run(&input);
        let program = report["program"].as_str().unwrap();
        let helix_lines = program
            .lines()
            .filter(|l| l.starts_with("G2 ") || l.starts_with("G3 "))
            .count();
        assert_eq!(helix_lines, 5, "budget={budget}:\n{program}");
        assert_eq!(report["arc_output"]["native"], 1);
        assert_eq!(report["arc_output"]["lines_precision"], 0);
    }
}
