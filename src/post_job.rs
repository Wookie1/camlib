//! Post a setup to checked G-code from JSON, without Python (issue #120).
//!
//! In: the setup's stream manifest (what `cam-sim-stream` reads), its
//! program id and work frame, the machine and controller dialect as JSON
//! (`camlib.post.Machine.to_dict()`), optional lowering and the finding kinds
//! the caller accepts. Out: the program, released only when every finding is
//! clear or accepted, and the findings as JSON.
//!
//! The run is the one `Job.post_nc` makes with the default Python post:
//! the operations are planned and streamed (`regeneration::run_uncached`),
//! their events posted by the default post (`gcode`), every written block
//! decoded independently and compared with its source event (a mismatch is
//! an error), the decoded motions replayed on the stock with the setup's
//! checks (scene, stock contact, limits, material), the decoded program
//! checked against the declared machine model (#116) when the machine has
//! one, and the same export gate applied. Lathe setups and feed scheduling
//! are refused (not yet supported here).
//!
//! No filesystem, process or thread is used, so a WebAssembly build can call
//! [`run`].
use crate::gcode::{Engine, LoweringOptions, Machine};
use crate::motion::{Coolant, Event, Motion, Program, Vec3, WorkFrame};
use crate::post_intent::Output;
use crate::second_run::Unmodelled;
use crate::stock::CancelSignal;
use crate::stream::{
    DEFAULT_FRAME_LIMIT, GaugePose, InPlacePose, RunIdentity, StreamManifest, StreamProducer,
    TablePose, ToolChangePose,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, VecDeque};

/// The JSON input.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    /// The setup's stream manifest, as `cam-sim-stream` reads it.
    pub manifest: StreamManifest,
    /// The program id (the setup id).
    pub program_id: String,
    /// The setup's work frame; it must equal the machine's `frame`. (Setups
    /// at other angles go to a machine with rotary axes, which the Python post
    /// writes.)
    pub frame: WorkFrame,
    /// `camlib.post.Machine.to_dict()`.
    pub machine: Value,
    #[serde(default)]
    pub lowering: Option<LoweringOptions>,
    /// Finding kinds accepted for release: uncertain, violation, unchecked_machine.
    #[serde(default)]
    pub accept: Vec<String>,
    /// The posting run id (default: derived from the input).
    #[serde(default)]
    pub run_id: Option<String>,
}

/// One gated result, as `PostedRun.export` reports it.
#[derive(Clone, Serialize)]
pub struct Finding {
    pub completed: Option<u64>,
    pub status: String,
    pub findings: Vec<Value>,
}

/// The JSON output.
#[derive(Serialize)]
pub struct Report {
    /// Whether the program is released (every finding clear or accepted).
    pub released: bool,
    /// The program text, only when released.
    pub program: Option<String>,
    /// Why the program was not released.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub refused: Option<Refusal>,
    pub lines: usize,
    pub motions: u64,
    pub findings: Vec<Finding>,
    pub accepted: Vec<String>,
    /// Checks the setup did not configure (not run: no claim either way).
    pub unchecked: Vec<String>,
    /// The machine model check (#116), or its unchecked_machine report.
    pub machine: Value,
    /// What the program rests on besides the machine's declaration, one
    /// sentence each (`PostedProgram.premises`).
    pub premises: Vec<String>,
    pub posting: Value,
}
#[derive(Serialize)]
pub struct Refusal {
    pub statuses: Vec<String>,
    pub message: String,
}

const ACCEPTABLE: [&str; 3] = ["uncertain", "violation", "unchecked_machine"];

/// Post the input JSON; returns the report JSON. Errors (invalid input, a
/// planning failure, a block that does not decode to its source) are
/// returned as `Err`; check findings are not errors, they gate release.
pub fn run(input: &str, cancel: &impl CancelSignal) -> Result<String, String> {
    let parsed: Input = serde_json::from_str(input).map_err(|e| format!("post job input: {e}"))?;
    let run_id = parsed.run_id.clone().unwrap_or_else(|| {
        let digest = format!("{:x}", Sha256::digest(input.as_bytes()));
        format!("post-{}", &digest[..32])
    });
    let report = post(parsed, run_id, cancel)?;
    serde_json::to_string(&report).map_err(|e| e.to_string())
}

/// An item of the source event stream (`posted.OperationEvents`).
enum Item {
    Event(Box<Event>),
    /// An operation ended (segmented runs only).
    Boundary(String),
}
enum Update {
    Operation {
        operation: String,
        stage: String,
        events: Vec<Event>,
    },
    Motion(Motion),
}

pub fn post(input: Input, run_id: String, cancel: &impl CancelSignal) -> Result<Report, String> {
    let kinds: Vec<String> = input.accept.clone();
    if let Some(k) = kinds.iter().find(|k| !ACCEPTABLE.contains(&k.as_str())) {
        return Err(format!("accept takes {ACCEPTABLE:?}, not {k:?}"));
    }
    if input
        .machine
        .get("kinematics")
        .is_some_and(|k| !k.is_null())
    {
        return Err(
            "machines with rotary axes are not supported by the Rust post yet: post them with the Python post"
                .into(),
        );
    }
    let machine = Machine::from_json(input.machine)?;
    let manifest = input.manifest;
    if manifest.turning.is_some() {
        return Err(
            "lathe setups are not supported by the Rust post yet: post them with the Python post"
                .into(),
        );
    }
    if manifest.version != 1 || manifest.operations.is_empty() {
        return Err("the post job needs a version 1 setup manifest with its operations".into());
    }
    check_tool_change_pose(&machine, &manifest)?;
    for op in &manifest.operations {
        if let crate::pocket::Operation::Contour(contour) = op
            && let Some(bound) = contour.clearance_wear_mm
            && !machine.tools.iter().any(|t| {
                t.tool == contour.tool
                    && t.number == contour.tool_number
                    && t.length_register == contour.length_register
                    && t.diameter_register.is_some()
                    && t.max_register_wear_mm
                        .is_some_and(|actual| actual.is_finite() && actual >= 0. && actual <= bound)
            })
        {
            return Err(format!(
                "{}: the tool's D register needs a declared max_register_wear_mm no larger than clearance_wear_mm ({bound})",
                contour.id
            ));
        }
    }
    let header = Program {
        version: 1,
        id: input.program_id,
        revision: manifest.run.revision.clone(),
        units: "mm".into(),
        tolerance_mm: manifest.sweep.tolerance_mm,
        frame: input.frame,
        initial_position_mm: manifest.initial_position_mm,
        tools: manifest.tools.clone(),
        events: vec![],
    };
    // Material stages after an operation: the posted replay checks them
    // after that operation's posted moves (a segmented source).
    let stages: Vec<String> = manifest
        .verification
        .as_ref()
        .map(|v| {
            v.material
                .iter()
                .filter_map(|m| m.after_operation.clone())
                .collect()
        })
        .unwrap_or_default();
    if stages
        .iter()
        .any(|s| !manifest.operations.iter().any(|op| op.id() == s))
    {
        return Err("unknown source operation material stage".into());
    }
    let items = source_events(&manifest, !stages.is_empty(), cancel)?;

    let setup_tolerance = manifest.turning.as_ref().map(|t| t.tolerance_mm);
    let x7_lookahead = matches!(
        machine.controller,
        Some(crate::gcode::controller::Controller::LncX7(_))
    )
    .then(|| {
        crate::gcode::lnc_x7::X7Lookahead::compute(
            items.iter().filter_map(|item| match item {
                Item::Event(e) => Some(e.as_ref()),
                Item::Boundary(_) => None,
            }),
            &header,
            &machine,
            input.lowering.as_ref(),
            setup_tolerance,
        )
    });
    let (mut engine, first) = Engine::begin_with_lookahead(
        &header,
        machine.clone(),
        input.lowering,
        setup_tolerance,
        x7_lookahead,
        run_id.clone(),
        cancel,
    )?;
    let identity = serde_json::to_value(&first.chunk.identity).map_err(|e| e.to_string())?;
    let decoded_initial = engine.position_mm();
    let mut chunks: Vec<Output> = vec![first];
    // (number of chunks posted before it, operation) of each material stage.
    let mut material_after: Vec<(usize, String)> = vec![];
    let mut segment = vec![];
    for item in items {
        match item {
            Item::Event(e) => segment.push(*e),
            Item::Boundary(op) => {
                engine.consume_events(std::mem::take(&mut segment), cancel, |o| {
                    chunks.push(o);
                    Ok(())
                })?;
                if stages.contains(&op) {
                    material_after.push((chunks.len(), op));
                }
            }
        }
    }
    engine.consume_events(segment, cancel, |o| {
        chunks.push(o);
        Ok(())
    })?;
    chunks.push(engine.finish(cancel)?);
    // Chunks of events written in a later block (a compensation change
    // carried by its move) have no lines and nothing to replay.
    let journaled = |o: &Output| {
        !(o.chunk.lines.is_empty()
            && !o.chunk.checked.is_empty()
            && o.chunk
                .checked
                .iter()
                .all(|c| c.motion.is_none() && c.line_interval[0] > c.line_interval[1]))
    };

    // The posted program replayed on the stock with the setup's checks.
    let tool_change = replay_tool_change(&machine, &header)?;
    let begins = first_tool_stands(&machine, tool_change.as_ref(), &chunks);
    let replay = StreamManifest {
        version: 1,
        run: RunIdentity {
            id: run_id.clone(),
            revision: header.revision.clone(),
        },
        stock: manifest.stock.clone(),
        // The declared blank the plan started from (#133): the replay
        // must start from the same material.
        initial_stock: manifest.initial_stock.clone(),
        tools: header.tools.clone(),
        initial_position_mm: begins.unwrap_or(decoded_initial),
        sweep: manifest.sweep,
        operations: vec![],
        verification: (manifest.verification.clone())
            .map(|checks| checks.of_posted(&manifest.operations)),
        tool_change,
        rapid_retracts: true,
        turning: None,
        end_position: None,
        // The same setup on the same stock; the moves that turn the machine
        // to the next one are in the program.
        indexed: manifest
            .indexed
            .clone()
            .map(|setup| crate::indexed::IndexedSetup {
                next: None,
                ..setup
            }),
    };
    let identity_bytes = crate::stream::identity_bytes(&replay)?;
    let mut producer = StreamProducer::new(replay.clone())?;
    let mut records: Vec<Value> = vec![];
    let mut record = |bytes: &[u8]| -> Result<(), String> {
        let r = crate::stream::decode_verification(&identity_bytes, bytes, DEFAULT_FRAME_LIMIT)?;
        records.push(serde_json::to_value(&r).map_err(|e| e.to_string())?);
        Ok(())
    };
    let mut motions = 0u64;
    let mut stage = material_after.iter().peekable();
    for (index, chunk) in chunks.iter().enumerate() {
        while let Some((at, op)) = stage.peek() {
            if *at != index {
                break;
            }
            let started = producer
                .start_material_verification(Some(op.as_str()))?
                .ok_or("material stage is not configured")?;
            record(&started)?;
            record(&producer.finish_material_verification(cancel)?)?;
            stage.next();
        }
        if !journaled(chunk) {
            continue;
        }
        for check in &chunk.chunk.checked {
            if let Some(motion) = &check.motion {
                motions += 1;
                let (_, verification) =
                    producer.push_checked_motion(motion.clone(), DEFAULT_FRAME_LIMIT, cancel)?;
                if let Some(bytes) = verification {
                    record(&bytes)?;
                }
            }
        }
    }
    if let Some(started) = producer.start_material_verification(None)? {
        record(&started)?;
        record(&producer.finish_material_verification(cancel)?)?;
    }
    if let Some(solid) = producer.finish_solid_verification(cancel)? {
        record(&solid)?;
    }
    producer.finish(DEFAULT_FRAME_LIMIT)?;

    // Findings, as PostedRun.export gathers them.
    let mut findings = vec![];
    for r in &records {
        let check = &r["check"];
        let kind = check["kind"].as_str().unwrap_or_default();
        let (status, detail) = if kind == "material" {
            let report = &check["report"];
            let proof = check.get("sweep_proof").filter(|p| !p.is_null());
            let detail = match proof {
                None => report.clone(),
                Some(p) => {
                    let mut d = report.clone();
                    d["sweep_proof"] = p.clone();
                    d
                }
            };
            (Some(material_status(report, proof)), vec![detail])
        } else if kind == "solid" {
            let report = &check["report"];
            let finding = json!({
                "kind": "part_gouge",
                "object_id": report["target_id"],
                "status": report["status"],
                "detail": report["detail"],
                "source": "solid",
                "moves": report["moves"],
                "solid": report["solid"],
            });
            (report["status"].as_str().map(String::from), vec![finding])
        } else if kind == "motion" {
            (motion_status(check), motion_findings(check))
        } else {
            (None, vec![])
        };
        if let Some(status) = status.filter(|s| s != "clear") {
            findings.push(Finding {
                completed: r["completed"].as_u64(),
                status,
                findings: detail,
            });
        }
    }
    // The avoid areas of the program's first moves, which the replayed ones
    // do not have: a second run's way to its start keeps out of them.
    let avoid = (manifest.operations.first())
        .and_then(|op| op.limits())
        .map_or(vec![], |limits| limits.avoid.clone());
    // The machine itself starts where the setup does.
    let from_start = StreamManifest {
        initial_position_mm: decoded_initial,
        ..replay
    };
    let machine_report = check_machine(
        &machine,
        &from_start,
        avoid,
        &engine.definition,
        &chunks,
        &journaled,
        motions,
        cancel,
    )?;
    let machine_status = machine_report["status"]
        .as_str()
        .unwrap_or_default()
        .to_string();
    if machine_status != "clear" {
        let mut groups: Vec<(String, Vec<Value>)> = vec![];
        for f in machine_report["findings"].as_array().into_iter().flatten() {
            let status = f["status"].as_str().unwrap_or(&machine_status).to_string();
            match groups.iter_mut().find(|(s, _)| *s == status) {
                Some((_, list)) => list.push(f.clone()),
                None => groups.push((status, vec![f.clone()])),
            }
        }
        for (status, detail) in groups {
            findings.push(Finding {
                completed: None,
                status,
                findings: detail,
            });
        }
    }
    let lines: usize = chunks
        .iter()
        .filter(|c| journaled(c))
        .map(|c| c.chunk.lines.len())
        .sum();
    let mut unchecked = unchecked_checks(&manifest);
    if machine_status == "unchecked_machine" {
        unchecked.push("machine".into());
    }
    let posting = json!({
        "run_id": run_id,
        "identity": identity,
        "definition": engine.definition,
        "arc_output": engine.arc_output,
        "checked_motions": motions,
        "chunks": chunks.iter().filter(|c| journaled(c)).count(),
    });
    let refused: Vec<&Finding> = findings
        .iter()
        .filter(|f| !kinds.contains(&f.status))
        .collect();
    if !refused.is_empty() {
        let mut statuses: Vec<String> = refused.iter().map(|f| f.status.clone()).collect();
        statuses.sort();
        statuses.dedup();
        let first = refused[0];
        // Leaving the machine's travel is not something to accept (#489, as
        // `camlib.export.ExportRefused`): say what moves the program back.
        let change = if refused.iter().any(|f| leaves_travel(f)) {
            "move the parts, the setup's work offset or its start inside the machine's travel, or declare the machine's real travel if this one is wrong".to_string()
        } else {
            format!(
                "fix the job, or accept {} to release it anyway",
                statuses.join(", ")
            )
        };
        let message = format!(
            "export refused: {} move(s) with unaccepted {} verification results (first at move {}: {}); {change}",
            refused.len(),
            statuses.join("/"),
            first.completed.map_or("None".into(), |c| c.to_string()),
            describe(first),
        );
        // As `ExportRefused.findings`: the unaccepted results.
        let findings = refused.into_iter().cloned().collect();
        return Ok(Report {
            released: false,
            program: None,
            refused: Some(Refusal { statuses, message }),
            lines,
            motions,
            findings,
            accepted: vec![],
            unchecked,
            machine: machine_report,
            premises: engine.premises(),
            posting,
        });
    }
    let released: Vec<&String> = findings.iter().map(|f| &f.status).collect();
    let mut accepted: Vec<String> = kinds
        .iter()
        .filter(|k| released.contains(k))
        .cloned()
        .collect();
    accepted.sort();
    accepted.dedup();
    let findings: Vec<Finding> = findings
        .into_iter()
        .filter(|f| f.status != "unchecked_machine")
        .collect();
    let mut text = String::new();
    for chunk in chunks.iter().filter(|c| journaled(c)) {
        for line in &chunk.chunk.lines {
            text.push_str(&line.text);
            text.push('\n');
        }
    }
    Ok(Report {
        released: true,
        program: Some(text),
        refused: None,
        lines,
        motions,
        findings,
        accepted,
        unchecked,
        machine: machine_report,
        premises: engine.premises(),
        posting,
    })
}

/// Plan and stream the setup's operations and return its events as
/// `posted.OperationEvents(reuse_active_tool=True)` yields them.
fn source_events(
    manifest: &StreamManifest,
    segmented: bool,
    cancel: &impl CancelSignal,
) -> Result<Vec<Item>, String> {
    let identity = crate::stream::identity_bytes(manifest)?;
    let mut producer = StreamProducer::new(manifest.clone())?;
    let mut updates: Vec<Update> = vec![];
    crate::regeneration::run_uncached(&mut producer, cancel, |bytes| {
        match crate::stream::frame_kind(bytes)? {
            crate::stream::CHUNK_KIND => {
                updates.push(Update::Motion(crate::stream::decode_chunk_motion(
                    manifest,
                    &identity,
                    bytes,
                    DEFAULT_FRAME_LIMIT,
                )?))
            }
            crate::stream::OPERATION_KIND => {
                let control =
                    crate::stream::decode_operation_control(manifest, bytes, DEFAULT_FRAME_LIMIT)?;
                updates.push(Update::Operation {
                    operation: control["operation"]
                        .as_str()
                        .unwrap_or_default()
                        .to_string(),
                    stage: control["stage"].as_str().unwrap_or_default().to_string(),
                    events: serde_json::from_value(control["events"].clone())
                        .map_err(|e| e.to_string())?,
                });
            }
            _ => {}
        }
        Ok(())
    })?;
    Ok(operation_events(
        updates,
        manifest.initial_position_mm,
        segmented,
    ))
}

type Modal = (
    u8,
    (String, u32, u32),
    (u64, crate::motion::SpindleDirection),
    Coolant,
);

fn is_stop(events: &[Event]) -> bool {
    let mut kinds: Vec<&str> = events
        .iter()
        .map(|e| match e {
            Event::Coolant { .. } => "coolant",
            Event::Spindle { .. } => "spindle",
            _ => "other",
        })
        .collect();
    kinds.sort();
    kinds == ["coolant", "spindle"]
        && events.iter().all(|e| match e {
            Event::Coolant { mode } => *mode == Coolant::Off,
            Event::Spindle { rpm, .. } => *rpm == 0.,
            _ => false,
        })
}
/// The modal state and declared pose of a standard operation start, or None.
fn begin_modal(events: &[Event]) -> Option<(Modal, Vec3)> {
    if events.len() != 4 {
        return None;
    }
    let (mut offset, mut tool, mut spindle, mut coolant) = (None, None, None, None);
    for e in events {
        match e {
            Event::WorkOffset { number } if offset.is_none() => offset = Some(*number),
            Event::ToolChange {
                tool: t,
                number,
                length_register,
                position_after_mm,
            } if tool.is_none() => {
                tool = Some(((t.clone(), *number, *length_register), *position_after_mm))
            }
            Event::Spindle { rpm, direction } if spindle.is_none() => {
                spindle = Some((*rpm, *direction))
            }
            Event::Coolant { mode } if coolant.is_none() => coolant = Some(*mode),
            _ => return None,
        }
    }
    let ((assignment, pose), (rpm, direction)) = (tool?, spindle?);
    if rpm == 0. {
        return None;
    }
    Some((
        (offset?, assignment, (rpm.to_bits(), direction), coolant?),
        pose,
    ))
}

/// `OperationEvents.__next__` over a finished run's updates.
fn operation_events(updates: Vec<Update>, initial: Vec3, segmented: bool) -> Vec<Item> {
    let mut out = vec![];
    let mut active: Option<(String, u32, u32)> = None;
    let mut position = initial;
    let mut held: Option<Vec<Event>> = None;
    let mut modal: Option<Modal> = None;
    let mut controls: VecDeque<Event> = VecDeque::new();
    let mut pending_boundary: Option<String> = None;
    let mut updates = updates.into_iter();
    loop {
        while let Some(event) = controls.pop_front() {
            if let Event::ToolChange {
                tool,
                number,
                length_register,
                position_after_mm,
            } = &event
            {
                // Omit only an identical assignment that keeps the pose.
                let assignment = (tool.clone(), *number, *length_register);
                let same = active.as_ref() == Some(&assignment) && *position_after_mm == position;
                active = Some(assignment);
                position = *position_after_mm;
                if same {
                    continue;
                }
            }
            out.push(Item::Event(Box::new(event)));
        }
        if let Some(b) = pending_boundary.take()
            && segmented
        {
            out.push(Item::Boundary(b));
        }
        let Some(update) = updates.next() else {
            match held.take() {
                None => return out,
                Some(h) => {
                    controls = h.into();
                    continue;
                }
            }
        };
        match update {
            Update::Operation {
                operation,
                stage,
                mut events,
            } => {
                if stage == "end" && held.is_none() && is_stop(&events) {
                    held = Some(std::mem::take(&mut events));
                } else if stage == "begin" {
                    // Keep the spindle running across same-tool operations
                    // (same work offset, pose and spindle direction), emitting
                    // only a changed spindle speed and/or coolant mode.
                    // Authoritative modal S/M3/M4 support: LinuxCNC 2.9 S/M3-M5
                    // & M7-M9, Haas 96-8210 Rev N pp. 432-434, FANUC B-63844EN/02
                    // ch. 9, SINUMERIK 808D 6FC5398-4DP10-0BA7, Centroid CNC12
                    // ch. 13, A-LNC V01.02 pp. 3/9, GRBL 1.1h gcode.c, Carvera
                    // (see docs/posts.md#same-tool-continuation). Direction
                    // reversals (cw <-> ccw) keep the stop first; switching
                    // between active coolant modes emits M9 first in gcode::post.
                    let begin = begin_modal(&events);
                    let h = held.take();
                    let m = begin.as_ref().map(|b| b.0.clone());
                    if h.is_some()
                        && let Some(ref next) = m
                        && let Some(ref prev) = modal
                        && next.0 == prev.0
                        && Some(&next.1) == active.as_ref()
                        && begin.as_ref().map(|b| b.1) == Some(position)
                        && (next.2).1 == (prev.2).1
                    {
                        let mut changed = vec![];
                        if next.2 != prev.2
                            && let Some(e) = events
                                .iter()
                                .find(|e| matches!(e, Event::Spindle { .. }))
                                .cloned()
                        {
                            changed.push(e);
                        }
                        if next.3 != prev.3
                            && let Some(e) = events
                                .iter()
                                .find(|e| matches!(e, Event::Coolant { .. }))
                                .cloned()
                        {
                            changed.push(e);
                        }
                        modal = m;
                        events = changed;
                    } else {
                        modal = m;
                        let mut all = h.unwrap_or_default();
                        all.extend(events);
                        events = all;
                    }
                }
                controls = events.into();
                if stage == "end" {
                    pending_boundary = Some(operation);
                }
            }
            Update::Motion(motion) => {
                position = motion.curve.end();
                out.push(Item::Event(Box::new(Event::Motion { motion })));
            }
        }
    }
}

/// `posted.check_tool_change_pose`: the setup's tool-change poses must be
/// where the machine's tool change leaves each tool.
fn check_tool_change_pose(machine: &Machine, manifest: &StreamManifest) -> Result<(), String> {
    let mode = machine.tool_change_position_mode.as_str();
    let change = manifest.tool_change.as_ref();
    if let Some(ToolChangePose::InPlace(pose)) = change
        && pose.xy_offsets_mm != machine.tool_xy_offsets_mm
    {
        return Err(
            "the setup's mounted XY tip offsets differ from the machine tool_xy_offsets_mm".into(),
        );
    }
    let gauges: BTreeMap<&str, f64> = manifest
        .tools
        .iter()
        .map(|t| (t.id.as_str(), t.gauge_length_mm))
        .collect();
    let mut used: Vec<&str> = vec![];
    for op in &manifest.operations {
        if !used.contains(&op.tool()) {
            used.push(op.tool());
        }
    }
    let initial = manifest.initial_position_mm;
    let tolerance = machine.tolerance_mm;
    type Tip = [Option<f64>; 3];
    let planned = |tool: &str, first: bool| -> Option<Tip> {
        match change {
            None => first.then_some(initial.map(Some)),
            Some(ToolChangePose::Table(t)) => t.tips_mm.get(tool).map(|p| p.map(Some)),
            // Each later pose depends on where the previous tool stops: the
            // posted output check compares every actual change.
            Some(ToolChangePose::InPlace(_)) => first.then_some(initial.map(Some)),
            Some(ToolChangePose::Gauge(g)) => {
                let xy = match g.xy_mm {
                    Some(xy) => [Some(xy[0]), Some(xy[1])],
                    None if first => [Some(initial[0]), Some(initial[1])],
                    None => [None, None],
                };
                Some([
                    xy[0],
                    xy[1],
                    Some(g.gauge_z_mm - gauges.get(tool).copied().unwrap_or(f64::NAN)),
                ])
            }
        }
    };
    let describe = || match change {
        None => "Setup.tool_change is None: the tip stays where it was".to_string(),
        Some(ToolChangePose::Table(_)) => "Setup.tool_change is a ToolChangeTable".to_string(),
        Some(ToolChangePose::InPlace(_)) => {
            "Setup.tool_change is ToolChangeInPlace: the spindle stays where it was".to_string()
        }
        Some(ToolChangePose::Gauge(g)) => format!(
            "Setup.tool_change is ToolChangePosition(gauge_z_mm={}, xy_mm={:?})",
            g.gauge_z_mm, g.xy_mm
        ),
    };
    if matches!(change, Some(ToolChangePose::InPlace(_))) != (mode == "preserve_spindle") {
        return Err(if mode == "preserve_spindle" {
            format!(
                "the machine changes tools where the spindle stands (tool_change_position_mode=\"preserve_spindle\"), but {}: plan with Setup(tool_change=ToolChangeInPlace())",
                describe()
            )
        } else {
            format!(
                "{}, but the machine's tool_change_position_mode is \"{mode}\": declare tool_change_position_mode=\"preserve_spindle\" if its tool change does not move the spindle, or plan with the machine's tool-change pose",
                describe()
            )
        });
    }
    let (tips, source, fix): (BTreeMap<String, Tip>, String, String) = match mode {
        // Checked above: the setup plans its changes in place too.
        "preserve_spindle" => return Ok(()),
        "preserve_tip" => {
            if change.is_some() {
                return Err(format!(
                    "the machine keeps the tip where it was at a tool change (tool_change_position_mode=\"preserve_tip\"), but {}: plan with Setup(tool_change=None)",
                    describe()
                ));
            }
            return Ok(());
        }
        "z_home" => {
            let gauge_z = machine.tool_change_home_z_mm.unwrap_or(f64::NAN)
                - machine.work_to_machine.origin_mm[2];
            let fix =
                format!("plan with Setup(tool_change=ToolChangePosition(gauge_z_mm={gauge_z}))");
            if let Some(c) = change
                && match c {
                    ToolChangePose::Table(_) => true,
                    ToolChangePose::Gauge(g) => g.xy_mm.is_some(),
                    // Refused above for every machine but preserve_spindle.
                    ToolChangePose::InPlace(_) => true,
                }
            {
                return Err(format!(
                    "M6 sends the spindle to Z home and keeps XY (tool_change_position_mode=\"z_home\"), but {}: {fix}",
                    describe()
                ));
            }
            let tips = used
                .iter()
                .map(|t| {
                    (
                        t.to_string(),
                        [
                            None,
                            None,
                            Some(gauge_z - gauges.get(t).copied().unwrap_or(f64::NAN)),
                        ],
                    )
                })
                .collect();
            (tips, format!("Z home: gauge line at work Z {gauge_z}"), fix)
        }
        _ => {
            let tips: BTreeMap<String, Tip> = machine
                .tools
                .iter()
                .filter(|s| gauges.contains_key(s.tool.as_str()))
                .filter_map(|s| Some((s.tool.clone(), s.position_after_mm?.map(Some))))
                .collect();
            let missing: Vec<&&str> = used.iter().filter(|t| !tips.contains_key(**t)).collect();
            if !missing.is_empty() {
                return Err(format!(
                    "the machine tool table has no entry for tool(s) {missing:?}: add a ToolSetting for each"
                ));
            }
            (
                tips,
                "its tool table position_after_mm".into(),
                "plan with Setup(tool_change=ToolChangeTable.from_machine(machine))".into(),
            )
        }
    };
    for (k, tool) in used.iter().enumerate() {
        let Some(plan) = planned(tool, k == 0) else {
            continue;
        };
        let tip = tips[*tool];
        let agrees = plan.iter().zip(tip).all(|(a, b)| {
            a.is_none() || b.is_none() || (a.unwrap() - b.unwrap()).abs() <= tolerance
        });
        if !agrees {
            return Err(format!(
                "tool {tool}: the setup starts it at {plan:?} after its tool change ({}), but the machine leaves it at {tip:?} (tool_change_position_mode=\"{mode}\", {source}); {fix}",
                describe()
            ));
        }
    }
    Ok(())
}

/// Where the replay puts each tool after a decoded tool change: the
/// machine's tool-change behaviour (as `PostedRun` declares it).
fn replay_tool_change(
    machine: &Machine,
    header: &Program,
) -> Result<Option<ToolChangePose>, String> {
    Ok(match machine.tool_change_position_mode.as_str() {
        "z_home" => Some(ToolChangePose::Gauge(GaugePose {
            gauge_z_mm: machine.tool_change_home_z_mm.unwrap_or(f64::NAN)
                - machine.work_to_machine.origin_mm[2],
            xy_mm: None,
        })),
        "table" => {
            let mut tips = BTreeMap::new();
            for t in &header.tools {
                let s = machine
                    .tools
                    .iter()
                    .find(|s| s.tool == t.id)
                    .ok_or_else(|| {
                        format!(
                            "the machine's tool table has no entry for tool(s) [{:?}]",
                            t.id
                        )
                    })?;
                let tip = s.position_after_mm.ok_or_else(|| {
                    format!(
                        "the machine's tool table entry for tool {:?} has no position_after_mm",
                        t.id
                    )
                })?;
                tips.insert(t.id.clone(), tip);
            }
            Some(ToolChangePose::Table(TablePose { tips_mm: tips }))
        }
        "preserve_spindle" => Some(ToolChangePose::InPlace(InPlacePose {
            xy_offsets_mm: machine.tool_xy_offsets_mm.clone(),
            ..InPlacePose::stay()
        })),
        _ => None,
    })
}

/// `PostedRun._first_tool_stands`: where the program's own words have its
/// first tool after a change to a table pose no word says exactly
/// (`GCodeDecoder.stand_where_named`), up to half a step of the output beside
/// it in X and Y. The replay's moves set out from there: the table holds the
/// declared pose, which every later change to the tool leaves it at. None
/// where the words say the pose.
fn first_tool_stands(
    machine: &Machine,
    change: Option<&ToolChangePose>,
    chunks: &[Output],
) -> Option<Vec3> {
    let Some(ToolChangePose::Table(table)) = change else {
        return None;
    };
    let mut effects = (chunks.iter())
        .flat_map(|o| &o.chunk.checked)
        .filter_map(|c| c.control_effects.as_deref())
        .flatten();
    let (tool, at) = effects.find_map(|e| match e {
        Event::ToolChange {
            tool,
            position_after_mm,
            ..
        } => Some((tool, *position_after_mm)),
        _ => None,
    })?;
    let tip = *table.tips_mm.get(tool)?;
    let half = 0.5 * machine.unit() * 10f64.powi(-(machine.decimals as i32));
    let near = (0..2).all(|k| (at[k] - tip[k]).abs() <= half * (1. + 1e-9));
    (at != tip && at[2] == tip[2] && near).then_some(at)
}

/// `PostedRun.check_machine`.
#[allow(clippy::too_many_arguments)]
fn check_machine(
    machine: &Machine,
    replay: &StreamManifest,
    avoid: Vec<crate::limits::AvoidArea>,
    definition: &Value,
    chunks: &[Output],
    journaled: &impl Fn(&Output) -> bool,
    motions: u64,
    cancel: &impl CancelSignal,
) -> Result<Value, String> {
    let Some(model) = &machine.crash_model else {
        let mut findings = vec![json!({
            "kind": "unchecked_machine",
            "bodies": ["machine", "program"],
            "detail": "no declared machine crash model; supply Machine.crash_model or explicitly accept unchecked_machine",
        })];
        // The next run's way to its start needs no machine to be followed.
        let mut again = Unmodelled::new(definition, replay.clone(), avoid);
        for chunk in chunks.iter().filter(|c| journaled(c)) {
            again.take(&chunk.chunk.lines, &chunk.chunk.checked);
        }
        findings.extend(again.findings(cancel));
        return Ok(json!({
            "status": "unchecked_machine",
            "complete": false,
            "findings": findings,
        }));
    };
    let model: crate::machine::Model =
        serde_json::from_value(model.clone()).map_err(|e| format!("machine model: {e}"))?;
    // Configuration errors are actionable errors, never clear results.
    let mut session = crate::machine::Session::new(model, replay.clone(), definition, cancel)?;
    session.keep_off(avoid);
    let result = (|| {
        for chunk in chunks.iter().filter(|c| journaled(c)) {
            // With its posted blocks: an axis no block commanded since a
            // declared machine-axis position is held exactly there.
            session.chunk(&chunk.chunk.lines, &chunk.chunk.checked, cancel)?;
        }
        session.finish(motions, cancel).cloned()
    })();
    let report = match result {
        Ok(report) => report,
        Err(error) => session.incomplete(error),
    };
    serde_json::to_value(&report).map_err(|e| e.to_string())
}

/// `VerificationUpdate.status` of a motion record.
fn motion_status(check: &Value) -> Option<String> {
    let statuses: Vec<&str> = ["report", "stock_contact"]
        .iter()
        .filter_map(|k| check.get(*k).filter(|r| !r.is_null()))
        .filter_map(|r| r["status"].as_str())
        .collect();
    if statuses.is_empty() {
        return None;
    }
    Some(
        if statuses.contains(&"violation") {
            "violation"
        } else if statuses.contains(&"uncertain") {
            "uncertain"
        } else {
            "clear"
        }
        .into(),
    )
}
/// `VerificationUpdate.findings` of a motion record.
fn motion_findings(check: &Value) -> Vec<Value> {
    let mut out = vec![];
    if let Some(report) = check.get("report").filter(|r| !r.is_null()) {
        for f in report["findings"].as_array().into_iter().flatten() {
            let mut f = f.clone();
            f["source"] = json!("scene");
            out.push(f);
        }
    }
    if let Some(report) = check.get("stock_contact").filter(|r| !r.is_null()) {
        for f in report["findings"].as_array().into_iter().flatten() {
            let mut g = f["finding"].clone();
            g["source"] = json!("stock");
            g["cell_range"] = f["cell_range"].clone();
            g["contact_point_mm"] = f["contact_point_mm"].clone();
            // The obstruction for that part over the move (#129); null when
            // the record has none, as `finding.get(...)` in Python.
            for key in [
                "obstruction_top_mm",
                "lowest_tip_z_mm",
                "max_clear_radius_mm",
            ] {
                g[key] = f.get(key).cloned().unwrap_or(Value::Null);
            }
            out.push(g);
        }
    }
    out
}
/// `export.material_status`.
fn material_status(report: &Value, proof: Option<&Value>) -> String {
    let gouge = &report["gouge"];
    if gouge["definite_cells"].as_u64().unwrap_or(0) != 0 {
        return "violation".into();
    }
    if report["complete"] != json!(true) {
        return "uncertain".into();
    }
    let possible = gouge["possible_only_cells"].as_u64().unwrap_or(0);
    if possible != 0 && proof.is_none_or(|p| p["decided_cells"].as_u64() != Some(possible)) {
        return "uncertain".into();
    }
    "clear".into()
}
/// `export.unchecked`: the geometric checks the setup did not configure.
fn unchecked_checks(manifest: &StreamManifest) -> Vec<String> {
    let config = manifest
        .verification
        .as_ref()
        .map(|v| serde_json::to_value(v).unwrap_or(Value::Null))
        .unwrap_or(Value::Null);
    let truthy = |v: &Value| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Array(a) => !a.is_empty(),
        Value::Object(o) => !o.is_empty(),
        _ => true,
    };
    let given = |k: &str| config.get(k).is_some_and(truthy);
    ["scene", "stock_contact", "material"]
        .into_iter()
        .filter(|k| !(given(k) || *k == "material" && given("solid")))
        .map(String::from)
        .collect()
}
/// `export.describe`: one line naming what a gated result found.
fn describe(result: &Finding) -> String {
    let Some(detail) = result.findings.first() else {
        return format!("{} result without a localized finding", result.status);
    };
    if detail.get("gouge").is_some() && detail.get("residual").is_some() {
        let target = detail
            .get("target_id")
            .and_then(Value::as_str)
            .map_or("the turned part".to_string(), |t| format!("target {t}"));
        return format!(
            "material gouge {} on {target}",
            detail["gouge"]["assessment"].as_str().unwrap_or_default()
        );
    }
    if let Some(bodies) = detail.get("bodies").and_then(Value::as_array) {
        let names: Vec<&str> = bodies.iter().filter_map(Value::as_str).collect();
        return format!(
            "{} {}: {}",
            detail
                .get("kind")
                .and_then(Value::as_str)
                .unwrap_or("machine check"),
            names.join(" / "),
            detail
                .get("detail")
                .and_then(Value::as_str)
                .unwrap_or_default()
        );
    }
    let d = detail.get("finding").unwrap_or(detail);
    let kind = d.get("kind").and_then(Value::as_str).unwrap_or("finding");
    let mut text = format!(
        "{kind} {}",
        d.get("object_id")
            .and_then(Value::as_str)
            .unwrap_or("(no object)")
    );
    if kind == "part_gouge"
        && let Some(why) = d.get("detail").and_then(Value::as_str)
    {
        return format!("{text}: {why}");
    }
    // Where, by how much, and (when the finding states it) which axis and
    // limit (#489; as `camlib.export.describe`).
    if kind == "machine_travel" {
        if let Some(why) = d.get("detail").and_then(Value::as_str) {
            text += &format!(": {why}");
        }
        let witness = d.get("witness");
        let tip = witness
            .and_then(|w| w.get("tip_mm"))
            .and_then(Value::as_array)
            .map(|t| t.iter().filter_map(Value::as_f64).collect::<Vec<_>>());
        let beyond = witness
            .and_then(|w| w.get("margin_lower_mm"))
            .and_then(Value::as_f64);
        if let (Some(tip), Some(beyond)) = (tip, beyond) {
            let at: Vec<String> = tip.iter().map(|v| format!("{v:.3}")).collect();
            text += &format!(
                " (the tip at work ({}) mm, {beyond:.3} mm or more beyond it)",
                at.join(", ")
            );
        }
    }
    text
}

/// Whether a gated result is a move beyond the machine's travel.
fn leaves_travel(result: &Finding) -> bool {
    result.findings.iter().any(|detail| {
        detail
            .get("finding")
            .unwrap_or(detail)
            .get("kind")
            .and_then(Value::as_str)
            == Some("machine_travel")
    })
}

#[cfg(test)]
mod refusal_words {
    use super::*;

    #[test]
    fn a_move_past_the_travel_is_named_where_and_not_offered_an_acceptance() {
        // #489: as camlib.export.describe and ExportRefused.
        let travel = Finding {
            completed: Some(8),
            status: "violation".into(),
            findings: vec![serde_json::json!({"finding": {
                "kind": "machine_travel", "object_id": "machine",
                "detail": "Tip exceeds configured travel after rigid work-to-machine transform",
                "witness": {"fraction": 0.5, "tip_mm": [120.5, 3.0, 7.5], "margin_lower_mm": 20.5}
            }})],
        };
        assert!(leaves_travel(&travel));
        assert_eq!(
            describe(&travel),
            "machine_travel machine: Tip exceeds configured travel after rigid work-to-machine transform (the tip at work (120.500, 3.000, 7.500) mm, 20.500 mm or more beyond it)"
        );
        let contact = Finding {
            completed: Some(8),
            status: "violation".into(),
            findings: vec![
                serde_json::json!({"finding": {"kind": "holder_collision", "object_id": "vise"}}),
            ],
        };
        assert!(!leaves_travel(&contact));
        assert_eq!(describe(&contact), "holder_collision vise");
    }
}

#[cfg(test)]
mod operation_events_tests {
    use super::*;
    use crate::motion::SpindleDirection;

    const POS: Vec3 = [0., 0., 10.];

    #[allow(clippy::too_many_arguments)]
    fn op(
        id: &str,
        offset: u8,
        tool: &str,
        number: u32,
        length_register: u32,
        pose: Vec3,
        rpm: f64,
        direction: SpindleDirection,
        coolant: Coolant,
    ) -> [Update; 2] {
        [
            Update::Operation {
                operation: id.into(),
                stage: "begin".into(),
                events: vec![
                    Event::WorkOffset { number: offset },
                    Event::ToolChange {
                        tool: tool.into(),
                        number,
                        length_register,
                        position_after_mm: pose,
                    },
                    Event::Spindle { rpm, direction },
                    Event::Coolant { mode: coolant },
                ],
            },
            Update::Operation {
                operation: id.into(),
                stage: "end".into(),
                events: vec![
                    Event::Coolant { mode: Coolant::Off },
                    Event::Spindle { rpm: 0., direction },
                ],
            },
        ]
    }

    fn events_of(items: &[Item]) -> Vec<&Event> {
        items
            .iter()
            .filter_map(|item| match item {
                Item::Event(e) => Some(e.as_ref()),
                Item::Boundary(_) => None,
            })
            .collect()
    }

    #[test]
    fn identical_same_tool_ops_omit_stop_and_restart() {
        let mut updates = Vec::new();
        updates.extend(op(
            "a",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "b",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        let items = operation_events(updates, POS, false);
        let events = events_of(&items);
        // One WorkOffset, one ToolChange, one Spindle(6000), one Coolant(Flood),
        // then only the final Coolant(Off) and Spindle(0).
        assert_eq!(
            events,
            vec![
                &Event::WorkOffset { number: 1 },
                &Event::ToolChange {
                    tool: "d5".into(),
                    number: 1,
                    length_register: 1,
                    position_after_mm: POS,
                },
                &Event::Spindle {
                    rpm: 6000.,
                    direction: SpindleDirection::Cw,
                },
                &Event::Coolant {
                    mode: Coolant::Flood,
                },
                &Event::Coolant { mode: Coolant::Off },
                &Event::Spindle {
                    rpm: 0.,
                    direction: SpindleDirection::Cw,
                },
            ]
        );
    }

    #[test]
    fn rpm_increase_decrease_coolant_switch_and_combined_changes_keep_spindle_on() {
        let mut updates = Vec::new();
        // 6000 flood -> 8000 flood (RPM increase) -> 8000 mist (flood -> mist)
        // -> 4000 flood (simultaneous RPM decrease + mist -> flood)
        // -> 4000 off (coolant off) -> 4000 off (no-op after modal update)
        updates.extend(op(
            "a",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "b",
            1,
            "d5",
            1,
            1,
            POS,
            8000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "c",
            1,
            "d5",
            1,
            1,
            POS,
            8000.,
            SpindleDirection::Cw,
            Coolant::Mist,
        ));
        updates.extend(op(
            "d",
            1,
            "d5",
            1,
            1,
            POS,
            4000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "e",
            1,
            "d5",
            1,
            1,
            POS,
            4000.,
            SpindleDirection::Cw,
            Coolant::Off,
        ));
        updates.extend(op(
            "f",
            1,
            "d5",
            1,
            1,
            POS,
            4000.,
            SpindleDirection::Cw,
            Coolant::Off,
        ));
        let items = operation_events(updates, POS, false);
        let events = events_of(&items);
        assert_eq!(
            events,
            vec![
                &Event::WorkOffset { number: 1 },
                &Event::ToolChange {
                    tool: "d5".into(),
                    number: 1,
                    length_register: 1,
                    position_after_mm: POS,
                },
                &Event::Spindle {
                    rpm: 6000.,
                    direction: SpindleDirection::Cw,
                },
                &Event::Coolant {
                    mode: Coolant::Flood,
                },
                // b: RPM increase only
                &Event::Spindle {
                    rpm: 8000.,
                    direction: SpindleDirection::Cw,
                },
                // c: flood -> mist only
                &Event::Coolant {
                    mode: Coolant::Mist,
                },
                // d: simultaneous RPM decrease + mist -> flood (spindle then coolant)
                &Event::Spindle {
                    rpm: 4000.,
                    direction: SpindleDirection::Cw,
                },
                &Event::Coolant {
                    mode: Coolant::Flood,
                },
                // e: coolant off only
                &Event::Coolant { mode: Coolant::Off },
                // f: identical to e -> nothing emitted
                // final stop
                &Event::Coolant { mode: Coolant::Off },
                &Event::Spindle {
                    rpm: 0.,
                    direction: SpindleDirection::Cw,
                },
            ]
        );
    }

    #[test]
    fn direction_reversal_stops_spindle_before_reversing() {
        let mut updates = Vec::new();
        updates.extend(op(
            "cw",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "ccw",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Ccw,
            Coolant::Flood,
        ));
        let items = operation_events(updates, POS, false);
        let events = events_of(&items);
        let stop_idx = events
            .iter()
            .position(|e| {
                matches!(
                    e,
                    Event::Spindle {
                        rpm,
                        direction: SpindleDirection::Cw
                    } if *rpm == 0.
                )
            })
            .expect("missing spindle stop before reversal");
        let ccw_idx = events
            .iter()
            .position(|e| {
                matches!(
                    e,
                    Event::Spindle {
                        rpm,
                        direction: SpindleDirection::Ccw
                    } if *rpm == 6000.
                )
            })
            .expect("missing CCW spindle start");
        assert!(stop_idx < ccw_idx);
        // Same tool and pose, so the second ToolChange is still omitted, while
        // the stop/restart around reversal is preserved.
        assert_eq!(
            events
                .iter()
                .filter(|e| matches!(e, Event::ToolChange { .. }))
                .count(),
            1
        );
    }

    #[test]
    fn work_offset_change_stops_spindle_before_work_offset() {
        let mut updates = Vec::new();
        updates.extend(op(
            "g54",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "g55",
            2,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        let items = operation_events(updates, POS, false);
        let events = events_of(&items);
        let stop_idx = events
            .iter()
            .position(|e| matches!(e, Event::Spindle { rpm, .. } if *rpm == 0.))
            .expect("missing spindle stop before work offset change");
        let g55_idx = events
            .iter()
            .position(|e| matches!(e, Event::WorkOffset { number: 2 }))
            .expect("missing G55 work offset");
        assert!(stop_idx < g55_idx);
    }

    #[test]
    fn changed_tool_number_length_register_or_pose_stops_spindle_before_tool_change() {
        for (label, next_number, next_h, next_pose) in [
            ("changed tool number", 2, 1, POS),
            ("changed length register", 1, 2, POS),
            ("declared pose reset", 1, 1, [5., 0., 10.]),
        ] {
            let mut updates = Vec::new();
            updates.extend(op(
                "a",
                1,
                "d5",
                1,
                1,
                POS,
                6000.,
                SpindleDirection::Cw,
                Coolant::Flood,
            ));
            updates.extend(op(
                "b",
                1,
                "d5",
                next_number,
                next_h,
                next_pose,
                6000.,
                SpindleDirection::Cw,
                Coolant::Flood,
            ));
            let items = operation_events(updates, POS, false);
            let events = events_of(&items);
            let stop_idx = events
                .iter()
                .position(|e| matches!(e, Event::Spindle { rpm, .. } if *rpm == 0.))
                .unwrap_or_else(|| panic!("{label}: missing spindle stop"));
            let second_tc = events
                .iter()
                .enumerate()
                .filter(|(_, e)| matches!(e, Event::ToolChange { .. }))
                .nth(1)
                .map(|(i, _)| i)
                .unwrap_or_else(|| panic!("{label}: missing second tool change"));
            assert!(
                stop_idx < second_tc,
                "{label}: spindle must stop before the second tool change"
            );
        }
    }

    #[test]
    fn segmented_runs_keep_spindle_on_across_same_tool_boundaries() {
        let make_updates = || {
            let mut updates = Vec::new();
            updates.extend(op(
                "a",
                1,
                "d5",
                1,
                1,
                POS,
                6000.,
                SpindleDirection::Cw,
                Coolant::Flood,
            ));
            updates.extend(op(
                "b",
                1,
                "d5",
                1,
                1,
                POS,
                6000.,
                SpindleDirection::Cw,
                Coolant::Flood,
            ));
            updates.extend(op(
                "c",
                1,
                "d5",
                1,
                1,
                POS,
                4000.,
                SpindleDirection::Cw,
                Coolant::Off,
            ));
            updates.extend(op(
                "d",
                1,
                "d8",
                2,
                2,
                POS,
                3000.,
                SpindleDirection::Cw,
                Coolant::Flood,
            ));
            updates
        };
        let seg = operation_events(make_updates(), POS, true);
        let unseg = operation_events(make_updates(), POS, false);
        // Segmentation for offline MaterialCheck(after_operation=...) must not
        // change the posted control/motion event stream.
        assert_eq!(events_of(&seg), events_of(&unseg));

        let b_a = seg
            .iter()
            .position(|item| matches!(item, Item::Boundary(id) if id == "a"))
            .expect("missing segment boundary after op a");
        let b_b = seg
            .iter()
            .position(|item| matches!(item, Item::Boundary(id) if id == "b"))
            .expect("missing segment boundary after op b");
        let b_c = seg
            .iter()
            .position(|item| matches!(item, Item::Boundary(id) if id == "c"))
            .expect("missing segment boundary after op c");
        let b_d = seg
            .iter()
            .position(|item| matches!(item, Item::Boundary(id) if id == "d"))
            .expect("missing segment boundary after op d");
        assert!(b_a < b_b && b_b < b_c && b_c < b_d);

        // No spindle stop between same-tool ops a -> b -> c; op c updates only
        // RPM and coolant without stopping.
        assert!(
            !seg[..b_c]
                .iter()
                .any(|item| matches!(item, Item::Event(e) if matches!(e.as_ref(), Event::Spindle { rpm, .. } if *rpm == 0.)))
        );
        assert!(seg[b_b + 1..b_c].iter().any(|item| matches!(
            item,
            Item::Event(e) if matches!(e.as_ref(), Event::Spindle { rpm, direction: SpindleDirection::Cw } if *rpm == 4000.)
        )));
        // Tool change c -> d flushes coolant/spindle stop after boundary c and
        // before d's tool change.
        let tc_stop = seg[b_c + 1..b_d]
            .iter()
            .position(|item| matches!(item, Item::Event(e) if matches!(e.as_ref(), Event::Spindle { rpm, .. } if *rpm == 0.)))
            .expect("missing spindle stop before tool change to op d");
        let tc_d = seg[b_c + 1..b_d]
            .iter()
            .position(|item| matches!(item, Item::Event(e) if matches!(e.as_ref(), Event::ToolChange { number: 2, .. })))
            .expect("missing tool change for op d");
        assert!(tc_stop < tc_d);
        // Final stop flushes cleanly after the final operation's boundary.
        assert!(seg[b_d + 1..].iter().any(|item| matches!(
            item,
            Item::Event(e) if matches!(e.as_ref(), Event::Coolant { mode: Coolant::Off })
        )));
        assert!(seg[b_d + 1..].iter().any(|item| matches!(
            item,
            Item::Event(e) if matches!(e.as_ref(), Event::Spindle { rpm, .. } if *rpm == 0.)
        )));
    }

    #[test]
    fn zero_rpm_operation_is_not_merged() {
        let mut updates = Vec::new();
        updates.extend(op(
            "cut",
            1,
            "d5",
            1,
            1,
            POS,
            6000.,
            SpindleDirection::Cw,
            Coolant::Flood,
        ));
        updates.extend(op(
            "non_spinning",
            1,
            "d5",
            1,
            1,
            POS,
            0.,
            SpindleDirection::Cw,
            Coolant::Off,
        ));
        let items = operation_events(updates, POS, false);
        let events = events_of(&items);
        let stops = events
            .iter()
            .filter(|e| matches!(e, Event::Spindle { rpm, .. } if *rpm == 0.))
            .count();
        // End of 'cut' + begin of 'non_spinning' + end of 'non_spinning'.
        assert_eq!(stops, 3);
    }
}
