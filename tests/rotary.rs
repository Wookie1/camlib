//! Roughing and finishing a mesh round a rotary axis (#4), against profiles
//! worked by hand: a cam's closed form, a square bar's own section, and the
//! closed forms of the ridges between passes.
use camlib::{
    dexel::*,
    kinematics::PoseMove,
    motion::*,
    operation::OperationPlan,
    pocket::Operation,
    regeneration,
    stock::*,
    stream::*,
    stream_verification::Binding,
    tool::*,
    verification::Status,
};
use serde_json::{Value, json};
use std::{
    f64::consts::{PI, TAU},
    sync::atomic::AtomicBool,
};

fn tool(shape: CutterShape, diameter: f64) -> ToolAssembly {
    ToolAssembly {
        id: "t".into(),
        cutter: Cutter {
            id: "c".into(),
            name: String::new(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: 12.,
            overall_length_mm: 60.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 45.,
        gauge_length_mm: 80.,
        holders: vec![HolderSection {
            z_min_mm: 45.,
            z_max_mm: 80.,
            radius_min_mm: 8.,
            radius_max_mm: 8.,
        }],
    }
}
/// A prism along X from 0 to `length` of a section of (y, z) points about the
/// axis, as a closed mesh.
fn prism(section: &[[f64; 2]], length: f64, error: f64) -> Value {
    let mut triangles: Vec<[Vec3; 3]> = vec![];
    for (a, b) in section.iter().zip(section.iter().cycle().skip(1)) {
        let at = |x: f64, p: &[f64; 2]| [x, p[0], p[1]];
        triangles.push([at(0., a), at(length, a), at(length, b)]);
        triangles.push([at(0., a), at(length, b), at(0., b)]);
        triangles.push([[0.; 3], at(0., b), at(0., a)]);
        triangles.push([[length, 0., 0.], at(length, a), at(length, b)]);
    }
    json!({
        "version": 1, "units": "mm", "triangles": triangles,
        "surface_error_mm": error, "source": null,
    })
}
fn operation(kind: &str, surface: Value, fields: Value) -> Operation {
    let mut op = json!({
        "kind": kind, "id": "r", "tool": "t", "surface": surface,
        "axis": { "point_mm": [0., 0., 0.], "direction": [1., 0., 0.], "zero": [0., 0., 1.] },
        "floor_radius_mm": 2., "allowance_mm": 0., "tolerance_mm": 0.01,
        "clearance_radius_mm": 30., "feed_radius_mm": 24.,
        "feed_mm_min": 500., "plunge_mm_min": 100., "spindle_rpm": 6000.,
        "work_offset": 1, "tool_number": 1, "length_register": 1, "coolant": "flood",
    });
    for (key, value) in fields.as_object().unwrap() {
        op[key] = value.clone();
    }
    serde_json::from_value(op).unwrap()
}
fn view() -> Stock {
    Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., -20., -20.],
        max_mm: [12., 20., 20.],
        cell_size_mm: 1.,
        max_cells: 10_000,
    })
    .unwrap()
}
fn plan(
    op: Operation,
    tool: &ToolAssembly,
    solid: Option<&DexelStock>,
) -> Result<(Vec<Motion>, Value), String> {
    let never = || false;
    let stock = view();
    let mut plan =
        OperationPlan::prepare_with_stock(op, tool, &stock, [-10., 5., 35.], 1, &never)?;
    if let Some(solid) = solid {
        plan.read_solid(solid, &WorkFrame::identity(), &never)?;
    }
    let mut out: Vec<Motion> = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &never)? {
        m.validate_pose_feed(None)?;
        assert_eq!(m.id, out.len() as u64 + 1);
        let from = out.last().map_or([-10., 5., 35.], |l| l.curve.end());
        assert_eq!(m.curve.start(), from, "move {}", m.id);
        out.push(m);
    }
    plan.finish_report(&never)?;
    // The tool ends up again, over the axis at the clearance.
    let end = out.last().unwrap().curve.end();
    assert!(end[1].abs() < 1e-9 && (end[2] - 30.).abs() < 1e-9, "{end:?}");
    Ok((out, serde_json::to_value(plan.report()).unwrap()))
}
/// (along, angle from +Z toward +Y, distance from the axis) of the tip over
/// the cutting moves, at both ends and the middle of each piece, every piece
/// held to what it is written as (the head of `src/rotary.rs`): its ends are
/// places on centre, and between them the tool turns evenly while its tip runs
/// straight, never farther from the place the joints are at than the chord's
/// share of the tolerance, a quarter.
///
/// So where the distance changes while the tool turns the middle is not on
/// centre. With the ends r0 and r1 out and h either side of the middle's
/// radius, half the way between the tips is (r1 - r0) / 2 sin h beside that
/// radius and (r0 + r1) / 2 cos h along it. Down past a corner of the square
/// from 13.803368 at 62 degrees to 13.514724 at 63.5 that is 0.0019 beside.
fn tips(moves: &[Motion], tolerance_mm: f64) -> Vec<[f64; 3]> {
    let mut out = vec![];
    for m in moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-3, None).unwrap();
        let at = [0., 0.5, 1.].map(|s| pose.pose(s).unwrap());
        // Along the tool's own radius, and beside it the way angles grow.
        let [from, middle, to] = at.map(|p| {
            let ([_, y, z], [_, sin, cos]) = (p.tip, p.axis);
            [y * sin + z * cos, y * cos - z * sin]
        });
        for end in [from, to] {
            assert!(end[0] > 0. && end[1].abs() < 1e-9, "move {}: {end:?}", m.id);
        }
        let ([_, sin0, cos0], [_, sin1, cos1]) = (at[0].axis, at[2].axis);
        let h = (sin1 * cos0 - cos1 * sin0).atan2(cos1 * cos0 + sin1 * sin0) / 2.;
        let mean = (from[0] + to[0]) / 2.;
        let worked = [mean * h.cos(), (to[0] - from[0]) / 2. * h.sin()];
        for (is, by_hand) in middle.iter().zip(worked) {
            assert!((is - by_hand).abs() < 1e-9, "move {}: {middle:?} {worked:?}", m.id);
        }
        let off = (middle[0] - mean).hypot(middle[1]);
        assert!(off <= tolerance_mm / 4. + 1e-9, "move {}: {off}", m.id);
        for p in at {
            out.push([p.tip[0], p.tip[1].atan2(p.tip[2]), p.tip[1].hypot(p.tip[2])]);
        }
    }
    out
}

/// A cam: a circle of radius 15 whose centre is 4 above the axis.
fn cam() -> Value {
    let n = 720;
    let section: Vec<[f64; 2]> = (0..n)
        .map(|k| {
            let t = TAU * f64::from(k) / f64::from(n);
            [15. * t.sin(), 4. + 15. * t.cos()]
        })
        .collect();
    // Chords of half a degree are 15 (1 - cos 0.25 deg) = 0.000143 inside.
    prism(&section, 12., 1.5e-4)
}

#[test]
fn a_cam_is_finished_to_its_closed_form() {
    // A ball of radius 3 on centre rests on the circle where its centre is
    // 18 from the circle's: at c along the radius at angle t,
    // c^2 - 8 c cos t + 16 = 18^2, so c = 4 cos t + sqrt(324 - 16 sin^2 t)
    // and the tip is 3 nearer the axis.
    let tip = |t: f64| 4. * t.cos() + (324. - 16. * t.sin().powi(2)).sqrt() - 3.;
    assert!((tip(0.) - 19.).abs() < 1e-12 && (tip(PI) - 11.).abs() < 1e-12);
    for pattern in ["rings", "helix", "along"] {
        let op = operation(
            "rotary_finish",
            cam(),
            json!({
                "pattern": pattern, "x_mm": [2., 10.],
                "stepover": { "kind": "distance", "distance_mm": 2. },
            }),
        );
        let (moves, report) = plan(op, &tool(CutterShape::Ball, 6.), None).unwrap();
        let cut = tips(&moves, 0.01);
        for [x, t, r] in &cut {
            let truth = tip(*t);
            // Never into the cam, and off it by the tolerance and the mesh's
            // own error at most.
            assert!(*r >= truth - 1e-6, "{pattern} {t}: {r} {truth}");
            assert!(*r <= truth + 0.01 + 3e-4, "{pattern} {t}: {r} {truth}");
            assert!((2. - 1e-9..=10. + 1e-9).contains(x));
        }
        // All the way round, within a step.
        for k in 0..36 {
            let t = f64::from(k) * PI / 18. - PI;
            let near = |a: f64| (a - t).sin().abs() < 0.09 && (a - t).cos() > 0.;
            for x in [2., 6., 10.] {
                assert!(
                    cut.iter().any(|c| near(c[1]) && (c[0] - x).abs() <= 1.001),
                    "{pattern}: nothing near {x} at {t}"
                );
            }
        }
        assert_eq!(report["unproven_moves"], json!(0));
        // One stay-down run: down once, and up once.
        let count = |k: MoveKind| moves.iter().filter(|m| m.kind == k).count();
        assert_eq!(count(MoveKind::Plunge), 1);
        assert_eq!(count(MoveKind::Retract), 1);
        if pattern == "helix" {
            // Always on the same way round, never back.
            let mut turned = 0.;
            for m in moves.iter().filter(|m| m.kind == MoveKind::Cut) {
                if let AxisLaw::Turn { angle_rad, .. } = m.axis {
                    assert!(angle_rad >= 0.);
                    turned += angle_rad;
                }
            }
            // 8 mm in steps of 2: four turns, and a ring at each end.
            assert!((turned - 6. * TAU).abs() < 1e-9, "{turned}");
        }
    }
}

#[test]
fn steps_between_passes_leave_the_ridge_asked_for() {
    // A round bar of radius 15 (octuply fine facets).
    let n = 1440;
    let section: Vec<[f64; 2]> = (0..n)
        .map(|k| {
            let t = TAU * f64::from(k) / f64::from(n);
            [15. * t.sin(), 15. * t.cos()]
        })
        .collect();
    let bar = prism(&section, 12., 5e-5);
    let scallop = |pattern: &str, h: f64| {
        operation(
            "rotary_finish",
            bar.clone(),
            json!({
                "pattern": pattern, "x_mm": [2., 10.],
                "stepover": { "kind": "scallop", "height_mm": h },
            }),
        )
    };
    // Rings with a ball of radius 3 on a level profile: h = 3 - sqrt(9 -
    // L^2/4), L = 2 sqrt(6 h - h^2) = 0.976524 for h = 0.04.
    let (_, report) = plan(scallop("rings", 0.04), &tool(CutterShape::Ball, 6.), None).unwrap();
    let step = report["largest_step"].as_f64().unwrap();
    assert!((step - 0.976524).abs() < 1e-5, "{step}");
    // ceil(8 / 0.976524) = 9 steps, ten rings.
    assert_eq!(report["passes"], json!(10));
    // Along the bar with a flat end (7.4): r (sec(d/2) - 1) = h, d = 2
    // acos(15 / 15.05) = 0.163073 for h = 0.05: 38.5 to the turn, so 39.
    let (_, report) = plan(scallop("along", 0.05), &tool(CutterShape::Flat, 6.), None).unwrap();
    let step = report["largest_step"].as_f64().unwrap();
    assert!((step - 0.163073).abs() < 1e-5, "{step}");
    assert_eq!(report["passes"], json!(39));
    // With a ball the ridge is where two circles of radius 3, their centres
    // 18 from the axis and d apart round it, cross nearer the axis:
    // 18 cos(d/2) - sqrt(9 - 324 sin^2(d/2)) = 15.04.
    let (_, report) = plan(scallop("along", 0.04), &tool(CutterShape::Ball, 6.), None).unwrap();
    let half = report["largest_step"].as_f64().unwrap() / 2.;
    let ridge = 18. * half.cos() - (9. - 324. * half.sin().powi(2)).sqrt() - 15.;
    assert!((ridge - 0.04).abs() < 1e-5, "{ridge}");
}

const HALF: f64 = 10.;
fn square_bar() -> Value {
    prism(
        &[[-HALF, HALF], [HALF, HALF], [HALF, -HALF], [-HALF, -HALF]],
        12.,
        0.,
    )
}
/// The least distance from the axis of a flat cutter's tip on centre at an
/// angle, `gap` off the square everywhere: by brute force over points of the
/// square's sides.
fn over_square(t: f64, radius: f64, gap: f64) -> f64 {
    let (sin, cos) = t.sin_cos();
    let mut best = 0f64;
    for k in 0..=800 {
        let s = -HALF + 2. * HALF * f64::from(k) / 800.;
        for [y, z] in [[s, HALF], [s, -HALF], [HALF, s], [-HALF, s]] {
            let (up, across) = (y * sin + z * cos, y * cos - z * sin);
            // The cutter grown by the gap: its flank by all of it, its end
            // by the gap beneath, round at the rim.
            let out = (across.abs() - radius).max(0.);
            if out < gap || across.abs() <= radius {
                best = best.max(up + (gap * gap - out * out).max(0.).sqrt());
            }
        }
    }
    best
}

#[test]
fn a_square_bar_is_roughed_in_levels_and_finished() {
    let flat = tool(CutterShape::Flat, 8.);
    let rough = |fields: Value| {
        let mut all = json!({
            "rows": "rings", "x_mm": [0., 12.], "stepover_mm": 3., "stepdown_mm": 1.5,
            "stock_radius_mm": 15., "allowance_mm": 0.3, "tolerance_mm": 0.02,
        });
        for (key, value) in fields.as_object().unwrap() {
            all[key] = value.clone();
        }
        operation("rotary_rough", square_bar(), all)
    };
    for rows in ["rings", "along"] {
        let (moves, report) = plan(rough(json!({ "rows": rows })), &flat, None).unwrap();
        let cut = tips(&moves, 0.02);
        // Never nearer the square than the allowance.
        for [_, t, r] in &cut {
            let least = over_square(*t, 4., 0.3);
            assert!(*r >= least - 1e-3, "{rows} {t}: {r} {least}");
        }
        // Everywhere as near as the cutter fits, but beside the places where
        // a corner comes under its rim and the distance jumps. (Rows along
        // the bar are 0.2 rad apart.)
        for k in (0..72).filter(|_| rows == "rings") {
            let t = f64::from(k) * PI / 36. - PI;
            let most = [-0.05, 0., 0.05]
                .map(|d| over_square(t + d, 4., 0.3))
                .into_iter()
                .fold(0., f64::max);
            let near = cut
                .iter()
                .filter(|c| (c[1] - t).cos() > 0.05f64.cos())
                .map(|c| c[2])
                .fold(f64::INFINITY, f64::min);
            assert!(near <= most + 0.05, "{rows} {t}: {near} {most}");
        }
        // The least the cutter fits to is 10.3 at a face: from 15 down by
        // 1.5, 13.5, 12, 10.5 and the last at 9, where it only rides.
        assert_eq!(report["levels"], json!(4), "{rows}");
        // The first level is a stepdown below the stock.
        let first = cut.iter().map(|c| c[2]).take(20).fold(f64::INFINITY, f64::min);
        assert!(first >= 13.5 - 0.01, "{rows}: {first}");
    }
    // Entered down a ramp, none steeper than it was allowed.
    let (moves, report) = plan(rough(json!({ "ramp_angle_rad": 0.1 })), &flat, None).unwrap();
    let (mut ramps, mut straight) = (0, 0);
    for m in moves.iter().filter(|m| m.kind == MoveKind::Plunge) {
        let (a, b) = (m.curve.start(), m.curve.end());
        let (ra, rb) = (a[1].hypot(a[2]), b[1].hypot(b[2]));
        let along: f64 = (0..3).map(|i| (b[i] - a[i]).powi(2)).sum::<f64>().sqrt();
        // No entry comes nearer the square than a cut may.
        let least = over_square(b[1].atan2(b[2]), 4., 0.3);
        assert!(rb >= least - 1e-3, "{:?}: {rb} {least}", m.curve);
        if ra > 15. + 1e-6 {
            // From the feed radius: a ramp starts at the stock's top.
            straight += usize::from(rb < 15. - 0.02);
        } else if ra - rb > 1e-6 {
            // Also where the row under the ramp climbs. At the first level
            // the ramp is 1.5 / tan 0.1 / 2 = 7.475 long either way, and the
            // row climbs to a corner after 13.5 x 0.461 = 6.22 of that.
            assert!((ra - rb) / along <= 0.1f64.sin() + 2e-3, "{:?}", m.curve);
            ramps += 1;
        }
    }
    // Straight down only where the report says so: at the last level, where
    // the cutter's end already climbs with the face it rides on.
    assert!(ramps > 0 && straight > 0, "{ramps} {straight}");
    assert_eq!(report["plunged_entries"], json!(straight));
    // Finished: on the square as near as the cutter gets, and never in it.
    let finish = operation(
        "rotary_finish",
        square_bar(),
        json!({
            "pattern": "helix", "x_mm": [0., 12.],
            "stepover": { "kind": "distance", "distance_mm": 3. },
        }),
    );
    let (moves, _) = plan(finish, &flat, None).unwrap();
    for [_, t, r] in tips(&moves, 0.01) {
        assert!(r >= over_square(t, 4., 0.) - 1e-3, "{t}: {r}");
        let most = [-0.01, 0., 0.01]
            .map(|d| over_square(t + d, 4., 0.))
            .into_iter()
            .fold(0., f64::max);
        assert!(r <= most + 0.02, "{t}: {r} {most}");
    }
}

#[test]
fn roughing_cuts_the_stock_that_is_left() {
    // Square stock 24 on a side round the square of 20: its faces stand 12
    // from the axis and its corners 17. A full bar of 17 would be cut from
    // 15.5 down everywhere; over the faces there is nothing above 12.
    let stock = DexelStock::new(DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0., -12., -12.],
        max_mm: [12., 12., 12.],
        cell_size_mm: 0.5,
        max_rays: 100_000,
        max_intervals: 1_000_000,
            blank: None,
    })
    .unwrap();
    let op = operation(
        "rotary_rough",
        square_bar(),
        json!({
            "rows": "along", "x_mm": [0., 12.], "stepover_mm": 3., "stepdown_mm": 1.5,
            "stock_radius_mm": 17., "allowance_mm": 0.3,
        }),
    );
    let flat = tool(CutterShape::Flat, 8.);
    let (full, report) = plan(op.clone(), &flat, None).unwrap();
    assert_eq!(report["stock_read"], json!(false));
    let (left, report) = plan(op.clone(), &flat, Some(&stock)).unwrap();
    assert_eq!(report["stock_read"], json!(true));
    let over_a_face = |moves: &[Motion]| {
        tips(moves, 0.01)
            .into_iter()
            .filter(|c| (4. * c[1]).cos() > 0.95)
            .map(|c| c[2])
            .fold(0., f64::max)
    };
    // The cutter's rim reaches a little beyond the face's middle, and a cell
    // is known to its corner.
    assert!(over_a_face(&full) > 15.4);
    assert!(over_a_face(&left) < 13.6, "{}", over_a_face(&left));
    let length = |moves: &[Motion]| -> f64 {
        moves
            .iter()
            .filter(|m| m.kind == MoveKind::Cut)
            .map(|m| m.curve.prepare(1e-3).unwrap().length_mm())
            .sum()
    };
    assert!(length(&left) < 0.8 * length(&full));
    // Stock beyond the radius that was stated is not cut blind.
    let mut low = serde_json::to_value(&op).unwrap();
    low["stock_radius_mm"] = json!(15.);
    let e = plan(serde_json::from_value(low).unwrap(), &flat, Some(&stock)).unwrap_err();
    assert!(e.contains("stock_radius_mm"), "{e}");
}

/// One operation run on a whole box of stock in a setup of a shared job. The
/// box is 24 across the setup's Y and 32 along its Z, whatever `frame` makes
/// of that in the part: the stock is the part's.
fn run_in(frame: &WorkFrame, box_mm: [Vec3; 2], operation: &Operation) -> (Vec<Motion>, Value, DexelStock) {
    let (motions, _, report, stock) = run_manifest(&manifest_in(frame, box_mm, operation));
    (motions, report, stock)
}
fn manifest_in(frame: &WorkFrame, box_mm: [Vec3; 2], operation: &Operation) -> StreamManifest {
    serde_json::from_value(json!({
        "version": 1, "run": { "id": "run", "revision": "1" },
        "stock": { "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": box_mm[0], "max_mm": box_mm[1],
            "cell_size_mm": 1., "max_rays": 1_000_000, "max_intervals": 10_000_000 },
        "tools": [tool(CutterShape::Flat, 6.)], "operations": [operation],
        "initial_position_mm": [0., 0., 40.], "sweep": SweepOptions::default(),
        "indexed": { "frame": frame, "view": { "version": 1, "units": "mm", "min_mm": [0., -12., -16.],
            "max_mm": [18., 12., 16.], "cell_size_mm": 1., "max_cells": 1_000_000 } },
    }))
    .unwrap()
}
/// The moves of a run, what its checks say of each, its operation's report and
/// the stock it leaves.
fn run_manifest(m: &StreamManifest) -> (Vec<Motion>, Vec<Option<Status>>, Value, DexelStock) {
    let never = AtomicBool::new(false);
    let mut producer = StreamProducer::new(m.clone()).unwrap();
    let mut receiver = StreamReceiver::new(m.clone()).unwrap();
    let binding = m.verification.as_ref().map(|_| Binding::new(m).unwrap());
    let (mut motions, mut checks, mut report) = (vec![], vec![], Value::Null);
    regeneration::run_uncached(&mut producer, &never, |bytes| {
        match u16::from_le_bytes([bytes[10], bytes[11]]) {
            11 => motions.push(receiver.accept(bytes, DEFAULT_FRAME_LIMIT)?),
            7 => {
                let control = decode_operation_control(m, bytes, DEFAULT_FRAME_LIMIT)?;
                if control["stage"] == "end" {
                    report = control["report"].clone();
                }
            }
            8 => {
                let binding = binding.as_ref().unwrap();
                let record = binding.decode(bytes, receiver.completed(), motions.last())?;
                checks.push(record.check.motion_status());
            }
            _ => {}
        }
        Ok(())
    })
    .unwrap();
    let stock = producer.run_stock().dexel().unwrap().clone();
    (motions, checks, report, stock)
}
/// Two levels of a pocket 10 by 10 wrapped at radius 20, down to 13.
fn wrapped_pocket() -> Operation {
    let axis = json!({ "point_mm": [0., 0., 0.], "direction": [1., 0., 0.], "zero": [0., 0., 1.] });
    let cutting = json!({
        "id": "r", "tool": "t", "feed_mm_min": 500., "plunge_mm_min": 100., "spindle_rpm": 6000.,
        "work_offset": 1, "tool_number": 1, "length_register": 1, "coolant": "off", "clearance_z_mm": 5.,
        "tolerance_mm": 1e-5,
    });
    let mut pocket = json!({
        "kind": "pocket", "top_z_mm": 0., "floor_z_mm": -7., "stepdown_mm": 3.5, "stepover_mm": 3.,
        "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
        "region": { "version": 1, "units": "mm", "name": "p", "boundary_error_mm": 0., "components": [{
            "outer": { "vertices": [[4., -5., 0.], [14., -5., 0.], [14., 5., 0.], [4., 5., 0.]] }, "holes": [],
        }] },
    });
    for (key, value) in cutting.as_object().unwrap() {
        pocket[key] = value.clone();
    }
    serde_json::from_value(json!({
        "kind": "wrap", "id": "r", "tool": "t", "work": pocket, "axis": axis, "radius_mm": 20.,
        "stock_radius_mm": 20., "tolerance_mm": 0.02,
        "walls": { "kind": "parallel", "held_at": "surface" },
    }))
    .unwrap()
}
/// Rows along a bar 14 square, from over the top round to the side: the first
/// level, at 14, meets a box 16 high, and not at its side, 12 from the axis.
fn roughed_square() -> Operation {
    operation(
        "rotary_rough",
        prism(&[[-7., 7.], [7., 7.], [7., -7.], [-7., -7.]], 18., 0.),
        json!({
            "rows": "along", "x_mm": [0., 18.], "turn_rad": [-1.2, 1.9], "stepover_mm": 3., "stepdown_mm": 6.,
            "stock_radius_mm": 20., "allowance_mm": 0.3, "tolerance_mm": 0.05,
        }),
    )
}
/// How far a move takes the tip straight out from the axis, when it is one of
/// the ways out of a cut.
fn outward(m: &Motion) -> Option<f64> {
    let (a, b) = (m.curve.start(), m.curve.end());
    let grown = b[1].hypot(b[2]) - a[1].hypot(a[2]);
    let straight = (a[0] - b[0]).abs() < 1e-9 && (a[1] * b[2] - a[2] * b[1]).abs() < 1e-6;
    let leaves = matches!(m.kind, MoveKind::Retract | MoveKind::Rapid);
    (leaves && straight && grown > 1e-9).then_some(grown)
}
/// Each way out of a cut: where it starts, and how much of it is fed and how
/// much is rapid.
fn lifts(motions: &[Motion]) -> Vec<(Vec3, [f64; 2])> {
    let mut out: Vec<(Vec3, [f64; 2])> = vec![];
    let mut open = false;
    for pair in motions.windows(2) {
        let (before, m) = (&pair[0], &pair[1]);
        let Some(grown) = outward(m) else {
            open = false;
            continue;
        };
        if !open && before.kind.cuts() {
            out.push((m.curve.start(), [0.; 2]));
            open = true;
        }
        if open && let Some((_, shares)) = out.last_mut() {
            shares[usize::from(m.kind == MoveKind::Rapid)] += grown;
        }
    }
    out
}

#[test]
fn a_tool_leaves_work_round_the_axis_at_rapid_once_it_is_clear() {
    // The box is 24 by 32, so its corners are 20 from the axis and nothing is
    // further out. Over the pocket its top is flat, 16 up, and the pocket is
    // 5 / 20 = 0.25 rad to either side of its middle. A 6 mm cutter in it, 13
    // or more from the axis, has all of its end within 0.25 + 3 / 13 of that
    // middle, where the top is at most 16 / cos(0.481) = 18.05 from the axis.
    for (what, op, feed_radius, reach) in [
        ("wrapped pocket", wrapped_pocket(), 25., 18.05),
        ("rotary roughing", roughed_square(), 24., 20.),
    ] {
        let mut m = manifest_in(
            &WorkFrame::identity(),
            [[0., -12., -16.], [18., 12., 16.]],
            &op,
        );
        m.verification = Some(
            serde_json::from_value(json!({
                "scene": null, "stock_contact": camlib::stock_contact::Options::default(),
            }))
            .unwrap(),
        );
        let [off, on] = [false, true].map(|rapid| {
            m.rapid_retracts = rapid;
            let (motions, checks, report, stock) = run_manifest(&m);
            assert_eq!(checks.len(), motions.len(), "{what}");
            for (c, m) in checks.iter().zip(&motions) {
                assert_eq!(*c, Some(Status::Clear), "{what}, rapid {rapid}: {m:?}");
            }
            // Counted one after the other, and all of them by the plan.
            assert!((1..).zip(&motions).all(|(id, m)| m.id == id), "{what}");
            assert_eq!(report["moves"], json!(motions.len()), "{what}");
            (motions, stock.volume())
        });
        // The same work is cut.
        let cuts = |motions: &[Motion]| -> Vec<(Curve, AxisLaw)> {
            motions
                .iter()
                .filter(|m| m.kind.cuts() && m.kind != MoveKind::Retract)
                .map(|m| (m.curve.clone(), m.axis))
                .collect()
        };
        assert_eq!(cuts(&off.0), cuts(&on.0), "{what}");
        assert_eq!(
            (off.1.removed_lower_mm3, off.1.removed_upper_mm3),
            (on.1.removed_lower_mm3, on.1.removed_upper_mm3),
            "{what}"
        );
        let (fed, split) = (lifts(&off.0), lifts(&on.0));
        assert!(!fed.is_empty() && fed.len() == split.len(), "{what}: {fed:?} {split:?}");
        for ((from, was), (start, is)) in fed.iter().zip(&split) {
            assert_eq!(from, start, "{what}");
            let r = from[1].hypot(from[2]);
            // Fed all the way to where rapids run, unless it is asked for.
            assert!((was[0] - (feed_radius - r)).abs() < 1e-6, "{what} from {r}: {was:?}");
            // Asked for, only as far as stock may stand: a cell beyond it, a
            // quarter of one by the search and a cell's half diagonal by the
            // rays. It goes as far out either way.
            assert!(r + is[0] <= reach + 1. + 0.25 + 0.75, "{what} from {r}: {is:?}");
            assert!((was[0] + was[1] - is[0] - is[1]).abs() < 1e-6, "{what}: {was:?} {is:?}");
        }
    }
}

#[test]
fn work_in_a_turned_setup_reads_the_stock_where_the_part_has_it() {
    // The setup turned a quarter about the bar: its Z is the part's -Y and
    // its Y the part's Z, so its point (x, y, z) is the part's (x, -z, y).
    // The same box in the setup, 24 wide and 32 high, is 32 by 24 in the
    // part. Read as if the setup were not turned it would lie on its side:
    // 12 from the axis under the tool where it is 16.
    let turned = WorkFrame {
        origin_mm: [0.; 3],
        x: [1., 0., 0.],
        y: [0., 0., 1.],
        z: [0., -1., 0.],
    };
    let boxes = [
        (WorkFrame::identity(), [[0., -12., -16.], [18., 12., 16.]]),
        (turned, [[0., -16., -12.], [18., 16., 12.]]),
    ];
    let work = [("wrapped pocket", wrapped_pocket()), ("rotary roughing", roughed_square())];
    for (what, op) in work {
        let [(plain, first, left), (motions, second, right)] =
            boxes.clone().map(|(frame, size)| run_in(&frame, size, &op));
        assert_eq!(first["stock_read"], json!(true), "{what}");
        assert_eq!(second["stock_read"], json!(true), "{what}");
        assert!(plain.iter().filter(|m| m.kind == MoveKind::Cut).count() > 4);
        // In the setup's own coordinates it is the same work, move by move.
        assert_eq!(plain.len(), motions.len(), "{what}");
        for (a, b) in plain.iter().zip(&motions) {
            assert_eq!((a.kind, a.feed_mm_min), (b.kind, b.feed_mm_min), "{what} {}", a.id);
            for (p, q) in [(a.curve.start(), b.curve.start()), (a.curve.end(), b.curve.end())] {
                assert!((0..3).all(|i| (p[i] - q[i]).abs() < 1e-7), "{what} {}: {p:?} {q:?}", a.id);
            }
        }
        // And it takes as much from the part, where the part is.
        let (a, b) = (left.volume(), right.volume());
        assert!(a.removed_lower_mm3 > 50., "{what}: {a:?}");
        for (p, q) in [
            (a.removed_lower_mm3, b.removed_lower_mm3),
            (a.removed_upper_mm3, b.removed_upper_mm3),
        ] {
            assert!((p - q).abs() < 0.02 * q, "{what}: {p} {q}");
        }
        // The rays along the bar: what the first box has at (y, z) the
        // second has at the part's (-z, y). Places well inside what is cut or
        // left, where the two sweeps' own bounds decide nothing.
        let along = |stock: &DexelStock, y: f64, z: f64| -> f64 {
            let (spec, grid) = (stock.spec(), stock.grid());
            let cell = |w: usize, at: f64| ((at - spec.min_mm[w]) / grid.step_mm[w]).floor() as usize;
            stock.rays(0)[cell(2, z) * grid.cells[1] + cell(1, y)]
                .possible
                .as_slice()
                .iter()
                .map(|s| s[1] - s[0])
                .sum()
        };
        for y in [-10.5, 0.5, 2.5, 10.5] {
            for z in [-15.5, 0.5, 5.5, 14.5, 15.5] {
                let (p, q) = (along(&left, y, z), along(&right, -z, y));
                assert!((p - q).abs() < 0.1, "{what} at {y} {z}: {p} {q}");
            }
        }
    }
}

#[test]
fn a_pocket_wrapped_on_a_square_bar_starts_from_the_bar() {
    // Drawn 5 mm to either side at a radius of 12 on a bar 24 square: at
    // 5 / 12 rad the face is 12 / cos(5 / 12) = 13.12 from the axis, 1.12 over
    // the drawn top.
    let region = json!({ "version": 1, "units": "mm", "name": "p", "boundary_error_mm": 0., "components": [{
                "outer": { "vertices": [[4., -5., 0.], [14., -5., 0.], [14., 5., 0.], [4., 5., 0.]] }, "holes": [],
            }] });
    let work = json!({
            "kind": "pocket", "id": "r", "tool": "t", "top_z_mm": 0., "floor_z_mm": -4., "stepdown_mm": 2.,
            "stepover_mm": 2., "radial_allowance_mm": 0., "bottom_allowance_mm": 0., "feed_mm_min": 500.,
            "plunge_mm_min": 100., "spindle_rpm": 6000., "work_offset": 1, "tool_number": 1, "length_register": 1,
            "coolant": "off", "clearance_z_mm": 10., "tolerance_mm": 1e-5,
            "region": region,
        });
    let wrapped: Operation = serde_json::from_value(json!({
        "kind": "wrap", "id": "r", "tool": "t", "radius_mm": 12., "stock_radius_mm": 17., "tolerance_mm": 0.02,
        "axis": { "point_mm": [0., 0., 0.], "direction": [1., 0., 0.], "zero": [0., 0., 1.] },
        "walls": { "kind": "parallel", "held_at": "surface" },
        "work": work,
    }))
    .unwrap();
    let (motions, report, _) = run_in(
        &WorkFrame::identity(),
        [[0., -12., -12.], [18., 12., 12.]],
        &wrapped,
    );
    // An upper bound: the face climbs there, and the bar is read in cells of
    // 1 mm, twice. It is never above the radius that was stated.
    let top = report["work_top_mm"].as_f64().unwrap();
    assert!((1.12..=5.).contains(&top), "{top}");
    let distance = |p: Vec3| p[1].hypot(p[2]);
    let first = motions.iter().find(|m| m.kind == MoveKind::Cut).unwrap();
    // The first depth is a stepdown under the bar, the last the floor.
    assert!(distance(first.curve.start()) >= 12. + top - 2. - 1e-6, "{first:?}");
    let lowest = motions
        .iter()
        .map(|m| distance(m.curve.end()))
        .fold(f64::INFINITY, f64::min);
    assert!((lowest - 8.).abs() < 0.02, "{lowest}");
}

#[test]
fn numbers_that_cannot_work_are_refused_by_name() {
    let refusal = |kind: &str, fields: Value| {
        let mut all = if kind == "rotary_rough" {
            json!({
                "rows": "rings", "x_mm": [0., 12.], "stepover_mm": 3., "stepdown_mm": 1.5,
                "stock_radius_mm": 15.,
            })
        } else {
            json!({
                "pattern": "rings", "x_mm": [0., 12.],
                "stepover": { "kind": "distance", "distance_mm": 3. },
            })
        };
        for (key, value) in fields.as_object().unwrap() {
            all[key] = value.clone();
        }
        plan(
            operation(kind, square_bar(), all),
            &tool(CutterShape::Flat, 8.),
            None,
        )
        .unwrap_err()
    };
    for (kind, fields, says) in [
        ("rotary_finish", json!({ "feed_radius_mm": 14. }), "14.1"),
        ("rotary_finish", json!({ "clearance_radius_mm": 40. }), "starts 35"),
        ("rotary_finish", json!({ "floor_radius_mm": 0. }), "floor_radius_mm"),
        (
            "rotary_finish",
            json!({ "pattern": "helix", "turn_rad": [0., 1.] }),
            "turn_rad",
        ),
        (
            "rotary_finish",
            json!({ "stepover": { "kind": "distance", "distance_mm": 9. } }),
            "diameter",
        ),
        ("rotary_rough", json!({ "stepover_mm": 5. }), "stepover_mm"),
        ("rotary_rough", json!({ "stepdown_mm": 13. }), "stepdown_mm"),
        ("rotary_rough", json!({ "stock_radius_mm": 25. }), "25"),
    ] {
        let e = refusal(kind, fields);
        assert!(e.contains(says), "{e}");
    }
}
