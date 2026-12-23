//! Planar work wrapped onto a cylinder (#4), against what the drawing says
//! and what a cylinder of the cutter's size cuts: every check here works on
//! the poses of the written moves with its own arithmetic, and no planner,
//! wrap or stock code decides what is right.
use camlib::{
    dexel::*,
    dynamics::RotaryLimits,
    kinematics::{Kinematics, PoseMove, RotaryJoint, Side},
    motion::*,
    operation::OperationPlan,
    pocket::Operation,
    pose_lowering::{BlockLaw, LoweredBlock, LoweringOptions, lower},
    rotary::straight_runs,
    stock::*,
    surface::SurfaceMesh,
    tool::*,
    wrap::{WrapOperation, target, target_after},
};
use serde_json::{Value, json};
use std::{
    collections::HashMap,
    f64::consts::{PI, TAU},
};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

/// The wrap radius, and the axis along setup +X through the origin with
/// angles from +Z.
const R: f64 = 20.;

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
        stickout_mm: 40.,
        gauge_length_mm: 70.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 70.,
            radius_min_mm: 10.,
            radius_max_mm: 10.,
        }],
    }
}
fn axis() -> Value {
    json!({ "point_mm": [0., 0., 0.], "direction": [1., 0., 0.], "zero": [0., 0., 1.] })
}
fn common(work: &mut Value) {
    for (key, value) in [
        ("id", json!("w")),
        ("tool", json!("t")),
        ("clearance_z_mm", json!(5.)),
        ("feed_mm_min", json!(400.)),
        ("plunge_mm_min", json!(100.)),
        ("spindle_rpm", json!(8000.)),
        ("work_offset", json!(1)),
        ("tool_number", json!(1)),
        ("length_register", json!(1)),
        ("coolant", json!("off")),
        ("tolerance_mm", json!(1e-5)),
    ] {
        work.as_object_mut()
            .unwrap()
            .entry(key)
            .or_insert(value);
    }
}
fn wrap(mut work: Value, walls: Value) -> WrapOperation {
    common(&mut work);
    serde_json::from_value(json!({
        "id": "w", "tool": "t", "work": work, "axis": axis(),
        "radius_mm": R, "stock_radius_mm": R, "walls": walls, "tolerance_mm": 0.004,
    }))
    .unwrap()
}
fn parallel() -> Value {
    json!({ "kind": "parallel", "held_at": "surface" })
}
fn polygon(rings: &[&[[f64; 2]]]) -> Value {
    let ring = |r: &[[f64; 2]]| json!({ "vertices": r.iter().map(|p| [p[0], p[1], 0.]).collect::<Vec<_>>() });
    json!({
        "version": 1, "units": "mm", "name": "drawing", "boundary_error_mm": 0.,
        "components": [{
            "outer": ring(rings[0]),
            "holes": rings[1..].iter().map(|r| ring(r)).collect::<Vec<_>>(),
        }],
    })
}
fn pocket(region: Value, floor: f64) -> Value {
    json!({
        "kind": "pocket", "region": region, "top_z_mm": 0., "floor_z_mm": floor,
        "stepdown_mm": 1.5, "stepover_mm": 2., "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
    })
}
fn trace(paths: Value, depth: f64) -> Value {
    json!({
        "kind": "trace", "paths": paths, "top_z_mm": 0., "depth_z_mm": depth, "stepdown_mm": 1.5,
    })
}

fn plan(op: WrapOperation, tool: &ToolAssembly) -> Result<(Vec<Motion>, Value), String> {
    let never = || false;
    let stock = Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-20., -20., -20.],
        max_mm: [60., 20., 20.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    })
    .unwrap();
    let mut plan = OperationPlan::prepare_with_stock(
        Operation::Wrap(op),
        tool,
        &stock,
        [0., 3., 40.],
        1,
        &never,
    )?;
    let mut out: Vec<Motion> = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &never)? {
        m.validate_pose_feed(None)?;
        assert_eq!(m.id, out.len() as u64 + 1);
        let from = out.last().map_or([0., 3., 40.], |l| l.curve.end());
        assert_eq!(m.curve.start(), from, "move {}", m.id);
        out.push(m);
    }
    plan.finish_report(&never)?;
    Ok((out, serde_json::to_value(plan.report()).unwrap()))
}
/// A tool's place: its tip and its axis.
struct Place {
    tip: Vec3,
    axis: Vec3,
}
/// The places of the moves of a kind, at most `step` apart.
fn places(moves: &[Motion], kind: impl Fn(MoveKind) -> bool, step: f64) -> Vec<Place> {
    let mut out = vec![];
    for m in moves.iter().filter(|m| kind(m.kind)) {
        let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-3, None).unwrap();
        let (a, b) = (m.curve.start(), m.curve.end());
        let length = (0..3).map(|i| (b[i] - a[i]).powi(2)).sum::<f64>().sqrt();
        let count = (length / step).ceil().max(2.) as usize;
        for k in 0..=count {
            let p = pose.pose(k as f64 / count as f64).unwrap();
            out.push(Place {
                tip: p.tip,
                axis: p.axis,
            });
        }
    }
    out
}
/// The angle from +Z toward +Y.
fn turn(p: Vec3) -> f64 {
    p[1].atan2(p[2])
}
fn on_bar(x: f64, turn: f64, r: f64) -> Vec3 {
    [x, r * turn.sin(), r * turn.cos()]
}
/// How far a point is inside a flat cutter of radius `radius`: less than
/// zero outside it.
fn depth_in(p: &Place, q: Vec3, radius: f64) -> f64 {
    let d: Vec3 = std::array::from_fn(|i| q[i] - p.tip[i]);
    let h: f64 = (0..3).map(|i| d[i] * p.axis[i]).sum();
    let across = (d.iter().map(|v| v * v).sum::<f64>() - h * h).max(0.).sqrt();
    h.min(radius - across)
}

#[test]
fn a_pocket_never_cuts_past_its_outline_round_the_part() {
    // 10 mm round by 14 along on a 40 mm bar, 3 deep, 6 mm cutter. Its long
    // walls run along the bar at +-5/20 = +-0.25 rad. On centre at radius 20
    // the cutter reaches asin(3/20) = 0.150568 rad round, so its centre may
    // go to 0.099432 rad; the plain offset, (5 - 3)/20 = 0.1, would cut
    // 0.0114 mm into both.
    let region = polygon(&[&[[2., -5.], [16., -5.], [16., 5.], [2., 5.]]]);
    let (moves, report) = plan(
        wrap(pocket(region, -3.), parallel()),
        &tool(CutterShape::Flat, 6.),
    )
    .unwrap();
    let cut: Vec<Place> = places(&moves, MoveKind::cuts, 1.)
        .into_iter()
        .filter(|p| (p.tip[1].hypot(p.tip[2]) - 17.).abs() < 0.01)
        .collect();
    assert!(!cut.is_empty());
    let reach = (3f64 / R).asin();
    let most = cut.iter().map(|p| turn(p.tip) + reach).fold(f64::NEG_INFINITY, f64::max);
    let least = cut.iter().map(|p| turn(p.tip) - reach).fold(f64::INFINITY, f64::min);
    for wall in [most, -least] {
        assert!(wall <= 0.25 + 1e-9, "{wall}");
        // Short of it by the path's own tolerance, not by an oval.
        assert!((0.25 - wall) * R < 0.005, "{wall}");
    }
    let along = cut.iter().map(|p| p.tip[0]);
    let (low, high) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
        (a.min(x), b.max(x))
    });
    assert!(low - 3. >= 2. - 1e-9 && low - 3. < 2.005, "{low}");
    assert!(high + 3. <= 16. + 1e-9 && high + 3. > 15.995, "{high}");
    // 7.3 at the floor: 17 sin(asin(3/17) - asin(3/20)) = 0.4561.
    let wall = report["wall_deviation_mm"].as_f64().unwrap();
    assert!((wall - 0.4561).abs() < 5e-5, "{wall}");
    // 7.2: 3 / asin(3/20) = 19.9245.
    let plane = report["planning_radius_mm"].as_f64().unwrap();
    assert!((plane - 19.9245).abs() < 5e-5, "{plane}");
    // It ends with the tool up again, over the axis.
    let last = moves.last().unwrap().curve.end();
    assert!(last[1].abs() < 1e-9 && last[2] >= 25.);
}

#[test]
fn slanted_walls_and_an_island_are_never_cut_into() {
    // Brute force: points on the bar's surface that lie outside the drawing
    // by more than rounding, against the cylinder of the cutter at every
    // place it cuts at.
    let outer = [[0., -9.], [22., -3.], [18., 12.], [3., 8.]];
    let island = [[10., -1.], [9., 4.], [13., 3.]];
    let region = polygon(&[&outer, &island]);
    let (moves, report) = plan(
        wrap(pocket(region, -1.5), parallel()),
        &tool(CutterShape::Flat, 4.),
    )
    .unwrap();
    let inside = |ring: &[[f64; 2]], p: [f64; 2]| {
        // Least distance to the sides' lines, positive to their left.
        ring.iter()
            .zip(ring.iter().cycle().skip(1))
            .map(|(a, b)| {
                let d = [b[0] - a[0], b[1] - a[1]];
                (d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])) / d[0].hypot(d[1])
            })
            .fold(f64::INFINITY, f64::min)
    };
    // Turned so that its inside is to the left as well.
    let turned_round: Vec<[f64; 2]> = island.iter().rev().copied().collect();
    let island_inside = |p: [f64; 2]| inside(&turned_round, p);
    let cut = places(&moves, MoveKind::cuts, 0.4);
    let (mut kept, mut cleared) = (0, 0);
    for i in 0..56 {
        for j in 0..56 {
            let p = [-2.5 + 0.5 * f64::from(i), -11. + 0.45 * f64::from(j)];
            let q = on_bar(p[0], p[1] / R, R);
            let (o, h) = (inside(&outer, p), island_inside(p));
            if o < -1e-6 || h > 1e-6 {
                kept += 1;
                let deep = cut.iter().map(|c| depth_in(c, q, 2.)).fold(f64::NEG_INFINITY, f64::max);
                assert!(deep <= 1e-6, "{p:?} is cut {deep} deep");
            } else if o > 2.2 && h < -2.2 {
                // And what is a cutter's width from every wall is cleared.
                cleared += 1;
                assert!(cut.iter().any(|c| depth_in(c, q, 2.) > 0.), "{p:?} is left");
            }
        }
    }
    assert!(kept > 500 && cleared > 100, "{kept} {cleared}");
    // The most an oblique wall keeps: 20 (tan f - f), cos f = sin t / t,
    // t = asin(2/20) = 0.1001674. sin t / t = 0.9983286, f = 0.057825, and
    // tan f - f = f^3 / 3 + 2 f^5 / 15 = 0.00006453: 0.00129 mm.
    let slant = report["oblique_wall_stock_mm"].as_f64().unwrap();
    assert!((slant - 0.00129).abs() < 5e-6, "{slant}");
}

/// A mark with arcs, not its own mirror image.
fn mark(shift: f64) -> Value {
    json!([
        { "start_mm": [4., 2. + shift], "segments": [
            { "kind": "line", "end_mm": [12., 2. + shift] },
            { "kind": "arc", "center_mm": [12., 5. + shift], "sweep_rad": PI },
            { "kind": "line", "end_mm": [9., 11. + shift] },
        ]},
        { "start_mm": [4., 7. + shift], "segments": [
            { "kind": "arc", "center_mm": [5.5, 7. + shift], "sweep_rad": -TAU },
        ]},
    ])
}

#[test]
fn engraving_keeps_its_depth_and_reads_the_right_way_round() {
    for shape in [
        CutterShape::Ball,
        CutterShape::Chamfer {
            included_angle_rad: PI / 3.,
            tip_diameter_mm: 0.1,
        },
    ] {
        let (moves, _) = plan(wrap(trace(mark(0.), -0.2), parallel()), &tool(shape, 1.)).unwrap();
        let cut = places(&moves, |k| k == MoveKind::Cut, 0.2);
        for p in &cut {
            let r = p.tip[1].hypot(p.tip[2]);
            assert!((19.8 - 0.0011..=19.8 + 1e-9).contains(&r), "{r}");
            // On centre: the axis is the radius through the tip.
            for i in 1..3 {
                assert!((p.axis[i] - p.tip[i] / r).abs() < 1e-3);
            }
            assert_eq!(p.axis[0], 0.);
        }
        // The first stroke starts 4 along and 2 round: seen from outside
        // with +X to the right, +Y is up, so 0.1 rad toward setup +Y.
        assert!((cut[0].tip[0] - 4.).abs() < 1e-9);
        assert!((turn(cut[0].tip) - 0.1).abs() < 1e-9);
        // The far side of the arc is at (15, 5): 0.25 rad round.
        let far = cut
            .iter()
            .max_by(|a, b| a.tip[0].total_cmp(&b.tip[0]))
            .unwrap();
        assert!((far.tip[0] - 15.).abs() < 0.002);
        assert!((turn(far.tip) - 0.25).abs() < 0.02);
    }
}

#[test]
fn a_letter_reads_forwards_from_outside() {
    // An F 8 high, engraved 0.2 deep: its stem from (4, 2) up to (4, 10), its
    // long arm at the top to (9, 10), its short one to (7.5, 6.5). Mirrored
    // either way it is no F.
    let line = |from: [f64; 2], to: [f64; 2]| json!({ "start_mm": from, "segments": [{ "kind": "line", "end_mm": to }] });
    let letter = json!([
        line([4., 2.], [4., 10.]),
        line([4., 10.], [9., 10.]),
        line([4., 6.5], [7.5, 6.5]),
    ]);
    // The tip is 19.8 from the axis at the angle y / 20 from +Z. With the
    // axis along +X the angle grows toward +Y, along -X toward -Y: for (9,
    // 10) that is 0.5 rad, 19.8 (sin, cos) = (9.492626, 17.376135); for the
    // foot of the stem 0.1 rad and for the short arm's end 0.325.
    let ends = [
        ([4., 2.], [4., 1.976702, 19.701082]),
        ([9., 10.], [9., 9.492626, 17.376135]),
        ([7.5, 6.5], [7.5, 6.322314, 18.763484]),
    ];
    for way in [1., -1.] {
        let mut op = wrap(trace(letter.clone(), -0.2), parallel());
        op.axis.direction = [way, 0., 0.];
        let (moves, _) = plan(op, &tool(CutterShape::Ball, 1.)).unwrap();
        let cut = places(&moves, |k| k == MoveKind::Cut, 0.2);
        for (drawn, [x, y, z]) in ends {
            let at = [way * x, way * y, z];
            let near = cut
                .iter()
                .map(|p| (0..3).map(|i| (p.tip[i] - at[i]).powi(2)).sum::<f64>().sqrt())
                .fold(f64::INFINITY, f64::min);
            assert!(near < 2e-6, "{way} {drawn:?}: {near}");
        }
        // As someone outside sees it who stands before the letter's middle
        // (y = 6, 0.3 rad) with the axis' direction to the right: up is then
        // the direction that with "to the right" makes a right-handed pair
        // whose normal points at them.
        let (sin, cos) = 0.3f64.sin_cos();
        let (right, toward) = ([way, 0., 0.], [0., way * sin, cos]);
        let up = [
            toward[1] * right[2] - toward[2] * right[1],
            toward[2] * right[0] - toward[0] * right[2],
            toward[0] * right[1] - toward[1] * right[0],
        ];
        let seen = |p: &Place| -> [f64; 2] {
            [right, up].map(|d| (0..3).map(|i| p.tip[i] * d[i]).sum())
        };
        // Top right the long arm, 19.8 sin(0.2) = 3.9337 above the middle;
        // the short one, 0.4950 above it, ends sooner; below only the stem.
        let farthest = |low: f64, high: f64| {
            cut.iter()
                .map(seen)
                .filter(|p| (low..high).contains(&p[1]))
                .map(|p| p[0])
                .fold(f64::NEG_INFINITY, f64::max)
        };
        assert!((farthest(3.9, 4.) - 9.).abs() < 1e-6);
        assert!((farthest(0.45, 0.55) - 7.5).abs() < 1e-6);
        assert!((farthest(-4., 0.4) - 4.).abs() < 1e-6);
        assert!(cut.iter().map(seen).all(|p| p[0] > 4. - 1e-9 && p[1].abs() < 3.94));
    }
}

#[test]
fn work_across_the_far_side_is_the_same_work_turned() {
    // Half a turn on: across the angle where a wrapped angle would jump.
    let cutter = tool(CutterShape::Ball, 1.);
    let run = |shift: f64| {
        let (moves, report) = plan(wrap(trace(mark(shift), -0.2), parallel()), &cutter).unwrap();
        let cut: Vec<Motion> = moves
            .into_iter()
            .filter(|m| m.kind == MoveKind::Cut)
            .collect();
        (cut, report)
    };
    let (here, _) = run(0.);
    let (there, report) = run(PI * R - 5.);
    assert_eq!(here.len(), there.len());
    let (sin, cos) = (PI - 5. / R).sin_cos();
    for (a, b) in here.iter().zip(&there) {
        let [x, y, z] = a.curve.end();
        // Angles grow from +Z to +Y.
        let turned = [x, y * cos + z * sin, z * cos - y * sin];
        for (p, q) in turned.iter().zip(b.curve.end()) {
            assert!((p - q).abs() < 1e-9, "{turned:?} {:?}", b.curve.end());
        }
    }
    let round = report["turn_rad"].as_array().unwrap();
    assert!(round[0].as_f64().unwrap() < PI && round[1].as_f64().unwrap() > PI);
}

fn fourth_axis() -> camlib::kinematics::PreparedKinematics {
    Kinematics {
        joints: vec![RotaryJoint {
            word: "A".into(),
            side: Side::Work,
            axis: [-1., 0., 0.],
            point_mm: [0.; 3],
            travel_rad: None,
            wraps: true,
            max_rate_rad_s: 1.,
            max_acceleration_rad_s2: None,
        }],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    }
    .prepare()
    .unwrap()
}

#[test]
fn a_straight_line_goes_round_three_times_as_one_move_of_the_joints() {
    let paths = json!([{ "start_mm": [5., 0.], "segments": [
        { "kind": "line", "end_mm": [17., 3. * TAU * R] },
    ]}]);
    let (moves, _) = plan(
        wrap(trace(paths, -1.), parallel()),
        &tool(CutterShape::Flat, 3.),
    )
    .unwrap();
    let cut: Vec<Motion> = moves
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .cloned()
        .collect();
    let turned: f64 = cut
        .iter()
        .map(|m| match m.axis {
            AxisLaw::Turn { angle_rad, .. } => angle_rad,
            _ => 0.,
        })
        .sum();
    assert!((turned - 3. * TAU).abs() < 1e-9);
    let frame = WorkFrame::identity();
    let runs = straight_runs(&cut, &frame, &fourth_axis(), 70.).unwrap();
    assert_eq!(runs.len(), 1);
    // In place of what the chain says, the joints' own straight move: within
    // the path's share of the tolerance of it everywhere.
    let machine = fourth_axis();
    let n = cut.len() as f64;
    let first = PoseMove::of(&cut[0], &frame, 1e-3, None).unwrap().pose(0.).unwrap();
    let start = machine.solve_axis(first.axis, [0.; 2]).unwrap()[0].rotary_rad;
    let from = machine.linear(first.tip, &start, 70.);
    // The table turns with the angle: solved from the first quarter piece.
    let little = PoseMove::of(&cut[0], &frame, 1e-3, None).unwrap().pose(1.).unwrap();
    let next = machine.solve_axis(little.axis, [0.; 2]).unwrap()[0].rotary_rad;
    let sign = (next[0] - start[0]).signum();
    for (k, m) in cut.iter().enumerate().step_by(37) {
        let p = PoseMove::of(m, &frame, 1e-3, None).unwrap().pose(0.5).unwrap();
        let s = (k as f64 + 0.5) / n;
        let joints = camlib::kinematics::Joints {
            linear_mm: [from[0] + 12. * s, from[1], from[2]],
            rotary_rad: [start[0] + sign * 3. * TAU * s, 0.],
        };
        let truth = machine.forward(&joints, 70.);
        let off = (0..3).map(|i| (truth.tip[i] - p.tip[i]).powi(2)).sum::<f64>().sqrt();
        assert!(off <= 0.001 + 1e-9, "piece {k}: {off}");
    }
}

fn lowered(moves: &[Motion], tip_tolerance_mm: f64) -> Vec<LoweredBlock> {
    lower(
        moves,
        &WorkFrame::identity(),
        &fourth_axis(),
        70.,
        [0.; 2],
        &RotaryLimits {
            max_feed_mm_min: 5000.,
            rapid_feed_mm_min: None,
            max_axis_feed_mm_min: None,
            max_normal_accel_mm_s2: None,
        },
        &LoweringOptions {
            law: BlockLaw::Joints,
            tip_tolerance_mm,
            axis_tolerance_rad: 1e-4,
            pole_limit_rad: 0.,
            reposition_rate_share: 1.,
        },
        &NEVER,
    )
    .unwrap()
}

#[test]
fn each_straight_segment_is_one_block_on_a_machine_with_one_rotary_joint() {
    // Along, three turns of a screw, once round, and back slantwise, 1 mm
    // deep: the tip 19 from the axis. y is arc length at 20.
    let round = TAU * R;
    let corners = [
        [5., 0.],
        [17., 0.],
        [5., 3. * round],
        [5., 4. * round],
        [9., 3.9 * round],
    ];
    let paths = json!([{ "start_mm": corners[0], "segments": corners[1..]
        .iter()
        .map(|p| json!({ "kind": "line", "end_mm": p }))
        .collect::<Vec<_>>() }]);
    let (moves, _) = plan(
        wrap(trace(paths, -1.), parallel()),
        &tool(CutterShape::Flat, 3.),
    )
    .unwrap();
    let planned = moves.iter().filter(|m| m.kind == MoveKind::Cut).count();
    assert!(planned > 300, "{planned}");
    let blocks = lowered(&moves, 0.002);
    let cut: Vec<_> = blocks
        .iter()
        .filter(|b| b.motion.kind == MoveKind::Cut)
        .collect();
    assert_eq!(cut.len(), 4);
    // The rapids and the plunge are straight moves of the joints as well:
    // onto the centre line, over the work, down to it; up, and back over.
    assert!(blocks.len() <= 20, "{}", blocks.len());
    for (b, ends) in cut.iter().zip(corners.windows(2)) {
        let (from, to) = (ends[0], ends[1]);
        // The way over the part at radius 19, and its time at 400 mm/min.
        let turned = (to[1] - from[1]) / R;
        let way = (to[0] - from[0]).hypot(19. * turned);
        assert!((b.path_mm - way).abs() < 2e-4 * way, "{} {way}", b.path_mm);
        assert!((b.seconds - 60. * way / 400.).abs() < 1e-3 * b.seconds);
        assert_eq!(b.motion.feed_mm_min, Some(400.));
        // The table turns about -X, so the part's angle, from +Z to +Y,
        // comes under the tool when the joint has turned by its negative.
        let [a, z] = b.joints.map(|j| j.rotary_rad[0]);
        assert!((z - a + turned).abs() < 1e-9, "{a} {z} {turned}");
        // The joints run straight between the block's ends: undone by hand,
        // the tip is on the drawn line wrapped at 19 all the way.
        for k in 0..=200 {
            let s = f64::from(k) / 200.;
            let q: Vec3 = std::array::from_fn(|i| {
                let [p, q] = b.joints.map(|j| j.linear_mm[i]);
                p + s * (q - p)
            });
            let (sin, cos) = (a + s * (z - a)).sin_cos();
            // The tip is 70 below the gauge point; the table's turn undone.
            let (y, h) = (q[1], q[2] - 70.);
            let tip = [q[0], y * cos - h * sin, y * sin + h * cos];
            let want = on_bar(
                from[0] + s * (to[0] - from[0]),
                (from[1] + s * (to[1] - from[1])) / R,
                19.,
            );
            for i in 0..3 {
                assert!((tip[i] - want[i]).abs() < 2e-3, "{tip:?} {want:?}");
            }
        }
    }
    // Once round ends where it began, and is no less a move for that.
    let ring = &cut[2].motion;
    let (p, q) = (ring.curve.start(), ring.curve.end());
    assert!((0..3).all(|i| (p[i] - q[i]).abs() < 1e-9), "{p:?} {q:?}");
    // A lowering held to less than the plan's own chords joins none of them
    // rather than leave its tolerance.
    let fine = lowered(&moves, 0.0002);
    assert!(fine.len() > planned, "{}", fine.len());
}

#[test]
fn radial_walls_are_finished_off_centre() {
    // 12 mm round (+-0.3 rad) by 14 along, 3 deep, 6 mm cutter.
    let region = polygon(&[&[[2., -6.], [16., -6.], [16., 6.], [2., 6.]]]);
    let walls = json!({ "kind": "radial", "tolerance_mm": 0.01, "lead_mm": 1. });
    let (moves, report) = plan(
        wrap(pocket(region, -3.), walls),
        &tool(CutterShape::Flat, 6.),
    )
    .unwrap();
    let cut = places(&moves, MoveKind::cuts, 0.4);
    // Brute force on the drawn walls, which are radial planes and planes
    // square to the bar: no place of the cutter goes into one, and at every
    // height some place touches it. (An on-centre cutter would be 0.42 mm
    // into the first two or leave as much.)
    for r in [17.3, 18., 19., 19.95] {
        let walls = [
            on_bar(9., 0.3, r),
            on_bar(9., -0.3, r),
            on_bar(2., 0.05, r),
            on_bar(16., 0.05, r),
        ];
        for q in walls {
            let deepest = cut
                .iter()
                .map(|p| depth_in(p, q, 3.))
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(deepest <= 0.003, "{q:?}: {deepest}");
            assert!(deepest >= -0.01, "{q:?}: {deepest}");
        }
    }
    // Neither into the corners' two walls, nor under the floor.
    for k in 0..=20 {
        for q in [
            on_bar(2. + 0.7 * f64::from(k), 0.3, 18.),
            on_bar(2. + 0.7 * f64::from(k), -0.3, 18.),
            on_bar(2., 0.03 * f64::from(k) - 0.3, 18.),
            on_bar(16., 0.03 * f64::from(k) - 0.3, 18.),
            on_bar(2. + 0.7 * f64::from(k), 0.03 * f64::from(k) - 0.3, 17. - 0.003),
        ] {
            assert!(cut.iter().all(|p| depth_in(p, q, 3.) <= 0.003), "{q:?}");
        }
    }
    // Walls along and round the bar do not twist.
    assert_eq!(report["wall_deviation_mm"].as_f64().unwrap(), 0.);
    // The cutter comes to touch both walls of a corner, 3 from each, and
    // leaves its own radius there: 3 (sqrt(2) - 1) = 1.242641.
    let stays = report["wall_corner_stock_mm"].as_f64().unwrap();
    assert!((stays - 1.242641).abs() < 0.002, "{stays}");
    // Between the corners nothing stays.
    assert!(report["wall_stock"].is_null(), "{}", report["wall_stock"]);
    assert_eq!(report["diagnostics"], json!([]));
}

/// The slot of the two tests below, 4 to either side and with a round end of 4
/// about x 12: how many places the pass goes through, and what it says, each
/// place `on` the round (an angle from the axis) held against it.
fn round_end(outer: Value, on: &[f64]) -> (usize, Value) {
    let region = json!({
        "version": 1, "units": "mm", "name": "slot", "boundary_error_mm": 0.,
        "components": [{ "outer": { "vertices": outer }, "holes": [] }],
    });
    let walls = json!({ "kind": "radial", "tolerance_mm": 0.02, "lead_mm": 0.5 });
    let (moves, report) =
        plan(wrap(pocket(region, -3.), walls), &tool(CutterShape::Flat, 6.)).unwrap();
    let stated = report["wall_deviation_mm"].as_f64().unwrap();
    let stated = report["wall_stock"]["stock_mm"]
        .as_f64()
        .map_or(stated, |stock| stock.max(stated));
    assert!(stated > 0. && stated <= 0.02, "{stated}");
    let cut = places(&moves, MoveKind::cuts, 0.1);
    for angle in on {
        let (sin, cos) = angle.sin_cos();
        for r in [17.3, 18.5, 19.95] {
            let q = on_bar(12. + 4. * cos, 4. * sin / R, r);
            let deepest = cut
                .iter()
                .map(|p| depth_in(p, q, 3.))
                .fold(f64::NEG_INFINITY, f64::max);
            // The path's error is 0.004.
            assert!(deepest.abs() <= stated + 0.004, "{angle} {r}: {deepest} {stated}");
        }
    }
    // Within what the walls may be off by nothing needs to be done.
    assert_eq!(report["diagnostics"], json!([]));
    (moves.len(), report)
}

#[test]
fn a_radial_wall_round_an_arc_is_as_far_off_as_it_says() {
    // A cutter of 3 in a round of 4: beside the arc it is parallel to one
    // radius of the bar and the walls on either side are along others, so it
    // goes round clear of them and stays off by some.
    let on: Vec<f64> = (-8..=8).map(|k| f64::from(k) / 6.).collect();
    round_end(json!([[4., -4., 0.], [12., -4., 1.], [12., 4., 0.], [4., 4., 0.]]), &on);
}

#[test]
fn a_curve_drawn_as_lines_is_one_round_and_not_a_row_of_corners() {
    // The same end as 24 lines, 7.5 degrees apart: in each bend a cutter of 3
    // leaves 3 (sec 3.75 - 1) = 0.0064, which these walls may be off by.
    let on: Vec<f64> = (0..=24).map(|k| (7.5 * f64::from(k) - 90.).to_radians()).collect();
    let mut outer = vec![[4., -4., 0.]];
    outer.extend(on.iter().map(|a| [12. + 4. * a.cos(), 4. * a.sin(), 0.]));
    outer.push([4., 4., 0.]);
    let (moves, report) = round_end(json!(outer), &on);
    let stock = report["wall_stock"]["stock_mm"].as_f64().unwrap();
    assert!(stock > 0.0064, "{stock}");
    assert!(moves < 250, "{moves}");
}

#[test]
fn a_slanted_radial_wall_is_as_far_off_as_it_says() {
    // A corner cut off at 45 degrees in the drawing, 6 deep with a 12 mm
    // cutter: along that wall the rulings turn. The report's number holds
    // for the brute-force one, and is not far above it.
    let region = polygon(&[&[
        [0., -14.],
        [24., -14.],
        [40., 2.],
        [40., 14.],
        [0., 14.],
    ]]);
    let walls = json!({ "kind": "radial", "tolerance_mm": 0.05, "lead_mm": 1. });
    let (moves, report) = plan(
        wrap(pocket(region, -6.), walls),
        &tool(CutterShape::Flat, 12.),
    )
    .unwrap();
    let stated = report["wall_deviation_mm"].as_f64().unwrap();
    assert!(stated > 0.005 && stated < 0.05, "{stated}");
    let cut = places(&moves, MoveKind::cuts, 0.1);
    let mut worst = 0f64;
    // About the middle of the slanted wall from (24, -14) to (40, 2).
    for (x, y) in [(31., -7.), (32., -6.), (33., -5.)] {
        for r in [14.5, 17., 20.] {
            let q = on_bar(x, y / R, r);
            let deepest = cut
                .iter()
                .map(|p| depth_in(p, q, 6.))
                .fold(f64::NEG_INFINITY, f64::max);
            worst = worst.max(deepest.abs());
            assert!(deepest.abs() <= stated + 0.003, "{x} {r}: {deepest} {stated}");
        }
    }
    assert!(worst > 0.5 * stated, "{worst} {stated}");
    // The wall at x 40, from y 2 to 14, is too short for the cutter to stand
    // beside it parallel to its radii: its rounds in the two corners take 6
    // tan(b / 2) and 6 of it, b = atan(16 / (0.8 r)) the bend from the slanted
    // wall. At the foot that is 3.12 + 6 of 8.4 mm, and only from r = 15 on is
    // there anything between them. The cutter comes to all of that, turning
    // from the one corner to the other on it; at the foot, where the rounds
    // meet, something stays, and the report says where and how much: no less
    // than there is at any height, by brute force.
    let away = |p: &Place, q: Vec3| {
        let d: Vec3 = std::array::from_fn(|i| q[i] - p.tip[i]);
        let h: f64 = (0..3).map(|i| d[i] * p.axis[i]).sum();
        let across = (d.iter().map(|v| v * v).sum::<f64>() - h * h).max(0.).sqrt();
        (across - 6.).max(0.).hypot((-h).max(0.))
    };
    let near: Vec<&Place> = cut.iter().filter(|p| p.tip[0] > 32.).collect();
    let stays = |y: f64, r: f64| {
        let q = on_bar(40., y / R, r);
        near.iter().map(|p| away(p, q)).fold(f64::INFINITY, f64::min)
    };
    let mut most = 0f64;
    for k in 0..=24 {
        let r = 14. + 0.25 * f64::from(k);
        let bend = 16f64.atan2(16. * r / R);
        let (low, high) = (6. * (bend / 2.).tan() * R / r, 6. * R / r);
        let (low, high) = if low + high > 12. {
            let meet = 12. * low / (low + high);
            (meet, meet)
        } else {
            (low, 12. - high)
        };
        for j in 0..=12 {
            let there = stays(2. + low + (high - low) * f64::from(j) / 12., r);
            most = most.max(there);
            // Half a millimetre up all of it is cut to the drawing.
            assert!(r < 14.5 || there <= stated + 0.004, "{r} {j}: {there}");
        }
    }
    let told = &report["wall_stock"];
    let number = |key: &str| told[key].as_f64().unwrap();
    let stock = number("stock_mm");
    assert!(most > 0.03, "{most}");
    // No less, and more by three eighths of the path's 0.004 at most, but for
    // the brute force's own steps.
    assert!(stock >= most - 1e-6 && stock <= most + 0.004, "{stock} {most}");
    assert!((number("x_mm") - 40.).abs() < 1e-6, "{told}");
    assert!((number("radius_mm") - 14.).abs() < 0.1, "{told}");
    assert!((number("turn_rad") - 0.3054).abs() < 0.02, "{told}");
    let said = report["diagnostics"][0].as_str().unwrap();
    assert!(said.contains("x 40.0000") && said.contains("smaller cutter"), "{said}");
}

#[test]
fn what_cannot_be_cut_as_drawn_is_refused_with_its_number() {
    let region = polygon(&[&[[2., -5.], [16., -5.], [16., 5.], [2., 5.]]]);
    let refusal = |op: WrapOperation, t: &ToolAssembly| plan(op, t).unwrap_err();
    // Walls that must be radial to 0.1 mm are 0.4561 mm off it.
    let walls = json!({ "kind": "parallel", "held_at": "surface", "tolerance_mm": 0.1 });
    let e = refusal(
        wrap(pocket(region.clone(), -3.), walls),
        &tool(CutterShape::Flat, 6.),
    );
    assert!(e.contains("0.4561") && e.contains("radial"), "{e}");
    // A cutter as wide as the bar.
    let mut wide = wrap(pocket(region.clone(), -3.), parallel());
    wide.radius_mm = 3.;
    wide.stock_radius_mm = 3.;
    let mut deep = pocket(region.clone(), -1.);
    deep["clearance_z_mm"] = json!(30.);
    wide.work = Box::new({
        common(&mut deep);
        serde_json::from_value(deep).unwrap()
    });
    let e = refusal(wide, &tool(CutterShape::Flat, 6.));
    assert!(e.contains("wider than the part"), "{e}");
    // Below the axis.
    let e = refusal(
        wrap(pocket(region.clone(), -20.), parallel()),
        &tool(CutterShape::Flat, 6.),
    );
    assert!(e.contains("rotary axis"), "{e}");
    // A clearance the stock reaches past.
    let mut low = wrap(pocket(region.clone(), -3.), parallel());
    low.stock_radius_mm = 26.;
    let e = refusal(low, &tool(CutterShape::Flat, 6.));
    assert!(e.contains("clearance_z_mm"), "{e}");
    // An avoid area in the setup's plane says nothing here.
    let mut kept_out = wrap(pocket(region.clone(), -3.), parallel());
    kept_out.limits = serde_json::from_value(json!({
        "avoid": [{ "region": region, "top_z_mm": 30. }],
    }))
    .unwrap();
    let e = refusal(kept_out, &tool(CutterShape::Flat, 6.));
    assert!(e.contains("avoid area"), "{e}");
    // An axis that is not square to the tool the setup starts with.
    let mut leaning = wrap(trace(mark(0.), -0.2), parallel());
    leaning.axis.direction = [0.6, 0., 0.8];
    leaning.axis.zero = [0.8, 0., -0.6];
    let e = refusal(leaning, &tool(CutterShape::Ball, 1.));
    assert!(e.contains("not square"), "{e}");
}

/// Every edge of a closed mesh is shared, and its volume.
fn closed_volume(mesh: &SurfaceMesh) -> f64 {
    let key = |p: Vec3| p.map(|v| (v * 1e7).round() as i64);
    let mut edges: HashMap<([i64; 3], [i64; 3]), i32> = HashMap::new();
    let mut volume = 0.;
    for t in mesh.triangles.iter() {
        for k in 0..3 {
            let (a, b) = (key(t[k]), key(t[(k + 1) % 3]));
            *edges.entry((a.min(b), a.max(b))).or_default() += 1;
        }
        let [a, b, c] = *t;
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2])
            + a[2] * (b[0] * c[1] - b[1] * c[0]))
            / 6.;
    }
    assert!(edges.values().all(|n| n % 2 == 0), "the mesh is open");
    volume
}

#[test]
fn a_keyway_target_is_the_solid_worked_by_hand() {
    // A 6 mm cutter along a 40 mm bar, 3 deep, off both ends of the 10 mm
    // piece. The floor is the plane 17 from the axis and the walls are the
    // planes y = +-3. Its section, between them from z = 17 to the circle:
    // 2 (3/2 sqrt(391) + 200 asin(3/20)) - 6 * 17 = 17.5485 mm2.
    let paths = json!([{ "start_mm": [-8., 0.], "segments": [
        { "kind": "line", "end_mm": [18., 0.] },
    ]}]);
    let op = wrap(trace(paths, -3.), parallel());
    let mesh = target(&op, &tool(CutterShape::Flat, 6.), [0., 10.], 0.02, &NEVER).unwrap();
    let e = mesh.surface_error_mm;
    assert!(e < 0.05, "{e}");
    let volume = closed_volume(&mesh);
    let bar = PI * 400. * 10.;
    let skin = TAU * 20. * 10. + 2. * PI * 400.;
    // The mesh's flats lie about the round skin, within its error.
    assert!((bar - 175.485 - volume).abs() < skin * e / 4., "{volume}");
    // Every corner of the mesh is on a face of that solid, to its error: the
    // skin beside the key, the flat floor or a wall of the key, or an end of
    // the bar where the key is not.
    let mut on = [0usize; 4];
    for p in mesh.triangles.iter().flatten() {
        let r = p[1].hypot(p[2]);
        let in_key = p[2] > 17. + e && p[1].abs() < 3. - e;
        assert!(!in_key && r <= 20. + e, "{p:?}");
        assert!((-e..=10. + e).contains(&p[0]), "{p:?}");
        let faces = [
            (r - 20.).abs() <= e,
            (p[2] - 17.).abs() <= e && p[1].abs() <= 3. + e,
            (p[1].abs() - 3.).abs() <= e && p[2] >= 17. - e,
            p[0].min(10. - p[0]) <= e,
        ];
        assert!(faces.contains(&true), "{p:?}");
        for (n, face) in on.iter_mut().zip(faces) {
            *n += usize::from(face);
        }
    }
    assert!(on.iter().all(|n| *n > 10), "{on:?}");
}

#[test]
fn a_groove_round_the_bar_and_a_pocket_have_their_targets() {
    let cutter = tool(CutterShape::Flat, 6.);
    // Once round and a cutter's width over: a groove 6 wide with its floor
    // at 17, pi (20^2 - 17^2) 6 = 2092.3 mm3.
    let paths = json!([{ "start_mm": [5., 1.], "segments": [
        { "kind": "line", "end_mm": [5., 1. + TAU * R + 6.] },
    ]}]);
    let op = wrap(trace(paths, -3.), parallel());
    let mesh = target(&op, &cutter, [0., 10.], 0.02, &NEVER).unwrap();
    let volume = closed_volume(&mesh);
    let bar = PI * 400. * 10.;
    assert!((bar - 2092.3 - volume).abs() < 30., "{volume}");
    let mut on = [0usize; 2];
    for p in mesh.triangles.iter().flatten() {
        let r = p[1].hypot(p[2]);
        // Off the skin and the bar's ends: the floor, or a wall over it.
        if r < 20. - 0.05 && p[0] > 0.05 && p[0] < 9.95 {
            assert!(p[0] >= 2. - 0.05 && p[0] <= 8. + 0.05, "{p:?}");
            let floor = (r - 17.).abs() < 0.05;
            let wall = (p[0] - 2.).abs().min((p[0] - 8.).abs()) < 0.05 && r > 17. - 0.05;
            assert!(floor || wall, "{p:?}");
            on[0] += usize::from(floor);
            on[1] += usize::from(wall);
        }
    }
    assert!(on.iter().all(|n| *n > 10), "{on:?}");
    // A pocket's walls along the bar are parallel to the cutter at them: at
    // the floor they are 0.42 mm wider than radii (7.3 at the flank's foot,
    // sqrt(17^2 + 3^2) = 17.263 from the axis: asin(3/17.263) - asin(3/20) =
    // 0.0241 rad, 0.416 mm round).
    let region = polygon(&[&[[2., -5.], [16., -5.], [16., 5.], [2., 5.]]]);
    let op = wrap(pocket(region, -3.), parallel());
    let mesh = target(&op, &cutter, [0., 18.], 0.02, &NEVER).unwrap();
    closed_volume(&mesh);
    let widest = mesh
        .triangles
        .iter()
        .flatten()
        .filter(|p| {
            let r = p[1].hypot(p[2]);
            (16.9..17.4).contains(&r) && p[0] > 6. && p[0] < 12.
        })
        .map(|p| turn(*p).abs())
        .fold(0., f64::max);
    let reach = (3f64 / 17f64.hypot(3.)).asin() - (0.15f64).asin();
    assert!((widest - 0.25 - reach).abs() < 0.003, "{widest}");
}

/// A round bar as tri-dexel stock: per ray, what is certainly in it and what
/// may be, from the nearest and the farthest point of the ray's cell.
fn bar(length: f64, radius: f64, cell: f64) -> DexelStock {
    let spec = DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0., -radius, -radius],
        max_mm: [length, radius, radius],
        cell_size_mm: cell,
        max_rays: 1_000_000,
        max_intervals: 10_000_000,
            blank: None,
    };
    let full = DexelStock::new(spec.clone()).unwrap();
    let grid = full.grid();
    let rays = std::array::from_fn(|a| {
        let [u, v] = DexelGrid::cross(a);
        (0..grid.rays(a))
            .map(|i| {
                let c = full.ray_center(a, i);
                let (hu, hv) = (grid.step_mm[u] / 2., grid.step_mm[v] / 2.);
                // The cell's nearest and farthest distance in the bar's own
                // plane, across the ray.
                let span = |c: f64, h: f64| [(c.abs() - h).max(0.), c.abs() + h];
                let (near, far) = if a == 0 {
                    let (y, z) = (span(c[0], hu), span(c[1], hv));
                    (y[0].hypot(z[0]), y[1].hypot(z[1]))
                } else {
                    let [n, f] = if u == 0 { span(c[1], hv) } else { span(c[0], hu) };
                    (n, f)
                };
                let half = |d: f64| (radius * radius - d * d).max(0.).sqrt();
                let list = |d: f64| {
                    let s = if a == 0 {
                        if d <= radius { vec![[0., length]] } else { vec![] }
                    } else if half(d) > 0. {
                        vec![[-half(d), half(d)]]
                    } else {
                        vec![]
                    };
                    Spans::from_vec(s)
                };
                Ray {
                    possible: list(near),
                    certain: list(far),
                }
            })
            .collect()
    });
    DexelStock::from_parts(spec, 0, rays).unwrap()
}

#[test]
fn the_stock_a_wrapped_pocket_leaves_is_its_target() {
    let cutter = tool(CutterShape::Flat, 6.);
    let prepared = cutter.prepare().unwrap();
    let region = polygon(&[&[[3., -5.], [15., -5.], [15., 5.], [3., 5.]]]);
    let op = wrap(pocket(region, -3.), parallel());
    let mesh = target(&op, &cutter, [0., 18.], 0.02, &NEVER).unwrap();
    let whole = {
        // The bar uncut, for a comparison that must fail.
        let paths = json!([{ "start_mm": [-30., 0.], "segments": [
            { "kind": "line", "end_mm": [-20., 0.] },
        ]}]);
        let e = target(
            &wrap(trace(paths, -3.), parallel()),
            &cutter,
            [0., 18.],
            0.02,
            &NEVER,
        )
        .unwrap_err();
        assert!(e.contains("off the bar"), "{e}");
        bar(18., R, 0.4)
    };
    let mut stock = whole.clone();
    let (moves, _) = plan(op, &cutter).unwrap();
    for m in moves.iter().filter(|m| m.kind.cuts()) {
        let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-3, None).unwrap();
        let delta = stock
            .preview_sweep_pose(
                &prepared,
                m,
                &pose,
                1.,
                SweepOptions::default(),
                &NEVER,
            )
            .unwrap();
        stock.apply_delta(&delta).unwrap();
    }
    let compare = |s: &DexelStock| {
        s.compare_solid(&mesh.triangles, mesh.surface_error_mm, 1., &NEVER)
            .unwrap()
    };
    let after = compare(&stock);
    assert_eq!(after.gouge.assessment, SolidAssessment::WithinTolerance);
    assert_ne!(after.residual.assessment, SolidAssessment::DefiniteExcess);
    let before = compare(&whole);
    assert_eq!(before.residual.assessment, SolidAssessment::DefiniteExcess);
}

/// How deep a point is in a pointed cutter with its point at the tip: the
/// least distance to its flank (`slope` of radius per height) and its side.
fn depth_in_point(p: &Place, q: Vec3, slope: f64, tip: f64, radius: f64) -> f64 {
    let d: Vec3 = std::array::from_fn(|i| q[i] - p.tip[i]);
    let h: f64 = (0..3).map(|i| d[i] * p.axis[i]).sum();
    let across = (d.iter().map(|v| v * v).sum::<f64>() - h * h).max(0.).sqrt();
    let flank = (tip + slope * h - across) / (1. + slope * slope).sqrt();
    h.min(flank).min(radius - across)
}
/// Whether a point is inside a closed mesh, by the facets a ray crosses.
fn inside(mesh: &SurfaceMesh, p: Vec3) -> bool {
    let cross = |a: Vec3, b: Vec3| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let dot = |a: Vec3, b: Vec3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let sub = |a: Vec3, b: Vec3| -> Vec3 { std::array::from_fn(|i| a[i] - b[i]) };
    // Along no axis of anything here.
    let way = [0.3123, 0.7341, 0.6031];
    let hits = mesh
        .triangles
        .iter()
        .filter(|[a, b, c]| {
            let (u, v) = (sub(*b, *a), sub(*c, *a));
            let n = cross(way, v);
            let size = dot(u, n);
            if size.abs() < 1e-14 {
                return false;
            }
            let from = sub(p, *a);
            let s = dot(from, n) / size;
            let m = cross(from, u);
            let t = dot(way, m) / size;
            (0. ..=1.).contains(&s) && t >= 0. && s + t <= 1. && dot(v, m) / size > 0.
        })
        .count();
    hits % 2 == 1
}
/// The mesh against the cutter at every place the plan takes it to: points
/// about them that are cut are not in it, points of the bar that are left
/// are. `depth`: how deep a point is in the cutter at a place.
fn holds_what_is_left(
    mesh: &SurfaceMesh,
    moves: &[Motion],
    x_mm: [f64; 2],
    radius: f64,
    depth: impl Fn(&Place, Vec3) -> f64,
) {
    closed_volume(mesh);
    let cut: Vec<Place> = places(moves, |k| k != MoveKind::Rapid, 0.05)
        .into_iter()
        .filter(|p| p.tip[1].hypot(p.tip[2]) < R)
        .collect();
    // Between two places a point may be deeper by half their distance; the
    // plan's own tolerance is 0.004.
    let slack = mesh.surface_error_mm + 0.03;
    let mut seed = 20261222u64;
    let mut next = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 11) as f64 / (1u64 << 52) as f64 - 1.
    };
    let mut seen = [0; 2];
    // 500 places, and on until enough of them were of either kind: a carve
    // 1.6 wide and 0.8 deep is a twentieth of what they are spread over (23
    // of the first 453 that count).
    for k in 0..10_000 {
        if k >= 500 && seen.iter().all(|n| *n > 40) {
            break;
        }
        let at = &cut[((next() + 1.) / 2. * cut.len() as f64) as usize % cut.len()];
        let q = on_bar(
            at.tip[0] + 1.3 * radius * next(),
            turn(at.tip) + 1.3 * radius * next() / 18.,
            18.6 + 1.6 * next(),
        );
        let r = q[1].hypot(q[2]);
        if q[0] < x_mm[0] + slack || q[0] > x_mm[1] - slack || r > R - slack {
            continue;
        }
        let deepest = cut.iter().map(|p| depth(p, q)).fold(f64::NEG_INFINITY, f64::max);
        if deepest.abs() <= slack {
            continue;
        }
        assert_eq!(inside(mesh, q), deepest < 0., "{q:?}: {deepest}");
        seen[usize::from(deepest < 0.)] += 1;
    }
    assert!(seen[0] > 40 && seen[1] > 40, "{seen:?}");
}
/// The stock the plan leaves is its target, and the bar before it is not.
fn is_the_stocks_target(mesh: &SurfaceMesh, tool: &ToolAssembly, moves: &[Motion], length: f64) {
    let prepared = tool.prepare().unwrap();
    let whole = bar(length, R, 0.5);
    let mut stock = whole.clone();
    for m in moves.iter().filter(|m| m.kind.cuts()) {
        let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-3, None).unwrap();
        let delta = stock
            .preview_sweep_pose(&prepared, m, &pose, 1., SweepOptions::default(), &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
    }
    let compare = |s: &DexelStock| {
        s.compare_solid(&mesh.triangles, mesh.surface_error_mm, 1., &NEVER)
            .unwrap()
    };
    let after = compare(&stock);
    assert_eq!(after.gouge.assessment, SolidAssessment::WithinTolerance);
    assert_ne!(after.residual.assessment, SolidAssessment::DefiniteExcess);
    let before = compare(&whole);
    assert_eq!(before.residual.assessment, SolidAssessment::DefiniteExcess);
}
fn contour(region: Value, floor: f64) -> Value {
    json!({
        "kind": "contour", "region": region, "boundaries": "outer", "floor_z_mm": floor,
        "stepdown_mm": 3., "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
        "boundary_tolerance_mm": 0.01, "reverse": false, "lead_in_mm": 1., "lead_out_mm": 1.,
    })
}

#[test]
fn a_wrapped_contour_leaves_its_kerf_its_leads_and_its_tabs() {
    // Round a boss 7 along by 8 round, 2.5 deep, with a 3 mm cutter: the kerf
    // is a cutter wide, with a lead beside it, and what is beyond stays.
    let region = polygon(&[&[[5., -4.], [12., -4.], [12., 4.], [5., 4.]]]);
    let mill = tool(CutterShape::Flat, 3.);
    let ends = [0., 17.];
    let op = wrap(contour(region.clone(), -2.5), parallel());
    let mesh = target(&op, &mill, ends, 0.04, &NEVER).unwrap();
    assert_eq!(mesh.surface_error_mm, 0.04);
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 1.5, |p, q| depth_in(p, q, 1.5));
    is_the_stocks_target(&mesh, &mill, &moves, ends[1]);
    // The boss stands, its walls where they were drawn at the surface: 4 / 20
    // of a radian. The kerf's other side is 3 mm on, and the bar goes on.
    let there = |x: f64, y: f64, r: f64| inside(&mesh, on_bar(x, y / R, r));
    assert!(there(8., 3.9, 19.9) && there(5.1, 0., 18.) && there(8., 0., 19.9));
    assert!(!there(8., 4.1, 19.9) && !there(8., 6.9, 19.) && !there(4.9, 0., 18.));
    assert!(there(8., 7.2, 19.) && there(1.8, 0., 19.) && there(8., 5.5, 17.4));
    // With two tabs, 1.2 high and 2 wide at their top, something of the kerf
    // stays: a tab holds at least that box, the kerf's 3 mm wide.
    let mut tabbed = contour(region, -2.5);
    tabbed["tabs"] = json!({
        "count": 2, "spacing_mm": null, "width_mm": 2., "height_mm": 1.2, "shape": "triangle",
    });
    let op = wrap(tabbed, parallel());
    let held = target(&op, &mill, ends, 0.04, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&held, &moves, ends, 1.5, |p, q| depth_in(p, q, 1.5));
    let more = closed_volume(&held) - closed_volume(&mesh);
    assert!(more > 2. * 1.1 * 2. * 2.8, "{more}");
}

#[test]
fn a_wrapped_chamfer_leaves_its_bevel_and_after_a_pocket_the_pockets_edge() {
    // A 90 degree cone with a 1 mm tip, 2 mm of tip clearance, a bevel 0.5
    // wide: the tip is 0.5 + 2 = 2.5 mm out from the edge and, one for one,
    // 2.5 deep; at the surface the cone is 3 mm in radius.
    let mill = tool(
        CutterShape::Chamfer {
            included_angle_rad: PI / 2.,
            tip_diameter_mm: 1.,
        },
        8.,
    );
    let region = polygon(&[&[[6., -4.], [13., -4.], [13., 4.], [6., 4.]]]);
    let chamfer = |region: Value, boundaries: &str| {
        json!({
            "kind": "chamfer", "region": region, "boundaries": boundaries, "top_z_mm": 0.,
            "width_mm": 0.5, "tip_clearance_mm": 2., "width_step_mm": null,
            "boundary_tolerance_mm": 0.01, "reverse": false, "lead_in_mm": 0., "lead_out_mm": 0.,
        })
    };
    let ends = [0., 19.];
    let op = wrap(chamfer(region, "outer"), parallel());
    let mesh = target(&op, &mill, ends, 0.04, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 3., |p, q| {
        depth_in_point(p, q, 1., 0.5, 4.)
    });
    is_the_stocks_target(&mesh, &mill, &moves, ends[1]);
    // The bevel on the edge that runs round, at x 6: from 0.5 inside it at
    // the surface to 0.5 under the surface at the edge itself.
    let there = |x: f64, r: f64| inside(&mesh, on_bar(x, 0., r));
    assert!(there(6.3, 19.7) && !there(6.3, 19.9) && there(6.55, 19.9));
    // Round the edge of a pocket that is there already. Alone the cone cuts
    // a groove along it; with the pocket the bevel is all that is new.
    let pocketed = polygon(&[&[[4., -6.], [15., -6.], [15., 6.], [4., 6.]]]);
    let hole = polygon(&[
        &[[-20., -30.], [40., -30.], [40., 30.], [-20., 30.]],
        &[[4., -6.], [4., 6.], [15., 6.], [15., -6.]],
    ]);
    let flat = tool(CutterShape::Flat, 4.);
    let first = wrap(pocket(pocketed, -3.), parallel());
    let edge = wrap(chamfer(hole, "holes"), parallel());
    let pocket_only = target(&first, &flat, ends, 0.04, &NEVER).unwrap();
    let both = target_after(
        &edge,
        &mill,
        &[(first, flat)],
        ends,
        0.04,
        &NEVER,
    )
    .unwrap();
    closed_volume(&both);
    let there = |mesh: &SurfaceMesh, x: f64, r: f64| inside(mesh, on_bar(x, 0., r));
    // The pocket's floor at 17 and its wall at x 4, under a bevel of 0.5.
    assert!(!there(&both, 9., 17.2) && there(&both, 9., 16.9));
    assert!(there(&both, 3.9, 19.) && !there(&both, 4.1, 19.));
    assert!(there(&pocket_only, 3.8, 19.9) && !there(&both, 3.8, 19.9));
    assert!(there(&both, 3.4, 19.9) && there(&both, 3.8, 19.6));
}

#[test]
fn a_wrapped_v_carve_leaves_the_valley_worked_by_hand() {
    // A slot 8 along by 1.6 round, carved with a sharp 90 degree point. Its
    // middle line is 0.8 deep: the tip 19.2 from the axis over angle 0, and
    // the valley's sides there the planes z = 19.2 + |y|. They meet the bar
    // where 2 y^2 + 38.4 y + 19.2^2 = 400: y = 0.78460, short of 0.8.
    let mill = tool(
        CutterShape::Chamfer {
            included_angle_rad: PI / 2.,
            tip_diameter_mm: 0.,
        },
        6.,
    );
    let region = polygon(&[&[[4., -0.8], [12., -0.8], [12., 0.8], [4., 0.8]]]);
    let carve = json!({
        "kind": "v_carve", "region": region, "top_z_mm": 0., "sample_mm": 0.1,
    });
    let op = wrap(carve, parallel());
    let ends = [0., 16.];
    let mesh = target(&op, &mill, ends, 0.03, &NEVER).unwrap();
    let (moves, report) = plan(op, &mill).unwrap();
    // What the report says a cone keeps back at its full width: 3 mm of
    // radius reach a with 20 (sin a + 1 - cos a) = 3, a = 0.140595, so
    // 3 - 20 a = 0.18809.
    let short = report["oblique_wall_stock_mm"].as_f64().unwrap();
    assert!((short - 0.18809).abs() < 1e-5, "{short}");
    let mut sides = 0;
    for p in mesh.triangles.iter().flatten() {
        if p[0] < 5.5 || p[0] > 10.5 || p[2] < 0. {
            continue;
        }
        let r = p[1].hypot(p[2]);
        if r < 20. - 0.05 {
            assert!((p[2] - 19.2 - p[1].abs()).abs() < 0.03 * 2f64.sqrt(), "{p:?}");
            sides += 1;
        }
    }
    assert!(sides > 10, "{sides}");
    // 19.9 from the axis the sides are where 2 y^2 + 38.4 y + 19.2^2 =
    // 19.9^2: y = 0.6881.
    for y in [0.6881, -0.6881f64] {
        let at = |y: f64| inside(&mesh, [8., y, (19.9f64.powi(2) - y * y).sqrt()]);
        assert!(at(y + 0.06 * y.signum()) && !at(y - 0.06 * y.signum()), "{y}");
    }
    // The carve runs up into the four corners; everywhere by brute force.
    holds_what_is_left(&mesh, &moves, ends, 0.8, |p, q| {
        depth_in_point(p, q, 1., 0., 3.)
    });
}

#[test]
fn radial_walls_have_the_drawing_swept_along_radii_as_their_target() {
    // 12 mm round (+-0.3 rad) by 10 along, 3 deep, 6 mm cutter.
    let region = polygon(&[&[[3., -6.], [13., -6.], [13., 6.], [3., 6.]]]);
    let walls = json!({ "kind": "radial", "tolerance_mm": 0.01, "lead_mm": 1. });
    let mill = tool(CutterShape::Flat, 6.);
    let ends = [0., 16.];
    let op = wrap(pocket(region.clone(), -3.), walls);
    let mesh = target(&op, &mill, ends, 0.04, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 3., |p, q| depth_in(p, q, 3.));
    is_the_stocks_target(&mesh, &mill, &moves, ends[1]);
    // The walls along the bar are the planes through the axis at 0.3 rad
    // from the foot to the head, where parallel ones held at the surface
    // would lean 0.42 mm under them (7.3).
    for p in mesh.triangles.iter().flatten() {
        let r = p[1].hypot(p[2]);
        if p[0] > 6.5 && p[0] < 9.5 && r > 17.3 && r < 19.95 && p[2] > 0. {
            assert!((turn(*p).abs() - 0.3).abs() * r < 0.05, "{p:?}");
        }
    }
    let there = |x: f64, turn: f64, r: f64| inside(&mesh, on_bar(x, turn, r));
    for r in [17.2, 18.5, 19.9] {
        let near = 0.06 / r;
        assert!(there(8., 0.3 + near, r) && !there(8., 0.3 - near, r), "{r}");
        assert!(there(2.94, 0., r) && !there(3.06, 0., r), "{r}");
    }
    // Under it the floor, 17 from the axis below the cutter's centres.
    assert!(there(8., 0., 16.95) && !there(8., 0., 17.05));
    // A pass that has no room to come to the wall has no target either.
    let refused = wrap(
        pocket(region, -3.),
        json!({ "kind": "radial", "tolerance_mm": 0.01, "lead_mm": 30. }),
    );
    let e = target(&refused, &mill, ends, 0.04, &NEVER).unwrap_err();
    assert!(e.contains("lead_mm"), "{e}");
}

#[test]
fn a_floor_between_its_facets_middles_is_within_the_stated_error_too() {
    // Two passes along the bar with a sharp 90 degree point, their bottoms 19
    // from the axis at 0.01 rad either side of the top. Between them a ridge
    // stands, sin(0.01) 19 / tan(pi/4 - 0.01) = 0.1938350 over the bottoms:
    // its top at 19.1928850. A floor made of facets with corners on the
    // grooves' sides may be right at every corner and every middle and pass
    // 0.13 under it (src/wrap/envelope.rs works that facet out); no error
    // that is looked for at places it was not looked for at bounds it.
    let line = |y: f64| json!({ "start_mm": [3., y], "segments": [{ "kind": "line", "end_mm": [9., y] }] });
    let point = tool(
        CutterShape::Chamfer {
            included_angle_rad: PI / 2.,
            tip_diameter_mm: 0.,
        },
        6.,
    );
    let op = wrap(trace(json!([line(-0.2), line(0.2)]), -1.), parallel());
    let error = 0.02;
    let mesh = target(&op, &point, [0., 12.], error, &NEVER).unwrap();
    assert_eq!(mesh.surface_error_mm, error);
    closed_volume(&mesh);
    for k in 0..=60 {
        let x = 4. + 0.0667 * f64::from(k);
        // A place 0.045 under the ridge's top is 0.045 sin(pi/4 - 0.01) =
        // 0.0315 from the grooves, one over it 0.045 from the ridge; one
        // 0.045 over a bottom is 0.045 sin(pi/4) = 0.0318 from its sides:
        // more than the error, all of them.
        assert!(inside(&mesh, [x, 0., 19.192_885 - 0.045]), "{x}");
        assert!(!inside(&mesh, [x, 0., 19.192_885 + 0.045]), "{x}");
        // The bottoms, at 19 along their own radii.
        for turn in [-0.01, 0.01] {
            assert!(inside(&mesh, on_bar(x, turn, 19. - 0.03)), "{x}");
            assert!(!inside(&mesh, on_bar(x, turn, 19. + 0.045)), "{x}");
        }
    }
}

#[test]
fn a_pocket_and_traces_leave_no_more_and_no_less_than_their_targets() {
    // Everywhere about them, by brute force at every place the plan goes. The
    // pocket has a round end, so that its area is known only between two.
    let round = json!({
        "version": 1, "units": "mm", "name": "slot", "boundary_error_mm": 0.,
        // Half a turn from (12, -4) to (12, 4): a bulge of 1.
        "components": [{ "outer": { "vertices":
            [[4., -4., 0.], [12., -4., 1.], [12., 4., 0.], [4., 4., 0.]] }, "holes": [] }],
    });
    let mill = tool(CutterShape::Flat, 4.);
    let ends = [0., 20.];
    let op = wrap(pocket(round, -2.), parallel());
    let mesh = target(&op, &mill, ends, 0.03, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 2., |p, q| depth_in(p, q, 2.));
    let there = |x: f64, turn: f64, r: f64| inside(&mesh, on_bar(x, turn, r));
    // The round end is 16 from the bar's end; the floor under it 18 out.
    assert!(there(16.05, 0., 19.) && !there(15.95, 0., 19.));
    assert!(there(8., 0., 17.95) && !there(8., 0., 18.05));
    // Beside a path that turns back on itself, 0.5 off it.
    let mut beside = trace(
        json!([{ "start_mm": [4., -3.], "segments": [
            { "kind": "line", "end_mm": [12., -3.] },
            { "kind": "line", "end_mm": [8., 5.] },
        ]}]),
        -2.,
    );
    beside["side_offset"] = json!({ "side": "right", "radial_allowance_mm": 0.5 });
    let op = wrap(beside, parallel());
    let mesh = target(&op, &mill, ends, 0.03, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 2., |p, q| depth_in(p, q, 2.));
    // Right of a line toward +x is the side of the lesser angle: the wall is
    // at y -3.5, the kerf 4 wide.
    let there = |x: f64, y: f64| inside(&mesh, on_bar(x, y / R, 19.9));
    assert!(there(8., -3.4) && !there(8., -3.6) && !there(8., -7.4) && there(8., -7.6));
}

#[test]
fn a_trace_that_meets_itself_round_the_bar_still_has_a_target() {
    // A screw of 1.6 turns whose lead is less than its cutter is wide, so
    // that the second turn runs into the first: 4 along a turn, 6 mm cutter,
    // 2 deep.
    let paths = json!([{ "start_mm": [6., 0.], "segments": [
        { "kind": "line", "end_mm": [12.4, 1.6 * TAU * R] },
    ]}]);
    let mill = tool(CutterShape::Flat, 6.);
    let ends = [0., 19.];
    let op = wrap(trace(paths, -2.), parallel());
    let mesh = target(&op, &mill, ends, 0.05, &NEVER).unwrap();
    let (moves, _) = plan(op, &mill).unwrap();
    holds_what_is_left(&mesh, &moves, ends, 3., |p, q| depth_in(p, q, 3.));
}

#[test]
fn the_solid_stock_decides_where_the_plan_thinks_material_is() {
    // A chamfer mill that does not cut at its centre may only come down where
    // the stock is gone: a full bar refuses it, the bar with the groove
    // beside the edge does not.
    let mut mill = tool(
        CutterShape::Chamfer {
            included_angle_rad: PI / 2.,
            tip_diameter_mm: 1.,
        },
        8.,
    );
    mill.cutter.center_cutting = false;
    let region = polygon(&[&[[4., -4.], [14., -4.], [14., 4.], [4., 4.]]]);
    let chamfer = json!({
        "kind": "chamfer", "region": region, "boundaries": "outer", "top_z_mm": 0.,
        "width_mm": 0.5, "tip_clearance_mm": 2., "width_step_mm": null,
        "boundary_tolerance_mm": 0.02, "reverse": false, "lead_in_mm": 0., "lead_out_mm": 0.,
    });
    let op = wrap(chamfer, parallel());
    let e = plan(op.clone(), &mill).unwrap_err();
    assert!(e.contains("cleared tip"), "{e}");
    // The bossed bar: 20 from the axis within the drawing, 15 elsewhere.
    let whole = bar(18., R, 0.5);
    let spec = whole.spec().clone();
    let rays: [Vec<Ray>; 3] = std::array::from_fn(|a| {
        let [u, v] = DexelGrid::cross(a);
        whole
            .rays(a)
            .iter()
            .enumerate()
            .map(|(i, ray)| {
                let c = whole.ray_center(a, i);
                let mut at = [0.; 3];
                (at[u], at[v]) = (c[0], c[1]);
                let (along, beside) = (at[0] > 4. && at[0] < 14., at[1].abs() < 4.);
                let spans = match a {
                    // Along the bar: whole in the core, the boss's length
                    // over it.
                    0 if at[1].hypot(at[2]) < 15. => return ray.clone(),
                    0 if beside => vec![[4., 14.]],
                    0 => vec![],
                    2 if along && beside => return ray.clone(),
                    // A ray across the bar at a boss's height meets it; the
                    // rays along the bar say how wide it is.
                    1 if along => return ray.clone(),
                    _ => {
                        let half = (225. - at[3 - a].powi(2)).max(0.).sqrt();
                        if half > 0. { vec![[-half, half]] } else { vec![] }
                    }
                };
                Ray {
                    possible: if ray.possible.is_empty() {
                        Spans::Empty
                    } else {
                        Spans::from_vec(spans)
                    },
                    certain: Spans::Empty,
                }
            })
            .collect()
    });
    let stock = DexelStock::from_parts(spec, 0, rays).unwrap();
    let never = || false;
    let view = stock.view().clone();
    let mut plan = OperationPlan::prepare_with_stock(
        Operation::Wrap(op),
        &mill,
        &view,
        [0., 0., 40.],
        1,
        &never,
    )
    .unwrap();
    plan.read_solid(&stock, &WorkFrame::identity(), &never)
        .unwrap();
    let mut count = 0;
    while let Some(m) = plan.next_motion_with_stock(&view, &never).unwrap() {
        count += usize::from(m.kind == MoveKind::Cut);
    }
    assert!(count > 4);
    let report = serde_json::to_value(plan.report()).unwrap();
    assert_eq!(report["stock_read"], json!(true));
}
