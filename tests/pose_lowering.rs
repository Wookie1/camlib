//! Lowering of a turning tool axis (#2, #4, #6) against a machine built link
//! by link from 4x4 matrices: every block is sampled densely through that
//! forward map, in the law its controller runs, and compared with the plan at
//! equal parameter. Joint choices are held to a search of every choice, times
//! and rates to numbers worked by hand.
use camlib::dynamics::{
    JunctionMode, Policy, RotaryLimits, RotaryProgram, Settings as Schedule, schedule, settle_rates,
};
use camlib::kinematics::{Joints, Kinematics, RotaryJoint, Side, turn_between};
use camlib::motion::{
    AxisLaw, Curve, Event, Motion, MoveKind, Plane, Program, ProgramValidator, SpindleDirection,
    Vec3, WorkFrame,
};
use camlib::pose_lowering::{
    BlockLaw, LoweredBlock, LoweringOptions, check_rounding, choose_joints, indexed_frame, lower,
    lower_json, rounding_bound, slowest,
};
use camlib::post_intent::{IntentChecker, Settings as Intent};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, TAU};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

const TOOL: f64 = 87.5;

type M4 = [[f64; 4]; 4];
fn mul(a: &M4, b: &M4) -> M4 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|k| a[i][k] * b[k][j]).sum()))
}
fn shift(t: Vec3) -> M4 {
    [
        [1., 0., 0., t[0]],
        [0., 1., 0., t[1]],
        [0., 0., 1., t[2]],
        [0., 0., 0., 1.],
    ]
}
/// The rotation matrix written out entry by entry.
fn spin([x, y, z]: Vec3, angle: f64) -> M4 {
    let (s, c) = angle.sin_cos();
    let v = 1. - c;
    [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s, 0.],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s, 0.],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c, 0.],
        [0., 0., 0., 1.],
    ]
}
fn about(u: Vec3, p: Vec3, angle: f64) -> M4 {
    mul(&mul(&shift(p), &spin(u, angle)), &shift(p.map(|v| -v)))
}
/// Inverse of a rigid map.
fn undo(m: &M4) -> M4 {
    let turned = |j: usize| -(0..3).map(|k| m[k][j] * m[k][3]).sum::<f64>();
    [
        [m[0][0], m[1][0], m[2][0], turned(0)],
        [m[0][1], m[1][1], m[2][1], turned(1)],
        [m[0][2], m[1][2], m[2][2], turned(2)],
        [0., 0., 0., 1.],
    ]
}
fn point(m: &M4, p: Vec3) -> Vec3 {
    std::array::from_fn(|i| m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3])
}
fn direction(m: &M4, p: Vec3) -> Vec3 {
    std::array::from_fn(|i| m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2])
}
fn far(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: Vec3) -> Vec3 {
    let n = dot(a, a).sqrt();
    a.map(|v| v / n)
}
/// Angle between unit vectors from their chord.
fn apart(a: Vec3, b: Vec3) -> f64 {
    2. * (far(a, b) / 2.).min(1.).asin()
}
fn place(f: &WorkFrame) -> M4 {
    let (x, y, z, o) = (f.x, f.y, f.z, f.origin_mm);
    [
        [x[0], y[0], z[0], o[0]],
        [x[1], y[1], z[1], o[1]],
        [x[2], y[2], z[2], o[2]],
        [0., 0., 0., 1.],
    ]
}
/// Tip and axis in the part, link by link.
fn chain(k: &Kinematics, j: &Joints, tool: f64) -> (Vec3, Vec3) {
    let (mut table, mut head) = (shift([0.; 3]), shift(j.linear_mm));
    for (n, joint) in k.joints.iter().enumerate() {
        let turn = about(joint.axis, joint.point_mm, j.rotary_rad[n]);
        match joint.side {
            Side::Work => table = mul(&table, &turn),
            Side::Head => head = mul(&head, &turn),
        }
    }
    let seen = mul(&undo(&mul(&table, &place(&k.part_to_machine))), &head);
    let tip: Vec3 = std::array::from_fn(|i| k.gauge_mm[i] - tool * k.tool_axis[i]);
    (point(&seen, tip), direction(&seen, k.tool_axis))
}

fn joint(word: &str, side: Side, axis: Vec3, point_mm: Vec3) -> RotaryJoint {
    RotaryJoint {
        word: word.into(),
        side,
        axis,
        point_mm,
        travel_rad: Some([-TAU, TAU]),
        wraps: false,
        max_rate_rad_s: 1.,
        max_acceleration_rad_s2: None,
    }
}
fn machine(joints: Vec<RotaryJoint>) -> Kinematics {
    let (s, c) = 0.3f64.sin_cos();
    Kinematics {
        joints,
        tool_axis: [0., 0., 1.],
        gauge_mm: [4., -7., 390.],
        part_to_machine: WorkFrame {
            origin_mm: [31., -12., 55.],
            x: [c, s, 0.],
            y: [-s, c, 0.],
            z: [0., 0., 1.],
        },
        prefer: None,
    }
}
fn machines() -> Vec<(&'static str, Kinematics)> {
    let h = FRAC_1_SQRT_2;
    use Side::{Head, Work};
    vec![
        (
            "table A/C",
            machine(vec![
                joint("A", Work, [-1., 0., 0.], [0., 13., -40.]),
                joint("C", Work, [0., 0., -1.], [22., -5., 0.]),
            ]),
        ),
        (
            "table B, head A",
            machine(vec![
                joint("B", Work, [0., -1., 0.], [9., 0., -30.]),
                joint("A", Head, [1., 0., 0.], [0., 3., 260.]),
            ]),
        ),
        (
            "head C/B",
            machine(vec![
                joint("C", Head, [0., 0., 1.], [4., -7., 0.]),
                joint("B", Head, [0., 1., 0.], [6., 0., 240.]),
            ]),
        ),
        (
            "head C with a 45 degree nutating B",
            machine(vec![
                joint("C", Head, [0., 0., 1.], [0., 0., 0.]),
                joint("B", Head, [0., h, h], [0., 0., 250.]),
            ]),
        ),
    ]
}
/// A trunnion whose axes meet at the part's zero: A about -X, C about -Z. Its
/// tool axis at (a, c) is (sin a sin c, -sin a cos c, cos a), from the two
/// rotations written out.
fn trunnion() -> Kinematics {
    Kinematics {
        joints: vec![
            joint("A", Side::Work, [-1., 0., 0.], [0.; 3]),
            joint("C", Side::Work, [0., 0., -1.], [0.; 3]),
        ],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    }
}
fn trunnion_axis(a: f64, c: f64) -> Vec3 {
    [a.sin() * c.sin(), -a.sin() * c.cos(), a.cos()]
}
/// The tool axis along the joint next to the work, in the part.
fn pole(k: &Kinematics) -> Vec3 {
    let outer = &k.joints[usize::from(k.joints[1].side == Side::Work)];
    direction(&undo(&place(&k.part_to_machine)), outer.axis)
}

struct Numbers(u64);
impl Numbers {
    /// In [-1, 1).
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.
    }
}

fn motion(id: u64, start: Vec3, end: Vec3, axis: AxisLaw) -> Motion {
    Motion {
        id,
        operation: "op".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line { start, end },
        feed_mm_min: Some(600.),
        axis,
    }
}
fn free() -> RotaryLimits {
    RotaryLimits {
        max_feed_mm_min: 10000.,
        rapid_feed_mm_min: None,
        max_axis_feed_mm_min: None,
        max_normal_accel_mm_s2: None,
    }
}
fn options(law: BlockLaw) -> LoweringOptions {
    LoweringOptions {
        law,
        tip_tolerance_mm: 0.002,
        axis_tolerance_rad: 0.02f64.to_radians(),
        pole_limit_rad: 0.,
        reposition_rate_share: 1.,
    }
}
fn run(
    k: &Kinematics,
    motions: &[Motion],
    start: [f64; 2],
    options: &LoweringOptions,
) -> Result<Vec<LoweredBlock>, String> {
    lower(
        motions,
        &WorkFrame::identity(),
        &k.prepare().unwrap(),
        TOOL,
        start,
        &free(),
        options,
        &NEVER,
    )
}
/// A great-circle move of 0.35 rad either side of its nearest place to the
/// pole, `miss` from it, and the first solution at its start.
fn pass(k: &Kinematics, miss: f64, turn: f64, start: Vec3, end: Vec3) -> (Motion, [f64; 2]) {
    let p = pole(k);
    let seed = unit(cross(p, [0.3, 0.8, -0.5]));
    let other = cross(p, seed);
    let (s, c) = turn.sin_cos();
    let along: Vec3 = std::array::from_fn(|i| c * seed[i] + s * other[i]);
    let side = cross(p, along);
    // Exact on the circle about n through the nearest place.
    let nearest = unit(std::array::from_fn(|i| p[i] + miss.tan() * side[i]));
    let n = cross(nearest, along);
    let from = direction(&spin(n, -0.35), nearest);
    let m = motion(
        1,
        start,
        end,
        AxisLaw::Turn {
            start: unit(from),
            about: unit(n),
            angle_rad: 0.7,
        },
    );
    let first = k.prepare().unwrap().reach_axis(unit(from), [0.; 2]).unwrap()[0];
    (m, first.rotary_rad)
}

/// Samples every block in its own law and compares it with the plan. Returns
/// the worst tip and axis distance.
fn compare(
    k: &Kinematics,
    frame: &WorkFrame,
    plan: &[Motion],
    blocks: &[LoweredBlock],
    start: [f64; 2],
    options: &LoweringOptions,
) -> (f64, f64) {
    let to_part = place(frame);
    let (mut tip_off, mut axis_off) = (0f64, 0f64);
    let mut at = (plan[0].curve.start(), start);
    let mut spent = vec![0.; plan.len()];
    for b in blocks {
        assert_eq!(b.motion.curve.start(), at.0, "blocks follow one another");
        assert_eq!(b.joints[0].rotary_rad, at.1);
        at = (b.motion.curve.end(), b.joints[1].rotary_rad);
        for (n, j) in k.joints.iter().enumerate() {
            if let Some([low, high]) = j.travel_rad {
                for end in &b.joints {
                    assert!((low..=high).contains(&end.rotary_rad[n]), "{end:?}");
                }
            }
        }
        let index = plan.iter().position(|m| m.id == b.motion.id).unwrap();
        let (p, q) = (plan[index].curve.start(), plan[index].curve.end());
        let share = far(b.motion.curve.start(), b.motion.curve.end()) / far(p, q);
        let from = spent[index];
        spent[index] += share;
        for i in 0..=24 {
            let s = f64::from(i) / 24.;
            let rotary_rad = std::array::from_fn(|n| {
                let (u, v) = (b.joints[0].rotary_rad[n], b.joints[1].rotary_rad[n]);
                u + s * (v - u)
            });
            let linear_mm = std::array::from_fn(|n| {
                let (u, v) = (b.joints[0].linear_mm[n], b.joints[1].linear_mm[n]);
                u + s * (v - u)
            });
            let ran = chain(k, &Joints { linear_mm, rotary_rad }, TOOL);
            let chord: Vec3 = std::array::from_fn(|n| {
                let (u, v) = (b.motion.curve.start()[n], b.motion.curve.end()[n]);
                u + s * (v - u)
            });
            let chord = point(&to_part, chord);
            if i == 0 || i == 24 {
                assert!(far(ran.0, chord) < 1e-8, "the joints are at the block's ends");
            }
            let (tip, axis) = match b.motion.axis {
                AxisLaw::Joints { from_rad, to_rad } => {
                    assert_eq!([from_rad, to_rad], b.joints.map(|j| j.rotary_rad));
                    ran
                }
                AxisLaw::TipLine { from_rad, to_rad } => {
                    assert_eq!([from_rad, to_rad], b.joints.map(|j| j.rotary_rad));
                    (chord, ran.1)
                }
                AxisLaw::Turn {
                    start,
                    about,
                    angle_rad,
                } => {
                    if i == 0 || i == 24 {
                        let told = direction(&spin(about, s * angle_rad), start);
                        assert!(apart(ran.1, direction(&to_part, told)) < 1e-8);
                    }
                    let told = direction(&spin(about, s * angle_rad), start);
                    (chord, direction(&to_part, told))
                }
                AxisLaw::Fixed => ran,
            };
            let t = from + s * share;
            let planned: Vec3 = std::array::from_fn(|n| p[n] + t * (q[n] - p[n]));
            let turned = match plan[index].axis {
                AxisLaw::Turn {
                    start,
                    about,
                    angle_rad,
                } => direction(&spin(about, t * angle_rad), start),
                _ => [0., 0., 1.],
            };
            tip_off = tip_off.max(far(tip, point(&to_part, planned)));
            axis_off = axis_off.max(apart(axis, direction(&to_part, turned)));
        }
    }
    assert_eq!(at.0, plan.last().unwrap().curve.end());
    for s in spent {
        assert!((s - 1.).abs() < 1e-9, "a move is run once: {s}");
    }
    assert!(tip_off <= options.tip_tolerance_mm + 1e-8, "tip {tip_off}");
    assert!(axis_off <= options.axis_tolerance_rad + 1e-8, "axis {axis_off}");
    (tip_off, axis_off)
}

#[test]
fn every_block_holds_its_plan_near_and_through_the_pole() {
    for (name, k) in machines() {
        for law in [BlockLaw::Joints, BlockLaw::TipLine, BlockLaw::GreatCircle] {
            let mut used = (0f64, 0f64);
            for (i, miss) in [0.2, 0.02, 1e-3, 1e-6, 1e-8, 0.].into_iter().enumerate() {
                let (m, start) = pass(
                    &k,
                    miss,
                    1.1 * i as f64,
                    [12., -8., 20.],
                    [20., 3., 14.],
                );
                let o = options(law);
                let plan = [m];
                let blocks =
                    run(&k, &plan, start, &o).unwrap_or_else(|e| panic!("{name} {miss} {law:?}: {e}"));
                let off = compare(&k, &WorkFrame::identity(), &plan, &blocks, start, &o);
                used = (used.0.max(off.0), used.1.max(off.1));
                if miss == 0. {
                    // The tilt goes on through zero and nothing else moves.
                    assert!(blocks.iter().all(|b| !b.reposition), "{name}");
                }
            }
            // The tolerance is spent, not merely kept.
            match law {
                BlockLaw::Joints => assert!(used.0 > 0.0001, "{name}: {used:?}"),
                BlockLaw::TipLine => assert!(used.1 > 0.0005f64.to_radians(), "{name}: {used:?}"),
                BlockLaw::GreatCircle => assert!(used.1 < 1e-7, "{name}: {used:?}"),
            }
        }
    }
}

#[test]
fn a_path_of_several_moves_in_a_tilted_setup() {
    let (s, c) = 0.4f64.sin_cos();
    let frame = WorkFrame {
        origin_mm: [5., -9., 14.],
        x: [1., 0., 0.],
        y: [0., c, s],
        z: [0., -s, c],
    };
    let up = [0., 0., 1.];
    let mut axes = vec![up, up];
    axes.extend([[0.2, 0.1, 1.], [-0.3, 0.2, 1.], [-0.3, -0.4, 1.], [0., 0., 1.]].map(unit));
    let tips = [
        [0., 0., 0.],
        [4., 0., 0.],
        [9., 2., -1.],
        [11., 6., 0.],
        [6., 9., 1.],
        [0., 8., 2.],
    ];
    let plan: Vec<Motion> = (0..5)
        .map(|i| {
            let law = if i == 0 {
                AxisLaw::Fixed
            } else {
                turn_between(axes[i], axes[i + 1]).unwrap()
            };
            motion(i as u64 + 1, tips[i], tips[i + 1], law)
        })
        .collect();
    for (name, k) in machines() {
        let prepared = k.prepare().unwrap();
        let start = prepared.reach_axis(frame.z, [0.; 2]).unwrap()[0].rotary_rad;
        for law in [BlockLaw::Joints, BlockLaw::TipLine] {
            let o = options(law);
            let blocks = lower(
                &plan,
                &frame,
                &prepared,
                TOOL,
                start,
                &free(),
                &o,
                &NEVER,
            )
            .unwrap_or_else(|e| panic!("{name}: {e}"));
            compare(&k, &frame, &plan, &blocks, start, &o);
            // The move with the axis held is one block, and still says so.
            assert_eq!(blocks[0].motion, plan[0]);
            assert_eq!(blocks[1].motion.id, 2);
        }
    }
}

#[test]
fn the_pole_costs_no_more_blocks_however_near_it_is() {
    // 3.5: a block turns the joints by at most sqrt(16 sin(tol/2)) = 0.0528 rad in all, so a half turn takes about
    // 60, and no two neighbours fit in one: at most twice that. The check script measured 78 to 108 from 0.1 to
    // 0.0001 rad.
    let k = trunnion();
    for miss in [1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 3e-9] {
        let (m, start) = pass(&k, miss, 0.7, [0.; 3], [10., 0., 0.]);
        let blocks = run(&k, &[m], start, &options(BlockLaw::TipLine)).unwrap();
        assert!(
            (45..=120).contains(&blocks.len()),
            "{miss}: {} blocks",
            blocks.len()
        );
        // (3.7): the outer joint swings 2 atan(tan 0.35 / sin miss).
        let swing: f64 = blocks
            .iter()
            .map(|b| b.joints[1].rotary_rad[1] - b.joints[0].rotary_rad[1])
            .sum();
        let want = 2. * (0.35f64.tan() / miss.sin()).atan();
        assert!((swing.abs() - want).abs() < 1e-6, "{miss}: {swing} {want}");
    }
}

#[test]
fn a_tilt_that_cannot_change_sign_turns_the_outer_joint_in_place() {
    for (name, declared) in machines() {
        let mut k = declared;
        // The tilt keeps the sign it has at the start of the pass.
        let inner = usize::from(k.joints[1].side == Side::Head);
        let outer = 1 - inner;
        let (m, _) = pass(&k, 0., 0.4, [12., -8., 20.], [20., 3., 14.]);
        // A head on a turning table tilts past a quarter turn at its pole.
        let AxisLaw::Turn { start: from, .. } = m.axis else {
            unreachable!()
        };
        let free_tilt = k.prepare().unwrap();
        let first = free_tilt.reach_axis(from, [0.; 2]).unwrap()[0].rotary_rad;
        let through = free_tilt.reach_axis(pole(&k), first).unwrap()[0].rotary_rad[inner];
        k.joints[inner].travel_rad = Some(if first[inner] > through {
            [through, through + 2.]
        } else {
            [through - 2., through]
        });
        k.joints[outer].max_rate_rad_s = 0.25;
        for law in [BlockLaw::TipLine, BlockLaw::Joints] {
            let mut o = options(law);
            o.reposition_rate_share = 0.5;
            let plan = [m.clone()];
            let blocks = run(&k, &plan, first, &o).unwrap_or_else(|e| panic!("{name}: {e}"));
            compare(&k, &WorkFrame::identity(), &plan, &blocks, first, &o);
            let turning: Vec<_> = blocks.iter().filter(|b| b.reposition).collect();
            let turned: f64 = turning
                .iter()
                .map(|b| b.joints[1].rotary_rad[outer] - b.joints[0].rotary_rad[outer])
                .sum();
            assert!((turned.abs() - PI).abs() < 1e-6, "{name}: {turned}");
            // Half a turn at half of 0.25 rad/s.
            let seconds: f64 = turning.iter().map(|b| b.seconds).sum();
            assert!((seconds - 8. * PI).abs() < 1e-5, "{name}: {seconds}");
            let tip = turning[0].motion.curve.start();
            for b in &turning {
                assert_eq!([b.motion.curve.start(), b.motion.curve.end()], [tip; 2]);
                // The tool stands still in the work while the joints turn.
                for i in 0..=20 {
                    let s = f64::from(i) / 20.;
                    let mix = |a: f64, b: f64| a + s * (b - a);
                    let j = Joints {
                        linear_mm: std::array::from_fn(|n| {
                            mix(b.joints[0].linear_mm[n], b.joints[1].linear_mm[n])
                        }),
                        rotary_rad: std::array::from_fn(|n| {
                            mix(b.joints[0].rotary_rad[n], b.joints[1].rotary_rad[n])
                        }),
                    };
                    let (at, axis) = chain(&k, &j, TOOL);
                    assert!(apart(axis, pole(&k)) < 1e-7, "{name}");
                    if law == BlockLaw::Joints {
                        assert!(far(at, tip) <= o.tip_tolerance_mm + 1e-8, "{name}");
                    }
                }
            }
            if law == BlockLaw::TipLine {
                assert_eq!(turning.len(), 1, "one block turns the joint in place");
            }
            // With no room for the half turn either there is no way through.
            let mut stuck = k.clone();
            stuck.joints[outer].travel_rad = Some([first[outer] - 1., first[outer] + 1.]);
            let why = run(&stuck, &plan, first, &o).unwrap_err();
            assert!(
                why.contains("travel") && why.contains("move 1"),
                "{name}: {why}"
            );
        }
    }
}

#[test]
fn what_cannot_be_followed_is_refused_by_name() {
    let k = trunnion();
    let o = options(BlockLaw::TipLine);
    let start_axis = trunnion_axis(0.2, 0.);
    let law = turn_between(start_axis, trunnion_axis(1.2, 0.)).unwrap();
    let m = motion(7, [0.; 3], [10., 0., 0.], law);
    // Joints that do not stand on the first axis.
    let why = run(&k, std::slice::from_ref(&m), [0.4, 0.], &o).unwrap_err();
    assert!(why.contains("position them") && why.contains("A 22.9183°"), "{why}");
    // A tilt past the joint's travel, with the pose and the joint.
    let mut short = k.clone();
    short.joints[0].travel_rad = Some([-0.5, 1.]);
    let why = run(&short, std::slice::from_ref(&m), [0.2, 0.], &o).unwrap_err();
    assert!(
        why.contains("move 7") && why.contains("A would be at") && why.contains("tool axis ("),
        "{why}"
    );
    // One rotary joint cannot leave its own cone.
    let mut single = k.clone();
    single.joints.truncate(1);
    let sideways = turn_between([0., 0., 1.], unit([1., 0., 1.])).unwrap();
    let why = run(&single, &[motion(3, [0.; 3], [1., 0., 0.], sideways)], [0.; 2], &o).unwrap_err();
    assert!(why.contains("no angles of A") && why.contains("move 3"), "{why}");
    // A gap in the axis, and a move that is already joints.
    let next = motion(
        8,
        [10., 0., 0.],
        [20., 0., 0.],
        turn_between(start_axis, [0., 0., 1.]).unwrap(),
    );
    let why = run(&k, &[m.clone(), next], [0.2, 0.], &o).unwrap_err();
    assert!(why.contains("from where move 7 leaves it"), "{why}");
    let lowered = run(&k, &[m], [0.2, 0.], &o).unwrap();
    let why = run(&k, &[lowered[0].motion.clone()], [0.2, 0.], &o).unwrap_err();
    assert!(why.contains("already"), "{why}");
}

#[test]
fn a_controls_own_pole_limit_is_spent_from_the_axis_tolerance() {
    let k = trunnion();
    let (near, start) = pass(&k, 0.01, 0.7, [0.; 3], [10., 0., 0.]);
    let mut o = options(BlockLaw::TipLine);
    run(&k, std::slice::from_ref(&near), start, &o).unwrap();
    // The control may put this path through the pole: 1.1 degrees is more than 0.02.
    o.pole_limit_rad = 0.02;
    let why = run(&k, std::slice::from_ref(&near), start, &o).unwrap_err();
    assert!(why.contains("pole limit") && why.contains("joint C"), "{why}");
    // Without the mode there is no such setting.
    o.law = BlockLaw::Joints;
    run(&k, std::slice::from_ref(&near), start, &o).unwrap();
    // A path through the pole is where the control would put it.
    o.law = BlockLaw::TipLine;
    let (on, start_on) = pass(&k, 0., 0.7, [0.; 3], [10., 0., 0.]);
    run(&k, &[on], start_on, &o).unwrap();
    // Allowed for: what is left of the tolerance is what the blocks may spend, near the pole alone.
    let (near, start) = pass(&k, 1e-4, 0.7, [0.; 3], [10., 0., 0.]);
    o.axis_tolerance_rad += 0.02;
    let loose = LoweringOptions {
        pole_limit_rad: 0.,
        ..o.clone()
    };
    let spent = run(&k, std::slice::from_ref(&near), start, &o).unwrap().len();
    let unspent = run(&k, std::slice::from_ref(&near), start, &loose).unwrap().len();
    // sqrt(16 sin(0.0102)) = 0.40 rad a block against 0.0528.
    assert!(3 * unspent < spent, "{unspent} {spent}");
}

/// Every choice, tried: the solutions of the trunnion written out, with every
/// whole turn inside the travel.
fn search(
    axes: &[(f64, f64)],
    seconds: &[f64],
    k: &Kinematics,
    start: [f64; 2],
) -> Option<f64> {
    let [ta, tc] = [0, 1].map(|n| k.joints[n].travel_rad.unwrap());
    let rates = [0, 1].map(|n| k.joints[n].max_rate_rad_s);
    let mut layers: Vec<Vec<[f64; 2]>> = axes
        .iter()
        .map(|&(a, c)| {
            let mut out = vec![];
            for (a, c) in [(a, c), (-a, c + PI)] {
                for i in -3..=3 {
                    let c = c + TAU * f64::from(i);
                    if a != 0. && (ta[0]..=ta[1]).contains(&a) && (tc[0]..=tc[1]).contains(&c) {
                        out.push([a, c]);
                    }
                }
            }
            out
        })
        .collect();
    // Upright, C is free: the values the poses on either side have, or the start's.
    let known = layers.clone();
    for i in 0..axes.len() {
        if axes[i].0 != 0. {
            continue;
        }
        let mut values = vec![start[1]];
        let before = (0..i).rev().find(|&j| axes[j].0 != 0.);
        let after = (i..axes.len()).find(|&j| axes[j].0 != 0.);
        for j in [before, after].into_iter().flatten() {
            values.extend(known[j].iter().map(|v| v[1]));
        }
        layers[i] = values.into_iter().map(|c| [0., c]).collect();
    }
    fn walk(
        layers: &[Vec<[f64; 2]>],
        seconds: &[f64],
        at: [f64; 2],
        first: bool,
        rates: [f64; 2],
    ) -> Option<f64> {
        let Some((layer, rest)) = layers.split_first() else {
            return Some(0.);
        };
        layer
            .iter()
            .filter(|to| first || at[0] * to[0] >= 0.)
            .filter_map(|to| {
                let step = (0..2)
                    .map(|n| (to[n] - at[n]).abs() / rates[n])
                    .fold(seconds[0], f64::max);
                Some(step + walk(rest, &seconds[1..], *to, false, rates)?)
            })
            .min_by(f64::total_cmp)
    }
    walk(&layers, seconds, start, true, rates)
}

#[test]
fn the_joints_chosen_take_the_least_time_of_every_choice() {
    let mut n = Numbers(77);
    let (mut refused, mut turned_over) = (0, 0);
    for case in 0..60 {
        let mut k = trunnion();
        k.joints[0].travel_rad = Some([[-1.4, 1.4], [-0.3, 1.4]][case % 2]);
        // A quarter of the cases have too little travel for most paths.
        let reach = if case % 4 == 3 { 2. } else { 3.6 + n.next() };
        k.joints[1].travel_rad = Some([-reach, reach]);
        k.joints[0].max_rate_rad_s = 0.8;
        k.joints[1].max_rate_rad_s = 1.5 + n.next();
        let mut c = 3. * n.next();
        let axes: Vec<(f64, f64)> = (0..5)
            .map(|i| {
                c += 1.5 * n.next();
                let a = 0.7 + 0.5 * n.next();
                (if case % 3 == 0 && i == 2 { 0. } else { a }, c)
            })
            .collect();
        let seconds: Vec<f64> = (0..5).map(|_| 0.5 + 0.4 * n.next()).collect();
        let start = [0.2, n.next()];
        let vectors: Vec<Vec3> = axes.iter().map(|&(a, c)| trunnion_axis(a, c)).collect();
        let found = choose_joints(&vectors, &seconds, &k.prepare().unwrap(), start);
        let Some(least) = search(&axes, &seconds, &k, start) else {
            let why = found.unwrap_err();
            assert!(why.contains("pose ") && why.contains("travel"), "{why}");
            refused += 1;
            continue;
        };
        let found = found.unwrap();
        let (mut total, mut at) = (0., start);
        for (i, v) in found.iter().enumerate() {
            assert!(apart(trunnion_axis(v[0], v[1]), vectors[i]) < 1e-8, "{v:?}");
            if i > 0 && at[0] * v[0] < -1e-15 {
                panic!("the tilt changes sign off the pole: {at:?} {v:?}");
            }
            total += (0..2)
                .map(|n| (v[n] - at[n]).abs() / k.joints[n].max_rate_rad_s)
                .fold(seconds[i], f64::max);
            at = *v;
        }
        assert!((total - least).abs() < 1e-9, "case {case}: {total} {least}");
        turned_over += usize::from(found.iter().any(|v| v[0] < -1e-6));
    }
    // The cases decide something.
    assert!(refused >= 1 && turned_over >= 3, "{refused} {turned_over}");
}

#[test]
fn the_whole_path_decides_not_the_first_step() {
    // C runs 0 to 3.5 rad at a tilt of 0.5 and stops at 3.3. From C 0 the near solution runs out; turned over
    // (A -0.5) the path is C -pi to 0.36, inside.
    let mut k = trunnion();
    k.joints[1].travel_rad = Some([-3.3, 3.3]);
    let axes: Vec<Vec3> = (0..8).map(|i| trunnion_axis(0.5, 0.5 * f64::from(i))).collect();
    let found = choose_joints(&axes, &[1.; 7], &k.prepare().unwrap(), [0.5, 0.]).unwrap();
    for (i, v) in found.iter().enumerate() {
        assert!((v[0] + 0.5).abs() < 1e-9, "{found:?}");
        assert!((v[1] - (0.5 * i as f64 - PI)).abs() < 1e-9, "{found:?}");
    }
    // Without an end C goes on past a turn, the short way each time.
    k.joints[1].travel_rad = None;
    k.joints[1].wraps = true;
    let axes: Vec<Vec3> = (0..20).map(|i| trunnion_axis(0.5, 0.5 * f64::from(i))).collect();
    let found = choose_joints(&axes, &[1.; 19], &k.prepare().unwrap(), [0.5, 0.]).unwrap();
    assert!((found[19][1] - 9.5).abs() < 1e-9, "{found:?}");
    assert!(choose_joints(&axes, &[1.; 3], &k.prepare().unwrap(), [0.; 2]).is_err());
}

#[test]
fn a_table_turning_a_quarter_under_the_tip() {
    // The A joint turns the work from upright to on its side, 90 degrees at 3 degrees a second: 30 s. The tip stands
    // at the part's zero, on the joint's axis, so the linear joints stand too.
    let mut k = trunnion();
    k.joints[0].max_rate_rad_s = 3f64.to_radians();
    let law = turn_between([0., 0., 1.], [0., -1., 0.]).unwrap();
    let mut limits = free();
    limits.max_axis_feed_mm_min = Some([600.; 3]);
    let at = |tip: Vec3, k: &Kinematics, limits: &RotaryLimits, law_of: BlockLaw| {
        lower(
            &[motion(1, tip, tip, law)],
            &WorkFrame::identity(),
            &k.prepare().unwrap(),
            TOOL,
            [0.; 2],
            limits,
            &options(law_of),
            &NEVER,
        )
        .unwrap()
    };
    let total = |blocks: &[LoweredBlock]| blocks.iter().map(|b| b.seconds).sum::<f64>();
    for law_of in [BlockLaw::TipLine, BlockLaw::Joints, BlockLaw::GreatCircle] {
        let blocks = at([0.; 3], &k, &limits, law_of);
        assert!((total(&blocks) - 30.).abs() < 1e-6, "{}", total(&blocks));
        for b in &blocks {
            let turned = b.joints[1].rotary_rad[0] - b.joints[0].rotary_rad[0];
            assert!((turned.to_degrees() / b.seconds - 3.).abs() < 1e-6, "{b:?}");
            assert!(!b.limited && !b.reposition);
        }
        assert!((blocks.last().unwrap().joints[1].rotary_rad[0] - FRAC_PI_2).abs() < 1e-9);
    }
    // 100 mm out along Z the tip rides the table round: the linear joints must follow 100 pi / 2 = 157.0796 mm of
    // arc. At 10 mm/s that is 15.70796 s, which rules once the joint could turn at 30 degrees a second (3 s).
    k.joints[0].max_rate_rad_s = 30f64.to_radians();
    let blocks = at([0., 0., 100.], &k, &limits, BlockLaw::TipLine);
    assert!((total(&blocks) - 15.707963).abs() < 1e-4, "{}", total(&blocks));
    // And with a rate that needs as long as the arc, neither is below its limit.
    k.joints[0].max_rate_rad_s = 0.1;
    let blocks = at([0., 0., 100.], &k, &limits, BlockLaw::TipLine);
    assert!((total(&blocks) - 15.707963).abs() < 1e-4, "{}", total(&blocks));
}

#[test]
fn the_linear_joints_acceleration_holds_a_turning_block() {
    // The tip runs 10 mm along the A joint's own direction, 100 mm above it, while A turns 0.1 rad: at 600 mm/min that
    // is 1 s, and the point rides the table round at 0.1 rad/s on a radius of 100: 0.1^2 x 100 = 1 mm/s^2 for the
    // linear joints, which go along X at a steady 10 mm/s. At 0.25 mm/s^2 it takes twice as long. (The mean over the
    // block is 1 - 0.05^2 / 12 of it, 0.9998.)
    let law = turn_between([0., 0., 1.], trunnion_axis(0.1, 0.)).unwrap();
    let plan = [motion(1, [0., 0., 100.], [10., 0., 100.], law)];
    let seconds = |law_of, limit| {
        let limits = RotaryLimits {
            max_normal_accel_mm_s2: limit,
            ..free()
        };
        let blocks = lower(
            &plan,
            &WorkFrame::identity(),
            &trunnion().prepare().unwrap(),
            TOOL,
            [0.; 2],
            &limits,
            &options(law_of),
            &NEVER,
        )
        .unwrap();
        blocks.iter().map(|b| b.seconds).sum::<f64>()
    };
    for law_of in [BlockLaw::TipLine, BlockLaw::GreatCircle] {
        assert!((seconds(law_of, None) - 1.).abs() < 1e-9);
        assert!((seconds(law_of, Some(1.001)) - 1.).abs() < 1e-9);
        let slow = seconds(law_of, Some(0.25));
        assert!((slow - 2.).abs() < 0.001, "{law_of:?}: {slow}");
    }
    // A control that moves joints runs the linear ones straight in each of its blocks.
    assert!((seconds(BlockLaw::Joints, Some(0.25)) - 1.).abs() < 1e-9);
}

#[test]
fn a_cut_about_a_still_tip_keeps_the_tool_to_the_feed() {
    // 0.1 rad about the tip at 600 mm/min: the gauge point, 87.5 mm up, goes 8.75 mm, which takes 0.875 s. The joint,
    // at 1 rad/s, would do it in 0.1 s, and the end of a 20 mm flank would run at 1200 mm/min.
    let law = turn_between([0., 0., 1.], trunnion_axis(0.1, 0.)).unwrap();
    for law_of in [BlockLaw::TipLine, BlockLaw::Joints, BlockLaw::GreatCircle] {
        for tip in [[0.; 3], [20., 0., 5.]] {
            let mut plan = [motion(1, tip, tip, law)];
            let blocks = run(&trunnion(), &plan, [0.; 2], &options(law_of)).unwrap();
            let total: f64 = blocks.iter().map(|b| b.seconds).sum();
            assert!((total - 0.875).abs() < 1e-6, "{law_of:?}: {total}");
            for b in &blocks {
                // Nothing of the machine's holds it back.
                assert!(!b.limited && b.motion.feed_mm_min == Some(600.), "{b:?}");
            }
            // A rapid has no feed to keep: the joint's rate alone.
            (plan[0].kind, plan[0].feed_mm_min) = (MoveKind::Rapid, None);
            let blocks = run(&trunnion(), &plan, [0.; 2], &options(law_of)).unwrap();
            let total: f64 = blocks.iter().map(|b| b.seconds).sum();
            assert!((total - 0.1).abs() < 1e-6, "{law_of:?}: {total}");
        }
    }
}

#[test]
fn feeds_are_lowered_only_past_a_limit_and_to_it() {
    // 10 mm at 600 mm/min is 1 s; A tilts 0.1 rad meanwhile.
    let law = turn_between([0., 0., 1.], trunnion_axis(0.1, 0.)).unwrap();
    let plan = [motion(4, [0.; 3], [10., 0., 0.], law)];
    let mut o = options(BlockLaw::TipLine);
    o.axis_tolerance_rad = 0.003;
    for (rate, feed, limited) in [(0.2, 600., false), (0.1, 600., false), (0.05, 300., true)] {
        let mut k = trunnion();
        k.joints[0].max_rate_rad_s = rate;
        let blocks = run(&k, &plan, [0.; 2], &o).unwrap();
        assert_eq!(blocks.len(), 1);
        let b = &blocks[0];
        assert_eq!(b.limited, limited, "{rate}");
        assert!((b.motion.feed_mm_min.unwrap() - feed).abs() < 1e-7, "{b:?}");
        assert!((b.seconds - 600. / feed).abs() < 1e-9, "{b:?}");
        // An unlimited block keeps its programmed feed to the last digit.
        assert!(limited || b.motion.feed_mm_min == Some(600.));
        let worst = slowest(&plan, &blocks);
        assert_eq!(worst.is_some(), limited);
        if let Some(w) = worst {
            assert!((w.ratio - 0.5).abs() < 1e-9 && w.motion_id == 4 && w.block == 0);
        }
    }
    // A linear joint: a plain line along X in a setup turned a quarter about Z moves machine Y alone.
    let mut limits = free();
    limits.max_axis_feed_mm_min = Some([1e4, 150., 1e4]);
    let turned = WorkFrame {
        origin_mm: [0.; 3],
        x: [0., 1., 0.],
        y: [-1., 0., 0.],
        z: [0., 0., 1.],
    };
    let line = [motion(1, [0.; 3], [10., 0., 0.], AxisLaw::Fixed)];
    let k = trunnion().prepare().unwrap();
    let blocks = lower(&line, &turned, &k, TOOL, [0.; 2], &limits, &o, &NEVER).unwrap();
    assert!((blocks[0].motion.feed_mm_min.unwrap() - 150.).abs() < 1e-9);
    // The table turned back a quarter, the same line is along machine X. A positive C turns the table about -Z.
    let blocks =
        lower(&line, &turned, &k, TOOL, [0., FRAC_PI_2], &limits, &o, &NEVER).unwrap();
    assert_eq!(blocks[0].motion, line[0]);
    assert!((blocks[0].joints[1].linear_mm[0] - 10.).abs() < 1e-9, "{blocks:?}");
}

#[test]
fn a_joints_rate_changes_no_faster_than_its_acceleration() {
    // 1 rad in 1 s beside a block that holds it, at 0.5 rad/s^2: 1/T = 0.5 (T + 1)/2, T^2 + T - 4 = 0.
    let mut t = [1., 1.];
    settle_rates(&[[1., 0.], [0., 0.]], &mut t, [Some(0.5), None]);
    assert!((t[0] - (17f64.sqrt() - 1.) / 2.).abs() < 1e-12 && t[1] == 1., "{t:?}");
    // There and back at 1 rad/s, at 1 rad/s^2: 1/T + 1 = (T + 1)/2, T = 2.
    let mut t = [1., 1.];
    settle_rates(&[[0., 1.], [0., -1.]], &mut t, [None, Some(1.)]);
    assert!((t[0] - 2.).abs() < 1e-12 && t[1] == 1., "{t:?}");
    // On the limit exactly nothing changes: a change of 1 rad/s in 1 s.
    let mut t = [1., 1.];
    settle_rates(&[[1., 0.], [0., 0.]], &mut t, [Some(1.), None]);
    assert_eq!(t, [1., 1.]);
    let mut n = Numbers(5);
    for _ in 0..50 {
        let turned: Vec<[f64; 2]> = (0..40).map(|_| [n.next(), 0.3 * n.next()]).collect();
        let first: Vec<f64> = (0..40).map(|_| 0.6 + 0.5 * n.next()).collect();
        let mut t = first.clone();
        settle_rates(&turned, &mut t, [Some(0.7), Some(0.2)]);
        for i in 0..40 {
            assert!(t[i] >= first[i]);
            for (k, a) in [0.7, 0.2].into_iter().enumerate().filter(|_| i > 0) {
                let change = (turned[i][k] / t[i] - turned[i - 1][k] / t[i - 1]).abs();
                assert!(change <= a * (t[i] + t[i - 1]) / 2. * (1. + 1e-9), "{change}");
            }
        }
    }
    // In a lowered path: the tilt starts from a line on which it stands.
    let mut k = trunnion();
    k.joints[0].max_acceleration_rad_s2 = Some(0.05);
    let law = turn_between([0., 0., 1.], trunnion_axis(0.1, 0.)).unwrap();
    let plan = [
        motion(1, [-10., 0., 0.], [0.; 3], AxisLaw::Fixed),
        motion(2, [0.; 3], [10., 0., 0.], law),
    ];
    let mut o = options(BlockLaw::TipLine);
    o.axis_tolerance_rad = 0.003;
    let blocks = run(&k, &plan, [0.; 2], &o).unwrap();
    // 0.1/T = 0.05 (T + 1)/2: T^2 + T - 4 = 0 again.
    assert!((blocks[1].seconds - (17f64.sqrt() - 1.) / 2.).abs() < 1e-9, "{blocks:?}");
    assert!(blocks[1].limited && !blocks[0].limited);
}

#[test]
fn a_great_circle_block_has_the_time_its_fastest_joint_needs() {
    for (name, k) in [machines().remove(0), machines().remove(3)] {
        let prepared = k.prepare().unwrap();
        let (m, start) = pass(&k, 0.05, 0.9, [0.; 3], [2., 0., 0.]);
        let blocks = run(&k, &[m], start, &options(BlockLaw::GreatCircle)).unwrap();
        assert!(blocks.len() < 200, "{name}: {}", blocks.len());
        let (mut total, mut needed) = (0., 0.);
        for b in &blocks {
            let AxisLaw::Turn {
                start,
                about,
                angle_rad,
            } = b.motion.axis
            else {
                panic!("{:?}", b.motion.axis)
            };
            // The joints along the block, each solution next to the last.
            let mut at = b.joints[0].rotary_rad;
            for i in 1..=200 {
                let axis = unit(direction(&spin(about, angle_rad * f64::from(i) / 200.), start));
                let next = prepared
                    .solve_axis(axis, at)
                    .unwrap()
                    .into_iter()
                    .map(|s| -> [f64; 2] {
                        std::array::from_fn(|n| {
                            let v = s.rotary_rad[n];
                            v + TAU * ((at[n] - v) / TAU).round()
                        })
                    })
                    .min_by(|p, q| {
                        let away = |v: &[f64; 2]| (v[0] - at[0]).abs() + (v[1] - at[1]).abs();
                        away(p).total_cmp(&away(q))
                    })
                    .unwrap();
                let rate = (0..2).map(|n| (next[n] - at[n]).abs()).fold(0., f64::max) * 200.;
                assert!(rate <= b.seconds * (1. + 1e-6), "{name}: {rate} {}", b.seconds);
                needed += rate / 200.;
                at = next;
            }
            assert!((0..2).all(|n| (at[n] - b.joints[1].rotary_rad[n]).abs() < 1e-7), "{name}");
            total += b.seconds;
        }
        // Not far from what a control changing speed inside a block could do.
        assert!(total < 2. * needed, "{name}: {total} {needed}");
    }
}

#[test]
fn arcs_stay_arcs_only_where_the_words_have_a_plane_for_them() {
    let arc = Curve::Arc {
        start: [10., 0., 1.],
        end: [0., 10., 1.],
        center: [0., 0., 1.],
        plane: Plane::Xy,
        sweep_rad: FRAC_PI_2,
    };
    let helix = Curve::Helix {
        start: [0., 10., 1.],
        end: [0., 10., -3.],
        center: [0., 0., 1.],
        plane: Plane::Xy,
        sweep_rad: -TAU,
    };
    let mut plan = vec![
        motion(1, [0.; 3], [0.; 3], AxisLaw::Fixed),
        motion(2, [0.; 3], [0.; 3], AxisLaw::Fixed),
    ];
    (plan[0].curve, plan[1].curve) = (arc, helix);
    let all = machines();
    let (table, head) = (&all[0].1, &all[2].1);
    for (k, law, kept) in [
        (table, BlockLaw::Joints, true),
        (table, BlockLaw::TipLine, false),
        (head, BlockLaw::Joints, false),
    ] {
        let prepared = k.prepare().unwrap();
        let rotary = [0.6, 0.9];
        // The setup stands along the tool at these angles.
        let z = prepared.axis(&rotary);
        let x = unit(cross([0.1, 1., 0.2], z));
        let frame = WorkFrame {
            origin_mm: [3., 4., 5.],
            x,
            y: cross(z, x),
            z,
        };
        let o = options(law);
        let blocks =
            lower(&plan, &frame, &prepared, TOOL, rotary, &free(), &o, &NEVER).unwrap();
        if kept {
            assert_eq!(
                blocks.iter().map(|b| b.motion.clone()).collect::<Vec<_>>(),
                plan
            );
            continue;
        }
        // r a^2 / 8 <= 0.002 for r = 10: at most 0.04 rad a chord, so 40 for the quarter and 158 for the turn.
        let count = |id: u64| blocks.iter().filter(|b| b.motion.id == id).count();
        assert_eq!((count(1), count(2)), (40, 158));
        let mut at = [0usize; 2];
        for b in &blocks {
            let which = b.motion.id as usize - 1;
            let n = [40., 158.][which];
            let from = at[which] as f64;
            at[which] += 1;
            let (p, q) = (b.motion.curve.start(), b.motion.curve.end());
            for i in 0..=8 {
                let s = f64::from(i) / 8.;
                let t = (from + s) / n;
                let (angle, z) = [(FRAC_PI_2 * t, 1.), (FRAC_PI_2 - TAU * t, 1. - 4. * t)][which];
                let want = [10. * angle.cos(), 10. * angle.sin(), z];
                let on: Vec3 = std::array::from_fn(|n| p[n] + s * (q[n] - p[n]));
                assert!(far(on, want) <= 0.002 + 1e-9, "{}", far(on, want));
            }
            for (j, tip) in b.joints.iter().zip([p, q]) {
                let (tip_at, axis) = chain(k, j, TOOL);
                assert!(far(tip_at, frame.to_design(tip)) < 1e-9 && apart(axis, z) < 1e-9);
            }
        }
        assert_eq!(blocks.last().unwrap().motion.curve.end(), [0., 10., -3.]);
    }
}

#[test]
fn the_rounding_of_words_moves_the_tool_within_its_bound() {
    // One table joint 200 mm from the tip, words of 0.001 mm and 0.001 degrees: 0.000866 + 200 x 0.0000087266 mm.
    let k = Kinematics {
        joints: vec![joint("A", Side::Work, [-1., 0., 0.], [0.; 3])],
        ..trunnion()
    };
    let prepared = k.prepare().unwrap();
    let at = Joints {
        linear_mm: prepared.linear([5., 0., 200.], &[0.3, 0.], TOOL),
        rotary_rad: [0.3, 0.],
    };
    let unit_rad = 0.001f64.to_radians();
    let b = rounding_bound(&prepared, &at, TOOL, BlockLaw::Joints, 0.001, unit_rad, 0.).unwrap();
    assert!((b.radius_mm[0] - 200.).abs() < 1e-9, "{b:?}");
    assert!((b.tip_mm - 0.0026113).abs() < 1e-7, "{b:?}");
    let b = rounding_bound(&prepared, &at, TOOL, BlockLaw::TipLine, 0.001, unit_rad, 50.).unwrap();
    assert!((b.tip_mm - 0.0008660).abs() < 1e-7, "{b:?}");
    assert!((b.tool_mm - 0.0008660 - 50. * 8.7266e-6).abs() < 1e-7, "{b:?}");
    let check = |tolerance| {
        check_rounding(
            &prepared,
            &at,
            TOOL,
            BlockLaw::Joints,
            0.001,
            unit_rad,
            0.,
            tolerance,
        )
    };
    check(0.0027).unwrap();
    let why = check(0.0025).unwrap_err();
    assert!(why.contains("200.000 mm from rotary joint A"), "{why}");
    // Against the true effect of any rounding, on every machine.
    let mut n = Numbers(3);
    let (unit_mm, unit_rad) = (0.01, 0.01f64.to_radians());
    for (name, k) in machines() {
        let prepared = k.prepare().unwrap();
        let mut tight = 0f64;
        for _ in 0..300 {
            let at = Joints {
                linear_mm: std::array::from_fn(|_| 200. * n.next()),
                rotary_rad: std::array::from_fn(|_| 2. * n.next()),
            };
            let bound =
                rounding_bound(&prepared, &at, TOOL, BlockLaw::Joints, unit_mm, unit_rad, 0.)
                    .unwrap();
            let sign = |v: f64| if v < 0. { -0.5 } else { 0.5 };
            let rounded = Joints {
                linear_mm: at.linear_mm.map(|v| v + unit_mm * sign(n.next())),
                rotary_rad: at.rotary_rad.map(|v| v + unit_rad * sign(n.next())),
            };
            let (a, b) = (chain(&k, &at, TOOL), chain(&k, &rounded, TOOL));
            assert!(far(a.0, b.0) <= bound.tip_mm + 1e-10, "{name}");
            assert!(apart(a.1, b.1) <= bound.axis_rad + 1e-10, "{name}");
            tight = tight.max(far(a.0, b.0) / bound.tip_mm);
        }
        assert!(tight > 0.5, "{name}: {tight}");
    }
}

#[test]
fn an_indexed_setup_is_a_three_axis_one_where_it_stands() {
    let all = machines();
    let table = all[0].1.prepare().unwrap();
    let rotary = [0.7, -1.2];
    let z = table.axis(&rotary);
    let x = unit(cross([0., 1., 0.], z));
    let frame = WorkFrame {
        origin_mm: [7., 1., -3.],
        x,
        y: cross(z, x),
        z,
    };
    let on = indexed_frame(&table, &frame, rotary).unwrap();
    on.validate().unwrap();
    // The spindle stands along the setup's Z, and the tip is the gauge point less the length.
    assert!(far(on.z, [0., 0., 1.]) < 1e-12, "{on:?}");
    let gauge = all[0].1.gauge_mm;
    for tip in [[0.; 3], [12., -30., 8.]] {
        let q = table.linear(frame.to_design(tip), &rotary, TOOL);
        let machine = on.to_design(tip);
        let want = [q[0] + gauge[0], q[1] + gauge[1], q[2] + gauge[2] - TOOL];
        assert!(far(machine, want) < 1e-9, "{machine:?} {want:?}");
        let (seen, _) = chain(
            &all[0].1,
            &Joints {
                linear_mm: q,
                rotary_rad: rotary,
            },
            TOOL,
        );
        assert!(far(seen, frame.to_design(tip)) < 1e-9);
    }
    let head = all[1].1.prepare().unwrap();
    let why = indexed_frame(&head, &frame, [0.; 2]).unwrap_err();
    assert!(why.contains("joint A turns the head"), "{why}");
}

#[test]
fn lowering_through_json_gives_the_same_blocks() {
    let k = trunnion();
    let law = turn_between([0., 0., 1.], trunnion_axis(0.4, 0.)).unwrap();
    let plan = [motion(1, [0.; 3], [10., 0., 0.], law)];
    let o = options(BlockLaw::TipLine);
    let request = serde_json::json!({
        "motions": plan, "frame": WorkFrame::identity(), "machine": k, "gauge_length_mm": TOOL,
        "start": [0., 0.], "limits": {"max_feed_mm_min": 10000.}, "options": o,
    });
    let text = lower_json(&request.to_string(), &NEVER).unwrap();
    let direct = run(&k, &plan, [0.; 2], &o).unwrap();
    assert_eq!(text, serde_json::to_string(&direct).unwrap());
    assert!(text.contains("\"law\":\"tip_line\"") && text.contains("\"reposition\":false"));
    let why = lower_json(&request.to_string(), &|| true).unwrap_err();
    assert!(why.contains("cancelled"), "{why}");
}

fn program(frame: WorkFrame, tip: Vec3, motions: &[Motion]) -> Program {
    let tool = serde_json::from_value(serde_json::json!({"id":"t","cutter":{"id":"flat","name":"mill","shape":{"kind":"flat"},"diameter_mm":4.,"cutting_length_mm":20.,"overall_length_mm":40.,"shank_diameter_mm":4.,"flutes":2,"center_cutting":true,"material":"carbide"},"stickout_mm":25.,"gauge_length_mm":40.,"holders":[{"z_min_mm":25.,"z_max_mm":40.,"radius_min_mm":4.,"radius_max_mm":4.}]})).unwrap();
    let mut events = vec![
        Event::WorkOffset { number: 1 },
        Event::ToolChange {
            tool: "t".into(),
            number: 1,
            length_register: 1,
            position_after_mm: tip,
        },
        Event::Spindle {
            rpm: 12000.,
            direction: SpindleDirection::Cw,
        },
    ];
    events.extend(motions.iter().map(|m| Event::Motion { motion: m.clone() }));
    Program {
        version: 1,
        id: "rotary".into(),
        revision: "r1".into(),
        units: "mm".into(),
        tolerance_mm: 0.001,
        frame,
        initial_position_mm: tip,
        tools: vec![tool],
        events,
    }
}
fn on(k: &Kinematics, start_rad: [f64; 2]) -> RotaryProgram {
    RotaryProgram {
        kinematics: k.clone(),
        start_rad,
        axis_tolerance_rad: 1e-4,
    }
}

#[test]
fn cycle_times_count_the_rotary_joints() {
    let settings = |k: &Kinematics, mode| Schedule {
        policy: Policy {
            tangential_accel_mm_s2: 100.,
            rapid_feed_mm_min: 6000.,
            junction_mode: mode,
            feed_reserve_fraction: 0.,
            per_block_s: 0.,
        },
        max_feed_mm_min: 10000.,
        max_normal_accel_mm_s2: None,
        max_axis_feed_mm_min: None,
        work_to_machine: WorkFrame::identity(),
        feed_quantum_mm_min: 0.001,
        adjust_feeds: true,
        rotary: Some(on(k, [0.; 2])),
    };
    let tilt = |id, from: Vec3, to: Vec3, a: f64, b: f64| {
        let law = AxisLaw::TipLine {
            from_rad: [a, 0.],
            to_rad: [b, 0.],
        };
        motion(id, from, to, law)
    };
    let time = |k: &Kinematics, mode, motions: &[Motion]| {
        let p = program(WorkFrame::identity(), motions[0].curve.start(), motions);
        schedule(&p, settings(k, mode), &NEVER).unwrap()
    };
    let mut k = trunnion();
    k.joints[0].max_rate_rad_s = 0.5;
    // In place, without an acceleration: pi/2 at 0.5 rad/s.
    let quarter = [tilt(1, [0.; 3], [0.; 3], 0., FRAC_PI_2)];
    let r = time(&k, JunctionMode::ExactStop, &quarter);
    assert!((r.motion_seconds - PI).abs() < 1e-9, "{}", r.motion_seconds);
    // At 0.25 rad/s^2 it takes 2 s to reach the rate and 2 to leave it: 0.5/0.25 = 2 s more in all.
    k.joints[0].max_acceleration_rad_s2 = Some(0.25);
    let r = time(&k, JunctionMode::ExactStop, &quarter);
    assert!((r.motion_seconds - PI - 2.).abs() < 1e-9, "{}", r.motion_seconds);
    // 0.25 rad never reaches the rate: 2 sqrt(0.25 / 0.25) = 2 s.
    let r = time(&k, JunctionMode::ExactStop, &[tilt(1, [0.; 3], [0.; 3], 0., 0.25)]);
    assert!((r.motion_seconds - 2.).abs() < 1e-9, "{}", r.motion_seconds);
    // 10 mm with 0.1 rad at 0.05 rad/s^2: the path may gain only 0.05 x 10 / 0.1 = 5 mm/s^2, not 100, and turns
    // round at 5 mm: 2 sqrt(10 / 5) = 2.828427 s.
    k.joints[0].max_acceleration_rad_s2 = Some(0.05);
    let r = time(&k, JunctionMode::ExactStop, &[tilt(1, [0.; 3], [10., 0., 0.], 0., 0.1)]);
    assert!((r.motion_seconds - 8f64.sqrt()).abs() < 1e-9, "{}", r.motion_seconds);
    // A rate limit lowers the feed: 1 rad over 10 mm at 0.5 rad/s is 2 s, 300 mm/min.
    k.joints[0].max_acceleration_rad_s2 = None;
    let r = time(&k, JunctionMode::ExactStop, &[tilt(1, [0.; 3], [10., 0., 0.], 0., 1.)]);
    assert_eq!(r.feed_limited_motions, 1);
    assert!((r.segments[0].scheduled_feed_mm_min.unwrap() - 300.).abs() < 0.0021, "{r:?}");
    // The linear joints' acceleration: 100 mm out from A, 0.1 rad over 10 mm at 600 mm/min is 1 mm/s^2, so 0.25 is
    // kept at half the feed. A still tip there turns no faster than 0.05 rad/s: 2 s.
    let bent = Schedule {
        max_normal_accel_mm_s2: Some(0.25),
        ..settings(&k, JunctionMode::ExactStop)
    };
    let out = [0., 0., 100.];
    let p = program(WorkFrame::identity(), out, &[tilt(1, out, [10., 0., 100.], 0., 0.1)]);
    let r = schedule(&p, bent.clone(), &NEVER).unwrap();
    assert!((r.segments[0].scheduled_feed_mm_min.unwrap() - 300.).abs() < 0.1, "{r:?}");
    let p = program(WorkFrame::identity(), out, &[tilt(1, out, out, 0., 0.1)]);
    let r = schedule(&p, bent, &NEVER).unwrap();
    assert!((r.motion_seconds - 2.).abs() < 0.001, "{r:?}");
    // One line in two blocks. Turning alike they run as one; when only the second turns, the joint must reach its
    // rate between their middles: at v its rate is v x 0.1/10, over (10 + 10)/2 / v seconds at 0.0025 rad/s^2, so
    // v^2 = 0.0025 x 10 / 0.01, v = 1.58114 mm/s.
    k.joints[0].max_acceleration_rad_s2 = Some(0.0025);
    let (a, b, c) = ([0.; 3], [10., 0., 0.], [20., 0., 0.]);
    let r = time(&k, JunctionMode::Tangent, &[tilt(1, a, b, 0., 0.), tilt(2, b, c, 0., 0.1)]);
    assert!((r.segments[0].exit_mm_s - 2.5f64.sqrt()).abs() < 1e-6, "{r:?}");
    let r = time(&k, JunctionMode::ExactStop, &[tilt(1, a, b, 0., 0.), tilt(2, b, c, 0., 0.1)]);
    assert_eq!(r.segments[0].exit_mm_s, 0.);
}

fn checker(
    k: Option<&Kinematics>,
    start: [f64; 2],
    p: &Program,
    gauge_travel: Option<[Vec3; 2]>,
) -> Result<IntentChecker, String> {
    let mut header = p.clone();
    header.events.clear();
    let settings: Intent = serde_json::from_value(serde_json::json!({
        "capabilities": {"id":"mill","planes":["xy"],"arcs":true,"helices":true,"max_sweep_rad":100.,
            "max_feed_mm_min":10000.,"max_spindle_rpm":30000.,"max_tool_number":99,"max_length_register":99,
            "max_work_offset":9,"tool_changes":true,"flood":true,"mist":true},
        "tolerance_mm":0.005,"feed_tolerance_mm_min":0.1,"work_to_machine":WorkFrame::identity(),
        "tip_travel_mm":null,"gauge_travel_mm":gauge_travel,"definition":{"plain":"machine"},"run_id":"r",
        "decoded_initial_position_mm":p.initial_position_mm,
        "rotary": k.map(|k| on(k, start)),
    }))
    .unwrap();
    IntentChecker::begin(&header, settings, &["BEGIN".into()]).map(|s| s.0)
}
/// The program written and read back as `read`.
fn posted(mut c: IntentChecker, p: &Program, read: &Program) -> Result<(), String> {
    c.consume(
        &p.events,
        &read.events.iter().map(|e| vec![e.clone()]).collect::<Vec<_>>(),
        &vec![vec!["BLOCK".into()]; p.events.len()],
        &NEVER,
    )
    .map(|_| ())
}

#[test]
fn a_tilted_setup_is_checked_on_the_machines_own_joints() {
    // At A 90 the setup below stands along the spindle: its (u, v, w) is the part's (u, -w, v), which the table puts
    // at machine (u, v, w). With a 40 mm tool the Z joint is w + 40.
    let frame = WorkFrame {
        origin_mm: [0.; 3],
        x: [1., 0., 0.],
        y: [0., 0., 1.],
        z: [0., -1., 0.],
    };
    let k = trunnion();
    let start = [FRAC_PI_2, 0.];
    let travel = Some([[-50., -50., 0.], [50., 50., 100.]]);
    let up = |w: f64| {
        let moves = [motion(1, [0., 0., 10.], [5., 20., w], AxisLaw::Fixed)];
        program(frame.clone(), [0., 0., 10.], &moves)
    };
    // Without rotary joints nothing can turn the setup to the spindle.
    let why = checker(None, start, &up(20.), None).err().unwrap();
    assert!(why.contains("tilted") && why.contains("kinematics"), "{why}");
    let ran = |w| posted(checker(Some(&k), start, &up(w), travel).unwrap(), &up(w), &up(w));
    ran(59.9).unwrap();
    // On its limit the joint is inside; past it, not.
    ran(60.).unwrap();
    let why = ran(60.001).unwrap_err();
    assert!(why.contains("machine Z") && why.contains("A 90.0000°"), "{why}");
    // The joints must stand as the setup needs them.
    let p = up(20.);
    let why = posted(checker(Some(&k), [0.; 2], &p, travel).unwrap(), &p, &p).unwrap_err();
    assert!(why.contains("off the axis"), "{why}");
}

#[test]
fn travel_is_checked_all_along_a_turning_move() {
    // The tip stands at the part's (0, 0, 100) while A turns -45 to 45: the point rises from 70.7 to 100 over the
    // table and falls again. The Z joint is that plus the tool's 40 mm; at both ends 110.7, in the middle 140.
    let k = trunnion();
    let tip = [0., 0., 100.];
    let law = AxisLaw::TipLine {
        from_rad: [-FRAC_PI_4, 0.],
        to_rad: [FRAC_PI_4, 0.],
    };
    let p = program(WorkFrame::identity(), tip, &[motion(1, tip, tip, law)]);
    let ran = |high: f64| {
        let travel = Some([[-200., -200., 0.], [200., 200., high]]);
        posted(checker(Some(&k), [-FRAC_PI_4, 0.], &p, travel).unwrap(), &p, &p)
    };
    ran(140.1).unwrap();
    let why = ran(139.9).unwrap_err();
    assert!(why.contains("machine Z"), "{why}");
    assert!(ran(110.).is_err());
}

#[test]
fn the_axis_that_was_written_is_held_to_the_one_planned() {
    let mut k = trunnion();
    let turned = |to: f64| {
        let law = AxisLaw::TipLine {
            from_rad: [0.; 2],
            to_rad: [to, 0.],
        };
        program(WorkFrame::identity(), [0.; 3], &[motion(1, [0.; 3], [10., 0., 0.], law)])
    };
    let plan = turned(0.02);
    let ran = |k: &Kinematics, read: &Program| {
        posted(checker(Some(k), [0.; 2], &plan, None).unwrap(), &plan, read)
    };
    ran(&k, &turned(0.02)).unwrap();
    // A word's rounding, then a wrong word.
    ran(&k, &turned(0.02 + 5e-5)).unwrap();
    let why = ran(&k, &turned(0.021)).unwrap_err();
    assert!(why.contains("tool axis deviation"), "{why}");
    // The great circle itself in one block, against joints that run it.
    let law = turn_between([0., 0., 1.], trunnion_axis(0.02, 0.)).unwrap();
    let great = program(
        WorkFrame::identity(),
        [0.; 3],
        &[motion(1, [0.; 3], [10., 0., 0.], law)],
    );
    posted(checker(Some(&k), [0.; 2], &great, None).unwrap(), &great, &plan).unwrap();
    // 0.02 rad in the 1 s the feed gives: too fast at 0.019 rad/s, on the limit at 0.02.
    k.joints[0].max_rate_rad_s = 0.02;
    ran(&k, &plan).unwrap();
    k.joints[0].max_rate_rad_s = 0.019;
    let why = ran(&k, &plan).unwrap_err();
    assert!(why.contains("rotary joint A turns at"), "{why}");
}

#[test]
fn a_program_keeps_the_tool_where_the_last_move_left_it() {
    let k = trunnion();
    let law = |a: f64, b: f64| AxisLaw::TipLine {
        from_rad: [a, 0.],
        to_rad: [b, 0.],
    };
    let run = |second: AxisLaw| {
        let p = program(
            WorkFrame::identity(),
            [0.; 3],
            &[
                motion(1, [0.; 3], [10., 0., 0.], law(0., 0.3)),
                motion(2, [10., 0., 0.], [20., 0., 0.], second),
            ],
        );
        let mut v = ProgramValidator::for_machine(&p, None, Some(&on(&k, [0.; 2])))?;
        v.consume(&p.events).map(|()| v.summary.fed_length_mm)
    };
    assert_eq!(run(law(0.3, 0.1)).unwrap(), 20.);
    assert!(run(law(0.2, 0.1)).unwrap_err().contains("jump"));
    assert!(run(AxisLaw::Fixed).unwrap_err().contains("off the axis"));
    // A machine that declares no rotary joint reads three-axis moves only.
    let p = program(
        WorkFrame::identity(),
        [0.; 3],
        &[motion(1, [0.; 3], [10., 0., 0.], law(0., 0.3))],
    );
    let why = p.validate(None).unwrap_err();
    assert!(why.contains("axis turns"), "{why}");
}
