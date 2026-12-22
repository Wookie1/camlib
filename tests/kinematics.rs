//! Rotary kinematics (#2) against a machine built link by link from 4x4
//! matrices, LinuxCNC's own formulas, hand-worked poses and dense sampling
//! of the true motion: none of it with the module's equations.
use camlib::kinematics::{
    Joints, Kinematics, PoseMove, PreparedKinematics, Preference, RotaryJoint, Side, angle_between,
    turn_between,
};
use camlib::motion::{AxisLaw, Curve, Motion, MoveKind, Plane, Vec3, WorkFrame};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

type M4 = [[f64; 4]; 4];
fn mul(a: &M4, b: &M4) -> M4 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|k| a[i][k] * b[k][j]).sum()))
}
fn shift(t: Vec3) -> M4 {
    let mut m: M4 = std::array::from_fn(|i| std::array::from_fn(|j| f64::from(u8::from(i == j))));
    for i in 0..3 {
        m[i][3] = t[i];
    }
    m
}
/// The rotation matrix written out entry by entry (not Rodrigues on a vector).
fn spin(u: Vec3, angle: f64) -> M4 {
    let (s, c) = angle.sin_cos();
    let v = 1. - c;
    let [x, y, z] = u;
    let mut m = shift([0.; 3]);
    let r = [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
    ];
    for i in 0..3 {
        m[i][..3].copy_from_slice(&r[i]);
    }
    m
}
fn about(u: Vec3, p: Vec3, angle: f64) -> M4 {
    mul(&mul(&shift(p), &spin(u, angle)), &shift(p.map(|v| -v)))
}
/// Inverse of a rigid map.
fn undo(m: &M4) -> M4 {
    let mut r = shift([0.; 3]);
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = m[j][i];
        }
        r[i][3] = -(0..3).map(|k| m[k][i] * m[k][3]).sum::<f64>();
    }
    r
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

const TOOL: f64 = 87.5;

fn joint(word: &str, side: Side, axis: Vec3, point_mm: Vec3) -> RotaryJoint {
    RotaryJoint {
        word: word.into(),
        side,
        axis,
        point_mm,
        travel_rad: Some([-2. * PI, 2. * PI]),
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
    let h = std::f64::consts::FRAC_1_SQRT_2;
    use Side::{Head, Work};
    vec![
        (
            "table A/C, standard directions",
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
        (
            "table with skew axes that do not meet",
            machine(vec![
                joint("A", Work, [0.96, 0., 0.28], [0., 8., -20.]),
                joint("C", Work, [0., 0.6, 0.8], [15., 0., 0.]),
            ]),
        ),
    ]
}
/// Tip and axis in the part, link by link.
fn chain(k: &Kinematics, j: &Joints) -> (Vec3, Vec3) {
    let f = &k.part_to_machine;
    let mut place = shift(f.origin_mm);
    for i in 0..3 {
        place[i][0] = f.x[i];
        place[i][1] = f.y[i];
        place[i][2] = f.z[i];
    }
    let (mut table, mut head) = (shift([0.; 3]), shift(j.linear_mm));
    for (n, joint) in k.joints.iter().enumerate() {
        let turn = about(joint.axis, joint.point_mm, j.rotary_rad[n]);
        match joint.side {
            Side::Work => table = mul(&table, &turn),
            Side::Head => head = mul(&head, &turn),
        }
    }
    let seen = mul(&undo(&mul(&table, &place)), &head);
    let tip: Vec3 = std::array::from_fn(|i| k.gauge_mm[i] - TOOL * k.tool_axis[i]);
    (point(&seen, tip), direction(&seen, k.tool_axis))
}
/// A fixed sequence of numbers in [-1, 1).
struct Numbers(u64);
impl Numbers {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.
    }
    fn joints(&mut self, reach: f64) -> Joints {
        Joints {
            linear_mm: std::array::from_fn(|_| 300. * self.next()),
            rotary_rad: std::array::from_fn(|_| reach * self.next()),
        }
    }
}
fn wrapped(a: f64) -> f64 {
    (a + PI).rem_euclid(TAU) - PI
}

#[test]
fn joints_to_pose_and_back_on_every_configuration() {
    let mut n = Numbers(20261222);
    for (name, declared) in machines() {
        let k = declared.prepare().unwrap();
        for _ in 0..400 {
            let j = n.joints(3.);
            let (tip, axis) = chain(&declared, &j);
            let pose = k.forward(&j, TOOL);
            assert!(far(pose.tip, tip) < 1e-9, "{name}: {pose:?} {tip:?}");
            assert!(far(pose.axis, axis) < 1e-12, "{name}");
            let found = k.solve_axis(axis, [0.; 2]).unwrap();
            assert!(!found.is_empty(), "{name}: {axis:?} not solved");
            for s in &found {
                let linear_mm = k.linear(tip, &s.rotary_rad, TOOL);
                let (again, along) = chain(
                    &declared,
                    &Joints {
                        linear_mm,
                        rotary_rad: s.rotary_rad,
                    },
                );
                assert!(far(again, tip) < 1e-8, "{name}: {s:?}");
                assert!(far(along, axis) < 3e-9, "{name}: {s:?}");
            }
            assert!(
                found.iter().any(|s| (0..2)
                    .all(|i| wrapped(s.rotary_rad[i] - j.rotary_rad[i]).abs() < 1e-6)),
                "{name}: the joints the pose was made with are not among its solutions: {j:?} {found:?}"
            );
        }
    }
}

#[test]
fn a_trunnion_at_a_hand_worked_pose() {
    // A turns the table about -X through (Y 0, Z -50); C about -Z through X 0, Y 0; the part's zero on the C axis at
    // Z 0, the spindle's gauge point at 0. A = 90 degrees tips the part's +Z over to machine -Y or +Y:
    // the table turns by the right hand about -X, taking +Z to +Y. The tool is then along the part's -Y... the axis
    // seen from the part is Rot(-X, 90)^-1 (0,0,1) = Rot(X, 90)(0,0,1) = (0, -1, 0).
    let declared = Kinematics {
        joints: vec![
            joint("A", Side::Work, [-1., 0., 0.], [0., 0., -50.]),
            joint("C", Side::Work, [0., 0., -1.], [0., 0., 0.]),
        ],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    };
    let k = declared.prepare().unwrap();
    let at = k.forward(
        &Joints {
            linear_mm: [0., 0., 100.],
            rotary_rad: [FRAC_PI_2, 0.],
        },
        100.,
    );
    assert!(far(at.axis, [0., -1., 0.]) < 1e-12, "{at:?}");
    // The tip is at machine (0, 0, 0): 50 above the A axis. In the part that point is turned back by Rot(X, 90)
    // about the axis: (0, 0, 50) from the axis becomes (0, -50, 0), so the part point is (0, -50, -50).
    assert!(far(at.tip, [0., -50., -50.]) < 1e-12, "{at:?}");
    // C at 30 degrees more: the same machine point, turned back by Rot(Z, 30) about the part's Z.
    let at = k.forward(
        &Joints {
            linear_mm: [0., 0., 100.],
            rotary_rad: [FRAC_PI_2, PI / 6.],
        },
        100.,
    );
    let (s, c) = (PI / 6.).sin_cos();
    assert!(far(at.tip, [50. * s, -50. * c, -50.]) < 1e-12, "{at:?}");
    assert!(far(at.axis, [s, -c, 0.]) < 1e-12, "{at:?}");
}

#[test]
fn linuxcnc_xyzac_trt_agrees() {
    // LinuxCNC 2.9, src/emc/kinematics/trtfuncs.c, xyzacKinematicsForward, with x_rot_point = y_rot_point =
    // z_rot_point = 0, y_offset = dy, z_offset = dz and the tool length dt: the work point of joints (x, y, z, a, c).
    let (dy, dz, dt) = (12., -7.5, 60.);
    let declared = Kinematics {
        // Its A axis is through y = dy, z = dz + dt over the machine's zero for a gauge point at 0, and turns the
        // opposite way to the standard's (docs/multi-axis.md 2.1): the table turns by +a about +X, +c about +Z.
        joints: vec![
            joint("A", Side::Work, [1., 0., 0.], [0., dy, dz - dt + dt]),
            joint("C", Side::Work, [0., 0., 1.], [0., 0., 0.]),
        ],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0., 0., dt],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    };
    let k = declared.prepare().unwrap();
    let mut n = Numbers(7);
    for _ in 0..200 {
        let j = n.joints(3.);
        let [x, y, z] = j.linear_mm;
        let [a, c] = j.rotary_rad;
        // P = Rz(-c) Rx(-a) about the A axis, written out.
        let (py, pz) = (y - dy, z - dz);
        let (qy, qz) = (a.cos() * py + a.sin() * pz + dy, -a.sin() * py + a.cos() * pz + dz);
        let want = [c.cos() * x + c.sin() * qy, -c.sin() * x + c.cos() * qy, qz];
        let got = k.forward(&j, dt);
        assert!(far(got.tip, want) < 1e-9, "{got:?} {want:?}");
        assert!(far(got.axis, [c.sin() * a.sin(), c.cos() * a.sin(), a.cos()]) < 1e-12);
    }
}

#[test]
fn what_a_nutating_head_reaches() {
    let declared = machines().remove(3).1;
    let k = declared.prepare().unwrap();
    // A 45 degree joint carrying a tool 45 degrees off it, on a vertical first axis: 0 to 90 degrees off vertical.
    for (degrees, solutions) in [(0.1, 2), (45., 2), (89.9, 2), (91., 0), (180., 0)] {
        let (s, c) = f64::to_radians(degrees).sin_cos();
        let f = &declared.part_to_machine;
        let axis = [f.x[0] * s, f.y[0] * s, c];
        let found = k.solve_axis(axis, [0.; 2]).unwrap();
        assert_eq!(found.len(), solutions, "{degrees} degrees: {found:?}");
    }
    assert!(k.unreachable([0., 0., -1.]).contains("no angles of C and B"));
}

#[test]
fn a_joint_the_tool_lies_along_keeps_its_value() {
    let declared = machines().remove(0).1;
    let k = declared.prepare().unwrap();
    // Straight up on a trunnion: ordinary three-axis work, C free.
    let up = k.solve_axis([0., 0., 1.], [0.4, 1.25]).unwrap();
    assert_eq!(up.len(), 1, "{up:?}");
    assert_eq!(up[0].free, [false, true]);
    assert!(up[0].rotary_rad[0].abs() < 1e-9 && up[0].rotary_rad[1] == 1.25, "{up:?}");
    // Just off it: two solutions half a turn of C apart, A equal and opposite, each still exact.
    for tilt in [1e-3f64, 1e-6, 1e-8] {
        let f = &declared.part_to_machine;
        let (s, c) = tilt.sin_cos();
        let axis = [f.x[1] * s, f.y[1] * s, c];
        let two = k.solve_axis(axis, [0.; 2]).unwrap();
        assert_eq!(two.len(), 2, "{tilt}: {two:?}");
        assert!((two[0].rotary_rad[0] + two[1].rotary_rad[0]).abs() < 1e-9);
        assert!((wrapped(two[0].rotary_rad[1] - two[1].rotary_rad[1]).abs() - PI).abs() < 1e-6);
        for s in two {
            assert!(far(k.axis(&s.rotary_rad), axis) < 2e-9);
        }
    }
}

#[test]
fn travel_turns_and_the_preferred_sign() {
    let mut declared = machines().remove(0).1;
    declared.joints[0].travel_rad = Some([-0.5, 2.]);
    declared.joints[1].travel_rad = None;
    declared.joints[1].wraps = true;
    let k = declared.prepare().unwrap();
    let axis = k.axis(&[1., 0.7]);
    // A = -1 is outside its travel, so only A = 1 is left; C takes the turns nearest where it stands.
    let from = [0., 0.7 + 3. * TAU + 0.1];
    let all = k.reach_axis(axis, from).unwrap();
    assert!(all.iter().all(|s| (s.rotary_rad[0] - 1.).abs() < 1e-9), "{all:?}");
    assert!((all[0].rotary_rad[1] - (0.7 + 3. * TAU)).abs() < 1e-9, "{all:?}");
    assert_eq!(all.len(), 2);
    // A tilt neither sign of A allows is refused with both reasons.
    let steep = k.axis(&[2.5, 0.]);
    assert!(k.reach_axis(steep, from).unwrap().is_empty());
    let why = k.unreachable(steep);
    assert!(why.contains("A would be at 143.239°") && why.contains("travel -28.648°"), "{why}");
    // Both signs allowed: the declared preference decides, whatever is nearer.
    declared.joints[0].travel_rad = Some([-2., 2.]);
    for positive in [true, false] {
        declared.prefer = Some(Preference {
            word: "A".into(),
            positive,
        });
        let k = declared.prepare().unwrap();
        for near in [[1., 0.], [-1., 0.]] {
            let first = k.reach_axis(axis, near).unwrap()[0];
            assert_eq!(first.rotary_rad[0] > 0., positive, "{first:?}");
        }
    }
}

#[test]
fn a_block_of_linear_joints_stays_inside_its_bounds() {
    let mut n = Numbers(99);
    let mut tight: f64 = 0.;
    for (name, declared) in machines() {
        let k = declared.prepare().unwrap();
        for case in 0..60 {
            let from = n.joints(3.);
            let (step, slide) = ([0.02, 0.2, 0.6][case % 3], [0., 5., 60.][case / 20]);
            let to = Joints {
                linear_mm: from.linear_mm.map(|v| v + slide * n.next()),
                rotary_rad: from.rotary_rad.map(|v| v + step * n.next()),
            };
            let bound = k.block_bounds(&from, &to, TOOL);
            let at = |s: f64| {
                chain(
                    &declared,
                    &Joints {
                        linear_mm: std::array::from_fn(|i| {
                            from.linear_mm[i] + s * (to.linear_mm[i] - from.linear_mm[i])
                        }),
                        rotary_rad: std::array::from_fn(|i| {
                            from.rotary_rad[i] + s * (to.rotary_rad[i] - from.rotary_rad[i])
                        }),
                    },
                )
            };
            let (a, b) = (at(0.), at(1.));
            let arc = angle_between(a.1, b.1);
            for i in 0..=100 {
                let s = f64::from(i) / 100.;
                let (tip, axis) = at(s);
                let straight: Vec3 = std::array::from_fn(|i| a.0[i] + s * (b.0[i] - a.0[i]));
                let off = far(tip, straight);
                assert!(off <= bound.tip_mm, "{name}: {off} > {}", bound.tip_mm);
                tight = tight.max(off / bound.tip_mm);
                if arc > 1e-6 {
                    let great: Vec3 = std::array::from_fn(|i| {
                        (((1. - s) * arc).sin() * a.1[i] + (s * arc).sin() * b.1[i]) / arc.sin()
                    });
                    let off = angle_between(axis, great);
                    assert!(off <= bound.axis_rad + 1e-9, "{name}: {off} {}", bound.axis_rad);
                }
            }
        }
    }
    // The bound is one that is met, not merely safe.
    assert!(tight > 0.9, "{tight}");
}

fn motion(curve: Curve, axis: AxisLaw) -> Motion {
    Motion {
        id: 1,
        operation: "op".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve,
        feed_mm_min: Some(500.),
        axis,
    }
}
fn dense(k: Option<&PreparedKinematics>, m: &Motion, frame: &WorkFrame) {
    let p = PoseMove::of(m, frame, 1e-6, k.map(|k| (k, TOOL))).unwrap();
    for (from, to) in [(0., 1.), (0., 0.5), (0.5, 1.), (0.37, 0.52)] {
        let piece = p.piece(from, to).unwrap();
        for i in 0..=60 {
            let share = f64::from(i) / 60.;
            let pose = p.pose((from + share * (to - from)).min(1.)).unwrap();
            let chord = |h: f64| -> Vec3 {
                std::array::from_fn(|i| {
                    let (a, b) = (piece.start, piece.end);
                    let (a, b) = (a.tip[i] + h * a.axis[i], b.tip[i] + h * b.axis[i]);
                    a + share * (b - a)
                })
            };
            for h in [0., 10., 80.] {
                let on_axis: Vec3 = std::array::from_fn(|i| pose.tip[i] + h * pose.axis[i]);
                let off = far(on_axis, chord(h));
                assert!(
                    off <= piece.tip_error_mm + h * piece.axis_bow + 1e-9,
                    "{:?} height {h}: {off} > {piece:?}",
                    m.axis
                );
            }
            assert!(angle_between(pose.axis, piece.axis) <= piece.axis_error_rad + 1e-9);
        }
    }
}

#[test]
fn every_law_stays_inside_the_bounds_of_its_pieces() {
    let line = Curve::Line {
        start: [1., 2., 3.],
        end: [21., -8., 5.],
    };
    let (s, c) = 0.8f64.sin_cos();
    let tilted = WorkFrame {
        origin_mm: [5., 6., -7.],
        x: [1., 0., 0.],
        y: [0., c, s],
        z: [0., -s, c],
    };
    dense(None, &motion(line.clone(), AxisLaw::Fixed), &tilted);
    let arc = Curve::Arc {
        start: [10., 0., 1.],
        end: [0., 10., 1.],
        center: [0., 0., 1.],
        plane: Plane::Xy,
        sweep_rad: FRAC_PI_2,
    };
    dense(None, &motion(arc, AxisLaw::Fixed), &tilted);
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let turn = turn_between([0., 0., 1.], [h, 0., h]).unwrap();
    dense(None, &motion(line.clone(), turn), &tilted);
    for (_, declared) in machines() {
        let k = declared.prepare().unwrap();
        let (from_rad, to_rad) = ([0.3, -0.8], [0.7, -0.2]);
        dense(Some(&k), &motion(line.clone(), AxisLaw::TipLine { from_rad, to_rad }), &tilted);
        dense(Some(&k), &motion(line.clone(), AxisLaw::Joints { from_rad, to_rad }), &tilted);
    }
}

#[test]
fn a_joint_move_runs_the_arc_its_table_turns() {
    // One table joint a quarter turn, the linear joints still, the tip 100 mm out: the tip runs a quarter circle.
    // At the middle it is 100 (1 - cos 45) = 29.289 mm off the chord; the bound is (pi/2)^2 100 / 8 = 30.843 mm.
    let declared = Kinematics {
        joints: vec![joint("C", Side::Work, [0., 0., 1.], [0.; 3])],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    };
    let k = declared.prepare().unwrap();
    let from_rad = [0., 0.];
    let to_rad = [FRAC_PI_2, 0.];
    let still = [100., 0., 20. + TOOL];
    let tip = |r| k.forward(&Joints { linear_mm: still, rotary_rad: r }, TOOL).tip;
    let m = motion(
        Curve::Line {
            start: tip(from_rad),
            end: tip(to_rad),
        },
        AxisLaw::Joints { from_rad, to_rad },
    );
    let p = PoseMove::of(&m, &WorkFrame::identity(), 1e-6, Some((&k, TOOL))).unwrap();
    let mid = p.pose(0.5).unwrap().tip;
    // The table turns by +45 about +Z, so in the part the tip has gone 45 degrees the other way.
    let r = 100. * FRAC_PI_4.cos();
    assert!(far(mid, [r, -r, 20.]) < 1e-9, "{mid:?}");
    let piece = p.piece(0., 1.).unwrap();
    assert!((piece.tip_error_mm - 30.8425).abs() < 1e-3, "{piece:?}");
}

#[test]
fn a_path_may_change_solution_only_through_the_pole() {
    let declared = machines().remove(0).1;
    let k = declared.prepare().unwrap();
    let tilt = |a: f64, b: f64| {
        let (s, c) = a.sin_cos();
        [s * b.cos(), s * b.sin(), c]
    };
    assert!(k.passes_singular(tilt(0.2, 1.), tilt(-0.3, 1.)));
    assert!(!k.passes_singular(tilt(0.2, 1.), tilt(0.3, 1.)));
    assert!(!k.passes_singular(tilt(0.2, 1.), tilt(-0.3, 1.001)));
}

#[test]
fn a_move_whose_axis_turns_is_refused_where_only_three_axis_moves_are_read() {
    let line = Curve::Line {
        start: [0.; 3],
        end: [5., 0., 0.],
    };
    let m = motion(line, turn_between([0., 0., 1.], [0., 1., 0.]).unwrap());
    assert!(m.validate_pose_feed(None).is_ok());
    assert!(m.validate_feed(None).unwrap_err().contains("axis turns"));
    let mut tap = m.clone();
    tap.kind = MoveKind::Tap;
    assert!(tap.validate_axis().is_err());
    // A fixed axis is written as it always was.
    let mut plain = m.clone();
    plain.axis = AxisLaw::Fixed;
    let text = serde_json::to_string(&plain).unwrap();
    assert!(!text.contains("axis"), "{text}");
    assert_eq!(serde_json::from_str::<Motion>(&text).unwrap(), plain);
    let text = serde_json::to_string(&m).unwrap();
    assert_eq!(serde_json::from_str::<Motion>(&text).unwrap(), m);
}

#[test]
fn declarations_that_cannot_be_right_are_refused() {
    let base = machines().remove(0).1;
    let refused = |change: &dyn Fn(&mut Kinematics), says: &str| {
        let mut k = base.clone();
        change(&mut k);
        let why = k.prepare().unwrap_err();
        assert!(why.contains(says), "{why}");
    };
    refused(&|k| k.joints[1].axis = [-1., 0., 0.], "parallel");
    refused(&|k| k.joints[1].word = "A".into(), "two rotary joints have the word A");
    refused(&|k| k.joints[0].word = "U".into(), "must be A, B or C");
    refused(&|k| k.joints[0].axis = [1., 1., 0.], "unit vector");
    refused(&|k| k.joints[0].side = Side::Head, "work side first");
    refused(&|k| k.joints[0].travel_rad = None, "needs travel limits");
    refused(&|k| k.joints[0].wraps = true, "not both");
    refused(&|k| k.joints[0].max_rate_rad_s = 0., "max_rate_rad_s");
}

#[test]
fn every_direction_round_the_pole_is_solved() {
    // From 1e-14 rad off the outer joint's axis to 1e-4, all round it, both ways along it: a solution every time.
    // (An angle taken as from·to less its part along the joint lost its digits about 3e-9 off and found none.)
    for (which, ways) in [(0, &[1., -1.][..]), (2, &[1., -1.]), (3, &[1.])] {
        let (name, declared) = machines().remove(which);
        let k = declared.prepare().unwrap();
        for sign in ways {
            for step in 0..140 {
                let tilt = 1e-14 * 10f64.powf(f64::from(step) / 14.);
                for round in 0..24 {
                    let a = f64::from(round) * 0.2618;
                    let axis = [tilt.sin() * a.cos(), tilt.sin() * a.sin(), sign * tilt.cos()];
                    let found = k.solve_axis(axis, [0.4, 0.7]).unwrap();
                    assert!(!found.is_empty(), "{name}: {tilt:e} rad off, {a} round");
                }
            }
        }
    }
}

#[test]
fn an_arc_with_the_joints_held_runs_along_their_axis() {
    let declared = machines().remove(0).1;
    let k = declared.prepare().unwrap();
    // A half circle of 5 round the origin: half way it is at (0, 5, 0).
    let arc = Curve::Arc {
        start: [5., 0., 0.],
        end: [-5., 0., 0.],
        center: [0.; 3],
        plane: Plane::Xy,
        sweep_rad: PI,
    };
    let held = [0.2, 0.3];
    let law = |to_rad| AxisLaw::Joints {
        from_rad: held,
        to_rad,
    };
    let m = motion(arc.clone(), law(held));
    let p = PoseMove::of(&m, &WorkFrame::identity(), 1e-6, Some((&k, TOOL))).unwrap();
    for (s, tip) in [(0., [5., 0., 0.]), (0.5, [0., 5., 0.]), (1., [-5., 0., 0.])] {
        let at = p.pose(s).unwrap();
        assert!(far(at.tip, tip) < 1e-9, "{at:?}");
        assert!(far(at.axis, k.axis(&held)) < 1e-12, "{at:?}");
    }
    assert!(p.fixed_axis());
    // It does not stand along +Z, so nothing may take it for an upright one.
    assert!(p.upright().is_none());
    // The machine says where the axis is; and joints that turn run a line.
    assert!(PoseMove::of(&m, &WorkFrame::identity(), 1e-6, None).is_err());
    let turning = motion(arc, law([0.2, 0.4]));
    assert!(turning.validate_axis().unwrap_err().contains("straight tip line"));
}
