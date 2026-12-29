//! Machine bodies on rotary joints (#3): the angle of first contact worked
//! by hand, dense sampling of random machines with a map written here, and
//! decoded programs in tilted setups. Declarations are synthetic.
use camlib::{
    dexel::{DexelModel, DexelStock, DexelStockSpec},
    kinematics::{Joints, Kinematics, RotaryJoint, Side},
    machine::*,
    motion::*,
    post::{AxisMove, Checked, Line, RotaryWay},
    stream::StreamManifest,
    tool::{PreparedAssembly, ToolAssembly},
    verification::Status,
};
use serde_json::{Value, json};
use std::f64::consts::{FRAC_PI_2, PI};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

fn cube(lo: Vec3, hi: Vec3) -> Solid {
    Solid::Box {
        min_mm: lo,
        max_mm: hi,
    }
}
fn body(id: &str, component: &str, mount: Mount, solid: Solid) -> Body {
    Body {
        id: id.into(),
        component: component.into(),
        mount,
        solids: vec![solid],
        indexed_solids: Default::default(),
    }
}
fn contact(a: &str, b: &str) -> AllowedContact {
    AllowedContact {
        bodies: [a.into(), b.into()],
        reason: "synthetic: joined by construction".into(),
        min_contact_mm2: None,
    }
}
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
fn kinematics(joints: Vec<RotaryJoint>) -> Kinematics {
    Kinematics {
        joints,
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    }
}
/// A 2 mm end mill in a holder, 25 mm from gauge to tip.
fn assembly() -> ToolAssembly {
    serde_json::from_value(json!({
        "id": "t1",
        "cutter": {"id": "c1", "name": "synthetic", "shape": {"kind": "flat"},
            "diameter_mm": 2, "cutting_length_mm": 4, "overall_length_mm": 20,
            "shank_diameter_mm": 1, "flutes": 2, "center_cutting": true,
            "material": "carbide", "neck": null},
        "stickout_mm": 9, "gauge_length_mm": 25,
        "holders": [{"z_min_mm": 9, "z_max_mm": 25, "radius_min_mm": 2, "radius_max_mm": 3}]
    }))
    .unwrap()
}
fn tool() -> PreparedAssembly {
    assembly().prepare().unwrap()
}
/// A mill whose linear axes all move the head, with the given bodies. A body
/// called `head` holds the tool.
fn model(kinematics: Option<Kinematics>, bodies: Vec<Body>) -> Model {
    let holds = bodies.iter().any(|b| b.id == "head");
    Model {
        version: 1,
        units: "mm".into(),
        id: "synthetic-rotary".into(),
        revision: "1".into(),
        process: Process::Milling,
        axes: std::array::from_fn(|_| Axis {
            drive: Drive::Head,
            min_mm: -200.,
            max_mm: 200.,
        }),
        work_offset: 1,
        work_to_machine: WorkFrame::identity(),
        work_error_min_mm: [0.; 3],
        work_error_max_mm: [0.; 3],
        initial_axes_mm: [0., 0., 60.],
        initial_tool: Some("t1".into()),
        rapid_mode: RapidMode::Linear,
        controller_reference: "synthetic controller, exact stop".into(),
        tools: vec![ToolCalibration {
            tool: "t1".into(),
            length_register: 1,
            body_solids: vec![],
            gauge_offset_min_mm: [0., 0., 25.],
            gauge_offset_max_mm: [0., 0., 25.],
        }],
        bodies,
        absent_components: ["column", "table", "enclosure"]
            .map(|c| (c.to_string(), "synthetic stand".to_string()))
            .into(),
        allowed_contacts: holds
            .then(|| contact("head", "@tool"))
            .into_iter()
            .collect(),
        tool_change_routes: [(
            "t1".into(),
            ToolRoute {
                reference: "synthetic complete indexing envelope".into(),
                before_index_mm: vec![],
                index_envelopes: vec![cube([-4., -4., -26.], [4., 4., 1.])],
                replaces: vec!["@tool".into()],
                after_index_mm: vec![],
            },
        )]
        .into(),
        program_end_route_mm: vec![],
        options: Options {
            tolerance_mm: 1e-5,
            spatial_resolution_mm: 0.01,
            max_axis_tests: 5_000_000,
            max_findings: 128,
            stock_contact: Default::default(),
        },
        kinematics,
        initial_rotary_rad: None,
    }
}
fn head() -> Body {
    let solid = cube([-1., -1., 0.], [1., 1., 10.]);
    body("head", "spindle_head", Mount::Head, solid)
}
fn at(linear_mm: Vec3, rotary_rad: [f64; 2]) -> Joints {
    Joints {
        linear_mm,
        rotary_rad,
    }
}
fn turn(m: &Model, from: Joints, to: Joints, stock: Option<&DexelStock>) -> JointMoveReport {
    m.check_joint_move(&from, &to, 25., &tool(), stock, false, &NEVER)
        .unwrap()
}
fn clear(r: &JointMoveReport) -> bool {
    r.contact.is_none() && r.uncertain.is_none()
}
fn names(r: &JointMoveReport) -> [String; 2] {
    let c = r.contact.as_ref().unwrap_or_else(|| panic!("{r:?}"));
    let mut n = [c.first.clone(), c.second.clone()];
    n.sort();
    n
}

#[test]
fn a_box_on_a_turning_table_meets_a_post_at_the_angle_worked_by_hand() {
    // The box is X20..40 Y-5..5 on a table turning about Z. The post's near
    // corner is (5, 35). In the turned box's own coordinates that corner is
    // at Y = 35 cos(a) - 5 sin(a), and the box's side is Y = 5:
    //   35 cos(a) - 5 sin(a) = 5  at  cos(a) = 7/25, sin(a) = 24/25
    // (9.8 - 4.8), so a = atan(24/7) = 73.7398 degrees. There X = 35 cos... =
    // 5 (7/25) + 35 (24/25) = 35, which is on the box. The box's outer corner
    // (40, 5), at radius sqrt(1625) = 40.311, would reach the post's side
    // X = 5 only at acos(5/40.311) - atan(5/40) = 75.7 degrees.
    let first = (24f64 / 7.).atan();
    let arm = cube([20., -5., 0.], [40., 5., 10.]);
    // Both ways round, by the sign of the angle and by the declared axis.
    for (axis, sign, post_y) in [(1., 1., 35.), (-1., -1., 35.), (1., -1., -45.)] {
        let m = model(
            Some(kinematics(vec![joint(
                "C",
                Side::Work,
                [0., 0., axis],
                [0.; 3],
            )])),
            vec![
                head(),
                body("arm", "auxiliary", Mount::Rotary { joint: 0 }, arm.clone()),
                body(
                    "post",
                    "fixture",
                    Mount::Fixed,
                    cube([-5., post_y, 2.], [5., post_y + 10., 8.]),
                ),
            ],
        );
        let high = [0., 0., 150.];
        let to = |a: f64| turn(&m, at(high, [0.; 2]), at(high, [sign * a, 0.]), None);
        // 0.2 degrees short is a gap of 35 sin(0.2 degrees) = 0.12 mm.
        let below = to(first - 0.2f64.to_radians());
        assert!(clear(&below), "{below:?}");
        for end in [first + 0.2f64.to_radians(), FRAC_PI_2, 1.4 * PI] {
            let hit = to(end);
            assert_eq!(names(&hit), ["arm", "post"]);
            let c = hit.contact.unwrap();
            let angle = c.rotary_rad[0] * sign;
            assert!(angle >= first && angle < first + 0.002, "{angle} {first}");
            assert!((c.at - angle / end).abs() < 1e-12);
            assert!(hit.uncertain.is_none());
        }
        // And back again from there.
        let back = turn(
            &m,
            at(high, [sign * (first - 0.2f64.to_radians()), 0.]),
            at(high, [0.; 2]),
            None,
        );
        assert!(clear(&back), "{back:?}");
    }
}

fn stock() -> DexelStock {
    DexelStock::new(DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [-20., -20., 0.],
        max_mm: [20., 20., 20.],
        cell_size_mm: 2.,
        max_rays: 10_000,
        max_intervals: 100_000,
            blank: None,
    })
    .unwrap()
}
#[test]
fn an_index_move_into_a_fixture_or_the_stock_is_refused_and_one_past_it_is_not() {
    // A trunnion with its axis along -X through the part's origin: a point
    // (y, z) of the part goes to y cos(a) + z sin(a). The block's top edge is
    // (20, 20), at radius 28.284 and 45 degrees, so it reaches the post's
    // face Y = 25 at 45 - acos(25 / 28.284) = 17.1145 degrees.
    // The clamp's top edge (20, 30) is at radius sqrt(1300) = 36.056 and
    // atan(30/20) = 56.310 degrees; it reaches Y = 29 at
    // 56.310 - acos(29 / 36.056) = 19.854 degrees.
    let block = FRAC_PI_2 / 2. - (25. / 800f64.sqrt()).acos();
    let clamp = 1.5f64.atan() - (29. / 1300f64.sqrt()).acos();
    let build = |post_y: f64, clamped: bool, table: bool| {
        // On a machine whose table moves in Y, Y -10 brings the work to +10.
        let shift = if table { 10. } else { 0. };
        let mut bodies = vec![
            head(),
            body(
                "post",
                "fixture",
                Mount::Fixed,
                cube([-5., post_y + shift, 0.], [5., post_y + shift + 5., 40.]),
            ),
        ];
        if clamped {
            bodies.push(body(
                "clamp",
                "fixture",
                Mount::Workpiece,
                cube([-5., 10., 20.], [5., 20., 30.]),
            ));
        }
        let k = kinematics(vec![joint("A", Side::Work, [-1., 0., 0.], [0.; 3])]);
        let mut m = model(Some(k), bodies);
        if clamped {
            m.allowed_contacts.push(contact("clamp", "@stock"));
        }
        if table {
            m.axes[1].drive = Drive::Table;
        }
        let q = [0., -shift, 150.];
        move |to: f64| turn(&m, at(q, [0.; 2]), at(q, [to, 0.]), Some(&stock()))
    };
    for table in [false, true] {
        let hit = build(25., false, table)(FRAC_PI_2);
        assert_eq!(names(&hit), ["@stock", "post"]);
        let angle = hit.contact.unwrap().rotary_rad[0];
        assert!(angle >= block && angle < block + 0.002, "{angle} {block}");
        // The same move past a post 0.716 mm beyond the edge's circle.
        let past = build(29., false, table)(FRAC_PI_2);
        assert!(clear(&past), "{past:?}");
        // With the clamp on, that same move is refused, naming the clamp.
        let hit = build(29., true, table)(FRAC_PI_2);
        assert_eq!(names(&hit), ["clamp", "post"]);
        let angle = hit.contact.unwrap().rotary_rad[0];
        assert!(angle >= clamp && angle < clamp + 0.002, "{angle} {clamp}");
        assert!(clear(&build(29., true, table)(19f64.to_radians())));
    }
}

#[test]
fn a_head_that_swings_lowers_its_corner_into_the_table() {
    // The spindle is 80 wide and hangs from Z200 to Z100 on a joint along Y
    // at Z200. Its lower corners are at radius sqrt(100^2 + 40^2) = 107.703,
    // atan(40/100) = 21.801 degrees from straight down, so one of them goes
    // as low as Z 200 - 107.703 = 92.297. A table top at Z95 is reached when
    // that corner is acos(105 / 107.703) = 12.865 degrees from straight
    // down: after 8.936 degrees.
    let first = 0.4f64.atan() - (105. / 11600f64.sqrt()).acos();
    for sign in [1., -1.] {
        let run = |top: f64, to: f64| {
            let mut k = kinematics(vec![joint("B", Side::Head, [0., 1., 0.], [0., 0., 200.])]);
            k.gauge_mm = [0., 0., 130.];
            let mut m = model(
                Some(k),
                vec![
                    body(
                        "spindle",
                        "spindle_head",
                        Mount::Rotary { joint: 0 },
                        cube([-40., -20., 100.], [40., 20., 200.]),
                    ),
                    body(
                        "bed",
                        "fixture",
                        Mount::Table,
                        cube([-150., -100., 60.], [150., 100., top]),
                    ),
                ],
            );
            m.allowed_contacts = vec![contact("spindle", "@tool")];
            turn(&m, at([0.; 3], [0.; 2]), at([0.; 3], [sign * to, 0.]), None)
        };
        let half = 30f64.to_radians();
        let hit = run(95., half);
        assert_eq!(names(&hit), ["bed", "spindle"]);
        let angle = hit.contact.unwrap().rotary_rad[0] * sign;
        assert!(angle >= first && angle < first + 0.002, "{angle} {first}");
        assert!(clear(&run(95., first - 0.002)));
        assert!(clear(&run(92., half)));
    }
}

#[test]
fn axes_that_do_not_arrive_together_meet_what_a_coordinated_turn_passes() {
    // The table brings an arm round to +Y while the head swings a probe that
    // hangs there out of its way. Together, the probe's end is at
    // Z = 40 - 39 cos(45) = 12.4 half way, over the 4 mm arm, before the arm
    // is near it; if the table turns first, the arm runs into the probe.
    let mut k = kinematics(vec![
        joint("C", Side::Work, [0., 0., 1.], [0.; 3]),
        joint("A", Side::Head, [1., 0., 0.], [0., 25., 40.]),
    ]);
    k.gauge_mm = [300., 0., 300.];
    let m = model(
        Some(k),
        vec![
            body(
                "head",
                "spindle_head",
                Mount::Fixed,
                cube([200., 0., 0.], [210., 10., 10.]),
            ),
            body(
                "arm",
                "auxiliary",
                Mount::Rotary { joint: 0 },
                cube([0., -2., 0.], [30., 2., 4.]),
            ),
            body(
                "probe",
                "auxiliary",
                Mount::Rotary { joint: 1 },
                cube([-1., 24., 1.], [1., 26., 40.]),
            ),
        ],
    );
    let (from, to) = (at([0.; 3], [0.; 2]), at([0.; 3], [FRAC_PI_2; 2]));
    let run = |independent| {
        m.check_joint_move(&from, &to, 25., &tool(), None, independent, &NEVER)
            .unwrap()
    };
    let together = run(false);
    assert!(clear(&together), "{together:?}");
    let apart = run(true);
    assert_eq!(names(&apart), ["arm", "probe"]);
    // Only an arm that is nearly round (its side, 2 mm off its middle, at the
    // probe's corner (1, 24): 87.6 - 4.8 = 82.8 degrees) and a probe that has
    // hardly moved (its end under Z4: 40 - 39 cos(a), within 22.7 degrees,
    // its edge a little more) can meet.
    let [c, a] = apart.contact.unwrap().rotary_rad;
    assert!(c > 1.4 && a < 0.45, "{c} {a}");
    // One joint alone passes every angle whatever the control does.
    let only = |independent| {
        let to = at([0.; 3], [FRAC_PI_2, 0.]);
        m.check_joint_move(&from, &to, 25., &tool(), None, independent, &NEVER)
            .unwrap()
    };
    assert_eq!(only(true), only(false));
    assert_eq!(names(&only(false)), ["arm", "probe"]);
}

/// SplitMix64: the same machines on every platform.
struct Random(u64);
impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, r: f64) -> f64 {
        r * (2. * self.unit() - 1.)
    }
    fn point(&mut self, r: f64) -> Vec3 {
        std::array::from_fn(|_| self.within(r))
    }
    fn direction(&mut self) -> Vec3 {
        loop {
            let v = self.point(1.);
            let n = dot(v, v).sqrt();
            if n > 0.2 && n <= 1. {
                return v.map(|c| c / n);
            }
        }
    }
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
/// The turn about an axis through a point, its matrix written out.
fn spin(u: Vec3, p: Vec3, angle: f64, x: Vec3) -> Vec3 {
    let (s, c) = angle.sin_cos();
    let v = 1. - c;
    let [a, b, d] = u;
    let m = [
        [a * a * v + c, a * b * v - d * s, a * d * v + b * s],
        [b * a * v + d * s, b * b * v + c, b * d * v - a * s],
        [d * a * v - b * s, d * b * v + a * s, d * d * v + c],
    ];
    let r = sub(x, p);
    std::array::from_fn(|i| p[i] + dot(m[i], r))
}
/// A convex solid as its corners, edges and outward faces.
#[derive(Clone)]
struct Hull {
    corners: Vec<Vec3>,
    edges: Vec<[usize; 2]>,
    faces: Vec<[usize; 3]>,
}
fn random_solid(rng: &mut Random) -> (Solid, Hull) {
    let centre = rng.point(22.);
    if rng.unit() < 0.5 {
        let half: Vec3 = std::array::from_fn(|_| 3. + 6. * rng.unit());
        let lo: Vec3 = std::array::from_fn(|k| centre[k] - half[k]);
        let hi: Vec3 = std::array::from_fn(|k| centre[k] + half[k]);
        let corners = (0..8usize)
            .map(|i| std::array::from_fn(|k| if (i >> k) & 1 == 0 { lo[k] } else { hi[k] }))
            .collect();
        let mut edges = vec![];
        for i in 0..8usize {
            for k in 0..3 {
                if (i >> k) & 1 == 0 {
                    edges.push([i, i | (1 << k)]);
                }
            }
        }
        // Three corners of each face, counterclockwise from outside.
        let faces = vec![
            [0, 2, 3],
            [4, 5, 7],
            [0, 1, 5],
            [2, 6, 7],
            [0, 4, 6],
            [1, 3, 7],
        ];
        let hull = Hull {
            corners,
            edges,
            faces,
        };
        return (cube(lo, hi), hull);
    }
    loop {
        let mut v: Vec<Vec3> = (0..4)
            .map(|_| {
                let d = rng.point(10.);
                std::array::from_fn(|k| centre[k] + d[k])
            })
            .collect();
        let volume = |v: &[Vec3]| dot(cross(sub(v[1], v[0]), sub(v[2], v[0])), sub(v[3], v[0]));
        if volume(&v).abs() < 300. {
            continue;
        }
        if volume(&v) < 0. {
            v.swap(0, 1);
        }
        let faces = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        let hull = Hull {
            corners: v.clone(),
            edges: vec![[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]],
            faces: faces.clone(),
        };
        let solid = Solid::ConvexMesh {
            vertices_mm: v,
            triangles: faces,
        };
        return (solid, hull);
    }
}
/// Whether an edge of `a` enters `b`: with the same the other way round, all
/// the ways two convex solids can overlap.
fn enters(a: &Hull, b: &Hull) -> bool {
    a.edges.iter().any(|&[i, j]| {
        let (p, d) = (a.corners[i], sub(a.corners[j], a.corners[i]));
        let (mut from, mut to) = (0f64, 1f64);
        for f in &b.faces {
            let [x, y, z] = f.map(|k| b.corners[k]);
            let n = cross(sub(y, x), sub(z, x));
            let (gap, rate) = (dot(n, sub(p, x)), dot(n, d));
            if rate == 0. {
                if gap > 0. {
                    return false;
                }
            } else if rate > 0. {
                to = to.min(-gap / rate);
            } else {
                from = from.max(-gap / rate);
            }
        }
        from <= to
    })
}
/// A random machine with two rotary joints and three bodies: one on each
/// joint and one on the head's slides.
struct Trial {
    model: Model,
    joints: [RotaryJoint; 2],
    hulls: [Hull; 3],
}
impl Trial {
    fn new(rng: &mut Random) -> Self {
        let sides = [
            [Side::Work, Side::Work],
            [Side::Work, Side::Head],
            [Side::Head, Side::Head],
        ][(rng.unit() * 3.) as usize];
        let (u, w) = loop {
            let (u, w) = (rng.direction(), rng.direction());
            if dot(cross(u, w), cross(u, w)) > 0.1 {
                break (u, w);
            }
        };
        let joints = [
            joint("A", sides[0], u, rng.point(20.)),
            joint("C", sides[1], w, rng.point(20.)),
        ];
        let made = [(); 3].map(|()| random_solid(rng));
        let [a, b, h] = made;
        let mut m = model(
            Some(kinematics(joints.to_vec())),
            vec![
                body("a", "auxiliary", Mount::Rotary { joint: 0 }, a.0),
                body("b", "auxiliary", Mount::Rotary { joint: 1 }, b.0),
                body("head", "spindle_head", Mount::Head, h.0),
            ],
        );
        // The table moves in Y.
        m.axes[1].drive = Drive::Table;
        m.allowed_contacts = ["a", "b", "head"].map(|id| contact(id, "@tool")).to_vec();
        Self {
            model: m,
            joints,
            hulls: [a.1, b.1, h.1],
        }
    }
    /// The bodies at a pose, by the machine's description alone: the joints
    /// from the body outward to the base, then the slides. The table going
    /// to +Y in the program is the table moving to -Y.
    fn posed(&self, q: Vec3, r: [f64; 2]) -> [Hull; 3] {
        let [first, second] = &self.joints;
        let by = |j: &RotaryJoint, angle: f64, p: Vec3| spin(j.axis, j.point_mm, angle, p);
        std::array::from_fn(|i| {
            let mut hull = self.hulls[i].clone();
            for p in &mut hull.corners {
                let side = match i {
                    0 => {
                        *p = by(first, r[0], *p);
                        first.side
                    }
                    1 => {
                        *p = by(second, r[1], *p);
                        if first.side == second.side {
                            *p = by(first, r[0], *p);
                        }
                        second.side
                    }
                    _ => Side::Head,
                };
                match side {
                    Side::Work => p[1] -= q[1],
                    Side::Head => {
                        p[0] += q[0];
                        p[2] += q[2];
                    }
                }
            }
            hull
        })
    }
    /// The first pair that overlaps at a pose.
    fn touching(&self, q: Vec3, r: [f64; 2]) -> Option<[&'static str; 2]> {
        let h = self.posed(q, r);
        [(0, 1, ["a", "b"]), (0, 2, ["a", "head"]), (1, 2, ["b", "head"])]
            .into_iter()
            .find(|&(i, j, _)| enters(&h[i], &h[j]) || enters(&h[j], &h[i]))
            .map(|(_, _, names)| names)
    }
    fn run(&self, from: &Joints, to: &Joints, independent: bool) -> JointMoveReport {
        self.model
            .check_joint_move(from, to, 25., &tool(), None, independent, &NEVER)
            .unwrap()
    }
    /// A reported contact is one, at the pose reported.
    fn confirm(&self, q: Vec3, report: &JointMoveReport) {
        if let Some(c) = &report.contact {
            let h = self.posed(q, c.rotary_rad);
            let index = |n: &str| ["a", "b", "head"].iter().position(|m| *m == n).unwrap();
            let (i, j) = (index(&c.first), index(&c.second));
            assert!(enters(&h[i], &h[j]) || enters(&h[j], &h[i]), "{c:?}");
        }
    }
}
#[test]
fn random_machines_are_never_clear_where_a_sample_of_the_move_touches() {
    let mut rng = Random(3);
    let (mut hits, mut clears, mut unsure, mut late) = (0, 0, 0, 0);
    for trial in 0..80 {
        let t = Trial::new(&mut rng);
        let [from, to] = [(); 2].map(|()| {
            let q = rng.point(15.);
            at(q, [rng.within(1.3), rng.within(1.3)])
        });
        let report = t.run(&from, &to, false);
        let pose = |s: f64| -> (Vec3, [f64; 2]) {
            let part = |a: f64, b: f64| a + s * (b - a);
            (
                std::array::from_fn(|k| part(from.linear_mm[k], to.linear_mm[k])),
                std::array::from_fn(|k| part(from.rotary_rad[k], to.rotary_rad[k])),
            )
        };
        let seen = (0..=400).map(|i| f64::from(i) / 400.).find(|s| {
            let (q, r) = pose(*s);
            t.touching(q, r).is_some()
        });
        if let Some(s) = seen {
            assert!(!clear(&report), "trial {trial}: touches at {s}");
            hits += 1;
            // The contact reported is the first, but for the depth one needs
            // to be certain, which a long graze reaches late.
            if report.contact.as_ref().is_some_and(|c| c.at > s + 0.01) {
                late += 1;
            }
        } else if clear(&report) {
            clears += 1;
        } else {
            unsure += 1;
        }
        if let Some(c) = &report.contact {
            t.confirm(pose(c.at).0, &report);
        }
    }
    // Both answers occur, and what is not decided is the exception.
    assert!(
        hits > 20 && clears > 30 && unsure < 4 && late < 3,
        "{hits} {clears} {unsure} {late}"
    );
}
#[test]
fn independent_joints_are_never_clear_where_any_pair_of_angles_touches() {
    let mut rng = Random(11);
    let (mut hits, mut clears) = (0, 0);
    for trial in 0..30 {
        let t = Trial::new(&mut rng);
        let q = rng.point(15.);
        let [from, to] = [(); 2].map(|()| at(q, [rng.within(0.8), rng.within(0.8)]));
        let apart = t.run(&from, &to, true);
        let touches = (0..=30).any(|i| {
            (0..=30).any(|j| {
                let [i, j] = [i, j].map(|n| f64::from(n) / 30.);
                let part = |k: usize, s: f64| {
                    from.rotary_rad[k] + s * (to.rotary_rad[k] - from.rotary_rad[k])
                };
                t.touching(q, [part(0, i), part(1, j)]).is_some()
            })
        });
        if touches {
            assert!(!clear(&apart), "trial {trial}");
            hits += 1;
        }
        t.confirm(q, &apart);
        if clear(&apart) {
            // The coordinated turn is one of the paths inside.
            assert!(clear(&t.run(&from, &to, false)), "trial {trial}");
            clears += 1;
        }
    }
    assert!(hits > 4 && clears > 12, "{hits} {clears}");
}

#[test]
fn running_out_of_tests_is_uncertain_and_never_clear() {
    // Eighty small posts well apart: every pair needs at least one test, 82
    // bodies (with the head and the tool) make 3321 pairs, less the head and
    // its tool, and 2200 tests are enough to prepare the model (each post's
    // four faces against its four corners, the two boxes' twelve against
    // their eight: 1816) but not for them.
    let mut bodies = vec![head()];
    for i in 0..80 {
        let x = 50. + 10. * f64::from(i);
        bodies.push(body(
            &format!("post{i}"),
            "fixture",
            Mount::Fixed,
            Solid::ConvexMesh {
                vertices_mm: vec![[x, 0., 0.], [x + 2., 0., 0.], [x, 2., 0.], [x, 0., 2.]],
                triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
            },
        ));
    }
    let mut m = model(None, bodies);
    let (from, to) = (at([0., 0., 60.], [0.; 2]), at([1., 0., 60.], [0.; 2]));
    let full = turn(&m, from, to, None);
    assert!(clear(&full), "{full:?}");
    assert!(full.tests >= 3320, "{}", full.tests);
    m.options.max_axis_tests = 2200;
    let short = turn(&m, from, to, None);
    assert!(short.contact.is_none());
    assert!(short.uncertain.as_ref().unwrap().contains("budget"), "{short:?}");
    assert_eq!(short.tests, 2200);
    // Cancelled is no answer at all, and a joint nobody declared an error.
    let ask = |to: Joints, stop: bool| {
        model(None, vec![head()]).check_joint_move(&from, &to, 25., &tool(), None, false, &|| stop)
    };
    assert!(ask(to, true).is_err());
    assert!(ask(at([0.; 3], [0.1, 0.]), false).is_err());
}

#[test]
fn a_calibration_interval_is_kept_clear_while_the_joints_turn() {
    // The arm of the first test 0.12 mm short of the post: with the work
    // known to 0.1 mm it is clear only if the arm is not the work's (the
    // table itself is where it is declared), and a clamp in its place, which
    // carries that error, is not.
    let stop = (24f64 / 7.).atan() - 0.2f64.to_radians();
    let run = |mount: Mount| {
        let arm = cube([20., -5., 0.], [40., 5., 10.]);
        let mut m = model(
            Some(kinematics(vec![joint(
                "C",
                Side::Work,
                [0., 0., 1.],
                [0.; 3],
            )])),
            vec![
                head(),
                body("arm", "auxiliary", mount, arm),
                body(
                    "post",
                    "fixture",
                    Mount::Fixed,
                    cube([-5., 35., 2.], [5., 45., 8.]),
                ),
            ],
        );
        m.work_error_min_mm = [-0.1; 3];
        m.work_error_max_mm = [0.1; 3];
        let high = [0., 0., 150.];
        turn(&m, at(high, [0.; 2]), at(high, [stop, 0.]), None)
    };
    assert!(clear(&run(Mount::Rotary { joint: 0 })));
    assert!(!clear(&run(Mount::Workpiece)));
}

#[test]
fn a_model_without_rotary_joints_is_written_as_it_was() {
    let plain = model(None, vec![head()]);
    let written = serde_json::to_value(&plain).unwrap();
    assert!(written.get("kinematics").is_none());
    assert!(written.get("initial_rotary_rad").is_none());
    assert_eq!(written["bodies"][0]["mount"], json!("head"));
    // The same model read without the new fields.
    let read: Model = serde_json::from_value(written.clone()).unwrap();
    assert_eq!(serde_json::to_value(&read).unwrap(), written);

    let k = kinematics(vec![joint("A", Side::Work, [-1., 0., 0.], [0.; 3])]);
    let cradle = cube([-9., -9., -20.], [9., 9., -10.]);
    let cradle = body("cradle", "auxiliary", Mount::Rotary { joint: 0 }, cradle);
    let mut rotary = model(Some(k), vec![head(), cradle]);
    rotary.initial_rotary_rad = Some([0.5, 0.]);
    let written = serde_json::to_value(&rotary).unwrap();
    assert_eq!(
        written["bodies"][1]["mount"],
        json!({"rotary": {"joint": 0}})
    );
    let read: Model = serde_json::from_value(written.clone()).unwrap();
    assert_eq!(serde_json::to_value(&read).unwrap(), written);
    rotary.prepare(&NEVER).map(|_| ()).unwrap();

    let refusal = |m: &Model| m.prepare(&NEVER).map(|_| ()).unwrap_err();
    // A joint that is not there, a start outside its travel, a tilted work
    // frame with nothing declared to tilt it.
    let mut wrong = rotary.clone();
    wrong.bodies[1].mount = Mount::Rotary { joint: 1 };
    assert!(refusal(&wrong).contains("cradle is mounted on rotary joint 1"));
    wrong = rotary.clone();
    wrong.initial_rotary_rad = Some([7., 0.]);
    assert!(refusal(&wrong).contains("rotary joint A starts at"));
    wrong = plain;
    wrong.work_to_machine = on_its_side();
    assert!(refusal(&wrong).contains("MachineModel.kinematics"));
}

/// A setup on the part's -Y face: its tool axis is the part's -Y. At
/// A = 90 degrees on a joint along -X, which takes (y, z) to (z, -y), its
/// coordinates are the machine's.
fn on_its_side() -> WorkFrame {
    WorkFrame {
        origin_mm: [0.; 3],
        x: [1., 0., 0.],
        y: [0., 0., 1.],
        z: [0., -1., 0.],
    }
}
/// A trunnion mill with `extra` bodies, standing at `start`.
fn trunnion(start: f64, extra: Vec<Body>) -> Model {
    let k = kinematics(vec![joint("A", Side::Work, [-1., 0., 0.], [0.; 3])]);
    let mut bodies = vec![head()];
    bodies.extend(extra);
    let mut m = model(Some(k), bodies);
    m.initial_rotary_rad = Some([start, 0.]);
    m.options.spatial_resolution_mm = 0.05;
    m
}
fn session(m: &Model, frame: &WorkFrame, start: Vec3) -> Result<Session, String> {
    session_of(m, frame, start, json!(null))
}
/// `dialect`: the letters the program's blocks name the axes by. Without them
/// every block is taken to name them all.
fn session_of(m: &Model, frame: &WorkFrame, start: Vec3, dialect: Value) -> Result<Session, String> {
    let manifest: StreamManifest = serde_json::from_value(json!({
        "version": 1,
        "run": {"id": "rotary-machine", "revision": "1"},
        "stock": {"version": 1, "units": "mm", "min_mm": [100, 100, 0],
            "max_mm": [110, 110, 10], "cell_size_mm": 1, "max_cells": 1000},
        "tools": [assembly()],
        "initial_position_mm": start,
        "sweep": camlib::stock::SweepOptions::default()
    }))
    .unwrap();
    let definition = json!({"machine": {
        "frame": frame, "work_to_machine": m.work_to_machine, "work_offset": 1,
        "kinematics": m.kinematics, "feed_tolerance_mm_min": 0.1, "dialect": dialect,
        "tools": [{"tool": "t1", "length_register": 1}]}});
    Session::new(m.clone(), manifest, &definition, &NEVER)
}
fn line(start: Vec3, end: Vec3, kind: MoveKind, feed: Option<f64>, axis: AxisLaw) -> Event {
    Event::Motion {
        motion: Motion {
            id: 7,
            operation: "move".into(),
            tool: "t1".into(),
            kind,
            curve: Curve::Line { start, end },
            feed_mm_min: feed,
            axis,
        },
    }
}
/// What the machine check found in one move, whether or not the stock replay
/// of this run takes a move whose tool axis turns: a height-field stock is
/// one the replay need not cut that way, and the machine is examined first.
fn found(m: &Model, frame: &WorkFrame, move_: Event) -> Vec<Finding> {
    let start = match &move_ {
        Event::Motion { motion } => motion.curve.start(),
        _ => unreachable!(),
    };
    let mut s = session(m, frame, start).unwrap();
    let _ = s.event(move_, 1, &NEVER);
    let mut r = s.incomplete("read before the end".into());
    r.findings.retain(|f| f.kind != "machine_check_incomplete");
    r.findings
}

#[test]
fn a_program_in_a_tilted_setup_is_checked_where_the_machine_holds_it() {
    let frame = on_its_side();
    // At A = 90 a clamp on the part at Y-69..-61 Z-2..2 is at machine
    // Z61..69 Y-2..2, beside the head, which spans X-1..1 Z60..70 with the
    // tip at Z35. Along X the head's face meets the clamp's, X4, after 3 of
    // 10 mm.
    let solid = cube([4., -69., -2.], [6., -61., 2.]);
    for mount in [Mount::Workpiece, Mount::Rotary { joint: 0 }] {
        let clamp = body("clamp", "fixture", mount, solid.clone());
        let mut m = trunnion(FRAC_PI_2, vec![clamp]);
        // The placement the post states is tilted too, and accepted.
        m.work_to_machine = frame.clone();
        let run = |m: &Model, x: f64| {
            let mut s = session(m, &frame, [0., 0., 35.]).unwrap();
            let end = [x, 0., 35.];
            let rapid = line([0., 0., 35.], end, MoveKind::Rapid, None, AxisLaw::Fixed);
            s.event(rapid, 1, &NEVER).unwrap();
            s.finish(1, &NEVER).unwrap().clone()
        };
        let hit = run(&m, 10.);
        assert_eq!(hit.status, Status::Violation, "{hit:?}");
        let f = &hit.findings[0];
        assert_eq!(f.bodies, ["clamp", "head"]);
        assert_eq!(f.motion_id, Some(7));
        assert!(f.fraction >= 0.3 && f.fraction < 0.32, "{}", f.fraction);
        assert!(f.detail.contains("A 90.000°"), "{}", f.detail);
        let past = run(&m, -10.);
        assert_eq!(past.status, Status::Clear, "{past:?}");
        assert!(past.complete);
        assert!(past.scope[0].contains("rotary joints"), "{:?}", past.scope);
        // Two axes that go on their own: X alone is still one path.
        m.rapid_mode = RapidMode::AxisIndependent;
        assert_eq!(run(&m, 10.).status, Status::Violation);
        assert_eq!(run(&m, -10.).status, Status::Clear);
    }
    // With the machine at A = 0 the program's start is not where the axes
    // are, and where it is the tool does not point along the setup's Z.
    let flat = trunnion(0., vec![]);
    let error = |m: &Model, start: Vec3| session(m, &frame, start).map(|_| ()).unwrap_err();
    assert!(error(&flat, [0., 0., 35.]).contains("initial machine axes"));
    let start = [0., 35., 0.];
    let mut s = session(&flat, &frame, start).unwrap();
    let cut = line(start, [5., 35., 0.], MoveKind::Cut, Some(100.), AxisLaw::Fixed);
    let refused = s.event(cut, 1, &NEVER).unwrap_err();
    assert!(refused.contains("90.0000° away"), "{refused}");
    // The post and the model have to mean the same machine.
    let mut other = flat.clone();
    other.kinematics.as_mut().unwrap().joints[0].point_mm = [0., 0., 1.];
    let definition = json!({"machine": {"frame": frame, "work_to_machine": flat.work_to_machine,
        "work_offset": 1, "kinematics": other.kinematics,
        "tools": [{"tool": "t1", "length_register": 1}]}});
    let manifest = serde_json::from_value(json!({
        "version": 1, "run": {"id": "r", "revision": "1"},
        "stock": {"version": 1, "units": "mm", "min_mm": [100, 100, 0],
            "max_mm": [110, 110, 10], "cell_size_mm": 1, "max_cells": 1000},
        "tools": [assembly()], "initial_position_mm": start,
        "sweep": camlib::stock::SweepOptions::default()}))
    .unwrap();
    let error = Session::new(flat, manifest, &definition, &NEVER)
        .map(|_| ())
        .unwrap_err();
    assert!(error.contains("rotary joint A"), "{error}");
}

#[test]
fn a_posted_index_move_is_checked_over_its_whole_turn() {
    // Setup coordinates as above. The machine holds X0 Y0 Z60 and turns A
    // from 0 to 90: the tip, at the machine's Z35, goes from the setup's
    // (0, 35, 0) to its (0, 0, 35).
    let frame = on_its_side();
    let (start, end) = ([0., 35., 0.], [0., 0., 35.]);
    let index = || {
        let law = AxisLaw::Joints {
            from_rad: [0.; 2],
            to_rad: [FRAC_PI_2, 0.],
        };
        line(start, end, MoveKind::Rapid, None, law)
    };
    let clamp = |lo: Vec3, hi: Vec3| vec![body("clamp", "fixture", Mount::Workpiece, cube(lo, hi))];
    // A clamp at the part's Y-69..-61 Z-2..2 swings up into the head from
    // -Y. A point (y, 2) of its leading face is at machine Y
    // y cos(a) + 2 sin(a), and meets the head's side Y = -1 first at the end
    // y = -61, at Z 61 sin(a) + 2 cos(a) = 61, beside the head:
    //   61 cos(a) - 2 sin(a) = 1:  a = acos(1 / sqrt(3725)) - atan(2 / 61)
    // = 87.183 degrees.
    let first = (1. / 3725f64.sqrt()).acos() - (2f64 / 61.).atan();
    let m = trunnion(0., clamp([-1., -69., -2.], [1., -61., 2.]));
    let hit = found(&m, &frame, index());
    assert_eq!(hit.len(), 1, "{hit:?}");
    assert_eq!(hit[0].status, Status::Violation);
    assert_eq!(hit[0].bodies, ["clamp", "head"]);
    let angle = hit[0].fraction * FRAC_PI_2;
    assert!(angle >= first && angle < first + 0.005, "{angle} {first}");
    // The same move with the clamp on the far side goes down, clear.
    let m = trunnion(0., clamp([-1., 61., -2.], [1., 69., 2.]));
    assert_eq!(found(&m, &frame, index()).len(), 0);
    // Travel: a table that stops at 60 degrees.
    let mut m = trunnion(0., vec![]);
    m.kinematics.as_mut().unwrap().joints[0].travel_rad = Some([-PI / 3., PI / 3.]);
    let short = found(&m, &frame, index());
    assert_eq!(short.len(), 1, "{short:?}");
    assert_eq!(short[0].kind, "machine_travel");
    assert_eq!(short[0].status, Status::Violation);
    assert_eq!(short[0].bodies[0], "axis_a");
    // A move that starts where the machine does not stand is no move of it.
    let mut s = session(&trunnion(0., vec![]), &frame, start).unwrap();
    let law = AxisLaw::Joints {
        from_rad: [0.1, 0.],
        to_rad: [FRAC_PI_2, 0.],
    };
    let jump = line(start, end, MoveKind::Rapid, None, law);
    let error = s.event(jump, 1, &NEVER).unwrap_err();
    assert!(error.contains("stands at A 0.000°"), "{error}");
}

#[test]
fn the_linear_axes_of_a_held_tip_and_the_rotary_rate_are_checked() {
    // The tip stays on the part at (y, z) = (-30, 30), but for 10 mm of X,
    // while A turns 90 degrees: the point rises from machine Z30 to
    // 30 sqrt(2) = 42.4264 at 45 degrees and comes back to Z30. The gauge is
    // 25 above it, so the Z axis peaks at 67.4264 with both ends at 55.
    let plain = WorkFrame::identity();
    let start = [0., -30., 30.];
    let tilt = |feed: f64| {
        let law = AxisLaw::TipLine {
            from_rad: [0.; 2],
            to_rad: [FRAC_PI_2, 0.],
        };
        line(start, [10., -30., 30.], MoveKind::Cut, Some(feed), law)
    };
    let with = |z_max: f64, error: f64| {
        let mut m = trunnion(0., vec![]);
        m.initial_axes_mm = [0., -30., 55.];
        m.axes[2].max_mm = z_max;
        m.work_error_min_mm = [-error; 3];
        m.work_error_max_mm = [error; 3];
        m
    };
    assert_eq!(found(&with(67.43, 0.), &plain, tilt(10.)).len(), 0);
    let over = found(&with(67.42, 0.), &plain, tilt(10.));
    assert_eq!(over.len(), 1, "{over:?}");
    assert_eq!(
        (over[0].kind.as_str(), over[0].status, &*over[0].bodies[0]),
        ("machine_travel", Status::Violation, "axis_z")
    );
    assert!((over[0].fraction - 0.5).abs() < 0.03, "{:?}", over[0]);
    // The peak known only to 0.01 sqrt(3) straddles the first limit.
    let unsure = found(&with(67.43, 0.01), &plain, tilt(10.));
    assert_eq!(unsure.len(), 1, "{unsure:?}");
    assert_eq!(unsure[0].status, Status::Uncertain);
    // The joint turns at most 1 rad/s = 3437.7 degrees a minute. 90 degrees
    // over 10 mm at 381 mm/min is 3429, at 383 mm/min 3447 (3446 at the
    // slowest feed the posted word may stand for).
    let m = with(100., 0.);
    assert_eq!(found(&m, &plain, tilt(381.)).len(), 0);
    let fast = found(&m, &plain, tilt(383.));
    assert_eq!(fast.len(), 1, "{fast:?}");
    assert_eq!(fast[0].kind, "machine_rate");
    assert_eq!(fast[0].status, Status::Violation);
}

#[test]
fn at_rotary_zero_a_rotary_machine_answers_as_the_plain_one() {
    // The same bodies and moves with and without a joint that stands still.
    let clamp = |lo: Vec3, hi: Vec3| body("clamp", "fixture", Mount::Workpiece, cube(lo, hi));
    let start = [0., 0., 35.];
    let straight = |end: Vec3| Curve::Line { start, end };
    let arc = Curve::Arc {
        start,
        end: [10., 0., 35.],
        center: [5., 0., 35.],
        plane: Plane::Xy,
        sweep_rad: -PI,
    };
    let beside = clamp([4., -2., 61.], [6., 2., 69.]);
    let over = clamp([4., 4., 61.], [6., 6., 69.]);
    let corner = clamp([9., -0.5, 35.], [11., 0.5, 40.]);
    let (cut, rapid) = (MoveKind::Cut, MoveKind::Rapid);
    let (linear, own) = (RapidMode::Linear, RapidMode::AxisIndependent);
    for (clamp, curve, kind, mode, expected) in [
        (&beside, straight([10., 0., 35.]), rapid, linear, Status::Violation),
        (&beside, straight([-10., 0., 35.]), rapid, linear, Status::Clear),
        (&over, arc.clone(), cut, linear, Status::Violation),
        (&beside, arc, cut, linear, Status::Clear),
        (&corner, straight([20., 20., 35.]), rapid, linear, Status::Clear),
        (&corner, straight([20., 20., 35.]), rapid, own, Status::Uncertain),
    ] {
        let [plain, rotary] = [false, true].map(|joints| {
            let mut m = trunnion(0., vec![clamp.clone()]);
            m.rapid_mode = mode;
            if !joints {
                m.kinematics = None;
                m.initial_rotary_rad = None;
            }
            let mut s = session(&m, &WorkFrame::identity(), start).unwrap();
            let motion = Motion {
                id: 7,
                operation: "move".into(),
                tool: "t1".into(),
                kind,
                curve: curve.clone(),
                feed_mm_min: (kind == cut).then_some(100.),
                axis: AxisLaw::Fixed,
            };
            s.event(Event::Motion { motion }, 1, &NEVER).unwrap();
            let r = s.finish(1, &NEVER).unwrap().clone();
            assert_eq!(r.status, expected, "{curve:?} {mode:?} {r:?}");
            let mut met: Vec<_> = r.findings.iter().map(|f| f.bodies.clone()).collect();
            met.sort();
            met
        });
        assert_eq!(plain, rotary);
    }
}

#[test]
fn a_program_states_its_own_frame() {
    // As above: a clamp on the part's -Y side stands beside the head at A 90.
    // The posting machine's own frame is the part's; the program says it is
    // written in the tilted setup.
    let frame = on_its_side();
    let clamp = body(
        "clamp",
        "fixture",
        Mount::Workpiece,
        cube([4., -69., -2.], [6., -61., 2.]),
    );
    let m = trunnion(FRAC_PI_2, vec![clamp]);
    let begin = |own: Value| {
        let manifest: StreamManifest = serde_json::from_value(json!({
            "version": 1, "run": {"id": "r", "revision": "1"},
            "stock": {"version": 1, "units": "mm", "min_mm": [100, 100, 0],
                "max_mm": [110, 110, 10], "cell_size_mm": 1, "max_cells": 1000},
            "tools": [assembly()], "initial_position_mm": [0., 0., 35.],
            "sweep": camlib::stock::SweepOptions::default()}))
        .unwrap();
        let definition = json!({"program_frame": own, "machine": {
            "frame": WorkFrame::identity(), "work_to_machine": m.work_to_machine, "work_offset": 1,
            "kinematics": m.kinematics, "tools": [{"tool": "t1", "length_register": 1}]}});
        Session::new(m.clone(), manifest, &definition, &NEVER)
    };
    let mut s = begin(json!(frame)).unwrap();
    let rapid = line(
        [0., 0., 35.],
        [10., 0., 35.],
        MoveKind::Rapid,
        None,
        AxisLaw::Fixed,
    );
    s.event(rapid, 1, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert_eq!(r.status, Status::Violation, "{r:?}");
    assert_eq!(r.findings[0].bodies, ["clamp", "head"]);
    // Without it the start would be somewhere else on the machine.
    let error = begin(json!(null)).map(|_| ()).unwrap_err();
    assert!(error.contains("initial machine axes"), "{error}");
}

/// One posted block and what it was read as.
fn posted(
    number: usize,
    text: &str,
    motion: Option<Motion>,
    effects: Vec<Event>,
    seconds: Option<f64>,
    axis_move: Option<AxisMove>,
) -> (Line, Checked) {
    (
        Line {
            number,
            event_index: Some(number),
            operation: Some("move".into()),
            motion_id: motion.as_ref().map(|m| m.id),
            text: text.into(),
            holds_axes: false,
        },
        Checked {
            event_index: number,
            line_interval: [number, number],
            motion,
            deviation_bound_mm: None,
            control_effects: Some(effects),
            cycle_event_index: None,
            opens_cycle: false,
            seconds,
            axis_move,
            machine_mm: None,
            offset_turns: None,
            rotary_ways: None,
        },
    )
}

#[test]
fn a_fed_turn_with_the_tip_still_is_held_to_its_time() {
    // The tip is on the table's own axis: A turns 90 degrees and nothing
    // else moves. The joint takes 1 rad/s, so pi / 2 = 1.5708 s at least.
    let mut m = trunnion(0., vec![]);
    m.initial_axes_mm = [0., 0., 25.];
    let found = |seconds: Option<f64>| {
        let law = AxisLaw::Joints {
            from_rad: [0.; 2],
            to_rad: [FRAC_PI_2, 0.],
        };
        let Event::Motion { motion } = line([0.; 3], [0.; 3], MoveKind::Cut, Some(100.), law) else {
            unreachable!()
        };
        let (block, check) = posted(1, "G1 A90 F40", Some(motion), vec![], seconds, None);
        let mut s = session(&m, &WorkFrame::identity(), [0.; 3]).unwrap();
        // The height-field stock of this run need not take the move.
        let _ = s.chunk(&[block], &[check], &NEVER);
        let mut r = s.incomplete("read before the end".into());
        r.findings.retain(|f| f.kind != "machine_check_incomplete");
        r.findings
    };
    assert_eq!(found(Some(1.6)).len(), 0);
    assert_eq!(found(Some(FRAC_PI_2)).len(), 0);
    let fast = found(Some(1.5));
    assert_eq!(fast.len(), 1, "{fast:?}");
    assert_eq!((fast[0].kind.as_str(), fast[0].status), ("machine_rate", Status::Violation));
    assert!(fast[0].detail.contains("90.000° in 1.500000 s"), "{}", fast[0].detail);
    // No time, no proof.
    let unknown = found(None);
    assert_eq!(unknown.len(), 1, "{unknown:?}");
    assert_eq!((unknown[0].kind.as_str(), unknown[0].status), ("machine_rate", Status::Uncertain));
    // A time that is none.
    let (block, check) = posted(1, "G1 A90", None, vec![], Some(0.), None);
    let mut s = session(&m, &WorkFrame::identity(), [0.; 3]).unwrap();
    assert!(s.chunk(&[block], &[check], &NEVER).unwrap_err().contains("positive"));
}

#[test]
fn the_first_turn_is_checked_before_there_is_a_tool() {
    // The clamp of the index move above, which swings up beside the head at
    // Z60 and passes 81 under it from Z150.
    let clamp = body(
        "clamp",
        "fixture",
        Mount::Workpiece,
        cube([-1., -69., -2.], [1., -61., 2.]),
    );
    let mut m = trunnion(0., vec![clamp]);
    m.initial_tool = None;
    let frame = on_its_side();
    let start = [0., 0., 125.];
    let go = |linear_mm, rotary_rad| {
        Some(AxisMove {
            linear_mm,
            rotary_rad,
            independent: false,
        })
    };
    let up = || posted(1, "G53 G0 Z150", None, vec![], None, go([None, None, Some(150.)], [None; 2]));
    let turn = |n: usize| {
        let to = go([Some(0.), Some(0.), None], [Some(FRAC_PI_2), None]);
        posted(n, "G0 A90", None, vec![], None, to)
    };
    // Turned where it stands, the clamp meets the head.
    let mut s = session(&m, &frame, start).unwrap();
    let (block, check) = turn(1);
    s.chunk(&[block], &[check], &NEVER).unwrap();
    let r = s.finish(0, &NEVER).unwrap();
    assert_eq!(r.status, Status::Violation, "{r:?}");
    assert_eq!(r.findings[0].bodies, ["clamp", "head"]);

    // Up first: clear, and the machine then stands where the tool change and
    // the first move of the tilted setup start.
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: start,
    };
    let Event::Motion { motion } = line(
        start,
        [10., 0., 125.],
        MoveKind::Rapid,
        None,
        AxisLaw::Fixed,
    ) else {
        unreachable!()
    };
    let (lines, checked): (Vec<_>, Vec<_>) = [
        up(),
        turn(2),
        posted(3, "M6", None, vec![change], None, None),
        posted(4, "G0 X10", Some(motion), vec![], None, None),
    ]
    .into_iter()
    .unzip();
    let mut s = session(&m, &frame, start).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert_eq!(r.status, Status::Clear, "{r:?}");
    assert_eq!((r.complete, r.tool_changes), (true, 1));

    // Past the joint's travel, and past the Z axis's.
    m.kinematics.as_mut().unwrap().joints[0].travel_rad = Some([-1., 1.]);
    let mut s = session(&m, &frame, start).unwrap();
    let (lines, checked): (Vec<_>, Vec<_>) = [
        up(),
        turn(2),
        posted(3, "G53 G0 Z250", None, vec![], None, go([None, None, Some(250.)], [None; 2])),
    ]
    .into_iter()
    .unzip();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let r = s.finish(0, &NEVER).unwrap();
    let beyond: Vec<_> = r.findings.iter().map(|f| f.bodies[0].as_str()).collect();
    assert_eq!(beyond, ["axis_a", "axis_z"], "{r:?}");
    assert!(r.findings.iter().all(|f| f.kind == "machine_travel"));
}

/// A clamp out on the part's -Y side: with the table at A 90 it stands under
/// the head, up to Z69.03, and the head's face is at the spindle's Z.
fn swinging() -> Model {
    let clamp = cube([-1., -69., -2.], [1., -61., 2.]);
    let mut m = trunnion(0., vec![body("clamp", "fixture", Mount::Workpiece, clamp)]);
    let joint = &mut m.kinematics.as_mut().unwrap().joints[0];
    (joint.travel_rad, joint.wraps) = (None, true);
    m
}
fn letters() -> Value {
    json!({"axes": ["X", "Y", "Z"], "parentheses_comments": true,
        "commands": [{"effect": "rapid", "code": "G0"}]})
}
/// A block that turns A alone.
fn a_word(n: usize, degrees: f64, way: Option<RotaryWay>) -> (Line, Checked) {
    let to = AxisMove {
        linear_mm: [None; 3],
        rotary_rad: [Some(degrees.to_radians()), None],
        independent: false,
    };
    let (block, mut check) = posted(n, &format!("G0 A{degrees}"), None, vec![], None, Some(to));
    check.rotary_ways = way.map(|w| [Some(w), None]);
    (block, check)
}
fn t1(n: usize, tip: Vec3) -> (Line, Checked) {
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: tip,
    };
    posted(n, "T1 M6", None, vec![change], None, None)
}
fn to_z(n: usize, z: f64) -> (Line, Checked) {
    let to = AxisMove {
        linear_mm: [None, None, Some(z)],
        rotary_rad: [None; 2],
        independent: false,
    };
    posted(n, &format!("G53 G0 Z{z}"), None, vec![], None, Some(to))
}

/// The program names the table's angle before it has a tool, where the table
/// stands already, and leaves it turned. Run again it turns it back there,
/// the way the control goes, past the clamp or not.
#[test]
fn a_second_run_turns_the_table_back_where_the_program_names_it() {
    let m = swinging();
    let start = |z: f64| [0., 0., z - 25.];
    let run = |z: f64, ends: f64, way: Option<RotaryWay>| {
        let mut m = m.clone();
        m.initial_axes_mm[2] = z;
        let mut s = session_of(&m, &WorkFrame::identity(), start(z), letters()).unwrap();
        let blocks = vec![
            to_z(1, z),
            a_word(2, 0., way),
            t1(3, start(z)),
            told(4, "G0 Z135", start(z), [0., 0., 135.], Some(false), None),
            a_word(5, ends, None),
        ];
        read(&mut s, blocks).unwrap();
        let r = s.finish(1, &NEVER).unwrap().clone();
        assert!(r.complete);
        assert!(
            r.findings.iter().all(|f| f.kind == "second_run"
                && f.route.as_deref() == Some("second_run")
                && f.bodies == ["clamp", "head"]
                && f.detail.contains("as the rotary axes turn back to where the program starts: the run before ends with t1")
                && f.detail.contains("index_position_mm is higher")),
            "{r:?}"
        );
        // Asked of the opening alone, from where the run ends, it is the same.
        let mut s = session_of(&m, &WorkFrame::identity(), start(z), letters()).unwrap();
        read(&mut s, vec![to_z(1, z), a_word(2, 0., way), t1(3, start(z))]).unwrap();
        let met = s
            .opens_again([0., 0., 160.], [ends.to_radians(), 0.], "t1", &NEVER)
            .unwrap();
        assert_eq!(met.len(), r.findings.len(), "{met:?} {r:?}");
        assert!(s.finish(0, &NEVER).is_err(), "it is of no more use");
        r.status
    };
    use RotaryWay::*;
    // The head at Z60 is in the clamp's way at A 90, and at Z150 it is not.
    assert_eq!(run(60., 135., Some(To)), Status::Violation);
    assert_eq!(run(150., 135., Some(To)), Status::Clear);
    // Nothing is said of the way: the angle on its endless scale.
    assert_eq!(run(60., 135., None), Status::Violation);
    // On to 360, or back past 90.
    assert_eq!(run(60., 315., Some(To)), Status::Violation);
    assert_eq!(run(60., 315., Some(Down)), Status::Violation);
    assert_eq!(run(60., 315., Some(Shortest)), Status::Clear);
    assert_eq!(run(60., 315., Some(Up)), Status::Clear);
    // Whole turns on: unwound past the clamp, or nothing to do.
    assert_eq!(run(60., 1080., Some(To)), Status::Violation);
    assert_eq!(run(60., 1080., Some(Shortest)), Status::Clear);
    // Half a turn: one way passes the clamp, and it may be that one.
    assert_eq!(run(60., 180., Some(Shortest)), Status::Uncertain);
    assert_eq!(run(150., 180., Some(Shortest)), Status::Clear);
    // It stands there already.
    assert_eq!(run(60., 0., Some(To)), Status::Clear);
}

/// Named after the first tool's change, which takes the spindle up to Z150.
/// A control that has the tool may skip the change: then the table turns where
/// the run before ended, at Z60.
#[test]
fn a_table_named_after_the_change_turns_back_where_that_leaves_the_spindle() {
    let mut m = swinging();
    m.tool_change_routes.get_mut("t1").unwrap().before_index_mm = vec![[None, None, Some(150.)]];
    m.initial_axes_mm[2] = 150.;
    let (high, low) = ([0., 0., 125.], [0., 0., 35.]);
    let run = |named: bool, way: RotaryWay| {
        let mut s = session_of(&m, &WorkFrame::identity(), high, letters()).unwrap();
        let mut blocks = vec![t1(1, high)];
        if named {
            blocks.push(a_word(2, 0., Some(way)));
        }
        blocks.push(told(3, "G0 Z35", high, low, Some(false), None));
        // By A -90, where the clamp is under the table: A 135 is reached clear.
        blocks.push(a_word(4, -225., None));
        read(&mut s, blocks).unwrap();
        let r = s.finish(1, &NEVER).unwrap().clone();
        assert!(r.findings.iter().all(|f| f.bodies == ["clamp", "head"]), "{r:?}");
        r.status
    };
    assert_eq!(run(true, RotaryWay::To), Status::Clear);
    assert_eq!(run(true, RotaryWay::Shortest), Status::Uncertain);
    // Not named, where it stands is the operator's, and it is not followed.
    assert_eq!(run(false, RotaryWay::Shortest), Status::Clear);
}

/// A posted block that is a move, read in `turns`' kind of mode and naming
/// the machine positions `named`.
fn told(
    n: usize,
    text: &str,
    from: Vec3,
    to: Vec3,
    turns: Option<bool>,
    named: Option<[Option<f64>; 3]>,
) -> (Line, Checked) {
    let Event::Motion { mut motion } = line(from, to, MoveKind::Rapid, None, AxisLaw::Fixed) else {
        unreachable!()
    };
    motion.id = n as u64;
    let (block, mut check) = posted(n, text, Some(motion), vec![], None, None);
    check.offset_turns = turns;
    check.machine_mm = named;
    (block, check)
}
fn read(s: &mut Session, blocks: Vec<(Line, Checked)>) -> Result<(), String> {
    let (lines, checks): (Vec<_>, Vec<_>) = blocks.into_iter().unzip();
    s.chunk(&lines, &checks, &NEVER)
}

#[test]
fn a_work_offset_that_stands_still_is_not_the_turned_part_s_own_error() {
    // The offset is known to 0.1 in Y. The part was measured with it, so with
    // the table at zero both are off alike. At A 180 the part is off the
    // other way: a clamp 0.15 beside the holder (radius 3) is met if the
    // offset still stands where it was, and 0.15 away if the control turned
    // it with the table.
    let status = |angle: f64, turns: Option<bool>, gap: f64| {
        let (near, far) = (3. + gap, 8.);
        let clamp = if angle == 0. {
            cube([-2., near, 48.], [2., far, 52.])
        } else {
            cube([-2., -far, -52.], [2., -near, -48.])
        };
        let mut m = trunnion(angle, vec![body("clamp", "fixture", Mount::Workpiece, clamp)]);
        m.work_error_min_mm = [0., -0.1, 0.];
        m.work_error_max_mm = [0., 0.1, 0.];
        let frame = WorkFrame {
            origin_mm: [0.; 3],
            x: [1., 0., 0.],
            y: [0., angle.cos().round(), 0.],
            z: [0., 0., angle.cos().round()],
        };
        let start = [-20., 0., 35.];
        m.initial_axes_mm = [-20., 0., 60.];
        let mut s = session(&m, &frame, start).unwrap();
        // The first block takes every axis off its declared start.
        let near = [-19., 1., 36.];
        let level = [-19., 0., 35.];
        let end = [20., 0., 35.];
        let blocks = vec![
            told(1, "G0 X-19 Y1 Z36", start, near, turns, None),
            told(2, "G0 X-19 Y0 Z35", near, level, turns, None),
            told(3, "G0 X20 Y0 Z35", level, end, turns, None),
        ];
        read(&mut s, blocks).unwrap();
        let r = s.finish(3, &NEVER).unwrap().clone();
        if r.status != Status::Clear {
            assert!(
                r.findings.iter().all(|f| f.bodies.contains(&"clamp".to_string())),
                "{r:?}"
            );
        }
        r.status
    };
    for turns in [Some(false), Some(true), None] {
        assert_eq!(status(0., turns, 0.15), Status::Clear, "{turns:?}");
        // Twice the error is all there can be.
        assert_eq!(status(PI, turns, 0.21), Status::Clear, "{turns:?}");
    }
    assert_eq!(status(PI, Some(true), 0.15), Status::Clear);
    assert_eq!(status(PI, Some(false), 0.15), Status::Uncertain);
    assert_eq!(status(PI, None, 0.15), Status::Uncertain);
}

#[test]
fn a_machine_position_is_exact_until_a_block_names_the_axis() {
    // Z ends at 60, where a G53 block takes it. The offset is known to 0.02:
    // through it, 60 may be 60.02.
    let mut m = trunnion(0., vec![]);
    m.axes[2].max_mm = 60.;
    m.work_error_min_mm = [-0.02; 3];
    m.work_error_max_mm = [0.02; 3];
    let (high, low) = ([0., 0., 35.], [0., 0., 30.]);
    let run = |named: Option<[Option<f64>; 3]>, last: &str| {
        let letters = json!({"axes": ["X", "Y", "Z"], "parentheses_comments": true});
        let mut s = session_of(&m, &WorkFrame::identity(), high, letters).unwrap();
        let blocks = vec![
            told(1, "G0 Z30", high, low, Some(false), None),
            told(2, "G53 G0 Z60", low, high, Some(false), named),
            told(3, last, high, [10., 0., 35.], Some(false), None),
        ];
        read(&mut s, blocks)?;
        s.finish(3, &NEVER).cloned()
    };
    let named = |z: f64| Some([None, None, Some(z)]);
    let r = run(named(60.), "G0 X10").unwrap();
    assert_eq!(r.status, Status::Clear, "{r:?}");
    // The next block brings it through the offset again.
    let r = run(named(60.), "G0 X10 Z35").unwrap();
    let at: Vec<_> = r.findings.iter().map(|f| (f.kind.as_str(), f.motion_id)).collect();
    assert_eq!((r.status, at), (Status::Uncertain, vec![("machine_travel", Some(3))]));
    // A work position at the limit is as uncertain as it was.
    let r = run(None, "G0 X10").unwrap();
    assert_eq!((r.status, r.findings[0].motion_id), (Status::Uncertain, Some(2)));
    // The block says another place than the move it was read as.
    let error = run(named(59.), "G0 X10").unwrap_err();
    assert!(error.contains("ends with machine Z at 60"), "{error}");
}

#[test]
fn an_offset_along_another_axis_is_not_turned_onto_this_one() {
    // The offset is known to 1 in Y and exactly in Z. At A 90 the part's own
    // error is along Z, and the axes' is where it was: Z may go to its end.
    let run = |turns: Option<bool>| {
        let mut m = trunnion(FRAC_PI_2, vec![]);
        m.axes[2].max_mm = 60.;
        m.work_error_min_mm = [0., -1., 0.];
        m.work_error_max_mm = [0., 1., 0.];
        let (low, high) = ([0., 0., 30.], [0., 0., 35.]);
        m.initial_axes_mm = [0., 0., 55.];
        let mut s = session(&m, &on_its_side(), low).unwrap();
        read(&mut s, vec![told(1, "G0 Z35", low, high, turns, None)]).unwrap();
        s.finish(1, &NEVER).unwrap().status
    };
    assert_eq!(run(Some(false)), Status::Clear);
    assert_eq!(run(Some(true)), Status::Uncertain);
    assert_eq!(run(None), Status::Uncertain);
}

/// What a second run finds of an avoid area `gap` beside the cutter of radius
/// 1 at Y0, on its way level from the end over to the start, which the first
/// run goes round above. The offset is known to 0.1 in Y.
fn level_again(m: &Model, frame: &WorkFrame, blocks: Vec<(Line, Checked)>, gap: f64) -> Status {
    let mut m = m.clone();
    m.work_error_min_mm = [0., -0.1, 0.];
    m.work_error_max_mm = [0., 0.1, 0.];
    m.initial_axes_mm = [-20., 0., 60.];
    let letters = json!({"axes": ["X", "Y", "Z"], "parentheses_comments": true,
        "commands": [{"effect": "rapid", "code": "G0"}]});
    let start = [-20., 0., 35.];
    let mut s = session_of(&m, frame, start, letters).unwrap();
    let area: camlib::limits::AvoidArea = serde_json::from_value(json!({
        "top_z_mm": 40.,
        "region": {"version": 1, "units": "mm", "name": "area", "boundary_error_mm": 0.,
            "components": [{"outer": {"vertices": [
                [-2., 1. + gap, 0.], [2., 1. + gap, 0.], [2., 8., 0.], [-2., 8., 0.]]}}]},
    }))
    .unwrap();
    s.keep_off(vec![area]);
    let moves = blocks.iter().filter(|(_, c)| c.motion.is_some()).count();
    read(&mut s, blocks).unwrap();
    let r = s.finish(moves as u64, &NEVER).unwrap();
    assert!(r.complete);
    assert!(
        r.findings
            .iter()
            .all(|f| f.kind == "second_run" && f.bodies.contains(&"avoid_area_1".into())),
        "{r:?}"
    );
    r.status
}
fn first_change(n: usize) -> (Line, Checked) {
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: [-20., 0., 35.],
    };
    posted(n, "T1 M6", None, vec![change], None, None)
}

/// On a turned table the part is off by the offset's error turned with it.
/// The axes are off by the error as it was measured where the offset stands
/// still, and by the turned one where the control turns the offset: the tool
/// is off the part by twice the error or by nothing (6.4).
#[test]
fn a_second_run_on_a_turned_table_is_off_by_what_the_offset_does() {
    let status = |angle: f64, turns: Option<bool>, gap: f64| {
        let flip = if angle == 0. { 1. } else { -1. };
        let frame = WorkFrame {
            origin_mm: [0.; 3],
            x: [1., 0., 0.],
            y: [0., flip, 0.],
            z: [0., 0., flip],
        };
        let places = [
            [-20., 0., 35.],
            [-19., 0., 35.],
            [-19., 0., 45.],
            [20., 0., 45.],
            [20., 0., 35.],
        ];
        let words = ["G0 X-19 Y0 Z35", "G0 Z45", "G0 X20", "G0 Z35"];
        let moves = words.iter().zip(places.windows(2)).enumerate();
        let blocks = std::iter::once(first_change(1))
            .chain(moves.map(|(k, (text, p))| told(k + 2, text, p[0], p[1], turns, None)))
            .collect();
        level_again(&trunnion(angle, vec![]), &frame, blocks, gap)
    };
    for turns in [Some(false), Some(true), None] {
        // The table at zero: the errors are one and the same.
        assert_eq!(status(0., turns, 0.02), Status::Clear, "{turns:?}");
        // Twice the error is all there can be.
        assert_eq!(status(PI, turns, 0.21), Status::Clear, "{turns:?}");
    }
    assert_eq!(status(PI, Some(true), 0.02), Status::Clear);
    assert_eq!(status(PI, Some(false), 0.19), Status::Uncertain);
    assert_eq!(status(PI, None, 0.19), Status::Uncertain);
}

/// The first run's own change on a table at 90 degrees, with the offset known
/// to 0.05 in Y. The words put the axes at X-19 before it, and the route goes
/// over to X20 and back level. The part's error is turned onto Z. The axes'
/// is still along Y where the control leaves the offset standing: a clamp on
/// the part beside the holder (radius 3) is as near as that. Where the
/// control turns it the axes are off along Z with the part, and a post of the
/// machine under the tool is as near as that.
#[test]
fn a_change_s_route_on_a_turned_table_starts_where_the_words_put_the_axes() {
    let found = |turns: Option<bool>, id: &str, gap: f64| {
        let clamp = if id == "clamp" {
            // Machine Y 3 + gap to 8, Z 48 to 52.
            let solid = cube([-2., -52., 3. + gap], [2., -48., 8.]);
            body("clamp", "fixture", Mount::Workpiece, solid)
        } else {
            let solid = cube([-2., -2., 20.], [2., 2., 35. - gap]);
            body("post", "fixture", Mount::Fixed, solid)
        };
        let mut m = trunnion(FRAC_PI_2, vec![clamp]);
        m.options.spatial_resolution_mm = 0.002;
        (m.work_error_min_mm, m.work_error_max_mm) = ([0., -0.05, 0.], [0., 0.05, 0.]);
        let start = [-20., 0., 35.];
        m.initial_axes_mm = [-20., 0., 60.];
        let route = m.tool_change_routes.get_mut("t1").unwrap();
        route.before_index_mm = vec![[Some(20.), None, None]];
        route.after_index_mm = vec![[Some(-19.), None, None]];
        let there = [-19., 0., 35.];
        let change = Event::ToolChange {
            tool: "t1".into(),
            number: 1,
            length_register: 1,
            position_after_mm: there,
        };
        // The setup's frame is upright on the machine.
        let frame = on_its_side();
        let mut s = session(&m, &frame, start).unwrap();
        let blocks = vec![
            told(1, "G0 X-19 Y0 Z35", start, there, turns, None),
            posted(2, "T1 M6", None, vec![change], None, None),
        ];
        // Without its letters every block is one that names every axis: the
        // change's own is read before it goes.
        read(&mut s, blocks).unwrap();
        let r = s.finish(1, &NEVER).unwrap();
        let on_route = |f: &&Finding| {
            f.route.as_ref().is_some_and(|r| r.starts_with("tool_change"))
        };
        let found: Vec<_> = r.findings.iter().filter(on_route).cloned().collect();
        assert!(found.iter().all(|f| f.bodies.contains(&id.to_string())), "{found:?}");
        !found.is_empty()
    };
    let (stands, turned) = (Some(false), Some(true));
    assert!(found(stands, "clamp", 0.04));
    assert!(!found(stands, "clamp", 0.06));
    assert!(!found(turned, "clamp", 0.01));
    assert!(found(turned, "post", 0.04));
    assert!(!found(turned, "post", 0.06));
    assert!(!found(stands, "post", 0.01));
    // Not known: either.
    assert!(found(None, "clamp", 0.04) && found(None, "post", 0.04));
    assert!(!found(None, "clamp", 0.06) && !found(None, "post", 0.06));
}

/// A move between two turned places of the job ends at work positions: with
/// the table at 180 degrees and the offset known to 0.1, the tool may be 0.2
/// from its place beside a clamp.
#[test]
fn a_joint_move_on_a_turned_table_carries_the_offset_s_error_twice() {
    let beside = |gap: f64| {
        // The holder (radius 3) goes by it at machine Z 48 to 52.
        let clamp = cube([-2., -8., -52.], [2., -3. - gap, -48.]);
        let mut m = trunnion(PI, vec![body("clamp", "fixture", Mount::Workpiece, clamp)]);
        m.work_error_min_mm = [0., -0.1, 0.];
        m.work_error_max_mm = [0., 0.1, 0.];
        let level = |x: f64| at([x, 0., 60.], [PI, 0.]);
        clear(&turn(&m, level(-20.), level(20.), None))
    };
    assert!(!beside(0.15));
    assert!(beside(0.21));
}
