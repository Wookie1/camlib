//! Five-axis finishing and contouring (#6) against spheres, cylinders and
//! saddles worked out from their own equations: the finished surface is
//! read off a cutter written here point by point, over the moves the plan
//! hands out, with none of the planner's geometry.
use camlib::{
    kinematics::{Kinematics, PoseMove, RotaryJoint, Side},
    motion::{AxisLaw, Coolant, Motion, MoveKind, Vec3, WorkFrame},
    multiaxis::{
        contact::Contact,
        contour::MultiaxisContourOperation,
        field::{AxisField, Lean, Placer, TILT_ERROR_DEG},
        finish::{AxisMachine, CutContact, MultiaxisFinishOperation, MultiaxisPlan, Unreachable},
        passes::{ContactCurve, ContactPattern, ContactSeed},
        smooth::{JointLimit, joints},
    },
    pocket::Operation,
    stock::{HeightBounds, Stock, StockSpec},
    surface::{SurfaceMesh, oblique::ObliqueSurface},
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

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
fn step(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn size(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: Vec3) -> Vec3 {
    let n = size(a);
    a.map(|v| v / n)
}
fn degrees_between(a: Vec3, b: Vec3) -> f64 {
    size(cross(a, b)).atan2(dot(a, b)).to_degrees()
}

/// A mesh of `n` by `n` cells over the square `-half..half`, each point
/// placed by `at` (counterclockwise seen from +Z). `error` is how far the
/// facets are from the surface.
fn patch(n: usize, half: f64, error: f64, at: impl Fn(f64, f64) -> Vec3) -> SurfaceMesh {
    let v = |k: usize| -half + 2. * half * k as f64 / n as f64;
    let mut triangles = vec![];
    for i in 0..n {
        for j in 0..n {
            let [a, b, c, d] = [
                at(v(i), v(j)),
                at(v(i + 1), v(j)),
                at(v(i + 1), v(j + 1)),
                at(v(i), v(j + 1)),
            ];
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    mesh(triangles, error)
}
fn mesh(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> SurfaceMesh {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: triangles.into(),
        surface_error_mm,
        source: serde_json::Value::Null,
    }
}
/// A cap of the sphere of radius `r` round the origin, about +Z.
fn cap(r: f64, n: usize, half: f64) -> SurfaceMesh {
    let at = |x: f64, y: f64| unit([x, y, 1.]).map(|v| v * r);
    // A facet is a chord plane: it is deepest where the radius square to it
    // meets it.
    let error = patch(n, half, 0., at)
        .triangles
        .iter()
        .map(|[a, b, c]| r - dot(*a, unit(cross(step(*b, *a, -1.), step(*c, *a, -1.)))))
        .fold(0f64, f64::max);
    patch(n, half, error, at)
}

fn tool(shape: CutterShape, diameter: f64, flute: f64, shank: f64) -> ToolAssembly {
    ToolAssembly {
        id: "tool".into(),
        cutter: Cutter {
            id: "cutter".into(),
            name: String::new(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: flute,
            overall_length_mm: 60.,
            shank_diameter_mm: shank,
            flutes: 2,
            center_cutting: true,
            material: "carbide".into(),
            neck: None,
        },
        stickout_mm: 40.,
        gauge_length_mm: 80.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 80.,
            radius_min_mm: 12.,
            radius_max_mm: 12.,
        }],
    }
}
fn ball() -> ToolAssembly {
    tool(CutterShape::Ball, 6., 12., 6.)
}
fn operation(
    surface: SurfaceMesh,
    pattern: ContactPattern,
    axis: AxisField,
) -> MultiaxisFinishOperation {
    MultiaxisFinishOperation {
        id: "finish".into(),
        tool: "tool".into(),
        surface,
        part: None,
        pattern,
        stepover_mm: None,
        scallop_height_mm: None,
        max_stepover_mm: None,
        axis,
        avoid_tilt_deg: 0.,
        max_deviation_deg: 0.,
        max_turn_deg_mm: None,
        machine: None,
        unreachable: Unreachable::Refuse,
        rest_threshold_mm: None,
        link_within_mm: None,
        one_way: false,
        reverse: false,
        stock_to_leave_mm: 0.,
        path_error_mm: 0.005,
        clearance_mm: 0.5,
        retract_mm: 1.,
        clearance_z_mm: 60.,
        feed_mm_min: 600.,
        plunge_mm_min: 200.,
        tolerance_mm: 1e-5,
        spindle_rpm: 8000.,
        work_offset: 1,
        tool_number: 1,
        length_register: 1,
        coolant: Coolant::Off,
    }
}
fn across_y() -> ContactPattern {
    ContactPattern::Parallel {
        across: [0., 1., 0.],
    }
}
fn lead(lead_deg: f64, tilt_deg: f64) -> AxisField {
    AxisField::Surface { lead_deg, tilt_deg }
}
fn block(min_mm: Vec3, max_mm: Vec3) -> Stock {
    Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm,
        max_mm,
        cell_size_mm: 1.,
        max_cells: 100_000,
    })
    .unwrap()
}

struct Run {
    motions: Vec<Motion>,
    contacts: Vec<CutContact>,
    report: serde_json::Value,
}
const START: Vec3 = [0., 0., 70.];
fn drain(mut plan: MultiaxisPlan, stock: &Stock) -> Run {
    let mut motions: Vec<Motion> = vec![];
    while let Some(m) = plan.next_motion_with_stock(stock, &NEVER).unwrap() {
        m.validate_pose_feed(None).unwrap();
        assert_eq!(m.id, motions.len() as u64 + 1);
        assert_eq!(m.curve.start(), motions.last().map_or(START, |p| p.curve.end()));
        motions.push(m);
    }
    plan.finish_report(&NEVER).unwrap();
    Run {
        motions,
        contacts: plan.contacts().to_vec(),
        report: serde_json::to_value(plan.report()).unwrap(),
    }
}
fn run(op: MultiaxisFinishOperation, tool: &ToolAssembly, stock: &Stock) -> Run {
    drain(
        MultiaxisPlan::prepare_with_stock(op, tool, stock, START, 1, &NEVER).unwrap(),
        stock,
    )
}
fn refusal(op: MultiaxisFinishOperation, tool: &ToolAssembly, stock: &Stock) -> String {
    MultiaxisPlan::prepare_with_stock(op, tool, stock, START, 1, &NEVER)
        .err()
        .expect("the plan should be refused")
}
/// The tool (tip, axis) at `n + 1` places of a move.
fn places(m: &Motion, n: usize) -> Vec<(Vec3, Vec3)> {
    let pose = PoseMove::of(m, &WorkFrame::identity(), 1e-6, None).unwrap();
    (0..=n)
        .map(|k| {
            let p = pose.pose(k as f64 / n as f64).unwrap();
            (p.tip, p.axis)
        })
        .collect()
}
fn cuts(run: &Run) -> impl Iterator<Item = &Motion> {
    run.motions
        .iter()
        .filter(|m| matches!(m.kind, MoveKind::Cut | MoveKind::Link))
}

/// The tool along every cut, at most 0.05 mm apart: between two places a
/// 1 mm corner leaves 0.025^2 / 2 = 0.0003 mm.
fn every_place(run: &Run) -> Vec<(Vec3, Vec3)> {
    cuts(run)
        .flat_map(|m| {
            let length = size(step(m.curve.end(), m.curve.start(), -1.));
            places(m, ((length / 0.05).ceil() as usize).max(4))
        })
        .collect()
}

/// Every move but the cuts, plunges and retracts leaves the block alone,
/// and the run ends upright at the clearance height.
fn assert_travel(run: &Run, tool: &ToolAssembly, stock: &Stock) {
    let (low, high) = (stock.spec().min_mm, stock.spec().max_mm);
    let holder = &tool.holders[0];
    for m in run.motions.iter().filter(|m| m.kind == MoveKind::Rapid) {
        for (tip, axis) in places(m, 8) {
            let across = if axis[0].abs() < 0.8 {
                [1., 0., 0.]
            } else {
                [0., 1., 0.]
            };
            let x = unit(cross(axis, across));
            let y = cross(axis, x);
            for (from, to, r) in [
                (0., tool.stickout_mm, tool.cutter.diameter_mm / 2.),
                (holder.z_min_mm, holder.z_max_mm, holder.radius_min_mm),
            ] {
                for i in 0..=8 {
                    for k in 0..12 {
                        let (s, c) = (k as f64 * std::f64::consts::FRAC_PI_6).sin_cos();
                        let h = from + (to - from) * i as f64 / 8.;
                        let p = step(step(step(tip, axis, h), x, r * c), y, r * s);
                        assert!(
                            !(0..3).all(|k| p[k] > low[k] && p[k] < high[k]),
                            "rapid {} is in the stock at {p:?}",
                            m.id
                        );
                    }
                }
            }
        }
    }
    let last = places(run.motions.last().unwrap(), 1)[1];
    assert!(degrees_between(last.1, [0., 0., 1.]) < 1e-9 && last.0[2] >= 60.);
}

/// How high material is left over `x` along `n`: where the first cutter pose
/// takes the ray from under the surface. `outside(r, h)` is at most the
/// distance of a point from the cutter in its own (radius, height) frame.
fn left_over(
    x: Vec3,
    n: Vec3,
    poses: &[(Vec3, Vec3)],
    outside: impl Fn(f64, f64) -> f64,
) -> f64 {
    const DEEP: f64 = 0.05;
    const HIGH: f64 = 1.;
    let mut least = HIGH;
    for (tip, axis) in poses {
        // Only positions whose cutter can be near.
        if size(step(*tip, x, -1.)) > 40. {
            continue;
        }
        let mut t = -DEEP;
        while t < least {
            let d = step(step(x, n, t), *tip, -1.);
            let h = dot(d, *axis);
            let gap = outside(size(step(d, *axis, -h)), h);
            if gap < 1e-6 {
                least = t;
                break;
            }
            t += gap;
        }
    }
    least
}

#[test]
fn a_sphere_finished_with_fifteen_degrees_of_lead() {
    // Sphere 20, ball 3: every ball centre is 23 from the sphere's centre.
    let (rho, r) = (20., 3.);
    let surface = cap(rho, 36, 0.4);
    let slack = surface.surface_error_mm + 0.005;
    let mut op = operation(surface, across_y(), lead(15., 0.));
    op.stepover_mm = Some(0.8);
    let stock = block([-9., -9., 15.], [9., 9., 20.5]);
    let run = run(op, &ball(), &stock);
    assert_travel(&run, &ball(), &stock);

    let poses = every_place(&run);
    for (tip, axis) in &poses {
        let centre = step(*tip, *axis, r);
        assert!(
            (size(centre) - (rho + r)).abs() <= slack + 1e-9,
            "{} at {centre:?}",
            size(centre)
        );
    }
    // Each move is where its contacts say: the tip is p + R (n - a), raised
    // onto the facets by no more than the mesh's error, and the tool leans
    // 15 degrees from the sphere's own normal, toward the feed.
    assert_eq!(run.contacts.len(), cuts(&run).count());
    let mut checked = 0;
    for (m, c) in cuts(&run).zip(&run.contacts) {
        assert_eq!(m.id, c.motion);
        for ((tip, axis), at) in places(m, 1).into_iter().zip([c.from, c.to]) {
            let exact = unit(at.point);
            let set = step(step(at.point, at.normal, r), axis, -r);
            assert!(size(step(tip, set, -1.)) <= slack + 1e-9);
            // Away from the cap's rim, where the mesh has facets on one
            // side only.
            if at.point[0].abs() < 6. && at.point[1].abs() < 6. {
                assert!(degrees_between(at.normal, exact) < 0.2);
                assert!((degrees_between(axis, exact) - 15.).abs() < 0.4);
                assert!((dot(axis, at.feed) - 15f64.to_radians().sin()).abs() < 1e-3);
                checked += 1;
            }
        }
    }
    assert!(checked > 50);

    // Scallops in the plane x = 0, where the rows (planes of constant y)
    // cross at right angles: the rows' places are read from the cut, the
    // height between two of them is the exact one of 8.3.
    let mut rows: Vec<f64> = run.contacts.iter().map(|c| c.from.point[1]).collect();
    rows.sort_by(f64::total_cmp);
    rows.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    assert!(rows.len() > 15, "{}", rows.len());
    let angle = |y: f64| (y / rho).asin();
    let ball_gap = |radius: f64, h: f64| radius.hypot(h - r) - r;
    // The rows' places are read to a hundredth, and the places tried along
    // them leave a little themselves.
    let slack = slack + 0.001;
    for w in rows.windows(2).filter(|w| w[0].abs() < 6. && w[1].abs() < 6.) {
        let psi = angle(w[1]) - angle(w[0]);
        assert!(psi * rho <= 0.8 * 1.01, "{}", psi * rho);
        let exact = (rho + r) * (psi / 2.).cos()
            - (r * r - (rho + r).powi(2) * (psi / 2.).sin().powi(2)).sqrt()
            - rho;
        let middle = angle(w[0]) + psi / 2.;
        let n = [0., middle.sin(), middle.cos()];
        let left = left_over(n.map(|v| v * rho), n, &poses, ball_gap);
        assert!((left - exact).abs() <= slack, "{left} against {exact}");
        let on = angle(w[0]);
        let n = [0., on.sin(), on.cos()];
        assert!(left_over(n.map(|v| v * rho), n, &poses, ball_gap).abs() <= slack);
    }
}

/// The surface left by a run over the points `x, n` of the true surface,
/// brute force: (least, most) material along the normal.
fn finished(
    run: &Run,
    points: &[(Vec3, Vec3)],
    outside: impl Fn(f64, f64) -> f64 + Copy,
) -> [f64; 2] {
    let poses = every_place(run);
    points.iter().fold([f64::INFINITY, 0f64], |[low, high], (x, n)| {
        let left = left_over(*x, *n, &poses, outside);
        [low.min(left), high.max(left)]
    })
}

#[test]
fn a_bull_cutter_leaves_the_scallop_asked_for_on_a_cylinder() {
    // A cylinder of radius 15 along X, cut along X with 10 degrees of lead:
    // the corner's torus touches, far flatter across the feed than its own
    // 1 mm.
    let (rho, r, rc) = (15., 5., 1.);
    let at = |x: f64, y: f64| {
        let a = y / rho;
        [x, rho * a.sin(), rho * a.cos()]
    };
    // Cells of 0.4 mm: sag 0.4^2 / (8 * 15) = 0.0013.
    let surface = patch(30, 6., 0.0014, at);
    let mut op = operation(surface, across_y(), lead(10., 0.));
    op.scallop_height_mm = Some(0.02);
    let shape = CutterShape::Bull {
        corner_radius_mm: rc,
    };
    let stock = block([-7., -7., 10.], [7., 7., 16.]);
    let run = run(op, &tool(shape, 2. * r, 12., 2. * r), &stock);
    // The distance from a bull-nose cutter that goes on up for ever.
    let bull = |radius: f64, h: f64| {
        let q = [radius - (r - rc), rc - h];
        q[0].max(0.).hypot(q[1].max(0.)) + q[0].max(q[1]).min(0.) - rc
    };
    let points: Vec<(Vec3, Vec3)> = (0..300)
        .map(|k| {
            let a = -0.27 + 0.54 * k as f64 / 299.;
            let n = [0., a.sin(), a.cos()];
            (step([0.3, 0., 0.], n, rho), n)
        })
        .collect();
    let [low, high] = finished(&run, &points, bull);
    let slack = 0.005 + 0.0014;
    assert!(low >= -slack, "{low}");
    assert!(high <= 0.02 + slack, "{high}");
    // And not far finer than asked: that would be time wasted.
    assert!(high >= 0.02 - slack, "{high}");
    // By hand: 1/k = 1/(sin 10 / (4 + sin 10) + 1/15) = 9.236, so the rows
    // are 2 sqrt(0.02 * (18.472 - 0.02)) = 1.215 mm apart.
    let asked = run.report["stepover_mm"][0].as_f64().unwrap();
    assert!((asked - 1.215).abs() < 0.03, "{asked}");
}

#[test]
fn a_barrel_cutter_takes_wide_rows_on_a_saddle() {
    // z = x^2 / 120 - y^2 / 80: hollow with radius 60 along the feed, domed
    // with radius 40 across it. A 10 mm barrel with a 60 mm flank lies over
    // sideways, 83 degrees from the normal, touching with its flank.
    let height = |x: f64, y: f64| x * x / 120. - y * y / 80.;
    let normal = |x: f64, y: f64| unit([-x / 60., y / 40., 1.]);
    // Cells of 0.4 mm: the diagonal's sag 0.57^2 / 8 * 1/40 = 0.001.
    let surface = patch(40, 8., 0.0012, |x, y| [x, y, height(x, y)]);
    let (r, flank, widest) = (5., 60., 12.);
    let shape = CutterShape::Barrel {
        flank_radius_mm: flank,
        corner_radius_mm: 2.,
        widest_height_mm: widest,
    };
    let mut op = operation(surface, across_y(), lead(0., 83.));
    op.scallop_height_mm = Some(0.01);
    let stock = block([-8., -8., -2.], [8., 8., 1.]);
    let run = run(op, &tool(shape, 2. * r, 20., 8.), &stock);
    // The distance from the flank's arc alone; the corner and the end are
    // inside it, so what it takes is checked to be the flank's.
    let arc = |radius: f64, h: f64| (radius - (r - flank)).hypot(h - widest) - flank;
    let points: Vec<(Vec3, Vec3)> = (0..300)
        .map(|k| {
            let y = -6. + 12. * k as f64 / 299.;
            ([0.7, y, height(0.7, y)], normal(0.7, y))
        })
        .collect();
    let [low, high] = finished(&run, &points, arc);
    let slack = 0.005 + 0.0012;
    assert!(low >= -slack, "{low}");
    assert!(high <= 0.01 + slack, "{high}");
    for m in cuts(&run) {
        for (at, (tip, axis)) in run
            .contacts
            .iter()
            .filter(|c| c.motion == m.id)
            .flat_map(|c| [c.from, c.to])
            .zip(places(m, 1))
        {
            // The corner's round is tangent to the flank at 10/58 of the
            // way down from its widest: 12 - 60 * 10 / 58 = 1.655 mm up.
            let h = dot(step(at.point, tip, -1.), axis);
            assert!(h > 1.7 && h < 20., "{h}");
        }
    }
    // Across the feed the gap bends by 1/60 + 1/40, a radius of 24:
    // 2 sqrt(0.01 * (48 - 0.01)) = 1.386 mm. A ball of the same diameter
    // would need rows 2 sqrt(0.01 * (2 / (1/5 + 1/40) - 0.01)) = 0.595 mm
    // apart.
    let asked = run.report["stepover_mm"][0].as_f64().unwrap();
    assert!((1.30..1.40).contains(&asked), "{asked}");
}

/// A floor strip in front of a wall that rises at y = 0: the floor is
/// finished up to 3.5 mm from it.
fn beside_a_wall() -> (MultiaxisFinishOperation, ToolAssembly, Stock) {
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| vec![[a, b, c], [a, c, d]];
    let floor = quad(
        [0., -21.5, 0.],
        [4., -21.5, 0.],
        [4., -3.5, 0.],
        [0., -3.5, 0.],
    );
    let wall = quad(
        [-30., 0., 0.],
        [34., 0., 0.],
        [34., 0., 30.],
        [-30., 0., 30.],
    );
    let mut op = operation(
        mesh(floor, 0.),
        across_y(),
        AxisField::Fixed {
            axis: [0., 0., 1.],
        },
    );
    op.part = Some(mesh(wall, 0.));
    op.stepover_mm = Some(3.);
    let mut tool = ball();
    tool.stickout_mm = 25.;
    tool.holders[0].z_min_mm = 25.;
    (op, tool, block([0., -22., -5.], [4., 5., 30.]))
}

#[test]
fn only_a_tilted_tool_keeps_its_holder_off_a_deep_wall() {
    let (op, tool, stock) = beside_a_wall();
    // Upright, the 24 mm holder 25 mm up meets the 30 mm wall from every
    // contact nearer than 12.5 mm to it.
    let said = refusal(op.clone(), &tool, &stock);
    assert!(
        said.contains("holder") && said.contains("avoid_tilt_deg"),
        "{said}"
    );
    let mut leave = op.clone();
    leave.unreachable = Unreachable::Leave;
    let left = run(leave, &tool, &stock);
    assert!(left.contacts.iter().all(|c| c.from.point[1] <= -12.5));
    assert!(left.report["unreached"].as_u64().unwrap() >= 3);
    assert!(left.report["unreached_mm"].as_f64().unwrap() > 9.);

    let mut tilting = op;
    tilting.avoid_tilt_deg = 40.;
    let all = run(tilting, &tool, &stock);
    assert_eq!(all.report["unreached"], 0);
    let mut nearest = f64::NEG_INFINITY;
    for m in cuts(&all) {
        for (tip, axis) in places(m, 4) {
            // The holder's own points, against the wall's solid.
            let x = [1., 0., 0.];
            let y = cross(axis, x);
            for i in 0..=20 {
                for k in 0..48 {
                    let (s, c) = (k as f64 * std::f64::consts::TAU / 48.).sin_cos();
                    let h = 25. + 55. * i as f64 / 20.;
                    let p = step(step(step(tip, axis, h), x, 12. * c), y, 12. * s);
                    assert!(p[1] <= -0.49 || p[2] > 30.4, "{p:?}");
                }
            }
        }
    }
    for c in &all.contacts {
        let m = all.motions.iter().find(|m| m.id == c.motion).unwrap();
        let (tip, axis) = places(m, 1)[0];
        let lean = degrees_between(axis, [0., 0., 1.]);
        if c.from.point[1] < -13. {
            assert_eq!(lean, 0., "tilted where it need not be");
        }
        // The ball's centre is over the contact, whatever the lean.
        assert!(size(step(step(tip, axis, 3.), step(c.from.point, [0., 0., 3.], 1.), -1.)) < 1e-6);
        nearest = nearest.max(c.from.point[1]);
        // The least lean, by hand: the holder's near rim is 22 mm up the
        // axis from the ball's centre and 12 out, so with the wall 0.5 mm
        // off, 12 cos t - 22 sin t = -y - 0.5.
        let far = 28.610_459_7 - ((-c.from.point[1] - 0.5) / 628f64.sqrt()).asin().to_degrees();
        if far > 0. {
            assert!((far - 0.01..far + 0.4).contains(&lean), "{lean} for {far}");
        }
    }
    // The last row is half a step (1.5 mm) from the strip's edge.
    assert!((nearest + 5.).abs() < 0.1, "{nearest}");
}

/// A tool on a level spot in the corner of upright walls, `gap` mm from it
/// each, the normals of the walls pointing at the angles `faces` (degrees from
/// +X): how far it is turned, and how far it has to be.
///
/// The ball's centre stays 3 mm over the spot. The holder's lowest disc, of
/// radius 16, is 37 mm up the axis from there. With `u` how much the axis
/// leans off a wall (the sine), the disc reaches `16 sqrt(1 - u^2) - 37 u`
/// toward it, which may be `gap` less the clearance of 0.5: `u` is the sine of
/// `atan(37 / 16)`'s complement to `acos((gap - 0.5) / sqrt(16^2 + 37^2))`.
/// Between two walls whose normals are 2 b apart the least tilt goes half way
/// between them, and its sine is `u / cos b`.
fn tilt_in_a_corner(gap: f64, faces: &[f64], b: f64) -> [f64; 2] {
    let mut assembly = ball();
    for section in &mut assembly.holders {
        (section.radius_min_mm, section.radius_max_mm) = (16., 16.);
    }
    let mut triangles = vec![
        [[-9., -9., 0.], [9., -9., 0.], [9., 9., 0.]],
        [[-9., -9., 0.], [9., 9., 0.], [-9., 9., 0.]],
    ];
    for face in faces {
        let (s, c) = face.to_radians().sin_cos();
        let at = |along: f64, z: f64| [-gap * c - along * s, -gap * s + along * c, z];
        let [p, q] = [at(-80., 0.), at(80., 0.)];
        let [r, t] = [at(80., 120.), at(-80., 120.)];
        triangles.extend([[p, q, r], [p, r, t]]);
    }
    let never = || false;
    let placer = Placer {
        tool: assembly.prepare().unwrap(),
        part: ObliqueSurface::new(&mesh(triangles, 0.), &never).unwrap(),
        machine: None,
        allowance_mm: 0.,
        path_error_mm: 0.005,
        surface_error_mm: 0.,
        clearance_mm: 0.5,
    };
    let up = [0., 0., 1.];
    let contact = Contact::new([0.; 3], up, [1., 0., 0.]).unwrap();
    let limit = 40f64.to_radians();
    let placed = placer.avoid(&contact, up, limit, None, &never).unwrap();
    let placed = placed.expect("a way to lean");
    assert!(size(step(step(placed.tip, placed.axis, 3.), [0., 0., 3.], -1.)) < 1e-9);
    let reach = 16f64.hypot(37.);
    let u = (((gap - 0.5) / reach).acos() - 37f64.atan2(16.)).sin();
    let least = (u / b.to_radians().cos()).asin().to_degrees();
    [degrees_between(placed.axis, up), least]
}

#[test]
fn the_tilt_away_is_the_least_within_a_tenth_of_a_degree() {
    assert_eq!(TILT_ERROR_DEG, 0.1);
    let mut checked = 0;
    // Walls at every sort of angle to the directions tried: beside one wall
    // the tilt needed grows slowly to either side of the least (18.4 degrees),
    // between two it comes to a point (19.8), and there the nearest of the
    // directions tried may need two degrees more.
    for turn in [0., 2.9, 7., 13.3, 45.1, 101.7, 263.4] {
        for (gap, faces, b, about) in [
            (4., vec![turn], 0., 18.4),
            (10., vec![turn - 60., turn + 60.], 60., 19.8),
            (8., vec![turn - 45., turn + 45.], 45., 18.),
        ] {
            let [found, least] = tilt_in_a_corner(gap, &faces, b);
            assert!((least - about).abs() < 1., "{least}");
            // Never less than what clears, and within the stated error.
            assert!(found > least - 1e-4, "{faces:?}: {found} under {least}");
            assert!(
                found < least + TILT_ERROR_DEG,
                "{faces:?}: {found} against {least}"
            );
            checked += 1;
        }
    }
    assert_eq!(checked, 21);
}

fn plate(x: f64, y: [f64; 2]) -> SurfaceMesh {
    let (a, b, c, d) = (
        [-x, y[0], 0.],
        [x, y[0], 0.],
        [x, y[1], 0.],
        [-x, y[1], 0.],
    );
    mesh(vec![[a, b, c], [a, c, d]], 0.)
}
fn trunnion(rate: f64) -> Kinematics {
    let joint = |word: &str, axis: Vec3, wraps: bool| RotaryJoint {
        word: word.into(),
        side: Side::Work,
        axis,
        point_mm: [0., 0., -50.],
        travel_rad: (!wraps).then_some([-2., 2.]),
        wraps,
        max_rate_rad_s: rate,
        max_acceleration_rad_s2: None,
    };
    Kinematics {
        joints: vec![
            joint("A", [-1., 0., 0.], false),
            joint("C", [0., 0., -1.], true),
        ],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0., 0., 300.],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    }
}

#[test]
fn axes_through_a_point_are_smoothed_past_the_rotary_pole() {
    // The axis runs through a point 50 mm over the plate, and one row passes
    // 0.1 mm beside it: there the tool is 0.11 degrees off the C axis and C
    // has to swing nearly half a turn within a few tenths of a millimetre.
    let point = [0., 0., 50.];
    let mut op = operation(
        plate(10., [-1.9, 2.1]),
        across_y(),
        AxisField::Point {
            point_mm: point,
            lean: Lean::Toward,
        },
    );
    op.stepover_mm = Some(4.);
    op.feed_mm_min = 100.;
    op.machine = Some(Box::new(AxisMachine {
        kinematics: trunnion(2.),
        frame: WorkFrame::identity(),
    }));
    let stock = block([-10., -2., -5.], [10., 3., 1.]);
    let raw = run(op.clone(), &ball(), &stock);
    assert!(raw.report["steps_left_to_the_feed"].as_u64().unwrap() > 0);
    op.max_deviation_deg = 3.;
    let smooth = run(op, &ball(), &stock);
    assert_eq!(smooth.report["steps_left_to_the_feed"], 0);
    assert!(smooth.report["smoothed_contacts"].as_u64().unwrap() > 0);
    for (run, most) in [(&raw, 0.7), (&smooth, 3.7)] {
        for (m, c) in cuts(run).zip(&run.contacts) {
            for ((tip, axis), at) in places(m, 1).into_iter().zip([c.from, c.to]) {
                // Within the cone round the field's own axis (and what
                // thinning the contacts may add), the ball still on its
                // contact.
                let wanted = unit(step(point, at.point, -1.));
                assert!(degrees_between(axis, wanted) <= most);
                assert!((size(step(step(tip, axis, 3.), at.point, -1.)) - 3.).abs() < 1e-6);
            }
        }
    }
    // A machine that cannot tilt that far says so.
    let mut stuck = operation(plate(10., [-1.9, 2.1]), across_y(), lead(0., 60.));
    stuck.stepover_mm = Some(4.);
    let mut short = trunnion(2.);
    short.joints[0].travel_rad = Some([-0.5, 0.5]);
    stuck.machine = Some(Box::new(AxisMachine {
        kinematics: short,
        frame: WorkFrame::identity(),
    }));
    let said = refusal(stuck, &ball(), &stock);
    assert!(said.contains("outside its travel"), "{said}");
}

#[test]
fn smoothed_joints_keep_their_rates_and_stay_in_the_cone() {
    // C swinging half a turn past the pole at a constant tip speed: the
    // azimuth of a point passing 0.1 mm beside the origin.
    let wanted: Vec<[f64; 2]> = (0..81)
        .map(|i| {
            let x = -20. + 0.5 * i as f64;
            [(0.1f64.hypot(x) / 50.).atan(), 0.1f64.atan2(x)]
        })
        .collect();
    let seconds = vec![0.3; 80];
    let limit = JointLimit {
        rate_rad_s: 2.,
        acceleration_rad_s2: Some(6.),
    };
    let axis = |v: &[f64; 2]| [v[0].sin() * v[1].cos(), v[0].sin() * v[1].sin(), v[0].cos()];
    let cone = |values: &[[f64; 2]]| {
        values
            .iter()
            .zip(&wanted)
            .all(|(a, b)| degrees_between(axis(a), axis(b)) <= 3.)
    };
    let got = joints(&wanted, &seconds, &[limit, limit], cone);
    assert!(got.held && got.weight > 0. && cone(&got.values));
    let rates: Vec<f64> = got
        .values
        .windows(2)
        .map(|w| (w[1][1] - w[0][1]) / 0.3)
        .collect();
    assert!(rates.iter().all(|r| r.abs() <= 2. + 1e-6));
    assert!(
        rates
            .windows(2)
            .all(|r| (r[1] - r[0]).abs() / 0.3 <= 6. + 1e-6)
    );
    // Untouched, C takes 1.37 rad in each of the two steps by the pole.
    assert!(
        wanted
            .windows(2)
            .any(|w| (w[1][1] - w[0][1]).abs() / 0.3 > 4.)
    );
}

#[test]
fn a_ball_goes_round_a_ridge_without_leaving_or_cutting_it() {
    // Two faces at 45 degrees either side of the ridge x = 0, cut across it
    // with the tool square to each: at the ridge the tool turns 90 degrees.
    let (a, b, c) = ([-6., 0., -6.], [0., 0., 0.], [6., 0., -6.]);
    let over = |p: Vec3| [p[0], 2., p[2]];
    let roof = mesh(
        vec![
            [a, b, over(b)],
            [a, over(b), over(a)],
            [b, c, over(c)],
            [b, over(c), over(b)],
        ],
        0.,
    );
    let mut op = operation(roof, across_y(), lead(0., 0.));
    op.stepover_mm = Some(2.);
    let stock = block([-6., 0., -8.], [6., 2., 0.5]);
    let run = run(op, &ball(), &stock);
    assert_eq!(run.report["cuts"], 1);
    assert_eq!(run.report["unreached"], 0);
    let mut swung = 0;
    for m in cuts(&run) {
        for (tip, axis) in places(m, 5) {
            let centre = step(tip, axis, 3.);
            // The distance to the roof in its own section: to either
            // half-line z = -|x|.
            let near = |s: f64| {
                let along = ((s * centre[0] - centre[2]) / 2f64.sqrt()).max(0.);
                let foot = [s * along / 2f64.sqrt(), -along / 2f64.sqrt()];
                (centre[0] - foot[0]).hypot(centre[2] - foot[1])
            };
            let gap = near(1.).min(near(-1.));
            assert!((gap - 3.).abs() <= 0.005 + 1e-6, "{gap}");
            swung += usize::from(degrees_between(axis, [0., 0., 1.]) < 40.);
        }
    }
    assert!(swung > 10);
}

#[test]
fn constant_stepover_passes_ring_a_dome() {
    let surface = cap(20., 20, 0.3);
    let slack = surface.surface_error_mm + 0.005;
    let mut op = operation(
        surface,
        ContactPattern::Geodesic {
            seed: ContactSeed::Point {
                point_mm: [0., 0., 20.],
            },
            view: [0., 0., 1.],
        },
        lead(10., 5.),
    );
    op.stepover_mm = Some(1.5);
    op.link_within_mm = Some(2.5);
    let stock = block([-7., -7., 15.], [7., 7., 20.5]);
    let run = run(op, &ball(), &stock);
    assert_eq!(run.report["pattern"], "geodesic");
    assert!(run.report["linked"].as_u64().unwrap() > 0);
    for m in cuts(&run) {
        for (tip, axis) in places(m, 6) {
            let off = size(step(tip, axis, 3.)) - 23.;
            assert!(off.abs() <= slack + 1e-9, "{off}");
        }
    }
    // Every point of the cap's middle is within half a step of a pass.
    for k in 0..200 {
        let a = k as f64 * 2.399_963;
        let t = 0.22 * (k as f64 / 200.).sqrt();
        let p = [t.sin() * a.cos(), t.sin() * a.sin(), t.cos()].map(|v| v * 20.);
        let near = run
            .contacts
            .iter()
            .map(|c| {
                let d = step(c.to.point, c.from.point, -1.);
                let s = (dot(step(p, c.from.point, -1.), d) / dot(d, d).max(1e-12)).clamp(0., 1.);
                size(step(step(c.from.point, d, s), p, -1.))
            })
            .fold(f64::INFINITY, f64::min);
        assert!(near <= 0.75 + 0.02, "{near} at {p:?}");
    }
}

#[test]
fn a_pass_that_turns_straight_back_is_cut_to_its_tip() {
    // Out along X, back past where it began: at the tip a tool that leads by
    // 15 degrees swings half round the contact, which stays where it is.
    let op = operation(
        plate(10., [-2., 2.]),
        ContactPattern::Curves {
            curves: vec![ContactCurve {
                points_mm: vec![[-3., 0., 0.], [5., 0., 0.], [-8., 0., 0.]],
                normals: None,
            }],
        },
        lead(15., 0.),
    );
    let stock = block([-10., -2., -5.], [10., 2., 1.]);
    let run = run(op, &ball(), &stock);
    assert_eq!(run.report["unreached"], 0);
    assert_eq!(run.report["cuts"], 1);
    let (mut far, mut round) = (f64::NEG_INFINITY, 0f64);
    for (tip, axis) in every_place(&run) {
        // The ball's centre is 3 mm over the plate, on the pass.
        let centre = step(tip, axis, 3.);
        assert!((centre[2] - 3.).abs() <= 0.005 + 1e-9 && centre[1].abs() <= 0.005 + 1e-9);
        far = far.max(centre[0]);
        // 15 degrees all the way round, to what a move may leave it by.
        let lean = degrees_between(axis, [0., 0., 1.]);
        assert!((lean - 15.).abs() < 1.2, "{axis:?}");
        round = round.max(axis[1].abs());
    }
    assert!((far - 5.).abs() < 0.005 + 1e-9, "{far}");
    assert!((round - 15f64.to_radians().sin()).abs() < 0.02, "{round}");
}

#[test]
fn rest_finishing_cuts_only_where_the_stock_still_stands() {
    let mut op = operation(plate(10., [-2., 2.]), across_y(), lead(10., 0.));
    op.stepover_mm = Some(2.);
    op.rest_threshold_mm = Some(0.1);
    // Finished to z = 0 but for a rib 0.5 mm high over x = -4..2.
    let whole = block([-10., -2., -5.], [10., 2., 1.]);
    let mut cells = whole.snapshot();
    for (i, cell) in cells.cells.iter_mut().enumerate() {
        let x = whole.cell_center(i).unwrap()[0];
        let top = if (-4.0..2.).contains(&x) { 0.5 } else { 0. };
        *cell = HeightBounds {
            lower_mm: top,
            upper_mm: top,
        };
    }
    let stock = Stock::from_snapshot(cells).unwrap();
    let run = run(op.clone(), &ball(), &stock);
    assert!(!run.contacts.is_empty());
    for c in &run.contacts {
        for p in [c.from.point, c.to.point] {
            // A contact either side of the rib, no further.
            assert!(p[0] > -4.8 && p[0] < 2.8, "{p:?}");
        }
    }
    for x in [-3.9, 0., 1.9] {
        assert!(run.contacts.iter().any(|c| {
            let (a, b) = (c.from.point[0], c.to.point[0]);
            a.min(b) <= x && x <= a.max(b)
        }));
    }
    assert!(run.report["finished_already_mm"].as_f64().unwrap() > 20.);
    // Without stock there is nothing to read.
    let e = MultiaxisPlan::prepare(op, &ball(), whole.spec(), START, 1, &NEVER)
        .err()
        .unwrap();
    assert!(e.contains("rest finishing reads the stock"), "{e}");
}

#[test]
fn an_edge_is_followed_with_the_ball_leaning_over_it() {
    // The edge y = 0 of a top face z = 0, broken along the direction
    // between the two faces; the tool leans 30 degrees out over it.
    let bisector = unit([0., 1., 1.]);
    let axis = [0., 0.5, 3f64.sqrt() / 2.];
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| vec![[a, b, c], [a, c, d]];
    let top = quad([0., -5., 0.], [20., -5., 0.], [20., 0., 0.], [0., 0., 0.]);
    let side = quad([20., 0., 0.], [20., 0., -5.], [0., 0., -5.], [0., 0., 0.]);
    let op = MultiaxisContourOperation {
        id: "edge".into(),
        tool: "tool".into(),
        surface: mesh(top, 0.),
        part: Some(mesh(side, 0.)),
        curves: vec![ContactCurve {
            points_mm: vec![[0., 0., 0.], [20., 0., 0.]],
            normals: Some(vec![bisector; 2]),
        }],
        axis: AxisField::Fixed { axis },
        avoid_tilt_deg: 0.,
        max_deviation_deg: 0.,
        max_turn_deg_mm: None,
        machine: None,
        unreachable: Unreachable::Refuse,
        rest_threshold_mm: None,
        link_within_mm: None,
        reverse: false,
        stock_to_leave_mm: 0.,
        path_error_mm: 0.005,
        clearance_mm: 0.5,
        retract_mm: 1.,
        clearance_z_mm: 60.,
        feed_mm_min: 600.,
        plunge_mm_min: 200.,
        tolerance_mm: 1e-5,
        spindle_rpm: 8000.,
        work_offset: 1,
        tool_number: 1,
        length_register: 1,
        coolant: Coolant::Off,
    };
    let stock = block([0., -5., -5.], [20., 1., 1.]);
    let plan = op
        .clone()
        .plan(&ball(), stock.spec(), Some(&stock), START, 1, &NEVER)
        .unwrap();
    let run = drain(plan, &stock);
    assert_eq!(run.report["strategy"], "multiaxis_contour");
    // Straight and at one axis: one move, 20 mm along the edge.
    assert_eq!(cuts(&run).count(), 1);
    let m = cuts(&run).next().unwrap();
    for ((tip, a), x) in places(m, 1).into_iter().zip([0., 20.]) {
        let centre = step([x, 0., 0.], bisector, 3.);
        assert!(size(step(tip, step(centre, axis, -3.), -1.)) < 1e-9);
        assert!(degrees_between(a, axis) < 1e-9);
    }
    // A curve that is not on the face is refused with how far it is off.
    let mut off = op;
    off.curves[0].points_mm[1] = [20., 0., 0.4];
    let e = off
        .plan(&ball(), stock.spec(), Some(&stock), START, 1, &NEVER)
        .err()
        .unwrap();
    assert!(e.contains("0.4000 mm off the surface"), "{e}");
}

#[test]
fn upright_work_stays_three_axis_and_operations_round_trip() {
    let mut op = operation(
        plate(10., [-2., 2.]),
        across_y(),
        AxisField::Fixed {
            axis: [0., 0., 1.],
        },
    );
    op.stepover_mm = Some(2.);
    let stock = block([-10., -2., -5.], [10., 2., 1.]);
    let run = run(op.clone(), &ball(), &stock);
    assert!(run.motions.iter().all(|m| m.axis == AxisLaw::Fixed));
    // Two flat rows, each one move.
    assert_eq!(cuts(&run).count(), 2);
    let whole: Operation = Operation::MultiaxisFinish(op.clone());
    let text = serde_json::to_string(&whole).unwrap();
    assert!(text.contains(r#""kind":"multiaxis_finish""#));
    let back: Operation = serde_json::from_str(&text).unwrap();
    assert_eq!(serde_json::to_string(&back).unwrap(), text);
    assert_eq!((back.id(), back.tool(), back.work_offset()), ("finish", "tool", 1));

    // Both or neither way of saying how far apart the passes are.
    let mut both = op.clone();
    both.scallop_height_mm = Some(0.01);
    assert!(refusal(both, &ball(), &stock).contains("either stepover_mm or scallop_height_mm"));
    let mut low = op;
    low.clearance_z_mm = 0.5;
    assert!(refusal(low, &ball(), &stock).contains("above the stock top"));
}
