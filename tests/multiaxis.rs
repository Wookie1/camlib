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
        field::{AxisField, Blocked, Lean, Placer, TILT_ERROR_DEG},
        finish::{AxisMachine, CutContact, MultiaxisFinishOperation, MultiaxisPlan, Unreachable},
        passes::{ContactCurve, ContactPattern, ContactSeed},
        smooth::{JointLimit, joints},
    },
    pocket::Operation,
    stock::{HeightBounds, Stock, StockSpec},
    surface::{SurfaceMesh, oblique::ObliqueSurface},
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};
use serde_json::json;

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
        groove: None,
        bodies: None,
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

/// The trunnion's machine: a spindle head 180 wide over the tool's gauge line,
/// and a platter 300 wide whose face is 50 under the plate.
fn bodies() -> camlib::machine::Model {
    let axis = json!({"drive": "head", "min_mm": -1000., "max_mm": 1000.});
    let gauge = [0., 0., 80.];
    serde_json::from_value(json!({
        "version": 1, "units": "mm", "id": "mill", "revision": "1", "process": "milling",
        "axes": [axis, axis, axis], "work_offset": 1, "work_to_machine": WorkFrame::identity(),
        "work_error_min_mm": [0., 0., 0.], "work_error_max_mm": [0., 0., 0.],
        "initial_axes_mm": [0., 0., 150.], "initial_tool": "tool", "rapid_mode": "linear",
        "controller_reference": "synthetic",
        "tools": [{"tool": "tool", "length_register": 1, "body_solids": [],
            "gauge_offset_min_mm": gauge, "gauge_offset_max_mm": gauge}],
        "bodies": [
            {"id": "head", "component": "spindle_head", "mount": "head", "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [-90., -90., 300.], "max_mm": [90., 90., 500.]}]},
            {"id": "platter", "component": "auxiliary", "mount": {"rotary": {"joint": 1}}, "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [-150., -150., -70.], "max_mm": [150., 150., -50.]}]},
        ],
        "absent_components": {"column": "synthetic", "table": "synthetic", "enclosure": "synthetic"},
        "allowed_contacts": [{"bodies": ["head", "@tool"], "reason": "held in the spindle"}],
        "tool_change_routes": {"tool": {"reference": "synthetic", "before_index_mm": [], "after_index_mm": [],
            "index_envelopes": [{"kind": "box", "min_mm": [-12., -12., 220.], "max_mm": [12., 12., 300.]}],
            "replaces": ["@tool"]}},
        "program_end_route_mm": [],
        "options": {"tolerance_mm": 1e-5, "spatial_resolution_mm": 0.05, "max_axis_tests": 50_000_000,
            "max_findings": 16, "stock_contact": camlib::stock_contact::Options::default()},
        "kinematics": trunnion(2.),
    }))
    .unwrap()
}

#[test]
fn the_tool_leans_only_as_far_as_the_machines_head_clears_its_platter() {
    // Leaned 75 degrees from upright the head's lower corner is 16 mm in the
    // platter; it clears from about 67 on.
    let stock = block([-10., -2., -5.], [10., 3., 1.]);
    let leaned = |avoid: f64, bodies: Option<camlib::machine::Model>| {
        let mut op = operation(plate(10., [-1.9, 2.1]), across_y(), lead(0., 75.));
        op.stepover_mm = Some(2.);
        op.avoid_tilt_deg = avoid;
        op.machine = Some(Box::new(AxisMachine {
            kinematics: trunnion(2.),
            frame: WorkFrame::identity(),
            rotary_rad: None,
            model: bodies.map(Box::new),
        }));
        op
    };
    let corner = |(tip, axis): (Vec3, Vec3)| {
        let tilt = degrees_between(axis, [0., 0., 1.]).to_radians();
        (
            tip[2] + 80. * tilt.cos() - 90. * tilt.sin(),
            tilt.to_degrees(),
        )
    };
    let heights = |run: &Run| -> Vec<(f64, f64)> {
        cuts(run).flat_map(|m| places(m, 2)).map(corner).collect()
    };
    let blind = heights(&run(leaned(20., None), &ball(), &stock));
    assert!(blind.iter().all(|(z, tilt)| *z < -60. && *tilt > 74.9));
    let seen = heights(&run(leaned(20., Some(bodies())), &ball(), &stock));
    assert!(!seen.is_empty());
    for (z, tilt) in seen {
        // The clearance is 0.5, kept along every axis at once.
        assert!(z > -49.5 && z < -48.5, "{z} at {tilt}");
    }
    // The platter over the machine's own table, which no linear axis moves
    // it past: its lower edge stays off the table, and not by much.
    let mut table = bodies();
    table.absent_components.remove("table");
    table.bodies.push(
        serde_json::from_value(json!({
            "id": "table", "component": "table", "mount": "fixed", "indexed_solids": {},
            "solids": [{"kind": "box", "min_mm": [-400., -400., -300.], "max_mm": [400., 400., -192.]}],
        }))
        .unwrap(),
    );
    let over = run(leaned(20., Some(table)), &ball(), &stock);
    let tilts = heights(&over);
    assert!(!tilts.is_empty());
    for (_, tilt) in tilts {
        let (s, c) = tilt.to_radians().sin_cos();
        let edge = -50. - 20. * c - 150. * s;
        assert!(edge > -191.5 && edge < -190.5, "{edge} at {tilt}");
    }
    // Nowhere to lean: the bodies and the angle are named.
    let said = refusal(leaned(0., Some(bodies())), &ball(), &stock);
    assert!(
        said.contains("head and platter would meet, or come within 0.5 mm of each other, at A") && said.contains("longer tool"),
        "{said}"
    );
    // Bodies of another machine say nothing of this one.
    let mut other = bodies();
    other.kinematics = Some(trunnion(3.));
    let said = refusal(leaned(20., Some(other)), &ball(), &stock);
    assert!(said.contains("kinematics differ"), "{said}");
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
        rotary_rad: None,
        model: None,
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
        rotary_rad: None,
        model: None,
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
        depth_mm: None,
        width_error_mm: None,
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

#[test]
fn avoid_preserves_blocked_reason_when_tilt_limit_cannot_clear() {
    // A floor with two tall walls trapping the holder: a 2-degree tilt limit
    // cannot clear either wall, so `avoid` must return the exact same `Blocked`
    // reason as `place` at the base axis.
    let mut part = plate(20., [-10., 10.]).triangles.as_ref().clone();
    for x in [-6., 6.] {
        let (a, b, c, d) = (
            [x, -10., 0.],
            [x, 10., 0.],
            [x, 10., 60.],
            [x, -10., 60.],
        );
        part.extend([[a, b, c], [a, c, d]]);
    }
    let placer = Placer {
        tool: ball().prepare().unwrap(),
        part: ObliqueSurface::new(&mesh(part, 0.), &NEVER).unwrap(),
        machine: None,
        allowance_mm: 0.,
        path_error_mm: 0.005,
        surface_error_mm: 0.,
        clearance_mm: 0.5,
        groove: None,
        bodies: None,
    };
    let contact = Contact::new([0., 0., 0.], [0., 0., 1.], [0., 1., 0.]).unwrap();
    let base = [0., 0., 1.];
    let expected = placer.place(&contact, base, &NEVER).unwrap().unwrap_err();
    let limited = placer
        .avoid(&contact, base, 2f64.to_radians(), None, &NEVER)
        .unwrap()
        .unwrap_err();
    assert_eq!(limited, expected);
    assert!(!placer.clear(([0., 0., 0.], base), ([0., 0., 0.], base), &NEVER).unwrap());
}

/// The middle line of a half-round trough at `u` from 0 to 1: a point of it,
/// the way out of the part there and the way along it.
type Line = fn(f64) -> [Vec3; 3];
fn straight_line(u: f64) -> [Vec3; 3] {
    [[20. * u, 0., 0.], [0., 0., 1.], [1., 0., 0.]]
}
/// A level ring of radius 20.
fn ring_line(u: f64) -> [Vec3; 3] {
    let (s, c) = (u % 1. * std::f64::consts::TAU).sin_cos();
    [[20. * c, 20. * s, 0.], [0., 0., 1.], [-s, c, 0.]]
}
/// Over a dome of radius 40.
fn dome_line(u: f64) -> [Vec3; 3] {
    let (s, c) = (0.4 * (u - 0.5)).sin_cos();
    [[40. * s, 0., 40. * c], [s, 0., c], [c, 0., -s]]
}
/// The trough of radius `r` round a line at `turn` from its bottom (positive
/// to the left of the way along), and the normal there.
fn in_trough([middle, out, ahead]: [Vec3; 3], r: f64, turn: f64) -> (Vec3, Vec3) {
    let (s, c) = turn.sin_cos();
    let normal = step(out.map(|v| c * v), cross(out, ahead), -s);
    (step(middle, normal, -r), normal)
}
/// The trough's mesh, `n` cells along it and `m` round it from wall top to
/// wall top, with how far its facets are from it: `off` gives a point's distance
/// from the line. And the curve down its bottom with the trough's own normals.
fn trough(
    line: Line,
    off: fn(Vec3) -> f64,
    r: f64,
    n: usize,
    m: usize,
) -> (SurfaceMesh, ContactCurve) {
    let at = |i: usize, j: usize| {
        let turn = std::f64::consts::PI * (j as f64 / m as f64 - 0.5);
        in_trough(line(i as f64 / n as f64), r, turn).0
    };
    let mut triangles = vec![];
    for i in 0..n {
        for j in 0..m {
            let [a, b, c, d] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    let mut error = 0f64;
    for [a, b, c] in &triangles {
        for i in 0..=8 {
            for j in 0..=8 - i {
                let p = step(*a, step(*b, *a, -1.), i as f64 / 8.);
                let p = step(p, step(*c, *a, -1.), j as f64 / 8.);
                error = error.max((off(p) - r).abs());
            }
        }
    }
    let (points_mm, normals) = (0..=n)
        .map(|i| in_trough(line(i as f64 / n as f64), r, 0.))
        .unzip();
    let curve = ContactCurve {
        points_mm,
        normals: Some(normals),
    };
    (mesh(triangles, 1.02 * error), curve)
}
/// By name: its line, how far a point is from that, and how many places its
/// facets are divided at along it.
type Trough = (&'static str, Line, fn(Vec3) -> f64, usize);
/// Troughs of radius 3: straight, round in a ring, and over a dome.
fn troughs() -> [Trough; 3] {
    [
        ("straight", straight_line, |p| p[1].hypot(p[2]), 20),
        ("round", ring_line, |p| (p[0].hypot(p[1]) - 20.).hypot(p[2]), 240),
        ("dome", dome_line, |p| (p[0].hypot(p[2]) - 40.).hypot(p[1]), 40),
    ]
}
fn down_the_trough(surface: SurfaceMesh, curve: ContactCurve) -> MultiaxisContourOperation {
    let mut op = groove(surface, vec![], 0., 0.);
    (op.depth_mm, op.width_error_mm) = (None, None);
    op.curves = vec![curve];
    op.path_error_mm = 0.01;
    op
}

#[test]
fn a_half_round_groove_is_cut_whole_by_a_ball_of_its_own_radius() {
    let r = 3.;
    for (name, line, off, n) in troughs() {
        let (surface, curve) = trough(line, off, r, n, 36);
        let error = surface.surface_error_mm;
        assert!((0.002..0.006).contains(&error), "{name}: {error}");
        let op = down_the_trough(surface, curve);
        let most = op.path_error_mm + error;
        let stock = block([-24., -24., -4.], [24., 24., 41.]);
        let run = cut_groove(op.clone(), &ball(), &stock);
        assert_eq!(run.report["unreached"], 0, "{name}");
        assert_eq!(run.report["cuts"], 1, "{name}");

        // Against the trough's own equation: the ball's centre stays on its
        // line, and every place of its wall, up to the top of both sides, has
        // been touched and not cut into.
        let poses = every_place(&run);
        let centres: Vec<Vec3> = poses.iter().map(|(tip, a)| step(*tip, *a, r)).collect();
        let astray = centres.iter().map(|c| off(*c)).fold(0f64, f64::max);
        let [mut deepest, mut left] = [0f64; 2];
        for i in 1..60 {
            for j in 0..=36 {
                let turn = (5. * j as f64 - 90.).to_radians();
                let (x, _) = in_trough(line(i as f64 / 60.), r, turn);
                let gap = centres
                    .iter()
                    .map(|c| size(step(*c, x, -1.)) - r)
                    .fold(f64::INFINITY, f64::min);
                (deepest, left) = (deepest.max(-gap), left.max(gap));
            }
        }
        println!(
            "{name}: mesh error {error:.5}, lift {}, centre off its line {astray:.5}, cut into the wall {deepest:.5}, left on it {left:.5}, {} moves",
            run.report["max_lift_mm"],
            cuts(&run).count()
        );
        // The places are 0.05 mm apart, which leaves 0.0001 itself.
        assert!(astray <= most, "{name}: {astray}");
        assert!(deepest <= most && left <= most + 2e-4, "{name}: {deepest} {left}");
        // It stands on the bottom: the walls do not push it up.
        assert!(run.report["max_lift_mm"].as_f64().unwrap() < 1e-9, "{name}");

        // A ball 0.02 mm larger, on the bottom, is 0.02 mm in both walls at
        // their top.
        let large = tool(CutterShape::Ball, 2. * (r + 0.02), 12., 6.);
        let said = no_groove(op, &large, &stock);
        println!("{name}: {said}");
        let deep: f64 = said
            .split("would cut ")
            .nth(1)
            .and_then(|s| s.split(' ').next())
            .and_then(|s| s.parse().ok())
            .unwrap_or_else(|| panic!("{name}: {said}"));
        assert!((0.02 - 5e-5..=0.02 + most).contains(&deep), "{name}: {deep}");
    }
}

fn placer(tool: ToolAssembly, part: &SurfaceMesh, allowance_mm: f64) -> Placer {
    Placer {
        tool: tool.prepare().unwrap(),
        part: ObliqueSurface::new(part, &NEVER).unwrap(),
        machine: None,
        allowance_mm,
        path_error_mm: 0.01,
        surface_error_mm: part.surface_error_mm,
        clearance_mm: 0.5,
        groove: None,
        bodies: None,
    }
}

#[test]
fn how_deep_a_cutter_is_counts_square_to_the_wall_however_steep() {
    // The ball stands 3 mm over a level floor, and a wall that rises at
    // `slope` degrees is `deep` in it, square to the wall. The mesh may be
    // 0.003 off and the path 0.01: up to 0.0055 may be the facets.
    let up = [0., 0., 1.];
    let set = |slope: f64, deep: f64| {
        let (s, c) = slope.to_radians().sin_cos();
        let touched = [s * (3. - deep), 0., 3. - c * (3. - deep)];
        let at = |along: f64, y: f64| step([touched[0], y, touched[2]], [c, 0., s], along);
        let [a, b, e, d] = [at(-1., -5.), at(5., -5.), at(5., 5.), at(-1., 5.)];
        let mut part = plate(9., [-9., 9.]).triangles.as_ref().clone();
        part.extend([[a, b, e], [a, e, d]]);
        let contact = Contact::new([0.; 3], up, [0., 1., 0.]).unwrap();
        placer(ball(), &mesh(part, 0.003), 0.).place(&contact, up, &NEVER).unwrap()
    };
    for slope in [30., 60., 85., 90.] {
        // Along the axis 0.002 is 0.023 at 85 degrees and 0.11 at 90.
        let stands = set(slope, 0.002).unwrap_or_else(|why| panic!("{slope}: {why}"));
        println!("{slope} degrees, 0.002 deep: raised {:.5}", stands.lift_mm);
        assert!(stands.lift_mm <= 0.013, "{slope}: {}", stands.lift_mm);
        if slope == 90. {
            assert_eq!(stands.lift_mm, 0.);
        }
        // A real cut is one on every slope.
        for deep in [0.02, 0.5] {
            match set(slope, deep) {
                Err(Blocked::Gouge(found)) => {
                    assert!((found - deep).abs() < 1e-5, "{slope}: {found}");
                }
                other => panic!("{slope}, {deep}: {other:?}"),
            }
        }
    }
    // On a wall straight up no lift makes room, and 0.008 is no facet.
    let Err(Blocked::Gouge(found)) = set(90., 0.008) else {
        panic!("0.008 mm into an upright wall");
    };
    assert!((found - 0.008).abs() < 1e-5, "{found}");

    // The level bottom itself, for a contact that is under it.
    let level = placer(ball(), &mesh(plate(9., [-9., 9.]).triangles.to_vec(), 0.003), 0.);
    let under = |z: f64| {
        let contact = Contact::new([0., 0., -z], up, [0., 1., 0.]).unwrap();
        level.place(&contact, up, &NEVER).unwrap()
    };
    assert!((under(0.002).unwrap().lift_mm - 0.002).abs() < 1e-9);
    let Err(Blocked::Gouge(found)) = under(0.02) else {
        panic!("0.02 mm into a level bottom");
    };
    assert!((found - 0.02).abs() < 1e-5, "{found}");
}

#[test]
fn stock_to_leave_and_a_coarse_mesh_count_in_a_half_round_groove() {
    let up = [0., 0., 1.];
    let off = |p: Vec3| p[1].hypot(p[2]);
    let contact = Contact::new([10., 0., -3.], up, [1., 0., 0.]).unwrap();
    let set = |radius: f64, m: usize, allowance: f64| {
        let (surface, _) = trough(straight_line, off, 3., 20, m);
        let tool = tool(CutterShape::Ball, 2. * radius, 12., 5.);
        placer(tool, &surface, allowance).place(&contact, up, &NEVER).unwrap()
    };
    // 0.1 mm left all round is a ball of 2.9; one of 2.92 leaves 0.08 on the
    // walls, though it cuts none of the part.
    let placed = set(2.9, 36, 0.1).unwrap();
    assert!((placed.tip[2] + 2.9).abs() < 1e-9, "{placed:?}");
    let Err(Blocked::Gouge(deep)) = set(2.92, 36, 0.1) else {
        panic!("a ball too large for what it leaves");
    };
    assert!((0.02 - 1e-6..0.024).contains(&deep), "{deep}");
    // Twelve facets round the groove are 0.026 mm off it: whether that is the
    // part or its mesh cannot be told, and it is the mesh that is named.
    match set(3., 12, 0.) {
        Err(Blocked::Unproven(why)) => assert!(why.contains("finer mesh"), "{why}"),
        other => panic!("{other:?}"),
    }
}

/// A V-bit: `angle` degrees at its point, 6 mm wide.
fn point(angle: f64, tip: f64) -> ToolAssembly {
    let half = (angle / 2.).to_radians();
    let shape = CutterShape::Chamfer {
        included_angle_rad: 2. * half,
        tip_diameter_mm: tip,
    };
    tool(shape, 6., (3. - tip / 2.) / half.tan() + 1., 6.)
}
fn groove(
    surface: SurfaceMesh,
    points_mm: Vec<Vec3>,
    depth: f64,
    width_error: f64,
) -> MultiaxisContourOperation {
    MultiaxisContourOperation {
        id: "groove".into(),
        tool: "tool".into(),
        surface,
        part: None,
        curves: vec![ContactCurve {
            points_mm,
            normals: None,
        }],
        depth_mm: Some(depth),
        width_error_mm: Some(width_error),
        axis: lead(0., 0.),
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
        spindle_rpm: 20000.,
        work_offset: 1,
        tool_number: 1,
        length_register: 1,
        coolant: Coolant::Off,
    }
}
fn cut_groove(op: MultiaxisContourOperation, tool: &ToolAssembly, stock: &Stock) -> Run {
    let plan = op
        .plan(tool, stock.spec(), Some(stock), START, 1, &NEVER)
        .unwrap();
    drain(plan, stock)
}
#[track_caller]
fn no_groove(op: MultiaxisContourOperation, tool: &ToolAssembly, stock: &Stock) -> String {
    op.plan(tool, stock.spec(), Some(stock), START, 1, &NEVER)
        .err()
        .expect("the groove should be refused")
}
/// Whether a V-bit of half angle `half` (radians) and tip radius `flat`,
/// written out here, holds a point at one of these places.
fn cut_away(p: Vec3, poses: &[(Vec3, Vec3)], half: f64, flat: f64) -> bool {
    poses.iter().any(|(tip, axis)| {
        let d = step(p, *tip, -1.);
        let h = dot(d, *axis);
        h >= 0. && size(step(d, *axis, -h)) <= flat + h * half.tan()
    })
}
/// How far from a point the surface is cut away: `at(s)` is the surface `s`
/// to one side of it.
fn edge(poses: &[(Vec3, Vec3)], half: f64, flat: f64, at: impl Fn(f64) -> Vec3) -> f64 {
    let mut s = 0.;
    while s < 2. && cut_away(at(s), poses, half, flat) {
        s += 0.001;
    }
    // Nothing is cut again farther out.
    let mut on = s + 0.02;
    while on < 2. {
        assert!(!cut_away(at(on), poses, half, flat), "cut at {on}, edge {s}");
        on += 0.02;
    }
    s
}
fn flat_face() -> SurfaceMesh {
    plate(20., [-5., 5.])
}

#[test]
fn a_groove_in_a_flat_face_is_as_deep_and_wide_as_its_point_makes_it() {
    // 90 degrees, 0.4 deep: 0.8 wide. A flat of 0.2 adds that much.
    let stock = block([-10., -5., -5.], [10., 5., 0.]);
    for (tip, width) in [(0., 0.8), (0.2, 1.)] {
        let line = vec![[-8., 0., 0.], [8., 0., 0.]];
        let bit = point(90., tip);
        let run = cut_groove(groove(flat_face(), line, 0.4, 0.05), &bit, &stock);
        assert_travel(&run, &bit, &stock);
        assert_eq!(cuts(&run).count(), 1);
        for ((at, axis), x) in places(cuts(&run).next().unwrap(), 1).into_iter().zip([-8., 8.]) {
            assert!(size(step(at, [x, 0., -0.4], -1.)) < 1e-9, "{at:?}");
            assert!(degrees_between(axis, [0., 0., 1.]) < 1e-9);
        }
        let found = &run.report["groove"];
        for k in 0..2 {
            assert!((found["width_mm"][k].as_f64().unwrap() - width).abs() < 1e-9, "{found}");
        }
        assert!(found["depth_off_mm"].as_f64().unwrap() < 1e-9);
        assert!(found["edge_off_mm"].as_f64().unwrap() < 1e-9);
        // The plunge goes down the tool's axis into the groove at its feed.
        let plunge = run.motions.iter().find(|m| m.kind == MoveKind::Plunge).unwrap();
        assert_eq!(plunge.feed_mm_min, Some(200.));
        assert!(size(step(plunge.curve.end(), [-8., 0., -0.4], -1.)) < 1e-9);
    }
}

#[test]
fn a_groove_over_a_dome_keeps_its_depth_and_width_square_to_it() {
    // Sphere 20, 60 degrees, 0.4 deep, along the sphere's cut by the plane
    // y = 0.1 z: the tip runs 19.6 from the centre with the axis through it.
    let (rho, depth, half) = (20., 0.4, 30f64.to_radians());
    let surface = cap(rho, 36, 0.4);
    let slack = surface.surface_error_mm + 0.005;
    let on = |a: f64| unit([a.sin(), 0.1 * a.cos(), a.cos()]).map(|v| v * rho);
    let line: Vec<Vec3> = (0..=60).map(|k| on(-0.3 + 0.01 * k as f64)).collect();
    let stock = block([-9., -9., 15.], [9., 9., 20.5]);
    let bit = point(60., 0.);
    let run = cut_groove(groove(surface, line, depth, 0.03), &bit, &stock);
    assert_travel(&run, &bit, &stock);
    let poses = every_place(&run);
    for (tip, axis) in &poses {
        assert!((size(*tip) - (rho - depth)).abs() <= slack, "{}", size(*tip));
        assert!(degrees_between(*axis, *tip) < 1., "{}", degrees_between(*axis, *tip));
    }
    // A cone of 30 degrees from 19.6 meets the sphere of 20 where
    // x = (z - 19.6) tan 30 and x^2 + z^2 = 400: 0.2302 from the middle.
    let (t, d) = (half.tan(), rho - depth);
    let z = (t * t * d + (rho * rho * (1. + t * t) - t * t * d * d).sqrt()) / (1. + t * t);
    let exact = rho * ((z - d) * t / rho).asin();
    assert!((exact - 0.2302).abs() < 1e-4, "{exact}");
    for k in -4..=4 {
        let a = 0.05 * k as f64;
        let p = on(a);
        let along = unit(step(on(a + 1e-4), on(a - 1e-4), -1.));
        let left = cross(unit(p), along);
        for side in [1., -1.] {
            let found = edge(&poses, half, 0., |s| {
                let (sin, cos) = (s / rho).sin_cos();
                step(p.map(|v| v * cos), left, side * rho * sin)
            });
            // The mesh's and the path's error widen it by tan 30 of theirs,
            // and shift it by the path's.
            assert!((found - exact).abs() < 0.012, "{found} at {a}, not {exact}");
        }
    }
    let found = &run.report["groove"];
    assert!(found["depth_off_mm"].as_f64().unwrap() <= slack);
    assert!((found["width_mm"][0].as_f64().unwrap() - 0.8 * t).abs() < 1e-9);
}

/// The side of a bar of radius `r` about Y, or of a trough of it, its top or
/// its floor at z = 0.
fn round_face(r: f64, sign: f64) -> SurfaceMesh {
    // Cells of 0.05 across: a facet's middle is 0.05^2 / 8 r off.
    let at = |x: f64, y: f64| {
        let a = x / r;
        [r * a.sin(), 4. * y, sign * r * (a.cos() - 1.)]
    };
    patch(80, 2., 1.5 * 0.05 * 0.05 / (8. * r), at)
}

#[test]
fn a_face_that_bends_across_the_groove_counts_against_its_width() {
    // 90 degrees, 0.5 deep in a bar of radius 5: the cone from (0, 4.5) meets
    // the circle at x = z - 4.5, x^2 + z^2 = 25: x = 0.4772, 0.0228 nearer
    // than in a flat face. In a trough z = 5 - sqrt(25 - x^2) and
    // x = z + 0.5: 0.0280 farther.
    let stock = block([-2., -8., -5.], [2., 8., 1.]);
    let bit = point(90., 0.);
    let line = vec![[0., -7., 0.], [0., 7., 0.]];
    let on = |sign: f64| {
        move |x: f64| {
            let a = x / 5.;
            [5. * a.sin(), 0., sign * 5. * (a.cos() - 1.)]
        }
    };
    for (sign, off, said) in [(1., -0.0228, "nearer"), (-1., 0.028, "farther")] {
        let tight = groove(round_face(5., sign), line.clone(), 0.5, 0.02);
        let e = no_groove(tight, &bit, &stock);
        assert!(e.contains("bends across the groove") && e.contains(said), "{e}");
        assert!(e.contains("width_error_mm of at least"), "{e}");
        let wide = groove(round_face(5., sign), line.clone(), 0.5, 0.05);
        let run = cut_groove(wide, &bit, &stock);
        let told = run.report["groove"]["edge_off_mm"].as_f64().unwrap();
        assert!((told - f64::abs(off)).abs() < 1e-3, "{told}");
        let poses = every_place(&run);
        for side in [1., -1.] {
            let s = edge(&poses, 45f64.to_radians(), 0., |s| on(sign)(side * s));
            let x = 5. * (s / 5.).sin();
            assert!((x - (0.5 + off)).abs() < 0.003, "{x} for {sign}");
        }
    }
}

#[test]
fn a_leaning_point_leaves_the_groove_the_report_says() {
    // Leading by 15 degrees and tilting 10 to the left, with a small flat:
    // the left flank lies flatter, so the groove is wider there.
    let stock = block([-10., -5., -5.], [10., 5., 0.]);
    let bit = point(60., 0.1);
    let mut op = groove(flat_face(), vec![[-8., 0., 0.], [8., 0., 0.]], 0.5, 0.04);
    op.axis = lead(15., 10.);
    let run = cut_groove(op, &bit, &stock);
    let poses = every_place(&run);
    let half = 30f64.to_radians();
    // The lowest point of the tool is its flat's edge, at the depth.
    for (tip, axis) in &poses {
        let lean = degrees_between(*axis, [0., 0., 1.]).to_radians();
        assert!((lean.cos() - 15f64.to_radians().cos() * 10f64.to_radians().cos()).abs() < 1e-9);
        assert!((tip[2] - 0.05 * lean.sin() + 0.5).abs() < 1e-9, "{tip:?}");
    }
    let [left, right] = [1., -1.].map(|side| edge(&poses, half, 0.05, |s| [0., side * s, 0.]));
    assert!(left > right + 0.1, "{left} {right}");
    let told = run.report["groove"]["width_mm"][0].as_f64().unwrap();
    assert!((left + right - told).abs() < 0.004, "{left} + {right}, not {told}");
}

#[test]
fn a_groove_that_winds_round_a_bar_keeps_both_its_edges() {
    // 45 degrees round a bar of radius 5: the normal turns about the curve by
    // 1/10 rad a mm, so the point goes from one side of a straight move to
    // the other. With 60 degrees and 0.4 deep each edge is 0.2309 off in a
    // flat face; the bar bends by 1/10 across the curve, which brings it
    // 0.2309^2 tan 30 / 20 = 0.0015 nearer.
    let on = |u: f64, v: f64| {
        let a = u / 5.;
        [5. * a.sin(), v, 5. * (a.cos() - 1.)]
    };
    let line: Vec<Vec3> = (0..=60)
        .map(|k| on(-1.5 + 0.05 * k as f64, -1.5 + 0.05 * k as f64))
        .collect();
    let stock = block([-2., -8., -5.], [2., 8., 1.]);
    let bit = point(60., 0.);
    let run = cut_groove(groove(round_face(5., 1.), line, 0.4, 0.03), &bit, &stock);
    let poses = every_place(&run);
    let half = 30f64.to_radians();
    for k in -8..=8 {
        let at = 0.15 * k as f64;
        for side in [1., -1.] {
            let found = edge(&poses, half, 0., |s| {
                let aside = side * s * std::f64::consts::FRAC_1_SQRT_2;
                on(at + aside, at - aside)
            });
            // The path's error moves it by itself and by tan 30 of it, the
            // steps between the places and along the surface by 0.002.
            assert!((found - 0.2294).abs() < 0.012, "{found} at {at}");
        }
    }
}

#[test]
fn a_groove_goes_round_a_corner_as_wide_as_before_it() {
    // Leading or not, 60 degrees and 0.4 deep: 0.4 cot(t) to either side,
    // cos t = sin 30 / cos(lead).
    let stock = block([-10., -5., -5.], [10., 5., 0.]);
    let bit = point(60., 0.);
    let half = 30f64.to_radians();
    for (leading, wide) in [(0., 0.230_94), (15., 0.241_99)] {
        let corner = vec![[-5., 0., 0.], [0., 0., 0.], [0., 4., 0.]];
        let mut op = groove(flat_face(), corner, 0.4, 0.05);
        op.axis = lead(leading, 0.);
        let run = cut_groove(op, &bit, &stock);
        assert_eq!(run.report["unreached"], 0);
        assert_eq!(run.report["cuts"], 1);
        let poses = every_place(&run);
        for side in [1., -1.] {
            let first = edge(&poses, half, 0., |s| [-2.5, side * s, 0.]);
            let second = edge(&poses, half, 0., |s| [side * s, 2., 0.]);
            for found in [first, second] {
                assert!((found - wide).abs() < 0.003, "{found}, not {wide}");
            }
        }
        // Turning toward +Y at the corner cuts nothing beyond the outer edge.
        for k in 0..=20 {
            let p = [-0.5 + 0.025 * k as f64, -0.3, 0.];
            assert!(!cut_away(p, &poses, half, 0.), "{p:?}");
        }
    }
}

#[test]
fn a_groove_cuts_the_surface_and_nothing_else_of_the_part() {
    let stock = block([-10., -5., -5.], [10., 5., 5.]);
    let bit = point(90., 0.);
    let line = vec![[-8., 0., 0.], [8., 0., 0.]];
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| [[a, b, c], [a, c, d]];
    let wall = |y: f64| quad([10., y, 0.], [-10., y, 0.], [-10., y, 5.], [10., y, 5.]);
    let beside = |y: f64| {
        let mut op = groove(flat_face(), line.clone(), 0.4, 0.05);
        op.part = Some(mesh(wall(y).to_vec(), 0.));
        op
    };
    // Inside the groove, and where the cone above it, 2.4 wide 2 mm up, is.
    for y in [0.3, 2.] {
        let e = no_groove(beside(y), &bit, &stock);
        assert!(e.contains("into the part beside the groove"), "{y}: {e}");
    }
    // Clear of the 6 mm cutter by 0.2, and its shank keeps 0.5.
    let e = no_groove(beside(3.2), &bit, &stock);
    assert!(e.contains("nearer than its clearance"), "{e}");
    cut_groove(beside(3.6), &bit, &stock);

    // A sheet of 0.2 under a groove of 0.4: its far side is no surface.
    let mut thin = groove(flat_face(), line.clone(), 0.4, 0.05);
    let under = quad(
        [-10., -5., -0.2],
        [-10., 5., -0.2],
        [10., 5., -0.2],
        [10., -5., -0.2],
    );
    thin.part = Some(mesh(under.to_vec(), 0.));
    let e = no_groove(thin, &bit, &stock);
    assert!(e.contains("into the part beside the groove"), "{e}");

    // The edge of a wedge, 45 degrees between the surface and the face under
    // it: 0.35 from the edge that face is 0.35 deep. A slender point, 0.2309
    // to either side, comes out through it with the edge still standing. A
    // blunt one opens the edge itself, 0.4767 to either side.
    let edge_of = |bit: &ToolAssembly| {
        let mut op = groove(plate(20., [-5., 0.35]), line.clone(), 0.4, 0.05);
        let under = quad(
            [-20., -4.65, -5.],
            [-20., 0.35, 0.],
            [20., 0.35, 0.],
            [20., -4.65, -5.],
        );
        op.part = Some(mesh(under.to_vec(), 0.));
        op.plan(bit, stock.spec(), Some(&stock), START, 1, &NEVER)
    };
    let e = edge_of(&point(60., 0.))
        .err()
        .expect("the wedge is thinner than the groove is deep");
    assert!(e.contains("into the part beside the groove"), "{e}");
    let blunt = point(100., 0.);
    let run = drain(edge_of(&blunt).unwrap(), &stock);
    assert_eq!(cuts(&run).count(), 1);

    // Out at both ends of the part, through its upright sides.
    let across = vec![[-10., 0., 0.], [10., 0., 0.]];
    let mut out = groove(plate(10., [-5., 5.]), across, 0.4, 0.05);
    let mut sides = vec![];
    for (x, y) in [(10., 5.), (-10., -5.)] {
        sides.extend(quad([x, -y, -5.], [x, y, -5.], [x, y, 0.], [x, -y, 0.]));
    }
    out.part = Some(mesh(sides, 0.));
    let run = cut_groove(out, &bit, &stock);
    assert_eq!(cuts(&run).count(), 1);
}

/// The two ends of a bar whose top is 20 long and `z = 0`, leaning under it:
/// `back` in for each mm down, 5 mm down.
fn leaning_ends(back: f64) -> Vec<[Vec3; 3]> {
    let mut ends = vec![];
    for x in [10., -10.] {
        // Counterclockwise from outside: from below, beyond the end.
        let (y, low) = (5. * f64::signum(x), x - 5. * back * f64::signum(x));
        let [a, b, c, d] = [[low, -y, -5.], [low, y, -5.], [x, y, 0.], [x, -y, 0.]];
        ends.extend([[a, b, c], [a, c, d]]);
    }
    ends
}

#[test]
fn a_groove_runs_out_over_a_side_that_leans_under_farther_than_its_point() {
    // 60 degrees, 0.4 deep, out at both ends over sides that lean 45 degrees
    // under: the point is through them 0.4 before the edge.
    let stock = block([-10., -5., -5.], [10., 5., 0.]);
    let bit = point(60., 0.);
    let half = 30f64.to_radians();
    let op = |line: Vec<Vec3>, side: Vec<[Vec3; 3]>| {
        let mut op = groove(plate(10., [-5., 5.]), line, 0.4, 0.05);
        op.part = Some(mesh(side, 0.));
        op
    };
    let out = |x: f64| vec![[-10., 0., 0.], [x, 0., 0.]];
    for leading in [0., 10., -10.] {
        let mut led = op(out(10.), leaning_ends(1.));
        led.axis = lead(leading, 0.);
        let run = cut_groove(led, &bit, &stock);
        assert_eq!((cuts(&run).count(), &run.report["unreached"]), (1, &0.into()));
        // The opening in each side is the groove's own section: at every
        // height all of it is gone but for the width's error, nothing beside
        // it is, and so none of the edge is left over what is open.
        let poses = every_place(&run);
        let wide = run.report["groove"]["width_mm"][0].as_f64().unwrap() / 2.;
        for end in [1., -1.] {
            for k in 0..=40 {
                let z = -0.01 * f64::from(k);
                let there = wide * (1. + z / 0.4);
                for j in 0..=60 {
                    let y = 0.005 * f64::from(j);
                    for side in [1., -1.] {
                        let p = [end * (10. + z), side * y, z];
                        let gone = cut_away(p, &poses, half, 0.);
                        if y < there - 0.05 {
                            assert!(gone, "{leading}: {p:?} stands");
                        } else if y > there + 0.003 {
                            assert!(!gone, "{leading}: {p:?} is cut");
                        }
                    }
                }
            }
        }
    }
    // The same out of a bend of radius 30 that comes to the edge square, in
    // short moves: the side is come through by several of them.
    let bend = (0..=50).map(|k| {
        let x = 0.2 * f64::from(k) - 10.;
        [10. + x, 30. - (900. - x * x).sqrt(), 0.]
    });
    let run = cut_groove(op(bend.collect(), leaning_ends(1.)), &bit, &stock);
    assert!(cuts(&run).count() > 5);
    let poses = every_place(&run);
    for k in 0..=40 {
        let z = -0.01 * f64::from(k);
        let there = (0.4 + z) * half.tan();
        for y in (-60..=60).map(|j| 0.005 * f64::from(j)) {
            let gone = cut_away([10. + z, y, z], &poses, half, 0.);
            if y.abs() < there - 0.05 {
                assert!(gone, "{y} at {z} stands");
            } else if y.abs() > there + 0.015 {
                assert!(!gone, "{y} at {z} is cut");
            }
        }
    }

    // As far from the edge as the point is through nothing.
    cut_groove(op(out(9.), leaning_ends(1.)), &bit, &stock);

    // Short of the edge it would leave it standing over the hole.
    // (From 9.77 on the middle of the edge goes, and its corners stand.)
    for x in [9.6, 9.75, 9.85] {
        let e = no_groove(op(out(x), leaning_ends(1.)), &bit, &stock);
        assert!(e.contains("with the edge over that place left standing"), "{x}: {e}");
        // Left out, the groove ends before the side is come through.
        let line = (0..=80).map(|k| [-4. + (x + 4.) * f64::from(k) / 80., 0., 0.]);
        let mut some = op(line.collect(), leaning_ends(1.));
        some.unreachable = Unreachable::Leave;
        let run = cut_groove(some, &bit, &stock);
        assert!(run.report["unreached"].as_u64().unwrap() > 0);
        let poses = every_place(&run);
        let far = poses.iter().map(|(tip, _)| tip[0]).fold(-4., f64::max);
        assert!(far > 0., "cut only to {far} of {x}");
        for k in 0..=40 {
            let z = -0.01 * f64::from(k);
            assert!(!cut_away([10. + z, 0., z], &poses, half, 0.), "{x}: {z}");
        }
    }
    // Askew to it one corner of the groove would stand.
    let askew = vec![[0., -4., 0.], [10., 4., 0.]];
    let e = no_groove(op(askew, leaning_ends(1.)), &bit, &stock);
    assert!(e.contains("left standing"), "{e}");
    // A side all but lying down is the far side of a thin part.
    let e = no_groove(op(out(10.), leaning_ends(2.)), &bit, &stock);
    assert!(e.contains("into the part beside the groove") && !e.contains("standing"), "{e}");

    // What stands under the side is not the groove's: a web that comes up to
    // it 0.3 deep, where the point is 0.4.
    let mut web = leaning_ends(1.);
    for (x, y) in [(9.7, 1.), (9.6, -1.)] {
        let top = x - 10.;
        web.extend([
            [[x, -y, -5.], [x, y, -5.], [x, y, top]],
            [[x, -y, -5.], [x, y, top], [x, -y, top]],
        ]);
    }
    let e = no_groove(op(out(10.), web), &bit, &stock);
    assert!(e.contains("into the part beside the groove") && !e.contains("standing"), "{e}");
}

#[test]
fn what_makes_no_groove_is_refused_by_name() {
    let stock = block([-10., -5., -5.], [10., 5., 0.]);
    let line = vec![[-8., 0., 0.], [8., 0., 0.]];
    let op = || groove(flat_face(), line.clone(), 0.4, 0.05);
    let bit = point(90., 0.);
    let changed = |change: &dyn Fn(&mut MultiaxisContourOperation)| {
        let mut op = op();
        change(&mut op);
        no_groove(op, &bit, &stock)
    };
    for (e, said) in [
        (changed(&|op| op.width_error_mm = None), "needs width_error_mm"),
        (changed(&|op| op.depth_mm = None), "give its depth_mm"),
        // Not under the surface at all, or deeper than the cone is high.
        (changed(&|op| op.depth_mm = Some(0.005)), "must be more than path_error_mm"),
        (changed(&|op| op.depth_mm = Some(2.99)), "as deep as the cutter's point reaches"),
        // An error as wide as the groove says nothing of it.
        (changed(&|op| op.width_error_mm = Some(0.4)), "less than half the groove's width"),
        (changed(&|op| op.stock_to_leave_mm = 0.1), "no stock_to_leave_mm"),
        (changed(&|op| op.rest_threshold_mm = Some(0.1)), "no rest_threshold_mm"),
        (changed(&|op| op.link_within_mm = Some(1.)), "no link_within_mm"),
        (
            changed(&|op| op.curves[0].normals = Some(vec![[0., 0., 1.]; 2])),
            "no normals of their own",
        ),
        // Half the point is 45 degrees: at 44 its side all but lies down.
        (changed(&|op| op.axis = lead(44., 0.)), "would lie on the surface"),
        (no_groove(op(), &ball(), &stock), "with a pointed cutter"),
    ] {
        assert!(e.contains(said), "{said}: {e}");
    }
    // A slender point leaning across by more than half its angle.
    let mut leaning = op();
    leaning.axis = lead(0., 20.);
    let e = no_groove(leaning, &point(30., 0.), &stock);
    assert!(e.contains("would lean under the surface"), "{e}");

    // Without a depth a point is set on nothing, and the refusal says what
    // to do.
    let mut on_it = op();
    (on_it.depth_mm, on_it.width_error_mm) = (None, None);
    let e = no_groove(on_it, &bit, &stock);
    assert!(e.contains("MultiaxisContour with depth_mm"), "{e}");
}
