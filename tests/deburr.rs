//! Deburr (#11, #92, #93, #94): horizontal edges broken with a chamfer,
//! ball-end or bull-nose mill, next to vertical or drafted walls; sloped
//! edges with a ball; every listed convex edge accounted for; and nothing
//! else touched. The checks here are independent of the planner: a dense
//! penetration oracle built from the tool assembly's own radius profile and
//! sampled points of the part, and the stock's actual heights.
use camlib::{
    deburr::{DeburrLevel, DeburrOperation, DeburrPlan},
    motion::{Coolant, Curve, Event, Motion, MoveKind, ProgramValidator, Vec3},
    planar::{Boundary, Component, PlanarRegion},
    stock::{Stock, StockSpec, SweepOptions},
    surface::SurfaceMesh,
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};
use std::sync::atomic::AtomicBool;

fn chamfer_mill() -> ToolAssembly {
    ToolAssembly {
        id: "c90".into(),
        cutter: Cutter {
            id: "c90".into(),
            name: String::new(),
            shape: CutterShape::Chamfer {
                included_angle_rad: std::f64::consts::FRAC_PI_2,
                tip_diameter_mm: 0.2,
            },
            diameter_mm: 6.,
            cutting_length_mm: 4.,
            overall_length_mm: 50.,
            shank_diameter_mm: 6.,
            flutes: 2,
            center_cutting: true,
            material: "carbide".into(),
            neck: None,
        },
        stickout_mm: 20.,
        gauge_length_mm: 60.,
        holders: vec![HolderSection {
            z_min_mm: 20.,
            z_max_mm: 60.,
            radius_min_mm: 8.,
            radius_max_mm: 16.,
        }],
    }
}

/// A ball-end (corner radius = radius) or bull-nose mill of diameter 4.
fn round_end(corner: Option<f64>) -> ToolAssembly {
    let mut t = chamfer_mill();
    t.id = "b4".into();
    t.cutter.id = "b4".into();
    t.cutter.shape = match corner {
        None => CutterShape::Ball,
        Some(corner_radius_mm) => CutterShape::Bull { corner_radius_mm },
    };
    t.cutter.diameter_mm = 4.;
    t.cutter.shank_diameter_mm = 4.;
    t.cutter.cutting_length_mm = 8.;
    t
}

fn end_mill() -> ToolAssembly {
    let mut t = chamfer_mill();
    t.id = "em6".into();
    t.cutter.id = "em6".into();
    t.cutter.shape = CutterShape::Flat;
    t.cutter.cutting_length_mm = 14.;
    t
}

/// The 12 triangles of an axis-aligned box.
fn cuboid(lo: Vec3, hi: Vec3) -> Vec<[Vec3; 3]> {
    let p = |x: usize, y: usize, z: usize| {
        [
            if x == 0 { lo[0] } else { hi[0] },
            if y == 0 { lo[1] } else { hi[1] },
            if z == 0 { lo[2] } else { hi[2] },
        ]
    };
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| vec![[a, b, c], [a, c, d]];
    [
        quad(p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)),
        quad(p(0, 0, 0), p(0, 1, 0), p(1, 1, 0), p(1, 0, 0)),
        quad(p(0, 0, 0), p(1, 0, 0), p(1, 0, 1), p(0, 0, 1)),
        quad(p(0, 1, 0), p(0, 1, 1), p(1, 1, 1), p(1, 1, 0)),
        quad(p(0, 0, 0), p(0, 0, 1), p(0, 1, 1), p(0, 1, 0)),
        quad(p(1, 0, 0), p(1, 1, 0), p(1, 1, 1), p(1, 0, 1)),
    ]
    .concat()
}

fn mesh(triangles: Vec<[Vec3; 3]>) -> SurfaceMesh {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: std::sync::Arc::new(triangles),
        surface_error_mm: 0.,
        source: serde_json::json!({}),
    }
}

fn rect(lo: [f64; 2], hi: [f64; 2]) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "face".into(),
        boundary_error_mm: 0.,
        components: vec![Component {
            outer: Boundary {
                vertices: vec![
                    [lo[0], lo[1], 0.],
                    [hi[0], lo[1], 0.],
                    [hi[0], hi[1], 0.],
                    [lo[0], hi[1], 0.],
                ],
            },
            holes: vec![],
        }],
        source: serde_json::json!({}),
    }
}

fn spec(top: f64) -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [40., 30., top],
        cell_size_mm: 0.1,
        max_cells: 1 << 22,
    }
}

fn operation(surface: SurfaceMesh, levels: Vec<DeburrLevel>) -> DeburrOperation {
    DeburrOperation {
        id: "deburr".into(),
        tool: "c90".into(),
        surface,
        levels,
        edges: vec![],
        width_mm: Some(0.5),
        break_radius_mm: None,
        tip_clearance_mm: 0.3,
        clearance_z_mm: 70.,
        cutting_sense: "climb".into(),
        feed_mm_min: 600.,
        plunge_mm_min: 200.,
        boundary_tolerance_mm: 0.01,
        tolerance_mm: 1e-5,
        spindle_rpm: 10000.,
        work_offset: 1,
        tool_number: 2,
        length_register: 2,
        coolant: Coolant::Flood,
        retract_z_mm: None,
        feed_z_mm: None,
        limits: None,
    }
}

/// Cuts straight moves through the stock with the flat end mill.
fn machine(stock: &mut Stock, start: Vec3, path: &[Vec3]) {
    let em = end_mill();
    let mut position = start;
    for (i, end) in path.iter().enumerate() {
        let m = Motion {
            id: i as u64 + 1,
            operation: "rough".into(),
            tool: "em6".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: position,
                end: *end,
            },
            feed_mm_min: Some(500.),
            axis: Default::default(),
        };
        commit(stock, &em, &m);
        position = *end;
    }
}

fn commit(stock: &mut Stock, tool: &ToolAssembly, motion: &Motion) {
    let t = tool.prepare().unwrap();
    let d = stock
        .preview_sweep(
            &t,
            motion,
            1.,
            SweepOptions::default(),
            &AtomicBool::new(false),
        )
        .unwrap();
    stock.apply_delta(&d).unwrap();
}

/// Height of the lowest tool surface above the tip at radius `r`, from the
/// assembly's own radius profile (non-decreasing upward for this tool).
fn tool_height(t: &camlib::tool::PreparedAssembly, gauge: f64, r: f64) -> Option<f64> {
    if t.radius_at(gauge).unwrap().radius_mm < r {
        return None;
    }
    let (mut lo, mut hi) = (0., gauge);
    for _ in 0..50 {
        let m = (lo + hi) / 2.;
        if t.radius_at(m).unwrap().radius_mm >= r {
            hi = m
        } else {
            lo = m
        }
    }
    Some(hi)
}

/// Dense sample points of the part's surface.
fn samples(triangles: &[[Vec3; 3]], spacing: f64) -> Vec<Vec3> {
    let mut out = vec![];
    for t in triangles {
        let edge = |a: Vec3, b: Vec3| (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2]);
        let n = ((edge(t[0], t[1]).max(edge(t[1], t[2])).max(edge(t[2], t[0]))) / spacing).ceil()
            as usize;
        for i in 0..=n {
            for j in 0..=n - i {
                let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                out.push(std::array::from_fn(|k| {
                    (1. - u - v) * t[0][k] + u * t[1][k] + v * t[2][k]
                }));
            }
        }
    }
    out
}

/// Every sampled part point the tool reaches below its surface must lie in
/// the break zone of the level being cut: on the face within the width of its
/// boundary, or on the wall below the edge down to the break depth.
#[allow(clippy::too_many_arguments)]
fn assert_only_breaks(
    tool: &ToolAssembly,
    motions: &[Motion],
    points: &[Vec3],
    face: ([f64; 2], [f64; 2]),
    z_e: f64,
    width: f64,
    depth: f64,
    tip_z: f64,
) {
    let inset = |q: Vec3| {
        let (lo, hi) = face;
        let dx = (q[0] - lo[0]).min(hi[0] - q[0]);
        let dy = (q[1] - lo[1]).min(hi[1] - q[1]);
        dx.min(dy)
    };
    let slack = 0.02;
    let prepared_tool = tool.prepare().unwrap();
    let reach = prepared_tool
        .radius_at(tool.gauge_length_mm)
        .unwrap()
        .radius_mm;
    for m in motions.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let prepared = m.curve.prepare(1e-5).unwrap();
        let n = (prepared.length_mm() / 0.2).ceil().max(1.) as usize;
        for i in 0..=n {
            let p = prepared.position(i as f64 / n as f64).unwrap();
            if p[2] > tip_z + 1e-9 && m.kind == MoveKind::Cut {
                continue;
            }
            for q in points {
                let r = (q[0] - p[0]).hypot(q[1] - p[1]);
                if r > reach || q[2] <= p[2] {
                    continue;
                }
                let Some(h) = tool_height(&prepared_tool, tool.gauge_length_mm, r) else {
                    continue;
                };
                if q[2] - (p[2] + h) <= 1e-6 {
                    continue;
                }
                let on_face = (q[2] - z_e).abs() <= 1e-6 && inset(*q) <= width + slack;
                let on_wall =
                    q[2] <= z_e + 1e-6 && q[2] >= z_e - depth - slack && inset(*q).abs() <= slack;
                assert!(
                    on_face || on_wall,
                    "{:?} at {p:?} cuts the part at {q:?} outside the break",
                    m.kind
                );
            }
        }
    }
}

#[test]
fn block_top_edges_are_broken_all_round_and_nothing_else() {
    let part = cuboid([5., 5., 0.], [35., 25., 10.]);
    let spec = spec(10.);
    let mut stock = Stock::new(spec.clone()).unwrap();
    // The finished part: clear the ring around the block with a flat end mill.
    machine(
        &mut stock,
        [2., 2., 12.],
        &[
            [2., 2., 0.],
            [38., 2., 0.],
            [38., 28., 0.],
            [2., 28., 0.],
            [2., 2., 0.],
        ],
    );
    let tool = chamfer_mill();
    let op = operation(
        mesh(part.clone()),
        vec![DeburrLevel {
            regions: vec![rect([5., 5.], [35., 25.])],
            z_mm: 10.,
            broken_edges: vec![],
        }],
    );
    let cancel = AtomicBool::new(false);
    let mut plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    assert!(
        plan.report().skipped.is_empty(),
        "{:?}",
        plan.report().skipped
    );
    assert_eq!(plan.report().runs, 1);
    let depth = plan.report().wall_depth_mm;
    assert!(
        (depth - 0.5).abs() < 1e-9,
        "45 degrees: equal legs ({depth})"
    );
    let mut motions = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        commit(&mut stock, &tool, &m);
        motions.push(m);
    }
    plan.finish_report(&cancel).unwrap();
    // The program validates.
    let program = camlib::motion::Program {
        version: 1,
        id: "p".into(),
        revision: "1".into(),
        units: "mm".into(),
        frame: camlib::motion::WorkFrame::identity(),
        tolerance_mm: 1e-5,
        initial_position_mm: [0., 0., 70.],
        tools: vec![tool.clone()],
        events: vec![],
    };
    let mut events = plan.prefix_events();
    events.extend(motions.iter().map(|m| Event::Motion { motion: m.clone() }));
    ProgramValidator::new(&program, None)
        .unwrap()
        .consume(&events)
        .unwrap();
    // Independent: only the break is cut.
    let tip = motions
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(|m| m.curve.start()[2])
        .next()
        .unwrap();
    assert!((tip - (10. - 0.8)).abs() < 1e-9, "tip {tip}");
    assert_only_breaks(
        &tool,
        &motions,
        &samples(&part, 0.25),
        ([5., 5.], [35., 25.]),
        10.,
        0.5,
        depth,
        tip,
    );
    // Stock: the 45 degree break inside the width, untouched beyond it.
    let guard = 2. * spec.cell_size_mm;
    let mut broken = 0;
    for i in 0..stock.cells().len() {
        let q = stock.cell_center(i).unwrap();
        if !(5. < q[0] && q[0] < 35. && 5. < q[1] && q[1] < 25.) {
            continue;
        }
        let x = (q[0] - 5.).min(35. - q[0]).min(q[1] - 5.).min(25. - q[1]);
        let h = stock.cells()[i];
        if x > 0.5 + guard {
            assert_eq!(h.lower_mm, 10., "untouched at {q:?}");
        } else if x < 0.5 - guard {
            assert!(
                h.upper_mm <= 10. - (0.5 - x) + guard,
                "broken at {q:?}: {h:?}"
            );
            broken += 1;
        }
    }
    assert!(broken > 100);
}

#[test]
fn edge_against_a_rising_wall_is_skipped_and_reported() {
    // A step: low face [5,20]x[5,25] at Z6, tall block [20,35]x[5,25] to Z12.
    let mut part = cuboid([5., 5., 0.], [20., 25., 6.]);
    part.extend(cuboid([20., 5., 0.], [35., 25., 12.]));
    let tool = chamfer_mill();
    let op = operation(
        mesh(part.clone()),
        vec![DeburrLevel {
            regions: vec![rect([5., 5.], [20., 25.])],
            z_mm: 6.,
            broken_edges: vec![],
        }],
    );
    let spec = spec(12.);
    let cancel = AtomicBool::new(false);
    let mut plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    // The finished step: the ring around it to Z0, the low face to Z6.
    let mut stock = Stock::new(spec.clone()).unwrap();
    machine(
        &mut stock,
        // Half a cell into the walls, so the wall cells are certified cut.
        [2.05, 2.05, 14.],
        &[
            [2.05, 2.05, 0.],
            [37.95, 2.05, 0.],
            [37.95, 27.95, 0.],
            [2.05, 27.95, 0.],
            [2.05, 2.05, 0.],
            [2.05, 2.05, 14.],
        ],
    );
    // The low face as a pocket finish: every cell fully inside one sweep
    // (the pass along the tall wall trims it by 0.05).
    let mut face: Vec<Vec3> = vec![];
    for (i, y) in [5.4, 9.4, 13.4, 17.4, 21.4, 24.6].into_iter().enumerate() {
        let (a, b) = if i % 2 == 0 {
            (5.4, 17.05)
        } else {
            (17.05, 5.4)
        };
        face.extend([[a, y, 6.], [b, y, 6.]]);
    }
    face.extend([
        [5.4, 5.4, 6.],
        [17.05, 5.4, 6.],
        [17.05, 24.6, 6.],
        [17.05, 24.6, 14.],
    ]);
    machine(&mut stock, [5.4, 5.4, 14.], &face);
    let report = plan.report();
    assert!(report.runs >= 1);
    // Only stretches at the rising wall are skipped, and all of it is.
    assert!(
        report.skipped_length_mm >= 20.,
        "{}",
        report.skipped_length_mm
    );
    // The shank over the flutes (radius 3) must stay clear of the wall at x =
    // 20, with two stock cell diagonals (0.28) of margin: nothing nearer
    // x < 16.6 skipped.
    for s in &report.skipped {
        assert!(s.from_mm[0] >= 16.6 && s.to_mm[0] >= 16.6, "{s:?}");
    }
    assert!(
        report.cut_length_mm > 2. * 12. + 20.,
        "{}",
        report.cut_length_mm
    );
    // Inside the tall block (x = 20.4, y 5..25) the edge is concave: nothing
    // to break. The front and back edges near the wall are convex but the
    // shank cannot reach them: unreachable, reported.
    assert!(
        (19.9..20.9).contains(&report.concave_length_mm),
        "{}",
        report.concave_length_mm
    );
    assert!(
        report.unreachable_length_mm > 4. && report.unreachable_length_mm < 10.,
        "{}",
        report.unreachable_length_mm
    );
    let depth = report.wall_depth_mm;
    let mut motions = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        commit(&mut stock, &tool, &m);
        motions.push(m);
    }
    plan.finish_report(&cancel).unwrap();
    let tip = motions
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(|m| m.curve.start()[2])
        .next()
        .unwrap();
    assert_only_breaks(
        &tool,
        &motions,
        &samples(&part, 0.25),
        ([5., 5.], [20., 25.]),
        6.,
        0.5,
        depth,
        tip,
    );
}

/// Runs a deburr plan to the end on `stock`, returning its motions.
fn run(plan: &mut DeburrPlan, tool: &ToolAssembly, stock: &mut Stock) -> Vec<Motion> {
    let cancel = AtomicBool::new(false);
    let mut motions = vec![];
    while let Some(m) = plan.next_motion_with_stock(stock, &cancel).unwrap() {
        commit(stock, tool, &m);
        motions.push(m);
    }
    plan.finish_report(&cancel).unwrap();
    motions
}

fn machined_block(spec: &StockSpec) -> Stock {
    let mut stock = Stock::new(spec.clone()).unwrap();
    machine(
        &mut stock,
        [2., 2., 12.],
        &[
            [2., 2., 0.],
            [38., 2., 0.],
            [38., 28., 0.],
            [2., 28., 0.],
            [2., 2., 0.],
        ],
    );
    stock
}

#[test]
fn ball_and_bull_nose_break_block_edges_as_a_cove_and_nothing_else() {
    let part = cuboid([5., 5., 0.], [35., 25., 10.]);
    let spec = spec(10.);
    let cancel = AtomicBool::new(false);
    // (corner, leg): a 4 mm ball (rc 2), a 4 mm bull-nose with a 1.5 corner.
    for (corner, leg) in [(None, 0.5), (Some(1.5), 0.6)] {
        let tool = round_end(corner);
        let rc = corner.unwrap_or(2.);
        let mut op = operation(
            mesh(part.clone()),
            vec![DeburrLevel {
                regions: vec![rect([5., 5.], [35., 25.])],
                z_mm: 10.,
                broken_edges: vec![],
            }],
        );
        op.tool = tool.id.clone();
        op.width_mm = Some(leg);
        let mut plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
        let report = plan.report();
        assert!(report.skipped.is_empty(), "{:?}", report.skipped);
        assert_eq!(report.runs, 1);
        assert_eq!(report.break_profile, "arc");
        assert_eq!(report.break_arc_radius_mm, Some(rc));
        // Equal legs: the corner circle's centre c out and c up.
        let c = ((2. * rc * rc - leg * leg).sqrt() - leg) / 2.;
        assert!((report.face_width_mm - leg).abs() < 1e-12);
        assert!((report.wall_depth_mm - leg).abs() < 1e-12);
        assert!(((rc * rc - c * c).sqrt() - c - leg).abs() < 1e-12);
        assert!((report.axis_offset_mm - (2. - rc + c)).abs() < 1e-12);
        let mut stock = machined_block(&spec);
        let motions = run(&mut plan, &tool, &mut stock);
        let tip = motions
            .iter()
            .find(|m| m.kind == MoveKind::Cut)
            .map(|m| m.curve.start()[2])
            .unwrap();
        assert!((tip - (10. + c - rc)).abs() < 1e-9, "tip {tip}");
        // Independent: only the break is cut (dense part samples against
        // the assembly's own radius profile).
        assert_only_breaks(
            &tool,
            &motions,
            &samples(&part, 0.25),
            ([5., 5.], [35., 25.]),
            10.,
            leg,
            leg,
            tip,
        );
        // Stock against the analytic cove: at inward distance x the
        // surface is z_e + c - sqrt(rc^2 - (x + c)^2) (the corner circle);
        // untouched beyond the leg.
        let guard = 2. * spec.cell_size_mm;
        let (mut broken, mut fillet_safe) = (0, true);
        for i in 0..stock.cells().len() {
            let q = stock.cell_center(i).unwrap();
            if !(5. < q[0] && q[0] < 35. && 5. < q[1] && q[1] < 25.) {
                continue;
            }
            let x = (q[0] - 5.).min(35. - q[0]).min(q[1] - 5.).min(25. - q[1]);
            let h = stock.cells()[i];
            if x > leg + guard {
                assert_eq!(h.lower_mm, 10., "untouched at {q:?}");
            } else if x < leg - guard {
                let cove = |x: f64| 10. + c - (rc * rc - (x + c) * (x + c)).max(0.).sqrt();
                // Cut at least to the cove at the cell's far side, and not
                // below it at the near side.
                assert!(h.upper_mm <= cove(x + 0.08) + 1e-6, "{q:?}: {h:?}");
                // Cells on the wall keep the roughing pass's conservative
                // lower bound (it touched them): only inner cells say how
                // deep the break went.
                if x > spec.cell_size_mm {
                    assert!(h.lower_mm >= cove(x - 0.08) - 1e-6, "{q:?}: {h:?}");
                }
                broken += 1;
                // The cove stays outside the reported fillet (rho): the
                // fillet surface at x is 10 - rho + sqrt(rho^2 - (rho - x)^2).
                let rho = report_fillet(&plan);
                let fillet = 10. - rho + (rho * rho - (rho - x).powi(2)).max(0.).sqrt();
                fillet_safe &= cove(x) >= fillet - 1e-9;
            }
        }
        assert!(broken > 100, "{broken}");
        assert!(fillet_safe);
    }
}

fn report_fillet(plan: &DeburrPlan) -> f64 {
    plan.report().fillet_radius_mm.unwrap()
}

#[test]
fn break_given_as_a_fillet_radius_stays_inside_that_fillet() {
    let part = cuboid([5., 5., 0.], [35., 25., 10.]);
    let spec = spec(10.);
    let cancel = AtomicBool::new(false);
    let tool = round_end(None);
    let mut op = operation(
        mesh(part.clone()),
        vec![DeburrLevel {
            regions: vec![rect([5., 5.], [35., 25.])],
            z_mm: 10.,
            broken_edges: vec![],
        }],
    );
    op.tool = tool.id.clone();
    op.width_mm = None;
    op.break_radius_mm = Some(0.8);
    let plan = DeburrPlan::prepare(op.clone(), &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    let report = plan.report();
    assert!(report.skipped.is_empty());
    let (rc, rho) = (2f64, 0.8f64);
    let c = rc / 2f64.sqrt() - rho * (1. - 1. / 2f64.sqrt());
    // The corner circle touches the fillet's: centres rc + rho apart.
    assert!((((c + rho) * 2f64.sqrt()) - (rc + rho)).abs() < 1e-12);
    assert!((report.fillet_radius_mm.unwrap() - rho).abs() < 1e-12);
    let leg = (rc * rc - c * c).sqrt() - c;
    assert!((report.face_width_mm - leg).abs() < 1e-12 && leg < rho);
    // Densely: the cove is never inside the fillet (no gouge against the
    // filleted part), and touches it.
    let mut closest = f64::INFINITY;
    for k in 0..=10000 {
        let x = leg * k as f64 / 10000.;
        let cove = c - (rc * rc - (x + c) * (x + c)).sqrt();
        let fillet = -rho + (rho * rho - (rho - x).powi(2)).sqrt();
        assert!(cove >= fillet - 1e-12, "x {x}: {cove} < {fillet}");
        closest = closest.min(cove - fillet);
    }
    assert!(closest < 1e-4, "{closest}");
    // Refusals: both sizes, neither, too large, and a chamfer mill's radius.
    for (width, radius, message) in [
        (Some(0.5), Some(0.8), "exactly one"),
        (None, None, "exactly one"),
        (Some(2.5), None, "corner radius"),
        (None, Some(5.), "1 + sqrt 2"),
        (Some(1.9), None, "tip_clearance_mm"),
    ] {
        let mut bad = op.clone();
        bad.width_mm = width;
        bad.break_radius_mm = radius;
        let error = DeburrPlan::prepare(bad, &tool, &spec, [0., 0., 70.], 1, &cancel)
            .err()
            .unwrap();
        assert!(error.contains(message), "{error}");
    }
    let mut chamfer = op.clone();
    chamfer.tool = "c90".into();
    let error = DeburrPlan::prepare(chamfer, &chamfer_mill(), &spec, [0., 0., 70.], 1, &cancel)
        .err()
        .unwrap();
    assert!(error.contains("ball-end and bull-nose"), "{error}");
    let mut flat = op;
    flat.tool = "em6".into();
    let error = DeburrPlan::prepare(flat, &end_mill(), &spec, [0., 0., 70.], 1, &cancel)
        .err()
        .unwrap();
    assert!(error.contains("chamfer mill"), "{error}");
}

/// A block whose side walls are drafted by `draft_deg` (the top smaller).
fn frustum(lo: [f64; 2], hi: [f64; 2], height: f64, draft_deg: f64) -> Vec<[Vec3; 3]> {
    let inset = height * draft_deg.to_radians().tan();
    let b = |x: usize, y: usize| [[lo[0], hi[0]][x], [lo[1], hi[1]][y], 0.];
    let t = |x: usize, y: usize| {
        [
            [lo[0] + inset, hi[0] - inset][x],
            [lo[1] + inset, hi[1] - inset][y],
            height,
        ]
    };
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| vec![[a, b, c], [a, c, d]];
    [
        quad(t(0, 0), t(1, 0), t(1, 1), t(0, 1)),
        quad(b(0, 0), b(0, 1), b(1, 1), b(1, 0)),
        quad(b(0, 0), b(1, 0), t(1, 0), t(0, 0)),
        quad(b(1, 0), b(1, 1), t(1, 1), t(1, 0)),
        quad(b(1, 1), b(0, 1), t(0, 1), t(1, 1)),
        quad(b(0, 1), b(0, 0), t(0, 0), t(0, 1)),
    ]
    .concat()
}

#[test]
fn drafted_walls_are_broken_to_the_requested_width_and_steep_ones_reported() {
    let cancel = AtomicBool::new(false);
    let tool = chamfer_mill();
    let spec = spec(10.);
    let (w, d) = (0.5, 0.1 + 0.3);
    // 5 degrees: broken all round. The 45 degree cone ends the break on the
    // wall at depth h = w / (tan 45 - tan 5).
    let draft = 5f64;
    let part = frustum([5., 5.], [35., 25.], 10., draft);
    let inset = 10. * draft.to_radians().tan();
    let (lo, hi) = ([5. + inset, 5. + inset], [35. - inset, 25. - inset]);
    let op = operation(
        mesh(part.clone()),
        vec![DeburrLevel {
            regions: vec![rect(lo, hi)],
            z_mm: 10.,
            broken_edges: vec![],
        }],
    );
    let mut plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    let report = plan.report();
    assert!(report.skipped.is_empty(), "{:?}", report.skipped);
    let t = draft.to_radians().tan();
    let h = w / (1. - t);
    let level = &report.level_details[0];
    assert!((level.max_wall_draft_deg - draft).abs() < 1e-9, "{level:?}");
    // The axis moves out so the break's lower edge keeps the tip clearance:
    // h tan(5) on a wall, and at the corners, where the drafted corner edge
    // leans out sqrt 2 times as far, up to w k / (1 - k), k = sqrt 2 tan 5.
    let k = 2f64.sqrt() * t;
    let x = level.axis_offset_mm;
    assert!(
        x >= d + h * t - 1e-9 && x <= d + w * k / (1. - k) + 1e-9,
        "{level:?}"
    );
    // The face width stays exact: the cone's radius at the face is x + w.
    assert!(
        (level.tip_z_mm - (10. - (x + w - 0.1))).abs() < 1e-9,
        "{level:?}"
    );
    // Unmachined stock: the oracle only looks at the part.
    let mut stock = Stock::new(spec.clone()).unwrap();
    let motions = run(&mut plan, &tool, &mut stock);
    // Independent: every part sample the assembly reaches below its surface
    // is on the face within the width, or on a wall above depth h.
    let prepared = tool.prepare().unwrap();
    let points = samples(&part, 0.25);
    let inside = |q: Vec3| {
        (q[0] - lo[0])
            .min(hi[0] - q[0])
            .min(q[1] - lo[1])
            .min(hi[1] - q[1])
    };
    let mut reached = 0;
    for m in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
        let prepared_curve = m.curve.prepare(1e-5).unwrap();
        let n = (prepared_curve.length_mm() / 0.2).ceil().max(1.) as usize;
        for i in 0..=n {
            let p = prepared_curve.position(i as f64 / n as f64).unwrap();
            for q in &points {
                let r = (q[0] - p[0]).hypot(q[1] - p[1]);
                let Some(height) = tool_height(&prepared, tool.gauge_length_mm, r) else {
                    continue;
                };
                if q[2] - (p[2] + height) <= 1e-6 {
                    continue;
                }
                reached += 1;
                let on_face = (q[2] - 10.).abs() <= 1e-6 && inside(*q) <= w + 0.02;
                let on_wall = q[2] < 10. && 10. - q[2] <= h + 0.02;
                // A drafted corner edge (where two walls meet, sqrt 2 tan 5
                // out) is broken down to w / (1 - k).
                let corner = (q[0] - lo[0]).min(hi[0] - q[0]) < -0.01
                    && (q[1] - lo[1]).min(hi[1] - q[1]) < -0.01;
                let on_wall =
                    on_wall || (corner && q[2] < 10. && 10. - q[2] <= w / (1. - k) + 0.02);
                assert!(on_face || on_wall, "{p:?} cuts the part at {q:?}");
            }
        }
    }
    assert!(reached > 100, "{reached}");
    // 50 degrees, beyond the cone's 45: reported with that reason, not cut.
    let part = frustum([5., 5.], [35., 25.], 2., 50.);
    let inset = 2. * 50f64.to_radians().tan();
    let op = operation(
        mesh(part),
        vec![DeburrLevel {
            regions: vec![rect([5. + inset, 5. + inset], [35. - inset, 25. - inset])],
            z_mm: 2.,
            broken_edges: vec![],
        }],
    );
    let plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    let report = plan.report();
    assert_eq!(report.runs, 0);
    assert!(!report.skipped.is_empty());
    assert!(
        report
            .skipped
            .iter()
            .all(|s| s.reason.contains("drafted too steeply")),
        "{:?}",
        report.skipped
    );
    assert_eq!(report.level_details[0].max_wall_draft_deg, 0.);
}

#[test]
fn a_declared_broken_edge_is_reported_as_already_broken() {
    // A rounded-over long edge, modelled as a quarter-cylinder fillet
    // (radius 1) between the top face (y <= 24) and the back wall (y = 25).
    let mut part = cuboid([5., 5., 0.], [35., 24., 10.]);
    part.extend(cuboid([5., 24., 0.], [35., 25., 9.]));
    let steps = 16;
    for i in 0..steps {
        let a = |k: usize| std::f64::consts::FRAC_PI_2 * k as f64 / steps as f64;
        let p = |x: f64, k: usize| [x, 24. + a(k).sin(), 9. + a(k).cos()];
        part.push([p(5., i), p(35., i), p(35., i + 1)]);
        part.push([p(5., i), p(35., i + 1), p(5., i + 1)]);
    }
    let cancel = AtomicBool::new(false);
    let tool = chamfer_mill();
    let op = operation(
        mesh(part),
        vec![DeburrLevel {
            regions: vec![rect([5., 5.], [35., 24.])],
            z_mm: 10.,
            broken_edges: vec![camlib::deburr::DeburrBrokenEdge {
                points: vec![[5., 24.], [35., 24.]],
                error_mm: 0.,
            }],
        }],
    );
    let plan = DeburrPlan::prepare(op, &tool, &spec(10.), [0., 0., 70.], 1, &cancel).unwrap();
    let report = plan.report();
    // The rounded edge (30 long, plus the path's corner arcs) counts as
    // broken; it is never cut, and not reported unreachable.
    assert!(
        report.already_broken_length_mm > 30.,
        "{}",
        report.already_broken_length_mm
    );
    assert!(
        report.unreachable_length_mm < 4.,
        "{}",
        report.unreachable_length_mm
    );
    assert!(report.cut_length_mm > 30. + 2. * 19. - 4. - 1.);
}

/// A prism 40 x 20 whose top slopes from Z `z0` at x = 0 to Z `z1` at x = 40.
fn sloped_prism(z0: f64, z1: f64) -> Vec<[Vec3; 3]> {
    let p = |x: f64, y: f64, top: bool| [x, y, if top { z0 + (z1 - z0) * x / 40. } else { 0. }];
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| vec![[a, b, c], [a, c, d]];
    [
        quad(
            p(0., 0., true),
            p(40., 0., true),
            p(40., 20., true),
            p(0., 20., true),
        ),
        quad(
            p(0., 0., false),
            p(0., 20., false),
            p(40., 20., false),
            p(40., 0., false),
        ),
        quad(
            p(0., 0., false),
            p(40., 0., false),
            p(40., 0., true),
            p(0., 0., true),
        ),
        quad(
            p(0., 20., false),
            p(0., 20., true),
            p(40., 20., true),
            p(40., 20., false),
        ),
        quad(
            p(0., 0., false),
            p(0., 0., true),
            p(0., 20., true),
            p(0., 20., false),
        ),
        quad(
            p(40., 0., false),
            p(40., 20., false),
            p(40., 20., true),
            p(40., 0., true),
        ),
    ]
    .concat()
}

#[test]
fn sloped_edges_are_broken_with_a_ball_and_every_listed_edge_is_accounted_for() {
    use camlib::deburr::DeburrEdge;
    let (z0, z1) = (16., 6.);
    let part = sloped_prism(z0, z1);
    let slope = ((z1 - z0) / 40f64).atan();
    // The top's outward normal (it falls toward +x), and the side walls'.
    let top = [-slope.sin(), 0., slope.cos()];
    let edge = |id: &str, kind: &str, a: Vec3, b: Vec3, normals: [Vec3; 2]| DeburrEdge {
        id: id.into(),
        kind: kind.into(),
        points: vec![a, b],
        error_mm: 0.,
        straight: true,
        normals,
        planar: [true, true],
 face_normals: vec![],
 face_heights: vec![],
height_distances: vec![],
    };
    let edges = vec![
        edge(
            "front",
            "sloped",
            [0., 0., z0],
            [40., 0., z1],
            [top, [0., -1., 0.]],
        ),
        edge(
            "back",
            "sloped",
            [0., 20., z0],
            [40., 20., z1],
            [top, [0., 1., 0.]],
        ),
        edge(
            "corner",
            "vertical",
            [0., 0., 0.],
            [0., 0., z0],
            [[-1., 0., 0.], [0., -1., 0.]],
        ),
        edge(
            "bottom",
            "horizontal",
            [0., 0., 0.],
            [40., 0., 0.],
            [[0., 0., -1.], [0., -1., 0.]],
        ),
    ];
    // Unmachined stock up to Z16 over the whole prism: flutes long enough
    // to reach the low end through it.
    let mut tool = round_end(None);
    tool.cutter.cutting_length_mm = 18.;
    let mut op = operation(mesh(part.clone()), vec![]);
    op.tool = tool.id.clone();
    op.edges = edges;
    let spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-4., -4., 0.],
        max_mm: [44., 24., 16.],
        cell_size_mm: 0.1,
        max_cells: 1 << 22,
    };
    let cancel = AtomicBool::new(false);
    let mut plan = DeburrPlan::prepare(op, &tool, &spec, [-4., -4., 70.], 1, &cancel).unwrap();
    let report = plan.report();
    let by_id = |id: &str| report.edges.iter().find(|e| e.id == id).unwrap();
    assert_eq!(report.edges.len(), 4);
    for id in ["front", "back"] {
        let e = by_id(id);
        // Broken whole, out through the end walls.
        assert_eq!((e.status, e.reasons.len()), ("cut", 0), "{e:?}");
    }
    // The ball's side breaks the corner down to its round end, over the stock's
    // bottom.
    let corner = by_id("corner");
    assert_eq!(corner.status, "partly cut");
    assert!((corner.cut_length_mm - 14.).abs() < 1e-3, "{corner:?}");
    assert!(corner.reasons[0].contains("round end"), "{corner:?}");
    assert_eq!(by_id("bottom").status, "skipped");
    assert!(by_id("bottom").reasons[0].contains("faces down"));
    let mut stock = Stock::new(spec.clone()).unwrap();
    let motions = run(&mut plan, &tool, &mut stock);
    // Independent: the 90 degree edges' ball centre runs s out along the
    // outward bisector, s = sqrt(R^2 - L^2 / 2) - L / sqrt(2); every part
    // sample the assembly reaches (its own radius profile) must be within R
    // of that line (the cove), nothing else.
    let (r, leg) = (2f64, 0.5f64);
    let s = (r * r - leg * leg / 2.).sqrt() - leg / 2f64.sqrt();
    let from_centre_line = |side: f64, q: Vec3| {
        let wall = [0., side, 0.];
        let b: Vec3 = std::array::from_fn(|k| (top[k] + wall[k]) / 2f64.sqrt());
        let a: Vec3 = [0., if side < 0. { 0. } else { 20. }, z0];
        let a: Vec3 = std::array::from_fn(|k| a[k] + s * b[k]);
        let v = [40., 0., z1 - z0];
        let l = (v[0] * v[0] + v[2] * v[2]).sqrt();
        let v = v.map(|x| x / l);
        let d: Vec3 = std::array::from_fn(|k| q[k] - a[k]);
        let t = d[0] * v[0] + d[1] * v[1] + d[2] * v[2];
        let perp: Vec3 = std::array::from_fn(|k| d[k] - t * v[k]);
        (perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]).sqrt()
    };
    let prepared = tool.prepare().unwrap();
    let points = samples(&part, 0.2);
    let mut reached = 0;
    for m in motions.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let curve = m.curve.prepare(1e-5).unwrap();
        // Straight up or down, its lowest place says it all.
        let (a, b) = (m.curve.start(), m.curve.end());
        let upright = (a[0], a[1]) == (b[0], b[1]);
        let n = if upright {
            1
        } else {
            (curve.length_mm() / 0.1).ceil().max(1.) as usize
        };
        for i in 0..=n {
            let p = curve.position(i as f64 / n as f64).unwrap();
            for q in &points {
                let d = (q[0] - p[0]).hypot(q[1] - p[1]);
                let Some(h) = tool_height(&prepared, tool.gauge_length_mm, d) else {
                    continue;
                };
                if q[2] - (p[2] + h) <= 1e-6 {
                    continue;
                }
                // The corner's own flat, as deep as legs of 0.5 make it.
                if q[0] + q[1] <= leg + 1e-6 {
                    continue;
                }
                reached += 1;
                let side = if q[1] < 10. { -1. } else { 1. };
                assert!(
                    from_centre_line(side, *q) <= r + 1e-6,
                    "{:?} at {p:?} cuts the part at {q:?} outside the break",
                    m.kind
                );
            }
        }
    }
    assert!(reached > 50, "{reached}");
}

/// An upright prism on a convex, counter-clockwise outline.
fn prism(outline: &[[f64; 2]], z0: f64, z1: f64) -> Vec<[Vec3; 3]> {
    let at = |i: usize, z: f64| {
        let p = outline[i % outline.len()];
        [p[0], p[1], z]
    };
    let mut out = vec![];
    for i in 0..outline.len() {
        out.push([at(i, z0), at(i + 1, z0), at(i + 1, z1)]);
        out.push([at(i, z0), at(i + 1, z1), at(i, z1)]);
    }
    for i in 1..outline.len() - 1 {
        out.push([at(0, z1), at(i, z1), at(i + 1, z1)]);
        out.push([at(0, z0), at(i + 1, z0), at(i, z0)]);
    }
    out
}

/// Its corners as vertical edges, and each one's outward bisector with the
/// cosine of the angle from it to either face's normal.
fn corners(outline: &[[f64; 2]], z0: f64, z1: f64) -> Vec<(camlib::deburr::DeburrEdge, [f64; 3])> {
    let n = outline.len();
    let normal = |i: usize| {
        let (a, b) = (outline[i % n], outline[(i + 1) % n]);
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        [(b[1] - a[1]) / l, -(b[0] - a[0]) / l, 0.]
    };
    (0..n)
        .map(|i| {
            let (m1, m2) = (normal(i + n - 1), normal(i));
            let l = (m1[0] + m2[0]).hypot(m1[1] + m2[1]);
            let edge = camlib::deburr::DeburrEdge {
                id: format!("corner-{i}"),
                kind: "vertical".into(),
                points: vec![
                    [outline[i][0], outline[i][1], z0],
                    [outline[i][0], outline[i][1], z1],
                ],
                error_mm: 0.,
                straight: true,
                normals: [m1, m2],
                planar: [true, true],
 face_normals: vec![],
 face_heights: vec![],
height_distances: vec![],
            };
            (
                edge,
                [(m1[0] + m2[0]) / l, (m1[1] + m2[1]) / l, l / 2.],
            )
        })
        .collect()
}

/// Runs the corners' breaks and holds them to the exact flats: every sample of
/// the part the assembly reaches lies on a corner within `deep(cos)` of its
/// edge, and every such sample above `down_to` is reached. `runs` is how many
/// cuts were made.
#[allow(clippy::too_many_arguments)]
fn check_corners(
    outline: &[[f64; 2]],
    height: f64,
    tool: &ToolAssembly,
    mut op: DeburrOperation,
    spec: &StockSpec,
    stock: &mut Stock,
    deep: impl Fn(f64) -> f64,
    down_to: f64,
    runs: usize,
) -> Vec<camlib::deburr::DeburrEdgeReport> {
    let edges = corners(outline, 0., height);
    op.tool = tool.id.clone();
    op.edges = edges.iter().map(|e| e.0.clone()).collect();
    let cancel = AtomicBool::new(false);
    let start = [spec.min_mm[0], spec.min_mm[1], 70.];
    let mut plan = DeburrPlan::prepare(op, tool, spec, start, 1, &cancel).unwrap();
    let motions = run(&mut plan, tool, stock);
    let cuts: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Cut).collect();
    assert_eq!(cuts.len(), runs);
    let prepared = tool.prepare().unwrap();
    let points = samples(&prism(outline, 0., height), 0.25);
    let mut reached = vec![false; points.len()];
    for m in motions.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let curve = m.curve.prepare(1e-5).unwrap();
        let (a, b) = (m.curve.start(), m.curve.end());
        let l2 = (b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2);
        assert!(curve.length_mm() > 0.);
        for (q, hit) in points.iter().zip(&mut reached) {
            // The nearest the axis comes; level moves and straight up or down.
            let t = if l2 > 0. {
                (((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1])) / l2).clamp(0., 1.)
            } else {
                0.
            };
            let d = (q[0] - a[0] - t * (b[0] - a[0])).hypot(q[1] - a[1] - t * (b[1] - a[1]));
            let low = a[2].min(b[2]);
            if tool_height(&prepared, tool.cutter.cutting_length_mm, d)
                .or_else(|| tool_height(&prepared, tool.gauge_length_mm, d)).is_some_and(|h| q[2] > low + h + 1e-6)
            {
                *hit = true;
            }
        }
    }
    let mut broken = 0;
    for (q, hit) in points.iter().zip(&reached) {
        let within = edges.iter().any(|(e, b)| {
            let p = e.points[0];
            (q[0] - p[0]) * b[0] + (q[1] - p[1]) * b[1] > -deep(b[2]) - 1e-6
        });
        if *hit {
            assert!(within, "the part is cut at {q:?} outside the breaks");
            broken += 1;
        }
        let surely = edges.iter().any(|(e, b)| {
            let p = e.points[0];
            (q[0] - p[0]) * b[0] + (q[1] - p[1]) * b[1] > -deep(b[2]) + 1e-3
        });
        if surely && q[2] > down_to + 1e-3 {
            assert!(hit, "the corner is left at {q:?}");
        }
    }
    assert!(broken > 50, "{broken}");
    plan.report().edges.clone()
}

/// Legs of 0.5 along both faces: the flat is 0.5 sin g deep.
fn legs(cos: f64) -> f64 {
    0.5 * (1. - cos * cos).sqrt()
}

const BLOCK: [[f64; 2]; 4] = [[5., 5.], [35., 5.], [35., 25.], [5., 25.]];

/// The block with the ring round it cut down to `z`, in stock that goes on 3 mm
/// below it.
fn ring(z: f64) -> (StockSpec, Stock) {
    let mut spec = spec(10.);
    spec.min_mm[2] = -3.;
    let mut stock = Stock::new(spec.clone()).unwrap();
    let mut path = vec![[2., 2., z]];
    path.extend([[38., 2., z], [38., 28., z], [2., 28., z], [2., 2., z]]);
    machine(&mut stock, [2., 2., 12.], &path);
    (spec, stock)
}

#[test]
fn vertical_corners_are_broken_flat_with_the_cutters_side_and_nothing_else() {
    let mut tool = round_end(Some(0.5));
    tool.cutter.cutting_length_mm = 12.;
    let block = || operation(mesh(prism(&BLOCK, 0., 10.)), vec![]);
    // Cut free all round to as far below the block as the round end goes: the
    // side takes the whole corner.
    let (spec, mut stock) = ring(-0.5);
    let edges = check_corners(&BLOCK, 10., &tool, block(), &spec, &mut stock, legs, 0., 4);
    for e in &edges {
        assert_eq!((e.status, e.cut_length_mm, e.reasons.len()), ("cut", 10., 0));
    }
    // Cut free only to the block's bottom: the tool stays above the stock that
    // is left there, and says what its round end leaves.
    let (spec, mut stock) = ring(0.);
    let edges = check_corners(&BLOCK, 10., &tool, block(), &spec, &mut stock, legs, 0.501, 4);
    for e in &edges {
        assert_eq!(e.status, "partly cut");
        assert!((e.cut_length_mm - 9.5).abs() < 1e-3, "{e:?}");
        assert!(e.reasons[0].contains("round end"), "{e:?}");
    }
    // Corners of 60, 97 and more degrees, conventional, and as a fillet's
    // break: the flat touches the fillet, rho / cos g - rho deep.
    let outline = [[6., 5.], [34., 5.], [30., 24.], [16., 25.8]];
    let mut op = operation(mesh(prism(&outline, 0., 10.)), vec![]);
    op.cutting_sense = "conventional".into();
    op.width_mm = None;
    op.break_radius_mm = Some(0.8);
    let spec = {
        let mut s = ring(0.).0;
        s.min_mm = [0., 0., -3.];
        s
    };
    let mut stock = Stock::new(spec.clone()).unwrap();
    let deep = |cos: f64| 0.8 / cos - 0.8;
    check_corners(&outline, 10., &tool, op, &spec, &mut stock, deep, 0.501, 4);
}

#[test]
fn a_flat_end_mills_side_breaks_a_corner_down_to_the_floor() {
    let mut tool = round_end(None);
    tool.cutter.shape = CutterShape::Flat;
    tool.cutter.cutting_length_mm = 12.;
    let block = || operation(mesh(prism(&BLOCK, 0., 10.)), vec![]);
    // Cut free only to the block's bottom, by a cutter that plunges and by one
    // that does not: the side takes the whole corner.
    for centre in [true, false] {
        tool.cutter.center_cutting = centre;
        let (spec, mut stock) = ring(if centre { 0. } else { -0.5 });
        let edges = check_corners(&BLOCK, 10., &tool, block(), &spec, &mut stock, legs, 0., 4);
        for e in &edges {
            assert_eq!((e.status, e.cut_length_mm, e.reasons.len()), ("cut", 10., 0));
        }
    }
    // Where stock stands over the block's bottom, the second may not go in.
    let (spec, mut stock) = ring(0.4);
    let cancel = AtomicBool::new(false);
    let mut op = block();
    op.tool = tool.id.clone();
    op.edges = corners(&BLOCK, 0., 10.).into_iter().map(|e| e.0).collect();
    let mut plan = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap();
    let refused = loop {
        match plan.next_motion_with_stock(&stock, &cancel) {
            Ok(Some(m)) => commit(&mut stock, &tool, &m),
            Ok(None) => panic!("it went into standing stock"),
            Err(e) => break e,
        }
    };
    assert!(refused.contains("not proven clear"), "{refused}");
    // A step of the part itself below the corners: it is not touched.
    tool.cutter.center_cutting = true;
    let mut part = prism(&BLOCK, 0., 10.);
    part.extend(cuboid([1., 1., -2.], [39., 29., 0.]));
    let (spec, mut stock) = ring(0.);
    let op = operation(mesh(part), vec![]);
    let edges = check_corners(&BLOCK, 10., &tool, op, &spec, &mut stock, legs, 0., 4);
    assert!(edges.iter().all(|e| e.status == "cut"), "{edges:?}");
    // It breaks vertical edges alone.
    let level = DeburrLevel {
        regions: vec![rect([5., 5.], [35., 25.])],
        z_mm: 10.,
        broken_edges: vec![],
    };
    let mut op = operation(mesh(prism(&BLOCK, 0., 10.)), vec![level]);
    op.tool = tool.id.clone();
    let refused = DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel);
    assert!(refused.err().unwrap().contains("breaks vertical edges only"));
}

#[test]
fn a_vertical_edge_taller_than_the_flutes_takes_passes_over_a_slim_neck_only() {
    let mut tool = round_end(Some(0.5));
    tool.cutter.cutting_length_mm = 4.;
    let block = || operation(mesh(prism(&BLOCK, 0., 10.)), vec![]);
    // The shank is as wide as the cutter: only as far down as the flutes reach.
    // (It stays over the block by the mesh's error and the proof's guard.)
    for error in [0., 0.001] {
        let (spec, mut stock) = ring(-1.);
        let mut op = block();
        op.surface.surface_error_mm = error;
        let over = error + 16. * op.tolerance_mm;
        let edges = check_corners(&BLOCK, 10., &tool, op, &spec, &mut stock, legs, 6.5 + over, 4);
        for e in &edges {
            assert!((e.cut_length_mm - 3.5 + over).abs() < 1e-9, "{e:?}");
            assert!(e.reasons[0].contains("taller than the flutes"), "{e:?}");
        }
    }
    // Over a slimmer neck the whole edge, in three passes at each corner.
    tool.cutter.neck = Some(camlib::tool::Neck {
        diameter_mm: 3.,
        length_mm: 14.,
    });
    let (spec, mut stock) = ring(-1.);
    let edges = check_corners(&BLOCK, 10., &tool, block(), &spec, &mut stock, legs, 0., 12);
    assert!(edges.iter().all(|e| e.status == "cut"), "{edges:?}");
}

#[test]
fn a_vertical_edge_is_left_where_its_break_would_cut_more_than_the_corner() {
    let cancel = AtomicBool::new(false);
    let plan = |outline: &[[f64; 2]], extra: Vec<[Vec3; 3]>, tool: &ToolAssembly| {
        let mut part = prism(outline, 0., 10.);
        part.extend(extra);
        let mut op = operation(mesh(part), vec![]);
        op.tool = tool.id.clone();
        op.edges = vec![corners(outline, 0., 10.)[0].0.clone()];
        let mut spec = spec(12.);
        spec.min_mm[2] = -3.;
        DeburrPlan::prepare(op, tool, &spec, [0., 0., 70.], 1, &cancel).unwrap()
    };
    let mut tool = round_end(Some(0.5));
    tool.cutter.cutting_length_mm = 12.;
    // A wall thinner than the break is wide: its back would go as well.
    let thin = [[5., 5.], [35., 5.], [35., 5.4], [5., 5.4]];
    // A post beside the corner, where the tool would pass.
    let post = cuboid([1., 1., 0.], [3., 3., 12.]);
    for plan in [plan(&thin, vec![], &tool), plan(&BLOCK, post, &tool)] {
        let report = plan.report();
        assert_eq!(report.edges[0].status, "skipped", "{:?}", report.edges);
        assert!(report.edges[0].reasons[0].contains("not proven clear"));
        assert_eq!((report.runs, report.unreachable_length_mm), (0, 10.));
    }
    // A cone has no side to cut with.
    let cone = plan(&BLOCK, vec![], &chamfer_mill());
    let report = cone.report();
    assert!(report.edges[0].reasons[0].contains("flat, ball-end or bull-nose"));
}

#[test]
fn a_tool_that_does_not_cut_at_its_centre_enters_where_the_stock_is_clear() {
    let part = prism(&BLOCK, 0., 10.);
    let mut tool = chamfer_mill();
    tool.cutter.center_cutting = false;
    let level = DeburrLevel {
        regions: vec![rect([5., 5.], [35., 25.])],
        z_mm: 10.,
        broken_edges: vec![],
    };
    let op = operation(mesh(part), vec![level]);
    let cancel = AtomicBool::new(false);
    let plan = |spec: &StockSpec| {
        DeburrPlan::prepare(op.clone(), &tool, spec, [0., 0., 70.], 1, &cancel).unwrap()
    };
    let (spec, mut stock) = ring(0.);
    let mut machined = plan(&spec);
    let motions = run(&mut machined, &tool, &mut stock);
    assert!(motions.iter().any(|m| m.kind == MoveKind::Cut));
    assert!(machined.report().skipped.is_empty());
    // Not into stock that is still there.
    let mut raw = Stock::new(spec.clone()).unwrap();
    let mut refused = plan(&spec);
    let error = loop {
        match refused.next_motion_with_stock(&raw, &cancel) {
            Ok(Some(m)) => commit(&mut raw, &tool, &m),
            Ok(None) => panic!("entered uncut stock"),
            Err(e) => break e,
        }
    };
    assert!(error.contains("not proven clear"), "{error}");
}

/// A round boss about (20, 15), 9 in radius, under a plane that falls 1 in 4
/// toward +x: its rim's points, with the faces' normals, and its mesh.
fn slanted_boss(count: usize) -> (camlib::deburr::DeburrEdge, Vec<[Vec3; 3]>) {
    let l = (1f64 + 0.0625).sqrt();
    let top = [0.25 / l, 0., 1. / l];
    let at = |i: usize, n: usize, z: Option<f64>| -> Vec3 {
        let a = std::f64::consts::TAU * (i % n) as f64 / n as f64;
        let (x, y) = (20. + 9. * a.cos(), 15. + 9. * a.sin());
        [x, y, z.unwrap_or(14. - x / 4.)]
    };
    let far: Vec<f64> = (1..=12).map(|i| i as f64 / 4.).collect();
    let edge = camlib::deburr::DeburrEdge {
        id: "rim".into(),
        kind: "sloped".into(),
        points: (0..=count).map(|i| at(i, count, None)).collect(),
        error_mm: 0.005,
        straight: false,
        normals: [top, [1., 0., 0.]],
        planar: [true, false],
        face_normals: (0..=count)
            .map(|i| {
                let p = at(i, count, None);
                [top, [(p[0] - 20.) / 9., (p[1] - 15.) / 9., 0.]]
            })
            .collect(),
        // Under the plane, x off it square to the rim, the cylinder lies in by
        // 9 - sqrt(81 - a^2), a how far that way goes round it.
        face_heights: (0..=count)
            .map(|i| {
                let p = at(i, count, None);
                let n = [(p[0] - 20.) / 9., (p[1] - 15.) / 9.];
                let v = [-top[2] * n[1], top[2] * n[0], top[0] * n[1]];
                let l = v.iter().map(|x| x * x).sum::<f64>().sqrt();
                let round = |x: f64| x * v[2] / l;
                let wall = far.iter().map(|x| (81. - round(*x).powi(2)).sqrt() - 9.);
                [vec![], wall.collect()]
            })
            .collect(),
        height_distances: far.clone(),
    };
    let n = 720;
    let mut mesh = vec![];
    for i in 0..n {
        let (a, b) = (at(i, n, None), at(i + 1, n, None));
        let (c, d) = (at(i, n, Some(0.)), at(i + 1, n, Some(0.)));
        mesh.push([c, d, b]);
        mesh.push([c, b, a]);
        mesh.push([[20., 15., 9.], a, b]);
        mesh.push([[20., 15., 0.], d, c]);
    }
    (edge, mesh)
}

#[test]
fn a_curved_edge_is_broken_all_round_to_its_size() {
    let cancel = AtomicBool::new(false);
    let mut tool = round_end(None);
    tool.cutter.cutting_length_mm = 18.;
    let spec = spec(13.);
    let plan = |count: usize, change: &dyn Fn(&mut DeburrOperation)| {
        let (edge, part) = slanted_boss(count);
        let mut op = operation(mesh(part), vec![]);
        op.tool = tool.id.clone();
        op.edges = vec![edge];
        change(&mut op);
        DeburrPlan::prepare(op, &tool, &spec, [0., 0., 70.], 1, &cancel).unwrap()
    };
    let prepared = tool.prepare().unwrap();
    for sense in ["climb", "conventional"] {
        let mut plan = plan(100, &|op| op.cutting_sense = sense.into());
        let e = &plan.report().edges[0];
        assert_eq!((e.status, e.reasons.len()), ("cut", 0), "{e:?}");
        assert!((e.cut_length_mm - e.length_mm).abs() < 1e-9);
        let mut stock = Stock::new(spec.clone()).unwrap();
        let motions = run(&mut plan, &tool, &mut stock);
        let cuts: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Cut).collect();
        // One pass, clockwise seen from above to climb round the outside.
        let turned: f64 = cuts
            .iter()
            .map(|m| {
                let (a, b) = (m.curve.start(), m.curve.end());
                (a[0] - 20.) * (b[1] - 15.) - (a[1] - 15.) * (b[0] - 20.)
            })
            .sum();
        assert_eq!(turned < 0., sense == "climb");
        let plunges = motions.iter().filter(|m| m.kind == MoveKind::Plunge);
        assert_eq!(plunges.count(), 1);
        // On either face, `d` from the edge along it: reached within the leg
        // of 0.5 and not beyond it.
        let l = (1f64 + 0.0625).sqrt();
        for i in 0..360 {
            let a = (i as f64 + 0.5) * std::f64::consts::TAU / 360.;
            let out = [a.cos(), a.sin()];
            let rim = [20. + 9. * out[0], 15. + 9. * out[1]];
            let z = 14. - rim[0] / 4.;
            // Square to the edge along the top and down the wall.
            let along = [-out[1], out[0], 0.25 * out[1]];
            let square = |n: Vec3| {
                let c = [
                    n[1] * along[2] - n[2] * along[1],
                    n[2] * along[0] - n[0] * along[2],
                    n[0] * along[1] - n[1] * along[0],
                ];
                let k = c.iter().map(|v| v * v).sum::<f64>().sqrt();
                c.map(|v| v / k)
            };
            let top = square([0.25 / l, 0., 1. / l]);
            let wall = square([out[0], out[1], 0.]);
            for d in [0., 0.25, 0.45, 0.55, 0.8, 1.5] {
                let q1: Vec3 = std::array::from_fn(|k| [rim[0], rim[1], z][k] + d * top[k]);
                let s = if wall[2] > 0. { -d } else { d };
                let turn = a + s * (wall[1] * out[0] - wall[0] * out[1]) / 9.;
                let q2 = [20. + 9. * turn.cos(), 15. + 9. * turn.sin(), z + s * wall[2]];
                for q in [q1, q2] {
                    let hit = motions.iter().filter(|m| m.kind != MoveKind::Rapid).any(|m| {
                        let (a, b) = (m.curve.start(), m.curve.end());
                        (0..=4).any(|j| {
                            let p: Vec3 = std::array::from_fn(|k| {
                                a[k] + (b[k] - a[k]) * j as f64 / 4.
                            });
                            let r = (q[0] - p[0]).hypot(q[1] - p[1]);
                            tool_height(&prepared, tool.gauge_length_mm, r)
                                .is_some_and(|h| q[2] > p[2] + h)
                        })
                    });
                    assert_eq!(hit, d < 0.5, "{sense} {d} from the edge at {q:?}");
                }
            }
        }
    }
    // Listed as two edges, one the other way round and its faces in the other
    // order, it is the same path.
    let ends = |mut plan: DeburrPlan| {
        assert!(plan.report().edges.iter().all(|e| e.status == "cut"));
        assert_eq!(plan.report().runs, 1);
        let mut stock = Stock::new(spec.clone()).unwrap();
        let cuts = run(&mut plan, &tool, &mut stock).into_iter();
        cuts.filter(|m| m.kind == MoveKind::Cut)
            .map(|m| m.curve.end())
            .collect::<Vec<_>>()
    };
    let whole = ends(plan(100, &|_| {}));
    let halves = ends(plan(100, &|op| {
        let mut first = op.edges[0].clone();
        let mut second = first.clone();
        first.points.truncate(41);
        first.face_normals.truncate(41);
        first.face_heights.truncate(41);
        second.id = "rest".into();
        second.points.drain(..40);
        second.face_normals.drain(..40);
        second.face_heights.drain(..40);
        second.points.reverse();
        second.face_normals.reverse();
        second.face_heights.reverse();
        second.face_normals.iter_mut().for_each(|f| f.reverse());
        second.face_heights.iter_mut().for_each(|f| f.reverse());
        second.normals.reverse();
        second.planar.reverse();
        op.edges = vec![second, first];
    }));
    for p in &halves {
        let off = whole.iter().zip(whole.iter().cycle().skip(1)).map(|(a, b)| {
            let [d, q] = [0, 1].map(|i| -> Vec3 { std::array::from_fn(|k| [b, p][i][k] - a[k]) });
            let dot = |a: Vec3, b: Vec3| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
            let t = (dot(q, d) / dot(d, d).max(1e-12)).clamp(0., 1.);
            let to: Vec3 = std::array::from_fn(|k| q[k] - t * d[k]);
            dot(to, to).sqrt()
        });
        // (Each has its own points on it, a chord's sag apart at most.)
        assert!(off.fold(f64::INFINITY, f64::min) < 0.002, "{p:?}");
    }
    // Sampled too coarsely, or with no normals along it, it is not cut.
    for (count, bare) in [(30, false), (100, true)] {
        let plan = plan(count, &|op| {
            if bare {
                op.edges[0].face_normals.clear();
                op.edges[0].face_heights.clear();
            }
        });
        let e = &plan.report().edges[0];
        assert_eq!(e.status, "skipped");
        assert!(e.reasons[0].contains("normals and heights along it"), "{e:?}");
    }
    // A post beside it: that stretch is left, and the rest is one run round.
    let post = plan(100, &|op| {
        let mut part = op.surface.triangles.to_vec();
        part.extend(cuboid([27.5, 14., 9.], [31., 16., 13.]));
        op.surface = mesh(part);
    });
    let report = post.report();
    assert_eq!((report.edges[0].status, report.runs), ("partly cut", 1));
    let left: f64 = report.skipped.iter().map(|s| s.length_mm).sum();
    let e = &report.edges[0];
    assert!((e.cut_length_mm + left - e.length_mm).abs() < 1e-9, "{e:?}");
    assert!((2. ..14.).contains(&left), "{left}");
}
