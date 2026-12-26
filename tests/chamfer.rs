use camlib::{
    chamfer::*, contour::{ArcLead, Boundaries}, motion::*, operation::OperationPlan, planar::PlanarRegion,
    pocket::Operation, stock::*, stream::StreamManifest, tool::CutterShape,
};
use std::{
    cell::Cell,
    sync::{OnceLock, atomic::AtomicBool},
};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;
fn fixture() -> StreamManifest {
    serde_json::from_str(include_str!("../fixtures/operations/chamfer.json")).unwrap()
}
fn operation() -> ChamferOperation {
    match fixture().operations.remove(1) {
        Operation::Chamfer(op) => op,
        _ => panic!("fixture"),
    }
}
fn rough() -> (Stock, Vec3, u64) {
    static BASE: OnceLock<(StockSnapshot, Vec3, u64)> = OnceLock::new();
    let (snap, pos, id) = BASE.get_or_init(|| {
        let m = fixture();
        let cancel = AtomicBool::new(false);
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut p = OperationPlan::prepare(
            m.operations[0].clone(),
            &m.tools[0],
            m.stock.height().unwrap(),
            m.initial_position_mm,
            1,
            &cancel,
        )
        .unwrap();
        let mut pos = m.initial_position_mm;
        let mut next = 1;
        while let Some(motion) = p.next_motion_with_stock(&stock, &cancel).unwrap() {
            pos = motion.curve.end();
            next = motion.id + 1;
            let d = stock
                .preview_sweep(
                    &m.tools[0].prepare().unwrap(),
                    &motion,
                    1.,
                    m.sweep,
                    &cancel,
                )
                .unwrap();
            stock.apply_delta(&d).unwrap();
        }
        (stock.snapshot(), pos, next)
    });
    (Stock::from_snapshot(snap.clone()).unwrap(), *pos, *id)
}
fn commit(stock: &mut Stock, m: &Motion, tool: &camlib::tool::ToolAssembly) {
    let delta = stock
        .preview_sweep(
            &tool.prepare().unwrap(),
            m,
            1.,
            SweepOptions::default(),
            &AtomicBool::new(false),
        )
        .unwrap();
    stock.apply_delta(&delta).unwrap();
}

#[test]
fn chamfer_angle_tip_and_whole_cell_conical_oracle_preserve_lower_part() {
    for (angle, tip_diameter) in [(90f64, 0.5), (60., 0.), (120., 1.)] {
        let m = fixture();
        let mut tool = m.tools[1].clone();
        tool.cutter.shape = CutterShape::Chamfer {
            included_angle_rad: angle.to_radians(),
            tip_diameter_mm: tip_diameter,
        };
        let op = operation();
        let slope = (angle.to_radians() / 2.).tan();
        let tip_radius = tip_diameter / 2.;
        let (mut stock, pos, id) = rough();
        let mut p = ChamferPlan::prepare(
            op.clone(),
            &tool,
            m.stock.height().unwrap(),
            pos,
            id,
            &AtomicBool::new(false),
        )
        .unwrap();
        let expected_tip = 10. - 1.5 / slope;
        assert!((p.report().tool_tip_target_z_mm - expected_tip).abs() < 1e-10);
        assert!((p.report().axial_bevel_depth_mm - 1. / slope).abs() < 1e-10);
        let mut last = pos;
        while let Some(motion) = p
            .next_motion_with_stock(&stock, &AtomicBool::new(false))
            .unwrap()
        {
            assert_eq!(motion.curve.start(), last);
            last = motion.curve.end();
            commit(&mut stock, &motion, &tool);
        }
        assert_eq!(p.report().cut_edges_emitted, 4);
        assert_eq!(p.report().loops_completed, 2);
        assert!(p.report().entry_query_work > 0);
        assert_eq!(p.report().entry_checked_from_generation, Some(id - 1));
        p.finish_report(&AtomicBool::new(false)).unwrap();
        let source_error = op.region.boundary_error_mm;
        let rough_d = 2. + source_error + 0.005;
        let axis = tip_radius + 0.5 + source_error + 0.005;
        for (i, h) in stock.cells().iter().enumerate() {
            let q = stock.cell_center(i).unwrap();
            let radius = (q[0] - 20.).hypot(q[1] - 20.);
            let mut expected: f64 = if radius < 4. - rough_d + 2.
                || (8. + rough_d - 2. <= radius && radius <= 8. + rough_d + 2.)
            {
                2.
            } else {
                10.
            };
            for center in [8. + axis, 4. - axis] {
                let d = (radius - center).abs();
                if d <= 3. {
                    expected = expected.min(expected_tip + (d - tip_radius).max(0.) / slope);
                }
            }
            assert!(
                h.lower_mm <= expected + 1e-7 && h.upper_mm >= expected - 1e-7,
                "angle{angle} {q:?}: {h:?} expected{expected}"
            );
            if (4.5..7.5).contains(&radius) {
                assert!(
                    h.lower_mm >= 10. - 1. / slope - 0.003,
                    "lower part gouged {q:?}:{h:?}"
                );
            }
            if radius > 12.5 {
                assert_eq!(h.lower_mm, 10.);
            }
        }
    }
}
#[test]
fn chamfer_selection_reverse_and_partial_width_passes_are_explicit() {
    for (selection, area) in [
        (Boundaries::Outer, 33.),
        (Boundaries::Holes, 39.),
        (Boundaries::All, 24.),
    ] {
        let m = fixture();
        let mut op = operation();
        op.boundaries = selection;
        op.reverse = true;
        op.width_step_mm = Some(0.4);
        let (mut stock, pos, id) = rough();
        let mut p = ChamferPlan::prepare(
            op,
            &m.tools[1],
            m.stock.height().unwrap(),
            pos,
            id,
            &AtomicBool::new(false),
        )
        .unwrap();
        assert_eq!(p.report().width_passes, 3);
        assert!((p.report().top_target_area_mm2 - area * std::f64::consts::PI).abs() < 1e-6);
        let mut deepest = 12f64;
        while let Some(motion) = p
            .next_motion_with_stock(&stock, &AtomicBool::new(false))
            .unwrap()
        {
            deepest = deepest.min(motion.curve.end()[2]);
            if let Curve::Arc {
                start,
                center,
                sweep_rad,
                ..
            } = motion.curve
            {
                let r = (start[0] - center[0]).hypot(start[1] - center[1]);
                assert_eq!(sweep_rad.is_sign_negative(), r > 8.);
            }
            commit(&mut stock, &motion, &m.tools[1]);
        }
        assert!((deepest - 8.5).abs() < 1e-10);
        assert_eq!(p.report().loops_completed, p.report().loops * 3);
        for (i, h) in stock.cells().iter().enumerate() {
            let q = stock.cell_center(i).unwrap();
            let r = (q[0] - 20.).hypot(q[1] - 20.);
            if selection == Boundaries::Outer && (4.5..4.7).contains(&r) {
                assert_eq!(h.lower_mm, 10.);
            }
            if selection == Boundaries::Holes && (7.3..7.5).contains(&r) {
                assert_eq!(h.lower_mm, 10.);
            }
        }
    }
}
#[test]
fn chamfer_rectangular_retained_part_has_planar_bevel_and_corner_protection() {
    let m = fixture();
    let mut op = operation();
    op.boundaries = Boundaries::Outer;
    op.region = PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "square".into(),
        boundary_error_mm: 0.,
        source: serde_json::Value::Null,
        components: vec![camlib::planar::Component {
            outer: camlib::planar::Boundary {
                vertices: vec![
                    [10., 10., 0.],
                    [30., 10., 0.],
                    [30., 30., 0.],
                    [10., 30., 0.],
                ],
            },
            holes: vec![],
        }],
    };
    op.lead_in_mm = 1.;
    op.lead_out_mm = 1.;
    let mut tool = m.tools[1].clone();
    tool.cutter.center_cutting = true;
    let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    let mut p = ChamferPlan::prepare(
        op,
        &tool,
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &AtomicBool::new(false),
    )
    .unwrap();
    assert!((p.report().top_target_area_mm2 - 324.).abs() < 1e-7);
    assert!(p.report().retained_analytic_arcs >= 4);
    while let Some(motion) = p
        .next_motion_with_stock(&stock, &AtomicBool::new(false))
        .unwrap()
    {
        commit(&mut stock, &motion, &tool);
    }
    for (i, h) in stock.cells().iter().enumerate() {
        let q = stock.cell_center(i).unwrap();
        if q[0] > 10. && q[0] < 30. && q[1] > 10. && q[1] < 30. {
            let edge = (q[0] - 10.).min(30. - q[0]).min(q[1] - 10.).min(30. - q[1]);
            let expected = (9.005 + edge).min(10.);
            assert!(
                h.lower_mm <= expected + 1e-7 && h.upper_mm >= expected - 1e-7,
                "plane{q:?}:{h:?},expected{expected}"
            );
            if edge > 0.5 {
                assert!(h.lower_mm >= 8.997);
            }
        }
    }
}
#[test]
fn chamfer_noncenter_entry_and_query_cancellation_never_advance_unchecked_motion() {
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let mut raw = ChamferPlan::prepare(
        operation(),
        &m.tools[1],
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &cancel,
    )
    .unwrap();
    let stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    assert!(
        raw.next_motion_with_stock(&stock, &cancel)
            .unwrap_err()
            .contains("cleared tip")
    );
    assert_eq!(stock.generation(), 0);
    struct CancelAfter(Cell<usize>);
    impl CancelSignal for CancelAfter {
        fn is_cancelled(&self) -> bool {
            let n = self.0.get() + 1;
            self.0.set(n);
            n >= 3
        }
    }
    let (mut stock, pos, id) = rough();
    let mut p = ChamferPlan::prepare(
        operation(),
        &m.tools[1],
        m.stock.height().unwrap(),
        pos,
        id,
        &cancel,
    )
    .unwrap();
    let mut expected = ChamferPlan::prepare(
        operation(),
        &m.tools[1],
        m.stock.height().unwrap(),
        pos,
        id,
        &cancel,
    )
    .unwrap();
    assert!(
        p.next_motion_with_stock(&stock, &CancelAfter(Cell::new(0)))
            .unwrap_err()
            .contains("cancel")
    );
    assert_eq!(p.report().entry_checked_from_generation, None);
    for _ in 0..5 {
        let motion = p.next_motion_with_stock(&stock, &cancel).unwrap().unwrap();
        assert_eq!(
            motion,
            expected
                .next_motion_with_stock(&stock, &cancel)
                .unwrap()
                .unwrap()
        );
        assert!(
            p.next_motion_with_stock(&stock, &cancel)
                .unwrap_err()
                .contains("commit")
        );
        commit(&mut stock, &motion, &m.tools[1]);
    }
}
#[test]
fn chamfer_topology_invalid_width_leads_and_nested_owner_references_are_checked() {
    let m = fixture();
    let cancel = AtomicBool::new(false);
    for case in 0..5 {
        let mut op = operation();
        match case {
            0 => op.width_mm = 2.,
            1 => op.width_mm = 4.,
            2 => {
                op.boundaries = Boundaries::Holes;
                op.lead_in_mm = 3.;
            }
            3 => op.top_z_mm = 1.,
            _ => op.width_step_mm = Some(0.),
        }
        assert!(
            ChamferPlan::prepare(
                op,
                &m.tools[1],
                m.stock.height().unwrap(),
                m.initial_position_mm,
                1,
                &cancel
            )
            .is_err(),
            "case{case}"
        );
    }
    let mut op = operation();
    op.boundaries = Boundaries::Outer;
    op.width_mm = 0.25;
    op.region.source = serde_json::Value::Null;
    op.region.components.push(
        PlanarRegion::circle("island", [20., 20.], 1.)
            .unwrap()
            .components
            .remove(0),
    );
    let mut tool = m.tools[1].clone();
    tool.cutter.center_cutting = true;
    let p = ChamferPlan::prepare(
        op,
        &tool,
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &cancel,
    )
    .unwrap();
    assert_eq!(p.report().loops, 2);
    assert!((p.report().top_target_area_mm2 - 44.625 * std::f64::consts::PI).abs() < 1e-5);
}


/// The fixture's annulus (radius 4 to 8 about (20, 20), top Z10) already
/// roughed out of a block whose original top was Z20: everything else is
/// at Z2, except, with `wall`, a ring of radius 11 to 12 still at Z20.
/// Whole-cell bounds from each cell's nearest and farthest points.
fn lower_annulus(wall: bool) -> Stock {
    lower_annulus_ring(wall.then_some((11., 12.)))
}
/// The same with a ring of the given inner and outer radius at Z20.
fn lower_annulus_ring(ring: Option<(f64, f64)>) -> Stock {
    let mut spec = fixture().stock.height().unwrap().clone();
    spec.max_mm[2] = 20.;
    let height = |r: f64| {
        if (4. ..=8.).contains(&r) {
            10.
        } else if ring.is_some_and(|(a, b)| (a..=b).contains(&r)) {
            20.
        } else {
            2.
        }
    };
    let c = spec.cell_size_mm;
    let n = ((spec.max_mm[0] - spec.min_mm[0]) / c).round() as usize;
    let mut bounds = vec![];
    for j in 0..n {
        for i in 0..n {
            let (x0, y0) = (spec.min_mm[0] + i as f64 * c, spec.min_mm[1] + j as f64 * c);
            let near = (20f64.clamp(x0, x0 + c) - 20.).hypot(20f64.clamp(y0, y0 + c) - 20.);
            let far = ((x0 - 20.).abs().max((x0 + c - 20.).abs()))
                .hypot((y0 - 20.).abs().max((y0 + c - 20.).abs()));
            // Every radius in [near, far] occurs in the cell: sample it
            // finely enough to meet each band's edges.
            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
            for k in 0..=400 {
                let h = height(near + (far - near) * k as f64 / 400.);
                lo = lo.min(h);
                hi = hi.max(h);
            }
            let (a, b) = ring.unwrap_or((11., 12.));
            for edge in [4., 8., a, b] {
                if (near..=far).contains(&edge) {
                    lo = lo.min(height(edge - 1e-9)).min(height(edge + 1e-9));
                    hi = hi.max(height(edge - 1e-9)).max(height(edge + 1e-9));
                }
            }
            bounds.push(HeightBounds { lower_mm: lo, upper_mm: hi });
        }
    }
    let initial = InitialStock {
        source_id: "lower-annulus".into(),
        revision: "1".into(),
        source_sha256: "0".repeat(64),
        source_to_setup: WorkFrame::identity(),
        uncertainty_mm: 0.,
        representation: "whole_cell_top_down".into(),
        bounds,
    };
    Stock::from_initial(spec, &initial).unwrap()
}

#[test]
fn a_chamfer_on_a_lower_cleared_floor_is_held_to_the_stock_its_shank_meets() {
    // #496: a 1 mm chamfer round an edge at Z10, 10 mm below the original
    // stock top Z20, everything round it already cleared, with a chamfer
    // mill whose flutes are 6 mm long. The tip at Z8.5 is 11.5 mm below the
    // original top, so it was refused against the flute length, though the
    // tool meets nothing above Z10.
    let m = fixture();
    let mut tool = m.tools[1].clone();
    tool.cutter.cutting_length_mm = 6.;
    let mut op = operation();
    op.clearance_z_mm = 22.;
    let start = [0., 0., 22.];
    let cancel = AtomicBool::new(false);
    let mut spec = m.stock.height().unwrap().clone();
    spec.max_mm[2] = 20.;
    let error = ChamferPlan::prepare(op.clone(), &tool, &spec, start, 1, &cancel)
        .err()
        .unwrap();
    assert!(error.contains("deeper below the stock top than the cutting length 6"), "{error}");
    let prepare = |stock: &Stock| {
        OperationPlan::prepare_with_stock(
            Operation::Chamfer(op.clone()),
            &tool,
            stock,
            start,
            1,
            &cancel,
        )
    };
    // Against the stock: released, and independently of the planner every
    // feed move keeps the shank (radius 3, from 6 mm above the tip) above
    // the stock (Z10 at most), the tip at the chamfer's depth, and the
    // annulus below the bevel is not gouged.
    let mut stock = lower_annulus(false);
    let mut plan = prepare(&stock).unwrap();
    let mut moves = 0;
    while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        let (a, b) = (motion.curve.start(), motion.curve.end());
        if !motion.kind.is_rapid() {
            assert!(a[2].min(b[2]) + 6. > 10. && a[2].min(b[2]) >= 10. - 1.5 - 1e-9, "{motion:?}");
            moves += 1;
        }
        commit(&mut stock, &motion, &tool);
    }
    assert!(moves > 0);
    for (i, h) in stock.cells().iter().enumerate() {
        let q = stock.cell_center(i).unwrap();
        let r = (q[0] - 20.).hypot(q[1] - 20.);
        if (4.5..7.5).contains(&r) {
            assert!(h.lower_mm >= 9. - 0.003, "lower part gouged {q:?}:{h:?}");
        }
    }
    // A ring still standing to Z20 at radius 11 to 12, within the cone's
    // reach of the outer loop (its axis at radius 8.755, the cone 3 mm in
    // radius): the cone's flank cuts it before the shank comes near, so
    // since #515 it is refused before any move, naming the cone. (Before
    // #515 it was refused on the move for the shank, of the same radius.)
    let error = prepare(&lower_annulus(true)).err().unwrap();
    assert!(error.contains("chamfer mill's cone") && error.contains("Z20.000"), "{error}");
    // A ring the flutes provably do not reach (radius 12.3 to 12.9, more than 3 mm
    // from the axis) but an 8 mm shank (as wide as the holder) does:
    // refused on the move, naming the shank and the stock's top.
    let mut tool = tool.clone();
    tool.cutter.shank_diameter_mm = 8.;
    // At radius 12 the mixed-height cells still overlap the flutes.
    let mixed = lower_annulus_ring(Some((12., 12.6)));
    let ring = || lower_annulus_ring(Some((12.3, 12.9)));
    let prepare = |stock: &Stock| {
        OperationPlan::prepare_with_stock(
            Operation::Chamfer(op.clone()),
            &tool,
            stock,
            start,
            1,
            &cancel,
        )
    };
    assert!(prepare(&mixed).err().unwrap().contains("cannot prove"));
    let mut plan = prepare(&ring()).unwrap();
    let mut stock = ring();
    let error = loop {
        match plan.next_motion_with_stock(&stock, &cancel) {
            Err(e) => break e,
            Ok(Some(motion)) => commit(&mut stock, &motion, &tool),
            Ok(None) => panic!("the shank would meet the ring"),
        }
    };
    assert!(error.contains("shank") && error.contains("Z20.000"), "{error}");
}

/// A stock `x` by `y` (0.5 mm cells) standing to `base`, with boxes
/// `(x0, y0, x1, y1, z)` set to their own height (the later wins). Every
/// edge lies on the cell grid, so each cell is wholly in or out of a box
/// and its bounds are exact.
fn stepped(x: f64, y: f64, base: f64, boxes: &[(f64, f64, f64, f64, f64)]) -> Stock {
    let spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [x, y, 20.],
        cell_size_mm: 0.5,
        max_cells: 1 << 20,
    };
    let (nx, ny) = ((x / 0.5).round() as usize, (y / 0.5).round() as usize);
    let mut bounds = vec![];
    for j in 0..ny {
        for i in 0..nx {
            let c = [0.25 + 0.5 * i as f64, 0.25 + 0.5 * j as f64];
            let mut h = base;
            for &(x0, y0, x1, y1, z) in boxes {
                if (x0..x1).contains(&c[0]) && (y0..y1).contains(&c[1]) {
                    h = z;
                }
            }
            bounds.push(HeightBounds {
                lower_mm: h,
                upper_mm: h,
            });
        }
    }
    let initial = InitialStock {
        source_id: "stepped".into(),
        revision: "1".into(),
        source_sha256: "0".repeat(64),
        source_to_setup: WorkFrame::identity(),
        uncertainty_mm: 0.,
        representation: "whole_cell_top_down".into(),
        bounds,
    };
    Stock::from_initial(spec, &initial).unwrap()
}

fn rect_boundary(x0: f64, y0: f64, x1: f64, y1: f64) -> camlib::planar::Boundary {
    camlib::planar::Boundary {
        vertices: vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]],
    }
}

/// A 1 mm chamfer at Z16 with the fixture's 6 mm 90 degree chamfer mill
/// (tip 0.5 mm, tip clearance 0.5 mm): the tip at Z14.5, the axis 0.755 mm
/// from the edge, the cone reaching 3 mm from the axis at Z17.25.
fn chamfer_at_16(outer: (f64, f64, f64, f64), hole: Option<(f64, f64, f64, f64)>) -> ChamferOperation {
    let mut op = operation();
    op.top_z_mm = 16.;
    op.clearance_z_mm = 22.;
    op.boundaries = if hole.is_some() {
        Boundaries::Holes
    } else {
        Boundaries::Outer
    };
    op.region = PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "top".into(),
        boundary_error_mm: 0.,
        source: serde_json::Value::Null,
        components: vec![camlib::planar::Component {
            outer: rect_boundary(outer.0, outer.1, outer.2, outer.3),
            holes: hole
                .map(|h| vec![rect_boundary(h.0, h.1, h.2, h.3)])
                .unwrap_or_default(),
        }],
    };
    op
}

/// The planned moves, or the refusal.
fn plan_on(op: &ChamferOperation, stock: &Stock) -> Result<Vec<Motion>, String> {
    let tool = fixture().tools[1].clone();
    let cancel = AtomicBool::new(false);
    let mut plan = OperationPlan::prepare_with_stock(
        Operation::Chamfer(op.clone()),
        &tool,
        stock,
        [0., 0., 22.],
        1,
        &cancel,
    )?;
    let mut stock = Stock::from_snapshot(stock.snapshot()).unwrap();
    let mut moves = vec![];
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel)? {
        commit(&mut stock, &m, &tool);
        moves.push(m);
    }
    Ok(moves)
}

/// The depth a refusal names: "cut D mm into material standing".
fn named_depth(error: &str) -> f64 {
    let head = error.split(" mm into material standing").next().unwrap();
    head.rsplit(' ').next().unwrap().parse().unwrap()
}

/// Lower bound on continuous clearance. Distance to a box changes by at most
/// the distance travelled along the curve to the nearest sample.
fn nearest_to_box(moves: &[Motion], b: (f64, f64, f64, f64)) -> f64 {
    let mut least = f64::INFINITY;
    for m in moves.iter().filter(|m| !m.kind.is_rapid()) {
        let xy_length = match m.curve {
            Curve::Line { start, end } => (end[0] - start[0]).hypot(end[1] - start[1]),
            Curve::Arc { start, center, sweep_rad, .. } | Curve::Helix { start, center, sweep_rad, .. } =>
                (start[0] - center[0]).hypot(start[1] - center[1]) * sweep_rad.abs(),
        };
        // Include the geometry tolerance for the authored arc endpoint.
        let margin = xy_length / 4096. + 2. * operation().tolerance_mm;
        for k in 0..=2048 {
            let f = k as f64 / 2048.;
            let p = match m.curve {
                Curve::Line { start, end } => [
                    start[0] + f * (end[0] - start[0]),
                    start[1] + f * (end[1] - start[1]),
                ],
                Curve::Arc {
                    start,
                    center,
                    sweep_rad,
                    ..
                }
                | Curve::Helix {
                    start,
                    center,
                    sweep_rad,
                    ..
                } => {
                    let (s, c) = (sweep_rad * f).sin_cos();
                    let u = [start[0] - center[0], start[1] - center[1]];
                    [center[0] + c * u[0] - s * u[1], center[1] + s * u[0] + c * u[1]]
                }
            };
            let dx = (b.0 - p[0]).max(p[0] - b.2).max(0.);
            let dy = (b.1 - p[1]).max(p[1] - b.3).max(0.);
            least = least.min(dx.hypot(dy) - margin);
        }
    }
    least
}

#[test]
fn a_chamfer_beside_a_taller_wall_is_refused_saying_where_and_how_deep() {
    // #515: a pocket's rim at Z16 (the step round it cleared to Z16), its
    // edge at X38.5 chamfered, and a wall standing to Z20 from X40, 1.5 mm
    // beyond the edge. The cone's axis passes X37.745 (inside the pocket),
    // so at the wall's face (2.255 mm from the axis) the cone is at Z16.505:
    // it would cut 3.495 mm down into the wall. Released before #515.
    let op = chamfer_at_16((0., 0., 40., 60.), Some((20., 20., 38.5, 40.)));
    let stock = stepped(60., 60., 16., &[(20., 20., 38.5, 40., 10.), (40., 0., 60., 60., 20.)]);
    let error = plan_on(&op, &stock).err().unwrap();
    assert!(
        error.starts_with("chamfer top-bevel, loop 0: the chamfer mill's cone would cut "),
        "{error}"
    );
    assert!(error.contains("at X40.250 Y"), "{error}");
    assert!(error.contains("the stock there stands to Z20.000, above top_z_mm 16"), "{error}");
    assert!(error.contains("clear what stands beside the edge"), "{error}");
    // The depth at the first cell's centre, 0.25 mm into the wall: never
    // more than at the face, and less by at most the cone's rise over the
    // cell (slope 1, half a cell).
    let depth = named_depth(&error);
    assert!((3.495 - 0.25 - 1e-9..=3.495 + 1e-9).contains(&depth), "{depth}");
    // The wall 3.5 mm from the edge, beyond the cone's 3 mm: released, and
    // no fed move brings the axis within the cutter's radius of the wall.
    let stock = stepped(60., 60., 16., &[(20., 20., 38.5, 40., 10.), (42., 0., 60., 60., 20.)]);
    let moves = plan_on(&op, &stock).unwrap();
    assert!(!moves.is_empty());
    assert!(nearest_to_box(&moves, (42., 0., 60., 60.)) >= 3. + 1e-9);
}

#[test]
fn a_chamfer_round_an_outline_beside_a_boss_is_refused_saying_where_and_how_deep() {
    // #515: a plate's top at Z16, its outline at X0 chamfered, and a boss
    // standing to Z20 from X1. The axis passes X-0.755 (outside the plate),
    // so at the boss's face (1.755 mm from the axis) the cone is at
    // Z16.005: it would cut 3.995 mm down into the boss.
    let op = chamfer_at_16((0., 0., 100., 60.), None);
    let stock = stepped(100., 60., 16., &[(1., 20., 21., 40., 20.)]);
    let error = plan_on(&op, &stock).err().unwrap();
    assert!(error.contains("loop 0: the chamfer mill's cone would cut"), "{error}");
    assert!(error.contains("at X1.250 Y"), "{error}");
    assert!(error.contains("stands to Z20.000"), "{error}");
    let depth = named_depth(&error);
    assert!((3.995 - 0.25 - 1e-9..=3.995 + 1e-9).contains(&depth), "{depth}");
    // The boss 4 mm in: released, the axis never within 3 mm of it.
    let stock = stepped(100., 60., 16., &[(4., 20., 24., 40., 20.)]);
    let moves = plan_on(&op, &stock).unwrap();
    assert!(nearest_to_box(&moves, (4., 20., 24., 40.)) >= 3. + 1e-9);
    // Stock standing above the chamfer's top all round (the plate's top
    // not yet faced down to Z16): refused, not cut with the cone's flank.
    let stock = stepped(100., 60., 17., &[]);
    let error = plan_on(&op, &stock).err().unwrap();
    assert!(error.contains("stands to Z17.000, above top_z_mm 16"), "{error}");
}

#[test]
fn standing_stock_at_the_edge_of_a_cell_prevents_the_cut() {
    // The outer loop axis is at X-0.755 with a 3 mm radius. A cell from
    // X2 to 2.5 therefore intersects the cutter, although its centre does not.
    let op = chamfer_at_16((0., 0., 100., 60.), None);
    let stock = stepped(100., 60., 16., &[(2., 20., 2.5, 40., 20.)]);
    let err = plan_on(&op, &stock).expect_err("the near side of the wall meets the cone");
    assert!(err.contains("chamfer") && err.contains("Z20.000"), "{err}");
    // An upper bound alone is sufficient to withhold the path, but does
    // not prove a gouge or a particular cutting depth.
    let mut snapshot = stock.snapshot();
    for cell in &mut snapshot.cells {
        cell.lower_mm = 16.;
    }
    let unknown = Stock::from_snapshot(snapshot).unwrap();
    let err = plan_on(&op, &unknown).expect_err("clearance is uncertain");
    assert!(err.contains("cannot prove") && err.contains("Z20.000"), "{err}");
    let clear = stepped(100., 60., 16., &[(2.5, 20., 3., 40., 20.)]);
    assert!(!plan_on(&op, &clear).unwrap().is_empty());
}

#[test]
fn a_restored_chamfer_stock_cannot_reuse_another_walls_clearance() {
    let op = chamfer_at_16((0., 0., 100., 60.), None);
    let clear = stepped(100., 60., 16., &[]);
    let blocked = stepped(100., 60., 16., &[(1., 20., 21., 40., 20.)]);
    let mut plan = ChamferPlan::prepare_with_stock(op, &fixture().tools[1], &clear, [0., 0., 22.], 1, &NEVER).unwrap();
    assert_eq!(blocked.generation(), clear.generation());
    let err = plan.next_motion_with_stock(&blocked, &NEVER).unwrap_err();
    assert!(err.contains("cone would cut"), "{err}");
    let restored = Stock::from_snapshot(clear.snapshot()).unwrap();
    let first = plan.next_motion_with_stock(&restored, &NEVER).unwrap().unwrap();
    assert_eq!(first.id, 1);
}

#[test]
fn a_chamfer_takes_arc_leads_on_the_side_away_from_the_part() {
    // #510: the arc leads Contour takes, on a chamfer: the plate's outline
    // at Z16, its cone axis 0.755 mm outside it. A 1 mm straight part and a
    // quarter arc of radius 2 each way, the arcs curving away from the
    // plate, so no fed point of the axis comes nearer it than the path.
    let mut op = chamfer_at_16((0., 0., 100., 60.), None);
    let arc = Some(ArcLead {
        radius_mm: 2.,
        sweep_deg: 90.,
    });
    (op.lead_in_mm, op.lead_out_mm, op.lead_in_arc, op.lead_out_arc) = (1., 1., arc, arc);
    let moves = plan_on(&op, &stepped(100., 60., 16., &[])).unwrap();
    let leads: Vec<&Motion> = moves.iter().filter(|m| m.kind == MoveKind::Lead).collect();
    assert!(leads.iter().filter(|m| matches!(m.curve, Curve::Arc { .. })).count() >= 2);
    for w in moves.windows(2) {
        assert_eq!(w[0].curve.end(), w[1].curve.start());
    }
    // The leads (short: the sampling margin is small) never nearer the
    // plate than the path's 0.755 mm.
    let leads: Vec<Motion> = leads.into_iter().cloned().collect();
    let least = nearest_to_box(&leads, (0., 0., 100., 60.));
    assert!(least >= 0.755 - 1e-3, "{least}");
}

// #35: each inside corner of the part is reported with the exact amount of
// the chamfer's top edge the cone leaves there. For two straight walls it is
// the axis offset times (1 / sin(angle / 2) - 1); a part without inside
// corners reports none.
#[test]
fn inside_corners_report_the_exact_unreached_amount() {
    use camlib::planar::{Boundary, Component};
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let spec = m.stock.height().unwrap();
    let plan = |points: &[[f64; 2]]| {
        let mut op = operation();
        op.boundaries = Boundaries::Outer;
        op.region = PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "part".into(),
            boundary_error_mm: 1e-4,
            source: serde_json::Value::Null,
            components: vec![Component {
                outer: Boundary {
                    vertices: points.iter().map(|p| [p[0], p[1], 0.]).collect(),
                },
                holes: vec![],
            }],
        };
        ChamferPlan::prepare(op, &m.tools[1], spec, m.initial_position_mm, 1, &cancel).unwrap()
    };
    let square = plan(&[[10., 10.], [30., 10.], [30., 30.], [10., 30.]]);
    assert!(square.report().inside_corners.is_empty());
    assert_eq!(square.report().max_unreached_corner_mm, 0.);
    // An L with its inside corner at (20, 20).
    let l = plan(&[[10., 10.], [30., 10.], [30., 20.], [20., 20.], [20., 30.], [10., 30.]]);
    let report = l.report();
    assert_eq!(report.inside_corners.len(), 1);
    let corner = &report.inside_corners[0];
    let offset = report.applied_axis_offset_mm;
    assert!((corner.angle_deg - 90.).abs() < 1e-9);
    // The axis turns on the bisector, the offset from both walls.
    assert!((corner.at_mm[0] - (20. + offset)).abs() < 1e-6);
    assert!((corner.at_mm[1] - (20. + offset)).abs() < 1e-6);
    let expected = offset * (std::f64::consts::SQRT_2 - 1.);
    assert!((corner.unreached_mm - expected).abs() < 1e-6, "{}", corner.unreached_mm);
    assert_eq!(report.max_unreached_corner_mm, corner.unreached_mm);
}

#[test]
fn beveled_target_axis_tube_refusal_distinguishes_entry_and_exit_leads() {
    // #781 reproduction: circular hole of radius 4.953 mm, center-cutting
    // 6.35 mm 90-degree sharp-point chamfer mill (cutting_length 3.175 mm),
    // top Z 19.05, width 2.286, width_step 1.15, tip_clearance 0.50.
    // Straight tangent leads move outward toward the circular hole wall:
    // 0/0 and 0.1/0.1 are admitted; 0.5/0 fails on lead-in only; 0/0.5 fails
    // on lead-out only; 0.5/0.5 fails on lead-in first (preserving check order).
    use camlib::planar::{Boundary, Component};
    let mut tool = fixture().tools[1].clone();
    tool.cutter.diameter_mm = 6.35;
    tool.cutter.shank_diameter_mm = 6.35;
    tool.cutter.cutting_length_mm = 3.175;
    tool.cutter.overall_length_mm = 63.5;
    tool.cutter.center_cutting = true;
    #[allow(clippy::approx_constant)] // Exact 1.5708 rad reproducer keeps cone height <= 3.175 mm cutting length.
    let included_angle_rad = 1.5708;
    tool.cutter.shape = CutterShape::Chamfer {
        included_angle_rad,
        tip_diameter_mm: 0.,
    };
    let mut spec = fixture().stock.height().unwrap().clone();
    spec.max_mm = [40., 40., 19.05];
    let r = 4.953;
    let hole = Boundary {
        vertices: vec![[20. + r, 20., -1.], [20. - r, 20., -1.]],
    };
    let make_op = |lead_in: f64, lead_out: f64| {
        let mut op = operation();
        op.id = "dowel_lead_chamfers".into();
        op.boundaries = Boundaries::Holes;
        op.top_z_mm = 19.05;
        op.width_mm = 2.286;
        op.width_step_mm = Some(1.15);
        op.tip_clearance_mm = 0.50;
        op.clearance_z_mm = 25.;
        op.lead_in_mm = lead_in;
        op.lead_out_mm = lead_out;
        op.region = PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "hole-plate".into(),
            boundary_error_mm: 0.,
            source: serde_json::Value::Null,
            components: vec![Component {
                outer: rect_boundary(0., 0., 40., 40.),
                holes: vec![hole.clone()],
            }],
        };
        op
    };
    let prepare = |lead_in: f64, lead_out: f64| {
        ChamferPlan::prepare(
            make_op(lead_in, lead_out),
            &tool,
            &spec,
            [0., 0., 25.],
            1,
            &NEVER,
        )
    };

    // Admitted controls.
    for (li, lo) in [(0., 0.), (0.1, 0.1)] {
        let plan = prepare(li, lo).unwrap_or_else(|e| panic!("leads {li}/{lo} should admit: {e}"));
        assert_eq!(plan.report().loops, 1);
        assert_eq!(plan.report().width_passes, 2);
    }

    // Entry-only failure: identifies loop, component/hole, lead-in, axis-tube check, witness & fix.
    let err_in = prepare(0.5, 0.).err().expect("0.5/0 lead-in must be refused");
    assert!(
        err_in.starts_with("chamfer dowel_lead_chamfers, loop 0 (component 0, hole 0), lead-in: axis-tube clearance check failed (Violation);"),
        "{err_in}"
    );
    assert!(err_in.contains("planned 0.500 mm offset"), "{err_in}");
    assert!(err_in.contains("at tip X"), "{err_in}");
    assert!(err_in.contains("closer by at least"), "{err_in}");
    assert!(err_in.contains("lead_in_mm"), "{err_in}");
    assert!(!err_in.contains("lead-out") && !err_in.contains("lead_out_mm"), "{err_in}");
    assert!(!err_in.contains("neighboring-part"), "{err_in}");

    // Exit-only failure: identifies lead-out specifically.
    let err_out = prepare(0., 0.5).err().expect("0/0.5 lead-out must be refused");
    assert!(
        err_out.starts_with("chamfer dowel_lead_chamfers, loop 0 (component 0, hole 0), lead-out: axis-tube clearance check failed (Violation);"),
        "{err_out}"
    );
    assert!(err_out.contains("planned 0.500 mm offset"), "{err_out}");
    assert!(err_out.contains("at tip X"), "{err_out}");
    assert!(err_out.contains("closer by at least"), "{err_out}");
    assert!(err_out.contains("lead_out_mm"), "{err_out}");
    assert!(!err_out.contains("lead-in") && !err_out.contains("lead_in_mm"), "{err_out}");
    assert!(!err_out.contains("neighboring-part"), "{err_out}");

    // Both leads failing preserves check order (lead-in checked before lead-out).
    let err_both = prepare(0.5, 0.5).err().expect("0.5/0.5 must be refused");
    assert!(err_both.contains(", lead-in: axis-tube clearance check failed (Violation);"), "{err_both}");
}

#[test]
fn beveled_target_refusal_distinguishes_neighboring_part_from_axis_tube() {
    // #781: separate neighboring-part clearance check from axis-tube check,
    // covering contour, lead-in-only, lead-out-only, and an admitted control.
    use camlib::planar::Component;
    let m = fixture();
    let mut tool = m.tools[1].clone();
    tool.cutter.center_cutting = true;
    let mut spec = m.stock.height().unwrap().clone();
    spec.max_mm = [60., 60., 10.];

    let plan_with_neighbor = |neighbor: (f64, f64, f64, f64),
                              lead_in: f64,
                              lead_out: f64,
                              lead_out_arc: Option<ArcLead>| {
        let mut op = operation();
        op.id = "island_bevel".into();
        op.boundaries = Boundaries::Outer;
        op.width_mm = 1.;
        op.lead_in_mm = lead_in;
        op.lead_out_mm = lead_out;
        op.lead_out_arc = lead_out_arc;
        op.region = PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "two-islands".into(),
            boundary_error_mm: 0.,
            source: serde_json::Value::Null,
            components: vec![
                Component {
                    outer: rect_boundary(10., 20., 20., 30.),
                    holes: vec![],
                },
                Component {
                    outer: rect_boundary(neighbor.0, neighbor.1, neighbor.2, neighbor.3),
                    holes: vec![],
                },
            ],
        };
        ChamferPlan::prepare(op, &tool, &spec, [0., 0., 12.], 1, &NEVER)
    };

    // Admitted control: component 1 far away.
    let admitted = plan_with_neighbor((35., 20., 45., 30.), 0., 0., None).unwrap();
    assert_eq!(admitted.report().loops, 2);

    // Neighbor 2 mm to the right of component 0 (X=22..32): axis tube (r=0.75)
    // stays clear of component 0 (X=20), while the real 6 mm 90-deg chamfer cone
    // (radius 1.75 mm at top_z=10) centered at X=20.755 overlaps component 1 by
    // 0.505 mm on the contour itself.
    let err_contour = plan_with_neighbor((22., 20., 32., 30.), 0., 0., None)
        .err()
        .expect("contour must fail neighboring-part check");
    assert!(
        err_contour.starts_with(
            "chamfer island_bevel, loop 0 (component 0, outer boundary), contour: neighboring-part clearance check failed (Violation) against component 1;"
        ),
        "{err_contour}"
    );
    assert!(err_contour.contains("cutter overlaps neighboring component 1"), "{err_contour}");
    assert!(err_contour.contains("at tip X"), "{err_contour}");
    assert!(err_contour.contains("overlap at least"), "{err_contour}");
    assert!(!err_contour.contains("axis-tube"), "{err_contour}");

    // Find component 0's exact lead-in and outward arc lead-out tips so we can
    // place component 1 well clear of both contours (gap > 3.5 mm) yet directly
    // in one lead's path.
    let out_arc = Some(ArcLead {
        radius_mm: 2.,
        sweep_deg: 90.,
    });
    let mut stock = Stock::new(spec.clone()).unwrap();
    let mut probe = plan_with_neighbor((45., 45., 55., 55.), 3., 2., out_arc).unwrap();
    let mut lead_moves = vec![];
    while let Some(mv) = probe.next_motion_with_stock(&stock, &NEVER).unwrap() {
        if mv.kind == MoveKind::Lead {
            lead_moves.push(mv.curve.clone());
        }
        commit(&mut stock, &mv, &tool);
    }
    // Loop 0's straight lead-in is lead_moves[0]; its arc+straight lead-out ends on lead_moves[2].
    let box_around = |p: Vec3, from: Vec3| {
        let dx = p[0] - from[0];
        let dy = p[1] - from[1];
        let l = dx.hypot(dy);
        let cx = p[0] + 2.5 * dx / l;
        let cy = p[1] + 2.5 * dy / l;
        (cx - 2., cy - 2., cx + 2., cy + 2.)
    };
    let in_box = box_around(lead_moves[0].start(), lead_moves[0].end());
    let out_box = box_around(lead_moves[2].end(), lead_moves[2].start());

    // Clear with 0/0 leads; refused on lead-in only when lead_in_mm = 3.
    plan_with_neighbor(in_box, 0., 0., None).expect("contour without leads clears lead-in neighbor");
    let err_lead_in = plan_with_neighbor(in_box, 3., 0., None)
        .err()
        .expect("lead-in must hit neighboring component 1");
    assert!(
        err_lead_in.starts_with(
            "chamfer island_bevel, loop 0 (component 0, outer boundary), lead-in: neighboring-part clearance check failed (Violation) against component 1;"
        ),
        "{err_lead_in}"
    );
    assert!(err_lead_in.contains("lead_in_mm"), "{err_lead_in}");
    assert!(!err_lead_in.contains("axis-tube"), "{err_lead_in}");

    // Clear with 0/0 leads; refused on lead-out only when lead_out_mm = 2 + out_arc.
    plan_with_neighbor(out_box, 0., 0., None)
        .expect("contour without leads clears lead-out neighbor");
    let err_lead_out = plan_with_neighbor(out_box, 0., 2., out_arc)
        .err()
        .expect("lead-out must hit neighboring component 1");
    assert!(
        err_lead_out.starts_with(
            "chamfer island_bevel, loop 0 (component 0, outer boundary), lead-out: neighboring-part clearance check failed (Violation) against component 1;"
        ),
        "{err_lead_out}"
    );
    assert!(err_lead_out.contains("lead_out_mm"), "{err_lead_out}");
    assert!(!err_lead_out.contains("axis-tube"), "{err_lead_out}");
}
