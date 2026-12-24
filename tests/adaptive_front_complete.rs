//! Full-operation regression for the frozen real CAD case, planned by the
//! engagement front (the stock_front planner it was saved from was removed
//! in #190). Independent prism
//! checks are continuous; point/angular probes are explicitly corroboration.
use camlib::{
    motion::{Curve, Motion, MoveKind, WorkFrame},
    operation::OperationPlan,
    planar::{Boundary, Component, PlanarRegion},
    stock::Stock,
    stream::StreamManifest,
    verification::{BodyRole, Options, Prism, Representation, Scene, Status},
};
use std::f64::consts::TAU;

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;
fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "independent prism".into(),
        boundary_error_mm: 0.,
        source: serde_json::Value::Null,
        components: vec![Component {
            outer: Boundary {
                vertices: vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]],
            },
            holes: vec![],
        }],
    }
}
fn scene() -> Scene {
    let boxes = [
        (0., 0., 26., 3., 10.),
        (0., 23., 26., 26., 10.),
        (0., 3., 3., 23., 10.),
        (23., 3., 26., 23., 10.),
        (11., 11., 23., 23., 10.),
        (0., 0., 26., 26., 8.),
    ];
    Scene {
        version: 1,
        units: "mm".into(),
        id: "independent-l-part".into(),
        revision: "1".into(),
        work_to_machine: WorkFrame {
            origin_mm: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 1., 0.],
            z: [0., 0., 1.],
        },
        machine: None,
        bodies: boxes
            .into_iter()
            .enumerate()
            .map(|(i, (x0, y0, x1, y1, z))| Prism {
                id: format!("part-{i}"),
                role: BodyRole::ProtectedTarget,
                footprint: rectangle(x0, y0, x1, y1),
                z_min_mm: 0.,
                z_max_mm: z,
                z_error_mm: 0.,
                representation: Representation::SolidPrism,
            })
            .collect(),
    }
}
fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0] * d[0] + d[1] * d[1];
    let t = if l == 0. {
        0.
    } else {
        ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l
    }
    .clamp(0., 1.);
    dist(p, [a[0] + t * d[0], a[1] + t * d[1]])
}
fn distance(curve: &Curve, p: [f64; 2]) -> f64 {
    let (a, b) = (curve.start(), curve.end());
    let (a, b) = ([a[0], a[1]], [b[0], b[1]]);
    match *curve {
        Curve::Line { .. } => segment(p, a, b),
        Curve::Arc {
            center, sweep_rad, ..
        } => {
            let c = [center[0], center[1]];
            let start = (a[1] - c[1]).atan2(a[0] - c[0]);
            let theta = (p[1] - c[1]).atan2(p[0] - c[0]);
            let travel = if sweep_rad > 0. {
                (theta - start).rem_euclid(TAU)
            } else {
                (start - theta).rem_euclid(TAU)
            };
            let end = dist(p, a).min(dist(p, b));
            if sweep_rad.abs() >= TAU - 1e-10 || travel <= sweep_rad.abs() + 1e-10 {
                end.min((dist(p, c) - dist(a, c)).abs())
            } else {
                end
            }
        }
        _ => f64::INFINITY,
    }
}
// Independent exact C = erosion of the analytic L by radius3. In addition to
// six line boundaries, its re-entrant corner is the radius3 quarter circle.
fn distance_to_centres(p: [f64; 2]) -> f64 {
    if (6. ..=20.).contains(&p[0])
        && (6. ..=20.).contains(&p[1])
        && (11. - p[0]).max(0.).hypot((11. - p[1]).max(0.)) >= 3.
    {
        return 0.;
    }
    let edges = [
        ([6., 6.], [20., 6.]),
        ([20., 6.], [20., 8.]),
        ([20., 8.], [11., 8.]),
        ([8., 11.], [8., 20.]),
        ([8., 20.], [6., 20.]),
        ([6., 20.], [6., 6.]),
    ];
    let mut d = edges
        .into_iter()
        .map(|(a, b)| segment(p, a, b))
        .fold(f64::INFINITY, f64::min);
    d = d.min(dist(p, [8., 11.])).min(dist(p, [11., 8.]));
    if p[0] <= 11. && p[1] <= 11. {
        d = d.min((dist(p, [11., 11.]) - 3.).abs());
    }
    d
}
fn known_empty(history: &[Motion], p: [f64; 2], z: f64, r: f64) -> bool {
    if (0..2).any(|k| p[k] < 0. || p[k] > 26.) {
        return true;
    }
    history.iter().any(|m| {
        m.kind != MoveKind::Rapid
            && m.curve.start()[2] == m.curve.end()[2]
            && m.curve.start()[2] <= z
            && distance(&m.curve, p) <= r + 1e-7
    })
}
#[test]
fn saved_real_cad_front_completes_reachable_pocket_instead_of_stalling() {
    saved_real_cad_case(false, false);
}

#[test]
fn saved_real_cad_conventional_front_completes_reachable_pocket() {
    saved_real_cad_case(true, false);
}

#[test]
fn saved_real_cad_rotated_climb_front_completes_reachable_pocket() {
    saved_real_cad_case(false, true);
}

fn saved_real_cad_case(conventional: bool, rotated: bool) {
    let saved: serde_json::Value = serde_json::from_str(include_str!(
        "../fixtures/regressions/disconnected-pocket.json"
    ))
    .unwrap();
    let mut manifest: StreamManifest = serde_json::from_value(saved["manifest"].clone()).unwrap();
    let camlib::pocket::Operation::AdaptivePocket(op) = &mut manifest.operations[0] else {
        panic!("saved case must be adaptive");
    };
    op.cutting_sense = Some(if conventional {
        camlib::adaptive::CuttingSense::Conventional
    } else {
        camlib::adaptive::CuttingSense::Climb
    });
    let mut geometry = scene();
    if rotated {
        for region in std::iter::once(&mut op.pocket.region)
            .chain(geometry.bodies.iter_mut().map(|body| &mut body.footprint))
        {
            for component in &mut region.components {
                for boundary in std::iter::once(&mut component.outer).chain(&mut component.holes) {
                    for p in &mut boundary.vertices {
                        let [x, y, _] = *p;
                        p[0] = 26. - y;
                        p[1] = x;
                    }
                }
            }
        }
    }
    let tool = manifest.tools[0].prepare().unwrap();
    let r = tool.cutter().definition().diameter_mm / 2.;
    let verifier = geometry
        .prepare(Options {
            spatial_resolution_mm: 1e-5,
            // The wall pass runs at the walls' exact offset: resolving it at
            // 10 micron takes more work than the default budget.
            max_nodes: 1_000_000,
            max_boundary_tests: 100_000_000,
            ..Default::default()
        })
        .unwrap();
    let mut stock = Stock::new(manifest.stock.height().unwrap().clone()).unwrap();
    let mut plan = OperationPlan::prepare_with_stock(
        manifest.operations[0].clone(),
        &manifest.tools[0],
        &stock,
        manifest.initial_position_mm,
        1,
        &NEVER,
    )
    .unwrap();
    let mut count = 0;
    let mut history = Vec::new();
    let mut reentry_descents = 0;
    // The length of the passes, and of it where there is material past
    // straight ahead on the side a pass leaves cleared: five places on every
    // move, each for a fifth of it.
    let (mut length, mut past_front) = (0., 0.);
    let started = std::time::Instant::now();
    loop {
        let next = plan.next_motion_with_stock(&stock, &NEVER);
        let motion = match next {
            Ok(Some(m)) => m,
            Ok(None) => break,
            Err(e) => panic!(
                "incomplete after {count}: {e}; last={:?}; report={}",
                history.last(),
                serde_json::to_string(&plan.report()).unwrap()
            ),
        };
        count += 1;
        if count % 64 == 0 {
            let report = serde_json::to_value(plan.report()).unwrap();
            eprintln!(
                "front {count} {:?} volume={} front={}",
                started.elapsed(),
                stock.volume().removed_lower_mm3,
                report["front"]
            );
        }
        assert!(count < 10000, "front did not complete in bounded work");
        let checked = verifier.verify_motion(&tool, &motion, &NEVER).unwrap();
        assert_eq!(
            checked.status,
            Status::Clear,
            "independent full-motion part/assembly check: {:?}",
            checked.findings
        );
        if motion.kind == MoveKind::Plunge && motion.curve.end()[2] == 9. && !history.is_empty() {
            reentry_descents += 1;
            assert_eq!(motion.feed_mm_min, Some(150.));
            let p = motion.curve.end();
            for radial in [0., 0.5, 1.] {
                for i in 0..16 {
                    let a = TAU * i as f64 / 16.;
                    let q = [p[0] + radial * r * a.cos(), p[1] + radial * r * a.sin()];
                    assert!(
                        known_empty(&history, q, p[2], r),
                        "re-entry into uncut column at{q:?}"
                    );
                }
            }
        }
        // The sides of a cutting pass. Entry moves (at the entry feed) are
        // a full-width bore or slot, and stay-down links may graze stock on
        // either side; neither has a material side.
        if count > 4
            && motion.curve.start()[2] == 9.
            && motion.curve.end()[2] == 9.
            && motion.kind == MoveKind::Cut
            && motion.feed_mm_min == Some(600.)
        {
            let path = motion.curve.prepare(1e-5).unwrap();
            for i in 0..=4 {
                let f = i as f64 / 4.;
                let p = path.position(f).unwrap();
                let heading = match motion.curve {
                    Curve::Line { start, end } => (end[1] - start[1]).atan2(end[0] - start[0]),
                    Curve::Arc {
                        start,
                        center,
                        sweep_rad,
                        ..
                    } => {
                        (start[1] - center[1]).atan2(start[0] - center[0])
                            + f * sweep_rad
                            + sweep_rad.signum() * std::f64::consts::PI / 2.
                    }
                    _ => unreachable!(),
                };
                // The move's own sweep up to here is cut too (a tight turn
                // arc clears the inside of its turn).
                let prefix = match motion.curve {
                    Curve::Line { start, .. } => Curve::Line { start, end: p },
                    Curve::Arc {
                        start,
                        center,
                        plane,
                        sweep_rad,
                        ..
                    } => Curve::Arc {
                        start,
                        end: p,
                        center,
                        plane,
                        sweep_rad: f * sweep_rad,
                    },
                    _ => unreachable!(),
                };
                let mut contact = 0;
                let mut crosses = false;
                for j in 0..720 {
                    let a = TAU * (j as f64 + 0.5) / 720.;
                    let q = [p[0] + r * a.cos(), p[1] + r * a.sin()];
                    if !known_empty(&history, q, 9., r) && distance(&prefix, q) >= r - 1e-6 {
                        contact += 1;
                        // The material side of a pass: lines, and arcs that
                        // turn no tighter than the cutter. On a tighter turn
                        // arc between passes (0.27 mm radius here, cutter
                        // 2 mm) the contact can reach a few degrees past the
                        // cutter's front; the contact bound below still holds.
                        let sided = match motion.curve {
                            Curve::Arc { start, center, .. } => {
                                dist([start[0], start[1]], [center[0], center[1]]) >= r
                            }
                            _ => true,
                        };
                        // A degree is two samples.
                        let past = (a - heading).sin() * if conventional { -1. } else { 1. };
                        crosses |= sided && past > 1f64.to_radians().sin();
                    }
                }
                length += path.length_mm() / 5.;
                past_front += if crosses { path.length_mm() / 5. } else { 0. };
                assert!(
                    contact as f64 / 2. <= 92.,
                    "sampled engagement exceeds bound with angular-bin reserve"
                );
            }
        }
        let delta = stock
            .preview_sweep(&tool, &motion, 1., manifest.sweep, &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        history.push(motion);
    }
    // Material lies to the pass's own side, but for where it turns into the
    // front: by the benchmark's pockets on under 1% of the way (the proof
    // bounds how much of the rim is in contact, not where on it).
    eprintln!("material past straight ahead on {past_front:.2} of {length:.0} mm");
    assert!(length > 100., "{length} mm looked at");
    assert!(
        past_front <= 0.01 * length,
        "material past straight ahead on {past_front} of {length} mm"
    );
    plan.finish_report(&NEVER).unwrap();
    let report = serde_json::to_value(plan.report()).unwrap();
    eprintln!(
        "complete CAD front conventional={conventional},rotated={rotated}, {count} motions: {report}"
    );
    assert_eq!(
        report["completed_layers"].as_u64().unwrap() as usize,
        report["layers"].as_array().unwrap().len()
    );
    assert_eq!(report["geometric_residual_status"], "estimated");
    for layer in report["layers"].as_array().unwrap() {
        assert!(
            layer["clearing"]["proven_max_engagement_deg"]
                .as_f64()
                .unwrap()
                <= report["max_engagement_deg"].as_f64().unwrap() + 1e-9
        );
    }
    assert_eq!(report["helical_entries"], 1);
    // Both unrotated and rotated L-pockets now complete via stay-down links
    // without mid-level lifts (while still passing the re-entry column proof
    // above if any plunge occurs).
    assert!(
        reentry_descents > 0
            || report["layers"][0]["clearing"]["stay_down_links"]
                .as_u64()
                .unwrap()
                > 0,
        "expected stay-down clearing or re-entry continuation"
    );
    assert!(stock.volume().removed_lower_mm3 > 180.);
    // Independent dense remaining-stock corroboration across the analytic
    // reachable domain, inset0.02mm to separate construction/numeric boundaries.
    let [nx, _] = stock.dimensions();
    let widths = stock.cell_widths_mm();
    for ix in 0..130 {
        for iy in 0..130 {
            let p = [(ix as f64 + 0.37) * 0.2, (iy as f64 + 0.37) * 0.2];
            let empty = known_empty(&history, p, 9., r);
            let source_p = if rotated { [p[1], 26. - p[0]] } else { p };
            if distance_to_centres(source_p) < 2.98 {
                assert!(empty, "reachable stock remains at{p:?}");
            }
            let exact = if empty { 9. } else { 10. };
            let x = (p[0] / widths[0]) as usize;
            let y = (p[1] / widths[1]) as usize;
            let h = stock.cells()[y * nx + x];
            assert!(
                h.lower_mm <= exact + 1e-8 && h.upper_mm >= exact - 1e-8,
                "stock bounds miss independent height at{p:?}: {h:?} vs{exact}"
            );
        }
    }
}

// Small independent rectilinear corpus exercises real component/depth resets.
// The full L cases above cover concavity and both material sides.
#[test]
fn adaptive_pocket_completes_disconnected_components_at_two_depths() {
    let saved: serde_json::Value = serde_json::from_str(include_str!(
        "../fixtures/regressions/disconnected-pocket.json"
    ))
    .unwrap();
    let mut manifest: StreamManifest = serde_json::from_value(saved["manifest"].clone()).unwrap();
    manifest.stock.height_mut().unwrap().max_mm = [28., 16., 10.];
    let camlib::pocket::Operation::AdaptivePocket(op) = &mut manifest.operations[0] else {
        panic!("saved case must be adaptive");
    };
    let rectangles = [(3., 3., 13., 13.), (15., 3., 25., 13.)];
    op.pocket.region.components = rectangles
        .iter()
        .map(|&(a, b, c, d)| rectangle(a, b, c, d).components.remove(0))
        .collect();
    op.pocket.region.name = "two disconnected pockets".into();
    op.pocket.region.source = serde_json::Value::Null;
    op.pocket.floor_z_mm = 8.;
    op.pocket.stepdown_mm = 1.;
    let tool = manifest.tools[0].prepare().unwrap();
    let mut geometry = scene();
    let boxes = [
        (0., 0., 28., 3., 10.),
        (0., 13., 28., 16., 10.),
        (0., 3., 3., 13., 10.),
        (13., 3., 15., 13., 10.),
        (25., 3., 28., 13., 10.),
        (0., 0., 28., 16., 8.),
    ];
    geometry.bodies = boxes
        .into_iter()
        .enumerate()
        .map(|(i, (a, b, c, d, z))| Prism {
            id: format!("independent-part-{i}"),
            role: BodyRole::ProtectedTarget,
            footprint: rectangle(a, b, c, d),
            z_min_mm: 0.,
            z_max_mm: z,
            z_error_mm: 0.,
            representation: Representation::SolidPrism,
        })
        .collect();
    let verifier = geometry
        .prepare(Options {
            spatial_resolution_mm: 1e-5,
            max_nodes: 1_000_000,
            max_boundary_tests: 100_000_000,
            // Explicit 10micron machining tolerance; fixtures/noncutting parts
            // and all side/bottom boundaries below the top cap remain strict.
            target_floor_tolerance_mm: Some(0.01),
            ..Default::default()
        })
        .unwrap();
    let mut stock = Stock::new(manifest.stock.height().unwrap().clone()).unwrap();
    let mut plan = OperationPlan::prepare_with_stock(
        manifest.operations[0].clone(),
        &manifest.tools[0],
        &stock,
        manifest.initial_position_mm,
        1,
        &NEVER,
    )
    .unwrap();
    let mut history = Vec::new();
    let mut floors = std::collections::BTreeSet::new();
    while let Some(motion) = plan
        .next_motion_with_stock(&stock, &NEVER)
        .unwrap_or_else(|e| {
            panic!(
                "multi-component/depth incomplete at {}: {e}; {}",
                history.len(),
                serde_json::to_string(&plan.report()).unwrap()
            )
        })
    {
        assert!(
            history.len() < 10000,
            "multi-component/depth did not complete"
        );
        let checked = verifier.verify_motion(&tool, &motion, &NEVER).unwrap();
        assert_eq!(
            checked.status,
            Status::Clear,
            "motion {motion:?}: {:?}",
            checked.findings
        );
        if motion.curve.start()[2] == motion.curve.end()[2] && motion.kind != MoveKind::Rapid {
            floors.insert(motion.curve.end()[2] as i32);
        }
        let delta = stock
            .preview_sweep(&tool, &motion, 1., manifest.sweep, &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        history.push(motion);
    }
    plan.finish_report(&NEVER).unwrap();
    let report = serde_json::to_value(plan.report()).unwrap();
    eprintln!(
        "complete disconnected/depth {} motions: {}",
        history.len(),
        report
    );
    assert_eq!(report["geometric_residual_status"], "estimated");
    // Two pockets of two levels, the one finished before the other (#26).
    assert_eq!(report["completed_layers"], 4);
    let order: Vec<_> = report["layers"]
        .as_array()
        .unwrap()
        .iter()
        .map(|l| (l["region_index"].as_u64().unwrap(), l["tip_z_mm"].as_f64().unwrap()))
        .collect();
    assert_eq!(order, [(0, 9.), (0, 8.), (1, 9.), (1, 8.)]);
    assert_eq!(floors, std::collections::BTreeSet::from([8, 9]));
    assert!(stock.volume().removed_lower_mm3 > 300.);
    // Analytic reachable C for each 10mm square is its radius3 inset.
    // Dense probes corroborate remaining stock, while production completion
    // still requires the conservative whole-tile domain certificate.
    for &(a, b, c, d) in &rectangles {
        for i in 0..50 {
            for j in 0..50 {
                let p = [a + (i as f64 + 0.37) * 0.2, b + (j as f64 + 0.37) * 0.2];
                let q = [p[0].clamp(a + 3., c - 3.), p[1].clamp(b + 3., d - 3.)];
                if dist(p, q) < 2.98 {
                    assert!(known_empty(&history, p, 8., 2.), "stock remains at {p:?}");
                }
            }
        }
    }
}

// Single-component cross/chambered pocket with a wider central chamber and two
// opposing arms extending beyond `3 * keep_down = 36 mm` from the opposite end:
// the helix opens in the wider center chamber, clears one arm out to its tip,
// and then MUST lift and plunge re-enter to clear the opposite arm — preserving
// mandatory coverage of the independent plunge-feed and cleared-column checks
// after the rotated L-pocket learned to finish via stay-down links alone.
#[test]
fn elongated_pocket_exercises_mandatory_reentry_descent_checks() {
    let saved: serde_json::Value = serde_json::from_str(include_str!(
        "../fixtures/regressions/disconnected-pocket.json"
    ))
    .unwrap();
    let mut manifest: StreamManifest = serde_json::from_value(saved["manifest"].clone()).unwrap();
    manifest.stock.height_mut().unwrap().max_mm = [101., 22., 10.];
    let camlib::pocket::Operation::AdaptivePocket(op) = &mut manifest.operations[0] else {
        panic!("saved case must be adaptive");
    };
    // Single simple polygon: central 16x16 chamber (40..56, 3..19) with a left
    // arm (3..40, 6..16) and right arm (56..98, 6..16).
    let poly = vec![
        [3., 6., 0.],
        [40., 6., 0.],
        [40., 3., 0.],
        [56., 3., 0.],
        [56., 6., 0.],
        [98., 6., 0.],
        [98., 16., 0.],
        [56., 16., 0.],
        [56., 19., 0.],
        [40., 19., 0.],
        [40., 16., 0.],
        [3., 16., 0.],
    ];
    let mut reg = rectangle(3., 3., 98., 19.);
    reg.components[0].outer = Boundary { vertices: poly };
    reg.name = "chambered re-entry pocket".into();
    reg.source = serde_json::Value::Null;
    op.pocket.region = reg;
    op.pocket.floor_z_mm = 9.;
    op.pocket.stepdown_mm = 1.;
    let tool = manifest.tools[0].prepare().unwrap();
    let r = 2.;
    let mut geometry = scene();
    let boxes = [
        (0., 0., 101., 3., 10.),
        (0., 19., 101., 22., 10.),
        (0., 3., 3., 19., 10.),
        (98., 3., 101., 19., 10.),
        (3., 3., 40., 6., 10.),
        (56., 3., 98., 6., 10.),
        (3., 16., 40., 19., 10.),
        (56., 16., 98., 19., 10.),
        (0., 0., 101., 22., 9.),
    ];
    geometry.bodies = boxes
        .into_iter()
        .enumerate()
        .map(|(i, (a, b, c, d, z))| Prism {
            id: format!("independent-chambered-{i}"),
            role: BodyRole::ProtectedTarget,
            footprint: rectangle(a, b, c, d),
            z_min_mm: 0.,
            z_max_mm: z,
            z_error_mm: 0.,
            representation: Representation::SolidPrism,
        })
        .collect();
    let verifier = geometry
        .prepare(Options {
            spatial_resolution_mm: 1e-5,
            max_nodes: 1_000_000,
            max_boundary_tests: 100_000_000,
            target_floor_tolerance_mm: Some(0.01),
            ..Default::default()
        })
        .unwrap();
    let mut stock = Stock::new(manifest.stock.height().unwrap().clone()).unwrap();
    let mut plan = OperationPlan::prepare_with_stock(
        manifest.operations[0].clone(),
        &manifest.tools[0],
        &stock,
        manifest.initial_position_mm,
        1,
        &NEVER,
    )
    .unwrap();
    let mut history = Vec::new();
    let mut reentry_descents = 0usize;
    while let Some(motion) = plan
        .next_motion_with_stock(&stock, &NEVER)
        .unwrap_or_else(|e| panic!("chambered pocket incomplete at {}: {e}", history.len()))
    {
        assert!(history.len() < 10000, "chambered pocket did not complete");
        let checked = verifier.verify_motion(&tool, &motion, &NEVER).unwrap();
        assert_eq!(
            checked.status,
            Status::Clear,
            "independent full-motion check: {:?}",
            checked.findings
        );
        if motion.kind == MoveKind::Plunge && motion.curve.end()[2] == 9. && !history.is_empty() {
            reentry_descents += 1;
            assert_eq!(motion.feed_mm_min, Some(150.));
            let p = motion.curve.end();
            for radial in [0., 0.5, 1.] {
                for i in 0..16 {
                    let a = TAU * i as f64 / 16.;
                    let q = [p[0] + radial * r * a.cos(), p[1] + radial * r * a.sin()];
                    assert!(
                        known_empty(&history, q, p[2], r),
                        "re-entry into uncut column at {q:?}"
                    );
                }
            }
        }
        let delta = stock
            .preview_sweep(&tool, &motion, 1., manifest.sweep, &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        history.push(motion);
    }
    plan.finish_report(&NEVER).unwrap();
    let report = serde_json::to_value(plan.report()).unwrap();
    assert_eq!(report["completed_layers"], 1);
    assert_eq!(report["helical_entries"], 1);
    assert!(
        reentry_descents > 0,
        "chambered pocket must exercise mid-level re-entry descent (report={report})"
    );
    // Analytic reachable interiors of the arms and center chamber (inset by r+1 = 3 mm).
    for &(a, b, c, d) in &[(3., 6., 98., 16.), (40., 3., 56., 19.)] {
        for i in 0..60 {
            for j in 0..12 {
                let p = [
                    a + (i as f64 + 0.37) * ((c - a) / 60.),
                    b + (j as f64 + 0.37) * ((d - b) / 12.),
                ];
                let q = [p[0].clamp(a + 3., c - 3.), p[1].clamp(b + 3., d - 3.)];
                if dist(p, q) < 2.98 {
                    assert!(known_empty(&history, p, 9., r), "stock remains at {p:?}");
                }
            }
        }
    }
}
