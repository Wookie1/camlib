//! The separate areas of a depth-by-depth clearing, finished one at a time
//! (#26, `camlib::area_order`), and what goes with it: step-up layers entered
//! without a lift, and rapid descents by default. Checked from the emitted
//! moves and the stock they leave, against the same job cut layer by layer
//! (`region_first` off).
use camlib::{
    motion::{Curve, Motion, MoveKind},
    operation::OperationPlan,
    stock::*,
    stream::StreamManifest,
    verification::Status,
};
use serde_json::{Value, json};
use std::sync::atomic::AtomicBool;

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

/// `[x0, y0, x1, y1]`.
type Rect = [f64; 4];

/// A part as the flat areas seen from above, each at its height: all that a
/// column shadow looks at.
fn target(tops: &[(Rect, f64)]) -> Value {
    let mut triangles = vec![];
    for &([x0, y0, x1, y1], z) in tops {
        triangles.push([[x0, y0, z], [x1, y0, z], [x1, y1, z]]);
        triangles.push([[x0, y0, z], [x1, y1, z], [x0, y1, z]]);
    }
    json!({"version": 1, "units": "mm", "triangles": triangles,
        "surface_error_mm": 0., "source": null})
}
/// Roughing with a 6 mm cutter whose holder has `holder` = (its lowest point
/// above the tip, its radius).
fn roughing(size: [f64; 3], tops: &[(Rect, f64)], flutes: f64, holder: (f64, f64)) -> Value {
    let mut v: Value =
        serde_json::from_str(include_str!("../fixtures/operations/roughing-adaptive.json"))
            .unwrap();
    v["stock"]["max_mm"] = json!(size);
    v["stock"]["cell_size_mm"] = json!(0.5);
    let tool = &mut v["tools"][0];
    tool["cutter"]["diameter_mm"] = json!(6.);
    tool["cutter"]["shank_diameter_mm"] = json!(6.);
    tool["cutter"]["cutting_length_mm"] = json!(flutes);
    tool["stickout_mm"] = json!(holder.0);
    tool["gauge_length_mm"] = json!(holder.0 + 30.);
    tool["holders"] = json!([{"z_min_mm": holder.0, "z_max_mm": holder.0 + 30.,
        "radius_min_mm": holder.1, "radius_max_mm": holder.1}]);
    let op = &mut v["operations"][0];
    op["target"] = target(tops);
    op["top_z_mm"] = json!(size[2]);
    op["stepdown_mm"] = json!(4.);
    op["clearance_z_mm"] = json!(size[2] + 8.);
    op["retract_z_mm"] = json!(size[2] + 2.);
    op["feed_z_mm"] = json!(size[2] + 1.);
    op["radial_allowance_mm"] = json!(0.2);
    op["bottom_allowance_mm"] = json!(0.2);
    v["initial_position_mm"] = json!([0., 0., size[2] + 8.]);
    v
}
fn clearing(kind: &str) -> Value {
    match kind {
        "adaptive" => json!({"kind": "adaptive", "path_strategy": "engagement_front",
            "max_radial_engagement_mm": 1.5}),
        "offset" => json!({"kind": "offset", "stepover_mm": 2.5}),
        _ => json!({"kind": "raster", "stepover_mm": 2.5}),
    }
}
/// Two pockets 22 x 22 mm, 12 mm apart, in a 64 x 30 x 12 mm plate that fills
/// its stock: down to Z9, and inside a ledge that wide on to Z4.
fn ledged(ledge: f64, kind: &str, stepup: Option<f64>) -> Value {
    let mut tops = vec![
        ([0., 0., 64., 4.], 12.),
        ([0., 26., 64., 30.], 12.),
        ([0., 4., 4., 26.], 12.),
        ([26., 4., 38., 26.], 12.),
        ([60., 4., 64., 26.], 12.),
    ];
    for x in [4., 38.] {
        let (a, b) = (4. + ledge, 26. - ledge);
        tops.extend([
            ([x, 4., x + 22., a], 9.),
            ([x, b, x + 22., 26.], 9.),
            ([x, a, x + ledge, b], 9.),
            ([x + 22. - ledge, a, x + 22., b], 9.),
            ([x + ledge, a, x + 22. - ledge, b], 4.),
        ]);
    }
    let mut v = roughing([64., 30., 12.], &tops, 20., (30., 8.));
    let op = &mut v["operations"][0];
    op["floor_z_mm"] = json!(4.);
    op["clearing"] = clearing(kind);
    if let Some(stepup) = stepup {
        op["stepup_mm"] = json!(stepup);
    }
    v
}
fn with(mut v: Value, key: &str, value: Value) -> Value {
    v["operations"][0][key] = value;
    v
}

struct Run {
    motions: Vec<Motion>,
    stock: Stock,
    report: Value,
}
/// Plan the job's operation to its end, committing every motion. Every motion
/// is checked against the stock it meets, tool section by tool section, by
/// the run's own stock-contact check; and a rapid down stops at least `near`
/// above every stock cell under the cutter (`None`: at the feed height).
fn run(v: &Value, near: Option<f64>) -> Run {
    let m: StreamManifest = serde_json::from_value(v.clone()).unwrap();
    m.validate().unwrap();
    let r = m.tools[0].cutter.diameter_mm / 2.;
    let op = serde_json::to_value(&m.operations[0]).unwrap();
    let feed_height = op["feed_z_mm"]
        .as_f64()
        .unwrap_or_else(|| op["clearance_z_mm"].as_f64().unwrap());
    let tool = m.tools[0].prepare().unwrap();
    let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    stock.enable_contact_queries(&NEVER).unwrap();
    let [wx, wy] = stock.cell_widths_mm();
    let mut plan = OperationPlan::prepare_with_stock(
        m.operations[0].clone(),
        &m.tools[0],
        &stock,
        m.initial_position_mm,
        1,
        &NEVER,
    )
    .unwrap();
    let mut position = m.initial_position_mm;
    let mut motions: Vec<Motion> = vec![];
    while let Some(motion) = plan.next_motion_with_stock(&stock, &NEVER).unwrap() {
        assert!(motions.len() < 50_000, "unbounded clearing");
        assert_eq!(motion.curve.start(), position, "{motion:?}");
        position = motion.curve.end();
        let from = motion.curve.start();
        if motion.kind == MoveKind::Rapid && position[2] < feed_height {
            assert_eq!([from[0], from[1]], [position[0], position[1]], "{motion:?}");
            let near = near.expect("no rapid goes below the feed height");
            for (i, cell) in stock.cells().iter().enumerate() {
                let c = stock.cell_center(i).unwrap();
                let dx = ((c[0] - position[0]).abs() - wx / 2.).max(0.);
                let dy = ((c[1] - position[1]).abs() - wy / 2.).max(0.);
                if dx.hypot(dy) <= r {
                    assert!(
                        cell.upper_mm <= position[2] - near + 1e-6,
                        "{motion:?} comes nearer than {near} mm to {cell:?} at {c:?}"
                    );
                }
            }
        }
        let contact = camlib::stock_contact::check(
            &stock,
            &tool,
            &motion,
            camlib::stock_contact::Options::default(),
            &NEVER,
        )
        .unwrap();
        assert_eq!(
            contact.status,
            Status::Clear,
            "{motion:?}: {:?}",
            contact.findings.first().map(|f| &f.finding.detail)
        );
        let delta = stock
            .preview_sweep(&tool, &motion, 1., m.sweep, &NEVER)
            .unwrap();
        if motion.kind == MoveKind::Rapid {
            assert_eq!(delta.stats().changed_cells, 0, "a rapid cuts: {motion:?}");
        }
        stock.apply_delta(&delta).unwrap();
        motions.push(motion);
    }
    plan.finish_report(&NEVER).unwrap();
    Run {
        motions,
        stock,
        report: serde_json::to_value(plan.report()).unwrap(),
    }
}
/// Where the cuts lie, by `place` of their middle, each stay counted once.
fn stays<T: PartialEq>(run: &Run, place: impl Fn([f64; 3]) -> T) -> Vec<T> {
    let mut stays = vec![];
    for m in run.motions.iter().filter(|m| m.kind == MoveKind::Cut) {
        let (a, b) = (m.curve.start(), m.curve.end());
        let at = place([(a[0] + b[0]) / 2., (a[1] + b[1]) / 2., a[2]]);
        if stays.last() != Some(&at) {
            stays.push(at);
        }
    }
    stays
}
/// Times the cutter leaves the stock (its top at `top`).
fn lifts(run: &Run, top: f64) -> usize {
    let up = |m: &&Motion| m.curve.start()[2] < top && m.curve.end()[2] >= top;
    run.motions.iter().filter(up).count()
}
/// The rapids' length in plan.
fn travel(run: &Run) -> f64 {
    run.motions
        .iter()
        .filter(|m| m.kind == MoveKind::Rapid)
        .map(|m| {
            let (a, b) = (m.curve.start(), m.curve.end());
            (a[0] - b[0]).hypot(a[1] - b[1])
        })
        .sum()
}
/// The two runs leave the same stock, as far as its cells tell: no cell is
/// certainly higher after one than it can be after the other.
fn same_stock(a: &Stock, b: &Stock, what: &str) {
    for (i, (p, q)) in a.cells().iter().zip(b.cells()).enumerate() {
        assert!(
            p.lower_mm <= q.upper_mm + 1e-6 && q.lower_mm <= p.upper_mm + 1e-6,
            "{what}: {p:?} against {q:?} at {:?}",
            a.cell_center(i)
        );
    }
}
fn curves(run: &Run) -> Vec<(MoveKind, Option<f64>, Curve)> {
    let seen = |m: &Motion| (m.kind, m.feed_mm_min, m.curve.clone());
    run.motions.iter().map(seen).collect()
}

#[test]
fn separate_pockets_are_finished_one_at_a_time_and_leave_the_same_stock() {
    for kind in ["adaptive", "offset", "raster"] {
        for stepup in [None, Some(1.)] {
            let what = format!("{kind}, step-ups {stepup:?}");
            let job = ledged(4., kind, stepup);
            // Only adaptive clearing descends at a rapid: to 1 mm, as near as
            // the feed height is to the stock's top.
            let near = (kind == "adaptive").then_some(1.);
            let on = run(&job, near);
            let off = run(&with(job.clone(), "region_first", json!(false)), near);
            let order = &on.report["area_order"];
            assert_eq!(order["applied"], true, "{what}: {order}");
            assert_eq!(order["areas"], 2, "{what}");
            assert_eq!(order["held_pairs"], 0, "{what}");
            assert_eq!(on.report["region_first_applied"], true, "{what}");
            let layers = on.report["layers"].as_array().unwrap();
            let areas: Vec<u64> = layers
                .iter()
                .map(|l| l["region_index"].as_u64().unwrap())
                .collect();
            assert!(areas.is_sorted(), "{what}: {areas:?}");
            assert_eq!(on.report["completed_layers"], layers.len(), "{what}");
            assert_eq!(off.report["region_first_applied"], false, "{what}");
            assert!(off.report.get("area_order").is_none(), "{what}");
            let whole = off.report["layers"].as_array().unwrap();
            assert_eq!(2 * whole.len(), layers.len(), "{what}");
            // From the moves: over to the other pocket once, not on every
            // layer, and so less way at the rapid.
            let side = |p: [f64; 3]| p[0] < 32.;
            assert_eq!(stays(&on, side).len(), 2, "{what}");
            assert!(stays(&off, side).len() >= 3, "{what}");
            assert!(
                travel(&on) < travel(&off),
                "{what}: {} against {}",
                travel(&on),
                travel(&off)
            );
            same_stock(&on.stock, &off.stock, &what);
            // And nothing certainly stands where the cutter reaches: in the
            // pockets' middles, and with step-ups on the ledges.
            for (i, cell) in on.stock.cells().iter().enumerate() {
                let p = on.stock.cell_center(i).unwrap();
                let x = if p[0] < 32. { p[0] - 4. } else { p[0] - 38. };
                let inset = x.min(22. - x).min(p[1] - 4.).min(26. - p[1]);
                if inset > 4. + 3.3 {
                    assert!(cell.lower_mm < 4.21, "{what}: {cell:?} at {p:?}");
                } else if stepup.is_some() && (0.8..3.7).contains(&inset) {
                    let corner = (x - 11.).abs() > 7.5 && (p[1] - 15.).abs() > 7.5;
                    assert!(corner || cell.lower_mm < 10.01, "{what}: {cell:?} at {p:?}");
                } else if inset < 0. {
                    assert_eq!(cell.lower_mm, 12., "{what}: cut at {p:?}");
                }
            }
        }
    }
}

#[test]
fn step_up_layers_go_on_from_the_layer_below_without_a_lift() {
    // A ledge as wide as a pass takes, and one so narrow that the steering
    // grid gives a link no start beside the wall the layer below ended on.
    for ledge in [4., 0.1] {
        let job = ledged(ledge, "adaptive", Some(1.));
        let on = run(&job, Some(1.));
        let off = run(&with(job.clone(), "region_first", json!(false)), Some(1.));
        let (fewer, more) = (lifts(&on, 12.), lifts(&off, 12.));
        assert!(fewer < more, "ledge {ledge}: {fewer} lifts against {more}");
        // Up inside the cut, straight, and on at depth.
        let rises: Vec<usize> = (0..on.motions.len())
            .filter(|&i| {
                let m = &on.motions[i];
                m.kind == MoveKind::Retract && m.curve.end()[2] < 12.
            })
            .collect();
        assert!(!rises.is_empty(), "ledge {ledge}");
        for i in rises {
            let (a, b) = (on.motions[i].curve.start(), on.motions[i].curve.end());
            assert!([a[0], a[1]] == [b[0], b[1]] && b[2] > a[2], "ledge {ledge}");
            let next = on.motions[i + 1].kind;
            assert!(next.cuts() && next != MoveKind::Plunge, "ledge {ledge}: {next:?}");
        }
        let inside = |m: &&Motion| m.kind == MoveKind::Retract && m.curve.end()[2] < 12.;
        assert_eq!(off.motions.iter().filter(inside).count(), 0);
        same_stock(&on.stock, &off.stock, &format!("ledge {ledge}"));
        // Asked for by name it is the default's plan.
        let asked = run(&with(job, "region_first", json!(true)), Some(1.));
        assert!(curves(&asked) == curves(&on), "ledge {ledge}");
    }
}

/// A 50 x 20 x 13 mm block roughed to two pockets 6 mm apart, 5 mm deep in a
/// frame 6 mm high: one layer over all of it, to Z9, then two pockets of two
/// layers. The holder comes 9 mm above the tip, where the flutes end.
fn framed(holder_radius: f64, kind: &str) -> Value {
    let tops = [
        ([0., 0., 50., 3.], 6.),
        ([0., 17., 50., 20.], 6.),
        ([0., 3., 3., 17.], 6.),
        ([22., 3., 28., 17.], 6.),
        ([47., 3., 50., 17.], 6.),
        ([3., 3., 22., 17.], 1.),
        ([28., 3., 47., 17.], 1.),
    ];
    let mut v = roughing([50., 20., 13.], &tops, 9., (9., holder_radius));
    // Slimmer than the cutter, for it goes down between the walls.
    v["tools"][0]["cutter"]["shank_diameter_mm"] = json!(5.5);
    let op = &mut v["operations"][0];
    op["floor_z_mm"] = json!(1.);
    op["clearing"] = clearing(kind);
    v
}

#[test]
fn an_area_that_splits_deeper_down_is_finished_one_branch_at_a_time() {
    for kind in ["adaptive", "offset"] {
        let on = run(&framed(5., kind), (kind == "adaptive").then_some(1.));
        let order = &on.report["area_order"];
        // Joined through the layer above both.
        assert_eq!((&order["areas"], &order["pieces"]), (&json!(1), &json!(5)), "{order}");
        // (Both pockets are as near the middle of the first layer.)
        let place = |p: [f64; 3]| (p[2].round() as i32, p[2] < 8. && p[0] < 25.);
        let stays = stays(&on, place);
        let first = stays[1].1;
        assert_eq!(
            stays,
            [(9, false), (5, first), (1, first), (5, !first), (1, !first)],
            "{kind}"
        );
        let off = run(
            &with(framed(5., kind), "region_first", json!(false)),
            (kind == "adaptive").then_some(1.),
        );
        same_stock(&on.stock, &off.stock, kind);
    }
}

#[test]
fn a_holder_that_would_reach_a_neighbours_stock_keeps_the_layers_in_order() {
    // At Z1 the holder's lowest point is at Z10: over what the first layer
    // leaves (Z9), so the job runs, but under the stock's top (Z13), and with
    // a radius of 20 mm it reaches over the other pocket. That nothing stands
    // so high there is only known once it is cut: the order is kept. (`run`
    // checks the holder against the stock on every move.)
    for kind in ["adaptive", "offset"] {
        let near = (kind == "adaptive").then_some(1.);
        let job = framed(20., kind);
        let on = run(&job, near);
        let order = &on.report["area_order"];
        assert_eq!(order["applied"], false, "{kind}: {order}");
        assert!(order["held_pairs"].as_u64().unwrap() > 0, "{kind}");
        let reason = order["reason"].as_str().unwrap();
        assert!(reason.contains("section of the tool"), "{reason}");
        let said = on.report["diagnostics"].as_array().unwrap();
        assert!(
            said.iter()
                .any(|d| d.as_str().unwrap().starts_with("kept depth-by-depth roughing:")),
            "{said:?}"
        );
        assert_eq!(on.report["completed_layers"], 3, "{kind}");
        // The plan is the one cut layer by layer, move for move.
        let off = run(&with(job, "region_first", json!(false)), near);
        assert!(curves(&on) == curves(&off), "{kind}");
    }
}

#[test]
fn areas_are_finished_one_at_a_time_under_a_shank_as_wide_as_the_cutter() {
    // Flutes of 5 mm in pockets 12 mm deep: the shank goes down between walls
    // the layers above cut, with nothing to spare (#725). In another order an
    // adaptive layer's passes are others; what is over the flutes is clear all
    // the same. (`run` checks it against the stock on every move.)
    let deep = |kind: &str| {
        let mut v = framed(5., kind);
        v["tools"][0]["cutter"]["cutting_length_mm"] = json!(5.);
        v["tools"][0]["cutter"]["shank_diameter_mm"] = json!(6.);
        v["tools"][0]["stickout_mm"] = json!(30.);
        v["tools"][0]["gauge_length_mm"] = json!(60.);
        v["tools"][0]["holders"] = json!([{"z_min_mm": 30., "z_max_mm": 60.,
            "radius_min_mm": 5., "radius_max_mm": 5.}]);
        v
    };
    for (kind, near) in [("adaptive", Some(1.)), ("offset", None)] {
        let on = run(&deep(kind), near);
        assert_eq!(on.report["area_order"]["applied"], true, "{kind}");
        let off = run(&with(deep(kind), "region_first", json!(false)), near);
        same_stock(&on.stock, &off.stock, kind);
        assert!(lifts(&on, 13.) <= lifts(&off, 13.), "{kind}");
    }
}

#[test]
fn descents_are_fed_all_the_way_only_where_asked() {
    let job = ledged(4., "adaptive", None);
    // 0: no rapid below the feed height (`run` refuses one).
    let fed = run(&with(job.clone(), "rapid_descent_clearance_mm", json!(0.)), None);
    assert!(fed.report.get("rapid_descent_clearance_mm").is_none());
    let rapid = run(&job, Some(1.));
    assert_eq!(rapid.report["rapid_descent_clearance_mm"], 1.);
    let plunged = |run: &Run| -> f64 {
        run.motions
            .iter()
            .filter(|m| m.kind == MoveKind::Plunge)
            .map(|m| m.curve.start()[2] - m.curve.end()[2])
            .sum()
    };
    assert!(
        plunged(&rapid) < plunged(&fed),
        "{} mm plunged against {}",
        plunged(&rapid),
        plunged(&fed)
    );
    let deepest = rapid
        .motions
        .iter()
        .filter(|m| m.kind == MoveKind::Rapid)
        .map(|m| m.curve.end()[2])
        .fold(f64::INFINITY, f64::min);
    assert!(deepest < 12., "{deepest}");
    same_stock(&rapid.stock, &fed.stock, "descents");
    // Stated, it is taken as it is stated.
    let stated = with(job, "rapid_descent_clearance_mm", json!(1.));
    assert!(curves(&run(&stated, Some(1.))) == curves(&rapid));
}

/// Three 16 x 14 mm pockets in a row, 12 mm apart, 6 mm deep in three levels.
fn three_pockets() -> Value {
    let mut v: Value =
        serde_json::from_str(include_str!("../fixtures/operations/adaptive-pocket.json")).unwrap();
    v["stock"]["max_mm"] = json!([78., 20., 10.]);
    let op = &mut v["operations"][0];
    let components: Vec<Value> = [3., 31., 59.]
        .iter()
        .map(|x| {
            json!({"outer": {"vertices": [[x, 3., 0.], [x + 16., 3., 0.],
                [x + 16., 17., 0.], [x, 17., 0.]]}, "holes": []})
        })
        .collect();
    op["region"] = json!({"version": 1, "units": "mm", "name": "three pockets",
        "boundary_error_mm": 0., "components": components, "source": null});
    op["floor_z_mm"] = json!(4.);
    op["stepdown_mm"] = json!(2.);
    v
}

#[test]
fn an_adaptive_pocket_of_several_parts_is_cut_part_by_part() {
    let on = run(&three_pockets(), Some(2.));
    let off = run(&with(three_pockets(), "region_first", json!(false)), Some(2.));
    let which = |p: [f64; 3]| (p[0] / 26.) as usize;
    assert_eq!(stays(&on, which), [0, 1, 2]);
    // Out on one level and back on the next at best.
    assert!(stays(&off, which).len() >= 7, "{:?}", stays(&off, which));
    assert!(travel(&on) < travel(&off), "{} {}", travel(&on), travel(&off));
    let listed = |run: &Run| -> Vec<(Option<u64>, f64)> {
        let layers = run.report["layers"].as_array().unwrap();
        layers
            .iter()
            .map(|l| (l["region_index"].as_u64(), l["tip_z_mm"].as_f64().unwrap()))
            .collect()
    };
    let expected: Vec<_> = (0..3)
        .flat_map(|area| [8., 6., 4.].map(|z| (Some(area), z)))
        .collect();
    assert_eq!(listed(&on), expected);
    assert_eq!(on.report["completed_layers"], 9);
    assert_eq!(on.report["area_order"]["areas"], 3);
    assert_eq!(listed(&off), [(None, 8.), (None, 6.), (None, 4.)]);
    assert!(off.report.get("area_order").is_none());
    same_stock(&on.stock, &off.stock, "three pockets");
    // A holder wide enough to reach the next pocket, but over the stock.
    let mut wide = three_pockets();
    wide["tools"][0]["holders"][0]["radius_min_mm"] = json!(16.);
    wide["tools"][0]["holders"][0]["radius_max_mm"] = json!(16.);
    let high = run(&wide, Some(2.));
    assert!(curves(&high) == curves(&on), "30 mm above the tip it reaches nothing");
}

#[test]
fn the_choice_of_order_is_read_and_written_as_it_was_saved() {
    for (job, kind) in [
        (ledged(4., "offset", None), "roughing"),
        (three_pockets(), "adaptive_pocket"),
    ] {
        let read = |v: &Value| serde_json::from_value::<StreamManifest>(v.clone());
        let written = |v: &Value| {
            let m = read(v).unwrap();
            serde_json::to_value(&m.operations[0]).unwrap()
        };
        // Unset it is not written; `true` is what earlier versions wrote.
        assert_eq!(written(&job)["kind"], kind);
        assert!(written(&job).get("region_first").is_none(), "{kind}");
        for on in [true, false] {
            let saved = with(job.clone(), "region_first", json!(on));
            assert_eq!(written(&saved)["region_first"], on, "{kind}");
        }
        assert!(read(&with(job, "region_first", json!("yes"))).is_err(), "{kind}");
    }
}

#[test]
fn preparing_an_order_stops_when_cancelled_and_a_run_goes_on_after_it() {
    let stopped = AtomicBool::new(true);
    let going = AtomicBool::new(false);
    for job in [ledged(4., "adaptive", Some(2.)), three_pockets()] {
        let m: StreamManifest = serde_json::from_value(job).unwrap();
        let start = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let prepare = |stock: &Stock, cancel: &AtomicBool| {
            OperationPlan::prepare_with_stock(
                m.operations[0].clone(),
                &m.tools[0],
                stock,
                m.initial_position_mm,
                1,
                cancel,
            )
        };
        let error = prepare(&start, &stopped).err().unwrap();
        assert!(error.contains("cancelled"), "{error}");
        let tool = m.tools[0].prepare().unwrap();
        // The same moves with every call asked for in vain first.
        let mut plans = vec![];
        for interrupted in [false, true] {
            let mut stock = start.clone();
            let mut plan = prepare(&stock, &going).unwrap();
            let mut motions = vec![];
            loop {
                if interrupted {
                    let error = plan.next_motion_with_stock(&stock, &stopped).unwrap_err();
                    assert!(error.contains("cancelled"), "{error}");
                }
                let Some(motion) = plan.next_motion_with_stock(&stock, &going).unwrap() else {
                    break;
                };
                let delta = stock
                    .preview_sweep(&tool, &motion, 1., m.sweep, &going)
                    .unwrap();
                stock.apply_delta(&delta).unwrap();
                motions.push((motion.kind, motion.curve));
            }
            plans.push(motions);
        }
        assert!(plans[0] == plans[1], "an interrupted run is another run");
    }
}
