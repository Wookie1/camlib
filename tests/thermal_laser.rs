//! Laser cutting (#305): power and feed per feature, feed and power ramps at
//! corners, and fly cutting. Every expected position, power and feed is worked
//! out here from the drawn geometry and the declared values; the beam is
//! followed from the events as a controller would run them.
use camlib::{
    dynamics::{JunctionMode, Policy, Settings, schedule},
    motion::*,
    planar::{Boundary, Component, PlanarRegion},
    stock::*,
    stock_contact,
    thermal::{ThermalCutOperation, ThermalCutPlan},
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
    verification::Status,
};
use serde_json::{Value, json};
use std::sync::atomic::AtomicBool;

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

const KERF: f64 = 1.;
/// The kerf path's distance from a drawn edge: half the kerf, and half of
/// `boundary_tolerance_mm` (0.01).
const OFFSET: f64 = KERF / 2. + 0.005;

fn head() -> ToolAssembly {
    ToolAssembly {
        id: "laser".into(),
        cutter: Cutter {
            id: "nozzle".into(),
            name: String::new(),
            shape: CutterShape::Beam,
            diameter_mm: KERF,
            cutting_length_mm: 1.,
            overall_length_mm: 40.,
            shank_diameter_mm: 8.,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 30.,
        gauge_length_mm: 60.,
        holders: vec![HolderSection {
            z_min_mm: 30.,
            z_max_mm: 60.,
            radius_min_mm: 15.,
            radius_max_mm: 15.,
        }],
    }
}

fn polygon(points: &[[f64; 2]]) -> Boundary {
    Boundary {
        vertices: points.iter().map(|p| [p[0], p[1], 0.]).collect(),
    }
}
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Boundary {
    polygon(&[[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
}
fn circle(c: [f64; 2], r: f64) -> Boundary {
    Boundary {
        vertices: vec![[c[0] + r, c[1], 1.], [c[0] - r, c[1], 1.]],
    }
}
fn region(components: Vec<Component>) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "parts".into(),
        boundary_error_mm: 0.,
        components,
        source: Value::Null,
    }
}
fn part(outer: Boundary, holes: Vec<Boundary>) -> Component {
    Component { outer, holes }
}

fn spec() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [120., 80., 1.],
        cell_size_mm: 0.25,
        max_cells: 1 << 22,
    }
}

fn operation(parts: &PlanarRegion, extra: Value) -> ThermalCutOperation {
    let mut value = json!({
        "id": "laser-cut", "tool": "laser", "parts": parts, "feed_mm_min": 3000.,
        "power_percent": 80., "cut_height_mm": 1.,
        "lead_in": {"length_mm": 1., "radius_mm": 1.}, "lead_out": {"length_mm": 0.5, "radius_mm": 1.},
        "head_limits": {"power_percent": [10., 100.], "feed_mm_min": [300., 12000.]},
        "tolerance_mm": 1e-5, "work_offset": 1, "tool_number": 1, "length_register": 1
    });
    for (k, v) in extra.as_object().unwrap() {
        value[k] = v.clone();
    }
    serde_json::from_value(value).unwrap()
}

fn run(op: ThermalCutOperation) -> Result<(Vec<Event>, ThermalCutPlan, Stock), String> {
    let cancel = AtomicBool::new(false);
    let tool = head();
    let prepared = tool.prepare().unwrap();
    let initial = [0., 0., 2.];
    let mut stock = Stock::new(spec()).unwrap();
    stock.enable_contact_queries(&cancel).unwrap();
    let mut plan = ThermalCutPlan::prepare(op, &tool, &spec(), initial, 1, &cancel)?;
    let mut events = plan.prefix_events();
    events.extend(plan.take_events());
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel)? {
        let report =
            stock_contact::check(&stock, &prepared, &m, Default::default(), &cancel).unwrap();
        assert_eq!(report.status, Status::Clear, "{m:?}");
        let d = stock
            .preview_sweep(&prepared, &m, 1., SweepOptions::default(), &cancel)
            .unwrap();
        stock.apply_delta(&d).unwrap();
        events.push(Event::Motion { motion: m });
        events.extend(plan.take_events());
    }
    plan.finish_report(&cancel).unwrap();
    // The whole program is valid as a controller-independent program.
    program(events.clone()).validate(None).unwrap();
    Ok((events, plan, stock))
}
fn refused(op: ThermalCutOperation) -> String {
    run(op).err().unwrap()
}

fn program(events: Vec<Event>) -> Program {
    Program {
        version: 1,
        id: "p".into(),
        revision: "1".into(),
        units: "mm".into(),
        tolerance_mm: 1e-5,
        frame: WorkFrame::identity(),
        initial_position_mm: [0., 0., 2.],
        tools: vec![head()],
        events,
    }
}

/// Whether the sheet is cut through at p, and whether it is whole there.
fn at(stock: &Stock, p: [f64; 2]) -> (bool, bool) {
    let s = stock.spec();
    let nx = ((s.max_mm[0] - s.min_mm[0]) / s.cell_size_mm).round() as usize;
    let i = (p[0] / s.cell_size_mm) as usize;
    let j = (p[1] / s.cell_size_mm) as usize;
    let c = stock.cells()[j * nx + i];
    (c.upper_mm == 0., c.lower_mm == 1.)
}

/// Every fed move with the beam's power over it (none: off), as the events
/// set it.
fn lit(events: &[Event]) -> Vec<(Motion, Option<f64>)> {
    let mut power = None;
    let mut out = vec![];
    for e in events {
        match e {
            Event::Beam { power_percent } => power = (*power_percent > 0.).then_some(*power_percent),
            Event::BeamPower { power_percent } => power = Some(*power_percent),
            Event::Motion { motion } if motion.feed_mm_min.is_some() => {
                out.push((motion.clone(), power));
            }
            _ => {}
        }
    }
    out
}
fn middle(c: &Curve) -> [f64; 2] {
    let p = c.prepare(1e-6).unwrap().position(0.5).unwrap();
    [p[0], p[1]]
}
fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[test]
fn named_loops_are_cut_at_their_own_power_and_feed() {
    let parts = region(vec![part(
        rect(20., 20., 100., 60.),
        vec![circle([35., 40.], 6.), rect(50., 30., 64., 44.), circle([85., 40.], 6.)],
    )]);
    let (events, plan, _) = run(operation(
        &parts,
        json!({"features": [
            {"loops": [{"part": 0, "hole": 1}], "power_percent": 45., "feed_mm_min": 1200.},
            {"loops": [{"part": 0, "hole": 2}, {"part": 0}], "power_percent": 60., "feed_mm_min": 2000.},
        ]}),
    ))
    .unwrap();
    // Which loop a move belongs to, by where it runs: leads of a hole lie in
    // it too.
    let expected = |p: [f64; 2]| {
        if dist(p, [35., 40.]) < 6. {
            (80., 3000.)
        } else if p[0] > 50. && p[0] < 64. && p[1] > 30. && p[1] < 44. {
            (45., 1200.)
        } else {
            (60., 2000.)
        }
    };
    let moves = lit(&events);
    let mut seen = std::collections::BTreeSet::new();
    for (m, power) in &moves {
        let (p, f) = expected(middle(&m.curve));
        assert_eq!((*power, m.feed_mm_min), (Some(p), Some(f)), "{m:?}");
        seen.insert(p as u32);
    }
    assert_eq!(seen.into_iter().collect::<Vec<_>>(), [45, 60, 80]);
    // The beam is fired at each loop's own power: nothing changes on the move.
    assert!(!events.iter().any(|e| matches!(e, Event::BeamPower { .. })));
    let r = plan.report();
    assert_eq!((r.feature_loops, r.loops, r.pierces), (Some(3), 4, 4));
    // The time is each length at its own feed.
    let seconds: f64 = moves
        .iter()
        .map(|(m, _)| m.curve.prepare(1e-6).unwrap().length_mm() / m.feed_mm_min.unwrap() * 60.)
        .sum();
    assert!((r.feed_seconds - seconds).abs() < 1e-6);
    // Without features the report says nothing of them.
    let (_, plan, _) = run(operation(&parts, json!({}))).unwrap();
    let report = serde_json::to_value(plan.report()).unwrap();
    for key in ["feature_loops", "corner_ramps", "fly_cut"] {
        assert!(report.get(key).is_none(), "{key}");
    }
}

#[test]
fn a_value_outside_the_heads_limits_is_refused_by_name() {
    let parts = region(vec![part(rect(20., 20., 60., 50.), vec![rect(30., 30., 40., 40.)])]);
    let feature = |power: f64, feed: f64| {
        json!({"features": [{"loops": [{"part": 0, "hole": 0}], "power_percent": power, "feed_mm_min": feed}]})
    };
    let e = refused(operation(&parts, feature(9., 2000.)));
    assert!(e.contains("laser-cut") && e.contains("features[0]: power 9 %") && e.contains("10 to 100 %"), "{e}");
    let e = refused(operation(&parts, feature(50., 12001.)));
    assert!(e.contains("feed 12001 mm/min") && e.contains("300 to 12000 mm/min"), "{e}");
    let e = refused(operation(&parts, json!({"power_percent": 5.})));
    assert!(e.contains("power_percent: power 5 %"), "{e}");
    let e = refused(operation(&parts, json!({"small_holes": {"feed_percent": 9., "max_diameter_mm": 50.}})));
    assert!(e.contains("small_holes") && e.contains("270 mm/min"), "{e}");
    let e = refused(operation(&parts, json!({"corner_slowdown":
        {"distance_mm": 2., "feed_percent": 5., "min_angle_deg": 45., "height_control_off": false}})));
    assert!(e.contains("corner_slowdown") && e.contains("150 mm/min"), "{e}");
    // The corner of a ramp is held to them too: 80 % x 12 % is 9.6 %.
    let e = refused(operation(&parts, json!({"corner_ramp":
        {"distance_mm": 2., "feed_percent": 50., "power": {"kind": "corner", "percent": 12.}, "steps": 2, "min_angle_deg": 45.}})));
    assert!(e.contains("corner_ramp") && e.contains("power 9.6 %"), "{e}");
    // A head that declares none has no such options.
    let mut undeclared = operation(&parts, feature(50., 2000.));
    undeclared.head_limits = None;
    assert!(refused(undeclared).contains("power_range_percent"));
}

/// The way along a rectangular outline's kerf path from p to the nearest end
/// of a corner's arc (0 on an arc): the path runs beside each drawn edge from
/// corner to corner, and round the corners on arcs of its offset.
fn to_corner(p: [f64; 2], [x0, y0, x1, y1]: [f64; 4]) -> f64 {
    let beside_x = p[0] > x0 && p[0] < x1;
    let beside_y = p[1] > y0 && p[1] < y1;
    if beside_x {
        (p[0] - x0).min(x1 - p[0])
    } else if beside_y {
        (p[1] - y0).min(y1 - p[1])
    } else {
        0.
    }
}

#[test]
fn feed_and_power_fall_in_declared_steps_to_every_corner() {
    let outline = [20., 20., 60., 45.];
    let parts = region(vec![part(rect(20., 20., 60., 45.), vec![])]);
    // 40 % of the feed at the corner; four steps over 6 mm: 40, 55, 70, 85 %.
    let shares = [0.4, 0.55, 0.7, 0.85];
    for (power, level) in [
        (json!({"kind": "speed"}), shares),
        // 20 % power at the corner: 20, 40, 60, 80 %.
        (json!({"kind": "corner", "percent": 20.}), [0.2, 0.4, 0.6, 0.8]),
    ] {
        for reverse in [false, true] {
            let (events, plan, _) = run(operation(
                &parts,
                json!({"reverse": reverse, "corner_ramp": {"distance_mm": 6., "feed_percent": 40.,
                    "power": power, "steps": 4, "min_angle_deg": 60.}}),
            ))
            .unwrap();
            assert_eq!(plan.report().corner_ramps, Some(4));
            let mut lengths = [0.; 5];
            for (m, p) in lit(&events) {
                let length = m.curve.prepare(1e-6).unwrap().length_mm();
                let step = match m.kind {
                    MoveKind::Cut => {
                        let away = to_corner(middle(&m.curve), outline);
                        (away < 6.).then(|| (away / 1.5) as usize)
                    }
                    _ => None,
                };
                let (f, l) = step.map_or((1., 1.), |k| (shares[k], level[k]));
                assert!((m.feed_mm_min.unwrap() - 3000. * f).abs() < 1e-6, "{m:?}");
                assert!((p.unwrap() - 80. * l).abs() < 1e-9, "{m:?} {p:?}");
                if m.kind == MoveKind::Cut {
                    lengths[step.unwrap_or(4)] += length;
                }
            }
            // Eight stretches of 1.5 mm at every step; the arcs (a quarter
            // turn at the offset each) are at the corner's.
            let arcs = 4. * std::f64::consts::FRAC_PI_2 * OFFSET;
            assert!((lengths[0] - 12. - arcs).abs() < 1e-3, "{lengths:?}");
            for own in &lengths[1..4] {
                assert!((own - 12.).abs() < 1e-3, "{lengths:?}");
            }
            assert!((lengths[4] - (130. - 48.)).abs() < 1e-3, "{lengths:?}");
            // Each change belongs to the move right after it, and is one.
            let mut last = 0.;
            for w in events.windows(2) {
                match &w[0] {
                    Event::BeamPower { power_percent } => {
                        assert!(matches!(w[1], Event::Motion { .. }));
                        assert_ne!(*power_percent, last);
                        last = *power_percent;
                    }
                    Event::Beam { power_percent } => last = *power_percent,
                    _ => {}
                }
            }
        }
    }
}

#[test]
fn a_ramp_has_company_it_cannot_keep() {
    let parts = region(vec![part(rect(20., 20., 60., 45.), vec![])]);
    let ramp = json!({"distance_mm": 6., "feed_percent": 40., "power": {"kind": "speed"}, "steps": 4, "min_angle_deg": 60.});
    let with = |key: &str, value: Value| {
        let mut extra = json!({"corner_ramp": ramp});
        extra[key] = value;
        refused(operation(&parts, extra))
    };
    let slow = json!({"distance_mm": 2., "feed_percent": 50., "min_angle_deg": 45.});
    assert!(with("corner_slowdown", slow).contains("corner_slowdown"));
    assert!(with("compensation", "wear".into()).contains("compensation"));
    assert!(with("height_control", true.into()).contains("height_control"));
    assert!(with("common_line", json!({"min_length_mm": 5.})).contains("common_line"));
    let mut op = operation(&parts, json!({"corner_ramp": ramp}));
    op.head_limits = None;
    assert!(refused(op).contains("corner_ramp needs the limits"));
}

/// Micro-joints inside a ramp fire again at the step they land in.
#[test]
fn a_micro_joint_in_a_ramp_fires_again_at_its_steps_power() {
    let outline = [20., 20., 60., 45.];
    let parts = region(vec![part(rect(20., 20., 60., 45.), vec![])]);
    let (events, _, _) = run(operation(
        &parts,
        json!({"micro_joints": {"width_mm": 0.4, "count": 12},
            "corner_ramp": {"distance_mm": 6., "feed_percent": 40., "power": {"kind": "speed"}, "steps": 4, "min_angle_deg": 60.}}),
    ))
    .unwrap();
    let mut fired_low = 0;
    let mut power = 0.;
    for w in events.windows(2) {
        if let Event::Beam { power_percent } | Event::BeamPower { power_percent } = &w[0] {
            power = *power_percent;
            if let (Event::Beam { .. }, Event::Motion { motion }) = (&w[0], &w[1])
                && power > 0.
                && motion.kind == MoveKind::Cut
            {
                fired_low += usize::from(power < 80.);
            }
        }
        if let Event::Motion { motion } = &w[1]
            && motion.kind == MoveKind::Cut
        {
            let away = to_corner(middle(&motion.curve), outline);
            let share = if away < 6. { 0.4 + 0.15 * (away / 1.5).floor() } else { 1. };
            assert!((power - 80. * share).abs() < 1e-9, "{motion:?} {power}");
        }
    }
    assert!(fired_low > 0, "no joint landed in a ramp");
}

/// Squares of side 6 in a plate, their near corners at (x, y).
fn grid() -> (PlanarRegion, Vec<[f64; 2]>) {
    let corners: Vec<[f64; 2]> = (0..12)
        .map(|k| [30. + 12. * (k % 4) as f64, 25. + 12. * (k / 4) as f64])
        .collect();
    let holes = corners
        .iter()
        .map(|c| rect(c[0], c[1], c[0] + 6., c[1] + 6.))
        .collect();
    (region(vec![part(rect(20., 15., 90., 65.), holes)]), corners)
}
fn fly() -> Value {
    json!({"acceleration_mm_s2": 2000.})
}

#[test]
fn a_grid_is_cut_in_sweeps_with_the_beam_on_over_the_edges_and_nowhere_else() {
    let (parts, corners) = grid();
    for height in [
        json!({}),
        json!({"height_mode": "program", "pierce_height_mm": 2., "travel_height_mm": 6., "plunge_mm_min": 500.}),
    ] {
        let mut extra = json!({"feed_mm_min": 6000., "fly_cut": fly()});
        for (k, v) in height.as_object().unwrap() {
            extra[k] = v.clone();
        }
        let (events, plan, stock) = run(operation(&parts, extra)).unwrap();
        // What the beam was on over, read from the events; the outline's
        // cut and leads lie outside the plate.
        let inside = |p: [f64; 2]| p[0] > 20. && p[0] < 90. && p[1] > 15. && p[1] < 65.;
        let moves = lit(&events);
        let on: Vec<&Motion> = moves
            .iter()
            .filter(|(m, p)| p.is_some_and(|p| p > 0.) && inside(middle(&m.curve)))
            .map(|(m, _)| m)
            .collect();
        // Each hole's kerf path is the square inside it at the offset: four
        // edges, each cut once from corner to corner at the cut's feed.
        assert_eq!(on.len(), 48);
        for c in &corners {
            let (x0, y0) = (c[0] + OFFSET, c[1] + OFFSET);
            let (x1, y1) = (c[0] + 6. - OFFSET, c[1] + 6. - OFFSET);
            for (a, b) in [
                ([x0, y0], [x1, y0]),
                ([x0, y1], [x1, y1]),
                ([x0, y0], [x0, y1]),
                ([x1, y0], [x1, y1]),
            ] {
                let cuts = on
                    .iter()
                    .filter(|m| {
                        let (s, e) = (m.curve.start(), m.curve.end());
                        let (s, e) = ([s[0], s[1]], [e[0], e[1]]);
                        dist(s, a) < 1e-6 && dist(e, b) < 1e-6 || dist(s, b) < 1e-6 && dist(e, a) < 1e-6
                    })
                    .count();
                assert_eq!(cuts, 1, "{a:?} {b:?}");
            }
        }
        for m in &on {
            assert_eq!((m.kind, m.feed_mm_min), (MoveKind::Cut, Some(6000.)));
        }
        // Each sweep: from beam armed to beam off, one straight line at one
        // feed, at the cut height, with at least the run-up and run-out a
        // machine of 2000 mm/s^2 needs for 100 mm/s: 100^2 / 4000 = 2.5 mm.
        let mut sweeps = 0;
        let mut k = 0;
        while k < events.len() {
            if !matches!(events[k], Event::BeamPower { power_percent } if power_percent == 0.) {
                k += 1;
                continue;
            }
            let end = k + events[k..]
                .iter()
                .position(|e| matches!(e, Event::Beam { .. }))
                .unwrap();
            let own: Vec<&Motion> = events[k..end]
                .iter()
                .filter_map(|e| match e {
                    Event::Motion { motion } => Some(motion),
                    _ => None,
                })
                .collect();
            let (first, last) = (own[0], own[own.len() - 1]);
            for m in [first, last] {
                assert_eq!(m.kind, MoveKind::Rapid);
                let (s, e) = (m.curve.start(), m.curve.end());
                assert!((dist([s[0], s[1]], [e[0], e[1]]) - 2.5).abs() < 1e-9);
            }
            let (s, e) = (first.curve.start(), last.curve.end());
            for m in &own {
                assert_eq!(m.feed_mm_min, Some(6000.));
                let (a, b) = (m.curve.start(), m.curve.end());
                assert_eq!((a[2], b[2]), (2., 2.));
                // One way along the line from s to e.
                let along = (e[0] - s[0]) * (b[0] - a[0]) + (e[1] - s[1]) * (b[1] - a[1]);
                let across = (e[0] - s[0]) * (b[1] - a[1]) - (e[1] - s[1]) * (b[0] - a[0]);
                assert!(along > 0. && across.abs() < 1e-9);
            }
            sweeps += 1;
            k = end;
        }
        // Three rows and four columns of two lines each.
        assert_eq!(sweeps, 14);
        let r = plan.report();
        let f = r.fly_cut.unwrap();
        assert_eq!((f.holes, f.sweeps, f.switched_on), (12, 14, 48));
        assert!((f.cut_length_mm - 48. * (6. - 2. * OFFSET)).abs() < 1e-6);
        // A row flies 3 webs of 6 mm and the offsets beside them, a column 2.
        let web = 6. + 2. * OFFSET;
        let dark = 6. * (3. * web + 5.) + 8. * (2. * web + 5.);
        assert!((f.dark_length_mm - dark).abs() < 1e-6, "{} {dark}", f.dark_length_mm);
        // The outline alone is pierced, and comes last.
        assert_eq!((r.pierces, r.loops, r.loops_completed), (1, 13, 13));
        assert_eq!(r.order.len(), 13);
        assert_eq!(r.order[12], (0, None));
        // The sheet: every slug's rim is cut through, corners too; slugs and
        // webs are whole.
        for c in &corners {
            let (lo, hi) = (OFFSET, 6. - OFFSET);
            for n in 0..=20 {
                let t = lo + (hi - lo) * n as f64 / 20.;
                for p in [[t, lo], [t, hi], [lo, t], [hi, t]] {
                    assert!(at(&stock, [c[0] + p[0], c[1] + p[1]]).0, "{c:?} {p:?}");
                }
            }
            assert!(at(&stock, [c[0] + 3., c[1] + 3.]).1);
            assert!(at(&stock, [c[0] - 3., c[1] + 3.]).1);
            assert!(at(&stock, [c[0] + 3., c[1] - 3.]).1);
        }
    }
}

#[test]
fn chosen_holes_are_swept_at_their_own_setting_and_the_rest_pierced() {
    // A round hole beside a row of slots; the second slot at less power.
    let parts = region(vec![part(
        rect(10., 10., 100., 50.),
        vec![
            circle([85., 30.], 6.),
            rect(20., 25., 28., 31.),
            rect(34., 25., 42., 31.),
            rect(48., 25., 56., 31.),
        ],
    )]);
    let extra = |holes: Value| {
        json!({
            "fly_cut": {"acceleration_mm_s2": 2000., "holes": holes},
            "features": [{"loops": [{"part": 0, "hole": 2}], "power_percent": 50., "feed_mm_min": 3000.}]
        })
    };
    let (events, plan, _) = run(operation(&parts, extra(json!([[0, 1], [0, 2], [0, 3]])))).unwrap();
    for (m, p) in lit(&events) {
        let x = middle(&m.curve)[0];
        let y = middle(&m.curve)[1];
        if m.kind == MoveKind::Cut && y > 24. && y < 32. && x < 60. {
            let expected = if x > 34. && x < 42. { 50. } else { 80. };
            assert_eq!(p, Some(expected), "{m:?}");
        }
    }
    let r = plan.report();
    assert_eq!(r.fly_cut.unwrap().holes, 3);
    assert_eq!((r.pierces, r.loops), (2, 5));
    // The swept holes first, the round one next, the outline last.
    assert_eq!(r.order[3..], [(0, Some(0)), (0, None)]);
    assert_eq!(r.feature_loops, Some(1));
    // Every hole: the round one cannot be.
    let mut every = extra(json!([[0, 1]]));
    every["fly_cut"].as_object_mut().unwrap().remove("holes");
    let e = refused(operation(&parts, every));
    assert!(e.contains("part 0 hole 0") && e.contains("curved") && e.contains("straight"), "{e}");
    let e = refused(operation(&parts, extra(json!([[0, 4]]))));
    assert!(e.contains("part 0 hole 4"), "{e}");
    let e = refused(operation(&parts, extra(json!([[0, 1], [0, 1]]))));
    assert!(e.contains("twice"), "{e}");
}

#[test]
fn holes_that_cannot_be_swept_and_options_that_do_not_go_with_it_are_refused() {
    let (parts, _) = grid();
    let e = |parts: &PlanarRegion, extra: Value| refused(operation(parts, extra));
    // An L-shaped hole: its inner corner sticks into the hole, and the kerf
    // path rounds it.
    let l = polygon(&[[30., 25.], [50., 25.], [50., 33.], [38., 33.], [38., 45.], [30., 45.]]);
    let bent = region(vec![part(rect(20., 15., 90., 65.), vec![l])]);
    assert!(e(&bent, json!({"fly_cut": fly()})).contains("curved near (3"));
    // A part in the hole has to be cut before it.
    let nested = region(vec![
        part(rect(20., 15., 90., 65.), vec![rect(30., 25., 60., 55.)]),
        part(rect(38., 33., 50., 45.), vec![]),
    ]);
    assert!(e(&nested, json!({"fly_cut": fly()})).contains("part 1 lies in it"));
    // No holes at all.
    let plain = region(vec![part(rect(20., 15., 90., 65.), vec![])]);
    assert!(e(&plain, json!({"fly_cut": fly()})).contains("no holes"));
    // The acceleration is the machine's: declared, and positive.
    assert!(serde_json::from_value::<camlib::thermal::FlyCut>(json!({})).is_err());
    assert!(e(&parts, json!({"fly_cut": {"acceleration_mm_s2": 0.}})).contains("acceleration_mm_s2"));
    for (key, value) in [
        ("height_control", json!(true)),
        ("compensation", json!("wear")),
        ("avoid_cut_parts", json!({"clearance_mm": 5.})),
        ("micro_joints", json!({"width_mm": 0.5, "count": 1, "holes": true})),
        ("common_line", json!({"min_length_mm": 5.})),
    ] {
        let mut extra = json!({"fly_cut": fly()});
        extra[key] = value;
        let e = e(&parts, extra);
        assert!(e.contains("fly_cut is not planned together with"), "{key}: {e}");
    }
    // A corner on an edge kept free of starts.
    let off = json!({"fly_cut": fly(), "lead_placement": {"keep_off_distance_mm": 1., "prefer": {"kind": "as_drawn"},
        "keep_off": [{"start_mm": [30., 25.], "segments": [{"kind": "line", "end_mm": [36., 25.]}]}]}});
    assert!(e(&parts, off).contains("keep_off"));
    let mut op = operation(&parts, json!({"fly_cut": fly()}));
    op.head_limits = None;
    assert!(refused(op).contains("fly_cut needs the limits"));
}

#[test]
fn a_sweep_never_slows_down_between_its_first_and_last_edge() {
    // One row of the grid's lines, timed with the machine's acceleration and
    // no stop at joins on a straight line: up to 100 mm/s over 2.5 mm, along
    // at it, and down again. Straight from s = v^2 / 2a and t = v / a.
    let (parts, _) = grid();
    let (events, _, _) = run(operation(&parts, json!({"feed_mm_min": 6000., "fly_cut": fly()}))).unwrap();
    let armed = events
        .iter()
        .position(|e| matches!(e, Event::BeamPower { .. }))
        .unwrap();
    let off = armed + events[armed..].iter().position(|e| matches!(e, Event::Beam { .. })).unwrap();
    let settings = Settings {
        policy: Policy {
            tangential_accel_mm_s2: 2000.,
            rapid_feed_mm_min: 20000.,
            junction_mode: JunctionMode::Tangent,
            feed_reserve_fraction: 0.,
            per_block_s: 0.,
        },
        max_feed_mm_min: 12000.,
        max_normal_accel_mm_s2: None,
        max_axis_feed_mm_min: None,
        work_to_machine: WorkFrame::identity(),
        feed_quantum_mm_min: 0.001,
        adjust_feeds: true,
        rotary: None,
    };
    let report = schedule(&program(events[..=off].to_vec()), settings, &NEVER).unwrap();
    let sweep: Vec<_> = report.segments.iter().filter(|s| s.event_index > armed).collect();
    // Run-up, 4 edges and 3 webs, run-out.
    assert_eq!(sweep.len(), 9);
    assert_eq!(sweep[0].entry_mm_s, 0.);
    for pair in sweep.windows(2) {
        assert!((pair[0].exit_mm_s - 100.).abs() < 1e-6, "{pair:?}");
        assert_eq!(pair[0].exit_mm_s, pair[1].entry_mm_s);
    }
    assert_eq!(sweep[8].exit_mm_s, 0.);
    let seconds: f64 = sweep.iter().map(|s| s.seconds).sum();
    // From the first edge's start to the last one's end: 3 x 12 + 6 - 2 offsets.
    let steady = 42. - 2. * OFFSET;
    assert!((seconds - (2. * 0.05 + steady / 100.)).abs() < 1e-6, "{seconds}");
}

#[test]
fn a_power_change_on_the_move_has_its_rules() {
    let feed = |id: u64, from: f64, to: f64, kind: MoveKind, feed: Option<f64>| Event::Motion {
        motion: Motion {
            id,
            operation: "cut".into(),
            tool: "laser".into(),
            kind,
            curve: Curve::Line {
                start: [from, 0., 2.],
                end: [to, 0., 2.],
            },
            feed_mm_min: feed,
            axis: Default::default(),
        },
    };
    let power = |power_percent: f64| Event::BeamPower { power_percent };
    let beam = |power_percent: f64| Event::Beam { power_percent };
    let check = |tail: Vec<Event>| {
        let mut events = vec![
            Event::WorkOffset { number: 1 },
            Event::ToolChange {
                tool: "laser".into(),
                number: 1,
                length_register: 1,
                position_after_mm: [0., 0., 2.],
            },
        ];
        events.extend(tail);
        program(events).validate(None).err().unwrap_or_default()
    };
    let (cut, dark, f) = (MoveKind::Cut, MoveKind::Rapid, Some(3000.));
    // A sweep, and a ramp of a fired beam.
    assert_eq!(
        check(vec![power(0.), feed(1, 0., 5., dark, f), power(80.), feed(2, 5., 9., cut, f), power(0.),
            feed(3, 9., 14., dark, f), beam(0.), feed(4, 14., 0., dark, None)]),
        ""
    );
    assert_eq!(check(vec![beam(80.), feed(1, 0., 5., cut, f), power(40.), feed(2, 5., 9., cut, f), beam(0.)]), "");
    for (tail, message) in [
        // Fired on the move from the beam off, or over 100 %.
        (vec![power(50.), feed(1, 0., 5., cut, f)], "fired first"),
        (vec![power(-1.), feed(1, 0., 5., cut, f)], "0..100"),
        // Not followed by its move, or by one with no feed of its own.
        (vec![power(0.), beam(0.)], "next event must be that move"),
        (vec![power(0.), Event::Dwell { seconds: 1. }], "next event must be that move"),
        (vec![power(0.), feed(1, 0., 5., dark, None)], "must be fed"),
        // A cut in the dark, a web in the light.
        (vec![power(0.), feed(1, 0., 5., cut, f)], "beam dark"),
        (vec![beam(80.), power(40.), feed(1, 0., 5., dark, f)], "traverse with the beam on"),
        // Under the marking beam.
        (vec![Event::BeamMark { power_percent: 20., scribe_offset_mm: None }, power(10.), feed(1, 0., 5., cut, f)],
            "marking process"),
    ] {
        let e = check(tail);
        assert!(e.contains(message), "{message}: {e}");
    }
}
