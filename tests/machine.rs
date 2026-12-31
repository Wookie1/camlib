//! Synthetic physical machine declarations; no production machine defaults.
use camlib::{
    machine::*,
    motion::*,
    stock::*,
    stream::*,
    tool::*,
    turning::{
        body::{InsertBody, ToolBody},
        ops::{TurnSetup, TurnToolChange, TurnToolSetting},
        profile::TurnProfile,
        stock::{TurnSide, TurnStockSpec},
        tool::{Hand, Holder, Insert, TurningTool},
    },
    verification::Status,
};
use serde_json::json;
use std::sync::atomic::AtomicBool;

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;
fn manifest() -> StreamManifest {
    StreamManifest {
        initial_stock: None,
        version: 1,
        run: RunIdentity {
            id: "machine-test".into(),
            revision: "1".into(),
        },
        stock: StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [100., 100., 0.],
            max_mm: [110., 110., 10.],
            cell_size_mm: 1.,
            max_cells: 1000,
        }
        .into(),
        tools: vec![ToolAssembly {
            id: "t1".into(),
            cutter: Cutter {
                id: "c1".into(),
                name: "synthetic".into(),
                shape: CutterShape::Flat,
                diameter_mm: 2.,
                cutting_length_mm: 4.,
                overall_length_mm: 20.,
                shank_diameter_mm: 1.,
                flutes: 2,
                center_cutting: true,
                material: "carbide".into(),
                neck: None,
            },
            stickout_mm: 9.,
            gauge_length_mm: 25.,
            holders: vec![HolderSection {
                z_min_mm: 9.,
                z_max_mm: 25.,
                radius_min_mm: 2.,
                radius_max_mm: 3.,
            }],
        }],
        initial_position_mm: [0., 0., 35.],
        sweep: SweepOptions::default(),
        operations: vec![],
        verification: None,
        tool_change: None,
        rapid_retracts: false,
        turning: None,
        end_position: None,
        indexed: None,
    }
}
fn box_(lo: Vec3, hi: Vec3) -> Solid {
    Solid::Box {
        min_mm: lo,
        max_mm: hi,
    }
}
fn model() -> Model {
    Model {
        version: 1,
        units: "mm".into(),
        id: "synthetic-mill".into(),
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
        controller_reference: "synthetic controller exact-stop linear G0".into(),
        tools: vec![ToolCalibration {
            tool: "t1".into(),
            length_register: 1,
            body_solids: vec![],
            gauge_offset_min_mm: [0., 0., 25.],
            gauge_offset_max_mm: [0., 0., 25.],
        }],
        bodies: vec![Body {
            id: "head".into(),
            component: "spindle_head".into(),
            mount: Mount::Head,
            solids: vec![box_([-1., -1., 0.], [1., 1., 10.])],
            indexed_solids: Default::default(),
        }],
        absent_components: [
            ("column".into(), "synthetic stand".into()),
            (
                "table".into(),
                "remote support excluded by declaration".into(),
            ),
            ("enclosure".into(), "open stand".into()),
        ]
        .into(),
        allowed_contacts: vec![AllowedContact {
            bodies: ["head".into(), "@tool".into()],
            reason: "mounted at spindle gauge".into(),
            min_contact_mm2: None,
        }],
        tool_change_routes: [(
            "t1".into(),
            ToolRoute {
                reference: "synthetic complete indexing envelope".into(),
                before_index_mm: vec![],
                index_envelopes: vec![box_([-4., -4., -26.], [4., 4., 1.])],
                replaces: vec!["@tool".into()],
                after_index_mm: vec![],
            },
        )]
        .into(),
        program_end_route_mm: vec![],
        options: Options {
            tolerance_mm: 1e-5,
            spatial_resolution_mm: 0.05,
            max_axis_tests: 1_000_000,
            max_findings: 128,
            stock_contact: camlib::stock_contact::Options::default(),
        },
        kinematics: None,
        initial_rotary_rad: None,
    }
}
fn definition(m: &Model) -> serde_json::Value {
    json!({"machine":{"frame":WorkFrame::identity(),"work_to_machine":m.work_to_machine,"work_offset":m.work_offset,"tools":[{"tool":"t1","length_register":1}]}})
}
fn session(m: Model) -> Session {
    Session::new(
        m.clone(),
        manifest(),
        &definition(&m),
        &AtomicBool::new(false),
    )
    .unwrap()
}
fn motion(end: Vec3, rapid: bool) -> Event {
    Event::Motion {
        motion: Motion {
            id: 7,
            operation: "move".into(),
            tool: "t1".into(),
            kind: if rapid {
                MoveKind::Rapid
            } else {
                MoveKind::Cut
            },
            curve: Curve::Line {
                start: [0., 0., 35.],
                end,
            },
            feed_mm_min: if rapid { None } else { Some(100.) },
            axis: Default::default(),
        },
    }
}
fn fixture(m: &mut Model, lo: Vec3, hi: Vec3) {
    m.bodies.push(Body {
        id: "clamp".into(),
        component: "fixture".into(),
        mount: Mount::Fixed,
        solids: vec![box_(lo, hi)],
        indexed_solids: Default::default(),
    });
}
#[test]
fn clear_full_decoded_motion_and_named_spindle_crash() {
    let mut s = session(model());
    s.event(motion([10., 0., 35.], true), 3, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert!(r.complete);
    assert_eq!(r.status, Status::Clear);
    assert_eq!(r.decoded_motions, 1);
    let mut m = model();
    fixture(&mut m, [4., -2., 61.], [6., 2., 69.]);
    let mut s = session(m);
    s.event(motion([10., 0., 35.], true), 3, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    let hit = r
        .findings
        .iter()
        .find(|f| f.bodies.contains(&"head".into()) && f.bodies.contains(&"clamp".into()))
        .unwrap();
    assert_eq!(hit.status, Status::Violation);
    assert_eq!(hit.motion_id, Some(7));
    assert!(hit.fraction > 0. && hit.fraction < 1.);
}
#[test]
fn independent_axes_enclose_dogleg_interior_and_feed_traverses_stay_linear() {
    let mut m = model();
    fixture(&mut m, [9., -0.5, 35.], [11., 0.5, 40.]);
    let mut s = session(m.clone());
    s.event(motion([20., 20., 35.], true), 0, &NEVER)
        .unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Clear);
    m.rapid_mode = RapidMode::AxisIndependent;
    let mut s = session(m.clone());
    s.event(motion([20., 20., 35.], true), 0, &NEVER)
        .unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert_eq!(r.status, Status::Uncertain);
    assert!(
        r.findings
            .iter()
            .any(|f| f.bodies.contains(&"clamp".to_string()))
    );
    let mut s = session(m);
    s.event(motion([20., 20., 35.], false), 0, &NEVER)
        .unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Clear);
}
#[test]
fn machine_travel_uses_offset_and_gauge_and_checks_curve_interiors() {
    let mut m = model();
    m.axes[2].max_mm = 65.;
    let mut s = session(m);
    s.event(motion([10., 0., 45.], true), 1, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert!(
        r.findings
            .iter()
            .any(|f| f.kind == "machine_travel" && f.status == Status::Violation)
    );
    let mut m = model();
    m.axes[1].max_mm = 3.;
    let mut s = session(m);
    s.event(
        Event::Motion {
            motion: Motion {
                id: 8,
                operation: "arc".into(),
                tool: "t1".into(),
                kind: MoveKind::Cut,
                curve: Curve::Arc {
                    start: [0., 0., 35.],
                    end: [10., 0., 35.],
                    center: [5., 0., 35.],
                    plane: Plane::Xy,
                    sweep_rad: -std::f64::consts::PI,
                },
                feed_mm_min: Some(100.),
                axis: Default::default(),
            },
        },
        1,
        &NEVER,
    )
    .unwrap();
    assert!(
        s.finish(1, &NEVER)
            .unwrap()
            .findings
            .iter()
            .any(|f| f.kind == "machine_travel")
    );
}
fn travel_finding(s: &mut Session, motions: u64) -> Option<Finding> {
    s.finish(motions, &NEVER)
        .unwrap()
        .findings
        .iter()
        .find(|f| f.kind == "machine_travel")
        .cloned()
}
#[test]
fn axis_travel_follows_the_one_travel_rule() {
    // #246. The tool (gauge 25) starts at axis Z 60 and feeds to tip Z 40,
    // axis Z 65. The travel is closed, a decoded position is exact, and the
    // check's tolerance (1e-5 mm) decides nothing.
    let run = |m: Model, tip_z: f64| {
        let mut s = session(m);
        s.event(motion([10., 0., tip_z], false), 1, &NEVER)
            .unwrap();
        travel_finding(&mut s, 1)
    };
    let mut m = model();
    m.axes[2].max_mm = 65.;
    assert!(run(m.clone(), 40.).is_none());
    let found = run(m.clone(), 40. + 1e-6).unwrap();
    assert_eq!(found.status, Status::Violation);
    assert_eq!(found.bodies[0], "axis_z");
    assert_eq!((found.motion_id, found.fraction), (Some(7), 1.));
    // The start pose on its limit is inside too (a machine at home).
    let mut home = model();
    home.axes[2].max_mm = 60.;
    assert!(run(home, 30.).is_none());
    // A gauge offset known to +-0.01 mm: the axis position is an interval.
    // Inside only if the whole interval is inside, a violation only if the
    // whole interval is beyond the limit, uncertain while it straddles it;
    // the finding states the interval and the limit.
    m.tools[0].gauge_offset_min_mm = [0., 0., 24.99];
    m.tools[0].gauge_offset_max_mm = [0., 0., 25.01];
    let found = run(m.clone(), 40.).unwrap();
    assert_eq!(found.status, Status::Uncertain);
    assert!(
        found.detail.contains("interval 64.990000 to 65.010000 mm")
            && found.detail.contains("straddles the maximum 65.000000 mm"),
        "{}",
        found.detail
    );
    assert!(run(m.clone(), 39.99).is_none());
    assert_eq!(
        run(m.clone(), 39.99 + 1e-6).unwrap().status,
        Status::Uncertain
    );
    assert_eq!(run(m.clone(), 40.01).unwrap().status, Status::Uncertain);
    let found = run(m.clone(), 40.01 + 1e-6).unwrap();
    assert_eq!(found.status, Status::Violation);
    assert!(
        found.detail.contains("whole interval is beyond the maximum"),
        "{}",
        found.detail
    );
    // A declared route waypoint is a machine-axis position: no calibration
    // interval, compared exactly. On the limit is inside, 1e-6 mm beyond is
    // a violation.
    for (x, expected) in [(200., None), (200. + 1e-6, Some(Status::Violation))] {
        let mut m = model();
        m.program_end_route_mm = vec![[Some(x), None, None]];
        let mut s = session(m);
        let found = travel_finding(&mut s, 0);
        assert_eq!(found.as_ref().map(|f| f.status), expected, "{x}");
        if let Some(found) = found {
            assert_eq!(found.route.as_deref(), Some("program_end"));
            assert_eq!(found.bodies[0], "axis_x");
        }
    }
    // The start position is declared the same way: on a limit it is inside,
    // beyond it the model is refused.
    let mut m = model();
    m.axes[2].max_mm = 60.;
    m.prepare(&NEVER).map(|_| ()).unwrap();
    m.axes[2].max_mm = 60. - 1e-9;
    assert!(
        m.prepare(&NEVER)
            .map(|_| ())
            .unwrap_err()
            .contains("initial position inside")
    );
}
#[test]
fn tool_change_routes_and_complete_index_enclosures_are_checked() {
    let mut m = model();
    fixture(&mut m, [4., -2., 61.], [6., 2., 69.]);
    let r = m.tool_change_routes.get_mut("t1").unwrap();
    r.before_index_mm = vec![[Some(10.), None, None]];
    r.after_index_mm = vec![[Some(0.), None, None]];
    let mut s = session(m.clone());
    s.event(
        Event::ToolChange {
            tool: "t1".into(),
            number: 1,
            length_register: 1,
            position_after_mm: [0., 0., 35.],
        },
        2,
        &NEVER,
    )
    .unwrap();
    let r = s.finish(0, &NEVER).unwrap();
    assert_eq!(r.tool_changes, 1);
    assert!(r.findings.iter().any(|f| f.status == Status::Violation
        && f.route.as_deref().unwrap_or("").contains("before_index")));
    m.tool_change_routes.get_mut("t1").unwrap().index_envelopes =
        vec![box_([-1., -1., -1.], [1., 1., 1.])];
    let mut s = session(m);
    assert!(
        s.event(
            Event::ToolChange {
                tool: "t1".into(),
                number: 1,
                length_register: 1,
                position_after_mm: [0., 0., 35.]
            },
            2,
            &NEVER
        )
        .unwrap_err()
        .contains("does not enclose")
    );
    assert!(s.finish(0, &NEVER).is_err());
}
#[test]
fn stock_and_end_routes_and_initial_pose_are_checked() {
    let m = model();
    let mut stock = manifest();
    stock.stock = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [4., -2., 61.],
        max_mm: [6., 2., 69.],
        cell_size_mm: 1.,
        max_cells: 1000,
    }
    .into();
    let mut s = Session::new(m.clone(), stock, &definition(&m), &NEVER).unwrap();
    s.event(motion([10., 0., 35.], true), 0, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    assert!(
        r.findings
            .iter()
            .any(|f| f.kind == "machine_stock_contact" && f.status == Status::Violation)
    );
    let mut m = model();
    fixture(&mut m, [4., -2., 61.], [6., 2., 69.]);
    m.program_end_route_mm = vec![[Some(10.), None, None]];
    let mut s = session(m);
    assert!(
        s.finish(0, &NEVER)
            .unwrap()
            .findings
            .iter()
            .any(|f| f.route.as_deref() == Some("program_end"))
    );
}
#[test]
fn malformed_models_missing_registers_and_incomplete_checks_refuse() {
    let mut m = model();
    m.absent_components.remove("enclosure");
    assert!(m.prepare(&NEVER).is_err());
    let mut s = session(model());
    assert!(s.finish(1, &NEVER).is_err());
    assert!(s.finish(0, &NEVER).is_err());
    let mut s = session(model());
    assert!(
        s.event(Event::WorkOffset { number: 2 }, 1, &NEVER)
            .is_err()
    );
    let mut m = model();
    m.tools[0].length_register = 2;
    assert!(Session::new(m.clone(), manifest(), &definition(&m), &NEVER).is_err());
    assert!(model().prepare(&|| true).is_err());
}

/// Fixtures in the head's way, each at its own X, and moves that take the head
/// from X0 to each of `to` and back.
fn through(most: usize, fixtures: &[(&str, f64)], to: &[f64]) -> (Session, u64, Result<(), String>) {
    let mut m = model();
    m.options.max_findings = most;
    for (id, x) in fixtures {
        fixture(&mut m, [x - 1., -2., 61.], [x + 1., 2., 69.]);
        m.bodies.last_mut().unwrap().id = (*id).into();
    }
    let mut s = session(m);
    let (rest, mut n) = ([0., 0., 35.], 0);
    for x in to {
        for (from, end) in [(rest, [*x, 0., 35.]), ([*x, 0., 35.], rest)] {
            n += 1;
            let made = s.event(line(n, from, end, MoveKind::Rapid), n as usize, &NEVER);
            if made.is_err() {
                return (s, n, made);
            }
        }
    }
    (s, n, Ok(()))
}
#[test]
fn a_full_list_counts_what_it_has_and_names_what_is_met_later() {
    let fixtures = [("clamp", 5.), ("vise", -5.)];
    let to = [5., 5., 5., 5., 5., -5., -5.];
    let (mut s, n, made) = through(3, &fixtures, &to);
    made.unwrap();
    let r = s.finish(n, &NEVER).unwrap().clone();
    assert!(r.complete);
    assert_eq!((r.status, r.decoded_motions), (Status::Violation, 14));
    let at: Vec<_> = (r.findings.iter()).map(|f| (f.bodies[1].as_str(), f.motion_id)).collect();
    let all = through(1024, &fixtures, &to);
    let all = { all }.0.finish(n, &NEVER).unwrap().clone();
    assert!(all.unlisted.is_empty());
    assert!(serde_json::to_value(&all).unwrap().get("unlisted").is_none());
    // The first three, and then the vise where it is first met.
    let vise = |f: &&Finding| f.bodies.contains(&"vise".to_string());
    let first = all.findings.iter().find(vise).unwrap();
    assert_eq!(at.len(), 4, "{at:?}");
    assert_eq!(r.findings[3].motion_id, first.motion_id);
    assert_eq!(r.findings[3].bodies, first.bodies);
    // What isn't listed is counted, with where.
    assert_eq!(r.unlisted.len(), 2, "{:?}", r.unlisted);
    for u in &r.unlisted {
        let of = |f: &&Finding| f.bodies == u.bodies && f.status == u.status;
        let left: Vec<_> = (all.findings.iter().filter(of))
            .skip(r.findings.iter().filter(of).count())
            .map(|f| f.motion_id)
            .collect();
        assert_eq!(u.count as usize, left.len());
        assert_eq!((u.first_motion_id, u.last_motion_id), (left[0], left[left.len() - 1]));
    }
    let counted: u64 = r.unlisted.iter().map(|u| u.count).sum();
    assert_eq!(counted as usize + r.findings.len(), all.findings.len());
}
#[test]
fn more_different_things_than_the_list_holds_still_end_the_check() {
    let fixtures = [("a", 5.), ("b", -5.), ("c", 15.)];
    let (s, _, made) = through(2, &fixtures, &[5., -5., 15.]);
    assert!(made.clone().unwrap_err().contains("finding cap reached"), "{made:?}");
    let r = s.incomplete(made.unwrap_err());
    assert!(!r.complete);
    assert_eq!(r.status, Status::Violation);
}
#[test]
fn a_full_list_leaves_the_second_run_all_it_finds() {
    // Through the clamp on the first run, again and again, and once more on
    // the way from its end to its start.
    let there_and_back = [
        ("G0 X120 Y90", [120., 90., 35.]),
        ("G0 X90 Y90", [90., 90., 35.]),
        ("G0 X120 Y90", [120., 90., 35.]),
        ("G0 X90 Y90", [90., 90., 35.]),
    ];
    let run = |most: usize| {
        let mut m = model();
        m.options.max_findings = most;
        fixture(&mut m, [104., 88., 61.], [106., 92., 69.]);
        let mut definition = definition(&m);
        definition["machine"]["dialect"] = json!({
            "axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": false,
            "tool_change": "m6",
            "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}],
        });
        let mut s = Session::new(m, manifest(), &definition, &NEVER).unwrap();
        let (lines, checked) = rapids(&there_and_back);
        s.chunk(&lines, &checked, &NEVER).unwrap();
        s.finish(there_and_back.len() as u64, &NEVER).unwrap().clone()
    };
    let again = |r: &Report| -> Vec<_> {
        (r.findings.iter())
            .filter(|f| f.route.as_deref() == Some("second_run"))
            .map(|f| (f.status, f.kind.clone(), f.bodies.clone(), f.detail.clone()))
            .collect()
    };
    let (all, few) = (run(1024), run(2));
    assert!(!few.unlisted.is_empty() && all.unlisted.is_empty());
    assert!(!again(&all).is_empty(), "{:?}", all.findings);
    assert_eq!(again(&few), again(&all));
    assert_eq!((few.status, few.complete), (all.status, all.complete));
}
#[test]
fn table_axis_moves_workpiece_fixture_past_stationary_head() {
    let mut m = model();
    m.axes[0].drive = Drive::Table;
    fixture(&mut m, [4., -2., 61.], [6., 2., 69.]);
    let mut s = session(m.clone());
    s.event(motion([10., 0., 35.], true), 1, &NEVER).unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Clear);
    m.bodies.iter_mut().find(|b| b.id == "clamp").unwrap().mount = Mount::Workpiece;
    let mut s = session(m);
    s.event(motion([10., 0., 35.], true), 1, &NEVER).unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Violation);
}
#[test]
fn incomplete_replay_preserves_prior_definite_collision() {
    let mut m = model();
    fixture(&mut m, [4., -2., 61.], [6., 2., 69.]);
    let mut s = session(m);
    s.event(motion([10., 0., 35.], true), 1, &NEVER).unwrap();
    assert!(
        s.event(Event::WorkOffset { number: 2 }, 2, &NEVER)
            .is_err()
    );
    let r = s.incomplete("wrong offset after collision".into());
    assert!(!r.complete);
    assert_eq!(r.status, Status::Violation);
    assert!(r.findings.iter().any(|f| f.status == Status::Violation));
    assert!(r.findings.iter().any(|f| f.status == Status::Uncertain));
}
#[test]
fn work_offset_and_calibration_bounds_affect_machine_clearance() {
    let mut m = model();
    m.work_to_machine.origin_mm = [100., 0., 0.];
    m.initial_axes_mm[0] = 100.;
    fixture(&mut m, [104., -2., 61.], [106., 2., 69.]);
    let mut s = session(m);
    s.event(motion([10., 0., 35.], true), 1, &NEVER).unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Violation);
    let mut m = model();
    m.axes[0].max_mm = 10.5;
    m.work_error_min_mm = [-1., 0., 0.];
    m.work_error_max_mm = [1., 0., 0.];
    let mut s = session(m);
    s.event(motion([10., 0., 35.], true), 1, &NEVER).unwrap();
    assert_eq!(s.finish(1, &NEVER).unwrap().status, Status::Uncertain);
}

#[test]
fn convex_mesh_fixture_and_arc_helix_interiors_are_checked() {
    for helical in [false, true] {
        let mut m = model();
        fixture(&mut m, [4., 4., 61.], [6., 6., 69.]);
        m.bodies.last_mut().unwrap().solids = vec![Solid::ConvexMesh {
            vertices_mm: vec![[4., 4., 61.], [6., 4., 61.], [5., 6., 61.], [5., 5., 69.]],
            triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        }];
        let mut s = session(m);
        let curve = if helical {
            Curve::Helix {
                start: [0., 0., 35.],
                end: [10., 0., 36.],
                center: [5., 0., 35.],
                plane: Plane::Xy,
                sweep_rad: -std::f64::consts::PI,
            }
        } else {
            Curve::Arc {
                start: [0., 0., 35.],
                end: [10., 0., 35.],
                center: [5., 0., 35.],
                plane: Plane::Xy,
                sweep_rad: -std::f64::consts::PI,
            }
        };
        s.event(
            Event::Motion {
                motion: Motion {
                    id: 8,
                    operation: "curve".into(),
                    tool: "t1".into(),
                    kind: MoveKind::Cut,
                    curve,
                    feed_mm_min: Some(100.),
                    axis: Default::default(),
                },
            },
            1,
            &NEVER,
        )
        .unwrap();
        let r = s.finish(1, &NEVER).unwrap();
        assert_eq!(r.status, Status::Violation, "{r:?}");
        assert!(
            r.findings
                .iter()
                .any(|f| f.motion_id == Some(8) && f.bodies.contains(&"clamp".into()))
        );
    }
}

/// A mill at home on its X and Y minimums and its Z maximum (axis X 0 of
/// [0, 508], as real mills home), the work frame known to +-0.02 mm on every
/// axis. The tool (gauge 25) starts at tip [0, 0, 35] in work coordinates.
fn homed(frame: WorkFrame) -> Model {
    let mut m = model();
    m.axes[0].min_mm = 0.;
    m.axes[0].max_mm = 508.;
    m.axes[1].min_mm = 0.;
    m.axes[1].max_mm = 400.;
    m.axes[2].max_mm = 60.;
    m.work_to_machine = frame;
    m.work_error_min_mm = [-0.02; 3];
    m.work_error_max_mm = [0.02; 3];
    m.initial_axes_mm = [0., 0., 60.];
    m
}

/// A posted program for the session: `header` blocks belong to no decoded
/// record; each block of `blocks` is one record, with its decoded move (or
/// none: a control block, or words that decode to no move).
type Block<'a> = (&'a str, Option<(Vec3, Vec3)>);

fn posted(header: &[&str], blocks: &[Block]) -> (Vec<camlib::post::Line>, Vec<camlib::post::Checked>) {
    let mut lines = vec![];
    let mut checked = vec![];
    for text in header {
        lines.push(camlib::post::Line {
            number: lines.len() + 1,
            event_index: None,
            operation: None,
            motion_id: None,
            text: text.to_string(),
            holds_axes: false,
        });
    }
    for (index, (text, curve)) in blocks.iter().enumerate() {
        let number = lines.len() + 1;
        let id = index as u64 + 1;
        lines.push(camlib::post::Line {
            number,
            event_index: Some(index),
            operation: Some("op".into()),
            motion_id: curve.map(|_| id),
            text: text.to_string(),
            holds_axes: false,
        });
        checked.push(camlib::post::Checked {
            event_index: index,
            line_interval: [number, number],
            motion: curve.map(|(start, end)| Motion {
                id,
                operation: "op".into(),
                tool: "t1".into(),
                kind: MoveKind::Rapid,
                curve: Curve::Line { start, end },
                feed_mm_min: None,
                axis: Default::default(),
            }),
            deviation_bound_mm: None,
            control_effects: Some(vec![]),
            cycle_event_index: None,
            opens_cycle: false,
            seconds: None,
            axis_move: None,
            machine_mm: None,
            offset_turns: None,
            rotary_ways: None,
        });
    }
    (lines, checked)
}

fn dialect_definition(m: &Model) -> serde_json::Value {
    let mut d = definition(m);
    d["machine"]["dialect"] = json!({"axes": ["X", "Y", "Z"], "parentheses_comments": true});
    d
}

/// The machine-travel findings of `blocks` posted to the homed mill.
fn exact_axes_travel(m: Model, header: &[&str], blocks: &[Block]) -> Vec<Finding> {
    let (lines, checked) = posted(header, blocks);
    let mut s = Session::new(m.clone(), manifest(), &dialect_definition(&m), &NEVER).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let motions = checked.iter().filter(|c| c.motion.is_some()).count() as u64;
    s.finish(motions, &NEVER)
        .unwrap()
        .findings
        .iter()
        .filter(|f| f.kind == "machine_travel")
        .cloned()
        .collect()
}

const HOME_TIP: Vec3 = [0., 0., 35.];

#[test]
fn axes_at_home_are_exact_until_a_block_commands_them() {
    // The first moves from home: Z down, then the first XY rapid. Each
    // starts where the machine is, at home on the X and Y minimums.
    let first = [
        ("G0 Z10", Some((HOME_TIP, [0., 0., 10.]))),
        ("G0 X50 Y40", Some(([0., 0., 10.], [50., 40., 10.]))),
    ];
    let header = ["%", "(T1 FLAT 6MM - X Y Z HOME)", "G21 G90 G17 G54"];
    // Replayed as bare decoded events (which blocks commanded what is
    // unknown), every position carries the calibration interval: the start
    // at home straddles the X minimum, as the refused job reported.
    let m = homed(WorkFrame::identity());
    let mut s = Session::new(m.clone(), manifest(), &dialect_definition(&m), &NEVER).unwrap();
    let (_, checked) = posted(&[], &first);
    for check in &checked {
        let motion = check.motion.clone().unwrap();
        s.event(Event::Motion { motion }, check.event_index, &NEVER)
            .unwrap();
    }
    let report = s.finish(2, &NEVER).unwrap().clone();
    assert_eq!(report.status, Status::Uncertain);
    // Both moves start at home, where the interval straddles the limits: X
    // and Y on their minimums (and Z on its maximum, for the first).
    for motion in [1, 2] {
        let found = report
            .findings
            .iter()
            .find(|f| f.kind == "machine_travel" && f.motion_id == Some(motion))
            .unwrap();
        assert_eq!((found.status, found.fraction), (Status::Uncertain, 0.));
    }
    let x = "axis X calibration interval -0.020000 to 0.020000 mm (expected position 0.000000 mm) straddles the minimum 0.000000 mm of declared [0, 508] machine travel";
    assert!(
        report
            .findings
            .iter()
            .any(|f| f.motion_id == Some(2) && f.detail.contains(x)),
        "{:?}",
        report.findings
    );
    // With the posted blocks: no block has commanded X or Y yet when each
    // move starts, so the machine is exactly at home there, on its limits,
    // inside. The interval enters an axis with its word: Z 10 and X 50 Y 40
    // are well inside with it. Comments name no axis.
    let found = exact_axes_travel(m.clone(), &header, &first);
    assert!(found.is_empty(), "{found:?}");
    // The same in a frame turned a quarter about Z: work X drives machine Y
    // and work Y machine X. A move along work X leaves machine X exactly at
    // home; one naming work Y commands machine X, at its minimum.
    let quarter = WorkFrame {
        origin_mm: [0., 0., 0.],
        x: [0., 1., 0.],
        y: [-1., 0., 0.],
        z: [0., 0., 1.],
    };
    let m = homed(quarter);
    let found = exact_axes_travel(
        m.clone(),
        &[],
        &[
            ("G0 Z10", Some((HOME_TIP, [0., 0., 10.]))),
            ("G0 X50", Some(([0., 0., 10.], [50., 0., 10.]))),
        ],
    );
    assert!(found.is_empty(), "{found:?}");
    let found = exact_axes_travel(
        m,
        &[],
        &[
            ("G0 Z10", Some((HOME_TIP, [0., 0., 10.]))),
            ("G0 X50 Y0", Some(([0., 0., 10.], [50., 0., 10.]))),
        ],
    );
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(
        (found[0].status, found[0].bodies[0].as_str(), found[0].fraction),
        (Status::Uncertain, "axis_x", 1.)
    );
}

#[test]
fn a_commanded_axis_carries_the_interval_and_real_overtravel_is_caught() {
    let m = homed(WorkFrame::identity());
    let down = ("G0 Z10", Some((HOME_TIP, [0., 0., 10.])));
    let one = |found: Vec<Finding>| {
        assert_eq!(found.len(), 1, "{found:?}");
        found[0].clone()
    };
    // A work-coordinate move ending beyond the X minimum by more than the
    // interval: a violation.
    let found = one(exact_axes_travel(
        m.clone(),
        &[],
        &[down, ("G0 X-0.03", Some(([0., 0., 10.], [-0.03, 0., 10.])))],
    ));
    assert_eq!(found.status, Status::Violation);
    assert_eq!((found.bodies[0].as_str(), found.fraction), ("axis_x", 1.));
    assert!(found.detail.contains("whole interval is beyond the minimum"), "{}", found.detail);
    // Ending within the interval of the limit: straddling, uncertain.
    let found = one(exact_axes_travel(
        m.clone(),
        &[],
        &[down, ("G0 X-0.01", Some(([0., 0., 10.], [-0.01, 0., 10.])))],
    ));
    assert_eq!(found.status, Status::Uncertain);
    // Back on the limit after a work move: the axis is at a commanded work
    // position now, known only to the interval, so it straddles the limit.
    let found = one(exact_axes_travel(
        m.clone(),
        &[],
        &[
            down,
            ("G0 X50", Some(([0., 0., 10.], [50., 0., 10.]))),
            ("G0 X0", Some(([50., 0., 10.], [0., 0., 10.]))),
        ],
    ));
    assert_eq!(found.status, Status::Uncertain);
    assert_eq!((found.motion_id, found.fraction), (Some(3), 1.));
    // A word equal to the decoded position still commands its axis: the
    // controller goes to that work position, which the interval places.
    // In a move's block it reaches the move's end ...
    let found = one(exact_axes_travel(
        m.clone(),
        &[],
        &[("G0 X0 Z10", Some((HOME_TIP, [0., 0., 10.])))],
    ));
    assert_eq!(found.status, Status::Uncertain);
    assert_eq!((found.bodies[0].as_str(), found.fraction), ("axis_x", 1.));
    // ... and a block that decodes to no move at all sends the axis there
    // too: held to travel where it stands, and at the next move's start.
    let found = exact_axes_travel(m.clone(), &[], &[("G0 X0", None), down]);
    assert_eq!(found.len(), 2, "{found:?}");
    for (f, motion) in found.iter().zip([None, Some(2)]) {
        assert_eq!(
            (f.status, f.bodies[0].as_str(), f.motion_id, f.fraction),
            (Status::Uncertain, "axis_x", motion, 0.)
        );
    }
    // Words in a block outside the decoded records count too, and so do a
    // record's blocks the chunk does not carry.
    let found = exact_axes_travel(m.clone(), &["G0 Y0"], &[down]);
    assert_eq!(found.len(), 2, "{found:?}");
    for (f, motion) in found.iter().zip([None, Some(1)]) {
        assert_eq!(
            (f.bodies[0].as_str(), f.motion_id, f.fraction),
            ("axis_y", motion, 0.)
        );
    }
    let (lines, checked) = posted(&[], &[down]);
    let mut s = Session::new(m.clone(), manifest(), &dialect_definition(&m), &NEVER).unwrap();
    s.chunk(&lines[..0], &checked, &NEVER).unwrap();
    assert_eq!(travel_finding(&mut s, 1).unwrap().status, Status::Uncertain);
    // A definition without the dialect's axis words: every block commands
    // every axis.
    let (lines, checked) = posted(&["G21"], &[down]);
    let mut s = Session::new(m.clone(), manifest(), &definition(&m), &NEVER).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    assert_eq!(travel_finding(&mut s, 1).unwrap().status, Status::Uncertain);
    // A declared route waypoint puts its axes back at a machine position:
    // after a tool change whose route homes Z, then X and Y, the next move
    // starts exactly at home again, on the limits, inside. Without those
    // waypoints the axes keep the interval their last work command gave them.
    let change = |home_xy: bool| {
        let mut m = m.clone();
        let route = m.tool_change_routes.get_mut("t1").unwrap();
        route.before_index_mm = vec![[None, None, Some(60.)]];
        if home_xy {
            route.before_index_mm.push([Some(0.), Some(0.), None]);
        }
        let mut stock = manifest();
        stock.tool_change = Some(ToolChangePose::Gauge(GaugePose {
            gauge_z_mm: 60.,
            xy_mm: home_xy.then_some([0., 0.]),
        }));
        let after = if home_xy { [0., 0., 35.] } else { [0., 0.01, 35.] };
        let (mut lines, mut checked) = posted(
            &[],
            &[
                down,
                ("G0 X0 Y0.01", Some(([0., 0., 10.], [0., 0.01, 10.]))),
                ("T1 M6", None),
                ("G0 Z10", Some((after, [after[0], after[1], 10.]))),
            ],
        );
        checked[2].control_effects = Some(vec![Event::ToolChange {
            tool: "t1".into(),
            number: 1,
            length_register: 1,
            position_after_mm: after,
        }]);
        lines[2].motion_id = None;
        let mut s = Session::new(m.clone(), stock, &dialect_definition(&m), &NEVER).unwrap();
        s.chunk(&lines, &checked, &NEVER).unwrap();
        let r = s.finish(3, &NEVER).unwrap().clone();
        assert_eq!(r.tool_changes, 1);
        r.findings
            .into_iter()
            .filter(|f| f.kind == "machine_travel" && f.motion_id == Some(4))
            .collect::<Vec<_>>()
    };
    let found = change(true);
    assert!(found.is_empty(), "{found:?}");
    let found = change(false);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(
        (found[0].status, found[0].bodies[0].as_str(), found[0].fraction),
        (Status::Uncertain, "axis_x", 0.)
    );
}

#[test]
fn a_block_the_decoder_reads_as_moving_no_axis_commands_none() {
    // Haas and FANUC headers clear the local shift with G52 X0 Y0 Z0, and
    // Haas mirror image with G100 X0 Y0 Z0 (#369): offset and mode settings
    // whose axis words are parameters. Their decoders say so
    // (`Line::holds_axes`), and the axes stay exactly at home, on the
    // limits, until a move commands them.
    let m = homed(WorkFrame::identity());
    let header = ["%", "O1000", "G21 G90 G17", "G52 X0 Y0 Z0", "G100 X0 Y0 Z0"];
    let first = [
        ("G0 Z10", Some((HOME_TIP, [0., 0., 10.]))),
        ("G0 X50 Y40 Z10", Some(([0., 0., 10.], [50., 40., 10.]))),
    ];
    let findings = |held: bool| {
        let (mut lines, checked) = posted(&header, &first);
        for line in &mut lines[3..5] {
            line.holds_axes = held;
        }
        let mut s = Session::new(m.clone(), manifest(), &dialect_definition(&m), &NEVER).unwrap();
        s.chunk(&lines, &checked, &NEVER).unwrap();
        let report = s.finish(2, &NEVER).unwrap().clone();
        (
            report.status,
            report
                .findings
                .into_iter()
                .filter(|f| f.kind == "machine_travel")
                .collect::<Vec<_>>(),
        )
    };
    let (status, found) = findings(true);
    assert!(found.is_empty(), "{found:?}");
    assert_eq!(status, Status::Clear);
    // The same blocks, unclassified (no decoder held them): every axis they
    // name is commanded at the decoded position, which straddles the limits
    // by the interval. The conservative rule stays the default.
    // The header's finding is at no move (Z, the first axis outside), and
    // the traverse then starts from an X known only to the interval.
    let (status, found) = findings(false);
    assert_eq!(status, Status::Uncertain);
    assert!(
        found
            .iter()
            .any(|f| f.bodies[0] == "axis_z" && f.motion_id.is_none()),
        "{found:?}"
    );
    assert!(
        found
            .iter()
            .any(|f| (f.bodies[0].as_str(), f.motion_id, f.fraction) == ("axis_x", Some(2), 0.)),
        "{found:?}"
    );
}

/// Posted by Python's `Job.post_nc` (python/tests/test_placed_axes.py): a
/// Facing whose start is the home pose of a LinuxCNC mill homed at X 0, Y 0
/// (its travel minimums) and Z 0 (its maximum), its work frame known to
/// +-0.02 mm (#367).
const HOMED_FACING: &str = include_str!("../fixtures/posts/rust/homed-facing.json");
const HOMED_FACING_NC: &str = include_str!("../fixtures/posts/rust/homed-facing.nc");

fn motion_blocks(program: &str) -> Vec<&str> {
    program
        .lines()
        .filter(|l| ["G0", "G1"].contains(&l.split(' ').next().unwrap_or("")))
        .collect()
}

#[test]
fn a_move_from_a_pose_on_the_travel_limits_writes_only_the_axes_it_moves() {
    let report = camlib::post_job::run(HOMED_FACING, &AtomicBool::new(false)).unwrap();
    let report: serde_json::Value = serde_json::from_str(&report).unwrap();
    // Released without accepting anything: the machine check holds X and Y,
    // which no block writes until the first traverse, exactly at home on
    // their minimums.
    assert_eq!(report["released"], true, "{report}");
    assert_eq!(report["accepted"], json!([]));
    assert_eq!(report["machine"]["status"], "clear");
    assert_eq!(report["machine"]["complete"], true);
    let program = report["program"].as_str().unwrap();
    assert_eq!(program, HOMED_FACING_NC);
    // Z down from home names Z only (not X-250 Y-200, which would command
    // X and Y through the work offset onto the limits); the traverse after
    // it names every axis, Z included, since the first block wrote Z.
    let blocks = motion_blocks(program);
    assert_eq!(blocks[..2], ["G0 Z12", "G0 X-5 Y3.2 Z12"]);
}

#[test]
fn a_z_home_tool_change_places_z_until_a_block_writes_it() {
    let input: serde_json::Value = serde_json::from_str(HOMED_FACING).unwrap();
    let mut machine = input["machine"].clone();
    machine.as_object_mut().unwrap().remove("crash_model");
    // M6 sends the gauge line to machine Z 0: work Z 150, the 60 mm tool's
    // tip at 90, as at the start.
    machine["tool_change_position_mode"] = json!("z_home");
    machine["tool_change_home_z_mm"] = json!(0.);
    let home = [-250., -200., 90.];
    let line = |id: u64, start: [f64; 3], end: [f64; 3]| {
        json!({"kind": "motion", "motion": {"id": id, "operation": "op", "tool": "face8",
            "curve": {"kind": "line", "start": start, "end": end}, "feed_mm_min": null, "kind": "rapid"}})
    };
    let change = |at: [f64; 3]| {
        json!({"kind": "tool_change", "tool": "face8", "number": 1, "length_register": 1, "position_after_mm": at})
    };
    let over = [-5., 3.2, 12.];
    let program = json!({
        "version": 1, "id": "z-home", "revision": "1", "units": "mm", "tolerance_mm": 1e-6,
        "frame": input["frame"], "initial_position_mm": home,
        "tools": input["manifest"]["tools"],
        "events": [
            {"kind": "work_offset", "number": 1},
            change(home),
            {"kind": "spindle", "rpm": 12000, "direction": "cw"},
            line(1, home, [home[0], home[1], 12.]),
            line(2, [home[0], home[1], 12.], over),
            {"kind": "spindle", "rpm": 0, "direction": "cw"},
            change([over[0], over[1], 90.]),
            {"kind": "spindle", "rpm": 12000, "direction": "cw"},
            line(3, [over[0], over[1], 90.], [0., 0., 90.]),
            line(4, [0., 0., 90.], [0., 0., 12.]),
        ],
    });
    let out = camlib::gcode::post_program(
        &json!({"program": program, "machine": machine}).to_string(),
        &AtomicBool::new(false),
    )
    .unwrap();
    let out: serde_json::Value = serde_json::from_str(&out).unwrap();
    let blocks = motion_blocks(out["program"].as_str().unwrap());
    // At the start every axis is placed; after the second M6, Z only: the
    // move that keeps it writes X and Y, which earlier blocks wrote, and no
    // Z, until the descent writes it.
    assert_eq!(
        blocks,
        [
            "G0 Z12",
            "G0 X-5 Y3.2 Z12",
            "G0 X0 Y0",
            "G0 X0 Y0 Z12"
        ],
        "{}",
        out["program"]
    );
}

/// A decoded move between two work positions of the tip.
fn line(id: u64, start: Vec3, end: Vec3, kind: MoveKind) -> Event {
    Event::Motion {
        motion: Motion {
            id,
            operation: "face".into(),
            tool: "t1".into(),
            kind,
            curve: Curve::Line { start, end },
            feed_mm_min: (kind != MoveKind::Rapid).then_some(100.),
            axis: Default::default(),
        },
    }
}

/// The program's own error intervals (#412): the work frame known to
/// +-0.0254 mm on every axis, and rapids moving each axis independently (the
/// machine checker boxes the whole move) or together (the native stock
/// kernel checks the tool against the stock).
fn floor_model(rapid_mode: RapidMode) -> Model {
    let mut m = model();
    m.rapid_mode = rapid_mode;
    m.work_error_min_mm = [-0.0254; 3];
    m.work_error_max_mm = [0.0254; 3];
    m
}

/// Face the whole stock top (100..110 square, top 10) down to Z 8 in rows
/// 1 mm apart that run past both edges, then feed back over the stock corner
/// (the cutter overlapping it, its tip on the faced floor) and make `last`
/// from there. Returns the session's report and the last move's ID.
fn faced_then(m: Model, last: impl Fn(Vec3) -> (Vec3, MoveKind)) -> (Report, u64) {
    let mut s = session(m);
    let mut steps = vec![
        ([98.5, 100., 35.], MoveKind::Rapid),
        ([98.5, 100., 8.], MoveKind::Plunge),
    ];
    for row in 0..=10 {
        let y = 100. + row as f64;
        let (from, to) = if row % 2 == 0 { (98.5, 111.5) } else { (111.5, 98.5) };
        if row > 0 {
            steps.push(([from, y, 8.], MoveKind::Cut));
        }
        steps.push(([to, y, 8.], MoveKind::Cut));
    }
    steps.push(([109.5, 109.5, 8.], MoveKind::Cut));
    steps.push(last([109.5, 109.5, 8.]));
    let mut at = [0., 0., 35.];
    let n = steps.len();
    for (i, (to, kind)) in steps.into_iter().enumerate() {
        s.event(line(i as u64 + 1, at, to, kind), i, &NEVER).unwrap();
        at = to;
    }
    (s.finish(n as u64, &NEVER).unwrap().clone(), n as u64)
}

fn stock_findings(r: &Report, id: u64) -> Vec<&Finding> {
    r.findings
        .iter()
        .filter(|f| f.motion_id == Some(id) && f.bodies.contains(&"@stock".to_string()))
        .collect()
}

fn run(m: Model, moves: Vec<Event>) -> Report {
    let mut s = session(m);
    let n = moves.len();
    for (i, e) in moves.into_iter().enumerate() {
        s.event(e, i, &NEVER).unwrap();
    }
    s.finish(n as u64, &NEVER).unwrap().clone()
}

#[test]
fn a_straight_lift_off_the_floor_the_tool_cut_is_clear() {
    // The tool stands on the floor it has just cut, overlapping the stock
    // corner; nothing above that floor is under it. Only the work-error
    // interval reaches below the floor: the contact the cut itself made.
    // Lifting straight up adds none. Before #412 the independent-axis lift
    // was undecided (its outer bounds overlap the floor cells).
    for mode in [RapidMode::AxisIndependent, RapidMode::Linear] {
        let (r, id) = faced_then(floor_model(mode), |at| ([at[0], at[1], 35.], MoveKind::Rapid));
        assert!(stock_findings(&r, id).is_empty(), "{mode:?}: {r:?}");
        assert_eq!(r.status, Status::Clear, "{mode:?}: {r:?}");
    }
}

#[test]
fn a_lift_past_material_above_its_start_is_still_found() {
    for mode in [RapidMode::AxisIndependent, RapidMode::Linear] {
        let m = floor_model(mode);
        // From the faced floor, a lift that also moves sideways (by one
        // micrometre) is checked as before.
        let (r, id) = faced_then(m.clone(), |at| ([at[0] + 0.001, at[1], 35.], MoveKind::Rapid));
        if mode == RapidMode::AxisIndependent {
            assert!(!stock_findings(&r, id).is_empty(), "{mode:?}: {r:?}");
        }
        // A rapid that ends inside unfaced stock and lifts out of it again:
        // the lift starts with material above its tip, under and beside it.
        let r = run(
            m.clone(),
            vec![
                line(1, [0., 0., 35.], [105.5, 105.5, 35.], MoveKind::Rapid),
                line(2, [105.5, 105.5, 35.], [105.5, 105.5, 8.], MoveKind::Rapid),
                line(3, [105.5, 105.5, 8.], [105.5, 105.5, 35.], MoveKind::Rapid),
            ],
        );
        assert!(!stock_findings(&r, 2).is_empty(), "{mode:?}: {r:?}");
        let lift = stock_findings(&r, 3);
        if mode == RapidMode::AxisIndependent {
            assert!(!lift.is_empty(), "{mode:?}: {r:?}");
            assert!(lift.iter().all(|f| f.status != Status::Clear));
        }
    }
    // A plunge cut below the top, then straight up out of the hole past its
    // unfaced walls: the walls' cells stand above the tip, so the lift stays
    // undecided (the cutter's outer bounds overlap them).
    let r = run(
        floor_model(RapidMode::AxisIndependent),
        vec![
            line(1, [0., 0., 35.], [105.5, 105.5, 35.], MoveKind::Rapid),
            line(2, [105.5, 105.5, 35.], [105.5, 105.5, 7.], MoveKind::Plunge),
            line(3, [105.5, 105.5, 7.], [105.5, 105.5, 35.], MoveKind::Rapid),
        ],
    );
    let lift = stock_findings(&r, 3);
    assert!(!lift.is_empty(), "{r:?}");
    assert!(lift.iter().all(|f| f.status == Status::Uncertain));
}

/// `posted`, with block `cycle` a canned-cycle block (`opens_cycle`, no
/// decoded move of its own) and the moves `covered` it runs after it, as
/// records that write no block (`cycle_event_index`).
fn posted_cycle(
    blocks: &[Block],
    cycle: usize,
    covered: &[(Vec3, Vec3)],
) -> (Vec<camlib::post::Line>, Vec<camlib::post::Checked>) {
    let (lines, mut checked) = posted(&[], blocks);
    checked[cycle].opens_cycle = true;
    let after = checked.split_off(cycle + 1);
    let next_line = lines[cycle].number + 1;
    let first_id = checked.len() as u64 + 1;
    for (k, (start, end)) in covered.iter().enumerate() {
        checked.push(camlib::post::Checked {
            event_index: cycle + 1 + k,
            line_interval: [next_line, next_line - 1],
            motion: Some(Motion {
                id: first_id + k as u64,
                operation: "op".into(),
                tool: "t1".into(),
                kind: MoveKind::Rapid,
                curve: Curve::Line { start: *start, end: *end },
                feed_mm_min: None,
                axis: Default::default(),
            }),
            deviation_bound_mm: None,
            control_effects: Some(vec![]),
            cycle_event_index: Some(cycle),
            opens_cycle: false,
            seconds: None,
            axis_move: None,
            machine_mm: None,
            offset_turns: None,
            rotary_ways: None,
        });
    }
    assert!(after.is_empty(), "the cycle is the last block here");
    (lines, checked)
}

fn cycle_travel(m: Model, blocks: &[Block], cycle: usize, covered: &[(Vec3, Vec3)]) -> Vec<Finding> {
    let (lines, checked) = posted_cycle(blocks, cycle, covered);
    let mut s = Session::new(m.clone(), manifest(), &dialect_definition(&m), &NEVER).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let motions = checked.iter().filter(|c| c.motion.is_some()).count() as u64;
    s.finish(motions, &NEVER)
        .unwrap()
        .findings
        .iter()
        .filter(|f| f.kind == "machine_travel")
        .cloned()
        .collect()
}

#[test]
fn a_canned_cycle_block_commands_its_axes_from_where_its_first_move_starts() {
    // #496: the first hole of a program as a canned cycle straight from home
    // (X and Y on their minimums): `G0 Z10`, then `G83 X50 Y40 Z5 R12 ...`.
    // The cycle's block names X and Y, but the machine is exactly at home
    // when the cycle's first move (to X50 Y40) starts, as when the same move
    // is written `G0 X50 Y40`: the start is inside, and the interval enters
    // X and Y along that move. It was refused as uncertain at home.
    let m = homed(WorkFrame::identity());
    let down = ("G0 Z10", Some((HOME_TIP, [0., 0., 10.])));
    let cycle = ("G83 X50 Y40 Z5 R12 Q2 F100", None);
    let moves = [
        ([0., 0., 10.], [50., 40., 10.]),
        ([50., 40., 10.], [50., 40., 5.]),
        ([50., 40., 5.], [50., 40., 10.]),
    ];
    let found = cycle_travel(m.clone(), &[down, cycle], 1, &moves);
    assert!(found.is_empty(), "{found:?}");
    // The explicit moves of the same hole: the same verdict.
    let explicit = exact_axes_travel(
        m.clone(),
        &[],
        &[
            down,
            ("G0 X50 Y40", Some(moves[0])),
            ("G1 Z5 F100", Some(moves[1])),
            ("G0 Z10", Some(moves[2])),
        ],
    );
    assert!(explicit.is_empty(), "{explicit:?}");
    // The cycle's words still command its axes: a hole whose position is
    // within the interval of the X minimum straddles it where the move ends,
    // and one beyond it by more than the interval is a violation.
    for (x, status) in [(0.01, Status::Uncertain), (-0.03, Status::Violation)] {
        let moves = [
            ([0., 0., 10.], [x, 40., 10.]),
            ([x, 40., 10.], [x, 40., 5.]),
            ([x, 40., 5.], [x, 40., 10.]),
        ];
        let found = cycle_travel(m.clone(), &[down, ("G83 X.. Y40 Z5 R12 Q2 F100", None)], 1, &moves);
        let first = found.iter().find(|f| f.motion_id == Some(3)).unwrap_or_else(|| panic!("{found:?}"));
        assert_eq!((first.status, first.bodies[0].as_str(), first.fraction), (status, "axis_x", 1.));
    }
    // A cycle at the hole the machine already stands over (X0 Y0 at home)
    // moves no axis in X or Y, yet its block commands them: the machine goes
    // to the commanded work position, which the interval places, so they
    // straddle their minimums from the cycle's first move on.
    let moves = [([0., 0., 10.], [0., 0., 5.]), ([0., 0., 5.], [0., 0., 10.])];
    let found = cycle_travel(m.clone(), &[down, ("G81 X0 Y0 Z5 R12 F100", None)], 1, &moves);
    assert!(
        found.iter().any(|f| f.status == Status::Uncertain
            && f.bodies[0] == "axis_x"
            && f.motion_id == Some(3)),
        "{found:?}"
    );
}

/// Rapids from the start pose, each with the block that writes it, after the
/// change to t1: the checked records of a posted program.
fn rapids(blocks: &[(&str, Vec3)]) -> (Vec<camlib::post::Line>, Vec<camlib::post::Checked>) {
    let line = |number: usize, text: &str| camlib::post::Line {
        number,
        event_index: Some(number - 1),
        operation: None,
        motion_id: None,
        text: text.into(),
        holds_axes: false,
    };
    let check = |number: usize, motion: Option<Motion>, effects| camlib::post::Checked {
        event_index: number - 1,
        line_interval: [number; 2],
        motion,
        deviation_bound_mm: None,
        control_effects: effects,
        cycle_event_index: None,
        opens_cycle: false,
        seconds: None,
        axis_move: None,
        machine_mm: None,
        offset_turns: None,
        rotary_ways: None,
    };
    let mut at = [0., 0., 35.];
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: at,
    };
    let mut lines = vec![line(1, "T1 M6")];
    let mut checked = vec![check(1, None, Some(vec![change]))];
    for (k, (text, end)) in blocks.iter().enumerate() {
        lines.push(line(k + 2, text));
        let motion = Motion {
            id: k as u64 + 1,
            operation: "round".into(),
            tool: "t1".into(),
            kind: MoveKind::Rapid,
            curve: Curve::Line {
                start: at,
                end: *end,
            },
            feed_mm_min: None,
            axis: Default::default(),
        };
        checked.push(check(k + 2, Some(motion), None));
        at = *end;
    }
    (lines, checked)
}
/// Every finding on the program's second run, once its first is clear.
fn second_run(m: Model, blocks: &[(&str, Vec3)]) -> Vec<Finding> {
    second_run_between(m, blocks, None, None)
}
/// The same with a block before the first tool change and one after the last
/// move.
fn second_run_between(
    m: Model,
    blocks: &[(&str, Vec3)],
    before: Option<&str>,
    after: Option<&str>,
) -> Vec<Finding> {
    let mut definition = definition(&m);
    definition["machine"]["dialect"] = json!({
        "axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": false,
        "tool_change": "m6",
        "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}],
    });
    let mut s = Session::new(m, manifest(), &definition, &NEVER).unwrap();
    let (mut lines, checked) = rapids(blocks);
    let last = lines.len() + 1;
    for (number, text) in [(0, before), (last, after)] {
        lines.extend(text.map(|text| camlib::post::Line {
            number,
            event_index: None,
            operation: None,
            motion_id: None,
            text: text.into(),
            holds_axes: false,
        }));
    }
    lines.sort_by_key(|line| line.number);
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let report = s.finish(blocks.len() as u64, &NEVER).unwrap();
    assert!(report.complete);
    let again = |f: &&Finding| f.route.as_deref() == Some("second_run");
    assert_eq!(report.findings.iter().filter(again).count(), report.findings.len());
    report.findings.clone()
}
#[test]
fn a_program_run_again_is_followed_from_where_it_ends() {
    // Down beside the blank at X 120, round it, and to its other side at the
    // same height: the next run's first block goes back through it.
    let round = [
        ("G0 X120 Y105", [120., 105., 35.]),
        ("G0 X120 Y105 Z2", [120., 105., 2.]),
        ("G0 X120 Y90 Z2", [120., 90., 2.]),
        ("G0 X90 Y90 Z2", [90., 90., 2.]),
        ("G0 X90 Y105 Z2", [90., 105., 2.]),
    ];
    let found = second_run(model(), &round);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].status, Status::Violation);
    assert_eq!(found[0].kind, "second_run");
    assert_eq!(found[0].bodies, ["@tool".to_string(), "@stock".into()]);
    let text = &found[0].detail;
    assert!(text.contains("From X90 Y105 Z2 to X120 Y105 Z2"), "{text}");
    assert!(text.contains("end_position"), "{text}");
    // Up again before it ends, by its own move or by what the control's end
    // code is declared to do, it is clear.
    let mut up = round.to_vec();
    up.push(("G0 X90 Y105 Z35", [90., 105., 35.]));
    assert!(second_run(model(), &up).is_empty());
    let mut lifts = model();
    lifts.program_end_route_mm = vec![[None, None, Some(60.)]];
    assert!(second_run(lifts, &round).is_empty());
    // The spindle head meets what stands higher than the tool does.
    let mut high = model();
    fixture(&mut high, [104., 104., 30.], [106., 106., 34.]);
    let found = second_run(high, &round);
    let clamp = found
        .iter()
        .find(|f| f.bodies.contains(&"clamp".into()) && f.bodies.contains(&"head".into()))
        .unwrap();
    assert_eq!(clamp.status, Status::Violation);
}
#[test]
fn a_tool_change_that_lifts_z_may_be_left_out() {
    let round = [
        ("G0 X120 Y105", [120., 105., 35.]),
        ("G0 X120 Y105 Z2", [120., 105., 2.]),
        ("G0 X120 Y90 Z2", [120., 90., 2.]),
        ("G0 X90 Y90 Z2", [90., 90., 2.]),
        ("G0 X90 Y105 Z2", [90., 105., 2.]),
    ];
    let mut m = model();
    let route = m.tool_change_routes.get_mut("t1").unwrap();
    route.before_index_mm = vec![[None, None, Some(60.)]];
    // The tool the program ends with is the one it begins with.
    let found = second_run(m, &round);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].status, Status::Uncertain);
    assert!(found[0].detail.contains("a control that skips the change"));
}
#[test]
fn a_retract_the_program_writes_itself_is_run_whatever_the_change_does() {
    let round = [
        ("G0 X120 Y105", [120., 105., 35.]),
        ("G0 X120 Y105 Z2", [120., 105., 2.]),
        ("G0 X120 Y90 Z2", [120., 90., 2.]),
        ("G0 X90 Y90 Z2", [90., 90., 2.]),
        ("G0 X90 Y105 Z2", [90., 105., 2.]),
    ];
    let lifts = || {
        let mut m = model();
        let route = m.tool_change_routes.get_mut("t1").unwrap();
        route.before_index_mm = vec![[None, None, Some(60.)]];
        m
    };
    let own = Some("G53 G0 Z60.");
    // Without it a skipped change leaves the tool beside the blank.
    assert_eq!(second_run_between(lifts(), &round, None, None).len(), 1);
    assert!(second_run_between(lifts(), &round, own, None).is_empty());
    assert!(second_run_between(lifts(), &round, None, own).is_empty());
    // A machine whose changer moves nothing is taken up by it as well.
    assert!(second_run_between(model(), &round, None, own).is_empty());
}
#[test]
fn a_clamp_the_first_run_passes_beside_is_passed_beside_again() {
    // Level at Z 12 in front of the blank from X 120 to X 90, 0.3 mm beside a clamp
    // with the holder. The work offset is known to 0.5 mm, and moves the tool
    // and the clamp together.
    let level = [
        ("G0 X120 Y90", [120., 90., 35.]),
        ("G0 X120 Y90 Z12", [120., 90., 12.]),
        ("G0 X90 Y90 Z12", [90., 90., 12.]),
    ];
    let clamped = || {
        let mut m = model();
        m.work_error_min_mm = [-0.5; 3];
        m.work_error_max_mm = [0.5; 3];
        m.bodies.push(Body {
            id: "clamp".into(),
            component: "fixture".into(),
            mount: Mount::Workpiece,
            solids: vec![box_([104., 93.3, 15.], [106., 95., 34.])],
            indexed_solids: Default::default(),
        });
        m
    };
    assert!(second_run(clamped(), &level).is_empty());
    // An end code that takes Y to a machine position puts it there without
    // the offset: the clamp may then be nearer.
    let mut parks = clamped();
    parks.program_end_route_mm = vec![[None, Some(90.), None]];
    let found = second_run(parks, &level);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].status, Status::Uncertain);
    assert!(found[0].bodies.contains(&"clamp".into()));
}
#[test]
fn an_end_above_everything_is_asked_for_only_where_the_spindle_reaches_it() {
    let round = [
        ("G0 X120 Y105", [120., 105., 35.]),
        ("G0 X120 Y105 Z2", [120., 105., 2.]),
        ("G0 X120 Y90 Z2", [120., 90., 2.]),
        ("G0 X90 Y90 Z2", [90., 90., 2.]),
        ("G0 X90 Y105 Z2", [90., 105., 2.]),
    ];
    // A post 40 mm high beside the way, and a tool 25 mm long: Z 65.
    let post = |top: f64| {
        let mut m = model();
        m.axes[2].max_mm = top;
        m.bodies.push(Body {
            id: "post".into(),
            component: "fixture".into(),
            mount: Mount::Workpiece,
            solids: vec![box_([150., 150., 0.], [152., 152., 40.])],
            indexed_solids: Default::default(),
        });
        second_run(m, &round)
    };
    let found = post(200.);
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].detail.contains("a gauge_z_mm above 65 is"));
    let found = post(62.);
    assert_eq!(found.len(), 1, "{found:?}");
    let text = &found[0].detail;
    assert!(text.contains("travel ends below"), "{text}");
    assert!(text.contains("xy_mm=(120, 105)"), "{text}");
}

/// The work offset is known to 0.05 in Y. A block takes the tool to X-20, and
/// its change then goes over to X20 and back at the level of a clamp `gap`
/// beside the holder (radius 3). What the route found of it.
fn beside_on_a_change(mount: Mount, gap: f64) -> Vec<Finding> {
    let mut m = model();
    (m.work_error_min_mm, m.work_error_max_mm) = ([0., -0.05, 0.], [0., 0.05, 0.]);
    m.options.spatial_resolution_mm = 0.002;
    fixture(&mut m, [-2., 3. + gap, 48.], [2., 8., 52.]);
    m.bodies.last_mut().unwrap().mount = mount;
    let route = m.tool_change_routes.get_mut("t1").unwrap();
    route.before_index_mm = vec![[Some(20.), None, None]];
    route.after_index_mm = vec![[Some(-20.), None, None]];
    let mut s = session(m);
    let there = [-20., 0., 35.];
    s.event(motion(there, true), 0, &NEVER).unwrap();
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: there,
    };
    s.event(change, 1, &NEVER).unwrap();
    let r = s.finish(1, &NEVER).unwrap();
    let on_route = |f: &&Finding| f.route.as_ref().is_some_and(|r| r.starts_with("tool_change"));
    r.findings.iter().filter(on_route).cloned().collect()
}

/// The words put Y where the change begins, so it is off by the offset's
/// error, beside a post of the machine. A clamp on the work is off with it.
#[test]
fn a_route_from_a_work_position_carries_the_offset_s_error() {
    assert!(!beside_on_a_change(Mount::Fixed, 0.04).is_empty());
    assert!(beside_on_a_change(Mount::Fixed, 0.06).is_empty());
    assert!(beside_on_a_change(Mount::Workpiece, 0.01).is_empty());
}

/// "t1" is 25 long to 0.05, and its change to "t2" moves nothing. The spindle
/// is where the length of "t1" put it until a block names Z, so "t2" may be
/// 0.05 lower than its place on the way over a clamp there.
#[test]
fn a_tool_begins_where_the_length_of_the_one_before_it_put_the_spindle() {
    let run = |gap: f64| {
        let mut m = model();
        m.options.spatial_resolution_mm = 0.002;
        fixture(&mut m, [-2., -2., 20.], [2., 2., 35. - gap]);
        m.bodies.last_mut().unwrap().mount = Mount::Workpiece;
        let mut t2 = m.tools[0].clone();
        (t2.tool, t2.length_register) = ("t2".into(), 2);
        m.tools.push(t2);
        m.tools[0].gauge_offset_min_mm[2] = 24.95;
        m.tools[0].gauge_offset_max_mm[2] = 25.05;
        let route = m.tool_change_routes["t1"].clone();
        m.tool_change_routes.insert("t2".into(), route);
        let mut tools = manifest();
        let mut second = tools.tools[0].clone();
        second.id = "t2".into();
        tools.tools.push(second);
        tools.initial_position_mm = [-20., 0., 35.];
        m.initial_axes_mm = [-20., 0., 60.];
        let mut d = definition(&m);
        let table = d["machine"]["tools"].as_array_mut().unwrap();
        table.push(json!({"tool": "t2", "length_register": 2}));
        let mut s = Session::new(m, tools, &d, &NEVER).unwrap();
        let go = |id, tool: &str, start, end| Event::Motion {
            motion: Motion {
                id,
                operation: "move".into(),
                tool: tool.into(),
                kind: MoveKind::Rapid,
                curve: Curve::Line { start, end },
                feed_mm_min: None,
                axis: Default::default(),
            },
        };
        let (a, b, c) = ([-20., 0., 35.], [-10., 0., 35.], [20., 0., 35.]);
        let change = Event::ToolChange {
            tool: "t2".into(),
            number: 2,
            length_register: 2,
            position_after_mm: b,
        };
        for (k, event) in [go(1, "t1", a, b), change, go(2, "t2", b, c)].into_iter().enumerate() {
            s.event(event, k, &NEVER).unwrap();
        }
        s.finish(2, &NEVER).unwrap().status
    };
    assert_eq!(run(0.04), Status::Uncertain);
    assert_eq!(run(0.06), Status::Clear);
}

// A lathe with a crash model, run again.

/// An outside turning tool: from its tip, 0.8 in nose radius, the shank goes
/// 100 out along X.
fn outside_tool(id: &str, number: u32, carriage_to_tip_mm: [f64; 2]) -> TurnToolSetting {
    let insert = Insert::iso_turning(80., 95., 12., 0.8).unwrap();
    let holder = Holder::rectangle(&insert, 0.8, TurnSide::Outer, 20., 100., 0.).unwrap();
    TurnToolSetting {
        tool: TurningTool {
            id: id.into(),
            insert,
            nose_radius_mm: 0.8,
            side: TurnSide::Outer,
            hand: Hand::Right,
            holder,
            body: Some(ToolBody {
                insert: Some(InsertBody {
                    insert_thickness_mm: 3.,
                    insert_clearance_deg: 7.,
                    rake_deg: 0.,
                    inclination_deg: 0.,
                    edge_deg: 5.,
                    curved_for_diameter_mm: None,
                    blade_clearance: None,
                    size_tolerance: None,
                }),
                holder_y_mm: [-10., 2.],
                bar_axis_y_mm: 0.,
                solid_bar: None,
                model: None,
            }),
        },
        number,
        offset: number,
        carriage_to_tip_mm: Some(carriage_to_tip_mm),
    }
}
/// The second run of a lathe program that begins with "one" and ends with
/// "two", the first run being clear. The start is (radius 40, z 20) before a
/// bar of radius 20 with its front at z 2, and the turret's reference point
/// is 60 out and 40 toward the tailstock from the tip of "one", 60 out and
/// `two` from that of "two". The turret stays where it is at a change, so
/// "one" puts it at machine X100 Z60 and "two", parked at the end, at X100
/// Z(20 + two). A slide carries the turret, 30 to 34 behind the reference.
fn lathe_run_again(two: f64, rapid_mode: RapidMode, extra: &[(&str, Vec3, Vec3)]) -> Vec<Finding> {
    lathe_run_again_with(two, rapid_mode, extra, 0.)
}
/// The same, with the envelope of the change to "two" `reach` longer toward
/// the chuck than that of the change to "one".
fn lathe_run_again_with(
    two: f64,
    rapid_mode: RapidMode,
    extra: &[(&str, Vec3, Vec3)],
    reach: f64,
) -> Vec<Finding> {
    let (start, bar) = ([40., 0., 20.], (-60., 2., 20.));
    let facing = |id: &str, tool: &str| {
        serde_json::from_value(json!({"kind": "face", "id": id, "tool": tool, "z_mm": 0.,
            "stepdown_mm": 1., "feed_mm_rev": 0.1, "rpm": 1000.}))
        .unwrap()
    };
    let setup = TurnSetup {
        part: TurnProfile {
            points: vec![[0., 0., 0.], [15., 0., 0.], [15., -40., 0.]],
        },
        bore: None,
        chuck_z_mm: -55.,
        grip: None,
        tools: vec![
            outside_tool("one", 1, [-60., -40.]),
            outside_tool("two", 2, [-60., -two]),
        ],
        operations: vec![facing("first", "one"), facing("second", "two")],
        clearance_mm: 2.,
        tolerance_mm: 1e-3,
        feed_per_rev: false,
        face_grooves: vec![],
        controlled_point: Default::default(),
        tool_change: TurnToolChange::CarriageKept,
    };
    let mut lathe = model();
    lathe.id = "synthetic-lathe".into();
    lathe.process = Process::Turning;
    lathe.axes = std::array::from_fn(|k| Axis {
        drive: if k == 1 { Drive::Fixed } else { Drive::Head },
        min_mm: if k == 1 { 0. } else { -300. },
        max_mm: if k == 1 { 0. } else { 300. },
    });
    lathe.initial_axes_mm = [100., 0., 60.];
    lathe.initial_tool = Some("one".into());
    lathe.rapid_mode = rapid_mode;
    lathe.tools = [("one", 1, 40.), ("two", 2, two)]
        .map(|(tool, length_register, z)| ToolCalibration {
            tool: tool.into(),
            length_register,
            body_solids: vec![],
            gauge_offset_min_mm: [60., 0., z],
            gauge_offset_max_mm: [60., 0., z],
        })
        .into();
    let body = |id: &str, component: &str, mount, lo, hi| Body {
        id: id.into(),
        component: component.into(),
        mount,
        solids: vec![box_(lo, hi)],
        indexed_solids: Default::default(),
    };
    lathe.bodies = vec![
        body("chuck", "chuck", Mount::Fixed, [-30., -30., -90.], [30., 30., -61.]),
        body("turret", "turret", Mount::Head, [-5., -15., -2.], [25., 15., 2.]),
        body("slide", "auxiliary", Mount::Head, [-5., -5., 30.], [5., 5., 34.]),
    ];
    for (id, lo, hi) in extra {
        (lathe.bodies).push(body(id, "tailstock", Mount::Fixed, *lo, *hi));
    }
    lathe.absent_components = ["other_tools", "tailstock", "quill", "steady_rest", "bed", "enclosure"]
        .into_iter()
        .filter(|c| extra.is_empty() || *c != "tailstock")
        .map(|c| (c.to_string(), "synthetic lathe without one".to_string()))
        .collect();
    lathe.allowed_contacts = ["turret", "slide"]
        .map(|b| AllowedContact {
            bodies: [b.into(), "@tool".into()],
            reason: "carries it".into(),
            min_contact_mm2: None,
        })
        .into();
    let route = |reach: f64| ToolRoute {
        reference: "synthetic complete indexing envelope".into(),
        before_index_mm: vec![],
        index_envelopes: vec![box_([-75., -20., -60. - reach], [60., 20., 22.])],
        replaces: vec!["@tool".into(), "turret".into()],
        after_index_mm: vec![],
    };
    lathe.tool_change_routes = [("one", 0.), ("two", reach)]
        .map(|(tool, reach)| (tool.to_string(), route(reach)))
        .into();
    let definition = json!({"machine": {
        "frame": WorkFrame::identity(), "work_to_machine": lathe.work_to_machine, "work_offset": 1,
        "tools": [{"tool": "one", "length_register": 1}, {"tool": "two", "length_register": 2}],
        "dialect": {"axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": true,
            "tool_change": "lathe_t",
            "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}]},
    }});
    let manifest = StreamManifest {
        stock: RunStockSpec::Turn(TurnStockSpec {
            version: 1,
            units: "mm".into(),
            z_min_mm: bar.0,
            z_max_mm: bar.1,
            outer_radius_mm: bar.2,
            bore_radius_mm: 0.,
            cell_mm: 0.5,
            max_cells: 10_000,
            sections: vec![],
        }),
        tools: setup.proxy_tools(),
        initial_position_mm: start,
        turning: Some(setup),
        ..manifest()
    };

    // "one" steps aside and back; "two" goes round by X120 to the start.
    let (mut lines, mut checked) = (vec![], vec![]);
    let mut record = |blocks: &[&str], motion: Option<Motion>, change: Option<Event>| {
        let first = lines.len() + 1;
        for text in blocks {
            lines.push(camlib::post::Line {
                number: lines.len() + 1,
                event_index: Some(checked.len()),
                operation: None,
                motion_id: None,
                text: (*text).into(),
                holds_axes: false,
            });
        }
        checked.push(camlib::post::Checked {
            event_index: checked.len(),
            line_interval: [first, lines.len()],
            motion,
            deviation_bound_mm: None,
            control_effects: change.map(|e| vec![e]),
            cycle_event_index: None,
            opens_cycle: false,
            seconds: None,
            axis_move: None,
            machine_mm: None,
            offset_turns: None,
            rotary_ways: None,
        });
    };
    let change = |tool: &str, number, position_after_mm| Event::ToolChange {
        tool: tool.into(),
        number,
        length_register: number,
        position_after_mm,
    };
    let mut id = 0;
    let mut go = |operation: &str, tool: &str, start: Vec3, end: Vec3| {
        id += 1;
        Some(Motion {
            id,
            operation: operation.into(),
            tool: tool.into(),
            kind: MoveKind::Rapid,
            curve: Curve::Line { start, end },
            feed_mm_min: None,
            axis: Default::default(),
        })
    };
    let aside = [45., 0., 20.];
    record(&["T0101", "G0 X80 Z20"], None, Some(change("one", 1, start)));
    record(&["G0 X90"], go("first", "one", start, aside), None);
    record(&["G0 X80"], go("first", "one", aside, start), None);
    // The turret stands, so the new tip is off by the two offsets.
    let there = [40., 0., 60. - two];
    let (out, along) = ([60., 0., there[2]], [60., 0., 20.]);
    record(&["T0202"], None, Some(change("two", 2, there)));
    let mut moves = 4;
    record(&["G0 X120"], go("second", "two", there, out), None);
    if there[2] == 20. {
        moves -= 1;
    } else {
        record(&["G0 Z20"], go("second", "two", out, along), None);
    }
    record(&["G0 X80"], go("second", "two", along, start), None);
    let mut s = Session::new(lathe, manifest, &definition, &NEVER).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let report = s.finish(moves + 1, &NEVER).unwrap();
    assert!(report.complete);
    // The first run is clear: what is found is the second one's.
    let again = |f: &Finding| f.route.as_deref() == Some("second_run") && f.kind == "second_run";
    assert!(report.findings.iter().all(again), "{:?}", report.findings);
    report.findings.clone()
}

/// The first tool's rapid to the start takes the slide from Z30+30..34 to
/// Z60+30..34 at X100, where the first run never goes along: it went round by
/// X120.
#[test]
fn a_lathe_s_slide_and_turret_are_followed_to_the_start_on_a_second_run() {
    let linear = RapidMode::Linear;
    assert!(lathe_run_again(10., linear, &[]).is_empty());
    let post = [("post", [102., -2., 84.], [104., 2., 86.])];
    let found = lathe_run_again(10., linear, &post);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].status, Status::Violation);
    let mut met = found[0].bodies.clone();
    met.sort();
    assert_eq!(met, ["post", "slide"]);
    let text = &found[0].detail;
    assert!(
        text.contains("the run before ends with two at work X40.000 (radius) Z20.000")
            && text.contains("the change puts one at work X40.000 (radius) Z-10.000")
            && text.contains("initial_position_mm"),
        "{text}"
    );
    // Each axis at its own rate may pass there too, and is not known to.
    let found = lathe_run_again(10., RapidMode::AxisIndependent, &post);
    assert_eq!((found.len(), found[0].status), (1, Status::Uncertain), "{found:?}");
    // The post further back is behind the whole way, and with two tools as
    // long as each other the turret is where it was.
    assert!(lathe_run_again(10., linear, &[("post", [102., -2., 95.], [104., 2., 97.])]).is_empty());
    assert!(lathe_run_again(40., linear, &post).is_empty());
}

/// The turret indexes where the last tool was put away, Z30, which is 30
/// nearer the chuck than where the first run changed tools: the declared
/// envelope, 60 to that side, reaches Z-30.
#[test]
fn a_lathe_indexes_where_its_last_tool_was_put_away_on_a_second_run() {
    let steady = [("steady", [102., -2., -28.], [104., 2., -26.])];
    let found = lathe_run_again(10., RapidMode::Linear, &steady);
    assert_eq!(found.len(), 1, "{found:?}");
    assert_eq!(found[0].status, Status::Uncertain);
    assert!(found[0].bodies.contains(&"@index".into()) && found[0].bodies.contains(&"steady".into()));
    assert!(lathe_run_again(40., RapidMode::Linear, &steady).is_empty());
}

/// "two" swings away as the turret turns on to "one", and its own change's
/// envelope is what encloses it, 20 longer to that side: down to Z-50 where it
/// was put away, and to Z-20 where the first run changes tools.
#[test]
fn a_lathe_s_last_tool_swings_away_in_its_own_envelope_on_a_second_run() {
    let steady = [("steady", [102., -2., -38.], [104., 2., -36.])];
    assert!(lathe_run_again(10., RapidMode::Linear, &steady).is_empty());
    let found = lathe_run_again_with(10., RapidMode::Linear, &steady, 20.);
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].bodies.contains(&"@index".into()) && found[0].bodies.contains(&"steady".into()));
}

/// One tool on the same lathe goes from (radius 40, z 20) to z 14 and back,
/// past a fixed body from `lo` to `hi`. Everything the check finds.
fn lathe_pass(tool: TurningTool, lo: Vec3, hi: Vec3) -> Vec<Finding> {
    let start = [40., 0., 20.];
    let setup = TurnSetup {
        part: TurnProfile {
            points: vec![[0., 0., 0.], [15., 0., 0.], [15., -40., 0.]],
        },
        bore: None,
        chuck_z_mm: -55.,
        grip: None,
        tools: vec![TurnToolSetting {
            tool,
            number: 1,
            offset: 1,
            carriage_to_tip_mm: None,
        }],
        operations: vec![
            serde_json::from_value(json!({"kind": "face", "id": "first", "tool": "one", "z_mm": 0.,
                "stepdown_mm": 1., "feed_mm_rev": 0.1, "rpm": 1000.}))
            .unwrap(),
        ],
        clearance_mm: 2.,
        tolerance_mm: 1e-3,
        feed_per_rev: false,
        face_grooves: vec![],
        controlled_point: Default::default(),
        tool_change: Default::default(),
    };
    let mut lathe = model();
    lathe.id = "synthetic-lathe".into();
    lathe.process = Process::Turning;
    lathe.axes = std::array::from_fn(|k| Axis {
        drive: if k == 1 { Drive::Fixed } else { Drive::Head },
        min_mm: if k == 1 { 0. } else { -300. },
        max_mm: if k == 1 { 0. } else { 300. },
    });
    lathe.initial_axes_mm = [100., 0., 60.];
    lathe.initial_tool = Some("one".into());
    lathe.tools = vec![ToolCalibration {
        tool: "one".into(),
        length_register: 1,
        body_solids: vec![],
        gauge_offset_min_mm: [60., 0., 40.],
        gauge_offset_max_mm: [60., 0., 40.],
    }];
    let body = |id: &str, component: &str, lo, hi| Body {
        id: id.into(),
        component: component.into(),
        mount: Mount::Fixed,
        solids: vec![box_(lo, hi)],
        indexed_solids: Default::default(),
    };
    lathe.bodies = vec![
        body("chuck", "chuck", [-30., -30., -90.], [30., 30., -61.]),
        body("stop", "tailstock", lo, hi),
    ];
    lathe.absent_components = ["turret", "other_tools", "quill", "steady_rest", "bed", "enclosure"]
        .map(|c| (c.to_string(), "synthetic lathe without one".to_string()))
        .into();
    lathe.allowed_contacts = vec![];
    // Round the tool where it is changed, Z15 and up.
    lathe.tool_change_routes = [(
        "one".to_string(),
        ToolRoute {
            reference: "synthetic complete indexing envelope".into(),
            before_index_mm: vec![],
            index_envelopes: vec![box_([-75., -20., -45.], [60., 20., 22.])],
            replaces: vec!["@tool".into()],
            after_index_mm: vec![],
        },
    )]
    .into();
    let definition = json!({"machine": {
        "frame": WorkFrame::identity(), "work_to_machine": lathe.work_to_machine, "work_offset": 1,
        "tools": [{"tool": "one", "length_register": 1}],
        "dialect": {"axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": true,
            "tool_change": "lathe_t",
            "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}]},
    }});
    let manifest = StreamManifest {
        stock: RunStockSpec::Turn(TurnStockSpec {
            version: 1,
            units: "mm".into(),
            z_min_mm: -60.,
            z_max_mm: 2.,
            outer_radius_mm: 20.,
            bore_radius_mm: 0.,
            cell_mm: 0.1,
            max_cells: 10_000,
            sections: vec![],
        }),
        tools: setup.proxy_tools(),
        initial_position_mm: start,
        turning: Some(setup),
        ..manifest()
    };
    let there = [40., 0., 14.];
    let go = |id, start, end| {
        Some(Motion {
            id,
            operation: "first".into(),
            tool: "one".into(),
            kind: MoveKind::Rapid,
            curve: Curve::Line { start, end },
            feed_mm_min: None,
            axis: Default::default(),
        })
    };
    let change = Event::ToolChange {
        tool: "one".into(),
        number: 1,
        length_register: 1,
        position_after_mm: start,
    };
    let (mut lines, mut checked) = (vec![], vec![]);
    for (blocks, motion, change) in [
        (vec!["T0101", "G0 X80 Z20"], None, Some(change)),
        (vec!["G0 Z14"], go(1, start, there), None),
        (vec!["G0 Z20"], go(2, there, start), None),
    ] {
        let first = lines.len() + 1;
        for text in blocks {
            lines.push(camlib::post::Line {
                number: lines.len() + 1,
                event_index: Some(checked.len()),
                operation: None,
                motion_id: None,
                text: text.into(),
                holds_axes: false,
            });
        }
        checked.push(camlib::post::Checked {
            event_index: checked.len(),
            line_interval: [first, lines.len()],
            motion,
            deviation_bound_mm: None,
            control_effects: change.map(|e| vec![e]),
            cycle_event_index: None,
            opens_cycle: false,
            seconds: None,
            axis_move: None,
            machine_mm: None,
            offset_turns: None,
            rotary_ways: None,
        });
    }
    let mut s = Session::new(lathe, manifest, &definition, &NEVER).unwrap();
    s.chunk(&lines, &checked, &NEVER).unwrap();
    let report = s.finish(2, &NEVER).unwrap();
    assert!(report.complete);
    report.findings.clone()
}

/// Two inserts with 0.8 in nose radius, its centre (0.8, 0.8) from the tip,
/// and the edge toward the chuck 17.5 degrees off X toward it (35 degrees,
/// neutral) or 5 degrees off X away from it (80 degrees at 95). By hand, with
/// n that edge's outward normal it is where n (x - 0.8, z - 0.8) = 0.8:
/// - n = (-0.30071, -0.95372): at x 2, z -0.41718. The far end of the edge is
///   at z -3.57, and a box round the insert is down there at every x.
/// - n = (0.08716, -0.99619): at x 9, z 0.71435, and a box is at z 0.
///
/// A stop whose corner is 0.15 off the edge is passed, though the box is over
/// it; one 0.02 inside the edge is refused.
#[test]
fn a_lathe_tool_is_checked_as_it_is_and_not_as_its_box() {
    let one = |included, approach: f64| {
        let mut t = outside_tool("one", 1, [0.; 2]).tool;
        t.insert = Insert::iso_turning(included, approach, 12., 0.8).unwrap();
        t.holder = Holder::rectangle(&t.insert, 0.8, TurnSide::Outer, 20., 100., 0.).unwrap();
        let body = t.body.as_mut().unwrap().insert.as_mut().unwrap();
        body.edge_deg = approach - 90.;
        t
    };
    for (included, approach, [low, high], x, edge, cos) in [
        (35., 72.5, [30., 42.], 2_f64, -0.41718, 0.95372),
        (80., 95., [49., 51.5], 9., 0.71435, 0.99619),
    ] {
        let slope = f64::to_radians(approach - 90.);
        let worked = 0.8 + (slope.sin() * (x - 0.8) - 0.8) / slope.cos();
        assert!((worked - edge).abs() < 2e-5, "{worked}");
        let pass = |off: f64| {
            let top = 14. + worked - off / cos;
            lathe_pass(one(included, approach), [low, -2., 4.], [high, 2., top])
        };
        let found = pass(0.15);
        assert!(found.is_empty(), "{included}: {found:?}");
        let found = pass(-0.02);
        assert!(found.iter().any(|f| f.kind == "machine_contact"), "{included}: {found:?}");
        for f in &found {
            assert_eq!(f.status, Status::Uncertain, "{f:?}");
            assert!(f.bodies.contains(&"@tool".into()) && f.bodies.contains(&"stop".into()), "{f:?}");
        }
    }
}

/// A bar of radius 20 is round: a body whose corner is 16 from its axis along
/// X and along Y is 22.6 from the axis, and one at 14.1 is at 19.94, in it.
#[test]
fn a_body_beside_a_turned_bar_is_held_to_the_circle() {
    let beside = |at: f64| {
        let tool = outside_tool("one", 1, [0.; 2]).tool;
        lathe_pass(tool, [at, at, -30.], [30., 30., -10.])
    };
    let found = beside(16.);
    assert!(found.is_empty(), "{found:?}");
    let found = beside(14.1);
    assert!(found.iter().any(|f| f.kind == "machine_stock_contact"), "{found:?}");
    // It stands there on the second run too.
    for f in &found {
        assert_eq!(f.status, Status::Uncertain, "{f:?}");
        assert!(f.bodies.contains(&"stop".into()) && f.bodies.contains(&"@stock".into()), "{f:?}");
    }
}

/// The first moves of a program in inches at four decimals whose setup starts
/// at X 1, Y 2 (its words X0.0394 Y0.0787: 1.00076, 1.99898 mm), as decoded:
/// the change to t1, the block that names X and Y, and the way down.
fn in_inches(m: Model, start: Vec3, names: &str) -> Result<Report, String> {
    in_inches_after(m, start, names, None)
}
/// The same with the change going to a tool table's pose, `table`.
fn in_inches_after(
    m: Model,
    start: Vec3,
    names: &str,
    table: Option<Vec3>,
) -> Result<Report, String> {
    let mut definition = definition(&m);
    definition["machine"]["output_units"] = json!("inch");
    definition["machine"]["decimals"] = json!(4);
    definition["machine"]["dialect"] = json!({
        "axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": false,
        "tool_change": "m6",
        "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}],
    });
    let mut stock = manifest();
    stock.initial_position_mm = start;
    stock.tool_change = table.map(|tip| {
        ToolChangePose::Table(TablePose {
            tips_mm: [("t1".to_string(), tip)].into(),
        })
    });
    let line = |number: usize, event_index: Option<usize>, text: &str| camlib::post::Line {
        number,
        event_index,
        operation: None,
        motion_id: None,
        text: text.into(),
        holds_axes: false,
    };
    let check = |event_index: usize, number: usize, motion, effects| camlib::post::Checked {
        event_index,
        line_interval: [number; 2],
        motion,
        deviation_bound_mm: None,
        control_effects: effects,
        cycle_event_index: None,
        opens_cycle: false,
        seconds: None,
        axis_move: None,
        machine_mm: None,
        offset_turns: None,
        rotary_ways: None,
    };
    let change = Event::ToolChange {
        tool: "t1".into(),
        number: 1,
        length_register: 1,
        position_after_mm: start,
    };
    let down = Motion {
        id: 1,
        operation: "down".into(),
        tool: "t1".into(),
        kind: MoveKind::Rapid,
        curve: Curve::Line {
            start,
            end: [start[0], start[1], 20.32],
        },
        feed_mm_min: None,
        axis: Default::default(),
    };
    let lines = [
        line(1, Some(0), "T1 M6"),
        line(2, None, names),
        line(3, Some(1), "G0 Z0.8"),
    ];
    let checked = [
        check(0, 1, None, Some(vec![change])),
        check(1, 3, Some(down), None),
    ];
    let mut s = Session::new(m, stock, &definition, &NEVER)?;
    s.chunk(&lines, &checked, &NEVER)?;
    s.finish(1, &NEVER).cloned()
}
#[test]
fn a_start_no_word_says_exactly_is_where_it_was_declared_until_a_block_names_it() {
    let words = [0.0394 * 25.4, 0.0787 * 25.4, 35.];
    let names = "G0 X0.0394 Y0.0787";
    let mut m = model();
    m.initial_axes_mm = [1., 2., 60.];
    for tool in [Some("t1".to_string()), None] {
        m.initial_tool = tool;
        let report = in_inches(m.clone(), words, names).unwrap();
        assert!(report.complete);
        assert_eq!((report.decoded_motions, report.tool_changes), (1, 1));
        assert!(report.findings.is_empty(), "{:?}", report.findings);
        // An axis no block names stays there: it is on its way down where it
        // was declared.
        assert!(in_inches(m.clone(), words, "(start)").is_ok());
        // Farther than half a step it is another place, as in millimetres:
        // 0.00127 mm, and X 1.003 is 0.0022 off.
        let mut far = m.clone();
        far.initial_axes_mm[0] = 1.003;
        assert!(in_inches(far, words, names).is_err());
        // And so is a height no word was read for.
        let mut low = m.clone();
        low.initial_axes_mm[2] = 60.001;
        assert!(in_inches(low, words, names).is_err());
    }
    // A tool table's pose is taken the same way, and a pose beside its words by
    // less than the check's own tolerance too: the next move starts at the words.
    for beside in [0.00076, 5e-6] {
        let pose = [words[0] - beside, words[1], 35.];
        let mut m = model();
        m.initial_axes_mm = [pose[0], pose[1], 60.];
        m.initial_tool = None;
        let report = in_inches_after(m.clone(), words, names, Some(pose)).unwrap();
        assert!(report.complete && report.findings.is_empty(), "{beside}");
        // Farther than half a step it is another place.
        let far = [pose[0] - 0.0015, pose[1], 35.];
        assert!(in_inches_after(m, words, names, Some(far)).is_err());
    }
    // The head's side is at X 0 where the machine stands and at 0.00076 where
    // the word sends it. A guard up to X 0.0004 beside it is in its way there.
    fixture(&mut m, [-4., -4., 62.], [0.0004, 8., 68.]);
    let report = in_inches(m.clone(), words, names).unwrap();
    assert_eq!(report.status, Status::Violation);
    assert!(
        report
            .findings
            .iter()
            .all(|f| f.bodies.contains(&"clamp".into())),
        "{:?}",
        report.findings
    );
    // One on the other side is met where the word sends it.
    let mut after = model();
    after.initial_axes_mm = [1., 2., 60.];
    fixture(&mut after, [2.0004, -4., 62.], [6., 8., 68.]);
    let report = in_inches(after, words, names).unwrap();
    assert_eq!(report.status, Status::Violation);
}
