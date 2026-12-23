//! A plan made on any number of threads, against the plan made by one thread
//! out of the surface queries walked in full (`PreparedSurface::answer_plainly`):
//! the same moves bit for bit, the same report, the same refusal.
use super::*;
use crate::{
    stock::{StockSpec, SweepOptions},
    tool::{Cutter as Mill, CutterShape, HolderSection, ToolAssembly},
};
use serde_json::{Value, json};
use std::{cell::Cell, sync::atomic::AtomicBool};

const SIZE: [f64; 2] = [30., 20.];

/// Facets over 30 x 20 mm, their heights within 3 to 9 mm.
fn facets(kind: &str) -> Vec<[Vec3; 3]> {
    let mut out = vec![];
    if kind == "steps" {
        // Level steps along X with vertical walls between them, the hollow
        // twice as wide as the 6 mm cutter.
        let heights = [4., 7., 5., 5., 8.];
        for (i, z) in heights.into_iter().enumerate() {
            let (x0, x1) = (6. * i as f64, 6. * (i + 1) as f64);
            let level = [[x0, 0., z], [x1, 0., z], [x1, 20., z], [x0, 20., z]];
            out.extend([
                [level[0], level[1], level[2]],
                [level[0], level[2], level[3]],
            ]);
            if let Some(&next) = heights.get(i + 1)
                && next != z
            {
                let wall = [[x1, 0., z], [x1, 20., z], [x1, 20., next], [x1, 0., next]];
                out.extend([[wall[0], wall[1], wall[2]], [wall[0], wall[2], wall[3]]]);
            }
        }
        return out;
    }
    let (nx, ny) = (24, 16);
    let mut state = 0x9e37_79b9_7f4a_7c15u64;
    let mut heights = vec![];
    for j in 0..=ny {
        for i in 0..=nx {
            let (x, y) = (
                SIZE[0] * i as f64 / nx as f64,
                SIZE[1] * j as f64 / ny as f64,
            );
            heights.push(match kind {
                "waves" => {
                    let (sx, _) = metallic::sincos(x / 5.);
                    let (_, cy) = metallic::sincos(y / 6.);
                    6. + 2. * sx * cy
                }
                // A cap of radius 40 about the middle, so spirals climb evenly.
                "dome" => {
                    let d2 = (x - 15.).powi(2) + (y - 10.).powi(2);
                    (1600. - d2).sqrt() - 31.5
                }
                "level" => 6.,
                // Every vertex at a height of its own.
                "rough" => {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    5. + 1.5 * (state >> 11) as f64 / (1u64 << 53) as f64
                }
                other => panic!("no surface {other}"),
            });
        }
    }
    let at = |i: usize, j: usize| {
        [
            SIZE[0] * i as f64 / nx as f64,
            SIZE[1] * j as f64 / ny as f64,
            heights[j * (nx + 1) + i],
        ]
    };
    for j in 0..ny {
        for i in 0..nx {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            out.extend([[a, b, c], [a, c, d]]);
        }
    }
    out
}

struct Case {
    op: ParallelOperation,
    tool: ToolAssembly,
}
fn case(kind: &str, shape: CutterShape, stepover: f64, settings: Value) -> Case {
    let mut op = json!({
        "id": "finish", "tool": "mill", "floor_z_mm": 0., "stepover_mm": stepover,
        "surface": {
            "version": 1, "units": "mm", "triangles": facets(kind),
            "surface_error_mm": 0., "source": null
        },
        "clearance_z_mm": 14., "stock_to_leave_mm": 0., "path_error_mm": 0.005,
        "safety_margin_mm": 0.005, "entry_air_gap_mm": 0.5, "feed_mm_min": 600.,
        "plunge_mm_min": 150., "tolerance_mm": 1e-5, "spindle_rpm": 12000.,
        "work_offset": 1, "tool_number": 1, "length_register": 1, "coolant": "off"
    });
    for (key, value) in settings.as_object().unwrap() {
        op[key] = value.clone();
    }
    Case {
        op: serde_json::from_value(op).unwrap(),
        tool: ToolAssembly {
            id: "mill".into(),
            cutter: Mill {
                id: "end".into(),
                name: String::new(),
                shape,
                diameter_mm: 6.,
                cutting_length_mm: 20.,
                overall_length_mm: 60.,
                shank_diameter_mm: 6.,
                flutes: 2,
                center_cutting: true,
                material: String::new(),
                neck: None,
            },
            stickout_mm: 40.,
            gauge_length_mm: 80.,
            holders: vec![HolderSection {
                z_min_mm: 40.,
                z_max_mm: 80.,
                radius_min_mm: 10.,
                radius_max_mm: 10.,
            }],
        },
    }
}
/// Stock already below the part everywhere, so that every pattern may be
/// entered straight down: what is compared here does not depend on the stock.
fn low_stock() -> Stock {
    let mut snapshot = Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0.; 3],
        max_mm: [SIZE[0], SIZE[1], 12.],
        cell_size_mm: 1.,
        max_cells: 10_000,
    })
    .unwrap()
    .snapshot();
    for cell in &mut snapshot.cells {
        (cell.lower_mm, cell.upper_mm) = (1., 1.);
    }
    Stock::from_snapshot(snapshot).unwrap()
}
impl Case {
    fn plan(&self, stock: &Stock, workers: usize) -> ParallelPlan {
        let never = AtomicBool::new(false);
        let initial = [0., 0., 14.];
        let mut plan = ParallelPlan::prepare(
            self.op.clone(),
            &self.tool,
            stock.spec(),
            initial,
            1,
            &never,
        )
        .unwrap();
        plan.ahead = Ahead::with(workers);
        plan
    }
}
fn commit(stock: &mut Stock, tool: &ToolAssembly, motion: &Motion) {
    let never = AtomicBool::new(false);
    let delta = stock
        .preview_sweep(
            &tool.prepare().unwrap(),
            motion,
            1.,
            SweepOptions::default(),
            &never,
        )
        .unwrap();
    stock.apply_delta(&delta).unwrap();
}
struct Run {
    /// Every move as written: the text of a float is its bits.
    moves: Vec<String>,
    refusal: Option<String>,
    report: Value,
    work: Value,
    taken: usize,
    missed: usize,
}
fn split(plan: &ParallelPlan) -> (Value, Value) {
    let mut report = serde_json::to_value(plan.report()).unwrap();
    let work = report["work"].take();
    (report, work)
}
fn run(case: &Case, workers: usize, plainly: bool) -> Run {
    let never = AtomicBool::new(false);
    let mut stock = low_stock();
    let mut plan = case.plan(&stock, workers);
    if plainly {
        plan.surface.answer_plainly();
    }
    let (mut moves, mut refusal) = (vec![], None);
    loop {
        match plan.next_motion_with_stock(&stock, &never) {
            Ok(Some(motion)) => {
                moves.push(serde_json::to_string(&motion).unwrap());
                commit(&mut stock, &case.tool, &motion);
            }
            Ok(None) => break,
            Err(e) => {
                refusal = Some(e);
                break;
            }
        }
    }
    let (report, work) = split(&plan);
    Run {
        moves,
        refusal,
        report,
        work,
        taken: plan.ahead.taken.iter().sum(),
        missed: plan.ahead.missed.iter().sum(),
    }
}

#[test]
fn a_plan_on_any_number_of_threads_is_the_plain_plan_bit_for_bit() {
    let ball = CutterShape::Ball;
    let bull = CutterShape::Bull {
        corner_radius_mm: 1.,
    };
    let spiral = json!({"kind": "spiral", "center_mm": [15., 10.]});
    let radial = json!({"kind": "radial", "center_mm": [15., 10.], "angular_step_deg": 9.});
    // Each kind of pass, linked and not, over what makes a ball climb, fall,
    // roll and rest on two facets at once.
    let cases = [
        ("waves", &ball, 1.5, json!({})),
        ("waves", &ball, 1.5, json!({"link_within_mm": 0.})),
        ("waves", &ball, 1.5, json!({"one_way": true})),
        ("waves", &ball, 1.5, json!({"fit_arcs": true})),
        ("waves", &ball, 1.5, json!({"axis": "y", "reverse": true})),
        ("waves", &ball, 1.5, json!({"pass_angle_deg": 30.})),
        ("waves", &ball, 1.5, json!({"slope_to_deg": 20.})),
        ("waves", &ball, 1.5, json!({"axial_stock_to_leave_mm": 0.2})),
        ("steps", &ball, 1.5, json!({})),
        ("steps", &ball, 1.5, json!({"fit_arcs": true})),
        ("rough", &ball, 1.5, json!({})),
        (
            "rough",
            &ball,
            1.5,
            json!({"axis": "y", "link_within_mm": 0.}),
        ),
        ("dome", &ball, 1.5, json!({"pattern": spiral})),
        (
            "dome",
            &ball,
            1.5,
            json!({"pattern": spiral, "fit_arcs": true, "fit_helices": true}),
        ),
        (
            "waves",
            &ball,
            1.5,
            json!({"pattern": spiral, "fit_arcs": true}),
        ),
        ("dome", &ball, 0., json!({"pattern": radial})),
        ("waves", &CutterShape::Flat, 4., json!({})),
        ("waves", &bull, 4., json!({"link_within_mm": 0.})),
    ];
    for (i, (kind, shape, stepover, settings)) in cases.into_iter().enumerate() {
        let case = case(kind, shape.clone(), stepover, settings.clone());
        let plain = run(&case, 1, true);
        let alone = run(&case, 1, false);
        assert!(plain.moves.len() > 20, "case {i}: {:?}", plain.refusal);
        assert_eq!(alone.taken, 0);
        for workers in [1, 2, 3, 7] {
            let other = run(&case, workers, false);
            let what = format!("case {i} ({kind} {settings}) on {workers} threads");
            assert_eq!(other.refusal, plain.refusal, "{what}");
            assert_eq!(other.moves.len(), plain.moves.len(), "{what}");
            for (k, (a, b)) in other.moves.iter().zip(&plain.moves).enumerate() {
                assert_eq!(a, b, "{what}: move {k}");
            }
            assert_eq!(other.report, plain.report, "{what}");
            // What was looked at is counted by the step, whoever made it.
            assert_eq!(other.work, alone.work, "{what}");
            if workers > 1 {
                assert!(other.taken > 0, "{what}: nothing was worked out ahead");
            }
            // Rows end in corners, where every expectation comes right.
            if i < 3 && workers > 1 {
                assert!(
                    20 * other.missed < other.taken,
                    "{what}: {} steps missed, {} taken",
                    other.missed,
                    other.taken
                );
            }
        }
    }
}

/// Rings about the middle projected on the part: short passes, each chorded
/// twice.
fn rings(kind: &str, helices: bool) -> Case {
    let paths: Vec<Value> = (1..=16)
        .map(|k| {
            let r = 0.5 * k as f64;
            let ring = json!({
                "kind": "arc", "center_mm": [15., 10.], "sweep_rad": std::f64::consts::TAU
            });
            json!({"start_mm": [15. + r, 10.], "segments": [ring]})
        })
        .collect();
    let pattern = json!({"kind": "project", "paths": paths});
    let settings = json!({
        "pattern": pattern, "link_within_mm": 0., "fit_arcs": true, "fit_helices": helices
    });
    case(kind, CutterShape::Ball, 0., settings)
}
#[test]
fn passes_chorded_twice_are_chosen_ahead_as_they_are_in_turn() {
    // Only the finer chords planned, as on the level a ring is a few arcs; the
    // pass's own over the waves; both where helices are tried on the dome.
    for (kind, helices) in [("level", false), ("waves", false), ("dome", true)] {
        let case = rings(kind, helices);
        let plain = run(&case, 1, true);
        let alone = run(&case, 1, false);
        assert_eq!(plain.refusal, None, "{kind}");
        for workers in [1, 2, 5] {
            let other = run(&case, workers, false);
            assert_eq!(other.refusal, None, "{kind} on {workers} threads");
            assert_eq!(other.moves, plain.moves, "{kind} on {workers} threads");
            assert_eq!(other.report, plain.report, "{kind} on {workers} threads");
            assert_eq!(other.work, alone.work, "{kind} on {workers} threads");
        }
        // Workers have planned the passes after the first to their ends.
        let never = AtomicBool::new(false);
        let mut plan = case.plan(&low_stock(), 3);
        plan.setup_row(&never).unwrap();
        assert!(plan.planned.is_some(), "{kind}");
        assert!(!plan.ahead.passes.is_empty(), "{kind}");
        for (row, lifted, steps) in &plan.ahead.passes {
            assert!(lifted.planned.is_some() && steps.is_empty(), "{kind} {row}");
        }
        if kind == "level" {
            let fitted = plain.report["fitted_arcs"].as_u64().unwrap();
            assert!(fitted >= 16, "{fitted} arcs in 16 rings");
        }
    }
}

#[test]
fn a_refusal_in_the_middle_of_a_pass_comes_at_the_same_move_with_the_same_words() {
    // The end of the fifth row, beside the part, a millimetre under the
    // machining base: the pass is cut to there and refused, by the plan itself
    // and not by the worker that ran into it first.
    let case = case("waves", CutterShape::Ball, 1.5, json!({}));
    let mut refused = vec![];
    for workers in [1, 2, 5] {
        let never = AtomicBool::new(false);
        let mut stock = low_stock();
        let mut plan = case.plan(&stock, workers);
        let mut moves = vec![];
        let error = loop {
            match plan.next_motion_with_stock(&stock, &never) {
                Ok(Some(motion)) => {
                    if moves.is_empty() {
                        // On its way to the pass, which has been lifted.
                        assert!(plan.vertices.len() > 20);
                        plan.vertices[9][2] -= 1.;
                    }
                    moves.push(serde_json::to_string(&motion).unwrap());
                    commit(&mut stock, &case.tool, &motion);
                }
                Ok(None) => break None,
                Err(e) => break Some(e),
            }
        };
        refused.push((moves, error));
    }
    let (moves, error) = &refused[0];
    let error = error.as_ref().expect("a gouge cannot be proven clear");
    assert!(error.contains("cannot be proven within"), "{error}");
    assert!(moves.len() > 30, "{} moves", moves.len());
    assert_eq!(refused[1], refused[0]);
    assert_eq!(refused[2], refused[0]);
}

/// Says it is cancelled from the `n`th time it is asked on.
struct CancelAfter(Cell<usize>);
impl CancelSignal for CancelAfter {
    fn is_cancelled(&self) -> bool {
        let n = self.0.get();
        self.0.set(n.saturating_sub(1));
        n == 0
    }
}
#[test]
fn a_run_cancelled_in_the_middle_of_a_pass_goes_on_where_it_stood() {
    let case = case("waves", CutterShape::Ball, 1.5, json!({}));
    let expected = run(&case, 1, false);
    for workers in [1, 4] {
        let mut stock = low_stock();
        let mut plan = case.plan(&stock, workers);
        let (mut moves, mut cancelled) = (vec![], 0);
        loop {
            // Before anything, before and after a step worked out ahead is
            // found, and while workers work on a window.
            let signal = CancelAfter(Cell::new(moves.len() % 6));
            let motion = match plan.next_motion_with_stock(&stock, &signal) {
                Ok(motion) => motion,
                Err(e) => {
                    assert!(e.contains("cancelled"), "{e}");
                    assert!(!e.contains("roughing"), "{e}");
                    cancelled += 1;
                    let never = AtomicBool::new(false);
                    plan.next_motion_with_stock(&stock, &never).unwrap()
                }
            };
            let Some(motion) = motion else { break };
            moves.push(serde_json::to_string(&motion).unwrap());
            commit(&mut stock, &case.tool, &motion);
        }
        assert_eq!(moves, expected.moves, "{workers} threads");
        assert_eq!(split(&plan).0, expected.report, "{workers} threads");
        assert!(
            cancelled > moves.len() / 3,
            "{cancelled} of {} moves",
            moves.len()
        );
    }
}

#[test]
fn workers_stop_when_the_run_is_cancelled() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let (entered, left) = (AtomicUsize::new(0), AtomicUsize::new(0));
    // Cancelled once a worker is in the middle of its part.
    let cancel = || entered.load(Ordering::SeqCst) > 0;
    let error = spread(12, 3, &cancel, |_, stop| {
        entered.fetch_add(1, Ordering::SeqCst);
        while !stop.is_cancelled() {
            std::thread::yield_now();
        }
        left.fetch_add(1, Ordering::SeqCst);
        Err::<(), _>("surface planning cancelled".into())
    })
    .unwrap_err();
    assert_eq!(error, "parallel planning cancelled");
    assert_eq!(entered.load(Ordering::SeqCst), left.load(Ordering::SeqCst));
}

#[test]
fn only_the_same_bits_are_the_same_state() {
    let state = CutState::at([1., 0., 3.], 4);
    assert!(state.is(&state.clone()));
    assert!(!state.is(&CutState::at([1., -0., 3.], 4)));
    assert!(!state.is(&CutState::at([1., 0., 3.], 5)));
    assert!(!state.is(&CutState::at([1., 0., 3.0000000000000004], 4)));
}

#[test]
fn a_long_pass_is_lifted_the_same_in_parts() {
    let never = AtomicBool::new(false);
    for settings in [json!({}), json!({"fit_arcs": true})] {
        let case = case("waves", CutterShape::Ball, 1.5, settings);
        let mut plan = case.plan(&low_stock(), 1);
        // 700 points to and fro over the part, in three parts.
        plan.passes = vec![
            (0..700)
                .map(|i| {
                    let (row, k) = (i / 50, i % 50);
                    let k = if row % 2 == 0 { k } else { 49 - k };
                    [k as f64 * 30. / 49., 1. + 1.3 * row as f64]
                })
                .collect(),
        ];
        let course = plan.course();
        let (pass, fine) = (&plan.passes[0], course.rules.leaves_room());
        let whole = course
            .lift_pass(pass, fine, &plan.flat_scratch, &never)
            .unwrap();
        let bits = |v: &[Vec3]| v.iter().map(|p| p.map(f64::to_bits)).collect::<Vec<_>>();
        for workers in [2, 5] {
            let parts = course.lift_together(pass, fine, workers, &never).unwrap();
            assert_eq!(bits(&parts.vertices), bits(&whole.vertices));
            assert_eq!(parts.air_start, whole.air_start);
            assert_eq!(parts.air_end, whole.air_end);
            assert_eq!(
                serde_json::to_value(parts.work).unwrap(),
                serde_json::to_value(whole.work).unwrap()
            );
        }
    }
}
