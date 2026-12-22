//! Bores a machinist makes, and the refusals that name what is wrong
//! (#493): a bore through the part, a bore just larger than the bar's
//! smallest, a tube whose hole is already larger than the part's bore, and
//! a boring bar put on an outside operation.
//!
//! Jobs are read from their wire form. Every check below works from the
//! drawing's numbers and the bar's declared geometry, not from the
//! planner's own checks.
use crate::{
    motion::{Curve, Event, Motion, MoveKind},
    turning::{
        ops::{TurnPlan, TurningJob, plan},
        stock::{TurnSide, TurnStockSection},
        tool::{Hand, Holder, Insert},
    },
};
use serde_json::{Value, json};
use std::sync::atomic::AtomicBool;

/// The bar's diameter and the distance from its axis to the insert's nose
/// centre (S16Q-style: 16 mm bar, 9 mm from its axis to the tip, nose
/// radius 0.4), and the nose radius.
const BAR: f64 = 16.;
const AXIS_TO_NOSE: f64 = 8.6;
const RN: f64 = 0.4;

/// An 80 degree rhombic outside insert on a 95 degree holder.
fn outside() -> Value {
    let insert = Insert::iso_turning(80., 95., 12., 0.8).unwrap();
    let holder = Holder::rectangle(&insert, 0.8, TurnSide::Outer, 20., 100., 0.).unwrap();
    json!({
        "tool": {
            "id": "cnmg", "insert": insert, "nose_radius_mm": 0.8, "side": TurnSide::Outer,
            "hand": Hand::Right, "holder": holder,
            "body": {
                "insert": {"insert_thickness_mm": 4.76, "insert_clearance_deg": 0.0, "rake_deg": 0.0,
                           "inclination_deg": 0.0, "edge_deg": 5.0},
                "holder_y_mm": [-10.0, 2.0], "bar_axis_y_mm": 0.0,
            },
        },
        "number": 1, "offset": 1,
    })
}

/// An 80 degree insert at 95 degrees on a round 16 mm boring bar whose axis
/// is `AXIS_TO_NOSE` from the nose centre (its smallest bore: Ø18).
fn bar() -> Value {
    let insert = Insert::iso_turning(80., 95., 9.7, RN).unwrap();
    let half = BAR / 2. / 2f64.sqrt();
    let (x0, x1) = (AXIS_TO_NOSE - half, AXIS_TO_NOSE + half);
    json!({
        "tool": {
            "id": "bar", "insert": insert, "nose_radius_mm": RN, "side": TurnSide::Inner,
            "hand": Hand::Right,
            "holder": {
                "outline": {"start_mm": [x0, 0.0], "segments": [
                    {"kind": "line", "to_mm": [x1, 0.0]}, {"kind": "line", "to_mm": [x1, 100.0]},
                    {"kind": "line", "to_mm": [x0, 100.0]}, {"kind": "line", "to_mm": [x0, 0.0]}]},
                "bar": {"diameter_mm": BAR, "axis_x_mm": AXIS_TO_NOSE, "z_mm": [0.0, 100.0]},
            },
            // A CCMT 09T304 (7 degrees clearance, at most 4.13 thick) on
            // the bar's seat of -10 degrees radial rake, 0 axial: orthogonal
            // rake 0.88 and inclination -9.96 degrees about the edge.
            "body": {
                "insert": {"insert_thickness_mm": 4.13, "insert_clearance_deg": 7.0,
                           "rake_deg": 0.8804470157979628, "inclination_deg": -9.962710787264069,
                           "edge_deg": 5.0},
                "holder_y_mm": [-half, half], "bar_axis_y_mm": 0.0,
            },
        },
        "number": 2, "offset": 2,
    })
}

/// A bushing Ø40 x 30 with a bore of `bore` ([radius, z, bulge] from the
/// front face), from a tube Ø42 with a hole of radius `hole`, its
/// operations `operations` (the tip programmed: for the bar, a nose radius
/// farther from the axis than its nose centre, and a nose radius deeper).
fn bushing(bore: &[[f64; 3]], hole: f64, operations: Value) -> TurningJob {
    serde_json::from_value(json!({
        "id": "bushing",
        "stock": {"version": 1, "units": "mm", "z_min_mm": -60.0, "z_max_mm": 1.0,
                  "outer_radius_mm": 21.0, "bore_radius_mm": hole, "cell_mm": 0.25, "max_cells": 10000},
        "part": {"points": [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, -30.0, 0.0]]},
        "bore": {"points": bore},
        "chuck_z_mm": -45.0,
        "tools": [outside(), bar()],
        "operations": operations,
        "initial_position_mm": [60.0, 30.0],
        "clearance_mm": 4.0,
        "tolerance_mm": 1e-3,
        "controlled_point": "tip",
    }))
    .unwrap()
}

fn face() -> Value {
    json!({"kind": "face", "id": "face", "tool": "cnmg", "z_mm": 0.0, "stepdown_mm": 1.0,
           "feed_mm_rev": 0.15, "rpm": 1200.0})
}
fn bore_rough(z_end: f64) -> Value {
    json!({"kind": "bore_rough", "id": "bore_rough", "tool": "bar", "z_end_mm": z_end,
           "depth_of_cut_mm": 1.5, "allowance_mm": 0.2, "feed_mm_rev": 0.12, "rpm": 1200.0})
}
fn bore_finish(z_end: f64) -> Value {
    json!({"kind": "bore_finish", "id": "bore_finish", "tool": "bar", "z_end_mm": z_end,
           "feed_mm_rev": 0.08, "rpm": 1500.0})
}

fn planned(job: &TurningJob) -> Result<TurnPlan, String> {
    plan(job, &AtomicBool::new(false))
}

fn motions<'a>(plan: &'a TurnPlan, operation: &str) -> Vec<&'a Motion> {
    plan.events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion } if motion.operation == operation => Some(motion),
            _ => None,
        })
        .collect()
}

/// A line's ends as (z, r) of the tip.
fn ends(motion: &Motion) -> [[f64; 2]; 2] {
    let Curve::Line { start, end } = motion.curve else {
        panic!("{motion:?}");
    };
    [[start[2], start[0]], [end[2], end[0]]]
}

#[test]
fn a_bore_through_the_part_is_bored_out_through_its_back_face() {
    // A Ø25 bore through the 30 mm bushing, opened from the tube's Ø18 hole,
    // bored and finished to the back face (z -30). It was refused: past the
    // bore's last point the part was taken as solid, as below a blind hole's
    // bottom ("the insert would cut 10.4930 mm into the part").
    let through = [[12.5, 0., 0.], [12.5, -30., 0.]];
    let job = bushing(
        &through,
        9.,
        json!([face(), bore_rough(-30.), bore_finish(-30.)]),
    );
    let plan = planned(&job).unwrap();
    // The finish runs along the wall out through the back face: the tip at
    // r 12.5 to z -30.4, the nose centre on the back face's plane (the
    // operation's z_end) and the nose a nose radius beyond it, into what is
    // parted off.
    let cuts: Vec<[[f64; 2]; 2]> = motions(&plan, "bore_finish")
        .into_iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(ends)
        .collect();
    let wall = cuts
        .iter()
        .find(|[a, b]| (a[1] - 12.5).abs() < 1e-9 && (b[1] - 12.5).abs() < 1e-9)
        .unwrap_or_else(|| panic!("{cuts:?}"));
    assert!((wall[1][0] + 30. + RN).abs() < 1e-9, "{wall:?}");
    // Every pass and the finish keep the tip within the bore's radius (no
    // gouge of the Ø25), along the whole part.
    for op in ["bore_rough", "bore_finish"] {
        for m in motions(&plan, op) {
            for p in ends(m) {
                if (-30. ..=0.).contains(&p[0]) {
                    assert!(p[1] <= 12.5 + 1e-9, "{op}: {p:?}");
                }
            }
        }
    }
    // The bore is cut to size the whole length: the stock's hole is r 12.5
    // in every cell of the part (the last cell takes the nose's corner).
    for (i, c) in plan.stock.cells().iter().enumerate() {
        let [z0, z1] = plan.stock.bin(i);
        if z0 >= -29.75 && z1 <= 0. {
            assert!((c.inner.upper_mm - 12.5).abs() < 1e-3, "{z0}: {c:?}");
        }
    }
    // The insert is behind its leading edge, which leans back 5 degrees, all
    // the way across the axis: nothing of it is in the r 9 wall in front of
    // the nose. (It was taken to reach the axis right at the nose's front,
    // and refused for that sheet.) On a seat with 15 degrees of positive rake
    // it truly is: its underside, 4.13 mm down, is turned 4.13 tan 15° =
    // 1.11 mm ahead about that edge, of which the 7 degrees of clearance take
    // back 0.51.
    let mut raked = job.clone();
    let body = raked.tools[1].tool.body.as_mut().unwrap();
    body.insert.as_mut().unwrap().rake_deg = 15.;
    let err = planned(&raked).err().unwrap();
    assert!(
        err.starts_with("bore_rough: the insert's body below its cutting face would rub the stock"),
        "{err}"
    );
    // A blind bore with its bottom 1 mm in front of the back face is solid
    // there: boring to the back face is still refused for reaching into
    // the part (the insert, or here the bar behind it, below its bottom).
    // Its stock is cored to that bottom only: a tube's hole through it
    // would lack the part's material behind the bottom, refused for that
    // before any move (#483).
    let blind = [[12.5, 0., 0.], [12.5, -29., 0.], [0., -29., 0.]];
    let tube = planned(&bushing(
        &blind,
        9.,
        json!([face(), bore_rough(-30.), bore_finish(-30.)]),
    ))
    .err()
    .unwrap();
    assert!(
        tube.starts_with("the part's bore ends on the axis at z -29"),
        "{tube}"
    );
    // Bored to size to that bottom, the finish to the back face is.
    let mut cored = bushing(&blind, 12.5, json!([face(), bore_finish(-30.)]));
    hole_in_front_of(&mut cored, 12.5, -29.);
    let err = planned(&cored).err().unwrap();
    assert!(
        err.starts_with("bore_")
            && (err.contains("into the part") || err.contains("would hit the part")),
        "{err}"
    );
}

#[test]
fn a_bore_just_larger_than_the_bars_smallest_is_finished_backing_off_into_the_room_it_has() {
    // A Ø19 bore through the bushing with the 16 mm bar (smallest bore Ø18,
    // so 1 mm of room across the bore when the insert is on the wall), the
    // setup's clearance 4 mm. The finish's exit backed off the wall by the
    // clearance and drove the bar's far side 2 mm into the opposite wall:
    // refused. It backs off to the middle of the room instead.
    let bore = [[9.5, 0., 0.], [9.5, -30., 0.]];
    let job = bushing(
        &bore,
        8.,
        json!([face(), bore_rough(-29.5), bore_finish(-29.5)]),
    );
    let plan = planned(&job).unwrap();
    let finish = motions(&plan, "bore_finish");
    let exit = finish
        .iter()
        .find(|m| m.kind == MoveKind::Retract)
        .unwrap_or_else(|| panic!("{finish:?}"));
    let [from, to] = ends(exit);
    // Off the wall (the tip at r 9.5) toward the axis at 45 degrees.
    assert!((from[1] - 9.5).abs() < 1e-9, "{from:?}");
    let off = from[1] - to[1];
    assert!(((to[0] - from[0]) - off).abs() < 1e-9, "{from:?} {to:?}");
    // Independently of the planner: at the exit's end and on the way out at
    // that radius, the bar's far side (its axis AXIS_TO_NOSE toward the axis
    // from the nose centre, its radius 8) and the insert's side (the nose)
    // both keep clear of the Ø19 wall, each by about half the room.
    // The bar's far side, across the axis from the insert: its axis
    // AXIS_TO_NOSE nearer the axis than the nose centre (r - RN), its far
    // side BAR / 2 beyond that (7.5 at the wall); the insert's side is the
    // tip.
    let far = BAR / 2. + AXIS_TO_NOSE - (to[1] - RN);
    let near = to[1];
    assert!(
        far < 9.5 - 0.3 && near < 9.5 - 0.3,
        "far {far}, near {near}, off {off}"
    );
    assert!(off > 0.3 && off < 4., "{off}");
    let out = finish
        .iter()
        .skip_while(|m| m.kind != MoveKind::Retract)
        .nth(1)
        .unwrap();
    let [a, b] = ends(out);
    assert!(
        out.kind == MoveKind::Rapid && a[1] == b[1] && b[0] > 0.,
        "{out:?}"
    );
    // The smaller back-off is reported (AGENTS.md rule 2): what was used,
    // the clearance asked and the room, in the report applications read.
    let report = |plan: &TurnPlan| {
        let report = plan.reports.iter().find(|r| r.id == "bore_finish").unwrap();
        serde_json::to_value(report).unwrap()
    };
    let entry = &report(&plan)["exit_back_off"];
    assert!(
        (entry["back_off_mm"].as_f64().unwrap() - off).abs() < 1e-9,
        "{entry}"
    );
    assert_eq!(entry["clearance_mm"].as_f64(), Some(4.), "{entry}");
    let room = entry["room_mm"].as_f64().unwrap();
    assert!((room - 2. * off).abs() < 1e-9 && room < 4., "{entry}");
    assert!(
        entry["reason"]
            .as_str()
            .unwrap()
            .contains("less than the clearance (4 mm)"),
        "{entry}"
    );
    // With room for the clearance (a Ø30 bore) the exit is unchanged: one
    // clearance (4 mm) off the wall.
    let wide = planned(&bushing(
        &[[15., 0., 0.], [15., -30., 0.]],
        8.,
        json!([face(), bore_rough(-29.5), bore_finish(-29.5)]),
    ))
    .unwrap();
    let exit = motions(&wide, "bore_finish")
        .into_iter()
        .find(|m| m.kind == MoveKind::Retract)
        .unwrap();
    let [from, to] = ends(exit);
    assert!((from[1] - to[1] - 4.).abs() < 1e-9, "{from:?} {to:?}");
    // and nothing is reported.
    assert!(report(&wide).get("exit_back_off").is_none());
}

#[test]
fn a_tube_whose_hole_is_larger_than_the_parts_bore_is_refused_by_name() {
    // A Ø28 hole in the tube for a Ø25 bore: material the part needs is not
    // there. It was refused at the finish's last move with words about the
    // insert's angles.
    let bore = [[12.5, 0., 0.], [12.5, -30., 0.]];
    let err = planned(&bushing(&bore, 14., json!([face(), bore_finish(-30.)])))
        .err()
        .unwrap();
    assert!(
        err.starts_with("the part's bore is radius 12.5 between z ")
            && err.contains("but the stock already has a hole of radius 14 there")
            && err.contains("bore_radius_mm"),
        "{err}"
    );
    // A hole as large as the bore, or smaller, is not refused for that.
    planned(&bushing(&bore, 12.5, json!([face(), bore_finish(-30.)]))).unwrap();
}

/// The bushing's stock with a hole of radius `back` behind `z` and of
/// radius `front` in front of it.
fn holes(job: &mut TurningJob, back: f64, front: f64, z: f64) {
    let s = &mut job.stock;
    // The sections carry the holes; every radius lies above the bar's.
    s.bore_radius_mm = 0.;
    s.sections = vec![
        TurnStockSection {
            z_mm: [s.z_min_mm, z],
            outer_mm: [21., 21.],
            inner_mm: [back, back],
        },
        TurnStockSection {
            z_mm: [z, s.z_max_mm],
            outer_mm: [21., 21.],
            inner_mm: [front, front],
        },
    ];
}

/// The bushing's stock with a hole of radius `hole` only from its back end
/// to `z`, solid in front of it: a hole bored from the part's other end.
fn back_hole(job: &mut TurningJob, hole: f64, z: f64) {
    holes(job, hole, 0., z);
}

/// The bushing's stock with a hole of radius `hole` only from its front
/// end to `z`, solid behind it: a cored blank.
fn hole_in_front_of(job: &mut TurningJob, hole: f64, z: f64) {
    holes(job, 0., hole, z);
}

#[test]
fn a_tube_under_a_part_solid_on_the_axis_is_refused_by_name() {
    // #483. No bore: the front face is solid across the axis, and a Ø10
    // hole through the tube lacks what the part needs there.
    let mut none = bushing(&[[12.5, 0., 0.], [12.5, -30., 0.]], 5., json!([face()]));
    none.bore = None;
    let err = planned(&none).err().unwrap();
    assert_eq!(
        err,
        "the part declares no bore, so it is solid across the axis behind its front face (z 0) out to radius 19.99975, but the stock already has a hole of radius 5 between z -0.25 and z 0: the part must lie within the stock; use stock without a hole there (bore_radius_mm), or declare the part's hole (TurningJob.bore)"
    );
    // From a bar it plans; and from stock whose hole is bored from the
    // other end, 1 mm behind the front face (a hole this setup cannot
    // declare: `back_bore`).
    none.stock.bore_radius_mm = 0.;
    planned(&none).unwrap();
    back_hole(&mut none, 5., -1.);
    planned(&none).unwrap();

    // A flat-bottomed Ø25 blind bore 20 deep: solid behind its bottom.
    let flat = [[12.5, 0., 0.], [12.5, -20., 0.], [0., -20., 0.]];
    let err = planned(&bushing(&flat, 5., json!([face()]))).err().unwrap();
    assert_eq!(
        err,
        "the part's bore ends on the axis at z -20 (a blind hole), so the part is solid behind it out to radius 19.99975, but the stock already has a hole of radius 5 between z -20.25 and z -20: the part must lie within the stock; use stock whose hole ends in front of z -20, or declare the part's bore as it is (TurningJob.bore; a hole through the part runs to its back face)"
    );
    // A hole from the other end behind a 1 mm web is the part's own.
    let mut web = bushing(&flat, 0., json!([face()]));
    back_hole(&mut web, 5., -21.);
    planned(&web).unwrap();
    // A hole of the tolerance or less is not certainly missing material.
    planned(&bushing(&flat, 1e-3, json!([face()]))).unwrap();

    // A drill point closes the bore on the axis: the tube's hole is wider
    // than the point near its tip (refused over the bore's length, #493).
    let point = [[12.5, 0., 0.], [12.5, -20., 0.], [0., -27.5, 0.]];
    let err = planned(&bushing(&point, 5., json!([face()])))
        .err()
        .unwrap();
    assert!(
        err.starts_with("the part's bore is radius ")
            && err.contains("but the stock already has a hole of radius 5 there"),
        "{err}"
    );

    // A bore that ends off the axis in front of the back face does not say
    // what lies behind its last point: not compared there.
    let open = [[12.5, 0., 0.], [12.5, -20., 0.]];
    planned(&bushing(&open, 5., json!([face()]))).unwrap();
    // A through bore: no part behind it.
    planned(&bushing(
        &[[12.5, 0., 0.], [12.5, -30., 0.]],
        5.,
        json!([face()]),
    ))
    .unwrap();
}

#[test]
fn a_boring_bar_on_an_outside_operation_is_refused_as_that() {
    let bore = [[12.5, 0., 0.], [12.5, -30., 0.]];
    for (kind, work) in [
        ("rough", "outside roughing"),
        ("finish", "outside finishing"),
        ("face", "facing"),
    ] {
        let mut op = json!({"kind": kind, "id": "op", "tool": "bar", "feed_mm_rev": 0.2,
                            "rpm": 1000.0});
        if kind == "rough" {
            op["depth_of_cut_mm"] = json!(1.0);
            op["allowance_mm"] = json!(0.2);
        }
        if kind == "face" {
            op["z_mm"] = json!(0.0);
            op["stepdown_mm"] = json!(1.0);
        }
        let err = planned(&bushing(&bore, 9., json!([op]))).err().unwrap();
        assert_eq!(
            err,
            format!(
                "op: {work} needs an outside tool (side outer), and \"bar\" is a boring tool (side inner) that cuts only inside a bore; choose an outside tool for it, or bore with TurnBoreRough / TurnBoreFinish"
            )
        );
    }
}

#[test]
fn a_step_smaller_than_the_bar_fits_is_refused_as_that() {
    // #519: a Ø20 bore 15 deep, then a Ø12 step to z -30, in a tube with a
    // Ø10 hole, roughed with the 16 mm bar: it fits no bore under Ø17 (its
    // section with the nose on the wall: (8.6 + 0.4 + 8) / 2 = 8.5).
    let bore = [
        [10., 0., 0.],
        [10., -15., 0.],
        [6., -15., 0.],
        [6., -30., 0.],
    ];
    let err = planned(&bushing(&bore, 5., json!([face(), bore_rough(-30.)])))
        .err()
        .unwrap();
    assert!(
        err.contains(
            "smaller than the boring bar fits: the Ø16 bar needs a bore of at least Ø17.000"
        ) && err.contains(
            "Bore that diameter with a smaller bar, or end this operation in front of it (z_end_mm)"
        ),
        "{err}"
    );
}
