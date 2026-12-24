//! Operations deeper than the flutes (#727): `Pocket`, `Contour`,
//! `TrochoidalSlot`, `Bore`, and `Facing` and `Trace` with them, 24 mm deep
//! in levels of 8 mm under flutes of 10.
//!
//! Every move is judged by `Columns`, which knows nothing of the planner, the
//! stock model or the committed sweeps: heights at points 0.5 mm apart, cut
//! by the tool posed every quarter of a millimetre along each move. At every
//! pose nothing may stand higher over the tip than the flutes reach within the
//! cutter, nor under any part over them, and what is left at the end is
//! compared with the shape asked for.
use camlib::{
    motion::{CompensationSide, Curve, Event, Motion, MoveKind, Plane, Vec3},
    operation::OperationPlan,
    planar::{Boundary, Component, PlanarRegion},
    pocket::Operation,
    reach::{ReachLimit, ReachRefusal},
    stock::{Stock, StockSpec, SweepOptions},
    tool::{Cutter, CutterShape, HolderSection, Neck, ToolAssembly},
};
use serde_json::{Value, json};
use std::f64::consts::{FRAC_PI_2, PI};

const NEVER: fn() -> bool = || false;
const TOP: f64 = 26.;
const FLOOR: f64 = 2.;
const LOW: [f64; 2] = [-40., -25.];
const HIGH: [f64; 2] = [40., 25.];
const START: Vec3 = [-60., -40., 40.];
/// The cutter's radius and its flutes.
const R: f64 = 4.;
const FLUTES: f64 = 10.;
/// How near a wall the raster is asked what stands there: more than the
/// paths' own margins (0.005 mm), less than anything that matters.
const NEAR: f64 = 0.02;

/// An 8 mm end mill in a holder of radius 12 from `stickout` above the tip,
/// its shank as wide as the cutter, or (`slimmer`) a neck that much slimmer a
/// side for 22 mm over the flutes.
fn mill(flutes: f64, slimmer: Option<f64>, stickout: f64) -> ToolAssembly {
    ToolAssembly {
        id: "d8".into(),
        cutter: Cutter {
            id: "e8".into(),
            name: "e8".into(),
            shape: CutterShape::Flat,
            diameter_mm: 2. * R,
            cutting_length_mm: flutes,
            overall_length_mm: 80.,
            shank_diameter_mm: 2. * R,
            flutes: 3,
            center_cutting: true,
            material: "carbide".into(),
            neck: slimmer.map(|s| Neck {
                diameter_mm: 2. * (R - s),
                length_mm: 22.,
            }),
        },
        stickout_mm: stickout,
        gauge_length_mm: stickout + 40.,
        holders: vec![HolderSection {
            z_min_mm: stickout,
            z_max_mm: stickout + 40.,
            radius_min_mm: 12.,
            radius_max_mm: 12.,
        }],
    }
}
/// The two tools of the issue: a shank as wide as the cutter, and a neck.
fn mills() -> [(&'static str, ToolAssembly); 2] {
    [
        ("shank", mill(FLUTES, None, 34.)),
        ("neck", mill(FLUTES, Some(0.25), 34.)),
    ]
}
/// The same two with another cutting end.
fn ended(shape: CutterShape) -> [(&'static str, ToolAssembly); 2] {
    mills().map(|(part, mut tool)| {
        tool.cutter.shape = shape.clone();
        (part, tool)
    })
}
fn spec() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [LOW[0], LOW[1], 0.],
        max_mm: [HIGH[0], HIGH[1], TOP],
        cell_size_mm: 1.,
        max_cells: 1 << 22,
    }
}

type Box2 = [f64; 4];
fn corners([x0, y0, x1, y1]: Box2) -> Vec<[f64; 3]> {
    vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]]
}
fn region(outer: Vec<[f64; 3]>, holes: &[Box2]) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "region".into(),
        boundary_error_mm: 0.,
        source: Value::Null,
        components: vec![Component {
            outer: Boundary { vertices: outer },
            holes: holes
                .iter()
                .map(|h| Boundary {
                    vertices: corners(*h),
                })
                .collect(),
        }],
    }
}
/// How far `p` is outside the rectangle (negative: inside, to its side).
fn outside([x0, y0, x1, y1]: Box2, p: [f64; 2]) -> f64 {
    let (dx, dy) = ((x0 - p[0]).max(p[0] - x1), (y0 - p[1]).max(p[1] - y1));
    if dx > 0. && dy > 0. {
        dx.hypot(dy)
    } else {
        dx.max(dy)
    }
}
/// Whether a cutter inside the rectangle reaches `p`, `NEAR` off its walls:
/// not in the corners' roundings.
fn opened([x0, y0, x1, y1]: Box2, p: [f64; 2]) -> bool {
    outside([x0, y0, x1, y1], p) < -NEAR && {
        let dx = (x0 + R - p[0]).max(p[0] - (x1 - R)).max(0.);
        let dy = (y0 + R - p[1]).max(p[1] - (y1 - R)).max(0.);
        dx.hypot(dy) < R - NEAR
    }
}

/// The parts over the flutes, and the flutes, as (height over the tip,
/// radius), read off the assembly itself.
fn over_the_flutes(t: &ToolAssembly) -> Vec<(f64, f64)> {
    let c = &t.cutter;
    let mut parts = vec![(c.cutting_length_mm, c.diameter_mm / 2.)];
    let mut end = c.cutting_length_mm;
    if let Some(neck) = &c.neck {
        parts.push((end, neck.diameter_mm / 2.));
        end += neck.length_mm;
    }
    parts.push((end, c.shank_diameter_mm / 2.));
    for h in &t.holders {
        parts.push((h.z_min_mm, h.radius_min_mm.max(h.radius_max_mm)));
    }
    parts
}
fn poses(curve: &Curve) -> Vec<Vec3> {
    let (a, b) = (curve.start(), curve.end());
    let (length, at): (f64, Box<dyn Fn(f64) -> Vec3>) = match *curve {
        Curve::Line { .. } => (
            (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]),
            Box::new(move |t| std::array::from_fn(|k| a[k] + t * (b[k] - a[k]))),
        ),
        Curve::Arc {
            center,
            sweep_rad,
            plane,
            ..
        }
        | Curve::Helix {
            center,
            sweep_rad,
            plane,
            ..
        } => {
            // About +Z, +Y or +X, from the first axis named to the second.
            let [i, j, k] = match plane {
                Plane::Xy => [0, 1, 2],
                Plane::Xz => [2, 0, 1],
                Plane::Yz => [1, 2, 0],
            };
            let u = [a[i] - center[i], a[j] - center[j]];
            (
                (u[0].hypot(u[1]) * sweep_rad).abs(),
                Box::new(move |t| {
                    let (s, c) = (sweep_rad * t).sin_cos();
                    let mut p = [0.; 3];
                    p[i] = center[i] + c * u[0] - s * u[1];
                    p[j] = center[j] + s * u[0] + c * u[1];
                    p[k] = a[k] + t * (b[k] - a[k]);
                    p
                }),
            )
        }
    };
    let n = (length / 0.25).ceil().max(1.) as usize;
    (0..=n).map(|i| at(i as f64 / n as f64)).collect()
}

/// How high over its tip the cutter's end is `d` from its axis, written out
/// from its drawing.
fn end_height(shape: &CutterShape, d: f64) -> f64 {
    let round = |c: f64| {
        let out = (d - (R - c)).max(0.);
        c - (c * c - out * out).max(0.).sqrt()
    };
    match *shape {
        CutterShape::Flat => 0.,
        CutterShape::Ball => round(R),
        CutterShape::Bull { corner_radius_mm } => round(corner_radius_mm),
        CutterShape::Chamfer {
            included_angle_rad,
            tip_diameter_mm,
        } => (d - tip_diameter_mm / 2.).max(0.) / (included_angle_rad / 2.).tan(),
        _ => unreachable!(),
    }
}

struct Columns {
    parts: Vec<(f64, f64)>,
    shape: CutterShape,
    n: [usize; 2],
    heights: Vec<f64>,
}
impl Columns {
    const STEP: f64 = 0.5;
    /// Between two poses a quarter of a millimetre apart the cutter leaves a
    /// cusp of 0.002 mm: parts are asked that much and more inside their edge.
    const EDGE: f64 = 0.01;
    fn new(tool: &ToolAssembly) -> Self {
        let n = [0, 1].map(|k| ((HIGH[k] - LOW[k]) / Self::STEP).round() as usize + 1);
        Self {
            parts: over_the_flutes(tool),
            shape: tool.cutter.shape.clone(),
            n,
            heights: vec![TOP; n[0] * n[1]],
        }
    }
    fn point(&self, i: usize) -> [f64; 2] {
        [
            LOW[0] + (i % self.n[0]) as f64 * Self::STEP,
            LOW[1] + (i / self.n[0]) as f64 * Self::STEP,
        ]
    }
    fn follow(&mut self, m: &Motion) -> Result<(), String> {
        for tip in poses(&m.curve) {
            // A part that stands over the stock's top meets nothing.
            let reach = self
                .parts
                .iter()
                .filter(|(bottom, _)| tip[2] + bottom < TOP)
                .map(|p| p.1)
                .fold(R, f64::max);
            let range = |k: usize| {
                let lo = ((tip[k] - reach - LOW[k]) / Self::STEP).ceil().max(0.) as usize;
                let hi = ((tip[k] + reach - LOW[k]) / Self::STEP).floor();
                lo..if hi < 0. {
                    0
                } else {
                    (hi as usize + 1).min(self.n[k])
                }
            };
            for y in range(1) {
                for x in range(0) {
                    let i = y * self.n[0] + x;
                    let p = self.point(i);
                    let d = (p[0] - tip[0]).hypot(p[1] - tip[1]);
                    let over = self.heights[i] - tip[2];
                    let end = if d <= R { end_height(&self.shape, d) } else { 0. };
                    if m.kind == MoveKind::Rapid && d < R - Self::EDGE && over > end + 1e-6 {
                        return Err(format!("a rapid cuts at {p:?}, tip {tip:?}: {m:?}"));
                    }
                    for &(bottom, radius) in &self.parts {
                        if d < radius - Self::EDGE && over > bottom + 1e-6 {
                            return Err(format!(
                                "material {over} mm over the tip at {p:?} under the part {bottom} mm over it (radius {radius}), tip {tip:?}: {m:?}"
                            ));
                        }
                    }
                    if m.kind != MoveKind::Rapid && d <= R {
                        self.heights[i] = self.heights[i].min(tip[2] + end);
                    }
                }
            }
        }
        Ok(())
    }
    /// Every point `cut` names is down to the floor, and none `kept` names
    /// was touched. At least `least` points were cut out.
    fn is(&self, name: &str, cut: impl Fn([f64; 2]) -> bool, kept: impl Fn([f64; 2]) -> bool, least: usize) {
        let mut found = 0;
        for (i, &h) in self.heights.iter().enumerate() {
            let p = self.point(i);
            assert!(h >= FLOOR - 1e-9, "{name}: below the floor at {p:?}: {h}");
            if cut(p) {
                assert!(h <= FLOOR + 1e-6, "{name}: left standing at {p:?}: {h}");
                found += 1;
            }
            if kept(p) {
                assert_eq!(h, TOP, "{name}: cut into at {p:?}");
            }
        }
        assert!(found >= least, "{name}: only {found} points to cut");
    }
}

struct Run {
    moves: Vec<Motion>,
    /// What the control is told between moves, and before which one.
    events: Vec<(usize, Event)>,
    columns: Columns,
    report: Value,
}
/// The operation planned on `stock` and run to its end, every move followed
/// by the columns and committed; or its refusal, with the moves before it.
fn run_on(stock: &mut Stock, op: Value, tool: &ToolAssembly) -> Result<Run, (String, Vec<Motion>)> {
    follow(stock, op, tool, Columns::new(tool))
}
fn follow(
    stock: &mut Stock,
    op: Value,
    tool: &ToolAssembly,
    mut columns: Columns,
) -> Result<Run, (String, Vec<Motion>)> {
    let op: Operation = serde_json::from_value(op).unwrap();
    let prepared = tool.prepare().unwrap();
    let mut moves: Vec<Motion> = vec![];
    let mut events = vec![];
    let mut plan = OperationPlan::prepare_with_stock(op, tool, stock, START, 1, &NEVER)
        .map_err(|e| (e, vec![]))?;
    loop {
        let m = match plan.next_motion_with_stock(stock, &NEVER) {
            Ok(Some(m)) => m,
            Ok(None) => break,
            Err(e) => {
                // The move refused stays refused: nothing after it comes out
                // in its place.
                let again = plan.next_motion_with_stock(stock, &NEVER).err();
                assert_eq!(again.as_ref(), Some(&e));
                return Err((e, moves));
            }
        };
        assert_eq!(m.curve.start(), moves.last().map_or(START, |m| m.curve.end()));
        columns.follow(&m).unwrap_or_else(|e| panic!("{e}"));
        let delta = stock
            .preview_sweep(&prepared, &m, 1., SweepOptions::default(), &NEVER)
            .unwrap_or_else(|e| panic!("{e}: {m:?}"));
        stock.apply_delta(&delta).unwrap();
        moves.push(m);
        events.extend(plan.take_events().into_iter().map(|e| (moves.len(), e)));
    }
    plan.finish_report(&NEVER).unwrap();
    let report = serde_json::to_value(plan.report()).unwrap();
    Ok(Run {
        moves,
        events,
        columns,
        report,
    })
}
fn run(op: Value, tool: &ToolAssembly) -> Result<Run, (String, Vec<Motion>)> {
    run_on(&mut Stock::new(spec()).unwrap(), op, tool)
}
fn done(name: &str, op: Value, tool: &ToolAssembly) -> Run {
    match run(op, tool) {
        Ok(run) => {
            assert!(run.report["reach_proof"].is_string(), "{name}: {}", run.report);
            // Three levels, each cut.
            for z in [18., 10., 2.] {
                assert!(
                    run.moves
                        .iter()
                        .any(|m| m.kind == MoveKind::Cut && m.curve.start()[2] == z),
                    "{name}: no cut at Z{z}"
                );
            }
            run
        }
        Err((why, moves)) => panic!("{name}: refused after {} moves: {why}", moves.len()),
    }
}
/// `changes` written over `base`.
fn with(mut base: Value, changes: Value) -> Value {
    for (key, value) in changes.as_object().unwrap() {
        base[key] = value.clone();
    }
    base
}
fn common(kind: &str) -> Value {
    json!({
        "kind": kind, "id": "deep", "tool": "d8", "stepdown_mm": 8., "clearance_z_mm": 36.,
        "feed_mm_min": 800., "tolerance_mm": 1e-5, "spindle_rpm": 3000., "work_offset": 1,
        "tool_number": 1, "length_register": 1, "coolant": "flood",
    })
}
fn pocket(region: &PlanarRegion) -> Value {
    with(
        common("pocket"),
        json!({
            "region": region, "top_z_mm": TOP, "floor_z_mm": FLOOR, "stepover_mm": 3.,
            "plunge_mm_min": 200., "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
        }),
    )
}
fn contour(region: &PlanarRegion, boundaries: &str) -> Value {
    with(
        common("contour"),
        json!({
            "region": region, "boundaries": boundaries, "floor_z_mm": FLOOR, "plunge_mm_min": 200.,
            "radial_allowance_mm": 0., "bottom_allowance_mm": 0., "boundary_tolerance_mm": 0.01,
            "reverse": false, "lead_in_mm": 0., "lead_out_mm": 0.,
        }),
    )
}
fn slot(path: Value) -> Value {
    with(
        common("trochoidal_slot"),
        json!({
            "path_mm": path, "width_mm": 12., "top_z_mm": TOP, "floor_z_mm": FLOOR,
            "entry_feed_mm_min": 200., "max_engagement_deg": 90., "boundary_tolerance_mm": 0.05,
            "clockwise": true, "entry": {"kind": "helix", "angle_rad": 3f64.to_radians()},
        }),
    )
}
fn bore(diameter: f64) -> Value {
    with(
        common("bore"),
        json!({
            "centers_mm": [[-20., 0.], [15., 5.]], "diameter_mm": diameter, "floor_z_mm": FLOOR,
            "radial_stepover_mm": null, "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
            "boundary_tolerance_mm": 0.01, "clockwise": false, "entry_feed_mm_min": 200.,
            "retract_feed_mm_min": 800.,
        }),
    )
}
const BLOCK: Box2 = [-30., -15., 30., 15.];
const PART: Box2 = [-20., -10., 20., 10.];
/// A plate with the hole `BLOCK` in it.
fn plate() -> PlanarRegion {
    region(corners([-38., -23., 38., 23.]), &[BLOCK])
}
fn straight() -> Value {
    json!([[-25., 0., 0.], [25., 0., 0.]])
}

#[test]
fn a_pocket_deeper_than_the_flutes_is_cut_out_in_levels() {
    let island = [-8., -4., 6., 4.];
    let arms: [Box2; 2] = [[-30., -20., 30., 0.], [-30., -20., -5., 20.]];
    let l = vec![
        [-30., -20., 0.],
        [30., -20., 0.],
        [30., 0., 0.],
        [-5., 0., 0.],
        [-5., 20., 0.],
        [-30., 20., 0.],
    ];
    type Said = Box<dyn Fn([f64; 2]) -> bool>;
    let round = |p: [f64; 2]| p[0].hypot(p[1]);
    let shapes: [(&str, PlanarRegion, Said, Said); 4] = [
        (
            "rectangle",
            region(corners(BLOCK), &[]),
            Box::new(|p| opened(BLOCK, p)),
            Box::new(|p| outside(BLOCK, p) > NEAR),
        ),
        (
            "L",
            region(l, &[]),
            Box::new(move |p| arms.iter().any(|a| opened(*a, p))),
            Box::new(move |p| arms.iter().all(|a| outside(*a, p) > NEAR)),
        ),
        (
            "circle",
            PlanarRegion::circle("round", [0., 0.], 15.).unwrap(),
            Box::new(move |p| round(p) < 15. - NEAR),
            Box::new(move |p| round(p) > 15. + NEAR),
        ),
        (
            "island",
            region(corners(BLOCK), &[island]),
            Box::new(move |p| opened(BLOCK, p) && outside(island, p) > NEAR),
            Box::new(move |p| outside(BLOCK, p) > NEAR || outside(island, p) < -NEAR),
        ),
    ];
    let entries = [
        ("plunge", json!({})),
        (
            "helix",
            json!({"entry": {"kind": "helix", "angle_rad": 3f64.to_radians()}}),
        ),
        (
            "ramp",
            json!({"entry": {"kind": "ramp", "angle_rad": 5f64.to_radians(), "min_length_mm": 5.}}),
        ),
    ];
    for (shape, region, cut, kept) in &shapes {
        for (entry, changes) in &entries {
            for (part, tool) in mills() {
                let name = format!("{shape}, {entry}, {part}");
                let run = done(&name, with(pocket(region), changes.clone()), &tool);
                run.columns.is(&name, cut, kept, 1500);
            }
        }
    }
    // The rows area by area, passes along the walls, a cap on stay-down links
    // and an area kept out of.
    let clamp = region(corners([-3., 6., 3., 30.]), &[]);
    for (option, changes) in [
        ("rows by area", json!({"rows_by_area": true})),
        (
            "wall passes",
            json!({"wall_passes": {"count": 3, "stepover_mm": 0.5}}),
        ),
        ("no stay down", json!({"max_stay_down_mm": 0.})),
        (
            "avoid area",
            json!({"limits": {"avoid": [{"region": clamp, "top_z_mm": 30.}]}}),
        ),
    ] {
        for (part, tool) in mills() {
            let name = format!("{option}, {part}");
            let (_, region, cut, kept) = &shapes[3];
            let changes = with(
                changes.clone(),
                json!({"entry": {"kind": "helix", "angle_rad": 3f64.to_radians()}}),
            );
            let run = done(&name, with(pocket(region), changes), &tool);
            if option == "avoid area" {
                run.columns.is(&name, |_| false, kept, 0);
                run.columns
                    .is(&name, |_| false, |p| outside([-3., 6., 3., 30.], p) < -NEAR, 0);
            } else {
                run.columns.is(&name, cut, kept, 1500);
            }
        }
    }
}

#[test]
fn a_deep_pocket_enters_every_level_through_what_the_one_above_cut() {
    // The way down to a level is through air to the floor of the level
    // above: its helix takes one stepdown, not the pocket's depth again.
    let tool = mill(FLUTES, None, 34.);
    let op = with(
        pocket(&region(corners(BLOCK), &[])),
        json!({"entry": {"kind": "helix", "angle_rad": 3f64.to_radians()}}),
    );
    let run = done("helix", op, &tool);
    let mut tops = vec![];
    for pair in run.moves.windows(2) {
        if let (false, Curve::Helix { start, .. }) = (
            matches!(pair[0].curve, Curve::Helix { .. }),
            &pair[1].curve,
        ) {
            tops.push(start[2]);
        }
    }
    assert_eq!(tops.len(), 3, "{tops:?}");
    for (top, level) in tops.iter().zip([26., 18., 10.]) {
        assert!((top - level).abs() < 0.02, "{tops:?}");
    }
}

#[test]
fn a_rest_pocket_deeper_than_the_flutes_takes_the_corners_in_levels() {
    // A 16 mm cutter with long flutes takes the pocket out; the 8 mm one its
    // corners, in levels.
    let mut big = mill(30., None, 34.);
    big.id = "d16".into();
    big.cutter.diameter_mm = 16.;
    big.cutter.shank_diameter_mm = 16.;
    let shape = region(corners(BLOCK), &[]);
    for (part, tool) in mills() {
        let mut stock = Stock::new(spec()).unwrap();
        let mut first = OperationPlan::prepare_with_stock(
            serde_json::from_value(with(
                pocket(&shape),
                json!({"tool": "d16", "id": "first", "stepdown_mm": 12., "stepover_mm": 6.}),
            ))
            .unwrap(),
            &big,
            &stock,
            START,
            1,
            &NEVER,
        )
        .unwrap();
        let prepared = big.prepare().unwrap();
        // Of the big cutter the columns take only its cut, 8 mm round it.
        let mut columns = Columns::new(&tool);
        while let Some(m) = first.next_motion_with_stock(&stock, &NEVER).unwrap() {
            if m.kind != MoveKind::Rapid {
                for tip in poses(&m.curve) {
                    for i in 0..columns.heights.len() {
                        let p = columns.point(i);
                        if (p[0] - tip[0]).hypot(p[1] - tip[1]) <= 8. {
                            columns.heights[i] = columns.heights[i].min(tip[2]);
                        }
                    }
                }
            }
            let delta = stock
                .preview_sweep(&prepared, &m, 1., SweepOptions::default(), &NEVER)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        let rest = with(pocket(&shape), json!({"rest_tolerance_mm": 0.01}));
        let run = follow(&mut stock, rest, &tool, columns)
            .unwrap_or_else(|(why, moves)| panic!("{part}: after {} moves: {why}", moves.len()));
        assert!(run.report["reach_proof"].is_string());
        run.columns.is(
            part,
            |p| opened(BLOCK, p),
            |p| outside(BLOCK, p) > NEAR,
            6000,
        );
    }
}

#[test]
fn contours_deeper_than_the_flutes_are_cut_in_levels() {
    let outer = region(corners(PART), &[]);
    let arc = json!({"radius_mm": 3., "sweep_deg": 90.});
    let tabs = |shape: &str| json!({"tabs": {"width_mm": 4., "height_mm": 3., "count": 4, "shape": shape}});
    let ramp = json!({"entry": {"kind": "ramp", "angle_rad": 5f64.to_radians()}});
    let straight = json!({"lead_in_mm": 5., "lead_out_mm": 5.});
    let arcs = json!({"lead_in_mm": 1., "lead_out_mm": 1., "lead_in_arc": arc, "lead_out_arc": arc});
    for (option, changes) in [
        ("no leads", json!({})),
        ("straight leads", straight.clone()),
        ("arc leads", arcs.clone()),
        ("tabs", with(arcs.clone(), tabs("triangle"))),
        ("square tabs", with(arcs.clone(), tabs("rectangle"))),
        (
            "wall passes",
            json!({"wall_passes": {"count": 2, "stepover_mm": 1.}}),
        ),
        ("wear", with(arcs.clone(), json!({"compensation": "wear"}))),
        ("ramp", ramp.clone()),
        ("ramp, arc leads", with(arcs.clone(), ramp.clone())),
        ("ramp, straight leads", with(straight.clone(), ramp.clone())),
        (
            "ramp, arc leads, wear",
            with(with(arcs.clone(), ramp.clone()), json!({"compensation": "wear"})),
        ),
        (
            "ramp, straight leads, wear",
            with(with(straight, ramp), json!({"compensation": "wear"})),
        ),
    ] {
        for (part, tool) in mills() {
            let tabbed = option.contains("tabs");
            // Round the outside of a part in solid stock.
            let name = format!("outside, {option}, {part}");
            let run = done(&name, with(contour(&outer, "outer"), changes.clone()), &tool);
            let band = |p: [f64; 2]| (NEAR..2. * R - NEAR).contains(&outside(PART, p));
            run.columns
                .is(&name, |p| band(p) && !tabbed, |p| outside(PART, p) < -NEAR, 0);
            if tabbed {
                holds_tabs(&name, &run.columns, band, 3.);
            }
            if option.starts_with("ramp") {
                comes_down_on_the_slope(&name, &run.moves);
            }
            if option.contains("wear") {
                turns_compensation_on_for_each_level(&name, &run);
            }
            // Straight leads leave a rectangular hole's wall into the next.
            if option.contains("straight") {
                continue;
            }
            // Round the wall of a hole, the core standing.
            let name = format!("inside, {option}, {part}");
            let run = done(&name, with(contour(&plate(), "holes"), changes.clone()), &tool);
            let band = |p: [f64; 2]| {
                opened(BLOCK, p) && outside(BLOCK, p) > -(2. * R - NEAR)
            };
            run.columns
                .is(&name, |p| band(p) && !tabbed, |p| outside(BLOCK, p) > NEAR, 0);
            if tabbed {
                holds_tabs(&name, &run.columns, band, 3.);
            }
        }
    }
}
/// The band is cut to the floor but for the tabs, `high` over it, and those
/// stand to their whole height.
fn holds_tabs(name: &str, columns: &Columns, band: impl Fn([f64; 2]) -> bool, high: f64) {
    let (mut floor, mut tab, mut top) = (0, 0, 0f64);
    for (i, &h) in columns.heights.iter().enumerate() {
        let p = columns.point(i);
        if band(p) {
            assert!(h <= FLOOR + high + 1e-6, "{name}: left standing at {p:?}: {h}");
            floor += usize::from(h <= FLOOR + 1e-6);
            tab += usize::from(h > FLOOR + 1.);
            top = top.max(h);
        }
    }
    assert!((top - FLOOR - high).abs() < 1e-6, "{name}: the tabs reach {top}");
    assert!(tab > 50, "{name}: {tab} on tabs");
    // (The flanks of four tabs 9 mm high and more run into each other.)
    assert!(floor > 1500 || high > 3., "{name}: {floor} at the floor");
}
/// No feed move straight down below the stock's top.
fn comes_down_on_the_slope(name: &str, moves: &[Motion]) {
    for m in moves {
        let (a, b) = (m.curve.start(), m.curve.end());
        assert!(
            m.kind == MoveKind::Rapid || a[..2] != b[..2] || b[2] >= a[2] || b[2] >= TOP,
            "{name}: {m:?}"
        );
    }
}

/// The direction a move leaves in, and the one it arrives in.
fn headings(m: &Motion) -> [Vec3; 2] {
    let at = poses(&m.curve);
    let to = |a: Vec3, b: Vec3| -> Vec3 {
        let d: Vec3 = std::array::from_fn(|k| b[k] - a[k]);
        let l = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        d.map(|v| v / l)
    };
    [to(at[0], at[1]), to(at[at.len() - 2], at[at.len() - 1])]
}
/// Compensation goes on and off once at each of the three levels, over a level
/// straight move of its own; between, every move travels in the plane and none
/// turns back the way the one before it came.
fn turns_compensation_on_for_each_level(name: &str, run: &Run) {
    let switches: Vec<(usize, bool)> = run
        .events
        .iter()
        .filter_map(|(at, e)| match e {
            Event::CutterCompensation { side, .. } => Some((*at, *side != CompensationSide::Off)),
            _ => None,
        })
        .collect();
    assert_eq!(switches.len(), 6, "{name}: {switches:?}");
    for pair in switches.chunks(2) {
        let [(on, true), (off, false)] = *pair else {
            panic!("{name}: {switches:?}")
        };
        for switch in [on, off] {
            let m = &run.moves[switch];
            assert!(
                matches!(m.curve, Curve::Line { start, end } if start[2] == end[2]),
                "{name}: {m:?}"
            );
        }
        for pair in run.moves[on..=off].windows(2) {
            for m in pair {
                let (a, b) = (m.curve.start(), m.curve.end());
                assert!(
                    (a[0] - b[0]).hypot(a[1] - b[1]) > 0. || !matches!(m.curve, Curve::Line { .. }),
                    "{name}: {m:?}"
                );
            }
            let (a, b) = (headings(&pair[0])[1], headings(&pair[1])[0]);
            let cos: f64 = (0..3).map(|k| a[k] * b[k]).sum();
            assert!(cos > -0.9, "{name}: back from {:?} to {:?}", pair[0], pair[1]);
        }
    }
}

#[test]
fn tabs_of_any_height_are_cut_round_in_levels_up_to_the_flutes() {
    // The flanks of tall tabs run from one to the next, over straights and
    // round corners, and a level's piece of a corner's arc is none the level
    // above cut whole.
    let arc = json!({"radius_mm": 3., "sweep_deg": 90.});
    let arcs = json!({"lead_in_mm": 1., "lead_out_mm": 1., "lead_in_arc": arc, "lead_out_arc": arc});
    let outer = region(corners(PART), &[]);
    let outside_band = |p: [f64; 2]| (NEAR..2. * R - NEAR).contains(&outside(PART, p));
    let inside_band = |p: [f64; 2]| opened(BLOCK, p) && outside(BLOCK, p) > -(2. * R - NEAR);
    for (part, tool) in mills() {
        for high in [3., 6., 9., 12.] {
            for step in [5., 8., 10.] {
                for shape in ["triangle", "rectangle"] {
                    let name = format!("{shape} {high} high, levels of {step}, {part}");
                    let changes = with(
                        arcs.clone(),
                        json!({"stepdown_mm": step,
                            "tabs": {"width_mm": 4., "height_mm": high, "count": 4, "shape": shape}}),
                    );
                    let op = with(contour(&outer, "outer"), changes.clone());
                    let round = whole(&format!("outside, {name}"), op, &tool);
                    holds_tabs(&name, &round.columns, outside_band, high);
                    round
                        .columns
                        .is(&name, |_| false, |p| outside(PART, p) < -NEAR, 0);
                    let op = with(contour(&plate(), "holes"), changes);
                    let hole = whole(&format!("inside, {name}"), op, &tool);
                    holds_tabs(&name, &hole.columns, inside_band, high);
                }
            }
        }
        // One in the middle of a corner's arc. (Not of the one the loop starts
        // beside: there the tool goes in and out.)
        for shape in ["triangle", "rectangle"] {
            for (high, step) in [(9., 5.), (12., 10.)] {
                let mut cut = 0;
                for at in &corners(PART) {
                    let name = format!("{shape} {high} high at {at:?}, levels of {step}, {part}");
                    let changes = with(
                        arcs.clone(),
                        json!({"stepdown_mm": step, "tabs": {"width_mm": 4., "height_mm": high,
                            "positions_mm": [[at[0], at[1]]], "position_tolerance_mm": 0.01,
                            "shape": shape}}),
                    );
                    match run(with(contour(&outer, "outer"), changes), &tool) {
                        Ok(run) => {
                            holds_tabs(&name, &run.columns, outside_band, high);
                            cut += 1;
                        }
                        Err((why, _)) => {
                            assert!(why.contains("from the loop start"), "{name}: {why}")
                        }
                    }
                }
                assert!(cut >= 3, "{part}, {shape}: tabs on {cut} corners");
            }
        }
    }
}
/// Run to its end, judged move by move, whatever its levels.
fn whole(name: &str, op: Value, tool: &ToolAssembly) -> Run {
    let run = run(op, tool)
        .unwrap_or_else(|(why, moves)| panic!("{name}: refused after {}: {why}", moves.len()));
    assert!(run.report["reach_proof"].is_string(), "{name}");
    run
}

#[test]
fn a_contour_lifted_over_an_avoid_area_stays_within_the_flutes() {
    for (part, tool) in mills() {
        let clamp = region(corners([-3., -17., 3., -12.]), &[]);
        let op = with(
            contour(&region(corners(PART), &[]), "outer"),
            json!({"limits": {"avoid": [{"region": clamp, "top_z_mm": 30.}]}}),
        );
        let run = done(part, op, &tool);
        run.columns.is(
            part,
            |p| (NEAR..2. * R - NEAR).contains(&outside(PART, p)) && outside([-3., -17., 3., -12.], p) > 2. * R,
            |p| outside(PART, p) < -NEAR || outside([-3., -17., 3., -12.], p) < -NEAR,
            1500,
        );
    }
}

#[test]
fn a_contour_where_nothing_stands_over_the_flutes_takes_levels_as_deep() {
    // Round the stock's own outline, and round the wall of a pocket cut out
    // before: levels as deep as the flutes are long.
    let levels = json!({"stepdown_mm": 10.});
    let whole = region(corners([LOW[0], LOW[1], HIGH[0], HIGH[1]]), &[]);
    for (part, tool) in mills() {
        let run = run(with(contour(&whole, "outer"), levels.clone()), &tool)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        run.columns.is(part, |_| false, |_| true, 0);
        assert!(run.moves.iter().any(|m| m.curve.end()[2] == FLOOR));

        let mut stock = Stock::new(spec()).unwrap();
        let first = run_on(&mut stock, pocket(&region(corners(BLOCK), &[])), &tool)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        let wall = with(contour(&plate(), "holes"), levels.clone());
        let second = follow(&mut stock, wall, &tool, first.columns)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        second
            .columns
            .is(part, |p| opened(BLOCK, p), |p| outside(BLOCK, p) > NEAR, 6000);
    }
}

#[test]
fn a_slot_deeper_than_the_flutes_is_cut_in_passes() {
    let bend = (PI / 8.).tan();
    // How far `p` is from the centreline.
    let line = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        let v = [b[0] - a[0], b[1] - a[1]];
        let t = ((p[0] - a[0]) * v[0] + (p[1] - a[1]) * v[1]) / (v[0] * v[0] + v[1] * v[1]);
        let t = t.clamp(0., 1.);
        (p[0] - a[0] - t * v[0]).hypot(p[1] - a[1] - t * v[1])
    };
    let quarter = |p: [f64; 2]| {
        // About (5, 0), radius 10, from (5, -10) to (15, 0).
        if p[0] >= 5. && p[1] <= 0. {
            ((p[0] - 5.).hypot(p[1]) - 10.).abs()
        } else {
            f64::INFINITY
        }
    };
    type Off = Box<dyn Fn([f64; 2]) -> f64>;
    let paths: [(&str, Value, Off); 3] = [
        (
            "straight",
            straight(),
            Box::new(move |p| line([-25., 0.], [25., 0.], p)),
        ),
        (
            "bend",
            json!([[-25., -10., 0.], [5., -10., bend], [15., 0., 0.], [15., 14., 0.]]),
            Box::new(move |p| {
                line([-25., -10.], [5., -10.], p)
                    .min(quarter(p))
                    .min(line([15., 0.], [15., 14.], p))
            }),
        ),
        (
            "corner",
            json!([[-25., -10., 0.], [10., -10., 0.], [10., 14., 0.]]),
            Box::new(move |p| line([-25., -10.], [10., -10.], p).min(line([10., -10.], [10., 14.], p))),
        ),
    ];
    for (path, vertices, off) in &paths {
        for (option, changes) in [
            ("orbits", json!({})),
            ("air feed", json!({"air_feed_mm_min": 3000.})),
            ("counter-clockwise", json!({"clockwise": false})),
        ] {
            for (part, tool) in mills() {
                let name = format!("{path}, {option}, {part}");
                let run = done(&name, with(slot(vertices.clone()), changes.clone()), &tool);
                run.columns
                    .is(&name, |p| off(p) < 6. - 0.05 - NEAR, |p| off(p) > 6. + NEAR, 1500);
            }
        }
    }
}

/// Where a slot's orbits stand along x, pass by pass (at 18, 10 and `FLOOR`).
fn orbits(moves: &[Motion]) -> [Vec<f64>; 3] {
    [18., 10., FLOOR].map(|z| {
        let mut at: Vec<f64> = moves
            .iter()
            .filter(|m| m.kind == MoveKind::Cut)
            .filter_map(|m| match m.curve {
                // (The rounded returns turn about other places.)
                Curve::Arc { center, .. } if center[2] == z && center[1] == 0. => Some(center[0]),
                _ => None,
            })
            .collect();
        at.sort_by(f64::total_cmp);
        at.dedup();
        at
    })
}

#[test]
fn a_deep_slot_after_another_cut_keeps_its_orbits_from_pass_to_pass() {
    // A shallow pocket across the slot's middle: there the first pass finds
    // less to cut than the second, and an advance measured on it would leave
    // cusps where the shank comes down in the next. (So would one cut two
    // passes deep, for the third.) So the pocket counts for nothing.
    for ((part, tool), floor) in mills().into_iter().zip([21., 8.]) {
        let mut stock = Stock::new(spec()).unwrap();
        let first = with(
            pocket(&region(corners([-10., -15., 10., 15.]), &[])),
            json!({"floor_z_mm": floor, "id": "across"}),
        );
        let first = run_on(&mut stock, first, &tool).unwrap_or_else(|(why, _)| panic!("{why}"));
        let second = follow(&mut stock, slot(straight()), &tool, first.columns)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        let [top, middle, floor] = orbits(&second.moves);
        assert!(top.len() > 20, "{part}: {top:?}");
        assert_eq!(top, middle, "{part}");
        assert_eq!(top, floor, "{part}");
        // No step is longer in the pocket than in the solid before it (the
        // last ends with the slot).
        let steps: Vec<f64> = top.windows(2).map(|w| w[1] - w[0]).collect();
        for step in &steps[..steps.len() - 1] {
            assert!((step - steps[0]).abs() < 1e-9, "{part}: {steps:?}");
        }
        assert!(second.report["max_bounded_engagement_deg"].as_f64().unwrap() <= 90.);
        second.columns.is(
            part,
            |p| p[1].abs() < 6. - 0.05 - NEAR && p[0].abs() < 25.,
            |p| p[1].abs() > 6. + NEAR && p[0].abs() > 10. + NEAR,
            1000,
        );
    }
}

#[test]
fn a_deep_slot_across_a_deep_pocket_steps_as_far_in_every_pass() {
    // Where the pocket is as deep as the slot nothing is left to cut but the
    // slot's own trail: the advance there is measured, up to what covers the
    // walls, and every pass has its orbits in the same places.
    for (part, tool) in mills() {
        let mut stock = Stock::new(spec()).unwrap();
        let first = with(
            pocket(&region(corners([-10., -15., 10., 15.]), &[])),
            json!({"id": "across"}),
        );
        let first = run_on(&mut stock, first, &tool).unwrap_or_else(|(why, _)| panic!("{why}"));
        let run = follow(&mut stock, slot(straight()), &tool, first.columns)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        let measured = run.report["measured_steps"].as_u64().unwrap();
        assert!(measured >= 3 && measured.is_multiple_of(3), "{part}: {measured}");
        assert!(run.report["max_bounded_engagement_deg"].as_f64().unwrap() <= 90.);
        let stations = orbits(&run.moves);
        assert!(stations[0].len() > 20, "{part}: {:?}", stations[0]);
        assert_eq!(stations[0], stations[1], "{part}");
        assert_eq!(stations[0], stations[2], "{part}");
        let steps: Vec<f64> = stations[0].windows(2).map(|w| w[1] - w[0]).collect();
        let widest = steps.iter().copied().fold(0., f64::max);
        // In the pocket at least half as far again as in the solid before it.
        assert!(widest > 1.5 * steps[0], "{part}: {steps:?}");
        run.columns.is(
            part,
            |p| p[1].abs() < 6. - 0.05 - NEAR && p[0].abs() < 25.,
            |p| p[1].abs() > 6. + NEAR && p[0].abs() > 10. + NEAR,
            1000,
        );
    }
}

#[test]
fn a_bore_deeper_than_the_flutes_is_cut_in_layers() {
    let spiral = json!({"path_strategy": "spiral"});
    for (diameter, option, changes) in [
        (20., "rings", json!({})),
        (12., "one ring", json!({})),
        (20., "fine rings", json!({"radial_stepover_mm": 1.5})),
        (20., "spiral", spiral.clone()),
        (12., "one spiral", spiral.clone()),
        (
            20.,
            "finished spiral",
            with(spiral, json!({"finish_allowance_mm": 0.3})),
        ),
    ] {
        for (part, tool) in mills() {
            let name = format!("{diameter}, {option}, {part}");
            let run = done(&name, with(bore(diameter), changes.clone()), &tool);
            let off = |p: [f64; 2]| {
                (p[0] + 20.)
                    .hypot(p[1])
                    .min((p[0] - 15.).hypot(p[1] - 5.))
            };
            run.columns.is(
                &name,
                |p| off(p) < diameter / 2. - NEAR,
                |p| off(p) > diameter / 2. + NEAR,
                700,
            );
        }
    }
}

#[test]
fn facing_and_tracing_deeper_than_the_flutes_go_in_levels() {
    let facing = with(
        common("facing"),
        json!({
            "floor_z_mm": FLOOR, "stepover_mm": 6., "plunge_mm_min": 200., "axis": "x",
            "mode": "zigzag", "reverse": false, "entry_air_gap_mm": 1., "edge_overlap_mm": null,
        }),
    );
    let trace = |path: Value| {
        with(
            common("trace"),
            json!({
                "paths": [path], "top_z_mm": TOP, "depth_z_mm": FLOOR, "plunge_mm_min": 200.,
            }),
        )
    };
    let hook = json!({"start_mm": [-25., -10.], "segments": [
        {"kind": "line", "end_mm": [5., -10.]},
        {"kind": "arc", "center_mm": [5., 0.], "sweep_rad": FRAC_PI_2},
    ]});
    let ring = json!({"start_mm": [-20., -10.], "segments": [
        {"kind": "line", "end_mm": [20., -10.]}, {"kind": "line", "end_mm": [20., 10.]},
        {"kind": "line", "end_mm": [-20., 10.]}, {"kind": "line", "end_mm": [-20., -10.]},
    ]});
    let ramp = json!({"entry": {"kind": "ramp", "angle_rad": 5f64.to_radians()}});
    for (part, tool) in mills() {
        let run = done(part, facing.clone(), &tool);
        run.columns.is(part, |_| true, |_| false, 16_000);
        done(part, trace(hook.clone()), &tool)
            .columns
            .is(
                part,
                |p| (-25. ..=5.).contains(&p[0]) && (p[1] + 10.).abs() < R - NEAR,
                |p| p[0] < 5. && (p[1] + 10.).abs() > R + NEAR,
                800,
            );
        let run = done(part, with(trace(ring.clone()), ramp.clone()), &tool);
        comes_down_on_the_slope(part, &run.moves);
        let off = |p: [f64; 2]| outside([-20., -10., 20., 10.], p);
        run.columns.is(
            part,
            |p| off(p).abs() < R - NEAR,
            |p| off(p).abs() > R + NEAR,
            3000,
        );
    }
    // An engraving on a floor another operation cleared, far below the
    // stock's top, needs no flutes up to it.
    for (part, tool) in mills() {
        let mut stock = Stock::new(spec()).unwrap();
        let mut floor = pocket(&region(corners(BLOCK), &[]));
        floor["floor_z_mm"] = json!(4.);
        let first = run_on(&mut stock, floor, &tool).unwrap_or_else(|(why, _)| panic!("{why}"));
        let mut engraving = trace(json!({"start_mm": [-15., 0.], "segments": [
            {"kind": "line", "end_mm": [15., 0.]},
        ]}));
        engraving["top_z_mm"] = json!(4.);
        engraving["stepdown_mm"] = json!(1.);
        let second = follow(&mut stock, engraving, &tool, first.columns)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        second.columns.is(
            part,
            |p| p[0].abs() < 15. && p[1].abs() < R - NEAR,
            |p| outside(BLOCK, p) > NEAR,
            800,
        );
    }
}

/// The cutting ends that are not flat, and how high over the tip each has its
/// full width.
fn rounded() -> [(&'static str, CutterShape, f64); 3] {
    [
        ("ball", CutterShape::Ball, R),
        ("bull", CutterShape::Bull { corner_radius_mm: 1. }, 1.),
        (
            "chamfer",
            CutterShape::Chamfer {
                included_angle_rad: FRAC_PI_2,
                tip_diameter_mm: 2.,
            },
            3.,
        ),
    ]
}
/// A line, a line into an arc, a closed ring: how far a point is from each.
type Path = (&'static str, Value, fn([f64; 2]) -> f64);
fn paths() -> [Path; 3] {
    fn to_line(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> f64 {
        let v = [b[0] - a[0], b[1] - a[1]];
        let t = ((p[0] - a[0]) * v[0] + (p[1] - a[1]) * v[1]) / (v[0] * v[0] + v[1] * v[1]);
        let t = t.clamp(0., 1.);
        (p[0] - a[0] - t * v[0]).hypot(p[1] - a[1] - t * v[1])
    }
    [
        (
            "groove",
            json!({"start_mm": [-25., -3.], "segments": [{"kind": "line", "end_mm": [20., 9.]}]}),
            |p| to_line([-25., -3.], [20., 9.], p),
        ),
        (
            "hook",
            json!({"start_mm": [-25., -10.], "segments": [
                {"kind": "line", "end_mm": [5., -10.]},
                {"kind": "arc", "center_mm": [5., 0.], "sweep_rad": FRAC_PI_2},
            ]}),
            |p| {
                let turn = if p[0] >= 5. && p[1] <= 0. {
                    ((p[0] - 5.).hypot(p[1]) - 10.).abs()
                } else {
                    (p[0] - 15.).hypot(p[1])
                };
                turn.min(to_line([-25., -10.], [5., -10.], p))
            },
        ),
        (
            "ring",
            json!({"start_mm": [-20., -10.], "segments": [
                {"kind": "line", "end_mm": [20., -10.]}, {"kind": "line", "end_mm": [20., 10.]},
                {"kind": "line", "end_mm": [-20., 10.]}, {"kind": "line", "end_mm": [-20., -10.]},
            ]}),
            |p| outside([-20., -10., 20., 10.], p).abs(),
        ),
    ]
}
fn trace(path: &Value, step: f64) -> Value {
    with(
        common("trace"),
        json!({
            "paths": [path], "top_z_mm": TOP, "depth_z_mm": FLOOR, "stepdown_mm": step,
            "plunge_mm_min": 200.,
        }),
    )
}

#[test]
fn a_rounded_cutter_traces_deeper_than_its_flutes() {
    let ramp = json!({"entry": {"kind": "ramp", "angle_rad": 5f64.to_radians()}});
    for (end, shape, full) in rounded() {
        for (part, tool) in ended(shape.clone()) {
            for (path, segments, off) in &paths() {
                // Levels that leave the corner under the end of the flutes, the
                // deepest just so.
                for step in [6., FLUTES - full] {
                    let mut ways = vec![("plunged", json!({}))];
                    if *path == "ring" {
                        ways.push(("ramped", ramp.clone()));
                    }
                    for (way, changes) in ways {
                        let name = format!("{end}, {path}, levels of {step}, {way}, {part}");
                        let run = whole(&name, with(trace(segments, step), changes), &tool);
                        if way == "ramped" {
                            comes_down_on_the_slope(&name, &run.moves);
                        }
                        // The cutter's own section along the path, and no more.
                        let mut seen = 0;
                        for (i, &h) in run.columns.heights.iter().enumerate() {
                            let p = run.columns.point(i);
                            let d = off(p);
                            if d > R + NEAR {
                                assert_eq!(h, TOP, "{name}: cut into at {p:?}");
                                continue;
                            }
                            let least = FLOOR + end_height(&shape, d.min(R));
                            assert!(h >= least - 1e-6, "{name}: {h} at {p:?}, not {least}");
                            // (Between two poses the end is a little higher.)
                            let most = d.hypot(0.13) + 0.002;
                            if most < R {
                                seen += 1;
                                let most = FLOOR + end_height(&shape, most);
                                assert!(h <= most + 1e-6, "{name}: {h} at {p:?}, not {most}");
                            }
                        }
                        assert!(seen > 1000, "{name}: {seen}");
                    }
                }
            }
        }
    }
}

#[test]
fn a_rounded_cutter_whose_corner_stands_beside_the_shank_is_refused() {
    for (end, shape, full) in rounded() {
        for (part, tool) in ended(shape) {
            for step in [FLUTES - full + 0.1, FLUTES] {
                let name = format!("{end}, levels of {step}, {part}");
                let (_, groove, _) = &paths()[0];
                let (why, moves) = run(trace(groove, step), &tool).err().unwrap_or_else(|| panic!("{name}"));
                let r = ReachRefusal::parse(&why).unwrap_or_else(|| panic!("{name}: {why}"));
                assert_ne!(r.limit, ReachLimit::Holder, "{why}");
                // It says how deep a level may be, and the first one was cut.
                let deepest = format!("no deeper than {} mm", FLUTES - full);
                assert!(why.contains(&deepest), "{name}: {why}");
                assert!(moves.iter().any(|m| m.kind == MoveKind::Cut), "{name}");
            }
        }
        // A shank wider than the cutter, and a holder over the stock's top.
        let mut wide = mill(FLUTES, None, 34.);
        wide.cutter.shank_diameter_mm = 10.;
        for (limit, mut tool) in [
            (ReachLimit::Shank, wide),
            (ReachLimit::Holder, mill(FLUTES, None, 14.)),
        ] {
            tool.cutter.shape = rounded().into_iter().find(|r| r.0 == end).unwrap().1;
            let (_, ring, _) = &paths()[2];
            let (why, _) = run(trace(ring, 6.), &tool).err().unwrap_or_else(|| panic!("{end}, {limit:?}"));
            assert_eq!(ReachRefusal::parse(&why).unwrap().limit, limit, "{end}: {why}");
        }
    }
}

#[test]
fn a_deep_flat_comes_down_on_the_arcs_long_flutes_take() {
    // The pocket roughed out, half a millimetre left on its walls and 0.3 on
    // its floor; the floor's passes keep 1.2 off the walls.
    let quad = |[x0, y0, x1, y1]: Box2, z: f64| {
        [
            [[x0, y0, z], [x1, y0, z], [x1, y1, z]],
            [[x0, y0, z], [x1, y1, z], [x0, y1, z]],
        ]
    };
    let [x0, y0, x1, y1] = BLOCK;
    let triangles: Vec<_> = [
        ([LOW[0], LOW[1], HIGH[0], y0], TOP),
        ([LOW[0], y1, HIGH[0], HIGH[1]], TOP),
        ([LOW[0], y0, x0, y1], TOP),
        ([x1, y0, HIGH[0], y1], TOP),
        (BLOCK, FLOOR),
    ]
    .into_iter()
    .flat_map(|(area, z)| quad(area, z))
    .collect();
    let floor = json!({
        "kind": "flat", "id": "deep", "tool": "d8", "floor_z_mm": 0., "stepover_mm": 2.7,
        "surface": {"version": 1, "units": "mm", "triangles": triangles, "surface_error_mm": 0.,
            "source": null},
        "radial_stock_to_leave_mm": 1.2, "clearance_z_mm": 36., "feed_mm_min": 800.,
        "plunge_mm_min": 200., "tolerance_mm": 1e-5, "spindle_rpm": 3000., "work_offset": 1,
        "tool_number": 1, "length_register": 1, "coolant": "flood",
        "entry": {"kind": "ramp", "angle_rad": 3f64.to_radians(), "min_length_mm": 5.},
    });
    for (part, tool) in mills() {
        let mut stock = Stock::new(spec()).unwrap();
        let rough = with(
            pocket(&region(corners([x0 + 0.5, y0 + 0.5, x1 - 0.5, y1 - 0.5]), &[])),
            json!({"id": "rough", "floor_z_mm": 2.3}),
        );
        let rough = run_on(&mut stock, rough, &tool).unwrap_or_else(|(why, _)| panic!("{why}"));
        // The same passes with flutes that reach, on the same stock.
        let slimmer = tool.cutter.neck.as_ref().map(|_| 0.25);
        let long = follow(
            &mut stock.clone(),
            floor.clone(),
            &mill(30., slimmer, 60.),
            Columns {
                parts: vec![],
                shape: CutterShape::Flat,
                n: rough.columns.n,
                heights: rough.columns.heights.clone(),
            },
        )
        .unwrap_or_else(|(why, _)| panic!("{why}"));
        let deep = follow(&mut stock, floor.clone(), &tool, rough.columns)
            .unwrap_or_else(|(why, _)| panic!("{part}: {why}"));
        assert!(deep.report["reach_proof"].is_string(), "{part}");
        assert_eq!(long.report.get("reach_proof"), None);
        assert!(deep.report["arc_ramps"].as_u64().unwrap() > 0, "{part}: {}", deep.report);
        assert_eq!(deep.report["arc_ramps"], long.report["arc_ramps"], "{part}");
        assert_eq!(
            serde_json::to_value(&deep.moves).unwrap(),
            serde_json::to_value(&long.moves).unwrap(),
            "{part}"
        );
        deep.columns.is(
            part,
            |p| opened([x0 + 1.2, y0 + 1.2, x1 - 1.2, y1 - 1.2], p),
            |p| outside(BLOCK, p) > NEAR,
            5000,
        );
    }
}

/// Each of the four, as asked of any tool.
fn four() -> [(&'static str, Value); 4] {
    [
        ("pocket", pocket(&region(corners(BLOCK), &[]))),
        ("contour", contour(&region(corners(PART), &[]), "outer")),
        ("slot", slot(straight())),
        ("bore", bore(20.)),
    ]
}

#[test]
fn a_holder_that_would_meet_the_stocks_top_is_refused_naming_it() {
    // The holder 14 mm over the tip comes down to the stock's top at the
    // second level.
    for (name, op) in four() {
        let (why, moves) = run(op, &mill(FLUTES, None, 14.)).err().unwrap();
        let r = ReachRefusal::parse(&why).unwrap_or_else(|| panic!("{name}: {why}"));
        assert_eq!(r.limit, ReachLimit::Holder, "{name}: {why}");
        assert_eq!(r.holder_section, Some(0));
        assert_eq!((r.operation.as_str(), r.tool.as_str()), ("deep", "d8"));
        assert_eq!((r.top_z_mm, r.depth_available_mm), (TOP, 14.), "{why}");
        assert!(why.contains("holder section 0"), "{why}");
        // A contour keeps the part beside it, known before any motion; the
        // others find what stands there as they come to it, and hand out no
        // move into it (`run` followed every one).
        assert_eq!(moves.is_empty(), name == "contour", "{name}");
        assert!(name == "contour" || why.contains("within X"), "{why}");
        assert!(moves.iter().all(|m| m.curve.end()[2] >= TOP - 14.), "{name}");
    }
}

#[test]
fn levels_as_deep_as_the_flutes_are_long_are_taken() {
    // What is over the flutes starts exactly at the stock's top on the first
    // level and on the floor of the level above on the others.
    let helix = json!({"entry": {"kind": "helix", "angle_rad": 3f64.to_radians()}});
    let spiral = json!({"path_strategy": "spiral"});
    let mut ops = four().to_vec();
    ops.push(("pocket, helix", with(ops[0].1.clone(), helix)));
    ops.push(("bore, spiral", with(ops[3].1.clone(), spiral)));
    for (name, op) in ops {
        for (part, slimmer) in [("shank", None), ("neck", Some(0.25))] {
            let name = format!("{name}, {part}");
            // Three levels of 8 mm; and 9.7, which no binary number is, with
            // a last level that is less.
            for step in [8., 9.7] {
                let op = with(op.clone(), json!({"stepdown_mm": step}));
                let run = run(op, &mill(step, slimmer, 34.)).unwrap_or_else(|(why, _)| panic!("{name}, {step}: {why}"));
                assert!(run.report["reach_proof"].is_string(), "{name}");
                assert!(run.moves.iter().any(|m| m.curve.end()[2] == FLOOR), "{name}");
            }
        }
    }
}

#[test]
fn a_part_with_a_face_may_not_stand_where_the_flutes_end_may() {
    // At the second level a holder 16 mm over the tip comes down exactly to
    // the stock's top: it would rub on it. So would a shank wider than the
    // cutter on the floor above.
    let slim = |mut t: ToolAssembly| {
        t.cutter.shank_diameter_mm = 10.;
        t
    };
    for (name, op) in four() {
        for (limit, tool) in [
            (ReachLimit::Holder, mill(FLUTES, None, 16.)),
            (ReachLimit::Shank, slim(mill(8., None, 34.))),
        ] {
            let (why, _) = run(op.clone(), &tool).err().unwrap_or_else(|| panic!("{name}, {limit:?}"));
            assert_eq!(ReachRefusal::parse(&why).unwrap().limit, limit, "{name}: {why}");
        }
    }
}

#[test]
fn a_pass_deeper_than_the_flutes_in_solid_stock_is_refused_before_any_motion() {
    for (name, op) in four() {
        for (part, tool) in mills() {
            // The whole depth in one pass.
            let (why, moves) = run(with(op.clone(), json!({"stepdown_mm": 24.})), &tool)
                .err()
                .unwrap();
            assert!(why.contains("stepdown_mm 24") && why.contains("cutting length 10"), "{why}");
            let r = ReachRefusal::parse(&why).unwrap_or_else(|| panic!("{name}: {why}"));
            assert_eq!(r.limit, ReachLimit::CuttingLength);
            assert_eq!((r.depth_needed_mm, r.depth_available_mm), (24., 10.));
            assert!(moves.is_empty(), "{name}, {part}");
        }
    }
}

#[test]
fn the_levels_are_the_ones_long_flutes_cut() {
    // Nothing about the levels depends on the flutes: only the ways that
    // need it differ (a pocket's helix, a contour's ramp, a bore's spiral).
    let ramp = json!({"entry": {"kind": "ramp", "angle_rad": 5f64.to_radians(), "min_length_mm": 5.}});
    let [plunged, contour, slot, bore] = four().map(|f| f.1);
    for op in [with(plunged.clone(), ramp), plunged, contour, slot, bore] {
        let long = run(op.clone(), &mill(30., None, 34.)).unwrap_or_else(|(why, _)| panic!("{why}"));
        let deep = done("deep", op, &mill(FLUTES, None, 34.));
        assert_eq!(long.report.get("reach_proof"), None);
        assert_eq!(long.moves.len(), deep.moves.len());
        for (a, b) in long.moves.iter().zip(&deep.moves) {
            assert_eq!(
                serde_json::to_value(a).unwrap(),
                serde_json::to_value(b).unwrap()
            );
        }
    }
}

#[test]
fn a_depth_within_the_flutes_is_planned_without_the_check() {
    // As deep as the flutes for the pocket and the slot; a hair less for the
    // contour and the bore, which always kept 16 tolerances of them.
    let helix = json!({"entry": {"kind": "helix", "angle_rad": 3f64.to_radians()}});
    for (name, op) in four() {
        let flutes = if matches!(name, "pocket" | "slot") { 24. } else { 24.001 };
        let op = if name == "pocket" { with(op, helix.clone()) } else { op };
        let shallow = run(op.clone(), &mill(flutes, None, 34.)).unwrap_or_else(|(why, _)| panic!("{why}"));
        let long = run(op, &mill(30., None, 34.)).unwrap_or_else(|(why, _)| panic!("{why}"));
        assert_eq!(shallow.report.get("reach_proof"), None);
        assert_eq!(
            serde_json::to_value(&shallow.moves).unwrap(),
            serde_json::to_value(&long.moves).unwrap(),
            "{name}"
        );
    }
}

#[test]
fn a_cancelled_reach_check_loses_no_move() {
    // Each move is asked for again and again, cancelled one poll later each
    // time, until it comes: the moves are those of a run nobody stopped.
    let tool = mill(FLUTES, None, 34.);
    let mut op = bore(12.);
    op["centers_mm"] = json!([[0., 0.]]);
    let expected = done("bore", op.clone(), &tool).moves;
    let mut stock = Stock::new(spec()).unwrap();
    let mut plan = OperationPlan::prepare_with_stock(
        serde_json::from_value(op).unwrap(),
        &tool,
        &stock,
        START,
        1,
        &NEVER,
    )
    .unwrap();
    let prepared = tool.prepare().unwrap();
    let mut stopped = 0;
    for want in &expected {
        let mut polls = 1;
        let got = loop {
            let left = std::cell::Cell::new(polls);
            let cancel = || {
                left.set(left.get() - 1);
                left.get() < 0
            };
            match plan.next_motion_with_stock(&stock, &cancel) {
                Ok(m) => break m.unwrap(),
                Err(e) => assert!(e.contains("cancelled"), "{e}"),
            }
            stopped += 1;
            // (Whole rows of cells and tiles are polled one by one.)
            polls *= 2;
        };
        assert_eq!(
            serde_json::to_value(&got).unwrap(),
            serde_json::to_value(want).unwrap()
        );
        let delta = stock
            .preview_sweep(&prepared, &got, 1., SweepOptions::default(), &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
    }
    assert!(stopped > expected.len() / 2, "{stopped}");
    assert!(plan.next_motion_with_stock(&stock, &NEVER).unwrap().is_none());
}
