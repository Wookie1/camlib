//! One tri-dexel stock for a job of several setups, and the index moves
//! between them (#3, #5; docs/multi-axis.md section 6). Volumes and positions
//! are worked by hand from the part and the machine described here.
use camlib::{
    dexel::*,
    indexed::*,
    kinematics::Kinematics,
    machine::{Model, Session},
    motion::*,
    pocket::Operation,
    regeneration,
    stream::*,
    stream_verification::{Binding, Check},
    supplied::{SuppliedMove, SuppliedToolpathOperation},
    verification::Status,
};
use serde_json::{Value, json};
use std::{
    f64::consts::{FRAC_PI_2, PI},
    sync::atomic::AtomicBool,
};

static NONE: AtomicBool = AtomicBool::new(false);
const GAUGE: f64 = 70.;

fn frame(origin: Vec3, x: Vec3, y: Vec3, z: Vec3) -> WorkFrame {
    WorkFrame {
        origin_mm: origin,
        x,
        y,
        z,
    }
}
/// A bar along X turned about X: the setup whose tool stands along the part
/// direction `z`, its X the part's, its Y = Z x X.
fn round_x(z: Vec3) -> WorkFrame {
    frame([0.; 3], [1., 0., 0.], [0., z[2], -z[1]], z)
}
/// Table angles 0, 90, 180 and 270 degrees. The table turns about -X, so at
/// +90 the part's -Y comes up.
fn faces() -> [WorkFrame; 4] {
    [
        round_x([0., 0., 1.]),
        round_x([0., -1., 0.]),
        round_x([0., 0., -1.]),
        round_x([0., 1., 0.]),
    ]
}
fn deg(values: [f64; 2]) -> [f64; 2] {
    values.map(f64::to_radians)
}
fn joint(word: &str, axis: Vec3, travel: [f64; 2]) -> Value {
    json!({"word": word, "side": "work", "axis": axis, "point_mm": [0., 0., 0.],
        "travel_rad": deg(travel), "wraps": false, "max_rate_rad_s": 1.})
}
/// One table joint A along X (the standard's direction: the table turns about
/// -X); the part's coordinates are the machine's at A 0. The gauge point is at
/// the machine's zero, so with every joint at zero the tip is 70 mm below it.
fn fourth_axis() -> Value {
    json!({"joints": [joint("A", [-1., 0., 0.], [-10., 370.])], "tool_axis": [0., 0., 1.],
        "gauge_mm": [0., 0., 0.], "part_to_machine": WorkFrame::identity()})
}
/// A trunnion: C on the A cradle.
fn trunnion() -> Value {
    json!({"joints": [joint("A", [-1., 0., 0.], [-120., 120.]), joint("C", [0., 0., -1.], [-360., 360.])],
        "tool_axis": [0., 0., 1.], "gauge_mm": [0., 0., 0.], "part_to_machine": WorkFrame::identity()})
}
fn tool(id: &str, diameter: f64, center_cutting: bool) -> Value {
    json!({"id": id, "cutter": {"id": "c", "name": "flat", "shape": {"kind": "flat"}, "diameter_mm": diameter,
        "cutting_length_mm": 20., "overall_length_mm": 60., "shank_diameter_mm": diameter, "flutes": 2,
        "center_cutting": center_cutting, "material": "carbide", "neck": null},
        "stickout_mm": 40., "gauge_length_mm": GAUGE,
        "holders": [{"z_min_mm": 40., "z_max_mm": GAUGE, "radius_min_mm": diameter / 2. + 4., "radius_max_mm": diameter / 2. + 4.}]})
}
fn stock(min: Vec3, max: Vec3, cell: f64) -> Value {
    json!({"version": 1, "units": "mm", "model": "tri_dexel", "min_mm": min, "max_mm": max, "cell_size_mm": cell,
        "max_rays": 10_000_000, "max_intervals": 100_000_000})
}
/// The setup's planning grid and rotary values, as a job chooses them.
fn choose(stock: &Value, setups: Value) -> Result<Vec<SetupChoice>, String> {
    let request: JobRequest =
        serde_json::from_value(json!({"stock": stock, "setups": setups})).unwrap();
    plan_setups(&request)
}
fn view(stock: &Value, frame: &WorkFrame) -> Value {
    let chosen = choose(
        stock,
        json!([{"id": "s", "frame": frame, "start_mm": [0., 0., 100.], "gauges_mm": [GAUGE]}]),
    )
    .unwrap();
    serde_json::to_value(&chosen[0].view).unwrap()
}
fn manifest(stock: &Value, frame: &WorkFrame, start: Vec3, tools: Value) -> StreamManifest {
    serde_json::from_value(json!({
        "version": 1, "run": {"id": "run", "revision": "1"}, "stock": stock, "tools": tools,
        "initial_position_mm": start, "sweep": camlib::stock::SweepOptions::default(),
        "indexed": {"frame": frame, "view": view(stock, frame)},
    }))
    .unwrap()
}
fn contact() -> Value {
    json!({"scene": null, "stock_contact": camlib::stock_contact::Options::default()})
}
fn check(m: &mut StreamManifest, config: Value) {
    m.verification = Some(serde_json::from_value(config).unwrap());
}
fn supplied(id: &str, tool: &str, clearance: f64, motions: Vec<SuppliedMove>) -> Operation {
    Operation::SuppliedToolpath(SuppliedToolpathOperation {
        id: id.into(),
        tool: tool.into(),
        motions,
        clearance_z_mm: clearance,
        tolerance_mm: 1e-5,
        spindle_rpm: 8000.,
        work_offset: 1,
        tool_number: 1,
        length_register: 1,
        coolant: Coolant::Off,
        limits: None,
    })
}
/// Consecutive straight moves through `points`: (end, kind).
fn path(start: Vec3, points: &[(Vec3, MoveKind)]) -> Vec<SuppliedMove> {
    let mut at = start;
    points
        .iter()
        .map(|&(end, kind)| {
            let start = std::mem::replace(&mut at, end);
            SuppliedMove {
                kind,
                curve: Curve::Line { start, end },
                feed_mm_min: (kind != MoveKind::Rapid).then_some(500.),
            }
        })
        .collect()
}
fn motion(id: u64, kind: MoveKind, start: Vec3, end: Vec3, axis: AxisLaw) -> Motion {
    Motion {
        id,
        operation: "op".into(),
        tool: "mill6".into(),
        kind,
        curve: Curve::Line { start, end },
        feed_mm_min: (kind != MoveKind::Rapid).then_some(500.),
        axis,
    }
}
fn kind_of(frame: &[u8]) -> u16 {
    u16::from_le_bytes(frame[10..12].try_into().unwrap())
}

struct Ran {
    motions: Vec<Motion>,
    events: Vec<Value>,
    checks: Vec<Check>,
    receiver: StreamReceiver,
}
impl Ran {
    fn stock(&self) -> &DexelStock {
        self.receiver.run_stock().dexel().unwrap()
    }
    fn carried(&self) -> CarriedStock {
        CarriedStock::of(self.stock()).unwrap()
    }
}
/// The whole operation run, every frame accepted by an independent receiver.
fn run(m: &StreamManifest) -> Result<Ran, String> {
    let mut producer = StreamProducer::new(m.clone())?;
    let mut frames = vec![];
    regeneration::run_uncached(&mut producer, &NONE, |bytes| {
        frames.push(bytes.to_vec());
        Ok(())
    })?;
    let mut receiver = StreamReceiver::new(m.clone())?;
    let binding = m.verification.as_ref().map(|_| Binding::new(m).unwrap());
    let (mut motions, mut events, mut checks) = (vec![], vec![], vec![]);
    for f in &frames {
        match kind_of(f) {
            11 => motions.push(receiver.accept(f, DEFAULT_FRAME_LIMIT)?),
            7 => {
                let control = decode_operation_control(m, f, DEFAULT_FRAME_LIMIT)?;
                if ["events", "index"].contains(&control["stage"].as_str().unwrap()) {
                    events.push(control);
                }
            }
            8 => {
                let record =
                    binding
                        .as_ref()
                        .unwrap()
                        .decode(f, receiver.completed(), motions.last())?;
                checks.push(record.check);
            }
            4 => receiver.accept_end(f, DEFAULT_FRAME_LIMIT)?,
            kind => panic!("unexpected frame kind {kind}"),
        }
    }
    let made = producer.run_stock().dexel().unwrap();
    for a in 0..3 {
        assert_eq!(made.rays(a), receiver.run_stock().dexel().unwrap().rays(a));
    }
    Ok(Ran {
        motions,
        events,
        checks,
        receiver,
    })
}
/// The possible material of the ray along `axis` through the cell holding
/// `at` (its coordinate along the axis is not read).
fn possible(stock: &DexelStock, axis: usize, at: Vec3) -> Vec<[f64; 2]> {
    let (spec, grid) = (stock.spec(), stock.grid());
    let [u, v] = DexelGrid::cross(axis);
    let cell = |w: usize| ((at[w] - spec.min_mm[w]) / grid.step_mm[w]).floor() as usize;
    stock.rays(axis)[cell(v) * grid.cells[u] + cell(u)]
        .possible
        .as_slice()
        .to_vec()
}
fn near(a: &[[f64; 2]], b: &[[f64; 2]]) -> bool {
    a.len() == b.len()
        && a.iter()
            .flatten()
            .zip(b.iter().flatten())
            .all(|(x, y)| (x - y).abs() <= 1e-4)
}
fn close(a: Vec3, b: Vec3) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() <= 1e-9)
}

/// A cube of 40 seen along 45 degrees between X and Z, its top edge at the
/// setup's zero: its sides fall away from there a mm for each mm, so over the
/// line of a hole 15 mm down the slope the block starts at Z -15. The drill
/// reaches 20 mm. A hole to Z -25 is 10 deep there, and 25 under the edge.
#[test]
fn a_drill_on_a_slanted_side_starts_from_the_side() {
    let cube = stock([0.; 3], [40.; 3], 0.5);
    let s = 0.5f64.sqrt();
    let frame = WorkFrame {
        origin_mm: [40., 20., 40.],
        x: [s, 0., -s],
        y: [0., 1., 0.],
        z: [s, 0., s],
    };
    let drilled = |retract: Option<f64>, depth: f64, frame: &WorkFrame, at: [f64; 2]| {
        let mut m = manifest(&cube, frame, [at[0], at[1], 60.], json!([tool("mill4", 4., true)]));
        m.operations = vec![
            serde_json::from_value(json!({"kind": "drilling", "id": "hole", "tool": "mill4", "centers_mm": [at],
                "depth_z_mm": depth, "depth_reference": "tip", "peck_mm": 5., "peck_mode": "full_retract",
                "retract_z_mm": retract, "chip_break_lift_mm": 0.5, "reentry_clearance_mm": 0.5,
                "allow_breakthrough_mm": 0., "clearance_z_mm": 50., "feed_mm_min": 200.,
                "retract_feed_mm_min": 800., "tolerance_mm": 1e-5, "spindle_rpm": 6000., "work_offset": 1,
                "tool_number": 1, "length_register": 1, "coolant": "off"}))
            .unwrap(),
        ];
        check(&mut m, contact());
        run(&m)
    };
    let ran = drilled(None, -25., &frame, [15., 0.]).unwrap();
    for c in &ran.checks {
        assert_eq!(c.motion_status(), Some(Status::Clear), "{c:?}");
    }
    let fed: Vec<_> = ran.motions.iter().filter(|m| m.kind == MoveKind::Plunge).collect();
    // The block under the drill's edge is at -13, the cells round it higher.
    let start = fed[0].curve.start()[2];
    assert!((-12. ..=-10.).contains(&start), "it feeds from {start}");
    // From there in pecks of 5, none of them through the air over the side.
    assert_eq!(fed.len(), 3);
    assert_eq!(fed[2].curve.end(), [15., 0., -25.]);
    // A height that is given is kept, and one over the whole block refused as
    // it was: 25 mm under its edge is out of the drill's reach.
    let given = drilled(Some(-9.), -25., &frame, [15., 0.]).unwrap();
    let first = given.motions.iter().find(|m| m.kind == MoveKind::Plunge);
    assert_eq!(first.unwrap().curve.start()[2], -9.);
    let far = drilled(Some(1.), -25., &frame, [15., 0.]).err().unwrap();
    assert!(far.contains("exceeds the cutting length 20"), "{far}");
    // Square to the block the drill starts over its top, as ever.
    let square = WorkFrame {
        origin_mm: [0., 0., 40.],
        ..WorkFrame::identity()
    };
    let ran = drilled(None, -8., &square, [20., 20.]).unwrap();
    let first = ran.motions.iter().find(|m| m.kind == MoveKind::Plunge);
    assert_eq!(first.unwrap().curve.start()[2], 1.);
}

/// The cube of the drill above and its setup; `ops` after one another, their
/// common words filled in, each with the tool of its number.
fn on_the_slope(tools: Value, ops: Vec<Value>) -> Result<Ran, String> {
    let cube = stock([0.; 3], [40.; 3], 0.25);
    in_the_slope(cube, None, tools, ops)
}
/// The same in a stock of one's own, with the finished part `part`.
fn in_the_slope(
    cube: Value,
    part: Option<Value>,
    tools: Value,
    ops: Vec<Value>,
) -> Result<Ran, String> {
    let s = 0.5f64.sqrt();
    let frame = frame([40., 20., 40.], [s, 0., -s], [0., 1., 0.], [s, 0., s]);
    let mut m = manifest(&cube, &frame, [15., 0., 60.], tools);
    m.operations = (ops.into_iter())
        .map(|mut op| {
            let id = op["tool"].clone();
            let number = 1 + m.tools.iter().position(|t| id == *t.id).unwrap();
            for (key, value) in json!({"centers_mm": [[15., 0.]], "clearance_z_mm": 50., "feed_mm_min": 300.,
                "tolerance_mm": 1e-5, "spindle_rpm": 6000., "work_offset": 1, "tool_number": number,
                "length_register": number, "coolant": "off"})
            .as_object()
            .unwrap()
            {
                op[key.as_str()] = value.clone();
            }
            serde_json::from_value(op).unwrap()
        })
        .collect();
    let (mut checks, alone) = (contact(), part.is_none());
    if let Some(surface) = part {
        checks["solid"] = json!({"id": "part", "revision": "1", "surface": surface, "tolerance_mm": 0.8,
            "gouge_tolerance_mm": 0.05, "clearance_mm": 0., "max_tests": 1_000_000, "compare": false,
            "history_proven": true});
    }
    check(&mut m, checks);
    let ran = run(&m)?;
    // (The part has no hole in it, so with one the hole itself is a finding.)
    for c in ran.checks.iter().filter(|_| alone) {
        assert_eq!(c.motion_status(), Some(Status::Clear), "{c:?}");
    }
    Ok(ran)
}
fn feeds_from(ran: &Ran, id: &str) -> f64 {
    let first = |m: &&Motion| m.operation == id && m.kind == MoveKind::Plunge;
    ran.motions.iter().find(first).unwrap().curve.start()[2]
}
fn drilled(id: &str, tool: &str, depth: f64) -> Value {
    json!({"kind": "drilling", "id": id, "tool": tool, "depth_z_mm": depth, "depth_reference": "tip",
        "peck_mode": "full_retract", "chip_break_lift_mm": 0.5, "reentry_clearance_mm": 0.5,
        "allow_breakthrough_mm": 0., "retract_feed_mm_min": 800.})
}
fn bored(diameter: f64, floor: f64) -> Value {
    json!({"kind": "bore", "id": "bore", "tool": "mill4", "diameter_mm": diameter, "floor_z_mm": floor,
        "stepdown_mm": 4., "radial_allowance_mm": 0., "bottom_allowance_mm": 0., "boundary_tolerance_mm": 0.05,
        "clockwise": false, "entry_feed_mm_min": 200., "retract_feed_mm_min": 800.})
}

/// A bore of 12 there: the block stands no higher than Z-9 in it, a cell or
/// two apart. Its layers of 4 mm start there and not at the block's edge.
#[test]
fn a_bore_in_a_slanted_side_is_cut_in_layers_from_the_side() {
    let tools = || json!([tool("mill4", 4., true)]);
    let ran = on_the_slope(tools(), vec![bored(12., -27.)]).unwrap();
    let start = feeds_from(&ran, "bore");
    assert!((-8. ..=-6.9).contains(&start), "it feeds from {start}");
    let turns = ran.motions.iter().filter(|m| matches!(m.curve, Curve::Helix { .. }));
    // (27 - 9) / 4, and not 27 / 4.
    assert_eq!(turns.count(), 5);
    let lowest = |m: &Motion| m.curve.end()[2];
    assert_eq!(ran.motions.iter().map(lowest).fold(0., f64::min), -27.);
    // A height that is given is kept, and rapids between holes stay over all
    // of the block.
    let with = |key: &str| {
        let mut op = bored(12., -27.);
        op[key] = json!(-5.);
        on_the_slope(tools(), vec![op])
    };
    assert_eq!(feeds_from(&with("feed_z_mm").unwrap(), "bore"), -5.);
    let low = with("retract_z_mm").err().unwrap();
    assert!(low.contains("must be above the stock top"), "{low}");
}

/// A 5 mm hole reamed to Z-26 and threaded to Z-22: 14 and 11 mm under the
/// side, within the tools' 20 and 17, and 26 and 22 under the block's edge.
#[test]
fn a_reamed_and_threaded_hole_in_a_slanted_side_counts_from_the_side() {
    let mut mill = tool("thread3", 3., true);
    mill["cutter"]["cutting_length_mm"] = json!(1.);
    mill["cutter"]["neck"] = json!({"diameter_mm": 1.2, "length_mm": 16.});
    let tools = json!([tool("mill4", 4., true), tool("ream5", 5., true), mill]);
    let reamed = |depth: f64| {
        json!({"kind": "reaming", "id": "ream", "tool": "ream5", "pilot_diameter_mm": 4., "depth_z_mm": depth,
            "retract_feed_mm_min": 300.})
    };
    let threaded = |bottom: f64| {
        json!({"kind": "thread_mill", "id": "thread", "tool": "thread3", "internal": true, "diameter_mm": 6.,
            "start_diameter_mm": 5., "pitch_mm": 0.8, "top_z_mm": -17., "bottom_z_mm": bottom, "plunge_mm_min": 200.})
    };
    let hole = drilled("hole", "mill4", -27.);
    let ran = on_the_slope(tools.clone(), vec![hole.clone(), reamed(-26.), threaded(-22.)]).unwrap();
    let ream = feeds_from(&ran, "ream");
    assert!((-11.5..=-10.4).contains(&ream), "it feeds from {ream}");
    let thread = feeds_from(&ran, "thread");
    assert!((-11. ..=-9.9).contains(&thread), "it feeds from {thread}");
    // Out of their reach from the side too.
    let deep = drilled("hole", "mill4", -31.);
    let far = on_the_slope(tools.clone(), vec![deep.clone(), reamed(-32.5)]).err().unwrap();
    assert!(far.contains("exceeds the reach 20"), "{far}");
    let far = on_the_slope(tools, vec![deep, reamed(-30.), threaded(-29.5)]).err().unwrap();
    assert!(far.contains("exceeds the tooth and neck reach 17"), "{far}");
}

/// A cube of 40 with its top edge cut off square to the slope's Z, at Z-25,
/// closed: the points of its outline across Y are (x, z).
fn cut_cube() -> Vec<[Vec3; 3]> {
    let e = 40. - 25. * 2f64.sqrt();
    let outline = [[0., 0.], [40., 0.], [40., e], [e, 40.], [0., 40.]];
    let at = |k: usize, y: f64| [outline[k % 5][0], y, outline[k % 5][1]];
    let mut out = vec![];
    for k in 0..5 {
        out.push([at(k, 0.), at(k + 1, 0.), at(k + 1, 40.)]);
        out.push([at(k, 0.), at(k + 1, 40.), at(k, 40.)]);
    }
    for k in 1..4 {
        out.push([at(0, 0.), at(k + 1, 0.), at(k, 0.)]);
        out.push([at(0, 40.), at(k, 40.), at(k + 1, 40.)]);
    }
    // Outward: the outline runs from X to Z, which is about -Y.
    out.iter().map(|[a, b, c]| [*a, *c, *b]).collect()
}
fn spot_tools() -> Value {
    let point = |id: &str, diameter: f64| {
        let mut t = tool(id, diameter, true);
        t["cutter"]["shape"] = json!({"kind": "drill", "point_angle_rad": FRAC_PI_2});
        t
    };
    json!([tool("mill4", 4., true), point("spot6", 6.), point("drill2", 2.)])
}
/// A 2 mm hole after a spot 3 mm wide with its tip at `tip`: a point of 90
/// degrees leaves it 1.5 mm deep.
fn spotted(tip: f64) -> Vec<Value> {
    let mut hole = drilled("hole", "drill2", -31.);
    hole["preparation"] = json!({"spot": "spot", "spot_diameter_mm": 3., "pilot": null});
    vec![drilled("spot", "spot6", tip), hole]
}
/// Tips that make it 0.2 mm wider and narrower, and more.
const OFF: [f64; 4] = [-26.6, -26.4, -26., -28.];

/// A flat 16 mm round at Z-25 that the setup cuts in the slope before the
/// spot: there the stock says how high the side is, from above and below.
#[test]
fn a_spot_in_a_slanted_side_is_as_wide_as_the_side_makes_it() {
    let cut = |tip: f64| {
        let ops = [vec![bored(16., -25.)], spotted(tip)].concat();
        on_the_slope(spot_tools(), ops)
    };
    let ran = cut(-26.5).unwrap();
    for id in ["spot", "hole"] {
        let start = feeds_from(&ran, id);
        assert!((-24.5..=-23.8).contains(&start), "{id} feeds from {start}");
    }
    for tip in OFF {
        let off = cut(tip).err().unwrap();
        assert!(off.contains("the stock round hole 0 (15, 0) stands at Z-25.000"), "{off}");
        assert!(off.contains("set its depth_z_mm to -26.500"), "{off}");
    }
}

/// The side is there before the setup: the block came with it. Its cells show
/// it no nearer than one or two of them.
#[test]
fn a_spot_in_a_side_cut_before_is_held_to_the_finished_part() {
    let cube = || {
        let mut block = stock([0.; 3], [40.; 3], 0.25);
        block["blank"] = json!({"kind": "mesh", "mesh": {"triangles": cut_cube()}});
        block
    };
    let part = json!({"version": 1, "units": "mm", "triangles": cut_cube(), "surface_error_mm": 0.,
        "source": null});
    in_the_slope(cube(), Some(part.clone()), spot_tools(), spotted(-26.5)).unwrap();
    for tip in OFF {
        let off = in_the_slope(cube(), Some(part.clone()), spot_tools(), spotted(tip)).err().unwrap();
        assert!(off.contains("the part's face round hole 0 (15, 0) stands at Z-25.000"), "{off}");
        assert!(off.contains("set its depth_z_mm to -26.500"), "{off}");
        // The part says it where the setup cut the side too.
        let ops = [vec![bored(16., -25.)], spotted(tip)].concat();
        let cut = stock([0.; 3], [40.; 3], 0.25);
        let off = in_the_slope(cut, Some(part.clone()), spot_tools(), ops).err().unwrap();
        assert!(off.contains("the part's face round hole 0"), "{off}");
    }
    // Without a part nobody can tell, a right one as little as a wrong one.
    for tip in [-26.5, -26.6, -26.4] {
        let unknown = in_the_slope(cube(), None, spot_tools(), spotted(tip)).err().unwrap();
        assert!(unknown.contains("cannot be told from the stock round hole 0 (15, 0)"), "{unknown}");
        assert!(unknown.contains("from Z-25.0"), "{unknown}");
        assert!(unknown.contains("give the job its finished part"), "{unknown}");
    }
}

const BAR: [Vec3; 2] = [[0., -20., -20.], [40., 20., 20.]];
/// A slot 6 mm wide and 5 mm deep along the middle of the face that is up,
/// its cutter centre from X 10 to X 30: (20 * 6 + 9 pi) * 5 mm3.
fn slot() -> Vec<SuppliedMove> {
    path(
        [10., 0., 25.],
        &[
            ([10., 0., 21.], MoveKind::Rapid),
            ([10., 0., 15.], MoveKind::Plunge),
            ([30., 0., 15.], MoveKind::Cut),
            ([30., 0., 25.], MoveKind::Retract),
        ],
    )
}
const SLOT: f64 = (20. * 6. + 9. * PI) * 5.;

/// Setup `k` of the four-face job; `index` is where the linear axes stand
/// while the table turns to the next face.
fn face(k: usize, index: Option<Vec3>, model: Option<Value>) -> StreamManifest {
    let bar = stock(BAR[0], BAR[1], 0.5);
    let frames = faces();
    let start = [10., 0., 25.];
    let mut m = manifest(&bar, &frames[k], start, json!([tool("mill6", 6., true)]));
    m.operations = vec![supplied("slot", "mill6", 25., slot())];
    check(&mut m, contact());
    let turned = |k: usize| deg([90. * k as f64, 0.]);
    let mut machine = json!({"kinematics": fourth_axis(), "min_mm": [-100., -100., 0.], "max_mm": [100., 100., 200.],
        "rotary_rad": turned(k), "clamps": ["A"]});
    if let Some(model) = model {
        machine["model"] = model;
    }
    let setup = m.indexed.as_mut().unwrap();
    setup.machine = Some(serde_json::from_value(machine).unwrap());
    setup.next = index.map(|at| NextSetup {
        setup: "next".into(),
        frame: frames[k + 1].clone(),
        rotary_rad: turned(k + 1),
        index_position_mm: at,
        start_mm: start,
        first_gauge_mm: None,
    });
    m
}

#[test]
fn a_square_bar_is_slotted_on_four_faces_on_one_stock() {
    let clear = [20., 0., 150.];
    let mut before = None;
    for k in 0..4 {
        let mut m = face(k, (k < 3).then_some(clear), None);
        m.indexed.as_mut().unwrap().stock_before = before.take();
        let ran = run(&m).unwrap_or_else(|e| panic!("face {k}: {e}"));
        for c in &ran.checks {
            assert_eq!(c.motion_status(), Some(Status::Clear), "face {k}: {c:?}");
        }
        // Four slots that do not meet: each is 5 deep from a face 20 from the
        // axis and 3 to either side of the middle.
        let cut = (k + 1) as f64 * SLOT;
        let v = ran.stock().volume();
        assert!(
            v.remaining_lower_mm3 <= 64_000. - cut && 64_000. - cut <= v.remaining_upper_mm3,
            "face {k}: {v:?}"
        );
        assert!(v.removed_lower_mm3 > 0.6 * cut && v.removed_upper_mm3 < 1.45 * cut);
        // Every earlier slot is there after each index, where the part has
        // it: +Z first, then -Y, -Z and +Y.
        let middle = [20.2, 0.2, 0.2];
        let z = [if k >= 2 { -15. } else { -20. }, 15.];
        let y = [
            if k >= 1 { -15. } else { -20. },
            if k >= 3 { 15. } else { 20. },
        ];
        assert!(near(&possible(ran.stock(), 2, middle), &[z]), "face {k}");
        assert!(near(&possible(ran.stock(), 1, middle), &[y]), "face {k}");
        if k < 3 {
            index_moves_are_as_worked_by_hand(&ran, k);
        }
        before = Some(ran.carried());
    }
}
/// The operation ends at (30, 0, 25), the spindle at machine Z 95. It rises to
/// the index position's Z 150, 55 more, and crosses to X 20. The tip is then at
/// machine (20, 0, 80). The table turns 90 degrees about -X under it, which in
/// the part is the tool turning 90 degrees about +X round the bar: to
/// (20, -80, 0) in this setup, pointing along its -Y. The next setup starts at
/// its own (10, 0, 25), 25 above that face: (10, -25, 0) here, reached from 55
/// above it.
fn index_moves_are_as_worked_by_hand(ran: &Ran, k: usize) {
    let at = ran.motions.len() - 5;
    let ends = [
        [30., 0., 80.],
        [20., 0., 80.],
        [20., -80., 0.],
        [10., -80., 0.],
        [10., -25., 0.],
    ];
    let turned = |k: usize| deg([90. * k as f64, 0.]);
    for (i, (m, end)) in ran.motions[at..].iter().zip(ends).enumerate() {
        assert!(close(m.curve.end(), end), "face {k}, move {i}: {m:?}");
        assert_eq!((m.kind, m.feed_mm_min), (MoveKind::Rapid, None));
        assert_eq!(m.operation, "slot");
        let law = match i {
            0 | 1 => AxisLaw::Fixed,
            2 => AxisLaw::Joints {
                from_rad: turned(k),
                to_rad: turned(k + 1),
            },
            _ => AxisLaw::Joints {
                from_rad: turned(k + 1),
                to_rad: turned(k + 1),
            },
        };
        assert_eq!(m.axis, law, "face {k}, move {i}");
    }
    assert!(close(ran.receiver.tool_axis(), [0., -1., 0.]));
    // The way to the next setup is marked, and the brake is off only while
    // the table turns.
    let turning = (at + 2) as u64;
    let steps: Vec<_> = ran
        .events
        .iter()
        .map(|e| (e["stage"].clone(), e["completed"].as_u64().unwrap(), e["events"].clone()))
        .collect();
    let clamp = |on: bool| json!([{"kind": "rotary_clamp", "joint": "A", "on": on}]);
    assert_eq!(
        steps,
        [
            (json!("index"), at as u64, json!([])),
            (json!("events"), turning, clamp(false)),
            (json!("events"), turning + 1, clamp(true)),
        ]
    );
}

#[test]
fn an_index_move_that_would_hit_is_refused() {
    // The bar's corner is 20 sqrt 2 = 28.28 from the axis. At machine Z 96 the
    // tip stands 26 above it: over the face, but in the corner's way.
    let error = run(&face(0, Some([20., 0., 96.]), None)).err().unwrap();
    assert!(
        error.contains("index move to setup next")
            && error.contains("turning from A 0.000° to A 90.000°")
            && error.contains("tool mill6 may touch the stock")
            && error.contains("index_position_mm"),
        "{error}"
    );
    // The same turn with the tip above the corner.
    run(&face(0, Some([20., 0., 101.]), None)).unwrap();
    // An index position the machine cannot take is refused with the job.
    let error = StreamProducer::new(face(0, Some([20., 0., 201.]), None))
        .err()
        .unwrap();
    assert!(error.contains("machine Z at 201.000 mm"), "{error}");
}

/// A machine whose only bodies are its spindle head and a post fixed beside
/// the bar, `y` from the axis.
fn model(y: [f64; 2]) -> Value {
    let axis = json!({"drive": "head", "min_mm": -200., "max_mm": 200.});
    json!({
        "version": 1, "units": "mm", "id": "mill", "revision": "1", "process": "milling",
        "axes": [axis, axis, axis], "work_offset": 1, "work_to_machine": WorkFrame::identity(),
        "work_error_min_mm": [0., 0., 0.], "work_error_max_mm": [0., 0., 0.],
        "initial_axes_mm": [0., 0., 150.], "initial_tool": "mill6", "rapid_mode": "linear",
        "controller_reference": "synthetic",
        "tools": [{"tool": "mill6", "length_register": 1, "body_solids": [],
            "gauge_offset_min_mm": [0., 0., GAUGE], "gauge_offset_max_mm": [0., 0., GAUGE]}],
        "bodies": [
            {"id": "head", "component": "spindle_head", "mount": "head", "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [-10., -10., 0.], "max_mm": [10., 10., 40.]}]},
            {"id": "post", "component": "fixture", "mount": "fixed", "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [10., y[0], -5.], "max_mm": [30., y[1], 5.]}]},
        ],
        "absent_components": {"column": "synthetic", "table": "synthetic", "enclosure": "synthetic"},
        "allowed_contacts": [{"bodies": ["head", "@tool"], "reason": "held in the spindle"}],
        "tool_change_routes": {"mill6": {"reference": "synthetic", "before_index_mm": [], "after_index_mm": [],
            "index_envelopes": [{"kind": "box", "min_mm": [-8., -8., -71.], "max_mm": [8., 8., 1.]}],
            "replaces": ["@tool"]}},
        "program_end_route_mm": [],
        "options": {"tolerance_mm": 1e-5, "spatial_resolution_mm": 0.05, "max_axis_tests": 50_000_000,
            "max_findings": 16, "stock_contact": camlib::stock_contact::Options::default()},
        "kinematics": fourth_axis(),
    })
}

#[test]
fn an_index_move_into_a_declared_fixture_is_refused_by_name() {
    let clear = Some([20., 0., 150.]);
    // The post starts 24 from the axis: clear of the flat (20), in the way of
    // the corner (28.28).
    let error = run(&face(0, clear, Some(model([24., 30.]))))
        .err()
        .unwrap();
    assert!(
        error.contains("post") && error.contains("@stock") && error.contains("may touch at A"),
        "{error}"
    );
    run(&face(0, clear, Some(model([32., 38.])))).unwrap();
    // A model of another machine is no proof for this one.
    let mut other = model([32., 38.]);
    other["kinematics"]["gauge_mm"] = json!([0., 0., 1.]);
    let error = StreamProducer::new(face(0, clear, Some(other)))
        .err()
        .unwrap();
    assert!(error.contains("kinematics differ"), "{error}");
}

const BLOCK: [Vec3; 2] = [[0.; 3], [40., 40., 20.]];
/// Two setups tilted by asin 0.6 = 36.87 degrees, one toward +X and one toward
/// -Y, each with its origin on the block's top.
fn tilted() -> [WorkFrame; 2] {
    [
        frame([20., 20., 20.], [0.8, 0., -0.6], [0., 1., 0.], [0.6, 0., 0.8]),
        frame([10., 20., 20.], [1., 0., 0.], [0., 0.8, 0.6], [0., -0.6, 0.8]),
    ]
}
/// A 4 mm hole 10 deep along the setup's own axis from the block's top. The
/// top plane cuts the cylinder obliquely through a point of its axis, so its
/// volume is that of a square-ended one: 4 pi * 10.
fn hole() -> Vec<SuppliedMove> {
    path(
        [0., 0., 30.],
        &[
            ([0., 0., 4.], MoveKind::Rapid),
            ([0., 0., -10.], MoveKind::Plunge),
            ([0., 0., 30.], MoveKind::Rapid),
        ],
    )
}

#[test]
fn holes_normal_to_two_compound_angles_are_drilled_in_one_job() {
    let block = stock(BLOCK[0], BLOCK[1], 0.4);
    let start = [0., 0., 30.];
    let rotary = json!({"kinematics": trunnion(), "min_mm": [-200., -200., -200.], "max_mm": [200., 200., 300.]});
    let request = |frame: &WorkFrame, id: &str| {
        json!({"id": id, "frame": frame, "start_mm": start, "gauges_mm": [GAUGE], "rotary": rotary,
            "index_position_mm": [0., 0., 200.]})
    };
    let frames = tilted();
    let chosen = choose(
        &block,
        json!([request(&frames[0], "one"), request(&frames[1], "two")]),
    )
    .unwrap();
    // The cradle tilts by the angle between the tool axis and the part's Z;
    // the table turns the tilt into the cradle's plane: a quarter turn from +X,
    // none or a half turn from -Y.
    let tilt = 0.6_f64.asin();
    for (choice, quarters) in chosen.iter().zip([1., 0.]) {
        let r = choice.rotary.as_ref().unwrap();
        assert!((r.rotary_rad[0].abs() - tilt).abs() < 1e-9, "{r:?}");
        let turn = (r.rotary_rad[1] / FRAC_PI_2).round();
        assert!((r.rotary_rad[1] - turn * FRAC_PI_2).abs() < 1e-9, "{r:?}");
        assert_eq!(turn.rem_euclid(2.), quarters, "{r:?}");
        assert!(r.whole_stock_in_travel);
        assert!(!r.others.is_empty(), "the other tilt is reported");
    }
    assert!(!chosen[0].indexed && chosen[1].indexed);
    // Without room for either tilt it is refused before any motion, and by a
    // machine that cannot make it at all.
    let mut level = rotary.clone();
    level["kinematics"]["joints"][0]["travel_rad"] = json!(deg([-30., 30.]));
    let mut bad = request(&frames[0], "one");
    bad["rotary"] = level;
    let error = choose(&block, json!([bad])).unwrap_err();
    assert!(
        error.contains("setup one") && error.contains("A would be at") && error.contains("travel"),
        "{error}"
    );
    let mut bad = request(&frames[0], "one");
    bad["rotary"]["kinematics"] = fourth_axis();
    let error = choose(&block, json!([bad])).unwrap_err();
    assert!(error.contains("setup one") && error.contains("no angles of A"), "{error}");

    let mut before = None;
    for (k, f) in frames.iter().enumerate() {
        let mut m = manifest(&block, f, start, json!([tool("mill4", 4., true)]));
        m.operations = vec![supplied("hole", "mill4", 30., hole())];
        check(&mut m, contact());
        m.indexed.as_mut().unwrap().stock_before = before.take();
        let ran = run(&m).unwrap();
        // The rapid out runs back up the hole the tool has just cut.
        for c in &ran.checks {
            assert_eq!(c.motion_status(), Some(Status::Clear), "hole {k}: {c:?}");
        }
        let cut = (k + 1) as f64 * 40. * PI;
        let v = ran.stock().volume();
        assert!(
            v.remaining_lower_mm3 <= 32_000. - cut && 32_000. - cut <= v.remaining_upper_mm3,
            "hole {k}: {v:?}"
        );
        assert!(
            v.removed_lower_mm3 > 0.4 * cut && v.removed_upper_mm3 < 2. * cut,
            "hole {k}: {v:?}"
        );
        // Half way down the first hole's axis: (20, 20, 20) - 5 (0.6, 0, 0.8).
        let inside = possible(ran.stock(), 1, [17., 0., 16.]);
        assert!(
            inside.iter().all(|s| s[1] < 20. || s[0] > 20.),
            "{inside:?}"
        );
        before = Some(ran.carried());
    }
}

/// A pocket over `x` by `y` from the setup's own planner, two levels of 1.5 mm
/// down to `floor`.
fn pocket(x: [f64; 2], y: [f64; 2], floor: f64) -> Operation {
    serde_json::from_value(json!({
        "kind": "pocket", "id": "op", "tool": "mill6", "top_z_mm": floor + 3., "floor_z_mm": floor,
        "stepdown_mm": 1.5, "stepover_mm": 2.5, "radial_allowance_mm": 0., "bottom_allowance_mm": 0.,
        "feed_mm_min": 600., "plunge_mm_min": 150., "spindle_rpm": 8000., "work_offset": 1, "tool_number": 1,
        "length_register": 1, "coolant": "off", "clearance_z_mm": floor + 13., "tolerance_mm": 1e-5,
        "region": {"version": 1, "units": "mm", "name": "area", "boundary_error_mm": 0., "components": [{"outer":
            {"vertices": [[x[0], y[0], 0.], [x[1], y[0], 0.], [x[1], y[1], 0.], [x[0], y[1], 0.]]}, "holes": []}]},
    }))
    .unwrap()
}
#[test]
fn planned_pockets_run_clear_whichever_way_the_setup_faces() {
    let tools = json!([tool("mill6", 6., true)]);
    // In a side of the bar, beside walls: the tool is fed out of the cut to
    // the face, level with the stock round it, and leaves from there at rapid.
    let bar = stock(BAR[0], BAR[1], 0.5);
    let mut side = manifest(&bar, &faces()[1], [20., 0., 40.], tools.clone());
    side.operations = vec![pocket([10., 30.], [-6., 6.], 17.)];
    let cut = (20. * 12. - (4. - PI) * 9.) * 3.;
    // Along the block's edge at +X, Z 20, 3 mm down the setup's own axis: it
    // cuts the top 4 mm from its zero and the side 2.25 mm, so a wedge 6.25
    // wide and 3 high over the 40 mm of the edge. The pocket goes past it all
    // round, and is left straight up from its floor.
    let block = stock(BLOCK[0], BLOCK[1], 0.5);
    let edge = frame([38.2, 20., 17.6], [0.8, 0., -0.6], [0., 1., 0.], [0.6, 0., 0.8]);
    let mut flat = manifest(&block, &edge, [0., 0., 40.], tools);
    flat.operations = vec![pocket([-8., 6.], [-24., 24.], 0.)];
    for (what, mut m, whole, cut, top) in [
        ("side", side, 64_000., cut, 20.),
        ("flat", flat, 32_000., 6.25 * 3. / 2. * 40., 3.),
    ] {
        check(&mut m, contact());
        // The straight ways up: whether each is a rapid, and its two heights.
        let lifts = |ran: &Ran| -> Vec<(bool, [f64; 2])> {
            let up = |m: &Motion| (m.kind == MoveKind::Rapid, [m.curve.start()[2], m.curve.end()[2]]);
            ran.motions
                .iter()
                .map(up)
                .filter(|(_, [from, to])| to > from)
                .collect()
        };
        // A manifest that does not ask for it keeps every retract at feed, to
        // the clearance 10 mm over the stock: out of the first level, 1.5 mm
        // down, and out of the second, 3 mm down.
        let fed = lifts(&run(&m).unwrap_or_else(|e| panic!("{what}: {e}")));
        assert!(fed.len() >= 2, "{what}: {fed:?}");
        for (rapid, [from, to]) in &fed {
            assert!(!rapid && (to - (top + 10.)).abs() < 1e-9, "{what}: {fed:?}");
            let level = [1.5, 3.].iter().any(|d| (from - (top - d)).abs() < 1e-9);
            assert!(level, "{what}: {fed:?}");
        }
        // Every job from Python does ask: the tool is fed past the stock
        // beside it, never further than the stock's top, and goes the 10 mm
        // from there at rapid.
        m.rapid_retracts = true;
        let ran = run(&m).unwrap_or_else(|e| panic!("{what}: {e}"));
        let split = lifts(&ran);
        let rapids = split.iter().filter(|(rapid, _)| *rapid).count();
        assert_eq!(rapids, fed.len(), "{what}: {split:?}");
        for (rapid, [from, to]) in &split {
            if *rapid {
                assert!((to - (top + 10.)).abs() < 1e-9, "{what}: {split:?}");
                assert!(*from <= top + 1e-5, "{what}: {split:?}");
            } else {
                assert!(*to <= top + 1e-5, "{what}: {split:?}");
            }
        }
        for (c, m) in ran.checks.iter().zip(&ran.motions) {
            assert_eq!(c.motion_status(), Some(Status::Clear), "{what} {m:?}: {c:?}");
        }
        let v = ran.stock().volume();
        assert!(
            v.remaining_lower_mm3 <= whole - cut && whole - cut <= v.remaining_upper_mm3,
            "{what}: {v:?}"
        );
    }
}

#[test]
fn a_tool_leaves_at_rapid_from_where_its_cut_left_it() {
    // A slot 6 mm deep in a side of the bar, whose face is 20 up.
    let bar = stock(BAR[0], BAR[1], 0.5);
    let start = [20., 0., 40.];
    let mut m = manifest(&bar, &faces()[1], start, json!([tool("mill6", 6., true)]));
    check(&mut m, contact());
    let binding = Binding::new(&m).unwrap();
    let mut p = StreamProducer::new(m).unwrap();
    let mut at = start;
    let mut id = 0;
    let mut status = |kind, end| {
        id += 1;
        let m = motion(id, kind, at, end, AxisLaw::Fixed);
        at = end;
        let (_, record) = p
            .push_checked_motion(m.clone(), DEFAULT_FRAME_LIMIT, &NONE)
            .unwrap();
        let record = binding.decode(&record.unwrap(), id, Some(&m)).unwrap();
        record.check.motion_status()
    };
    let clear = Some(Status::Clear);
    assert_eq!(status(MoveKind::Plunge, [20., 0., 14.]), clear);
    assert_eq!(status(MoveKind::Cut, [30., 0., 14.]), clear);
    // Fed to the face, the tool stands level with the stock beside it: above
    // it is nothing.
    assert_eq!(status(MoveKind::Retract, [30., 0., 20.]), clear);
    assert_eq!(status(MoveKind::Rapid, [30., 0., 40.]), clear);
    // Beside the slot the same height was reached by no cut, and a millimetre
    // lower is the bar.
    assert_eq!(status(MoveKind::Rapid, [30., 6., 40.]), clear);
    assert_ne!(status(MoveKind::Rapid, [30., 6., 19.]), clear);
}

#[test]
fn a_later_setup_plans_on_what_the_first_one_cut() {
    let bar = stock(BAR[0], BAR[1], 0.5);
    let tools = json!([tool("mill6", 6., true), tool("ring6", 6., false)]);
    // From the top, along the -Y edge: Y -20 to -17, Z 15 to 20 is gone.
    let top = faces()[0].clone();
    let start = [-5., -20., 25.];
    let mut first = manifest(&bar, &top, start, tools.clone());
    let edge = path(
        start,
        &[
            ([-5., -20., 15.], MoveKind::Plunge),
            ([45., -20., 15.], MoveKind::Cut),
            ([45., -20., 25.], MoveKind::Retract),
        ],
    );
    first.operations = vec![supplied("edge", "mill6", 25., edge)];
    check(&mut first, contact());
    let carried = run(&first).unwrap().carried();

    // From -Y that edge is a step 17 high instead of 20, where the setup's Y
    // (the part's Z) is 15 to 20.
    let side = faces()[1].clone();
    let start = [20., 19., 25.];
    let mut second = manifest(&bar, &side, start, tools);
    second.indexed.as_mut().unwrap().stock_before = Some(carried);
    let seen = StreamProducer::new(second.clone()).unwrap();
    let height = |xy: [f64; 2]| seen.stock().unwrap().top_under_disk(xy, 0.1);
    assert!((height([20., 17.6]) - 17.).abs() < 1e-4);
    assert_eq!(height([20., 10.]), 20.);
    // A cutter that cannot plunge may only descend where nothing stands: over
    // the step (Y 16 to 22) to 17.5 it can, and on a whole bar it cannot.
    let into_step = path(
        start,
        &[
            ([20., 19., 17.5], MoveKind::Plunge),
            ([30., 19., 17.5], MoveKind::Cut),
            ([30., 19., 25.], MoveKind::Retract),
        ],
    );
    second.operations = vec![supplied("rest", "ring6", 25., into_step)];
    check(&mut second, contact());
    run(&second).unwrap();
    second.indexed.as_mut().unwrap().stock_before = None;
    assert!(run(&second).is_err());
}

/// What a setup emptied goes with its stock to the ones after it (#736): the
/// setup that looks the same way knows it, one that looks from another side
/// hands it on, and it is held to the stock it came with.
#[test]
fn a_later_setup_knows_what_the_same_view_emptied() {
    for turn in [0, 1] {
        let m = face(turn, None, None);
        let ran = run(&m).unwrap();
        let carried = ran.receiver.carried().unwrap();
        let seen_as = &faces()[turn];
        assert!(carried.emptied.iter().any(|e| e.frame == *seen_as));
        assert_eq!(carried.rays, ran.carried().rays);
        let wire = serde_json::to_string(&carried).unwrap();
        assert_eq!(
            serde_json::from_str::<CarriedStock>(&wire).unwrap(),
            carried
        );

        // Through a setup from another side that cuts nothing there.
        let mut next = face(turn + 1, None, None);
        next.indexed.as_mut().unwrap().stock_before = Some(carried.clone());
        let after = run(&next).unwrap().receiver.carried().unwrap();
        let kept = |c: &CarriedStock| {
            let own = c.emptied.iter().find(|e| e.frame == *seen_as);
            own.unwrap().passes.clone()
        };
        assert_eq!(kept(&after), kept(&carried));
        assert!(after.emptied.len() > carried.emptied.len());

        // Damaged, or put beside another stock: refused.
        let spec = ran.stock().spec();
        assert!(carried.restore(spec).is_ok() && after.restore(spec).is_ok());
        let mut other = carried.clone();
        other.rays = after.rays.clone();
        assert!(other.restore(spec).is_err());
        let mut fewer = carried.clone();
        fewer.emptied.pop();
        assert!(fewer.restore(spec).is_err());
        let mut bare = carried.clone();
        bare.digest = None;
        assert!(bare.restore(spec).is_err());
        let mut cut = carried.clone();
        let short = &kept(&carried)[..40];
        cut.emptied[0].passes = short.into();
        assert!(cut.restore(spec).is_err());
        // Without the record the cells alone speak, as ever.
        bare.emptied.clear();
        assert!(bare.restore(spec).is_ok());
    }
}

#[test]
fn a_carried_stock_is_the_same_to_the_last_bit() {
    let m = face(0, None, None);
    let ran = run(&m).unwrap();
    let carried = ran.carried();
    let wire: CarriedStock =
        serde_json::from_str(&serde_json::to_string(&carried).unwrap()).unwrap();
    let spec = ran.stock().spec();
    let back = wire.restore(spec).unwrap();
    for a in 0..3 {
        assert_eq!(back.rays(a), ran.stock().rays(a));
    }
    assert_eq!((back.generation(), back.spec()), (0, spec));
    // On another grid, cut short, or with a digit that is none: refused.
    let mut coarse = spec.clone();
    coarse.cell_size_mm = 1.;
    assert!(carried.restore(&coarse).is_err());
    let text = carried.rays.to_string();
    for bad in [text[..text.len() - 2].to_string(), text.replacen('0', "g", 1), format!("{text}00")] {
        assert!(CarriedStock {
                rays: bad.into(),
                emptied: vec![],
                digest: None,
            }
            .restore(spec)
            .is_err());
    }
}

/// Deeper than the flutes, resumed between the levels: what the first emptied
/// is in the checkpoint of a run on solid stock too (#739).
#[test]
fn a_resumed_run_still_knows_what_it_emptied() {
    let bar = stock(BAR[0], BAR[1], 0.5);
    let mut short = tool("mill6", 6., true);
    short["cutter"]["cutting_length_mm"] = json!(10.);
    let up = AxisLaw::Fixed;
    // The slot's walls stand in the middle of cells.
    let at = |x: f64, z: f64| [x, 0.2, z];
    let moves = [
        motion(1, MoveKind::Plunge, at(10., 25.), at(10., 12.), up),
        motion(2, MoveKind::Cut, at(10., 12.), at(30., 12.), up),
        motion(3, MoveKind::Plunge, at(30., 12.), at(30., 4.), up),
        motion(4, MoveKind::Cut, at(30., 4.), at(10., 4.), up),
        motion(5, MoveKind::Retract, at(10., 4.), at(10., 25.), up),
    ];
    let mut plain = manifest(&bar, &faces()[0], at(10., 25.), json!([short.clone()]));
    plain.indexed = None;
    let setups = [0, 1].map(|k| manifest(&bar, &faces()[k], at(10., 25.), json!([short.clone()])));
    for m in std::iter::once(plain).chain(setups) {
        let push = |p: &mut StreamProducer, m: &Motion| p.push_motion(m.clone(), DEFAULT_FRAME_LIMIT, &NONE);
        let mut whole = StreamProducer::new(m.clone()).unwrap();
        let mut seen = StreamReceiver::new(m.clone()).unwrap();
        for m in &moves[..2] {
            let frame = push(&mut whole, m).unwrap();
            seen.accept(&frame, DEFAULT_FRAME_LIMIT).unwrap();
        }
        let kept = whole.checkpoint(CHECKPOINT_FRAME_LIMIT).unwrap();
        let mut resumed = StreamProducer::from_checkpoint(m.clone(), &kept, CHECKPOINT_FRAME_LIMIT).unwrap();
        // Kept again before anything else is cut, it is the same.
        assert_eq!(resumed.checkpoint(CHECKPOINT_FRAME_LIMIT).unwrap(), kept);
        for m in &moves[2..] {
            assert_eq!(push(&mut whole, m).unwrap(), push(&mut resumed, m).unwrap());
        }
        assert_eq!(whole.finish(DEFAULT_FRAME_LIMIT).unwrap(), resumed.finish(DEFAULT_FRAME_LIMIT).unwrap());
        // One who only watched keeps the stock: its cells alone do not show
        // the shank clear between the walls.
        let bare = seen.checkpoint(CHECKPOINT_FRAME_LIMIT).unwrap();
        assert!(bare.len() < kept.len());
        let mut resumed = StreamProducer::from_checkpoint(m.clone(), &bare, CHECKPOINT_FRAME_LIMIT).unwrap();
        assert!(moves[2..].iter().any(|m| push(&mut resumed, m).is_err()));
    }
}

/// The same cut, an arc included, on each of a cube's four sides: the stock
/// is symmetric, so each removes the same bounds.
#[test]
fn a_cut_is_the_same_whichever_way_the_setup_faces() {
    let cube = stock([-20.; 3], [20.; 3], 0.5);
    let mut volumes = vec![];
    for f in faces() {
        let mut m = manifest(&cube, &f, [-8.1, 5.1, 25.], json!([tool("mill6", 6., true)]));
        m.operations = vec![];
        let mut p = StreamProducer::new(m).unwrap();
        let up = AxisLaw::Fixed;
        let (a, b) = ([-8.1, 5.1, 14.2], [2.1, 5.1, 14.2]);
        p.push_motion(motion(1, MoveKind::Plunge, [-8.1, 5.1, 25.], a, up), DEFAULT_FRAME_LIMIT, &NONE)
            .unwrap();
        p.push_motion(motion(2, MoveKind::Cut, a, b, up), DEFAULT_FRAME_LIMIT, &NONE)
            .unwrap();
        // A quarter circle to the right round (2.1, -1.9).
        let mut arc = motion(3, MoveKind::Cut, b, [9.1, -1.9, 14.2], up);
        arc.curve = Curve::Arc {
            start: b,
            end: [9.1, -1.9, 14.2],
            center: [2.1, -1.9, 14.2],
            plane: Plane::Xy,
            sweep_rad: -FRAC_PI_2,
        };
        p.push_motion(arc, DEFAULT_FRAME_LIMIT, &NONE).unwrap();
        // The setup's own view follows its cuts: the slot's floor.
        let floor = p.stock().unwrap().top_under_disk([-3.2, 5.2], 0.1);
        assert!((floor - 14.2).abs() < 1e-4, "{floor}");
        let v = p.run_stock().dexel().unwrap().volume();
        let mut grids = v.grids_mm3.to_vec();
        grids.sort_by(|a, b| a[0].total_cmp(&b[0]));
        volumes.push(grids);
    }
    // The upright setup may take another of the kernel's equal ways, whose
    // bounds differ by a cell here and there.
    for (i, other) in volumes.iter().enumerate() {
        for (a, b) in volumes[1].iter().flatten().zip(other.iter().flatten()) {
            let room = if i == 0 { 0.002 * a } else { 1e-3 };
            assert!((a - b).abs() < room, "{volumes:?}");
        }
    }
}

/// The second setup of the tilted block, given its moves: a slot, then the
/// tool leans over in the air and back.
fn given_moves() -> (StreamManifest, Vec<Motion>) {
    let block = stock(BLOCK[0], BLOCK[1], 1.);
    let frames = tilted();
    let mut first = manifest(&block, &frames[0], [0., 0., 30.], json!([tool("mill6", 6., true)]));
    first.operations = vec![supplied("hole", "mill6", 30., hole())];
    check(&mut first, contact());
    let carried = run(&first).unwrap().carried();
    let mut m = manifest(&block, &frames[1], [0., 0., 30.], json!([tool("mill6", 6., true)]));
    m.indexed.as_mut().unwrap().stock_before = Some(carried);
    let lean = AxisLaw::Turn {
        start: [0., 0., 1.],
        about: [1., 0., 0.],
        angle_rad: 0.3,
    };
    let (s, c) = 0.3_f64.sin_cos();
    let back = AxisLaw::Turn {
        start: [0., -s, c],
        about: [1., 0., 0.],
        angle_rad: -0.3,
    };
    let up = AxisLaw::Fixed;
    let moves = vec![
        motion(1, MoveKind::Plunge, [0., 0., 30.], [0., 0., -4.], up),
        motion(2, MoveKind::Cut, [0., 0., -4.], [12., 0., -4.], up),
        motion(3, MoveKind::Retract, [12., 0., -4.], [12., 0., 30.], up),
        motion(4, MoveKind::Rapid, [12., 0., 30.], [12., 0., 30.], lean),
        motion(5, MoveKind::Rapid, [12., 0., 30.], [6., 0., 32.], back),
        motion(6, MoveKind::Plunge, [6., 0., 32.], [6., 0., -6.], up),
    ];
    (m, moves)
}

#[test]
fn a_checkpoint_in_the_second_setup_resumes_to_the_same_stock() {
    let (m, moves) = given_moves();
    let mut producer = StreamProducer::new(m.clone()).unwrap();
    let (mut frames, mut checkpoints) = (vec![], vec![]);
    for motion in &moves {
        frames.push(
            producer
                .push_motion(motion.clone(), DEFAULT_FRAME_LIMIT, &NONE)
                .unwrap(),
        );
        checkpoints.push(producer.checkpoint(CHECKPOINT_FRAME_LIMIT).unwrap());
    }
    let end = producer.run_stock().dexel().unwrap();
    // After the second move, and after the fourth, with the tool leaning.
    for at in [2, 4] {
        let kept = &checkpoints[at - 1];
        let mut resumed =
            StreamProducer::from_checkpoint(m.clone(), kept, CHECKPOINT_FRAME_LIMIT).unwrap();
        let mut receiver =
            StreamReceiver::from_checkpoint(m.clone(), kept, CHECKPOINT_FRAME_LIMIT).unwrap();
        let axis = receiver.tool_axis();
        let leaning = if at == 4 { [0., -(0.3_f64.sin()), 0.3_f64.cos()] } else { [0., 0., 1.] };
        assert!(close(axis, leaning), "{axis:?}");
        for (motion, frame) in moves.iter().zip(&frames).skip(at) {
            let again = resumed
                .push_motion(motion.clone(), DEFAULT_FRAME_LIMIT, &NONE)
                .unwrap();
            assert_eq!(&again, frame);
            receiver.accept(frame, DEFAULT_FRAME_LIMIT).unwrap();
        }
        for a in 0..3 {
            assert_eq!(resumed.run_stock().dexel().unwrap().rays(a), end.rays(a));
            assert_eq!(receiver.run_stock().dexel().unwrap().rays(a), end.rays(a));
        }
    }
    // It is the second setup's: the first's stock is in it, so a checkpoint
    // does not restore on a run that starts from the whole block.
    let mut whole = m.clone();
    whole.indexed.as_mut().unwrap().stock_before = None;
    assert!(
        StreamReceiver::from_checkpoint(whole, &checkpoints[1], CHECKPOINT_FRAME_LIMIT).is_err()
    );
}

#[test]
fn a_partial_move_is_shown_in_the_part() {
    let (m, moves) = given_moves();
    let mut producer = StreamProducer::new(m).unwrap();
    producer
        .push_motion(moves[0].clone(), DEFAULT_FRAME_LIMIT, &NONE)
        .unwrap();
    let mut receiver = StreamReceiver::new(producer.manifest().clone()).unwrap();
    let mut again = StreamProducer::new(producer.manifest().clone()).unwrap();
    let frame = again
        .push_motion(moves[0].clone(), DEFAULT_FRAME_LIMIT, &NONE)
        .unwrap();
    receiver.accept(&frame, DEFAULT_FRAME_LIMIT).unwrap();
    let left = |f: f64| {
        receiver
            .preview_dexel(&moves[1], f, &NONE)
            .unwrap()
            .volume()
            .remaining_upper_mm3
    };
    let start = receiver.run_stock().dexel().unwrap().volume();
    assert_eq!(left(0.), start.remaining_upper_mm3);
    assert!(left(1.) < left(0.5) && left(0.5) < left(0.));
    // The receiver has the stock, not the setup's planning view.
    assert!(receiver.stock().unwrap_err().contains("producer"));
}

#[test]
fn every_axis_law_goes_over_the_wire() {
    let mut m = face(0, None, None);
    m.operations = vec![];
    m.verification = None;
    m.initial_position_mm = [20., 0., 80.];
    let quarter = deg([90., 0.]);
    let laws = [
        AxisLaw::Joints {
            from_rad: [0.; 2],
            to_rad: quarter,
        },
        AxisLaw::TipLine {
            from_rad: quarter,
            to_rad: [0.; 2],
        },
        AxisLaw::Turn {
            start: [0., 0., 1.],
            about: [0., 1., 0.],
            angle_rad: 0.25,
        },
    ];
    // Round the bar at 80 from its axis, back by a straight tip line 56.57
    // from it at the nearest, then a lean on the spot.
    let ends = [[20., -80., 0.], [20., 0., 80.], [20., 0., 80.]];
    let mut producer = StreamProducer::new(m.clone()).unwrap();
    let mut at = m.initial_position_mm;
    for (i, (axis, end)) in laws.into_iter().zip(ends).enumerate() {
        let sent = motion(i as u64 + 1, MoveKind::Rapid, at, end, axis);
        let frame = producer
            .push_motion(sent.clone(), DEFAULT_FRAME_LIMIT, &NONE)
            .unwrap();
        let read = decode_dexel_chunk_frame(&m, &frame, DEFAULT_FRAME_LIMIT).unwrap();
        assert_eq!(read.motion, sent);
        at = end;
    }
    // The tool leans now: a move that takes it for upright is refused, and so
    // is one of the joints where no machine is declared.
    let jump = motion(9, MoveKind::Rapid, at, [20., 0., 90.], AxisLaw::Fixed);
    let error = producer
        .push_motion(jump, DEFAULT_FRAME_LIMIT, &NONE)
        .unwrap_err();
    assert!(error.contains("plan the turn between them"), "{error}");
    m.indexed.as_mut().unwrap().machine = None;
    let error = StreamProducer::new(m.clone())
        .unwrap()
        .push_motion(
            motion(1, MoveKind::Rapid, m.initial_position_mm, [20., -80., 0.], laws[0]),
            DEFAULT_FRAME_LIMIT,
            &NONE,
        )
        .unwrap_err();
    assert!(error.contains("kinematics"), "{error}");
}

#[test]
fn a_move_beyond_the_linear_travel_is_refused_by_axis() {
    let mut m = face(0, None, None);
    m.operations = vec![];
    m.verification = None;
    m.initial_position_mm = [20., 0., 80.];
    // The table's X reaches 100: the tip at X 100 is on the limit, inside.
    let mut p = StreamProducer::new(m).unwrap();
    let to = |id, end| motion(id, MoveKind::Rapid, [20., 0., 80.], end, AxisLaw::Fixed);
    let error = p
        .push_motion(to(1, [100.1, 0., 80.]), DEFAULT_FRAME_LIMIT, &NONE)
        .unwrap_err();
    assert!(
        error.contains("machine X at 100.100 mm") && error.contains("A 0.000°"),
        "{error}"
    );
    p.push_motion(to(1, [100., 0., 80.]), DEFAULT_FRAME_LIMIT, &NONE)
        .unwrap();
}

#[test]
fn the_solution_that_keeps_the_setup_inside_the_travel_is_taken() {
    let block = stock(BLOCK[0], BLOCK[1], 1.);
    let ask = |min: Vec3, max: Vec3, extra: Value| {
        let mut rotary = json!({"kinematics": trunnion(), "min_mm": min, "max_mm": max});
        rotary["kinematics"]["prefer"] = json!({"word": "A", "positive": true});
        for (k, v) in extra.as_object().unwrap() {
            rotary[k] = v.clone();
        }
        choose(
            &block,
            json!([{"id": "s", "frame": tilted()[0], "start_mm": [0., 0., 30.], "gauges_mm": [GAUGE],
                "rotary": rotary}]),
        )
        .map(|mut c| c.remove(0).rotary.unwrap())
    };
    let wide = ([-300.; 3], [300.; 3]);
    let preferred = ask(wide.0, wide.1, json!({})).unwrap();
    assert!(preferred.rotary_rad[0] > 0.);
    let other = preferred
        .others
        .iter()
        .find(|o| o.rotary_rad[0] < 0.)
        .unwrap();
    // The start is on the tool axis through (20, 20, 20), 30 out: the part's
    // (38, 20, 44). Turned half round, the two tilts put it at opposite Y.
    let (a, b) = (preferred.linear_mm, other.linear_mm);
    assert!((a[0][1] + b[1][1]).abs() < 1e-9 && (a[1][1] + b[0][1]).abs() < 1e-9);
    // Travel that holds the whole of the other and not of the preferred.
    let (min, max) = ([-300., b[0][1], -300.], [300., b[1][1], 300.]);
    let taken = ask(min, max, json!({})).unwrap();
    assert_eq!(taken.rotary_rad, other.rotary_rad);
    assert!(taken.whole_stock_in_travel);
    let left = taken.others.iter().find(|o| o.rotary_rad == preferred.rotary_rad);
    assert!(left.unwrap().reason.contains("machine Y"), "{taken:?}");
    // Travel that holds neither start: refused, naming the axis.
    let error = ask([-300., 299., -300.], [300., 300., 300.], json!({})).unwrap_err();
    assert!(error.contains("machine Y") && error.contains("outside its travel"), "{error}");
    // A stated solution is taken when it makes the axis, and refused if not.
    let own = ask(wide.0, wide.1, json!({"rotary_rad": other.rotary_rad})).unwrap();
    assert_eq!(own.rotary_rad, other.rotary_rad);
    let error = ask(wide.0, wide.1, json!({"rotary_rad": [0., 0.]})).unwrap_err();
    assert!(error.contains("does not point the tool"), "{error}");
}

/// A fixture beside the tool's tip, in the setup's coordinates: the tool is 70
/// long and stands at (0, 0, 10). Leaning over toward +X it comes down on the
/// clamp at X 30 to 40; leaning the other way it does not.
#[test]
fn a_leaning_tool_is_held_to_the_fixtures() {
    let block = stock([-5., -5., -20.], [5., 5., -10.], 1.);
    let mut m = manifest(
        &block,
        &WorkFrame::identity(),
        [0., 0., 10.],
        json!([tool("mill6", 6., true)]),
    );
    m.indexed = None;
    let clamp = json!({"id": "clamp", "role": "fixture", "z_min_mm": 0., "z_max_mm": 30., "z_error_mm": 0.,
        "footprint": {"version": 1, "units": "mm", "name": "clamp", "boundary_error_mm": 0., "components": [
            {"outer": {"vertices": [[30., -5., 0.], [40., -5., 0.], [40., 5., 0.], [30., 5., 0.]]}}]}});
    let mut config = contact();
    config["scene"] = json!({"scene": {"version": 1, "units": "mm", "id": "vise", "revision": "1",
        "work_to_machine": WorkFrame::identity(), "bodies": [clamp], "machine": null}});
    check(&mut m, config);
    let binding = Binding::new(&m).unwrap();
    for (angle, expected) in [(FRAC_PI_2, Status::Violation), (-FRAC_PI_2, Status::Clear)] {
        let mut p = StreamProducer::new(m.clone()).unwrap();
        let lean = motion(
            1,
            MoveKind::Rapid,
            [0., 0., 10.],
            [0., 0., 10.],
            AxisLaw::Turn {
                start: [0., 0., 1.],
                about: [0., 1., 0.],
                angle_rad: angle,
            },
        );
        let (_, record) = p
            .push_checked_motion(lean.clone(), DEFAULT_FRAME_LIMIT, &NONE)
            .unwrap();
        let bytes = record.unwrap();
        let record = binding.decode(&bytes, 1, Some(&lean)).unwrap();
        assert_eq!(record.check.motion_status(), Some(expected), "{record:?}");
        // The record is of this move, its axis included.
        let mut other = lean;
        other.axis = AxisLaw::Turn {
            start: [0., 0., 1.],
            about: [0., 1., 0.],
            angle_rad: 0.5 * angle,
        };
        assert!(binding.decode(&bytes, 1, Some(&other)).is_err());
    }
}

/// A closed box, twelve facets seen counter-clockwise from outside.
fn solid(lo: Vec3, hi: Vec3) -> Value {
    let c = |i: usize| -> Vec3 {
        std::array::from_fn(|k| if (i >> k) & 1 == 0 { lo[k] } else { hi[k] })
    };
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let facets: Vec<[Vec3; 3]> = quads
        .iter()
        .flat_map(|q| [[c(q[0]), c(q[1]), c(q[2])], [c(q[0]), c(q[2]), c(q[3])]])
        .collect();
    json!({"version": 1, "units": "mm", "triangles": facets, "surface_error_mm": 0., "source": null})
}

#[test]
fn the_finished_part_decides_the_job() {
    // A bar 24 high seen from its -Y side, to be faced to 20: the part keeps
    // Y -10 to 10 of stock that starts at Y -14.
    let bar = stock([0., -14., -10.], [20., 10., 10.], 0.5);
    let side = faces()[1].clone();
    let config = |compare: bool, history: bool| {
        json!({"scene": null, "solid": {"id": "bar", "revision": "1", "surface": solid([0., -10., -10.], [20., 10., 10.]),
            "tolerance_mm": 0.05, "gouge_tolerance_mm": 0.05, "clearance_mm": 0., "max_tests": 1_000_000,
            "compare": compare, "history_proven": history}})
    };
    let faced = |depth: f64, config: Value| {
        let start = [-20., 0., 30.];
        let mut m = manifest(&bar, &side, start, json!([tool("mill30", 30., true)]));
        check(&mut m, config);
        let mut p = StreamProducer::new(m.clone()).unwrap();
        let points = [start, [-20., 0., depth], [40., 0., depth], [40., 0., 30.]];
        for (i, pair) in points.windows(2).enumerate() {
            let mut cut = motion(i as u64 + 1, MoveKind::Cut, pair[0], pair[1], AxisLaw::Fixed);
            cut.tool = "mill30".into();
            p.push_checked_motion(cut, DEFAULT_FRAME_LIMIT, &NONE).unwrap();
        }
        // The run does not end without its check.
        assert!(p.finish(DEFAULT_FRAME_LIMIT).is_err());
        let bytes = p.finish_solid_verification(&NONE).unwrap().unwrap();
        p.finish(DEFAULT_FRAME_LIMIT).unwrap();
        let record = Binding::new(&m).unwrap().decode(&bytes, 3, None).unwrap();
        let Check::Solid { report } = record.check else {
            panic!("not the part's record");
        };
        *report
    };
    let good = faced(10., config(true, true));
    assert_eq!(good.status, Status::Clear, "{good:?}");
    assert_eq!((good.moves.gouges, good.moves.from_completed), (0, 0));
    let s = good.solid.unwrap();
    assert_eq!(s.gouge.assessment, SolidAssessment::WithinTolerance, "{s:?}");
    // One millimetre too deep.
    let deep = faced(9., config(true, true));
    assert_eq!(deep.status, Status::Violation, "{deep:?}");
    // A millimetre left on is stock left, not a cut into the part.
    let proud = faced(11., config(true, false));
    assert_eq!(proud.status, Status::Clear, "{proud:?}");
    assert_eq!(
        proud.solid.unwrap().residual.assessment,
        SolidAssessment::DefiniteExcess
    );
    // An earlier setup of the job is judged by its moves alone.
    let earlier = faced(10., config(false, true));
    assert!(earlier.solid.is_none());
    assert_eq!(earlier.status, Status::Clear, "{earlier:?}");
    // A part that is not in the stock is placed wrong.
    let mut wrong = config(true, true);
    wrong["solid"]["surface"] = solid([0., -10., -10.], [21., 10., 10.]);
    let mut m = manifest(&bar, &side, [0., 0., 30.], json!([tool("mill30", 30., true)]));
    check(&mut m, wrong);
    let error = StreamProducer::new(m).err().unwrap();
    assert!(error.contains("does not lie within the stock"), "{error}");
}

#[test]
fn setups_that_cannot_share_the_stock_are_refused() {
    let bar = stock(BAR[0], BAR[1], 1.);
    let base = || manifest(&bar, &faces()[1], [0., 0., 30.], json!([tool("mill6", 6., true)]));
    let refusal = |m: StreamManifest| StreamProducer::new(m).err().unwrap();
    // A planning grid that misses some of the stock.
    let mut m = base();
    m.indexed.as_mut().unwrap().view.max_mm[2] = 19.;
    assert!(refusal(m).contains("cover the whole stock"));
    // Rotary values that do not make the setup's tool axis.
    let mut m = base();
    m.indexed.as_mut().unwrap().machine = Some(
        serde_json::from_value(json!({"kinematics": fourth_axis(), "min_mm": [-100., -100., 0.],
            "max_mm": [100., 100., 200.], "rotary_rad": [0., 0.]}))
        .unwrap(),
    );
    assert!(refusal(m).contains("does not point the tool"));
    // A height field has one side.
    let mut m = base();
    m.stock = m.indexed.as_ref().unwrap().view.clone().into();
    assert!(refusal(m).contains("share a tri-dexel stock"));
    // An index position is asked for by name when the machine turns.
    let rotary = json!({"kinematics": fourth_axis(), "min_mm": [-100., -100., 0.], "max_mm": [100., 100., 200.]});
    let setups: Vec<Value> = faces()[..2]
        .iter()
        .enumerate()
        .map(|(k, f)| json!({"id": format!("face{k}"), "frame": f, "start_mm": [0., 0., 30.], "gauges_mm": [GAUGE], "rotary": rotary}))
        .collect();
    let error = choose(&bar, json!(setups)).unwrap_err();
    assert!(
        error.contains("setup face1") && error.contains("index_position_mm"),
        "{error}"
    );
}

/// The motions of two setups of one program against the machine's bodies: the
/// first setup's, which end by turning the table, then the second's.
fn through_two_setups(post: [f64; 2], second_start: Vec3) -> Result<camlib::machine::Report, String> {
    let given = |mut m: StreamManifest| {
        // A program read back: its moves are given, not planned.
        m.operations.clear();
        m.verification = None;
        m.indexed.as_mut().unwrap().next = None;
        m
    };
    let first = face(0, Some([20., 0., 150.]), None);
    let ran = run(&first).unwrap();
    let mut second = face(1, None, None);
    second.indexed.as_mut().unwrap().stock_before = Some(ran.carried());
    let then = run(&second).unwrap();
    // The first setup starts with the tip at (10, 0, 25), 70 under the spindle.
    let mut machine = model(post);
    machine["initial_axes_mm"] = json!([10., 0., 95.]);
    let machine: Model = serde_json::from_value(machine).unwrap();
    let definition = json!({"machine": {"frame": WorkFrame::identity(),
        "work_to_machine": WorkFrame::identity(), "work_offset": 1, "kinematics": fourth_axis(),
        "tools": [{"tool": "mill6", "length_register": 1}]}});
    let mut session = Session::new(machine, given(first), &definition, &NONE).unwrap();
    let mut index = 0;
    let mut push = |session: &mut Session, motions: &[Motion]| {
        for motion in motions {
            index += 1;
            let motion = motion.clone();
            session.event(Event::Motion { motion }, index, &NONE).unwrap();
        }
    };
    push(&mut session, &ran.motions);
    let mut second = given(second);
    second.initial_position_mm = second_start;
    session.next_setup(second, &NONE)?;
    push(&mut session, &then.motions);
    let moves = ran.motions.len() + then.motions.len();
    session.finish(moves as u64, &NONE).cloned()
}

#[test]
fn a_program_of_two_setups_is_one_check_of_the_machine() {
    let start = [10., 0., 25.];
    // The bar's corner passes 28.28 from the axis.
    let clear = through_two_setups([32., 38.], start).unwrap();
    assert_eq!(clear.status, Status::Clear, "{clear:?}");
    // Four moves a face, five between them.
    assert_eq!((clear.complete, clear.decoded_motions), (true, 13));
    let hit = through_two_setups([24., 30.], start).unwrap();
    assert_ne!(hit.status, Status::Clear);
    // What the first setup's turn met is still there at the end, once.
    assert_eq!(hit.findings.len(), 1, "{hit:?}");
    assert_eq!(hit.findings[0].bodies, ["post", "@stock"]);
    assert_eq!(hit.findings[0].motion_id, Some(7));
    assert!(hit.complete);
    // The second setup starts where the first one left the machine.
    let error = through_two_setups([32., 38.], [0., 0., 25.]).unwrap_err();
    assert!(error.contains("initial machine axes"), "{error}");
}

#[test]
fn a_hole_read_back_off_the_setups_axis_is_left_the_way_it_was_cut() {
    // The words round the table's angles: the tool stands 1e-5 off the
    // setup's Z, and the hole is along the tool. The rapid out of it runs
    // back up the cut, and the rays decide above the block.
    let block = stock(BLOCK[0], BLOCK[1], 0.4);
    let f = tilted()[0].clone();
    let rotary = json!({"kinematics": trunnion(), "min_mm": [-200., -200., -200.], "max_mm": [200., 200., 300.]});
    let chosen = choose(
        &block,
        json!([{"id": "one", "frame": f, "start_mm": [0., 0., 30.], "gauges_mm": [GAUGE], "rotary": rotary}]),
    )
    .unwrap();
    let solved = chosen[0].rotary.as_ref().unwrap().rotary_rad;
    let machine: Kinematics = serde_json::from_value(trunnion()).unwrap();
    let machine = machine.prepare().unwrap();
    for off in [0., 1e-5] {
        let at = [solved[0] + off, solved[1] - off];
        let part = machine.axis(&at);
        let dot = |e: Vec3| (0..3).map(|k| e[k] * part[k]).sum::<f64>();
        let axis = [dot(f.x), dot(f.y), dot(f.z)];
        // Noise of a rounding, as positions that went through the joints have.
        let along = |t: f64| [axis[0] * t + 3e-13, axis[1] * t - 2e-13, axis[2] * t];
        let mut m = manifest(&block, &f, along(30.), json!([tool("mill6", 4., true)]));
        check(&mut m, contact());
        let setup = m.indexed.as_mut().unwrap();
        let mut given = rotary.clone();
        given["rotary_rad"] = json!(solved);
        setup.machine = Some(serde_json::from_value(given).unwrap());
        setup.start_axis = Some(axis);
        let mut producer = StreamProducer::new(m.clone()).unwrap();
        let binding = Binding::new(&m).unwrap();
        let law = AxisLaw::Joints {
            from_rad: at,
            to_rad: at,
        };
        for (k, (from, to, kind)) in [
            (30., 4., MoveKind::Rapid),
            (4., -4., MoveKind::Plunge),
            (-4., 1., MoveKind::Rapid),
            (1., -3.5, MoveKind::Rapid),
            (-3.5, -10., MoveKind::Plunge),
            (-10., 30., MoveKind::Rapid),
        ]
        .into_iter()
        .enumerate()
        {
            let done = k as u64 + 1;
            let move_ = motion(done, kind, along(from), along(to), law);
            let (_, record) = producer
                .push_checked_motion(move_.clone(), DEFAULT_FRAME_LIMIT, &NONE)
                .unwrap();
            let record = binding.decode(&record.unwrap(), done, Some(&move_)).unwrap();
            assert_eq!(record.check.motion_status(), Some(Status::Clear), "{off} {k}: {record:?}");
        }
    }
}
