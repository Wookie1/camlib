//! Where the time of parallel finishing goes (#39, docs/benchmarks.md):
//!
//!     cargo run --release --example parallel-finish [-- WORKLOAD ...]
//!
//! Each workload is planned and its moves are swept through the stock, move
//! by move, as a run does, with planning and sweeping timed apart. Nothing is
//! encoded and no other process reads the moves, so this is the engine alone:
//!
//! - `roof`, `roof-dense`: the parts of the `parallel` and `parallel-dense`
//!   workloads of `bench/run.py` (16 facets, 0.5 and 0.1 mm stepover);
//! - `waves`: a 100 x 100 mm surface of 200,000 facets, 0.5 mm stepover;
//! - `waves-one-way`: the same with every row entered on its own;
//! - `waves-arcs`: the same with arcs fitted in the rows;
//! - `waves-rest`: rest finishing of the same surface;
//! - `large`: 300 x 200 mm, 480,000 facets, 0.25 mm stepover (800 rows). Not
//!   run unless named: it takes minutes on the first release.
//!
//! One JSON object a line. `moves_sha256`, `stock_sha256` and `report_sha256`
//! are over the moves, the stock left and the report, bit for bit: between two
//! commits they must be the same, whatever the time does. The report's `work`
//! is given beside them and not counted in: it says how many index nodes and
//! facets were looked at, which is what a faster index lowers.
//!
//! With `--features profile-planning` each line is followed by the spans of
//! `camlib::planning_profile` (docs/benchmarks.md says how to read them).
use camlib::{
    finishing::{ParallelOperation, ParallelPlan},
    motion::Vec3,
    stock::{Stock, StockSpec, SweepOptions},
    surface::SurfaceMesh,
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};
use sha2::{Digest, Sha256};
use std::{sync::atomic::AtomicBool, time::Instant};

struct Workload {
    name: &'static str,
    triangles: Vec<[Vec3; 3]>,
    /// The stock's far corner; the near one is the origin.
    stock: Vec3,
    cell: f64,
    diameter: f64,
    stepover: f64,
    options: &'static [&'static str],
    /// The stock is first cut to this far above the surface.
    roughed: Option<f64>,
}

fn roof() -> Vec<[Vec3; 3]> {
    let (a, b, c) = ([0., 4.], [12., 8.], [24., 4.]);
    let at = |p: [f64; 2], y: f64| [p[0], y, p[1]];
    let mut t = vec![];
    // Two slopes, two walls and the bottom, then the gables.
    for (p, q) in [
        (a, b),
        (b, c),
        ([0., 0.], a),
        (c, [24., 0.]),
        ([24., 0.], [0., 0.]),
    ] {
        t.push([at(p, 0.), at(q, 0.), at(q, 16.)]);
        t.push([at(p, 0.), at(q, 16.), at(p, 16.)]);
    }
    for y in [0., 16.] {
        t.push([at(a, y), at(c, y), at(b, y)]);
        t.push([at(a, y), at([0., 0.], y), at(c, y)]);
        t.push([at([0., 0.], y), at([24., 0.], y), at(c, y)]);
    }
    t
}

fn wave(x: f64, y: f64) -> f64 {
    let (sx, _) = metallic::sincos(x / 7.);
    let (_, cy) = metallic::sincos(y / 9.);
    let (sd, _) = metallic::sincos((x + 2. * y) / 23.);
    10. + 2.5 * sx * cy + 1.5 * sd
}

/// The top of a wavy block as `nx` x `ny` squares of two facets each.
fn waves(size: [f64; 2], nx: usize, ny: usize) -> Vec<[Vec3; 3]> {
    let at = |i: usize, j: usize| {
        let (x, y) = (
            size[0] * i as f64 / nx as f64,
            size[1] * j as f64 / ny as f64,
        );
        [x, y, wave(x, y)]
    };
    let mut t = Vec::with_capacity(2 * nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            t.push([a, b, c]);
            t.push([a, c, d]);
        }
    }
    t
}

fn workload(name: &str) -> Workload {
    let waves100 = |name, options, roughed| Workload {
        name,
        triangles: waves([100., 100.], 316, 316),
        stock: [100., 100., 15.],
        cell: 0.5,
        diameter: 6.,
        stepover: 0.5,
        options,
        roughed,
    };
    let roof = |name, stepover| Workload {
        name,
        triangles: roof(),
        stock: [24., 16., 10.],
        cell: 0.25,
        diameter: 4.,
        stepover,
        options: &[],
        roughed: None,
    };
    match name {
        "roof" => roof("roof", 0.5),
        "roof-dense" => roof("roof-dense", 0.1),
        "waves" => waves100("waves", &[], None),
        "waves-one-way" => waves100("waves-one-way", &["one_way"], None),
        "waves-arcs" => waves100("waves-arcs", &["fit_arcs"], None),
        "waves-rest" => waves100("waves-rest", &["rest"], Some(0.5)),
        "large" => Workload {
            name: "large",
            triangles: waves([300., 200.], 600, 400),
            stock: [300., 200., 15.],
            cell: 0.5,
            diameter: 6.,
            stepover: 0.25,
            options: &[],
            roughed: None,
        },
        other => panic!("no workload {other:?}: see the head of bench/parallel_finish.rs"),
    }
}

fn hex(bytes: impl AsRef<[u8]>) -> String {
    bytes.as_ref().iter().map(|b| format!("{b:02x}")).collect()
}

fn run(w: Workload) -> serde_json::Value {
    let never = AtomicBool::new(false);
    let assembly = ToolAssembly {
        id: "ball".into(),
        cutter: Cutter {
            id: "ball-end".into(),
            name: String::new(),
            shape: CutterShape::Ball,
            diameter_mm: w.diameter,
            cutting_length_mm: 20.,
            overall_length_mm: 60.,
            shank_diameter_mm: w.diameter,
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
    };
    let facets = w.triangles.len();
    let surface = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: w.triangles.into(),
        surface_error_mm: 1e-6,
        source: serde_json::Value::Null,
    };
    let clearance = w.stock[2] + 2.;
    let mut settings = serde_json::json!({
        "id": "finish", "tool": "ball", "surface": surface, "floor_z_mm": 0.,
        "stepover_mm": w.stepover, "clearance_z_mm": clearance, "stock_to_leave_mm": 0.,
        "path_error_mm": 0.005, "safety_margin_mm": 0.005, "entry_air_gap_mm": 0.5,
        "feed_mm_min": 600., "plunge_mm_min": 150., "tolerance_mm": 1e-5,
        "spindle_rpm": 12000., "work_offset": 1, "tool_number": 1, "length_register": 1,
        "coolant": "off"
    });
    for option in w.options {
        match *option {
            "rest" => settings["rest_threshold_mm"] = 0.1.into(),
            flag => settings[flag] = true.into(),
        }
    }
    let op: ParallelOperation = serde_json::from_value(settings).unwrap();
    let spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0.; 3],
        max_mm: w.stock,
        cell_size_mm: w.cell,
        max_cells: 100_000_000,
    };
    let mut stock = Stock::new(spec).unwrap();
    if let Some(above) = w.roughed {
        let mut snapshot = stock.snapshot();
        for (i, cell) in snapshot.cells.iter_mut().enumerate() {
            let c = stock.cell_center(i).unwrap();
            let z = (wave(c[0], c[1]) + above).min(w.stock[2]);
            (cell.lower_mm, cell.upper_mm) = (z, z);
        }
        stock = Stock::from_snapshot(snapshot).unwrap();
    }
    let tool = assembly.prepare().unwrap();
    let options = SweepOptions::default();
    let started = Instant::now();
    let mut plan =
        ParallelPlan::prepare_with_stock(op, &assembly, &stock, [0., 0., clearance], 1, &never)
            .unwrap();
    let prepare = started.elapsed().as_secs_f64();
    let (mut planning, mut sweeping, mut first) = (0., 0., None::<f64>);
    let (mut moves, mut cells) = (0u64, 0u64);
    let mut path = Sha256::new();
    loop {
        let started = Instant::now();
        let motion = plan.next_motion_with_stock(&stock, &never).unwrap();
        planning += started.elapsed().as_secs_f64();
        first = first.or(Some(planning));
        let Some(motion) = motion else { break };
        moves += 1;
        path.update(serde_json::to_vec(&motion).unwrap());
        let started = Instant::now();
        let delta = stock
            .preview_sweep(&tool, &motion, 1., options, &never)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        sweeping += started.elapsed().as_secs_f64();
        cells += delta.stats().visited_cells;
    }
    plan.finish_report(&never).unwrap();
    let mut left = Sha256::new();
    for cell in stock.cells() {
        left.update(cell.lower_mm.to_bits().to_le_bytes());
        left.update(cell.upper_mm.to_bits().to_le_bytes());
    }
    let mut report = serde_json::to_value(plan.report()).unwrap();
    let work = report["work"].take();
    serde_json::json!({
        "workload": w.name, "facets": facets, "moves": moves,
        "prepare_seconds": prepare, "planning_seconds": planning,
        "sweep_seconds": sweeping, "first_move_seconds": first,
        "planning_us_per_move": 1e6 * planning / moves as f64,
        "sweep_us_per_move": 1e6 * sweeping / moves as f64,
        "cells_visited": cells, "work": work,
        "moves_sha256": hex(path.finalize()), "stock_sha256": hex(left.finalize()),
        "report_sha256": hex(Sha256::digest(serde_json::to_vec(&report).unwrap())),
    })
}

fn main() {
    let mut names: Vec<String> = std::env::args().skip(1).collect();
    if names.is_empty() {
        names = [
            "roof",
            "roof-dense",
            "waves",
            "waves-one-way",
            "waves-arcs",
            "waves-rest",
        ]
        .map(String::from)
        .to_vec();
    }
    for name in &names {
        #[cfg(feature = "profile-planning")]
        let line = {
            let (line, spans) = camlib::planning_profile::capture(|| run(workload(name)));
            format!("{line}\n{}", serde_json::to_string(&spans).unwrap())
        };
        #[cfg(not(feature = "profile-planning"))]
        let line = run(workload(name));
        println!("{line}");
    }
}
