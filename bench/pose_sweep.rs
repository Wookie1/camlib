//! Time of the tri-dexel sweep for a tool with any axis (docs/benchmarks.md):
//!
//!     cargo run --release --example pose-sweep [-- moves cell_mm]
//!
//! Each workload cuts a 60 x 60 x 20 mm block with short moves, one after the
//! other, preview and commit, as a run does:
//!
//! - `upright-ball`, `upright-flat`: the tool along +Z on the kernel for the
//!   stock's own axes, the yardstick;
//! - `oblique-ball`, `oblique-flat`: the same passes in a setup leaning by 20
//!   degrees, one axis throughout (3+2 work);
//! - `turning-ball`: a finishing raster with the axis turning by up to about
//!   a degree a move (5-axis work);
//! - `turning-flat`: a wall cut by the flank with the axis turning.
//!
//! One JSON object a line: the seconds, moves and rays looked at and changed,
//! and the bounds on what was removed, which must not change with the time.
use camlib::{
    dexel::*,
    kinematics::{PoseMove, turn_between},
    motion::*,
    stock::SweepOptions,
    tool::*,
};
use std::time::Instant;

fn tool(shape: CutterShape, diameter: f64) -> PreparedAssembly {
    ToolAssembly {
        id: "t".into(),
        cutter: Cutter {
            id: "cutter".into(),
            name: String::new(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: 25.,
            overall_length_mm: 75.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 45.,
        gauge_length_mm: 100.,
        holders: vec![HolderSection {
            z_min_mm: 45.,
            z_max_mm: 100.,
            radius_min_mm: 15.,
            radius_max_mm: 20.,
        }],
    }
    .prepare()
    .unwrap()
}

fn unit(v: Vec3) -> Vec3 {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    v.map(|x| x / n)
}

/// Tip and axis along a raster over the block, `step` mm a move.
fn raster(moves: usize, step: f64, row: f64, lean: f64) -> Vec<(Vec3, Vec3)> {
    let across = (64. / step) as usize;
    (0..=moves)
        .map(|i| {
            let (r, k) = (i / across, i % across);
            let along = k as f64 * step;
            let x = -2. + if r % 2 == 0 { along } else { 64. - along };
            let y = (r as f64 * row) % 60.;
            let (sx, cx) = metallic::sincos(x / 9.);
            let (sy, cy) = metallic::sincos(y / 11.);
            (
                [x, y, 17. + 0.8 * sx * cy],
                unit([lean * cx, lean * sy, 1.]),
            )
        })
        .collect()
}

fn main() {
    let mut args = std::env::args().skip(1);
    let moves: usize = args.next().map_or(4000, |a| a.parse().unwrap());
    let cell: f64 = args.next().map_or(0.25, |a| a.parse().unwrap());
    let options = SweepOptions::default();
    let (ball, flat) = (tool(CutterShape::Ball, 6.), tool(CutterShape::Flat, 8.));
    let upright = WorkFrame::identity();
    let (sin, cos) = metallic::sincos(20f64.to_radians());
    // The setup leans about Y through the middle of the block's top.
    let leaning = WorkFrame {
        origin_mm: [30. - 30. * cos - 20. * sin, 0., 20. + 30. * sin - 20. * cos],
        x: [cos, 0., -sin],
        y: [0., 1., 0.],
        z: [sin, 0., cos],
    };
    let fixed = raster(moves, 0.5, 0.5, 0.);
    let finish = raster(moves, 0.5, 0.5, 0.3);
    // Up and down one wall, a little deeper into it each time.
    let across = 128;
    let wall: Vec<(Vec3, Vec3)> = (0..=moves)
        .map(|i| {
            let (r, k) = (i / across, i % across);
            let k = if r % 2 == 0 { k } else { across - k };
            let x = k as f64 * 0.5 - 2.;
            let (s, _) = metallic::sincos(x / 12.);
            (
                [x, -3. + 0.05 * r as f64, 2.],
                unit([0.1 * s, 0.25 * s, 1.]),
            )
        })
        .collect();
    for (name, tool, frame, path, turns) in [
        ("upright-ball", &ball, &upright, &fixed, false),
        ("upright-flat", &flat, &upright, &fixed, false),
        ("oblique-ball", &ball, &leaning, &fixed, false),
        ("oblique-flat", &flat, &leaning, &fixed, false),
        ("turning-ball", &ball, &upright, &finish, true),
        ("turning-flat", &flat, &upright, &wall, true),
    ] {
        let mut stock = DexelStock::new(DexelStockSpec {
            version: 1,
            units: "mm".into(),
            model: DexelModel::TriDexel,
            min_mm: [0.; 3],
            max_mm: [60., 60., 20.],
            cell_size_mm: cell,
            max_rays: 100_000_000,
            max_intervals: 1_000_000_000,
            blank: None,
        })
        .unwrap();
        let (mut looked, mut changed, mut cut) = (0, 0, 0);
        let started = Instant::now();
        for (i, w) in path.windows(2).enumerate() {
            let motion = Motion {
                id: i as u64,
                operation: "bench".into(),
                tool: "t".into(),
                kind: MoveKind::Cut,
                curve: Curve::Line {
                    start: w[0].0,
                    end: w[1].0,
                },
                feed_mm_min: Some(1000.),
                axis: if turns {
                    turn_between(w[0].1, w[1].1).unwrap()
                } else {
                    AxisLaw::Fixed
                },
            };
            let pose = PoseMove::of(&motion, frame, options.tolerance_mm, None).unwrap();
            let delta = stock
                .preview_sweep_pose(tool, &motion, &pose, 1., options, &|| false)
                .unwrap();
            looked += delta.stats().visited_rays;
            changed += delta.stats().changed_rays;
            cut += 1;
            stock.apply_delta(&delta).unwrap();
        }
        let seconds = started.elapsed().as_secs_f64();
        let volume = stock.volume();
        println!(
            "{}",
            serde_json::json!({
                "workload": name, "cell_mm": cell, "moves": cut, "seconds": seconds,
                "ms_per_move": 1e3 * seconds / f64::from(cut), "rays_looked_at": looked,
                "rays_changed": changed, "removed_lower_mm3": volume.removed_lower_mm3,
                "removed_upper_mm3": volume.removed_upper_mm3
            })
        );
    }
}
