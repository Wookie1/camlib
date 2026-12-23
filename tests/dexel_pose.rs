//! Tri-dexel stock under a tool with any axis, fixed or turning (#4, #5, #6;
//! docs/multi-axis.md, section 5 and 6.1): the removal bounds against the
//! moving tool itself, point by point; closed volumes; what an indexed
//! setup's own passes prove; and the setup's view of the stock.
use camlib::{
    dexel::*,
    kinematics::{PoseMove, angle_between, rotate, turn_between},
    motion::*,
    stock::*,
    tool::{rotational::*, *},
};
use std::f64::consts::PI;

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: Vec3) -> Vec3 {
    let n = dot(a, a).sqrt();
    a.map(|v| v / n)
}
/// A setup at `origin` with its Z along `z`.
fn frame(origin: Vec3, z: Vec3) -> WorkFrame {
    let z = unit(z);
    let least = (0..3)
        .min_by(|&i, &j| z[i].abs().total_cmp(&z[j].abs()))
        .unwrap();
    let mut e = [0.; 3];
    e[least] = 1.;
    let x = unit(cross(e, z));
    let y = unit(cross(z, x));
    WorkFrame {
        origin_mm: origin,
        x,
        y,
        z,
    }
}

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }
}

fn block(min: Vec3, max: Vec3, cell: f64) -> DexelStock {
    DexelStock::new(DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: min,
        max_mm: max,
        cell_size_mm: cell,
        max_rays: 10_000_000,
        max_intervals: 100_000_000,
            blank: None,
    })
    .unwrap()
}
fn tool(shape: CutterShape, diameter: f64, cutting: f64, neck: Option<f64>) -> PreparedAssembly {
    ToolAssembly {
        id: "t".into(),
        cutter: Cutter {
            id: "cutter".into(),
            name: "test".into(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: cutting,
            overall_length_mm: 60.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: "carbide".into(),
            neck: neck.map(|diameter_mm| Neck {
                diameter_mm,
                length_mm: 10.,
            }),
        },
        stickout_mm: 40.,
        gauge_length_mm: 70.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 70.,
            radius_min_mm: diameter / 2. + 1.,
            radius_max_mm: diameter / 2. + 1.,
        }],
    }
    .prepare()
    .unwrap()
}
fn cut(curve: Curve, axis: AxisLaw) -> Motion {
    Motion {
        id: 1,
        operation: "op".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve,
        feed_mm_min: Some(500.),
        axis,
    }
}
fn line(start: Vec3, end: Vec3) -> Curve {
    Curve::Line { start, end }
}
fn pose(m: &Motion, f: &WorkFrame) -> PoseMove {
    PoseMove::of(m, f, 1e-5, None).unwrap()
}
fn sweep(
    stock: &mut DexelStock,
    tool: &PreparedAssembly,
    m: &Motion,
    p: &PoseMove,
    options: SweepOptions,
) -> DexelDelta {
    let d = stock
        .preview_sweep_pose(tool, m, p, 1., options, &NEVER)
        .unwrap();
    stock.apply_delta(&d).unwrap();
    d
}
fn within(spans: &Spans, x: f64) -> bool {
    spans.as_slice().iter().any(|s| s[0] <= x && x <= s[1])
}

/// Whether `q` is in the cutting part of the tool at a pose, grown by `grow`,
/// from the cutter's own radius at each height.
fn inside(tool: &PreparedAssembly, tip: Vec3, axis: Vec3, q: Vec3, grow: f64) -> bool {
    let c = tool.cutter();
    let top = c.definition().cutting_length_mm;
    let v = along(q, tip, -1.);
    let h = dot(v, axis);
    let r = dot(v, v) - h * h;
    let widest = c.definition().diameter_mm / 2. + grow.max(0.);
    if h < -grow || h > top + grow || r > widest * widest {
        return false;
    }
    let radius = if grow <= 0. {
        c.radius_at(h).unwrap().radius_mm + grow
    } else {
        // The widest the cutter is within `grow` of the height: at one of its
        // ends, or at its widest section.
        let [lo, hi] = [h - grow, h + grow].map(|h| h.clamp(0., top));
        [lo, hi, c.widest_height().clamp(lo, hi)]
            .into_iter()
            .map(|h| c.radius_at(h).unwrap().radius_mm)
            .fold(0., f64::max)
            + grow
    };
    radius >= 0. && r <= radius * radius
}

/// The tool at enough times of each move that no point of its cutting part
/// moves further than `step` between two.
fn poses(moves: &[PoseMove], reach: f64, step: f64) -> Vec<(Vec3, Vec3)> {
    let mut out = vec![];
    for m in moves {
        // The path's length and turn, summed over short stretches.
        let mut travel = 0.;
        let at: Vec<_> = (0..=400)
            .map(|i| m.pose(i as f64 / 400.).unwrap())
            .collect();
        for w in at.windows(2) {
            let d = along(w[1].tip, w[0].tip, -1.);
            travel += dot(d, d).sqrt() + reach * angle_between(w[0].axis, w[1].axis);
        }
        // An arc is a little longer than its 400 chords.
        let n = (1.01 * travel / step).ceil().max(1.) as usize;
        for i in 0..=n {
            let p = m.pose(i as f64 / n as f64).unwrap();
            out.push((p.tip, p.axis));
        }
    }
    out
}

/// The two bounds against the moving tool: no point of certain material is
/// in the tool at any of the sampled times, and every point outside the
/// possible material was within `tol` of the tool at one of them. Random
/// points of each ray's whole cross-section, half of them near its ends.
fn assert_sound(
    name: &str,
    stock: &DexelStock,
    tool: &PreparedAssembly,
    moves: &[PoseMove],
    tol: f64,
) {
    // No case has a point of the block further than this from the tip along
    // the tool: 2 mm deep and 1.5 mm across at a lean of 0.8 rad is 4.4 mm.
    let all = poses(moves, 6., tol / 2.);
    let grid = stock.grid();
    let mut rng = Lcg(7);
    let mut checked = [0usize; 2];
    for a in 0..3 {
        let [u, v] = DexelGrid::cross(a);
        let (lo, hi) = (stock.spec().min_mm[a], stock.spec().max_mm[a]);
        for (index, ray) in stock.rays(a).iter().enumerate() {
            let c = stock.ray_center(a, index);
            let ends: Vec<f64> = ray
                .possible
                .as_slice()
                .iter()
                .chain(ray.certain.as_slice())
                .flatten()
                .copied()
                .filter(|x| *x > lo && *x < hi)
                .collect();
            // Many on the rays that were cut: a small cutter bites few of them.
            let tries = if ends.is_empty() { 1 } else { 32 };
            for k in 0..tries {
                let mut q = [0.; 3];
                q[u] = c[0] + (rng.next() - 0.5) * grid.step_mm[u];
                q[v] = c[1] + (rng.next() - 0.5) * grid.step_mm[v];
                q[a] = if k > 1 {
                    let end = ends[(rng.next() * ends.len() as f64) as usize];
                    (end + rng.range(-0.05, 0.05)).clamp(lo, hi)
                } else {
                    rng.range(lo, hi)
                };
                if within(&ray.certain, q[a]) {
                    checked[0] += 1;
                    assert!(
                        !all.iter().any(|p| inside(tool, p.0, p.1, q, -1e-7)),
                        "{name}: grid {a} ray {index}: certain material at {q:?} was cut"
                    );
                }
                if !within(&ray.possible, q[a]) {
                    checked[1] += 1;
                    assert!(
                        all.iter().any(|p| inside(tool, p.0, p.1, q, tol)),
                        "{name}: grid {a} ray {index}: {q:?} was never cut"
                    );
                }
            }
        }
    }
    assert!(checked[0] > 100 && checked[1] > 30, "{name}: {checked:?}");
}

/// A cutter, how deep it may go and how far it may lean without its neck or
/// shank meeting the block.
type Case = (&'static str, PreparedAssembly, f64, f64);
fn cases() -> Vec<Case> {
    let mill = |shape| tool(shape, 3., 12., None);
    vec![
        ("flat", mill(CutterShape::Flat), 2., 0.8),
        ("ball", mill(CutterShape::Ball), 2., 0.8),
        (
            "bull",
            mill(CutterShape::Bull {
                corner_radius_mm: 0.6,
            }),
            2.,
            0.8,
        ),
        (
            "drill",
            mill(CutterShape::Drill {
                point_angle_rad: 2.1,
            }),
            2.,
            0.6,
        ),
        (
            "chamfer",
            mill(CutterShape::Chamfer {
                included_angle_rad: PI / 2.,
                tip_diameter_mm: 0.5,
            }),
            2.,
            0.6,
        ),
        (
            "lollipop",
            tool(CutterShape::Lollipop, 3., 2.6, Some(1.4)),
            1.,
            0.3,
        ),
        (
            "dovetail",
            tool(
                CutterShape::Dovetail {
                    flank_angle_rad: PI / 3.,
                },
                3.,
                1.2,
                Some(1.4),
            ),
            0.7,
            0.2,
        ),
        (
            "barrel",
            tool(
                CutterShape::Barrel {
                    flank_radius_mm: 10.,
                    corner_radius_mm: 0.5,
                    widest_height_mm: 3.,
                },
                3.,
                6.,
                None,
            ),
            1.5,
            0.5,
        ),
        (
            "tapered ball",
            mill(CutterShape::TaperedBall {
                ball_radius_mm: 0.75,
                taper_angle_rad: 10f64.to_radians(),
            }),
            2.,
            0.6,
        ),
    ]
}
/// A random axis within `lean` of the face normal along stock axis `up`.
fn leaning(rng: &mut Lcg, up: usize, sign: f64, lean: f64) -> Vec3 {
    let mut n = [0.; 3];
    n[up] = sign;
    let side = frame([0.; 3], n);
    let turn = rng.range(0., 2. * PI);
    let about = along(side.x.map(|v| v * turn.cos()), side.y, turn.sin());
    rotate(unit(about), rng.range(0.2 * lean, lean), n)
}
/// A random tip at most `deep` under the face of the block along `up`.
fn under(rng: &mut Lcg, stock: &DexelStock, up: usize, sign: f64, deep: f64) -> Vec3 {
    let (lo, hi) = (stock.spec().min_mm, stock.spec().max_mm);
    std::array::from_fn(|k| {
        if k == up {
            let down = rng.range(0.4, 1.) * deep;
            if sign > 0. { hi[k] - down } else { lo[k] + down }
        } else {
            rng.range(lo[k] + 0.5, hi[k] - 0.5)
        }
    })
}

#[test]
fn an_oblique_fixed_axis_is_bounded_from_both_sides() {
    let mut rng = Lcg(41);
    for (i, (name, tool, deep, lean)) in cases().into_iter().enumerate() {
        let (up, sign) = ([2, 0, 1][i % 3], if i % 2 == 0 { 1. } else { -1. });
        let mut stock = block([0.; 3], [8., 7., 6.], 0.5);
        let mut moves = vec![];
        for k in 0..3 {
            let axis = leaning(&mut rng, up, sign, lean);
            let f = frame(under(&mut rng, &stock, up, sign, deep), axis);
            // Level with the setup or rising in it, so nothing goes deeper.
            let curve = match k {
                0 => line([0.; 3], [1.5, 1., 0.4]),
                1 => Curve::Arc {
                    start: [1., 0., 0.],
                    end: [-1., 0., 0.],
                    center: [0.; 3],
                    plane: Plane::Xy,
                    sweep_rad: PI,
                },
                _ => Curve::Helix {
                    start: [0.8, 0., 0.],
                    end: [0.8, 0., 0.5],
                    center: [0.; 3],
                    plane: Plane::Xy,
                    sweep_rad: -2. * PI,
                },
            };
            // The arcs lean into the block by at most their own rise.
            let lift = along([0.; 3], axis, 1.2 * lean);
            let f = WorkFrame {
                origin_mm: along(f.origin_mm, lift, 1.),
                ..f
            };
            let m = cut(curve, AxisLaw::Fixed);
            let p = pose(&m, &f);
            sweep(&mut stock, &tool, &m, &p, SweepOptions::default());
            moves.push(p);
        }
        assert_sound(name, &stock, &tool, &moves, 0.01);
    }
}

#[test]
fn a_turning_axis_is_bounded_from_both_sides() {
    let mut rng = Lcg(43);
    for (i, (name, tool, deep, lean)) in cases().into_iter().enumerate() {
        let (up, sign) = ([2, 0, 1][i % 3], if i % 2 == 0 { -1. } else { 1. });
        let mut stock = block([0.; 3], [8., 7., 6.], 0.5);
        let mut moves = vec![];
        for k in 0..3 {
            let [from, to] = [0; 2].map(|_| leaning(&mut rng, up, sign, lean));
            let start = under(&mut rng, &stock, up, sign, deep);
            // A long move, a short one, and a turn about the tip alone would
            // have no path: its tip moves a hair.
            let length = [3., 0.3, 1e-3][k];
            let mut d: Vec3 = std::array::from_fn(|_| rng.range(-1., 1.));
            d[up] = 0.;
            let m = cut(
                line(start, along(start, unit(d), length)),
                turn_between(from, to).unwrap(),
            );
            let p = pose(&m, &WorkFrame::identity());
            sweep(&mut stock, &tool, &m, &p, SweepOptions::default());
            moves.push(p);
        }
        assert_sound(name, &stock, &tool, &moves, 0.012);
    }
}

/// V-4: a flat cutter fed along its own oblique axis makes a cylinder cut off
/// by the block's top, `pi R^2` times the axis' own length in the block.
#[test]
fn an_oblique_plunge_removes_its_cylinder() {
    let t = tool(CutterShape::Flat, 6., 20., None);
    let mut stock = block([0.; 3], [24., 24., 12.], 0.25);
    let axis = unit([0.5, 0.2, 1.]);
    let bottom = [9., 11., 4.];
    let length = (12. - bottom[2]) / axis[2];
    let m = cut(line([0., 0., length + 5.], [0.; 3]), AxisLaw::Fixed);
    let d = sweep(
        &mut stock,
        &t,
        &m,
        &pose(&m, &frame(bottom, axis)),
        SweepOptions::default(),
    );
    assert_eq!(d.stats().segments, 1);
    let exact = PI * 9. * length;
    let v = stock.volume();
    assert!(
        v.removed_lower_mm3 <= exact && exact <= v.removed_upper_mm3,
        "{exact}: {v:?}"
    );
    assert!(
        v.removed_upper_mm3 - v.removed_lower_mm3 < 0.3 * exact,
        "{exact}: {v:?}"
    );
    // The height view is an upper bound of the rays' own material.
    for (h, r) in stock.view().cells().iter().zip(stock.rays(2)) {
        let top = r.possible.as_slice().last().map_or(0., |s| s[1]);
        assert_eq!(h.upper_mm, top);
    }
}

/// V-4: a ball that swings about its own centre cuts the ball. Within 30
/// degrees of upright the flank stays above the plane half a radius under
/// the centre, so a block whose top is there loses the cap of height R / 2:
/// `pi h^2 (3 R - h) / 3`. The ball has no error of the first order, so the
/// floor under its centre is known to the ray's own width.
#[test]
fn a_swinging_ball_cuts_its_ball() {
    let r = 4.;
    let t = tool(CutterShape::Ball, 2. * r, 20., None);
    // Over the middle of a cell.
    let centre = [6.125, 5.875, 6.];
    let mut stock = block([0.; 3], [12., 12., 4.], 0.25);
    let swing = |i: usize| {
        let lean = (i as f64 / 12. - 0.5) * PI / 3.;
        rotate(unit([1., 0.4, 0.]), lean, [0., 0., 1.])
    };
    for i in 0..12 {
        let (a, b) = (swing(i), swing(i + 1));
        let m = cut(
            line(along(centre, a, -r), along(centre, b, -r)),
            turn_between(a, b).unwrap(),
        );
        sweep(
            &mut stock,
            &t,
            &m,
            &pose(&m, &WorkFrame::identity()),
            SweepOptions::default(),
        );
    }
    let h = r / 2.;
    let exact = PI * h * h * (3. * r - h) / 3.;
    let v = stock.volume();
    // Between its ends each move's tip is on the chord, r (1 - cos 2.5 deg) =
    // 0.0038 mm nearer the centre, so the ball rides up the axis by as much:
    // over the cap's 2 pi R h = 50 mm2 that adds under 0.3 mm3.
    assert!(
        v.removed_lower_mm3 <= exact + 0.3 && exact <= v.removed_upper_mm3,
        "{exact}: {v:?}"
    );
    assert!(
        v.removed_upper_mm3 - v.removed_lower_mm3 < 0.5 * exact,
        "{exact}: {v:?}"
    );
    let grid = stock.grid();
    let i = (centre[0] / grid.step_mm[0]) as usize;
    let j = (centre[1] / grid.step_mm[1]) as usize;
    let floor = &stock.rays(2)[j * grid.cells[0] + i];
    let (possible, certain) = (
        floor.possible.as_slice().last().unwrap()[1],
        floor.certain.as_slice().last().unwrap()[1],
    );
    // Half a cell's diagonal off the centre the ball is 0.177^2 / 8 = 0.0039
    // mm higher, and the bounds are 0.002 mm wide each way.
    assert!(certain <= 2. && 2. - certain < 0.008, "certain {certain}");
    assert!(
        possible >= 2. && possible - 2. < 0.008,
        "possible {possible}"
    );
}

/// V-4: an on-centre flat cutter turned once about the X axis leaves the
/// cylinder its tip runs on: over its own width `2 R` a square bar of side
/// `2 B` keeps `pi r^2` of `4 B^2`.
#[test]
fn a_flat_cutter_turned_round_a_bar_leaves_the_cylinder() {
    let (r, b, radius) = (8., 10., 2.);
    let t = tool(CutterShape::Flat, 2. * radius, 12., None);
    let mut stock = block([-5., -b, -b], [5., b, b], 0.5);
    let steps = 60;
    let at = |i: usize| {
        let (sin, cos) = (2. * PI * i as f64 / steps as f64).sin_cos();
        [0., sin, cos]
    };
    let options = SweepOptions {
        axis_error_mm: 0.01,
        ..Default::default()
    };
    for i in 0..steps {
        let (a, c) = (at(i), at(i + 1));
        let m = cut(
            line(a.map(|v| v * r), c.map(|v| v * r)),
            turn_between(a, c).unwrap(),
        );
        sweep(
            &mut stock,
            &t,
            &m,
            &pose(&m, &WorkFrame::identity()),
            options,
        );
    }
    let exact = (4. * b * b - PI * r * r) * 2. * radius;
    // The tip's chords go inside the circle by r (1 - cos 3 deg) = 0.011 mm
    // at most, over the ring's floor 2 pi r 2 R = 201 mm2: under 2.3 mm3.
    let v = stock.volume();
    assert!(
        v.removed_lower_mm3 <= exact + 2.3 && exact <= v.removed_upper_mm3,
        "{exact}: {v:?}"
    );
    assert!(
        v.removed_upper_mm3 - v.removed_lower_mm3 < 0.5 * exact,
        "{exact}: {v:?}"
    );
    // On the plane through the cutter's axis the floor is the circle itself.
    for (i, ray) in stock.rays(1).iter().enumerate() {
        // Rays along Y: cross axes (Z, X).
        let [z, x] = stock.ray_center(1, i);
        if x.abs() < 0.3 && z.abs() < 5. {
            let half = (r * r - z * z).sqrt();
            let p = ray.possible.as_slice();
            assert_eq!(p.len(), 1, "{ray:?}");
            assert!(p[0][1] >= half - 0.012, "{z}: {p:?}");
        }
    }
}

/// V-13: a cross hole of the shaft's own radius takes the common part of two
/// cylinders at a right angle, `16 r^3 / 3`; the hole's axis is oblique to
/// the stock.
#[test]
fn a_cross_hole_of_the_shafts_radius_takes_the_common_solid() {
    let (r, b) = (4., 4.5);
    let t = tool(CutterShape::Flat, 2. * r, 12., None);
    let mut stock = block([-7., -b, -b], [7., b, b], 0.5);
    let options = SweepOptions {
        axis_error_mm: 0.02,
        ..Default::default()
    };
    let steps = 60;
    let at = |i: usize| {
        let (sin, cos) = (2. * PI * i as f64 / steps as f64).sin_cos();
        [0., sin, cos]
    };
    for x in [-5., 0., 5.] {
        for i in 0..steps {
            let (a, c) = (at(i), at(i + 1));
            let place = |a: Vec3| [x, r * a[1], r * a[2]];
            let m = cut(line(place(a), place(c)), turn_between(a, c).unwrap());
            sweep(
                &mut stock,
                &t,
                &m,
                &pose(&m, &WorkFrame::identity()),
                options,
            );
        }
    }
    let shaft = stock.volume();
    let axis = [0., 0.6, 0.8];
    let m = cut(line([0., 0., 6.], [0., 0., -6.]), AxisLaw::Fixed);
    sweep(&mut stock, &t, &m, &pose(&m, &frame([0.; 3], axis)), options);
    let left = stock.volume();
    let exact = 16. * r * r * r / 3.;
    // The shaft is under its circle by up to r (1 - cos 3 deg) = 0.0055 mm,
    // over at most the 8 r^2 of shaft surface in the common solid: 0.7 mm3.
    assert!(
        shaft.remaining_lower_mm3 - left.remaining_upper_mm3 <= exact
            && exact - 0.7 <= shaft.remaining_upper_mm3 - left.remaining_lower_mm3,
        "{exact}: {shaft:?} {left:?}"
    );
    // The common solid is really gone from its middle, and nothing of the
    // shaft's ends.
    let grid = stock.grid();
    let middle = &stock.rays(0)[(grid.cells[2] / 2) * grid.cells[1] + grid.cells[1] / 2];
    assert!(
        !within(&middle.possible, 0.) && within(&middle.certain, 6.),
        "{middle:?}"
    );
}

/// A setup indexed onto a signed stock axis is the signed-axis kernel's own
/// result, bit for bit, whatever way round its X and Y are; and the general
/// kernel (the same axis named as a turn by nothing) agrees with it.
#[test]
fn signed_axes_keep_their_kernel() {
    let t = tool(CutterShape::Ball, 3., 12., None);
    let stock = block([0.; 3], [8., 7., 6.], 0.5);
    let options = SweepOptions::default();
    let origin = [8., 3., 3.];
    let f = WorkFrame {
        origin_mm: origin,
        x: [0., 0., 1.],
        y: [0., -1., 0.],
        z: [1., 0., 0.],
    };
    let m = cut(
        Curve::Arc {
            start: [1.5, 0., -1.25],
            end: [-1.5, 0., -1.25],
            center: [0., 0., -1.25],
            plane: Plane::Xy,
            sweep_rad: PI,
        },
        AxisLaw::Fixed,
    );
    let got = stock
        .preview_sweep_pose(&t, &m, &pose(&m, &f), 1., options, &NEVER)
        .unwrap();
    // Setup (x, y, z) is stock (8 + z, 3 - y, 3 + x): the arc's circle is in
    // the YZ plane, and from +Z over -Y it turns by +pi about +X.
    let placed = cut(
        Curve::Arc {
            start: [6.75, 3., 4.5],
            end: [6.75, 3., 1.5],
            center: [6.75, 3., 3.],
            plane: Plane::Yz,
            sweep_rad: PI,
        },
        AxisLaw::Fixed,
    );
    let exact = stock
        .preview_sweep_axis(&t, &placed, 1., Axis::PosX, options, &NEVER)
        .unwrap();
    assert!(exact.changes().len() > 100);
    assert_eq!(got.changes(), exact.changes());

    let still = cut(
        line([-2., 0.5, -1.], [2., 0.75, -1.]),
        AxisLaw::Turn {
            start: [0., 0., 1.],
            about: [1., 0., 0.],
            angle_rad: 0.,
        },
    );
    let fixed = cut(still.curve.clone(), AxisLaw::Fixed);
    let mut both = [stock.clone(), stock.clone()];
    sweep(&mut both[0], &t, &still, &pose(&still, &f), options);
    sweep(&mut both[1], &t, &fixed, &pose(&fixed, &f), options);
    let [a, b] = [both[0].volume(), both[1].volume()];
    assert!(a.removed_lower_mm3 <= b.removed_upper_mm3 && a.removed_lower_mm3 > 2.);
    assert!(b.removed_lower_mm3 <= a.removed_upper_mm3);
}

/// Whether the neck, shank and holder miss the stock is decided as along +Z:
/// refused where they may meet it, whatever the axis does.
#[test]
fn the_assembly_must_clear_the_stock_at_any_axis() {
    let t = tool(CutterShape::Flat, 4., 3., None);
    let stock = block([0.; 3], [20., 20., 10.], 0.5);
    let f = frame([10., 10., 10.], [0.4, 0., 1.]);
    let options = SweepOptions::default();
    // 6 mm down with a 3 mm cutting length: the shank follows it in.
    let deep = cut(line([0., 0., 0.], [0., 0., -6.]), AxisLaw::Fixed);
    let error = stock
        .preview_sweep_pose(&t, &deep, &pose(&deep, &f), 1., options, &NEVER)
        .unwrap_err();
    assert!(error.contains("neck, shank or holder"), "{error}");
    // A cutter that leans over a corner until its shank lies on the block.
    let turn = cut(
        line([-1., 10., 11.], [-1.5, 10., 11.]),
        turn_between([0., 0., 1.], unit([1., 0., 0.02])).unwrap(),
    );
    let error = stock
        .preview_sweep_pose(
            &t,
            &turn,
            &pose(&turn, &WorkFrame::identity()),
            1.,
            options,
            &NEVER,
        )
        .unwrap_err();
    assert!(error.contains("neck, shank or holder"), "{error}");
    // Shallow enough, the same tool cuts.
    let shallow = cut(line([0., -4., -1.], [0., 4., -1.]), AxisLaw::Fixed);
    let d = stock
        .preview_sweep_pose(&t, &shallow, &pose(&shallow, &f), 1., options, &NEVER)
        .unwrap();
    assert!(!d.changes().is_empty());
}

/// A bar thinner than its cutter follows it down the bore the same move cuts,
/// along any axis, though the rays are far too coarse to show it clear beside
/// the wall: 4 across with a 3 mm neck in cells of 0.5 leaves half a millimetre
/// each side. What the bore does not make room for is refused.
#[test]
fn a_neck_follows_its_cutter_down_the_bore_it_cuts() {
    let t = tool(CutterShape::Flat, 4., 3., Some(3.));
    let options = SweepOptions::default();
    let upright = WorkFrame {
        origin_mm: [10., 10., 0.],
        ..WorkFrame::identity()
    };
    let leaning = frame([10., 10., 10.], [0.4, 0., 1.]);
    let try_it = |f: &WorkFrame, from: Vec3, to: Vec3| {
        let mut stock = block([0.; 3], [20., 20., 10.], 0.5);
        let mut m = cut(line(from, to), AxisLaw::Fixed);
        m.kind = MoveKind::Plunge;
        let d = stock.preview_sweep_pose(&t, &m, &pose(&m, f), 1., options, &NEVER)?;
        stock.apply_delta(&d)?;
        Ok::<_, String>(stock.volume())
    };
    // Upright, 8 deep: pi 2^2 8. Leaning, 6 along the tool from where its
    // axis meets the top: a cylinder cut off aslant has the volume of its
    // mean length, pi 2^2 6. (The shank, as wide as the cutter, begins 13
    // above the tip, 5 and more than 6 above the block.)
    for (f, from, to, deep) in [
        (&upright, [0., 0., 12.], [0., 0., 2.], 8.),
        (&leaning, [0., 0., 3.], [0., 0., -6.], 6.),
    ] {
        let v = try_it(f, from, to).unwrap();
        let exact = PI * 4. * deep;
        assert!(
            v.removed_lower_mm3 <= exact && exact <= v.removed_upper_mm3,
            "{exact} not in {v:?}"
        );
        assert!(v.removed_lower_mm3 > 0.35 * exact, "{v:?}");
        // The posted line may be off the axis by less than the room there is.
        try_it(f, from, [to[0] + 0.3, to[1], to[2]]).unwrap();
    }
    for (what, f, from, to) in [
        // The neck stands in the block as the move begins: from 3 above the
        // tip, z 9, up, and the block is 10 high.
        ("start", &upright, [0., 0., 6.], [0., 0., 2.]),
        // 14 deep, 4 below the block: the shank, 13 above the tip, goes in
        // at z 9 and is as wide as the bore.
        ("shank", &upright, [0., 0., 12.], [0., 0., -4.]),
        // 0.6 aside: the neck, 1.5 in radius, would be 0.1 into the wall.
        ("aside", &upright, [0., 0., 12.], [0.6, 0., 2.]),
        ("aside", &leaning, [0., 0., 3.], [0.6, 0., -6.]),
    ] {
        let error = try_it(f, from, to).unwrap_err();
        assert!(error.contains("neck, shank or holder"), "{what}: {error}");
    }
}

/// Off +Z a setup's own passes prove what they do along it: a shank of the
/// slot's own width may follow into a slot cut before, an air move may run
/// on its floor, and neither may leave it.
#[test]
fn a_setups_own_passes_hold_its_shank_and_its_air_moves() {
    let long = tool(CutterShape::Flat, 3., 12., None);
    let short = tool(CutterShape::Flat, 3., 2., None);
    let options = SweepOptions::default();
    // Leaning, and along a signed stock axis (the other kernel).
    for f in [
        frame([10., 10., 10.], [25f64.to_radians().tan(), 0., 1.]),
        WorkFrame {
            origin_mm: [20., 10., 5.],
            x: [0., 1., 0.],
            y: [0., 0., 1.],
            z: [1., 0., 0.],
        },
    ] {
        let mut stock = block([0.; 3], [20., 20., 10.], 0.5);
        let pass = |x: f64, z: f64, kind: MoveKind| {
            // Straight across the block, along the setup's level direction
            // that is a stock axis.
            let (a, b) = if f.y[1].abs() > 0.5 {
                ([x, -15., z], [x, 15., z])
            } else {
                ([-15., x, z], [15., x, z])
            };
            Motion {
                kind,
                ..cut(line(a, b), AxisLaw::Fixed)
            }
        };
        let slot = pass(0., -3., MoveKind::Cut);
        let deeper = pass(0., -4., MoveKind::Cut);
        // Not without the slot.
        assert!(
            stock
                .preview_sweep_pose(&short, &deeper, &pose(&deeper, &f), 1., options, &NEVER)
                .unwrap_err()
                .contains("neck, shank or holder")
        );
        let air = pass(0., -3., MoveKind::Air);
        assert!(
            stock
                .preview_sweep_pose(&long, &air, &pose(&air, &f), 1., options, &NEVER)
                .unwrap_err()
                .contains("is not proven inside committed cutter clearance")
        );
        sweep(&mut stock, &long, &slot, &pose(&slot, &f), options);
        // Air on the slot's floor removes nothing; beside it, it is refused.
        let d = sweep(&mut stock, &long, &air, &pose(&air, &f), options);
        assert!(d.changes().is_empty());
        for wrong in [pass(0.5, -3., MoveKind::Air), pass(0., -3.1, MoveKind::Air)] {
            assert!(
                stock
                    .preview_sweep_pose(&long, &wrong, &pose(&wrong, &f), 1., options, &NEVER)
                    .unwrap_err()
                    .contains("is not proven inside committed cutter clearance")
            );
        }
        // Above the stock air needs no pass.
        let above = pass(0., 15., MoveKind::Air);
        stock
            .preview_sweep_pose(&long, &above, &pose(&above, &f), 1., options, &NEVER)
            .unwrap();
        // The short cutter's shank fills the slot: only the pass proves it.
        let d = sweep(&mut stock, &short, &deeper, &pose(&deeper, &f), options);
        assert!(!d.changes().is_empty());
        // And the pass it cut in turn carries the next.
        let next = pass(0., -5., MoveKind::Cut);
        sweep(&mut stock, &short, &next, &pose(&next, &f), options);
        let beside = pass(0.5, -5.5, MoveKind::Cut);
        assert!(
            stock
                .preview_sweep_pose(&short, &beside, &pose(&beside, &f), 1., options, &NEVER)
                .unwrap_err()
                .contains("neck, shank or holder")
        );
    }
}

/// The insert cutter of `tests/indexable.rs`: a slanted ring 2 mm high over a
/// body 2.5 mm up, 1 mm deep at the most.
fn face_mill() -> PreparedAssembly {
    let ring = |z: [f64; 2], inner: [f64; 2], outer: [f64; 2]| ProfileRegion::AnnularFrustum {
        z_mm: z,
        inner_radius_mm: inner,
        outer_radius_mm: outer,
    };
    ToolAssembly {
        id: "t".into(),
        cutter: Cutter {
            id: "inserted".into(),
            name: "synthetic indexable cutter".into(),
            shape: CutterShape::Indexable {
                milling: Box::new(IndexableMilling {
                    family: MillingFamily::Face,
                    geometry: IndexableGeometry {
                        inserts: vec![MountedInsertGroup {
                            id: "inserts".into(),
                            count: 3,
                            cutting: RotationalProfile {
                                regions: vec![ring([0., 2.], [2.; 2], [4., 6.])],
                            },
                        }],
                        noncutting: RotationalProfile {
                            regions: vec![ring([2.5, 10.], [0.; 2], [5.; 2])],
                        },
                    },
                    max_depth_of_cut_mm: 1.,
                    max_ramp_angle_deg: 3.,
                    helical_hole_diameter_mm: None,
                }),
            },
            diameter_mm: 12.,
            cutting_length_mm: 2.,
            overall_length_mm: 30.,
            shank_diameter_mm: 6.,
            flutes: 3,
            center_cutting: false,
            material: "declared".into(),
            neck: None,
        },
        stickout_mm: 15.,
        gauge_length_mm: 40.,
        holders: vec![HolderSection {
            z_min_mm: 15.,
            z_max_mm: 40.,
            radius_min_mm: 6.,
            radius_max_mm: 6.,
        }],
    }
    .prepare()
    .unwrap()
}

/// An indexable cutter off +Z, leaning and turning: its ring's swept bounds
/// against the ring itself, its middle left standing, and its depth and entry
/// limits held along its own axis.
#[test]
fn an_indexable_cutter_keeps_its_ring_and_its_limits_at_any_axis() {
    let t = face_mill();
    let options = SweepOptions::default();
    let base = block([-10., -8., 0.], [10., 8., 6.], 0.5);
    // Facing off the edge along Y at X 10, Z 6, leaning by 20 degrees.
    let axis = [20f64.to_radians().sin(), 0., 20f64.to_radians().cos()];
    let f = WorkFrame {
        origin_mm: [10., 0., 6.],
        x: [axis[2], 0., -axis[0]],
        y: [0., 1., 0.],
        z: axis,
    };
    let pass = |z: f64, end: f64| cut(line([-1., -16., z], [-1., end, z]), AxisLaw::Fixed);
    let turning = {
        // The same edge with the axis turning on the way, leaning toward its
        // feed: the edge that leads is up to 6 * 0.04 mm under the tip.
        let from = f.to_design([-1., -16., -0.3]);
        let to = f.to_design([-1., 3., -0.3]);
        cut(
            line(from, to),
            turn_between(
                rotate([1., 0., 0.], -0.01, axis),
                rotate([1., 0., 0.], -0.04, axis),
            )
            .unwrap(),
        )
    };
    let level = pass(-0.8, 3.);
    let mut checked = [0; 2];
    for (m, place) in [(&level, f.clone()), (&turning, WorkFrame::identity())] {
        let p = pose(m, &place);
        let mut stock = base.clone();
        sweep(&mut stock, &t, m, &p, options);
        let at = poses(std::slice::from_ref(&p), 8., 0.01);
        let mut rng = Lcg(3);
        for a in 0..3 {
            let [u, v] = DexelGrid::cross(a);
            for (i, ray) in stock.rays(a).iter().enumerate() {
                if ray == &base.rays(a)[i] {
                    continue;
                }
                let c = stock.ray_center(a, i);
                for _ in 0..6 {
                    let mut q = [0.; 3];
                    q[u] = c[0] + (rng.next() - 0.5) * 0.5;
                    q[v] = c[1] + (rng.next() - 0.5) * 0.5;
                    q[a] = rng.range(base.spec().min_mm[a], base.spec().max_mm[a]);
                    // The ring's own section at each time, grown by `grow`.
                    let cut = |grow: f64| {
                        at.iter().any(|(tip, axis)| {
                            let d = along(q, *tip, -1.);
                            let h = dot(d, *axis);
                            let r = (dot(d, d) - h * h).max(0.).sqrt();
                            h >= -grow
                                && h <= 2. + grow
                                && r >= 2. - grow
                                && r <= 4. + h + 2. * grow
                        })
                    };
                    if within(&ray.certain, q[a]) {
                        checked[0] += 1;
                        assert!(!cut(-1e-6), "{:?}: certain {q:?} was cut", m.axis);
                    }
                    if !within(&ray.possible, q[a]) {
                        checked[1] += 1;
                        assert!(cut(0.02), "{:?}: {q:?} was never cut", m.axis);
                    }
                }
            }
        }
    }
    assert!(checked[0] > 200 && checked[1] > 20, "{checked:?}");

    // Deeper than an insert reaches, from the corner of the block down.
    let refuse = |m: &Motion, place: &WorkFrame| {
        base.preview_sweep_pose(&t, m, &pose(m, place), 1., options, &NEVER)
            .unwrap_err()
    };
    let error = refuse(&pass(-1.3, 3.), &f);
    assert!(error.contains("max_depth_of_cut_mm"), "{error}");
    // Fed down its own axis, fixed or turning.
    let down = cut(line([-1., -9., -0.2], [-1., 0., -0.5]), AxisLaw::Fixed);
    let error = refuse(&down, &f);
    assert!(error.contains("linear cutting ramps"), "{error}");
    let down = cut(
        line([4., 0., 9.], [4., 0.1, 5.5]),
        turn_between([0., 0., 1.], unit([0.01, 0., 1.])).unwrap(),
    );
    let error = refuse(&down, &WorkFrame::identity());
    assert!(error.contains("down the tool's own axis"), "{error}");
}

/// A beam leaning by 30 degrees through a sheet: its kerf is wider in the
/// sheet's plane by 1 / cos 30, and its walls run at 30 degrees from top to
/// bottom.
#[test]
fn a_leaning_beam_cuts_its_kerf_through_the_sheet() {
    let kerf = 1.5;
    let torch = ToolAssembly {
        id: "t".into(),
        cutter: Cutter {
            id: "nozzle".into(),
            name: "test".into(),
            shape: CutterShape::Beam,
            diameter_mm: kerf,
            cutting_length_mm: 1.,
            overall_length_mm: 40.,
            shank_diameter_mm: 4.,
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
            radius_min_mm: 8.,
            radius_max_mm: 8.,
        }],
    }
    .prepare()
    .unwrap();
    let (tan, cos) = (30f64.to_radians().tan(), 30f64.to_radians().cos());
    let mut stock = block([0.; 3], [40., 20., 6.], 0.25);
    // The beam's axis crosses the sheet's top at Y 10, the tip 4 mm up.
    let tip = |x: f64| [x, 10. + 4. * tan, 10.];
    let m = cut(
        line(tip(-3.), tip(43.)),
        AxisLaw::Turn {
            start: unit([0., tan, 1.]),
            about: [1., 0., 0.],
            angle_rad: 0.,
        },
    );
    sweep(
        &mut stock,
        &torch,
        &m,
        &pose(&m, &WorkFrame::identity()),
        SweepOptions::default(),
    );
    let exact = kerf / cos * 6. * 40.;
    let v = stock.volume();
    assert!(
        v.removed_lower_mm3 <= exact && exact <= v.removed_upper_mm3,
        "{exact}: {v:?}"
    );
    // Rays along Y (cross axes Z, X): the walls at each height.
    let grid = stock.grid();
    for iz in 0..grid.cells[2] {
        let i = (grid.cells[0] / 2) * grid.cells[2] + iz;
        let [z, _] = stock.ray_center(1, i);
        let middle = 10. - (6. - z) * tan;
        let p = stock.rays(1)[i].possible.as_slice();
        assert_eq!(p.len(), 2, "{z}: {p:?}");
        for (got, wall) in [
            (p[0][1], middle - kerf / 2. / cos),
            (p[1][0], middle + kerf / 2. / cos),
        ] {
            // The wall moves by half a cell's height times tan 30 in the ray.
            assert!((got - wall).abs() < 0.125 * tan + 1e-3, "{z}: {got} {wall}");
        }
    }
    // Upright too, although the signed-axis kernel takes no beam.
    let straight = cut(line([-3., 5., 8.], [43., 5., 8.]), AxisLaw::Fixed);
    let d = sweep(
        &mut stock,
        &torch,
        &straight,
        &pose(&straight, &WorkFrame::identity()),
        SweepOptions::default(),
    );
    assert!(!d.changes().is_empty());
}

/// A move's clearance at any axis: a rapid beside the block and one through
/// it, a tool that swings over a corner and one that swings into it, and the
/// same answer along the stock's axes as the kernel for them gives.
#[test]
fn a_clear_move_is_proven_at_any_axis() {
    let bull = CutterShape::Bull {
        corner_radius_mm: 1.,
    };
    let t = tool(bull, 6., 12., None);
    let stock = block([0.; 3], [20., 20., 10.], 0.5);
    let options = SweepOptions::default();
    let clear = |m: &Motion, f: &WorkFrame| {
        stock
            .proves_clear_pose(&t, &pose(m, f), options, &NEVER)
            .unwrap()
    };
    let rapid = |curve: Curve, axis: AxisLaw| Motion {
        kind: MoveKind::Rapid,
        feed_mm_min: None,
        ..cut(curve, axis)
    };
    let here = WorkFrame::identity();
    let tilted = frame([10., 10., 10.], [0.5, 0.3, 1.]);
    // The block's highest corner is under 7.3 mm in that setup.
    let over = |z: f64| rapid(line([-9., 0., z], [9., 3., z]), AxisLaw::Fixed);
    assert!(clear(&over(8.), &tilted));
    assert!(!clear(&over(0.), &tilted));
    // Pivoting by 60 degrees about a tip 4 mm above the block's edge, away
    // from it and over it: leaning over, the flank comes down onto it.
    let swing = |to: Vec3| {
        rapid(
            line([20., 10., 14.], [20., 10.01, 14.]),
            turn_between([0., 0., 1.], unit(to)).unwrap(),
        )
    };
    assert!(clear(&swing([3f64.sqrt(), 0., 1.]), &here));
    assert!(clear(&swing([-1., 0., 1.]), &here));
    assert!(!clear(&swing([-1., 0., -0.2]), &here));
    // A delta-free answer that the signed-axis kernel gives too.
    let level = rapid(line([-9., 5., 10.5], [30., 5., 10.5]), AxisLaw::Fixed);
    assert!(clear(&level, &here));
    assert!(
        stock
            .proves_clear(&t, &level, options, &NEVER)
            .unwrap()
    );
    let low = rapid(line([-9., 5., 9.5], [30., 5., 9.5]), AxisLaw::Fixed);
    assert!(!clear(&low, &here));
}

/// Deltas, prefixes, receivers, checkpoints, budgets and cancellation are what
/// they are for the signed axes.
#[test]
fn a_pose_sweep_keeps_the_stocks_contracts() {
    let bull = CutterShape::Bull {
        corner_radius_mm: 1.,
    };
    let t = tool(bull, 4., 12., None);
    let stock = block([0.; 3], [12., 12., 6.], 0.5);
    let options = SweepOptions::default();
    let m = cut(
        line([-3., 5., 4.], [15., 6., 4.5]),
        turn_between(unit([0.3, 0., 1.]), unit([-0.2, 0.3, 1.])).unwrap(),
    );
    let p = pose(&m, &WorkFrame::identity());
    let preview = |fraction: f64, options: SweepOptions| {
        stock.preview_sweep_pose(&t, &m, &p, fraction, options, &NEVER)
    };
    assert!(preview(0., options).unwrap().changes().is_empty());
    let half = preview(0.5, options).unwrap();
    let full = preview(1., options).unwrap();
    assert!(!half.changes().is_empty() && half.changes().len() < full.changes().len());
    assert_eq!(full.changes(), preview(1., options).unwrap().changes());

    let mut native = stock.clone();
    native.apply_delta(&full).unwrap();
    assert!(native.apply_delta(&full).is_err());
    let mut received = stock.clone();
    received.apply_changes(&m, 1., full.changes()).unwrap();
    let restored = DexelStock::from_parts(
        native.spec().clone(),
        native.generation(),
        std::array::from_fn(|a| native.rays(a).to_vec()),
    )
    .unwrap();
    for other in [&received, &restored] {
        assert_eq!(native.generation(), other.generation());
        assert_eq!(native.view().cells(), other.view().cells());
        for a in 0..3 {
            assert_eq!(native.rays(a), other.rays(a));
        }
    }
    // The old values bring the stock back, ray by ray.
    let mut undone: [Vec<Ray>; 3] = std::array::from_fn(|a| native.rays(a).to_vec());
    for c in full.changes() {
        undone[c.axis as usize][c.index as usize] = c.before.clone();
    }
    for (a, rays) in undone.iter().enumerate() {
        assert_eq!(rays.as_slice(), stock.rays(a));
    }

    let few = preview(
        1.,
        SweepOptions {
            max_cell_visits: 10,
            ..options
        },
    );
    assert!(few.unwrap_err().contains("budget"));
    let coarse = preview(
        1.,
        SweepOptions {
            max_segments: 2,
            ..options
        },
    );
    assert!(coarse.unwrap_err().contains("budget"));
    let error = stock
        .preview_sweep_pose(&t, &m, &p, 1., options, &|| true)
        .unwrap_err();
    assert!(error.contains("cancelled"), "{error}");
    // A finer error only narrows the bounds.
    let mut rough = stock.clone();
    let loose = preview(
        1.,
        SweepOptions {
            axis_error_mm: 0.05,
            ..options
        },
    );
    rough.apply_delta(&loose.unwrap()).unwrap();
    let (fine, rough) = (native.volume(), rough.volume());
    assert!(fine.removed_lower_mm3 > rough.removed_lower_mm3);
    assert!(fine.removed_upper_mm3 < rough.removed_upper_mm3);
}

/// `axis_error_mm` is written only away from its default, so a three-axis
/// run's identity is what it was, and is refused where nothing could keep it.
#[test]
fn the_axis_error_is_left_out_at_its_default() {
    let default = SweepOptions::default();
    let text = serde_json::to_string(&default).unwrap();
    assert!(!text.contains("axis_error_mm"), "{text}");
    let back: SweepOptions = serde_json::from_str(&text).unwrap();
    assert_eq!(back.axis_error_mm, 0.002);
    let finer = SweepOptions {
        axis_error_mm: 0.0005,
        ..default
    };
    let text = serde_json::to_string(&finer).unwrap();
    assert!(text.contains("\"axis_error_mm\":0.0005"), "{text}");
    let back: SweepOptions = serde_json::from_str(&text).unwrap();
    assert_eq!(back.axis_error_mm, 0.0005);
    let stock = block([0.; 3], [4.; 3], 1.);
    let t = tool(CutterShape::Flat, 2., 5., None);
    let m = cut(line([0., 0., 3.], [4., 4., 3.]), AxisLaw::Fixed);
    for axis_error_mm in [0., -1., f64::NAN, 1.] {
        let options = SweepOptions {
            axis_error_mm,
            ..default
        };
        assert!(
            stock
                .preview_sweep(&t, &m, 1., options, &NEVER)
                .is_err()
        );
    }
}

/// V-10: a sphere of stock, its rays worked out from the sphere itself, seen
/// from setups at random angles. Over every column the view's top is at or
/// above the sphere's highest point there, and close to it where the sphere
/// is not steep.
#[test]
fn a_setups_view_never_dips_below_a_sphere_of_stock() {
    let (centre, radius, cell) = ([7., 6.5, 6.], 5., 0.4);
    let spec = block([0.; 3], [14., 13., 12.], cell).spec().clone();
    let grid = spec.grid().unwrap();
    let rays: [Vec<Ray>; 3] = std::array::from_fn(|a| {
        let [u, v] = DexelGrid::cross(a);
        (0..grid.rays(a))
            .map(|i| {
                let c = [i % grid.cells[u], i / grid.cells[u]];
                // The nearest and furthest of the ray's cell from the centre.
                let (mut near, mut far) = (0., 0.);
                for (k, w) in [(0, u), (1, v)] {
                    let lo = spec.min_mm[w] + c[k] as f64 * grid.step_mm[w];
                    let (lo, hi) = (lo - centre[w], lo + grid.step_mm[w] - centre[w]);
                    near += if lo > 0. {
                        lo * lo
                    } else if hi < 0. {
                        hi * hi
                    } else {
                        0.
                    };
                    far += lo.abs().max(hi.abs()).powi(2);
                }
                let span = |off: f64| {
                    if off < radius * radius {
                        let half = (radius * radius - off).sqrt();
                        Spans::One([centre[a] - half, centre[a] + half])
                    } else {
                        Spans::Empty
                    }
                };
                Ray {
                    possible: span(near),
                    certain: span(far),
                }
            })
            .collect()
    });
    let stock = DexelStock::from_parts(spec, 0, rays).unwrap();
    let mut rng = Lcg(19);
    for case in 0..12 {
        let f = if case == 0 {
            // A quarter turn: the cells line up, and the view is exact.
            WorkFrame {
                origin_mm: [14., 0., 0.],
                x: [0., 1., 0.],
                y: [0., 0., 1.],
                z: [1., 0., 0.],
            }
        } else {
            let z = std::array::from_fn(|_| rng.range(-1., 1.));
            frame(centre, z)
        };
        // The sphere's own centre in the setup.
        let c = along(centre, f.origin_mm, -1.);
        let c = [dot(c, f.x), dot(c, f.y), dot(c, f.z)];
        let setup = StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: if case == 0 {
                [0., 0., -14.]
            } else {
                [c[0] - 6., c[1] - 6., c[2] - 7.]
            },
            max_mm: if case == 0 {
                [13., 12., 0.]
            } else {
                [c[0] + 6., c[1] + 6., c[2] + 7.]
            },
            cell_size_mm: cell,
            max_cells: 10_000,
        };
        let view = stock.setup_view(&setup, &f, &NEVER).unwrap();
        let [nx, _] = view.dimensions();
        let step = view.cell_widths_mm();
        let mut seen = 0;
        for (i, h) in view.cells().iter().enumerate() {
            let lo = [
                setup.min_mm[0] + (i % nx) as f64 * step[0] - c[0],
                setup.min_mm[1] + (i / nx) as f64 * step[1] - c[1],
            ];
            let mut near = 0.;
            for (lo, step) in lo.into_iter().zip(step) {
                let hi = lo + step;
                near += if lo > 0. {
                    lo * lo
                } else if hi < 0. {
                    hi * hi
                } else {
                    0.
                };
            }
            assert!(h.lower_mm <= h.upper_mm);
            if near >= radius * radius {
                continue;
            }
            seen += 1;
            let half = (radius * radius - near).sqrt();
            assert!(
                h.upper_mm >= c[2] + half - 1e-9,
                "case {case} cell {i}: {} below {}",
                h.upper_mm,
                c[2] + half
            );
            if near < 0.25 * radius * radius {
                // On a slope under 30 degrees, a box of the best of the grids
                // rises by a few cells at most across a column.
                let most = if case == 0 { 1e-6 } else { 4. * cell };
                assert!(
                    h.upper_mm <= c[2] + half + most,
                    "case {case} cell {i}: {} far above {}",
                    h.upper_mm,
                    c[2] + half
                );
            }
            // Certain material is claimed only from the bottom up, which
            // under a sphere it nowhere is.
            assert_eq!(h.lower_mm, setup.min_mm[2]);
        }
        assert!(seen > 400, "case {case}: {seen}");
        // A box whose top is under the stock would hide it.
        let low = StockSpec {
            max_mm: [setup.max_mm[0], setup.max_mm[1], c[2] + radius - 0.5],
            ..setup
        };
        let error = stock.setup_view(&low, &f, &NEVER).unwrap_err();
        assert!(error.contains("raise the top of the box"), "{error}");
    }
}

/// One stock for two setups: what the first cut from above the second sees
/// from the side, solid where nothing was cut and open where it was.
#[test]
fn a_second_setup_sees_what_the_first_cut() {
    let t = tool(CutterShape::Flat, 6., 12., None);
    let mut stock = block([0.; 3], [20., 16., 10.], 0.5);
    // From above: a step along X, 4 mm deep and 4 mm wide from the side Y 0,
    // the cutter 2 mm over that side. (Only touching it, a hair of the side's
    // own face is not known to be cut.)
    let m = cut(line([-4., 1., 6.], [24., 1., 6.]), AxisLaw::Fixed);
    sweep(
        &mut stock,
        &t,
        &m,
        &pose(&m, &WorkFrame::identity()),
        SweepOptions::default(),
    );
    // Turned onto its side: the tool along -Y, from the face at Y 0.
    let f = WorkFrame {
        origin_mm: [0.; 3],
        x: [1., 0., 0.],
        y: [0., 0., 1.],
        z: [0., -1., 0.],
    };
    let spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., -16.],
        max_mm: [20., 10., 0.],
        cell_size_mm: 0.5,
        max_cells: 10_000,
    };
    let view = stock.setup_view(&spec, &f, &NEVER).unwrap();
    for (i, h) in view.cells().iter().enumerate() {
        let z = (i / 40) as f64 * 0.5 + 0.25;
        if (z - 6.).abs() < 0.5 {
            // The two rows the step's floor lies between: it is known to the
            // sweep's guard, a hair either side of Z 6.
            continue;
        }
        // The step's back wall is 4 mm in; above Z 6 it is open that far.
        let top = if z > 6. { -4. } else { 0. };
        assert!(
            h.upper_mm >= top - 1e-9 && h.upper_mm < top + 1e-3,
            "Z {z}: {h:?}"
        );
        assert!(
            h.lower_mm <= top + 1e-9 && h.lower_mm > top - 1e-3,
            "Z {z}: {h:?}"
        );
    }
}
