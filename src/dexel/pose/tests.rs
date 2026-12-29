//! The closed form of 5.6 and the bodies it is given, against their own
//! definitions; the general kernel against the signed-axis one.
use super::*;
use crate::{
    dexel::{DexelModel, DexelStockSpec},
    kinematics::rotate,
    motion::{Curve, Plane},
    tool::{Cutter, HolderSection, Neck, ToolAssembly},
};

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
    fn direction(&mut self) -> Vec3 {
        loop {
            let v: Vec3 = std::array::from_fn(|_| self.range(-1., 1.));
            let length = dot(v, v).sqrt();
            if length > 0.1 && length < 1. {
                return v.map(|x| x / length);
            }
        }
    }
}
fn grid(a: usize) -> [usize; 3] {
    let [u, v] = DexelGrid::cross(a);
    [a, u, v]
}
/// The least of a convex function over [0, 1].
fn least(f: impl Fn(f64) -> f64) -> f64 {
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..90 {
        let (a, b) = (lo + (hi - lo) / 3., hi - (hi - lo) / 3.);
        if f(a) <= f(b) {
            hi = b;
        } else {
            lo = a;
        }
    }
    f(0.).min(f(1.)).min(f((lo + hi) / 2.))
}
fn at_line(grid: [usize; 3], x: f64, c: [f64; 2]) -> Vec3 {
    let mut p = [0.; 3];
    p[grid[0]] = x;
    p[grid[1]] = c[0];
    p[grid[2]] = c[1];
    p
}

/// V1 of the plan: the interval of a line in a frustum moved along a chord
/// against the frustum's own inequalities, at the place on the chord where
/// each point of the line is deepest inside (they are convex in it). Every
/// degenerate case is among them: a chord of no length, one along the tool or
/// along the ray, a ray along the tool or square to it, a cylinder, and cones
/// whose side is parallel to the ray or to the chord (the conic's square
/// terms vanish).
#[test]
fn a_line_meets_a_sliding_frustum_where_its_inequalities_say() {
    let mut rng = Lcg(23);
    let slack = 1e-7;
    let (mut inside, mut outside, mut met) = (0, 0, 0);
    for case in 0..400 {
        let a = case % 3;
        let axes = grid(a);
        let mut e = [0.; 3];
        e[a] = 1.;
        let mut k = rng.direction();
        match case % 13 {
            0 => k = e,
            1 => k = e.map(|v| -v),
            2 => {
                // Square to the ray.
                let t = rng.range(0., 6.);
                let (sin, cos) = metallic::sincos(t);
                k = at_line(axes, 0., [cos, sin]);
            }
            _ => (),
        }
        let h = {
            let low = rng.range(-3., 1.);
            [low, low + rng.range(0.05, 12.)]
        };
        let mut slope = if case % 2 == 0 {
            0.
        } else {
            rng.range(-0.6, 1.5)
        };
        let beta = k[a];
        if case % 17 == 3 && beta.abs() > 0.2 && beta.abs() < 0.95 {
            // The cone's side along the ray: a11 = 0.
            slope = (1. - beta * beta).sqrt() / beta;
        }
        let mut d = rng.direction().map(|v| v * rng.range(0.01, 20.));
        match case % 11 {
            0 => d = [0.; 3],
            1 => d = k.map(|v| v * rng.range(-9., 9.)),
            2 => d = e.map(|v| v * rng.range(-9., 9.)),
            3 => {
                // Across the tool.
                let along_k = dot(d, k);
                d = along(d, k, -along_k);
            }
            4 if slope != 0. => {
                // Along the cone's side: a22 = 0.
                let mut out = along(d, k, -dot(d, k));
                let length = dot(out, out).sqrt().max(1e-9);
                out = out.map(|v| v / length);
                d = along(k, out, slope).map(|v| v * 3.);
            }
            5 => d = d.map(|v| v * 1e-9),
            _ => (),
        }
        let small = rng.range(0.0, 4.);
        let r = if slope >= 0. {
            [small, small + slope * (h[1] - h[0])]
        } else {
            [small - slope * (h[1] - h[0]), small]
        };
        let from: Vec3 = std::array::from_fn(|_| rng.range(-20., 20.));
        let slide = Slide::between([from, along(from, d, 1.)], 0., k, axes, 0.);
        // A line through the neighbourhood of the sweep.
        let near = along(
            along(along(from, d, rng.next()), k, rng.range(h[0], h[1])),
            rng.direction(),
            rng.range(0., 1.2) * r[0].max(r[1]),
        );
        let c = [near[axes[1]], near[axes[2]]];
        let got = slide
            .cone(&slide.line(c), &Cone { h, r, slope }, slack)
            .map(|x| x.map(|x| x + from[a]));
        // The largest violation of the frustum's inequalities at `s`.
        let off = |x: f64| {
            least(|s| {
                let p = along(along(at_line(axes, x, c), from, -1.), d, -s);
                let height = dot(p, k);
                let across = along(p, k, -height);
                (h[0] - height)
                    .max(height - h[1])
                    .max(dot(across, across).sqrt() - (r[0] + slope * (height - h[0])))
            })
        };
        if let Some(x) = got {
            met += 1;
            for end in x {
                assert!(off(end) <= 2. * slack, "case {case}: {end} is {}", off(end));
            }
        }
        for i in 0..60 {
            let x = near[a] + (i as f64 - 30.) / 30. * 1.5 * (r[0].max(r[1]) + 1.);
            let off = off(x);
            if off < -slack {
                inside += 1;
                assert!(
                    got.is_some_and(|g| g[0] - slack <= x && x <= g[1] + slack),
                    "case {case}: {x} is inside by {off}, not in {got:?}"
                );
            } else if off > 3. * slack {
                outside += 1;
                assert!(
                    got.is_none_or(|g| x < g[0] || x > g[1]),
                    "case {case}: {x} is outside by {off}, but in {got:?}"
                );
            }
        }
    }
    assert!(
        inside > 3000 && outside > 3000 && met > 200,
        "{inside} {outside} {met}"
    );
}

/// The capsule, against the distance to the chord.
#[test]
fn a_line_meets_a_sliding_ball_within_its_radius_of_the_chord() {
    let mut rng = Lcg(5);
    let slack = 1e-7;
    let (mut inside, mut outside) = (0, 0);
    for case in 0..300 {
        let a = case % 3;
        let axes = grid(a);
        let mut d = rng.direction().map(|v| v * rng.range(0.01, 15.));
        if case % 7 == 0 {
            d = [0.; 3];
        } else if case % 7 == 1 {
            d = at_line(axes, rng.range(-9., 9.), [0.; 2]);
        }
        let from: Vec3 = std::array::from_fn(|_| rng.range(-20., 20.));
        let radius = rng.range(0.1, 5.);
        let slide = Slide::between([from, along(from, d, 1.)], 0., [0., 0., 1.], axes, 0.);
        let near = along(
            along(from, d, rng.next()),
            rng.direction(),
            rng.range(0., 1.3) * radius,
        );
        let c = [near[axes[1]], near[axes[2]]];
        let got = slide
            .ball(&slide.line(c), radius, slack)
            .map(|x| x.map(|x| x + from[a]));
        for i in 0..60 {
            let x = near[a] + (i as f64 - 30.) / 30. * 2. * radius;
            let q = along(at_line(axes, x, c), from, -1.);
            let length = dot(d, d);
            let s = if length > 0. {
                (dot(q, d) / length).clamp(0., 1.)
            } else {
                0.
            };
            let p = along(q, d, -s);
            let off = dot(p, p).sqrt() - radius;
            if off < -slack {
                inside += 1;
                assert!(
                    got.is_some_and(|g| g[0] - slack <= x && x <= g[1] + slack),
                    "case {case}: {x} is inside by {off}, not in {got:?}"
                );
            } else if off > 2. * slack {
                outside += 1;
                assert!(
                    got.is_none_or(|g| x < g[0] || x > g[1]),
                    "case {case}: {x} is outside by {off}, but in {got:?}"
                );
            }
        }
    }
    assert!(inside > 3000 && outside > 3000, "{inside} {outside}");
}

fn assembly(
    shape: CutterShape,
    diameter: f64,
    cutting: f64,
    neck: Option<Neck>,
) -> PreparedAssembly {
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
            neck,
        },
        stickout_mm: 40.,
        gauge_length_mm: 70.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 70.,
            radius_min_mm: 8.,
            radius_max_mm: 9.,
        }],
    }
    .prepare()
    .unwrap()
}

/// The straight pieces lie inside and outside the cutter's own profile, near
/// it: the distance across the axis is at most the error along the normal
/// over the normal's part across the axis, which is above 0.2 where the
/// profile climbs at more than about 11 degrees.
#[test]
fn bodies_hold_the_profile_from_both_sides() {
    let neck = || {
        Some(Neck {
            diameter_mm: 1.6,
            length_mm: 10.,
        })
    };
    let error = 0.002;
    for (name, tool) in [
        ("flat", assembly(CutterShape::Flat, 6., 12., None)),
        ("ball", assembly(CutterShape::Ball, 6., 12., None)),
        ("short ball", assembly(CutterShape::Ball, 6., 4., None)),
        (
            "bull",
            assembly(
                CutterShape::Bull {
                    corner_radius_mm: 1.,
                },
                6.,
                12.,
                None,
            ),
        ),
        (
            "drill",
            assembly(
                CutterShape::Drill {
                    point_angle_rad: 2.,
                },
                6.,
                12.,
                None,
            ),
        ),
        (
            "chamfer",
            assembly(
                CutterShape::Chamfer {
                    included_angle_rad: FRAC_PI_2,
                    tip_diameter_mm: 1.,
                },
                6.,
                12.,
                None,
            ),
        ),
        ("lollipop", assembly(CutterShape::Lollipop, 6., 5.8, neck())),
        (
            "dovetail",
            assembly(
                CutterShape::Dovetail {
                    flank_angle_rad: 1.,
                },
                6.,
                2.,
                neck(),
            ),
        ),
    ] {
        let bodies = cutting_bodies(&tool, error, 0.).unwrap();
        let ball = matches!(bodies[0].form, Form::Ball { .. });
        assert_eq!(ball, name == "ball", "{name}");
        let top = tool.cutter().definition().cutting_length_mm;
        for i in 1..200 {
            let h = top * i as f64 / 200.;
            let r = tool.cutter().radius_at(h).unwrap().radius_mm;
            let (mut inside, mut outside) = (0f64, 0f64);
            for b in &bodies {
                match &b.form {
                    Form::Ball { radius } => {
                        let at = |radius: f64| {
                            let up = h - b.heights[0];
                            (radius * radius - up * up).max(0.).sqrt()
                        };
                        inside = inside.max(at(radius[0]));
                        // The part of the ball above its middle is inside the
                        // flank.
                        outside = outside.max(at(radius[1]));
                    }
                    Form::Turned { outer, inner } => {
                        if outer.clip([h; 2]).is_some() {
                            outside = outside.max(outer.wide([h; 2]));
                        }
                        inside = inside.max(inner.as_ref().unwrap().wide([h; 2]));
                    }
                }
            }
            assert!(inside <= r + 1e-9, "{name} at {h}: {inside} beyond {r}");
            assert!(outside >= r - 1e-9, "{name} at {h}: {outside} within {r}");
            let step = 1e-4;
            let next = tool.cutter().radius_at(h - step).unwrap().radius_mm;
            let slope = ((r - next) / step).abs();
            if slope < 5. {
                let most = 1.2 * error * (1. + slope * slope).sqrt() + 1e-9;
                assert!(
                    outside - inside <= 2. * most,
                    "{name} at {h}: {inside} {outside}"
                );
            }
        }
    }
}

fn stock(cell: f64) -> DexelStock {
    DexelStock::new(DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0.; 3],
        max_mm: [8., 7., 6.],
        cell_size_mm: cell,
        max_rays: 1_000_000,
        max_intervals: 10_000_000,
        blank: None,
    })
    .unwrap()
}
fn motion(curve: Curve) -> Motion {
    Motion {
        id: 1,
        operation: "op".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve,
        feed_mm_min: Some(500.),
        axis: AxisLaw::Fixed,
    }
}

/// A turning tool's sweep is shared out by rows: put together, whatever their
/// number, they are the sweep made in one go, to the last bit.
#[test]
fn a_sweep_in_parts_is_the_sweep() {
    let base = stock(0.1);
    let options = SweepOptions::default();
    for (name, shape) in [
        ("flat", CutterShape::Flat),
        ("ball", CutterShape::Ball),
        (
            "bull",
            CutterShape::Bull {
                corner_radius_mm: 0.5,
            },
        ),
    ] {
        let tool = assembly(shape, 3., 12., None);
        let start = [0.1f64.sin(), 0., 0.1f64.cos()];
        let mut cut = motion(Curve::Line {
            start: [1.5, 2., 5.2],
            end: [6.5, 5., 4.9],
        });
        cut.axis = AxisLaw::Turn {
            start,
            about: [0., 1., 0.],
            angle_rad: -0.2,
        };
        let pose = PoseMove::of(&cut, &WorkFrame::identity(), 1e-5, None).unwrap();
        let bodies = cutting_bodies(&tool, options.chord_error_mm, 0.).unwrap();
        let mut kernel = base.pose_kernel(&pose, 1., &bodies, options).unwrap();
        let mut changed = 0;
        for a in 0..3 {
            let shadows = DexelStock::shadows(&mut kernel, &bodies, a).unwrap();
            let [first, last] = all_rows(&base.shadow_rows(a, &shadows)).unwrap();
            let rows = |kernel: &mut Kernel, rows| {
                let sight = (&bodies[..], &shadows[..]);
                base.cut_rows(
                    (a, rows),
                    sight,
                    kernel,
                    options,
                    u64::MAX,
                    &crate::stock::NEVER,
                )
                .unwrap()
            };
            let whole = rows(&mut kernel, [first, last]);
            for size in [1, 3, 7] {
                let mut parts = Rows::default();
                for from in (first..=last).step_by(size) {
                    let mut fresh = base.pose_kernel(&pose, 1., &bodies, options).unwrap();
                    let part = rows(&mut fresh, [from, (from + size - 1).min(last)]);
                    parts.changes.extend(part.changes);
                    parts.contact |= part.contact;
                    parts.visits += part.visits;
                }
                assert_eq!(parts.changes, whole.changes, "{name} {a} {size}");
                assert_eq!((parts.contact, parts.visits), (whole.contact, whole.visits));
            }
            changed += whole.changes.len();
        }
        assert!(changed > 500, "{name}: {changed}");
        // And so it is as the run asks for it.
        let delta = base
            .preview_sweep_pose(&tool, &cut, &pose, 1., options, &crate::stock::NEVER)
            .unwrap();
        assert_eq!(delta.changes().len(), changed, "{name}");
    }
}

/// The same move along each signed stock axis through both kernels: what one
/// calls certain the other calls possible, on every ray, and the general
/// kernel leaves at most a third more undecided than the exact one.
#[test]
fn the_general_kernel_agrees_with_the_signed_axes() {
    let options = SweepOptions::default();
    let base = stock(0.25);
    let centre = [4., 3.5, 3.];
    for (name, tool) in [
        ("flat", assembly(CutterShape::Flat, 3., 12., None)),
        ("ball", assembly(CutterShape::Ball, 3., 12., None)),
        (
            "chamfer",
            assembly(
                CutterShape::Chamfer {
                    included_angle_rad: FRAC_PI_2,
                    tip_diameter_mm: 1.,
                },
                3.,
                12.,
                None,
            ),
        ),
    ] {
        for (z, x) in [
            ([0., 0., 1.], [1., 0., 0.]),
            ([0., 0., -1.], [1., 0., 0.]),
            ([1., 0., 0.], [0., 1., 0.]),
            ([-1., 0., 0.], [0., 0., 1.]),
            ([0., 1., 0.], [0., 0., 1.]),
            ([0., -1., 0.], [1., 0., 0.]),
        ] {
            let frame = WorkFrame {
                origin_mm: centre,
                x,
                y: [
                    z[1] * x[2] - z[2] * x[1],
                    z[2] * x[0] - z[0] * x[2],
                    z[0] * x[1] - z[1] * x[0],
                ],
                z,
            };
            for curve in [
                Curve::Line {
                    start: [-6., -0.4, 1.3],
                    end: [6., 0.9, 1.3],
                },
                Curve::Line {
                    start: [-3., -2., 2.2],
                    end: [2., 1., 0.6],
                },
                Curve::Line {
                    start: [0.3, 0.2, 5.],
                    end: [0.3, 0.2, 0.4],
                },
                Curve::Arc {
                    start: [2., 0., 1.1],
                    end: [-2., 0., 1.1],
                    center: [0., 0., 1.1],
                    plane: Plane::Xy,
                    sweep_rad: std::f64::consts::PI,
                },
            ] {
                let local = motion(curve);
                let pose = PoseMove::of(&local, &frame, 1e-5, None).unwrap();
                let exact = base
                    .preview_sweep_pose(&tool, &local, &pose, 1., options, &crate::stock::NEVER)
                    .unwrap();
                let setup = (local.clone(), frame.clone());
                let general = base
                    .sweep_pose(
                        &tool,
                        &local,
                        Some(&setup),
                        &pose,
                        1.,
                        options,
                        &crate::stock::NEVER,
                    )
                    .unwrap();
                let mut cut = [base.clone(), base.clone()];
                cut[0].apply_delta(&exact).unwrap();
                cut[1].apply_delta(&general).unwrap();
                for a in 0..3 {
                    for (i, (p, q)) in cut[0].rays(a).iter().zip(cut[1].rays(a)).enumerate() {
                        for (p, q) in [(p, q), (q, p)] {
                            assert!(
                                super::super::contains(q.possible.as_slice(), p.certain.as_slice()),
                                "{name} {z:?} grid {a} ray {i}: {p:?} {q:?}"
                            );
                        }
                    }
                }
                let [v, w] = [cut[0].volume(), cut[1].volume()];
                assert!(v.removed_lower_mm3 > 1., "{name} {z:?}: {v:?}");
                for a in 0..3 {
                    let open = [&v, &w].map(|v| v.grids_mm3[a][1] - v.grids_mm3[a][0]);
                    assert!(
                        open[1] <= 1.34 * open[0] + 0.05,
                        "{name} {z:?} grid {a}: {open:?}"
                    );
                }
            }
        }
    }
}

/// The outline of a tilted cylinder on a grid: every ray a pose of the tool
/// can meet is inside its shadow's row.
#[test]
fn a_shadow_covers_the_body_it_is_of() {
    let mut rng = Lcg(77);
    for _ in 0..60 {
        let from = rng.direction();
        let about = {
            let v = rng.direction();
            let across = along(v, from, -dot(v, from));
            let length = dot(across, across).sqrt();
            if length < 0.05 {
                continue;
            }
            across.map(|v| v / length)
        };
        let pose = PoseMove::of(
            &Motion {
                axis: AxisLaw::Turn {
                    start: from,
                    about,
                    angle_rad: 0.4,
                },
                ..motion(Curve::Line {
                    start: [0., 0., 0.],
                    end: [3., -2., 1.],
                })
            },
            &WorkFrame::identity(),
            1e-5,
            None,
        )
        .unwrap();
        let n = Node::new(&pose.piece(0., 1.).unwrap());
        let body = Body::turned(Solid::cylinder([0., 9.], 2.), None, [true; 2]);
        for a in 0..3 {
            let axes = grid(a);
            let shadow = Shadow::new(&n, 0, 0, &body, axes, 1e-6);
            for _ in 0..200 {
                // A point of the tool at some time.
                let at = pose.pose(rng.next()).unwrap();
                let across = {
                    let v = rng.direction();
                    let w = along(v, at.axis, -dot(v, at.axis));
                    let length = dot(w, w).sqrt().max(1e-3);
                    w.map(|x| x / length)
                };
                let p = along(
                    along(at.tip, at.axis, rng.range(0., 9.)),
                    rotate(at.axis, rng.range(0., 6.), across),
                    rng.range(0., 2.) * 0.999,
                );
                assert!(shadow.depth[0] <= p[a] && p[a] <= shadow.depth[1]);
                let row = shadow.row([p[axes[2]] - 0.05, p[axes[2]] + 0.02]).unwrap();
                assert!(
                    row[0] <= p[axes[1]] && p[axes[1]] <= row[1],
                    "{p:?} {row:?}"
                );
            }
        }
    }
}

/// The picture's stock against the tool's own shape: an end a cut made lies on
/// the surface of what the tool swept, and its slope is that surface's; a
/// line between its ends holds nothing the tool passed through. The oracle
/// walks the move and measures the distance to the cutter, by none of the
/// sweep's formulas.
#[test]
fn the_picture_is_the_surface_the_tool_leaves() {
    let options = SweepOptions::default();
    for (name, shape) in [
        ("flat", CutterShape::Flat),
        ("ball", CutterShape::Ball),
        (
            "bull",
            CutterShape::Bull {
                corner_radius_mm: 0.5,
            },
        ),
    ] {
        let radius = 1.5;
        let tool = assembly(shape.clone(), 2. * radius, 12., None);
        let start = [0.3f64.sin(), 0., 0.3f64.cos()];
        let (from, to) = ([1.5, 2., 4.2], [6.5, 5., 3.9]);
        let mut cut = motion(Curve::Line {
            start: from,
            end: to,
        });
        cut.axis = AxisLaw::Turn {
            start,
            about: [0., 1., 0.],
            angle_rad: -0.5,
        };
        // How far a point is from the cutter at `t`, inside below zero.
        let at = |p: Vec3, t: f64| {
            let axis = rotate([0., 1., 0.], -0.5 * t, start);
            let q: Vec3 = std::array::from_fn(|k| p[k] - from[k] - t * (to[k] - from[k]));
            let h = dot(q, axis);
            let rho = (dot(q, q) - h * h).max(0.).sqrt();
            match shape {
                CutterShape::Ball if h < radius => rho.hypot(h - radius) - radius,
                CutterShape::Bull {
                    corner_radius_mm: c,
                } if h < c && rho > radius - c => (rho - radius + c).hypot(h - c) - c,
                _ => (rho - radius).max(-h),
            }
        };
        let swept = |p: Vec3| {
            let n = 400;
            let near = (0..=n)
                .map(|i| f64::from(i) / f64::from(n))
                .min_by(|a, b| at(p, *a).total_cmp(&at(p, *b)))
                .unwrap();
            let step = 1. / f64::from(n);
            let (mut a, mut b) = ((near - step).max(0.), (near + step).min(1.));
            for _ in 0..40 {
                let (c, d) = (a + (b - a) / 3., b - (b - a) / 3.);
                if at(p, c) < at(p, d) { b = d } else { a = c }
            }
            at(p, a).min(at(p, near))
        };
        let pose = PoseMove::of(&cut, &WorkFrame::identity(), 1e-5, None).unwrap();
        let mut shown = Shown::new(stock(0.1).spec(), Some(0.13), &crate::stock::NEVER).unwrap();
        let changed = shown
            .cut(&tool, &pose, options, &crate::stock::NEVER)
            .unwrap();
        assert!(changed.len() > 1500, "{name}: {}", changed.len());
        let (spec, grid) = (shown.spec().clone(), shown.grid());
        let (mut ends, mut sloped, mut off) = (0, 0, 0);
        for (axis, index) in changed.into_iter().step_by(3) {
            let (a, index) = (axis as usize, index as usize);
            let [u, v] = DexelGrid::cross(a);
            let mut p = [0.; 3];
            p[u] = spec.min_mm[u] + ((index % grid.cells[u]) as f64 + 0.5) * grid.step_mm[u];
            p[v] = spec.min_mm[v] + ((index / grid.cells[u]) as f64 + 0.5) * grid.step_mm[v];
            let line = &shown.line(a, index).unwrap();
            for s in line {
                for i in 1..20 {
                    p[a] = s[0].at + (s[1].at - s[0].at) * f64::from(i) / 20.;
                    assert!(
                        swept(p) > -0.01,
                        "{name}: material where the tool was, {p:?}, {}, {s:?}",
                        swept(p)
                    );
                }
            }
            for end in line.iter().flatten() {
                if end.at == spec.min_mm[a] || end.at == spec.max_mm[a] {
                    continue;
                }
                p[a] = end.at;
                let d = swept(p);
                assert!(d.abs() < 0.01, "{name}: {d} off the surface at {p:?}");
                ends += 1;
                let along: Vec3 = std::array::from_fn(|k| {
                    let (mut q, mut r) = (p, p);
                    q[k] += 1e-3;
                    r[k] -= 1e-3;
                    (swept(q) - swept(r)) / 2e-3
                });
                if along[a].abs() < 0.2 {
                    continue;
                }
                sloped += 1;
                let truth = [-along[u] / along[a], -along[v] / along[a]];
                let error = (0..2)
                    .map(|k| (truth[k] - f64::from(end.slope[k])).abs())
                    .fold(0., f64::max);
                off += i32::from(error > 0.08 * (1. + truth[0].hypot(truth[1])));
            }
        }
        // An end on an edge has two slopes, and the picture one of them.
        assert!(ends > 400 && sloped > 300, "{name}: {ends} {sloped}");
        assert!(
            f64::from(off) < 0.03 * f64::from(sloped),
            "{name}: {off} of {sloped}"
        );
    }
}
