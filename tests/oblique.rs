//! A cutter against a mesh along any axis (#4, #6): the drop against the
//! existing drop cutter, closed forms and dense samples of the surface; the
//! gouge proof against closed forms and a sampled motion of the whole tool.
use camlib::{
    kinematics::{PoseMove, rotate, turn_between},
    motion::*,
    surface::{
        SurfaceMesh, SurfaceWork,
        oblique::{ObliqueSurface, PoseClearance},
    },
    tool::*,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn never() -> bool {
    false
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn sum(terms: &[(f64, Vec3)]) -> Vec3 {
    std::array::from_fn(|i| terms.iter().map(|(k, v)| k * v[i]).sum())
}
fn far(a: Vec3, b: Vec3) -> f64 {
    let d = sum(&[(1., a), (-1., b)]);
    dot(d, d).sqrt()
}
fn unit(a: Vec3) -> Vec3 {
    let n = dot(a, a).sqrt();
    a.map(|v| v / n)
}
/// Numbers in [-1, 1), the same every run.
fn random(seed: u64) -> impl FnMut() -> f64 {
    let mut state = seed;
    move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 52) as f64 - 1.
    }
}

fn mesh(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> SurfaceMesh {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: triangles.into(),
        surface_error_mm,
        source: serde_json::json!({}),
    }
}
fn index(triangles: Vec<[Vec3; 3]>, error: f64) -> ObliqueSurface {
    ObliqueSurface::new(&mesh(triangles, error), &never).unwrap()
}
/// A closed box, its facets facing out.
fn cuboid(lo: Vec3, hi: Vec3) -> Vec<[Vec3; 3]> {
    let p = |x: usize, y: usize, z: usize| {
        [
            [lo[0], hi[0]][x],
            [lo[1], hi[1]][y],
            [lo[2], hi[2]][z],
        ]
    };
    let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| [[a, b, c], [a, c, d]];
    [
        quad(p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)),
        quad(p(0, 0, 0), p(0, 1, 0), p(1, 1, 0), p(1, 0, 0)),
        quad(p(0, 0, 0), p(1, 0, 0), p(1, 0, 1), p(0, 0, 1)),
        quad(p(0, 1, 0), p(0, 1, 1), p(1, 1, 1), p(1, 1, 0)),
        quad(p(0, 0, 0), p(0, 0, 1), p(0, 1, 1), p(0, 1, 0)),
        quad(p(1, 0, 0), p(1, 1, 0), p(1, 1, 1), p(1, 0, 1)),
    ]
    .concat()
}
/// A closed sphere about the origin, its vertices on it: `n` slices from pole
/// to pole and `2 n` round.
fn sphere(radius: f64, n: usize) -> Vec<[Vec3; 3]> {
    let p = |i: usize, j: usize| {
        if i == 0 || i == n {
            return [0., 0., if i == 0 { radius } else { -radius }];
        }
        let (s, c) = (PI * i as f64 / n as f64).sin_cos();
        let (y, x) = (PI * (j % (2 * n)) as f64 / n as f64).sin_cos();
        [radius * s * x, radius * s * y, radius * c]
    };
    let mut out = vec![];
    for i in 0..n {
        for j in 0..2 * n {
            if i > 0 {
                out.push([p(i, j), p(i + 1, j), p(i, j + 1)]);
            }
            if i + 1 < n {
                out.push([p(i, j + 1), p(i + 1, j), p(i + 1, j + 1)]);
            }
        }
    }
    out
}
fn wave(x: f64, y: f64) -> f64 {
    1.5 * (0.6 * x).sin() + 1.1 * (0.5 * y + 0.3 * x).cos()
}
/// An open curved surface over [-12, 12] squared, `n` cells a side.
fn waves(n: usize) -> Vec<[Vec3; 3]> {
    let p = |i: usize, j: usize| {
        let [x, y] = [i, j].map(|k| -12. + 24. * k as f64 / n as f64);
        [x, y, wave(x, y)]
    };
    let mut out = vec![];
    for i in 0..n {
        for j in 0..n {
            out.push([p(i, j), p(i + 1, j), p(i, j + 1)]);
            out.push([p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)]);
        }
    }
    out
}

fn cutter(shape: CutterShape, diameter: f64, cutting: f64) -> Cutter {
    Cutter {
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
        neck: None,
    }
}
/// The cutter in a holder of radius 8 from 40 to 70 above the tip.
fn assembly(cutter: Cutter) -> PreparedAssembly {
    ToolAssembly {
        id: "t".into(),
        cutter,
        stickout_mm: 40.,
        gauge_length_mm: 70.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 70.,
            radius_min_mm: 8.,
            radius_max_mm: 8.,
        }],
    }
    .prepare()
    .unwrap()
}
/// A move in the part's own frame, its axis turning from `a` to `b`.
fn swing(tip: [Vec3; 2], a: Vec3, b: Vec3) -> PoseMove {
    let motion = Motion {
        id: 1,
        operation: "op".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: tip[0],
            end: tip[1],
        },
        feed_mm_min: Some(500.),
        axis: turn_between(a, b).unwrap(),
    };
    PoseMove::of(&motion, &WorkFrame::identity(), 1e-6, None).unwrap()
}
fn check(surface: &ObliqueSurface, tool: &PreparedAssembly, pose: &PoseMove) -> PoseClearance {
    surface
        .check_move(tool, pose, 0.02, 0., 100_000, &never)
        .unwrap()
}
fn clear(found: &PoseClearance) -> bool {
    *found == PoseClearance::Clear
}

/// The lower side of the cutters below at radius `d`, written out.
fn lower(shape: &CutterShape, radius: f64, d: f64) -> f64 {
    let round = |r: f64, d: f64| r - (r * r - d * d).max(0.).sqrt();
    match *shape {
        CutterShape::Flat => 0.,
        CutterShape::Ball => round(radius, d),
        CutterShape::Bull {
            corner_radius_mm: c,
        } => round(c, (d - (radius - c)).max(0.)),
        CutterShape::Drill { point_angle_rad: a } => d / (a / 2.).tan(),
        // Widest at radius 5, 15 up, a flank arc of 51 and a corner of 1:
        // centres at (-46, 15) and (2, 1), joining at radius 2.96.
        CutterShape::Barrel { .. } if d <= 2.96 => round(1., (d - 2.).max(0.)),
        CutterShape::Barrel { .. } => 15. - (51f64 * 51. - (d + 46.).powi(2)).max(0.).sqrt(),
        // A ball of 2 to radius 1.6, height 0.8, then 4 up for 3 out.
        CutterShape::TaperedBall { .. } if d <= 1.6 => round(2., d),
        CutterShape::TaperedBall { .. } => 0.8 + (d - 1.6) / 0.75,
        _ => unreachable!("not among the cutters below"),
    }
}
fn cutters() -> Vec<Cutter> {
    vec![
        cutter(CutterShape::Flat, 6., 12.),
        cutter(CutterShape::Ball, 6., 12.),
        cutter(
            CutterShape::Bull {
                corner_radius_mm: 0.8,
            },
            6.,
            12.,
        ),
        cutter(
            CutterShape::Drill {
                point_angle_rad: 2.,
            },
            6.,
            12.,
        ),
        cutter(
            CutterShape::Barrel {
                flank_radius_mm: 51.,
                corner_radius_mm: 1.,
                widest_height_mm: 15.,
            },
            10.,
            20.,
        ),
        // Its full radius 0.8 + 3.4 / 0.75 up.
        cutter(
            CutterShape::TaperedBall {
                ball_radius_mm: 2.,
                taper_angle_rad: 0.75f64.atan(),
            },
            10.,
            0.8 + 3.4 / 0.75,
        ),
    ]
}

#[test]
fn along_z_it_is_the_existing_drop_cutter() {
    let mesh = mesh(waves(24), 0.);
    let old = mesh.prepare(-20., 1e-6, &never).unwrap();
    let new = ObliqueSurface::new(&mesh, &never).unwrap();
    let mut r = random(0x5eed_0001);
    for radius in [0.4, 3.] {
        let ball = cutter(CutterShape::Ball, 2. * radius, 12.).prepare().unwrap();
        for _ in 0..200 {
            let xy = [11. * r(), 11. * r()];
            for allowance in [0., 0.25] {
                let grown = radius + allowance;
                let contact = old
                    .contact(xy, grown, &mut SurfaceWork::default(), &never)
                    .unwrap();
                assert!(!contact.on_base());
                // Both give the ball's centre: the tip is the ball's own
                // radius below it.
                let found = new
                    .drop(&ball, [xy[0], xy[1], 0.], [0., 0., 1.], allowance)
                    .unwrap()
                    .unwrap();
                let tip = contact.center_z - radius;
                assert!((found.lift_mm - tip).abs() < 1e-9, "{xy:?}: {found:?} {tip}");
                assert!(far(found.normal, contact.contact_normal(xy, grown)) < 1e-6);
                let [x, y] = contact.contact_xy(xy);
                assert!((found.point[0] - x).hypot(found.point[1] - y) < 1e-6);
            }
        }
    }
}

/// At the drop's lift no sampled point of the surface is inside the cutter,
/// and the contact it names is on both: so the lift is the least, for every
/// cutter from any direction.
#[test]
fn the_cutter_rests_on_the_surface_from_any_direction() {
    let triangles = waves(10);
    let surface = index(triangles.clone(), 0.);
    let mut points = vec![];
    for [a, b, c] in &triangles {
        for i in 0..=24 {
            for j in 0..=24 - i {
                let (u, v) = (i as f64 / 24., j as f64 / 24.);
                points.push(sum(&[(1. - u - v, *a), (u, *b), (v, *c)]));
            }
        }
    }
    let mut r = random(0x5eed_0002);
    for cutter in cutters() {
        let radius = cutter.diameter_mm / 2.;
        let prepared = cutter.prepare().unwrap();
        for turn in 0..12 {
            // Leaning up to 60 degrees, and from below.
            let up = if turn < 9 { 0.8 + 0.4 * r() } else { -1. };
            let axis = unit([0.6 * r(), 0.6 * r(), up]);
            let base = [4. * r(), 4. * r(), r()];
            let found = surface.drop(&prepared, base, axis, 0.).unwrap().unwrap();
            let place = |p: Vec3| {
                let d = sum(&[(1., p), (-1., base), (-found.lift_mm, axis)]);
                let h = dot(d, axis);
                let across = sum(&[(1., d), (-h, axis)]);
                (dot(across, across).sqrt(), h)
            };
            for p in &points {
                let (d, h) = place(*p);
                if d < radius {
                    let over = h - lower(&cutter.shape, radius, d);
                    assert!(over < 1e-9, "{:?} {axis:?}: {over} inside", cutter.shape);
                }
            }
            let (d, h) = place(found.point);
            assert!(d < radius + 1e-9, "{:?} {axis:?}", cutter.shape);
            let gap = h - lower(&cutter.shape, radius, d.min(radius));
            assert!(gap.abs() < 1e-7, "{:?} {axis:?}: {gap}", cutter.shape);
            // The point is on one of the triangles.
            let on = triangles.iter().any(|&[a, b, c]| {
                let n = cross(sum(&[(1., b), (-1., a)]), sum(&[(1., c), (-1., a)]));
                let size = dot(n, n);
                let part = |p: Vec3, q: Vec3| {
                    let e = cross(
                        sum(&[(1., q), (-1., p)]),
                        sum(&[(1., found.point), (-1., p)]),
                    );
                    dot(e, n) / size
                };
                let off = dot(sum(&[(1., found.point), (-1., a)]), n) / size.sqrt();
                off.abs() < 1e-9
                    && [part(a, b), part(b, c), part(c, a)]
                        .iter()
                        .all(|s| *s > -1e-9)
            });
            assert!(on, "{:?} {axis:?}: {:?}", cutter.shape, found.point);
            // The normal is toward the cutter.
            assert!(dot(found.normal, axis) > -1e-9);
            assert!((dot(found.normal, found.normal) - 1.).abs() < 1e-9);
        }
    }
}

#[test]
fn exact_rests() {
    let plane = index(cuboid([-100., -100., -10.], [100., 100., 0.]), 0.);
    let (sin, cos) = 0.35f64.sin_cos();
    let axis = [sin, 0., cos];
    let base = [3., -4., 7.];
    for allowance in [0., 0.3] {
        // A ball's centre stands its radius over the plane: from the base,
        // 7 + (lift + 3) cos = 3 + allowance.
        let ball = cutter(CutterShape::Ball, 6., 12.).prepare().unwrap();
        let found = plane.drop(&ball, base, axis, allowance).unwrap().unwrap();
        let lift = (3. + allowance - 7.) / cos - 3.;
        assert!((found.lift_mm - lift).abs() < 1e-9, "{found:?} {lift}");
        assert!(far(found.normal, [0., 0., 1.]) < 1e-9);
        let center = sum(&[(1., base), (lift + 3., axis)]);
        assert!(far(found.point, [center[0], center[1], 0.]) < 1e-9);
        // A tilted flat cutter stands on the low point of its edge, 3 sin
        // below its tip centre and 3 cos from it along x.
        let flat = cutter(CutterShape::Flat, 6., 12.).prepare().unwrap();
        let found = plane.drop(&flat, base, axis, allowance).unwrap().unwrap();
        let lift = (3. * sin + allowance - 7.) / cos;
        assert!((found.lift_mm - lift).abs() < 1e-9, "{found:?} {lift}");
        let x = 3. + lift * sin + 3. * cos;
        assert!(far(found.point, [x, -4., 0.]) < 1e-9, "{found:?}");
        assert!(far(found.normal, [0., 0., 1.]) < 1e-9);
    }
    // Upright on the plane, and beside the block.
    let up = [0., 0., 1.];
    for c in cutters() {
        let c = c.prepare().unwrap();
        let found = plane.drop(&c, base, up, 0.5).unwrap().unwrap();
        assert!((found.lift_mm + 6.5).abs() < 1e-9, "{found:?}");
        assert_eq!(plane.drop(&c, [150., 0., 0.], up, 0.5).unwrap(), None);
        // 2 mm off its side every one of them still catches it.
        let near = plane.drop(&c, [102., 0., 0.], up, 0.).unwrap();
        assert!(near.unwrap().lift_mm < 1e-9);
    }
    // A ball over a sharp corner: the corner at (100, 100, 0), a ball of 3
    // with its axis 1 and 2 off it stands sqrt(9 - 5) over it, less 3.
    let ball = cutter(CutterShape::Ball, 6., 12.).prepare().unwrap();
    let found = plane.drop(&ball, [101., 102., 5.], up, 0.).unwrap().unwrap();
    assert!((found.lift_mm - (2. - 3. - 5.)).abs() < 1e-9, "{found:?}");
    assert!(far(found.point, [100., 100., 0.]) < 1e-9);
    assert!(far(found.normal, [1. / 3., 2. / 3., 2. / 3.]) < 1e-9);

    // What cannot be asked is refused by name.
    let refused = |e: Result<_, String>, words: &str| {
        let e = e.err().unwrap();
        assert!(e.contains(words), "{e}");
    };
    let beam = cutter(CutterShape::BEAM, 1., 5.).prepare().unwrap();
    refused(plane.drop(&beam, base, up, 0.), "use a flat, ball");
    refused(plane.drop(&ball, base, up, -0.1), "not negative");
    refused(plane.drop(&ball, base, [0., 0., 1.1], 0.), "unit vector");
}

#[test]
fn a_ball_rests_on_a_sphere_and_a_barrel_on_a_cylinder() {
    // Vertices are on the sphere, 1.5 degrees apart both ways, so facets are
    // inside it by at most twice 20 (1 - cos 0.75): the ball's lift is the
    // sphere's, less that.
    let surface = index(sphere(20., 120), 0.);
    let ball = cutter(CutterShape::Ball, 6., 12.).prepare().unwrap();
    let sag = 40. * (1. - (PI / 240.).cos());
    let mut r = random(0x5eed_0003);
    for _ in 0..100 {
        let axis = unit([r(), r(), r()]);
        let side = unit(cross(axis, [r(), r(), r()]));
        let off = 15. * r();
        // Centres 23 apart, the tip 3 below the ball's.
        let exact = (23f64 * 23. - off * off).sqrt() - 3.;
        let base = sum(&[(off, side)]);
        let found = surface.drop(&ball, base, axis, 0.).unwrap().unwrap();
        // The slope of the line of centres turns a sag along it into a lift.
        let most = sag * 23. / (exact + 3.);
        assert!(
            found.lift_mm <= exact + 1e-9 && found.lift_mm > exact - 1.01 * most - 1e-9,
            "{off}: {found:?} {exact}"
        );
    }

    // A cylinder of radius 10 along y as 360 flats, a vertex line on top.
    let round = |k: usize, y: f64| {
        let (s, c) = (TAU * (k % 360) as f64 / 360.).sin_cos();
        [10. * s, y, 10. * c]
    };
    let mut triangles = vec![];
    for k in 0..360 {
        let (a, b) = (round(k, -60.), round(k, 60.));
        let (c, d) = (round(k + 1, -60.), round(k + 1, 60.));
        triangles.push([a, c, b]);
        triangles.push([c, d, b]);
    }
    let surface = index(triangles, 0.);
    // The barrel of `lower` leaning 85 degrees across the cylinder, its
    // flank on the middle of a flat: by hand from (8.3), with the flank's
    // centre (-46, 15) and radius 51.
    let barrel = cutters().swap_remove(4).prepare().unwrap();
    for k in [0usize, 30, 217] {
        let (s, c) = (TAU * (k as f64 + 0.5) / 360.).sin_cos();
        let n = [s, 0., c];
        let mut p = n.map(|v| v * 10. * (PI / 360.).cos());
        p[1] = 7.;
        let (lean, up) = (85f64.to_radians().sin(), 85f64.to_radians().cos());
        // Leaning along the cylinder, so the flank crosses no edge first.
        let axis = [up * n[0], lean, up * n[2]];
        // The cutter's radial direction to the contact is across the axis,
        // toward the part.
        let e = [-lean * n[0], up, -lean * n[2]];
        assert!(dot(e, axis).abs() < 1e-12);
        let tip = sum(&[(1., p), (51., n), (-15., axis), (46., e)]);
        let placed = barrel.tip_for_contact(p, n, axis, [0., 1., 0.]).unwrap();
        assert!(far(placed, tip) < 1e-9, "{placed:?} {tip:?}");
        let base = sum(&[(1., tip), (12., axis)]);
        let found = surface.drop(&barrel, base, axis, 0.).unwrap().unwrap();
        assert!((found.lift_mm + 12.).abs() < 1e-7, "{found:?}");
        assert!(dot(found.normal, n) > 1. - 1e-9, "{found:?}");
        // The contact is on that flat, at the height it was placed for.
        assert!((found.point[1] - p[1]).abs() < 1e-3, "{found:?} {p:?}");
    }
}

/// The tip for a ball of radius 3 on a sphere of radius 20 at `angle` from
/// the top in the xz plane, leading by 15 degrees, and its axis: (8.1).
fn on_dome(angle: f64, sunk: f64) -> (Vec3, Vec3) {
    let (s, c) = angle.sin_cos();
    let (n, f) = ([s, 0., c], [c, 0., -s]);
    let (lead, cos) = 15f64.to_radians().sin_cos();
    let axis = sum(&[(lead, f), (cos, n)]);
    (sum(&[(20. + 3. - sunk, n), (-3., axis)]), axis)
}

#[test]
fn a_ball_led_over_a_dome_is_proven_and_sunk_is_a_gouge() {
    // Vertices 2 degrees apart both ways: facets are inside the sphere by at
    // most twice 20 (1 - cos 1).
    let sag = 40. * (1. - 1f64.to_radians().cos());
    let error = 0.0062;
    assert!(sag < error);
    let surface = index(sphere(20., 90), error);
    let tool = assembly(cutter(CutterShape::Ball, 6., 12.));
    let step = 2f64.to_radians();
    for k in 0..12 {
        let from = 0.1 + step * k as f64;
        let (a, b) = (on_dome(from, 0.), on_dome(from + step, 0.));
        // The centre's chord dips 23 (1 - cos 1 degree) = 0.0035 mm.
        let found = surface
            .check_move(&tool, &swing([a.0, b.0], a.1, b.1), 0.02, 1., 2_000, &never)
            .unwrap();
        assert!(clear(&found), "{k}: {found:?}");
        // 0.05 mm down the surface is that deep in the ball, give or take
        // the facets and the dip.
        let (a, b) = (on_dome(from, 0.05), on_dome(from + step, 0.05));
        let PoseClearance::Gouge {
            at,
            depth_mm,
            point,
        } = check(&surface, &tool, &swing([a.0, b.0], a.1, b.1))
        else {
            panic!("a sunk pass is a gouge");
        };
        assert!((0. ..=1.).contains(&at));
        assert!(depth_mm > 0.05 - sag && depth_mm < 0.0536, "{depth_mm}");
        assert!((dot(point, point).sqrt() - 20.).abs() < sag + 1e-9);
    }
}

#[test]
fn a_gouge_only_between_the_ends_is_caught() {
    // A fin 0.2 wide and 1 high in the middle of a flat cutter's move at
    // half its height: both ends are 7 mm clear of it.
    let mut part = cuboid([-30., -30., -10.], [30., 30., 0.]);
    part.extend(cuboid([-0.1, -5., 0.], [0.1, 5., 1.]));
    let surface = index(part, 0.);
    let tool = assembly(cutter(CutterShape::Flat, 6., 12.));
    let up = [0., 0., 1.];
    let found = check(
        &surface,
        &tool,
        &swing([[-10., 0., 0.5], [10., 0., 0.5]], up, up),
    );
    let PoseClearance::Gouge {
        at,
        depth_mm,
        point,
    } = found
    else {
        panic!("{found:?}");
    };
    // Its top is 0.5 mm over the cutter's face wherever the edge is further.
    assert!((depth_mm - 0.5).abs() < 1e-6, "{depth_mm}");
    assert!((point[2] - 1.).abs() < 1e-9 && point[0].abs() < 0.1 + 1e-9);
    assert!((20. * at - 10.).abs() < 2.7, "{at}");
    // Over the fin, and beside it.
    for (y, z) in [(0., 1.), (8., 0.5)] {
        let pose = swing([[-10., y, z], [10., y, z]], up, up);
        assert!(clear(&check(&surface, &tool, &pose)), "{y} {z}");
    }

    // The tip stands and the axis swings 30 degrees either side of upright:
    // only on its way does the shank meet a small block 25 mm up.
    let surface = index(cuboid([-0.2, -0.2, 25.], [0.2, 0.2, 26.]), 0.);
    let (s, c) = 30f64.to_radians().sin_cos();
    let pose = swing([[0.; 3]; 2], [-s, 0., c], [s, 0., c]);
    let found = check(&surface, &tool, &pose);
    let PoseClearance::Gouge { at, depth_mm, .. } = found else {
        panic!("{found:?}");
    };
    assert!((depth_mm - 3.).abs() < 1e-3, "{depth_mm}");
    assert!((at - 0.5).abs() < 0.02, "{at}");
    // The same swing stopping short of it: the block's near corner is
    // atan(0.2 / 25) off upright, the shank's side asin(3 / 25).
    let least: f64 = (3. / 25f64).asin() + (0.2 / 25f64).atan() + 0.002;
    let near = [-least.sin(), 0., least.cos()];
    assert!(clear(&check(
        &surface,
        &tool,
        &swing([[0.; 3]; 2], [-s, 0., c], near)
    )));
}

#[test]
fn a_tilted_flat_cutters_heel() {
    // Leading by 10 degrees on a plane the low point of the edge carries it:
    // the tip is 5 sin 10 up.
    let (sin, cos) = 10f64.to_radians().sin_cos();
    let axis = [sin, 0., cos];
    let tool = assembly(cutter(CutterShape::Flat, 10., 12.));
    let floor = cuboid([-60., -60., -10.], [60., 60., 0.]);
    let surface = index(floor.clone(), 0.001);
    let pose = |sunk: f64| {
        let z = 5. * sin - sunk;
        swing([[-10., 0., z], [10., 0., z]], axis, axis)
    };
    assert!(clear(&check(&surface, &tool, &pose(0.))));
    // Sunk by `p` the plane is, between face and side, at most
    // p cos - x sin from the face and x cos + p sin from the side: equal at
    // x = p (cos - sin) / (cos + sin).
    let p = 0.05;
    let deep = p * cos - p * (cos - sin) / (cos + sin) * sin;
    let found = check(&surface, &tool, &pose(p));
    let PoseClearance::Gouge {
        depth_mm, point, ..
    } = found
    else {
        panic!("{found:?}");
    };
    assert!((depth_mm - deep).abs() < 1e-5, "{depth_mm} {deep}");
    assert!(point[2].abs() < 1e-9);
    // Between the two the proof says it does not know.
    let found = check(&surface, &tool, &pose(0.0215));
    let PoseClearance::Unproven { reason, .. } = found else {
        panic!("{found:?}");
    };
    assert!(reason.contains("gouge tolerance 0.02 mm"), "{reason}");

    // The heel is 10 cos 10 behind the contact and 10 sin 10 = 1.74 up: a
    // step 2 mm high behind it is met or missed by where it ends.
    let contact = 5. * cos;
    for (gap, expect) in [(0.1, true), (-0.3, false)] {
        let mut part = floor.clone();
        part.extend(cuboid([-40., -40., 0.], [contact - 10. * cos - gap, 40., 2.]));
        let surface = index(part, 0.001);
        let z = 5. * sin;
        let along = swing([[0., -10., z], [0., 10., z]], axis, axis);
        let found = check(&surface, &tool, &along);
        if expect {
            assert!(clear(&found), "{found:?}");
        } else {
            assert!(
                matches!(found, PoseClearance::Gouge { depth_mm, .. } if depth_mm > 0.02 && depth_mm < 0.3),
                "{found:?}"
            );
        }
    }
}

#[test]
fn what_is_not_proven_says_why() {
    let up = [0., 0., 1.];
    let block = cuboid([-30., -30., -10.], [30., 30., 0.]);
    let tool = assembly(cutter(CutterShape::Ball, 6., 12.));
    let across = |z: f64| swing([[-10., 0., z], [10., 0., z]], up, up);
    let reason = |found: PoseClearance| match found {
        PoseClearance::Unproven { reason, .. } => reason,
        other => panic!("{other:?}"),
    };
    // A mesh whose own error is over the tolerance: nothing in contact is
    // proven, what stands off by more is.
    let rough = index(block.clone(), 0.03);
    let why = reason(check(&rough, &tool, &across(0.)));
    assert!(why.contains("smaller surface_error_mm"), "{why}");
    assert!(clear(&check(&rough, &tool, &across(0.031))));
    assert!(matches!(
        check(&rough, &tool, &across(-0.051)),
        PoseClearance::Gouge { .. }
    ));
    // The work limit.
    let surface = index(block.clone(), 0.);
    // Leaning by 0.5 rad the ball dips 3 (1 - cos 0.5) = 0.37 below its tip.
    let (s, c) = 0.5f64.sin_cos();
    let swung = swing([[-10., 0., 0.5], [10., 0., 0.5]], [s, 0., c], [-s, 0., c]);
    let found = surface.check_move(&tool, &swung, 0.02, 0., 1, &never);
    let why = reason(found.unwrap());
    assert!(why.contains("work limit of 1 "), "{why}");
    assert!(clear(&check(&surface, &tool, &swung)));

    // The holder, radius 8 from 40 up, passes 0.5 from a post.
    let mut tall = block.clone();
    tall.extend(cuboid([-5., 8.5, 0.], [5., 20., 50.]));
    let surface = index(tall, 0.);
    let checked = |clearance: f64| {
        surface
            .check_move(&tool, &across(0.), 0.02, clearance, 10_000, &never)
            .unwrap()
    };
    assert!(clear(&checked(0.49)));
    let why = reason(checked(0.6));
    assert!(why.contains("the holder comes within 0.5000 mm"), "{why}");

    // The holder reaches out through the top of a block; wholly inside it
    // nothing meets the surface at all.
    let huge = cuboid([-100., -100., -200.], [100., 100., 200.]);
    let found = check(&index(huge.clone(), 0.), &tool, &across(159.));
    assert!(
        matches!(found, PoseClearance::Gouge { .. }),
        "{found:?}"
    );
    let found = check(&index(huge.clone(), 0.), &tool, &across(0.));
    assert!(
        matches!(found, PoseClearance::Gouge { at, depth_mm, .. } if at == 0. && (depth_mm - 200.).abs() < 1e-9),
        "{found:?}"
    );
    // Without its floor the block is no longer closed.
    let open: Vec<_> = huge
        .into_iter()
        .filter(|t| t.iter().any(|p| p[2] > 0.))
        .collect();
    let why = reason(check(&index(open, 0.), &tool, &across(0.)));
    assert!(why.contains("not closed"), "{why}");

    // Numbers no check can take.
    for (tolerance, clearance) in [(0., 0.), (f64::NAN, 0.), (0.01, -1.)] {
        assert!(
            surface
                .check_move(&tool, &across(0.), tolerance, clearance, 100, &never)
                .is_err()
        );
    }
    assert!(
        surface
            .check_move(&tool, &across(0.), 0.02, 0., 100, &|| true)
            .unwrap_err()
            .contains("cancelled")
    );
}

/// Random moves of a turning tool past a wedge and a ball of facets, against
/// the same moves sampled: what the samples find inside the tool by more than
/// the tolerance is never called clear, and what they find nowhere near it is
/// always proven.
#[test]
fn random_moves_against_a_sampled_motion() {
    let mut part = sphere(4., 8);
    part.extend(cuboid([5., -6., -3.], [9., 6., 2.]));
    let mut points = vec![];
    for [a, b, c] in &part {
        let size = far(*a, *b).max(far(*b, *c)).max(far(*a, *c));
        let n = (size / 0.5).ceil() as usize;
        for i in 0..=n {
            for j in 0..=n - i {
                let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                points.push(sum(&[(1. - u - v, *a), (u, *b), (v, *c)]));
            }
        }
    }
    let surface = index(part, 0.);
    let tools: Vec<_> = cutters().into_iter().map(assembly).collect();
    let mut r = random(0x5eed_0004);
    let (mut hits, mut misses) = (0, 0);
    for k in 0..60 {
        let tool = &tools[k % tools.len()];
        let a = unit([r(), r(), 1.2 + r()]);
        let about = unit(cross(a, [r(), r(), r()]));
        let b = rotate(about, 0.5 * r(), a);
        let start = [2. + 13. * r(), 13. * r(), 4.5 + 5. * r()];
        let end = sum(&[(1., start), (4., [r(), r(), r()])]);
        let pose = swing([start, end], a, b);
        let radius = |h: f64| tool.radius_at(h).map_or(0., |s| s.radius_mm);
        let (mut inside, mut close) = (false, false);
        for i in 0..=20 {
            let at = pose.pose(i as f64 / 20.).unwrap();
            for p in &points {
                let d = sum(&[(1., *p), (-1., at.tip)]);
                let h = dot(d, at.axis);
                let across = (dot(d, d) - h * h).max(0.).sqrt();
                if across > 10. || !(-2. ..=72.).contains(&h) {
                    continue;
                }
                // A diamond of half height and width 0.1 about the point in
                // the tool holds a ball of 0.07 (the tool's own steps out
                // only add to it).
                let least = radius(h - 0.1).min(radius(h + 0.1)).min(radius(h));
                inside |= h > 0.1 && h < 69.9 && across + 0.1 < least;
                // How far a point of the surface near the tool may be from
                // every sample: 0.29 among points 0.5 apart, and half a step
                // of the move, 0.18 at the tip and 0.0125 rad about it.
                let m = 0.5 + 0.013 * h.abs();
                close |= [-1., -0.5, 0., 0.5, 1.]
                    .iter()
                    .any(|j| across < radius(h + j * m) + m);
            }
        }
        let found = surface
            .check_move(tool, &pose, 0.02, 0., 200_000, &never)
            .unwrap();
        let is_clear = surface
            .is_clear(tool, &pose, 0.02, 0., 200_000, &never)
            .unwrap();
        assert_eq!(is_clear, clear(&found), "{k}: is_clear disagreed with check_move ({found:?})");
        if inside {
            hits += 1;
            assert!(!clear(&found), "{k}: samples are inside the tool");
        } else if !close {
            misses += 1;
            assert!(clear(&found), "{k}: {found:?}");
        }
    }
    assert!(hits >= 8 && misses >= 8, "{hits} hits, {misses} misses");
}

#[test]
fn a_barrel_down_a_curved_wall_with_a_turning_axis() {
    // A closed cylinder of radius 20 along z, 720 flats and two ends that the
    // holder clears. The barrel cuts its side, its axis turning with the wall.
    let ring = |k: usize, z: f64| {
        let (s, c) = (TAU * (k % 720) as f64 / 720.).sin_cos();
        [20. * c, 20. * s, z]
    };
    let mut triangles = vec![];
    for k in 0..720 {
        let (a, b) = (ring(k, -40.), ring(k + 1, -40.));
        let (c, d) = (ring(k, 30.), ring(k + 1, 30.));
        triangles.push([a, b, d]);
        triangles.push([a, d, c]);
        triangles.push([[0., 0., 30.], c, d]);
        triangles.push([[0., 0., -40.], b, a]);
    }
    // Facets are inside by 20 (1 - cos 0.25 degrees) = 0.00019.
    let surface = index(triangles, 0.0002);
    let tool = assembly(cutters().swap_remove(4));
    let place = |angle: f64, into: f64| {
        let (s, c) = angle.sin_cos();
        let n = [c, s, 0.];
        // 3 degrees off the wall: the contact is 51 sin 3 below the widest.
        let (lean, up) = 3f64.to_radians().sin_cos();
        let axis = sum(&[(lean, n), (up, [0., 0., 1.])]);
        let p = sum(&[(20. - into, n), (10., [0., 0., 1.])]);
        (tool.cutter().tip_for_contact(p, n, axis, [0., 0., 1.]).unwrap(), axis)
    };
    let step = 1f64.to_radians();
    for k in 0..6 {
        let from = FRAC_PI_2 * k as f64 + 0.1;
        // The tips' chord dips (20 + 5) (1 - cos 0.5 degrees) = 0.001.
        let (a, b) = (place(from, 0.), place(from + step, 0.));
        let found = check(&surface, &tool, &swing([a.0, b.0], a.1, b.1));
        assert!(clear(&found), "{k}: {found:?}");
        let (a, b) = (place(from, 0.04), place(from + step, 0.04));
        let found = check(&surface, &tool, &swing([a.0, b.0], a.1, b.1));
        assert!(
            matches!(found, PoseClearance::Gouge { depth_mm, .. } if (depth_mm - 0.0405).abs() < 0.001),
            "{k}: {found:?}"
        );
    }
}

#[test]
fn a_cut_into_many_small_facets_is_as_deep_as_it_is_worked_out() {
    // A bar of radius 11 along x, 1440 flats round and 60 along, cut 1 mm deep
    // round it: some 2,000 facets lie under the tool at a time, and all of
    // them nearly as deep. A flat end's middle is 1 mm under the bar's top. A
    // ball of radius 3 has its middle 13 from the axis, however it leans.
    let ring = |k: usize, i: usize| {
        let (s, c) = (TAU * (k % 1440) as f64 / 1440.).sin_cos();
        [i as f64 / 2. - 15., 11. * c, 11. * s]
    };
    let mut triangles = vec![];
    for k in 0..1440 {
        for i in 0..60 {
            let (a, b) = (ring(k, i), ring(k + 1, i));
            let (c, d) = (ring(k, i + 1), ring(k + 1, i + 1));
            triangles.push([a, d, c]);
            triangles.push([a, b, d]);
        }
        triangles.push([[-15., 0., 0.], ring(k + 1, 0), ring(k, 0)]);
        triangles.push([[15., 0., 0.], ring(k, 60), ring(k + 1, 60)]);
    }
    // Facets are inside by 11 (1 - cos 0.125 degrees) = 0.00003.
    let surface = index(triangles, 0.0001);
    let step = 1f64.to_radians();
    for (shape, middle, lean) in [(CutterShape::Flat, 0., 0f64), (CutterShape::Ball, 3., 0.35)] {
        let tool = assembly(cutter(shape, 6., 12.));
        let place = |angle: f64| {
            let (s, c) = angle.sin_cos();
            let axis = sum(&[(lean.sin(), [1., 0., 0.]), (lean.cos(), [0., c, s])]);
            (sum(&[(10. + middle, [0., c, s]), (-middle, axis)]), axis)
        };
        for k in 0..100 {
            let (a, b) = (place(k as f64 * step), place((k + 1) as f64 * step));
            let found = check(&surface, &tool, &swing([a.0, b.0], a.1, b.1));
            // The way of the middle is a chord: 13 (1 - cos 0.5 degrees) in.
            assert!(
                matches!(found, PoseClearance::Gouge { depth_mm, .. } if (0.9998..1.0006).contains(&depth_mm)),
                "{k}: {found:?}"
            );
        }
    }
}

/// A closed bar about the x axis, its outline from end to end through the
/// points (x, radius), `n` flats round and each as long as its stretch of the
/// outline.
fn turned(outline: &[[f64; 2]], n: usize) -> Vec<[Vec3; 3]> {
    let at = |[x, r]: [f64; 2], k: usize| {
        let (s, c) = (TAU * (k % n) as f64 / n as f64).sin_cos();
        [x, r * c, r * s]
    };
    let mut out = vec![];
    for k in 0..n {
        for w in outline.windows(2) {
            let (a, b, c, d) = (at(w[0], k), at(w[1], k), at(w[0], k + 1), at(w[1], k + 1));
            if w[0][1] > 0. {
                out.push([a, b, c]);
            }
            if w[1][1] > 0. {
                out.push([b, d, c]);
            }
        }
    }
    out
}

#[test]
fn a_cut_too_deep_round_a_bar_is_told_as_deep_as_it_is() {
    // A bar of radius 23 with a groove of radius 18 round it from x = 8 to 24,
    // its facets as long as the bar's steps: 200 flats round are inside by
    // 23 (1 - cos 0.9 degrees) = 0.0028 at most. A 6 mm flat cutter is led
    // round it beside the wall at x = 8, a degree a move.
    let outline = [[0., 0.], [0., 23.], [8., 23.], [8., 18.], [24., 18.], [24., 23.], [50., 23.], [50., 0.]];
    let surface = index(turned(&outline, 200), 0.003);
    let tool = assembly(cutter(CutterShape::Flat, 6., 12.));
    let step = 1f64.to_radians();
    let run = |name: &str, x: f64, radius: f64| {
        let started = std::time::Instant::now();
        let found: Vec<_> = (0..150)
            .map(|k| {
                let [a, b] = [k, k + 1].map(|k| {
                    let (s, c) = (k as f64 * step).sin_cos();
                    ([x, radius * c, radius * s], [0., c, s])
                });
                check(&surface, &tool, &swing([a.0, b.0], a.1, b.1))
            })
            .collect();
        let each = started.elapsed().as_secs_f64() / found.len() as f64;
        println!("{name}: {each:.6} s a move, the first {:?}", found[0]);
        found
    };
    for (k, found) in run("clear", 11., 18.).iter().enumerate() {
        assert!(clear(found), "{k}: {found:?}");
    }
    // Its end 1 mm under the floor, its side 1 mm in the wall: a chord of
    // the move is 18 (1 - cos 0.5 degrees) = 0.0007 nearer the axis, and the
    // facets' middles 0.0023.
    for (name, x, radius) in [("floor", 11., 17.), ("wall", 10., 18.)] {
        for (k, found) in run(name, x, radius).iter().enumerate() {
            assert!(
                matches!(found, PoseClearance::Gouge { depth_mm, .. } if (0.9975..1.0008).contains(depth_mm)),
                "{name} {k}: {found:?}"
            );
        }
    }
}

#[test]
fn is_clear_matches_check_move_across_verdicts_and_errors() {
    let up = [0., 0., 1.];
    let block = cuboid([-30., -30., -10.], [30., 30., 0.]);
    let tool = assembly(cutter(CutterShape::Ball, 6., 12.));
    let across = |z: f64| swing([[-10., 0., z], [10., 0., z]], up, up);
    let assert_same = |surface: &ObliqueSurface,
                       tool: &PreparedAssembly,
                       pose: &PoseMove,
                       tol: f64,
                       clearance: f64,
                       max_tests: usize| {
        let detailed = surface.check_move(tool, pose, tol, clearance, max_tests, &never);
        let fast = surface.is_clear(tool, pose, tol, clearance, max_tests, &never);
        match (detailed, fast) {
            (Ok(found), Ok(ok)) => assert_eq!(ok, clear(&found), "{found:?}"),
            (Err(a), Err(b)) => assert_eq!(a, b),
            (d, f) => panic!("check_move={d:?}, is_clear={f:?}"),
        }
    };

    // Rough mesh: unproven in contact, clear above error, gouge below.
    let rough = index(block.clone(), 0.03);
    for z in [-0.051, 0.0, 0.031] {
        assert_same(&rough, &tool, &across(z), 0.02, 0., 100_000);
    }

    // Work budget exhausted vs sufficient on a turning-axis move.
    let surface = index(block.clone(), 0.);
    let (s, c) = 0.5f64.sin_cos();
    let swung = swing([[-10., 0., 0.5], [10., 0., 0.5]], [s, 0., c], [-s, 0., c]);
    assert_same(&surface, &tool, &swung, 0.02, 0., 1);
    assert_same(&surface, &tool, &swung, 0.02, 0., 100_000);

    // Holder clearance boundary (clear at 0.49, unproven at 0.6).
    let mut tall = block.clone();
    tall.extend(cuboid([-5., 8.5, 0.], [5., 20., 50.]));
    let tall_surface = index(tall, 0.);
    assert_same(&tall_surface, &tool, &across(0.), 0.02, 0.49, 10_000);
    assert_same(&tall_surface, &tool, &across(0.), 0.02, 0.6, 10_000);

    // Wholly inside closed mesh vs open mesh (crossings % 2 == 1).
    let huge = cuboid([-100., -100., -200.], [100., 100., 200.]);
    let closed_huge = index(huge.clone(), 0.);
    assert_same(&closed_huge, &tool, &across(159.), 0.02, 0., 100_000);
    assert_same(&closed_huge, &tool, &across(0.), 0.02, 0., 100_000);
    let open: Vec<_> = huge
        .into_iter()
        .filter(|t| t.iter().any(|p| p[2] > 0.))
        .collect();
    assert_same(&index(open, 0.), &tool, &across(0.), 0.02, 0., 100_000);

    // Invalid parameters and cancellation.
    for (tolerance, clearance) in [(0., 0.), (f64::NAN, 0.), (0.01, -1.)] {
        assert_same(&surface, &tool, &across(0.), tolerance, clearance, 100);
    }
    assert!(
        surface
            .is_clear(&tool, &across(0.), 0.02, 0., 100, &|| true)
            .unwrap_err()
            .contains("cancelled")
    );

    // Beam tool refused identically.
    let beam = assembly(cutter(CutterShape::BEAM, 2., 10.));
    assert_same(&surface, &beam, &across(5.), 0.02, 0., 1000);
}
