//! Swarf milling (#6; `docs/multi-axis.md` 8.6). Every deviation is worked
//! out again here by its definition: the least distance of a wall point from
//! the cutter over its whole motion, found by dense sampling of the poses and
//! a line search, with the cutter as a solid of revolution (not as balls) and
//! the axis between two poses by the great circle's own formula. The walls
//! and the numbers they should give are those of
//! `docs/multi-axis-checks/swarf.py`, which knows nothing of this engine.
use camlib::{
    dynamics::RotaryLimits,
    kinematics::{Kinematics, Pose, PoseMove},
    motion::{AxisLaw, Coolant, Curve, Motion, MoveKind, Plane, Vec3, WorkFrame},
    multiaxis::swarf::*,
    operation::{OperationPlan, OperationReport},
    pocket::Operation,
    pose_lowering::{BlockLaw, LoweringOptions, lower},
    regeneration,
    stock::{Stock, StockSpec, SweepOptions},
    stream::{DEFAULT_FRAME_LIMIT, StreamManifest, StreamProducer, StreamReceiver},
    stream_verification::{Binding, Check, PartReport},
    surface::SurfaceMesh,
    tool::{Cutter, CutterShape, HolderSection, PreparedCutter, ToolAssembly},
    verification::Status,
};
use serde_json::{Value, json};
use std::f64::consts::{PI, TAU};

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
fn mix(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: Vec3) -> Vec3 {
    let n = norm(a);
    a.map(|v| v / n)
}

// Cutters, and the distance of a point from each in the half plane of its
// radius and its height over the tip.

fn cutter(shape: CutterShape, diameter: f64, length: f64) -> Cutter {
    Cutter {
        id: "c".into(),
        name: "test".into(),
        shape,
        diameter_mm: diameter,
        cutting_length_mm: length,
        overall_length_mm: length + 60.,
        shank_diameter_mm: diameter.min(12.),
        flutes: 4,
        center_cutting: true,
        material: "carbide".into(),
        neck: None,
    }
}
fn assembly(cutter: Cutter) -> ToolAssembly {
    let out = cutter.cutting_length_mm + 25.;
    ToolAssembly {
        id: "t".into(),
        cutter,
        stickout_mm: out,
        gauge_length_mm: out + 40.,
        holders: vec![HolderSection {
            z_min_mm: out,
            z_max_mm: out + 40.,
            radius_min_mm: 12.,
            radius_max_mm: 12.,
        }],
    }
}
/// The signed distance from the side of a cylinder.
fn cylinder(radius: f64) -> impl Fn(f64, f64) -> f64 {
    move |r, _| r - radius
}
/// The signed distance from the side of a cone of half-angle `half` whose
/// radius at the tip is `tip`: the profile's outward normal is (cos, -sin).
fn cone(tip: f64, half: f64) -> impl Fn(f64, f64) -> f64 {
    move |r, h| (r - tip) * half.cos() - h * half.sin()
}

/// The pose a share `u` of the way along: whole numbers are the poses.
fn along(poses: &[Pose], u: f64) -> Pose {
    let i = (u.floor() as usize).min(poses.len() - 2);
    let (a, b, t) = (poses[i], poses[i + 1], u - i as f64);
    let angle = norm(cross(a.axis, b.axis)).atan2(dot(a.axis, b.axis));
    let axis = if angle < 1e-12 {
        a.axis
    } else {
        std::array::from_fn(|k| {
            (((1. - t) * angle).sin() * a.axis[k] + (t * angle).sin() * b.axis[k]) / angle.sin()
        })
    };
    Pose {
        tip: mix(a.tip, b.tip, t),
        axis,
    }
}
/// The least distance of `x` from the cutter over the whole motion.
fn deviation(x: Vec3, poses: &[Pose], side: &impl Fn(f64, f64) -> f64) -> f64 {
    let at = |u: f64| {
        let pose = along(poses, u);
        let d = sub(x, pose.tip);
        let h = dot(d, pose.axis);
        side(norm(cross(d, pose.axis)), h)
    };
    let end = (poses.len() - 1) as f64;
    let steps = (poses.len() - 1) * 6;
    let mut best = (0., f64::INFINITY);
    for k in 0..=steps {
        let u = end * k as f64 / steps as f64;
        let off = at(u);
        if off < best.1 {
            best = (u, off);
        }
    }
    let (mut low, mut high) = ((best.0 - 1. / 6.).max(0.), (best.0 + 1. / 6.).min(end));
    for _ in 0..40 {
        let (m, n) = (low + (high - low) / 3., high - (high - low) / 3.);
        if at(m) <= at(n) {
            high = n;
        } else {
            low = m;
        }
    }
    best.1.min(at((low + high) / 2.))
}

// Walls.

type Rulings = Vec<(Vec3, Vec3)>;

/// The hyperbolic paraboloid of the plan: straight guides 40 mm apart, the
/// head turning by `twist` per mm of its way.
fn paraboloid(count: usize, twist: f64) -> Rulings {
    (0..count)
        .map(|k| {
            let u = -30. + 60. * k as f64 / (count - 1) as f64;
            ([u, 0., 0.], [u, twist * u, 40.])
        })
        .collect()
}
/// The plan's wall between two arcs, radii 80 and 95 mm, 30 mm apart.
fn between_arcs(count: usize) -> Rulings {
    (0..count)
        .map(|k| {
            let u = -0.3 + 0.6 * k as f64 / (count - 1) as f64;
            let v = u + 0.09;
            (
                [80. * u.cos(), 80. * u.sin(), 0.],
                [95. * v.cos(), 95. * v.sin(), 30.],
            )
        })
        .collect()
}
/// The normals way x ruling in the middle, from the neighbours.
fn normals(rulings: &[(Vec3, Vec3)]) -> Vec<Vec3> {
    let middle = |i: usize| mix(rulings[i].0, rulings[i].1, 0.5);
    (0..rulings.len())
        .map(|i| {
            // At an end the way through three rulings, so that it is the
            // wall's own there and not that of half a strip further on.
            let last = rulings.len() - 1;
            let through = |a: usize, b: usize, c: usize| -> Vec3 {
                let [a, b, c] = [a, b, c].map(middle);
                std::array::from_fn(|k| 4. * b[k] - 3. * a[k] - c[k])
            };
            let way = if i == 0 {
                through(0, 1, 2)
            } else if i == last {
                through(last, last - 1, last - 2).map(|v| -v)
            } else {
                sub(middle(i + 1), middle(i - 1))
            };
            unit(cross(way, sub(rulings[i].1, rulings[i].0)))
        })
        .collect()
}
/// Points of the wall between the rulings and on them: its foot, its head and
/// seven heights between.
fn points(rulings: &[(Vec3, Vec3)]) -> Vec<Vec3> {
    let mut out = vec![];
    for (i, w) in rulings.windows(2).enumerate() {
        let mut shares = vec![0., 0.5];
        if i + 2 == rulings.len() {
            shares.push(1.);
        }
        for s in shares {
            let (foot, head) = (mix(w[0].0, w[1].0, s), mix(w[0].1, w[1].1, s));
            out.extend((0..=8).map(|k| mix(foot, head, k as f64 / 8.)));
        }
    }
    out
}
/// The least and greatest deviation found over those points.
fn found(points: &[Vec3], poses: &[Pose], side: &impl Fn(f64, f64) -> f64) -> [f64; 2] {
    points
        .iter()
        .map(|&x| deviation(x, poses, side))
        .fold([f64::INFINITY, f64::NEG_INFINITY], |m, d| {
            [m[0].min(d), m[1].max(d)]
        })
}
fn place(
    rulings: &[(Vec3, Vec3)],
    outward: &[Vec3],
    cutter: &PreparedCutter,
    fit: SwarfFit,
    tolerance_mm: f64,
) -> Result<SwarfPlacement, String> {
    place_on_rulings(
        rulings,
        outward,
        cutter,
        &SwarfOptions {
            fit,
            tolerance_mm,
            ..Default::default()
        },
    )
}
const FITS: [SwarfFit; 3] = [SwarfFit::Middle, SwarfFit::Balanced, SwarfFit::Best];
fn worst(d: [f64; 2]) -> f64 {
    d[0].abs().max(d[1].abs())
}

#[test]
fn a_plane_is_cut_with_no_deviation() {
    // A plane that leans both ways, with rulings that are not square to the
    // way along it.
    let (way, up) = (unit([3., 1., 0.5]), unit([0.3, -0.2, 1.]));
    let rulings: Rulings = [0., 7., 9., 30.]
        .map(|x| {
            let foot = way.map(|v| v * x);
            (foot, std::array::from_fn(|i| foot[i] + 25. * up[i]))
        })
        .to_vec();
    let normal = unit(cross(way, up));
    let flat = cutter(CutterShape::Flat, 10., 30.).prepare().unwrap();
    // A tapered end mill: 4 degrees a side from a 6 mm end.
    let half = 4f64.to_radians();
    let taper = cutter(
        CutterShape::Chamfer {
            included_angle_rad: 2. * half,
            tip_diameter_mm: 6.,
        },
        10.,
        30.,
    )
    .prepare()
    .unwrap();
    for sign in [1., -1.] {
        let outward = vec![normal.map(|v| v * sign); 4];
        for fit in FITS {
            let placed = place(&rulings, &outward, &flat, fit, 1e-5).unwrap();
            assert!(worst(placed.deviation_mm) < 5e-7, "{placed:?}");
            assert!(worst(found(&points(&rulings), &placed.poses, &cylinder(5.))) < 1e-7);
            for (pose, r) in placed.poses.iter().zip(&rulings) {
                // The axis is the ruling's, the tip a radius out from its
                // foot.
                assert!(norm(sub(pose.axis, up)) < 1e-6);
                let d = sub(pose.tip, r.0);
                assert!((dot(d, outward[0]) - 5.).abs() < 1e-6, "{d:?}");
                assert!(dot(d, up).abs() < 1e-6);
            }
            let placed = place(&rulings, &outward, &taper, fit, 1e-5).unwrap();
            assert!(worst(placed.deviation_mm) < 5e-7, "{placed:?}");
            assert!(worst(found(&points(&rulings), &placed.poses, &cone(3., half))) < 1e-7);
            // The tool leans off the wall by the flank's angle.
            let lean = dot(placed.poses[0].axis, outward[0]).asin();
            assert!((lean - half).abs() < 1e-6, "{lean}");
        }
    }
}

#[test]
fn a_round_wall_is_cut_to_its_chords() {
    // Radius 30, rulings half a degree apart, cut from outside and from
    // inside with a 10 mm cutter. The chord between two rulings is 30 cos(a)
    // from the middle, a = 0.25 degrees, and the cutter's own way, at radius
    // 35 or 25 on the rulings, is parallel to it at 35 cos(a) or 25 cos(a):
    // R (1 - cos(a)) = 4.76e-5 mm nearer than the cutter's radius.
    let count = 91;
    let rulings: Rulings = (0..count)
        .map(|k| {
            let a = (k as f64 * 0.5).to_radians();
            let p = [30. * a.cos(), 30. * a.sin(), -4.];
            (p, [p[0], p[1], 16.])
        })
        .collect();
    let flat = cutter(CutterShape::Flat, 10., 25.).prepare().unwrap();
    let chord = 5. * (1. - 0.25f64.to_radians().cos());
    for (sign, radius) in [(1., 35.), (-1., 25.)] {
        let outward: Vec<Vec3> = rulings
            .iter()
            .map(|r| unit([sign * r.0[0], sign * r.0[1], 0.]))
            .collect();
        let placed = place(&rulings, &outward, &flat, SwarfFit::Middle, 1e-3).unwrap();
        let [least, greatest] = placed.deviation_mm;
        assert!(least <= -chord + 1e-9 && least > -chord - 3e-5, "{placed:?}");
        // From inside the rulings themselves are the full radius away.
        let most = if sign < 0. { 0. } else { -chord };
        assert!((most - 1e-9..most + 3e-5).contains(&greatest), "{placed:?}");
        for pose in &placed.poses {
            assert!((pose.tip[0].hypot(pose.tip[1]) - radius).abs() < 1e-9);
            assert_eq!(pose.axis, [0., 0., 1.]);
        }
    }
}

/// The certificate against the search, for one wall and one cutter.
fn agrees(
    rulings: &[(Vec3, Vec3)],
    cutter: &PreparedCutter,
    side: &impl Fn(f64, f64) -> f64,
    sign: f64,
    expected: f64,
) {
    let outward: Vec<Vec3> = normals(rulings)
        .iter()
        .map(|n| n.map(|v| v * sign))
        .collect();
    let wall = points(rulings);
    let tolerance = 0.02;
    let resolution = tolerance / 50.;
    let mut had = f64::INFINITY;
    for fit in FITS {
        let placed = place(rulings, &outward, cutter, fit, tolerance).unwrap();
        assert_eq!(placed.poses.len(), rulings.len());
        let real = found(&wall, &placed.poses, side);
        let [least, greatest] = placed.deviation_mm;
        // Nothing found is outside the certificate, and it is no wider than
        // its resolution and what the test's own grid of points misses.
        assert!(least <= real[0] + 1e-9, "{fit:?} {least} {real:?}");
        assert!(greatest >= real[1] - 1e-9, "{fit:?} {greatest} {real:?}");
        let grid = 0.03 * expected;
        assert!(least >= real[0] - 2. * resolution - grid, "{fit:?} {least} {real:?}");
        assert!(greatest <= real[1] + 2. * resolution + grid, "{fit:?} {greatest} {real:?}");
        match fit {
            SwarfFit::Middle => {
                // The wall is never left with material, and it is cut into
                // by the number of the plan's own check.
                assert!(real[1] < 1e-6, "{real:?}");
                assert!((-real[0] / expected - 1.).abs() < 0.04, "{real:?} {expected}");
            }
            SwarfFit::Balanced => {
                // Half to each side.
                assert!((-real[0] / expected - 0.5).abs() < 0.04, "{real:?}");
                assert!((real[1] / expected - 0.5).abs() < 0.04, "{real:?}");
            }
            SwarfFit::Best => {}
        }
        // Each is no worse than the one before it.
        assert!(worst(placed.deviation_mm) <= had + resolution, "{fit:?}");
        had = worst(placed.deviation_mm);
    }
}

#[test]
fn a_twisted_wall_is_certified_against_a_search() {
    let flat = cutter(CutterShape::Flat, 12., 45.).prepare().unwrap();
    // swarf.py S2: 0.01077 mm on the paraboloid with a cylinder of radius 6.
    agrees(&paraboloid(31, 0.12), &flat, &cylinder(6.), 1., 0.01077);
    // The same from the other side: the wall is its own mirror image.
    agrees(&paraboloid(31, 0.12), &flat, &cylinder(6.), -1., 0.01077);
    // S2: 0.00569 mm on the wall between two arcs. In 60 strips it is 0.0065:
    // the cutter's way is in chords then.
    agrees(&between_arcs(241), &flat, &cylinder(6.), 1., 0.00569);
}

#[test]
fn a_tapered_cutter_is_certified_against_a_search() {
    // swarf.py S4: 4 degrees a side and a radius of 5 mm at the middle of the
    // rulings. The flank's height there is 20 mm times the cosine of the
    // half-angle over the foot's (the paraboloid's rulings are 40 mm but for
    // their lean of up to 0.09), so the tip's radius is 5 - 19.95 tan 4.
    let half = 4f64.to_radians();
    let tip = |middle: f64| 5. - middle * half.cos() * half.tan();
    let taper = |tip: f64| {
        cutter(
            CutterShape::Chamfer {
                included_angle_rad: 2. * half,
                tip_diameter_mm: 2. * tip,
            },
            2. * (tip + 44. * half.tan()),
            45.,
        )
        .prepare()
        .unwrap()
    };
    let r = tip(20.);
    agrees(&paraboloid(31, 0.12), &taper(r), &cone(r, half), 1., 0.01134);
    let r = tip(0.5 * (30f64.powi(2) + 15f64.powi(2) + 60.).sqrt());
    agrees(&between_arcs(241), &taper(r), &cone(r, half), 1., 0.00414);
}

#[test]
fn a_tapered_ball_cutter_cuts_with_its_flank() {
    // Its flank begins R (1 - sin g) over the tip, 2.79 mm for a ball of 3 mm
    // and 4 degrees, and is 6 mm in radius 3 + (6 - 3 / cos g) / tan g = 45.8
    // mm up. Held 4 mm under the foot it covers the whole ruling.
    let (ball, half) = (3., 4f64.to_radians());
    let tool = cutter(
        CutterShape::TaperedBall {
            ball_radius_mm: ball,
            taper_angle_rad: half,
        },
        12.,
        50.,
    )
    .prepare()
    .unwrap();
    // The flank is tangent to the ball: its distance from the ball's centre,
    // a radius up the axis, is the radius.
    let side = |r: f64, h: f64| r * half.cos() - (h - ball) * half.sin() - ball;
    let rulings = paraboloid(31, 0.08);
    let outward = normals(&rulings);
    for fit in FITS {
        let placed = place_on_rulings(
            &rulings,
            &outward,
            &tool,
            &SwarfOptions {
                fit,
                tolerance_mm: 0.02,
                end: SwarfEnd::Foot { below_mm: 4. },
                allowance_mm: 0.,
            },
        )
        .unwrap();
        let real = found(&points(&rulings), &placed.poses, &side);
        let [least, greatest] = placed.deviation_mm;
        assert!(least <= real[0] + 1e-9 && least > real[0] - 1.2e-3, "{placed:?} {real:?}");
        assert!(greatest >= real[1] - 1e-9 && greatest < real[1] + 1.2e-3, "{placed:?} {real:?}");
        // The tip is 4 mm up the axis under the foot's contact.
        if fit == SwarfFit::Middle {
            for (pose, r) in placed.poses.iter().zip(&rulings) {
                assert!((dot(sub(r.0, pose.tip), pose.axis) - 4.).abs() < 0.02);
            }
        }
    }
}

#[test]
fn between_far_apart_rulings_the_real_motion_is_certified() {
    // Seven rulings 10 mm apart on the paraboloid, which between them is still
    // exactly the mixture of its rulings: what is off is the cutter's own way
    // from one pose to the next.
    let rulings = paraboloid(7, 0.12);
    let flat = cutter(CutterShape::Flat, 12., 45.).prepare().unwrap();
    let outward = normals(&rulings);
    let fine: Vec<Vec3> = rulings
        .windows(2)
        .flat_map(|w| {
            (0..=10).flat_map(move |s| {
                let s = s as f64 / 10.;
                let (a, b) = (mix(w[0].0, w[1].0, s), mix(w[0].1, w[1].1, s));
                (0..=8).map(move |k| mix(a, b, k as f64 / 8.))
            })
        })
        .collect();
    for fit in FITS {
        let placed = place(&rulings, &outward, &flat, fit, 0.05).unwrap();
        let real = found(&fine, &placed.poses, &cylinder(6.));
        let [least, greatest] = placed.deviation_mm;
        assert!(least <= real[0] + 1e-9 && least > real[0] - 3e-3, "{placed:?} {real:?}");
        assert!(greatest >= real[1] - 1e-9 && greatest < real[1] + 3e-3, "{placed:?} {real:?}");
    }
}

#[test]
fn a_wall_too_twisted_is_refused_with_its_number() {
    // Four times the twist cuts sixteen times as deep (8.8): about 0.17 mm.
    let rulings = paraboloid(121, 0.48);
    let flat = cutter(CutterShape::Flat, 12., 45.).prepare().unwrap();
    let outward = normals(&rulings);
    let refused = place(&rulings, &outward, &flat, SwarfFit::Middle, 0.02).unwrap_err();
    assert!(refused.contains("twists too much"), "{refused}");
    assert!(refused.contains("0.02 mm is allowed"), "{refused}");
    let number: f64 = refused
        .split("cuts up to ")
        .nth(1)
        .and_then(|s| s.split(' ').next())
        .unwrap()
        .parse()
        .unwrap();
    // Allowed that much it is placed, and the search finds the same.
    let placed = place(&rulings, &outward, &flat, SwarfFit::Middle, 0.5).unwrap();
    let real = found(&points(&rulings), &placed.poses, &cylinder(6.));
    assert!((number + real[0]).abs() < 0.02 * number + 5e-4, "{number} {real:?}");
    assert!((0.12..0.2).contains(&number), "{number}");
}

#[test]
fn what_cannot_be_placed_says_why() {
    let rulings = paraboloid(5, 0.);
    let outward = normals(&rulings);
    let refused = |c: Cutter, options: SwarfOptions| {
        place_on_rulings(&rulings, &outward, &c.prepare().unwrap(), &options).unwrap_err()
    };
    let short = refused(cutter(CutterShape::Flat, 10., 30.), SwarfOptions::default());
    assert!(short.contains("use a longer cutter"), "{short}");
    let below = refused(
        cutter(CutterShape::Flat, 10., 45.),
        SwarfOptions {
            end: SwarfEnd::Foot { below_mm: 46. },
            ..Default::default()
        },
    );
    assert!(below.contains("raise the end"), "{below}");
    let drill = refused(
        cutter(
            CutterShape::Drill {
                point_angle_rad: 2.,
            },
            10.,
            45.,
        ),
        SwarfOptions::default(),
    );
    assert!(drill.contains("end mill"), "{drill}");
    let flat = cutter(CutterShape::Flat, 10., 45.).prepare().unwrap();
    let sideways: Vec<Vec3> = rulings.iter().map(|r| unit(sub(r.1, r.0))).collect();
    let refused = place(&rulings, &sideways, &flat, SwarfFit::Middle, 0.01).unwrap_err();
    assert!(refused.contains("is not across it"), "{refused}");
}

// The operation.

fn operation(walls: Vec<SwarfWall>) -> SwarfOperation {
    SwarfOperation {
        id: "s".into(),
        tool: "t".into(),
        walls,
        side: Some(SwarfSide::Right),
        direction: SwarfDirection::Climb,
        fit: SwarfFit::Best,
        end: SwarfEnd::default(),
        wall_tolerance_mm: 0.02,
        allowance_mm: 0.,
        depth_mm: None,
        lead_radius_mm: 2.,
        lead_angle_deg: 90.,
        part: None,
        machine: None,
        gouge_tolerance_mm: 0.01,
        holder_clearance_mm: 0.5,
        approach_mm: 2.,
        clearance_z_mm: 60.,
        feed_mm_min: 500.,
        plunge_mm_min: 200.,
        tolerance_mm: 1e-5,
        spindle_rpm: 6000.,
        work_offset: 1,
        tool_number: 1,
        length_register: 1,
        coolant: Coolant::Flood,
    }
}
fn stock() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-40., -40., 0.],
        max_mm: [40., 40., 40.],
        cell_size_mm: 2.,
        max_cells: 1_000_000,
    }
}
fn plan(op: SwarfOperation, tool: ToolAssembly) -> Result<(Vec<Motion>, SwarfPlan), String> {
    let stock = Stock::new(stock()).unwrap();
    let never = || false;
    let mut plan = SwarfPlan::prepare(op, &tool, stock.spec(), [0., 0., 80.], 7, &never)?;
    let mut moves = vec![];
    while let Some(motion) = plan.next_motion_with_stock(&stock, &never)? {
        moves.push(motion);
    }
    plan.finish_report(&never)?;
    assert_eq!(plan.report().moves_emitted, moves.len());
    sound(&moves);
    Ok((moves, plan))
}
fn pose_of(motion: &Motion, s: f64) -> Pose {
    PoseMove::of(motion, &WorkFrame::identity(), 1e-5, None)
        .unwrap()
        .pose(s)
        .unwrap()
}
/// Rules every plan keeps: its moves join, tip and axis, it starts and ends
/// upright over the stock, and only rapids go without a feed.
fn sound(moves: &[Motion]) {
    for (i, w) in moves.windows(2).enumerate() {
        assert_eq!(w[0].curve.end(), w[1].curve.start(), "after move {i}");
        assert_eq!(w[0].id + 1, w[1].id);
        let (a, b) = (pose_of(&w[0], 1.).axis, pose_of(&w[1], 0.).axis);
        assert!(norm(sub(a, b)) < 1e-9, "after move {i}: {a:?} {b:?}");
    }
    for m in moves {
        m.validate_pose_feed(None).unwrap();
    }
    let last = &moves[moves.len() - 1];
    assert!(norm(sub(pose_of(last, 1.).axis, [0., 0., 1.])) < 1e-9);
    assert!(last.curve.end()[2] >= 60.);
}
/// The poses of each unbroken run of cutting moves.
fn passes(moves: &[Motion]) -> Vec<Vec<Pose>> {
    let mut out: Vec<Vec<Pose>> = vec![];
    let mut cutting = false;
    for m in moves {
        if m.kind == MoveKind::Cut {
            if !cutting {
                out.push(vec![pose_of(m, 0.)]);
            }
            out.last_mut().unwrap().push(pose_of(m, 1.));
        }
        cutting = m.kind == MoveKind::Cut;
    }
    out
}
fn line(a: Vec3, b: Vec3) -> SwarfGuide {
    SwarfGuide::Curves {
        curves: vec![Curve::Line { start: a, end: b }],
    }
}
fn guides(foot: SwarfGuide, head: SwarfGuide) -> SwarfWall {
    SwarfWall::Guides {
        foot,
        head,
        pairing: SwarfPairing::Segments,
    }
}
/// An upright wall over a closed outline, from Z 0 to `height`.
fn upright(outline: &[[f64; 2]], height: f64) -> SwarfWall {
    let at = |z: f64| SwarfGuide::Points {
        points_mm: outline
            .iter()
            .chain(&outline[..1])
            .map(|p| [p[0], p[1], z])
            .collect(),
        error_mm: 0.,
    };
    guides(at(0.), at(height))
}
const SQUARE: [[f64; 2]; 4] = [[-10., -10.], [10., -10.], [10., 10.], [-10., 10.]];
/// The distance of a point from the square's outline, negative inside.
fn from_square(p: [f64; 2]) -> f64 {
    let (x, y) = (p[0].abs() - 10., p[1].abs() - 10.);
    x.max(0.).hypot(y.max(0.)) + x.max(y).min(0.)
}
fn turning(poses: &[Pose]) -> f64 {
    poses
        .windows(2)
        .map(|w| w[0].tip[0] * w[1].tip[1] - w[1].tip[0] * w[0].tip[1])
        .sum()
}

#[test]
fn round_outside_corners_the_cutter_rolls() {
    // A square boss, its outline counterclockwise: outside is on the right.
    for (direction, sign) in [
        (SwarfDirection::Climb, -1.),
        (SwarfDirection::Conventional, 1.),
    ] {
        let mut op = operation(vec![upright(&SQUARE, 20.)]);
        op.direction = direction;
        let (moves, plan) = plan(op, assembly(cutter(CutterShape::Flat, 8., 25.))).unwrap();
        let report = plan.report();
        assert!(report.closed && report.inside_corners.is_empty(), "{report:?}");
        assert_eq!((report.passes, report.unproven_moves), (1, 0), "{report:?}");
        assert!(worst(report.deviation_mm) <= 0.02);
        let cut = passes(&moves);
        assert_eq!(cut.len(), 1);
        // Climb milling outside goes round clockwise.
        assert!(turning(&cut[0]) * sign > 0.);
        for w in cut[0].windows(2) {
            for s in [0., 0.25, 0.5, 0.75, 1.] {
                let tip = mix(w[0].tip, w[1].tip, s);
                let off = from_square([tip[0], tip[1]]) - 4.;
                assert!(off.abs() < 0.02, "{tip:?} {off}");
                assert_eq!(tip[2], 0.);
            }
        }
        // All round, and it does not start at a corner.
        let first = cut[0][0].tip;
        assert!(norm(sub(first, cut[0][cut[0].len() - 1].tip)) < 1e-9);
        assert!(first[0].abs().min(first[1].abs()) < 2., "{first:?}");
        // Upright walls leave the tool upright: three-axis moves.
        assert!(moves.iter().all(|m| m.axis == AxisLaw::Fixed));
    }
}

#[test]
fn an_inside_corner_keeps_the_cutters_radius() {
    // The same outline as a pocket, cut from inside.
    let mut op = operation(vec![upright(&SQUARE, 20.)]);
    op.side = Some(SwarfSide::Left);
    let (moves, plan) = plan(op, assembly(cutter(CutterShape::Flat, 8., 25.))).unwrap();
    let report = plan.report();
    assert_eq!(report.inside_corners.len(), 4, "{report:?}");
    for corner in &report.inside_corners {
        // The corner is 4 sqrt(2) from the cutter's centre.
        assert!((corner.left_mm - 4. * (2f64.sqrt() - 1.)).abs() < 0.03, "{corner:?}");
        assert!((corner.at_mm[0].abs() - 10.).abs() < 1e-9);
    }
    assert!(worst(report.deviation_mm) <= 0.02);
    let cut = passes(&moves);
    // Climb milling inside goes round counterclockwise, on a square of 6.
    assert!(turning(&cut[0]) > 0.);
    let mut corners = 0;
    for pose in &cut[0] {
        let (x, y) = (pose.tip[0].abs(), pose.tip[1].abs());
        assert!((x.max(y) - 6.).abs() < 0.02, "{pose:?}");
        corners += usize::from((x.min(y) - 6.).abs() < 0.02);
    }
    assert_eq!(corners, 4);
    // A cutter that does not fit is refused.
    let mut op = operation(vec![upright(&SQUARE, 20.)]);
    op.side = Some(SwarfSide::Left);
    let refused = self::plan(op, assembly(cutter(CutterShape::Flat, 22., 25.)))
        .map(|_| ())
        .unwrap_err();
    assert!(refused.contains("smaller"), "{refused}");
}

#[test]
fn a_high_wall_is_cut_in_depths_from_the_top() {
    // 30 mm with 12 mm of flute: three depths of 10. The upper two reach a
    // twentieth of a depth under their own, the lowest stands on the foot.
    let wall = guides(
        line([-20., 0., 0.], [20., 0., 0.]),
        line([-20., 0., 30.], [20., 0., 30.]),
    );
    let mut op = operation(vec![wall.clone()]);
    let mut tool = assembly(cutter(CutterShape::Flat, 8., 12.));
    // A shank as thick as the cutter would rub on the wall over the flutes.
    tool.cutter.shank_diameter_mm = 6.;
    let (moves, plan) = plan(op.clone(), tool.clone()).unwrap();
    assert_eq!(plan.report().passes, 3);
    let cut = passes(&moves);
    let heights: Vec<f64> = cut.iter().map(|p| p[0].tip[2]).collect();
    for (z, expected) in heights.iter().zip([19.5, 9.5, 0.]) {
        assert!((z - expected).abs() < 1e-6, "{heights:?}");
    }
    // Between depths the tool leaves along its axis over the stock.
    assert!(moves.iter().any(|m| m.kind == MoveKind::Retract
        && (m.curve.start()[2] - heights[0]).abs() < 1e-9
        && m.curve.end()[2] > 41.999
        && m.curve.start()[0] == m.curve.end()[0]
        && m.curve.start()[1] == m.curve.end()[1]));
    // A stated depth makes more of them.
    op.depth_mm = Some(6.);
    assert_eq!(self::plan(op, tool.clone()).unwrap().1.report().passes, 5);
    // A bull-nose cutter leaves its corner at the foot and says so.
    tool.cutter = cutter(
        CutterShape::Bull {
            corner_radius_mm: 1.5,
        },
        8.,
        40.,
    );
    let tool = assembly(tool.cutter);
    let report = self::plan(operation(vec![wall]), tool).unwrap().1;
    assert!((report.report().uncut_foot_mm - 1.5).abs() < 1e-9);
    assert_eq!(report.report().passes, 1);
}

/// The plan's paraboloid 20 mm high about the middle of the stock, by guides
/// along which `u` runs from -20 to 20.
fn twisted(height: f64) -> SwarfWall {
    guides(
        line([-20., 0., 0.], [20., 0., 0.]),
        line([-20., -2., height], [20., 2., height]),
    )
}

#[test]
fn a_twisted_wall_is_followed_within_its_report() {
    for direction in [SwarfDirection::Climb, SwarfDirection::Conventional] {
        let mut op = operation(vec![twisted(30.)]);
        op.direction = direction;
        op.allowance_mm = 0.1;
        let (moves, plan) = plan(op, assembly(cutter(CutterShape::Flat, 10., 35.))).unwrap();
        let report = plan.report();
        assert_eq!(report.unproven_moves, 0, "{report:?}");
        let [least, greatest] = report.deviation_mm;
        let cut = passes(&moves);
        let rulings: Rulings = (0..=40)
            .map(|k| {
                let u = -20. + k as f64;
                ([u, 0., 0.], [u, 0.1 * u, 30.])
            })
            .collect();
        // From the wall with its allowance: a cutter that much larger.
        let real = found(&points(&rulings), &cut[0], &cylinder(5.1));
        assert!(real[0] >= least - 1e-9 && real[1] <= greatest + 1e-9, "{real:?} {report:?}");
        assert!(worst(report.deviation_mm) <= 0.02);
        // The leads come no nearer than the cut does, and join it on a
        // tangent: no corner to stop at on the wall.
        let mut before: Option<Vec3> = None;
        for m in &moves {
            if !matches!(m.kind, MoveKind::Lead | MoveKind::Cut) {
                before = None;
                continue;
            }
            let way = unit(sub(m.curve.end(), m.curve.start()));
            if let Some(before) = before {
                assert!(dot(before, way) > 15f64.to_radians().cos(), "{m:?}");
            }
            before = Some(way);
            if m.kind == MoveKind::Lead {
                let poses = [pose_of(m, 0.), pose_of(m, 1.)];
                let off = found(&points(&rulings), &poses, &cylinder(5.1));
                assert!(off[0] >= least - 1e-9, "{off:?}");
            }
            // The flank's faster end is the one that has the feed.
            let (a, b) = (pose_of(m, 0.), pose_of(m, 1.));
            let end = |p: &Pose| -> Vec3 { std::array::from_fn(|i| p.tip[i] + 35. * p.axis[i]) };
            let tip = norm(sub(b.tip, a.tip));
            let fast = tip.max(norm(sub(end(&b), end(&a))));
            assert!((m.feed_mm_min.unwrap() * fast / tip - 500.).abs() < 1e-6);
        }
        // The tool leans with the wall: 0.1 * 20 / 30 at its ends.
        assert!((report.largest_tilt_rad - (2f64 / 30.).atan()).abs() < 0.01);
    }
}

#[test]
fn a_wall_that_fans_out_from_a_point_is_cut_about_the_tip() {
    // A flat wall over one point of its foot, its head 16 mm wide 20 mm up:
    // the tip stands a radius off that point while the tool swings from
    // atan(8 / 20) = 21.8 degrees one way to the other.
    let point = SwarfGuide::Points {
        points_mm: vec![[0., 0., 0.]; 2],
        error_mm: 0.,
    };
    let wall = guides(point, line([-8., 0., 20.], [8., 0., 20.]));
    let (moves, plan) =
        plan(operation(vec![wall]), assembly(cutter(CutterShape::Flat, 8., 25.))).unwrap();
    let report = plan.report();
    assert_eq!(report.unproven_moves, 0, "{report:?}");
    assert!(worst(report.deviation_mm) < 1e-3, "{report:?}");
    let cut = passes(&moves);
    let (first, last) = (cut[0][0], cut[0][cut[0].len() - 1]);
    let swing = dot(first.axis, last.axis).acos();
    assert!((swing - 2. * 0.4f64.atan()).abs() < 1e-6, "{swing}");
    for m in moves.iter().filter(|m| m.kind == MoveKind::Cut) {
        assert!(norm(sub(m.curve.end(), [0., -4., 0.])) < 1e-6, "{m:?}");
        // The whole feed: the lowering holds the tool's swing to it.
        assert_eq!(m.feed_mm_min, Some(500.));
    }
    // It comes on and leaves along the wall, which lies in y = 0.
    let leads: Vec<&Motion> = moves.iter().filter(|m| m.kind == MoveKind::Lead).collect();
    assert!(leads.len() >= 6);
    let onto = leads[0].curve.start();
    assert!(
        (onto[1] + 6.).abs() < 1e-6 && onto[0].abs() > 1.5,
        "{onto:?}"
    );
}

#[test]
fn a_closed_wall_is_joined_and_left_along_itself() {
    // A round boss that widens downward (a cone's own side), as two half
    // turns.
    let half = |r: f64, z: f64, a: f64| Curve::Arc {
        start: [r * a.cos(), r * a.sin(), z],
        end: [-r * a.cos(), -r * a.sin(), z],
        center: [0., 0., z],
        plane: Plane::Xy,
        sweep_rad: PI,
    };
    let ring = |r: f64, z: f64| SwarfGuide::Curves {
        curves: vec![half(r, z, 0.), half(r, z, PI)],
    };
    let op = operation(vec![guides(ring(15., 0.), ring(12., 20.))]);
    let (moves, plan) = plan(op, assembly(cutter(CutterShape::Flat, 10., 25.))).unwrap();
    let report = plan.report();
    assert!(report.closed && report.passes == 1, "{report:?}");
    assert_eq!(report.unproven_moves, 0, "{report:?}");
    assert!(worst(report.deviation_mm) <= 0.02, "{report:?}");
    // The cone's side as the test's own: distance from the line through
    // (15, 0) and (12, 20) in the half plane of the boss.
    let n = [20f64, 3.].map(|v| v / 409f64.sqrt());
    for m in &moves {
        if !matches!(m.kind, MoveKind::Cut | MoveKind::Lead) {
            continue;
        }
        for s in [0., 0.5, 1.] {
            let pose = pose_of(m, s);
            // Points of the axis beside the wall are a radius from it.
            for up in [2., 10., 18.] {
                let p: Vec3 = std::array::from_fn(|i| pose.tip[i] + up * pose.axis[i]);
                let off = (p[0].hypot(p[1]) - 15.) * n[0] + p[2] * n[1];
                assert!(off > 5. - 0.021, "{m:?} {off}");
                if m.kind == MoveKind::Cut {
                    assert!(off < 5. + 0.021, "{m:?} {off}");
                }
            }
        }
    }
    let cut = passes(&moves);
    assert!(norm(sub(cut[0][0].tip, cut[0][cut[0].len() - 1].tip)) < 1e-9);
}

// Faces.

fn mesh(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> SurfaceMesh {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: triangles.into(),
        surface_error_mm,
        source: serde_json::Value::Null,
    }
}
/// Triangles over a grid of `at(i, k)`, facing (across i) x (up k).
fn grid(columns: usize, rows: usize, at: impl Fn(f64, f64) -> Vec3) -> Vec<[Vec3; 3]> {
    let p = |i: usize, k: usize| at(i as f64 / columns as f64, k as f64 / rows as f64);
    let mut out = vec![];
    for i in 0..columns {
        for k in 0..rows {
            let q = [p(i, k), p(i + 1, k), p(i + 1, k + 1), p(i, k + 1)];
            out.push([q[0], q[1], q[2]]);
            out.push([q[0], q[2], q[3]]);
        }
    }
    out
}
fn face(triangles: Vec<[Vec3; 3]>, ruled_tolerance_mm: f64) -> SwarfWall {
    SwarfWall::Face {
        surface: mesh(triangles, 0.001),
        ruled_tolerance_mm,
        up: [0., 0., 1.],
    }
}

#[test]
fn a_face_of_the_part_gives_its_own_rulings() {
    // The twisted wall as a mesh: x runs along, the tool is at -y, which is
    // (along) x (up). Its cells' twist is 0.1 * 1 / 6, a quarter of which,
    // 0.0042 mm, is what the triangles leave the ruled surface by.
    let at = |s: f64, v: f64| [-20. + 40. * s, v * 0.1 * (-20. + 40. * s), 30. * v];
    let mut op = operation(vec![face(grid(40, 6, at), 0.02)]);
    op.side = None;
    let tool = || assembly(cutter(CutterShape::Flat, 10., 35.));
    let (moves, plan) = plan(op, tool()).unwrap();
    let report = plan.report();
    assert!((0.004..0.0055).contains(&report.ruled_error_mm), "{report:?}");
    // The mesh's own error is counted with it.
    assert!((report.wall_error_mm - report.ruled_error_mm - 0.001).abs() < 1e-9);
    let cut = passes(&moves);
    for pose in &cut[0] {
        assert!(pose.tip[1] < -4.5, "{pose:?}");
        let up = [0., 0.1 * pose.tip[0], 30.];
        assert!(norm(sub(pose.axis, unit(up))) < 0.05, "{pose:?}");
    }
    // Climb with the material on the right: along -x with the tool at -y.
    assert!(cut[0][0].tip[0] > cut[0][cut[0].len() - 1].tip[0]);

    // A bulge of 0.5 mm half way up in the middle of a flat wall is not ruled:
    // every line from its foot to its head is in the plane. (On the twisted
    // wall it nearly is: a line that runs d further along at the head than at
    // the foot is 0.1 d v (1 - v) off the wall, and 20 mm of that is 0.5.)
    let bulged = |s: f64, v: f64| {
        [-20. + 40. * s, -0.5 * (PI * s).sin() * 4. * v * (1. - v), 30. * v]
    };
    let mut op = operation(vec![face(grid(40, 16, bulged), 0.02)]);
    op.side = None;
    let refused = self::plan(op, tool()).map(|_| ()).unwrap_err();
    assert!(refused.contains("not ruled"), "{refused}");
    let number: f64 = refused
        .split("it is ")
        .nth(1)
        .and_then(|s| s.split(' ').next())
        .unwrap()
        .parse()
        .unwrap();
    assert!((number - 0.5).abs() < 0.03, "{refused}");

    // With bent ends that is found first: 0.5 mm across the wall is 0.5 cos(3.8
    // degrees) = 0.4989 from the end's own chord.
    let bent = |s: f64, v: f64| {
        let p = at(s, v);
        [p[0], p[1] - 0.5 * 4. * v * (1. - v), p[2]]
    };
    let mut op = operation(vec![face(grid(40, 16, bent), 0.02)]);
    op.side = None;
    let refused = self::plan(op, tool()).map(|_| ()).unwrap_err();
    assert!(refused.contains("its end edge is 0.49"), "{refused}");
}

#[test]
fn rulings_are_found_where_equal_lengths_do_not_give_them() {
    // The head bends away as 12 s^2, so equal shares of its length are not
    // equal s: joined by length the rulings leave the face by a quarter of a
    // millimetre; the face is ruled by equal s. Found, the wall is refused for
    // its twist (31 degrees at one end), not for not being ruled.
    let at = |s: f64, v: f64| [-20. + 40. * s, -12. * s * s * v, 20. * v];
    let mut op = operation(vec![face(grid(64, 10, at), 0.05)]);
    op.side = None;
    op.fit = SwarfFit::Middle;
    op.wall_tolerance_mm = 0.1;
    let refused = plan(op, assembly(cutter(CutterShape::Flat, 10., 30.)))
        .map(|_| ())
        .unwrap_err();
    assert!(refused.contains("twists too much"), "{refused}");
}

#[test]
fn walls_that_do_not_meet_or_say_no_side_are_refused() {
    let tool = || assembly(cutter(CutterShape::Flat, 8., 25.));
    let wall = |x0: f64, x1: f64| {
        guides(
            line([x0, 0., 0.], [x1, 0., 0.]),
            line([x0, 0., 20.], [x1, 0., 20.]),
        )
    };
    let refused = |op: SwarfOperation| plan(op, tool()).map(|_| ()).unwrap_err();
    let apart = refused(operation(vec![wall(0., 10.), wall(10.5, 20.)]));
    assert!(apart.contains("wall 1 does not meet wall 0"), "{apart}");
    assert!(apart.contains("0.5000 mm apart"), "{apart}");
    let mut op = operation(vec![wall(0., 10.)]);
    op.side = None;
    assert!(refused(op).contains("give side"));
    // The second runs the other way, so its right is the first one's left.
    let across = refused(operation(vec![wall(0., 10.), wall(20., 10.)]));
    assert!(across.contains("from the other side"), "{across}");
    // Two that meet smoothly are one pass.
    let (moves, plan) = plan(operation(vec![wall(0., 10.), wall(10., 20.)]), tool()).unwrap();
    assert_eq!((plan.report().walls, passes(&moves).len()), (2, 1));
}

// The proof against the part.

/// A flat wall over the line y = 0 that leans over the tool at -y by 5 mm in
/// 20, and the floor at Z 0 it stands on.
fn leaning_part() -> SurfaceMesh {
    let wall = |s: f64, v: f64| [-20. + 40. * s, -5. * v, 20. * v];
    // The floor faces up: x across, -y to 0 going up in k.
    let floor = |s: f64, v: f64| [-30. + 60. * s, -30. + 30. * v, 0.];
    let mut triangles = grid(4, 2, wall);
    triangles.extend(grid(6, 3, floor));
    mesh(triangles, 0.)
}

#[test]
fn the_cutters_end_is_held_on_the_floor() {
    let wall = || {
        guides(
            line([-20., 0., 0.], [20., 0., 0.]),
            line([-20., -5., 20.], [20., -5., 20.]),
        )
    };
    let mut op = operation(vec![wall()]);
    op.part = Some(leaning_part());
    let tool = || assembly(cutter(CutterShape::Flat, 10., 30.));
    // Held at the foot, the far edge of the tilted end is 10 sin(14.04) =
    // 2.43 mm under the floor. The deviation allowed on the wall is not
    // allowed there.
    let refused = plan(op.clone(), tool()).map(|_| ()).unwrap_err();
    assert!(refused.contains("rest of the part"), "{refused}");
    // On the floor the flank begins 10 tan(14.04) = 2.5 mm up the ruling,
    // plus the clearance over the cosine.
    let clearance = 0.02;
    op.end = SwarfEnd::Floor {
        point_mm: [0., 0., 0.],
        normal: [0., 0., 1.],
        clearance_mm: clearance,
    };
    let (moves, plan) = plan(op, tool()).unwrap();
    let report = plan.report();
    assert_eq!(report.unproven_moves, 0, "{report:?}");
    let lean = 0.25f64.atan();
    let expected = 2.5 + clearance / lean.cos();
    assert!((report.uncut_foot_mm - expected).abs() < 1e-3, "{report:?}");
    for pose in &passes(&moves)[0] {
        // The lowest point of the end disc.
        let low = pose.tip[2] - 5. * (1. - pose.axis[2] * pose.axis[2]).sqrt();
        assert!((low - clearance).abs() < 1e-3, "{low}");
    }
}

#[test]
fn a_lead_into_the_part_is_refused() {
    // A second wall square to the first stands where the lead comes in.
    let wall = guides(
        line([-20., 0., 0.], [20., 0., 0.]),
        line([-20., 0., 20.], [20., 0., 20.]),
    );
    let mut triangles = grid(4, 2, |s, v| [-20. + 40. * s, 0., 20. * v]);
    triangles.extend(grid(2, 2, |s, v| [24., -30. * s, 20. * v]));
    let mut op = operation(vec![wall]);
    op.part = Some(mesh(triangles, 0.));
    let refused = plan(op, assembly(cutter(CutterShape::Flat, 10., 30.)))
        .map(|_| ())
        .unwrap_err();
    // At the end of the wall the 10 mm cutter reaches x = 25.
    assert!(refused.contains("rest of the part"), "{refused}");
}

#[test]
fn it_is_an_operation_like_any_other() {
    let json = serde_json::json!({
        "kind": "swarf", "id": "s", "tool": "t",
        "walls": [{
            "kind": "guides", "pairing": "length",
            "foot": {"kind": "points", "points_mm": [[-20, 0, 0], [20, 0, 0]]},
            "head": {"kind": "points", "points_mm": [[-20, -1, 20], [20, 1, 20]], "error_mm": 0.001},
        }],
        "side": "left", "direction": "climb", "wall_tolerance_mm": 0.02,
        "lead_radius_mm": 2, "gouge_tolerance_mm": 0.01, "holder_clearance_mm": 0.5,
        "approach_mm": 2, "clearance_z_mm": 60, "feed_mm_min": 500, "plunge_mm_min": 200,
        "tolerance_mm": 1e-5, "spindle_rpm": 6000, "work_offset": 1, "tool_number": 1,
        "length_register": 1, "coolant": "off",
    });
    let op: Operation = serde_json::from_value(json).unwrap();
    assert_eq!((op.id(), op.tool(), op.work_offset()), ("s", "t", 1));
    // Written and read again it is the same.
    let written = serde_json::to_value(&op).unwrap();
    let again: Operation = serde_json::from_value(written.clone()).unwrap();
    assert_eq!(serde_json::to_value(&again).unwrap(), written);
    let Operation::Swarf(swarf) = &op else {
        panic!("read as another operation");
    };
    assert_eq!(swarf.fit, SwarfFit::Best);
    assert_eq!(swarf.lead_angle_deg, 90.);
    let tool = assembly(cutter(CutterShape::Flat, 10., 25.));
    let never = || false;
    let plan = OperationPlan::prepare(op, &tool, &stock(), [0., 0., 80.], 1, &never).unwrap();
    assert_eq!(plan.prefix_events().len(), 4);
    let OperationReport::Swarf(report) = plan.report() else {
        panic!("reported as another operation");
    };
    assert_eq!(report.wall_error_mm, 0.001);
    assert!(report.largest_tilt_rad < TAU / 100.);
    // Cancelled before it is planned.
    let json = serde_json::from_value::<Operation>(written).unwrap();
    let cancelled = || true;
    assert!(OperationPlan::prepare(json, &tool, &stock(), [0., 0., 80.], 1, &cancelled).is_err());
}

// The way to the wall on a machine's own travel.

/// A cradle A 50 mm under the part, carrying a table C about its zero.
fn cradle() -> Value {
    let joint = |word: &str, axis: Vec3, point: Vec3| {
        json!({"word": word, "side": "work", "axis": axis, "point_mm": point, "max_rate_rad_s": 1.})
    };
    let mut tilt = joint("A", [-1., 0., 0.], [0., 0., -50.]);
    tilt["travel_rad"] = json!([-0.1, 2.]);
    let mut table = joint("C", [0., 0., -1.], [0.; 3]);
    table["wraps"] = json!(true);
    json!({"joints": [tilt, table], "tool_axis": [0., 0., 1.], "gauge_mm": [0., 0., 0.],
        "part_to_machine": WorkFrame::identity()})
}
/// The cradle's machine: a spindle head `half` to every side of the tool, and
/// a table whose face is 10 under the wall.
fn bodies(half: f64) -> Value {
    let axis = json!({"drive": "head", "min_mm": -2000., "max_mm": 2000.});
    let gauge = [0., 0., assembly(cutter(CutterShape::Flat, 10., 35.)).gauge_length_mm];
    json!({
        "version": 1, "units": "mm", "id": "mill", "revision": "1", "process": "milling",
        "axes": [axis, axis, axis], "work_offset": 1, "work_to_machine": WorkFrame::identity(),
        "work_error_min_mm": [0., 0., 0.], "work_error_max_mm": [0., 0., 0.],
        "initial_axes_mm": [0., 0., 300.], "initial_tool": "t", "rapid_mode": "linear",
        "controller_reference": "synthetic",
        "tools": [{"tool": "t", "length_register": 1, "body_solids": [],
            "gauge_offset_min_mm": gauge, "gauge_offset_max_mm": gauge}],
        "bodies": [
            {"id": "head", "component": "spindle_head", "mount": "head", "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [-half, -half, 0.], "max_mm": [half, half, 100.]}]},
            {"id": "platter", "component": "auxiliary", "mount": {"rotary": {"joint": 1}}, "indexed_solids": {},
                "solids": [{"kind": "box", "min_mm": [-1500., -1500., -30.], "max_mm": [1500., 1500., -10.]}]},
        ],
        "absent_components": {"column": "synthetic", "table": "synthetic", "enclosure": "synthetic"},
        "allowed_contacts": [{"bodies": ["head", "@tool"], "reason": "held in the spindle"}],
        "tool_change_routes": {"t": {"reference": "synthetic", "before_index_mm": [], "after_index_mm": [],
            "index_envelopes": [{"kind": "box", "min_mm": [-12., -12., -110.], "max_mm": [12., 12., 0.]}],
            "replaces": ["@tool"]}},
        "program_end_route_mm": [],
        "options": {"tolerance_mm": 1e-5, "spatial_resolution_mm": 0.05, "max_axis_tests": 50_000_000,
            "max_findings": 16, "stock_contact": camlib::stock_contact::Options::default()},
        "kinematics": cradle(),
    })
}

#[test]
fn a_wall_the_machine_cannot_stand_along_is_refused_as_it_is_planned() {
    // The wall leans 11 degrees at its ends: a head 1000 wide to each side
    // then hangs 196 mm lower there, and the tool is 100 long.
    let planned = |half: f64| {
        let (mut op, _) = run_from_the_changer(400.);
        op.machine = Some(
            serde_json::from_value(json!({"kinematics": cradle(), "model": bodies(half)})).unwrap(),
        );
        let tool = assembly(cutter(CutterShape::Flat, 10., 35.));
        let spec = StockSpec {
            min_mm: [-14., -40., -3.],
            max_mm: [12., 40., 30.],
            ..stock()
        };
        SwarfPlan::prepare(op, &tool, &spec, CHANGER, 1, &|| false).map(|_| ())
    };
    planned(100.).unwrap();
    let said = planned(1000.).unwrap_err();
    assert!(
        said.contains("along the wall at")
            && said.contains("head and platter would meet, or come within 0.5 mm of each other, at A")
            && said.contains("longer tool"),
        "{said}"
    );
}

const CHANGER: Vec3 = [-300., 0., 62.];
/// A wall along Y that leans along X, one way at one end and the other at the
/// other, and its run from a tool changer 300 mm to the side on a machine
/// with `y` mm of travel either way of the table's middle.
fn run_from_the_changer(y: f64) -> (SwarfOperation, StreamManifest) {
    let mut op = operation(vec![guides(
        line([0., -40., 0.], [0., 40., 0.]),
        line([6., -40., 30.], [-6., 40., 30.]),
    )]);
    op.wall_tolerance_mm = 0.08;
    let tool = assembly(cutter(CutterShape::Flat, 10., 35.));
    let box_mm = json!({"version": 1, "units": "mm", "min_mm": [-14., -40., -3.], "max_mm": [12., 40., 30.],
        "cell_size_mm": 1.});
    let mut stock = box_mm.clone();
    let mut view = box_mm;
    stock["model"] = json!("tri_dexel");
    stock["max_rays"] = json!(1_000_000);
    stock["max_intervals"] = json!(10_000_000);
    view["max_cells"] = json!(1_000_000);
    let run = serde_json::from_value(json!({
        "version": 1, "run": {"id": "run", "revision": "1"}, "stock": stock, "tools": [tool],
        "initial_position_mm": CHANGER, "sweep": SweepOptions::default(),
        "operations": [Operation::Swarf(op.clone())],
        "indexed": {"frame": WorkFrame::identity(), "view": view, "machine": {
            "kinematics": cradle(), "min_mm": [-400., -y, -50.], "max_mm": [400., y, 400.],
            "rotary_rad": [0., 0.]}},
    }))
    .unwrap();
    (op, run)
}
/// The farthest machine Y goes from the table's middle, every joint block of
/// the moves looked at.
fn farthest_y(moves: &[Motion]) -> f64 {
    let machine: Kinematics = serde_json::from_value(cradle()).unwrap();
    let limits: RotaryLimits =
        serde_json::from_value(json!({"max_feed_mm_min": 5000.})).unwrap();
    let options = LoweringOptions {
        law: BlockLaw::Joints,
        tip_tolerance_mm: 0.005,
        axis_tolerance_rad: 1e-4,
        pole_limit_rad: 0.,
        reposition_rate_share: 1.,
    };
    let gauge = assembly(cutter(CutterShape::Flat, 10., 35.)).gauge_length_mm;
    let blocks = lower(
        moves,
        &WorkFrame::identity(),
        &machine.prepare().unwrap(),
        gauge,
        [0.; 2],
        &limits,
        &options,
        &|| false,
    )
    .unwrap();
    blocks
        .iter()
        .flat_map(|b| b.joints)
        .fold(0., |m: f64, j| m.max(j.linear_mm[1].abs()))
}

#[test]
fn the_table_turns_where_the_linear_axes_have_the_travel() {
    // The tool has to lean along X, for which the table first stands a
    // quarter turn on, the tip held to the work. At the changer that takes
    // machine Y 300 mm to the side.
    let (op, _) = run_from_the_changer(100.);
    let (moves, _) = {
        let tool = assembly(cutter(CutterShape::Flat, 10., 35.));
        let spec = StockSpec {
            min_mm: [-14., -40., -3.],
            max_mm: [12., 40., 30.],
            ..stock()
        };
        let never = || false;
        let mut plan = SwarfPlan::prepare(op, &tool, &spec, CHANGER, 1, &never).unwrap();
        let start = Stock::new(spec).unwrap();
        let mut moves = vec![];
        while let Some(m) = plan.next_motion_with_stock(&start, &never).unwrap() {
            moves.push(m);
        }
        (moves, plan)
    };
    assert!(farthest_y(&moves) > 290.);
    // With 100 mm to each side it turns over the start of the cut; the wall
    // is 40 to each side of the middle, so with 36 over the table's own axis.
    for (y, over) in [(100., 40.), (36., 0.)] {
        let (_, manifest) = run_from_the_changer(y);
        let mut producer = StreamProducer::new(manifest.clone()).unwrap();
        let mut receiver = StreamReceiver::new(manifest).unwrap();
        let mut made = vec![];
        regeneration::run_uncached(&mut producer, &|| false, |bytes| {
            if u16::from_le_bytes([bytes[10], bytes[11]]) == 11 {
                made.push(receiver.accept(bytes, DEFAULT_FRAME_LIMIT)?);
            }
            Ok(())
        })
        .unwrap();
        sound(&made);
        let far = farthest_y(&made);
        assert!(far <= y, "{far} of {y}");
        let turn = made.iter().find(|m| m.axis != AxisLaw::Fixed).unwrap();
        let [x, at, _] = turn.curve.start();
        assert!((at.abs() - over).abs() < 5., "it turns at ({x}, {at})");
        // The cut itself is the same.
        let cut = |moves: &[Motion]| -> Vec<Curve> {
            let cuts = moves.iter().filter(|m| m.kind == MoveKind::Cut);
            cuts.map(|m| m.curve.clone()).collect()
        };
        assert_eq!(cut(&made), cut(&moves));
    }
}

// The checks of a run.

/// How much the head of `twisted_block` runs away from its foot, per mm.
const LEAN: f64 = 0.3;
/// The block behind the wall from the foot (u, 0, 0) to the head
/// (u, LEAN u, 30), u from -20 to 20, back to y = 14, closed. Its cells are 1
/// by 1 mm, so its facets leave the wall by a quarter of the cells' twist:
/// 0.3 / 30 / 4 = 0.0025 mm.
fn twisted_block() -> Vec<[Vec3; 3]> {
    let u = |i: usize| i as f64 - 20.;
    let wall = |i: usize, k: usize| [u(i), LEAN * u(i) * (k as f64 / 30.), k as f64];
    let back = |i: usize, z: f64| [u(i), 14., z];
    let mut out = vec![];
    let mut quad = |q: [Vec3; 4]| out.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
    for i in 0..40 {
        for k in 0..30 {
            quad([
                wall(i, k),
                wall(i + 1, k),
                wall(i + 1, k + 1),
                wall(i, k + 1),
            ]);
        }
        quad([wall(i, 30), wall(i + 1, 30), back(i + 1, 30.), back(i, 30.)]);
        quad([wall(i + 1, 0), wall(i, 0), back(i, 0.), back(i + 1, 0.)]);
        quad([back(i + 1, 0.), back(i, 0.), back(i, 30.), back(i + 1, 30.)]);
    }
    // The two ends: a fan from the back's foot over the rulings there.
    for i in [0, 40] {
        let mut edge: Vec<Vec3> = (0..=30).map(|k| wall(i, k)).collect();
        edge.push(back(i, 30.));
        for w in edge.windows(2) {
            let (a, b) = if i == 0 { (w[0], w[1]) } else { (w[1], w[0]) };
            out.push([back(i, 0.), a, b]);
        }
    }
    out
}
/// A box, closed: corner i has bit k set where it is at the high end of axis k.
fn cuboid(lo: Vec3, hi: Vec3) -> Vec<[Vec3; 3]> {
    let p = |i: usize| -> Vec3 {
        std::array::from_fn(|k| if (i >> k) & 1 == 0 { lo[k] } else { hi[k] })
    };
    [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ]
    .iter()
    .flat_map(|[a, b, c, d]| [[p(*a), p(*b), p(*c)], [p(*a), p(*c), p(*d)]])
    .collect()
}
const GOUGE: f64 = 0.015;
/// A run of the twisted wall, cut in one pass by a 10 mm cutter square to its
/// middle with the lowest point of its end at Z 0, against `part`.
fn checked_run(part: Vec<[Vec3; 3]>) -> StreamManifest {
    let mut op = operation(vec![guides(
        line([-20., 0., 0.], [20., 0., 0.]),
        line([-20., -20. * LEAN, 30.], [20., 20. * LEAN, 30.]),
    )]);
    op.fit = SwarfFit::Middle;
    op.wall_tolerance_mm = 0.08;
    op.end = SwarfEnd::Floor {
        point_mm: [0.; 3],
        normal: [0., 0., 1.],
        clearance_mm: 0.,
    };
    let tool = assembly(cutter(CutterShape::Flat, 10., 35.));
    serde_json::from_value(serde_json::json!({
        "version": 1,
        "run": {"id": "run", "revision": "1"},
        "stock": {"version": 1, "units": "mm", "model": "tri_dexel", "cell_size_mm": 1.,
            "min_mm": [-20., -12., -3.], "max_mm": [20., 14., 30.],
            "max_rays": 1_000_000, "max_intervals": 10_000_000},
        "tools": [tool],
        "initial_position_mm": [0., 0., 80.],
        "sweep": SweepOptions::default(),
        "operations": [Operation::Swarf(op)],
        "verification": {"scene": null, "solid": {
            "id": "part", "revision": "1", "surface": mesh(part, 0.0026),
            "tolerance_mm": 0.02, "gouge_tolerance_mm": GOUGE, "clearance_mm": 0.,
            "max_tests": 1_000_000, "compare": true, "history_proven": true}},
    }))
    .unwrap()
}
/// The run's moves and its report on the part, read back as a receiver does.
fn part_report(m: &StreamManifest) -> (Vec<Motion>, PartReport) {
    let mut producer = StreamProducer::new(m.clone()).unwrap();
    let mut receiver = StreamReceiver::new(m.clone()).unwrap();
    let binding = Binding::new(m).unwrap();
    let never = std::sync::atomic::AtomicBool::new(false);
    let (mut moves, mut found) = (vec![], None);
    regeneration::run_uncached(&mut producer, &never, |bytes| {
        match u16::from_le_bytes([bytes[10], bytes[11]]) {
            11 => moves.push(receiver.accept(bytes, DEFAULT_FRAME_LIMIT)?),
            8 => {
                let record = binding.decode(bytes, receiver.completed(), moves.last())?;
                if let Check::Solid { report } = record.check {
                    found = Some(*report);
                }
            }
            _ => {}
        }
        Ok(())
    })
    .unwrap();
    (moves, found.unwrap())
}
/// (8.8) for this wall: a ruling turns by t = LEAN / 30 a mm along it, and
/// half way up, where the cutter is square to it, the axis' way is
/// sqrt(1 + (R t)^2) of the wall's. At the ends, 15 mm away:
/// 5 * 15^2 * 0.01^2 / 2 / 1.0025 = 0.0561 mm.
const OVERCUT: f64 = 0.0561;

#[test]
fn a_runs_checks_allow_the_certified_cut_on_the_wall() {
    // Another piece of the part, 1.5 mm under the cutter's end.
    let mut part = twisted_block();
    part.extend(cuboid([-4., -11.5, -3.], [-2., -9., -1.5]));
    let (moves, report) = part_report(&checked_run(part));
    assert_eq!(report.status, Status::Clear, "{report:?}");
    assert_eq!(
        (report.moves.gouges, report.moves.unproven),
        (0, 0),
        "{report:?}"
    );
    // The deviation is the plan's own, more than the gouge tolerance and
    // within the operation's; the report says what was allowed and to how many
    // moves.
    let [allowed] = &report.deviations[..] else {
        panic!("{report:?}");
    };
    assert_eq!((allowed.operation.as_str(), allowed.earlier), ("s", false));
    assert_eq!(allowed.wall_tolerance_mm, 0.08);
    // The stations' own share is a sixteenth of the tolerance for their
    // chords and as much for the turns between them, the certificate's
    // resolution a fiftieth.
    let most = OVERCUT + 0.08 / 8. + 0.08 / 50.;
    assert!(
        (OVERCUT * 0.99..most).contains(&allowed.certified_mm),
        "{allowed:?}"
    );
    let cuts = moves.iter().filter(|m| m.kind.cuts()).count() as u64;
    assert!((1..=cuts).contains(&allowed.moves), "{allowed:?}");
    assert!(
        report.detail.contains("operation s is certified"),
        "{report:?}"
    );
}

#[test]
fn the_tool_leaves_a_swarf_wall_at_rapid_once_it_is_clear() {
    // The stock is 30 high. Past the wall's end the tool leans, by about
    // atan(20 LEAN / 30) = 11.31 degrees, so the lowest point of its end is
    // about 5 sin 11.31 = 0.98 under the tip. The plan draws it back until that
    // point is 6 mm over the stock.
    let lowest = |tip: Vec3, m: &Motion| {
        let AxisLaw::Turn { start, .. } = m.axis else {
            panic!("{m:?}");
        };
        assert!((start[2] - 11.31f64.to_radians().cos()).abs() < 0.01, "{m:?}");
        tip[2] - 5. * start[0].hypot(start[1])
    };
    let mut m = checked_run(twisted_block());
    let Operation::Swarf(op) = &mut m.operations[0] else {
        panic!("a swarf operation");
    };
    op.approach_mm = 6.;
    let [fed, split] = [false, true].map(|rapid| {
        m.rapid_retracts = rapid;
        let (moves, report) = part_report(&m);
        assert_eq!(report.status, Status::Clear, "{report:?}");
        assert_eq!((report.moves.gouges, report.moves.unproven), (0, 0), "{report:?}");
        assert!((1..).zip(&moves).all(|(id, m)| m.id == id));
        moves
    });
    let last = |moves: &[Motion]| moves.iter().rposition(|m| m.kind == MoveKind::Lead).unwrap();
    let (a, b) = (last(&fed), last(&split));
    assert_eq!(fed[..=a], split[..=b]);
    // Fed in one move unless it is asked for.
    let out = &fed[a + 1];
    assert_eq!((out.kind, out.feed_mm_min), (MoveKind::Retract, Some(500.)));
    assert!((lowest(out.curve.end(), out) - 36.).abs() < 1e-6, "{out:?}");
    // Asked for, fed no further than the stock's top, a cell beyond it, a
    // quarter by the search and a cell's half diagonal by the rays.
    let rapid = split[b + 1..].iter().find(|m| m.kind == MoveKind::Rapid).unwrap();
    let from = lowest(rapid.curve.start(), rapid);
    assert!(from <= 30. + 1. + 0.25 + 0.75, "{rapid:?}");
    assert_eq!(rapid.curve.end(), out.curve.end());
    let way = sub(rapid.curve.end(), rapid.curve.start());
    assert!(way[2] > 3.5, "{rapid:?}");
    let AxisLaw::Turn { start, .. } = rapid.axis else {
        panic!("{rapid:?}");
    };
    assert!(norm(cross(unit(way), start)) < 1e-9, "{rapid:?}");
}

#[test]
fn a_gouge_as_deep_anywhere_else_is_still_one() {
    // The same piece as high over Z 0 as the cut into the wall is deep. Left
    // of the middle the tool leans away from the wall, so the lowest point of
    // its end, at Z 0, is the rim on the far side, 10 mm from the wall: it runs
    // through the piece. A little inside the rim, as far from it as from the
    // end, the piece is deepest in the cutter: 0.0561 less the end's rise over
    // that, 0.056 * tan(LEAN * 4 / 30) = 0.0022 mm at most.
    let mut part = twisted_block();
    part.extend(cuboid([-4., -11.5, -3.], [-2., -9., OVERCUT]));
    let (_, report) = part_report(&checked_run(part));
    assert_eq!(report.status, Status::Violation, "{report:?}");
    assert!(report.moves.gouges > 0, "{report:?}");
    let gouges: Vec<(f64, Vec3)> = report
        .moves
        .findings
        .iter()
        .filter_map(|f| Some((f.depth_mm?, f.point_mm?)))
        .collect();
    let deepest = gouges.iter().fold(0f64, |m, g| m.max(g.0));
    assert!(
        (OVERCUT - 0.004..OVERCUT + 1e-3).contains(&deepest),
        "{deepest}"
    );
    for (_, at) in gouges {
        assert!(at[1] < -8.9 && at[2] > -0.1, "{at:?}");
    }
    // No deeper than the operation is certified for on its own wall.
    assert!(report.deviations[0].certified_mm > OVERCUT * 0.99);
    assert!(report.detail.contains("cut part part deeper"), "{report:?}");
}

#[test]
fn a_program_read_back_is_allowed_what_its_operation_was() {
    let part = twisted_block();
    let planned = checked_run(part);
    let (moves, _) = part_report(&planned);
    let Operation::Swarf(op) = planned.operations[0].clone() else {
        panic!("a swarf operation");
    };
    // The same moves given to a run that has no operation, with and without
    // the operation named to its checks.
    let given = |walls: Vec<SwarfWalls>| {
        let mut m = planned.clone();
        m.operations.clear();
        m.verification.as_mut().unwrap().swarf = walls;
        let mut producer = StreamProducer::new(m).unwrap();
        let never = std::sync::atomic::AtomicBool::new(false);
        for motion in &moves {
            producer
                .push_checked_motion(motion.clone(), DEFAULT_FRAME_LIMIT, &never)
                .unwrap();
        }
        let bytes = producer.finish_solid_verification(&never).unwrap();
        let binding = Binding::new(producer.manifest()).unwrap();
        let record = binding
            .decode(&bytes.unwrap(), producer.completed(), None)
            .unwrap();
        match record.check {
            Check::Solid { report } => *report,
            other => panic!("{other:?}"),
        }
    };
    let walls = |earlier: bool| SwarfWalls {
        operation: op.clone(),
        tool: planned.tools[0].clone(),
        frame: WorkFrame::identity(),
        earlier,
    };
    let known = given(vec![walls(false)]);
    assert_eq!(known.status, Status::Clear, "{known:?}");
    assert!(known.deviations[0].moves > 0);
    let unknown = given(vec![]);
    assert_eq!(unknown.status, Status::Violation, "{unknown:?}");
    assert!(unknown.deviations.is_empty());
    // Of a setup before, it allows no move of this run anything.
    let earlier = given(vec![walls(true)]);
    assert_eq!(earlier.moves.gouges, unknown.moves.gouges, "{earlier:?}");
    assert!(earlier.deviations[0].earlier && earlier.deviations[0].moves == 0);
}
