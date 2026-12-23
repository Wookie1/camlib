//! Cutter profiles and their contact with a part (#6): every shape's pieces
//! worked out by hand, the tip placed for a contact against the cutter's own
//! surface sampled densely from those pieces, curvatures against differences
//! on that surface, and the barrel and tapered-ball cutters in the stock.
use camlib::{dexel::*, motion::*, stock::*, tool::*};
use std::f64::consts::{PI, TAU};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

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
fn arc(center: [f64; 2], radius: f64, normal_h: [f64; 2]) -> ProfilePiece {
    ProfilePiece::Arc {
        center,
        radius,
        normal_h,
    }
}
fn cone(from: [f64; 2], to: [f64; 2]) -> ProfilePiece {
    ProfilePiece::Cone { from, to }
}
/// The general barrel used throughout: diameter 10, corner 1, flank arc 51,
/// widest 15 mm up, cutting 20 mm. The arcs' centres are 51 - 1 = 50 apart
/// and 15 - 1 = 14 in height, so 48 in radius: the flank's at r = 5 - 51 =
/// -46, the corner's at r = 2. The normal they share is (48, -14) / 50. At
/// the top the flank's normal has the axial part (20 - 15) / 51.
fn barrel(cutting: f64) -> Cutter {
    let shape = CutterShape::Barrel {
        flank_radius_mm: 51.,
        corner_radius_mm: 1.,
        widest_height_mm: 15.,
    };
    cutter(shape, 10., cutting)
}
/// Ball radius 2 and a taper of tangent 3/4 a side (sine 0.6, cosine 0.8):
/// the flank leaves the ball at radius 1.6, height 0.8, and reaches the full
/// radius 5 at 0.8 + 3.4 / 0.75.
fn tapered() -> Cutter {
    let shape = CutterShape::TaperedBall {
        ball_radius_mm: 2.,
        taper_angle_rad: 0.75f64.atan(),
    };
    cutter(shape, 10., 12.)
}
const FULL: f64 = 0.8 + 3.4 / 0.75;

/// Every shape with a filled profile, and its pieces by hand.
fn shapes() -> Vec<(&'static str, Cutter, Vec<ProfilePiece>)> {
    // Included angles whose half has tangent 3/4: normal (0.8, -0.6).
    let angle = 2. * 0.75f64.atan();
    let mut lollipop = cutter(CutterShape::Lollipop, 6., 4.8);
    lollipop.neck = Some(Neck {
        diameter_mm: 4.,
        length_mm: 10.,
    });
    let mut dovetail = cutter(
        CutterShape::Dovetail {
            flank_angle_rad: (4f64 / 3.).atan(),
        },
        10.,
        2.,
    );
    dovetail.shank_diameter_mm = 6.;
    vec![
        (
            "flat",
            cutter(CutterShape::Flat, 6., 12.),
            vec![
                cone([0., 0.], [3., 0.]),
                arc([3., 0.], 0., [-1., 0.]),
                cone([3., 0.], [3., 12.]),
            ],
        ),
        (
            "ball",
            cutter(CutterShape::Ball, 6., 12.),
            vec![arc([0., 3.], 3., [-1., 0.]), cone([3., 3.], [3., 12.])],
        ),
        (
            "bull",
            cutter(
                CutterShape::Bull {
                    corner_radius_mm: 0.5,
                },
                6.,
                12.,
            ),
            vec![
                cone([0., 0.], [2.5, 0.]),
                arc([2.5, 0.5], 0.5, [-1., 0.]),
                cone([3., 0.5], [3., 12.]),
            ],
        ),
        (
            "drill",
            cutter(
                CutterShape::Drill {
                    point_angle_rad: angle,
                },
                6.,
                12.,
            ),
            vec![
                arc([0., 0.], 0., [-1., -0.6]),
                cone([0., 0.], [3., 4.]),
                arc([3., 4.], 0., [-0.6, 0.]),
                cone([3., 4.], [3., 12.]),
            ],
        ),
        (
            "chamfer",
            cutter(
                CutterShape::Chamfer {
                    included_angle_rad: angle,
                    tip_diameter_mm: 1.2,
                },
                6.,
                12.,
            ),
            vec![
                cone([0., 0.], [0.6, 0.]),
                arc([0.6, 0.], 0., [-1., -0.6]),
                cone([0.6, 0.], [3., 3.2]),
                arc([3., 3.2], 0., [-0.6, 0.]),
                cone([3., 3.2], [3., 12.]),
            ],
        ),
        (
            // Cut off 1.8 above the centre of a ball of radius 3.
            "lollipop",
            lollipop,
            vec![arc([0., 3.], 3., [-1., 0.6])],
        ),
        (
            // 2 mm up a flank 4 in 3 it is 1.5 narrower.
            "dovetail",
            dovetail,
            vec![
                cone([0., 0.], [5., 0.]),
                arc([5., 0.], 0., [-1., 0.6]),
                cone([5., 0.], [3.5, 2.]),
            ],
        ),
        (
            "barrel",
            barrel(20.),
            vec![
                cone([0., 0.], [2., 0.]),
                arc([2., 1.], 1., [-1., -0.28]),
                arc([-46., 15.], 51., [-0.28, 5. / 51.]),
            ],
        ),
        (
            "tapered ball",
            tapered(),
            vec![
                arc([0., 2.], 2., [-1., -0.6]),
                cone([1.6, 0.8], [5., FULL]),
                arc([5., FULL], 0., [-0.6, 0.]),
                cone([5., FULL], [5., 12.]),
            ],
        ),
    ]
}

fn near(a: ProfilePiece, b: ProfilePiece) -> bool {
    let pair = |a: [f64; 2], b: [f64; 2]| (0..2).all(|i| (a[i] - b[i]).abs() < 1e-9);
    match (a, b) {
        (
            ProfilePiece::Arc {
                center: c,
                radius: r,
                normal_h: n,
            },
            ProfilePiece::Arc {
                center,
                radius,
                normal_h,
            },
        ) => pair(c, center) && (r - radius).abs() < 1e-9 && pair(n, normal_h),
        (ProfilePiece::Cone { from: a, to: b }, ProfilePiece::Cone { from, to }) => {
            pair(a, from) && pair(b, to)
        }
        _ => false,
    }
}

#[test]
fn every_shape_has_the_pieces_worked_out_by_hand() {
    for (name, cutter, expected) in shapes() {
        let got = cutter.prepare().unwrap().profile_pieces();
        assert!(
            got.len() == expected.len() && got.iter().zip(&expected).all(|(a, b)| near(*a, *b)),
            "{name}: {got:?}"
        );
    }
    let beam = cutter(CutterShape::Beam, 1., 5.).prepare().unwrap();
    assert!(beam.profile_pieces().is_empty());
    assert!(
        beam.tip_for_contact([0.; 3], [0., 0., 1.], [0., 0., 1.], [1., 0., 0.])
            .is_none()
    );
    // A cone that ends with the cutting part has no edge above it.
    let mut short = tapered();
    short.cutting_length_mm = FULL;
    let pieces = short.prepare().unwrap().profile_pieces();
    assert_eq!(pieces.len(), 2, "{pieces:?}");
}

#[test]
fn a_barrel_with_its_corner_on_the_axis_has_a_ball_tip() {
    // Centres 48 apart in radius again, the flank's at 3 - 51 = -48: the
    // corner's is on the axis.
    let shape = CutterShape::Barrel {
        flank_radius_mm: 51.,
        corner_radius_mm: 1.,
        widest_height_mm: 15.,
    };
    let tangential = cutter(shape, 6., 15.);
    assert!(!tangential.undercuts());
    let pieces = tangential.prepare().unwrap().profile_pieces();
    let expected = [
        arc([0., 1.], 1., [-1., -0.28]),
        arc([-48., 15.], 51., [-0.28, 0.]),
    ];
    assert!(
        pieces.len() == 2 && pieces.iter().zip(expected).all(|(a, b)| near(*a, b)),
        "{pieces:?}"
    );
}

#[test]
fn barrel_and_tapered_ball_radii_and_heights() {
    let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} {b}");
    let general = barrel(20.);
    assert!(general.undercuts() && !barrel(15.).undercuts());
    let general = general.prepare().unwrap();
    let radius = |c: &PreparedCutter, z: f64| c.radius_at(z).unwrap().radius_mm;
    let top = -46. + (51f64 * 51. - 25.).sqrt();
    for (z, r) in [(0., 2.), (0.72, 2.96), (15., 5.), (20., top)] {
        close(radius(&general, z), r);
    }
    close(general.widest_height(), 15.);
    for (r, z) in [(0., 0.), (2., 0.), (2.96, 0.72), (5., 15.)] {
        close(general.tip_height_at_radius(r).unwrap(), z);
    }
    // Radius 4.9 is 50.9 from the flank arc's centre, 3.19 either side of 15.
    let half = (51f64 * 51. - 50.9 * 50.9).sqrt();
    let heights = general.heights_at_radius(4.9).unwrap();
    close(heights[0], 15. - half);
    close(heights[1], 15. + half);
    assert_eq!(general.heights_at_radius(4.5).unwrap()[1], 20.);
    assert_eq!(general.tip_height_at_radius(5.1), None);

    let taper = tapered().prepare().unwrap();
    for (z, r) in [(0., 0.), (0.4, 1.2), (0.8, 1.6), (2.8, 3.1), (FULL, 5.), (9., 5.)] {
        close(radius(&taper, z), r);
    }
    for (r, z) in [(0., 0.), (1.2, 0.4), (1.6, 0.8), (3.1, 2.8), (5., FULL)] {
        close(taper.tip_height_at_radius(r).unwrap(), z);
        assert_eq!(taper.heights_at_radius(r).unwrap()[1], 12.);
    }
}

#[test]
fn shapes_no_cutter_can_have_are_refused() {
    let refused = |c: Cutter, words: &str| {
        let e = c.prepare().err().unwrap();
        assert!(e.contains(words), "{e}");
    };
    let shape = |flank, corner, widest| CutterShape::Barrel {
        flank_radius_mm: flank,
        corner_radius_mm: corner,
        widest_height_mm: widest,
    };
    refused(cutter(shape(51., 60., 15.), 10., 20.), "smaller than its flank radius");
    refused(cutter(shape(51., 1., 25.), 10., 20.), "above its cutting length");
    // The flank would be on the far side of the axis at the tip: 4 - 51 + 48
    // is positive, 2 - 51 + 48 is not.
    refused(cutter(shape(51., 1., 15.), 4., 20.), "tangent to its tip");
    refused(cutter(shape(51., 4., 3.), 10., 20.), "tangent to its tip");
    refused(cutter(shape(20., 1., 5.), 6., 24.), "ends on its axis");
    refused(cutter(shape(f64::NAN, 1., 5.), 6., 24.), "positive and finite");
    let shape = |ball, taper| CutterShape::TaperedBall {
        ball_radius_mm: ball,
        taper_angle_rad: taper,
    };
    refused(cutter(shape(2., 0.), 10., 20.), "taper per side");
    refused(cutter(shape(2., 0.1), 3.9, 20.), "where the taper leaves the ball");
    // tan 0.1 over 20 mm adds 1.8 mm of radius to the ball's 2, not 3.
    refused(cutter(shape(2., 0.1), 10., 20.), "the taper only reaches 7.6");
}

#[test]
fn the_shapes_are_written_and_read_by_name() {
    for (shape, text) in [
        (
            barrel(20.).shape,
            r#"{"kind":"barrel","flank_radius_mm":51.0,"corner_radius_mm":1.0,"widest_height_mm":15.0}"#,
        ),
        (
            CutterShape::TaperedBall {
                ball_radius_mm: 1.5,
                taper_angle_rad: 0.125,
            },
            r#"{"kind":"tapered_ball","ball_radius_mm":1.5,"taper_angle_rad":0.125}"#,
        ),
    ] {
        assert_eq!(serde_json::to_string(&shape).unwrap(), text);
        assert_eq!(serde_json::from_str::<CutterShape>(text).unwrap(), shape);
    }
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
/// The profile sampled from its pieces, `n` points each.
fn samples(pieces: &[ProfilePiece], n: usize) -> Vec<[f64; 2]> {
    let mut out = vec![];
    for piece in pieces {
        for i in 0..=n {
            let t = i as f64 / n as f64;
            out.push(match *piece {
                ProfilePiece::Arc {
                    center,
                    radius,
                    normal_h,
                } => {
                    let [a, b] = normal_h.map(f64::asin);
                    let angle = a + t * (b - a);
                    [
                        center[0] + radius * angle.cos(),
                        center[1] + radius * angle.sin(),
                    ]
                }
                ProfilePiece::Cone { from, to } => [
                    from[0] + t * (to[0] - from[0]),
                    from[1] + t * (to[1] - from[1]),
                ],
            });
        }
    }
    out
}

/// C1 of docs/multi-axis-checks/contact.py: placed for a contact under random
/// lead and tilt, no point of the cutter is below the tangent plane, and its
/// lowest is at the contact.
#[test]
fn a_cutter_placed_for_a_contact_touches_there_and_nowhere_below() {
    let mut r = random(0x5eed_0006);
    for (name, cutter, pieces) in shapes() {
        let prepared = cutter.prepare().unwrap();
        let profile = samples(&pieces, 120);
        for pose in 0..8 {
            let n = unit([r(), r(), r()]);
            let f = unit(cross(n, [r(), r(), r()]));
            let b = cross(n, f);
            // (8.1); a barrel cuts with its flank, nearly along the surface.
            let (lead, tilt) = if name == "barrel" && pose % 2 == 0 {
                (0.07 * r(), 1.52 + 0.12 * r())
            } else {
                (0.32 + 0.25 * r(), 0.6 * r())
            };
            let a = sum(&[
                (lead.sin(), f),
                (lead.cos() * tilt.cos(), n),
                (lead.cos() * tilt.sin(), b),
            ]);
            let p = [50. * r(), 50. * r(), 50. * r()];
            let tip = prepared
                .tip_for_contact(p, n, a, f)
                .unwrap_or_else(|| panic!("{name}: no contact at lead {lead}, tilt {tilt}"));
            let u = unit(cross(a, n));
            let v = cross(a, u);
            let (mut least, mut at) = (f64::INFINITY, [0.; 3]);
            for [radius, height] in &profile {
                for k in 0..180 {
                    let (sin, cos) = (TAU * k as f64 / 180.).sin_cos();
                    let q = sum(&[
                        (1., tip),
                        (*height, a),
                        (radius * cos, u),
                        (radius * sin, v),
                    ]);
                    let above = dot(sum(&[(1., q), (-1., p)]), n);
                    if above < least {
                        (least, at) = (above, q);
                    }
                }
            }
            assert!(least > -1e-9, "{name}: {least} below the plane");
            // The nearest sample misses the contact by half a step at most:
            // 0.06 mm up the barrel's flank, 0.09 mm round it.
            assert!(least < 5e-3, "{name}: {least} above the plane");
            assert!(far(at, p) < 0.5, "{name}: lowest {at:?}, contact {p:?}");
        }
    }
}

#[test]
fn contacts_at_the_ends_of_the_pieces() {
    let up = [0., 0., 1.];
    let x = [1., 0., 0.];
    let p = [7., 8., 9.];
    let close = |a: Option<Vec3>, b: Vec3| assert!(far(a.unwrap(), b) < 1e-9, "{a:?} {b:?}");
    let all = shapes();
    let get = |name: &str| {
        let (_, cutter, _) = all.iter().find(|s| s.0 == name).unwrap();
        cutter.prepare().unwrap()
    };
    // Upright on a level spot: a flat face puts its edge toward the feed on
    // the point, whatever the feed's part along the axis; a ball its tip.
    let (flat, bull, ball) = (get("flat"), get("bull"), get("ball"));
    close(flat.tip_for_contact(p, up, up, [2., 0., 5.]), [4., 8., 9.]);
    close(flat.tip_for_contact(p, up, up, [0., -1., 0.]), [7., 11., 9.]);
    close(flat.tip_for_contact(p, up, up, up), p);
    close(bull.tip_for_contact(p, up, up, x), [4.5, 8., 9.]);
    close(ball.tip_for_contact(p, up, up, x), p);
    close(get("drill").tip_for_contact(p, up, up, x), p);
    // Against a wall facing -X the cutter stands on its -X side, touching
    // with its +X side at the lower end of its cylinder.
    let wall = [-1., 0., 0.];
    close(flat.tip_for_contact(p, wall, up, x), [4., 8., 9.]);
    close(ball.tip_for_contact(p, wall, up, x), [4., 8., 6.]);
    close(bull.tip_for_contact(p, wall, up, x), [4., 8., 8.5]);
    // The barrel's widest circle, 15 up.
    close(get("barrel").tip_for_contact(p, wall, up, x), [2., 8., -6.]);
    // A normal a rounding past the end of a range is that end.
    let tilted = [-1., 0., -1e-13];
    close(flat.tip_for_contact(p, tilted, up, x), [4., 8., 9.]);
    // A ceiling: only a cutter that narrows upward has such a normal, and
    // only as far as its flank turns (0.6).
    let ceiling = |h: f64| [-(1. - h * h).sqrt(), 0., -h];
    assert!(flat.tip_for_contact(p, ceiling(0.3), up, x).is_none());
    assert!(get("lollipop").tip_for_contact(p, ceiling(0.5), up, x).is_some());
    assert!(get("lollipop").tip_for_contact(p, ceiling(0.7), up, x).is_none());
    assert!(get("dovetail").tip_for_contact(p, ceiling(0.5), up, x).is_some());
    assert!(get("barrel").tip_for_contact(p, ceiling(0.2), up, x).is_none());
    // A tapered ball whose cutting part ends with its taper has nothing
    // steeper than its flank (normal height 0.6) and touches at it with the
    // end of its ball: (1.6, 0.8) in (r, h).
    let mut short = tapered();
    short.cutting_length_mm = FULL;
    let short = short.prepare().unwrap();
    assert!(short.tip_for_contact(p, [-0.9, 0., 0.19f64.sqrt()], up, x).is_none());
    close(
        short.tip_for_contact(p, [-0.8, 0., 0.6], up, x),
        [7. - 1.6, 8., 9. - 0.8],
    );
}

#[test]
fn curvatures_at_a_contact() {
    let up = [0., 0., 1.];
    let all = shapes();
    let get = |name: &str| {
        let (_, cutter, _) = all.iter().find(|s| s.0 == name).unwrap();
        cutter.prepare().unwrap()
    };
    let close = |a: f64, b: f64| assert!(a == b || (a - b).abs() < 1e-9, "{a} {b}");
    // The part's normal 30 degrees off the axis: sin = 1/2.
    let n = [0.5, 0., 0.75f64.sqrt()];
    for (name, meridian, parallel) in [
        // An edge of radius 3: the tilted flat cutter's 3 / sin 30.
        ("flat", f64::INFINITY, 0.5 / 3.),
        ("ball", 1. / 3., 1. / 3.),
        // The contact is 2.5 + 0.5 / 2 from the axis.
        ("bull", 2., 0.5 / 2.75),
        ("tapered ball", 0.5, 0.5),
        // The corner: 2 + 1 / 2 from the axis.
        ("barrel", 1., 0.5 / 2.5),
    ] {
        let ([m, l], along) = get(name).curvature_at_contact(n, up).unwrap();
        close(m, meridian);
        close(l, parallel);
        // The parallel is a level circle, square to the lean.
        assert!(along[1].abs() > 1. - 1e-12 && along[0] == 0. && along[2] == 0.);
    }
    let wall = [1., 0., 0.];
    let ([m, l], _) = get("barrel").curvature_at_contact(wall, up).unwrap();
    close(m, 1. / 51.);
    close(l, 1. / 5.);
    // Straight above the contact: no curvature on that side.
    for (name, parallel) in [("flat", 1. / 3.), ("ball", 1. / 3.)] {
        let ([m, l], _) = get(name).curvature_at_contact(wall, up).unwrap();
        close(m, 0.);
        close(l, parallel);
    }
    // On the taper's own normal, 1.6 out: 0.8 / 1.6 round it, 0 along it.
    let ([m, l], _) = get("tapered ball").curvature_at_contact([0.8, 0., 0.6], up).unwrap();
    close(m, 0.);
    close(l, 0.5);
    // Level: a ball's tip, a face, a point.
    for (name, k) in [("ball", 1. / 3.), ("flat", 0.), ("bull", 0.), ("drill", f64::INFINITY)] {
        let ([m, l], along) = get(name).curvature_at_contact(up, up).unwrap();
        close(m, k);
        close(l, k);
        assert!((dot(along, along) - 1.).abs() < 1e-12 && dot(along, up).abs() < 1e-12);
    }
    assert!(get("flat").curvature_at_contact([0.6, 0., -0.8], up).is_none());

    // Along both directions against the cutter's surface itself: a point a
    // small step along the meridian (an angle on the flank arc of radius 51
    // about (-46, 15)) or round the parallel stands k d^2 / 2 off the plane.
    let angle: f64 = -0.2;
    let (sin, cos) = angle.sin_cos();
    let n = [-cos, 0., -sin];
    let ([m, l], along) = get("barrel").curvature_at_contact(n, up).unwrap();
    let contact = [-46. + 51. * cos, 0., 15. + 51. * sin];
    let height = |q: Vec3| dot(sum(&[(1., q), (-1., contact)]), n);
    for step in [-1e-3, 1e-3] {
        let q = [
            -46. + 51. * (angle + step).cos(),
            0.,
            15. + 51. * (angle + step).sin(),
        ];
        assert!((height(q) / ((51f64 * step).powi(2) / 2.) / m - 1.).abs() < 1e-3);
        let q = [contact[0] * step.cos(), contact[0] * step.sin(), contact[2]];
        assert!((height(q) / ((contact[0] * step).powi(2) / 2.) / l - 1.).abs() < 1e-3);
        assert!((along[1].abs() - 1.).abs() < 1e-12);
    }
}

/// The volume inside the profile's outer side, seen from below, from the tip
/// up to `depth`: what a plunge that deep removes.
fn plunge_volume(pieces: &[ProfilePiece], depth: f64) -> f64 {
    let points = samples(pieces, 20_000);
    let (mut volume, mut widest) = (0., 0f64);
    let mut last = [0f64, 0.];
    for [r, h] in points {
        let (r, h) = (r.max(widest), h.min(depth));
        widest = r;
        volume += PI * (r * r + r * last[0] + last[0] * last[0]) / 3. * (h - last[1]).max(0.);
        last = [r, h.max(last[1])];
    }
    volume + PI * widest * widest * (depth - last[1]).max(0.)
}

#[test]
fn plunges_remove_the_cutters_own_volume() {
    let all = shapes();
    for (name, depth) in [("barrel", 17.), ("tapered ball", 8.)] {
        let (_, cutter, pieces) = all.iter().find(|s| s.0 == name).unwrap();
        let tool = ToolAssembly {
            id: "t".into(),
            cutter: cutter.clone(),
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
        .unwrap();
        let spec = DexelStockSpec {
            version: 1,
            units: "mm".into(),
            model: DexelModel::TriDexel,
            min_mm: [-7., -7., 0.],
            max_mm: [7., 7., 20.],
            cell_size_mm: 0.2,
            max_rays: 10_000_000,
            max_intervals: 100_000_000,
            blank: None,
        };
        let mut stock = DexelStock::new(spec.clone()).unwrap();
        let motion = Motion {
            id: 1,
            operation: "op".into(),
            tool: "t".into(),
            kind: MoveKind::Plunge,
            curve: Curve::Line {
                start: [0., 0., 21.],
                end: [0., 0., 20. - depth],
            },
            feed_mm_min: Some(100.),
            axis: Default::default(),
        };
        let truth = plunge_volume(pieces, depth);
        let delta = stock
            .preview_sweep(&tool, &motion, 1., SweepOptions::default(), &NEVER)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        let v = stock.volume();
        assert!(
            v.removed_lower_mm3 <= truth && truth <= v.removed_upper_mm3,
            "{name}: {truth} {v:?}"
        );
        assert!(v.removed_upper_mm3 < 1.2 * truth, "{name}: {truth} {v:?}");
        // The height field takes the tapered ball as any widening cutter,
        // and refuses the barrel that narrows again.
        let height = Stock::new(spec.view_spec().unwrap()).unwrap();
        let swept = height.preview_sweep(&tool, &motion, 1., SweepOptions::default(), &NEVER);
        if name == "barrel" {
            assert!(swept.err().unwrap().contains("barrel"));
        } else {
            let mut height = height;
            height.apply_delta(&swept.unwrap()).unwrap();
            let v = height.volume();
            assert!(
                v.removed_lower_mm3 <= truth && truth <= v.removed_upper_mm3,
                "{name}: {truth} {v:?}"
            );
        }
    }
    // The oracle itself: a ball of radius 2 up to 0.8 (the cap pi h^2 (3R -
    // h) / 3), the cone frustum to radius 5, then the cylinder.
    let (_, _, pieces) = all.iter().find(|s| s.0 == "tapered ball").unwrap();
    let cap = PI * 0.64 * (6. - 0.8) / 3.;
    let frustum = PI * (FULL - 0.8) * (1.6 * 1.6 + 1.6 * 5. + 25.) / 3.;
    let exact = cap + frustum + PI * 25. * (8. - FULL);
    assert!((plunge_volume(pieces, 8.) / exact - 1.).abs() < 1e-6);
}
