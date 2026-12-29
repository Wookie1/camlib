//! Unions of facets the integer kernel gets wrong, made again and right.
use super::offset::check::cover;
use super::offset::check::tests::{Random, region};
use super::*;

const OPTIONS: ConstructionOptions = ConstructionOptions { tolerance_mm: 1e-5 };
const T: f64 = 1e-5;

fn seeded(case: usize, salt: u64) -> Random {
    let mut r = Random(0x9e37_79b9_7f4a_7c15u64.wrapping_mul(case as u64 * 8 + salt + 1) | 1);
    for _ in 0..8 {
        r.next();
    }
    r
}
fn small(r: &mut Random) -> f64 {
    10f64.powf(r.within(-7., 1.)) * if r.next() < 0.5 { 1. } else { -1. }
}
/// Facets as a mesh projects them: a jittered grid, whole or in a round, its
/// facets' corners off by the seam; upright facets as thin boxes.
fn facets(r: &mut Random, case: usize) -> (Vec<[Point; 3]>, f64) {
    let (nx, ny) = (1 + (r.next() * 14.) as usize, 1 + (r.next() * 14.) as usize);
    let pitch = 10f64.powf(r.within(-0.7, 0.8));
    let seam = [0., 0., 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 3e-3][case % 8];
    let jitter = if r.next() < 0.5 { 0. } else { 0.3 * pitch };
    let points: Vec<Vec<Point>> = (0..=nx)
        .map(|i| {
            (0..=ny)
                .map(|j| {
                    [
                        i as f64 * pitch + r.within(-1., 1.) * jitter,
                        j as f64 * pitch + r.within(-1., 1.) * jitter,
                    ]
                })
                .collect()
        })
        .collect();
    let (gone, turn) = (r.within(0., 0.5), r.within(0., 6.3));
    let turn = if r.next() < 0.3 { 0. } else { turn };
    let (sin, cos) = turn.sin_cos();
    let mut all = vec![];
    for i in 0..nx {
        for j in 0..ny {
            let q = [
                points[i][j],
                points[i + 1][j],
                points[i + 1][j + 1],
                points[i][j + 1],
            ];
            for t in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
                if r.next() < gone {
                    continue;
                }
                let t = t.map(|p| {
                    let p = [
                        p[0] + r.within(-1., 1.) * seam,
                        p[1] + r.within(-1., 1.) * seam,
                    ];
                    [cos * p[0] - sin * p[1], sin * p[0] + cos * p[1]]
                });
                all.push(t);
                // The same again from another height of the mesh.
                if r.next() < 0.1 {
                    let by = small(r) * 0.1;
                    all.push(t.map(|p| [p[0] + by, p[1]]));
                }
            }
        }
    }
    (all, seam)
}

/// How far `p` is inside the facet, or less than nothing outside.
fn inside(t: &[Point; 3], p: Point) -> f64 {
    let sides = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    let across = sides.map(|(a, b)| {
        let d = [b[0] - a[0], b[1] - a[1]];
        (d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])) / d[0].hypot(d[1])
    });
    let distance = sides
        .map(|(a, b)| crate::geometry::point_segment_distance_sq(p, a, b).sqrt())
        .into_iter()
        .fold(f64::INFINITY, f64::min);
    let within = across.iter().all(|&d| d > 0.) || across.iter().all(|&d| d < 0.);
    if within { distance } else { -distance }
}

#[test]
fn a_union_the_kernel_gets_wrong_is_made_again_and_right() {
    // Of 15700 unions of such facets some 70 came out of the kernel wrong, with
    // seams of 0.1 to 10 nm between them: with floor covered 0.37 mm deep that is
    // open, the outline 0.13 mm from any facet, a facet left out 0.017 mm deep.
    let mut wrong = 0;
    for case in [
        3883, 5402, 6091, 6898, 7490, 7954, 8464, 14514, 14922, 15595, 19746,
    ] {
        let mut r = seeded(case, 4);
        let (triangles, _) = facets(&mut r, case);
        let (triangles, regions): (Vec<_>, Vec<_>) = triangles
            .iter()
            .filter_map(|t| {
                let loops = [t.iter().map(|p| [p[0], p[1], 0.]).collect()];
                Some((*t, region(&loops).prepare_generated(OPTIONS).ok()?))
            })
            .unzip();
        let close = [0., 0.0009, 0.005][case / 8 % 3];

        // As the kernel alone makes it: half of the even ones was joined before.
        let kept = case % 2 == 0;
        let half = regions.len() / 2;
        let alone = |regions: &[PreparedRegion], close: f64| {
            let (of, _) = PreparedRegion::operand_paths(&regions[0], None, regions).unwrap();
            let (grid, origin) = (T / 128., regions[0].origin);
            let mut paths = PreparedRegion::united(&of, 1).unwrap();
            if close > 0. {
                close_protectively(&mut paths, grid, close, 8. * T);
            }
            let asked = cover::Asked {
                below: 0.,
                reach: if close > 0. {
                    1.5 * close + 80. * T
                } else {
                    0.
                },
                tolerance: T,
                slack: close / 2.,
            };
            let [loops, made] = [&of, &paths].map(|p| loops_of(p, grid, origin));
            cover::check(&loops, &made, &[], asked).is_ok()
        };
        wrong += usize::from(!alone(&regions, close) || kept && !alone(&regions[..half], 0.));

        let made = if kept {
            let first = PreparedRegion::union_linear_kept(None, &regions[..half]).unwrap();
            let first = first.unwrap();
            PreparedRegion::union_linear_filling_on(&first, &regions[half..], 0., close)
        } else {
            PreparedRegion::union_linear_filling(&regions, 0., close)
        };
        let union = match made {
            Ok((made, ..)) => made.region.prepare(OPTIONS).unwrap(),
            // Facets that touch, with nothing to close them by, are no region.
            Err(why) if close == 0. && !why.contains("not where") => continue,
            Err(why) => panic!("{case}: {why}"),
        };
        let mut points = Random(7);
        for _ in 0..3000 {
            let t = triangles[(points.next() * triangles.len() as f64) as usize];
            let (u, k) = (points.next(), (points.next() * 3.) as usize);
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let mut p = [0, 1].map(|n| a[n] + u * (b[n] - a[n]));
            for v in &mut p {
                *v += 10f64.powf(points.within(-6., 0.3)) * points.within(-1., 1.);
            }
            let deep = triangles.iter().map(|t| inside(t, p));
            let deep = deep.fold(f64::NEG_INFINITY, f64::max);
            let query = union.query(p).unwrap().signed_clearance_mm.unwrap();
            // Held where a facet is, and not where none is near.
            if deep > 10. * T {
                assert!(query > 0., "{case}: {p:?}, {deep} inside a facet");
            } else if deep < -(2. * close + 200. * T) {
                assert!(query < 0., "{case}: {p:?}, {deep} from any facet");
            }
        }
    }
    assert!(wrong > 4, "{wrong}");
}
