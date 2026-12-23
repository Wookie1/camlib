//! `contact_near` and `segment_clear_over` against the queries they stand for:
//! the same tree walked with no facet to look near, no plane and no box of a
//! facet's own (#39). The walks below are the ones the engine had before; they
//! are kept here, and only here, as the definition of the answer, bit for bit.
use super::*;

/// The contact, with nothing left out but whole nodes.
pub(super) fn plain_contact(s: &PreparedSurface, xy: [f64; 2], radius: f64) -> Contact {
    let mut result = Contact {
        center_z: s.floor + radius,
        support: Support::Base,
        facet: NO_FACET,
    };
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        let n = &s.nodes[i];
        let d2 = (0..2)
            .map(|k| (n.min[k] - xy[k]).max(0.).max(xy[k] - n.max[k]).powi(2))
            .sum::<f64>();
        let upper = n.max[2] + (radius * radius - d2).max(0.).sqrt();
        let rounding =
            512. * f64::EPSILON * (1. + radius + n.max[2].abs() + xy[0].abs() + xy[1].abs());
        if d2 > radius * radius || upper + rounding < result.center_z {
            continue;
        }
        if n.contact_plane
            .as_ref()
            .is_some_and(|plane| plane.separates([[xy[0], xy[1], result.center_z]; 3], radius))
        {
            continue;
        }
        if let Some([left, right]) = n.children {
            let bound = |index: usize| {
                let child = &s.nodes[index];
                let d2: f64 = (0..2)
                    .map(|k| {
                        (child.min[k] - xy[k])
                            .max(0.)
                            .max(xy[k] - child.max[k])
                            .powi(2)
                    })
                    .sum();
                if d2 > radius * radius {
                    f64::NEG_INFINITY
                } else {
                    child.max[2] + (radius * radius - d2).max(0.).sqrt()
                }
            };
            if bound(left) > bound(right) {
                stack.extend([right, left]);
            } else {
                stack.extend([left, right]);
            }
            continue;
        }
        for ti in n.range.clone() {
            s.triangles[ti].raise_contact(ti, xy, radius, &mut result);
        }
    }
    result
}

/// The clearance, every facet in reach measured.
pub(super) fn plain_clear(s: &PreparedSurface, a: Vec3, b: Vec3, radius: f64) -> bool {
    if a[2].min(b[2]) < s.floor + radius {
        return false;
    }
    let low: Vec3 = std::array::from_fn(|i| a[i].min(b[i]));
    let high: Vec3 = std::array::from_fn(|i| a[i].max(b[i]));
    let middle = mul(add(a, b), 0.5);
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        let n = &s.nodes[i];
        if segment_box_separates(low, high, n.min, n.max, s.floor, radius) {
            continue;
        }
        if n.contact_plane
            .as_ref()
            .is_some_and(|plane| plane.separates([a, b, middle], radius))
        {
            continue;
        }
        if let Some(children) = n.children {
            stack.extend(children);
            continue;
        }
        for ti in n.range.clone() {
            let source = &s.triangles[ti];
            if segment_box_separates(low, high, source.min, source.max, s.floor, radius)
                || source.separates_triangle([a, b, middle], radius, s.floor)
            {
                continue;
            }
            if a[2] >= s.floor && source.height_at(a).is_some_and(|z| a[2] <= z) {
                return false;
            }
            let t = source.p;
            if segment_triangle_sq(a, b, t) < radius * radius {
                return false;
            }
            for k in 0..3 {
                let (c, d) = (t[k], t[(k + 1) % 3]);
                let (cf, df) = ([c[0], c[1], s.floor], [d[0], d[1], s.floor]);
                for side in [[c, d, df], [c, df, cf]] {
                    let n = cross(sub(side[1], side[0]), sub(side[2], side[0]));
                    if dot(n, n) > 1e-30 && segment_triangle_sq(a, b, side) < radius * radius {
                        return false;
                    }
                }
            }
        }
    }
    true
}

impl PreparedSurface {
    /// From here on answer `contact` and `segment_clear` by the walks above:
    /// what a plan made of them is, is what the plan must be.
    pub(crate) fn answer_plainly(&self) {
        self.plain.store(true, std::sync::atomic::Ordering::Relaxed);
    }
}

struct Random(u64);
impl Random {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, low: f64, high: f64) -> f64 {
        low + self.unit() * (high - low)
    }
    fn below(&mut self, n: usize) -> usize {
        ((self.unit() * n as f64) as usize).min(n - 1)
    }
}

/// Facets over x and y from 0 to 20, all above z = 1.
fn facets(kind: usize, r: &mut Random) -> Vec<[Vec3; 3]> {
    let mut out: Vec<[Vec3; 3]> = vec![];
    let mut quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| out.extend([[a, b, c], [a, c, d]]);
    match kind {
        // A smooth surface of small facets, hollow and round.
        0 => {
            let n = 24;
            let at = |i: usize, j: usize| {
                let (x, y) = (20. * i as f64 / n as f64, 20. * j as f64 / n as f64);
                let (sx, _) = metallic::sincos(x / 3.);
                let (_, cy) = metallic::sincos(y / 4.);
                [x, y, 5. + 2. * sx * cy]
            };
            for j in 0..n {
                for i in 0..n {
                    quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                }
            }
        }
        // Steps with vertical walls, level faces whose corners are a rounding
        // apart, and walls a rounding out of plumb.
        1 => {
            for i in 0..5 {
                let (x, z) = (4. * i as f64, 2. + [0., 3., 1., 3., 2.][i]);
                let up = z + 2e-15;
                quad([x, 0., z], [x + 4., 0., up], [x + 4., 20., z], [x, 20., up]);
                let next = 2. + [0., 3., 1., 3., 2.][(i + 1) % 5];
                if i < 4 {
                    let lean = x + 4. + 4e-15 * (i % 2) as f64;
                    quad(
                        [x + 4., 0., z],
                        [x + 4., 20., z],
                        [lean, 20., next],
                        [lean, 0., next],
                    );
                }
            }
        }
        // A roof of a few large facets, sharing edges and corners.
        2 => {
            quad([0., 0., 4.], [10., 0., 8.], [10., 20., 8.], [0., 20., 4.]);
            quad([10., 0., 8.], [20., 0., 4.], [20., 20., 4.], [10., 20., 8.]);
            quad([0., 0., 1.], [0., 20., 1.], [0., 20., 4.], [0., 0., 4.]);
            quad([20., 0., 1.], [20., 20., 1.], [20., 20., 4.], [20., 0., 4.]);
        }
        // Loose facets of every shape: large, small, steep, and needles far
        // thinner than `bearing::SLENDER` allows.
        _ => {
            for i in 0..60 {
                let size = [0.05, 1., 8.][i % 3];
                let c = [r.within(1., 19.), r.within(1., 19.), r.within(3., 7.)];
                let mut near = || {
                    let mut p = c;
                    for (k, x) in p.iter_mut().enumerate() {
                        let high = if k == 2 { 8. } else { 20. };
                        *x = (*x + r.within(-size, size)).clamp(if k == 2 { 1. } else { 0. }, high);
                    }
                    p
                };
                let (a, b, mut d) = (near(), near(), near());
                if i % 7 == 0 {
                    // The third corner a hair off the middle of the first side.
                    d = mul(add(a, b), 0.5);
                    d[2] = (d[2] + 1e-6).min(8.);
                }
                let area = cross(sub(b, a), sub(d, a));
                if dot(area, area).sqrt() > 1e-9 {
                    out.push([a, b, d]);
                }
            }
        }
    }
    out
}
fn prepare(triangles: Vec<[Vec3; 3]>, floor: f64) -> PreparedSurface {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: triangles.into(),
        surface_error_mm: 0.,
        source: serde_json::Value::Null,
    }
    .prepare(floor, 1e-5, &crate::stock::NEVER)
    .unwrap()
}
fn same(a: &Contact, b: &Contact) -> bool {
    let bits = |p: Vec3| p.map(f64::to_bits);
    a.center_z.to_bits() == b.center_z.to_bits()
        && a.facet == b.facet
        && match (a.support, b.support) {
            (Support::Base, Support::Base) => true,
            (Support::Point(p), Support::Point(q)) => bits(p) == bits(q),
            (Support::Face { index, point }, Support::Face { index: i, point: q }) => {
                index == i && bits(point) == bits(q)
            }
            _ => false,
        }
}

#[test]
fn a_contact_looked_for_near_any_facet_is_the_contact_bit_for_bit() {
    let never = || false;
    let mut r = Random(0x9e37_79b9_7f4a_7c15);
    let (mut alone, mut told) = (0, 0);
    for kind in 0..6 {
        let triangles = facets(kind.min(3), &mut r);
        for floor in [0., 1.] {
            let s = prepare(triangles.clone(), floor);
            for _ in 0..400 {
                let radius = [0.3, 1., 2.005, 6.][r.below(4)];
                // On and beside the part, and exactly over its own corners.
                let mut xy = [r.within(-7., 27.), r.within(-7., 27.)];
                if r.below(4) == 0 {
                    let corner = triangles[r.below(triangles.len())][r.below(3)];
                    xy = [corner[0], corner[1]];
                }
                let expected = plain_contact(&s, xy, radius);
                let last = expected.facet().unwrap_or(0);
                let mut looked = [0; 3];
                let hints = [None, Some(last), Some(r.below(s.prism_count()))];
                for (near, looked) in hints.into_iter().zip(&mut looked) {
                    let mut work = SurfaceWork::default();
                    let found = s.contact_near(xy, radius, near, &mut work, &never).unwrap();
                    *looked = work.contact_tests;
                    assert!(
                        same(&found, &expected),
                        "kind {kind} at {xy:?} radius {radius} near {near:?}: {} for {}",
                        found.center_z,
                        expected.center_z
                    );
                }
                // Told of the facet it rests on, the search leaves out all it
                // would have left out, and looks at that facet once more.
                assert!(looked[1] <= looked[0] + 1, "{looked:?}");
                if kind == 0 && radius == 6. {
                    alone += looked[0];
                    told += looked[1];
                }
            }
        }
    }
    assert!(told < alone, "{told} facets looked at, {alone} without");
}

#[test]
fn a_clearance_told_of_any_bearing_is_the_clearance() {
    let never = || false;
    let mut r = Random(0xd1b5_4a32_d192_ed03);
    let (mut clear, mut blocked) = (0, 0);
    for kind in 0..6 {
        let triangles = facets(kind.min(3), &mut r);
        for floor in [0., 1.] {
            let (told, bare) = (
                prepare(triangles.clone(), floor),
                prepare(triangles.clone(), floor),
            );
            told.prepare_bearings(&never).unwrap();
            for _ in 0..400 {
                let radius = [0.3, 1., 2.][r.below(3)];
                // A pass's chord: its ends at rest on the part grown by a
                // margin, or a little off that either way, down to a step
                // whose answer turns on the margin alone.
                let grown = radius + [0.005, 0.0002, 1e-7][r.below(3)];
                let a = [r.within(-2., 22.), r.within(-2., 22.)];
                let length = [0.01, 0.2, 3.][r.below(3)];
                let b = [
                    a[0] + r.within(-length, length),
                    a[1] + r.within(-length, length),
                ];
                let off = [0., 0., 0.003, -0.003][r.below(4)];
                let ends = [a, b].map(|p| {
                    let z = plain_contact(&bare, p, grown).center_z + off;
                    [p[0], p[1], z]
                });
                let expected = plain_clear(&bare, ends[0], ends[1], radius);
                if expected {
                    clear += 1
                } else {
                    blocked += 1
                }
                let middle = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
                let own = plain_contact(&bare, middle, grown).bearing(middle);
                // A bearing from anywhere else is only a worse direction.
                let far = [r.within(0., 20.), r.within(0., 20.)];
                let other = plain_contact(&bare, far, radius).bearing(far);
                for (s, bearing) in [(&bare, None), (&told, None), (&told, own), (&told, other)] {
                    let mut work = SurfaceWork::default();
                    let found = s
                        .segment_clear_over(ends[0], ends[1], radius, bearing, &mut work, &never)
                        .unwrap();
                    assert_eq!(
                        found,
                        expected,
                        "kind {kind} {ends:?} radius {radius} bearing {}",
                        bearing.is_some()
                    );
                }
            }
        }
    }
    // Both answers were asked for many times.
    assert!(
        clear > 500 && blocked > 500,
        "{clear} clear, {blocked} blocked"
    );
}

#[test]
fn on_a_convex_part_the_bearing_leaves_no_facet_to_measure() {
    let never = || false;
    // A dome of radius 30 about (10, 10, -22): convex, 2,048 facets 0.625 mm
    // wide, so the slope turns by 0.625 / 30 = 0.021 from one to the next. A
    // ball of radius 2.005 is moved 0.2 mm, at rest at both ends: over 0.1 mm
    // either way it falls at most 0.1 x 0.021 = 0.0021 mm below the plane it
    // rests on in the middle, and a ball of radius 2.0002 there keeps
    // 0.0048 - 0.0021 mm clear of that plane, which has the whole dome behind
    // it.
    let n = 32;
    let at = |i: usize, j: usize| {
        let (x, y) = (20. * i as f64 / n as f64, 20. * j as f64 / n as f64);
        let d2 = (x - 10.).powi(2) + (y - 10.).powi(2);
        [x, y, (900. - d2).sqrt() - 22.]
    };
    let mut triangles = vec![];
    for j in 0..n {
        for i in 0..n {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    let (told, bare) = (prepare(triangles.clone(), 0.), prepare(triangles, 0.));
    told.prepare_bearings(&never).unwrap();
    let [a, b] = [9.9, 10.1].map(|x| [x, 7.1, plain_contact(&told, [x, 7.1], 2.005).center_z]);
    let bearing = plain_contact(&told, [10., 7.1], 2.005).bearing([10., 7.1]);
    let query = SegmentQuery::new(a, b, 2.0002, told.bearings.get(), bearing);
    for (i, t) in told.triangles.iter().enumerate() {
        assert!(
            query.leaves_facet_behind(i, t),
            "facet {i} {:?} would be measured",
            t.p
        );
    }
    let mut counted = [SurfaceWork::default(); 2];
    let [with, without] = &mut counted;
    for (s, bearing, work) in [(&told, bearing, with), (&bare, None, without)] {
        assert!(
            s.segment_clear_over(a, b, 2.0002, bearing, work, &never)
                .unwrap()
        );
    }
    let [with, without] = counted;
    assert!(
        with.nodes <= without.nodes && with.distance_tests < without.distance_tests,
        "{with:?} {without:?}"
    );
}

#[test]
fn needles_and_leaning_walls_are_measured_and_everything_else_is_not() {
    let s = prepare(
        vec![
            // An ordinary facet; a needle 1e-6 wide; a facet with a side
            // 4e-15 wide in plan, whose wall is a needle.
            [[0., 0., 5.], [4., 0., 5.], [0., 4., 6.]],
            [[0., 8., 5.], [4., 8., 5.], [2., 8., 5.000_001]],
            [[9., 0., 5.], [9.000_000_000_000_004, 0., 7.], [9., 4., 5.]],
        ],
        0.,
    );
    s.prepare_bearings(&crate::stock::NEVER).unwrap();
    let facets = s.bearings.get().unwrap();
    let mut finite: Vec<(f64, bool)> = s
        .triangles
        .iter()
        .enumerate()
        .map(|(i, t)| (t.p[0][0] + t.p[0][1], facets.measured(i)))
        .collect();
    finite.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(finite, [(0., false), (8., true), (9., true)]);
    assert!(s.prepare_bearings(&|| true).is_ok(), "already prepared");
    let again = prepare(vec![[[0., 0., 5.], [4., 0., 5.], [0., 4., 6.]]], 0.);
    assert!(again.prepare_bearings(&|| true).is_err());
}
