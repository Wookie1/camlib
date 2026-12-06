//! What of a part's boundary its kerf path reaches (#487).
//!
//! The beam center runs `offset` (half a kerf plus the boundary margin)
//! outside each loop of a part. Where the scrap side of the boundary is
//! narrower than the kerf (a notch or slot in an outline, an arm of a hole),
//! the offset path passes across its mouth and never enters it: the stretch
//! inside is left uncut. That is measured here independently of the offset
//! that made the path: every boundary point's distance to the path.
//!
//! An inside corner always keeps material: the kerf rounds it to its own
//! radius, the circle of radius `offset` tangent to both edges. That rounding
//! is the expected result of any kerf and is not refused. Corners whose
//! roundings overlap (several turns closer together than their roundings
//! reach: a curve drawn as short lines, or the two corners of a notch's
//! floor) round as one corner of their total turn; when that turn is half a
//! turn or more (the boundary goes into a feature and comes back out), or
//! the rounding does not fit on the edges beside the corner, no kerf circle
//! rounds it and the material left there is a feature the kerf cannot enter.
use crate::pocket::Stroke;
use crate::profiles::{stroke_length, stroke_nearest, stroke_point};
use std::collections::HashMap;
use std::f64::consts::PI;

/// The worst stretch of a boundary its kerf path leaves material on, beyond
/// the rounding of its inside corners.
pub(crate) struct Unreached {
    /// The boundary point with the most material left.
    pub at: [f64; 2],
    /// Material left there: its distance to the path less the offset.
    pub left_mm: f64,
    /// The stretch's length along the boundary (material left beyond the
    /// tolerance).
    pub length_mm: f64,
    /// The opening: the distance between the stretch's two ends.
    pub opening_mm: f64,
    /// At most this much material is left anywhere on the stretch (its
    /// largest sample plus half the sample spacing).
    pub left_bound_mm: f64,
    /// A box holding the whole stretch (its samples' box grown by half the
    /// sample spacing).
    pub min: [f64; 2],
    pub max: [f64; 2],
}

/// The path's strokes in a uniform grid (cell `size`), each in every cell
/// its box, grown by `reach`, overlaps.
struct Grid {
    size: f64,
    cells: HashMap<(i64, i64), Vec<usize>>,
}

fn bounds(s: &Stroke) -> ([f64; 2], [f64; 2]) {
    let mut min = [s.a[0].min(s.b[0]), s.a[1].min(s.b[1])];
    let mut max = [s.a[0].max(s.b[0]), s.a[1].max(s.b[1])];
    if let Some((c, sweep)) = s.arc {
        // The circle's axis extremes the arc passes through.
        let r = (s.a[0] - c[0]).hypot(s.a[1] - c[1]);
        let start = (s.a[1] - c[1]).atan2(s.a[0] - c[0]);
        for k in 0..4 {
            let angle = k as f64 * std::f64::consts::FRAC_PI_2;
            let turn = ((angle - start) * sweep.signum()).rem_euclid(std::f64::consts::TAU);
            if turn <= sweep.abs() {
                let p = [c[0] + r * angle.cos(), c[1] + r * angle.sin()];
                for i in 0..2 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
            }
        }
    }
    (min, max)
}

impl Grid {
    fn new(path: &[Stroke], reach: f64) -> Self {
        let size = reach.max(1e-3);
        let mut cells: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (k, s) in path.iter().enumerate() {
            let (min, max) = bounds(s);
            let lo = ((min[0] - reach) / size).floor() as i64;
            let hi = ((max[0] + reach) / size).floor() as i64;
            let lo_y = ((min[1] - reach) / size).floor() as i64;
            let hi_y = ((max[1] + reach) / size).floor() as i64;
            for i in lo..=hi {
                for j in lo_y..=hi_y {
                    cells.entry((i, j)).or_default().push(k);
                }
            }
        }
        Self { size, cells }
    }
    /// The distance from p to the nearest of the strokes filed in its cell:
    /// exact whenever some stroke is within `reach` of p.
    fn near(&self, path: &[Stroke], p: [f64; 2]) -> Option<f64> {
        let key = (
            (p[0] / self.size).floor() as i64,
            (p[1] / self.size).floor() as i64,
        );
        self.cells.get(&key).map(|ks| {
            ks.iter()
                .map(|&k| stroke_nearest(&path[k], p, 0.).0)
                .fold(f64::INFINITY, f64::min)
        })
    }
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// A turn of the boundary towards the scrap (an inside corner of the part
/// as the kerf sees it): a vertex, or an arc bending that way.
struct Turn {
    /// Boundary length at its start and end (equal for a vertex).
    from: f64,
    to: f64,
    /// The turn, in radians (positive).
    angle: f64,
    /// The strokes before and after it.
    before: usize,
    after: usize,
}

/// The stretches (boundary length from, to) that inside-corner rounding of
/// radius `r` leaves material on. `scrap`: +1 when the scrap is on the left
/// of the boundary's direction, -1 on the right.
fn rounded(strokes: &[Stroke], cum: &[f64], scrap: f64, r: f64) -> Vec<(f64, f64)> {
    let n = strokes.len();
    let total = cum[n];
    // Every vertex and arc in boundary order: a turn towards the scrap, a
    // turn away from it (None: it breaks a run), or straight.
    enum Item {
        Toward(Turn),
        Away,
    }
    let mut items: Vec<(Item, f64)> = vec![]; // (item, straight length after it)
    let mut leading = 0.;
    for i in 0..n {
        let before = (i + n - 1) % n;
        let (d0, d1) = (strokes[before].tangent(true), strokes[i].tangent(false));
        let angle = cross(d0, d1).atan2(dot(d0, d1));
        if angle * scrap > 1e-12 {
            items.push((
                Item::Toward(Turn {
                    from: cum[i],
                    to: cum[i],
                    angle: angle.abs(),
                    before,
                    after: i,
                }),
                0.,
            ));
        } else if angle * scrap < -1e-12 {
            items.push((Item::Away, 0.));
        }
        let length = cum[i + 1] - cum[i];
        match strokes[i].arc {
            // An arc the kerf circle fits in is followed, not rounded.
            Some((c, sweep))
                if sweep * scrap > 0.
                    && (strokes[i].a[0] - c[0]).hypot(strokes[i].a[1] - c[1]) < r =>
            {
                items.push((
                    Item::Toward(Turn {
                        from: cum[i],
                        to: cum[i + 1],
                        angle: sweep.abs(),
                        before,
                        after: (i + 1) % n,
                    }),
                    0.,
                ))
            }
            Some(_) => items.push((Item::Away, 0.)),
            None => match items.last_mut() {
                Some(last) => last.1 += length,
                None => leading += length,
            },
        }
    }
    // The straight length before the first item follows the last one.
    match items.last_mut() {
        Some(last) => last.1 += leading,
        None => return vec![],
    }
    // The rounding of a turn reaches r * tan(angle / 2) along its edges.
    let span = |angle: f64| {
        if angle < PI {
            r * (angle / 2.).tan()
        } else {
            f64::INFINITY
        }
    };
    // Runs of turns whose roundings overlap, starting after a break or a
    // gap they do not bridge (if none, the whole loop is one run).
    let m = items.len();
    let start = (0..m)
        .find(|&k| {
            let prev = &items[(k + m - 1) % m];
            match (&prev.0, &items[k].0) {
                (Item::Away, _) => true,
                (Item::Toward(a), Item::Toward(b)) => prev.1 >= span(a.angle) + span(b.angle),
                _ => false,
            }
        })
        .unwrap_or(0);
    let mut runs: Vec<Turn> = vec![];
    let mut open: Option<(Turn, f64)> = None; // the run and the gap after it
    for k in 0..m {
        let (item, gap) = &items[(start + k) % m];
        match item {
            Item::Away => {
                if let Some((run, _)) = open.take() {
                    runs.push(run);
                }
            }
            Item::Toward(t) => {
                open = Some(match open.take() {
                    Some((mut run, before)) if before < span(run.angle) + span(t.angle) => {
                        run.to = t.to;
                        run.angle += t.angle;
                        run.after = t.after;
                        (run, *gap)
                    }
                    other => {
                        if let Some((run, _)) = other {
                            runs.push(run);
                        }
                        (
                            Turn {
                                from: t.from,
                                to: t.to,
                                angle: t.angle,
                                before: t.before,
                                after: t.after,
                            },
                            *gap,
                        )
                    }
                });
            }
        }
    }
    if let Some((run, _)) = open {
        runs.push(run);
    }
    // Each run rounds as one corner when a circle of radius r touches the
    // edges before and after it within their lengths.
    let mut out = vec![];
    for run in runs {
        if run.angle >= PI - 1e-9 {
            continue;
        }
        let (into, out_of) = (&strokes[run.before], &strokes[run.after]);
        let p1 = stroke_point(into, 1.);
        let p2 = stroke_point(out_of, 0.);
        let (d1, d2) = (into.tangent(true), out_of.tangent(false));
        let n1 = [-d1[1] * scrap, d1[0] * scrap];
        let n2 = [-d2[1] * scrap, d2[0] * scrap];
        let det = cross(n1, n2);
        if det.abs() < 1e-12 {
            continue;
        }
        // n1 . c = r + n1 . p1 and n2 . c = r + n2 . p2.
        let (b1, b2) = (r + dot(n1, p1), r + dot(n2, p2));
        let c = [
            (b1 * n2[1] - b2 * n1[1]) / det,
            (n1[0] * b2 - n2[0] * b1) / det,
        ];
        let t1 = dot([c[0] - p1[0], c[1] - p1[1]], d1);
        let t2 = dot([c[0] - p2[0], c[1] - p2[1]], d2);
        let (l1, l2) = (stroke_length(into), stroke_length(out_of));
        if t1 > 1e-9 || -t1 > l1 || t2 < -1e-9 || t2 > l2 {
            continue;
        }
        let (from, to) = (run.from + t1, run.to + t2);
        out.push((from.rem_euclid(total), to.rem_euclid(total)));
    }
    out
}

/// The boundary stretch its kerf path leaves material on (more than
/// `tolerance`, outside the rounding of its inside corners), when there is
/// one: the worst of `unreached_all`.
pub(crate) fn unreached(
    boundary: &[Stroke],
    hole: bool,
    path: &[Stroke],
    offset: f64,
    tolerance: f64,
    step: f64,
) -> Option<Unreached> {
    unreached_all(boundary, hole, path, offset, tolerance, step)
        .into_iter()
        .next()
}

/// Every boundary stretch its path leaves material on (more than
/// `tolerance`, outside the rounding of its inside corners), the worst
/// first, each once. Sampled at most `step` apart and at every vertex; the
/// path runs `offset` from the boundary. `hole`: the scrap is inside the
/// boundary.
///
/// What sampling can miss is bounded: the material left (a distance less a
/// constant) changes by at most the arc length moved along the boundary, so
/// a stretch whose samples all show `tolerance` or less leaves at most
/// `tolerance + step / 2`, and a found stretch's material left is at most
/// its largest sample plus `step / 2` (`left_bound_mm`).
pub(crate) fn unreached_all(
    boundary: &[Stroke],
    hole: bool,
    path: &[Stroke],
    offset: f64,
    tolerance: f64,
    step: f64,
) -> Vec<Unreached> {
    let reach = offset + tolerance;
    let grid = Grid::new(path, reach);
    // Exact against every stroke: for the few points none is within reach of.
    let exact = |p: [f64; 2]| {
        path.iter()
            .map(|s| stroke_nearest(s, p, 0.).0)
            .fold(f64::INFINITY, f64::min)
            - offset
    };
    let mut cum = vec![0.];
    let mut area = 0.;
    for s in boundary {
        cum.push(cum.last().unwrap() + stroke_length(s));
        let mid = stroke_point(s, 0.5);
        area += cross(s.a, mid) + cross(mid, s.b);
    }
    let total = *cum.last().unwrap();
    // (point, boundary length there, material left).
    let mut samples: Vec<([f64; 2], f64, f64)> = vec![];
    for (i, s) in boundary.iter().enumerate() {
        let n = (stroke_length(s) / step).ceil().max(1.) as usize;
        for k in 0..n {
            let t = k as f64 / n as f64;
            let p = stroke_point(s, t);
            let left = match grid.near(path, p) {
                Some(d) if d <= reach => d - offset,
                _ => exact(p),
            };
            samples.push((p, cum[i] + t * (cum[i + 1] - cum[i]), left));
        }
    }
    if samples.iter().all(|s| s.2 <= tolerance) {
        return vec![];
    }
    // The part is inside an outline and outside a hole: the scrap is on the
    // left of a counter-clockwise hole and of a clockwise outline.
    let scrap = if (area > 0.) == hole { 1. } else { -1. };
    let corners = rounded(boundary, &cum, scrap, offset);
    let excused = |s: f64| {
        corners.iter().any(|&(from, to)| {
            if from <= to {
                from - 1e-9 <= s && s <= to + 1e-9
            } else {
                s >= from - 1e-9 || s <= to + 1e-9
            }
        })
    };
    let bad = |k: usize| samples[k].2 > tolerance && !excused(samples[k].1);
    let n = samples.len();
    // The worst first; of equal ones the last along the boundary.
    let mut order: Vec<usize> = (0..n).filter(|&k| bad(k)).collect();
    order.sort_by(|&a, &b| samples[b].2.total_cmp(&samples[a].2).then(b.cmp(&a)));
    let mut covered = vec![false; n];
    let mut out = vec![];
    for worst in order {
        if covered[worst] {
            continue;
        }
        // The stretch round the worst point: material left beyond the
        // tolerance, to the nearest reached sample either side.
        let mut back = worst;
        let mut steps = 0;
        while samples[(back + n - 1) % n].2 > tolerance && steps < n {
            back = (back + n - 1) % n;
            steps += 1;
        }
        let mut ahead = worst;
        while samples[(ahead + 1) % n].2 > tolerance && steps < n {
            ahead = (ahead + 1) % n;
            steps += 1;
        }
        let (before, after) = ((back + n - 1) % n, (ahead + 1) % n);
        // The boundary between the two reached samples, its box and the
        // most material left on it.
        let mut min = samples[before].0;
        let mut max = min;
        let mut most = f64::NEG_INFINITY;
        // The whole boundary when no sample of it is reached.
        let whole = steps >= n;
        let walk: Vec<usize> = if whole {
            (0..n).collect()
        } else {
            let span = (after + n - before) % n;
            (0..=span).map(|i| (before + i) % n).collect()
        };
        for &k in &walk {
            if whole || (k != before && k != after) {
                covered[k] = true;
                most = most.max(samples[k].2);
            }
            for i in 0..2 {
                min[i] = min[i].min(samples[k].0[i]);
                max[i] = max[i].max(samples[k].0[i]);
            }
        }
        let length = (samples[after].1 - samples[before].1).rem_euclid(total);
        let (a, b) = (samples[before].0, samples[after].0);
        out.push(Unreached {
            at: samples[worst].0,
            left_mm: samples[worst].2,
            length_mm: length,
            opening_mm: (b[0] - a[0]).hypot(b[1] - a[1]),
            left_bound_mm: most + step / 2.,
            min: [min[0] - step / 2., min[1] - step / 2.],
            max: [max[0] + step / 2., max[1] + step / 2.],
        });
    }
    out
}

/// Bounds on the material a path leaves (`Left`).
pub(crate) struct Left {
    /// Its plan area in mm²: at least, at most.
    pub area_mm2: [f64; 2],
    /// How wide it is: twice the largest distance from the part of a point
    /// of it, at least, at most (0, 0 when none is certain).
    pub width_mm: [f64; 2],
}

/// Bounds on the area and width of the material a path
/// leaves within the box `min..max`: the points outside the part, no more
/// than `offset` from it, and more than `offset` from the path (the region
/// of a closed path's radius-`offset` closing of the part that it does not
/// reach). `clearance(p)`: the part's signed clearance at p (positive inside
/// the part) and its uncertainty, None when it cannot be told.
///
/// Counted on a grid of square cells (at most `cells` of them, none smaller
/// than `smallest`). Each test is held with the cell's half diagonal as
/// margin (distances change by at most the distance moved), so a cell
/// counted certain lies wholly in that material and the material lies
/// wholly in the cells counted certain or possible. `near`: when given,
/// only the material within `offset` of that boundary is counted.
#[allow(clippy::too_many_arguments)]
pub(crate) fn left_area(
    path: &[Stroke],
    offset: f64,
    min: [f64; 2],
    max: [f64; 2],
    cells: usize,
    smallest: f64,
    near: Option<&[Stroke]>,
    clearance: impl Fn([f64; 2]) -> Option<(f64, f64)>,
) -> Left {
    let (w, h) = ((max[0] - min[0]).max(0.), (max[1] - min[1]).max(0.));
    let cell = (w * h / cells.max(1) as f64).sqrt().max(smallest);
    let (nx, ny) = (
        (w / cell).ceil().max(1.) as usize,
        (h / cell).ceil().max(1.) as usize,
    );
    let half = cell * std::f64::consts::FRAC_1_SQRT_2;
    let reach = offset + half;
    let grid = Grid::new(path, reach);
    let own = near.map(|b| (b, Grid::new(b, reach)));
    let (mut certain, mut possible) = (0usize, 0usize);
    // The largest distance from the part: of a certain cell's centre less
    // the half diagonal (every point of it is that far at least), and of
    // any counted cell's centre plus the half diagonal plus the
    // clearance's uncertainty (no point of the material is farther).
    let (mut widest_low, mut widest_high) = (0f64, 0f64);
    for i in 0..nx {
        for j in 0..ny {
            let q = [
                min[0] + (i as f64 + 0.5) * cell,
                min[1] + (j as f64 + 0.5) * cell,
            ];
            // Beyond `reach` (no stroke filed in the cell is within it):
            // further than that from every stroke.
            let d = match grid.near(path, q) {
                Some(d) if d <= reach => d,
                _ => f64::INFINITY,
            };
            if d < offset - half {
                continue;
            }
            let Some((signed, uncertainty)) = clearance(q) else {
                // Untold: within the box, at most this far from the part.
                possible += 1;
                widest_high = widest_high.max(offset);
                continue;
            };
            let m = half + uncertainty;
            if signed > m || -signed > offset + m {
                continue;
            }
            // Only the material within `offset` of the boundary `near`
            // (one loop of the part) when given: what that loop leaves.
            let e = match &own {
                None => -signed,
                Some((b, g)) => match g.near(b, q) {
                    Some(e) if e <= reach => e,
                    // Exact against every stroke when none filed is near.
                    _ => b
                        .iter()
                        .map(|s| stroke_nearest(s, q, 0.).0)
                        .fold(f64::INFINITY, f64::min),
                },
            };
            if e > offset + m {
                continue;
            }
            widest_high = widest_high.max((-signed + m).min(offset));
            if d > offset + half && signed < -m && -signed <= offset - m && e <= offset - m {
                certain += 1;
                widest_low = widest_low.max(-signed - m);
            } else {
                possible += 1;
            }
        }
    }
    let a = cell * cell;
    Left {
        area_mm2: [certain as f64 * a, (certain + possible) as f64 * a],
        width_mm: [2. * widest_low.max(0.), 2. * widest_high],
    }
}
