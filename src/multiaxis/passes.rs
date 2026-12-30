//! The paths the contact point follows over the part (`docs/multi-axis.md`
//! 8.8), as polylines on the surface: parallel rows, passes a constant
//! distance apart along the surface, passes between two guide curves, and
//! curves given by the caller (flow lines of a face, an edge).
//!
//! The three-axis finishing passes are laid out seen from above, which a
//! tool that tilts is not limited to. Rows here are the surface's own
//! intersections with parallel planes of any direction, morph passes are
//! stepped along the surface itself, and the constant-stepover passes are
//! `finishing`'s exact geodesic ones, laid out from a stated side.
use super::{
    OPPOSITE, along,
    contact::{Contact, DriveSurface},
    cross, distance, dot, lerp, norm, square_to, sub, tangent, unit,
};
use crate::{finishing::GeodesicSeed, motion::Vec3, stock::CancelSignal, surface::SurfaceMesh};
use serde::{Deserialize, Serialize};
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

/// Where constant-stepover passes start.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ContactSeed {
    /// The surface's own edge: passes work inward.
    Boundary,
    /// A point of the surface: rings round it.
    Point { point_mm: Vec3 },
    /// A curve on the surface, itself the first pass.
    Curve { points_mm: Vec<Vec3> },
}

/// One curve for the contact point to follow.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContactCurve {
    /// Points on the surface, in order. A curve whose last point is its
    /// first is closed.
    pub points_mm: Vec<Vec3>,
    /// The normal to cut with at each point, where it is not the surface's:
    /// on a sharp edge, the direction between the two faces.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normals: Option<Vec<Vec3>>,
}

fn up() -> Vec3 {
    [0., 0., 1.]
}
fn is_up(v: &Vec3) -> bool {
    *v == up()
}

/// How the contact point covers the surface.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ContactPattern {
    /// Rows cut by planes square to `across`, stepped in its direction.
    Parallel { across: Vec3 },
    /// Passes a constant distance apart along the surface. `view` is a
    /// direction every face of the surface faces (setup +Z by default).
    Geodesic {
        seed: ContactSeed,
        #[serde(default = "up", skip_serializing_if = "is_up")]
        view: Vec3,
    },
    /// Passes from one guide curve on the surface to another, evenly spaced
    /// along it.
    Morph {
        from_mm: Vec<Vec3>,
        to_mm: Vec<Vec3>,
    },
    /// The given curves, in the order given (flow lines, edges).
    Curves { curves: Vec<ContactCurve> },
}
impl ContactPattern {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Parallel { .. } => "parallel",
            Self::Geodesic { .. } => "geodesic",
            Self::Morph { .. } => "morph",
            Self::Curves { .. } => "curves",
        }
    }
    /// Whether the pattern takes a distance between passes.
    pub fn steps_over(&self) -> bool {
        !matches!(self, Self::Curves { .. })
    }
    pub(crate) fn validate(&self) -> Result<(), String> {
        let finite = |p: &Vec3| p.iter().all(|v| v.is_finite() && v.abs() <= 1e6);
        let is_unit = |v: &Vec3| finite(v) && (norm(*v) - 1.).abs() <= 1e-6;
        let line = |points: &[Vec3], what: &str| {
            if points.len() < 2 || !points.iter().all(finite) {
                return Err(format!("{what} needs at least two finite points"));
            }
            Ok(())
        };
        match self {
            Self::Parallel { across } => {
                if !is_unit(across) {
                    return Err(
                        "across, the direction the rows step in, must be a unit vector".into(),
                    );
                }
            }
            Self::Geodesic { seed, view } => {
                if !is_unit(view) {
                    return Err(
                        "view, the direction the surface faces, must be a unit vector".into(),
                    );
                }
                match seed {
                    ContactSeed::Boundary => {}
                    ContactSeed::Point { point_mm } => {
                        if !finite(point_mm) {
                            return Err("the seed point must be finite".into());
                        }
                    }
                    ContactSeed::Curve { points_mm } => line(points_mm, "the seed curve")?,
                }
            }
            Self::Morph { from_mm, to_mm } => {
                line(from_mm, "the first guide curve")?;
                line(to_mm, "the second guide curve")?;
            }
            Self::Curves { curves } => {
                if curves.is_empty() {
                    return Err("at least one curve is needed".into());
                }
                for (i, c) in curves.iter().enumerate() {
                    line(&c.points_mm, &format!("curve {i}"))?;
                    if let Some(n) = &c.normals
                        && (n.len() != c.points_mm.len() || !n.iter().all(is_unit))
                    {
                        return Err(format!(
                            "curve {i}: normals are one unit vector for each of its points"
                        ));
                    }
                }
            }
        }
        Ok(())
    }
}

/// One pass of the contact point, on the surface.
#[derive(Clone, Debug)]
pub(crate) struct Stroke {
    /// Which row, ring or guide step it belongs to.
    pub level: usize,
    /// A closed pass repeats its first point at the end.
    pub points: Vec<Vec3>,
    /// The way the face it runs on faces at each point, where the path lies
    /// on an edge between two faces.
    pub faces: Option<Vec<Vec3>>,
    /// The normals to cut with, where the caller gave them.
    pub normals: Option<Vec<Vec3>>,
    /// Its direction is already the one to cut in (a row's is climb).
    pub directed: bool,
}
impl Stroke {
    pub fn closed(&self) -> bool {
        self.points.len() > 3 && self.points.first() == self.points.last()
    }
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| distance(w[0], w[1])).sum()
    }
    fn reverse(&mut self) {
        self.points.reverse();
        for v in [&mut self.faces, &mut self.normals].into_iter().flatten() {
            v.reverse();
        }
    }
    /// A closed pass started at its point `at`.
    fn start_at(&mut self, at: usize) {
        let turn = |v: &mut Vec<Vec3>| {
            v.pop();
            v.rotate_left(at);
            let first = v[0];
            v.push(first);
        };
        turn(&mut self.points);
        for v in [&mut self.faces, &mut self.normals].into_iter().flatten() {
            turn(v);
        }
    }
}

/// The distance wanted between passes at a facet, for a pass going one way
/// or (None) any way.
pub(crate) type Step<'a> = &'a dyn Fn(usize, Option<Vec3>) -> Result<f64, String>;

/// Every pass of the pattern on the surface, by level.
pub(crate) fn strokes(
    surface: &DriveSurface,
    mesh: &SurfaceMesh,
    pattern: &ContactPattern,
    step: Step,
    sample_mm: f64,
    path_error_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Stroke>, String> {
    let even = || -> Result<f64, String> {
        let mut least = f64::INFINITY;
        for f in 0..surface.facet_count() {
            if f % 1024 == 0 && cancel.is_cancelled() {
                return Err("multi-axis planning cancelled".into());
            }
            least = least.min(step(f, None)?);
        }
        Ok(least)
    };
    let mut found = match pattern {
        ContactPattern::Parallel { across } => rows(surface, *across, step, cancel)?,
        ContactPattern::Geodesic { seed, view } => {
            geodesic(surface, mesh, seed, *view, even()?, path_error_mm, cancel)?
        }
        ContactPattern::Morph { from_mm, to_mm } => {
            morph(surface, from_mm, to_mm, even()?, sample_mm, cancel)?
        }
        ContactPattern::Curves { curves } => given(surface, curves, path_error_mm)?,
    };
    // Shorter than any move that could be made of it.
    found.retain(|s| s.length() > 1e-6);
    if found.is_empty() {
        return Err("the pattern has no pass on the surface".into());
    }
    Ok(found)
}

/// A surface nearer than this (sine) to square with the rows' step
/// direction is a wall no row runs along: the planes hardly cut it.
const WALL: f64 = 1. / 256.;

/// Rows square to `m`. The distance along the surface between the planes `c`
/// and `c'` is the integral of `1 / sin` over them, `sin` that of the angle
/// between the surface's normal and `m`; measured in the wanted step it is
/// divided into equal parts, half a part left at either end.
fn rows(
    surface: &DriveSurface,
    m: Vec3,
    step: Step,
    cancel: &impl CancelSignal,
) -> Result<Vec<Stroke>, String> {
    let m = unit(m).ok_or("the direction the rows step in must be a unit vector")?;
    let at: Vec<f64> = surface.vertices().iter().map(|v| dot(*v, m)).collect();
    let mut spans = Vec::with_capacity(surface.facet_count());
    let mut walls = vec![];
    let mut least = f64::INFINITY;
    for f in 0..surface.facet_count() {
        if f % 1024 == 0 && cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let x = surface.facet(f).map(|id| at[id as usize]);
        let run = cross(surface.facet_normal(f), m);
        let sine = norm(run);
        let wanted = step(f, unit(run))?;
        least = least.min(wanted);
        if sine < WALL {
            walls.push(f);
        }
        spans.push((
            x[0].min(x[1]).min(x[2]),
            x[0].max(x[1]).max(x[2]),
            1. / (sine.max(WALL) * wanted),
        ));
    }
    refuse_walls(surface, &walls, m, 2. * least)?;
    // The densest facet over each stretch between two facet ends.
    let mut ends: Vec<f64> = spans.iter().flat_map(|s| [s.0, s.1]).collect();
    ends.sort_unstable_by(f64::total_cmp);
    ends.dedup();
    let mut order: Vec<usize> = (0..spans.len()).collect();
    order.sort_unstable_by(|&a, &b| spans[a].0.total_cmp(&spans[b].0).then(a.cmp(&b)));
    let mut waiting = order.into_iter().peekable();
    // Positive numbers order as their bits do.
    let mut active: BinaryHeap<(u64, Reverse<usize>)> = BinaryHeap::new();
    let mut parts: Vec<(f64, f64, f64)> = vec![];
    let mut total = 0.;
    for w in ends.windows(2) {
        while let Some(&f) = waiting.peek()
            && spans[f].0 <= w[0]
        {
            active.push((spans[f].2.to_bits(), Reverse(f)));
            waiting.next();
        }
        while active
            .peek()
            .is_some_and(|(_, Reverse(f))| spans[*f].1 <= w[0])
        {
            active.pop();
        }
        if let Some((bits, _)) = active.peek() {
            let density = f64::from_bits(*bits);
            parts.push((w[0], density, total));
            total += density * (w[1] - w[0]);
        }
    }
    if parts.is_empty() {
        return Err("the surface faces straight along the direction the rows step in, so no row crosses it; step the rows in another direction".into());
    }
    // Numeric safety: a surface of exactly n steps takes n rows.
    let count = (total - 1e-9).ceil().max(1.);
    crate::resources::check_memory(count as u128 * 256, "multi-axis rows")?;
    let count = count as usize;
    let planes: Vec<f64> = (0..count)
        .map(|k| {
            let target = total * (k as f64 + 0.5) / count as f64;
            let i = parts.partition_point(|p| p.2 <= target).max(1) - 1;
            parts[i].0 + (target - parts[i].2) / parts[i].1
        })
        .collect();
    slice(surface, &at, &planes, cancel)
}

/// Faces square to the rows' step direction are left uncut by every row.
/// Where they are joined into one wider than `most`, the pattern is refused.
fn refuse_walls(surface: &DriveSurface, walls: &[usize], m: Vec3, most: f64) -> Result<(), String> {
    fn root(parent: &mut HashMap<u32, u32>, mut v: u32) -> u32 {
        while let Some(&p) = parent.get(&v)
            && p != v
        {
            v = p;
        }
        parent.entry(v).or_insert(v);
        v
    }
    let mut parent: HashMap<u32, u32> = HashMap::new();
    for &f in walls {
        let ids = surface.facet(f);
        let first = root(&mut parent, ids[0]);
        for id in &ids[1..] {
            let other = root(&mut parent, *id);
            if other != first {
                parent.insert(other, first);
            }
        }
    }
    let mut boxes: HashMap<u32, (Vec3, Vec3)> = HashMap::new();
    for &f in walls {
        for id in surface.facet(f) {
            let key = root(&mut parent, id);
            let p = surface.vertex(id);
            let (low, high) = boxes.entry(key).or_insert((p, p));
            for k in 0..3 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
            let size = distance(*low, *high);
            if size > most {
                return Err(format!(
                    "the surface near ({:.3}, {:.3}, {:.3}) faces straight along the direction the rows step in ({:.3}, {:.3}, {:.3}), so no row runs over it; step the rows in another direction, use constant-stepover passes, or leave that face out",
                    p[0], p[1], p[2], m[0], m[1], m[2]
                ));
            }
        }
    }
    Ok(())
}

/// A facet's cut by a plane: from the edge it enters by to the one it
/// leaves by.
struct Piece {
    edges: [(u32, u32); 2],
    ends: [Vec3; 2],
}

/// The surface's intersection with the planes `at = c`, each chained over
/// the facets. A vertex on the plane counts as past it. Every pass runs
/// along `n x m`: the side the rows step toward, still uncut, is on its
/// right, which is climb milling with a clockwise spindle.
fn slice(
    surface: &DriveSurface,
    at: &[f64],
    planes: &[f64],
    cancel: &impl CancelSignal,
) -> Result<Vec<Stroke>, String> {
    let mut cuts: Vec<Vec<Piece>> = Vec::with_capacity(planes.len());
    cuts.resize_with(planes.len(), Vec::new);
    for f in 0..surface.facet_count() {
        if f % 1024 == 0 && cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let ids = surface.facet(f);
        let x = ids.map(|id| at[id as usize]);
        let (low, high) = (x[0].min(x[1]).min(x[2]), x[0].max(x[1]).max(x[2]));
        let first = planes.partition_point(|c| *c <= low);
        for (c, row) in planes.iter().zip(&mut cuts).skip(first) {
            if *c > high {
                break;
            }
            let crossing = |j: usize| {
                let (a, b) = (ids[j], ids[(j + 1) % 3]);
                // From the lower vertex number, so both facets of the edge
                // find the same point.
                let (u, v) = (a.min(b), a.max(b));
                let (xu, xv) = (at[u as usize], at[v as usize]);
                let t = (c - xu) / (xv - xu);
                ((u, v), lerp(surface.vertex(u), surface.vertex(v), t))
            };
            // Round the facet (counterclockwise from outside) its edge goes
            // once up through the plane and once down. From the first to
            // the second the part below the plane is on the left.
            let (mut rising, mut falling) = (None, None);
            for j in 0..3 {
                match (x[j] < *c, x[(j + 1) % 3] < *c) {
                    (true, false) => rising = Some(crossing(j)),
                    (false, true) => falling = Some(crossing(j)),
                    _ => {}
                }
            }
            if let (Some(a), Some(b)) = (rising, falling) {
                row.push(Piece {
                    edges: [a.0, b.0],
                    ends: [a.1, b.1],
                });
            }
        }
    }
    let mut out = vec![];
    for (level, pieces) in cuts.iter().enumerate() {
        let from: HashMap<(u32, u32), usize> = pieces
            .iter()
            .enumerate()
            .map(|(i, p)| (p.edges[0], i))
            .collect();
        let reached: HashSet<(u32, u32)> = pieces.iter().map(|p| p.edges[1]).collect();
        let mut used = vec![false; pieces.len()];
        // Open passes from their own ends, then the loops.
        let open = (0..pieces.len()).filter(|&i| !reached.contains(&pieces[i].edges[0]));
        for start in open.chain(0..pieces.len()) {
            if used[start] {
                continue;
            }
            let mut points = vec![pieces[start].ends[0]];
            let mut next = Some(start);
            while let Some(i) = next.filter(|&i| !used[i]) {
                used[i] = true;
                let end = pieces[i].ends[1];
                if points.last() != Some(&end) {
                    points.push(end);
                }
                next = from.get(&pieces[i].edges[1]).copied();
            }
            out.push(Stroke {
                level,
                points,
                faces: None,
                normals: None,
                directed: true,
            });
        }
    }
    Ok(out)
}

/// `finishing`'s constant-stepover passes over the surface seen from `view`.
fn geodesic(
    surface: &DriveSurface,
    mesh: &SurfaceMesh,
    seed: &ContactSeed,
    view: Vec3,
    stepover: f64,
    path_error: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Stroke>, String> {
    let z = unit(view).ok_or("the direction the surface faces must be a unit vector")?;
    if let Some(f) = (0..surface.facet_count()).find(|&f| dot(surface.facet_normal(f), z) <= 0.) {
        let p = surface.middle(f).point;
        return Err(format!(
            "the surface at ({:.3}, {:.3}, {:.3}) does not face the view ({:.3}, {:.3}, {:.3}) the passes are laid out from; give a view every face to finish faces, or leave that face to another operation",
            p[0], p[1], p[2], z[0], z[1], z[2]
        ));
    }
    let (x, y) = if is_up(&z) {
        ([1., 0., 0.], [0., 1., 0.])
    } else {
        let x = square_to(z);
        (x, cross(z, x))
    };
    let seen = |p: Vec3| [dot(p, x), dot(p, y), dot(p, z)];
    let back =
        |p: Vec3| -> Vec3 { std::array::from_fn(|i| p[0] * x[i] + p[1] * y[i] + p[2] * z[i]) };
    let flat = |p: Vec3| {
        let q = seen(p);
        [q[0], q[1]]
    };
    let seed = match seed {
        ContactSeed::Boundary => GeodesicSeed::Boundary,
        ContactSeed::Point { point_mm } => GeodesicSeed::Point {
            xy_mm: flat(*point_mm),
        },
        ContactSeed::Curve { points_mm } => GeodesicSeed::Curve {
            points_mm: points_mm.iter().map(|p| flat(*p)).collect(),
        },
    };
    let turned = SurfaceMesh {
        triangles: std::sync::Arc::new(mesh.triangles.iter().map(|t| t.map(seen)).collect()),
        ..mesh.clone()
    };
    let found = crate::finishing::contact_paths(&turned, stepover, path_error, &seed, cancel)?;
    Ok(found
        .into_iter()
        .map(|(level, path)| {
            let mut points: Vec<Vec3> = path.iter().map(|p| back(p.0)).collect();
            // A closed path's two ends, which its chaining may leave a
            // rounding apart, are one point.
            let n = points.len();
            if n > 3 && distance(points[0], points[n - 1]) < 1e-9 {
                points[n - 1] = points[0];
            }
            Stroke {
                level,
                points,
                faces: Some(path.iter().map(|p| back(p.1)).collect()),
                normals: None,
                directed: false,
            }
        })
        .collect())
}

/// Passes from one guide to the other. The guides' points at equal shares of
/// their lengths are joined by lines laid on the surface; pass `k` of `n` is
/// at `k/n` of the way along each. The longest line sets how many passes
/// there are, so nowhere are two further apart along it than the step.
fn morph(
    surface: &DriveSurface,
    from: &[Vec3],
    to: &[Vec3],
    stepover: f64,
    sample: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Stroke>, String> {
    let length = |p: &[Vec3]| p.windows(2).map(|w| distance(w[0], w[1])).sum::<f64>();
    let across = (length(from).max(length(to)) / sample).ceil().max(1.);
    crate::resources::check_memory(across as u128 * 4096, "morph passes")?;
    let across = across as usize;
    let (a, b) = (even_points(from, across), even_points(to, across));
    let mut lines: Vec<(Vec<Vec3>, Vec<f64>)> = Vec::with_capacity(across + 1);
    for (p, q) in a.iter().zip(&b) {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let gap = distance(*p, *q);
        let n = (gap / sample).ceil().max(1.) as usize;
        let line: Vec<Vec3> = (0..=n)
            .map(|i| surface.nearest(lerp(*p, *q, i as f64 / n as f64)).point)
            .collect();
        let mut sum = vec![0.];
        for w in line.windows(2) {
            let d = distance(w[0], w[1]);
            // On a surface that turns up to 75 degrees from the straight
            // line the points spread four times; past that the line has
            // jumped to another part of it.
            if d > 4. * sample {
                return Err(format!(
                    "the straight way between the guides at ({:.3}, {:.3}, {:.3}) does not follow the surface; give another guide between them and morph in two operations",
                    w[0][0], w[0][1], w[0][2]
                ));
            }
            sum.push(sum[sum.len() - 1] + d);
        }
        lines.push((line, sum));
    }
    let widest = lines.iter().map(|l| l.1[l.1.len() - 1]).fold(0., f64::max);
    let steps = ((widest / stepover - 1e-9).ceil().max(1.)) as usize;
    let mut out = Vec::with_capacity(steps + 1);
    for level in 0..=steps {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let share = level as f64 / steps as f64;
        let points: Vec<Vec3> = lines
            .iter()
            .map(|(line, sum)| {
                let target = share * sum[sum.len() - 1];
                let i = sum
                    .partition_point(|s| *s <= target)
                    .clamp(1, sum.len() - 1);
                let run = sum[i] - sum[i - 1];
                let t = if run > 0. {
                    ((target - sum[i - 1]) / run).clamp(0., 1.)
                } else {
                    0.
                };
                surface.nearest(lerp(line[i - 1], line[i], t)).point
            })
            .collect();
        out.push(Stroke {
            level,
            points,
            faces: None,
            normals: None,
            directed: false,
        });
    }
    Ok(out)
}

/// `n + 1` points of a polyline at equal shares of its length.
fn even_points(points: &[Vec3], n: usize) -> Vec<Vec3> {
    let mut sum = vec![0.];
    for w in points.windows(2) {
        sum.push(sum[sum.len() - 1] + distance(w[0], w[1]));
    }
    let total = sum[sum.len() - 1];
    (0..=n)
        .map(|k| {
            if k == n {
                return points[points.len() - 1];
            }
            point_at(points, &sum, total * k as f64 / n as f64).0
        })
        .collect()
}

/// The point a distance along a polyline (`sum` its running length), with
/// the segment it is on and its share of it.
fn point_at(points: &[Vec3], sum: &[f64], target: f64) -> (Vec3, usize, f64) {
    let i = sum
        .partition_point(|s| *s <= target)
        .clamp(1, points.len() - 1);
    let run = sum[i] - sum[i - 1];
    let t = if run > 0. {
        ((target - sum[i - 1]) / run).clamp(0., 1.)
    } else {
        0.
    };
    (lerp(points[i - 1], points[i], t), i - 1, t)
}

/// The caller's own curves, held to the surface.
fn given(
    surface: &DriveSurface,
    curves: &[ContactCurve],
    path_error: f64,
) -> Result<Vec<Stroke>, String> {
    let most = surface.surface_error_mm() + path_error;
    curves
        .iter()
        .enumerate()
        .map(|(level, c)| {
            for p in &c.points_mm {
                let off = surface.nearest(*p).distance_mm;
                if off > most {
                    return Err(format!(
                        "curve {level}: its point ({:.4}, {:.4}, {:.4}) is {off:.4} mm off the surface, more than the surface's error and path_error_mm together ({most:.4} mm); give points on the surface, or the surface they are on",
                        p[0], p[1], p[2]
                    ));
                }
            }
            Ok(Stroke {
                level,
                points: c.points_mm.clone(),
                faces: None,
                normals: c.normals.clone(),
                directed: true,
            })
        })
        .collect()
}

/// The contacts along a pass, at most `step` apart: its points brought onto
/// the surface, with the normal there and the way the pass goes. The line
/// through them is within `aside` of the pass, seen square to the surface,
/// so its corners are kept. A closed pass ends on its first contact. Where a
/// pass turns straight back (the tip of a spur) the contact there goes to the
/// left, half way round.
pub(crate) fn contacts(
    surface: &DriveSurface,
    stroke: &Stroke,
    step: f64,
    aside: f64,
) -> Vec<Contact> {
    let points = &stroke.points;
    let mut sum = vec![0.];
    for w in points.windows(2) {
        sum.push(sum[sum.len() - 1] + distance(w[0], w[1]));
    }
    let total = sum[sum.len() - 1];
    let closed = stroke.closed();
    // A loop of fewer than three chords has no area.
    let even = ((total / step).ceil() as usize).max(if closed { 6 } else { 1 });
    let mut targets = vec![0.];
    for k in 0..even {
        let end = if k + 1 == even {
            total
        } else {
            total * (k + 1) as f64 / even as f64
        };
        let mut spans = vec![(targets[targets.len() - 1], end)];
        while let Some((from, to)) = spans.pop() {
            let (a, b) = (point_at(points, &sum, from).0, point_at(points, &sum, to).0);
            let (first, last) = (
                sum.partition_point(|s| *s <= from),
                sum.partition_point(|s| *s < to),
            );
            let mut worst = (aside, None);
            for (p, at) in points.iter().zip(&sum).take(last).skip(first) {
                let mut off = sub(*p, nearest_between(a, b, *p));
                if norm(off) > worst.0 {
                    let n = surface.normal(&surface.nearest(*p));
                    off = along(off, n, -dot(off, n));
                }
                if norm(off) > worst.0 {
                    worst = (norm(off), Some(*at));
                }
            }
            match worst.1 {
                Some(at) => spans.extend([(at, to), (from, at)]),
                None => targets.push(to),
            }
        }
    }
    let n = targets.len() - 1;
    let blend = |v: &[Vec3], i: usize, t: f64| unit(lerp(v[i], v[i + 1], t)).unwrap_or(v[i]);
    let mut placed: Vec<(Vec3, Vec3)> = Vec::with_capacity(n + 1);
    for target in &targets {
        let (p, i, t) = point_at(points, &sum, *target);
        let foot = match (&stroke.faces, placed.last()) {
            (Some(faces), _) => surface.nearest_facing(p, blend(faces, i, t)),
            (None, Some((_, before))) if stroke.normals.is_none() => {
                surface.nearest_beside(p, *before)
            }
            _ => surface.nearest(p),
        };
        let normal = match &stroke.normals {
            Some(normals) => blend(normals, i, t),
            None => surface.normal(&foot),
        };
        placed.push((foot.point, normal));
    }
    let mut out: Vec<Contact> = Vec::with_capacity(n + 1);
    for (k, &(point, normal)) in placed.iter().enumerate() {
        if closed && k == n {
            if let Some(first) = out.first().copied() {
                out.push(first);
            }
            break;
        }
        let before = match k {
            0 if closed => placed[n - 1].0,
            0 => point,
            _ => placed[k - 1].0,
        };
        let after = if k < n { placed[k + 1].0 } else { point };
        // Halfway between the way in and the way out, however far apart
        // the neighbours are.
        let way = |from: Vec3, to: Vec3| unit(sub(to, from)).unwrap_or([0.; 3]);
        let (come, go) = (way(before, point), way(point, after));
        let ahead = if dot(come, go) < OPPOSITE
            && let Some(come) = tangent(come, normal)
        {
            cross(normal, come)
        } else {
            along(come, go, 1.)
        };
        // A contact whose neighbours lie straight above and below it has no
        // direction along the surface; its neighbours carry the pass.
        if let Some(c) = Contact::new(point, normal, ahead) {
            out.push(c);
        }
    }
    out
}

/// The nearest point to `p` of the line from `a` to `b`.
fn nearest_between(a: Vec3, b: Vec3, p: Vec3) -> Vec3 {
    let d = sub(b, a);
    let l2 = dot(d, d);
    if l2 == 0. {
        return a;
    }
    along(a, d, (dot(sub(p, a), d) / l2).clamp(0., 1.))
}

/// The passes in cutting order: level by level, within a level the nearest
/// next. `either_way` lets an open pass be cut from whichever end is nearer;
/// otherwise, and for every loop, a pass whose direction is not set yet is
/// turned so the side still to cut is on its right (climb with a clockwise
/// spindle). `conventional` turns every such pass, and the first, round.
pub(crate) fn order(
    surface: &DriveSurface,
    mut strokes: Vec<Stroke>,
    either_way: bool,
    conventional: bool,
    reach: f64,
) -> Vec<Stroke> {
    strokes.sort_by_key(|s| s.level);
    let mut groups: Vec<Vec<Stroke>> = vec![];
    for s in strokes {
        match groups.last_mut() {
            Some(g) if g[0].level == s.level => g.push(s),
            _ => groups.push(vec![s]),
        }
    }
    let points: Vec<Vec<Vec3>> = groups
        .iter()
        .map(|g| g.iter().flat_map(|s| s.points.iter().copied()).collect())
        .collect();
    let mut out: Vec<Stroke> = vec![];
    for (i, mut group) in groups.into_iter().enumerate() {
        for s in &mut group {
            if !s.directed && (s.closed() || !either_way) {
                // The side still to cut is away from the level before, or
                // for the first toward the one after.
                let cut = if i > 0 {
                    Some((&points[i - 1], true))
                } else {
                    points.get(1).map(|p| (p, false))
                };
                if let Some((others, away)) = cut
                    && uncut_on_left(surface, s, others, away, reach)
                {
                    s.reverse();
                }
            }
            if conventional {
                s.reverse();
            }
        }
        while !group.is_empty() {
            let at = out.last().map(|s: &Stroke| s.points[s.points.len() - 1]);
            let mut best = (f64::INFINITY, 0, 0, false);
            if let Some(at) = at {
                for (k, s) in group.iter().enumerate() {
                    if s.closed() {
                        for (j, p) in s.points.iter().enumerate().skip(1) {
                            let d = distance(at, *p);
                            if d < best.0 {
                                best = (d, k, j % (s.points.len() - 1), false);
                            }
                        }
                        continue;
                    }
                    let d = distance(at, s.points[0]);
                    if d < best.0 {
                        best = (d, k, 0, false);
                    }
                    let d = distance(at, s.points[s.points.len() - 1]);
                    if either_way && d < best.0 {
                        best = (d, k, 0, true);
                    }
                }
            }
            let mut next = group.remove(best.1);
            if best.3 {
                next.reverse();
            }
            if best.2 > 0 {
                next.start_at(best.2);
            }
            out.push(next);
        }
    }
    out
}

/// Whether the side still to cut is on the left of a pass, read a little to
/// either side of the middle of its longest chord. `away`: that side is the
/// one further from `others`, otherwise the nearer.
fn uncut_on_left(
    surface: &DriveSurface,
    stroke: &Stroke,
    others: &[Vec3],
    away: bool,
    reach: f64,
) -> bool {
    let Some(w) = stroke
        .points
        .windows(2)
        .max_by(|a, b| distance(a[0], a[1]).total_cmp(&distance(b[0], b[1])))
    else {
        return false;
    };
    let foot = surface.nearest(lerp(w[0], w[1], 0.5));
    let Some(right) = unit(cross(sub(w[1], w[0]), surface.normal(&foot))) else {
        return false;
    };
    let gap = |side: f64| {
        let p = along(foot.point, right, side * reach);
        others
            .iter()
            .map(|q| distance(p, *q))
            .fold(f64::INFINITY, f64::min)
    };
    let (on_right, on_left) = (gap(1.), gap(-1.));
    if away {
        on_left > on_right
    } else {
        on_left < on_right
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn surface(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> (DriveSurface, SurfaceMesh) {
        let mesh = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: triangles.into(),
            surface_error_mm,
            source: serde_json::Value::Null,
        };
        (
            DriveSurface::new(&mesh, &crate::stock::NEVER).unwrap(),
            mesh,
        )
    }
    /// A square plate from the origin, tilted by `slope` along Y.
    fn plate(side: f64, slope: f64) -> Vec<[Vec3; 3]> {
        let (a, b, c, d) = (
            [0., 0., 0.],
            [side, 0., 0.],
            [side, side, slope * side],
            [0., side, slope * side],
        );
        vec![[a, b, c], [a, c, d]]
    }

    #[test]
    fn rows_are_evenly_spaced_along_a_slope_and_climb() {
        // 30 mm in plan at 4/3: 50 mm along the slope, 20 steps of 2.5 mm.
        // In plan the rows are 1.5 mm apart, the first 0.75 mm in.
        let (s, m) = surface(plate(30., 4. / 3.), 0.);
        let pattern = ContactPattern::Parallel {
            across: [0., 1., 0.],
        };
        let got = strokes(
            &s,
            &m,
            &pattern,
            &|_, _| Ok(2.5),
            1.,
            0.005,
            &crate::stock::NEVER,
        )
        .unwrap();
        assert_eq!(got.len(), 20);
        for (k, row) in got.iter().enumerate() {
            for p in &row.points {
                assert!((p[1] - (0.75 + 1.5 * k as f64)).abs() < 1e-9);
                assert!((p[2] - 4. / 3. * p[1]).abs() < 1e-9);
            }
            // Stepping toward +Y, uncut stock lies there: climb milling
            // keeps it on the right, so the row runs toward -X.
            assert!((row.points[0][0] - 30.).abs() < 1e-9);
            assert!(row.points[row.points.len() - 1][0].abs() < 1e-9);
        }
        // Zigzag: every other row is taken from its near end.
        let cut = order(&s, got.clone(), true, false, 0.5);
        assert!(cut[0].points[0][0] > 29. && cut[1].points[0][0] < 1.);
        let one = order(&s, got, false, true, 0.5);
        assert!(one.iter().all(|r| r.points[0][0] < 1.));
    }

    #[test]
    fn a_wall_square_to_the_step_is_refused() {
        // A step: a level strip, then a wall facing -Y.
        let (a, b) = ([0., 0., 0.], [10., 0., 0.]);
        let (c, d) = ([10., 5., 0.], [0., 5., 0.]);
        let (e, f) = ([10., 5., 8.], [0., 5., 8.]);
        let (s, m) = surface(vec![[a, b, c], [a, c, d], [d, c, e], [d, e, f]], 0.);
        let rows = |across: Vec3| {
            strokes(
                &s,
                &m,
                &ContactPattern::Parallel { across },
                &|_, _| Ok(1.),
                1.,
                0.005,
                &crate::stock::NEVER,
            )
        };
        let e = rows([0., 1., 0.]).err().unwrap();
        assert!(e.contains("no row runs over it"), "{e}");
        // Along X every row goes over the strip and up the wall: 13 mm.
        let got = rows([1., 0., 0.]).unwrap();
        assert_eq!(got.len(), 10);
        assert!(got.iter().all(|r| (r.length() - 13.).abs() < 1e-9));
    }

    #[test]
    fn a_pass_along_a_sharp_edge_stays_on_its_side() {
        // The end of a hub: a neck of radius 13 below z = 0 and a 45 degree
        // bevel of 1 mm over it, drawn as 48 facets round.
        let count = 48;
        let ring = |r: f64, z: f64, k: usize| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / count as f64).sin_cos();
            [r * c, r * s, z]
        };
        let mut t = vec![];
        for k in 0..count {
            for [(r, z), (s, y)] in [[(13., -3.), (13., 0.)], [(13., 0.), (12., 1.)]] {
                let (a, b) = (ring(r, z, k), ring(r, z, k + 1));
                let (c, d) = (ring(s, y, k + 1), ring(s, y, k));
                t.extend([[a, b, c], [a, c, d]]);
            }
        }
        let (s, _) = surface(t, 13. * (1. - (std::f64::consts::PI / count as f64).cos()));
        let laid = |points: Vec<Vec3>| {
            let curve = ContactCurve {
                points_mm: points,
                normals: None,
            };
            let strokes = given(&s, &[curve], 0.005).unwrap();
            contacts(&s, &strokes[0], 0.3, 0.005)
        };
        let up = |c: &Contact| c.normal[2].asin().to_degrees();
        // Round the edge itself, off by what rounding and drawing make it.
        let round: Vec<Vec3> = (0..=600)
            .map(|k| {
                let (s, c) = (std::f64::consts::TAU * k as f64 / 600.).sin_cos();
                let off = 0.004 * (1.7 * k as f64).sin();
                [13. * c, 13. * s, off]
            })
            .collect();
        let got = laid(round);
        assert!(got.len() > 250);
        let first = up(&got[0]);
        assert!(got.iter().all(|c| (up(c) - first).abs() < 5.), "{first}");
        // Down over the edge: the bevel to its end, then the neck.
        let down = laid(vec![[12.2, 0., 0.8], [13., 0., 0.], [13., 0., -2.]]);
        let (over, under): (Vec<_>, Vec<_>) = down.iter().partition(|c| c.point[2] > 0.05);
        assert!(!over.is_empty() && over.iter().all(|c| up(c) > 40.));
        let under: Vec<_> = under.iter().filter(|c| c.point[2] < -0.05).collect();
        assert!(!under.is_empty() && under.iter().all(|c| up(c).abs() < 5.));
    }

    #[test]
    fn a_closed_surface_is_cut_in_closed_loops() {
        // An octahedron of radius 5 cut across: every row is one loop.
        let v = |x: f64, y: f64, z: f64| [x, y, z];
        let (n, s) = (v(0., 0., 5.), v(0., 0., -5.));
        let ring = [v(5., 0., 0.), v(0., 5., 0.), v(-5., 0., 0.), v(0., -5., 0.)];
        let mut t = vec![];
        for k in 0..4 {
            t.push([ring[k], ring[(k + 1) % 4], n]);
            t.push([ring[(k + 1) % 4], ring[k], s]);
        }
        let (s, m) = surface(t, 0.);
        let pattern = ContactPattern::Parallel {
            across: unit([1., 0.3, 0.2]).unwrap(),
        };
        let got = strokes(
            &s,
            &m,
            &pattern,
            &|_, _| Ok(1.),
            1.,
            0.005,
            &crate::stock::NEVER,
        )
        .unwrap();
        assert!(got.len() > 8);
        assert!(got.iter().all(Stroke::closed));
    }

    #[test]
    fn contacts_carry_the_normal_and_the_direction() {
        let (s, _) = surface(plate(10., 0.), 0.);
        let stroke = Stroke {
            level: 0,
            points: vec![[1., 5., 0.], [9., 5., 0.]],
            faces: None,
            normals: None,
            directed: true,
        };
        let got = contacts(&s, &stroke, 3., 0.001);
        // 8 mm in steps of at most 3: three chords.
        assert_eq!(got.len(), 4);
        for (k, c) in got.iter().enumerate() {
            assert!((c.point[0] - (1. + 8. * k as f64 / 3.)).abs() < 1e-12);
            assert!(distance(c.normal, [0., 0., 1.]) < 1e-12);
            assert!(distance(c.feed, [1., 0., 0.]) < 1e-12);
        }
        // A right-angled corner between two steps is a contact of its own,
        // its feed halfway round.
        let corner = Stroke {
            points: vec![[1., 5., 0.], [5., 5., 0.], [5., 9., 0.]],
            ..stroke
        };
        let got = contacts(&s, &corner, 3., 0.001);
        let at = got
            .iter()
            .find(|c| distance(c.point, [5., 5., 0.]) < 1e-12)
            .expect("the corner is kept");
        let half = std::f64::consts::FRAC_1_SQRT_2;
        assert!(distance(at.feed, [half, half, 0.]) < 1e-12);
        // Out and back: the tip of the spur is kept, and goes to the left of
        // the way it was come to by.
        let spur = Stroke {
            points: vec![[1., 5., 0.], [5., 5., 0.], [2., 5., 0.]],
            ..corner
        };
        let got = contacts(&s, &spur, 3., 0.001);
        let tip = got
            .iter()
            .position(|c| distance(c.point, [5., 5., 0.]) < 1e-12)
            .expect("the tip is kept");
        assert!(distance(got[tip - 1].feed, [1., 0., 0.]) < 1e-12);
        assert!(distance(got[tip].feed, [0., 1., 0.]) < 1e-12);
        assert!(distance(got[tip + 1].feed, [-1., 0., 0.]) < 1e-12);
    }

    #[test]
    fn morph_passes_are_no_further_apart_than_the_step() {
        // Between y = 0 and y = 10 at one end, 20 at the other.
        let (s, m) = surface(plate(30., 0.), 0.);
        let pattern = ContactPattern::Morph {
            from_mm: vec![[0., 0., 0.], [30., 0., 0.]],
            to_mm: vec![[0., 10., 0.], [30., 20., 0.]],
        };
        let got = strokes(
            &s,
            &m,
            &pattern,
            &|_, _| Ok(2.),
            1.,
            0.005,
            &crate::stock::NEVER,
        )
        .unwrap();
        // The widest line is straight across the far end: 20 mm, 10 steps.
        assert_eq!(got.len(), 11);
        for (k, pass) in got.iter().enumerate() {
            let last = pass.points[pass.points.len() - 1];
            assert!((pass.points[0][1] - k as f64).abs() < 1e-9);
            assert!((last[1] - 2. * k as f64).abs() < 1e-9);
        }
    }
}
