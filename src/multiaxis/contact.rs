//! Contact points on a triangle mesh, and how a cutter fits the part there
//! (`docs/multi-axis.md` 8.1-8.3).
//!
//! A mesh's own normals jump at every facet edge, and a tool axis taken from
//! them would jump with them. The normal used here is the one of the smooth
//! surface the mesh stands for: at each corner of a facet the area-weighted
//! mean of the facets round that vertex reached without crossing a crease,
//! interpolated linearly over the facet and made a unit vector. An edge is a
//! crease when it bends by more than a smooth surface within the mesh's
//! declared `surface_error_mm` can bend there: a circle whose chords of width
//! `w1` and `w2` sag by `e` turns through at most `4 e (1/w1 + 1/w2)`. A mesh
//! that declares no error is the polyhedron it is, and every edge of it is a
//! crease.
//!
//! What error that normal carries. It leaves its facet's own normal by at
//! most `DriveSurface::normal_spread` (largest over the facet's corners); the
//! smooth surface's normal takes the facet's own value somewhere over the
//! facet and turns by about as much on the way to its corners, so twice the
//! spread is the size of the error. A cutter set by a normal that is off by
//! `d` enters the surface by at most about `d^2 / (2 k)`, `k` the least
//! curvature of the cutter's fit (8.2). Where the cutter fits exactly, as a
//! ball in a groove of its own radius, `k` is 0 and there is no such bound: it
//! enters the wall by about its radius times `d`, so a curve down such a
//! groove needs its normals given (`ContactCurve::normals`). Nothing relies on
//! any of these numbers: the placement measures that depth on the mesh itself
//! and lifts the cutter off the facets or refuses it (8.4), and every move is
//! proven against the mesh.
use super::{along, cross, distance, dot, norm, square_to, sub, tangent, unit};
use crate::{
    kinematics::angle_between, motion::Vec3, stock::CancelSignal, surface::SurfaceMesh,
    tool::PreparedCutter,
};
use serde::Serialize;
use std::collections::{HashMap, HashSet};

/// Where the cutter touches the part, and which way it is going.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Contact {
    pub point: Vec3,
    /// Unit normal out of the material.
    pub normal: Vec3,
    /// Unit feed direction, square to the normal.
    pub feed: Vec3,
    /// A groove may not come out here through a side that leans under the
    /// surface farther than its cutter leans out (`groove`, claim 4).
    #[serde(skip)]
    pub closed: bool,
}
impl Contact {
    /// The contact at `point` going along `direction`, whose part along the
    /// normal is left out. None: it runs straight along the normal.
    pub fn new(point: Vec3, normal: Vec3, direction: Vec3) -> Option<Self> {
        Some(Self {
            point,
            normal,
            feed: tangent(direction, normal)?,
            closed: false,
        })
    }
    /// The tool axis at this lead and tilt (radians, 8.1): lead leans the
    /// spindle toward the feed, tilt toward the left of it (`n x f`).
    pub fn lead_tilt(&self, lead: f64, tilt: f64) -> Vec3 {
        let (sl, cl) = metallic::sincos(lead);
        let (st, ct) = metallic::sincos(tilt);
        let side = cross(self.normal, self.feed);
        let v =
            std::array::from_fn(|i| sl * self.feed[i] + cl * (ct * self.normal[i] + st * side[i]));
        unit(v).unwrap_or(self.normal)
    }
}

/// The nearest point of the surface to another.
#[derive(Clone, Copy, Debug)]
pub struct Foot {
    pub point: Vec3,
    pub facet: usize,
    /// Its share of the facet's three corners.
    pub weights: [f64; 3],
    pub distance_mm: f64,
}

struct Node {
    low: Vec3,
    high: Vec3,
    /// Facets `start..end` of the order; `right` is the second child (the
    /// first follows the node), 0 in a leaf.
    start: usize,
    end: usize,
    right: usize,
}
impl Node {
    /// The squared distance from `p` to the node's box.
    fn gap(&self, p: Vec3) -> f64 {
        (0..3)
            .map(|k| {
                let d = (self.low[k] - p[k]).max(p[k] - self.high[k]).max(0.);
                d * d
            })
            .sum()
    }
}

/// The faces a multi-axis operation finishes: welded, with smooth normals
/// and curvature and an index for the nearest point.
pub struct DriveSurface {
    vertices: Vec<Vec3>,
    facets: Vec<[u32; 3]>,
    normals: Vec<Vec3>,
    corners: Vec<[Vec3; 3]>,
    /// Two directions of each facet's plane, and in them the second
    /// fundamental form (xx, xy, yy) with respect to the outward normal.
    planes: Vec<[Vec3; 2]>,
    forms: Vec<[f64; 3]>,
    spread: f64,
    error: f64,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

/// How a cutter fits the part at a contact, to second order (8.2, 8.3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    /// The least eigenvalue of `C - S` (1/mm): negative where the cutter
    /// digs in beside the contact.
    pub least: f64,
    /// `k_eff` of (8.5): the curvature of the gap a pass leaves across the
    /// feed (1/mm); 0 where the cutter lies flat on the part.
    pub across: f64,
}

/// A flat end's rim has no radius: its curvature stands in as this (1/mm),
/// that of a rim rounded by a nanometre.
const SHARP: f64 = 1e6;

/// A normal that turns by more than this from one step of a pass to the next
/// may have gone over a sharp edge (`DriveSurface::nearest_beside`). It only
/// chooses between two sides that are equally near.
const EDGE_RAD: f64 = std::f64::consts::PI / 18.;

impl DriveSurface {
    /// `mesh`: its facets wind counterclockwise seen from outside the
    /// material. Facets that disagree on which side that is are refused.
    pub fn new(mesh: &SurfaceMesh, cancel: &impl CancelSignal) -> Result<Self, String> {
        mesh.validate_input(-1e6, 1e-6)?;
        crate::resources::check_memory(
            mesh.triangles.len() as u128 * 512,
            "multi-axis drive surface",
        )?;
        let scale = mesh
            .triangles
            .iter()
            .flatten()
            .flatten()
            .fold(1f64, |m, v| m.max(v.abs()));
        if !scale.is_finite() || scale > 1e6 {
            return Err("surface vertices must be finite, within ±1e6 mm".into());
        }
        let error = mesh.surface_error_mm;
        // Points this close are one point of the surface: rounding, or a
        // thousandth of the mesh's own error (a tessellator's seam).
        let weld = (1e-9 * scale).max(1e-3 * error);
        let mut index: HashMap<[i64; 3], u32> = HashMap::new();
        let mut vertices: Vec<Vec3> = vec![];
        let mut facets: Vec<[u32; 3]> = vec![];
        let mut seen: HashSet<[u32; 3]> = HashSet::new();
        for (i, triangle) in mesh.triangles.iter().enumerate() {
            if i % 4096 == 0 && cancel.is_cancelled() {
                return Err("multi-axis planning cancelled".into());
            }
            let ids = triangle.map(|p| welded(p, weld, &mut index, &mut vertices));
            if ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2] {
                continue;
            }
            let mut key = ids;
            key.sort_unstable();
            if !seen.insert(key) {
                continue;
            }
            let [a, b, c] = *triangle;
            let longest = distance(a, b).max(distance(b, c)).max(distance(c, a));
            if norm(cross(sub(b, a), sub(c, a))) <= weld * longest {
                return Err(format!(
                    "the surface mesh has a facet thinner than {weld:.1e} mm at ({:.4}, {:.4}, {:.4}): it faces no way of its own, so no tool axis can be taken from it; repair or re-export the mesh",
                    a[0], a[1], a[2]
                ));
            }
            facets.push(ids);
        }
        if facets.is_empty() {
            return Err("the surface mesh has no facet of any area".into());
        }
        let at = |id: u32| vertices[id as usize];
        let normals: Vec<Vec3> = facets
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(at);
                unit(cross(sub(b, a), sub(c, a))).ok_or("the surface mesh has a degenerate facet")
            })
            .collect::<Result<_, _>>()?;
        // The facet each directed edge belongs to. Two facets running one
        // edge the same way face opposite sides there.
        let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
        for (f, t) in facets.iter().enumerate() {
            for k in 0..3 {
                let edge = (t[k], t[(k + 1) % 3]);
                if edges.insert(edge, f as u32).is_some() {
                    let p = at(edge.0);
                    return Err(format!(
                        "facets of the surface mesh that meet at ({:.4}, {:.4}, {:.4}) disagree on which side of the surface is outside; give every facet's corners counterclockwise seen from outside the material",
                        p[0], p[1], p[2]
                    ));
                }
            }
        }
        // The facet across each edge of each facet, when no crease lies
        // between them.
        let width = |f: usize, k: usize| {
            let t = facets[f];
            let (a, b, c) = (at(t[k]), at(t[(k + 1) % 3]), at(t[(k + 2) % 3]));
            norm(cross(sub(b, a), sub(c, a))) / distance(a, b)
        };
        let smooth: Vec<[Option<u32>; 3]> = (0..facets.len())
            .map(|f| {
                std::array::from_fn(|k| {
                    let (a, b) = (facets[f][k], facets[f][(k + 1) % 3]);
                    let g = *edges.get(&(b, a))?;
                    let j = (0..3).find(|&j| facets[g as usize][j] == b)?;
                    let bend = angle_between(normals[f], normals[g as usize]);
                    let most = 4. * error * (1. / width(f, k) + 1. / width(g as usize, j));
                    // Numeric safety: the rounding of a bend that is
                    // exactly the most.
                    (bend <= most * (1. + 1e-9) + 1e-12).then_some(g)
                })
            })
            .collect();
        let mut spread = 0f64;
        let mut corners = Vec::with_capacity(facets.len());
        for (f, &own) in normals.iter().enumerate() {
            if f % 4096 == 0 && cancel.is_cancelled() {
                return Err("multi-axis planning cancelled".into());
            }
            let mut row = [own; 3];
            for (k, normal) in row.iter_mut().enumerate() {
                let v = facets[f][k];
                let mut fan = vec![f as u32];
                let mut next = 0;
                while next < fan.len() {
                    let g = fan[next] as usize;
                    next += 1;
                    for (j, across) in smooth[g].iter().enumerate() {
                        let touches = facets[g][j] == v || facets[g][(j + 1) % 3] == v;
                        if let Some(h) = across
                            && touches
                            && !fan.contains(h)
                        {
                            fan.push(*h);
                        }
                    }
                }
                // One order for every facet of the fan: one sum, bit for
                // bit, so the normal has no jump at the vertex.
                fan.sort_unstable();
                let sum = fan.iter().fold([0.; 3], |sum, &g| {
                    let [a, b, c] = facets[g as usize].map(at);
                    let area = cross(sub(b, a), sub(c, a));
                    along(sum, area, 1.)
                });
                *normal = unit(sum).unwrap_or(own);
                spread = spread.max(angle_between(*normal, own));
            }
            corners.push(row);
        }
        let mut planes = Vec::with_capacity(facets.len());
        let mut forms = Vec::with_capacity(facets.len());
        for (f, &turning) in corners.iter().enumerate() {
            let p = facets[f].map(at);
            let x = unit(sub(p[1], p[0])).ok_or("the surface mesh has a degenerate facet")?;
            let plane = [x, cross(normals[f], x)];
            forms.push(form(p, turning, plane));
            planes.push(plane);
        }
        let boxes: Vec<(Vec3, Vec3)> = facets
            .iter()
            .map(|t| {
                let p = t.map(at);
                (
                    std::array::from_fn(|k| p[0][k].min(p[1][k]).min(p[2][k])),
                    std::array::from_fn(|k| p[0][k].max(p[1][k]).max(p[2][k])),
                )
            })
            .collect();
        let mut order: Vec<u32> = (0..facets.len() as u32).collect();
        let mut nodes = Vec::with_capacity(facets.len() / 2 + 1);
        build(&boxes, &mut order, 0, &mut nodes);
        Ok(Self {
            vertices,
            facets,
            normals,
            corners,
            planes,
            forms,
            spread,
            error,
            order,
            nodes,
        })
    }
    pub fn facet_count(&self) -> usize {
        self.facets.len()
    }
    /// The corners of a facet, as vertex numbers.
    pub(crate) fn facet(&self, facet: usize) -> [u32; 3] {
        self.facets[facet]
    }
    pub(crate) fn vertex(&self, id: u32) -> Vec3 {
        self.vertices[id as usize]
    }
    pub(crate) fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }
    pub(crate) fn facet_normal(&self, facet: usize) -> Vec3 {
        self.normals[facet]
    }
    /// The largest angle (radians) between a facet's own normal and the
    /// smooth normal at one of its corners.
    pub fn normal_spread(&self) -> f64 {
        self.spread
    }
    pub fn surface_error_mm(&self) -> f64 {
        self.error
    }
    /// The smooth normal at a point of the surface.
    pub fn normal(&self, foot: &Foot) -> Vec3 {
        let c = &self.corners[foot.facet];
        let sum = std::array::from_fn(|i| {
            foot.weights[0] * c[0][i] + foot.weights[1] * c[1][i] + foot.weights[2] * c[2][i]
        });
        unit(sum).unwrap_or(self.normals[foot.facet])
    }
    /// The middle of a facet, as a point of the surface.
    pub fn middle(&self, facet: usize) -> Foot {
        let p = self.facets[facet].map(|id| self.vertex(id));
        Foot {
            point: std::array::from_fn(|i| (p[0][i] + p[1][i] + p[2][i]) / 3.),
            facet,
            weights: [1. / 3.; 3],
            distance_mm: 0.,
        }
    }
    /// The surface's second fundamental form at a facet (1/mm) for two
    /// directions, with respect to the outward normal: negative on a dome,
    /// positive in a bowl.
    pub fn curvature(&self, facet: usize, x: Vec3, y: Vec3) -> f64 {
        let [u, v] = self.planes[facet];
        let [a, b, c] = self.forms[facet];
        let (x, y) = ([dot(x, u), dot(x, v)], [dot(y, u), dot(y, v)]);
        a * x[0] * y[0] + b * (x[0] * y[1] + x[1] * y[0]) + c * x[1] * y[1]
    }
    /// [`Self::nearest`], and of the facets that meet at that point the one
    /// that most nearly faces along `faces`: the side of an edge a pass
    /// belongs to.
    pub fn nearest_facing(&self, p: Vec3, faces: Vec3) -> Foot {
        self.facing_within(p, self.nearest(p), faces, 0.)
    }
    /// [`Self::nearest`], on the side of a sharp edge that faces as `before`
    /// does, the normal a step earlier: beside an edge the facets of both
    /// sides are as near as the mesh can tell, and a pass that took the
    /// nearer at every step would have the tool roll over the edge and back.
    /// A side is left where the other is nearer by more than the mesh's own
    /// error.
    pub fn nearest_beside(&self, p: Vec3, before: Vec3) -> Foot {
        let foot = self.nearest(p);
        let off = |foot: &Foot| angle_between(self.normal(foot), before);
        let nearest = off(&foot);
        if nearest <= EDGE_RAD {
            return foot;
        }
        let kept = self.facing_within(p, foot, before, self.error);
        if off(&kept) + EDGE_RAD < nearest {
            kept
        } else {
            foot
        }
    }
    /// Of the facets no more than `slack` farther from `p` than `foot`, its
    /// nearest point, the one that most nearly faces along `faces`.
    fn facing_within(&self, p: Vec3, foot: Foot, faces: Vec3, slack: f64) -> Foot {
        // Numeric safety: facets that share the point are found equally far
        // to within its rounding.
        let most = foot.distance_mm + slack + 1e-9 * (1. + norm(foot.point));
        let mut best = (dot(self.normals[foot.facet], faces), foot);
        let mut stack = vec![0usize];
        while let Some(at) = stack.pop() {
            let node = &self.nodes[at];
            if node.gap(p).sqrt() > most {
                continue;
            }
            if node.right != 0 {
                stack.extend([node.right, at + 1]);
                continue;
            }
            for &f in &self.order[node.start..node.end] {
                let f = f as usize;
                let corners = self.facets[f].map(|id| self.vertex(id));
                let (point, weights) = nearest_on_triangle(p, corners);
                let faced = dot(self.normals[f], faces);
                let better = faced > best.0 || (faced == best.0 && f < best.1.facet);
                if better && distance(point, p) <= most {
                    best = (
                        faced,
                        Foot {
                            point,
                            facet: f,
                            weights,
                            distance_mm: distance(point, p),
                        },
                    );
                }
            }
        }
        best.1
    }
    /// The nearest point of the surface to `p`. Equally near facets: the
    /// first of the mesh.
    pub fn nearest(&self, p: Vec3) -> Foot {
        let mut best = (f64::INFINITY, usize::MAX, [0.; 3], [1., 0., 0.]);
        let mut stack = vec![(self.nodes[0].gap(p), 0usize)];
        while let Some((least, at)) = stack.pop() {
            if least > best.0 {
                continue;
            }
            let node = &self.nodes[at];
            if node.right == 0 {
                for &f in &self.order[node.start..node.end] {
                    let f = f as usize;
                    let corners = self.facets[f].map(|id| self.vertex(id));
                    let (q, weights) = nearest_on_triangle(p, corners);
                    let d = sub(q, p);
                    let d = dot(d, d);
                    if d < best.0 || (d == best.0 && f < best.1) {
                        best = (d, f, q, weights);
                    }
                }
            } else {
                let (a, b) = (at + 1, node.right);
                let (ga, gb) = (self.nodes[a].gap(p), self.nodes[b].gap(p));
                // The nearer child last, so it is taken first.
                if ga <= gb {
                    stack.extend([(gb, b), (ga, a)]);
                } else {
                    stack.extend([(ga, a), (gb, b)]);
                }
            }
        }
        Foot {
            point: best.2,
            facet: best.1,
            weights: best.3,
            distance_mm: best.0.sqrt(),
        }
    }
    /// How `cutter` fits the part at `contact` (on `facet`) with the tool
    /// along `axis`. The contact itself must be one the cutter has
    /// (`PreparedCutter::tip_for_contact`).
    pub fn fit(&self, facet: usize, contact: &Contact, axis: Vec3, cutter: &PreparedCutter) -> Fit {
        let (n, f) = (contact.normal, contact.feed);
        let g = cross(n, f);
        // A flat face lying on the part has no curvature.
        let (curvature, parallel) = cutter
            .curvature_at_contact(n, axis)
            .unwrap_or(([0.; 2], square_to(n)));
        let meridian = cross(parallel, n);
        let [km, kl] = curvature.map(|k| k.min(SHARP));
        let gap = |x: Vec3, y: Vec3| {
            km * dot(x, meridian) * dot(y, meridian) + kl * dot(x, parallel) * dot(y, parallel)
                - self.curvature(facet, x, y)
        };
        let (a, b, c) = (gap(f, f), gap(f, g), gap(g, g));
        let det = a * c - b * b;
        // The larger eigenvalue in size, then the other from the
        // determinant: their difference would lose a small one.
        let root = ((a - c) * (a - c) + 4. * b * b).sqrt();
        let sum = a + c;
        let large = if sum >= 0. {
            (sum + root) / 2.
        } else {
            (sum - root) / 2.
        };
        let least = if large == 0. {
            0.
        } else {
            large.min(det / large)
        };
        Fit {
            least,
            across: if a > 0. { det / a } else { 0. },
        }
    }
}

/// The distance between passes that leaves a scallop of `height` where the
/// gap a pass leaves has curvature `across`: that of the circle osculating
/// the gap, `2 sqrt(h (2 / k - h))`, whose first order is (8.6) and which is
/// exact for a ball on a plane. Never more than `most`.
pub fn stepover_for(across: f64, height: f64, most: f64) -> f64 {
    // Flat, or bending away less than the height within `most`.
    if across <= 0. || height * across >= 1. {
        return most;
    }
    (2. * (height * (2. / across - height)).sqrt()).min(most)
}

fn welded(p: Vec3, weld: f64, index: &mut HashMap<[i64; 3], u32>, all: &mut Vec<Vec3>) -> u32 {
    let key = p.map(|v| (v / weld).round() as i64);
    for x in -1..=1 {
        for y in -1..=1 {
            for z in -1..=1 {
                if let Some(&i) = index.get(&[key[0] + x, key[1] + y, key[2] + z])
                    && distance(all[i as usize], p) <= weld
                {
                    return i;
                }
            }
        }
    }
    let i = all.len() as u32;
    all.push(p);
    index.insert(key, i);
    i
}

/// The second fundamental form that best explains (least squares) how the
/// corner normals `n` turn along the facet's three edges: moving by `d`
/// turns the normal by `-S d`.
fn form(p: [Vec3; 3], n: [Vec3; 3], plane: [Vec3; 2]) -> [f64; 3] {
    let flat = |v: Vec3| [dot(v, plane[0]), dot(v, plane[1])];
    let (mut xx, mut xy, mut yy, mut r) = (0., 0., 0., [0.; 3]);
    for k in 0..3 {
        let d = flat(sub(p[(k + 1) % 3], p[k]));
        let t = flat(sub(n[(k + 1) % 3], n[k])).map(|v| -v);
        xx += d[0] * d[0];
        xy += d[0] * d[1];
        yy += d[1] * d[1];
        r[0] += d[0] * t[0];
        r[1] += d[1] * t[0] + d[0] * t[1];
        r[2] += d[1] * t[1];
    }
    // [xx xy 0; xy xx+yy xy; 0 xy yy] s = r, by Cramer's rule. Its
    // determinant is (xx + yy)(xx yy - xy^2), positive for a facet with area.
    let m = xx + yy;
    let det = m * (xx * yy - xy * xy);
    if det <= 0. {
        return [0.; 3];
    }
    [
        (r[0] * (m * yy - xy * xy) - r[1] * xy * yy + r[2] * xy * xy) / det,
        (-r[0] * xy * yy + r[1] * xx * yy - r[2] * xx * xy) / det,
        (r[0] * xy * xy - r[1] * xx * xy + r[2] * (xx * m - xy * xy)) / det,
    ]
}

/// The nearest point of a triangle and its share of the corners (Ericson,
/// Real-Time Collision Detection, 5.1.5: by the region the point is over).
fn nearest_on_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> (Vec3, [f64; 3]) {
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0. && d2 <= 0. {
        return (a, [1., 0., 0.]);
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0. && d4 <= d3 {
        return (b, [0., 1., 0.]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        let t = d1 / (d1 - d3);
        return (along(a, ab, t), [1. - t, t, 0.]);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0. && d5 <= d6 {
        return (c, [0., 0., 1.]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        let t = d2 / (d2 - d6);
        return (along(a, ac, t), [1. - t, 0., t]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && d4 - d3 >= 0. && d5 - d6 >= 0. {
        let t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (along(b, sub(c, b), t), [0., 1. - t, t]);
    }
    let sum = va + vb + vc;
    let (v, w) = (vb / sum, vc / sum);
    (along(along(a, ab, v), ac, w), [1. - v - w, v, w])
}

/// A balanced tree over `order` (positions from `start`), its facets split
/// at the middle along the box's longest side.
fn build(boxes: &[(Vec3, Vec3)], order: &mut [u32], start: usize, nodes: &mut Vec<Node>) {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for &f in order.iter() {
        let (l, h) = &boxes[f as usize];
        for k in 0..3 {
            low[k] = low[k].min(l[k]);
            high[k] = high[k].max(h[k]);
        }
    }
    let at = nodes.len();
    nodes.push(Node {
        low,
        high,
        start,
        end: start + order.len(),
        right: 0,
    });
    if order.len() <= 4 {
        return;
    }
    let axis = (0..3)
        .max_by(|&i, &j| (high[i] - low[i]).total_cmp(&(high[j] - low[j])))
        .unwrap_or(0);
    let middle = |f: u32| boxes[f as usize].0[axis] + boxes[f as usize].1[axis];
    order.sort_unstable_by(|&a, &b| middle(a).total_cmp(&middle(b)).then(a.cmp(&b)));
    let half = order.len() / 2;
    let (first, second) = order.split_at_mut(half);
    build(boxes, first, start, nodes);
    nodes[at].right = nodes.len();
    build(boxes, second, start + half, nodes);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> SurfaceMesh {
        SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: triangles.into(),
            surface_error_mm,
            source: serde_json::Value::Null,
        }
    }
    /// The height field `z(x, y)` over a square of `n` by `n` cells.
    fn field(n: usize, half: f64, z: impl Fn(f64, f64) -> f64) -> Vec<[Vec3; 3]> {
        let at = |i: usize, j: usize| {
            let v = |k: usize| -half + 2. * half * k as f64 / n as f64;
            [v(i), v(j), z(v(i), v(j))]
        };
        let mut out = vec![];
        for i in 0..n {
            for j in 0..n {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                out.extend([[a, b, c], [a, c, d]]);
            }
        }
        out
    }

    #[test]
    fn smooth_normals_follow_a_paraboloid_and_stop_at_a_crease() {
        // z = -(x^2 + 3 y^2)/100: the normal at (x, y) is along
        // (2 x/100, 6 y/100, 1), and at the origin S is diag(-0.02, -0.06).
        // Cells of 1 mm: the diagonal's sag is at most 0.06 * 2 / 8 = 0.015.
        let z = |x: f64, y: f64| -(x * x + 3. * y * y) / 100.;
        let s = DriveSurface::new(&mesh(field(20, 10., z), 0.015), &crate::stock::NEVER).unwrap();
        for p in [[0.3, 0.4], [-4.7, 2.2], [6.1, -5.9]] {
            let foot = s.nearest([p[0], p[1], z(p[0], p[1])]);
            let q = foot.point;
            let exact = unit([q[0] / 50., 3. * q[1] / 50., 1.]).unwrap();
            // Facets alone are off by up to 0.03; the smooth normal is
            // second order.
            assert!(angle_between(s.normal(&foot), exact) < 2e-3, "{p:?}");
        }
        let foot = s.nearest([0.3, 0.4, 0.]);
        let (x, y) = ([1., 0., 0.], [0., 1., 0.]);
        assert!((s.curvature(foot.facet, x, x) + 0.02).abs() < 1e-3);
        assert!((s.curvature(foot.facet, y, y) + 0.06).abs() < 1e-3);
        assert!(s.curvature(foot.facet, x, y).abs() < 1e-3);

        // A roof: 45 degrees either side of a ridge. Its edge is a crease,
        // so the normal beside it is the face's own.
        let roof = field(4, 4., |x, _| -x.abs());
        let s = DriveSurface::new(&mesh(roof, 0.01), &crate::stock::NEVER).unwrap();
        let foot = s.nearest([0.001, 0.5, -0.001]);
        let face = unit([1., 0., 1.]).unwrap();
        assert!(angle_between(s.normal(&foot), face) < 1e-12);
        assert!(s.normal_spread() < 1e-12);
    }

    #[test]
    fn facets_that_disagree_on_the_outside_are_refused() {
        let mut t = field(2, 1., |_, _| 0.);
        t[3].swap(0, 1);
        let e = DriveSurface::new(&mesh(t, 0.), &crate::stock::NEVER)
            .err()
            .unwrap();
        assert!(e.contains("which side"), "{e}");
    }

    #[test]
    fn the_nearest_point_is_the_nearest_of_every_facet() {
        let t = field(9, 5., |x, y| (x * 0.7).sin() + 0.2 * y);
        let s = DriveSurface::new(&mesh(t.clone(), 0.05), &crate::stock::NEVER).unwrap();
        for k in 0..40 {
            let a = k as f64;
            let p = [
                7. * (a * 1.3).sin(),
                7. * (a * 2.1).cos(),
                3. * (a * 0.9).sin(),
            ];
            // Brute force: every facet on a fine grid of its own points is
            // never nearer.
            let foot = s.nearest(p);
            let mut brute = f64::INFINITY;
            for [a, b, c] in &t {
                for i in 0..=12 {
                    for j in 0..=12 - i {
                        let (u, v) = (i as f64 / 12., j as f64 / 12.);
                        let q = along(along(*a, sub(*b, *a), u), sub(*c, *a), v);
                        brute = brute.min(distance(p, q));
                    }
                }
            }
            assert!(foot.distance_mm <= brute + 1e-12);
            assert!(foot.distance_mm >= brute - 0.12);
            assert!((distance(foot.point, p) - foot.distance_mm).abs() < 1e-12);
        }
    }

    #[test]
    fn the_stepover_leaves_the_scallop_of_two_circles() {
        // Hand: a 3 mm ball on a plane, 0.01 mm: 2 sqrt(0.01 * 5.99)
        // = 0.489489.
        let l = stepover_for(1. / 3., 0.01, 9.);
        assert!((l - 0.489_489_5).abs() < 1e-6, "{l}");
        assert_eq!(stepover_for(0., 0.01, 4.), 4.);
        assert_eq!(stepover_for(1e-9, 0.01, 4.), 4.);
    }
}
