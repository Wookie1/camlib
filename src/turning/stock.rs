//! Axisymmetric turning stock: a bar or tube about the Z (spindle) axis.
//!
//! The stock is split into bins along Z. In each bin the outer surface radius
//! is known within bounds for every z of the bin (`outer.lower <= R(z) <=
//! outer.upper`), and so is the bore radius (`inner`, zero for a solid bar).
//! Material lies between the bore and the outer surface. Bounds only shrink
//! the material: a cut lowers outer bounds or raises inner bounds.
//!
//! A tool nose (a circle of radius `rn` about the nose center) moving along a
//! line sweeps a capsule in the (r, z) half-plane. The capsule's lower
//! boundary is a convex function of z, so its maximum over a bin is at the
//! bin's ends and its minimum at its lowest point or an end: the previews
//! give both bounds exactly, as if all material above that boundary were
//! gone. For an outside tool it is, wherever the insert's edge is or has
//! been above the nose; where the edge leans back from the nose (a side
//! angle past 90 degrees), the bar still hangs over the nose where a pass
//! stopped, and the bin keeps its old bound, what was cleared under the
//! overhang beside it, until a later cut takes the overhang too
//! (`TurnStock::hold_up`). An inside (boring) tool is the mirror image
//! (radius negated).
use crate::{
    dexel::{
        DexelGrid, DexelModel, DexelStock, DexelStockSpec, Ray, RayChange, Spans, intersect,
        normalize, subtract,
    },
    motion::{Curve, Plane, Vec3},
    stock::CancelSignal,
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurnStockSpec {
    pub version: u32,
    pub units: String,
    /// Z range of the stock (spindle axis, work coordinates).
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub outer_radius_mm: f64,
    /// Bore of a tube; zero for a solid bar.
    #[serde(default)]
    pub bore_radius_mm: f64,
    /// Bin length along Z.
    pub cell_mm: f64,
    pub max_cells: usize,
    /// Stock that is not a plain bar or tube (#418): what an earlier
    /// chucking left (`TurnStock::carried`), or a declared stepped blank.
    /// The sections tile `z_min_mm..z_max_mm` in ascending order, every
    /// radius within `bore_radius_mm..outer_radius_mm`. Empty: the bar.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<TurnStockSection>,
}

/// A stretch of turning stock along z: over `z_mm` the outer radius lies
/// within `outer_mm` and the bore radius within `inner_mm` (each [lower,
/// upper], as a stock cell's bounds: a turned diameter has both equal, a
/// solid stretch has inner [0, 0]). A stretch with no material has its
/// outer upper bound at or below its inner lower bound.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurnStockSection {
    pub z_mm: [f64; 2],
    pub outer_mm: [f64; 2],
    pub inner_mm: [f64; 2],
}

/// Section ends this close are the same z (a carried stock's sections are
/// cell boundaries moved by a shift: exact up to rounding).
const JOIN: f64 = 1e-9;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RadiusBounds {
    pub lower_mm: f64,
    pub upper_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnCell {
    pub outer: RadiusBounds,
    pub inner: RadiusBounds,
}

/// Which surface a tool cuts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TurnSide {
    /// Turning and facing from outside: material below the nose is kept.
    Outer,
    /// Boring from inside: material above the nose is kept.
    Inner,
}

#[derive(Clone, Debug)]
pub struct TurnStock {
    spec: TurnStockSpec,
    cells: Vec<TurnCell>,
    generation: u64,
    /// Disjoint annuli cut by a face groove, including grooves open to the OD.
    rings: Vec<[f64; 4]>,
    /// Partial-bin sweeps of the cutting face above the cell's lower OD (beside
    /// the wall a move stopped at, and beside and under an overhang it left), or
    /// within its bore's upper radius. These refine clearance inside the
    /// bin; its radius bounds already enclose the cut. Carried with the
    /// cells everywhere the stock goes (a move's recorded change, a
    /// checkpoint, a preview's start), so the next move's checks know what
    /// the earlier sweeps cleared without replaying them.
    nose_rings: Vec<[f64; 4]>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnChange {
    pub index: usize,
    pub before: TurnCell,
    pub after: TurnCell,
}

impl TurnStockSpec {
    /// The box of tri-dexel rays that [`TurnStock::to_dexel`] puts round it.
    pub fn dexel_spec(
        &self,
        cell_size_mm: f64,
        max_rays: usize,
        max_intervals: usize,
    ) -> DexelStockSpec {
        let r = self.outer_radius_mm;
        DexelStockSpec {
            version: 1,
            units: "mm".into(),
            model: DexelModel::TriDexel,
            min_mm: [-r, -r, self.z_min_mm],
            max_mm: [r, r, self.z_max_mm],
            cell_size_mm,
            max_rays,
            max_intervals,
            blank: None,
        }
    }
    pub fn validate(&self) -> Result<usize, String> {
        let finite = [
            self.z_min_mm,
            self.z_max_mm,
            self.outer_radius_mm,
            self.bore_radius_mm,
            self.cell_mm,
        ]
        .iter()
        .all(|v| v.is_finite() && v.abs() <= 1e6);
        if self.version != 1
            || self.units != "mm"
            || !finite
            || self.z_max_mm <= self.z_min_mm
            || self.outer_radius_mm <= 0.
            || !(0. ..self.outer_radius_mm).contains(&self.bore_radius_mm)
            || self.cell_mm <= 0.
        {
            return Err("turning stock needs version 1, mm, z_min < z_max, 0 <= bore < outer radius and a positive cell length".into());
        }
        let n = ((self.z_max_mm - self.z_min_mm) / self.cell_mm).ceil() as usize;
        if n == 0 || n > self.max_cells {
            return Err(format!(
                "turning stock needs {n} cells, more than max_cells {}",
                self.max_cells
            ));
        }
        // Sections tile the stock's length, each within its radial extent.
        let mut z = self.z_min_mm;
        for s in &self.sections {
            let within = |b: [f64; 2]| {
                b.iter().all(|v| v.is_finite())
                    && self.bore_radius_mm <= b[0]
                    && b[0] <= b[1]
                    && b[1] <= self.outer_radius_mm
            };
            if !(s.z_mm.iter().all(|v| v.is_finite())
                && (s.z_mm[0] - z).abs() <= JOIN
                && s.z_mm[1] > s.z_mm[0] + JOIN
                && within(s.outer_mm)
                && within(s.inner_mm))
            {
                return Err(format!(
                    "turning stock sections must tile z_min_mm..z_max_mm in ascending order without gaps, each with bore_radius_mm <= lower <= upper <= outer_radius_mm for its outer and inner radius bounds; the section from z {} to z {} (outer {:?}, inner {:?}) does not, after z {z}",
                    s.z_mm[0], s.z_mm[1], s.outer_mm, s.inner_mm
                ));
            }
            z = s.z_mm[1];
        }
        if !self.sections.is_empty() && (z - self.z_max_mm).abs() > JOIN {
            return Err(format!(
                "turning stock sections end at z {z}, not at z_max_mm {}",
                self.z_max_mm
            ));
        }
        Ok(n)
    }
}

/// Lowest radius of the capsule (segment a-b, radius rn) on the line z = c,
/// or None if the capsule does not reach that z.
fn capsule_min_r(a: [f64; 2], b: [f64; 2], rn: f64, c: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    let mut take = |v: f64| best = Some(best.map_or(v, |b: f64| b.min(v)));
    for p in [a, b] {
        let dz = p[1] - c;
        if dz.abs() <= rn {
            take(p[0] - (rn * rn - dz * dz).max(0.).sqrt());
        }
    }
    // The capsule's straight side facing the axis: the segment shifted by
    // rn along the normal with a negative r component.
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]);
    if l > 0. {
        let mut n = [d[1] / l, -d[0] / l];
        if n[0] > 0. || (n[0] == 0. && n[1] > 0.) {
            n = [-n[0], -n[1]];
        }
        let (p, q) = (
            [a[0] + rn * n[0], a[1] + rn * n[1]],
            [b[0] + rn * n[0], b[1] + rn * n[1]],
        );
        if q[1] != p[1] {
            let t = (c - p[1]) / (q[1] - p[1]);
            if (0. ..=1.).contains(&t) {
                take(p[0] + t * (q[0] - p[0]));
            }
        } else if (p[1] - c).abs() <= 1e-12 {
            take(p[0].min(q[0]));
        }
    }
    best
}

/// The capsule's lowest point: (r, z).
fn capsule_lowest(a: [f64; 2], b: [f64; 2], rn: f64) -> [f64; 2] {
    // The segment point with the least r, shifted rn toward the axis.
    let p = if a[0] < b[0] {
        a
    } else if b[0] < a[0] {
        b
    } else {
        [a[0], (a[1] + b[1]) / 2.]
    };
    [p[0] - rn, p[1]]
}

/// Rounding of the swept regions' corners (mm): regions this close touch.
const HAIR: f64 = 1e-9;

/// Floating point noise at lathe sizes (mm): a point worked out in two ways
/// comes out this close.
const NOISE: f64 = 1e-11;

/// A convex region of (z, r) points the cutting face certainly swept.
///
/// What is worked out from it goes into the stock, and must have the same
/// digits for the same cut. But a point on an edge's line, found from the
/// edge's ends, has the digits of both, and how far an edge certainly
/// reaches is the size tolerance's to say. So each side goes by the points
/// it is `drawn` with: the same whatever the tolerance.
#[derive(Clone, Debug)]
pub(crate) struct Region {
    points: Vec<[f64; 2]>,
    /// For each side, from a point to the next, two points of its line.
    lines: Vec<[[f64; 2]; 2]>,
}

impl From<Vec<[f64; 2]>> for Region {
    /// A region drawn as it is.
    fn from(points: Vec<[f64; 2]>) -> Self {
        let points = one_of_each(points);
        let n = points.len();
        let lines = (0..n).map(|i| [points[i], points[(i + 1) % n]]).collect();
        Self { points, lines }
    }
}

/// A convex polygon's points, those within noise of the one before taken as
/// that one.
fn one_of_each(mut points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    for i in 1..points.len() {
        if same(points[i], points[i - 1]) {
            points[i] = points[i - 1];
        }
    }
    let first = points.first().copied();
    if let (Some(first), Some(last)) = (first, points.last_mut())
        && same(first, *last)
    {
        *last = first;
    }
    points
}

fn same(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() <= NOISE && (a[1] - b[1]).abs() <= NOISE
}

impl Region {
    /// The region of `points`, part of the one `drawn` (both convex
    /// polygons, the same way round): its corners and sides that are the
    /// drawn one's are taken from there.
    pub(crate) fn within(points: Vec<[f64; 2]>, drawn: Vec<[f64; 2]>) -> Self {
        if points == drawn {
            return points.into();
        }
        let drawn = one_of_each(drawn);
        let m = drawn.len();
        let points: Vec<[f64; 2]> = points
            .into_iter()
            .map(|p| drawn.iter().copied().find(|d| same(p, *d)).unwrap_or(p))
            .collect();
        let n = points.len();
        let lines = (0..n)
            .map(|i| {
                let ends = [points[i], points[(i + 1) % n]];
                (0..m)
                    .map(|k| [drawn[k], drawn[(k + 1) % m]])
                    .find(|[a, b]| {
                        let d = [b[0] - a[0], b[1] - a[1]];
                        let l = d[0].hypot(d[1]);
                        l > 1e-6
                            && ends.iter().all(|x| {
                                let e = [x[0] - a[0], x[1] - a[1]];
                                let off = (d[0] * e[1] - d[1] * e[0]) / l;
                                let at = (d[0] * e[0] + d[1] * e[1]) / l;
                                off.abs() <= NOISE && at >= -NOISE && at <= l + NOISE
                            })
                    })
                    .unwrap_or(ends)
            })
            .collect();
        Self { points, lines }
    }

    pub(crate) fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// Its least and greatest z.
    fn reach(&self) -> [f64; 2] {
        self.points
            .iter()
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], p| {
                [l.min(p[0]), h.max(p[0])]
            })
    }

    /// Its sides: the ends of each, and the points its line goes by.
    fn sides(&self) -> impl Iterator<Item = ([[f64; 2]; 2], [[f64; 2]; 2])> {
        let n = self.points.len();
        self.lines
            .iter()
            .enumerate()
            .map(move |(i, line)| ([self.points[i], self.points[(i + 1) % n]], *line))
    }

    /// Its lowest and highest radius at z (None: it does not reach it).
    fn column(&self, z: f64) -> Option<[f64; 2]> {
        let mut out: Option<[f64; 2]> = None;
        for ([p, q], [s, t]) in self.sides() {
            if z < p[0].min(q[0]) - NOISE || z > p[0].max(q[0]) + NOISE {
                continue;
            }
            let [a, b] = if (q[0] - p[0]).abs() <= NOISE {
                [p[1].min(q[1]), p[1].max(q[1])]
            } else {
                let z = z.clamp(s[0].min(t[0]), s[0].max(t[0]));
                [s[1] + (z - s[0]) / (t[0] - s[0]) * (t[1] - s[1]); 2]
            };
            out = Some(out.map_or([a, b], |o| [o[0].min(a), o[1].max(b)]));
        }
        out
    }
}

/// Space the cutting face certainly swept on one step (`TurnStock::hold_up`).
pub(crate) enum Swept {
    /// A nose: the ends (r, z) of the line its centre moved along, and the
    /// radius about it.
    Nose([f64; 2], [f64; 2], f64),
    Region(Region),
}

impl Swept {
    /// Its lowest and highest radius at z (None: it does not reach it).
    fn column(&self, z: f64) -> Option<[f64; 2]> {
        match self {
            Swept::Nose(a, b, rn) => {
                let low = capsule_min_r(*a, *b, *rn, z)?;
                let high = -capsule_min_r([-a[0], a[1]], [-b[0], b[1]], *rn, z)?;
                Some([low, high])
            }
            Swept::Region(region) => {
                let [lo, hi] = region.reach();
                (z >= lo - HAIR && z <= hi + HAIR)
                    .then(|| region.column(z.clamp(lo, hi)))
                    .flatten()
            }
        }
    }
}

/// A straight piece of a path: its ends (r, z), and how far the path may be
/// off it.
type PathPiece = ([f64; 2], [f64; 2], f64);

/// The straight pieces of a nose centre's path along `curve` (an XZ line or
/// arc, x = radius), its points (r, z), each with how far the path may be
/// off it: a chord of an arc strays by its sagitta, and `slack` is the
/// caller's (`TurnStock::preview_within`).
fn path_pieces(curve: &Curve, tolerance: f64, slack: f64) -> Result<Vec<PathPiece>, String> {
    let rz = |p: Vec3| [p[0], p[2]];
    match *curve {
        Curve::Line { start, end } => Ok(vec![(rz(start), rz(end), slack)]),
        Curve::Arc {
            start,
            center,
            plane: Plane::Xz,
            sweep_rad,
            ..
        } => {
            // XZ arcs (G18): angles from +Z toward +X.
            let c = rz(center);
            let s = rz(start);
            let radius = (s[0] - c[0]).hypot(s[1] - c[1]);
            let a0 = (s[0] - c[0]).atan2(s[1] - c[1]);
            // Chords within `tolerance` of the arc: a chord over the
            // angle θ strays r(1 - cos(θ/2)) <= rθ²/8.
            let n = ((sweep_rad.abs() * (radius / (8. * tolerance.max(1e-6))).sqrt()).ceil()
                as usize)
                // A multi-turn arc must not collapse to a chord whose
                // cosine-based sagitta aliases one or more full circles.
                .max((sweep_rad.abs() / std::f64::consts::PI).ceil() as usize)
                .clamp(1, 4096);
            let sag = radius * (1. - (sweep_rad.abs() / (2. * n as f64)).cos()) + slack;
            let point = |k: usize| {
                let a = a0 + sweep_rad * k as f64 / n as f64;
                [c[0] + radius * a.sin(), c[1] + radius * a.cos()]
            };
            Ok((0..n).map(|k| (point(k), point(k + 1), sag)).collect())
        }
        _ => Err("turning moves are lines and arcs in the XZ plane".into()),
    }
}

/// What a nose of radius `rn` certainly sweeps along `curve`: the pieces
/// `TurnStock::preview_within` lowers a bin's bound by.
pub(crate) fn swept_by_nose(
    curve: &Curve,
    rn: f64,
    tolerance: f64,
    slack: f64,
) -> Result<Vec<Swept>, String> {
    Ok(path_pieces(curve, tolerance, slack)?
        .into_iter()
        .filter(|(.., off)| *off <= rn)
        .map(|(a, b, off)| Swept::Nose(a, b, rn - off))
        .collect())
}

impl TurnStock {
    pub fn new(spec: TurnStockSpec) -> Result<Self, String> {
        let n = spec.validate()?;
        let cell = TurnCell {
            outer: RadiusBounds {
                lower_mm: spec.outer_radius_mm,
                upper_mm: spec.outer_radius_mm,
            },
            inner: RadiusBounds {
                lower_mm: spec.bore_radius_mm,
                upper_mm: spec.bore_radius_mm,
            },
        };
        let mut stock = Self {
            cells: vec![cell; n],
            spec,
            generation: 0,
            rings: vec![],
            nose_rings: vec![],
        };
        // Declared sections (#418): each bin holds the bounds of every
        // section it shares length with (both bounds hold for every z of
        // the bin). Sections on the stock's own bins come back exactly;
        // others are widened to the bin, never narrowed.
        let mut first = 0;
        let cells = if stock.spec.sections.is_empty() { 0 } else { n };
        for i in 0..cells {
            let [za, zb] = stock.bin(i);
            let sections = &stock.spec.sections;
            while first + 1 < sections.len() && sections[first].z_mm[1] <= za + JOIN {
                first += 1;
            }
            let mut bounds: Option<TurnCell> = None;
            for s in sections[first..]
                .iter()
                .take_while(|s| s.z_mm[0] < zb - JOIN)
            {
                let (o, b) = (s.outer_mm, s.inner_mm);
                bounds = Some(match bounds {
                    None => TurnCell {
                        outer: RadiusBounds {
                            lower_mm: o[0],
                            upper_mm: o[1],
                        },
                        inner: RadiusBounds {
                            lower_mm: b[0],
                            upper_mm: b[1],
                        },
                    },
                    Some(c) => TurnCell {
                        outer: RadiusBounds {
                            lower_mm: c.outer.lower_mm.min(o[0]),
                            upper_mm: c.outer.upper_mm.max(o[1]),
                        },
                        inner: RadiusBounds {
                            lower_mm: c.inner.lower_mm.min(b[0]),
                            upper_mm: c.inner.upper_mm.max(b[1]),
                        },
                    },
                });
            }
            stock.cells[i] = bounds.ok_or("turning stock sections leave a cell without one")?;
        }
        Ok(stock)
    }

    /// This stock as the stock of the next chucking (#418): moved along the
    /// axis by `z_shift_mm`, and turned end for end first when `reversed`
    /// (z becomes `z_shift_mm - z`: the part taken out, turned around and
    /// put back; a rigid move that keeps the spindle axis). The ends with
    /// no material left are dropped, so the new stock ends where material
    /// may remain. Removed rings (face grooves) are not carried: the radius
    /// bounds count them as possible material, as they did.
    ///
    /// On the same cell length the new stock's bins are this stock's cells,
    /// exactly, wherever the two grids line up (always when not reversed;
    /// reversed, unless a last cell shorter than the others still holds
    /// material); otherwise each bin holds the bounds of the cells it
    /// overlaps, which is the same stock known less sharply.
    pub fn carried(&self, reversed: bool, z_shift_mm: f64) -> Result<TurnStockSpec, String> {
        if !z_shift_mm.is_finite() {
            return Err("z_shift_mm must be finite".into());
        }
        let holds = |c: &TurnCell| c.outer.upper_mm > c.inner.lower_mm;
        let (Some(first), Some(last)) = (
            self.cells.iter().position(holds),
            self.cells.iter().rposition(holds),
        ) else {
            return Err("the stock has no material left to carry to another setup".into());
        };
        // One expression per boundary, so neighbours share their ends
        // exactly.
        let boundary = |k: usize| {
            let z = if k > last {
                self.bin(last)[1]
            } else {
                self.bin(k)[0]
            };
            if reversed {
                z_shift_mm - z
            } else {
                z + z_shift_mm
            }
        };
        let mut sections: Vec<TurnStockSection> = vec![];
        let cells: Box<dyn Iterator<Item = usize>> = if reversed {
            Box::new((first..=last).rev())
        } else {
            Box::new(first..=last)
        };
        for i in cells {
            let c = self.cells[i];
            let (a, b) = if reversed {
                (boundary(i + 1), boundary(i))
            } else {
                (boundary(i), boundary(i + 1))
            };
            let (outer_mm, inner_mm) = (
                [c.outer.lower_mm, c.outer.upper_mm],
                [c.inner.lower_mm, c.inner.upper_mm],
            );
            match sections.last_mut() {
                // A run of equal cells is one section.
                Some(s) if s.outer_mm == outer_mm && s.inner_mm == inner_mm => s.z_mm[1] = b,
                _ => sections.push(TurnStockSection {
                    z_mm: [a, b],
                    outer_mm,
                    inner_mm,
                }),
            }
        }
        let radii = || sections.iter().flat_map(|s| [s.outer_mm, s.inner_mm]);
        let spec = TurnStockSpec {
            version: 1,
            units: "mm".into(),
            z_min_mm: sections[0].z_mm[0],
            z_max_mm: sections[sections.len() - 1].z_mm[1],
            outer_radius_mm: radii().map(|b| b[1]).fold(0., f64::max),
            bore_radius_mm: radii().map(|b| b[0]).fold(f64::INFINITY, f64::min),
            cell_mm: self.spec.cell_mm,
            max_cells: self.spec.max_cells,
            sections,
        };
        spec.validate()?;
        Ok(spec)
    }
    pub fn spec(&self) -> &TurnStockSpec {
        &self.spec
    }
    pub fn cells(&self) -> &[TurnCell] {
        &self.cells
    }
    pub fn generation(&self) -> u64 {
        self.generation
    }
    fn bin_index(&self, z: f64) -> usize {
        (((z - self.spec.z_min_mm) / self.spec.cell_mm)
            .floor()
            .max(0.) as usize)
            .min(self.cells.len() - 1)
    }

    /// The Z range of bin i.
    pub fn bin(&self, i: usize) -> [f64; 2] {
        let z0 = self.spec.z_min_mm + i as f64 * self.spec.cell_mm;
        [z0, (z0 + self.spec.cell_mm).min(self.spec.z_max_mm)]
    }
    /// Removed and remaining volume bounds (mm³).
    pub fn volume(&self) -> [f64; 2] {
        let mut v = [0.; 2];
        let pi = std::f64::consts::PI;
        for (i, c) in self.cells.iter().enumerate() {
            let [z0, z1] = self.bin(i);
            let h = z1 - z0;
            let area = |outer: f64, inner: f64| pi * (outer.max(inner).powi(2) - inner.powi(2)) * h;
            v[0] += area(c.outer.lower_mm, c.inner.upper_mm);
            v[1] += area(c.outer.upper_mm, c.inner.lower_mm);
        }
        // Remove the intersection of each disjoint ring with each bound's
        // annulus. This also counts an interior face groove in a bin whose
        // lower OD is zero because the nose faced only part of it.
        for ring in &self.rings {
            let first = self.bin_index(ring[0]).saturating_sub(1);
            let last = (self.bin_index(ring[1]) + 2).min(self.cells.len());
            for (i, c) in self.cells.iter().enumerate().take(last).skip(first) {
                let [z0, z1] = self.bin(i);
                let h = z1.min(ring[1]) - z0.max(ring[0]);
                for (bound, (inner, outer)) in v.iter_mut().zip([
                    (c.inner.upper_mm, c.outer.lower_mm),
                    (c.inner.lower_mm, c.outer.upper_mm),
                ]) {
                    let a = ring[2].max(inner);
                    let b = ring[3].min(outer);
                    if b > a && h > 0. {
                        *bound -= pi * (b * b - a * a) * h;
                    }
                }
            }
        }
        [v[0].max(0.), v[1].max(0.)]
    }
    /// The cell changes of a convex polygon (in (u, v) = (z, r): the region
    /// an insert sweeps along a straight move) cutting the `side` surface:
    /// within each z bin, material beyond the polygon's near boundary (its
    /// lowest r outside, highest r inside) may be gone, and is certainly
    /// gone where the polygon spans the whole bin. `excess`: how far the
    /// polygon may stand outside the true tool (its circumscribed nose), kept
    /// out of the certain removal. Not applied.
    pub fn preview_polygon(
        &self,
        polygon: &[[f64; 2]],
        side: TurnSide,
        excess: f64,
    ) -> Vec<TurnChange> {
        let flip = |v: f64| match side {
            TurnSide::Outer => v,
            TurnSide::Inner => -v,
        };
        let poly: Vec<[f64; 2]> = polygon.iter().map(|p| [p[0], flip(p[1])]).collect();
        let (lo, hi) = poly
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
                (l.min(p[0]), h.max(p[0]))
            });
        // The polygon's lowest (flipped) radius at z.
        let lowest = |z: f64| -> Option<f64> {
            let n = poly.len();
            let mut best: Option<f64> = None;
            for i in 0..n {
                let (p, q) = (poly[i], poly[(i + 1) % n]);
                let (a, b) = (p[0].min(q[0]), p[0].max(q[0]));
                if z < a || z > b {
                    continue;
                }
                let v = if q[0] == p[0] {
                    p[1].min(q[1])
                } else {
                    p[1] + (z - p[0]) / (q[0] - p[0]) * (q[1] - p[1])
                };
                best = Some(best.map_or(v, |x: f64| x.min(v)));
            }
            best
        };
        let cell = self.spec.cell_mm;
        let first = (((lo - self.spec.z_min_mm) / cell).floor().max(0.)) as usize;
        let last = ((((hi - self.spec.z_min_mm) / cell).floor()) as usize)
            .min(self.cells.len().saturating_sub(1));
        let mut changes = vec![];
        if !(lo.is_finite() && hi.is_finite()) || hi < self.spec.z_min_mm || lo > self.spec.z_max_mm
        {
            return changes;
        }
        for i in first..=last {
            let cell_now = self.cells[i];
            let [za, zb] = self.bin(i);
            if zb <= lo || za >= hi {
                continue;
            }
            // Least over the bin (the lower boundary is convex: at a vertex
            // or an end), greatest at an end.
            let samples = [za.max(lo), zb.min(hi)]
                .into_iter()
                .chain(poly.iter().map(|p| p[0]).filter(|z| *z > za && *z < zb));
            let low = samples.filter_map(lowest).fold(f64::INFINITY, f64::min);
            if !low.is_finite() {
                continue;
            }
            let covers = lo <= za && hi >= zb;
            let high = if covers {
                lowest(za).zip(lowest(zb)).map(|(a, b)| a.max(b) + excess)
            } else {
                None
            };
            let mut after = cell_now;
            match side {
                TurnSide::Outer => {
                    let floor = cell_now.inner.lower_mm;
                    after.outer.lower_mm = after.outer.lower_mm.min(low.max(floor));
                    if let Some(high) = high {
                        after.outer.upper_mm = after.outer.upper_mm.min(high.max(floor));
                    }
                }
                TurnSide::Inner => {
                    let ceiling = cell_now.outer.upper_mm;
                    after.inner.upper_mm = after.inner.upper_mm.max((-low).min(ceiling));
                    if let Some(high) = high {
                        after.inner.lower_mm = after.inner.lower_mm.max((-high).min(ceiling));
                    }
                }
            }
            if after.outer.upper_mm < after.outer.lower_mm {
                after.outer.lower_mm = after.outer.upper_mm;
            }
            if after.inner.lower_mm > after.inner.upper_mm {
                after.inner.upper_mm = after.inner.lower_mm;
            }
            if after != cell_now {
                changes.push(TurnChange {
                    index: i,
                    before: cell_now,
                    after,
                });
            }
        }
        changes
    }

    /// Append the uncovered parts of a certain removal, keeping old move deltas valid.
    pub fn remove_ring(&mut self, z: [f64; 2], r: [f64; 2]) {
        // Within the stock's extent.
        let z = [z[0].max(self.spec.z_min_mm), z[1].min(self.spec.z_max_mm)];
        let r = [r[0].max(0.), r[1].min(self.spec.outer_radius_mm)];
        if !(z[1] > z[0] && r[1] > r[0]) {
            return;
        }
        // Keep the stored rings disjoint: add only the parts not covered.
        let mut pieces = vec![[z[0], z[1], r[0], r[1]]];
        for ring in &self.rings {
            if ring[1] <= z[0] || ring[0] >= z[1] || ring[3] <= r[0] || ring[2] >= r[1] {
                continue;
            }
            let mut next = vec![];
            for p in pieces {
                let (iz0, iz1) = (p[0].max(ring[0]), p[1].min(ring[1]));
                let (ir0, ir1) = (p[2].max(ring[2]), p[3].min(ring[3]));
                if iz1 <= iz0 || ir1 <= ir0 {
                    next.push(p);
                    continue;
                }
                // Up to four pieces of p outside the overlap.
                for q in [
                    [p[0], iz0, p[2], p[3]],
                    [iz1, p[1], p[2], p[3]],
                    [iz0, iz1, p[2], ir0],
                    [iz0, iz1, ir1, p[3]],
                ] {
                    if q[1] > q[0] && q[3] > q[2] {
                        next.push(q);
                    }
                }
            }
            if next.is_empty() {
                return;
            }
            pieces = next;
        }
        self.rings.extend(pieces);
        self.generation += 1;
    }
    pub fn rings(&self) -> &[[f64; 4]] {
        &self.rings
    }

    pub fn nose_rings(&self) -> &[[f64; 4]] {
        &self.nose_rings
    }

    /// Keep evidence from a cut separately from face-groove removals: the
    /// swept rectangle refines a bin's possible OD or bore without changing
    /// either whole-bin volume bound.
    pub(crate) fn record_nose_ring(&mut self, r: [f64; 4]) {
        if !self
            .nose_rings
            .iter()
            .any(|h| h[0] <= r[0] && h[1] >= r[1] && h[2] <= r[2] && h[3] >= r[3])
        {
            self.nose_rings.push(r);
            self.generation += 1;
        }
    }

    /// Area certainly removed in a face groove's axial/radial section.
    pub(crate) fn removed_area(&self, rect: [f64; 4]) -> f64 {
        let clipped: Vec<_> = self
            .rings
            .iter()
            .chain(&self.nose_rings)
            .filter_map(|r| {
                let p = [
                    r[0].max(rect[0]),
                    r[1].min(rect[1]),
                    r[2].max(rect[2]),
                    r[3].min(rect[3]),
                ];
                (p[0] < p[1] && p[2] < p[3]).then_some(p)
            })
            .collect();
        let mut cuts: Vec<_> = clipped.iter().flat_map(|r| [r[0], r[1]]).collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        // In each axial slice count overlapping radial intervals only once.
        let mut area = 0.;
        for z in cuts.windows(2) {
            let mut bands: Vec<_> = clipped
                .iter()
                .filter(|r| r[0] <= z[0] && r[1] >= z[1])
                .map(|r| [r[2], r[3]])
                .collect();
            bands.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let mut end = rect[2];
            for [a, b] in bands {
                area += (b - a.max(end)).max(0.) * (z[1] - z[0]);
                end = end.max(b);
            }
        }
        area
    }

    /// The rings an outside nose moving along a straight `curve` certainly
    /// clears in the bins its swept capsule covers only in part (#509).
    /// A bin's radius bounds hold for its whole length, so such a bin keeps
    /// its outer upper bound: a wall posted a rounding short of a bin
    /// boundary (an inch word, 0.001 mm) left the whole bin counted at the
    /// height of the sliver beside it. Over the covered part `[p, q]` of
    /// the bin a rectangle is inside the shrunk swept nose if both radial
    /// endpoints at each end of the interval lie in the capsule. The
    /// capsule is convex, so it contains their convex hull. Intersect
    /// the two endpoint radial ranges before crediting the removal.
    pub fn line_rings(&self, curve: &Curve, rn: f64, side: TurnSide, slack: f64) -> Vec<[f64; 4]> {
        let (Curve::Line { start, end }, TurnSide::Outer) = (curve, side) else {
            return vec![];
        };
        if !(rn.is_finite() && slack.is_finite() && slack >= 0. && slack < rn) {
            return vec![];
        }
        let shrunk = rn - slack;
        let (a, b) = ([start[0], start[2]], [end[0], end[2]]);
        if !a.iter().chain(&b).all(|v| v.is_finite()) {
            return vec![];
        }
        // Kept a hair inside the capsule's ends, where its lower boundary
        // is exactly defined (and certainly cut).
        let inset = 1e-9;
        let (zlo, zhi) = (
            a[1].min(b[1]) - shrunk + inset,
            a[1].max(b[1]) + shrunk - inset,
        );
        if zhi <= zlo || zhi <= self.spec.z_min_mm || zlo >= self.spec.z_max_mm {
            return vec![];
        }
        let mut rings = vec![];
        let mut ends = vec![self.bin_index(zlo)];
        if self.bin_index(zhi) != ends[0] {
            ends.push(self.bin_index(zhi));
        }
        for i in ends {
            let [za, zb] = self.bin(i);
            let (p, q) = (za.max(zlo), zb.min(zhi));
            // Spanned whole: the cell's bounds already hold it.
            if q <= p || (p == za && q == zb) {
                continue;
            }
            let bounds = |z| {
                let lo = capsule_min_r(a, b, shrunk, z)?;
                let hi = -capsule_min_r([-a[0], a[1]], [-b[0], b[1]], shrunk, z)?;
                Some((lo, hi))
            };
            if let (Some((lp, hp)), Some((lq, hq))) = (bounds(p), bounds(q)) {
                let floor = lp.max(lq).max(self.cells[i].outer.lower_mm);
                let ceiling = hp.min(hq).min(self.cells[i].outer.upper_mm);
                if floor < ceiling {
                    rings.push([p, q, floor, ceiling]);
                }
            }
        }
        rings
    }

    /// The rings a convex `region` of (z, r) points, everywhere swept by the
    /// cutting face, certainly clears on the `side` it cuts in the bins it
    /// covers only in part (#252): what a move that ends inside a bin cut
    /// there, whatever edge cut it. Rectangles inside the region (all four
    /// corners are, and it is convex), in steps under its curved end: at
    /// most `STEPS` a bin, between corners of the region. Only those that
    /// open the bin's surface as it is known now (`surface`): material the
    /// region did not reach still stands beyond it. The same in the bins
    /// `held`, which keep their old bound though the region spans them
    /// (`hold_up`): beside the overhang it left there, the bin is open.
    pub(crate) fn opened_rings(
        &self,
        region: &Region,
        side: TurnSide,
        held: &[usize],
    ) -> Vec<[f64; 4]> {
        const STEPS: usize = 8;
        // Kept a hair inside the region, whose corners are rounded values.
        const INSET: f64 = 1e-9;
        // Where an edge comes through the bin's surface, a step begins: at
        // a radius this far beyond it (so the step is through it for
        // certain).
        const BEYOND: f64 = 1e-4;
        let points = region.points();
        if points.len() < 3 || !points.iter().flatten().all(|v| v.is_finite()) {
            return vec![];
        }
        let [lo, hi] = region.reach();
        if hi <= self.spec.z_min_mm || lo >= self.spec.z_max_mm {
            return vec![];
        }
        let ends = [self.bin_index(lo), self.bin_index(hi)];
        let mut bins = ends.to_vec();
        bins.extend(held.iter().filter(|i| (ends[0]..ends[1]).contains(*i)));
        bins.sort_unstable();
        bins.dedup();
        let mut rings = vec![];
        for i in bins {
            let [za, zb] = self.bin(i);
            let (p, q) = (za.max(lo + INSET), zb.min(hi - INSET));
            // Spanned whole, and no overhang left in it: the cell's bounds
            // already hold it.
            if q <= p || (p == za && q == zb && !held.contains(&i)) {
                continue;
            }
            let cell = self.cells[i];
            let mut now = vec![];
            self.bin_surface(i, side, &self.rings_of(i), &mut now);
            let level = match side {
                TurnSide::Outer => cell.outer.upper_mm + BEYOND,
                TurnSide::Inner => cell.inner.lower_mm - BEYOND,
            };
            // (Corners past the surface make no step: how far an edge goes
            // on there is not this cut's.)
            let beyond = |r: f64| match side {
                TurnSide::Outer => r > level,
                TurnSide::Inner => r < level,
            };
            let mut cuts: Vec<f64> = points
                .iter()
                .filter(|v| !beyond(v[1]))
                .map(|v| v[0])
                .chain([0.25, 0.5, 0.75].map(|k| p + k * (q - p)))
                .filter(|z| *z > p && *z < q)
                .chain([p, q])
                .collect();
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            let last = cuts.len() - 1;
            let steps = last.min(STEPS);
            let mut picked: Vec<f64> = (0..=steps).map(|k| cuts[k * last / steps]).collect();
            for ([a, b], [s, t]) in region.sides() {
                if (a[1] - level) * (b[1] - level) < 0. {
                    let z = s[0] + (level - s[1]) / (t[1] - s[1]) * (t[0] - s[0]);
                    if z > p && z < q {
                        picked.push(z);
                    }
                }
            }
            picked.sort_by(f64::total_cmp);
            picked.dedup();
            for w in picked.windows(2) {
                let (s, t) = (w[0], w[1]);
                let (Some(a), Some(b)) = (region.column(s), region.column(t)) else {
                    continue;
                };
                let (low, high) = (a[0].max(b[0]) + INSET, a[1].min(b[1]) - INSET);
                // As far as the bin's own bound: beyond it nothing stands.
                let (low, high) = match side {
                    TurnSide::Outer => {
                        (low.max(cell.outer.lower_mm), high.min(cell.outer.upper_mm))
                    }
                    // (From the axis itself, where the region reaches it.)
                    TurnSide::Inner => (
                        if low <= INSET {
                            0.
                        } else {
                            low.max(cell.inner.lower_mm)
                        },
                        high.min(cell.inner.upper_mm),
                    ),
                };
                let opens = now.iter().any(|&[z0, z1, r]| {
                    z0 < t
                        && z1 > s
                        && match side {
                            TurnSide::Outer => low < r && high >= r,
                            TurnSide::Inner => low <= r && high > r,
                        }
                });
                if low < high && opens {
                    rings.push([s, t, low, high]);
                }
            }
        }
        rings
    }

    /// Give back to each bin what a step's cutting face did not clear in it.
    ///
    /// The previews lower a bin's bound to the bottom of what the face
    /// swept, as if everything above that were gone. It is, but for what an
    /// edge past square leaves: a major edge at a 95 degree side angle leans
    /// back from the nose, so where the nose spans a bin in front of it the
    /// bar still hangs over the nose, against the wall the pass stopped at.
    /// That overhang was missing from the stock, and whatever reached it
    /// next was admitted.
    ///
    /// So a bin is lowered from its old bound (`before`; in a bore: raised)
    /// only through regions that hold its whole length, each going on from
    /// what is open already: those `swept` on this step, and what earlier
    /// steps cleared under an overhang. Each region is convex: it holds,
    /// over the whole bin, the radii it has at both of the bin's ends. A bin
    /// left with an overhang is returned: what was opened beside that is
    /// recorded within it (`opened_rings`), and here what this step cleared
    /// under it, over the bin's whole length. The overhang goes with a later
    /// cut, and the bin is then as low as all of them left it: a shoulder
    /// faced up to a corner the nose rolls round is cleared by two moves,
    /// neither of which reaches through the bar's surface from its root.
    pub(crate) fn hold_up(
        &mut self,
        before: &[TurnCell],
        side: TurnSide,
        swept: &[Swept],
    ) -> Vec<usize> {
        // Mirrored for a bore: material is then below what is open on both
        // sides.
        let up = |c: &TurnCell| match side {
            TurnSide::Outer => c.outer.upper_mm,
            TurnSide::Inner => -c.inner.lower_mm,
        };
        let mirrored = |[low, high]: [f64; 2]| match side {
            TurnSide::Outer => [low, high],
            TurnSide::Inner => [-high, -low],
        };
        let mut held = vec![];
        let mut under = vec![];
        for (i, was) in before.iter().enumerate().take(self.cells.len()) {
            let (old, new) = (up(was), up(&self.cells[i]));
            if new >= old - NOISE {
                // Nothing taken: the same surface, worked out again.
                match side {
                    TurnSide::Outer => self.cells[i].outer.upper_mm = was.outer.upper_mm,
                    TurnSide::Inner => self.cells[i].inner.lower_mm = was.inner.lower_mm,
                }
                continue;
            }
            let [za, zb] = self.bin(i);
            let mut spans: Vec<[f64; 2]> = swept
                .iter()
                .filter_map(|region| {
                    let (a, b) = (region.column(za)?, region.column(zb)?);
                    Some([a[0].max(b[0]), a[1].min(b[1])])
                })
                .chain(
                    self.nose_rings
                        .iter()
                        .filter(|r| r[0] <= za && r[1] >= zb)
                        .map(|r| [r[2], r[3]]),
                )
                .filter(|s| s[1] > s[0])
                .map(mirrored)
                .collect();
            // Highest first: once one does not reach what is open, no later
            // one does.
            spans.sort_by(|a, b| b[1].total_cmp(&a[1]));
            let reaches = |s: &[f64; 2], top: f64| s[1] >= top - HAIR;
            let mut top = old;
            for s in spans.iter().filter(|s| s[0] < old) {
                if !reaches(s, top) {
                    break;
                }
                if s[0] < top - NOISE {
                    top = s[0];
                }
            }
            // A floor an earlier step left under the overhang is the same
            // number it would be had there been no overhang.
            let known = self
                .nose_rings
                .iter()
                .filter(|r| r[0] <= za && r[1] >= zb)
                .map(|r| mirrored([r[2], r[3]])[0])
                .find(|low| (low - top).abs() <= NOISE);
            if let Some(low) = known {
                top = low.min(old);
            }
            let cell = &mut self.cells[i];
            match side {
                TurnSide::Outer => {
                    top = top.max(cell.inner.lower_mm);
                    cell.outer.upper_mm = top;
                    cell.outer.lower_mm = cell.outer.lower_mm.min(top);
                }
                TurnSide::Inner => {
                    top = top.max(-cell.outer.upper_mm);
                    cell.inner.lower_mm = if top == old { was.inner.lower_mm } else { -top };
                    cell.inner.upper_mm = cell.inner.upper_mm.max(cell.inner.lower_mm);
                }
            }
            if top <= new + HAIR {
                continue;
            }
            held.push(i);
            // The rest of the spans, those that touch as one.
            let mut free: Vec<[f64; 2]> = vec![];
            for s in spans.iter().filter(|s| !reaches(s, top)) {
                match free.last_mut() {
                    Some(last) if s[1] >= last[0] - HAIR => {
                        if s[0] < last[0] - NOISE {
                            last[0] = s[0];
                        }
                    }
                    _ => free.push(*s),
                }
            }
            let (least, most) = match side {
                TurnSide::Outer => (cell.outer.lower_mm.max(0.), cell.outer.upper_mm),
                TurnSide::Inner => (0., cell.inner.upper_mm),
            };
            for [low, high] in free.into_iter().map(mirrored) {
                let (low, high) = (low.max(least), high.min(most));
                if low < high {
                    under.push([za, zb, low, high]);
                }
            }
        }
        for ring in under {
            self.record_nose_ring(ring);
        }
        held
    }

    /// The removed rings that meet bin `i`.
    fn rings_of(&self, i: usize) -> Vec<[f64; 4]> {
        let [za, zb] = self.bin(i);
        self.rings
            .iter()
            .chain(&self.nose_rings)
            .filter(|r| r[1] > za && r[0] < zb)
            .copied()
            .collect()
    }

    /// Bin `i`'s surface on `side` (see `surface`), `here` the removed rings
    /// that meet it: its pieces `[z0, z1, r]` in order, added to `pieces`.
    fn bin_surface(&self, i: usize, side: TurnSide, here: &[[f64; 4]], pieces: &mut Vec<[f64; 3]>) {
        let (c, [za, zb]) = (self.cells[i], self.bin(i));
        let bound = match side {
            TurnSide::Outer => c.outer.upper_mm,
            TurnSide::Inner => c.inner.lower_mm,
        };
        // The surface at a bound, where material lies between the two.
        let value = |r: f64| match side {
            TurnSide::Outer if r > c.inner.lower_mm => r,
            TurnSide::Outer => 0.,
            TurnSide::Inner if r < c.outer.upper_mm => r,
            TurnSide::Inner => Self::OPEN,
        };
        if here.is_empty() {
            pieces.push([za, zb, value(bound)]);
            return;
        }
        let mut cuts = vec![za, zb];
        cuts.extend(
            here.iter()
                .flat_map(|r| [r[0], r[1]])
                .filter(|z| *z > za && *z < zb),
        );
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        for w in cuts.windows(2) {
            let (s, t) = (w[0], w[1]);
            // On through every ring spanning [s, t] that reaches the
            // surface found so far (each step opens it: this ends).
            let mut at = bound;
            while let Some(next) = here
                .iter()
                .filter(|r| r[0] <= s && r[1] >= t)
                .find_map(|r| match side {
                    TurnSide::Outer => (r[2] < at && r[3] >= at).then_some(r[2]),
                    TurnSide::Inner => (r[2] <= at && r[3] > at).then_some(r[3]),
                })
            {
                at = next;
            }
            pieces.push([s, t, value(at)]);
        }
    }

    /// The radius of a bore where no material is left at all.
    pub(crate) const OPEN: f64 = 1e6;

    /// The stock's surface on `side` along z: pieces `[z0, z1, r]` tiling
    /// its length in order. Outside, the highest radius material may have (0
    /// where a bin holds none); inside, the radius the bore is certainly
    /// open to (`OPEN` where a bin holds no material). A bin's bound, opened
    /// within the bin where removed rings reach on from it (`line_rings`,
    /// `opened_rings`).
    fn surface(&self, side: TurnSide) -> Vec<[f64; 3]> {
        let mut pieces = vec![];
        let n = self.cells.len();
        let cell = self.spec.cell_mm;
        // The rings meeting each bin, by bin; one that a bin's bound has
        // passed opens nothing there any more.
        let mut meets: Vec<(usize, usize)> = vec![];
        let rings: Vec<_> = self.rings.iter().chain(&self.nose_rings).collect();
        for (k, r) in rings.iter().enumerate() {
            let first = ((r[0] - self.spec.z_min_mm) / cell).floor().max(0.) as usize;
            let last = (((r[1] - self.spec.z_min_mm) / cell).ceil().max(0.) as usize).min(n);
            for (i, c) in self.cells.iter().enumerate().take(last).skip(first) {
                let opens = match side {
                    TurnSide::Outer => r[2] < c.outer.upper_mm,
                    TurnSide::Inner => r[3] > c.inner.lower_mm,
                };
                if opens {
                    meets.push((i, k));
                }
            }
        }
        meets.sort_unstable();
        let mut m = 0;
        let mut here = vec![];
        for i in 0..n {
            let [za, zb] = self.bin(i);
            here.clear();
            while m < meets.len() && meets[m].0 == i {
                let r = *rings[meets[m].1];
                if r[1] > za && r[0] < zb {
                    here.push(r);
                }
                m += 1;
            }
            self.bin_surface(i, side, &here, &mut pieces);
        }
        pieces
    }

    /// The highest radius material may have along z, outside: `surface`.
    pub fn outer_top(&self) -> Vec<[f64; 3]> {
        self.surface(TurnSide::Outer)
    }

    /// The radius the bore is certainly open to along z: `surface`.
    pub fn inner_open(&self) -> Vec<[f64; 3]> {
        self.surface(TurnSide::Inner)
    }

    /// The cell changes that turn this stock into `after` (same spec), in
    /// ascending index order.
    pub fn changes_to(&self, after: &TurnStock) -> Vec<TurnChange> {
        self.cells
            .iter()
            .zip(&after.cells)
            .enumerate()
            .filter(|(_, (b, a))| b != a)
            .map(|(index, (&before, &after))| TurnChange {
                index,
                before,
                after,
            })
            .collect()
    }

    /// Apply one move's recorded change: its cells (each must match the
    /// current stock and only remove material) and the rings it removed.
    pub fn apply_move(&mut self, changes: &[TurnChange], rings: &[[f64; 4]]) -> Result<(), String> {
        self.apply_with_nose(changes, rings, &[])
    }

    pub(crate) fn apply_with_nose(
        &mut self,
        changes: &[TurnChange],
        rings: &[[f64; 4]],
        nose: &[[f64; 4]],
    ) -> Result<(), String> {
        for r in nose {
            let i = self.bin_index(r[0] + (r[1] - r[0]) / 2.);
            let i = (i.saturating_sub(1)..=(i + 1).min(self.cells.len() - 1))
                .find(|&j| {
                    let [a, b] = self.bin(j);
                    a <= r[0] && r[1] <= b
                })
                .ok_or("turning nose clearance must lie in one stock bin")?;
            // An emitted rectangle is confined to one bin and clear of what
            // is certainly solid there after this move: outside the outer
            // surface's lower radius, or (a cut in the bore, #252) within
            // the bore's upper radius. Validate before commit.
            let cell = changes
                .binary_search_by_key(&i, |c| c.index)
                .ok()
                .map_or(self.cells[i], |k| changes[k].after);
            if !(r.iter().all(|v| v.is_finite())
                && r[0] < r[1]
                && (r[2] >= cell.outer.lower_mm || r[3] <= cell.inner.upper_mm)
                && r[2] >= 0.
                && r[2] < r[3]
                && r[3] <= self.spec.outer_radius_mm)
            {
                return Err(
                    "turning nose clearance must lie in one stock bin outside its lower radius, or within its bore's upper radius"
                        .into(),
                );
            }
        }
        for r in rings {
            if !(r.iter().all(|v| v.is_finite()) && r[1] > r[0] && r[3] > r[2]) {
                return Err("turning stock ring must be a finite nonempty z/r range".into());
            }
        }
        // apply validates strict cell ordering and every change before any
        // cells are committed; rings must remain untouched if that fails.
        self.apply(changes)?;
        for r in rings {
            self.remove_ring([r[0], r[1]], [r[2], r[3]]);
        }
        for &r in nose {
            self.record_nose_ring(r);
        }
        Ok(())
    }

    /// Rebuild a stock from its parts (a checkpoint): every cell inside the
    /// stock's radial extent with ordered bounds.
    pub fn from_parts(
        spec: TurnStockSpec,
        cells: Vec<TurnCell>,
        rings: Vec<[f64; 4]>,
    ) -> Result<Self, String> {
        let mut stock = Self::new(spec)?;
        if cells.len() != stock.cells.len() || !cells.iter().all(|c| stock.cell_fits(*c)) {
            return Err("turning checkpoint cells do not fit the stock".into());
        }
        stock.cells = cells;
        for r in rings {
            if !(r.iter().all(|v| v.is_finite()) && r[1] > r[0] && r[3] > r[2]) {
                return Err("turning checkpoint ring must be a finite nonempty z/r range".into());
            }
            // Use the same disjoint union as live removal: even a valid
            // checkpoint range may overlap another or extend past the stock.
            stock.remove_ring([r[0], r[1]], [r[2], r[3]]);
        }
        stock.generation = 0;
        Ok(stock)
    }

    /// The cell changes of a nose of radius `rn` moving along `curve` (an
    /// XZ line or arc, x = radius) cutting the `side` surface. Not applied.
    pub fn preview(
        &self,
        curve: &Curve,
        rn: f64,
        side: TurnSide,
        tolerance: f64,
    ) -> Result<Vec<TurnChange>, String> {
        self.preview_within(curve, rn, side, tolerance, 0.)
    }

    /// `preview` for a nose whose actual path stays within `slack` of
    /// `curve` (an arc read back with slightly different start and end
    /// radii, which a controller blends): the solid bound allows for the
    /// nose that much nearer, the removal only for what it cuts if that
    /// much farther.
    pub fn preview_within(
        &self,
        curve: &Curve,
        rn: f64,
        side: TurnSide,
        tolerance: f64,
        slack: f64,
    ) -> Result<Vec<TurnChange>, String> {
        if !(rn.is_finite() && rn >= 0.) {
            return Err("nose radius must be finite and not negative".into());
        }
        if !(slack.is_finite() && slack >= 0.) {
            return Err("path slack must be finite and not negative".into());
        }
        // Each with the swept radius used for each bound: the solid (lower)
        // bound uses the radius grown by how far the path may be off the
        // piece, the removal (upper) bound the shrunk one.
        let segments = path_pieces(curve, tolerance, slack)?;
        let flip = |p: [f64; 2]| match side {
            TurnSide::Outer => p,
            TurnSide::Inner => [-p[0], p[1]],
        };
        let mut changes = vec![];
        for (i, cell) in self.cells.iter().enumerate() {
            let [za, zb] = self.bin(i);
            let mut low = f64::INFINITY; // least swept radius within the bin
            let mut high = f64::INFINITY; // greatest, over z, of the swept boundary
            let mut covers = false;
            for &(a, b, sag) in &segments {
                let (a, b) = (flip(a), flip(b));
                let (zlo, zhi) = (a[1].min(b[1]), a[1].max(b[1]));
                let grown = rn + sag;
                if zhi + grown < za || zlo - grown > zb {
                    continue;
                }
                // Solid bound: the grown capsule's least radius in the bin.
                let lowest = capsule_lowest(a, b, grown);
                if (za..=zb).contains(&lowest[1]) {
                    low = low.min(lowest[0]);
                }
                for z in [za, zb] {
                    if let Some(r) = capsule_min_r(a, b, grown, z) {
                        low = low.min(r);
                    }
                }
                // Removal: the shrunk capsule must span the whole bin.
                // If the chord error exceeds the nose radius, even the chord
                // itself is not necessarily inside the true sweep. It can
                // bound possible removal, but cannot certify cleared stock.
                if sag > rn {
                    continue;
                }
                let shrunk = rn - sag;
                if let (Some(ra), Some(rb)) = (
                    capsule_min_r(a, b, shrunk, za),
                    capsule_min_r(a, b, shrunk, zb),
                ) {
                    high = high.min(ra.max(rb));
                    covers = true;
                }
            }
            if !low.is_finite() {
                continue;
            }
            let mut after = *cell;
            match side {
                TurnSide::Outer => {
                    let floor = cell.inner.lower_mm;
                    after.outer.lower_mm = after.outer.lower_mm.min(low.max(floor));
                    if covers {
                        after.outer.upper_mm = after.outer.upper_mm.min(high.max(floor));
                    }
                }
                TurnSide::Inner => {
                    // Mirrored: radii are negated.
                    let ceiling = cell.outer.upper_mm;
                    after.inner.upper_mm = after.inner.upper_mm.max((-low).min(ceiling));
                    if covers {
                        after.inner.lower_mm = after.inner.lower_mm.max((-high).min(ceiling));
                    }
                }
            }
            if after.outer.upper_mm < after.outer.lower_mm {
                after.outer.lower_mm = after.outer.upper_mm;
            }
            if after.inner.lower_mm > after.inner.upper_mm {
                after.inner.upper_mm = after.inner.lower_mm;
            }
            if after != *cell {
                changes.push(TurnChange {
                    index: i,
                    before: *cell,
                    after,
                });
            }
        }
        Ok(changes)
    }

    /// A thread cut between z0 and z1 down to `radius` (the thread's root):
    /// the crests stay, so only the solid (lower) outer bound drops.
    pub fn thread_cut(&self, z0: f64, z1: f64, radius: f64) -> Vec<TurnChange> {
        let (lo, hi) = (z0.min(z1), z0.max(z1));
        let mut changes = vec![];
        for (i, cell) in self.cells.iter().enumerate() {
            let [za, zb] = self.bin(i);
            if zb <= lo || za >= hi {
                continue;
            }
            let mut after = *cell;
            after.outer.lower_mm = after.outer.lower_mm.min(radius.max(cell.inner.lower_mm));
            if after != *cell {
                changes.push(TurnChange {
                    index: i,
                    before: *cell,
                    after,
                });
            }
        }
        changes
    }

    /// An internal thread cut between z0 and z1 out to `radius` (the
    /// thread's root): the crests stay, so only the bore's "may be opened"
    /// (upper) bound grows.
    pub fn thread_cut_inner(&self, z0: f64, z1: f64, radius: f64) -> Vec<TurnChange> {
        let (lo, hi) = (z0.min(z1), z0.max(z1));
        let mut changes = vec![];
        for (i, cell) in self.cells.iter().enumerate() {
            let [za, zb] = self.bin(i);
            if zb <= lo || za >= hi {
                continue;
            }
            let mut after = *cell;
            after.inner.upper_mm = after.inner.upper_mm.max(radius.min(cell.outer.upper_mm));
            if after != *cell {
                changes.push(TurnChange {
                    index: i,
                    before: *cell,
                    after,
                });
            }
        }
        changes
    }

    /// A drill of `radius` with a point `cone` long, its tip down to
    /// `tip_z`: the bore is the drill's radius where its full diameter has
    /// passed; in the point's cone it is opened at least to the cone's
    /// radius at the bin's lower end and at most to the drill's.
    pub fn drill(&self, tip_z: f64, radius: f64, cone: f64) -> Vec<TurnChange> {
        let mut changes = vec![];
        for (i, cell) in self.cells.iter().enumerate() {
            let [za, zb] = self.bin(i);
            if zb <= tip_z {
                continue;
            }
            let at = |z: f64| {
                if z < tip_z {
                    0.
                } else if cone <= 0. {
                    radius
                } else {
                    ((z - tip_z) / cone * radius).clamp(0., radius)
                }
            };
            let mut after = *cell;
            let ceiling = cell.outer.upper_mm;
            after.inner.upper_mm = after.inner.upper_mm.max(at(zb).min(ceiling));
            after.inner.lower_mm = after.inner.lower_mm.max(at(za).min(ceiling));
            if after.inner.lower_mm > after.inner.upper_mm {
                after.inner.upper_mm = after.inner.lower_mm;
            }
            if after != *cell {
                changes.push(TurnChange {
                    index: i,
                    before: *cell,
                    after,
                });
            }
        }
        changes
    }

    fn cell_fits(&self, cell: TurnCell) -> bool {
        [cell.outer, cell.inner].into_iter().all(|b| {
            b.lower_mm.is_finite()
                && b.upper_mm.is_finite()
                && self.spec.bore_radius_mm <= b.lower_mm
                && b.lower_mm <= b.upper_mm
                && b.upper_mm <= self.spec.outer_radius_mm
        })
    }

    pub fn apply(&mut self, changes: &[TurnChange]) -> Result<(), String> {
        if changes.windows(2).any(|w| w[0].index >= w[1].index) {
            return Err("turning stock changes must be in ascending cell order".into());
        }
        for c in changes {
            if !self.cell_fits(c.after) {
                return Err("turning stock change has invalid radius bounds".into());
            }
            if self.cells.get(c.index) != Some(&c.before)
                || c.after.outer.upper_mm > c.before.outer.upper_mm
                || c.after.outer.lower_mm > c.before.outer.lower_mm
                || c.after.inner.lower_mm < c.before.inner.lower_mm
                || c.after.inner.upper_mm < c.before.inner.upper_mm
            {
                return Err(
                    "turning stock change does not match the current stock or adds material".into(),
                );
            }
        }
        for c in changes {
            self.cells[c.index] = c.after;
        }
        self.generation += 1;
        Ok(())
    }

    /// The most material that may remain at z: (bore lower bound, outer
    /// upper bound) of its bin.
    pub fn envelope_at(&self, z: f64) -> Option<(f64, f64)> {
        if !(self.spec.z_min_mm..=self.spec.z_max_mm).contains(&z) {
            return None;
        }
        let i = (((z - self.spec.z_min_mm) / self.spec.cell_mm) as usize).min(self.cells.len() - 1);
        let c = self.cells[i];
        (c.outer.upper_mm > c.inner.lower_mm).then_some((c.inner.lower_mm, c.outer.upper_mm))
    }
}

// Turned stock on tri-dexel rays (#15, docs/multi-axis.md 9.1): a ray
// against a solid of revolution, in closed form. A bin says between which
// radii the surface lies over its length, so each ray gets two answers: the
// spans where some point of its cross-section may be material (possible) and
// those where every point of it is (certain). The part's frame: Z the
// spindle axis, the spindle's centre line at x = y = 0.
//
// The same closed form is the turning cut on a stock that milling has
// already changed: the material is the turned body less what was milled, and
// taking away is the same in any order, so a cut leaves on every ray what
// the ray held and the body turned so far both allow.

/// Numeric safety: how far a possible span is widened and a certain one
/// shortened, above the rounding of a radius within ±1e6 mm.
const RAY_GUARD: f64 = 1e-9;

/// A length of the body over which every radius bound is constant.
struct Band {
    z: [f64; 2],
    /// Outer and bore radius, each [lower, upper].
    outer: [f64; 2],
    inner: [f64; 2],
}

/// Half the chord a circle of radius `r` cuts from a line `d` from its
/// centre; none when the line passes outside.
fn half_chord(r: f64, d: f64) -> Option<f64> {
    (r > d).then(|| ((r - d) * (r + d)).sqrt())
}
/// The least and the greatest distance from zero over [lo, hi].
fn distances(lo: f64, hi: f64) -> [f64; 2] {
    let near = if lo <= 0. && hi >= 0. {
        0.
    } else {
        lo.abs().min(hi.abs())
    };
    [near, lo.abs().max(hi.abs())]
}
/// The two spans at distance `from` to `to` on both sides of the centre, as
/// one when they meet there.
fn both_sides(from: f64, to: f64) -> Vec<[f64; 2]> {
    if to <= 0. || from >= to {
        vec![]
    } else if from <= 0. {
        vec![[-to, to]]
    } else {
        vec![[-to, -from], [from, to]]
    }
}

/// The turned body as its rays see it.
struct Revolved<'a> {
    bands: Vec<Band>,
    rings: Vec<&'a [f64; 4]>,
    /// A ring that reaches the bar's own radius is open to the outside.
    bar: f64,
}

impl<'a> Revolved<'a> {
    fn new(stock: &'a TurnStock) -> Self {
        let n = stock.cells.len();
        let mut bands: Vec<Band> = vec![];
        for (i, c) in stock.cells.iter().enumerate() {
            // One expression for each boundary, so neighbours share it.
            let end = if i + 1 == n {
                stock.bin(i)[1]
            } else {
                stock.bin(i + 1)[0]
            };
            let (outer, inner) = (
                [c.outer.lower_mm, c.outer.upper_mm],
                [c.inner.lower_mm, c.inner.upper_mm],
            );
            match bands.last_mut() {
                Some(b) if b.outer == outer && b.inner == inner => b.z[1] = end,
                _ => bands.push(Band {
                    z: [stock.bin(i)[0], end],
                    outer,
                    inner,
                }),
            }
        }
        Self {
            bands,
            rings: stock.rings.iter().chain(&stock.nose_rings).collect(),
            bar: stock.spec.outer_radius_mm,
        }
    }

    /// Where a ring certainly is empty out to.
    fn ring_outer(&self, ring: &[f64; 4]) -> f64 {
        if ring[3] >= self.bar {
            f64::INFINITY
        } else {
            ring[3]
        }
    }

    /// [possible, certain] along a ray across the spindle axis, whose other
    /// cross coordinate runs over `s` and whose height over `z`.
    fn across(&self, s: [f64; 2], z: [f64; 2]) -> [Vec<[f64; 2]>; 2] {
        let [near, far] = distances(s[0], s[1]);
        let (mut possible, mut certain) = (vec![], None::<Vec<[f64; 2]>>);
        // The bins must hold the cell's whole height for anything in it to be
        // certain (`JOIN`: the box's own faces up to rounding).
        let held = self.bands.first().is_some_and(|b| b.z[0] <= z[0] + JOIN)
            && self.bands.last().is_some_and(|b| b.z[1] >= z[1] - JOIN);
        let first = self.bands.partition_point(|b| b.z[1] <= z[0]);
        for b in self.bands[first..].iter().take_while(|b| b.z[0] < z[1]) {
            if b.outer[1] > b.inner[0]
                && let Some(a) = half_chord(b.outer[1], near)
            {
                let hole = half_chord(b.inner[0], far).map_or(0., |h| h - RAY_GUARD);
                possible.extend(both_sides(hole, a + RAY_GUARD));
            }
            let here = match half_chord(b.outer[0], far) {
                Some(a) if b.outer[0] > b.inner[1] => {
                    let hole = half_chord(b.inner[1], near).map_or(0., |h| h + RAY_GUARD);
                    both_sides(hole, a - RAY_GUARD)
                }
                _ => vec![],
            };
            certain = Some(match certain {
                None => here,
                Some(before) => intersect(&before, &here),
            });
        }
        let mut possible = normalize(possible);
        let mut certain = if held {
            certain.unwrap_or_default()
        } else {
            vec![]
        };
        for ring in &self.rings {
            if ring[1] <= z[0] || ring[0] >= z[1] {
                continue;
            }
            let outer = self.ring_outer(ring);
            if let Some(a) = half_chord(outer, near) {
                let from = half_chord(ring[2], far).map_or(0., |h| h - RAY_GUARD);
                certain = subtract(&certain, &both_sides(from, a + RAY_GUARD));
            }
            if ring[0] <= z[0]
                && ring[1] >= z[1]
                && let Some(a) = half_chord(outer, far)
            {
                let from = half_chord(ring[2], near).map_or(0., |h| h + RAY_GUARD);
                possible = subtract(&possible, &both_sides(from, a - RAY_GUARD));
            }
        }
        [possible, certain]
    }

    /// [possible, certain] along a ray parallel to the spindle axis whose
    /// cross-section lies `near` to `far` from it.
    fn along(&self, near: f64, far: f64) -> [Vec<[f64; 2]>; 2] {
        let (mut possible, mut certain) = (vec![], vec![]);
        for b in &self.bands {
            if b.outer[1] > b.inner[0]
                && near < b.outer[1] + RAY_GUARD
                && far > b.inner[0] - RAY_GUARD
            {
                possible.push(b.z);
            }
            if b.outer[0] > b.inner[1]
                && far < b.outer[0] - RAY_GUARD
                && (b.inner[1] == 0. || near > b.inner[1] + RAY_GUARD)
            {
                certain.push(b.z);
            }
        }
        let (mut possible, mut certain) = (normalize(possible), normalize(certain));
        for ring in &self.rings {
            let (z, outer) = ([ring[0], ring[1]], self.ring_outer(ring));
            if near < outer + RAY_GUARD && far > ring[2] - RAY_GUARD {
                certain = subtract(&certain, &[z]);
            }
            if far < outer - RAY_GUARD && (ring[2] == 0. || near > ring[2] + RAY_GUARD) {
                possible = subtract(&possible, &[z]);
            }
        }
        [possible, certain]
    }

    /// One ray of `stock`'s grid `axis` against the body alone.
    fn ray(&self, stock: &DexelStock, axis: usize, index: usize) -> [Vec<[f64; 2]>; 2] {
        let [u, v] = DexelGrid::cross(axis);
        let nu = stock.grid().cells[u];
        let (iu, iv) = (index % nu, index / nu);
        let cell = |w: usize, i: usize| [stock.cell_bound(w, i), stock.cell_bound(w, i + 1)];
        let (cu, cv) = (cell(u, iu), cell(v, iv));
        let spans = match axis {
            0 => self.across(cu, cv),
            1 => self.across(cv, cu),
            _ => {
                let (x, y) = (distances(cu[0], cu[1]), distances(cv[0], cv[1]));
                self.along(metallic::hypot(x[0], y[0]), metallic::hypot(x[1], y[1]))
            }
        };
        let extent = [[stock.spec().min_mm[axis], stock.spec().max_mm[axis]]];
        spans.map(|s| intersect(&s, &extent))
    }
}

impl TurnStock {
    /// The stock as tri-dexel rays in the part's frame, for milling: a box
    /// about the bar with cells of `cell_size_mm`. Conservative both ways:
    /// whatever may be material is possible on every grid, and certain spans
    /// lie inside what certainly is.
    pub fn to_dexel(
        &self,
        cell_size_mm: f64,
        max_rays: usize,
        max_intervals: usize,
        cancel: &impl CancelSignal,
    ) -> Result<DexelStock, String> {
        let spec = self.spec.dexel_spec(cell_size_mm, max_rays, max_intervals);
        let block = DexelStock::new(spec.clone())?;
        let body = Revolved::new(self);
        let mut rays: [Vec<Ray>; 3] = Default::default();
        for (axis, list) in rays.iter_mut().enumerate() {
            let n = block.grid().rays(axis);
            list.reserve_exact(n);
            for index in 0..n {
                if index % 1024 == 0 && cancel.is_cancelled() {
                    return Err("turned stock conversion cancelled".into());
                }
                let [possible, certain] = body.ray(&block, axis, index);
                list.push(Ray {
                    certain: Spans::from_vec(intersect(&certain, &possible)),
                    possible: Spans::from_vec(possible),
                });
            }
        }
        DexelStock::from_parts(spec, 0, rays)
    }

    /// What turning down to this stock takes from `stock`, a tri-dexel stock
    /// in the same frame that milling may have cut: the changed rays, in
    /// order (`DexelStock::apply_changes`).
    pub fn turned_rays(
        &self,
        stock: &DexelStock,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<RayChange>, String> {
        self.turned_rays_in(stock, None, cancel)
    }
    /// [`TurnStock::turned_rays`] where one move changed the body only: over
    /// `reach`, a length [z0, z1] and the radii [r0, r1] there. None: all of
    /// it.
    pub(crate) fn turned_rays_in(
        &self,
        stock: &DexelStock,
        reach: Option<[[f64; 2]; 2]>,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<RayChange>, String> {
        let body = Revolved::new(self);
        let grid = stock.grid();
        // The distances from the axis of a cell of the grid, and its heights.
        let span = |w: usize, i: usize| [stock.cell_bound(w, i), stock.cell_bound(w, i + 1)];
        let apart = |a: [f64; 2], b: [f64; 2]| a[1] < b[0] - JOIN || a[0] > b[1] + JOIN;
        let untouched = |axis: usize, index: usize| {
            let Some([z, r]) = reach else { return false };
            let [u, v] = DexelGrid::cross(axis);
            let (cu, cv) = (
                span(u, index % grid.cells[u]),
                span(v, index / grid.cells[u]),
            );
            match axis {
                // Across the axis: past the reach along it, or beside the
                // widest radius of it.
                0 => apart(cv, z) || distances(cu[0], cu[1])[0] > r[1] + JOIN,
                1 => apart(cu, z) || distances(cv[0], cv[1])[0] > r[1] + JOIN,
                _ => {
                    let (x, y) = (distances(cu[0], cu[1]), distances(cv[0], cv[1]));
                    apart(
                        [metallic::hypot(x[0], y[0]), metallic::hypot(x[1], y[1])],
                        r,
                    )
                }
            }
        };
        let mut changes = vec![];
        for axis in 0..3 {
            for (index, before) in stock.rays(axis).iter().enumerate() {
                if index % 1024 == 0 && cancel.is_cancelled() {
                    return Err("turning cut on tri-dexel stock cancelled".into());
                }
                if before.possible.is_empty() || untouched(axis, index) {
                    continue;
                }
                let [may, must] = body.ray(stock, axis, index);
                let possible = intersect(before.possible.as_slice(), &may);
                let certain = intersect(&intersect(before.certain.as_slice(), &must), &possible);
                if possible.as_slice() == before.possible.as_slice()
                    && certain.as_slice() == before.certain.as_slice()
                {
                    continue;
                }
                changes.push(RayChange {
                    axis: axis as u8,
                    index: index as u32,
                    before: before.clone(),
                    after: Ray {
                        possible: Spans::from_vec(possible),
                        certain: Spans::from_vec(certain),
                    },
                });
            }
        }
        Ok(changes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec() -> TurnStockSpec {
        TurnStockSpec {
            version: 1,
            units: "mm".into(),
            z_min_mm: -50.,
            z_max_mm: 0.,
            outer_radius_mm: 20.,
            bore_radius_mm: 0.,
            cell_mm: 0.5,
            max_cells: 10_000,
            sections: vec![],
        }
    }
    fn line(a: [f64; 2], b: [f64; 2]) -> Curve {
        Curve::Line {
            start: [a[0], 0., a[1]],
            end: [b[0], 0., b[1]],
        }
    }

    #[test]
    fn what_a_square_shouldered_pass_cut_inside_a_bin_is_known_there() {
        // #252: a pass at nose centre r 16.8 (nose 0.8, a square leading
        // edge above it) stopped with its front at z -20.2, inside the bin
        // [-20.5, -20]. The nose alone reaches r 17.6, short of the bar's
        // r 20: `line_rings` clears nothing up to the surface, and the bin
        // stood at r 20 over its whole length.
        let mut s = TurnStock::new(spec()).unwrap();
        let (rn, r, z) = (0.8, 16.8, -19.4);
        let pass = line([r, 1.], [r, z]);
        s.apply(&s.preview(&pass, rn, TurnSide::Outer, 1e-4).unwrap())
            .unwrap();
        for ring in s.line_rings(&pass, rn, TurnSide::Outer, 0.) {
            s.record_nose_ring(ring);
        }
        let at =
            |pieces: &[[f64; 3]], z: f64| pieces.iter().find(|p| p[0] <= z && z < p[1]).unwrap()[2];
        assert_eq!(at(&s.outer_top(), -20.1), 20.);
        // The face's sweep: its nose by points on the circle, its edge up
        // to `top`, back to where the pass began.
        let swept = |top: f64| {
            let mut region = vec![[z - rn, top]];
            region.extend((0..=36).map(|k| {
                let a = (2.5 * k as f64).to_radians();
                [z - rn * a.cos(), r - rn * a.sin()]
            }));
            region.extend([[1., r - rn], [1., top]]);
            region
        };
        let rings = s.opened_rings(&swept(28.).into(), TurnSide::Outer, &[]);
        assert!(!rings.is_empty() && rings.len() <= 8, "{rings:?}");
        // Independent of the rings' construction: the pass cut (z, r) where
        // it is behind the edge and above the centre, or in the nose.
        let cut = |u: f64, v: f64| {
            (v >= r && u >= z - rn) || (u - z).powi(2) + (v - r).powi(2) <= rn * rn
        };
        for [p, q, low, high] in &rings {
            assert!(q > p && *high == 20.);
            for i in 0..=10 {
                for j in 0..=10 {
                    let (k, l) = (i as f64 / 10., j as f64 / 10.);
                    let (u, v) = (p + k * (q - p), low + l * (high - low));
                    assert!(cut(u, v), "{u} {v} in {rings:?}");
                }
            }
        }
        s.apply_with_nose(&[], &[], &rings).unwrap();
        let top = s.outer_top();
        // In front of the edge the bar stands, to a hair of the edge.
        assert_eq!(at(&top, -20.3), 20.);
        assert_eq!(at(&top, -20.2 - 1e-6), 20.);
        // Behind it, no higher than the centre and no lower than the nose
        // left it; near the bin's other end within a step of it (the floor
        // there is 16.8 - sqrt(0.64 - 0.61²) = 16.282).
        for k in 0..100 {
            let u = -20.2 + 1e-6 + 0.00199 * k as f64;
            let floor = r - (rn * rn - (u - z).powi(2)).max(0.).sqrt();
            let known = at(&top, u);
            assert!(known >= floor && known <= r + 1e-6, "{u}: {known} {floor}");
        }
        assert!(at(&top, -20.01) < 16.45, "{top:?}");
        // The bin's bounds, which hold for its whole length, are as they
        // were; pieces tile the stock in order.
        assert_eq!(s.cells()[59].outer.upper_mm, 20.);
        assert!(top[0][0] == -50. && top.last().unwrap()[1] == 0.);
        assert!(top.windows(2).all(|w| w[0][1] == w[1][0]));
        // Said again it adds nothing; and an edge that ends at r 19, under
        // the surface, leaves a lip standing: nothing is cleared up to it.
        assert!(
            s.opened_rings(&swept(28.).into(), TurnSide::Outer, &[])
                .is_empty()
        );
        let mut lip = TurnStock::new(spec()).unwrap();
        lip.apply(&lip.preview(&pass, rn, TurnSide::Outer, 1e-4).unwrap())
            .unwrap();
        assert!(
            lip.opened_rings(&swept(19.).into(), TurnSide::Outer, &[])
                .is_empty()
        );
    }

    #[test]
    fn what_a_boring_pass_cut_inside_a_bin_is_known_there() {
        // The same in a bore (#252), where no partial sweep was recorded at
        // all: a tube of r 8 bored at nose centre r 9.6 (nose 0.4, a square
        // leading edge toward the axis), its front at z -20.2.
        let tube = || TurnStockSpec {
            bore_radius_mm: 8.,
            ..spec()
        };
        let mut s = TurnStock::new(tube()).unwrap();
        let (rn, r, z) = (0.4, 9.6, -19.8);
        let pass = line([r, 1.], [r, z]);
        s.apply(&s.preview(&pass, rn, TurnSide::Inner, 1e-4).unwrap())
            .unwrap();
        assert!(s.line_rings(&pass, rn, TurnSide::Inner, 0.).is_empty());
        let at =
            |pieces: &[[f64; 3]], z: f64| pieces.iter().find(|p| p[0] <= z && z < p[1]).unwrap()[2];
        assert_eq!(at(&s.inner_open(), -20.1), 8.);
        let mut region = vec![[1., 3.], [z - rn, 3.]];
        region.extend((0..=36).map(|k| {
            let a = (2.5 * k as f64).to_radians();
            [z - rn * a.cos(), r + rn * a.sin()]
        }));
        region.push([1., r + rn]);
        let region = Region::from(region);
        let rings = s.opened_rings(&region, TurnSide::Inner, &[]);
        assert!(!rings.is_empty() && rings.len() <= 8, "{rings:?}");
        s.apply_with_nose(&[], &[], &rings).unwrap();
        let open = s.inner_open();
        assert_eq!(at(&open, -20.3), 8.);
        assert_eq!(at(&open, -20.2 - 1e-6), 8.);
        for k in 0..100 {
            let u = -20.2 + 1e-6 + 0.00199 * k as f64;
            let wall = r + (rn * rn - (u - z).powi(2)).max(0.).sqrt();
            let known = at(&open, u);
            assert!(known <= wall && known >= r - 1e-6, "{u}: {known} {wall}");
        }
        // Near the bin's end the wall is at 9.6 + sqrt(0.16 - 0.21²) =
        // 9.940.
        assert!(at(&open, -20.01) > 9.85, "{open:?}");
        // The outside is as it was, and so is the bin's own bound.
        assert!(s.outer_top().iter().all(|p| p[2] == 20.));
        assert_eq!(s.cells()[59].inner.lower_mm, 8.);
        // Rebuilt from its parts (a checkpoint), the same bore.
        let mut again = TurnStock::from_parts(tube(), s.cells().to_vec(), vec![]).unwrap();
        again.apply_with_nose(&[], &[], s.nose_rings()).unwrap();
        assert_eq!(again.inner_open(), open);
        // A clearance claimed through the tube's certain wall is refused.
        let wall = [-20.1, -20.05, 8.5, 15.];
        assert!(s.apply_with_nose(&[], &[], &[wall]).is_err());
        assert_eq!(s.inner_open(), open);
        // Where the ring reaches through to the outside, nothing is left.
        let mut thin = TurnStock::new(TurnStockSpec {
            outer_radius_mm: 9.7,
            ..tube()
        })
        .unwrap();
        thin.apply(&thin.preview(&pass, rn, TurnSide::Inner, 1e-4).unwrap())
            .unwrap();
        for ring in thin.opened_rings(&region, TurnSide::Inner, &[]) {
            thin.record_nose_ring(ring);
        }
        assert_eq!(at(&thin.inner_open(), -20.01), TurnStock::OPEN);
        // A Ø10 drill with a 3 mm point stopped with its tip at z -20.2 in
        // a solid bar: its cone is known inside the tip's bin, from the
        // axis out (0.19 / 3 x 5 = 0.317 at z -20.01).
        let mut solid = TurnStock::new(spec()).unwrap();
        solid.apply(&solid.drill(-20.2, 5., 3.)).unwrap();
        let section = [[-20.2, 0.], [-17.2, 5.], [0., 5.], [0., 0.]];
        let rings = solid.opened_rings(&section.to_vec().into(), TurnSide::Inner, &[]);
        solid.apply_with_nose(&[], &[], &rings).unwrap();
        let open = solid.inner_open();
        assert_eq!(at(&open, -20.3), 0.);
        assert!((0.24..=0.317).contains(&at(&open, -20.01)), "{open:?}");
    }

    #[test]
    fn an_edge_past_square_leaves_its_overhang_standing() {
        // A pass stopped with its nose's front on the bin boundary at z -20.
        // Its edge leans back 5 degrees from the nose (a 95 degree side
        // angle), so at the height h above the nose centre the bar stands up
        // to z -20.0030 + h tan 5° (outside: a nose of 0.8 at r 16.8 in an
        // r 20 bar; in a bore: a nose of 0.4 at r 9.6 in a tube of r 8).
        // The nose reaches all of the bin [-20, -19.5], and the preview
        // takes all above it as gone.
        let (cos, tan) = (5f64.to_radians().cos(), 5f64.to_radians().tan());
        let tube = TurnStockSpec {
            bore_radius_mm: 8.,
            ..spec()
        };
        for (side, spec, k, r, rn, wall, top) in [
            (TurnSide::Outer, spec(), 1., 16.8, 0.8, 20., 11.),
            (TurnSide::Inner, tube, -1., 9.6, 0.4, 8., 6.),
        ] {
            // (A hair past the boundary, so the nose does reach it in floats.)
            let z = -20. + rn - 1e-6;
            let pass = line([r, 1.], [r, z]);
            // The face's sweep: the edge up to `top` (leaning, or square to
            // the axis), the nose by points on its circle, back to the start.
            let region = |lean: f64| {
                let (cos, tan) = (lean.to_radians().cos(), lean.to_radians().tan());
                let mut out = vec![[z - rn / cos + top * tan, r + k * top]];
                out.extend((0..=38).map(|i| {
                    let a = (-lean + (90. + lean) * i as f64 / 38.).to_radians();
                    [z - rn * a.cos(), r - k * rn * a.sin()]
                }));
                out.extend([[1., r - k * rn], [1., r + k * top]]);
                out
            };
            let bound = |c: &TurnCell| match side {
                TurnSide::Outer => c.outer.upper_mm,
                TurnSide::Inner => c.inner.lower_mm,
            };
            let stopped = |lean: f64| {
                let mut s = TurnStock::new(spec.clone()).unwrap();
                let before = s.cells().to_vec();
                s.apply(&s.preview(&pass, rn, side, 1e-4).unwrap()).unwrap();
                assert!((bound(&s.cells()[60]) - r).abs() < 2e-3, "{side:?}");
                let mut swept = swept_by_nose(&pass, rn, 1e-4, 0.).unwrap();
                swept.push(Swept::Region(region(lean).into()));
                let held = s.hold_up(&before, side, &swept);
                (s, held)
            };
            // Square to the axis, the edge cleared the bin to the surface.
            let (s, held) = stopped(0.);
            assert!(held.is_empty(), "{side:?} {held:?}");
            assert!((bound(&s.cells()[60]) - r).abs() < 2e-3);
            // Past square, that bin alone keeps the old surface: in the next
            // one the edge is through it (h tan 5° is at most 0.28).
            let (mut s, held) = stopped(5.);
            assert_eq!(held, [60], "{side:?}");
            assert_eq!(s.bin(60), [-20., -19.5]);
            assert_eq!(bound(&s.cells()[60]), wall);
            let rings = s.opened_rings(&region(5.).into(), side, &held);
            assert!(!rings.is_empty() && rings.len() <= 10, "{rings:?}");
            // Independent of the rings' construction: everywhere in them the
            // edge or the nose has been.
            let edge = |h: f64| z - rn / cos + h * tan;
            for [p, q, low, high] in &rings {
                for i in 0..=10 {
                    for j in 0..=10 {
                        let (u, v) = (
                            p + (q - p) * i as f64 / 10.,
                            low + (high - low) * j as f64 / 10.,
                        );
                        let h = k * (v - r);
                        let cut = (h >= rn * tan * cos && u >= edge(h) - 1e-9)
                            || (u - z).hypot(h) <= rn
                            || (u >= z && h >= -rn);
                        assert!(cut, "{side:?} {u} {v} in {rings:?}");
                    }
                }
            }
            s.apply_with_nose(&[], &[], &rings).unwrap();
            // The overhang stands as far as the edge left it at the surface,
            // and beside it the bin is open to the nose.
            let surface = match side {
                TurnSide::Outer => s.outer_top(),
                TurnSide::Inner => s.inner_open(),
            };
            let at = |z: f64| surface.iter().find(|p| p[0] <= z && z < p[1]).unwrap()[2];
            let lip = edge(k * (wall - r));
            assert!(lip > -19.9 && lip < -19.7, "{lip}");
            for u in [-20.4, -19.9999, lip - 1e-4] {
                assert_eq!(at(u), wall, "{side:?} {u}");
            }
            for u in [lip + 1e-4, -19.6, -19.51] {
                assert!(k * (r - at(u)) > 0., "{side:?} {u} {}", at(u));
            }
            // Later, a face 0.3 farther on clears the overhang with the rest.
            let before = s.cells().to_vec();
            let on = line([r, 1.], [r, z - 0.3]);
            s.apply(&s.preview(&on, rn, side, 1e-4).unwrap()).unwrap();
            let mut swept = swept_by_nose(&on, rn, 1e-4, 0.).unwrap();
            let moved = region(5.).into_iter().map(|p| [p[0] - 0.3, p[1]]);
            swept.push(Swept::Region(moved.collect::<Vec<_>>().into()));
            assert!(!s.hold_up(&before, side, &swept).contains(&60));
        }
    }

    #[test]
    fn a_bin_two_moves_clear_under_a_lip_and_through_it_is_as_low_as_both_left_it() {
        // Outside an r 20 bar is cut from r 11 to 15 under a lip, over the
        // bins from z -20 to -18, then the lip from r 15 out (or 15.01). In a
        // bore of r 8: from r 12 to 16, then from r 12 in (or 11.99).
        let tube = TurnStockSpec {
            bore_radius_mm: 8.,
            ..spec()
        };
        let band = |r: [f64; 2]| vec![[-20., r[0]], [-18., r[0]], [-18., r[1]], [-20., r[1]]];
        for (side, spec, first, wall, lip, floor) in [
            (TurnSide::Outer, spec(), [11., 15.], 20., [15., 25.], 11.),
            (
                TurnSide::Outer,
                spec(),
                [11., 15.],
                20.,
                [15.01, 25.],
                15.01,
            ),
            (
                TurnSide::Inner,
                tube.clone(),
                [12., 16.],
                8.,
                [5., 12.],
                16.,
            ),
            (TurnSide::Inner, tube, [12., 16.], 8., [5., 11.99], 11.99),
        ] {
            let mut s = TurnStock::new(spec).unwrap();
            let mut cut = |r: [f64; 2]| {
                let before = s.clone();
                let region = band(r);
                s.apply(&s.preview_polygon(&region, side, 0.)).unwrap();
                let held = s.hold_up(before.cells(), side, &[Swept::Region(region.into())]);
                // What the step records says the same to whoever applies it.
                let mut told = before.clone();
                let rings = &s.nose_rings()[before.nose_rings().len()..];
                told.apply_with_nose(&before.changes_to(&s), &[], rings)
                    .unwrap();
                assert_eq!(told.cells(), s.cells());
                let at = |s: &TurnStock, z: f64| {
                    let surface = match side {
                        TurnSide::Outer => s.outer_top(),
                        TurnSide::Inner => s.inner_open(),
                    };
                    surface.iter().find(|p| p[0] <= z && z < p[1]).unwrap()[2]
                };
                (held, at(&told, -19.9), at(&told, -20.1))
            };
            // The lip stands over the first cut, in every bin of it.
            let (held, over, beside) = cut(first);
            assert_eq!((over, beside), (wall, wall), "{side:?}");
            assert_eq!(held, [60, 61, 62, 63], "{side:?}");
            // Cut through down to the first, all is open to its floor; a
            // hundredth short of it a ring that wide stands over it.
            let (held, over, beside) = cut(lip);
            assert_eq!((over, beside), (floor, wall), "{side:?} {lip:?}");
            assert!(held.is_empty(), "{side:?} {lip:?} {held:?}");
        }
    }

    #[test]
    fn an_edges_far_end_changes_no_digit_of_what_a_pass_cleared() {
        // The same pass, by an edge leaning back 5 degrees drawn 13.5 long of
        // which less is certain (an insert with a size tolerance): the bar is
        // left the same as by the whole edge, to the last digit. (Every point
        // on the edge was worked out from its far end, wherever that was.)
        let (rn, r, z) = (0.8, 16.8, -19.37);
        let (cos, tan) = (5f64.to_radians().cos(), 5f64.to_radians().tan());
        let face = |top: f64| {
            let mut region = vec![[z - rn / cos + top * tan, r + top]];
            region.extend((0..=38).map(|i| {
                let a = (-5. + 95. * i as f64 / 38.).to_radians();
                [z - rn * a.cos(), r - rn * a.sin()]
            }));
            region.extend([[1., r - rn], [1., r + top]]);
            region
        };
        let cleared = |top: f64| {
            let region = Region::within(face(top), face(13.5));
            let pass = line([r, 1.], [r, z]);
            let mut s = TurnStock::new(spec()).unwrap();
            let before = s.cells().to_vec();
            s.apply(&s.preview(&pass, rn, TurnSide::Outer, 1e-4).unwrap())
                .unwrap();
            let mut swept = swept_by_nose(&pass, rn, 1e-4, 0.).unwrap();
            swept.push(Swept::Region(region.clone()));
            let held = s.hold_up(&before, TurnSide::Outer, &swept);
            for ring in s.opened_rings(&region, TurnSide::Outer, &held) {
                s.record_nose_ring(ring);
            }
            s
        };
        let first = cleared(13.5);
        assert!(!first.nose_rings().is_empty());
        for top in [11.87, 11.9, 12.13, 12.7, 13.1] {
            let other = cleared(top);
            assert_eq!(first.nose_rings(), other.nose_rings(), "{top}");
            assert_eq!(first.cells(), other.cells(), "{top}");
        }
    }

    #[test]
    fn a_wall_inside_a_bin_is_kept_where_it_is() {
        // #509: a groove plunged with its wall 0.00106 mm in front of the
        // bin boundary at z -22 (bins of 0.5 mm from z -50).
        let mut s = TurnStock::new(spec()).unwrap();
        let (rn, wall) = (0.2, -21.99894);
        let plunge = line([20.5, wall + rn], [5. + rn, wall + rn]);
        s.apply(&s.preview(&plunge, rn, TurnSide::Outer, 1e-4).unwrap())
            .unwrap();
        let bin = 56; // [-22, -21.5]
        assert_eq!(s.bin(bin), [-22., -21.5]);
        // The cell keeps the sliver's height over its whole length...
        assert_eq!(s.cells()[bin].outer.upper_mm, 20.);
        // ...and the ring says what the plunge certainly cut beside it.
        let rings = s.line_rings(&plunge, rn, TurnSide::Outer, 0.);
        assert_eq!(rings.len(), 1, "{rings:?}");
        let [p, q, h, top] = rings[0];
        assert!((p - wall).abs() < 1e-8, "{rings:?}");
        assert!(
            (q - (wall + 2. * rn)).abs() < 1e-8 && top == 20.,
            "{rings:?}"
        );
        // The nose centre's radius, but for the hair the ring is kept
        // inside the capsule's end by (the cap's lower boundary there).
        assert!(h <= 5. + rn && h > 5. + rn - 1e-4, "{rings:?}");
        // Sound: everywhere in the ring the capsule reaches at least as
        // low as the ring's floor.
        let (a, b) = ([20.5, wall + rn], [5. + rn, wall + rn]);
        for k in 0..=1000 {
            let z = p + (q - p) * k as f64 / 1000.;
            assert!(capsule_min_r(a, b, rn, z).unwrap() <= h + 1e-12, "{z}");
        }
        for r in &rings {
            s.record_nose_ring(*r);
        }
        let top = s.outer_top();
        let at = |z: f64| top.iter().find(|t| t[0] <= z && z < t[1]).unwrap()[2];
        assert_eq!(at(-21.9995), 20.);
        assert_eq!(at(-21.99), h);
        assert_eq!(at(-21.6), h);
        assert_eq!(at(-21.55), 20.);
        assert_eq!(at(-25.), 20.);
        // Pieces tile the stock in order.
        assert_eq!(top[0][0], -50.);
        assert_eq!(top.last().unwrap()[1], 0.);
        assert!(top.windows(2).all(|w| w[0][1] == w[1][0]));
        // The volume's bounds still hold the true remaining volume (the bar
        // less the plunge's slot, at least the ring's part of it).
        let [lower, upper] = s.volume();
        assert!(lower <= upper);
        // Nothing is made of an arc, an inside tool or too wide a slack.
        let arc = Curve::Arc {
            start: [20.5, 0., wall + rn],
            end: [20.5, 0., wall + rn],
            center: [20., 0., wall + rn],
            plane: Plane::Xz,
            sweep_rad: 0.1,
        };
        assert!(s.line_rings(&arc, rn, TurnSide::Outer, 0.).is_empty());
        assert!(s.line_rings(&plunge, rn, TurnSide::Inner, 0.).is_empty());
        assert!(s.line_rings(&plunge, rn, TurnSide::Outer, rn).is_empty());
    }

    #[test]
    fn a_turning_pass_lowers_the_outer_radius_along_its_length() {
        let mut s = TurnStock::new(spec()).unwrap();
        // Nose center at r = 18.8 (rn 0.8): the surface becomes r = 18.
        let c = s
            .preview(&line([18.8, 1.], [18.8, -30.]), 0.8, TurnSide::Outer, 1e-4)
            .unwrap();
        s.apply(&c).unwrap();
        for (i, cell) in s.cells().iter().enumerate() {
            let [za, zb] = s.bin(i);
            if zb <= -30. - 0.8 || za >= 1. {
                assert_eq!(cell.outer.upper_mm, 20., "{za}");
            } else if za >= -30. && zb <= 0. {
                assert!((cell.outer.upper_mm - 18.).abs() < 1e-9, "{za} {cell:?}");
                assert!((cell.outer.lower_mm - 18.).abs() < 1e-9);
            }
        }
        // The nose's round end at z = -30 leaves a fillet: in the last bins
        // the bounds differ (some material may remain up to the old radius).
        let i = s
            .cells()
            .iter()
            .position(|c| c.outer.upper_mm < 20.)
            .unwrap();
        assert!(s.cells()[i].outer.lower_mm <= s.cells()[i].outer.upper_mm);
        let [removed_min, _] = s.volume();
        assert!(removed_min < std::f64::consts::PI * 400. * 50.);
    }

    #[test]
    fn facing_to_the_center_empties_the_end_and_boring_opens_the_bore() {
        let mut s = TurnStock::new(spec()).unwrap();
        let c = s
            .preview(&line([22., -0.2], [-0.5, -0.2]), 0.4, TurnSide::Outer, 1e-4)
            .unwrap();
        s.apply(&c).unwrap();
        // The last bin (z -0.5..0) is entirely above the nose's lowest z.
        let last = s.cells().last().unwrap();
        assert_eq!(last.outer.upper_mm, 0.);
        // Boring from inside: a tube's bore grows.
        let mut t = TurnStock::new(TurnStockSpec {
            bore_radius_mm: 5.,
            ..spec()
        })
        .unwrap();
        let c = t
            .preview(&line([6.2, 1.], [6.2, -20.]), 0.4, TurnSide::Inner, 1e-4)
            .unwrap();
        t.apply(&c).unwrap();
        let mid = t.cells()[60];
        assert!((mid.inner.lower_mm - 6.6).abs() < 1e-9 && (mid.inner.upper_mm - 6.6).abs() < 1e-9);
        assert_eq!(t.cells()[0].inner.upper_mm, 5.);
    }

    #[test]
    fn flat_drill_does_not_clear_the_uncut_part_of_a_bin() {
        // Exact cylindrical removal: a flat drill stops inside a bin, on a
        // bin boundary, and outside either end of both a bar and a tube.
        for bore in [0., 2.] {
            for tip in [-51., -50., -49.75, -25.25, -0.25, 0., 1.] {
                let mut stock = TurnStock::new(TurnStockSpec {
                    bore_radius_mm: bore,
                    ..spec()
                })
                .unwrap();
                stock.apply(&stock.drill(tip, 5., 0.)).unwrap();
                let length = (stock.spec.z_max_mm - tip.max(stock.spec.z_min_mm)).max(0.);
                let exact = std::f64::consts::PI
                    * ((400. - bore * bore) * 50. - (25. - bore * bore) * length);
                let [lower, upper] = stock.volume();
                assert!(
                    lower <= exact + 1e-8 && exact <= upper + 1e-8,
                    "tip={tip}, bore={bore}: {lower} <= {exact} <= {upper}"
                );
                for (i, cell) in stock.cells().iter().enumerate() {
                    let [a, b] = stock.bin(i);
                    if a < tip && tip < b {
                        assert_eq!(cell.inner.lower_mm, bore);
                        assert_eq!(cell.inner.upper_mm, 5.);
                    }
                }
            }
        }
    }

    #[test]
    fn conical_drill_volume_bounds_enclose_the_analytic_solid() {
        for bore in [0., 2.] {
            for radius in [1., 5., 20.] {
                for cone in [1e-12, 0.3, 3., 100.] {
                    for tip in [-55., -49.75, -25.25, -0.25, 1.] {
                        let mut stock = TurnStock::new(TurnStockSpec {
                            bore_radius_mm: bore,
                            ..spec()
                        })
                        .unwrap();
                        stock.apply(&stock.drill(tip, radius, cone)).unwrap();
                        // Integral of max(drill_radius(z)^2 - bore^2, 0):
                        // a truncated cone followed by a cylinder, not sampled.
                        let integral = |z: f64| {
                            if radius <= bore {
                                return 0.;
                            }
                            let start = cone * bore / radius;
                            let u = (z - tip).max(start);
                            let v = u.min(cone);
                            radius * radius / (3. * cone * cone) * (v.powi(3) - start.powi(3))
                                - bore * bore * (v - start)
                                + (u - cone).max(0.) * (radius * radius - bore * bore)
                        };
                        let exact = std::f64::consts::PI
                            * ((400. - bore * bore) * 50. - (integral(0.) - integral(-50.)));
                        let [lower, upper] = stock.volume();
                        assert!(
                            lower <= exact + 1e-7 && exact <= upper + 1e-7,
                            "bore={bore} radius={radius} cone={cone} tip={tip}: {lower} <= {exact} <= {upper}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn invalid_stock_changes_are_refused_transactionally() {
        let initial = TurnStock::new(spec()).unwrap();
        let before = initial.cells()[0];
        let mut valid = before;
        valid.outer.lower_mm = 19.;
        valid.outer.upper_mm = 19.;
        let change = |index, after| TurnChange {
            index,
            before,
            after,
        };
        for bounds in [
            RadiusBounds {
                lower_mm: f64::NAN,
                upper_mm: 19.,
            },
            RadiusBounds {
                lower_mm: 0.,
                upper_mm: f64::NAN,
            },
            RadiusBounds {
                lower_mm: f64::NEG_INFINITY,
                upper_mm: 19.,
            },
            RadiusBounds {
                lower_mm: -1.,
                upper_mm: 19.,
            },
            RadiusBounds {
                lower_mm: 20.,
                upper_mm: 19.,
            },
        ] {
            let mut invalid = before;
            invalid.outer = bounds;
            let mut stock = initial.clone();
            assert!(
                stock
                    .apply(&[change(0, valid), change(1, invalid)])
                    .is_err(),
                "{bounds:?}"
            );
            assert_eq!(stock.cells(), initial.cells());
            assert_eq!(stock.generation(), 0);
        }
        for bounds in [
            RadiusBounds {
                lower_mm: f64::NAN,
                upper_mm: 5.,
            },
            RadiusBounds {
                lower_mm: 0.,
                upper_mm: f64::INFINITY,
            },
            RadiusBounds {
                lower_mm: 6.,
                upper_mm: 5.,
            },
            RadiusBounds {
                lower_mm: 0.,
                upper_mm: 21.,
            },
        ] {
            let mut invalid = before;
            invalid.inner = bounds;
            let mut stock = initial.clone();
            assert!(
                stock
                    .apply_move(
                        &[change(0, valid), change(1, invalid)],
                        &[[-10., -5., 2., 3.]]
                    )
                    .is_err(),
                "{bounds:?}"
            );
            assert_eq!(stock.cells(), initial.cells());
            assert!(stock.rings().is_empty());
            assert_eq!(stock.generation(), 0);
        }
        let mut stock = initial.clone();
        assert!(stock.apply(&[change(0, valid), change(0, before)]).is_err());
        assert_eq!(stock.cells(), initial.cells());
        assert_eq!(stock.generation(), 0);
    }

    #[test]
    fn unordered_move_changes_do_not_commit_cells_or_rings() {
        let mut initial = TurnStock::new(spec()).unwrap();
        initial.remove_ring([-20., -15.], [3., 4.]);
        let mut after = initial.cells()[0];
        after.outer = RadiusBounds {
            lower_mm: 19.,
            upper_mm: 19.,
        };
        let changes = |indices: &[usize]| {
            indices
                .iter()
                .map(|&index| TurnChange {
                    index,
                    before: initial.cells()[index],
                    after,
                })
                .collect::<Vec<_>>()
        };
        let rings = [[-10., -5., 2., 3.]];
        // Duplicate, descending, and nonadjacent repeated indices. All cells
        // individually match current stock and describe valid removal.
        for indices in [&[0, 0][..], &[1, 0][..], &[0, 1, 0][..]] {
            for with_rings in [false, true] {
                let mut stock = initial.clone();
                let changes = changes(indices);
                let result = if with_rings {
                    stock.apply_move(&changes, &rings)
                } else {
                    stock.apply(&changes)
                };
                assert_eq!(
                    result.unwrap_err(),
                    "turning stock changes must be in ascending cell order"
                );
                assert_eq!(stock.cells(), initial.cells());
                assert_eq!(stock.rings(), initial.rings());
                assert_eq!(stock.generation(), initial.generation());
                assert_eq!(stock.volume(), initial.volume());
            }
        }
        // A correctly ordered move still commits both cells and the new ring.
        let mut stock = initial.clone();
        stock.apply_move(&changes(&[0, 1]), &rings).unwrap();
        assert_eq!(&stock.cells()[..2], &[after, after]);
        assert_eq!(stock.rings(), &[initial.rings()[0], rings[0]]);
        assert!(stock.volume()[1] < initial.volume()[0]);
    }

    #[test]
    fn checkpoint_cannot_add_material_inside_the_original_bore() {
        let spec = TurnStockSpec {
            bore_radius_mm: 5.,
            ..spec()
        };
        let stock = TurnStock::new(spec.clone()).unwrap();
        let mut cells = stock.cells().to_vec();
        cells[0].inner.lower_mm = 0.;
        assert!(TurnStock::from_parts(spec, cells, vec![]).is_err());
    }

    #[test]
    fn removed_rings_that_reach_the_bar_surface_are_counted_once() {
        let mut stock = TurnStock::new(spec()).unwrap();
        // From z -10 to -5 the removed annulus extends beyond the bar.
        // An overlapping second cut reaches deeper for its final 2 mm.
        let rings = [[-10., -5., 18., 21.], [-7., -5., 17., 20.]];
        stock.apply_move(&[], &rings).unwrap();
        let exact = std::f64::consts::PI * (400. * 50. - 3. * (400. - 324.) - 2. * (400. - 289.));
        let restored =
            TurnStock::from_parts(spec(), stock.cells().to_vec(), stock.rings().to_vec()).unwrap();
        for state in [&stock, &restored] {
            for bound in state.volume() {
                assert!(
                    (bound - exact).abs() < 1e-8,
                    "remaining {bound}, exact {exact}"
                );
            }
        }
    }

    #[test]
    fn a_cavity_inside_an_uncertain_cell_counts_in_the_upper_volume() {
        let mut stock = TurnStock::new(spec()).unwrap();
        // Facing has left the first bin's OD uncertain between 12 and 20.
        stock.cells[0].outer.lower_mm = 12.;
        let before = stock.volume();
        stock.remove_ring([-50., -49.5], [14., 16.]);
        stock
            .apply_with_nose(&[], &[], &[[-50., -49.75, 18., 20.]])
            .unwrap();
        let [lower, upper] = stock.volume();
        assert_eq!(lower, before[0]);
        // The volume report keeps the bin's exterior allowance, but the
        // enclosed face groove is certainly gone across the entire bin.
        let missing = std::f64::consts::PI * (16_f64.powi(2) - 14_f64.powi(2)) * 0.5;
        assert!((before[1] - upper - missing).abs() < 1e-8);
    }

    #[test]
    fn face_groove_coverage_counts_overlapping_nose_clearance_once() {
        let mut stock = TurnStock::new(spec()).unwrap();
        stock.cells[0].outer.lower_mm = 10.;
        stock.remove_ring([-50., -49.5], [10., 12.]);
        stock
            .apply_with_nose(&[], &[], &[[-50., -49.75, 11., 13.]])
            .unwrap();
        assert_eq!(stock.removed_area([-50., -49.5, 10., 14.]), 1.25);
        let before = stock.clone();
        assert!(
            stock
                .apply_with_nose(&[], &[[-49., -48., 4., 5.]], &[[-50., -49.75, 9., 11.]])
                .is_err()
        );
        assert_eq!(stock.rings(), before.rings());
        assert_eq!(stock.nose_rings(), before.nose_rings());
    }

    #[test]
    fn partial_bin_removal_stays_inside_the_swept_nose() {
        let mut stock = TurnStock::new(spec()).unwrap();
        let feed = Curve::Line {
            start: [8., 0., -21.8],
            end: [8., 0., -21.3],
        };
        stock
            .apply(&stock.preview(&feed, 0.25, TurnSide::Outer, 1e-4).unwrap())
            .unwrap();
        let rings = stock.line_rings(&feed, 0.25, TurnSide::Outer, 0.);
        // This feed never reaches beyond radius 8.25. The bar's OD is 20.
        // Sample every recorded corner against the segment independently.
        assert!(!rings.is_empty());
        for [z0, z1, lo, hi] in rings {
            for z in [z0, z1] {
                for r in [lo, hi] {
                    let dz = z - z.clamp(-21.8, -21.3);
                    assert!((r - 8.).powi(2) + dz * dz <= 0.25_f64.powi(2) + 1e-12);
                }
            }
        }
    }

    #[test]
    fn checkpoint_rings_do_not_subtract_overlaps_twice() {
        let mut expected = TurnStock::new(spec()).unwrap();
        let rings = vec![[-10., -5., 2., 4.], [-8., -3., 3., 5.], [-10., -5., 2., 4.]];
        for r in &rings {
            expected.remove_ring([r[0], r[1]], [r[2], r[3]]);
        }
        let restored = TurnStock::from_parts(spec(), expected.cells().to_vec(), rings).unwrap();
        assert_eq!(restored.volume(), expected.volume());
        assert_eq!(restored.rings(), expected.rings());
        // Inclusion-exclusion: two annular cylinders minus their overlap.
        let exact = std::f64::consts::PI * (400. * 50. - (12. * 5. + 16. * 5. - 7. * 3.));
        for bound in restored.volume() {
            assert!((bound - exact).abs() < 1e-8);
        }
        let roundtrip =
            TurnStock::from_parts(spec(), restored.cells().to_vec(), restored.rings().to_vec())
                .unwrap();
        assert_eq!(roundtrip.rings(), restored.rings());
        assert_eq!(roundtrip.volume(), restored.volume());
    }

    #[test]
    fn small_multiturn_arcs_do_not_alias_to_a_stationary_nose() {
        let mut stock = TurnStock::new(TurnStockSpec {
            z_min_mm: -10.00001,
            z_max_mm: -9.99999,
            cell_mm: 0.00002,
            ..spec()
        })
        .unwrap();
        let radius: f64 = 0.0001;
        let rn: f64 = 0.00001;
        let arc = Curve::Arc {
            start: [15. + radius, 0., -10.],
            end: [15. + radius, 0., -10.],
            center: [15., 0., -10.],
            plane: Plane::Xz,
            sweep_rad: 10. * std::f64::consts::TAU,
        };
        stock
            .apply(&stock.preview(&arc, rn, TurnSide::Outer, 1e-4).unwrap())
            .unwrap();
        // Exact lower boundary of the annulus swept by a full circle.
        for (i, cell) in stock.cells().iter().enumerate() {
            for z in stock.bin(i) {
                let truth = 15. - ((radius + rn).powi(2) - (z + 10.).powi(2)).sqrt();
                assert!(cell.outer.lower_mm <= truth && truth <= cell.outer.upper_mm);
            }
        }
    }

    #[test]
    fn arc_chords_outside_a_small_nose_cannot_certify_removal() {
        for side in [TurnSide::Outer, TurnSide::Inner] {
            for rn in [0., 1e-6] {
                let sign = if side == TurnSide::Outer { 1. } else { -1. };
                let mut stock = TurnStock::new(TurnStockSpec {
                    z_min_mm: -13.001,
                    z_max_mm: -13.,
                    cell_mm: 0.001,
                    ..spec()
                })
                .unwrap();
                let arc = Curve::Arc {
                    start: [15. + sign * 5., 0., -10.],
                    end: [15., 0., -15.],
                    center: [15., 0., -10.],
                    plane: Plane::Xz,
                    sweep_rad: sign * std::f64::consts::FRAC_PI_2,
                };
                stock
                    .apply(&stock.preview(&arc, rn, side, 0.01).unwrap())
                    .unwrap();
                // Exact circular offset, away from both endpoint caps. A chord
                // lies on the material side of this boundary in both mirrors.
                for (i, cell) in stock.cells().iter().enumerate() {
                    for z in stock.bin(i) {
                        let radius = 15. + sign * ((5. - rn).powi(2) - (z + 10.).powi(2)).sqrt();
                        let bounds = if side == TurnSide::Outer {
                            cell.outer
                        } else {
                            cell.inner
                        };
                        assert!(
                            bounds.lower_mm <= radius && radius <= bounds.upper_mm,
                            "{side:?}, rn={rn}, z={z}: {bounds:?}, true radius {radius}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn an_arc_profile_is_bounded_on_both_sides() {
        let mut s = TurnStock::new(spec()).unwrap();
        // Nose center along a quarter circle of radius 5 about (15, -10).
        let arc = Curve::Arc {
            start: [20., 0., -10.],
            end: [15., 0., -15.],
            center: [15., 0., -10.],
            plane: Plane::Xz,
            // From +Z toward +X: (z 0, x 5) at 90 degrees to (z -5, x 0) at 180.
            sweep_rad: std::f64::consts::FRAC_PI_2,
        };
        let c = s.preview(&arc, 0.5, TurnSide::Outer, 1e-4).unwrap();
        s.apply(&c).unwrap();
        for (i, cell) in s.cells().iter().enumerate() {
            let [za, zb] = s.bin(i);
            // The swept lower boundary at z: least r over densely sampled
            // nose positions along the arc.
            let truth = |z: f64| {
                (0..=20_000)
                    .filter_map(|k| {
                        let a = -std::f64::consts::FRAC_PI_2 * k as f64 / 20_000.;
                        let (r, zc) = (15. + 5. * a.cos(), -10. + 5. * a.sin());
                        let dz = z - zc;
                        (dz.abs() <= 0.5).then(|| r - (0.25 - dz * dz).sqrt())
                    })
                    .fold(f64::INFINITY, f64::min)
            };
            if za >= -14.5 && zb <= -10. {
                for z in [za, zb, (za + zb) / 2.] {
                    let t = truth(z).min(20.);
                    assert!(cell.outer.lower_mm <= t + 1e-3, "{z} {cell:?} {t}");
                    assert!(cell.outer.upper_mm >= t - 1e-3, "{z} {cell:?} {t}");
                }
            }
        }
    }

    #[test]
    fn a_small_arc_is_bounded_within_the_tolerance() {
        // The nose (0.5) round a quarter circle of radius 0.4: the chords
        // the arc is swept as stray from it by no more than the tolerance,
        // whatever the radius (#14: a nose rolling round a sharp corner).
        let tol = 1e-3;
        let mut s = TurnStock::new(TurnStockSpec {
            z_min_mm: -11.,
            z_max_mm: -9.,
            cell_mm: 0.02,
            ..spec()
        })
        .unwrap();
        let arc = Curve::Arc {
            start: [15.4, 0., -10.],
            end: [15., 0., -10.4],
            center: [15., 0., -10.],
            plane: Plane::Xz,
            sweep_rad: std::f64::consts::FRAC_PI_2,
        };
        let c = s.preview(&arc, 0.5, TurnSide::Outer, tol).unwrap();
        s.apply(&c).unwrap();
        let truth = |z: f64| {
            (0..=20_000)
                .filter_map(|k| {
                    let a = -std::f64::consts::FRAC_PI_2 * k as f64 / 20_000.;
                    let (r, zc) = (15. + 0.4 * a.cos(), -10. + 0.4 * a.sin());
                    let dz = z - zc;
                    (dz.abs() <= 0.5).then(|| r - (0.25 - dz * dz).sqrt())
                })
                .fold(f64::INFINITY, f64::min)
        };
        let mut checked = 0;
        for (i, cell) in s.cells().iter().enumerate() {
            let [za, zb] = s.bin(i);
            // Around the arc's end, where the swept boundary is flat: the
            // bounds differ from it by the chords' sagitta itself.
            if za < -10.45 || zb > -10.35 {
                continue;
            }
            let ends = [truth(za), truth(zb)];
            let (lo, hi) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
            assert!(cell.outer.lower_mm <= lo + 1e-6, "{za} {cell:?} {lo}");
            assert!(cell.outer.lower_mm >= lo - tol - 1e-6, "{za} {cell:?} {lo}");
            assert!(cell.outer.upper_mm >= hi - 1e-6, "{za} {cell:?} {hi}");
            assert!(cell.outer.upper_mm <= hi + tol + 1e-6, "{za} {cell:?} {hi}");
            checked += 1;
        }
        assert!(checked > 3);
    }

    fn section(z: [f64; 2], outer: [f64; 2], inner: [f64; 2]) -> TurnStockSection {
        TurnStockSection {
            z_mm: z,
            outer_mm: outer,
            inner_mm: inner,
        }
    }
    fn bounds(cell: &TurnCell) -> [[f64; 2]; 2] {
        [
            [cell.outer.lower_mm, cell.outer.upper_mm],
            [cell.inner.lower_mm, cell.inner.upper_mm],
        ]
    }

    #[test]
    fn sections_declare_stock_that_is_not_a_bar() {
        // A stepped blank with a hole in its front 4 mm.
        let stepped = |split: f64| TurnStockSpec {
            z_min_mm: -10.,
            cell_mm: 1.,
            sections: vec![
                section([-10., split], [8., 8.], [0., 0.]),
                section([split, 0.], [5., 5.], [2., 2.]),
            ],
            ..spec()
        };
        let stock = TurnStock::new(stepped(-4.)).unwrap();
        assert_eq!(stock.cells().len(), 10);
        for (i, cell) in stock.cells().iter().enumerate() {
            let expected = if i < 6 {
                [[8., 8.], [0., 0.]]
            } else {
                [[5., 5.], [2., 2.]]
            };
            assert_eq!(bounds(cell), expected, "cell {i}");
        }
        // A step inside a bin: the bin holds both sections' bounds (every
        // z of it lies within them), its neighbours their own.
        let stock = TurnStock::new(stepped(-4.5)).unwrap();
        assert_eq!(bounds(&stock.cells()[4]), [[8., 8.], [0., 0.]]);
        assert_eq!(bounds(&stock.cells()[5]), [[5., 8.], [0., 2.]]);
        assert_eq!(bounds(&stock.cells()[6]), [[5., 5.], [2., 2.]]);
        // A bar's wire form is what it was; sections read back.
        let bar = serde_json::to_value(spec()).unwrap();
        assert!(bar.get("sections").is_none(), "{bar}");
        let wire = serde_json::to_string(&stepped(-4.)).unwrap();
        assert_eq!(
            serde_json::from_str::<TurnStockSpec>(&wire).unwrap(),
            stepped(-4.)
        );
        // Refused: a gap, sections out of order, a radius outside the
        // stock's own, an end short of the stock's.
        let refused = |sections: Vec<TurnStockSection>| {
            TurnStock::new(TurnStockSpec {
                z_min_mm: -10.,
                cell_mm: 1.,
                sections,
                ..spec()
            })
            .unwrap_err()
        };
        let solid = [0., 0.];
        for sections in [
            vec![
                section([-10., -5.], [8., 8.], solid),
                section([-4., 0.], [5., 5.], solid),
            ],
            vec![
                section([-4., 0.], [5., 5.], solid),
                section([-10., -4.], [8., 8.], solid),
            ],
            vec![section([-10., 0.], [8., 21.], solid)],
            vec![section([-10., 0.], [8., 5.], solid)],
            vec![section([-10., 0.], [8., 8.], [-1., 0.])],
        ] {
            let error = refused(sections);
            assert!(error.contains("sections must tile"), "{error}");
        }
        let error = refused(vec![section([-10., -2.], [8., 8.], solid)]);
        assert!(error.contains("not at z_max_mm 0"), "{error}");
    }

    /// A turned stock: faced off in front of z 0, a 10 mm diameter to z -4
    /// (drilled 2 mm deep at r 2), one cell known only within bounds, the
    /// rest the bar.
    fn turned(z_max: f64) -> TurnStock {
        let spec = TurnStockSpec {
            z_min_mm: -10.,
            z_max_mm: z_max,
            ..spec()
        };
        let stock = TurnStock::new(spec.clone()).unwrap();
        let cells = (0..stock.cells().len())
            .map(|i| {
                let [za, zb] = stock.bin(i);
                let (outer, inner) = if za >= 0. {
                    ([0., 0.], [0., 0.])
                } else if za >= -2. {
                    ([5., 5.], [2., 2.])
                } else if za >= -4. {
                    ([5., 5.], [0., 0.])
                } else if zb > -4.5 {
                    ([5., 20.], [0., 0.])
                } else {
                    ([20., 20.], [0., 0.])
                };
                TurnCell {
                    outer: RadiusBounds {
                        lower_mm: outer[0],
                        upper_mm: outer[1],
                    },
                    inner: RadiusBounds {
                        lower_mm: inner[0],
                        upper_mm: inner[1],
                    },
                }
            })
            .collect();
        TurnStock::from_parts(spec, cells, vec![]).unwrap()
    }

    #[test]
    fn a_turned_stock_is_carried_to_the_next_chucking_cell_for_cell() {
        let first = turned(2.);
        let held = |c: &&TurnCell| c.outer.upper_mm > c.inner.lower_mm;
        let material: Vec<TurnCell> = first.cells().iter().filter(held).copied().collect();
        assert_eq!(material.len(), 20);
        // Turned end for end about z -5: the faced-off front is dropped, the
        // stock runs from the old back end (now the front) to the old face.
        let spec = first.carried(true, -10.).unwrap();
        assert_eq!([spec.z_min_mm, spec.z_max_mm], [-10., 0.]);
        assert_eq!([spec.bore_radius_mm, spec.outer_radius_mm], [0., 20.]);
        // Runs of equal cells are one section each.
        assert_eq!(spec.sections.len(), 4);
        let second = TurnStock::new(spec.clone()).unwrap();
        let reversed: Vec<TurnCell> = material.iter().rev().copied().collect();
        assert_eq!(second.cells(), &reversed[..]);
        // The same material: equal volume bounds.
        for (a, b) in first.volume().iter().zip(second.volume()) {
            assert!((a - b).abs() < 1e-9 * a.max(1.), "{a} {b}");
        }
        // Turned back, it is the first stock again (less its empty front).
        let back = TurnStock::new(second.carried(true, -10.).unwrap()).unwrap();
        assert_eq!(back.cells(), &material[..]);
        assert_eq!(back.spec().z_max_mm, 0.);
        // Moved along the axis only.
        let moved = first.carried(false, 3.).unwrap();
        assert_eq!([moved.z_min_mm, moved.z_max_mm], [-7., 3.]);
        assert_eq!(TurnStock::new(moved).unwrap().cells(), &material[..]);
        // The carried stock's wire form reads back to itself.
        let wire = serde_json::to_string(&spec).unwrap();
        assert_eq!(serde_json::from_str::<TurnStockSpec>(&wire).unwrap(), spec);
        // Nothing left: nothing to carry.
        let mut gone = first.clone();
        for cell in &mut gone.cells {
            cell.outer = cell.inner;
        }
        let error = gone.carried(true, 0.).unwrap_err();
        assert!(error.contains("no material left"), "{error}");
        assert!(first.carried(true, f64::NAN).is_err());
    }

    #[test]
    fn a_stock_carried_onto_another_grid_is_bounded_on_both_sides() {
        // 11.7 mm long: the last cell is 0.2 mm, and reversed the cells no
        // longer fall on the new stock's bins.
        let mut first = turned(1.7);
        // Material up to the very end, so the short cell is carried.
        for cell in &mut first.cells {
            if cell.outer.upper_mm == 0. {
                cell.outer.upper_mm = 3.;
                cell.outer.lower_mm = 3.;
            }
        }
        let shift = -8.3;
        let second = TurnStock::new(first.carried(true, shift).unwrap()).unwrap();
        assert_eq!(second.spec().z_min_mm, shift - 1.7);
        let mut widened = 0;
        for (i, new) in second.cells().iter().enumerate() {
            let [za, zb] = second.bin(i);
            // Every old cell this bin shares length with lies within its
            // bounds, and the bounds are attained (nothing looser).
            let mut hull: Option<[[f64; 2]; 2]> = None;
            for (k, old) in first.cells().iter().enumerate() {
                let [a, b] = first.bin(k);
                let (a, b) = (shift - b, shift - a);
                if b.min(zb) - a.max(za) <= 1e-9 {
                    continue;
                }
                let o = bounds(old);
                hull = Some(match hull {
                    None => o,
                    Some(h) => [
                        [h[0][0].min(o[0][0]), h[0][1].max(o[0][1])],
                        [h[1][0].min(o[1][0]), h[1][1].max(o[1][1])],
                    ],
                });
            }
            assert_eq!(bounds(new), hull.unwrap(), "bin {i}");
            widened += usize::from(new.outer.lower_mm < new.outer.upper_mm);
        }
        // More bins are known only within bounds than the one cell of the
        // first stock: each step now falls inside a bin.
        assert!(widened > 1, "{widened}");
    }
}
