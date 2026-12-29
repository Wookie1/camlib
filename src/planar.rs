//! Constructed line/arc regions. Offsets, simple-loop booleans, and guarded
//! sparse-component differences retain arcs. General topology falls back to
//! bounded chord/quantization approximation.
//! Reported error budgets are engineering bounds, not certified interval proofs.
use crate::{Fixture, Point, Verdict, geometry::Region};
use cavalier_contours::{
    core::math::Vector2,
    polyline::*,
    shape_algorithms::{Shape, ShapeOffsetOptions},
};
use clipper2_rust::{ClipType, Clipper64, FillRule, Paths64, Point64};
use serde::{Deserialize, Serialize};
pub(crate) mod chain;
mod components;
mod constructed;
mod difference;
mod envelope;
mod offset;
pub(crate) mod segment_distance;

/// Each vertex is [x_mm, y_mm, bulge_to_next], bulge=tan(signed_sweep/4).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Boundary {
    pub vertices: Vec<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub outer: Boundary,
    #[serde(default)]
    pub holes: Vec<Boundary>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlanarRegion {
    pub version: u32,
    pub units: String,
    pub name: String,
    pub boundary_error_mm: f64,
    pub components: Vec<Component>,
    #[serde(default)]
    pub source: serde_json::Value,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConstructionOptions {
    pub tolerance_mm: f64,
}
impl Default for ConstructionOptions {
    fn default() -> Self {
        Self { tolerance_mm: 1e-5 }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Boolean {
    Union,
    Intersection,
    Difference,
    Xor,
}
impl From<Boolean> for ClipType {
    fn from(operation: Boolean) -> Self {
        match operation {
            Boolean::Union => Self::Union,
            Boolean::Intersection => Self::Intersection,
            Boolean::Difference => Self::Difference,
            Boolean::Xor => Self::Xor,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct RegionSummary {
    pub components: usize,
    pub holes: usize,
    pub segments: usize,
    pub arc_segments: usize,
    pub area_mm2: f64,
    pub numerical_guard_mm: f64,
    pub boundary_error_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct RegionQuery {
    pub verdict: Verdict,
    pub signed_clearance_mm: Option<f64>,
    pub uncertainty_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct Construction {
    pub region: PlanarRegion,
    pub backend: String,
    pub tolerance_mm: f64,
    pub before_components: usize,
    pub after_components: usize,
    pub before_holes: usize,
    pub after_holes: usize,
    pub applied_offset_mm: Option<f64>,
    pub requested_clearance_mm: Option<f64>,
    pub chord_error_mm: f64,
    pub quantization_grid_mm: f64,
    pub normalization_error_mm: f64,
    pub normalized_vertices: usize,
    pub operand_sources: Vec<serde_json::Value>,
    pub diagnostics: Vec<String>,
}

/// A kernel result retaining the exact validated region used for its report.
/// Shared access is immutable; consuming parts produces independent owned values.
/// Raw authored geometry still enters through `PlanarRegion::prepare`.
pub struct PreparedConstruction {
    report: Construction,
    region: PreparedRegion,
}
impl PreparedConstruction {
    pub fn report(&self) -> &Construction {
        &self.report
    }
    pub fn region(&self) -> &PreparedRegion {
        &self.region
    }
    pub fn into_parts(self) -> (Construction, PreparedRegion) {
        (self.report, self.region)
    }
}

pub struct PreparedRegion {
    definition: PlanarRegion,
    shape: Shape<f64>,
    origin: Point,
    options: ConstructionOptions,
    epsilon: f64,
    linear_components: Option<Vec<Region>>,
    boundary_owners: Vec<usize>,
}

impl PlanarRegion {
    /// `prepare`, where the region may touch itself corner to corner (a face
    /// between two parts that stand so): it is parted there by a square of
    /// `corner_contacts`, its arcs taken as chords within `chord_mm`.
    pub(crate) fn prepare_parted(
        &self,
        options: ConstructionOptions,
        chord_mm: f64,
    ) -> Result<PreparedRegion, String> {
        let refusal = match self.prepare(options) {
            Ok(region) => return Ok(region),
            Err(refusal) => refusal,
        };
        let tolerance = options.tolerance_mm;
        let grid = (tolerance / 128.).max(1e-8);
        let parted = || -> Result<PreparedRegion, String> {
            let mut paths = Paths64::new();
            let mut frame: Option<PreparedRegion> = None;
            for c in &self.components {
                for (k, b) in std::iter::once(&c.outer).chain(&c.holes).enumerate() {
                    let alone = PlanarRegion {
                        components: vec![Component {
                            outer: b.clone(),
                            holes: vec![],
                        }],
                        ..self.clone()
                    }
                    .prepare(options)?;
                    let frame = frame.get_or_insert(alone.definition.clone().prepare(options)?);
                    for mut path in integer_paths(&alone, frame.origin, grid, chord_mm)? {
                        if (twice_area(&vec![path.clone()]) > 0) != (k == 0) {
                            path.reverse();
                        }
                        paths.push(path);
                    }
                }
            }
            let frame = frame.ok_or("region has no loops")?;
            let (squares, widest) =
                corner_contacts(&paths, grid, tolerance).ok_or("no corner contacts")?;
            let mut clipper = Clipper64::new();
            clipper.add_subject(&paths);
            clipper.add_clip(&squares);
            let mut closed = Paths64::new();
            if !clipper.execute(ClipType::Difference, FillRule::NonZero, &mut closed, None) {
                return Err("integer boolean backend failed".into());
            }
            let error = self.boundary_error_mm + tolerance + chord_mm + 2. * widest;
            let built = frame.integer_result(closed, "parted", error, chord_mm, grid)?;
            // All of it but at those corners.
            let of = loops_as_components(&paths, grid, frame.origin);
            let made = &built.region.definition.components;
            let most = tolerance + built.report.normalization_error_mm + 2. * widest;
            offset::check::combined::check([&of, &of], Boolean::Union, made, most)
                .map_err(|miss| miss.to_string())?;
            Ok(built.into_parts().1)
        };
        parted().map_err(|_| refusal)
    }
    /// Internal generated geometry only: preserve the cleanup displacement as
    /// source uncertainty before validating. Caller input still uses `prepare`.
    pub(crate) fn prepare_generated(
        mut self,
        options: ConstructionOptions,
    ) -> Result<PreparedRegion, String> {
        let (error, _) = constructed::normalize(&mut self.components, options.tolerance_mm)?;
        self.boundary_error_mm += error;
        self.prepare(options)
    }
    pub fn from_fixture(f: &Fixture) -> Self {
        let boundary = |points: &[Point]| Boundary {
            vertices: points.iter().map(|p| [p[0], p[1], 0.]).collect(),
        };
        Self {
            version: f.version,
            units: f.units.clone(),
            name: f.name.clone(),
            boundary_error_mm: f.boundary_error_mm,
            components: vec![Component {
                outer: boundary(&f.outer),
                holes: f.holes.iter().map(|h| boundary(h)).collect(),
            }],
            source: f.source.clone(),
        }
    }
    pub fn circle(name: &str, center: Point, radius: f64) -> Result<Self, String> {
        if !radius.is_finite()
            || !(1e-6..=1e6).contains(&radius)
            || !center.iter().all(|v| v.is_finite())
        {
            return Err("circle needs finite center and positive radius in [1e-6,1e6] mm".into());
        }
        Ok(Self {
            version: 1,
            units: "mm".into(),
            name: name.into(),
            boundary_error_mm: 0.,
            source: serde_json::Value::Null,
            components: vec![Component {
                outer: Boundary {
                    vertices: vec![
                        [center[0] - radius, center[1], 1.],
                        [center[0] + radius, center[1], 1.],
                    ],
                },
                holes: vec![],
            }],
        })
    }
    pub fn prepare(&self, options: ConstructionOptions) -> Result<PreparedRegion, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.prepare");
        if self.version != 1
            || self.units != "mm"
            || !self.boundary_error_mm.is_finite()
            || !(0.0..=1.0).contains(&self.boundary_error_mm)
        {
            return Err(
                "planar region needs version 1, mm and finite boundary_error_mm in [0,1]".into(),
            );
        }
        if !options.tolerance_mm.is_finite() || !(1e-7..=0.01).contains(&options.tolerance_mm) {
            return Err("construction tolerance must be finite, in [1e-7,0.01] mm".into());
        }
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for b in self
            .components
            .iter()
            .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        {
            for v in &b.vertices {
                if !v.iter().all(|n| n.is_finite())
                    || v[0].abs() > 1e6
                    || v[1].abs() > 1e6
                    || v[2].abs() > 1.
                {
                    return Err("boundary vertices require finite coordinates within ±1e6 mm and bulge within [-1,1]".into());
                }
                for k in 0..2 {
                    min[k] = min[k].min(v[k]);
                    max[k] = max[k].max(v[k]);
                }
            }
        }
        let origin = if self.components.is_empty() {
            [0.; 2]
        } else {
            [(min[0] + max[0]) / 2., (min[1] + max[1]) / 2.]
        };
        let magnitude = min
            .into_iter()
            .chain(max)
            .map(f64::abs)
            .filter(|x| x.is_finite())
            .fold(1., f64::max);
        let epsilon = options.tolerance_mm / 32.;
        if epsilon < 1e-9_f64.max(256. * f64::EPSILON * magnitude) {
            return Err("requested construction tolerance is below numerical resolution at these coordinates".into());
        }
        let mut plines = Vec::new();
        let mut canonical = self.clone();
        let mut outer_indexes = Vec::new();
        let mut component_ranges = Vec::new();
        let mut owners = Vec::new();
        let mut linear_components = Vec::new();
        let all_linear = self
            .components
            .iter()
            .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
            .all(|b| b.vertices.iter().all(|v| v[2] == 0.));
        #[cfg(feature = "profile-planning")]
        let boundary_profile = crate::planning_profile::span("planar.prepare_boundaries");
        for (ci, c) in self.components.iter().enumerate() {
            let begin = plines.len();
            outer_indexes.push(begin);
            let component_linear = std::iter::once(&c.outer)
                .chain(&c.holes)
                .all(|b| b.vertices.iter().all(|v| v[2] == 0.));
            for (bi, b) in std::iter::once(&c.outer).chain(&c.holes).enumerate() {
                // A curved sibling must not bypass exact validation of a
                // straight loop. Fully linear components are checked together
                // below, including their hole relationships.
                if !component_linear && b.vertices.iter().all(|v| v[2] == 0.) {
                    Region::prepare(&Fixture {
                        version: 1,
                        units: "mm".into(),
                        name: self.name.clone(),
                        boundary_error_mm: self.boundary_error_mm,
                        outer: b.vertices.iter().map(|v| [v[0], v[1]]).collect(),
                        holes: vec![],
                        source: serde_json::Value::Null,
                        checks: vec![],
                    })
                    .map_err(|e| format!("component {ci}, boundary {bi}: {e}"))?;
                }
                let mut pline = boundary_to_polyline(b, origin, epsilon)
                    .map_err(|e| format!("component {ci}, boundary {bi}: {e}"))?;
                let should_ccw = bi == 0;
                if (pline.area() > 0.) != should_ccw {
                    pline.invert_direction_mut();
                }
                let canonical_boundary = polyline_to_boundary(&pline, origin);
                if bi == 0 {
                    canonical.components[ci].outer = canonical_boundary;
                } else {
                    canonical.components[ci].holes[bi - 1] = canonical_boundary;
                }
                plines.push(pline);
                owners.push(ci);
            }
            component_ranges.push(begin..plines.len());
            // Exact-predicate polygon validation remains independent of the arc
            // construction backend for straight-sided inputs.
            if component_linear {
                let f = Fixture {
                    version: 1,
                    units: "mm".into(),
                    name: self.name.clone(),
                    boundary_error_mm: self.boundary_error_mm,
                    outer: c.outer.vertices.iter().map(|v| [v[0], v[1]]).collect(),
                    holes: c
                        .holes
                        .iter()
                        .map(|b| b.vertices.iter().map(|v| [v[0], v[1]]).collect())
                        .collect(),
                    source: serde_json::Value::Null,
                    checks: vec![],
                };
                let prepared = Region::prepare(&f).map_err(|e| format!("component {ci}: {e}"))?;
                if all_linear {
                    linear_components.push(prepared);
                }
            }
        }
        #[cfg(feature = "profile-planning")]
        drop(boundary_profile);
        #[cfg(feature = "profile-planning")]
        let relations_profile = crate::planning_profile::span("planar.prepare_relations");
        let mut touching_components = std::collections::BTreeSet::new();
        let extents: Vec<_> = plines.iter().map(|p| p.extents().unwrap()).collect();
        for i in 0..plines.len() {
            for j in i + 1..plines.len() {
                let (a, b) = (&extents[i], &extents[j]);
                if a.max_x < b.min_x || b.max_x < a.min_x || a.max_y < b.min_y || b.max_y < a.min_y
                {
                    continue;
                }
                let intersects = plines[i].find_intersects_opt(
                    &plines[j],
                    &FindIntersectsOptions {
                        pos_equal_eps: epsilon,
                        ..Default::default()
                    },
                );
                if owners[i] != owners[j] && !intersects.basic_intersects.is_empty() {
                    touching_components
                        .insert((owners[i].min(owners[j]), owners[i].max(owners[j])));
                }
                // Distinct positive-area components may meet at explicit
                // vertices (e.g. XOR at a cutout corner). Such point contacts
                // do not imply an area-connected machining passage.
                let vertex_contact = owners[i] != owners[j]
                    && intersects.basic_intersects.iter().all(|hit| {
                        let endpoint = |p: &Polyline<f64>, index: usize| {
                            let a = p.at(index);
                            let b = p.at((index + 1) % p.vertex_count());
                            (a.x - hit.point.x).hypot(a.y - hit.point.y) <= epsilon
                                || (b.x - hit.point.x).hypot(b.y - hit.point.y) <= epsilon
                        };
                        endpoint(&plines[i], hit.start_index1)
                            && endpoint(&plines[j], hit.start_index2)
                    });
                if !intersects.overlapping_intersects.is_empty()
                    || !intersects.basic_intersects.is_empty() && !vertex_contact
                {
                    let at = intersects
                        .basic_intersects
                        .first()
                        .map(|hit| hit.point)
                        .or_else(|| intersects.overlapping_intersects.first().map(|o| o.point1))
                        .map(|p| format!(" near ({}, {})", p.x + origin[0], p.y + origin[1]))
                        .unwrap_or_default();
                    return Err(format!(
                        "boundaries {i} and {j} intersect or touch{at}; topology ambiguous at requested tolerance"
                    ));
                }
            }
        }
        for range in &component_ranges {
            let outer = &plines[range.start];
            for i in range.start + 1..range.end {
                let p = plines[i].at(0).pos();
                if outer.winding_number(p) == 0 {
                    return Err("hole lies outside its component outer boundary".into());
                }
                for (j, sibling) in plines
                    .iter()
                    .enumerate()
                    .take(range.end)
                    .skip(range.start + 1)
                {
                    if i != j && sibling.winding_number(p) != 0 {
                        return Err("holes overlap or nest within one component".into());
                    }
                }
            }
        }
        #[cfg(feature = "profile-planning")]
        drop(relations_profile);
        #[cfg(feature = "profile-planning")]
        let _overlap_profile = crate::planning_profile::span("planar.prepare_overlaps");
        for (i, &oi) in outer_indexes.iter().enumerate() {
            for (j, r) in component_ranges.iter().enumerate() {
                if i == j {
                    continue;
                }
                let (a, b) = (&extents[oi], &extents[r.start]);
                if a.max_x < b.min_x || b.max_x < a.min_x || a.max_y < b.min_y || b.max_y < a.min_y
                {
                    continue;
                }
                // With crossings excluded and no point contacts, winding is
                // constant along this connected outer loop. One midpoint away
                // from all boundaries proves its containment relation. Shared
                // vertices can change that relation: inspect EVERY intervening
                // segment in that case, as before. Near-boundary samples also
                // retain the exhaustive fallback rather than choosing a side.
                let disjoint_boundaries = !touching_components.contains(&(i.min(j), i.max(j)));
                for (a, b) in plines[oi].iter_segments() {
                    let p = seg_midpoint(a, b);
                    let winding = plines[r.clone()]
                        .iter()
                        .map(|b| b.winding_number(p))
                        .sum::<i32>();
                    if winding != 0 || disjoint_boundaries {
                        let distance = plines[r.clone()]
                            .iter()
                            .map(|b| b.closest_point(p, epsilon).unwrap().distance)
                            .fold(f64::INFINITY, f64::min);
                        if distance > epsilon {
                            if winding != 0 {
                                return Err(
                                    "filled components overlap or nest outside holes".into()
                                );
                            }
                            break;
                        }
                    }
                }
            }
        }
        // Shape::from_plines preserves input order within its CCW/CW partitions.
        // All validated outers are CCW and holes CW; no loop can be filtered out.
        let boundary_owners = (0..canonical.components.len())
            .chain(
                canonical
                    .components
                    .iter()
                    .enumerate()
                    .flat_map(|(i, c)| std::iter::repeat_n(i, c.holes.len())),
            )
            .collect();
        Ok(PreparedRegion {
            boundary_owners,
            definition: canonical,
            shape: Shape::from_plines(plines),
            origin,
            options,
            epsilon,
            linear_components: all_linear.then_some(linear_components),
        })
    }
}

fn boundary_to_polyline(
    b: &Boundary,
    origin: Point,
    epsilon: f64,
) -> Result<Polyline<f64>, String> {
    if b.vertices.len() < 2 {
        return Err(
            "closed boundary needs at least two arc vertices or three line vertices".into(),
        );
    }
    let mut p = Polyline::new_closed();
    for v in &b.vertices {
        p.add(v[0] - origin[0], v[1] - origin[1], v[2]);
    }
    for (index, (a, b)) in p.iter_segments().enumerate() {
        if (a.x - b.x).hypot(a.y - b.y) < 1e-6_f64.max(8. * epsilon) {
            return Err(format!(
                "boundary has a zero/short edge below construction resolution (omit closing duplicate): ({}, {}) -> ({}, {}), length {}; edge {index}/{}; local neighbors {:?}",
                a.x,
                a.y,
                b.x,
                b.y,
                (a.x - b.x).hypot(a.y - b.y),
                p.vertex_count(),
                boundary_neighbors(&p, index)
            ));
        }
        if a.bulge != 0. {
            if a.bulge_is_zero() {
                return Err("arc bulge is below backend resolution; supply an explicit bounded chord approximation".into());
            }
            let (radius, center) = seg_arc_radius_and_center(a, b);
            if !radius.is_finite()
                || !(1e-6..=1e6).contains(&radius)
                || !center.x.is_finite()
                || !center.y.is_finite()
            {
                return Err("arc radius outside supported [1e-6,1e6] mm range".into());
            }
        }
    }
    if p.vertex_count() == 2 && p.iter_vertexes().all(|v| v.bulge == 0.) {
        return Err("two straight vertices do not enclose area".into());
    }
    let ext = p.extents().ok_or("empty boundary")?;
    if [
        ext.min_x + origin[0],
        ext.max_x + origin[0],
        ext.min_y + origin[1],
        ext.max_y + origin[1],
    ]
    .iter()
    .any(|v| !v.is_finite() || v.abs() > 1e6)
    {
        return Err("boundary arc leaves supported coordinate range".into());
    }
    if p.area().abs() <= epsilon * epsilon * 64. {
        return Err("boundary has zero area or is below construction resolution".into());
    }
    // Straight loops are validated by M0's exact orientation predicates. The
    // arc backend's fuzzy self-intersection scan can misclassify short nearly
    // parallel chords as overlaps; it is not used as a polygon validator.
    if p.iter_vertexes().any(|v| v.bulge != 0.) {
        let mut intersect = None;
        p.visit_self_intersects_opt(
            &mut |i: PlineIntersect<f64>| {
                if let PlineIntersect::Overlapping(hit) = &i
                    && adjacent_lines_only_share_vertex(&p, hit.start_index1, hit.start_index2)
                {
                    return cavalier_contours::core::Control::Continue;
                }
                intersect = Some(i);
                cavalier_contours::core::Control::Break(())
            },
            &PlineSelfIntersectOptions {
                pos_equal_eps: epsilon,
                ..Default::default()
            },
        );
        if let Some(intersect) = intersect {
            let (a, b) = match &intersect {
                PlineIntersect::Basic(i) => (i.start_index1, i.start_index2),
                PlineIntersect::Overlapping(i) => (i.start_index1, i.start_index2),
            };
            return Err(format!(
                "boundary self-intersects or backtracks: {intersect:?}; vertices {}; local neighbors {:?} and {:?}",
                p.vertex_count(),
                boundary_neighbors(&p, a),
                boundary_neighbors(&p, b)
            ));
        }
    }
    Ok(p)
}

/// The arc backend can report overlapping adjacent short chords in a mixed
/// loop. Strictly ordered projections on either axis prove that two straight
/// segments share just the middle vertex, independently of the backend.
fn adjacent_lines_only_share_vertex(p: &Polyline<f64>, i: usize, j: usize) -> bool {
    let n = p.vertex_count();
    let first = if (i + 1) % n == j {
        i
    } else if (j + 1) % n == i {
        j
    } else {
        return false;
    };
    let a = p.at(first);
    let b = p.at((first + 1) % n);
    let c = p.at((first + 2) % n);
    let ordered = |a, b, c| (a < b && b < c) || (c < b && b < a);
    a.bulge == 0. && b.bulge == 0. && (ordered(a.x, b.x, c.x) || ordered(a.y, b.y, c.y))
}

fn boundary_neighbors(p: &Polyline<f64>, index: usize) -> [[f64; 3]; 4] {
    std::array::from_fn(|i| {
        let v = p.at((index + p.vertex_count() - 1 + i) % p.vertex_count());
        [v.x, v.y, v.bulge]
    })
}

fn polyline_to_boundary(p: &Polyline<f64>, origin: Point) -> Boundary {
    Boundary {
        vertices: p
            .iter_vertexes()
            .map(|v| [v.x + origin[0], v.y + origin[1], v.bulge])
            .collect(),
    }
}

fn group_loops(
    mut positives: Vec<Polyline<f64>>,
    mut negatives: Vec<Polyline<f64>>,
    origin: Point,
) -> Result<Vec<Component>, String> {
    // Cavalier can return a closed segment traversed in both directions.
    // This has zero winding everywhere off the segment and encloses no
    // area. Keep curved two-vertex loops and validate all retained geometry.
    let has_boundary = |p: &Polyline<f64>| {
        !p.is_closed
            || p.vertex_count() != 2
            || p.iter_vertexes()
                .any(|v| v.bulge != 0. || !v.x.is_finite() || !v.y.is_finite())
    };
    positives.retain(has_boundary);
    negatives.retain(has_boundary);
    for p in &mut positives {
        if p.area() < 0. {
            p.invert_direction_mut();
        }
    }
    for p in &mut negatives {
        if p.area() > 0. {
            p.invert_direction_mut();
        }
    }
    let mut components: Vec<_> = positives
        .iter()
        .map(|p| Component {
            outer: polyline_to_boundary(p, origin),
            holes: vec![],
        })
        .collect();
    for hole in negatives {
        let point = hole.at(0).pos();
        let parent = positives
            .iter()
            .enumerate()
            .filter(|(_, p)| p.winding_number(point) != 0)
            .min_by(|(_, a), (_, b)| a.area().abs().total_cmp(&b.area().abs()))
            .map(|(i, _)| i)
            .ok_or("construction produced a hole without an enclosing component")?;
        components[parent]
            .holes
            .push(polyline_to_boundary(&hole, origin));
    }
    Ok(components)
}

/// How much finer the arc kernel is told to tell points apart when its first
/// result was off (`PreparedRegion::offset_again`).
const FINER: f64 = 32.;
/// How much finer the integer kernel's grid is when its first result was off.
const FINER_GRID: f64 = 1.7;
const BOOLEAN_AGAIN_FINER: &str =
    "the first boolean was not where it belongs and was made again with a finer joining distance";

/// Why an offset or a boolean was not made.
struct NotMade {
    why: String,
    /// It was made and is off; else it is no region.
    off: bool,
}

/// The sagitta of the chords of a swept disk's outline, as a part of its
/// radius (`PreparedRegion::subtract_chain_sweeps`): 157 chords to a circle.
const SWEEP_SAGITTA: f64 = 2e-4;

impl PreparedRegion {
    pub fn definition(&self) -> &PlanarRegion {
        &self.definition
    }
    pub fn summary(&self) -> RegionSummary {
        let all = self.shape.ccw_plines.iter().chain(&self.shape.cw_plines);
        let (mut area, mut segments, mut arcs) = (0., 0, 0);
        for p in all {
            area += p.polyline.area();
            segments += p.polyline.vertex_count();
            arcs += p.polyline.iter_vertexes().filter(|v| v.bulge != 0.).count();
        }
        RegionSummary {
            components: self.definition.components.len(),
            holes: self.shape.cw_plines.len(),
            segments,
            arc_segments: arcs,
            area_mm2: area,
            numerical_guard_mm: self.epsilon,
            boundary_error_mm: self.definition.boundary_error_mm,
        }
    }
    /// Every boundary segment (outer loops and holes) as a line or arc
    /// piece in the region's coordinates, for distance bounds
    /// (`segment_distance`).
    pub(crate) fn boundary_pieces(&self) -> Vec<segment_distance::Piece> {
        use segment_distance::Piece;
        let o = self.origin;
        let mut pieces = Vec::new();
        for b in self.shape.ccw_plines.iter().chain(&self.shape.cw_plines) {
            for (v1, v2) in b.polyline.iter_segments() {
                let a = [v1.x + o[0], v1.y + o[1]];
                let e = [v2.x + o[0], v2.y + o[1]];
                if v1.bulge_is_zero() {
                    pieces.push(Piece::Line { a, b: e });
                } else {
                    let (radius, c) = seg_arc_radius_and_center(v1, v2);
                    let center = [c.x + o[0], c.y + o[1]];
                    let angle = (a[1] - center[1]).atan2(a[0] - center[0]);
                    let sweep = 4. * v1.bulge.atan();
                    // The pline's own ends, which the arc's circle holds
                    // within rounding (covered by the caller's slack).
                    pieces.push(Piece::Arc {
                        a,
                        b: e,
                        center,
                        radius,
                        angle,
                        sweep,
                    });
                }
            }
        }
        pieces
    }
    /// The numerical guard of the region's own arithmetic.
    pub(crate) fn numerical_guard_mm(&self) -> f64 {
        self.epsilon
    }
    /// The region's bounding box `[min x, min y, max x, max y]` (outer
    /// loops, arcs included), or None when it is empty.
    pub(crate) fn bounds(&self) -> Option<[f64; 4]> {
        let mut result: Option<[f64; 4]> = None;
        for b in &self.shape.ccw_plines {
            let e = b.polyline.extents()?;
            let r = [
                e.min_x + self.origin[0],
                e.min_y + self.origin[1],
                e.max_x + self.origin[0],
                e.max_y + self.origin[1],
            ];
            result = Some(result.map_or(r, |a| {
                [
                    a[0].min(r[0]),
                    a[1].min(r[1]),
                    a[2].max(r[2]),
                    a[3].max(r[3]),
                ]
            }));
        }
        result
    }
    pub fn query(&self, p: Point) -> Result<RegionQuery, String> {
        if !p.iter().all(|v| v.is_finite() && v.abs() <= 1e6) {
            return Err("query point must be finite, within ±1e6 mm".into());
        }
        let uncertainty = self.definition.boundary_error_mm + self.options.tolerance_mm;
        if self.definition.components.is_empty() {
            return Ok(RegionQuery {
                verdict: Verdict::Blocked,
                signed_clearance_mm: None,
                uncertainty_mm: uncertainty,
            });
        }
        if let Some(components) = &self.linear_components {
            let mut inside = false;
            let mut nearest = f64::INFINITY;
            for c in components {
                let d = c.clearance(p)?;
                inside |= d >= 0.;
                nearest = nearest.min(d.abs());
            }
            let signed = if inside { nearest } else { -nearest };
            return Ok(RegionQuery {
                verdict: if signed > uncertainty {
                    Verdict::Allowed
                } else if signed < -uncertainty {
                    Verdict::Blocked
                } else {
                    Verdict::Uncertain
                },
                signed_clearance_mm: Some(signed),
                uncertainty_mm: uncertainty,
            });
        }
        let p = Vector2::new(p[0] - self.origin[0], p[1] - self.origin[1]);
        let mut winding = 0;
        let mut nearest = f64::INFINITY;
        for b in self.shape.ccw_plines.iter().chain(&self.shape.cw_plines) {
            winding += b.polyline.winding_number(p);
            nearest = nearest.min(
                b.polyline
                    .closest_point(p, self.epsilon)
                    .ok_or("empty prepared boundary")?
                    .distance,
            );
        }
        let signed = if winding != 0 { nearest } else { -nearest };
        let verdict = if signed > uncertainty {
            Verdict::Allowed
        } else if signed < -uncertainty {
            Verdict::Blocked
        } else {
            Verdict::Uncertain
        };
        Ok(RegionQuery {
            verdict,
            signed_clearance_mm: Some(signed),
            uncertainty_mm: uncertainty,
        })
    }
    fn finish(
        &self,
        mut components: Vec<Component>,
        backend: &str,
        error: f64,
        delta: Option<f64>,
        chord: f64,
        grid: f64,
    ) -> Result<PreparedConstruction, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.finish");
        let (mut normalization_error_mm, mut normalized_vertices) =
            constructed::normalize(&mut components, self.options.tolerance_mm)?;
        let (curve_error, curve_vertices) = constructed::normalize_short_curves(
            &mut components,
            self.options.tolerance_mm - normalization_error_mm,
        )?;
        normalization_error_mm += curve_error;
        normalized_vertices += curve_vertices;
        let region = PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: self.definition.name.clone(),
            components,
            boundary_error_mm: error + normalization_error_mm,
            source: self.definition.source.clone(),
        };
        let checked = region.prepare(self.options).map_err(|e| {
            let prefixes: Vec<_> = region
                .components
                .iter()
                .take(2)
                .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes).take(3))
                .map(|b| &b.vertices[..b.vertices.len().min(64)])
                .collect();
            format!(
                "constructed region failed topology validation: {e}; boundary prefixes {prefixes:?}"
            )
        })?;
        let before = self.summary();
        let after = checked.summary();
        let mut diagnostics=vec!["finite-precision construction with an engineering error budget; not a certified interval result".into()];
        if normalized_vertices > 0 {
            diagnostics.push(format!("collapsed {normalized_vertices} generated vertices through exact duplicate straight edges, chord-shadowed lenses or empty bounded arc/line deformation patches; added boundary error {normalization_error_mm} mm"));
        }
        if before.components != after.components || before.holes != after.holes {
            diagnostics.push(format!(
                "topology changed: {} components/{} holes -> {} components/{} holes",
                before.components, before.holes, after.components, after.holes
            ));
        }
        if after.components == 0 {
            diagnostics.push("empty positive-area result; no closed machining region remains at this offset/tolerance".into());
        }
        let report = Construction {
            region: checked.definition.clone(),
            backend: backend.into(),
            tolerance_mm: self.options.tolerance_mm,
            before_components: before.components,
            after_components: after.components,
            before_holes: before.holes,
            after_holes: after.holes,
            applied_offset_mm: delta,
            requested_clearance_mm: None,
            chord_error_mm: chord,
            quantization_grid_mm: grid,
            normalization_error_mm,
            normalized_vertices,
            operand_sources: vec![self.definition.source.clone()],
            diagnostics,
        };
        Ok(PreparedConstruction {
            report,
            region: checked,
        })
    }
    /// Positive distance erodes filled area; negative distance expands it.
    pub fn offset(&self, delta_mm: f64) -> Result<Construction, String> {
        self.offset_prepared(delta_mm).map(|r| r.report)
    }
    /// Same construction/validation as `offset`, retaining its prepared result.
    pub fn offset_prepared(&self, delta_mm: f64) -> Result<PreparedConstruction, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.offset");
        if !delta_mm.is_finite() || delta_mm.abs() > 1e6 {
            return Err("offset must be finite, within ±1e6 mm".into());
        }
        if delta_mm == 0. || self.definition.components.is_empty() {
            return self.finish(
                self.definition.components.clone(),
                "identity",
                self.definition.boundary_error_mm,
                Some(delta_mm),
                0.,
                0.,
            );
        }
        let envelope = (delta_mm > 0.).then(|| self.erosion_envelope()).flatten();
        // The envelope is laid out about its own middle, which is not this
        // region's where it took a vertex off the outside.
        let (from, envelope_error, envelope_vertices) = match &envelope {
            Some((prepared, error, removed)) => (prepared, *error, *removed),
            None => (self, 0., 0),
        };
        let error = self.definition.boundary_error_mm + self.options.tolerance_mm + envelope_error;
        let mut result = match self.offset_arcs(from, delta_mm, self.epsilon, error) {
            Ok(made) => made,
            Err(first) => self.offset_again(from, delta_mm, error, first)?,
        };
        if envelope_vertices > 0 {
            result.report.normalization_error_mm += envelope_error;
            result.report.normalized_vertices += envelope_vertices;
            result.report.diagnostics.push(format!("conservatively simplified boundaries before erosion (machining space only shrinks); removed {envelope_vertices} intermediate vertices or shallow convex arcs (taken as their chords) with boundary displacement at most {envelope_error} mm; original clearance source retained"));
        }
        Ok(result)
    }
    /// The arc kernel's offset of `from`, measured. `epsilon_mm`: how near two
    /// points are one to it.
    fn offset_arcs(
        &self,
        from: &PreparedRegion,
        delta_mm: f64,
        epsilon_mm: f64,
        error: f64,
    ) -> Result<PreparedConstruction, NotMade> {
        let backend = "cavalier_contours_0.9.0";
        // A hole of nothing is no part of an offset: that is off.
        let made = offset::offset_components(&from.shape, delta_mm, epsilon_mm, from.origin)
            .map_err(|why| NotMade { why, off: true })?;
        let made = self
            .finish(made, backend, error, Some(delta_mm), 0., 0.)
            .map_err(|why| NotMade { why, off: false })?;
        self.check_offset(&from.definition, &made, delta_mm)?;
        Ok(made)
    }
    /// The offset where the kernel's first was off, or no region.
    ///
    /// On outlines of many short facets it can take two of its crossings for
    /// one, or drop the slice between them, and then close the gap by a
    /// straight line, millimetres off. Told to tell points apart 32 times
    /// finer it does not, but for a few: those are made by the integer kernel
    /// from chords, its rounds of chords too, which loses their arcs. Each is
    /// measured like the first. An offset that really touches itself is no
    /// region either way and stays refused: the caller knows what to do.
    fn offset_again(
        &self,
        from: &PreparedRegion,
        delta_mm: f64,
        error: f64,
        first: NotMade,
    ) -> Result<PreparedConstruction, String> {
        let second = match self.offset_arcs(from, delta_mm, self.epsilon / FINER, error) {
            Ok(mut made) => {
                made.report.diagnostics.push(
                    "the first offset was not where it belongs and was made again with a finer joining distance".into(),
                );
                return Ok(made);
            }
            Err(second) => second,
        };
        if !first.off && !second.off {
            return Err(first.why);
        }
        self.offset_chords(from, delta_mm, error)
            .map_err(|_| first.why)
    }
    /// The integer kernel's offset of `from`, of chords, measured.
    fn offset_chords(
        &self,
        from: &PreparedRegion,
        delta_mm: f64,
        error: f64,
    ) -> Result<PreparedConstruction, NotMade> {
        let not_made = |why: String| NotMade { why, off: false };
        let tolerance = self.options.tolerance_mm;
        let (grid, chord) = ((tolerance / 128.).max(1e-8), tolerance / 8.);
        // Numeric safety: well inside the integers a binary64 holds exactly.
        if delta_mm.abs() / grid > 1e13 {
            return Err(not_made("offset too large for its tolerance".into()));
        }
        let paths = integer_paths(from, self.origin, grid, chord).map_err(not_made)?;
        let mut kernel = clipper2_rust::ClipperOffset::new(2., chord / grid, false, false);
        kernel.add_paths(
            &paths,
            clipper2_rust::JoinType::Round,
            clipper2_rust::EndType::Polygon,
        );
        let mut closed = Paths64::new();
        kernel.execute(-delta_mm / grid, &mut closed);
        let backend = "clipper2_rust_1.2.0_chorded";
        let mut made = self
            .integer_result(closed, backend, error, chord, grid)
            .map_err(not_made)?;
        self.check_offset(&from.definition, &made, delta_mm)?;
        made.report.applied_offset_mm = Some(delta_mm);
        made.report.diagnostics.push(
            "the first offset was not where it belongs and was made again from chords: it has no arcs".into(),
        );
        Ok(made)
    }
    /// The kernel's word is not taken for an offset: it is measured against
    /// `from`, what it was made from, and against this region where that is
    /// its envelope (`offset::check`).
    fn check_offset(
        &self,
        from: &PlanarRegion,
        made: &PreparedConstruction,
        delta_mm: f64,
    ) -> Result<(), NotMade> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.check_offset");
        let tolerance = self.options.tolerance_mm + made.report.normalization_error_mm;
        let result = &made.region.definition.components;
        let asked = offset::check::Asked {
            offset: delta_mm,
            tolerance,
        };
        offset::check::offset(&from.components, result, asked)
            .and_then(|()| {
                if std::ptr::eq(from, &self.definition) {
                    return Ok(());
                }
                let least = delta_mm - tolerance;
                offset::check::keeps_off(&self.definition.components, result, least)
            })
            .map_err(|miss| NotMade {
                why: format!(
                    "the outline offset by {delta_mm} mm is not where it belongs, and was not used: {miss}"
                ),
                off: true,
            })
    }
    /// Extra erosion accounts for source/operation error in the engineering model.
    pub fn cutter_region(&self, radius_mm: f64, allowance_mm: f64) -> Result<Construction, String> {
        if !radius_mm.is_finite()
            || !allowance_mm.is_finite()
            || radius_mm < 0.
            || allowance_mm < 0.
            || radius_mm + allowance_mm > 1e6
        {
            return Err(
                "cutter radius/allowance must be finite, nonnegative and sum to at most 1e6 mm"
                    .into(),
            );
        }
        let requested = radius_mm + allowance_mm;
        let mut result =
            self.offset(requested + self.definition.boundary_error_mm + self.options.tolerance_mm)?;
        result.requested_clearance_mm = Some(requested);
        result.diagnostics.push(
            "applied offset includes source boundary error and construction tolerance".into(),
        );
        Ok(result)
    }
    pub fn boolean(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
    ) -> Result<Construction, String> {
        self.boolean_prepared(other, operation).map(|r| r.report)
    }
    /// Same construction/validation as `boolean`, retaining its prepared result.
    pub fn boolean_prepared(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
    ) -> Result<PreparedConstruction, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.boolean");
        if self.options.tolerance_mm != other.options.tolerance_mm {
            return Err("boolean operands must use the same construction tolerance".into());
        }
        let error = self
            .definition
            .boundary_error_mm
            .max(other.definition.boundary_error_mm)
            + self.options.tolerance_mm;
        if self.definition.components.is_empty() || other.definition.components.is_empty() {
            let left_empty = self.definition.components.is_empty();
            let components = match operation {
                Boolean::Union | Boolean::Xor => {
                    if left_empty {
                        other.definition.components.clone()
                    } else {
                        self.definition.components.clone()
                    }
                }
                Boolean::Intersection => Vec::new(),
                Boolean::Difference => {
                    if left_empty {
                        Vec::new()
                    } else {
                        self.definition.components.clone()
                    }
                }
            };
            let mut output = self.finish(components, "set_identity", error, None, 0., 0.)?;
            output
                .report
                .operand_sources
                .push(other.definition.source.clone());
            return Ok(output);
        }
        let simple = self.definition.components.len() == 1
            && other.definition.components.len() == 1
            && self.definition.components[0].holes.is_empty()
            && other.definition.components[0].holes.is_empty()
            // The arc backend's fuzzy coincident-line stitching can create
            // tiny loops or assert on nearly coincident straight boundaries.
            // Linear inputs use the existing bounded integer kernel; retaining
            // actual arcs is the reason to choose this simple-loop backend.
            && (self.linear_components.is_none() || other.linear_components.is_none());
        if simple {
            return match self.boolean_arcs(other, operation, self.epsilon, error) {
                Ok(made) => Ok(made),
                Err(first) => self.boolean_again(other, operation, error, first),
            };
        }
        if matches!(operation, Boolean::Difference)
            && (self.linear_components.is_none() || other.linear_components.is_none())
        {
            let mut first = None;
            for epsilon in [self.epsilon, self.epsilon / FINER] {
                let Some(mut made) = difference::analytic(self, other, error, epsilon) else {
                    break;
                };
                match self.check_boolean(other, operation, &made) {
                    Ok(()) if first.is_none() => return Ok(made),
                    Ok(()) => {
                        made.report.diagnostics.push(BOOLEAN_AGAIN_FINER.into());
                        return Ok(made);
                    }
                    Err(off) => first = first.or(Some(off)),
                }
            }
            if let Some(first) = first {
                return self
                    .boolean_chords(other, operation, error)
                    .map_err(|_| first.why);
            }
        }
        self.integer_boolean_prepared(other, operation, error)
    }
    /// The arc kernel's boolean of two regions of one loop each, measured.
    /// `epsilon_mm`: how near two points are one to it.
    fn boolean_arcs(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        epsilon_mm: f64,
        error: f64,
    ) -> Result<PreparedConstruction, NotMade> {
        let not_made = |why: String| NotMade { why, off: false };
        let a = &self.shape.ccw_plines[0].polyline;
        let b = boundary_to_polyline(
            &other.definition.components[0].outer,
            self.origin,
            self.epsilon,
        )
        .map_err(not_made)?;
        let op = match operation {
            Boolean::Union => BooleanOp::Or,
            Boolean::Intersection => BooleanOp::And,
            Boolean::Difference => BooleanOp::Not,
            Boolean::Xor => BooleanOp::Xor,
        };
        let result = a.boolean_opt(
            &b,
            op,
            &PlineBooleanOptions {
                pos_equal_eps: epsilon_mm,
                ..Default::default()
            },
        );
        if matches!(result.result_info, BooleanResultInfo::InvalidInput) {
            return Err(not_made("arc boolean backend rejected operands".into()));
        }
        // A hole of nothing is no part of any of them: that is off.
        let components = group_loops(
            result.pos_plines.into_iter().map(|p| p.pline).collect(),
            result.neg_plines.into_iter().map(|p| p.pline).collect(),
            self.origin,
        )
        .map_err(|why| NotMade { why, off: true })?;
        let mut made = self
            .finish(components, "cavalier_contours_0.9.0", error, None, 0., 0.)
            .map_err(not_made)?;
        made.report
            .operand_sources
            .push(other.definition.source.clone());
        self.check_boolean(other, operation, &made)?;
        Ok(made)
    }
    /// The boolean where the kernel's first was off, or no region: made again
    /// as an offset is (`offset_again`).
    fn boolean_again(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        error: f64,
        first: NotMade,
    ) -> Result<PreparedConstruction, String> {
        let second = match self.boolean_arcs(other, operation, self.epsilon / FINER, error) {
            Ok(mut made) => {
                made.report.diagnostics.push(BOOLEAN_AGAIN_FINER.into());
                return Ok(made);
            }
            Err(second) => second,
        };
        if !first.off && !second.off {
            return Err(first.why);
        }
        self.boolean_chords(other, operation, error)
            .map_err(|_| first.why)
    }
    /// The integer kernel's boolean, of chords, measured: where the arc
    /// kernel's was off.
    fn boolean_chords(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        error: f64,
    ) -> Result<PreparedConstruction, NotMade> {
        let mut made = self
            .integer_boolean_prepared(other, operation, error)
            .map_err(|why| NotMade { why, off: false })?;
        made.report.diagnostics.push(
            "the first boolean was not where it belongs and was made again from chords: it has no arcs".into(),
        );
        Ok(made)
    }
    /// Neither kernel's word is taken for a boolean either: it is measured
    /// against its operands (`offset::check::combined`).
    fn check_boolean(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        made: &PreparedConstruction,
    ) -> Result<(), NotMade> {
        let tolerance = self.options.tolerance_mm + made.report.normalization_error_mm;
        let made = &made.region.definition.components;
        self.check_combined(other, operation, made, tolerance)
    }
    fn check_combined(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        made: &[Component],
        tolerance: f64,
    ) -> Result<(), NotMade> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("planar.check_boolean");
        offset::check::combined::check(
            [&self.definition.components, &other.definition.components],
            operation,
            made,
            tolerance,
        )
        .map_err(|miss| NotMade {
            why: format!(
                "the {operation:?} of two outlines is not where it belongs, and was not used: {miss}"
            ),
            off: true,
        })
    }
    /// This region less what a disc sweeps along each chain: `(points,
    /// radius_mm)`, a polyline of straight segments (closed when its last
    /// point is its first), all of it subtracted in one operation, so the
    /// seams between neighbouring sweeps never form a boundary. Only ever
    /// less than the true sweep is subtracted, so what remains contains
    /// every point the discs miss:
    ///
    /// * each chain's sweep (the union of the capsules of its segments, the
    ///   Minkowski sum of the chain and the disc) is built by Clipper2's
    ///   offsetting with round joins and round ends (joined ends for a
    ///   closed chain). Clipper2 replaces each arc of the disc's boundary by
    ///   chords between points of the circle, which lie inside it
    ///   (`close_protectively` relies on the same), with a sagitta of
    ///   `SWEEP_SAGITTA` of the radius (or the chord error of the region's
    ///   other chorded booleans where that is more), so a chain costs its
    ///   vertices and one circle at its ends, not one circle per segment;
    /// * the chain's vertices and the offset's vertices are rounded to the
    ///   grid (at most 0.71 unit each), covered by sweeping a radius two grid
    ///   units smaller.
    ///
    /// A caller with curved strokes chords them first and shrinks the radius
    /// by the chords' sagitta.
    ///
    /// What is left is measured against the region, `covered` and the disks
    /// themselves (`offset::check::combined::swept`), and made again on a finer
    /// grid where it is off: floor taken for cut that is not would be neither
    /// cut nor reported.
    pub(crate) fn subtract_chain_sweeps(
        &self,
        covered: Option<&PreparedRegion>,
        chains: &[(Vec<Point>, f64)],
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<PreparedConstruction, String> {
        let grid = (self.options.tolerance_mm / 128.).max(1e-8);
        let of = &self.definition.components;
        let widest = chains.iter().map(|c| c.1).fold(0., f64::max);
        let asked: Vec<_> = chains
            .iter()
            .filter(|(points, radius)| !points.is_empty() && *radius > 2. * grid)
            .cloned()
            .collect();
        let mut why = String::new();
        for grid in [grid, grid / FINER_GRID] {
            let left = self.without_sweeps(covered, chains, grid, cancel)?;
            let made = &left.region.definition;
            // The chords of a disk's outline lie that far inside it.
            let within = made.boundary_error_mm - self.definition.boundary_error_mm
                + SWEEP_SAGITTA * widest
                + 4. * grid;
            #[cfg(feature = "profile-planning")]
            let _profile = crate::planning_profile::span("planar.check_sweeps");
            let covered = covered.map(|c| &c.definition.components[..]);
            match offset::check::combined::swept(of, covered, &asked, &made.components, within) {
                Ok(()) => return Ok(left),
                Err(miss) => {
                    why = format!(
                        "what the sweeps leave is not what is left, and was not used: {miss}"
                    );
                }
            }
        }
        Err(why)
    }
    fn without_sweeps(
        &self,
        covered: Option<&PreparedRegion>,
        chains: &[(Vec<Point>, f64)],
        grid: f64,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<PreparedConstruction, String> {
        let tolerance = self.options.tolerance_mm;
        let chord = tolerance / 8.;
        let mut clipper = Clipper64::new();
        clipper.add_subject(&integer_paths(self, self.origin, grid, chord)?);
        if let Some(covered) = covered {
            clipper.add_clip(&integer_paths(covered, self.origin, grid, chord)?);
        }
        for (points, radius) in chains {
            if cancel.is_cancelled() {
                return Err("sweep subtraction cancelled".into());
            }
            if !radius.is_finite() || points.iter().flatten().any(|v| !v.is_finite()) {
                return Err("swept chain needs finite points and radius".into());
            }
            let units = radius / grid - 2.;
            if units <= 0. {
                continue;
            }
            let mut path: Vec<Point64> = Vec::with_capacity(points.len());
            for p in points {
                let point = Point64::new(
                    ((p[0] - self.origin[0]) / grid).round() as i64,
                    ((p[1] - self.origin[1]) / grid).round() as i64,
                );
                if path.last() != Some(&point) {
                    path.push(point);
                }
            }
            let closed = path.len() > 2 && path.first() == path.last();
            if closed {
                path.pop();
            }
            if path.is_empty() {
                continue;
            }
            let swept = clipper2_rust::inflate_paths_64(
                &vec![path],
                units,
                clipper2_rust::JoinType::Round,
                if closed {
                    clipper2_rust::EndType::Joined
                } else {
                    clipper2_rust::EndType::Round
                },
                2.,
                // The sweep's own outline (the arcs round its joins and
                // ends) is chorded at `SWEEP_SAGITTA` of its radius, not at
                // the region's chord error: the chords lie inside the
                // circle, so a coarser outline only takes less away, and
                // what is left is still everything the sweep did not
                // reach. At the region's chord error (an eighth of the
                // tolerance) a 5 mm disk is a polygon of 4,400 sides, and
                // every ring of a level was subtracted from every region
                // still wanted at that cost.
                (chord / grid).max(SWEEP_SAGITTA * units),
            );
            clipper.add_clip(&swept);
        }
        let mut closed = Vec::new();
        if !clipper.execute(ClipType::Difference, FillRule::NonZero, &mut closed, None) {
            return Err("integer sweep difference failed".into());
        }
        let error = self.definition.boundary_error_mm + tolerance;
        let backend = "clipper2_rust_1.2.0_chorded";
        let refusal = match self.integer_result(closed.clone(), backend, error, chord, grid) {
            Ok(left) => return Ok(left),
            Err(refusal) => refusal,
        };
        // Two sweeps that meet exactly (a channel as wide as a whole number of
        // passes, #729) leave the slivers between their outlines' chords:
        // triangles too small to be a region's boundary. Each sweep's outline
        // is inside its circle by `SWEEP_SAGITTA` of its radius and the grid
        // units above, so what is thinner than two of that is not known to be
        // left standing. Only a result that cannot be built with them is
        // taken without them (`open_slivers`), its error that much more.
        let widest = chains.iter().map(|c| c.1).fold(0., f64::max);
        let half = SWEEP_SAGITTA * widest + 4. * grid;
        for times in [1., 1.5, 2.] {
            if cancel.is_cancelled() {
                return Err("sweep subtraction cancelled".into());
            }
            let width = times * half;
            let opened = open_slivers(&closed, width / grid);
            if let Ok(mut left) = self.integer_result(opened, backend, error + width, chord, grid) {
                left.report.diagnostics.push(format!(
                    "slivers thinner than {} mm between the sweeps' outlines left out",
                    2. * width
                ));
                return Ok(left);
            }
        }
        Err(refusal)
    }
    /// `boolean_prepared` of chorded operands, without what is thinner than
    /// twice `half_mm` (`open_slivers`), which never has to be a region's
    /// boundary: `None` when nothing is left. The stated error is that much
    /// more.
    ///
    /// Measured with that error against the operands, and made again on a finer
    /// grid where it is off: what is wider is in it wherever it should be.
    pub(crate) fn boolean_without_strips(
        &self,
        other: &Self,
        operation: Boolean,
        half_mm: f64,
    ) -> Result<Option<Self>, String> {
        let tolerance = self.options.tolerance_mm;
        if tolerance != other.options.tolerance_mm {
            return Err("boolean operands must use the same construction tolerance".into());
        }
        let grid = (tolerance / 128.).max(1e-8);
        let stated = self
            .definition
            .boundary_error_mm
            .max(other.definition.boundary_error_mm);
        let mut why = String::new();
        for grid in [grid, grid / FINER_GRID] {
            let made = self.opened_boolean(other, operation, half_mm, grid)?;
            let (components, within) = match &made {
                None => (&[][..], tolerance + half_mm),
                Some(made) => {
                    let made = &made.definition;
                    (&made.components[..], made.boundary_error_mm - stated)
                }
            };
            match self.check_combined(other, operation, components, within + 4. * grid) {
                Ok(()) => return Ok(made),
                Err(off) => {
                    why = off.why;
                }
            }
        }
        Err(why)
    }
    fn opened_boolean(
        &self,
        other: &Self,
        operation: Boolean,
        half_mm: f64,
        grid: f64,
    ) -> Result<Option<Self>, String> {
        let tolerance = self.options.tolerance_mm;
        let chord = tolerance / 8.;
        let mut clipper = Clipper64::new();
        clipper.add_subject(&integer_paths(self, self.origin, grid, chord)?);
        clipper.add_clip(&integer_paths(other, self.origin, grid, chord)?);
        let mut closed = Vec::new();
        if !clipper.execute(operation.into(), FillRule::NonZero, &mut closed, None) {
            return Err("integer boolean backend failed".into());
        }
        let mut opened = open_slivers(&closed, half_mm / grid);
        if opened.is_empty() {
            return Ok(None);
        }
        let error = self
            .definition
            .boundary_error_mm
            .max(other.definition.boundary_error_mm)
            + tolerance
            + half_mm;
        let backend = "clipper2_rust_1.2.0_chorded";
        let region = match self.integer_result(opened.clone(), backend, error, chord, grid) {
            Ok(built) => built,
            // Two pieces left corner to corner are joined there.
            Err(refusal) => {
                let Some(joined) = join_corner_contacts(&mut opened, grid, tolerance) else {
                    return Err(refusal);
                };
                let error = error + 2. * joined.distance_mm;
                self.integer_result(opened, backend, error, chord, grid)?
            }
        }
        .into_parts()
        .1;
        Ok((!region.definition.components.is_empty()).then_some(region))
    }
    /// The region with its arcs as chords within `chord_mm` of them, which
    /// its stated error takes in.
    pub(crate) fn chorded(&self, chord_mm: f64) -> Result<Self, String> {
        let tolerance = self.options.tolerance_mm;
        let grid = (tolerance / 128.).max(1e-8);
        let paths = integer_paths(self, self.origin, grid, chord_mm)?;
        let error = self.definition.boundary_error_mm + tolerance + chord_mm;
        self.integer_result(paths, "chorded", error, chord_mm, grid)
            .map(|built| built.into_parts().1)
    }
    /// All that is inside one of this region's loops, holes and arcs included.
    pub(crate) fn inside_loop(&self, along: &Boundary) -> Result<Self, String> {
        let mut outer = boundary_to_polyline(along, self.origin, self.epsilon)?;
        if outer.area() < 0. {
            outer.invert_direction_mut();
        }
        PlanarRegion {
            components: group_loops(vec![outer], vec![], self.origin)?,
            ..self.definition.clone()
        }
        .prepare(self.options)
    }
    /// Whether this region holds the whole of the closed curve `along`, whose
    /// arcs are taken as chords within `chord_mm`.
    pub(crate) fn holds_curve(&self, along: &Boundary, chord_mm: f64) -> Result<bool, String> {
        let grid = (self.options.tolerance_mm / 128.).max(1e-8);
        let curve = flatten(
            &boundary_to_polyline(along, self.origin, self.epsilon)?,
            chord_mm,
        )?;
        let mut path: Vec<Point64> = curve
            .into_iter()
            .map(|p| Point64::new((p[0] / grid).round() as i64, (p[1] / grid).round() as i64))
            .collect();
        if path.first() != path.last() {
            path.push(path[0]);
        }
        let mut clipper = Clipper64::new();
        clipper.add_open_subject(&vec![path]);
        clipper.add_clip(&integer_paths(self, self.origin, grid, chord_mm)?);
        let (mut closed, mut outside) = (Vec::new(), Vec::new());
        if !clipper.execute(
            ClipType::Difference,
            FillRule::NonZero,
            &mut closed,
            Some(&mut outside),
        ) {
            return Err("integer curve clipping failed".into());
        }
        Ok(outside.is_empty())
    }
    /// The region with parts that touch corner to corner joined there
    /// (`join_corner_contacts`), a little larger and never smaller; `None`
    /// where there are none, or it cannot be built.
    pub(crate) fn joined_at_corners(&self) -> Option<Self> {
        let tolerance = self.options.tolerance_mm;
        let (grid, chord) = ((tolerance / 128.).max(1e-8), tolerance / 8.);
        let mut paths = integer_paths(self, self.origin, grid, chord).ok()?;
        let joined = join_corner_contacts(&mut paths, grid, tolerance)?;
        let error = self.definition.boundary_error_mm + tolerance + 2. * joined.distance_mm;
        let built = self
            .integer_result(paths, "clipper2_rust_1.2.0_chorded", error, chord, grid)
            .ok()?;
        let made = &built.region.definition;
        let within = made.boundary_error_mm - self.definition.boundary_error_mm + 4. * grid;
        self.check_combined(self, Boolean::Union, &made.components, within)
            .ok()?;
        Some(built.into_parts().1)
    }
    fn integer_boolean_prepared(
        &self,
        other: &PreparedRegion,
        operation: Boolean,
        error: f64,
    ) -> Result<PreparedConstruction, String> {
        let all_linear = self.linear_components.is_some() && other.linear_components.is_some();
        let chord_error = if all_linear {
            0.
        } else {
            self.options.tolerance_mm / 8.
        };
        let grid = (self.options.tolerance_mm / 128.).max(1e-8);
        let mut why = String::new();
        for grid in [grid, grid / FINER_GRID] {
            let mut clipper = Clipper64::new();
            clipper.add_subject(&integer_paths(self, self.origin, grid, chord_error)?);
            clipper.add_clip(&integer_paths(other, self.origin, grid, chord_error)?);
            let mut closed = Vec::new();
            if !clipper.execute(operation.into(), FillRule::NonZero, &mut closed, None) {
                return Err("integer boolean backend failed".into());
            }
            let mut output = self.integer_result(
                closed,
                if all_linear {
                    "clipper2_rust_1.2.0_linear"
                } else {
                    "clipper2_rust_1.2.0_chorded"
                },
                error,
                chord_error,
                grid,
            )?;
            if let Err(off) = self.check_boolean(other, operation, &output) {
                why = off.why;
                continue;
            }
            output
                .report
                .operand_sources
                .push(other.definition.source.clone());
            return Ok(output);
        }
        Err(why)
    }
    fn integer_result(
        &self,
        closed: Paths64,
        backend: &str,
        error: f64,
        chord_error: f64,
        grid: f64,
    ) -> Result<PreparedConstruction, String> {
        let (mut positive, mut negative) = (Vec::new(), Vec::new());
        for path in closed {
            let mut p = Polyline::new_closed();
            for v in path {
                p.add(v.x as f64 * grid, v.y as f64 * grid, 0.);
            }
            if p.vertex_count() < 3 || p.area() == 0. {
                return Err("boolean backend returned a collapsed boundary".into());
            }
            if p.area() > 0. {
                positive.push(p);
            } else {
                negative.push(p);
            }
        }
        self.finish(
            group_loops(positive, negative, self.origin)?,
            backend,
            error,
            None,
            chord_error,
            grid,
        )
    }
    /// Generated linear primitives may touch at intermediate stages of a
    /// pairwise union even when their complete union has unambiguous topology.
    /// Execute that complete union before the existing final topology checks.
    ///
    /// The complete linear union with every hole smaller than
    /// `fill_holes_below_mm2` filled (left out of the result), so the result
    /// covers more than the exact union, never less. Only for callers whose
    /// region is protection (the union may grow, never shrink): it settles
    /// slivers of uncovered area that the integer backend returns touching
    /// another boundary within the construction tolerance (for example
    /// between facets of a mesh whose faces were tessellated separately).
    ///
    /// With `close_mm > 0` the union is first closed by that distance
    /// (`close_protectively`): gaps and channels narrower than twice the
    /// distance are bridged before the topology is validated, so seams of
    /// that size between the operands (a mesh whose neighbouring facets do
    /// not share their edge vertices) cannot make it ambiguous.
    /// Returns the construction, the filled holes (count and area) and what
    /// the closing added.
    pub(crate) fn union_linear_filling(
        regions: &[Self],
        fill_holes_below_mm2: f64,
        close_mm: f64,
    ) -> Result<(Construction, FilledHoles, Option<SeamClosing>), String> {
        if !fill_holes_below_mm2.is_finite() || fill_holes_below_mm2 < 0. {
            return Err("hole fill area must be finite and nonnegative".into());
        }
        if !close_mm.is_finite() || !(0. ..=1.).contains(&close_mm) {
            return Err("union closing distance must be finite, 0..1 mm".into());
        }
        let first = regions.first().ok_or("linear union needs an operand")?;
        let (of, operand_error) = Self::operand_paths(first, None, regions)?;
        Self::fill_and_close(first, of, operand_error, fill_holes_below_mm2, close_mm)
    }

    /// The paths of `kept` (if any) and `regions`, in the frame of `frame` (its
    /// origin, its tolerance's grid), with the largest stated error of the
    /// operands.
    fn operand_paths(
        frame: &Self,
        kept: Option<&LinearUnion>,
        regions: &[Self],
    ) -> Result<(Paths64, f64), String> {
        let options = frame.options;
        if regions.iter().any(|r| {
            r.options.tolerance_mm != options.tolerance_mm || r.linear_components.is_none()
        }) {
            return Err("batch union needs linear regions with identical tolerance".into());
        }
        let grid = (options.tolerance_mm / 128.).max(1e-8);
        let mut of = kept.map_or_else(Vec::new, |kept| kept.paths.clone());
        for r in regions {
            of.extend(integer_paths(r, frame.origin, grid, 0.)?);
        }
        let error = regions
            .iter()
            .map(|r| r.definition.boundary_error_mm)
            .fold(kept.map_or(0., |k| k.operand_error_mm), f64::max);
        Ok((of, error))
    }
    /// The integer union of `of`, its points first put on a grid `coarser` times
    /// as wide: the result is on that one.
    fn united(of: &Paths64, coarser: i64) -> Result<Paths64, String> {
        let on = |v: i64| (v as f64 / coarser as f64).round() as i64;
        let mut clipper = Clipper64::new();
        if coarser == 1 {
            clipper.add_subject(of);
        } else {
            let mut paths = of.clone();
            for path in &mut paths {
                for p in path.iter_mut() {
                    *p = Point64::new(on(p.x), on(p.y));
                }
                path.dedup();
                if path.len() > 1 && path.first() == path.last() {
                    path.pop();
                }
            }
            paths.retain(|path| path.len() > 2);
            clipper.add_subject(&paths);
        }
        let mut closed = Paths64::new();
        if !clipper.execute(ClipType::Union, FillRule::NonZero, &mut closed, None) {
            return Err("integer batch union backend failed".into());
        }
        Ok(closed)
    }

    /// `union_linear_filling` of the operands a kept union was made of and
    /// `regions` together (#46): the kept union's paths stand for its
    /// operands. They are on the integer grid already, so nothing of them is
    /// rounded again; only an intersection with a new operand is.
    pub(crate) fn union_linear_filling_on(
        kept: &LinearUnion,
        regions: &[Self],
        fill_holes_below_mm2: f64,
        close_mm: f64,
    ) -> Result<(Construction, FilledHoles, Option<SeamClosing>), String> {
        if !fill_holes_below_mm2.is_finite() || fill_holes_below_mm2 < 0. {
            return Err("hole fill area must be finite and nonnegative".into());
        }
        if !close_mm.is_finite() || !(0. ..=1.).contains(&close_mm) {
            return Err("union closing distance must be finite, 0..1 mm".into());
        }
        let (of, operand_error) = Self::operand_paths(&kept.frame, Some(kept), regions)?;
        Self::fill_and_close(
            &kept.frame,
            of,
            operand_error,
            fill_holes_below_mm2,
            close_mm,
        )
    }

    /// The integer union of `kept` (if any) and `regions`, kept as the
    /// backend returns it: not a region (its boundaries may touch), only an
    /// operand for `union_linear_filling_on` and for this again.
    pub(crate) fn union_linear_kept(
        kept: Option<LinearUnion>,
        regions: &[Self],
    ) -> Result<Option<LinearUnion>, String> {
        let frame = match (&kept, regions.first()) {
            (Some(k), _) => k.frame.definition.clone().prepare(k.frame.options)?,
            (None, Some(first)) => first.definition.clone().prepare(first.options)?,
            (None, None) => return Ok(None),
        };
        if regions.is_empty() {
            return Ok(kept);
        }
        let (of, operand_error_mm) = Self::operand_paths(&frame, kept.as_ref(), regions)?;
        let tolerance = frame.options.tolerance_mm;
        let grid = (tolerance / 128.).max(1e-8);
        let asked = offset::check::cover::Asked {
            below: 0.,
            reach: 0.,
            tolerance,
            slack: tolerance,
        };
        let loops = loops_of(&of, grid, frame.origin);
        let mut why = String::new();
        for coarser in coarser_grids(grid, tolerance) {
            let mut paths = Self::united(&of, coarser)?;
            for p in paths.iter_mut().flatten() {
                *p = Point64::new(p.x * coarser, p.y * coarser);
            }
            let made = loops_of(&paths, grid, frame.origin);
            match offset::check::cover::check(&loops, &made, &[], asked) {
                Ok(()) => {
                    return Ok(Some(LinearUnion {
                        paths,
                        frame,
                        operand_error_mm,
                    }));
                }
                Err(miss) => {
                    why = not_the_union(&miss);
                }
            }
        }
        Err(why)
    }

    /// The tail of `union_linear_filling`: the integer union of the operands
    /// `of`, whose largest stated error is `operand_error`, made a region.
    ///
    /// What is given back is measured against the operands
    /// (`offset::check::cover`): it holds all of them, and nothing farther from
    /// them than the closing reaches. The integer kernel's closing is off on
    /// some unions with seams far below the distance, whose sides are a few
    /// units of its grid long: it filled what is open, or left out what is
    /// protected; its union alone was off on seams of a unit. That is made again
    /// on wider grids, where such seams are gone, and with short sides absorbed
    /// first and a little more distance (`first_right`).
    fn fill_and_close(
        first: &Self,
        of: Paths64,
        operand_error: f64,
        fill_holes_below_mm2: f64,
        close_mm: f64,
    ) -> Result<(Construction, FilledHoles, Option<SeamClosing>), String> {
        let tolerance = first.options.tolerance_mm;
        let grid = (tolerance / 128.).max(1e-8);
        let error = operand_error + tolerance;
        type Union = (Construction, FilledHoles, Option<SeamClosing>);
        type Made = (Union, Vec<Vec<Point>>);
        // The region of `paths`, and the holes that were filled.
        let made = |mut paths: Paths64, coarser: i64, closing| {
            let grid = grid * coarser as f64;
            let (filled, holes) = fill_small_holes(&mut paths, grid, fill_holes_below_mm2);
            first
                .integer_result(paths, "clipper2_rust_1.2.0_linear_batch", error, 0., grid)
                .map(|r| {
                    let holes = loops_of(&holes, grid, first.origin);
                    ((r.report, filled, closing), holes)
                })
        };
        let loops = loops_of(&of, grid, first.origin);
        // `wider`: how many tolerances it may be off by.
        let measured = |(made, holes): (&Union, &[Vec<Point>]), reach: f64, wider: f64| {
            #[cfg(feature = "profile-planning")]
            let _profile = crate::planning_profile::span("planar.check_union");
            let asked = offset::check::cover::Asked {
                below: 0.,
                reach,
                tolerance: wider * tolerance + made.0.normalization_error_mm,
                slack: reach / 4.,
            };
            let result = component_loops(&made.0.region.components);
            match offset::check::cover::check(&loops, &result, holes, asked) {
                Ok(()) => Ok(()),
                Err(miss) => Err(not_the_union(&miss)),
            }
        };
        let closed = Self::united(&of, 1)?;
        // The exact union, and the union closed by the declared distance.
        // Seams between the operands show in the exact union as boundaries
        // that touch (it is then not a valid region) or as sliver holes and
        // gaps (it is valid, with pieces the closing joins). A mesh without
        // seams gives the same components and holes either way; its exact
        // union is then used as it is, because closing it would only move
        // its boundary by the rounding margin: enough to change what is
        // planned around it, for nothing.
        let exact = made(closed.clone(), 1, None);
        let taken = |(mut made, _): (Union, Vec<Vec<Point>>), wider: f64| {
            made.0.region.boundary_error_mm += (wider - 1.) * tolerance;
            made
        };
        // The first of the unions (`None`: not made) that is right, and how far
        // it may reach; if none is, the first that is off by no more than
        // `NEARLY` tolerances, which its error then states.
        let first_right = |ways: &mut dyn Iterator<Item = Option<(Made, f64)>>| {
            let (mut why, mut nearly) = (None, None);
            for (union, reach) in ways.flatten() {
                match measured((&union.0, &union.1), reach, 1.) {
                    Ok(()) => return Ok(taken(union, 1.)),
                    Err(off) => why = why.or(Some(off)),
                }
                if nearly.is_none() && measured((&union.0, &union.1), reach, NEARLY).is_ok() {
                    nearly = Some(union);
                }
            }
            match nearly {
                Some(union) => Ok(taken(union, NEARLY)),
                None => Err(why.unwrap_or_default()),
            }
        };
        let exact_right = |exact: Made| {
            let again = coarser_grids(grid, tolerance)
                .skip(1)
                .map(|c| Some((made(Self::united(&of, c).ok()?, c, None).ok()?, 0.)));
            first_right(&mut std::iter::once(Some((exact, 0.))).chain(again))
        };
        if close_mm == 0. {
            return match exact {
                Ok(exact) => exact_right(exact),
                Err(refusal) => {
                    // Parts that stand corner to corner touch in a point,
                    // which is no region's boundary (#729): joined there.
                    let mut closed = closed;
                    let Some(closing) = join_corner_contacts(&mut closed, grid, tolerance) else {
                        return Err(refusal);
                    };
                    let joined = made(closed, 1, Some(closing)).map_err(|_| refusal)?;
                    first_right(&mut std::iter::once(Some((
                        joined,
                        2. * closing.distance_mm,
                    ))))
                }
            };
        }
        // Edges within 32 times the kernel's shortest (a quarter of the
        // tolerance, `boundary_to_polyline`) are absorbed.
        let short = 8. * tolerance;
        let closed_by = |mut paths: Paths64, coarser: i64, absorbed: bool, by: f64| {
            let (grid, distance) = (grid * coarser as f64, by * close_mm);
            if absorbed {
                absorb_short_edges(&mut paths, short / grid, distance / grid);
            }
            let closing = close_protectively(&mut paths, grid, distance, short);
            // A square corner reaches that much past the distance; and each end
            // of a short edge may be put back where its neighbours meet.
            let reach = std::f64::consts::SQRT_2 * distance + 80. * tolerance;
            made(paths, coarser, Some(closing)).map(|made| (made, reach))
        };
        // The closing joined something, or the exact union is not a valid
        // region: the closed one, reported by the caller. If the closed one
        // fails, its refusal is the one to show.
        let joined = closed_by(closed, 1, false, 1.)?;
        let counts = |r: &Construction| (r.after_components, r.after_holes);
        let exact = match exact {
            Ok(exact) if counts(&exact.0.0) == counts(&joined.0.0.0) => return exact_right(exact),
            exact => exact.ok(),
        };
        let again = coarser_grids(grid, tolerance)
            .flat_map(|c| [(c, false, 1.), (c, true, 1.03)])
            .skip(1)
            .map(|(c, absorbed, by)| closed_by(Self::united(&of, c).ok()?, c, absorbed, by).ok());
        first_right(&mut std::iter::once(Some(joined)).chain(again)).or_else(|off| match exact {
            Some(exact) => exact_right(exact),
            None => Err(off),
        })
    }
}

/// How many tolerances a union may be off by where none of the ways to make it
/// gives one that is right: slivers of facets no wider than that are lost.
const NEARLY: f64 = 4.;

/// How many times as wide the integer kernel's grid is made for a union, in
/// turn, where one is off: seams of about a unit are gone on a wider one. No
/// point moves by more than an eighth of the tolerance.
fn coarser_grids(grid: f64, tolerance: f64) -> impl Iterator<Item = i64> {
    let most = tolerance / (4. * std::f64::consts::SQRT_2 * grid);
    [1, 8, 3, 20]
        .into_iter()
        .filter(move |&c| c == 1 || c as f64 <= most)
}
/// What a union that is not one is refused for.
fn not_the_union(miss: &offset::check::Miss) -> String {
    format!("the union of the facets is not where they are, and was not used: {miss}")
}
/// Integer paths as points about `origin`.
fn loops_of(paths: &[clipper2_rust::Path64], grid: f64, origin: Point) -> Vec<Vec<Point>> {
    let at = |p: &Point64| [p.x as f64 * grid + origin[0], p.y as f64 * grid + origin[1]];
    paths
        .iter()
        .map(|path| path.iter().map(at).collect())
        .collect()
}
/// The same, each a component of its own: the region is on the left of all.
fn loops_as_components(
    paths: &[clipper2_rust::Path64],
    grid: f64,
    origin: Point,
) -> Vec<Component> {
    let vertices = |points: Vec<Point>| points.into_iter().map(|[x, y]| [x, y, 0.]).collect();
    loops_of(paths, grid, origin)
        .into_iter()
        .map(|points| Component {
            outer: Boundary {
                vertices: vertices(points),
            },
            holes: vec![],
        })
        .collect()
}
/// The loops of straight-sided components.
fn component_loops(components: &[Component]) -> Vec<Vec<Point>> {
    components
        .iter()
        .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        .map(|b| b.vertices.iter().map(|v| [v[0], v[1]]).collect())
        .collect()
}

impl PreparedRegion {
    /// This linear region grown by `delta_mm` with square joins (each convex
    /// corner cut square at `delta_mm` from it, tangent to the circle of
    /// that radius; almost straight corners mitred; concave ones exact): it
    /// contains the region grown by a disc of `delta_mm`, with straight edges
    /// only. Holes smaller than `fill_holes_below_mm2` are filled. For
    /// protection regions (it only grows).
    pub(crate) fn inflate_square(
        &self,
        delta_mm: f64,
        fill_holes_below_mm2: f64,
    ) -> Result<(Construction, FilledHoles), String> {
        if self.linear_components.is_none() {
            return Err("square inflation needs a linear region".into());
        }
        // Numeric safety: at the finest integer grid (1e-8 mm), delta_mm <= 1e3
        // keeps the Clipper2 offset delta_mm / grid <= 1e11 (and square-join
        // mitred shifts <= 2e11), well inside exact binary64 integers (2^53)
        // and Clipper2 Point64 coordinates so inflation and i128 area sums
        // cannot overflow.
        if !delta_mm.is_finite() || !(0. ..=1e3).contains(&delta_mm) {
            return Err("square inflation distance must be finite, 0..1000 mm".into());
        }
        let grid = (self.options.tolerance_mm / 128.).max(1e-8);
        let loops = component_loops(&self.definition.components);
        let mut why = String::new();
        // The kernel turns a side of a few grid units by as much as rounding turns
        // it, and what it puts beside it with it. Where that shows it is made
        // again on a wider grid, with such sides absorbed (which only adds), and
        // last from the round offset, whose chords are within that much of it.
        let tolerance = self.options.tolerance_mm;
        let short = 8. * tolerance;
        let sagitta = (delta_mm / 64.).max(tolerance);
        let coarse = coarser_grids(grid, tolerance).nth(1).unwrap_or(1) as f64 * grid;
        for (grid, absorbed, round) in [
            (grid, 0., false),
            (coarse, 0., false),
            (grid, short, false),
            (grid, 0., true),
        ] {
            let paths = if round {
                let Ok(round) = self.offset_prepared(-(delta_mm + sagitta + 2. * tolerance)) else {
                    break;
                };
                integer_paths(&round.region, self.origin, grid, sagitta)?
            } else {
                let mut paths = integer_paths(self, self.origin, grid, 0.)?;
                if absorbed > 0. {
                    absorb_short_edges(&mut paths, absorbed / grid, absorbed / grid);
                }
                paths
            };
            // Integer rounding of the offset vertices: half a grid unit, covered
            // by one more grid unit of distance.
            let mut closed = if round {
                paths
            } else {
                clipper2_rust::inflate_paths_64(
                    &paths,
                    delta_mm / grid + 1.,
                    clipper2_rust::JoinType::Square,
                    clipper2_rust::EndType::Polygon,
                    2.,
                    0.,
                )
            };
            let (filled, holes) = fill_small_holes(&mut closed, grid, fill_holes_below_mm2);
            let error = self.definition.boundary_error_mm + self.options.tolerance_mm;
            let made = self.integer_result(
                closed,
                "clipper2_rust_1.2.0_square_inflate",
                error,
                0.,
                grid,
            )?;
            // It holds all within the distance, and nothing past its corners.
            #[cfg(feature = "profile-planning")]
            let _profile = crate::planning_profile::span("planar.check_union");
            let tolerance = self.options.tolerance_mm + made.report.normalization_error_mm;
            let asked = offset::check::cover::Asked {
                below: delta_mm,
                reach: std::f64::consts::SQRT_2 * delta_mm
                    + 2. * grid
                    + 5. * absorbed
                    + 8. * tolerance,
                tolerance,
                slack: delta_mm / 64.,
            };
            let result = component_loops(&made.region.definition.components);
            let holes = loops_of(&holes, grid, self.origin);
            match offset::check::cover::check(&loops, &result, &holes, asked) {
                Ok(()) => return Ok((made.report, filled)),
                Err(miss) => {
                    why = format!(
                        "the region grown by {delta_mm} mm is not where it belongs, and was not used: {miss}"
                    );
                }
            }
        }
        Err(why)
    }
}

/// An integer union of linear regions as the backend returned it, kept to
/// be joined with more (`PreparedRegion::union_linear_kept`, #46).
pub(crate) struct LinearUnion {
    paths: Paths64,
    /// The operand every other is read in the frame of (origin, tolerance).
    frame: PreparedRegion,
    /// The largest stated boundary error of the operands joined.
    operand_error_mm: f64,
}

/// Twice the signed area of integer paths, exactly.
fn twice_area(paths: &Paths64) -> i128 {
    paths
        .iter()
        .map(|path| {
            (0..path.len())
                .map(|i| {
                    let (a, b) = (path[i], path[(i + 1) % path.len()]);
                    a.x as i128 * b.y as i128 - b.x as i128 * a.y as i128
                })
                .sum::<i128>()
        })
        .sum()
}

/// Grid units added to the dilation and taken from the erosion of
/// `close_protectively`. The operands' vertices were rounded to the grid
/// (at most 0.71 unit each), and so are the vertices of the dilation and of
/// the erosion: 2.13 units in all, covered by the 4 these two make.
const CLOSING_MARGIN_UNITS: f64 = 2.;

/// Replace the region of `paths` (positive outers, negative holes) by a
/// region that contains its morphological closing by a disc of `close_mm`,
/// and so contains the region itself: every gap, channel and notch narrower
/// than `2 * close_mm` is filled, and concave corners are rounded to that
/// radius. Nothing is removed. Returns what was added.
///
/// The closing of X by a disc B is (X dilated by B) eroded by B; it contains
/// X (Serra, "Image Analysis and Mathematical Morphology", Academic Press
/// 1982, ch. II: the closing is extensive, increasing and idempotent). Both
/// steps here err on the side that keeps that containment:
///
/// * the dilation uses square joins, which contain the disc's arc at every
///   convex corner (the cut is tangent to the circle; Clipper2 "JoinType",
///   <https://www.angusj.com/clipper2/Docs/Units/Clipper/Types/JoinType.htm>),
///   so it contains the dilation by the disc;
/// * the erosion uses round joins: Clipper2 replaces each arc around a
///   reflex corner by chords between points of the circle, which lie inside
///   the circle, so less is removed than the disc removes and the result
///   contains the erosion by the disc.
///
/// A round-joined dilation would do the opposite (chords inside the arc
/// leave out up to the sagitta, and the erosion then cuts a sharp corner
/// back by the sagitta over the sine of its half angle). Integer rounding
/// is covered by `CLOSING_MARGIN_UNITS`. A convex corner comes back exactly:
/// its square cut, moved in by the distance, passes through the corner.
///
/// What it changes for a consumer that keeps a clearance c >= close_mm from
/// the region: nothing but the rounding. The points at least c from X and
/// from its closing are the same (the complement's opening by B eroded by a
/// disc no smaller than B is the complement's erosion; Serra, ch. II), so a
/// cutter-centre region, or an offset by c, is the same as before.
///
/// Last, the boundary is simplified at the scale `short_mm`
/// (`absorb_short_edges`), again only by adding area: the round joins leave
/// two vertices at every shallow concave corner, and the vertices of two
/// faces that should be one vertex leave short edges along the outline.
/// Edges near the kernel's shortest make the offsets taken of the region
/// later ambiguous.
///
/// Every region is treated the same way, with or without seams. Joining the
/// closing to the exact region only where it adds something (so that a
/// region with nothing to close stays bit for bit the same) was tried and
/// is not robust: the exact union of a seamed mesh can itself be the
/// ambiguous topology, and what stays unbridged near a gap's mouth touches
/// its neighbours again.
fn close_protectively(paths: &mut Paths64, grid: f64, close_mm: f64, short_mm: f64) -> SeamClosing {
    let before = twice_area(paths);
    let units = close_mm / grid;
    let grown = clipper2_rust::inflate_paths_64(
        paths,
        units + CLOSING_MARGIN_UNITS,
        clipper2_rust::JoinType::Square,
        clipper2_rust::EndType::Polygon,
        2.,
        0.,
    );
    let shrink = units - CLOSING_MARGIN_UNITS;
    *paths = if shrink > 0. {
        clipper2_rust::inflate_paths_64(
            &grown,
            -shrink,
            clipper2_rust::JoinType::Round,
            clipper2_rust::EndType::Polygon,
            2.,
            0.,
        )
    } else {
        grown
    };
    absorb_short_edges(paths, short_mm / grid, units);
    SeamClosing {
        distance_mm: close_mm,
        added_area_mm2: (twice_area(paths) - before) as f64 * 0.5 * grid * grid,
    }
}

/// Two boundary edges that leave a point closer together than this part
/// from each other only if they are as far apart as `CONTACT_OPENING_MM` at
/// the end of the shorter one (`join_corner_contacts`).
const CONTACT_ANGLE: f64 = std::f64::consts::FRAC_PI_6;
const CONTACT_OPENING_MM: f64 = 0.01;

/// Where the boundary of a protective union (or of a region that may be as
/// much larger, `boolean_without_strips`) passes one vertex more than once
/// (two parts corner to corner), a square is added there, which makes them
/// one part. Nothing else changes. Its half width is two tolerances, or more
/// beside a sharp notch, up to where that is a tolerance wide. `None`, and
/// `paths` as they were, when there is no such vertex, or when at one of them
/// two edges do not part (`CONTACT_ANGLE`): that is not two corners meeting
/// but two boundaries running along each other, the seams of a mesh whose
/// faces do not share their edge vertices. Whether those are real is for the
/// mesh's declared error to say (issue #241).
fn join_corner_contacts(paths: &mut Paths64, grid: f64, tolerance: f64) -> Option<SeamClosing> {
    let (squares, widest) = corner_contacts(paths, grid, tolerance)?;
    let before = twice_area(paths);
    let mut clipper = Clipper64::new();
    clipper.add_subject(paths);
    clipper.add_subject(&squares);
    let mut joined = Paths64::new();
    if !clipper.execute(ClipType::Union, FillRule::NonZero, &mut joined, None) {
        return None;
    }
    // Where the squares cross long edges, those turn by half a grid unit.
    let added_area_mm2 = (twice_area(&joined) - before).max(0) as f64 * 0.5 * grid * grid;
    *paths = joined;
    Some(SeamClosing {
        distance_mm: widest,
        added_area_mm2,
    })
}

/// The squares of `join_corner_contacts`, and the largest half width (mm).
fn corner_contacts(paths: &Paths64, grid: f64, tolerance: f64) -> Option<(Paths64, f64)> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    // At each vertex, the direction and length of the edges that leave it.
    let mut edges: std::collections::BTreeMap<(i64, i64), Vec<[f64; 2]>> = Default::default();
    for path in paths.iter() {
        let n = path.len();
        for (i, p) in path.iter().enumerate() {
            let at = edges.entry((p.x, p.y)).or_default();
            for q in [path[(i + n - 1) % n], path[(i + 1) % n]] {
                let (dx, dy) = ((q.x - p.x) as f64, (q.y - p.y) as f64);
                at.push([dy.atan2(dx), dx.hypot(dy) * grid]);
            }
        }
    }
    edges.retain(|_, edges| edges.len() > 2);
    if edges.is_empty() {
        return None;
    }
    let mut widest = 0f64;
    let mut squares = Paths64::new();
    for (&(x, y), edges) in &mut edges {
        edges.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut half_mm = 2. * tolerance;
        for (i, a) in edges.iter().enumerate() {
            let b = edges[(i + 1) % edges.len()];
            let angle = (b[0] - a[0]).rem_euclid(TAU);
            if angle >= CONTACT_ANGLE {
                continue;
            }
            if angle * a[1].min(b[1]) < CONTACT_OPENING_MM {
                return None;
            }
            half_mm = half_mm.max(tolerance / (2. * (angle / 2.).tan()));
        }
        if half_mm > CONTACT_OPENING_MM {
            return None;
        }
        widest = widest.max(half_mm);
        // Turned so that its corners are as far as can be from the edges it
        // crosses: no short edge is left between the two.
        let clear = |turn: f64| {
            edges
                .iter()
                .map(|a| (a[0] - turn).rem_euclid(FRAC_PI_2))
                .map(|off| off.min(FRAC_PI_2 - off))
                .fold(f64::INFINITY, f64::min)
        };
        let turn = (0..32)
            .map(|k| f64::from(k) / 32. * FRAC_PI_2)
            .max_by(|&a, &b| clear(a).total_cmp(&clear(b)))
            .unwrap_or(0.);
        let reach = half_mm / grid * std::f64::consts::SQRT_2;
        squares.push(
            (0..4)
                .map(|k| (turn + f64::from(k) * FRAC_PI_2).sin_cos())
                .map(|(sin, cos)| {
                    Point64::new(
                        x + (reach * cos).round() as i64,
                        y + (reach * sin).round() as i64,
                    )
                })
                .collect(),
        );
    }
    Some((squares, widest))
}

/// Simplify the boundary of the region of `paths` at the scale `limit`
/// (grid units), only ever by adding area (the region is on the left of each
/// directed edge: outers counter-clockwise, holes clockwise):
///
/// * an end of an edge where the boundary turns right (a concave corner of
///   the region, or a straight run) is dropped, which adds the triangle it
///   cut off, when the edge is shorter than `limit`, or shorter than
///   `reach` with that triangle thinner than `limit` (the two ends a round
///   join leaves at a shallow concave corner);
/// * an edge shorter than `limit` between two convex corners is replaced by
///   the point where its two neighbours meet when prolonged, if that point
///   is within four times `limit` of both ends (the cut corner is put back)
///   and, after rounding to the grid, both ends are on or to the left of the
///   new edges.
///
/// Which side a point is on is decided with exact integer orientations. An
/// edge neither rule can take stays.
fn absorb_short_edges(paths: &mut Paths64, limit: f64, reach: f64) {
    // cross(q - p, r - p): positive when r is to the left of p -> q.
    fn side(p: Point64, q: Point64, r: Point64) -> i128 {
        (q.x - p.x) as i128 * (r.y - p.y) as i128 - (q.y - p.y) as i128 * (r.x - p.x) as i128
    }
    let limit2 = (limit * limit) as i128;
    let reach2 = (reach * reach) as i128;
    let near2 = 16 * limit2;
    let length2 = |a: Point64, b: Point64| {
        let (dx, dy) = ((b.x - a.x) as i128, (b.y - a.y) as i128);
        dx * dx + dy * dy
    };
    // r is within `limit` of the line p -> q (a choice of what to simplify,
    // not of side: floating point is enough).
    let thin = |p: Point64, q: Point64, r: Point64| {
        let cross = side(p, q, r) as f64;
        cross * cross <= limit * limit * length2(p, q) as f64
    };
    for path in paths.iter_mut() {
        let mut i = 0;
        // Vertices passed since the last change: a whole turn ends the path.
        let mut quiet = 0;
        while path.len() > 3 && quiet < path.len() {
            let n = path.len();
            let (ia, ib) = (i % n, (i + 1) % n);
            let (s1, a, b, s2) = (path[(i + n - 1) % n], path[ia], path[ib], path[(i + 2) % n]);
            let short = length2(a, b) <= limit2;
            if !short && length2(a, b) > reach2 {
                i = ib;
                quiet += 1;
                continue;
            }
            let removed = if side(a, b, s2) <= 0 && (short || thin(a, s2, b)) {
                Some(ib)
            } else if side(s1, a, b) <= 0 && (short || thin(s1, b, a)) {
                Some(ia)
            } else if !short {
                None
            } else {
                // Lines s1 -> a and b -> s2 meet at a + t (a - s1).
                let (ux, uy) = ((a.x - s1.x) as f64, (a.y - s1.y) as f64);
                let (vx, vy) = ((s2.x - b.x) as f64, (s2.y - b.y) as f64);
                let cross = ux * vy - uy * vx;
                let t = ((b.x - a.x) as f64 * vy - (b.y - a.y) as f64 * vx) / cross;
                let (x, y) = (a.x as f64 + t * ux, a.y as f64 + t * uy);
                let corner = (cross != 0. && x.is_finite() && y.is_finite())
                    .then(|| {
                        [
                            (x.floor(), y.floor()),
                            (x.ceil(), y.floor()),
                            (x.floor(), y.ceil()),
                            (x.ceil(), y.ceil()),
                        ]
                        .into_iter()
                        .map(|(x, y)| Point64::new(x as i64, y as i64))
                        .find(|&c| {
                            length2(c, a) <= near2
                                && length2(c, b) <= near2
                                && c != s1
                                && c != s2
                                && side(s1, c, a) >= 0
                                && side(s1, c, b) >= 0
                                && side(c, s2, a) >= 0
                                && side(c, s2, b) >= 0
                                && side(s1, c, s2) > 0
                        })
                    })
                    .flatten();
                if let Some(corner) = corner {
                    path[ia] = corner;
                    Some(ib)
                } else {
                    None
                }
            };
            match removed {
                Some(index) => {
                    path.remove(index);
                    let n = path.len();
                    // Look again from the edge before the change.
                    let at = if index < ia { ia - 1 } else { ia };
                    i = (at + n - 1) % n;
                    quiet = 0;
                }
                None => {
                    i = ib;
                    quiet += 1;
                }
            }
        }
    }
}

/// `paths` without what is thinner than two of `units`: shrunk by them and
/// grown back (the morphological opening), corners mitred, so that a corner
/// that stays comes back where it was.
fn open_slivers(paths: &Paths64, units: f64) -> Paths64 {
    let by = |paths: &Paths64, delta: f64| {
        clipper2_rust::inflate_paths_64(
            paths,
            delta,
            clipper2_rust::JoinType::Miter,
            clipper2_rust::EndType::Polygon,
            2.,
            0.,
        )
    };
    by(&by(paths, -units), units)
}

/// Drop the holes (negative paths) smaller than `below_mm2`: how many, and which.
fn fill_small_holes(closed: &mut Paths64, grid: f64, below_mm2: f64) -> (FilledHoles, Paths64) {
    let mut filled = FilledHoles::default();
    let mut holes = Paths64::new();
    if below_mm2 > 0. {
        // Exact integer shoelace sum (twice the signed area in grid units);
        // a filled hole only adds area.
        closed.retain(|path| {
            let twice: i128 = (0..path.len())
                .map(|i| {
                    let (a, b) = (path[i], path[(i + 1) % path.len()]);
                    a.x as i128 * b.y as i128 - b.x as i128 * a.y as i128
                })
                .sum();
            let area = twice as f64 * 0.5 * grid * grid;
            if area < 0. && -area < below_mm2 {
                filled.holes += 1;
                filled.area_mm2 += -area;
                holes.push(path.clone());
                false
            } else {
                true
            }
        });
    }
    (filled, holes)
}

/// What closing a protective union added (`PreparedRegion::union_linear_filling`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SeamClosing {
    /// Gaps, channels and notches narrower than twice this were filled, and
    /// concave corners rounded to this radius.
    pub distance_mm: f64,
    /// Area added to the exact union: what was filled, plus the rounding
    /// margin along the whole boundary.
    pub added_area_mm2: f64,
}

/// Holes a protective union filled (`PreparedRegion::union_linear_filling`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct FilledHoles {
    pub holes: usize,
    pub area_mm2: f64,
}

/// Diagnostic/boolean conversion only; analytical arcs remain in native regions.
fn flatten(p: &Polyline<f64>, error: f64) -> Result<Vec<Point>, String> {
    let mut points = Vec::new();
    for (a, b) in p.iter_segments() {
        points.push([a.x, a.y]);
        if a.bulge != 0. {
            let (radius, center) = seg_arc_radius_and_center(a, b);
            let sweep = 4. * metallic::atan(a.bulge);
            let max_angle = 4. * metallic::asin((error / (2. * radius)).min(0.5).sqrt());
            let count = (sweep.abs() / max_angle).ceil().max(1.) as usize;
            if points.len().saturating_add(count) > 1_000_000 {
                return Err(
                    "curve flattening exceeds one million points; use a looser tolerance".into(),
                );
            }
            let start = metallic::atan2(a.y - center.y, a.x - center.x);
            for i in 1..count {
                let angle = start + sweep * i as f64 / count as f64;
                points.push([
                    center.x + radius * metallic::cos(angle),
                    center.y + radius * metallic::sin(angle),
                ]);
            }
        }
    }
    Ok(points)
}

fn integer_paths(
    r: &PreparedRegion,
    origin: Point,
    grid: f64,
    chord_error: f64,
) -> Result<Paths64, String> {
    let mut result = Vec::new();
    for c in &r.definition.components {
        for b in std::iter::once(&c.outer).chain(&c.holes) {
            let polyline = boundary_to_polyline(b, origin, r.epsilon)?;
            let vertices = flatten(&polyline, chord_error)?;
            let mut path = Vec::with_capacity(vertices.len());
            for p in vertices {
                let point =
                    Point64::new((p[0] / grid).round() as i64, (p[1] / grid).round() as i64);
                if path.last() != Some(&point) {
                    path.push(point);
                }
            }
            if path.len() > 1 && path.first() == path.last() {
                path.pop();
            }
            if path.len() < 3 {
                return Err(
                    "boolean quantization collapsed an input boundary; use tighter tolerance"
                        .into(),
                );
            }
            result.push(path);
        }
    }
    Ok(result)
}

#[cfg(test)]
mod chain_sweep_tests {
    use super::*;

    /// The exact distance from `p` to a polyline (the oracle: it shares no
    /// code with the offsetting).
    fn distance(p: Point, chain: &[Point]) -> f64 {
        chain
            .windows(2)
            .map(|s| crate::geometry::point_segment_distance_sq(p, s[0], s[1]).sqrt())
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn chain_sweeps_remove_only_what_the_disc_covers_and_all_of_it() {
        let region = PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "floor".into(),
            boundary_error_mm: 0.,
            components: vec![Component {
                outer: Boundary {
                    vertices: vec![[0., 0., 0.], [40., 0., 0.], [40., 30., 0.], [0., 30., 0.]],
                },
                holes: vec![],
            }],
            source: serde_json::Value::Null,
        }
        .prepare(ConstructionOptions::default())
        .unwrap();
        // A closed ring of 600 facets (its inside beyond the radius stays),
        // an open zigzag with sharp convex and concave turns and a 0.2 um
        // stub, a chain that doubles back on itself, and a line of 1 um
        // strokes.
        let ring: Vec<Point> = (0..=600)
            .map(|i| {
                let a = std::f64::consts::TAU * (i % 600) as f64 / 600.;
                [20. + 8. * a.cos(), 15. + 8. * a.sin()]
            })
            .collect();
        let zigzag = vec![
            [3., 3.],
            [15., 6.],
            [9., 9.],
            [25., 7.],
            [25.0001, 7.0002],
            [37., 4.],
        ];
        let back = vec![[2., 27.], [38., 27.], [2., 27.6]];
        let fine: Vec<Point> = (0..=2000).map(|i| [2. + i as f64 * 1e-3, 1.]).collect();
        let chains = vec![(ring, 3.), (zigzag, 1.5), (back, 0.5), (fine, 0.4)];
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let result = region
            .subtract_chain_sweeps(None, &chains, &cancel)
            .unwrap()
            .into_parts()
            .1;
        let mut kept = 0;
        let mut removed = 0;
        for i in 0..=160 {
            for j in 0..=120 {
                let p = [0.1 + i as f64 * 0.248, 0.1 + j as f64 * 0.248];
                let beyond = chains
                    .iter()
                    .map(|(c, r)| distance(p, c) - r)
                    .fold(f64::INFINITY, f64::min);
                let inside = result.query(p).unwrap().signed_clearance_mm.unwrap();
                if beyond > 2e-5 {
                    // Missed by every disc: still in the region.
                    assert!(inside > 0., "{p:?} {beyond} removed");
                    kept += 1;
                } else if beyond < -2e-5 {
                    assert!(inside < 0., "{p:?} {beyond} kept");
                    removed += 1;
                }
            }
        }
        assert!(kept > 5000 && removed > 5000, "{kept} {removed}");
    }
}

#[cfg(test)]
mod corner_contact_tests {
    use super::*;

    /// The union of polygons, no closing declared.
    fn union(
        parts: &[&[Point]],
    ) -> Result<(Construction, FilledHoles, Option<SeamClosing>), String> {
        let regions: Vec<_> = parts
            .iter()
            .map(|p| {
                PlanarRegion {
                    version: 1,
                    units: "mm".into(),
                    name: "part".into(),
                    boundary_error_mm: 0.,
                    components: vec![Component {
                        outer: Boundary {
                            vertices: p.iter().map(|v| [v[0], v[1], 0.]).collect(),
                        },
                        holes: vec![],
                    }],
                    source: serde_json::Value::Null,
                }
                .prepare(ConstructionOptions { tolerance_mm: 1e-5 })
                .unwrap()
            })
            .collect();
        PreparedRegion::union_linear_filling(&regions, 0., 0.)
    }

    #[test]
    fn parts_corner_to_corner_are_joined_there_and_nowhere_else() {
        // Three by three blocks without the middle one and a corner one: the
        // hole touches the notch in a point. At every turn, square and skew:
        // one part with one hole, its area the same but for the square of 4
        // tolerances and the edges' rounding.
        for k in 0..45 {
            let (sin, cos) = (f64::from(k) * 2f64.to_radians()).sin_cos();
            for lean in [0., 0.3] {
                let turned = |p: Point| {
                    let p = [p[0] + lean * p[1], p[1]];
                    [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos]
                };
                let blocks: Vec<[Point; 4]> =
                    [(0, 0), (1, 0), (2, 0), (0, 1), (2, 1), (0, 2), (1, 2)]
                        .iter()
                        .map(|&(i, j)| {
                            let (x, y) = (10. * f64::from(i), 10. * f64::from(j));
                            [[x, y], [x + 10., y], [x + 10., y + 10.], [x, y + 10.]].map(turned)
                        })
                        .collect();
                let parts: Vec<&[Point]> = blocks.iter().map(|b| b.as_slice()).collect();
                let (union, _, closing) = union(&parts).unwrap();
                assert_eq!(union.region.components.len(), 1, "{k} {lean}");
                assert_eq!(union.region.components[0].holes.len(), 1, "{k} {lean}");
                let added = closing.unwrap().added_area_mm2;
                assert!((0. ..1e-6).contains(&added), "{k} {lean}: {added}");
                let region = union
                    .region
                    .prepare(ConstructionOptions::default())
                    .unwrap();
                assert!(
                    (region.summary().area_mm2 - 700.).abs() < 1e-4,
                    "{k} {lean}"
                );
            }
        }
        // Parts that share an edge, and parts apart, are left as they are.
        let square = |x: f64| [[x, 0.], [x + 5., 0.], [x + 5., 5.], [x, 5.]];
        for (x, parts) in [(5., 1), (6., 2)] {
            let (union, _, closing) = union(&[&square(0.), &square(x)]).unwrap();
            assert_eq!(union.region.components.len(), parts);
            assert_eq!(closing, None);
        }
    }

    #[test]
    fn boundaries_that_run_along_each_other_are_not_corners() {
        // A hole that touches the outline in a vertex, one of its sides
        // leaving `length` along the outline and `apart` from it at its end.
        // Three micrometres is a seam, which only a declared error closes; a
        // sharp notch is a corner, joined as far as a tolerance wide.
        for (length, apart, half) in [
            (0.1, 0.003, None),
            (4., 0.003, None),
            (4., 3., Some(2e-5)),
            (4., 0.14, Some(1e-5 * 4. / 0.14)),
            (4., 0.02, Some(1e-5 * 4. / 0.02)),
        ] {
            let grid = 1e-6;
            let at = |x: f64, y: f64| Point64::new((x / grid) as i64, (y / grid) as i64);
            let mut paths: Paths64 = vec![
                vec![
                    at(0., 0.),
                    at(5., 0.),
                    at(10., 0.),
                    at(10., 10.),
                    at(0., 10.),
                ],
                vec![at(5., 0.), at(5., 4.), at(5. + length, apart)],
            ];
            let before = paths.clone();
            let closing = join_corner_contacts(&mut paths, grid, 1e-5);
            assert_eq!(paths == before, half.is_none(), "{length} {apart}");
            assert_eq!(closing.is_some(), half.is_some(), "{length} {apart}");
            if let (Some(closing), Some(half)) = (closing, half) {
                let ratio = closing.distance_mm / half;
                assert!((0.99..1.01).contains(&ratio), "{length} {apart}: {ratio}");
            }
        }
    }
}

#[cfg(test)]
mod unions;
