//! Adaptive, continuously checked parallel finishing of faceted upper surfaces.
use crate::{
    facing::TraverseAxis,
    motion::{Coolant, Curve, Event, Motion, MoveKind, Plane, SpindleDirection, Vec3},
    pocket::ResidualStatus,
    stock::{CancelSignal, Stock, StockSpec},
    surface::{PreparedSurface, SurfaceMesh, SurfaceWork},
    tool::{CutterShape, ToolAssembly, valid_id},
};
use serde::{Deserialize, Serialize};

mod ahead;
mod cutting;
mod direction;
mod geodesic;
mod patterns;
mod pencil;
mod scallop;
mod sieve;
use ahead::{Ahead, Course, Lifted, Planned};
use cutting::{CutState, Cutter, FlatContact, Rules, Scratch, Tally, already_there};
pub use direction::{DirectionFigures, PassAngle, PassDirection};
pub(crate) use geodesic::contact_paths;
pub use patterns::{FinishPattern, GeodesicSeed};
use sieve::{LIMITS, SLOPE, Sieve};
/// One XY polyline of a scan pattern.
type Pass = Vec<[f64; 2]>;

/// The spacing between passes that leaves a scallop (cusp) of height `h`
/// (#618): two arcs of the cutter's round, radius `rc`, a spacing `s` apart
/// on a flat meet `h = rc - sqrt(rc^2 - (s/2)^2)` above it, so
/// `s = 2 sqrt(h (2 rc - h))`. Its first-order form `h ~ s^2 / (8 rc)` is the
/// tool maker's (IMCO, "Adjustments for Ball Nose End Mills", Technical
/// Resources p. 134). A ball's round is its radius. A bull nose's is its
/// corner radius, which governs on slopes and walls: on a flat its flat
/// bottom leaves less. Between waterline levels on a vertical wall the same
/// spacing is the stepdown. Other cutters leave no round scallop.
pub(crate) fn scallop_spacing(
    what: &str,
    shape: &CutterShape,
    radius: f64,
    h: f64,
) -> Result<f64, String> {
    let rc = match *shape {
        CutterShape::Ball => radius,
        CutterShape::Bull { corner_radius_mm } if corner_radius_mm > 0. => corner_radius_mm,
        _ => {
            return Err(format!(
                "{what}: scallop_height_mm needs a ball or bull-nose end mill, whose round leaves the scallop; give the spacing instead"
            ));
        }
    };
    if !(h.is_finite() && h > 0. && h < rc) {
        return Err(format!(
            "{what}: scallop_height_mm {h} must be positive and less than the cutter's round radius {rc}"
        ));
    }
    Ok(2. * (h * (2. * rc - h)).sqrt())
}

/// The pass angle (#618) in radians within (0, pi), for a raster whose rows
/// run along neither axis. A multiple of 90 degrees sets `axis` instead (and
/// clears the angle), so those rasters plan exactly as before.
fn pass_angle<G>(op: &mut ParallelOperation<G>) -> Result<Option<f64>, String> {
    let Some(PassAngle::Degrees(degrees)) = op.pass_angle_deg else {
        return Ok(None);
    };
    if !degrees.is_finite() {
        return Err(format!("pass_angle_deg {degrees} must be finite"));
    }
    if !op.pattern.is_raster() {
        return Err(format!(
            "pass_angle_deg applies to the raster pattern only; the {} pattern has its own direction",
            op.pattern.name()
        ));
    }
    let (axis, off_axes, angle) = row_direction(degrees);
    if op.axis != TraverseAxis::X && (off_axes.is_some() || op.axis != axis) {
        return Err(format!(
            "pass_angle_deg {degrees} and axis {:?} disagree: give the pass angle alone",
            op.axis
        ));
    }
    if off_axes.is_none() {
        op.axis = axis;
        op.pass_angle_deg = None;
    }
    Ok(angle)
}

/// Rows `degrees` from +X: the `axis` they run along and no angle where that is
/// a multiple of 90 degrees; else the angle as given and, in radians within
/// (0, pi), as planned.
fn row_direction(degrees: f64) -> (TraverseAxis, Option<PassAngle>, Option<f64>) {
    let a = degrees.rem_euclid(180.);
    if a == 0. {
        (TraverseAxis::X, None, None)
    } else if a == 90. {
        (TraverseAxis::Y, None, None)
    } else {
        (
            TraverseAxis::X,
            Some(PassAngle::Degrees(degrees)),
            Some(a.to_radians()),
        )
    }
}

/// How far a to-and-fro raster links its rows unless told otherwise (#39): two
/// stepovers reach the next row and no farther.
fn default_link_mm(stepover: f64, radius: f64) -> f64 {
    (2. * stepover).min(4. * radius)
}

/// Where the line `c * normal + t * u` crosses the stock grown by `radius`
/// (a rectangle with rounded corners): its `t` range, or None if it misses.
/// The shape is convex, so the range is the hull of its pieces' ranges.
pub(crate) fn rounded_chord(
    spec: &StockSpec,
    radius: f64,
    u: [f64; 2],
    normal: [f64; 2],
    c: f64,
) -> Option<(f64, f64)> {
    let origin = [c * normal[0], c * normal[1]];
    let (x0, y0, x1, y1) = (
        spec.min_mm[0],
        spec.min_mm[1],
        spec.max_mm[0],
        spec.max_mm[1],
    );
    // A box's range along the line (slab clipping).
    let slab = |lo: [f64; 2], hi: [f64; 2]| {
        let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
        for k in 0..2 {
            if u[k].abs() < 1e-15 {
                if origin[k] < lo[k] || origin[k] > hi[k] {
                    return None;
                }
            } else {
                let (a, b) = ((lo[k] - origin[k]) / u[k], (hi[k] - origin[k]) / u[k]);
                t0 = t0.max(a.min(b));
                t1 = t1.min(a.max(b));
            }
        }
        (t0 <= t1).then_some((t0, t1))
    };
    // A corner disk's range: |origin + t u - k| <= radius (u is a unit vector).
    let disk = |k: [f64; 2]| {
        let d = [origin[0] - k[0], origin[1] - k[1]];
        let b = d[0] * u[0] + d[1] * u[1];
        let q = b * b - (d[0] * d[0] + d[1] * d[1] - radius * radius);
        (q >= 0.).then(|| (-b - q.sqrt(), -b + q.sqrt()))
    };
    [
        slab([x0 - radius, y0], [x1 + radius, y1]),
        slab([x0, y0 - radius], [x1, y1 + radius]),
        disk([x0, y0]),
        disk([x1, y0]),
        disk([x0, y1]),
        disk([x1, y1]),
    ]
    .into_iter()
    .flatten()
    .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
}

/// A curve passes are cut from: its polyline, and the same in finer chords.
type Refined = (Pass, patterns::Finer);

/// The pattern's passes, the widest spacing of radial spokes, what a
/// bounded radial pattern added, a slope-aware spiral's least pitch, what a
/// morph made, and the curves the passes were clipped from, in the passes'
/// order, where they are chorded finer too (`FINE_CHORD`).
type PatternPasses = (
    Vec<Pass>,
    f64,
    Option<patterns::RadialSpokes>,
    Option<f64>,
    Option<patterns::Morphed>,
    Vec<Refined>,
);

fn raster_coordinate(
    spec: &StockSpec,
    radius: f64,
    cross: usize,
    rows: usize,
    pitch: f64,
    row: usize,
) -> f64 {
    if row + 1 == rows {
        spec.max_mm[cross] + radius
    } else {
        spec.min_mm[cross] - radius + row as f64 * pitch
    }
}

/// Why rows spaced by the slope across them are refused: the part is too steep.
const ROWS_TOO_CLOSE: &str = "slope-aware parallel stepover falls below the planning tolerance; use a separate steep-area operation";

#[allow(clippy::too_many_arguments)]
fn slope_raster_coordinates(
    mesh: &SurfaceMesh,
    normal: [f64; 2],
    start: f64,
    end: f64,
    step: f64,
    reach: f64,
    guard: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<f64>, String> {
    use std::{cmp::Reverse, collections::BinaryHeap};
    let span_bytes = mesh.triangles.len() as u128 * 40;
    crate::resources::check_memory(span_bytes, "parallel slope spans")?;
    let mut spans = Vec::with_capacity(mesh.triangles.len());
    for &[a, b, c] in mesh.triangles.iter() {
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        let u: Vec3 = std::array::from_fn(|k| b[k] - a[k]);
        let v: Vec3 = std::array::from_fn(|k| c[k] - a[k]);
        let nz = (u[0] * v[1] - u[1] * v[0]).abs();
        if nz == 0. {
            continue; // A vertical facet spans no area in plan.
        }
        // The facet normal's component across the rows (along `normal`),
        // and the facet's extent that way. Along an axis, `normal` is a unit
        // axis and these are exactly that axis's component and coordinates.
        let nc = (u[1] * v[2] - u[2] * v[1]) * normal[0] + (u[2] * v[0] - u[0] * v[2]) * normal[1];
        let across = |p: Vec3| p[0] * normal[0] + p[1] * normal[1];
        let (ca, cb, cc) = (across(a), across(b), across(c));
        spans.push((
            ca.min(cb).min(cc),
            ca.max(cb).max(cc),
            nz / metallic::hypot(nz, nc),
        ));
    }
    spans.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut positions = vec![start];
    let mut position = start;
    // The span budget includes one heap entry per facet. Reserve it here so
    // geometric capacity growth cannot exceed that bound on a wide strip.
    let mut active = BinaryHeap::new();
    active
        .try_reserve_exact(spans.len())
        .map_err(|err| format!("parallel slope spans allocation failed: {err}"))?;
    let mut next = 0;
    while position < end {
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        // A contact can lie to either side of the cutter's centre line.
        // Test the entire proposed interval, including its cutter halo.
        while next < spans.len() && spans[next].0 <= position + step + reach {
            // Positive finite cosines have the same order as their bits.
            active.push(Reverse((spans[next].2.to_bits(), next)));
            next += 1;
        }
        while active
            .peek()
            .is_some_and(|&Reverse((_, i))| spans[i].1 < position - reach)
        {
            active.pop();
        }
        let pitch = step
            * active
                .peek()
                .map_or(1., |&Reverse((bits, _))| f64::from_bits(bits));
        if pitch <= guard || !pitch.is_finite() {
            return Err(ROWS_TOO_CLOSE.into());
        }
        position = (position + pitch).min(end);
        if positions.len() == positions.capacity() {
            crate::resources::check_memory(
                span_bytes + positions.len() as u128 * 16,
                "parallel slope-aware rows",
            )?;
            positions
                .try_reserve_exact(positions.len())
                .map_err(|err| format!("parallel slope-aware rows allocation failed: {err}"))?;
        }
        positions.push(position);
    }
    Ok(positions)
}

#[cfg(test)]
mod spacing_tests {
    use super::*;

    #[test]
    fn steep_facet_row_coordinate_is_reproducible() {
        let mesh = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: vec![[[0., 0., 0.], [1., 0., 0.], [0., 11., 261.]]].into(),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        };
        let rows = slope_raster_coordinates(
            &mesh,
            [0., 1.],
            0.,
            1.,
            1.,
            1.,
            1e-5,
            &std::sync::atomic::AtomicBool::new(false),
        )
        .unwrap();
        // Cross-track projection 11/hypot(11,261); the host norm can
        // differ in the last bit of the generated cutter coordinate.
        assert_eq!(rows[1].to_bits(), 0x3fa5_8f35_2c29_98e4);
    }

    #[test]
    fn projected_spacing_tracks_local_cross_slope() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let mesh = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: vec![
                [[0., 0., 0.], [2., 0., 0.], [0., 10., 0.]],
                [[0., 10., 0.], [2., 10., 0.], [0., 20., 10.]],
            ]
            .into(),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        };
        let rows =
            slope_raster_coordinates(&mesh, [0., 1.], 0., 20., 1., 1., 1e-5, &cancel).unwrap();
        assert_eq!(&rows[..2], &[0., 1.]);
        assert_eq!(rows.last(), Some(&20.));
        let narrow = 1. / 2f64.sqrt();
        for pair in rows.windows(2).filter(|pair| pair[0] >= 8.) {
            assert!(pair[1] - pair[0] <= narrow + 1e-12, "{pair:?}");
        }
        let along =
            slope_raster_coordinates(&mesh, [1., 0.], 0., 2., 1., 1., 1e-5, &cancel).unwrap();
        assert_eq!(along, vec![0., 1., 2.]);
    }
}

/// Whole-stock upper-height premise for a finishing cutter after roughing.
/// This reports actual conservative stock, not the nominal CAD surface height.
#[derive(Clone, Serialize)]
pub struct FinishingStockTop {
    pub original_top_z_mm: f64,
    pub maximum_upper_z_mm: f64,
    pub checked_cells: usize,
    pub generation: u64,
}

pub(crate) struct StockCeiling {
    identity: u64,
    pub(crate) report: FinishingStockTop,
}
impl StockCeiling {
    fn maximum(stock: &Stock, cancel: &impl CancelSignal) -> Result<f64, String> {
        let mut maximum = stock.spec().min_mm[2];
        for (i, cell) in stock.cells().iter().enumerate() {
            if i.is_multiple_of(1024) && cancel.is_cancelled() {
                return Err("finishing stock-height inspection cancelled".into());
            }
            maximum = maximum.max(cell.upper_mm);
        }
        if cancel.is_cancelled() {
            return Err("finishing stock-height inspection cancelled".into());
        }
        Ok(maximum)
    }
    pub(crate) fn prepare(
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(StockSpec, Self), String> {
        let maximum = Self::maximum(stock, cancel)?;
        let mut envelope = stock.spec().clone();
        envelope.max_mm[2] = maximum;
        stock.request_sweep_receipts();
        Ok((
            envelope,
            Self {
                identity: stock.identity(),
                report: FinishingStockTop {
                    original_top_z_mm: stock.spec().max_mm[2],
                    maximum_upper_z_mm: maximum,
                    checked_cells: stock.cells().len(),
                    generation: stock.generation(),
                },
            },
        ))
    }
    pub(crate) fn validate(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("finishing stock-height inspection cancelled".into());
        }
        if stock.identity() != self.identity {
            // Only a native monotone successor inherits this ceiling. Restored,
            // foreign or undone stock must be inspected, even at equal generation.
            if !stock
                .last_sweep_receipt()
                .is_some_and(|r| r.base_identity == self.identity)
                && Self::maximum(stock, cancel)? > self.report.maximum_upper_z_mm
            {
                return Err("finishing stock exceeds the admitted remaining-stock height; prepare again from current stock".into());
            }
            self.identity = stock.identity();
        }
        stock.request_sweep_receipts();
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParallelOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    pub surface: G,
    pub floor_z_mm: f64,
    /// Row spacing (raster) or ring pitch (spiral). Not used by radial or
    /// project, which require 0.
    #[serde(default)]
    pub stepover_mm: f64,
    /// The scallop (cusp) height to leave, in place of `stepover_mm` (#618):
    /// the stepover is the spacing that leaves it on a flat (see
    /// `scallop_spacing`). For the patterns that take a stepover.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scallop_height_mm: Option<f64>,
    /// Fit constant-height XY arcs inside the existing path-error budget.
    #[serde(default, skip_serializing_if = "is_false")]
    pub fit_arcs: bool,
    /// With `fit_arcs`: a run that climbs evenly is cut as a helix (#40).
    /// Off unless asked for: a helix whose climb is under a controller's
    /// output resolution cannot be posted as one block, so the choice is
    /// the caller's.
    #[serde(default, skip_serializing_if = "is_false")]
    pub fit_helices: bool,
    pub clearance_z_mm: f64,
    /// Raster row direction.
    #[serde(default = "default_axis")]
    pub axis: TraverseAxis,
    /// Raster pass angle (#618), degrees from +X; overrides `axis`. 0 and
    /// 180 are `axis` x, 90 and 270 `axis` y, exactly. Any other angle runs
    /// the rows along it (taken in 0..180) and steps them toward the angle
    /// plus 90 degrees, so one-way rows cut conventional and reversed rows
    /// climb (clockwise spindle). `"auto"` has the angle chosen for the part
    /// (#39, `direction`); one-way rows then take `cutting_sense`, since
    /// which of the two they cut depends on the angle. Raster only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pass_angle_deg: Option<PassAngle>,
    /// Raster: start the first row from the high end. Others require false.
    #[serde(default)]
    pub reverse: bool,
    /// Raster: cut every row in the same direction (from the low end of
    /// `axis`, or the high end with `reverse`) instead of alternating. The
    /// tool returns to the start side at the retract height, a rapid link
    /// like any other, and never cuts on the way back. Others require false.
    /// Established practice for a consistent climb or conventional cut:
    /// Autodesk Fusion's Parallel strategy ("To create only climb cuts or
    /// only conventional cuts, set the Direction parameter", Fusion help,
    /// "Generate a Parallel toolpath") and FreeCAD CAM's 3D Surface
    /// operation (cut pattern `Line` against `ZigZag`, Path/Op/Surface.py).
    /// Issue #175.
    #[serde(default, skip_serializing_if = "is_false")]
    pub one_way: bool,
    /// Treat the raster stepover as a flat-surface maximum and project it
    /// onto each strip using the maximum cross-track facet slope.
    #[serde(default, skip_serializing_if = "is_false")]
    pub slope_aware_stepover: bool,
    #[serde(default, skip_serializing_if = "FinishPattern::is_raster")]
    pub pattern: FinishPattern,
    /// Contact (slope) angle limits, degrees from the tool axis: cut only
    /// where the surface slope at the ball contact lies in this range
    /// (0 flat, 90 vertical). Default 0..90, everywhere.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub slope_from_deg: f64,
    #[serde(default = "ninety", skip_serializing_if = "is_ninety")]
    pub slope_to_deg: f64,
    /// One more pass along the curves where the contact slope is
    /// `slope_to_deg`: the boundary of what this operation cuts against
    /// what a steeper-slope operation cuts (#47). The passes of both end on
    /// that boundary, each wherever its own pattern meets it, and without
    /// this pass the surface between their ends is cut by neither.
    #[serde(default, skip_serializing_if = "is_false")]
    pub slope_boundary_pass: bool,
    /// Rest finishing: cut only where the current stock still stands more
    /// than this above the target (plus stock to leave), within the tool's
    /// reach. Needs the stock of the preceding operations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_threshold_mm: Option<f64>,
    /// Stock to leave on walls (radial) and, unless
    /// `axial_stock_to_leave_mm` is given, on floors too.
    pub stock_to_leave_mm: f64,
    /// Stock to leave on floors (axial), when it differs from the walls'
    /// (#618). The tool rests on the part offset by `stock_to_leave_mm` and
    /// stands this much less that (or more) higher: a wall keeps the radial
    /// stock, a floor the axial, a slope between them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axial_stock_to_leave_mm: Option<f64>,
    /// Passes whose ends are within this of each other are joined by a cut
    /// along the part in place of a retract, a rapid and a new entry (#693,
    /// #23): see `link_passes`. None: every pass is entered and left on its
    /// own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_within_mm: Option<f64>,
    pub path_error_mm: f64,
    pub safety_margin_mm: f64,
    pub entry_air_gap_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub tolerance_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
    /// Rapid travel height between rows (absolute Z). Default: clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z_mm: Option<f64>,
    /// Rapid descent stops here (or at the row's air entry if higher) and
    /// plunge feed begins; leaving a row, feed changes to rapid here (absolute
    /// Z, above the stock top). Default: retract.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_z_mm: Option<f64>,
    /// Containment and avoid areas (clamps, fixtures, features to leave alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    /// What the containment holds in (#618): the whole cutter (the default),
    /// the tool centre, or the ball's contact point. Avoid areas always keep
    /// the whole cutter out.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contain_by: Option<ContainBy>,
    /// How a pass is entered where live stock stands above its entry: a
    /// ramp down the pass line (`RampEntry`: declared angle, feed and
    /// shortest reversal). None declares that no stock stands above the
    /// entries; an entry that has stock above it is then refused (see
    /// `ParallelPlan::plunge_or_ramp`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry: Option<crate::entry::PocketEntry>,
    /// Stretches of a pass where the cutter is proven above the original
    /// stock top are left out (None or true, #613), reported as
    /// `empty_cut_mm`; false keeps every pass whole. See `air_runs`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub omit_empty_cuts: Option<bool>,
    /// Scallop: climb (None or `climb`) or conventional milling with a
    /// clockwise spindle, the stock still to cut on the cutter's right or
    /// left (#618). A raster whose angle is chosen (`pass_angle_deg` auto)
    /// takes it with `one_way`, and sets `reverse` by the angle. Other
    /// patterns refuse it: the raster's direction is `reverse` with
    /// `one_way`, the others have their own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_sense: Option<crate::adaptive::CuttingSense>,
}
/// What a surface finishing pass's containment boundary holds in (#618),
/// as established CAM offers it (Fusion's "Tool containment": tool inside the
/// boundary, or the tool centre on it; a contact-point boundary for
/// finishing a selected area of the part).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ContainBy {
    /// The whole cutter stays inside (the limits' own rule).
    #[default]
    Cutter,
    /// The tool centre stays inside; the cutter may reach past the boundary
    /// by its radius.
    Center,
    /// The ball's contact point with the part stays inside: the boundary
    /// selects the finished area of the surface. Ball end mills.
    Contact,
}

fn default_axis() -> TraverseAxis {
    TraverseAxis::X
}
pub(crate) fn ninety() -> f64 {
    90.
}
/// Stock cells standing above the target by more than a threshold.
struct RestMap {
    nx: usize,
    ny: usize,
    min: [f64; 2],
    step: [f64; 2],
    flags: Vec<bool>,
    /// Committed stock lower bounds per cell: stock certainly present.
    lower: Vec<f64>,
}
impl RestMap {
    /// Uses the stock's lower bounds (stock certainly present; the upper
    /// bounds are conservative by up to about a cell on slopes) and the
    /// highest the surface may rise within the cell, so a flagged cell
    /// certainly holds stock above the target by more than the threshold
    /// (thinner rest, within the stock resolution, is not seen).
    fn new(
        target: &crate::flat::Index,
        stock: &Stock,
        allowance: f64,
        threshold: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let [nx, ny] = stock.dimensions();
        let step = stock.cell_widths_mm();
        let reach = step[0].hypot(step[1]) / 2.;
        let cells = stock.cells();
        let workers = std::thread::available_parallelism().map_or(1, usize::from);
        let rows = crate::roughing::parallel::ordered(
            ny,
            workers,
            cancel,
            |j, signal| {
                if signal.is_cancelled() {
                    return Err("rest finishing cancelled".into());
                }
                let (mut seen, mut stamp) = (vec![0u32; target.len()], 0u32);
                let mut row = Vec::with_capacity(nx);
                for i in 0..nx {
                    let q = stock.cell_center(j * nx + i).unwrap();
                    // Exact highest target point over the cell's disk.
                    let top = target.max_height(q, q, reach, &mut seen, &mut stamp);
                    row.push(cells[j * nx + i].lower_mm - (top + allowance) > threshold);
                }
                Ok(row)
            },
            |_| Ok(()),
        )?;
        let flags = rows.into_iter().flatten().collect();
        Ok(Self {
            nx,
            ny,
            min: [stock.spec().min_mm[0], stock.spec().min_mm[1]],
            step,
            flags,
            lower: cells.iter().map(|c| c.lower_mm).collect(),
        })
    }
    /// The real flat/ball/bull profile at its planned tip height may reach
    /// more than `threshold` into a flagged cell. The cell's enclosing disk
    /// deliberately retains uncertain strokes; selection is not a removal
    /// certificate, and the full stock/material replay still decides completion.
    fn engaged(&self, p: [f64; 2], tip_z: f64, radius: f64, corner: f64, threshold: f64) -> bool {
        let half = self.step[0].hypot(self.step[1]) / 2.;
        let range = |k: usize, n: usize| {
            let lo = ((p[k] - radius - half - self.min[k]) / self.step[k])
                .floor()
                .max(0.) as usize;
            let hi = ((p[k] + radius + half - self.min[k]) / self.step[k]).floor();
            if hi < 0. {
                return 0..0;
            }
            lo.min(n)..(hi as usize + 1).min(n)
        };
        for j in range(1, self.ny) {
            for i in range(0, self.nx) {
                let k = j * self.nx + i;
                if !self.flags[k] {
                    continue;
                }
                let c = [
                    self.min[0] + (i as f64 + 0.5) * self.step[0],
                    self.min[1] + (j as f64 + 0.5) * self.step[1],
                ];
                let near = ((c[0] - p[0]).hypot(c[1] - p[1]) - half).max(0.);
                if near <= radius {
                    let arc = (near - (radius - corner)).max(0.);
                    let bottom = tip_z + corner - (corner * corner - arc * arc).max(0.).sqrt();
                    if self.lower[k] - bottom > threshold {
                        return true;
                    }
                }
            }
        }
        false
    }
}
/// Where rest finishing (`rest_threshold_mm`) still has stock to cut. `axial`:
/// the stock to leave on floors.
fn rest_map(
    op: &ParallelOperation,
    mesh: &SurfaceMesh,
    stock: Option<&Stock>,
    radius: f64,
    axial: f64,
    guard: f64,
    cancel: &impl CancelSignal,
) -> Result<Option<RestMap>, String> {
    let Some(threshold) = op.rest_threshold_mm else {
        return Ok(None);
    };
    crate::heights::require(
        "rest finishing",
        [
            (
                threshold.is_finite() && threshold > guard && threshold <= 10.,
                format!("rest_threshold_mm {threshold} must be positive"),
            ),
            (
                stock.is_some(),
                "rest finishing needs the stock left by the preceding operations".into(),
            ),
        ],
    )?;
    let target = crate::flat::Index::new(mesh, op.floor_z_mm, radius, cancel)?;
    RestMap::new(
        &target,
        stock.unwrap(),
        axial + mesh.surface_error_mm,
        threshold,
        cancel,
    )
    .map(Some)
}
fn is_false(v: &bool) -> bool {
    !*v
}
pub(crate) fn is_zero(v: &f64) -> bool {
    *v == 0.
}
pub(crate) fn is_ninety(v: &f64) -> bool {
    *v == 90.
}
/// Validate contact angle limits; Some((from, to)) in radians when limited.
pub(crate) fn slope_limits(what: &str, from: f64, to: f64) -> Result<Option<(f64, f64)>, String> {
    crate::heights::require(
        what,
        [(
            from.is_finite()
                && to.is_finite()
                && (0. ..90.).contains(&from)
                && from < to
                && to <= 90.,
            format!(
                "slope_from_deg {from} and slope_to_deg {to} must satisfy 0 <= from < to <= 90"
            ),
        )],
    )?;
    Ok((from > 0. || to < 90.).then(|| (from.to_radians(), to.to_radians())))
}
/// `air_runs`'s result: the passes kept, and the length and number of the
/// stretches left out.
pub(crate) struct AirRuns {
    pub passes: Vec<Vec<[f64; 2]>>,
    pub omitted_mm: f64,
    pub stretches: usize,
}

/// The XY passes without their stretches that are proven to cut nothing
/// (#613), with the length left out and the number of stretches.
///
/// A 3-axis cutter's tip is a point of the cutter, and the solid stands below
/// the part's surface at every XY, so the tip can never be lower than the
/// highest facet over its XY, less the mesh's `surface_error_mm`, plus the
/// stock to leave (`raise_mm` is the two together). Where that is above
/// `top_mm` (the original stock top plus a guard), the whole cutter is above
/// every stock cell there, since stock only loses material. Each facet's height is
/// linear along a pass segment, so the stretches where it rises above the top
/// are exact intervals: no sampling. Facets seen edge-on are skipped; their
/// top edges belong to their neighbours, and skipping them only keeps more.
/// An air stretch shorter than `min_air_mm` is kept: cutting through it costs
/// less than a retract, and keeping a move is always safe.
pub(crate) fn air_runs(
    passes: Vec<Vec<[f64; 2]>>,
    mesh: &SurfaceMesh,
    raise_mm: f64,
    top_mm: f64,
    min_air_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<AirRuns, String> {
    struct Facet {
        v: [[f64; 2]; 3],
        plane: [f64; 3],
        lo: [f64; 2],
        hi: [f64; 2],
    }
    let mut facets = Vec::new();
    for t in mesh.triangles.iter() {
        if t.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max) + raise_mm <= top_mm {
            continue;
        }
        let (a, b, c) = (t[0], t[1], t[2]);
        let det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        if det.abs() < 1e-12 {
            continue;
        }
        // z = p x + q y + r through the three vertices (Cramer's rule).
        let p = ((b[2] - a[2]) * (c[1] - a[1]) - (c[2] - a[2]) * (b[1] - a[1])) / det;
        let q = ((c[2] - a[2]) * (b[0] - a[0]) - (b[2] - a[2]) * (c[0] - a[0])) / det;
        let r = a[2] - p * a[0] - q * a[1];
        let mut v = [[a[0], a[1]], [b[0], b[1]], [c[0], c[1]]];
        if det < 0. {
            v.swap(1, 2);
        }
        let lo = [
            v.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min),
            v.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min),
        ];
        let hi = [
            v.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max),
            v.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max),
        ];
        facets.push(Facet {
            v,
            plane: [p, q, r],
            lo,
            hi,
        });
    }
    if facets.is_empty() {
        return Ok(AirRuns {
            passes,
            omitted_mm: 0.,
            stretches: 0,
        });
    }
    // A uniform grid over the facets' extent.
    let lo = [
        facets.iter().map(|f| f.lo[0]).fold(f64::INFINITY, f64::min),
        facets.iter().map(|f| f.lo[1]).fold(f64::INFINITY, f64::min),
    ];
    let hi = [
        facets
            .iter()
            .map(|f| f.hi[0])
            .fold(f64::NEG_INFINITY, f64::max),
        facets
            .iter()
            .map(|f| f.hi[1])
            .fold(f64::NEG_INFINITY, f64::max),
    ];
    let n = ((facets.len() as f64).sqrt().ceil() as usize).clamp(1, 256);
    let size = [
        ((hi[0] - lo[0]) / n as f64).max(1e-9),
        ((hi[1] - lo[1]) / n as f64).max(1e-9),
    ];
    let cell =
        |x: f64, axis: usize| (((x - lo[axis]) / size[axis]).floor().max(0.) as usize).min(n - 1);
    let mut grid: Vec<Vec<u32>> = vec![Vec::new(); n * n];
    for (k, f) in facets.iter().enumerate() {
        for j in cell(f.lo[1], 1)..=cell(f.hi[1], 1) {
            for i in cell(f.lo[0], 0)..=cell(f.hi[0], 0) {
                grid[j * n + i].push(k as u32);
            }
        }
    }
    let cross = |u: [f64; 2], w: [f64; 2]| u[0] * w[1] - u[1] * w[0];
    let mut seen = vec![usize::MAX; facets.len()];
    let mut visit = 0usize;
    let mut out = Vec::new();
    let (mut omitted, mut stretches) = (0f64, 0usize);
    // Air stretches by arc length along the pass (#626): a pattern pass is
    // many short chords, so a stretch is measured across segment ends
    // before min_air_mm is applied to it.
    let mut air: Vec<[f64; 2]> = Vec::new();
    let mut segment: Vec<[f64; 2]> = Vec::new();
    for pass in passes {
        if cancel.is_cancelled() {
            return Err("finishing air check cancelled".into());
        }
        air.clear();
        let mut along = 0f64;
        for w in pass.windows(2) {
            let (a, b) = (w[0], w[1]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let length = d[0].hypot(d[1]);
            segment.clear();
            if length > 0.
                && a[0].max(b[0]) >= lo[0]
                && a[0].min(b[0]) <= hi[0]
                && a[1].max(b[1]) >= lo[1]
                && a[1].min(b[1]) <= hi[1]
            {
                visit += 1;
                for j in cell(a[1].min(b[1]), 1)..=cell(a[1].max(b[1]), 1) {
                    for i in cell(a[0].min(b[0]), 0)..=cell(a[0].max(b[0]), 0) {
                        for &k in &grid[j * n + i] {
                            let k = k as usize;
                            if seen[k] == visit {
                                continue;
                            }
                            seen[k] = visit;
                            let f = &facets[k];
                            let (mut t0, mut t1) = (0f64, 1f64);
                            // Inside the (counter-clockwise) facet: left of each edge.
                            for e in 0..3 {
                                let (p, q) = (f.v[e], f.v[(e + 1) % 3]);
                                let edge = [q[0] - p[0], q[1] - p[1]];
                                let f0 = cross(edge, [a[0] - p[0], a[1] - p[1]]);
                                let slope = cross(edge, d);
                                if slope == 0. {
                                    if f0 < 0. {
                                        t1 = -1.;
                                    }
                                } else if slope > 0. {
                                    t0 = t0.max(-f0 / slope);
                                } else {
                                    t1 = t1.min(-f0 / slope);
                                }
                            }
                            // Above the top: plane height + raise > top.
                            let h0 = f.plane[0] * a[0] + f.plane[1] * a[1] + f.plane[2] + raise_mm
                                - top_mm;
                            let dh = f.plane[0] * d[0] + f.plane[1] * d[1];
                            if dh == 0. {
                                if h0 <= 0. {
                                    t1 = -1.;
                                }
                            } else if dh > 0. {
                                t0 = t0.max(-h0 / dh);
                            } else {
                                t1 = t1.min(-h0 / dh);
                            }
                            if t1 > t0 {
                                segment.push([t0, t1]);
                            }
                        }
                    }
                }
            }
            air.extend(
                segment
                    .iter()
                    .map(|&[t0, t1]| [along + t0 * length, along + t1 * length]),
            );
            along += length;
        }
        // Merge (stretches that meet, within a hair, are one), then keep
        // air stretches of at least min_air_mm: cutting through a shorter
        // one costs less than a retract, and keeping a move is always safe.
        air.sort_by(|x, y| x[0].total_cmp(&y[0]));
        let mut merged: Vec<[f64; 2]> = Vec::with_capacity(air.len());
        for &[s, e] in air.iter() {
            match merged.last_mut() {
                Some(last) if s <= last[1] + 1e-9 => last[1] = last[1].max(e),
                _ => merged.push([s, e]),
            }
        }
        merged.retain(|[s, e]| e - s >= min_air_mm);
        if merged.is_empty() {
            out.push(pass);
            continue;
        }
        // The pass outside the stretches, each piece cut as its own pass.
        let mut cumulative = Vec::with_capacity(pass.len());
        let mut total = 0f64;
        cumulative.push(0.);
        for w in pass.windows(2) {
            total += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            cumulative.push(total);
        }
        let point = |l: f64| {
            let i = cumulative
                .partition_point(|&c| c <= l)
                .clamp(1, pass.len() - 1);
            let (c0, c1) = (cumulative[i - 1], cumulative[i]);
            let t = if c1 > c0 {
                ((l - c0) / (c1 - c0)).clamp(0., 1.)
            } else {
                0.
            };
            let (a, b) = (pass[i - 1], pass[i]);
            [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        };
        let mut start = 0f64;
        for &[s, e] in merged.iter().chain(std::iter::once(&[total, total])) {
            let s = s.min(total);
            if s > start {
                let mut run = vec![point(start)];
                let inside = cumulative.partition_point(|&c| c <= start)
                    ..cumulative.partition_point(|&c| c < s);
                run.extend_from_slice(&pass[inside]);
                run.push(point(s));
                out.push(run);
            }
            if e > s {
                omitted += e.min(total) - s;
                stretches += 1;
            }
            start = start.max(e);
        }
    }
    Ok(AirRuns {
        passes: out,
        omitted_mm: omitted,
        stretches,
    })
}

/// Split XY passes into the runs whose samples (at most `spacing` apart)
/// satisfy `keep`; each run is cut as its own pass.
pub(crate) fn filter_runs(
    passes: Vec<Vec<[f64; 2]>>,
    spacing: f64,
    mut keep: impl FnMut([f64; 2]) -> Result<bool, String>,
) -> Result<Vec<Vec<[f64; 2]>>, String> {
    filter_runs_by::<1>(passes, spacing, |p| Ok((!keep(p)?).then_some(0))).map(|(runs, _)| runs)
}

/// Join passes whose ends are within `within` of each other (#693, #23).
///
/// Every pass is otherwise left by a retract and the next entered from
/// above, however near the two are: a raster of 41 rows retracts 41 times.
/// Here the pass that follows is joined to the one before by the straight
/// way between their ends, which then is a chord of the pass like any
/// other: lifted onto the part, split where it needs it, and proven for
/// clearance and path error with the rest. A link is made only where `open`
/// holds at every point of it `spacing` apart (the slope limits and the
/// machining limits hold on a link as on a pass).
///
/// `reorder` (passes that may be cut either way, in any order: the rows of
/// a to-and-fro raster): after each pass the next is the one with an end
/// nearest, taken from that end, a pass that can be linked before one that
/// cannot. Rows cut into pieces by slope limits are then cut piece by piece
/// down one side of what divides them and back up the other, not row by row
/// across it. Otherwise the passes keep their order and direction, and one
/// is linked to the next where their ends are near.
///
/// Returns the passes and how many were joined to the one before.
pub(crate) fn link_passes(
    mut passes: Vec<Pass>,
    within: f64,
    reorder: bool,
    spacing: f64,
    mut open: impl FnMut([f64; 2]) -> Result<bool, String>,
    cancel: &impl CancelSignal,
) -> Result<(Vec<Pass>, usize), String> {
    let d = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let mut clear = |a: [f64; 2], b: [f64; 2]| -> Result<bool, String> {
        let gap = d(a, b);
        if gap > within {
            return Ok(false);
        }
        let n = (gap / spacing).ceil().max(1.) as usize;
        for k in 1..n {
            let t = k as f64 / n as f64;
            if !open([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])])? {
                return Ok(false);
            }
        }
        Ok(true)
    };
    passes.retain(|p| p.len() >= 2);
    let mut out: Vec<Pass> = Vec::with_capacity(passes.len());
    let mut links = 0;
    let mut rest: std::collections::VecDeque<Pass> = passes.into();
    while let Some(mut next) = rest.pop_front() {
        if cancel.is_cancelled() {
            return Err("pass linking cancelled".into());
        }
        let Some(last) = out.last_mut() else {
            out.push(next);
            continue;
        };
        let at = last[last.len() - 1];
        let mut linked = clear(at, next[0])?;
        if reorder {
            // The nearest end among the passes left, first among those a
            // link reaches. (`next` is the first of them and is put back.)
            rest.push_front(next);
            let mut best: Option<(bool, f64, usize, bool)> = None;
            for (i, pass) in rest.iter().enumerate() {
                for (reverse, end) in [(false, pass[0]), (true, pass[pass.len() - 1])] {
                    let gap = d(at, end);
                    // Only a candidate that could beat the best is tested.
                    let reach = gap <= within
                        && best.is_none_or(|(l, g, _, _)| !l || gap < g)
                        && clear(at, end)?;
                    let better = match best {
                        None => true,
                        Some((l, g, _, _)) => (reach && !l) || (reach == l && gap < g),
                    };
                    if better {
                        best = Some((reach, gap, i, reverse));
                    }
                }
            }
            let (reach, _, i, reverse) = best.unwrap();
            next = rest.remove(i).unwrap();
            if reverse {
                next.reverse();
            }
            linked = reach;
        }
        if linked {
            let skip = usize::from(next[0] == at);
            last.extend_from_slice(&next[skip..]);
            links += 1;
        } else {
            out.push(next);
        }
    }
    Ok((out, links))
}

/// What `filter_runs_by` left out for one reason: the length along the
/// passes (each sample left out counts the step to the next, so to within
/// a `spacing` at each end of a stretch) and the number of stretches.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Skipped {
    pub length_mm: f64,
    pub stretches: usize,
}
impl Skipped {
    fn none(&self) -> bool {
        self.stretches == 0
    }
}

/// The points of a pass that `filter_runs_by` judges, at most `spacing` apart
/// with every vertex among them, each with the way to the next.
fn each_sample(
    pass: &[[f64; 2]],
    spacing: f64,
    mut visit: impl FnMut([f64; 2], f64) -> Result<(), String>,
) -> Result<(), String> {
    for w in pass.windows(2) {
        let (a, b) = (w[0], w[1]);
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        let n = (length / spacing).ceil().max(1.) as usize;
        for k in 0..n {
            let t = k as f64 / n as f64;
            visit(
                [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])],
                length / n as f64,
            )?;
        }
    }
    pass.last().map_or(Ok(()), |&last| visit(last, 0.))
}
/// Whether the samples of `passes` fit the memory there is.
fn sampling_memory(passes: &[Pass], spacing: f64) -> Result<(), String> {
    let mut samples = 0f64;
    for pass in passes {
        for w in pass.windows(2) {
            samples += ((w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) / spacing).ceil() + 1.;
        }
    }
    if !samples.is_finite() || samples > u32::MAX as f64 {
        return Err("pass limits need too many samples".into());
    }
    crate::resources::check_memory(samples as u128 * 16, "limited passes")
}

/// The runs kept, and per reason what was left out (`filter_runs_by`).
type FilteredRuns<const N: usize> = (Vec<Vec<[f64; 2]>>, [Skipped; N]);

/// `filter_runs`, with the reason a sample is left out: `skip` gives None
/// for a sample that is kept, or which of `N` reasons leaves it out. Returns
/// the runs and, per reason, what it left out. A stretch is a run of
/// neighbouring samples of one pass left out for one reason.
pub(crate) fn filter_runs_by<const N: usize>(
    passes: Vec<Vec<[f64; 2]>>,
    spacing: f64,
    mut skip: impl FnMut([f64; 2]) -> Result<Option<usize>, String>,
) -> Result<FilteredRuns<N>, String> {
    sampling_memory(&passes, spacing)?;
    let mut out = vec![];
    let mut skipped = [Skipped::default(); N];
    for pass in passes {
        let mut run: Vec<[f64; 2]> = vec![];
        // The reason the sample before this one was left out, in this pass.
        let mut before: Option<usize> = None;
        let mut visit =
            |p: [f64; 2], step: f64, out: &mut Vec<Vec<[f64; 2]>>| -> Result<(), String> {
                let reason = skip(p)?;
                match reason {
                    None => {
                        if run.last() != Some(&p) {
                            run.push(p);
                        }
                    }
                    Some(why) => {
                        if run.len() >= 2 {
                            out.push(std::mem::take(&mut run));
                        } else {
                            run.clear();
                        }
                        skipped[why].length_mm += step;
                        if before != Some(why) {
                            skipped[why].stretches += 1;
                        }
                    }
                }
                before = reason;
                Ok(())
            };
        each_sample(&pass, spacing, |p, step| visit(p, step, &mut out))?;
        if run.len() >= 2 {
            out.push(run);
        }
    }
    Ok((out, skipped))
}
impl<G> ParallelOperation<G> {
    /// Raster row `row` is cut from the high end of the axis to the low end.
    /// Zigzag alternates from the first row's direction; one-way keeps it.
    fn row_reversed(&self, row: usize) -> bool {
        self.reverse ^ (!self.one_way && row % 2 == 1)
    }
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<ParallelOperation<H>, E> {
        Ok(ParallelOperation {
            limits: self.limits,
            contain_by: self.contain_by,
            entry: self.entry,
            omit_empty_cuts: self.omit_empty_cuts,
            cutting_sense: self.cutting_sense,
            id: self.id,
            tool: self.tool,
            surface: f(self.surface)?,
            floor_z_mm: self.floor_z_mm,
            stepover_mm: self.stepover_mm,
            scallop_height_mm: self.scallop_height_mm,
            fit_arcs: self.fit_arcs,
            fit_helices: self.fit_helices,
            clearance_z_mm: self.clearance_z_mm,
            axis: self.axis,
            pass_angle_deg: self.pass_angle_deg,
            reverse: self.reverse,
            one_way: self.one_way,
            slope_aware_stepover: self.slope_aware_stepover,
            pattern: self.pattern,
            slope_from_deg: self.slope_from_deg,
            slope_to_deg: self.slope_to_deg,
            slope_boundary_pass: self.slope_boundary_pass,
            rest_threshold_mm: self.rest_threshold_mm,
            stock_to_leave_mm: self.stock_to_leave_mm,
            axial_stock_to_leave_mm: self.axial_stock_to_leave_mm,
            link_within_mm: self.link_within_mm,
            path_error_mm: self.path_error_mm,
            safety_margin_mm: self.safety_margin_mm,
            entry_air_gap_mm: self.entry_air_gap_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
            retract_z_mm: self.retract_z_mm,
            feed_z_mm: self.feed_z_mm,
        })
    }
}

#[derive(Serialize)]
pub struct ParallelReport {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock_top: Option<FinishingStockTop>,
    pub strategy: &'static str,
    /// Raster rows all cut in the same direction (reported when requested).
    #[serde(skip_serializing_if = "is_false")]
    pub one_way: bool,
    pub geometric_residual_status: ResidualStatus,
    pub triangles: usize,
    pub rows: usize,
    pub row_pitch_mm: f64,
    /// Spiral with `slope_aware_stepover` (#40): the least pitch of its
    /// turns in plan (the stepover times the least cosine of the surface's
    /// slope along the radius). `row_pitch_mm` is the stepover along the
    /// surface.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spiral_least_pitch_mm: Option<f64>,
    /// Morph (#43): the blended curves between the two paths, both
    /// included, and with `skip_crowded_passes` the stretches of them left
    /// out where the passes crowd and their length in plan.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub morph_levels: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub morph_left_out_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub morph_left_out: Option<usize>,
    /// Pencil (#45): crease points located between the sample grid's
    /// crossings, and the chords on which none was found (chain ends,
    /// junctions): those are placed as the sample grid left them.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pencil_points_added: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pencil_unrefined_chords: Option<usize>,
    /// With `slope_boundary_pass` (#47): the passes along the curves where
    /// the contact slope is `slope_to_deg`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub slope_boundary_passes: Option<usize>,
    /// With `link_within_mm`: the passes joined to the one before by a cut
    /// along the part.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub linked_passes: Option<usize>,
    /// Radial with `max_stepover_mm` (#41): the shorter spokes added between
    /// those of the angular step, and the most the angle between two was
    /// halved. `row_pitch_mm` is then the bound itself.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radial_spokes_added: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radial_halvings: Option<usize>,
    /// The scallop height asked for, and the stepover it set (#618).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scallop_height_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scallop_stepover_mm: Option<f64>,
    /// The raster's pass angle, when it is not along X or Y (#618).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pass_angle_deg: Option<f64>,
    /// The pass angle chosen for the part, why, and what the other angles
    /// would have cost (`pass_angle_deg` auto, #39).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pass_direction: Option<PassDirection>,
    /// What the containment held in, when not the whole cutter (#618).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub contain_by: Option<ContainBy>,
    #[serde(skip_serializing_if = "is_false")]
    pub slope_aware_stepover: bool,
    pub rows_completed: usize,
    pub cut_segments: usize,
    pub adaptive_splits: usize,
    pub compacted_vertices: usize,
    /// Constant-height XY cuts accepted by the arc proof.
    #[serde(skip_serializing_if = "no_entries")]
    pub fitted_arcs: usize,
    /// Of those, the ones that climb: cut as helices (#40).
    #[serde(skip_serializing_if = "no_entries")]
    pub fitted_helices: usize,
    pub reused_segments: usize,
    pub vertical_transitions: usize,
    pub transition_moves: usize,
    pub max_transition_height_mm: f64,
    /// Passes entered by the declared ramp because the live stock stood
    /// above the pass's entry height.
    #[serde(skip_serializing_if = "no_entries")]
    pub ramped_entries: usize,
    /// Of those, passes too short to ramp on (or to reverse a ramp on)
    /// entered by a ramp along their lead-in line instead (#586).
    #[serde(skip_serializing_if = "no_entries")]
    pub lead_in_ramps: usize,
    /// Passes entered by a plunge in air back along their first segment and
    /// a horizontal lead, because live stock stood above the air entry.
    #[serde(skip_serializing_if = "no_entries")]
    pub side_entries: usize,
    /// Passes whose entry could not be planned where they were given to
    /// start and that were taken from another end instead (`retake_pass`):
    /// a ring from its highest point, an open geodesic pass from its other
    /// end.
    #[serde(skip_serializing_if = "no_entries")]
    pub retaken_passes: usize,
    /// The most stock an entry plunge was let through where the stock
    /// cells cannot tell stock from the part: a cell whose upper bound is no
    /// higher than the part's highest point within it (stock finished to
    /// size) may stand above the cutter's face by up to the part's height
    /// range across that cell.
    pub max_admitted_plunge_mm: f64,
    pub path_error_mm: f64,
    pub safety_margin_mm: f64,
    pub stock_to_leave_mm: f64,
    /// The floor (axial) stock left, when it differs from the walls' (#618).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axial_stock_to_leave_mm: Option<f64>,
    pub surface_error_mm: f64,
    /// Ball end mill: the certified bound; None for a flat end mill.
    pub max_certified_path_excess_mm: Option<f64>,
    /// Flat end mill: the largest sampled chord excess.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_sampled_path_excess_mm: Option<f64>,
    pub flat_reference_scallop_mm: f64,
    pub work: SurfaceWork,
    pub clearance_proof: &'static str,
    pub surface_completion: &'static str,
    /// Geodesic passes: the measured spacing and scallop (#12).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub geodesic: Option<geodesic::GeodesicReport>,
    /// What of the pattern was left out, and why (#42): where the stock is
    /// already within the rest threshold, where the ball's contact is
    /// outside the slope limits, and where the cutter is outside the
    /// machining limits. Lengths are along the pattern in plan. Nothing of a
    /// pattern is left out without being counted here or in `empty_cut_mm`.
    #[serde(skip_serializing_if = "Skipped::none")]
    pub skipped_by_rest: Skipped,
    #[serde(skip_serializing_if = "Skipped::none")]
    pub skipped_by_slope: Skipped,
    #[serde(skip_serializing_if = "Skipped::none")]
    pub skipped_by_limits: Skipped,
    /// Pass length left out because the cutter there is proven above the
    /// original stock top (`omit_empty_cuts`, #613), and how many stretches.
    #[serde(skip_serializing_if = "no_length")]
    pub empty_cut_mm: f64,
    #[serde(skip_serializing_if = "no_entries")]
    pub empty_cut_stretches: usize,
}
fn no_length(x: &f64) -> bool {
    *x == 0.
}
fn no_entries(n: &usize) -> bool {
    *n == 0
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Lift,
    Approach,
    Entry,
    /// Zigzag down along the row through stock above the entry height.
    Ramp,
    Lead,
    Cut,
    Exit,
    Retract,
    /// Leaving-feed height -> retract height (clearance after the last row).
    Rise,
    /// Travel height -> feed height (or the air entry if higher).
    Descend,
    Done,
}
pub struct ParallelPlan {
    /// Flat end mill contact (None: ball, through `surface`).
    flat: Option<FlatContact>,
    flat_scratch: Scratch,
    /// Reference point to tip (the ball radius; 0 for a flat end mill).
    tip_offset: f64,
    op: ParallelOperation,
    heights: crate::heights::Heights,
    spec: StockSpec,
    surface: PreparedSurface,
    initial: Vec3,
    position: Vec3,
    radius: f64,
    inflated: f64,
    protected: f64,
    /// How far the ball's centre stands above its rest on the part offset
    /// by the radial stock: axial less radial stock to leave (#618). 0 when
    /// they agree, and for flat and bull-nose cutters (their tip's lift is
    /// the axial stock).
    shift: f64,
    axis: usize,
    low: f64,
    high: f64,
    row: usize,
    start: Vec3,
    end: Vec3,
    air_start: Vec3,
    air_end: Vec3,
    /// Current pass, lifted onto the surface, and how far it is cut.
    vertices: Vec<Vec3>,
    cut: CutState,
    ahead: Ahead,
    /// Cross-track coordinates of the optional variable-spacing raster.
    raster_coordinates: Vec<f64>,
    /// XY polylines of a non-raster pattern (entered by a vertical plunge).
    passes: Vec<Pass>,
    /// Each of `passes` in finer chords (`FINE_CHORD`), to fit arcs to: the
    /// same stretch of the same curve. A pass where they do not pay is cut
    /// as `passes` has it, which is how it is cut without `fit_arcs` (#23).
    /// Empty where the pattern is not chorded finer.
    finer_passes: Vec<Option<Pass>>,
    /// The current pass's chording (`Cutter::fine`).
    pass_fine: bool,
    /// The current pass's moves, where it was planned before it was entered
    /// (`Ahead::choose`).
    planned: Option<Planned>,
    /// Ramp points (tip) down to the pass's air entry, at the entry feed.
    ramp: std::collections::VecDeque<Vec3>,
    /// Where the entry plunge stops (tip): the entry, or a ramp's start.
    entry_target: f64,
    /// The operation's machining limits (side entries are checked on them).
    limits: Option<crate::limits::PreparedLimits>,
    /// The part, for its highest point within a stock cell (entry checks).
    part: crate::flat::Index,
    part_scratch: std::cell::RefCell<(Vec<u32>, u32)>,
    phase: Phase,
    next_id: u64,
    expected_generation: Option<u64>,
    drained: bool,
    report: ParallelReport,
    stock_ceiling: Option<StockCeiling>,
    /// When the remaining stock stands higher above the floor than the
    /// cutting length: the tool parts above the flutes (neck, shank, holder
    /// sections), each checked against the stock under it on every feed
    /// move (the depth the pass actually cuts, not the stock top over the
    /// floor; issues #88, #161).
    move_depth: Option<crate::reach::MoveDepth>,
    /// How the run splits the straight-up lift after each row (#441).
    lift_split: Option<crate::lift::Lifts>,
}
impl ParallelPlan {
    /// Split the straight-up lift after each row where the stock beside the
    /// tool ends (#441, `OperationPlan::split_lifts`).
    pub(crate) fn split_lifts(&mut self, lifts: crate::lift::Lifts) {
        self.lift_split = Some(lifts);
    }
    pub fn prepare_with_stock(
        op: ParallelOperation,
        tool: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        if stock.spec().max_mm[2] - op.floor_z_mm
            < tool.cutter.cutting_length_mm - 16. * op.tolerance_mm
        {
            return Self::prepare_inner(
                op,
                tool,
                stock.spec(),
                Some(stock),
                initial,
                first_id,
                cancel,
            );
        }
        let (envelope, ceiling) = StockCeiling::prepare(stock, cancel)?;
        // Stock standing higher above the floor than the cutting length need
        // not be cut that deep: check each move's actual depth instead.
        let per_move = envelope.max_mm[2] - op.floor_z_mm
            >= tool.cutter.cutting_length_mm - 16. * op.tolerance_mm;
        let mut plan = Self::prepare_inner_depth(
            op,
            tool,
            &envelope,
            Some(stock),
            initial,
            first_id,
            per_move,
            cancel,
        )?;
        if per_move {
            plan.move_depth = Some(crate::reach::MoveDepth::new(
                &plan.op.id,
                tool,
                plan.op.tolerance_mm,
            )?);
        }
        plan.spec = stock.spec().clone();
        plan.expected_generation = Some(stock.generation());
        plan.report.stock_top = Some(ceiling.report.clone());
        plan.report.clearance_proof = if plan.move_depth.is_some() {
            "continuous segment clearance against downward-extruded triangles and base with the declared cutter profile; neck/shank/holder above the committed stock under them on every feed move"
        } else {
            "continuous segment clearance against downward-extruded triangles and base with the declared cutter profile; shank/holder above admitted committed stock ceiling"
        };
        plan.stock_ceiling = Some(ceiling);
        Ok(plan)
    }
    pub fn prepare(
        op: ParallelOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_inner(op, tool, spec, None, initial, first_id, cancel)
    }
    fn prepare_inner(
        op: ParallelOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_inner_depth(op, tool, spec, stock, initial, first_id, false, cancel)
    }
    /// `per_move_depth`: the depth below the stock top is checked on every
    /// move against the committed stock (`move_depth`), not here.
    #[allow(clippy::too_many_arguments)]
    fn prepare_inner_depth(
        mut op: ParallelOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        per_move_depth: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        let auto = direction::requested(&mut op)?;
        let mut angle = pass_angle(&mut op)?;
        if op.pattern.is_raster() && op.axis == TraverseAxis::Auto {
            // Rows were cut along Y for it, and nothing said so.
            return Err(
                "parallel finishing: axis is x or y; pass_angle_deg \"auto\" has the rows' direction chosen"
                    .into(),
            );
        }
        spec.grid()?;
        let prepared = tool.prepare()?;
        let cutter = prepared.cutter().definition();
        let radius = cutter.diameter_mm / 2.;
        let guard = 16. * op.tolerance_mm;
        // Scallop height in place of a stepover (#618).
        let scallop = match op.scallop_height_mm {
            None => None,
            Some(h) => {
                if op.stepover_mm != 0. {
                    return Err(format!(
                        "parallel finishing: give scallop_height_mm or stepover_mm, not both (stepover_mm {}, scallop_height_mm {h})",
                        op.stepover_mm
                    ));
                }
                if !matches!(
                    op.pattern,
                    FinishPattern::Raster
                        | FinishPattern::Spiral { .. }
                        | FinishPattern::Scallop
                        | FinishPattern::ScallopIntrinsic
                        | FinishPattern::Geodesic { .. }
                        | FinishPattern::Morph { .. }
                ) {
                    return Err(format!(
                        "scallop_height_mm sets a stepover, which the {} pattern does not use",
                        op.pattern.name()
                    ));
                }
                let spacing = scallop_spacing("parallel finishing", &cutter.shape, radius, h)?;
                op.stepover_mm = spacing;
                Some((h, spacing))
            }
        };
        // Kernel coordinates at a coincident stock face can differ by a few
        // floating-point ulps. Entry reach already includes the larger guard;
        // this admission allowance does not change the protected target.
        let coordinate_guard = 128.
            * f64::EPSILON
            * spec
                .min_mm
                .iter()
                .chain(&spec.max_mm)
                .map(|x| x.abs())
                .fold(1., f64::max);
        let values = [
            op.floor_z_mm,
            op.stepover_mm,
            op.clearance_z_mm,
            op.stock_to_leave_mm,
            op.path_error_mm,
            op.safety_margin_mm,
            op.entry_air_gap_mm,
            op.feed_mm_min,
            op.plunge_mm_min,
            op.tolerance_mm,
            op.spindle_rpm,
        ];
        crate::heights::require(
            "parallel finishing",
            [
                (
                    valid_id(&op.id),
                    format!("id {:?} is not a valid identifier", op.id),
                ),
                (
                    op.tool == tool.id,
                    format!(
                        "tool {:?} does not match the assembly {:?}",
                        op.tool, tool.id
                    ),
                ),
                (
                    matches!(
                        cutter.shape,
                        CutterShape::Ball | CutterShape::Flat | CutterShape::Bull { .. }
                    ) && cutter.center_cutting,
                    format!(
                        "this operation needs a center-cutting ball, flat or bull-nose end mill{}",
                        cutter.shape.why_not_upright()
                    ),
                ),
                (
                    !matches!(cutter.shape, CutterShape::Flat | CutterShape::Bull { .. })
                        || (op.slope_from_deg == 0.
                            && op.slope_to_deg == 90.
                            && !matches!(
                                op.pattern,
                                FinishPattern::Pencil { .. }
                                    | FinishPattern::Scallop | FinishPattern::ScallopIntrinsic
                                    | FinishPattern::Geodesic { .. }
                            )),
                    "slope limits, pencil, scallop and geodesic passes need a ball end mill (a flat end mill has no single contact normal)".into(),
                ),
                (
                    values.iter().all(|x| x.is_finite()),
                    "all numeric parameters must be finite".into(),
                ),
                (
                    (1e-7..=0.001).contains(&op.tolerance_mm),
                    format!(
                        "tolerance_mm {} must be within 1e-7..0.001",
                        op.tolerance_mm
                    ),
                ),
                (
                    (0.0001..=0.1).contains(&op.path_error_mm) && op.path_error_mm > guard,
                    format!(
                        "path_error_mm {} must be within 0.0001..0.1",
                        op.path_error_mm
                    ),
                ),
                (
                    (0.001..=0.1).contains(&op.safety_margin_mm)
                        && op.safety_margin_mm > 4. * guard,
                    format!(
                        "safety_margin_mm {} must be within 0.001..0.1",
                        op.safety_margin_mm
                    ),
                ),
                (
                    (0. ..=radius).contains(&op.stock_to_leave_mm)
                        && op
                            .axial_stock_to_leave_mm
                            .is_none_or(|a| (0. ..=radius).contains(&a)),
                    format!(
                        "stock_to_leave_mm {} and axial_stock_to_leave_mm {:?} must be between 0 and the cutter radius {radius}",
                        op.stock_to_leave_mm, op.axial_stock_to_leave_mm
                    ),
                ),
                (
                    op.floor_z_mm >= spec.min_mm[2] && op.floor_z_mm < spec.max_mm[2],
                    crate::heights::floor_outside_stock(op.floor_z_mm, spec.min_mm[2], spec.max_mm[2]),
                ),
                (
                    per_move_depth || spec.max_mm[2] - op.floor_z_mm < cutter.cutting_length_mm - guard,
                    crate::reach::ReachRefusal::cutting_length(&op.id, &op.tool, spec.max_mm[2], op.floor_z_mm, cutter.cutting_length_mm).error(format_args!(
                        "depth {} below the stock top exceeds the cutting length {}",
                        spec.max_mm[2] - op.floor_z_mm,
                        cutter.cutting_length_mm
                    )),
                ),
                if matches!(
                    op.pattern,
                    FinishPattern::Raster
                        | FinishPattern::Spiral { .. }
                        | FinishPattern::Scallop | FinishPattern::ScallopIntrinsic
                        | FinishPattern::Geodesic { .. }
                        | FinishPattern::Morph { .. }
                ) {
                    (
                        op.stepover_mm > guard && op.stepover_mm <= 2. * (radius - guard),
                        format!(
                            "stepover_mm {} must be positive and less than the cutter diameter {}",
                            op.stepover_mm,
                            2. * radius
                        ),
                    )
                } else {
                    (
                        op.stepover_mm == 0.,
                        format!(
                            "stepover_mm {} is not used by the {} pattern; leave it 0",
                            op.stepover_mm,
                            op.pattern.name()
                        ),
                    )
                },
                (
                    op.pattern.is_raster() || !op.reverse,
                    format!(
                        "reverse applies to the raster pattern only; the {} pattern has its own direction",
                        op.pattern.name()
                    ),
                ),
                (
                    op.pattern.is_raster() || !op.one_way,
                    format!(
                        "one_way applies to the raster pattern only; the {} pattern has its own direction",
                        op.pattern.name()
                    ),
                ),
                (
                    op.cutting_sense.is_none()
                        || matches!(
                            op.pattern,
                            FinishPattern::Scallop | FinishPattern::ScallopIntrinsic
                        ),
                    format!(
                        "cutting_sense applies to the scallop pattern only; the {} pattern's direction is {}",
                        op.pattern.name(),
                        if op.pattern.is_raster() {
                            "reverse with one_way"
                        } else {
                            "its own"
                        }
                    ),
                ),
                (
                    op.entry_air_gap_mm >= guard,
                    format!("entry_air_gap_mm {} must be positive", op.entry_air_gap_mm),
                ),
                (
                    op.clearance_z_mm
                        > spec.max_mm[2]
                            + op.surface.surface_error_mm
                            + op.stock_to_leave_mm.max(op.axial_stock_to_leave_mm.unwrap_or(0.))
                            + op.safety_margin_mm
                        && op.clearance_z_mm.abs() <= 1e6,
                    format!(
                        "clearance_z_mm {} must be above the stock top {} (plus surface error, stock to leave and margin)",
                        op.clearance_z_mm, spec.max_mm[2]
                    ),
                ),
                (
                    initial.iter().all(|v| v.is_finite() && v.abs() <= 1e6),
                    "start position must be finite".into(),
                ),
                (
                    initial[2] >= op.clearance_z_mm,
                    format!(
                        "start Z {} is below clearance_z_mm {}",
                        initial[2], op.clearance_z_mm
                    ),
                ),
                (
                    op.feed_mm_min > 0. && op.plunge_mm_min > 0. && op.spindle_rpm > 0.,
                    format!(
                        "feed_mm_min {}, plunge_mm_min {} and spindle_rpm {} must be positive",
                        op.feed_mm_min, op.plunge_mm_min, op.spindle_rpm
                    ),
                ),
                (
                    (1..=9).contains(&op.work_offset),
                    format!("work_offset {} must be 1..9", op.work_offset),
                ),
                (
                    op.tool_number > 0 && op.length_register > 0,
                    "tool_number and length_register must be positive".into(),
                ),
                (
                    first_id != 0 && first_id.checked_add(1).is_some(),
                    "motion ID budget exhausted".into(),
                ),
            ],
        )?;
        if let Some(entry) = &op.entry {
            let Some(ramp) = entry.ramp() else {
                return Err(
                    "parallel finishing: only a RampEntry enters a pass through stock (a helix has no place on a pass line); use entry=RampEntry(angle_deg, ...) or declare none"
                        .into(),
                );
            };
            ramp.validate(op.tolerance_mm, op.plunge_mm_min)?;
        }
        let clipped = if op
            .surface
            .triangles
            .iter()
            .flatten()
            .any(|p| p[2] < op.floor_z_mm)
        {
            Some(
                op.surface
                    .above_floor(op.floor_z_mm, op.tolerance_mm, cancel)?,
            )
        } else {
            None
        };
        // The clipped mesh's error includes what clipping at the floor
        // added (`SurfaceMesh::above_floor`): every offset below uses it.
        let mesh = clipped.as_ref().unwrap_or(&op.surface);
        let surface = mesh.prepare(op.floor_z_mm, op.tolerance_mm, cancel)?;
        if surface.max_z() > spec.max_mm[2] + coordinate_guard {
            return Err("surface target exceeds initial stock top".into());
        }
        let mut limits = slope_limits("parallel finishing", op.slope_from_deg, op.slope_to_deg)?;
        if op.slope_boundary_pass
            && !limits.is_some_and(|(_, hi)| hi < std::f64::consts::FRAC_PI_2 - 1e-9)
        {
            return Err(
                "slope_boundary_pass needs slope_to_deg below 90: it runs along the curve where the slope is slope_to_deg".into(),
            );
        }
        if op.fit_helices && !op.fit_arcs {
            return Err("fit_helices needs fit_arcs: helices are fitted where arcs are".into());
        }
        // Chorded finer as well only where `fitted_cut` can fit an arc.
        let refine = fine_chords(&op)
            && chorded_pattern(&op.pattern)
            && matches!(cutter.shape, CutterShape::Ball)
            && op
                .axial_stock_to_leave_mm
                .is_none_or(|axial| axial == op.stock_to_leave_mm)
            && !per_move_depth;
        let (mut passes, spoke_pitch, spokes, spiral_least_pitch, morphed, curves) =
            Self::passes(&op, mesh, &surface, spec, radius, refine, cancel)?;
        let inflated = radius + op.stock_to_leave_mm + mesh.surface_error_mm + op.safety_margin_mm;
        // Floors keep the axial stock (#618): the ball stands this much
        // above its rest on the part offset by the radial stock.
        let axial = op.axial_stock_to_leave_mm.unwrap_or(op.stock_to_leave_mm);
        let corner = match cutter.shape {
            CutterShape::Flat => Some(0.),
            CutterShape::Bull { corner_radius_mm } => Some(corner_radius_mm),
            _ => None,
        };
        let mut slope_work = SurfaceWork::default();
        // The angle chosen for the part (#39): from here on the operation is
        // the one with that angle given. What the choice looks at is kept for
        // the plan, which looks at the same.
        let (mut chosen_flat, mut chosen_rest, mut pass_direction) = (None, None, None);
        if let Some(auto) = auto {
            chosen_flat = corner
                .map(|c| FlatContact::new(&op, mesh, radius, c, inflated, axial, guard, cancel))
                .transpose()?;
            chosen_rest = rest_map(&op, mesh, stock, radius, axial, guard, cancel)?;
            let direction = direction::choose(
                &direction::Subject {
                    op: &op,
                    mesh,
                    surface: &surface,
                    spec,
                    flat: chosen_flat.as_ref(),
                    rest: chosen_rest.as_ref(),
                    slopes: limits,
                    radius,
                    corner: corner.unwrap_or(radius),
                    inflated,
                    axial,
                    // Rows are fitted with arcs along X and Y only
                    // (`Cutter::fitted_cut`).
                    axes_only: fine_chords(&op)
                        && corner.is_none()
                        && axial == op.stock_to_leave_mm
                        && !per_move_depth,
                    workers: Ahead::default().workers,
                },
                &mut slope_work,
                cancel,
            )?;
            (op.axis, op.pass_angle_deg, angle) = row_direction(direction.angle_deg);
            op.reverse = auto.reverse(op.reverse, op.axis);
            pass_direction = Some(direction);
        }
        let axis = if op.axis == TraverseAxis::X { 0 } else { 1 };
        let cross = 1 - axis;
        // The direction the rows step in, and the rounded rectangle's extent
        // along it: rows along an axis step along the other one.
        let (normal, cross_low, cross_high) = match angle {
            None => {
                let mut n = [0.; 2];
                n[cross] = 1.;
                (n, spec.min_mm[cross] - radius, spec.max_mm[cross] + radius)
            }
            Some(a) => {
                let n = [-a.sin(), a.cos()];
                let corners = [
                    [spec.min_mm[0], spec.min_mm[1]],
                    [spec.max_mm[0], spec.min_mm[1]],
                    [spec.min_mm[0], spec.max_mm[1]],
                    [spec.max_mm[0], spec.max_mm[1]],
                ];
                let along = corners.map(|k| k[0] * n[0] + k[1] * n[1]);
                (
                    n,
                    along.iter().copied().fold(f64::INFINITY, f64::min) - radius,
                    along.iter().copied().fold(f64::NEG_INFINITY, f64::max) + radius,
                )
            }
        };
        // Scan the rounded rectangle expanded by the actual ball radius so
        // sloped edge contacts can lie outside the model's XY footprint.
        let span = match angle {
            None => spec.max_mm[cross] - spec.min_mm[cross] + 2. * radius,
            Some(_) => cross_high - cross_low,
        };
        let raster_coordinates = if op.slope_aware_stepover {
            if !(op.pattern.is_raster()
                || matches!(
                    op.pattern,
                    FinishPattern::Spiral { .. } | FinishPattern::Morph { .. }
                ))
                || !matches!(cutter.shape, CutterShape::Ball)
            {
                return Err(
                    "slope-aware stepover requires a ball-end parallel raster, spiral or morph"
                        .into(),
                );
            }
            if !op.pattern.is_raster() {
                // A spiral's pitch is set where its points are made
                // (`patterns::spiral_sloped`).
                vec![]
            } else {
                slope_raster_coordinates(
                    mesh,
                    normal,
                    cross_low,
                    cross_high,
                    op.stepover_mm,
                    inflated,
                    guard,
                    cancel,
                )?
            }
        } else {
            vec![]
        };
        let (rows, pitch) = match &op.pattern {
            FinishPattern::Raster if !raster_coordinates.is_empty() => (
                raster_coordinates.len(),
                raster_coordinates
                    .windows(2)
                    .map(|w| w[1] - w[0])
                    .fold(0., f64::max),
            ),
            FinishPattern::Raster => {
                let intervals = (span / op.stepover_mm).ceil() as usize;
                if intervals == 0 {
                    return Err("parallel finishing needs at least one row".into());
                }
                (intervals + 1, span / intervals as f64)
            }
            FinishPattern::Spiral { .. } => (passes.len(), op.stepover_mm),
            FinishPattern::Radial { .. } => (passes.len(), spoke_pitch),
            FinishPattern::Project { .. } | FinishPattern::Pencil { .. } => (passes.len(), 0.),
            FinishPattern::Morph { .. } => (passes.len(), op.stepover_mm),
            FinishPattern::Scallop
            | FinishPattern::ScallopIntrinsic
            | FinishPattern::Geodesic { .. } => (passes.len(), op.stepover_mm),
        };
        if let Some(a) = angle {
            // Rows at the pass angle: each line's chord across the rounded
            // rectangle (the stock grown by the ball radius, as the axis
            // rows' extent), cut as a pattern pass and entered as those are.
            let u = [a.cos(), a.sin()];
            for row in 0..rows {
                let c = raster_coordinates
                    .get(row)
                    .copied()
                    .unwrap_or(if row + 1 == rows {
                        cross_high
                    } else {
                        cross_low + row as f64 * pitch
                    });
                let Some((t0, t1)) = rounded_chord(spec, radius, u, normal, c) else {
                    continue;
                };
                // A row touching only a corner's rounding cuts nothing.
                if t1 - t0 <= guard {
                    continue;
                }
                let at = |t: f64| [c * normal[0] + t * u[0], c * normal[1] + t * u[1]];
                passes.push(if op.row_reversed(passes.len()) {
                    vec![at(t1), at(t0)]
                } else {
                    vec![at(t0), at(t1)]
                });
            }
            if passes.is_empty() {
                return Err("parallel finishing needs at least one row".into());
            }
        }
        let flat = match chosen_flat {
            Some(flat) => Some(flat),
            None => corner
                .map(|c| FlatContact::new(&op, mesh, radius, c, inflated, axial, guard, cancel))
                .transpose()?,
        };
        if flat.is_none() {
            surface.prepare_bearings(cancel)?;
        }
        let ahead = Ahead::default();
        let flat_scratch = flat
            .as_ref()
            .map_or_else(Scratch::default, FlatContact::scratch);
        let mut geodesic_report = None;
        let conventional = op.cutting_sense == Some(crate::adaptive::CuttingSense::Conventional);
        if matches!(op.pattern, FinishPattern::Scallop) {
            // Scallop's passes are the exact offsets of the surface's
            // boundary measured along the part (#44): the geodesic planner
            // from the boundary, in contact mode, its passes turned for the
            // cutting sense. They were contours of a distance over a grid of
            // the ball's centres, which is a stepover on the surface the
            // centre moves on, not on the part: on a dome of radius R the
            // passes were R / (R + r) of the stepover apart (13% under on a
            // 20 mm dome with a 3 mm ball), and in a hollow of radius R they
            // were R / (R - r) of it apart (a third over in a 12 mm hollow),
            // so the scallop there was higher than the stepover's.
            let (found, report) = geodesic::passes(
                mesh,
                &surface,
                op.stepover_mm,
                inflated,
                radius + op.stock_to_leave_mm,
                op.path_error_mm,
                &GeodesicSeed::Boundary,
                false,
                limits.take(),
                Some(conventional),
                &mut slope_work,
                cancel,
            )?;
            passes = found;
            geodesic_report = Some(report);
        }
        if matches!(op.pattern, FinishPattern::ScallopIntrinsic) {
            let spacing = (op.stepover_mm / 4.)
                .min(radius / 4.)
                .min((8. * radius * op.path_error_mm).sqrt());
            passes = scallop::passes(
                &surface,
                [spec.min_mm[0] - radius, spec.min_mm[1] - radius],
                [spec.max_mm[0] + radius, spec.max_mm[1] + radius],
                spacing,
                op.stepover_mm,
                inflated,
                true,
                conventional,
                &mut slope_work,
                cancel,
            )?;
        }
        let mut pencil_refined: Option<pencil::Refined> = None;
        if let FinishPattern::Geodesic { seed, tool_centre } = &op.pattern {
            // Geodesic plans inside its slope range (the drive surface is
            // the faces within it): its passes are not cut afterwards.
            let (found, report) = geodesic::passes(
                mesh,
                &surface,
                op.stepover_mm,
                inflated,
                radius + op.stock_to_leave_mm,
                op.path_error_mm,
                seed,
                *tool_centre,
                limits.take(),
                None,
                &mut slope_work,
                cancel,
            )?;
            passes = found;
            geodesic_report = Some(report);
        }
        if let FinishPattern::Pencil {
            min_angle_deg,
            sample_mm,
            rest_stepover_mm,
            rest_passes,
        } = op.pattern
        {
            // Default: a quarter radius, and fine enough that chords sag
            // no more than the path error.
            let spacing =
                sample_mm.unwrap_or((radius / 4.).min((8. * radius * op.path_error_mm).sqrt()));
            crate::heights::require(
                "pencil",
                [
                    (
                        min_angle_deg.is_finite() && (1. ..=90.).contains(&min_angle_deg),
                        format!("min_angle_deg {min_angle_deg} must be within 1..90"),
                    ),
                    (
                        spacing.is_finite() && spacing > guard && spacing <= radius,
                        format!(
                            "sample_mm {spacing} must be positive and at most the tool radius {radius}"
                        ),
                    ),
                    (
                        rest_stepover_mm.is_none_or(|step| {
                            step.is_finite()
                                && step > guard
                                && step <= radius
                                && op.rest_threshold_mm.is_some()
                        }),
                        format!(
                            "rest_stepover_mm needs rest_threshold_mm and a positive spacing at most the tool radius {radius}"
                        ),
                    ),
                    (
                        rest_passes.is_none_or(|count| {
                            (1..=64).contains(&count) && rest_stepover_mm.is_some()
                        }),
                        "rest_passes needs rest_stepover_mm and must be within 1..64".into(),
                    ),
                ],
            )?;
            let lo = [spec.min_mm[0] - radius, spec.min_mm[1] - radius];
            let hi = [spec.max_mm[0] + radius, spec.max_mm[1] + radius];
            let (found, refined) = pencil::creases(
                &surface,
                lo,
                hi,
                spacing,
                inflated,
                min_angle_deg.to_radians(),
                op.path_error_mm,
                &mut slope_work,
                cancel,
            )?;
            pencil_refined = Some(refined);
            passes = found
                .into_iter()
                // Shorter than the tool radius: a corner point, not a crease.
                .filter(|c| {
                    c.windows(2)
                        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                        .sum::<f64>()
                        >= radius
                })
                .collect();
            // Cut in the order that travels least between chains.
            passes = pencil::order(passes);
            if let Some(step) = rest_stepover_mm {
                let count = rest_passes.unwrap_or(1);
                let points: u128 = passes.iter().map(|crease| crease.len() as u128).sum();
                crate::resources::check_memory(
                    (1 + 2 * count as u128) * points * 16,
                    "pencil crease and flank guides",
                )?;
                // Each crease after its flanks, and the flanks from the
                // farthest in: the crease pass, where the ball bears on two
                // faces at once, then has the least left to cut. Each side
                // is cut to and fro along an open crease.
                let mut ordered = Vec::new();
                for crease in passes {
                    let closed = crease.len() > 2 && crease.first() == crease.last();
                    for side in [1., -1.] {
                        let mut back = false;
                        for k in (1..=count).rev() {
                            let runs = pencil::flanks(&crease, side * k as f64 * step, cancel)?;
                            if back && !closed {
                                ordered.extend(runs.into_iter().rev().map(|mut run| {
                                    run.reverse();
                                    run
                                }));
                            } else {
                                ordered.extend(runs);
                            }
                            back = !back;
                        }
                    }
                    ordered.push(crease);
                }
                passes = ordered;
            }
        }
        let rest = match chosen_rest {
            Some(rest) => Some(rest),
            None => rest_map(&op, mesh, stock, radius, axial, guard, cancel)?,
        };
        let region_limits = op
            .limits
            .as_ref()
            .filter(|l| !l.is_empty())
            .map(|l| crate::limits::PreparedLimits::new(l, radius, op.tolerance_mm))
            .transpose()?;
        if let Some(by) = op.contain_by.filter(|b| *b != ContainBy::Cutter) {
            if !region_limits.as_ref().is_some_and(|l| l.has_containment()) {
                return Err(format!(
                    "contain_by {by:?} says what a containment holds in, but this operation has none: give limits with contain=, or leave contain_by out"
                ));
            }
            if by == ContainBy::Contact && !matches!(cutter.shape, CutterShape::Ball) {
                return Err("contain_by contact needs a ball end mill (its contact point is where it touches the part); use contain_by center".into());
            }
        }
        // #613: stretches where the cutter is proven above the original
        // stock top cut nothing. Only facets that can rise above it matter;
        // with none (the usual finish to size) the passes are unchanged.
        let air_top = spec.max_mm[2] + guard;
        // The tip stands at least the axial stock above the part (#618).
        let air_raise = axial - mesh.surface_error_mm;
        let omit_air = op.omit_empty_cuts != Some(false)
            && mesh.triangles.iter().any(|t| {
                t.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max) + air_raise > air_top
            });
        let limited = limits.is_some() || rest.is_some() || region_limits.is_some();
        let link_within = match op.link_within_mm {
            // To-and-fro rows are linked unless told otherwise (#39): a row
            // ends a stepover from where the next begins, and the cut along
            // the part between them takes the place of a retract, a rapid
            // and a new entry for every row (on the `parallel` workload 41
            // retracts to 6 and 335 s to 175 s, the same material removed
            // and left). Two stepovers reach the next row and no farther.
            None if op.pattern.is_raster() && !op.one_way && op.stepover_mm > 0. => {
                Some(default_link_mm(op.stepover_mm, radius))
            }
            None => None,
            // 0 turns it off: every pass entered and left on its own.
            Some(0.) => None,
            Some(within) => {
                if matches!(
                    op.pattern,
                    FinishPattern::Scallop
                        | FinishPattern::ScallopIntrinsic
                        | FinishPattern::Geodesic { .. }
                ) {
                    return Err(format!(
                        "link_within_mm does not apply to the {} pattern, which links its own passes",
                        op.pattern.name()
                    ));
                }
                if !(within.is_finite() && within > guard && within <= 4. * radius) {
                    return Err(format!(
                        "link_within_mm {within} must be positive and at most two cutter diameters ({})",
                        4. * radius
                    ));
                }
                Some(within)
            }
        };
        // Rows that may be cut either way are also cut in the order that
        // travels least; other patterns keep their order and direction.
        let link_reorder = op.pattern.is_raster() && !op.one_way;
        let mut linked_passes = None;
        let raster_passes = op.pattern.is_raster()
            && angle.is_none()
            && (limited || omit_air || link_within.is_some());
        if raster_passes {
            passes = (0..rows)
                .map(|row| {
                    let coordinate = raster_coordinates.get(row).copied().unwrap_or_else(|| {
                        raster_coordinate(spec, radius, cross, rows, pitch, row)
                    });
                    Self::raster_row(&op, spec, radius, axis, coordinate, row)
                })
                .collect();
        }
        let (mut empty_cut_mm, mut empty_cut_stretches) = (0., 0);
        if omit_air && !passes.is_empty() {
            let air = air_runs(passes, mesh, air_raise, air_top, radius, cancel)?;
            passes = air.passes;
            (empty_cut_mm, empty_cut_stretches) = (air.omitted_mm, air.stretches);
            if passes.is_empty() {
                return Err(format!(
                    "the {} pattern cuts nothing: every pass is above the stock top (stock_to_leave_mm {} over a part at the stock top); finish it with omit_empty_cuts=False, or leave less",
                    op.pattern.name(),
                    op.stock_to_leave_mm
                ));
            }
        }
        // The passes are settled (how many, where, from where to where) as
        // they are without `fit_arcs`; each is now chorded finer, before
        // links between them put chords in that are on no curve.
        let bounds = (!matches!(op.pattern, FinishPattern::Project { .. })).then(|| {
            (
                [spec.min_mm[0] - radius, spec.min_mm[1] - radius],
                [spec.max_mm[0] + radius, spec.max_mm[1] + radius],
            )
        });
        let mut finer_passes = if curves.is_empty() {
            vec![]
        } else {
            refine_passes(&passes, &curves, bounds)
        };
        let mut skipped = [Skipped::default(); 3];
        let mut boundary_passes = None;
        if let (Some(within), false, false) = (link_within, limited, passes.is_empty()) {
            let spacing = if op.stepover_mm > 0. {
                (op.stepover_mm / 2.).min(radius / 4.)
            } else {
                radius / 4.
            };
            let pieces: Vec<Piece> = if finer_passes.is_empty() {
                vec![]
            } else {
                passes
                    .iter()
                    .map(|p| (p.len(), p[0], p[p.len() - 1]))
                    .collect()
            };
            let (joined, links) =
                link_passes(passes, within, link_reorder, spacing, |_| Ok(true), cancel)?;
            passes = joined;
            linked_passes = Some(links);
            if !pieces.is_empty() {
                finer_passes = join_finer(&passes, &pieces, finer_passes);
            }
        }
        let rows = if limited {
            let spacing = if op.stepover_mm > 0. {
                (op.stepover_mm / 2.).min(radius / 4.)
            } else {
                radius / 4.
            };
            let sieve = Sieve {
                surface: &surface,
                flat: flat.as_ref(),
                rest: rest.as_ref().zip(op.rest_threshold_mm),
                slopes: limits,
                limits: region_limits.as_ref(),
                contain_by: op.contain_by.unwrap_or_default(),
                radius,
                corner: corner.unwrap_or(radius),
                inflated,
                spacing,
            };
            (passes, skipped) = sieve.sift(passes, true, ahead.workers, &mut slope_work, cancel)?;
            if let Some(within) = link_within {
                // A link may cross what the rest threshold left out (the
                // stock there is already down), not what the slope limits
                // or the machining limits did.
                let (joined, links) = link_passes(
                    passes,
                    within,
                    link_reorder,
                    spacing,
                    |p| {
                        let mut near = None;
                        let work = &mut slope_work;
                        let why = sieve.reason(p, true, &mut near, &flat_scratch, work, cancel)?;
                        Ok(!matches!(why, Some(SLOPE | LIMITS)))
                    },
                    cancel,
                )?;
                passes = joined;
                linked_passes = Some(links);
            }
            if op.slope_boundary_pass {
                let hi = limits.map_or(std::f64::consts::FRAC_PI_2, |(_, hi)| hi);
                // The curves where the contact slope is the limit, cut
                // after the pattern's passes; the rest threshold and the
                // machining limits apply to them as to any pass.
                let lo_xy = [spec.min_mm[0] - radius, spec.min_mm[1] - radius];
                let hi_xy = [spec.max_mm[0] + radius, spec.max_mm[1] + radius];
                let mut work = SurfaceWork::default();
                let curves = pencil::order(pencil::slope_curves(
                    &surface,
                    lo_xy,
                    hi_xy,
                    (radius / 4.).min((8. * radius * op.path_error_mm).sqrt()),
                    inflated,
                    hi,
                    op.path_error_mm,
                    &mut work,
                    cancel,
                )?);
                let (kept, left) =
                    sieve.sift(curves, false, ahead.workers, &mut slope_work, cancel)?;
                for (total, more) in skipped.iter_mut().zip(left) {
                    total.length_mm += more.length_mm;
                    total.stretches += more.stretches;
                }
                boundary_passes = Some(kept.len());
                passes.extend(kept);
            }
            if passes.is_empty() && rest.is_some() {
                return Err(
                    "rest finishing selected no resolvable strokes above the threshold; completion remains unproven"
                        .into(),
                );
            }
            passes.len()
        } else if matches!(
            op.pattern,
            FinishPattern::Pencil { .. }
                | FinishPattern::Scallop
                | FinishPattern::ScallopIntrinsic
                | FinishPattern::Geodesic { .. }
        ) {
            if passes.is_empty() {
                return Err(match op.pattern {
                    FinishPattern::Pencil { .. } => {
                        "pencil finishing found no concave crease for this tool".into()
                    }
                    _ => format!(
                        "scallop finishing found no pass: stepover_mm {} spans the whole region",
                        op.stepover_mm
                    ),
                });
            }
            passes.len()
        } else if raster_passes || !passes.is_empty() {
            // The pattern's own passes, after any stretches left out above.
            passes.len()
        } else {
            rows
        };
        if rows == 0 {
            return Err(format!(
                "the {} pattern has no pass over the stock",
                op.pattern.name()
            ));
        }
        let shift = if flat.is_some() {
            0.
        } else {
            axial - op.stock_to_leave_mm
        };
        // Every clearance and accuracy proof runs on the path before the
        // shift (`clear`, `path_excess`): the emitted path is that proven
        // path translated by `shift`. A centre moved by d is at most d nearer
        // the part, so lowered (less axial than radial stock) it still
        // keeps the axial stock from it.
        let protected = inflated - op.safety_margin_mm + guard;
        let low = spec.min_mm[axis] - inflated - op.entry_air_gap_mm - guard;
        let high = spec.max_mm[axis] + inflated + op.entry_air_gap_mm + guard;
        // Include all protected geometry in entry reach, not just stock bounds.
        if op.surface.triangles.iter().flatten().any(|p| {
            p[0] < spec.min_mm[0] - coordinate_guard
                || p[0] > spec.max_mm[0] + coordinate_guard
                || p[1] < spec.min_mm[1] - coordinate_guard
                || p[1] > spec.max_mm[1] + coordinate_guard
        }) || low.abs() > 1e6
            || high.abs() > 1e6
        {
            return Err("parallel target must lie within initial stock XY".into());
        }
        let report = ParallelReport {
            stock_top: None,
            strategy: op.pattern.name(),
            one_way: op.one_way,
            geometric_residual_status: ResidualStatus::Pending,
            triangles: mesh.triangles.len(),
            rows,
            row_pitch_mm: pitch,
            spiral_least_pitch_mm: spiral_least_pitch,
            morph_levels: morphed.map(|m| m.levels),
            morph_left_out_mm: morphed.filter(|m| m.left_out > 0).map(|m| m.left_out_mm),
            morph_left_out: morphed.filter(|m| m.left_out > 0).map(|m| m.left_out),
            pencil_points_added: pencil_refined.map(|r| r.added),
            pencil_unrefined_chords: pencil_refined.map(|r| r.unrefined),
            slope_boundary_passes: boundary_passes,
            linked_passes,
            radial_spokes_added: spokes.map(|s| s.added),
            radial_halvings: spokes.map(|s| s.halvings),
            scallop_height_mm: scallop.map(|(h, _)| h),
            scallop_stepover_mm: scallop.map(|(_, s)| s),
            pass_angle_deg: angle.map(f64::to_degrees),
            pass_direction,
            contain_by: op.contain_by.filter(|b| *b != ContainBy::Cutter),
            slope_aware_stepover: op.slope_aware_stepover,
            rows_completed: 0,
            cut_segments: 0,
            adaptive_splits: 0,
            compacted_vertices: 0,
            fitted_arcs: 0,
            fitted_helices: 0,
            reused_segments: 0,
            vertical_transitions: 0,
            transition_moves: 0,
            max_transition_height_mm: 0.,
            ramped_entries: 0,
            lead_in_ramps: 0,
            side_entries: 0,
            retaken_passes: 0,
            max_admitted_plunge_mm: 0.,
            path_error_mm: op.path_error_mm,
            safety_margin_mm: op.safety_margin_mm,
            stock_to_leave_mm: op.stock_to_leave_mm,
            axial_stock_to_leave_mm: op
                .axial_stock_to_leave_mm
                .filter(|a| *a != op.stock_to_leave_mm),
            surface_error_mm: mesh.surface_error_mm,
            max_certified_path_excess_mm: matches!(cutter.shape, CutterShape::Ball).then_some(0.),
            max_sampled_path_excess_mm: (!matches!(cutter.shape, CutterShape::Ball)).then_some(0.),
            flat_reference_scallop_mm: radius
                - (radius * radius - (pitch / 2.).powi(2)).max(0.).sqrt(),
            work: slope_work,
            clearance_proof: "continuous segment clearance against downward-extruded triangles and base with the declared cutter profile; shank/holder above initial stock",
            surface_completion: "not_certified; path excess is bounded, whole-target scallop/unreachable regions require independent stock checks",
            geodesic: geodesic_report,
            skipped_by_rest: skipped[0],
            skipped_by_slope: skipped[1],
            skipped_by_limits: skipped[2],
            empty_cut_mm,
            empty_cut_stretches,
        };
        let heights = crate::heights::Heights::resolve(
            op.clearance_z_mm,
            op.retract_z_mm,
            op.feed_z_mm,
            spec.max_mm[2],
            16. * op.tolerance_mm,
        )?;
        let tip_offset = if flat.is_some() { 0. } else { radius };
        let part = crate::flat::Index::new(mesh, op.floor_z_mm, radius, cancel)?;
        let part_scratch = std::cell::RefCell::new((vec![0u32; part.len()], 0u32));
        Ok(Self {
            part,
            part_scratch,
            flat,
            flat_scratch,
            tip_offset,
            heights,
            initial,
            position: initial,
            radius,
            inflated,
            protected,
            shift,
            axis,
            low,
            high,
            row: 0,
            start: initial,
            end: initial,
            air_start: initial,
            air_end: initial,
            vertices: vec![],
            cut: CutState::at(initial, 0),
            ahead,
            raster_coordinates,
            passes,
            finer_passes,
            pass_fine: false,
            planned: None,
            ramp: Default::default(),
            entry_target: 0.,
            limits: op
                .limits
                .as_ref()
                .filter(|l| !l.is_empty())
                .map(|l| crate::limits::PreparedLimits::new(l, radius, op.tolerance_mm))
                .transpose()?,
            lift_split: None,
            phase: Phase::Lift,
            next_id: first_id,
            expected_generation: None,
            drained: false,
            op,
            spec: spec.clone(),
            surface,
            report,
            stock_ceiling: None,
            move_depth: None,
        })
    }
    pub fn report(&self) -> &ParallelReport {
        &self.report
    }
    /// Planning progress (#198): finishing passes (raster rows, or the
    /// pattern's passes) done of those planned.
    pub fn progress(&self) -> crate::progress::Planned {
        crate::progress::Planned::Passes {
            done: self.report.rows_completed,
            total: self.report.rows,
        }
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        vec![
            Event::WorkOffset {
                number: self.op.work_offset,
            },
            Event::ToolChange {
                tool: self.op.tool.clone(),
                number: self.op.tool_number,
                length_register: self.op.length_register,
                position_after_mm: self.initial,
            },
            Event::Spindle {
                rpm: self.op.spindle_rpm,
                direction: SpindleDirection::Cw,
            },
            Event::Coolant {
                mode: self.op.coolant,
            },
        ]
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        vec![
            Event::Coolant { mode: Coolant::Off },
            Event::Spindle {
                rpm: 0.,
                direction: SpindleDirection::Cw,
            },
        ]
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("parallel report cancelled".into());
        }
        if !self.drained {
            return Err("drain committed parallel motions before final report".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Unknown;
        Ok(())
    }
    /// XY passes of a non-raster pattern, clipped to the stock grown by the
    /// cutter radius (beyond it the cutter cannot touch stock). `refine`: also
    /// the curves they were clipped from, in finer chords.
    fn passes(
        op: &ParallelOperation,
        mesh: &SurfaceMesh,
        surface: &PreparedSurface,
        spec: &StockSpec,
        radius: f64,
        refine: bool,
        cancel: &impl CancelSignal,
    ) -> Result<PatternPasses, String> {
        let lo = [spec.min_mm[0] - radius, spec.min_mm[1] - radius];
        let hi = [spec.max_mm[0] + radius, spec.max_mm[1] + radius];
        let sagitta = op.path_error_mm;
        let finer = refine.then_some(sagitta * FINE_CHORD);
        let guard = 16. * op.tolerance_mm;
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite() && x.abs() <= 1e6);
        let radii = |center: [f64; 2], inner: f64, outer: Option<f64>| {
            let outer = outer.unwrap_or_else(|| patterns::reach(center, lo, hi));
            crate::heights::require(
                op.pattern.name(),
                [
                    (finite(&center), "center_mm must be finite".into()),
                    (
                        inner.is_finite() && inner >= 0.,
                        format!("inner_radius_mm {inner} must be 0 or more"),
                    ),
                    (
                        outer.is_finite() && outer <= 1e6 && outer > inner + guard,
                        format!(
                            "outer_radius_mm {outer} must be finite and greater than inner_radius_mm {inner}"
                        ),
                    ),
                ],
            )?;
            Ok::<_, String>(outer)
        };
        let mut spoke_pitch = 0.;
        let mut spokes = None;
        let mut spiral_least_pitch = None;
        let mut morphed = None;
        let mut curves: Vec<Refined> = vec![];
        let passes = match &op.pattern {
            // Pencil passes need the prepared surface: found in prepare.
            FinishPattern::Raster
            | FinishPattern::Pencil { .. }
            | FinishPattern::Scallop
            | FinishPattern::ScallopIntrinsic
            | FinishPattern::Geodesic { .. } => vec![],
            &FinishPattern::Spiral {
                center_mm,
                inner_radius_mm,
                outer_radius_mm,
                outward,
                clockwise,
            } => {
                let outer = radii(center_mm, inner_radius_mm, outer_radius_mm)?;
                let (points, fine) = if op.slope_aware_stepover {
                    // Turns no farther apart than the stepover along the
                    // surface (#40).
                    let (chorded, least) = patterns::spiral_sloped(
                        center_mm,
                        inner_radius_mm,
                        outer,
                        op.stepover_mm,
                        outward,
                        clockwise,
                        sagitta,
                        finer,
                        &mesh.triangles,
                        radius,
                        guard,
                        cancel,
                    )?;
                    spiral_least_pitch = Some(least);
                    chorded
                } else {
                    patterns::spiral(
                        center_mm,
                        inner_radius_mm,
                        outer,
                        op.stepover_mm,
                        outward,
                        clockwise,
                        sagitta,
                        finer,
                    )?
                };
                let passes = patterns::clip(&points, lo, hi);
                curves.extend(fine.map(|fine| (points, fine)));
                passes
            }
            &FinishPattern::Radial {
                center_mm,
                angular_step_deg,
                inner_radius_mm,
                outer_radius_mm,
                start_angle_deg,
                alternate,
                max_stepover_mm,
            } => {
                let outer = radii(center_mm, inner_radius_mm, outer_radius_mm)?;
                crate::heights::require(
                    "radial",
                    [
                        (
                            angular_step_deg > 0. && angular_step_deg <= 180.,
                            format!("angular_step_deg {angular_step_deg} must be within (0, 180]"),
                        ),
                        (
                            start_angle_deg.is_finite(),
                            "start_angle_deg must be finite".into(),
                        ),
                    ],
                )?;
                let count = (360. / angular_step_deg).ceil();
                crate::resources::check_memory(count as u128 * 64, "radial spokes")?;
                match max_stepover_mm {
                    None => {
                        // Widest spacing, at the outer end of the spokes.
                        spoke_pitch = outer * (360. / count).to_radians();
                        patterns::radial(
                            center_mm,
                            inner_radius_mm,
                            outer,
                            angular_step_deg.to_radians(),
                            start_angle_deg.to_radians(),
                            alternate,
                        )
                    }
                    Some(most) => {
                        crate::heights::require(
                            "radial",
                            [(
                                most.is_finite() && most > guard && most <= 1e6,
                                format!("max_stepover_mm {most} must be finite and positive"),
                            )],
                        )?;
                        // The spokes are no farther apart than this along
                        // the surface, anywhere (`radial_bounded`, #41).
                        spoke_pitch = most;
                        let (found, made) = patterns::radial_bounded(
                            center_mm,
                            inner_radius_mm,
                            outer,
                            angular_step_deg.to_radians(),
                            start_angle_deg.to_radians(),
                            alternate,
                            most,
                            &mesh.triangles,
                            radius,
                            cancel,
                        )?;
                        spokes = Some(made);
                        found
                    }
                }
                .iter()
                .flat_map(|spoke| patterns::clip(spoke, lo, hi))
                .collect()
            }
            FinishPattern::Morph {
                from,
                to,
                skip_crowded_passes,
                start_side,
                end_side,
            } => {
                let flatten = |path, index| {
                    patterns::flatten(path, index, sagitta, finer, guard)
                        .map_err(|e| format!("invalid morph parameters: {e}"))
                };
                let ((a, fine_a), (b, fine_b)) = (flatten(from, 0)?, flatten(to, 1)?);
                let spacing = (op.stepover_mm / 2.).min(radius / 4.).max(16. * guard);
                // Slope-aware: the stepover is measured along the part,
                // through the points the ball touches (#43).
                let reach = radius + op.stock_to_leave_mm;
                let mut work = SurfaceWork::default();
                let mut touch = |p: [f64; 2]| {
                    surface.contact(p, reach, &mut work, cancel).map(|contact| {
                        (
                            [p[0], p[1], contact.center_z],
                            contact.contact_normal(p, reach),
                        )
                    })
                };
                let sides = match (start_side, end_side) {
                    (None, None) => None,
                    (Some(first), Some(second)) => Some((flatten(first, 2)?, flatten(second, 3)?)),
                    _ => {
                        return Err("invalid morph parameters: give both start_side_path and end_side_path, or neither".into());
                    }
                };
                let fine_sides = match &sides {
                    Some(((_, Some(c)), (_, Some(d)))) => {
                        Some((c.points.as_slice(), d.points.as_slice()))
                    }
                    _ => None,
                };
                let fine_paths = match (&fine_a, &fine_b) {
                    (Some(a), Some(b)) => {
                        Some((a.points.as_slice(), b.points.as_slice(), fine_sides))
                    }
                    _ => None,
                };
                let (found, fine, made) = patterns::morph(
                    &a,
                    &b,
                    op.stepover_mm,
                    spacing,
                    sides
                        .as_ref()
                        .map(|((c, _), (d, _))| (c.as_slice(), d.as_slice())),
                    fine_paths,
                    op.slope_aware_stepover.then_some(&mut touch),
                    reach,
                    *skip_crowded_passes,
                    guard,
                    cancel,
                )?;
                morphed = Some(made);
                let passes = found
                    .iter()
                    .flat_map(|pass| patterns::clip(pass, lo, hi))
                    .collect();
                if !fine.is_empty() {
                    // A pass and its finer one are blended point for point.
                    curves.extend(found.into_iter().zip(fine).map(|(pass, points)| {
                        let at = (0..points.len()).map(|k| k as f64).collect();
                        (pass, patterns::Finer { points, at })
                    }));
                }
                passes
            }
            FinishPattern::Project { paths } => {
                if paths.is_empty() {
                    return Err("invalid project parameters: needs at least one path".into());
                }
                let mut passes = Vec::with_capacity(paths.len());
                for (i, path) in paths.iter().enumerate() {
                    let (points, fine) = patterns::flatten(path, i, sagitta, finer, guard)
                        .map_err(|e| format!("invalid project parameters: {e}"))?;
                    // As the other patterns' passes, which are kept to a
                    // cutter radius outside the stock: beyond that the
                    // cutter meets no stock. A contact line along a sloped
                    // face that runs to the stock's edge lies just outside
                    // it (#595).
                    if let Some(p) = points
                        .iter()
                        .find(|p| (0..2).any(|k| p[k] < lo[k] - guard || p[k] > hi[k] + guard))
                    {
                        return Err(format!(
                            "invalid project parameters: path {i} point {p:?} is more than the cutter's radius ({radius} mm) outside the stock XY (from {:?} to {:?}), where the cutter meets no stock; end the path within a radius of the stock, or declare the stock that is there",
                            [spec.min_mm[0], spec.min_mm[1]],
                            [spec.max_mm[0], spec.max_mm[1]],
                        ));
                    }
                    curves.extend(fine.map(|fine| (points.clone(), fine)));
                    passes.push(points);
                }
                passes
            }
        };
        Ok((
            passes,
            spoke_pitch,
            spokes,
            spiral_least_pitch,
            morphed,
            curves,
        ))
    }
    /// XY extent of raster row `row` (as setup_row), for slope-limited passes.
    fn raster_row(
        op: &ParallelOperation,
        spec: &StockSpec,
        radius: f64,
        axis: usize,
        c: f64,
        row: usize,
    ) -> Vec<[f64; 2]> {
        let cross = 1 - axis;
        let reverse = op.row_reversed(row);
        let outside = (spec.min_mm[cross] - c).max(c - spec.max_mm[cross]).max(0.);
        let extension = (radius * radius - outside * outside).max(0.).sqrt();
        let (lo, hi) = (spec.min_mm[axis] - extension, spec.max_mm[axis] + extension);
        let point = |along: f64| {
            let mut p = [0.; 2];
            p[axis] = along;
            p[cross] = c;
            p
        };
        if reverse {
            vec![point(hi), point(lo)]
        } else {
            vec![point(lo), point(hi)]
        }
    }
    fn course(&self) -> Course<'_> {
        Course {
            rules: self.rules(),
            passes: &self.passes,
            finer: &self.finer_passes,
            coordinates: &self.raster_coordinates,
            rows: self.report.rows,
            pitch: self.report.row_pitch_mm,
            low: self.low,
            high: self.high,
        }
    }
    /// `work` done with what was worked out ahead, on the plan as it stands.
    fn with_ahead<T>(&mut self, work: impl FnOnce(&mut Ahead, &Self) -> T) -> T {
        let mut ahead = std::mem::replace(&mut self.ahead, Ahead::with(1));
        let done = work(&mut ahead, self);
        self.ahead = ahead;
        done
    }
    /// The current pass lifted onto the part, or taken from those lifted
    /// before their turn.
    fn setup_row(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let lifted = self.with_ahead(|ahead, plan| {
            ahead.pass(&plan.course(), plan.row, &plan.flat_scratch, cancel)
        })?;
        self.install(lifted);
        Ok(())
    }
    /// The current pass lifted as it now is.
    fn setup_pass(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let lifted = self.with_ahead(|ahead, plan| {
            ahead.lift(&plan.course(), plan.row, &plan.flat_scratch, cancel)
        })?;
        self.install(lifted);
        Ok(())
    }
    fn install(&mut self, pass: Lifted) {
        self.air_start = pass.air_start;
        self.air_end = pass.air_end;
        self.start = pass.vertices[0];
        self.end = pass.vertices[pass.vertices.len() - 1];
        self.vertices = pass.vertices;
        self.pass_fine = pass.fine;
        self.planned = pass.planned;
        self.report.work += pass.work;
    }
    /// After `plan_entry` refused the pass as it is given: the same pass
    /// taken from another end, where its entry can be planned. True when
    /// one was found (the pass is then set up and its entry planned).
    ///
    /// A pass that climbs from where it starts cannot be ramped onto from
    /// there under stock: the ramp comes down along the path while the path
    /// goes up. The lowest ring of a hollow, and a fill pass from a
    /// hollow's bottom out to its rim, were refused for that, though they
    /// can be entered where they are highest or from their other end.
    ///
    /// - A ring (a closed pass of Scallop or Geodesic, whose start is the
    ///   planner's choice) is started at its highest point instead, then at
    ///   each quarter of the way round from there. Its direction is kept.
    /// - An open pass of Scallop or Geodesic is taken from its other end.
    ///   For Scallop that cuts this one pass against its cutting sense: a
    ///   choice of cut, made where the other course was to refuse the job
    ///   (a fill pass along a ridge, which has uncut surface on neither
    ///   side, has no sense to lose).
    ///
    /// Both are counted (`retaken_passes`). Passes whose start or direction
    /// the caller gave (a projected path, a spiral, a spoke, a morphed
    /// pass, a pencil trace) are left as they are.
    fn retake_pass(
        &mut self,
        stock: &Stock,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let free = matches!(
            self.op.pattern,
            FinishPattern::Scallop
                | FinishPattern::ScallopIntrinsic
                | FinishPattern::Geodesic { .. }
        );
        if !free || self.passes.is_empty() {
            return Ok(false);
        }
        let given = self.passes[self.row].clone();
        let closed = given.len() > 3 && given.first() == given.last();
        let mut candidates: Vec<Vec<[f64; 2]>> = vec![];
        if closed {
            let n = given.len() - 1;
            let highest = (0..n)
                .max_by(|&i, &j| self.vertices[i][2].total_cmp(&self.vertices[j][2]))
                .unwrap_or(0);
            for quarter in 0..4 {
                let first = (highest + quarter * n / 4) % n;
                if first == 0 {
                    continue;
                }
                let mut turned = given[..n].to_vec();
                turned.rotate_left(first);
                turned.push(turned[0]);
                candidates.push(turned);
            }
        } else {
            candidates.push(given.iter().rev().copied().collect());
        }
        for candidate in candidates {
            self.passes[self.row] = candidate;
            self.setup_pass(cancel)?;
            if self.plan_entry(stock, work, cancel).is_ok() {
                self.report.retaken_passes += 1;
                return Ok(true);
            }
        }
        self.passes[self.row] = given;
        self.setup_pass(cancel)?;
        Ok(false)
    }
    /// The rules every move follows, and this thread's view of them.
    fn rules(&self) -> Rules<'_> {
        Rules {
            op: &self.op,
            spec: &self.spec,
            surface: &self.surface,
            flat: self.flat.as_ref(),
            tip_offset: self.tip_offset,
            radius: self.radius,
            inflated: self.inflated,
            protected: self.protected,
            shift: self.shift,
            axis: self.axis,
            deep: self.move_depth.is_some(),
        }
    }
    fn cutter(&self) -> Cutter<'_> {
        Cutter {
            rules: self.rules(),
            vertices: &self.vertices,
            fine: self.pass_fine,
            scratch: &self.flat_scratch,
        }
    }
    fn contact_z(
        &self,
        xy: [f64; 2],
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        self.cutter().contact_z(xy, work, cancel)
    }
    fn clear(
        &self,
        a: Vec3,
        b: Vec3,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        self.cutter().clear(a, b, work, cancel)
    }
    /// How the pass is entered, decided before the cutter travels to it.
    /// A straight plunge where the live stock under the cutter's lower face
    /// (each cell at its highest point and its point nearest the axis)
    /// stands no more than a tolerance above it at the air entry. Otherwise
    /// the pass first looks back along its own first segment, up to four cutter
    /// radii, for a point the plunge reaches with no more than that, which
    /// the machining limits allow and from which a horizontal lead at the
    /// entry height to the pass is proven clear of the part: the cutter then
    /// plunges there, in air, and leads in (`side_entries`). Failing that,
    /// the declared `RampEntry` ramps down the pass's own path (a raster
    /// row's line, or a pattern pass's polyline, as far as a ramp from the
    /// feed height would reach), from the stock's top over that path, never
    /// below the part's contact along it (z = max(planar ramp, contact)),
    /// every move proven clear of the part (`ramped_entries`). Where the
    /// pass is too short for that ramp (it would have to reverse on a span
    /// shorter than `min_length_mm`, #586) or the stock over it stands above
    /// the feed height, the ramp runs along the pass's lead-in line instead
    /// (`lead_in_ramp`, `lead_in_ramps`), with the same proofs. No entry
    /// declared, a one-way pass (a zigzag would cut back along the row), and
    /// a ramp that fits neither way or is not clear are refused, naming the
    /// operation's pattern and the pass: the cutter is never plunged into
    /// stock. Sets `air_start`, `entry_target` and `ramp`.
    fn plan_entry(
        &mut self,
        stock: &Stock,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        self.ramp.clear();
        let e = self.air_start;
        let entry = e[2] - self.tip_offset;
        self.entry_target = entry;
        let a = [e[0], e[1]];
        let (excess, admitted) = self.entry_excess(stock, a, entry);
        if excess <= self.op.tolerance_mm {
            self.report.max_admitted_plunge_mm = self.report.max_admitted_plunge_mm.max(admitted);
            return Ok(());
        }
        // The path a lead or ramp follows: a raster row's line (air entry to
        // air end), or a pattern pass's own polyline.
        let line: Vec<[f64; 2]> = if self.passes.is_empty() {
            vec![a, [self.air_end[0], self.air_end[1]]]
        } else {
            self.vertices.iter().map(|v| [v[0], v[1]]).collect()
        };
        if let Some((c, admitted)) = self.side_entry(stock, &line, entry, work, cancel)? {
            self.air_start = [c[0], c[1], e[2]];
            self.report.max_admitted_plunge_mm = self.report.max_admitted_plunge_mm.max(admitted);
            self.report.side_entries += 1;
            return Ok(());
        }
        let reach = self
            .op
            .entry
            .as_ref()
            .and_then(|e| e.ramp())
            .map_or(0., |r| {
                (self.heights.feed - entry).max(0.) / r.angle_rad.tan()
            });
        // The path, up to the length a ramp from the feed height would need.
        let mut segments = vec![];
        let mut length = 0.;
        for w in line.windows(2) {
            let (p, q) = (w[0], w[1]);
            let d = (q[0] - p[0]).hypot(q[1] - p[1]);
            if d <= 0. {
                continue;
            }
            let f = if length + d > reach {
                ((reach - length) / d).max(0.)
            } else {
                1.
            };
            let q = [p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])];
            segments.push((p, q));
            length += f * d;
            if f < 1. {
                break;
            }
        }
        let chain: Vec<_> = segments
            .iter()
            .map(|&(p, q)| crate::pocket::Stroke::line(p, q))
            .collect();
        // The stock's top over the ramp's own footprint: the stretch of the
        // path a ramp from that height needs (the whole path when it must
        // reverse), raised until it no longer grows.
        let over = |span: f64| -> Result<f64, String> {
            let mut top = f64::MIN;
            let mut walked = 0.;
            for &(p, q) in &segments {
                let d = (q[0] - p[0]).hypot(q[1] - p[1]);
                let f = if walked + d > span {
                    ((span - walked) / d).clamp(0., 1.)
                } else {
                    1.
                };
                let q = [p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])];
                top = top.max(crate::flat::segment_stock_top(
                    stock,
                    p,
                    q,
                    self.radius,
                    cancel,
                )?);
                walked += f * d;
                if f < 1. {
                    break;
                }
            }
            Ok(top)
        };
        let mut top = entry + excess;
        if let Some(ramp) = self.op.entry.as_ref().and_then(|e| e.ramp())
            && !segments.is_empty()
        {
            let tan = ramp.angle_rad.tan();
            let mut settled = false;
            for _ in 0..32 {
                let span = ((top - entry) / tan).min(length);
                let next = over(span)?.max(entry + excess);
                if next <= top {
                    settled = true;
                    break;
                }
                top = next;
            }
            if !settled {
                top = top.max(over(length)?);
            }
        }
        let b = line.last().copied().unwrap_or(a);
        let which = format!(
            "{} finishing {}: the pass entered at X{:.3} Y{:.3} Z{entry:.3} (its path runs towards X{:.3} Y{:.3}) has live stock {excess:.3} mm above the cutter there and up to Z{top:.3} along the path",
            self.op.pattern.name(),
            self.op.id,
            a[0],
            a[1],
            b[0],
            b[1]
        );
        let Some(ramp) = self.op.entry.as_ref().and_then(|e| e.ramp()) else {
            return Err(format!(
                "{which}, and the operation declares no entry: the cutter is not plunged into stock. Declare entry=RampEntry(angle_deg, ...) for the tool, rough or rest-rough this area first, or use finer stock cells"
            ));
        };
        if self.op.one_way {
            return Err(format!(
                "{which}: a one-way pass cannot ramp in (a zigzag would cut back along the row). Rough or rest-rough this area first, or cut the rows zigzag"
            ));
        }
        // The ramp down the pass's own path, where it fits.
        let along = if length <= 16. * self.op.tolerance_mm {
            Err(format!(
                "{which}: the path is shorter than 16 tolerances, too short to ramp on"
            ))
        } else if top > self.heights.feed {
            Err(format!(
                "{which}, above the feed height Z{:.3}: raise feed_z_mm/retract_z_mm or rough this area first",
                self.heights.feed
            ))
        } else {
            ramp.zigzag(&chain, top, entry)
                .map_err(|why| format!("{which}: {why}"))
        };
        let (curves, top) = match along {
            Ok(curves) => (curves, top),
            // A pass too short to ramp on, or to reverse a ramp on (#586):
            // entered along its lead-in line instead, where that fits.
            Err(refusal) => match self.lead_in_ramp(stock, &line, entry, excess, ramp, cancel)? {
                Some(found) => {
                    self.report.lead_in_ramps += 1;
                    found
                }
                None => {
                    return Err(format!(
                        "{refusal}; nor does a ramp along its lead-in line (back along its first segment, at most {:.3} mm, or straight away from the stock) fit within the feed height, the machining limits and the declared angle and min_length_mm. Use a steeper declared angle, a longer pass, or rough this area first",
                        self.lead_in_reach()
                    ));
                }
            },
        };
        match self.follow_ramp(&curves, a, top, stock, work, cancel)? {
            Ok(points) => {
                self.entry_target = top;
                self.ramp = points.into();
                self.report.ramped_entries += 1;
                Ok(())
            }
            Err(at) => Err(format!(
                "{which}: the declared ramp down the pass's path is not clear of the part (a move reaches X{:.3} Y{:.3} Z{:.3}). Rough or rest-rough this area first",
                at[0], at[1], at[2]
            )),
        }
    }
    /// The longest lead-in a ramp may run along: as far back as a side
    /// entry looks (four cutter radii). A declared reversal span longer
    /// than that does not lengthen it: such a ramp fits the line only as
    /// one leg, and is refused otherwise.
    fn lead_in_reach(&self) -> f64 {
        4. * self.radius
    }
    /// A ramp onto a pass too short to ramp on (#586), along its lead-in
    /// line: the line back along the pass's first segment from its entry
    /// (the line a side entry leads in along), or straight away from the
    /// stock's box where the entry is beside it. As for Waterline's runs too
    /// short to reverse a ramp on (#392), the ramp follows a longer path
    /// that leads into the cut instead of refusing the operation: FreeCAD's
    /// ramp entry dressup descends along "the path that comes after the
    /// plunge" and turns back where it ends; here that path is the lead-in
    /// line followed by the pass. The ramp zigzags on the line, every leg
    /// within the declared angle and, where it turns back, at least
    /// `min_length_mm` long (a one-leg ramp where the line is long enough),
    /// and ends at the pass's entry at its height. Its top is the stock's
    /// top over the line (the cutter's footprint), at or below the feed
    /// height; the plunge to it and every leg are within the machining
    /// limits; the legs are then followed above the part and proven clear
    /// like any ramp (`follow_ramp`, by the caller). None where no
    /// direction fits.
    fn lead_in_ramp(
        &self,
        stock: &Stock,
        line: &[[f64; 2]],
        entry: f64,
        excess: f64,
        ramp: &crate::entry::RampEntry,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Vec<Curve>, f64)>, String> {
        let a = line[0];
        let Some(&b) = line.iter().find(|q| **q != a) else {
            return Ok(None);
        };
        let d = metallic::hypot(b[0] - a[0], b[1] - a[1]);
        let mut directions = vec![[(a[0] - b[0]) / d, (a[1] - b[1]) / d]];
        let near = [
            a[0].clamp(self.spec.min_mm[0], self.spec.max_mm[0]),
            a[1].clamp(self.spec.min_mm[1], self.spec.max_mm[1]),
        ];
        let out = metallic::hypot(a[0] - near[0], a[1] - near[1]);
        if out > 0. {
            directions.push([(a[0] - near[0]) / out, (a[1] - near[1]) / out]);
        }
        let tan = ramp.angle_rad.tan();
        let reach = self.lead_in_reach();
        'direction: for back in directions {
            // The line's length and the stock's top over it, raised until
            // it no longer grows: a one-leg ramp where the angle needs no
            // more than the reach, else a zigzag over the whole reach.
            let mut top = entry + excess;
            let mut span = 0.;
            let mut settled = false;
            for _ in 0..32 {
                span = ((top - entry) / tan).min(reach);
                let end = [a[0] + span * back[0], a[1] + span * back[1]];
                let next = crate::flat::segment_stock_top(stock, a, end, self.radius, cancel)?
                    .max(entry + excess);
                if next <= top {
                    settled = true;
                    break;
                }
                top = next;
            }
            if !settled || top > self.heights.feed || span <= 16. * self.op.tolerance_mm {
                continue;
            }
            let end = [a[0] + span * back[0], a[1] + span * back[1]];
            let chain = [crate::pocket::Stroke::line(a, end)];
            let Ok(curves) = ramp.zigzag(&chain, top, entry) else {
                continue;
            };
            if let Some(l) = &self.limits {
                // The plunge at the entry to the ramp's top, the move along
                // the line to where the ramp starts, and its legs.
                let first = curves.first().map_or([a[0], a[1], top], |c| c.start());
                let plunge = Curve::Line {
                    start: [a[0], a[1], self.heights.feed.max(top)],
                    end: [a[0], a[1], top],
                };
                let over = Curve::Line {
                    start: [a[0], a[1], top],
                    end: [first[0], first[1], top],
                };
                if !l.allows_curve(&plunge, true)? || !l.allows_curve(&over, true)? {
                    continue;
                }
                for c in &curves {
                    if !l.allows_curve(c, true)? {
                        continue 'direction;
                    }
                }
            }
            return Ok(Some((curves, top)));
        }
        Ok(None)
    }
    /// A ramp's planar legs followed by the cutter: sampled finely enough to
    /// follow the part, each point kept at or above the part's contact; a
    /// move that is not proven clear (the part bulges between samples, e.g.
    /// over a convex edge) is halved, the midpoint lifted onto the contact,
    /// down to a depth. The tip points, or where a move stays unclear.
    fn follow_ramp(
        &self,
        curves: &[Curve],
        a: [f64; 2],
        top: f64,
        stock: &Stock,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Vec<Vec3>, Vec3>, String> {
        let [wx, wy] = stock.cell_widths_mm();
        let step = (0.5 * wx.min(wy))
            .min(self.radius / 4.)
            .max(16. * self.op.tolerance_mm);
        let first = curves.first().map_or(a, |c| {
            let q = c.start();
            [q[0], q[1]]
        });
        // (tip point, its planar ramp height).
        let mut samples: Vec<(Vec3, f64)> = vec![([first[0], first[1], top], top)];
        for c in curves {
            let (p, q) = (c.start(), c.end());
            let run = (q[0] - p[0]).hypot(q[1] - p[1]);
            let n = (run / step).ceil().max(1.);
            if n > 1e5 || samples.len() > 1_000_000 {
                return Err(format!(
                    "{} finishing {}: the ramp into the pass at X{:.3} Y{:.3} needs too many moves to follow the part; use a steeper declared angle or rough this area first",
                    self.op.pattern.name(),
                    self.op.id,
                    a[0],
                    a[1]
                ));
            }
            for k in 1..=n as usize {
                if k % 256 == 0 && cancel.is_cancelled() {
                    return Err("parallel planning cancelled".into());
                }
                let f = k as f64 / n;
                let xy = [p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])];
                let planar = p[2] + f * (q[2] - p[2]);
                let contact = self.contact_z(xy, work, cancel)? - self.tip_offset;
                samples.push(([xy[0], xy[1], planar.max(contact)], planar));
            }
        }
        let mut points = Vec::with_capacity(samples.len());
        let mut previous = ([a[0], a[1], top], top);
        for next in samples {
            // Stack of pending moves from `previous`, each with its depth.
            let mut pending = vec![(next, 0u32)];
            while let Some((end, depth)) = pending.pop() {
                let from = [
                    previous.0[0],
                    previous.0[1],
                    previous.0[2] + self.tip_offset,
                ];
                let to = [end.0[0], end.0[1], end.0[2] + self.tip_offset];
                if self.clear(from, to, work, cancel)? {
                    points.push(end.0);
                    previous = end;
                    continue;
                }
                let run = (end.0[0] - previous.0[0]).hypot(end.0[1] - previous.0[1]);
                if depth >= 24 || run <= 16. * self.op.tolerance_mm || points.len() > 1_000_000 {
                    return Ok(Err(end.0));
                }
                let xy = [
                    0.5 * (previous.0[0] + end.0[0]),
                    0.5 * (previous.0[1] + end.0[1]),
                ];
                let planar = 0.5 * (previous.1 + end.1);
                let contact = self.contact_z(xy, work, cancel)? - self.tip_offset;
                let mid = ([xy[0], xy[1], planar.max(contact)], planar);
                pending.push((end, depth + 1));
                pending.push((mid, depth + 1));
            }
        }
        Ok(Ok(points))
    }
    /// `plunge_excess` at `xy` for a plunge to `tip`; a cell counts as at size
    /// where its upper bound is no higher than the part's highest point
    /// within the cell (its circumscribed disk) plus the stock to leave and
    /// a tolerance.
    fn entry_excess(&self, stock: &Stock, xy: [f64; 2], tip: f64) -> (f64, f64) {
        let [wx, wy] = stock.cell_widths_mm();
        let half = 0.5 * wx.hypot(wy);
        let mut scratch = self.part_scratch.borrow_mut();
        let (seen, stamp) = &mut *scratch;
        plunge_excess(
            stock,
            xy,
            tip,
            self.radius,
            self.tip_offset,
            |_, c, upper| {
                let top = self.part.max_height(c, c, half, seen, stamp);
                upper
                    <= top
                        + self
                            .op
                            .stock_to_leave_mm
                            .min(self.op.axial_stock_to_leave_mm.unwrap_or(f64::INFINITY))
                        + self.op.tolerance_mm
            },
        )
    }
    /// A point back along the pass's first segment (away from its direction
    /// of travel), or straight away from the stock's box when the entry lies
    /// beside it, up to four cutter radii from the air entry, where a plunge to
    /// the entry height has at most a tolerance of live stock above the
    /// cutter's face, the machining limits allow the plunge and the lead,
    /// and the horizontal lead at the entry height to the air entry is
    /// proven clear of the part. None when no such point exists.
    fn side_entry(
        &self,
        stock: &Stock,
        line: &[[f64; 2]],
        entry: f64,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Option<([f64; 2], f64)>, String> {
        let a = line[0];
        let Some(&b) = line.iter().find(|q| **q != a) else {
            return Ok(None);
        };
        let d = metallic::hypot(b[0] - a[0], b[1] - a[1]);
        let mut directions = vec![[(a[0] - b[0]) / d, (a[1] - b[1]) / d]];
        // Beside the stock's box: also straight away from it.
        let near = [
            a[0].clamp(self.spec.min_mm[0], self.spec.max_mm[0]),
            a[1].clamp(self.spec.min_mm[1], self.spec.max_mm[1]),
        ];
        let out = metallic::hypot(a[0] - near[0], a[1] - near[1]);
        if out > 0. {
            directions.push([(a[0] - near[0]) / out, (a[1] - near[1]) / out]);
        }
        let [wx, wy] = stock.cell_widths_mm();
        let step = (0.5 * wx.min(wy))
            .min(self.radius / 4.)
            .max(16. * self.op.tolerance_mm);
        let limit = 4. * self.radius;
        let n = (limit / step).ceil().min(4096.) as usize;
        let reference = self.air_start[2];
        for back in directions {
            for k in 1..=n {
                if cancel.is_cancelled() {
                    return Err("parallel planning cancelled".into());
                }
                let t = (k as f64 * step).min(limit);
                let c = [a[0] + t * back[0], a[1] + t * back[1]];
                let (excess, admitted) = self.entry_excess(stock, c, entry);
                if excess > self.op.tolerance_mm {
                    continue;
                }
                if let Some(l) = &self.limits {
                    let plunge = Curve::Line {
                        start: [c[0], c[1], self.heights.feed.max(entry)],
                        end: [c[0], c[1], entry],
                    };
                    let lead = Curve::Line {
                        start: [c[0], c[1], entry],
                        end: [a[0], a[1], entry],
                    };
                    if !l.allows_curve(&plunge, true)? || !l.allows_curve(&lead, true)? {
                        continue;
                    }
                }
                if self.clear(
                    [c[0], c[1], reference],
                    [a[0], a[1], reference],
                    work,
                    cancel,
                )? {
                    return Ok(Some((c, admitted)));
                }
            }
        }
        Ok(None)
    }
    fn emit(&mut self, end: Vec3, kind: MoveKind) -> Result<Option<Motion>, String> {
        self.emit_at(end, kind, None)
    }
    /// `emit`, with a plunge feed other than the operation's (a ramp's).
    fn emit_at(
        &mut self,
        end: Vec3,
        kind: MoveKind,
        plunge_feed: Option<f64>,
    ) -> Result<Option<Motion>, String> {
        if already_there(self.position, end) {
            return Ok(None);
        }
        let curve = Curve::Line {
            start: self.position,
            end,
        };
        self.emit_curve(end, kind, plunge_feed, curve)
    }
    fn emit_curve(
        &mut self,
        end: Vec3,
        kind: MoveKind,
        plunge_feed: Option<f64>,
        curve: Curve,
    ) -> Result<Option<Motion>, String> {
        if self.next_id == u64::MAX {
            return Err("parallel motion id space exhausted".into());
        }
        curve.prepare(self.op.tolerance_mm)?;
        let motion = Motion {
            id: self.next_id,
            operation: self.op.id.clone(),
            tool: self.op.tool.clone(),
            kind,
            curve,
            feed_mm_min: if kind == MoveKind::Rapid {
                None
            } else {
                Some(if kind == MoveKind::Plunge {
                    plunge_feed.unwrap_or(self.op.plunge_mm_min)
                } else {
                    self.op.feed_mm_min
                })
            },
            axis: Default::default(),
        };
        self.position = end;
        self.next_id += 1;
        Ok(Some(motion))
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if stock.spec() != &self.spec
            || stock.generation() == u64::MAX
            || self
                .expected_generation
                .is_some_and(|g| g != stock.generation())
        {
            return Err(
                "commit preceding parallel motion to matching stock before planning".into(),
            );
        }
        if let Some(ceiling) = &mut self.stock_ceiling {
            ceiling.validate(stock, cancel)?;
        }
        loop {
            if cancel.is_cancelled() {
                return Err("parallel planning cancelled".into());
            }
            let result = match self.phase {
                Phase::Lift => {
                    let result = self.emit(
                        [self.position[0], self.position[1], self.heights.clearance],
                        MoveKind::Rapid,
                    )?;
                    self.phase = Phase::Approach;
                    result
                }
                Phase::Approach => {
                    self.setup_row(cancel)?;
                    let mut work = self.report.work;
                    if let Err(refusal) = self.plan_entry(stock, &mut work, cancel)
                        && !self.retake_pass(stock, &mut work, cancel)?
                    {
                        return Err(refusal);
                    }
                    self.report.work = work;
                    // Travel at the current rapid height.
                    let result = self.emit(
                        [self.air_start[0], self.air_start[1], self.position[2]],
                        MoveKind::Rapid,
                    )?;
                    self.phase = Phase::Descend;
                    result
                }
                Phase::Descend => {
                    // Rapid only down to the feed height (above the stock top),
                    // or to the air entry if that is higher.
                    let entry = self.air_start[2] - self.tip_offset;
                    let result = self.emit(
                        [
                            self.air_start[0],
                            self.air_start[1],
                            self.heights.feed.max(entry),
                        ],
                        MoveKind::Rapid,
                    )?;
                    self.phase = Phase::Entry;
                    result
                }
                Phase::Entry => {
                    let xy = [self.air_start[0], self.air_start[1]];
                    self.phase = if self.ramp.is_empty() {
                        Phase::Lead
                    } else {
                        Phase::Ramp
                    };
                    // Down through air to the stock's top (a ramp's start),
                    // or onto the entry.
                    self.emit(
                        [xy[0], xy[1], self.entry_target.min(self.position[2])],
                        MoveKind::Plunge,
                    )?
                }
                Phase::Ramp => match self.ramp.pop_front() {
                    Some(end) => {
                        let feed = self
                            .op
                            .entry
                            .as_ref()
                            .and_then(|e| e.feed_mm_min())
                            .unwrap_or(self.op.plunge_mm_min);
                        self.emit_at(end, MoveKind::Plunge, Some(feed))?
                    }
                    None => {
                        self.phase = Phase::Lead;
                        None
                    }
                },
                Phase::Lead => {
                    let result = self.emit(
                        [
                            self.start[0],
                            self.start[1],
                            self.start[2] - self.tip_offset,
                        ],
                        MoveKind::Lead,
                    )?;
                    self.phase = Phase::Cut;
                    self.cut = CutState::at(self.position, 0);
                    if let Some(planned) = &self.planned {
                        planned.tally.add_to(&mut self.report);
                    }
                    result
                }
                Phase::Cut => {
                    // Planned already, or planned as it is cut.
                    let (moved, tally, after) = if let Some(planned) = &self.planned {
                        let moved = planned.cuts.front().map(|m| m.starting_at(self.position));
                        let curve = moved.as_ref().and_then(|m| m.curve.as_ref());
                        let tally = Tally::fitted(curve);
                        (moved, tally, None)
                    } else {
                        let step = self.with_ahead(|ahead, plan| {
                            ahead.step(&plan.cutter(), &plan.cut, cancel)
                        })?;
                        (step.moved, step.tally, Some(step.after))
                    };
                    let result = match moved {
                        Some(cut) => {
                            let kind = cut.kind;
                            let made = match cut.curve {
                                Some(arc) => self.emit_curve(cut.end, kind, None, arc)?,
                                None => self.emit(cut.end, kind)?,
                            };
                            if made.is_some() {
                                if kind == MoveKind::Cut {
                                    self.report.cut_segments += 1;
                                } else {
                                    self.report.transition_moves += 1;
                                }
                            }
                            made
                        }
                        None => {
                            self.report.rows_completed += 1;
                            self.phase = Phase::Exit;
                            None
                        }
                    };
                    tally.add_to(&mut self.report);
                    // Past the move only now that it is made.
                    if let Some(after) = after {
                        self.cut = after;
                    } else if let Some(planned) = &mut self.planned {
                        planned.cuts.pop_front();
                    }
                    result
                }
                Phase::Exit => {
                    let result = self.emit(
                        [
                            self.air_end[0],
                            self.air_end[1],
                            self.air_end[2] - self.tip_offset,
                        ],
                        MoveKind::Lead,
                    )?;
                    self.phase = Phase::Retract;
                    result
                }
                Phase::Retract => {
                    // Feed only up to the feed height (never downward), and
                    // only through the stock beside the tool: the rest of
                    // the way is its own retract (#441).
                    let feed = self.heights.feed.max(self.position[2]);
                    let top =
                        crate::lift::feed_to(self.lift_split.as_ref(), stock, self.position, feed);
                    let r =
                        self.emit([self.position[0], self.position[1], top], MoveKind::Retract)?;
                    if top == feed {
                        self.phase = Phase::Rise;
                    }
                    r
                }
                Phase::Rise => {
                    self.row += 1;
                    let last = self.row == self.report.rows;
                    let z = if last {
                        self.heights.clearance
                    } else {
                        self.heights.retract
                    };
                    let r = self.emit(
                        [self.position[0], self.position[1], z.max(self.position[2])],
                        MoveKind::Rapid,
                    )?;
                    self.phase = if last { Phase::Done } else { Phase::Approach };
                    r
                }
                Phase::Done => {
                    self.drained = true;
                    return Ok(None);
                }
            };
            if let (Some(motion), Some(depth)) = (&result, &self.move_depth) {
                // The parts above the flutes stay above the committed stock
                // under them: the pass cuts no deeper than the flutes reach.
                depth.check(motion, stock, cancel)?;
            }
            if result.is_some() {
                self.expected_generation = Some(stock.generation() + 1);
                return Ok(result);
            }
        }
    }
}

/// Two-way distance bound between the line run and arc. Each source chord
/// differs from the chord of its radially projected ends by at most the
/// larger endpoint shift. The intervening minor arc adds its sagitta.
/// Whether the pattern is chorded finer (`FINE_CHORD` of the path error), leaving
/// the rest of it for a fitted arc or, where none is fitted, for merging
/// chords.
fn fine_chords<G>(op: &ParallelOperation<G>) -> bool {
    op.fit_arcs
        && op.limits.is_none()
        && op.rest_threshold_mm.is_none()
        && (op.slope_from_deg, op.slope_to_deg) == (0., 90.)
}

/// Whether a pattern's passes are curves given in plan, chorded within the
/// path error where they are made (`ParallelPlan::passes`).
fn chorded_pattern(pattern: &FinishPattern) -> bool {
    matches!(
        pattern,
        FinishPattern::Spiral { .. } | FinishPattern::Project { .. } | FinishPattern::Morph { .. }
    )
}

/// Whether four vertices in a row, the fewest `fitted_cut` fits a level arc
/// to, are within `level` of the height of the first of them. Every vertex
/// can be that first one: on a slope that turns, a run may start inside
/// another that is too short.
fn has_level_run(vertices: &[Vec3], level: f64) -> bool {
    vertices
        .windows(4)
        .any(|run| run.iter().all(|p| (p[2] - run[0][2]).abs() <= level))
}

/// The fewest moves `Cutter::next_cut` can cut a pass in, where it
/// merges chords only within `tolerance` of the vertices left out: one more
/// than the vertices where the pass turns too far to leave out.
///
/// Counted are the vertices more than four tolerances off the line between
/// their neighbours, the pass turning by at most 60 degrees there. The merged
/// chord over one that is left out cannot reach both its neighbours: with
/// the three within the tolerance of it, the vertex would be within two of
/// that line. So it ends on one of the two chords beside the vertex, where
/// `next_cut` halved it, a part `x` of the way from it, and at least `x` of
/// the vertex's distance off is left: `x` is under a half. Two vertices next
/// to each other cannot both be that near one end between them, so there
/// are at least as many such ends as counted vertices left out.
fn least_moves(pass: &[[f64; 2]], tolerance: f64) -> usize {
    let turns = pass.windows(3).filter(|w| {
        let u = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let v = [w[2][0] - w[1][0], w[2][1] - w[1][1]];
        let along = u[0] * v[0] + u[1] * v[1];
        let across = (u[0] * v[1] - u[1] * v[0]).abs();
        let chord = metallic::hypot(u[0] + v[0], u[1] + v[1]);
        along >= 0.5 * metallic::hypot(u[0], u[1]) * metallic::hypot(v[0], v[1])
            && across > 4. * tolerance * chord
    });
    1 + turns.count()
}

/// Each pass in the finer chords of the curve it was clipped from. The
/// passes come in the order of the curves and along them, so each is found
/// at or after the end of the one before, by its own vertices
/// (`patterns::locate`); one that is not found has no finer chords.
fn refine_passes(
    passes: &[Pass],
    curves: &[Refined],
    bounds: Option<([f64; 2], [f64; 2])>,
) -> Vec<Option<Pass>> {
    let (mut curve, mut from) = (0, 0f64);
    passes
        .iter()
        .map(|pass| {
            let (found, start, end) = (curve..curves.len()).find_map(|k| {
                let from = if k == curve { from } else { 0. };
                let (start, end) = patterns::locate(pass, &curves[k].0, from)?;
                Some((k, start, end))
            })?;
            (curve, from) = (found, end);
            let points = curves[found].1.stretch(start, end, bounds);
            (points.len() >= 2).then_some(points)
        })
        .collect()
}

/// A pass before it was linked: its number of points, its first and its last.
type Piece = (usize, [f64; 2], [f64; 2]);

/// The finer chords of passes `link_passes` joined, in order, from those of
/// the `pieces` it joined: each pass takes pieces until it has all its
/// points (a start on the end before it is one point). None where a piece
/// has none, since the pass is then not all in finer chords.
fn join_finer(joined: &[Pass], pieces: &[Piece], finer: Vec<Option<Pass>>) -> Vec<Option<Pass>> {
    let mut pieces = pieces.iter().zip(finer);
    joined
        .iter()
        .map(|pass| {
            let mut whole = Some(vec![]);
            let (mut taken, mut end) = (0, None);
            while taken < pass.len() {
                let (&(points, first, last), piece) = pieces.next()?;
                taken += points - usize::from(end == Some(first));
                end = Some(last);
                whole = whole.zip(piece).map(|(mut whole, piece)| {
                    for p in piece {
                        patterns::push_apart(&mut whole, p);
                    }
                    whole
                });
            }
            whole
        })
        .collect()
}

/// With `fit_arcs` a pattern is chorded this share of the path error fine,
/// to leave room for an arc. Three sixteenths, measured against a quarter
/// (#23): the finer run lies nearer the curve, so more of it fits inside an
/// arc's band where the mesh's facets make the path wander. A pass where the
/// arcs do not pay for the finer chords is cut in its own, at the whole path
/// error (`Ahead::choose`).
const FINE_CHORD: f64 = 3. / 16.;

/// The most vertices of a run one fitted arc may take (`fitted_cut`): 128
/// chords. It tries the whole run, then a half, down to a sixteenth of it.
const FITTED_RUN: usize = 129;

pub(crate) fn arc_band(xy: &[[f64; 2]], limit: f64) -> Option<([f64; 2], f64, f64)> {
    let (center, sweep) = crate::flat::fit_circle_run(xy, limit, metallic::hypot, metallic::atan2)?;
    if !(1e-8..=std::f64::consts::PI).contains(&sweep.abs()) {
        return None;
    }
    let radius = metallic::hypot(xy[0][0] - center[0], xy[0][1] - center[1]);
    let guard = 512. * f64::EPSILON * (1. + radius + center[0].abs() + center[1].abs());
    let mut band: f64 = 0.;
    for w in xy.windows(2) {
        let [a, b] = std::array::from_fn(|i| [w[i][0] - center[0], w[i][1] - center[1]]);
        let angle = metallic::atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1]);
        if angle * sweep <= 0. || angle.abs() >= std::f64::consts::FRAC_PI_2 {
            return None;
        }
        let shift = (metallic::hypot(a[0], a[1]) - radius)
            .abs()
            .max((metallic::hypot(b[0], b[1]) - radius).abs());
        band = band.max(shift + 2. * radius * metallic::sin(angle / 4.).powi(2) + guard);
    }
    (band <= limit).then_some((center, sweep, band))
}

#[cfg(test)]
#[test]
fn passes_with_near_ends_are_joined_and_rows_in_pieces_are_cut_piece_by_piece() {
    let cancel = std::sync::atomic::AtomicBool::new(false);
    let travel = |passes: &[Pass]| -> f64 {
        passes
            .windows(2)
            .map(|w| {
                let (a, b) = (w[0][w[0].len() - 1], w[1][0]);
                (a[0] - b[0]).hypot(a[1] - b[1])
            })
            .sum()
    };
    // Four rows to and fro, 0.5 apart: one pass, in the order given.
    let rows: Vec<Pass> = (0..4)
        .map(|k| {
            let y = 0.5 * k as f64;
            if k % 2 == 0 {
                vec![[0., y], [10., y]]
            } else {
                vec![[10., y], [0., y]]
            }
        })
        .collect();
    let (joined, links) =
        link_passes(rows.clone(), 1., false, 0.25, |_| Ok(true), &cancel).unwrap();
    assert_eq!((joined.len(), links), (1, 3));
    assert_eq!(joined[0].len(), 8);
    assert_eq!(joined[0][1], [10., 0.]);
    assert_eq!(joined[0][2], [10., 0.5]);
    // Not when the ends are farther apart than asked, nor where the way
    // between them is closed.
    let (apart, links) =
        link_passes(rows.clone(), 0.4, false, 0.25, |_| Ok(true), &cancel).unwrap();
    assert_eq!((apart.len(), links), (4, 0));
    let (closed, links) =
        link_passes(rows.clone(), 1., false, 0.25, |p| Ok(p[1] < 0.6), &cancel).unwrap();
    // (Closed from Y 0.6 up: only the first link is open.)
    assert_eq!((closed.len(), links), (3, 1));
    // One-way rows (each from X 0): the next start is a row away, no link.
    let one_way: Vec<Pass> = (0..4)
        .map(|k| vec![[0., 0.5 * k as f64], [10., 0.5 * k as f64]])
        .collect();
    let (kept, links) =
        link_passes(one_way.clone(), 1., false, 0.25, |_| Ok(true), &cancel).unwrap();
    assert_eq!((kept, links), (one_way, 0));
    // Rows cut in two by a band from X 4 to 6 that no link may cross, as a
    // slope limit leaves them: in the order found, each row's two pieces
    // and then the next row's. Reordered, the left pieces are cut down one
    // side, to and fro in one pass, and then the right pieces.
    let pieces: Vec<Pass> = (0..6)
        .flat_map(|k| {
            let y = 0.5 * k as f64;
            let (left, right) = (vec![[0., y], [4., y]], vec![[6., y], [10., y]]);
            if k % 2 == 0 {
                [left, right]
            } else {
                [
                    right.into_iter().rev().collect(),
                    left.into_iter().rev().collect(),
                ]
            }
        })
        .collect();
    let open = |p: [f64; 2]| Ok(!(4.0..=6.0).contains(&p[0]) || p[0] == 4. || p[0] == 6.);
    let (in_order, links) = link_passes(pieces.clone(), 1., false, 0.25, open, &cancel).unwrap();
    // Only at the row ends: 5 links, 7 passes, the band crossed 6 times.
    assert_eq!((in_order.len(), links), (7, 5));
    let (by_piece, links) = link_passes(pieces.clone(), 1., true, 0.25, open, &cancel).unwrap();
    assert_eq!((by_piece.len(), links), (2, 10));
    assert!(by_piece[0].iter().all(|p| p[0] <= 4.));
    assert!(by_piece[1].iter().all(|p| p[0] >= 6.));
    // One move across the band in place of six.
    assert!(travel(&by_piece) <= 0.5 * travel(&in_order));
    // Nothing is lost or cut twice: the same points, each once.
    let mut before: Vec<[u64; 2]> = pieces
        .iter()
        .flatten()
        .map(|p| [p[0].to_bits(), p[1].to_bits()])
        .collect();
    let mut after: Vec<[u64; 2]> = by_piece
        .iter()
        .flatten()
        .map(|p| [p[0].to_bits(), p[1].to_bits()])
        .collect();
    before.sort_unstable();
    after.sort_unstable();
    assert_eq!(before, after);
}

#[cfg(test)]
#[test]
fn filtered_runs_say_what_was_left_out_and_why() {
    // One pass along X from 0 to 10, sampled every 0.5: left out for reason 0
    // over [2, 4), for reason 1 over [4, 5) and again over [8, 9).
    let pass = vec![[0., 0.], [10., 0.]];
    let (runs, skipped) = filter_runs_by::<3>(vec![pass.clone(), pass], 0.5, |p| {
        Ok(match p[0] {
            x if (2.0..4.0).contains(&x) => Some(0),
            x if (4.0..5.0).contains(&x) || (8.0..9.0).contains(&x) => Some(1),
            _ => None,
        })
    })
    .unwrap();
    // Per pass: [0, 1.5], [5, 7.5] and [9, 10].
    assert_eq!(runs.len(), 6);
    assert_eq!(runs[0].first(), Some(&[0., 0.]));
    assert_eq!(runs[0].last(), Some(&[1.5, 0.]));
    assert_eq!(runs[2].last(), Some(&[10., 0.]));
    // Twice (two passes): 2 mm in one stretch, and 1 + 1 mm in two.
    assert_eq!(skipped[0].stretches, 2);
    assert!((skipped[0].length_mm - 4.).abs() < 1e-9);
    assert_eq!(skipped[1].stretches, 4);
    assert!((skipped[1].length_mm - 4.).abs() < 1e-9);
    assert_eq!(skipped[2], Skipped::default());
    // The plain filter gives the same runs.
    let plain = filter_runs(vec![vec![[0., 0.], [10., 0.]]], 0.5, |p| {
        Ok(!(2.0..5.0).contains(&p[0]) && !(8.0..9.0).contains(&p[0]))
    })
    .unwrap();
    assert_eq!(plain, runs[..3].to_vec());
}

#[test]
fn arc_band_tests_the_interior_and_refuses_backtracking() {
    let run = |step: f64| {
        (0..=8)
            .map(|i| {
                let (sin, cos) = (i as f64 * step).sin_cos();
                [8. * cos, 8. * sin]
            })
            .collect::<Vec<_>>()
    };
    let dense = run(0.01);
    assert!(arc_band(&dense, 0.001).is_some());
    // All vertices sit exactly on a circle. The interiors of the chords
    // are too far from the arc and must still refuse.
    assert!(arc_band(&run(0.06), 0.001).is_none());
    let mut turns_back = dense;
    turns_back.swap(4, 5);
    assert!(arc_band(&turns_back, 0.001).is_none());
}

#[cfg(test)]
#[test]
fn arc_sweep_is_reproducible_on_the_unit_circle() {
    // Rational unit-circle points, parameterized by t = i/28. The sweep
    // changes by two ulps with host atan2 on Linux.
    let points: Vec<_> = (0..4)
        .map(|i| {
            let i = f64::from(i);
            let den = 784. + i * i;
            [(784. - i * i) / den, 56. * i / den]
        })
        .collect();
    let (center, sweep, _) = arc_band(&points, 0.001).unwrap();
    assert_eq!(center, [0., 0.]);
    assert_eq!(sweep.to_bits(), 0x3fcb_5307_6f58_37a8);
}

/// The XY distance of `q` from the chord `a`-`b`.
fn xy_off_chord(q: Vec3, a: Vec3, b: Vec3) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let ll = dx * dx + dy * dy;
    let t = if ll > 0. {
        (((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / ll).clamp(0., 1.)
    } else {
        0.
    };
    (q[0] - a[0] - t * dx).hypot(q[1] - a[1] - t * dy)
}

/// How far a vertical plunge to `tip` at `xy` would cut into live stock: the
/// most any cell (at its nearest point to the axis) stands above the
/// cutter's lower face there (a ball of `ball` radius, or flat when 0).
/// A cell whose upper bound is no higher than `at_size` says the part
/// itself stands there (stock finished to size: the bound's own resolution,
/// a whole cell's height range of the part) is not counted; the most such a
/// cell stands above the face is returned as the admitted excess.
fn plunge_excess(
    stock: &Stock,
    xy: [f64; 2],
    tip: f64,
    r: f64,
    ball: f64,
    mut at_size: impl FnMut(usize, [f64; 2], f64) -> bool,
) -> (f64, f64) {
    let spec = stock.spec();
    let [nx, ny] = stock.dimensions();
    let [wx, wy] = stock.cell_widths_mm();
    let reach = r;
    let range = |c: f64, lo: f64, w: f64, n: usize| {
        let a = ((c - reach - lo) / w).floor().max(0.) as usize;
        let b = (((c + reach - lo) / w).ceil().max(0.) as usize).min(n);
        a..b
    };
    let mut excess = 0f64;
    let mut admitted = 0f64;
    for j in range(xy[1], spec.min_mm[1], wy, ny) {
        for i in range(xy[0], spec.min_mm[0], wx, nx) {
            let k = j * nx + i;
            let Some(c) = stock.cell_center(k) else {
                continue;
            };
            // `upper_mm` bounds the whole cell, so test the cell's nearest
            // point to the axis, not its centre: stock anywhere in a cell
            // the footprint overlaps may stand there, and the cutter's
            // lower face is lowest at that nearest point.
            let gx = ((c[0] - xy[0]).abs() - wx / 2.).max(0.);
            let gy = ((c[1] - xy[1]).abs() - wy / 2.).max(0.);
            let rho = gx.hypot(gy);
            if rho > r {
                continue;
            }
            let face = if ball > 0. && rho < ball {
                tip + ball - (ball * ball - rho * rho).sqrt()
            } else {
                tip + ball
            };
            let upper = stock.cells()[k].upper_mm;
            if upper - face <= 0. {
                continue;
            }
            if at_size(k, c, upper) {
                admitted = admitted.max(upper - face);
            } else {
                excess = excess.max(upper - face);
            }
        }
    }
    (excess, admitted)
}

#[cfg(test)]
mod air_tests {
    use super::*;

    /// A flat square facet pair over 0..10 at Z8 (the stock top), and a pass along y = 5 in 0.25 mm chords.
    fn plate() -> SurfaceMesh {
        let (a, b, c, d) = ([0., 0., 8.], [10., 0., 8.], [10., 10., 8.], [0., 10., 8.]);
        SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: std::sync::Arc::new(vec![[a, b, c], [a, c, d]]),
            surface_error_mm: 0.,
            source: serde_json::json!({"model": "plate", "revision": "1"}),
        }
    }

    fn chords(from: f64, to: f64) -> Vec<[f64; 2]> {
        let n = ((to - from) / 0.25).round() as usize;
        (0..=n)
            .map(|k| [from + (to - from) * k as f64 / n as f64, 5.])
            .collect()
    }

    /// #626: the stretch over the plate is 10 mm of 0.25 mm chords. It is left out whole, with the pass off the plate
    /// on either side kept; a 2 mm stretch (shorter than min_air_mm 3) of the same chords is kept.
    #[test]
    fn air_is_measured_along_the_pass_not_per_chord() {
        let cancel = || false;
        let out = air_runs(vec![chords(-4., 14.)], &plate(), 0.3, 8., 3., &cancel).unwrap();
        assert_eq!(out.stretches, 1);
        assert!((out.omitted_mm - 10.).abs() < 1e-9, "{}", out.omitted_mm);
        assert_eq!(out.passes.len(), 2);
        let (first, second) = (&out.passes[0], &out.passes[1]);
        assert_eq!(first[0], [-4., 5.]);
        assert!((first.last().unwrap()[0] - 0.).abs() < 1e-9, "{first:?}");
        assert!((second[0][0] - 10.).abs() < 1e-9, "{second:?}");
        assert_eq!(*second.last().unwrap(), [14., 5.]);
        // Every vertex kept is one of the pass's own, off the plate.
        assert!(
            first
                .iter()
                .chain(second)
                .all(|p| p[0] <= 1e-9 || p[0] >= 10. - 1e-9)
        );
        let short = air_runs(vec![chords(8., 12.)], &plate(), 0.3, 8., 3., &cancel).unwrap();
        assert_eq!(short.stretches, 0);
        assert_eq!(short.passes, vec![chords(8., 12.)]);
        // Not above the top (no stock to leave): nothing is air.
        let flush = air_runs(vec![chords(-4., 14.)], &plate(), 0., 8., 3., &cancel).unwrap();
        assert_eq!(flush.passes, vec![chords(-4., 14.)]);
    }
}

#[cfg(test)]
mod chord_tests {
    use super::*;
    use crate::trace::{TracePath, TraceSegment};
    use std::cell::Cell;

    /// Over the fixture's 16 x 16 x 8 mm stock, a plane at Z 6, or one that
    /// rises along X from Z 2 to Z 6 (one in four).
    fn plane(rising: bool) -> SurfaceMesh {
        let z = if rising { 2. } else { 6. };
        let (a, b, c, d) = ([0., 0., z], [16., 0., 6.], [16., 16., 6.], [0., 16., z]);
        SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: std::sync::Arc::new(vec![[a, b, c], [a, c, d]]),
            surface_error_mm: 0.,
            source: serde_json::json!({"model": "plane", "revision": "1"}),
        }
    }

    /// A circle of radius 4 about (8, 8) projected on `plane`, planned for
    /// arcs with the fixture's 4 mm ball, a path error of 0.005 mm and a
    /// tolerance of 1e-5 mm.
    fn circle(rising: bool) -> ParallelPlan {
        let m: crate::stream::StreamManifest =
            serde_json::from_str(include_str!("../fixtures/operations/hemisphere.json")).unwrap();
        let crate::pocket::Operation::Parallel(op) = &m.operations[0] else {
            panic!("fixture");
        };
        let mut op = op.clone();
        assert_eq!((op.path_error_mm, op.tolerance_mm), (0.005, 1e-5));
        op.surface = plane(rising);
        op.stepover_mm = 0.;
        op.fit_arcs = true;
        op.pattern = FinishPattern::Project {
            paths: vec![TracePath {
                start_mm: [12., 8.],
                segments: vec![TraceSegment::Arc {
                    center_mm: [8., 8.],
                    sweep_rad: std::f64::consts::TAU,
                }],
            }],
        };
        let mut plan = ParallelPlan::prepare(
            op,
            &m.tools[0],
            m.stock.height().unwrap(),
            m.initial_position_mm,
            1,
            &crate::stock::NEVER,
        )
        .unwrap();
        // On one thread, so that the signal is asked as often every time.
        plan.ahead = Ahead::with(1);
        plan
    }

    /// A pass that cannot be planned: farther out than a clearance query
    /// takes (1e6 mm).
    fn unplannable() -> Pass {
        vec![[2e6, 0.], [2e6 + 10., 0.]]
    }

    fn lifted(plan: &ParallelPlan, pass: &[[f64; 2]], fine: bool) -> Lifted {
        plan.course()
            .lift_pass(pass, fine, &plan.flat_scratch, &crate::stock::NEVER)
            .unwrap()
    }
    /// The moves of a pass planned in its own chords.
    fn own_moves(plan: &ParallelPlan, pass: &[[f64; 2]]) -> Option<usize> {
        let (scratch, mut work) = (&plan.flat_scratch, SurfaceWork::default());
        Ahead::with(1)
            .plan_own(
                &plan.course(),
                pass,
                scratch,
                &mut work,
                &crate::stock::NEVER,
            )
            .unwrap()
            .map(|own| own.planned.unwrap().cuts.len())
    }

    /// The pass's own chords are the circle's at 0.005 mm: each turns
    /// 2 acos(1 - 0.005 / 4) = 0.10001 rad, so 6.28319 / 0.10001 = 62.8, 63
    /// chords. The finer ones, at 3/16 of that: 2 acos(1 - 0.0009375 / 4) =
    /// 0.043302 rad, 145.1, 146 chords. Both start and end on (12, 8).
    #[test]
    fn a_pass_is_chorded_twice_from_one_curve() {
        let plan = circle(false);
        let (own, finer) = (&plan.passes[0], plan.finer_passes[0].as_ref().unwrap());
        assert_eq!((own.len(), finer.len()), (64, 147));
        assert_eq!((own[0], own[63]), (finer[0], finer[146]));
        for (pass, error) in [(own, 0.005), (finer, 0.0009375)] {
            for w in pass.windows(2) {
                let middle = [(w[0][0] + w[1][0]) / 2., (w[0][1] + w[1][1]) / 2.];
                let off = 4. - (middle[0] - 8.).hypot(middle[1] - 8.);
                assert!(off > 0. && off <= error, "{off} of {error}");
            }
        }
    }

    /// The finer chords are proven on their own: that the pass's own chords
    /// cannot be planned is no reason to refuse the pass (#23).
    #[test]
    fn a_pass_whose_own_chords_cannot_be_planned_is_cut_in_the_finer_ones() {
        let never = || false;
        // On the level the circle is arcs. The own chords are tried because
        // two points take one move at least, and the arcs are more.
        let mut plan = circle(false);
        plan.setup_pass(&never).unwrap();
        let arcs = plan.planned.as_ref().unwrap().cuts.len();
        assert!((2..=4).contains(&arcs), "{arcs}");
        assert_eq!(own_moves(&plan, &unplannable()), None);
        plan.passes[0] = unplannable();
        plan.setup_pass(&never).unwrap();
        assert!(plan.pass_fine);
        assert_eq!(plan.planned.as_ref().unwrap().cuts.len(), arcs);
        // Nor do finer chords that cannot be planned refuse a pass its own
        // chords can cut; where neither can, the reason is the finer ones'.
        // (With helices to fit, the finer ones are planned in any case.)
        let mut plan = circle(false);
        plan.op.fit_helices = true;
        plan.finer_passes[0] = Some(unplannable());
        plan.setup_pass(&never).unwrap();
        assert!(!plan.pass_fine && plan.planned.is_some());
        plan.passes[0] = unplannable();
        assert!(plan.setup_pass(&never).is_err());
        // On the slope, where no arc is looked for, the finer chords are cut.
        let mut plan = circle(true);
        plan.passes[0] = unplannable();
        plan.setup_pass(&never).unwrap();
        assert!(plan.pass_fine && plan.planned.is_none());
        assert_eq!(plan.vertices.len(), 147);
    }

    /// Cancelled at any point of choosing the chords, on the level (the
    /// finer ones planned, and the pass's own when it has only two points)
    /// and on the slope (its own ones), the plan says so: never the other
    /// chords in place of the ones it was cancelled in.
    #[test]
    fn a_cancelled_choice_of_chords_is_a_cancelled_plan() {
        let polls = Cell::new(0u64);
        for (rising, helices) in [(false, false), (true, false), (true, true)] {
            let mut plan = circle(rising);
            plan.op.fit_helices = helices;
            if !rising {
                plan.passes[0] = vec![[12., 8.], [4., 8.]];
            }
            polls.set(0);
            plan.setup_pass(&|| {
                polls.set(polls.get() + 1);
                false
            })
            .unwrap();
            let last = polls.get() - 1;
            for k in 0..=16 {
                let allowed = last * k / 16;
                polls.set(0);
                let why = plan
                    .setup_pass(&|| {
                        polls.set(polls.get() + 1);
                        polls.get() > allowed
                    })
                    .unwrap_err();
                assert!(why.contains("cancelled"), "{rising} {k}: {why}");
            }
        }
    }

    /// The path error is spent once: chords at the whole of it leave nothing
    /// for an arc. The same vertices, on the level, are fitted as finer
    /// chords and not as the pass's own.
    #[test]
    fn arcs_are_fitted_to_the_finer_chords_only() {
        let never = || false;
        let mut plan = circle(false);
        let finer = plan.finer_passes[0].clone().unwrap();
        let vertices = lifted(&plan, &finer, true).vertices;
        let start = [vertices[0][0], vertices[0][1], vertices[0][2] - 2.];
        for fine in [false, true] {
            let cutter = Cutter {
                vertices: &vertices,
                fine,
                ..plan.cutter()
            };
            let step = cutter.step(&CutState::at(start, 0), &never).unwrap();
            assert_eq!(step.moved.unwrap().curve.is_some(), fine);
        }
        // A pass chorded once, at the whole path error, has nothing left.
        plan.finer_passes.clear();
        plan.setup_pass(&never).unwrap();
        assert!(!plan.pass_fine);
    }

    /// One chording is planned where only one can be cut. On the level the
    /// circle is a few arcs and its own chords take 63 moves at least; on
    /// the slope no four vertices are level, so no arc can be fitted. The
    /// work counted is that plan's and the lifting's, and no more.
    #[test]
    fn a_pass_is_planned_in_the_chords_that_can_be_cut() {
        let never = || false;
        for rising in [false, true] {
            let mut plan = circle(rising);
            let before = plan.report.work.nodes;
            plan.setup_pass(&never).unwrap();
            let chosen = plan.report.work.nodes - before;
            assert_eq!(plan.pass_fine, !rising);

            let plan = circle(rising);
            let mut cut = lifted(&plan, plan.finer_passes[0].as_ref().unwrap(), true);
            let mut work = cut.work;
            if rising {
                cut = lifted(&plan, &plan.passes[0], false);
                work += cut.work;
            }
            let (course, scratch) = (plan.course(), &plan.flat_scratch);
            Ahead::with(1)
                .plan(&course, &cut, scratch, &mut work, &never)
                .unwrap();
            assert_eq!(work.nodes, chosen, "{rising}");
        }
    }

    /// Worked by hand, with a tolerance of 1e-5 mm: a vertex counts when it
    /// is more than 4e-5 mm off the line between its neighbours.
    #[test]
    fn the_fewest_moves_of_a_pass_are_never_more_than_it_takes() {
        // On the line, 3e-5 and 5e-5 off it, and a corner of 90 degrees (not
        // counted, though it does take a second move).
        for (y, moves) in [(0., 1), (3e-5, 1), (5e-5, 2), (1., 1)] {
            let pass = [[0., 0.], [1., y], [2., 0.]];
            assert_eq!(least_moves(&pass, 1e-5), moves, "{y}");
        }
        assert_eq!(least_moves(&[[0., 0.], [1., 0.]], 1e-5), 1);
        // The circle's 63 chords: each of the 62 vertices between them is
        // 4 (1 - cos 0.0997) = 0.02 mm off the line between its neighbours.
        for rising in [false, true] {
            let plan = circle(rising);
            assert_eq!(least_moves(&plan.passes[0], 1e-5), 63);
            let moves = own_moves(&plan, &plan.passes[0]).unwrap();
            assert!(moves >= 63, "{moves}");
        }
    }

    /// Two passes, the second starting where the first ends, are linked into
    /// one; a third is on its own. The finer chords are joined the same way,
    /// the shared point once. A pass with a piece that has none has none.
    #[test]
    fn finer_chords_are_linked_as_their_passes_are() {
        let passes: Vec<Pass> = vec![
            vec![[0., 0.], [2., 0.]],
            vec![[2., 0.], [2., 2.], [0., 2.]],
            vec![[0., 9.], [2., 9.]],
        ];
        let finer = vec![
            Some(vec![[0., 0.], [1., 0.], [2., 0.]]),
            Some(vec![[2., 0.], [2., 1.], [2., 2.], [1., 2.], [0., 2.]]),
            Some(vec![[0., 9.], [1., 9.], [2., 9.]]),
        ];
        let pieces: Vec<Piece> = passes
            .iter()
            .map(|p| (p.len(), p[0], p[p.len() - 1]))
            .collect();
        let (joined, links) =
            link_passes(passes, 1., false, 0.25, |_| Ok(true), &crate::stock::NEVER).unwrap();
        assert_eq!((joined.len(), joined[0].len(), links), (2, 4, 1));
        let whole = join_finer(&joined, &pieces, finer.clone());
        // (2, 0) of the second piece is the first's end again.
        let mut first = finer[0].clone().unwrap();
        first.extend_from_slice(&finer[1].as_ref().unwrap()[1..]);
        assert_eq!(first.len(), 7);
        assert_eq!(whole, vec![Some(first), finer[2].clone()]);
        let missing = vec![finer[0].clone(), None, finer[2].clone()];
        let whole = join_finer(&joined, &pieces, missing);
        assert_eq!(whole, vec![None, finer[2].clone()]);
    }

    #[test]
    fn has_level_run_requires_four_consecutive_level_vertices() {
        let flat = [
            [0., 0., 5.],
            [1., 0., 5.0005],
            [2., 0., 4.9996],
            [3., 0., 5.],
        ];
        assert!(has_level_run(&flat, 0.001));
        let slope = [[0., 0., 5.], [1., 0., 5.1], [2., 0., 5.2], [3., 0., 5.3]];
        assert!(!has_level_run(&slope, 0.001));
        let short = [[0., 0., 5.], [1., 0., 5.], [2., 0., 5.]];
        assert!(!has_level_run(&short, 0.001));
    }

    /// Within 1 of the first of them: Z 0 and 0.9 are a run of two, ended by
    /// 1.8. Starting inside it, 0.9, 1.8, 1.0 and 1.5 are four.
    #[test]
    fn a_level_run_may_start_inside_one_that_is_too_short() {
        let at = |z: &[f64]| -> Vec<Vec3> {
            z.iter()
                .enumerate()
                .map(|(k, z)| [k as f64, 0., *z])
                .collect()
        };
        assert!(has_level_run(&at(&[0., 0.9, 1.8, 1., 1.5]), 1.));
        // 3 is 2.1 above 0.9: no four from either of the first two vertices.
        assert!(!has_level_run(&at(&[0., 0.9, 1.8, 1., 3.]), 1.));
    }
}
