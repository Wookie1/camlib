//! Declared spot/pilot dependencies; ordinary motion and stock checks retain authority.
//! Spot-angle practice: ISCAR Drilling Handbook, printed p.186 (spot drilling).
use super::{DepthReference, DrillingOperation};
use crate::{
    dexel::DexelStock,
    indexed::into_setup,
    motion::{Vec3, WorkFrame},
    pocket::Operation,
    stock::{CancelSignal, Stock},
    stream::StreamManifest,
    surface::SurfaceMesh,
    tool::CutterShape,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// How far the certain and the possible stock may each be off a level cut that
/// was made: the sweep's own error over its chords, twice (`SweepOptions`).
const STOCK_MM: f64 = 0.004;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrillingPreparation {
    pub spot: Option<String>,
    pub spot_diameter_mm: Option<f64>,
    pub pilot: Option<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct SpotReport {
    pub operation: String,
    pub requested_diameter_mm: f64,
    pub diameter_mm: f64,
    pub point_angle_deg: f64,
    pub tip_depth_mm: f64,
    pub chamfer_radial_width_mm: f64,
    pub chamfer_axial_depth_mm: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct PilotReport {
    pub operation: String,
    pub diameter_mm: f64,
    pub full_diameter_depth_mm: f64,
    pub tip_z_mm: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct PreparationReport {
    pub spot: Option<SpotReport>,
    pub pilot: Option<PilotReport>,
    pub drill_diameter_mm: f64,
    pub drill_point_angle_deg: f64,
    pub holes: usize,
    pub scope: &'static str,
}
struct Cone {
    radius: f64,
    slope: f64,
    angle: f64,
    tip: f64,
}
fn cone(m: &StreamManifest, op: &DrillingOperation) -> Result<Cone, String> {
    let t = m
        .tools
        .iter()
        .find(|t| t.id == op.tool)
        .ok_or("preparation tool missing")?;
    t.prepare()?;
    let CutterShape::Drill { point_angle_rad } = t.cutter.shape else {
        return Err(format!(
            "drilling preparation {} requires an explicitly declared conical drill point",
            op.id
        ));
    };
    let radius = t.cutter.diameter_mm / 2.;
    let slope = (point_angle_rad / 2.).tan();
    let tip = op.depth_z_mm
        - if op.depth_reference == DepthReference::FullDiameter {
            radius / slope
        } else {
            0.
        };
    if !op.tolerance_mm.is_finite()
        || op.tolerance_mm <= 0.
        || !tip.is_finite()
        || tip >= m.view_spec()?.max_mm[2]
    {
        return Err(format!(
            "drilling preparation {} needs a finite target below the stock top and a positive tolerance",
            op.id
        ));
    }
    Ok(Cone {
        radius,
        slope,
        angle: point_angle_rad.to_degrees(),
        tip,
    })
}
fn covers(
    a: &DrillingOperation,
    b: &DrillingOperation,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    if a.centers_mm.len() > 1_000_000 || b.centers_mm.len() > 1_000_000 || b.centers_mm.is_empty() {
        return Err(
            "drilling preparation needs 1..1000000 final centers and bounded prerequisite centers"
                .into(),
        );
    }
    let mut counts = HashMap::new();
    for (stage, points) in [(0, &a.centers_mm), (1, &b.centers_mm)] {
        for (i, c) in points.iter().enumerate() {
            if i % 256 == 0 && cancel.is_cancelled() {
                return Err("drilling preparation cancelled; no result committed".into());
            }
            if !c.iter().all(|x| x.is_finite() && x.abs() <= 1e6) {
                return Err("drilling preparation centers must be finite and bounded".into());
            }
            let key = c.map(|x| if x == 0. { 0 } else { x.to_bits() });
            let count = counts.entry(key).or_insert(0usize);
            if stage == 0 {
                *count += 1;
            } else if *count == 0 {
                return Err(format!(
                    "preparation {} does not cover every center of {} (including duplicate occurrences)",
                    a.id, b.id
                ));
            } else {
                *count -= 1;
            }
        }
    }
    Ok(())
}
/// Validate source-bound prerequisites. This is nominal geometry, never a clearance certificate.
pub fn preparation_report(
    m: &StreamManifest,
    index: usize,
    cancel: &impl CancelSignal,
) -> Result<Option<PreparationReport>, String> {
    preparation_on(m, index, None, cancel)
}
/// The height of the finished part's face a spot starts on, in the setup's
/// coordinates: seen along the setup's Z, the part on a circle round the hole
/// at `at`, from `from` (the spot's own edge) out to `to`. The first circle
/// that lies all on facets square to Z, at one height over the spot's tip, is
/// on the face: such facets are the face itself, not near it. (Inside a hole
/// that is made wider later the part has its floor below the tip.) None where
/// it has no such face there.
fn face_round(
    part: &SurfaceMesh,
    frame: &WorkFrame,
    at: [f64; 2],
    [from, to]: [f64; 2],
    tip: f64,
) -> Option<f64> {
    /// Numeric safety: two places of one flat face are at one height.
    const SAME_MM: f64 = 1e-6;
    /// The places looked at on a circle, and the circles.
    const PLACES: usize = 72;
    const CIRCLES: usize = 9;
    // The facets over the disk, in the setup's coordinates.
    let near: Vec<[Vec3; 3]> = (part.triangles.iter())
        .map(|t| t.map(|p| into_setup(frame, p)))
        .filter(|t| {
            (0..2).all(|k| {
                t.iter().any(|p| p[k] >= at[k] - to) && t.iter().any(|p| p[k] <= at[k] + to)
            })
        })
        .collect();
    // The highest facet over a place, and whether it is square to Z.
    let top = |p: [f64; 2]| -> Option<(f64, bool)> {
        let mut found: Option<(f64, bool)> = None;
        for [a, b, c] in &near {
            let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
            let (w, area) = ([p[0] - a[0], p[1] - a[1]], u[0] * v[1] - u[1] * v[0]);
            if area == 0. {
                continue;
            }
            let s = (w[0] * v[1] - w[1] * v[0]) / area;
            let r = (u[0] * w[1] - u[1] * w[0]) / area;
            if s < -1e-9 || r < -1e-9 || s + r > 1. + 1e-9 {
                continue;
            }
            let z = a[2] + s * (b[2] - a[2]) + r * (c[2] - a[2]);
            let flat = (b[2] - a[2]).abs() <= SAME_MM && (c[2] - a[2]).abs() <= SAME_MM;
            if found.is_none_or(|f| z > f.0) {
                found = Some((z, flat));
            }
        }
        found
    };
    (0..CIRCLES).find_map(|k| {
        let radius = from + (to - from) * k as f64 / (CIRCLES - 1) as f64;
        let mut heights = [f64::INFINITY, f64::NEG_INFINITY];
        for place in 0..PLACES {
            let turn = std::f64::consts::TAU * place as f64 / PLACES as f64;
            let (z, square) = top([at[0] + radius * turn.cos(), at[1] + radius * turn.sin()])?;
            if !square {
                return None;
            }
            heights = [heights[0].min(z), heights[1].max(z)];
        }
        (heights[1] - heights[0] <= SAME_MM && heights[0] > tip).then_some(heights[1])
    })
}
/// `preparation_report` with the stock the drill meets, and its solid. In a
/// setup aslant of the block the holes start on no top of it. There the spot
/// is held to the finished part's face round each hole, where the run has the
/// part and it has one there. Without, it is held to the stock: to the lowest
/// it may stand round the hole and to the highest. Of a side this setup cut
/// itself, or one before it from the same way, the two are one; of any other
/// the cells leave them apart, and how wide the spot is cannot be told.
pub(crate) fn preparation_on(
    m: &StreamManifest,
    index: usize,
    stock: Option<(&Stock, Option<&DexelStock>)>,
    cancel: &impl CancelSignal,
) -> Result<Option<PreparationReport>, String> {
    let Some(Operation::Drilling(drill)) = m.operations.get(index) else {
        return Ok(None);
    };
    let Some(p) = &drill.preparation else {
        return Ok(None);
    };
    if m.version != 1
        || p.spot.is_none() && p.pilot.is_none()
        || p.spot.is_some() != p.spot_diameter_mm.is_some()
    {
        return Err("drilling preparation needs a version 1 operation run, a spot and/or pilot ID, and spot_diameter_mm exactly when a spot is named".into());
    }
    let get = |id: &str| -> Result<(usize, &DrillingOperation), String> {
        let (i, op) = m
            .operations
            .iter()
            .enumerate()
            .find(|(_, o)| o.id() == id)
            .ok_or_else(|| format!("drilling preparation {id} is missing"))?;
        let Operation::Drilling(op) = op else {
            return Err(format!("preparation {id} must be a drilling operation"));
        };
        if i >= index || op.work_offset != drill.work_offset {
            return Err(format!(
                "preparation {id} must precede {} in the same work frame",
                drill.id
            ));
        }
        covers(op, drill, cancel)?;
        Ok((i, op))
    };
    let d = cone(m, drill)?;
    let mut top = m.view_spec()?.max_mm[2];
    if let Some(setup) = m.indexed.as_ref().filter(|s| s.slanted()) {
        // The least and the most the stock may stand round hole `c`, past what
        // a tool of this radius cut in it.
        let round = |(stock, solid): (&Stock, Option<&DexelStock>), c: [f64; 2], radius: f64| {
            let [wx, wy] = stock.cell_widths_mm();
            let reach = radius + wx.hypot(wy);
            let sure = solid.and_then(|s| s.certain_top(&setup.frame, c, reach));
            [
                sure.unwrap_or(stock.spec().min_mm[2]),
                stock.top_under_disk(c, reach),
            ]
        };
        if let (Some(id), Some(width)) = (&p.spot, p.spot_diameter_mm) {
            let (_, op) = get(id)?;
            let c = cone(m, op)?;
            // The side for which the spot is as wide as it is asked to be.
            top = c.tip + width / 2. / c.slope;
            let part = (m.verification.as_ref()).and_then(|v| v.solid.as_ref());
            for (i, at) in (drill.centers_mm.iter().enumerate()).filter(|_| stock.is_some()) {
                if cancel.is_cancelled() {
                    return Err("drilling preparation cancelled; no result committed".into());
                }
                let from = d.radius.max(width / 2.) + op.tolerance_mm;
                let face = part.and_then(|p| {
                    let reach = [from, from.max(c.radius) + op.tolerance_mm];
                    face_round(&p.surface, &setup.frame, *at, reach, c.tip)
                });
                let ([low, high], own) = match (face, stock) {
                    (Some(z), _) => ([z, z], op.tolerance_mm),
                    // What a sweep of the stock may be off by.
                    (None, Some(s)) => (round(s, *at, c.radius), STOCK_MM + op.tolerance_mm),
                    (None, None) => continue,
                };
                let slack = op.tolerance_mm / 2. / c.slope + own;
                if [low, high].iter().all(|side| (side - top).abs() <= slack) {
                    continue;
                }
                let hole = format!("hole {i} ({}, {})", at[0], at[1]);
                return Err(if high - low <= 2. * slack {
                    format!(
                        "spot {id} leaves {width} mm in a side at Z{top:.3}, and the {} round {hole} stands at Z{high:.3}: a spot starts from the side it is made in, so set its depth_z_mm to {:.3}",
                        if face.is_some() {
                            "part's face"
                        } else {
                            "stock"
                        },
                        op.depth_z_mm + high - top
                    )
                } else {
                    format!(
                        "spot {id}: how wide it is cannot be told from the stock round {hole}, which stands somewhere from Z{low:.3} to Z{high:.3}: give the job its finished part, whose face there says it (Job(part=...)), or cut the side in this setup before the spot"
                    )
                });
            }
        } else if let Some(stock) = stock {
            // The pilot is to be full below all of the stock round each hole.
            top = (drill.centers_mm.iter())
                .map(|c| round(stock, *c, d.radius)[0])
                .fold(f64::INFINITY, f64::min);
        }
    }
    let top = top;
    let mut first_angle = d.angle;
    let mut first_tip = d.tip;
    let mut pilot_index = None;
    let pilot = p.pilot.as_ref().map(|id| {
        let (i, op) = get(id)?;
        pilot_index = Some(i);
        let c = cone(m, op)?;
        let tol = drill.tolerance_mm.max(op.tolerance_mm);
        let shoulder = c.tip + c.radius / c.slope;
        if c.radius + 16. * tol >= d.radius || shoulder >= top - 16. * tol
            || c.tip + tol < d.tip || shoulder + tol < d.tip + c.radius / d.slope {
            return Err(format!("pilot {id} must have a smaller diameter, reach full diameter below the top, and stay inside the final drill's depth envelope"));
        }
        first_angle = first_angle.max(c.angle);
        first_tip = first_tip.max(c.tip);
        Ok(PilotReport { operation: id.clone(), diameter_mm: 2. * c.radius, full_diameter_depth_mm: top - shoulder, tip_z_mm: c.tip })
    }).transpose()?;
    let spot = p.spot.as_ref().map(|id| {
        let (i, op) = get(id)?;
        if pilot_index.is_some_and(|j| i >= j) { return Err("drilling preparation order must be spot, pilot, final drill".into()); }
        let c = cone(m, op)?;
        let requested = p.spot_diameter_mm.unwrap();
        let depth = top - c.tip;
        let diameter = 2. * depth * c.slope;
        if !requested.is_finite() || requested <= 16. * op.tolerance_mm || depth > c.radius / c.slope
            || (diameter - requested).abs() > op.tolerance_mm || c.tip < first_tip - drill.tolerance_mm {
            return Err(format!("spot {id} must stay on its conical point, match requested spot_diameter_mm within its tolerance, and not pass the final drill tip depth"));
        }
        // A sharper spot makes the following drill's outer edges engage first.
        // https://www.iscar.com/Catalogs/Publication/english_1/Drilling_Handbook/Drilling_Handbook_flipview/files/basic-html/page188.html
        if c.angle < first_angle { return Err(format!("spot {id} point angle must be at least every following drill point angle; select a compatible declared spot tool")); }
        Ok(SpotReport { operation: id.clone(), requested_diameter_mm: requested, diameter_mm: diameter, point_angle_deg: c.angle,
            tip_depth_mm: depth, chamfer_radial_width_mm: ((diameter - 2. * d.radius) / 2.).max(0.),
            chamfer_axial_depth_mm: (depth - d.radius / c.slope).max(0.) })
    }).transpose()?;
    Ok(Some(PreparationReport {
        spot,
        pilot,
        drill_diameter_mm: 2. * d.radius,
        drill_point_angle_deg: d.angle,
        holes: drill.centers_mm.len(),
        scope: "source-bound order and nominal conical geometry; ordinary stock, scene, material and posted-output checks remain authoritative; no rapid-entry credit",
    }))
}
