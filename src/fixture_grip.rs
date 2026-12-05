//! A fixture declared to touch the stock does touch it (#547).
//!
//! A machine model's allowed contact between a body and `@stock` (a vise's
//! jaws "clamp the stock", a strap clamp "holds the stock down") lets that
//! body touch the stock without a finding. It also states a fact about the
//! setup: the body holds the stock. When the stock as the setup starts has
//! no material next to the body at all (a jaw closing on a face an earlier
//! setup cut away, a clamp over a pocket), the part is not held where the
//! program says it is, and nothing else would notice: the stock-contact
//! check is skipped for that body exactly because the contact is allowed.
//!
//! What is refused is certain: no stock material within the machine check's
//! tolerance of the body's bounding box. The stock's possible material is
//! read as the part-within-stock check reads its certain emptiness
//! (`crate::part_in_stock::StockEmptiness`): the whole box, a whole-cell
//! stock's columns up to their upper bounds, or a mesh stock's columns less
//! the stretches no facet crosses that lie outside the solid. A body that
//! may touch some stock is not refused, however little: how much of a
//! jaw's face must grip is the shop's call, not a number camlib can supply.
//!
//! Only bodies mounted with the workpiece (`Mount::Workpiece`, declared in
//! work coordinates, as fixtures are) are checked; a machine body's contact
//! with the stock depends on axis positions.
use crate::{
    machine::{Model, Mount, Solid},
    motion::Vec3,
    part_in_stock::{starting_stock, stretches},
    stock::{CancelSignal, StockSpec},
    stock_mesh::cell_edge,
    stream::StreamManifest,
};

/// A declared stock contact that meets no stock: the body, the reason the
/// contact was declared with, and what the refusal says.
pub(crate) struct NoGrip {
    pub body: String,
    pub detail: String,
}

/// The stock's material over one cell as closed z ranges: the box's height
/// less the cell's certainly empty stretches.
fn material(z: [f64; 2], empty: Option<&[[f64; 2]]>) -> Vec<[f64; 2]> {
    let mut out = vec![z];
    for &[a, b] in empty.unwrap_or(&[]) {
        out = out
            .into_iter()
            .flat_map(|[lo, hi]| {
                // An open stretch (a, b) taken out of [lo, hi].
                if b <= lo || a >= hi {
                    return vec![[lo, hi]];
                }
                let mut keep = vec![];
                if lo <= a {
                    keep.push([lo, a]);
                }
                if b <= hi {
                    keep.push([b, hi]);
                }
                keep
            })
            .collect();
    }
    out
}

/// A solid's bounding box.
fn bounds(solid: &Solid) -> [Vec3; 2] {
    match solid {
        Solid::Box { min_mm, max_mm } => [*min_mm, *max_mm],
        Solid::ConvexMesh { vertices_mm, .. } => {
            let mut b = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
            for v in vertices_mm {
                for k in 0..3 {
                    b[0][k] = b[0][k].min(v[k]);
                    b[1][k] = b[1][k].max(v[k]);
                }
            }
            b
        }
    }
}

fn mm(v: f64) -> String {
    let r = (v * 1000.).round() / 1000.;
    format!("{}", if r == 0. { 0. } else { r })
}

/// Every workpiece-mounted body declared to touch `@stock` that the run's
/// starting stock certainly does not reach within the machine check's
/// tolerance. Turning and tri-dexel runs are not checked here.
pub(crate) fn check(
    model: &Model,
    manifest: &StreamManifest,
    cancel: &impl CancelSignal,
) -> Result<Vec<NoGrip>, String> {
    let declared: Vec<(&str, &str)> = model
        .allowed_contacts
        .iter()
        .filter_map(|a| match [a.bodies[0].as_str(), a.bodies[1].as_str()] {
            ["@stock", body] | [body, "@stock"] => Some((body, a.reason.as_str())),
            _ => None,
        })
        .collect();
    if declared.is_empty() {
        return Ok(vec![]);
    }
    let Some((spec, stock)) = starting_stock(manifest) else {
        return Ok(vec![]);
    };
    let empty = stretches(spec, &stock, cancel)?;
    let tol = model.options.tolerance_mm;
    let mut out = vec![];
    for (id, reason) in declared {
        let Some(body) = model
            .bodies
            .iter()
            .find(|b| b.id == id && b.mount == Mount::Workpiece)
        else {
            continue;
        };
        let solids: Vec<&Solid> = body
            .solids
            .iter()
            .chain(body.indexed_solids.values().flatten())
            .collect();
        let mut beside: Option<[f64; 2]> = None;
        let mut reached = false;
        for solid in solids {
            let [lo, hi] = bounds(solid);
            let lo = lo.map(|v| v - tol);
            let hi = hi.map(|v| v + tol);
            let (touch, near) = reaches(spec, empty.as_deref(), [lo, hi], cancel)?;
            reached |= touch;
            if let Some([a, b]) = near {
                beside = Some(beside.map_or([a, b], |[c, d]| [c.min(a), d.max(b)]));
            }
        }
        if reached {
            continue;
        }
        let [lo, hi] = body
            .solids
            .iter()
            .chain(body.indexed_solids.values().flatten())
            .map(bounds)
            .fold(
                [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]],
                |[a, b], [c, d]| {
                    [
                        std::array::from_fn(|k| a[k].min(c[k])),
                        std::array::from_fn(|k| b[k].max(d[k])),
                    ]
                },
            );
        let there = match beside {
            Some([a, b]) => format!(
                "the stock beside it has material only from Z {} to Z {}",
                mm(a),
                mm(b)
            ),
            None => "there is no stock beside it at all".into(),
        };
        out.push(NoGrip {
            body: id.to_string(),
            detail: format!(
                "{id} is declared to touch the stock ('{reason}'), but as the setup starts it meets no stock: 0 mm² of it is within {tol} mm of the stock (the machine check's tolerance). It spans X {}..{} Y {}..{} Z {}..{}, and {there}. The part would not be held there: grip another pair of faces, set the stock lower in the jaws (or the clamp where there is stock), or cut that feature in a later setup",
                mm(lo[0]),
                mm(hi[0]),
                mm(lo[1]),
                mm(hi[1]),
                mm(lo[2]),
                mm(hi[2]),
            ),
        });
    }
    Ok(out)
}

/// Whether the stock may have material inside the box `b` (the body's
/// bounds grown by the tolerance), and the z span of the material in the
/// cells under it (any height), for the refusal.
fn reaches(
    spec: &StockSpec,
    empty: Option<&[Vec<[f64; 2]>]>,
    b: [Vec3; 2],
    cancel: &impl CancelSignal,
) -> Result<(bool, Option<[f64; 2]>), String> {
    let (nx, ny, step) = spec.grid()?;
    let (lo, hi) = (spec.min_mm, spec.max_mm);
    if b[1][0] < lo[0] || b[0][0] > hi[0] || b[1][1] < lo[1] || b[0][1] > hi[1] {
        return Ok((false, None));
    }
    // Cells whose closed rectangle meets the box's (one more each side for
    // rounding; each is tested exactly below).
    let range = |k: usize, a: f64, c: f64, n: usize| {
        let i = ((a - lo[k]) / step[k]).floor() - 1.;
        let j = ((c - lo[k]) / step[k]).floor() + 1.;
        (i.max(0.) as usize, j.clamp(0., (n - 1) as f64) as usize)
    };
    let (i0, i1) = range(0, b[0][0], b[1][0], nx);
    let (j0, j1) = range(1, b[0][1], b[1][1], ny);
    let mut near: Option<[f64; 2]> = None;
    for j in j0..=j1 {
        if cancel.is_cancelled() {
            return Err("fixture grip check cancelled".into());
        }
        for i in i0..=i1 {
            let rect = [
                cell_edge(spec, [nx, ny], step, 0, i),
                cell_edge(spec, [nx, ny], step, 0, i + 1),
                cell_edge(spec, [nx, ny], step, 1, j),
                cell_edge(spec, [nx, ny], step, 1, j + 1),
            ];
            if rect[1] < b[0][0] || rect[0] > b[1][0] || rect[3] < b[0][1] || rect[2] > b[1][1] {
                continue;
            }
            let ranges = material([lo[2], hi[2]], empty.map(|e| e[j * nx + i].as_slice()));
            for [a, c] in ranges {
                near = Some(near.map_or([a, c], |[x, y]| [x.min(a), y.max(c)]));
                if a <= b[1][2] && c >= b[0][2] {
                    return Ok((true, near));
                }
            }
        }
    }
    Ok((false, near))
}

#[cfg(test)]
#[path = "fixture_grip_tests.rs"]
mod tests;
