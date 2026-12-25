//! The part within the stock (#546): a milling or thermal setup whose
//! protected part (a surface `MaterialCheck` target) is not inside the
//! setup's stock is refused before any move is planned, with where and by
//! how much. Turning has the same rule (`turning::chucking::within_stock`,
//! #482).
//!
//! The usual cause is a person's slip on a later setup: the part's frame
//! (`placed`) does not match the frame the carried stock was turned into, or
//! the work zero is on the wrong corner. camlib would then machine the
//! declared part where the real material is not.
//!
//! What is refused is certain, never sampled:
//! - The part's surface mesh lies within `surface_error_mm` of the part's
//!   boundary (the target's own premise). A boundary point of a solid has
//!   part material arbitrarily close to it. So a facet point that lies more
//!   than the gouge tolerance plus the surface error inside a region where the
//!   stock certainly has no material proves part material where the stock
//!   has none. No closed or oriented part mesh is needed.
//! - Where the stock certainly has no material: outside its box; above a
//!   whole-cell declared stock's upper bound (`InitialStock`); and for a mesh
//!   stock (a closed, outward-oriented `StockMesh`, as a carried stock is),
//!   the stretches of each cell's column that no stock facet crosses inside
//!   the cell and that lie outside the solid. Such a stretch is all solid or
//!   all empty across the cell; which one is read from a vertical ray at the
//!   cell centre with exact orientation tests (simulation of simplicity: the
//!   point is moved by an infinitesimal (e, e^2), so it never lies on a
//!   projected edge and the crossing count of the closed mesh is exact).
//!
//! What is not seen: part material that lies wholly inside an empty stretch
//! of the stock with none of the part's surface in it (a void inside the
//! stock enclosed by the part's interior). A box or whole-cell stock has no
//! such void, and the stock a height-field setup leaves (`finished_mesh`) is
//! columns from its bottom up, whose empty stretches reach its box's faces.
use crate::{
    material::Definition,
    motion::Vec3,
    resources::check_memory,
    stock::{CancelSignal, HeightBounds, Signal, StockSpec},
    stock_mesh::{StockMesh, cell_edge, clip},
    stream::{RunStockSpec, StreamManifest},
    stream_verification::check_preparation,
};
use robust::{Coord, orient2d};

/// The stock a milling or thermal run starts from, with its grid; `None`
/// for turning and tri-dexel runs.
pub(crate) fn starting_stock(manifest: &StreamManifest) -> Option<(&StockSpec, Emptiness<'_>)> {
    match (&manifest.stock, &manifest.initial_stock) {
        (RunStockSpec::Height(spec), None) => Some((spec, Emptiness::Box)),
        (RunStockSpec::Height(spec), Some(initial)) => {
            Some((spec, Emptiness::Cells(&initial.bounds)))
        }
        (RunStockSpec::Mesh(spec), _) => Some((spec.grid(), Emptiness::Mesh(spec.mesh()))),
        _ => None,
    }
}

/// Each cell's stretches of column (open z ranges) where the stock
/// certainly has no material across the whole cell; `None` for a box stock,
/// which is material all through its box. Outside the box there is none.
pub(crate) fn stretches(
    spec: &StockSpec,
    stock: &Emptiness<'_>,
    cancel: &impl CancelSignal,
) -> Result<Option<Vec<Vec<[f64; 2]>>>, String> {
    Ok(match stock {
        Emptiness::Box => None,
        Emptiness::Cells(cells) => Some(
            cells
                .iter()
                .map(|c| vec![[c.upper_mm, f64::INFINITY]])
                .collect(),
        ),
        Emptiness::Mesh(mesh) => Some(mesh_emptiness(mesh, spec, cancel)?),
    })
}

/// The stock the run starts from, as far as certain emptiness goes.
pub(crate) enum Emptiness<'a> {
    /// The whole box is material.
    Box,
    /// Columns from the bottom: empty above each cell's upper bound.
    Cells(&'a [HeightBounds]),
    /// A closed mesh inside the box.
    Mesh(&'a StockMesh),
}

/// One place the part certainly leaves the stock.
struct Finding {
    /// The part's facet point, as a box `[x0, y0, x1, y1]` and its z range.
    xy: [f64; 4],
    z: [f64; 2],
    /// The stock's empty stretch there (z), or none (outside the box).
    empty: Option<[f64; 2]>,
}

/// What a run of `manifest` with all its checks refuses because of them before
/// its first move, for a caller that plans without them (posting, whose checks
/// are the posted program's): a starting stock or a verification configuration
/// that is not valid, checks that cannot be prepared, and a part outside its
/// stock (`check`, #546). In a run's order, so the same fault is named first.
/// The rest of the manifest is for the planning run to judge.
pub fn check_manifest(manifest: &StreamManifest, cancel: &impl CancelSignal) -> Result<(), String> {
    let cancel = &Signal(cancel);
    manifest.validate_starting_stock()?;
    manifest.validate_verification()?;
    check_preparation(manifest, cancel)?;
    check(manifest, cancel)
}

/// Refuse a run whose part does not lie within its stock (see the module
/// documentation). Runs without a surface material target, and turning and
/// tri-dexel runs, are not checked here.
pub(crate) fn check(manifest: &StreamManifest, cancel: &impl CancelSignal) -> Result<(), String> {
    let Some(config) = &manifest.verification else {
        return Ok(());
    };
    let Some((spec, stock)) = starting_stock(manifest) else {
        return Ok(());
    };
    let targets: Vec<_> = config
        .material
        .iter()
        .filter_map(|c| match &c.target {
            Definition::Surface(t) if !t.surface.triangles.is_empty() => Some((c, t)),
            _ => None,
        })
        .collect();
    if targets.is_empty() {
        return Ok(());
    }
    // Outside the box is checked for every stock; inside it, these stretches.
    let empty = stretches(spec, &stock, cancel)?;
    for (check, target) in targets {
        let triangles = &target.surface.triangles;
        let margin = check.options.gouge_tolerance() + target.surface.surface_error_mm;
        let found = part_outside(triangles, spec, empty.as_deref(), margin, cancel)?;
        if let Some((first, count)) = found {
            return Err(message(&target.id, triangles, spec, &first, count, margin));
        }
    }
    Ok(())
}

/// The part's facets against the stock: the first certain place it leaves
/// the stock (cells in order, outside the box first) and how many cells
/// (and facets outside the box) show it.
fn part_outside(
    triangles: &[[Vec3; 3]],
    spec: &StockSpec,
    empty: Option<&[Vec<[f64; 2]>]>,
    margin: f64,
    cancel: &impl CancelSignal,
) -> Result<Option<(Finding, usize)>, String> {
    let (nx, ny, step) = spec.grid()?;
    let arithmetic = arithmetic(spec, triangles);
    let m = margin + arithmetic;
    let (lo, hi) = (spec.min_mm, spec.max_mm);
    let mut first: Option<Finding> = None;
    let mut count = 0;
    // Outside the box: a vertex beyond it (a facet lies within its box iff
    // its vertices do).
    for (t, p) in triangles.iter().enumerate() {
        if t % 4096 == 0 && cancel.is_cancelled() {
            return Err("part-within-stock check cancelled".into());
        }
        if let Some(v) = p
            .iter()
            .find(|v| (0..3).any(|k| v[k] < lo[k] - m || v[k] > hi[k] + m))
        {
            count += 1;
            first.get_or_insert(Finding {
                xy: [v[0], v[1], v[0], v[1]],
                z: [v[2], v[2]],
                empty: None,
            });
        }
    }
    if first.is_some() {
        return Ok(first.map(|f| (f, count)));
    }
    let Some(empty) = empty else {
        return Ok(None);
    };
    if empty.len() != nx * ny {
        return Err(format!(
            "initial stock bounds length {} does not match stock grid {}",
            empty.len(),
            nx * ny
        ));
    }
    let mut flagged = vec![false; nx * ny];
    let mut found: Vec<(usize, Finding)> = vec![];
    let range = |k: usize, a: f64, b: f64, n: usize| {
        let i = ((a - lo[k]) / step[k]).floor() - 1.;
        let j = ((b - lo[k]) / step[k]).floor() + 1.;
        (i.max(0.) as usize, j.clamp(0., (n - 1) as f64) as usize)
    };
    for (t, p) in triangles.iter().enumerate() {
        if t % 1024 == 0 && cancel.is_cancelled() {
            return Err("part-within-stock check cancelled".into());
        }
        let a = [0, 1].map(|k| p.iter().map(|v| v[k]).fold(f64::INFINITY, f64::min));
        let b = [0, 1].map(|k| p.iter().map(|v| v[k]).fold(f64::NEG_INFINITY, f64::max));
        let (i0, i1) = range(0, a[0], b[0], nx);
        let (j0, j1) = range(1, a[1], b[1], ny);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = j * nx + i;
                let stretches = &empty[c];
                if stretches.is_empty() {
                    continue;
                }
                // The cell's interior, more than the margin from its sides.
                let rect = [
                    cell_edge(spec, [nx, ny], step, 0, i) + m,
                    cell_edge(spec, [nx, ny], step, 0, i + 1) - m,
                    cell_edge(spec, [nx, ny], step, 1, j) + m,
                    cell_edge(spec, [nx, ny], step, 1, j + 1) - m,
                ];
                if rect[0] >= rect[1] || rect[2] >= rect[3] {
                    continue;
                }
                let polygon = clip(*p, rect);
                if polygon.is_empty() {
                    continue;
                }
                // The facet over this part of the cell is one plane: its
                // heights fill [z0, z1] (rounded by at most `arithmetic`).
                let z0 = polygon.iter().map(|v| v[2]).fold(f64::INFINITY, f64::min);
                let z1 = polygon
                    .iter()
                    .map(|v| v[2])
                    .fold(f64::NEG_INFINITY, f64::max);
                for &[g0, g1] in stretches {
                    let (a, b) = (g0 + m, g1 - m);
                    if a < b && z0 + arithmetic < b && z1 - arithmetic > a {
                        if !flagged[c] {
                            flagged[c] = true;
                            found.push((
                                c,
                                Finding {
                                    xy: [rect[0] - m, rect[2] - m, rect[1] + m, rect[3] + m],
                                    z: [z0.max(a), z1.min(b)],
                                    empty: Some([g0, g1]),
                                },
                            ));
                        }
                        break;
                    }
                }
            }
        }
    }
    let count = found.len();
    Ok(found
        .into_iter()
        .min_by_key(|(c, _)| *c)
        .map(|(_, f)| (f, count)))
}

/// Rounding of interpolated heights and clipped coordinates.
fn arithmetic(spec: &StockSpec, triangles: &[[Vec3; 3]]) -> f64 {
    let magnitude = triangles
        .iter()
        .flatten()
        .flatten()
        .chain(spec.min_mm.iter())
        .chain(spec.max_mm.iter())
        .fold(1f64, |m, v| m.max(v.abs()));
    256. * f64::EPSILON * magnitude
}

/// Each cell's stretches of column (z ranges, open) where a closed stock
/// mesh certainly has no material across the whole cell, below and above
/// the mesh included.
fn mesh_emptiness(
    mesh: &StockMesh,
    spec: &StockSpec,
    cancel: &impl CancelSignal,
) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let (nx, ny, step) = spec.grid()?;
    let count = nx * ny;
    let vertices = mesh.vertices();
    let indices = mesh.indices();
    let triangle = |t: usize| indices[t].map(|i| vertices[i as usize]);
    let magnitude = vertices
        .iter()
        .flatten()
        .chain(spec.min_mm.iter())
        .chain(spec.max_mm.iter())
        .fold(1f64, |m, v| m.max(v.abs()));
    // Interpolated heights are widened by their rounding (horizontal facets
    // are exact), as `StockMesh::height_cells` does.
    let pad = 256. * f64::EPSILON * magnitude;
    let range = |k: usize, a: f64, b: f64, n: usize| {
        let i = ((a - spec.min_mm[k]) / step[k]).floor() - 1.;
        let j = ((b - spec.min_mm[k]) / step[k]).floor() + 1.;
        (i.max(0.) as usize, j.clamp(0., (n - 1) as f64) as usize)
    };
    // Per cell: the facets crossing its interior, with their height range.
    let mut crossing: Vec<Vec<(u32, [f64; 2])>> = vec![vec![]; count];
    let mut entries: u128 = 0;
    for t in 0..indices.len() {
        if t % 1024 == 0 && cancel.is_cancelled() {
            return Err("part-within-stock check cancelled".into());
        }
        let p = triangle(t);
        let flat = p[0][2] == p[1][2] && p[1][2] == p[2][2];
        let widen = if flat { 0. } else { pad };
        let a = [0, 1].map(|k| p.iter().map(|v| v[k]).fold(f64::INFINITY, f64::min));
        let b = [0, 1].map(|k| p.iter().map(|v| v[k]).fold(f64::NEG_INFINITY, f64::max));
        let (i0, i1) = range(0, a[0], b[0], nx);
        let (j0, j1) = range(1, a[1], b[1], ny);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let rect = [
                    cell_edge(spec, [nx, ny], step, 0, i),
                    cell_edge(spec, [nx, ny], step, 0, i + 1),
                    cell_edge(spec, [nx, ny], step, 1, j),
                    cell_edge(spec, [nx, ny], step, 1, j + 1),
                ];
                let polygon = clip(p, rect);
                if polygon.is_empty() {
                    continue;
                }
                // A facet meeting the cell only along one of its sides does
                // not cross its interior.
                if (0..4).any(|s| polygon.iter().all(|v| v[s / 2] == rect[s])) {
                    continue;
                }
                let z0 = polygon.iter().map(|v| v[2]).fold(f64::INFINITY, f64::min);
                let z1 = polygon
                    .iter()
                    .map(|v| v[2])
                    .fold(f64::NEG_INFINITY, f64::max);
                entries += 1;
                if entries.is_multiple_of(65536) {
                    check_memory(entries * 32, "part-within-stock check")?;
                }
                crossing[j * nx + i].push((t as u32, [z0 - widen, z1 + widen]));
            }
        }
    }
    let mut empty = Vec::with_capacity(count);
    for (c, facets) in crossing.iter().enumerate() {
        if c % 4096 == 0 && cancel.is_cancelled() {
            return Err("part-within-stock check cancelled".into());
        }
        let (i, j) = (c % nx, c / nx);
        let centre = [
            (cell_edge(spec, [nx, ny], step, 0, i) + cell_edge(spec, [nx, ny], step, 0, i + 1))
                / 2.,
            (cell_edge(spec, [nx, ny], step, 1, j) + cell_edge(spec, [nx, ny], step, 1, j + 1))
                / 2.,
        ];
        let mut bands: Vec<[f64; 2]> = facets.iter().map(|f| f.1).collect();
        bands.sort_by(|a, b| a[0].total_cmp(&b[0]));
        // The column's stretches between the bands, ends included.
        let mut stretches = vec![];
        let mut below = f64::NEG_INFINITY;
        let mut merged: Vec<[f64; 2]> = vec![];
        for b in bands {
            match merged.last_mut() {
                Some(last) if b[0] <= last[1] => last[1] = last[1].max(b[1]),
                _ => merged.push(b),
            }
        }
        for b in &merged {
            stretches.push([below, b[0]]);
            below = b[1];
        }
        stretches.push([below, f64::INFINITY]);
        let mut cell = vec![];
        for s in stretches {
            if s[0] >= s[1] {
                continue;
            }
            if s[0] == f64::NEG_INFINITY || s[1] == f64::INFINITY {
                // Below or above every facet over the cell: outside.
                cell.push(s);
                continue;
            }
            let z = (s[0] + s[1]) / 2.;
            let above = facets
                .iter()
                .filter(|(t, _)| {
                    let p = triangle(*t as usize);
                    covers(p, centre) && height_at(p, centre) > z
                })
                .count();
            if above % 2 == 0 {
                cell.push(s);
            }
        }
        empty.push(cell);
    }
    Ok(empty)
}

/// The sign of `orient2d(a, b, q)` for `q` moved from `c` by an
/// infinitesimal (e, e^2): never zero for a proper edge.
fn side(a: Vec3, b: Vec3, c: [f64; 2]) -> f64 {
    let exact = orient2d(
        Coord { x: a[0], y: a[1] },
        Coord { x: b[0], y: b[1] },
        Coord { x: c[0], y: c[1] },
    );
    if exact != 0. {
        exact.signum()
    } else if b[1] != a[1] {
        // d/de of (bx - ax)(qy - ay) - (by - ay)(qx - ax).
        -(b[1] - a[1]).signum()
    } else {
        (b[0] - a[0]).signum()
    }
}

/// Whether the perturbed point (`side`) lies inside the facet's projection.
/// A vertical facet (no projected area) never contains it.
fn covers(p: [Vec3; 3], c: [f64; 2]) -> bool {
    let area = orient2d(
        Coord {
            x: p[0][0],
            y: p[0][1],
        },
        Coord {
            x: p[1][0],
            y: p[1][1],
        },
        Coord {
            x: p[2][0],
            y: p[2][1],
        },
    );
    if area == 0. {
        return false;
    }
    let s = area.signum();
    (0..3).all(|k| side(p[k], p[(k + 1) % 3], c) == s)
}

/// The height of a facet's plane over `c`.
fn height_at(p: [Vec3; 3], c: [f64; 2]) -> f64 {
    let d = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let e = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let area = d[0] * e[1] - e[0] * d[1];
    let gx = (d[2] * e[1] - e[2] * d[1]) / area;
    let gy = (d[0] * e[2] - e[0] * d[2]) / area;
    p[0][2] + gx * (c[0] - p[0][0]) + gy * (c[1] - p[0][1])
}

fn mm(v: f64) -> String {
    let r = (v * 1000.).round() / 1000.;
    format!("{}", if r == 0. { 0. } else { r })
}

/// The refusal: where the part leaves the stock, by how much, and what to
/// check.
fn message(
    id: &str,
    triangles: &[[Vec3; 3]],
    spec: &StockSpec,
    first: &Finding,
    count: usize,
    margin: f64,
) -> String {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in triangles.iter().flatten() {
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    let span = |a: [f64; 3], b: [f64; 3]| {
        format!(
            "X {}..{}, Y {}..{}, Z {}..{}",
            mm(a[0]),
            mm(b[0]),
            mm(a[1]),
            mm(b[1]),
            mm(a[2]),
            mm(b[2])
        )
    };
    let fix = "the part must lie within the stock: check the part's placement (its frame, e.g. placed(...)) against the stock's (the transform that turned or moved the carried stock, and the work zero's corner), or use stock that contains the part";
    match first.empty {
        None => {
            let names = ["X", "Y", "Z"];
            let past: Vec<String> = (0..3)
                .flat_map(|k| {
                    [
                        (spec.min_mm[k] - lo[k] > margin).then(|| {
                            format!(
                                "{} mm past its -{} side",
                                mm(spec.min_mm[k] - lo[k]),
                                names[k]
                            )
                        }),
                        (hi[k] - spec.max_mm[k] > margin).then(|| {
                            format!(
                                "{} mm past its +{} side",
                                mm(hi[k] - spec.max_mm[k]),
                                names[k]
                            )
                        }),
                    ]
                })
                .flatten()
                .collect();
            format!(
                "part '{id}' does not lie within the stock: the part reaches {}, the stock {}; the part is {} (first at X {} Y {} Z {}, on {count} facet(s)): {fix}",
                span(lo, hi),
                span(spec.min_mm, spec.max_mm),
                past.join(" and "),
                mm(first.xy[0]),
                mm(first.xy[1]),
                mm(first.z[0]),
            )
        }
        Some([g0, g1]) => {
            let stretch = match (g0 == f64::NEG_INFINITY, g1 == f64::INFINITY) {
                (true, _) => format!("below Z {}", mm(g1)),
                (_, true) => format!("above Z {}", mm(g0)),
                _ => format!("from Z {} to Z {}", mm(g0), mm(g1)),
            };
            format!(
                "part '{id}' does not lie within the stock: over X {}..{} Y {}..{} the part's surface is at Z {}, where the stock has no material {stretch} (a hole, cavity or step of the stock where the part is solid; {count} cell(s) of {} mm like it); the part reaches {}, the stock {}: {fix}",
                mm(first.xy[0]),
                mm(first.xy[2]),
                mm(first.xy[1]),
                mm(first.xy[3]),
                if mm(first.z[0]) == mm(first.z[1]) {
                    mm(first.z[0])
                } else {
                    format!("{}..{}", mm(first.z[0]), mm(first.z[1]))
                },
                mm(spec.cell_size_mm),
                span(lo, hi),
                span(spec.min_mm, spec.max_mm),
            )
        }
    }
}

#[cfg(test)]
#[path = "part_in_stock_tests.rs"]
mod tests;
