//! What tri-dexel stock starts as: the whole stock box, a round bar, or any
//! closed mesh (a casting, a forging, a pre-machined blank). Each ray's bounds
//! are the solid's own over the ray's whole cross-section, clipped to the box:
//! possible material contains the solid, and certain material lies inside it.
use super::{DexelGrid, DexelStockSpec, Ray, Spans, intersect, material};
use crate::{motion::Vec3, stock::CancelSignal, stock_mesh::StockMesh};
use serde::{Deserialize, Serialize};

/// A direction of the stock's own coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BarAxis {
    X,
    Y,
    Z,
}

/// The material inside the stock box before the first cut.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum DexelBlank {
    /// A cylinder about `axis` through `point_mm`, as long as the box and cut
    /// by it.
    RoundBar {
        axis: BarAxis,
        point_mm: Vec3,
        radius_mm: f64,
    },
    /// A closed solid inside the box, taken as it is.
    Mesh { mesh: StockMesh },
}

impl DexelBlank {
    pub(super) fn validate(&self, spec: &DexelStockSpec) -> Result<(), String> {
        match self {
            Self::RoundBar {
                axis,
                point_mm,
                radius_mm,
            } => {
                if !point_mm.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
                    || !(radius_mm.is_finite() && (1e-6..=1e6).contains(radius_mm))
                {
                    return Err(
                        "a round bar needs a finite point on its axis and a positive radius".into(),
                    );
                }
                // The box's nearest place to the axis, across it.
                let [u, v] = DexelGrid::cross(*axis as usize);
                let off = [u, v].map(|k| {
                    (spec.min_mm[k] - point_mm[k])
                        .max(point_mm[k] - spec.max_mm[k])
                        .max(0.)
                });
                if metallic::hypot(off[0], off[1]) >= *radius_mm {
                    return Err("the round bar lies outside the stock box".into());
                }
            }
            Self::Mesh { mesh } => {
                let [lo, hi] = mesh.bounds();
                if (0..3).any(|k| lo[k] < spec.min_mm[k] || hi[k] > spec.max_mm[k]) {
                    return Err(format!(
                        "stock mesh (from {lo:?} to {hi:?}) extends outside the stock box (from {:?} to {:?}); make the box contain the mesh, e.g. its bounds",
                        spec.min_mm, spec.max_mm
                    ));
                }
            }
        }
        Ok(())
    }

    /// The rays of this solid in the box.
    pub(super) fn rays(
        &self,
        spec: &DexelStockSpec,
        grid: DexelGrid,
        cancel: &impl CancelSignal,
    ) -> Result<[Vec<Ray>; 3], String> {
        let mut out: [Vec<Ray>; 3] = Default::default();
        for (a, list) in out.iter_mut().enumerate() {
            let whole = [[spec.min_mm[a], spec.max_mm[a]]];
            *list = match self {
                Self::RoundBar {
                    axis,
                    point_mm,
                    radius_mm,
                } => {
                    let [u, v] = DexelGrid::cross(a);
                    let mut list = Vec::with_capacity(grid.rays(a));
                    for index in 0..grid.rays(a) {
                        if index % 65536 == 0 && cancel.is_cancelled() {
                            return Err("round bar stock cancelled".into());
                        }
                        let (iu, iv) = (index % grid.cells[u], index / grid.cells[u]);
                        let cell = [(u, iu), (v, iv)].map(|(k, i)| (k, spec.cell_span(grid, k, i)));
                        let [possible, certain] =
                            bar_spans(a, *axis as usize, *point_mm, *radius_mm, cell, whole[0]);
                        list.push(Ray { possible, certain });
                    }
                    list
                }
                Self::Mesh { mesh } => {
                    let triangles: Vec<[Vec3; 3]> = mesh
                        .indices()
                        .iter()
                        .map(|t| t.map(|i| mesh.vertices()[i as usize]))
                        .collect();
                    material::solid_rays(spec, grid, a, &triangles, cancel)?
                        .into_iter()
                        .map(|[certain, possible]| {
                            let possible = intersect(&possible, &whole);
                            Ray {
                                certain: Spans::from_vec(intersect(&certain, &possible)),
                                possible: Spans::from_vec(possible),
                            }
                        })
                        .collect()
                }
            };
        }
        Ok(out)
    }
}

/// What a bar holds of a ray along `a` whose cross-section is `cell` (each
/// direction across the ray and its stretch): [possible, certain].
fn bar_spans(
    a: usize,
    axis: usize,
    point: Vec3,
    radius: f64,
    cell: [(usize, [f64; 2]); 2],
    whole: [f64; 2],
) -> [Spans; 2] {
    // Room for the rounding of the roots below.
    let grain = 8. * f64::EPSILON * (radius + point[a].abs() + 1.);
    // The cross-section's nearest and farthest distance from the axis, across
    // both the bar and the ray.
    let (mut near, mut far) = (0f64, 0f64);
    for (k, [lo, hi]) in cell {
        if k != axis {
            let (lo, hi) = (lo - point[k], hi - point[k]);
            near = metallic::hypot(near, lo.max(-hi).max(0.));
            far = metallic::hypot(far, lo.abs().max(hi.abs()));
        }
    }
    // So the root of what is left near the skin is off to the safe side.
    let (near, far) = (
        near * (1. - 4. * f64::EPSILON),
        far * (1. + 4. * f64::EPSILON),
    );
    let span = |half: f64| {
        let s = [
            (point[a] - half).max(whole[0]),
            (point[a] + half).min(whole[1]),
        ];
        if half > 0. && s[0] < s[1] {
            Spans::One(s)
        } else {
            Spans::Empty
        }
    };
    if a == axis {
        let all = |inside: bool| {
            if inside {
                Spans::One(whole)
            } else {
                Spans::Empty
            }
        };
        return [all(near < radius), all(far <= radius)];
    }
    let half = |d: f64| ((radius - d) * (radius + d)).max(0.).sqrt();
    let possible = span(if near < radius {
        half(near) + grain
    } else {
        0.
    });
    [possible, span(half(far) - grain)]
}
