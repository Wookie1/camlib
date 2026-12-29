//! The stock's heights seen from a setup (docs/multi-axis.md, 6.1).
//!
//! Every possible span of a ray is a box (its cell times the span), and the
//! boxes of any one grid hold all the material. So the highest a grid's boxes
//! reach inside a setup's column (a cell of its grid, along its Z) bounds
//! the material there, and so does the least of the three grids' values.
//!
//! A box meets a column where all three stock coordinates agree. Each of
//! them alone gives a range of heights in the column, the cell's own width
//! allowed for; where the three ranges overlap holds every common point, so
//! its top is a bound. It is exact when the setup's axes are the stock's, and
//! high by no more than a box rises across one cell otherwise.
use super::{DexelGrid, DexelStock};
use crate::{
    motion::{Vec3, WorkFrame},
    stock::{CancelSignal, HeightBounds, Stock, StockSpec, cancelled},
};

/// Numeric safety: a direction with a smaller part along a stock axis is
/// square to it, and boxes that share a narrower strip with a column (mm)
/// only touch it. Far below any cell, far above the rounding of coordinates
/// within ±1e6 mm.
const SQUARE: f64 = 1e-12;
const TOUCH_MM: f64 = 1e-9;

/// The columns of a setup in the stock's coordinates: the point at `c + z w`
/// of a column, and how far the column reaches either side of it along each
/// stock axis.
struct Columns {
    w: Vec3,
    side: Vec3,
}
impl Columns {
    /// The heights at which a column centred on `c` has stock coordinate `k`
    /// in [lo, hi] somewhere in its width.
    fn heights(&self, c: &Vec3, k: usize, lo: f64, hi: f64) -> Option<[f64; 2]> {
        let (w, s) = (self.w[k], self.side[k]);
        if w.abs() < SQUARE {
            return (hi.min(c[k] + s) - lo.max(c[k] - s) > TOUCH_MM)
                .then_some([f64::NEG_INFINITY, f64::INFINITY]);
        }
        let (a, b) = ((lo - s - c[k]) / w, (hi + s - c[k]) / w);
        Some([a.min(b), a.max(b)])
    }
}
fn common(a: [f64; 2], b: [f64; 2]) -> Option<[f64; 2]> {
    let both = [a[0].max(b[0]), a[1].min(b[1])];
    (both[0] <= both[1]).then_some(both)
}

impl DexelStock {
    /// The cells along `k` that [lo, hi] meets.
    fn cells_along(&self, k: usize, lo: f64, hi: f64) -> Option<[usize; 2]> {
        let (from, to) = (self.spec.min_mm[k], self.spec.max_mm[k]);
        if hi - from <= TOUCH_MM || to - lo <= TOUCH_MM {
            return None;
        }
        let cell = |x: f64| {
            ((x - from) / self.grid.step_mm[k])
                .floor()
                .clamp(0., (self.grid.cells[k] - 1) as f64) as usize
        };
        Some([cell(lo + TOUCH_MM), cell(hi - TOUCH_MM)])
    }

    /// The highest possible material of grid `a` in the column centred on
    /// `c`; none: the column is empty.
    fn column_top(&self, columns: &Columns, a: usize, c: &Vec3) -> Option<f64> {
        let [u, v] = DexelGrid::cross(a);
        // Walk down the column along the cross axis it crosses fastest: once
        // a cell's own top is below what is found, so is all that follows.
        let pace = |k: usize| columns.w[k].abs() / self.grid.step_mm[k];
        let (p, q) = if pace(u) >= pace(v) { (u, v) } else { (v, u) };
        let mut range = [f64::NEG_INFINITY, f64::INFINITY];
        for k in [a, p, q] {
            let span = columns.heights(c, k, self.spec.min_mm[k], self.spec.max_mm[k])?;
            range = common(range, span)?;
        }
        let across = |k: usize, range: [f64; 2]| {
            let side = columns.side[k] + TOUCH_MM;
            if columns.w[k].abs() < SQUARE {
                return self.cells_along(k, c[k] - side, c[k] + side);
            }
            let (x, y) = (
                c[k] + columns.w[k] * range[0],
                c[k] + columns.w[k] * range[1],
            );
            self.cells_along(k, x.min(y) - side, x.max(y) + side)
        };
        let [first, last] = across(p, range)?;
        let mut top: Option<f64> = None;
        for step in 0..=last - first {
            let ip = if columns.w[p] > 0. {
                last - step
            } else {
                first + step
            };
            let Some(of_p) = columns
                .heights(c, p, self.cell_bound(p, ip), self.cell_bound(p, ip + 1))
                .and_then(|s| common(range, s))
            else {
                continue;
            };
            if top.is_some_and(|t| t >= of_p[1]) {
                if columns.w[p].abs() < SQUARE {
                    continue;
                }
                break;
            }
            let Some([from, to]) = across(q, of_p) else {
                continue;
            };
            for iq in from..=to {
                let Some(of_q) = columns
                    .heights(c, q, self.cell_bound(q, iq), self.cell_bound(q, iq + 1))
                    .and_then(|s| common(of_p, s))
                else {
                    continue;
                };
                if top.is_some_and(|t| t >= of_q[1]) {
                    continue;
                }
                let (iu, iv) = if p == u { (ip, iq) } else { (iq, ip) };
                let spans = self.rays[a][iv * self.grid.cells[u] + iu]
                    .possible
                    .as_slice();
                let reach = |s: &[f64; 2]| {
                    columns
                        .heights(c, a, s[0], s[1])
                        .and_then(|s| common(of_q, s))
                        .map(|s| s[1])
                };
                // The first span met from above is the highest.
                let found = if columns.w[a] >= 0. {
                    spans.iter().rev().find_map(reach)
                } else {
                    spans.iter().find_map(reach)
                };
                if let Some(z) = found {
                    top = Some(top.map_or(z, |t| t.max(z)));
                }
            }
        }
        top
    }

    /// The height from which down to `bottom` a column that runs along the
    /// rays of grid `a` is certain material over its whole width.
    fn column_solid(&self, columns: &Columns, a: usize, c: &Vec3, bottom: f64) -> Option<f64> {
        let [u, v] = DexelGrid::cross(a);
        let mut range = [[0usize; 2]; 2];
        for (cells, k) in range.iter_mut().zip([u, v]) {
            let (lo, hi) = (c[k] - columns.side[k], c[k] + columns.side[k]);
            if lo < self.spec.min_mm[k] - TOUCH_MM || hi > self.spec.max_mm[k] + TOUCH_MM {
                return None;
            }
            *cells = self.cells_along(k, lo, hi)?;
        }
        let mut solid = f64::INFINITY;
        for iv in range[1][0]..=range[1][1] {
            for iu in range[0][0]..=range[0][1] {
                let spans = self.rays[a][iv * self.grid.cells[u] + iu]
                    .certain
                    .as_slice();
                let up = columns.w[a] > 0.;
                let lowest = if up { spans.first() } else { spans.last() };
                let [lo, hi] = *lowest?;
                let [from, to] = columns.heights(c, a, lo, hi)?;
                if from > bottom + TOUCH_MM {
                    return None;
                }
                solid = solid.min(to);
            }
        }
        Some(solid)
    }

    /// The highest certain material whose place, seen along the setup's Z, is
    /// within `radius` of `at`: all the stock there is no lower. A certain
    /// span is solid over its ray's whole cell, so the corner of that box
    /// farthest along Z is material. Of a side cut square to Z those corners
    /// lie on it, however the rays run.
    pub(crate) fn certain_top(&self, frame: &WorkFrame, at: [f64; 2], radius: f64) -> Option<f64> {
        let dot = |a: Vec3, b: Vec3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let mut top: Option<f64> = None;
        for a in 0..3 {
            let [u, v] = DexelGrid::cross(a);
            for (index, ray) in self.rays[a].iter().enumerate() {
                let (iu, iv) = (index % self.grid.cells[u], index / self.grid.cells[u]);
                for span in ray.certain.as_slice() {
                    let mut corner = [0.; 3];
                    for (k, [lo, hi]) in [
                        (u, [self.cell_bound(u, iu), self.cell_bound(u, iu + 1)]),
                        (v, [self.cell_bound(v, iv), self.cell_bound(v, iv + 1)]),
                        (a, *span),
                    ] {
                        corner[k] = if frame.z[k] >= 0. { hi } else { lo } - frame.origin_mm[k];
                    }
                    let z = dot(frame.z, corner);
                    if top.is_none_or(|t| z > t)
                        && (dot(frame.x, corner) - at[0]).hypot(dot(frame.y, corner) - at[1])
                            <= radius
                    {
                        top = Some(z);
                    }
                }
            }
        }
        top
    }

    /// The stock as a height field over a setup's grid: `spec` is the setup's
    /// box in its own coordinates, `frame` places the setup in the stock's.
    ///
    /// The upper bound holds all the material in each column. The lower bound
    /// claims certain material only where the setup's Z is a stock axis, and
    /// is the bottom of `spec` otherwise, which claims nothing. Stock outside
    /// the grid's footprint is not shown; stock above its top is refused.
    pub fn setup_view(
        &self,
        spec: &StockSpec,
        frame: &WorkFrame,
        cancel: &impl CancelSignal,
    ) -> Result<Stock, String> {
        cancelled(cancel)?;
        frame.validate()?;
        let (nx, ny, step) = spec.grid()?;
        crate::resources::check_memory(
            (nx * ny) as u128 * 2 * std::mem::size_of::<HeightBounds>() as u128,
            "setup height view",
        )?;
        let columns = Columns {
            w: frame.z,
            side: std::array::from_fn(|k| {
                step[0] / 2. * frame.x[k].abs() + step[1] / 2. * frame.y[k].abs()
            }),
        };
        let along = (0..3).find(|k| {
            frame.z[*k].abs() > 0.5 && (0..3).all(|o| o == *k || frame.z[o].abs() < SQUARE)
        });
        let highest = self.setup_box(frame, None).max_mm[2];
        let bottom = spec.min_mm[2];
        let mut cells = Vec::with_capacity(nx * ny);
        for j in 0..ny {
            cancelled(cancel)?;
            for i in 0..nx {
                let c = frame.to_design([
                    spec.min_mm[0] + (i as f64 + 0.5) * step[0],
                    spec.min_mm[1] + (j as f64 + 0.5) * step[1],
                    0.,
                ]);
                let mut top = highest;
                for a in 0..3 {
                    top = top.min(
                        self.column_top(&columns, a, &c)
                            .unwrap_or(f64::NEG_INFINITY),
                    );
                    if top <= bottom {
                        break;
                    }
                }
                if top > spec.max_mm[2] + TOUCH_MM {
                    return Err(format!(
                        "the setup's stock box ends at Z {:.4} mm, but stock may reach Z {top:.4} mm in it; raise the top of the box to hold the stock",
                        spec.max_mm[2]
                    ));
                }
                let upper_mm = top.clamp(bottom, spec.max_mm[2]);
                let lower_mm = along
                    .and_then(|a| self.column_solid(&columns, a, &c, bottom))
                    .map_or(bottom, |z| z.clamp(bottom, upper_mm));
                cells.push(HeightBounds { lower_mm, upper_mm });
            }
        }
        cancelled(cancel)?;
        Stock::from_initial_cells(spec.clone(), cells)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dexel::{DexelModel, DexelStockSpec};

    /// The top of a tilted, uncut box: the least of the planes of the faces
    /// that look up, taken at the point of the column where it is highest.
    #[test]
    fn a_tilted_box_is_bounded_and_close() {
        let stock = DexelStock::new(DexelStockSpec {
            version: 1,
            units: "mm".into(),
            model: DexelModel::TriDexel,
            min_mm: [0.; 3],
            max_mm: [8., 6., 4.],
            cell_size_mm: 0.25,
            max_rays: 100_000,
            max_intervals: 1_000_000,
            blank: None,
        })
        .unwrap();
        // Turned about X by the angle of the 3-4-5 triangle.
        let frame = WorkFrame {
            origin_mm: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 0.8, 0.6],
            z: [0., -0.6, 0.8],
        };
        let spec = stock.setup_box(&frame, Some(0.25));
        let view = stock
            .setup_view(&spec, &frame, &crate::stock::NEVER)
            .unwrap();
        let [nx, ny] = view.dimensions();
        let step = view.cell_widths_mm();
        let mut seen = 0;
        for j in 0..ny {
            for i in 0..nx {
                let y = spec.min_mm[1] + (j as f64 + 0.5) * step[1];
                // In the stock: Y = 0.8 y - 0.6 z, Z = 0.6 y + 0.8 z.
                // Z = 4 gives z = 5 - 0.75 y; Y = 0 gives z = 4 y / 3.
                let top = (5. - 0.75 * y).min(4. * y / 3.);
                // The box is there at all: Y <= 6 and Z >= 0 at some z below.
                let low = ((0.8 * y - 6.) / 0.6).max(-0.75 * y);
                if low > top {
                    continue;
                }
                seen += 1;
                let upper = view.cells()[j * nx + i].upper_mm;
                assert!(upper >= top - 1e-9, "{i} {j}: {upper} below {top}");
                // Half a setup cell on the steeper slope: 0.125 * 4 / 3.
                assert!(upper <= top + 0.17, "{i} {j}: {upper} far above {top}");
            }
        }
        assert!(seen > 500, "{seen}");
        // The certain material reaches the ridge itself, at Y 0, Z 4: 3.2 up
        // and 2.4 across. A cell away and more it is as high as the planes.
        let ridge = stock.certain_top(&frame, [4., 2.4], 0.5).unwrap();
        assert!((ridge - 3.2).abs() < 1e-9, "{ridge}");
        // Z = 5 - 0.75 y, least across at the near side of the disk.
        let slope = stock.certain_top(&frame, [4., 4.], 0.5).unwrap();
        assert!(
            slope <= 5. - 0.75 * 3.5 + 1e-9 && slope > 5. - 0.75 * 3.75,
            "{slope}"
        );
        assert!(stock.certain_top(&frame, [40., 4.], 0.5).is_none());
    }
}
