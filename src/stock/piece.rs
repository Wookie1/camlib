//! One straight piece of a move swept over the cells it can reach (#39).
//!
//! A cell's new bounds are the least over the move's pieces of what the cutter
//! at its nearest passes over it (`Stock::preview_sweep`). In finishing most of
//! what is worked out this way is thrown away: by count, on the roof of the
//! `parallel-dense` benchmark a move visits 420 cells, the cutter reaches 290
//! of them, and 34 come down. The rest were cut lower by the row before or by
//! another piece of the same move.
//!
//! So each cell is first asked whether the piece can lower it at all, from an
//! underestimate of the height the cutter leaves: the round of a cutter of
//! radius r stands r - sqrt(r^2 - d^2) above its lowest point at a distance d,
//! and never less than d^2 / 2r (as 1 - sqrt(1 - x) is never less than x / 2).
//! Every term of that is lowered by more than any rounding on either side, so a
//! cell it dismisses is one whose bounds the full formula would have left as
//! they are. The cells that remain get the full formula, unchanged: the bounds
//! are the same to the last bit. The question is put to a row of cells at a time
//! in arithmetic a compiler can do several of at once; the full formula goes
//! through `metallic::hypot`, which it cannot.
use super::*;

/// Cells asked at a time.
const RUN: usize = 32;

/// The least a cutter's lower face stands above its tip at a distance from its
/// axis, as an underestimate cheap enough to ask of every cell.
#[derive(Clone, Copy)]
struct Round {
    /// The distance at which the round starts, and 1 / (2 x its radius); 0
    /// for a face not underestimated by a round.
    from: f64,
    curve: f64,
}
impl Round {
    fn of(cutter: &crate::tool::Cutter) -> Self {
        let radius = cutter.diameter_mm / 2.;
        match cutter.shape {
            CutterShape::Ball => Self {
                from: 0.,
                curve: 0.5 / radius,
            },
            CutterShape::Bull { corner_radius_mm } => Self {
                from: radius - corner_radius_mm,
                curve: 0.5 / corner_radius_mm,
            },
            // Never below the tip.
            _ => Self {
                from: 0.,
                curve: 0.,
            },
        }
    }
    fn least(self, distance: f64) -> f64 {
        let into = distance - self.from;
        let into = if into > 0. { into } else { 0. };
        into * into * self.curve
    }
}

/// The part of the stock a move may change: its cells' new bounds and where
/// they are.
pub(super) struct Reach<'a> {
    pub(super) rect: &'a Rect,
    /// The bounds of the rectangle's cells, row by row.
    pub(super) cells: &'a mut [HeightBounds],
    /// The X of the centres of its columns (`Stock::column_centers`).
    pub(super) columns: &'a [f64],
}

impl Stock {
    /// The X of the centres of a rectangle's columns.
    pub(super) fn column_centers(&self, rect: &Rect) -> Vec<f64> {
        (rect.x0..=rect.x1).map(|i| self.column_center(i)).collect()
    }
    /// Lower the bounds in `reach` of the cells of `r` that the cutter
    /// passes over in the piece `s`. No undercut: nothing stands above the
    /// cutting part. Counts the cells visited, all of `r`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn sweep_piece(
        &self,
        cutter: &crate::tool::PreparedCutter,
        s: &Segment,
        r: &Rect,
        reach: &mut Reach<'_>,
        stats: &mut SweepStats,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let radius = cutter.definition().diameter_mm / 2.;
        let cell_radius = metallic::hypot(self.step[0], self.step[1]) / 2.;
        let round = Round::of(cutter.definition());
        let dx = s.b[0] - s.a[0];
        let dy = s.b[1] - s.a[1];
        let dz = s.b[2] - s.a[2];
        let length2 = dx * dx + dy * dy;
        let low = s.a[2].min(s.b[2]);
        // Far more than the rounding of a distance or a height below.
        let slack = 1e-12
            * (1.
                + radius
                + cell_radius
                + length2.sqrt()
                + s.a.iter().chain(&s.b).map(|v| v.abs()).fold(0., f64::max));
        let margin = cell_radius + s.error;
        let floor = low - s.error - slack;
        for j in r.y0..=r.y1 {
            let width = r.width() as u64;
            // As often as one cell at a time: at every 1,024th.
            if stats.visited_cells.next_multiple_of(1024) < stats.visited_cells + width {
                cancelled(cancel)?;
            }
            stats.visited_cells += width;
            if stats.visited_cells + stats.reach_cell_visits > options.max_cell_visits {
                return Err("sweep cell-visit budget exceeded".into());
            }
            let y = self.row_center(j);
            let across = (y - s.a[1]) * dy;
            let first = (j - reach.rect.y0) * reach.rect.width() + r.x0 - reach.rect.x0;
            let cells = &mut reach.cells[first..first + r.width()];
            let columns = &reach.columns[r.x0 - reach.rect.x0..][..r.width()];
            // Where along the piece the cutter is nearest to a cell's centre.
            let along = |x: f64| {
                if length2 == 0. {
                    if s.a[2] < s.b[2] { 0. } else { 1. }
                } else {
                    (((x - s.a[0]) * dx + across) / length2).clamp(0., 1.)
                }
            };
            for (cells, columns) in cells.chunks_mut(RUN).zip(columns.chunks(RUN)) {
                let mut may_lower = [false; RUN];
                for ((may, h), &x) in may_lower.iter_mut().zip(cells.iter()).zip(columns) {
                    let t = along(x);
                    let (px, py) = (x - (s.a[0] + t * dx), y - (s.a[1] + t * dy));
                    let d = (px * px + py * py).sqrt();
                    let (near, far) = (d - margin - slack, d + margin - slack);
                    let lower = floor + round.least(near) < h.lower_mm;
                    let upper = s.a[2] + t * dz + round.least(far) + s.error - slack < h.upper_mm;
                    // Beyond the cutter a cell keeps both bounds; partly
                    // beyond, its upper one.
                    *may = (near <= radius) & (lower | ((far <= radius) & upper));
                }
                for ((h, &x), _) in cells
                    .iter_mut()
                    .zip(columns)
                    .zip(may_lower)
                    .filter(|(_, may)| *may)
                {
                    let t = along(x);
                    // Both radial bounds feed the cutter profile and persist
                    // in the stock. Host hypot rounding can change a cell even
                    // on the same straight move (#351).
                    let d = metallic::hypot(x - (s.a[0] + t * dx), y - (s.a[1] + t * dy));
                    let near = (d - cell_radius - s.error).max(0.);
                    let Some(bottom) = cutter.tip_height_at_radius(near) else {
                        continue;
                    };
                    let clamp = |z: f64| z.clamp(self.spec.min_mm[2], self.spec.max_mm[2]);
                    h.lower_mm = h.lower_mm.min(clamp(low + bottom - s.error));
                    let far = d + cell_radius + s.error;
                    if let Some(bottom) = cutter.tip_height_at_radius(far) {
                        let z = s.a[2] + t * dz + bottom + s.error;
                        h.upper_mm = h.upper_mm.min(clamp(z));
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tool::{Cutter, HolderSection, Neck, ToolAssembly};

    /// A piece's effect on one cell by the full formula, which is what defines
    /// it: no cell is dismissed.
    fn plain(
        stock: &Stock,
        tool: &PreparedAssembly,
        s: &Segment,
        index: usize,
        h: &mut HeightBounds,
    ) {
        let radius = tool.cutter().definition().diameter_mm / 2.;
        let cell_radius = metallic::hypot(stock.step[0], stock.step[1]) / 2.;
        let (dx, dy) = (s.b[0] - s.a[0], s.b[1] - s.a[1]);
        let length2 = dx * dx + dy * dy;
        let p = stock.cell_center(index).unwrap();
        let t = if length2 == 0. {
            if s.a[2] < s.b[2] { 0. } else { 1. }
        } else {
            (((p[0] - s.a[0]) * dx + (p[1] - s.a[1]) * dy) / length2).clamp(0., 1.)
        };
        let d = metallic::hypot(p[0] - (s.a[0] + t * dx), p[1] - (s.a[1] + t * dy));
        let near = (d - cell_radius - s.error).max(0.);
        if near > radius {
            return;
        }
        let [low, high] = [stock.spec.min_mm[2], stock.spec.max_mm[2]];
        let bottom = tool.cutter().tip_height_at_radius(near).unwrap();
        h.lower_mm = h
            .lower_mm
            .min((s.a[2].min(s.b[2]) + bottom - s.error).clamp(low, high));
        let far = d + cell_radius + s.error;
        if let Some(bottom) = tool.cutter().tip_height_at_radius(far) {
            let z = s.a[2] + t * (s.b[2] - s.a[2]) + bottom + s.error;
            h.upper_mm = h.upper_mm.min(z.clamp(low, high));
        }
    }

    fn tool(shape: CutterShape, neck: Option<Neck>) -> PreparedAssembly {
        ToolAssembly {
            id: "t".into(),
            cutter: Cutter {
                id: "c".into(),
                name: String::new(),
                shape,
                diameter_mm: 4.,
                cutting_length_mm: 20.,
                overall_length_mm: 60.,
                shank_diameter_mm: 4.,
                flutes: 2,
                center_cutting: true,
                material: String::new(),
                neck,
            },
            stickout_mm: 40.,
            gauge_length_mm: 80.,
            holders: vec![HolderSection {
                z_min_mm: 40.,
                z_max_mm: 80.,
                radius_min_mm: 10.,
                radius_max_mm: 10.,
            }],
        }
        .prepare()
        .unwrap()
    }

    #[test]
    fn a_dismissed_cell_is_one_the_full_formula_leaves_as_it_was() {
        let shapes = [
            (CutterShape::Ball, None),
            (
                CutterShape::Bull {
                    corner_radius_mm: 0.7,
                },
                None,
            ),
            (CutterShape::Flat, None),
            (
                CutterShape::Drill {
                    point_angle_rad: 2.,
                },
                None,
            ),
            // A necked cutter that meets nothing above its cutting part.
            (
                CutterShape::Ball,
                Some(Neck {
                    diameter_mm: 3.,
                    length_mm: 5.,
                }),
            ),
        ];
        // Where rounding is small and where it is not.
        for shift in [[0.; 3], [100_000., -200_000., 1234.]] {
            for (shape, neck) in &shapes {
                let tool = tool(shape.clone(), neck.clone());
                let mut stock = Stock::new(StockSpec {
                    version: 1,
                    units: "mm".into(),
                    min_mm: shift,
                    max_mm: [shift[0] + 12., shift[1] + 8., shift[2] + 10.],
                    cell_size_mm: 0.4,
                    max_cells: 100_000,
                })
                .unwrap();
                let mut expected = stock.cells.clone();
                let mut state = 0x9e37_79b9_7f4a_7c15u64;
                let mut unit = || {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    (state >> 11) as f64 / (1u64 << 53) as f64
                };
                // Rows as finishing cuts them, half a millimetre apart, each
                // chord starting where the last ended: climbing, falling and
                // level, plunging, and across the stock's edge; then the same
                // again, which must change nothing.
                let options = SweepOptions::default();
                let never = || false;
                let mut at = [shift[0] - 1., shift[1] - 0.7, shift[2] + 5.];
                let mut path = vec![at];
                for k in 0..221 {
                    let row = k / 13;
                    let next = match k % 13 {
                        12 => [at[0], shift[1] - 0.7 + 0.5 * (row + 1) as f64, at[2]],
                        6 => [at[0], at[1], shift[2] + 1. + 6. * unit()],
                        _ => {
                            let along = if row % 2 == 0 { 2. } else { -2. } * unit();
                            let z = at[2] + if k % 3 == 0 { 0. } else { 1.5 * (unit() - 0.5) };
                            [at[0] + along, at[1], z.clamp(shift[2] + 0.5, shift[2] + 9.)]
                        }
                    };
                    path.push(next);
                    at = next;
                }
                let mut changed = 0;
                for (id, w) in path.windows(2).chain(path.windows(2)).enumerate() {
                    if w[0] == w[1] {
                        continue;
                    }
                    let motion = Motion {
                        id: id as u64 + 1,
                        operation: "op".into(),
                        tool: "t".into(),
                        kind: MoveKind::Cut,
                        curve: Curve::Line {
                            start: w[0],
                            end: w[1],
                        },
                        feed_mm_min: Some(600.),
                        axis: Default::default(),
                    };
                    // A level move of a flat end is the analytic kernel's.
                    if matches!(shape, CutterShape::Flat) && w[0][2] == w[1][2] {
                        continue;
                    }
                    let delta = stock
                        .preview_sweep(&tool, &motion, 1., options, &never)
                        .unwrap();
                    let prepared = motion.curve.prepare(options.tolerance_mm).unwrap();
                    let guard = delta.stats.numerical_guard_mm;
                    let mut pieces =
                        segments(&motion.curve, &prepared, 1., options, guard, &never).unwrap();
                    // A move along Z alone is swept as one piece.
                    if w[0][0] == w[1][0] && w[0][1] == w[1][1] {
                        pieces[0].b = pieces[pieces.len() - 1].b;
                        pieces.truncate(1);
                    }
                    for s in &pieces {
                        for (index, h) in expected.iter_mut().enumerate() {
                            plain(&stock, &tool, s, index, h);
                        }
                    }
                    changed += delta.changes.len();
                    stock.apply_delta(&delta).unwrap();
                    for (index, (a, b)) in stock.cells.iter().zip(&expected).enumerate() {
                        assert!(
                            a.lower_mm.to_bits() == b.lower_mm.to_bits()
                                && a.upper_mm.to_bits() == b.upper_mm.to_bits(),
                            "{shape:?} at {shift:?}, move {id} {w:?}, cell {index}: {a:?} for {b:?}"
                        );
                    }
                }
                assert!(changed > 1000, "{shape:?}: {changed} cells changed");
            }
        }
    }

    #[test]
    fn a_long_piece_is_cancelled_between_its_rows() {
        let tool = tool(CutterShape::Ball, None);
        let stock = Stock::new(StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0.; 3],
            max_mm: [200., 20., 10.],
            cell_size_mm: 0.1,
            max_cells: 1_000_000,
        })
        .unwrap();
        let motion = Motion {
            id: 1,
            operation: "op".into(),
            tool: "t".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [0., 10., 5.],
                end: [200., 10., 5.05],
            },
            feed_mm_min: Some(600.),
            axis: Default::default(),
        };
        // One piece of 2,000 cells by some 42 rows: asked before each row at
        // the least, besides the polls around it.
        let polls = std::cell::Cell::new(0);
        let count = || {
            polls.set(polls.get() + 1);
            false
        };
        let options = SweepOptions::default();
        let delta = stock
            .preview_sweep(&tool, &motion, 1., options, &count)
            .unwrap();
        assert_eq!(delta.stats.segments, 1);
        assert!(delta.stats.visited_cells >= 40 * 2000);
        let all = polls.get();
        assert!(all > 100, "{all} polls");
        for stop in [1, all / 2, all] {
            polls.set(0);
            let cancel = || {
                polls.set(polls.get() + 1);
                polls.get() >= stop
            };
            assert!(
                stock
                    .preview_sweep(&tool, &motion, 1., options, &cancel)
                    .is_err()
            );
            assert_eq!(polls.get(), stop);
        }
        let few = SweepOptions {
            max_cell_visits: delta.stats.visited_cells - 1,
            ..options
        };
        let error = stock
            .preview_sweep(&tool, &motion, 1., few, &crate::stock::NEVER)
            .unwrap_err();
        assert!(error.contains("cell-visit budget exceeded"), "{error}");
    }
}
