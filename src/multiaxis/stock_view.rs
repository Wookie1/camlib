//! Whether the whole tool stays out of everything the stock may still hold,
//! read from its height view over the setup (`docs/multi-axis.md` 6.1): each
//! column may be full up to its upper bound and is empty above it.
//!
//! The tool is taken as the cylinders its cutter, neck, shank and holder fit
//! in, at any axis. Over a piece of a move every point of it is within half
//! of the tip's step plus its reach times half the piece's turn of where it
//! is in the middle, so the cylinders grown by that hold the whole piece.
//! A column is a disk of half the cell's diagonal round its centre. Both
//! only ever add tool: `true` is a proof, `false` is not a contact.
use super::{along, distance, lerp, turned};
use crate::{
    kinematics::angle_between,
    motion::Vec3,
    stock::{CancelSignal, Stock},
    tool::PreparedAssembly,
};

/// (from, to, radius) along the tool's axis from its tip.
pub(crate) fn cylinders(tool: &PreparedAssembly) -> Vec<[f64; 3]> {
    let assembly = tool.definition();
    let cutter = &assembly.cutter;
    let mut out = vec![[0., cutter.cutting_length_mm, cutter.diameter_mm / 2.]];
    let mut at = cutter.cutting_length_mm;
    if let Some(neck) = &cutter.neck {
        out.push([at, at + neck.length_mm, neck.diameter_mm / 2.]);
        at += neck.length_mm;
    }
    out.push([at, assembly.stickout_mm, cutter.shank_diameter_mm / 2.]);
    for h in &assembly.holders {
        out.push([h.z_min_mm, h.z_max_mm, h.radius_min_mm.max(h.radius_max_mm)]);
    }
    out
}

/// Whether the tool, moving straight from one pose (tip, axis) to the other,
/// is proven clear of all possible material.
pub(crate) fn clear(
    stock: &Stock,
    tool: &[[f64; 3]],
    from: (Vec3, Vec3),
    to: (Vec3, Vec3),
    cancel: &impl CancelSignal,
) -> Result<bool, String> {
    let reach = tool
        .iter()
        .fold(0f64, |r, c| r.max(metallic::hypot(c[1], c[2])));
    let [dx, dy] = stock.cell_widths_mm();
    // A piece moving less than this says no more when it is cut further:
    // the columns themselves are this coarse.
    let finest = dx.min(dy) / 4.;
    let travel = distance(from.0, to.0) + reach * angle_between(from.1, to.1);
    let mut pieces = vec![(0f64, 1f64)];
    while let Some((a, b)) = pieces.pop() {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let middle = (a + b) / 2.;
        let axis = turned(from.1, to.1, middle);
        let grown = (b - a) * travel / 2. + 1e-9;
        if stands_clear(stock, tool, lerp(from.0, to.0, middle), axis, grown) {
            continue;
        }
        if (b - a) * travel <= finest {
            return Ok(false);
        }
        pieces.extend([(middle, b), (a, middle)]);
    }
    Ok(true)
}

fn stands_clear(stock: &Stock, tool: &[[f64; 3]], tip: Vec3, axis: Vec3, grown: f64) -> bool {
    let spec = stock.spec();
    let [dx, dy] = stock.cell_widths_mm();
    let [nx, ny] = stock.dimensions();
    let half = metallic::hypot(dx, dy) / 2.;
    // How much of the axis is level, and of each direction across it.
    let level = metallic::hypot(axis[0], axis[1]).min(1.);
    let spans = [
        metallic::hypot(axis[1], axis[2]).min(1.),
        metallic::hypot(axis[0], axis[2]).min(1.),
    ];
    let floor = spec.min_mm[2];
    for &[start, end, radius] in tool {
        let (start, end, radius) = (start - grown, end + grown, radius + grown);
        let ends = [along(tip, axis, start), along(tip, axis, end)];
        let lowest = ends[0][2].min(ends[1][2]) - radius * level;
        if lowest > spec.max_mm[2] {
            continue;
        }
        // The cells the cylinder's shadow can reach.
        let cells = |k: usize, n: usize, width: f64| {
            let low = ends[0][k].min(ends[1][k]) - radius * spans[k] - half;
            let high = ends[0][k].max(ends[1][k]) + radius * spans[k] + half;
            let first = ((low - spec.min_mm[k]) / width).floor().max(0.);
            let last = ((high - spec.min_mm[k]) / width).floor();
            if last < 0. || first >= n as f64 {
                0..0
            } else {
                first as usize..(last as usize + 1).min(n)
            }
        };
        let wide = radius + half;
        for j in cells(1, ny, dy) {
            for i in cells(0, nx, dx) {
                let index = j * nx + i;
                let top = stock.cells()[index].upper_mm;
                if top <= floor {
                    continue;
                }
                let c = [
                    spec.min_mm[0] + (i as f64 + 0.5) * dx - tip[0],
                    spec.min_mm[1] + (j as f64 + 0.5) * dy - tip[1],
                ];
                // Heights over the tip, along the column's centre, where it
                // is within `wide` of the axis: (1 - az^2) z^2 - 2 k az z
                // + |c|^2 - k^2 <= wide^2, k = c . a.
                let k = c[0] * axis[0] + c[1] * axis[1];
                let (mut low, mut high) = (floor - tip[2], top - tip[2]);
                let square = level * level;
                let rest = c[0] * c[0] + c[1] * c[1] - k * k - wide * wide;
                if square > 1e-15 {
                    let root = (k * axis[2]).powi(2) - square * rest;
                    if root < 0. {
                        continue;
                    }
                    let root = root.sqrt();
                    low = low.max((k * axis[2] - root) / square);
                    high = high.min((k * axis[2] + root) / square);
                } else if rest > 0. {
                    continue;
                }
                // And where it is beside the cylinder, not past its ends.
                let (first, last) = (start - half * level - k, end + half * level - k);
                if axis[2].abs() > 1e-12 {
                    let (p, q) = (first / axis[2], last / axis[2]);
                    low = low.max(p.min(q));
                    high = high.min(p.max(q));
                } else if first > 0. || last < 0. {
                    continue;
                }
                if low <= high {
                    return false;
                }
            }
        }
    }
    true
}

/// The highest the stock may reach in the cell over `p`, or None outside the
/// stock's outline.
pub(crate) fn top_at(stock: &Stock, p: Vec3) -> Option<f64> {
    let spec = stock.spec();
    let [dx, dy] = stock.cell_widths_mm();
    let [nx, ny] = stock.dimensions();
    let i = ((p[0] - spec.min_mm[0]) / dx).floor();
    let j = ((p[1] - spec.min_mm[1]) / dy).floor();
    if i < 0. || j < 0. || i >= nx as f64 || j >= ny as f64 {
        return None;
    }
    Some(stock.cells()[j as usize * nx + i as usize].upper_mm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{multiaxis::unit, stock::StockSpec};

    /// A 20 mm cube of stock in 0.5 mm cells.
    fn cube() -> Stock {
        Stock::new(StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0., 0., 0.],
            max_mm: [20., 20., 20.],
            cell_size_mm: 0.5,
            max_cells: 10_000,
        })
        .unwrap()
    }

    #[test]
    fn a_tilted_cylinder_is_clear_exactly_when_it_misses_the_block() {
        // A cylinder of radius 2 leaning 45 degrees toward +X, its tip 1 mm
        // over the cube's top and moved out past the top's edge: the low
        // side of its end reaches 0.41 mm under the top. Brute force:
        // points of the cylinder's surface.
        let stock = cube();
        let tool = [[0., 40., 2.]];
        let axis = unit([1., 0., 1.]).unwrap();
        let mut sides = [0, 0];
        for k in 0..40 {
            let tip = [14. + 0.35 * k as f64, 10., 21.];
            let got = clear(
                &stock,
                &tool,
                (tip, axis),
                (tip, axis),
                &crate::stock::NEVER,
            )
            .unwrap();
            let mut meets = false;
            let side = [0., 1., 0.];
            let up = [-axis[2], 0., axis[0]];
            for h in 0..=80 {
                for a in 0..72 {
                    let (s, c) = (a as f64 * std::f64::consts::TAU / 72.).sin_cos();
                    let p = along(
                        along(along(tip, axis, h as f64 / 2.), side, 2. * s),
                        up,
                        2. * c,
                    );
                    meets |= p.iter().all(|v| (0.0..=20.).contains(v));
                }
            }
            // Never called clear while it meets the block.
            assert!(!(got && meets), "{k}");
            sides[usize::from(got)] += 1;
            // And called clear once it is off by more than the cells and
            // the search's last piece.
            if tip[0] > 23. {
                assert!(got, "{k}");
            }
        }
        assert!(sides[0] > 5 && sides[1] > 5, "{sides:?}");
    }

    #[test]
    fn a_turning_tool_is_judged_over_the_whole_move() {
        let stock = cube();
        let tool = [[0., 60., 1.]];
        // Above the block with the axis level at both ends but upright
        // between: clear. The tip 2 mm over the top never comes down.
        let left = unit([-1., 0., 0.05]).unwrap();
        let right = unit([1., 0., 0.05]).unwrap();
        let tip = [10., 10., 22.];
        assert!(
            clear(
                &stock,
                &tool,
                (tip, left),
                (tip, right),
                &crate::stock::NEVER
            )
            .unwrap()
        );
        // Beside it, leaning away at both ends, but swung through the
        // block between them.
        let beside = [25., 10., 10.];
        let front = unit([-0.05, -1., 0.]).unwrap();
        let back = unit([-0.05, 1., 0.]).unwrap();
        for a in [front, back] {
            assert!(
                clear(
                    &stock,
                    &tool,
                    (beside, a),
                    (beside, a),
                    &crate::stock::NEVER
                )
                .unwrap()
            );
        }
        assert!(
            !clear(
                &stock,
                &tool,
                (beside, front),
                (beside, back),
                &crate::stock::NEVER
            )
            .unwrap()
        );
    }
}
