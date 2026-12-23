//! The part split into the wall, where the certified deviation is allowed,
//! and the rest, where it is not (`docs/multi-axis.md` 8.4, 8.6).
use super::{along, lerp, norm, sub, wall::nearest};
use crate::{motion::Vec3, stock::CancelSignal};

/// How often a triangle that is partly on the wall is cut in four before
/// what is left of it, a sliver at the wall's own edge, counts as the wall.
const DEPTH: u32 = 14;

/// The triangles within `depth_mm` of the wall, and all the others. One that
/// is both is cut between them, so that a face which meets the wall at an
/// edge keeps the ordinary tolerance but for the strip the wall's own
/// deviation reaches.
pub(super) fn split(
    triangles: &[[Vec3; 3]],
    rulings: &[[Vec3; 2]],
    depth_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<[Vec<[Vec3; 3]>; 2], String> {
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in rulings.iter().flatten() {
        for k in 0..3 {
            min[k] = min[k].min(p[k] - depth_mm);
            max[k] = max[k].max(p[k] + depth_mm);
        }
    }
    let far = |x: Vec3| {
        let inside = (0..3).all(|k| (min[k]..=max[k]).contains(&x[k]));
        if !inside {
            return f64::INFINITY;
        }
        nearest(rulings, 0..rulings.len() - 1, x).map_or(f64::INFINITY, |f| f.distance)
    };
    let mut wall = vec![];
    let mut rest = vec![];
    let mut stack = vec![];
    for (i, t) in triangles.iter().enumerate() {
        if i % 256 == 0 && cancel.is_cancelled() {
            return Err("part surface preparation cancelled".into());
        }
        stack.push((*t, 0));
        while let Some((t, depth)) = stack.pop() {
            let off = t.map(far);
            let near = off.map(|d| d <= depth_mm);
            let count = near.iter().filter(|&&n| n).count();
            if count == 0 {
                rest.push(t);
                continue;
            }
            // Turned so that the vertices on the wall come first.
            let turn = match near {
                [true, _, false] | [true, true, true] => 0,
                [_, true, _] if !near[0] => 1,
                _ => 2,
            };
            let [a, b, c]: [Vec3; 3] = std::array::from_fn(|k| t[(k + turn) % 3]);
            // The last place from the wall toward a vertex off it that is
            // still within the depth.
            let leave = |from: Vec3, to: Vec3| {
                let (mut low, mut high) = (0., 1.);
                for _ in 0..40 {
                    let m = (low + high) / 2.;
                    if far(lerp(from, to, m)) <= depth_mm {
                        low = m;
                    } else {
                        high = m;
                    }
                }
                lerp(from, to, low)
            };
            let middles = [lerp(a, b, 0.5), lerp(b, c, 0.5), lerp(c, a, 0.5)];
            if count == 1 {
                let (p, q) = (leave(a, b), leave(a, c));
                wall.push([a, p, q]);
                rest.push([p, b, c]);
                rest.push([p, c, q]);
                continue;
            }
            if count == 2 && far(middles[0]) <= depth_mm {
                let (p, q) = (leave(b, c), leave(a, c));
                wall.push([a, b, p]);
                wall.push([a, p, q]);
                rest.push([q, p, c]);
                continue;
            }
            let centre = along(lerp(a, b, 0.5), sub(c, lerp(a, b, 0.5)), 1. / 3.);
            let whole = count == 3
                && middles.iter().all(|&m| far(m) <= depth_mm)
                && far(centre) <= depth_mm;
            let size = norm(sub(b, a)).max(norm(sub(c, b))).max(norm(sub(a, c)));
            if whole || depth == DEPTH || size <= depth_mm {
                wall.push([a, b, c]);
                continue;
            }
            let [ab, bc, ca] = middles;
            for part in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
                stack.push((part, depth + 1));
            }
        }
    }
    Ok([wall, rest])
}
