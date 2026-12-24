//! Whether committed cutter sweeps contain the sweep of a tool section
//! (#200): the shank of a move deeper than the flutes, passing where the
//! layers above have cut.
//!
//! # The claim
//!
//! A committed sweep `i` is a flat cutter of radius `r_i` that followed the
//! XY path `P_i` at the floor `f_i`: the column over `C_i = P_i + D(r_i)`
//! (the Minkowski sum with the closed disk: every point within `r_i` of the
//! path) is empty from `f_i` up, taken as from `f_i + e_i` with the sweep's
//! path error `e_i`. A section of radius `R` whose bottom stays at or above
//! `z` along the XY path `Q` sweeps `W = Q + D(R)`. It meets no stock if
//!
//! ```text
//! W  is inside  U  or outside the stock's XY extent,
//! U = the union of the C_i with f_i + e_i <= z
//! ```
//!
//! (For what starts where the flutes end and is no wider than the cutter,
//! those with `f_i <= z`, to the last digits: `Floor::FlutesEnd`.)
//!
//! That is, if `Q` lies in the erosion of that set by `D(R)`. With `R`
//! equal to the cutter radius, `W` touches the boundary of `U` wherever `Q`
//! runs on the path of an outermost pass: the containment holds with no
//! margin at all, which no test with a positive numeric margin can show.
//! Covering the boundary of `W` would not do either: three cutter disks
//! round a point leave an uncut island between them, so the inside of `W`
//! is proven too.
//!
//! # The proof
//!
//! `W` is split into pieces, each proven by one of four certificates.
//!
//! 1. **Path identity (no margin, exact).** If `q` is a point of `P_i` and
//!    `R <= r_i`, then `D(q, R)` is inside `D(q, r_i)`, which is inside
//!    `C_i`. So a stretch of `Q` that lies on eligible paths of radius at
//!    least `R` is proven with its whole swept disk, by exact predicates on
//!    the declared coordinates and no tolerance: collinearity by
//!    `robust::orient2d`, extent by comparing one coordinate (monotone along
//!    a line). A line may be covered by several collinear sweeps; an arc
//!    only by the identical arc (`ClearedSweep::repeats`). The same declared
//!    geometry is the same nominal curve, so the sweep's path error is
//!    shared, not added twice.
//!
//!    The same holds for the end of `Q` alone, on whatever path it lies.
//!
//! 2. **One side of a path (no margin on that side).** A pass that rolls onto
//!    a wall ends tangent to the path cut along it, and near its end `W`
//!    comes as near to the wall as one likes. But let all of `Q` lie on one
//!    side of the line of `P_i`, or on it, and let `u` be the offset from that
//!    line towards the other side: every `q` of `Q` has `u(q) <= 0`, so every
//!    point `x` within `R` of `Q` has `u(x) <= R <= r_i`. A tile whose points
//!    have their foot on `P_i` and `u >= -h_i` is therefore in `C_i` with all
//!    of `W` it holds. Likewise for an arc path of radius `s` about `c`: with
//!    `Q` inside its circle `|x - c| <= s + R`, with `Q` outside it
//!    `|x - c| >= s - R`. Which side `Q` keeps to is decided to the last
//!    digits of the coordinates, `l`, about 1e-12 mm: a tangent point is only
//!    as exact as they are, and so is one wall laid out on two layers. (Less
//!    than any other rounding here, and nothing a stock or a machine knows.)
//!    A path has ends, and the next
//!    piece of the same wall begins there: a tile across the joint is in
//!    neither half alone. But `C_i` ends in the disk about the end of `P_i`,
//!    which holds `u <= r_i - d^2 / (2 r_i)` as far as `d` beyond it: `r_i` to
//!    the last digits, for `d = sqrt(2 r_i l)`, a few micrometres. A tile may
//!    stand out over an end by that, and tiles get smaller than that. As in
//!    (1) the declared paths are compared: towards that one side, and along
//!    the path, no error is added; across it on the other side all are.
//!
//! 3. **Behind an end of a path (no margin on that side).** In an inside
//!    corner two walls' paths meet in a point `e`, and what a section sweeps
//!    towards the corner is held by the disk about `e` alone. Let a tile and
//!    `Q` be such that `(x - e) . (q - e) <= 0` for all `x` of the one and `q`
//!    of the other. An `x` of `W` is within `R` of some `q`, and
//!    `|x - q|^2 = |x - e|^2 + |q - e|^2 - 2 (x - e) . (q - e) >= |x - e|^2`,
//!    so `|x - e| <= R <= r_i`: it is in the disk. The product is linear in
//!    each, so the corners of the tile and of a polygon round `Q` decide. (To
//!    the last digits again.)
//!
//! 4. **Convex tiles (a margin of the sweeps' own error).** What remains is
//!    cut into convex polygons in the path's own frame: for a line the
//!    rectangle `|u| <= R` across the uncovered stretch, for an arc annular
//!    sectors (each enclosed in a trapezoid: inner chord, outer tangent), and
//!    a full disk at each end of `Q` not proven by (1). Every `x` in `W` has
//!    a nearest point on `Q`: on a stretch proven by (1), in the interior of
//!    an uncovered stretch (then `x` is in its rectangle or sector) or at an
//!    end of `Q` (then in that end's disk); so the pieces cover `W`.
//!    A polygon, clipped to the stock's XY extent, needs ONE sweep holding
//!    it whole: all its vertices within `h_i = r_i - e_i - g` of a line path
//!    (the capsule is convex, so the vertices decide), or inside the annulus
//!    and angular span of an arc path, or its bounding ball inside the
//!    sweep. An unproven polygon is halved, along the path or across it.
//!    The section is grown by its own path error `e_Q` and each sweep is
//!    shrunk by its error `e_i` (the same `path_error` the stock sweep
//!    commits with) and a rounding guard `g`. No other allowance exists:
//!    off the sweeps' own paths, a section whose edge comes within
//!    `e_Q + e_i` of the edge of what they cut is not proven.
//!
//! Tiles follow the path, so a section sliding along a wall a hair inside
//! the cut above costs a few tiles, not the path length over the clearance.
//! A polygon whose centre is outside every sweep ends the proof at once; so
//! do the tile and depth limits. Unproven is `false`, never an error.
//!
//! # Passes that were not level, or not flat (#732)
//!
//! A [`ClearedSweep`] is a level pass of a flat cutter: its column is empty
//! from one height, the floor it cut, and the engagement, air and planning
//! queries read it so. What other passes emptied is kept apart, as
//! [`ClearedPass`], and read by one more certificate alone ([`follows`]). It
//! has, at each point `p` of its path, a height `H(p)` from which on the disk
//! `D(p, r)` is empty, `r` the cutter's radius:
//!
//! - A cutter whose profile has its full radius from `c` above the tip to the
//!   end of its flutes (`c` is 0 for a flat one, the corner radius of a bull
//!   nose, the radius of a ball, the height of a chamfer cutter's cone) and
//!   whose tip was at `(p, z(p))` stood in `D(p, r)` from `z(p) + c` to the
//!   end of its flutes, and nothing stood above those (the stock sweep found
//!   that, or the pass is not recorded). So `H(p) = z(p) + c`. Under it the
//!   disk is not empty: the corner it leaves is stock, and is not claimed.
//! - Along a line, and along an arc or helix about the tool's axis, `z` and so
//!   `H` is linear in the path's parameter (length, or angle).
//!
//! 5. **Path identity with heights.** Let `q` be a point of the section's
//!    path, `B(q)` the height of its bottom there, and `q` a point of a pass's
//!    path with `R <= r` and `H(q) <= B(q)`. Then the section's disk at `q`,
//!    `D(q, R)` from `B(q)` up, is inside `D(q, r)` from `H(q)` up, which is
//!    empty. If every point of the section's path has such a pass, a different
//!    one from point to point if need be, the whole section is clear.
//!    (Certificates 1 to 4 ask it of the section's lowest bottom.)
//!
//!    On a common stretch of two lines, or of two arcs of one circle, `B - H`
//!    is linear in the parameter. So its sign at the two ends of the stretch
//!    decides it, and where it changes the one zero between them bounds the
//!    part that is proven. The path is proven if those parts, over all passes,
//!    cover it from end to end; one that leaves a gap proves nothing.
//!
//!    It is decided to the last digits of the coordinates, `l`, as in (2). A
//!    tab cuts a wall's line and its corners' arcs into pieces whose ends are
//!    worked out from lengths and angles: they lie on the wall's own line or
//!    circle, and end where the next one begins, only as nearly as that. Two
//!    stretches of line are common where both ends are within `l` of the
//!    pass's own (between them the distance is less, being convex); two
//!    circles are one if centres and radii agree within `l`; and a gap
//!    shorter than `l`, measured along the move with its climb, is none. What
//!    a point `q` in such a place sweeps is within `l` or `2 l` of what the
//!    point beside it sweeps, about 1e-12 mm. A nanometre is not proven. The
//!    declared end of an arc may lie off its circle by the motion's tolerance
//!    (`Curve::prepare`): one that does by more than `l` needs a pass of its
//!    own at that point.
//!
//!    As in (1), the pass and the section share the path error: it is one
//!    nominal curve. Where the section has a face there ([`Floor::Clear`]),
//!    `H` is taken higher by the pass's path error.
//!
//!    This is what tabs need. Say a contour is cut in levels `z_1 > z_2 > ...`
//!    no more than the flutes apart, and `T(s)` is the outline of the tabs
//!    along it. Level `k` runs at `max(z_k, T(s))`, so at every `s` it is no
//!    more than `z_(k-1) - z_k` under level `k - 1`: the section over its
//!    flutes is over where that one was, at the same point of the same path,
//!    whichever of the two climbs there.
//!
//! An arc in a vertical plane (the rounded end of a ramp) lies over one
//! straight segment in plan: its extent in that plane, whatever its sweep. The
//! section along it never goes below its lowest bottom, so it is inside the
//! section along that segment at that height, which certificates 1 to 4 take.
//! Its path error is one of height as well as of length: the segment is that
//! much longer at both ends, and that much lower
//! (`Stock::cut_clearance`).
use super::{ClearedSweep, Shape, distance, radius_ok, shape_distance};
use crate::{
    Point,
    motion::{Curve, Motion, Plane, Vec3},
    stock::CancelSignal,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Polygons examined per query. A provable section needs tens to a few
/// hundred; this bounds one that is not provable and not refuted at once.
const TILES: u32 = 16_384;
const DEPTH: u8 = 60;

/// A tool section along a move: everything within `radius` of the curve's
/// XY path, whose bottom is never below `bottom`. `error` is the move's own
/// path error.
pub(crate) struct Section<'a> {
    pub curve: &'a Curve,
    pub radius: f64,
    pub bottom: f64,
    pub error: f64,
}

#[derive(Clone, Copy)]
enum Tile {
    /// `o + s d + u n` for `s` in `[s0, s1]`, `u` in `[u0, u1]`.
    Rect {
        o: Point,
        d: Point,
        s: [f64; 2],
        u: [f64; 2],
    },
    /// Polar about `c`: angle in `t` (at most a quarter turn), radius in `r`.
    Sector { c: Point, t: [f64; 2], r: [f64; 2] },
}
impl Tile {
    /// A convex polygon holding the tile.
    fn polygon(&self) -> Vec<Point> {
        match *self {
            Tile::Rect { o, d, s, u } => {
                let at = |s: f64, u: f64| [o[0] + s * d[0] - u * d[1], o[1] + s * d[1] + u * d[0]];
                vec![
                    at(s[0], u[0]),
                    at(s[1], u[0]),
                    at(s[1], u[1]),
                    at(s[0], u[1]),
                ]
            }
            Tile::Sector { c, t, r } => {
                // The outer arc lies inside the chord of the circle of
                // radius r1 / cos(half angle), tangent to it at mid-angle;
                // the inner arc lies outside its own chord.
                let outer = r[1] / ((t[1] - t[0]) / 2.).cos();
                let at = |t: f64, r: f64| [c[0] + r * t.cos(), c[1] + r * t.sin()];
                if r[0] == 0. {
                    vec![c, at(t[0], outer), at(t[1], outer)]
                } else {
                    vec![
                        at(t[0], r[0]),
                        at(t[0], outer),
                        at(t[1], outer),
                        at(t[1], r[0]),
                    ]
                }
            }
        }
    }
    fn extent(&self) -> f64 {
        match *self {
            Tile::Rect { s, u, .. } => (s[1] - s[0]).max(u[1] - u[0]),
            Tile::Sector { t, r, .. } => (r[1] * (t[1] - t[0])).max(r[1] - r[0]),
        }
    }
    fn split(&self) -> [Tile; 2] {
        let halves = |v: [f64; 2]| {
            let m = (v[0] + v[1]) / 2.;
            [[v[0], m], [m, v[1]]]
        };
        match *self {
            Tile::Rect { o, d, s, u } => {
                if s[1] - s[0] >= u[1] - u[0] {
                    halves(s).map(|s| Tile::Rect { o, d, s, u })
                } else {
                    halves(u).map(|u| Tile::Rect { o, d, s, u })
                }
            }
            Tile::Sector { c, t, r } => {
                if r[1] * (t[1] - t[0]) >= r[1] - r[0] {
                    halves(t).map(|t| Tile::Sector { c, t, r })
                } else {
                    halves(r).map(|r| Tile::Sector { c, t, r })
                }
            }
        }
    }
}

/// The full disk about `p`, as four quarter sectors.
fn disk(p: Point, radius: f64, tiles: &mut Vec<(Tile, u8)>) {
    for i in 0..4 {
        tiles.push((
            Tile::Sector {
                c: p,
                t: [i as f64 * FRAC_PI_2, (i + 1) as f64 * FRAC_PI_2],
                r: [0., radius],
            },
            0,
        ));
    }
}

/// `polygon` (convex) cut to the closed rectangle `stock`.
fn clip(mut polygon: Vec<Point>, stock: [Point; 2]) -> Vec<Point> {
    for (k, bound, keep_above) in [
        (0, stock[0][0], true),
        (0, stock[1][0], false),
        (1, stock[0][1], true),
        (1, stock[1][1], false),
    ] {
        let inside = |p: &Point| {
            if keep_above {
                p[k] >= bound
            } else {
                p[k] <= bound
            }
        };
        let mut next = Vec::with_capacity(polygon.len() + 2);
        for i in 0..polygon.len() {
            let (a, b) = (polygon[i], polygon[(i + 1) % polygon.len()]);
            if inside(&a) {
                next.push(a);
            }
            if inside(&a) != inside(&b) {
                let t = (bound - a[k]) / (b[k] - a[k]);
                let mut p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                p[k] = bound;
                next.push(p);
            }
        }
        polygon = next;
        if polygon.is_empty() {
            break;
        }
    }
    polygon
}

fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// The distance from `c` to the convex polygon (zero inside it).
fn polygon_distance(polygon: &[Point], c: Point) -> f64 {
    let n = polygon.len();
    let mut nearest = f64::INFINITY;
    let (mut left, mut right) = (true, true);
    for i in 0..n {
        let (a, b) = (polygon[i], polygon[(i + 1) % n]);
        let e = [b[0] - a[0], b[1] - a[1]];
        let w = [c[0] - a[0], c[1] - a[1]];
        let side = cross(e, w);
        left &= side >= 0.;
        right &= side <= 0.;
        let l = e[0] * e[0] + e[1] * e[1];
        let t = if l > 0. {
            ((w[0] * e[0] + w[1] * e[1]) / l).clamp(0., 1.)
        } else {
            0.
        };
        nearest = nearest.min(distance(c, [a[0] + t * e[0], a[1] + t * e[1]]));
    }
    if n >= 3 && (left || right) {
        0.
    } else {
        nearest
    }
}

/// Whether the sweep holds the whole convex polygon, by `guard` at least
/// inside its radius less its own error.
fn holds(s: &ClearedSweep, polygon: &[Point], guard: f64) -> bool {
    let h = s.radius - s.error - guard;
    if h <= 0. {
        return false;
    }
    let Shape::Arc {
        c, radius, sweep, ..
    } = s.shape
    else {
        // A capsule is convex: its vertices decide.
        return polygon.iter().all(|&v| shape_distance(&s.shape, v) <= h);
    };
    // The bounding ball inside the tube: the distance to a set is
    // 1-Lipschitz.
    let n = polygon.len() as f64;
    let mid = [
        polygon.iter().map(|p| p[0]).sum::<f64>() / n,
        polygon.iter().map(|p| p[1]).sum::<f64>() / n,
    ];
    let extent = polygon.iter().map(|&v| distance(mid, v)).fold(0., f64::max);
    if shape_distance(&s.shape, mid) + extent + guard <= h {
        return true;
    }
    // Inside the annulus (the outer disk is convex, so the vertices decide;
    // the inner bound is the polygon's distance from the centre) ...
    let full = sweep.abs() >= TAU;
    if polygon.iter().any(|&v| distance(v, c) > radius + h) {
        return false;
    }
    if full && radius <= h {
        return true;
    }
    if radius <= h || polygon_distance(polygon, c) < radius - h {
        return false;
    }
    if full {
        return true;
    }
    in_span(s, polygon, s.error + guard)
}

/// Whether the polygon is inside the angular span of the sweep's arc path,
/// where the nearest point of the path is the radial one. A span of at most a
/// half turn is a convex cone (two half-planes); a wider one is tried as three
/// such cones. `pad`: how far inside its two ends.
fn in_span(s: &ClearedSweep, polygon: &[Point], pad: f64) -> bool {
    let Shape::Arc {
        c, angle, sweep, ..
    } = s.shape
    else {
        return false;
    };
    let start = if sweep >= 0. { angle } else { angle + sweep };
    let span = sweep.abs();
    let within = |from: f64, to: f64| {
        let d0 = [(start + from).cos(), (start + from).sin()];
        let d1 = [(start + to).cos(), (start + to).sin()];
        polygon.iter().all(|&v| {
            let w = [v[0] - c[0], v[1] - c[1]];
            cross(d0, w) >= pad && cross(w, d1) >= pad
        })
    };
    if span <= PI {
        within(0., span)
    } else {
        within(0., span / 2.) || within(span / 2., span) || within(span / 4., 3. * span / 4.)
    }
}

/// The side of a sweep's path a section's path keeps to (certificate 2).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Side {
    /// Of a line: 1 to the right of it, -1 to the left.
    Line(f64),
    /// Of the circle of an arc.
    Inside,
    Outside,
}

/// The section's path: a line, or an arc about a centre.
#[derive(Clone, Copy)]
struct Path {
    a: Point,
    b: Point,
    /// Centre, radius, start angle and signed sweep.
    arc: Option<(Point, f64, f64, f64)>,
}
impl Path {
    /// Whether the arc passes, or may pass, the direction `d` from its centre.
    fn faces(&self, d: Point) -> bool {
        let Some((_, _, angle, sweep)) = self.arc else {
            return false;
        };
        let start = if sweep >= 0. { angle } else { angle + sweep };
        let off = (d[1].atan2(d[0]) - start).rem_euclid(TAU);
        let pad = 1e-6;
        off <= sweep.abs() + pad || off >= TAU - pad
    }
}

/// The corners of a polygon round `q`: for an arc of less than a third of a
/// turn its ends and where its tangents meet. None: a longer arc.
fn round(q: &Path) -> Option<Vec<Point>> {
    let mut corners = vec![q.a, q.b];
    if let Some((c, rho, angle, sweep)) = q.arc {
        if sweep.abs() > 2. {
            return None;
        }
        let out = rho / (sweep / 2.).cos();
        let middle = angle + sweep / 2.;
        corners.push([c[0] + out * middle.cos(), c[1] + out * middle.sin()]);
    }
    Some(corners)
}

/// Whether the disk about the end `e` of a path holds what the convex polygon
/// has of a section, no wider than `radius`, whose path is within `round`
/// (certificate 3).
fn holds_behind(e: Point, radius: f64, round: &[Point], polygon: &[Point], last: f64) -> bool {
    round.iter().all(|q| {
        let q = [q[0] - e[0], q[1] - e[1]];
        polygon
            .iter()
            .all(|x| (x[0] - e[0]) * q[0] + (x[1] - e[1]) * q[1] <= radius * last)
    })
}

/// The sides of the path of `s` all of `q` keeps to, `last` being the last
/// digits of the coordinates.
fn sides(s: &ClearedSweep, q: &Path, last: f64) -> [Option<Side>; 2] {
    match s.shape {
        Shape::Line { a, unit, .. } => {
            // How far a point is over the line from its right side, or for -1
            // from its left.
            let over = |right: f64, p: Point| right * cross(unit, [p[0] - a[0], p[1] - a[1]]);
            [1., -1.].map(|right| {
                let ends = [q.a, q.b].iter().all(|&p| over(right, p) <= last);
                let middle = q.arc.is_none_or(|(c, rho, _, _)| {
                    let towards = [-right * unit[1], right * unit[0]];
                    over(right, c) + rho <= last || !q.faces(towards)
                });
                (ends && middle).then_some(Side::Line(right))
            })
        }
        Shape::Arc {
            c: centre, radius, ..
        } => {
            let ends = [q.a, q.b].map(|p| distance(p, centre));
            let (near, far) = match q.arc {
                None => {
                    let d = [q.b[0] - q.a[0], q.b[1] - q.a[1]];
                    let w = [centre[0] - q.a[0], centre[1] - q.a[1]];
                    let l = d[0] * d[0] + d[1] * d[1];
                    let t = if l > 0. {
                        ((w[0] * d[0] + w[1] * d[1]) / l).clamp(0., 1.)
                    } else {
                        0.
                    };
                    let foot = [q.a[0] + t * d[0], q.a[1] + t * d[1]];
                    (distance(foot, centre), ends[0].max(ends[1]))
                }
                Some((c, rho, _, _)) => {
                    let to = [centre[0] - c[0], centre[1] - c[1]];
                    let apart = distance(c, centre);
                    let concentric = apart <= last;
                    let near = if concentric || q.faces(to) {
                        (apart - rho).abs()
                    } else {
                        ends[0].min(ends[1])
                    };
                    let far = if concentric || q.faces([-to[0], -to[1]]) {
                        apart + rho
                    } else {
                        ends[0].max(ends[1])
                    };
                    (near, far)
                }
            };
            [
                (far <= radius + last).then_some(Side::Inside),
                (near >= radius - last).then_some(Side::Outside),
            ]
        }
    }
}

/// Whether the sweep holds what the convex polygon has of a section whose path
/// keeps to `side` of the sweep's own, and is no wider than it (certificate 2).
fn holds_beside(s: &ClearedSweep, side: Side, polygon: &[Point], guard: f64, last: f64) -> bool {
    let h = s.radius - s.error - guard;
    if h <= 0. {
        return false;
    }
    let beyond = (2. * s.radius * last).sqrt();
    match (s.shape.clone(), side) {
        (
            Shape::Line {
                a, unit, length, ..
            },
            Side::Line(right),
        ) => polygon.iter().all(|v| {
            let w = [v[0] - a[0], v[1] - a[1]];
            let along = w[0] * unit[0] + w[1] * unit[1];
            along >= -beyond && along <= length + beyond && right * cross(unit, w) >= -h
        }),
        (
            Shape::Arc {
                c, radius, sweep, ..
            },
            Side::Inside,
        ) => {
            (radius <= h && sweep.abs() >= TAU
                || radius > h && polygon_distance(polygon, c) >= radius - h)
                && (sweep.abs() >= TAU || in_span(s, polygon, -beyond))
        }
        (
            Shape::Arc {
                c, radius, sweep, ..
            },
            Side::Outside,
        ) => {
            polygon.iter().all(|&v| distance(v, c) <= radius + h)
                && (sweep.abs() >= TAU || in_span(s, polygon, -beyond))
        }
        _ => false,
    }
}

/// Where the section may start over the floor of the sweeps that hold it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Floor {
    /// Clear of it, by the sweep's path error: a holder, a shoulder, or any
    /// part with a face that would come down on the floor.
    Clear,
    /// On it, to the last digits of the heights: the tool where its flutes
    /// end, no wider than the cutter. A level as deep as the flutes are long
    /// leaves its floor exactly there in the next one, and the tool has no
    /// face there to meet it with: what is over that floor is what the sweep
    /// removed, what is under it the flutes cut (#727).
    FlutesEnd,
    /// On it: no *new removal* by a flat cutter at a constant declared Z.
    /// Horizontal lines and XY arcs have exact constant Z; their
    /// endpoint/radius error is in XY only.
    FlatCut,
}

/// Whether the sweeps in `supports` prove the section clear of stock inside
/// the XY rectangle `stock` (module documentation: the claim and its proof).
/// `supports` must hold every committed sweep whose reach meets the
/// section's; others only cost time. Whatever the `floor`, the XY sweep is
/// expanded/shrunk by both curves' full errors.
pub(crate) fn contains(
    supports: &[&ClearedSweep],
    section: Section<'_>,
    stock: [Point; 2],
    work: &mut u64,
    cancel: &impl CancelSignal,
    floor: Floor,
) -> Result<bool, String> {
    let Section {
        curve,
        radius,
        bottom,
        error,
    } = section;
    if cancel.is_cancelled() {
        return Err("swept clearance proof cancelled".into());
    }
    if floor == Floor::FlatCut && !super::flat(curve) {
        return Ok(false);
    }
    if *work == 0 || !radius_ok(radius) || !bottom.is_finite() || !error.is_finite() || error < 0. {
        return Ok(false);
    }
    *work -= 1;
    let eligible: Vec<&ClearedSweep> = supports
        .iter()
        .copied()
        .filter(|s| match floor {
            Floor::Clear => bottom >= s.clear_from(),
            Floor::FlutesEnd => s.starts_on_floor(bottom),
            Floor::FlatCut => bottom >= s.floor,
        })
        .collect();
    if eligible
        .iter()
        .any(|s| (floor != Floor::FlatCut || bottom >= s.clear_from()) && s.repeats(curve, radius))
    {
        return Ok(true);
    }
    let (a3, b3) = (curve.start(), curve.end());
    let (a, b) = ([a3[0], a3[1]], [b3[0], b3[1]]);
    let reach = radius + error;
    let mut scale = reach;
    for v in a.into_iter().chain(b).chain(stock[0]).chain(stock[1]) {
        scale = scale.max(v.abs());
    }
    // An end of Q on a path of a sweep no narrower (certificate 1).
    let on_a_path = |p: Point| eligible.iter().any(|s| radius <= s.radius && s.on_path(p));
    let mut path = Path { a, b, arc: None };
    let mut tiles: Vec<(Tile, u8)> = vec![];
    match *curve {
        Curve::Line { .. } if a == b => {
            if on_a_path(a) {
                return Ok(true);
            }
            disk(a, reach, &mut tiles);
        }
        Curve::Line { .. } => {
            // One coordinate is strictly monotone along the line: the
            // stretches of Q on collinear sweeps are intervals of it, and
            // comparing them is exact.
            let k = usize::from((b[1] - a[1]).abs() > (b[0] - a[0]).abs());
            let (lo, hi) = (a[k].min(b[k]), a[k].max(b[k]));
            let mut covered: Vec<[f64; 2]> = eligible
                .iter()
                .filter(|s| radius <= s.radius)
                .filter_map(|s| s.collinear_extent(a, b, k))
                .map(|[x, y]| [x.max(lo), y.min(hi)])
                .filter(|[x, y]| x <= y)
                .collect();
            covered.sort_by(|x, y| x[0].total_cmp(&y[0]));
            // Uncovered stretches, and whether each end is a covered point.
            let mut gaps: Vec<([f64; 2], [bool; 2])> = vec![];
            let (mut cursor, mut held) = (lo, false);
            for [x, y] in covered {
                if x > cursor {
                    gaps.push(([cursor, x], [held, true]));
                }
                if y >= cursor {
                    cursor = y;
                    held = true;
                }
            }
            if cursor < hi {
                gaps.push(([cursor, hi], [held, false]));
            }
            if gaps.is_empty() {
                return Ok(true);
            }
            let length = distance(a, b);
            let d = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
            for (gap, held) in gaps {
                // Path parameters of the gap's ends. An end at a covered
                // point is moved a little into the covered stretch, far
                // more than the rounding of the parameter; an end of Q
                // itself gets its disk.
                let mut t = [0, 1].map(|i| {
                    let t = (gap[i] - a[k]) / (b[k] - a[k]);
                    if held[i] {
                        t
                    } else {
                        let end = if gap[i] == a[k] { a } else { b };
                        if !on_a_path(end) {
                            disk(end, reach, &mut tiles);
                        }
                        t.round()
                    }
                });
                if t[0] > t[1] {
                    t.swap(0, 1);
                }
                let pad = 1e-9;
                tiles.push((
                    Tile::Rect {
                        o: a,
                        d,
                        s: [(t[0] - pad).max(0.) * length, (t[1] + pad).min(1.) * length],
                        u: [-reach, reach],
                    },
                    0,
                ));
            }
        }
        Curve::Arc {
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        } => {
            let c = [center[0], center[1]];
            let rho = distance(a, c);
            if !rho.is_finite() || !sweep_rad.is_finite() {
                return Ok(false);
            }
            scale = scale.max(c[0].abs()).max(c[1].abs()).max(rho + reach);
            let span = sweep_rad.abs().min(TAU);
            let angle = (a[1] - c[1]).atan2(a[0] - c[0]);
            let start = if sweep_rad >= 0. { angle } else { angle - span };
            let pieces = (span / FRAC_PI_2).ceil().max(1.);
            for i in 0..pieces as usize {
                tiles.push((
                    Tile::Sector {
                        c,
                        t: [
                            start + span * i as f64 / pieces,
                            start + span * (i + 1) as f64 / pieces,
                        ],
                        r: [(rho - reach).max(0.), rho + reach],
                    },
                    0,
                ));
            }
            path.arc = Some((c, rho, angle, sweep_rad.clamp(-TAU, TAU)));
            // The declared end is within the path error of the analytic
            // one, and `reach` includes that error.
            for end in [a, b] {
                if !on_a_path(end) {
                    disk(end, reach, &mut tiles);
                }
            }
        }
        _ => return Ok(false),
    }
    let guard = 4096. * f64::EPSILON * (1. + scale);
    let last = 64. * f64::EPSILON * (1. + scale);
    let beside: Vec<[Option<Side>; 2]> = eligible
        .iter()
        .map(|s| {
            if radius <= s.radius {
                sides(s, &path, last)
            } else {
                [None; 2]
            }
        })
        .collect();
    let round = round(&path);
    let mut budget = TILES;
    let mut hint = 0;
    while let Some((tile, depth)) = tiles.pop() {
        if cancel.is_cancelled() {
            return Err("swept clearance proof cancelled".into());
        }
        if budget == 0 || *work == 0 {
            return Ok(false);
        }
        budget -= 1;
        *work -= 1;
        let polygon = clip(tile.polygon(), stock);
        if polygon.is_empty() {
            continue;
        }
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut mid = [0.; 2];
        for p in &polygon {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
                mid[k] += p[k] / polygon.len() as f64;
            }
        }
        // A sweep holding the polygon holds its box within its own.
        let may_hold =
            |s: &ClearedSweep| (0..2).all(|k| lo[k] >= s.bounds[0][k] && hi[k] <= s.bounds[1][k]);
        let behind = |s: &ClearedSweep| {
            radius <= s.radius
                && s.ends()
                    .iter()
                    .any(|&e| distance(e, mid) <= s.radius + s.error + guard)
        };
        let n = eligible.len();
        // Every candidate tested costs work; out of it, the scan stops and
        // the section is not proven (a witness past the budget proves nothing).
        let mut exhausted = false;
        let witness = (0..n).map(|i| (hint + i) % n).find(|&i| {
            let s = eligible[i];
            let whole = may_hold(s);
            // (On the side it keeps to, the polygon may stand out.)
            let sided = beside[i] != [None; 2]
                && shape_distance(&s.shape, mid) <= s.radius + s.error + guard;
            if !whole && !sided && !behind(s) {
                return false;
            }
            if *work == 0 {
                exhausted = true;
                return true;
            }
            *work -= 1;
            whole && holds(s, &polygon, guard)
                || sided
                    && beside[i]
                        .iter()
                        .flatten()
                        .any(|&side| holds_beside(s, side, &polygon, guard, last))
                || behind(s)
                    && round.as_ref().is_some_and(|round| {
                        s.ends()
                            .iter()
                            .any(|&e| holds_behind(e, s.radius, round, &polygon, last))
                    })
        });
        if exhausted {
            return Ok(false);
        }
        if let Some(i) = witness {
            hint = i;
            continue;
        }
        // The polygon's centre (inside it, and inside the stock) outside
        // every sweep: no subdivision can prove this section.
        if eligible
            .iter()
            .all(|s| shape_distance(&s.shape, mid) > s.radius + s.error + guard)
        {
            return Ok(false);
        }
        if depth >= DEPTH || tile.extent() <= 8. * guard {
            return Ok(false);
        }
        for half in tile.split() {
            tiles.push((half, depth + 1));
        }
    }
    Ok(true)
}

/// f64 words of an encoded [`ClearedPass`].
pub(crate) const PASS_WORDS: usize = 11;
/// The most turns a pass may take about its centre (as `Curve::prepare`).
const TURNS: f64 = 1000.;

/// What a committed pass emptied that was not level or whose cutter is not
/// flat (module documentation: certificate 5): along its path, the disk of the
/// cutter's radius from a height that runs linearly between its two ends. Like
/// a [`ClearedSweep`], a premise to add only after its stock transaction
/// committed; unlike one, no floor that was cut: nothing but [`follows`] reads
/// it.
#[derive(Clone, Debug)]
pub(crate) struct ClearedPass {
    shape: Shape,
    /// Empty from here up, at the path's start and at its end.
    heights: [f64; 2],
    radius: f64,
    error: f64,
    bounds: [Point; 2],
}

/// The last digits of coordinates up to `scale`, about 1e-12 mm.
pub(super) fn last_digits(scale: f64) -> f64 {
    64. * f64::EPSILON * (1. + scale)
}

/// A stretch `t` of the section's path lying on a pass's own, and the height
/// from which the pass left it empty at either end of it.
struct Stretch {
    t: [f64; 2],
    height: [f64; 2],
}

impl ClearedPass {
    pub(super) fn new(
        a: Point,
        b: Point,
        arc: Option<(Point, f64)>,
        heights: [f64; 2],
        radius: f64,
        error: f64,
    ) -> Option<Self> {
        let finite = |v: &f64| v.is_finite() && v.abs() <= 1e7;
        if !a.iter().chain(&b).chain(&heights).all(finite)
            || !radius_ok(radius)
            || !(0. ..=1.).contains(&error)
        {
            return None;
        }
        let pad = radius + error;
        let (shape, bounds) = match arc {
            None => {
                let d = [b[0] - a[0], b[1] - a[1]];
                let length = d[0].hypot(d[1]);
                if length == 0. {
                    return None;
                }
                (
                    Shape::Line {
                        a,
                        b,
                        unit: [d[0] / length, d[1] / length],
                        length,
                    },
                    [
                        std::array::from_fn(|k| a[k].min(b[k]) - pad),
                        std::array::from_fn(|k| a[k].max(b[k]) + pad),
                    ],
                )
            }
            Some((c, sweep)) => {
                if !c.iter().all(finite) || !sweep.is_finite() || sweep == 0. {
                    return None;
                }
                let rho = distance(a, c);
                let angle = (a[1] - c[1]).atan2(a[0] - c[0]);
                let end = [
                    c[0] + rho * (angle + sweep).cos(),
                    c[1] + rho * (angle + sweep).sin(),
                ];
                if !radius_ok(rho) || sweep.abs() > TURNS * TAU || distance(end, b) > error {
                    return None;
                }
                (
                    Shape::Arc {
                        a,
                        b,
                        c,
                        radius: rho,
                        angle,
                        sweep,
                    },
                    // (The whole circle's box: an index, never a premise.)
                    [
                        std::array::from_fn(|k| c[k] - rho - pad),
                        std::array::from_fn(|k| c[k] + rho + pad),
                    ],
                )
            }
        };
        Some(Self {
            shape,
            heights,
            radius,
            error,
            bounds,
        })
    }
    /// What `motion` empties, of a cutter whose full `radius` begins
    /// `full_from` above its tip and lasts to the end of its flutes, where
    /// nothing stood above them: a line that is not straight up or down, or an
    /// arc or helix about the tool's axis.
    pub(crate) fn from_motion(
        motion: &Motion,
        radius: f64,
        full_from: f64,
        tolerance_mm: f64,
    ) -> Option<Self> {
        let arc = match motion.curve {
            Curve::Line { .. } => None,
            Curve::Arc {
                center,
                plane: Plane::Xy,
                sweep_rad,
                ..
            }
            | Curve::Helix {
                center,
                plane: Plane::Xy,
                sweep_rad,
                ..
            } => Some(([center[0], center[1]], sweep_rad)),
            _ => return None,
        };
        let (a, b) = (motion.curve.start(), motion.curve.end());
        Self::new(
            [a[0], a[1]],
            [b[0], b[1]],
            arc,
            [a[2] + full_from, b[2] + full_from],
            radius,
            crate::verification::path_error(motion, tolerance_mm),
        )
    }
    /// A level pass of a flat cutter, as one.
    pub(crate) fn level(sweep: &ClearedSweep) -> Self {
        Self {
            shape: sweep.shape.clone(),
            heights: [sweep.floor; 2],
            radius: sweep.radius,
            error: sweep.error,
            bounds: sweep.bounds,
        }
    }
    pub(super) fn shape(&self) -> &Shape {
        &self.shape
    }
    pub(super) fn heights(&self) -> [f64; 2] {
        self.heights
    }
    pub(super) fn radius(&self) -> f64 {
        self.radius
    }
    pub(super) fn error(&self) -> f64 {
        self.error
    }
    /// Outer XY box of what it emptied.
    pub(crate) fn bounds(&self) -> [Point; 2] {
        self.bounds
    }
    /// The lowest height it emptied anything from.
    pub(crate) fn lowest(&self) -> f64 {
        self.heights[0].min(self.heights[1])
    }
    /// Exact words for a producer checkpoint (`decode` rebuilds the identical
    /// pass): tag (0 line, 1 arc) and [`PASS_WORDS`] values.
    pub(crate) fn encode(&self) -> (u8, [f64; PASS_WORDS]) {
        let (tag, a, b, c, sweep) = match self.shape {
            Shape::Line { a, b, .. } => (0, a, b, [0.; 2], 0.),
            Shape::Arc { a, b, c, sweep, .. } => (1, a, b, c, sweep),
        };
        let [from, to] = self.heights;
        (
            tag,
            [
                a[0],
                a[1],
                b[0],
                b[1],
                c[0],
                c[1],
                sweep,
                from,
                to,
                self.radius,
                self.error,
            ],
        )
    }
    /// Rebuild a pass from `encode`'s words, refusing any no motion gives.
    pub(crate) fn decode(tag: u8, w: [f64; PASS_WORDS]) -> Result<Self, String> {
        let arc = match tag {
            0 if w[4..7] == [0.; 3] => Some(None),
            1 => Some(Some(([w[4], w[5]], w[6]))),
            _ => None,
        };
        arc.and_then(|arc| Self::new([w[0], w[1]], [w[2], w[3]], arc, [w[7], w[8]], w[9], w[10]))
            .ok_or_else(|| "invalid checkpoint cleared pass".into())
    }
    /// The height at `share` of its path.
    fn height(&self, share: f64) -> f64 {
        let [from, to] = self.heights;
        if share >= 1. {
            to
        } else {
            from + (to - from) * share.max(0.)
        }
    }
    /// The lowest height from which it left the disk about `p` empty, if `p`
    /// is a point of its path to the last digits (`last`).
    fn over(&self, p: Point, last: f64) -> Option<f64> {
        match self.shape {
            Shape::Line {
                a, unit, length, ..
            } => {
                let w = [p[0] - a[0], p[1] - a[1]];
                let along = (w[0] * unit[0] + w[1] * unit[1]).clamp(0., length);
                let foot = [a[0] + along * unit[0], a[1] + along * unit[1]];
                (distance(p, foot) <= last).then(|| self.height(along / length))
            }
            Shape::Arc {
                a,
                b,
                c,
                radius,
                angle,
                sweep,
            } => {
                let mut lowest = f64::INFINITY;
                if p == a {
                    lowest = self.heights[0];
                }
                if p == b {
                    lowest = lowest.min(self.heights[1]);
                }
                if (distance(p, c) - radius).abs() <= last {
                    // Every pass by that direction, of a helix of many turns.
                    let turn = (p[1] - c[1]).atan2(p[0] - c[0]) - angle;
                    let pad = last / radius;
                    let (lo, hi) = (sweep.min(0.) - pad, sweep.max(0.) + pad);
                    let mut k = ((lo - turn) / TAU).ceil();
                    while turn + k * TAU <= hi {
                        lowest = lowest.min(self.height((turn + k * TAU) / sweep));
                        k += 1.;
                    }
                }
                lowest.is_finite().then_some(lowest)
            }
        }
    }
    /// The stretches of `way` that lie on its path, to the last digits.
    fn stretches(&self, way: &Way, last: f64, out: &mut Vec<Stretch>) {
        match (&self.shape, way.arc) {
            _ if way.arc.is_none() && way.a == way.b => {
                if let Some(height) = self.over(way.a, last) {
                    out.push(Stretch {
                        t: [0., 1.],
                        height: [height; 2],
                    });
                }
            }
            (
                Shape::Line {
                    a, unit, length, ..
                },
                None,
            ) => {
                let d = [way.b[0] - way.a[0], way.b[1] - way.a[1]];
                let from = |t: f64| [way.a[0] + t * d[0] - a[0], way.a[1] + t * d[1] - a[1]];
                let along = |t: f64| {
                    let w = from(t);
                    w[0] * unit[0] + w[1] * unit[1]
                };
                let (s0, s1) = (along(0.), along(1.));
                if s0 == s1 {
                    return;
                }
                let at = |s: f64| ((s - s0) / (s1 - s0)).clamp(0., 1.);
                // Beside it altogether: the clamped ends would be one point.
                if s0.max(s1) < 0. || s0.min(s1) > *length {
                    return;
                }
                let (x, y) = (at(0.), at(*length));
                let t = [x.min(y), x.max(y)];
                if t.iter().all(|&t| cross(*unit, from(t)).abs() <= last) {
                    out.push(Stretch {
                        t,
                        height: t.map(|t| self.height(along(t) / length)),
                    });
                }
            }
            (
                &Shape::Arc {
                    c,
                    radius,
                    angle,
                    sweep,
                    ..
                },
                Some((center, rho, start, turn)),
            ) => {
                if distance(c, center) > last || (radius - rho).abs() > last {
                    return;
                }
                // The turns that bring the two ranges of angle together. (One
                // too many meets it in no stretch.)
                let ends = |from: f64, by: f64| [from.min(from + by), from.max(from + by)];
                let ([p0, p1], [q0, q1]) = (ends(angle, sweep), ends(start, turn));
                let mut k = ((q0 - p1) / TAU).floor();
                while p0 + k * TAU <= q1 {
                    let (lo, hi) = (q0.max(p0 + k * TAU), q1.min(p1 + k * TAU));
                    if lo <= hi {
                        let mut found = [lo, hi].map(|v| {
                            (
                                ((v - start) / turn).clamp(0., 1.),
                                self.height((v - k * TAU - angle) / sweep),
                            )
                        });
                        if turn < 0. {
                            found.reverse();
                        }
                        out.push(Stretch {
                            t: found.map(|f| f.0),
                            height: found.map(|f| f.1),
                        });
                    }
                    k += 1.;
                }
            }
            _ => {}
        }
    }
}

/// The section's path in plan: a line (or a point), or an arc as (centre,
/// radius, start angle, signed sweep).
struct Way {
    a: Point,
    b: Point,
    arc: Option<(Point, f64, f64, f64)>,
}

/// Whether every point of a section's path lies on a pass's, as wide at least
/// and emptied from no higher than the section's bottom there: certificate 5
/// of the module documentation, for the whole path or not at all. The section
/// starts `height` over the tip of `curve` and is no wider than `radius`.
/// `reach` is the largest coordinate there is in play besides the curve's.
pub(crate) fn follows(
    passes: &[&ClearedPass],
    curve: &Curve,
    radius: f64,
    height: f64,
    reach: f64,
    floor: Floor,
) -> bool {
    let (start, end): (Vec3, Vec3) = (curve.start(), curve.end());
    let (a, b) = ([start[0], start[1]], [end[0], end[1]]);
    let arc = match *curve {
        Curve::Line { .. } => None,
        Curve::Arc {
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            center,
            plane: Plane::Xy,
            sweep_rad,
            ..
        } => {
            let c = [center[0], center[1]];
            Some((
                c,
                distance(a, c),
                (a[1] - c[1]).atan2(a[0] - c[0]),
                sweep_rad,
            ))
        }
        _ => return false,
    };
    let bottoms = [start[2] + height, end[2] + height];
    if floor == Floor::FlatCut
        || !radius_ok(radius)
        || !reach.is_finite()
        || !start
            .iter()
            .chain(&end)
            .chain(&bottoms)
            .all(|v| v.is_finite())
        || arc.is_some_and(|(c, rho, _, sweep)| {
            !c.iter().all(|v| v.is_finite())
                || !radius_ok(rho)
                || !sweep.is_finite()
                || sweep == 0.
                || sweep.abs() > TURNS * TAU
        })
    {
        return false;
    }
    let mut scale = reach.abs().max(radius);
    for v in start.iter().chain(&end) {
        scale = scale.max(v.abs());
    }
    if let Some((c, rho, ..)) = arc {
        scale = scale.max(c[0].abs()).max(c[1].abs()).max(rho);
    }
    let last = last_digits(scale);
    // How much higher than the pass's own the section must start, or how much
    // lower it may.
    let lift = |pass: &ClearedPass, h: f64, bottom: f64| match floor {
        Floor::Clear => pass.error,
        _ => -last_digits(h.abs().max(bottom.abs())),
    };
    let way = Way { a, b, arc };
    let mut found = vec![];
    let mut proven: Vec<[f64; 2]> = vec![];
    for pass in passes.iter().filter(|p| radius <= p.radius) {
        found.clear();
        pass.stretches(&way, last, &mut found);
        for s in &found {
            // How far the section is over what the pass left, linear between.
            let over: [f64; 2] = std::array::from_fn(|i| {
                let bottom = if s.t[i] >= 1. {
                    bottoms[1]
                } else {
                    bottoms[0] + (bottoms[1] - bottoms[0]) * s.t[i]
                };
                bottom - s.height[i] - lift(pass, s.height[i], bottom)
            });
            let zero = || s.t[0] + (s.t[1] - s.t[0]) * (over[0] / (over[0] - over[1]));
            match over.map(|o| o >= 0.) {
                [true, true] => proven.push(s.t),
                [true, false] => proven.push([s.t[0], zero()]),
                [false, true] => proven.push([zero(), s.t[1]]),
                [false, false] => {}
            }
        }
    }
    let climb = end[2] - start[2];
    let length = match arc {
        None => distance(a, b).hypot(climb),
        Some((_, rho, _, sweep)) => (rho * sweep).hypot(climb),
    };
    let gap = if length > 0. { last / length } else { 0. };
    proven.sort_by(|x, y| x[0].total_cmp(&y[0]));
    let mut covered = 0.;
    for [from, to] in proven {
        if from > covered + gap {
            return false;
        }
        covered = to.max(covered);
    }
    if covered < 1. - gap {
        return false;
    }
    // The declared end of an arc, where that is not its analytic one.
    arc.is_none_or(|(c, rho, angle, sweep)| {
        let (sin, cos) = (angle + sweep).sin_cos();
        distance([c[0] + rho * cos, c[1] + rho * sin], b) <= last
            || passes.iter().any(|p| {
                radius <= p.radius
                    && p.over(b, last)
                        .is_some_and(|h| bottoms[1] - h - lift(p, h, bottoms[1]) >= 0.)
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::MoveKind;

    const STOCK: [Point; 2] = [[0., 0.], [200., 100.]];
    /// The passes in these tests cut at Z5; a section's bottom a little
    /// above that floor is over emptied columns.
    const B: f64 = 5.1;

    fn motion(curve: Curve) -> Motion {
        Motion {
            id: 1,
            operation: "op".into(),
            tool: "t".into(),
            kind: MoveKind::Cut,
            curve,
            feed_mm_min: Some(600.),
            axis: Default::default(),
        }
    }
    fn line(a: Point, b: Point, z: f64) -> Motion {
        motion(Curve::Line {
            start: [a[0], a[1], z],
            end: [b[0], b[1], z],
        })
    }
    fn arc(a: Point, b: Point, c: Point, sweep: f64, z: f64) -> Motion {
        motion(Curve::Arc {
            start: [a[0], a[1], z],
            end: [b[0], b[1], z],
            center: [c[0], c[1], z],
            plane: Plane::Xy,
            sweep_rad: sweep,
        })
    }
    fn sweeps(cuts: &[(Motion, f64)]) -> Vec<ClearedSweep> {
        cuts.iter()
            .map(|(m, r)| ClearedSweep::from_motion(m, *r, 1e-5).unwrap())
            .collect()
    }
    /// The proof, and the tiles it took.
    fn proof(cuts: &[ClearedSweep], m: &Motion, radius: f64, bottom: f64) -> (bool, u64) {
        let mut work = 1 << 40;
        let proven = contains(
            &cuts.iter().collect::<Vec<_>>(),
            Section {
                curve: &m.curve,
                radius,
                bottom,
                error: crate::verification::path_error(m, 1e-5),
            },
            STOCK,
            &mut work,
            &crate::stock::NEVER,
            Floor::Clear,
        )
        .unwrap();
        (proven, (1 << 40) - work)
    }
    fn proven(cuts: &[ClearedSweep], m: &Motion, radius: f64, bottom: f64) -> bool {
        proof(cuts, m, radius, bottom).0
    }

    /// Where the flutes end, what is over them may start on the floor of the
    /// level above, to the last digits and no further; a face may not.
    #[test]
    fn the_end_of_the_flutes_may_stand_on_the_floor() {
        // Heights as a planner works them out: 26 - 3 x 1.3 and what is
        // 1.3 over the next level.
        let floor = 26. - 3. * 1.3;
        let on = (26. - 4. * 1.3) + 1.3;
        let quarter = arc([60., 50.], [70., 60.], [60., 60.], PI / 2., floor);
        let s = sweeps(&[
            (line([20., 50.], [60., 50.], floor), 5.),
            (quarter.clone(), 5.),
        ]);
        let all: Vec<_> = s.iter().collect();
        let stands = |m: &Motion, radius: f64, bottom: f64, floor: Floor| {
            contains(
                &all,
                Section {
                    curve: &m.curve,
                    radius,
                    bottom,
                    error: crate::verification::path_error(m, 1e-5),
                },
                STOCK,
                &mut 100_000,
                &crate::stock::NEVER,
                floor,
            )
            .unwrap()
        };
        // On the path of the line, on the arc's, and beside them both.
        let beside = line([30., 51.], [50., 49.5], floor);
        for (m, radius) in [
            (&line([25., 50.], [55., 50.], floor), 5.),
            (&quarter, 5.),
            (&beside, 3.),
        ] {
            assert!(stands(m, radius, on, Floor::FlutesEnd), "{m:?}");
            assert!(!stands(m, radius, on, Floor::Clear), "{m:?}");
            // A nanometre into the floor is into it.
            assert!(!stands(m, radius, on - 1e-6, Floor::FlutesEnd), "{m:?}");
            assert!(stands(m, radius, on + 1e-3, Floor::Clear), "{m:?}");
        }
        // It is still held to the way the passes cleared.
        assert!(!stands(&beside, 5., on, Floor::FlutesEnd));
    }

    /// A proof needs the work it takes: with any smaller budget it is not
    /// proven, even when the budget runs out in the last tile's witness scan
    /// (the last visit of a successful proof is a witness test).
    #[test]
    fn a_proof_short_of_work_is_not_proven() {
        let cuts = sweeps(&[(line([90., 50.], [110., 50.], 5.), 4.)]);
        let m = arc([100.5, 50.], [100.5, 50.], [100., 50.], TAU, 6.);
        let (ok, needed) = proof(&cuts, &m, 1., B);
        assert!(ok && needed > 1, "{ok} {needed}");
        for budget in 0..needed {
            let mut work = budget;
            let proven = contains(
                &cuts.iter().collect::<Vec<_>>(),
                Section {
                    curve: &m.curve,
                    radius: 1.,
                    bottom: B,
                    error: crate::verification::path_error(&m, 1e-5),
                },
                STOCK,
                &mut work,
                &crate::stock::NEVER,
                Floor::Clear,
            )
            .unwrap();
            assert!(
                !proven,
                "proven with {budget} of the {needed} visits it takes"
            );
        }
    }
    /// Independent of the proof: sample the section's sweep densely and
    /// test each point against every sweep's footprint, by the distance
    /// from the point to the cut's path written out here.
    fn sampled(cuts: &[(Motion, f64)], m: &Motion, radius: f64, bottom: f64, slack: f64) -> bool {
        let at = |m: &Motion, t: f64| -> Point {
            match m.curve {
                Curve::Line { start, end } => [
                    start[0] + t * (end[0] - start[0]),
                    start[1] + t * (end[1] - start[1]),
                ],
                Curve::Arc {
                    start,
                    center,
                    sweep_rad,
                    ..
                } => {
                    let r = (start[0] - center[0]).hypot(start[1] - center[1]);
                    let angle = (start[1] - center[1]).atan2(start[0] - center[0]) + t * sweep_rad;
                    [center[0] + r * angle.cos(), center[1] + r * angle.sin()]
                }
                _ => unreachable!(),
            }
        };
        let away = |cut: &Motion, x: Point| -> f64 {
            let ends = distance(at(cut, 0.), x).min(distance(at(cut, 1.), x));
            match cut.curve {
                Curve::Line { start, end } => {
                    let e = [end[0] - start[0], end[1] - start[1]];
                    let w = [x[0] - start[0], x[1] - start[1]];
                    let t = (w[0] * e[0] + w[1] * e[1]) / (e[0] * e[0] + e[1] * e[1]);
                    if (0. ..=1.).contains(&t) {
                        (w[0] * e[1] - w[1] * e[0]).abs() / e[0].hypot(e[1])
                    } else {
                        ends
                    }
                }
                Curve::Arc {
                    start,
                    center,
                    sweep_rad,
                    ..
                } => {
                    let r = (start[0] - center[0]).hypot(start[1] - center[1]);
                    let from = (start[1] - center[1]).atan2(start[0] - center[0]);
                    let turn = ((x[1] - center[1]).atan2(x[0] - center[0]) - from).rem_euclid(TAU);
                    let on = if sweep_rad >= 0. {
                        turn <= sweep_rad
                    } else {
                        TAU - turn <= -sweep_rad
                    };
                    if on {
                        ((x[0] - center[0]).hypot(x[1] - center[1]) - r).abs()
                    } else {
                        ends
                    }
                }
                _ => unreachable!(),
            }
        };
        (0..=400).all(|i| {
            let q = at(m, i as f64 / 400.);
            (0..=6).all(|ring| {
                (0..72).all(|j| {
                    let angle = TAU * j as f64 / 72.;
                    let rho = radius * ring as f64 / 6.;
                    let x = [q[0] + rho * angle.cos(), q[1] + rho * angle.sin()];
                    (0..2).any(|k| x[k] < STOCK[0][k] || x[k] > STOCK[1][k])
                        || cuts.iter().any(|(cut, r)| {
                            cut.curve.start()[2] <= bottom && away(cut, x) <= r + slack
                        })
                })
            })
        })
    }

    /// The issue's case: a section as wide as the cutter, where the layers
    /// above cut, on a path that repeats none of theirs.
    #[test]
    fn an_equal_radius_section_inside_the_passes_above_is_proven() {
        // Three passes of a 12 mm cutter at Z5, 6 mm apart: a wall pass at
        // y = 40 (stock beyond y = 46 is uncut) and two further out.
        let cuts = [
            (line([20., 40.], [150., 40.], 5.), 6.),
            (line([20., 34.], [150., 34.], 5.), 6.),
            (line([20., 28.], [150., 28.], 5.), 6.),
        ];
        let s = sweeps(&cuts);
        // 2 um, 0.05 mm and 2 mm inside the wall pass (a drafted wall).
        for inside in [0.002, 0.05, 2.] {
            let m = line([30., 40. - inside], [140., 40. - inside], 1.);
            let (ok, tiles) = proof(&s, &m, 6., B);
            assert!(ok, "{inside} mm inside the wall pass");
            assert!(tiles < 2_000, "{tiles} tiles for {inside} mm");
            assert!(sampled(&cuts, &m, 6., B, 1e-9));
        }
        // A hair towards the wall: the section would enter uncut stock.
        for outside in [1e-4, 0.05] {
            let m = line([30., 40. + outside], [140., 40. + outside], 1.);
            assert!(!proven(&s, &m, 6., B), "{outside} mm into the wall");
            assert!(!sampled(&cuts, &m, 6., B, 0.));
        }
        // Oblique across the passes, staying inside them.
        let m = line([40., 30.], [130., 38.], 1.);
        assert!(proven(&s, &m, 6., B));
        assert!(sampled(&cuts, &m, 6., B, 1e-9));
        // The same, running out of the cut at its far end.
        let m = line([40., 30.], [152., 38.], 1.);
        assert!(!proven(&s, &m, 6., B));
        assert!(!sampled(&cuts, &m, 6., B, 0.));
        // Below the floor the passes cut, nothing is proven.
        let m = line([30., 39.], [140., 39.], 1.);
        assert!(proven(&s, &m, 6., B) && !proven(&s, &m, 6., 4.999));
        // Nor at the floor itself: a sweep proves its column empty from
        // its floor plus its error.
        assert!(!proven(&s, &m, 6., 5.) && proven(&s, &m, 6., 5.0001));
        // A section wider than the cutter, 2 um inside the wall pass, is
        // not: it would enter the wall.
        let m = line([30., 39.998], [140., 39.998], 1.);
        assert!(proven(&s, &m, 6., B) && !proven(&s, &m, 6.01, B));
    }

    /// #160 (the scenarios of the proof this one replaces,
    /// `EngagementScene::clear_path`): a section is proven against the
    /// union of the committed sweeps along the move's own path, not against
    /// one sweep it repeats.
    #[test]
    fn a_swept_section_is_proven_by_the_union_of_committed_sweeps() {
        // Two overlapping diagonal passes at Z5, cutter radius 5.
        let a = line([20., 20.], [80., 60.], 5.);
        let b = line([70., 55.], [150., 30.], 5.);
        let one = sweeps(&[(a.clone(), 5.)]);
        let s = sweeps(&[(a.clone(), 5.), (b.clone(), 5.)]);
        // A section a little slimmer than the cutter along part of one pass.
        let along = line([30., 26.666666666666668], [60., 46.666666666666664], 5.);
        assert!(proven(&s, &along, 4.9, B));
        // A path from one pass into the other: the first sweep alone does
        // not hold it, the union does.
        let across = line([74., 56.], [78., 52.5], 5.);
        assert!(!proven(&one, &across, 2., B));
        assert!(proven(&s, &across, 2., B));
        assert!(proven(&s, &across, 2., 7.));
        // Below the floor the sweeps cleared, nothing is proven.
        assert!(!proven(&s, &across, 2., 4.9));
        // Wider than what was cut, or off the cut: refused.
        assert!(!proven(&s, &along, 5.01, B));
        assert!(!proven(&s, &line([30., 30.], [60., 50.], 5.), 5., B));
        // Outside the stock everything is air.
        assert!(proven(&s, &line([-30., -20.], [-10., -20.], 5.), 5., 0.));
        // No work, no proof.
        let all: Vec<_> = s.iter().collect();
        let section = Section {
            curve: &a.curve,
            radius: 5.,
            bottom: B,
            error: 2e-5,
        };
        assert!(
            !contains(
                &all,
                section,
                STOCK,
                &mut 0,
                &crate::stock::NEVER,
                Floor::Clear
            )
            .unwrap()
        );
    }

    /// No margin at all: the section runs on the passes' own paths, across
    /// their joints, and is proven by exact path identity.
    #[test]
    fn a_path_on_several_collinear_sweeps_is_proven_without_margin() {
        // One wall pass committed as three moves (0.1 + 0.2 is not 0.3:
        // the joints are whatever the planner produced).
        let y = 0.1 + 0.2;
        let cuts = [
            (line([20., y], [50.5, y], 5.), 6.),
            (line([50.5, y], [90.25, y], 5.), 6.),
            (line([120., y], [90.25, y], 5.), 6.),
        ];
        let s = sweeps(&cuts);
        // Across both joints; a diagonal one too.
        assert!(proven(&s, &line([30., y], [110., y], 1.), 6., B));
        assert!(proven(&s, &line([110., y], [30., y], 1.), 6., B));
        assert!(proven(&s, &line([20., y], [120., y], 3.), 6., B));
        let d = [
            (line([10., 10.], [30., 20.], 5.), 6.),
            (line([30., 20.], [70., 40.], 5.), 6.),
        ];
        assert!(proven(
            &sweeps(&d),
            &line([20., 15.], [60., 35.], 1.),
            6.,
            B
        ));
        // A vertical move (a plunge) at a point of a pass.
        assert!(proven(&s, &line([50.5, y], [50.5, y], 1.), 6., B));
        // Beyond the passes' end, or with a gap between them: not proven.
        assert!(!proven(&s, &line([30., y], [120.001, y], 1.), 6., B));
        assert!(!proven(&s[..1], &line([30., y], [60., y], 1.), 6., B));
        let gap = [cuts[0].clone(), cuts[2].clone()];
        assert!(!proven(
            &sweeps(&gap),
            &line([30., y], [110., y], 1.),
            6.,
            B
        ));
        // #228: a nanometre over the line is not proven: being inside the
        // combined path error does not establish containment. (The other side
        // of these rows is outside the stock.)
        for off in [y + 1e-9, y + 1e-6] {
            let near = line([30., off], [110., off], 1.);
            assert!((off - y).abs() < s[0].error + crate::verification::path_error(&near, 1e-5));
            assert!(!proven(&s, &near, 6., B), "offset {} mm", off - y);
        }
        // A last digit is what one wall laid out twice differs by, and on the
        // near side a section is in what the row cut (#725).
        for off in [f64::from_bits(y.to_bits() + 1), y - 1e-6] {
            let near = line([30., off], [110., off], 5.);
            assert!(proven(&s, &near, 6., B), "offset {} mm", off - y);
            assert!(sampled(&cuts, &near, 6., B, 1e-12), "offset {} mm", off - y);
        }
        // A wider section, or one below the floor.
        assert!(!proven(&s, &line([30., y], [110., y], 1.), 6.000001, B));
        assert!(!proven(&s, &line([30., y], [110., y], 1.), 6., 4.9));
        // Partly on the pass, then off into a region two other passes cut.
        let more = [
            cuts[0].clone(),
            (line([50.5, y], [50.5, 60.], 5.), 6.),
            (line([56., -3.], [56., 60.], 5.), 6.),
            (line([62., -3.], [62., 60.], 5.), 6.),
        ];
        let turn = line([30., y], [57., y], 1.);
        assert!(proven(&sweeps(&more), &turn, 6., B));
        assert!(sampled(&more, &turn, 6., B, 1e-9));
        assert!(!proven(&sweeps(&more[..2]), &turn, 6., B));
    }

    /// Arcs: the corner of a drafted wall, a little inside the corner arc
    /// of the layer above, with the passes further out.
    #[test]
    fn an_arc_inside_the_arcs_above_is_proven() {
        let corner =
            |c: Point, r: f64, z: f64| arc([c[0] + r, c[1]], [c[0], c[1] + r], c, FRAC_PI_2, z);
        // Corner arcs about (100, 50), 8 and 14 mm, with their leading
        // and trailing lines.
        let cuts = [
            (corner([100., 50.], 8., 5.), 6.),
            (corner([100., 50.], 14., 5.), 6.),
            (line([108., 20.], [108., 50.], 5.), 6.),
            (line([114., 20.], [114., 50.], 5.), 6.),
            (line([100., 58.], [60., 58.], 5.), 6.),
            (line([100., 64.], [60., 64.], 5.), 6.),
        ];
        let s = sweeps(&cuts);
        for inside in [0.02, 0.5] {
            // The part's corner moved out by `inside` on both axes.
            let m = corner([100. + inside, 50. + inside], 8., 1.);
            let (ok, tiles) = proof(&s, &m, 6., B);
            assert!(ok, "{inside} mm");
            assert!(tiles < 4_000, "{tiles} tiles for {inside} mm");
            assert!(sampled(&cuts, &m, 6., B, 1e-9));
        }
        // Towards the corner: into uncut stock.
        let m = corner([100. - 0.02, 50. - 0.02], 8., 1.);
        assert!(!proven(&s, &m, 6., B));
        assert!(!sampled(&cuts, &m, 6., B, 0.));
        // The identical arc is the exact repeat.
        assert!(proven(&s, &corner([100., 50.], 8., 1.), 6., B));
        // A helix down the same circle, which is on one side of it (the arc
        // is not repeated: no margin), and one inside both arcs' cut.
        let helix = |r: f64| {
            motion(Curve::Helix {
                start: [100. + r, 50., 9.],
                end: [100., 50. + r, 1.],
                center: [100., 50., 9.],
                plane: Plane::Xy,
                sweep_rad: FRAC_PI_2,
            })
        };
        assert!(proven(&s, &helix(8.), 6., B));
        let flat = corner([100., 50.], 8., 5.);
        assert!(sampled(&cuts, &flat, 6., B, 1e-9));
        // A little wider than the arc on the side of the part.
        assert!(!proven(&s, &helix(8. - 1e-9), 6., B));
        assert!(proven(&s, &helix(11.), 6., B));
    }

    /// Three cutter disks round a point leave an island between them: the
    /// boundary of a section's disk can be covered while its inside is not.
    #[test]
    fn an_uncut_island_inside_the_section_is_found() {
        let dot = |p: Point| (line(p, [p[0] + 1e-3, p[1]], 5.), 6.);
        let r = 6.6;
        let cuts: Vec<_> = (0..3)
            .map(|i| {
                let a = TAU * i as f64 / 3.;
                dot([100. + r * a.cos(), 50. + r * a.sin()])
            })
            .collect();
        let s = sweeps(&cuts);
        // The centre (100, 50) is 6.6 mm from each: uncut. A 1 mm section
        // there is inside the island; a 4 mm one has its edge covered.
        let plunge = line([100., 50.], [100., 50.], 1.);
        assert!(!proven(&s, &plunge, 1., B));
        assert!(!proven(&s, &plunge, 4., B));
        // With the centre cut too, it is proven.
        let mut all = cuts.clone();
        all.push(dot([100., 50.]));
        assert!(proven(&sweeps(&all), &plunge, 4., B));
    }

    #[test]
    fn outside_the_stock_is_air_and_limits_prove_nothing() {
        let cuts = [(line([-10., 40.], [50., 40.], 5.), 6.)];
        let s = sweeps(&cuts);
        // Wholly outside the stock: nothing to meet.
        assert!(proven(&s, &line([-30., -20.], [-10., -20.], 1.), 6., 0.));
        // Entering along the cut from outside.
        assert!(proven(&s, &line([-30., 39.9], [40., 39.9], 1.), 5.8, B));
        let m = line([10., 39.5], [40., 39.5], 1.);
        let all: Vec<_> = s.iter().collect();
        let section = || Section {
            curve: &m.curve,
            radius: 5.,
            bottom: B,
            error: 2e-5,
        };
        assert!(
            contains(
                &all,
                section(),
                STOCK,
                &mut 1_000,
                &crate::stock::NEVER,
                Floor::Clear
            )
            .unwrap()
        );
        assert!(
            !contains(
                &all,
                section(),
                STOCK,
                &mut 1,
                &crate::stock::NEVER,
                Floor::Clear
            )
            .unwrap()
        );
        assert!(contains(&all, section(), STOCK, &mut 1_000, &|| true, Floor::Clear).is_err());
        assert!(
            !contains(
                &[],
                section(),
                STOCK,
                &mut 1_000,
                &crate::stock::NEVER,
                Floor::Clear
            )
            .unwrap()
        );
    }

    /// A pass that rolls onto a wall ends tangent to the path cut along it,
    /// with nothing to spare: a line, the inside and the outside of an arc, and
    /// a way straight up to the wall. A hair past the wall's path, or where the
    /// wall was not cut that far, it is not proven.
    #[test]
    fn a_pass_that_ends_on_a_walls_path_is_proven_without_margin() {
        // A field of rows from Y40 up to the wall's path at Y60 (radius 4).
        let mut cuts: Vec<(Motion, f64)> = (0..=7)
            .map(|i| {
                let y = 40. + 2.5 * f64::from(i);
                (line([40., y], [120., y], 5.), 4.)
            })
            .collect();
        cuts.push((line([40., 60.], [120., 60.], 5.), 4.));
        let field = sweeps(&cuts);
        let deep = |m: Motion| proven(&field, &m, 4., B);
        // Quarter turns onto the wall, to either hand, of several radii.
        for rho in [0.3, 2., 7.] {
            assert!(deep(arc(
                [80. + rho, 60. - rho],
                [80., 60.],
                [80., 60. - rho],
                FRAC_PI_2,
                6.
            )));
            assert!(deep(arc(
                [80. - rho, 60. - rho],
                [80., 60.],
                [80., 60. - rho],
                -FRAC_PI_2,
                6.
            )));
            // And away from it again, the same way back.
            assert!(deep(arc(
                [80., 60.],
                [80. - rho, 60. - rho],
                [80., 60. - rho],
                FRAC_PI_2,
                6.
            )));
            // A micrometre too far.
            let up = 1e-3;
            assert!(!deep(arc(
                [80. + rho, 60. + up - rho],
                [80., 60. + up],
                [80., 60. + up - rho],
                FRAC_PI_2,
                6.
            )));
            // Through the top and down again: past the wall's end at X120.
            assert!(
                !deep(arc(
                    [119. + rho, 60. - rho],
                    [119., 60.],
                    [119., 60. - rho],
                    FRAC_PI_2,
                    6.
                )) || rho < 0.5
            );
        }
        assert!(deep(line([75., 52.], [80., 60.], 6.)));
        // A wall cut in pieces, one of them laid out a last digit off, and a
        // pass along it as near inside as it gets.
        let mut pieces = cuts[..8].to_vec();
        for (x0, x1, y) in [
            (40., 71.3, 60.),
            (71.3, 95.7, 60.00000000000001),
            (95.7, 120., 60.),
        ] {
            pieces.push((line([x0, 60.], [x1, y], 5.), 4.));
        }
        let pieces = sweeps(&pieces);
        for off in [0., 1e-14, 1e-9, 1e-5, 1e-3] {
            let along = line([50., 60. - off], [110., 60. - off], 6.);
            assert!(proven(&pieces, &along, 4., B), "{off}");
        }
        assert!(!proven(
            &pieces,
            &line([50., 60.00001], [110., 60.00001], 6.),
            4.,
            B
        ));
        // Into an inside corner, a hair inside the two walls that meet there,
        // straight and rolling in.
        let mut corner = cuts.clone();
        corner.push((line([120., 60.], [120., 40.], 5.), 4.));
        let corner = sweeps(&corner);
        for off in [0., 1e-9, 1e-5, 1e-3] {
            let (x, y) = (120. - off, 60. - off);
            assert!(
                proven(&corner, &line([112., y], [x, y], 6.), 4., B),
                "{off}"
            );
            assert!(proven(&corner, &line([x, y], [x, 50.], 6.), 4., B), "{off}");
            assert!(
                proven(&corner, &line([113., 54.], [x, y], 6.), 4., B),
                "{off}"
            );
            let onto = arc([x - 2., y - 2.], [x, y], [x, y - 2.], -FRAC_PI_2, 6.);
            assert!(proven(&corner, &onto, 4., B), "{off}");
        }
        for past in [
            line([112., 60.], [120.00001, 60.], 6.),
            line([113., 54.], [120.00001, 60.], 6.),
        ] {
            assert!(!proven(&corner, &past, 4., B));
        }
        assert!(deep(line([75., 59.9999], [80., 60.], 6.)));
        assert!(!deep(line([75., 60.0001], [80., 60.], 6.)));

        // Round walls: rings about (100, 50), rolled onto from within and from
        // outside.
        let ring = |r: f64| {
            (
                arc([100. + r, 50.], [100. + r, 50.], [100., 50.], TAU, 5.),
                4.,
            )
        };
        let inside = sweeps(&[ring(1.), ring(4.), ring(7.), ring(10.)]);
        let onto = arc([106., 46.], [110., 50.], [106., 50.], FRAC_PI_2, 6.);
        assert!(proven(&inside, &onto, 4., B));
        assert!(!proven(&inside, &onto, 4.001, B));
        let outside = sweeps(&[ring(20.), ring(23.), ring(26.), ring(29.)]);
        let onto = arc([125., 55.], [120., 50.], [125., 50.], FRAC_PI_2, 6.);
        assert!(proven(&outside, &onto, 4., B));
        // The pillar between them stands.
        assert!(!proven(
            &outside,
            &arc(
                [125., 55.],
                [119., 50.],
                [125., 49.166666666666664],
                1.4,
                6.
            ),
            4.,
            B
        ));
    }

    /// Whatever is proven is inside what was cut: random fields of passes and
    /// moves that end on, beside and past their paths, point by point.
    #[test]
    fn what_one_side_of_a_path_proves_is_cut() {
        let mut state = 0x1234_5678_9abc_def1_u64;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut yes, mut no) = (0, 0);
        for _ in 0..90 {
            let mut cuts = vec![];
            let n = 2 + (next() * 5.) as usize;
            let round = next() < 0.4;
            for i in 0..n {
                let step = 2.4 * i as f64;
                cuts.push(if round {
                    let r = 6. + step;
                    let from = TAU * next();
                    let sweep = if next() < 0.5 { TAU } else { 2. + 4. * next() };
                    let at = |t: f64| [90. + r * t.cos(), 50. + r * t.sin()];
                    let end = if sweep == TAU {
                        at(from)
                    } else {
                        at(from + sweep)
                    };
                    (arc(at(from), end, [90., 50.], sweep, 5.), 3.)
                } else {
                    let (x0, x1) = (70. + 6. * next(), 100. + 12. * next());
                    (line([x0, 40. + step], [x1, 40. + step], 5.), 3.)
                });
            }
            let field = sweeps(&cuts);
            for _ in 0..12 {
                // Onto a point of one of the paths, tangent or not.
                let (cut, _) = &cuts[(next() * n as f64) as usize];
                let path = cut.curve.prepare(1e-6).unwrap();
                let t = next();
                let (p, q) = (
                    path.position(t).unwrap(),
                    path.position((t + 1e-4).min(1.)).unwrap(),
                );
                let mut heading = (q[1] - p[1]).atan2(q[0] - p[0]);
                if next() < 0.3 {
                    heading += 1.5 * (next() - 0.5);
                }
                let mut end = [p[0], p[1]];
                if !round {
                    // Exactly on the row.
                    end[1] = cut.curve.start()[1];
                }
                let m = if next() < 0.6 {
                    let side = if next() < 0.5 { 1. } else { -1. };
                    let rho = 0.3 + 5. * next();
                    let c = [
                        end[0] - side * rho * heading.sin(),
                        end[1] + side * rho * heading.cos(),
                    ];
                    let sweep = 0.3 + 1.6 * next();
                    let from = (end[1] - c[1]).atan2(end[0] - c[0]) - side * sweep;
                    arc(
                        [c[0] + rho * from.cos(), c[1] + rho * from.sin()],
                        end,
                        c,
                        side * sweep,
                        6.,
                    )
                } else {
                    let l = 1. + 5. * next();
                    line(
                        [end[0] - l * heading.cos(), end[1] - l * heading.sin()],
                        end,
                        6.,
                    )
                };
                let radius = if next() < 0.7 { 3. } else { 2.9 };
                if proven(&field, &m, radius, B) {
                    yes += 1;
                    assert!(sampled(&cuts, &m, radius, B, 1e-9), "{m:?} over {cuts:?}");
                } else {
                    no += 1;
                }
            }
        }
        assert!(yes > 90 && no > 90, "{yes} proven, {no} not");
    }

    /// An independent account of what a cut empties: whether the point `x` at
    /// height `z` is over a place of its path within `r` of it from where it
    /// was at `z` or lower. `r` and the height from which the cutter is that
    /// wide are the cutter's.
    fn emptied(cut: &Curve, [r, full]: [f64; 2], x: Point, z: f64, slack: f64) -> bool {
        let (a, b) = (cut.start(), cut.end());
        let within = r + slack;
        // The lowest the cut was over a part `from`..`to` of its path.
        let low = |from: f64, to: f64| {
            let at = |t: f64| a[2] + t * (b[2] - a[2]) + full;
            from <= to && at(from).min(at(to)) <= z + slack
        };
        match *cut {
            Curve::Line { .. } => {
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0].hypot(d[1]);
                let w = [x[0] - a[0], x[1] - a[1]];
                let (along, off) = (
                    (w[0] * d[0] + w[1] * d[1]) / l,
                    (w[0] * d[1] - w[1] * d[0]) / l,
                );
                if off.abs() > within {
                    return false;
                }
                let half = (within * within - off * off).sqrt();
                low(((along - half) / l).max(0.), ((along + half) / l).min(1.))
            }
            Curve::Arc {
                center, sweep_rad, ..
            }
            | Curve::Helix {
                center, sweep_rad, ..
            } => {
                let rho = (a[0] - center[0]).hypot(a[1] - center[1]);
                let w = [x[0] - center[0], x[1] - center[1]];
                let d = w[0].hypot(w[1]);
                let cos = (rho * rho + d * d - within * within) / (2. * rho * d);
                if cos > 1. {
                    return false;
                }
                let half = if cos <= -1. { PI } else { cos.acos() };
                let sign = sweep_rad.signum();
                let from = (a[1] - center[1]).atan2(a[0] - center[0]);
                let turn = sign * (w[1].atan2(w[0]) - from);
                let span = sweep_rad.abs();
                (-3..=3).any(|k| {
                    let middle = turn + TAU * f64::from(k);
                    low(
                        ((middle - half) / span).max(0.),
                        ((middle + half) / span).min(1.),
                    )
                })
            }
        }
    }
    /// Whether everything within `radius` of `curve`, from `height` over its
    /// tip up, is where one of the cuts emptied it, sampled densely.
    fn over_the_cuts(
        cuts: &[(Curve, [f64; 2])],
        curve: &Curve,
        radius: f64,
        height: f64,
        slack: f64,
    ) -> bool {
        let (a, b) = (curve.start(), curve.end());
        let at = |t: f64| -> (Point, f64) {
            let z = a[2] + t * (b[2] - a[2]) + height;
            match *curve {
                Curve::Line { .. } => ([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])], z),
                Curve::Arc {
                    center, sweep_rad, ..
                }
                | Curve::Helix {
                    center, sweep_rad, ..
                } => {
                    let rho = (a[0] - center[0]).hypot(a[1] - center[1]);
                    let angle = (a[1] - center[1]).atan2(a[0] - center[0]) + t * sweep_rad;
                    let p = [center[0] + rho * angle.cos(), center[1] + rho * angle.sin()];
                    (p, z)
                }
            }
        };
        (0..=200).all(|i| {
            let (q, z) = at(i as f64 / 200.);
            (0..=4).all(|ring| {
                (0..36).all(|j| {
                    let angle = TAU * j as f64 / 36.;
                    let rho = radius * ring as f64 / 4.;
                    let x = [q[0] + rho * angle.cos(), q[1] + rho * angle.sin()];
                    cuts.iter()
                        .any(|(cut, tool)| emptied(cut, *tool, x, z, slack))
                })
            })
        })
    }
    fn passes(cuts: &[(Curve, [f64; 2])]) -> Vec<ClearedPass> {
        cuts.iter()
            .filter_map(|(c, [r, full])| {
                ClearedPass::from_motion(&motion(c.clone()), *r, *full, 1e-5)
            })
            .collect()
    }
    fn followed(cuts: &[(Curve, [f64; 2])], curve: &Curve, radius: f64, height: f64) -> bool {
        let passes = passes(cuts);
        let all: Vec<_> = passes.iter().collect();
        follows(&all, curve, radius, height, 100., Floor::FlutesEnd)
    }
    fn sloped(a: Vec3, b: Vec3) -> Curve {
        Curve::Line { start: a, end: b }
    }
    /// About `c`, from the angle `from` by `sweep`, `rho` from it, the tip
    /// going from one height to the other.
    fn round_about(c: Point, rho: f64, from: f64, sweep: f64, [z0, z1]: [f64; 2]) -> Curve {
        let at = |t: f64, z: f64| [c[0] + rho * t.cos(), c[1] + rho * t.sin(), z];
        let (start, end) = (at(from, z0), at(from + sweep, z1));
        let (center, plane, sweep_rad) = ([c[0], c[1], z0], Plane::Xy, sweep);
        if z0 == z1 {
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            }
        } else {
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            }
        }
    }

    /// Certificate 5 on straight ways: level and sloped passes on one line,
    /// each point under one of them, and every near miss.
    #[test]
    fn a_line_over_sloped_and_level_passes_of_the_same_line_is_proven() {
        const R: f64 = 4.;
        const FLAT: [f64; 2] = [R, 0.];
        // A wall's line that no binary number lies on, and a point of it.
        let on = |s: f64, z: f64| [3. + s * 0.6, 7. + s * 0.8, z];
        // What a level leaves on both sides of a tab, and on its flank.
        let cuts = vec![
            (sloped(on(0., 11.), on(20., 11.)), FLAT),
            (sloped(on(20., 11.), on(26., 17.)), FLAT),
            (sloped(on(40., 17.), on(26., 17.)), FLAT),
        ];
        // The level under it, 5 deeper, whose flank starts 5 earlier: the
        // flutes end 5 over its tip, exactly on what the level above left.
        let next = [
            sloped(on(0., 6.), on(15., 6.)),
            sloped(on(15., 6.), on(26., 17.)),
            sloped(on(26., 17.), on(15., 6.)),
            sloped(on(26., 17.), on(40., 17.)),
            // Straight up at a point of it.
            sloped(on(20., 6.), on(20., 30.)),
        ];
        for curve in &next {
            assert!(followed(&cuts, curve, R, 5.), "{curve:?}");
            assert!(over_the_cuts(&cuts, curve, R, 5., 1e-9), "{curve:?}");
            // Wider than the cutter.
            assert!(!followed(&cuts, curve, R + 1e-9, 5.), "{curve:?}");
        }
        // A nanometre lower than what was left, anywhere.
        for curve in [&next[0], &next[4]] {
            assert!(!followed(&cuts, curve, R, 5. - 1e-9), "{curve:?}");
            assert!(!over_the_cuts(&cuts, curve, R, 5. - 1e-6, 0.));
        }
        // On the flank there is room, but not 5.1 of it at its foot.
        assert!(followed(&cuts, &next[1], R, 5.));
        assert!(!followed(&cuts, &sloped(on(15., 5.9), on(26., 17.)), R, 5.));
        // A face needs the passes' path error between.
        let kept = passes(&cuts);
        let all: Vec<_> = kept.iter().collect();
        for (height, proven) in [(5., false), (5. + 1e-6, false), (5.001, true)] {
            let clear = follows(&all, &next[0], R, height, 100., Floor::Clear);
            assert_eq!(clear, proven, "{height}");
        }
        // Without the flank; with a gap of a nanometre before it; with one
        // beside the line by as much; with one that lies the other way.
        let whole = sloped(on(5., 8.), on(35., 14.));
        assert!(followed(&cuts, &whole, R, 5.));
        for flank in [
            None,
            Some(sloped(on(20. + 1e-9, 11.), on(26., 17.))),
            Some(sloped(
                [on(20., 11.)[0] + 1e-9, on(20., 11.)[1], 11.],
                [on(26., 17.)[0] + 1e-9, on(26., 17.)[1], 17.],
            )),
            Some(sloped(on(20., 17.), on(26., 11.))),
        ] {
            let mut cuts = cuts.clone();
            cuts.remove(1);
            cuts.extend(flank.map(|f| (f, FLAT)));
            assert!(!followed(&cuts, &whole, R, 5.), "{:?}", cuts.last());
        }
        // Past the end of the passes by a nanometre, and before their start.
        assert!(!followed(
            &cuts,
            &sloped(on(5., 8.), on(40. + 1e-9, 17.)),
            R,
            5.
        ));
        assert!(!followed(
            &cuts,
            &sloped(on(-1e-9, 8.), on(35., 17.)),
            R,
            5.
        ));
        assert!(!followed(&[], &whole, R, 5.));
    }

    /// Certificate 5 round a corner: any stretch of a pass's circle, up or
    /// down it, over helices and arcs that meet; not another circle.
    #[test]
    fn a_stretch_of_an_arc_over_passes_of_the_same_circle_is_proven() {
        const R: f64 = 4.;
        const FLAT: [f64; 2] = [R, 0.];
        let c = [20.1, -10.3];
        let about = |from: f64, sweep: f64, z: [f64; 2]| round_about(c, 5., from, sweep, z);
        // One quarter turn in three pieces, over the turn where angles jump.
        let cuts = vec![
            (about(2.6, 0.3, [11., 11.]), FLAT),
            (about(2.9, 0.4, [11., 13.]), FLAT),
            (about(4.2, -0.9, [13., 13.]), FLAT),
        ];
        for (curve, height) in [
            (about(2.6, 1.6, [6., 11.]), 5.),
            (about(4.2, -1.6, [8., 8.]), 5.),
            (about(2.7, 0.1, [6., 6.]), 5.),
            (about(3.2, 0.2, [7.5, 9.]), 5.),
            (about(3.0, 0.1, [6.5, 7.]), 5.),
        ] {
            assert!(followed(&cuts, &curve, R, height), "{curve:?}");
            assert!(over_the_cuts(&cuts, &curve, R, height, 1e-9), "{curve:?}");
            assert!(!followed(&cuts, &curve, R + 1e-9, height), "{curve:?}");
        }
        for (why, curve) in [
            ("too low at one end", about(2.6, 1.6, [8. - 1e-9; 2])),
            ("past the end", about(2.6, 1.6 + 1e-9, [6., 11.])),
            ("before the start", about(2.6 - 1e-9, 1.6, [6., 11.])),
            ("the long way round", about(2.6, 1.6 - TAU, [8., 8.])),
            (
                "a wider circle",
                round_about(c, 5. + 1e-9, 2.7, 0.1, [8., 8.]),
            ),
            (
                "another centre",
                round_about([c[0], c[1] + 1e-9], 5., 2.7, 0.1, [8., 8.]),
            ),
        ] {
            assert!(!followed(&cuts, &curve, R, 5.), "{why}");
        }
        // The chord of a stretch lies on no pass.
        let (a, b) = (cuts[0].0.start(), cuts[0].0.end());
        assert!(!followed(
            &cuts,
            &sloped([a[0], a[1], 8.], [b[0], b[1], 8.]),
            R,
            5.
        ));
        // Down a helix of three turns, the last of them flat: a plunge at its
        // start finds what the lowest turn left.
        let helix = vec![
            (round_about(c, 5., 0.4, 3. * TAU, [20., 11.]), FLAT),
            (round_about(c, 5., 0.4, TAU, [11., 11.]), FLAT),
        ];
        let start = round_about(c, 5., 0.4, 1., [0., 0.]).start();
        let down = |z: f64| sloped([start[0], start[1], 30.], [start[0], start[1], z]);
        assert!(followed(&helix, &down(6.), R, 5.));
        assert!(!followed(&helix, &down(5.9), R, 5.));
        let turn = |z| round_about(c, 5., 0.4, -TAU, z);
        assert!(followed(&helix, &turn([6., 7.]), R, 5.));
        assert!(!followed(&helix[..1], &turn([6., 6.]), R, 5.));
        assert!(followed(&helix[..1], &turn([9., 9.]), R, 5.));

        // An arc whose declared end lies off its circle, as far as a motion
        // may have it, ends there: another that ends in the same point is
        // held by it, and nothing else is.
        let off = |curve: Curve, by: f64| {
            let Curve::Arc {
                start,
                mut end,
                center,
                plane,
                sweep_rad,
            } = curve
            else {
                unreachable!()
            };
            end[0] += by;
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            }
        };
        let end = (off(about(2.6, 1., [11., 11.]), 1e-6), FLAT);
        let part = about(3.1, 0.5, [6., 6.]);
        assert!(followed(
            std::slice::from_ref(&end),
            &off(part.clone(), 1e-6),
            R,
            5.
        ));
        assert!(!followed(
            std::slice::from_ref(&end),
            &off(part, 2e-6),
            R,
            5.
        ));
    }

    /// A cutter that is not flat leaves its corner: what is over its pass is
    /// empty from where it first has its full width.
    #[test]
    fn a_rounded_cutters_pass_counts_from_its_full_width() {
        const R: f64 = 4.;
        let level = |z: f64| sloped([0., 0., z], [30., 0., z]);
        for full in [R, 1., 2.5] {
            let cuts = [(level(20.), [R, full])];
            // Levels of 6 under flutes of 6 and the corner.
            assert!(followed(&cuts, &level(14.), R, 6. + full), "{full}");
            assert!(over_the_cuts(&cuts, &level(14.), R, 6. + full, 1e-9));
            assert!(!followed(&cuts, &level(14.), R, 6. + full - 1e-9), "{full}");
            // A slimmer section would clear the corner where it stands; the
            // proof does not say so.
            assert!(!followed(&cuts, &level(14.), 1., 6.), "{full}");
        }
        // No pass at all of one that goes straight down, or stays in place.
        let down = sloped([0., 0., 9.], [0., 0., 2.]);
        assert!(ClearedPass::from_motion(&motion(down), R, 0., 1e-5).is_none());
        let upright = Curve::Arc {
            start: [0., 0., 9.],
            end: [4., 0., 5.],
            center: [4., 0., 9.],
            plane: Plane::Xz,
            sweep_rad: -FRAC_PI_2,
        };
        assert!(ClearedPass::from_motion(&motion(upright.clone()), R, 0., 1e-5).is_none());
        assert!(!followed(&[(level(0.), [R, 0.])], &upright, 1., 50.));
    }

    /// The moves a contour makes over its holding tabs, on straights and round
    /// corners, at every level: each is over what the level before left at
    /// that point of the loop, however high the tab and however its flank cuts
    /// a corner's arc into pieces. A loop at an angle, so that no coordinate
    /// is a round number.
    #[test]
    fn every_move_over_tabs_follows_the_level_above() {
        use crate::{
            pocket::Stroke,
            profiles::{TabPlan, tabbed_loop},
        };
        const R: f64 = 4.;
        const FLUTES: f64 = 10.;
        let quarter = R * FRAC_PI_2;
        for tilt in [0., 0.4] {
            let turned = |x: f64, y: f64| {
                let (s, c) = f64::sin_cos(tilt);
                [50.3 + c * x - s * y, 41.7 + s * x + c * y]
            };
            let straight = |a: Point, b: Point| Stroke {
                a: turned(a[0], a[1]),
                b: turned(b[0], b[1]),
                arc: None,
            };
            let corner = |a: Point, b: Point, c: Point| Stroke {
                a: turned(a[0], a[1]),
                b: turned(b[0], b[1]),
                arc: Some((turned(c[0], c[1]), FRAC_PI_2)),
            };
            // Round a 40 x 20 part, the cutter's radius off it.
            let ring = [
                straight([-20., -14.], [20., -14.]),
                corner([20., -14.], [24., -10.], [20., -10.]),
                straight([24., -10.], [24., 10.]),
                corner([24., 10.], [20., 14.], [20., 10.]),
                straight([20., 14.], [-20., 14.]),
                corner([-20., 14.], [-24., 10.], [-20., 10.]),
                straight([-24., 10.], [-24., -10.]),
                corner([-24., -10.], [-20., -14.], [-20., -10.]),
            ];
            // In the middle of a side and of a corner, and of two corners.
            let second = 60. + 1.5 * quarter;
            let places = [
                vec![20., second],
                vec![40. + quarter / 2., 100. + 2.5 * quarter],
            ];
            for centers in &places {
                for high in [3., 6., 9., 12.] {
                    for ramp in [true, false] {
                        for step in [5., 8., 10.] {
                            let plan = TabPlan {
                                top: 2. + high,
                                half: 2. + R,
                                ramp,
                                centers: vec![centers.clone()],
                            };
                            let mut cuts: Vec<(Curve, [f64; 2])> = vec![];
                            let (mut z, mut asked) = (26., 0);
                            while z > 2. {
                                z = f64::max(z - step, 2.);
                                let moves =
                                    tabbed_loop(&ring, z, z, Some((&plan, centers)), &[]).unwrap();
                                let what = format!("{high} high, ramp {ramp}, Z{z} of {step}");
                                for (curve, _) in &moves {
                                    let tip = curve.start()[2].min(curve.end()[2]);
                                    // Over the stock's top there is nothing.
                                    if tip + FLUTES < 26. {
                                        asked += 1;
                                        assert!(
                                            followed(&cuts, curve, R, FLUTES),
                                            "{what}: {curve:?}"
                                        );
                                    }
                                }
                                cuts.extend(moves.into_iter().map(|(c, _)| (c, [R, 0.])));
                            }
                            assert!(asked >= 8, "{asked}");
                        }
                    }
                }
            }
        }
    }

    /// Whatever certificate 5 proves was emptied: random passes along one line
    /// or one circle and some a little off it, level and sloped, flat and
    /// rounded, against moves along the same, point by point.
    #[test]
    fn what_follows_a_path_was_emptied_there() {
        let mut state = 0x0fed_cba9_8765_4321_u64;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut yes, mut no) = ([0; 2], [0; 2]);
        for round in 0..400 {
            let curved = round % 2 == 1;
            let origin = [20. + 10. * next(), 20. + 10. * next()];
            let heading = TAU * next();
            let rho = 3. + 6. * next();
            // The place `s` mm along the way, `off` to its left.
            let curve = |from: f64, to: f64, off: f64, z: [f64; 2]| {
                if curved {
                    let (start, sweep) = (heading + from / rho, (to - from) / rho);
                    round_about(origin, rho + off, start, sweep, z)
                } else {
                    let (s, c) = heading.sin_cos();
                    let at = |t: f64, z: f64| {
                        [origin[0] + t * c - off * s, origin[1] + t * s + off * c, z]
                    };
                    sloped(at(from, z[0]), at(to, z[1]))
                }
            };
            let mut cuts = vec![];
            // Joined end to end over the whole way, or any stretches of it.
            let joined = next() < 0.6;
            let (mut from, mut z) = (0., 5. + 3. * next());
            for _ in 0..2 + (next() * 5.) as usize {
                let (to, end) = (from + 2. + 6. * next(), 5. + 3. * next());
                let ends = if next() < 0.4 { [z, z] } else { [z, end] };
                let full = if next() < 0.3 { 1. } else { 0. };
                let off = if next() < 0.15 {
                    [1e-9, -1e-6, 1e-3, 0.4][(4. * next()) as usize]
                } else {
                    0.
                };
                let r = if next() < 0.9 { 3. } else { 2.5 };
                let cut = if next() < 0.5 {
                    curve(from, to, off, ends)
                } else {
                    curve(to, from, off, [ends[1], ends[0]])
                };
                cuts.push((cut, [r, full]));
                from = if joined { to } else { 20. * next() };
                z = if joined { ends[1] } else { 5. + 3. * next() };
            }
            for _ in 0..12 {
                let (a, l) = (18. * next(), 1. + 9. * next());
                let z = [1. + 4.5 * next(), 1. + 4.5 * next()];
                let way = if next() < 0.5 { [a, a + l] } else { [a + l, a] };
                let m = curve(way[0], way[1], 0., z);
                let radius = [3., 2.5, 2.][(3. * next()) as usize];
                if followed(&cuts, &m, radius, 4.) {
                    yes[usize::from(curved)] += 1;
                    assert!(
                        over_the_cuts(&cuts, &m, radius, 4., 1e-9),
                        "{m:?} of {radius} over {cuts:?}"
                    );
                } else {
                    no[usize::from(curved)] += 1;
                }
            }
        }
        assert!(
            yes.iter().chain(&no).all(|n| *n > 100),
            "{yes:?} proven, {no:?} not"
        );
    }
}
