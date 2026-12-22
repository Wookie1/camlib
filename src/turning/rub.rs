//! Which parts of a turning tool may be where stock is during a cutting
//! move (#220).
//!
//! The condition a cutting move is held to. Only the insert's cutting face
//! (its nose and edges, on the centre plane) removes material. Every other
//! point of the tool (the insert's body below its face, the holder, the
//! bar) must, at every instant of the move, be clear of the stock as it is
//! at that instant: the stock the move found, less what the cutting face
//! has swept up to that instant. Material the same move removes later is
//! still there when a body point arrives before the face does.
//!
//! In the (z, r) half-plane (u, v) the checks work in, with the tool's
//! pieces as their images there (`body.rs`: the XZ projection for an
//! outside tool, the radial image in a bore):
//!
//! - The stock is a height field over z, the turning stock's own model
//!   (`stock.rs`: a cut lowers the outer radius or raises the bore). Where
//!   the face is or has been at (u, v), no stock is left at that u on the
//!   face's open side (outside turning: at any radius above v; in a bore:
//!   below). So with F the face (convex pieces) and e the open direction,
//!   the space certainly clear at the instant t of a straight move from c0
//!   by D (t in 0..1) is
//!
//!   ```text
//!   clear(t) = c0 + F ⊕ ray(e) ⊕ [0, t]·D
//!   ```
//!
//!   the face's sweep so far, closed toward the open side.
//! - A body point at x at the instant t is admitted when it is in clear(t)
//!   or out of the stock the move found, each within the move checks' guard
//!   (a square of that half-size, as `Envelope::penetration` erodes the
//!   stock by): x in clear(t) ⊕ square, or not in the eroded stock.
//!
//! So what must be out of the stock the move found is, exactly,
//!
//! ```text
//! exposed = ∪ over t of body(t) \ (clear(t) ⊕ square)
//! ```
//!
//! and it has a closed form. In (u, v, t) the body's track is the convex
//! hull of its image at the start (t = 0) and at the end (t = 1); the clear
//! space is convex too (the image of a convex set under a linear map), with
//! one half-space per side normal n of F ⊕ ray(e) ⊕ square and of ±D's
//! perpendicular: n·(x - c0) - t·max(0, n·D) <= support(n). The track less
//! a convex set is the union of its parts beyond each of those half-spaces,
//! each a convex polytope cut by one plane; its shadow on the (u, v) plane
//! is a convex polygon, compared with the stock like any tool piece.
//! Nothing is sampled along the move.
//!
//! Where the track is not rigid (in a bore, a move that changes radius
//! changes every body point's radial image differently) the hull of the
//! two end images is the track of the chords of the points' paths: a
//! point's radius is a convex function of the move's parameter, so its
//! chord is never below it, which is the safe side in a bore.
//!
//! An arc piece (#252, `exposed_arc`) is parametrised by how far along its
//! chord the nose centre is: at most a quarter turn, so that only ever
//! grows. With the chord from a by D, n its unit normal toward the arc and
//! s the arc's sagitta, the centre at the share τ of the chord is at
//! a + τ·D + h·n + w, with h in [0, s] and w the path's stray from its
//! circle, at most the piece's slack. S is the shield, F ⊕ ray(e) ⊕ square.
//! Then:
//!
//! - where the centre is at the share σ, a + σ·D + h·n + w + S is clear. The
//!   square moved by every h·n and w has a rectangle R in common, so
//!   T = F ⊕ ray(e) ⊕ R is in S + h·n + w whatever h and w are, and at τ the
//!   space a + T ⊕ [0, τ]·D is clear: a straight move's, of a shield with a
//!   smaller guard;
//! - a body point is, at τ, in a + τ·D + B, with B the body grown by [0, s]·n
//!   and the slack: a straight move's track of a larger body.
//!
//! So everything exposed on the arc is in what the straight move along the
//! chord exposes of the larger body against T: a proof that a piece out of
//! the stock there is clear, with no allowance in it. What the enclosure
//! adds to the exposed set, the sagitta (at most a quarter of the setup's
//! tolerance), is on the refusing side.
//!
//! A threading pass (#252, `exposed_thread`) leaves its crests, so what the
//! face has swept is clear only at the spindle angle it swept it at. The
//! work turns down past the face (toward -y): the material at a body point
//! (radius v, y off the centre plane) met the face g = -atan2(y, v) / 2π of
//! a turn ago (0 on the plane, positive below the face), and before that
//! g + 1, g + 2, ... turns ago. With P the pass's advance per turn, the face
//! was then at c(t) - (g + k)·P, so the space clear there is that place's
//! shield, as long as the pass had begun: t >= (g + k)·|P| / |D|. The body
//! moves with the shields, so what is exposed is found once in the tool's
//! frame, for each stretch of the pass between two such instants. Over a
//! body piece g is a range, and only what every shield of the range has in
//! common is credited.
//!
//! Limits (each on the refusing side):
//! - An arc piece's exposed set is enclosed within its sagitta (above). In a
//!   bore the body is the hull of its images at the piece's points. An arc
//!   read back that strays from its circle by nearly the whole tolerance
//!   leaves no rectangle R: only the face where it is counts there.
//! - A thread's credit is for whole body pieces (above), from the second
//!   turn back; the face where it is counts at any spindle angle, as it
//!   always has.
//! - The stock a move finds holds, per z bin, the highest material left in
//!   the bin, lowered where an earlier sweep certainly cleared part of it
//!   (`TurnStock::line_rings`, #509, and `region_rings`, #252: steps under
//!   the sweep's curved end).
//! - The face is the polygon the body is built from (arcs circumscribed
//!   within 0.00015 x their radius, `tool.rs`).
use super::ops::hull;

type P2 = [f64; 2];
/// (u, v, t).
type P3 = [f64; 3];
/// Outside when n·x - rate·t > bound.
type HalfSpace = (P2, f64, f64);

/// Rounding noise of the plane tests (mm): a point this near a plane is on
/// it.
const NOISE: f64 = 1e-9;

fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// The space a convex piece of the cutting face keeps clear, in the tool's
/// frame: the piece, closed toward the stock's open side, grown by the
/// guard square.
pub(crate) struct Shield {
    points: Vec<P2>,
    open: P2,
    /// What it is grown by, a rectangle by its lowest and highest corner:
    /// the guard square, or what an arc piece leaves of it (`drawn_in`).
    guard: [P2; 2],
    /// Its sides: n·x <= c.
    planes: Vec<(P2, f64)>,
}

/// An arc piece of a move along its chord (module note).
pub(crate) struct ArcPiece {
    from: P2,
    by: P2,
    /// The chord's unit normal toward the arc.
    normal: P2,
    /// How far the arc is from its chord at most.
    sag: f64,
    /// How far the path may stray from the arc.
    slack: f64,
}

impl ArcPiece {
    /// The piece from `from` to `to`, bulging toward `corner` (where the
    /// tangents at its ends meet). None: its ends are one point.
    pub(crate) fn new(from: P2, corner: P2, to: P2, sag: f64, slack: f64) -> Option<Self> {
        let by = [to[0] - from[0], to[1] - from[1]];
        let l = by[0].hypot(by[1]);
        if !(l > 0. && l.is_finite()) {
            return None;
        }
        let mut normal = [by[1] / l, -by[0] / l];
        if dot(normal, [corner[0] - from[0], corner[1] - from[1]]) < 0. {
            normal = [-normal[0], -normal[1]];
        }
        Some(Self {
            from,
            by,
            normal,
            sag,
            slack,
        })
    }

    /// The chord's unit normal toward the arc.
    pub(crate) fn normal(&self) -> P2 {
        self.normal
    }
}

impl Shield {
    /// `face`: a convex polygon; `open`: the unit axis direction in which
    /// no stock lies beyond a cleared point (+v outside, -v in a bore).
    pub(crate) fn new(face: &[P2], open: P2, guard: f64) -> Option<Self> {
        let points = hull(face.to_vec());
        if points.is_empty() {
            return None;
        }
        let mut shield = Shield {
            points,
            open,
            guard: [[-guard; 2], [guard; 2]],
            planes: vec![],
        };
        // The side normals of a sum of convex sets are those of its terms:
        // the polygon's, and the axes (the ray's sides and the square's).
        let mut normals: Vec<P2> = vec![[1., 0.], [-1., 0.], [0., 1.], [0., -1.]];
        let n = shield.points.len();
        if n >= 2 {
            for i in 0..n {
                let (a, b) = (shield.points[i], shield.points[(i + 1) % n]);
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0].hypot(d[1]);
                // Counter-clockwise: outward is to the right of travel.
                let normal = [d[1] / l, -d[0] / l];
                if l > 0. && normals.iter().all(|m| dot(*m, normal) < 1. - 1e-12) {
                    normals.push(normal);
                }
            }
        }
        shield.planes = normals
            .into_iter()
            .filter_map(|n| shield.support(n).map(|c| (n, c)))
            .collect();
        Some(shield)
    }

    /// How far the shield reaches along the unit direction `n` (None: it
    /// has no end that way).
    fn support(&self, n: P2) -> Option<f64> {
        if dot(n, self.open) > 1e-12 {
            return None;
        }
        let reach = self
            .points
            .iter()
            .map(|p| dot(n, *p))
            .fold(f64::NEG_INFINITY, f64::max);
        let corner = |k: usize| n[k] * self.guard[usize::from(n[k] > 0.)][k];
        Some(reach + (corner(0) + corner(1)))
    }

    /// The largest shield of this kind that lies in this one wherever an
    /// arc piece holds it off its chord (module note's T): the rectangle
    /// the guard has in common with itself moved by every [0, sag]·normal
    /// and every stray within the slack. None: no such rectangle.
    fn drawn_in(&self, piece: &ArcPiece) -> Option<Shield> {
        let mut guard = self.guard;
        for k in 0..2 {
            let shift = piece.sag * piece.normal[k];
            guard[0][k] += piece.slack + shift.max(0.);
            guard[1][k] += shift.min(0.) - piece.slack;
            if guard[0][k] > guard[1][k] {
                return None;
            }
        }
        let mut shield = Shield {
            points: self.points.clone(),
            open: self.open,
            guard,
            planes: vec![],
        };
        // The same terms but for the rectangle's size: the same normals.
        shield.planes = self
            .planes
            .iter()
            .filter_map(|&(n, _)| shield.support(n).map(|c| (n, c)))
            .collect();
        Some(shield)
    }

    /// What this shield has in common with itself moved back along `by` by
    /// every share of it in `back`: its sides, in the tool's frame.
    fn behind(&self, by: P2, back: [f64; 2]) -> Vec<(P2, f64)> {
        self.planes
            .iter()
            .map(|&(n, c)| {
                let along = dot(n, by);
                (n, c - (back[0] * along).max(back[1] * along))
            })
            .collect()
    }

    /// The clear space's sides over a straight move from `from` by `by`
    /// (t in 0..1). `trailing`: what the face has swept stays clear;
    /// otherwise only where it is.
    fn over_line(&self, from: P2, by: P2, trailing: bool) -> Vec<HalfSpace> {
        let mut out: Vec<HalfSpace> = self
            .planes
            .iter()
            .map(|&(n, c)| {
                let along = dot(n, by);
                let rate = if trailing { along.max(0.) } else { along };
                (n, rate, c + dot(n, from))
            })
            .collect();
        let l = by[0].hypot(by[1]);
        if trailing && l > 0. {
            // The sweep's own sides, along the move.
            for m in [[by[1] / l, -by[0] / l], [-by[1] / l, by[0] / l]] {
                if let Some(c) = self.support(m) {
                    out.push((m, 0., c + dot(m, from)));
                }
            }
        }
        out
    }
}

/// The part of a convex polygon on one side of the line n·x = c (`beyond`:
/// where n·x > c), its points in the polygon's order. Empty: none of it.
fn one_side(polygon: &[P2], &(n, c): &(P2, f64), beyond: bool) -> Vec<P2> {
    let side: Vec<f64> = polygon
        .iter()
        .map(|p| {
            let d = dot(n, *p) - c - NOISE;
            if beyond { d } else { -d }
        })
        .collect();
    // The line itself belongs to the near side.
    let keep = |d: f64| if beyond { d > 0. } else { d >= 0. };
    let mut out = vec![];
    for (i, p) in polygon.iter().enumerate() {
        let j = (i + 1) % polygon.len();
        if keep(side[i]) {
            out.push(*p);
        }
        if keep(side[i]) != keep(side[j]) {
            let k = side[i] / (side[i] - side[j]);
            let q = polygon[j];
            out.push([p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1])]);
        }
    }
    out
}

/// A convex polygon less the convex set `planes` bound (n·x <= c), as convex
/// polygons that do not overlap: beyond the first side, beyond the second
/// but not the first, and so on. The polygon as it is when it has nothing
/// in common with the set.
fn less(polygon: Vec<P2>, planes: &[(P2, f64)]) -> Vec<Vec<P2>> {
    let mut rest = polygon.clone();
    let mut out = vec![];
    for plane in planes {
        let beyond = one_side(&rest, plane, true);
        if !beyond.is_empty() {
            out.push(beyond);
        }
        rest = one_side(&rest, plane, false);
        if rest.is_empty() {
            return vec![polygon];
        }
    }
    out
}

/// A convex polytope in (u, v, t) by points whose hull it is, with its
/// edges when they are known (None: any two points may span one).
struct Piece {
    points: Vec<P3>,
    edges: Option<Vec<(usize, usize)>>,
}

/// The part of `piece` beyond `plane`: the points beyond it and where an
/// edge crosses it.
fn beyond(piece: &Piece, plane: &HalfSpace) -> Vec<P3> {
    let (n, rate, bound) = *plane;
    let side: Vec<f64> = piece
        .points
        .iter()
        .map(|p| dot(n, [p[0], p[1]]) - rate * p[2] - bound - NOISE)
        .collect();
    if side.iter().all(|s| *s <= 0.) {
        return vec![];
    }
    let mut out: Vec<P3> = piece
        .points
        .iter()
        .zip(&side)
        .filter(|(_, s)| **s > 0.)
        .map(|(p, _)| *p)
        .collect();
    let mut cross = |i: usize, j: usize| {
        if (side[i] > 0.) != (side[j] > 0.) {
            let k = side[i] / (side[i] - side[j]);
            let (p, q) = (piece.points[i], piece.points[j]);
            out.push([
                p[0] + k * (q[0] - p[0]),
                p[1] + k * (q[1] - p[1]),
                p[2] + k * (q[2] - p[2]),
            ]);
        }
    };
    match &piece.edges {
        Some(edges) => edges.iter().for_each(|&(i, j)| cross(i, j)),
        None => {
            for i in 0..piece.points.len() {
                for j in i + 1..piece.points.len() {
                    cross(i, j);
                }
            }
        }
    }
    out
}

/// More points than this in a piece whose edges are not known: the shields
/// not yet taken off it are left on (its exposed part is then larger than
/// the true one, never smaller).
const MOST_POINTS: usize = 256;

/// `start` less every clear space of `clear` (each the intersection of its
/// half-spaces), as the shadows on (u, v) of its convex parts.
fn exposed(start: Piece, clear: &[Vec<HalfSpace>]) -> Vec<Vec<P2>> {
    let mut pieces = vec![start];
    for planes in clear {
        let mut next = vec![];
        for piece in pieces {
            if piece.edges.is_none() && piece.points.len() > MOST_POINTS {
                next.push(piece);
                continue;
            }
            for plane in planes {
                let points = beyond(&piece, plane);
                if !points.is_empty() {
                    next.push(Piece {
                        points,
                        edges: None,
                    });
                }
            }
        }
        pieces = next;
    }
    pieces
        .into_iter()
        .map(|piece| hull(piece.points.iter().map(|p| [p[0], p[1]]).collect()))
        .collect()
}

/// The edges of a convex polygon's ring, its points numbered from `base`.
fn ring(count: usize, base: usize, edges: &mut Vec<(usize, usize)>) {
    if count >= 2 {
        edges.extend((0..count).map(|i| (base + i, base + (i + 1) % count)));
    }
}

/// Everywhere a tool piece is while it is not in clear space, over a
/// straight move from `from` by `by`: convex polygons whose union is that
/// set exactly. `w0`, `w1`: the piece's image (a convex polygon,
/// counter-clockwise as `hull` gives it) at the move's start and end;
/// `shields`: the face's, in the tool's frame; `trailing`: see
/// `Shield::over_line`.
pub(crate) fn exposed_line(
    w0: &[P2],
    w1: &[P2],
    shields: &[Shield],
    from: P2,
    by: P2,
    trailing: bool,
) -> Vec<Vec<P2>> {
    let clear: Vec<Vec<HalfSpace>> = shields
        .iter()
        .map(|s| s.over_line(from, by, trailing))
        .collect();
    exposed_track(w0, w1, &clear)
}

/// Everywhere a part of a tool piece is, on an arc piece of the move, while
/// it is not in the space the face has swept since that arc piece began:
/// convex polygons that hold all of it (module note). `part`: a convex
/// polygon in the tool's frame that holds the part at every pose of the
/// arc piece (one of `exposed_fixed`'s: under the face where the face is,
/// nothing is exposed).
pub(crate) fn exposed_arc(part: &[P2], shields: &[Shield], piece: &ArcPiece) -> Vec<Vec<P2>> {
    let bulge = piece.normal.map(|n| piece.sag * n);
    let mut grown: Vec<P2> = vec![];
    for p in part {
        for h in [[0., 0.], bulge] {
            for w in [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]] {
                grown.push([0, 1].map(|k| p[k] + piece.from[k] + h[k] + piece.slack * w[k]));
            }
        }
    }
    let start = hull(grown);
    let end: Vec<P2> = start
        .iter()
        .map(|p| [p[0] + piece.by[0], p[1] + piece.by[1]])
        .collect();
    let clear: Vec<Vec<HalfSpace>> = shields
        .iter()
        .filter_map(|s| s.drawn_in(piece))
        .map(|s| s.over_line(piece.from, piece.by, true))
        .collect();
    exposed_track(&start, &end, &clear)
}

/// A thread's credit goes back this many turns at most (a tool piece spans
/// a few leads; the turns farther back are left out, which only refuses).
const MOST_TURNS: u32 = 4096;

/// Everywhere a tool piece is while it is not in clear space on a threading
/// pass from `from` by `by`: under the face where it is, or in the groove it
/// has cut whole turns before (module note). `body`: a convex polygon in
/// the tool's frame that holds the piece at every pose; `turn`: the share
/// of the pass made in one turn of the spindle; `lag`: the range over the
/// piece of the part of a turn since its material last met the face.
pub(crate) fn exposed_thread(
    body: &[P2],
    shields: &[Shield],
    from: P2,
    by: P2,
    turn: f64,
    lag: [f64; 2],
) -> Vec<Vec<P2>> {
    // A part of the piece, carried along the pass between two instants.
    let carried = |part: &[P2], t0: f64, t1: f64| {
        hull(
            [t0, t1]
                .iter()
                .flat_map(|t| {
                    part.iter()
                        .map(move |p| [p[0] + from[0] + t * by[0], p[1] + from[1] + t * by[1]])
                })
                .collect(),
        )
    };
    let mut parts = exposed_fixed(body, shields);
    // What the parts exposed since the instant `since` are.
    let (mut out, mut since) = (vec![], 0.);
    for k in 1..=MOST_TURNS {
        let back = lag.map(|g| (f64::from(k) + g) * turn);
        // From when the pass was under way that long ago.
        if parts.is_empty() || !(back[0] > 0. && back[1] < 1.) {
            break;
        }
        let mut left = parts.clone();
        for shield in shields {
            let planes = shield.behind(by, back);
            left = left.into_iter().flat_map(|p| less(p, &planes)).collect();
        }
        if left != parts {
            out.extend(parts.iter().map(|p| carried(p, since, back[1])));
            (parts, since) = (left, back[1]);
        }
    }
    out.extend(parts.iter().map(|p| carried(p, since, 1.)));
    out
}

/// The track of a convex polygon from `w0` (t = 0) to `w1` (t = 1), less
/// the clear spaces.
fn exposed_track(w0: &[P2], w1: &[P2], clear: &[Vec<HalfSpace>]) -> Vec<Vec<P2>> {
    let (k0, k1) = (w0.len(), w1.len());
    let points: Vec<P3> = w0
        .iter()
        .map(|p| [p[0], p[1], 0.])
        .chain(w1.iter().map(|p| [p[0], p[1], 1.]))
        .collect();
    // Wholly inside one clear space (the usual case: the insert's body
    // under its face): nothing is exposed.
    let covers = |planes: &Vec<HalfSpace>| {
        planes.iter().all(|&(n, rate, bound)| {
            points
                .iter()
                .all(|p| dot(n, [p[0], p[1]]) - rate * p[2] - bound - NOISE <= 0.)
        })
    };
    if clear.iter().any(covers) {
        return vec![];
    }
    // The track's edges: both polygons' rings and, between them, those of
    // its side faces. A side face lies on a plane touching both polygons
    // along one direction: an edge of one and, of the other, the vertex
    // (or, parallel to it, the edge) farthest that way.
    let mut edges = vec![];
    ring(k0, 0, &mut edges);
    ring(k1, k0, &mut edges);
    if k0 < 3 || k1 < 3 {
        edges.extend((0..k0).flat_map(|i| (0..k1).map(move |j| (i, k0 + j))));
    } else {
        let scale = points
            .iter()
            .fold(1., |m: f64, p| m.max(p[0].abs()).max(p[1].abs()));
        let mut sides = |a: &[P2], a_base: usize, b: &[P2], b_base: usize| {
            for i in 0..a.len() {
                let (p, q) = (a[i], a[(i + 1) % a.len()]);
                let n = [q[1] - p[1], p[0] - q[0]];
                let l = n[0].hypot(n[1]);
                if l == 0. {
                    continue;
                }
                let n = [n[0] / l, n[1] / l];
                let far = b
                    .iter()
                    .map(|x| dot(n, *x))
                    .fold(f64::NEG_INFINITY, f64::max);
                for (j, x) in b.iter().enumerate() {
                    if dot(n, *x) >= far - 1e-9 * scale {
                        edges.push((a_base + i, b_base + j));
                        edges.push((a_base + (i + 1) % a.len(), b_base + j));
                    }
                }
            }
        };
        sides(w0, 0, w1, k0);
        sides(w1, k0, w0, 0);
    }
    exposed(
        Piece {
            points,
            edges: Some(edges),
        },
        clear,
    )
}

/// The part of a tool piece that is never under the face where the face is
/// at that instant: `body` (a convex polygon in the tool's frame) less the
/// shields, as convex polygons in that frame. Carried along a move, they
/// cover everywhere the piece is while not in the face's own clear space.
pub(crate) fn exposed_fixed(body: &[P2], shields: &[Shield]) -> Vec<Vec<P2>> {
    let mut parts = vec![hull(body.to_vec())];
    for shield in shields {
        parts = parts
            .into_iter()
            .flat_map(|p| less(p, &shield.planes))
            .collect();
    }
    parts
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A convex polygon's lowest and highest v at u (None outside it).
    fn span(polygon: &[P2], u: f64) -> Option<[f64; 2]> {
        let n = polygon.len();
        let mut out: Option<[f64; 2]> = None;
        for i in 0..n {
            let (p, q) = (polygon[i], polygon[(i + 1) % n]);
            if u < p[0].min(q[0]) || u > p[0].max(q[0]) {
                continue;
            }
            let ends = if p[0] == q[0] {
                [p[1].min(q[1]), p[1].max(q[1])]
            } else {
                let v = p[1] + (u - p[0]) / (q[0] - p[0]) * (q[1] - p[1]);
                [v, v]
            };
            out = Some(out.map_or(ends, |o| [o[0].min(ends[0]), o[1].max(ends[1])]));
        }
        out
    }

    /// Whether x is in face ⊕ ray(open) ⊕ square(guard), from the
    /// definition: some point within the square of x lies on the open side
    /// of the face's boundary at its own u (the boundary is convex, so its
    /// nearest radius over an interval of u is at an end or a vertex).
    fn in_shield(face: &[P2], up: bool, guard: f64, x: P2) -> bool {
        let (lo, hi) = face
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
                (l.min(p[0]), h.max(p[0]))
            });
        let (a, b) = ((x[0] - guard).max(lo), (x[0] + guard).min(hi));
        if a > b {
            return false;
        }
        [a, b]
            .into_iter()
            .chain(face.iter().map(|p| p[0]).filter(|u| *u > a && *u < b))
            .filter_map(|u| span(face, u))
            .any(|[low, high]| {
                if up {
                    x[1] + guard >= low
                } else {
                    x[1] - guard <= high
                }
            })
    }

    fn inside(polygon: &[P2], x: P2, slack: f64) -> bool {
        let n = polygon.len();
        n >= 3
            && (0..n).all(|i| {
                let (p, q) = (polygon[i], polygon[(i + 1) % n]);
                let d = [q[0] - p[0], q[1] - p[1]];
                let l = d[0].hypot(d[1]);
                l == 0. || (d[0] * (x[1] - p[1]) - d[1] * (x[0] - p[0])) / l >= -slack
            })
    }

    /// Points of a convex polygon: its vertices and a grid of mixes of them.
    fn points_of(polygon: &[P2]) -> Vec<P2> {
        let n = polygon.len();
        let centre = polygon.iter().fold([0., 0.], |c, p| {
            [c[0] + p[0] / n as f64, c[1] + p[1] / n as f64]
        });
        let mut out = vec![];
        for i in 0..n {
            let (p, q) = (polygon[i], polygon[(i + 1) % n]);
            for a in 0..6 {
                let e = [
                    p[0] + (q[0] - p[0]) * a as f64 / 6.,
                    p[1] + (q[1] - p[1]) * a as f64 / 6.,
                ];
                for b in 0..5 {
                    let k = b as f64 / 5.;
                    out.push([e[0] + (centre[0] - e[0]) * k, e[1] + (centre[1] - e[1]) * k]);
                }
            }
        }
        out
    }

    /// A deterministic stream of numbers in 0..1.
    struct Numbers(u64);
    impl Numbers {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn polygon(&mut self, centre: P2, size: f64) -> Vec<P2> {
            let n = 3 + (self.next() * 5.) as usize;
            hull(
                (0..n)
                    .map(|_| {
                        [
                            centre[0] + size * (self.next() - 0.5),
                            centre[1] + size * (self.next() - 0.5),
                        ]
                    })
                    .collect(),
            )
        }
    }

    /// The exposed polygons of a straight move are the set the definition
    /// gives, sampled: every body point at every sampled instant that is
    /// clearly outside the clear space of that instant lies in one of them,
    /// and every vertex of theirs is such a point (within the sampling).
    #[test]
    fn a_straight_moves_exposed_set_is_the_definitions() {
        let mut numbers = Numbers(7);
        let (guard, margin) = (0.01, 2e-3);
        let (mut exposed_points, mut shielded_points) = (0, 0);
        for case in 0..60 {
            let up = case % 2 == 0;
            let trailing = case % 5 != 0;
            let face = numbers.polygon([0., 0.], 3.);
            let centre = [2. * (numbers.next() - 0.5), 2. * (numbers.next() - 0.5)];
            let body = numbers.polygon(centre, 4.);
            if face.len() < 3 || body.len() < 3 {
                continue;
            }
            let from = [10. * numbers.next(), 20. + 5. * numbers.next()];
            let by = [6. * (numbers.next() - 0.5), 6. * (numbers.next() - 0.5)];
            let open = if up { [0., 1.] } else { [0., -1.] };
            let shield = Shield::new(&face, open, guard).unwrap();
            let at = |polygon: &[P2], t: f64| -> Vec<P2> {
                polygon
                    .iter()
                    .map(|p| [p[0] + from[0] + t * by[0], p[1] + from[1] + t * by[1]])
                    .collect()
            };
            let polygons = exposed_line(
                &hull(at(&body, 0.)),
                &hull(at(&body, 1.)),
                std::slice::from_ref(&shield),
                from,
                by,
                trailing,
            );
            // Whether x is clear at the instant t with the guard `g`: under
            // the face at some instant up to t (sampled finer than the
            // margin), or at t alone.
            let steps = 4000;
            let clear = |x: P2, t: f64, g: f64| -> bool {
                let last = (t * steps as f64).floor() as usize;
                let mut instants = vec![t];
                if trailing {
                    instants.extend((0..=last).map(|k| k as f64 / steps as f64));
                }
                instants.into_iter().any(|s| {
                    let local = [x[0] - from[0] - s * by[0], x[1] - from[1] - s * by[1]];
                    in_shield(&face, up, g, local)
                })
            };
            assert!(by[0].hypot(by[1]) / steps as f64 <= margin / 2.);
            let samples = points_of(&body);
            for k in 0..=40 {
                let t = k as f64 / 40.;
                for x in at(&samples, t) {
                    if clear(x, t, guard + margin) {
                        shielded_points += 1;
                        continue;
                    }
                    exposed_points += 1;
                    assert!(
                        polygons.iter().any(|p| inside(p, x, 1e-7)),
                        "case {case}: {x:?} at {t} is exposed and in no polygon"
                    );
                }
            }
            // Tight: each vertex is a body point at some instant (within the
            // sampling of instants) and not clear then with a smaller guard.
            for polygon in &polygons {
                for x in polygon {
                    let found = (0..=400).any(|k| {
                        let t = k as f64 / 400.;
                        inside(&hull(at(&body, t)), *x, by[0].hypot(by[1]) / 400. + 1e-6)
                            && !clear(*x, t, guard - margin)
                    });
                    assert!(
                        found,
                        "case {case}: {x:?} is in a polygon and never exposed"
                    );
                }
            }
        }
        assert!(exposed_points > 5_000 && shielded_points > 5_000);
    }

    /// A body under the face is not exposed; one beside it is, where it is
    /// beside it; behind the face along the move, until the face's sweep
    /// reaches it.
    #[test]
    fn what_trails_the_face_is_exposed_until_the_sweep_reaches_it() {
        // A face 2 wide, open upward, moving 10 along -u from u 0.
        let face = [[-1., 0.], [1., 0.], [1., 1.], [-1., 1.]];
        let shield = [Shield::new(&face, [0., 1.], 0.).unwrap()];
        let square = |u: f64, v: f64| vec![[u, v], [u + 1., v], [u + 1., v + 1.], [u, v + 1.]];
        let run = |body: &[P2], trailing: bool| {
            let end: Vec<P2> = body.iter().map(|p| [p[0] - 10., p[1]]).collect();
            exposed_line(body, &end, &shield, [0., 0.], [-10., 0.], trailing)
        };
        let extent = |polygons: &[Vec<P2>]| {
            polygons
                .iter()
                .flatten()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
                    [e[0].min(p[0]), e[1].max(p[0])]
                })
        };
        // Above the face: never exposed.
        assert!(run(&square(-0.5, 3.), true).is_empty());
        // 3 behind the face's back (u 4..5): exposed from its start until
        // its front (u 4) reaches the face's first place (u 1) ...
        let behind = extent(&run(&square(4., 3.), true));
        assert!(
            (behind[0] - 1.).abs() < 1e-9 && (behind[1] - 5.).abs() < 1e-9,
            "{behind:?}"
        );
        // ... and all along when only the face's own place counts.
        let behind = extent(&run(&square(4., 3.), false));
        assert!(
            (behind[0] + 6.).abs() < 1e-9 && (behind[1] - 5.).abs() < 1e-9,
            "{behind:?}"
        );
        // Ahead of the face: all along.
        let ahead = extent(&run(&square(-4., 3.), true));
        assert!(
            (ahead[0] + 14.).abs() < 1e-9 && (ahead[1] + 3.).abs() < 1e-9,
            "{ahead:?}"
        );
        // Below the face (not its open side): all along, even at its u.
        let below = extent(&run(&square(-0.5, -3.), true));
        assert!(
            (below[0] + 10.5).abs() < 1e-9 && (below[1] - 0.5).abs() < 1e-9,
            "{below:?}"
        );
    }

    /// An arc of the nose centre and a path that strays from it, by up to
    /// `slack` outward at its end (a radius blended to an end off the
    /// circle).
    struct Arc {
        centre: P2,
        radius: f64,
        a0: f64,
        sweep: f64,
        slack: f64,
    }
    impl Arc {
        fn on(&self, a: f64, radius: f64) -> P2 {
            [
                self.centre[0] + radius * a.cos(),
                self.centre[1] + radius * a.sin(),
            ]
        }
        fn sag(&self) -> f64 {
            self.radius * (1. - (self.sweep.abs() / 2.).cos())
        }
        fn length(&self) -> f64 {
            self.radius * self.sweep.abs()
        }
        /// Where the nose centre is at the share t of the arc.
        fn at(&self, t: f64) -> P2 {
            self.on(self.a0 + self.sweep * t, self.radius + self.slack * t)
        }
        fn piece(&self) -> ArcPiece {
            let (a, b) = (self.a0, self.a0 + self.sweep);
            let grow = self.radius / (self.sweep.abs() / 2.).cos();
            ArcPiece::new(
                self.on(a, self.radius),
                self.on((a + b) / 2., grow),
                self.on(b, self.radius),
                self.sag(),
                self.slack,
            )
            .unwrap()
        }
        /// Whether the face, with the guard `g`, is over x at the share t of
        /// the arc or was before, from the definition: at t and at `steps`
        /// instants before it.
        fn clear(&self, face: &[P2], up: bool, g: f64, x: P2, t: f64, steps: usize) -> bool {
            let last = (t * steps as f64).floor() as usize;
            std::iter::once(t)
                .chain((0..=last).rev().map(|k| k as f64 / steps as f64))
                .any(|s| {
                    let c = self.at(s);
                    in_shield(face, up, g, [x[0] - c[0], x[1] - c[1]])
                })
        }
    }

    /// What an arc piece exposes, against the definition sampled on the arc
    /// itself: every body point at every sampled instant that is not under
    /// the face where the face is or has been on the arc lies in one of the
    /// polygons; and the polygons hold no more than the sagitta and the
    /// slack account for (each vertex is that near a body point that is not
    /// clear with a guard smaller by them). Arcs of every direction, bowing
    /// either way, with and without slack, sagittas up to a fifth of the
    /// guard (the planner's are a quarter of it at most).
    #[test]
    fn an_arc_pieces_exposed_set_holds_the_definitions_and_little_more() {
        let mut numbers = Numbers(11);
        let (guard, margin, steps) = (0.05, 4e-3, 500);
        let (mut exposed_points, mut by_sweep, mut cases) = (0, 0, 0);
        for case in 0..36 {
            let up = case % 2 == 0;
            let face = numbers.polygon([0., 0.], 1.);
            let centre = [2.4 * (numbers.next() - 0.5), 1.2 * (numbers.next() - 0.5)];
            let body = numbers.polygon(centre, 1.2);
            if face.len() < 3 || body.len() < 3 {
                continue;
            }
            cases += 1;
            let radius = 2. + 60. * numbers.next();
            let sag = 0.002 + 0.008 * numbers.next();
            let sign = if case % 4 < 2 { 1. } else { -1. };
            let arc = Arc {
                centre: [10. * numbers.next(), 20. + 5. * numbers.next()],
                radius,
                a0: std::f64::consts::TAU * numbers.next(),
                sweep: sign * 2. * (1. - sag / radius).acos(),
                slack: if case % 3 == 0 { 0.002 } else { 0. },
            };
            assert!(arc.length() / steps as f64 <= 2. * margin);
            let open = if up { [0., 1.] } else { [0., -1.] };
            let shield = [Shield::new(&face, open, guard).unwrap()];
            let polygons = exposed_arc(&body, &shield, &arc.piece());
            let samples = points_of(&body);
            for k in 0..=12 {
                let t = k as f64 / 12.;
                let c = arc.at(t);
                for w in &samples {
                    let x = [c[0] + w[0], c[1] + w[1]];
                    if in_shield(&face, up, guard + margin, *w) {
                        continue;
                    }
                    if arc.clear(&face, up, guard + margin, x, t, steps) {
                        by_sweep += 1;
                        continue;
                    }
                    exposed_points += 1;
                    assert!(
                        polygons.iter().any(|p| inside(p, x, 1e-7)),
                        "case {case}: {x:?} at {t} is exposed and in no polygon"
                    );
                }
            }
            let less = guard - 2. * (arc.sag() + arc.slack) - margin;
            let near = arc.sag() + 2.5 * arc.slack + arc.length() / 100. + 1e-6;
            for x in polygons.iter().flatten() {
                let found = (0..=100).any(|k| {
                    let t = k as f64 / 100.;
                    let c = arc.at(t);
                    inside(&body, [x[0] - c[0], x[1] - c[1]], near)
                        && !arc.clear(&face, up, less, *x, t, steps)
                });
                assert!(
                    found,
                    "case {case}: {x:?} is in a polygon and never exposed"
                );
            }
        }
        assert!(
            cases > 25 && exposed_points > 5_000 && by_sweep > 200,
            "{cases} {exposed_points} {by_sweep}"
        );
    }

    /// #252, the first case. A part of the body that trails the face along
    /// an arc piece is where the face has just been. With only the face's
    /// own place counted (`exposed_fixed`, carried along the piece) it is
    /// exposed all along, over stock the face removed before it came; on
    /// the arc itself (sampled, from the definition) it is exposed only
    /// until the face's sweep reaches it; and `exposed_arc` says so.
    #[test]
    fn what_trails_the_face_along_an_arc_piece_is_not_refused() {
        // A face 2 wide, open upward; a body 0.4 behind its back, above its
        // floor. The nose centre runs 3 along -u on an arc of radius 100,
        // which bows 0.01125 from its chord.
        let face = [[-1., 0.], [1., 0.], [1., 1.], [-1., 1.]];
        let body = vec![[1.4, 0.5], [2.4, 0.5], [2.4, 1.5], [1.4, 1.5]];
        let guard = 0.05;
        let shield = [Shield::new(&face, [0., 1.], guard).unwrap()];
        let half = (1.5f64 / 100.).asin();
        let arc = Arc {
            centre: [0., 100.],
            radius: 100.,
            a0: -std::f64::consts::FRAC_PI_2 + half,
            sweep: -2. * half,
            slack: 0.,
        };
        let from = arc.at(0.);
        assert!((from[0] - 1.5).abs() < 1e-9 && (arc.at(1.)[0] + 1.5).abs() < 1e-9);
        assert!((arc.sag() - 0.01125).abs() < 1e-5);
        // The stock this piece finds: a shoulder the face is about to cut,
        // from just ahead of the face's first column, standing above the
        // body's floor.
        let stock = |x: P2| x[0] <= from[0] - 1.1 && x[1] >= from[1] + 0.2;
        // From the definition, on the arc: no body point is in the stock
        // while it is not under the face where the face is or has been. (It
        // is exposed at first, behind the face's first column.)
        let mut first = f64::INFINITY;
        for k in 0..=60 {
            let t = k as f64 / 60.;
            let c = arc.at(t);
            for w in points_of(&body) {
                let x = [c[0] + w[0], c[1] + w[1]];
                if !arc.clear(&face, true, guard, x, t, 600) {
                    first = first.min(x[0]);
                    assert!(!stock(x), "{x:?} at {t}");
                }
            }
        }
        assert!(
            first > from[0] + 1. && first < from[0] + 1.4,
            "{first} {from:?}"
        );
        let reaches = |polygons: &[Vec<P2>]| {
            polygons.iter().any(|polygon| {
                let n = polygon.len();
                (0..n).any(|i| {
                    let (p, q) = (polygon[i], polygon[(i + 1) % n]);
                    (0..=200).any(|k| {
                        let t = k as f64 / 200.;
                        stock([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t])
                    })
                })
            })
        };
        // Refused before: the body, beside the face, carried along the
        // whole piece (the hull of its poses at the ends).
        let carried: Vec<Vec<P2>> = exposed_fixed(&body, &shield)
            .iter()
            .map(|part| {
                hull(
                    [arc.at(0.), arc.at(1.)]
                        .iter()
                        .flat_map(|c| part.iter().map(|p| [p[0] + c[0], p[1] + c[1]]))
                        .collect(),
                )
            })
            .collect();
        assert!(reaches(&carried));
        // Admitted now.
        let exposed = exposed_arc(&body, &shield, &arc.piece());
        assert!(!exposed.is_empty() && !reaches(&exposed));
        // And still refused where it should be: the same body ahead of the
        // face runs into the shoulder before the face has cut it.
        let ahead: Vec<P2> = body.iter().map(|p| [p[0] - 3.8, p[1]]).collect();
        assert!(reaches(&exposed_arc(&ahead, &shield, &arc.piece())));
        // A path that may stray from its arc by the whole guard: nothing is
        // credited, the body is exposed wherever it goes.
        let stray = ArcPiece {
            slack: guard,
            ..arc.piece()
        };
        assert!(reaches(&exposed_arc(&body, &shield, &stray)));
    }

    /// A threading pass: the groove the face cut a turn before is clear, a
    /// lead back; the crest beside it, the groove to come and everything
    /// before the first turn is over are not.
    #[test]
    fn a_threads_groove_is_clear_whole_turns_back_and_its_crests_are_not() {
        // A 60 degree tooth, tip at the nose centre, running 12 along -u in
        // four turns: 3 a turn, its groove 0.924 wide 0.8 above the tip.
        let face = [[0., 0.], [1., 3f64.sqrt()], [-1., 3f64.sqrt()]];
        let shield = [Shield::new(&face, [0., 1.], 0.).unwrap()];
        // A finger 0.2 wide, 0.8 to 1.2 above the tip, about u.
        let finger = |u: f64| {
            vec![
                [u - 0.1, 0.8],
                [u + 0.1, 0.8],
                [u + 0.1, 1.2],
                [u - 0.1, 1.2],
            ]
        };
        let extent = |u: f64, lag: [f64; 2]| {
            exposed_thread(&finger(u), &shield, [0., 0.], [-12., 0.], 0.25, lag)
                .iter()
                .flatten()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
                    [e[0].min(p[0]), e[1].max(p[0])]
                })
        };
        let is = |got: [f64; 2], low: f64, high: f64| {
            assert!(
                (got[0] - low).abs() < 1e-6 && (got[1] - high).abs() < 1e-6,
                "{got:?} not {low}..{high}"
            );
        };
        // One lead behind the tooth: exposed for the first turn (to
        // 2.9 - 3), in the groove from then on.
        is(extent(3., [0., 0.]), -0.1, 3.1);
        // Two leads behind it: for the first two turns.
        is(extent(6., [0., 0.]), 5.9 - 6., 6.1);
        // Its material met the face between 0.9 and 1.1 turns ago: the
        // groove is only known within 0.3 either way, still wider than the
        // finger, and only after 1.1 turns.
        is(extent(3., [-0.1, 0.1]), 2.9 - 3.3, 3.1);
        // Between 0.8 and 1.2 turns ago, 0.6 either way: its lower part
        // (the groove is 0.462 wide each way there) is never certainly in
        // the groove.
        is(extent(3., [-0.2, 0.2]), 2.9 - 12., 3.1);
        // A lag that is the same over the piece moves the groove with it:
        // 1.1 turns ago, 3.3 behind the tooth.
        is(extent(3.3, [0.1, 0.1]), 3.2 - 3.3, 3.4);
        // On the crest between two grooves, and a lead ahead of the tooth:
        // exposed all along.
        is(extent(1.5, [0., 0.]), 1.4 - 12., 1.6);
        is(extent(-3., [0., 0.]), -3.1 - 12., -2.9);
        // A pass shorter than a turn credits nothing.
        let short = exposed_thread(
            &finger(3.),
            &shield,
            [0., 0.],
            [-2.9, 0.],
            3. / 2.9,
            [0., 0.],
        );
        let low = short
            .iter()
            .flatten()
            .map(|p| p[0])
            .fold(f64::INFINITY, f64::min);
        assert!((low - 0.).abs() < 1e-9, "{low}");
    }

    /// What a threading pass exposes holds the definition's set, sampled:
    /// every point of a body piece, whatever part of a turn ago in the
    /// piece's range its material met the face, that is neither under the
    /// face at that instant nor where the face was that part of a turn and
    /// one or more whole turns before.
    #[test]
    fn a_threads_exposed_set_holds_the_definitions() {
        let mut numbers = Numbers(5);
        let guard = 0.01;
        let (mut exposed_points, mut by_turns) = (0, 0);
        for case in 0..40 {
            let up = case % 2 == 0;
            let face = numbers.polygon([0., 0.], 1.6);
            let lead = 1. + numbers.next();
            let run = -(4. + 6. * numbers.next()) * lead;
            let by = [run, 0.2 * run * (numbers.next() - 0.5)];
            let turn = lead / run.abs();
            // About where the face was one to three turns before.
            let back = 1. + (3. * numbers.next()).floor();
            let centre = [
                -back * turn * by[0] + 0.4 * (numbers.next() - 0.5),
                -back * turn * by[1] + 0.4 * (numbers.next() - 0.5),
            ];
            let body = numbers.polygon(centre, 0.8);
            if face.len() < 3 || body.len() < 3 {
                continue;
            }
            let low = 0.2 * (numbers.next() - 0.5);
            let lag = [low, low + 0.05 * numbers.next()];
            let open = if up { [0., 1.] } else { [0., -1.] };
            let shield = [Shield::new(&face, open, guard).unwrap()];
            let from = [3., 15.];
            let polygons = exposed_thread(&body, &shield, from, by, turn, lag);
            let samples = points_of(&body);
            for k in 0..=24 {
                let t = k as f64 / 24.;
                for w in &samples {
                    let under = |back: f64| {
                        let x = [w[0] + back * by[0], w[1] + back * by[1]];
                        in_shield(&face, up, guard, x)
                    };
                    if under(0.) {
                        continue;
                    }
                    let x = [from[0] + t * by[0] + w[0], from[1] + t * by[1] + w[1]];
                    let mut cleared = true;
                    for i in 0..=4 {
                        let g = lag[0] + (lag[1] - lag[0]) * i as f64 / 4.;
                        let cut = (1..=12)
                            .map(|k| (k as f64 + g) * turn)
                            .any(|back| back <= t && under(back));
                        cleared &= cut;
                        if !cut {
                            exposed_points += 1;
                            assert!(
                                polygons.iter().any(|p| inside(p, x, 1e-7)),
                                "case {case}: {x:?} at {t}, {g} turns: in no polygon"
                            );
                        }
                    }
                    by_turns += usize::from(cleared);
                }
            }
        }
        assert!(
            exposed_points > 5_000 && by_turns > 500,
            "{exposed_points} {by_turns}"
        );
    }

    /// Without a parametrised move, the body less the face's own place.
    #[test]
    fn the_fixed_exposed_part_is_the_body_less_the_shields() {
        let face = [[-1., 0.], [1., 0.], [1., 1.], [-1., 1.]];
        let shield = [Shield::new(&face, [0., 1.], 0.01).unwrap()];
        // A body 4 wide over the face: its parts beside the face (beyond
        // the guard) are exposed, nothing above the face.
        let body = [[-2., 0.5], [2., 0.5], [2., 2.], [-2., 2.]];
        let parts = exposed_fixed(&body, &shield);
        assert!(!parts.is_empty());
        for part in &parts {
            for p in part {
                assert!(p[0].abs() >= 1.01 - 1e-9, "{p:?}");
            }
        }
        let area: f64 = parts
            .iter()
            .map(|p| {
                (0..p.len())
                    .map(|i| {
                        let (a, b) = (p[i], p[(i + 1) % p.len()]);
                        (a[0] * b[1] - b[0] * a[1]) / 2.
                    })
                    .sum::<f64>()
            })
            .sum();
        assert!((area - 2. * 0.99 * 1.5).abs() < 1e-6, "{area}");
        // A body inside the face's column: nothing.
        let body = [[-0.5, 0.5], [0.5, 0.5], [0.5, 9.], [-0.5, 9.]];
        assert!(exposed_fixed(&body, &shield).is_empty());
    }
}
