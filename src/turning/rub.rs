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
//! pieces as the radii their points are at (`radii`):
//!
//! - What the face has swept is clear, and nothing else is: with F the face
//!   (convex pieces), the space certainly clear at the instant t of a
//!   straight move from c0 by D (t in 0..1) is
//!
//!   ```text
//!   clear(t) = c0 + F ⊕ [0, t]·D
//!   ```
//!
//!   the face's sweep so far. (The space on the face's open side, all radii
//!   beyond it, was counted as well: a holder's head in front of an edge
//!   that leans back from the nose, a 95 degree side angle, stood in the bar
//!   the edge had yet to cut, over the nose, and was admitted. What is
//!   beyond the face is clear where the stock found says so.)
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
//! one half-space per side normal n of F ⊕ square and of ±D's
//! perpendicular: n·(x - c0) - t·max(0, n·D) <= support(n). The track less
//! a convex set is the union of its parts beyond each of those half-spaces,
//! each a convex polytope cut by one plane; its shadow on the (u, v) plane
//! is a convex polygon, compared with the stock like any tool piece.
//! Nothing is sampled along the move.
//!
//! Where the track is not rigid (a move that changes radius changes the
//! radius of every body point off the centre plane differently) the hull of
//! the two end images holds it: a point's radius is a convex function of the
//! move's parameter, never above its chord, and its distance from the axis
//! on the centre plane, never above the radius, is on its chord.
//!
//! An arc piece (#252, `exposed_arc`) is parametrised by how far along its
//! chord the nose centre is: at most a quarter turn, so that only ever
//! grows. With the chord from a by D, n its unit normal toward the arc and
//! s the arc's sagitta, the centre at the share τ of the chord is at
//! a + τ·D + h·n + w, with h in [0, s] and w the path's stray from its
//! circle, at most the piece's slack. S is the shield, F ⊕ square. Then:
//!
//! - where the centre is at the share σ, a + σ·D + h·n + w + S is clear. The
//!   square moved by every h·n and w has a rectangle R in common, so
//!   T = F ⊕ R is in S + h·n + w whatever h and w are, and at τ the space
//!   a + T ⊕ [0, τ]·D is clear: a straight move's, of a shield with a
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
//! A threading pass (#252, `Thread`) leaves its crests, so what the face has
//! swept is clear only at the spindle angle it swept it at. The work turns
//! down past the face (toward -y) while the tool climbs along the thread,
//! so what stands beside the body below the face met the face a part of a
//! turn earlier, when the tool was that part of the lead back. (The body
//! under the face used to be counted as clear, as if the groove ran square
//! to the axis: on a lead steep for its diameter the flank of the insert
//! under its leading edge, or its seat, is in the groove's wall.) With P the
//! pass's advance in a turn, p = P / 2π, and the face seated in the plane
//! y = α·u + β·v from the nose centre, the material at a body point s below
//! that plane (in y) reached it through the angle φ back:
//!
//! - its height above the plane falls to 0 at the rate D = V + β·Y - α·p_u -
//!   β·p_v (V and Y its place along the plane and across it on the way), so
//!   φ = s / D for a mean D of the way;
//! - it was then, in the tool's frame, s·p_u / D farther along z, and at the
//!   place V* on the plane with V*² + Y*² = V² + Y², its radius: farther by
//!   s·k with k = -(V̄ / D)·(Y + Y*) / (V + V*) + p_v / D.
//!
//! Both shifts are s times a factor, whose range over a piece of the body is
//! bound with intervals. So the material beside a piece came through the
//! hull of its points' shadows, each shifted by s times each corner of the
//! factors' box: exactly the piece's own edge at the face, and never less
//! than the truth. Where that is in the seated face's shadow grown by the
//! guard, the face cut the material, that angle ago or that angle and k
//! whole turns (the tool, and its plane, k·P back), if the pass had begun by
//! then. What is left is compared with the stock at the radius the material
//! is at. A piece that is found in the stock is cut in two and each half
//! looked at again, until it is clear or no larger than the guard: refused
//! then.
//!
//! A cut fed along the work is a thread too, of a small lead (#252, `Feed`):
//! the material beside a point s below the face's plane met the face
//! s / (2π·v) of a turn earlier at most, v its distance from the axis along
//! the plane, with the tool that part of the feed f back. At 0.25 mm a turn,
//! 3 mm below the face at r 16, that is 0.0075 mm: more than the guard at
//! ordinary feeds. So every point must be clear with that much added ahead of
//! it, along the move. The share of a turn is taken from the least v the
//! piece has, so it is linear in s, and the hull of the piece's points with
//! those ahead of them holds every point's. (In a bore the insert or the bar
//! may reach to the axis and past it, where there is no stock. There a piece
//! is taken in parts, each half as far from the axis as the last, down to
//! the hole's radius (`Feed::bands`); and what is past the axis is held to
//! half a turn of the feed: that wall was cut no longer ago.) What is above
//! the plane, a clamp over the face, was
//! last cut up to a whole turn before: it must be a whole feed behind the
//! edge. Two bounds take the place of the count:
//!
//! - of a move toward the axis (facing, a plunge outside) the body below the
//!   plane is not counted: the material at depth s is at the radius
//!   √(v² + s²), and that falls behind by s²/2v, so that even a side with no
//!   clearance is at most f²/(8π²·v) in the way (greatest at s = f/2π):
//!   0.0001 mm for 0.3 mm a turn at r 10, 0.001 at r 1.1, and less with any
//!   clearance, none once its tangent is f/(2π·v). Nearer the axis than that
//!   what stands is the core every cut to the centre leaves: not refused;
//! - within a nose radius of the axis (or a feed, the greater) the share is
//!   taken as there. (A given move that belongs to no operation of the setup
//!   is held to the greatest feed any of them states.)
//!
//! An insert seated with a rake or an inclination has its cutting face in a
//! tilted plane (#753). Its shadow is not the face as drawn, and a point of the
//! edge raised off the centre plane cuts at its own radius, farther out than it
//! looks: held to the face as drawn and level, the seated edge was itself taken
//! for body, in the stock it was cutting. So where a tilted insert is not clear
//! by the above, it is held in the plane of its face (`Seated`). The material
//! beside a body point s below that plane passed it at the place V* above (a
//! threading pass's, with no lead: s·k farther out, k bound over the piece),
//! s·P / D along the feed ahead of it. That place, and all those up to that far
//! ahead of it, are held to the sweep of the seated face's shadow as any other
//! body to the face's, the same way along a line and an arc piece; and besides
//! to what the cut just before swept, which the bins say only to within a bin.
//! It may also have been cut before, by the nose, when the tool was not yet
//! where it is: the nose is all but on the centre plane, so its sweep is taken
//! at the radii it cuts at, and the piece at its own.
//! What is left is compared with the stock at the radius of that place, over the
//! heights the piece passed it at. The piece is cut in two and each half
//! looked at again, as a threading pass's is. What is clear by either is clear.
//!
//! A face grooving blade plunges into the face, where the stock's outer
//! radius says nothing of the ring beside it: the bins keep the surface over
//! its groove. Its body is exposed as any other's, less the rings earlier
//! plunges opened (`TurnStock::rings`, `ring_sides`), and what is left below
//! the face is in the ring that stands outside or inside this plunge. (Its
//! face was counted as closed outward, so a straight blade's outer side,
//! which stands out below the plane by s²/2r, was planned into the ring
//! outside its first plunge.) A straight blade's sides are its body's. A
//! blade curved to follow its groove is held by its sides' circles, the
//! outer wall of the least first groove in its maker's range and the inner
//! wall of the greatest (`BladeCurve`): the side at the radius v on the
//! plane, moved off its circle of radius a by v - a, is s below it at
//! √((v - a)² + a² + 2(v - a)√(a² - s²)), which leaves v one way only as s
//! grows, so its two ends hold every depth.
//!
//! Limits (each on the refusing side):
//! - (Not on the refusing side: the ridges a feed f leaves under a nose of
//!   radius r, f²/8r high, count as cut, as they do in the stock. A body with
//!   next to no clearance under its nose may touch them.)
//! - An arc piece's exposed set is enclosed within its sagitta (above). In a
//!   bore the body is the hull of its images at the piece's points. An arc
//!   read back that strays from its circle by nearly the whole tolerance
//!   leaves no rectangle R: only the face where it is counts there.
//! - What the feed adds ahead of a point is held to the stock as the point
//!   is: a point is refused up to that much in front of standing stock.
//! - A thread's piece is cut `MOST_CUTS` times at most.
//! - The stock a move finds holds, per z bin, the highest material left in
//!   the bin, lowered where an earlier sweep certainly cleared part of it
//!   (`TurnStock::line_rings`, #509, and `opened_rings`, #252: steps under
//!   the sweep's curved end); the space under an overhang counts as stock.
//! - The face is the polygon the body is built from (arcs circumscribed
//!   within 0.00015 x their radius, `tool.rs`).
use super::ops::hull;
use std::f64::consts::TAU;

type P2 = [f64; 2];
/// (u, v, t); a point of a tool piece: (u, v) and across the centre plane.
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
/// frame: the piece, grown by the guard square.
pub(crate) struct Shield {
    points: Vec<P2>,
    /// What it is grown by, a rectangle by its lowest and highest corner:
    /// the guard square, or what an arc piece leaves of it (`drawn_in`).
    guard: [P2; 2],
    /// Its sides: n·x <= c.
    planes: Vec<(P2, f64)>,
}

/// An arc piece of a move along its chord (module note).
#[derive(Clone, Copy)]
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
    /// `face`: a convex polygon.
    pub(crate) fn new(face: &[P2], guard: f64) -> Option<Self> {
        let points = hull(face.to_vec());
        if points.is_empty() {
            return None;
        }
        let mut shield = Shield {
            points,
            guard: [[-guard; 2], [guard; 2]],
            planes: vec![],
        };
        // The side normals of a sum of convex sets are those of its terms:
        // the polygon's, and the axes (the square's sides).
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
            .map(|n| (n, shield.support(n)))
            .collect();
        Some(shield)
    }

    /// How far the shield reaches along the unit direction `n`.
    fn support(&self, n: P2) -> f64 {
        let reach = self
            .points
            .iter()
            .map(|p| dot(n, *p))
            .fold(f64::NEG_INFINITY, f64::max);
        let corner = |k: usize| n[k] * self.guard[usize::from(n[k] > 0.)][k];
        reach + (corner(0) + corner(1))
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
            guard,
            planes: vec![],
        };
        // The same terms but for the rectangle's size: the same normals.
        shield.planes = self
            .planes
            .iter()
            .map(|&(n, _)| (n, shield.support(n)))
            .collect();
        Some(shield)
    }

    /// The clear space's sides over a straight move from `from` by `by`
    /// (t in 0..1): what the face has swept by then.
    fn over_line(&self, from: P2, by: P2) -> Vec<HalfSpace> {
        let mut out: Vec<HalfSpace> = self
            .planes
            .iter()
            .map(|&(n, c)| (n, dot(n, by).max(0.), c + dot(n, from)))
            .collect();
        let l = by[0].hypot(by[1]);
        if l > 0. {
            // The sweep's own sides, along the move.
            for m in [[by[1] / l, -by[0] / l], [-by[1] / l, by[0] / l]] {
                out.push((m, 0., self.support(m) + dot(m, from)));
            }
        }
        out
    }

    /// The sides of all the face has swept once a straight move from `from`
    /// by `by` is over.
    pub(crate) fn swept(&self, from: P2, by: P2) -> Vec<(P2, f64)> {
        self.over_line(from, by)
            .into_iter()
            .map(|(n, rate, bound)| (n, bound + rate))
            .collect()
    }
}

/// What of a convex polygon is in none of the convex sets `clear` (each by
/// its sides), as convex polygons.
pub(crate) fn outside_of(polygon: Vec<P2>, clear: &[Vec<(P2, f64)>]) -> Vec<Vec<P2>> {
    clear.iter().fold(vec![polygon], |parts, planes| {
        parts.into_iter().flat_map(|p| less(p, planes)).collect()
    })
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
/// `shields`: the face's, in the tool's frame.
pub(crate) fn exposed_line(
    w0: &[P2],
    w1: &[P2],
    shields: &[Shield],
    from: P2,
    by: P2,
) -> Vec<Vec<P2>> {
    let clear: Vec<Vec<HalfSpace>> = shields.iter().map(|s| s.over_line(from, by)).collect();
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
        .map(|s| s.over_line(piece.from, piece.by))
        .collect();
    exposed_track(&start, &end, &clear)
}

/// A range of a number, its least and greatest value.
type Range = [f64; 2];

fn range(values: impl IntoIterator<Item = f64>) -> Range {
    values
        .into_iter()
        .fold([f64::INFINITY, f64::NEG_INFINITY], |r, v| {
            [r[0].min(v), r[1].max(v)]
        })
}

fn plus(a: Range, b: Range) -> Range {
    [a[0] + b[0], a[1] + b[1]]
}

fn times(a: Range, b: Range) -> Range {
    range([a[0] * b[0], a[0] * b[1], a[1] * b[0], a[1] * b[1]])
}

/// The range of a quotient whose divisor is positive.
fn over(a: Range, b: Range) -> Range {
    times(a, [1. / b[1], 1. / b[0]])
}

/// Where a convex piece of the tool may be by radius, its points (u, v, y)
/// from the nose centre at `c`: points (u, r) whose hull holds (u, √(v² +
/// y²)) of every point of it. A point's radius is at least its v and at
/// most what the radii of the piece's corners span (it is a convex
/// function), so every corner's v and radius are enough. (A boring bar or
/// its insert reaches across the axis. Its corners there keep their v, on
/// the axis's other side: taken to radius 0 instead, the points of the front
/// at the wall and at the axis spanned a sheet square to the axis, in front
/// of a leading edge that leans back, and the hole there counted as rubbed.
/// What the hull has below radius 0 is no place of the tool.)
pub(crate) fn radii(piece: &[P3], c: P2) -> Vec<P2> {
    piece
        .iter()
        .flat_map(|p| {
            let (u, v) = (c[0] + p[0], c[1] + p[1]);
            [[u, v.hypot(p[2])], [u, v]]
        })
        .collect()
}

/// The plane a seat puts the cutting face in: y = slope · (u, v) from the
/// nose centre. `seat`: where it puts the unit u and the unit v of the
/// tool's frame, as (u, v, y).
fn seat_slope([e, f]: &[P3; 2]) -> P2 {
    let det = e[0] * f[1] - f[0] * e[1];
    [
        (e[2] * f[1] - f[2] * e[1]) / det,
        (e[0] * f[2] - f[0] * e[2]) / det,
    ]
}

/// What a cutting move's feed adds to the checks (module note).
pub(crate) struct Feed {
    /// The advance in one turn of the spindle, along each direction the move
    /// has over the step. Empty: none known.
    pub(crate) ways: Vec<P2>,
    /// In a bore: the least radius of the hole the step finds, where the
    /// tool can be.
    pub(crate) hole: Option<f64>,
    /// The nearest to the axis the advance is counted for: closer in, as if
    /// there.
    pub(crate) least: f64,
}

/// A part of a tool piece: its points (u, v, y) from the nose centre, each
/// with how far ahead of it the feed moves what it must keep clear of.
pub(crate) type Lagging = Vec<(P3, Vec<P2>)>;

/// How many times nearer the axis, by halves, a piece in a bore is taken in
/// parts (`Feed::bands`).
const MOST_BANDS: usize = 5;

/// A part of a piece, how near the axis it can be, and whether it is on the
/// far side of it from the nose.
type Band = (Vec<P3>, f64, bool);

impl Feed {
    /// A convex piece in the parts below and above the plane the face is
    /// seated in, with the feed counted. `centres`: the nose centre's places
    /// over the step; `insert`: the piece is the insert's, whose top is the
    /// face itself.
    pub(crate) fn lagging(
        &self,
        piece: &[P3],
        seat: &[P3; 2],
        centres: &[P2],
        insert: bool,
    ) -> Vec<Lagging> {
        if self.ways.is_empty() {
            return vec![piece.iter().map(|p| (*p, vec![])).collect()];
        }
        let slope = seat_slope(seat);
        let whole: Vec<P3> = piece
            .iter()
            .map(|p| [p[0], p[1], dot(slope, [p[0], p[1]]) - p[2]])
            .collect();
        let deep = range(whole.iter().map(|p| p[2]));
        let off = piece.iter().map(|p| p[2].abs()).fold(0., f64::max);
        let halves = if deep[0] < -NOISE && deep[1] > NOISE {
            Vec::from(cut(&whole, 2, 0.))
        } else {
            vec![whole]
        };
        let advance = self
            .ways
            .iter()
            .map(|w| w[0].hypot(w[1]))
            .fold(0., f64::max);
        // What the tilt of the plane takes off the rate it is neared at.
        let tilt = slope[1].abs() * off + slope[0].abs() * advance / TAU;
        halves
            .into_iter()
            .flat_map(|half| self.bands(half, centres, off))
            .map(|(part, near, far)| {
                let rate = 1. / (TAU * (near - tilt).max(self.least));
                let depths = range(part.iter().map(|p| p[2]));
                let above = depths[0] < -NOISE;
                let turns = |depth: f64| {
                    if above {
                        // Above the plane: cut a whole turn ago at most.
                        1.
                    } else if far || (!insert && depths[1] * rate > 0.5) {
                        // Below it: no more than half a turn (and nearly
                        // that on the far side of the axis).
                        0.5
                    } else {
                        depth.max(0.) * rate
                    }
                };
                part.iter()
                    .map(|p| {
                        let share = turns(p[2]);
                        let ahead = |way: &P2| {
                            // (Toward the axis the material's own radius,
                            // which falls behind, covers it below the plane.)
                            let out = if above { way[1] } else { way[1].max(0.) };
                            [share * way[0], share * out]
                        };
                        let y = dot(slope, [p[0], p[1]]) - p[2];
                        ([p[0], p[1], y], self.ways.iter().map(ahead).collect())
                    })
                    .collect()
            })
            .collect()
    }

    /// A piece in parts by how near the axis what stands beside them can be,
    /// along the plane. Outside: as near as its lowest point. In a bore a
    /// piece may lie across the axis, and only the part beside the wall is
    /// near any stock; what is beside a point is no nearer the axis than
    /// that point, nor than the hole. Where the hole is not open yet (the
    /// solid behind a drilled one) the parts say it alone: the whole insert
    /// was held to the feed as if it cut within a nose radius of the axis.
    fn bands(&self, piece: Vec<P3>, centres: &[P2], off: f64) -> Vec<Band> {
        let centre = range(centres.iter().map(|c| c[1]));
        let reach = plus(range(piece.iter().map(|p| p[1])), centre);
        let Some(hole) = self.hole else {
            return vec![(piece, reach[0], false)];
        };
        let least = (hole * hole - off * off).max(0.).sqrt();
        let [far, mut rest] = cut(&piece, 1, -least - centre[1]);
        let mut out = vec![(far, least, true)];
        let mut level = reach[1] / 2.;
        for _ in 0..MOST_BANDS {
            if level <= least.max(self.least) {
                break;
            }
            let [low, wall] = cut(&rest, 1, level - centre[0]);
            out.push((wall, level, false));
            rest = low;
            level /= 2.;
        }
        out.push((rest, least, false));
        out.retain(|(part, ..)| !part.is_empty());
        out
    }
}

/// `radii` of a part with the feed counted: each point, and each ahead of
/// it.
pub(crate) fn lagging_radii(part: &Lagging, c: P2) -> Vec<P2> {
    part.iter()
        .flat_map(|(p, ahead)| {
            let at = radii(std::slice::from_ref(p), c);
            let moved: Vec<P2> = ahead
                .iter()
                .flat_map(|d| at.iter().map(move |q| [q[0] + d[0], q[1] + d[1]]))
                .collect();
            at.into_iter().chain(moved)
        })
        .collect()
}

/// A face grooving blade curved to follow its groove (module note).
pub(crate) struct BladeCurve {
    /// The radii of the grooves its outer and its inner side follow: the
    /// least first groove's outer wall, the greatest one's inner wall.
    pub(crate) outer: f64,
    pub(crate) inner: f64,
    /// How far below its face it reaches, and the tangent of its clearance
    /// below its front edge.
    pub(crate) deep: f64,
    pub(crate) front: f64,
}

impl BladeCurve {
    /// How far from the spindle axis a side that follows the radius `curve`
    /// is, `deep` below the centre plane, where the blade cuts at the radius
    /// `v`: the side's circle, moved so that it passes `v` on the plane. It
    /// moves away from `v` one way only, so its whole height is between the
    /// two.
    fn side(&self, v: f64, curve: f64) -> f64 {
        let (deep, off) = (self.deep.min(curve), v - curve);
        let level = (curve * curve - deep * deep).max(0.).sqrt();
        (off * off + curve * curve + 2. * off * level)
            .max(0.)
            .sqrt()
    }

    /// Where a piece of the blade's outline may be by radius, over its whole
    /// height, with its nose centre at `c`: points (u, r) whose hull holds
    /// it. `feed`: the advance toward -u in one turn, which the blade's
    /// front recedes from as it goes down, by its clearance. (Both are
    /// proportional to the depth and a side's bend grows with its square, so
    /// at every depth a point is between its places on the face and at the
    /// bottom, bent or not.)
    pub(crate) fn radii(&self, piece: &[P3], c: P2, feed: f64) -> Vec<P2> {
        let near = range(piece.iter().map(|p| c[1] + p[1]))[0].max(feed);
        let share = if feed > 0. { feed / (TAU * near) } else { 0. };
        let back = self.deep * (self.front - share);
        piece
            .iter()
            .flat_map(|p| {
                let (u, v) = (c[0] + p[0], c[1] + p[1]);
                let below = [
                    v,
                    v.min(self.side(v, self.inner)),
                    v.max(self.side(v, self.outer)),
                ];
                std::iter::once([u, v]).chain(below.map(|r| [u + back, r]))
            })
            .collect()
    }
}

/// The sides of a ring removed from the stock, [z0, z1, r0, r1], grown by the
/// guard.
pub(crate) fn ring_sides([z0, z1, r0, r1]: [f64; 4], guard: f64) -> Vec<(P2, f64)> {
    vec![
        ([1., 0.], z1 + guard),
        ([-1., 0.], guard - z0),
        ([0., 1.], r1 + guard),
        ([0., -1.], guard - r0),
    ]
}

/// A thread's credit goes back this many turns at most (a tool piece spans
/// a few leads; the turns farther back are left out, which only refuses).
const MOST_TURNS: u32 = 4096;

/// How often a tool piece on a threading pass is cut in two at most.
const MOST_CUTS: usize = 1024;

/// A threading pass (module note): what of the tool's body is in stock that
/// is not in the groove as it climbs.
pub(crate) struct Thread {
    /// Where the nose centre starts, and what the pass moves it by.
    from: P2,
    by: P2,
    /// The share of the pass made in one turn of the spindle.
    turn: f64,
    /// The seated cutting face's shadow on the centre plane.
    shields: Vec<Shield>,
    /// The plane the face is seated in: y = slope · (u, v) from the nose
    /// centre.
    slope: P2,
    guard: f64,
}

/// A cutting move of an insert whose seat tilts it, held in the plane of its
/// face (module note).
pub(crate) struct Seated<'a> {
    /// The step, or an arc piece's chord, as a pass with no lead: the seated
    /// face and where the material beside a piece passed its plane.
    still: Thread,
    arc: Option<&'a ArcPiece>,
    /// The advance in one turn, along each direction the move has.
    ways: Vec<P2>,
    /// What the cut just before swept.
    last: Vec<Vec<(P2, f64)>>,
    /// The nose by radius, and how far off the centre plane it reaches.
    nose: Option<Shield>,
    nose_off: f64,
    /// What the nose swept, by radius, on the cut just before.
    nose_last: Vec<Vec<(P2, f64)>>,
}

impl<'a> Seated<'a> {
    /// As `Thread::new`; `rn`: the nose radius; `cuts`: what was cut just
    /// before, from where and by how much, a line or an arc piece's chord.
    /// None: the seat is level.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        faces: &[Vec<P2>],
        seat: &[P3; 2],
        path: [P2; 2],
        arc: Option<&'a ArcPiece>,
        ways: &[P2],
        cuts: &[(P2, P2, Option<ArcPiece>)],
        rn: f64,
        guard: f64,
    ) -> Option<Self> {
        if seat[0][2] == 0. && seat[1][2] == 0. {
            return None;
        }
        let still = Thread::new(faces, seat, path, 0., guard);
        let swept = |shields: &[Shield]| -> Vec<Vec<(P2, f64)>> {
            let of = |(from, by, arc): &(P2, P2, Option<ArcPiece>)| {
                let one = |s: &Shield| match arc {
                    Some(arc) => s.drawn_in(arc).map(|s| s.swept(*from, *by)),
                    None => Some(s.swept(*from, *by)),
                };
                shields.iter().filter_map(one).collect::<Vec<_>>()
            };
            cuts.iter().flat_map(of).collect()
        };
        let last = swept(&still.shields);
        // The nose's points as seated (its polygon's: steps of at most 2
        // degrees), at the radii they cut at. Farther from the axis a point
        // is lifted less, so toward the axis they are as at the path's least
        // radius, and away from it as if level: within the nose's true image
        // at every place of the path.
        let bow = |arc: Option<&ArcPiece>| arc.map_or(0., |a| a.sag + a.slack);
        let near = cuts
            .iter()
            .map(|(from, by, arc)| (from, by, bow(arc.as_ref())))
            .chain([(&path[0], &path[1], bow(arc))])
            .map(|(from, by, bow)| from[1].min(from[1] + by[1]) - bow)
            .fold(f64::INFINITY, f64::min);
        let reach = rn / 1f64.to_radians().cos() * (1. + 1e-9) + 1e-12;
        let seated: Vec<P3> = faces
            .iter()
            .flatten()
            .filter(|p| p[0].hypot(p[1]) <= reach)
            .map(|p| [0, 1, 2].map(|k| p[0] * seat[0][k] + p[1] * seat[1][k]))
            .collect();
        let nose_off = seated.iter().map(|p| p[2].abs()).fold(0., f64::max);
        let level = |p: &P3| {
            if p[1] > 0. {
                [p[0], p[1]]
            } else {
                [p[0], (near + p[1]).hypot(p[2]) - near]
            }
        };
        let nose = (near > rn)
            .then(|| Shield::new(&seated.iter().map(level).collect::<Vec<_>>(), guard))
            .flatten();
        let nose_last = swept(nose.as_slice());
        Some(Self {
            still,
            arc,
            ways: ways.to_vec(),
            last,
            nose,
            nose_off,
            nose_last,
        })
    }

    /// As `Thread::rub`: how far a convex piece reaches into the stock the
    /// move finds where the seated face has not cut it by then.
    pub(crate) fn rub(&self, piece: &[P3], into: &dyn Fn(&[P2]) -> f64) -> f64 {
        self.still
            .halved(piece, &|cell: &[P3]| self.cell(cell, into))
    }

    /// `rub` of one piece as a whole, its points (u, v, depth).
    fn cell(&self, cell: &[P3], into: &dyn Fn(&[P2]) -> f64) -> f64 {
        let by_nose = self.by_nose(cell, into);
        if by_nose <= 0. {
            return by_nose;
        }
        let Some(met) = self.still.met(cell, 0.) else {
            return by_nose;
        };
        // Above the plane it was cut up to a turn before.
        let above = cell.iter().any(|p| p[2] < -NOISE);
        let late = if above { 1. } else { met.lag[1].max(0.) };
        let place = cell
            .iter()
            .flat_map(|p| met.shift[1].map(|out| [p[0], p[1] + p[2] * out]))
            .collect();
        self.exposed(place, late, &self.still.shields)
            .into_iter()
            .flat_map(|part| outside_of(part, &self.last))
            .flat_map(|part| {
                // By its own radius, and less what the nose had cut before.
                let at = |off: f64| part.iter().map(move |p| [p[0], p[1].hypot(off)]);
                let own = hull(at(met.least_off).chain(at(met.off)).collect());
                outside_of(own, &self.nose_last)
            })
            .map(|part| into(&part))
            .fold(f64::NEG_INFINITY, f64::max)
            .min(by_nose)
    }

    /// `cell`, the piece at its own radii held to what the nose has swept
    /// alone. It cut near the centre plane, so what stands beside the piece
    /// below that passed it on the way there, and what stands beside a piece
    /// higher up has not come to it yet: a turn before, then.
    fn by_nose(&self, cell: &[P3], into: &dyn Fn(&[P2]) -> f64) -> f64 {
        let piece: Vec<P3> = cell
            .iter()
            .map(|p| [p[0], p[1], self.still.across(p)])
            .collect();
        let ends = [self.still.place(0.), self.still.place(1.)];
        let nearest = range(piece.iter().flat_map(|p| ends.map(|c| (c[1] + p[1]).abs())))[0];
        let y = range(piece.iter().map(|p| p[2]));
        let late = if y[1] > -self.nose_off || nearest <= 0. {
            1.
        } else {
            metallic::atan2(self.nose_off - y[0], nearest) / TAU
        };
        let place = ends
            .iter()
            .flat_map(|c| {
                radii(&piece, *c)
                    .into_iter()
                    .map(|q| [q[0] - c[0], q[1] - c[1]])
            })
            .collect();
        self.exposed(place, late, self.nose.as_slice())
            .into_iter()
            .flat_map(|part| outside_of(part, &self.nose_last))
            .map(|part| into(&part))
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Where the points `place`, in the tool's frame, and all up to `late` of
    /// a turn's advance ahead of them are while `shields` have not swept there.
    fn exposed(&self, mut place: Vec<P2>, late: f64, shields: &[Shield]) -> Vec<Vec<P2>> {
        let ahead: Vec<P2> = place
            .iter()
            .flat_map(|p| {
                let ways = self.ways.iter();
                ways.map(|w| [p[0] + late * w[0], p[1] + late * w[1]])
            })
            .collect();
        place.extend(ahead);
        let place = hull(place);
        match self.arc {
            Some(arc) => exposed_fixed(&place, shields)
                .iter()
                .flat_map(|part| exposed_arc(part, shields, arc))
                .collect(),
            None => {
                let at = |t: f64| -> Vec<P2> {
                    let c = self.still.place(t);
                    place.iter().map(|p| [p[0] + c[0], p[1] + c[1]]).collect()
                };
                exposed_line(&at(0.), &at(1.), shields, self.still.from, self.still.by)
            }
        }
    }
}

/// Where the material beside a piece of the body met the face's plane some
/// whole turns before the last time, over the piece and the pass.
struct Met {
    /// The piece's points as the tool had them then, but for the part of a
    /// turn besides: (u, v, depth below the face's plane).
    piece: Vec<P3>,
    /// How much farther along z and r the material was when it met the
    /// plane, per mm of that depth.
    shift: [Range; 2],
    /// How many turns ago.
    lag: Range,
    /// What the pass has moved the tool by since, back along it: in z by
    /// the whole shift, in radius.
    since: [Range; 2],
    /// How far off the centre plane it met it, at most and at least.
    off: f64,
    least_off: f64,
}

impl Thread {
    /// `faces`: the convex pieces of the cutting face, in the tool's frame;
    /// `seat`: where the seat puts the unit u and the unit v of that frame,
    /// as (u, v, y); `path`: the nose centre's start and what the pass moves
    /// it by.
    pub(crate) fn new(
        faces: &[Vec<P2>],
        seat: &[P3; 2],
        path: [P2; 2],
        turn: f64,
        guard: f64,
    ) -> Self {
        let [e, f] = seat;
        let shields = faces
            .iter()
            .filter_map(|face| {
                let seated: Vec<P2> = face
                    .iter()
                    .map(|p| [p[0] * e[0] + p[1] * f[0], p[0] * e[1] + p[1] * f[1]])
                    .collect();
                Shield::new(&seated, guard)
            })
            .collect();
        Self {
            from: path[0],
            by: path[1],
            turn,
            shields,
            slope: seat_slope(seat),
            guard,
        }
    }

    /// How far a convex piece of the tool, its points (u, v, y) from the
    /// nose centre, reaches into the stock the pass finds (`into`: how far
    /// a polygon (u, r) does) where it is not in the groove the face has cut
    /// by then. Not positive: clear.
    pub(crate) fn rub(&self, piece: &[P3], into: &dyn Fn(&[P2]) -> f64) -> f64 {
        self.halved(piece, &|cell: &[P3]| self.cell(cell, into))
    }

    /// The worst of a measure of a piece, taken by its points' depth below the
    /// face's plane: where it says rub the piece is cut in two and each half
    /// measured again, until it is no larger than the guard.
    fn halved(&self, piece: &[P3], measure: &dyn Fn(&[P3]) -> f64) -> f64 {
        // From here on by its depth below the face's plane, not by y.
        let whole: Vec<P3> = piece
            .iter()
            .map(|p| [p[0], p[1], dot(self.slope, [p[0], p[1]]) - p[2]])
            .collect();
        let deep = range(whole.iter().map(|p| p[2]));
        // What is above the plane has yet to meet the face this turn.
        let mut cells = if deep[0] < -NOISE && deep[1] > NOISE {
            Vec::from(cut(&whole, 2, 0.))
        } else {
            vec![whole]
        };
        let (mut worst, mut cuts) = (f64::NEG_INFINITY, 0);
        while let Some(cell) = cells.pop() {
            let rub = measure(&cell);
            if rub <= 0. {
                worst = worst.max(rub);
                continue;
            }
            // Across its longest side.
            let sides = [0, 1, 2].map(|k| range(cell.iter().map(|p| p[k])));
            let size = |k: usize| sides[k][1] - sides[k][0];
            let long = (1..3).fold(0, |a, b| if size(b) > size(a) { b } else { a });
            if size(long) <= self.guard || cuts == MOST_CUTS {
                return rub;
            }
            cuts += 1;
            cells.extend(cut(&cell, long, (sides[long][0] + sides[long][1]) / 2.));
        }
        worst
    }

    /// Where the nose centre is at the share t of the pass.
    fn place(&self, t: f64) -> P2 {
        [self.from[0] + t * self.by[0], self.from[1] + t * self.by[1]]
    }

    /// How far off the centre plane a point (u, v, depth) is.
    fn across(&self, p: &P3) -> f64 {
        dot(self.slope, [p[0], p[1]]) - p[2]
    }

    /// `rub` of one piece as a whole, its points (u, v, depth). It is clear
    /// if the groove of any one turn holds it, once the pass has made that,
    /// and it is out of the stock until then.
    fn cell(&self, cell: &[P3], into: &dyn Fn(&[P2]) -> f64) -> f64 {
        let piece: Vec<P3> = cell.iter().map(|p| [p[0], p[1], self.across(p)]).collect();
        let until = |t: f64| {
            let ends = [self.place(0.), self.place(t)];
            into(&hull(ends.iter().flat_map(|c| radii(&piece, *c)).collect()))
        };
        let mut least = until(1.);
        let above = cell.iter().any(|p| p[2] < -NOISE);
        for k in u32::from(above)..=MOST_TURNS {
            if least <= 0. || (f64::from(k) - 1.) * self.turn >= 1. {
                break;
            }
            let Some(met) = self.met(cell, f64::from(k)) else {
                continue;
            };
            // From when the pass was under way that long ago.
            let from = f64::max(met.lag[1] * self.turn, 0.);
            if from >= 1. {
                continue;
            }
            least = least.min(until(from).max(self.beside(&met, from, into)));
        }
        least
    }

    /// How far the material beside a piece that did not come through the
    /// face where `met` says reaches into the stock, from the instant `from`
    /// to the end of the pass.
    fn beside(&self, met: &Met, from: f64, into: &dyn Fn(&[P2]) -> f64) -> f64 {
        let mut image = vec![];
        for p in &met.piece {
            for along in met.shift[0] {
                for out in met.shift[1] {
                    image.push([p[0] + p[2] * along, p[1] + p[2] * out]);
                }
            }
        }
        let clear: Vec<_> = self.shields.iter().map(|s| s.planes.clone()).collect();
        let mut most = f64::NEG_INFINITY;
        for part in outside_of(hull(image), &clear) {
            // It stands beside the tool where it is now, at the radius it
            // was at then.
            let mut at = vec![];
            for c in [self.place(from), self.place(1.)] {
                for x in &part {
                    for along in met.since[0] {
                        for rise in met.since[1] {
                            let (u, v) = (c[0] + x[0] - along, c[1] + x[1] - rise);
                            at.extend([[u, v], [u, v.hypot(met.off)]]);
                        }
                    }
                }
            }
            most = most.max(into(&hull(at)));
        }
        most
    }

    /// Where the material beside a piece, its points (u, v, depth), met the
    /// face's plane, `turns` whole turns before the time nearest to now
    /// (module note). None: no bound found on it.
    fn met(&self, cell: &[P3], turns: f64) -> Option<Met> {
        // The pass's advance per radian, and in those turns.
        let per = self.by.map(|d| d * self.turn / TAU);
        let back = self.by.map(|d| d * self.turn * turns);
        let [a, b] = self.slope;
        let drift = a * per[0] + b * per[1];
        // The plane goes with the tool: where it is tilted along the pass,
        // the piece was at another depth below it.
        let piece: Vec<P3> = cell
            .iter()
            .map(|p| {
                [
                    p[0] + back[0],
                    p[1] + back[1],
                    p[2] + a * back[0] + b * back[1],
                ]
            })
            .collect();
        let centre = range([self.from[1], self.from[1] + self.by[1]]);
        let [u, deep] = [0, 2].map(|k| range(piece.iter().map(|p| p[k])));
        let y = range(cell.iter().map(|p| self.across(p)));
        let v = plus(centre, range(cell.iter().map(|p| p[1])));
        if v[0] <= 0. {
            return None;
        }
        let radius = [v[0], v[1].hypot(y[0].abs().max(y[1].abs()))];
        let angle = range(v.into_iter().flat_map(|v| y.map(|y| metallic::atan2(y, v))));
        let farthest = deep[0].abs().max(deep[1].abs());
        // Over a way of at most `most` radians: how far from the axis the
        // material is along the plane, and how fast it nears the plane.
        let way = |most: f64| -> Option<[Range; 2]> {
            let angle = [
                angle[0] - if deep[0] < 0. { most } else { 0. },
                angle[1] + if deep[1] > 0. { most } else { 0. },
            ];
            let steep = angle[0].abs().max(angle[1].abs());
            if steep >= 1.5 {
                return None;
            }
            let flat = if angle[0] <= 0. && angle[1] >= 0. {
                0.
            } else {
                angle[0].abs().min(angle[1].abs())
            };
            let along = [
                radius[0] * metallic::cos(steep),
                radius[1] * metallic::cos(flat),
            ];
            let across = times(radius, [metallic::sin(angle[0]), metallic::sin(angle[1])]);
            let rate = plus(plus(along, times([b; 2], across)), [-drift; 2]);
            (rate[0] > 0.).then_some([along, rate])
        };
        // It gets there within the way if it nears the plane fast enough all
        // along it; then the way is no longer than that, and is bound again.
        let mut most = (2. * farthest / v[0]).min(1.4);
        let [mut along, mut rate] = way(most)?;
        if farthest / rate[0] > most {
            return None;
        }
        for _ in 0..3 {
            most = most.min(farthest / rate[0]);
            [along, rate] = way(most)?;
        }
        let turned = over(deep, rate);
        let shift = over([per[0]; 2], rate);
        let rise = plus(times(turned, [per[1]; 2]), [back[1]; 2]);
        let then = [
            plus(u, times(deep, shift)),
            plus(plus(along, [-centre[1], -centre[0]]), rise),
        ];
        let off = plus(times([a; 2], then[0]), times([b; 2], then[1]));
        let fall = times(over(along, rate), over(plus(y, off), plus(along, along)));
        let out = plus([-fall[1], -fall[0]], over([per[1]; 2], rate));
        Some(Met {
            piece,
            shift: [shift, out],
            lag: turned.map(|g| turns + g / TAU),
            since: [plus(times(deep, shift), [back[0]; 2]), rise],
            off: off[0].abs().max(off[1].abs()),
            least_off: if off[0] <= 0. && off[1] >= 0. {
                0.
            } else {
                off[0].abs().min(off[1].abs())
            },
        })
    }
}

/// The two parts of a convex piece, by points whose hull it is, below and
/// above `at` along one axis. (Its section there is held by the points any
/// two of its points put on it; of those, the section's corners.)
fn cut(piece: &[P3], axis: usize, at: f64) -> [Vec<P3>; 2] {
    let [i, j] = [[1, 2], [0, 2], [0, 1]][axis];
    let mut section = vec![];
    for p in piece.iter().filter(|p| p[axis] < at) {
        for q in piece.iter().filter(|q| q[axis] > at) {
            let k = (at - p[axis]) / (q[axis] - p[axis]);
            section.push([p[i] + k * (q[i] - p[i]), p[j] + k * (q[j] - p[j])]);
        }
    }
    let section: Vec<P3> = hull(section)
        .into_iter()
        .map(|x| {
            let mut p = [at; 3];
            (p[i], p[j]) = (x[0], x[1]);
            p
        })
        .collect();
    let mut halves = [section.clone(), section];
    for p in piece {
        if p[axis] <= at {
            halves[0].push(*p);
        }
        if p[axis] >= at {
            halves[1].push(*p);
        }
    }
    halves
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

    /// Whether x is in face ⊕ square(guard), from the definition: some point
    /// within the square of x is in the face. Over the u's both reach, the
    /// face's lower boundary is convex and its upper one concave, each
    /// straight between vertices: how far the square is from being beside
    /// the face there is least at an end, a vertex, or where being too low
    /// and being too high are equal.
    fn in_shield(face: &[P2], guard: f64, x: P2) -> bool {
        let (lo, hi) = face
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
                (l.min(p[0]), h.max(p[0]))
            });
        let (a, b) = ((x[0] - guard).max(lo), (x[0] + guard).min(hi));
        if a > b {
            return false;
        }
        // (Most points are nowhere near.)
        let v = range(face.iter().map(|p| p[1]));
        if x[1] + guard < v[0] || x[1] - guard > v[1] {
            return false;
        }
        let mut us = vec![a, b];
        us.extend(face.iter().map(|p| p[0]).filter(|u| *u > a && *u < b));
        us.sort_by(f64::total_cmp);
        // How much too low and too high the square is at each.
        let off: Vec<[f64; 2]> = us
            .into_iter()
            .filter_map(|u| span(face, u))
            .map(|[low, high]| [low - (x[1] + guard), x[1] - guard - high])
            .collect();
        off.iter().any(|d| d[0].max(d[1]) <= 0.)
            || off.windows(2).any(|w| {
                let (p, q) = (w[0][0] - w[0][1], w[1][0] - w[1][1]);
                p * q < 0. && w[0][0] + p / (p - q) * (w[1][0] - w[0][0]) <= 0.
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
            let face = numbers.polygon([0., 0.], 3.);
            let centre = [2. * (numbers.next() - 0.5), 2. * (numbers.next() - 0.5)];
            let body = numbers.polygon(centre, 4.);
            if face.len() < 3 || body.len() < 3 {
                continue;
            }
            let from = [10. * numbers.next(), 20. + 5. * numbers.next()];
            let by = [6. * (numbers.next() - 0.5), 6. * (numbers.next() - 0.5)];
            let shield = Shield::new(&face, guard).unwrap();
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
            );
            // Whether x is clear at the instant t with the guard `g`: in
            // the face at some instant up to t (sampled finer than the
            // margin).
            let steps = 4000;
            let clear = |x: P2, t: f64, g: f64| -> bool {
                let last = (t * steps as f64).floor() as usize;
                std::iter::once(t)
                    .chain((0..=last).map(|k| k as f64 / steps as f64))
                    .any(|s| {
                        let local = [x[0] - from[0] - s * by[0], x[1] - from[1] - s * by[1]];
                        in_shield(&face, g, local)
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
            // All of it swept once the move is over: what of the body then
            // is in none of it (a rapid from there, #252).
            let end = hull(at(&body, 1.));
            let swept = [shield.swept(from, by)];
            let left = outside_of(end.clone(), &swept);
            for x in points_of(&end) {
                if !clear(x, 1., guard + margin) {
                    assert!(
                        left.iter().any(|p| inside(p, x, 1e-7)),
                        "case {case}: {x:?}"
                    );
                }
            }
        }
        assert!(exposed_points > 5_000 && shielded_points > 5_000);
    }

    /// A body within the face is not exposed; one beside it is, where it is
    /// beside it; behind the face along the move, until the face's sweep
    /// reaches it.
    #[test]
    fn what_trails_the_face_is_exposed_until_the_sweep_reaches_it() {
        // A face 2 wide and 4 high, moving 10 along -u from u 0.
        let face = [[-1., 0.], [1., 0.], [1., 4.], [-1., 4.]];
        let square = |u: f64, v: f64| vec![[u, v], [u + 1., v], [u + 1., v + 1.], [u, v + 1.]];
        let run = |body: &[P2]| {
            let shield = [Shield::new(&face, 0.).unwrap()];
            let end: Vec<P2> = body.iter().map(|p| [p[0] - 10., p[1]]).collect();
            exposed_line(body, &end, &shield, [0., 0.], [-10., 0.])
        };
        let extent = |polygons: &[Vec<P2>]| {
            polygons
                .iter()
                .flatten()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |e, p| {
                    [e[0].min(p[0]), e[1].max(p[0])]
                })
        };
        // Within the face: never exposed.
        assert!(run(&square(-0.5, 3.)).is_empty());
        // 3 behind the face's back (u 4..5): exposed from its start until
        // its front (u 4) reaches the face's first place (u 1).
        let behind = extent(&run(&square(4., 3.)));
        assert!(
            (behind[0] - 1.).abs() < 1e-9 && (behind[1] - 5.).abs() < 1e-9,
            "{behind:?}"
        );
        // Ahead of the face: all along.
        let ahead = extent(&run(&square(-4., 3.)));
        assert!(
            (ahead[0] + 14.).abs() < 1e-9 && (ahead[1] + 3.).abs() < 1e-9,
            "{ahead:?}"
        );
        // Beyond the face, above or below it: all along, even at its u. (Above
        // it was counted as clear, whatever stood there, #252.)
        for v in [5., -3.] {
            let beyond = extent(&run(&square(-0.5, v)));
            assert!(
                (beyond[0] + 10.5).abs() < 1e-9 && (beyond[1] - 0.5).abs() < 1e-9,
                "{beyond:?}"
            );
        }
        // An edge that leans back from the nose (a 95 degree side angle): a
        // body above the nose, in front of the edge there, meets what the
        // edge has yet to cut. In the same place within a face whose edge is
        // square it is clear.
        let lean = 4. * 5f64.to_radians().tan();
        let leaning = [[-1., 0.], [1., 0.], [1., 4.], [lean - 1., 4.]];
        let head = vec![[-0.9, 3.], [0.5, 3.], [0.5, 3.9], [-0.9, 3.9]];
        assert!(run(&head).is_empty());
        let shield = [Shield::new(&leaning, 0.).unwrap()];
        let end: Vec<P2> = head.iter().map(|p| [p[0] - 10., p[1]]).collect();
        let ahead = extent(&exposed_line(&head, &end, &shield, [0., 0.], [-10., 0.]));
        assert!((ahead[0] + 10.9).abs() < 1e-9, "{ahead:?}");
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
        /// Whether the face, with the guard `g`, is at x at the share t of
        /// the arc or was before, from the definition: at t and at `steps`
        /// instants before it.
        fn clear(&self, face: &[P2], g: f64, x: P2, t: f64, steps: usize) -> bool {
            let last = (t * steps as f64).floor() as usize;
            std::iter::once(t)
                .chain((0..=last).rev().map(|k| k as f64 / steps as f64))
                .any(|s| {
                    let c = self.at(s);
                    in_shield(face, g, [x[0] - c[0], x[1] - c[1]])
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
                slack: if case % 5 == 0 { 0.002 } else { 0. },
            };
            assert!(arc.length() / steps as f64 <= 2. * margin);
            let shield = [Shield::new(&face, guard).unwrap()];
            let polygons = exposed_arc(&body, &shield, &arc.piece());
            let samples = points_of(&body);
            for k in 0..=12 {
                let t = k as f64 / 12.;
                let c = arc.at(t);
                for w in &samples {
                    let x = [c[0] + w[0], c[1] + w[1]];
                    if in_shield(&face, guard + margin, *w) {
                        continue;
                    }
                    if arc.clear(&face, guard + margin, x, t, steps) {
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
                        && !arc.clear(&face, less, *x, t, steps)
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
        // A face 2 wide and 2 high; a body 0.4 behind its back, above its
        // floor. The nose centre runs 3 along -u on an arc of radius 100,
        // which bows 0.01125 from its chord.
        let face = [[-1., 0.], [1., 0.], [1., 2.], [-1., 2.]];
        let body = vec![[1.4, 0.5], [2.4, 0.5], [2.4, 1.5], [1.4, 1.5]];
        let guard = 0.05;
        let shield = [Shield::new(&face, guard).unwrap()];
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
                if !arc.clear(&face, guard, x, t, 600) {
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

    /// A tooth whose tip is at the nose centre, `h` high, toward +v (an
    /// outside tool) or -v (one in a bore): a 60 degree triangle, each of
    /// its sides moved in by `e`.
    fn tooth(h: f64, e: f64, up: f64) -> [P2; 3] {
        let half = (h - 3. * e) * 30f64.to_radians().tan();
        [
            [0., up * 2. * e],
            [half, up * (h - e)],
            [-half, up * (h - e)],
        ]
    }

    /// A seat that is not tilted: the face lies in the centre plane.
    const LEVEL: [P3; 2] = [[1., 0., 0.], [0., 1., 0.]];

    /// A threading pass: the groove the face cut a turn before is clear, a
    /// lead back; the crest beside it, the groove to come and everything
    /// before the first turn is over are not.
    #[test]
    fn a_threads_groove_is_clear_whole_turns_back_and_its_crests_are_not() {
        // A 60 degree tooth, tip at the nose centre, running 12 along -u in
        // four turns: 3 a turn, its groove 0.924 wide 0.8 above the tip. Far
        // from the axis, and a finger that is thin across the centre plane:
        // what stands beside it met the face whole turns ago.
        let faces = [tooth(1.5, 0., 1.).to_vec()];
        let pass = |length: f64| {
            let path = [[0., 100.], [-length, 0.]];
            Thread::new(&faces, &LEVEL, path, 3. / length, 1e-3)
        };
        // A finger 0.2 wide, 0.8 to 1.2 above the tip, about u; the stock
        // stands at every radius below u = `to`. Whether it rubs.
        let rubs = |thread: &Thread, u: f64, to: f64| {
            let mut finger = vec![];
            for x in [u - 0.1, u + 0.1] {
                for v in [0.8, 1.2] {
                    finger.extend([[x, v, 1e-3], [x, v, -1e-3]]);
                }
            }
            let into = |p: &[P2]| to - range(p.iter().map(|p| p[0]))[0];
            thread.rub(&finger, &into) > 0.
        };
        // How far along -u the finger is while it is not in the groove.
        let four = pass(12.);
        let is = |thread: &Thread, u: f64, low: f64| {
            assert!(!rubs(thread, u, low - 0.02), "{u}: beyond {low}");
            assert!(rubs(thread, u, low + 0.02), "{u}: not to {low}");
        };
        // One lead behind the tooth: for the first turn, to 2.9 - 3.
        is(&four, 3., -0.1);
        // Two leads behind it: for the first two turns.
        is(&four, 6., 5.9 - 6.);
        // On the crest between two grooves, and a lead ahead of the tooth:
        // all along.
        is(&four, 1.5, 1.4 - 12.);
        is(&four, -3., -3.1 - 12.);
        // A pass shorter than a turn credits nothing.
        is(&pass(2.9), 3., 0.);
    }

    /// The body under a threading insert's face is in the groove as it
    /// climbs, not as if it ran square to the axis: a flank the lead carries
    /// the groove's wall into rubs, though it is under the face; with enough
    /// clearance, or seated with the thread's angle, it does not. Each case
    /// is held to the definition: points of the body, each turned back round
    /// the axis (and the tool back along the pass) to where it was in the
    /// face's plane, are in the face there or not.
    #[test]
    fn a_threads_flank_is_held_to_the_groove_as_it_climbs() {
        // (inside, the lead, its hand, the flanks' clearance, the seat's
        // tilt along the axis, degrees; whether it rubs). Outside: the nose
        // centre at r 13.5, 1.5 below the crests, an insert 3 thick; at that
        // radius a lead of 12 climbs 8.05 degrees. Inside: at r 11.5, 1.5
        // beyond the crests, 1.5 thick.
        for (inside, lead, hand, clearance, tilt, rubs) in [
            (false, 2., -1., 7., 0., false),
            (false, 12., -1., 2., 0., true),
            (false, 12., -1., 12., 0., false),
            (false, 12., -1., 2., 8.05, false),
            (false, 12., -1., 2., -8.05, true),
            (false, 12., 1., 2., 0., true),
            (false, 12., 1., 12., 0., false),
            (false, 12., 1., 2., -8.05, false),
            (false, 12., 1., 2., 8.05, true),
            (true, 1.5, -1., 11., 0., false),
            (true, 12., -1., 2., 0., true),
            (true, 12., -1., 15., 0., false),
            (true, 12., 1., 2., 0., true),
            (true, 12., 1., 15., 0., false),
        ] {
            let (nose, crest, thick, up): (f64, f64, f64, f64) = if inside {
                (11.5, 10., 1.5, -1.)
            } else {
                (13.5, 15., 3., 1.)
            };
            let slope = f64::tan(f64::to_radians(clearance));
            // The seat turns the insert about its radial axis: its bottom
            // goes toward +u where the tilt is positive.
            let (sin, cos) = f64::to_radians(tilt).sin_cos();
            let seated =
                |x: P2, depth: f64| [x[0] * cos + depth * sin, x[1], x[0] * sin - depth * cos];
            let corners = |depth: f64| tooth(3., depth * slope, up);
            let body: Vec<P3> = [0., thick]
                .iter()
                .flat_map(|d| corners(*d).map(|x| seated(x, *d)))
                .collect();
            let seat = [seated([1., 0.], 0.), seated([0., 1.], 0.)];
            // Five leads along the axis, from two leads in front of the bar,
            // which stands beyond u = 0.
            let path = [[-2. * hand * lead, nose], [5. * hand * lead, 0.]];
            let faces = [corners(0.).to_vec()];
            let thread = Thread::new(&faces, &seat, path, 0.2, 1e-3);
            let into = |p: &[P2]| {
                let reach = range(p.iter().map(|p| hand * p[0]))[1];
                let r = range(p.iter().map(|p| p[1]));
                let deep = if inside { r[1] - crest } else { crest - r[0] };
                if reach <= 0. { reach.min(-1e-3) } else { deep }
            };
            // The definition: how far outside the face the worst of the
            // points beside standing material came through its plane.
            let shadow = corners(0.).map(|x| [x[0] * cos, x[1]]);
            let mut worst = f64::NEG_INFINITY;
            for i in 0..=30 {
                let depth = thick * i as f64 / 30.;
                let ring = corners(depth);
                for k in 0..3 {
                    let (p, q) = (ring[k], ring[(k + 1) % 3]);
                    for j in 0..=12 {
                        let share = j as f64 / 12.;
                        let x = [0, 1].map(|k| p[k] + share * (q[k] - p[k]));
                        let [u, v, y] = seated(x, depth);
                        let r = (nose + v).hypot(y);
                        let free = if inside { r <= crest } else { r >= crest };
                        if free {
                            continue;
                        }
                        let back = |angle: f64| {
                            let (s, c) = angle.sin_cos();
                            [
                                u + angle * hand * lead / TAU,
                                (nose + v) * c - y * s,
                                y * c + (nose + v) * s,
                            ]
                        };
                        let (mut low, mut high) = (0., 1.);
                        for _ in 0..60 {
                            let angle = (low + high) / 2.;
                            let at = back(angle);
                            if at[2] < at[0] * sin / cos {
                                low = angle;
                            } else {
                                high = angle;
                            }
                        }
                        let at = back(high);
                        let at = [at[0], at[1] - nose];
                        // Outside of a triangle by its sides, either way
                        // round.
                        let turn = (shadow[1][0] - shadow[0][0]) * (shadow[2][1] - shadow[0][1])
                            - (shadow[1][1] - shadow[0][1]) * (shadow[2][0] - shadow[0][0]);
                        for k in 0..3 {
                            let (a, b) = (shadow[k], shadow[(k + 1) % 3]);
                            let d = [b[0] - a[0], b[1] - a[1]];
                            let out = d[1] * (at[0] - a[0]) - d[0] * (at[1] - a[1]);
                            worst = worst.max(turn.signum() * out / d[0].hypot(d[1]));
                        }
                    }
                }
            }
            let case = (inside, lead, hand, clearance, tilt);
            if rubs {
                assert!(worst > 0.02, "{case:?} {worst}");
            } else {
                assert!(worst < 1e-9, "{case:?} {worst}");
            }
            // Under the face as if the groove ran square to the axis: what
            // passed before, clear in every case with a level seat.
            if tilt == 0. {
                let square = [Shield::new(&faces[0], 1e-3).unwrap()];
                let flat: Vec<P2> = body.iter().map(|p| [p[0], p[1]]).collect();
                assert!(exposed_fixed(&flat, &square).is_empty(), "{case:?}");
            }
            assert_eq!(thread.rub(&body, &into) > 0., rubs, "{case:?}");
        }
    }

    /// A boring insert that reaches across the axis is held, wherever it is
    /// beside stock, to at least the part of a turn since that met the face,
    /// and at the wall to no more than twice it. It was held all over to what cuts a
    /// nose radius from the axis when the hole did not go on behind the cut.
    #[test]
    fn a_boring_insert_is_held_to_the_feed_by_where_each_part_of_it_is() {
        // From r 9, the wall, across the axis to 3 beyond it; 3 thick.
        let piece: Vec<P3> = [[0., 0.], [1., 0.], [1., -12.], [0., -12.]]
            .iter()
            .flat_map(|p| [[p[0], p[1], 0.], [p[0], p[1], -3.]])
            .collect();
        let feed = Feed {
            ways: vec![[-0.3, 0.]],
            hole: Some(0.),
            least: 0.4,
        };
        let parts = feed.lagging(&piece, &LEVEL, &[[0., 9.]], true);
        let mut covered: Vec<Range> = vec![];
        for part in &parts {
            covered.push(range(part.iter().map(|(p, _)| 9. + p[1])));
            for (p, ahead) in part {
                let (r, y) = (9. + p[1], p[2]);
                assert_eq!((ahead.len(), ahead[0][1]), (1, 0.));
                let turns = ahead[0][0] / -0.3;
                // The way round to the face, from the definition; not asked
                // within the nose radius of the axis.
                let way = f64::atan2(-y, r) / TAU;
                assert!(way <= turns + 1e-12 || r.abs() < 0.4, "{p:?} {turns}");
                if r > 4.5 + 1e-9 {
                    // At the wall 0.053 of a turn; no more than twice that.
                    assert!(turns <= 0.107 * -y / 3. + 1e-12, "{p:?} {turns}");
                }
            }
        }
        // The parts are the whole piece, end to end.
        covered.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert!((covered[0][0] + 3.).abs() < 1e-12, "{covered:?}");
        assert!((covered[covered.len() - 1][1] - 9.).abs() < 1e-12);
        assert!(covered.windows(2).all(|w| w[1][0] <= w[0][1] + 1e-12));
        // In a hole that is open all the way the wall's parts alone matter:
        // no part there is nearer the axis than the hole.
        let open = Feed {
            hole: Some(8.),
            ..feed
        };
        for part in open.lagging(&piece, &LEVEL, &[[0., 9.]], true) {
            for (p, ahead) in part {
                let turns = ahead[0][0] / -0.3;
                let most = 3. / (TAU * 7.4);
                assert!(turns <= most + 1e-3, "{p:?} {turns}");
            }
        }
    }

    /// Where a piece crosses the axis its image is its own edge continued,
    /// not a sheet from its front at the wall down to the axis.
    #[test]
    fn a_piece_across_the_axis_is_no_farther_forward_than_its_edge() {
        // A leading edge leaning back 5 degrees, from r 9 to 3 past the axis.
        let lean = 5f64.to_radians().tan();
        let edge = |r: f64| (9. - r) * lean;
        let piece = [[edge(9.), 0., 0.], [edge(-3.), -12., 0.], [4., 0., 0.]];
        let image = hull(radii(&piece, [0., 9.]));
        for i in 0..=120 {
            let r = 9. - 0.1 * i as f64;
            let ahead = [edge(r) - 1e-6, r];
            let inside = (0..image.len()).all(|k| {
                let (a, b) = (image[k], image[(k + 1) % image.len()]);
                (b[0] - a[0]) * (ahead[1] - a[1]) >= (b[1] - a[1]) * (ahead[0] - a[0])
            });
            assert!(!inside, "r {r}: {image:?}");
        }
        // Every point of it is in the image at its radius: past the axis too.
        for r in [8., 3., 0., -1., -3.] {
            let at = [edge(r), f64::abs(r)];
            let inside = (0..image.len()).all(|k| {
                let (a, b) = (image[k], image[(k + 1) % image.len()]);
                (b[0] - a[0]) * (at[1] - a[1]) - (b[1] - a[1]) * (at[0] - a[0]) >= -1e-9
            });
            assert!(inside, "r {r}: {image:?}");
        }
    }

    /// Without a parametrised move, the body less the face's own place.
    #[test]
    fn the_fixed_exposed_part_is_the_body_less_the_shields() {
        let face = [[-1., 0.], [1., 0.], [1., 3.], [-1., 3.]];
        let shield = [Shield::new(&face, 0.01).unwrap()];
        // A body 4 wide over the face: its parts beside the face (beyond
        // the guard) are exposed, nothing within it.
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
        // A body inside the face: nothing. One that goes on past the face's
        // end: that much of it.
        let within = [[-0.5, 0.5], [0.5, 0.5], [0.5, 2.9], [-0.5, 2.9]];
        assert!(exposed_fixed(&within, &shield).is_empty());
        let past = [[-0.5, 0.5], [0.5, 0.5], [0.5, 9.], [-0.5, 9.]];
        let parts = exposed_fixed(&past, &shield);
        assert_eq!(parts.len(), 1);
        assert!(parts[0].iter().all(|p| p[1] >= 3.01 - 1e-9), "{parts:?}");
    }
}
