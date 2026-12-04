//! The shapes of a thermal cut's leads, and where each lies.
//!
//! Cutting CAM offers a lead as a straight line of a length at an angle to
//! the edge, as a tangent arc of a radius and a sweep, and as the two
//! together, the line tangent to the arc (Aerotech CADFusion 3.00.000 help,
//! "Lead Moves": "A lead move can be a line or it can be a circular arc",
//! the line with its angle and length, the arc with the "full angle that the
//! lead move sweeps through" and its radius; Autodesk Fusion, "2D Contour
//! reference", Linking tab: "Lead-In Sweep Angle: Specifies the sweep of the
//! lead-in arc", "Linear Lead-In Distance" for the straight move the
//! controller turns radius compensation on over, the lead-out alike; eCam
//! "Generic cutting module": tangent arc, perpendicular, slant line and
//! "Extension", which puts the leads at a corner). A lead-in runs from the
//! pierce point over its straight part and then its arc onto the cut; the
//! lead-out leaves over its arc, then its straight part, so one `Lead`
//! describes either, read from the cut outward.
//!
//! - `Lead { length_mm, radius_mm }`: the straight part square to the edge,
//!   then a quarter-turn arc tangent to the cut (camlib's lead since the
//!   first thermal cut; unchanged, so its programs are too).
//! - `sweep_deg`: the same with an arc of that sweep (`Lead.arc`, and
//!   `Lead.line_arc` / `Lead.arc_line` with a straight part tangent to it).
//! - `angle_deg`: a straight lead alone, at that angle to the edge's tangent
//!   (`Lead.line`): 0 in line with it (along the edge's extension), 90 square
//!   to it. Lead-ins allow 0..=90; lead-outs allow 0 up to below
//!   `LEAD_OUT_LINE_ANGLE_LIMIT_DEG` (180), so an angle above 90 turns back
//!   into the scrap as a dogleg (e.g. about 120 degrees: Hypertherm, *Thick
//!   metal cutting techniques*, white paper 807850 r2, p. 3). An in-line lead
//!   at a corner of the kerf path (the arc the offset puts round a drawn
//!   outside corner) runs along the next edge's extension past the corner; an
//!   in-line lead-out there runs on along the previous edge's extension, and
//!   the corner's arc is not cut: the two straight kerfs cross beyond it (see
//!   `corner`).
use super::{Lead, add};
use crate::nesting::check::{Edge, edge_distance, on_arc, point_arc, point_segment};
use crate::pocket::Stroke;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

type P2 = [f64; 2];

/// Exclusive upper bound for a `Lead.line` lead-out angle in degrees.
///
/// 180 degrees would run straight back along the cut, opposite the 0-degree
/// in-line overrun, and is not offered. Angles above 90 and below this limit
/// turn back into the scrap as a dogleg (e.g. about 120 degrees: Hypertherm,
/// *Thick metal cutting techniques*, white paper 807850 r2, p. 3).
pub(crate) const LEAD_OUT_LINE_ANGLE_LIMIT_DEG: f64 = 180.;

/// cos and sin of `deg` degrees, exact at 0 and 90.
fn turn(deg: f64) -> (f64, f64) {
    if deg == 90. {
        (0., 1.)
    } else if deg == 0. {
        (1., 0.)
    } else {
        let a = deg.to_radians();
        (a.cos(), a.sin())
    }
}

/// A lead-in: from the pierce point (`pierce`, before any controller offset)
/// along `dir` to `a`, then the arc about `center` onto the cut (when the
/// lead has one).
#[derive(Clone, Copy, Debug)]
pub(crate) struct In {
    pub pierce: P2,
    pub a: P2,
    pub center: P2,
    /// The straight part's direction of travel (towards the cut).
    pub dir: P2,
}

/// A lead-out: the arc from the cut about `center` to `b` (when the lead has
/// one), then straight along `dir` to `q`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Out {
    pub b: P2,
    pub center: P2,
    pub q: P2,
    /// The straight part's direction of travel (away from the cut).
    pub dir: P2,
}

impl Lead {
    /// The lead camlib had before shapes: square straight part, quarter arc.
    pub(crate) fn plain(&self) -> bool {
        self.sweep_deg.is_none() && self.angle_deg.is_none()
    }

    /// A straight lead alone, in line with the edge (`Lead.line(l, 0)`).
    pub(crate) fn in_line(&self) -> bool {
        self.angle_deg == Some(0.)
    }

    /// A straight dogleg lead-out turning past the scrap normal
    /// (`angle_deg` above 90 and below `LEAD_OUT_LINE_ANGLE_LIMIT_DEG`).
    pub(crate) fn is_dogleg(&self) -> bool {
        self.angle_deg
            .is_some_and(|a| a > 90. && a < LEAD_OUT_LINE_ANGLE_LIMIT_DEG)
    }

    /// The arc's sweep in radians (unsigned), when the lead has an arc.
    pub(crate) fn sweep_rad(&self) -> f64 {
        match self.sweep_deg {
            None | Some(90.) => FRAC_PI_2,
            Some(deg) => deg.to_radians(),
        }
    }

    fn sweep_turn(&self) -> (f64, f64) {
        turn(self.sweep_deg.unwrap_or(90.))
    }

    /// What the shape needs, refused by name: `which` is "lead_in" or
    /// "lead_out".
    pub(crate) fn validate(&self, which: &str) -> Result<(), String> {
        if !(self.length_mm.is_finite()
            && self.radius_mm.is_finite()
            && self.length_mm >= 0.
            && self.radius_mm >= 0.)
        {
            return Err("lead lengths and radii must not be negative".into());
        }
        if let Some(angle) = self.angle_deg {
            if which == "lead_out" {
                if !(angle.is_finite() && (0. ..LEAD_OUT_LINE_ANGLE_LIMIT_DEG).contains(&angle)) {
                    return Err(format!(
                        "{which} Lead.line angle_deg {angle} must be 0 (in line with the edge) to below {LEAD_OUT_LINE_ANGLE_LIMIT_DEG} (90 square to it; above 90 turns back into the scrap as a dogleg)"
                    ));
                }
            } else if !(angle.is_finite() && (0. ..=90.).contains(&angle)) {
                return Err(format!(
                    "{which} Lead.line angle_deg {angle} must be 0 (in line with the edge) to 90 (square to it)"
                ));
            }
            if self.radius_mm != 0. || self.sweep_deg.is_some() {
                return Err(format!(
                    "{which}: a Lead.line is straight (angle_deg): it has no radius_mm or sweep_deg; use Lead.line_arc for a straight part and an arc"
                ));
            }
            if self.length_mm <= 0. {
                return Err(format!("{which} Lead.line needs a positive length_mm"));
            }
        }
        if let Some(sweep) = self.sweep_deg
            && !(sweep.is_finite() && sweep > 0. && sweep <= 180. && self.radius_mm > 0.)
        {
            return Err(format!(
                "{which}: an arc lead's sweep_deg {sweep} must be more than 0 and at most 180 (a half turn: beyond it the arc turns back towards the cut), with a positive radius_mm"
            ));
        }
        Ok(())
    }

    /// The farthest any point of the lead lies from where it meets the cut.
    pub(crate) fn reach_mm(&self) -> f64 {
        if self.plain() {
            // The pierce, r along the tangent and r + l along the normal.
            return self.radius_mm.hypot(self.radius_mm + self.length_mm);
        }
        // The farthest point of an arc of at most half a turn is its far
        // end (the chord grows with the sweep up to a half turn); of a
        // straight part, one of its ends.
        let (c, s) = self.sweep_turn();
        let (r, l) = (self.radius_mm, self.length_mm);
        match self.angle_deg {
            Some(_) => l,
            None => {
                let a = [-r * s, r * (1. - c)];
                let far = [a[0] - l * c, a[1] + l * s];
                far[0].hypot(far[1]).max(a[0].hypot(a[1]))
            }
        }
    }

    /// How far the lead reaches back along the cut and out from it, from
    /// where it meets the cut: the largest |t| and the largest n of its
    /// points, the tangent t along the cut and n into the scrap (a lead-in;
    /// a lead-out is its mirror image).
    pub(crate) fn extent(&self) -> [f64; 2] {
        let (r, l) = (self.radius_mm, self.length_mm);
        if let Some(angle) = self.angle_deg {
            let (c, s) = turn(angle);
            return [l * c.abs(), l * s];
        }
        let (c, s) = self.sweep_turn();
        let sweep = self.sweep_rad();
        // The arc from the cut: t = -r sin(u), n = r (1 - cos(u)), u to
        // the sweep; |t| is largest at a quarter turn, n at the end.
        let t_arc = if sweep >= FRAC_PI_2 { r } else { r * s };
        let a = [-r * s, r * (1. - c)];
        let far = [a[0] - l * c, a[1] + l * s];
        [t_arc.max(far[0].abs()), a[1].max(far[1])]
    }

    /// The pierce point, in the frame (t, n) of the place it meets the cut.
    pub(crate) fn pierce_tn(&self) -> [f64; 2] {
        let (r, l) = (self.radius_mm, self.length_mm);
        if let Some(angle) = self.angle_deg {
            let (c, s) = turn(angle);
            return [-l * c, l * s];
        }
        let (c, s) = self.sweep_turn();
        [-r * s - l * c, r * (1. - c) + l * s]
    }
}

/// The lead-in meeting the cut at `start`, the cut running along `t`, `n`
/// the scrap side.
pub(crate) fn lead_in(start: P2, t: P2, n: P2, l: &Lead) -> In {
    if let Some(angle) = l.angle_deg {
        let (c, s) = turn(angle);
        let dir = [t[0] * c - n[0] * s, t[1] * c - n[1] * s];
        return In {
            pierce: add(start, dir, -l.length_mm),
            a: start,
            center: start,
            dir,
        };
    }
    let r = l.radius_mm;
    let (c, s) = l.sweep_turn();
    let center = add(start, n, r);
    // Back along the arc by its sweep: a quarter turn puts the arc's start
    // r back along the tangent (written so, it is the same arithmetic as
    // the plain lead's).
    let a = if c == 0. {
        add(center, t, -r * s)
    } else {
        add(add(center, n, -r * c), t, -r * s)
    };
    let dir = if c == 0. {
        [-n[0] * s, -n[1] * s]
    } else {
        [t[0] * c - n[0] * s, t[1] * c - n[1] * s]
    };
    In {
        pierce: add(a, dir, -l.length_mm),
        a,
        center,
        dir,
    }
}

/// The lead-out leaving the cut at `end`, the cut running along `t`, `n` the
/// scrap side.
pub(crate) fn lead_out(end: P2, t: P2, n: P2, l: &Lead) -> Out {
    if let Some(angle) = l.angle_deg {
        let (c, s) = turn(angle);
        let dir = [t[0] * c + n[0] * s, t[1] * c + n[1] * s];
        return Out {
            b: end,
            center: end,
            q: add(end, dir, l.length_mm),
            dir,
        };
    }
    let r = l.radius_mm;
    let (c, s) = l.sweep_turn();
    let center = add(end, n, r);
    let b = if c == 0. {
        add(center, t, r * s)
    } else {
        add(add(center, n, -r * c), t, r * s)
    };
    let dir = if c == 0. {
        [n[0] * s, n[1] * s]
    } else {
        [t[0] * c + n[0] * s, t[1] * c + n[1] * s]
    };
    Out {
        b,
        center,
        q: add(b, dir, l.length_mm),
        dir,
    }
}

/// The same loop's lead-in, as its lead-out is measured against it (#486,
/// #524).
pub(crate) struct OwnLeadIn {
    /// The pierce point, where the loop is pierced (not an edge start or a
    /// chain link, which fire nothing there).
    pub pierce: Option<P2>,
    /// The straight part: from its far end to where the arc begins.
    pub line: Option<(P2, P2)>,
    /// The arc onto the loop: from, to, centre, counter-clockwise.
    pub arc: Option<(P2, P2, P2, bool)>,
}

impl OwnLeadIn {
    /// Its straight part and its arc, as edges.
    fn edges(&self) -> Vec<Edge> {
        let mut edges = vec![];
        if let Some((a, b)) = self.line
            && (b[0] - a[0]).hypot(b[1] - a[1]) > 0.
        {
            edges.push(Edge::Line(a, b));
        }
        if let Some((a, b, c, ccw)) = self.arc {
            let r = (a[0] - c[0]).hypot(a[1] - c[1]);
            if r > 0. {
                edges.push(Edge::Arc { a, b, c, r, ccw });
            }
        }
        edges
    }
}

/// A piece of a lead-out as the torch runs it: its arc off the loop (when
/// it has one), then its straight part.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Piece {
    /// From `a` along the unit vector `d`, `length` long.
    Line { a: P2, d: P2, length: f64 },
    /// About `c` at radius `r`, from the angle `from` (radians), turning
    /// counter-clockwise when `ccw`, through `sweep` radians (at most a half
    /// turn).
    Arc {
        c: P2,
        r: f64,
        from: f64,
        ccw: bool,
        sweep: f64,
    },
}

fn sub2(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot2(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross2(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

impl Piece {
    fn length(&self) -> f64 {
        match *self {
            Piece::Line { length, .. } => length,
            Piece::Arc { r, sweep, .. } => r * sweep,
        }
    }

    fn angle(&self, s: f64) -> f64 {
        match *self {
            Piece::Arc { r, from, ccw, .. } => from + if ccw { s / r } else { -s / r },
            Piece::Line { .. } => 0.,
        }
    }

    /// The point `s` along it.
    fn at(&self, s: f64) -> P2 {
        match *self {
            Piece::Line { a, d, .. } => add(a, d, s),
            Piece::Arc { c, r, .. } => {
                let u = self.angle(s);
                [c[0] + r * u.cos(), c[1] + r * u.sin()]
            }
        }
    }

    /// The direction of travel `s` along it.
    fn tangent(&self, s: f64) -> P2 {
        match *self {
            Piece::Line { d, .. } => d,
            Piece::Arc { ccw, .. } => {
                let (k, u) = (if ccw { 1. } else { -1. }, self.angle(s));
                [-k * u.sin(), k * u.cos()]
            }
        }
    }

    /// How far along it the point `p` of its line or circle lies (negative
    /// before its start).
    fn param(&self, p: P2) -> f64 {
        match *self {
            Piece::Line { a, d, .. } => dot2(sub2(p, a), d),
            Piece::Arc {
                c,
                r,
                from,
                ccw,
                sweep,
            } => {
                let t = (p[1] - c[1]).atan2(p[0] - c[0]);
                let mut u = (if ccw { t - from } else { from - t }).rem_euclid(TAU);
                // Nearer its start than its end the long way round: before it.
                if u > PI + sweep / 2. {
                    u -= TAU;
                }
                r * u
            }
        }
    }

    /// The part from `s0` to `s1`, as an edge.
    fn edge(&self, s0: f64, s1: f64) -> Edge {
        let (a, b) = (self.at(s0), self.at(s1));
        match *self {
            Piece::Line { .. } => Edge::Line(a, b),
            Piece::Arc { c, r, ccw, .. } => Edge::Arc { a, b, c, r, ccw },
        }
    }
}

/// The parameters `s` (along the line `e + s d`, `d` a unit vector) where
/// the line is inside the open disc about `c` of radius `r`.
fn in_disc(e: P2, d: P2, c: P2, r: f64) -> Option<(f64, f64)> {
    let w = [e[0] - c[0], e[1] - c[1]];
    let b = w[0] * d[0] + w[1] * d[1];
    let disc = b * b - (w[0] * w[0] + w[1] * w[1] - r * r);
    (r > 0. && disc > 0.).then(|| (-b - disc.sqrt(), -b + disc.sqrt()))
}

/// A whole line (through a point, along a unit vector) or a circle.
enum Shape {
    Line(P2, P2),
    Circle(P2, f64),
}

/// Where `piece` crosses `shape` (touching is not crossing), as distances
/// along the piece, within it.
fn meets(piece: &Piece, shape: &Shape) -> Vec<f64> {
    let points: Vec<P2> = match (*piece, shape) {
        (Piece::Line { a, d, .. }, Shape::Line(p, e)) => {
            let den = cross2(d, *e);
            if den.abs() <= 1e-12 {
                vec![]
            } else {
                vec![add(a, d, cross2(sub2(*p, a), *e) / den)]
            }
        }
        (Piece::Line { a, d, .. }, Shape::Circle(c, r)) => in_disc(a, d, *c, *r)
            .filter(|(s0, s1)| s1 - s0 > 1e-6 * r)
            .map_or(vec![], |(s0, s1)| vec![add(a, d, s0), add(a, d, s1)]),
        (Piece::Arc { c, r, .. }, Shape::Line(p, e)) => in_disc(*p, *e, c, r)
            .filter(|(s0, s1)| s1 - s0 > 1e-6 * r)
            .map_or(vec![], |(s0, s1)| vec![add(*p, *e, s0), add(*p, *e, s1)]),
        (Piece::Arc { c, r, .. }, Shape::Circle(c2, r2)) => {
            let v = sub2(*c2, c);
            let d = v[0].hypot(v[1]);
            if d <= 1e-12 || d >= r + r2 || d <= (r - r2).abs() {
                vec![]
            } else {
                let u = [v[0] / d, v[1] / d];
                let along = (d * d + r * r - r2 * r2) / (2. * d);
                let h = (r * r - along * along).max(0.).sqrt();
                if h <= 1e-6 * r {
                    vec![]
                } else {
                    let m = add(c, u, along);
                    vec![add(m, [-u[1], u[0]], h), add(m, [-u[1], u[0]], -h)]
                }
            }
        }
    };
    let length = piece.length();
    points
        .into_iter()
        .map(|p| piece.param(p))
        .filter(|s| (0. ..=length).contains(s))
        .collect()
}

/// The distance from `p` to an edge, exact.
fn to_edge(p: P2, e: &Edge) -> f64 {
    match *e {
        Edge::Line(a, b) => point_segment(p, a, b),
        Edge::Arc { a, b, c, r, ccw } => point_arc(p, a, b, c, r, ccw),
    }
}

/// What bounds the band within `half` of an edge (a superset: every place a
/// line or arc enters or leaves the band is where it meets one of these).
fn band(e: &Edge, half: f64) -> Vec<Shape> {
    match *e {
        Edge::Line(a, b) => {
            let ab = sub2(b, a);
            let span = ab[0].hypot(ab[1]);
            let u = [ab[0] / span, ab[1] / span];
            let n = [-u[1], u[0]];
            vec![
                Shape::Line(add(a, n, half), u),
                Shape::Line(add(a, n, -half), u),
                Shape::Circle(a, half),
                Shape::Circle(b, half),
            ]
        }
        Edge::Arc { a, b, c, r, .. } => {
            let mut shapes = vec![
                Shape::Circle(c, r + half),
                Shape::Circle(a, half),
                Shape::Circle(b, half),
            ];
            if r > half {
                shapes.push(Shape::Circle(c, r - half));
            }
            shapes
        }
    }
}

/// How a lead-out fails to end in uncut plate (#486, #524).
#[derive(Debug, PartialEq)]
pub(crate) enum LeadOutFault {
    /// Inside the lead-in's kerf from `from` to `to` (`inside_mm` along
    /// it) without crossing its centre line once: it runs along the open
    /// kerf (`crossings` 0) or weaves across it (2 or more).
    Along {
        from: P2,
        to: P2,
        inside_mm: f64,
        crossings: usize,
    },
    /// Its straight part crosses the lead-in's straight part at
    /// `angle_deg`, but stays inside its kerf longer than that crossing
    /// takes (`kerf / sin`).
    Long {
        at: P2,
        inside_mm: f64,
        allowed_mm: f64,
        angle_deg: f64,
    },
    /// Its last kerf width lies inside the lead-in's kerf (`what`:
    /// "lead-in") or the pierce crater ("pierce point").
    End {
        what: &'static str,
        distance_mm: f64,
        needed_mm: f64,
    },
}

/// Whether a lead-out of any shape (`pieces`: its arc, then its straight
/// part), leaving the loop at `end` (`normal` the scrap side there), ends
/// in uncut plate or runs back over the same loop's lead-in (#486 for the
/// dogleg, #524 for every shape).
///
/// Hypertherm, *Thick metal cutting techniques*, white paper 807850 r2:
/// p. 3, "Just as the arc breaks through to kerf, change the cut direction
/// by approximately 120 degrees into the skeleton ... the molten metal flow
/// from cutting into the skeleton melts the tab"; p. 4, the turn "toward
/// the skeleton ... allows the arc to transfer to the skeleton material";
/// p. 6, the segment after the turn is cut fast "to minimize the time it
/// takes for the arc to reattach to the opposite side of the kerf": a
/// lead-out may cross the lead-in's kerf, and must end on plate. So:
///
/// - From where its kerf has left the loop's (its centre line a kerf from
///   the loop's tangent at `end`: `kerf / sin(angle)` along a straight
///   lead-out), each stretch of its centre line inside the lead-in's kerf
///   (within half a kerf of the lead-in's centre line) must cross that
///   centre line exactly once, and where its straight part crosses the
///   lead-in's straight part be no longer than the crossing takes at that
///   angle, `kerf / sin(theta)`. Running along the kerf, or in and out of
///   it, is refused.
/// - Its last kerf width (from where it has left the loop's kerf) must lie
///   outside the lead-in's kerf, and its last kerf width (of a lead-out
///   that never leaves the loop's kerf: the whole of it) outside the pierce
///   crater (`crater`: half a kerf and the pierce clearance from the pierce
///   point).
///
/// Distances are exact on the lines and arcs (the band edges are solved in
/// closed form and each stretch between them decided by the exact distance
/// of its middle); `tolerance` is the operation's.
pub(crate) fn lead_out_fault(
    end: P2,
    normal: P2,
    pieces: &[Piece],
    kerf: f64,
    crater: f64,
    lead_in: &OwnLeadIn,
    tolerance: f64,
) -> Option<LeadOutFault> {
    let r = kerf / 2.;
    let length: f64 = pieces.iter().map(Piece::length).sum();
    if length <= tolerance {
        return None;
    }
    let starts: Vec<f64> = pieces
        .iter()
        .scan(0., |s, p| {
            let here = *s;
            *s += p.length();
            Some(here)
        })
        .collect();
    let at = |s: f64| {
        let k = starts.iter().rposition(|&s0| s0 <= s).unwrap_or(0);
        pieces[k].at(s - starts[k])
    };
    // Where its centre line is first a kerf from the loop's tangent.
    let off = |p: P2| dot2(sub2(p, end), normal);
    let level = Shape::Line(add(end, normal, kerf), [normal[1], -normal[0]]);
    let mut skip = f64::INFINITY;
    for (piece, &s0) in pieces.iter().zip(&starts) {
        if off(piece.at(0.)) >= kerf {
            skip = s0;
            break;
        }
        if let Some(s) = meets(piece, &level).into_iter().reduce(f64::min) {
            skip = s0 + s;
            break;
        }
    }
    let edges = lead_in.edges();
    if skip < length {
        // Where its centre line is inside the lead-in's kerf, piece by
        // piece, and where it crosses the lead-in's centre line (and
        // whether both are straight there, with the lead-out's and the
        // lead-in's directions).
        let mut inside: Vec<(f64, f64)> = vec![];
        let mut crossings: Vec<(f64, Option<(P2, P2)>)> = vec![];
        for (piece, &s0) in pieces.iter().zip(&starts) {
            let mut cuts: Vec<f64> = vec![0., piece.length()];
            for e in &edges {
                for shape in band(e, r) {
                    cuts.extend(meets(piece, &shape));
                }
            }
            cuts.sort_by(f64::total_cmp);
            for w in cuts.windows(2) {
                let mid = piece.at((w[0] + w[1]) / 2.);
                if w[1] > w[0] && edges.iter().any(|e| to_edge(mid, e) < r) {
                    inside.push((s0 + w[0], s0 + w[1]));
                }
            }
            for e in &edges {
                match *e {
                    Edge::Line(a, b) => {
                        let ab = sub2(b, a);
                        let span = ab[0].hypot(ab[1]);
                        let u = [ab[0] / span, ab[1] / span];
                        for s in meets(piece, &Shape::Line(a, u)) {
                            let along = dot2(sub2(piece.at(s), a), u);
                            if (0. ..=span).contains(&along) {
                                let straight = matches!(piece, Piece::Line { .. });
                                crossings.push((s0 + s, straight.then_some((piece.tangent(s), u))));
                            }
                        }
                    }
                    Edge::Arc {
                        a,
                        b,
                        c,
                        r: radius,
                        ccw,
                    } => {
                        for s in meets(piece, &Shape::Circle(c, radius)) {
                            if on_arc(a, b, ccw, piece.at(s)) {
                                crossings.push((s0 + s, None));
                            }
                        }
                    }
                }
            }
        }
        // The stretches inside, merged, beyond the loop's kerf.
        inside.retain(|i| i.1 > skip && i.0 < length);
        inside.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut merged: Vec<(f64, f64)> = vec![];
        for (s0, s1) in inside {
            let (s0, s1) = (s0.max(skip), s1.min(length));
            match merged.last_mut() {
                Some(last) if s0 <= last.1 => last.1 = last.1.max(s1),
                _ => merged.push((s0, s1)),
            }
        }
        for &(s0, s1) in merged.iter().filter(|(s0, s1)| s1 - s0 > tolerance) {
            // One crossing (the end of the straight part and the start of
            // the arc are the same place).
            let mut here: Vec<&(f64, Option<(P2, P2)>)> = crossings
                .iter()
                .filter(|c| c.0 >= s0 - tolerance && c.0 <= s1 + tolerance)
                .collect();
            here.sort_by(|x, y| x.0.total_cmp(&y.0));
            here.dedup_by(|x, y| (x.0 - y.0).abs() <= tolerance);
            let [(s, straight)] = here.as_slice() else {
                return Some(LeadOutFault::Along {
                    from: at(s0),
                    to: at(s1),
                    inside_mm: s1 - s0,
                    crossings: here.len(),
                });
            };
            if let Some((d, u)) = straight {
                let sine = cross2(*d, *u).abs();
                if s1 - s0 > kerf / sine + tolerance {
                    return Some(LeadOutFault::Long {
                        at: at(*s),
                        inside_mm: s1 - s0,
                        allowed_mm: kerf / sine,
                        angle_deg: sine.asin().to_degrees(),
                    });
                }
            }
        }
    }
    // The last kerf width: on uncut plate.
    let from = if skip < length {
        (length - kerf).max(skip)
    } else {
        (length - kerf).max(0.)
    };
    let last: Vec<Edge> = pieces
        .iter()
        .zip(&starts)
        .filter_map(|(piece, &s0)| {
            let (a, b) = ((from - s0).max(0.), piece.length());
            (b > a).then(|| piece.edge(a, b))
        })
        .collect();
    if skip < length {
        let to_lead_in = last
            .iter()
            .flat_map(|x| edges.iter().map(move |e| edge_distance(x, e)))
            .fold(f64::INFINITY, f64::min);
        if to_lead_in < r - tolerance {
            return Some(LeadOutFault::End {
                what: "lead-in",
                distance_mm: to_lead_in,
                needed_mm: r,
            });
        }
    }
    if let Some(pierce) = lead_in.pierce {
        let distance = last
            .iter()
            .map(|x| to_edge(pierce, x))
            .fold(f64::INFINITY, f64::min);
        if distance < crater - tolerance {
            return Some(LeadOutFault::End {
                what: "pierce point",
                distance_mm: distance,
                needed_mm: crater,
            });
        }
    }
    None
}

/// An arc of the kerf path round a drawn outside corner: its radius is the
/// path's offset from the drawn edge.
pub(crate) fn is_round(s: &Stroke, offset: f64, tolerance: f64) -> bool {
    s.arc
        .is_some_and(|(c, _)| ((s.a[0] - c[0]).hypot(s.a[1] - c[1]) - offset).abs() <= tolerance)
}

/// Whether the loop ends with the arc round a drawn outside corner between
/// two straight edges (the loop's last stroke and its first).
pub(crate) fn ends_at_corner(strokes: &[Stroke], offset: f64, tolerance: f64) -> bool {
    let n = strokes.len();
    n >= 3
        && is_round(&strokes[n - 1], offset, tolerance)
        && strokes[n - 1]
            .arc
            .is_some_and(|(_, w)| w.abs() < std::f64::consts::PI - 1e-9)
        && strokes[n - 2].arc.is_none()
        && strokes[0].arc.is_none()
}

/// An in-line lead-in at a corner: the loop restarted where the corner's
/// arc ends, that arc whole at its end, so the lead comes in along the next
/// edge's extension past the corner. None where the loop does not start on
/// such an arc (or at its end) between two straight edges.
pub(crate) fn corner(strokes: &[Stroke], offset: f64, tolerance: f64) -> Option<Vec<Stroke>> {
    let r = corner_start(strokes, offset, tolerance)?;
    ends_at_corner(&r, offset, tolerance).then_some(r)
}

fn corner_start(strokes: &[Stroke], offset: f64, tolerance: f64) -> Option<Vec<Stroke>> {
    let n = strokes.len();
    if n < 3 {
        return None;
    }
    let round = |s: &Stroke| is_round(s, offset, tolerance);
    let same = |a: &Stroke, b: &Stroke| match (a.arc, b.arc) {
        (Some((c, w)), Some((d, v))) => {
            (c[0] - d[0]).hypot(c[1] - d[1]) <= tolerance && w.signum() == v.signum()
        }
        _ => false,
    };
    let (first, last) = (&strokes[0], &strokes[n - 1]);
    if round(first) {
        // On the arc (at its start or inside it): the arc's piece before
        // the start, if any, is the loop's last stroke; join the two.
        let mut r: Vec<Stroke> = strokes[1..].to_vec();
        if same(first, last) && round(last) {
            let before = r.pop().unwrap();
            let (c, w) = before.arc.unwrap();
            r.push(Stroke {
                a: before.a,
                b: first.b,
                arc: Some((c, w + first.arc.unwrap().1)),
            });
        } else {
            r.push(*first);
        }
        return Some(r);
    }
    round(last).then(|| strokes.to_vec())
}

/// Where the two edges' kerf lines meet at a corner whose arc runs from `a`
/// (tangent `ta`) to `b` (tangent `tb`), and how far that is from `b` and
/// from `a`. None when the edges are near parallel there.
pub(crate) fn crossing(a: P2, ta: P2, b: P2, tb: P2) -> Option<(P2, f64, f64)> {
    let d = super::cross(ta, tb);
    if d.abs() <= 1e-9 {
        return None;
    }
    let w = [b[0] - a[0], b[1] - a[1]];
    // a + u ta = b - v tb, so u ta + v tb = b - a.
    let u = super::cross(w, tb) / d;
    let v = super::cross(ta, w) / d;
    let x = add(a, ta, u);
    (u > 0. && v > 0.).then_some((x, v, u))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lead(length_mm: f64, radius_mm: f64) -> Lead {
        Lead {
            length_mm,
            radius_mm,
            sweep_deg: None,
            angle_deg: None,
        }
    }

    #[test]
    fn the_plain_lead_is_the_quarter_line_arc() {
        // From (0, 0) along +x, scrap on +y: the arc's start r back and r
        // out, the pierce l further out, square to the edge.
        let l = lead(2., 3.);
        let i = lead_in([0., 0.], [1., 0.], [0., 1.], &l);
        assert_eq!(i.center, [0., 3.]);
        assert_eq!(i.a, [-3., 3.]);
        assert_eq!(i.pierce, [-3., 5.]);
        let o = lead_out([0., 0.], [1., 0.], [0., 1.], &l);
        assert_eq!((o.b, o.q), ([3., 3.], [3., 5.]));
        // An explicit quarter turn is the same lead.
        let q = Lead {
            sweep_deg: Some(90.),
            ..l
        };
        let j = lead_in([0., 0.], [1., 0.], [0., 1.], &q);
        assert_eq!((j.a, j.pierce), (i.a, i.pierce));
        assert_eq!(l.extent(), [3., 5.]);
        assert_eq!(l.pierce_tn(), [-3., 5.]);
    }

    #[test]
    fn shapes_lie_where_their_parameters_say() {
        let (t, n) = ([1., 0.], [0., 1.]);
        // A line at 30 degrees: its pierce 5 back along the edge's tangent
        // at that angle.
        let line = Lead {
            length_mm: 5.,
            radius_mm: 0.,
            sweep_deg: None,
            angle_deg: Some(30.),
        };
        let i = lead_in([0., 0.], t, n, &line);
        let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
        assert!((i.pierce[0] + 5. * c).abs() < 1e-12 && (i.pierce[1] - 5. * s).abs() < 1e-12);
        let o = lead_out([0., 0.], t, n, &line);
        assert!((o.q[0] - 5. * c).abs() < 1e-12 && (o.q[1] - 5. * s).abs() < 1e-12);
        // In line: straight back along the edge.
        let inline = Lead {
            angle_deg: Some(0.),
            ..line
        };
        assert_eq!(lead_in([0., 0.], t, n, &inline).pierce, [-5., 0.]);
        assert_eq!(lead_out([0., 0.], t, n, &inline).q, [5., 0.]);
        assert_eq!(inline.reach_mm(), 5.);
        assert_eq!(inline.extent(), [5., 0.]);
        let square = Lead {
            angle_deg: Some(90.),
            ..line
        };
        assert_eq!(square.extent(), [0., 5.]);
        // Dogleg lead-out at 120 degrees: past the scrap normal, back against
        // the cut tangent, with positive tangent reach in extent().
        let dogleg = Lead {
            angle_deg: Some(120.),
            ..line
        };
        let o = lead_out([0., 0.], t, n, &dogleg);
        let (c120, s120) = (120f64.to_radians().cos(), 120f64.to_radians().sin());
        assert!((o.q[0] - 5. * c120).abs() < 1e-12 && (o.q[1] - 5. * s120).abs() < 1e-12);
        assert!(o.q[0] < 0. && o.q[1] > 0.);
        assert_eq!(dogleg.reach_mm(), 5.);
        assert!(
            (dogleg.extent()[0] - 5. * c120.abs()).abs() < 1e-12
                && (dogleg.extent()[1] - 5. * s120).abs() < 1e-12
        );
        // A half-turn arc of radius 2 with a straight part of 1 tangent to
        // it: the arc starts 4 out, square above the start, and the line
        // runs on from there along the edge's direction.
        let half = Lead {
            length_mm: 1.,
            radius_mm: 2.,
            sweep_deg: Some(180.),
            angle_deg: None,
        };
        let i = lead_in([0., 0.], t, n, &half);
        assert!((i.a[0]).abs() < 1e-12 && (i.a[1] - 4.).abs() < 1e-12);
        assert!((i.pierce[0] - 1.).abs() < 1e-12 && (i.pierce[1] - 4.).abs() < 1e-12);
        assert!((half.extent()[0] - 2.).abs() < 1e-12 && (half.extent()[1] - 4.).abs() < 1e-12);
        assert!((half.reach_mm() - 17f64.sqrt()).abs() < 1e-12);
        // An arc of 45 degrees without a straight part.
        let arc = Lead {
            length_mm: 0.,
            radius_mm: 4.,
            sweep_deg: Some(45.),
            angle_deg: None,
        };
        let i = lead_in([0., 0.], t, n, &arc);
        let r = 4.;
        let h = std::f64::consts::FRAC_PI_4;
        assert!((i.pierce[0] + r * h.sin()).abs() < 1e-12);
        assert!((i.pierce[1] - r * (1. - h.cos())).abs() < 1e-12);
        assert!((i.a[0] - i.pierce[0]).abs() < 1e-15);
    }

    #[test]
    fn shapes_refuse_what_they_cannot_be() {
        let ok = |l: Lead| l.validate("lead_in");
        let line = |angle: f64| Lead {
            length_mm: 3.,
            radius_mm: 0.,
            sweep_deg: None,
            angle_deg: Some(angle),
        };
        assert!(ok(line(0.)).is_ok() && ok(line(90.)).is_ok());
        assert!(ok(line(91.)).unwrap_err().contains("angle_deg"));
        assert!(ok(line(-1.)).unwrap_err().contains("angle_deg"));
        assert!(ok(line(f64::NAN)).unwrap_err().contains("angle_deg"));
        let ok_out = |l: Lead| l.validate("lead_out");
        assert!(
            ok_out(line(0.)).is_ok()
                && ok_out(line(90.)).is_ok()
                && ok_out(line(91.)).is_ok()
                && ok_out(line(120.)).is_ok()
        );
        for bad in [
            LEAD_OUT_LINE_ANGLE_LIMIT_DEG,
            181.,
            -1.,
            f64::NAN,
            f64::INFINITY,
        ] {
            assert!(
                ok_out(line(bad)).unwrap_err().contains("angle_deg"),
                "{bad}"
            );
        }
        assert!(
            ok(Lead {
                radius_mm: 1.,
                ..line(30.)
            })
            .unwrap_err()
            .contains("straight")
        );
        assert!(
            ok(Lead {
                length_mm: 0.,
                ..line(30.)
            })
            .unwrap_err()
            .contains("positive length_mm")
        );
        let arc = |sweep: f64, r: f64| Lead {
            length_mm: 0.,
            radius_mm: r,
            sweep_deg: Some(sweep),
            angle_deg: None,
        };
        assert!(ok(arc(180., 2.)).is_ok() && ok(arc(10., 2.)).is_ok());
        for bad in [arc(0., 2.), arc(181., 2.), arc(90., 0.), arc(f64::NAN, 2.)] {
            assert!(ok(bad).unwrap_err().contains("sweep_deg"), "{bad:?}");
        }
    }

    #[test]
    fn an_in_line_start_at_a_corner_moves_to_the_end_of_its_arc() {
        let h = FRAC_PI_2;
        // A 10 x 6 rectangle's kerf path half a millimetre out, started in
        // the middle of the arc round its corner (0, 0).
        let mid = [
            -0.5 * std::f64::consts::FRAC_1_SQRT_2,
            -0.5 * std::f64::consts::FRAC_1_SQRT_2,
        ];
        let path = vec![
            Stroke {
                a: mid,
                b: [0., -0.5],
                arc: Some(([0., 0.], h / 2.)),
            },
            Stroke::line([0., -0.5], [10., -0.5]),
            Stroke {
                a: [10., -0.5],
                b: [10.5, 0.],
                arc: Some(([10., 0.], h)),
            },
            Stroke::line([10.5, 0.], [10.5, 6.]),
            Stroke {
                a: [-0.5, 0.],
                b: mid,
                arc: Some(([0., 0.], h / 2.)),
            },
        ];
        let r = corner(&path, 0.5, 1e-9).unwrap();
        assert_eq!(r[0].a, [0., -0.5]);
        let last = r[r.len() - 1];
        assert_eq!((last.a, last.b), ([-0.5, 0.], [0., -0.5]));
        assert!((last.arc.unwrap().1 - h).abs() < 1e-15);
        // Already at the arc's end: as it is. On a straight edge: none.
        assert_eq!(corner(&r, 0.5, 1e-9).unwrap().len(), r.len());
        let edge = [path[1], path[2], path[3]];
        assert!(corner(&edge, 0.5, 1e-9).is_none());
        // Where the two edges' kerf lines cross: the kerf corner (-0.5, -0.5),
        // half a millimetre from either end of the arc.
        let (x, from_b, from_a) =
            crossing(last.a, last.tangent(false), last.b, last.tangent(true)).unwrap();
        assert!((x[0] + 0.5).abs() < 1e-12 && (x[1] + 0.5).abs() < 1e-12);
        assert!((from_a - 0.5).abs() < 1e-12 && (from_b - 0.5).abs() < 1e-12);
    }
}
