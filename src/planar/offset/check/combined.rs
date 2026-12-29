//! The check of a union, difference, intersection or exclusive or against its
//! two operands, by none of the kernel's code.
//!
//! The kernel cuts both outlines where they cross, keeps the slices its
//! operation wants by their midpoints, and joins them by their ends. A run of
//! slices that finds no way on is dropped without a word, and with it a part
//! or a hole of the result.
//!
//! **Claim.** For the operands `A` and `B` and the tolerance `t`, let `D(p)` be
//! the distance from `p` to the nearer of their outlines, and `T` the exact
//! result. Then the outline of `R` lies within `t` of theirs, and `R` and `T`
//! hold the same points wherever `D > 2 t`.
//!
//! **Proof.** The first is measured, for whole pieces of the outline of `R` and
//! not samples (`Edge::farthest`). So neither it nor the outline of `T`, which
//! is made of theirs, cuts any connected part of the set `D > t`, and one point
//! of such a part tells for all of it. Every part of the set `D > 2 t` is
//! bounded by lines at `2 t` from a piece of an operand's outline or round a
//! corner of one, and those are written down. Each is followed whole: along a
//! stretch with `D > t` one point is asked whether each of `A`, `B` and `R`
//! holds it. Of a stretch near another piece only what has `D < 5/4 t` is left
//! out, and only a stretch no longer than `t / 2` is told by its middle, so
//! none that reaches `D = 2 t` goes unasked. A round no longer than `t / 2` is
//! left out too: its end is the end of the line beside the next piece. And
//! where that line follows on from the one before, no more than `2/5 t` from
//! its end, both with `D > 5/4 t`, the point asked of that one tells for it.
//!
//! Where `R` is wrong at a point nearer than `2 t` it is right by the claim
//! unless that part of the set reaches farther out: it is off if the stretch
//! has a place with `D` about `3/2 t` or more, as every one that ends a round
//! left out has. What is thinner than that may be gone from the result.
use super::super::super::Boolean;
use super::*;

pub(in crate::planar) const MORE: &str = "it holds what it should not";
/// The least distance, in tolerances, of what may be left out unasked.
const LEAST: f64 = 1.25;
/// The distance, in tolerances, of the lines (this module's proof).
const LEVEL: f64 = 2.;
/// The distance, in tolerances, of a place the result has to be right at.
const SURE: f64 = 1.45;

impl Outline {
    /// Whether the region holds `p`, whose nearest piece is `i` at `distance`.
    fn holds(&self, p: Point, (i, distance): (usize, f64), guard: f64) -> bool {
        // On the left of that piece, unless it is nearest at an end of it.
        let edge = &self.edges[i];
        let t = edge.foot(p);
        if t > 0. && t < 1. {
            return cross(edge.way(t), sub(p, edge.at(t))) > 0.;
        }
        let (before, after) = if t == 0. {
            (self.before(i), i)
        } else {
            (i, self.next(i))
        };
        let (u, v) = (self.edges[before].way(1.), self.edges[after].way(0.));
        let turn = cross(u, v) / (norm(u) * norm(v));
        let back = dot(u, v) < 0. && turn.abs() < 1e-6;
        let alone = !back
            && self.all_near(&[p[0], p[1], p[0], p[1]], distance + guard, |k, s| {
                k == before || k == after || s.distance(p) > distance + guard
            });
        if alone {
            // Beside a corner it is on the outside of what turns there.
            let w = sub(p, self.edges[after].a);
            let left = [cross(u, w) > 0., cross(v, w) > 0.];
            if left[0] == left[1] {
                return left[0];
            }
            if turn.abs() > 1e-6 {
                return turn < 0.;
            }
        }
        self.winding(p) != 0
    }
}

impl Edge {
    /// Whether it is nowhere nearer than `least` to `other`: told as
    /// `segment_distance` tells it, by their ends, by where they cross and by
    /// where the way from one to the other is square to both, but without an
    /// angle, which most of its time went into. What the arithmetic leaves
    /// open counts as nearer.
    pub(super) fn clear_of(&self, other: &Edge, least: f64, guard: f64) -> bool {
        let ends = |e: &Edge, s: &Edge| s.distance(e.a).min(s.distance(e.b));
        if ends(self, other) < least || ends(other, self) < least {
            return false;
        }
        // Whether the arc may be that way from its centre.
        let on = |arc: &Arc, way: Point| {
            let slack = 1e-9 + guard / (arc.radius * arc.bulge.abs());
            (-slack..=1. + slack).contains(&arc.share(way))
        };
        match (&self.arc, &other.arc) {
            (None, None) => {
                let (u, v) = (sub(self.b, self.a), sub(other.b, other.a));
                let sides = |d: Point, from: Point, e: &Edge| {
                    cross(d, sub(e.a, from)) * cross(d, sub(e.b, from))
                };
                sides(u, self.a, other) > 0. || sides(v, other.a, self) > 0.
            }
            (None, Some(arc)) | (Some(arc), None) => {
                let line = if self.arc.is_none() { self } else { other };
                let d = sub(line.b, line.a);
                let length = norm(d);
                let (u, w) = (unit(d), sub(arc.centre, line.a));
                let (foot, off) = (dot(u, w), cross(u, w));
                let within = |t: f64| t >= -guard && t <= length + guard;
                let from_centre = |t: f64| sub(along(line.a, u, t), arc.centre);
                if off.abs() <= arc.radius + guard {
                    let half = (arc.radius * arc.radius - off * off).max(0.).sqrt();
                    let meets = |t: f64| within(t) && on(arc, from_centre(t));
                    if meets(foot - half) || meets(foot + half) {
                        return false;
                    }
                }
                (off.abs() - arc.radius).abs() >= least
                    || !within(foot)
                    || off.abs() > guard && !on(arc, from_centre(foot))
            }
            (Some(one), Some(two)) => {
                let w = sub(two.centre, one.centre);
                let between = norm(w);
                if between <= guard {
                    let share = [self.a, self.b]
                        .into_iter()
                        .any(|p| on(two, sub(p, two.centre)))
                        || [other.a, other.b]
                            .into_iter()
                            .any(|p| on(one, sub(p, one.centre)));
                    return !share || (one.radius - two.radius).abs() - between >= least;
                }
                let u = unit(w);
                let radii = one.radius * one.radius - two.radius * two.radius;
                let at = (between * between + radii) / (2. * between);
                if at.abs() <= one.radius + guard {
                    let half = (one.radius * one.radius - at * at).max(0.).sqrt();
                    let meets = |off: f64| {
                        let p = along([at * u[0], at * u[1]], [-u[1], u[0]], off);
                        on(one, p) && on(two, sub(p, w))
                    };
                    if meets(half) || meets(-half) {
                        return false;
                    }
                }
                let back = [-u[0], -u[1]];
                ![(1., u), (-1., back)].into_iter().any(|(m, from)| {
                    [(1., u), (-1., back)].into_iter().any(|(n, to)| {
                        (between + n * two.radius - m * one.radius).abs() < least
                            && on(one, from)
                            && on(two, to)
                    })
                })
            }
        }
    }

    /// The shares of it at which `other` comes and goes within `near` of it
    /// where they cross, as if both were straight there.
    fn crossed(&self, other: &Edge, near: f64, shares: &mut Vec<f64>) {
        let mut at = |p: Point, sine: f64| {
            if other.distance(p) > near {
                return;
            }
            let (t, rate) = match self.arc {
                None => {
                    let d = sub(self.b, self.a);
                    (dot(sub(p, self.a), d) / dot(d, d), norm(d))
                }
                Some(arc) => {
                    let t = arc.share(sub(p, arc.centre));
                    let half = (2. * t - 1.) * arc.bulge;
                    let rate = 4. * arc.bulge.abs() * arc.radius / (1. + half * half);
                    (t, rate)
                }
            };
            let by = near / (sine * rate);
            shares.extend([t - by, t + by]);
        };
        match (self.arc, other.arc) {
            (None, None) => {
                let (d, e) = (sub(self.b, self.a), sub(other.b, other.a));
                let across = cross(d, e);
                let t = cross(sub(other.a, self.a), e) / across;
                at(along(self.a, d, t), across.abs() / (norm(d) * norm(e)));
            }
            (None, Some(arc)) | (Some(arc), None) => {
                let line = if self.arc.is_none() { self } else { other };
                let u = unit(sub(line.b, line.a));
                let w = sub(arc.centre, line.a);
                let half = (arc.radius * arc.radius - cross(u, w).powi(2)).sqrt();
                for off in [-half, half] {
                    at(along(line.a, u, dot(u, w) + off), half / arc.radius);
                }
            }
            (Some(one), Some(two)) => {
                let w = sub(two.centre, one.centre);
                let between = norm(w);
                let u = unit(w);
                let radii = one.radius * one.radius - two.radius * two.radius;
                let on = (between * between + radii) / (2. * between);
                let half = (one.radius * one.radius - on * on).sqrt();
                let foot = along(one.centre, u, on);
                for off in [-half, half] {
                    let sine = between * half / (one.radius * two.radius);
                    at(along(foot, [-u[1], u[0]], off), sine);
                }
            }
        }
    }
}

/// Up to three outlines, asked together.
type Found = [(usize, f64); 3];
/// What is asked at a point of a line none of the outlines crosses: of the
/// lines, there, with what is nearest and the stretch it stands for.
type Ask<'c, 'a> = dyn FnMut(&mut Lines<'a>, Point, Found, &Edge) -> Result<(), Miss> + 'c;
/// How near is near along a line, in mm: what a crossing outline is cut out by,
/// the least that is told of, what is clear, and how short is told by its middle.
pub(super) struct Scale {
    pub cut: f64,
    pub least: f64,
    pub clear: f64,
    pub short: f64,
}
pub(super) struct Lines<'a> {
    of: [Option<&'a Outline>; 3],
    /// Of the arithmetic.
    guard: f64,
    /// Pieces that were near the last point asked: a guess at the next.
    near: [usize; 3],
}
impl<'a> Lines<'a> {
    pub fn new(of: [Option<&'a Outline>; 3], guard: f64) -> Self {
        Self {
            of,
            guard,
            near: [0; 3],
        }
    }
    /// The nearest piece of each and its distance.
    pub fn nearest(&mut self, p: Point) -> Found {
        std::array::from_fn(|k| {
            let Some(outline) = self.of[k] else {
                return (0, f64::INFINITY);
            };
            let found = outline.nearest(p, self.near[k]);
            self.near[k] = found.0;
            found
        })
    }
    pub fn least(found: &Found) -> f64 {
        found.iter().map(|f| f.1).fold(f64::INFINITY, f64::min)
    }
    /// Whether all of `q` is within `most` of one of the pieces found.
    fn within(&self, q: &Edge, found: &Found, most: f64) -> bool {
        (0..3).any(|k| {
            let (i, distance) = found[k];
            distance <= most && self.of[k].is_some_and(|o| q.farthest(&o.edges[i]) <= most)
        })
    }

    /// Whether none of them is nearer than `least` to `q`, but for the piece
    /// `own` of one, which it runs beside.
    fn clear(&self, q: &Edge, least: f64, own: Option<(usize, usize)>) -> bool {
        let extent = q.extent();
        self.of.iter().enumerate().all(|(k, outline)| {
            outline.is_none_or(|outline| {
                outline.all_near(&extent, least, |i, s| {
                    own == Some((k, i)) || q.clear_of(s, least, self.guard)
                })
            })
        })
    }

    /// Follow `line`, which runs beside the piece `own`: `ask` is asked at a
    /// point of each stretch of it none of them crosses.
    pub fn along(
        &mut self,
        line: &Edge,
        own: Option<(usize, usize)>,
        scale: &Scale,
        ask: &mut Ask<'_, 'a>,
    ) -> Result<(), Miss> {
        if self.clear(line, scale.clear, own) {
            let m = line.middle();
            let found = self.nearest(m);
            return ask(self, m, found, line);
        }
        // Cut where an outline crosses it, just wide enough: what is left in
        // between is near that one, and the rest is clear of it. Whatever they
        // are, each part is judged for itself.
        let mut shares = vec![0., 1.];
        for outline in self.of.into_iter().flatten() {
            outline.all_near(&line.extent(), scale.clear, |_, s| {
                line.crossed(s, scale.cut, &mut shares);
                true
            });
        }
        shares.retain(|t| (0. ..=1.).contains(t));
        shares.sort_unstable_by(f64::total_cmp);
        let least = scale.least - self.guard;
        let mut stack: Vec<_> = shares.windows(2).map(|w| (w[0], w[1])).collect();
        while let Some((from, to)) = stack.pop() {
            if from >= to {
                continue;
            }
            let q = line.part(from, to);
            let m = q.middle();
            let half = q.half(m);
            let found = self.nearest(m);
            let distance = Self::least(&found);
            let near = |k: usize| {
                let (i, distance) = found[k];
                distance < least && self.of[k].is_some_and(|o| q.farthest(&o.edges[i]) < least)
            };
            if distance < least - half || (0..3).any(near) {
                continue;
            }
            let short = half <= scale.short;
            if self.clear(&q, scale.clear, own) || short && distance >= least {
                ask(self, m, found, &q)?;
            } else if !short {
                let middle = (from + to) / 2.;
                stack.extend([(middle, to), (from, middle)]);
            }
        }
        Ok(())
    }
}

/// What is combined.
enum Operand {
    Region(Outline),
    Swept(Swept),
}
impl Operand {
    /// What its outline is made of.
    fn outline(&self) -> &Outline {
        match self {
            Self::Region(outline) => outline,
            Self::Swept(swept) => &swept.beside,
        }
    }
    fn holds(&self, p: Point, nearest: (usize, f64), guard: f64) -> bool {
        match self {
            Self::Region(outline) => outline.holds(p, nearest, guard),
            Self::Swept(swept) => swept.holds(p),
        }
    }
    /// The same, not by the nearest piece alone.
    fn surely(&self, p: Point) -> bool {
        match self {
            Self::Region(outline) => outline.winding(p) != 0,
            Self::Swept(swept) => swept.holds(p),
        }
    }
}

/// All within a radius of some lines: what disks sweep along them.
struct Swept {
    lines: Outline,
    /// Of the disk along each piece.
    radii: Vec<f64>,
    widest: f64,
    /// The lines and rounds at that radius from the pieces: its outline is made
    /// of parts of them.
    beside: Outline,
}
impl Swept {
    /// Of chains of points and their radii, a chain closed where it ends at
    /// its start. What of the lines beside them is more than `inside` within
    /// another piece's disk is left out: no outline is there. So is what does
    /// not `matter`: no outline of the result may be there.
    fn new(chains: &[(Vec<Point>, f64)], inside: f64, matters: &dyn Fn(&Edge) -> bool) -> Self {
        let (mut edges, mut radii, mut raw) = (vec![], vec![], vec![]);
        for (points, radius) in chains {
            let begin = edges.len();
            let run: Vec<_> = points
                .windows(2)
                .filter(|p| p[0] != p[1])
                .map(|p| Edge::line(p[0], p[1]))
                .collect();
            let round = |at: Point, way: Point| Edge::about(Arc::new(at, *radius, way, 1.));
            if run.is_empty() {
                // A disk that stays where it is.
                let at = points[0];
                edges.push(Edge::line(at, at));
                radii.push(*radius);
                raw.extend([[1., 0.], [-1., 0.]].map(|way| (begin, round(at, way))));
                continue;
            }
            let (count, start, end) = (run.len(), run[0], run[run.len() - 1]);
            let closed = count > 1 && start.a == end.b;
            let run = Outline::of(run, vec![0, count], !closed);
            for i in 0..count {
                for side in [1., -1.] {
                    let line = run.beside(i, *radius, side);
                    let corner = run.corner(i, *radius, side).map(Edge::about);
                    raw.extend(line.into_iter().chain(corner).map(|e| (begin + i, e)));
                }
            }
            if !closed {
                let way = unit(start.way(0.));
                raw.push((begin, round(start.a, [-way[0], -way[1]])));
                raw.push((begin + count - 1, round(end.b, unit(end.way(1.)))));
            }
            radii.resize(begin + count, *radius);
            edges.extend(run.edges);
        }
        let count = edges.len();
        let lines = Outline::of(edges, vec![0, count], true);
        let beside: Vec<_> = raw
            .into_iter()
            .filter(|(own, e)| {
                if !matters(e) {
                    return false;
                }
                let (k, _) = lines.nearest(e.middle(), *own);
                e.farthest(&lines.edges[k]) >= radii[k] - inside
            })
            .map(|(_, e)| e)
            .collect();
        let count = beside.len();
        Self {
            lines,
            widest: radii.iter().fold(0., |m, &r| f64::max(m, r)),
            radii,
            beside: Outline::of(beside, vec![0, count], true),
        }
    }
    fn holds(&self, p: Point) -> bool {
        !self
            .lines
            .all_near(&[p[0], p[1], p[0], p[1]], self.widest, |i, s| {
                s.distance(p) >= self.radii[i]
            })
    }
}

/// What the result has to be, and is.
struct Truth<'a> {
    of: &'a [Operand],
    wanted: &'a dyn Fn([bool; 3]) -> bool,
    result: &'a Outline,
    near: usize,
    tolerance: f64,
    guard: f64,
}
impl Truth<'_> {
    /// Whether some place of `line` is `SURE`.
    fn sure(&self, lines: &mut Lines, line: &Edge) -> bool {
        let least = SURE * self.tolerance;
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = line.part(from, to);
            let m = q.middle();
            let found = lines.nearest(m);
            if Lines::least(&found) >= least {
                return true;
            }
            let near = (0..3).any(|k| {
                lines.of[k].is_some_and(|outline| q.farthest(&outline.edges[found[k].0]) < least)
            });
            if near || q.half(m) <= self.tolerance / 64. {
                continue;
            }
            let middle = (from + to) / 2.;
            stack.extend([(middle, to), (from, middle)]);
        }
        false
    }

    /// Whether the result is right at `p`, which tells for the stretch `q` of a
    /// line. An error where it is not and has to be.
    fn right_at(
        &mut self,
        lines: &mut Lines,
        p: Point,
        found: Found,
        q: &Edge,
    ) -> Result<bool, Miss> {
        let held = !self.result.edges.is_empty() && {
            let nearest = self.result.nearest(p, self.near);
            self.near = nearest.0;
            self.result.holds(p, nearest, self.guard)
        };
        let by = |holds: &dyn Fn(usize, &Operand) -> bool| {
            let of = self.of;
            (self.wanted)(std::array::from_fn(|k| {
                of.get(k).is_some_and(|o| holds(k, o))
            }))
        };
        if held == by(&|k, o| o.holds(p, found[k], self.guard)) {
            return Ok(true);
        }
        // A fault is told by going round it and not by the nearest piece.
        let held = self.result.winding(p) != 0;
        if held == by(&|_, o| o.surely(p)) {
            return Ok(true);
        }
        if !self.sure(lines, q) {
            return Ok(false);
        }
        Err(Miss {
            what: if held { MORE } else { MISSING },
            at: p,
            distance: Lines::least(&found),
        })
    }
}

struct Combined<'a> {
    lines: Lines<'a>,
    truth: Truth<'a>,
}

impl Combined<'_> {
    /// One piece of the result's outline lies on the operands'.
    fn on_an_outline(&mut self, whole: &Edge) -> Result<(), Miss> {
        let (lines, tolerance) = (&mut self.lines, self.truth.tolerance);
        let most = tolerance + lines.guard;
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = if (from, to) == (0., 1.) {
                *whole
            } else {
                whole.part(from, to)
            };
            // Mostly it is a piece of an operand's outline, or the next one.
            if (0..3).any(|k| {
                let Some(outline) = lines.of[k] else {
                    return false;
                };
                let edges = &outline.edges[lines.near[k]..];
                let next = edges.iter().take(2).position(|s| q.farthest(s) <= most);
                lines.near[k] += next.unwrap_or(0);
                next.is_some()
            }) {
                continue;
            }
            let m = q.middle();
            let found = lines.nearest(m);
            let distance = Lines::least(&found);
            if distance > most {
                return Err(Miss {
                    what: FARTHER,
                    at: m,
                    distance,
                });
            }
            let small = q.half(m) <= tolerance / 64. || to - from < 1e-9;
            if small || lines.within(&q, &found, most) {
                continue;
            }
            let middle = (from + to) / 2.;
            stack.extend([(middle, to), (from, middle)]);
        }
        Ok(())
    }

    /// The result is right all along `line`, which runs beside the piece `own`.
    fn right_along(&mut self, line: &Edge, own: Option<(usize, usize)>) -> Result<(), Miss> {
        let truth = &mut self.truth;
        let scale = Scale {
            cut: 1.17 * truth.tolerance,
            least: LEAST * truth.tolerance,
            // By a little more than the tolerance it is all one part.
            clear: 1.1 * truth.tolerance,
            short: truth.tolerance / 4.,
        };
        self.lines
            .along(line, own, &scale, &mut |lines, m, found, q| {
                truth.right_at(lines, m, found, q).map(|_| ())
            })
    }

    /// Whether nothing but the pieces before and after it is near piece `i` of
    /// operand `k`, and they go on from it nearly straight: the lines at the
    /// level on both sides of it have `D > LEAST t` all along.
    fn quiet(&self, k: usize, i: usize) -> bool {
        let (lines, tolerance) = (&self.lines, self.truth.tolerance);
        let outline = self.truth.of[k].outline();
        let e = &outline.edges[i];
        let extent = e.extent();
        let (least, level) = (LEAST * tolerance, LEVEL * tolerance);
        let far = |s: &Edge| e.clear_of(s, least + level, lines.guard);
        let beside = [outline.before(i), outline.next(i)];
        lines.of.iter().enumerate().all(|(n, other)| {
            n == k || other.is_none_or(|o| o.all_near(&extent, least + level, |_, s| far(s)))
        }) && outline.all_near(&extent, least + level, |j, s| {
            if j == i || !beside.contains(&j) {
                return j == i || far(s);
            }
            // Straight ones part from there on.
            e.arc.is_none() && s.arc.is_none()
                || [1., -1.].into_iter().all(|side| {
                    outline
                        .beside(i, level, side)
                        .is_none_or(|line| line.clear_of(s, least, lines.guard))
                })
        })
    }

    /// The result is right on both sides of operand `k`'s outline.
    fn right_beside(&mut self, k: usize) -> Result<(), Miss> {
        let outline = self.truth.of[k].outline();
        let level = LEVEL * self.truth.tolerance;
        if let Operand::Swept(_) = self.truth.of[k] {
            // Lines that lie across each other, and no loop.
            for i in 0..outline.edges.len() {
                for side in [1., -1.] {
                    if let Some(line) = outline.beside(i, level, side) {
                        self.right_along(&line, Some((k, i)))?;
                    }
                }
            }
            return Ok(());
        }
        // Whether the outline turns by less than a fifth at the end of a piece.
        let slight = |i: usize| {
            let (u, v) = (
                outline.edges[i].way(1.),
                outline.edges[outline.next(i)].way(0.),
            );
            let (across, on) = (cross(u, v), dot(u, v));
            on > 0. && across * across <= 0.04 * dot(u, u) * dot(v, v)
        };
        for ends in outline.loops.windows(2) {
            // Whether the lines on either side of the last piece were found
            // right and clear as wholes.
            let mut followed = [false; 2];
            let mut before = ends[0] < ends[1] && slight(ends[1] - 1);
            for i in ends[0]..ends[1] {
                let after = slight(i);
                let sharp = |arc: Option<Arc>| arc.is_some_and(|arc| arc.radius <= level);
                let quiet = before && after && !sharp(outline.edges[i].arc) && self.quiet(k, i);
                // A round of less than a fifth is no longer than 2/5 t.
                let rounds = !after || sharp(outline.edges[outline.next(i)].arc);
                for (n, side) in [1., -1.].into_iter().enumerate() {
                    if rounds && let Some(round) = outline.corner(i, level, side) {
                        self.right_along(&Edge::about(round), None)?;
                    }
                    if quiet && followed[n] {
                        continue;
                    }
                    followed[n] = false;
                    let Some(line) = outline.beside(i, level, side) else {
                        continue;
                    };
                    if quiet {
                        let m = line.middle();
                        let found = self.lines.nearest(m);
                        let lines = &mut self.lines;
                        followed[n] = self.truth.right_at(lines, m, found, &line)?;
                    } else {
                        self.right_along(&line, Some((k, i)))?;
                    }
                }
                before = after;
            }
        }
        Ok(())
    }
}

/// Whether `result` holds what is `wanted` of the operands, not all empty.
fn right(
    of: &[Operand],
    wanted: &dyn Fn([bool; 3]) -> bool,
    result: &[Component],
    tolerance: f64,
) -> Result<(), Miss> {
    let result = Outline::new(result);
    let outlines = std::array::from_fn(|k| {
        let outline = of.get(k).map(Operand::outline);
        outline.filter(|o| !o.edges.is_empty())
    });
    let guard = outlines
        .iter()
        .flatten()
        .map(|o| guard(o))
        .fold(0., f64::max);
    let mut check = Combined {
        lines: Lines::new(outlines, guard),
        truth: Truth {
            of,
            wanted,
            result: &result,
            near: 0,
            tolerance,
            guard,
        },
    };
    for q in &result.edges {
        check.on_an_outline(q)?;
    }
    (0..of.len()).try_for_each(|k| check.right_beside(k))
}

/// Whether `result` is the `operation` of the two operands (this module's
/// claim). Neither of them is empty.
pub(in crate::planar) fn check(
    of: [&[Component]; 2],
    operation: Boolean,
    result: &[Component],
    tolerance: f64,
) -> Result<(), Miss> {
    let of = of.map(|o| Operand::Region(Outline::new(o)));
    let wanted = |[a, b, _]: [bool; 3]| match operation {
        Boolean::Union => a || b,
        Boolean::Intersection => a && b,
        Boolean::Difference => a && !b,
        Boolean::Xor => a != b,
    };
    right(&of, &wanted, result, tolerance)
}

/// Whether `result` is what is left of the region `of` without `covered` and
/// what disks sweep along `chains` (points and a radius; closed where one ends
/// at its start), by the same claim: the outline of what they sweep is made of
/// the lines and rounds beside them, and whether a point is swept is told by
/// its distance from the chains alone.
pub(in crate::planar) fn swept(
    of: &[Component],
    covered: Option<&[Component]>,
    chains: &[(Vec<Point>, f64)],
    result: &[Component],
    tolerance: f64,
) -> Result<(), Miss> {
    let of = Outline::new(of);
    let covered = covered.filter(|c| !c.is_empty()).map(Outline::new);
    let inside = 3. * tolerance;
    let mut swept = None;
    if !chains.is_empty() && !of.edges.is_empty() {
        // Whether a piece lies on one side of an outline, and on which.
        let within = |outline: &Outline, e: &Edge| {
            let extent = e.extent();
            if apart(&outline.boxes[1], &extent) > inside * inside {
                return Some(false);
            }
            let alone = outline.all_near(&extent, inside, |_, _| false);
            alone.then(|| outline.winding(e.middle()) != 0)
        };
        // Neither outside the region nor in what is covered.
        swept = Some(Operand::Swept(Swept::new(chains, inside, &|e| {
            within(&of, e) != Some(false)
                && covered.as_ref().is_none_or(|c| within(c, e) != Some(true))
        })));
    }
    let mut operands = vec![Operand::Region(of)];
    operands.extend(swept.into_iter().chain(covered.map(Operand::Region)));
    right(&operands, &|[a, b, c]| a && !b && !c, result, tolerance)
}

#[cfg(test)]
mod tests {
    use super::super::super::super::ConstructionOptions;
    use super::super::tests::{Random, region};
    use super::*;

    const OPTIONS: ConstructionOptions = ConstructionOptions { tolerance_mm: 1e-5 };
    const ALL: [Boolean; 4] = [
        Boolean::Union,
        Boolean::Intersection,
        Boolean::Difference,
        Boolean::Xor,
    ];

    /// A plate 10 square with a hole of radius 1, a disk of radius 2 half over
    /// its right edge, and what each operation makes of the two.
    fn plate_and_disk() -> ([Vec<Component>; 2], [Vec<Component>; 4]) {
        let hole = vec![[2., 5., -1.], [4., 5., -1.]];
        let plate = |edge: &[[f64; 3]]| {
            let mut outer = vec![[0., 0., 0.], [10., 0., 0.]];
            outer.extend(edge);
            outer.extend([[10., 10., 0.], [0., 10., 0.]]);
            region(&[outer, hole.clone()]).components.remove(0)
        };
        let part = |outer: &[[f64; 3]]| region(&[outer.to_vec()]).components.remove(0);
        let left = part(&[[10., 3., 0.], [10., 7., 1.]]);
        let right = part(&[[10., 7., 0.], [10., 3., 1.]]);
        let bitten = plate(&[[10., 3., -1.], [10., 7., 0.]]);
        (
            [vec![plate(&[])], vec![part(&[[8., 5., 1.], [12., 5., 1.]])]],
            [
                vec![plate(&[[10., 3., 1.], [10., 7., 0.]])],
                vec![left],
                vec![bitten.clone()],
                vec![bitten, right],
            ],
        )
    }
    fn found(of: &[Vec<Component>; 2], op: Boolean, r: &[Component]) -> Result<(), &'static str> {
        check([&of[0], &of[1]], op, r, 1e-5).map_err(|m| m.what)
    }

    #[test]
    fn each_operation_worked_out_by_hand_passes_and_every_fault_is_found() {
        let (of, results) = plate_and_disk();
        for (i, op) in ALL.into_iter().enumerate() {
            for (k, result) in results.iter().enumerate() {
                let passes = found(&of, op, result).is_ok();
                assert_eq!(passes, i == k, "{op:?} asked, {:?} given", ALL[k]);
            }
            assert_eq!(found(&of, op, &[]), Err(MISSING), "{op:?}");
        }
        assert_eq!(found(&of, Boolean::Union, &of[0]), Err(MISSING));
        assert_eq!(found(&of, Boolean::Intersection, &of[1]), Err(MORE));

        type Fault = fn(&mut Vec<Component>);
        let faults: [(&str, Fault, &str); 7] = [
            ("the hole lost", |r| r[0].holes.clear(), MORE),
            ("a part lost", |r| drop(r.pop()), MISSING),
            (
                "the round as its chord",
                |r| r[0].outer.vertices[2][2] = 0.,
                MORE,
            ),
            (
                "the round a little flat",
                |r| r[0].outer.vertices[2][2] = -0.9999,
                FARTHER,
            ),
            (
                "a corner cut off",
                |r| r[0].outer.vertices.truncate(5),
                FARTHER,
            ),
            (
                "a corner off by two tolerances",
                |r| r[0].outer.vertices[0][0] -= 2e-5,
                FARTHER,
            ),
            (
                "nothing left of it but a strip along its outline",
                |r| {
                    let outer = &r[1].outer.vertices;
                    let (low, high, x) = (outer[1][1], outer[0][1], outer[0][0]);
                    // Round the other way, 6e-6 in from it.
                    let by = 6e-6;
                    r[1].holes.push(Boundary {
                        vertices: vec![[x + by, low + by, 0.], [x + by, high - by, -1.]],
                    });
                },
                MISSING,
            ),
        ];
        for (name, fault, what) in faults {
            let mut wrong = results[3].clone();
            fault(&mut wrong);
            assert_eq!(found(&of, Boolean::Xor, &wrong), Err(what), "{name}");
        }
        // The tolerance is what is allowed and no more.
        for (by, right) in [(9e-6, true), (-9e-6, true), (1.2e-5, false)] {
            let mut moved = results[3].clone();
            moved[0].outer.vertices[0][0] += by;
            assert_eq!(found(&of, Boolean::Xor, &moved).is_ok(), right, "{by}");
        }
    }

    #[test]
    fn clear_of_is_the_distance_bound_without_its_angles() {
        // Any two pieces, and some a hair from each other's circle or line.
        let mut r = Random(0x1234_5678_9abc_def1);
        let mut count = [0usize; 2];
        for case in 0..60000 {
            let mut edge = |bowed: bool| {
                let bulge = if bowed { r.within(-1., 1.) } else { 0. };
                let mut at = || [r.within(-3., 3.), r.within(-3., 3.)];
                let (a, b) = (at(), at());
                Edge::new([a[0], a[1], bulge], b)
            };
            let q = edge(case % 2 == 0);
            let s = if case % 3 == 0 {
                let run = Outline::of(vec![q], vec![0, 1], true);
                let from = r.within(0., 0.8);
                match run.beside(0, r.within(-0.1, 0.1), 1.) {
                    Some(line) => line.part(from, r.within(from + 0.1, 1.)),
                    None => continue,
                }
            } else {
                edge(case % 4 < 2)
            };
            let distance = lower_distance(&q.piece(), &s.piece(), 1e-13);
            let least = r.within(0., 1.);
            // About one centre that bound takes both for whole circles.
            let one_centre = matches!((q.arc, s.arc), (Some(a), Some(b))
                if norm(sub(a.centre, b.centre)) < 1e-12);
            if (distance - least).abs() < 1e-7 || one_centre && distance < least {
                continue;
            }
            assert_eq!(
                q.clear_of(&s, least, 1e-13),
                distance > least,
                "{case}: {q:?}, {s:?}: {distance}, {least}"
            );
            assert_eq!(s.clear_of(&q, least, 1e-13), distance > least, "{case}");
            count[usize::from(distance > least)] += 1;
        }
        assert!(count.into_iter().all(|n| n > 5000), "{count:?}");
    }

    #[test]
    fn what_passes_holds_every_point_it_should_and_none_it_should_not() {
        // Uneven outlines, half of their sides bowed, laid over each other or
        // over themselves a little to the side: points all over and close to
        // the outlines are asked of the regions themselves.
        let mut r = Random(0x2545_f491_4f6c_dd1d);
        let mut asked = [0usize; 2];
        for case in 0..300 {
            let star = |r: &mut Random| {
                let (size, corners) = (r.within(4., 20.), 3 + (r.next() * 30.) as usize);
                r.star([0.; 2], size, corners, 0.5)
            };
            let first = star(&mut r);
            let mut second = if case % 2 == 0 {
                star(&mut r)
            } else {
                first.clone()
            };
            let by = 10f64.powf(r.within(-3., 1.));
            for v in &mut second {
                v[0] += by;
            }
            let made = [first, second].map(|s| region(&[s]).prepare(OPTIONS));
            let [Ok(a), Ok(b)] = made else {
                continue;
            };
            for op in ALL {
                let Ok(made) = a.boolean_prepared(&b, op) else {
                    continue;
                };
                let stated = made.report().region.boundary_error_mm;
                for k in 0..60 {
                    let vertices = &a.definition().components[0].outer.vertices;
                    let p = if k % 2 == 0 {
                        [r.within(-20., 25.), r.within(-20., 25.)]
                    } else {
                        let v = vertices[k % vertices.len()];
                        [0, 1].map(|n| v[n] + r.within(-1., 1.) * by)
                    };
                    let [x, y] = [&a, &b].map(|o| o.query(p).unwrap().signed_clearance_mm.unwrap());
                    if x.abs().min(y.abs()) <= 4. * stated {
                        continue;
                    }
                    let (x, y) = (x > 0., y > 0.);
                    let want = match op {
                        Boolean::Union => x || y,
                        Boolean::Intersection => x && y,
                        Boolean::Difference => x && !y,
                        Boolean::Xor => x != y,
                    };
                    let held = made.region().query(p).unwrap().signed_clearance_mm;
                    let held = held.is_some_and(|d| d > 0.);
                    assert_eq!(held, want, "{case}, {op:?}, {by}: {p:?}");
                    asked[usize::from(want)] += 1;
                }
            }
        }
        assert!(asked.into_iter().all(|n| n > 5000), "{asked:?}");
    }
    #[test]
    fn outlines_that_nearly_lie_on_each_other_are_not_lost() {
        // A rounded plate and a slot, each slid by next to nothing over itself:
        // the kernel gave back nothing at all for what the two have in common
        // and for the two together. Of 56907 booleans 675 were off, all but one
        // of outlines slid by less than 0.003 mm. The areas are known.
        let round = std::f64::consts::FRAC_PI_8.tan();
        let plate = vec![
            [5., 0., 0.],
            [25., 0., round],
            [30., 5., 0.],
            [30., 15., round],
            [25., 20., 0.],
            [5., 20., round],
            [0., 15., 0.],
            [0., 5., round],
        ];
        let slot = vec![[0., 0., 0.], [40., 0., 1.], [40., 6., 0.], [0., 6., 1.]];
        let pi = std::f64::consts::PI;
        let shapes = [(plate, 600. - 25. * (4. - pi)), (slot, 240. + 9. * pi)];
        let (mut lost, mut asked) = (0, 0);
        for (shape, area) in &shapes {
            let a = region(std::slice::from_ref(shape))
                .prepare(OPTIONS)
                .unwrap();
            for k in 0..120 {
                let by = 10f64.powf(-7.5 + 0.05 * f64::from(k / 2));
                let across = if k % 2 == 0 { 0. } else { 0.4 * by };
                let slid = shape.iter().map(|v| [v[0] + by, v[1] + across, v[2]]);
                let b = region(&[slid.collect()]).prepare(OPTIONS).unwrap();
                for op in [Boolean::Union, Boolean::Intersection] {
                    let made = a.boolean_prepared(&b, op);
                    let made = made.unwrap_or_else(|why| panic!("{op:?}, {by}: {why}"));
                    let found = made.region().summary().area_mm2;
                    assert!(
                        (found - area).abs() < 50. * by + 1e-3,
                        "{op:?}, {by}: {found}"
                    );
                    let again = |d: &String| d.contains("the first boolean was not");
                    lost += usize::from(made.report().diagnostics.iter().any(again));
                    asked += 1;
                }
            }
        }
        assert!(lost > 5 && lost < asked / 2, "{lost} of {asked}");
    }
    #[test]
    fn what_disks_sweep_is_told_by_their_distance_and_every_fault_is_found() {
        let part = |loops: &[Vec<[f64; 3]>]| region(loops).components;
        let straight = |points: &[Point]| points.iter().map(|p| [p[0], p[1], 0.]).collect();
        let floor: Vec<_> = straight(&[[0., 0.], [20., 0.], [20., 10.], [0., 10.]]);
        // A disk of radius `r` from (5, 5) to (15, 5).
        let slot = |r: f64| {
            vec![
                [5., 5. - r, -1.],
                [5., 5. + r, 0.],
                [15., 5. + r, -1.],
                [15., 5. - r, 0.],
            ]
        };
        let chain = [(vec![[5., 5.], [9., 5.], [15., 5.]], 2.)];
        let of = part(std::slice::from_ref(&floor));
        let left = |result: &[Component], covered: Option<&[Component]>| {
            swept(&of, covered, &chain, result, 1e-5).map_err(|m| m.what)
        };
        let right = part(&[floor.clone(), slot(2.)]);
        assert_eq!(left(&right, None), Ok(()));
        // Floor taken for cut that is not, and floor left that is.
        assert_eq!(left(&part(&[floor.clone(), slot(2.1)]), None), Err(FARTHER));
        assert_eq!(left(&part(&[floor.clone(), slot(1.9)]), None), Err(FARTHER));
        assert_eq!(left(&of, None), Err(MORE));
        assert_eq!(left(&[], None), Err(MISSING));
        // With a strip that was covered before.
        let strip = part(&[straight(&[[0., 0.], [2., 0.], [2., 10.], [0., 10.]])]);
        let rest: Vec<_> = straight(&[[2., 0.], [20., 0.], [20., 10.], [2., 10.]]);
        assert_eq!(left(&part(&[rest, slot(2.)]), Some(&strip)), Ok(()));
        assert_eq!(left(&right, Some(&strip)), Err(MORE));

        // Once round, and back to the start: what is left in the middle, too.
        let round = vec![[5., 2.], [15., 2.], [15., 8.], [5., 8.], [5., 2.]];
        let chain = [(round, 1.)];
        let q = std::f64::consts::FRAC_PI_8.tan();
        let hole = vec![
            [5., 1., -q],
            [4., 2., 0.],
            [4., 8., -q],
            [5., 9., 0.],
            [15., 9., -q],
            [16., 8., 0.],
            [16., 2., -q],
            [15., 1., 0.],
        ];
        let mut right = part(&[floor, hole]);
        let without = right.clone();
        right.extend(part(&[straight(&[
            [6., 3.],
            [14., 3.],
            [14., 7.],
            [6., 7.],
        ])]));
        let left =
            |result: &[Component]| swept(&of, None, &chain, result, 1e-5).map_err(|m| m.what);
        assert_eq!(left(&right), Ok(()));
        assert_eq!(left(&without), Err(MISSING));
    }
}
