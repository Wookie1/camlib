//! Where a ball rolls along an edge (#752), held off both faces where it meets
//! them, not as they lie at the edge's point.
//!
//! A break inside a fillet `rho` is a ball of radius R + rho about the fillet's
//! centre, and that centre is `rho` deep under both faces. A break of a width L
//! is a ball of radius R about its own centre, which is R from both lines that
//! run L along the faces from the edge. Each face (or line) is touched at a
//! foot, and the ball stands off a fillet between its two feet. The place on the
//! way is the one in the section square to the edge at its point. So three
//! equations in that centre c, solved by Newton's method: both distances, and
//! (c - e) . v = 0. The way the ball runs is square to both feet, so along
//! N1 x N2.
//!
//! A face beside the edge is given at each of the edge's points: its normal n,
//! and its height over the plane there at steps away from the edge, square to
//! it (`DeburrEdge::face_heights`). It is a surface over how far along the edge
//! and how far from it: between two steps the height is a cubic with the slopes
//! of the parabola through the steps beside, and between two points everything
//! is taken in between, the edge itself as a cubic with its directions there.
//! At a sharp corner a wide break meets the faces far from the edge, and what a
//! curvature says there is not enough. The heights go on over a joint into the
//! next face (a slot's side into its round end), wherever the way crosses it.
//! The foot of c lies where c has no way left to go along the edge, as a rule
//! not at the section's own point on a sloped edge.
use super::edges::{FAR, JOINT, SIZE, add, cross, dot, norm, scale, segment_distance, sub, unit};
use crate::motion::Vec3;
use std::sync::Arc;

/// Over how much of the edge, to either side, what turns along it is taken (mm).
const OVER: f64 = 0.25;

/// A face at a point of the edge: its outward normal, and its height and slope
/// at each of the ribbon's distances from the edge (none: it is flat).
#[derive(Clone)]
pub(super) struct Side {
    pub n: Vec3,
    pub rows: Arc<Vec<[f64; 2]>>,
}

impl Side {
    /// `heights` at the distances `far` from the edge.
    pub fn new(n: Vec3, far: &[f64], heights: &[f64]) -> Self {
        // From the edge itself, where it is flat, by the steps' own slopes.
        let node = |j: usize| match j {
            0 => [0., 0.],
            j => [far[j - 1], heights[j - 1]],
        };
        let slope = |j: usize| {
            let ([x, h], [y, g]) = (node(j - 1), node(j));
            ((g - h) / (y - x), y - x)
        };
        let rows = (1..=heights.len())
            .map(|j| {
                let (before, a) = slope(j);
                let m = if j < heights.len() {
                    let (after, b) = slope(j + 1);
                    (before * b + after * a) / (a + b)
                } else if j > 1 {
                    let (last, b) = slope(j - 1);
                    before + (before - last) * a / (a + b)
                } else {
                    2. * before
                };
                [heights[j - 1], m]
            })
            .collect();
        Self {
            n,
            rows: Arc::new(rows),
        }
    }

    /// At `x` from the edge its height, and how fast that and its slope grow.
    fn height(&self, far: &[f64], x: f64) -> Option<[f64; 3]> {
        if self.rows.is_empty() {
            return Some([0.; 3]);
        }
        let node = |j: usize| match j {
            0 => (0., [0., 0.]),
            j => (far[j - 1], self.rows[j - 1]),
        };
        if x < 0. {
            // (Behind the edge as it bends at it.)
            let (first, [h, _]) = node(1);
            let bend = 2. * h / (first * first);
            return Some([bend * x * x / 2., bend * x, bend]);
        }
        let j = far[..self.rows.len()].partition_point(|f| *f < x) + 1;
        if j > self.rows.len() {
            return None;
        }
        let ((a, [p, u]), (b, [q, v])) = (node(j - 1), node(j));
        let (long, t) = (b - a, (x - a) / (b - a));
        let (u, v) = (u * long, v * long);
        // p + u t + c t^2 + d t^3
        let (c, d) = (3. * (q - p) - 2. * u - v, 2. * (p - q) + u + v);
        Some([
            p + t * (u + t * (c + t * d)),
            (u + t * (2. * c + 3. * t * d)) / long,
            (2. * c + 6. * t * d) / (long * long),
        ])
    }
}

/// The edge at one of its points.
#[derive(Clone)]
struct Station {
    e: Vec3,
    /// Along it, from point to point in their order.
    v: Vec3,
    sides: [Side; 2],
}

/// A place along the edge: between two of its points, or past them as it bends
/// there (or past one, on straight), and how far from the first to the second.
struct Place<'a> {
    a: &'a Station,
    b: &'a Station,
    /// How long it is from one to the other.
    long: f64,
    t: f64,
}

/// The edge with its faces, from point to point.
pub(super) struct Ribbon {
    at: Vec<Option<Station>>,
    /// How far along the edge each point is.
    run: Vec<f64>,
    /// How far from the edge the faces' heights are.
    far: Arc<Vec<f64>>,
    closed: bool,
}

/// Where the ball stands at a point of the edge.
pub(super) struct Rolled {
    /// Its centre, from that point.
    pub centre: Vec3,
    /// The way it runs there.
    pub along: Vec3,
}

/// What the ball is held to.
#[derive(Clone, Copy)]
pub(super) enum Hold {
    /// Outside the fillet of this radius.
    Fillet(f64),
    /// Through both faces this far from the edge.
    Leg(f64),
}

/// A point's foot: its distance, and the unit way to it.
struct Foot {
    distance: f64,
    to: Vec3,
}

/// Along the face `n` away from the edge `v`, the way that has less of `other`.
fn away(n: Vec3, v: Vec3, other: Vec3) -> Vec3 {
    let f = unit(cross(n, v));
    if dot(f, other) > 0. { scale(f, -1.) } else { f }
}

/// The edge at a place, with its frame there.
struct Frame {
    e: Vec3,
    v: Vec3,
    n: [Vec3; 2],
}

impl Place<'_> {
    fn frame(&self) -> Frame {
        let (p, q, t) = (self.a, self.b, self.t);
        if std::ptr::eq(p, q) {
            return Frame {
                e: add(p.e, scale(p.v, t * self.long)),
                v: p.v,
                n: [0, 1].map(|k| p.sides[k].n),
            };
        }
        let mix = |a: Vec3, b: Vec3| add(scale(a, 1. - t), scale(b, t));
        let (t2, t3) = (t * t, t * t * t);
        let e = add(
            add(
                scale(p.e, 2. * t3 - 3. * t2 + 1.),
                scale(p.v, self.long * (t3 - 2. * t2 + t)),
            ),
            add(
                scale(q.e, 3. * t2 - 2. * t3),
                scale(q.v, self.long * (t3 - t2)),
            ),
        );
        Frame {
            e,
            v: unit(mix(p.v, q.v)),
            n: [0, 1].map(|k| unit(mix(p.sides[k].n, q.sides[k].n))),
        }
    }

    fn height(&self, k: usize, far: &[f64], x: f64) -> Option<[f64; 3]> {
        let p = self.a.sides[k].height(far, x)?;
        if std::ptr::eq(self.a, self.b) {
            return Some(p);
        }
        let (q, t) = (self.b.sides[k].height(far, x)?, self.t);
        Some(std::array::from_fn(|i| p[i] + t * (q[i] - p[i])))
    }

    /// The point of face `k` at `x` from the edge.
    fn point(&self, k: usize, far: &[f64], x: f64) -> Option<Vec3> {
        let Frame { e, v, n } = self.frame();
        let f = away(n[k], v, n[1 - k]);
        let [h, ..] = self.height(k, far, x)?;
        Some(add(e, add(scale(f, x), scale(n[k], h))))
    }
}

impl Ribbon {
    /// `faces` at each point, given at the distances `far` from the edge.
    pub fn new(points: &[Vec3], faces: &[[Side; 2]], far: Arc<Vec<f64>>, closed: bool) -> Self {
        let last = points.len() - 1;
        let mut run = vec![0.];
        for p in points.windows(2) {
            run.push(run[run.len() - 1] + norm(sub(p[1], p[0])));
        }
        let at = (0..=last)
            .map(|i| {
                let (from, to) = match i {
                    i if (i == 0 || i == last) && closed => (last - 1, 1),
                    i => (i.saturating_sub(1), (i + 1).min(last)),
                };
                let v = cross(faces[i][0].n, faces[i][1].n);
                let way = dot(v, sub(points[to], points[from])).signum();
                (norm(v) > 1e-6).then(|| Station {
                    e: points[i],
                    v: scale(unit(v), way),
                    sides: faces[i].clone(),
                })
            })
            .collect();
        Self {
            at,
            run,
            far,
            closed,
        }
    }

    /// Which way the edge runs at point `i`.
    pub fn along(&self, i: usize) -> Option<Vec3> {
        self.at[i].as_ref().map(|s| s.v)
    }

    /// How face `k` lies off its plane at point `i`, up to `reach` from the
    /// edge: by how much it rises at most, as a curvature (with how fast it
    /// turns along the edge), and the curvature that takes it to its height
    /// there.
    pub fn bend(&self, i: usize, k: usize, reach: f64) -> [f64; 2] {
        let Some(s) = &self.at[i] else {
            return [0.; 2];
        };
        let within = |x: f64| {
            x.min(
                self.far
                    .get(s.sides[k].rows.len().max(1) - 1)
                    .copied()
                    .unwrap_or(x),
            )
        };
        let curved = |x: f64| {
            let h = s.sides[k].height(&self.far, x).map_or(0., |h| h[0]);
            2. * h / (x * x)
        };
        let steps = self.far.iter().zip(s.sides[k].rows.iter());
        let most = steps
            .take_while(|(x, _)| **x < reach)
            .map(|(x, _)| curved(*x))
            .fold(curved(within(reach)).max(0.), f64::max);
        let f = away(s.sides[k].n, s.v, s.sides[1 - k].n);
        let turn = [i.checked_sub(1), Some(i + 1)]
            .into_iter()
            .flatten()
            .filter_map(|j| self.at.get(j)?.as_ref())
            .map(|o| dot(sub(o.sides[k].n, s.sides[k].n), f).abs() / norm(sub(o.e, s.e)))
            .fold(0., f64::max);
        [most + turn, curved(within(reach))]
    }

    /// The edge at `u` points along: past its end as it bends over the last
    /// millimetre (a point there is as long), and past the last point where it is
    /// known as it is there.
    fn place(&self, u: f64) -> Option<Place<'_>> {
        /// Long enough that the listed points' own errors do not grow.
        const BACK: f64 = 1.;
        let last = self.at.len() - 1;
        let u = if self.closed {
            u.rem_euclid(last as f64)
        } else {
            u
        };
        if u < 0. || u > last as f64 {
            let (end, past) = if u < 0. {
                (0, u)
            } else {
                (last, u - last as f64)
            };
            let b = self.at[end].as_ref()?;
            let inward = |k: usize| if end == 0 { k } else { last - k };
            let known = (1..=last).map_while(|k| self.at[inward(k)].as_ref());
            let mut from = None;
            for a in known {
                let long = norm(sub(a.e, b.e));
                from = Some((a, long));
                if long >= BACK {
                    break;
                }
            }
            let Some((a, long)) = from else {
                return Some(Place {
                    a: b,
                    b,
                    long: 1.,
                    t: past,
                });
            };
            return Some(if end == 0 {
                Place {
                    a: b,
                    b: a,
                    long,
                    t: past / long,
                }
            } else {
                Place {
                    a,
                    b,
                    long,
                    t: 1. + past / long,
                }
            });
        }
        let i = (u.floor() as usize).min(last - 1);
        let t = u - i as f64;
        match (&self.at[i], &self.at[i + 1]) {
            (Some(a), Some(b)) => Some(Place {
                a,
                b,
                long: norm(sub(b.e, a.e)),
                t,
            }),
            // (A millimetre a point, on from where it is known.)
            (Some(a), None) => Some(Place {
                a,
                b: a,
                long: 1.,
                t,
            }),
            (None, Some(b)) => Some(Place {
                a: b,
                b,
                long: 1.,
                t: t - 1.,
            }),
            (None, None) => None,
        }
    }

    /// `by` farther along the edge than `u` (mm).
    fn along_by(&self, u: f64, by: f64) -> f64 {
        let last = self.at.len() - 1;
        let whole = self.run[last];
        let i = (u.floor().max(0.) as usize).min(last - 1);
        let here = if (0. ..=last as f64).contains(&u) {
            self.run[i] + (u - i as f64) * (self.run[i + 1] - self.run[i])
        } else if self.closed {
            return self.along_by(u.rem_euclid(last as f64), by);
        } else if u < 0. {
            u
        } else {
            whole + u - last as f64
        };
        let mut to = here + by;
        if self.closed {
            to = to.rem_euclid(whole);
        } else if to < 0. {
            return to;
        } else if to > whole {
            return last as f64 + to - whole;
        }
        let i = (self.run.partition_point(|r| *r <= to).max(1) - 1).min(last - 1);
        i as f64 + (to - self.run[i]) / (self.run[i + 1] - self.run[i])
    }

    /// Which way the point `x` from the edge on face `k` goes along it. (Over
    /// some way to either side: between two points the faces are taken straight,
    /// so what they turn by jumps at each.)
    fn onward(&self, k: usize, x: f64, u: f64) -> Option<Vec3> {
        let at = |by: f64| self.place(self.along_by(u, by))?.point(k, &self.far, x);
        let way = sub(at(OVER)?, at(-OVER)?);
        (norm(way) > 0.).then(|| unit(way))
    }

    /// How deep `p` lies under face `k`, looked for from point `i` on. None
    /// where that does not say.
    pub fn depth(&self, k: usize, p: Vec3, i: usize) -> Option<f64> {
        self.under(k, p, i as f64).map(|foot| foot.distance)
    }

    /// Where `off` along the edge comes to nothing, from point `from` on, and
    /// what it gives there.
    fn find<T>(&self, from: f64, off: impl Fn(&Place, f64) -> Option<(f64, T)>) -> Option<T> {
        let value = |u: f64| -> Option<(f64, T)> { off(&self.place(u)?, u) };
        let start = from;
        let (here, found) = value(start)?;
        if here == 0. {
            return Some(found);
        }
        // Off is ahead where it is positive.
        let way = here.signum();
        let (mut a, mut fa) = (start, here);
        let (mut b, mut fb) = (start, here);
        let mut turned = false;
        for _ in 0..self.at.len().max(8) {
            (a, fa) = (b, fb);
            b += way;
            fb = value(b)?.0;
            if fb * way <= 0. {
                turned = true;
                break;
            }
        }
        if !turned {
            return None;
        }
        // Regula falsi, halving the end that stays (Illinois).
        let mut best = b;
        for _ in 0..60 {
            if fa == fb {
                break;
            }
            best = (a * fb - b * fa) / (fb - fa);
            let f = value(best)?.0;
            if f.abs() < 1e-12 || (b - a).abs() < 1e-13 * (1. + b.abs()) {
                break;
            }
            if f * fb < 0. {
                (a, fa) = (b, fb);
            } else {
                fa /= 2.;
            }
            (b, fb) = (best, f);
        }
        value(best).map(|v| v.1)
    }

    /// Of `c`, under face `k`: how deep, and the way out to it.
    fn under(&self, k: usize, c: Vec3, from: f64) -> Option<Foot> {
        self.find(from, |s, u| {
            let Frame { e, v, n } = s.frame();
            let f = away(n[k], v, n[1 - k]);
            let p = sub(c, e);
            let (to, z) = (dot(p, f), dot(p, n[k]));
            let mut x = to;
            for _ in 0..50 {
                let [h, slope, turn] = s.height(k, &self.far, x)?;
                // Where the way from c to the face is square to it.
                let growth = 1. + slope * slope + (h - z) * turn;
                // (Not as deep as the face's own rounding.)
                if growth < 0.1 {
                    return None;
                }
                let step = (x - to + (h - z) * slope) / growth;
                x -= step;
                if step.abs() < 1e-13 {
                    break;
                }
            }
            let [h, slope, _] = s.height(k, &self.far, x)?;
            let way = sub(add(e, add(scale(f, x), scale(n[k], h))), c);
            let onward = self.onward(k, x, u)?;
            // Out of the face, square to both its ways.
            let out = cross(add(f, scale(n[k], slope)), onward);
            let out = scale(unit(out), dot(out, n[k]).signum());
            let foot = Foot {
                distance: norm(way) * dot(way, out).signum(),
                to: out,
            };
            Some((-dot(way, onward), foot))
        })
    }

    /// Of `c`, on the line `leg` along face `k`: how far, and the way to it.
    fn line(&self, k: usize, leg: f64, c: Vec3, from: f64) -> Option<Foot> {
        self.find(from, |s, u| {
            let to = sub(s.point(k, &self.far, leg)?, c);
            let distance = norm(to);
            let foot = Foot {
                distance,
                to: scale(to, 1. / distance),
            };
            Some((-dot(to, self.onward(k, leg, u)?), foot))
        })
    }

    /// Between two points, where the edge is and how the faces lie there.
    pub fn between(&self, u: f64) -> Option<(Vec3, [Side; 2])> {
        let s = self.place(u)?;
        let Frame { e, n, .. } = s.frame();
        let sides = [0, 1].map(|k| {
            let (a, b) = (&s.a.sides[k].rows, &s.b.sides[k].rows);
            let rows = match (a.len(), b.len()) {
                (0, 0) => vec![],
                (0, _) => b.iter().map(|q| q.map(|v| v * s.t)).collect(),
                (_, 0) => a.iter().map(|p| p.map(|v| v * (1. - s.t))).collect(),
                (l, m) => (0..l.min(m))
                    .map(|j| std::array::from_fn(|i| a[j][i] + s.t * (b[j][i] - a[j][i])))
                    .collect(),
            };
            Side {
                n: n[k],
                rows: Arc::new(rows),
            }
        });
        Some((e, sides))
    }

    /// Where to put points between the edge's own, so that the ball's way
    /// strays from straight between two by at most `stray`: how far along.
    pub fn splits(&self, r: f64, hold: Hold, stray: f64) -> Vec<f64> {
        let at = |u: f64| -> Option<Vec3> {
            let e = self.place(u)?.frame().e;
            Some(add(e, self.ball(u, r, hold).ok()?.centre))
        };
        let mut out = vec![];
        for i in 0..self.at.len() - 1 {
            let (a, b) = (i as f64, (i + 1) as f64);
            let mut left = vec![(a, at(a), b, at(b))];
            while let Some((a, p, b, q)) = left.pop() {
                let (Some(p), Some(q)) = (p, q) else { continue };
                let u = (a + b) / 2.;
                let Some(c) = at(u) else { continue };
                // (Across it: how far on it is there does not matter.)
                if norm(sub(q, p)) > 0.05 && segment_distance(c, p, q) > stray {
                    out.push(u);
                    left.push((a, Some(p), u, Some(c)));
                    left.push((u, Some(c), b, Some(q)));
                }
            }
        }
        out.sort_by(f64::total_cmp);
        out
    }

    /// Which way the ball's centre runs at point `i`. (Not as the fillet's own
    /// centre does where the corner turns about the edge: what the ball leaves is
    /// square to its own way.)
    pub fn way(&self, i: usize, r: f64, hold: Hold) -> Option<Vec3> {
        let u = i as f64;
        let at = |u: f64| -> Option<Vec3> {
            let e = self.place(u)?.frame().e;
            Some(add(e, self.ball(u, r, hold).ok()?.centre))
        };
        // (On a side where it goes on.)
        let last = (self.at.len() - 1) as f64;
        let known = |by: f64| {
            let u = self.along_by(u, by);
            if self.closed || (0. ..=last).contains(&u) {
                at(u)
            } else {
                None
            }
        };
        let here = at(u)?;
        let (p, q) = (known(-OVER).unwrap_or(here), known(OVER).unwrap_or(here));
        let way = sub(q, p);
        (norm(way) > 1e-9).then(|| unit(way))
    }

    /// The ball of radius `r` at `i` points along.
    pub fn ball(&self, i: f64, r: f64, hold: Hold) -> Result<Rolled, &'static str> {
        let s = self.place(i).ok_or(SIZE)?.frame();
        let [n1, n2] = s.n;
        if norm(cross(n1, n2)) < 1e-6 {
            return Err(SIZE);
        }
        let b = unit(add(n1, n2));
        let (cos_g, sin_g) = (dot(b, n1), norm(cross(b, n1)));
        // Between flat faces.
        let (mut c, reach) = match hold {
            Hold::Fillet(rho) => (scale(b, -rho / cos_g), rho),
            Hold::Leg(leg) => {
                let q = r * r - leg * leg * cos_g * cos_g;
                if q < 0. {
                    return Err(SIZE);
                }
                (scale(b, q.sqrt() - leg * sin_g), r)
            }
        };
        let feet = |c: Vec3| -> Option<[Foot; 2]> {
            let c = add(s.e, c);
            let foot = |k: usize| match hold {
                Hold::Fillet(_) => self.under(k, c, i),
                Hold::Leg(leg) => self.line(k, leg, c, i),
            };
            Some([foot(0)?, foot(1)?])
        };
        let mut off = f64::INFINITY;
        for _ in 0..40 {
            let [p, q] = feet(c).ok_or(FAR)?;
            // Nearer to a foot is to move towards it.
            let miss = [p.distance - reach, q.distance - reach, -dot(c, s.v)];
            off = miss.iter().fold(0., |m, v| m.max(v.abs()));
            if off < 1e-9 {
                break;
            }
            let by = [cross(q.to, s.v), cross(s.v, p.to), cross(p.to, q.to)];
            let det = dot(by[2], s.v);
            if det.abs() < 1e-3 {
                return Err(SIZE);
            }
            let step = (0..3).fold([0.; 3], |to, k| add(to, scale(by[k], miss[k] / det)));
            // (No farther at once than the ball is large.)
            c = add(c, scale(step, (r / norm(step)).min(1.)));
        }
        if off.is_nan() || off > JOINT / 10. {
            return Err(SIZE);
        }
        let [p, q] = feet(c).ok_or(FAR)?;
        let way = cross(p.to, q.to);
        Ok(Rolled {
            centre: match hold {
                Hold::Fillet(rho) => add(c, scale(unit(add(p.to, q.to)), r + rho)),
                Hold::Leg(_) => c,
            },
            along: scale(unit(way), dot(way, s.v).signum()),
        })
    }
}
