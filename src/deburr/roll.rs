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
use super::edges::{FAR, JOINT, SIZE, add, cross, dot, norm, scale, sub, unit};
use crate::motion::Vec3;
use std::sync::Arc;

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
    /// `by` farther along (of the way from the one point to the other).
    fn frame(&self, by: f64) -> Frame {
        let (p, q, t) = (self.a, self.b, self.t + by);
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

    fn height(&self, k: usize, far: &[f64], x: f64, by: f64) -> Option<[f64; 3]> {
        let p = self.a.sides[k].height(far, x)?;
        if std::ptr::eq(self.a, self.b) {
            return Some(p);
        }
        let (q, t) = (self.b.sides[k].height(far, x)?, self.t + by);
        Some(std::array::from_fn(|i| p[i] + t * (q[i] - p[i])))
    }

    /// The point of face `k` at `x` from the edge.
    fn point(&self, k: usize, far: &[f64], x: f64, by: f64) -> Option<Vec3> {
        let Frame { e, v, n } = self.frame(by);
        let f = away(n[k], v, n[1 - k]);
        let [h, ..] = self.height(k, far, x, by)?;
        Some(add(e, add(scale(f, x), scale(n[k], h))))
    }

    /// Which way that point goes along the edge.
    fn onward(&self, k: usize, far: &[f64], x: f64) -> Option<Vec3> {
        const BY: f64 = 1e-4;
        let (p, q) = (self.point(k, far, x, -BY)?, self.point(k, far, x, BY)?);
        let way = sub(q, p);
        (norm(way) > 0.).then(|| unit(way))
    }
}

impl Ribbon {
    /// `faces` at each point, given at the distances `far` from the edge.
    pub fn new(points: &[Vec3], faces: &[[Side; 2]], far: Arc<Vec<f64>>, closed: bool) -> Self {
        let last = points.len() - 1;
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
        Self { at, far, closed }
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
        const OVER: f64 = 1.;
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
                if long >= OVER {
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

    /// How deep `p` lies under face `k`, looked for from point `i` on. None
    /// where that does not say.
    pub fn depth(&self, k: usize, p: Vec3, i: usize) -> Option<f64> {
        self.under(k, p, i).map(|foot| foot.distance)
    }

    /// Where `off` along the edge comes to nothing, from point `from` on, and
    /// what it gives there.
    fn find<T>(&self, from: usize, off: impl Fn(&Place) -> Option<(f64, T)>) -> Option<T> {
        let value = |u: f64| -> Option<(f64, T)> { off(&self.place(u)?) };
        let start = from as f64;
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
    fn under(&self, k: usize, c: Vec3, from: usize) -> Option<Foot> {
        self.find(from, |s| {
            let Frame { e, v, n } = s.frame(0.);
            let f = away(n[k], v, n[1 - k]);
            let p = sub(c, e);
            let (to, z) = (dot(p, f), dot(p, n[k]));
            let mut x = to;
            for _ in 0..50 {
                let [h, slope, turn] = s.height(k, &self.far, x, 0.)?;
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
            let [h, slope, _] = s.height(k, &self.far, x, 0.)?;
            let way = sub(add(e, add(scale(f, x), scale(n[k], h))), c);
            let onward = s.onward(k, &self.far, x)?;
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
    fn line(&self, k: usize, leg: f64, c: Vec3, from: usize) -> Option<Foot> {
        self.find(from, |s| {
            let to = sub(s.point(k, &self.far, leg, 0.)?, c);
            let distance = norm(to);
            let foot = Foot {
                distance,
                to: scale(to, 1. / distance),
            };
            Some((-dot(to, s.onward(k, &self.far, leg)?), foot))
        })
    }

    /// The ball of radius `r` at point `i`.
    pub fn ball(&self, i: usize, r: f64, hold: Hold) -> Result<Rolled, &'static str> {
        let s = self.at[i].as_ref().ok_or(SIZE)?;
        let [n1, n2] = [0, 1].map(|k| s.sides[k].n);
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
