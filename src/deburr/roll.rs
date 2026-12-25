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
//! A face beside the edge is known at each of its points: normal n, curvature k
//! across the edge and twist t. Between two points everything is taken in
//! between, the edge itself as a cubic with its directions there. The foot of c
//! lies where c has no way left to go along the edge: with x the foot's distance
//! from the edge and d its own, (c - e) . v = t x d. That is as a rule not at the
//! section's own point on a sloped edge, and on past a joint (from a slot's side
//! into its round end) it lies on another face. In the section there the face is
//! an arc, and the distance to that is exact.
use super::edges::{JOINT, SIZE, add, cross, dot, norm, scale, sub, unit};
use crate::motion::Vec3;

/// A face at a point of the edge: its outward normal, its curvature across the
/// edge and its twist (see `DeburrEdge::face_bends`).
#[derive(Clone, Copy)]
pub(super) struct Side {
    pub n: Vec3,
    pub bend: [f64; 2],
}

/// The edge at one of its points.
#[derive(Clone, Copy)]
struct Station {
    e: Vec3,
    /// Along it, from point to point in their order.
    v: Vec3,
    sides: [Side; 2],
}

/// The edge with its faces, from point to point.
pub(super) struct Ribbon {
    at: Vec<Option<Station>>,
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

impl Ribbon {
    pub fn new(points: &[Vec3], faces: &[[Side; 2]], closed: bool) -> Self {
        let last = points.len() - 1;
        let at = (0..=last)
            .map(|i| {
                let (from, to) = match i {
                    0 if closed => (last - 1, 1),
                    i if i == last && closed => (last - 1, 1),
                    i => (i.saturating_sub(1), (i + 1).min(last)),
                };
                let v = cross(faces[i][0].n, faces[i][1].n);
                let way = dot(v, sub(points[to], points[from])).signum();
                (norm(v) > 1e-6).then(|| Station {
                    e: points[i],
                    v: scale(unit(v), way),
                    // (The twist is for a step along n1 x n2.)
                    sides: faces[i].map(|s| Side {
                        bend: [s.bend[0], way * s.bend[1]],
                        ..s
                    }),
                })
            })
            .collect();
        Self { at, closed }
    }

    /// Which way the edge runs at point `i`.
    pub fn along(&self, i: usize) -> Option<Vec3> {
        self.at[i].map(|s| s.v)
    }

    /// The edge at `u` points along: past its end, or past the last point where
    /// it is known, as it is there.
    fn station(&self, u: f64) -> Option<Station> {
        let last = self.at.len() - 1;
        let u = if self.closed {
            u.rem_euclid(last as f64)
        } else {
            u
        };
        let i = (u.floor().max(0.) as usize).min(last - 1);
        let t = u - i as f64;
        let on = |s: Station, by: f64| Station {
            e: add(s.e, scale(s.v, by)),
            ..s
        };
        let (p, q) = match (self.at[i], self.at[i + 1]) {
            (Some(p), Some(q)) => (p, q),
            // (A millimetre a point, on from where it is known.)
            (Some(p), None) => return Some(on(p, t)),
            (None, Some(q)) => return Some(on(q, t - 1.)),
            (None, None) => return None,
        };
        let long = norm(sub(q.e, p.e));
        if t < 0. {
            return Some(on(p, t * long));
        }
        if t > 1. {
            return Some(on(q, (t - 1.) * long));
        }
        let mix = |a: Vec3, b: Vec3| add(scale(a, 1. - t), scale(b, t));
        let (t2, t3) = (t * t, t * t * t);
        let e = add(
            add(
                scale(p.e, 2. * t3 - 3. * t2 + 1.),
                scale(p.v, long * (t3 - 2. * t2 + t)),
            ),
            add(scale(q.e, 3. * t2 - 2. * t3), scale(q.v, long * (t3 - t2))),
        );
        let sides = [0, 1].map(|k| {
            let (a, b) = (p.sides[k], q.sides[k]);
            Side {
                n: unit(mix(a.n, b.n)),
                bend: [0, 1].map(|j| (1. - t) * a.bend[j] + t * b.bend[j]),
            }
        });
        Some(Station {
            e,
            v: unit(mix(p.v, q.v)),
            sides,
        })
    }

    /// Where `off` along the edge comes to nothing, from point `from` on, and
    /// what it gives there.
    fn find<T>(&self, from: usize, off: impl Fn(&Station) -> Option<(f64, T)>) -> Option<T> {
        let value = |u: f64| -> Option<(f64, T)> { off(&self.station(u)?) };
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
            let Side {
                n,
                bend: [bend, twist],
            } = s.sides[k];
            let f = away(n, s.v, s.sides[1 - k].n);
            let p = sub(c, s.e);
            let (x, z, y) = (dot(p, f), dot(p, n), dot(p, s.v));
            // From the arc's centre, 1 / bend out: (|bend p - n| - 1) / bend.
            let to = [-bend * x, 1. - bend * z];
            let l = to[0].hypot(to[1]);
            // Not where the point lies as deep as the face's own rounding.
            if l < 0.1 {
                return None;
            }
            let depth = ((x * x + z * z) * bend - 2. * z) / (l + 1.);
            let [a, b] = to.map(|t| t / l);
            let foot = x + depth * a;
            // The face's normal at the foot, leaning along the edge there.
            let out = add(add(scale(f, a), scale(n, b)), scale(s.v, -twist * foot * b));
            let lean = norm(out);
            let distance = depth * lean;
            let to = scale(out, 1. / lean);
            Some((y - twist * foot * depth * b, Foot { distance, to }))
        })
    }

    /// Of `c`, on the line `leg` along face `k`: how far, and the way to it.
    fn line(&self, k: usize, leg: f64, c: Vec3, from: usize) -> Option<Foot> {
        self.find(from, |s| {
            let Side {
                n,
                bend: [bend, twist],
            } = s.sides[k];
            let f = away(n, s.v, s.sides[1 - k].n);
            let q = add(s.e, add(scale(f, leg), scale(n, bend * leg * leg / 2.)));
            let to = sub(q, c);
            let distance = norm(to);
            let way = add(s.v, scale(n, twist * leg));
            Some((
                -dot(to, way),
                Foot {
                    distance,
                    to: scale(to, 1. / distance),
                },
            ))
        })
    }

    /// The ball of radius `r` at point `i`.
    pub fn ball(&self, i: usize, r: f64, hold: Hold) -> Result<Rolled, &'static str> {
        let s = self.at[i].ok_or(SIZE)?;
        let [n1, n2] = s.sides.map(|side| side.n);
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
            let [p, q] = feet(c).ok_or(SIZE)?;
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
        let [p, q] = feet(c).ok_or(SIZE)?;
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
