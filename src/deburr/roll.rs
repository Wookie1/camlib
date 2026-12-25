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
//! A face beside the edge is known at each of its points: its normal n, and how
//! it bends across the edge, along it and between the two. Between two points
//! everything is taken in between, the edge itself as a cubic with its
//! directions there. The foot of c lies where c has no way left to go along the
//! edge, as a rule not at the section's own point on a sloped edge.
//!
//! Away from the edge's point the face is an arc, but where edges join (a slot's
//! side runs into its round end) its bend jumps, on a line through the joint
//! that need not run square to the edge: on a slope the way down the wall
//! crosses it. Both faces there have the same tangent plane along that line, so
//! what the bend jumps by is all square to it: the jump, as a matrix, is
//! J m m^T, and past the line the face rises by J (m . p)^2 / 2 more.
use super::edges::{JOINT, SIZE, add, cross, dot, norm, scale, sub, unit};
use crate::motion::Vec3;

/// How far the ball's way may turn from a point to the next beside a joint
/// (radians), as `deburr_edges` has it along an edge.
const TURNED: f64 = 0.05;

/// A face at a point of the edge: its outward normal, and its curvature across
/// the edge, its twist and its curvature along it (see `DeburrEdge::face_bends`).
#[derive(Clone, Copy)]
pub(super) struct Side {
    pub n: Vec3,
    pub bend: [f64; 3],
}

/// The edge at one of its points.
#[derive(Clone, Copy)]
struct Station {
    e: Vec3,
    /// Along it, from point to point in their order.
    v: Vec3,
    sides: [Side; 2],
    /// How many points along it lies.
    u: f64,
}

/// Where a face's bend jumps: at which point, and there of each face by how much
/// and square to which line (onward).
struct Joint {
    u: f64,
    e: Vec3,
    jump: [(f64, Vec3); 2],
}

/// The edge with its faces, from point to point.
pub(super) struct Ribbon {
    /// Each point with its faces as they are up to there, and from there on.
    at: Vec<Option<[Station; 2]>>,
    joints: Vec<Joint>,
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

/// What a bend jumps by from `a` to `b`: J and m, given f and v.
fn jump(a: [f64; 3], b: [f64; 3], f: Vec3, v: Vec3) -> (f64, Vec3) {
    let [p, q, r] = [0, 1, 2].map(|i| b[i] - a[i]);
    // The larger eigenvalue of [p q; q r], and its vector.
    let (mean, off) = ((p + r) / 2., ((p - r) / 2.).hypot(q));
    let j = if mean < 0. { mean - off } else { mean + off };
    let [x, y] = if (j - p).abs() > (j - r).abs() {
        [q, j - p]
    } else {
        [j - r, q]
    };
    if j.abs() < 1e-9 || y.abs() < 1e-6 * x.hypot(y) {
        return (0., v);
    }
    let m = unit(add(scale(f, x), scale(v, y)));
    (j, scale(m, y.signum()))
}

impl Ribbon {
    /// `faces` at each point, as they are up to there and from there on.
    pub fn new(points: &[Vec3], faces: &[[[Side; 2]; 2]], closed: bool) -> Self {
        let last = points.len() - 1;
        let at: Vec<Option<[Station; 2]>> = (0..=last)
            .map(|i| {
                let (from, to) = match i {
                    0 if closed => (last - 1, 1),
                    i if i == last && closed => (last - 1, 1),
                    i => (i.saturating_sub(1), (i + 1).min(last)),
                };
                let v = cross(faces[i][0][0].n, faces[i][0][1].n);
                let way = dot(v, sub(points[to], points[from])).signum();
                (norm(v) > 1e-6).then(|| {
                    faces[i].map(|sides| Station {
                        e: points[i],
                        v: scale(unit(v), way),
                        // (The twist is for a step along n1 x n2.)
                        sides: sides.map(|s| Side {
                            bend: [s.bend[0], way * s.bend[1], s.bend[2]],
                            ..s
                        }),
                        u: i as f64,
                    })
                })
            })
            .collect();
        let joints = at
            .iter()
            .enumerate()
            .filter(|(i, _)| *i > 0 || closed)
            .filter_map(|(i, s)| {
                let [a, b] = s.as_ref()?;
                let jump = [0, 1].map(|k| {
                    let f = away(a.sides[k].n, a.v, a.sides[1 - k].n);
                    jump(a.sides[k].bend, b.sides[k].bend, f, a.v)
                });
                jump.iter().any(|j| j.0 != 0.).then_some(Joint {
                    u: i as f64,
                    e: a.e,
                    jump,
                })
            })
            // (A closed one's last point is its first.)
            .filter(|j| !closed || j.u < last as f64)
            .collect();
        Self { at, joints, closed }
    }

    /// Points to put between the edge's own, as `(u, e, faces)`: up to `reach`
    /// from a joint, for the ball's way bends there already, before the edge
    /// does and after. As close as the edge's own where it bends that much.
    pub fn between(&self, reach: f64) -> Vec<(f64, Vec3, [Side; 2])> {
        let mut out = vec![];
        for (i, w) in self.at.windows(2).enumerate() {
            let [Some([p, _]), Some([q, _])] = w else {
                continue;
            };
            let long = norm(sub(q.e, p.e));
            // How far on from this step's start, and how close.
            let mut on: Vec<f64> = vec![];
            for j in &self.joints {
                let most = j.jump[0].0.abs().max(j.jump[1].0.abs());
                let step = (TURNED / most).min(reach / 4.);
                let (before, after) = (norm(sub(j.e, q.e)), norm(sub(j.e, p.e)));
                for k in 1..=(reach / step) as usize {
                    // (From the joint along the edge, which is all but straight
                    // over so little of it.)
                    let run = k as f64 * step;
                    if before + long <= after + 1e-9 && run > before {
                        on.push(long - (run - before));
                    } else if after + long <= before + 1e-9 && run > after {
                        on.push(run - after);
                    }
                }
            }
            on.sort_by(f64::total_cmp);
            let mut last = 0.;
            for run in on {
                // (Not next to another.)
                if run - last > 0.02 && long - run > 0.02 {
                    last = run;
                    let u = i as f64 + run / long;
                    out.extend(self.station(u).map(|s| {
                        let way = dot(cross(s.sides[0].n, s.sides[1].n), s.v).signum();
                        let sides = s.sides.map(|f| Side {
                            bend: [f.bend[0], way * f.bend[1], f.bend[2]],
                            ..f
                        });
                        (u, s.e, sides)
                    }));
                }
            }
        }
        out
    }

    /// Which way the edge runs at point `i`.
    pub fn along(&self, i: usize) -> Option<Vec3> {
        self.at[i].map(|s| s[0].v)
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
            u,
            ..s
        };
        let (p, q) = match (self.at[i], self.at[i + 1]) {
            (Some([_, p]), Some([q, _])) => (p, q),
            // (A millimetre a point, on from where it is known.)
            (Some([_, p]), None) => return Some(on(p, t)),
            (None, Some([q, _])) => return Some(on(q, t - 1.)),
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
                bend: mix(a.bend, b.bend),
            }
        });
        Some(Station {
            e,
            v: unit(mix(p.v, q.v)),
            sides,
            u,
        })
    }

    /// Face `k` at `x` along `f` away from the edge at `s`: its height over its
    /// plane there, how fast that grows along `f` and along the edge, and how
    /// fast its growth along `f` does. None past the arc's own side.
    fn height(&self, s: &Station, k: usize, f: Vec3, x: f64) -> Option<[f64; 4]> {
        let [across, twist, _] = s.sides[k].bend;
        let left = 1. - (across * x).powi(2);
        if left < 0.01 {
            return None;
        }
        let root = left.sqrt();
        let mut h = [
            across * x * x / (1. + root),
            across * x / root,
            twist * x,
            across / (left * root),
        ];
        for j in &self.joints {
            let (jump, m) = j.jump[k];
            let from = sub(s.e, j.e);
            if jump == 0. || norm(from) > 3. * x.abs() {
                continue;
            }
            // Which side of it the edge is on here, round a closed one the
            // nearer way.
            let mut on = s.u - j.u;
            if self.closed {
                let all = (self.at.len() - 1) as f64;
                on -= all * (on / all).round();
            }
            let onward = on >= 0.;
            let past = dot(m, from) + x * dot(m, f);
            // Past the line there is the jump more, or this side of it less.
            let (by, jump_by) = if onward { (-past, -jump) } else { (past, jump) };
            if by > 0. {
                h[0] += jump_by * by * by / 2.;
                h[1] += jump * by * dot(m, f);
                h[2] += jump * by * dot(m, s.v);
                h[3] += jump_by * dot(m, f).powi(2);
            }
        }
        Some(h)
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
            let n = s.sides[k].n;
            let f = away(n, s.v, s.sides[1 - k].n);
            let p = sub(c, s.e);
            let (to, z, y) = (dot(p, f), dot(p, n), dot(p, s.v));
            let mut x = to;
            for _ in 0..50 {
                let [h, slope, _, turn] = self.height(s, k, f, x)?;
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
            let [h, slope, along, _] = self.height(s, k, f, x)?;
            let out = add(n, add(scale(f, -slope), scale(s.v, -along)));
            let distance = (h - z).signum() * (x - to).hypot(h - z).hypot(y);
            let foot = Foot {
                distance,
                to: unit(out),
            };
            Some((y - (h - z) * along, foot))
        })
    }

    /// Of `c`, on the line `leg` along face `k`: how far, and the way to it.
    fn line(&self, k: usize, leg: f64, c: Vec3, from: usize) -> Option<Foot> {
        self.find(from, |s| {
            let n = s.sides[k].n;
            let f = away(n, s.v, s.sides[1 - k].n);
            let [h, _, along, _] = self.height(s, k, f, leg)?;
            let to = sub(add(s.e, add(scale(f, leg), scale(n, h))), c);
            let distance = norm(to);
            let way = add(s.v, scale(n, along));
            let foot = Foot {
                distance,
                to: scale(to, 1. / distance),
            };
            Some((-dot(to, way), foot))
        })
    }

    /// The ball of radius `r` at point `i`.
    pub fn ball(&self, i: usize, r: f64, hold: Hold) -> Result<Rolled, &'static str> {
        let s = self.at[i].ok_or(SIZE)?[0];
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
