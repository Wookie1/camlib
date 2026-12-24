//! What passes emptied, told in another setup's coordinates (#736).
//!
//! A record of a pass is a path in the plane square to the tool, a radius and
//! heights along the tool. Two setups that look along the same axis differ by
//! a turn in that plane and a shift, which keep all three: so what one of them
//! emptied is a record of the same kind in the other, its points moved. (Seen
//! from any other side it is none: the solid's cells tell what is left of it.)
//!
//! Moving rounds the points, and two frames worked out apart agree on the axis
//! only as nearly as their numbers do. Both together are held under
//! [`last_digits`] of the coordinates, about 1e-12 mm, as `engagement::cover`
//! compares places, or the record is not moved; and that much is added to the
//! pass's own path error.
use super::{ClearedSweep, Shape, angular, cover::ClearedPass, cover::last_digits, distance};
use crate::{
    Point,
    motion::{Vec3, WorkFrame},
};
use std::f64::consts::TAU;

/// The most any entry of the turn between two frames may be off a turn about
/// the tool axis. A point `p` is then off by at most `sqrt(6) * 12 eps * |p|`
/// in plan (three terms in each of two coordinates), `|p| <= sqrt(3)` times
/// its largest coordinate: 51 of the 64 eps that `last_digits` allows.
const SAME_AXIS: f64 = 12. * f64::EPSILON;

/// The way from one frame's coordinates to those of another that looks along
/// the same axis.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved {
    cos: f64,
    sin: f64,
    shift: Vec3,
}

impl Moved {
    /// None when the two do not look the same way.
    pub(crate) fn between(from: &WorkFrame, to: &WorkFrame) -> Option<Self> {
        let dot = |a: Vec3, b: Vec3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let rows = [to.x, to.y, to.z].map(|r| [from.x, from.y, from.z].map(|c| dot(r, c)));
        let (cos, sin) = (rows[0][0], rows[1][0]);
        let turn = [[cos, -sin, 0.], [sin, cos, 0.], [0., 0., 1.]];
        let same = rows
            .iter()
            .flatten()
            .zip(turn.iter().flatten())
            .all(|(a, b)| (a - b).abs() <= SAME_AXIS)
            && (cos.hypot(sin) - 1.).abs() <= SAME_AXIS;
        let apart: Vec3 = std::array::from_fn(|k| from.origin_mm[k] - to.origin_mm[k]);
        same.then(|| Self {
            cos,
            sin,
            shift: [to.x, to.y, to.z].map(|axis| dot(axis, apart)),
        })
    }
    fn point(&self, p: Point) -> Point {
        [
            self.cos * p[0] - self.sin * p[1] + self.shift[0],
            self.sin * p[0] + self.cos * p[1] + self.shift[1],
        ]
    }
    fn height(&self, z: f64) -> f64 {
        z + self.shift[2]
    }
    /// What the move may have put a place off by, for a record that reaches
    /// over `bounds` at the heights `z`.
    fn error(&self, bounds: [Point; 2], z: [f64; 2]) -> f64 {
        let reach = bounds
            .iter()
            .flatten()
            .chain(&z)
            .chain(&self.shift)
            .fold(0., |a: f64, v| a.max(v.abs()));
        last_digits(reach)
    }
}

impl Shape {
    fn moved(&self, by: &Moved) -> Option<Self> {
        match *self {
            Shape::Line { a, b, .. } => {
                let (a, b) = (by.point(a), by.point(b));
                let d = [b[0] - a[0], b[1] - a[1]];
                let length = d[0].hypot(d[1]);
                (length > 0.).then(|| Shape::Line {
                    a,
                    b,
                    unit: [d[0] / length, d[1] / length],
                    length,
                })
            }
            Shape::Arc { a, b, c, sweep, .. } => {
                let (a, b, c) = (by.point(a), by.point(b), by.point(c));
                Some(Shape::Arc {
                    a,
                    b,
                    c,
                    radius: distance(a, c),
                    angle: (a[1] - c[1]).atan2(a[0] - c[0]),
                    sweep,
                })
            }
        }
    }
}

impl ClearedSweep {
    /// This pass in the other frame's coordinates; `tolerance_mm` is the one
    /// it was committed with.
    pub(crate) fn moved(&self, by: &Moved, tolerance_mm: f64) -> Option<Self> {
        let error = by.error(self.bounds, [self.floor; 2]);
        let shape = self.shape.moved(by)?;
        let [low, high] = self.bounds;
        let corners = [low, [high[0], low[1]], high, [low[0], high[1]]].map(|p| by.point(p));
        let edge = |k: usize, pick: fn(f64, f64) -> f64| {
            corners[1..]
                .iter()
                .fold(corners[0][k], |v, p| pick(v, p[k]))
        };
        let moved = Self {
            sector: match shape {
                Shape::Arc { angle, sweep, .. } if sweep.abs() < TAU => {
                    Some(angular::ArcSector::new(angle, sweep))
                }
                _ => None,
            },
            shape,
            floor: by.height(self.floor),
            radius: self.radius,
            error: self.error + error,
            bounds: [
                std::array::from_fn(|k| edge(k, f64::min) - error),
                std::array::from_fn(|k| edge(k, f64::max) + error),
            ],
        };
        // (An arc whose end lay off its circle by all of the tolerance may be
        // off by a digit more now: no checkpoint would take it back.)
        let (tag, words) = moved.encode();
        Self::decode(tag, words, tolerance_mm).ok()
    }
}

impl ClearedPass {
    /// This pass in the other frame's coordinates.
    pub(crate) fn moved(&self, by: &Moved) -> Option<Self> {
        let error = by.error(self.bounds(), self.heights());
        let (a, b, arc) = match self.shape().moved(by)? {
            Shape::Line { a, b, .. } => (a, b, None),
            Shape::Arc { a, b, c, sweep, .. } => (a, b, Some((c, sweep))),
        };
        Self::new(
            a,
            b,
            arc,
            self.heights().map(|z| by.height(z)),
            self.radius(),
            self.error() + error,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{Curve, Motion, MoveKind, Plane};

    /// A frame along the axis tilted `tilt` about X, turned `turn` about it.
    fn frame(tilt: f64, turn: f64, origin_mm: Vec3) -> WorkFrame {
        let ((st, ct), (s, c)) = (tilt.sin_cos(), turn.sin_cos());
        let (u, v) = ([1., 0., 0.], [0., ct, st]);
        let mix = |a: f64, b: f64| std::array::from_fn(|k| a * u[k] + b * v[k]);
        WorkFrame {
            origin_mm,
            x: mix(c, s),
            y: mix(-s, c),
            z: [0., -st, ct],
        }
    }
    fn seen(to: &WorkFrame, p: Vec3) -> Vec3 {
        let q: Vec3 = std::array::from_fn(|k| p[k] - to.origin_mm[k]);
        [to.x, to.y, to.z].map(|a| a[0] * q[0] + a[1] * q[1] + a[2] * q[2])
    }
    fn cut(curve: Curve) -> Motion {
        Motion {
            id: 1,
            operation: "p".into(),
            tool: "t".into(),
            kind: MoveKind::Cut,
            curve,
            feed_mm_min: Some(600.),
            axis: crate::motion::AxisLaw::Fixed,
        }
    }
    fn moved_curve(curve: &Curve, from: &WorkFrame, to: &WorkFrame) -> Curve {
        // (A level curve stays one to the last bit, as a planner writes it.)
        let level = curve.start()[2] == curve.end()[2];
        let z = seen(to, from.to_design(curve.start()))[2];
        let at = |p: Vec3| {
            let q = seen(to, from.to_design(p));
            if level { [q[0], q[1], z] } else { q }
        };
        match *curve {
            Curve::Line { start, end } => Curve::Line {
                start: at(start),
                end: at(end),
            },
            Curve::Arc {
                start,
                end,
                center,
                sweep_rad,
                plane,
            } => Curve::Arc {
                start: at(start),
                end: at(end),
                center: at(center),
                sweep_rad,
                plane,
            },
            _ => unreachable!(),
        }
    }

    #[test]
    fn a_moved_pass_is_the_pass_cut_there() {
        let from = frame(0.5, 0.3, [3., -7., 11.]);
        let arc = |z: f64| Curve::Arc {
            start: [10., 0., z],
            end: [0., 10., z],
            center: [0., 0., z],
            sweep_rad: std::f64::consts::FRAC_PI_2,
            plane: Plane::Xy,
        };
        let line = Curve::Line {
            start: [-20., 4., 6.],
            end: [31., -9., 6.],
        };
        let slope = Curve::Line {
            start: [-20., 4., 6.],
            end: [31., -9., 2.],
        };
        for to in [
            frame(0.5, 0.3, [40., 1., -2.]),
            frame(0.5, 0.3 + TAU, [3., -7., 11.]),
            frame(0.5, -2.1, [-13., 5., 0.]),
        ] {
            let by = Moved::between(&from, &to).unwrap();
            for curve in [arc(5.), line.clone()] {
                let made = ClearedSweep::from_motion(&cut(curve.clone()), 4., 1e-3).unwrap();
                let there = moved_curve(&curve, &from, &to);
                let own = ClearedSweep::from_motion(&cut(there), 4., 1e-3).unwrap();
                let moved = made.moved(&by, 1e-3).unwrap();
                let (a, b) = (moved.encode(), own.encode());
                assert_eq!(a.0, b.0);
                // (The words but the box, which only has to hold the other.)
                for (k, (x, y)) in a.1.iter().zip(b.1).enumerate() {
                    if !(3..7).contains(&k) {
                        assert!((x - y).abs() < 1e-11, "{k}: {x} {y}");
                    }
                }
                assert!((0..2).all(|k| moved.bounds[0][k] <= own.bounds[0][k] + 1e-11));
                assert!((0..2).all(|k| moved.bounds[1][k] >= own.bounds[1][k] - 1e-11));
                assert!(moved.error > made.error && moved.error < made.error + 1e-11);
            }
            for curve in [arc(5.), slope.clone()] {
                let made = ClearedPass::from_motion(&cut(curve.clone()), 4., 1.5, 1e-3).unwrap();
                let there = moved_curve(&curve, &from, &to);
                let own = ClearedPass::from_motion(&cut(there), 4., 1.5, 1e-3).unwrap();
                let (a, b) = (made.moved(&by).unwrap().encode(), own.encode());
                assert_eq!(a.0, b.0);
                assert!(a.1.iter().zip(b.1).all(|(x, y)| (x - y).abs() < 1e-11));
            }
        }
    }

    #[test]
    fn only_a_frame_along_the_same_axis_is_one() {
        let from = frame(0.5, 0.3, [0.; 3]);
        assert!(Moved::between(&from, &from).is_some());
        for tilt in [
            0.5 + 1e-13,
            0.5 - 1e-9,
            0.7,
            -0.5,
            0.5 + std::f64::consts::PI,
        ] {
            assert!(Moved::between(&from, &frame(tilt, 0.3, [0.; 3])).is_none());
        }
    }
}
