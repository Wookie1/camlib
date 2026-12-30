//! Machining with the tool's axis turning during the cut (#6;
//! `docs/multi-axis.md` section 8).
//!
//! * [`contact`]: contact points on a triangle mesh with smooth normals and
//!   curvature, the cutter's fit there and the stepover that follows from it.
//! * [`field`]: what the tool's axis is at each contact, and the least tilt
//!   that keeps the assembly off the part.
//! * [`smooth`]: the axes along a pass smoothed under the rotary joints'
//!   limits, or by how fast the axis turns along the path.
//! * [`passes`]: the contact paths: parallel rows, constant stepover, morph
//!   and given curves.
//! * [`finish`]: the finishing operation and its plan.
//! * [`contour`]: an edge or a curve followed on the part.
//! * [`groove`]: a groove cut along a curve with a pointed cutter.
//! * [`swarf`]: ruled walls cut with the side of the cutter.
use crate::motion::Vec3;

pub mod bodies;
pub mod contact;
pub mod contour;
pub mod field;
pub mod finish;
pub mod groove;
pub mod passes;
pub mod smooth;
mod stock_view;
pub mod swarf;

pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
/// `a + k b`.
pub(crate) fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
pub(crate) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    along(a, b, -1.)
}
pub(crate) fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
pub(crate) fn distance(a: Vec3, b: Vec3) -> f64 {
    norm(sub(a, b))
}
pub(crate) fn unit(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    // Below this a difference of two unit vectors is their rounding.
    (n.is_finite() && n > 1e-14).then(|| a.map(|v| v / n))
}
pub(crate) fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}
/// The part of `v` square to the unit vector `n`, made a unit vector.
pub(crate) fn tangent(v: Vec3, n: Vec3) -> Option<Vec3> {
    unit(along(v, n, -dot(v, n)))
}
/// The direction square to `n` a `share` of the way round from `a` to `b`,
/// both square to it. Where they are opposite, no way round is shorter: the
/// one that starts to the left of `a`, seen from the head of `n`.
pub(crate) fn round(a: Vec3, b: Vec3, n: Vec3, share: f64) -> Vec3 {
    if dot(a, b) > OPPOSITE {
        return lerp(a, b, share);
    }
    let left = cross(n, a);
    let (sin, cos) = metallic::sincos(share * std::f64::consts::PI);
    std::array::from_fn(|i| cos * a[i] + sin * left[i])
}
/// Two unit vectors with a dot product below this (174 degrees apart) are
/// opposite: a sum of them is mostly their errors.
pub(crate) const OPPOSITE: f64 = -0.995;
/// Any unit vector square to the unit vector `n`, always the same one.
pub(crate) fn square_to(n: Vec3) -> Vec3 {
    let least = (0..3)
        .min_by(|&i, &j| n[i].abs().total_cmp(&n[j].abs()))
        .unwrap_or(0);
    let mut e = [0.; 3];
    e[least] = 1.;
    // The least component of a unit vector is at most 1/sqrt(3).
    tangent(e, n).unwrap_or(e)
}
/// `from` turned the shortest way toward `to` by `share` of the angle
/// between them (both unit vectors).
pub(crate) fn turned(from: Vec3, to: Vec3, share: f64) -> Vec3 {
    let angle = crate::kinematics::angle_between(from, to);
    match unit(cross(from, to)) {
        Some(about) => {
            let v = crate::kinematics::rotate(about, share * angle, from);
            unit(v).unwrap_or(from)
        }
        None => from,
    }
}
