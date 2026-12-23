//! What a ball of the part's surface bears on, as a plane the part lies
//! behind (#39).
//!
//! `segment_clear` asks whether any facet's downward prism comes within the
//! ball's radius of a segment. A pass keeps the ball a few micrometres off the
//! part, so the facets under it are all close, and the query's own boxes and
//! facet groups cannot tell most of them from contact: each then costs up to
//! seven segment-to-triangle distances. The caller knows more: it has just
//! found where the ball rests at the segment's middle. The plane through that
//! point square to the ball's radius there has the segment a radius and a
//! little in front of it, and on a flat or convex part it has everything else
//! behind it. One dot product a node then settles whole subtrees.
//!
//! Nothing here is taken on trust. A plane is only a direction to look along:
//! for any normal that does not point down, the most a prism (or a box of
//! prisms) reaches along it is found from its own corners, the least the
//! segment reaches from its two ends, and where the gap between them is more
//! than the radius the two are more than the radius apart (Cauchy-Schwarz).
//! That holds for the segment and the facets of this query, wherever the plane
//! came from; on a hollow, where facets stand in front of the plane, they are
//! measured as before.
//!
//! The answer is also the one the distances would have given, not only a true
//! one. The gap must exceed the radius by `WIDE` of the coordinates' size, and
//! a facet is only passed over where the distances to its prism are right to
//! well within that: needle-shaped facets and walls (`SLENDER`), whose
//! computed distances may be off by more, are always measured.
use super::*;

/// The part of the coordinates' size a gap must exceed the radius by: 2.3e-10,
/// 2.3e-8 mm at 100 mm.
const WIDE: f64 = (1u64 << 20) as f64 * f64::EPSILON;
/// The most a facet's (or wall's) longest side squared may be of its area for
/// its computed distances to be trusted to `WIDE`. The direction of a facet's
/// normal is right to about eps times this ratio, and a distance to its plane
/// is off by that times the facet's size: 2.2e-11 of it.
const SLENDER: f64 = 1e5;

/// Where a ball bears on the part: the facet, the point on it, and the
/// direction from there to the ball's centre.
#[derive(Clone, Copy)]
pub(crate) struct Bearing {
    pub(super) facet: usize,
    normal: Vec3,
    origin: Vec3,
}
impl Contact {
    /// The bearing of a ball at rest at `xy`; None on the machining base.
    pub(crate) fn bearing(&self, xy: [f64; 2]) -> Option<Bearing> {
        let (Support::Face { point, .. } | Support::Point(point)) = self.support else {
            return None;
        };
        let radius = sub([xy[0], xy[1], self.center_z], point);
        let length = dot(radius, radius).sqrt();
        // Any normal that does not point down will do (see above), so the
        // rounding of this one costs nothing.
        (length > 0. && radius[2] >= 0. && self.facet != NO_FACET).then(|| Bearing {
            facet: self.facet,
            normal: mul(radius, 1. / length),
            origin: point,
        })
    }
}

/// What the planes need to know of the facets, by their index and by node.
pub(super) struct Bearings {
    /// The most the facet's corners reach along its own normal from its first
    /// corner (rounding, not 0); infinite for a facet that must be measured.
    reach: Vec<f64>,
    /// Whether no facet under the node must be measured.
    even: Vec<bool>,
}
impl Bearings {
    /// Whether a facet's prism is always measured (`SLENDER`).
    pub(super) fn measured(&self, facet: usize) -> bool {
        self.reach[facet].is_infinite()
    }
}
fn slender(p: [Vec3; 3], floor: f64) -> bool {
    let sides = [sub(p[1], p[0]), sub(p[2], p[1]), sub(p[0], p[2])];
    let longest = sides.iter().map(|s| dot(*s, *s)).fold(0., f64::max);
    let n = cross(sides[0], sides[1]);
    let area = dot(n, n).sqrt();
    if longest.is_nan() || area.is_nan() || longest > SLENDER * area {
        return true;
    }
    // The wall under each side: two triangles as wide as the side is in plan
    // and as high as its ends stand above the floor. One of no width or no
    // height at all has no area and is not measured (`prism_blocks`).
    (0..3).any(|k| {
        let width = (sides[k][0] * sides[k][0] + sides[k][1] * sides[k][1]).sqrt();
        [p[k], p[(k + 1) % 3]].iter().any(|q| {
            let height = q[2] - floor;
            width != 0. && height != 0. && {
                let (low, high) = (width.min(height), width.max(height));
                high.is_nan() || low.is_nan() || high > SLENDER * low
            }
        })
    })
}
impl PreparedSurface {
    /// Let `segment_clear_over` use planes. Once for a surface, before the
    /// many queries of a finishing plan; without it the queries give the same
    /// answers by measuring more facets.
    pub(crate) fn prepare_bearings(&self, cancel: &impl CancelSignal) -> Result<(), String> {
        if self.bearings.get().is_some() {
            return Ok(());
        }
        let bytes = self.triangles.len() * std::mem::size_of::<f64>() + self.nodes.len();
        crate::resources::check_memory(bytes as u128, "surface bearings")?;
        let mut reach = Vec::with_capacity(self.triangles.len());
        for (i, t) in self.triangles.iter().enumerate() {
            if i % 1024 == 0 && cancel.is_cancelled() {
                return Err("surface preparation cancelled".into());
            }
            reach.push(if slender(t.p, self.floor) {
                f64::INFINITY
            } else {
                t.p.iter()
                    .map(|q| dot(sub(*q, t.p[0]), t.normal))
                    .fold(0., f64::max)
            });
        }
        // A node's children come after it (`build`).
        let mut even = vec![false; self.nodes.len()];
        for (i, node) in self.nodes.iter().enumerate().rev() {
            even[i] = match node.children {
                Some([a, b]) => even[a] && even[b],
                None => reach[node.range.clone()].iter().all(|r| r.is_finite()),
            };
        }
        // Two threads that prepare it at once find the same.
        let _ = self.bearings.set(Bearings { reach, even });
        Ok(())
    }
}

/// A segment and radius as `segment_clear_over` asks about them.
pub(super) struct SegmentQuery<'a> {
    /// Its ends and its middle.
    pub(super) points: [Vec3; 3],
    pub(super) radius: f64,
    pub(super) low: Vec3,
    pub(super) high: Vec3,
    facets: Option<&'a Bearings>,
    plane: Option<Plane>,
    /// The size of the numbers in the query, for `WIDE`.
    scale: f64,
}
/// The bearing's plane and the query's place in front of it.
struct Plane {
    normal: Vec3,
    origin: Vec3,
    /// What a prism may reach along the normal and still be farther than the
    /// radius from the segment, but for the rounding (`SegmentQuery::behind`).
    limit: f64,
    scale: f64,
}
fn size(p: Vec3) -> f64 {
    p[0].abs() + p[1].abs() + p[2].abs()
}
impl<'a> SegmentQuery<'a> {
    pub(super) fn new(
        a: Vec3,
        b: Vec3,
        radius: f64,
        facets: Option<&'a Bearings>,
        bearing: Option<Bearing>,
    ) -> Self {
        let scale = 1. + radius + size(a) + size(b);
        Self {
            points: [a, b, mul(add(a, b), 0.5)],
            radius,
            low: std::array::from_fn(|i| a[i].min(b[i])),
            high: std::array::from_fn(|i| a[i].max(b[i])),
            facets,
            plane: bearing.map(|bearing| {
                let (normal, origin) = (bearing.normal, bearing.origin);
                Plane {
                    normal,
                    origin,
                    limit: dot(sub(a, origin), normal).min(dot(sub(b, origin), normal))
                        - radius * dot(normal, normal).sqrt(),
                    scale: scale + size(origin),
                }
            }),
            scale,
        }
    }
    /// Whether everything under node `i` lies behind the bearing's plane, far
    /// enough that the segment is clear of it.
    pub(super) fn leaves_node_behind(&self, i: usize, node: &Node) -> bool {
        let (Some(facets), Some(plane)) = (self.facets, &self.plane) else {
            return false;
        };
        if !facets.even[i] {
            return false;
        }
        // The corner of the box farthest along the normal. The normal does
        // not point down, so it is a corner of the top: the prisms' depth
        // below it, down to the floor, reaches no farther.
        let corner: Vec3 = std::array::from_fn(|k| {
            if k == 2 || plane.normal[k] >= 0. {
                node.max[k]
            } else {
                node.min[k]
            }
        });
        let most = dot(sub(corner, plane.origin), plane.normal);
        most + WIDE * (plane.scale + size(corner)) < plane.limit
    }
    /// Whether facet `ti`'s prism lies far enough behind its own plane, or
    /// behind the bearing's, that the segment is clear of it.
    pub(super) fn leaves_facet_behind(&self, ti: usize, t: &Triangle) -> bool {
        let Some(facets) = self.facets else {
            return false;
        };
        let reach = facets.reach[ti];
        if !reach.is_finite() {
            return false;
        }
        let corners = size(t.p[0]) + size(t.p[1]) + size(t.p[2]);
        let [a, b, _] = self.points;
        let least = dot(sub(a, t.p[0]), t.normal).min(dot(sub(b, t.p[0]), t.normal));
        // `Triangle::normal` is a unit vector to a few units in the last
        // place, which `WIDE` holds.
        if least - reach > self.radius + WIDE * (self.scale + corners) {
            return true;
        }
        self.plane.as_ref().is_some_and(|plane| {
            let most =
                t.p.iter()
                    .map(|q| dot(sub(*q, plane.origin), plane.normal))
                    .fold(f64::NEG_INFINITY, f64::max);
            most + WIDE * (plane.scale + corners) < plane.limit
        })
    }
}
