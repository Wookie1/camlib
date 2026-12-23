//! The side of a cutter that cuts a wall, as balls, and where the cutter
//! stands to touch a ruling with it (`docs/multi-axis.md` 8.6).
//!
//! A cylinder is the envelope of the balls of its radius centred on its
//! axis; a cone of half-angle `g` that of balls whose radius grows by
//! `sin g` per unit of the axis. Every distance here is one to such balls.
use super::{add, along, cross, dot, norm, sub, unit};
use crate::{
    kinematics::{Pose, rotate},
    motion::Vec3,
    tool::{CutterShape, PreparedCutter, ProfilePiece},
};

/// Balls on the tool's axis whose centres run from height `h[0]` to `h[1]`
/// over the tip and whose radii run evenly from `r[0]` to `r[1]`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Chain {
    pub h: [f64; 2],
    pub r: [f64; 2],
    /// How much the radius grows per unit of the axis: the sine of the
    /// flank's half-angle.
    pub sin: f64,
}
impl Chain {
    pub fn radius(&self, h: f64) -> f64 {
        self.r[0] + (h - self.h[0]) * self.sin
    }
    /// The height of the ball nearest a point `up` along the axis and
    /// `radial` from it, the chain taken as endless.
    pub fn free_height(&self, up: f64, radial: f64) -> f64 {
        up + radial * self.sin / (1. - self.sin * self.sin).sqrt()
    }
}

/// The straight stretch of the cutter's profile a wall is cut with.
#[derive(Clone, Copy, Debug)]
pub(super) struct Flank {
    /// Heights over the tip of its lower and upper end.
    pub y: [f64; 2],
    /// The cutter's radius at its lower end.
    pub radius: f64,
    pub sin: f64,
    pub cos: f64,
    /// Its balls, larger by the allowance.
    pub chain: Chain,
}
impl Flank {
    pub fn radius_at(&self, y: f64) -> f64 {
        self.radius + (y - self.y[0]) * self.sin / self.cos
    }
    /// The ball that touches the flank at height `y`: its centre's height
    /// and its radius (the allowance included).
    pub fn ball(&self, y: f64) -> (f64, f64) {
        let h = y + self.radius_at(y) * self.sin / self.cos;
        (h, self.chain.radius(h))
    }
    /// How much of a ruling it covers.
    pub fn slant(&self) -> f64 {
        (self.y[1] - self.y[0]) / self.cos
    }
}

/// How the cutter's height along a ruling is held.
#[derive(Clone, Copy, Debug)]
pub(super) enum Hold {
    /// The seat's point touches the flank at this height over the tip.
    Height(f64),
    /// The cutter's lowest point is `clearance` over the plane through
    /// `point` square to `normal`.
    Floor {
        point: Vec3,
        normal: Vec3,
        clearance: f64,
    },
}

/// One ruling the cutter is set on: the middle of the stretch being cut, the
/// ruling's direction toward the spindle, the wall's normal out of the
/// material there.
#[derive(Clone, Copy, Debug)]
pub(super) struct Seat {
    pub point: Vec3,
    pub up: Vec3,
    pub normal: Vec3,
    pub hold: Hold,
}

/// A cutter seen from a wall.
pub(super) struct Body {
    pub flank: Flank,
    /// Balls that together hold the whole cutting part.
    pub chains: Vec<Chain>,
    pieces: Vec<ProfilePiece>,
    pub allowance: f64,
}

impl Body {
    pub fn of(cutter: &PreparedCutter, allowance: f64) -> Result<Self, String> {
        let definition = cutter.definition();
        let refuse = |why: &str| Err(format!("cutter {}: {why}", definition.id));
        match definition.shape {
            // For each of these the balls of its straight flanks and of its
            // ball tip hold the whole cutting part. A disc of the cutter at a
            // height the flank has is a section of the ball that touches the
            // flank there. A flat end is a section of the lowest ball; so is
            // the corner of a bull-nose, whose points are at most
            // (R - c) + c = R from the axis at the corner's own height.
            CutterShape::Flat
            | CutterShape::Ball
            | CutterShape::Bull { .. }
            | CutterShape::Chamfer { .. }
            | CutterShape::TaperedBall { .. } => {}
            CutterShape::Barrel { .. } => {
                return refuse(
                    "a barrel cutter has a curved flank, which touches a ruling at one point; a wall is cut in one pass with a straight one: use a cylindrical, bull-nose, tapered or tapered-ball end mill",
                );
            }
            _ => {
                return refuse(
                    "a wall is cut with the side of a flat, bull-nose, ball, tapered or tapered-ball end mill",
                );
            }
        }
        let pieces = cutter.profile_pieces();
        let mut chains = vec![];
        let mut flank: Option<Flank> = None;
        for piece in &pieces {
            match *piece {
                ProfilePiece::Cone { from, to } if to[1] - from[1] > 1e-9 && to[0] >= from[0] => {
                    let slope = (to[0] - from[0]) / (to[1] - from[1]);
                    let cos = 1. / (1. + slope * slope).sqrt();
                    let sin = slope * cos;
                    let ball = |p: [f64; 2]| (p[1] + p[0] * slope, p[0] / cos + allowance);
                    let (low, high) = (ball(from), ball(to));
                    let chain = Chain {
                        h: [low.0, high.0],
                        r: [low.1, high.1],
                        sin,
                    };
                    chains.push(chain);
                    let found = Flank {
                        y: [from[1], to[1]],
                        radius: from[0],
                        sin,
                        cos,
                        chain,
                    };
                    // A tapered cutter cuts a wall with its taper, not with
                    // the straight stretch over it.
                    let better = flank.is_none_or(|had: Flank| {
                        (found.sin > 1e-9, found.slant()) > (had.sin > 1e-9, had.slant())
                    });
                    if better {
                        flank = Some(found);
                    }
                }
                ProfilePiece::Arc { center, radius, .. }
                    if center[0].abs() < 1e-9 && radius > 0. =>
                {
                    chains.push(Chain {
                        h: [center[1]; 2],
                        r: [radius + allowance; 2],
                        sin: 0.,
                    });
                }
                _ => {}
            }
        }
        let Some(flank) = flank else {
            return refuse(
                "it has no straight flank to cut a wall with; use one whose cutting length reaches above its tip",
            );
        };
        Ok(Self {
            flank,
            chains,
            pieces,
            allowance,
        })
    }

    /// Where the cutter's lowest point is over its tip, along a direction
    /// that makes the angle of cosine `cos` with the axis: at or below it.
    fn low(&self, cos: f64) -> f64 {
        let sin = (1. - cos * cos).max(0.).sqrt();
        let at = |p: [f64; 2]| p[1] * cos - p[0] * sin;
        self.pieces.iter().fold(0., |low: f64, piece| {
            low.min(match *piece {
                ProfilePiece::Arc { center, radius, .. } => at(center) - radius,
                ProfilePiece::Cone { from, to } => at(from).min(at(to)),
            })
        })
    }

    /// The cutter on a seat: moved out by `x[0]` mm, its ruling turned by
    /// `x[1]` rad about the wall's normal, then by `x[2]` rad in the plane of
    /// the normal and the ruling, both about the point it touches.
    pub fn pose(&self, seat: &Seat, x: [f64; 3]) -> Pose {
        let f = &self.flank;
        let (up, normal) = turned(seat, x);
        let contact = along(seat.point, seat.normal, self.allowance + x[0]);
        // 8.6: the axis leans from the ruling by the flank's half-angle, and
        // the cutter's radius to the contact is square to it.
        let axis = add(scaled(up, f.cos), scaled(normal, f.sin));
        let radial = sub(scaled(up, f.sin), scaled(normal, f.cos));
        let tip = |y: f64| along(along(contact, radial, -f.radius_at(y)), axis, -y);
        let axis = unit(axis).unwrap_or(axis);
        let tip = match seat.hold {
            Hold::Height(y) => tip(y),
            Hold::Floor {
                point,
                normal: floor,
                clearance,
            } => {
                // Raising the contact on the flank slides the cutter down the
                // ruling.
                let at = tip(f.y[0]);
                let high = dot(sub(at, point), floor) + self.low(dot(axis, floor));
                along(at, up, (clearance - high) / dot(up, floor))
            }
        };
        Pose { tip, axis }
    }

    /// The flank's height that touches the seat's point: how far up the axis
    /// that point is.
    pub fn contact_height(&self, seat: &Seat, x: [f64; 3]) -> f64 {
        let pose = self.pose(seat, x);
        let contact = along(seat.point, seat.normal, self.allowance + x[0]);
        dot(sub(contact, pose.tip), pose.axis)
    }
}

/// The seat's ruling and normal after the two turns of [`Body::pose`].
pub(super) fn turned(seat: &Seat, x: [f64; 3]) -> (Vec3, Vec3) {
    let across = rotate(seat.normal, x[1], cross(seat.up, seat.normal));
    let up = rotate(seat.normal, x[1], seat.up);
    (rotate(across, x[2], up), rotate(across, x[2], seat.normal))
}

fn scaled(a: Vec3, k: f64) -> Vec3 {
    a.map(|v| v * k)
}

/// A point against a tool: how far up the axis and how far from it.
pub(super) fn cylindrical(x: Vec3, pose: &Pose) -> (f64, f64) {
    let d = sub(x, pose.tip);
    let up = dot(d, pose.axis);
    (up, norm(along(d, pose.axis, -up)))
}
