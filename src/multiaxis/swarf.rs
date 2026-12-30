//! Swarf milling: a ruled wall cut in one pass with the side of the cutter,
//! its axis following the wall's rulings (#6; `docs/multi-axis.md` 8.6, whose
//! equation numbers are cited here).
//!
//! The rulings come from two guide curves or are found on a face of the part;
//! a face that is not ruled is refused with its distance from ruled. The
//! cutter is a cylinder, a cone, or either with a round corner or a ball tip.
//! On a wall whose rulings twist its flank cannot lie on every ruling: how
//! far it is off is certified between the samples (`certify`), reported, and
//! must be within the operation's tolerance. The certificate is for the very
//! motion that is planned: straight tip lines with the axis turning at a
//! constant rate ([`AxisLaw::Turn`]) between the rulings.
//!
//! What the certificate does not see, every move is proven against by
//! `ObliqueSurface::check_move` (8.4): the rest of the part, the floor under
//! the cutter's end, and the shank and holder. The certified deviation is
//! allowed on the wall itself and nowhere else. The checks of a run work the
//! same certificate out again (`CertifiedWalls`) and allow it on the same
//! faces of the finished part.
//!
//! [`place_on_rulings`] is the same placement for other operations, such as
//! radial walls round a rotary axis (7.3).
use crate::{
    indexed::IndexedSetup,
    kinematics::{Pose, PoseMove, angle_between, turn_between},
    motion::{
        AxisLaw, Coolant, Curve, Event, MIN_LINE_MM, Motion, MoveKind, SpindleDirection, Vec3,
        WorkFrame,
    },
    pocket::ResidualStatus,
    pose_lowering::room::Stand,
    stock::{CancelSignal, Stock, StockSpec},
    surface::{
        SurfaceMesh,
        oblique::{ObliqueSurface, PartPiece, PoseClearance},
    },
    tool::{PreparedAssembly, PreparedCutter, ToolAssembly, valid_id},
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

mod certify;
mod fit;
mod flank;
mod path;
mod proof;
mod wall;

use certify::Sweep;
use fit::Run;
use flank::{Body, Hold, Seat};
use path::{Band, Layout, Track};
use wall::{Fineness, Wall};

const Z: Vec3 = [0., 0., 1.];
/// Triangles and pieces looked at to prove one move, before it is reported
/// unproven.
const PROOF_TESTS: usize = 1 << 20;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
/// `a + k b`.
fn along(a: Vec3, b: Vec3, k: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
fn add(a: Vec3, b: Vec3) -> Vec3 {
    along(a, b, 1.)
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    along(a, b, -1.)
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n.is_finite() && n > 0.).then(|| a.map(|v| v / n))
}
fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}

/// Where the cutter stands on a wall it cannot lie flat on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SwarfFit {
    /// On every ruling, square to the wall in the middle of its height. The
    /// wall is never left with material; a twisted one is cut into at its
    /// foot and head.
    Middle,
    /// The same, moved out so that as much is left in the middle as is cut
    /// away at the ends.
    Balanced,
    /// Each ruling's shift and two turns chosen so that the largest
    /// deviation is least.
    #[default]
    Best,
}

/// Where the cutter's end is held.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "at", rename_all = "snake_case", deny_unknown_fields)]
pub enum SwarfEnd {
    /// The tip this far below the wall's foot, measured up the tool's axis
    /// (negative: above it).
    Foot { below_mm: f64 },
    /// The cutter's lowest point this far above a plane: a tilted flat end
    /// stands on its edge, not on its centre.
    Floor {
        point_mm: Vec3,
        normal: Vec3,
        clearance_mm: f64,
    },
}
impl Default for SwarfEnd {
    fn default() -> Self {
        Self::Foot { below_mm: 0. }
    }
}

/// How [`place_on_rulings`] sets a cutter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwarfOptions {
    pub fit: SwarfFit,
    /// The largest deviation allowed, either way (mm).
    pub tolerance_mm: f64,
    pub end: SwarfEnd,
    /// Stock to leave on the wall (mm). Deviations are from the wall with it.
    pub allowance_mm: f64,
}
impl Default for SwarfOptions {
    fn default() -> Self {
        Self {
            fit: SwarfFit::Best,
            tolerance_mm: 0.01,
            end: SwarfEnd::default(),
            allowance_mm: 0.,
        }
    }
}

/// A cutter along a wall.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SwarfPlacement {
    /// One for each ruling. Between them the tip runs straight and the axis
    /// turns at a constant rate the shortest way (`kinematics::turn_between`).
    pub poses: Vec<Pose>,
    /// The least and the greatest distance of the cut from the wall,
    /// certified between the rulings and along them: negative into the part.
    pub deviation_mm: [f64; 2],
}

/// Set a cutter's side on a ruled wall in one pass over its whole height.
///
/// `rulings`: from the wall's foot to its head, toward the spindle, in order
/// along the wall; between two of them the wall is the straight mixture of
/// both (a caller that samples a curved wall adds its own chord error).
/// `outward`: the wall's normal out of the material in the middle of each
/// ruling. A last ruling equal to the first closes the wall.
///
/// Refused when the certified deviation is more than the tolerance, or when
/// the cutter does not reach over the whole ruling.
pub fn place_on_rulings(
    rulings: &[(Vec3, Vec3)],
    outward: &[Vec3],
    cutter: &PreparedCutter,
    options: &SwarfOptions,
) -> Result<SwarfPlacement, String> {
    if rulings.len() < 2 || outward.len() != rulings.len() {
        return Err(format!(
            "a wall needs at least two rulings and one outward normal for each; {} rulings and {} normals were given",
            rulings.len(),
            outward.len()
        ));
    }
    if !(options.tolerance_mm.is_finite() && options.tolerance_mm > 0.)
        || !(options.allowance_mm.is_finite() && options.allowance_mm >= 0.)
    {
        return Err(format!(
            "tolerance_mm {} must be positive and allowance_mm {} not negative",
            options.tolerance_mm, options.allowance_mm
        ));
    }
    let never = || false;
    let body = Body::of(cutter, options.allowance_mm)?;
    let rulings: Vec<[Vec3; 2]> = rulings.iter().map(|r| [r.0, r.1]).collect();
    let mut middles = vec![];
    for (i, (r, out)) in rulings.iter().zip(outward).enumerate() {
        let up = unit(sub(r[1], r[0])).filter(|_| {
            r.iter()
                .flatten()
                .chain(out)
                .all(|v| v.is_finite() && v.abs() <= 1e6)
        });
        let Some(up) = up else {
            return Err(format!(
                "ruling {i} must run between two different finite points within ±1e6 mm"
            ));
        };
        let square = along(*out, up, -dot(*out, up));
        // Numeric safety: a normal along the ruling says no side.
        let normal = unit(square)
            .filter(|_| norm(square) > 1e-6 * norm(*out))
            .ok_or_else(|| format!("the outward normal of ruling {i} is not across it"))?;
        middles.push((lerp(r[0], r[1], 0.5), up, normal));
    }
    let last = rulings.len() - 1;
    let closed = last >= 3
        && norm(sub(rulings[0][0], rulings[last][0])) <= MIN_LINE_MM
        && norm(sub(rulings[0][1], rulings[last][1])) <= MIN_LINE_MM;
    let (foot, floor) = foot_heights(&body, &options.end, &rulings, &middles)?;
    let bands = path::bands(&body, &rulings, &foot, floor, None)?;
    let [band] = &bands[..] else {
        return Err(format!(
            "cutter {}: its straight flank is {:.3} mm long and the wall is higher; use a longer cutter, or cut the wall in several depths and place each by itself",
            cutter.definition().id,
            body.flank.slant()
        ));
    };
    let count = if closed { last } else { last + 1 };
    let seats: Vec<Seat> = middles[..count]
        .iter()
        .zip(&band.holds)
        .map(|(&(point, up, normal), &hold)| Seat {
            point,
            up,
            normal,
            hold,
        })
        .collect();
    let patches = (0..last)
        .map(|i| {
            let normal = add(middles[i].2, middles[i + 1].2);
            path::patch(&rulings[i], &rulings[i + 1], normal, band)
        })
        .collect();
    let run = Run {
        seats,
        patches,
        closed,
        half: rulings
            .iter()
            .map(|r| norm(sub(r[1], r[0])) / 2.)
            .fold(f64::INFINITY, f64::min),
    };
    let resolution = resolution(options.tolerance_mm);
    let x = fit::place(&body, &run, options.fit, resolution, &never)?;
    let poses = run.poses(&body, &x);
    let deviation_mm = Sweep::new(&body, &[&poses])?.certify(
        &run.patches,
        [f64::INFINITY, f64::NEG_INFINITY],
        resolution,
        &never,
    )?;
    if off(deviation_mm) > options.tolerance_mm {
        return Err(too_far(
            cutter,
            options.fit,
            deviation_mm,
            options.tolerance_mm,
        ));
    }
    Ok(SwarfPlacement {
        poses,
        deviation_mm,
    })
}

/// How closely a certificate is worked out: a small part of what it is held
/// to.
fn resolution(tolerance_mm: f64) -> f64 {
    (tolerance_mm / 50.).max(1e-7)
}
fn off(deviation: [f64; 2]) -> f64 {
    deviation[0].abs().max(deviation[1].abs())
}
fn too_far(cutter: &PreparedCutter, fit: SwarfFit, deviation: [f64; 2], tolerance: f64) -> String {
    let placed = match fit {
        SwarfFit::Middle => "square to the middle of the wall",
        SwarfFit::Balanced => "balanced",
        SwarfFit::Best => "at its best",
    };
    let hint = if fit == SwarfFit::Best {
        ""
    } else {
        "the best placement, "
    };
    format!(
        "the wall twists too much for the side of cutter {}: placed {placed} it cuts up to {:.4} mm into the wall and leaves up to {:.4} mm on it, and {tolerance} mm is allowed. The deviation falls with the cutter's diameter and with the square of the height cut in one pass: use {hint}a smaller cutter, several depths with flutes no longer than one of them, or allow {:.4} mm",
        cutter.definition().id,
        (-deviation[0]).max(0.),
        deviation[1].max(0.),
        off(deviation)
    )
}

/// The height on the cutter that touches each ruling's foot, and the hold
/// that gives it when it is a floor. `middles`: each ruling's middle, its
/// direction and the wall's normal there.
fn foot_heights(
    body: &Body,
    end: &SwarfEnd,
    rulings: &[[Vec3; 2]],
    middles: &[(Vec3, Vec3, Vec3)],
) -> Result<(Vec<f64>, Option<Hold>), String> {
    match *end {
        SwarfEnd::Foot { below_mm } => {
            if !below_mm.is_finite() {
                return Err("the end's below_mm must be finite".into());
            }
            Ok((vec![below_mm; rulings.len()], None))
        }
        SwarfEnd::Floor {
            point_mm,
            normal,
            clearance_mm,
        } => {
            let normal = unit(normal)
                .filter(|_| point_mm.iter().all(|v| v.is_finite()) && clearance_mm.is_finite())
                .ok_or("the floor needs a finite point, a direction and a clearance")?;
            let hold = Hold::Floor {
                point: point_mm,
                normal,
                clearance: clearance_mm,
            };
            let mut heights = vec![];
            for (r, &(point, up, out)) in rulings.iter().zip(middles) {
                // Numeric safety: a wall that hardly rises from the floor
                // never meets it.
                if dot(up, normal) < 1e-3 {
                    return Err(format!(
                        "near ({:.3}, {:.3}, {:.3}) the wall does not rise from the floor, so the cutter's end cannot be held on it; give the floor's normal toward the spindle, or hold the end at the wall's foot",
                        point[0], point[1], point[2]
                    ));
                }
                let seat = Seat {
                    point,
                    up,
                    normal: out,
                    hold,
                };
                let half = norm(sub(r[1], r[0])) / 2.;
                heights.push(body.contact_height(&seat, [0.; 3]) - half * body.flank.cos);
            }
            Ok((heights, Some(hold)))
        }
    }
}

// The operation.

/// One guide curve of a wall.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SwarfGuide {
    /// Points joined by straight lines, which are within `error_mm` of the
    /// curve that is meant.
    Points {
        points_mm: Vec<Vec3>,
        #[serde(default)]
        error_mm: f64,
    },
    /// Lines, arcs and helices, each beginning where the one before it ends.
    Curves { curves: Vec<Curve> },
}

/// Which point of the head guide a ruling joins to a point of the foot guide.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SwarfPairing {
    /// The guides have as many segments: the same share of the same segment.
    Segments,
    /// The same share of the whole length.
    Length,
}

fn upward() -> Vec3 {
    Z
}

/// A ruled wall.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SwarfWall<G = SurfaceMesh> {
    Guides {
        foot: SwarfGuide,
        head: SwarfGuide,
        pairing: SwarfPairing,
    },
    /// A face of the part, its triangles facing out of the material.
    Face {
        surface: G,
        /// How far the face may be from the ruled surface that fits it.
        ruled_tolerance_mm: f64,
        /// About the way the tool stands on it, from the tip.
        #[serde(default = "upward")]
        up: Vec3,
    },
}

/// The side of the walls the tool is on, seen from their heads and looking
/// the way the first wall's guides run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SwarfSide {
    Left,
    Right,
}

/// Which way the tool runs along the wall, for a clockwise spindle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SwarfDirection {
    /// The material on the tool's right.
    Climb,
    Conventional,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SwarfOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    /// One pass follows them all, in order, each meeting the next at a
    /// ruling: smoothly or at a corner. Walls that end where they begin are
    /// cut all round.
    pub walls: Vec<SwarfWall<G>>,
    /// Needed for guides. A face says by its triangles where the tool is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<SwarfSide>,
    pub direction: SwarfDirection,
    #[serde(default)]
    pub fit: SwarfFit,
    #[serde(default)]
    pub end: SwarfEnd,
    /// The largest certified deviation of the cut from the wall, either way,
    /// the guides' and the face's own error included.
    pub wall_tolerance_mm: f64,
    /// Stock to leave on the wall.
    #[serde(default)]
    pub allowance_mm: f64,
    /// The most of a ruling cut in one pass. None: as much as the flutes
    /// reach. A higher wall is cut in passes of one height, the topmost
    /// first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_mm: Option<f64>,
    /// The arc the cutter comes onto the wall and leaves it by.
    pub lead_radius_mm: f64,
    #[serde(default = "quarter_turn")]
    pub lead_angle_deg: f64,
    /// The part, for the proof of every move. None: each is proven against
    /// the walls alone.
    #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
    pub part: Option<G>,
    /// The machine it runs on: where one of its rotary joints runs out the cut
    /// is parted, and goes on once the joint has turned back.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<Box<super::finish::AxisMachine>>,
    /// How deep the proof lets the cutter come into the part (the wall's
    /// certified deviation is added on the wall itself).
    pub gouge_tolerance_mm: f64,
    /// How far the neck, shank and holder stay from the part.
    pub holder_clearance_mm: f64,
    /// Rapid travel stays this far from the stock's box.
    pub approach_mm: f64,
    /// The operation starts and ends at or above this height with the tool
    /// upright.
    pub clearance_z_mm: f64,
    /// Along the wall, of the faster end of the flank.
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub tolerance_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
}
fn quarter_turn() -> f64 {
    90.
}
impl<G> SwarfOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<SwarfOperation<H>, E> {
        Ok(SwarfOperation {
            id: self.id,
            tool: self.tool,
            walls: self
                .walls
                .into_iter()
                .map(|wall| {
                    Ok(match wall {
                        SwarfWall::Guides {
                            foot,
                            head,
                            pairing,
                        } => SwarfWall::Guides {
                            foot,
                            head,
                            pairing,
                        },
                        SwarfWall::Face {
                            surface,
                            ruled_tolerance_mm,
                            up,
                        } => SwarfWall::Face {
                            surface: f(surface)?,
                            ruled_tolerance_mm,
                            up,
                        },
                    })
                })
                .collect::<Result<_, E>>()?,
            side: self.side,
            direction: self.direction,
            fit: self.fit,
            end: self.end,
            wall_tolerance_mm: self.wall_tolerance_mm,
            allowance_mm: self.allowance_mm,
            depth_mm: self.depth_mm,
            lead_radius_mm: self.lead_radius_mm,
            lead_angle_deg: self.lead_angle_deg,
            part: self.part.map(f).transpose()?,
            machine: self.machine,
            gouge_tolerance_mm: self.gouge_tolerance_mm,
            holder_clearance_mm: self.holder_clearance_mm,
            approach_mm: self.approach_mm,
            clearance_z_mm: self.clearance_z_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
        })
    }
}

/// An inside corner, which keeps the cutter's own radius.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SwarfCorner {
    /// The foot of its ruling.
    pub at_mm: Vec3,
    /// The most that stands before the ruling.
    pub left_mm: f64,
}

#[derive(Debug, Serialize)]
pub struct SwarfReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub walls: usize,
    pub closed: bool,
    pub passes: usize,
    /// Times a pass was parted because a rotary joint had to turn back.
    pub rewinds: usize,
    /// Poses along the wall, all passes together.
    pub stations: usize,
    pub fit: SwarfFit,
    /// Certified: nothing is cut deeper into the wall (with its allowance)
    /// than minus the first, nothing stands higher on it than the second,
    /// `wall_error_mm` included. It is for the part of the wall over
    /// `uncut_foot_mm` and outside the inside corners.
    pub deviation_mm: [f64; 2],
    pub wall_tolerance_mm: f64,
    /// How far the wall as asked for may be from the one that was followed:
    /// the guides' chords and declared error, a face's distance from ruled
    /// and its mesh's error.
    pub wall_error_mm: f64,
    /// Of that, how far a face is from ruled.
    pub ruled_error_mm: f64,
    /// Above the foot the flank does not reach this much: the cutter's
    /// corner or ball, or an end held above the foot.
    pub uncut_foot_mm: f64,
    pub inside_corners: Vec<SwarfCorner>,
    /// The most the tool leans from the setup's Z.
    pub largest_tilt_rad: f64,
    /// Moves proven clear of the part, and those whose proof ran out of work
    /// or of room, with the first one's reason.
    pub proven_moves: usize,
    pub unproven_moves: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_unproven: Option<String>,
    pub moves_emitted: usize,
    pub machining_scope: &'static str,
}

/// A wall laid out for the cutter, one track for each depth, or more where the
/// machine's joints run out in it.
struct Laid {
    rulings: Vec<[Vec3; 2]>,
    closed: bool,
    tracks: Vec<Track>,
    uncut_mm: f64,
    corners: Vec<SwarfCorner>,
    wall_error_mm: f64,
    ruled_error_mm: f64,
    deviation: [f64; 2],
    leads: Vec<[Vec<Pose>; 2]>,
    rewinds: usize,
    /// The axes to turn through on the way to each track, and home after the
    /// last, where the shortest way leaves the joints without the travel.
    ways: Vec<Option<Vec<Vec3>>>,
}

pub struct SwarfPlan {
    id: String,
    tool: String,
    events: [Event; 4],
    pending: VecDeque<Motion>,
    report: SwarfReport,
    /// The first move not proven, by its id, and why.
    unproven: Option<(u64, String)>,
    done: bool,
}

/// The moves of the plan as they are written down.
struct Course {
    at: Pose,
    moves: Vec<(MoveKind, Pose, Pose, Option<f64>)>,
}
impl Course {
    fn go(&mut self, kind: MoveKind, to: Pose, feed: Option<f64>) {
        // Numeric safety: a step and a turn this small move no point of a
        // tool by more than rounding. A tip may stand still while the axis
        // turns: rulings that meet in one point.
        if norm(sub(to.tip, self.at.tip)) < 1e-6 && angle_between(self.at.axis, to.axis) < 1e-9 {
            return;
        }
        self.moves.push((kind, self.at, to, feed));
        self.at = to;
    }
    fn motions(self, op: &SwarfOperation, first_id: u64) -> Result<Vec<Motion>, String> {
        let mut motions = vec![];
        let mut id = first_id;
        for (kind, from, to, feed) in self.moves {
            let axis = if [from, to].iter().all(|p| angle_between(p.axis, Z) < 1e-12) {
                AxisLaw::Fixed
            } else {
                turn_between(from.axis, to.axis)?
            };
            motions.push(Motion {
                id,
                operation: op.id.clone(),
                tool: op.tool.clone(),
                kind,
                curve: Curve::Line {
                    start: from.tip,
                    end: to.tip,
                },
                feed_mm_min: feed,
                axis,
            });
            id = id.checked_add(1).ok_or("motion ID budget exhausted")?;
        }
        Ok(motions)
    }
}

/// The stock's box and the tool, for travel outside the cut.
struct Travel {
    min: Vec3,
    max: Vec3,
    /// Radius and height over the tip of every edge of the assembly.
    envelope: Vec<[f64; 2]>,
    margin: f64,
    clearance_z: f64,
}
impl Travel {
    fn new(tool: &PreparedAssembly, spec: &StockSpec, margin: f64, clearance_z: f64) -> Self {
        let a = tool.definition();
        let c = &a.cutter;
        let radius = c.diameter_mm / 2.;
        let mut envelope = vec![[radius, 0.], [radius, c.cutting_length_mm]];
        let mut shoulder = c.cutting_length_mm;
        if let Some(neck) = &c.neck {
            envelope.push([neck.diameter_mm / 2., shoulder]);
            shoulder += neck.length_mm;
            envelope.push([neck.diameter_mm / 2., shoulder]);
        }
        envelope.push([c.shank_diameter_mm / 2., shoulder]);
        envelope.push([c.shank_diameter_mm / 2., a.stickout_mm]);
        for h in &a.holders {
            envelope.push([h.radius_min_mm, h.z_min_mm]);
            envelope.push([h.radius_max_mm, h.z_max_mm]);
        }
        Self {
            min: spec.min_mm,
            max: spec.max_mm,
            envelope,
            margin,
            clearance_z,
        }
    }
    /// How far the assembly reaches under its tip along a direction whose
    /// angle with the tool's axis has the cosine `cos`.
    fn dip(&self, cos: f64) -> f64 {
        let sin = (1. - cos * cos).max(0.).sqrt();
        self.envelope
            .iter()
            .fold(0., |m: f64, [r, h]| m.max(r * sin - h * cos))
    }
    /// The same while the axis turns between two such angles.
    fn dip_between(&self, a: f64, b: f64) -> f64 {
        let cos = a.min(b);
        if cos >= 0. {
            // It grows with the angle, and the shortest turn between two
            // axes above the horizon leans no more than the lower of them.
            self.dip(cos)
        } else {
            self.envelope
                .iter()
                .fold(0., |m: f64, [r, h]| m.max((r * r + h * h).sqrt()))
        }
    }
    /// The tool drawn back along its axis until all of it is beyond one side
    /// of the stock's box, by the shortest way.
    fn out(&self, pose: &Pose) -> Pose {
        let mut least = f64::INFINITY;
        for k in 0..3 {
            for (sign, face) in [(1., self.max[k]), (-1., -self.min[k])] {
                let cos = sign * pose.axis[k];
                if cos > 1e-6 {
                    let beyond = face + self.margin + self.dip(cos) - sign * pose.tip[k];
                    least = least.min((beyond / cos).max(0.));
                }
            }
        }
        Pose {
            tip: along(pose.tip, pose.axis, least),
            axis: pose.axis,
        }
    }
    /// The height at which the tool may cross the stock while its axis turns
    /// from one place's to the other's.
    fn height(&self, from: &Pose, to: &Pose) -> f64 {
        let top = self.max[2] + self.margin + self.dip_between(from.axis[2], to.axis[2]);
        top.max(self.clearance_z).max(from.tip[2]).max(to.tip[2])
    }
    /// The same by way of these axes, the last of them the other place's.
    fn over_by(&self, course: &mut Course, to: Pose, by: Option<&[Vec3]>) {
        // Between opposite axes there is no shortest way: by the upright one.
        let upright = [Z, to.axis];
        let opposite = angle_between(course.at.axis, to.axis) > 3.1;
        let by = by.or_else(|| opposite.then_some(&upright[..]));
        for axis in by.map_or(&[][..], |axes| &axes[..axes.len() - 1]) {
            let tip = course.at.tip;
            self.over(course, Pose { tip, axis: *axis });
        }
        self.over(course, to);
    }
    /// From one place outside the stock's box to another, over its top.
    fn over(&self, course: &mut Course, to: Pose) {
        let from = course.at;
        let high = self.height(&from, &to);
        let above = |pose: &Pose, z: f64| Pose {
            tip: [pose.tip[0], pose.tip[1], z],
            axis: pose.axis,
        };
        let turns = angle_between(from.axis, to.axis) >= 1e-9;
        let aside = norm([to.tip[0] - from.tip[0], to.tip[1] - from.tip[1], 0.]);
        course.go(MoveKind::Rapid, above(&from, high), None);
        if turns && aside < self.margin {
            // The turn needs a line to go with: up first, then turning down
            // to the other place.
            course.go(MoveKind::Rapid, above(&from, high + self.margin), None);
        }
        course.go(MoveKind::Rapid, above(&to, high), None);
        course.go(MoveKind::Rapid, to, None);
    }
}

impl SwarfPlan {
    pub fn prepare(
        op: SwarfOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_in(op, assembly, spec, (initial, first_id), None, cancel)
    }
    /// The same in a run whose setup may say which machine it runs on, so that
    /// the way to the wall stays within the travel of its linear axes.
    pub(crate) fn prepare_in(
        op: SwarfOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        (initial, first_id): (Vec3, u64),
        setup: Option<&IndexedSetup>,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        spec.grid()?;
        let tool = assembly.prepare()?;
        check(&op, assembly, spec, initial, first_id)?;
        let body = Body::of(tool.cutter(), op.allowance_mm)?;
        let laid = lay_within(&op, tool.cutter(), &body, cancel)?;
        within_the_machine(&op, assembly, &tool, &laid, cancel)?;
        let mut motions = drive(&op, &tool, spec, initial, &laid, None)?.motions(&op, first_id)?;
        if let Some(setup) = setup {
            // The table turns under the tool before it leans, the tip held to
            // the work: far from the table's axis, at a tool changer, that
            // carries the linear axes out of their travel. The tool then goes
            // over upright and turns where they have the room.
            let fits = |motions: &[Motion]| {
                let n = motions.iter().take_while(|m| m.kind == MoveKind::Rapid);
                setup.has_travel_for(assembly, &motions[..n.count()], cancel)
            };
            if !fits(&motions) {
                let beside = laid.leads.first().and_then(|[onto, _]| onto.first());
                let travel = Travel::new(&tool, spec, op.approach_mm, op.clearance_z_mm);
                let beside = beside.map(|p| travel.out(p).tip).map(|t| [t[0], t[1]]);
                for place in [beside, setup.table_axis()].into_iter().flatten() {
                    let other = drive(&op, &tool, spec, initial, &laid, Some(place))?;
                    let other = other.motions(&op, first_id)?;
                    if fits(&other) {
                        motions = other;
                        break;
                    }
                }
            }
        }
        let mut report = SwarfReport {
            strategy: "swarf",
            geometric_residual_status: ResidualStatus::Pending,
            walls: op.walls.len(),
            closed: laid.closed,
            passes: laid.tracks.len() - laid.rewinds,
            rewinds: laid.rewinds,
            stations: laid.tracks.iter().map(|t| t.poses.len()).sum(),
            fit: op.fit,
            deviation_mm: laid.deviation,
            wall_tolerance_mm: op.wall_tolerance_mm,
            wall_error_mm: laid.wall_error_mm,
            ruled_error_mm: laid.ruled_error_mm,
            uncut_foot_mm: laid.uncut_mm,
            inside_corners: laid.corners.clone(),
            largest_tilt_rad: laid
                .tracks
                .iter()
                .flat_map(|t| &t.poses)
                .fold(0., |m: f64, p| m.max(angle_between(p.axis, Z))),
            proven_moves: 0,
            unproven_moves: 0,
            first_unproven: None,
            moves_emitted: 0,
            machining_scope: "the wall over uncut_foot_mm and outside its inside corners, within the certified deviation; every move proven against the part (or against the walls alone, without one) but those counted unproven, which the run's own checks decide",
        };
        let unproven = prove(&op, &tool, &laid, &motions, &mut report, cancel)?;
        report.first_unproven = unproven.as_ref().map(named_move);
        Ok(Self {
            events: [
                Event::WorkOffset {
                    number: op.work_offset,
                },
                Event::ToolChange {
                    tool: op.tool.clone(),
                    number: op.tool_number,
                    length_register: op.length_register,
                    position_after_mm: initial,
                },
                Event::Spindle {
                    rpm: op.spindle_rpm,
                    direction: SpindleDirection::Cw,
                },
                Event::Coolant { mode: op.coolant },
            ],
            id: op.id,
            tool: op.tool,
            pending: motions.into(),
            report,
            unproven,
            done: false,
        })
    }
    pub fn report(&self) -> &SwarfReport {
        &self.report
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        self.events.to_vec()
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        vec![
            Event::Coolant { mode: Coolant::Off },
            Event::Spindle {
                rpm: 0.,
                direction: SpindleDirection::Cw,
            },
        ]
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("swarf report cancelled".into());
        }
        if !self.done {
            return Err(format!(
                "drain committed swarf motions of operation {} with tool {} first",
                self.id, self.tool
            ));
        }
        self.report.geometric_residual_status = ResidualStatus::Unknown;
        Ok(())
    }
    /// The run made two moves of the retract handed out last: those to come
    /// have ids one higher.
    pub(crate) fn retract_split(&mut self) -> Result<(), String> {
        let next = self.pending.front().map(|m| m.id);
        for m in &mut self.pending {
            m.id = m.id.checked_add(1).ok_or("motion ID budget exhausted")?;
        }
        if let Some(first) = &mut self.unproven
            && next.is_some_and(|next| first.0 >= next)
        {
            first.0 += 1;
            self.report.first_unproven = Some(named_move(first));
        }
        self.report.moves_emitted += 1;
        Ok(())
    }
    /// The next move. The whole cut is planned and proven beforehand; what
    /// the moves meet of the stock, the run's sweep decides.
    pub fn next_motion_with_stock(
        &mut self,
        _stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if cancel.is_cancelled() {
            return Err("swarf planning cancelled".into());
        }
        let next = self.pending.pop_front();
        if next.is_some() {
            self.report.moves_emitted += 1;
        } else {
            self.done = true;
        }
        Ok(next)
    }
}

fn check(
    op: &SwarfOperation,
    assembly: &ToolAssembly,
    spec: &StockSpec,
    initial: Vec3,
    first_id: u64,
) -> Result<(), String> {
    let positive = |name: &str, v: f64| {
        (
            v.is_finite() && v > 0. && v <= 1e6,
            format!("{name} {v} must be positive and finite"),
        )
    };
    crate::heights::require(
        "swarf",
        [
            (
                valid_id(&op.id),
                format!("id {:?} is not a valid identifier", op.id),
            ),
            (
                op.tool == assembly.id,
                format!(
                    "tool {:?} does not match the assembly {:?}",
                    op.tool, assembly.id
                ),
            ),
            (!op.walls.is_empty(), "at least one wall is needed".into()),
            (
                op.side.is_some()
                    || !op
                        .walls
                        .iter()
                        .any(|w| matches!(w, SwarfWall::Guides { .. })),
                "guides do not say which side of the wall the material is on; give side, the tool's side seen from the head and looking along the guides (left or right)".into(),
            ),
            positive("wall_tolerance_mm", op.wall_tolerance_mm),
            positive("gouge_tolerance_mm", op.gouge_tolerance_mm),
            positive("lead_radius_mm", op.lead_radius_mm),
            positive("approach_mm", op.approach_mm),
            positive("feed_mm_min", op.feed_mm_min),
            positive("plunge_mm_min", op.plunge_mm_min),
            positive("spindle_rpm", op.spindle_rpm),
            positive("depth_mm", op.depth_mm.unwrap_or(1.)),
            (
                op.lead_angle_deg > 0. && op.lead_angle_deg <= 90.,
                format!(
                    "lead_angle_deg {} must be more than 0 and at most 90",
                    op.lead_angle_deg
                ),
            ),
            (
                op.allowance_mm.is_finite() && op.allowance_mm >= 0.,
                format!("allowance_mm {} must not be negative", op.allowance_mm),
            ),
            (
                op.holder_clearance_mm.is_finite() && op.holder_clearance_mm >= 0.,
                format!(
                    "holder_clearance_mm {} must not be negative",
                    op.holder_clearance_mm
                ),
            ),
            (
                (1e-7..=0.01).contains(&op.tolerance_mm),
                format!("tolerance_mm {} must be within 1e-7..0.01", op.tolerance_mm),
            ),
            (
                op.clearance_z_mm.is_finite() && op.clearance_z_mm > spec.max_mm[2],
                format!(
                    "clearance_z_mm {} must be above the stock top {}",
                    op.clearance_z_mm, spec.max_mm[2]
                ),
            ),
            (
                initial.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
                    && initial[2] >= op.clearance_z_mm,
                format!(
                    "the start position {initial:?} must be finite and at or above clearance_z_mm {}",
                    op.clearance_z_mm
                ),
            ),
            (
                (1..=9).contains(&op.work_offset),
                format!("work_offset {} must be 1..9", op.work_offset),
            ),
            (
                op.tool_number > 0 && op.length_register > 0,
                "tool_number and length_register must be positive".into(),
            ),
            (first_id != 0, "motion ID budget exhausted".into()),
        ],
    )
}

/// The tool's axis comes from the wall, so where the machine's bodies are in
/// its way there is nothing to lean: said here, not by the check of the
/// finished program. Every few poses are asked, no more than `MOST` a pass.
fn within_the_machine(
    op: &SwarfOperation,
    assembly: &ToolAssembly,
    tool: &PreparedAssembly,
    laid: &Laid,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    const MOST: usize = 256;
    let Some(machine) = &op.machine else {
        return Ok(());
    };
    let Some(bodies) =
        super::bodies::MachineBodies::new(machine, assembly, op.holder_clearance_mm, cancel)?
    else {
        return Ok(());
    };
    for track in &laid.tracks {
        let last = track.poses.len().saturating_sub(1);
        let step = track.poses.len().div_ceil(MOST).max(1);
        for k in (0..last).step_by(step).chain([last]) {
            let Some(p) = track.poses.get(k) else {
                continue;
            };
            if let Some(why) = bodies.in_the_way(tool, (p.tip, p.axis), cancel)? {
                return Err(format!(
                    "swarf {}: with the tool along the wall at ({:.3}, {:.3}, {:.3}) {why}",
                    op.id, p.tip[0], p.tip[1], p.tip[2]
                ));
            }
        }
    }
    Ok(())
}

/// The walls laid out for the cutter with a certified deviation within the
/// operation's tolerance, or a refusal. It is decided by the operation and the
/// cutter alone, so that a run's checks come to the same one
/// (`CertifiedWalls`).
fn lay_within(
    op: &SwarfOperation,
    cutter: &PreparedCutter,
    body: &Body,
    cancel: &impl CancelSignal,
) -> Result<Laid, String> {
    // The stations' own share of the deviation, first a small part of the
    // tolerance and, where that is what fails it, a smaller one.
    let mut laid = lay(op, body, op.wall_tolerance_mm / 16., cancel)?;
    if off(laid.deviation) > op.wall_tolerance_mm {
        let finer = lay(op, body, op.wall_tolerance_mm / 128., cancel)?;
        if off(finer.deviation) < off(laid.deviation) {
            laid = finer;
        }
    }
    if off(laid.deviation) > op.wall_tolerance_mm {
        return Err(if laid.wall_error_mm >= op.wall_tolerance_mm {
            format!(
                "the wall itself is only known to {:.4} mm (its guides' or its face's own error), and wall_tolerance_mm allows {}; give it more closely, or allow more",
                laid.wall_error_mm, op.wall_tolerance_mm
            )
        } else {
            too_far(cutter, op.fit, laid.deviation, op.wall_tolerance_mm)
        });
    }
    Ok(laid)
}

/// Follow the walls with stations that take up to about `share_mm` of the
/// tolerance, and certify the result.
fn lay(
    op: &SwarfOperation,
    body: &Body,
    share_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<Laid, String> {
    let flank = &body.flank;
    let radius = flank.chain.r[1];
    // Along a chord of an arc round the cutter's own radius.
    let roll_rad = 2. * metallic::acos((1. - share_mm / radius).max(0.));
    // Two facets are one smooth wall where the cutter touching both leaves
    // less than this before their edge.
    let smooth_rad = 2. * metallic::acos(radius / (radius + 4. * share_mm));
    let fine = Fineness {
        chord_mm: share_mm,
        turn_rad: roll_rad.min(smooth_rad / 2.),
    };
    let sign = |side: SwarfSide| match side {
        SwarfSide::Left => 1.,
        SwarfSide::Right => -1.,
    };
    let mut walls = vec![];
    for (i, wall) in op.walls.iter().enumerate() {
        let named = |e: String| format!("wall {i}: {e}");
        walls.push(match wall {
            SwarfWall::Guides {
                foot,
                head,
                pairing,
            } => {
                let side = op.side.map(sign).ok_or("guides need a side")?;
                wall::from_guides(foot, head, *pairing, side, &fine, op.tolerance_mm)
                    .map_err(named)?
            }
            SwarfWall::Face {
                surface,
                ruled_tolerance_mm,
                up,
            } => {
                if !(ruled_tolerance_mm.is_finite() && *ruled_tolerance_mm > 0.) {
                    return Err(format!(
                        "wall {i}: ruled_tolerance_mm {ruled_tolerance_mm} must be positive and finite"
                    ));
                }
                let found = wall::from_face(surface, *up, *ruled_tolerance_mm, cancel)
                    .map_err(named)?;
                if op.side.is_some_and(|side| sign(side) != found.side) {
                    return Err(format!(
                        "wall {i}: its triangles face the tool on the right of the way they give the foot, and the operation asks for the left; turn the face's triangles to face out of the material, and leave side out"
                    ));
                }
                found
            }
        });
    }
    let (mut whole, closed): (Wall, bool) = wall::chain(walls, op.wall_tolerance_mm / 10.)?;
    // With the tool on the left of its way the material is on its right:
    // climb milling, for a clockwise spindle.
    let wanted = match op.direction {
        SwarfDirection::Climb => 1.,
        SwarfDirection::Conventional => -1.,
    };
    if whole.side != wanted {
        whole = wall::reversed(whole);
    }
    // The axis' great circle leaves its chord by h W^2 / 8 at the height h.
    let up_rad = (8. * share_mm / flank.y[1]).sqrt();
    let mut rulings = wall::refined(&whole.rulings, up_rad, roll_rad)?;
    if closed {
        // A closed cut starts between two corners: there is a ruling there.
        wall::halve_widest(&mut rulings);
    }
    let last = rulings.len() - 1;
    let mut middles = vec![];
    for (i, r) in rulings.iter().enumerate() {
        let (a, b) = if i < last { (i, i + 1) } else { (i - 1, i) };
        let s = if i < last { 0. } else { 1. };
        let normal =
            wall::facing(&rulings[a], &rulings[b], s, 0.5, whole.side).ok_or_else(|| {
                format!(
                    "near ({:.3}, {:.3}, {:.3}) the wall's rulings cross half way up; give the guides so that the rulings follow one another",
                    r[0][0], r[0][1], r[0][2]
                )
            })?;
        middles.push((lerp(r[0], r[1], 0.5), wall::up_of(r), normal));
    }
    let (foot, floor) = foot_heights(body, &op.end, &rulings, &middles)?;
    let bands = path::bands(body, &rulings, &foot, floor, op.depth_mm)?;
    let resolution = resolution(op.wall_tolerance_mm);
    let layout = Layout {
        body,
        rulings: &rulings,
        closed,
        side: whole.side,
        smooth_rad,
        roll_rad,
        fit: op.fit,
        resolution_mm: resolution,
    };
    let mut spans = vec![[0., 1.]; last];
    let mut corners: Vec<SwarfCorner> = vec![];
    let mut tracks = vec![];
    for band in &bands {
        let mut kept = vec![];
        tracks.push(layout.track(band, &mut spans, &mut kept, cancel)?);
        // One corner is met at every depth.
        for corner in kept {
            match corners.iter_mut().find(|had| had.at_mm == corner.at_mm) {
                Some(had) => had.left_mm = had.left_mm.max(corner.left_mm),
                None => corners.push(corner),
            }
        }
    }
    let patches = |band: &Band| -> Vec<certify::Patch> {
        (0..last)
            .map(|i| {
                let (a, b) = (&rulings[i], &rulings[i + 1]);
                let normal = wall::facing(a, b, 0.5, 0.5, whole.side).unwrap_or(middles[i].2);
                let mut patch = path::patch(a, b, normal, band);
                patch.span = spans[i];
                patch
            })
            .collect()
    };
    let mut deviation = [f64::INFINITY, f64::NEG_INFINITY];
    let mut leads: Vec<[Vec<Pose>; 2]> = vec![];
    let mut parted: Vec<Track> = vec![];
    let mut ways = vec![];
    let mut rewinds = 0;
    let machine = op.machine.as_ref().map(|m| m.room()).transpose()?.flatten();
    let mut stand = machine.as_ref().map(|(_, stand, _)| stand.clone());
    let mut from = Z;
    // The tool turns above the stock, the shortest way from one to the other.
    let swing = |_: Vec3, to: Vec3| Some(vec![to]);
    let allowed = op.wall_tolerance_mm - whole.error_mm;
    let floor = match &op.end {
        SwarfEnd::Floor { normal, .. } => Some(*normal),
        SwarfEnd::Foot { .. } => None,
    };
    for (band, track) in bands.iter().zip(&tracks) {
        let patches = patches(band);
        let found = Sweep::new(body, &[&track.poses])?.certify(
            &patches,
            [f64::INFINITY, f64::NEG_INFINITY],
            resolution,
            cancel,
        )?;
        let arcs = |track: &Track, closed: bool| {
            let angle = op.lead_angle_deg.to_radians();
            path::leads(track, closed, op.lead_radius_mm, angle, share_mm, floor)
        };
        let depth = |leads: &[&[Pose]]| {
            Sweep::new(body, leads)?.deepest(&patches, -found[0], resolution, cancel)
        };
        let pair = arcs(track, closed)?;
        let mut deepest = depth(&[&pair[0], &pair[1]])?;
        if deepest > allowed && -found[0] <= allowed {
            return Err(format!(
                "coming onto the wall or leaving it on a lead of radius {} mm the cutter cuts {deepest:.4} mm into it, and {} mm is allowed; use a smaller lead_radius_mm or lead_angle_deg",
                op.lead_radius_mm, op.wall_tolerance_mm
            ));
        }
        // Where the cut is parted the axis stays as it is on the way on and
        // off: it is at the end of a joint's travel. By the arc, or straight
        // off where a wall that twists would be cut by it.
        let off_at = |track: &Track, end: usize| -> Result<(Vec<Pose>, f64), String> {
            let arc = std::mem::take(&mut arcs(track, false)?[end]);
            let cuts = depth(&[&arc])?;
            if cuts <= allowed {
                return Ok((arc, cuts));
            }
            let straight = path::straight_off(track, end, op.lead_radius_mm, floor);
            let cuts = depth(&[&straight])?;
            Ok((straight, cuts))
        };
        let route = |from: Vec3, stand: &Option<Stand>, track: &Track, pair: &[Vec<Pose>; 2]| {
            let (Some((room, ..)), Some(stand)) = (&machine, stand) else {
                return Ok(None);
            };
            let poses = pair[0].iter().chain(&track.poses).chain(&pair[1]);
            let axes: Vec<Vec3> = poses.map(|p| p.axis).collect();
            room.route(from, stand, &axes, None, swing)
        };
        let mut next = Some((track.clone(), pair));
        while let Some((mut track, mut pair)) = next.take() {
            let mut way = route(from, &stand, &track, &pair)?;
            let onto = pair[0].len();
            let last = onto + track.poses.len();
            if let (Some((room, ..)), Some(found)) = (&machine, &way)
                && (onto + 1..last + pair[1].len()).contains(&found.follows)
            {
                if found.follows >= last {
                    // They run out on the way off the wall alone.
                    let (off, cuts) = off_at(&track, 1)?;
                    if cuts <= allowed {
                        (pair[1], deepest) = (off, deepest.max(cuts));
                    }
                } else if let Some([first, second]) = track.part(found.follows - onto, |axis| {
                    room.parting(&found.stand, |s| Ok(Some(axis(s))), swing)
                })? {
                    let ((off, one), (on, other)) = (off_at(&first, 1)?, off_at(&second, 0)?);
                    if one.max(other) <= allowed {
                        deepest = deepest.max(one).max(other);
                        rewinds += 1;
                        let away = std::mem::replace(&mut pair[1], off);
                        track = first;
                        next = Some((second, [on, away]));
                    }
                }
                way = route(from, &stand, &track, &pair)?;
            }
            // Where there is no way the post names the place.
            from = pair[1].last().map_or(from, |p| p.axis);
            let (by, at) = way.map_or((None, None), |r| (r.by, Some(r.stand)));
            stand = at;
            ways.push(by);
            parted.push(track);
            leads.push(pair);
        }
        deviation[0] = deviation[0].min(found[0]).min(-deepest);
        deviation[1] = deviation[1].max(found[1]);
    }
    if let (Some((room, _, start)), Some(stand)) = (&machine, &stand) {
        let home = room.route(from, stand, &[Z], Some(*start), swing)?;
        ways.push(home.and_then(|r| r.by));
    }
    deviation[0] -= whole.error_mm;
    deviation[1] += whole.error_mm;
    let uncut_mm = bands.iter().fold(0., |m: f64, b| m.max(b.uncut_mm));
    Ok(Laid {
        uncut_mm,
        closed,
        tracks: parted,
        rewinds,
        ways,
        corners,
        wall_error_mm: whole.error_mm,
        ruled_error_mm: whole.ruled_error_mm,
        deviation,
        leads,
        rulings,
    })
}

/// The moves: over the stock, down the tool's axis beside the wall, onto it,
/// along it, off it and back up the axis, for each depth. `turn_over`: where
/// the tool goes upright before it turns to the first of them; None: it turns
/// on the way.
fn drive(
    op: &SwarfOperation,
    tool: &PreparedAssembly,
    spec: &StockSpec,
    initial: Vec3,
    laid: &Laid,
    turn_over: Option<[f64; 2]>,
) -> Result<Course, String> {
    let travel = Travel::new(tool, spec, op.approach_mm, op.clearance_z_mm);
    let mut course = Course {
        at: Pose {
            tip: initial,
            axis: Z,
        },
        moves: vec![],
    };
    // The flank's end moves faster than the tip where the axis turns: the
    // feed is the faster one's.
    let height = tool.cutter().definition().cutting_length_mm;
    let feed = |from: &Pose, to: &Pose| {
        let tip = norm(sub(to.tip, from.tip));
        if tip < MIN_LINE_MM {
            // The tip gives no speed: the lowering holds the tool's own swing
            // about it to the feed.
            return op.feed_mm_min;
        }
        let end = |p: &Pose| along(p.tip, p.axis, height);
        op.feed_mm_min * tip / tip.max(norm(sub(end(to), end(from))))
    };
    if let (Some([x, y]), Some([onto, _])) = (turn_over, laid.leads.first())
        && let Some(first) = onto.first()
    {
        let high = travel.height(&course.at, &travel.out(first));
        for [x, y] in [[initial[0], initial[1]], [x, y]] {
            let tip = [x, y, high];
            course.go(MoveKind::Rapid, Pose { tip, axis: Z }, None);
        }
    }
    for ((track, [onto, away]), by) in laid.tracks.iter().zip(&laid.leads).zip(&laid.ways) {
        let (Some(first), Some(last)) = (onto.first(), away.last()) else {
            return Err("a pass has no leads".into());
        };
        travel.over_by(&mut course, travel.out(first), by.as_deref());
        course.go(MoveKind::Plunge, *first, Some(op.plunge_mm_min));
        let lead = onto.iter().map(|p| (MoveKind::Lead, p));
        let cut = track.poses.iter().map(|p| (MoveKind::Cut, p));
        let leave = away.iter().map(|p| (MoveKind::Lead, p));
        for (kind, pose) in lead.chain(cut).chain(leave) {
            let feed = feed(&course.at, pose);
            course.go(kind, *pose, Some(feed));
        }
        course.go(MoveKind::Retract, travel.out(last), Some(op.feed_mm_min));
    }
    // The tool ends upright, over where it left the stock.
    let mut end = Pose {
        tip: course.at.tip,
        axis: Z,
    };
    end.tip[2] = travel.height(&course.at, &end);
    let home = laid.ways.get(laid.tracks.len()).and_then(Option::as_deref);
    travel.over_by(&mut course, end, home);
    Ok(course)
}

/// How deep the certified cut goes into the wall itself: the deviation is
/// from the wall with its allowance.
fn into_wall(op: &SwarfOperation, laid: &Laid) -> f64 {
    (-laid.deviation[0] - op.allowance_mm).clamp(0., op.wall_tolerance_mm)
}

fn named_move((id, reason): &(u64, String)) -> String {
    format!("motion {id}: {reason}")
}

/// Every move against the part: its deviation allowed on the wall, the
/// ordinary tolerance everywhere else. The first that is not proven.
fn prove(
    op: &SwarfOperation,
    tool: &PreparedAssembly,
    laid: &Laid,
    motions: &[Motion],
    report: &mut SwarfReport,
    cancel: &impl CancelSignal,
) -> Result<Option<(u64, String)>, String> {
    let mut first = None;
    let into = into_wall(op, laid);
    let (whole, split) = if let Some(part) = &op.part {
        let walls = CertifiedWalls::new(laid.rulings.clone(), into, laid.wall_error_mm);
        (
            ObliqueSurface::new(part, cancel)?,
            walls.split(part, cancel)?,
        )
    } else {
        let (triangles, bend) = faceted(&laid.rulings, op.gouge_tolerance_mm / 4.);
        let mesh = mesh_of(triangles, bend);
        let split = WallSplit {
            into_mm: into,
            wall: Some(ObliqueSurface::new(&mesh, cancel)?),
            rest: None,
        };
        (ObliqueSurface::new(&mesh, cancel)?, split)
    };
    let frame = WorkFrame::identity();
    for motion in motions {
        let pose = PoseMove::of(motion, &frame, op.tolerance_mm, None)?;
        let (found, name) = split.check_move(
            &whole,
            tool,
            &pose,
            op.gouge_tolerance_mm,
            op.holder_clearance_mm,
            PROOF_TESTS,
            cancel,
        )?;
        match found {
            PoseClearance::Clear => report.proven_moves += 1,
            PoseClearance::Gouge {
                depth_mm, point, ..
            } => {
                let certified = if name == WALL { into } else { 0. };
                let allowed = certified + op.gouge_tolerance_mm;
                if depth_mm <= allowed {
                    // Its flutes might: it is a part above them.
                    return Err(format!(
                        "swarf {}: near ({:.3}, {:.3}, {:.3}) a part of the tool above its flutes comes to the {name}, from which holder_clearance_mm {} keeps it: where the wall is higher than the flutes, use a cutter with a neck slimmer than its flutes, longer flutes, or a longer stickout if it is the holder",
                        op.id, point[0], point[1], point[2], op.holder_clearance_mm
                    ));
                }
                return Err(format!(
                    "swarf {}: near ({:.3}, {:.3}, {:.3}) the tool comes {depth_mm:.4} mm into the {name}, where {allowed:.4} mm is allowed: raise the cutter's end or hold it on the floor, use a smaller cutter or lead radius, or a longer stickout if it is the shank or holder",
                    op.id, point[0], point[1], point[2]
                ));
            }
            PoseClearance::Unproven { reason, .. } => {
                report.unproven_moves += 1;
                first.get_or_insert((motion.id, reason));
            }
        }
    }
    Ok(first)
}

/// The wall between its rulings as triangles, and how far they are from it: a
/// bilinear patch leaves either of the two triangles on its corners by at
/// most a quarter of its twist.
fn faceted(rulings: &[[Vec3; 2]], error_mm: f64) -> (Vec<[Vec3; 3]>, f64) {
    let mut out = vec![];
    let mut bend = 0f64;
    for w in rulings.windows(2) {
        let twist = norm(sub(sub(w[1][1], w[1][0]), sub(w[0][1], w[0][0]))) / 4.;
        let rows = (twist / error_mm).ceil().clamp(1., 1024.) as usize;
        bend = bend.max(twist / rows as f64);
        let at = |i: usize, k: usize| lerp(w[i][0], w[i][1], k as f64 / rows as f64);
        for k in 0..rows {
            let quad = [at(0, k), at(1, k), at(1, k + 1), at(0, k + 1)];
            out.push([quad[0], quad[1], quad[2]]);
            out.push([quad[0], quad[2], quad[3]]);
        }
    }
    (out, bend)
}

// What a run's own checks may know of a certificate.

/// A swarf operation whose certificate a run's checks are to know of although
/// the run does not plan it: a program read back, or walls that a setup before
/// this one cut.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SwarfWalls<G = SurfaceMesh> {
    pub operation: SwarfOperation<G>,
    pub tool: ToolAssembly,
    /// Places the operation's coordinates in the stock's.
    pub frame: WorkFrame,
    /// Cut by a setup before this run: no move of this run is its.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub earlier: bool,
}
impl<G> SwarfWalls<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<SwarfWalls<H>, E> {
        Ok(SwarfWalls {
            operation: self.operation.map_geometry(f)?,
            tool: self.tool,
            frame: self.frame,
            earlier: self.earlier,
        })
    }
}

/// A certified deviation that a run's checks allowed on a swarf operation's
/// own walls, and nowhere else.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WallDeviation {
    pub operation: String,
    /// The operation is of a setup before this run.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub earlier: bool,
    /// The deepest its cut goes into its walls, certified.
    pub certified_mm: f64,
    /// The operation's own `wall_tolerance_mm`, which bounds it.
    pub wall_tolerance_mm: f64,
    /// The moves of this run (since it was resumed, if it was) that were
    /// proven only with it.
    pub moves: u64,
}

/// The walls of a swarf operation and how deep its cut goes into them, worked
/// out again from the operation: a check takes no number from a report.
#[derive(Clone, Debug)]
pub(crate) struct CertifiedWalls {
    rulings: Vec<[Vec3; 2]>,
    /// The deepest cut into the walls, their own error included.
    pub into_mm: f64,
    /// The walls that were asked for are within this of the rulings'.
    wall_error_mm: f64,
    /// The box that holds the rulings.
    low: Vec3,
    high: Vec3,
}
impl CertifiedWalls {
    fn new(rulings: Vec<[Vec3; 2]>, into_mm: f64, wall_error_mm: f64) -> Self {
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in rulings.iter().flatten() {
            for k in 0..3 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
        }
        Self {
            rulings,
            into_mm,
            wall_error_mm,
            low,
            high,
        }
    }
    /// The certificate of an operation, its walls in its own coordinates.
    pub fn of(
        op: &SwarfOperation,
        assembly: &ToolAssembly,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let positive = |v: f64| v.is_finite() && v > 0. && v <= 1e6;
        if op.walls.is_empty()
            || op.tool != assembly.id
            || ![op.wall_tolerance_mm, op.lead_radius_mm, op.lead_angle_deg]
                .into_iter()
                .chain(op.depth_mm)
                .all(positive)
            || op.lead_angle_deg > 90.
            || !(0. ..=1e6).contains(&op.allowance_mm)
            || !(1e-7..=0.01).contains(&op.tolerance_mm)
        {
            return Err(format!(
                "swarf {}: its walls cannot be certified for the checks: it needs walls, its own tool, positive tolerances, leads and depth, and an allowance that is not negative",
                op.id
            ));
        }
        let tool = assembly.prepare()?;
        let body = Body::of(tool.cutter(), op.allowance_mm)?;
        let laid = lay_within(op, tool.cutter(), &body, cancel)?;
        let into_mm = into_wall(op, &laid);
        Ok(Self::new(laid.rulings, into_mm, laid.wall_error_mm))
    }
    /// The same walls in the coordinates `frame` places these in.
    pub fn placed(&self, frame: &WorkFrame) -> Self {
        let rulings = self.rulings.iter();
        Self::new(
            rulings.map(|r| r.map(|p| frame.to_design(p))).collect(),
            self.into_mm,
            self.wall_error_mm,
        )
    }
    /// How far a place is beyond what the certified cut reaches of the walls,
    /// at the least and at the most; infinite where that is far.
    pub fn beyond(&self, x: Vec3) -> [f64; 2] {
        // Numeric safety: a millimetre past that nothing asks how far.
        let reach = self.into_mm + self.wall_error_mm + 1.;
        let near = (0..3).all(|k| (self.low[k] - reach..=self.high[k] + reach).contains(&x[k]));
        let found = near
            .then(|| wall::nearest(&self.rulings, 0..self.rulings.len() - 1, x))
            .flatten();
        found.map_or([f64::INFINITY; 2], |f| {
            let over = f.distance - self.into_mm;
            [over - self.wall_error_mm, over + self.wall_error_mm]
        })
    }
    /// A surface of the part sorted into these walls and the rest of it.
    pub fn split(
        &self,
        surface: &SurfaceMesh,
        cancel: &impl CancelSignal,
    ) -> Result<WallSplit, String> {
        let error = surface.surface_error_mm;
        // The part's facets of the wall are within this of its rulings.
        let near = self.into_mm + self.wall_error_mm + error + 1e-6;
        let [wall, rest] = proof::split(&surface.triangles, &self.rulings, near, cancel)?;
        let index = |triangles: Vec<[Vec3; 3]>| {
            (!triangles.is_empty())
                .then(|| ObliqueSurface::new(&mesh_of(triangles, error), cancel))
                .transpose()
        };
        Ok(WallSplit {
            into_mm: self.into_mm,
            wall: index(wall)?,
            rest: index(rest)?,
        })
    }
}

/// What a check calls the two sorts of a part's facets.
const WALL: &str = "wall";
const REST: &str = "rest of the part";

/// The part's surface sorted into a swarf operation's own walls and the rest.
pub(crate) struct WallSplit {
    into_mm: f64,
    wall: Option<ObliqueSurface>,
    rest: Option<ObliqueSurface>,
}
impl WallSplit {
    /// `ObliqueSurface::check_move` with the certified deviation allowed to
    /// the cutter's side on the walls, on top of the gouge tolerance that
    /// holds everywhere, and which facets it is about. `whole` is the surface
    /// that was split.
    #[allow(clippy::too_many_arguments)]
    pub fn check_move(
        &self,
        whole: &ObliqueSurface,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        gouge_tolerance_mm: f64,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(PoseClearance, &'static str), String> {
        // The rest first: a cut there is the one to report.
        let rest = self.rest.as_ref().map(|surface| PartPiece {
            name: REST,
            surface,
            depth_mm: gouge_tolerance_mm,
            end_mm: None,
        });
        let wall = self.wall.as_ref().map(|surface| PartPiece {
            name: WALL,
            surface,
            depth_mm: self.into_mm + gouge_tolerance_mm,
            end_mm: Some(gouge_tolerance_mm),
        });
        let pieces: Vec<PartPiece<'_>> = rest.into_iter().chain(wall).collect();
        whole.check_pieces(&pieces, tool, pose, clearance_mm, max_tests, cancel)
    }
}

fn mesh_of(triangles: Vec<[Vec3; 3]>, surface_error_mm: f64) -> SurfaceMesh {
    SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: triangles.into(),
        surface_error_mm,
        source: serde_json::Value::Null,
    }
}
