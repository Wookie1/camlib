//! Bevel cutting with a plasma torch or laser on a tilting head (#19;
//! `docs/multi-axis.md` 9.2).
//!
//! An edge may carry a V, A, Y, X or K bevel, as cutting practice names them
//! (Hypertherm, "Plasma Bevel Cutting FAQs": a V "protrudes on the bottom
//! edge", an A "on top", an X is "a combination of A and V", a top Y "a V
//! bevel that doesn't extend through the plate, leaving a vertical face at
//! the bottom", a bottom Y the opposite, a K the two Ys with "a vertical
//! land in the middle"; Hypertherm EDGE Connect Installation and Setup
//! Manual 809340 r1, "Types of bevel cuts", pp. 247-248). Each face of an
//! edge is one pass; the order of the passes is the caller's, since it shows
//! on the part (the same manual, p. 250, "Rounded edges on Y Top cuts").
//!
//! **Where the beam runs.** A pass's face is a plane over a line and a cone
//! over an arc, `slope` = tan of the bevel's angle across the edge for each
//! mm of height. The beam is a cylinder of the kerf's width, so its axis is
//! half a kerf square to the face, which is `kerf / (2 cos)` across the edge
//! at the top of the sheet and at the bottom alike: on a line because the
//! two are parallel, and on an arc because a cone moved along its own
//! normals is the same cone moved along its axis (every normal of a cone
//! makes one angle with it), so the axis sweeps a cone of the same angle and
//! the offset at both faces is exact, not a chord's.
//!
//! **Corners.** The head cannot change its tilt or its direction on the part.
//! At an outside corner, and where a face steps back, the cut runs on past
//! the end of the edge, turns in the scrap and comes back before the next
//! edge (a "linear corner loop", 809340 r5.2, p. 270, where a loop too small
//! clips the corner). The loop leaves the one edge on past the corner, square
//! out of the kerf or between the two, comes to the next edge likewise, and
//! the head turns between; of all of these, in every size, the shortest that
//! is proven clear of every part, on the sheet and out of the avoid areas is
//! cut. A head that follows the path (`HeadTurn::Follows`) goes round on an
//! arc instead (the same page's "arc corner loop").
//! At an inside corner there is no scrap beyond the corner, and none is
//! needed: a beam that leans within the plane of the face it cuts stays
//! against that face along its whole length, so it leans over, on the way
//! into the corner, to the line the two faces meet in, stands against both
//! at once and leans back on the way out along the next face.
//!
//! **Proof.** Every fed move is proven clear of every part's finished side
//! faces, all of them, by the beam's cylinder through the whole sheet
//! (`bevel/proof.rs`), and on the sheet with its kerf; every pierce keeps
//! the pierce clearance and stands on plate no earlier kerf has opened. The
//! scrap a pass leaves is taken to be still lying there: the torch is held
//! above the whole sheet wherever it goes.
use super::{Lead, add, cross, lead_arcs, leads};
use crate::{
    kinematics::{PoseMove, turn_between},
    limits::PreparedLimits,
    motion::{AxisLaw, Curve, Event, Motion, MoveKind, Vec3, WorkFrame},
    planar::{Component, ConstructionOptions, PlanarRegion, PreparedRegion},
    pocket::{ResidualStatus, Stroke},
    stock::{CancelSignal, Stock, StockSpec},
    tool::{CutterShape, ToolAssembly, valid_id},
};
pub(crate) use proof::apart_along;
use proof::{Kerfs, Near, Parts};
use serde::{Deserialize, Serialize};
use shape::{Course, Edge, P2, Plane, Profile};
use std::{
    collections::VecDeque,
    f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, PI, TAU},
};

mod beam;
mod proof;
mod shape;
pub use beam::beam_sweep;
pub use shape::CutFace;

/// Corners that turn by no more than this (rad, 10 degrees) between two
/// edges of one bevel are a curve drawn as short lines: the beam rolls round
/// them where that is clear of the part, instead of looping at each.
const ROLL_RAD: f64 = PI / 18.;

/// The ways a corner loop leaves the one edge and comes to the next, along the
/// edge and out of its kerf: on past the corner, square out, and between.
const WAYS: [P2; 3] = [[1., 0.], [0., 1.], [FRAC_1_SQRT_2, FRAC_1_SQRT_2]];
/// How much a loop's size grows from one try to the next.
const GROWTH: f64 = 1.5;
/// Halvings between the last size that failed and the first that is clear.
const HALVINGS: usize = 6;

/// A bevel's faces. Angles are from the vertical, in degrees; depths and
/// lands are measured straight down through the sheet.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum BevelShape {
    /// One face through the whole thickness, the top edge cut back: the part
    /// is widest at the bottom.
    V { angle_deg: f64 },
    /// One face through the whole thickness, the bottom edge cut back.
    A { angle_deg: f64 },
    /// The top edge cut back, down to a vertical land at the bottom.
    YTop { angle_deg: f64, land_mm: f64 },
    /// The bottom edge cut back, up to a vertical land at the top.
    YBottom { angle_deg: f64, land_mm: f64 },
    /// Both edges cut back to a knife edge `top_depth_mm` below the top.
    X {
        top_angle_deg: f64,
        bottom_angle_deg: f64,
        top_depth_mm: f64,
    },
    /// Both edges cut back to a land that starts `top_depth_mm` below the
    /// top.
    K {
        top_angle_deg: f64,
        bottom_angle_deg: f64,
        top_depth_mm: f64,
        land_mm: f64,
    },
}

/// Where the finished edge has the drawing's size.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Drawn {
    /// At the sheet's top.
    Top,
    /// At its bottom.
    Bottom,
    /// At the land, or the knife edge of a bevel without one: the widest
    /// place of the part.
    Land,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bevel {
    pub shape: BevelShape,
    pub drawn: Drawn,
    /// The feed of its tilted passes, measured along the sheet's top. The
    /// tilted beam goes through more plate than a straight one (the report's
    /// `beam_through_mm`), so it is never taken from the straight cut's.
    pub feed_mm_min: f64,
}

/// The edges a bevel is put on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EdgeChoice {
    All,
    Outlines,
    Holes,
    /// One loop: a part's outline, or its hole `hole`.
    Loop {
        part: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        hole: Option<usize>,
    },
    /// The edges these points lie on, one edge each. Lines in line with each
    /// other and arcs of one circle are one edge.
    Edges {
        points_mm: Vec<P2>,
    },
}

/// One line of the bevel list. Later lines take edges from earlier ones.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BevelOn {
    pub on: EdgeChoice,
    /// None: a straight cut.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bevel: Option<Bevel>,
}

/// Over which cuts the torch height control is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HeightControlOn {
    #[default]
    Off,
    /// The cuts whose beam stands straight.
    Straight,
    /// Tilted cuts too: only for a controller whose manual documents its
    /// height control for a tilted torch (for instance Hypertherm EDGE
    /// Connect, 809340 r1, p. 134: "Sample arc voltage should be used for
    /// 'I' cutting and bevel cutting").
    All,
}

/// How the head turns while the beam is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HeadTurn {
    /// Any way that is proven clear: both joints at once between two edges,
    /// and leaning into an inside corner.
    #[default]
    Free,
    /// Square to the path and at one tilt round every curve, leads and corner
    /// loops included; the tilt changes only along a straight stretch. For a
    /// control whose rotator follows the path by itself (Hypertherm EDGE
    /// Connect Programmer Reference 809550 r6.1: `M29`, "automatic control of
    /// C axis", p. 13, and `G01 X Y A`, p. 76).
    Follows,
}

/// What becomes of the piece a hole's first pass cuts free.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Slug {
    /// It stays where it lies (a water table, a close grate): the later
    /// passes pierce it.
    Stays,
    /// It falls: the later passes fire in the open hole (`BeamStart`).
    Falls,
}

fn full_power() -> f64 {
    100.
}
fn boundary_tolerance() -> f64 {
    0.01
}
fn looped() -> bool {
    true
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BevelCutOperation {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    pub id: String,
    /// A beam tool: its cutter diameter is the kerf width, square to the
    /// beam.
    pub tool: String,
    /// The parts to keep, each an outer boundary with holes.
    pub parts: PlanarRegion,
    pub bevels: Vec<BevelOn>,
    /// The order an edge's faces are cut in. Needed as soon as an edge has
    /// more than one, and then names every face it has.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pass_order: Vec<CutFace>,
    /// The feed of straight cuts.
    pub feed_mm_min: f64,
    /// The nozzle's distance from the sheet's top along the beam: while
    /// cutting, and while piercing.
    pub cut_height_mm: f64,
    pub pierce_height_mm: f64,
    /// The nozzle's height above the sheet's top between cuts.
    pub travel_height_mm: f64,
    /// The feed from the pierce height to the cut height.
    pub plunge_mm_min: f64,
    /// The least gap between the sheet's top and any part of the torch, at
    /// every tilt: the low side of a tilted nozzle counts.
    pub torch_clearance_mm: f64,
    /// Dwell after the beam turns on, before moving.
    #[serde(default)]
    pub pierce_delay_s: f64,
    #[serde(default = "full_power")]
    pub power_percent: f64,
    pub lead_in: Lead,
    pub lead_out: Lead,
    /// Keep cutting this far past the start of a loop that is started on an
    /// edge.
    #[serde(default)]
    pub overcut_mm: f64,
    /// Smallest distance from a pierce to any part, beyond half the kerf.
    /// Default: the kerf width.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pierce_clearance_mm: Option<f64>,
    #[serde(default)]
    pub height_control: HeightControlOn,
    /// Where a corner has no room for a loop: stop, turn the head above the
    /// sheet and pierce again. False: such a corner refuses the cut.
    #[serde(default)]
    pub repierce_corners: bool,
    /// False: no corner is looped, and the cut stops past every corner the
    /// beam must turn at, for a rotator without the travel for the loops.
    /// Needs `repierce_corners`.
    #[serde(default = "looped")]
    pub corner_loops: bool,
    /// How the head may turn while it cuts.
    #[serde(default)]
    pub head: HeadTurn,
    /// Needed when a hole is cut in more than one pass.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slug: Option<Slug>,
    /// Default: outlines clockwise and holes counter-clockwise, as
    /// `ThermalCut`.
    #[serde(default)]
    pub reverse: bool,
    #[serde(default = "boundary_tolerance")]
    pub boundary_tolerance_mm: f64,
    pub tolerance_mm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
}

/// One face cut on one or more edges of a loop: what its cutting data must
/// be for, and where the beam runs.
#[derive(Clone, Debug, Serialize)]
pub struct FaceReport {
    pub part: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole: Option<usize>,
    /// The pass it is cut in (0: the first).
    pub pass: usize,
    pub face: CutFace,
    pub angle_deg: f64,
    pub edges: usize,
    /// The plate the beam goes through: the thickness over the cosine of
    /// the angle.
    pub beam_through_mm: f64,
    /// The kerf's width across the edge, at the sheet's top and bottom.
    pub kerf_across_mm: f64,
    /// The beam's axis from the drawn edge, toward the scrap, at the
    /// sheet's top and at its bottom.
    pub path_offset_top_mm: f64,
    pub path_offset_bottom_mm: f64,
    pub feed_mm_min: f64,
}

/// A change of the beam's direction at a corner.
#[derive(Clone, Debug, Serialize)]
pub struct CornerReport {
    /// The corner as drawn.
    pub at_mm: P2,
    pub pass: usize,
    pub kind: CornerKind,
    /// The path of the nozzle there.
    pub length_mm: f64,
    /// The greatest angle of the beam from the vertical there, and the
    /// plate it goes through at it.
    pub angle_deg: f64,
    pub beam_through_mm: f64,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CornerKind {
    /// A loop in the scrap.
    Loop,
    /// The beam leant into an inside corner and out again.
    Leant,
    /// Rolled round, a curve drawn as short lines.
    Rolled,
    /// Stopped, turned above the sheet and pierced again.
    Repierced,
}

#[derive(Debug, Serialize)]
pub struct BevelCutReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub kerf_mm: f64,
    /// What the beam keeps from the finished face beyond half a kerf,
    /// square to it.
    pub boundary_allowance_mm: f64,
    pub parts: usize,
    pub loops: usize,
    pub passes: usize,
    pub pierces: usize,
    /// Passes fired in an open hole instead of pierced (`slug`).
    pub open_starts: usize,
    /// How often the beam, on, runs across a kerf of an earlier firing, where
    /// it has no plate under it for a moment: a later pass of an edge on its
    /// leads, and at the corners, where it runs on past the part and comes
    /// back. Of each firing, at the face of the sheet, top or bottom, where
    /// it crosses more often.
    pub kerf_crossings: usize,
    /// Loop order: (part index, hole index or None for the outline).
    pub order: Vec<(usize, Option<usize>)>,
    pub faces: Vec<FaceReport>,
    pub corners: Vec<CornerReport>,
    /// The greatest angle of the beam from the vertical, and the plate it
    /// goes through at it.
    pub max_angle_deg: f64,
    pub max_beam_through_mm: f64,
    /// The least gap between the torch and the sheet's top while cutting.
    pub torch_gap_mm: f64,
    /// Every cut, corner loops included, without leads; and the loops' own.
    pub cut_length_mm: f64,
    pub corner_length_mm: f64,
    pub rapid_length_mm: f64,
    /// Every fed move at its programmed feed, in seconds: nominal, without
    /// the rotary joints' own limits.
    pub feed_seconds: f64,
    pub dwell_seconds: f64,
    pub loops_completed: usize,
    pub diagnostics: Vec<String>,
}

/// The beam's axis where it crosses the sheet's top and its bottom.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stand {
    top: P2,
    bottom: P2,
}
impl Stand {
    fn moved(&self, way: P2, by: f64) -> Self {
        Self {
            top: add(self.top, way, by),
            bottom: add(self.bottom, way, by),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    LeadIn,
    Edge,
    Corner,
    LeadOut,
}

/// A fed move of the nozzle.
#[derive(Clone, Debug)]
struct Leg {
    curve: Curve,
    axis: AxisLaw,
    feed: f64,
    part: Part,
    /// The vertical part of the beam's direction where it leans most.
    upright: f64,
}
impl Leg {
    fn length(&self) -> f64 {
        let (a, b) = (self.curve.start(), self.curve.end());
        match self.curve {
            Curve::Arc {
                center, sweep_rad, ..
            } => metallic::hypot(a[0] - center[0], a[1] - center[1]) * sweep_rad.abs(),
            _ => distance(a, b),
        }
    }
}
fn distance(a: Vec3, b: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2])
}

/// A face as one pass cuts it.
#[derive(Clone, Copy, Debug)]
struct Pass {
    plane: Plane,
    /// The beam's axis from the finished face, and half the kerf, both
    /// across the edge.
    shift: f64,
    half: f64,
    feed: f64,
}
impl Pass {
    /// The beam's axis from the drawn edge at height `z`.
    fn axis(&self, z: f64) -> f64 {
        self.plane.at(z) + self.shift
    }
    /// The kerf's side toward the part.
    fn rim(&self, z: f64) -> f64 {
        self.axis(z) - self.half
    }
}

struct Loop {
    part: usize,
    hole: Option<usize>,
    edges: Vec<Edge>,
    /// Per edge, its faces in the order they are cut.
    passes: Vec<Vec<Pass>>,
}
impl Loop {
    fn name(&self) -> String {
        format!(
            "part {} {}",
            self.part,
            self.hole.map_or("outline".into(), |h| format!("hole {h}"))
        )
    }
    fn pass(&self, edge: usize, pass: usize) -> Option<Pass> {
        self.passes[edge].get(pass).copied()
    }
    /// The face of `edge` that a neighbour's cut of `face` ends against,
    /// where `edge` itself is not cut in that pass: any of its faces keeps
    /// all of it on one side.
    fn beside(&self, edge: usize, face: CutFace) -> Pass {
        let own = &self.passes[edge];
        *own.iter()
            .find(|p| p.plane.face == face)
            .or_else(|| own.iter().find(|p| p.plane.face == CutFace::Land))
            .unwrap_or(&own[0])
    }
    fn perimeter(&self) -> f64 {
        self.edges
            .iter()
            .map(|e| match e.course {
                Course::Line { length, .. } => length,
                Course::Arc { radius, turn, .. } => radius * turn.abs(),
            })
            .sum()
    }
}

/// Where a chain of cuts begins or ends: the beam, the direction of travel
/// and the scrap's side there.
#[derive(Clone, Copy, Debug)]
struct End {
    stand: Stand,
    tangent: P2,
    normal: P2,
    /// In an inside corner: the way out into the scrap between the faces.
    leave: Option<P2>,
}

/// How a pass goes from one edge to the next.
struct Joint {
    at: P2,
    /// How far along the one edge its cut ends and along the next one its
    /// cut begins, when the beam leaves the part between them.
    end: f64,
    start: f64,
    /// The cut may also begin or end here in the scrap: an outside corner.
    outside: bool,
    /// The cut goes on without leaving the part.
    through: Option<Through>,
}
struct Through {
    end: f64,
    start: f64,
    /// Into the corner along the one edge, and out along the next.
    into: Vec<Leg>,
    away: Vec<Leg>,
    corner: Option<(Stand, P2)>,
    kind: Option<CornerKind>,
}

/// A chain's leads, proven where they are.
struct Leads {
    pierce: Stand,
    lead_in: Vec<Leg>,
    lead_out: Vec<Leg>,
}

/// One firing of the beam.
struct Chain {
    pierce: Stand,
    legs: Vec<Leg>,
    open: bool,
}

/// How the head turns on the stretch across a corner loop, in the order they
/// are tried.
#[derive(Clone, Copy)]
enum Swing {
    /// About the vertical, its tilt kept, the short way round.
    Short,
    /// The beam's shortest turn from the one direction to the other.
    Direct,
    /// About the vertical, the long way round.
    Long,
}
/// A place the beam reaches straight from the edge it leaves (or comes
/// straight to the next edge from), its direction kept, proven clear on the
/// way: which of `WAYS`, and the size's place in the list.
struct Aside {
    way: usize,
    step: usize,
    stand: Stand,
}

struct Planner<'a, C: CancelSignal> {
    op: &'a BevelCutOperation,
    limits: Option<PreparedLimits>,
    parts: Parts,
    kerfs: Kerfs,
    top: f64,
    bottom: f64,
    thickness: f64,
    /// Half the kerf.
    half: f64,
    /// What the beam keeps from a finished face beyond that, square to it,
    /// and what of it the proof asks for.
    spare: f64,
    margin: f64,
    needed: f64,
    pierce_clearance: f64,
    /// The torch's outline: height above the nozzle, radius.
    torch: Vec<[f64; 2]>,
    sheet: [P2; 2],
    corners: Vec<CornerReport>,
    /// How often the beam has run across a kerf cut before.
    crossings: usize,
    diagnostics: Vec<String>,
    cancel: &'a C,
}

fn unit(v: P2) -> Option<P2> {
    let n = metallic::hypot(v[0], v[1]);
    (n > 1e-9).then(|| [v[0] / n, v[1] / n])
}
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
/// `p` turned about `center`, counter-clockwise.
fn turned(p: P2, center: P2, angle: f64) -> P2 {
    let (sin, cos) = metallic::sincos(angle);
    let u = [p[0] - center[0], p[1] - center[1]];
    [
        center[0] + cos * u[0] - sin * u[1],
        center[1] + sin * u[0] + cos * u[1],
    ]
}

impl<C: CancelSignal> Planner<'_, C> {
    /// The beam's direction, nozzle side.
    fn axis(&self, s: &Stand) -> Vec3 {
        let d = [s.top[0] - s.bottom[0], s.top[1] - s.bottom[1]];
        let lean = metallic::hypot(d[0], d[1]);
        // Rounding of a straight beam's two ends is no tilt.
        if lean <= 1e-11 {
            return [0., 0., 1.];
        }
        let n = metallic::hypot(lean, self.thickness);
        [d[0] / n, d[1] / n, self.thickness / n]
    }
    /// The nozzle, `height` from the sheet's top along the beam.
    fn nozzle(&self, s: &Stand, height: f64) -> Vec3 {
        let a = self.axis(s);
        if a == [0., 0., 1.] {
            return [s.top[0], s.top[1], self.top + height];
        }
        [
            s.top[0] + height * a[0],
            s.top[1] + height * a[1],
            self.top + height * a[2],
        ]
    }
    fn law(&self, a: Vec3, b: Vec3) -> Result<AxisLaw, String> {
        if a == [0., 0., 1.] && b == a {
            Ok(AxisLaw::Fixed)
        } else {
            turn_between(a, b)
        }
    }
    /// The move from one stand to another: none when they are one, an error
    /// when the beam would turn with the nozzle standing still, which has no
    /// feed.
    fn leg(&self, a: &Stand, b: &Stand, feed: f64, part: Part) -> Result<Option<Leg>, String> {
        let (from, to) = (
            self.nozzle(a, self.op.cut_height_mm),
            self.nozzle(b, self.op.cut_height_mm),
        );
        let (start, end) = (self.axis(a), self.axis(b));
        if distance(from, to) < 1e-6 {
            if distance(start, end) < 1e-9 {
                return Ok(None);
            }
            return Err("the beam would turn about a nozzle that stands still".into());
        }
        Ok(Some(Leg {
            curve: Curve::Line {
                start: from,
                end: to,
            },
            axis: self.law(start, end)?,
            feed,
            part,
            upright: start[2].min(end[2]),
        }))
    }
    fn path(&self, stands: &[Stand], feed: f64, part: Part) -> Result<Vec<Leg>, String> {
        let mut legs = vec![];
        for w in stands.windows(2) {
            legs.extend(self.leg(&w[0], &w[1], feed, part)?);
        }
        Ok(legs)
    }
    fn stand(&self, edge: &Edge, pass: &Pass, q: f64) -> Stand {
        Stand {
            top: edge.at(q, pass.axis(self.thickness)),
            bottom: edge.at(q, pass.axis(0.)),
        }
    }
    /// The cut along an edge.
    fn along(&self, edge: &Edge, pass: &Pass, q0: f64, q1: f64) -> Result<Vec<Leg>, String> {
        let (a, b) = (self.stand(edge, pass, q0), self.stand(edge, pass, q1));
        let Course::Arc { center, turn, .. } = edge.course else {
            return self.path(&[a, b], pass.feed, Part::Edge);
        };
        if q1 - q0 <= 1e-9 {
            return Ok(vec![]);
        }
        let way = turn.signum();
        if pass.plane.slope == 0. {
            // A straight beam runs the arc itself.
            let r = edge.radius_at(pass.axis(0.));
            if r <= 1e-6 {
                return Err(format!(
                    "the arc about ({:.3}, {:.3}) has no room for the kerf: its radius must be more than {:.3} mm",
                    center[0], center[1], pass.shift
                ));
            }
            let z = self.top + self.op.cut_height_mm;
            let count = ((q1 - q0) / PI - 1e-9).ceil().max(1.) as usize;
            let at = |k: usize| {
                let p = edge.at(q0 + (q1 - q0) * k as f64 / count as f64, pass.axis(0.));
                [p[0], p[1], z]
            };
            return Ok((0..count)
                .map(|k| Leg {
                    curve: Curve::Arc {
                        start: at(k),
                        end: at(k + 1),
                        center: [center[0], center[1], z],
                        plane: crate::motion::Plane::Xy,
                        sweep_rad: way * (q1 - q0) / count as f64,
                    },
                    axis: AxisLaw::Fixed,
                    feed: pass.feed,
                    part: Part::Edge,
                    upright: 1.,
                })
                .collect());
        }
        // A tilted beam turns about the arc's own axis, so its direction is
        // the cone's at every moment; only the nozzle runs chords, and every
        // point of the beam is off its circle by no more than the nozzle is.
        let above = self.thickness + self.op.cut_height_mm * pass.plane.cos();
        let nozzle = edge.radius_at(pass.axis(above));
        let cut = edge.radius_at(pass.axis(self.thickness));
        let most = (2. * self.margin / nozzle.abs().max(1e-9))
            .sqrt()
            .min(FRAC_PI_4);
        let count = ((q1 - q0) / most).ceil().max(1.) as usize;
        // The feed is along the sheet's top; the nozzle runs another radius.
        let feed = if cut.abs() > 1e-6 {
            pass.feed * (nozzle / cut).abs()
        } else {
            pass.feed
        };
        (0..count)
            .map(|k| {
                let at = |k: usize| {
                    self.stand(edge, pass, q0 + (q1 - q0) * k as f64 / count as f64)
                };
                let (a, b) = (at(k), at(k + 1));
                let (start, end) = (
                    self.nozzle(&a, self.op.cut_height_mm),
                    self.nozzle(&b, self.op.cut_height_mm),
                );
                if distance(start, end) < 1e-6 {
                    return Err(format!(
                        "on the arc about ({:.3}, {:.3}) the tilted nozzle stands over the centre and would only turn in place, which has no feed; change cut_height_mm a little",
                        center[0], center[1]
                    ));
                }
                let axis = self.axis(&a);
                Ok(Leg {
                    curve: Curve::Line { start, end },
                    axis: AxisLaw::Turn {
                        start: axis,
                        about: [0., 0., 1.],
                        angle_rad: way * (q1 - q0) / count as f64,
                    },
                    feed,
                    part: Part::Edge,
                    upright: axis[2],
                })
            })
            .collect()
    }

    fn pose(&self, leg: &Leg) -> Result<PoseMove, String> {
        let motion = Motion {
            id: 1,
            operation: self.op.id.clone(),
            tool: self.op.tool.clone(),
            kind: MoveKind::Cut,
            curve: leg.curve.clone(),
            feed_mm_min: Some(leg.feed),
            axis: leg.axis,
        };
        PoseMove::of(&motion, &WorkFrame::identity(), self.op.tolerance_mm, None)
    }
    /// The beam of a move keeps half a kerf, and the parts' own error, from
    /// every finished face.
    fn clear(&self, leg: &Leg) -> Result<Result<(), Near>, String> {
        self.parts.clear(
            &self.pose(leg)?,
            self.bottom - self.half,
            self.needed,
            self.margin / 32.,
            self.cancel,
        )
    }
    /// How far the kerf of a move stands past the sheet's edge, at its worst
    /// place at the sheet's top or bottom; none where it is on the sheet.
    fn off(&self, leg: &Leg) -> Result<Option<(P2, f64)>, String> {
        let pose = self.pose(leg)?;
        let count = match leg.curve {
            Curve::Line { .. } if pose.fixed_axis() => 1,
            Curve::Line { .. } => 32,
            _ => 256,
        };
        let mut worst: Option<(P2, f64)> = None;
        for k in 0..count {
            let piece = pose.piece(k as f64 / count as f64, (k + 1) as f64 / count as f64)?;
            let turn = 2. * piece.axis_error_rad;
            let upright = piece.start.axis[2].min(piece.end.axis[2]);
            let climb = (piece.end.tip[2] - piece.start.tip[2]).abs();
            for z in [self.top, self.bottom] {
                let drop = (piece.start.tip[2].max(piece.end.tip[2]) - z).max(0.);
                // Between the piece's two ends the beam's foot at `z`,
                // tip - drop (axis' level part / upright), strays from its
                // chord by an eighth of its second derivative: that part
                // changes by at most turn / upright^2 and bends by
                // 2 turn^2 / upright^3.
                let stray = piece.tip_error_mm
                    + drop * turn * turn / (4. * upright.powi(3))
                    + climb * turn / (4. * upright.powi(2));
                for p in [&piece.start, &piece.end] {
                    let l = (p.tip[2] - z) / p.axis[2];
                    for (axis, along) in [(0, p.axis[0]), (1, p.axis[1])] {
                        let at = p.tip[axis] - l * along;
                        // The tilted cylinder's cut across the level z.
                        let reach = self.half * metallic::hypot(1., along / p.axis[2]) + stray;
                        let past = (self.sheet[0][axis] - (at - reach))
                            .max(at + reach - self.sheet[1][axis]);
                        if past > self.op.tolerance_mm && worst.is_none_or(|w| past > w.1) {
                            let foot = [p.tip[0] - l * p.axis[0], p.tip[1] - l * p.axis[1]];
                            worst = Some((foot, past));
                        }
                    }
                }
            }
        }
        Ok(worst)
    }
    /// The kerf of a move keeps the machining limits.
    fn allowed(&self, leg: &Leg) -> Result<bool, String> {
        match &self.limits {
            Some(limits) => kept(
                limits,
                &self.pose(leg)?,
                [self.bottom, self.top],
                self.half,
                self.cancel,
            ),
            None => Ok(true),
        }
    }
    /// A move may be cut in the scrap: on the sheet, within the limits and
    /// clear of every part.
    fn all_free(&self, legs: &[Leg]) -> Result<bool, String> {
        for leg in legs {
            if self.off(leg)?.is_some() || !self.allowed(leg)? || self.clear(leg)?.is_err() {
                return Ok(false);
            }
        }
        Ok(true)
    }
    /// A quick look at a move, from its middle out. False: some place of it
    /// is not clear of a part, and the proof would fail. True says nothing.
    fn glimpse(&self, leg: &Leg) -> Result<bool, String> {
        let pose = self.pose(leg)?;
        for k in [4, 2, 6, 1, 3, 5, 7] {
            let at = pose.pose(f64::from(k) / 8.)?;
            let l = (at.tip[2] - self.bottom + self.half) / at.axis[2];
            let foot: Vec3 = std::array::from_fn(|c| at.tip[c] - l * at.axis[c]);
            if self.parts.still(at.tip, foot, self.needed).is_err() {
                return Ok(false);
            }
        }
        Ok(true)
    }
    /// As [`Self::all_free`], where most tries are expected to fail.
    fn turns_free(&self, legs: &[Leg]) -> Result<bool, String> {
        for leg in legs.iter().step_by(1 + legs.len() / 16) {
            if !self.glimpse(leg)? {
                return Ok(false);
            }
        }
        self.all_free(legs)
    }
    /// Why a move may not be cut; none when it may.
    fn fault(&self, leg: &Leg, what: &str) -> Result<Option<String>, String> {
        if let Some((at, by)) = self.off(leg)? {
            return Ok(Some(format!(
                "the {what} leaves the sheet near ({:.3}, {:.3}): its kerf stands {by:.3} mm past the sheet's edge; move the part in or use a larger sheet",
                at[0], at[1]
            )));
        }
        if !self.allowed(leg)? {
            let at = leg.curve.start();
            return Ok(Some(format!(
                "the {what} near ({:.3}, {:.3}) reaches an avoid area or leaves containment; change the limits or part placement",
                at[0], at[1]
            )));
        }
        Ok(self.clear(leg)?.err().map(|n| self.touches(what, &n)))
    }
    fn touches(&self, what: &str, near: &Near) -> String {
        let [x, y, z] = near.at;
        if near.decided {
            format!(
                "the {what} is not clear of part {}: near ({x:.3}, {y:.3}), {:.3} mm below the sheet's top, the beam's centre line comes within {:.3} mm of it and must keep {:.3} mm",
                near.part,
                (self.top - z).max(0.),
                near.distance,
                self.needed
            )
        } else {
            format!(
                "the {what} is not proven clear of part {}: the proof's work ran out near ({x:.3}, {y:.3}); give the part's curved edges as arcs rather than many short lines",
                near.part
            )
        }
    }

    /// The gap between the sheet's top and the lowest point of the torch
    /// with the nozzle `height` above the top and the beam this upright.
    fn gap(&self, height: f64, upright: f64) -> f64 {
        let level = (1. - upright * upright).max(0.).sqrt();
        self.torch
            .iter()
            .map(|[h, r]| height + h * upright - r * level)
            .fold(f64::INFINITY, f64::min)
    }
    /// The torch stays its clearance above the sheet with the nozzle
    /// `along` from it along the beam.
    fn torch_clear(&self, along: f64, upright: f64, what: &str, field: &str) -> Result<(), String> {
        let gap = self.gap(along * upright, upright);
        if gap >= self.op.torch_clearance_mm - 1e-9 {
            return Ok(());
        }
        Err(format!(
            "{what}, tilted {:.1} degrees, the low side of the torch is {gap:.3} mm above the sheet's top, less than torch_clearance_mm {}: raise {field} by at least {:.3} mm, tilt less, or use a slimmer nozzle",
            metallic::acos(upright.clamp(-1., 1.)).to_degrees(),
            self.op.torch_clearance_mm,
            (self.op.torch_clearance_mm - gap) / upright
        ))
    }

    /// The heights a corner's faces are looked at: its two ends where only
    /// planes meet, and between them where a cone's corner bends.
    fn heights(&self, a: &Edge, b: &Edge) -> Vec<f64> {
        let steps = if a.is_line() && b.is_line() { 1 } else { 8 };
        (0..=steps)
            .map(|k| self.thickness * k as f64 / steps as f64)
            .collect()
    }

    /// How pass `p` gets from edge `i` of a loop to the next. None: neither
    /// is cut in it.
    fn joint(&self, lp: &Loop, p: usize, i: usize) -> Result<Option<Joint>, String> {
        let j = (i + 1) % lp.edges.len();
        let (a, b) = (&lp.edges[i], &lp.edges[j]);
        let (pa, pb) = match (lp.pass(i, p), lp.pass(j, p)) {
            (None, None) => return Ok(None),
            (Some(x), Some(y)) => (x, y),
            (Some(x), None) => (x, lp.beside(j, x.plane.face)),
            (None, Some(y)) => (lp.beside(i, y.plane.face), y),
        };
        let both = lp.pass(i, p).is_some() && lp.pass(j, p).is_some();
        let extent = a.extent();
        let at = a.at(extent, 0.);
        let turn = shape::bend(a.tangent(extent), b.tangent(0.));
        let (low, high) = (0., self.thickness);
        let same = [low, high]
            .iter()
            .all(|&z| (pa.axis(z) - pb.axis(z)).abs() <= 1e-9);
        let through = |end, start, into, away, corner, kind| {
            Some(Through {
                end,
                start,
                into,
                away,
                corner,
                kind,
            })
        };
        if turn.abs() <= shape::SMOOTH_RAD {
            if same {
                // What the drawing's own kink there opens between the two
                // paths, less than a micrometre for each mm they are off.
                let over = self
                    .path(
                        &[self.stand(a, &pa, extent), self.stand(b, &pb, 0.)],
                        pa.feed,
                        Part::Edge,
                    )
                    .unwrap_or_default();
                return Ok(Some(Joint {
                    at,
                    end: extent,
                    start: 0.,
                    outside: false,
                    through: through(extent, 0., over, vec![], None, None),
                }));
            }
            // The face steps here. Where the other edge's face stands out
            // further, it is a wall square to this one's cut.
            let mut stops = [a.profile.breaks(), b.profile.breaks(), vec![low, high]].concat();
            stops.sort_by(f64::total_cmp);
            let stands_out = |edge: &Edge, over: &Pass| {
                stops
                    .iter()
                    .any(|&z| edge.profile.at(z) > over.plane.at(z) + 1e-9)
            };
            let back = |edge: &Edge, pass: &Pass| {
                let speed = edge
                    .speed(pass.axis(low))
                    .min(edge.speed(pass.axis(high)))
                    .max(1e-9);
                (self.half + self.spare) / speed
            };
            return Ok(Some(Joint {
                at,
                end: if stands_out(b, &pa) {
                    extent - back(a, &pa)
                } else {
                    extent
                },
                start: if stands_out(a, &pb) { back(b, &pb) } else { 0. },
                outside: false,
                through: None,
            }));
        }
        let apart = || {
            format!(
                "at the corner near ({:.3}, {:.3}) the two edges' faces do not meet within the sheet at these bevels; change their angles or the drawing there",
                at[0], at[1]
            )
        };
        let heights = self.heights(a, b);
        if turn * a.scrap < 0. {
            // An outside corner: on past where the faces end, at whichever
            // height that is furthest.
            let (mut end, mut start) = (f64::NEG_INFINITY, f64::INFINITY);
            for &z in &heights {
                let (q, u) = shape::corner(a, b, [pa.rim(z), pb.rim(z)]).ok_or_else(apart)?;
                end = end.max(q);
                start = start.min(u);
            }
            let rolls = both && same && (pa.plane.slope == 0. || turn.abs() <= ROLL_RAD);
            let mut round = None;
            if rolls {
                let n = a.normal(extent);
                let arc = Edge {
                    course: Course::Arc {
                        center: at,
                        radius: 0.,
                        from: metallic::atan2(n[1], n[0]),
                        turn,
                    },
                    scrap: a.scrap,
                    profile: a.profile.clone(),
                };
                if let Ok(legs) = self.along(&arc, &pa, 0., turn.abs())
                    && self.all_clear(&legs)?
                {
                    let kind = (pa.plane.slope != 0.).then_some(CornerKind::Rolled);
                    round = through(extent, 0., legs, vec![], None, kind);
                }
            }
            return Ok(Some(Joint {
                at,
                end,
                start,
                outside: true,
                through: round,
            }));
        }
        if self.op.head == HeadTurn::Follows && (pa.plane.slope != 0. || pb.plane.slope != 0.) {
            return Err(format!(
                "at the inside corner near ({:.3}, {:.3}) the beam must lean into the corner and out again, which a head that follows the path does not do: round the corner in the drawing, by more than the beam's offset from the edge there, or cut it on a control that turns both joints at once (head=\"free\")",
                at[0], at[1]
            ));
        }
        // An inside corner: the beam's axis comes to stand on the line both
        // faces' paths meet in.
        let mut met = vec![];
        for &z in &heights {
            met.push(shape::corner(a, b, [pa.axis(z), pb.axis(z)]).ok_or_else(apart)?);
        }
        let (bottom, top) = (met[0], met[met.len() - 1]);
        let end = met.iter().map(|m| m.0).fold(f64::INFINITY, f64::min);
        let start = met.iter().map(|m| m.1).fold(f64::NEG_INFINITY, f64::max);
        let (na, nb) = (a.normal(extent), b.normal(0.));
        let leave = unit([na[0] + nb[0], na[1] + nb[1]]).unwrap_or(na);
        // Over an arc the two paths meet in a curve, not a line: the beam
        // stands off it by as little as keeps it clear.
        let mut off = 0.;
        loop {
            let corner = Stand {
                top: add(a.at(top.0, pa.axis(high)), leave, off),
                bottom: add(a.at(bottom.0, pa.axis(low)), leave, off),
            };
            let lean = |edge: &Edge, pass: &Pass, from: f64, to: [f64; 2]| {
                let begin = self.stand(edge, pass, from);
                let turn = crate::kinematics::angle_between(self.axis(&begin), self.axis(&corner));
                // The nozzle runs straight and the beam turns evenly, so in
                // between a point of it strays by l turn^2 / 8 a step.
                let length = self.thickness / self.axis(&corner)[2] + self.op.cut_height_mm;
                let count = (turn * (length / self.margin).sqrt())
                    .ceil()
                    .clamp(1., 400.) as usize;
                let count = if edge.is_line() { count } else { count.max(12) };
                let still = turn < 1e-9 && off == 0. && (to[0] - from).abs() < 1e-9;
                let count = if still { 0 } else { count };
                let mut stands: Vec<Stand> = (0..count)
                    .map(|k| {
                        let f = k as f64 / count as f64;
                        Stand {
                            top: add(
                                edge.at(from + f * (to[1] - from), pass.axis(high)),
                                leave,
                                f * off,
                            ),
                            bottom: add(
                                edge.at(from + f * (to[0] - from), pass.axis(low)),
                                leave,
                                f * off,
                            ),
                        }
                    })
                    .collect();
                stands.push(corner);
                stands
            };
            let into = lean(a, &pa, end, [bottom.0, top.0]);
            let mut away = lean(b, &pb, start, [bottom.1, top.1]);
            away.reverse();
            let legs = (
                self.path(&into, pa.feed, Part::Edge),
                self.path(&away, pb.feed, Part::Edge),
            );
            if let (Ok(into), Ok(away)) = legs {
                let own = [
                    lp.pass(i, p).map(|_| &into[..]),
                    lp.pass(j, p).map(|_| &away[..]),
                ];
                let mut clear = true;
                for legs in own.into_iter().flatten() {
                    clear &= self.all_clear(legs)?;
                }
                if clear {
                    let leant = !into.is_empty() || !away.is_empty();
                    return Ok(Some(Joint {
                        at,
                        end,
                        start,
                        outside: false,
                        through: through(
                            end,
                            start,
                            into,
                            away,
                            Some((corner, leave)),
                            leant.then_some(CornerKind::Leant),
                        ),
                    }));
                }
            }
            off = if off == 0. { self.margin } else { off * 1.5 };
            if off > 2. * self.half {
                return Err(format!(
                    "at the inside corner near ({:.3}, {:.3}) no way to lean the beam into the corner is proven clear of the part; round the corner in the drawing by more than half the kerf, tilt less, or use a narrower kerf",
                    at[0], at[1]
                ));
            }
        }
    }
    fn all_clear(&self, legs: &[Leg]) -> Result<bool, String> {
        for leg in legs {
            if self.clear(leg)?.is_err() {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The place `size` from the end of an edge's cut, or `back` before the
    /// start of the next one's, one of `WAYS` off it.
    fn aside(end: &End, back: bool, way: usize, size: f64) -> Stand {
        let [on, out] = WAYS[way];
        end.stand
            .moved(end.tangent, if back { -on * size } else { on * size })
            .moved(end.normal, out * size)
    }
    /// The stretch across a corner loop, the head turning as `swing` says;
    /// none where it cannot turn so.
    fn swung(&self, a: &Stand, b: &Stand, swing: Swing, feed: f64) -> Option<Vec<Leg>> {
        let mut legs = self.path(&[*a, *b], feed, Part::Corner).ok()?;
        if matches!(swing, Swing::Direct) {
            return Some(legs);
        }
        let leg = legs.first_mut()?;
        let (from, to) = (self.axis(a), self.axis(b));
        let (p, q) = ([from[0], from[1]], [to[0], to[1]]);
        // About the vertical only between two directions of one tilt.
        if (from[2] - to[2]).abs() > 1e-12 || metallic::hypot(p[0], p[1]) < 1e-9 {
            return None;
        }
        let short = shape::bend(p, q);
        if short.abs() < 1e-9 {
            return None;
        }
        leg.axis = AxisLaw::Turn {
            start: from,
            about: [0., 0., 1.],
            angle_rad: match swing {
                Swing::Long => short - short.signum() * TAU,
                _ => short,
            },
        };
        leg.upright = from[2];
        Some(legs)
    }
    /// The sizes a loop is tried in, up to `reach`.
    fn sizes(&self, reach: f64) -> Vec<f64> {
        let mut sizes = vec![0.];
        let mut size = self.half / 4.;
        while size <= reach {
            sizes.push(size);
            size *= GROWTH;
        }
        sizes
    }

    /// The shortest way for the beam from the end of one edge's cut to the
    /// start of the next one's through the scrap: straight off the one edge
    /// one of `WAYS`, across while the head turns, and straight to the other
    /// edge one of them, each side by a size of its own. All of these are
    /// tried from the shortest on, each proven clear of every part, on the
    /// sheet and within the limits, so a loop finds its way beside, before or
    /// round what lies in the scrap. None: there is none up to `reach`.
    fn corner_loop(
        &self,
        end: &End,
        start: &End,
        reach: f64,
        feed: f64,
    ) -> Result<Option<Vec<Leg>>, String> {
        if self.op.head == HeadTurn::Follows {
            return self.following_loop(end, start, reach, feed);
        }
        let sizes = self.sizes(reach);
        let ends = [end, start];
        let mut sides: [Vec<Aside>; 2] = [vec![], vec![]];
        for (k, side) in sides.iter_mut().enumerate() {
            side.push(Aside {
                way: 0,
                step: 0,
                stand: ends[k].stand,
            });
            for way in 0..WAYS.len() {
                for (step, &size) in sizes.iter().enumerate().skip(1) {
                    let stand = Self::aside(ends[k], k == 1, way, size);
                    let legs = self.path(&[ends[k].stand, stand], feed, Part::Corner)?;
                    // A longer stretch the same way runs over this one.
                    if !self.all_free(&legs)? {
                        break;
                    }
                    side.push(Aside { way, step, stand });
                }
            }
        }
        let height = self.op.cut_height_mm;
        let mut tries: Vec<(f64, usize, usize)> = vec![];
        for (i, a) in sides[0].iter().enumerate() {
            let from = self.nozzle(&a.stand, height);
            for (j, b) in sides[1].iter().enumerate() {
                let across = distance(from, self.nozzle(&b.stand, height));
                tries.push((sizes[a.step] + across + sizes[b.step], i, j));
            }
        }
        tries.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
        for (_, i, j) in tries {
            if self.cancel.is_cancelled() {
                return Err("bevel cut planning cancelled".into());
            }
            let asides = [&sides[0][i], &sides[1][j]];
            for swing in [Swing::Short, Swing::Direct, Swing::Long] {
                let Some(turn) = self.swung(&asides[0].stand, &asides[1].stand, swing, feed) else {
                    continue;
                };
                if self.turns_free(&turn)? {
                    return self.tightened(ends, asides, swing, &sizes, feed);
                }
            }
        }
        Ok(None)
    }
    /// A loop found clear, each side made as short as it stays so: between
    /// the size found and the one before it.
    fn tightened(
        &self,
        ends: [&End; 2],
        found: [&Aside; 2],
        swing: Swing,
        sizes: &[f64],
        feed: f64,
    ) -> Result<Option<Vec<Leg>>, String> {
        let whole = |size: [f64; 2]| -> Result<Option<Vec<Leg>>, String> {
            let [out, back] = [0, 1].map(|k| Self::aside(ends[k], k == 1, found[k].way, size[k]));
            let Some(turn) = self.swung(&out, &back, swing, feed) else {
                return Ok(None);
            };
            if !self.turns_free(&turn)? {
                return Ok(None);
            }
            let mut legs = self.path(&[ends[0].stand, out], feed, Part::Corner)?;
            legs.extend(turn);
            legs.extend(self.path(&[back, ends[1].stand], feed, Part::Corner)?);
            Ok(Some(legs))
        };
        let mut size = found.map(|a| sizes[a.step]);
        let mut best = whole(size)?;
        for (k, aside) in found.iter().enumerate() {
            if aside.step == 0 {
                continue;
            }
            let mut under = sizes[aside.step - 1];
            for _ in 0..HALVINGS {
                let mut trial = size;
                trial[k] = (under + size[k]) / 2.;
                match whole(trial)? {
                    Some(legs) => (best, size) = (Some(legs), trial),
                    None => under = trial[k],
                }
            }
        }
        Ok(best)
    }

    /// The beam turned about the vertical through `center` by `sweep`, its
    /// tilt kept, and where it then stands. Upright, the nozzle runs the arc
    /// itself; tilted it runs chords, as along a tilted arc of an edge. The
    /// feed is along the sheet's top, and the nozzle runs another radius.
    fn swept(
        &self,
        from: &Stand,
        center: P2,
        sweep: f64,
        feed: f64,
        part: Part,
    ) -> Result<(Vec<Leg>, Stand), String> {
        let at = |angle: f64| Stand {
            top: turned(from.top, center, angle),
            bottom: turned(from.bottom, center, angle),
        };
        let far = |p: P2| metallic::hypot(p[0] - center[0], p[1] - center[1]);
        let height = self.op.cut_height_mm;
        let nozzle = self.nozzle(from, height);
        let run = far([nozzle[0], nozzle[1]]);
        if run < 1e-3 {
            return Err(format!(
                "the head would turn about ({:.3}, {:.3}), where its nozzle stands: change the radius there",
                center[0], center[1]
            ));
        }
        let upright = self.axis(from)[2];
        let straight = self.axis(from) == [0., 0., 1.];
        let most = if straight {
            PI
        } else {
            (2. * self.margin / run).sqrt().min(FRAC_PI_4)
        };
        let count = (sweep.abs() / most - 1e-9).ceil().max(1.) as usize;
        let angle = |k: usize| sweep * k as f64 / count as f64;
        let cut = far(from.top);
        let feed = if straight || cut < 1e-6 {
            feed
        } else {
            feed * run / cut
        };
        let legs = (0..count)
            .map(|k| {
                let (a, b) = (at(angle(k)), at(angle(k + 1)));
                let (start, end) = (self.nozzle(&a, height), self.nozzle(&b, height));
                let (curve, axis) = if straight {
                    let arc = Curve::Arc {
                        start,
                        end,
                        center: [center[0], center[1], start[2]],
                        plane: crate::motion::Plane::Xy,
                        sweep_rad: sweep / count as f64,
                    };
                    (arc, AxisLaw::Fixed)
                } else {
                    let turn = AxisLaw::Turn {
                        start: self.axis(&a),
                        about: [0., 0., 1.],
                        angle_rad: sweep / count as f64,
                    };
                    (Curve::Line { start, end }, turn)
                };
                Leg {
                    curve,
                    axis,
                    feed,
                    part,
                    upright,
                }
            })
            .collect();
        Ok((legs, at(sweep)))
    }

    /// The corner loop of a head that follows the path: straight on past the
    /// corner, round on an arc that turns away from the part until it lies in
    /// line with the next edge, and straight on into that. Two edges of
    /// different tilts change over on the straight stretch before the arc, or
    /// on the one after it, in steps short enough that the nozzle, which runs
    /// straight in each, stays `cut_height_mm` up the beam.
    fn following_loop(
        &self,
        end: &End,
        start: &End,
        reach: f64,
        feed: f64,
    ) -> Result<Option<Vec<Leg>>, String> {
        let turn = shape::bend(end.tangent, start.tangent);
        if turn.abs() <= shape::SMOOTH_RAD || PI - turn.abs() <= shape::SMOOTH_RAD {
            return Ok(None);
        }
        // How far the beam leans over each edge, across it.
        let lean = |e: &End| {
            let d = [
                e.stand.top[0] - e.stand.bottom[0],
                e.stand.top[1] - e.stand.bottom[1],
            ];
            (dot(d, e.tangent).abs() <= 1e-6).then(|| dot(d, e.normal))
        };
        let (Some(first), Some(last)) = (lean(end), lean(start)) else {
            return Ok(None);
        };
        let one = (first - last).abs() <= 1e-9;
        // Where the two cuts' lines at the sheet's top cross: `past` beyond
        // the end of the one, `before` beyond the start of the other.
        let gap = [
            start.stand.top[0] - end.stand.top[0],
            start.stand.top[1] - end.stand.top[1],
        ];
        let det = cross(end.tangent, start.tangent);
        let (past, before) = (
            cross(gap, start.tangent) / det,
            cross(gap, end.tangent) / det,
        );
        let least = (-past).max(before).max(0.);
        // The arc touches both lines this far, or more, from where they
        // cross. Where the tilt changes it does so over half of one of the
        // straight stretches: that is at least as long as the change swings
        // the beam's foot across under the sheet, so the head never tilts
        // over one place of the plate, whose point the control is told.
        let swing = (first - last).abs();
        let orders = if one {
            vec![(true, least)]
        } else {
            vec![
                (true, least.max(2. * swing - past)),
                (false, least.max(2. * swing + before)),
            ]
        };
        let on = |e: &End, along: f64, lean: f64| {
            let top = add(e.stand.top, e.tangent, along);
            Stand {
                top,
                bottom: add(top, e.normal, -lean),
            }
        };
        // Over a turn of d the chord of the nozzle's circle, h = cut_height_mm
        // about the beam's foot, is h (1 - cos (d / 2)) <= h d^2 / 8 inside
        // it. The beam turns by no more than its angle's tangent changes.
        let most = (8. * self.margin / self.op.cut_height_mm)
            .sqrt()
            .min(FRAC_PI_4);
        let steps = (swing / self.thickness / most).ceil().max(1.) as usize;
        // The stands between the change's two ends, places and leans even.
        let between = |e: &End, from: f64, to: f64| -> Vec<Stand> {
            (1..steps)
                .map(|k| {
                    let s = k as f64 / steps as f64;
                    on(e, from + (to - from) * s, first + (last - first) * s)
                })
                .collect()
        };
        let sweep = turn - turn.signum() * TAU;
        let left = [-end.tangent[1], end.tangent[0]];
        let attempt = |touch: f64| -> Result<Option<Vec<Leg>>, String> {
            let radius = touch * metallic::tan((PI - turn.abs()) / 2.);
            let (run, back) = (past + touch, touch - before);
            for &(tilt_first, from) in &orders {
                if touch < from - 1e-9 {
                    continue;
                }
                let held = if tilt_first { last } else { first };
                let begin = on(end, run, held);
                let center = add(begin.top, left, sweep.signum() * radius);
                let mut into = vec![end.stand];
                if !one && tilt_first {
                    into.push(on(end, run / 2., first));
                    into.extend(between(end, run / 2., run));
                }
                into.push(begin);
                let Ok((arc, arrived)) = self.swept(&begin, center, sweep, feed, Part::Corner)
                else {
                    continue;
                };
                let mut away = vec![arrived];
                if !tilt_first {
                    away.extend(between(start, -back, -back / 2.));
                    away.push(on(start, -back / 2., last));
                }
                away.push(start.stand);
                let (Ok(mut legs), Ok(out)) = (
                    self.path(&into, feed, Part::Corner),
                    self.path(&away, feed, Part::Corner),
                ) else {
                    continue;
                };
                legs.extend(arc);
                legs.extend(out);
                if self.turns_free(&legs)? {
                    return Ok(Some(legs));
                }
            }
            Ok(None)
        };
        let mut places: Vec<f64> = self.sizes(reach).into_iter().map(|s| least + s).collect();
        places.extend(orders.iter().map(|o| o.1));
        places.sort_by(f64::total_cmp);
        let mut under = least;
        for size in places {
            if self.cancel.is_cancelled() {
                return Err("bevel cut planning cancelled".into());
            }
            let Some(mut best) = attempt(size)? else {
                under = size;
                continue;
            };
            let mut over = size;
            for _ in 0..HALVINGS {
                let mid = (under + over) / 2.;
                match attempt(mid)? {
                    Some(legs) => (best, over) = (legs, mid),
                    None => under = mid,
                }
            }
            return Ok(Some(best));
        }
        Ok(None)
    }

    /// Whether the head turns with the path here: it follows, and is tilted.
    fn follows(&self, end: &End) -> bool {
        self.op.head == HeadTurn::Follows && self.axis(&end.stand) != [0., 0., 1.]
    }
    /// Where a lead lies for the point `p` of the beam, which stands at the
    /// sheet's top or bottom where the lead meets the cut: its far end, the
    /// end of its arc away from the cut, and the arc's centre.
    fn lead_at(&self, end: &End, lead: &Lead, out: bool, scrap: f64, p: P2) -> [P2; 3] {
        let top = end.stand.top;
        let (far, near, center) = if out {
            let l = leads::lead_out(top, end.tangent, end.normal, lead);
            (l.q, l.b, l.center)
        } else {
            let l = leads::lead_in(top, end.tangent, end.normal, lead);
            (l.pierce, l.a, l.center)
        };
        if self.follows(end) && lead.radius_mm > 0. {
            let sweep = scrap * lead.sweep_rad();
            let at = turned(p, center, if out { sweep } else { -sweep });
            let on = [at[0] + far[0] - near[0], at[1] + far[1] - near[1]];
            return [on, at, center];
        }
        [far, near, center].map(|q| [q[0] + p[0] - top[0], q[1] + p[1] - top[1]])
    }
    /// The moves of a lead from the end of a cut, or to its start. The beam
    /// keeps the direction it has there, so the whole of it moves alike.
    fn lead(
        &self,
        end: &End,
        lead: &Lead,
        out: bool,
        scrap: f64,
        feed: f64,
    ) -> Result<(Vec<Leg>, Stand), String> {
        let part = if out { Part::LeadOut } else { Part::LeadIn };
        let lead = Self::shaped(end, lead, out);
        let base = end.stand;
        let at = |p: P2| {
            base.moved([1., 0.], p[0] - base.top[0])
                .moved([0., 1.], p[1] - base.top[1])
        };
        let (far, near, center) = if out {
            let l = leads::lead_out(base.top, end.tangent, end.normal, &lead);
            (l.q, l.b, l.center)
        } else {
            let l = leads::lead_in(base.top, end.tangent, end.normal, &lead);
            (l.pierce, l.a, l.center)
        };
        if self.follows(end) && lead.radius_mm > 0. {
            // The head turns with the lead's arc: found from the cut back,
            // and run in the direction of travel.
            let sweep = scrap * lead.sweep_rad();
            let turn = if out { sweep } else { -sweep };
            let (mut arc, other) = self.swept(&base, center, turn, feed, part)?;
            let last = other
                .moved([1., 0.], far[0] - near[0])
                .moved([0., 1.], far[1] - near[1]);
            if out {
                arc.extend(self.path(&[other, last], feed, part)?);
                return Ok((arc, last));
            }
            let mut legs = self.path(&[last, other], feed, part)?;
            legs.extend(self.swept(&other, center, sweep, feed, part)?.0);
            return Ok((legs, last));
        }
        let mut arc = vec![];
        if lead.radius_mm > 0. {
            let sweep = scrap * lead.sweep_rad();
            // In the direction of travel.
            let (from, to) = if out {
                (base.top, near)
            } else {
                (near, base.top)
            };
            if self.axis(&base) == [0., 0., 1.] {
                let z = self.top + self.op.cut_height_mm;
                arc.extend(
                    lead_arcs(from, to, center, sweep, z, false)
                        .into_iter()
                        .map(|curve| Leg {
                            curve,
                            axis: AxisLaw::Fixed,
                            feed,
                            part,
                            upright: 1.,
                        }),
                );
            } else {
                let most = (2. * self.margin / lead.radius_mm).sqrt().min(FRAC_PI_4);
                let count = (sweep.abs() / most).ceil().max(1.) as usize;
                let spoke = [from[0] - center[0], from[1] - center[1]];
                let stands: Vec<Stand> = (0..=count)
                    .map(|k| {
                        if k == 0 {
                            return at(from);
                        }
                        if k == count {
                            return at(to);
                        }
                        let (sin, cos) = metallic::sincos(sweep * k as f64 / count as f64);
                        at([
                            center[0] + cos * spoke[0] - sin * spoke[1],
                            center[1] + sin * spoke[0] + cos * spoke[1],
                        ])
                    })
                    .collect();
                arc = self.path(&stands, feed, part)?;
            }
        }
        let line = |a: P2, b: P2| self.path(&[at(a), at(b)], feed, part);
        let mut legs;
        if out {
            legs = arc;
            legs.extend(line(near, far)?);
        } else {
            legs = line(far, near)?;
            legs.extend(arc);
        }
        Ok((legs, at(far)))
    }
    /// A lead as it is cut at this end: in an inside corner a straight one
    /// of the same reach, out between the two faces, since the declared one
    /// would run along a face into the other.
    fn shaped(end: &End, lead: &Lead, out: bool) -> Lead {
        let Some(leave) = end.leave else {
            return *lead;
        };
        let length = lead.length_mm + lead.radius_mm;
        if length <= 0. {
            return *lead;
        }
        let along = dot(leave, end.tangent) * if out { 1. } else { -1. };
        Lead {
            length_mm: length,
            radius_mm: 0.,
            sweep_deg: None,
            angle_deg: Some(metallic::atan2(dot(leave, end.normal), along).to_degrees()),
        }
    }

    /// The leads of a chain of cuts, proven: the pierce on whole plate and
    /// its clearance from every part, both leads clear and on the sheet, and
    /// the lead-out ending on plate. The inner error says why they do not
    /// fit here.
    fn fit(
        &self,
        ends: [&End; 2],
        given: [&Lead; 2],
        scrap: f64,
        feeds: [f64; 2],
        open: bool,
    ) -> Result<Result<Leads, String>, String> {
        for (k, which) in ["lead-in", "lead-out"].into_iter().enumerate() {
            let lead = Self::shaped(ends[k], given[k], k == 1);
            if self.follows(ends[k])
                && lead.radius_mm == 0.
                && lead.length_mm > 0.
                && !lead.in_line()
            {
                return Ok(Err(format!(
                    "a straight {which} at an angle to the edge asks a head that follows the path to turn at once where the two meet: give the lead a radius, so that it runs into the edge (Lead.line_arc), or put it in line with the edge (Lead.line(length, 0))"
                )));
            }
        }
        let leads = self
            .lead(ends[0], given[0], false, scrap, feeds[0])
            .and_then(|a| Ok((a, self.lead(ends[1], given[1], true, scrap, feeds[1])?)));
        let ((lead_in, pierce), (lead_out, _)) = match leads {
            Ok(leads) => leads,
            Err(why) => return Ok(Err(why)),
        };
        let nozzle = self.nozzle(
            &pierce,
            if open {
                self.op.cut_height_mm
            } else {
                self.op.pierce_height_mm
            },
        );
        let axis = self.axis(&pierce);
        let crater = self.half + if open { 0. } else { self.pierce_clearance };
        let below = self.bottom - crater;
        let l = (nozzle[2] - below) / axis[2];
        let foot = [
            nozzle[0] - l * axis[0],
            nozzle[1] - l * axis[1],
            nozzle[2] - l * axis[2],
        ];
        let keep = crater + self.needed - self.half;
        if let Some(part) = self.parts.inside(pierce.top) {
            return Ok(Err(format!(
                "the pierce point ({:.3}, {:.3}) lies on part {part}",
                pierce.top[0], pierce.top[1]
            )));
        }
        if let Err(near) = self.parts.still(nozzle, foot, keep) {
            return Ok(Err(format!(
                "the pierce point ({:.3}, {:.3}), its beam tilted {:.1} degrees, comes within {:.3} mm of part {} and must keep {keep:.3} mm (half the kerf and pierce_clearance_mm)",
                pierce.top[0],
                pierce.top[1],
                metallic::acos(axis[2].clamp(-1., 1.)).to_degrees(),
                near.distance,
                near.part
            )));
        }
        for p in [pierce.top, pierce.bottom] {
            for (k, along) in [(0, axis[0]), (1, axis[1])] {
                let reach = self.half * metallic::hypot(1., along / axis[2]);
                if p[k] - reach < self.sheet[0][k] - self.op.tolerance_mm
                    || p[k] + reach > self.sheet[1][k] + self.op.tolerance_mm
                {
                    return Ok(Err(format!(
                        "the pierce point ({:.3}, {:.3}) is not on the sheet with its whole kerf",
                        p[0], p[1]
                    )));
                }
            }
        }
        // The beam within the sheet, and half a kerf beyond either face for
        // the slant of its ends: above that it is over plate it does not cut.
        let within = [self.top + self.half, self.bottom - self.half].map(|z| -> Vec3 {
            let l = (nozzle[2] - z) / axis[2];
            std::array::from_fn(|k| nozzle[k] - l * axis[k])
        });
        if !open && !self.kerfs.clear(within[0], within[1], 2. * self.half) {
            return Ok(Err(format!(
                "the pierce point ({:.3}, {:.3}) stands over a kerf already cut, where there is no whole plate to pierce",
                pierce.top[0], pierce.top[1]
            )));
        }
        for (legs, what) in [(&lead_in, "lead-in"), (&lead_out, "lead-out")] {
            for leg in legs {
                if let Some(why) = self.fault(leg, what)? {
                    return Ok(Err(why));
                }
            }
        }
        // The lead-out against its own lead-in, as `ThermalCut`'s, at both
        // faces of the sheet: the kerf as wide as the tilt makes it there.
        let across = 2. * self.half / axis[2].min(self.axis(&ends[1].stand)[2]);
        for face in 0..2 {
            let side = |s: &Stand| if face == 0 { s.top } else { s.bottom };
            let (first, last) = (
                Self::shaped(ends[0], given[0], false),
                Self::shaped(ends[1], given[1], true),
            );
            let (onto, from) = (side(&ends[0].stand), side(&ends[1].stand));
            let [fired, near, about] = self.lead_at(ends[0], &first, false, scrap, onto);
            let [far, off, center] = self.lead_at(ends[1], &last, true, scrap, from);
            let mut pieces = vec![];
            let radius = metallic::hypot(from[0] - center[0], from[1] - center[1]);
            if last.radius_mm > 0. && radius > 1e-6 {
                pieces.push(leads::Piece::Arc {
                    c: center,
                    r: radius,
                    from: metallic::atan2(from[1] - center[1], from[0] - center[0]),
                    ccw: scrap > 0.,
                    sweep: last.sweep_rad(),
                });
            }
            if last.length_mm > 0.
                && let Some(d) = unit([far[0] - off[0], far[1] - off[1]])
            {
                pieces.push(leads::Piece::Line {
                    a: off,
                    d,
                    length: last.length_mm,
                });
            }
            if pieces.is_empty() {
                continue;
            }
            let own = leads::OwnLeadIn {
                pierce: (!open).then_some(fired),
                line: (first.length_mm > 0.).then_some((fired, near)),
                arc: (first.radius_mm > 0.).then_some((near, onto, about, scrap > 0.)),
            };
            if leads::lead_out_fault(
                from,
                ends[1].normal,
                &pieces,
                across,
                across / 2. + self.pierce_clearance,
                &own,
                self.op.tolerance_mm,
            )
            .is_some()
            {
                return Ok(Err(format!(
                    "the lead-out runs back over its own lead-in at the sheet's {}, instead of ending on whole plate; change the length, radius or angle of either",
                    if face == 0 { "top" } else { "bottom" }
                )));
            }
        }
        Ok(Ok(Leads {
            pierce,
            lead_in,
            lead_out,
        }))
    }
    /// The cuts from one edge on over `count` edges, corners and all, from
    /// the place `begin` along the first (none: from the corner before it)
    /// to the place `finish` along the last (none: to the corner after it).
    #[allow(clippy::too_many_arguments)]
    fn trace(
        &self,
        lp: &Loop,
        p: usize,
        joints: &[Option<Joint>],
        loops: &[Option<Vec<Leg>>],
        first: usize,
        count: usize,
        begin: Option<f64>,
        finish: Option<f64>,
    ) -> Result<([End; 2], Vec<Leg>), String> {
        let n = lp.edges.len();
        let gap = || {
            format!(
                "{}: a pass has a gap where it should run on; this is a planner defect: report it",
                lp.name()
            )
        };
        let mut legs: Vec<Leg> = vec![];
        let mut ends: [Option<End>; 2] = [None; 2];
        for m in 0..count {
            let k = (first + m) % n;
            let edge = &lp.edges[k];
            let pass = lp.pass(k, p).ok_or_else(gap)?;
            let before = joints[(k + n - 1) % n].as_ref().ok_or_else(gap)?;
            let after = joints[k].as_ref().ok_or_else(gap)?;
            let end = |stand: Stand, q: f64, leave: Option<P2>| End {
                stand,
                tangent: edge.tangent(q),
                normal: edge.normal(q),
                leave,
            };
            let through =
                |j: &Joint| -> Option<(Stand, P2)> { j.through.as_ref().and_then(|t| t.corner) };
            let q0 = match (m, begin) {
                (0, Some(q)) => {
                    ends[0] = Some(end(self.stand(edge, &pass, q), q, None));
                    q
                }
                (0, None) => {
                    let q = before.start;
                    ends[0] = Some(match through(before) {
                        Some((corner, leave)) => {
                            if let Some(t) = &before.through {
                                legs.extend(t.away.iter().cloned());
                            }
                            end(corner, q, Some(leave))
                        }
                        None => end(self.stand(edge, &pass, q), q, None),
                    });
                    q
                }
                _ => before.through.as_ref().map_or(before.start, |t| t.start),
            };
            let last = m + 1 == count;
            let q1 = match (last, finish) {
                (true, Some(q)) => q,
                (true, None) => after.end,
                _ => after.through.as_ref().map_or(after.end, |t| t.end),
            };
            if q1 < q0 - 1e-9 {
                let mid = edge.at(edge.extent() / 2., 0.);
                return Err(format!(
                    "{}: the edge near ({:.3}, {:.3}) is too short for its bevel: the beam, held off the faces at both its ends, has nowhere to cut it. Lengthen it, tilt less or use a narrower kerf",
                    lp.name(),
                    mid[0],
                    mid[1]
                ));
            }
            legs.extend(self.along(edge, &pass, q0, q1)?);
            if last {
                ends[1] = Some(match (finish, through(after)) {
                    (None, Some((corner, leave))) => {
                        if let Some(t) = &after.through {
                            legs.extend(t.into.iter().cloned());
                        }
                        end(corner, q1, Some(leave))
                    }
                    _ => end(self.stand(edge, &pass, q1), q1, None),
                });
            } else if let Some(t) = &after.through {
                legs.extend(t.into.iter().chain(&t.away).cloned());
            } else {
                legs.extend(loops[k].iter().flatten().cloned());
            }
        }
        let [Some(a), Some(b)] = ends else {
            return Err(gap());
        };
        Ok(([a, b], legs))
    }

    /// Where a joint's cuts end and begin in the scrap.
    fn sides(&self, lp: &Loop, p: usize, k: usize, joint: &Joint) -> Option<[End; 2]> {
        let j = (k + 1) % lp.edges.len();
        let end = |edge: usize, q: f64| -> Option<End> {
            let pass = lp.pass(edge, p)?;
            let edge = &lp.edges[edge];
            Some(End {
                stand: self.stand(edge, &pass, q),
                tangent: edge.tangent(q),
                normal: edge.normal(q),
                leave: None,
            })
        };
        Some([end(k, joint.end)?, end(j, joint.start)?])
    }

    /// One pass round a loop: the firings of the beam that cut it.
    fn plan_pass(&mut self, lp: &Loop, p: usize) -> Result<Vec<Chain>, String> {
        let n = lp.edges.len();
        let open = p > 0
            && lp.hole.is_some()
            && match self.op.slug {
                Some(Slug::Falls) => true,
                Some(Slug::Stays) => false,
                None => {
                    return Err(format!(
                        "{}: its first pass cuts the hole's slug free, and what the later passes start on depends on it: set slug to \"stays\" (it lies where it was cut, and is pierced again) or \"falls\" (the later passes fire in the open hole)",
                        lp.name()
                    ));
                }
            };
        let mut joints = vec![];
        for k in 0..n {
            joints.push(
                self.joint(lp, p, k)
                    .map_err(|e| format!("{}: {e}", lp.name()))?,
            );
        }
        // The loops at the corners the beam leaves the part at.
        let mut loops: Vec<Option<Vec<Leg>>> = vec![None; n];
        let mut stops: Vec<usize> = vec![];
        let mut reach_of = 0.;
        for k in 0..n {
            let Some(joint) = &joints[k] else { continue };
            let j = (k + 1) % n;
            let (Some(a), Some(b)) = (lp.pass(k, p), lp.pass(j, p)) else {
                continue;
            };
            if joint.through.is_some() {
                continue;
            }
            // A beam turned from one face to the other swings its foot by no
            // more than both lean over the sheet and the standoff: a loop a
            // few times that and the kerf has all the room it can use.
            let lean = a.plane.slope.abs() + b.plane.slope.abs();
            let reach =
                4. * (lean * (self.thickness + self.op.cut_height_mm) + 2. * (a.half + b.half));
            reach_of = f64::max(reach_of, reach);
            let Some([end, start]) = self.sides(lp, p, k, joint) else {
                continue;
            };
            if self.op.corner_loops {
                loops[k] = self.corner_loop(&end, &start, reach, a.feed.min(b.feed))?;
            }
            if loops[k].is_none() {
                stops.push(k);
            }
        }
        let whole = (0..n).all(|k| lp.pass(k, p).is_some());
        // Each run of edges cut in one go: its first edge, and how many. None
        // for a pass that closes on itself.
        let mut runs: Vec<(usize, usize)> = vec![];
        if whole {
            if let [only] = stops[..]
                && joints[only].as_ref().is_some_and(|j| j.outside)
            {
                // One outside corner without room: the pass begins and ends
                // there, and needs none.
                runs.push(((only + 1) % n, n));
                stops.clear();
            } else {
                for (m, &k) in stops.iter().enumerate() {
                    let next = stops[(m + 1) % stops.len()];
                    let count = (next + n - k - 1) % n + 1;
                    runs.push(((k + 1) % n, count));
                }
            }
        } else {
            for k in 0..n {
                if lp.pass(k, p).is_none() || lp.pass((k + n - 1) % n, p).is_some() {
                    continue;
                }
                let mut from = k;
                let mut count = 0;
                while lp.pass((k + count) % n, p).is_some() {
                    let at = (k + count) % n;
                    count += 1;
                    let next = lp.pass((at + 1) % n, p).is_some();
                    if next && stops.contains(&at) {
                        runs.push((from, (at + n - from) % n + 1));
                        from = (at + 1) % n;
                    } else if !next {
                        runs.push((from, (at + n - from) % n + 1));
                    }
                }
            }
        }
        if let Some(&k) = stops.first()
            && !self.op.repierce_corners
        {
            let at = joints[k].as_ref().map_or([0.; 2], |j| j.at);
            return Err(format!(
                "{}: at the corner near ({:.3}, {:.3}) the beam has no room to turn in the scrap: no loop reaching up to {reach_of:.1} mm past it keeps it clear of every part and avoid area and on the sheet. Leave more scrap there, set repierce_corners=True to stop at such a corner, turn the head and pierce again, or tilt less",
                lp.name(),
                at[0],
                at[1]
            ));
        }
        let mut chains = vec![];
        if runs.is_empty() {
            let (chain, skipped) = self.ring(lp, p, &joints, &loops, open)?;
            self.finish(lp, &chain)?;
            for k in 0..n {
                if Some(k) != skipped {
                    self.report_corner(p, joints[k].as_ref(), loops[k].as_deref());
                }
            }
            chains.push(chain);
        }
        for (first, count) in runs {
            let chain = self.stretch(lp, p, &joints, &loops, first, count, open)?;
            self.finish(lp, &chain)?;
            for m in 0..count - 1 {
                let k = (first + m) % n;
                self.report_corner(p, joints[k].as_ref(), loops[k].as_deref());
            }
            chains.push(chain);
        }
        for k in stops {
            if let Some(joint) = &joints[k] {
                self.corners.push(CornerReport {
                    at_mm: joint.at,
                    pass: p,
                    kind: CornerKind::Repierced,
                    length_mm: 0.,
                    angle_deg: 0.,
                    beam_through_mm: self.thickness,
                });
            }
        }
        Ok(chains)
    }

    fn report_corner(&mut self, pass: usize, joint: Option<&Joint>, legs: Option<&[Leg]>) {
        let Some(joint) = joint else { return };
        let (kind, legs): (CornerKind, Vec<&Leg>) = match (&joint.through, legs) {
            (Some(t), _) => {
                let Some(kind) = t.kind else { return };
                (kind, t.into.iter().chain(&t.away).collect())
            }
            (None, Some(legs)) => (CornerKind::Loop, legs.iter().collect()),
            (None, None) => return,
        };
        let upright = legs.iter().map(|l| l.upright).fold(1., f64::min);
        self.corners.push(CornerReport {
            at_mm: joint.at,
            pass,
            kind,
            length_mm: legs.iter().map(|l| l.length()).sum(),
            angle_deg: metallic::acos(upright.clamp(-1., 1.)).to_degrees(),
            beam_through_mm: self.thickness / upright,
        });
    }

    /// Every move of a chain, as it will be cut: clear of every part, on the
    /// sheet and with the torch off it. Its kerfs then count as cut.
    fn finish(&mut self, lp: &Loop, chain: &Chain) -> Result<(), String> {
        for leg in &chain.legs {
            let what = match leg.part {
                Part::LeadIn => "lead-in",
                Part::Edge => "cut",
                Part::Corner => "corner loop",
                Part::LeadOut => "lead-out",
            };
            if let Some(why) = self.fault(leg, what)? {
                return Err(format!("{}: {why}", lp.name()));
            }
            self.torch_clear(
                self.op.cut_height_mm,
                leg.upright,
                "while cutting",
                "cut_height_mm",
            )
            .map_err(|e| format!("{}: {e}", lp.name()))?;
        }
        if !chain.open {
            self.torch_clear(
                self.op.pierce_height_mm,
                self.axis(&chain.pierce)[2],
                "while piercing",
                "pierce_height_mm",
            )
            .map_err(|e| format!("{}: {e}", lp.name()))?;
        }
        let (sheet, fine) = ([self.bottom, self.top], self.half / 4.);
        let track = [
            self.track(&chain.legs, self.top)?,
            self.track(&chain.legs, self.bottom)?,
        ];
        self.crossings += self.kerfs.crossings(&track);
        for leg in &chain.legs {
            let pose = self.pose(leg)?;
            self.kerfs.add(&pose, sheet, fine)?;
        }
        self.kerfs.keep(track);
        Ok(())
    }
    /// Where the beam's axis runs over the level `z`, in short lines.
    fn track(&self, legs: &[Leg], z: f64) -> Result<Vec<P2>, String> {
        let mut track: Vec<P2> = vec![];
        for leg in legs {
            let turn = match (&leg.curve, &leg.axis) {
                (Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. }, _) => *sweep_rad,
                (_, AxisLaw::Turn { angle_rad, .. }) => *angle_rad,
                _ => 0.,
            };
            // Only what crosses what is read from it: a twentieth of a
            // radian a line is as good as the curve.
            let count = (turn.abs() / 0.05).ceil().max(1.) as usize;
            let pose = self.pose(leg)?;
            for k in usize::from(!track.is_empty())..=count {
                let p = pose.pose(k as f64 / count as f64)?;
                let l = (p.tip[2] - z) / p.axis[2];
                track.push([p.tip[0] - l * p.axis[0], p.tip[1] - l * p.axis[1]]);
            }
        }
        Ok(track)
    }

    /// How much longer than given a lead-in is tried, up to the sheet's size.
    fn lengths(&self) -> Vec<f64> {
        let [low, high] = self.sheet;
        let reach = metallic::hypot(high[0] - low[0], high[1] - low[1]);
        let mut lengths = vec![];
        let mut length = 2. * self.half;
        while length <= reach {
            lengths.push(length);
            length *= 1.4;
        }
        lengths
    }
    /// The leads tried in turn: as given; in a hole then ever smaller, and
    /// at last straight in from about its middle with no lead-out.
    fn lead_choices(&self, lp: &Loop) -> Vec<([Lead; 2], &'static str)> {
        let given = [self.op.lead_in, self.op.lead_out];
        let mut choices = vec![(given, "")];
        if lp.hole.is_some() {
            for k in [0.75, 0.5, 0.35, 0.25] {
                choices.push((
                    given.map(|l| Lead {
                        length_mm: l.length_mm * k,
                        radius_mm: l.radius_mm * k,
                        ..l
                    }),
                    "leads shortened to fit the hole",
                ));
            }
            let reach = lp.perimeter() / TAU;
            for k in [1., 0.75, 0.5] {
                let length = k * reach - self.half;
                if length > self.half {
                    choices.push((
                        [
                            Lead {
                                length_mm: length,
                                radius_mm: 0.,
                                sweep_deg: None,
                                angle_deg: Some(90.),
                            },
                            NO_LEAD,
                        ],
                        "too small for its leads: pierced near its middle, cut in straight and left without a lead-out",
                    ));
                }
            }
        }
        choices
    }

    /// A pass that closes on itself with every corner cut through or looped:
    /// where it begins, and its leads. Also the corner that needs no loop
    /// because the pass begins and ends there.
    fn ring(
        &mut self,
        lp: &Loop,
        p: usize,
        joints: &[Option<Joint>],
        loops: &[Option<Vec<Leg>>],
        open: bool,
    ) -> Result<(Chain, Option<usize>), String> {
        #[derive(Clone, Copy)]
        enum Begin {
            On(usize, f64),
            After(usize),
        }
        let n = lp.edges.len();
        let straight = self.op.feed_mm_min;
        let feed = |k: usize| lp.pass(k, p).map_or(straight, |f| f.feed);
        // What of each edge is cut between its corners, and how long that is.
        let mut usable: Vec<(usize, f64, f64, f64)> = vec![];
        for k in 0..n {
            let (Some(before), Some(after)) = (&joints[(k + n - 1) % n], &joints[k]) else {
                continue;
            };
            let from = before.through.as_ref().map_or(before.start, |t| t.start);
            let to = after.through.as_ref().map_or(after.end, |t| t.end);
            let edge = &lp.edges[k];
            let speed = match edge.course {
                Course::Line { .. } => 1.,
                Course::Arc { radius, .. } => radius,
            };
            usable.push((k, from, to, (to - from) * speed));
        }
        usable.sort_by(|a, b| b.3.total_cmp(&a.3).then(a.0.cmp(&b.0)));
        let edges = |line: bool, share: f64| {
            usable
                .iter()
                .filter(move |u| lp.edges[u.0].is_line() == line && u.2 > u.1)
                .take(16)
                .map(move |&(k, from, to, _)| Begin::On(k, from + share * (to - from)))
        };
        let corners = (0..n)
            .filter(|&k| joints[k].as_ref().is_some_and(|j| j.outside))
            .map(Begin::After);
        // The middle of an edge first, then its quarters: where an earlier
        // pass began at the middle there is no whole plate left to pierce.
        let mut along: Vec<Begin> = vec![];
        for share in [0.5, 0.25, 0.75] {
            along.extend(edges(true, share).chain(edges(false, share)));
        }
        // A lead in line with the edge belongs at a corner; on an edge its
        // pierce would stand on the cut.
        let begins: Vec<Begin> = if self.op.lead_in.in_line() {
            corners.chain(along).collect()
        } else {
            along.into_iter().chain(corners).collect()
        };
        let mut why: Option<String> = None;
        let mut traced = vec![];
        for begin in begins {
            let found = match begin {
                Begin::On(k, q) => {
                    let speed = lp.edges[k]
                        .speed(lp.pass(k, p).map_or(0., |f| f.axis(self.thickness)))
                        .abs()
                        .max(1e-9);
                    let finish = q + self.op.overcut_mm / speed;
                    let room = usable
                        .iter()
                        .find(|u| u.0 == k)
                        .map_or(q, |u| if n == 1 { u.2 + u.1 + q } else { u.2 });
                    if finish > room {
                        why.get_or_insert_with(|| {
                            format!(
                                "overcut_mm {} runs past the end of the edge the pass begins on; shorten it",
                                self.op.overcut_mm
                            )
                        });
                        continue;
                    }
                    self.trace(lp, p, joints, loops, k, n + 1, Some(q), Some(finish))
                        .map(|t| (t, [k, k], None))
                }
                Begin::After(k) => self
                    .trace(lp, p, joints, loops, (k + 1) % n, n, None, None)
                    .map(|t| (t, [(k + 1) % n, k], Some(k))),
            };
            // An edge too short to cut is one wherever the pass begins.
            traced.push(found?);
        }
        for (leads, note) in self.lead_choices(lp) {
            for ((ends, legs), edges, skipped) in &traced {
                if self.cancel.is_cancelled() {
                    return Err("bevel cut planning cancelled".into());
                }
                let fitted = self.fit(
                    [&ends[0], &ends[1]],
                    [&leads[0], &leads[1]],
                    lp.edges[0].scrap,
                    [feed(edges[0]), feed(edges[1])],
                    open,
                )?;
                match fitted {
                    Ok(fitted) => {
                        if !note.is_empty() {
                            self.diagnostics.push(format!("{}: {note}", lp.name()));
                        }
                        return Ok((chain(fitted, legs.clone(), open), *skipped));
                    }
                    Err(reason) => {
                        why.get_or_insert(reason);
                    }
                }
            }
        }
        // Beyond the kerfs already cut there is whole plate again: the lead
        // comes from there, across them, the shortest that fits anywhere
        // round the loop; at the last without a lead-out.
        if !open && !self.kerfs.is_empty() {
            let shapes = [self.op.lead_in, line(90.), line(60.), line(30.), line(0.)];
            for lead_out in [self.op.lead_out, NO_LEAD] {
                for more in self.lengths() {
                    for shape in shapes {
                        let lead_in = lengthened(shape, more);
                        for ((ends, legs), edges, skipped) in &traced {
                            if self.cancel.is_cancelled() {
                                return Err("bevel cut planning cancelled".into());
                            }
                            let fitted = self.fit(
                                [&ends[0], &ends[1]],
                                [&lead_in, &lead_out],
                                lp.edges[0].scrap,
                                [feed(edges[0]), feed(edges[1])],
                                open,
                            )?;
                            if let Ok(fitted) = fitted {
                                self.diagnostics.push(format!(
                                    "{}: pass {} is pierced beyond the kerfs already cut and comes in across them with the beam on: {}{}",
                                    lp.name(),
                                    p + 1,
                                    lead_words(&lead_in),
                                    if lead_out.length_mm + lead_out.radius_mm > 0. {
                                        ""
                                    } else {
                                        ", and no lead-out"
                                    }
                                ));
                                return Ok((chain(fitted, legs.clone(), open), *skipped));
                            }
                        }
                    }
                }
            }
        }
        Err(format!(
            "{}: nowhere on it do the leads fit: {}",
            lp.name(),
            why.unwrap_or_else(|| "it has no edge to begin on".into())
        ))
    }

    /// A stretch of a pass that begins and ends in the scrap: at an outside
    /// corner, or where the faces beside it are not cut in this pass.
    #[allow(clippy::too_many_arguments)]
    fn stretch(
        &mut self,
        lp: &Loop,
        p: usize,
        joints: &[Option<Joint>],
        loops: &[Option<Vec<Leg>>],
        first: usize,
        count: usize,
        open: bool,
    ) -> Result<Chain, String> {
        let (ends, legs) = self.trace(lp, p, joints, loops, first, count, None, None)?;
        let straight = self.op.feed_mm_min;
        let feed = |k: usize| lp.pass(k, p).map_or(straight, |f| f.feed);
        let feeds = [feed(first), feed((first + count - 1) % lp.edges.len())];
        // As given, then longer, in line with the edge or square to it, as
        // long as it takes for the pierce to stand on whole plate.
        let mut into = vec![self.op.lead_in];
        for shape in [self.op.lead_in, line(0.), line(90.)] {
            into.extend(self.lengths().into_iter().map(|l| lengthened(shape, l)));
        }
        // Past an outside corner the beam may simply stop: it is off the
        // part there already.
        let out = if ends[1].leave.is_none() {
            vec![self.op.lead_out, NO_LEAD]
        } else {
            vec![self.op.lead_out]
        };
        let mut why = None;
        for (k, lead_in) in into.iter().enumerate() {
            for lead_out in &out {
                match self.fit(
                    [&ends[0], &ends[1]],
                    [lead_in, lead_out],
                    lp.edges[0].scrap,
                    feeds,
                    open,
                )? {
                    Ok(fitted) => {
                        if k > 0 {
                            self.diagnostics.push(format!(
                                "{}: lead_in does not fit at ({:.3}, {:.3}); there it is {}",
                                lp.name(),
                                ends[0].stand.top[0],
                                ends[0].stand.top[1],
                                lead_words(lead_in)
                            ));
                        }
                        return Ok(chain(fitted, legs, open));
                    }
                    Err(reason) => {
                        why.get_or_insert(reason);
                    }
                }
            }
        }
        Err(format!(
            "{}: the cut that begins at ({:.3}, {:.3}) has no room for its leads: {}",
            lp.name(),
            ends[0].stand.top[0],
            ends[0].stand.top[1],
            why.unwrap_or_default()
        ))
    }
}

/// No lead at all.
const NO_LEAD: Lead = Lead {
    length_mm: 0.,
    radius_mm: 0.,
    sweep_deg: None,
    angle_deg: None,
};

/// A straight lead at an angle to the edge, still without its length.
fn line(angle_deg: f64) -> Lead {
    Lead {
        angle_deg: Some(angle_deg),
        ..NO_LEAD
    }
}
fn lengthened(lead: Lead, by: f64) -> Lead {
    Lead {
        length_mm: lead.length_mm + by,
        ..lead
    }
}
/// A lead for a person.
fn lead_words(lead: &Lead) -> String {
    match lead.angle_deg {
        Some(angle) => format!(
            "a straight lead of {:.3} mm at {angle:.0} degrees to the edge",
            lead.length_mm
        ),
        None => format!(
            "a lead of {:.3} mm straight and {:.3} mm radius",
            lead.length_mm, lead.radius_mm
        ),
    }
}

fn chain(leads: Leads, cuts: Vec<Leg>, open: bool) -> Chain {
    let mut legs = leads.lead_in;
    legs.extend(cuts);
    legs.extend(leads.lead_out);
    Chain {
        pierce: leads.pierce,
        legs,
        open,
    }
}

enum Step {
    Move {
        curve: Curve,
        axis: AxisLaw,
        kind: MoveKind,
        feed: Option<f64>,
    },
    Event(Event),
    /// A loop is complete (for the report).
    Done,
}

/// The program as it is put together: every move begins where the last one
/// ended, nozzle and beam.
struct Program {
    steps: VecDeque<Step>,
    at: Vec3,
    axis: Vec3,
    rapid_mm: f64,
}
impl Program {
    /// Beam off, straight to a place, the head turning on the way.
    fn rapid(&mut self, to: Vec3, axis: Vec3) -> Result<(), String> {
        let turns = distance(self.axis, axis) > 1e-12;
        if distance(self.at, to) < 1e-6 {
            if !turns {
                return Ok(());
            }
            // A move needs a length to turn over: a millimetre aside first.
            let (aside, stays) = ([to[0] + 1., to[1], to[2]], self.axis);
            self.rapid(aside, stays)?;
        }
        let upright = [0., 0., 1.];
        let law = if !turns && axis == upright {
            AxisLaw::Fixed
        } else {
            turn_between(self.axis, axis)?
        };
        self.rapid_mm += distance(self.at, to);
        self.steps.push_back(Step::Move {
            curve: Curve::Line {
                start: self.at,
                end: to,
            },
            axis: law,
            kind: MoveKind::Rapid,
            feed: None,
        });
        (self.at, self.axis) = (to, axis);
        Ok(())
    }
    fn event(&mut self, event: Event) {
        self.steps.push_back(Step::Event(event));
    }
}

pub struct BevelCutPlan {
    id: String,
    tool: String,
    work_offset: u8,
    tool_number: u32,
    length_register: u32,
    initial: Vec3,
    spec: StockSpec,
    steps: VecDeque<Step>,
    events: Vec<Event>,
    next_id: u64,
    expected_generation: Option<u64>,
    drained: bool,
    tolerance: f64,
    report: BevelCutReport,
}

/// The bevel of every edge: the last line of the list that names it.
fn assign<'a>(
    op: &'a BevelCutOperation,
    loops: &[(usize, Option<usize>, Vec<Edge>)],
) -> Result<Vec<Vec<Option<&'a Bevel>>>, String> {
    let mut chosen: Vec<Vec<Option<&Bevel>>> =
        loops.iter().map(|(_, _, e)| vec![None; e.len()]).collect();
    for (line, entry) in op.bevels.iter().enumerate() {
        let bevel = entry.bevel.as_ref();
        if let EdgeChoice::Edges { points_mm } = &entry.on {
            for p in points_mm {
                let mut found = vec![];
                for (l, (_, _, edges)) in loops.iter().enumerate() {
                    for (k, edge) in edges.iter().enumerate() {
                        if edge.distance(*p) <= op.boundary_tolerance_mm {
                            found.push((l, k));
                        }
                    }
                }
                let [(l, k)] = found[..] else {
                    return Err(format!(
                        "bevels[{line}]: the point ({}, {}) lies on {}: give a point on one edge, away from its ends and within boundary_tolerance_mm of it",
                        p[0],
                        p[1],
                        if found.is_empty() {
                            "no edge of the parts".to_string()
                        } else {
                            format!("{} edges at once", found.len())
                        }
                    ));
                };
                chosen[l][k] = bevel;
            }
            continue;
        }
        let mut any = false;
        for ((part, hole, _), edges) in loops.iter().zip(&mut chosen) {
            let named = match &entry.on {
                EdgeChoice::All => true,
                EdgeChoice::Outlines => hole.is_none(),
                EdgeChoice::Holes => hole.is_some(),
                EdgeChoice::Loop { part: p, hole: h } => (part, hole) == (p, h),
                EdgeChoice::Edges { .. } => false,
            };
            if named {
                any = true;
                edges.fill(bevel);
            }
        }
        if !any {
            return Err(format!(
                "bevels[{line}] names no loop of the parts: check the part and hole numbers (both count from 0)"
            ));
        }
    }
    Ok(chosen)
}

impl BevelCutPlan {
    pub fn prepare(
        op: BevelCutOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let id = op.id.clone();
        Self::plan(op, assembly, spec, initial, first_id, cancel)
            .map_err(|e| format!("bevel cut {id}: {e}"))
    }

    fn plan(
        op: BevelCutOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        spec.grid()?;
        let tool = assembly.prepare()?;
        let cutter = tool.cutter().definition();
        let kerf = cutter.diameter_mm;
        let positive = |v: f64| v.is_finite() && v > 0.;
        crate::heights::require(
            "bevel cut",
            [
                (valid_id(&op.id), format!("id {:?} is not a valid identifier", op.id)),
                (
                    op.tool == assembly.id,
                    format!("tool {:?} does not match the assembly {:?}", op.tool, assembly.id),
                ),
                (
                    matches!(cutter.shape, CutterShape::Beam),
                    "bevel cutting needs a beam tool (camlib.tools.Torch or LaserHead): its diameter is the kerf".into(),
                ),
                (
                    op.bevels.iter().any(|b| b.bevel.is_some()),
                    "no edge is given a bevel; a cut that is straight all round is ThermalCut's".into(),
                ),
                (
                    (1e-7..=0.01).contains(&op.tolerance_mm)
                        && (0.0001..=0.1).contains(&op.boundary_tolerance_mm)
                        && op.tolerance_mm <= op.boundary_tolerance_mm / 64.,
                    "tolerance_mm must be within 1e-7..0.01 and at most boundary_tolerance_mm (0.0001..0.1) / 64".into(),
                ),
                (
                    positive(op.feed_mm_min) && positive(op.plunge_mm_min),
                    "feed_mm_min and plunge_mm_min must be positive".into(),
                ),
                (
                    op.bevels.iter().flat_map(|b| &b.bevel).all(|b| positive(b.feed_mm_min)),
                    "every bevel needs its own positive feed_mm_min: the tilted beam goes through more plate than a straight one, and its cutting data must be for that".into(),
                ),
                (
                    positive(op.cut_height_mm)
                        && op.cut_height_mm <= op.pierce_height_mm
                        && op.pierce_height_mm <= op.travel_height_mm
                        && op.travel_height_mm <= 1000.,
                    "heights need 0 < cut_height_mm <= pierce_height_mm <= travel_height_mm (at most 1000 mm)".into(),
                ),
                (
                    positive(op.torch_clearance_mm),
                    "torch_clearance_mm must be positive: the least gap between the sheet and the low side of the tilted torch".into(),
                ),
                (
                    op.pierce_delay_s.is_finite() && op.pierce_delay_s >= 0.,
                    format!("pierce_delay_s {} must be a finite, nonnegative time in seconds", op.pierce_delay_s),
                ),
                (
                    positive(op.power_percent) && op.power_percent <= 100.,
                    format!("power_percent {} must be in (0, 100]", op.power_percent),
                ),
                (
                    op.overcut_mm.is_finite() && op.overcut_mm >= 0.,
                    "overcut_mm must not be negative: a bevelled loop is cut all the way round".into(),
                ),
                (
                    op.pierce_clearance_mm.is_none_or(|c| c.is_finite() && c >= 0.),
                    "pierce_clearance_mm must not be negative".into(),
                ),
                (
                    op.corner_loops || op.repierce_corners,
                    "corner_loops=False stops the cut past every corner the beam must turn at: set repierce_corners=True as well".into(),
                ),
                (
                    (0..op.pass_order.len()).all(|k| !op.pass_order[..k].contains(&op.pass_order[k])),
                    "pass_order names a face twice".into(),
                ),
                ((1..=9).contains(&op.work_offset), format!("work_offset {} must be 1..9", op.work_offset)),
                (
                    op.tool_number > 0 && op.length_register > 0,
                    "tool_number and length_register must be positive".into(),
                ),
                (
                    initial.iter().all(|n| n.is_finite() && n.abs() <= 1e6) && first_id > 0,
                    "start position must be finite".into(),
                ),
            ],
        )?;
        op.lead_in.validate("lead_in")?;
        op.lead_out.validate("lead_out")?;
        let options = ConstructionOptions {
            tolerance_mm: op.tolerance_mm,
        };
        let source = op.parts.prepare(options)?;
        let error = source.summary().boundary_error_mm;
        let margin = op.boundary_tolerance_mm / 2.;
        let guard = 16. * op.tolerance_mm;
        if 2. * error + margin + guard > op.boundary_tolerance_mm {
            return Err(format!(
                "the parts' boundary error {error:.4} mm (how far the drawn boundary may be from the true one) needs a boundary_tolerance_mm of at least {:.4} mm, and it is {} mm: raise it (to 0.1 at most, with tolerance_mm at most a 64th of it) or give the parts with a smaller error",
                2. * (2. * error + guard),
                op.boundary_tolerance_mm
            ));
        }
        let definition = source.definition().clone();
        if definition.components.is_empty() {
            return Err("there is no part to cut".into());
        }
        let (bottom, top) = (spec.min_mm[2], spec.max_mm[2]);
        let thickness = top - bottom;
        let scrap = if op.reverse { -1. } else { 1. };
        // Every loop's edges in the direction of travel.
        let mut drawn: Vec<(usize, Option<usize>, Vec<Edge>)> = vec![];
        for (part, c) in definition.components.iter().enumerate() {
            let boundaries = std::iter::once((None, &c.outer))
                .chain(c.holes.iter().enumerate().map(|(h, b)| (Some(h), b)));
            for (hole, boundary) in boundaries {
                let mut strokes = Stroke::from_boundary(boundary);
                // The part on the right of travel, unless reversed.
                if crate::profiles::part_left(&strokes, hole.is_some(), op.tolerance_mm)?
                    != op.reverse
                {
                    strokes = strokes.into_iter().rev().map(Stroke::reversed).collect();
                }
                let edges = shape::courses(&strokes)
                    .into_iter()
                    .map(|course| Edge {
                        course,
                        scrap,
                        profile: Profile::straight(thickness),
                    })
                    .collect();
                drawn.push((part, hole, edges));
            }
        }
        let chosen = assign(&op, &drawn)?;
        let half = kerf / 2.;
        let spare = error + margin;
        let mut loops: Vec<Loop> = vec![];
        let mut walls: Vec<Vec<shape::Wall>> =
            definition.components.iter().map(|_| vec![]).collect();
        let mut faces: Vec<FaceReport> = vec![];
        for ((part, hole, mut edges), bevels) in drawn.into_iter().zip(chosen) {
            let mut passes = vec![];
            for (edge, bevel) in edges.iter_mut().zip(&bevels) {
                if let Some(bevel) = bevel {
                    edge.profile = Profile::new(bevel, thickness)?;
                }
                let own: Vec<CutFace> = [CutFace::Land, CutFace::Top, CutFace::Bottom]
                    .into_iter()
                    .filter(|f| edge.profile.plane(*f).is_some())
                    .collect();
                let order: Vec<CutFace> = if own.len() == 1 {
                    own
                } else {
                    let order: Vec<CutFace> = op
                        .pass_order
                        .iter()
                        .copied()
                        .filter(|f| own.contains(f))
                        .collect();
                    if order.len() != own.len() {
                        return Err(format!(
                            "an edge has {} faces, each cut in a pass of its own: give their order in pass_order, naming {} (it shows on the part: a land cut first can leave a rounded edge above it)",
                            own.len(),
                            own.iter()
                                .map(|f| format!("{f:?}").to_lowercase())
                                .collect::<Vec<_>>()
                                .join(", ")
                        ));
                    }
                    order
                };
                let cuts: Vec<Pass> = order
                    .into_iter()
                    .filter_map(|f| edge.profile.plane(f))
                    .map(|plane| Pass {
                        plane,
                        shift: (half + spare) / plane.cos(),
                        half: half / plane.cos(),
                        feed: match bevel {
                            Some(b) if plane.slope != 0. => b.feed_mm_min,
                            _ => op.feed_mm_min,
                        },
                    })
                    .collect();
                for (pass, cut) in cuts.iter().enumerate() {
                    let row = FaceReport {
                        part,
                        hole,
                        pass,
                        face: cut.plane.face,
                        angle_deg: metallic::atan(cut.plane.slope.abs()).to_degrees(),
                        edges: 1,
                        beam_through_mm: thickness / cut.plane.cos(),
                        kerf_across_mm: 2. * cut.half,
                        path_offset_top_mm: cut.axis(thickness),
                        path_offset_bottom_mm: cut.axis(0.),
                        feed_mm_min: cut.feed,
                    };
                    let twin = |f: &&mut FaceReport| {
                        (f.part, f.hole, f.pass, f.face) == (part, hole, pass, row.face)
                            && f.angle_deg == row.angle_deg
                            && f.path_offset_top_mm == row.path_offset_top_mm
                            && f.path_offset_bottom_mm == row.path_offset_bottom_mm
                            && f.feed_mm_min == row.feed_mm_min
                    };
                    match faces.iter_mut().find(twin) {
                        Some(f) => f.edges += 1,
                        None => faces.push(row),
                    }
                }
                passes.push(cuts);
            }
            let lp = Loop {
                part,
                hole,
                edges,
                passes,
            };
            walls[part].push(
                shape::wall(&lp.edges, thickness, bottom, margin / 16.).map_err(|at| {
                    format!(
                        "{}: with these bevels nothing is left of it, or its edges no longer meet, {at}: the part is narrower there than the bevels cut back. Tilt less, leave a land, or put the drawn size on another face",
                        lp.name()
                    )
                })?,
            );
            loops.push(lp);
        }
        let limits = op
            .limits
            .as_ref()
            .filter(|l| !l.is_empty())
            .map(|l| PreparedLimits::new(l, half, op.tolerance_mm))
            .transpose()?;
        let mut planner =
            Planner {
                limits,
                parts: Parts { walls },
                kerfs: Kerfs::default(),
                top,
                bottom,
                thickness,
                half,
                spare,
                margin,
                needed: half + error + margin / 2.,
                pierce_clearance: op.pierce_clearance_mm.unwrap_or(kerf),
                torch: std::iter::once([0., cutter.shank_diameter_mm / 2.])
                    .chain(assembly.holders.iter().flat_map(|h| {
                        [[h.z_min_mm, h.radius_min_mm], [h.z_max_mm, h.radius_max_mm]]
                    }))
                    .collect(),
                sheet: [
                    [spec.min_mm[0], spec.min_mm[1]],
                    [spec.max_mm[0], spec.max_mm[1]],
                ],
                corners: vec![],
                crossings: 0,
                diagnostics: vec![],
                op: &op,
                cancel,
            };
        let order = cut_order(&definition, &loops, options, [initial[0], initial[1]])?;
        let z_travel = top + op.travel_height_mm;
        let mut program = Program {
            steps: VecDeque::new(),
            at: initial,
            axis: [0., 0., 1.],
            rapid_mm: 0.,
        };
        let straight = [0., 0., 1.];
        let (mut passes, mut pierces, mut open_starts) = (0, 0, 0);
        let mut torch_gap = f64::INFINITY;
        let mut upright = 1_f64;
        for &l in &order {
            let lp = &loops[l];
            let count = lp.passes.iter().map(Vec::len).max().unwrap_or(0);
            if count > 1 && lp.hole.is_none() {
                planner.diagnostics.push(format!(
                    "{}: its first of {count} passes cuts the part free; the later ones cut it where it lies",
                    lp.name()
                ));
            }
            for p in 0..count {
                let chains = planner.plan_pass(lp, p)?;
                passes += 1;
                for chain in chains {
                    let axis = planner.axis(&chain.pierce);
                    // Up, over with the head turning, and down.
                    let gap = planner.gap(op.travel_height_mm, axis[2].min(program.axis[2]));
                    if gap < op.torch_clearance_mm - 1e-9 {
                        return Err(format!(
                            "{}: while the head turns above the sheet, tilted up to {:.1} degrees, the low side of the torch is {gap:.3} mm above it, less than torch_clearance_mm {}: raise travel_height_mm by at least {:.3} mm",
                            lp.name(),
                            metallic::acos(axis[2].min(program.axis[2]).clamp(-1., 1.))
                                .to_degrees(),
                            op.torch_clearance_mm,
                            op.torch_clearance_mm - gap
                        ));
                    }
                    let here = program.at;
                    let level = z_travel.max(here[2]);
                    let tilt = program.axis;
                    program.rapid([here[0], here[1], level], tilt)?;
                    let fire = planner.nozzle(
                        &chain.pierce,
                        if chain.open {
                            op.cut_height_mm
                        } else {
                            op.pierce_height_mm
                        },
                    );
                    program.rapid([fire[0], fire[1], level], axis)?;
                    program.rapid(fire, axis)?;
                    if chain.open {
                        open_starts += 1;
                        program.event(Event::BeamStart {
                            power_percent: op.power_percent,
                        });
                    } else {
                        pierces += 1;
                        program.event(Event::Beam {
                            power_percent: op.power_percent,
                        });
                        if op.pierce_delay_s > 0. {
                            program.event(Event::Dwell {
                                seconds: op.pierce_delay_s,
                            });
                        }
                        let cut = planner.nozzle(&chain.pierce, op.cut_height_mm);
                        if distance(fire, cut) > 1e-6 {
                            program.steps.push_back(Step::Move {
                                curve: Curve::Line {
                                    start: fire,
                                    end: cut,
                                },
                                axis: planner.law(axis, axis)?,
                                kind: MoveKind::Plunge,
                                feed: Some(op.plunge_mm_min),
                            });
                            program.at = cut;
                        }
                    }
                    let mut controlled = false;
                    for leg in &chain.legs {
                        torch_gap =
                            torch_gap.min(planner.gap(op.cut_height_mm * leg.upright, leg.upright));
                        upright = upright.min(leg.upright);
                        let wanted = leg.part == Part::Edge
                            && match op.height_control {
                                HeightControlOn::Off => false,
                                HeightControlOn::Straight => leg.axis.is_fixed(),
                                HeightControlOn::All => true,
                            };
                        if wanted != controlled {
                            program.event(Event::HeightControl { on: wanted });
                            controlled = wanted;
                        }
                        let curve = joined(&leg.curve, program.at)?;
                        program.at = curve.end();
                        program.steps.push_back(Step::Move {
                            curve,
                            axis: leg.axis,
                            kind: match leg.part {
                                Part::LeadIn | Part::LeadOut => MoveKind::Lead,
                                Part::Edge | Part::Corner => MoveKind::Cut,
                            },
                            feed: Some(leg.feed),
                        });
                    }
                    if controlled {
                        program.event(Event::HeightControl { on: false });
                    }
                    program.event(Event::Beam { power_percent: 0. });
                    if let Some(last) = chain.legs.last() {
                        let end = planner.pose(last)?.pose(1.)?;
                        program.axis = if last.axis.is_fixed() {
                            straight
                        } else {
                            end.axis
                        };
                    }
                }
            }
            program.steps.push_back(Step::Done);
        }
        // The next operation finds the head as this one did: straight, above
        // the sheet, over where the beam last met it.
        let (at, axis) = (program.at, program.axis);
        program.rapid([at[0], at[1], z_travel], axis)?;
        if axis != straight {
            let l = (at[2] - top) / axis[2];
            program.rapid(
                [at[0] - l * axis[0], at[1] - l * axis[1], z_travel],
                straight,
            )?;
        }
        within_limits(&op, &program.steps, spec, half, cancel)?;
        let mut cut_length = 0_f64;
        let mut feed_seconds = 0_f64;
        let mut dwell_seconds = 0_f64;
        for step in &program.steps {
            match step {
                Step::Move {
                    curve,
                    kind,
                    feed: Some(feed),
                    ..
                } => {
                    let length = curve.prepare(op.tolerance_mm)?.length_mm();
                    feed_seconds += length / feed * 60.;
                    if *kind == MoveKind::Cut {
                        cut_length += length;
                    }
                }
                Step::Event(Event::Dwell { seconds }) => dwell_seconds += seconds,
                _ => {}
            }
        }
        if !dwell_seconds.is_finite() {
            return Err(
                "total dwell time exceeds the finite seconds range; check pierce_delay_s".into(),
            );
        }
        let Planner {
            corners,
            crossings,
            diagnostics,
            ..
        } = planner;
        let report = BevelCutReport {
            strategy: "bevel_cut",
            geometric_residual_status: ResidualStatus::Pending,
            kerf_mm: kerf,
            boundary_allowance_mm: spare,
            parts: definition.components.len(),
            loops: loops.len(),
            passes,
            pierces,
            open_starts,
            kerf_crossings: crossings,
            order: order
                .iter()
                .map(|&l| (loops[l].part, loops[l].hole))
                .collect(),
            faces,
            max_angle_deg: metallic::acos(upright.clamp(-1., 1.)).to_degrees(),
            max_beam_through_mm: thickness / upright,
            torch_gap_mm: torch_gap,
            cut_length_mm: cut_length,
            corner_length_mm: corners
                .iter()
                .filter(|c| c.kind == CornerKind::Loop)
                .map(|c| c.length_mm)
                .sum(),
            corners,
            rapid_length_mm: program.rapid_mm,
            feed_seconds,
            dwell_seconds,
            loops_completed: 0,
            diagnostics,
        };
        // Events before the first move are handed out before it.
        let mut steps = program.steps;
        let mut events = vec![];
        while let Some(Step::Event(_)) = steps.front() {
            if let Some(Step::Event(e)) = steps.pop_front() {
                events.push(e);
            }
        }
        Ok(Self {
            id: op.id,
            tool: op.tool,
            work_offset: op.work_offset,
            tool_number: op.tool_number,
            length_register: op.length_register,
            initial,
            spec: spec.clone(),
            steps,
            events,
            next_id: first_id,
            expected_generation: None,
            drained: false,
            tolerance: op.tolerance_mm,
            report,
        })
    }

    pub fn report(&self) -> &BevelCutReport {
        &self.report
    }
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        vec![
            Event::WorkOffset {
                number: self.work_offset,
            },
            Event::ToolChange {
                tool: self.tool.clone(),
                number: self.tool_number,
                length_register: self.length_register,
                position_after_mm: self.initial,
            },
        ]
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        vec![]
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("bevel cut report cancelled".into());
        }
        if !self.drained {
            return Err("drain committed bevel cut motions first".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Estimated;
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if stock.spec() != &self.spec
            || self
                .expected_generation
                .is_some_and(|g| g != stock.generation())
        {
            return Err("commit preceding bevel cut motion to matching stock".into());
        }
        if cancel.is_cancelled() {
            return Err("bevel cut cancelled".into());
        }
        while let Some(step) = self.steps.pop_front() {
            match step {
                Step::Event(e) => self.events.push(e),
                Step::Done => self.report.loops_completed += 1,
                Step::Move {
                    curve,
                    axis,
                    kind,
                    feed,
                } => {
                    curve.prepare(self.tolerance)?;
                    let motion = Motion {
                        id: self.next_id,
                        operation: self.id.clone(),
                        tool: self.tool.clone(),
                        curve,
                        kind,
                        feed_mm_min: feed,
                        axis,
                    };
                    motion.validate_pose_feed(None)?;
                    self.next_id += 1;
                    self.expected_generation = Some(stock.generation() + 1);
                    // Events due right after this move wait for take_events.
                    while let Some(Step::Event(_) | Step::Done) = self.steps.front() {
                        match self.steps.pop_front() {
                            Some(Step::Event(e)) => self.events.push(e),
                            _ => self.report.loops_completed += 1,
                        }
                    }
                    return Ok(Some(motion));
                }
            }
        }
        self.drained = true;
        Ok(None)
    }
}

/// A planned curve starting exactly where the last move ended.
fn joined(curve: &Curve, at: Vec3) -> Result<Curve, String> {
    if distance(curve.start(), at) > 1e-6 {
        return Err(
            "a cut does not begin where the last one ended; this is a planner defect: report it"
                .into(),
        );
    }
    let mut curve = curve.clone();
    match &mut curve {
        Curve::Line { start, .. } => *start = at,
        Curve::Arc {
            start, end, center, ..
        } => {
            // Level with its start.
            *start = at;
            end[2] = at[2];
            center[2] = at[2];
        }
        Curve::Helix { .. } => {}
    }
    Ok(curve)
}

/// The loops in the order they are cut: a part inside another part's hole
/// before that part, a part's holes before its outline, otherwise the
/// nearest next.
fn cut_order(
    definition: &PlanarRegion,
    loops: &[Loop],
    options: ConstructionOptions,
    from: P2,
) -> Result<Vec<usize>, String> {
    let holes: Vec<(usize, PreparedRegion)> = definition
        .components
        .iter()
        .enumerate()
        .flat_map(|(i, c)| c.holes.iter().map(move |h| (i, h)))
        .map(|(i, h)| {
            PlanarRegion {
                name: "hole".into(),
                source: serde_json::Value::Null,
                components: vec![Component {
                    outer: h.clone(),
                    holes: vec![],
                }],
                ..definition.clone()
            }
            .prepare(options)
            .map(|r| (i, r))
        })
        .collect::<Result<_, _>>()?;
    let mut depth = vec![];
    for (i, c) in definition.components.iter().enumerate() {
        let v = c.outer.vertices[0];
        let mut around = 0;
        for (owner, hole) in &holes {
            if *owner != i && hole.query([v[0], v[1]])?.signed_clearance_mm.unwrap_or(-1.) > 0. {
                around += 1;
            }
        }
        depth.push(around);
    }
    let start = |l: usize| loops[l].edges[0].at(0., 0.);
    let mut at = from;
    let mut order = vec![];
    let mut left: Vec<usize> = (0..definition.components.len()).collect();
    let nearest = |of: &[usize], at: P2| {
        of.iter().copied().min_by(|&a, &b| {
            let far = |l: usize| {
                let s = start(l);
                metallic::hypot(s[0] - at[0], s[1] - at[1])
            };
            far(a).total_cmp(&far(b)).then(a.cmp(&b))
        })
    };
    while !left.is_empty() {
        let deepest = left.iter().map(|&i| depth[i]).max().unwrap_or(0);
        let outlines: Vec<usize> = (0..loops.len())
            .filter(|&l| {
                loops[l].hole.is_none()
                    && left.contains(&loops[l].part)
                    && depth[loops[l].part] == deepest
            })
            .collect();
        let Some(outline) = nearest(&outlines, at) else {
            break;
        };
        let part = loops[outline].part;
        left.retain(|&i| i != part);
        let mut own: Vec<usize> = (0..loops.len())
            .filter(|&l| loops[l].part == part && loops[l].hole.is_some())
            .collect();
        while let Some(l) = nearest(&own, at) {
            own.retain(|&o| o != l);
            at = start(l);
            order.push(l);
        }
        at = start(outline);
        order.push(outline);
    }
    Ok(order)
}

/// Whether the kerf of a fed move, at every height of the sheet (`sheet`: its
/// bottom and top), is proven inside the containment and out of the avoid
/// areas.
fn kept(
    limits: &PreparedLimits,
    pose: &PoseMove,
    sheet: [f64; 2],
    half: f64,
    cancel: &impl CancelSignal,
) -> Result<bool, String> {
    let bottom = sheet[0];
    // Stretches of the path and of the sheet's depth, each held to the
    // limits by its middle and how far its corners lie from that.
    let mut stack = vec![([0., 1.], sheet)];
    while let Some((s, z)) = stack.pop() {
        if cancel.is_cancelled() {
            return Err("bevel cut planning cancelled".into());
        }
        let piece = pose.piece(s[0], s[1])?;
        let upright = piece.start.axis[2].min(piece.end.axis[2]);
        let mut corners = [[0.; 2]; 4];
        for (k, (p, z)) in [
            (&piece.start, z[0]),
            (&piece.start, z[1]),
            (&piece.end, z[0]),
            (&piece.end, z[1]),
        ]
        .into_iter()
        .enumerate()
        {
            let l = (p.tip[2] - z) / p.axis[2];
            corners[k] = [p.tip[0] - l * p.axis[0], p.tip[1] - l * p.axis[1]];
        }
        let mid: P2 = std::array::from_fn(|c| corners.iter().map(|p| p[c]).sum::<f64>() / 4.);
        // As in `Planner::off`: how far a foot strays from its chord.
        let turn = 2. * piece.axis_error_rad;
        let drop = piece.start.tip[2].max(piece.end.tip[2]) - bottom;
        let climb = (piece.end.tip[2] - piece.start.tip[2]).abs();
        let stray = piece.tip_error_mm
            + drop * turn * turn / (4. * upright.powi(3))
            + climb * turn / (4. * upright.powi(2));
        let spread = corners
            .iter()
            .map(|p| metallic::hypot(p[0] - mid[0], p[1] - mid[1]))
            .fold(0., f64::max);
        let room = limits.margin(mid, bottom, true)? + half - half / upright;
        if room >= spread + stray {
            continue;
        }
        if room < -(spread + stray) || spread + stray <= 0.005 {
            return Ok(false);
        }
        let apart = |a: P2, b: P2| metallic::hypot(a[0] - b[0], a[1] - b[1]);
        let run = apart(corners[2], corners[0]).max(apart(corners[3], corners[1]));
        if run + stray >= apart(corners[1], corners[0]) {
            let m = (s[0] + s[1]) / 2.;
            stack.push(([m, s[1]], z));
            stack.push(([s[0], m], z));
        } else {
            let m = (z[0] + z[1]) / 2.;
            stack.push((s, [z[0], m]));
            stack.push((s, [m, z[1]]));
        }
    }
    Ok(true)
}

/// Every move keeps the machining limits: the kerf, at every depth of the
/// sheet, inside the containment and out of the avoid areas, and the rapids
/// as any operation's.
fn within_limits(
    op: &BevelCutOperation,
    steps: &VecDeque<Step>,
    spec: &StockSpec,
    half: f64,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    let Some(limits) = op.limits.as_ref().filter(|l| !l.is_empty()) else {
        return Ok(());
    };
    let straight = PreparedLimits::new(limits, half, op.tolerance_mm)?;
    for step in steps {
        let Step::Move {
            curve,
            axis,
            kind,
            feed,
        } = step
        else {
            continue;
        };
        let allowed = if kind.is_rapid() {
            straight.allows_curve(curve, false)?
        } else {
            let motion = Motion {
                id: 1,
                operation: op.id.clone(),
                tool: op.tool.clone(),
                kind: *kind,
                curve: curve.clone(),
                feed_mm_min: *feed,
                axis: *axis,
            };
            let pose = PoseMove::of(&motion, &WorkFrame::identity(), op.tolerance_mm, None)?;
            kept(
                &straight,
                &pose,
                [spec.min_mm[2], spec.max_mm[2]],
                half,
                cancel,
            )?
        };
        if !allowed {
            return Err(format!(
                "a {kind:?} move reaches an avoid area or leaves containment; change the limits or part placement"
            ));
        }
    }
    Ok(())
}
