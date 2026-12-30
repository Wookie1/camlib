//! Five-axis finishing: a cutter led over a surface with its axis turning
//! (#6; `docs/multi-axis.md` 8.1-8.5, 8.8).
//!
//! The plan, pass by pass:
//!
//! 1. contacts along the pattern's paths (`passes`), with the smooth normal
//!    and the feed direction at each;
//! 2. the axis the field wants there, turned away by the least angle where
//!    the cutter, neck, shank or holder would touch the part (`field`);
//! 3. the axes smoothed, in the machine's rotary joints when it is known,
//!    otherwise by how fast they turn along the path (`smooth`), and each
//!    smoothed pose placed and proven again, going back toward the wanted
//!    one where it does not stand clear;
//! 4. straight moves of the tip with the axis turning at a constant rate,
//!    each within `path_error_mm` of the surface and each proven against the
//!    part (`ObliqueSurface::check_move`), cut finer until it is;
//! 5. a way in and out along the tool's axis for every pass, proven the same
//!    way.
//!
//! A contact no allowed axis reaches, and a move that is not proven, is
//! never cut. It is left and reported, or the operation is refused, as it
//! declares.
//!
//! Between passes the tool backs off along its axis. Where the stock's
//! height view and the part prove a short way over it takes that; otherwise
//! it leaves the box that holds stock and part altogether and turns there,
//! where nothing can be in its way: a pose is clear of a convex body when
//! the plane through its tip square to its axis is, since the whole tool is
//! on the far side of that plane.
use super::{
    along,
    bodies::MachineBodies,
    contact::{Contact, DriveSurface, stepover_for},
    distance, dot,
    field::{AxisField, Blocked, Placed, Placer, law},
    groove::{Groove, GrooveReport, GrooveSpec},
    lerp,
    passes::{ContactPattern, Stroke, contacts, order, strokes},
    round,
    smooth::{self, JointLimit},
    square_to, stock_view, sub, tangent, turned, unit,
};
use crate::{
    kinematics::{Kinematics, PreparedKinematics, angle_between, rotate},
    motion::{
        Coolant, Curve, Event, MIN_LINE_MM, Motion, MoveKind, SpindleDirection, Vec3, WorkFrame,
    },
    pocket::ResidualStatus,
    pose_lowering::room::{Route, Stand, TurningRoom, only_tilt, turned_about},
    stock::{CancelSignal, Stock, StockSpec},
    surface::{SurfaceMesh, oblique::ObliqueSurface},
    tool::{CutterShape, ToolAssembly, valid_id},
};
use serde::{Deserialize, Serialize};
use std::{collections::VecDeque, f64::consts::TAU};

/// The machine an operation is planned for.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisMachine {
    /// Its rotary joints, with the part placed on it.
    pub kinematics: Kinematics,
    /// The setup's coordinates, which the operation is given in, placed in
    /// the part's.
    #[serde(default = "WorkFrame::identity")]
    pub frame: WorkFrame,
    /// Where its rotary joints stand as the operation begins; where they
    /// point the tool along the setup's +Z when not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_rad: Option<[f64; 2]>,
    /// Its bodies, with the same kinematics: the tool is then set only where
    /// they, the tool and what holds the part are clear of each other.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model: Option<Box<crate::machine::Model>>,
}
impl AxisMachine {
    /// The machine with the setup's coordinates in place of the part's.
    pub(crate) fn prepare(&self) -> Result<PreparedKinematics, String> {
        self.frame.validate()?;
        let part = &self.kinematics.part_to_machine;
        let place = |v: Vec3| sub(part.to_design(v), part.origin_mm);
        self.kinematics.prepare()?.with_part(WorkFrame {
            origin_mm: part.to_design(self.frame.origin_mm),
            x: place(self.frame.x),
            y: place(self.frame.y),
            z: place(self.frame.z),
        })
    }
    /// What its rotary joints have the travel for, and where they stand as the
    /// operation begins, the tool along the setup's +Z. None on a machine
    /// whose joints never run out, or that cannot stand so: the post says
    /// that.
    pub(crate) fn room(&self) -> Result<Option<(TurningRoom, Stand, [f64; 2])>, String> {
        let machine = self.prepare()?;
        let Some(room) = TurningRoom::new(&machine) else {
            return Ok(None);
        };
        let start = match self.rotary_rad {
            Some(start) => start,
            None => match machine.reach_axis(UP, [0.; 2])?.first() {
                Some(found) => found.rotary_rad,
                None => return Ok(None),
            },
        };
        let stand = room.stand(UP, start)?;
        Ok(Some((room, stand, start)))
    }
}

/// What to do about a place no allowed tool axis can cut.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Unreachable {
    /// Refuse the operation, naming the first such place.
    #[default]
    Refuse,
    /// Leave the material there and report where and how much.
    Leave,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.
}
fn is_false(v: &bool) -> bool {
    !*v
}
fn is_refuse(v: &Unreachable) -> bool {
    *v == Unreachable::Refuse
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MultiaxisFinishOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    /// The faces to finish, their facets counterclockwise seen from outside
    /// the material. Its `surface_error_mm` also says which edges are
    /// creases (`contact`).
    pub surface: G,
    /// The rest of the part, which the whole tool stays off. None: the
    /// surface is all there is to hit.
    #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
    pub part: Option<G>,
    pub pattern: ContactPattern,
    /// The distance between passes along the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepover_mm: Option<f64>,
    /// Or the scallop to leave: the distance follows from the curvature of
    /// the cutter and the part across the feed (8.5, 8.6).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scallop_height_mm: Option<f64>,
    /// With `scallop_height_mm`, the most the distance may be. Default: half
    /// the cutter's diameter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_stepover_mm: Option<f64>,
    pub axis: AxisField,
    /// The most the axis may be turned from the field's to keep the tool
    /// off the part (degrees); 0: not at all.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub avoid_tilt_deg: f64,
    /// The most smoothing may move the axis (degrees); 0: no smoothing.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub max_deviation_deg: f64,
    /// Smooth until the axis turns by no more than this along the path
    /// (degrees per millimetre), instead of to the machine's own limits.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_turn_deg_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<Box<AxisMachine>>,
    #[serde(default, skip_serializing_if = "is_refuse")]
    pub unreachable: Unreachable,
    /// Rest finishing: cut only where the stock may still stand more than
    /// this above the finished surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_threshold_mm: Option<f64>,
    /// Passes whose ends are within this of each other are joined by a cut
    /// along the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_within_mm: Option<f64>,
    /// Cut every pass climb (conventional with `reverse`), instead of from
    /// whichever end is nearer.
    #[serde(default, skip_serializing_if = "is_false")]
    pub one_way: bool,
    /// Conventional passes, with a clockwise spindle; given curves the
    /// other way round.
    #[serde(default, skip_serializing_if = "is_false")]
    pub reverse: bool,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub stock_to_leave_mm: f64,
    /// How far the cut may be from the surface, either way.
    pub path_error_mm: f64,
    /// The neck, shank and holder stay this far off the part, and links off
    /// everything.
    pub clearance_mm: f64,
    /// How far the tool backs off along its axis between passes, and where
    /// the plunge feed begins on the way in, where that is proven clear.
    pub retract_mm: f64,
    /// Where the operation starts and ends: above everything, fixtures
    /// included.
    pub clearance_z_mm: f64,
    /// The most the tip, and the contact point over the part, may move at.
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub tolerance_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
}
impl<G> MultiaxisFinishOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<MultiaxisFinishOperation<H>, E> {
        Ok(MultiaxisFinishOperation {
            surface: f(self.surface)?,
            part: self.part.map(&mut *f).transpose()?,
            id: self.id,
            tool: self.tool,
            pattern: self.pattern,
            stepover_mm: self.stepover_mm,
            scallop_height_mm: self.scallop_height_mm,
            max_stepover_mm: self.max_stepover_mm,
            axis: self.axis,
            avoid_tilt_deg: self.avoid_tilt_deg,
            max_deviation_deg: self.max_deviation_deg,
            max_turn_deg_mm: self.max_turn_deg_mm,
            machine: self.machine,
            unreachable: self.unreachable,
            rest_threshold_mm: self.rest_threshold_mm,
            link_within_mm: self.link_within_mm,
            one_way: self.one_way,
            reverse: self.reverse,
            stock_to_leave_mm: self.stock_to_leave_mm,
            path_error_mm: self.path_error_mm,
            clearance_mm: self.clearance_mm,
            retract_mm: self.retract_mm,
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

/// A place left uncut.
#[derive(Clone, Debug, Serialize)]
pub struct Unreached {
    pub point_mm: Vec3,
    pub reason: String,
}

#[derive(Clone, Debug, Serialize)]
pub struct MultiaxisReport {
    pub strategy: &'static str,
    pub pattern: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub triangles: usize,
    /// Passes of the pattern, and the cuts they became (a pass is cut in
    /// pieces round places that are left or already finished).
    pub passes: usize,
    pub cuts: usize,
    /// Cuts joined to the one before along the surface.
    pub linked: usize,
    pub contacts: usize,
    pub cut_moves: usize,
    /// Least and most distance between passes asked of the pattern.
    pub stepover_mm: Option<[f64; 2]>,
    pub scallop_height_mm: Option<f64>,
    /// The most the tool leans from the surface's normal, along the cuts.
    pub max_inclination_deg: f64,
    /// Contacts whose axis was turned from the field's to clear the part,
    /// and by how much at most.
    pub tilted_contacts: usize,
    pub max_tilt_deg: f64,
    /// Contacts whose axis smoothing moved, and by how much at most.
    pub smoothed_contacts: usize,
    pub max_deviation_deg: f64,
    /// Steps along the passes whose rotary rate or acceleration (or turn
    /// per millimetre) the smoothing could not bring under the limit within
    /// its allowance: the feed does it when the moves are lowered.
    pub steps_left_to_the_feed: usize,
    /// Times a cut was broken because a rotary joint had to turn back.
    pub rewinds: usize,
    /// The most the smooth normal leaves a facet's own.
    pub normal_spread_deg: f64,
    /// The most a cutter was raised along its axis to keep it out of the
    /// mesh, after being set by the smooth normal.
    pub max_lift_mm: f64,
    /// Places left uncut: how many, their length along the passes, the
    /// first one and why.
    pub unreached: usize,
    pub unreached_mm: f64,
    pub first_unreached: Option<Unreached>,
    /// Length of pass left out because no more than the threshold stands
    /// there.
    pub finished_already_mm: f64,
    pub path_error_mm: f64,
    pub stock_to_leave_mm: f64,
    pub surface_error_mm: f64,
    /// The grooves cut, for a pointed cutter led under the surface.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub groove: Option<GrooveReport>,
    pub clearance_proof: &'static str,
}

/// The contact at each end of an emitted cutting move, for a check of the
/// move that does not trust how it was planned.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct CutContact {
    pub motion: u64,
    pub from: Contact,
    pub to: Contact,
}

type Pose = (Vec3, Vec3);

/// A contact with the tool on it.
#[derive(Clone, Copy, Debug)]
struct Sample {
    contact: Contact,
    /// The normal was given by the caller, not taken from the surface.
    given: bool,
    /// The field's axis there.
    wanted: Vec3,
    placed: Placed,
    /// The move that arrives here joins two cuts.
    link: bool,
}
impl Sample {
    fn pose(&self) -> Pose {
        (self.placed.tip, self.placed.axis)
    }
    /// The contact with the tool on it.
    fn stand(&self) -> (&Contact, Pose) {
        (&self.contact, self.pose())
    }
}

/// A stretch of pass that is not cut, with why.
struct Left {
    point: Vec3,
    length: f64,
    why: Blocked,
}

/// The most the axis turns in one move (radians): beyond it a straight tip
/// line and a turning tool say little about each other.
const TURN: f64 = 0.35;
/// The axis of a move is this near the planned one at every contact it
/// passes (radians), so thinning the contacts does not undo the smoothing.
const FOLLOW: f64 = 0.01;
/// Contacts nearer each other than this share of the path error, with
/// different normals, are one place on a sharp edge, which the tool turns
/// round.
const EDGE: f64 = 0.1;
/// Of the path error: what a move between two neighbouring contacts may
/// use, and what thinning the contacts may use. Together they are all of it.
const BETWEEN: f64 = 0.25;
const THINNING: f64 = 0.75;
/// The axis turns by at most this between two poses out of the way
/// (radians).
const SWING: f64 = 0.5;
/// The setup's own tool axis.
const UP: Vec3 = [0., 0., 1.];

struct Planner {
    placer: Placer,
    /// The machine as if the joint that winds had no end (`smooth`).
    endless: Option<PreparedKinematics>,
    /// What its joints have the travel for, where they have ends.
    room: Option<TurningRoom>,
    surface: DriveSurface,
    field: AxisField,
    avoid: f64,
    deviation: f64,
    turn: Option<f64>,
    feed: f64,
    sample: f64,
    retract: f64,
    limits: Vec<JointLimit>,
    tool: Vec<[f64; 3]>,
    centre_cutting: bool,
    /// The box that holds stock and part, and how far off it the tool
    /// travels.
    low: Vec3,
    high: Vec3,
    margin: f64,
    /// The height the upright tool travels at: the clearance height, or the
    /// clearance over the part where that is higher.
    level: f64,
}

/// What a pass came to.
#[derive(Default)]
struct Pass {
    cuts: Vec<Vec<Sample>>,
    left: Vec<Left>,
    contacts: usize,
    tilted: usize,
    /// Most the axis was turned from the field's (radians), and most the
    /// smoothing moved it.
    tilt: f64,
    smoothed: usize,
    drift: f64,
    over: usize,
    rewinds: usize,
    groove: Option<GrooveReport>,
}

impl Planner {
    // --- 2 and 3: the axis at each contact -------------------------------

    fn set(
        &self,
        contact: Contact,
        given: bool,
        prefer: Option<Vec3>,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Sample, Blocked>, String> {
        let wanted = match self.field.axis(&contact) {
            Ok(axis) => axis,
            Err(why) => return Ok(Err(Blocked::Field(why))),
        };
        let found = self
            .placer
            .avoid(&contact, wanted, self.avoid, prefer, cancel)?;
        Ok(found.map(|placed| Sample {
            contact,
            given,
            wanted,
            placed,
            link: false,
        }))
    }

    /// The pass through `contacts`: cut where it can be, in pieces.
    ///
    /// Whether a groove may come out through a side that leans far under the
    /// surface shows only once all of it is known. Where one may not, it is
    /// laid again so that it comes out through none.
    fn pass(
        &self,
        contacts: &[Contact],
        given: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Pass, String> {
        let pass = self.pieces(contacts, given, cancel)?;
        if !pass.left.iter().any(|l| matches!(l.why, Blocked::Edge(_))) {
            return Ok(pass);
        }
        let closed = |c: &Contact| Contact { closed: true, ..*c };
        let contacts: Vec<Contact> = contacts.iter().map(closed).collect();
        self.pieces(&contacts, given, cancel)
    }
    fn pieces(
        &self,
        contacts: &[Contact],
        given: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Pass, String> {
        let mut out = Pass {
            contacts: contacts.len(),
            ..Pass::default()
        };
        let mut runs: Vec<Vec<Sample>> = vec![vec![]];
        let mut blocked = false;
        for (i, &contact) in contacts.iter().enumerate() {
            let before = runs.last().and_then(|r| r.last());
            let prefer = before
                .filter(|s| s.placed.axis != s.wanted)
                .map(|s| s.placed.axis);
            match self.set(contact, given, prefer, cancel)? {
                Ok(sample) => {
                    if let Some(run) = runs.last_mut() {
                        run.push(sample);
                    }
                    blocked = false;
                }
                Err(why) => {
                    let near = |j: usize| distance(contact.point, contacts[j].point) / 2.;
                    let length = if i > 0 { near(i - 1) } else { 0. }
                        + if i + 1 < contacts.len() {
                            near(i + 1)
                        } else {
                            0.
                        };
                    if blocked && let Some(last) = out.left.last_mut() {
                        last.length += length;
                    } else {
                        out.left.push(Left {
                            point: contact.point,
                            length,
                            why,
                        });
                        runs.push(vec![]);
                    }
                    blocked = true;
                }
            }
        }
        for mut run in runs {
            if run.is_empty() {
                continue;
            }
            self.ease(&mut run, cancel)?;
            for s in run.iter().filter(|s| s.placed.axis != s.wanted) {
                out.tilted += 1;
                out.tilt = out.tilt.max(angle_between(s.placed.axis, s.wanted));
            }
            for mut piece in self.smooth(run, &mut out, cancel)? {
                if piece.len() == 1 {
                    // Alone between two places that cannot be cut: a touch
                    // of the cutter, no cut.
                    let only = piece.remove(0);
                    out.left.push(Left {
                        point: only.contact.point,
                        length: 0.,
                        why: Blocked::Unproven("no neighbouring contact can be cut".into()),
                    });
                    continue;
                }
                self.moves(piece, &mut out, cancel)?;
            }
        }
        self.bridge(&mut out.cuts, cancel)?;
        // Nothing is cut that the tool cannot come to and leave, and no
        // groove that would not be all there.
        for cut in std::mem::take(&mut out.cuts) {
            let (first, last) = (cut[0], cut[cut.len() - 1]);
            let mut why = None;
            if !(self.way(&first, cancel)? && self.way(&last, cancel)?) {
                why = Some(Blocked::Unproven(
                    "there is no way in or out along the tool's axis that clears the part".into(),
                ));
            } else if let Some(groove) = &self.placer.groove {
                let stands: Vec<(Contact, Pose)> =
                    cut.iter().map(|s| (s.contact, s.pose())).collect();
                match groove.whole(&self.placer, &stands, cancel)? {
                    Ok(found) => out.groove.get_or_insert(found).join(&found),
                    Err(short) => why = Some(short),
                }
            }
            let Some(why) = why else {
                out.cuts.push(cut);
                continue;
            };
            out.left.push(Left {
                point: first.contact.point,
                length: cut
                    .windows(2)
                    .map(|w| distance(w[0].contact.point, w[1].contact.point))
                    .sum(),
                why,
            });
        }
        Ok(out)
    }

    /// A jump of the axis beside a contact that needed turning is spread
    /// back over the contacts before it and on over those after, as far as
    /// the tool stands clear there and the axis stays within what turning
    /// away is allowed.
    fn ease(&self, run: &mut [Sample], cancel: &impl CancelSignal) -> Result<(), String> {
        const STEP: f64 = 0.05;
        if self.avoid <= 0. {
            return Ok(());
        }
        let n = run.len();
        let pairs = (1..n)
            .rev()
            .map(|i| (i, i - 1))
            .chain((1..n).map(|i| (i - 1, i)));
        for (from, to) in pairs {
            let (a, b) = (run[from], run[to]);
            let angle = angle_between(a.placed.axis, b.placed.axis);
            if angle <= STEP || a.placed.axis == a.wanted {
                continue;
            }
            let axis = turned(a.placed.axis, b.placed.axis, STEP / angle);
            if angle_between(axis, b.wanted) > self.avoid {
                continue;
            }
            if let Ok(placed) = self.placer.place(&b.contact, axis, cancel)? {
                run[to].placed = placed;
            }
        }
        Ok(())
    }

    /// Between two samples: how far the tip and the contact point go, the
    /// longer of the two.
    fn travel(run: &[Sample]) -> Vec<f64> {
        run.windows(2)
            .map(|w| {
                distance(w[0].placed.tip, w[1].placed.tip)
                    .max(distance(w[0].contact.point, w[1].contact.point))
                    .max(1e-6)
            })
            .collect()
    }

    /// The axes along a run smoothed. The run comes back in pieces where a
    /// rotary joint has to turn back between them.
    fn smooth(
        &self,
        run: Vec<Sample>,
        out: &mut Pass,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Vec<Sample>>, String> {
        // Where the joint that winds runs out the cut is broken once its moves
        // are known (`MultiaxisPlan::route`), so its ends say nothing here.
        let Some(machine) = self.endless.as_ref().filter(|_| self.turn.is_none()) else {
            let Some(most) = self.turn else {
                return Ok(vec![run]);
            };
            let axes: Vec<Vec3> = run.iter().map(|s| s.placed.axis).collect();
            let lengths = Self::travel(&run);
            let near = |values: &[Vec3]| self.near(&axes, values.iter().copied());
            let got = smooth::axes(&axes, &lengths, most, near);
            let run = self.apply(run, &got.values, out, cancel)?;
            let axes: Vec<Vec3> = run.iter().map(|s| s.placed.axis).collect();
            out.over += smooth::over_turn(&axes, &lengths, most);
            return Ok(vec![run]);
        };
        if machine.rotary() == 0 {
            return Ok(vec![run]);
        }
        let mut pieces = vec![];
        let mut rest = run;
        while !rest.is_empty() {
            let axes: Vec<Vec3> = rest.iter().map(|s| s.placed.axis).collect();
            let seconds: Vec<f64> = Self::travel(&rest)
                .iter()
                .map(|l| l / self.feed * 60.)
                .collect();
            let start = machine
                .reach_axis(axes[0], [0.; 2])?
                .first()
                .map(|s| s.rotary_rad)
                .ok_or_else(|| machine.unreachable(axes[0]))?;
            // As much of the run as the joints can follow without turning
            // back: all of it, or the longest start of it.
            let joints = |n: usize| {
                crate::pose_lowering::choose_joints(&axes[..n], &seconds[..n - 1], machine, start)
            };
            let (count, wanted) = match joints(axes.len()) {
                Ok(all) => (axes.len(), all),
                Err(why) => {
                    let (mut low, mut high, mut best) = (1, axes.len(), None);
                    while high - low > 1 {
                        let middle = (low + high) / 2;
                        match joints(middle) {
                            Ok(found) => (low, best) = (middle, Some(found)),
                            Err(_) => high = middle,
                        }
                    }
                    let Some(best) = best else {
                        // Not even two contacts together: not a joint
                        // running out of travel.
                        return Err(why);
                    };
                    out.rewinds += 1;
                    (low, best)
                }
            };
            let mut tail = rest.split_off(count);
            if !tail.is_empty() {
                // Both pieces are cut to the contact they part at.
                tail.insert(0, rest[count - 1]);
            }
            let near = |values: &[[f64; 2]]| {
                self.near(&axes[..count], values.iter().map(|v| machine.axis(v)))
            };
            let got = smooth::joints(&wanted, &seconds[..count - 1], &self.limits, near);
            if !got.held {
                for (k, limit) in self.limits.iter().enumerate() {
                    let one: Vec<f64> = got.values.iter().map(|v| v[k]).collect();
                    out.over += smooth::over_limit(&one, &seconds[..count - 1], limit);
                }
            }
            let axes: Vec<Vec3> = if got.weight > 0. {
                got.values.iter().map(|v| machine.axis(v)).collect()
            } else {
                axes[..count].to_vec()
            };
            pieces.push(self.apply(rest, &axes, out, cancel)?);
            rest = tail;
        }
        Ok(pieces)
    }
    /// Whether smoothed axes are within the declared angle of the wanted.
    fn near(&self, wanted: &[Vec3], values: impl Iterator<Item = Vec3>) -> bool {
        wanted
            .iter()
            .zip(values)
            .all(|(a, b)| angle_between(*a, b) <= self.deviation)
    }
    /// The run with these axes, each as far as the tool stands clear.
    fn apply(
        &self,
        mut run: Vec<Sample>,
        axes: &[Vec3],
        out: &mut Pass,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Sample>, String> {
        for (s, &axis) in run.iter_mut().zip(axes) {
            // Numeric safety: an axis back from the joints that gave it.
            if angle_between(s.placed.axis, axis) <= 1e-9 {
                continue;
            }
            let before = s.placed.axis;
            s.placed = self.placer.toward(&s.contact, s.placed, axis, cancel)?;
            out.smoothed += 1;
            out.drift = out.drift.max(angle_between(before, s.placed.axis));
        }
        Ok(run)
    }

    // --- 4: the moves ----------------------------------------------------

    /// Whether the tool going straight from `a` to `b` does at `m` what was
    /// planned there, in the pose nearest the one planned: the cutter off
    /// the surface along the normal, and beside its path, by no more than
    /// that share of the path error, the axis within `FOLLOW`.
    ///
    /// A cutter raised onto the mesh's facets at `m` may be anywhere between
    /// there and where the smooth surface alone puts it: both are within
    /// the mesh's error of the part.
    fn follows(&self, a: &Sample, b: &Sample, m: &Sample, share: f64) -> bool {
        let (a, b, most) = (a.pose(), b.pose(), share * self.placer.path_error_mm);
        let d = sub(b.0, a.0);
        let l2 = dot(d, d);
        let turn = angle_between(a.1, b.1);
        // Where the tip stands still the turn itself says how far along.
        let s = if l2 > 1e-12 {
            dot(sub(m.placed.tip, a.0), d) / l2
        } else if turn > 0. {
            angle_between(a.1, m.placed.axis) / turn
        } else {
            0.5
        };
        let s = s.clamp(0., 1.);
        let axis = turned(a.1, b.1, s);
        let Some(planned) = self.placer.touch(&m.contact, axis) else {
            return false;
        };
        let off = sub(along(a.0, d, s), planned);
        let (n, side) = (
            m.contact.normal,
            super::cross(m.contact.normal, m.contact.feed),
        );
        dot(off, n) >= -most
            && dot(off, n) <= most + m.placed.lift_mm
            && dot(off, side).abs() <= most + m.placed.lift_mm
            && angle_between(axis, m.placed.axis) <= FOLLOW
    }
    /// The contact a `share` of the way from `a` to `b`. Where both have the
    /// axis the field wants, so has it; otherwise the axis that share of the
    /// way between theirs, or as near it as the tool stands clear. Never
    /// further from the field's axis than turning away and smoothing
    /// together are allowed.
    fn between(
        &self,
        a: &Sample,
        b: &Sample,
        share: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Sample, Blocked>, String> {
        let (pa, pb) = (a.contact.point, b.contact.point);
        // On the side of a sharp edge the first is on, as their pass is.
        let halfway = lerp(pa, pb, share);
        let foot = if a.given {
            self.surface.nearest(halfway)
        } else {
            self.surface.nearest_beside(halfway, a.contact.normal)
        };
        let one_place = distance(pa, pb) <= EDGE * self.placer.path_error_mm;
        let normal = if a.given || one_place {
            unit(lerp(a.contact.normal, b.contact.normal, share)).unwrap_or(a.contact.normal)
        } else {
            self.surface.normal(&foot)
        };
        // Round a corner of the path as round an edge: at one place, from
        // the one direction to the other.
        let ahead = if one_place {
            round(a.contact.feed, b.contact.feed, normal, share)
        } else {
            sub(pb, pa)
        };
        let feed = tangent(ahead, normal)
            .or_else(|| tangent(a.contact.feed, normal))
            .unwrap_or_else(|| square_to(normal));
        let contact = Contact {
            point: foot.point,
            normal,
            feed,
            closed: a.contact.closed || b.contact.closed,
        };
        let partway = turned(a.placed.axis, b.placed.axis, share);
        let wanted = if b.link {
            // A link goes across the passes: a field that leans with the
            // feed says nothing about it.
            partway
        } else {
            match self.field.axis(&contact) {
                Ok(axis) => axis,
                Err(why) => return Ok(Err(Blocked::Field(why))),
            }
        };
        let steady = |s: &Sample| angle_between(s.placed.axis, s.wanted) <= 1e-9;
        let allowed = self.avoid + self.deviation + 1e-9;
        let base = if (steady(a) && steady(b)) || angle_between(partway, wanted) > allowed {
            wanted
        } else {
            partway
        };
        let found = self
            .placer
            .avoid(&contact, base, self.avoid, None, cancel)?;
        Ok(found.and_then(|placed| {
            if angle_between(placed.axis, wanted) > allowed {
                return Err(Blocked::Assembly);
            }
            Ok(Sample {
                contact,
                given: a.given,
                wanted,
                placed,
                link: b.link,
            })
        }))
    }
    /// The samples needed after `a` to reach `b` with every move within its
    /// share of the path error. Err: how far it got, from either side, and
    /// what stopped it.
    fn fill(
        &self,
        a: Sample,
        b: Sample,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Vec<Sample>, Gap>, String> {
        const DEPTH: usize = 32;
        let mut out = vec![];
        let mut at = a;
        // Targets still to reach, the nearest last.
        let mut ahead = vec![(b, 0)];
        while let Some((next, depth)) = ahead.pop() {
            let middle = match self.between(&at, &next, 0.5, cancel)? {
                Ok(m) => m,
                Err(why) => {
                    return Ok(Err(self.edges(out, at, next, why, cancel)?));
                }
            };
            let turn = angle_between(at.placed.axis, next.placed.axis);
            if turn <= TURN && self.follows(&at, &next, &middle, BETWEEN) {
                out.push(next);
                at = next;
            } else if depth >= DEPTH {
                let why = Blocked::Unproven(
                    "the contact jumps here, so no straight move follows it".into(),
                );
                return Ok(Err(self.edges(out, at, next, why, cancel)?));
            } else {
                ahead.extend([(next, depth + 1), (middle, depth + 1)]);
            }
        }
        Ok(Ok(out))
    }
    /// Where the tool stops being able to follow between `a` and `b`: the
    /// last place it can stand, from each side.
    fn edges(
        &self,
        reached: Vec<Sample>,
        a: Sample,
        b: Sample,
        why: Blocked,
        cancel: &impl CancelSignal,
    ) -> Result<Gap, String> {
        let creep = |from: &Sample, to: &Sample| -> Result<Option<Sample>, String> {
            let (mut low, mut high, mut best) = (0., 1., None);
            for _ in 0..8 {
                let middle = (low + high) / 2.;
                match self.between(from, to, middle, cancel)? {
                    Ok(s) if angle_between(s.contact.normal, from.contact.normal) < TURN => {
                        (low, best) = (middle, Some(s));
                    }
                    _ => high = middle,
                }
            }
            Ok(best)
        };
        let (last, first) = (creep(&a, &b)?, creep(&b, &a)?);
        let ends = [last.unwrap_or(a), first.unwrap_or(b)].map(|s| s.contact.point);
        Ok(Gap {
            reached,
            last,
            first,
            left: Left {
                point: ends[0],
                length: distance(ends[0], ends[1]),
                why,
            },
        })
    }

    /// A stretch between two contacts that the tool stands on is not gone
    /// over. Where the two are one place all of the pass is cut all the same,
    /// in two cuts.
    fn leave(&self, left: Left, out: &mut Pass) {
        if left.length > EDGE * self.placer.path_error_mm {
            out.left.push(left);
        }
    }
    /// The moves of a run, appended to `out.cuts`; broken where a move
    /// cannot be proven.
    fn moves(
        &self,
        run: Vec<Sample>,
        out: &mut Pass,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let mut dense = vec![run[0]];
        for w in run.windows(2) {
            match self.fill(w[0], w[1], cancel)? {
                Ok(more) => dense.extend(more),
                Err(gap) => {
                    dense.extend(gap.reached);
                    if let Some(last) = gap.last
                        && let Ok(more) = self.fill(dense[dense.len() - 1], last, cancel)?
                    {
                        dense.extend(more);
                    }
                    self.thin(std::mem::take(&mut dense), out, cancel)?;
                    self.leave(gap.left, out);
                    dense.push(w[1]);
                    if let Some(first) = gap.first
                        && let Ok(more) = self.fill(first, w[1], cancel)?
                    {
                        dense = vec![first];
                        dense.extend(more);
                    }
                }
            }
        }
        self.thin(dense, out, cancel)
    }
    /// The fewest of a run's samples, halving, whose moves stay within the
    /// path error at every sample between them and are proven clear.
    fn thin(
        &self,
        run: Vec<Sample>,
        out: &mut Pass,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if run.len() < 2 {
            return Ok(());
        }
        let mut cut = vec![run[0]];
        let mut spans = vec![(0, run.len() - 1)];
        while let Some((i, j)) = spans.pop() {
            let (a, b) = (&run[i], &run[j]);
            let holds = angle_between(a.placed.axis, b.placed.axis) <= TURN
                && run[i + 1..j]
                    .iter()
                    .all(|m| m.link == b.link && self.follows(a, b, m, THINNING))
                && self.placer.between_clear(a.stand(), b.stand(), cancel)?;
            if holds {
                cut.push(*b);
            } else if j - i > 1 {
                let middle = (i + j) / 2;
                spans.extend([(middle, j), (i, middle)]);
            } else {
                match self.prove(*a, *b, 0, cancel)? {
                    Ok(more) => cut.extend(more),
                    Err(why) => {
                        let left = Left {
                            point: a.contact.point,
                            length: distance(a.contact.point, b.contact.point),
                            why,
                        };
                        self.leave(left, out);
                        if cut.len() > 1 {
                            out.cuts.push(std::mem::take(&mut cut));
                        }
                        cut = vec![*b];
                    }
                }
            }
        }
        if cut.len() > 1 {
            out.cuts.push(cut);
        }
        Ok(())
    }
    /// The moves from one sample to its neighbour, halved until each is
    /// proven clear of the part.
    fn prove(
        &self,
        a: Sample,
        b: Sample,
        depth: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Vec<Sample>, Blocked>, String> {
        let Err(why) = self.placer.between(a.stand(), b.stand(), cancel)? else {
            return Ok(Ok(vec![b]));
        };
        if depth >= 8 {
            return Ok(Err(why));
        }
        let middle = match self.between(&a, &b, 0.5, cancel)? {
            Ok(m) => m,
            Err(why) => return Ok(Err(why)),
        };
        let mut first = match self.prove(a, middle, depth + 1, cancel)? {
            Ok(first) => first,
            Err(why) => return Ok(Err(why)),
        };
        Ok(self.prove(middle, b, depth + 1, cancel)?.map(|second| {
            first.extend(second);
            first
        }))
    }
    /// Cuts of one pass that end and begin within a move of each other, as
    /// either side of an inside corner the cutter does not fit, joined by
    /// that move where it is proven.
    fn bridge(
        &self,
        cuts: &mut Vec<Vec<Sample>>,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        if self.placer.groove.is_some() {
            // A groove is cut along its curve and nowhere across.
            return Ok(());
        }
        let mut joined: Vec<Vec<Sample>> = vec![];
        for mut cut in cuts.drain(..) {
            if let Some(before) = joined.last_mut() {
                let (a, b) = (before[before.len() - 1], cut[0]);
                let near = distance(a.placed.tip, b.placed.tip) <= 2. * self.sample
                    && angle_between(a.placed.axis, b.placed.axis) <= TURN;
                if near && self.placer.clear(a.pose(), b.pose(), cancel)? {
                    cut[0].link = true;
                    before.extend(cut);
                    continue;
                }
            }
            joined.push(cut);
        }
        *cuts = joined;
        Ok(())
    }

    // --- 5: in, out and between -------------------------------------------

    /// How far off the box holding stock and part the plane through the tip
    /// has to be along `axis` for the tool to be clear of all of it.
    fn outside(&self, axis: Vec3) -> f64 {
        (0..3)
            .map(|k| (axis[k] * self.low[k]).max(axis[k] * self.high[k]))
            .sum::<f64>()
            + self.margin
    }
    /// The tip backed off along the axis until the tool is outside.
    fn out_of_the_way(&self, (tip, axis): Pose) -> Pose {
        if axis == UP {
            // Straight up, to the very height the operation declares.
            return ([tip[0], tip[1], tip[2].max(self.level)], axis);
        }
        let short = self.outside(axis) - dot(tip, axis);
        (along(tip, axis, short.max(0.)), axis)
    }
    /// The heights over a pose where a rapid may take over from the feed.
    fn steps_out(&self, pose: Pose) -> Vec<f64> {
        let far = distance(pose.0, self.out_of_the_way(pose).0);
        let mut steps = vec![];
        let mut h = self.retract;
        while h < far {
            steps.push(h);
            h *= 4.;
        }
        steps
    }
    /// Whether the tool can come to a contact straight along its axis from
    /// outside, and leave the same way, without touching the part.
    fn way(&self, to: &Sample, cancel: &impl CancelSignal) -> Result<bool, String> {
        let (contact, pose) = to.stand();
        let mut at = pose;
        let mut ends: Vec<Pose> = self
            .steps_out(pose)
            .into_iter()
            .map(|h| (along(pose.0, pose.1, h), pose.1))
            .collect();
        ends.push(self.out_of_the_way(pose));
        for next in ends {
            if next.0 != at.0
                && !self
                    .placer
                    .between_clear((contact, at), (contact, next), cancel)?
            {
                return Ok(false);
            }
            at = next;
        }
        Ok(true)
    }
    /// A rapid is clear of the part and of everything the stock may hold.
    fn rapid(
        &self,
        a: Pose,
        b: Pose,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        Ok(stock_view::clear(stock, &self.tool, a, b, cancel)?
            && self.placer.clear(a, b, cancel)?)
    }
    /// The axes to pass through, outside, from one to another: straight
    /// over, or by the setup's own +Z where the machine cannot reach
    /// something on that way.
    fn swing(&self, from: Vec3, to: Vec3) -> Result<Vec<Vec3>, String> {
        // One joint that tilts the tool has one way round, or the other.
        if let Some(about) = self.placer.machine.as_ref().and_then(only_tilt) {
            let turn = turned_about(about, from, to);
            for angle in [turn, turn - TAU.copysign(turn)] {
                let n = (angle.abs() / SWING).ceil().max(1.) as usize;
                let on = |k: usize| rotate(about, angle * k as f64 / n as f64, from);
                let axes: Vec<Vec3> = (1..n).map(on).chain([to]).collect();
                let mut reached = true;
                for axis in &axes {
                    reached &= self.placer.reaches(*axis)?;
                }
                if reached {
                    return Ok(axes);
                }
            }
        }
        let ways = [
            vec![from, to],
            vec![from, UP, to],
            vec![from, square_to(from), to],
        ];
        for way in &ways {
            let mut axes = vec![];
            let mut fits = true;
            for w in way.windows(2) {
                let angle = angle_between(w[0], w[1]);
                // Opposite axes have no shortest way.
                if angle > 3.1 {
                    fits = false;
                    break;
                }
                let n = (angle / SWING).ceil() as usize;
                for k in 1..=n {
                    axes.push(if k == n {
                        w[1]
                    } else {
                        turned(w[0], w[1], k as f64 / n as f64)
                    });
                }
            }
            if !fits {
                continue;
            }
            let mut reached = true;
            for axis in &axes {
                reached &= self.placer.reaches(*axis)?;
            }
            if reached {
                return Ok(axes);
            }
        }
        Err(format!(
            "the machine cannot turn the tool from ({:.3}, {:.3}, {:.3}) to ({:.3}, {:.3}, {:.3}) without passing an axis outside its travel; finish these passes in separate setups",
            from[0], from[1], from[2], to[0], to[1], to[2]
        ))
    }
    /// Poses outside the box from one such pose to another. With the box in
    /// a ball of radius `r` round `C`, tips `C + D a` with
    /// `D (1 - w^2 / 8) >= r` stay outside for a turn of `w` between two of
    /// them: on the way `(T(s) - C) . a(s)` is
    /// `D ((1-s) cos(s w) + s cos((1-s) w)) >= D (1 - w^2 / 8)`.
    ///
    /// `by`: through these axes, the last of them `to`'s, instead of the
    /// shortest way.
    fn around(&self, from: Pose, to: Pose, by: Option<&[Vec3]>) -> Result<Vec<Pose>, String> {
        if from.1 == to.1 && by.is_none() {
            return Ok(vec![to]);
        }
        let centre = lerp(self.low, self.high, 0.5);
        let radius = distance(self.low, self.high) / 2. + self.margin;
        let ring = radius / (1. - SWING * SWING / 8.);
        let at = |axis: Vec3| (along(centre, axis, ring), axis);
        let mut out = vec![at(from.1)];
        match by {
            Some(axes) => out.extend(axes.iter().map(|axis| at(*axis))),
            None => out.extend(self.swing(from.1, to.1)?.into_iter().map(at)),
        }
        out.push(to);
        Ok(out)
    }
}

/// Where a pass could not be filled between two contacts.
struct Gap {
    reached: Vec<Sample>,
    last: Option<Sample>,
    first: Option<Sample>,
    left: Left,
}

/// A move on its way out of the plan.
struct Draft {
    kind: MoveKind,
    to: Pose,
    feed: Option<f64>,
    contacts: Option<[Contact; 2]>,
}

pub struct MultiaxisPlan {
    op: MultiaxisFinishOperation,
    planner: Planner,
    /// Where the machine's rotary joints may stand at the end of the queue.
    stand: Option<Stand>,
    /// Where they stood at the start.
    start_rad: [f64; 2],
    initial: Vec3,
    next_id: u64,
    at: Pose,
    /// The tool stands on the part, at the end of a cut.
    down: bool,
    cuts: VecDeque<Vec<Sample>>,
    queue: VecDeque<Draft>,
    contacts: Vec<CutContact>,
    report: MultiaxisReport,
    home: bool,
    drained: bool,
}

impl MultiaxisPlan {
    /// Plans against the stock the operation starts from: needed for rest
    /// finishing.
    pub fn prepare_with_stock(
        op: MultiaxisFinishOperation,
        assembly: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::plan(
            op,
            "multiaxis_finish",
            None,
            assembly,
            stock.spec(),
            Some(stock),
            initial,
            first_id,
            cancel,
        )
    }
    pub fn prepare(
        op: MultiaxisFinishOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::plan(
            op,
            "multiaxis_finish",
            None,
            assembly,
            spec,
            None,
            initial,
            first_id,
            cancel,
        )
    }

    /// `groove`: the pattern's curves are cut into the surface as grooves,
    /// instead of the surface being finished along them.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan(
        op: MultiaxisFinishOperation,
        strategy: &'static str,
        groove: Option<GrooveSpec>,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        spec.grid()?;
        let tool = assembly.prepare()?;
        let cutter = tool.cutter().definition().clone();
        validate(
            &op,
            strategy,
            groove.is_some(),
            assembly,
            spec,
            stock,
            initial,
            first_id,
        )?;
        let surface = DriveSurface::new(&op.surface, cancel)?;
        let mut whole = op.surface.clone();
        if let Some(part) = &op.part {
            part.validate_input(-1e6, 1e-6)?;
            whole.triangles = std::sync::Arc::new(
                op.surface
                    .triangles
                    .iter()
                    .chain(part.triangles.iter())
                    .copied()
                    .collect(),
            );
            whole.surface_error_mm = whole.surface_error_mm.max(part.surface_error_mm);
        }
        let (mut low, mut high) = (spec.min_mm, spec.max_mm);
        for p in whole.triangles.iter().flatten() {
            for k in 0..3 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
        }
        if op.clearance_z_mm <= high[2] {
            return Err(format!(
                "invalid {strategy} parameters: clearance_z_mm {} must be above the part's top {}",
                op.clearance_z_mm, high[2]
            ));
        }
        let groove = groove
            .map(|spec| {
                Groove::new(
                    spec,
                    op.axis.clone(),
                    &tool,
                    &op.surface,
                    op.part.as_ref(),
                    op.path_error_mm,
                    whole.surface_error_mm,
                    op.clearance_mm,
                    cancel,
                )
                .map_err(|e| format!("invalid {strategy} parameters: {e}"))
            })
            .transpose()?;
        let machine = op.machine.as_ref().map(|m| m.prepare()).transpose()?;
        let endless = machine.as_ref().map(TurningRoom::endless).transpose()?;
        let bodies = match &op.machine {
            Some(m) => MachineBodies::new(m, tool.definition(), op.clearance_mm, cancel)
                .map_err(|e| format!("invalid {strategy} parameters: {e}"))?,
            None => None,
        };
        let (room, stand, start_rad) = match op.machine.as_ref().map(|m| m.room()).transpose()? {
            Some(Some((room, stand, start))) => (Some(room), Some(stand), start),
            _ => (None, None, [0.; 2]),
        };
        let limits = machine.as_ref().map_or_else(Vec::new, |m| {
            m.declared()
                .joints
                .iter()
                .map(|j| JointLimit {
                    rate_rad_s: j.max_rate_rad_s,
                    acceleration_rad_s2: j.max_acceleration_rad_s2,
                })
                .collect()
        });
        let radius = cutter.diameter_mm / 2.;
        let sample = op
            .stepover_mm
            .unwrap_or(f64::INFINITY)
            .min(radius / 4.)
            .max(8. * op.path_error_mm);
        let planner = Planner {
            endless,
            room,
            tool: stock_view::cylinders(&tool),
            placer: Placer {
                tool,
                part: ObliqueSurface::new(&whole, cancel)?,
                machine,
                allowance_mm: op.stock_to_leave_mm,
                path_error_mm: op.path_error_mm,
                surface_error_mm: whole.surface_error_mm,
                clearance_mm: op.clearance_mm,
                groove,
                bodies,
            },
            surface,
            field: op.axis.clone(),
            avoid: op.avoid_tilt_deg.to_radians(),
            deviation: op.max_deviation_deg.to_radians(),
            turn: op.max_turn_deg_mm.map(f64::to_radians),
            feed: op.feed_mm_min,
            sample,
            retract: op.retract_mm,
            limits,
            centre_cutting: cutter.center_cutting,
            low,
            high,
            margin: op.clearance_mm.max(op.clearance_z_mm - high[2]),
            level: op.clearance_z_mm.max(high[2] + op.clearance_mm),
        };
        let mut report = MultiaxisReport {
            strategy,
            pattern: op.pattern.name(),
            geometric_residual_status: ResidualStatus::Pending,
            triangles: planner.surface.facet_count(),
            passes: 0,
            cuts: 0,
            linked: 0,
            contacts: 0,
            cut_moves: 0,
            stepover_mm: None,
            scallop_height_mm: op.scallop_height_mm,
            max_inclination_deg: 0.,
            tilted_contacts: 0,
            max_tilt_deg: 0.,
            smoothed_contacts: 0,
            max_deviation_deg: 0.,
            steps_left_to_the_feed: 0,
            rewinds: 0,
            normal_spread_deg: planner.surface.normal_spread().to_degrees(),
            max_lift_mm: 0.,
            unreached: 0,
            unreached_mm: 0.,
            first_unreached: None,
            finished_already_mm: 0.,
            path_error_mm: op.path_error_mm,
            stock_to_leave_mm: op.stock_to_leave_mm,
            surface_error_mm: whole.surface_error_mm,
            groove: None,
            clearance_proof: if planner.placer.groove.is_some() {
                "every cutting, plunge and retract move proven to go through the groove's own opening in the surface and to keep the whole tool off the rest of the part; links proven against the part and the stock's height view, or made outside the box that holds both"
            } else {
                "every cutting, plunge and retract move proven against the part for the whole tool; links proven against the part and the stock's height view, or made outside the box that holds both"
            },
        };
        let found = Self::lay_out(&op, &planner, &mut report, radius, cancel)?;
        report.passes = found.len();
        let mut runs: Vec<(Vec<Contact>, bool)> = vec![];
        for stroke in &found {
            let all = contacts(&planner.surface, stroke, sample, BETWEEN * op.path_error_mm);
            for run in Self::to_cut(&op, stock, all, &mut report) {
                runs.push((run, stroke.normals.is_some()));
            }
        }
        // Passes are independent: planned side by side, kept in order.
        let workers = std::thread::available_parallelism().map_or(1, usize::from);
        let passes = crate::roughing::parallel::ordered(
            runs.len(),
            workers,
            cancel,
            |i, signal| {
                let (run, given) = &runs[i];
                planner.pass(run, *given, &|| signal.is_cancelled())
            },
            |_| Ok(()),
        )?;
        let mut cuts: Vec<Vec<Sample>> = vec![];
        let mut left: Vec<Left> = vec![];
        for pass in passes {
            report.contacts += pass.contacts;
            report.tilted_contacts += pass.tilted;
            report.max_tilt_deg = report.max_tilt_deg.max(pass.tilt.to_degrees());
            report.smoothed_contacts += pass.smoothed;
            report.max_deviation_deg = report.max_deviation_deg.max(pass.drift.to_degrees());
            report.steps_left_to_the_feed += pass.over;
            report.rewinds += pass.rewinds;
            if let Some(found) = pass.groove {
                report.groove.get_or_insert(found).join(&found);
            }
            left.extend(pass.left);
            cuts.extend(pass.cuts);
        }
        if let (Some(first), Unreachable::Refuse) = (left.first(), op.unreachable) {
            let p = first.point;
            return Err(format!(
                "{strategy} {}: the surface at ({:.3}, {:.3}, {:.3}) cannot be cut with the tool axis given: {}. {} such places, {:.2} mm of pass; to finish the rest and leave them, set unreachable to leave",
                op.id,
                p[0],
                p[1],
                p[2],
                first.why,
                left.len(),
                left.iter().map(|l| l.length).sum::<f64>()
            ));
        }
        report.unreached = left.len();
        report.unreached_mm = left.iter().map(|l| l.length).sum();
        report.first_unreached = left.first().map(|l| Unreached {
            point_mm: l.point,
            reason: l.why.to_string(),
        });
        if let Some(most) = op.link_within_mm {
            cuts = Self::link(&planner, cuts, most, &mut report, cancel)?;
        }
        for s in cuts.iter().flatten() {
            let axis = s.placed.axis;
            let lean = angle_between(axis, s.contact.normal).to_degrees();
            report.max_inclination_deg = report.max_inclination_deg.max(lean);
            report.max_lift_mm = report.max_lift_mm.max(s.placed.lift_mm);
        }
        if cuts.is_empty() && report.finished_already_mm == 0. {
            return Err(format!(
                "{strategy} {}: nothing of the surface can be cut: {}",
                op.id,
                report
                    .first_unreached
                    .as_ref()
                    .map_or("the pattern has no pass on it", |u| u.reason.as_str())
            ));
        }
        report.cuts = cuts.len();
        Ok(Self {
            op,
            planner,
            stand,
            start_rad,
            initial,
            next_id: first_id,
            at: (initial, UP),
            down: false,
            cuts: cuts.into(),
            queue: VecDeque::new(),
            contacts: vec![],
            report,
            home: false,
            drained: false,
        })
    }

    /// The pattern's passes, in cutting order.
    fn lay_out(
        op: &MultiaxisFinishOperation,
        planner: &Planner,
        report: &mut MultiaxisReport,
        radius: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Stroke>, String> {
        let surface = &planner.surface;
        let most = op.max_stepover_mm.unwrap_or(radius);
        let used = std::cell::Cell::new([f64::INFINITY, 0f64]);
        let step = |facet: usize, feed: Option<Vec3>| -> Result<f64, String> {
            let wanted = match (op.stepover_mm, op.scallop_height_mm) {
                (Some(fixed), _) => fixed,
                (None, Some(height)) => {
                    let foot = surface.middle(facet);
                    let normal = surface.normal(&foot);
                    let ways: Vec<Vec3> = match feed {
                        Some(f) => vec![f],
                        None => {
                            let x = square_to(normal);
                            let y = super::cross(normal, x);
                            (0..8)
                                .map(|k| {
                                    let (s, c) =
                                        metallic::sincos(k as f64 * std::f64::consts::FRAC_PI_4);
                                    std::array::from_fn(|i| c * x[i] + s * y[i])
                                })
                                .collect()
                        }
                    };
                    let mut least = most;
                    for way in ways {
                        let Some(contact) = Contact::new(foot.point, normal, way) else {
                            continue;
                        };
                        let Ok(axis) = op.axis.axis(&contact) else {
                            continue;
                        };
                        if planner.placer.touch(&contact, axis).is_none() {
                            continue;
                        }
                        let fit = surface.fit(facet, &contact, axis, planner.placer.tool.cutter());
                        // Where the cutter digs in beside the contact
                        // nothing is cut at this axis, and it sets no
                        // stepover.
                        if fit.least >= 0. {
                            least = least.min(stepover_for(fit.across, height, most));
                        }
                    }
                    least
                }
                (None, None) => most,
            };
            let [low, high] = used.get();
            used.set([low.min(wanted), high.max(wanted)]);
            Ok(wanted)
        };
        let found = strokes(
            surface,
            &op.surface,
            &op.pattern,
            &step,
            planner.sample,
            op.path_error_mm,
            cancel,
        )?;
        let [low, high] = used.get();
        if op.pattern.steps_over() {
            // Every pattern but the rows is evenly spaced, at the least.
            let rows = matches!(op.pattern, ContactPattern::Parallel { .. });
            report.stepover_mm = Some([low, if rows { high } else { low }]);
        }
        let reach = if low.is_finite() {
            low / 4.
        } else {
            planner.sample
        };
        let either_way = op.pattern.steps_over() && !op.one_way;
        Ok(order(surface, found, either_way, op.reverse, reach))
    }

    /// The stretches of a pass where the stock may still stand more than the
    /// threshold over the finished surface; all of it without one.
    ///
    /// The stock is read as its height view: its possible material up to
    /// each whole cell's upper bound. On a slope the bound of a cell the
    /// finished surface crosses stands above that surface by up to the
    /// cell's own rise, so the place read is that much further out along the
    /// normal: rest within the stock's resolution is not seen, and finished
    /// surface is never taken for rest.
    fn to_cut(
        op: &MultiaxisFinishOperation,
        stock: Option<&Stock>,
        contacts: Vec<Contact>,
        report: &mut MultiaxisReport,
    ) -> Vec<Vec<Contact>> {
        let (Some(threshold), Some(stock)) = (op.rest_threshold_mm, stock) else {
            return vec![contacts];
        };
        let [dx, dy] = stock.cell_widths_mm();
        let cell = metallic::hypot(dx, dy);
        let stands = |c: &Contact| {
            let level = metallic::hypot(c.normal[0], c.normal[1]);
            let over = op.stock_to_leave_mm + threshold + cell * level;
            let q = along(c.point, c.normal, over);
            stock_view::top_at(stock, q).is_some_and(|top| top > q[2])
        };
        let mut cut: Vec<bool> = contacts.iter().map(stands).collect();
        // One contact more either side: the rest ends between two.
        let found = cut.clone();
        for (i, _) in found.iter().enumerate().filter(|(_, rest)| **rest) {
            cut[i.saturating_sub(1)] = true;
            cut[(i + 1).min(found.len() - 1)] = true;
        }
        let mut runs: Vec<Vec<Contact>> = vec![];
        let mut open = false;
        for (i, (contact, cut)) in contacts.iter().zip(&cut).enumerate() {
            if *cut {
                if !open {
                    runs.push(vec![]);
                }
                if let Some(run) = runs.last_mut() {
                    run.push(*contact);
                }
            } else if i > 0 {
                report.finished_already_mm += distance(contacts[i - 1].point, contact.point);
            }
            open = *cut;
        }
        runs.retain(|r| r.len() > 1);
        runs
    }

    /// Cuts that end and begin within `most` of each other joined along the
    /// surface, where every pose and move of the way is proven.
    fn link(
        planner: &Planner,
        cuts: Vec<Vec<Sample>>,
        most: f64,
        report: &mut MultiaxisReport,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Vec<Sample>>, String> {
        let mut out: Vec<Vec<Sample>> = vec![];
        for mut cut in cuts {
            let Some(before) = out.last_mut() else {
                out.push(cut);
                continue;
            };
            let (a, mut b) = (before[before.len() - 1], cut[0]);
            b.link = true;
            let gap = distance(a.contact.point, b.contact.point);
            let turn = angle_between(a.placed.axis, b.placed.axis);
            if gap > most || turn > 1. {
                out.push(cut);
                continue;
            }
            let mut pass = Pass::default();
            match planner.fill(a, b, cancel)? {
                Ok(way) => {
                    let mut run = vec![a];
                    run.extend(way);
                    planner.thin(run, &mut pass, cancel)?;
                }
                Err(_) => {
                    out.push(cut);
                    continue;
                }
            }
            if pass.left.is_empty() && pass.cuts.len() == 1 {
                before.extend(pass.cuts[0].iter().skip(1).copied());
                before.extend(cut.drain(1..));
                report.linked += 1;
            } else {
                out.push(cut);
            }
        }
        Ok(out)
    }

    pub fn report(&self) -> &MultiaxisReport {
        &self.report
    }
    /// The contacts of every cutting move handed out so far.
    pub fn contacts(&self) -> &[CutContact] {
        &self.contacts
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        vec![
            Event::WorkOffset {
                number: self.op.work_offset,
            },
            Event::ToolChange {
                tool: self.op.tool.clone(),
                number: self.op.tool_number,
                length_register: self.op.length_register,
                position_after_mm: self.initial,
            },
            Event::Spindle {
                rpm: self.op.spindle_rpm,
                direction: SpindleDirection::Cw,
            },
            Event::Coolant {
                mode: self.op.coolant,
            },
        ]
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
            return Err("multi-axis report cancelled".into());
        }
        if !self.drained {
            return Err("drain committed multi-axis motions first".into());
        }
        // The stock decides what was left; this plan estimates no residual.
        self.report.geometric_residual_status = ResidualStatus::Unknown;
        Ok(())
    }
    /// The run made two moves of the retract handed out last.
    pub(crate) fn retract_split(&mut self) -> Result<(), String> {
        self.next_id = self
            .next_id
            .checked_add(1)
            .ok_or("motion ID budget exhausted")?;
        Ok(())
    }

    fn push(&mut self, kind: MoveKind, to: Pose, feed: Option<f64>) {
        self.queue.push_back(Draft {
            kind,
            to,
            feed,
            contacts: None,
        });
    }
    /// Off the part along the axis, to outside: fed until a rapid is proven.
    fn leave(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<Pose, String> {
        let pose = self.at;
        let far = self.planner.out_of_the_way(pose);
        if !self.down {
            return Ok(pose);
        }
        for h in self.planner.steps_out(pose) {
            let near = (along(pose.0, pose.1, h), pose.1);
            if self.planner.rapid(near, far, stock, cancel)? {
                self.push(MoveKind::Retract, near, Some(self.op.feed_mm_min));
                self.push(MoveKind::Rapid, far, None);
                return Ok(far);
            }
        }
        self.push(MoveKind::Retract, far, Some(self.op.feed_mm_min));
        Ok(far)
    }
    /// The short way to the next cut: back off, over, and down.
    fn step_over(
        &mut self,
        to: Pose,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        if !self.down || angle_between(self.at.1, to.1) > 1. {
            return Ok(false);
        }
        for h in [self.op.retract_mm, 4. * self.op.retract_mm] {
            let up = (along(self.at.0, self.at.1, h), self.at.1);
            let over = (along(to.0, to.1, h), to.1);
            // Out of a groove and into one along the axis is what `way` proved
            // of both ends of every cut.
            let placer = &self.planner.placer;
            if self.planner.rapid(up, over, stock, cancel)?
                && (placer.groove.is_some()
                    || (placer.clear(self.at, up, cancel)? && placer.clear(over, to, cancel)?))
            {
                self.push(MoveKind::Retract, up, Some(self.op.feed_mm_min));
                self.push(MoveKind::Rapid, over, None);
                self.push(MoveKind::Plunge, to, Some(self.op.plunge_mm_min));
                return Ok(true);
            }
        }
        Ok(false)
    }
    /// A cutter that does not cut at its centre comes down only where its
    /// centre meets no stock.
    fn centre_meets_nothing(&self, to: Pose, from: f64, stock: &Stock) -> Result<(), String> {
        if self.planner.centre_cutting {
            return Ok(());
        }
        let [dx, dy] = stock.cell_widths_mm();
        let n = (from / (dx.min(dy) / 2.)).ceil() as usize;
        for k in 0..=n {
            let p = along(to.0, to.1, from * k as f64 / n.max(1) as f64);
            if stock_view::top_at(stock, p).is_some_and(|top| top > p[2]) {
                return Err(format!(
                    "{} {}: the tool comes down at ({:.3}, {:.3}, {:.3}) with its centre in stock that may remain there, and its cutter is not center cutting; lead the tool, clear that stock first, or use a center-cutting cutter",
                    self.report.strategy, self.op.id, p[0], p[1], p[2]
                ));
            }
        }
        Ok(())
    }
    /// How to turn from an axis, where the joints stand so, to a cut's first, so that the
    /// machine's rotary joints have the travel for the cut: the shortest way
    /// where they do, else the first that does, else the one that follows
    /// the cut farthest. `home`: it is the way back to the start.
    fn route(
        &self,
        from: Vec3,
        stand: Option<&Stand>,
        cut: &[Vec3],
        home: bool,
    ) -> Result<Option<Route>, String> {
        let (Some(room), Some(stand)) = (&self.planner.room, stand) else {
            return Ok(None);
        };
        let swing = |from, to| self.planner.swing(from, to).ok();
        room.route(from, stand, cut, home.then_some(self.start_rad), swing)
    }
    /// A cut parted where the joints have to turn back: as far as the route
    /// goes or a little less, where the tool can leave, come again, and go
    /// on. None where there is no such place.
    fn part(
        &self,
        cut: &[Sample],
        route: &Route,
        cancel: &impl CancelSignal,
    ) -> Result<Option<[Vec<Sample>; 2]>, String> {
        let n = route.follows;
        let Some(room) = &self.planner.room else {
            return Ok(None);
        };
        let stand = &route.stand;
        let axis_of = |k: usize| cut[k].placed.axis;
        // Farther back than this the cut would be made twice for long.
        const BACK: usize = 32;
        for last in (1..n).rev().take(BACK) {
            // Where the joints, turned back, pass the place they ran out at.
            let past: Vec<Vec3> = (last..=n).map(axis_of).collect();
            let on = self.route(axis_of(last), Some(stand), &past, false)?;
            if on.is_some_and(|on| on.follows == past.len())
                && self.planner.way(&cut[last], cancel)?
            {
                let mut rest = cut[last..].to_vec();
                rest[0].link = false;
                return Ok(Some([cut[..=last].to_vec(), rest]));
            }
        }
        // A joint of one turn is at both its ends in one place only.
        let (a, b) = (cut[n - 1], cut[n]);
        let place = |s: f64| self.planner.between(&a, &b, s, cancel);
        let axis = |s: f64| Ok(place(s)?.ok().map(|m| m.placed.axis));
        let swing = |from, to| self.planner.swing(from, to).ok();
        let Some([end, start]) = room.parting(stand, axis, swing)? else {
            return Ok(None);
        };
        let (Ok(end), Ok(mut start)) = (place(end)?, place(start)?) else {
            return Ok(None);
        };
        start.link = false;
        if !(self.planner.way(&end, cancel)? && self.planner.way(&start, cancel)?) {
            return Ok(None);
        }
        // Where they run out at the last pose itself the cut ends with that.
        let at_it = distance(a.placed.tip, end.placed.tip)
            + angle_between(a.placed.axis, end.placed.axis)
            < 1e-9;
        if at_it && n == 1 {
            // Nothing would be cut before the joints turn back again.
            return Ok(None);
        }
        let up = if at_it {
            Ok(vec![])
        } else {
            self.planner.prove(a, end, 0, cancel)?
        };
        let (Ok(up), Ok(on)) = (up, self.planner.prove(start, b, 0, cancel)?) else {
            return Ok(None);
        };
        let first = [&cut[..n], &up[..]].concat();
        let rest = [&[start][..], &on[..], &cut[n + 1..]].concat();
        Ok(Some([first, rest]))
    }
    fn approach(
        &mut self,
        mut cut: Vec<Sample>,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let to = cut[0].pose();
        let axes = |cut: &[Sample]| cut.iter().map(|s| s.placed.axis).collect::<Vec<Vec3>>();
        let mut route = self.route(self.at.1, self.stand.as_ref(), &axes(&cut), false)?;
        if let Some(short) = route.take_if(|r| r.follows < cut.len())
            && let Some([first, rest]) = self.part(&cut, &short, cancel)?
        {
            cut = first;
            self.cuts.push_front(rest);
            self.report.cuts += 1;
            self.report.rewinds += 1;
            route = self.route(self.at.1, self.stand.as_ref(), &axes(&cut), false)?;
        }
        // Where there is no way the post names the place, and what follows is
        // planned as on a machine that has the room.
        let by = route.as_mut().and_then(|r| r.by.take());
        self.stand = route.map(|r| r.stand);
        if by.is_some() || !self.step_over(to, stock, cancel)? {
            let from = self.leave(stock, cancel)?;
            let far = self.planner.out_of_the_way(to);
            for pose in self.planner.around(from, far, by.as_deref())? {
                self.push(MoveKind::Rapid, pose, None);
            }
            for h in self.planner.steps_out(to) {
                let near = (along(to.0, to.1, h), to.1);
                if self.planner.rapid(far, near, stock, cancel)? {
                    self.push(MoveKind::Rapid, near, None);
                    break;
                }
            }
            self.push(MoveKind::Plunge, to, Some(self.op.plunge_mm_min));
        }
        // The plunge starts where the move before it ends.
        let n = self.queue.len();
        let start = if n > 1 {
            self.queue[n - 2].to.0
        } else {
            self.at.0
        };
        self.centre_meets_nothing(to, distance(start, to.0), stock)?;
        for w in cut.windows(2) {
            let feed = cut_feed(
                self.op.feed_mm_min,
                distance(w[0].placed.tip, w[1].placed.tip),
                distance(w[0].contact.point, w[1].contact.point),
            );
            self.queue.push_back(Draft {
                kind: if w[1].link {
                    MoveKind::Link
                } else {
                    MoveKind::Cut
                },
                to: w[1].pose(),
                feed: Some(feed),
                contacts: Some([w[0].contact, w[1].contact]),
            });
        }
        Ok(())
    }
    /// Out, and back to the setup's own axis at the clearance height.
    fn go_home(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<(), String> {
        let from = self.leave(stock, cancel)?;
        let mut at = from.0;
        if from.1 != UP {
            // `around` ends its turn over the middle of the box, upright.
            let by = self
                .route(from.1, self.stand.as_ref(), &[UP], true)?
                .and_then(|r| r.by);
            let mut way = self.planner.around(from, (from.0, UP), by.as_deref())?;
            way.pop();
            for pose in &way {
                self.push(MoveKind::Rapid, *pose, None);
            }
            if let Some(last) = way.last() {
                at = last.0;
            }
        }
        if at[2] < self.op.clearance_z_mm {
            self.push(
                MoveKind::Rapid,
                ([at[0], at[1], self.op.clearance_z_mm], UP),
                None,
            );
        }
        Ok(())
    }

    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        loop {
            if cancel.is_cancelled() {
                return Err("multi-axis planning cancelled".into());
            }
            let Some(draft) = self.queue.pop_front() else {
                if let Some(cut) = self.cuts.pop_front() {
                    self.approach(cut, stock, cancel)?;
                } else if !self.home {
                    self.home = true;
                    self.go_home(stock, cancel)?;
                } else {
                    self.drained = true;
                    return Ok(None);
                }
                continue;
            };
            self.down = matches!(
                draft.kind,
                MoveKind::Cut | MoveKind::Link | MoveKind::Plunge
            );
            let (from, to) = (self.at, draft.to);
            // Numeric safety: a move of no length and no turn says nothing.
            if distance(from.0, to.0) < 1e-9 && angle_between(from.1, to.1) < 1e-9 {
                continue;
            }
            let motion = Motion {
                id: self.next_id,
                operation: self.op.id.clone(),
                tool: self.op.tool.clone(),
                kind: draft.kind,
                curve: Curve::Line {
                    start: from.0,
                    end: to.0,
                },
                feed_mm_min: draft.feed,
                axis: law(from.1, to.1)?,
            };
            if let Some([from, to]) = draft.contacts {
                self.contacts.push(CutContact {
                    motion: motion.id,
                    from,
                    to,
                });
                self.report.cut_moves += 1;
            }
            self.at = to;
            self.next_id = self
                .next_id
                .checked_add(1)
                .ok_or("motion ID budget exhausted")?;
            return Ok(Some(motion));
        }
    }
}

/// The tip's feed on a cut: the programmed one, or less where the contact
/// point would run faster over the part than that (the axis swinging about
/// a tip that hardly moves). A tip that stands still has no speed to give:
/// the lowering holds the tool's own swing to the programmed feed then.
fn cut_feed(feed: f64, tip: f64, contact: f64) -> f64 {
    let share = tip / contact.max(1e-300);
    if share >= 0.999 || tip < MIN_LINE_MM {
        return feed;
    }
    // Down to a tenth of a mm/min, so rounding makes no feed of its own; a
    // share too small for that is taken as it is.
    let slower = (feed * share * 10.).floor() / 10.;
    if slower > 0. { slower } else { feed * share }
}

#[allow(clippy::too_many_arguments)]
fn validate(
    op: &MultiaxisFinishOperation,
    strategy: &'static str,
    groove: bool,
    assembly: &ToolAssembly,
    spec: &StockSpec,
    stock: Option<&Stock>,
    initial: Vec3,
    first_id: u64,
) -> Result<(), String> {
    let cutter = &assembly.cutter;
    let values = [
        op.stock_to_leave_mm,
        op.path_error_mm,
        op.clearance_mm,
        op.retract_mm,
        op.clearance_z_mm,
        op.feed_mm_min,
        op.plunge_mm_min,
        op.tolerance_mm,
        op.spindle_rpm,
    ];
    let given = |v: Option<f64>| v.is_none_or(|v| v.is_finite() && v > 0. && v <= 1e6);
    let steps = usize::from(op.stepover_mm.is_some()) + usize::from(op.scallop_height_mm.is_some());
    let least_radius = cutter.diameter_mm / 2.;
    crate::heights::require(
        strategy,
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
            (
                groove
                    || !matches!(
                        cutter.shape,
                        CutterShape::Beam { .. }
                            | CutterShape::Probe
                            | CutterShape::Drill { .. }
                            | CutterShape::Chamfer { .. }
                            | CutterShape::Dovetail { .. }
                            | CutterShape::Indexable { .. }
                    ),
                format!(
                    "a surface is finished with a ball, bull-nose, flat, barrel, tapered ball or lollipop cutter: the others have no round or rim to set on it{}",
                    if matches!(cutter.shape, CutterShape::Chamfer { .. }) {
                        "; a pointed one cuts a groove along a curve in a MultiaxisContour with depth_mm"
                    } else {
                        ""
                    }
                ),
            ),
            (
                values.iter().all(|v| v.is_finite() && v.abs() <= 1e6),
                "all numeric parameters must be finite".into(),
            ),
            (
                (1e-7..=0.01).contains(&op.tolerance_mm),
                format!("tolerance_mm {} must be within 1e-7..0.01", op.tolerance_mm),
            ),
            (
                (1e-4..=0.1).contains(&op.path_error_mm),
                format!("path_error_mm {} must be within 0.0001..0.1", op.path_error_mm),
            ),
            (
                op.stock_to_leave_mm >= 0.,
                format!("stock_to_leave_mm {} must be 0 or more", op.stock_to_leave_mm),
            ),
            (
                op.clearance_mm > 0. && op.retract_mm > 0.,
                "clearance_mm and retract_mm must be positive".into(),
            ),
            (
                if op.pattern.steps_over() { steps == 1 } else { steps == 0 },
                if op.pattern.steps_over() {
                    "give either stepover_mm or scallop_height_mm".into()
                } else {
                    "given curves take no stepover_mm or scallop_height_mm".into()
                },
            ),
            (
                given(op.stepover_mm)
                    && given(op.scallop_height_mm)
                    && given(op.max_stepover_mm)
                    && given(op.max_turn_deg_mm)
                    && given(op.rest_threshold_mm)
                    && given(op.link_within_mm),
                "stepover, scallop height, turn limit, rest threshold and link distance must be positive where they are given"
                    .into(),
            ),
            (
                op.stepover_mm.is_none_or(|s| s <= cutter.diameter_mm),
                format!(
                    "stepover_mm must not be more than the cutter's diameter {}",
                    cutter.diameter_mm
                ),
            ),
            (
                op.scallop_height_mm.is_none_or(|h| h < least_radius),
                format!("scallop_height_mm must be less than the cutter's radius {least_radius}"),
            ),
            (
                (0.0..=90.).contains(&op.avoid_tilt_deg)
                    && (0.0..=45.).contains(&op.max_deviation_deg),
                "avoid_tilt_deg must be within 0..90 and max_deviation_deg within 0..45".into(),
            ),
            (
                op.rest_threshold_mm.is_none() || stock.is_some(),
                "rest finishing reads the stock left by the operations before it; plan it with that stock"
                    .into(),
            ),
            (
                op.clearance_z_mm > spec.max_mm[2],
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
                op.feed_mm_min > 0. && op.plunge_mm_min > 0. && op.spindle_rpm > 0.,
                "feed_mm_min, plunge_mm_min and spindle_rpm must be positive".into(),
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
    )?;
    op.pattern
        .validate()
        .and_then(|()| op.axis.validate())
        .map_err(|e| format!("invalid {strategy} parameters: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_contact_never_outruns_the_programmed_feed() {
        assert_eq!(cut_feed(600., 2., 1.), 600.);
        assert_eq!(cut_feed(600., 1., 1.), 600.);
        // The tip covers a quarter of what the contact does.
        assert_eq!(cut_feed(600., 0.25, 1.), 150.);
        // A thousandth of a millimetre while the contact goes one: a tenth
        // of a second for it, as at 600 mm/min, and not the time of a tip
        // feed that was rounded up.
        assert_eq!(cut_feed(600., 1e-3, 1.), 0.6);
        assert!((cut_feed(600., 1e-6, 1.) - 6e-4).abs() < 1e-15);
        // A tip that stands still: the lowering times the turn.
        assert_eq!(cut_feed(600., 0., 1.), 600.);
    }
}
