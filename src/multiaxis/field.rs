//! What the tool's axis is at each contact (`docs/multi-axis.md` 8.5), and
//! the pose it gives: the tip that puts the cutter on the contact, proven
//! against the part for the whole assembly.
//!
//! The axis is the unit vector from the tip toward the spindle.
use super::{
    bodies::MachineBodies, contact::Contact, cross, distance, dot, groove::Groove, norm, square_to,
    sub, tangent, turned, unit,
};
use crate::{
    kinematics::{PoseMove, PreparedKinematics, turn_between},
    motion::{AxisLaw, Curve, Motion, MoveKind, Vec3, WorkFrame},
    stock::CancelSignal,
    surface::oblique::{ObliqueSurface, PoseClearance},
    tool::PreparedAssembly,
};
use serde::{Deserialize, Serialize};

/// Which way a tool axis leans that runs through a point or a curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Lean {
    /// The spindle leans toward it: the tool reaches through an opening.
    Toward,
    /// The spindle leans away from it: the tip points at it, as round a
    /// boss with the point inside.
    Away,
}

/// A direction given at a place.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisGuide {
    pub at_mm: Vec3,
    /// Unit vector from the tip toward the spindle.
    pub axis: Vec3,
}

/// The axis an operation wants at each contact.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AxisField {
    /// Leaning from the surface's normal: `lead_deg` toward the feed,
    /// `tilt_deg` to the left of it (8.1).
    Surface { lead_deg: f64, tilt_deg: f64 },
    /// One direction throughout.
    Fixed { axis: Vec3 },
    /// Along the line through the contact and a point.
    Point { point_mm: Vec3, lean: Lean },
    /// Along the line through the contact and the nearest point of a curve.
    Curve { points_mm: Vec<Vec3>, lean: Lean },
    /// Between given directions: at a contact each counts by one over the
    /// square of its distance (Shepard's interpolation), so the field takes
    /// each given direction at its own place.
    Interpolated { guides: Vec<AxisGuide> },
}

/// Numeric safety: nearer than this (mm) to the point its axis runs through,
/// a contact has no direction to it.
const POLE_MM: f64 = 1e-6;

impl AxisField {
    pub(crate) fn validate(&self) -> Result<(), String> {
        let finite = |p: &Vec3| p.iter().all(|v| v.is_finite() && v.abs() <= 1e6);
        let is_unit = |a: &Vec3| finite(a) && (norm(*a) - 1.).abs() <= 1e-6;
        match self {
            Self::Surface { lead_deg, tilt_deg } => {
                if ![lead_deg, tilt_deg].iter().all(|v| v.abs() < 90.) {
                    return Err(format!(
                        "lead_deg {lead_deg} and tilt_deg {tilt_deg} must be within ±90 degrees of the surface's normal"
                    ));
                }
            }
            Self::Fixed { axis } => {
                if !is_unit(axis) {
                    return Err("a fixed tool axis must be a unit vector".into());
                }
            }
            Self::Point { point_mm, .. } => {
                if !finite(point_mm) {
                    return Err("the point the tool axis runs through must be finite".into());
                }
            }
            Self::Curve { points_mm, .. } => {
                if points_mm.len() < 2 || !points_mm.iter().all(finite) {
                    return Err(
                        "the curve the tool axis runs through needs at least two finite points"
                            .into(),
                    );
                }
            }
            Self::Interpolated { guides } => {
                if guides.is_empty() || !guides.iter().all(|g| finite(&g.at_mm) && is_unit(&g.axis))
                {
                    return Err(
                        "interpolated tool axes need at least one guide, each a finite point with a unit vector"
                            .into(),
                    );
                }
            }
        }
        Ok(())
    }
    /// The wanted axis at a contact. Err: the field has no direction there,
    /// in an operator's words.
    pub fn axis(&self, contact: &Contact) -> Result<Vec3, &'static str> {
        let p = contact.point;
        let through = |q: Vec3, lean: Lean| {
            let d = match lean {
                Lean::Toward => sub(q, p),
                Lean::Away => sub(p, q),
            };
            if norm(d) <= POLE_MM {
                return Err(
                    "the point the tool axis runs through lies on the surface here, so it gives no direction",
                );
            }
            unit(d).ok_or("the tool axis has no direction here")
        };
        match self {
            Self::Surface { lead_deg, tilt_deg } => {
                Ok(contact.lead_tilt(lead_deg.to_radians(), tilt_deg.to_radians()))
            }
            Self::Fixed { axis } => unit(*axis).ok_or("the tool axis has no direction here"),
            Self::Point { point_mm, lean } => through(*point_mm, *lean),
            Self::Curve { points_mm, lean } => through(nearest_on(points_mm, p), *lean),
            Self::Interpolated { guides } => {
                let mut sum = [0.; 3];
                for g in guides {
                    let d = distance(g.at_mm, p);
                    if d <= POLE_MM {
                        return unit(g.axis).ok_or("the tool axis has no direction here");
                    }
                    for (s, v) in sum.iter_mut().zip(g.axis) {
                        *s += v / (d * d);
                    }
                }
                // Opposite guides cancel: what is left of them is no
                // direction anyone gave.
                let weight: f64 = guides
                    .iter()
                    .map(|g| 1. / distance(g.at_mm, p).powi(2))
                    .sum();
                if norm(sum) <= 1e-3 * weight {
                    return Err(
                        "the given tool axes cancel here; give another direction between them",
                    );
                }
                unit(sum).ok_or("the tool axis has no direction here")
            }
        }
    }
}

/// The nearest point of a polyline to `p`; the first of equally near ones.
fn nearest_on(points: &[Vec3], p: Vec3) -> Vec3 {
    let mut best = (f64::INFINITY, points[0]);
    for w in points.windows(2) {
        let d = sub(w[1], w[0]);
        let l2 = dot(d, d);
        let t = if l2 > 0. {
            (dot(sub(p, w[0]), d) / l2).clamp(0., 1.)
        } else {
            0.
        };
        let q = super::along(w[0], d, t);
        let far = distance(p, q);
        if far < best.0 {
            best = (far, q);
        }
    }
    best.1
}

/// Why a contact cannot be cut with the tool along an axis.
#[derive(Clone, Debug, PartialEq)]
pub enum Blocked {
    /// The field gives no axis.
    Field(&'static str),
    /// No point of the cutter has the surface's normal at this axis.
    Cutter,
    /// The machine cannot point the tool that way.
    Machine(String),
    /// The cutting part would cut the part elsewhere, this deep square to its
    /// own side (mm).
    Gouge(f64),
    /// The neck, shank or holder comes nearer the part than the clearance,
    /// or the cutter enters it away from the contact.
    Assembly,
    /// No groove as declared comes of it there; the whole reason.
    Groove(String),
    /// A groove would come out through a side of the part and leave the edge
    /// over it standing; the whole reason.
    Edge(String),
    /// The proof did not decide; its reason.
    Unproven(String),
}
impl std::fmt::Display for Blocked {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Field(why) => write!(f, "{why}"),
            Self::Cutter => write!(
                f,
                "the cutter has no point that touches the surface at this tool axis; change the lead and tilt, or use a cutter whose profile faces that way"
            ),
            Self::Machine(why) | Self::Groove(why) | Self::Edge(why) => write!(f, "{why}"),
            Self::Gouge(depth) => write!(
                f,
                "the cutter would cut {depth:.4} mm into the part beside the contact; use a smaller cutter, or allow the tool to tilt away (avoid_tilt_deg)"
            ),
            Self::Assembly => write!(
                f,
                "the tool would touch the part away from the contact (its neck, shank or holder, or the cutter itself); allow it to tilt away (avoid_tilt_deg), or use a longer or slimmer tool"
            ),
            Self::Unproven(why) => {
                write!(f, "the pose could not be proven clear of the part: {why}")
            }
        }
    }
}

/// A tool set on a contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub tip: Vec3,
    pub axis: Vec3,
    /// How far the tip was raised along the axis from where the contact
    /// alone puts it, to keep the cutter out of the mesh (mm).
    pub lift_mm: f64,
}

/// A tool set on a contact, before its proof.
struct Seat {
    placed: Placed,
    /// The cutter is deeper in the mesh than its facets explain; `placed` is
    /// then where the contact alone puts it.
    sunk: bool,
}

/// Of the path error: how far a contact may be off its pass (`finish` lays
/// them out within a quarter of it, its `BETWEEN`).
const ASIDE: f64 = 0.25;
/// Of the path error: how deep the facets may stand in a cutter that is set on
/// a contact, whatever the mesh's error. The proof allows all of it, over the
/// moves between contacts too, and they need some.
const WITHIN: f64 = 0.9;

/// Budget of one move's proof. A move that needs more is split, never
/// passed.
const MAX_TESTS: usize = 1 << 20;

/// The search for the least tilt (`Placer::avoid`): how far apart its rings
/// are, and the directions of a ring at most.
const RING_RAD: f64 = std::f64::consts::PI / 90.;
/// How near the tilt found is to the least that clears (degrees): the two
/// steps of `FINE` that `Placer::settle` may leave, the one that `lower` does,
/// and `ALIKE`.
pub const TILT_ERROR_DEG: f64 = 0.1;
const FINE: f64 = TILT_ERROR_DEG / 4. * std::f64::consts::PI / 180.;
/// Two tilts nearer than this are alike.
const ALIKE: f64 = FINE;

/// A contact and the axis wanted there, with the directions to lean from it:
/// `way` turns from `lead` toward `side`.
struct Around<'a> {
    contact: &'a Contact,
    base: Vec3,
    lead: Vec3,
    side: Vec3,
}
impl Around<'_> {
    fn axis(&self, way: f64, angle: f64) -> Vec3 {
        let ((sw, cw), (s, c)) = (metallic::sincos(way), metallic::sincos(angle));
        unit(std::array::from_fn(|i| {
            c * self.base[i] + s * (cw * self.lead[i] + sw * self.side[i])
        }))
        .unwrap_or(self.base)
    }
}
/// The tool turned from the wanted axis, standing clear.
#[derive(Clone, Copy)]
struct Leaning {
    way: f64,
    angle: f64,
    placed: Placed,
}

/// The tool, the part and the machine a pose is judged with, all in the
/// setup's coordinates.
pub struct Placer {
    pub tool: PreparedAssembly,
    pub part: ObliqueSurface,
    pub machine: Option<PreparedKinematics>,
    /// Stock left on the surface.
    pub allowance_mm: f64,
    /// How far the cut may be from the surface, either way.
    pub path_error_mm: f64,
    /// How far the part may be from its mesh.
    pub surface_error_mm: f64,
    /// The neck, shank and holder keep this from the part.
    pub clearance_mm: f64,
    /// The groove a pointed cutter cuts under the contact; none: the cutter
    /// touches the surface there.
    pub groove: Option<Groove>,
    /// The machine's bodies, where they are declared.
    pub bodies: Option<MachineBodies>,
}

impl Placer {
    /// Whether the machine can point the tool along `axis`.
    pub fn reaches(&self, axis: Vec3) -> Result<bool, String> {
        match &self.machine {
            None => Ok(true),
            Some(m) => Ok(!m.reach_axis(axis, [0.; 2])?.is_empty()),
        }
    }
    /// The tip that puts the cutter on `contact` with the tool along `axis`
    /// (8.3), before anything is checked.
    pub fn touch(&self, contact: &Contact, axis: Vec3) -> Option<Vec3> {
        if let Some(groove) = &self.groove {
            return Some(groove.tip(contact, axis));
        }
        self.tool.cutter().tip_for_contact(
            super::along(contact.point, contact.normal, self.allowance_mm),
            contact.normal,
            axis,
            contact.feed,
        )
    }
    /// The tool set on `contact` along `axis` by the smooth normal and raised
    /// off the mesh's facets, not proven yet.
    fn seat(
        &self,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Seat, Blocked>, String> {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        let Some(tip) = self.touch(contact, axis) else {
            return Ok(Err(Blocked::Cutter));
        };
        if !self.reaches(axis)? {
            let why = self
                .machine
                .as_ref()
                .map_or_else(String::new, |m| m.unreachable(axis));
            return Ok(Err(Blocked::Machine(why)));
        }
        // The cutter is set by the smooth normal, the facets it is held
        // against lie off the smooth surface by up to the mesh's error, and so
        // some of them may stand in it. Where a small lift along the axis
        // takes it out of them altogether it gets that. Beside a steep wall
        // the lift says nothing of how deep the cutter is (8.4).
        let cutter = self.tool.cutter();
        let clear = self
            .part
            .drop(cutter, tip, axis, self.allowance_mm)?
            .map_or(0., |c| c.lift_mm.max(0.));
        let lift = if clear <= self.most_lift() {
            Some(clear)
        } else if self.undercuts() {
            // The query brings the cutter down its axis from outside, as if
            // it went on up: for one that narrows above its widest section
            // what is over the contact may be no obstacle, and the proof
            // decides.
            None
        } else {
            self.lift_beside_a_wall(tip, axis, clear, cancel)?
        };
        let lift_mm = lift.unwrap_or(0.);
        Ok(Ok(Seat {
            placed: Placed {
                tip: super::along(tip, axis, lift_mm),
                axis,
                lift_mm,
            },
            sunk: lift.is_none(),
        }))
    }
    /// The most a cutter is raised: what it leaves standing under it is no
    /// more than the cut and the mesh together may be off.
    fn most_lift(&self) -> f64 {
        self.path_error_mm + self.surface_error_mm
    }
    /// How deep, measured square to the cutter's side, the facets may stand in
    /// a cutter set on a contact: the mesh's error, and what the contact itself
    /// may be off its pass by; in all less than the proof of a move allows.
    fn most_depth(&self) -> f64 {
        self.explained().min(WITHIN * self.path_error_mm)
    }
    /// Deeper than this it is the part, not its facets.
    fn explained(&self) -> f64 {
        self.surface_error_mm + ASIDE * self.path_error_mm
    }
    fn undercuts(&self) -> bool {
        self.tool.cutter().definition().shape.undercuts()
    }
    /// How far to raise a cutter that only `clear`, more than `most_lift`,
    /// would take out of the mesh along its axis: the least that leaves the
    /// facets no deeper in it than `most_depth`. None: no lift does.
    ///
    /// Where `clear` is little more than `most_lift` the cutter is raised more
    /// than it need be, so that the lift does not jump where `clear` grows past
    /// `most_lift` along a pass.
    fn lift_beside_a_wall(
        &self,
        tip: Vec3,
        axis: Vec3,
        clear: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<f64>, String> {
        let most = self.most_lift();
        let admits = |lift: f64| {
            let pose = (super::along(tip, axis, lift), axis);
            self.part.admits(
                self.tool.cutter(),
                &straight(pose, pose)?,
                self.allowance_mm,
                self.most_depth(),
                cancel,
            )
        };
        let mut least = 0.;
        if !admits(0.)? {
            if !admits(most)? {
                return Ok(None);
            }
            // To a thousandth of the most.
            let mut low = 0.;
            least = most;
            for _ in 0..10 {
                let middle = (low + least) / 2.;
                if admits(middle)? {
                    least = middle;
                } else {
                    low = middle;
                }
            }
        }
        let eased = 2. * most - clear;
        Ok(Some(if eased > least && admits(eased)? {
            eased
        } else {
            least
        }))
    }
    /// Why a cutter that is `sunk` cannot stand there: how deep it cuts, or
    /// `otherwise` where that is no more than the facets explain.
    fn gouge(
        &self,
        placed: &Placed,
        otherwise: impl FnOnce(f64) -> Blocked,
    ) -> Result<Blocked, String> {
        let cutter = self.tool.cutter();
        let deep = self
            .part
            .depth(cutter, placed.tip, placed.axis, self.allowance_mm)?;
        Ok(if deep > self.explained() {
            Blocked::Gouge(deep)
        } else {
            otherwise(deep)
        })
    }
    /// The tool set on `contact` along `axis`, or why it cannot be.
    pub fn place(
        &self,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
        let placed = match self.place_on_part(contact, axis, cancel)? {
            Ok(placed) => placed,
            Err(why) => return Ok(Err(why)),
        };
        Ok(match self.in_the_way(&placed, cancel)? {
            Some(why) => Err(Blocked::Machine(why)),
            None => Ok(placed),
        })
    }
    /// What of the machine is in the way with the tool set so.
    fn in_the_way(
        &self,
        placed: &Placed,
        cancel: &impl CancelSignal,
    ) -> Result<Option<String>, String> {
        match &self.bodies {
            Some(bodies) => bodies.in_the_way(&self.tool, (placed.tip, placed.axis), cancel),
            None => Ok(None),
        }
    }
    /// `place`, looking at the part alone.
    fn place_on_part(
        &self,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
        if let Some(groove) = &self.groove {
            return groove.place(self, contact, axis, cancel);
        }
        let Seat { placed, sunk } = match self.seat(contact, axis, cancel)? {
            Ok(seated) => seated,
            Err(why) => return Ok(Err(why)),
        };
        if sunk && !self.undercuts() {
            return Ok(Err(self.gouge(&placed, |deep| {
                Blocked::Unproven(format!(
                    "its facets stand {deep:.4} mm in the cutter beside the contact, and with the mesh's error {} mm that is not told from a cut deeper than path_error_mm {} mm allows; use a finer mesh with a smaller surface_error_mm, or a larger path_error_mm",
                    self.surface_error_mm, self.path_error_mm
                ))
            })?));
        }
        Ok(match self.stands(&placed, cancel)? {
            PoseClearance::Clear => Ok(placed),
            PoseClearance::Gouge { .. } if sunk => Err(self.gouge(&placed, |_| Blocked::Assembly)?),
            PoseClearance::Gouge { .. } => Err(Blocked::Assembly),
            PoseClearance::Unproven { reason, .. } => Err(Blocked::Unproven(reason)),
        })
    }
    /// `place` when the caller only needs whether the pose stands clear:
    /// avoids `explain`/`deepest` diagnostics on rejected candidate tilts.
    fn place_clear(
        &self,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Placed>, String> {
        if self.groove.is_some() {
            return Ok(self.place(contact, axis, cancel)?.ok());
        }
        let Ok(Seat { placed, sunk }) = self.seat(contact, axis, cancel)? else {
            return Ok(None);
        };
        if sunk && !self.undercuts() {
            return Ok(None);
        }
        let clear = self.clear((placed.tip, placed.axis), (placed.tip, placed.axis), cancel)?
            && self.in_the_way(&placed, cancel)?.is_none();
        Ok(clear.then_some(placed))
    }
    fn stands(&self, placed: &Placed, cancel: &impl CancelSignal) -> Result<PoseClearance, String> {
        self.check((placed.tip, placed.axis), (placed.tip, placed.axis), cancel)
    }
    /// The proof of 8.4 for the straight move between two poses (tip, axis).
    ///
    /// The cutter may enter the mesh by the path error and no more. The
    /// proof's tolerance is against the true part, which may stand the
    /// mesh's own error outside it, so that error is added: the proof takes
    /// it off again.
    pub fn check(
        &self,
        from: (Vec3, Vec3),
        to: (Vec3, Vec3),
        cancel: &impl CancelSignal,
    ) -> Result<PoseClearance, String> {
        self.part.check_move(
            &self.tool,
            &straight(from, to)?,
            self.path_error_mm + self.surface_error_mm,
            self.clearance_mm,
            MAX_TESTS,
            cancel,
        )
    }
    pub fn clear(
        &self,
        from: (Vec3, Vec3),
        to: (Vec3, Vec3),
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        self.part.is_clear(
            &self.tool,
            &straight(from, to)?,
            self.path_error_mm + self.surface_error_mm,
            self.clearance_mm,
            MAX_TESTS,
            cancel,
        )
    }
    /// The straight move that cuts, or comes and goes, between two contacts,
    /// the tool set on each: `check`, or for a groove its own proof, which
    /// lets the cutter into the surface there and nowhere else.
    pub(crate) fn between(
        &self,
        from: (&Contact, (Vec3, Vec3)),
        to: (&Contact, (Vec3, Vec3)),
        cancel: &impl CancelSignal,
    ) -> Result<Result<(), Blocked>, String> {
        if let Some(groove) = &self.groove {
            return groove.check(self, from, to, cancel);
        }
        Ok(match self.check(from.1, to.1, cancel)? {
            PoseClearance::Clear => Ok(()),
            PoseClearance::Gouge { .. } => Err(Blocked::Assembly),
            PoseClearance::Unproven { reason, .. } => Err(Blocked::Unproven(reason)),
        })
    }
    /// Whether `between` proves the move.
    pub(crate) fn between_clear(
        &self,
        from: (&Contact, (Vec3, Vec3)),
        to: (&Contact, (Vec3, Vec3)),
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        if self.groove.is_some() {
            return Ok(self.between(from, to, cancel)?.is_ok());
        }
        self.clear(from.1, to.1, cancel)
    }
    /// The tool set on `contact` along `base`, or turned from it by the least
    /// angle, within `limit` (radians), at which it stands clear.
    ///
    /// The angle grows in rings of 2 degrees, each tried in directions no more
    /// than 2 degrees of arc apart and at least 16 of them, from `prefer` (the
    /// lean of the contact before) or the plane that holds the surface's
    /// normal. In the first ring that clears anywhere a least is near each
    /// direction that needs no more than its two neighbours do: from there
    /// `settle` follows it down between the directions. The ring after it is
    /// looked at too, for a way out that was still narrower than the
    /// directions are apart. Of angles within `ALIKE` of the least the first is
    /// taken, outward from the first direction, so that neighbouring contacts
    /// lean alike.
    ///
    /// What is returned is a pose that was proven, not one interpolated to.
    /// Its angle is within `TILT_ERROR_DEG` of the least, wherever the way out
    /// there is at least 2 degrees wide 2 degrees farther on; a narrower slot
    /// between obstacles may be passed over.
    pub fn avoid(
        &self,
        contact: &Contact,
        base: Vec3,
        limit: f64,
        prefer: Option<Vec3>,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
        if limit <= 0. {
            return self.place(contact, base, cancel);
        }
        if let Some(placed) = self.place_clear(contact, base, cancel)? {
            return Ok(Ok(placed));
        }
        let lead = prefer
            .and_then(|p| tangent(p, base))
            .or_else(|| tangent(contact.normal, base))
            .unwrap_or_else(|| square_to(base));
        let search = Around {
            contact,
            base,
            lead,
            side: cross(base, lead),
        };
        let rings = (limit / RING_RAD).ceil() as usize;
        let mut best: Option<Leaning> = None;
        // The first ring that clears: what each of its directions needs.
        let mut held: Vec<Option<Leaning>> = vec![];
        for ring in 1..=rings {
            let angle = (ring as f64 * RING_RAD).min(limit);
            let count = (std::f64::consts::TAU * metallic::sin(angle) / RING_RAD).ceil();
            let count = (count as usize).max(16);
            let step = std::f64::consts::TAU / count as f64;
            // Each direction that clears, narrowed as far as tells which of
            // its neighbours need more.
            let mut clear: Vec<Option<Leaning>> = Vec::with_capacity(count);
            let mut fresh = vec![false; count];
            for (k, fresh) in fresh.iter_mut().enumerate() {
                let shown = (!held.is_empty())
                    .then(|| held[(k * held.len() + count / 2) / count % held.len()])
                    .flatten();
                clear.push(match shown {
                    Some(shown) => Some(shown),
                    None => match self.leaning(&search, k as f64 * step, angle, cancel)? {
                        Some(found) => {
                            *fresh = true;
                            Some(self.lower(&search, found, RING_RAD / 8., cancel)?)
                        }
                        None => None,
                    },
                });
            }
            let needs = |k: usize| clear[k % count].map_or(f64::INFINITY, |c| c.angle);
            let mut starts: Vec<(usize, Leaning)> = (0..count)
                .filter(|&k| {
                    fresh[k] && needs(k) <= needs(k + 1) && needs(k) <= needs(k + count - 1)
                })
                .filter_map(|k| Some((k, clear[k]?)))
                .collect();
            starts.sort_by_key(|(k, _)| (*k).min(count - k));
            for (_, start) in starts {
                let found = self.settle(&search, start, step, cancel)?;
                if best.is_none_or(|b| found.angle < b.angle - ALIKE) {
                    best = Some(found);
                }
            }
            if !held.is_empty() {
                break;
            }
            if best.is_some() {
                held = clear;
            }
        }
        match best {
            Some(b) => Ok(Ok(b.placed)),
            None => self.place(contact, base, cancel),
        }
    }
    /// The tool turned by `angle` toward `way`, where it stands clear.
    fn leaning(
        &self,
        search: &Around<'_>,
        way: f64,
        angle: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Leaning>, String> {
        let found = self.place_clear(search.contact, search.axis(way, angle), cancel)?;
        Ok(found.map(|placed| Leaning { way, angle, placed }))
    }
    /// Down one direction from an angle that clears, to within `width` of one
    /// that does not: in steps that double, then by halves. The base itself
    /// does not clear.
    fn lower(
        &self,
        search: &Around<'_>,
        from: Leaning,
        width: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Leaning, String> {
        let (mut clear, mut blocked, mut step) = (from, 0., width);
        while clear.angle - step > 0. {
            let to = clear.angle - step;
            match self.leaning(search, from.way, to, cancel)? {
                Some(found) => (clear, step) = (found, 2. * step),
                None => {
                    blocked = to;
                    break;
                }
            }
        }
        while clear.angle - blocked > width {
            let middle = (clear.angle + blocked) / 2.;
            match self.leaning(search, from.way, middle, cancel)? {
                Some(found) => clear = found,
                None => blocked = middle,
            }
        }
        Ok(clear)
    }
    /// The least angle near a direction whose neighbours, `apart` to either
    /// side, need no less. A direction beside the present one that clears at
    /// `FINE` less is gone over to and followed down; where neither side's
    /// does, the step to them is halved, until it moves the axis by less than
    /// half of `FINE`.
    ///
    /// How much each direction needs falls toward the least and rises beyond
    /// it, and between obstacles it is not bent downward on the way. The least
    /// is never farther off than two steps, so one of the steps tried goes at
    /// least half way to it and gains at least half of what there is to gain:
    /// what is missed is at most twice `FINE`. The last step leaves no more,
    /// where the way out is as wide as it is deep.
    fn settle(
        &self,
        search: &Around<'_>,
        start: Leaning,
        apart: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Leaning, String> {
        let mut at = self.lower(search, start, FINE, cancel)?;
        let mut step = apart / 2.;
        while step * metallic::sin(at.angle) > FINE / 2. {
            let mut better = None;
            for way in [at.way + step, at.way - step] {
                if at.angle > FINE && better.is_none() {
                    better = self.leaning(search, way, at.angle - FINE, cancel)?;
                }
            }
            match better {
                Some(found) => at = self.lower(search, found, FINE, cancel)?,
                None => step /= 2.,
            }
        }
        Ok(at)
    }
    /// `placed` where `wanted` is not possible: the axis on the way from it
    /// to `wanted`, as far as the tool still stands clear (8.5, step 4).
    pub fn toward(
        &self,
        contact: &Contact,
        placed: Placed,
        wanted: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Placed, String> {
        if let Some(there) = self.place_clear(contact, wanted, cancel)? {
            return Ok(there);
        }
        let (mut low, mut high, mut best) = (0., 1., placed);
        for _ in 0..6 {
            let middle = (low + high) / 2.;
            if let Some(there) =
                self.place_clear(contact, turned(placed.axis, wanted, middle), cancel)?
            {
                (low, best) = (middle, there);
            } else {
                high = middle;
            }
        }
        Ok(best)
    }
}

/// The law of the axis on a planned move: fixed where the tool stands along
/// the setup's own Z throughout, so an ordinary three-axis move stays one.
pub fn law(from: Vec3, to: Vec3) -> Result<AxisLaw, String> {
    const UP: Vec3 = [0., 0., 1.];
    if from == UP && to == UP {
        return Ok(AxisLaw::Fixed);
    }
    turn_between(from, to)
}

/// The straight move between two poses, for a check: it has no identity.
pub(crate) fn straight(from: (Vec3, Vec3), to: (Vec3, Vec3)) -> Result<PoseMove, String> {
    let motion = Motion {
        id: 1,
        operation: String::new(),
        tool: String::new(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: from.0,
            end: to.0,
        },
        feed_mm_min: None,
        axis: turn_between(from.1, to.1)?,
    };
    // A straight line has no chord error: the tolerance is not used.
    PoseMove::of(&motion, &WorkFrame::identity(), 1e-5, None)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact(point: Vec3) -> Contact {
        Contact::new(point, [0., 0., 1.], [1., 0., 0.]).unwrap()
    }
    fn close(a: Vec3, b: Vec3) -> bool {
        distance(a, b) < 1e-12
    }

    #[test]
    fn each_field_gives_the_axis_worked_out_by_hand() {
        // Feed +X on a level face, so the left of the feed is +Y.
        let c = contact([3., 0., 0.]);
        let h = 0.5f64;
        let r = 3f64.sqrt() / 2.;
        let lead = AxisField::Surface {
            lead_deg: 30.,
            tilt_deg: 0.,
        };
        assert!(close(lead.axis(&c).unwrap(), [h, 0., r]));
        let tilt = AxisField::Surface {
            lead_deg: 0.,
            tilt_deg: 30.,
        };
        assert!(close(tilt.axis(&c).unwrap(), [0., h, r]));
        // A 3-4-5 triangle: the point 4 mm above, 3 mm back.
        let toward = AxisField::Point {
            point_mm: [0., 0., 4.],
            lean: Lean::Toward,
        };
        assert!(close(toward.axis(&c).unwrap(), [-0.6, 0., 0.8]));
        let away = AxisField::Point {
            point_mm: [0., 0., -4.],
            lean: Lean::Away,
        };
        assert!(close(away.axis(&c).unwrap(), [0.6, 0., 0.8]));
        // Nearest point of the rail is (0, 0, 4) again, not its corner.
        let rail = AxisField::Curve {
            points_mm: vec![[0., -9., 4.], [0., 9., 4.], [0., 9., 40.]],
            lean: Lean::Toward,
        };
        assert!(close(rail.axis(&c).unwrap(), [-0.6, 0., 0.8]));
        let on_it = AxisField::Point {
            point_mm: [3., 0., 0.],
            lean: Lean::Toward,
        };
        assert!(on_it.axis(&c).is_err());
    }

    #[test]
    fn given_directions_hold_at_their_places_and_blend_between_them() {
        let field = AxisField::Interpolated {
            guides: vec![
                AxisGuide {
                    at_mm: [0., 0., 0.],
                    axis: [0., 0., 1.],
                },
                AxisGuide {
                    at_mm: [10., 0., 0.],
                    axis: [0.6, 0., 0.8],
                },
            ],
        };
        field.validate().unwrap();
        assert!(close(field.axis(&contact([0.; 3])).unwrap(), [0., 0., 1.]));
        assert!(close(
            field.axis(&contact([10., 0., 0.])).unwrap(),
            [0.6, 0., 0.8]
        ));
        // Halfway both count the same: along (0.6, 0, 1.8), so 18.4349
        // degrees over, half of the 36.8699 between them.
        let half = field.axis(&contact([5., 0., 0.])).unwrap();
        assert!((half[0].atan2(half[2]).to_degrees() - 18.434_948_8).abs() < 1e-6);
        let opposite = AxisField::Interpolated {
            guides: vec![
                AxisGuide {
                    at_mm: [0., 0., 0.],
                    axis: [1., 0., 0.],
                },
                AxisGuide {
                    at_mm: [10., 0., 0.],
                    axis: [-1., 0., 0.],
                },
            ],
        };
        assert!(opposite.axis(&contact([5., 0., 0.])).is_err());
    }
}
