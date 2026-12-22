//! What the tool's axis is at each contact (`docs/multi-axis.md` 8.5), and
//! the pose it gives: the tip that puts the cutter on the contact, proven
//! against the part for the whole assembly.
//!
//! The axis is the unit vector from the tip toward the spindle.
use super::{contact::Contact, cross, distance, dot, norm, square_to, sub, tangent, turned, unit};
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
                if guides.is_empty()
                    || !guides.iter().all(|g| finite(&g.at_mm) && is_unit(&g.axis))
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
    /// The cutting part would cut the part elsewhere, by this much (mm).
    Gouge(f64),
    /// The neck, shank or holder comes nearer the part than the clearance,
    /// or the cutter enters it away from the contact.
    Assembly,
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
            Self::Machine(why) => write!(f, "{why}"),
            Self::Gouge(depth) => write!(
                f,
                "the cutter would cut {depth:.4} mm into the part beside the contact; use a smaller cutter, or allow the tool to tilt away (avoid_tilt_deg)"
            ),
            Self::Assembly => write!(
                f,
                "the tool would touch the part away from the contact (its neck, shank or holder, or the cutter itself); allow it to tilt away (avoid_tilt_deg), or use a longer or slimmer tool"
            ),
            Self::Unproven(why) => write!(f, "the pose could not be proven clear of the part: {why}"),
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

/// Budget of one move's proof. A move that needs more is split, never
/// passed.
const MAX_TESTS: usize = 1 << 20;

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
        self.tool.cutter().tip_for_contact(
            super::along(contact.point, contact.normal, self.allowance_mm),
            contact.normal,
            axis,
            contact.feed,
        )
    }
    /// The tool set on `contact` along `axis`, or why it cannot be.
    pub fn place(
        &self,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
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
        // How deep the cutter, set by the smooth normal, is in the mesh.
        // The mesh and the surface it stands for differ by the mesh's error,
        // so up to that (and the path error) it is the mesh's facets that
        // stick out, and the cutter is raised onto them. More is the next
        // wall, or the cutter's heel (8.2, 8.4).
        let deep = self
            .part
            .drop(self.tool.cutter(), tip, axis, self.allowance_mm)?
            .map_or(0., |c| c.lift_mm.max(0.));
        let far = deep > self.path_error_mm + self.surface_error_mm;
        // The query brings the cutter down its axis from outside, as if it
        // went on up: for one that narrows above its widest section what is
        // over the contact may be no obstacle, and the proof below decides.
        if far && !self.tool.cutter().definition().shape.undercuts() {
            return Ok(Err(Blocked::Gouge(deep)));
        }
        let lift = if far { 0. } else { deep };
        let placed = Placed {
            tip: super::along(tip, axis, lift),
            axis,
            lift_mm: lift,
        };
        Ok(match self.stands(&placed, cancel)? {
            PoseClearance::Clear => Ok(placed),
            PoseClearance::Gouge { .. } if far => Err(Blocked::Gouge(deep)),
            PoseClearance::Gouge { .. } => Err(Blocked::Assembly),
            PoseClearance::Unproven { reason, .. } => Err(Blocked::Unproven(reason)),
        })
    }
    fn stands(
        &self,
        placed: &Placed,
        cancel: &impl CancelSignal,
    ) -> Result<PoseClearance, String> {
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
        Ok(matches!(
            self.check(from, to, cancel)?,
            PoseClearance::Clear
        ))
    }
    /// The tool set on `contact` along `base`, or turned from it by the
    /// least angle, within `limit` (radians), at which it stands clear.
    ///
    /// The angle grows in rings of 2 degrees, each tried in 16 directions
    /// from `prefer` (the lean of the contact before) or the plane that
    /// holds the surface's normal. In the first ring that clears anywhere,
    /// each direction that does is narrowed toward the ring before, and the
    /// least angle taken; of angles alike the direction nearest the first.
    /// Between two directions the least may be 2 % smaller
    /// (1 / cos 11.25 degrees). What is returned is a pose that was proven,
    /// not one interpolated to.
    pub fn avoid(
        &self,
        contact: &Contact,
        base: Vec3,
        limit: f64,
        prefer: Option<Vec3>,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
        const RINGS_RAD: f64 = std::f64::consts::PI / 90.;
        const DIRECTIONS: usize = 16;
        let why = match self.place(contact, base, cancel)? {
            Ok(placed) => return Ok(Ok(placed)),
            Err(why) => why,
        };
        if limit <= 0. {
            return Ok(Err(why));
        }
        let lead = prefer
            .and_then(|p| tangent(p, base))
            .or_else(|| tangent(contact.normal, base))
            .unwrap_or_else(|| square_to(base));
        let side = cross(base, lead);
        // Outward from the first direction to either side of it.
        let directions: Vec<Vec3> = (0..DIRECTIONS)
            .map(|k| {
                let step = k.div_ceil(2) as f64 * if k % 2 == 1 { 1. } else { -1. };
                let (s, c) =
                    metallic::sincos(step * std::f64::consts::TAU / DIRECTIONS as f64);
                std::array::from_fn(|i| c * lead[i] + s * side[i])
            })
            .collect();
        let toward = |d: Vec3, angle: f64| {
            let (s, c) = metallic::sincos(angle);
            unit(std::array::from_fn(|i| c * base[i] + s * d[i])).unwrap_or(base)
        };
        let rings = (limit / RINGS_RAD).ceil() as usize;
        for ring in 1..=rings {
            let angle = (ring as f64 * RINGS_RAD).min(limit);
            let mut least: Option<(f64, Placed)> = None;
            for &d in &directions {
                let Ok(found) = self.place(contact, toward(d, angle), cancel)? else {
                    continue;
                };
                let (mut low, mut high, mut best) = ((angle - RINGS_RAD).max(0.), angle, found);
                for _ in 0..5 {
                    let middle = (low + high) / 2.;
                    match self.place(contact, toward(d, middle), cancel)? {
                        Ok(nearer) => (high, best) = (middle, nearer),
                        Err(_) => low = middle,
                    }
                }
                // Alike: nearer than the narrowing resolves.
                if least.is_none_or(|(so_far, _)| high < so_far - RINGS_RAD / 32.) {
                    least = Some((high, best));
                }
            }
            if let Some((_, best)) = least {
                return Ok(Ok(best));
            }
        }
        Ok(Err(why))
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
        if let Ok(there) = self.place(contact, wanted, cancel)? {
            return Ok(there);
        }
        let (mut low, mut high, mut best) = (0., 1., placed);
        for _ in 0..6 {
            let middle = (low + high) / 2.;
            match self.place(contact, turned(placed.axis, wanted, middle), cancel)? {
                Ok(there) => (low, best) = (middle, there),
                Err(_) => high = middle,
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
        assert!(close(
            field.axis(&contact([0.; 3])).unwrap(),
            [0., 0., 1.]
        ));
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
