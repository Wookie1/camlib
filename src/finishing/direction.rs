//! The direction of a raster's rows chosen for the part (`pass_angle_deg:
//! "auto"`, #39).
//!
//! What an angle costs is the time the operation's feeds give for the same
//! finish, and it is worked out facet by facet in closed form, so every angle of
//! the half turn is compared and none is planned.
//!
//! *Path.* A row's tool runs on the surface the cutter's reference point rests
//! on. Where that surface climbs `g` (its gradient) and the rows run along the
//! unit vector `u`, `p` apart in plan, a plan area `A` of it takes
//! `A sqrt(1 + (g.u)^2) / p` of path. The surface is measured once, on a grid
//! over what the operation cuts (its machining limits, slope limits and rest
//! stock, judged by the very `Sieve` its passes are cut by), and holds the part,
//! the edges the cutter rolls over and the floor beside them.
//!
//! *Finish.* On a facet with unit normal `n`, rows `p` apart in plan lie
//! `d = p / sqrt(nz^2 + (n.u)^2)` apart on the facet: `p` where it slopes along
//! the rows and `p / cos(slope)` where it slopes across them. Path and spacing
//! multiply to the facet's area whatever `u`, so on any one facet all
//! directions cost the same at the same ridge; a direction is better or worse
//! only because all the facets of a raster share one stepover. The ridge is
//! `d^2 / (8 c)`, where `c` is the radius the cutter shows along the row. For a
//! corner radius `r` on a flat of radius `a` that is
//! `r + a cos^2(psi) / sin(slope)`, `psi` between the row and the steepest way
//! up in the facet (a ball: `r`, with `a` 0). It is the outline of the cutter
//! swept along the row: about its contact a cutter is
//! `z = (A x^2 + 2 B x y + C y^2) / 2`, which seen along x is
//! `(C - B^2 / A) y^2 / 2`, with the curvatures `1 / r` up the slope and
//! `sin(slope) / (a + r sin(slope))` level round the cutter. The measure of
//! finish is the mean ridge height over the facets' area, that of A.
//! Vijayaraghavan, A. M. Hoover, J. Hartnett and D. A. Dornfeld, "Improving
//! endmilling surface finish by workpiece rotation and adaptive toolpath
//! spacing", International Journal of Machine Tools and Manufacture 49, 2009
//! (eq. 3), who turn the workpiece in steps of a degree to make it least at a
//! constant stepover. Here an angle is charged for a worse one: its time is taken at the stepover that would leave
//! the mean ridge the best angle leaves at the stepover given. With
//! `slope_aware_stepover` the rows already keep the ridge on slopes, and an
//! angle is taken with the rows that option gives it.
//!
//! *Rows and entries.* A row crosses the edge of what is cut where it starts
//! and where it ends, so an edge of length `l` at an angle `b` to the rows is
//! crossed `l sin(b) / p` times: the runs are half the sum over the edges. How
//! many of them are entered anew, not linked to the one before, depends on how
//! the ends of neighbouring rows lie, so the rows are laid over the outline and
//! joined by the rule the plan joins its passes by (`link_passes`). (These are
//! the retractions a zigzag's order is chosen to save: E. M. Arkin, M. Held and
//! C. L. Smith, "Optimization problems related to zigzag pocket machining",
//! Algorithmica 26, 2000.) An entry is the plunge from the feed height and the
//! lift back to it, at the operation's own feeds. The rapids between are left
//! out: an operation declares no rapid rate. So are the links between rows,
//! which for a convex region come to half its outline at any angle.
use super::ahead::spread;
use super::cutting::{FlatContact, Scratch};
use super::sieve::Sieve;
use super::*;
use crate::adaptive::CuttingSense;
use serde::{Deserializer, Serializer};
use std::collections::BTreeSet;

/// A raster's pass angle: degrees from +X, or `"auto"`, chosen for the part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PassAngle {
    Degrees(f64),
    Auto,
}
impl From<f64> for PassAngle {
    fn from(degrees: f64) -> Self {
        Self::Degrees(degrees)
    }
}
impl Serialize for PassAngle {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Degrees(degrees) => serializer.serialize_f64(*degrees),
            Self::Auto => serializer.serialize_str("auto"),
        }
    }
}
impl<'de> Deserialize<'de> for PassAngle {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Angle;
        impl serde::de::Visitor<'_> for Angle {
            type Value = PassAngle;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("a pass angle in degrees from +X, or \"auto\"")
            }
            fn visit_f64<E>(self, v: f64) -> Result<PassAngle, E> {
                Ok(PassAngle::Degrees(v))
            }
            fn visit_i64<E>(self, v: i64) -> Result<PassAngle, E> {
                Ok(PassAngle::Degrees(v as f64))
            }
            fn visit_u64<E>(self, v: u64) -> Result<PassAngle, E> {
                Ok(PassAngle::Degrees(v as f64))
            }
            fn visit_str<E: serde::de::Error>(self, v: &str) -> Result<PassAngle, E> {
                if v == "auto" {
                    Ok(PassAngle::Auto)
                } else {
                    Err(E::invalid_value(serde::de::Unexpected::Str(v), &self))
                }
            }
        }
        deserializer.deserialize_any(Angle)
    }
}

/// What one angle would cost (`PassDirection`).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DirectionFigures {
    pub angle_deg: f64,
    /// The time at the operation's feeds for the finish every angle is
    /// compared at, without rapids. None: the rows cannot be laid out
    /// (`refused`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub seconds: Option<f64>,
    /// The length of the cutting path in that time.
    pub path_mm: f64,
    /// The runs the rows are cut in, each with a turn at its end.
    pub rows: f64,
    /// Of those, the ones entered from the feed height, not linked to the one
    /// before.
    pub entries: f64,
    /// The mean ridge height over the part at the operation's stepover, and
    /// the stepover that would leave the ridge the angles are compared at.
    /// None with `slope_aware_stepover`, whose rows keep the ridge.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mean_ridge_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub equal_finish_stepover_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub refused: Option<String>,
}

/// The pass angle chosen for the part (`pass_angle_deg: "auto"`).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PassDirection {
    pub angle_deg: f64,
    pub reason: String,
    /// The plan area the rows are laid over.
    pub area_mm2: f64,
    /// How many angles were compared.
    pub angles_compared: usize,
    /// Every 15 degrees and the angles the choice was between, by angle.
    pub candidates: Vec<DirectionFigures>,
}

/// `pass_angle_deg: "auto"`, taken out of the operation until it is chosen.
pub(super) struct Auto {
    sense: Option<CuttingSense>,
}
impl Auto {
    /// `reverse` for the declared cutting sense: one-way rows step to their
    /// left at every angle but 90 degrees, and there to their right
    /// (`ParallelOperation::pass_angle_deg`).
    pub(super) fn reverse(&self, given: bool, axis: TraverseAxis) -> bool {
        self.sense.map_or(given, |sense| {
            (sense == CuttingSense::Climb) == (axis != TraverseAxis::Y)
        })
    }
}
/// Whether the operation asks for the angle to be chosen. If so the wish and
/// the cutting sense that goes with it are taken out of it.
pub(super) fn requested(op: &mut ParallelOperation) -> Result<Option<Auto>, String> {
    if op.pass_angle_deg != Some(PassAngle::Auto) {
        return Ok(None);
    }
    if !op.pattern.is_raster() {
        return Err(format!(
            "pass_angle_deg \"auto\" applies to the raster pattern only; the {} pattern has its own direction",
            op.pattern.name()
        ));
    }
    if op.axis != TraverseAxis::X {
        return Err(format!(
            "pass_angle_deg \"auto\" and axis {:?} disagree: give the pass angle alone",
            op.axis
        ));
    }
    let sense = op.cutting_sense.take();
    if sense.is_some() && !op.one_way {
        return Err(
            "cutting_sense needs one_way: zigzag rows alternate, cutting both climb and conventional"
                .into(),
        );
    }
    if sense.is_some() && op.reverse {
        return Err(
            "cutting_sense sets reverse where the pass angle is chosen: give one of them".into(),
        );
    }
    op.pass_angle_deg = None;
    Ok(Some(Auto { sense }))
}

/// Angles are whole tenths of a degree: the same number on every platform, and
/// one a person can write down.
const HALF_TURN: usize = 1800;
const RIGHT_ANGLE: usize = 900;
/// The first look is at every degree (as Vijayaraghavan et al.), the second at
/// the tenths beside the best of them.
const DEGREE: usize = 10;
/// How many of the least times, and of the fewest rows, are looked at again.
const LOOK_AGAIN: usize = 4;
/// A tenth is taken over the whole degree only for more than this part.
const WORTH_A_TENTH: f64 = 1e-3;
/// Figures within this part of one another are not told apart. An estimate is of
/// rows as a continuum, and the rows cut are a whole number of them: at the
/// fifty rows of a small finish one row more or less is this much. It leaves
/// out what the operation does not know as well: a machine slows down for every
/// turn. So within it the fewer rows are taken, then the lower ridge, then rows
/// along X or Y, which hold the other axis still.
const TOLD_APART: f64 = 0.02;
/// Cells of the grid the cutter's surface is measured on, at most (about).
const CELLS: f64 = 40_000.;
/// Places the part's facets are looked at in, about: a mean over the part needs
/// no more, and each asks what the cutter rests on there. A coarser mesh is
/// looked at in pieces of its facets, a finer one at a part of them (`drawn`).
const PIECES: usize = 10_000;
/// Halvings that place the edge of what is cut between two points of the grid:
/// to a four-thousandth of their distance.
const HALVINGS: usize = 12;

/// The operation whose rows are laid out, over the prepared part.
pub(super) struct Subject<'a> {
    pub(super) op: &'a ParallelOperation,
    /// The part, clipped at the operation's floor.
    pub(super) mesh: &'a SurfaceMesh,
    pub(super) surface: &'a PreparedSurface,
    pub(super) spec: &'a StockSpec,
    pub(super) flat: Option<&'a FlatContact>,
    pub(super) rest: Option<&'a RestMap>,
    /// Contact angles kept, radians.
    pub(super) slopes: Option<(f64, f64)>,
    pub(super) radius: f64,
    /// The cutter's corner radius (a ball's radius).
    pub(super) corner: f64,
    pub(super) inflated: f64,
    /// The stock to leave on floors.
    pub(super) axial: f64,
    /// Only rows along X or Y are compared: the others get no arcs.
    pub(super) axes_only: bool,
    pub(super) workers: usize,
}

/// What `Subject` cuts, point by point.
struct Region<'a> {
    subject: &'a Subject<'a>,
    limits: Option<crate::limits::PreparedLimits>,
    /// The part, what is added to its height and the height above which a pass
    /// cuts nothing (`air_runs`).
    air: Option<(crate::flat::Index, f64, f64)>,
    spacing: f64,
}
/// One thread's room for looking at a region.
struct Look {
    near: Option<usize>,
    flat: Scratch,
    air: Scratch,
    work: SurfaceWork,
}
impl<'a> Region<'a> {
    fn new(subject: &'a Subject<'a>, cancel: &impl CancelSignal) -> Result<Self, String> {
        let (op, mesh) = (subject.op, subject.mesh);
        let guard = 16. * op.tolerance_mm;
        let raise = subject.axial - mesh.surface_error_mm;
        let top = subject.spec.max_mm[2] + guard;
        let above = |t: &[Vec3; 3]| t.iter().any(|p| p[2] + raise > top);
        let air = if op.omit_empty_cuts != Some(false) && mesh.triangles.iter().any(above) {
            let index = crate::flat::Index::new(mesh, op.floor_z_mm, subject.radius, cancel)?;
            Some((index, raise, top))
        } else {
            None
        };
        Ok(Self {
            subject,
            limits: op
                .limits
                .as_ref()
                .filter(|l| !l.is_empty())
                .map(|l| crate::limits::PreparedLimits::new(l, subject.radius, op.tolerance_mm))
                .transpose()?,
            air,
            // The operation's own (`prepare_inner_depth`).
            spacing: (op.stepover_mm / 2.).min(subject.radius / 4.),
        })
    }
    fn look(&self) -> Look {
        Look {
            near: None,
            flat: self
                .subject
                .flat
                .map_or_else(Scratch::default, |f| f.scratch()),
            air: self
                .air
                .as_ref()
                .map_or_else(Scratch::default, |(i, _, _)| {
                    Scratch::new((vec![0; i.len()], 0))
                }),
            work: SurfaceWork::default(),
        }
    }
    /// The `runs` of rows at `places` as the plan cuts them where limits or
    /// rest stock end them: from the first to the last of the points of a row it
    /// judges (`Sieve::sift`), and none where fewer than two are cut.
    fn sampled(&self, runs: &mut [Vec<[f64; 2]>], places: &[f64], [u, v]: [[f64; 2]; 2]) {
        let s = self.subject;
        if s.slopes.is_none() && s.rest.is_none() && self.limits.is_none() {
            return;
        }
        for (row, &c) in runs.iter_mut().zip(places) {
            let Some((from, to)) = rounded_chord(s.spec, s.radius, u, v, c) else {
                continue;
            };
            let step = (to - from) / ((to - from) / self.spacing).ceil().max(1.);
            row.retain_mut(|run| {
                run[0] = from + ((run[0] - from) / step).ceil() * step;
                run[1] = from + ((run[1] - from) / step).floor() * step;
                run[1] > run[0]
            });
        }
    }
    /// The box the cutter's reference point may cut in.
    fn bounds(&self) -> [[f64; 2]; 2] {
        let s = self.subject;
        let mut lo = [0, 1].map(|k| s.spec.min_mm[k] - s.radius);
        let mut hi = [0, 1].map(|k| s.spec.max_mm[k] + s.radius);
        if let Some([x0, y0, x1, y1]) = self.limits.as_ref().and_then(|l| l.contain_bounds()) {
            // A contact point inside is a centre within the radius of it.
            for (k, (low, high)) in [(x0, x1), (y0, y1)].into_iter().enumerate() {
                lo[k] = lo[k].max(low - s.inflated);
                hi[k] = hi[k].min(high + s.inflated);
            }
        }
        [lo, hi]
    }
    /// Whether the rows cut at `p`.
    fn cuts(
        &self,
        p: [f64; 2],
        look: &mut Look,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let s = self.subject;
        // The rows run over the stock grown by the cutter's radius.
        let outside = [0, 1].map(|k| {
            (s.spec.min_mm[k] - p[k])
                .max(p[k] - s.spec.max_mm[k])
                .max(0.)
        });
        if (outside[0] * outside[0] + outside[1] * outside[1]).sqrt() > s.radius + 1e-9 {
            return Ok(false);
        }
        if let Some((part, raise, top)) = &self.air {
            let mut scratch = look.air.borrow_mut();
            let (seen, stamp) = &mut *scratch;
            if part.max_height(p, p, 0., seen, stamp) + raise > *top {
                return Ok(false);
            }
        }
        if s.slopes.is_none() && s.rest.is_none() && self.limits.is_none() {
            return Ok(true);
        }
        let sieve = Sieve {
            surface: s.surface,
            flat: s.flat,
            rest: s.rest.zip(s.op.rest_threshold_mm),
            slopes: s.slopes,
            limits: self.limits.as_ref(),
            contain_by: s.op.contain_by.unwrap_or_default(),
            radius: s.radius,
            corner: s.corner,
            inflated: s.inflated,
            spacing: self.spacing,
        };
        sieve
            .reason(p, true, &mut look.near, &look.flat, &mut look.work, cancel)
            .map(|why| why.is_none())
    }
    /// The height of the cutter's reference point at rest at `p`: a ball's
    /// centre, another cutter's tip.
    fn height(
        &self,
        p: [f64; 2],
        look: &mut Look,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        let s = self.subject;
        if let Some(f) = s.flat {
            return Ok(f.tip(p, &look.flat));
        }
        let contact = s
            .surface
            .contact_near(p, s.inflated, look.near, &mut look.work, cancel)?;
        look.near = contact.facet().or(look.near);
        Ok(contact.center_z)
    }
    /// The part of the facet the cutter touches and the operation cuts there,
    /// of its area in space. None: it stands upright, so no rows are laid over
    /// it (`slope_raster_coordinates` leaves it out as well), or none of it is
    /// reached.
    fn facet(
        &self,
        t: &[Vec3; 3],
        size: f64,
        most: usize,
        look: &mut Look,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Facet>, String> {
        let s = self.subject;
        let Some((mut n, area)) = unit_normal(t) else {
            return Ok(None);
        };
        if n[2].abs() < 1e-6 {
            return Ok(None);
        }
        if n[2] < 0. {
            n = n.map(|x| -x);
        }
        // Where the reference point stands touching the facet at a point, and
        // how high.
        let across = metallic::hypot(n[0], n[1]);
        let (shift, rise) = match s.flat {
            None => (s.inflated, s.inflated * n[2]),
            Some(f) => {
                let bottom = f.radius - f.corner;
                let shift = if across > 1e-9 { bottom / across } else { 0. };
                (shift + f.corner, f.lift - f.corner * (1. - n[2]))
            }
        };
        let off = s.op.path_error_mm + s.mesh.surface_error_mm;
        let mut cut = 0.;
        for (piece, share) in split(t, size, most) {
            let at = middle(&piece);
            let p = [at[0] + shift * n[0], at[1] + shift * n[1]];
            if self.height(p, look, cancel)? <= at[2] + rise + off && self.cuts(p, look, cancel)? {
                cut += share;
            }
        }
        Ok((cut > 0.).then(|| Facet::new(n, area * cut, s.radius, s.corner)))
    }
}

/// A triangle's unit normal and area. None for one without an area.
fn unit_normal(t: &[Vec3; 3]) -> Option<(Vec3, f64)> {
    let [u, v] = [1, 2].map(|k| -> Vec3 { std::array::from_fn(|i| t[k][i] - t[0][i]) });
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    (length > 0.).then(|| (n.map(|x| x / length), length / 2.))
}
fn middle(t: &[Vec3; 3]) -> Vec3 {
    std::array::from_fn(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.)
}
/// The triangle halved across its longest side until no side is longer than
/// `size`, or there are `most` pieces: each with its share of the area.
fn split(t: &[Vec3; 3], size: f64, most: usize) -> Vec<([Vec3; 3], f64)> {
    let mut open = std::collections::VecDeque::from([(*t, 1.)]);
    let mut done = vec![];
    while let Some((t, share)) = open.pop_front() {
        let side = |k: usize| {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            (0..3).map(|i| (b[i] - a[i]) * (b[i] - a[i])).sum::<f64>()
        };
        let longest = (1..3).fold(0, |best, k| if side(k) > side(best) { k } else { best });
        if side(longest) <= size * size || done.len() + open.len() + 2 > most {
            done.push((t, share));
            continue;
        }
        let [a, b, c] = [0, 1, 2].map(|k| t[(longest + k) % 3]);
        let m = std::array::from_fn(|i| (a[i] + b[i]) / 2.);
        open.push_back(([a, m, c], share / 2.));
        open.push_back(([m, b, c], share / 2.));
    }
    done
}

/// Whether a facet is one of the part of them, one in `among`, that a fine mesh
/// is looked at by: drawn by its own corners, so that the same ones are whatever
/// the order of the mesh and of a facet's corners, and evenly over the part.
fn drawn(t: &[Vec3; 3], among: u64) -> bool {
    let mix = |mut x: u64| {
        // splitmix64's finaliser.
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        x ^ (x >> 31)
    };
    // (Adding zero makes one of the two zeros.)
    let corner = |p: &Vec3| p.iter().fold(0x9e37, |h, x| mix(h ^ (x + 0.).to_bits()));
    let all = t.iter().fold(0u64, |h, p| h.wrapping_add(corner(p)));
    mix(all).is_multiple_of(among)
}

/// How the ridge on a facet follows from the rows' direction.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Facet {
    area: f64,
    /// Its unit normal, upwards: in plan, and the square of the upright part.
    n: [f64; 2],
    upright2: f64,
    /// The cutter's corner radius, and its flat's radius over the cube of the
    /// sine of the slope.
    corner: f64,
    flat: f64,
    /// The ridge is never higher than this times the stepover in plan: the
    /// stock left between the shanks of two passes that far apart, or for a
    /// sharp corner the step between two flats.
    most: f64,
}
impl Facet {
    fn new(n: Vec3, area: f64, radius: f64, corner: f64) -> Self {
        let slope = metallic::hypot(n[0], n[1]);
        let bottom = radius - corner;
        let level = slope < 1e-9;
        Self {
            area,
            n: if level { [0.; 2] } else { [n[0], n[1]] },
            upright2: n[2] * n[2],
            corner: if level && bottom > 0. {
                // A flat on a flat leaves no ridge.
                f64::INFINITY
            } else {
                corner
            },
            flat: if level {
                0.
            } else {
                bottom / (slope * slope * slope)
            },
            most: if corner > 0. { 1. / slope } else { slope },
        }
    }
    /// The ridge between rows along `u`, `p` apart in plan, as the factor of
    /// `p^2` or, where it is bounded by the stepover itself, of `p`.
    fn ridge(&self, u: [f64; 2], p: f64) -> (f64, f64) {
        let along = self.n[0] * u[0] + self.n[1] * u[1];
        let along2 = along * along;
        // p^2 / (8 c d2) with d2 = nz^2 + (n.u)^2 the squared spacing's
        // factor and c d2 = corner d2 + flat (n.u)^2 / sin^3.
        let square = 1. / (8. * (self.corner * (self.upright2 + along2) + self.flat * along2));
        if square * p <= self.most {
            (square, 0.)
        } else {
            (0., self.most)
        }
    }
}
/// The mean ridge over the part for one direction: `square p^2 + linear p`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Finish {
    square: f64,
    linear: f64,
}
impl Finish {
    fn of(facets: &[Facet], area: f64, u: [f64; 2], p: f64) -> Self {
        let mut total = Self::default();
        for facet in facets {
            let (square, linear) = facet.ridge(u, p);
            total.square += facet.area * square;
            total.linear += facet.area * linear;
        }
        if area > 0. {
            total.square /= area;
            total.linear /= area;
        }
        total
    }
    fn mean(&self, p: f64) -> f64 {
        (self.square * p + self.linear) * p
    }
    /// The stepover that leaves the mean ridge `least`, which is no more than
    /// `p` leaves; `p` where nothing leaves one.
    fn stepover(&self, least: f64, p: f64) -> f64 {
        if least <= 0. {
            return p;
        }
        let root = (self.linear * self.linear + 4. * self.square * least).sqrt();
        2. * least / (self.linear + root)
    }
}

/// A cell of the grid on the surface the cutter's reference point runs on: the
/// plan area cut in it, and the rise along each pair of its sides.
struct Cell {
    at: [f64; 2],
    area: f64,
    along_x: [f64; 2],
    along_y: [f64; 2],
}
impl Cell {
    /// The path along `u` over the cell, for rows a unit apart: over each of
    /// its four corners' triangles, that is over both its splits into two.
    fn path(&self, u: [f64; 2]) -> f64 {
        let mut sum = 0.;
        for gx in self.along_x {
            for gy in self.along_y {
                let climb = gx * u[0] + gy * u[1];
                sum += (1. + climb * climb).sqrt();
            }
        }
        self.area * sum / 4.
    }
}
/// What the rows are laid over.
struct Ground {
    cells: Vec<Cell>,
    area: f64,
    /// The outlines of what is cut, closed, with it on their left.
    rings: Vec<Vec<[f64; 2]>>,
    /// The mean height of the cutter's tip on those outlines.
    edge_z: f64,
}
/// No point follows (`ground`).
const NONE: usize = usize::MAX;

fn ground(
    region: &Region,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<Ground, String> {
    let s = region.subject;
    let mut ground = Ground {
        cells: vec![],
        area: 0.,
        rings: vec![],
        edge_z: s.op.floor_z_mm,
    };
    let [lo, hi] = region.bounds();
    let size = [hi[0] - lo[0], hi[1] - lo[1]];
    if size.iter().any(|w| *w <= 0.) {
        return Ok(ground);
    }
    // Fine enough to follow the cutter over an edge (it turns within its own
    // radius there), and no finer than the time it takes is worth.
    let step = (s.radius / 8.).max((size[0] * size[1] / CELLS).sqrt());
    let [nx, ny] = size.map(|w| (w / step).ceil().max(1.) as usize);
    crate::resources::check_memory(
        (nx + 1) as u128 * (ny + 1) as u128 * 200,
        "parallel pass direction",
    )?;
    let place = |i: usize, n: usize, k: usize| {
        if i == n {
            hi[k]
        } else {
            lo[k] + size[k] * (i as f64 / n as f64)
        }
    };
    let node = |i: usize, j: usize| j * (nx + 1) + i;
    let nodes = (nx + 1) * (ny + 1);
    let point = |id: usize| [place(id % (nx + 1), nx, 0), place(id / (nx + 1), ny, 1)];
    let rows = spread(ny + 1, s.workers, cancel, |j, stop| {
        let stop = || stop.is_cancelled();
        let mut look = region.look();
        let mut row = Vec::with_capacity(nx + 1);
        for i in 0..=nx {
            let p = point(node(i, j));
            row.push((
                region.height(p, &mut look, &stop)?,
                region.cuts(p, &mut look, &stop)?,
            ));
        }
        Ok((row, look.work))
    })?;
    let mut height = Vec::with_capacity(nodes);
    let mut cuts = Vec::with_capacity(nodes);
    for (row, more) in rows {
        *work += more;
        for (z, cut) in row {
            height.push(z);
            cuts.push(cut);
        }
    }
    // Sides of the cells, those along X first, and where the edge of what is
    // cut crosses them.
    let along_x = |i: usize, j: usize| j * nx + i;
    let along_y = |i: usize, j: usize| nx * (ny + 1) + j * (nx + 1) + i;
    let sides = nx * (ny + 1) + (nx + 1) * ny;
    let mut crossed = vec![];
    for j in 0..=ny {
        for i in 0..=nx {
            for (side, other) in [
                (i < nx).then(|| (along_x(i, j), node(i + 1, j))),
                (j < ny).then(|| (along_y(i, j), node(i, j + 1))),
            ]
            .into_iter()
            .flatten()
            {
                let here = node(i, j);
                if cuts[here] != cuts[other] {
                    crossed.push(if cuts[here] {
                        (side, here, other)
                    } else {
                        (side, other, here)
                    });
                }
            }
        }
    }
    const PART: usize = 64;
    let found = spread(
        crossed.len().div_ceil(PART),
        s.workers,
        cancel,
        |k, stop| {
            let stop = || stop.is_cancelled();
            let mut look = region.look();
            let mut points = vec![];
            for &(_, inside, outside) in &crossed[k * PART..((k + 1) * PART).min(crossed.len())] {
                let (mut a, mut b) = (point(inside), point(outside));
                for _ in 0..HALVINGS {
                    let m = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
                    if region.cuts(m, &mut look, &stop)? {
                        a = m;
                    } else {
                        b = m;
                    }
                }
                points.push((a, region.height(a, &mut look, &stop)?));
            }
            Ok((points, look.work))
        },
    )?;
    let mut crossing = vec![([f64::NAN; 2], f64::NAN); sides];
    let mut places = crossed.iter();
    for (points, more) in found {
        *work += more;
        for (p, &(side, _, _)) in points.into_iter().zip(places.by_ref()) {
            crossing[side] = p;
        }
    }
    let position = |id: usize| {
        if id < nodes {
            point(id)
        } else {
            crossing[id - nodes].0
        }
    };
    // Each point of an outline and the one after it: a node, or past those a
    // crossed side.
    let mut next = vec![NONE; nodes + sides];
    let (mut edge_z, mut edge_nodes) = (0., 0usize);
    for j in 0..ny {
        for i in 0..nx {
            let corners = [
                node(i, j),
                node(i + 1, j),
                node(i + 1, j + 1),
                node(i, j + 1),
            ];
            if !corners.iter().any(|&c| cuts[c]) {
                continue;
            }
            let around = [
                along_x(i, j),
                along_y(i + 1, j),
                along_x(i, j + 1),
                along_y(i, j),
            ];
            let outer = [j == 0, i + 1 == nx, j + 1 == ny, i == 0];
            let mut polygon: Vec<[f64; 2]> = Vec::with_capacity(8);
            // Going round, the outline enters where it last left.
            let (mut left, mut first) = (None, None);
            for k in 0..4 {
                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                let x = nodes + around[k];
                if cuts[a] {
                    polygon.push(position(a));
                }
                if cuts[a] != cuts[b] {
                    polygon.push(position(x));
                }
                match (cuts[a], cuts[b]) {
                    (true, true) if outer[k] => next[a] = b,
                    (true, false) => {
                        if outer[k] {
                            next[a] = x;
                        }
                        left = Some(x);
                    }
                    (false, true) => {
                        if outer[k] {
                            next[x] = b;
                        }
                        match left.take() {
                            Some(from) => next[from] = x,
                            None => first = Some(x),
                        }
                    }
                    _ => {}
                }
                if cuts[a] && (outer[k] || !cuts[b]) {
                    edge_z += height[a];
                    edge_nodes += 1;
                }
            }
            if let (Some(from), Some(to)) = (left, first) {
                next[from] = to;
            }
            // From the cell's own corner: its area is small beside its place.
            let origin = point(corners[0]);
            let area = (0..polygon.len())
                .map(|k| {
                    let (p, q) = (polygon[k], polygon[(k + 1) % polygon.len()]);
                    (p[0] - origin[0]) * (q[1] - origin[1])
                        - (q[0] - origin[0]) * (p[1] - origin[1])
                })
                .sum::<f64>()
                / 2.;
            if area <= 0. {
                continue;
            }
            let far = point(corners[2]);
            // The rise along a side as far as it is cut: past the edge of that
            // the cutter may fall away from the part.
            let rise = |k: usize, from: usize, to: usize| {
                let axis = k % 2;
                let end = |own: usize, other: usize| {
                    if cuts[own] {
                        Some((point(own)[axis], height[own]))
                    } else if cuts[other] {
                        let (p, z) = crossing[around[k]];
                        Some((p[axis], z))
                    } else {
                        None
                    }
                };
                let (a, b) = (end(from, to)?, end(to, from)?);
                (b.0 - a.0 > 1e-9).then(|| (b.1 - a.1) / (b.0 - a.0))
            };
            // Where one side is not cut at all, the other's.
            let pair =
                |a: Option<f64>, b: Option<f64>| [a.or(b).unwrap_or(0.), b.or(a).unwrap_or(0.)];
            ground.area += area;
            ground.cells.push(Cell {
                at: [(origin[0] + far[0]) / 2., (origin[1] + far[1]) / 2.],
                area,
                along_x: pair(
                    rise(0, corners[0], corners[1]),
                    rise(2, corners[3], corners[2]),
                ),
                along_y: pair(
                    rise(3, corners[0], corners[3]),
                    rise(1, corners[1], corners[2]),
                ),
            });
        }
    }
    for start in 0..next.len() {
        let mut ring: Vec<[f64; 2]> = vec![];
        let mut at = start;
        while next[at] != NONE {
            let p = position(at);
            if ring.last() != Some(&p) {
                ring.push(p);
            }
            at = std::mem::replace(&mut next[at], NONE);
        }
        if ring.len() > 2 {
            ground.rings.push(ring);
        }
    }
    if edge_nodes > 0 {
        let tip = if s.flat.is_some() { 0. } else { s.radius };
        ground.edge_z = edge_z / edge_nodes as f64 - tip;
    }
    Ok(ground)
}

/// The runs that rows at `places` along `v` are cut in: for every row, where it
/// enters and leaves the region within `rings`, along `u`.
fn runs(rings: &[Vec<[f64; 2]>], places: &[f64], [u, v]: [[f64; 2]; 2]) -> Vec<Vec<[f64; 2]>> {
    let mut crossings: Vec<Vec<f64>> = vec![vec![]; places.len()];
    for ring in rings {
        for (k, &p) in ring.iter().enumerate() {
            let q = ring[(k + 1) % ring.len()];
            let (a, b) = (p[0] * v[0] + p[1] * v[1], q[0] * v[0] + q[1] * v[1]);
            // Each end belongs to one side only, so that a row through a
            // corner of the outline crosses it once.
            let first = places.partition_point(|c| *c <= a.min(b));
            for row in first..places.partition_point(|c| *c <= a.max(b)) {
                let t = (places[row] - a) / (b - a);
                let at = [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])];
                crossings[row].push(at[0] * u[0] + at[1] * u[1]);
            }
        }
    }
    crossings
        .into_iter()
        .map(|mut row| {
            row.sort_by(f64::total_cmp);
            row.as_chunks::<2>().0.to_vec()
        })
        .collect()
}
/// The runs not cut yet. Rows with none left are passed over in one step.
struct Left {
    done: Vec<Vec<bool>>,
    open: Vec<usize>,
    /// For each row, a row no lower (one higher than it, no higher) with none
    /// of the rows between having a run left.
    up: Vec<usize>,
    down: Vec<usize>,
}
impl Left {
    fn of(runs: &[Vec<[f64; 2]>]) -> Self {
        let mut left = Self {
            done: runs.iter().map(|row| vec![false; row.len()]).collect(),
            open: runs.iter().map(Vec::len).collect(),
            up: (0..=runs.len()).collect(),
            down: (0..=runs.len()).collect(),
        };
        for row in 0..runs.len() {
            if left.open[row] == 0 {
                left.close(row);
            }
        }
        left
    }
    fn close(&mut self, row: usize) {
        self.up[row] = row + 1;
        self.down[row + 1] = row;
    }
    fn take(&mut self, row: usize, run: usize) {
        self.done[row][run] = true;
        self.open[row] -= 1;
        if self.open[row] == 0 {
            self.close(row);
        }
    }
    fn follow(to: &mut [usize], mut at: usize) -> usize {
        while to[at] != at {
            to[at] = to[to[at]];
            at = to[at];
        }
        at
    }
    /// The first row from `row` upwards with a run left.
    fn above(&mut self, row: usize) -> Option<usize> {
        let found = Self::follow(&mut self.up, row);
        (found < self.open.len()).then_some(found)
    }
    /// The last row under `row` with a run left.
    fn below(&mut self, row: usize) -> Option<usize> {
        Self::follow(&mut self.down, row).checked_sub(1)
    }
}
/// How many of the `runs` of rows at `places` are entered from above when the
/// ends of two are joined within `within` (`link_passes`): after each run the
/// nearest end in reach goes on, and where there is none the nearest of all is
/// entered anew.
/// With `in_order` the runs keep their order and direction.
fn entered(runs: &[Vec<[f64; 2]>], places: &[f64], within: f64, in_order: bool) -> usize {
    let gap =
        |a: (usize, f64), b: (usize, f64)| metallic::hypot(places[a.0] - places[b.0], a.1 - b.1);
    let all: Vec<(usize, usize)> = (0..runs.len())
        .flat_map(|row| (0..runs[row].len()).map(move |k| (row, k)))
        .collect();
    if in_order {
        return all.len().min(1)
            + all
                .windows(2)
                .filter(|w| {
                    let [(r, k), (s, l)] = [w[0], w[1]];
                    gap((r, runs[r][k][1]), (s, runs[s][l][0])) > within
                })
                .count();
    }
    let Some(&(row, k)) = all.first() else {
        return 0;
    };
    let mut left = Left::of(runs);
    left.take(row, k);
    let mut at = (row, runs[row][k][1]);
    let mut count = 1;
    for _ in 1..all.len() {
        // The nearest end of the runs left, going outwards from this row until
        // the rows themselves are farther: how far, whose, and which.
        let mut best: Option<(f64, usize, usize, usize)> = None;
        let (mut below, mut above) = (left.below(at.0 + 1), left.above(at.0 + 1));
        loop {
            let off =
                |s: Option<usize>| s.map_or(f64::INFINITY, |s| (places[s] - places[at.0]).abs());
            let (down, up) = (off(below), off(above));
            if down.min(up) >= best.map_or(f64::INFINITY, |b| b.0) {
                break;
            }
            let s = if down <= up {
                let s = below.expect("a row is there");
                below = left.below(s);
                s
            } else {
                let s = above.expect("a row is there");
                above = left.above(s + 1);
                s
            };
            for (l, run) in runs[s].iter().enumerate() {
                if left.done[s][l] {
                    continue;
                }
                for end in [0, 1] {
                    let d = gap(at, (s, run[end]));
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, s, l, end));
                    }
                }
            }
        }
        let (d, s, l, end) = best.expect("a run is left");
        count += usize::from(d > within);
        left.take(s, l);
        at = (s, runs[s][l][1 - end]);
    }
    count
}

/// Where the rows across `v` lie.
enum Rows {
    Even(f64),
    /// Their places along `v` (`slope_raster_coordinates`).
    Sloped(Vec<f64>),
}
impl Rows {
    /// How many rows there are to a millimetre at `p`.
    fn density(&self, p: [f64; 2], v: [f64; 2]) -> f64 {
        match self {
            Self::Even(pitch) => 1. / pitch,
            Self::Sloped(places) => {
                let at = p[0] * v[0] + p[1] * v[1];
                let i = places
                    .partition_point(|c| *c <= at)
                    .clamp(1, places.len() - 1);
                1. / (places[i] - places[i - 1])
            }
        }
    }
}

/// The unit vectors along the rows and across them, the way they step, for an
/// angle in tenths of a degree. `metallic`'s sine and cosine are the same
/// everywhere, and along X and Y nothing is rounded at all.
fn directions(tenths: usize) -> [[f64; 2]; 2] {
    match tenths {
        0 => [[1., 0.], [0., 1.]],
        RIGHT_ANGLE => [[0., 1.], [1., 0.]],
        _ => {
            let (sin, cos) = metallic::sincos(degrees(tenths).to_radians());
            [[cos, sin], [-sin, cos]]
        }
    }
}
fn degrees(tenths: usize) -> f64 {
    tenths as f64 / DEGREE as f64
}

/// Everything an angle's figures are worked out from.
struct Costs<'a> {
    region: Region<'a>,
    ground: Ground,
    facets: Vec<Facet>,
    /// Their area.
    area: f64,
    /// How long an entry and the lift out take.
    entry_seconds: f64,
}
/// One angle's figures, and whether the rows can be laid out.
#[derive(Clone, Debug, PartialEq)]
struct Cost {
    tenths: usize,
    seconds: f64,
    path: f64,
    rows: f64,
    entries: f64,
    /// The mean ridge, 0 where every angle keeps it.
    ridge: f64,
    stepover: Option<f64>,
    refused: Option<String>,
}
impl Costs<'_> {
    fn new<'a>(
        subject: &'a Subject<'a>,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Costs<'a>, String> {
        let op = subject.op;
        let region = Region::new(subject, cancel)?;
        let ground = ground(&region, work, cancel)?;
        let heights = crate::heights::Heights::resolve(
            op.clearance_z_mm,
            op.retract_z_mm,
            op.feed_z_mm,
            subject.spec.max_mm[2],
            16. * op.tolerance_mm,
        )?;
        let depth = (heights.feed - ground.edge_z).max(0.);
        let mut costs = Costs {
            region,
            ground,
            facets: vec![],
            area: 0.,
            entry_seconds: 60. * (depth / op.plunge_mm_min + depth / op.feed_mm_min),
        };
        // Rows spaced by the slope across them keep the ridge themselves.
        if !op.slope_aware_stepover && !costs.ground.cells.is_empty() {
            costs.facets = costs.facets(work, cancel)?;
            costs.area = costs.facets.iter().map(|f| f.area).sum();
        }
        Ok(costs)
    }
    /// The part's facets as far as the operation cuts them, in an order of
    /// their own: the sums over them do not depend on the mesh's.
    fn facets(
        &self,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Facet>, String> {
        let s = self.region.subject;
        let triangles = &s.mesh.triangles;
        crate::resources::check_memory(
            triangles.len() as u128 * std::mem::size_of::<Facet>() as u128 * 2,
            "parallel pass direction",
        )?;
        let [lo, hi] = self.region.bounds();
        let size = s
            .radius
            .max(((hi[0] - lo[0]) * (hi[1] - lo[1]) / CELLS).sqrt());
        let most = (PIECES / triangles.len()).max(1);
        let among = (triangles.len() / PIECES).max(1) as u64;
        const PART: usize = 256;
        let parts = spread(
            triangles.len().div_ceil(PART),
            s.workers,
            cancel,
            |k, stop| {
                let stop = || stop.is_cancelled();
                let mut look = self.region.look();
                let mut facets = vec![];
                let part = &triangles[k * PART..((k + 1) * PART).min(triangles.len())];
                for t in part.iter().filter(|t| drawn(t, among)) {
                    facets.extend(self.region.facet(t, size, most, &mut look, &stop)?);
                }
                Ok((facets, look.work))
            },
        )?;
        let mut facets = vec![];
        for (part, more) in parts {
            *work += more;
            facets.extend(part);
        }
        facets.sort_unstable_by(|a: &Facet, b: &Facet| {
            a.n[0]
                .total_cmp(&b.n[0])
                .then(a.n[1].total_cmp(&b.n[1]))
                .then(a.upright2.total_cmp(&b.upright2))
                .then(a.area.total_cmp(&b.area))
        });
        Ok(facets)
    }
    fn finish(&self, tenths: usize) -> Finish {
        let [u, _] = directions(tenths);
        Finish::of(
            &self.facets,
            self.area,
            u,
            self.region.subject.op.stepover_mm,
        )
    }
    /// The figures of rows at an angle, for the mean ridge `least`.
    fn at(&self, tenths: usize, least: f64, cancel: &impl CancelSignal) -> Result<Cost, String> {
        let s = self.region.subject;
        let op = s.op;
        let [u, v] = directions(tenths);
        let step = op.stepover_mm;
        let finish = self.finish(tenths);
        let mut cost = Cost {
            tenths,
            seconds: f64::INFINITY,
            path: 0.,
            rows: 0.,
            entries: 0.,
            ridge: finish.mean(step),
            stepover: None,
            refused: None,
        };
        let across = [
            [s.spec.min_mm[0], s.spec.min_mm[1]],
            [s.spec.max_mm[0], s.spec.min_mm[1]],
            [s.spec.min_mm[0], s.spec.max_mm[1]],
            [s.spec.max_mm[0], s.spec.max_mm[1]],
        ]
        .map(|k| k[0] * v[0] + k[1] * v[1]);
        let low = across.into_iter().fold(f64::INFINITY, f64::min) - s.radius;
        let high = across.into_iter().fold(f64::NEG_INFINITY, f64::max) + s.radius;
        let rows = if op.slope_aware_stepover {
            match slope_raster_coordinates(
                s.mesh,
                v,
                low,
                high,
                step,
                s.inflated,
                16. * op.tolerance_mm,
                cancel,
            ) {
                Ok(places) => Rows::Sloped(places),
                Err(why) if why == ROWS_TOO_CLOSE => {
                    cost.refused = Some(why);
                    return Ok(cost);
                }
                Err(why) => return Err(why),
            }
        } else {
            let even = finish.stepover(least, step);
            cost.stepover = Some(even);
            Rows::Even(even)
        };
        let pitch = match rows {
            Rows::Even(pitch) => pitch,
            Rows::Sloped(_) => step,
        };
        // How far rows are linked (`prepare_inner_depth`).
        let link = match op.link_within_mm {
            None if op.one_way => None,
            None => Some(default_link_mm(pitch, s.radius)),
            Some(within) => (within > 0.).then_some(within),
        };
        for cell in &self.ground.cells {
            cost.path += cell.path(u) * rows.density(cell.at, v);
        }
        for ring in &self.ground.rings {
            for (k, &p) in ring.iter().enumerate() {
                let q = ring[(k + 1) % ring.len()];
                let across = ((q[0] - p[0]) * v[0] + (q[1] - p[1]) * v[1]).abs();
                let middle = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
                cost.rows += across * rows.density(middle, v) / 2.;
            }
        }
        cost.entries = match link {
            None => cost.rows,
            Some(within) => {
                let places = match &rows {
                    Rows::Sloped(places) => places.clone(),
                    // As the plan lays them (`prepare_inner_depth`).
                    Rows::Even(pitch) => {
                        let n = ((high - low) / pitch).ceil().max(1.) as usize;
                        (0..=n)
                            .map(|k| low + (high - low) * (k as f64 / n as f64))
                            .collect()
                    }
                };
                // An end is placed to a part in a million of the way.
                let within = within * (1. + 1e-6);
                let mut runs = runs(&self.ground.rings, &places, [u, v]);
                self.region.sampled(&mut runs, &places, [u, v]);
                entered(&runs, &places, within, op.one_way) as f64
            }
        };
        cost.entries = cost.entries.min(cost.rows.max(1.)).max(1.);
        cost.seconds = 60. * cost.path / op.feed_mm_min + cost.entries * self.entry_seconds;
        Ok(cost)
    }
    /// The figures at each of the angles, on every core.
    fn all(
        &self,
        angles: &[usize],
        least: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Cost>, String> {
        let s = self.region.subject;
        let mut workers = s.workers;
        if s.op.slope_aware_stepover {
            // Each worker sorts the facets for itself (`slope_raster_coordinates`).
            let each = s.mesh.triangles.len() as u128 * 80;
            while workers > 1
                && crate::resources::check_memory(each * workers as u128, "parallel slope spans")
                    .is_err()
            {
                workers /= 2;
            }
        }
        spread(angles.len(), workers, cancel, |k, stop| {
            self.at(angles[k], least, &|| stop.is_cancelled())
        })
    }
}

/// The least places of a figure round the half turn (no lower one beside
/// them), the lowest `LOOK_AGAIN` of them. `figures`: one for each degree.
fn hollows(figures: &[f64]) -> Vec<usize> {
    let n = figures.len();
    let mut found: Vec<usize> = (0..n)
        .filter(|&i| figures[i] < figures[(i + n - 1) % n] && figures[i] <= figures[(i + 1) % n])
        .collect();
    found.sort_by(|&a, &b| figures[a].total_cmp(&figures[b]).then(a.cmp(&b)));
    found.truncate(LOOK_AGAIN);
    found
}

/// Why an angle was taken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reason {
    Time,
    Rows,
    Ridge,
    Axis,
}
/// The one to take of `costs`, and what settled it (`TOLD_APART`). None:
/// none of them can be laid out.
fn settle(costs: &[Cost]) -> Option<(&Cost, Reason)> {
    let least = |of: &[&Cost], figure: fn(&Cost) -> f64| {
        of.iter().map(|c| figure(c)).fold(f64::INFINITY, f64::min)
    };
    let mut left: Vec<&Cost> = costs.iter().filter(|c| c.seconds.is_finite()).collect();
    let mut reason = Reason::Time;
    let time = least(&left, |c| c.seconds);
    left.retain(|c| c.seconds <= time * (1. + TOLD_APART));
    // One row more or less is what laying whole rows out may add.
    let rows = least(&left, |c| c.rows);
    let before = left.len();
    left.retain(|c| c.rows <= rows * (1. + TOLD_APART) + 1.);
    if left.len() < before {
        reason = Reason::Rows;
    }
    let ridge = least(&left, |c| c.ridge);
    let before = left.len();
    left.retain(|c| c.ridge <= ridge * (1. + TOLD_APART));
    if left.len() < before {
        reason = Reason::Ridge;
    }
    let axis = [0, RIGHT_ANGLE]
        .into_iter()
        .find_map(|axis| left.iter().find(|c| c.tenths == axis));
    if let Some(&axis) = axis {
        return Some((axis, if left.len() > 1 { Reason::Axis } else { reason }));
    }
    // Of what is left none is told from the best of any figure: the one that
    // loses least in time and rows together.
    left.into_iter()
        .min_by(|a, b| {
            (a.seconds * a.rows)
                .total_cmp(&(b.seconds * b.rows))
                .then(a.tenths.cmp(&b.tenths))
        })
        .map(|c| (c, reason))
}

/// The angle for the operation's rows, one of `HALF_TURN` tenths of a degree.
/// The same for the same operation, part and stock whatever the order of the
/// part's facets and the number of cores.
pub(super) fn choose(
    subject: &Subject,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<PassDirection, String> {
    #[cfg(feature = "profile-planning")]
    let _profile = crate::planning_profile::span("finishing.direction");
    let costs = Costs::new(subject, work, cancel)?;
    if costs.ground.cells.is_empty() {
        // The plan says what is wrong with an operation that cuts nothing.
        return Ok(PassDirection {
            angle_deg: 0.,
            reason: "nothing is cut within the operation's limits".into(),
            area_mm2: 0.,
            angles_compared: 0,
            candidates: vec![],
        });
    }
    let first: Vec<usize> = if subject.axes_only {
        vec![0, RIGHT_ANGLE]
    } else {
        (0..HALF_TURN).step_by(DEGREE).collect()
    };
    let step = subject.op.stepover_mm;
    let least = first
        .iter()
        .map(|&tenths| costs.finish(tenths).mean(step))
        .fold(f64::INFINITY, f64::min);
    let mut all = costs.all(&first, least, cancel)?;
    let mut between = BTreeSet::from([0, RIGHT_ANGLE]);
    if !subject.axes_only {
        // The choice is between the axes and the angles that are best of
        // those beside them, for time or for rows, each placed to a tenth.
        let time: fn(&Cost) -> f64 = |c| c.seconds;
        let rows: fn(&Cost) -> f64 = |c| {
            if c.seconds.is_finite() {
                c.rows
            } else {
                f64::INFINITY
            }
        };
        let wanted: Vec<_> = [time, rows]
            .into_iter()
            .flat_map(|figure| {
                let figures: Vec<f64> = all.iter().map(figure).collect();
                hollows(&figures)
                    .into_iter()
                    .map(move |degree| (degree, figure))
            })
            .collect();
        let beside = |degree: usize| {
            (1..2 * DEGREE)
                .filter(|k| *k != DEGREE)
                .map(move |k| (degree * DEGREE + HALF_TURN + k - DEGREE) % HALF_TURN)
        };
        let second: Vec<usize> = wanted
            .iter()
            .flat_map(|(degree, _)| beside(*degree))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let closer = costs.all(&second, least, cancel)?;
        for (degree, figure) in wanted {
            let whole = &all[degree];
            let tenth = beside(degree)
                .map(|t| &closer[second.binary_search(&t).unwrap()])
                .min_by(|a, b| {
                    figure(a)
                        .total_cmp(&figure(b))
                        .then(a.tenths.cmp(&b.tenths))
                })
                .unwrap();
            let better = figure(tenth) * (1. + WORTH_A_TENTH) < figure(whole);
            between.insert(if better { tenth } else { whole }.tenths);
        }
        all.extend(closer);
        all.sort_by_key(|c| c.tenths);
    }
    let candidates: Vec<Cost> = all
        .iter()
        .filter(|c| between.contains(&c.tenths))
        .cloned()
        .collect();
    let Some((chosen, reason)) = settle(&candidates) else {
        // Every direction is too steep across its rows somewhere.
        return Err(ROWS_TOO_CLOSE.into());
    };
    let figures = |c: &Cost| DirectionFigures {
        angle_deg: degrees(c.tenths),
        seconds: c.seconds.is_finite().then_some(c.seconds),
        path_mm: c.path,
        rows: c.rows,
        entries: c.entries,
        mean_ridge_mm: c.stepover.map(|_| c.ridge),
        equal_finish_stepover_mm: c.stepover,
        refused: c.refused.clone(),
    };
    let percent = TOLD_APART * 100.;
    let mut said = match reason {
        Reason::Time => {
            format!("the least time at the same finish, to {percent}%, and rows")
        }
        Reason::Rows => {
            format!("the fewest rows of the angles within {percent}% of the least time")
        }
        Reason::Ridge => format!(
            "the lowest ridge of the angles within {percent}% of the least time and of the fewest rows"
        ),
        Reason::Axis => format!(
            "along an axis: within {percent}% of the best angle in time, then in rows, then in ridge"
        ),
    };
    if subject.axes_only {
        said += "; between X and Y, as fit_arcs fits rows along an axis only";
    }
    Ok(PassDirection {
        angle_deg: degrees(chosen.tenths),
        reason: said,
        area_mm2: costs.ground.area,
        angles_compared: all.len(),
        candidates: all
            .iter()
            .filter(|c| c.tenths % (15 * DEGREE) == 0 || between.contains(&c.tenths))
            .map(figures)
            .collect(),
    })
}

#[cfg(test)]
mod tests;
