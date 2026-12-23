//! What a pass keeps under rest, slope and machining limits, sample by sample
//! (#39). Every sample is judged on its own, so the samples are shared out
//! among the cores and the passes are then divided by what was found, in order
//! (`filter_runs_by`).
use super::ahead::spread;
use super::cutting::{FlatContact, LIFT_RUN, Scratch};
use super::*;

/// Why a sample is left out (`skipped`): the stock there is within the rest
/// threshold, the contact is outside the slope limits, or the cutter is outside
/// the machining limits.
pub(super) const REST: usize = 0;
pub(super) const SLOPE: usize = 1;
pub(super) const LIMITS: usize = 2;

/// Samples judged by one worker at a time. A multiple of `LIFT_RUN`, after
/// which the facet to look near is forgotten.
const PART: usize = 8 * LIFT_RUN;
/// Samples taken up at once: past this many a batch is judged before the next
/// passes are sampled, so that only the reasons (a byte each) are kept for all.
/// Not a number that depends on the cores: what is looked at does not either.
const BATCH: usize = 256 * PART;

/// The limits of a pattern's passes. Shared between threads.
pub(super) struct Sieve<'a> {
    pub(super) surface: &'a PreparedSurface,
    pub(super) flat: Option<&'a FlatContact>,
    /// The rest map and its threshold.
    pub(super) rest: Option<(&'a RestMap, f64)>,
    /// Contact angles kept, radians.
    pub(super) slopes: Option<(f64, f64)>,
    pub(super) limits: Option<&'a crate::limits::PreparedLimits>,
    pub(super) contain_by: ContainBy,
    pub(super) radius: f64,
    /// The cutter's corner radius (a ball's radius).
    pub(super) corner: f64,
    pub(super) inflated: f64,
    pub(super) spacing: f64,
}
/// Reasons found for the samples of some passes, in order, and the refusal the
/// sample after the last of them met.
struct Judged {
    reasons: Vec<Option<u8>>,
    refusal: Option<String>,
}
impl Sieve<'_> {
    /// The limits' margin at a sample: avoid areas for the whole cutter; the
    /// containment for the cutter, the tool centre or the contact point
    /// (`contain_by`).
    fn margin(
        &self,
        l: &crate::limits::PreparedLimits,
        p: [f64; 2],
        contact: [f64; 2],
        tip: f64,
    ) -> Result<f64, String> {
        match self.contain_by {
            ContainBy::Cutter => l.margin(p, tip, true),
            ContainBy::Center => Ok(l.avoid_margin(p, tip)?.min(l.contain_point_margin(p)?)),
            ContainBy::Contact => Ok(l
                .avoid_margin(p, tip)?
                .min(l.contain_point_margin(contact)?)),
        }
    }
    /// Why the sample at `p` is left out, or None. `slope`: false for the
    /// passes along the slope limit itself. `near`: the facet the ball last
    /// rested on (`PreparedSurface::contact_near`).
    pub(super) fn reason(
        &self,
        p: [f64; 2],
        slope: bool,
        near: &mut Option<usize>,
        scratch: &Scratch,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Option<usize>, String> {
        let engaged = |tip: f64| {
            self.rest.is_none_or(|(map, threshold)| {
                map.engaged(p, tip, self.radius, self.corner, threshold)
            })
        };
        if let Some(f) = self.flat {
            let tip = f.tip(p, scratch);
            if !engaged(tip) {
                return Ok(Some(REST));
            }
            return self.limits.map_or(Ok(None), |l| {
                self.margin(l, p, p, tip - self.spacing)
                    .map(|m| (m < self.spacing / 2.).then_some(LIMITS))
            });
        }
        let here = self
            .surface
            .contact_near(p, self.inflated, *near, work, cancel)?;
        *near = here.facet().or(*near);
        if !engaged(here.center_z - self.radius) {
            return Ok(Some(REST));
        }
        if let (Some((lo, hi)), true) = (self.slopes, slope) {
            let guard_angle = 1e-9;
            let angle = here.contact_angle(self.inflated);
            if angle < lo - guard_angle || angle > hi + guard_angle {
                return Ok(Some(SLOPE));
            }
        }
        // The cutter disk here, and to the next sample (half a spacing either
        // way), is inside the limits; its tip may dip up to a spacing lower
        // between samples.
        if let Some(l) = self.limits {
            let tip = here.center_z - self.radius - self.spacing;
            if self.margin(l, p, here.contact_xy(p), tip)? < self.spacing / 2. {
                return Ok(Some(LIMITS));
            }
        }
        Ok(None)
    }
    /// The runs of `passes` within the limits, and what was left out for each
    /// reason.
    pub(super) fn sift(
        &self,
        passes: Vec<Pass>,
        slope: bool,
        workers: usize,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<FilteredRuns<3>, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.sift");
        sampling_memory(&passes, self.spacing)?;
        let mut judged = Judged {
            reasons: vec![],
            refusal: None,
        };
        let mut samples: Vec<[f64; 2]> = vec![];
        for (i, pass) in passes.iter().enumerate() {
            each_sample(pass, self.spacing, |p, _| {
                samples.push(p);
                Ok(())
            })?;
            if samples.len() < BATCH && i + 1 < passes.len() {
                continue;
            }
            let parts = spread(samples.len().div_ceil(PART), workers, cancel, |k, stop| {
                let end = ((k + 1) * PART).min(samples.len());
                self.judge(&samples[k * PART..end], slope, stop)
            })?;
            samples.clear();
            for (part, more) in parts {
                *work += more;
                judged.reasons.extend(part.reasons);
                if part.refusal.is_some() {
                    judged.refusal = part.refusal;
                    break;
                }
            }
            if judged.refusal.is_some() {
                break;
            }
        }
        // The samples come in the same order here, so the refusal comes at the
        // sample that met it.
        let mut reasons = judged.reasons.into_iter();
        filter_runs_by::<3>(passes, self.spacing, |_| match reasons.next() {
            Some(reason) => Ok(reason.map(usize::from)),
            None => Err(judged
                .refusal
                .take()
                .unwrap_or_else(|| "a pass has more samples than were judged".into())),
        })
    }
    fn judge(
        &self,
        samples: &[[f64; 2]],
        slope: bool,
        stop: &dyn CancelSignal,
    ) -> Result<(Judged, SurfaceWork), String> {
        let stop = || stop.is_cancelled();
        let scratch = self.flat.map_or_else(Scratch::default, |f| f.scratch());
        let mut work = SurfaceWork::default();
        let mut judged = Judged {
            reasons: Vec::with_capacity(samples.len()),
            refusal: None,
        };
        for run in samples.chunks(LIFT_RUN) {
            let mut near = None;
            for p in run {
                match self.reason(*p, slope, &mut near, &scratch, &mut work, &stop) {
                    Ok(reason) => judged.reasons.push(reason.map(|why| why as u8)),
                    Err(e) if stop() => return Err(e),
                    Err(e) => {
                        judged.refusal = Some(e);
                        return Ok((judged, work));
                    }
                }
            }
        }
        Ok((judged, work))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        limits::{AvoidArea, Limits, PreparedLimits},
        planar::{Boundary, Component, PlanarRegion},
    };

    fn square(low: f64, high: f64) -> PlanarRegion {
        let vertices = vec![
            [low, low, 0.],
            [high, low, 0.],
            [high, high, 0.],
            [low, high, 0.],
        ];
        PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "square".into(),
            boundary_error_mm: 0.,
            source: serde_json::Value::Null,
            components: vec![Component {
                outer: Boundary { vertices },
                holes: vec![],
            }],
        }
    }

    /// The runs and what is left out, against the rule put sample by sample
    /// with every contact looked for from nothing: a sample is kept where the
    /// contact angle is within 5 to 40 degrees, the contact (or the centre, or
    /// the cutter) is a half spacing inside a 30 mm square and the cutter a
    /// half spacing outside a 6 mm one standing to Z12.
    #[test]
    fn shared_out_samples_are_left_out_for_the_reasons_the_rule_gives() {
        let never = || false;
        let height = |x: f64, y: f64| {
            let (sx, _) = metallic::sincos(x / 5.);
            let (_, cy) = metallic::sincos(y / 7.);
            6. + 3. * sx * cy
        };
        let mut triangles = vec![];
        for j in 0..40 {
            for i in 0..40 {
                let [a, b, c, d] = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
                    .map(|(i, j)| [i as f64, j as f64, height(i as f64, j as f64)]);
                triangles.extend([[a, b, c], [a, c, d]]);
            }
        }
        let surface = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: triangles.into(),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        }
        .prepare(0., 1e-5, &never)
        .unwrap();
        let limits = Limits {
            contain: Some(square(5., 35.)),
            avoid: vec![AvoidArea {
                region: square(17., 23.),
                top_z_mm: 12.,
            }],
        };
        let (radius, inflated, spacing) = (3., 3.005, 0.4);
        let limits = PreparedLimits::new(&limits, radius, 1e-5).unwrap();
        let slopes = (5f64.to_radians(), 40f64.to_radians());
        // 25 rows of 40 mm: 2,525 samples, ten parts.
        let passes: Vec<Pass> = (0..25)
            .map(|j| {
                let y = 1. + 1.55 * j as f64;
                vec![[0., y], [40., y]]
            })
            .collect();
        for contain_by in [ContainBy::Cutter, ContainBy::Center, ContainBy::Contact] {
            for slope in [true, false] {
                let sieve = Sieve {
                    surface: &surface,
                    flat: None,
                    rest: None,
                    slopes: Some(slopes),
                    limits: Some(&limits),
                    contain_by,
                    radius,
                    corner: radius,
                    inflated,
                    spacing,
                };
                let (runs, left) = filter_runs_by::<3>(passes.clone(), spacing, |p| {
                    let here = surface.contact(p, inflated, &mut SurfaceWork::default(), &never)?;
                    let angle = here.contact_angle(inflated);
                    if slope && !(slopes.0 - 1e-9..=slopes.1 + 1e-9).contains(&angle) {
                        return Ok(Some(SLOPE));
                    }
                    let tip = here.center_z - radius - spacing;
                    let avoid = limits.avoid_margin(p, tip)?;
                    let inside = match contain_by {
                        ContainBy::Cutter => limits.margin(p, tip, true)?,
                        ContainBy::Center => limits.contain_point_margin(p)?,
                        ContainBy::Contact => limits.contain_point_margin(here.contact_xy(p))?,
                    };
                    Ok((avoid.min(inside) < spacing / 2.).then_some(LIMITS))
                })
                .unwrap();
                assert!(runs.len() > 10 && left[LIMITS].stretches > 10, "{left:?}");
                assert_eq!(left[SLOPE].stretches > 10, slope, "{left:?}");
                let mut works = vec![];
                for workers in [1, 2, 5] {
                    let mut work = SurfaceWork::default();
                    let found = sieve
                        .sift(passes.clone(), slope, workers, &mut work, &never)
                        .unwrap();
                    assert_eq!(found, (runs.clone(), left), "{contain_by:?} on {workers}");
                    works.push(serde_json::to_string(&work).unwrap());
                }
                assert_eq!(works[0], works[1]);
                assert_eq!(works[0], works[2]);
                let error = sieve
                    .sift(
                        passes.clone(),
                        slope,
                        3,
                        &mut SurfaceWork::default(),
                        &|| true,
                    )
                    .unwrap_err();
                assert!(error.contains("parallel planning cancelled"), "{error}");
            }
        }
    }
}
