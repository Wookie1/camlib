//! Power and feed per feature of a thermal cut, within what the head's
//! owner declares it is run at.
//!
//! A sheet holds more than one kind of cut: outlines, small holes, etched
//! slots cut at less power. Each named loop is cut at the power and feed
//! declared for it, both stated, never derived; every other loop runs at the
//! operation's own. What a head can be run at is its owner's declaration too
//! (`HeadLimits`): a source has a least power it stays lit at, and a table a
//! feed it follows. Nothing here knows a value for either.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// The powers and feeds a beam head is run at, as its owner declares them:
/// (least, most).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeadLimits {
    pub power_percent: [f64; 2],
    pub feed_mm_min: [f64; 2],
}

/// One loop of the parts: a hole of a part, or (without `hole`) its outline.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoopRef {
    pub part: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hole: Option<usize>,
}

/// Loops cut at their own power and feed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CutFeature {
    pub loops: Vec<LoopRef>,
    pub power_percent: f64,
    pub feed_mm_min: f64,
}

/// A value as an operator reads it: to 0.001, no trailing zeros.
fn words(value: f64) -> String {
    format!("{}", (value * 1000.).round() / 1000.)
}

/// Inside (least, most), a rounding of the product that gave the value
/// allowed for.
fn within(value: f64, [least, most]: [f64; 2]) -> bool {
    value.is_finite() && value >= least * (1. - 1e-12) && value <= most * (1. + 1e-12)
}

impl HeadLimits {
    pub(crate) fn validate(&self) -> Result<(), String> {
        let ordered = |[least, most]: [f64; 2]| {
            least.is_finite() && most.is_finite() && least > 0. && least <= most
        };
        if !ordered(self.power_percent) || self.power_percent[1] > 100. {
            return Err(format!(
                "the head's declared power range {:?} must be (least, most) with 0 < least <= most <= 100 percent (LaserHead power_range_percent)",
                self.power_percent
            ));
        }
        if !ordered(self.feed_mm_min) {
            return Err(format!(
                "the head's declared feed range {:?} must be (least, most) with 0 < least <= most mm/min (LaserHead feed_range_mm_min)",
                self.feed_mm_min
            ));
        }
        Ok(())
    }
    pub(crate) fn power(&self, what: &str, value: f64) -> Result<(), String> {
        if within(value, self.power_percent) {
            return Ok(());
        }
        Err(format!(
            "{what} power {} % is outside the head's declared limits, {} to {} % (LaserHead power_range_percent): choose a power inside them",
            words(value),
            words(self.power_percent[0]),
            words(self.power_percent[1])
        ))
    }
    pub(crate) fn feed(&self, what: &str, value: f64) -> Result<(), String> {
        if within(value, self.feed_mm_min) {
            return Ok(());
        }
        Err(format!(
            "{what} feed {} mm/min is outside the head's declared limits, {} to {} mm/min (LaserHead feed_range_mm_min): choose a feed inside them",
            words(value),
            words(self.feed_mm_min[0]),
            words(self.feed_mm_min[1])
        ))
    }
}

/// The head's limits, which `option` needs declared.
pub(crate) fn required(limits: Option<&HeadLimits>, option: &str) -> Result<HeadLimits, String> {
    limits.copied().ok_or_else(|| {
        format!(
            "{option} needs the limits the head is run at, and this tool declares none: LaserHead(power_range_percent=(least, most), feed_range_mm_min=(least, most))"
        )
    })
}

/// The power and feed a loop is cut at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Setting {
    pub power_percent: f64,
    pub feed_mm_min: f64,
}

/// The settings of every loop: the operation's, and those declared per
/// feature.
pub(crate) struct Settings {
    cut: Setting,
    features: Vec<Setting>,
    named: BTreeMap<LoopRef, usize>,
}

impl Settings {
    /// `holes`: how many holes each part has.
    pub(crate) fn new(
        cut: Setting,
        features: &[CutFeature],
        holes: &[usize],
        limits: Option<&HeadLimits>,
    ) -> Result<Self, String> {
        let mut named = BTreeMap::new();
        for (k, feature) in features.iter().enumerate() {
            let head = required(limits, "features")?;
            head.power(&format!("features[{k}]:"), feature.power_percent)?;
            head.feed(&format!("features[{k}]:"), feature.feed_mm_min)?;
            if feature.loops.is_empty() {
                return Err(format!(
                    "features[{k}] names no loops: give the loops it applies to, (part, hole) or (part, None) for a part's outline"
                ));
            }
            for l in &feature.loops {
                let name = l.hole.map_or(format!("part {} outline", l.part), |h| {
                    format!("part {} hole {h}", l.part)
                });
                if holes
                    .get(l.part)
                    .is_none_or(|n| l.hole.is_some_and(|h| h >= *n))
                {
                    return Err(format!(
                        "features[{k}] names {name}, which the parts do not have"
                    ));
                }
                if let Some(other) = named.insert(*l, k) {
                    return Err(format!(
                        "{name} is named twice, in features[{other}] and features[{k}]: a loop has one power and feed"
                    ));
                }
            }
        }
        Ok(Self {
            cut,
            features: features
                .iter()
                .map(|f| Setting {
                    power_percent: f.power_percent,
                    feed_mm_min: f.feed_mm_min,
                })
                .collect(),
            named,
        })
    }
    /// What is declared for this loop, if it is named in a feature.
    pub(crate) fn declared(&self, part: usize, hole: Option<usize>) -> Option<Setting> {
        self.named
            .get(&LoopRef { part, hole })
            .map(|k| self.features[*k])
    }
    pub(crate) fn of(&self, part: usize, hole: Option<usize>) -> Setting {
        self.declared(part, hole).unwrap_or(self.cut)
    }
    /// Every setting in use, named for refusals.
    pub(crate) fn all(&self) -> Vec<(String, Setting)> {
        std::iter::once(("the cut".to_string(), self.cut))
            .chain(
                self.features
                    .iter()
                    .enumerate()
                    .map(|(k, s)| (format!("features[{k}]"), *s)),
            )
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HEAD: HeadLimits = HeadLimits {
        power_percent: [10., 90.],
        feed_mm_min: [200., 6000.],
    };
    fn feature(loops: &[(usize, Option<usize>)], power: f64, feed: f64) -> CutFeature {
        CutFeature {
            loops: loops
                .iter()
                .map(|&(part, hole)| LoopRef { part, hole })
                .collect(),
            power_percent: power,
            feed_mm_min: feed,
        }
    }
    fn settings(features: &[CutFeature], head: Option<&HeadLimits>) -> Result<Settings, String> {
        let cut = Setting {
            power_percent: 80.,
            feed_mm_min: 3000.,
        };
        Settings::new(cut, features, &[2, 0], head)
    }

    #[test]
    fn a_named_loop_has_its_own_setting_and_the_others_the_cuts() {
        let named = [feature(&[(0, Some(1)), (1, None)], 40., 1500.)];
        let s = settings(&named, Some(&HEAD)).unwrap();
        for (part, hole, power, feed) in [
            (0, None, 80., 3000.),
            (0, Some(0), 80., 3000.),
            (0, Some(1), 40., 1500.),
            (1, None, 40., 1500.),
        ] {
            let got = s.of(part, hole);
            assert_eq!((got.power_percent, got.feed_mm_min), (power, feed));
        }
        assert!(s.declared(0, None).is_none());
        assert_eq!(s.all().len(), 2);
    }

    #[test]
    fn what_is_outside_the_head_or_the_parts_is_refused_by_name() {
        let e = |features: &[CutFeature], head: Option<&HeadLimits>| {
            settings(features, head).err().unwrap()
        };
        let hole = [(0, Some(0))];
        // The limits themselves are inside.
        assert!(settings(&[feature(&hole, 10., 6000.)], Some(&HEAD)).is_ok());
        assert!(settings(&[feature(&hole, 90., 200.)], Some(&HEAD)).is_ok());
        let error = e(&[feature(&hole, 9.9, 1500.)], Some(&HEAD));
        assert!(error.contains("features[0]: power 9.9 %") && error.contains("10 to 90 %"));
        let error = e(&[feature(&hole, 40., 6000.5)], Some(&HEAD));
        assert!(error.contains("feed 6000.5 mm/min") && error.contains("200 to 6000 mm/min"));
        assert!(e(&[feature(&hole, f64::NAN, 1500.)], Some(&HEAD)).contains("power"));
        assert!(e(&[feature(&hole, 40., 1500.)], None).contains("power_range_percent"));
        assert!(e(&[feature(&[], 40., 1500.)], Some(&HEAD)).contains("names no loops"));
        assert!(e(&[feature(&[(0, Some(2))], 40., 1500.)], Some(&HEAD)).contains("part 0 hole 2"));
        assert!(e(&[feature(&[(2, None)], 40., 1500.)], Some(&HEAD)).contains("part 2 outline"));
        let twice = [feature(&hole, 40., 1500.), feature(&hole, 50., 1500.)];
        assert!(e(&twice, Some(&HEAD)).contains("features[0] and features[1]"));
        for (power_percent, feed_mm_min) in [
            ([0., 90.], HEAD.feed_mm_min),
            ([10., 101.], HEAD.feed_mm_min),
            ([50., 40.], HEAD.feed_mm_min),
            (HEAD.power_percent, [500., f64::INFINITY]),
        ] {
            let bad = HeadLimits {
                power_percent,
                feed_mm_min,
            };
            assert!(bad.validate().is_err(), "{bad:?}");
        }
        assert!(HEAD.validate().is_ok());
    }
}
