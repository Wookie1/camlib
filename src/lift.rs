//! Straight-up lifts out of a cut (#430, #441).
//!
//! With `rapid_retracts`, the stream turns a planned straight-up retract into
//! a rapid only when the whole-cell stock bounds alone show it clear
//! (`StreamManifest::retract_policy`, #430). Beside stock the cutter has just
//! cut, they do not: the cells along a wall keep the wall's height, so the
//! whole lift stayed at feed, up to the feed height.
//!
//! A planner that leaves a cut straight up therefore splits that retract
//! (#441). It feeds only until the tool's lowest point is at the highest
//! whole-cell bound within reach of any part of the tool, and lifts from
//! there to where the retract was planned to end. That second retract starts
//! above every cell within reach, so the run's retract policy makes it a
//! rapid, and the machine check decides it by its floor rule
//! (`machine::Session::floor_rise`, #412). No check changes.
//!
//! A tool that leans, or that goes round a part, leaves along its own axis,
//! where the stock is no height field and has no whole-cell bounds. The rays
//! of its tri-dexel stock decide there (`out_along_tool`), and the run splits
//! the retract as it is handed out (`StreamProducer::leave_along_tool`).
use crate::{
    motion::{Curve, Motion, MoveKind, Vec3},
    stock::Stock,
    tool::ToolAssembly,
};

/// How a run's straight-up retracts of one tool are judged and split.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Lifts {
    tool: String,
    /// Per tool section (`verification::parts`): its widest radius and the
    /// height of its lowest point above the tip.
    sections: Vec<(f64, f64)>,
    /// The run's sweep tolerance (`SweepOptions.tolerance_mm`).
    tolerance_mm: f64,
    /// The stock is cut from other sides too, so it is no height field and
    /// no cut history proves a column empty: the bounds alone decide.
    bounds_only: bool,
}

impl Lifts {
    /// None for a tool that does not prepare: no section proves anything,
    /// so its retracts stay at feed, as planned.
    pub(crate) fn new(tool: &ToolAssembly, tolerance_mm: f64) -> Option<Self> {
        let prepared = tool.prepare().ok()?;
        let parts = crate::verification::parts(&prepared).ok()?;
        Some(Self {
            tool: tool.id.clone(),
            sections: parts
                .iter()
                .map(|p| (p.radius.max_over(p.min, p.max), p.min))
                .collect(),
            tolerance_mm,
            bounds_only: false,
        })
    }
    /// For a setup on a job's shared stock (`crate::indexed`), whose whole-
    /// cell bounds are all there is to go by. The split loses nothing by it:
    /// the fed part is the retract as planned, and the rest starts above
    /// every cell within reach, which needs no history.
    pub(crate) fn by_bounds_only(mut self) -> Self {
        self.bounds_only = true;
        self
    }
    /// "Within reach" of a section: its widest radius plus 32 sweep
    /// tolerances (#430's rule, unchanged).
    fn reach_guard(&self) -> f64 {
        32. * self.tolerance_mm
    }
    /// Whether the whole-cell bounds alone show a straight-up lift of the
    /// tool from `start` clear (#430): no cell within reach of a section
    /// stands more than one sweep tolerance above that section's lowest
    /// point. One tolerance is the guard a cell cut flat at the tip's height
    /// keeps (`Stock::preview_sweep`: `upper = z + guard`).
    pub(crate) fn bounds_clear(&self, stock: &Stock, start: Vec3) -> bool {
        stock.bounds_below_tool(&self.sections, start, self.reach_guard(), self.tolerance_mm)
    }
    /// Where a straight-up retract of this tool from `start`, planned to end
    /// at `end_z`, stops feeding (#441). None: the retract stays whole.
    ///
    /// It is split only when the run's retract policy would keep the whole
    /// lift at feed for the bounds alone: the cut history proves the column
    /// above the tool empty (`Stock::departs_clear`), but a cell within reach
    /// stands above the tool. It then feeds until the tool's lowest point is
    /// at the highest whole-cell bound within reach of any section.
    ///
    /// The stop has no margin of its own above that bound, and needs none:
    /// - A whole-cell upper bound bounds all the material in its cell from
    ///   above, and for a floor the cutter cut it already includes the sweep
    ///   guard (`Stock::preview_sweep`: `upper = z + guard`). No material
    ///   within reach stands above the stop, so the tool there touches none.
    /// - Both rules that judge the next lift accept a cell up to one sweep
    ///   tolerance above the tool's lowest point: the retract policy
    ///   (`bounds_clear`) and the machine check's floor rule, which skips
    ///   cells at or below the tool's lowest point plus that guard
    ///   (`machine::Session::floor_rise`, whose `floor_guard_mm` is the
    ///   run's sweep tolerance). The tolerance is to spare for rounding.
    /// - The work error needs no height of its own: the floor rule decides a
    ///   cell at or below that level for a straight lift whatever the error,
    ///   because the lift only raises the tool from where the fed move left
    ///   it, and the machine check decides that fed move as it does any feed.
    /// - The stock cell resolution is in the bound already: a cell bounds its
    ///   whole box, and "within reach" is measured to the box.
    ///
    /// Reach is measured from every section, the holder's included, but
    /// height from the tool's lowest point: the whole tool then stands above
    /// every cell any part of it reaches, and the floor rule skips each one.
    /// A stop measured section by section would leave a shank or holder
    /// section on the bound, where the machine check boxes it, grown by the
    /// work error, and cannot decide it.
    pub(crate) fn stop(&self, stock: &Stock, start: Vec3, end_z: f64) -> Option<f64> {
        if end_z.partial_cmp(&start[2]) != Some(std::cmp::Ordering::Greater)
            || !(self.bounds_only || stock.departs_clear(&self.tool, start))
            || self.bounds_clear(stock, start)
        {
            return None;
        }
        let highest =
            stock.highest_bound_within(&self.sections, [start[0], start[1]], self.reach_guard())?;
        let lowest = self
            .sections
            .iter()
            .map(|s| s.1)
            .fold(f64::INFINITY, f64::min);
        let z = highest - lowest;
        // The lift above the stop must be one the policy makes a rapid;
        // otherwise the retract stays whole, never two fed blocks in line.
        (z > start[2] && z < end_z && self.bounds_clear(stock, [start[0], start[1], z]))
            .then_some(z)
    }
}

/// The height a planner's straight-up retract from `start` to `end_z` feeds
/// to: the stop (`Lifts::stop`) when the run splits it, else `end_z`.
pub(crate) fn feed_to(lifts: Option<&Lifts>, stock: &Stock, start: Vec3, end_z: f64) -> f64 {
    lifts
        .and_then(|l| l.stop(stock, start, end_z))
        .unwrap_or(end_z)
}

/// A planned move split as `Lifts::stop` says, when it is a straight-up
/// retract: the fed part and the rest, both retracts.
pub(crate) fn split(
    lifts: Option<&Lifts>,
    stock: &Stock,
    kind: MoveKind,
    curve: &Curve,
) -> Option<(Curve, Curve)> {
    let Curve::Line { start, end } = *curve else {
        return None;
    };
    if kind != MoveKind::Retract || start[0] != end[0] || start[1] != end[1] {
        return None;
    }
    let z = lifts?.stop(stock, start, end[2])?;
    let middle = [start[0], start[1], z];
    Some((
        Curve::Line { start, end: middle },
        Curve::Line { start: middle, end },
    ))
}

/// How near a planned rapid along a leaning tool may come to the stock. A
/// program is proven again as its own words place the tool. Rounded to a
/// micrometre and a thousandth of a degree, they put a tool of 100 mm within
/// 0.0009 mm across and 0.0009 mm along its axis; this is five times that.
pub(crate) const READ_BACK_MM: f64 = 0.005;

/// Whether a line runs straight out along a tool's `axis` (a unit vector from
/// the tip to the spindle), up to the rounding of coordinates.
pub(crate) fn straight_out(start: Vec3, end: Vec3, axis: Vec3) -> bool {
    let way: Vec3 = std::array::from_fn(|k| end[k] - start[k]);
    let out: f64 = (0..3).map(|k| way[k] * axis[k]).sum();
    out > 0. && (0..3).all(|k| (way[k] - out * axis[k]).abs() <= 1e-6)
}

/// A planned retract straight out along the tool's own axis, whichever way
/// that points: a rapid from where `clear` shows the rest of the way clear of
/// the stock, and fed until there. One move, as planned or as a rapid, or the
/// fed one and the rapid after it with the next id.
///
/// `clear` is asked for the way from some height out to the planned end. The
/// higher it starts the less of the way there is, so halving finds the least
/// height, to a quarter of a stock cell. The tool then feeds one cell
/// further: the grid of rays that shows the way clear need not be the one a
/// later check reads, and each knows the stock to its cells. A rapid shorter
/// than a cell is not worth a block, and the retract stays whole.
pub(crate) fn out_along_tool(
    motion: Motion,
    cell_mm: f64,
    clear: impl Fn(&Motion) -> Result<bool, String>,
) -> Result<Vec<Motion>, String> {
    let Curve::Line { start, end } = motion.curve else {
        return Ok(vec![motion]);
    };
    let way: Vec3 = std::array::from_fn(|k| end[k] - start[k]);
    let length = metallic::hypot(metallic::hypot(way[0], way[1]), way[2]);
    let at = |mm: f64| -> Vec3 { std::array::from_fn(|k| start[k] + mm / length * way[k]) };
    let rest = |mm: f64| Motion {
        kind: MoveKind::Rapid,
        curve: Curve::Line { start: at(mm), end },
        feed_mm_min: None,
        ..motion.clone()
    };
    let whole = rest(0.);
    if clear(&whole)? {
        return Ok(vec![whole]);
    }
    let (mut low, mut high) = (0., length - 2. * cell_mm);
    if high <= 0. || !clear(&rest(high))? {
        return Ok(vec![motion]);
    }
    while high - low > cell_mm / 4. {
        let middle = (low + high) / 2.;
        if clear(&rest(middle))? {
            high = middle;
        } else {
            low = middle;
        }
    }
    let mut rapid = rest(high + cell_mm);
    if !clear(&rapid)? {
        return Ok(vec![motion]);
    }
    rapid.id = motion
        .id
        .checked_add(1)
        .ok_or("motion ID budget exhausted")?;
    let fed = Motion {
        curve: Curve::Line {
            start,
            end: rapid.curve.start(),
        },
        ..motion
    };
    Ok(vec![fed, rapid])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{motion::AxisLaw, stock::SweepOptions};
    use serde_json::json;
    use std::sync::atomic::AtomicBool;

    /// A 12 mm flat end mill, 40 mm out of a holder of radius 12, as
    /// `tests/pocket_wall_loop.rs` declares it.
    fn tool() -> ToolAssembly {
        serde_json::from_value(json!({
            "id": "em",
            "cutter": {"id": "em", "name": "em", "shape": {"kind": "flat"},
                "diameter_mm": 12, "cutting_length_mm": 26, "overall_length_mm": 75,
                "shank_diameter_mm": 12, "flutes": 3, "center_cutting": true,
                "material": "carbide", "neck": null},
            "stickout_mm": 40, "gauge_length_mm": 90,
            "holders": [{"z_min_mm": 40, "z_max_mm": 90, "radius_min_mm": 12, "radius_max_mm": 12}]
        }))
        .unwrap()
    }
    /// A 100 x 60 x 20 mm block, Z0 on top, at 0.5 mm cells, with a slot cut
    /// at Z-5 from X20 to X50 along Y30: its end stands against uncut stock.
    fn slotted() -> Stock {
        let mut stock = Stock::new(
            serde_json::from_value(json!({"version": 1, "units": "mm",
                "min_mm": [0, 0, -20], "max_mm": [100, 60, 0],
                "cell_size_mm": 0.5, "max_cells": 1048576}))
            .unwrap(),
        )
        .unwrap();
        let cut = Motion {
            id: 1,
            operation: "slot".into(),
            tool: "em".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [20., 30., -5.],
                end: [50., 30., -5.],
            },
            feed_mm_min: Some(1000.),
            axis: Default::default(),
        };
        let cancel = AtomicBool::new(false);
        let prepared = tool().prepare().unwrap();
        let delta = stock
            .preview_sweep(&prepared, &cut, 1., SweepOptions::default(), &cancel)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        stock
    }

    /// At the slot's end the uncut block stands within reach, so the whole
    /// lift would stay at feed. It feeds to the block's top Z0, the highest
    /// whole-cell bound within reach of the holder, and from there the
    /// bounds show the rest of the lift clear.
    #[test]
    fn a_lift_beside_uncut_stock_stops_feeding_on_the_stock_top() {
        let lifts = Lifts::new(&tool(), 1e-5).unwrap();
        let stock = slotted();
        let end = [50., 30., -5.];
        assert!(stock.departs_clear("em", end));
        assert!(!lifts.bounds_clear(&stock, end));
        assert_eq!(lifts.stop(&stock, end, 10.), Some(0.));
        assert!(lifts.bounds_clear(&stock, [50., 30., 0.]));
        let planned = Curve::Line {
            start: end,
            end: [50., 30., 10.],
        };
        let (fed, rest) = split(Some(&lifts), &stock, MoveKind::Retract, &planned).unwrap();
        assert_eq!(
            fed,
            Curve::Line {
                start: end,
                end: [50., 30., 0.]
            }
        );
        assert_eq!(
            rest,
            Curve::Line {
                start: [50., 30., 0.],
                end: [50., 30., 10.]
            }
        );
        // Only a planned straight-up retract is split.
        assert!(split(Some(&lifts), &stock, MoveKind::Cut, &planned).is_none());
        assert!(split(None, &stock, MoveKind::Retract, &planned).is_none());
        let slanted = Curve::Line {
            start: end,
            end: [51., 30., 10.],
        };
        assert!(split(Some(&lifts), &stock, MoveKind::Retract, &slanted).is_none());
        assert_eq!(feed_to(Some(&lifts), &stock, end, 10.), 0.);
        assert_eq!(feed_to(None, &stock, end, 10.), 10.);
    }

    /// No split where the policy needs none or cannot use one: the bounds
    /// already show the lift clear (the stop would be below it), the cut
    /// history does not prove the column empty (the lift stays fed as a
    /// whole), or the stock reaches the planned end.
    #[test]
    fn a_lift_is_split_only_where_its_rest_becomes_a_rapid() {
        let lifts = Lifts::new(&tool(), 1e-5).unwrap();
        let stock = slotted();
        let end = [50., 30., -5.];
        // Not where the last cut left the tool: no history proof.
        assert!(!stock.departs_clear("em", [40., 30., -5.]));
        assert_eq!(lifts.stop(&stock, [40., 30., -5.], 10.), None);
        // Another tool's lift: no history proof for it either.
        let mut other = lifts.clone();
        other.tool = "other".into();
        assert_eq!(other.stop(&stock, end, 10.), None);
        // Planned to end at or below the stock top beside it.
        assert_eq!(lifts.stop(&stock, end, 0.), None);
        assert_eq!(lifts.stop(&stock, end, -1.), None);
        // Not up.
        assert_eq!(lifts.stop(&stock, end, -5.), None);
        // Above the block: nothing within reach stands above the tool.
        let mut above = slotted();
        let up = Motion {
            id: 2,
            operation: "slot".into(),
            tool: "em".into(),
            kind: MoveKind::Retract,
            curve: Curve::Line {
                start: end,
                end: [50., 30., 0.],
            },
            feed_mm_min: Some(1000.),
            axis: Default::default(),
        };
        let prepared = tool().prepare().unwrap();
        let delta = above
            .preview_sweep(
                &prepared,
                &up,
                1.,
                SweepOptions::default(),
                &AtomicBool::new(false),
            )
            .unwrap();
        above.apply_delta(&delta).unwrap();
        assert!(above.departs_clear("em", [50., 30., 0.]));
        assert!(lifts.bounds_clear(&above, [50., 30., 0.]));
        assert_eq!(lifts.stop(&above, [50., 30., 0.], 10.), None);
    }

    /// 10 mm out along a tool that leans to (0.6, 0, 0.8).
    fn leaning(id: u64) -> Motion {
        Motion {
            id,
            operation: "round".into(),
            tool: "em".into(),
            kind: MoveKind::Retract,
            curve: Curve::Line {
                start: [0.; 3],
                end: [6., 0., 8.],
            },
            feed_mm_min: Some(600.),
            axis: AxisLaw::Turn {
                start: [0.6, 0., 0.8],
                about: [0., 1., 0.],
                angle_rad: 0.,
            },
        }
    }
    /// How far out a move starts.
    fn starts(m: &Motion) -> f64 {
        let [x, _, z] = m.curve.start();
        x.hypot(z)
    }

    /// Clear from 3 mm out: fed there, to a quarter of a 0.5 mm cell, and one
    /// cell on, so to 3.5 to 3.625 mm; the rest is a rapid on the same line.
    #[test]
    fn a_lift_along_a_leaning_tool_is_fed_until_it_is_shown_clear() {
        let moves = out_along_tool(leaning(7), 0.5, |m| Ok(starts(m) >= 3.)).unwrap();
        let [fed, rapid] = &moves[..] else {
            panic!("{moves:?}");
        };
        assert_eq!((fed.id, fed.kind), (7, MoveKind::Retract));
        assert_eq!((rapid.id, rapid.kind), (8, MoveKind::Rapid));
        assert_eq!([fed, rapid].map(|m| m.feed_mm_min), [Some(600.), None]);
        assert!((3.5..=3.625).contains(&starts(rapid)), "{moves:?}");
        assert_eq!(fed.curve.start(), [0.; 3]);
        assert_eq!(fed.curve.end(), rapid.curve.start());
        assert_eq!(rapid.curve.end(), [6., 0., 8.]);
        assert!(straight_out([0.; 3], fed.curve.end(), [0.6, 0., 0.8]));
        assert_eq!([fed.axis, rapid.axis], [leaning(7).axis; 2]);
    }

    /// Nothing about the tool: the retract itself is the rapid. Something over
    /// it all the way, or until less than two cells are left: fed as planned.
    #[test]
    fn a_lift_along_a_leaning_tool_stays_whole_where_a_split_gains_nothing() {
        let whole = out_along_tool(leaning(7), 0.5, |_| Ok(true)).unwrap();
        assert!(whole.len() == 1 && whole[0].kind == MoveKind::Rapid);
        assert!(whole[0].commits(&leaning(7)));
        // Under something all the way; until 0.9 of the last 1 mm; and on a way
        // no longer than two cells.
        for (cell, from) in [(0.5, f64::INFINITY), (0.5, 9.1), (5., 0.1)] {
            let moves = out_along_tool(leaning(7), cell, |m| Ok(starts(m) >= from)).unwrap();
            assert_eq!(moves, [leaning(7)]);
        }
        let stopped = out_along_tool(leaning(7), 0.5, |_| Err("cancelled".into()));
        assert!(stopped.is_err());
        let spent = out_along_tool(leaning(u64::MAX), 0.5, |m| Ok(starts(m) >= 3.));
        assert!(spent.is_err());
        // Out along the tool, and neither into the work nor beside it.
        let axis = [0.6, 0., 0.8];
        assert!(straight_out([0.; 3], [6., 0., 8.], axis));
        assert!(!straight_out([6., 0., 8.], [0.; 3], axis));
        assert!(!straight_out([0.; 3], [6., 0.001, 8.], axis));
    }
}
