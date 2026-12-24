//! What passes emptied that no level pass of a flat cutter did (#732): along
//! sloped lines and helices, and with a ball, a bull nose or another cutter
//! that is not flat. Kept beside the committed columns, never among them:
//! those say what floor was cut, and the engagement scenes, the air moves, the
//! union rule and the planners that choose a path by them read every one of
//! them so. These answer one question, `Stock::cut_clearance`.
use super::*;
use crate::engagement::cover::{self, ClearedPass};

#[derive(Debug)]
struct Node {
    bounds: [Point; 2],
    /// The lowest height any pass below emptied anything from.
    lowest: f64,
    size: usize,
    kind: Kind,
}
#[derive(Debug)]
enum Kind {
    Leaf(ClearedPass),
    Branch([Arc<Node>; 2]),
}

/// The passes in the order they were committed, as a persistent binary forest
/// (as `CommittedColumns`: clones share it, an append takes O(log N)).
#[derive(Clone, Debug, Default)]
pub(super) struct ClearedPasses {
    roots: Vec<Arc<Node>>,
    count: usize,
}
impl ClearedPasses {
    pub(super) fn append(&mut self, pass: ClearedPass) {
        if self.count == MAX_COMMITTED_COLUMNS {
            // One proof less later on, never a wrong one.
            return;
        }
        let mut node = Arc::new(Node {
            bounds: pass.bounds(),
            lowest: pass.lowest(),
            size: 1,
            kind: Kind::Leaf(pass),
        });
        while self.roots.last().is_some_and(|r| r.size == node.size) {
            let left = self.roots.pop().unwrap();
            node = Arc::new(Node {
                bounds: [
                    std::array::from_fn(|k| left.bounds[0][k].min(node.bounds[0][k])),
                    std::array::from_fn(|k| left.bounds[1][k].max(node.bounds[1][k])),
                ],
                lowest: left.lowest.min(node.lowest),
                size: 2 * node.size,
                kind: Kind::Branch([left, node]),
            });
        }
        self.roots.push(node);
        self.count += 1;
    }
    /// Those whose reach meets the box `area` and that emptied something from
    /// no higher than `height`; None when `work` runs out.
    fn near(
        &self,
        area: [Point; 2],
        height: f64,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<&ClearedPass>>, String> {
        let mut out = vec![];
        let mut stack: Vec<&Node> = self.roots.iter().map(AsRef::as_ref).collect();
        while let Some(node) = stack.pop() {
            cancelled(cancel)?;
            if *work == 0 {
                return Ok(None);
            }
            *work -= 1;
            if node.lowest > height || apart(node.bounds, area) {
                continue;
            }
            match &node.kind {
                Kind::Leaf(pass) => out.push(pass),
                Kind::Branch([left, right]) => stack.extend([left.as_ref(), right.as_ref()]),
            }
        }
        Ok(Some(out))
    }
    pub(super) fn len(&self) -> usize {
        self.count
    }
    /// Every pass, oldest first.
    pub(super) fn all(&self) -> Vec<&ClearedPass> {
        let mut out = Vec::with_capacity(self.count);
        let mut stack: Vec<&Node> = self.roots.iter().rev().map(AsRef::as_ref).collect();
        while let Some(node) = stack.pop() {
            match &node.kind {
                Kind::Leaf(pass) => out.push(pass),
                Kind::Branch([left, right]) => stack.extend([right.as_ref(), left.as_ref()]),
            }
        }
        out
    }
}
fn apart(a: [Point; 2], b: [Point; 2]) -> bool {
    (0..2).any(|k| a[0][k] > b[1][k] || a[1][k] < b[0][k])
}

/// The straight move that holds, in plan, the way of an arc in a vertical
/// plane, at its lowest tip, and its path error (`engagement::cover`, module
/// documentation: that error is one of height and of length too).
fn under_vertical_arc(motion: &Motion, tolerance_mm: f64) -> Option<(Motion, f64)> {
    let Curve::Arc { start, plane, .. } = motion.curve else {
        return None;
    };
    let along = match plane {
        Plane::Xy => return None,
        Plane::Xz => 0,
        Plane::Yz => 1,
    };
    let bounds = motion.curve.prepare(tolerance_mm).ok()?.bounds();
    let error = crate::verification::path_error(motion, tolerance_mm);
    let at = |v: f64| {
        let mut p = start;
        p[along] = v;
        p[2] = bounds.min[2] - error;
        p
    };
    let curve = Curve::Line {
        start: at(bounds.min[along] - error),
        end: at(bounds.max[along] + error),
    };
    Some((
        Motion {
            curve,
            ..motion.clone()
        },
        error,
    ))
}

impl Stock {
    /// What this move empties besides a committed column, if nothing stands
    /// over the cutter anywhere along it: nothing for a level pass of a flat
    /// cutter (that is a column), one that goes straight up or down, or a
    /// cutter with no full radius up to the end of its flutes. And nothing in
    /// a stock no higher than the flutes are long: the tool that cut it then
    /// never has anything of it over them.
    pub(super) fn pass_cleared_by(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        tolerance_mm: f64,
    ) -> Option<ClearedPass> {
        let cutter = tool.cutter();
        let full_from = cutter.full_radius_from()?;
        let level = full_from == 0. && motion.curve.start()[2] == motion.curve.end()[2];
        let higher =
            self.spec.max_mm[2] - self.spec.min_mm[2] > cutter.definition().cutting_length_mm;
        if level || !higher || !motion.kind.cuts() {
            return None;
        }
        let radius = cutter.definition().diameter_mm / 2.;
        ClearedPass::from_motion(motion, radius, full_from, tolerance_mm)
    }

    /// `history_clearance` (or `flutes_end_clearance`, for `Floor::FlutesEnd`)
    /// by everything the committed passes emptied, not only by the level ones
    /// of flat cutters: where those do not prove the section clear, the passes
    /// it follows point by point do (`engagement::cover`, certificate 5), or,
    /// along an arc in a vertical plane, the level ones under all of it.
    ///
    /// What asks whether a move may be made asks this: an operation deeper
    /// than its flutes before it hands one out, the stock before it is cut,
    /// the stock-contact check. A planner that takes one way or another by the
    /// answer keeps to `history_clearance`.
    ///
    /// What is looked up beyond the level passes is charged to `work` where it
    /// proves something; a "no" costs what it always did, so that nothing
    /// that is counted changes where these passes do not help.
    pub(crate) fn cut_clearance(
        &self,
        motion: &Motion,
        radius: f64,
        height: f64,
        on: Floor,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let level = match on {
            Floor::FlutesEnd => self.flutes_end_clearance(motion, radius, height, work, cancel)?,
            _ => self.history_clearance(motion, radius, height, work, cancel)?,
        };
        if level || self.passes_unproven() {
            return Ok(level);
        }
        let mut left = *work;
        let clear = self.other_clearance(motion, radius, height, on, &mut left, cancel)?;
        if clear {
            *work = left;
        }
        Ok(clear)
    }
    fn other_clearance(
        &self,
        motion: &Motion,
        radius: f64,
        height: f64,
        on: Floor,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let tolerance = self.committed_columns.tolerance_mm;
        if let Curve::Arc {
            plane: Plane::Xz | Plane::Yz,
            ..
        } = motion.curve
        {
            return match under_vertical_arc(motion, tolerance) {
                Some((under, error)) => {
                    let bottom = under.curve.start()[2] + height;
                    self.columns_hold(&under.curve, radius, bottom, error, work, cancel, on)
                }
                None => Ok(false),
            };
        }
        let (a, b) = (motion.curve.start(), motion.curve.end());
        let (mut lo, mut hi) = (
            [a[0].min(b[0]), a[1].min(b[1])],
            [a[0].max(b[0]), a[1].max(b[1])],
        );
        if let Curve::Arc { center, .. } | Curve::Helix { center, .. } = motion.curve {
            let r = (a[0] - center[0]).hypot(a[1] - center[1]);
            for k in 0..2 {
                lo[k] = lo[k].min(center[k] - r);
                hi[k] = hi[k].max(center[k] + r);
            }
        }
        // The highest the section's bottom comes: what was emptied from
        // higher up is no use to it. (More than the last digits it is
        // compared to.)
        let highest = a[2].max(b[2]) + height + 1e-6;
        if !(highest.is_finite() && lo.iter().chain(&hi).all(|v| v.is_finite())) {
            return Ok(false);
        }
        let Some(mut passes) = self.passes.near([lo, hi], highest, work, cancel)? else {
            return Ok(false);
        };
        let mut level = vec![];
        let mut stack: Vec<&ColumnNode> = self
            .committed_columns
            .roots
            .iter()
            .map(AsRef::as_ref)
            .collect();
        while let Some(node) = stack.pop() {
            cancelled(cancel)?;
            if *work == 0 {
                return Ok(false);
            }
            *work -= 1;
            let reach = node.reach();
            if reach.min_floor > highest || apart(reach.bounds, [lo, hi]) {
                continue;
            }
            match node {
                ColumnNode::Leaf { column, .. } => level.push(ClearedPass::level(&column.sweep)),
                ColumnNode::Branch { children, .. } => {
                    stack.extend([children[0].as_ref(), children[1].as_ref()]);
                }
            }
        }
        passes.extend(&level);
        let reach = self
            .spec
            .min_mm
            .iter()
            .chain(&self.spec.max_mm)
            .fold(0., |m: f64, v| m.max(v.abs()));
        Ok(cover::follows(
            &passes,
            &motion.curve,
            radius,
            height,
            reach,
            on,
        ))
    }

    /// `committed_clearance_fingerprint` with what the other passes emptied:
    /// all that `cut_clearance` reads.
    pub(crate) fn cut_clearance_fingerprint(&self) -> [u8; 32] {
        let mut hash = Sha256::new();
        hash.update(b"camlib-cut-clearance-v1");
        hash.update(self.committed_clearance_fingerprint());
        for pass in self.passes.all() {
            let (tag, words) = pass.encode();
            hash.update([tag]);
            for word in words {
                hash.update(word.to_le_bytes());
            }
        }
        hash.finalize().into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{stock::NEVER, stream::StreamManifest, tool::ToolAssembly};
    use std::f64::consts::{FRAC_PI_2, PI};

    /// A 10 mm high stock and a 4 mm end mill with `flutes` of cutting length.
    fn fixture(shape: CutterShape, flutes: f64) -> (Stock, ToolAssembly) {
        let manifest: StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let mut tool = manifest.tools[0].clone();
        tool.cutter.shape = shape;
        tool.cutter.cutting_length_mm = flutes;
        let stock = Stock::new(manifest.stock.height().unwrap().clone()).unwrap();
        assert_eq!(stock.spec().max_mm[2], 10.);
        (stock, tool)
    }
    fn cut(tool: &ToolAssembly, id: u64, curve: Curve) -> Motion {
        Motion {
            id,
            operation: "op".into(),
            tool: tool.id.clone(),
            kind: MoveKind::Cut,
            curve,
            feed_mm_min: Some(600.),
            axis: Default::default(),
        }
    }
    fn line(from: [f64; 2], to: [f64; 2]) -> Curve {
        Curve::Line {
            start: [from[0], 13., from[1]],
            end: [to[0], 13., to[1]],
        }
    }
    fn swept(stock: &Stock, tool: &ToolAssembly, m: &Motion) -> Result<StockDelta, String> {
        let options = SweepOptions::default();
        stock.preview_sweep(&tool.prepare().unwrap(), m, 1., options, &NEVER)
    }
    fn clear(stock: &Stock, m: &Motion, height: f64) -> bool {
        let work = &mut 100_000;
        stock
            .cut_clearance(m, 2., height, Floor::FlutesEnd, work, &NEVER)
            .unwrap()
    }

    /// A setup's view of a solid stock: the passes made on it count, through
    /// rapids and when its cells become known better, though what lies under
    /// its cells' tops is not known to be solid. What was cut before is not
    /// claimed, and a pass under standing material is neither cut nor known.
    #[test]
    fn a_view_that_holds_all_material_keeps_the_passes_made_on_it() {
        let (stock, tool) = fixture(CutterShape::Flat, 2.);
        let seen = StockSnapshot {
            spec: stock.spec().clone(),
            generation: 7,
            cells: stock.cells().to_vec(),
        };
        let mut view = Stock::holding(seen.clone()).unwrap();
        let mut plain = Stock::from_snapshot(seen).unwrap();
        let first = cut(&tool, 1, line([8., 8.], [18., 8.]));
        let below = cut(&tool, 3, line([18., 6.], [8., 6.]));
        assert!(!clear(&view, &below, 2.));
        // Two deep under flutes of two: what stands over them is not cut.
        assert!(swept(&view, &tool, &below).is_err());
        for stock in [&mut view, &mut plain] {
            let delta = swept(stock, &tool, &first).unwrap();
            stock.apply_delta(&delta).unwrap();
            let rapid = Motion {
                kind: MoveKind::Rapid,
                feed_mm_min: None,
                ..cut(&tool, 2, line([18., 8.], [18., 14.]))
            };
            let followed = stock.followed_delta(&tool.prepare().unwrap(), &rapid);
            stock.apply_delta(&followed).unwrap();
        }
        assert!(clear(&view, &below, 2.) && !clear(&plain, &below, 2.));
        assert!(swept(&view, &tool, &below).is_ok());
        let better = view.known_better(view.cells().to_vec()).unwrap();
        assert!(clear(&better, &below, 2.));
        assert_eq!(better.generation(), view.generation());
        assert!(view.known_better(vec![]).is_err());
        // Nothing says the tool may be lifted straight up from where it is.
        assert!(!view.departs_clear(&tool.id, [18., 13., 8.]));
        // One cut elsewhere, by a foreign change: the passes are let go.
        let mut foreign = view.clone();
        let wire = foreign.wire_delta(&below, 1., vec![]);
        foreign.apply_delta(&wire).unwrap();
        assert!(!clear(&foreign, &below, 2.));
    }

    #[test]
    fn a_sloped_pass_clears_the_way_under_it_and_is_no_column() {
        let (mut stock, tool) = fixture(CutterShape::Flat, 2.);
        let commit = |stock: &mut Stock, m: &Motion| {
            let delta = swept(stock, &tool, m).unwrap();
            stock.apply_delta(&delta).unwrap();
            delta
        };
        let level = commit(&mut stock, &cut(&tool, 1, line([8., 8.], [18., 8.])));
        assert!(level.cleared_column.is_some() && level.cleared_pass.is_none());
        let before = stock.clone();
        let ramp = cut(&tool, 2, line([8., 8.], [18., 6.]));
        let sloped = commit(&mut stock, &ramp);
        assert!(sloped.cleared_column.is_none() && sloped.cleared_pass.is_some());
        // Under it at the same slope, the flutes just long enough.
        let under = cut(&tool, 3, line([18., 4.], [8., 6.]));
        assert!(clear(&stock, &under, 2.));
        assert!(!clear(&stock, &under, 2. - 1e-6) && !clear(&before, &under, 2.));
        let steeper = cut(&tool, 3, line([18., 3.9], [8., 6.]));
        assert!(!clear(&stock, &steeper, 2.));
        // The stock takes the one and refuses the other.
        assert!(swept(&stock, &tool, &under).is_ok());
        assert!(swept(&stock, &tool, &steeper).is_err());
        assert!(swept(&before, &tool, &under).is_err());
        // Whoever reads floors that were cut never hears of it.
        assert!(
            !stock
                .flutes_end_clearance(&under, 2., 2., &mut 100_000, &NEVER)
                .unwrap()
        );
        assert_eq!(stock.committed_clearance(1e-5, &NEVER).unwrap().len(), 1);
        assert_eq!(
            stock.committed_clearance_fingerprint(),
            before.committed_clearance_fingerprint()
        );
        assert_ne!(
            stock.cut_clearance_fingerprint(),
            before.cut_clearance_fingerprint()
        );

        // Kept with a checkpoint's state, and made again by a verified replay.
        let mut resumed = Stock::from_snapshot(StockSnapshot {
            spec: stock.spec().clone(),
            generation: stock.generation(),
            cells: stock.cells().to_vec(),
        })
        .unwrap();
        assert!(!clear(&resumed, &under, 2.));
        resumed.restore_clearance(stock.clearance_state()).unwrap();
        assert!(clear(&resumed, &under, 2.));
        assert_eq!(
            resumed.cut_clearance_fingerprint(),
            stock.cut_clearance_fingerprint()
        );
        let wire = || -> StockDelta {
            serde_json::from_slice(&serde_json::to_vec(&sloped).unwrap()).unwrap()
        };
        assert!(wire().cleared_pass.is_none());
        let mut replayed = wire();
        before
            .certify_verified_replay(
                &mut replayed,
                &tool.prepare().unwrap(),
                &ramp,
                SweepOptions::default(),
                &NEVER,
            )
            .unwrap();
        assert_eq!(
            replayed.cleared_pass.unwrap().encode(),
            sloped.cleared_pass.as_ref().unwrap().encode()
        );
        // A foreign change proves nothing, nor what is taken back.
        let mut foreign = before.clone();
        foreign.apply_delta(&wire()).unwrap();
        assert!(!clear(&foreign, &under, 2.));
        stock.undo_delta(&sloped).unwrap();
        assert!(!clear(&stock, &under, 2.));
    }

    #[test]
    fn a_ball_clears_from_its_full_width_up() {
        let (mut stock, tool) = fixture(CutterShape::Ball, 4.);
        let first = cut(&tool, 1, line([8., 6.], [18., 6.]));
        let delta = swept(&stock, &tool, &first).unwrap();
        assert!(delta.cleared_column.is_none() && delta.cleared_pass.is_some());
        stock.apply_delta(&delta).unwrap();
        // Two millimetres deeper its corner is just under the flutes' end; a
        // hair more and it stands beside the shank.
        let next = |z: f64| cut(&tool, 2, line([8., z], [18., z]));
        assert!(clear(&stock, &next(4.), 4.) && swept(&stock, &tool, &next(4.)).is_ok());
        assert!(!clear(&stock, &next(3.99), 4.) && swept(&stock, &tool, &next(3.99)).is_err());
        // In a stock no higher than the flutes nothing is kept.
        let (stock, tool) = fixture(CutterShape::Ball, 10.);
        let delta = swept(&stock, &tool, &cut(&tool, 1, line([8., 6.], [18., 6.]))).unwrap();
        assert!(delta.cleared_pass.is_none());
    }

    #[test]
    fn an_arc_in_a_vertical_plane_is_judged_at_its_lowest_tip() {
        let (mut stock, tool) = fixture(CutterShape::Flat, 2.);
        let delta = swept(&stock, &tool, &cut(&tool, 1, line([4., 8.], [22., 8.]))).unwrap();
        stock.apply_delta(&delta).unwrap();
        // About a point over Y13, from its left side through its bottom.
        let arc = |x: f64, z: f64, r: f64, sweep: f64| {
            let end = if sweep == PI {
                [x + r, 13., z]
            } else {
                [x, 13., z - r]
            };
            Curve::Arc {
                start: [x - r, 13., z],
                end,
                center: [x, 13., z],
                plane: Plane::Xz,
                sweep_rad: -sweep,
            }
        };
        for (curve, proven) in [
            // Down to Z6.5, the flutes ending 0.5 over what was cut.
            (arc(12., 8.5, 2., FRAC_PI_2), true),
            // Down to Z6.1 and up again; and to Z5.9, both its ends as high.
            (arc(12., 8.5, 2.4, PI), true),
            (arc(12., 8.5, 2.6, PI), false),
            // Out over the end of the pass at X22.
            (arc(20.5, 8.5, 2., PI), false),
        ] {
            let m = cut(&tool, 2, curve);
            assert_eq!(clear(&stock, &m, 2.), proven, "{m:?}");
            assert_eq!(swept(&stock, &tool, &m).is_ok(), proven, "{m:?}");
        }
        // Beside the pass it is not.
        let mut beside = arc(12., 8.5, 2., FRAC_PI_2);
        if let Curve::Arc {
            start, end, center, ..
        } = &mut beside
        {
            for p in [start, end, center] {
                p[1] = 13.01;
            }
        }
        assert!(!clear(&stock, &cut(&tool, 2, beside), 2.));
    }
}
