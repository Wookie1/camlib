//! What an indexed setup's own moves prove about the stock in its frame.
//!
//! Along +Z the height view (`DexelStock::view`) carries the proofs the ray
//! grids cannot give: a pass runs inside passes cut before it (air moves, a
//! shank in a slot of its own width), and how deep an insert engages. They are
//! statements about the space above the cutter, along its own axis, so off
//! +Z they are made in the frame of the setup the tool is upright in, for the
//! last setup that cut. Stock only loses material, so a proof once made
//! stays true whatever cuts come after it.
use super::{DexelStock, sweep::level_flat};
use crate::{
    engagement::{cover::Floor, moved::Moved},
    motion::{Motion, MoveKind, Vec3, WorkFrame},
    stock::{CancelSignal, ClearanceState, Stock, StockDelta, StockSpec, SweepOptions},
    tool::{CutterShape, PreparedAssembly},
};
use std::sync::Arc;

#[derive(Clone, Debug)]
pub(crate) struct Setup {
    frame: WorkFrame,
    /// Committed passes with nothing above them, level or sloped and of any
    /// cutter, on a grid of one cell: only the passes are read, never its
    /// heights.
    passes: Option<Stock>,
    /// The stock's heights in the setup, and the stock generation they are of.
    heights: Option<(u64, Stock)>,
}

/// A change to one of a setup's records, and the record to start from when the
/// stock holds none.
type Step = (Option<Arc<Stock>>, StockDelta);

#[derive(Clone, Debug, Default)]
pub(crate) struct SetupDelta {
    frame: Option<WorkFrame>,
    passes: Option<Step>,
    heights: Option<Step>,
    /// What the move emptied turning with the part (`dexel::round`).
    pub(super) round: Option<super::round::RoundPass>,
}

/// The coordinates of a point of the stock in the frame's own.
fn seen_from(frame: &WorkFrame, p: Vec3) -> Vec3 {
    let q: Vec3 = std::array::from_fn(|k| p[k] - frame.origin_mm[k]);
    [frame.x, frame.y, frame.z].map(|a| a[0] * q[0] + a[1] * q[1] + a[2] * q[2])
}

impl DexelStock {
    fn setup_in(&self, frame: &WorkFrame) -> Option<&Setup> {
        self.setup.as_ref().filter(|s| s.frame == *frame)
    }
    /// The passes made in a frame: this run's, which began from those carried
    /// here with the stock, or those alone.
    fn passes_in(&self, frame: &WorkFrame) -> Option<&Stock> {
        self.setup_in(frame)
            .and_then(|s| s.passes.as_ref())
            .or_else(|| self.known_in(frame).map(AsRef::as_ref))
    }
    /// What earlier setups of the job emptied, in a frame's coordinates (#736):
    /// for one that a setup was begun in (`begin_in`), all that looked the
    /// same way, otherwise those in the very same frame.
    pub(crate) fn known_in(&self, frame: &WorkFrame) -> Option<&Arc<Stock>> {
        self.begun
            .iter()
            .chain(self.known.iter())
            .find(|(f, _)| f == frame)
            .map(|(_, passes)| passes)
    }
    /// A setup, or an operation of a mill-turn job, begins that looks along
    /// `frame`: what was emptied before by tools that stood the same way,
    /// from whatever origin or turn about the tool, is known in it.
    pub(crate) fn begin_in(&mut self, frame: &WorkFrame) -> Result<(), String> {
        self.keep_setup()?;
        self.begun = None;
        // The view, which is along +Z and never begun anew, is told what is
        // new to it.
        let up = WorkFrame::identity();
        self.view_told.resize(self.known.len(), [0; 2]);
        for ((from, passes), told) in self.known.iter().zip(&mut self.view_told) {
            if let Some(by) = Moved::between(from, &up) {
                let all = passes.clearance_state();
                let now = [all.columns.len(), all.passes.len()];
                let fresh = all.beyond(*told);
                let fresh = if *from == up { fresh } else { fresh.moved(&by) };
                if !fresh.is_empty() {
                    self.view.know_emptied(&fresh);
                }
                *told = now;
            }
        }
        let known = self.emptied_along(frame);
        if !known.is_empty() {
            let mut passes = Stock::new(self.setup_box(frame, None))?;
            passes.know_emptied(&known);
            self.begun = Some((frame.clone(), Arc::new(passes)));
        }
        Ok(())
    }
    /// What the setup that cut last emptied goes to what is known.
    fn keep_setup(&mut self) -> Result<(), String> {
        if let Some(setup) = self.setup.take()
            && let Some(passes) = setup.passes
        {
            let own = passes.emptied_own();
            if !own.is_empty() {
                self.know_emptied(&setup.frame, &own)?;
            }
        }
        Ok(())
    }
    /// Everything this run's moves emptied goes to what is known, before the
    /// view's history is given up (`apply_changes`).
    pub(super) fn keep_emptied(&mut self) -> Result<(), String> {
        self.keep_setup()?;
        let own = self.view.emptied_own();
        if !own.is_empty() {
            self.know_emptied(&WorkFrame::identity(), &own)?;
        }
        self.view_told.clear();
        Ok(())
    }
    /// All that any tool that stood along `frame`'s axis emptied so far, in
    /// its coordinates.
    pub(crate) fn emptied_along(&self, frame: &WorkFrame) -> ClearanceState {
        let up = WorkFrame::identity();
        let own = self
            .setup_passes()
            .map(|(from, passes)| (from, passes.emptied_own()))
            .into_iter()
            .chain([(&up, self.view.emptied_own())]);
        self.known
            .iter()
            .map(|(from, passes)| (from, passes.clearance_state()))
            .chain(own)
            .filter_map(|(from, state)| {
                if from == frame {
                    return Some(state);
                }
                Some(state.moved(&Moved::between(from, frame)?))
            })
            .fold(ClearanceState::default(), ClearanceState::and)
    }
    /// Keep what passes made in `frame` emptied, for what begins later.
    pub(crate) fn know_emptied(
        &mut self,
        frame: &WorkFrame,
        state: &ClearanceState,
    ) -> Result<(), String> {
        let known = Arc::make_mut(&mut self.known);
        if let Some((_, passes)) = known.iter_mut().find(|(f, _)| f == frame) {
            Arc::make_mut(passes).know_emptied(state);
            return Ok(());
        }
        let mut passes = Stock::new(self.setup_box(frame, None))?;
        passes.know_emptied(state);
        Arc::make_mut(&mut self.known).push((frame.clone(), Arc::new(passes)));
        Ok(())
    }
    /// The passes of the setup that cut last, and their frame.
    pub(crate) fn setup_passes(&self) -> Option<(&WorkFrame, &Stock)> {
        let setup = self.setup.as_ref()?;
        Some((&setup.frame, setup.passes.as_ref()?))
    }

    /// The upright box around the stock's box in a frame, in cells of
    /// `cell_mm`, or as one cell.
    pub(super) fn setup_box(&self, frame: &WorkFrame, cell_mm: Option<f64>) -> StockSpec {
        let ends = [self.spec.min_mm, self.spec.max_mm];
        let (mut min_mm, mut max_mm) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for corner in 0..8usize {
            let p = seen_from(frame, std::array::from_fn(|k| ends[(corner >> k) & 1][k]));
            for k in 0..3 {
                min_mm[k] = min_mm[k].min(p[k]);
                max_mm[k] = max_mm[k].max(p[k]);
            }
        }
        StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm,
            max_mm,
            cell_size_mm: cell_mm
                .unwrap_or((max_mm[0] - min_mm[0]).max(max_mm[1] - min_mm[1]).min(1e6)),
            max_cells: u32::MAX as usize,
        }
    }

    /// Whether committed passes of the setup hold everything within `radius`
    /// of the tool axis from `cutting` above the tip up, over the whole of
    /// `local` (in the setup's coordinates): `size` is the two.
    pub(super) fn cleared_above(
        &self,
        local: &Motion,
        frame: &WorkFrame,
        size: [f64; 2],
        mut work: u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        match self.passes_in(frame) {
            Some(passes) => {
                passes.cut_clearance(local, size[0], size[1], Floor::FlutesEnd, &mut work, cancel)
            }
            None => Ok(false),
        }
    }

    /// Whether an air move runs inside the setup's committed passes, on the
    /// floor they left or above it.
    fn air_in_passes(
        &self,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let cutter = tool.cutter().definition();
        match self.passes_in(frame) {
            Some(passes) if matches!(cutter.shape, CutterShape::Flat) => {
                let mut work = options.max_cell_visits;
                passes.flat_history_clearance(local, cutter.diameter_mm / 2., &mut work, cancel)
            }
            _ => Ok(false),
        }
    }

    /// Whether a move of a flat cutter in a frame runs over a floor that
    /// passes cut, on it or above it, with nothing in the way of the rest of
    /// the tool: what the rays' cells, partly in a wall, do not show.
    pub(crate) fn over_cut_floor(
        &self,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let cutter = tool.cutter().definition();
        if !matches!(cutter.shape, CutterShape::Flat) {
            return Ok(false);
        }
        // (Along +Z the view keeps what this run cut.)
        let view = (*frame == WorkFrame::identity()).then_some(&self.view);
        for passes in self.passes_in(frame).into_iter().chain(view) {
            let mut work = options.max_cell_visits;
            let radius = cutter.diameter_mm / 2.;
            // On the floor along it, or anywhere clear of it.
            if passes.flat_history_clearance(local, radius, &mut work, cancel)?
                || passes.history_clearance(local, radius, 0., &mut work, cancel)?
            {
                let pose =
                    crate::kinematics::PoseMove::of(local, frame, options.tolerance_mm, None)?;
                return self.wide_parts_clear(tool, &pose, options, cancel);
            }
        }
        Ok(false)
    }

    /// An air move off the stock's +Z (`Stock::require_air_clearance` is the
    /// rule along it): inside the setup's own passes, with every part wider
    /// than the cutter clear of material, or the whole assembly clear of it.
    pub(super) fn require_setup_air(
        &self,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        debug_assert_eq!(local.kind, MoveKind::Air);
        let pose = crate::kinematics::PoseMove::of(local, frame, options.tolerance_mm, None)?;
        let proven = if self.air_in_passes(tool, local, frame, options, cancel)? {
            self.wide_parts_clear(tool, &pose, options, cancel)?
        } else {
            self.proves_clear_pose(tool, &pose, options, cancel)?
        };
        if proven {
            return Ok(());
        }
        Err(format!(
            "air motion {} is not proven inside committed cutter clearance; increase output precision or disable air_feed_mm_min",
            local.id
        ))
    }

    /// The mandatory body, depth-of-cut and entry checks of an indexable
    /// cutter, made as along +Z: on the stock's heights in the frame the tool
    /// is upright in.
    pub(super) fn admit_indexable(
        &self,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        fraction: f64,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<SetupDelta, String> {
        let held = self
            .setup_in(frame)
            .and_then(|s| s.heights.as_ref())
            .filter(|(generation, _)| *generation == self.generation)
            .map(|(_, heights)| heights);
        let fresh = match held {
            Some(_) => None,
            None => {
                let spec = self.setup_box(frame, Some(self.spec.cell_size_mm));
                Some(Arc::new(self.setup_view(&spec, frame, cancel)?))
            }
        };
        let heights = held
            .or(fresh.as_deref())
            .ok_or("the setup has no height view")?;
        let delta = heights.preview_sweep(tool, local, fraction, options, cancel)?;
        Ok(SetupDelta {
            frame: Some(frame.clone()),
            passes: None,
            heights: Some((fresh, delta)),
            round: None,
        })
    }

    /// Add a pass with nothing standing above it to what the setup has
    /// cleared: a level one of a flat end mill, or what a sloped one or
    /// another cutter emptied (`stock::passes`, #732). A pass that cannot be
    /// recorded is a proof less later on, never a wrong one.
    pub(super) fn record_clearance(
        &self,
        proven: &mut SetupDelta,
        tool: &PreparedAssembly,
        local: &Motion,
        frame: &WorkFrame,
        options: SweepOptions,
    ) {
        let held = self.setup_in(frame).and_then(|s| s.passes.as_ref());
        let fresh = match held {
            Some(_) => None,
            None => self
                .known_in(frame)
                .cloned()
                .or_else(|| Stock::new(self.setup_box(frame, None)).ok().map(Arc::new)),
        };
        let Some(passes) = held.or(fresh.as_deref()) else {
            return;
        };
        let level = level_flat(tool, local);
        let delta = passes.derived_delta(
            tool,
            local,
            1.,
            vec![],
            true,
            level,
            0,
            options.tolerance_mm,
        );
        proven.frame = Some(frame.clone());
        proven.passes = Some((fresh, delta));
    }

    /// Commit a move's setup records beside its rays (`changed`: it changed
    /// any). The stock is at its new generation.
    pub(super) fn commit_setup(&mut self, delta: &SetupDelta, changed: bool) {
        if let (Some(round), Some(pass)) = (&mut self.round, &delta.round) {
            round.append(pass.clone());
        }
        let now = self.generation;
        let Some(frame) = &delta.frame else {
            // Heights stay those of the stock only while nothing is cut.
            if !changed
                && let Some(setup) = &mut self.setup
                && let Some((generation, _)) = &mut setup.heights
                && *generation + 1 == now
            {
                *generation = now;
            }
            return;
        };
        let step = |held: Option<Stock>, (fresh, delta): &Step| {
            let mut stock = match fresh {
                Some(fresh) => fresh.as_ref().clone(),
                None => held?,
            };
            stock.apply_delta(delta).ok().map(|()| stock)
        };
        let mut setup = match self.setup.take() {
            Some(setup) if setup.frame == *frame => setup,
            _ => Setup {
                frame: frame.clone(),
                passes: None,
                heights: None,
            },
        };
        if let Some(passes) = &delta.passes {
            setup.passes = step(setup.passes.take(), passes);
        }
        if let Some(heights) = &delta.heights {
            setup.heights =
                step(setup.heights.take().map(|h| h.1), heights).map(|stock| (now, stock));
        }
        self.setup = Some(setup);
    }
}
