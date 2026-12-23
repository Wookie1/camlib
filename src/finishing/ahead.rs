//! A finishing pass's moves worked out before their turn, on every core (#39).
//!
//! `Cutter::step` makes a move out of where the cutting stands and nothing
//! else, so a move may be worked out at any time, by any thread, from any state
//! somebody expects. The plan is cut into parts, whole passes or stretches of a
//! long one between two of its vertices; a worker takes each part's start to be
//! the tool at that vertex with nothing left over from before, and goes step by
//! step from there, noting the state each step was made from.
//!
//! The plan itself still goes move by move through the states it comes to. Where
//! a noted state is the very state it is in, bit for bit, the noted step is the
//! one it would have made, and it takes it; where none is, it makes the step
//! itself. An expectation that turns out wrong costs the time spent on it and
//! nothing else. So the moves, their order, the report with its counts of work,
//! and the errors are those of a plan made by one thread, whatever the number of
//! cores and however the parts fall.
//!
//! At a part's first vertex the expectation is wrong as a rule: the tool comes
//! there with the next segment already looked at. One step on the two agree, so
//! the worker before goes that one step past its end.
//!
//! A pass chorded twice (`ParallelPlan::finer_passes`) is cut in the chords
//! that take fewer moves, which only the end of the pass tells, so it is
//! planned to its end before it is entered (`Ahead::choose`): a short one by one
//! worker, a long one with its parts shared out as above.
//!
//! What else is worked out ahead is held to a window, so that a run stops within
//! milliseconds of being cancelled, its first move does not wait for the last
//! and the memory stays bounded. On one core, or where threads cannot be had
//! (WebAssembly reports no parallelism), nothing is worked out ahead.
use super::cutting::{CutState, Cutter, LIFT_RUN, Moved, Rules, Scratch, Step, Tally};
use super::*;
use crate::stock::Signal;
use std::collections::VecDeque;

/// A part's least weight (`weight`), one to a few milliseconds of work:
/// starting a thread takes some hundredths of one.
const PART: f64 = 256.;
/// The most a pass may weigh to be one part, lifted and cut by one worker.
const WHOLE: f64 = 4. * PART;
/// A part's greatest weight, but for a last pair of vertices: past this it
/// ends where the pass runs on.
const LONGEST: f64 = 8. * PART;
/// The most threads: past this the stock's sweep, which is one thread's, is
/// all that is left of the time.
const MOST_WORKERS: usize = 16;
/// Points of a long pass lifted by one worker at a time. A multiple of
/// `LIFT_RUN`, so that a part looks at the facets the whole would.
const LIFT_PART: usize = 8 * LIFT_RUN;
/// Stretches between two points of a long pass given their vertices
/// (`row_vertices`) by one worker at a time.
const DENSE_PART: usize = 8;
/// Moves planned ahead of a pass between two looks at the memory there is: a
/// look reads the system's own account of it.
const MEMORY_CHECK: usize = 1024;

/// About how many chords the pass from `a` to `b` is cut in: one, and one more
/// each eighth of the cutter's radius. Only the sharing out rests on it.
fn weight(a: [f64; 2], b: [f64; 2], radius: f64) -> f64 {
    1. + (b[0] - a[0]).hypot(b[1] - a[1]) / (radius / 8.)
}

/// Where the passes run, before they are lifted onto the part. Shared between
/// threads.
#[derive(Clone, Copy)]
pub(super) struct Course<'a> {
    pub(super) rules: Rules<'a>,
    /// The passes, empty for the plain rows of a raster.
    pub(super) passes: &'a [Pass],
    /// Each of them in finer chords, where it has them
    /// (`ParallelPlan::finer_passes`).
    pub(super) finer: &'a [Option<Pass>],
    /// Those rows: their coordinates where they are not evenly spaced
    /// (`ParallelPlan::raster_coordinates`), their number and pitch, and how
    /// far they run outside the stock before the cutter comes down.
    pub(super) coordinates: &'a [f64],
    pub(super) rows: usize,
    pub(super) pitch: f64,
    pub(super) low: f64,
    pub(super) high: f64,
}
/// A pass on the part.
pub(super) struct Lifted {
    pub(super) vertices: Vec<Vec3>,
    /// Its chording (`Cutter::fine`).
    pub(super) fine: bool,
    /// Its moves, where it was planned to its end to choose its chords.
    pub(super) planned: Option<Planned>,
    pub(super) air_start: Vec3,
    pub(super) air_end: Vec3,
    pub(super) work: SurfaceWork,
}
/// The moves of a pass planned before it is entered.
pub(super) struct Planned {
    /// Those still to come.
    pub(super) cuts: VecDeque<Moved>,
    /// How many there were that cut: the others are vertical transitions.
    cutting: usize,
    /// What they add to the report (`Tally::add_planned`).
    pub(super) tally: Tally,
}
impl Lifted {
    /// Whether this pass, planned, is cut in place of `finer`, the same one in
    /// finer chords: always where that one was not planned.
    fn pays_over(&self, finer: &Self) -> bool {
        match (&self.planned, &finer.planned) {
            (Some(own), Some(finer)) => {
                own.cuts.len() <= finer.cuts.len() || own.cutting < finer.cutting
            }
            _ => true,
        }
    }
}
impl Course<'_> {
    /// A raster row's ends, from the pass's start to its end, and which way
    /// it runs along the axis.
    fn row(&self, row: usize) -> ([[f64; 2]; 2], bool) {
        let r = &self.rules;
        let cross = 1 - r.axis;
        let c = self.coordinates.get(row).copied().unwrap_or_else(|| {
            raster_coordinate(r.spec, r.radius, cross, self.rows, self.pitch, row)
        });
        let outside = (r.spec.min_mm[cross] - c)
            .max(c - r.spec.max_mm[cross])
            .max(0.);
        let extension = (r.radius * r.radius - outside * outside).max(0.).sqrt();
        let reverse = r.op.row_reversed(row);
        let at = |along: f64| {
            let mut p = [0.; 2];
            p[r.axis] = along;
            p[cross] = c;
            p
        };
        let ends = [
            at(r.spec.min_mm[r.axis] - extension),
            at(r.spec.max_mm[r.axis] + extension),
        ];
        let [low, high] = ends;
        (if reverse { [high, low] } else { ends }, reverse)
    }
    /// Lift raster row `row` onto the part. It is entered and left along
    /// itself, which is proven here.
    fn lift_row(
        &self,
        row: usize,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let cutter = self.rules.lifter(scratch);
        let mut work = SurfaceWork::default();
        let (ends, reverse) = self.row(row);
        let vertices = cutter.lift(&ends, &mut work, cancel)?;
        let (a, b) = (vertices[0], vertices[1]);
        let (mut air_start, mut air_end) = (a, b);
        let axis = self.rules.axis;
        air_start[axis] = if reverse { self.high } else { self.low };
        air_end[axis] = if reverse { self.low } else { self.high };
        if !cutter.clear(air_start, a, &mut work, cancel)?
            || !cutter.clear(b, air_end, &mut work, cancel)?
        {
            return Err("parallel exterior entry/exit is not continuously clear".into());
        }
        Ok(Lifted {
            vertices: cutter.row_vertices(vertices, &mut work, cancel)?,
            fine: self.rules.leaves_room(),
            planned: None,
            air_start,
            air_end,
            work,
        })
    }
    /// Lift a pattern pass onto the part. `fine`: its chording
    /// (`Cutter::fine`).
    ///
    /// It is entered and left vertically. Above a contact the cutter only
    /// moves away from the protected solid, which is extruded downward, so
    /// those vertical moves need no further clearance proof.
    pub(super) fn lift_pass(
        &self,
        pass: &[[f64; 2]],
        fine: bool,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let cutter = self.rules.lifter(scratch);
        let mut work = SurfaceWork::default();
        let vertices = cutter.lift(pass, &mut work, cancel)?;
        let (air_start, air_end) = (vertices[0], vertices[vertices.len() - 1]);
        Ok(Lifted {
            vertices: cutter.row_vertices(vertices, &mut work, cancel)?,
            fine,
            planned: None,
            air_start,
            air_end,
            work,
        })
    }
    /// `lift_pass` for a long pass, its points shared out.
    fn lift_together(
        &self,
        pass: &[[f64; 2]],
        fine: bool,
        workers: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let parts: Vec<_> = pass.chunks(LIFT_PART).collect();
        let lifted = spread(parts.len(), workers, cancel, |i, stop| {
            self.lift_points(parts[i], &Signal(stop))
        })?;
        let mut work = SurfaceWork::default();
        let mut vertices = Vec::with_capacity(pass.len());
        for (points, more) in lifted {
            vertices.extend(points);
            work += more;
        }
        let (air_start, air_end) = (vertices[0], vertices[vertices.len() - 1]);
        if self.rules.dense_rows() {
            let stretches = (vertices.len() - 1).div_ceil(DENSE_PART);
            let dense = spread(stretches, workers, cancel, |i, stop| {
                let first = i * DENSE_PART;
                let last = (first + DENSE_PART).min(vertices.len() - 1);
                self.dense_points(vertices[first..=last].to_vec(), &Signal(stop))
            })?;
            vertices.truncate(1);
            for (points, more) in dense {
                vertices.extend_from_slice(&points[1..]);
                work += more;
            }
        }
        Ok(Lifted {
            vertices,
            fine,
            planned: None,
            air_start,
            air_end,
            work,
        })
    }
    fn lift_points(
        &self,
        points: &[[f64; 2]],
        stop: &Signal<'_>,
    ) -> Result<(Vec<Vec3>, SurfaceWork), String> {
        let mut work = SurfaceWork::default();
        let scratch = self.rules.scratch();
        let vertices = self.rules.lifter(&scratch).lift(points, &mut work, stop)?;
        Ok((vertices, work))
    }
    fn dense_points(
        &self,
        points: Vec<Vec3>,
        stop: &Signal<'_>,
    ) -> Result<(Vec<Vec3>, SurfaceWork), String> {
        let mut work = SurfaceWork::default();
        let scratch = self.rules.scratch();
        let vertices = self
            .rules
            .lifter(&scratch)
            .row_vertices(points, &mut work, stop)?;
        Ok((vertices, work))
    }
    /// Pass `row` lifted and cut to its end, in the chords chosen for it where
    /// it is chorded twice; None where that is refused: the plan finds the
    /// refusal itself when it comes to it.
    fn whole_pass(
        &self,
        row: usize,
        stop: &Signal<'_>,
    ) -> Result<Option<(Lifted, Vec<Noted>)>, String> {
        let scratch = self.rules.scratch();
        let lifted = match Ahead::with(1).lift(self, row, &scratch, stop) {
            Ok(lifted) => lifted,
            Err(e) if stop.is_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        };
        if lifted.planned.is_some() {
            return Ok(Some((lifted, vec![])));
        }
        let cutter = Cutter {
            rules: self.rules,
            vertices: &lifted.vertices,
            fine: lifted.fine,
            scratch: &scratch,
        };
        let start = cutter.expected(0);
        let steps = cutter.go_on(start, lifted.vertices.len(), stop)?;
        Ok(Some((lifted, steps)))
    }
    fn weight(&self, row: usize) -> f64 {
        let radius = self.rules.radius;
        if self.passes.is_empty() {
            let ([a, b], _) = self.row(row);
            return weight(a, b, radius);
        }
        let along =
            |pass: &Pass| -> f64 { pass.windows(2).map(|w| weight(w[0], w[1], radius)).sum() };
        let finer = self.finer.get(row).and_then(Option::as_ref);
        along(&self.passes[row]) + finer.map_or(0., along)
    }
}
impl<'a> Rules<'a> {
    /// Scratch for one thread.
    fn scratch(&self) -> Scratch {
        self.flat.map_or_else(Scratch::default, |f| f.scratch())
    }
    /// A cutter with no pass yet, to lift one.
    fn lifter(&self, scratch: &'a Scratch) -> Cutter<'a> {
        Cutter {
            rules: *self,
            vertices: &[],
            fine: false,
            scratch,
        }
    }
    /// A stretch of a lifted pass cut from `start` to the step after it has
    /// passed vertex `end`.
    fn stretch(
        &self,
        vertices: &[Vec3],
        fine: bool,
        start: Option<&CutState>,
        first: usize,
        end: usize,
        stop: &Signal<'_>,
    ) -> Result<Vec<Noted>, String> {
        let scratch = self.scratch();
        let cutter = Cutter {
            rules: *self,
            vertices,
            fine,
            scratch: &scratch,
        };
        let start = start.cloned().unwrap_or_else(|| cutter.expected(first));
        cutter.go_on(start, end, stop)
    }
}
/// A step, and the state it was made from.
pub(super) struct Noted {
    before: CutState,
    step: Step,
}
impl Cutter<'_> {
    /// The tool at `vertex` with nothing left over from before it.
    fn expected(&self, vertex: usize) -> CutState {
        let mut tip = self.vertices[vertex];
        tip[2] -= self.tip_offset;
        CutState::at(tip, vertex)
    }
    /// The steps from `state` on, to the first made from a state past vertex
    /// `end`, the pass's end, or a step that is refused.
    fn go_on(
        &self,
        mut state: CutState,
        end: usize,
        stop: &Signal<'_>,
    ) -> Result<Vec<Noted>, String> {
        let mut steps = vec![];
        loop {
            let past = state.cursor > end;
            let step = match self.step(&state, stop) {
                Ok(step) => step,
                Err(e) if stop.is_cancelled() => return Err(e),
                // Refused from a state the plan may never come to; if it
                // does, it makes the step and is refused itself.
                Err(_) => return Ok(steps),
            };
            let last = past || step.moved.is_none();
            let after = step.after.clone();
            steps.push(Noted {
                before: state,
                step,
            });
            if last {
                return Ok(steps);
            }
            state = after;
        }
    }
}

/// `roughing::parallel::ordered`, with this planner's words for its refusals
/// and the workers' profile spans added to the caller's.
pub(super) fn spread<T: Send>(
    count: usize,
    workers: usize,
    cancel: &impl CancelSignal,
    job: impl Fn(usize, &dyn CancelSignal) -> Result<T, String> + Sync,
) -> Result<Vec<T>, String> {
    use crate::roughing::parallel::ordered;
    #[cfg(feature = "profile-planning")]
    let done = {
        use crate::planning_profile::{absorb, capture, is_active};
        let profiled = is_active();
        let job = |i: usize, stop: &dyn CancelSignal| {
            if profiled && !is_active() {
                let (value, spans) = capture(|| job(i, stop));
                value.map(|v| (v, spans))
            } else {
                job(i, stop).map(|v| (v, Default::default()))
            }
        };
        ordered(count, workers, cancel, job, |_| Ok(())).map(|values| {
            values
                .into_iter()
                .map(|(value, spans)| {
                    absorb(spans);
                    value
                })
                .collect()
        })
    };
    #[cfg(not(feature = "profile-planning"))]
    let done = ordered(count, workers, cancel, job, |_| Ok(()));
    done.map_err(|e| {
        if e.contains("cancelled") {
            "parallel planning cancelled".into()
        } else {
            e.replace("roughing layer", "parallel planning")
        }
    })
}

/// What has been worked out before its turn.
pub(super) struct Ahead {
    pub(super) workers: usize,
    /// Passes after the current one, in order.
    passes: VecDeque<(usize, Lifted, Vec<Noted>)>,
    /// Steps of the current pass, in order.
    steps: VecDeque<Noted>,
    /// The first cursor past what has been shared out of the current pass.
    until: usize,
    /// Parts of the least weight in the next window: as many as there are
    /// workers at first, so that the first move comes soon, then more, so that
    /// threads are started less often.
    parts: usize,
    /// Steps taken from those noted, and steps made by the plan itself while
    /// there were noted ones to take: apart for the two chordings
    /// (`Cutter::fine`), as arcs carried from one start seldom meet those
    /// carried from another.
    taken: [usize; 2],
    missed: [usize; 2],
}
impl Default for Ahead {
    fn default() -> Self {
        let workers = std::thread::available_parallelism().map_or(1, usize::from);
        Self::with(workers.min(MOST_WORKERS))
    }
}
impl Ahead {
    pub(super) fn with(workers: usize) -> Self {
        Self {
            workers,
            passes: VecDeque::new(),
            steps: VecDeque::new(),
            until: 0,
            parts: workers,
            taken: [0; 2],
            missed: [0; 2],
        }
    }
    fn grow(&mut self) {
        self.parts = (2 * self.parts).min(8 * self.workers);
    }
    /// The steps noted were made on another pass than the current one.
    fn forget_pass(&mut self) {
        self.steps.clear();
        self.until = 0;
    }
    /// Pass `row`, lifted as it now is, in the chords it is cut in.
    pub(super) fn lift(
        &mut self,
        course: &Course<'_>,
        row: usize,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        self.forget_pass();
        if course.passes.is_empty() {
            return course.lift_row(row, scratch, cancel);
        }
        let pass = &course.passes[row];
        if let Some(Some(finer)) = course.finer.get(row) {
            return self.choose(course, pass, finer, scratch, cancel);
        }
        self.lift_pass(course, pass, course.rules.leaves_room(), scratch, cancel)
    }
    fn lift_pass(
        &self,
        course: &Course<'_>,
        pass: &[[f64; 2]],
        fine: bool,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        if self.workers > 1 && pass.len() > LIFT_PART {
            return course.lift_together(pass, fine, self.workers, cancel);
        }
        course.lift_pass(pass, fine, scratch, cancel)
    }
    /// A pass that is chorded twice (`ParallelPlan::finer_passes`), lifted and
    /// planned in the chords that take fewer moves (#23), or in those of the
    /// two that can be planned. The finer chords
    /// leave room for arcs; where none is fitted, or too few to pay for the
    /// finer chords between them, the pass is cut in its own chords, move for
    /// move as without `fit_arcs`, so the option adds no blocks. Both are the
    /// same stretch of the same curve and lie within the path error of it, so
    /// whichever is cut beside whichever, the passes stay the stepover apart
    /// to within that error.
    ///
    /// Each chording is planned only where it can be the one cut: the finer
    /// one where the pass has a run an arc can be fitted to, the pass's own
    /// where it could take fewer moves (`least_moves`). The work counted is
    /// that of all that was planned, cut or not.
    fn choose(
        &mut self,
        course: &Course<'_>,
        pass: &[[f64; 2]],
        finer: &[[f64; 2]],
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let op = course.rules.op;
        let mut work = SurfaceWork::default();
        let planned = self
            .lift_pass(course, finer, true, scratch, cancel)
            .and_then(|mut fine| {
                work += fine.work;
                if op.fit_helices || has_level_run(&fine.vertices, 16. * op.tolerance_mm) {
                    fine.planned = Some(self.plan(course, &fine, scratch, &mut work, cancel)?);
                }
                Ok(fine)
            });
        let mut lifted = match planned {
            Ok(fine) => fine,
            Err(why) if cancel.is_cancelled() || why.contains("cancelled") => return Err(why),
            // As without `fit_arcs`, where that can be cut.
            Err(why) => {
                let own = self.plan_own(course, pass, scratch, &mut work, cancel)?;
                self.forget_pass();
                return own.map(|own| Lifted { work, ..own }).ok_or(why);
            }
        };
        let least = least_moves(pass, op.tolerance_mm);
        if lifted
            .planned
            .as_ref()
            .is_none_or(|p| p.cuts.len() >= least)
            && let Some(own) = self.plan_own(course, pass, scratch, &mut work, cancel)?
            && own.pays_over(&lifted)
        {
            lifted = own;
        }
        self.forget_pass();
        lifted.work = work;
        Ok(lifted)
    }
    /// The pass in its own chords (at the whole path error, as it is cut
    /// without `fit_arcs`), planned to its end. None where that cannot be
    /// planned: the finer chords of the same pass, proven on their own, then
    /// stand. A cancelled plan is no such answer and is passed on.
    pub(super) fn plan_own(
        &mut self,
        course: &Course<'_>,
        pass: &[[f64; 2]],
        scratch: &Scratch,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Lifted>, String> {
        let planned = self
            .lift_pass(course, pass, false, scratch, cancel)
            .and_then(|mut own| {
                *work += own.work;
                own.planned = Some(self.plan(course, &own, scratch, work, cancel)?);
                Ok(own)
            });
        match planned {
            Ok(own) => Ok(Some(own)),
            Err(why) if cancel.is_cancelled() || why.contains("cancelled") => Err(why),
            Err(_) => Ok(None),
        }
    }
    /// Every move of a lifted pass, from the tool at its first vertex to its
    /// end. `work` is added to even where the pass is refused.
    pub(super) fn plan(
        &mut self,
        course: &Course<'_>,
        lifted: &Lifted,
        scratch: &Scratch,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Planned, String> {
        self.forget_pass();
        let cutter = Cutter {
            rules: course.rules,
            vertices: &lifted.vertices,
            fine: lifted.fine,
            scratch,
        };
        let mut planned = Planned {
            cuts: VecDeque::new(),
            cutting: 0,
            tally: Tally::default(),
        };
        let mut state = cutter.expected(0);
        loop {
            let step = self.step(&cutter, &state, cancel)?;
            *work += step.tally.work;
            planned.tally.add_planned(&step.tally);
            let Some(moved) = step.moved else {
                return Ok(planned);
            };
            // As `ParallelPlan::emit`: a line too short to be a move is none,
            // and any other must be one that can be moved along. An arc was
            // asked that when it was fitted.
            let line = moved.curve.is_none();
            if !(line && already_there(state.position, moved.end)) {
                if line {
                    let (start, end) = (state.position, moved.end);
                    Curve::Line { start, end }.prepare(course.rules.op.tolerance_mm)?;
                }
                planned.cutting += usize::from(moved.kind == MoveKind::Cut);
                planned.cuts.push_back(moved);
                let n = planned.cuts.len();
                if n.is_multiple_of(MEMORY_CHECK) {
                    let bytes = n as u128 * std::mem::size_of::<Moved>() as u128;
                    crate::resources::check_memory(bytes, "planned finishing cuts")?;
                }
            }
            state = step.after;
        }
    }
    /// Pass `row`, lifted; the short passes that follow it are lifted and cut
    /// with it.
    pub(super) fn pass(
        &mut self,
        course: &Course<'_>,
        row: usize,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.lift");
        while self.passes.front().is_some_and(|(r, ..)| *r < row) {
            self.passes.pop_front();
        }
        if self.workers > 1 && self.passes.front().is_none_or(|(r, ..)| *r != row) {
            self.passes.clear();
            // As many passes as fill the window, all short enough to be parts.
            let (mut rows, mut total) = (vec![], 0.);
            for r in row..course.rows {
                let weight = course.weight(r);
                if weight > WHOLE || total >= PART * self.parts as f64 {
                    break;
                }
                total += weight;
                rows.push(r);
            }
            if rows.len() > 1 && total >= PART {
                let passes = spread(rows.len(), self.workers, cancel, |i, stop| {
                    course.whole_pass(rows[i], &Signal(stop))
                })?;
                for (r, pass) in rows.into_iter().zip(passes) {
                    if let Some((lifted, steps)) = pass {
                        self.passes.push_back((r, lifted, steps));
                    }
                }
                self.grow();
            }
        }
        if self.passes.front().is_some_and(|(r, ..)| *r == row)
            && let Some((_, lifted, steps)) = self.passes.pop_front()
        {
            self.steps = steps.into();
            self.until = lifted.vertices.len();
            return Ok(lifted);
        }
        self.lift(course, row, scratch, cancel)
    }
    /// The step from `state`, made now or taken from those noted.
    pub(super) fn step(
        &mut self,
        cutter: &Cutter<'_>,
        state: &CutState,
        cancel: &impl CancelSignal,
    ) -> Result<Step, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.step");
        if self.workers <= 1 {
            return cutter.step(state, cancel);
        }
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        let mut found = self.find(state);
        if found.is_none() && state.cursor >= self.until {
            self.share_out(cutter, state, cancel)?;
            found = self.find(state);
        }
        let Some(at) = found else {
            self.missed[usize::from(cutter.fine)] += usize::from(!self.steps.is_empty());
            return cutter.step(state, cancel);
        };
        // Taken only once nothing can stop the move any more: a run cancelled
        // here goes on with this very step.
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        self.taken[usize::from(cutter.fine)] += 1;
        self.steps.drain(..at);
        self.steps
            .pop_front()
            .map_or_else(|| cutter.step(state, cancel), |noted| Ok(noted.step))
    }
    /// Where among the noted steps the one from `state` is.
    fn find(&self, state: &CutState) -> Option<usize> {
        self.steps
            .iter()
            .take_while(|noted| noted.before.cursor <= state.cursor)
            .position(|noted| noted.before.is(state))
    }
    /// Share out the pass from `state` on: the first part from there, each
    /// further one from the vertex where the one before it ends.
    fn share_out(
        &mut self,
        cutter: &Cutter<'_>,
        state: &CutState,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let vertices = cutter.vertices;
        self.steps.clear();
        // Expectations that go wrong more often than not are not worth their
        // threads: chords merged two by two from an odd vertex never meet
        // those merged from an even one.
        let fine = usize::from(cutter.fine);
        if self.missed[fine] > 256 && self.missed[fine] > self.taken[fine] {
            self.until = vertices.len();
            return Ok(());
        }
        let mut starts = vec![state.cursor];
        let (mut total, mut part, mut end) = (0., 0., state.cursor);
        while end + 1 < vertices.len() {
            let (a, b) = (vertices[end], vertices[end + 1]);
            let more = weight([a[0], a[1]], [b[0], b[1]], cutter.radius);
            (total, part) = (total + more, part + more);
            end += 1;
            // A part ends at a corner where one is not too far: chords are
            // never merged across it, so the expectation there comes right.
            let corner = vertices
                .get(end + 1)
                .is_none_or(|c| xy_off_chord(b, a, *c) > cutter.off_chord());
            if part < PART || !(corner || part >= LONGEST) {
                continue;
            }
            starts.push(end);
            part = 0.;
            if starts.len() > self.workers && total >= PART * self.parts as f64 {
                break;
            }
        }
        // The last start is where the window ends: the pass's end where it
        // was reached.
        if starts.last() != Some(&end) {
            starts.push(end);
        }
        if starts.len() <= 2 {
            // One part: no better than making its steps in turn.
            self.until = end + 1;
            return Ok(());
        }
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.window");
        let (rules, chording) = (cutter.rules, cutter.fine);
        let parts = spread(starts.len() - 1, self.workers, cancel, |i, stop| {
            let from = (i == 0).then_some(state);
            rules.stretch(
                vertices,
                chording,
                from,
                starts[i],
                starts[i + 1],
                &Signal(stop),
            )
        })?;
        self.steps = parts.into_iter().flatten().collect();
        self.until = end + 1;
        self.grow();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
