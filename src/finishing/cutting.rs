//! The cutting moves of a finishing pass (`ParallelPlan`): from the pass lifted
//! onto the part to the lines and arcs the tool follows, each proven clear of
//! the part and within the path error of it.
//!
//! None of this depends on the stock, on a motion's number or on anything the
//! plan has reported: a move follows from the part, the operation, the pass and
//! where the cutting of the pass stands (`CutState`), and from nothing else.
//! `Cutter::step` is that function. It changes nothing: it returns the move, the
//! state after it and what it adds to the report, and `ParallelPlan` takes all
//! three when the move is made. A step cancelled halfway leaves the state as it
//! was, and a step may be worked out before its turn (`ahead`): it is the same
//! step.
use super::*;
use crate::surface::{Bearing, Contact};
use std::cell::RefCell;

/// Which facets a query of the flat-area index has seen, and its stamp.
pub(super) type Scratch = RefCell<(Vec<u32>, u32)>;

#[derive(Clone, Copy)]
struct Segment {
    a: Vec3,
    b: Vec3,
    depth: usize,
}
/// A flat or bull-nose end mill over the part, its reference point at the
/// tip: exact contacts with the triangles (the flat-area index).
pub(super) struct FlatContact {
    pub(super) index: crate::flat::Index,
    /// Contact cutter (radius and corner plus the offset) and the offset lift.
    pub(super) radius: f64,
    pub(super) corner: f64,
    pub(super) lift: f64,
    /// The no-gouge cutter and lift (without stock to leave).
    pub(super) guard_radius: f64,
    pub(super) guard_corner: f64,
    pub(super) guard_lift: f64,
    /// A flat end mill (no corner): moving contacts are exact capsule maxima.
    pub(super) flat: bool,
}
impl FlatContact {
    /// A cutter of `radius` with a `corner` radius (0: a flat end mill) over
    /// the part, planned `inflated` in place of its radius and leaving the
    /// `axial` stock on floors.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn new(
        op: &ParallelOperation,
        mesh: &SurfaceMesh,
        radius: f64,
        corner: f64,
        inflated: f64,
        axial: f64,
        guard: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        // The offset cutter (grown by the offset in every direction) has its
        // radius and corner grown, and its tip lowered, by it.
        let offset = inflated - radius;
        let guard_offset = mesh.surface_error_mm + 2. * guard;
        let grow = |c: f64, by: f64| if c == 0. { 0. } else { c + by };
        Ok(Self {
            index: crate::flat::Index::new(mesh, op.floor_z_mm, radius, cancel)?,
            radius: inflated,
            corner: grow(corner, offset),
            // The tip's lift is the axial stock (#618); the radius and
            // corner grow by the radial.
            lift: axial + mesh.surface_error_mm + op.safety_margin_mm,
            guard_radius: radius + guard_offset,
            guard_corner: grow(corner, guard_offset),
            guard_lift: guard_offset,
            flat: corner == 0.,
        })
    }
    /// Room for the queries of one thread.
    pub(super) fn scratch(&self) -> Scratch {
        RefCell::new((vec![0; self.index.len()], 0))
    }
    fn max(&self, a: [f64; 2], b: [f64; 2], r: f64, scratch: &Scratch) -> f64 {
        let mut s = scratch.borrow_mut();
        let (seen, stamp) = &mut *s;
        self.index.max_height(a, b, r, seen, stamp)
    }
    fn bull(&self, xy: [f64; 2], r: f64, rc: f64, scratch: &Scratch) -> f64 {
        let mut s = scratch.borrow_mut();
        let (seen, stamp) = &mut *s;
        self.index.max_bull(xy, r, rc, seen, stamp)
    }
    /// Tip height resting on the offset part at `xy`.
    pub(super) fn tip(&self, xy: [f64; 2], scratch: &Scratch) -> f64 {
        if self.flat {
            self.max(xy, xy, self.radius, scratch) + self.lift
        } else {
            self.bull(xy, self.radius, self.corner, scratch) + self.lift
        }
    }
    /// Proven: the cutter moving straight from tip `a` to tip `b` stays
    /// above the part (per triangle, the exact maximum of the concave
    /// contact-minus-tip difference along the chord).
    fn clear(&self, a: Vec3, b: Vec3, scratch: &Scratch) -> bool {
        let mut s = scratch.borrow_mut();
        let (seen, stamp) = &mut *s;
        let corner = if self.flat { 0. } else { self.guard_corner };
        self.index.bull_chord_clear(
            a,
            b,
            self.guard_radius,
            corner,
            self.guard_lift,
            seen,
            stamp,
        )
    }
    /// How far the chord rises above the offset surface, sampled at seven
    /// interior points (not a certificate; the gouge check is).
    fn sampled_excess(&self, a: Vec3, b: Vec3, scratch: &Scratch) -> f64 {
        (1..8)
            .map(|k| {
                let t = k as f64 / 8.;
                let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                a[2] + t * (b[2] - a[2]) - self.tip(p, scratch)
            })
            .fold(0., f64::max)
    }
}
/// Where the cutting of a pass stands between two of its moves.
#[derive(Clone)]
pub(super) struct CutState {
    /// The tool's tip.
    pub(super) position: Vec3,
    /// The next vertex of the pass not yet taken up.
    pub(super) cursor: usize,
    /// Segments split off between vertices, the next one last.
    stack: Vec<Segment>,
    /// The next segment with its certificate, where the last move looked at
    /// it and did not take it.
    prepared: Option<(Segment, Option<f64>)>,
    /// The second leg of a vertical transition.
    transition: Option<(Vec3, MoveKind)>,
    /// The facet a ball last rested on (`Search::near`).
    near: Option<usize>,
}
impl CutState {
    /// The tool at `position`, about to cut from the pass's vertex `cursor`.
    pub(super) fn at(position: Vec3, cursor: usize) -> Self {
        Self {
            position,
            cursor,
            stack: vec![],
            prepared: None,
            transition: None,
            near: None,
        }
    }
    /// The same state, to the last bit: every step from the one is the step
    /// from the other.
    pub(super) fn is(&self, other: &Self) -> bool {
        let point = |a: Vec3, b: Vec3| a.map(f64::to_bits) == b.map(f64::to_bits);
        let segment =
            |a: &Segment, b: &Segment| a.depth == b.depth && point(a.a, b.a) && point(a.b, b.b);
        self.cursor == other.cursor
            && self.near == other.near
            && point(self.position, other.position)
            && self.stack.len() == other.stack.len()
            && self
                .stack
                .iter()
                .zip(&other.stack)
                .all(|(a, b)| segment(a, b))
            && match (&self.prepared, &other.prepared) {
                (Some((a, e)), Some((b, f))) => {
                    segment(a, b) && e.map(f64::to_bits) == f.map(f64::to_bits)
                }
                (None, None) => true,
                _ => false,
            }
            && match (self.transition, other.transition) {
                (Some((a, k)), Some((b, l))) => k == l && point(a, b),
                (None, None) => true,
                _ => false,
            }
    }
}
/// The surface queries made on the way to a result: what they looked at, and
/// the facet the ball last rested on, where the next query a little way on
/// starts looking (`PreparedSurface::contact_near`). The facet only says where
/// to look, so no result depends on it; what is looked at does, so it is part
/// of the state, and `work` comes out the same however the steps are shared
/// out.
#[derive(Clone, Copy, Default)]
struct Search {
    work: SurfaceWork,
    near: Option<usize>,
}
/// One cutting move, to the tool's tip at `end`: a line, or `curve`.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Moved {
    pub(super) end: Vec3,
    pub(super) kind: MoveKind,
    pub(super) curve: Option<Curve>,
}
impl Moved {
    /// A move planned before the pass was entered, from where the tool is.
    /// The way to a pass's start ends within `MIN_LINE_MM` of it, not always
    /// on it to the bit (a ramp whose last point is there already:
    /// `ParallelPlan::emit`), and a curve starts where the one before it
    /// ended.
    pub(super) fn starting_at(&self, tip: Vec3) -> Self {
        let mut moved = self.clone();
        match &mut moved.curve {
            Some(Curve::Arc {
                start,
                end,
                center,
                plane,
                ..
            }) => {
                let w = plane.axes()[2];
                *start = tip;
                end[w] = tip[w];
                center[w] = tip[w];
                moved.end = *end;
            }
            Some(Curve::Helix {
                start,
                center,
                plane,
                ..
            }) => {
                let w = plane.axes()[2];
                *start = tip;
                center[w] = tip[w];
            }
            Some(Curve::Line { .. }) | None => {}
        }
        moved
    }
}
/// What a step adds to the report.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Tally {
    pub(super) work: SurfaceWork,
    reused_segments: usize,
    adaptive_splits: usize,
    compacted_vertices: usize,
    vertical_transitions: usize,
    max_transition_height_mm: f64,
    excess_mm: Option<f64>,
    fitted_arcs: usize,
    fitted_helices: usize,
}
impl Tally {
    /// The arc or helix a move is, if it is one.
    pub(super) fn fitted(curve: Option<&Curve>) -> Self {
        let helix = matches!(curve, Some(Curve::Helix { .. }));
        let arc = matches!(curve, Some(Curve::Arc { .. }));
        Self {
            fitted_arcs: usize::from(arc || helix),
            fitted_helices: usize::from(helix),
            ..Self::default()
        }
    }
    /// What the steps of a pass planned before it is entered add besides the
    /// work, counted when it is done, and the arcs, counted as they are cut.
    pub(super) fn add_planned(&mut self, step: &Self) {
        self.reused_segments += step.reused_segments;
        self.adaptive_splits += step.adaptive_splits;
        self.compacted_vertices += step.compacted_vertices;
        self.vertical_transitions += step.vertical_transitions;
        self.max_transition_height_mm = self
            .max_transition_height_mm
            .max(step.max_transition_height_mm);
        if let Some(excess) = step.excess_mm {
            self.excess_mm = Some(self.excess_mm.map_or(excess, |w| w.max(excess)));
        }
    }
    pub(super) fn add_to(&self, report: &mut ParallelReport) {
        report.work += self.work;
        report.reused_segments += self.reused_segments;
        report.adaptive_splits += self.adaptive_splits;
        report.compacted_vertices += self.compacted_vertices;
        report.vertical_transitions += self.vertical_transitions;
        report.max_transition_height_mm = report
            .max_transition_height_mm
            .max(self.max_transition_height_mm);
        report.fitted_arcs += self.fitted_arcs;
        report.fitted_helices += self.fitted_helices;
        // The report has the one its cutter has: certified for a ball,
        // sampled for a flat or bull-nose end.
        if let Some(excess) = self.excess_mm {
            for worst in [
                &mut report.max_certified_path_excess_mm,
                &mut report.max_sampled_path_excess_mm,
            ] {
                *worst = worst.map(|w| w.max(excess));
            }
        }
    }
}
/// A move, where the cutting stands after it and what it adds to the report.
/// No move: the pass is cut to its end.
pub(super) struct Step {
    pub(super) moved: Option<Moved>,
    pub(super) after: CutState,
    pub(super) tally: Tally,
}
/// A chord against the offset surface (`Cutter::measure`).
struct Measured {
    /// The reference height at the chord's middle.
    mid_z: f64,
    /// The chord's excess over the offset surface: certified for a ball,
    /// sampled for a flat.
    excess: Option<f64>,
    /// What the ball rests on there.
    bearing: Option<Bearing>,
}
/// Points a pass is lifted at before `Search::near` is forgotten.
pub(super) const LIFT_RUN: usize = 32;
/// An arc or helix in place of the segments up to vertex `cursor`.
struct Fitted {
    end: Vec3,
    curve: Curve,
    cursor: usize,
    excess: f64,
}
/// The first of `counts`, the longest first, that `fit` fits a curve to. Where
/// a longer one failed before it, the length is searched for between the two by
/// halving, to carry the curve as far as it cleanly fits. No run of fewer than
/// four vertices is tried.
fn furthest(
    counts: impl IntoIterator<Item = usize>,
    mut fit: impl FnMut(usize) -> Result<Option<Fitted>, String>,
) -> Result<Option<Fitted>, String> {
    let mut failed = None;
    for count in counts {
        if count < 4 {
            break;
        }
        let Some(mut best) = fit(count)? else {
            failed = Some(count);
            continue;
        };
        let (mut low, mut high) = (count, failed.unwrap_or(count));
        while low + 1 < high {
            let middle = (low + high) / 2;
            if let Some(longer) = fit(middle)? {
                low = middle;
                best = longer;
            } else {
                high = middle;
            }
        }
        return Ok(Some(best));
    }
    Ok(None)
}
/// Whether the tool at `from` is already at `end`: no motion line is that
/// short (1e-9 mm). Two passes whose end and start coincide but for rounding
/// (Project paths, flow rows) link without a move.
pub(super) fn already_there(from: Vec3, end: Vec3) -> bool {
    let d = (0..3)
        .map(|k| (end[k] - from[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    end == from || d < 1e-9
}

/// What every move of the plan is worked out from. Shared between threads.
#[derive(Clone, Copy)]
pub(super) struct Rules<'a> {
    pub(super) op: &'a ParallelOperation,
    pub(super) spec: &'a StockSpec,
    pub(super) surface: &'a PreparedSurface,
    /// Flat or bull-nose end mill contact (None: a ball, through `surface`).
    pub(super) flat: Option<&'a FlatContact>,
    pub(super) tip_offset: f64,
    pub(super) radius: f64,
    pub(super) inflated: f64,
    pub(super) protected: f64,
    pub(super) shift: f64,
    pub(super) axis: usize,
    /// Each move's depth is checked against the stock (`move_depth`).
    pub(super) deep: bool,
}
impl Rules<'_> {
    /// Whether a row is given more vertices than its ends, for arcs
    /// (`Cutter::row_vertices`).
    pub(super) fn dense_rows(&self) -> bool {
        fine_chords(self.op)
            && self.op.pattern.is_raster()
            && self.op.pass_angle_deg.is_none()
            && self.flat.is_none()
    }
    /// Whether a pass chorded once leaves part of the path error unspent
    /// (`Cutter::fine`). A curve given in plan is chorded at the whole of it.
    pub(super) fn leaves_room(&self) -> bool {
        fine_chords(self.op) && !chorded_pattern(&self.op.pattern)
    }
}
/// The rules, the pass they are applied to and one thread's scratch.
pub(super) struct Cutter<'a> {
    pub(super) rules: Rules<'a>,
    /// The pass, lifted onto the part (`ParallelPlan::vertices`).
    pub(super) vertices: &'a [Vec3],
    /// Whether the pass leaves part of the path error for fitting arcs and
    /// merging chords. A pass chorded at the whole path error does not: an
    /// arc or a merge there would spend it twice.
    pub(super) fine: bool,
    pub(super) scratch: &'a Scratch,
}
impl<'a> std::ops::Deref for Cutter<'a> {
    type Target = Rules<'a>;
    fn deref(&self) -> &Rules<'a> {
        &self.rules
    }
}
impl Cutter<'_> {
    /// The tool's reference height resting on the offset part at `xy`.
    pub(super) fn contact_z(
        &self,
        xy: [f64; 2],
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        let mut search = Search::default();
        let z = self.height(xy, &mut search, cancel);
        *work += search.work;
        z
    }
    fn height(
        &self,
        xy: [f64; 2],
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        match self.flat {
            Some(f) => Ok(f.tip(xy, self.scratch)),
            None => Ok(self.rest(xy, self.inflated, search, cancel)?.center_z + self.shift),
        }
    }
    /// A ball of `radius` at rest at `xy`.
    fn rest(
        &self,
        xy: [f64; 2],
        radius: f64,
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<Contact, String> {
        let contact =
            self.surface
                .contact_near(xy, radius, search.near, &mut search.work, cancel)?;
        search.near = contact.facet().or(search.near);
        Ok(contact)
    }
    /// The pass's points lifted onto the offset part. The facet to look near
    /// is forgotten every `LIFT_RUN` points, so that what is looked at does
    /// not depend on how the points are shared out.
    pub(super) fn lift(
        &self,
        points: &[[f64; 2]],
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Vec3>, String> {
        let mut lifted = Vec::with_capacity(points.len());
        for run in points.chunks(LIFT_RUN) {
            let mut search = Search::default();
            for p in run {
                lifted.push([p[0], p[1], self.height(*p, &mut search, cancel)?]);
            }
            *work += search.work;
        }
        Ok(lifted)
    }
    /// Proven: the move between reference points `a` and `b` does not gouge.
    pub(super) fn clear(
        &self,
        a: Vec3,
        b: Vec3,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        self.clear_over(a, b, None, work, cancel)
    }
    /// `clear`, told what the ball rests on under the move.
    fn clear_over(
        &self,
        a: Vec3,
        b: Vec3,
        bearing: Option<Bearing>,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        match self.flat {
            Some(f) => {
                if cancel.is_cancelled() {
                    return Err("parallel planning cancelled".into());
                }
                Ok(f.clear(a, b, self.scratch))
            }
            // Proven on the path before its shift to the axial stock (#618),
            // exactly as without one: the moved path is that one translated.
            None => self.surface.segment_clear_over(
                [a[0], a[1], a[2] - self.shift],
                [b[0], b[1], b[2] - self.shift],
                self.protected,
                bearing,
                work,
                cancel,
            ),
        }
    }
    /// The chord between reference points `a` and `b` against the offset
    /// surface at its middle.
    fn measure(
        &self,
        a: Vec3,
        b: Vec3,
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<Measured, String> {
        let xy = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
        if let Some(f) = self.flat {
            return Ok(Measured {
                mid_z: f.tip(xy, self.scratch),
                excess: Some(f.sampled_excess(a, b, self.scratch)),
                bearing: None,
            });
        }
        let contact = self.rest(xy, self.inflated, search, cancel)?;
        Ok(Measured {
            mid_z: contact.center_z + self.shift,
            excess: self.path_excess(a, b, contact, &mut search.work, cancel)?,
            bearing: contact.bearing(xy),
        })
    }
    fn path_excess(
        &self,
        a: Vec3,
        b: Vec3,
        contact: Contact,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Option<f64>, String> {
        // Measured against the offset part the ball rests on: the chord
        // before its shift to the axial stock (#618).
        let (a, b) = (
            [a[0], a[1], a[2] - self.shift],
            [b[0], b[1], b[2] - self.shift],
        );
        let original = self.surface.excess_bound(a, b, contact, self.inflated);
        if original.is_some_and(|e| e <= self.op.path_error_mm) {
            return Ok(original);
        }
        Ok(self
            .surface
            .horizontal_excess_bound(a, b, self.inflated, self.op.path_error_mm, work, cancel)?
            .or(original))
    }
    fn transition_corner(s: Segment) -> Vec3 {
        if s.b[2] > s.a[2] {
            [s.a[0], s.a[1], s.b[2]]
        } else {
            [s.b[0], s.b[1], s.a[2]]
        }
    }
    /// How far from a merged chord, in XY, a vertex it leaves out may lie.
    ///
    /// Vertices on one straight line are merged. Where the pass leaves part of
    /// the path error for it (`fine`), that part goes to merging chords no arc
    /// was fitted to: a chord may leave out vertices up to that far from it,
    /// as the curve is within the rest of the chords it was given as (#23):
    /// `FINE_CHORD` of the path error for a pattern chorded that fine, a
    /// quarter for the others. A pass in its own chords has spent the whole
    /// path error on them: only points on the merged chord are left out, with
    /// and without `fit_arcs`.
    pub(super) fn off_chord(&self) -> f64 {
        if !self.fine {
            self.op.tolerance_mm
        } else if chorded_pattern(&self.op.pattern) {
            (1. - FINE_CHORD) * self.op.path_error_mm
        } else {
            0.75 * self.op.path_error_mm
        }
    }
    /// The next move of the pass from `state`.
    pub(super) fn step(
        &self,
        state: &CutState,
        cancel: &impl CancelSignal,
    ) -> Result<Step, String> {
        let mut search = Search {
            work: SurfaceWork::default(),
            near: state.near,
        };
        let Some(arc) = self.fitted_cut(state, &mut search, cancel)? else {
            return self.next_cut(state, search, cancel);
        };
        let arcs = Tally::fitted(Some(&arc.curve));
        Ok(Step {
            moved: Some(Moved {
                end: arc.end,
                kind: MoveKind::Cut,
                curve: Some(arc.curve),
            }),
            after: CutState {
                near: search.near,
                ..CutState::at(arc.end, arc.cursor)
            },
            tally: Tally {
                work: search.work,
                excess_mm: Some(arc.excess),
                ..arcs
            },
        })
    }
    /// Try a bounded run of whole lifted segments. The tube enclosing the
    /// arc is checked with an enlarged protected ball and a smaller contact
    /// ball. These bound gouge and path excess at every point of the arc,
    /// without sampling the arc or spending the same error allowance twice.
    fn fitted_cut(
        &self,
        state: &CutState,
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Fitted>, String> {
        if !self.op.fit_arcs
            || !self.fine
            || self.flat.is_some()
            || self.shift != 0.
            || (self.op.pattern.is_raster() && self.op.pass_angle_deg.is_some())
            || self.op.limits.is_some()
            || self.op.rest_threshold_mm.is_some()
            || self.deep
            || (self.op.slope_from_deg, self.op.slope_to_deg) != (0., 90.)
            || state.transition.is_some()
            || !state.stack.is_empty()
        {
            return Ok(None);
        }
        let budget = (self.op.path_error_mm / 2.).min((self.inflated - self.protected) / 2.);
        if budget <= 0. {
            return Ok(None);
        }
        // Where the run starts: the vertex the tool is at. After a line,
        // `next_cut` has the segment that follows it ready
        // (`CutState::prepared`) and the cursor on that segment's end, so the
        // tool is at the vertex before the cursor; an arc from there takes
        // that segment's place. (Refusing while a segment was ready meant no
        // arc was ever tried after the first line of a pass, #23.)
        let first = if state.prepared.is_some() {
            let Some(first) = state.cursor.checked_sub(1) else {
                return Ok(None);
            };
            first
        } else {
            state.cursor
        };
        let vertices = &self.vertices[first..];
        let Some(&start) = vertices.first() else {
            return Ok(None);
        };
        // A run at one height: to within rounding. The heights of a pass
        // lifted onto a level face come out a few 1e-15 mm apart (each is
        // its own contact solution), and asking them to be equal to the bit
        // left a circle on a flat top as chords. What they differ by is
        // added to the arc's band below, so it is paid for like the arc's
        // own distance from the run.
        let level = 16. * self.op.tolerance_mm;
        if start[0] != state.position[0]
            || start[1] != state.position[1]
            || (start[2] - self.tip_offset - state.position[2]).abs() > level
        {
            return Ok(None);
        }
        if self.op.pattern.is_raster() {
            return self.fitted_row_arc(state, first, budget, level, search, cancel);
        }
        // With `fit_helices` a run need not be level (#40): a turn that
        // climbs evenly is a helix, fitted below with its height linear in
        // the angle.
        let n = if self.op.fit_helices {
            vertices.len().min(FITTED_RUN)
        } else {
            0
        };
        // The level run from here, as before: tried at its own lengths too,
        // so a level stretch that a climb follows is fitted whole.
        let flat = vertices
            .iter()
            .take(FITTED_RUN)
            .take_while(|p| (p[2] - start[2]).abs() <= level)
            .count();
        let mut counts: Vec<usize> = [n, flat]
            .into_iter()
            .flat_map(|n| [1, 2, 4, 8, 16].map(|k| n.div_ceil(k)))
            .collect();
        if flat >= 5 {
            counts.push(flat - 1);
        }
        counts.sort_unstable_by(|a, b| b.cmp(a));
        counts.dedup();
        // A shorter attempt keeps the same start and never consumes a
        // segment until an arc has been proved.
        let fitted = furthest(counts, |count| {
            let vertices = &vertices[..count];
            let xy: Vec<_> = vertices.iter().map(|p| [p[0], p[1]]).collect();
            let Some((center, sweep, band)) = arc_band(&xy, budget) else {
                return Ok(None);
            };
            // The arc starts at the height the tool is at. A level run
            // (its last vertex within rounding of that height) is cut as an
            // arc at that height. Any other is cut as a helix to the last
            // vertex's height, the height linear in the angle about the
            // centre; `rise` is the most the run's chords are off that in
            // height: the most a vertex is, and, along a chord, where the
            // angle about the centre is not linear in the way along the
            // chord (by less than 0.045 of the chord's angle for chords of
            // up to a quarter turn, which `arc_band` holds them to), a
            // twentieth of the height the helix gains over that chord.
            let height = state.position[2] + self.tip_offset;
            let last = vertices[count - 1][2];
            let climb = if (last - height).abs() <= level {
                0.
            } else {
                last - height
            };
            let mut turned = 0.;
            let mut rise: f64 = 0.;
            for w in vertices.windows(2) {
                let [a, b] = std::array::from_fn(|i| [w[i][0] - center[0], w[i][1] - center[1]]);
                let angle = metallic::atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1]);
                turned += angle;
                let on_helix = height + climb * (turned / sweep).clamp(0., 1.);
                rise = rise.max((w[1][2] - on_helix).abs() + 0.05 * (climb * angle / sweep).abs());
            }
            let band = band + rise;
            if band > budget {
                return Ok(None);
            }
            let Some(maximum) = self.run_excess(vertices, band, level, search, cancel)? else {
                return Ok(None);
            };
            let end = [
                vertices[count - 1][0],
                vertices[count - 1][1],
                state.position[2] + climb,
            ];
            let curve = if climb == 0. {
                Curve::Arc {
                    start: state.position,
                    end,
                    center: [center[0], center[1], end[2]],
                    plane: Plane::Xy,
                    sweep_rad: sweep,
                }
            } else {
                Curve::Helix {
                    start: state.position,
                    end,
                    center: [center[0], center[1], state.position[2]],
                    plane: Plane::Xy,
                    sweep_rad: sweep,
                }
            };
            let Ok(prepared) = curve.prepare(self.op.tolerance_mm) else {
                return Ok(None);
            };
            let bounds = prepared.bounds();
            if (0..2).any(|k| {
                bounds.min[k] < self.spec.min_mm[k] - self.radius
                    || bounds.max[k] > self.spec.max_mm[k] + self.radius
            }) {
                return Ok(None);
            }
            Ok(Some(Fitted {
                end,
                curve,
                cursor: first + count - 1,
                excess: maximum,
            }))
        })?;
        if fitted.is_some() && cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        Ok(fitted)
    }

    /// The proof of a fitted run (`fitted_cut`): every chord of it clear of
    /// the part with the protected ball enlarged by `band`, and its excess
    /// over the part bounded with the contact ball reduced by it. The most
    /// excess of its chords, or None where a chord fails either.
    fn run_excess(
        &self,
        vertices: &[Vec3],
        band: f64,
        level: f64,
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<Option<f64>, String> {
        let mut maximum: f64 = 0.;
        for w in vertices.windows(2) {
            // On the machining base (beside the part, where the ball
            // rests on the floor plane and on no face) there is no face
            // to bound the chord against, and none is needed: the ball
            // can go no lower than the base, so the smaller contact
            // ball is the band below the chord and no more. (Without
            // this no arc was fitted beside a part: half the chords of
            // a spiral round a 60 x 50 mm block stayed lines, #40.)
            let on_base = w[0][2].max(w[1][2]) <= self.op.floor_z_mm + self.inflated + level;
            let middle = [(w[0][0] + w[1][0]) / 2., (w[0][1] + w[1][1]) / 2.];
            let under = if on_base {
                None
            } else {
                Some(self.rest(middle, self.inflated - band, search, cancel)?)
            };
            if !self.surface.segment_clear_over(
                w[0],
                w[1],
                self.protected + band,
                under.and_then(|contact| contact.bearing(middle)),
                &mut search.work,
                cancel,
            )? {
                return Ok(None);
            }
            let excess = if on_base {
                Some(band)
            } else if (w[0][2] - w[1][2]).abs() <= level {
                self.surface.horizontal_excess_bound(
                    w[0],
                    w[1],
                    self.inflated - band,
                    self.op.path_error_mm,
                    &mut search.work,
                    cancel,
                )?
            } else {
                // A chord that climbs: bounded over its whole length
                // against what supports the smaller ball at its middle
                // (`excess_bound`, as a line's own certificate is).
                // Where that support does not reach the chord's ends
                // (another facet under them) the chord is halved and
                // each half bounded against its own, as a line is
                // split: the chord is the same, only the proof is in
                // pieces.
                let mut whole = under;
                let mut pieces = vec![(w[0], w[1], 0u8)];
                let mut worst = Some(0f64);
                while let Some((a, b, depth)) = pieces.pop() {
                    let middle = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
                    let contact = match whole.take() {
                        Some(contact) => contact,
                        None => self.rest(middle, self.inflated - band, search, cancel)?,
                    };
                    let bound = self
                        .surface
                        .excess_bound(a, b, contact, self.inflated - band)
                        .filter(|e| *e <= self.op.path_error_mm);
                    match bound {
                        Some(e) => worst = worst.map(|w| w.max(e)),
                        None if depth < 6 => {
                            let m = [middle[0], middle[1], (a[2] + b[2]) / 2.];
                            pieces.push((a, m, depth + 1));
                            pieces.push((m, b, depth + 1));
                        }
                        None => {
                            worst = None;
                            break;
                        }
                    }
                }
                worst
            };
            let Some(excess) = excess.filter(|e| *e <= self.op.path_error_mm) else {
                return Ok(None);
            };
            maximum = maximum.max(excess);
        }
        Ok(Some(maximum))
    }

    /// A row of an axis raster as arcs in its own vertical plane (#39): a
    /// row over a cylinder, a fillet or a dome is circular arcs there (G18
    /// for rows along X, G19 for rows along Y). The fit and the proof are
    /// `fitted_cut`'s, in that plane: the circle through the run's first,
    /// middle and last vertex, every vertex and chord within the band of
    /// it, and every chord proven with the band added.
    fn fitted_row_arc(
        &self,
        state: &CutState,
        first: usize,
        budget: f64,
        level: f64,
        search: &mut Search,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Fitted>, String> {
        let plane = if self.axis == 0 { Plane::Xz } else { Plane::Yz };
        let [u, v, w] = plane.axes();
        // The run stays in the row: where rows are joined into one pass
        // (`link_within_mm`), up to the link to the next row.
        let row = self.vertices[first][w];
        let n = self.vertices[first..]
            .iter()
            .take(FITTED_RUN)
            .take_while(|p| p[w] == row)
            .count();
        let counts = [1, 2, 4, 8, 16].map(|k| n.div_ceil(k));
        let fitted = furthest(counts, |count| {
            let run: Vec<Vec3> = self.vertices[first..first + count].to_vec();
            let flat: Vec<[f64; 2]> = run.iter().map(|p| [p[u], p[v]]).collect();
            let Some((center, sweep, band)) = arc_band(&flat, budget) else {
                return Ok(None);
            };
            let Some(maximum) = self.run_excess(&run, band, level, search, cancel)? else {
                return Ok(None);
            };
            let last = run[count - 1];
            let end = [last[0], last[1], last[2] - self.tip_offset];
            let mut centre = [0.; 3];
            centre[u] = center[0];
            centre[v] = center[1];
            // The fit is of the ball's centres; the motion is the tip's.
            centre[2] -= self.tip_offset;
            centre[w] = state.position[w];
            let curve = Curve::Arc {
                start: state.position,
                end,
                center: centre,
                plane,
                sweep_rad: sweep,
            };
            let Ok(prepared) = curve.prepare(self.op.tolerance_mm) else {
                return Ok(None);
            };
            let bounds = prepared.bounds();
            if (0..2).any(|k| {
                bounds.min[k] < self.spec.min_mm[k] - self.radius
                    || bounds.max[k] > self.spec.max_mm[k] + self.radius
            }) {
                return Ok(None);
            }
            Ok(Some(Fitted {
                end,
                curve,
                cursor: first + count - 1,
                excess: maximum,
            }))
        })?;
        if fitted.is_some() && cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        Ok(fitted)
    }

    /// With `fit_arcs`, a raster row is given the vertices an arc can be
    /// fitted to before it is cut (#39). A row is otherwise two points,
    /// split as it is cut wherever the path error needs it, and those splits
    /// are not vertices: the fit never saw them. Here the row is taken at
    /// points a cutter radius apart and each stretch is halved while the
    /// ball's height at its middle is more than a quarter of the arc's band
    /// off the chord's (down to a thirty-second of the radius, which is as
    /// far as a wall is followed). Chords that fine fit inside an arc's
    /// band; where no arc fits they are merged again as far as the path
    /// error allows (`next_cut`), so a row over a flat is still one line.
    pub(super) fn row_vertices(
        &self,
        source: Vec<Vec3>,
        work: &mut SurfaceWork,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Vec3>, String> {
        if !self.dense_rows() {
            return Ok(source);
        }
        let budget = (self.op.path_error_mm / 2.).min((self.inflated - self.protected) / 2.);
        let (limit, shortest) = (budget / 4., self.radius / 32.);
        let mut dense = vec![source[0]];
        for pair in source.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / self.radius)
                .ceil()
                .max(1.) as usize;
            let mut from = a;
            // As `lift`: forgotten at every point of the pass.
            let mut search = Search::default();
            for k in 1..=n {
                if cancel.is_cancelled() {
                    return Err("parallel planning cancelled".into());
                }
                let to = if k == n {
                    b
                } else {
                    let t = k as f64 / n as f64;
                    let xy = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                    [xy[0], xy[1], self.height(xy, &mut search, cancel)?]
                };
                let mut stack = vec![(from, to)];
                while let Some((p, q)) = stack.pop() {
                    let xy = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
                    let z = self.height(xy, &mut search, cancel)?;
                    let length = (q[0] - p[0]).hypot(q[1] - p[1]);
                    if (z - (p[2] + q[2]) / 2.).abs() > limit && length > shortest {
                        let m = [xy[0], xy[1], z];
                        stack.push((m, q));
                        stack.push((p, m));
                    } else {
                        crate::resources::check_memory(
                            dense.len() as u128 * 24,
                            "raster row vertices",
                        )?;
                        dense.push(q);
                    }
                }
                from = to;
            }
            *work += search.work;
        }
        Ok(dense)
    }

    fn next_cut(
        &self,
        state: &CutState,
        mut search: Search,
        cancel: &impl CancelSignal,
    ) -> Result<Step, String> {
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        // The line to `end`, with the cutting left at `cursor` and `stack`.
        let line = |end: Vec3, kind, (cursor, stack, prepared), transition, near, tally| Step {
            moved: Some(Moved {
                end,
                kind,
                curve: None,
            }),
            after: CutState {
                position: if already_there(state.position, end) {
                    state.position
                } else {
                    end
                },
                cursor,
                stack,
                prepared,
                transition,
                near,
            },
            tally,
        };
        let mut stack = state.stack.clone();
        let mut cursor = state.cursor;
        if let Some((end, kind)) = state.transition {
            let left = (cursor, stack, state.prepared);
            let tally = Tally {
                work: search.work,
                ..Tally::default()
            };
            return Ok(line(end, kind, left, None, search.near, tally));
        }
        let mut splits = 0;
        let reused = state.prepared.is_some();
        let first = if let Some(prepared) = state.prepared {
            Some(prepared)
        } else {
            self.next_segment(&mut stack, &mut cursor, &mut search, &mut splits, cancel)?
        };
        let Some((first, error)) = first else {
            return Ok(Step {
                moved: None,
                after: state.clone(),
                tally: Tally {
                    work: search.work,
                    ..Tally::default()
                },
            });
        };
        let Some(mut error) = error else {
            // A vertical offset-graph cliff needs an entry/exit, not a false
            // finishing-error certificate. Both complete legs were checked
            // against the original protected solid in next_segment.
            if cancel.is_cancelled() {
                return Err("parallel planning cancelled".into());
            }
            let mut corner = Self::transition_corner(first);
            let mut end = first.b;
            let ascending = end[2] > first.a[2];
            corner[2] -= self.tip_offset;
            end[2] -= self.tip_offset;
            let (leave, arrive) = if ascending {
                (MoveKind::Retract, MoveKind::Lead)
            } else {
                (MoveKind::Lead, MoveKind::Plunge)
            };
            let tally = Tally {
                work: search.work,
                reused_segments: usize::from(reused),
                adaptive_splits: splits,
                vertical_transitions: 1,
                max_transition_height_mm: (first.b[2] - first.a[2]).abs(),
                ..Tally::default()
            };
            let (left, second) = ((cursor, stack, None), Some((end, arrive)));
            return Ok(line(corner, leave, left, second, search.near, tally));
        };
        let mut end = first.b;
        let mut compacted = 0;
        let mut prepared = None;
        // The vertices a merge drops: each must lie on the merged chord in
        // XY (within the tolerance), so merging removes only collinear
        // points (subdivision midpoints, straight runs) and never moves the
        // planned path sideways. The height certificate below bounds only
        // the vertical error, so on a flat face it would accept any chord.
        let mut dropped: Vec<Vec3> = vec![];
        // Greedy bounded lookahead removes subdivision artifacts only after
        // proving the replacement against the original protected solid and
        // original contact graph. No endpoint-only path simplification.
        for _ in 0..16 {
            let mut candidate = stack.clone();
            let mut candidate_cursor = cursor;
            let Some((next, next_error)) = self.next_segment(
                &mut candidate,
                &mut candidate_cursor,
                &mut search,
                &mut splits,
                cancel,
            )?
            else {
                break;
            };
            // The next segment and its complete clearance/error certificate
            // are independent of a proposed merge. Retain them if merging
            // fails, with the corresponding remaining stack. Commit only after
            // the final cancellation check, just like emitted geometry.
            prepared = Some((next, next_error));
            stack = candidate;
            cursor = candidate_cursor;
            if next_error.is_none() {
                break;
            }
            dropped.push(end);
            let off_chord = self.off_chord();
            if dropped
                .iter()
                .any(|q| xy_off_chord(*q, first.a, next.b) > off_chord)
            {
                break;
            }
            let merged = self.measure(first.a, next.b, &mut search, cancel)?;
            let Some(bound) = merged.excess.filter(|b| *b <= self.op.path_error_mm) else {
                break;
            };
            if !self.clear_over(first.a, next.b, merged.bearing, &mut search.work, cancel)? {
                break;
            }
            prepared = None;
            end = next.b;
            error = error.max(bound);
            compacted += 1;
        }
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        end[2] -= self.tip_offset;
        let tally = Tally {
            work: search.work,
            reused_segments: usize::from(reused),
            adaptive_splits: splits,
            compacted_vertices: compacted,
            excess_mm: Some(error),
            ..Tally::default()
        };
        let left = (cursor, stack, prepared);
        Ok(line(end, MoveKind::Cut, left, None, search.near, tally))
    }
    fn next_segment(
        &self,
        stack: &mut Vec<Segment>,
        cursor: &mut usize,
        search: &mut Search,
        splits: &mut usize,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Segment, Option<f64>)>, String> {
        loop {
            let s = match stack.pop() {
                Some(s) => s,
                None if *cursor + 1 < self.vertices.len() => {
                    *cursor += 1;
                    Segment {
                        a: self.vertices[*cursor - 1],
                        b: self.vertices[*cursor],
                        depth: 0,
                    }
                }
                None => return Ok(None),
            };
            let xy = [(s.a[0] + s.b[0]) / 2., (s.a[1] + s.b[1]) / 2.];
            let Measured {
                mid_z,
                excess,
                bearing,
            } = self.measure(s.a, s.b, search, cancel)?;
            if let Some(error) = excess.filter(|e| *e <= self.op.path_error_mm)
                && self.clear_over(s.a, s.b, bearing, &mut search.work, cancel)?
            {
                return Ok(Some((s, Some(error))));
            }
            if s.depth >= 48
                || (s.a[0] - s.b[0]).hypot(s.a[1] - s.b[1]) <= 32. * self.op.tolerance_mm
            {
                let corner = Self::transition_corner(s);
                if (s.b[2] - s.a[2]).abs() > self.op.path_error_mm
                    && self.clear(s.a, corner, &mut search.work, cancel)?
                    && self.clear(corner, s.b, &mut search.work, cancel)?
                {
                    return Ok(Some((s, None)));
                }
                let clear = self.clear_over(s.a, s.b, bearing, &mut search.work, cancel)?;
                // The support under the chord's middle need not reach its
                // ends: where the cutter rests on an edge at its widest
                // point, the cap about that edge stops within the chord.
                // The supports under the two ends are part points too, so
                // each bounds the whole chord just as soundly.
                if clear && self.flat.is_none() {
                    let mut best: Option<f64> = None;
                    for end in [s.a, s.b] {
                        let contact = self.rest([end[0], end[1]], self.inflated, search, cancel)?;
                        let excess =
                            self.path_excess(s.a, s.b, contact, &mut search.work, cancel)?;
                        if let Some(e) = excess {
                            best = Some(best.map_or(e, |b| b.min(e)));
                        }
                    }
                    if let Some(error) = best.filter(|e| *e <= self.op.path_error_mm) {
                        return Ok(Some((s, Some(error))));
                    }
                }
                return Err(format!(
                    "the cutter's path at X{:.3} Y{:.3} Z{:.3} cannot be proven within path_error_mm={} of the surface: the cutter rests on an edge at its widest point there, as a ball does in a slot or beside a step of its own width; use a cutter of another diameter, keep the passes off that edge, or raise path_error_mm (the move from {:?} to {:?} is {}; error bound {excess:?})",
                    xy[0],
                    xy[1],
                    mid_z - self.tip_offset,
                    self.op.path_error_mm,
                    s.a,
                    s.b,
                    if clear {
                        "clear of the part"
                    } else {
                        "not clear of the part"
                    },
                ));
            }
            let mid = [xy[0], xy[1], mid_z];
            let depth = s.depth + 1;
            stack.push(Segment {
                a: mid,
                b: s.b,
                depth,
            });
            stack.push(Segment {
                a: s.a,
                b: mid,
                depth,
            });
            *splits += 1;
        }
    }
}
