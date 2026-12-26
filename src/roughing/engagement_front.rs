//! Engagement-front clearing of one roughing layer (`path_strategy =
//! "engagement_front"`, issues #26/#27).
//!
//! Established practice: constant-engagement ("adaptive", "dynamic",
//! "trochoidal-free high-efficiency") roughing keeps the cutter's radial
//! engagement near a target width by steering along the boundary between cut
//! and uncut stock, entering from air or already-cleared stock wherever it
//! can and helixing only into enclosed material. This module is a clean-room
//! implementation of that idea; it shares no code with any other CAM kernel.
//!
//! The steering model is a fine height grid seeded from the committed stock
//! (whole-cell upper bounds, so it never sees less material than there is)
//! and this layer's own planned sweeps. It is an *estimate* that only sizes
//! the engagement; it is not a safety proof. Safety comes from:
//! - every cutting/link stroke is certified exactly against the layer region
//!   (cutter radius + radial allowance + construction uncertainty) and a
//!   stroke that fails is refused with an error, never adjusted;
//! - every vertical air entry is proven clear by the committed-sweep scene
//!   (the same proof pocket air entries use); a start that cannot be proven
//!   is not used;
//! - the stream verifier still checks the run against stock, part and machine.
use crate::{
    Point,
    engagement::{
        ClearedSweep, EngagementOptions, EngagementReport, EngagementScene, EngagementStatus,
        UnresolvedReason,
    },
    entry::{EntryPolicy, PocketEntry},
    heights::Heights,
    motion::{Curve, Event, Motion, MoveKind, Vec3},
    planar::Boundary,
    pocket::{PocketOperation, PocketPlan, ResidualStatus, Stroke},
    stock::{CancelSignal, ClearanceCursor, Stock, StockSpec},
    tool::ToolAssembly,
};
mod entry_tiles;
mod front_tiles;
mod heights;
mod smooth;
use heights::HeightsGrid;
use serde::Serialize;
use std::{
    collections::VecDeque,
    f64::consts::{PI, TAU},
};

const DENSE_CELLS: usize = 64_000_000;

/// Fine-grid geometry shared by every layer of one roughing operation.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Grid {
    x0: f64,
    y0: f64,
    c: f64,
    nx: usize,
    ny: usize,
}
impl Grid {
    fn idx(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }
    fn center(&self, k: usize) -> Point {
        [
            self.x0 + ((k % self.nx) as f64 + 0.5) * self.c,
            self.y0 + ((k / self.nx) as f64 + 0.5) * self.c,
        ]
    }
    fn cell(&self, p: Point) -> Option<(usize, usize)> {
        let i = floor((p[0] - self.x0) / self.c);
        let j = floor((p[1] - self.y0) / self.c);
        (i >= 0. && j >= 0. && i < self.nx as f64 && j < self.ny as f64)
            .then_some((i as usize, j as usize))
    }
    /// The up to eight cells around cell `k`.
    fn for_neighbours(&self, k: usize, mut f: impl FnMut(usize)) {
        let (i, j) = (k % self.nx, k / self.nx);
        for jj in j.saturating_sub(1)..=(j + 1).min(self.ny - 1) {
            for ii in i.saturating_sub(1)..=(i + 1).min(self.nx - 1) {
                if (ii, jj) != (i, j) {
                    f(self.idx(ii, jj));
                }
            }
        }
    }
    /// The box of cells `for_disk(p, rad)` looks at: lowest and highest
    /// column and row (empty when a low exceeds its high).
    fn disk_box(&self, p: Point, rad: f64) -> Option<([usize; 2], [usize; 2])> {
        let lo = [
            ceil((p[0] - rad - self.x0) / self.c - 0.5).max(0.) as usize,
            ceil((p[1] - rad - self.y0) / self.c - 0.5).max(0.) as usize,
        ];
        let hi = [
            floor((p[0] + rad - self.x0) / self.c - 0.5).min(self.nx as f64 - 1.),
            floor((p[1] + rad - self.y0) / self.c - 0.5).min(self.ny as f64 - 1.),
        ];
        if hi[0] < 0. || hi[1] < 0. {
            return None;
        }
        Some((lo, [hi[0] as usize, hi[1] as usize]))
    }
    /// Whether a cell centre `dx`, `dy` from a point is within `rad` of it,
    /// using the same portable distance as the nearest-cell search. Only cells
    /// within `DISTANCE_SLACK` of the rim need the root. For the others, the
    /// squared distance and the bounds from `rim_bounds` decide membership.
    #[inline]
    fn within(dx: f64, dy: f64, rad: f64, sure: f64, rim: f64) -> bool {
        let d2 = dx * dx + dy * dy;
        d2 <= sure || (d2 <= rim && metallic::hypot(dx, dy) <= rad)
    }
    /// Squared distances surely within `rad`, and the largest that can be.
    /// Nothing is within a negative radius.
    fn rim_bounds(rad: f64) -> (f64, f64) {
        if rad < 0. {
            return (-1., -1.);
        }
        (
            rad * rad * (1. - DISTANCE_SLACK),
            rad * rad * (1. + DISTANCE_SLACK),
        )
    }
    /// The cells `for_disk` visits, in its order, with their centres and
    /// without their distances: `Layer::cut`'s definition.
    #[cfg(test)]
    fn for_disk_cells(&self, p: Point, rad: f64, mut f: impl FnMut(usize, Point)) {
        let Some((lo, hi)) = self.disk_box(p, rad) else {
            return;
        };
        let (sure, rim) = Self::rim_bounds(rad);
        for j in lo[1]..=hi[1] {
            let cy = self.y0 + (j as f64 + 0.5) * self.c;
            for i in lo[0]..=hi[0] {
                let cx = self.x0 + (i as f64 + 0.5) * self.c;
                if Self::within(cx - p[0], cy - p[1], rad, sure, rim) {
                    f(self.idx(i, j), [cx, cy]);
                }
            }
        }
    }
    /// Cells whose centres lie within `rad` of `p`, row by row, with their
    /// distances: the definition the faster searches are tested against.
    #[cfg(test)]
    fn for_disk(&self, p: Point, rad: f64, mut f: impl FnMut(usize, Point, f64)) {
        let Some((lo, hi)) = self.disk_box(p, rad) else {
            return;
        };
        for j in lo[1]..=hi[1] {
            let cy = self.y0 + (j as f64 + 0.5) * self.c;
            for i in lo[0]..=hi[0] {
                let cx = self.x0 + (i as f64 + 0.5) * self.c;
                let d = metallic::hypot(cx - p[0], cy - p[1]);
                if d <= rad {
                    f(self.idx(i, j), [cx, cy], d);
                }
            }
        }
    }
    /// The cells from `lo` to `hi` along one axis (origin `o`) whose centres
    /// can lie within `half` of the coordinate `at`: a whole cell wider at
    /// each end than the arithmetic says, so rounding never loses one.
    fn span(&self, o: f64, at: f64, half: f64, lo: usize, hi: usize) -> Option<(usize, usize)> {
        let a = (floor((at - half - o) / self.c - 0.5) - 1.).max(lo as f64);
        let b = (ceil((at + half - o) / self.c - 0.5) + 1.).min(hi as f64);
        (a <= b).then_some((a as usize, b as usize))
    }
}

/// `x.floor()` and `x.ceil()`, to the bit, without the library call (this
/// build targets processors without a rounding instruction): through the
/// whole number below 2^52 in size, where the conversion is exact; the
/// library's own for anything else.
#[inline]
fn floor(x: f64) -> f64 {
    if x.abs() < 4e15 {
        let t = x as i64 as f64;
        if t > x {
            t - 1.
        } else if t == 0. {
            // (The sign of a zero is kept: `x` is 0, -0 or in (0, 1).)
            x * 0.
        } else {
            t
        }
    } else {
        x.floor()
    }
}
#[inline]
fn ceil(x: f64) -> f64 {
    -floor(-x)
}

/// Relative slack on a squared distance when cells are ruled out without
/// their exact distance (`Layer::nearest_set`): far above the rounding of
/// `dx * dx + dy * dy` and of `hypot` (a few parts in 1e16), far below the
/// spacing of distinct cell distances.
const DISTANCE_SLACK: f64 = 1e-6;

/// The highest set bit of `row` at or below `i`, not below `lo`.
fn bit_at_or_below(row: &[u64], i: usize, lo: usize) -> Option<usize> {
    let mut w = i / 64;
    let mut word = row[w] & (u64::MAX >> (63 - i % 64));
    loop {
        if word != 0 {
            let b = w * 64 + 63 - word.leading_zeros() as usize;
            return (b >= lo).then_some(b);
        }
        if w == 0 || w * 64 <= lo {
            return None;
        }
        w -= 1;
        word = row[w];
    }
}
/// The lowest set bit of `row` at or above `i`, not above `hi`.
fn bit_at_or_above(row: &[u64], i: usize, hi: usize) -> Option<usize> {
    let mut w = i / 64;
    if i > hi || w >= row.len() {
        return None;
    }
    let mut word = row[w] & (u64::MAX << (i % 64));
    loop {
        if word != 0 {
            let b = w * 64 + word.trailing_zeros() as usize;
            return (b <= hi).then_some(b);
        }
        w += 1;
        if w >= row.len() || w * 64 > hi {
            return None;
        }
        word = row[w];
    }
}

/// The largest whole squared distance in cells, `D`, whose distance in mm
/// as `edt` reports it, `sqrt(D) * c`, is below `t` (at most `t` when
/// `inclusive`); `None` when not even 0 is. So "a set cell within `t`" can
/// be asked of whole numbers and answers exactly as a comparison of `edt`'s
/// output with `t` does. (`t` is a few cutter radii: far below the 1e9
/// `edt` reports where there is no set cell at all.)
fn cells2_within(c: f64, t: f64, inclusive: bool) -> Option<usize> {
    cells2_where(c, t, |d| if inclusive { d <= t } else { d < t })
}

/// `cells2_within` for any test of a distance that holds up to some
/// distance and not beyond (`about` mm, roughly): the largest whole squared
/// distance in cells whose distance in mm, as `edt` reports it, passes.
fn cells2_where(c: f64, about: f64, test: impl Fn(f64) -> bool) -> Option<usize> {
    let t = about;
    let near = |d2: usize| test((d2 as f64).sqrt() * c);
    if !near(0) {
        return None;
    }
    let mut d2 = ((t / c) * (t / c)).floor().max(0.) as usize;
    while !near(d2) {
        d2 -= 1;
    }
    while near(d2 + 1) {
        d2 += 1;
    }
    Some(d2)
}

/// The cells of a window of the grid (columns `i[0]..=i[1]`, rows
/// `j[0]..=j[1]`) that have a set cell of `bits` within a whole squared
/// distance (`Near::new`): the set cells grown by a disk, row by row with
/// word operations. It answers what a comparison of the window's distance
/// transform (`edt`) with a distance answers, without computing a distance
/// for every cell (#202, #192). Set cells outside the window are not seen,
/// as `edt` of the window does not see them.
struct Near {
    /// Rows of `words` words; the first holds column `64 * first_word`.
    grown: Vec<u64>,
    words: usize,
    first_word: usize,
    first_row: usize,
}
impl Near {
    /// The growth observes cancellation every 64 source rows (#312): on a
    /// whole grid this is a whole-grid dilation, and a fired signal must
    /// stop it rather than let it run to the last row.
    fn new(
        bits: &[u64],
        stride: usize,
        i: [usize; 2],
        j: [usize; 2],
        cells2: usize,
        cancel: &dyn CancelSignal,
    ) -> Result<Self, String> {
        let (w0, w1) = (i[0] / 64, i[1] / 64);
        let (words, rows) = (w1 - w0 + 1, j[1] - j[0] + 1);
        let radius = cells2.isqrt();
        // The rows each half-width of the disk belongs to.
        let mut rows_of_width = vec![vec![]; radius + 1];
        for dy in 0..=radius {
            rows_of_width[(cells2 - dy * dy).isqrt()].push(dy);
        }
        let mut grown = vec![0u64; words * rows];
        let mask_first = u64::MAX << (i[0] % 64);
        let mask_last = u64::MAX >> (63 - i[1] % 64);
        // Copy S into grown first; any interior bit (all 4 orthogonal
        // neighbours also in S) has its disk covered by S U D_R(boundary),
        // so only 4-connected boundary bits need dilation.
        for s in 0..rows {
            let src = (j[0] + s) * stride + w0;
            let dst = s * words;
            grown[dst..dst + words].copy_from_slice(&bits[src..src + words]);
            grown[dst] &= mask_first;
            grown[dst + words - 1] &= mask_last;
        }
        let mut cur = vec![0u64; words];
        for s in 0..rows {
            if s.is_multiple_of(64) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let src = (j[0] + s) * stride + w0;
            let up = (s > 0).then(|| (j[0] + s - 1) * stride + w0);
            let down = (s + 1 < rows).then(|| (j[0] + s + 1) * stride + w0);
            let mut lo_w = words;
            let mut hi_w = 0usize;
            let mut prev_w = 0u64;
            for w in 0..words {
                let mut v = bits[src + w];
                if w == 0 {
                    v &= mask_first;
                }
                if w + 1 == words {
                    v &= mask_last;
                }
                let mut next_w = if w + 1 < words { bits[src + w + 1] } else { 0 };
                if w + 2 == words {
                    next_w &= mask_last;
                }
                let left = (v << 1) | (prev_w >> 63);
                let right = (v >> 1) | (next_w << 63);
                let mut u = up.map_or(0, |o| bits[o + w]);
                let mut d = down.map_or(0, |o| bits[o + w]);
                if w == 0 {
                    u &= mask_first;
                    d &= mask_first;
                }
                if w + 1 == words {
                    u &= mask_last;
                    d &= mask_last;
                }
                let boundary = v & !(left & right & u & d);
                cur[w] = boundary;
                if boundary != 0 {
                    if lo_w == words {
                        lo_w = w;
                    }
                    hi_w = w;
                }
                prev_w = v;
            }
            if lo_w == words {
                continue;
            }
            let word_pad = radius.div_ceil(64);
            let span_lo = lo_w.saturating_sub(word_pad);
            let span_hi = (hi_w + word_pad).min(words - 1);
            for (width, dys) in rows_of_width.iter().enumerate() {
                // `cur` is this row's boundary bits grown `width` cells each way.
                for &dy in dys {
                    let targets = [Some(s + dy), (dy > 0).then(|| s.checked_sub(dy)).flatten()];
                    for t in targets.into_iter().flatten().filter(|&t| t < rows) {
                        let base = t * words;
                        for (o, &c) in grown[base + span_lo..=base + span_hi]
                            .iter_mut()
                            .zip(&cur[span_lo..=span_hi])
                        {
                            *o |= c;
                        }
                    }
                }
                if width < radius {
                    let mut below = if span_lo > 0 { cur[span_lo - 1] } else { 0 };
                    for w in span_lo..=span_hi {
                        let old = cur[w];
                        let above = if w + 1 < words { cur[w + 1] } else { 0 };
                        cur[w] = old | old << 1 | below >> 63 | old >> 1 | above << 63;
                        below = old;
                    }
                }
            }
        }
        Ok(Self {
            grown,
            words,
            first_word: w0,
            first_row: j[0],
        })
    }
    /// Whether cell (`i`, `j`) of the window is near a set cell.
    fn at(&self, i: usize, j: usize) -> bool {
        let w = (j - self.first_row) * self.words + i / 64 - self.first_word;
        self.grown[w] >> (i % 64) & 1 == 1
    }
}

/// The cells waiting in a link's search (`link_search`), by their distance
/// from the start in 1/1024 of a cell.
trait LinkQueue {
    fn push(&mut self, key: u64, cell: usize);
    /// The waiting cell of the smallest distance; of equals, the highest
    /// cell index.
    fn pop(&mut self) -> Option<(u64, usize)>;
}
/// The definition: a heap of every waiting cell.
#[cfg(test)]
impl LinkQueue for std::collections::BinaryHeap<(std::cmp::Reverse<u64>, usize)> {
    fn push(&mut self, key: u64, cell: usize) {
        std::collections::BinaryHeap::push(self, (std::cmp::Reverse(key), cell));
    }
    fn pop(&mut self) -> Option<(u64, usize)> {
        std::collections::BinaryHeap::pop(self).map(|(key, cell)| (key.0, cell))
    }
}
/// The same order from bands a sixteenth of a cell of distance wide. A cell
/// is pushed with a distance at least one whole cell beyond that of the cell
/// being expanded, so into a later band than the one being taken from: when
/// a band's turn comes it is complete, and sorted once it gives its cells in
/// the heap's order. (Bands a whole cell wide would do for that; narrow ones
/// make many short lists to sort instead of a few long ones.)
#[derive(Default)]
struct LinkBuckets {
    bands: Vec<Vec<(u64, usize)>>,
    /// The band being taken from, sorted so that its end is next; `next`
    /// is the band after it.
    current: Vec<(u64, usize)>,
    next: usize,
}
impl LinkQueue for LinkBuckets {
    fn push(&mut self, key: u64, cell: usize) {
        let band = (key >> 6) as usize;
        debug_assert!(band >= self.next || self.next == 0);
        if band >= self.bands.len() {
            self.bands.resize_with(band + 1, Vec::new);
        }
        self.bands[band].push((key, cell));
    }
    fn pop(&mut self) -> Option<(u64, usize)> {
        while self.current.is_empty() {
            if self.next >= self.bands.len() {
                return None;
            }
            self.current = std::mem::take(&mut self.bands[self.next]);
            self.next += 1;
            self.current
                .sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        }
        self.current.pop()
    }
}

/// The search of a routed link over a window of `size` cells (columns,
/// rows): shortest eight-neighbour distances from `start` in cells, until
/// `goal` is taken from the queue or the distance passes `limit`.
/// `enter(column, row, d)` says whether a cell may be stepped on from a
/// cell at distance `d`. Returns each cell's distance and the cell it was
/// reached from, and the goal's distance in the queue if the search ended
/// by taking the goal from it.
///
/// A stay-down link once routed: the waypoints after the start, the samples
/// to cut along them, the number of samples belonging to the route prefix
/// before the final leg (so replacing the final waypoint never marks the
/// discarded segment), and the widest step between two of its samples.
struct Link {
    waypoints: Vec<Point>,
    samples: Vec<Point>,
    prefix_samples: usize,
    widest: f64,
}

/// Selected approach from the cutter's current pose to a pass or wall start.
#[allow(clippy::type_complexity)]
enum ApproachChoice {
    StayDown(Link),
    Vertical {
        proven: Option<f64>,
        descent: Option<(Point, Option<f64>, Vec<Point>)>,
    },
}

/// How a pass enters the material front (`follow` / `proven_pass`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum PassEntry {
    /// Already inside an active cut (continuation chunk, helix/slot exit, or
    /// replan after a proven prefix).
    Engaged,
    /// Fresh pass starting at grid standoff `r + 2*c` from material.
    Standoff,
    /// Fresh pass whose start merged into the incoming link at `r + 0.85*c`
    /// from material, using a capped 2-step tangential roll-in.
    Front,
}

/// The way queued to a pass (`queue_approach`).
struct Arrival {
    /// Where the pass starts.
    start: Point,
    /// The straight links at depth that lead there. Each is whole: with a link
    /// feed one is queued as several moves, and what is planned must not
    /// depend on that.
    legs: Vec<Stroke>,
    /// Where in the queue the last of them begins.
    last_leg: usize,
    /// Whether the cutter comes down for the pass instead of staying down.
    comes_down: bool,
}

/// What came of planning one pass (`proven_pass`).
enum PassOutcome {
    /// The pass's points: its strokes are queued, each proven or, where the
    /// entry policy allows it, entry motion.
    Cut(Vec<Point>),
    /// There was nothing to cut from its start.
    Nothing,
    /// No width was proven from a start moved up to the front
    /// (`PassEntry::Front`): the pass is to stand off instead.
    FrontUnproven,
    /// No width was proven, and less material is within the cutter's reach
    /// than one step of the narrowest pass takes: it is left, and the text
    /// says where and how much.
    Sliver(String),
}

/// What a link search answers: the shortest distance it found to each cell
/// (in cells, `INFINITY` for one it never entered: out of reach, or on no way
/// that can come to the goal within the limit), the cell each was reached from
/// (`usize::MAX` for one it never entered), and the distance at the goal when
/// the search settled it (`None`: it stopped short).
type LinkSearch = (Vec<f64>, Vec<usize>, Option<f64>);

/// A cell's distance in the queue is in 1/1024 of a cell, rounded down, and
/// its neighbours' distances are counted on from that rounded value. So a
/// cell is queued at least 1024 (a straight step) or 1448 (a diagonal one:
/// 1024 times the square root of 2, rounded down) beyond the cell it was
/// reached from: `LINK_DIAGONAL` names the latter.
///
/// A step to a cell from which even the way with nothing in it
/// (`link_distance`) comes to the goal beyond `limit` is not made. That
/// changes nothing about a goal within the limit, neither its distance nor
/// the cells behind it: whatever descends from such a cell is beyond the limit
/// at the goal too, a longer way to a cell never takes the place of a shorter
/// one, and the queue hands out the others in the same order without it
/// (`link_search_whole` makes every step; the reasoning is that of the
/// corridor in `routed_link`).
///
/// The search takes cells until it ends; cancellation is observed every
/// 4096 cells (#312). A cancelled search is an error, never a missing link:
/// the plan must not silently choose a different, longer travel.
fn link_search(
    mut queue: impl LinkQueue,
    size: [usize; 2],
    start: usize,
    goal: usize,
    limit: f64,
    enter: impl Fn(usize, usize, f64) -> bool,
    cancel: &impl CancelSignal,
) -> Result<LinkSearch, String> {
    let n = size[0] * size[1];
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut at_goal = None;
    let (goal_i, goal_j) = (goal % size[0], goal / size[0]);
    let farthest = farthest_key(limit);
    dist[start] = 0.;
    queue.push(0, start);
    let mut taken = 0usize;
    while let Some((d, k)) = queue.pop() {
        taken += 1;
        if taken.is_multiple_of(4096) && cancel.is_cancelled() {
            return Err("engagement_front link search cancelled".into());
        }
        let d = d as f64 / 1024.;
        if d > dist[k] + 1e-9 {
            continue;
        }
        if k == goal || d > limit {
            at_goal = (k == goal).then_some(d);
            break;
        }
        let (i, j) = ((k % size[0]) as i64, (k / size[0]) as i64);
        for (di, dj, step) in [
            (1, 0, 1.),
            (-1, 0, 1.),
            (0, 1, 1.),
            (0, -1, 1.),
            (1, 1, std::f64::consts::SQRT_2),
            (1, -1, std::f64::consts::SQRT_2),
            (-1, 1, std::f64::consts::SQRT_2),
            (-1, -1, std::f64::consts::SQRT_2),
        ] {
            let (ni, nj) = (i + di, j + dj);
            if ni < 0 || nj < 0 || ni >= size[0] as i64 || nj >= size[1] as i64 {
                continue;
            }
            let (ni, nj) = (ni as usize, nj as usize);
            let nk = nj * size[0] + ni;
            // A cell reached no sooner than before is left alone: asked
            // first, since most neighbours are (the answer is the same in
            // either order).
            let nd = d + step;
            if nd >= dist[nk] || nd.is_nan() {
                continue;
            }
            let key = (nd * 1024.) as u64;
            if key + link_distance(ni.abs_diff(goal_i), nj.abs_diff(goal_j)) > farthest {
                continue;
            }
            if !enter(ni, nj, d) {
                continue;
            }
            dist[nk] = nd;
            prev[nk] = k;
            queue.push(key, nk);
        }
    }
    Ok((dist, prev, at_goal))
}

/// A distance in the queue that no way within `limit` cells has at the goal,
/// one unit clear of rounding: any way farther than this is longer.
fn farthest_key(limit: f64) -> u64 {
    // (An infinite limit is the largest whole number.)
    ((limit * 1024.).ceil() as u64).saturating_add(1)
}

/// `link_search` by its definition: a heap for the queue, and every step made
/// that `enter` allows.
#[cfg(test)]
fn link_search_whole(
    size: [usize; 2],
    start: usize,
    goal: usize,
    limit: f64,
    enter: impl Fn(usize, usize, f64) -> bool,
) -> LinkSearch {
    let n = size[0] * size[1];
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut queue = std::collections::BinaryHeap::<(std::cmp::Reverse<u64>, usize)>::new();
    dist[start] = 0.;
    LinkQueue::push(&mut queue, 0, start);
    while let Some((d, k)) = LinkQueue::pop(&mut queue) {
        let d = d as f64 / 1024.;
        if d > dist[k] + 1e-9 {
            continue;
        }
        if k == goal || d > limit {
            return (dist, prev, (k == goal).then_some(d));
        }
        let (i, j) = ((k % size[0]) as i64, (k / size[0]) as i64);
        for (di, dj, step) in [
            (1, 0, 1.),
            (-1, 0, 1.),
            (0, 1, 1.),
            (0, -1, 1.),
            (1, 1, std::f64::consts::SQRT_2),
            (1, -1, std::f64::consts::SQRT_2),
            (-1, 1, std::f64::consts::SQRT_2),
            (-1, -1, std::f64::consts::SQRT_2),
        ] {
            let (ni, nj) = (i + di, j + dj);
            if ni < 0 || nj < 0 || ni >= size[0] as i64 || nj >= size[1] as i64 {
                continue;
            }
            let (ni, nj) = (ni as usize, nj as usize);
            let nk = nj * size[0] + ni;
            let nd = d + step;
            if nd >= dist[nk] || nd.is_nan() || !enter(ni, nj, d) {
                continue;
            }
            dist[nk] = nd;
            prev[nk] = k;
            LinkQueue::push(&mut queue, (nd * 1024.) as u64, nk);
        }
    }
    (dist, prev, None)
}

/// Whether a search came to the same as the whole one with the same `limit`:
/// for the start and every cell whose shortest way can still come to the goal
/// within it, the distance to the bit and the cell it was reached from, and
/// nothing for any other cell. A goal within the limit and all cells behind it
/// are among the former.
#[cfg(test)]
fn assert_link_search_is_whole(
    found: &LinkSearch,
    whole: &LinkSearch,
    size: [usize; 2],
    (start, goal): (usize, usize),
    limit: f64,
) {
    let (hi, hj) = (goal % size[0], goal / size[0]);
    for (k, &d) in whole.0.iter().enumerate() {
        let left = link_distance((k % size[0]).abs_diff(hi), (k / size[0]).abs_diff(hj));
        let matters =
            k == start || d.is_finite() && (d * 1024.) as u64 + left <= farthest_key(limit);
        let want = if matters {
            (d.to_bits(), whole.1[k])
        } else {
            (f64::INFINITY.to_bits(), usize::MAX)
        };
        assert_eq!(
            (found.0[k].to_bits(), found.1[k]),
            want,
            "cell {k} of {size:?}, goal {goal}, limit {limit}"
        );
    }
    let settled = |at: Option<f64>| at.filter(|&d| d <= limit).map(f64::to_bits);
    assert_eq!(
        settled(found.2),
        settled(whole.2),
        "goal {goal}, limit {limit}"
    );
}

/// What a diagonal step adds at least to a cell's distance in a link
/// search's queue (`link_search`), in 1/1024 of a cell.
const LINK_DIAGONAL: u64 = 1448;

/// The shortest eight-neighbour path between two cells `dx` and `dy` apart
/// with nothing in the way, counted as `link_search` counts at least: in
/// 1/1024 of a cell.
fn link_distance(dx: usize, dy: usize) -> u64 {
    let (long, short) = (dx.max(dy) as u64, dx.min(dy) as u64);
    1024 * (long - short) + LINK_DIAGONAL * short
}

/// The set cells of `pass` (rows of `words` words) that a path from `start`
/// (column, row) over set cells reaches within `bound`, in 1/1024 of a
/// cell: a step to one of the eight neighbours counted 1024 or
/// `LINK_DIAGONAL`, as `link_search` counts at least. Dijkstra's algorithm
/// in whole numbers, stopped at `bound`.
fn cells_within(
    pass: &[u64],
    words: usize,
    start: (usize, usize),
    bound: u64,
    cancel: &impl CancelSignal,
) -> Result<Vec<u64>, String> {
    let (cols, rows) = (words * 64, pass.len() / words);
    let set = |i: usize, j: usize| pass[j * words + i / 64] >> (i % 64) & 1 == 1;
    let mut dist = vec![u64::MAX; cols * rows];
    let mut within = vec![0u64; pass.len()];
    let mut queue = LinkBuckets::default();
    let first = start.1 * cols + start.0;
    dist[first] = 0;
    queue.push(0, first);
    let mut popped = 0usize;
    while let Some((d, k)) = queue.pop() {
        // The traversal is a whole-window Dijkstra; it observes cancellation
        // at bounded work intervals (#312).
        popped += 1;
        if popped.is_multiple_of(4096) && cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        if d > dist[k] {
            continue;
        }
        if d > bound {
            break;
        }
        let (i, j) = (k % cols, k / cols);
        within[j * words + i / 64] |= 1 << (i % 64);
        for (di, dj, step) in [
            (1i64, 0i64, 1024),
            (-1, 0, 1024),
            (0, 1, 1024),
            (0, -1, 1024),
            (1, 1, LINK_DIAGONAL),
            (1, -1, LINK_DIAGONAL),
            (-1, 1, LINK_DIAGONAL),
            (-1, -1, LINK_DIAGONAL),
        ] {
            let (ni, nj) = (i as i64 + di, j as i64 + dj);
            if ni < 0 || nj < 0 || ni >= cols as i64 || nj >= rows as i64 {
                continue;
            }
            let (ni, nj) = (ni as usize, nj as usize);
            let nk = nj * cols + ni;
            let nd = d + step;
            if nd < dist[nk] && set(ni, nj) {
                dist[nk] = nd;
                queue.push(nd, nk);
            }
        }
    }
    Ok(within)
}

/// Cells a stay-down link from one start can possibly reach, for one state
/// of the layer's material (`Layer::link_reach`).
struct LinkReach {
    version: u64,
    start: usize,
    max_len: u64,
    /// The box of cells this was worked out in: columns and rows.
    i: [usize; 2],
    j: [usize; 2],
    /// Rows `j[0]..` of `words` words from word `i[0] / 64` of the grid's
    /// rows.
    reach: Vec<u64>,
    words: usize,
}
impl LinkReach {
    /// Whether a search in the window of columns `i` and rows `j` is
    /// covered by this box, so that what this says of its goal holds.
    fn covers(&self, i: [usize; 2], j: [usize; 2]) -> bool {
        self.i[0] <= i[0] && i[1] <= self.i[1] && self.j[0] <= j[0] && j[1] <= self.j[1]
    }
    /// Whether cell (`i`, `j`) of the box is out of the link's reach.
    fn excludes(&self, i: usize, j: usize) -> bool {
        let w = (j - self.j[0]) * self.words + i / 64 - self.i[0] / 64;
        self.reach[w] >> (i % 64) & 1 == 0
    }
}

/// One bit per fine cell, in rows of whole words: where the layer has
/// material (`Layer::material`), and where that material is reachable.
/// Kept current by everything that changes a cleared height (`Layer::cut`,
/// `Layer::undo`), so a search for material reads set bits instead of
/// testing every cell of a disk (#202).
#[derive(Default)]
struct MaterialBits {
    /// Words per row.
    stride: usize,
    any: Vec<u64>,
    reach: Vec<u64>,
    /// The layer's allowed centres (they do not change).
    allowed: Vec<u64>,
    /// Cells this operation has not cleared down to the layer yet (cleared
    /// height above it), with or without material: the cells a cut changes.
    uncut: Vec<u64>,
    /// Counts the changes of `any`: what was derived from the bits at one
    /// count holds as long as the count stands.
    version: u64,
}
impl MaterialBits {
    fn assign(&mut self, g: &Grid, k: usize, material: bool, reachable: bool) {
        let (w, bit) = (
            (k / g.nx) * self.stride + (k % g.nx) / 64,
            1u64 << (k % g.nx % 64),
        );
        self.assign_at(w, bit, material, reachable);
    }
    /// `assign` for the cell at bit `bit` of word `w`.
    fn assign_at(&mut self, w: usize, bit: u64, material: bool, reachable: bool) {
        self.version += 1;
        if material {
            self.any[w] |= bit;
        } else {
            self.any[w] &= !bit;
        }
        if material && reachable {
            self.reach[w] |= bit;
        } else {
            self.reach[w] &= !bit;
        }
    }
}

/// Heights this operation's own committed layers cleared on the fine grid,
/// handed from one layer to the next. Valid only for the stock generation it
/// was produced against.
pub(crate) struct FrontMemory {
    grid: Grid,
    cleared: HeightsGrid,
    generation: u64,
}

fn is_zero(n: &usize) -> bool {
    *n == 0
}
fn is_zero_f64(n: &f64) -> bool {
    *n == 0.
}
/// Longest link stretch proven at once for the link feed (mm).
const LINK_PIECE: f64 = 2.;

#[derive(Clone, Debug, Serialize)]
pub struct EngagementFrontReport {
    pub strategy: &'static str,
    pub target_z_mm: f64,
    pub target_radial_engagement_mm: f64,
    /// The declared width as a contact angle, acos(1 - w/r): the limit every
    /// cutting and stay-down link stroke is proven against.
    pub engagement_limit_deg: f64,
    /// Largest contact angle bound the exact proof returned for a stroke of
    /// this layer (at most the limit), and the radial width of a straight
    /// pass with that contact, r (1 - cos).
    pub proven_max_engagement_deg: f64,
    pub proven_max_engagement_mm: f64,
    /// Strokes proven within the limit, and passes planned again with a
    /// smaller steering width because a stroke of theirs was not.
    pub engagement_proved_strokes: usize,
    pub engagement_replans: usize,
    /// Strokes in confined material (a pocket barely wider than the cutter)
    /// that could not be proven within the limit at half the declared
    /// width. Like the helical entry they follow, they are cut as entry
    /// moves at the entry feed, and only when the entry policy allows a
    /// helix. Their length, and the largest contact bound proven for one.
    #[serde(skip_serializing_if = "is_zero")]
    pub confined_strokes: usize,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub confined_stroke_mm: f64,
    /// Largest contact bound proven for a confined stroke. `360` is the
    /// sentinel for one whose bound even the half-circle query did not
    /// prove — such a stroke is refused, never entered (#309).
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub confined_max_engagement_deg: f64,
    /// Largest radial width the steering grid predicted for a planned step.
    /// A grid estimate (see `engagement_grid_mm`); the proven bound is
    /// `proven_max_engagement_deg`.
    pub max_estimated_engagement_mm: f64,
    pub engagement_grid_mm: f64,
    pub passes: usize,
    pub stay_down_links: usize,
    /// Stay-down links routed around uncut stock through cleared area.
    pub routed_links: usize,
    pub lifts: usize,
    pub stock_edge_entries: usize,
    pub helical_entries: usize,
    pub entry_turns: usize,
    /// Ramp entries (`RampEntry`) into enclosed material: descents along a
    /// straight path, each followed by one flat pass along it at depth. The
    /// legs made, the length of full-width slot they opened (entry motion
    /// at the entry feed, like a helix: not bounded by the engagement
    /// limit) and the steepest leg in degrees (never above the declared
    /// angle).
    #[serde(skip_serializing_if = "is_zero")]
    pub ramp_entries: usize,
    #[serde(skip_serializing_if = "is_zero")]
    pub ramp_legs: usize,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub ramp_slot_mm: f64,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub max_ramp_angle_deg: f64,
    /// With a `RampEntry`: material left beside a ramp's slot, in a pocket
    /// too narrow for a pass to start from cleared stock, entered sideways
    /// from that slot at depth instead of by another ramp through the air
    /// the first one left.
    #[serde(skip_serializing_if = "is_zero")]
    pub slot_side_entries: usize,
    /// Entries the helix search chose whose whole bore was proven air (by
    /// the committed sweeps or the stock cell bounds): a straight plunge.
    pub air_entries: usize,
    /// Vertical entries made by plunging a few stock cells back from the
    /// material (where the cell bounds proved the rapid could come lower)
    /// and feeding across at depth.
    pub offset_descents: usize,
    /// Rapids between passes that travelled below `retract_z_mm`, at
    /// `travel_clearance_mm` above the whole-cell stock bounds under every
    /// tool section over the rectangle their ends span.
    pub lowered_travels: usize,
    /// Passes that cleared a remnant too thin for a full step (a sliver
    /// left between passes) from beside it at depth, instead of a helix.
    pub remnant_passes: usize,
    /// Link stretches run at `link_feed_mm_min` (proven clear of stock), and
    /// their total length.
    #[serde(skip_serializing_if = "is_zero")]
    pub fast_links: usize,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub fast_link_mm: f64,
    /// Link stretches fed between the cutting and link feeds by radial chip
    /// thinning (`link_chip_thinning`), and their total length.
    #[serde(skip_serializing_if = "is_zero")]
    pub thinned_links: usize,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub thinned_link_mm: f64,
    /// Ways at depth to a pass (stay-down links, and the short ones after a
    /// descent) that leave the pass before and meet the next one along
    /// their tangents, on lines and arcs that meet along theirs (within a
    /// degree): `smooth_links`. Those for which no such curve was proven, so
    /// that the straight moves stand with their corners: `sharp_links`
    /// (`smooth::smooth_way`).
    pub smooth_links: usize,
    pub sharp_links: usize,
    /// Corners between two cuts of a pass rounded within the path's fit
    /// tolerance (`smooth::smooth_corners`).
    #[serde(skip_serializing_if = "is_zero")]
    pub rounded_corners: usize,
    /// With `path_acceleration_mm_s2`: moves on arcs tighter than v^2/a at
    /// the feed they would have, which run at sqrt(a r) instead, and their
    /// length.
    #[serde(skip_serializing_if = "is_zero")]
    pub turn_limited_moves: usize,
    #[serde(skip_serializing_if = "is_zero_f64")]
    pub turn_limited_mm: f64,
    pub unproven_air_starts: usize,
    /// Entry clearance proofs that ran out of work before deciding
    /// (`PocketReport::entry_proofs_unresolved`).
    #[serde(skip_serializing_if = "is_zero")]
    pub entry_proofs_unresolved: usize,
    /// Wall passes (see `EngagementFrontPlan::with_wall_pass` and
    /// `with_wall_runs`): loops, or runs of them, cut along the region's
    /// walls after the level is cleared, and those left uncut because no
    /// way onto them was found or their engagement was not proven where the
    /// entry policy allows no entry motion.
    #[serde(skip_serializing_if = "is_zero")]
    pub wall_passes: usize,
    #[serde(skip_serializing_if = "is_zero")]
    pub wall_passes_skipped: usize,
    pub grid_refreshes: usize,
    /// Why passes ended: material exhausted ahead, the far side would
    /// overload, the front thinned out, or the region boundary blocked it.
    pub pass_ends_exhausted: usize,
    pub pass_ends_overload: usize,
    pub pass_ends_thin: usize,
    pub pass_ends_boundary: usize,
    /// Passes ended before a stroke that no width could be proven for, where
    /// the entry policy allows no entry motion: what is left there is cut
    /// from another start or, if no pass can be proven from one, refused.
    #[serde(skip_serializing_if = "is_zero")]
    pub pass_ends_unproven: usize,
    pub certified_strokes: usize,
    pub arcs: usize,
    /// Fitted arcs that bowed out of the region between their points and
    /// were cut as their points' certified polyline instead.
    #[serde(skip_serializing_if = "is_zero")]
    pub refitted_arcs: usize,
    pub motions: usize,
    pub stock_top_carried: bool,
    pub geometric_residual_status: ResidualStatus,
    /// All the stock left in the level's region at this level, by the
    /// steering grid and the stock's whole-cell bounds: what the level was
    /// asked to clear and did not, whether or not the planner has a
    /// position there (#250). It is the sum of the three parts below.
    pub geometric_residual_area_mm2: Option<f64>,
    /// The part within reach of the planner's own positions: slivers too
    /// thin to cut, and the areas no entry reaches (`unentered_areas`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub residual_reachable_area_mm2: Option<f64>,
    /// The part the cutter reaches in the region but the planner's
    /// positions do not: they keep `grid_clearance` off the walls, so this
    /// is the skin along the walls (which a pocket's wall pass takes) and
    /// any area tighter than the planner resolves.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub residual_unresolved_area_mm2: Option<f64>,
    /// The part beyond the cutter's reach: corners, the radial allowance,
    /// parts of the region narrower than the cutter.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub residual_unreachable_area_mm2: Option<f64>,
    /// Areas with material that no entry reaches, found when the level
    /// starts (`crate::entry::UnenteredArea`). An `AdaptivePocket` is
    /// refused with the first; a roughing layer lists them here.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub unentered_areas: Vec<crate::entry::UnenteredArea>,
    pub diagnostics: Vec<String>,
}

impl Default for EngagementFrontReport {
    fn default() -> Self {
        Self {
            strategy: "engagement_front",
            target_z_mm: 0.,
            target_radial_engagement_mm: 0.,
            engagement_limit_deg: 0.,
            proven_max_engagement_deg: 0.,
            proven_max_engagement_mm: 0.,
            engagement_proved_strokes: 0,
            engagement_replans: 0,
            confined_strokes: 0,
            confined_stroke_mm: 0.,
            confined_max_engagement_deg: 0.,
            max_estimated_engagement_mm: 0.,
            engagement_grid_mm: 0.,
            passes: 0,
            stay_down_links: 0,
            routed_links: 0,
            lifts: 0,
            stock_edge_entries: 0,
            helical_entries: 0,
            entry_turns: 0,
            ramp_entries: 0,
            ramp_legs: 0,
            ramp_slot_mm: 0.,
            max_ramp_angle_deg: 0.,
            slot_side_entries: 0,
            air_entries: 0,
            offset_descents: 0,
            lowered_travels: 0,
            remnant_passes: 0,
            fast_links: 0,
            fast_link_mm: 0.,
            thinned_links: 0,
            thinned_link_mm: 0.,
            smooth_links: 0,
            sharp_links: 0,
            rounded_corners: 0,
            turn_limited_moves: 0,
            turn_limited_mm: 0.,
            unproven_air_starts: 0,
            entry_proofs_unresolved: 0,
            wall_passes: 0,
            wall_passes_skipped: 0,
            grid_refreshes: 0,
            pass_ends_exhausted: 0,
            pass_ends_overload: 0,
            pass_ends_thin: 0,
            pass_ends_boundary: 0,
            pass_ends_unproven: 0,
            certified_strokes: 0,
            arcs: 0,
            refitted_arcs: 0,
            motions: 0,
            stock_top_carried: false,
            geometric_residual_status: ResidualStatus::Pending,
            geometric_residual_area_mm2: None,
            residual_reachable_area_mm2: None,
            residual_unresolved_area_mm2: None,
            residual_unreachable_area_mm2: None,
            unentered_areas: vec![],
            diagnostics: vec![],
        }
    }
}

/// The allowed cells that had material when `Layer::most_open` was first
/// asked, by room (most first; of equals the lower cell index first), and
/// how far down that order the cells are known to be cut or dead.
struct OpenOrder {
    /// The clearance the rooms are counted beyond (its bits).
    need: u64,
    cells: Vec<(f64, usize)>,
    next: usize,
}
impl OpenOrder {
    fn order(a: &(f64, usize), b: &(f64, usize)) -> std::cmp::Ordering {
        b.0.total_cmp(&a.0).then(a.1.cmp(&b.1))
    }
}

/// Sort the entry candidates in deterministic `OpenOrder`, while bounding the
/// work between cancellation polls. The standard slice sort is one
/// uninterruptible operation; fixed-size initial runs bound that operation,
/// then a bottom-up merge polls during every pass.
fn sort_open_cells(
    cells: &mut Vec<(f64, usize)>,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    const RUN: usize = 2048;
    for chunk in cells.chunks_mut(RUN) {
        if cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        chunk.sort_unstable_by(OpenOrder::order);
        if cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
    }
    if cells.len() <= RUN {
        return Ok(());
    }
    let mut scratch = cells.clone();
    let mut width = RUN;
    let mut source_is_cells = true;
    while width < cells.len() {
        let (source, destination) = if source_is_cells {
            (cells.as_slice(), scratch.as_mut_slice())
        } else {
            (scratch.as_slice(), cells.as_mut_slice())
        };
        let mut written = 0usize;
        for first in (0..source.len()).step_by(width.saturating_mul(2)) {
            let middle = (first + width).min(source.len());
            let end = (middle + width).min(source.len());
            let (mut left, mut right) = (first, middle);
            for output in &mut destination[first..end] {
                if written.is_multiple_of(4096) && cancel.is_cancelled() {
                    return Err("engagement_front planning cancelled".into());
                }
                let take_left = right == end
                    || (left < middle && OpenOrder::order(&source[left], &source[right]).is_le());
                *output = if take_left {
                    let value = source[left];
                    left += 1;
                    value
                } else {
                    let value = source[right];
                    right += 1;
                    value
                };
                written += 1;
            }
        }
        source_is_cells = !source_is_cells;
        width = width.saturating_mul(2);
    }
    if !source_is_cells {
        cells.copy_from_slice(&scratch);
    }
    Ok(())
}

struct Layer {
    g: Grid,
    /// Committed whole-cell upper bound exceeds this layer and its guard.
    stock_above: Vec<bool>,
    /// This operation's cleared height per fine cell.
    cleared: HeightsGrid,
    /// Cell centres inside the level's region.
    inside: Vec<bool>,
    allowed: Vec<bool>,
    /// Material the cutter can reach from an allowed centre.
    reachable: Vec<bool>,
    /// Distance from the cell centre to the outside of the region (mm):
    /// `room()`, worked out from `outside` when first asked for (the rare
    /// entries into enclosed material ask; a pass does not).
    room: std::cell::OnceCell<Vec<f32>>,
    /// Cells outside the region.
    outside: Vec<bool>,
    dead: Vec<bool>,
    candidates: Vec<usize>,
    /// Starts whose pass found the material beside them too thin to cut.
    thin: Vec<Point>,
    /// The cells of the band along the walls whose material is left to the
    /// wall pass, as rows of bits like `MaterialBits` (empty: none). A pass
    /// may cut them, but none is started for them or goes on for them alone
    /// (`EngagementFrontPlan::wall_skin`).
    skin: Vec<u64>,
    z: f64,
    material_guard: f64,
    /// Cleared heights overwritten since the journal was last emptied, so a
    /// pass whose engagement was not proven can be planned again.
    journal: Vec<(usize, f64)>,
    /// `material` and `reachable` as bits (see `sync_bits`).
    bits: MaterialBits,
    /// See `most_open`.
    open: std::cell::RefCell<Option<OpenOrder>>,
    tile_entries: std::cell::RefCell<Option<entry_tiles::EntryTiles>>,
}
impl Layer {
    /// Work out `room` (a whole-grid distance transform), observing
    /// cancellation while it does (#312). `room` answers it without work
    /// once built.
    fn room_init(&self, cancel: &impl CancelSignal) -> Result<(), String> {
        if self.room.get().is_none() {
            let d = edt(&self.g, &self.outside, cancel)?
                .into_iter()
                .map(|d| d as f32)
                .collect();
            let _ = self.room.set(d);
        }
        Ok(())
    }
    /// The room to the walls per cell: `room_init` builds it interruptibly;
    /// every planning caller has initialised it before asking, so this only
    /// answers the built value (the init fallback keeps it total).
    fn room(&self) -> &[f32] {
        self.room.get_or_init(|| {
            edt(&self.g, &self.outside, &NeverCancelled)
                .expect("an uncancelled transform does not fail")
                .into_iter()
                .map(|d| d as f32)
                .collect()
        })
    }
    fn distances_to_fitting_centres(
        &self,
        clearance: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<f64>, String> {
        self.room_init(cancel)?;
        let fits = self
            .inside
            .iter()
            .zip(self.room())
            .map(|(&inside, &room)| inside && room as f64 >= clearance)
            .collect::<Vec<_>>();
        edt(&self.g, &fits, cancel)
    }

    /// The allowed cell with material that is not dead and has the most
    /// room beyond `need` (the first of equals, by cell index), and that
    /// room: where an entry into enclosed material is tried.
    ///
    /// Asked once for every entry or start that is refused, which on a
    /// large part is thousands of times a layer (#202: one layer of a
    /// 430 mm part spent seven minutes testing every cell of the grid each
    /// time). The allowed cells with material are put in order once, most
    /// room first (`OpenOrder`), and the answer is the first of them that
    /// still has material and is not dead: cells only leave (cut, or marked
    /// dead) except where `reopened` is told of one coming back. Building
    /// the order (a whole-grid scan, after the room transform) observes
    /// cancellation (#312).
    fn most_open(
        &self,
        need: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(f64, usize)>, String> {
        self.room_init(cancel)?;
        if self.allowed.len() > DENSE_CELLS {
            let mut entries = self.tile_entries.borrow_mut();
            if entries
                .as_ref()
                .is_none_or(|e| e.need.to_bits() != need.to_bits())
            {
                *entries = Some(entry_tiles::EntryTiles::build(self, need, cancel)?);
            }
            return entries.as_mut().unwrap().best(self, cancel);
        }
        let room = self.room();
        let mut open = self.open.borrow_mut();
        if open.as_ref().is_none_or(|o| o.need != need.to_bits()) {
            let stride = self.bits.stride;
            let mut cells = vec![];
            for (w, (any, allowed)) in self.bits.any.iter().zip(&self.bits.allowed).enumerate() {
                if w.is_multiple_of(512) && cancel.is_cancelled() {
                    return Err("engagement_front planning cancelled".into());
                }
                let mut word = any & allowed;
                while word != 0 {
                    let i = (w % stride) * 64 + word.trailing_zeros() as usize;
                    word &= word - 1;
                    let k = (w / stride) * self.g.nx + i;
                    cells.push((room[k] as f64 - need, k));
                }
            }
            sort_open_cells(&mut cells, cancel)?;
            *open = Some(OpenOrder {
                need: need.to_bits(),
                cells,
                next: 0,
            });
        }
        let order = open.as_mut().unwrap();
        // Cached cells only leave (cut, or marked dead): the scan skips them
        // and observes cancellation while it does (#312).
        let mut skipped = 0usize;
        while order
            .cells
            .get(order.next)
            .is_some_and(|&(_, k)| self.dead[k] || !self.material(k))
        {
            order.next += 1;
            skipped += 1;
            if skipped.is_multiple_of(4096) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
        }
        let best = order.cells.get(order.next).copied();
        #[cfg(test)]
        {
            shortcut_taken(3);
            let mut scan: Option<(f64, usize)> = None;
            for k in 0..self.stock_above.len() {
                if self.allowed[k] && !self.dead[k] && self.material(k) {
                    let room = room[k] as f64 - need;
                    if scan.is_none_or(|(b, _)| room > b) {
                        scan = Some((room, k));
                    }
                }
            }
            assert_eq!(
                best.map(|(room, k)| (room.to_bits(), k)),
                scan.map(|(room, k)| (room.to_bits(), k))
            );
        }
        Ok(best)
    }
    /// Cell `k` may have material and be alive again (an undone cut, a
    /// revived start): `most_open` looks at it again.
    fn reopened(&self, k: usize) {
        if let Some(entries) = self.tile_entries.borrow_mut().as_mut() {
            entries.reopen(self, k);
            return;
        }
        let mut open = self.open.borrow_mut();
        let Some(order) = open.as_mut() else {
            return;
        };
        if !self.allowed[k] || !self.material(k) {
            return;
        }
        let key = (self.room()[k] as f64 - f64::from_bits(order.need), k);
        match order
            .cells
            .binary_search_by(|cell| OpenOrder::order(cell, &key))
        {
            Ok(at) => order.next = order.next.min(at),
            // Not among the cells put in order (it had no material then).
            Err(_) => *open = None,
        }
    }
    /// Rebuild the material bits from the heights. Needed once, when the
    /// layer is made: `cut` and `undo` keep them current after that.
    fn sync_bits(&mut self) {
        *self.open.borrow_mut() = None;
        *self.tile_entries.borrow_mut() = None;
        let g = self.g;
        let stride = g.nx.div_ceil(64);
        self.bits = MaterialBits {
            stride,
            any: vec![0; stride * g.ny],
            reach: vec![0; stride * g.ny],
            allowed: vec![0; stride * g.ny],
            uncut: vec![0; stride * g.ny],
            version: self.bits.version + 1,
        };
        for k in 0..g.nx * g.ny {
            if self.material(k) {
                self.bits.assign(&g, k, true, self.reachable[k]);
            }
            let (w, bit) = ((k / g.nx) * stride + (k % g.nx) / 64, 1 << (k % g.nx % 64));
            if self.allowed[k] {
                self.bits.allowed[w] |= bit;
            }
            if self.cleared.at(k) > self.z {
                self.bits.uncut[w] |= bit;
            }
        }
    }
    fn undo(&mut self, to: usize) {
        while self.journal.len() > to {
            let (k, old) = self.journal.pop().unwrap();
            self.cleared.set(k, old);
            let material = self.material(k);
            self.bits.assign(&self.g, k, material, self.reachable[k]);
            let (w, bit) = (
                (k / self.g.nx) * self.bits.stride + (k % self.g.nx) / 64,
                1 << (k % self.g.nx % 64),
            );
            if old > self.z {
                self.bits.uncut[w] |= bit;
            } else {
                self.bits.uncut[w] &= !bit;
            }
            if material {
                self.reopened(k);
            }
        }
    }
    fn material(&self, k: usize) -> bool {
        self.stock_above[k] && self.cleared.at(k) > self.z + self.material_guard
    }
    fn allowed_at(&self, p: Point) -> bool {
        self.g
            .cell(p)
            .is_some_and(|(i, j)| self.allowed[self.g.idx(i, j)])
    }
    /// Whether cell `k` is left to the wall pass.
    fn in_skin(&self, k: usize) -> bool {
        let g = &self.g;
        self.skin
            .get((k / g.nx) * self.bits.stride + (k % g.nx) / 64)
            .is_some_and(|word| word >> (k % g.nx % 64) & 1 == 1)
    }
    /// How many cells with reachable material that is not left to the wall
    /// pass have their centre within `rad` of `p`, counted up to `most`.
    fn clearing_cells(&self, p: Point, rad: f64, most: usize) -> usize {
        let g = &self.g;
        let Some((lo, hi)) = g.disk_box(p, rad) else {
            return 0;
        };
        if lo[0] > hi[0] {
            return 0;
        }
        let (sure, rim) = Grid::rim_bounds(rad);
        let stride = self.bits.stride;
        let mut count = 0;
        for j in lo[1]..=hi[1] {
            let dy = g.y0 + (j as f64 + 0.5) * g.c - p[1];
            let h2 = rim - dy * dy;
            if h2 < 0. {
                continue;
            }
            let Some((i0, i1)) = g.span(g.x0, p[0], h2.sqrt(), lo[0], hi[0]) else {
                continue;
            };
            let row = &self.bits.reach[j * stride..(j + 1) * stride];
            let mut from = i0;
            while let Some(i) = bit_at_or_above(row, from, i1) {
                let dx = g.x0 + (i as f64 + 0.5) * g.c - p[0];
                if Grid::within(dx, dy, rad, sure, rim) && !self.in_skin(g.idx(i, j)) {
                    count += 1;
                    if count == most {
                        return count;
                    }
                }
                from = i + 1;
            }
        }
        count
    }
    /// Give the skin back to the passes: no wall pass is going to cut it. The
    /// starts that found nothing else beside them are open again.
    fn take_back_skin(&mut self) {
        self.skin = vec![];
        let g = self.g;
        for t in std::mem::take(&mut self.thin) {
            let Some((i, j)) = g.cell(t) else { continue };
            for jj in j.saturating_sub(3)..=(j + 3).min(g.ny - 1) {
                for ii in i.saturating_sub(3)..=(i + 3).min(g.nx - 1) {
                    self.dead[g.idx(ii, jj)] = false;
                    self.reopened(g.idx(ii, jj));
                }
            }
        }
        self.candidates.clear();
    }
    /// Mark the disk cleared; returns how many material cells it cleared.
    ///
    /// Only the cells of the disk not yet cleared to the layer change, and
    /// a pass's next step finds few: they are read from the `uncut` bits,
    /// in the order a scan of the disk meets them (the journal's order).
    fn cut(&mut self, p: Point, rad: f64) -> usize {
        let z = self.z;
        let g = self.g;
        #[cfg(test)]
        let scan = {
            let mut cells = vec![];
            g.for_disk_cells(p, rad, |k, _| {
                if self.cleared.at(k) > z {
                    cells.push(k);
                }
            });
            cells
        };
        let Some((lo, hi)) = g.disk_box(p, rad) else {
            return 0;
        };
        if lo[0] > hi[0] {
            return 0;
        }
        let (sure, rim) = Grid::rim_bounds(rad);
        let stride = self.bits.stride;
        let mark = self.journal.len();
        let mut removed = 0;
        for j in lo[1]..=hi[1] {
            let dy = g.y0 + (j as f64 + 0.5) * g.c - p[1];
            let h2 = rim - dy * dy;
            if h2 < 0. {
                continue;
            }
            let Some((i0, i1)) = g.span(g.x0, p[0], h2.sqrt(), lo[0], hi[0]) else {
                continue;
            };
            let mut from = i0;
            while let Some(i) =
                bit_at_or_above(&self.bits.uncut[j * stride..(j + 1) * stride], from, i1)
            {
                from = i + 1;
                let x = g.x0 + (i as f64 + 0.5) * g.c;
                if !Grid::within(x - p[0], dy, rad, sure, rim) {
                    continue;
                }
                let k = g.idx(i, j);
                removed += usize::from(self.material(k));
                self.journal.push((k, self.cleared.at(k)));
                self.cleared.set(k, z);
                let (w, bit) = (j * stride + i / 64, 1 << (i % 64));
                self.bits.uncut[w] &= !bit;
                self.bits.assign_at(w, bit, false, self.reachable[k]);
            }
        }
        #[cfg(test)]
        assert!(
            self.journal[mark..].iter().map(|(k, _)| k).eq(scan.iter()),
            "cut at {p:?} of {rad}"
        );
        let _ = mark;
        removed
    }
    /// Every cell a routed link from cell `start` can come to within its
    /// length limit (`routed_link`, `max_len` mm) in any search window
    /// inside the box of columns `i` and rows `j`, and possibly more: a
    /// goal outside this set is one the search does not reach.
    ///
    /// The search steps between cells that are allowed and have no material
    /// within `tight` mm, in a window around start and goal that closes a
    /// ring at its border because it does not see the material beyond; and
    /// within `relaxed` cells of path from the start it may also step on
    /// other cells. A cell it steps on, away from the start, is therefore
    /// allowed and has no material of the box within `tight` (the window
    /// lies in the box, and its ring is wider than `tight`). So every path
    /// the search follows is a path over such cells, the square of
    /// `relaxed` cells around the start counted with them.
    ///
    /// The search's distance of a cell, in 1/1024 of a cell, is at least
    /// the length of its path counted 1024 for a straight step and
    /// `LINK_DIAGONAL` for a diagonal one (`link_search`), and it returns a
    /// link only when the goal's distance is at most `max_len / c` cells. A
    /// goal whose shortest path over those cells, counted that way
    /// (`cells_within`), is longer than that is therefore not returned: its
    /// distance exceeds the limit, or it was never reached.
    #[allow(clippy::too_many_arguments)]
    fn link_reach(
        &self,
        start: (usize, usize),
        tight: f64,
        relaxed: usize,
        i: [usize; 2],
        j: [usize; 2],
        max_len: f64,
        cancel: &impl CancelSignal,
    ) -> Result<LinkReach, String> {
        let g = &self.g;
        let stride = self.bits.stride;
        let near = cells2_within(g.c, tight, false)
            .map(|d2| Near::new(&self.bits.any, stride, i, j, d2, cancel))
            .transpose()?;
        let (w0, words, rows) = (i[0] / 64, i[1] / 64 - i[0] / 64 + 1, j[1] - j[0] + 1);
        let mut pass = vec![0u64; words * rows];
        for row in 0..rows {
            if row.is_multiple_of(64) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            for w in 0..words {
                let allowed = self.bits.allowed[(j[0] + row) * stride + w0 + w];
                let blocked = near.as_ref().map_or(0, |n| n.grown[row * words + w]);
                pass[row * words + w] = allowed & !blocked;
            }
        }
        for row in start.1.saturating_sub(relaxed).max(j[0])..=(start.1 + relaxed).min(j[1]) {
            for col in start.0.saturating_sub(relaxed).max(i[0])..=(start.0 + relaxed).min(i[1]) {
                pass[(row - j[0]) * words + col / 64 - w0] |= 1 << (col % 64);
            }
        }
        Ok(LinkReach {
            version: self.bits.version,
            start: g.idx(start.0, start.1),
            max_len: max_len.to_bits(),
            i,
            j,
            // (A whole number at or above the limit in 1/1024 of a cell.)
            reach: cells_within(
                &pass,
                words,
                (start.0 - w0 * 64, start.1 - j[0]),
                (max_len / g.c * 1024. * (1. + 1e-9)).ceil() as u64 + 1,
                cancel,
            )?,
            words,
        })
    }
    /// What a `for_disk(p, rad)` scan keeping the first cell of the smallest
    /// distance finds among the cells whose bit is set in `bits`: that
    /// cell, its centre and its distance. The same cell, to the bit:
    ///
    /// 1. Rows outward from `p`, the set bit nearest `p`'s column on each
    ///    side, give an upper bound on the smallest squared distance.
    /// 2. Every set cell of the scan's own box within that bound (and
    ///    `DISTANCE_SLACK`) is then measured exactly as the scan measures
    ///    it (`hypot`, `d <= rad`), in the scan's order, and the first of
    ///    the smallest kept. A cell left out is farther than a measured
    ///    one by more than the slack, so the scan would not have kept it;
    ///    cells at equal distance are all measured, so the scan's choice
    ///    between them stands.
    fn nearest_set(&self, bits: &[u64], p: Point, rad: f64) -> Option<(usize, Point, f64)> {
        let g = &self.g;
        let (lo, hi) = g.disk_box(p, rad)?;
        if lo[0] > hi[0] || lo[1] > hi[1] {
            return None;
        }
        let stride = self.bits.stride;
        let row = |j: usize| &bits[j * stride..(j + 1) * stride];
        let cx = |i: usize| g.x0 + (i as f64 + 0.5) * g.c;
        let cy = |j: usize| g.y0 + (j as f64 + 0.5) * g.c;
        let (w0, w1) = (lo[0] / 64, hi[0] / 64);
        let mask0 = u64::MAX << (lo[0] % 64);
        let mask1 = u64::MAX >> (63 - hi[0] % 64);
        let row_nonempty = |rj: &[u64]| -> bool {
            if w0 == w1 {
                (rj[w0] & mask0 & mask1) != 0
            } else {
                if (rj[w0] & mask0) != 0 || (rj[w1] & mask1) != 0 {
                    return true;
                }
                rj[w0 + 1..w1].iter().any(|&w| w != 0)
            }
        };
        let mut bound = rad * rad * (1. + DISTANCE_SLACK);
        let column = ((p[0] - g.x0) / g.c - 0.5).round();
        let ic_full = column.clamp(lo[0] as f64, hi[0] as f64) as usize;
        let look = |j: usize, bound: &mut f64| {
            let rj = row(j);
            if !row_nonempty(rj) {
                return;
            }
            let dy = cy(j) - p[1];
            let dy2 = dy * dy;
            if dy2 > *bound {
                return;
            }
            // The nearest set bit on row j to column `ic_full` in [lo[0], hi[0]]
            // minimizes dx^2 on this row without needing sqrt or g.span.
            if let Some(i) = bit_at_or_below(rj, ic_full, lo[0]) {
                let dx = cx(i) - p[0];
                *bound = bound.min(dx * dx + dy2);
            }
            if let Some(i) = bit_at_or_above(rj, ic_full, hi[0]) {
                let dx = cx(i) - p[0];
                *bound = bound.min(dx * dx + dy2);
            }
        };
        let middle = ((p[1] - g.y0) / g.c - 0.5)
            .round()
            .clamp(lo[1] as f64, hi[1] as f64) as usize;
        let (mut up, mut down) = (middle, middle);
        let (mut more_up, mut more_down) = (true, true);
        while more_up || more_down {
            if more_up {
                let dy = cy(up) - p[1];
                if dy > 0. && dy * dy > bound {
                    more_up = false;
                } else {
                    look(up, &mut bound);
                    up += 1;
                    more_up = up <= hi[1];
                }
            }
            if more_down {
                if down == lo[1] {
                    more_down = false;
                } else {
                    down -= 1;
                    let dy = cy(down) - p[1];
                    if dy < 0. && dy * dy > bound {
                        more_down = false;
                    } else {
                        look(down, &mut bound);
                    }
                }
            }
        }
        let within = bound * (1. + DISTANCE_SLACK);
        let (j0, j1) = g.span(g.y0, p[1], within.sqrt(), lo[1], hi[1])?;
        let mut best: Option<(usize, Point, f64)> = None;
        let mut consider = |i: usize, j: usize, x: f64, y: f64| {
            let d = metallic::hypot(x - p[0], y - p[1]);
            if d <= rad {
                let idx = g.idx(i, j);
                if best.is_none_or(|(bi, _, b)| d < b || (d == b && idx < bi)) {
                    best = Some((idx, [x, y], d));
                }
            }
        };
        for j in j0..=j1 {
            let rj = row(j);
            if !row_nonempty(rj) {
                continue;
            }
            let y = cy(j);
            let h2 = within - (y - p[1]) * (y - p[1]);
            if h2 < 0. {
                continue;
            }
            // Scan outward from the column nearest p[0] and stop as soon as
            // dx^2 exceeds h2; tie-breaking by grid index matches row-major scan.
            let mut down = Some(ic_full);
            while let Some(at) = down {
                let Some(i) = bit_at_or_below(rj, at, lo[0]) else {
                    break;
                };
                let x = cx(i);
                let dx = x - p[0];
                if dx * dx > h2 {
                    break;
                }
                consider(i, j, x, y);
                down = i.checked_sub(1).filter(|&next| next >= lo[0]);
            }
            let mut up = ic_full + 1;
            while up <= hi[0] {
                let Some(i) = bit_at_or_above(rj, up, hi[0]) else {
                    break;
                };
                let x = cx(i);
                let dx = x - p[0];
                if dx * dx > h2 {
                    break;
                }
                consider(i, j, x, y);
                up = i + 1;
            }
        }
        best
    }
    /// Whether a `for_disk(p, rad)` scan meets a cell whose bit is set in
    /// `bits` at a distance of at most `limit`: each set cell that can be
    /// that near is measured exactly as the scan measures it.
    fn any_set_within(&self, bits: &[u64], p: Point, rad: f64, limit: f64) -> bool {
        let g = &self.g;
        let Some((lo, hi)) = g.disk_box(p, rad) else {
            return false;
        };
        if lo[0] > hi[0] || lo[1] > hi[1] {
            return false;
        }
        let stride = self.bits.stride;
        let within = limit * limit * (1. + DISTANCE_SLACK);
        let Some((j0, j1)) = g.span(g.y0, p[1], within.sqrt(), lo[1], hi[1]) else {
            return false;
        };
        let (w0, w1) = (lo[0] / 64, hi[0] / 64);
        let mask0 = u64::MAX << (lo[0] % 64);
        let mask1 = u64::MAX >> (63 - hi[0] % 64);
        let ic = ((p[0] - g.x0) / g.c - 0.5)
            .round()
            .clamp(lo[0] as f64, hi[0] as f64) as usize;
        for j in j0..=j1 {
            let row = &bits[j * stride..(j + 1) * stride];
            let nonempty = if w0 == w1 {
                (row[w0] & mask0 & mask1) != 0
            } else {
                (row[w0] & mask0) != 0
                    || (row[w1] & mask1) != 0
                    || row[w0 + 1..w1].iter().any(|&w| w != 0)
            };
            if !nonempty {
                continue;
            }
            let y = g.y0 + (j as f64 + 0.5) * g.c;
            let h2 = within - (y - p[1]) * (y - p[1]);
            if h2 < 0. {
                continue;
            }
            // If the set bits closest to p[0] on either side of ic are farther
            // than limit, no other set bit on this row can be within limit.
            for i in [
                bit_at_or_below(row, ic, lo[0]),
                bit_at_or_above(row, ic, hi[0]),
            ]
            .into_iter()
            .flatten()
            {
                let x = g.x0 + (i as f64 + 0.5) * g.c;
                let dx = x - p[0];
                if dx * dx <= h2 {
                    let d = metallic::hypot(dx, y - p[1]);
                    if d <= rad && d <= limit {
                        return true;
                    }
                }
            }
        }
        false
    }
    /// Material cell centres a step of up to `reach` from `p` can meet.
    /// Only reachable material counts: stock no allowed centre can cut (the
    /// part and its allowance beyond the region) lies just past the cutter
    /// along every wall, and counting it made a pass ride the wall through
    /// cleared air on material it could never remove.
    ///
    /// Read from the material bits: the cells a scan of the disk
    /// (`gather_scan`) collects, in the same order.
    fn gather(&self, p: Point, reach: f64, out: &mut Vec<Point>) {
        out.clear();
        let g = &self.g;
        let Some((lo, hi)) = g.disk_box(p, reach) else {
            return;
        };
        if lo[0] > hi[0] {
            return;
        }
        let (sure, rim) = Grid::rim_bounds(reach);
        let stride = self.bits.stride;
        for j in lo[1]..=hi[1] {
            let y = g.y0 + (j as f64 + 0.5) * g.c;
            let dy = y - p[1];
            let h2 = rim - dy * dy;
            if h2 < 0. {
                continue;
            }
            let Some((i0, i1)) = g.span(g.x0, p[0], h2.sqrt(), lo[0], hi[0]) else {
                continue;
            };
            let row = &self.bits.reach[j * stride..(j + 1) * stride];
            let mut from = i0;
            while let Some(i) = bit_at_or_above(row, from, i1) {
                let x = g.x0 + (i as f64 + 0.5) * g.c;
                if Grid::within(x - p[0], dy, reach, sure, rim) {
                    out.push([x, y]);
                }
                from = i + 1;
            }
        }
        #[cfg(test)]
        {
            let mut scan = vec![];
            self.gather_scan(p, reach, &mut scan);
            let exact =
                |v: &[Point]| -> Vec<[u64; 2]> { v.iter().map(|q| q.map(f64::to_bits)).collect() };
            assert_eq!(exact(out), exact(&scan), "gather at {p:?} within {reach}");
        }
    }
    /// `gather` as a scan of every cell of the disk.
    #[cfg(test)]
    fn gather_scan(&self, p: Point, reach: f64, out: &mut Vec<Point>) {
        out.clear();
        self.g.for_disk(p, reach, |k, q, _| {
            if self.reachable[k] && self.material(k) {
                out.push(q);
            }
        });
    }
}

/// A cached start candidate (cell `k`, at index `at` of `Layer::candidates`)
/// and its squared distance from the cutter. Ordered by that, then by the
/// place in the list.
struct NearStart {
    d2: f64,
    at: usize,
    k: usize,
}
impl Ord for NearStart {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.d2.total_cmp(&other.d2).then(self.at.cmp(&other.at))
    }
}
impl PartialOrd for NearStart {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl PartialEq for NearStart {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}
impl Eq for NearStart {}

/// The cached start candidates of a layer by distance from `pos`, measured
/// once. `take` hands out what a scan of the whole list for the nearest
/// would (`nearest_start_scan`: the smallest distance, and of equal ones
/// the first in the list), and removes it from the list the same way, so
/// the list stays in the same order.
///
/// The queue is ordered by squared distance, which costs no square root
/// per candidate. The scan compares distances (`hypot`), and two
/// candidates whose squares differ in the last places can have the same
/// distance: so the candidates whose squares are within `DISTANCE_SLACK` of
/// the smallest are measured as the scan measures them, and the scan's
/// choice among them is taken. A candidate farther than that is farther by
/// more than rounding and is not the scan's choice.
struct StartQueue {
    pos: Point,
    heap: std::collections::BinaryHeap<std::cmp::Reverse<NearStart>>,
}
impl StartQueue {
    fn offset(layer: &Layer, pos: Point, k: usize) -> Point {
        let q = layer.g.center(k);
        [q[0] - pos[0], q[1] - pos[1]]
    }
    fn near(layer: &Layer, pos: Point, at: usize) -> std::cmp::Reverse<NearStart> {
        let k = layer.candidates[at];
        let v = Self::offset(layer, pos, k);
        std::cmp::Reverse(NearStart {
            d2: v[0] * v[0] + v[1] * v[1],
            at,
            k,
        })
    }
    fn new(layer: &Layer, pos: Point) -> Self {
        let all: Vec<_> = (0..layer.candidates.len())
            .map(|at| Self::near(layer, pos, at))
            .collect();
        Self {
            pos,
            heap: all.into(),
        }
    }
    /// Remove the nearest candidate from the layer's list and return it.
    fn take(&mut self, layer: &mut Layer) -> Option<usize> {
        // The list fills a removed slot with its last entry. That entry is
        // queued again under its new slot (below); its old queue entry
        // names a slot past the list's end from then on (the list only
        // shrinks here) and is skipped.
        let current = |layer: &Layer, n: &NearStart| layer.candidates.get(n.at) == Some(&n.k);
        let mut best: Option<(f64, NearStart)> = None;
        let mut others = vec![];
        let mut within = f64::INFINITY;
        while let Some(std::cmp::Reverse(n)) = self.heap.peek() {
            if n.d2 > within {
                break;
            }
            let std::cmp::Reverse(n) = self.heap.pop().unwrap();
            if !current(layer, &n) {
                continue;
            }
            if best.is_none() {
                within = n.d2 * (1. + DISTANCE_SLACK);
            }
            let v = Self::offset(layer, self.pos, n.k);
            let d = v[0].hypot(v[1]);
            let nearer = match &best {
                Some((b, held)) => d.total_cmp(b).then(n.at.cmp(&held.at)).is_lt(),
                None => true,
            };
            if nearer {
                others.extend(best.replace((d, n)).map(|(_, n)| n));
            } else {
                others.push(n);
            }
        }
        self.heap.extend(others.into_iter().map(std::cmp::Reverse));
        let best = best.map(|(_, n)| (n.at, n.k));
        #[cfg(test)]
        assert_eq!(best, nearest_start_scan(layer, self.pos));
        let (at, k) = best?;
        layer.candidates.swap_remove(at);
        if at < layer.candidates.len() {
            self.heap.push(Self::near(layer, self.pos, at));
        }
        Some(k)
    }
}

/// The nearest cached start candidate to `pos` by a scan of the whole list
/// (index in the list, cell): the definition the queue in `plan_pass` is
/// tested against.
#[cfg(test)]
fn nearest_start_scan(layer: &Layer, pos: Point) -> Option<(usize, usize)> {
    layer
        .candidates
        .iter()
        .enumerate()
        .map(|(i, &k)| {
            let q = layer.g.center(k);
            (i, k, (q[0] - pos[0]).hypot(q[1] - pos[1]))
        })
        .min_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(i, k, _)| (i, k))
}

/// Smoothed material area (mm²) inside the cutter disk centred at `p`.
///
/// A cell counts 1 when its centre is half a cell or more inside the disk,
/// 0 when half a cell or more outside, and in between by its distance.
/// Only the cells in between need that distance (a square root): the
/// squared distance tells the others apart (`smoothing_band`), and they add
/// exactly 1 or nothing, as the formula gives for them (`area_plain`).
#[cfg(test)]
fn area(cells: &[Point], p: Point, r: f64, c: f64) -> f64 {
    let (full, none) = smoothing_band(r, c, 0.5);
    let mut n = 0.;
    for q in cells {
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let d2 = dx * dx + dy * dy;
        if d2 >= none {
            continue;
        }
        if d2 <= full {
            n += 1.;
            continue;
        }
        n += ((r - dx.hypot(dy)) / c + 0.5).clamp(0., 1.);
    }
    #[cfg(test)]
    assert_eq!((n * c * c).to_bits(), area_plain(cells, p, r, c).to_bits());
    n * c * c
}

/// `x + 1.` taken `n` times, for `x >= 0`: the same value, to the bit.
///
/// Between two powers of two (the upper one included) the numbers `x + j`
/// for whole `j` are all representable when `x` is (they are multiples of
/// `x`'s last place, which is at most 1 below 2^53), so those additions are
/// exact and any number of them is one exact addition. Only an addition
/// that passes a power of two rounds, and it is made on its own here as it
/// would be in turn.
fn add_ones(mut x: f64, mut n: usize) -> f64 {
    while n > 0 {
        if !(1. ..9e15).contains(&x) {
            x += 1.;
            n -= 1;
            continue;
        }
        // The next power of two above `x`, and the whole steps up to it.
        let top = f64::from_bits(((x.to_bits() >> 52) + 1) << 52);
        let room = (top - x).floor();
        if room >= 1. {
            let steps = if room < n as f64 { room as usize } else { n };
            x += steps as f64;
            n -= steps;
        } else {
            x += 1.;
            n -= 1;
        }
    }
    x
}

/// One entry of the cells a step's load sums read (`step_cells`).
#[derive(Clone, Copy, Debug)]
enum LoadCell {
    /// So many cells in a row that lie inside the cutter by half a cell or
    /// more wherever the step goes: each counts 1.
    Full(usize),
    /// A cell centre whose count depends on where the step goes.
    At(Point),
}

/// The material cells gathered around `p` (`Layer::gather`) as the load
/// sums of a step of length `ds` from `p` read them: in the same order,
/// every run of cells that are half a cell or more inside the cutter at
/// any point `ds` from `p` as one count, and the cells that are two cells
/// and a half or more outside it at every such point left out.
///
/// The steering tries some 26 directions for each step and sums over these
/// cells for each. A cell within r - c/2 - ds of `p` is within r - c/2 of
/// every centre tried (the triangle inequality, with `DISTANCE_SLACK` to
/// spare), so it counts exactly 1 in the area and nothing in the ring each
/// time: its distance need not be taken 26 times. Likewise a cell beyond
/// r + 5c/2 + ds counts nothing. The sums are built in the same order with
/// the same terms (`add_ones` for a run of ones), so they are the same to
/// the bit (#192).
fn step_cells(cells: &[Point], p: Point, ds: f64, r: f64, c: f64, out: &mut Vec<LoadCell>) {
    out.clear();
    let (inner, outer) = (r - 0.5 * c - ds, r + 2.5 * c + ds);
    let full = if inner >= c {
        inner * inner * (1. - DISTANCE_SLACK)
    } else {
        -1.
    };
    let none = outer * outer * (1. + DISTANCE_SLACK);
    for q in cells {
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let d2 = dx * dx + dy * dy;
        if d2 >= none {
            continue;
        }
        if d2 <= full {
            if let Some(LoadCell::Full(n)) = out.last_mut() {
                *n += 1;
            } else {
                out.push(LoadCell::Full(1));
            }
        } else {
            out.push(LoadCell::At(*q));
        }
    }
}

/// `area` over a step's cells (`step_cells`).
fn area_of(cells: &[LoadCell], p: Point, r: f64, c: f64) -> f64 {
    let (full, none) = smoothing_band(r, c, 0.5);
    let mut n = 0.;
    for cell in cells {
        let q = match *cell {
            LoadCell::Full(k) => {
                n = add_ones(n, k);
                continue;
            }
            LoadCell::At(q) => q,
        };
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let d2 = dx * dx + dy * dy;
        if d2 >= none {
            continue;
        }
        if d2 <= full {
            n += 1.;
            continue;
        }
        n += ((r - dx.hypot(dy)) / c + 0.5).clamp(0., 1.);
    }
    n * c * c
}

/// What a cell centre `d` from the cutter's centre counts in the rings of one
/// cell and of the next cell outside the cutter; `within` is what it counts
/// inside.
fn ring_counts(d: f64, within: f64, r: f64, c: f64) -> [f64; 2] {
    let near = ((r + c - d) / c + 0.5).clamp(0., 1.);
    let far = ((r + 2. * c - d) / c + 0.5).clamp(0., 1.);
    [near - within, far - near]
}

/// The contact angle (rad) at the cutter's rim from the cells counted in the
/// two rings outside it (`ring_counts`).
///
/// A ring one cell wide reads the angle material spans half a cell outside
/// the rim, not at it. Beside a straight front that is nearly the same, but a
/// front that curves round the cutter, as every pass inside a pocket meets,
/// runs close along the rim, and half a cell out the span is wider: by 4 to 7
/// degrees where the path turns on under half the cutter radius. The next
/// ring reads it a cell further out, so the rim's own angle is the first
/// reading less half of what the second adds to it. Where the second reads
/// less (a strip that ends there, a wall) the first stands.
fn rim_contact(near: f64, far: f64, r: f64, c: f64) -> f64 {
    let (first, second) = (near * c / (r + c / 2.), far * c / (r + 1.5 * c));
    first - 0.5 * (second - first).max(0.)
}

/// `step_load` over a step's cells (`step_cells`).
fn step_load_of(cells: &[LoadCell], p: Point, u: Point, r: f64, c: f64) -> (f64, f64) {
    let (full, none) = smoothing_band(r, c, 2.5);
    let (_, area_none) = smoothing_band(r, c, 0.5);
    let (mut inside, mut rings) = (0., [0.; 2]);
    for cell in cells {
        let q = match *cell {
            LoadCell::Full(k) => {
                inside = add_ones(inside, k);
                continue;
            }
            LoadCell::At(q) => q,
        };
        let v = [q[0] - p[0], q[1] - p[1]];
        let d2 = v[0] * v[0] + v[1] * v[1];
        if d2 >= none {
            continue;
        }
        if d2 <= full {
            inside += 1.;
            continue;
        }
        let ahead = v[0] * u[0] + v[1] * u[1] >= 0.;
        // Behind the cutter a cell counts in the area only, and from half a
        // cell outside the rim (`area_none`, clear of rounding) its count
        // there clamps to 0: adding that changes no bit of a sum that starts
        // at 0 and never falls.
        if !ahead && d2 >= area_none {
            continue;
        }
        let d = v[0].hypot(v[1]);
        let within = ((r - d) / c + 0.5).clamp(0., 1.);
        inside += within;
        if ahead {
            let [near, far] = ring_counts(d, within, r, c);
            rings[0] += near;
            rings[1] += far;
        }
    }
    (inside * c * c, rim_contact(rings[0], rings[1], r, c))
}

/// Smoothed count of the cells inside the cutter disk at `p` that were not
/// inside it at `prev` (farther than `r` from there): what a link step from
/// `prev` to `p` newly meets. Roots only where the answer depends on them,
/// as in `area` (`fresh_cells_plain` is the formula).
fn fresh_cells(cells: &[Point], prev: Point, p: Point, r: f64, c: f64) -> f64 {
    let (full, none) = smoothing_band(r, c, 0.5);
    let (sure, rim) = Grid::rim_bounds(r);
    let mut new = 0.;
    for q in cells {
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let d2 = dx * dx + dy * dy;
        if d2 >= none || Grid::within(q[0] - prev[0], q[1] - prev[1], r, sure, rim) {
            continue;
        }
        new += if d2 <= full {
            1.
        } else {
            ((r - dx.hypot(dy)) / c + 0.5).clamp(0., 1.)
        };
    }
    #[cfg(test)]
    assert_eq!(
        f64::to_bits(new),
        fresh_cells_plain(cells, prev, p, r, c).to_bits()
    );
    new
}

/// `fresh_cells` by its formula, every cell measured.
#[cfg(test)]
fn fresh_cells_plain(cells: &[Point], prev: Point, p: Point, r: f64, c: f64) -> f64 {
    let mut new = 0.;
    for q in cells {
        if metallic::hypot(q[0] - prev[0], q[1] - prev[1]) > r {
            new += ((r - (q[0] - p[0]).hypot(q[1] - p[1])) / c + 0.5).clamp(0., 1.);
        }
    }
    new
}

/// Squared distances from a disk's centre at which a cell centre is surely
/// half a cell or more inside its radius `r` (so `((r - d) / c + 0.5)`
/// clamps to 1), and surely `outside` cells or more beyond it (so the
/// smoothed count out to there clamps to 0). `DISTANCE_SLACK` keeps both
/// clear of rounding; the cells between are measured.
fn smoothing_band(r: f64, c: f64, outside: f64) -> (f64, f64) {
    let (inner, outer) = (r - 0.5 * c, r + outside * c);
    // (Only for a disk of some cells: the slack is relative to its radius.)
    let full = if inner >= c {
        inner * inner * (1. - DISTANCE_SLACK)
    } else {
        -1.
    };
    (full, outer * outer * (1. + DISTANCE_SLACK))
}

/// `area` by its formula, every cell measured.
#[cfg(test)]
fn area_plain(cells: &[Point], p: Point, r: f64, c: f64) -> f64 {
    let mut n = 0.;
    for q in cells {
        let d = (q[0] - p[0]).hypot(q[1] - p[1]);
        n += ((r - d) / c + 0.5).clamp(0., 1.);
    }
    n * c * c
}

/// One sweep over the cells for a step to `p` heading along `u`: the
/// smoothed material area (mm2) inside the cutter disk, as `area`, and the
/// estimated contact angle (rad): the material in the rings of one cell and
/// of the next just outside the cutter's leading half, as arc length over
/// their radii, taken to the rim (`rim_contact`). (Behind the widest point
/// the rings hold the wall the pass leaves beside its own trail, which the
/// cutter no longer touches.) The exact bound is proven afterwards
/// (`EngagementFrontPlan::prove`).
///
/// As in `area`, only the cells whose count depends on their distance are
/// measured: those from half a cell inside the cutter to two cells and a half
/// outside it. Nearer cells add 1 to the area and nothing to the rings;
/// farther cells add nothing to either (`step_load_plain` is the formula).
#[cfg(test)]
fn step_load(cells: &[Point], p: Point, u: Point, r: f64, c: f64) -> (f64, f64) {
    let (full, none) = smoothing_band(r, c, 2.5);
    let (mut inside, mut rings) = (0., [0.; 2]);
    for q in cells {
        let v = [q[0] - p[0], q[1] - p[1]];
        let d2 = v[0] * v[0] + v[1] * v[1];
        if d2 >= none {
            continue;
        }
        if d2 <= full {
            inside += 1.;
            continue;
        }
        let d = v[0].hypot(v[1]);
        let within = ((r - d) / c + 0.5).clamp(0., 1.);
        inside += within;
        if v[0] * u[0] + v[1] * u[1] >= 0. {
            let [near, far] = ring_counts(d, within, r, c);
            rings[0] += near;
            rings[1] += far;
        }
    }
    let load = (inside * c * c, rim_contact(rings[0], rings[1], r, c));
    #[cfg(test)]
    {
        let plain = step_load_plain(cells, p, u, r, c);
        assert_eq!(
            (load.0.to_bits(), load.1.to_bits()),
            (plain.0.to_bits(), plain.1.to_bits())
        );
    }
    load
}

/// `step_load` by its formula, every cell measured.
#[cfg(test)]
fn step_load_plain(cells: &[Point], p: Point, u: Point, r: f64, c: f64) -> (f64, f64) {
    let (mut inside, mut rings) = (0., [0.; 2]);
    for q in cells {
        let v = [q[0] - p[0], q[1] - p[1]];
        let d = v[0].hypot(v[1]);
        let within = ((r - d) / c + 0.5).clamp(0., 1.);
        inside += within;
        if v[0] * u[0] + v[1] * u[1] >= 0. {
            let [near, far] = ring_counts(d, within, r, c);
            rings[0] += near;
            rings[1] += far;
        }
    }
    (inside * c * c, rim_contact(rings[0], rings[1], r, c))
}

/// A signal that never fires: for a transform whose caller cannot cancel
/// it (the `Layer::room` fallback, which its planning callers have all
/// initialised with a real signal first, #312) and for tests.
pub(crate) struct NeverCancelled;
impl CancelSignal for NeverCancelled {
    fn is_cancelled(&self) -> bool {
        false
    }
}

/// Exact squared Euclidean distance transform (Felzenszwalb & Huttenlocher,
/// "Distance Transforms of Sampled Functions", 2012): distance in mm from each
/// cell centre to the nearest `true` cell centre (1e9 when none). One pass per
/// column and row of the grid; cancellation is observed every 64 of them (#312).
fn edt(g: &Grid, mask: &[bool], cancel: &impl CancelSignal) -> Result<Vec<f64>, String> {
    const INF: f64 = 1e20;
    fn pass(f: &[f64], out: &mut [f64], v: &mut [usize], z: &mut [f64]) {
        let n = f.len();
        let mut k = 0usize;
        v[0] = 0;
        z[0] = f64::NEG_INFINITY;
        z[1] = f64::INFINITY;
        for q in 1..n {
            loop {
                let p = v[k];
                let s = ((f[q] + q as f64 * q as f64) - (f[p] + p as f64 * p as f64))
                    / (2. * q as f64 - 2. * p as f64);
                if s <= z[k] {
                    if k == 0 {
                        v[0] = q;
                        z[0] = f64::NEG_INFINITY;
                        z[1] = f64::INFINITY;
                        break;
                    }
                    k -= 1;
                } else {
                    k += 1;
                    v[k] = q;
                    z[k] = s;
                    z[k + 1] = f64::INFINITY;
                    break;
                }
            }
        }
        k = 0;
        for (q, o) in out.iter_mut().enumerate() {
            while z[k + 1] < q as f64 {
                k += 1;
            }
            let d = q as f64 - v[k] as f64;
            *o = d * d + f[v[k]];
        }
    }
    let (nx, ny) = (g.nx, g.ny);
    let mut f: Vec<f64> = mask.iter().map(|&m| if m { 0. } else { INF }).collect();
    let n = nx.max(ny);
    let (mut v, mut zz) = (vec![0usize; n], vec![0f64; n + 1]);
    let (mut col, mut out) = (vec![0f64; ny], vec![0f64; ny]);
    for i in 0..nx {
        if i.is_multiple_of(64) && cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        for j in 0..ny {
            col[j] = f[j * nx + i];
        }
        pass(&col, &mut out, &mut v, &mut zz);
        for j in 0..ny {
            f[j * nx + i] = out[j];
        }
    }
    let mut row = vec![0f64; nx];
    let mut out = vec![0f64; nx];
    for j in 0..ny {
        if j.is_multiple_of(64) && cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        row.copy_from_slice(&f[j * nx..(j + 1) * nx]);
        pass(&row, &mut out, &mut v, &mut zz);
        f[j * nx..(j + 1) * nx].copy_from_slice(&out);
    }
    for d in &mut f {
        *d = if *d >= INF / 2. { 1e9 } else { d.sqrt() * g.c };
    }
    Ok(f)
}

/// Flatten a region boundary to straight segments with sagitta <= `sag`.
fn flatten(b: &Boundary, sag: f64, out: &mut Vec<(Point, Point)>) {
    for s in Stroke::from_boundary(b) {
        let Some((c, sweep)) = s.arc else {
            out.push((s.a, s.b));
            continue;
        };
        let rho = metallic::hypot(s.a[0] - c[0], s.a[1] - c[1]);
        let step = 2. * metallic::acos((1. - sag / rho).clamp(-1., 1.));
        let n = ((sweep.abs() / step.max(1e-6)).ceil() as usize).clamp(1, 1 << 16);
        let a0 = metallic::atan2(s.a[1] - c[1], s.a[0] - c[0]);
        let mut prev = s.a;
        for t in 1..=n {
            let p = if t == n {
                s.b
            } else {
                let a = a0 + sweep * t as f64 / n as f64;
                [c[0] + rho * metallic::cos(a), c[1] + rho * metallic::sin(a)]
            };
            out.push((prev, p));
            prev = p;
        }
    }
}

/// A line (`None`) or an arc (its centre and signed sweep) through some points.
type Fit = Option<(Point, f64)>;

/// The unit direction of travel at the end of a stroke (`None` for one of no
/// length).
fn end_tangent(s: &Stroke) -> Option<Point> {
    match s.arc {
        None => {
            let (dx, dy) = (s.b[0] - s.a[0], s.b[1] - s.a[1]);
            let l = metallic::hypot(dx, dy);
            (l >= 1e-9).then_some([dx / l, dy / l])
        }
        Some((c, sweep)) => {
            let (rx, ry) = (s.b[0] - c[0], s.b[1] - c[1]);
            let rho = metallic::hypot(rx, ry);
            if rho < 1e-9 {
                return None;
            }
            let sign = if sweep >= 0. { 1. } else { -1. };
            Some([-sign * ry / rho, sign * rx / rho])
        }
    }
}

/// The line, or else the arc through the first, middle and last point, that
/// passes within `tol` of every point of `q` in their order. `None`: neither
/// does.
fn free_fit(q: &[Point], tol: f64, max_radius: f64) -> Option<Fit> {
    let (a, b) = (q[0], *q.last().unwrap());
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = metallic::hypot(dx, dy);
    if l < 1e-9 {
        return None;
    }
    if q.iter().all(|p| {
        let along = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l;
        ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / l <= tol
            && along >= -tol
            && along <= l + tol
    }) {
        return Some(None);
    }
    if q.len() < 3 {
        return None;
    }
    let m = q[q.len() / 2];
    let d = 2. * (a[0] * (m[1] - b[1]) + m[0] * (b[1] - a[1]) + b[0] * (a[1] - m[1]));
    if d.abs() < 1e-12 {
        return None;
    }
    let (a2, m2, b2) = (
        a[0] * a[0] + a[1] * a[1],
        m[0] * m[0] + m[1] * m[1],
        b[0] * b[0] + b[1] * b[1],
    );
    let c = [
        (a2 * (m[1] - b[1]) + m2 * (b[1] - a[1]) + b2 * (a[1] - m[1])) / d,
        (a2 * (b[0] - m[0]) + m2 * (a[0] - b[0]) + b2 * (m[0] - a[0])) / d,
    ];
    let rho = metallic::hypot(a[0] - c[0], a[1] - c[1]);
    if rho > max_radius
        || q.iter()
            .any(|p| (metallic::hypot(p[0] - c[0], p[1] - c[1]) - rho).abs() > tol)
    {
        return None;
    }
    let mut sweep = 0.;
    for w in q.windows(2) {
        let mut da = metallic::atan2(w[1][1] - c[1], w[1][0] - c[0])
            - metallic::atan2(w[0][1] - c[1], w[0][0] - c[0]);
        if da > PI {
            da -= TAU;
        }
        if da < -PI {
            da += TAU;
        }
        // A fitted arc must turn monotonically through its points.
        if sweep != 0. && da != 0. && da.signum() != f64::signum(sweep) {
            return None;
        }
        sweep += da;
    }
    (sweep.abs() <= 0.9 * PI && sweep != 0.).then_some(Some((c, sweep)))
}

/// The line or arc from the first point of `q` to its last that leaves in the
/// unit direction `t` and passes within `tol` of every point in their order.
/// `None`: there is none, or it would run through the points backwards.
fn tangent_fit(q: &[Point], t: Point, tol: f64, max_radius: f64) -> Option<Fit> {
    let (a, b) = (q[0], *q.last().unwrap());
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l = metallic::hypot(dx, dy);
    if l < 1e-9 {
        return None;
    }
    let cross = t[0] * dy - t[1] * dx;
    let dot = t[0] * dx + t[1] * dy;
    if dot > 0.
        && cross.abs() <= 1e-6 * l
        && q.iter().all(|p| {
            let along = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l;
            ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / l <= tol
                && along >= -tol
                && along <= l + tol
        })
    {
        return Some(None);
    }
    if cross.abs() < 1e-12 * l {
        return None;
    }
    let s = (l * l) / (2. * cross);
    let rho = s.abs();
    if !rho.is_finite() || rho > max_radius {
        return None;
    }
    let c = [a[0] - s * t[1], a[1] + s * t[0]];
    if q.iter()
        .any(|p| (metallic::hypot(p[0] - c[0], p[1] - c[1]) - rho).abs() > tol)
    {
        return None;
    }
    let mut sweep = 0.;
    for w in q.windows(2) {
        let mut da = metallic::atan2(w[1][1] - c[1], w[1][0] - c[0])
            - metallic::atan2(w[0][1] - c[1], w[0][0] - c[0]);
        if da > PI {
            da -= TAU;
        }
        if da < -PI {
            da += TAU;
        }
        if sweep != 0. && da != 0. && da.signum() != f64::signum(sweep) {
            return None;
        }
        sweep += da;
    }
    (sweep.abs() <= 0.9 * PI && sweep != 0. && sweep * cross > 0.).then_some(Some((c, sweep)))
}

/// Greedy line/arc fit of a polyline: each output stroke passes within `tol`
/// of every point it replaces. A stroke leaves in the direction the stroke
/// before it arrived in (`tangent` for the first: the end of what the
/// polyline continues) whenever such a stroke spans at least 80% of the
/// points the unconstrained fit does, so a real corner does not break up the
/// long arc after it.
fn fit_strokes(pts: &[Point], tol: f64, max_radius: f64, tangent: Option<Point>) -> Vec<Stroke> {
    let mut out = vec![];
    let mut prev_tangent = tangent;
    let mut i = 0;
    while i + 1 < pts.len() {
        let mut fb = (i + 1, None);
        let mut j = i + 1;
        while j < pts.len() {
            match free_fit(&pts[i..=j], tol, max_radius) {
                Some(f) => {
                    fb = (j, f);
                    j += 1;
                }
                None if j == i + 1 => {
                    // Coincident points: skip.
                    fb = (j, None);
                    break;
                }
                None => break,
            }
        }
        let mut best = fb;
        if let Some(t) = prev_tangent
            && pts[i] != pts[fb.0]
        {
            let mut tbest: Option<(usize, Fit)> = None;
            let mut tj = i + 1;
            while tj < pts.len() {
                match tangent_fit(&pts[i..=tj], t, tol, max_radius) {
                    Some(f) => {
                        tbest = Some((tj, f));
                        tj += 1;
                    }
                    None if tj == i + 1 => {
                        tj += 1;
                    }
                    None => break,
                }
            }
            if let Some((tj, tarc)) = tbest
                && (tj >= i + 3 || tarc.is_none())
                && (tj - i) * 5 >= (fb.0 - i) * 4
            {
                best = (tj, tarc);
            }
        }
        let (j, arc) = best;
        if pts[i] != pts[j] {
            let stroke = Stroke {
                a: pts[i],
                b: pts[j],
                arc,
            };
            prev_tangent = end_tangent(&stroke);
            out.push(stroke);
        }
        i = j;
    }
    out
}

/// `fit_strokes`, with every fitted arc that `fits` rejects replaced by the
/// polyline of the points it stood for. The fit only checks the points: an
/// arc through points far apart on a tight turn bows out between them and can
/// come closer to the region than the points do, while the points' own lines
/// stay as close as the points. Returns the strokes and how many arcs were
/// replaced; the caller still certifies every stroke.
fn fit_certifiable(
    pts: &[Point],
    tol: f64,
    max_radius: f64,
    tangent: Option<Point>,
    fits: impl Fn(Stroke) -> bool,
) -> (Vec<Stroke>, usize) {
    let mut out = vec![];
    let mut refitted = 0;
    let mut at = 0;
    for s in fit_strokes(pts, tol, max_radius, tangent) {
        // Strokes run between consecutive input points, in order.
        let from = at + pts[at..].iter().position(|&p| p == s.a).unwrap_or(0);
        at = from + pts[from..].iter().position(|&p| p == s.b).unwrap_or(0);
        if s.arc.is_some() && !fits(s) {
            refitted += 1;
            out.extend(
                pts[from..=at]
                    .windows(2)
                    .filter(|w| w[0] != w[1])
                    .map(|w| Stroke::line(w[0], w[1])),
            );
        } else {
            out.push(s);
        }
    }
    (out, refitted)
}
/// Whether the committed sweeps of `scene` prove that a cutter of radius `r`
/// moved along `s` at `z` meets no material thicker than the entry skin
/// (`crate::entry::skin`): the whole tube of the stroke, of the radius less
/// the skin, lies in cleared columns (`EngagementScene::clear_line`, a
/// proof of clearance; the contact-angle bound of `check_leading` is an
/// upper bound that stays well above zero in cleared space beside earlier
/// sweeps, so it cannot say a stroke is in air).
///
/// An arc is covered by chords: its tube lies in the chords' tubes of the
/// radius plus the arc's sagitta, and the chords are short enough that the
/// sagitta is at most half the skin. A stroke the proof's work limit does
/// not settle is not proven clear.
fn wall_piece_is_clear(
    scene: &EngagementScene,
    s: Stroke,
    z: f64,
    r: f64,
    tolerance: f64,
    cancel: &impl CancelSignal,
) -> Result<bool, String> {
    let skin = crate::entry::skin(tolerance);
    let (chords, sagitta) = match s.arc {
        None => (1, 0.),
        Some((centre, sweep)) => {
            let radius = (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]);
            let most = 2. * (1. - (skin / 2. / radius).min(1.)).acos();
            let chords = ((sweep.abs() / most).ceil() as usize).max(1);
            (
                chords,
                radius * (1. - (sweep.abs() / chords as f64 / 2.).cos()),
            )
        }
    };
    for i in 0..chords {
        if cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        let chord = stroke_part(s, i as f64 / chords as f64, (i + 1) as f64 / chords as f64);
        let mut work = WALL_PIECE_WORK;
        match scene.clear_line(
            chord.a,
            chord.b,
            r - skin + sagitta,
            z,
            tolerance,
            &mut work,
            cancel,
        ) {
            Ok(true) => (),
            Ok(false) => return Ok(false),
            Err(_) if !cancel.is_cancelled() => return Ok(false),
            Err(e) => return Err(e),
        }
    }
    Ok(true)
}
/// Work one chord of a wall piece may spend proving itself clear.
const WALL_PIECE_WORK: u64 = 200_000;
/// The stroke a queued move at depth was made from (`Stroke::curve`); a helix
/// has none.
fn flat_stroke(curve: &Curve) -> Option<Stroke> {
    match *curve {
        Curve::Line { start, end } => Some(Stroke::line([start[0], start[1]], [end[0], end[1]])),
        Curve::Arc {
            start,
            end,
            center,
            sweep_rad,
            ..
        } => Some(Stroke {
            a: [start[0], start[1]],
            b: [end[0], end[1]],
            arc: Some(([center[0], center[1]], sweep_rad)),
        }),
        Curve::Helix { .. } => None,
    }
}
/// The length of a stroke.
fn stroke_length(s: Stroke) -> f64 {
    match s.arc {
        Some((centre, sweep)) => (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]) * sweep.abs(),
        None => (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]),
    }
}
/// The part of a stroke from the fraction `f0` of its length to `f1`. The
/// stroke's own ends are kept exactly, and a point between is the same
/// whichever part it ends, so consecutive parts connect.
fn stroke_part(s: Stroke, f0: f64, f1: f64) -> Stroke {
    let at = |f: f64| -> Point {
        if f <= 0. {
            return s.a;
        }
        if f >= 1. {
            return s.b;
        }
        match s.arc {
            Some((centre, sweep)) => {
                let radius = (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]);
                let angle = (s.a[1] - centre[1]).atan2(s.a[0] - centre[0]) + sweep * f;
                [
                    centre[0] + radius * angle.cos(),
                    centre[1] + radius * angle.sin(),
                ]
            }
            None => [
                s.a[0] + (s.b[0] - s.a[0]) * f,
                s.a[1] + (s.b[1] - s.a[1]) * f,
            ],
        }
    };
    Stroke {
        a: at(f0),
        b: at(f1),
        arc: s
            .arc
            .map(|(centre, sweep)| (centre, sweep * (f1.min(1.) - f0.max(0.)))),
    }
}

/// Line/arc fit tolerance as a fraction of the steering grid cell.
const FIT_FRACTION: f64 = 0.25;
/// The share of a contact angle read off the grid (`rim_contact`) that a pass is
/// steered by: the reading runs over the exact angle, by measurement on the
/// benchmark's pockets, where this share holds the passes nearest the limit. An
/// estimate like the reading itself; the proof of the strokes decides.
const CONTACT_READ: f64 = 0.9;
/// The band along the walls whose material no pass is run for, beyond what the
/// steering grid keeps the passes off a wall: a share of the declared width,
/// and `SKIN_MOST` of it with that (`EngagementFrontPlan::wall_skin`).
const SKIN: f64 = 0.3;
const SKIN_MOST: f64 = 0.75;
/// Where there is such a band, a step loaded under this share of its target
/// is made only if it takes `SKIN_SHARE` of the target from beyond the band.
const SKIN_LOAD: f64 = 0.8;
const SKIN_SHARE: f64 = 0.25;
/// Steps of a pass followed before its strokes are proven: an unproven
/// stroke then costs at most this much planning again, not the whole pass.
const PROOF_CHUNK: usize = 384;
/// The contact a stroke proven to meet no material may have by the proof's own
/// rounding (degrees): at a 100 mm radius, a chip of a millionth of a mm.
const NO_CONTACT_DEG: f64 = 0.01;
/// How much narrower a pass is steered after a stroke of it was not proven.
const RETRY_SCALE: f64 = 0.95;
/// Steps of the first stretch after a stroke was not proven. Each stretch that
/// is proven doubles the next, up to `PROOF_CHUNK`: a tight spot is passed in
/// short ones, and a stroke not proven beyond it costs little planning again.
const RETRY_CHUNK: usize = 4;
struct PassMark {
    pending: usize,
    journal: usize,
    report: EngagementFrontReport,
    position: [f64; 3],
    heading: Option<Point>,
    at_wall: bool,
}

type Pending = (Curve, MoveKind, Option<f64>);

/// Whether two curves are the same to the bit (so every computation on
/// them gives the same result).
fn same_curve(a: &Curve, b: &Curve) -> bool {
    let same = |p: &Vec3, q: &Vec3| (0..3).all(|k| p[k].to_bits() == q[k].to_bits());
    match (a, b) {
        (Curve::Line { start, end }, Curve::Line { start: s, end: e }) => {
            same(start, s) && same(end, e)
        }
        (
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            },
            Curve::Arc {
                start: s,
                end: e,
                center: c,
                plane: p,
                sweep_rad: w,
            },
        )
        | (
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            },
            Curve::Helix {
                start: s,
                end: e,
                center: c,
                plane: p,
                sweep_rad: w,
            },
        ) => {
            same(start, s)
                && same(end, e)
                && same(center, c)
                && plane == p
                && sweep_rad.to_bits() == w.to_bits()
        }
        _ => false,
    }
}

#[cfg(test)]
thread_local! {
    /// How often this thread's planning took each shortcut that a test
    /// build compares with its definition: a recorded proof (0), a goal
    /// out of a link's reach (1), a link search settled in its corridor
    /// (2), the most open cell read from the bits (3). The whole-plan tests
    /// check that none of them goes untested.
    static SHORTCUTS: std::cell::Cell<[usize; 4]> = const { std::cell::Cell::new([0; 4]) };
}
#[cfg(test)]
fn shortcut_taken(which: usize) {
    SHORTCUTS.with(|taken| {
        let mut counts = taken.get();
        counts[which] += 1;
        taken.set(counts);
    });
}

/// What the exact proof returned for one stroke: the whole engagement
/// report, so the status, the bound, the reason an unresolved query stopped
/// and the work counters all survive the memo and the retry decisions
/// (#309).
type Proved = EngagementReport;

/// A stroke whose bound neither query settled: where it starts, the limit
/// query's report and the wider (180 degree) query's report, reasons and
/// work counters included. The level is refused rather than cutting the
/// stroke at the cutting feed or entering it as entry motion (#309).
struct UnresolvedStroke {
    at: [f64; 3],
    limit: EngagementReport,
    wider: EngagementReport,
}

/// How the confined retry reads the wider (half-circle) bound query of a
/// stroke the limit query left unresolved (#309).
enum Confine {
    /// The wider query proved a bound within the limit: the stroke may be
    /// cut after all, the limit query merely failed to settle.
    Proven(f64),
    /// The wider query proved a bound past the limit: the material engages
    /// the cutter beyond what a cutting stroke may take, the documented
    /// confined case (an entry move at the entry feed).
    Entry(f64),
    /// Even the wider query stopped without a bound: nothing establishes a
    /// contact angle, so nothing authorizes cutting the stroke or entering
    /// it as entry motion, whatever stopped the query. The stroke stays as
    /// it was queued and the level is refused (#309).
    Unproven,
}

fn confine(bound: &EngagementReport, limit: f64) -> Confine {
    match bound.status {
        EngagementStatus::Bounded if bound.upper_angle_deg <= limit => {
            Confine::Proven(bound.upper_angle_deg)
        }
        EngagementStatus::Bounded => Confine::Entry(bound.upper_angle_deg),
        EngagementStatus::Unresolved => Confine::Unproven,
    }
}

/// Why an unresolved query stopped, for a refusal that must not claim a
/// geometric fact the query never established (#309).
fn reason_text(reason: Option<UnresolvedReason>) -> &'static str {
    match reason {
        Some(UnresolvedReason::Work) => "the query reached its work budget",
        Some(UnresolvedReason::Resolution) => {
            "the query could not resolve its boundary certificate"
        }
        Some(UnresolvedReason::Depth) => "the query reached its recursion depth",
        None => "the query stopped without a bound",
    }
}

/// What the exact proof found for the strokes queued from `from` on, in
/// order: each stroke as it was queued, and the proof's status and bound
/// for it once it has been proven (`None`: only ever a premise).
///
/// A stroke's proof depends on the committed sweeps and on the strokes
/// queued before it since `from`, which are its premises, and on nothing
/// else. A pass with an unproven stroke is planned again from that stroke,
/// and the strokes before it are queued again as they were: while the
/// committed sweeps are the same and the queue from `from` repeats what is
/// recorded here stroke for stroke, to the bit, a stroke's proof is the
/// recorded one and is not computed again (#192). The record ends at the
/// first stroke that differs. `sweeps` holds what each stroke clears, for the
/// strokes after it: a long pass is proven a stretch at a time, each time with
/// all of the pass before it.
#[derive(Default)]
struct ProofMemo {
    from: usize,
    strokes: Vec<(Curve, MoveKind, Option<Proved>)>,
    sweeps: Vec<Option<ClearedSweep>>,
}

pub(crate) struct EngagementFrontPlan {
    guides: PocketPlan,
    op: PocketOperation,
    entry: PocketEntry,
    heights: Heights,
    /// See `RoughingOperation::rapid_descent_clearance_mm`.
    rapid_descent: Option<f64>,
    /// See `RoughingOperation::travel_clearance_mm`.
    travel_clearance: Option<f64>,
    /// The bounding box and top of each avoid area of the operation's
    /// limits (`None` when one cannot be measured), for `travel_height`.
    #[allow(clippy::type_complexity)]
    avoid_boxes: std::sync::OnceLock<Option<Vec<([f64; 4], f64)>>>,
    /// See `RoughingOperation::ramp_clearance_mm`.
    ramp_clearance: Option<f64>,
    /// See `RoughingOperation::link_feed_mm_min`.
    link_feed: Option<f64>,
    /// See `RoughingOperation::link_chip_thinning`.
    chip_thinning: bool,
    /// See `RoughingOperation::path_acceleration_mm_s2`.
    path_acceleration: Option<f64>,
    r: f64,
    width: f64,
    climb: bool,
    z: f64,
    spec: StockSpec,
    layer: Option<Layer>,
    memory: Option<FrontMemory>,
    /// The stock generation of the memory this layer was built from, when
    /// it carried one: a layer that commits no motion hands that memory on
    /// unchanged (see `take_memory`).
    carried_generation: Option<u64>,
    pending: VecDeque<Pending>,
    /// How the run splits a straight-up retract out of the cut (#441).
    lift_split: Option<crate::lift::Lifts>,
    position: Vec3,
    /// The direction the cutter arrived at `position` in, on a flat feed move
    /// (`None`: it came down there, or has not moved yet).
    heading: Option<Point>,
    next_id: u64,
    generation: Option<u64>,
    finished: bool,
    report: EngagementFrontReport,
    /// Whether what `follow` plans goes on a pass that has cleared material.
    goes_on: bool,
    scratch: Vec<Point>,
    scratch_load: Vec<LoadCell>,
    /// Committed cleared sweeps, for the exact engagement proof of each pass.
    proof: Option<(EngagementScene, ClearanceCursor)>,
    /// Passes may start on a remnant too thin for a full step (see
    /// `follow`): set only to clear material a helix would otherwise bore
    /// onto, until the next pass is planned.
    remnant: bool,
    /// Finish each wall with one pass along it (`with_wall_pass`), and
    /// whether this level's have been planned.
    wall_pass: bool,
    /// An explicitly declared cap applies even to confined retries.
    max_corner_engagement_deg: Option<f64>,
    corner_cap_refused: bool,
    /// Cut along the walls only where material stands beside them
    /// (`with_wall_runs`).
    wall_runs: bool,
    walls_done: bool,
    /// Reachable material area of this level (left, at its start) as of the
    /// last candidate refresh: planning progress (#198), read by nothing
    /// that plans.
    area_mm2: Option<(f64, f64)>,
    /// The paths of this level's ramp entries: slots cut to depth.
    ramp_slots: Vec<(Point, Point)>,
    /// Proofs of the strokes queued for the pass being planned.
    proof_memo: ProofMemo,
    /// A stroke the confined retry left unresolved: the wider query stopped
    /// on `Work` or `Depth`, so nothing authorizes entry motion and the
    /// level refuses (#309). `prove` sets this and leaves the stroke as it
    /// was queued; the confined callers read it and refuse, naming both
    /// queries' reasons and the proof's counters.
    unresolved: Option<UnresolvedStroke>,
    /// Where links from the current position can reach (`routed_link`),
    /// and the start and material state of the last link search that did
    /// not reach its goal.
    link_reach: std::cell::RefCell<Option<LinkReach>>,
    link_failed: std::cell::Cell<Option<(u64, usize, u64)>>,
    /// Refuse the level when it starts with an area no entry reaches
    /// (`with_unentered_refused`), instead of listing it in the report.
    refuse_unentered: bool,
    entry_areas_checked: bool,
    /// The box the steering grid of a large blank is cut to (`steer_within`);
    /// None: this level's own region.
    steered: Option<[f64; 4]>,
    /// Where the level leaves the cutter (`leave_for_next`).
    leave: Leave,
    /// The cutter's true position while the level is entered from the one
    /// below without a lift, until the first move is handed out: `position`
    /// is already at this level, straight above it.
    rise_from: Option<Vec3>,
    /// The level was entered so, and has not looked yet whether the cutter
    /// must first step off a wall (`step_off_wall`).
    at_wall: bool,
}

/// Where a level leaves the cutter for the next one (#26).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Leave {
    /// At the clearance height.
    #[default]
    Clearance,
    /// At the retract height, for another area of the same operation.
    Retract,
    /// In the cut, for a level over it: that level raises the cutter, and
    /// links from there or lifts from there, as from any of its own passes.
    /// The rise is the first part of the lift it replaces.
    Stay,
}

/// The entry and link options of an engagement_front clearing, as `Roughing`
/// and `AdaptivePocket` both declare them (see the fields of
/// `RoughingOperation`). None of them changes a cutting pass: they set
/// where a descent may be rapid (and so where it comes down), where a helix
/// starts, and the feed of stay-down links. The exception is the path
/// acceleration, which bounds how tightly passes and links turn.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct FrontMotionOptions {
    pub rapid_descent_clearance_mm: Option<f64>,
    pub travel_clearance_mm: Option<f64>,
    pub ramp_clearance_mm: Option<f64>,
    pub link_feed_mm_min: Option<f64>,
    pub link_chip_thinning: bool,
    pub path_acceleration_mm_s2: Option<f64>,
}
impl FrontMotionOptions {
    /// The descent clearance an operation that states none uses: the distance
    /// between its feed height and the highest stock it meets, which is how
    /// near its caller lets a rapid come to stock. Heights that do not
    /// resolve are left to the refusal the levels give them.
    pub(crate) fn resolve_descent(
        &mut self,
        clearance: f64,
        retract: Option<f64>,
        feed: Option<f64>,
        material_top: f64,
        guard: f64,
    ) {
        if self.rapid_descent_clearance_mm.is_none()
            && let Ok(h) = Heights::resolve(clearance, retract, feed, material_top, guard)
        {
            self.rapid_descent_clearance_mm = Some(h.feed - material_top);
        }
    }
    /// `what` names the operation in messages ("roughing"). `other` is set
    /// when the operation's strategy is not engagement_front: every option
    /// is then refused by name, and `other` says what to do about it.
    pub(crate) fn validate(&self, what: &str, other: Option<&str>) -> Result<(), String> {
        for (name, value) in [
            (
                "rapid_descent_clearance_mm",
                self.rapid_descent_clearance_mm,
            ),
            ("travel_clearance_mm", self.travel_clearance_mm),
            ("ramp_clearance_mm", self.ramp_clearance_mm),
            ("link_feed_mm_min", self.link_feed_mm_min),
            ("path_acceleration_mm_s2", self.path_acceleration_mm_s2),
        ] {
            let Some(d) = value else { continue };
            if let Some(other) = other {
                return Err(format!(
                    "{name} applies to engagement_front clearing only{other}"
                ));
            }
            let max = match name {
                "link_feed_mm_min" => 1e6,
                "path_acceleration_mm_s2" => 1e9,
                _ => 1e3,
            };
            // 0: no descent is rapid below the feed height.
            if name == "rapid_descent_clearance_mm" && d == 0. {
                continue;
            }
            if !d.is_finite() || d <= 0. || d > max {
                if name == "path_acceleration_mm_s2" {
                    return Err(format!(
                        "{what} {name} {d} must be positive and finite (the machine's own along the path: GRBL $120 to $122, LinuxCNC MAX_ACCELERATION; the tightest turn a feed can hold is worked out from it)"
                    ));
                }
                return Err(format!("{what} {name} {d} must be positive and finite"));
            }
        }
        if let (true, Some(other)) = (self.link_chip_thinning, other) {
            return Err(format!(
                "link_chip_thinning applies to engagement_front clearing only{other}"
            ));
        }
        if self.link_chip_thinning && self.link_feed_mm_min.is_none() {
            return Err("link_chip_thinning needs link_feed_mm_min: the thinned link feed is capped at the declared link feed".into());
        }
        Ok(())
    }
}

impl EngagementFrontPlan {
    /// Validated options (`FrontMotionOptions::validate`).
    pub(crate) fn with_motion_options(self, options: FrontMotionOptions) -> Self {
        self.with_rapid_descent(options.rapid_descent_clearance_mm)
            .with_travel_clearance(options.travel_clearance_mm)
            .with_ramp_clearance(options.ramp_clearance_mm)
            .with_link_feed(options.link_feed_mm_min, options.link_chip_thinning)
            .with_path_acceleration(options.path_acceleration_mm_s2)
    }
    #[cfg(test)]
    pub(crate) fn prepare(
        op: PocketOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        width: f64,
        climb: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_layer(op, tool, spec, initial, width, climb, 0., cancel)
    }
    /// `depth_reserve_mm`: the part of the layer's depth that is the caller's
    /// numerical reserve over the layer before, not depth of cut (#611,
    /// `PocketPlan::prepare_layer`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn prepare_layer(
        op: PocketOperation,
        tool: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        width: f64,
        climb: bool,
        depth_reserve_mm: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let entry = op
            .entry
            .clone()
            .ok_or("engagement_front needs an entry policy")?;
        if entry.policy() == EntryPolicy::Helix {
            return Err("engagement_front enters from air or cleared stock and helixes only into enclosed material; use StockEdgeEntry (stock_edge_or_helix or stock_edge), not HelicalEntry".into());
        }
        let r = tool.prepare()?.cutter().definition().diameter_mm / 2.;
        if !width.is_finite() || width <= 0. || width > r {
            return Err(
                "engagement_front radial engagement must be positive and at most the cutter radius"
                    .into(),
            );
        }
        let guard = 16. * op.tolerance_mm;
        let heights = Heights::resolve(
            op.clearance_z_mm,
            op.retract_z_mm,
            op.feed_z_mm,
            spec.max_mm[2].max(op.top_z_mm),
            guard,
        )?;
        let guides = PocketPlan::prepare_region_guides(
            op.clone(),
            tool,
            spec,
            initial,
            1,
            depth_reserve_mm,
            cancel,
        )?;
        // Region guides, not a full pocket plan: engagement_front cuts none
        // of the pocket's raster passes, and it admits entries itself, per
        // layer (#310). An area no entry reaches is listed in the report
        // (`unentered_areas`) and left, as roughing's partial coverage asks;
        // the pocket's source-admission of its own guide routes would refuse
        // the whole operation for an area it never plans to cut.
        let z = guides.report().target_z_mm;
        let ramped = entry.ramp().is_some();
        let mut report = EngagementFrontReport {
            strategy: "engagement_front",
            target_z_mm: z,
            target_radial_engagement_mm: width,
            engagement_limit_deg: (1. - width / r).acos().to_degrees(),
            geometric_residual_status: ResidualStatus::Pending,
            diagnostics: if ramped {
                vec![
                    "Engagement is steered on a fine grid seeded from committed whole-cell stock bounds, then every cutting and stay-down link stroke is proven exactly against the committed cleared sweeps: its contact angle, less the cutter's own trail, is at most engagement_limit_deg = acos(1 - w/r). A pass with an unproven stroke is planned again narrower; ramp entries cut a full slot at the entry feed and are not bounded by w".into(),
                    "Every cutting, link and ramp stroke is certified exactly against the layer region; air entries are proven by committed sweeps; enclosed material is entered by a ramp along a straight path, from the material top the committed stock proves".into(),
                ]
            } else {
                vec![
                    "Engagement is steered on a fine grid seeded from committed whole-cell stock bounds, then every cutting and stay-down link stroke is proven exactly against the committed cleared sweeps: its contact angle, less the cutter's own trail, is at most engagement_limit_deg = acos(1 - w/r). A pass with an unproven stroke is planned again narrower; helical entries cut a full slot and are not bounded by w".into(),
                    "Every cutting and link stroke is certified exactly against the layer region; air entries are proven by committed sweeps; enclosed material is entered by helix".into(),
                ]
            },
            ..Default::default()
        };
        if guides.guide_strokes().is_empty() {
            // As `PocketPlan` says it: the cutter fits nowhere in this
            // level's region, and all its stock is the level's residual.
            report
                .diagnostics
                .push("no cutter-center region remains: this level emits no cutting motion".into());
        }
        Ok(Self {
            guides,
            op,
            entry,
            heights,
            rapid_descent: None,
            travel_clearance: None,
            avoid_boxes: std::sync::OnceLock::new(),
            ramp_clearance: None,
            link_feed: None,
            chip_thinning: false,
            path_acceleration: None,
            r,
            width,
            climb,
            z,
            spec: spec.clone(),
            layer: None,
            memory: None,
            carried_generation: None,
            pending: VecDeque::new(),
            lift_split: None,
            position: initial,
            heading: None,
            next_id: 1,
            generation: None,
            finished: false,
            report,
            goes_on: false,
            scratch: vec![],
            scratch_load: vec![],
            proof: None,
            remnant: false,
            wall_pass: false,
            max_corner_engagement_deg: None,
            corner_cap_refused: false,
            wall_runs: false,
            walls_done: false,
            area_mm2: None,
            ramp_slots: vec![],
            proof_memo: ProofMemo::default(),
            unresolved: None,
            link_reach: std::cell::RefCell::new(None),
            link_failed: std::cell::Cell::new(None),
            refuse_unentered: false,
            entry_areas_checked: false,
            steered: None,
            leave: Leave::default(),
            rise_from: None,
            at_wall: false,
        })
    }
    /// See `RoughingOperation::ramp_clearance_mm` (validated there).
    pub(crate) fn with_ramp_clearance(mut self, clearance: Option<f64>) -> Self {
        self.ramp_clearance = clearance;
        self
    }
    /// See `RoughingOperation::link_feed_mm_min` (validated there).
    pub(crate) fn with_link_feed(mut self, feed: Option<f64>, chip_thinning: bool) -> Self {
        self.link_feed = feed;
        self.chip_thinning = chip_thinning;
        self
    }
    /// See `RoughingOperation::path_acceleration_mm_s2` (validated there).
    pub(crate) fn with_path_acceleration(mut self, acceleration: Option<f64>) -> Self {
        self.path_acceleration = acceleration;
        self
    }
    /// After the level is cleared, cut once along every wall of the region:
    /// the cutter centre on the boundary's offset by the cutter radius and
    /// the radial allowance. The front leaves a thin, uneven skin on the
    /// walls (it stops where the material ahead is thin, and its steering
    /// grid keeps centres about two cells off the exact offset), and a
    /// pocket's walls are finished surfaces. Every boundary of a pocket is
    /// a wall; a roughing layer has `with_wall_runs` instead.
    pub(crate) fn with_wall_pass(mut self, on: bool) -> Self {
        self.wall_pass = on;
        self
    }
    pub(crate) fn with_corner_engagement_limit(mut self, limit: Option<f64>) -> Self {
        self.max_corner_engagement_deg = limit;
        self
    }
    pub(crate) fn corner_cap_refused(&self) -> bool {
        self.corner_cap_refused
    }
    /// After the level is cleared, cut along its walls wherever material
    /// still stands beside them, and nowhere else (`plan_wall_runs`).
    ///
    /// A roughing layer's region is the stock's surroundings less the
    /// part's shadow: most of its boundary is air, and a wall is often an
    /// open run that ends where the stock does. The front ends its passes
    /// at the wall a stepover apart, so between two pass ends a cusp
    /// stands on the wall, well beyond the radial allowance asked for
    /// (0.16 to 0.30 mm along a straight wall where 0.1 mm was asked, with
    /// a 6 mm cutter at 0.6 mm engagement; a step-up found one and nibbled
    /// its top). One pass along the wall leaves the allowance and no more,
    /// which is what the operation after roughing is told to expect.
    pub(crate) fn with_wall_runs(mut self, on: bool) -> Self {
        self.wall_runs = on;
        self
    }
    /// See `RoughingOperation::rapid_descent_clearance_mm` (validated there).
    pub(crate) fn with_rapid_descent(mut self, clearance: Option<f64>) -> Self {
        self.rapid_descent = clearance.filter(|d| *d > 0.);
        self
    }
    /// The bounds of the level's region, and the box a steering grid cut to
    /// the operation's region is cut to instead: the levels and areas of one
    /// operation hand each other what they know of the stock
    /// (`FrontMemory`), which takes one grid for all of them. The box holds
    /// this level's region.
    pub(crate) fn region_bounds(&self) -> Option<[f64; 4]> {
        self.guides.source_region().bounds()
    }
    pub(crate) fn steer_within(&mut self, bounds: Option<[f64; 4]>) {
        self.steered = bounds;
    }
    /// Where to leave the cutter when the level is done.
    pub(crate) fn leave_for_next(&mut self, leave: Leave) {
        self.leave = leave;
    }
    /// See `RoughingOperation::travel_clearance_mm` (validated there).
    pub(crate) fn with_travel_clearance(mut self, clearance: Option<f64>) -> Self {
        self.travel_clearance = clearance;
        self
    }
    pub(crate) fn construction_error_mm(&self) -> f64 {
        self.guides.construction_error_mm()
    }
    /// This level's reachable material area (left, at its start) as of the
    /// last candidate refresh; `None` before the first.
    pub(crate) fn area_mm2(&self) -> Option<(f64, f64)> {
        self.area_mm2
    }
    pub(crate) fn activate_layer(
        &mut self,
        initial: Vec3,
        first_id: u64,
        stock: &StockSpec,
    ) -> Result<(), String> {
        if self.report.motions != 0 || self.generation.is_some() {
            return Err("cannot activate a used engagement_front layer".into());
        }
        // (The guide plan makes no motion: it is told a height it takes.)
        let above = initial[2].max(self.op.clearance_z_mm);
        self.guides
            .activate_layer([initial[0], initial[1], above], first_id, stock)?;
        self.position = initial;
        // Left in the cut by the level below (`Leave::Stay`). A level the
        // cutter fits nowhere in makes no motion and passes it on.
        if initial[2] < self.heights.feed && self.cutter_fits() {
            if initial[2] > self.z {
                return Err(format!(
                    "engagement_front level Z{} cannot be entered from Z{} without a lift: this is a planner defect, please report it",
                    self.z, initial[2]
                ));
            }
            self.position[2] = self.z;
            self.rise_from = (initial[2] < self.z).then_some(initial);
            self.at_wall = true;
        }
        self.heading = None;
        self.next_id = first_id;
        self.spec = stock.clone();
        Ok(())
    }
    pub(crate) fn give_memory(&mut self, memory: FrontMemory) {
        self.memory = Some(memory);
    }
    /// The cleared-height memory to hand to the next layer. A layer that
    /// committed motions hands its own, valid for the stock generation after
    /// its last motion. A layer that committed none changed no stock, so the
    /// memory it was given (used or not) is handed on with its original
    /// generation; the next layer still accepts it only if the stock is at
    /// that generation. Dropping it here made the layer after every empty
    /// step-up steer from whole-cell stock bounds, which see material along
    /// walls that earlier layers had cut, and run passes in air.
    pub(crate) fn take_memory(&mut self) -> Option<FrontMemory> {
        if self.generation.is_none() {
            if let Some(memory) = self.memory.take() {
                return Some(memory);
            }
            let layer = self.layer.take()?;
            return Some(FrontMemory {
                grid: layer.g,
                cleared: layer.cleared,
                generation: self.carried_generation?,
            });
        }
        let layer = self.layer.take()?;
        Some(FrontMemory {
            grid: layer.g,
            cleared: layer.cleared,
            generation: self.generation?,
        })
    }
    pub(crate) fn report(&self) -> &EngagementFrontReport {
        &self.report
    }
    pub(crate) fn prefix_events(&self) -> Vec<Event> {
        self.guides.prefix_events()
    }
    pub(crate) fn suffix_events(&self) -> Vec<Event> {
        self.guides.suffix_events()
    }
    pub(crate) fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("engagement_front report cancelled".into());
        }
        if !self.finished || !self.pending.is_empty() {
            return Err("drain engagement_front motions before report".into());
        }
        self.report.entry_proofs_unresolved = self.guides.entry_proofs_unresolved();
        if self.report.geometric_residual_status == ResidualStatus::Pending {
            match &self.layer {
                Some(layer) => {
                    // Every cell of the region that still holds stock above
                    // the level, from the region and the stock themselves,
                    // not from where the planner could stand (#250); split
                    // by why it is left. A tool centre fits where the room
                    // to the walls is the cutter radius and the allowance;
                    // the cutter reaches its radius from there.
                    let g = layer.g;
                    let mut to_fit = None;
                    let mut left = [0usize; 3];
                    for k in 0..layer.stock_above.len() {
                        if k.is_multiple_of(8192) && cancel.is_cancelled() {
                            return Err("engagement_front report cancelled".into());
                        }
                        if !layer.material(k) {
                            continue;
                        }
                        if layer.reachable[k] {
                            left[0] += 1;
                        } else if layer.inside[k] {
                            // Reachable material needs no wall-distance classification.
                            // Build this field only if some residual needs it.
                            let distances = match &to_fit {
                                Some(distances) => distances,
                                None => to_fit.insert(layer.distances_to_fitting_centres(
                                    self.r + self.op.radial_allowance_mm,
                                    cancel,
                                )?),
                            };
                            left[if distances[k] <= self.r { 1 } else { 2 }] += 1;
                        }
                    }
                    let area = |cells: usize| cells as f64 * g.c * g.c;
                    self.report.residual_reachable_area_mm2 = Some(area(left[0]));
                    self.report.residual_unresolved_area_mm2 = Some(area(left[1]));
                    self.report.residual_unreachable_area_mm2 = Some(area(left[2]));
                    self.report.geometric_residual_area_mm2 =
                        Some(area(left[0] + left[1] + left[2]));
                    self.report.geometric_residual_status = ResidualStatus::Estimated;
                }
                None => self.report.geometric_residual_status = ResidualStatus::Unknown,
            }
        }
        Ok(())
    }

    fn grid_for(&mut self, stock: &Stock) -> Result<Grid, String> {
        let step = stock.cell_widths_mm();
        // Steering resolution: fine enough to resolve the target width.
        let want = (self.r / 20.).min(self.width / 5.);
        let c = step[0] / (step[0] / want).ceil();
        let margin = 3. * self.r + self.op.radial_allowance_mm + 24. * c;
        let mut x0 = self.spec.min_mm[0] - (margin / c).ceil() * c;
        let mut y0 = self.spec.min_mm[1] - (margin / c).ceil() * c;
        let mut nx = ((self.spec.max_mm[0] + margin - x0) / c).ceil() as usize;
        let mut ny = ((self.spec.max_mm[1] + margin - y0) / c).ceil() as usize;
        let cells = |nx: usize, ny: usize| nx as u128 * ny as u128;
        // Keep every existing fitting grid unchanged. On a large blank, only
        // the operation region can contain reachable material. Its exact
        // prepared bounds include arcs; the same exterior margin keeps the
        // grid border outside all region, cutter and steering queries (#193).
        if cells(nx, ny) > DENSE_CELLS as u128
            && let Some(bounds) = self.steered.or_else(|| self.region_bounds())
        {
            let lo = [
                (((bounds[0] - margin - x0) / c).floor() - 1.).max(0.) as usize,
                (((bounds[1] - margin - y0) / c).floor() - 1.).max(0.) as usize,
            ];
            let hi = [
                (((bounds[2] + margin - x0) / c).ceil() + 1.).min(nx as f64) as usize,
                (((bounds[3] + margin - y0) / c).ceil() + 1.).min(ny as f64) as usize,
            ];
            // Integer offsets retain the stock-aligned fine lattice.
            let cropped = [hi[0].saturating_sub(lo[0]), hi[1].saturating_sub(lo[1])];
            if cropped[0] > 0 && cropped[1] > 0 && cells(cropped[0], cropped[1]) < cells(nx, ny) {
                self.report.diagnostics.push(format!(
                        "steering grid bounded to the operation region: {nx} x {ny} -> {} x {} cells at unchanged {c} mm resolution",
                        cropped[0], cropped[1]
                    ));
                x0 += lo[0] as f64 * c;
                y0 += lo[1] as f64 * c;
                [nx, ny] = cropped;
            }
        }
        let count = nx.checked_mul(ny).filter(|&n| n <= isize::MAX as usize / std::mem::size_of::<(usize, f64)>()).ok_or(
            "engagement_front steering grid exceeds addressable memory; split the operation region",
        )?;
        // The large-grid estimate includes cleared heights at full detail,
        // component flood scratch, masks, journal and distance fields.
        let bytes_per_cell = if count > DENSE_CELLS { 96 } else { 32 };
        crate::resources::check_memory(
            count as u128 * bytes_per_cell,
            "engagement_front steering grid",
        )?;
        Ok(Grid { x0, y0, c, nx, ny })
    }

    /// Clearance a cutter centre needs on the grid: the exact certification
    /// requirement plus grid, chord and fit error.
    fn grid_clearance(&self, c: f64) -> f64 {
        let region = self.guides.source_region();
        let uncertainty = region.definition().boundary_error_mm + self.op.tolerance_mm;
        self.r
            + self.op.radial_allowance_mm
            + uncertainty
            + 4. * self.op.tolerance_mm
            + 1.5 * c
            + c / 8.
            + FIT_FRACTION * c
    }

    /// How far the band along the walls that is left to the wall pass reaches
    /// beyond what the steering grid keeps the passes off a wall (mm).
    /// `None`: this level has no wall pass round its whole boundary, or no
    /// room for a band of a grid cell.
    ///
    /// The passes come as close to a wall as ever, and what they meet there
    /// they cut. But where one runs out against a wall the front thins to a
    /// sliver, and between its arc and the wall a cusp stands: no pass runs on
    /// along the wall for the one or starts for the other. The wall pass goes
    /// by there anyway. It meets nothing thicker for it than `SKIN_MOST` of the
    /// declared width, so on a straight wall its contact stays within the
    /// limit, and nothing at all along the rest of the wall.
    fn wall_skin(&self, c: f64) -> Option<f64> {
        if !self.wall_pass || self.wall_loops().is_empty() {
            return None;
        }
        let kept_off = self.grid_clearance(c) - self.r - self.op.radial_allowance_mm;
        let skin = (SKIN * self.width).min(SKIN_MOST * self.width - kept_off);
        (skin >= c).then_some(skin)
    }

    fn build_layer(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<(), String> {
        let g = self.grid_for(stock)?;
        let n = g.nx * g.ny;
        // Region interior at cell centres (even-odd over flattened edges).
        let mut edges = vec![];
        for comp in &self.guides.source_region().definition().components {
            flatten(&comp.outer, g.c / 8., &mut edges);
            for h in &comp.holes {
                flatten(h, g.c / 8., &mut edges);
            }
        }
        let mut inside = vec![false; n];
        let mut xs = vec![];
        for j in 0..g.ny {
            if j.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let y = g.y0 + (j as f64 + 0.5) * g.c;
            xs.clear();
            for &(a, b) in &edges {
                if (a[1] > y) != (b[1] > y) {
                    xs.push(a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]));
                }
            }
            xs.sort_by(f64::total_cmp);
            for pair in xs.as_chunks::<2>().0 {
                let i0 = ((pair[0] - g.x0) / g.c - 0.5).ceil().max(0.) as usize;
                let i1 = ((pair[1] - g.x0) / g.c - 0.5).floor().min(g.nx as f64 - 1.);
                if i1 < 0. {
                    continue;
                }
                for i in i0..=i1 as usize {
                    inside[g.idx(i, j)] = true;
                }
            }
        }
        // A boundary feature narrower than a cell (a hairline island, a
        // needle of the target's shadow) can fall between cell centres and
        // be missed by the centre test above, letting the grid allow centres
        // the exact certification then rejects. An edge-touched cell whose
        // centre is inside but which has no outside-centre neighbour holds
        // such an unseen feature: it counts as outside, so every boundary
        // point lies in an outside cell or next to an outside centre (as
        // along an ordinary boundary, which the clearance margin covers).
        let centre_inside = inside.clone();
        let seen = |i: usize, j: usize| {
            (i.saturating_sub(1)..=(i + 1).min(g.nx - 1)).any(|a| {
                (j.saturating_sub(1)..=(j + 1).min(g.ny - 1)).any(|b| !centre_inside[g.idx(a, b)])
            })
        };
        for &(a, b) in &edges {
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            let pieces = ((2. * len / g.c).ceil() as usize).clamp(1, 1 << 24);
            for t in 0..pieces {
                let f0 = t as f64 / pieces as f64;
                let f1 = (t + 1) as f64 / pieces as f64;
                let p = [a[0] + (b[0] - a[0]) * f0, a[1] + (b[1] - a[1]) * f0];
                let q = [a[0] + (b[0] - a[0]) * f1, a[1] + (b[1] - a[1]) * f1];
                let cell = |v: f64, o: f64, n: usize| {
                    ((v - o) / g.c).floor().clamp(0., n as f64 - 1.) as usize
                };
                for j in cell(p[1].min(q[1]), g.y0, g.ny)..=cell(p[1].max(q[1]), g.y0, g.ny) {
                    for i in cell(p[0].min(q[0]), g.x0, g.nx)..=cell(p[0].max(q[0]), g.x0, g.nx) {
                        if centre_inside[g.idx(i, j)] && !seen(i, j) {
                            inside[g.idx(i, j)] = false;
                        }
                    }
                }
            }
        }
        // The grid border counts as outside.
        for i in 0..g.nx {
            inside[g.idx(i, 0)] = false;
            inside[g.idx(i, g.ny - 1)] = false;
        }
        for j in 0..g.ny {
            inside[g.idx(0, j)] = false;
            inside[g.idx(g.nx - 1, j)] = false;
        }
        let outside: Vec<bool> = inside.iter().map(|b| !b).collect();
        let need = self.grid_clearance(g.c);
        // Allowed centres: at least `need` from the outside, the distance
        // taken as the layer keeps it (`Layer::room`, single precision).
        // Reachable cells: within the cutter's reach of an allowed centre.
        // Both are asked of the cells grown by a disk (`Near`) instead of
        // two distance transforms of the grid; the distances themselves
        // are worked out only if an entry needs them.
        let stride = g.nx.div_ceil(64);
        let pack = |cells: &[bool]| {
            let mut bits = vec![0u64; stride * g.ny];
            for (k, _) in cells.iter().enumerate().filter(|(_, set)| **set) {
                bits[(k / g.nx) * stride + (k % g.nx) / 64] |= 1 << (k % g.nx % 64);
            }
            bits
        };
        let whole = ([0, g.nx - 1], [0, g.ny - 1]);
        let grown = |cells: &[bool],
                     cells2: Option<usize>,
                     cancel: &dyn CancelSignal|
         -> Result<Vec<bool>, String> {
            match cells2 {
                Some(d2) => {
                    let near = Near::new(&pack(cells), stride, whole.0, whole.1, d2, cancel)?;
                    Ok((0..n).map(|k| near.at(k % g.nx, k / g.nx)).collect())
                }
                None => Ok(vec![false; n]),
            }
        };
        let too_near = cells2_where(g.c, need, |d| ((d as f32) as f64) < need);
        let allowed: Vec<bool> = grown(&outside, too_near, cancel)?
            .iter()
            .map(|b| !b)
            .collect();
        let reach_limit = self.r - 0.5 * g.c;
        let reachable = grown(&allowed, cells2_within(g.c, reach_limit, true), cancel)?;
        #[cfg(test)]
        {
            let room: Vec<f32> = edt(&g, &outside, &NeverCancelled)
                .expect("uncancelled")
                .into_iter()
                .map(|d| d as f32)
                .collect();
            let by_distance: Vec<bool> = room.iter().map(|&d| d as f64 >= need).collect();
            assert!(allowed == by_distance, "allowed centres");
            let by_distance: Vec<bool> = edt(&g, &allowed, &NeverCancelled)
                .expect("uncancelled")
                .iter()
                .map(|&d| d <= reach_limit)
                .collect();
            assert!(reachable == by_distance, "reachable cells");
        }
        let skin = match self.wall_skin(g.c) {
            Some(thick) if n <= DENSE_CELLS => {
                match cells2_within(g.c, need - self.r + 0.5 * g.c + thick, true) {
                    Some(d2) => {
                        Near::new(&pack(&outside), stride, whole.0, whole.1, d2, cancel)?.grown
                    }
                    None => vec![],
                }
            }
            _ => vec![],
        };
        // Stock: whole-cell upper bounds, so no material is ever missed.
        let [snx, sny] = stock.dimensions();
        let step = stock.cell_widths_mm();
        let cells = stock.cells();
        let smin = stock.spec().min_mm;
        let tiled = n > DENSE_CELLS;
        let material_guard = 16. * self.op.tolerance_mm;
        let stock_above = (0..n)
            .map(|k| {
                let p = g.center(k);
                let i = ((p[0] - smin[0]) / step[0]).floor();
                let j = ((p[1] - smin[1]) / step[1]).floor();
                if i < 0. || j < 0. || i >= snx as f64 || j >= sny as f64 {
                    false
                } else {
                    cells[j as usize * snx + i as usize].upper_mm > self.z + material_guard
                }
            })
            .collect();
        let cleared = match self.memory.take() {
            Some(m) if m.grid == g && Some(m.generation) == Some(stock.generation()) => {
                self.report.stock_top_carried = true;
                self.carried_generation = Some(m.generation);
                m.cleared
            }
            Some(_) => {
                self.report.diagnostics.push("previous layer's steering memory did not match the committed stock; steering from whole-cell stock bounds only".into());
                HeightsGrid::filled(n, f64::INFINITY, tiled)
            }
            None => HeightsGrid::filled(n, f64::INFINITY, tiled),
        };
        if tiled {
            self.report.diagnostics.push(format!(
                "tiled engagement front on {} x {} cells at {} mm resolution",
                g.nx, g.ny, g.c
            ));
        }
        self.report.engagement_grid_mm = g.c;
        self.layer = Some(Layer {
            g,
            stock_above,
            cleared,
            inside,
            allowed,
            reachable,
            room: std::cell::OnceCell::new(),
            outside,
            dead: vec![false; n],
            candidates: vec![],
            thin: vec![],
            skin,
            z: self.z,
            material_guard,
            journal: vec![],
            bits: MaterialBits::default(),
            open: Default::default(),
            tile_entries: Default::default(),
        });
        self.layer.as_mut().unwrap().sync_bits();
        // What was known of another layer's links is void.
        *self.link_reach.borrow_mut() = None;
        Ok(())
    }

    /// Recompute air/cleared start candidates: allowed centres whose cutter
    /// disk is clear of material while reachable material that is not left to
    /// the wall pass is within a few grid cells. Returns the area of that
    /// material left.
    ///
    /// The two distances are asked of the material bits grown by a disk
    /// (`Near`) rather than of two distance transforms of the whole grid;
    /// `refresh_scan` is the definition by distance transforms. The scan
    /// over the grown grid observes cancellation every 256 rows (#312).
    fn refresh(&mut self, cancel: &impl CancelSignal) -> Result<f64, String> {
        let r = self.r;
        let layer = self.layer.as_mut().unwrap();
        let g = layer.g;
        let stride = layer.bits.stride;
        let to_clear: std::borrow::Cow<'_, [u64]> = if layer.skin.is_empty() {
            layer.bits.reach.as_slice().into()
        } else {
            let words = layer.bits.reach.iter().zip(&layer.skin);
            words.map(|(reach, skin)| reach & !skin).collect()
        };
        let cells: usize = to_clear.iter().map(|w| w.count_ones() as usize).sum();
        let left = cells as f64 * g.c * g.c;
        let candidates = if g.nx * g.ny > DENSE_CELLS {
            front_tiles::candidates(layer, r, cancel)?
        } else {
            let whole = ([0, g.nx - 1], [0, g.ny - 1]);
            // Material within r + c blocks a start; reachable material within
            // r + 3 c makes one. Both are whole-grid dilations and observe
            // cancellation (#312).
            let near =
                |bits: &[u64], t: f64, cancel: &dyn CancelSignal| -> Result<Option<Near>, String> {
                    cells2_within(g.c, t, true)
                        .map(|d2| Near::new(bits, stride, whole.0, whole.1, d2, cancel))
                        .transpose()
                };
            let blocked = near(&layer.bits.any, r + g.c, cancel)?;
            let beside = near(&to_clear, r + 3. * g.c, cancel)?;
            let mut candidates = vec![];
            if let Some(beside) = &beside {
                for j in 0..g.ny {
                    if j.is_multiple_of(256) && cancel.is_cancelled() {
                        return Err("engagement_front planning cancelled".into());
                    }
                    for w in 0..stride {
                        let mut word = beside.grown[j * stride + w];
                        if let Some(blocked) = &blocked {
                            word &= !blocked.grown[j * stride + w];
                        }
                        while word != 0 {
                            let i = w * 64 + word.trailing_zeros() as usize;
                            word &= word - 1;
                            if i < g.nx {
                                let k = g.idx(i, j);
                                if layer.allowed[k] && !layer.dead[k] {
                                    candidates.push(k);
                                }
                            }
                        }
                    }
                }
            }
            candidates
        };
        #[cfg(test)]
        {
            let (area, scan) = Self::refresh_scan(layer, r);
            assert_eq!((left.to_bits(), &candidates), (area.to_bits(), &scan));
        }
        layer.candidates = candidates;
        self.report.grid_refreshes += 1;
        Ok(left)
    }

    /// `refresh` by two distance transforms of the whole grid: the area
    /// left and the candidates.
    #[cfg(test)]
    fn refresh_scan(layer: &Layer, r: f64) -> (f64, Vec<usize>) {
        let g = layer.g;
        let n = g.nx * g.ny;
        let mat: Vec<bool> = (0..n).map(|k| layer.material(k)).collect();
        let reach: Vec<bool> = (0..n)
            .map(|k| mat[k] && layer.reachable[k] && !layer.in_skin(k))
            .collect();
        let left = reach.iter().filter(|&&b| b).count() as f64 * g.c * g.c;
        let dmat = edt(&g, &mat, &NeverCancelled).expect("uncancelled");
        let dk = edt(&g, &reach, &NeverCancelled).expect("uncancelled");
        let candidates = (0..n)
            .filter(|&k| {
                layer.allowed[k] && !layer.dead[k] && dmat[k] > r + g.c && dk[k] <= r + 3. * g.c
            })
            .collect();
        (left, candidates)
    }

    /// Validate candidate `k` locally against the current grid: returns the
    /// unit direction towards the nearest reachable material, if some of what
    /// is there is not left to the wall pass.
    ///
    /// Read from the layer's material bits (#202); `candidate_direction_scan`
    /// is the plain scan of the disk it replaces and must agree with it to
    /// the bit, since the answer decides where a pass starts.
    fn candidate_direction(&self, k: usize) -> Option<Point> {
        let layer = self.layer.as_ref().unwrap();
        let found = (|| {
            if !layer.allowed[k] || layer.dead[k] {
                return None;
            }
            let p = layer.g.center(k);
            let c = layer.g.c;
            let rad = self.r + 3. * c;
            if layer.any_set_within(&layer.bits.any, p, rad, self.r + c) {
                return None;
            }
            let (_, q, d) = layer.nearest_set(&layer.bits.reach, p, rad)?;
            if !layer.skin.is_empty() && layer.clearing_cells(p, rad, 1) == 0 {
                return None;
            }
            Some([(q[0] - p[0]) / d.max(1e-12), (q[1] - p[1]) / d.max(1e-12)])
        })();
        #[cfg(test)]
        assert_eq!(
            found.map(|u| u.map(f64::to_bits)),
            self.candidate_direction_scan(k)
                .map(|u| u.map(f64::to_bits)),
            "candidate {k}"
        );
        found
    }

    /// `candidate_direction` as a scan of every cell of the disk: the
    /// definition the fast search is tested against.
    #[cfg(test)]
    fn candidate_direction_scan(&self, k: usize) -> Option<Point> {
        let layer = self.layer.as_ref().unwrap();
        if !layer.allowed[k] || layer.dead[k] {
            return None;
        }
        let p = layer.g.center(k);
        let c = layer.g.c;
        let mut blocked = false;
        let mut to_clear = false;
        let mut nearest: Option<(f64, Point)> = None;
        layer.g.for_disk(p, self.r + 3. * c, |q, qc, d| {
            if layer.material(q) {
                if d <= self.r + c {
                    blocked = true;
                }
                to_clear |= layer.reachable[q] && !layer.in_skin(q);
                if layer.reachable[q] && nearest.is_none_or(|(b, _)| d < b) {
                    nearest = Some((d, qc));
                }
            }
        });
        if blocked || !to_clear {
            return None;
        }
        let (d, q) = nearest?;
        Some([(q[0] - p[0]) / d.max(1e-12), (q[1] - p[1]) / d.max(1e-12)])
    }

    /// Nearest reachable material to `p` within `reach`: its distance and
    /// the unit direction to it. Read from the material bits, like
    /// `candidate_direction`, and tested against `nearest_material_scan`.
    fn nearest_material(&self, p: Point, reach: f64) -> Option<(f64, Point)> {
        let layer = self.layer.as_ref().unwrap();
        let found = layer
            .nearest_set(&layer.bits.reach, p, reach)
            .map(|(_, q, d)| {
                (
                    d,
                    [(q[0] - p[0]) / d.max(1e-12), (q[1] - p[1]) / d.max(1e-12)],
                )
            });
        #[cfg(test)]
        assert_eq!(
            found.map(|(d, u)| (d.to_bits(), u.map(f64::to_bits))),
            self.nearest_material_scan(p, reach)
                .map(|(d, u)| (d.to_bits(), u.map(f64::to_bits))),
            "nearest material to {p:?} within {reach}"
        );
        found
    }

    /// `nearest_material` as a scan of every cell of the disk.
    #[cfg(test)]
    fn nearest_material_scan(&self, p: Point, reach: f64) -> Option<(f64, Point)> {
        let layer = self.layer.as_ref().unwrap();
        let mut nearest: Option<(f64, Point)> = None;
        layer.g.for_disk(p, reach, |q, qc, d| {
            if layer.reachable[q] && layer.material(q) && nearest.is_none_or(|(b, _)| d < b) {
                nearest = Some((d, qc));
            }
        });
        let (d, q) = nearest?;
        Some((
            d,
            [(q[0] - p[0]) / d.max(1e-12), (q[1] - p[1]) / d.max(1e-12)],
        ))
    }

    /// The start a pass beside candidate `k` should take: the upstream end
    /// of the material it will cut.
    ///
    /// The cutting sense fixes the direction a pass travels along a front
    /// (material on one side). A start part-way along a strip of material
    /// leaves the part behind it for later passes, which then each start
    /// at the nearest point, just behind the last one, and cut only a
    /// cutter's width before running into cleared stock: a strip beside a
    /// wall was nibbled by a hundred short passes (#167). Walking back
    /// along the front, against the travel direction, until the material
    /// ends finds the start from which one pass cuts the whole strip. A
    /// front that closes on itself has no end: the candidate stands. The
    /// walk observes cancellation every 32 steps (#312).
    fn upstream(
        &self,
        k: usize,
        dir: Point,
        cancel: &impl CancelSignal,
    ) -> Result<(usize, Point), String> {
        let layer = self.layer.as_ref().unwrap();
        let g = layer.g;
        let (r, c) = (self.r, g.c);
        let side = if self.climb { 1. } else { -1. };
        let standoff = r + 2. * c;
        // Keep step small enough that a concave front's sagitta over `step`
        // stays below `c` (previously `0.5 * r` had sagitta 0.134*r >> c,
        // landing `q` inside the blocked zone and aborting the upstream walk).
        let step = (0.25 * r).min(4. * c).max(2. * c);
        let origin = g.center(k);
        let mut best = (k, dir);
        let mut p = origin;
        let mut along = dir;
        let mut visited = std::collections::HashSet::new();
        visited.insert(k);
        let limit = (4 * (g.nx + g.ny)).max(256);
        for i in 0..limit {
            if i.is_multiple_of(32) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            // Step back against the travel direction, then stand off the
            // nearest material again.
            let heading = [-side * along[1], side * along[0]];
            let back = [p[0] - step * heading[0], p[1] - step * heading[1]];
            let Some((d, to)) = self.nearest_material(back, standoff + step) else {
                break;
            };
            let mut q = [
                back[0] + (d - standoff) * to[0],
                back[1] + (d - standoff) * to[1],
            ];
            // Push `q` clear of any blocking material (including walls/corners
            // on a concave front) before testing candidate validity.
            for _ in 0..2 {
                let Some((_, m, da)) = layer.nearest_set(&layer.bits.any, q, standoff) else {
                    break;
                };
                if da >= r + 1.25 * c || da <= 1e-12 {
                    break;
                }
                let ux = (m[0] - q[0]) / da;
                let uy = (m[1] - q[1]) / da;
                q = [q[0] + (da - standoff) * ux, q[1] + (da - standoff) * uy];
            }
            let Some((ci, cj)) = g.cell(q) else { break };
            let cell = g.idx(ci, cj);
            let next = if let Some(found) = self.candidate_direction(cell) {
                Some((cell, found))
            } else {
                // Single-cell rounding or an isolated dead cell beside a curve:
                // pick the valid 8-neighbour advancing furthest upstream.
                let mut pick: Option<(f64, usize, Point)> = None;
                for dj in -1isize..=1 {
                    for di in -1isize..=1 {
                        if di == 0 && dj == 0 {
                            continue;
                        }
                        let (ni, nj) = (ci as isize + di, cj as isize + dj);
                        if ni < 0 || nj < 0 || ni as usize >= g.nx || nj as usize >= g.ny {
                            continue;
                        }
                        let nc = g.idx(ni as usize, nj as usize);
                        if visited.contains(&nc) {
                            continue;
                        }
                        if let Some(found) = self.candidate_direction(nc) {
                            let np = g.center(nc);
                            let adv = -(np[0] - p[0]) * heading[0] - (np[1] - p[1]) * heading[1];
                            if adv > 0.25 * c
                                && pick.is_none_or(|(b, bc, _)| {
                                    adv.total_cmp(&b).then(bc.cmp(&nc)).is_gt()
                                })
                            {
                                pick = Some((adv, nc, found));
                            }
                        }
                    }
                }
                pick.map(|(_, nc, found)| (nc, found))
            };
            let Some((cell, found)) = next else {
                break;
            };
            // Stop at a sharp corner/wall transition instead of walking around
            // onto a perpendicular wall cusp where `heading` points into the wall.
            if found[0] * along[0] + found[1] * along[1] < 0.5 {
                break;
            }
            let np = g.center(cell);
            if i > 4 && metallic::hypot(np[0] - origin[0], np[1] - origin[1]) < 1.5 * step {
                // Back where it began: a closed front.
                return Ok((k, dir));
            }
            if !visited.insert(cell) {
                break;
            }
            best = (cell, found);
            p = np;
            along = found;
        }
        Ok(best)
    }

    fn mark_dead(&mut self, p: Point, cells: i64) {
        let layer = self.layer.as_mut().unwrap();
        let Some((i, j)) = layer.g.cell(p) else {
            return;
        };
        for dj in -cells..=cells {
            for di in -cells..=cells {
                let (ii, jj) = (i as i64 + di, j as i64 + dj);
                if ii >= 0 && jj >= 0 && (ii as usize) < layer.g.nx && (jj as usize) < layer.g.ny {
                    let k = layer.g.idx(ii as usize, jj as usize);
                    layer.dead[k] = true;
                }
            }
        }
    }

    /// Follow the material front from `start`. Returns the centre polyline
    /// (first point = start) and whether any material was cut. Steps are
    /// bounded by `PROOF_CHUNK`; cancellation is still observed every 256
    /// of them (#312).
    fn follow(
        &mut self,
        start: Point,
        heading: f64,
        entry: PassEntry,
        (narrow, chunk): (f64, usize),
        cancel: &impl CancelSignal,
    ) -> Result<(Vec<Point>, bool, bool), String> {
        // The fourth_review cancellation regression fires only at a poll
        // taken inside the follow, which `slot_side_entry` reaches after
        // advancing its position (test-only; no production reading).
        #[cfg(test)]
        tests::slot_side_stage(tests::SLOT_SIDE_ADVANCED, tests::SLOT_SIDE_IN_FOLLOW);
        let r = self.r;
        // Steering width: the declared width, narrowed by `narrow` when an
        // earlier attempt at this pass was not proven within the limit.
        let w = narrow * self.width;
        let limit = metallic::acos(1. - w / r);
        let side = if self.climb { 1. } else { -1. };
        let remnant = self.remnant;
        let goes_on = self.goes_on;
        let tightest = self.turning_radius(self.op.feed_mm_min);
        let layer = self.layer.as_mut().unwrap();
        let c = layer.g.c;
        let ds = (0.15 * r).min(0.6 * w).max(2. * c);
        let target = w * ds;
        let fmax = 0.6 * PI;
        // The most a step turns towards the material: with a path acceleration
        // what an arc of the tightest radius the cutting feed holds turns in
        // it. A front that turns away tighter is left there, which only takes
        // load off the cutter, and what stands beyond is another pass's. Not
        // before the pass has cleared something: a start then takes the same
        // first cut as without the limit, so nothing is left for it.
        let turn_in = tightest.map_or(fmax, |least| {
            (2. * metallic::asin((ds / (2. * least)).min(1.))).min(fmax)
        });
        let mut cells = std::mem::take(&mut self.scratch);
        let mut near = std::mem::take(&mut self.scratch_load);
        let mut pts = vec![start];
        let mut p = start;
        let mut th = heading;
        let mut engaged = entry != PassEntry::Standoff;
        let mut roll_steps: u8 = if entry == PassEntry::Front { 0 } else { 2 };
        let delta_max = r * (1. - metallic::cos(0.5 * limit));
        let mut approached = 0.;
        let mut cut_any = false;
        let mut last_cut_len = 1usize;
        let mut last_cut_mark = layer.journal.len();
        let mut idle = 0;
        let mut max_eng: f64 = 0.;
        let mut end = 0;
        for step in 0usize..2_000_000 {
            if step.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            if pts.len() > chunk {
                // Enough to prove at once; the pass continues from here.
                end = 4;
                break;
            }
            layer.gather(p, r + ds + 3. * c, &mut cells);
            // Every sum of this step is taken at a point `ds` from `p`.
            step_cells(&cells, p, ds, r, c, &mut near);
            let f = |phi: f64, layer: &Layer| {
                let q = [
                    p[0] + ds * metallic::cos(th + phi),
                    p[1] + ds * metallic::sin(th + phi),
                ];
                if !layer.allowed_at(q) {
                    return f64::INFINITY;
                }
                let a = area_of(&near, q, r, c);
                #[cfg(test)]
                assert_eq!(a.to_bits(), area_plain(&cells, q, r, c).to_bits());
                a
            };
            if !engaged {
                let a0 = f(-side * PI / 2., layer);
                if a0 < 0.25 * target && approached < 0.4 * r {
                    p = [
                        p[0] + ds * metallic::cos(th - side * PI / 2.),
                        p[1] + ds * metallic::sin(th - side * PI / 2.),
                    ];
                    approached += ds;
                    if a0 > 0. {
                        max_eng = max_eng.max(a0 / ds);
                        let cleared = layer.cut(p, r) > 0;
                        pts.push(p);
                        if cleared {
                            cut_any = true;
                            last_cut_len = pts.len();
                            last_cut_mark = layer.journal.len();
                        }
                    } else {
                        pts.push(p);
                    }
                    continue;
                }
                engaged = true;
            }
            // Material side is -side*fmax; the far side is +side*fmax.
            let into = f(-side * fmax, layer);
            let away = f(side * fmax, layer);
            // Material too thin for a full step ends the pass. A remnant
            // pass that has cut nothing yet still takes its steps: a sliver
            // thinner than a quarter step (left between passes, e.g. along
            // the stock face) is cleared from here, at depth beside cleared
            // stock, rather than bored onto by a helix. A few such steps
            // that clear nothing end it as before.
            if (roll_steps > 0)
                && (!remnant || cut_any || idle >= 4)
                && into.min(1e9) < 0.25 * target
                && away < 0.25 * target
            {
                let ahead = f(0., layer);
                if ahead.is_infinite() || ahead < 0.25 * target {
                    end = 0;
                    break;
                }
            }
            if away > 1.3 * target {
                end = 1;
                break;
            }
            // A step's load: the area it removes against the target, or its
            // estimated contact angle against the limit, whichever is
            // nearer its bound. Area alone under-reads the contact where
            // the path turns into the material.
            let load = |phi: f64, layer: &Layer| {
                let u = [metallic::cos(th + phi), metallic::sin(th + phi)];
                let q = [p[0] + ds * u[0], p[1] + ds * u[1]];
                if !layer.allowed_at(q) {
                    return f64::INFINITY;
                }
                let (a, contact) = step_load_of(&near, q, u, r, c);
                #[cfg(test)]
                {
                    let plain = step_load_plain(&cells, q, u, r, c);
                    assert_eq!(
                        (a.to_bits(), contact.to_bits()),
                        (plain.0.to_bits(), plain.1.to_bits())
                    );
                }
                a.max(target * CONTACT_READ * contact / limit)
            };
            // Turn from the far side towards the material until a step
            // would reach the target load, then bisect that bracket. The
            // load is not monotone in the turn, so scan before bisecting.
            // The first two steps of a pass that starts at the front may turn
            // inwards only so far, which keeps the first from running square
            // into the front and most starts from being planned again (#26,
            // #211). The caps are sized by `delta_max`, how deep a cutter run
            // straight into a flat front goes before its contact, which is
            // then on both sides of its heading, reaches the limit. They are
            // not a bound on the depth or the contact: the second turn adds
            // to the first, so the two steps together can go deeper than
            // `delta_max`. The exact proof of the strokes bounds the contact.
            let scan_phi = |in_bound: f64, layer: &Layer| -> f64 {
                const SCAN: usize = 16;
                let span = fmax + in_bound;
                let mut prev = (fmax, away);
                let mut best = prev;
                let mut bracket = None;
                for i in 1..=SCAN {
                    let u = fmax - span * i as f64 / SCAN as f64;
                    let a = load(side * u, layer);
                    if a > target {
                        bracket = Some((prev.0, u));
                        break;
                    }
                    if a > best.1 {
                        best = (u, a);
                    }
                    prev = (u, a);
                }
                match bracket {
                    Some((mut ok, mut over)) => {
                        for _ in 0..10 {
                            let mid = 0.5 * (ok + over);
                            if load(side * mid, layer) > target {
                                over = mid;
                            } else {
                                ok = mid;
                            }
                        }
                        side * ok
                    }
                    None => side * best.0,
                }
            };
            let phi = if roll_steps < 2 {
                let max_inward = if roll_steps == 0 {
                    (0.85 * c + 0.45 * delta_max).min(0.85 * ds)
                } else {
                    (0.45 * delta_max).max(0.75 * c).min(0.70 * ds)
                };
                let phi_cap = metallic::asin((max_inward / ds).clamp(0.2, 1.)).min(fmax);
                scan_phi(phi_cap, layer)
            } else if cut_any || goes_on {
                scan_phi(turn_in, layer)
            } else {
                scan_phi(fmax, layer)
            };
            let a = f(phi, layer);
            if !a.is_finite() || a < 0.02 * target {
                end = if a.is_finite() { 2 } else { 3 };
                break;
            }
            // A light step that takes little but the skin left to the wall
            // pass is not made: a pass that comes to a wall ends there
            // instead of running along it with a sliver of engagement.
            if !layer.skin.is_empty() && !remnant && load(phi, layer) < SKIN_LOAD * target {
                let q = [
                    p[0] + ds * metallic::cos(th + phi),
                    p[1] + ds * metallic::sin(th + phi),
                ];
                let enough = (SKIN_SHARE * target / (c * c)).ceil() as usize;
                if layer.clearing_cells(q, r, enough) < enough {
                    end = 0;
                    break;
                }
            }
            roll_steps = roll_steps.saturating_add(1);
            th += phi;
            p = [p[0] + ds * metallic::cos(th), p[1] + ds * metallic::sin(th)];
            max_eng = max_eng.max(a / ds);
            // Progress is material this plan marks cleared, not material the
            // step merely meets: cells just beyond the cutter's reach along a
            // boundary count in the step's area but are never cleared, and a
            // pass that only meets them would be planned again forever.
            let cleared = layer.cut(p, r) > 0;
            pts.push(p);
            if cleared {
                cut_any = true;
                last_cut_len = pts.len();
                last_cut_mark = layer.journal.len();
            }
            idle += usize::from(!cut_any);
        }
        self.scratch = cells;
        self.scratch_load = near;
        if cut_any {
            // The steps after the last that cut are not made, and what they
            // marked (cells without material) is not cleared by this pass.
            if end != 4 && last_cut_len >= 2 && last_cut_len < pts.len() {
                pts.truncate(last_cut_len);
                layer.undo(last_cut_mark);
            }
            match end {
                0 => self.report.pass_ends_exhausted += 1,
                1 => self.report.pass_ends_overload += 1,
                2 => self.report.pass_ends_thin += 1,
                3 => self.report.pass_ends_boundary += 1,
                _ => {}
            }
            self.report.max_estimated_engagement_mm =
                self.report.max_estimated_engagement_mm.max(max_eng);
        } else {
            pts.truncate(1);
        }
        Ok((pts, cut_any, end == 4))
    }

    /// A stay-down link from `a` to `b` through already cleared stock: the
    /// shortest 8-connected grid route whose cutter centres keep material at
    /// least `r - w/2` away, simplified, then re-checked step by step with
    /// [`Self::link_samples`] and certified exactly against the region.
    /// Returns [`Link`] (waypoints after `a`, samples to cut, widest step);
    /// the search observes cancellation (#312).
    fn routed_link(
        &self,
        a: Point,
        b: Point,
        max_len: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Link>, String> {
        let layer = self.layer.as_ref().unwrap();
        let g = layer.g;
        let (r, c) = (self.r, g.c);
        let straight = (b[0] - a[0]).hypot(b[1] - a[1]);
        if straight > max_len {
            return Ok(None);
        }
        let margin = 2. * r + 0.5 * (max_len - straight).min(straight) + 4. * c;
        let Some((ia, ja)) = g.cell(a) else {
            return Ok(None);
        };
        let Some((ib, jb)) = g.cell(b) else {
            return Ok(None);
        };
        let m = (margin / c).ceil() as usize;
        let i0 = ia.min(ib).saturating_sub(m);
        let j0 = ja.min(jb).saturating_sub(m);
        let i1 = (ia.max(ib) + m).min(g.nx - 1);
        let j1 = (ja.max(jb) + m).min(g.ny - 1);
        // A goal that no link from this start reaches within the length
        // limit (`Layer::link_reach`, worked out when a second search from
        // the same start over the same material fails to reach its goal:
        // starts are tried one after another from where the cutter is).
        // The search below would not return it; a test build runs it and
        // checks that.
        let key = (layer.bits.version, g.idx(ia, ja), max_len.to_bits());
        let known_reach = |known: &LinkReach| (known.version, known.start, known.max_len) == key;
        let out_of_reach = self.link_reach.borrow().as_ref().is_some_and(|known| {
            known_reach(known) && known.covers([i0, i1], [j0, j1]) && known.excludes(ib, jb)
        });
        #[cfg(not(test))]
        if out_of_reach {
            return Ok(None);
        }
        #[cfg(test)]
        if out_of_reach {
            shortcut_taken(1);
        }
        let w = Grid {
            x0: g.x0 + i0 as f64 * c,
            y0: g.y0 + j0 as f64 * c,
            c,
            nx: i1 - i0 + 1,
            ny: j1 - j0 + 1,
        };
        // Material of the window nearer than a distance, from the material
        // bits (`Near`): what `dmat[k] < t` says of the window's distance
        // transform `dmat`, which used to be computed for every link.
        let nearer = |t: f64, cancel: &dyn CancelSignal| -> Result<Option<Near>, String> {
            cells2_within(c, t, false)
                .map(|d2| {
                    Near::new(
                        &layer.bits.any,
                        layer.bits.stride,
                        [i0, i1],
                        [j0, j1],
                        d2,
                        cancel,
                    )
                })
                .transpose()
        };
        let (tight, loose) = (
            nearer(r - 0.5 * self.width, cancel)?,
            nearer(r - self.width, cancel)?,
        );
        // (By window column and row: the search below knows them.)
        let clear = |near: &Option<Near>, i: usize, j: usize| {
            !near.as_ref().is_some_and(|n| n.at(i0 + i, j0 + j))
        };
        // Material beyond the window is unseen: its border ring is closed.
        let ring = ((r + c) / c).ceil() as usize + 1;
        let open = |i: usize, j: usize| {
            let border = (i < ring && i0 > 0)
                || (j < ring && j0 > 0)
                || (i + ring >= w.nx && i1 + 1 < g.nx)
                || (j + ring >= w.ny && j1 + 1 < g.ny);
            !border && layer.allowed[g.idx(i0 + i, j0 + j)]
        };
        let passable = |i: usize, j: usize| open(i, j) && clear(&tight, i, j);
        #[cfg(test)]
        {
            let mat: Vec<bool> = (0..w.nx * w.ny)
                .map(|k| layer.material(g.idx(i0 + k % w.nx, j0 + k / w.nx)))
                .collect();
            let dmat = edt(&w, &mat, &NeverCancelled).expect("uncancelled");
            for (k, &d) in dmat.iter().enumerate() {
                let (i, j) = (k % w.nx, k / w.nx);
                assert_eq!(clear(&tight, i, j), d >= r - 0.5 * self.width);
                assert_eq!(clear(&loose, i, j), d >= r - self.width);
            }
        }
        let start = w.idx(ia - i0, ja - j0);
        let goal = w.idx(ib - i0, jb - j0);
        if !passable(ib - i0, jb - j0) {
            return Ok(None);
        }
        // Dijkstra on the window. The start may still touch the front, so
        // the way may begin closer to the material; never closer to a wall:
        // a way over centres the cutter may not take is the shortest round an
        // inside corner of the part, and was then dropped for it below.
        let limit = max_len / c;
        let enter = |i: usize, j: usize, d: f64| {
            passable(i, j) || (d < 2. * self.width / c && open(i, j) && clear(&loose, i, j))
        };
        // First in a corridor around the straight way: the cells from which
        // start and goal are together within `corridor` (in 1/1024 of a
        // cell, by `link_distance`). If that search ends by taking the goal
        // from the queue at a distance within the corridor's and the
        // link's limits, it is the whole window's search as far as the
        // link goes: the same distance of the goal and the same cells
        // behind it.
        //
        // Why: call a queued cell light when its distance in the queue plus
        // its `link_distance` to the goal is within `corridor`, and heavy
        // otherwise. A cell is queued at least `link_distance` beyond any
        // cell it descends from, so (1) a cell outside the corridor is
        // heavy, as is everything reached through a heavy cell; (2) of two
        // distances for one cell, the smaller is light if the larger is,
        // so a heavy distance never replaces a light one nor keeps one
        // out. The queue hands cells out in one fixed order whatever else
        // it holds (`LinkQueue`), so the light cells are taken in the same
        // order, find the same distances and are reached from the same
        // cells in both searches; they differ in heavy cells only. A goal
        // taken at a light distance within the link's limit ends both
        // searches there: an earlier end would be a goal taken at a
        // smaller, also light, distance, or a distance beyond the limit
        // taken before a smaller one. Otherwise the whole window is
        // searched.
        let size = [w.nx, w.ny];
        let (ga, gb) = (start % w.nx, start / w.nx);
        let (ha, hb) = (goal % w.nx, goal / w.nx);
        let corridor = link_distance(ga.abs_diff(ha), gb.abs_diff(hb)) * 5 / 4 + 12 * 1024;
        let inside = |i: usize, j: usize| {
            link_distance(i.abs_diff(ga), j.abs_diff(gb))
                + link_distance(i.abs_diff(ha), j.abs_diff(hb))
                <= corridor
        };
        // (Asked for nothing beyond the corridor's own limit, which `settled`
        // refuses below.)
        let narrow = link_search(
            LinkBuckets::default(),
            size,
            start,
            goal,
            limit.min(corridor as f64 / 1024.),
            |i, j, d| inside(i, j) && enter(i, j, d),
            cancel,
        )?;
        let settled = narrow
            .2
            .is_some_and(|d| d <= limit && d * 1024. <= corridor as f64);
        #[cfg(test)]
        if settled {
            shortcut_taken(2);
        }
        let found = if settled {
            narrow
        } else {
            link_search(
                LinkBuckets::default(),
                size,
                start,
                goal,
                limit,
                enter,
                cancel,
            )?
        };
        #[cfg(test)]
        {
            // The definition: the whole window, from a heap, no step left out.
            // A goal beyond the link's length may have a distance there and
            // none here: it is no link either way.
            let whole = link_search_whole(size, start, goal, limit, enter);
            let ((dist, prev, _), (d, p, _)) = (&found, &whole);
            let a_link = |d: f64| d.is_finite() && d * c <= max_len;
            assert_eq!(a_link(dist[goal]), a_link(d[goal]));
            if a_link(dist[goal]) {
                assert_eq!(dist[goal].to_bits(), d[goal].to_bits());
                let (mut a, mut b) = (goal, goal);
                while a != start {
                    (a, b) = (prev[a], p[b]);
                    assert_eq!(a, b, "the cells behind the goal");
                }
            }
            if !settled {
                assert_link_search_is_whole(&found, &whole, size, (start, goal), limit);
            }
        }
        let (dist, prev, _) = found;
        #[cfg(test)]
        assert!(!out_of_reach || !dist[goal].is_finite() || dist[goal] * c > max_len);
        if !dist[goal].is_finite() || dist[goal] * c > max_len {
            // The second such search from this start in a row: the goals
            // tried next are asked of the reach first. Its box holds this
            // window and those of goals some way around this one.
            if self.link_failed.replace(Some(key)) == Some(key) {
                let mut known = self.link_reach.borrow_mut();
                if !known
                    .as_ref()
                    .is_some_and(|k| known_reach(k) && k.covers([i0, i1], [j0, j1]))
                {
                    const AROUND: usize = 160;
                    *known = Some(layer.link_reach(
                        (ia, ja),
                        r - 0.5 * self.width,
                        (2. * self.width / c).ceil() as usize + 2,
                        [i0.saturating_sub(AROUND), (i1 + AROUND).min(g.nx - 1)],
                        [j0.saturating_sub(AROUND), (j1 + AROUND).min(g.ny - 1)],
                        max_len,
                        cancel,
                    )?);
                }
            }
        }
        if !dist[goal].is_finite() || dist[goal] * c > max_len {
            return Ok(None);
        }
        let mut chain = vec![b];
        let mut k = prev[goal];
        while k != start && k != usize::MAX {
            chain.push(w.center(k));
            k = prev[k];
        }
        chain.push(a);
        chain.reverse();
        // Simplify greedily: the longest straight jump each step may take
        // while the bounded-engagement check and region certificate hold.
        let mut waypoints = vec![];
        let mut samples = vec![];
        let mut prefix_samples = 0usize;
        let mut widest: f64 = 0.;
        let mut at = 0;
        let jump = |from: usize, to: usize| {
            self.link_samples(chain[from], chain[to]).filter(|_| {
                self.guides
                    .stroke_geometry_fits_radius(Stroke::line(chain[from], chain[to]), r)
            })
        };
        while at + 1 < chain.len() {
            // Halve the jump until one holds, then reach on from there towards
            // the last that did not: the halving alone stops up to half short
            // and leaves a corner as a string of short moves.
            let mut next = chain.len() - 1;
            let mut refused = chain.len();
            let mut best = jump(at, next);
            while best.is_none() && next > at + 1 {
                refused = next;
                next = at + 1 + (next - at - 1) / 2;
                best = jump(at, next);
            }
            let Some((mut s, mut wd)) = best else {
                return Ok(None);
            };
            while refused - next > 1 {
                let middle = next + (refused - next) / 2;
                match jump(at, middle) {
                    Some(longer) => {
                        (s, wd) = longer;
                        next = middle;
                    }
                    None => refused = middle,
                }
            }
            prefix_samples = samples.len();
            samples.extend(s);
            widest = widest.max(wd);
            waypoints.push(chain[next]);
            at = next;
        }
        Ok(Some(Link {
            waypoints,
            samples,
            prefix_samples,
            widest,
        }))
    }

    /// Front step length: short against the cutter and the target width.
    fn step_mm(&self, c: f64) -> f64 {
        (0.15 * self.r).min(0.6 * self.width).max(2. * c)
    }
    /// Whether a straight stay-down link keeps the engagement bounded: every
    /// short step may remove at most the target width times its length
    /// (plus one grid cell of slack). Returns the samples to cut.
    fn link_samples(&self, a: Point, b: Point) -> Option<(Vec<Point>, f64)> {
        let layer = self.layer.as_ref().unwrap();
        let c = layer.g.c;
        let r = self.r;
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let n = (len / self.step_mm(c)).ceil().max(1.) as usize;
        let h = len / n as f64;
        let mut cells = vec![];
        let mut samples = Vec::with_capacity(n + 1);
        let mut prev = a;
        let mut widest: f64 = 0.;
        samples.push(a);
        for t in 1..=n {
            let f = t as f64 / n as f64;
            let p = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
            if !layer.allowed_at(p) {
                return None;
            }
            layer.gather(p, r + c, &mut cells);
            let mut new = fresh_cells(&cells, prev, p, r, c);
            new *= c * c;
            if new > self.width * h + 0.5 * c * c {
                return None;
            }
            widest = widest.max(new / h);
            samples.push(p);
            prev = p;
        }
        Some((samples, widest))
    }

    fn certify(&mut self, s: Stroke) -> Result<(), String> {
        if !self.guides.stroke_geometry_fits_radius(s, self.r) {
            return Err(format!(
                "engagement_front planned a stroke from {:?} to {:?} that the exact region check rejects; this is a planner defect, please report it",
                s.a, s.b
            ));
        }
        self.report.certified_strokes += 1;
        Ok(())
    }

    fn queue(&mut self, curve: Curve, kind: MoveKind, feed: Option<f64>) {
        if curve.start() != curve.end() || matches!(curve, Curve::Helix { .. } | Curve::Arc { .. })
        {
            self.pending.push_back((curve, kind, feed));
        }
    }
    fn line(&mut self, a: Vec3, b: Vec3, kind: MoveKind) {
        self.queue(Curve::Line { start: a, end: b }, kind, None);
    }
    /// A stay-down link at depth: a line or an XY arc. With a link feed, the
    /// stretches proven clear of stock run at it, and every other keeps the cutting feed. A stretch
    /// is clear where the committed stock's whole-cell upper bounds hold
    /// nothing under the cutter (`Stock::may_remove_material`, the bounds the
    /// stream's stock checks read), or where the committed sweeps prove the
    /// whole tool clear along it (`cleared_link`) and no cell it touches may
    /// be found cut by it (`Stock::cells_a_sweep_may_settle`: a cell that two
    /// earlier cuts cleared between them can keep its bound until a third
    /// move crosses it, which would then count as the one that cut it).
    ///
    /// The last `onto` mm keep the cutting feed whatever is proven (a step of
    /// the front where the link leads onto a cut, `onto_mm`): the cutter comes
    /// to the material at the feed it cuts it with. The rest is judged in
    /// stretches of at most `LINK_PIECE`, so a link that only grazes stock
    /// near one end is fast elsewhere.
    fn link(
        &mut self,
        stock: &Stock,
        s: Stroke,
        onto: f64,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let z = self.z;
        let Some(fast) = self.link_feed else {
            self.queue(s.curve(z), MoveKind::Link, None);
            return Ok(());
        };
        let length = stroke_length(s);
        if length == 0. {
            return Ok(());
        }
        // (Not a stretch of nothing before it.)
        let judged = if length - onto > 1e-3 {
            length - onto
        } else {
            0.
        };
        let last = length - judged;
        let n = (judged / LINK_PIECE).ceil() as usize;
        // Where stretch `i` begins, as a share of the length.
        let end = |i: usize| {
            if i == n {
                judged / length
            } else {
                judged * i as f64 / n as f64 / length
            }
        };
        // Cells this layer cut keep an upper bound a path error above its
        // depth: material no thicker than the layer's material guard (16
        // tolerances, as `Layer::material`) counts as none.
        let skin = (16. * self.op.tolerance_mm).min(0.1);
        let [wx, wy] = stock.cell_widths_mm();
        let touch = self.r + 0.5 * wx.hypot(wy) + 64. * self.op.tolerance_mm;
        // The cells the whole link may settle, asked for when a stretch needs
        // it: with what is queued before it, which is committed by then.
        let mut settled: Option<Vec<Point>> = None;
        let mut runs: Vec<(f64, f64, Option<f64>)> = vec![];
        for i in 0..n {
            let (from, to) = (end(i), end(i + 1));
            let stretch = stroke_part(s, from, to);
            let probe = self.link_motion(stretch);
            let mut work = 1usize << 20;
            let empty = !stock.may_remove_material(
                &probe,
                self.r,
                skin,
                self.op.tolerance_mm,
                &mut work,
                cancel,
            )?;
            let quiet = empty || {
                if settled.is_none() {
                    let queued: Vec<Motion> = self
                        .pending
                        .iter()
                        .filter(|(curve, kind, _)| {
                            matches!(kind, MoveKind::Cut | MoveKind::Lead | MoveKind::Link)
                                && curve.start()[2] == z
                                && curve.end()[2] == z
                        })
                        .filter_map(|(curve, _, _)| flat_stroke(curve))
                        .map(|s| self.link_motion(s))
                        .collect();
                    settled = Some(stock.cells_a_sweep_may_settle(
                        &self.link_motion(s),
                        self.r,
                        skin,
                        self.op.tolerance_mm,
                        &queued,
                        cancel,
                    )?);
                }
                let path = probe.curve.prepare(self.op.tolerance_mm)?;
                let axis = crate::verification::AxisSpan::new(&probe, &path, [0., 1.])
                    .ok_or("engagement_front: a link stretch is no line or arc at one height")?;
                let cells = settled.as_deref().unwrap_or_default();
                !cells.iter().any(|c| axis.distance(*c) <= touch)
            };
            let clear = empty || (quiet && self.guides.cleared_link(stretch, z, stock, cancel)?);
            let feed = if clear {
                Some(fast)
            } else if self.chip_thinning {
                // Light contact may bring the thinned feed up to the link
                // feed; not where the stretch may be found to have cut.
                self.thinned_feed(stock, stretch, skin, fast)
                    .filter(|feed| *feed < fast || quiet)
            } else {
                None
            };
            match runs.last_mut() {
                Some(run) if run.2 == feed => run.1 = to,
                _ => runs.push((from, to, feed)),
            }
        }
        if last > 0. {
            match runs.last_mut() {
                Some(run) if run.2.is_none() => run.1 = 1.,
                _ => runs.push((judged / length, 1., None)),
            }
        }
        for (from, to, feed) in runs {
            let part = stroke_part(s, from, to);
            self.count_link_feed(feed, stroke_length(part), 1.);
            self.queue(part.curve(z), MoveKind::Link, feed);
        }
        Ok(())
    }

    /// Count a link stretch of `length` mm with the feed `link` gave it
    /// (`sign` 1), or no longer (`sign` -1).
    fn count_link_feed(&mut self, feed: Option<f64>, length: f64, sign: f64) {
        let (count, total) = match feed {
            None => return,
            Some(_) if feed == self.link_feed => {
                (&mut self.report.fast_links, &mut self.report.fast_link_mm)
            }
            Some(_) => (
                &mut self.report.thinned_links,
                &mut self.report.thinned_link_mm,
            ),
        };
        if sign > 0. {
            *count += 1;
        } else {
            *count -= 1;
        }
        // (Nothing left is nothing, whatever the sums rounded to.)
        *total = if *count == 0 {
            0.
        } else {
            *total + sign * length
        };
    }

    /// Radial chip thinning on a link stretch `s` that may touch stock: the
    /// feed at which no chip is thicker than at the cutting feed and the
    /// clearing's radial engagement, capped at `cap`. None (the cutting feed)
    /// when that feed is not above the cutting feed.
    ///
    /// On a straight move a tooth at angle t from the feed direction cuts a
    /// chip fz * cos(t) (Sandvik Coromant, "radial chip thinning": for a
    /// radial engagement ae < D/2 the maximum is fz * 2 * sqrt(ae/D -
    /// (ae/D)^2)), and it meets material only where material lies at its
    /// lateral offset r * sin(t) from the line of motion. So if no material
    /// the cutter can reach on the stretch lies within lateral offset s of
    /// the line, no chip is thicker than fz * sqrt(1 - (s/r)^2), the chip of
    /// a side cut with ae = r - s. This holds at the stretch's ends too, and
    /// for corner-radius cutters, whose smaller radius near the tip makes the
    /// tooth angle for the same offset only more oblique. Material is bounded
    /// by the stock's whole-cell upper bounds: a cell whose bound is above
    /// the link depth plus `skin` may hold material anywhere in its extent.
    ///
    /// On an arc the cutter's axis does not turn, so the same holds at every
    /// pose with the lateral offset taken from the tangent there. Material at
    /// the distance d from the centre of an arc of radius R is, from a pose
    /// that reaches it, at the offset d cos(w) - R, w being the angle between
    /// the two seen from the centre, and it is reached only where
    /// d^2 + R^2 - 2 d R cos(w) <= r^2. Inside the arc (d < R) that offset is
    /// never under R - d; outside it, never under (d^2 - R^2 - r^2) / 2R.
    fn thinned_feed(&self, stock: &Stock, s: Stroke, skin: f64, cap: f64) -> Option<f64> {
        let (r, w) = (self.r, self.width);
        let d_tool = 2. * r;
        if w >= r {
            return None;
        }
        let [nx, ny] = stock.dimensions();
        let [wx, wy] = stock.cell_widths_mm();
        let min = stock.spec().min_mm;
        let cells = stock.cells();
        let half = wx.hypot(wy) / 2.;
        let (p, q) = (s.a, s.b);
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let length2 = dx * dx + dy * dy;
        if length2 == 0. {
            return None;
        }
        let length = length2.sqrt();
        let (nxv, nyv) = (-dy / length, dx / length);
        let reach = r + half;
        // The box the cutter's centre stays in.
        let (mut low, mut high) = (
            [p[0].min(q[0]), p[1].min(q[1])],
            [p[0].max(q[0]), p[1].max(q[1])],
        );
        if s.arc.is_some() {
            let bounds = s.curve(self.z).prepare(self.op.tolerance_mm).ok()?.bounds();
            low = [bounds.min[0], bounds.min[1]];
            high = [bounds.max[0], bounds.max[1]];
        }
        let lo = |v: f64, o: f64, c: f64| ((v - reach - o) / c).floor().max(0.) as usize;
        let hi = |v: f64, o: f64, c: f64, n: usize| {
            (((v + reach - o) / c).floor() as i64).min(n as i64 - 1)
        };
        let (i1, j1) = (hi(high[0], min[0], wx, nx), hi(high[1], min[1], wy, ny));
        // Smallest lateral offset of possible material the cutter can reach.
        let mut offset = r;
        if i1 >= 0 && j1 >= 0 {
            for j in lo(low[1], min[1], wy)..=j1 as usize {
                for i in lo(low[0], min[0], wx)..=i1 as usize {
                    if cells[j * nx + i].upper_mm <= self.z + skin {
                        continue;
                    }
                    let c = [
                        min[0] + (i as f64 + 0.5) * wx,
                        min[1] + (j as f64 + 0.5) * wy,
                    ];
                    if let Some((centre, _)) = s.arc {
                        if smooth::distance(c, s) >= reach {
                            continue;
                        }
                        let turn = metallic::hypot(p[0] - centre[0], p[1] - centre[1]);
                        let d = metallic::hypot(c[0] - centre[0], c[1] - centre[1]);
                        let lateral = if d + half < turn {
                            turn - d - half
                        } else if d - half > turn {
                            ((d - half) * (d - half) - turn * turn - r * r) / (2. * turn)
                        } else {
                            0.
                        };
                        offset = offset.min(lateral.max(0.));
                        continue;
                    }
                    let t = (((c[0] - p[0]) * dx + (c[1] - p[1]) * dy) / length2).clamp(0., 1.);
                    if (c[0] - p[0] - t * dx).hypot(c[1] - p[1] - t * dy) >= reach {
                        continue;
                    }
                    let lateral = ((c[0] - p[0]) * nxv + (c[1] - p[1]) * nyv).abs() - half;
                    offset = offset.min(lateral.max(0.));
                }
            }
        }
        // Chip factor 2 sqrt(x - x^2), x = ae/D.
        let factor = |a: f64| {
            let x = a / d_tool;
            2. * (x - x * x).max(0.).sqrt()
        };
        let ae = r - offset;
        if ae >= w {
            return None;
        }
        let reference = self.op.feed_mm_min;
        let thin = factor(ae);
        let feed = if thin <= 0. {
            cap
        } else {
            (reference * factor(w) / thin).min(cap)
        };
        // Whole 10 mm/min steps, rounded down, keep blocks few and never
        // exceed the computed feed.
        let feed = (feed / 10.).floor() * 10.;
        (feed > reference).then_some(feed)
    }

    /// Split each straight-up retract where the stock beside the tool ends
    /// (#441, `OperationPlan::split_lifts`).
    pub(crate) fn split_lifts(&mut self, lifts: crate::lift::Lifts) {
        self.lift_split = Some(lifts);
    }
    /// Lift at feed to the feed height, then rapid to `to_z`; returns the
    /// pose. With `split_lifts`, the retract feeds only through the stock
    /// beside the tool (#441).
    fn lift(&mut self, from: Vec3, to_z: f64) -> Vec3 {
        let feed_z = self.heights.feed.max(from[2]);
        let safe = [from[0], from[1], feed_z];
        let up = [from[0], from[1], to_z.max(feed_z)];
        self.line(from, safe, MoveKind::Retract);
        self.line(safe, up, MoveKind::Rapid);
        up
    }
    /// Down to where the whole tool's descent at `at` is proven clear, when
    /// that is known: `height` as `cleared_entry_start` returned it, raised to
    /// the whole-cell stock bounds under the tool, so that the stream's
    /// stock-contact check certifies the rapid too.
    ///
    /// The level's own top is no proof where it is the stock's: it is what is
    /// returned unexamined while nothing is committed. A level deeper than
    /// the flutes has its top just above the level before it instead, inside
    /// the stock (#747). There the cells say what stands under the tool, and
    /// they bound the stock by themselves.
    fn proven(&self, stock: &Stock, height: f64, at: Point) -> Option<f64> {
        let skin = crate::entry::skin(self.op.tolerance_mm);
        let inside = self.op.top_z_mm < stock.spec().max_mm[2] - skin;
        (inside || height < self.op.top_z_mm - skin)
            .then(|| height.max(self.guides.cell_entry_height(stock, at)))
    }
    /// Rapid from `from` up to the retract height, across to `to`, and down
    /// to the feed height, or to the rapid-descent clearance above `proven`
    /// (`Self::proven`) when that is lower, never
    /// below `at_least`: the caller's next motion starts there, so the rapid
    /// ends at or above it and every endpoint connects. With
    /// `travel_clearance_mm`, the rapid across runs lower when the
    /// whole-cell stock bounds allow: see `travel_height`.
    fn travel(
        &mut self,
        stock: &Stock,
        from: Vec3,
        to: Point,
        proven: Option<f64>,
        at_least: f64,
    ) -> Vec3 {
        let height = self.travel_height(stock, from, to, at_least);
        let up = if height < self.heights.feed {
            // Below the feed height: straight up, then across.
            let up = [from[0], from[1], height];
            self.line(from, up, MoveKind::Retract);
            self.report.lowered_travels += 1;
            up
        } else if (from[2] - height).abs() < 1e-12 || from[2] >= self.heights.feed {
            let up = [from[0], from[1], from[2].max(height)];
            self.line(from, up, MoveKind::Rapid);
            up
        } else {
            self.lift(from, height)
        };
        if height < self.heights.retract && height >= self.heights.feed {
            self.report.lowered_travels += 1;
        }
        let across = [to[0], to[1], up[2]];
        self.line(up, across, MoveKind::Rapid);
        let stop = match (self.rapid_descent, proven) {
            (Some(d), Some(h)) => self.heights.feed.min(h + d),
            _ => self.heights.feed,
        }
        .max(at_least)
        .min(up[2]);
        let above = [to[0], to[1], stop];
        self.line(across, above, MoveKind::Rapid);
        above
    }

    /// The height of the rapid across from `from` to above `to`: the retract
    /// height, or with `travel_clearance_mm` that far above the highest
    /// whole-cell stock upper bound any tool section can meet anywhere in
    /// the rectangle spanned by the two ends (so either axis-first dogleg is
    /// clear too), when that is lower. Never below `from` or `at_least`.
    /// Stock only loses material, so bounds of the committed stock stay
    /// upper bounds while queued cuts are still to be committed.
    fn travel_height(&self, stock: &Stock, from: Vec3, to: Point, at_least: f64) -> f64 {
        let retract = self.heights.retract;
        let Some(clearance) = self.travel_clearance else {
            return retract;
        };
        // The rectangle every route between the ends lies in, grown by the
        // widest tool section: what the tool can be over on the way.
        let reach = self.guides.widest_part_radius() + 32. * self.op.tolerance_mm;
        let (lo, hi) = (
            [from[0].min(to[0]) - reach, from[1].min(to[1]) - reach],
            [from[0].max(to[0]) + reach, from[1].max(to[1]) + reach],
        );
        // A controller may run a rapid as a straight line, as either
        // axis-first dogleg, or with each axis at its own rate (a diagonal,
        // then the rest along one axis): anywhere in the rectangle of its
        // two ends, which is what the stock bound and the obstacles below
        // are taken over. Both ends are positions the layer's region allows
        // the cutter at; beside the stock, where no stock bound says
        // anything, the rectangle between two such positions is taken to be
        // as free as they are (the premise the entries beside the stock
        // already rest on). A containment region withdraws that premise.
        // Declared obstacles. A containment region is kept by staying at the
        // retract height (a dogleg may leave it where the straight route
        // does not); an avoid area the rectangle meets is crossed above its
        // top by the same clearance. Areas that cannot be measured keep the
        // retract height too.
        let mut height = self.guides.cell_route_height(stock, [from[0], from[1]], to);
        if !height.is_finite() {
            return retract;
        }
        if let Some(limits) = &self.op.limits {
            if limits.contain.is_some() {
                return retract;
            }
            let boxes = self.avoid_boxes.get_or_init(|| {
                limits
                    .avoid
                    .iter()
                    .map(|area| {
                        let region = area
                            .region
                            .prepare(crate::planar::ConstructionOptions {
                                tolerance_mm: self.op.tolerance_mm,
                            })
                            .ok()?;
                        Some((region.bounds()?, area.top_z_mm))
                    })
                    .collect::<Option<Vec<_>>>()
            });
            let Some(boxes) = boxes else {
                return retract;
            };
            for &([x0, y0, x1, y1], top) in boxes {
                if x0 <= hi[0] && x1 >= lo[0] && y0 <= hi[1] && y1 >= lo[1] {
                    height = height.max(top);
                }
            }
        }
        (height + clearance).max(from[2]).max(at_least).min(retract)
    }

    /// A vertical entry at `q` sits beside the material it is about to cut,
    /// so the whole-cell stock bounds under the tool there still hold that
    /// material's height and the rapid descent must stop above it (the
    /// stream's stock-contact check reads those same bounds). When a point a
    /// few stock cells back from the material (opposite `toward`) is proven
    /// clear lower down, by the committed sweeps and the cell bounds both,
    /// descend there instead and feed across to `q` at depth: the plunge
    /// through cleared air becomes a rapid. The link is part-certified and
    /// sampled against the engagement limit like a stay-down link. Returns
    /// the descent point, its proven height and the link samples.
    #[allow(clippy::type_complexity)]
    fn offset_descent(
        &self,
        stock: &Stock,
        q: Point,
        toward: Point,
        proven: Option<f64>,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Point, Option<f64>, Vec<Point>)>, String> {
        let (Some(d), Some(h)) = (self.rapid_descent, proven) else {
            return Ok(None);
        };
        let z = self.z;
        let stop = self.heights.feed.min(h + d);
        // Worth a link only when it saves real feed travel.
        if stop - (z + d) <= 1. {
            return Ok(None);
        }
        let [wx, wy] = stock.cell_widths_mm();
        let w = wx.max(wy);
        let guard = crate::entry::skin(self.op.tolerance_mm);
        for n in [2., 4., 8.] {
            let back = (n * w).min(self.r);
            let p = [q[0] - back * toward[0], q[1] - back * toward[1]];
            if !self.layer.as_ref().unwrap().allowed_at(p)
                || !self
                    .guides
                    .stroke_geometry_fits_radius(Stroke::line(p, q), self.r)
            {
                continue;
            }
            let (height, _) = self
                .guides
                .cleared_entry_start(p, 0., z, Some(stock), cancel)?;
            if height - z > guard {
                continue;
            }
            let Some(at) = self.proven(stock, height, p) else {
                continue;
            };
            if self.heights.feed.min(at + d) > stop - 1. {
                continue;
            }
            // Nothing may be met on the way across: with this option or
            // without it the passes are the same.
            let Some((samples, _)) = self.link_samples(p, q).filter(|(_, widest)| *widest == 0.)
            else {
                continue;
            };
            return Ok(Some((p, Some(at), samples)));
        }
        Ok(None)
    }

    /// Choose a proven approach from `here` to `q` at this level: direct
    /// stay-down (<= 6r), routed stay-down (<= 18r), or vertical re-entry
    /// (with optional `offset_descent`). Uses the exact existing safety
    /// proofs and stays independent of feed/entry speed options and total
    /// retract height so opt-in speed options keep move-for-move invariance
    /// and deep layers plan identically to shallow ones (#26).
    /// Returns `Ok(None)` only when no stay-down link fits and the vertical
    /// column at `q` is not proven clear.
    #[allow(clippy::type_complexity)]
    fn choose_approach(
        &self,
        stock: &Stock,
        here: Vec3,
        q: Point,
        toward: Point,
        prechecked_direct: Option<Link>,
        cancel: &impl CancelSignal,
    ) -> Result<Option<ApproachChoice>, String> {
        let (z, r) = (self.z, self.r);
        let at_layer = (here[2] - z).abs() < 1e-9;
        let from = [here[0], here[1]];
        let keep_down = 6. * r;
        let link = if prechecked_direct.is_some() {
            prechecked_direct
        } else if !at_layer {
            None
        } else if metallic::hypot(q[0] - from[0], q[1] - from[1]) <= keep_down
            && let Some((samples, widest)) = self.link_samples(from, q)
            && self
                .guides
                .stroke_geometry_fits_radius(Stroke::line(from, q), r)
        {
            Some(Link {
                waypoints: vec![q],
                samples,
                prefix_samples: 0,
                widest,
            })
        } else {
            self.routed_link(from, q, 3. * keep_down, cancel)?
        };
        if let Some(link) = link {
            return Ok(Some(ApproachChoice::StayDown(link)));
        }
        self.come_down(stock, q, toward, cancel)
    }

    /// A vertical entry at `q`, which needs the committed sweeps (or air
    /// outside the original stock) to prove the whole column clear. `None`:
    /// they do not.
    fn come_down(
        &self,
        stock: &Stock,
        q: Point,
        toward: Point,
        cancel: &impl CancelSignal,
    ) -> Result<Option<ApproachChoice>, String> {
        let z = self.z;
        let (height, _) = self
            .guides
            .cleared_entry_start(q, 0., z, Some(stock), cancel)?;
        if height - z > crate::entry::skin(self.op.tolerance_mm) {
            return Ok(None);
        }
        let proven = self.proven(stock, height, q);
        let descent = self.offset_descent(stock, q, toward, proven, cancel)?;
        Ok(Some(ApproachChoice::Vertical { proven, descent }))
    }

    fn emit_cuts(&mut self, pts: &[Point]) -> Result<(), String> {
        let c = self.layer.as_ref().unwrap().g.c;
        let z = self.z;
        let guides = &self.guides;
        let r = self.r;
        // A pass is planned, proven and emitted a stretch at a time: the
        // first stroke of this one leaves in the direction the cut queued
        // before it arrived in. Read from the queue, so a stretch that is
        // rolled back and planned again continues what is still queued.
        let tangent = self.pending.back().and_then(|(curve, kind, _)| {
            let s = flat_stroke(curve)?;
            (*kind == MoveKind::Cut && s.b == pts[0])
                .then(|| end_tangent(&s))
                .flatten()
        });
        let (strokes, refitted) = fit_certifiable(pts, FIT_FRACTION * c, 1000. * r, tangent, |s| {
            guides.stroke_geometry_fits_radius(s, r)
        });
        self.report.refitted_arcs += refitted;
        for s in strokes {
            self.certify(s)?;
            if s.arc.is_some() {
                self.report.arcs += 1;
            }
            self.queue(s.curve(z), MoveKind::Cut, None);
        }
        Ok(())
    }

    /// Plan the next pass (link or entry plus cut) into `pending`. Returns
    /// false when the layer is complete.
    fn plan_pass(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<bool, String> {
        let r = self.r;
        let z = self.z;
        let min_area = 0.02 * r * r;
        let keep_down = 6. * r;
        let mut refreshed = false;
        const MAX_SEEDS: usize = 6;
        loop {
            if cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let pos = [self.position[0], self.position[1]];
            // Collect up to K spatially distinct valid candidates near `pos`,
            // trigger a bounded refresh if the nearest cached start is far,
            // then compare their post-`upstream` arrival costs (#26, #211).
            let mut seeds: Vec<(usize, Point, Point)> = Vec::with_capacity(MAX_SEEDS);
            let mut kept_valid: Vec<usize> = Vec::new();
            let mut first_d = None;
            let mut need_refresh = false;
            let mut queue = StartQueue::new(self.layer.as_ref().unwrap(), pos);
            let mut popped = 0usize;
            loop {
                if popped.is_multiple_of(64) && cancel.is_cancelled() {
                    let layer = self.layer.as_mut().unwrap();
                    layer.candidates.extend(kept_valid);
                    return Err("engagement_front planning cancelled".into());
                }
                popped += 1;
                let Some(k) = queue.take(self.layer.as_mut().unwrap()) else {
                    break;
                };
                let Some(dir) = self.candidate_direction(k) else {
                    continue;
                };
                let q0 = self.layer.as_ref().unwrap().g.center(k);
                let d0 = metallic::hypot(q0[0] - pos[0], q0[1] - pos[1]);
                if first_d.is_none() {
                    if !refreshed && !self.remnant && d0 > 2. * r {
                        kept_valid.push(k);
                        need_refresh = true;
                        break;
                    }
                    first_d = Some(d0);
                }
                kept_valid.push(k);
                let far_enough = seeds
                    .iter()
                    .all(|&(_, _, sp)| metallic::hypot(q0[0] - sp[0], q0[1] - sp[1]) >= r);
                if far_enough {
                    seeds.push((k, dir, q0));
                    if seeds.len() >= MAX_SEEDS {
                        break;
                    }
                }
                if let Some(d_min) = first_d
                    && d0 > d_min + 4. * r
                {
                    break;
                }
            }
            if need_refresh {
                let left = match self.refresh(cancel) {
                    Ok(left) => left,
                    Err(e) => {
                        self.layer.as_mut().unwrap().candidates.extend(kept_valid);
                        return Err(e);
                    }
                };
                let start = self.area_mm2.map_or(left, |(_, start)| start.max(left));
                self.area_mm2 = Some((left, start));
                refreshed = true;
                if left < min_area {
                    return Ok(false);
                }
                continue;
            }
            if seeds.is_empty() {
                if refreshed {
                    if self.revive_thin_starts(cancel)? {
                        self.remnant = true;
                        continue;
                    }
                    self.remnant = false;
                    return self.helix_pass(stock, cancel);
                }
                let left = self.refresh(cancel)?;
                // Planning progress (#198): what is left against the most
                // this level has had (a refresh may find more reachable).
                let start = self.area_mm2.map_or(left, |(_, start)| start.max(left));
                self.area_mm2 = Some((left, start));
                refreshed = true;
                if left < min_area {
                    return Ok(false);
                }
                continue;
            }
            match self.step_off_wall(stock, cancel) {
                Ok(false) => (),
                stepped => {
                    self.layer.as_mut().unwrap().candidates.extend(kept_valid);
                    return stepped;
                }
            }
            let here = self.position;
            let at_layer = (here[2] - z).abs() < 1e-9;
            let from = [here[0], here[1]];
            let mut chosen: Option<(f64, usize, usize, Point, Point, Option<Link>)> = None;
            let mut seen_upstream: Vec<usize> = Vec::with_capacity(seeds.len());
            for (seed_k, seed_dir, _) in seeds {
                let (uk, udir) = if self.remnant {
                    (seed_k, seed_dir)
                } else {
                    match self.upstream(seed_k, seed_dir, cancel) {
                        Ok(u) => u,
                        Err(e) => {
                            self.layer.as_mut().unwrap().candidates.extend(kept_valid);
                            return Err(e);
                        }
                    }
                };
                if seen_upstream.contains(&uk) {
                    continue;
                }
                seen_upstream.push(uk);
                let uq = self.layer.as_ref().unwrap().g.center(uk);
                let ulen = metallic::hypot(uq[0] - here[0], uq[1] - here[1]);
                let direct = if at_layer
                    && ulen <= keep_down
                    && let Some((samples, widest)) = self.link_samples(from, uq)
                    && self
                        .guides
                        .stroke_geometry_fits_radius(Stroke::line(from, uq), r)
                {
                    Some(Link {
                        waypoints: vec![uq],
                        samples,
                        prefix_samples: 0,
                        widest,
                    })
                } else {
                    None
                };
                // Height- and option-independent arrival-cost proxy: direct
                // stay-down beats routed stay-down, which beats a lift+plunge,
                // keeping deep and shallow layers identical (#26, #237).
                let cost = if direct.is_some() {
                    ulen
                } else if at_layer && ulen <= 3. * keep_down {
                    keep_down + 1.5 * ulen
                } else {
                    4. * keep_down + 0.5 * ulen
                };
                let better = chosen.as_ref().is_none_or(|b| {
                    cost.total_cmp(&b.0)
                        .then(uk.cmp(&b.2))
                        .then(seed_k.cmp(&b.1))
                        .is_lt()
                });
                if better {
                    chosen = Some((cost, seed_k, uk, udir, uq, direct));
                }
            }
            let (_, chosen_seed, _k, dir, q, direct_link) = chosen.unwrap();
            let approach = match self.choose_approach(stock, here, q, dir, direct_link, cancel) {
                Ok(a) => a,
                Err(e) => {
                    self.layer.as_mut().unwrap().candidates.extend(kept_valid);
                    return Err(e);
                }
            };
            // Put back valid candidates we inspected but did not choose.
            let layer = self.layer.as_mut().unwrap();
            for vk in kept_valid {
                if vk != chosen_seed {
                    layer.candidates.push(vk);
                }
            }
            let Some(approach) = approach else {
                self.report.unproven_air_starts += 1;
                self.mark_dead(q, 1);
                continue;
            };
            let side = if self.climb { 1. } else { -1. };
            let heading = metallic::atan2(side * dir[0], -side * dir[1]);
            // Advance the pass start across the pure-air standoff (`d - r - 0.85*c`)
            // when it merges cleanly into the incoming straight link with zero
            // material contact, eliminating `0 deg` air prefixes without adding
            // extra moves (#26, #211).
            let c = self.layer.as_ref().unwrap().g.c;
            let q_front = if self.remnant {
                None
            } else {
                self.nearest_material(q, r + 3. * c).and_then(|(d, u)| {
                    let gap = (d - r - 0.85 * c).min(0.4 * r);
                    if gap <= 0.25 * c {
                        return None;
                    }
                    let qf = [q[0] + gap * u[0], q[1] + gap * u[1]];
                    let layer = self.layer.as_ref().unwrap();
                    (layer.allowed_at(qf)
                        && self
                            .guides
                            .stroke_geometry_fits_radius(Stroke::line(q, qf), r))
                    .then_some(qf)
                })
            };
            // The link or entry is queued first, so the pass's cuts are
            // proven with it already cleared; all of it is undone if the
            // pass turns out to cut nothing.
            self.layer.as_mut().unwrap().journal.clear();
            let base = self.checkpoint();
            let mut front = q_front;
            let mut approach = approach;
            let planned = loop {
                let arrival = self
                    .queue_approach(stock, &approach, q, front, cancel)
                    .inspect_err(|_| self.rollback(&base))?;
                // The way is chosen on the grid, which only estimates what a
                // link grazes, and no narrower pass changes the way to it. So
                // it is proven first: failing that it ends at the standoff,
                // and failing that the cutter lifts and comes down there.
                if !self
                    .legs_are_proven(stock, &arrival, base.pending, cancel)
                    .inspect_err(|_| self.rollback(&base))?
                {
                    self.rollback(&base);
                    if arrival.start != q {
                        front = None;
                        continue;
                    }
                    approach = match approach {
                        ApproachChoice::StayDown(_) => {
                            match self.come_down(stock, q, dir, cancel)? {
                                Some(vertical) => vertical,
                                None => break None,
                            }
                        }
                        ApproachChoice::Vertical { proven, .. } => ApproachChoice::Vertical {
                            proven,
                            descent: None,
                        },
                    };
                    continue;
                }
                let entry = if arrival.start != q {
                    PassEntry::Front
                } else {
                    PassEntry::Standoff
                };
                match self
                    .proven_pass(stock, arrival.start, heading, entry, base.pending, cancel)
                    .inspect_err(|_| self.rollback(&base))?
                {
                    PassOutcome::FrontUnproven => {
                        self.rollback(&base);
                        front = None;
                    }
                    outcome => break Some((outcome, arrival)),
                }
            };
            let Some((outcome, arrival)) = planned else {
                self.report.unproven_air_starts += 1;
                self.mark_dead(q, 1);
                continue;
            };
            let pts = match outcome {
                PassOutcome::Cut(pts) => pts,
                PassOutcome::Sliver(left) => {
                    self.rollback(&base);
                    self.report.diagnostics.push(left);
                    self.mark_dead(q, 3);
                    continue;
                }
                PassOutcome::Nothing | PassOutcome::FrontUnproven => {
                    self.rollback(&base);
                    if !self.remnant {
                        self.layer.as_mut().unwrap().thin.push(q);
                    }
                    self.mark_dead(q, 3);
                    continue;
                }
            };
            if !self
                .start_at_contact(stock, &base, &arrival, cancel)
                .inspect_err(|_| self.rollback(&base))?
            {
                // The grid changed: what is left is to be looked for again.
                refreshed = false;
                continue;
            }
            self.smooth_pass(stock, base.pending, &pts, cancel)
                .and_then(|()| self.smooth_way(stock, &base, &pts, cancel))
                .inspect_err(|_| self.rollback(&base))?;
            if std::mem::take(&mut self.remnant) {
                self.report.remnant_passes += 1;
            }
            self.stand();
            self.report.passes += 1;
            return Ok(true);
        }
    }

    /// A level entered from the one below without a lift (`Leave::Stay`)
    /// starts where that level ended, often on a wall pass: nearer the wall
    /// than the steering grid lets a link start. Queue the short way straight
    /// off the wall to the nearest place it does, if it is certified and
    /// proven to meet nothing. Whether it is queued; without it the cutter
    /// lifts, as from anywhere no link leads on. Asked once, when the level
    /// has something to cut.
    fn step_off_wall(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<bool, String> {
        if !self.at_wall {
            return Ok(false);
        }
        // (An interrupted search is asked again.)
        let mark = self.checkpoint();
        let stepped = self
            .off_wall(stock, cancel)
            .inspect_err(|_| self.rollback(&mark))?;
        self.at_wall = false;
        Ok(stepped)
    }
    fn off_wall(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<bool, String> {
        let from = [self.position[0], self.position[1]];
        let layer = self.layer.as_ref().unwrap();
        let g = layer.g;
        let Some((ci, cj)) = g.cell(from).filter(|_| !layer.allowed_at(from)) else {
            return Ok(false);
        };
        // A pass on a wall is about two cells nearer to it than the grid
        // allows (`grid_clearance`), and in an inside corner to two walls.
        const AROUND: usize = 6;
        let mut places: Vec<(f64, usize)> = (cj.saturating_sub(AROUND)
            ..=(cj + AROUND).min(g.ny - 1))
            .flat_map(|j| {
                (ci.saturating_sub(AROUND)..=(ci + AROUND).min(g.nx - 1)).map(move |i| (i, j))
            })
            .map(|(i, j)| g.idx(i, j))
            .filter(|&k| layer.allowed[k])
            .map(|k| {
                let p = g.center(k);
                (metallic::hypot(p[0] - from[0], p[1] - from[1]), k)
            })
            .collect();
        places.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        places.truncate(8);
        let (scene, cursor) = self.committed_scene(stock, cancel)?;
        let mut found = Ok(None);
        for (_, k) in places {
            let to = g.center(k);
            match self.clear_way(&scene, from, to, cancel) {
                Ok(false) => (),
                Ok(true) => {
                    found = Ok(Some(to));
                    break;
                }
                Err(e) => {
                    found = Err(e);
                    break;
                }
            }
        }
        self.proof = Some((scene, cursor));
        let Some(to) = found? else {
            return Ok(false);
        };
        let way = Stroke::line(from, to);
        self.certify(way)?;
        // (To meet nothing is to be within the engagement limit.)
        self.report.engagement_proved_strokes += 1;
        self.link(stock, way, 0., cancel)?;
        Ok(true)
    }

    /// Whether every link of the way queued to a pass (since `from`) is proven
    /// within the engagement limit, each leg whole (`Arrival`). Counted in
    /// the report as `prove` counts them.
    fn legs_are_proven(
        &mut self,
        stock: &Stock,
        arrival: &Arrival,
        from: usize,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        if arrival.legs.is_empty() {
            return Ok(true);
        }
        let corner = self.max_corner_engagement_deg.unwrap_or(180.);
        let limit = self.report.engagement_limit_deg.min(corner);
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        let (mut proven, mut upper) = (true, 0f64);
        for &leg in &arrival.legs {
            let motion = self.link_motion(leg);
            let options = EngagementOptions::default();
            let report = scene.check_leading(&motion, self.r, limit, options, cancel)?;
            #[cfg(test)]
            let report = match tests::review_reasons(&motion) {
                Some((reason, _)) => tests::forced_report(reason),
                None => report,
            };
            if report.status != EngagementStatus::Bounded {
                proven = false;
                break;
            }
            upper = upper.max(report.upper_angle_deg);
            self.sweep_along(&mut scene, leg)?;
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        if proven {
            let links = self.pending.iter().skip(from);
            self.report.engagement_proved_strokes +=
                links.filter(|(_, kind, _)| *kind == MoveKind::Link).count();
            if upper > self.report.proven_max_engagement_deg {
                self.report.proven_max_engagement_deg = upper;
                self.report.proven_max_engagement_mm = self.r * (1. - upper.to_radians().cos());
            }
        }
        Ok(proven)
    }

    /// Whether the exact proof finds no contact at all along `s` at this
    /// level, with what `scene` holds cleared.
    fn meets_nothing(
        &self,
        scene: &EngagementScene,
        s: Stroke,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let motion = self.link_motion(s);
        #[cfg(test)]
        if tests::review_reasons(&motion).is_some() {
            return Ok(false);
        }
        scene.leading_within(&motion, self.r, NO_CONTACT_DEG, cancel)
    }

    /// `s` at this level as a link at the cutting feed.
    fn link_motion(&self, s: Stroke) -> Motion {
        Motion {
            id: 0,
            operation: self.op.id.clone(),
            tool: self.op.tool.clone(),
            feed_mm_min: Some(self.op.feed_mm_min),
            kind: MoveKind::Link,
            curve: s.curve(self.z),
            axis: Default::default(),
        }
    }

    /// Whether the cutter can go straight from `a` to `b` at this level inside
    /// the region and meet nothing, with what `scene` holds cleared.
    fn clear_way(
        &self,
        scene: &EngagementScene,
        a: Point,
        b: Point,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let way = Stroke::line(a, b);
        Ok(a != b
            && self.guides.stroke_geometry_fits_radius(way, self.r)
            && self.meets_nothing(scene, way, cancel)?)
    }

    /// Add what the cutter sweeps along `s` at this level to what `scene`
    /// holds cleared.
    fn sweep_along(&self, scene: &mut EngagementScene, s: Stroke) -> Result<(), String> {
        let motion = self.link_motion(s);
        let sweep = ClearedSweep::from_motion(&motion, self.r, self.op.tolerance_mm)?;
        scene.append(sweep)
    }

    /// Start the pass queued since `base` where it first meets material.
    ///
    /// The steering grid knows the front to about a cell, so a pass starts a
    /// little off it and its first strokes, or the first part of one, go
    /// through air. What the exact proof shows to meet nothing is not cut: the
    /// last leg of the link to the pass goes straight on to where the contact
    /// begins, or as far towards it as that way is proven to meet nothing. No
    /// move is added for it, so what little air is left in a stroke that also
    /// cuts stays there where no such leg is found. Only where whole strokes
    /// would run through air, or the cutter comes down for the pass, is there
    /// a link of its own.
    ///
    /// What the pass cuts is unchanged: the rest of its strokes, proven again
    /// without the moves that are left out where those come near them
    /// (`proven_without`); if one is not, the pass stays as it was. The marks
    /// on the grid are unchanged too: what is no longer passed over was
    /// clear. And none of it depends on the link feed or on how the
    /// cutter comes down (`Arrival`).
    ///
    /// Returns whether the pass stands. One that meets nothing from end to
    /// end (the grid held cells for material that the cuts beside them had
    /// taken) is not made: only its marks are kept, which are true.
    fn start_at_contact(
        &mut self,
        stock: &Stock,
        base: &PassMark,
        arrival: &Arrival,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let (r, z) = (self.r, self.z);
        let cuts = |kind: MoveKind| matches!(kind, MoveKind::Cut | MoveKind::Lead);
        let Some(first) = (base.pending..self.pending.len()).find(|&i| cuts(self.pending[i].1))
        else {
            return Ok(true);
        };
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        let last = arrival.legs.last().copied();
        // Whether the legs before the last meet nothing.
        let mut idle = true;
        for &leg in &arrival.legs[..arrival.legs.len().saturating_sub(1)] {
            idle = idle && self.meets_nothing(&scene, leg, cancel)?;
            self.sweep_along(&mut scene, leg)?;
        }
        let before_last = scene.mark();
        let last_idle = match last {
            Some(leg) => self.meets_nothing(&scene, leg, cancel)?,
            None => true,
        };
        if let Some(leg) = last {
            self.sweep_along(&mut scene, leg)?;
        }
        let at_start = scene.mark();
        // The first stroke that is not proven free, and how much of it is.
        let mut at = first;
        let mut contact = None;
        while let Some((curve, kind, _)) = self.pending.get(at)
            && let Some(s) = flat_stroke(curve)
        {
            // A stroke of entry motion, at the entry feed, is made whole.
            if *kind == MoveKind::Lead {
                contact = Some((s, 0.));
            }
            if *kind != MoveKind::Cut {
                break;
            }
            if self.meets_nothing(&scene, s, cancel)? {
                self.sweep_along(&mut scene, s)?;
                at += 1;
                continue;
            }
            let (mut free, mut met) = (0., 1.);
            for _ in 0..8 {
                let middle = 0.5 * (free + met);
                if self.meets_nothing(&scene, stroke_part(s, 0., middle), cancel)? {
                    free = middle;
                } else {
                    met = middle;
                }
            }
            contact = Some((s, free));
            break;
        }
        if at == self.pending.len() && idle && last_idle {
            scene.restore(committed);
            self.proof = Some((scene, cursor));
            self.pending.truncate(base.pending);
            let replans = self.report.engagement_replans;
            self.report = base.report.clone();
            self.report.engagement_replans = replans;
            self.position = base.position;
            self.heading = base.heading;
            return Ok(false);
        }
        // The stroke the cut starts on, how much of it is left out, the link
        // that takes its place, and the first of the moves that replaces.
        let mut way = None;
        if let Some((s, free)) = contact {
            let to = |share: f64| stroke_part(s, 0., share).b;
            let moved = to(free);
            let from = arrival.start;
            if metallic::hypot(moved[0] - from[0], moved[1] - from[1]) > 0.01 * r {
                scene.restore(at_start);
                let step = self.clear_way(&scene, from, moved, cancel)?;
                scene.restore(before_last);
                if let Some(leg) = last
                    && last_idle
                    && !arrival.comes_down
                {
                    for part in [1., 0.75, 0.5, 0.25] {
                        let end = to(part * free);
                        if self.clear_way(&scene, leg.a, end, cancel)? {
                            let link = Stroke::line(leg.a, end);
                            way = Some((s, part * free, link, arrival.last_leg));
                            break;
                        }
                    }
                }
                if way.is_none() && step && (at > first || arrival.comes_down) {
                    way = Some((s, free, Stroke::line(from, moved), first));
                }
            }
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        let Some((s, free, link, from)) = way else {
            return Ok(true);
        };
        let mut rest = self.pending.split_off(from);
        let undo = (rest.clone(), self.report.clone());
        // Where the cutter no longer goes.
        let mut gone = vec![stroke_part(s, 0., free)];
        for (curve, _, feed) in rest.drain(..at - from) {
            let stroke = flat_stroke(&curve);
            let length = stroke.map_or(0., stroke_length);
            gone.extend(stroke);
            if matches!(curve, Curve::Arc { .. }) {
                self.report.arcs -= 1;
            }
            self.report.engagement_proved_strokes -= 1;
            // `link` counts the leg that replaces this one.
            self.count_link_feed(feed, length, -1.);
        }
        rest[0].0 = stroke_part(s, free, 1.).curve(z);
        // One link for the strokes left out and, where it replaces it, the
        // last leg, whatever number of moves that was queued as.
        self.report.certified_strokes += 1;
        self.report.certified_strokes -= (at - first) + usize::from(from < first);
        self.link(stock, link, self.onto_mm(), cancel)?;
        self.report.engagement_proved_strokes += self.pending.len() - from;
        self.pending.extend(rest);
        if !self.proven_without(stock, base.pending, from, &gone, cancel)? {
            self.pending.truncate(from);
            self.pending.extend(undo.0);
            self.report = undo.1;
        }
        Ok(true)
    }

    /// Whether the strokes queued from `changed` on are proven within the
    /// engagement limit as the queue stands now. Their proofs were made with
    /// the cutter going along `gone` before them: that cleared nothing, but a
    /// proof took it for cleared, so each stroke that comes near enough to
    /// have used it is proven again without it. Strokes queued since `from`
    /// are the premises, as in `prove`.
    fn proven_without(
        &mut self,
        stock: &Stock,
        from: usize,
        changed: usize,
        gone: &[Stroke],
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let tolerance = self.op.tolerance_mm;
        let corner = self.max_corner_engagement_deg.unwrap_or(180.);
        let limit = self.report.engagement_limit_deg.min(corner);
        let extent = |s: Stroke| -> Result<[Vec3; 2], String> {
            let bounds = s.curve(0.).prepare(tolerance)?.bounds();
            Ok([bounds.min, bounds.max])
        };
        let gone = gone
            .iter()
            .filter(|s| stroke_length(**s) > 0.)
            .map(|s| extent(*s))
            .collect::<Result<Vec<_>, String>>()?;
        let near = 2. * self.r + 64. * tolerance;
        let (mut scene, cursor) = self.committed_scene(stock, cancel)?;
        let committed = scene.mark();
        let mut proven = true;
        for i in from..self.pending.len() {
            let (curve, kind, _) = &self.pending[i];
            let kind = *kind;
            if !matches!(kind, MoveKind::Cut | MoveKind::Link | MoveKind::Lead)
                || curve.start()[2] != curve.end()[2]
            {
                continue;
            }
            let Some(s) = flat_stroke(curve) else {
                continue;
            };
            if i >= changed && kind != MoveKind::Lead {
                let [low, high] = extent(s)?;
                let reaches = gone
                    .iter()
                    .any(|[a, b]| (0..2).all(|k| low[k] <= b[k] + near && a[k] <= high[k] + near));
                let motion = self.link_motion(s);
                if reaches && !scene.leading_within(&motion, self.r, limit, cancel)? {
                    proven = false;
                    break;
                }
            }
            self.sweep_along(&mut scene, s)?;
        }
        scene.restore(committed);
        self.proof = Some((scene, cursor));
        Ok(proven)
    }

    /// A straight last leg from `a` to `front`, if there is one that meets
    /// no material on the way: its end and its samples.
    fn leg_to_front(&self, a: Point, front: Option<Point>) -> Option<(Point, Vec<Point>)> {
        let to = front?;
        let (samples, widest) = self.link_samples(a, to)?;
        (widest == 0.
            && self
                .guides
                .stroke_geometry_fits_radius(Stroke::line(a, to), self.r))
        .then_some((to, samples))
    }

    /// Queue the way to a pass that starts at `q` (`choose_approach`) and
    /// mark what it clears. Where `front`, a point closer to the material,
    /// can be reached instead by a stay-down link with nothing met on the way,
    /// its last leg goes straight there. Where the cutter comes down the pass
    /// starts at `q`, whether it plunges there or beside it: the entry options
    /// decide which, and they change no pass. What an error leaves queued is
    /// the caller's to roll back.
    fn queue_approach(
        &mut self,
        stock: &Stock,
        approach: &ApproachChoice,
        q: Point,
        front: Option<Point>,
        cancel: &impl CancelSignal,
    ) -> Result<Arrival, String> {
        let (r, z) = (self.r, self.z);
        let here = self.position;
        let mut arrival = Arrival {
            start: q,
            legs: vec![],
            last_leg: self.pending.len(),
            comes_down: matches!(approach, ApproachChoice::Vertical { .. }),
        };
        match approach {
            ApproachChoice::StayDown(link) => {
                let legs = link.waypoints.len();
                let last = match legs {
                    0 | 1 => [here[0], here[1]],
                    n => link.waypoints[n - 2],
                };
                let merged = if legs == 1 || (legs > 1 && link.widest == 0.) {
                    self.leg_to_front(last, front)
                } else {
                    None
                };
                let mut waypoints = link.waypoints.clone();
                let layer = self.layer.as_mut().unwrap();
                if let Some((to, samples)) = merged {
                    // The leg to `q` is not travelled: only the legs before
                    // it and the one that replaces it clear anything.
                    for p in link.samples[..link.prefix_samples].iter().chain(&samples) {
                        layer.cut(*p, r);
                    }
                    waypoints[legs - 1] = to;
                    arrival.start = to;
                } else {
                    for p in &link.samples {
                        layer.cut(*p, r);
                    }
                    self.report.max_estimated_engagement_mm =
                        self.report.max_estimated_engagement_mm.max(link.widest);
                }
                self.report.stay_down_links += 1;
                if legs > 1 {
                    self.report.routed_links += 1;
                }
                let mut at = [here[0], here[1]];
                for (i, w) in waypoints.into_iter().enumerate() {
                    self.report.certified_strokes += 1;
                    let leg = Stroke::line(at, w);
                    if at != w {
                        arrival.last_leg = self.pending.len();
                        arrival.legs.push(leg);
                    }
                    let onto = if i + 1 == legs { self.onto_mm() } else { 0. };
                    self.link(stock, leg, onto, cancel)?;
                    at = w;
                }
            }
            ApproachChoice::Vertical {
                descent: Some((p, proven_p, samples)),
                ..
            } => {
                // Plunge beside the entry, where the stock bounds let the
                // rapid come down, then feed across to it at depth.
                let p = *p;
                let above = self.travel(stock, here, p, *proven_p, z);
                self.line(above, [p[0], p[1], z], MoveKind::Plunge);
                let layer = self.layer.as_mut().unwrap();
                for s in samples {
                    layer.cut(*s, r);
                }
                self.report.certified_strokes += 1;
                arrival.last_leg = self.pending.len();
                arrival.legs.push(Stroke::line(p, q));
                self.link(stock, Stroke::line(p, q), self.onto_mm(), cancel)?;
                self.report.lifts += 1;
                self.report.stock_edge_entries += 1;
                self.report.offset_descents += 1;
            }
            ApproachChoice::Vertical {
                proven,
                descent: None,
            } => {
                let above = self.travel(stock, here, q, *proven, z);
                self.line(above, [q[0], q[1], z], MoveKind::Plunge);
                self.report.lifts += 1;
                self.report.stock_edge_entries += 1;
            }
        }
        Ok(arrival)
    }

    /// Everything a planned pass changes, to undo it: the queued strokes,
    /// the layer's fitted marks, the staged report, and the position the
    /// planner keeps. The position is restored with the rest, so a rolled
    /// back attempt cannot leave the planner at a point the surviving
    /// queue never reaches (the review of 67a7981: an attempt optimistically
    /// advances the position, and a later cancellation must not leave the
    /// resumed motion starting somewhere the tool is not).
    fn checkpoint(&mut self) -> PassMark {
        PassMark {
            pending: self.pending.len(),
            journal: self.layer.as_ref().unwrap().journal.len(),
            report: self.report.clone(),
            position: self.position,
            heading: self.heading,
            at_wall: self.at_wall,
        }
    }
    fn rollback(&mut self, mark: &PassMark) {
        self.pending.truncate(mark.pending);
        self.layer.as_mut().unwrap().undo(mark.journal);
        let replans = self.report.engagement_replans;
        self.report = mark.report.clone();
        self.report.engagement_replans = replans;
        self.position = mark.position;
        self.heading = mark.heading;
        self.at_wall = mark.at_wall;
    }

    /// Follow the front from `start`, emit its cuts and prove each of them
    /// within the engagement limit, with the strokes queued since `from` (the
    /// link or entry before them) as premises. A pass with an unproven stroke is
    /// planned again with a narrower steering width.
    ///
    /// Where none is proven down to half the width the pass has run into
    /// material that confines it, and what follows depends on the entry
    /// policy. Where it allows entry motion, the strokes are cut as that.
    /// Where it does not (`StockEdgeEntry(helix=None)`), a pass that has cut
    /// something ends before the stroke, all of it proven: a pass that has
    /// run into the narrowing mouth between two walls has often no proven
    /// way on, while one that starts beside what is left, from cleared
    /// stock, does. Only a start from which no stroke is proven at all
    /// refuses the level, and not for less material than one step of the
    /// narrowest pass takes (`PassOutcome::Sliver`).
    ///
    /// Unless the outcome is `Cut`, nothing of the pass is left queued.
    fn proven_pass(
        &mut self,
        stock: &Stock,
        start: Point,
        heading: f64,
        entry: PassEntry,
        from: usize,
        cancel: &impl CancelSignal,
    ) -> Result<PassOutcome, String> {
        let origin = self.checkpoint();
        let (mut start, mut heading, mut entry) = (start, heading, entry);
        let (mut narrow, mut chunk) = (1., PROOF_CHUNK);
        let mut kept: Vec<Point> = vec![];
        // Whether what is kept cleared any material: a pass that clears none
        // would be planned again from the same start for ever.
        let mut cleared = false;
        // The points of the last stroke kept, for the next to go on from.
        let mut tail: Vec<Point> = vec![];
        // Strokes queued before this index are premises only: what brought
        // the cutter to `start` is entry motion or proven by the caller.
        let mut proven = self.pending.len();
        loop {
            let mark = self.checkpoint();
            self.goes_on = cleared;
            // Every error below leaves the attempt: what follow, emit_cuts
            // and prove queued since the mark is undone first, so neither a
            // refusal nor a propagated proof or cancellation error can leave
            // an unproven stroke to drain on a later call (#309, the review
            // of 6163295).
            let (pts, cut, more) = self
                .follow(start, heading, entry, (narrow, chunk), cancel)
                .inspect_err(|_| self.rollback(&mark))?;
            if !cut {
                if cleared {
                    self.rollback(&mark);
                    return Ok(PassOutcome::Cut(kept));
                }
                self.rollback(&origin);
                return Ok(PassOutcome::Nothing);
            }
            let across = self
                .emit_across(stock, &tail, &pts, from, proven, cancel)
                .inspect_err(|_| self.rollback(&mark))?;
            let proved = if across.is_some() {
                None
            } else {
                self.emit_cuts(&pts).inspect_err(|_| self.rollback(&mark))?;
                self.prove(stock, from, proven, false, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
            };
            let Some((at, detail)) = proved else {
                tail = self.points_of_last(across.as_ref().unwrap_or(&pts));
                let (n, first) = (pts.len(), kept.is_empty());
                let (before, last) = (pts[n - 2], pts[n - 1]);
                kept.extend(pts.into_iter().skip(usize::from(!first)));
                cleared = true;
                if !more {
                    return Ok(PassOutcome::Cut(kept));
                }
                proven = self.pending.len();
                // The next stretch of the same pass, a step wider again
                // where an earlier stretch had to be narrowed.
                heading = metallic::atan2(last[1] - before[1], last[0] - before[0]);
                start = last;
                entry = PassEntry::Engaged;
                narrow = (narrow + 0.15).min(1.);
                chunk = (2 * chunk).min(PROOF_CHUNK);
                continue;
            };
            if narrow * RETRY_SCALE < 0.5 {
                if entry == PassEntry::Front {
                    self.rollback(&origin);
                    return Ok(PassOutcome::FrontUnproven);
                }
                // Confined material: no step width keeps a cutter pinned
                // between walls within the limit. It is entry motion, as the
                // helix that opened it is, where the entry policy allows one.
                if self.entry.policy() == EntryPolicy::StockEdge {
                    // The refusal leaves the attempt: nothing of it stays
                    // queued, so the stroke it names cannot be drained
                    // unproven on the next call (the review of 6163295).
                    self.rollback(&mark);
                    if cleared {
                        self.report.pass_ends_unproven += 1;
                        return Ok(PassOutcome::Cut(kept));
                    }
                    if let Some(left) = self.sliver_at(start) {
                        self.rollback(&origin);
                        return Ok(PassOutcome::Sliver(left));
                    }
                    self.corner_cap_refused = self.max_corner_engagement_deg.is_some();
                    return Err(format!(
                        "engagement_front: {detail}, even steered at half the declared width: \
                         the material there may be confined (a pocket barely wider than the \
                         cutter). StockEdgeEntry(helix=None) forbids cutting it as entry \
                         motion; allow a helical entry, use a smaller tool, or exclude the area"
                    ));
                }
                self.prove(stock, from, proven, true, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
                    .map_or(Ok(()), |(_, detail)| {
                        self.rollback(&mark);
                        Err(format!("engagement_front: {detail}"))
                    })?;
                if let Some((_, detail)) = self.unresolved_refusal() {
                    // The refusal leaves the attempt: nothing of it is
                    // queued, marked or reported, and the failure travels in
                    // the error (#309). A rejected attempt must not become an
                    // emittable queue on the next call.
                    self.rollback(&mark);
                    return Err(format!("engagement_front: {detail}"));
                }
                kept.extend(pts.into_iter().skip(usize::from(!kept.is_empty())));
                return Ok(PassOutcome::Cut(kept));
            }
            // Keep the part of the pass before the unproven stroke (its
            // strokes are proven) and steer narrower from there on.
            narrow *= RETRY_SCALE;
            chunk = RETRY_CHUNK;
            self.rollback(&mark);
            self.report.engagement_replans += 1;
            let split = pts.iter().position(|p| *p == at).unwrap_or(0);
            if split >= 2 {
                let prefix = &pts[..=split];
                let layer = self.layer.as_mut().unwrap();
                for p in &prefix[1..] {
                    cleared |= layer.cut(*p, self.r) > 0;
                }
                self.emit_cuts(prefix)?;
                tail = self.points_of_last(prefix);
                let before = prefix[split - 1];
                heading = metallic::atan2(at[1] - before[1], at[0] - before[0]);
                start = at;
                entry = PassEntry::Engaged;
                kept.extend(prefix.iter().copied().skip(usize::from(!kept.is_empty())));
            }
        }
    }

    /// The points of the last queued stroke, which `pts` end with, if it is a
    /// cut; otherwise none.
    fn points_of_last(&self, pts: &[Point]) -> Vec<Point> {
        let Some((curve, MoveKind::Cut, _)) = self.pending.back() else {
            return vec![];
        };
        let start = curve.start();
        pts.iter()
            .rposition(|p| *p == [start[0], start[1]])
            .map_or(vec![], |i| pts[i..].to_vec())
    }

    /// Queue the cuts of a stretch (`pts`) with its first stroke fitted from
    /// the start of the last one queued, whose points are `tail`.
    ///
    /// A pass is planned a stretch at a time, four steps where it had to be
    /// narrowed, and the end of a stretch is no place for a stroke to end: a
    /// smooth pass came out as a string of short arcs. Where one stroke fits
    /// on across the joint, and it and the rest are proven like any other,
    /// it takes the place of the last. Returns the points the strokes are
    /// fitted to then, and otherwise `None`, with the queue as it was: a
    /// longer stroke whose own proof is not bounded is never queued.
    fn emit_across(
        &mut self,
        stock: &Stock,
        tail: &[Point],
        pts: &[Point],
        from: usize,
        proven: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<Point>>, String> {
        let Some(last) = self.pending.len().checked_sub(1).filter(|&i| i >= from) else {
            return Ok(None);
        };
        let [head @ .., joint] = tail else {
            return Ok(None);
        };
        if head.is_empty() || pts.first() != Some(joint) {
            return Ok(None);
        }
        let report = self.report.clone();
        let held = self.pending.pop_back().unwrap();
        let mut points = head.to_vec();
        points.extend_from_slice(pts);
        let across = self.emit_cuts(&points).and_then(|()| {
            let goes_on = self.pending.get(last).is_some_and(|(curve, _, _)| {
                let end = curve.end();
                !tail.contains(&[end[0], end[1]])
            });
            Ok(goes_on
                && self
                    .prove(stock, from, proven.min(last), false, cancel)?
                    .is_none())
        });
        if matches!(across, Ok(true)) {
            // The stroke that is gone was counted when it was queued.
            self.report.certified_strokes -= 1;
            if matches!(held.0, Curve::Arc { .. }) {
                self.report.arcs -= 1;
            }
            if last < proven {
                self.report.engagement_proved_strokes -= 1;
            }
            return Ok(Some(points));
        }
        self.pending.truncate(last);
        self.pending.push_back(held);
        self.report = report;
        // The strokes tried are not queued, so nor are their proofs kept.
        self.proof_memo.strokes.truncate(last - from);
        self.proof_memo.sweeps.truncate(last - from);
        across.map(|_| None)
    }

    /// Where and how much, if the reachable material the first step of a pass
    /// from `p` could meet is less than one step of the narrowest pass takes
    /// (half the steering width, `follow`'s step at it). A start stands up to
    /// two cells off the material (`upstream`), then steps: within that reach
    /// a flat front of any depth holds more, so this is met only by what is
    /// left at the end of a clearing.
    fn sliver_at(&mut self, p: Point) -> Option<String> {
        let layer = self.layer.as_ref().unwrap();
        let c = layer.g.c;
        // Less what the grid may read too much of.
        let w = 0.5 * (self.width - (0.5 + FIT_FRACTION) * c).max(0.5 * self.width);
        let step = (0.15 * self.r).min(0.6 * w).max(2. * c);
        layer.gather(p, self.r + 2. * c + step, &mut self.scratch);
        let left = self.scratch.len() as f64 * c * c;
        (left < w * step).then(|| {
            format!(
                "{left:.3} mm2 of material within the cutter's reach from ({:.3}, {:.3}) at Z{:.3} \
                 is left: less than one step of the narrowest pass takes, and no cut into it is \
                 proven within the engagement limit",
                p[0], p[1], self.z
            )
        })
    }

    /// Prove the contact angle of every cutting and stay-down link stroke
    /// queued since `from` against the committed cleared sweeps and the
    /// strokes queued before it. The proof is exact
    /// (`EngagementScene::check_leading`) and shares nothing with the
    /// steering grid. Returns where the first unproven stroke starts and
    /// what was not proven, or `None`. With
    /// `confined`, an unproven stroke whose bound the wider query proves
    /// past the limit becomes an entry move at the entry feed (see
    /// `EngagementFrontReport::confined_strokes`) and nothing is returned;
    /// one whose wider query remains unresolved (`Work`, `Depth` or
    /// `Resolution`) is left as it was queued, recorded in `unresolved`, and
    /// the caller refuses (`unresolved_refusal`). Strokes before
    /// `unproven_from` were proven by an earlier call and are premises only.
    fn prove(
        &mut self,
        stock: &Stock,
        from: usize,
        unproven_from: usize,
        confined: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Point, String)>, String> {
        let tolerance = self.op.tolerance_mm;
        // Each call classifies afresh; the previous call's unresolved stroke,
        // if its caller refused, is gone with the plan.
        self.unresolved = None;
        let (mut scene, mut cursor) = match self.proof.take() {
            Some(held) => held,
            None => (
                EngagementScene::new_with_cancel(stock.spec().clone(), vec![], cancel)?,
                ClearanceCursor::default(),
            ),
        };
        let (rebuild, sweeps) = stock.committed_clearance_since(&mut cursor, tolerance, cancel)?;
        // Recorded proofs stand only for the same committed sweeps and the
        // same first queued stroke.
        if rebuild || !sweeps.is_empty() || self.proof_memo.from != from {
            self.proof_memo = ProofMemo {
                from,
                ..Default::default()
            };
        }
        // Whether the queue has repeated the record so far.
        let mut recorded = true;
        if rebuild {
            scene = EngagementScene::new_with_cancel(stock.spec().clone(), sweeps, cancel)?;
        } else {
            for sweep in sweeps {
                scene.append(sweep)?;
            }
        }
        let mark = scene.mark();
        let corner_limit = self.max_corner_engagement_deg.unwrap_or(180.);
        let limit = self.report.engagement_limit_deg.min(corner_limit);
        let mut failed = None;
        let (mut proved, mut upper) = (0, 0f64);
        let entry_feed = self.entry.feed_mm_min().unwrap_or(self.op.plunge_mm_min);
        // `halved[i]`: stroke `from + i` continues the straight stroke before
        // it, which the proof halved.
        let mut halved = vec![false; self.pending.len().saturating_sub(from)];
        let mut next = from;
        while next < self.pending.len() {
            let index = next;
            next += 1;
            let (curve, kind) = (self.pending[index].0.clone(), self.pending[index].1);
            // This stroke's recorded proof, if the queue still repeats the
            // record; otherwise the record ends here and is written anew.
            let slot = index - from;
            let known = match self.proof_memo.strokes.get(slot) {
                Some((c, k, result)) if recorded && same_curve(c, &curve) && *k == kind => {
                    result.clone()
                }
                _ => {
                    recorded = false;
                    if !confined {
                        self.proof_memo.strokes.truncate(slot);
                        self.proof_memo.strokes.push((curve.clone(), kind, None));
                        self.proof_memo.sweeps.truncate(slot);
                        self.proof_memo.sweeps.resize(slot + 1, None);
                    }
                    None
                }
            };
            let flat = curve.start()[2] == curve.end()[2]
                && matches!(
                    curve,
                    Curve::Line { .. }
                        | Curve::Arc {
                            plane: crate::motion::Plane::Xy,
                            ..
                        }
                );
            if !flat || kind.is_rapid() {
                continue;
            }
            // A premise only, and what it clears is known.
            if recorded
                && index < unproven_from
                && let Some(Some(sweep)) = self.proof_memo.sweeps.get(slot)
            {
                scene.append(sweep.clone())?;
                continue;
            }
            let motion = Motion {
                id: 0,
                operation: self.op.id.clone(),
                tool: self.op.tool.clone(),
                feed_mm_min: Some(self.op.feed_mm_min),
                kind,
                curve: curve.clone(),
                axis: Default::default(),
            };
            if index >= unproven_from && matches!(kind, MoveKind::Cut | MoveKind::Link) {
                let check = || {
                    #[cfg(test)]
                    if let Some((reason, _)) = tests::review_reasons(&motion) {
                        return Ok(tests::forced_report(reason));
                    }
                    scene.check_leading(
                        &motion,
                        self.r,
                        limit,
                        EngagementOptions::default(),
                        cancel,
                    )
                };
                let proof = match known {
                    Some(result) => {
                        #[cfg(test)]
                        {
                            shortcut_taken(0);
                            let again = check()?;
                            assert_eq!(result, again, "recorded proof of {curve:?}");
                        }
                        result
                    }
                    None => {
                        let result = check()?;
                        if !confined {
                            self.proof_memo.strokes[slot].2 = Some(result.clone());
                        }
                        result
                    }
                };
                // An unproven straight stroke is halved until the unproven
                // part is no longer than an eighth of the cutter radius, so only the
                // stretch that is not proven becomes entry motion.
                if matches!(proof.status, EngagementStatus::Unresolved)
                    && confined
                    && let Curve::Line { start, end } = curve
                    && (end[0] - start[0]).hypot(end[1] - start[1]) > self.r / 8.
                {
                    let middle = [(start[0] + end[0]) / 2., (start[1] + end[1]) / 2., start[2]];
                    let feed = self.pending[index].2;
                    self.pending[index].0 = Curve::Line { start, end: middle };
                    self.pending
                        .insert(index + 1, (Curve::Line { start: middle, end }, kind, feed));
                    halved.insert(index + 1 - from, true);
                    next = index;
                    // The queue no longer repeats the record.
                    recorded = false;
                    continue;
                }
                if matches!(proof.status, EngagementStatus::Unresolved) && confined {
                    // The confined retry (#309): only what the wider query
                    // proves classifies the stroke. A second unresolved
                    // result establishes neither a confined bound nor a
                    // safe cut.
                    let bound = {
                        let bound = scene.check_leading(
                            &motion,
                            self.r,
                            corner_limit,
                            EngagementOptions::default(),
                            cancel,
                        )?;
                        #[cfg(test)]
                        let bound = if let Some((_, reason)) = tests::review_reasons(&motion) {
                            tests::forced_report_over(reason, bound)
                        } else {
                            bound
                        };
                        bound
                    };
                    if self.max_corner_engagement_deg.is_some()
                        && (bound.status != EngagementStatus::Bounded
                            || bound.upper_angle_deg > corner_limit)
                    {
                        self.corner_cap_refused = true;
                        let a = curve.start();
                        failed = Some((
                            [a[0], a[1]],
                            format!(
                                "the stroke from ({:.3}, {:.3}) at Z{:.3} is not proven within max_corner_engagement_deg {corner_limit:.2} ({}); open the corner with a prior operation or use a smaller cutter",
                                a[0],
                                a[1],
                                a[2],
                                reason_text(bound.reason)
                            ),
                        ));
                        break;
                    }
                    match confine(&bound, limit) {
                        Confine::Proven(angle) => {
                            proved += 1;
                            upper = upper.max(angle);
                        }
                        Confine::Entry(angle) => {
                            self.pending[index].1 = MoveKind::Lead;
                            self.pending[index].2 = Some(entry_feed);
                            self.report.confined_strokes += 1;
                            self.report.confined_stroke_mm += curve.prepare(tolerance)?.length_mm();
                            self.report.confined_max_engagement_deg =
                                self.report.confined_max_engagement_deg.max(angle);
                        }
                        Confine::Unproven => {
                            // Even the wider query stopped without a bound:
                            // nothing establishes a contact angle, so
                            // nothing authorizes cutting the stroke or
                            // entering it as entry motion, whatever stopped
                            // the query (#309). The stroke stays as it was
                            // queued, the outcome (both queries' reports,
                            // counters included) is kept for the retry, and
                            // the level is refused.
                            if self.unresolved.is_none() {
                                self.report.diagnostics.push(format!(
                                    "the stroke from ({:.3}, {:.3}) onwards at Z{:.3} has no \
                                     proven contact bound: the query within the limit stopped \
                                     ({}; nodes {}, support tests {}, index visits {}, depth {}) \
                                     and the wider query within 180 degrees stopped too ({}; \
                                     nodes {}, support tests {}, index visits {}, depth {}), so \
                                     the level is refused rather than cutting the stroke as \
                                     entry motion",
                                    curve.start()[0],
                                    curve.start()[1],
                                    curve.start()[2],
                                    reason_text(proof.reason),
                                    proof.nodes,
                                    proof.support_tests,
                                    proof.index_visits,
                                    proof.maximum_depth,
                                    reason_text(bound.reason),
                                    bound.nodes,
                                    bound.support_tests,
                                    bound.index_visits,
                                    bound.maximum_depth,
                                ));
                                self.unresolved = Some(UnresolvedStroke {
                                    at: curve.start(),
                                    limit: proof.clone(),
                                    wider: bound,
                                });
                            }
                            break;
                        }
                    }
                } else if matches!(proof.status, EngagementStatus::Unresolved) {
                    let (a, b) = (curve.start(), curve.end());
                    failed = Some((
                        [a[0], a[1]],
                        format!(
                            "the contact angle of the stroke from ({:.3}, {:.3}) to ({:.3}, {:.3}) at Z{:.3} \
                             is not proven within {limit:.2} degrees ({}; max_radial_engagement_mm {})",
                            a[0],
                            a[1],
                            b[0],
                            b[1],
                            a[2],
                            reason_text(proof.reason),
                            self.width
                        ),
                    ));
                    break;
                }
                if matches!(proof.status, EngagementStatus::Bounded) {
                    proved += 1;
                    upper = upper.max(proof.upper_angle_deg);
                }
            }
            let sweep = ClearedSweep::from_motion(&motion, self.r, tolerance)?;
            if !confined && let Some(held) = self.proof_memo.sweeps.get_mut(slot) {
                *held = Some(sweep.clone());
            }
            scene.append(sweep)?;
        }
        // Halves that ended up the same kind of move are one block again.
        for index in (from + 1..self.pending.len()).rev() {
            let (before, after) = (&self.pending[index - 1], &self.pending[index]);
            if halved[index - from] && before.1 == after.1 && before.2 == after.2 {
                let end = after.0.end();
                if let Curve::Line { start, .. } = before.0 {
                    self.pending[index - 1].0 = Curve::Line { start, end };
                    self.pending.remove(index);
                    if self.pending[index - 1].1 == MoveKind::Lead {
                        self.report.confined_strokes -= 1;
                    }
                }
            }
        }
        if confined {
            // Confined strokes were changed in the queue; nothing recorded
            // for this pass is used again.
            self.proof_memo.strokes.clear();
            self.proof_memo.sweeps.clear();
        }
        // Planned strokes are premises only until the stock commits them.
        scene.restore(mark);
        self.proof = Some((scene, cursor));
        if failed.is_none() {
            self.report.engagement_proved_strokes += proved;
            if upper > self.report.proven_max_engagement_deg {
                self.report.proven_max_engagement_deg = upper;
                self.report.proven_max_engagement_mm = self.r * (1. - upper.to_radians().cos());
            }
        }
        Ok(failed)
    }

    /// The refusal for a stroke the confined retry left unresolved, if the
    /// last `prove` recorded one (#309): where the stroke starts, why each
    /// query stopped, and the work counters both carried.
    fn unresolved_refusal(&self) -> Option<([f64; 3], String)> {
        let u = self.unresolved.as_ref()?;
        let (limit, wider) = (&u.limit, &u.wider);
        Some((
            u.at,
            format!(
                "the contact angle of the stroke from ({:.3}, {:.3}) onwards at Z{:.3} is not proven: \
                 the query within the limit stopped ({}; nodes {}, support tests {}, index visits {}, \
                 depth {}) and the wider query within 180 degrees stopped too ({}; nodes {}, support \
                 tests {}, index visits {}, depth {}), so the stroke is left as it was queued and the \
                 level is refused rather than cutting it as entry motion (#309)",
                u.at[0],
                u.at[1],
                u.at[2],
                reason_text(limit.reason),
                limit.nodes,
                limit.support_tests,
                limit.index_visits,
                limit.maximum_depth,
                reason_text(wider.reason),
                wider.nodes,
                wider.support_tests,
                wider.index_visits,
                wider.maximum_depth,
            ),
        ))
    }

    /// Mark the steering grid's material cleared along the queued Cut and
    /// Lead strokes from `from` on: a committed wall pass cuts beside the
    /// walls, where no pass's steps ever marked, and the residual report
    /// reads this grid (#311). Like a pass's own marks this is a plan-time
    /// estimate for the report — cells whose centre the cutter's sweep
    /// certainly covers — and the exact engagement proof is untouched.
    fn mark_pending_cuts(&mut self, from: usize, cancel: &impl CancelSignal) -> Result<(), String> {
        let curves: Vec<Curve> = self
            .pending
            .iter()
            .skip(from)
            .filter(|(_, kind, _)| matches!(kind, MoveKind::Cut | MoveKind::Lead))
            .map(|(curve, _, _)| curve.clone())
            .collect();
        self.mark_along(&curves, cancel)
    }

    /// Mark the steering grid cleared along `curves`, half a cell at a time:
    /// cells whose centre the cutter's sweep covers.
    fn mark_along(&mut self, curves: &[Curve], cancel: &impl CancelSignal) -> Result<(), String> {
        let (tolerance, r) = (self.op.tolerance_mm, self.r);
        let layer = self.layer.as_mut().unwrap();
        let c = layer.g.c;
        let mut steps_done = 0usize;
        for curve in curves {
            let Ok(path) = curve.prepare(tolerance) else {
                continue;
            };
            let steps = (path.length_mm() / (0.5 * c)).ceil().max(1.) as usize;
            for i in 0..=steps {
                if steps_done.is_multiple_of(4096) && cancel.is_cancelled() {
                    return Err("engagement_front planning cancelled".into());
                }
                steps_done += 1;
                if let Ok(q) = path.position(i as f64 / steps as f64) {
                    layer.cut([q[0], q[1]], r);
                }
            }
        }
        Ok(())
    }

    /// The passes along the walls, after the level's own. Whether they are
    /// planned: where one cannot be while the passes left a skin for it, that
    /// skin is given back to them, and the walls come after it is cleared.
    ///
    /// All or nothing: a phase that stops part-way (a cancellation, a
    /// refusal) leaves nothing queued or marked, so asking again plans every
    /// wall again rather than finishing the level without some.
    fn wall_phase(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<bool, String> {
        self.layer.as_mut().unwrap().journal.clear();
        let mark = self.checkpoint();
        let skipped = self.report.wall_passes_skipped;
        let planned = if self.wall_runs {
            self.plan_wall_runs(stock, cancel)
        } else {
            self.plan_walls(stock, cancel)
        };
        let refused = planned.is_err() || self.report.wall_passes_skipped > skipped;
        let cancelled = planned.is_err() && cancel.is_cancelled();
        if refused && !cancelled && !self.layer.as_ref().unwrap().skin.is_empty() {
            self.rollback(&mark);
            self.corner_cap_refused = false;
            self.layer.as_mut().unwrap().take_back_skin();
            return Ok(false);
        }
        planned.inspect_err(|_| self.rollback(&mark))?;
        Ok(true)
    }

    /// One pass along every wall loop of the region (`with_wall_pass`).
    ///
    /// The loops are the pocket guides' own boundary strokes: the exact
    /// offset of the region by the cutter radius and the radial allowance.
    /// Each is entered on a quarter-arc lead-in from a few grid cells
    /// inside it, reached as a pass's start is (`wall_entry`). Every stroke
    /// is certified against the region and proven within the engagement
    /// limit like any other; in an inside corner, where the skin is as
    /// thick as the corner is deep, an unproven stroke is entry motion (see
    /// `confined_strokes`).
    fn plan_walls(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<(), String> {
        for wall in self.wall_loops() {
            if cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            self.wall_loop(&wall, stock, cancel)?;
        }
        Ok(())
    }

    /// The closed loops of the guides' boundary strokes: the exact offset
    /// of the region by the cutter radius and the radial allowance.
    fn wall_loops(&self) -> Vec<Vec<Stroke>> {
        let first = self.guides.report().raster_strokes;
        let mut loops: Vec<Vec<Stroke>> = vec![];
        for &s in &self.guides.guide_strokes()[first..] {
            match loops.last_mut() {
                Some(l) if l.last().is_some_and(|p| p.b == s.a) => l.push(s),
                _ => loops.push(vec![s]),
            }
        }
        loops.retain(|wall| wall.first().map(|s| s.a) == wall.last().map(|s| s.b));
        if !self.climb {
            for wall in &mut loops {
                wall.reverse();
                for s in wall.iter_mut() {
                    *s = Stroke {
                        a: s.b,
                        b: s.a,
                        arc: s.arc.map(|(c, sweep)| (c, -sweep)),
                    };
                }
            }
        }
        loops
    }

    /// One pass round a whole wall loop (see `plan_walls`).
    fn wall_loop(
        &mut self,
        wall: &[Stroke],
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let z = self.z;
        {
            // A start: the middle of a wall stroke (longest first: a corner's
            // start would sit against the next wall's skin), with a
            // proven-clear point a few cells inside it.
            let middle = |s: Stroke| -> Point {
                match s.arc {
                    Some((centre, sweep)) => {
                        let radius = (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]);
                        let angle = (s.a[1] - centre[1]).atan2(s.a[0] - centre[0]) + sweep / 2.;
                        [
                            centre[0] + radius * angle.cos(),
                            centre[1] + radius * angle.sin(),
                        ]
                    }
                    None => [(s.a[0] + s.b[0]) / 2., (s.a[1] + s.b[1]) / 2.],
                }
            };
            let halves = |s: Stroke| -> (Stroke, Stroke) {
                let m = middle(s);
                let arc = s.arc.map(|(centre, sweep)| (centre, sweep / 2.));
                (Stroke { a: s.a, b: m, arc }, Stroke { a: m, b: s.b, arc })
            };
            let span = |s: &Stroke| match s.arc {
                Some((centre, sweep)) => {
                    (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]) * sweep.abs()
                }
                None => (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]),
            };
            let mut order: Vec<usize> = (0..wall.len()).collect();
            order.sort_by(|a, b| span(&wall[*b]).total_cmp(&span(&wall[*a])).then(a.cmp(b)));
            let mark = self.checkpoint();
            let from = self.pending.len();
            let mut entry = None;
            for k in order {
                let (first, second) = halves(wall[k]);
                if self
                    .wall_entry(second, stock, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
                {
                    entry = Some((k, first, second));
                    break;
                }
            }
            let Some((k, first, second)) = entry else {
                if self.max_corner_engagement_deg.is_some() {
                    self.rollback(&mark);
                    self.corner_cap_refused = true;
                    return Err(
                        "engagement_front: no proven wall approach for max_corner_engagement_deg"
                            .into(),
                    );
                }
                self.report.wall_passes_skipped += 1;
                return Ok(());
            };
            let round = std::iter::once(second)
                .chain((1..wall.len()).map(|i| wall[(k + i) % wall.len()]))
                .chain(std::iter::once(first));
            for s in round {
                self.certify(s).inspect_err(|_| self.rollback(&mark))?;
                if s.arc.is_some() {
                    self.report.arcs += 1;
                }
                self.queue(s.curve(z), MoveKind::Cut, None);
            }
            if self
                .prove(stock, from, from, false, cancel)
                .inspect_err(|_| self.rollback(&mark))?
                .is_some()
            {
                if self.entry.policy() == EntryPolicy::StockEdge {
                    self.rollback(&mark);
                    if self.max_corner_engagement_deg.is_some() {
                        self.corner_cap_refused = true;
                        return Err("engagement_front: wall pass outside steering limit with StockEdgeEntry and max_corner_engagement_deg".into());
                    }
                    self.report.wall_passes_skipped += 1;
                    #[cfg(test)]
                    tests::REVIEW_ROLLBACKS.with(|c| c.set(c.get() + 1));
                    return Ok(());
                }
                self.prove(stock, from, from, true, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
                    .map_or(Ok(()), |(_, detail)| {
                        self.rollback(&mark);
                        Err(format!("engagement_front: {detail}"))
                    })?;
                if let Some((_, detail)) = self.unresolved_refusal() {
                    // Roll the attempt back: the refused strokes must not
                    // wait in the queue for the next call to emit (#309).
                    self.rollback(&mark);
                    return Err(format!("engagement_front: {detail}"));
                }
            }
            self.smooth_way(stock, &mark, &[], cancel)
                .and_then(|()| self.mark_pending_cuts(from, cancel))
                .inspect_err(|_| self.rollback(&mark))?;
            self.stand();
            self.report.wall_passes += 1;
        }
        Ok(())
    }

    /// Queue the way onto a wall pass that starts with `onto`: to the start
    /// of a quarter-arc lead-in tangent to it, as a contour pass is entered
    /// (the skin comes into the cut gradually and stays ahead of the
    /// cutter), then the arc. Whether a way was found; nothing is queued
    /// otherwise.
    ///
    /// The arc starts a few grid cells off the wall, at a centre the front
    /// itself may stand on, so it is reached as a pass's start is
    /// (`wall_approach`).
    fn wall_entry(
        &mut self,
        onto: Stroke,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let lead = 4. * self.layer.as_ref().unwrap().g.c;
        let t = onto.tangent(false);
        for side in [1., -1.] {
            let centre = [
                onto.a[0] - side * lead * t[1],
                onto.a[1] + side * lead * t[0],
            ];
            let q = [centre[0] - lead * t[0], centre[1] - lead * t[1]];
            let arc = Stroke {
                a: q,
                b: onto.a,
                arc: Some((centre, side * std::f64::consts::FRAC_PI_2)),
            };
            if !self.guides.stroke_geometry_fits_radius(arc, self.r) {
                continue;
            }
            // From the arc's centre to the wall.
            let toward = [side * t[1], -side * t[0]];
            if self.wall_approach(stock, q, toward, cancel)? {
                self.certify(arc)?;
                self.report.arcs += 1;
                self.queue(arc.curve(self.z), MoveKind::Cut, None);
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Queue the way from where the cutter is to `q` at this level, as a
    /// pass's start is reached (`plan_pass`): a stay-down link through
    /// cleared stock when the cutter is at the level and one is found;
    /// otherwise a vertical entry, if the committed sweeps prove the whole
    /// column at `q` clear, coming down a few stock cells back from the
    /// wall (opposite `toward`) where the rapid can come lower
    /// (`offset_descent`). Whether a way was found.
    fn wall_approach(
        &mut self,
        stock: &Stock,
        q: Point,
        toward: Point,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let (z, r) = (self.z, self.r);
        let here = self.position;
        let Some(approach) = self.choose_approach(stock, here, q, toward, None, cancel)? else {
            return Ok(false);
        };
        match approach {
            ApproachChoice::StayDown(link) => {
                let layer = self.layer.as_mut().unwrap();
                for p in link.samples {
                    layer.cut(p, r);
                }
                self.report.max_estimated_engagement_mm =
                    self.report.max_estimated_engagement_mm.max(link.widest);
                self.report.stay_down_links += 1;
                if link.waypoints.len() > 1 {
                    self.report.routed_links += 1;
                }
                let mut at = [here[0], here[1]];
                let legs = link.waypoints.len();
                for (i, w) in link.waypoints.into_iter().enumerate() {
                    self.report.certified_strokes += 1;
                    let onto = if i + 1 == legs { self.onto_mm() } else { 0. };
                    self.link(stock, Stroke::line(at, w), onto, cancel)?;
                    at = w;
                }
                Ok(true)
            }
            ApproachChoice::Vertical {
                descent: Some((p, proven_p, samples)),
                ..
            } => {
                let above = self.travel(stock, here, p, proven_p, z);
                self.line(above, [p[0], p[1], z], MoveKind::Plunge);
                let layer = self.layer.as_mut().unwrap();
                for s in samples {
                    layer.cut(s, r);
                }
                self.report.certified_strokes += 1;
                self.link(stock, Stroke::line(p, q), self.onto_mm(), cancel)?;
                self.report.offset_descents += 1;
                self.report.lifts += 1;
                Ok(true)
            }
            ApproachChoice::Vertical {
                proven,
                descent: None,
            } => {
                let above = self.travel(stock, here, q, proven, z);
                self.line(above, [q[0], q[1], z], MoveKind::Plunge);
                self.report.lifts += 1;
                Ok(true)
            }
        }
    }

    /// The committed cleared sweeps as the scene the proofs are made in,
    /// brought up to the stock's last commit (as `prove` brings it).
    fn committed_scene(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(EngagementScene, ClearanceCursor), String> {
        let (mut scene, mut cursor) = match self.proof.take() {
            Some(held) => held,
            None => (
                EngagementScene::new_with_cancel(stock.spec().clone(), vec![], cancel)?,
                ClearanceCursor::default(),
            ),
        };
        let (rebuild, sweeps) =
            stock.committed_clearance_since(&mut cursor, self.op.tolerance_mm, cancel)?;
        if rebuild || !sweeps.is_empty() {
            // Recorded proofs stood for the sweeps before these.
            self.proof_memo = ProofMemo::default();
        }
        if rebuild {
            scene = EngagementScene::new_with_cancel(stock.spec().clone(), sweeps, cancel)?;
        } else {
            for sweep in sweeps {
                scene.append(sweep)?;
            }
        }
        Ok((scene, cursor))
    }

    /// Cut along the walls where material stands beside them
    /// (`with_wall_runs`), after the level's passes are committed.
    ///
    /// The wall loops are those of `plan_walls`. Each is taken in pieces no
    /// longer than the cutter is wide, and a piece the committed sweeps
    /// prove clear cuts nothing (`wall_piece_is_clear`). The other pieces
    /// are joined into runs. Two runs are joined across the air between
    /// them when feeding through it takes no longer than the feed-rate
    /// descent of a new entry would (feed x (feed height - Z) / plunge
    /// feed); a loop with no longer gap than that is cut whole, as a
    /// pocket's is.
    ///
    /// A run is entered like a whole loop, on a quarter-arc lead-in reached
    /// as a pass's start is (`wall_entry`); where no arc fits or is
    /// reached it starts on the loop, in the air before the run, at a point
    /// whose column the committed cuts prove clear. Runs are taken nearest
    /// first. Every stroke is certified and proven like any other (an
    /// unproven one is entry motion where the entry policy allows, as in
    /// `plan_walls`).
    fn plan_wall_runs(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<(), String> {
        enum Wall {
            Whole(Vec<Stroke>),
            Run {
                before: Stroke,
                strokes: Vec<Stroke>,
            },
        }
        let z = self.z;
        let longest = 2. * self.r;
        let bridge = self.op.feed_mm_min * (self.heights.feed - z).max(0.) / self.op.plunge_mm_min;
        let loops = self.wall_loops();
        if loops.is_empty() {
            return Ok(());
        }
        let (scene, cursor) = self.committed_scene(stock, cancel)?;
        let mut walls: Vec<Wall> = vec![];
        let mut failed = None;
        'loops: for wall in loops {
            let pieces: Vec<Stroke> = wall
                .iter()
                .flat_map(|&s| {
                    let n = ((stroke_length(s) / longest).ceil() as usize).max(1);
                    (0..n).map(move |i| {
                        stroke_part(s, i as f64 / n as f64, (i + 1) as f64 / n as f64)
                    })
                })
                .filter(|s| stroke_length(*s) > 0.)
                .collect();
            let mut cuts = Vec::with_capacity(pieces.len());
            for s in &pieces {
                if cancel.is_cancelled() {
                    failed = Some("engagement_front planning cancelled".to_string());
                    break 'loops;
                }
                match wall_piece_is_clear(&scene, *s, z, self.r, self.op.tolerance_mm, cancel) {
                    Ok(clear) => cuts.push(!clear),
                    Err(e) => {
                        failed = Some(e);
                        break 'loops;
                    }
                }
            }
            let n = pieces.len();
            if !cuts.contains(&true) {
                continue;
            }
            // Air gaps: (first piece, pieces, length), round the loop.
            let mut gaps: Vec<(usize, usize, f64)> = vec![];
            for i in 0..n {
                if !cuts[i] && cuts[(i + n - 1) % n] {
                    let mut count = 0;
                    let mut length = 0.;
                    while !cuts[(i + count) % n] {
                        length += stroke_length(pieces[(i + count) % n]);
                        count += 1;
                    }
                    gaps.push((i, count, length));
                }
            }
            gaps.retain(|gap| gap.2 > bridge);
            if gaps.is_empty() {
                walls.push(Wall::Whole(wall));
                continue;
            }
            for (g, &(first, count, _)) in gaps.iter().enumerate() {
                // The run after this gap ends where the next gap starts.
                let start = (first + count) % n;
                let end = gaps[(g + 1) % gaps.len()].0;
                let length = (end + n - start) % n;
                walls.push(Wall::Run {
                    before: pieces[(start + n - 1) % n],
                    strokes: (0..length).map(|i| pieces[(start + i) % n]).collect(),
                });
            }
        }
        self.proof = Some((scene, cursor));
        if let Some(e) = failed {
            return Err(e);
        }
        if !walls.is_empty() && self.step_off_wall(stock, cancel)? {
            self.stand();
        }
        while !walls.is_empty() {
            if cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let here = self.position;
            let distance = |w: &Wall| {
                let p = match w {
                    Wall::Whole(strokes) => strokes[0].a,
                    Wall::Run { strokes, .. } => strokes[0].a,
                };
                (p[0] - here[0]).hypot(p[1] - here[1])
            };
            let mut nearest = 0;
            for i in 1..walls.len() {
                if distance(&walls[i]) < distance(&walls[nearest]) {
                    nearest = i;
                }
            }
            let (before, strokes) = match walls.remove(nearest) {
                Wall::Whole(wall) => {
                    #[cfg(test)]
                    tests::REVIEW_WALL_LOOPS.with(|c| c.set(c.get() + 1));
                    self.wall_loop(&wall, stock, cancel)?;
                    continue;
                }
                Wall::Run { before, strokes } => {
                    #[cfg(test)]
                    tests::REVIEW_WALL_RUNS.with(|c| c.set(c.get() + 1));
                    (before, strokes)
                }
            };
            let mark = self.checkpoint();
            let from = self.pending.len();
            let mut entered = self
                .wall_entry(strokes[0], stock, cancel)
                .inspect_err(|_| self.rollback(&mark))?;
            if !entered {
                // No lead-in arc fits or is reached: start on the loop, in
                // the air before the run, at the nearest point whose column
                // is proven clear.
                for back in [0.25, 0.5, 0.75, 1.] {
                    let lead = stroke_part(before, 1. - back, 1.);
                    let q = lead.a;
                    let (height, _) = self
                        .guides
                        .cleared_entry_start(q, 0., z, Some(stock), cancel)
                        .inspect_err(|_| self.rollback(&mark))?;
                    if height - z > crate::entry::skin(self.op.tolerance_mm) {
                        continue;
                    }
                    let proven = self.proven(stock, height, q);
                    let above = self.travel(stock, here, q, proven, z);
                    self.line(above, [q[0], q[1], z], MoveKind::Plunge);
                    self.report.lifts += 1;
                    self.certify(lead).inspect_err(|_| self.rollback(&mark))?;
                    if lead.arc.is_some() {
                        self.report.arcs += 1;
                    }
                    self.queue(lead.curve(z), MoveKind::Cut, None);
                    entered = true;
                    break;
                }
            }
            if !entered {
                self.report.wall_passes_skipped += 1;
                continue;
            }
            for &s in &strokes {
                self.certify(s).inspect_err(|_| self.rollback(&mark))?;
                if s.arc.is_some() {
                    self.report.arcs += 1;
                }
                self.queue(s.curve(z), MoveKind::Cut, None);
            }
            if self
                .prove(stock, from, from, false, cancel)
                .inspect_err(|_| self.rollback(&mark))?
                .is_some()
            {
                if self.entry.policy() == EntryPolicy::StockEdge {
                    self.rollback(&mark);
                    self.report.wall_passes_skipped += 1;
                    continue;
                }
                self.prove(stock, from, from, true, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
                    .map_or(Ok(()), |(_, detail)| {
                        self.rollback(&mark);
                        Err(format!("engagement_front: {detail}"))
                    })?;
                if let Some((_, detail)) = self.unresolved_refusal() {
                    // Roll the attempt back, as the wall loop does (#309).
                    self.rollback(&mark);
                    return Err(format!("engagement_front: {detail}"));
                }
            }
            self.smooth_way(stock, &mark, &[], cancel)
                .and_then(|()| self.mark_pending_cuts(from, cancel))
                .inspect_err(|_| self.rollback(&mark))?;
            self.stand();
            self.report.wall_passes += 1;
        }
        Ok(())
    }

    /// Before a helix bores onto the material `helix_pass` would pick: if
    /// passes started beside it found it too thin to cut, it is a remnant
    /// reachable at depth, not enclosed. Offer those starts again (once
    /// each) as remnant passes. Returns whether any were offered.
    fn revive_thin_starts(&mut self, cancel: &impl CancelSignal) -> Result<bool, String> {
        let c = self.layer.as_ref().unwrap().g.c;
        let need = self.grid_clearance(c);
        let reach = self.r + 4. * c;
        let layer = self.layer.as_mut().unwrap();
        if layer.thin.is_empty() {
            return Ok(false);
        }
        let best = layer.most_open(need, cancel)?;
        let Some((_, k)) = best else {
            return Ok(false);
        };
        let q = layer.g.center(k);
        let g = layer.g;
        let mut revived = false;
        let thin = std::mem::take(&mut layer.thin);
        for (n, t) in thin.into_iter().enumerate() {
            if n.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            if (t[0] - q[0]).hypot(t[1] - q[1]) > reach {
                layer.thin.push(t);
                continue;
            }
            let Some((i, j)) = g.cell(t) else { continue };
            for jj in j.saturating_sub(3)..=(j + 3).min(g.ny - 1) {
                for ii in i.saturating_sub(3)..=(i + 3).min(g.nx - 1) {
                    layer.dead[g.idx(ii, jj)] = false;
                    layer.reopened(g.idx(ii, jj));
                }
            }
            layer.candidates.push(g.idx(i, j));
            revived = true;
        }
        Ok(revived)
    }

    /// The longest straight path through `q`, at most `want` long, that
    /// keeps the cutter inside the region: its two ends. Directions are
    /// tried a degree apart on the steering grid (the first of the longest
    /// wins), and the path is then certified exactly against the region,
    /// shortened a little at both ends if the grid was optimistic. None:
    /// no straight path through `q` at all.
    /// The free line through `q` a ramp can descend on, at most `want`
    /// long, taken from the 180 grid directions longest first; the scan
    /// observes cancellation (#312).
    fn ramp_line(
        &self,
        q: Point,
        want: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<(Point, Point)>, String> {
        let layer = self.layer.as_ref().unwrap();
        let c = layer.g.c;
        if !layer.allowed_at(q) || !(want.is_finite() && want > 0.) {
            return Ok(None);
        }
        // Free travel from `q` along `u`, by the grid's allowed centres.
        let reach = |u: Point| {
            let mut d = 0.;
            while d < want {
                let next = (d + c).min(want);
                if !layer.allowed_at([q[0] + next * u[0], q[1] + next * u[1]]) {
                    break;
                }
                d = next;
            }
            d
        };
        const DIRECTIONS: usize = 180;
        let mut found: Vec<(f64, f64, f64, Point)> = vec![];
        for i in 0..DIRECTIONS {
            if i.is_multiple_of(30) && cancel.is_cancelled() {
                return Err("engagement_front ramp search cancelled".into());
            }
            let angle = PI * i as f64 / DIRECTIONS as f64;
            let u = [angle.cos(), angle.sin()];
            let (ahead, behind) = (reach(u), reach([-u[0], -u[1]]));
            found.push(((ahead + behind).min(want), ahead, behind, u));
        }
        // Longest first; equal lengths keep their order (stable sort).
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (length, ahead, behind, u) in found.into_iter().take(8) {
            // `length` of the free travel, as evenly about `q` as it allows.
            let back = behind.min((length / 2.).max(length - ahead));
            let fore = length - back;
            for shrink in 0..8 {
                let trim = 2. * c * shrink as f64;
                let (back, fore) = ((back - trim).max(0.), (fore - trim).max(0.));
                if back + fore <= 4. * c {
                    break;
                }
                let a = [q[0] - back * u[0], q[1] - back * u[1]];
                let b = [q[0] + fore * u[0], q[1] + fore * u[1]];
                if self
                    .guides
                    .stroke_geometry_fits_radius(Stroke::line(a, b), self.r)
                {
                    return Ok(Some((a, b)));
                }
            }
        }
        Ok(None)
    }

    /// Enclosed material with a `RampEntry` (#219): ramp down along a
    /// straight path through the most open reachable point, then cut that
    /// path once flat at depth and follow the front from the slot it leaves.
    ///
    /// Established practice: adaptive clearing enters enclosed material by
    /// a helix or, where the tool or the pocket asks for it, by a zig-zag
    /// ramp (Autodesk Fusion, 2D Adaptive Clearing reference,
    /// help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/
    /// GUIDA73542E9-ED9C-4BD9-A87D-3A0ECA8BEB41.htm: "Ramp Type: Specifies
    /// how the cutter moves down for each depth cut", with "Zig-Zag" beside
    /// "Helix", and "Maximum Ramp Stepdown ... allows the tool load to be
    /// constrained when doing full-width cuts during ramping"). A linear
    /// ramp is a full-width slot (Sandvik Coromant, "Ramping: two axis
    /// linear and circular": "Circular ramping is always preferred to
    /// linear ramping (full slotting)"), so it is never chosen where an
    /// entry from air or cleared stock exists, and it is entry motion like
    /// the helix: at the entry feed, not bounded by the engagement limit,
    /// and reported (`ramp_entries`, `ramp_slot_mm`).
    ///
    /// What is proven:
    /// - the path keeps the cutter inside the region (`certify`, exact);
    /// - the ramp is `RampEntry::zigzag`, never steeper than the declared
    ///   angle, one leg where the path is long enough for it and otherwise
    ///   back and forth over the whole path (which needs `min_length_mm`);
    /// - it starts at the lowest height at which the committed stock proves
    ///   the whole tool clear along the whole path (the committed sweeps or
    ///   the whole-cell bounds), so the straight descent to it is through
    ///   air and the ramp starts no higher than the highest material under
    ///   it; a path proven air down to the level needs no ramp at all
    ///   (`air_entries`);
    /// - the path is no longer than one leg needs, so the slot is as short
    ///   as the angle allows;
    /// - the tool's sections above the flutes are clear of stock along the
    ///   path at depth (`clear_above_flutes`: `Stock::history_clearance`);
    /// - every cutting stroke that follows is proven within the engagement
    ///   limit with the flat pass as its premise (`proven_pass`).
    ///
    /// A place where no ramp fits is refused by name, not left uncut.
    ///
    /// In a pocket barely wider than the cutter the pass after the ramp
    /// cannot always take everything, and what it leaves lies beside the
    /// slot. That is not ramped into again, through the air the slot left:
    /// `slot_side_entry` cuts it from the slot at depth.
    fn ramp_pass(
        &mut self,
        ramp: &crate::entry::RampEntry,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let (r, z) = (self.r, self.z);
        if cancel.is_cancelled() {
            return Err("engagement_front planning cancelled".into());
        }
        let layer = self.layer.as_ref().unwrap();
        let c = layer.g.c;
        let need = self.grid_clearance(c);
        let best = layer.most_open(need, cancel)?;
        let Some((_, k)) = best else {
            return Ok(false);
        };
        let q = layer.g.center(k);
        let tolerance = self.op.tolerance_mm;
        let skin = crate::entry::skin(tolerance);
        if self.slot_side_entry(q, stock, cancel)? {
            return Ok(true);
        }
        let refuse = |why: String| {
            format!(
                "engagement_front: no ramp entry into the enclosed material at ({:.3}, {:.3}) for the level at Z{z}: {why}. Use a helical entry (StockEdgeEntry with a helix, or HelicalEntry on an adaptive pocket), a smaller cutter, or exclude the area",
                q[0], q[1]
            )
        };
        // The ramp starts no higher than this, whatever the stock holds.
        let begin_at = |top: f64| {
            (top + self.ramp_clearance.unwrap_or(0.))
                .min(self.heights.feed)
                .max(top)
        };
        let tan = metallic::tan(ramp.angle_rad);
        let highest = begin_at(self.op.top_z_mm.max(z));
        let (mut a, mut b) = self
            .ramp_line(q, (highest - z).max(skin) / tan, cancel)?
            .ok_or_else(|| refuse("the cutter has no straight path there".into()))?;
        // The material top along the path, and the path no longer than one
        // leg from there needs: a shorter path has a lower top or the same.
        let mut top;
        let mut round = 0;
        loop {
            let path = [(a, b)];
            top = self
                .guides
                .cleared_path_start(&[Stroke::line(a, b)], z, stock, cancel)?
                .min(self.guides.cell_path_height(stock, &path, 0.))
                .max(z);
            let length = metallic::hypot(b[0] - a[0], b[1] - a[1]);
            let needed = (begin_at(top) - z) / tan;
            if top - z <= skin || needed >= length {
                break;
            }
            // Keep `needed` of it, as evenly about `q` as it allows.
            let u = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
            let (behind, ahead) = (
                metallic::hypot(q[0] - a[0], q[1] - a[1]),
                metallic::hypot(b[0] - q[0], b[1] - q[1]),
            );
            let back = behind.min((needed / 2.).max(needed - ahead));
            let fore = needed - back;
            a = [q[0] - back * u[0], q[1] - back * u[1]];
            b = [q[0] + fore * u[0], q[1] + fore * u[1]];
            round += 1;
            if round == 4 {
                // Shortened to one leg from a top measured on a longer path
                // through the same point, which is no lower than this
                // path's own: the ramp starts no lower than it must.
                break;
            }
        }
        let air = top - z <= skin;
        let begin = begin_at(top);
        let chain = [Stroke::line(b, a)];
        let total = metallic::hypot(b[0] - a[0], b[1] - a[1]);
        // The ramp ends at `b` at depth; the flat pass then runs to `a`.
        let (curves, legs) = if air {
            (vec![], 0)
        } else {
            let (legs, _) = ramp.legs(total, begin - z).map_err(refuse)?;
            (ramp.zigzag(&chain, begin, z).map_err(refuse)?, legs)
        };
        self.certify(chain[0])?;
        // Below the start the flutes cut; the sections above them must be
        // clear of what stands beside the path (the levels above cut it).
        if !air && !self.guides.clear_above_flutes(a, b, z, stock, cancel)? {
            return Err(refuse(
                "the tool above its flutes (neck, shank or holder) is not proven clear of the stock along the ramp's path".into(),
            ));
        }
        let start = curves.first().map_or([a[0], a[1], z], Curve::start);
        let here = self.position;
        // The flat pass is a premise for the cuts that follow it.
        let from = self.pending.len();
        self.layer.as_mut().unwrap().journal.clear();
        let proven = self.proven(stock, top, [start[0], start[1]]);
        let above = self.travel(stock, here, [start[0], start[1]], proven, start[2]);
        if above[2] > start[2] {
            self.line(above, start, MoveKind::Plunge);
        } else if above[2] < start[2] {
            return Err(format!(
                "engagement_front ramp start Z{:.4} is above the retract height \
                 Z{:.4}; raise retract_z_mm",
                start[2], above[2]
            ));
        }
        if air {
            self.report.air_entries += 1;
        } else {
            let feed = Some(ramp.feed_mm_min.unwrap_or(self.op.plunge_mm_min));
            let mut travel = 0.;
            for curve in curves {
                travel += curve.prepare(tolerance)?.length_mm();
                self.queue(curve, MoveKind::Lead, feed);
            }
            let drop = begin - z;
            let angle =
                metallic::atan(drop / (travel * travel - drop * drop).max(0.).sqrt()).to_degrees();
            self.queue(
                Curve::Line {
                    start: [b[0], b[1], z],
                    end: [a[0], a[1], z],
                },
                MoveKind::Lead,
                feed,
            );
            self.report.ramp_entries += 1;
            self.report.ramp_legs += legs;
            self.report.ramp_slot_mm += total;
            self.report.max_ramp_angle_deg = self.report.max_ramp_angle_deg.max(angle);
        }
        self.ramp_slots.push((a, b));
        // The slot on the steering grid.
        let steps = (total / c).ceil().max(1.) as usize;
        let layer = self.layer.as_mut().unwrap();
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            layer.cut([b[0] + (a[0] - b[0]) * t, b[1] + (a[1] - b[1]) * t], r);
        }
        self.report.lifts += 1;
        self.position = [a[0], a[1], z];
        // Follow the front from the end of the slot: back along it, turning
        // into one of its walls (the far side of the first step is the slot
        // itself; 0.6 pi is `follow`'s widest turn).
        let side = if self.climb { 1. } else { -1. };
        let heading = metallic::atan2(b[1] - a[1], b[0] - a[0]) - side * 0.6 * PI;
        let outcome = self.proven_pass(stock, a, heading, PassEntry::Engaged, from, cancel)?;
        self.report.passes += 1;
        self.stand();
        if let PassOutcome::Cut(pts) = outcome {
            // (An error leaves the pass queued as it was proven.)
            self.smooth_pass(stock, from, &pts, cancel)?;
            self.stand();
        }
        Ok(true)
    }

    /// Material at `q` beside a slot one of this level's ramps cut: come
    /// down in the slot and cut straight across to it at depth, then follow
    /// the front from there. Returns whether that was planned.
    ///
    /// What is proven: the committed cuts still show the whole tool clear
    /// along the whole slot at depth (`cleared_path_start`), so the descent
    /// at its nearest point to `q` is through air; the stroke across keeps
    /// the cutter inside the region (`certify`) and is no longer than the
    /// cutter radius and four grid cells, so it cuts only what lies beside
    /// the slot; its contact angle is proven within the engagement limit
    /// like any cutting stroke, and where that fails it is entry motion at
    /// the entry feed, counted as a confined stroke.
    fn slot_side_entry(
        &mut self,
        q: Point,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let (r, z) = (self.r, self.z);
        let c = self.layer.as_ref().unwrap().g.c;
        let skin = crate::entry::skin(self.op.tolerance_mm);
        for index in 0..self.ramp_slots.len() {
            let (a, b) = self.ramp_slots[index];
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 > 0. {
                (((q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1]) / l2).clamp(0., 1.)
            } else {
                0.
            };
            let p = [a[0] + t * d[0], a[1] + t * d[1]];
            let across = metallic::hypot(q[0] - p[0], q[1] - p[1]);
            if across <= 0.
                || across > r + 4. * c
                || !self
                    .guides
                    .stroke_geometry_fits_radius(Stroke::line(p, q), r)
            {
                continue;
            }
            let height = self
                .guides
                .cleared_path_start(&[Stroke::line(a, b)], z, stock, cancel)?;
            if height - z > skin {
                continue;
            }
            let here = self.position;
            let from = self.pending.len();
            self.layer.as_mut().unwrap().journal.clear();
            let mark = self.checkpoint();
            let proven = self.proven(stock, height, p);
            let above = self.travel(stock, here, p, proven, z);
            self.line(above, [p[0], p[1], z], MoveKind::Plunge);
            self.certify(Stroke::line(p, q))
                .inspect_err(|_| self.rollback(&mark))?;
            self.queue(
                Curve::Line {
                    start: [p[0], p[1], z],
                    end: [q[0], q[1], z],
                },
                MoveKind::Cut,
                None,
            );
            let steps = (across / c).ceil().max(1.) as usize;
            let layer = self.layer.as_mut().unwrap();
            for i in 0..=steps {
                let f = i as f64 / steps as f64;
                layer.cut([p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f], r);
            }
            if self
                .prove(stock, from, from, false, cancel)
                .inspect_err(|_| self.rollback(&mark))?
                .is_some()
            {
                if let Some((_, detail)) = self
                    .prove(stock, from, from, true, cancel)
                    .inspect_err(|_| self.rollback(&mark))?
                {
                    self.rollback(&mark);
                    return Err(format!("engagement_front: {detail}"));
                }
                if let Some((_, detail)) = self.unresolved_refusal() {
                    // Nothing of a refused slot-side attempt may remain
                    // publishable: restore its travel, plunge, cut, steering
                    // marks and staged report before carrying the proof
                    // failure in the error (#309).
                    self.rollback(&mark);
                    return Err(format!("engagement_front: {detail}"));
                }
            }
            self.report.lifts += 1;
            self.report.stock_edge_entries += 1;
            self.report.slot_side_entries += 1;
            self.position = [q[0], q[1], z];
            // The fourth_review regression pins its cancellation to the
            // follow this advance feeds: the guarded stage tells the signal
            // where the attempt stands (test-only; no production reading).
            #[cfg(test)]
            tests::slot_side_stage(tests::SLOT_SIDE_BEFORE_ADVANCE, tests::SLOT_SIDE_ADVANCED);
            let heading = metallic::atan2(q[1] - p[1], q[0] - p[0]);
            if let PassOutcome::Cut(pts) = self
                .proven_pass(stock, q, heading, PassEntry::Engaged, from, cancel)
                .inspect_err(|_| self.rollback(&mark))?
            {
                self.smooth_pass(stock, from, &pts, cancel)
                    .inspect_err(|_| self.rollback(&mark))?;
                self.stand();
            }
            self.report.passes += 1;
            return Ok(true);
        }
        Ok(false)
    }

    /// A pocket operation is asked to clear its whole region: an area of
    /// it no entry reaches refuses the level when it starts, before any of
    /// its motions (`crate::entry::UnenteredArea` states the rule). Without
    /// this (a roughing layer) such areas are listed in the report.
    pub(crate) fn with_unentered_refused(mut self, on: bool) -> Self {
        self.refuse_unentered = on;
        self
    }
    /// Whether the cutter fits anywhere in the level's region (the exact
    /// cutter-centre region of the guide plan).
    pub(crate) fn cutter_fits(&self) -> bool {
        self.guides.report().center_components > 0
    }
    /// For an operation that lists unentered areas: why this level, having
    /// made no motion, left material it was asked to cut. The caller
    /// refuses the operation only if none of its levels makes a motion.
    pub(crate) fn refusal(&self) -> Option<String> {
        if self.report.motions > 0 {
            return None;
        }
        Some(self.report.unentered_areas.first()?.message(&self.op.id))
    }
    /// Whether the level would be refused for an area no entry reaches if it
    /// started on this stock, before the operation makes its first motion.
    /// Nothing is kept: the level looks again when it starts.
    pub(crate) fn check_entries(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let report = self.report.clone();
        let checked = self
            .build_layer(stock, cancel)
            .and_then(|()| self.note_unentered(cancel));
        self.layer = None;
        self.report = report;
        checked
    }
    /// At the start of the level: list the areas no entry reaches, and
    /// refuse with the first where the operation asks for that.
    fn note_unentered(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let (areas, cells) = self.unentered_areas(cancel)?;
        // An area nothing enters is out of the entry search from now on: its
        // candidate cells are dead, so the entry search never proposes a
        // start in it and `helix_pass` never visits it (#310). Dead is not
        // cleared: the material stays and is counted in the level's residual
        // area, exactly as before.
        let layer = self.layer.as_mut().unwrap();
        for area in &cells {
            for &k in area {
                layer.dead[k] = true;
            }
        }
        self.report.unentered_areas = areas;
        match self.report.unentered_areas.first() {
            Some(area) if self.refuse_unentered => Err(area.message(&self.op.id)),
            _ => Ok(()),
        }
    }

    /// The areas of this level with material that no entry reaches (#250),
    /// from the layer as it stands (called when the level starts).
    ///
    /// Enclosed material no helix fits in. An area is a connected set of
    /// cutter positions (allowed centres). It has an entry from air or
    /// cleared stock where one of them has the cutter's whole disk clear of
    /// material (`refresh` finds its starts by the same test), and
    /// otherwise a helix at its most open position on material, by
    /// `helix_pass`'s own fit. With neither, nothing brings the cutter
    /// down there. (A `RampEntry` is planned and refused by `ramp_pass`.)
    ///
    /// Material where the planner has no position at all: see
    /// `unresolved_areas`.
    ///
    /// Established practice: adaptive clearing enters a pocket by a helix
    /// no smaller than the tool allows, by a ramp, or through an opening
    /// made first (Autodesk Fusion, 2D Adaptive Clearing reference,
    /// help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/
    /// GUIDA73542E9-ED9C-4BD9-A87D-3A0ECA8BEB41.htm: "Ramp Type: Specifies
    /// how the cutter moves down for each depth cut"; "Minimum Ramp
    /// Diameter: The smallest Helix Ramp Diameter that is acceptable. ...
    /// Smaller diameters can reduce the chip evacuation, create jerking
    /// machine motion and can cause tool breakage"; "Predrill Positions:
    /// Select points where holes have been drilled to provide clearance
    /// for the cutter to enter the material"). Where none of them is
    /// possible that area cannot be cut as asked, and leaving it without a
    /// word would be a silent fallback. The floods and transforms observe
    /// cancellation (#312).
    fn unentered_areas(
        &self,
        cancel: &impl CancelSignal,
    ) -> Result<(Vec<crate::entry::UnenteredArea>, Vec<Vec<usize>>), String> {
        let mut found = self.unresolved_areas(cancel)?;
        let mut components = vec![];
        let Some(helix) = self.entry.helix() else {
            return Ok((found, components));
        };
        let layer = self.layer.as_ref().unwrap();
        let g = layer.g;
        let n = g.nx * g.ny;
        let need = self.grid_clearance(g.c);
        let blocked = Near::new(
            &layer.bits.any,
            layer.bits.stride,
            [0, g.nx - 1],
            [0, g.ny - 1],
            cells2_within(g.c, self.r + g.c, true).expect("positive blocking distance"),
            cancel,
        )?;
        layer.room_init(cancel)?;
        let radii = helix.radii(self.r, self.r / 2., 0.);
        // The entry policy is part of eligibility (#310): a helix that
        // geometrically fits is no entry at all where the policy forbids
        // one, and an area whose only way in would be such a helix is
        // listed (`no_helix_allowed`), not entered later.
        let helix_allowed = self.entry.policy() != EntryPolicy::StockEdge;
        let mut seen = vec![false; n];
        let mut open = vec![];
        let mut floods = 0usize;
        for start in 0..n {
            if !layer.allowed[start] || seen[start] {
                continue;
            }
            floods += 1;
            if floods.is_multiple_of(512) && cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            // One area: whether it has a way in, its most open position on
            // material, and its extent.
            let mut way_in = false;
            let mut best: Option<(f64, usize)> = None;
            let mut cells: Vec<usize> = vec![];
            let (mut low, mut high) = (g.center(start), g.center(start));
            seen[start] = true;
            open.push(start);
            let mut visits = 0usize;
            while let Some(k) = open.pop() {
                visits += 1;
                if visits.is_multiple_of(8192) && cancel.is_cancelled() {
                    return Err("engagement_front planning cancelled".into());
                }
                if !way_in {
                    let p = g.center(k);
                    low = [low[0].min(p[0]), low[1].min(p[1])];
                    high = [high[0].max(p[0]), high[1].max(p[1])];
                    way_in = !blocked.at(k % g.nx, k / g.nx) || layer.cleared.at(k) <= layer.z;
                    if layer.material(k) {
                        cells.push(k);
                        let room = layer.room()[k] as f64 - need;
                        if best.is_none_or(|(b, _)| room > b) {
                            best = Some((room, k));
                            way_in |= helix_allowed
                                && radii.iter().any(|&h| h <= room - g.c && h > 4. * g.c);
                        }
                    }
                    if way_in {
                        cells = Vec::new();
                    }
                }
                g.for_neighbours(k, |m| {
                    if layer.allowed[m] && !seen[m] {
                        seen[m] = true;
                        open.push(m);
                    }
                });
            }
            let Some((room, k)) = best else { continue };
            if way_in {
                continue;
            }
            components.push(cells);
            found.push(crate::entry::UnenteredArea {
                reason: if self.entry.policy() == EntryPolicy::StockEdge {
                    "no_helix_allowed"
                } else {
                    "no_helix_fits"
                },
                at_mm: g.center(k),
                min_mm: low,
                max_mm: high,
                level_z_mm: self.z,
                cutter_radius_mm: self.r,
                radii_tried_mm: radii.clone(),
                needed_mm: 4. * g.c,
                available_mm: Some(room - g.c),
            });
        }
        Ok((found, components))
    }

    /// Areas with material where the cutter fits the region exactly but
    /// this planner has no position at all (#250): the region leaves the
    /// cutter less play there than the steering grid resolves
    /// (`grid_clearance`), as in a slot a few tenths wider than the cutter.
    ///
    /// Each is found from a point of a guide stroke: a cutter-centre path
    /// of the exact region (`PocketPlan`'s, each proven to keep the cutter
    /// off the walls). There is material at it that no allowed centre
    /// reaches, and the area of near-fitting centres around it holds no
    /// allowed centre: it is not a corner or a neck of an area the planner
    /// does work in (what it leaves there is beside its cuts, and counted
    /// in `residual_unresolved_area_mm2`), but an area it cannot work in
    /// at all.
    fn unresolved_areas(
        &self,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<crate::entry::UnenteredArea>, String> {
        let mut found = vec![];
        let Some(layer) = self.layer.as_ref() else {
            return Ok(found);
        };
        layer.room_init(cancel)?;
        let g = layer.g;
        // Centres the cutter fits at, to within the grid's resolution.
        let fits = self.r + self.op.radial_allowance_mm - 2. * g.c;
        // Per cell: 1 in an area with an allowed centre, 2 in one without.
        let mut area = vec![0u8; g.nx * g.ny];
        for s in self.guides.guide_strokes() {
            let steps = (crate::profiles::stroke_length(s) / g.c).ceil().max(1.) as usize;
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let p = match s.arc {
                    None => [
                        s.a[0] + t * (s.b[0] - s.a[0]),
                        s.a[1] + t * (s.b[1] - s.a[1]),
                    ],
                    Some((c, sweep)) => {
                        let angle = (s.a[1] - c[1]).atan2(s.a[0] - c[0]) + t * sweep;
                        let radius = (s.a[0] - c[0]).hypot(s.a[1] - c[1]);
                        [c[0] + radius * angle.cos(), c[1] + radius * angle.sin()]
                    }
                };
                let Some((ci, cj)) = g.cell(p) else { continue };
                let k = g.idx(ci, cj);
                if !layer.material(k) || layer.reachable[k] || area[k] != 0 {
                    continue;
                }
                let mut seen = vec![k];
                let mut open = vec![k];
                let mut resolved = false;
                let mut visits = 0usize;
                area[k] = 2;
                while let Some(k) = open.pop() {
                    visits += 1;
                    if visits.is_multiple_of(8192) && cancel.is_cancelled() {
                        return Err("engagement_front planning cancelled".into());
                    }
                    g.for_neighbours(k, |m| {
                        if area[m] == 1 || layer.allowed[m] {
                            resolved = true;
                        } else if area[m] == 0 && layer.room()[m] as f64 >= fits {
                            area[m] = 2;
                            seen.push(m);
                            open.push(m);
                        }
                    });
                }
                if resolved {
                    for m in seen {
                        area[m] = 1;
                    }
                    continue;
                }
                let (mut low, mut high) = (p, p);
                for m in seen {
                    let q = g.center(m);
                    low = [low[0].min(q[0]), low[1].min(q[1])];
                    high = [high[0].max(q[0]), high[1].max(q[1])];
                }
                found.push(crate::entry::UnenteredArea {
                    reason: "tighter_than_planner_resolves",
                    at_mm: p,
                    min_mm: low,
                    max_mm: high,
                    level_z_mm: self.z,
                    cutter_radius_mm: self.r,
                    radii_tried_mm: vec![],
                    needed_mm: self.grid_clearance(g.c) - self.r - self.op.radial_allowance_mm,
                    available_mm: None,
                });
            }
        }
        Ok(found)
    }

    /// Enclosed material: helix down at the most open reachable point.
    fn helix_pass(&mut self, stock: &Stock, cancel: &impl CancelSignal) -> Result<bool, String> {
        if let Some(ramp) = self.entry.ramp().cloned() {
            return self.ramp_pass(&ramp, stock, cancel);
        }
        let r = self.r;
        let z = self.z;
        loop {
            if cancel.is_cancelled() {
                return Err("engagement_front planning cancelled".into());
            }
            let layer = self.layer.as_ref().unwrap();
            let c = layer.g.c;
            let need = self.grid_clearance(c);
            let best = layer.most_open(need, cancel)?;
            let Some((room, k)) = best else {
                return Ok(false);
            };
            let q = layer.g.center(k);
            let helix = self
                .entry
                .helix()
                .ok_or("engagement_front: missing helical entry")?
                .clone();
            let radii = helix.radii(r, r / 2., 0.);
            let Some(rh) = radii.into_iter().find(|&h| h <= room - c && h > 4. * c) else {
                // No helix fits at the most open point left, so at none of
                // it: it stays, counted in the level's residual area. An
                // area nothing enters at all was listed when the level
                // started (`unentered_areas`).
                self.mark_dead(q, 1);
                continue;
            };
            if self.entry.policy() == EntryPolicy::StockEdge {
                // The policy allows no helical entry (#310): like an area
                // no helix fits, the material stays (listed at level start
                // as `no_helix_allowed`) and the search moves on; it is
                // never entered, and the rest of the layer is still cut.
                self.mark_dead(q, 1);
                continue;
            }
            for half in [0., PI] {
                let a = [
                    q[0] + rh * metallic::cos(half),
                    q[1] + rh * metallic::sin(half),
                ];
                let b = [
                    q[0] - rh * metallic::cos(half),
                    q[1] - rh * metallic::sin(half),
                ];
                self.certify(Stroke {
                    a,
                    b,
                    arc: Some((q, PI)),
                })?;
            }
            let (swept, opposite) =
                self.guides
                    .cleared_entry_start(q, rh, z, Some(stock), cancel)?;
            // The helix ramps only through material: above the committed
            // sweeps' proof, or above every whole-cell stock bound the tool
            // can meet anywhere on the bore, it is air. Descend straight
            // down to there (a rapid to the proven height, then the feed
            // plunge) and ramp from there; a bore that is air down to the
            // layer needs no helix at all.
            let top = swept
                .min(self.guides.cell_sweep_height(stock, q, rh))
                .max(z);
            // Within the skin a proven entry start may stop short of the
            // level (`entry::skin`): a helix through less would be a few
            // micrometres tall.
            let air = top <= z + crate::entry::skin(self.op.tolerance_mm);
            // The ramp starts `ramp_clearance` above the material it found
            // (never above the feed height), so the helix is already turning
            // when the cutter reaches stock.
            let begin = (top + self.ramp_clearance.unwrap_or(0.))
                .min(self.heights.feed)
                .max(top);
            let curves = if air {
                vec![]
            } else {
                helix.curves(q, rh, begin, z, !self.climb, opposite)?
            };
            let start = curves.first().map_or_else(
                || [q[0] + if opposite { -rh } else { rh }, q[1], z],
                Curve::start,
            );
            let here = self.position;
            // The helix's flat floor circle is a premise for the cuts that
            // follow it.
            let from = self.pending.len();
            self.layer.as_mut().unwrap().journal.clear();
            let proven = self.proven(stock, top, [start[0], start[1]]);
            // A rapid-descent stop below the helix start (rapid clearance
            // under the ramp clearance) ends at the start instead: higher
            // than the proven stop, so no less safe, and continuous.
            let above = self.travel(stock, here, [start[0], start[1]], proven, start[2]);
            if above[2] > start[2] {
                self.line(above, start, MoveKind::Plunge);
            } else if above[2] < start[2] {
                return Err(format!(
                    "engagement_front helix start Z{:.4} is above the retract height \
                     Z{:.4}; raise retract_z_mm",
                    start[2], above[2]
                ));
            }
            if air {
                self.report.air_entries += 1;
            } else {
                let feed = Some(helix.feed_mm_min.unwrap_or(self.op.plunge_mm_min));
                self.report.entry_turns += curves.len() - 1;
                for curve in curves {
                    self.queue(curve, MoveKind::Lead, feed);
                }
                self.report.helical_entries += 1;
            }
            self.layer.as_mut().unwrap().cut(q, r + rh);
            self.report.lifts += 1;
            self.position = [start[0], start[1], z];
            // Continue clearing from the helix: follow the new front.
            let side = if self.climb { 1. } else { -1. };
            let p = [start[0], start[1]];
            let radial = [(p[0] - q[0]) / rh, (p[1] - q[1]) / rh];
            let heading = metallic::atan2(side * radial[0], -side * radial[1]);
            let outcome = self.proven_pass(stock, p, heading, PassEntry::Engaged, from, cancel)?;
            self.report.passes += 1;
            self.stand();
            if let PassOutcome::Cut(pts) = outcome {
                // (An error leaves the pass queued as it was proven.)
                self.smooth_pass(stock, from, &pts, cancel)?;
                self.stand();
            }
            return Ok(true);
        }
    }

    pub(crate) fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if stock.spec() != &self.spec
            || stock.generation() == u64::MAX
            || self.generation.is_some_and(|g| g != stock.generation())
        {
            return Err(
                "commit preceding engagement_front motion to matching stock before planning".into(),
            );
        }
        while self.pending.is_empty() && !self.finished {
            if self.layer.is_none() {
                self.build_layer(stock, cancel)?;
            }
            // A cancelled entry search leaves a built layer. Retrying must
            // still establish entry eligibility before the first stroke.
            if !self.entry_areas_checked {
                self.note_unentered(cancel)?;
                self.entry_areas_checked = true;
            }
            if !self.plan_pass(stock, cancel)? {
                if (self.wall_pass || self.wall_runs) && !self.walls_done {
                    self.walls_done = self.wall_phase(stock, cancel)?;
                    continue;
                }
                let here = self.position;
                match self.leave {
                    Leave::Clearance => {
                        self.lift(here, self.op.clearance_z_mm);
                    }
                    Leave::Retract => {
                        self.lift(here, self.heights.retract);
                    }
                    Leave::Stay => (),
                }
                self.finished = true;
            }
        }
        // Entered from the level below: up to this one first, in one move
        // with the lift if that is what comes next.
        if !self.pending.is_empty()
            && let Some(from) = self.rise_from.take()
            && let Some((first, kind, _)) = self.pending.front_mut()
        {
            let at = first.start();
            match first {
                Curve::Line { start, end }
                    if *kind == MoveKind::Retract && end[0] == at[0] && end[1] == at[1] =>
                {
                    *start = from;
                }
                _ => self.pending.push_front((
                    Curve::Line {
                        start: from,
                        end: at,
                    },
                    MoveKind::Retract,
                    None,
                )),
            }
        }
        let Some((mut curve, kind, entry_feed)) = self.pending.pop_front() else {
            return Ok(None);
        };
        // A straight-up retract feeds only through the stock beside the
        // tool; the rest follows as its own retract (#441).
        if let Some((fed, rest)) = crate::lift::split(self.lift_split.as_ref(), stock, kind, &curve)
        {
            self.pending.push_front((rest, kind, entry_feed));
            curve = fed;
        }
        let length = curve.prepare(self.op.tolerance_mm)?.length_mm();
        let feed = match kind {
            MoveKind::Rapid => None,
            MoveKind::Plunge => Some(self.op.plunge_mm_min),
            _ => Some(entry_feed.unwrap_or(self.op.feed_mm_min)),
        };
        let held = feed.map(|feed| self.held_feed(&curve, feed));
        if held != feed {
            self.report.turn_limited_moves += 1;
            self.report.turn_limited_mm += length;
            if kind == MoveKind::Link {
                // It does not run at the feed it was counted with.
                self.count_link_feed(entry_feed, length, -1.);
            }
        }
        let motion = Motion {
            id: self.next_id,
            operation: self.op.id.clone(),
            tool: self.op.tool.clone(),
            feed_mm_min: held,
            kind,
            curve,
            axis: Default::default(),
        };
        self.position = motion.curve.end();
        self.heading = smooth::flat_heading(&motion.curve, kind);
        self.next_id += 1;
        self.report.motions += 1;
        self.generation = Some(stock.generation() + 1);
        Ok(Some(motion))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A signal that answers "not cancelled" a set number of times, then
    /// fires: cancellation is tested at a controlled poll count, never by
    /// sleeping.
    struct CancelAfter(AtomicUsize);
    impl CancelSignal for CancelAfter {
        fn is_cancelled(&self) -> bool {
            let mut left = self.0.load(Ordering::Relaxed);
            loop {
                let Some(next) = left.checked_sub(1) else {
                    return true;
                };
                match self
                    .0
                    .compare_exchange_weak(left, next, Ordering::Relaxed, Ordering::Relaxed)
                {
                    Ok(_) => return false,
                    Err(actual) => left = actual,
                }
            }
        }
    }

    #[test]
    fn an_unproven_bound_is_classified_by_what_the_wider_query_proved() {
        // #309: only a bound the wider query proves classifies a stroke, and
        // the reason a query stopped survives into the text that refuses it.
        let limit = 60.;
        let bound = |angle: f64, reason: Option<UnresolvedReason>| EngagementReport {
            status: if angle.is_finite() && angle < 360. {
                EngagementStatus::Bounded
            } else {
                EngagementStatus::Unresolved
            },
            upper_angle_deg: angle,
            reason,
            nodes: 0,
            support_tests: 0,
            index_visits: 0,
            maximum_depth: 0,
        };
        assert!(matches!(
            confine(&bound(40., None), limit),
            Confine::Proven(a) if a == 40.
        ));
        assert!(matches!(
            confine(&bound(90., None), limit),
            Confine::Entry(a) if a == 90.
        ));
        assert!(matches!(
            confine(&bound(360., Some(UnresolvedReason::Resolution)), limit),
            Confine::Unproven
        ));
        // Each reason says what it is; none of them claims confinement.
        let texts = [
            reason_text(Some(UnresolvedReason::Work)),
            reason_text(Some(UnresolvedReason::Resolution)),
            reason_text(Some(UnresolvedReason::Depth)),
            reason_text(None),
        ];
        for text in &texts {
            assert!(!text.is_empty() && !text.contains("confined"), "{text}");
        }
        assert_eq!(
            texts.len(),
            texts.iter().collect::<std::collections::HashSet<_>>().len()
        );
        assert!(reason_text(Some(UnresolvedReason::Work)).contains("work budget"));
    }

    #[test]
    fn the_distance_transform_is_interruptible_and_unchanged_otherwise() {
        // #312: a whole-grid transform observes the signal at bounded
        // intervals; without cancellation its answer is bit for bit the one
        // the uncancelled transform gives.
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.25,
            nx: 600,
            ny: 600,
        };
        let mask: Vec<bool> = (0..g.nx * g.ny).map(|k| k % 9973 == 0).collect();
        let whole = edt(&g, &mask, &NeverCancelled).expect("uncancelled");
        // One poll is the first column of the grid: cancelled well before
        // the transform has run. (A 600 x 600 grid is polled twice every 64
        // lines: fewer than twenty polls in all.)
        for left in [0, 1, 8] {
            let error = edt(&g, &mask, &CancelAfter(AtomicUsize::new(left)))
                .expect_err("a fired signal ends the transform");
            assert!(error.contains("cancelled"), "{error}");
        }
        // A signal that has not fired at all leaves the answer alone.
        let same = edt(&g, &mask, &CancelAfter(AtomicUsize::new(1 << 20))).expect("not cancelled");
        assert_eq!(
            whole.iter().map(|d| d.to_bits()).collect::<Vec<_>>(),
            same.iter().map(|d| d.to_bits()).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_cancelled_link_search_is_an_error_not_a_missing_link() {
        // #312: a route search that is cancelled says so, rather than
        // returning "no link" and letting the plan travel a different way.
        let size = [220usize, 220];
        let (start, goal) = (0usize, size[0] * size[1] - 1);
        let open = |_: usize, _: usize, _: f64| true;
        let error = link_search(
            LinkBuckets::default(),
            size,
            start,
            goal,
            f64::INFINITY,
            open,
            &CancelAfter(AtomicUsize::new(0)),
        )
        .expect_err("a fired signal ends the search");
        assert!(error.contains("cancelled"), "{error}");
        // Uncancelled it still finds the way, and the answer does not depend
        // on whether a signal that never fired was asked.
        let found = link_search(
            LinkBuckets::default(),
            size,
            start,
            goal,
            f64::INFINITY,
            open,
            &CancelAfter(AtomicUsize::new(1 << 20)),
        )
        .expect("not cancelled");
        let plain = link_search(
            LinkBuckets::default(),
            size,
            start,
            goal,
            f64::INFINITY,
            open,
            &NeverCancelled,
        )
        .expect("uncancelled");
        assert!(found.2.is_some() && plain.2.is_some());
        assert_eq!(found.0[goal].to_bits(), plain.0[goal].to_bits());
    }

    #[test]
    fn edt_matches_brute_force() {
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.5,
            nx: 9,
            ny: 7,
        };
        let mask: Vec<bool> = (0..63).map(|k| k == 10 || k == 50).collect();
        let d = edt(&g, &mask, &NeverCancelled).expect("uncancelled");
        for (k, got) in d.iter().enumerate() {
            let p = g.center(k);
            let want = [10, 50]
                .iter()
                .map(|&m| {
                    let q = g.center(m);
                    (p[0] - q[0]).hypot(p[1] - q[1])
                })
                .fold(f64::INFINITY, f64::min);
            assert!((got - want).abs() < 1e-9, "{k}: {got} vs {want}");
        }
    }

    /// #312: the entry search's whole-grid work — the room transform and the
    /// open-cell order built on it — runs under the signal. A cancelled
    /// attempt says so and leaves nothing half-built: the same question,
    /// asked of a signal that does not fire, is answered as a plain scan of
    /// the grid answers it.
    #[test]
    fn the_entry_searchs_room_order_is_interruptible() {
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.1,
            nx: 400,
            ny: 400,
        };
        let n = g.nx * g.ny;
        let mut layer = layer_of(g, |k| k % 3 == 0, |_| true);
        // Room not yet worked out, and walls to work it out from.
        layer.room = std::cell::OnceCell::new();
        layer.outside = (0..n)
            .map(|k| k % g.nx == 0 || k / g.nx == g.ny - 1)
            .collect();
        assert!(
            layer
                .most_open(1., &CancelAfter(AtomicUsize::new(0)))
                .is_err()
        );
        let best = layer.most_open(1., &NeverCancelled).expect("uncancelled");
        let room = layer.room();
        let mut want: Option<(f64, usize)> = None;
        for (k, &open_room) in room.iter().enumerate() {
            if layer.allowed[k] && !layer.dead[k] && layer.material(k) {
                let open = open_room as f64 - 1.;
                if want.is_none_or(|(b, _)| open > b) {
                    want = Some((open, k));
                }
            }
        }
        assert_eq!(
            best.map(|(open, k)| (open.to_bits(), k)),
            want.map(|(open, k)| (open.to_bits(), k)),
            "the most open cell after a cancelled attempt"
        );
    }

    #[test]
    fn fitted_strokes_stay_within_tolerance_of_every_point() {
        let pts: Vec<Point> = (0..60)
            .map(|i| {
                let a = i as f64 * 0.05;
                if i < 30 {
                    [3. * a.cos(), 3. * a.sin()]
                } else {
                    [3. * 1.45f64.cos() + (a - 1.45), 3. * 1.45f64.sin()]
                }
            })
            .collect();
        let strokes = fit_strokes(&pts, 0.005, 1000., None);
        assert!(strokes.len() < 10, "{}", strokes.len());
        assert!(strokes.iter().any(|s| s.arc.is_some()));
        for p in &pts {
            let near = strokes.iter().any(|s| match s.arc {
                None => {
                    let (d, l) = (
                        [s.b[0] - s.a[0], s.b[1] - s.a[1]],
                        (s.b[0] - s.a[0]).hypot(s.b[1] - s.a[1]),
                    );
                    let t =
                        (((p[0] - s.a[0]) * d[0] + (p[1] - s.a[1]) * d[1]) / (l * l)).clamp(0., 1.);
                    (s.a[0] + t * d[0] - p[0]).hypot(s.a[1] + t * d[1] - p[1]) <= 0.005 + 1e-9
                }
                Some((c, _)) => {
                    ((p[0] - c[0]).hypot(p[1] - c[1]) - (s.a[0] - c[0]).hypot(s.a[1] - c[1])).abs()
                        <= 0.005 + 1e-9
                }
            });
            assert!(near, "{p:?}");
        }
    }

    /// Three points far apart on a tight circle (a front step of 0.95 mm
    /// around a 0.86 mm turn, Core Front roughing at Z41.692): the arc
    /// through them bows 0.14 mm out from the polyline between them. With a
    /// check that refuses it (here: leaving the polyline by more than the
    /// tolerance), the points' own lines are cut instead.
    #[test]
    fn fitted_arcs_stay_within_tolerance_between_points() {
        let (rho, tol) = (0.8644863398607524, 0.0625);
        let pts: Vec<Point> = [0f64, 1.165, 2.33]
            .iter()
            .map(|a| [rho * a.cos(), rho * a.sin()])
            .collect();
        let polyline = |p: Point| {
            pts.windows(2)
                .map(|w| {
                    let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
                    let t = (((p[0] - w[0][0]) * d[0] + (p[1] - w[0][1]) * d[1])
                        / (d[0] * d[0] + d[1] * d[1]))
                        .clamp(0., 1.);
                    (w[0][0] + t * d[0] - p[0]).hypot(w[0][1] + t * d[1] - p[1])
                })
                .fold(f64::INFINITY, f64::min)
        };
        let sample = |s: Stroke, f: f64| match s.arc {
            None => [
                s.a[0] + (s.b[0] - s.a[0]) * f,
                s.a[1] + (s.b[1] - s.a[1]) * f,
            ],
            Some((c, sweep)) => {
                let r = (s.a[0] - c[0]).hypot(s.a[1] - c[1]);
                let a = (s.a[1] - c[1]).atan2(s.a[0] - c[0]) + sweep * f;
                [c[0] + r * a.cos(), c[1] + r * a.sin()]
            }
        };
        let fits = |s: Stroke| (0..=64).all(|k| polyline(sample(s, k as f64 / 64.)) <= tol);
        let fitted = fit_strokes(&pts, tol, 1000., None);
        assert!(
            fitted.iter().any(|&s| !fits(s)),
            "the plain fit no longer bows out here: {fitted:?}"
        );
        let (strokes, refitted) = fit_certifiable(&pts, tol, 1000., None, fits);
        assert_eq!(refitted, 1);
        assert_eq!(strokes.len(), 2);
        for s in strokes {
            for k in 0..=64 {
                let p = sample(s, k as f64 / 64.);
                assert!(
                    polyline(p) <= tol + 1e-9,
                    "{s:?} leaves the polyline at {p:?}"
                );
            }
        }
    }

    /// A pass makes progress only by clearing material in the plan's own
    /// model. Material just beyond the cutter's reach (here a ring of cells
    /// between r and r + c/2 from the centre, which a step's area counts in
    /// part) is never cleared, so cutting the same disk again reports none:
    /// before, a pass that only met such cells counted as progress and Core
    /// Front's layer at Z10.436 replanned the same six passes forever.
    #[test]
    fn a_repeated_cut_clears_nothing() {
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.25,
            nx: 64,
            ny: 64,
        };
        let n = g.nx * g.ny;
        let mut layer = Layer {
            g,
            stock_above: vec![true; n],
            cleared: HeightsGrid::Dense(vec![f64::INFINITY; n]),
            inside: vec![true; n],
            allowed: vec![true; n],
            reachable: vec![true; n],
            room: std::cell::OnceCell::from(vec![100.; n]),
            outside: vec![],
            dead: vec![false; n],
            candidates: vec![],
            thin: vec![],
            skin: vec![],
            z: 0.,
            material_guard: 1e-4,
            journal: vec![],
            bits: MaterialBits::default(),
            open: Default::default(),
            tile_entries: Default::default(),
        };
        layer.sync_bits();
        let (p, r) = ([8., 8.], 3.);
        let before = (0..n).filter(|&k| layer.material(k)).count();
        let first = layer.cut(p, r);
        assert!(first > 0);
        assert_eq!(
            before - first,
            (0..n).filter(|&k| layer.material(k)).count()
        );
        assert_eq!(layer.cut(p, r), 0);
        // Cells already below the layer (no material) are not progress.
        layer.stock_above.fill(false);
        layer.cleared = HeightsGrid::Dense(vec![f64::INFINITY; n]);
        layer.sync_bits();
        assert_eq!(layer.cut(p, r), 0);
    }

    #[test]
    fn a_step_along_a_wall_sees_no_unreachable_material() {
        // Allowed centres end at the row centred on Y4.875; reachable cells
        // (within r - c/2 of an allowed centre, as `build_layer` marks them)
        // end at Y7.75, and the part (stock no centre can cut) stands beyond.
        // Once the reachable band is cleared, a step along the wall meets
        // nothing, though the part's first cell row (Y7.875) lies within the
        // smoothing band of a cutter centred at Y4.9.
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.25,
            nx: 64,
            ny: 64,
        };
        let n = g.nx * g.ny;
        let r = 3.;
        let y = |k: usize| g.center(k)[1];
        let reachable: Vec<bool> = (0..n)
            .map(|k| y(k) <= 4.875 + r - 0.5 * g.c + 1e-9)
            .collect();
        let cleared = reachable
            .iter()
            .map(|&can_reach| if can_reach { 0. } else { f64::INFINITY })
            .collect();
        let mut layer = Layer {
            g,
            stock_above: vec![true; n],
            cleared: HeightsGrid::Dense(cleared),
            inside: vec![true; n],
            allowed: (0..n).map(|k| y(k) <= 5.).collect(),
            reachable,
            room: std::cell::OnceCell::from(vec![100.; n]),
            outside: vec![],
            dead: vec![false; n],
            candidates: vec![],
            thin: vec![],
            skin: vec![],
            z: 0.,
            material_guard: 1e-4,
            journal: vec![],
            bits: MaterialBits::default(),
            open: Default::default(),
            tile_entries: Default::default(),
        };
        layer.sync_bits();
        let (p, q) = ([8., 4.9], [8.9, 4.9]);
        assert!(layer.allowed_at(p) && layer.allowed_at(q));
        // The part's material is there, inside the cutter's smoothing band.
        assert!((0..n).any(|k| layer.material(k) && area(&[g.center(k)], q, r, g.c) > 0.));
        let mut cells = vec![];
        layer.gather(p, r + g.c, &mut cells);
        assert_eq!(area(&cells, q, r, g.c), 0.);
    }

    /// A layer whose material and reachable cells are given (top 10 over a
    /// level at 0), every centre allowed.
    fn layer_of(
        g: Grid,
        material: impl Fn(usize) -> bool,
        reachable: impl Fn(usize) -> bool,
    ) -> Layer {
        let n = g.nx * g.ny;
        let mut layer = Layer {
            g,
            stock_above: (0..n).map(material).collect(),
            cleared: HeightsGrid::Dense(vec![f64::INFINITY; n]),
            inside: vec![true; n],
            allowed: vec![true; n],
            reachable: (0..n).map(reachable).collect(),
            room: std::cell::OnceCell::from(vec![100.; n]),
            outside: vec![],
            dead: vec![false; n],
            candidates: vec![],
            thin: vec![],
            skin: vec![],
            z: 0.,
            material_guard: 1e-4,
            journal: vec![],
            bits: MaterialBits::default(),
            open: Default::default(),
            tile_entries: Default::default(),
        };
        layer.sync_bits();
        layer
    }

    /// Deterministic pseudo-random numbers in 0..1 (SplitMix64).
    struct Random(u64);
    impl Random {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
        }
        fn below(&mut self, n: usize) -> usize {
            ((self.next() * n as f64) as usize).min(n - 1)
        }
    }

    type Found = Option<(usize, [u64; 2], u64)>;
    fn exact(found: Option<(usize, Point, f64)>) -> Found {
        found.map(|(k, q, d)| (k, q.map(f64::to_bits), d.to_bits()))
    }
    /// The definition: scan the disk, keep the first cell of the smallest
    /// distance among those `keep` accepts.
    fn nearest_scan(layer: &Layer, keep: impl Fn(usize) -> bool, p: Point, rad: f64) -> Found {
        let mut nearest: Option<(usize, Point, f64)> = None;
        layer.g.for_disk(p, rad, |k, q, d| {
            if keep(k) && nearest.is_none_or(|(_, _, b)| d < b) {
                nearest = Some((k, q, d));
            }
        });
        exact(nearest)
    }
    fn bits_are_current(layer: &Layer) {
        let g = layer.g;
        for k in 0..g.nx * g.ny {
            let (w, bit) = (
                (k / g.nx) * layer.bits.stride + (k % g.nx) / 64,
                k % g.nx % 64,
            );
            let material = layer.material(k);
            assert_eq!(layer.bits.any[w] >> bit & 1 == 1, material, "cell {k}");
            assert_eq!(
                layer.bits.uncut[w] >> bit & 1 == 1,
                layer.cleared.at(k) > layer.z,
                "cell {k}"
            );
            assert_eq!(
                layer.bits.reach[w] >> bit & 1 == 1,
                material && layer.reachable[k],
                "cell {k}"
            );
        }
    }

    #[test]
    fn disk_rim_excludes_a_center_just_outside_the_radius() {
        // sqrt(1171² + 1176²) / 1024 is strictly greater than this radius.
        let radius = 1.620686895951674;
        let (sure, rim) = Grid::rim_bounds(radius);
        assert!(!Grid::within(
            1171. / 1024.,
            1176. / 1024.,
            radius,
            sure,
            rim
        ));
    }

    /// #202: the searches that read the material bits return exactly what
    /// a scan of the disk returns: the same cell, centre and distance to
    /// the bit, with the scan's choice between cells at equal distance
    /// (queries from cell centres make many), at the edge of the disk and
    /// of the grid, and after cuts and their undoing.
    #[test]
    fn bit_searches_match_a_scan_of_the_disk() {
        let mut random = Random(202);
        let grids = [
            Grid {
                x0: -17.3,
                y0: 4.1,
                c: 0.3,
                nx: 150,
                ny: 97,
            },
            Grid {
                x0: 0.,
                y0: 0.,
                c: 0.25,
                nx: 64,
                ny: 130,
            },
            Grid {
                x0: 1000.7,
                y0: -2000.2,
                c: 0.07,
                nx: 201,
                ny: 77,
            },
        ];
        let (mut compared, mut found, mut tied) = (0, 0, 0);
        for g in grids {
            let n = g.nx * g.ny;
            let r = 20. * g.c;
            let centre = g.center(g.idx(g.nx / 2, g.ny / 2));
            let noise: Vec<f64> = (0..n).map(|_| random.next()).collect();
            let off = |k: usize| {
                let q = g.center(k);
                (q[0] - centre[0]).hypot(q[1] - centre[1])
            };
            type Pattern<'a> = Box<dyn Fn(usize) -> bool + 'a>;
            let patterns: Vec<Pattern> = vec![
                Box::new(|_| false),
                Box::new(|k| noise[k] < 0.004),
                Box::new(|k| noise[k] < 0.5),
                // A straight front along a column, and along a row.
                Box::new(|k| k % g.nx > g.nx / 2 + 21),
                Box::new(|k| k / g.nx < g.ny / 2 - 23),
                // A ring about a cell centre: many cells at equal distance.
                Box::new(|k| off(k) >= r + g.c && off(k) <= r + 2. * g.c),
                Box::new(|k| off(k) > 1.5 * r),
                // One cell exactly a disk radius away along a row.
                Box::new(|k| k == g.idx(g.nx / 2 + 23, g.ny / 2)),
                Box::new(|_| true),
            ];
            for material in &patterns {
                let mut layer = layer_of(g, material, |k| noise[k] > 0.2);
                bits_are_current(&layer);
                for round in 0..3 {
                    for _ in 0..150 {
                        let k = match random.below(3) {
                            0 => g.idx(g.nx / 2, g.ny / 2),
                            _ => random.below(n),
                        };
                        let mut p = g.center(k);
                        if random.below(2) == 0 {
                            p = [
                                p[0] + (random.next() - 0.5) * 3. * g.c,
                                p[1] + (random.next() - 0.5) * 3. * g.c,
                            ];
                        }
                        if random.below(20) == 0 {
                            // Off the grid.
                            p[0] = g.x0 - random.next() * 2. * r;
                        }
                        let rad = match random.below(4) {
                            0 => r + 3. * g.c,
                            1 => 1.5 * r + 2. * g.c,
                            2 => 23. * g.c,
                            _ => random.next() * 2. * r,
                        };
                        let limit = if random.below(2) == 0 {
                            r + g.c
                        } else {
                            random.next() * rad
                        };
                        for reach in [false, true] {
                            let bits = if reach {
                                &layer.bits.reach
                            } else {
                                &layer.bits.any
                            };
                            let keep =
                                |q: usize| layer.material(q) && (!reach || layer.reachable[q]);
                            let want = nearest_scan(&layer, keep, p, rad);
                            assert_eq!(
                                exact(layer.nearest_set(bits, p, rad)),
                                want,
                                "nearest to {p:?} within {rad} on {g:?}"
                            );
                            let mut near = false;
                            let mut ties = 0;
                            layer.g.for_disk(p, rad, |q, _, d| {
                                near |= keep(q) && d <= limit;
                                ties += usize::from(
                                    keep(q) && want.is_some_and(|w| w.2 == d.to_bits()),
                                );
                            });
                            assert_eq!(
                                layer.any_set_within(bits, p, rad, limit),
                                near,
                                "within {limit} of {p:?} in {rad} on {g:?}"
                            );
                            // The disk's cells without their distances.
                            let (mut cells, mut scan) = (vec![], vec![]);
                            layer.g.for_disk_cells(p, rad, |q, c| cells.push((q, c)));
                            layer.g.for_disk(p, rad, |q, c, _| scan.push((q, c)));
                            assert_eq!(cells, scan, "disk at {p:?} of {rad} on {g:?}");
                            // (`gather` checks itself against its scan.)
                            layer.gather(p, rad, &mut vec![]);
                            compared += 1;
                            found += usize::from(want.is_some());
                            tied += usize::from(ties > 1);
                        }
                    }
                    // Cut a few disks, then (last round) undo some of them.
                    let mark = layer.journal.len();
                    for i in 0..4 {
                        let p = g.center(random.below(n));
                        layer.cut(p, r * (0.5 + random.next()));
                        if round == 1 && i == 1 {
                            layer.undo((mark + layer.journal.len()) / 2);
                        }
                    }
                    bits_are_current(&layer);
                }
            }
        }
        // The cases meant to be covered were: answers, and equal distances.
        assert!(
            compared > 20000 && found > compared / 3 && tied > 500,
            "{compared} {found} {tied}"
        );
    }

    /// #192: the queue of start candidates hands them out in the order a
    /// scan of the whole list for the nearest does, candidates at equal
    /// distance and repeated candidates included, and leaves the list in
    /// the same order.
    #[test]
    fn start_queue_takes_candidates_in_the_order_of_a_scan() {
        let g = Grid {
            x0: -3.,
            y0: 2.,
            c: 0.3,
            nx: 40,
            ny: 30,
        };
        let mut random = Random(192);
        for pos in [g.center(g.idx(20, 15)), [1.234, 5.678], [-40., 90.]] {
            let mut layer = layer_of(g, |_| false, |_| true);
            // A ring about the position (equal distances), scattered cells
            // and some of them twice (`revive_thin_starts` may repeat one).
            layer.candidates = (0..g.nx * g.ny)
                .filter(|&k| k % 7 == 3 || (k % g.nx).abs_diff(20) + (k / g.nx).abs_diff(15) == 6)
                .collect();
            for _ in 0..40 {
                let k = layer.candidates[random.below(layer.candidates.len())];
                layer.candidates.push(k);
            }
            let mut list = layer.candidates.clone();
            let mut queue = StartQueue::new(&layer, pos);
            let mut taken = 0;
            loop {
                // The scan, as `plan_pass` did it.
                let want = list
                    .iter()
                    .enumerate()
                    .map(|(i, &k)| {
                        let q = g.center(k);
                        (i, k, (q[0] - pos[0]).hypot(q[1] - pos[1]))
                    })
                    .min_by(|a, b| a.2.total_cmp(&b.2));
                let got = queue.take(&mut layer);
                assert_eq!(got, want.map(|(_, k, _)| k));
                let Some((i, _, _)) = want else { break };
                list.swap_remove(i);
                assert_eq!(layer.candidates, list);
                taken += 1;
            }
            assert!(taken > 200 && layer.candidates.is_empty());
        }
    }

    /// Plan a fixture's first operation against its committed stock, up to
    /// `limit` motions. In a test build every search of the planner checks
    /// itself against the scan it replaced (`candidate_direction`,
    /// `nearest_material`, `StartQueue::take`), so a run is a comparison
    /// of the two on every decision it makes.
    fn plan_checked(text: &str, limit: usize) -> (usize, serde_json::Value) {
        let m: crate::stream::StreamManifest = serde_json::from_str(text).unwrap();
        m.validate().unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = crate::operation::OperationPlan::prepare_with_stock(
            m.operations[0].clone(),
            &m.tools[0],
            &stock,
            m.initial_position_mm,
            1,
            &crate::stock::NEVER,
        )
        .unwrap();
        let mut motions = 0;
        while motions < limit
            && let Some(motion) = plan
                .next_motion_with_stock(&stock, &crate::stock::NEVER)
                .unwrap()
        {
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
            motions += 1;
        }
        (motions, serde_json::to_value(plan.report()).unwrap())
    }

    /// Plan a fixture's first operation up to `limit` motions and say why it
    /// could not be planned: the message an operation refuses with (empty:
    /// it planned to the limit or its end without error).
    fn plan_refusal(text: &str, limit: usize) -> String {
        let m: crate::stream::StreamManifest = serde_json::from_str(text).unwrap();
        m.validate().unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = crate::operation::OperationPlan::prepare_with_stock(
            m.operations[0].clone(),
            &m.tools[0],
            &stock,
            m.initial_position_mm,
            1,
            &crate::stock::NEVER,
        )
        .unwrap();
        let mut motions = 0;
        while motions < limit {
            match plan.next_motion_with_stock(&stock, &crate::stock::NEVER) {
                Ok(None) => return String::new(),
                Ok(Some(motion)) => {
                    let delta = stock
                        .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                        .unwrap();
                    stock.apply_delta(&delta).unwrap();
                    motions += 1;
                }
                Err(e) => return e,
            }
        }
        String::new()
    }

    /// The twelve triangles of a box.
    fn box_triangles(lo: [f64; 3], hi: [f64; 3]) -> Vec<[[f64; 3]; 3]> {
        let v: Vec<[f64; 3]> = (0..8)
            .map(|n| {
                [
                    if n & 1 == 0 { lo[0] } else { hi[0] },
                    if n & 2 == 0 { lo[1] } else { hi[1] },
                    if n & 4 == 0 { lo[2] } else { hi[2] },
                ]
            })
            .collect();
        [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ]
        .iter()
        .flat_map(|q| [[v[q[0]], v[q[1]], v[q[2]]], [v[q[0]], v[q[2]], v[q[3]]]])
        .collect()
    }

    /// An open block's stock on a plate with two bosses and a frame, the
    /// second boss ending at `x`: between it and the frame, which starts at
    /// x = 62, is a channel. `entry` is the entry's kind.
    fn plate_manifest(x: f64, entry: &str) -> serde_json::Value {
        let mut m: serde_json::Value = serde_json::from_str(include_str!(
            "../../fixtures/operations/roughing-open-block.json"
        ))
        .unwrap();
        let mut triangles = box_triangles([0., 0., 0.], [100., 60., 14.]);
        for (lo, hi) in [
            ([8., 8.], [30., 24.]),
            ([40., 6.], [x, 54.]),
            ([62., 30.], [96., 36.]),
            ([62., 50.], [96., 56.]),
            ([62., 30.], [68., 56.]),
            ([90., 30.], [96., 56.]),
        ] {
            triangles.extend(box_triangles([lo[0], lo[1], 0.], [hi[0], hi[1], 21.]));
        }
        let op = &mut m["operations"][0];
        op["target"]["triangles"] = serde_json::to_value(triangles).unwrap();
        op["entry"]["kind"] = entry.into();
        m
    }

    /// The plate whose bosses stand 10 mm apart and 10 mm from the frame: the
    /// 10 mm cutter with its 0.3 mm allowance enters neither channel, and the
    /// mouths of both narrow to nothing between two walls.
    fn plate_with_bosses_manifest() -> serde_json::Value {
        plate_manifest(52., "stock_edge_or_helix")
    }

    /// The plate with a confined 10.8 mm channel between the second boss and
    /// the frame (10.2 mm clear after the allowance on both sides, for a
    /// 10 mm cutter) and an entry that allows no helix.
    fn confined_channel_plate_manifest() -> serde_json::Value {
        plate_manifest(51.2, "stock_edge")
    }

    /// How far `p` lies from the path of a move at one height, in closed form.
    fn distance_to_path(curve: &Curve, p: Point) -> f64 {
        let to = |q: &Vec3| (q[0] - p[0]).hypot(q[1] - p[1]);
        let nearest_end = to(&curve.start()).min(to(&curve.end()));
        match curve {
            Curve::Line { start, end } => {
                let d = [end[0] - start[0], end[1] - start[1]];
                let v = [p[0] - start[0], p[1] - start[1]];
                let t = (v[0] * d[0] + v[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]);
                if (0. ..=1.).contains(&t) {
                    (v[0] - t * d[0]).hypot(v[1] - t * d[1])
                } else {
                    nearest_end
                }
            }
            Curve::Arc {
                start,
                center,
                sweep_rad,
                ..
            }
            | Curve::Helix {
                start,
                center,
                sweep_rad,
                ..
            } => {
                let from = (start[1] - center[1]).atan2(start[0] - center[0]);
                let at = (p[1] - center[1]).atan2(p[0] - center[0]);
                let turned = (sweep_rad.signum() * (at - from)).rem_euclid(TAU);
                if turned <= sweep_rad.abs() {
                    let radius = (start[0] - center[0]).hypot(start[1] - center[1]);
                    ((p[0] - center[0]).hypot(p[1] - center[1]) - radius).abs()
                } else {
                    nearest_end
                }
            }
        }
    }

    /// Plan a manifest's first operation to its end, committing every motion:
    /// its motions and its finished report.
    fn run_to_the_end(value: serde_json::Value) -> (Vec<Motion>, serde_json::Value) {
        let m: crate::stream::StreamManifest = serde_json::from_value(value).unwrap();
        m.validate().unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = crate::operation::OperationPlan::prepare_with_stock(
            m.operations[0].clone(),
            &m.tools[0],
            &stock,
            m.initial_position_mm,
            1,
            &NeverCancelled,
        )
        .unwrap();
        let mut motions = vec![];
        while let Some(motion) = plan
            .next_motion_with_stock(&stock, &NeverCancelled)
            .unwrap()
        {
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
            motions.push(motion);
            assert!(motions.len() < 1500, "unexpectedly many motions");
        }
        plan.finish_report(&NeverCancelled).unwrap();
        let report = serde_json::to_value(plan.report()).unwrap();
        (motions, report)
    }

    /// The level's strokes are all proven within the limit it declares.
    fn every_stroke_is_proven(clearing: &serde_json::Value) {
        assert!(
            clearing["engagement_proved_strokes"].as_u64().unwrap() > 0,
            "expected proved strokes: {clearing}"
        );
        assert!(
            clearing["proven_max_engagement_deg"].as_f64().unwrap()
                <= clearing["engagement_limit_deg"].as_f64().unwrap() + 1e-6,
            "proven engagement exceeded limit: {clearing}"
        );
    }

    /// A plate with two bosses and a frame, in the open block's stock:
    /// links routed around the bosses, goals out of a link's reach, passes
    /// planned again, candidate refreshes. Previously (#309) its corner arcs
    /// could not be resolved by the engagement proof and refused the level;
    /// with G1 arc fitting, narrower replan chunks, and tangential front
    /// roll-ins, every cutting and confined entry stroke is now certified and
    /// proven without hitting an unresolved boundary certificate.
    #[test]
    fn plate_with_bosses_completes_with_every_stroke_proven() {
        let (_, report) = run_to_the_end(plate_with_bosses_manifest());
        let clearing = &report["layers"][0]["clearing"];
        every_stroke_is_proven(clearing);
        assert_eq!(clearing["unproven_air_starts"].as_u64().unwrap(), 0);
    }

    /// With an entry that allows no helix both plates are cleared all round
    /// their bosses, no stroke of it entry motion. Neither channel is what
    /// decides that: the planner has no position in a channel of 10.0 or
    /// 10.8 mm. A pass that runs into the mouth of one, where the two walls
    /// close in, comes to where no width is proven, and the level was refused
    /// there although a pass from another start clears it.
    ///
    /// Checked from the moves alone, on a 0.5 mm raster of the stock: every
    /// point further than 6.5 mm from every boss (the frame taken with the
    /// pocket it encloses) was passed over at the floor. The cutter's centre
    /// can stand on such a point: 5 mm of radius, 0.3 mm of allowance, and
    /// what the steering grid keeps off a wall, under two of its 0.25 mm
    /// cells. The front clears whole cells, by their centres and with strokes
    /// up to a quarter cell off its steps, so 0.1 mm is allowed.
    #[test]
    fn plates_complete_round_their_bosses_where_no_helix_is_allowed() {
        for (x, value) in [
            (52., plate_manifest(52., "stock_edge")),
            (51.2, confined_channel_plate_manifest()),
        ] {
            let (motions, report) = run_to_the_end(value);
            let clearing = &report["layers"][0]["clearing"];
            every_stroke_is_proven(clearing);
            assert!(clearing.get("confined_strokes").is_none(), "{clearing}");
            assert_eq!(clearing["helical_entries"], 0);
            let cuts: Vec<&Curve> = motions
                .iter()
                .filter(|m| m.kind == MoveKind::Cut)
                .map(|m| &m.curve)
                .collect();
            // The level: the 14 mm floor and the guard above it (64 of the
            // operation's 0.01 um tolerances).
            let level = report["layers"][0]["tip_z_mm"].as_f64().unwrap();
            assert!((14. ..14.001).contains(&level), "{level}");
            for cut in &cuts {
                assert_eq!([cut.start()[2], cut.end()[2]], [level, level]);
            }
            let mut checked = 0;
            for j in 0..180 {
                for i in 0..260 {
                    let p = [-14.75 + 0.5 * i as f64, -14.75 + 0.5 * j as f64];
                    let clear = [[8., 8., 30., 24.], [40., 6., x, 54.], [62., 30., 96., 56.]]
                        .iter()
                        .map(|b: &[f64; 4]| {
                            let dx = (b[0] - p[0]).max(p[0] - b[2]).max(0.);
                            let dy = (b[1] - p[1]).max(p[1] - b[3]).max(0.);
                            dx.hypot(dy)
                        })
                        .fold(f64::INFINITY, f64::min);
                    if clear > 6.5 {
                        checked += 1;
                        assert!(
                            cuts.iter().any(|c| distance_to_path(c, p) < 5.1),
                            "x = {x}: nothing passed over {p:?}"
                        );
                    }
                }
            }
            assert!(checked > 10_000, "{checked} points checked");
            // The pocket inside the frame is enclosed: left and named, as is
            // what stays in a channel (counted, not cut).
            assert_eq!(
                clearing["unentered_areas"][0]["reason"], "no_helix_allowed",
                "{clearing}"
            );
            let left = &clearing["geometric_residual_area_mm2"];
            assert!(left.as_f64().unwrap() > 300., "{clearing}");
        }
    }

    /// Whether a stroke ends in the open ground in front of the confined
    /// channel's plate (28 x 30 mm of it, over twice the cutter's width each
    /// way, so passes round it leave material inside).
    fn ends_before_the_channel(motion: &Motion) -> bool {
        let end = motion.curve.end();
        (56. ..84.).contains(&end[0]) && (-10. ..20.).contains(&end[1])
    }

    /// An entry that allows no helix refuses confined material rather than
    /// cutting it as entry motion, and does not claim the material *is*
    /// confined when no query proved a bound (#309).
    ///
    /// The channel of this plate does not confine the planner (see
    /// `plates_complete_round_their_bosses_where_no_helix_is_allowed`), so
    /// the confinement is stated: no bound is found for a stroke that ends
    /// in the ground in front of it. Everything else is proven really.
    #[test]
    fn confined_material_without_a_proven_bound_is_refused_where_no_helix_is_allowed() {
        force_where(ends_before_the_channel, UnresolvedReason::Resolution);
        let error = plan_refusal(&confined_channel_plate_manifest().to_string(), 4000);
        force(None);
        for part in [
            "even steered at half the declared width",
            "may be confined",
            "StockEdgeEntry(helix=None) forbids cutting it as entry motion",
        ] {
            assert!(error.contains(part), "{part:?} not in: {error}");
        }
    }

    /// The StockEdge entry-policy refusal restores the attempt it rejects:
    /// a caller that keeps requesting motions after the error must not be
    /// handed the stroke the refusal rejected. On the confined channel's
    /// plate, with the ground in front of the channel confined as above,
    /// driven through the public `OperationPlan` API with every preceding
    /// motion committed to stock (the review of 6163295).
    ///
    /// The refusal comes last: passes that run into the confined ground end
    /// before it, proven, and are published; no stroke into it ever is.
    #[test]
    fn third_review_stock_edge_refusal_cannot_emit_rejected_cut() {
        let value = confined_channel_plate_manifest();
        let m: crate::stream::StreamManifest = serde_json::from_value(value).unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = crate::operation::OperationPlan::prepare_with_stock(
            m.operations[0].clone(),
            &m.tools[0],
            &stock,
            m.initial_position_mm,
            1,
            &NeverCancelled,
        )
        .unwrap();
        force_where(ends_before_the_channel, UnresolvedReason::Resolution);
        let mut cuts = 0;
        let mut refusals = 0;
        // Passes that ended within two steps (0.75 mm each) of the ground.
        let mut stopped = 0;
        let mut last_cut: Option<Vec3> = None;
        for _ in 0..4000 {
            match plan.next_motion_with_stock(&stock, &NeverCancelled) {
                Err(e) => {
                    assert!(e.contains("forbids cutting it as entry motion"), "{e}");
                    // Asked again, it plans again and refuses again.
                    refusals += 1;
                    if refusals == 3 {
                        break;
                    }
                }
                Ok(Some(motion)) => {
                    assert!(
                        !matches!(motion.kind, MoveKind::Cut | MoveKind::Link | MoveKind::Lead)
                            || !ends_before_the_channel(&motion),
                        "published a stroke no bound was found for: {motion:?}"
                    );
                    if motion.kind == MoveKind::Cut {
                        cuts += 1;
                        last_cut = Some(motion.curve.end());
                    } else if let Some([x, y, _]) = last_cut.take() {
                        let off = [56. - x, x - 84., -10. - y, y - 20.]
                            .into_iter()
                            .fold(f64::NEG_INFINITY, f64::max);
                        stopped += usize::from((0. ..1.5).contains(&off));
                    }
                    let delta = stock
                        .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                        .unwrap();
                    stock.apply_delta(&delta).unwrap();
                }
                Ok(None) => panic!("the level completed without refusing"),
            }
        }
        force(None);
        assert_eq!(refusals, 3);
        assert!(cuts > 100, "{cuts} cuts before the refusal");
        // It did come to the ground, and ended there without cutting into it.
        assert!(stopped > 0, "no pass ended before the ground");
    }

    /// A level refused because neither query settled a stroke's contact says
    /// so to the operator, through the public `OperationPlan` API: where the
    /// stroke is, why each query stopped with the work each did, and that
    /// nothing was cut there instead (#309). No plate is known to need it
    /// any more, so both outcomes are forced.
    #[test]
    fn a_refused_level_says_why_both_queries_stopped() {
        force(Some((UnresolvedReason::Resolution, UnresolvedReason::Work)));
        let error = plan_refusal(&plate_with_bosses_manifest().to_string(), 1500);
        force(None);
        // The level the refusal names is the 14 mm floor and its guard.
        let (_, level) = error.split_once("roughing layer 0 at Z").expect(&error);
        let level: f64 = level.split(',').next().unwrap().parse().unwrap();
        assert!((14. ..14.001).contains(&level), "{level}");
        let at_level =
            format!("onwards at Z{level:.3} is not proven: the query within the limit stopped (");
        for part in [
            "engagement_front: the contact angle of the stroke from (",
            at_level.as_str(),
            // The forced report of `Resolution`, counters and all.
            "nodes 19, support tests 23, index visits 29, depth 2) and the wider query within \
             180 degrees stopped too (",
            reason_text(Some(UnresolvedReason::Resolution)),
            reason_text(Some(UnresolvedReason::Work)),
            "refused rather than cutting it as entry motion",
        ] {
            assert!(error.contains(part), "{part:?} not in: {error}");
        }
        assert!(
            error.find(reason_text(Some(UnresolvedReason::Resolution)))
                < error.find(reason_text(Some(UnresolvedReason::Work))),
            "each reason beside its own query: {error}"
        );
    }

    /// The slot-side entry attempt used by the cancellation regression
    /// below: the fixture's first operation, a committed precut slot, the
    /// layer built on it, and the slot offered for a stock-edge-or-helix
    /// entry beside it.
    fn fourth_review_setup(
        manifest: &mut crate::stream::StreamManifest,
    ) -> Result<(EngagementFrontPlan, Stock), String> {
        let crate::pocket::Operation::AdaptivePocket(mut op) = manifest.operations.remove(0) else {
            panic!("fixture");
        };
        op.pocket.entry = Some(
            serde_json::from_value(serde_json::json!({
                "kind": "stock_edge_or_helix",
                "angle_rad": 0.05235987755982989
            }))
            .unwrap(),
        );
        let mut stock = Stock::new(manifest.stock.height().unwrap().clone())?;
        let mut plan = EngagementFrontPlan::prepare(
            op.pocket,
            &manifest.tools[0],
            stock.spec(),
            manifest.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )?;
        let z = plan.z;
        let (a, b) = ([6., 8.], [10., 8.]);
        let slot = Motion {
            id: 0,
            operation: "precut-slot".into(),
            tool: manifest.tools[0].id.clone(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [a[0], a[1], z],
                end: [b[0], b[1], z],
            },
            feed_mm_min: Some(600.),
            axis: Default::default(),
        };
        let tool = manifest.tools[0].prepare()?;
        let delta = stock.preview_sweep(&tool, &slot, 1., manifest.sweep, &NeverCancelled)?;
        stock.apply_delta(&delta)?;
        plan.build_layer(&stock, &NeverCancelled)?;
        plan.ramp_slots.push((a, b));
        Ok((plan, stock))
    }

    /// A cancellation after the slot-side entry: the attempt is rolled back
    /// to its checkpoint — queue, journal, report and position — so the
    /// resumed motion starts from the last actual tool position, not from
    /// the point the discarded attempt had optimistically advanced to (the
    /// review of 67a7981).
    ///
    /// The signal locates itself instead of trusting a poll count: it fires
    /// only when a poll is taken with the attempt in its follow stage, which
    /// `slot_side_entry` reaches only after the across-slot proof has
    /// succeeded and the position has advanced beside the slot. A candidate
    /// rejected before the attempt — a clearance query that polls and then
    /// turns the entry down — cannot reach that stage, cannot fire the
    /// signal, and leaves the call Ok, which fails this test instead of
    /// passing it. The stage transitions themselves are guarded while this
    /// test is armed: the follow's marker must begin at the advanced marker,
    /// which must begin at the start, so the ordering the assertions rely on
    /// is enforced by the markers, not assumed from the call path. Every
    /// assertion is unconditional: the cancellation is
    /// required and must be the cancellation, no stroke of the discarded
    /// attempt may survive, the position must restore with the attempt, and
    /// the retried planner must produce a motion starting where the tool
    /// actually is.
    #[test]
    fn fourth_review_slot_side_cancel_restores_position() {
        let _stages = tests::SlotSideStages::arm();
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let (mut plan, stock) = fourth_review_setup(&mut m).unwrap();
        let before = plan.position;
        let polls = std::cell::Cell::new(0usize);
        let fired_stage = std::cell::Cell::new(tests::SLOT_SIDE_BEFORE_ADVANCE);
        let error = plan
            .slot_side_entry([10., 9.], &stock, &|| {
                let stage = tests::SLOT_SIDE_STAGE.with(|c| c.get());
                polls.set(polls.get() + 1);
                if stage == tests::SLOT_SIDE_IN_FOLLOW {
                    fired_stage.set(stage);
                    return true;
                }
                false
            })
            .expect_err("the slot-side attempt must cancel inside its follow");
        assert!(
            polls.get() > 0,
            "the signal must have been polled at a real cancellation point"
        );
        assert_eq!(
            fired_stage.get(),
            tests::SLOT_SIDE_IN_FOLLOW,
            "the cancellation must fire at a poll the follow takes, \
             after the position advance beside the slot"
        );
        assert!(
            error.contains("cancel"),
            "the failure must be the cancellation, not another defect: {error}"
        );
        assert_eq!(
            plan.pending.len(),
            0,
            "no stroke of the cancelled attempt may survive"
        );
        assert_eq!(
            plan.position, before,
            "the rollback must restore the position with the attempt"
        );
        // The resumed planning is ordinary; disarm the guards before it, so
        // the retry's own entries are not held to the observed attempt's
        // stage sequence.
        drop(_stages);
        let resumed = plan
            .next_motion_with_stock(&stock, &NeverCancelled)
            .expect("the retry after cancellation must not error");
        let motion = resumed.expect("the retry must plan a motion to resume with");
        assert_eq!(
            motion.curve.start(),
            before,
            "resumed motion must start at the last actual tool position"
        );
    }

    #[test]
    fn open_block_plan_matches_the_scans_at_every_decision() {
        let (motions, report) = plan_checked(
            include_str!("../../fixtures/operations/roughing-open-block.json"),
            usize::MAX,
        );
        let clearing = &report["layers"][0]["clearing"];
        assert_eq!(clearing["strategy"], "engagement_front");
        let passes = clearing["passes"].as_u64().unwrap();
        assert!(motions > 50 && passes >= 3, "{motions} {passes}");
    }

    #[test]
    fn frustum_plan_matches_the_scans_at_every_decision() {
        // The first passes of each of the first layers of the benchmark's
        // `roughing-adaptive` part (the whole run is the benchmark's).
        let (motions, _) = plan_checked(
            include_str!("../../fixtures/operations/roughing-adaptive.json"),
            600,
        );
        assert_eq!(motions, 600);
    }

    /// #202: growing the set cells by a disk answers "is a set cell within
    /// this distance" exactly as the distance transform compared with the
    /// distance does: on whole grids and on windows of them (set cells
    /// outside a window unseen), for distances that fall exactly on cell
    /// distances (3, 4, 5 cells) and between them, either comparison.
    #[test]
    fn grown_bits_match_the_distance_transform() {
        let mut random = Random(7);
        let mut compared = 0;
        for (nx, ny, c) in [
            (150, 97, 0.3),
            (64, 130, 0.25),
            (201, 40, 0.07),
            (70, 70, 1. / 6.),
        ] {
            let g = Grid {
                x0: -3.3,
                y0: 9.1,
                c,
                nx,
                ny,
            };
            let n = nx * ny;
            for density in [0., 0.0005, 0.01, 0.3] {
                // The reachable bits are the set cells here.
                let set: Vec<bool> = (0..n).map(|_| random.next() < density).collect();
                let layer = layer_of(g, |_| true, |k| set[k]);
                for _ in 0..6 {
                    let (i0, j0) = (random.below(nx), random.below(ny));
                    let (i1, j1) = (i0 + random.below(nx - i0), j0 + random.below(ny - j0));
                    let (i, j) = if random.below(3) == 0 {
                        ([0, nx - 1], [0, ny - 1])
                    } else {
                        ([i0, i1], [j0, j1])
                    };
                    let w = Grid {
                        x0: g.x0 + i[0] as f64 * c,
                        y0: g.y0 + j[0] as f64 * c,
                        c,
                        nx: i[1] - i[0] + 1,
                        ny: j[1] - j[0] + 1,
                    };
                    let mask: Vec<bool> = (0..w.nx * w.ny)
                        .map(|k| set[g.idx(i[0] + k % w.nx, j[0] + k / w.nx)])
                        .collect();
                    let distance = edt(&w, &mask, &NeverCancelled).expect("uncancelled");
                    for t in [
                        0.,
                        c,
                        3. * c,
                        5. * c,
                        2f64.sqrt() * c,
                        (0.2 + 12. * random.next()) * c,
                        20. * c + c,
                        20. * c - 0.6,
                    ] {
                        for inclusive in [false, true] {
                            let near = cells2_within(c, t, inclusive)
                                .map(|d2| {
                                    Near::new(
                                        &layer.bits.reach,
                                        layer.bits.stride,
                                        i,
                                        j,
                                        d2,
                                        &NeverCancelled,
                                    )
                                })
                                .transpose()
                                .expect("uncancelled");
                            for (k, &d) in distance.iter().enumerate() {
                                let want = if inclusive { d <= t } else { d < t };
                                let got = near
                                    .as_ref()
                                    .is_some_and(|n| n.at(i[0] + k % w.nx, j[0] + k / w.nx));
                                assert_eq!(got, want, "cell {k} of {i:?} {j:?}, within {t}");
                            }
                            compared += 1;
                        }
                    }
                }
            }
        }
        assert!(compared > 1000);
    }

    /// #192: the load sums take a square root only for the cells whose
    /// count depends on it, and return what the formula over every cell
    /// returns, to the bit (each checks itself against the formula in a
    /// test build): cells exactly half a cell inside and outside the
    /// cutter and a cell and a half outside it included.
    #[test]
    fn load_sums_match_their_formulas() {
        let mut random = Random(26);
        for (r, c) in [(1., 0.05), (6., 1. / 6.), (5., 0.25), (0.3, 0.25)] {
            let g = Grid {
                x0: -2. * r,
                y0: -2. * r,
                c,
                nx: (4. * r / c) as usize + 1,
                ny: (4. * r / c) as usize + 1,
            };
            let mut cells: Vec<Point> = (0..g.nx * g.ny).map(|k| g.center(k)).collect();
            for _ in 0..200 {
                let centre = cells[random.below(g.nx * g.ny)];
                let p = if random.below(2) == 0 {
                    centre
                } else {
                    [random.next() - 0.5, random.next() - 0.5]
                };
                // Cells on the edges of the smoothing bands, exactly.
                for edge in [r - 0.5 * c, r + 0.5 * c, r + 1.5 * c, r + 2.5 * c, r] {
                    cells.push([p[0] + edge, p[1]]);
                    cells.push([p[0], p[1] - edge]);
                    cells.push([p[0] + 0.6 * edge, p[1] + 0.8 * edge]);
                }
                let a = std::f64::consts::TAU * random.next();
                let prev = [p[0] - 0.3 * r * a.cos(), p[1] - 0.3 * r * a.sin()];
                assert!(area(&cells, p, r, c) > 0.);
                assert!(step_load(&cells, p, [a.cos(), a.sin()], r, c).0 > 0.);
                assert!(fresh_cells(&cells, prev, p, r, c) > 0.);
                cells.truncate(g.nx * g.ny);
            }
        }
    }

    /// The bounded shortest-path set holds exactly the cells whose shortest
    /// path over set cells is within the bound (distances by relaxing every
    /// cell until nothing changes).
    #[test]
    fn cells_within_matches_relaxed_distances() {
        let mut random = Random(11);
        for (cols, rows, density, bound) in [
            (64, 9, 0.6, 7300),
            (128, 40, 0.7, 31700),
            (192, 30, 0.8, 55100),
            (64, 3, 0.9, 12200),
        ] {
            let words = cols / 64;
            for _ in 0..12 {
                let mut pass = vec![0u64; words * rows];
                for j in 0..rows {
                    for i in 0..cols {
                        if random.next() < density {
                            pass[j * words + i / 64] |= 1 << (i % 64);
                        }
                    }
                }
                let start = (random.below(cols), random.below(rows));
                pass[start.1 * words + start.0 / 64] |= 1 << (start.0 % 64);
                let set = |bits: &[u64], i: usize, j: usize| {
                    bits[j * words + i / 64] >> (i % 64) & 1 == 1
                };
                let mut dist = vec![u64::MAX / 2; cols * rows];
                dist[start.1 * cols + start.0] = 0;
                loop {
                    let mut changed = false;
                    for j in 0..rows {
                        for i in 0..cols {
                            if !set(&pass, i, j) {
                                continue;
                            }
                            for dj in -1i64..=1 {
                                for di in -1i64..=1 {
                                    let (a, b) = (i as i64 + di, j as i64 + dj);
                                    if (di, dj) == (0, 0)
                                        || a < 0
                                        || b < 0
                                        || a >= cols as i64
                                        || b >= rows as i64
                                    {
                                        continue;
                                    }
                                    let step = if di != 0 && dj != 0 {
                                        LINK_DIAGONAL
                                    } else {
                                        1024
                                    };
                                    let d = dist[b as usize * cols + a as usize] + step;
                                    if d < dist[j * cols + i] {
                                        dist[j * cols + i] = d;
                                        changed = true;
                                    }
                                }
                            }
                        }
                    }
                    if !changed {
                        break;
                    }
                }
                let within =
                    cells_within(&pass, words, start, bound, &NeverCancelled).expect("uncancelled");
                let mut inside = 0;
                for j in 0..rows {
                    for i in 0..cols {
                        let d = dist[j * cols + i];
                        assert_eq!(set(&within, i, j), d <= bound, "{i} {j}: {d}");
                        inside += usize::from(d <= bound);
                    }
                }
                assert!(inside >= 1);
                // With nothing in the way, the distance is `link_distance`.
                let open = vec![u64::MAX; words * rows];
                let within =
                    cells_within(&open, words, start, bound, &NeverCancelled).expect("uncancelled");
                for j in 0..rows {
                    for i in 0..cols {
                        let d = link_distance(i.abs_diff(start.0), j.abs_diff(start.1));
                        assert_eq!(set(&within, i, j), d <= bound);
                    }
                }
            }
        }
    }

    /// A run of ones added at once is the ones added in turn, to the bit:
    /// from sums with a fraction just under and over powers of two too.
    #[test]
    fn add_ones_matches_adding_one_at_a_time() {
        let mut random = Random(5);
        for round in 0..4000 {
            let x = match round % 5 {
                0 => 0.,
                1 => random.next(),
                2 => (1u64 << random.below(13)) as f64 - random.next() * 3.,
                3 => random.next() * 5000.,
                _ => (random.below(4096) as f64) + random.next() * 1e-9,
            }
            .max(0.);
            let n = random.below(3000);
            let mut want = x;
            for _ in 0..n {
                want += 1.;
            }
            assert_eq!(add_ones(x, n).to_bits(), want.to_bits(), "{x} + {n}");
        }
    }

    /// The sums over a step's cells are the formulas' sums over all the
    /// gathered cells, to the bit, for every centre a step length from the
    /// point the cells were prepared for.
    #[test]
    fn step_sums_match_their_formulas() {
        let mut random = Random(27);
        for (r, c, ds) in [
            (1., 0.05, 0.15),
            (6., 1. / 6., 0.72),
            (6., 0.25, 0.9),
            (5., 0.25, 0.75),
        ] {
            let g = Grid {
                x0: -2. * r,
                y0: -2. * r,
                c,
                nx: (4. * r / c) as usize + 1,
                ny: (4. * r / c) as usize + 1,
            };
            let all: Vec<Point> = (0..g.nx * g.ny).map(|k| g.center(k)).collect();
            let (mut runs, mut near) = (0, vec![]);
            for _ in 0..60 {
                let p = [random.next() - 0.5, random.next() - 0.5];
                // Material on one side of a line through the cutter.
                let (a, cut) = (std::f64::consts::TAU * random.next(), random.next() * r);
                let cells: Vec<Point> = all
                    .iter()
                    .copied()
                    .filter(|q| (q[0] - p[0]) * a.cos() + (q[1] - p[1]) * a.sin() > cut - r)
                    .filter(|q| (q[0] - p[0]).hypot(q[1] - p[1]) <= r + ds + 3. * c)
                    .collect();
                step_cells(&cells, p, ds, r, c, &mut near);
                runs += near
                    .iter()
                    .filter(|cell| matches!(cell, LoadCell::Full(n) if *n > 1))
                    .count();
                for _ in 0..26 {
                    let t = std::f64::consts::TAU * random.next();
                    let (u, q) = (
                        [t.cos(), t.sin()],
                        [p[0] + ds * t.cos(), p[1] + ds * t.sin()],
                    );
                    assert_eq!(
                        area_of(&near, q, r, c).to_bits(),
                        area_plain(&cells, q, r, c).to_bits()
                    );
                    let (got, want) = (
                        step_load_of(&near, q, u, r, c),
                        step_load_plain(&cells, q, u, r, c),
                    );
                    assert_eq!(
                        (got.0.to_bits(), got.1.to_bits()),
                        (want.0.to_bits(), want.1.to_bits())
                    );
                }
            }
            assert!(runs > 100, "{runs}");
        }
    }

    /// The load sums take every distance with `hypot`. The root of the sum of
    /// the squares can be the next number to it, and the steering bisects on
    /// these sums, so one bit of one of them can move a path. The formulas are
    /// written out here once more, with either distance, so that nothing the
    /// sums and their references share can change both.
    #[test]
    fn load_sums_measure_every_distance_with_hypot() {
        type Distance = fn(f64, f64) -> f64;
        fn sums(cells: &[Point], p: Point, u: Point, r: f64, c: f64, far: Distance) -> [u64; 2] {
            let (mut inside, mut first, mut second) = (0f64, 0f64, 0f64);
            for q in cells {
                let v = [q[0] - p[0], q[1] - p[1]];
                let d = far(v[0], v[1]);
                let within = ((r - d) / c + 0.5).clamp(0., 1.);
                inside += within;
                if v[0] * u[0] + v[1] * u[1] >= 0. {
                    let one = ((r + c - d) / c + 0.5).clamp(0., 1.);
                    let two = ((r + 2. * c - d) / c + 0.5).clamp(0., 1.);
                    first += one - within;
                    second += two - one;
                }
            }
            let near = first * c / (r + c / 2.);
            let next = second * c / (r + 1.5 * c);
            let contact = near - 0.5 * (next - near).max(0.);
            [(inside * c * c).to_bits(), contact.to_bits()]
        }
        let mut random = Random(761);
        // Sums that `(x * x + y * y).sqrt()` and a 1-ULP distance shift change.
        let mut changed = [0; 2];
        let mut perturbed = [0; 2];
        for (r, c, ds) in [(1., 0.05, 0.15), (6., 1. / 6., 0.72), (5., 0.25, 0.75)] {
            let n = (2. * r / c) as i64;
            for _ in 0..40 {
                let p = [random.next() - 0.5, random.next() - 0.5];
                // Material all round, here and there a cell of it missing.
                let mut cells = vec![];
                for (i, j) in (-n..n).flat_map(|i| (-n..n).map(move |j| (i, j))) {
                    if random.next() < 0.9 {
                        cells.push([(i as f64 + 0.5) * c, (j as f64 + 0.5) * c]);
                    }
                }
                let mut near = vec![];
                step_cells(&cells, p, ds, r, c, &mut near);
                for _ in 0..8 {
                    let t = std::f64::consts::TAU * random.next();
                    let u = [t.cos(), t.sin()];
                    let q = [p[0] + ds * u[0], p[1] + ds * u[1]];
                    let want = sums(&cells, q, u, r, c, f64::hypot);
                    let bits = |load: (f64, f64)| [load.0.to_bits(), load.1.to_bits()];
                    assert_eq!(bits(step_load_of(&near, q, u, r, c)), want);
                    assert_eq!(bits(step_load(&cells, q, u, r, c)), want);
                    assert_eq!(area_of(&near, q, r, c).to_bits(), want[0]);
                    assert_eq!(area(&cells, q, r, c).to_bits(), want[0]);
                    let root = sums(&cells, q, u, r, c, |x, y| (x * x + y * y).sqrt());
                    for (n, (a, b)) in changed.iter_mut().zip(root.iter().zip(&want)) {
                        *n += usize::from(a != b);
                    }
                    let nudged = sums(&cells, q, u, r, c, |x, y| x.hypot(y).next_up());
                    for (n, (a, b)) in perturbed.iter_mut().zip(nudged.iter().zip(&want)) {
                        *n += usize::from(a != b);
                    }
                }
            }
        }
        // A 1-ULP distance shift must change both sums on every platform.
        assert!(perturbed.iter().all(|&n| n > 0), "{perturbed:?}");
        // On Windows MSVC, UCRT's `hypot` produced identical results to
        // `(x * x + y * y).sqrt()` across these test inputs (`changed == [0, 0]`),
        // so only require the `sqrt` divergence where the platform libm differs.
        if !cfg!(all(target_os = "windows", target_env = "msvc")) {
            assert!(changed.iter().all(|&n| n > 0), "{changed:?}");
        }
    }

    /// A link search that leaves out the steps from which the goal is out of
    /// the limit against the one that makes them all (`link_search_whole`):
    /// round obstacles, over open windows with many ways of one length, and
    /// for goals just inside and just outside the limit.
    #[test]
    fn a_link_search_without_hopeless_steps_is_the_whole_one() {
        let mut random = Random(7610);
        let (mut links, mut none, mut left_out) = (0, 0, 0);
        for round in 0..240 {
            let size = [
                3 + (random.next() * 60.) as usize,
                3 + (random.next() * 40.) as usize,
            ];
            let n = size[0] * size[1];
            let (start, goal) = (random.below(n), random.below(n));
            // Every third window is open; every third has walls across it with
            // two gaps as far from the middle row, the rest scattered cells.
            let blocked: Vec<bool> = (0..n)
                .map(|k| {
                    let (i, j) = (k % size[0], k / size[0]);
                    match round % 3 {
                        0 => false,
                        1 => i % 9 == 4 && j != 1 && j + 2 != size[1],
                        _ => random.next() < 0.3,
                    }
                })
                .collect();
            // Near the start more cells may be entered, as in `routed_link`.
            let enter = |i: usize, j: usize, d: f64| {
                let k = j * size[0] + i;
                k == goal || !blocked[k] || (d < 3. && k.is_multiple_of(2))
            };
            let open = link_search_whole(size, start, goal, f64::INFINITY, enter);
            let bare = link_distance(
                (start % size[0]).abs_diff(goal % size[0]),
                (start / size[0]).abs_diff(goal / size[0]),
            ) as f64
                / 1024.;
            let mut limits = vec![f64::INFINITY, 0., bare, 1.5 * bare, 20. * random.next()];
            if let Some(at) = open.2 {
                let way = open.0[goal];
                for d in [at, way] {
                    limits.extend([d, d.next_down().max(0.), d.next_up()]);
                    for off in [1e-9, 0.5 / 1024., 1. / 1024., 2.5 / 1024., 0.3, 1.] {
                        limits.extend([(d - off).max(0.), d + off]);
                    }
                }
            }
            for limit in limits {
                let whole = link_search_whole(size, start, goal, limit, enter);
                let heap = std::collections::BinaryHeap::<(std::cmp::Reverse<u64>, usize)>::new();
                let buckets = LinkBuckets::default();
                let found = link_search(buckets, size, start, goal, limit, enter, &NeverCancelled)
                    .expect("uncancelled");
                let by_heap = link_search(heap, size, start, goal, limit, enter, &NeverCancelled)
                    .expect("uncancelled");
                for search in [&found, &by_heap] {
                    assert_link_search_is_whole(search, &whole, size, (start, goal), limit);
                    let linked = |s: &LinkSearch| s.0[goal].is_finite() && s.0[goal] <= limit;
                    assert_eq!(linked(search), linked(&whole));
                    if linked(&whole) {
                        assert_eq!(search.0[goal].to_bits(), whole.0[goal].to_bits());
                        let (mut a, mut b) = (goal, goal);
                        while a != start {
                            (a, b) = (search.1[a], whole.1[b]);
                            assert_eq!(a, b, "the cells behind the goal");
                        }
                    }
                }
                if whole.0[goal].is_finite() && whole.0[goal] <= limit {
                    links += 1;
                } else {
                    none += 1;
                }
                let entered = |s: &LinkSearch| s.0.iter().filter(|d| d.is_finite()).count();
                left_out += entered(&whole) - entered(&found);
            }
        }
        assert!(links > 500 && none > 500, "{links} links, {none} without");
        assert!(left_out > 1000, "{left_out}");
    }

    /// The contact a step reads off the grid against its closed form. The
    /// cutter's centre runs on a circle of radius `path` round O and all
    /// within `front` of O is cleared, so the rim meets material from the
    /// point straight out from O to the angle phi where
    /// front^2 = path^2 + r^2 + 2 path r cos(phi). For one path and phi, 24
    /// places on the grid: single readings scatter by some degrees with where
    /// the cells fall, and the steering's own bisection meets them all, so it
    /// is their mean that must be true. (The nearest ring alone reads 3.4 to
    /// 7.3 degrees too much on the two tighter paths.)
    #[test]
    fn a_steps_contact_is_read_at_the_rim_where_the_front_curves() {
        for (r, c) in [(5., 0.25), (6., 0.25), (2., 0.1)] {
            for path in [0.4 * r, 0.7 * r, 1.5 * r] {
                for phi in [30f64, 45., 64.] {
                    let front =
                        (path * path + r * r + 2. * path * r * phi.to_radians().cos()).sqrt();
                    let mut error = 0.;
                    for place in 0..24 {
                        let t = TAU * place as f64 / 24. + 0.03;
                        let p = [0.11 * c * place as f64, 0.07 * c * place as f64];
                        let o = [p[0] - path * t.cos(), p[1] - path * t.sin()];
                        let n = ((r + 3. * c) / c) as i64 + 4;
                        let cells: Vec<Point> = (-n..n)
                            .flat_map(|i| (-n..n).map(move |j| (i, j)))
                            .map(|(i, j)| [(i as f64 + 0.5) * c, (j as f64 + 0.5) * c])
                            .filter(|q| (q[0] - o[0]).hypot(q[1] - o[1]) > front)
                            .collect();
                        let (_, contact) = step_load(&cells, p, [-t.sin(), t.cos()], r, c);
                        error += (contact.to_degrees() - phi) / 24.;
                    }
                    assert!(
                        error.abs() < 2.,
                        "r {r}, c {c}, path {path}, {phi} degrees: read {error:+.2} off"
                    );
                }
            }
        }
    }

    #[test]
    fn floor_and_ceil_match_the_library() {
        let mut random = Random(3);
        let mut values = vec![
            0.,
            -0.,
            0.5,
            -0.5,
            1.,
            -1.,
            4e15,
            -4e15,
            1e300,
            f64::INFINITY,
        ];
        for _ in 0..20000 {
            let scale = [1., 1e3, 1e9, 3.9e15, 1e-9][random.below(5)];
            let x = (random.next() - 0.5) * 2. * scale;
            values.extend([x, x.round(), x.round() + 0.5, x.round() - 1e-9]);
        }
        for x in values {
            assert_eq!(floor(x).to_bits(), x.floor().to_bits(), "floor {x}");
            assert_eq!(ceil(x).to_bits(), x.ceil().to_bits(), "ceil {x}");
        }
        assert!(floor(f64::NAN).is_nan() && ceil(f64::NAN).is_nan());
    }

    // --- Forced query outcomes for #309's acceptance (test-only hooks; no
    // --- production knob): the limit and wider queries come back unresolved
    // --- with chosen reasons and counters, for a chosen number of queries.

    /// Where the fourth_review slot-side cancellation stands in its attempt:
    /// 0 up to the position advance beside the slot, 1 from that advance on,
    /// 2 once the follow that the advance feeds has begun. The regression's
    /// signal fires only at a poll read at 2, so a candidate rejected before
    /// the attempt can neither trigger the cancellation nor pass the test.
    pub(super) const SLOT_SIDE_BEFORE_ADVANCE: u8 = 0;
    pub(super) const SLOT_SIDE_ADVANCED: u8 = 1;
    pub(super) const SLOT_SIDE_IN_FOLLOW: u8 = 2;

    /// Which strokes a forced outcome is for.
    type StrokePick = fn(&Motion) -> bool;

    thread_local! {
        /// Test-only branch counters: rollback calls in the wall paths, and
        /// whole-loop wall cuts (`Wall::Whole`, as a pocket's wall pass).
        pub(super) static REVIEW_ROLLBACKS: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
        pub(super) static REVIEW_WALL_LOOPS: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
        pub(super) static REVIEW_WALL_RUNS: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
        /// The slot-side attempt's stage marker, set by the guarded
        /// `#[cfg(test)]` transitions in `slot_side_entry` (at the position
        /// advance) and `follow` (at its start); read by the fourth_review
        /// regression's signal.
        pub(super) static SLOT_SIDE_STAGE: std::cell::Cell<u8> =
            const { std::cell::Cell::new(SLOT_SIDE_BEFORE_ADVANCE) };
        /// Whether the guarded stages are enforced for the fourth_review
        /// regression: hooks in ordinary tests must not touch them.
        static SLOT_SIDE_ARMED: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
        static REVIEW_REASONS: std::cell::Cell<Option<(UnresolvedReason, UnresolvedReason)>> =
            const { std::cell::Cell::new(None) };
        static FORCED_QUERIES: std::cell::Cell<usize> =
            const { std::cell::Cell::new(usize::MAX) };
        static FORCED_SKIP: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
        /// The strokes `force_where` forces (None: all of them).
        static FORCED_STROKES: std::cell::Cell<Option<StrokePick>> =
            const { std::cell::Cell::new(None) };
    }

    /// One guarded stage transition of the fourth_review slot-side
    /// regression (test-only hooks in `slot_side_entry` and `follow`, no
    /// production reading): while the regression is armed, each stage must
    /// begin at the one before it — `BEFORE_ADVANCE`, then `ADVANCED`, then
    /// `IN_FOLLOW` — so the ordering its assertions rely on is enforced by
    /// these markers themselves and not assumed from the call path. A
    /// transition taken out of order fails loudly; unarmed hooks do not
    /// touch the stage.
    pub(super) fn slot_side_stage(expected: u8, next: u8) {
        SLOT_SIDE_ARMED.with(|armed| {
            if !armed.get() {
                return;
            }
            SLOT_SIDE_STAGE.with(|stage| {
                assert_eq!(
                    stage.get(),
                    expected,
                    "slot-side stage out of order: the {next} transition requires the attempt at {expected}, found {}",
                    stage.get()
                );
                stage.set(next);
            });
        });
    }

    /// Arms the guarded stages for one scope. Dropping disarms, so a failed
    /// assertion cannot leave unrelated tests on the thread under guards.
    pub(super) struct SlotSideStages;
    impl SlotSideStages {
        pub(super) fn arm() -> SlotSideStages {
            SLOT_SIDE_STAGE.with(|c| c.set(SLOT_SIDE_BEFORE_ADVANCE));
            SLOT_SIDE_ARMED.with(|c| c.set(true));
            SlotSideStages
        }
    }
    impl Drop for SlotSideStages {
        fn drop(&mut self) {
            SLOT_SIDE_ARMED.with(|c| c.set(false));
        }
    }

    /// The reasons to force for a query of `motion`, and one query fewer left
    /// to force. Queries before `FORCED_SKIP` answer really, so a test can
    /// prove an earlier stroke and force a later one.
    pub(super) fn review_reasons(motion: &Motion) -> Option<(UnresolvedReason, UnresolvedReason)> {
        if FORCED_STROKES
            .with(|f| f.get())
            .is_some_and(|forced| !forced(motion))
        {
            return None;
        }
        let skip = FORCED_SKIP.with(|s| s.get());
        if skip > 0 {
            FORCED_SKIP.with(|s| s.set(skip - 1));
            return None;
        }
        let reasons = REVIEW_REASONS.with(|r| r.get())?;
        let left = FORCED_QUERIES.with(|l| l.get());
        if left == 0 {
            return None;
        }
        FORCED_QUERIES.with(|l| l.set(left - 1));
        Some(reasons)
    }

    /// Force every query to come back unresolved with these reasons.
    fn force(reasons: Option<(UnresolvedReason, UnresolvedReason)>) {
        force_after(0, reasons);
    }

    /// Force the queries from the `skip`th on (0: all of them).
    fn force_after(skip: usize, reasons: Option<(UnresolvedReason, UnresolvedReason)>) {
        FORCED_SKIP.with(|s| s.set(skip));
        FORCED_QUERIES.with(|l| l.set(usize::MAX));
        FORCED_STROKES.with(|f| f.set(None));
        REVIEW_REASONS.with(|r| r.set(reasons));
    }

    /// Force the queries of the strokes `forced` names, and answer every
    /// other really: material confined where the test says it is, however
    /// often and in whatever order the planner tries it.
    fn force_where(forced: fn(&Motion) -> bool, reason: UnresolvedReason) {
        force(Some((reason, reason)));
        FORCED_STROKES.with(|f| f.set(Some(forced)));
    }

    /// An unresolved report with the reason and distinct non-zero counters,
    /// so a test can see the counters travel with the outcome.
    pub(super) fn forced_report(reason: UnresolvedReason) -> EngagementReport {
        let (nodes, support, visits, depth) = match reason {
            UnresolvedReason::Work => (11, 13, 17, 1),
            UnresolvedReason::Resolution => (19, 23, 29, 2),
            UnresolvedReason::Depth => (31, 37, 41, 3),
        };
        EngagementReport {
            status: EngagementStatus::Unresolved,
            upper_angle_deg: 360.,
            reason: Some(reason),
            nodes,
            support_tests: support,
            index_visits: visits,
            maximum_depth: depth,
        }
    }

    /// The wider query's outcome, overridden to unresolved with `reason`: its
    /// own counters stand, because the override replaces what the query
    /// concluded, not the work it did.
    pub(super) fn forced_report_over(
        reason: UnresolvedReason,
        mut report: EngagementReport,
    ) -> EngagementReport {
        report.status = EngagementStatus::Unresolved;
        report.upper_angle_deg = 360.;
        report.reason = Some(reason);
        report
    }

    /// A plan on the adaptive-pocket fixture with one short cutting stroke
    /// queued, proved with both queries forced unresolved.
    fn review_proof(reason: UnresolvedReason, wider: UnresolvedReason) -> EngagementFrontPlan {
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let crate::pocket::Operation::AdaptivePocket(mut op) = m.operations.remove(0) else {
            panic!("fixture");
        };
        op.pocket.entry = Some(
            serde_json::from_value(serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }))
            .unwrap(),
        );
        let stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = EngagementFrontPlan::prepare(
            op.pocket,
            &m.tools[0],
            stock.spec(),
            m.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )
        .unwrap();
        plan.queue(
            Curve::Line {
                start: [6., 6., 8.],
                end: [6.1, 6., 8.],
            },
            MoveKind::Cut,
            None,
        );
        force(Some((reason, wider)));
        let result = plan.prove(&stock, 0, 0, true, &NeverCancelled);
        force(None);
        assert!(result.unwrap().is_none());
        plan
    }

    #[test]
    fn review_work_exhaustion_must_not_authorize_entry() {
        let plan = review_proof(UnresolvedReason::Work, UnresolvedReason::Work);
        assert_ne!(
            plan.pending[0].1,
            MoveKind::Lead,
            "{:?}",
            plan.report.diagnostics
        );
        // The stroke stays as it was queued, and the outcome carries both
        // queries' reasons and counters for the refusal.
        assert_eq!(plan.pending[0].1, MoveKind::Cut);
        let u = plan.unresolved.as_ref().expect("an unresolved stroke");
        assert_eq!(u.limit.reason, Some(UnresolvedReason::Work));
        assert_eq!(u.limit.nodes, 11);
        assert_eq!(u.wider.reason, Some(UnresolvedReason::Work));
    }

    #[test]
    fn review_depth_exhaustion_must_not_authorize_entry() {
        let plan = review_proof(UnresolvedReason::Depth, UnresolvedReason::Depth);
        assert_ne!(
            plan.pending[0].1,
            MoveKind::Lead,
            "{:?}",
            plan.report.diagnostics
        );
        let u = plan.unresolved.as_ref().expect("an unresolved stroke");
        assert_eq!(u.wider.reason, Some(UnresolvedReason::Depth));
        // The limit query's forced counters travel with the outcome; the
        // wider override replaces what the query concluded, not the work it
        // did.
        assert_eq!(u.limit.reason, Some(UnresolvedReason::Depth));
        assert_eq!(u.limit.maximum_depth, 3);
    }

    #[test]
    fn review_diagnostic_must_name_wider_query_reason() {
        let plan = review_proof(UnresolvedReason::Resolution, UnresolvedReason::Work);
        assert!(
            plan.report
                .diagnostics
                .iter()
                .any(|s| s.contains("work budget")),
            "{:?}",
            plan.report.diagnostics
        );
    }

    #[test]
    fn a_refused_slot_side_entry_restores_its_attempt() {
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let crate::pocket::Operation::AdaptivePocket(mut op) = m.operations.remove(0) else {
            panic!("fixture");
        };
        op.pocket.entry = Some(
            serde_json::from_value(serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }))
            .unwrap(),
        );
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut plan = EngagementFrontPlan::prepare(
            op.pocket,
            &m.tools[0],
            stock.spec(),
            m.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )
        .unwrap();
        let z = plan.z;
        let (a, b, q) = ([6., 8.], [10., 8.], [10., 9.]);
        let slot = Motion {
            id: 0,
            operation: "precut-slot".into(),
            tool: m.tools[0].id.clone(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [a[0], a[1], z],
                end: [b[0], b[1], z],
            },
            feed_mm_min: Some(600.),
            axis: Default::default(),
        };
        let tool = m.tools[0].prepare().unwrap();
        let delta = stock
            .preview_sweep(&tool, &slot, 1., m.sweep, &NeverCancelled)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        plan.ramp_slots.push((a, b));

        let pending_before = plan.pending.len();
        let report_before = serde_json::to_value(&plan.report).unwrap();
        let material_before = material_cells(&plan);
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let error = plan
            .slot_side_entry(q, &stock, &NeverCancelled)
            .expect_err("the slot-side proof is refused");
        force(None);
        assert!(error.contains("refused rather than cutting"), "{error}");
        assert_eq!(plan.pending.len(), pending_before, "the queue is restored");
        assert_eq!(
            material_cells(&plan),
            material_before,
            "the grid is restored"
        );
        assert_eq!(
            serde_json::to_value(&plan.report).unwrap(),
            report_before,
            "the report is restored"
        );
    }

    #[test]
    fn review_cached_entry_scan_must_observe_cancel() {
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.1,
            nx: 400,
            ny: 400,
        };
        let mut layer = layer_of(g, |_| true, |_| true);
        layer.most_open(1., &NeverCancelled).unwrap();
        layer.dead.fill(true);
        let result = layer.most_open(1., &CancelAfter(AtomicUsize::new(0)));
        assert!(
            result.is_err(),
            "160000 cached cells scanned despite cancellation: {result:?}"
        );
    }

    #[test]
    fn a_level_whose_wider_query_stops_unresolved_is_refused() {
        for reason in [
            UnresolvedReason::Work,
            UnresolvedReason::Depth,
            UnresolvedReason::Resolution,
        ] {
            let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
                "../../fixtures/operations/adaptive-pocket.json"
            ))
            .unwrap();
            m.validate().unwrap();
            let tool = m.tools[0].prepare().unwrap();
            let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
            let mut op = m.operations.remove(0);
            if let crate::pocket::Operation::AdaptivePocket(ref mut adaptive) = op {
                adaptive.path_strategy = crate::adaptive::AdaptivePathStrategy::EngagementFront;
            }
            let mut plan = crate::operation::OperationPlan::prepare_with_stock(
                op,
                &m.tools[0],
                &stock,
                m.initial_position_mm,
                1,
                &crate::stock::NEVER,
            )
            .unwrap();
            force(Some((reason, reason)));
            let error = loop {
                match plan.next_motion_with_stock(&stock, &crate::stock::NEVER) {
                    Err(error) => break error,
                    Ok(Some(motion)) => {
                        let delta = stock
                            .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                            .unwrap();
                        stock.apply_delta(&delta).unwrap();
                    }
                    Ok(None) => panic!("the level completed without refusing"),
                }
            };
            force(None);
            assert!(error.contains(reason_text(Some(reason))), "{error}");
            assert!(error.contains("refused rather than cutting"), "{error}");
        }
    }

    #[test]
    fn a_recorded_proof_replays_with_its_reason_and_counters() {
        let mut plan = {
            let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
                "../../fixtures/operations/adaptive-pocket.json"
            ))
            .unwrap();
            let crate::pocket::Operation::AdaptivePocket(mut op) = m.operations.remove(0) else {
                panic!("fixture");
            };
            op.pocket.entry = Some(
                serde_json::from_value(serde_json::json!({
                    "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
                }))
                .unwrap(),
            );
            let stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
            let mut plan = EngagementFrontPlan::prepare(
                op.pocket,
                &m.tools[0],
                stock.spec(),
                m.initial_position_mm,
                0.5,
                true,
                &NeverCancelled,
            )
            .unwrap();
            plan.queue(
                Curve::Line {
                    start: [6., 6., 8.],
                    end: [6.1, 6., 8.],
                },
                MoveKind::Cut,
                None,
            );
            (plan, stock)
        };
        // The first proof is forced unresolved and recorded; the hook stays
        // forced so the replay check compares like with like.
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let first = plan.0.prove(&plan.1, 0, 0, false, &NeverCancelled).unwrap();
        assert!(first.is_some(), "an unresolved stroke fails the pass");
        let recorded = plan.0.proof_memo.strokes[0]
            .2
            .as_ref()
            .expect("recorded")
            .clone();
        assert_eq!(recorded.reason, Some(UnresolvedReason::Work));
        assert_eq!(recorded.nodes, 11);
        // The same queue again: the record replays instead of computing, and
        // the outcome is the same unresolved one, counters included.
        let before = SHORTCUTS.with(|taken| taken.get()[0]);
        let again = plan.0.prove(&plan.1, 0, 0, false, &NeverCancelled).unwrap();
        let after = SHORTCUTS.with(|taken| taken.get()[0]);
        force(None);
        assert!(again.is_some());
        assert!(after > before, "the recorded proof was not replayed");
        assert_eq!(plan.0.proof_memo.strokes[0].2.as_ref().unwrap(), &recorded);
    }

    #[test]
    fn a_proven_prefix_stands_and_an_unproven_suffix_fails_the_pass() {
        let (mut plan, stock) = {
            let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
                "../../fixtures/operations/adaptive-pocket.json"
            ))
            .unwrap();
            let crate::pocket::Operation::AdaptivePocket(mut op) = m.operations.remove(0) else {
                panic!("fixture");
            };
            op.pocket.entry = Some(
                serde_json::from_value(serde_json::json!({
                    "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
                }))
                .unwrap(),
            );
            let stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
            let mut plan = EngagementFrontPlan::prepare(
                op.pocket,
                &m.tools[0],
                stock.spec(),
                m.initial_position_mm,
                0.5,
                true,
                &NeverCancelled,
            )
            .unwrap();
            // Above the stock the first stroke's query proves really (in
            // air); the second is forced unresolved: the prefix stands, the
            // suffix fails the pass.
            plan.queue(
                Curve::Line {
                    start: [6., 6., 12.],
                    end: [6.1, 6., 12.],
                },
                MoveKind::Cut,
                None,
            );
            plan.queue(
                Curve::Line {
                    start: [6.1, 6., 12.],
                    end: [6.2, 6., 12.],
                },
                MoveKind::Cut,
                None,
            );
            (plan, stock)
        };
        force_after(1, Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let failed = plan.prove(&stock, 0, 0, false, &NeverCancelled).unwrap();
        force(None);
        let (at, detail) = failed.expect("the suffix fails the pass");
        assert_eq!(at, [6.1, 6.], "the failure is at the second stroke");
        assert!(detail.contains("work budget"), "{detail}");
        // The prefix's proof is recorded, and so is the suffix's unresolved
        // outcome, reason and all: the retry reads it from the memo.
        assert!(plan.proof_memo.strokes[0].2.is_some());
        let suffix = plan.proof_memo.strokes[1].2.as_ref().expect("recorded");
        assert_eq!(suffix.reason, Some(UnresolvedReason::Work));
        assert_eq!(suffix.nodes, 11);
    }

    #[test]
    fn a_cancelled_report_is_an_error_and_publishes_nothing() {
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        m.validate().unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut op = m.operations.remove(0);
        if let crate::pocket::Operation::AdaptivePocket(ref mut adaptive) = op {
            adaptive.path_strategy = crate::adaptive::AdaptivePathStrategy::EngagementFront;
        }
        let crate::pocket::Operation::AdaptivePocket(mut pocket) = op else {
            panic!("fixture");
        };
        pocket.pocket.entry = Some(
            serde_json::from_value(serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }))
            .unwrap(),
        );
        let mut plan = EngagementFrontPlan::prepare(
            pocket.pocket,
            &m.tools[0],
            stock.spec(),
            m.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )
        .unwrap();
        while let Some(motion) = plan
            .next_motion_with_stock(&stock, &NeverCancelled)
            .unwrap()
        {
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        // A report whose scan is cancelled is an error, and publishes no
        // residual: the status stays pending, not half-estimated.
        assert!(
            plan.finish_report(&CancelAfter(AtomicUsize::new(1)))
                .is_err()
        );
        assert_eq!(
            plan.report.geometric_residual_status,
            crate::pocket::ResidualStatus::Pending
        );
        // The uncancelled report answers, and is published.
        plan.finish_report(&NeverCancelled).unwrap();
        assert_eq!(
            plan.report.geometric_residual_status,
            crate::pocket::ResidualStatus::Estimated
        );
    }

    #[test]
    fn an_area_reported_unentered_is_excluded_from_the_entry_search() {
        // The adaptive pocket is one enclosed area a helix fits: with the
        // helix allowed it is usable, and with `StockEdgeEntry`
        // (helix=None) it is reported `no_helix_allowed` and excluded.
        let plan_with = |entry: serde_json::Value| -> EngagementFrontPlan {
            let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
                "../../fixtures/operations/adaptive-pocket.json"
            ))
            .unwrap();
            let crate::pocket::Operation::AdaptivePocket(mut p) = m.operations.remove(0) else {
                panic!("fixture");
            };
            p.pocket.entry = Some(serde_json::from_value(entry).unwrap());
            let stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
            let mut plan = EngagementFrontPlan::prepare(
                p.pocket,
                &m.tools[0],
                stock.spec(),
                m.initial_position_mm,
                0.5,
                true,
                &NeverCancelled,
            )
            .unwrap();
            plan.build_layer(&stock, &NeverCancelled).unwrap();
            plan.note_unentered(&NeverCancelled).unwrap();
            plan
        };
        // Every start the entry search still offers, consumed one by one.
        let starts = |plan: &mut EngagementFrontPlan| -> Vec<Point> {
            let g = plan.layer.as_ref().unwrap().g;
            let need = plan.grid_clearance(g.c);
            let mut proposed = vec![];
            while let Some((_, k)) = plan
                .layer
                .as_ref()
                .unwrap()
                .most_open(need, &NeverCancelled)
                .unwrap()
            {
                proposed.push(g.center(k));
                plan.layer.as_mut().unwrap().dead[k] = true;
            }
            proposed
        };

        // The helix is allowed: the area is not reported, and its starts
        // stand.
        let mut plan = plan_with(serde_json::json!({
            "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
        }));
        assert!(
            plan.report.unentered_areas.is_empty(),
            "{:?}",
            plan.report.unentered_areas
        );
        let usable = starts(&mut plan);
        assert!(!usable.is_empty(), "a usable area offers starts");

        // The helix is forbidden: the area is reported, and the entry search
        // never proposes a start in it again.
        let mut plan = plan_with(serde_json::json!({ "kind": "stock_edge" }));
        let areas = &plan.report.unentered_areas;
        assert_eq!(areas.len(), 1, "{areas:?}");
        assert_eq!(areas[0].reason, "no_helix_allowed");
        let layer = plan.layer.as_ref().unwrap();
        let material_before = (0..layer.stock_above.len())
            .filter(|&k| layer.material(k))
            .count();
        let excluded = starts(&mut plan);
        assert!(
            excluded.is_empty(),
            "starts offered inside the reported area: {excluded:?}"
        );
        // Dead is not cleared: the material stands and is counted as before.
        let layer = plan.layer.as_ref().unwrap();
        let material_after = (0..layer.stock_above.len())
            .filter(|&k| layer.material(k))
            .count();
        assert_eq!(material_before, material_after);
    }

    /// A plan on the fixture pocket with the level's passes run and
    /// committed, its wall phase left for the caller (`walls_done`), so a
    /// test can attempt the walls itself under a forced outcome. The stock
    /// carries a pre-cut band at the level's depth: it gives a
    /// `StockEdgeEntry` (helix=None) admitted passes, and leaves the wall
    /// offsets beside it partly in proven-clear air, so the wall runs have
    /// real air gaps (`Wall::Run`) and the wall entry is genuinely admitted
    /// where the passes cleared.
    fn pocket_with_walls_pending(
        entry: serde_json::Value,
        runs: bool,
    ) -> (EngagementFrontPlan, Stock) {
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        for y in [5.1f64, 9.5, 11., 12.5, 14., 15.5, 17., 20.9] {
            let pre = Motion {
                id: 0,
                operation: "pre".into(),
                tool: m.tools[0].id.clone(),
                feed_mm_min: Some(100.),
                kind: MoveKind::Cut,
                curve: Curve::Line {
                    start: [3.5, y, 8.],
                    end: [22.5, y, 8.],
                },
                axis: Default::default(),
            };
            let delta = stock
                .preview_sweep(&tool, &pre, 1., m.sweep, &crate::stock::NEVER)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        let crate::pocket::Operation::AdaptivePocket(mut p) = m.operations.remove(0) else {
            panic!("fixture");
        };
        p.pocket.entry = Some(serde_json::from_value(entry).unwrap());
        let mut plan = EngagementFrontPlan::prepare(
            p.pocket,
            &m.tools[0],
            stock.spec(),
            m.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )
        .unwrap()
        .with_wall_runs(runs);
        // The wall phase is the caller's; the passes run and commit here.
        plan.walls_done = true;
        while let Some(motion) = plan
            .next_motion_with_stock(&stock, &NeverCancelled)
            .unwrap()
        {
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        (plan, stock)
    }

    fn material_cells(plan: &EngagementFrontPlan) -> usize {
        let layer = plan.layer.as_ref().unwrap();
        (0..layer.stock_above.len())
            .filter(|&k| layer.material(k))
            .count()
    }

    #[test]
    fn a_rolled_back_wall_loop_marks_nothing() {
        // `StockEdgeEntry` (helix=None) leaves the wall loop no entry motion:
        // an unproven wall loop rolls back and is skipped, and marks nothing
        // (#311). The wall entry is genuinely admitted here (the passes
        // cleared beside it), so the skipped attempt is a proven-failed one,
        // not a no-entry skip.
        let (mut plan, stock) =
            pocket_with_walls_pending(serde_json::json!({ "kind": "stock_edge" }), false);
        plan.finish_report(&NeverCancelled).unwrap();
        let before = material_cells(&plan);
        let reported_before = plan.report.geometric_residual_area_mm2;
        let pending_before = plan.pending.len();
        tests::REVIEW_ROLLBACKS.with(|c| c.set(0));
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        plan.plan_walls(&stock, &NeverCancelled).unwrap();
        force(None);
        assert!(
            tests::REVIEW_ROLLBACKS.with(|c| c.get()) > 0,
            "the fixture never reached the rollback branch"
        );
        assert_eq!(plan.report.wall_passes, 0, "{:?}", plan.report.diagnostics);
        assert!(
            plan.report.wall_passes_skipped >= 1,
            "{:?}",
            plan.report.diagnostics
        );
        assert_eq!(plan.pending.len(), pending_before, "the queue is restored");
        assert_eq!(material_cells(&plan), before, "the grid is restored");
        assert_eq!(
            plan.report.geometric_residual_area_mm2, reported_before,
            "a rolled-back wall attempt changes no report"
        );
    }

    #[test]
    fn a_wall_loop_whose_wider_query_stops_on_work_is_refused() {
        // With an entry that allows entry motion, an unproven wall loop is
        // the confined retry: a wider query that stops on `Work` refuses the
        // level rather than entering (#309), in wall mode like in a pass.
        let (mut plan, stock) = pocket_with_walls_pending(
            serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }),
            false,
        );
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let pending_before = plan.pending.len();
        let report_before = serde_json::to_value(&plan.report).unwrap();
        let error = plan
            .plan_walls(&stock, &NeverCancelled)
            .expect_err("the wall loop is refused");
        force(None);
        assert!(error.contains("work budget"), "{error}");
        assert!(error.contains("refused rather than cutting"), "{error}");
        // The refused attempt leaves nothing behind: the queue and the
        // report are as they were, so a rejected attempt cannot become an
        // emittable queue on the next call (#309).
        assert_eq!(plan.pending.len(), pending_before, "the queue is restored");
        assert_eq!(
            serde_json::to_value(&plan.report).unwrap(),
            report_before,
            "the report is restored"
        );
    }

    #[test]
    fn a_refused_operation_never_publishes_the_rejected_moves() {
        // After a proof refusal, calling the plan again must re-plan and
        // refuse again - never drain the rejected queue as motions (#309).
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        m.validate().unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut op = m.operations.remove(0);
        if let crate::pocket::Operation::AdaptivePocket(ref mut adaptive) = op {
            adaptive.path_strategy = crate::adaptive::AdaptivePathStrategy::EngagementFront;
        }
        let mut plan = crate::operation::OperationPlan::prepare_with_stock(
            op,
            &m.tools[0],
            &stock,
            m.initial_position_mm,
            1,
            &crate::stock::NEVER,
        )
        .unwrap();
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let first = loop {
            match plan.next_motion_with_stock(&stock, &crate::stock::NEVER) {
                Err(error) => break error,
                Ok(Some(motion)) => {
                    let delta = stock
                        .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                        .unwrap();
                    stock.apply_delta(&delta).unwrap();
                }
                Ok(None) => panic!("the level completed without refusing"),
            }
        };
        assert!(first.contains("refused rather than cutting"), "{first}");
        // The rejected moves are not published on the calls that follow,
        // with the stock properly committed as the caller would.
        for _ in 0..1000 {
            match plan.next_motion_with_stock(&stock, &crate::stock::NEVER) {
                Err(_) => break,
                Ok(Some(motion)) => {
                    assert_ne!(
                        motion.kind,
                        MoveKind::Cut,
                        "a refused operation published an unproven cut: {motion:?}"
                    );
                    let delta = stock
                        .preview_sweep(&tool, &motion, 1., m.sweep, &crate::stock::NEVER)
                        .unwrap();
                    stock.apply_delta(&delta).unwrap();
                }
                Ok(None) => break,
            }
        }
        force(None);
    }

    #[test]
    fn link_reach_observes_cancel_after_its_dilation() {
        // The signal fires after `Near::new`'s dilation: the pass mask and
        // the reachable-area search must not run to the end regardless.
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.1,
            nx: 400,
            ny: 400,
        };
        let layer = layer_of(g, |_| false, |_| true);
        let cancel = CancelAfter(AtomicUsize::new(g.ny.div_ceil(64)));
        let result = layer.link_reach((0, 0), 0.01, 0, [0, 399], [0, 399], 100., &cancel);
        assert!(
            result.is_err(),
            "the whole reachable-area search ran after the signal fired"
        );
    }

    #[test]
    fn the_entry_sort_observes_cancel_after_collection() {
        // The signal fires once the candidates are collected: the sort must
        // not publish an order (or an answer) past it.
        let g = Grid {
            x0: 0.,
            y0: 0.,
            c: 0.1,
            nx: 400,
            ny: 400,
        };
        let layer = layer_of(g, |_| true, |_| true);
        let polls = layer.bits.any.len().div_ceil(512);
        let cancel = CancelAfter(AtomicUsize::new(polls));
        let result = layer.most_open(1., &cancel);
        assert!(
            result.is_err(),
            "160000 candidates sorted after the signal fired: {result:?}"
        );
    }

    #[test]
    fn the_entry_sort_has_bounded_cancellation_and_the_same_order() {
        let mut cells: Vec<_> = (0..20_000).map(|k| (((k * 7919) % 97) as f64, k)).collect();
        let mut expected = cells.clone();
        expected.sort_unstable_by(OpenOrder::order);
        sort_open_cells(&mut cells, &NeverCancelled).unwrap();
        assert_eq!(cells, expected);

        // Two fixed-size runs finish, then the signal fires. The sort must
        // observe it before sorting the whole 20,000-cell collection.
        let mut cancelled = expected;
        let signal = CancelAfter(AtomicUsize::new(4));
        assert!(
            sort_open_cells(&mut cancelled, &signal).is_err(),
            "the candidate sort ran to completion past cancellation"
        );
    }

    #[test]
    fn a_rolled_back_wall_run_marks_nothing() {
        // The pre-cut bands produce real `Wall::Run` pieces. A forced
        // unresolved proof on one of them refuses, rolls that run back, and
        // marks nothing (#309/#311).
        let (mut plan, stock) = pocket_with_walls_pending(
            serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }),
            true,
        );
        plan.finish_report(&NeverCancelled).unwrap();
        let before = material_cells(&plan);
        let pending_before = plan.pending.len();
        let report_before = serde_json::to_value(&plan.report).unwrap();
        tests::REVIEW_WALL_RUNS.with(|c| c.set(0));
        force(Some((UnresolvedReason::Work, UnresolvedReason::Work)));
        let error = plan
            .plan_wall_runs(&stock, &NeverCancelled)
            .expect_err("the unproven Wall::Run is refused");
        force(None);
        assert!(error.contains("refused rather than cutting"), "{error}");
        assert!(
            tests::REVIEW_WALL_RUNS.with(|c| c.get()) > 0,
            "the fixture never reached Wall::Run"
        );
        assert_eq!(plan.report.wall_passes, 0, "{:?}", plan.report.diagnostics);
        assert_eq!(plan.pending.len(), pending_before, "the queue is restored");
        assert_eq!(material_cells(&plan), before, "the grid is restored");
        assert_eq!(
            serde_json::to_value(&plan.report).unwrap(),
            report_before,
            "a rolled-back run changes no report"
        );
    }

    #[test]
    fn a_committed_wall_run_marks_the_skin_it_cut() {
        // The pre-cut bands leave real air gaps along the wall offsets, so
        // the runs are `Wall::Run` pieces, not a whole loop.
        let (mut plan, stock) = pocket_with_walls_pending(
            serde_json::json!({
                "kind": "stock_edge_or_helix", "angle_rad": 0.05235987755982989
            }),
            true,
        );
        plan.finish_report(&NeverCancelled).unwrap();
        let before = material_cells(&plan);
        tests::REVIEW_WALL_RUNS.with(|c| c.set(0));
        plan.plan_wall_runs(&stock, &NeverCancelled).unwrap();
        assert!(
            tests::REVIEW_WALL_RUNS.with(|c| c.get()) > 0,
            "no Wall::Run branch was exercised"
        );
        assert!(
            material_cells(&plan) < before,
            "a committed run marks the skin it cut; the report reads this \
             grid (see the square and curved pocket regressions)"
        );
    }
    #[test]
    fn tiled_front_matches_distances_and_entry_order_across_seams_and_rollback() {
        let g = Grid {
            x0: -2.4,
            y0: 8.1,
            c: 0.1,
            nx: 521,
            ny: 259,
        };
        // Material abuts or crosses both tile boundaries, including the short
        // final row and column. One patch is outside the reachable set.
        let mut layer = layer_of(
            g,
            |k| {
                let (i, j) = (k % g.nx, k / g.nx);
                (246..=269).contains(&i) || j > 249 || (i > 504 && j < 12)
            },
            |k| k % g.nx < 517,
        );
        layer.cleared = HeightsGrid::filled(g.nx * g.ny, f64::INFINITY, true);
        layer.room = std::cell::OnceCell::from(
            (0..g.nx * g.ny)
                .map(|k| ((k % 31) + 1) as f32)
                .collect::<Vec<_>>(),
        );
        layer.sync_bits();
        let radius = 0.68;
        let check = |layer: &Layer| {
            let (_, oracle) = EngagementFrontPlan::refresh_scan(layer, radius);
            assert!(!oracle.is_empty());
            assert_eq!(
                front_tiles::candidates(layer, radius, &NeverCancelled).unwrap(),
                oracle
            );
        };
        check(&layer);
        let need = 0.5;
        let mut entries = entry_tiles::EntryTiles::build(&layer, need, &NeverCancelled).unwrap();
        let winner = entries.best(&layer, &NeverCancelled).unwrap().unwrap();
        assert_eq!(
            Some(winner),
            layer.most_open(need, &NeverCancelled).unwrap()
        );
        layer.cut(g.center(winner.1), radius);
        layer.cut(g.center(g.idx(256, 255)), radius);
        check(&layer);
        assert_eq!(
            entries.best(&layer, &NeverCancelled).unwrap(),
            layer.most_open(need, &NeverCancelled).unwrap()
        );
        layer.undo(0);
        entries.reopen(&layer, winner.1);
        assert_eq!(entries.best(&layer, &NeverCancelled).unwrap(), Some(winner));
        check(&layer);
        assert!(front_tiles::candidates(&layer, radius, &|| true).is_err());
    }

    fn bounded_grid_plan(
        side: f64,
        vertices: Option<serde_json::Value>,
    ) -> (EngagementFrontPlan, Stock) {
        grid_plan(side, vertices, 5.)
    }

    /// `bounded_grid_plan` on a stock of cells about `cell` mm wide.
    fn grid_plan(
        side: f64,
        vertices: Option<serde_json::Value>,
        cell: f64,
    ) -> (EngagementFrontPlan, Stock) {
        let mut value: serde_json::Value = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        value["stock"]["min_mm"] = serde_json::json!([0., 0., 0.]);
        value["stock"]["max_mm"] = serde_json::json!([side, side, 10.]);
        value["stock"]["cell_size_mm"] = cell.into();
        if let Some(vertices) = vertices {
            value["operations"][0]["region"]["components"][0]["outer"]["vertices"] = vertices;
        }
        let m: crate::stream::StreamManifest = serde_json::from_value(value).unwrap();
        let crate::pocket::Operation::AdaptivePocket(op) = m.operations[0].clone() else {
            panic!("fixture changed")
        };
        let mut op = op.pocket;
        op.entry = Some(PocketEntry::StockEdgeOrHelix(
            crate::entry::HelicalEntry::default(),
        ));
        let spec = m.stock.height().unwrap();
        let plan = EngagementFrontPlan::prepare(
            op,
            &m.tools[0],
            spec,
            m.initial_position_mm,
            1.5,
            true,
            &crate::stock::NEVER,
        )
        .unwrap();
        (plan, Stock::new(spec.clone()).unwrap())
    }

    #[test]
    fn cancelling_entry_classification_cannot_admit_an_enclosed_stock_edge_start_on_retry() {
        let (mut plan, stock) = bounded_grid_plan(25., None);
        plan.entry = serde_json::from_value(serde_json::json!({"kind": "stock_edge"})).unwrap();
        plan.refuse_unentered = true;
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let cancelled = plan.next_motion_with_stock(&stock, &|| true).unwrap_err();
        assert!(cancelled.contains("cancelled"), "{cancelled}");
        for _ in 0..2 {
            let refusal = plan
                .next_motion_with_stock(&stock, &NeverCancelled)
                .unwrap_err();
            assert!(refusal.contains("the entry allows no helix"), "{refusal}");
            assert_eq!(plan.report.motions, 0);
        }
    }

    #[test]
    fn bounded_steering_grid_keeps_fitting_grids_exactly_and_large_stock_resolution() {
        let (mut small, stock) = bounded_grid_plan(25., None);
        let g = small.grid_for(&stock).unwrap();
        let c = stock.cell_widths_mm()[0] / (stock.cell_widths_mm()[0] / 0.1).ceil();
        let margin = 3. * small.r + small.op.radial_allowance_mm + 24. * c;
        let x0 = -(margin / c).ceil() * c;
        let n = ((25. + margin - x0) / c).ceil() as usize;
        assert_eq!(
            g,
            Grid {
                x0,
                y0: x0,
                c,
                nx: n,
                ny: n
            }
        );
        assert!(
            !small
                .report
                .diagnostics
                .iter()
                .any(|s| s.contains("bounded to"))
        );

        let (mut large, stock) = bounded_grid_plan(1000., None);
        let grid = large.grid_for(&stock).unwrap();
        assert_eq!(grid.c, c);
        assert!(grid.nx * grid.ny < 200_000);
        let bounds = large.guides.source_region().bounds().unwrap();
        for axis in 0..2 {
            let origin = [grid.x0, grid.y0][axis];
            let size = [grid.nx, grid.ny][axis];
            assert!(origin <= bounds[axis] - margin);
            assert!(origin + size as f64 * c >= bounds[axis + 2] + margin);
            let index = (origin - x0) / c;
            assert!((index - index.round()).abs() < 1e-9);
        }
        assert!(
            large
                .report
                .diagnostics
                .iter()
                .any(|s| s.contains("unchanged"))
        );
    }

    #[test]
    fn bounded_steering_grid_encloses_arc_extrema_and_checks_the_active_region_budget() {
        // The two vertices have x=10; the semicircles reach x=0 and x=20.
        let (mut circle, stock) = bounded_grid_plan(
            1000.,
            Some(serde_json::json!([[10., 0., 1.], [10., 20., 1.]])),
        );
        let g = circle.grid_for(&stock).unwrap();
        let margin = 3. * circle.r + circle.op.radial_allowance_mm + 24. * g.c;
        assert!(g.x0 <= -margin && g.x0 + g.nx as f64 * g.c >= 20. + margin);
        let (mut whole, stock) = bounded_grid_plan(
            1000.,
            Some(serde_json::json!([
                [0., 0., 0.],
                [1000., 0., 0.],
                [1000., 1000., 0.],
                [0., 1000., 0.]
            ])),
        );
        let grid =
            crate::resources::with_memory_budget(12 << 30, || whole.grid_for(&stock)).unwrap();
        assert!(grid.nx * grid.ny > DENSE_CELLS);
        let error =
            crate::resources::with_memory_budget(1 << 20, || whole.grid_for(&stock)).unwrap_err();
        assert!(error.contains("CAMLIB_MEMORY_BUDGET_BYTES"), "{error}");
    }

    #[test]
    fn upstream_walks_around_open_concave_front_without_sagitta_abort() {
        // An open concave arc of radius 3.5*r inside a square pocket: old
        // `step = 0.5*r` had concave sagitta 0.134*r >> c and aborted on step 0.
        let (mut plan, stock) = bounded_grid_plan(
            40.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [38., 2., 0.],
                [38., 38., 0.],
                [2., 38., 0.]
            ])),
        );
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let r = plan.r;
        // Clear a semicircular bay opening onto the bottom edge (x in 14..26, y <= 20)
        // so the front forms an open concave arch around (20, 20).
        {
            let layer = plan.layer.as_mut().unwrap();
            for deg in 0..=180 {
                let rad = (deg as f64).to_radians();
                for s in 0..=15 {
                    let rho = (s as f64 / 15.) * 2.5 * r;
                    layer.cut([20. + rho * rad.cos(), 18. + rho * rad.sin()], r);
                }
            }
            // Also clear a flat corridor below y = 18 so the arch is open at both ends.
            for ix in 0..=40 {
                let x = 14. + 12. * (ix as f64 / 40.);
                for iy in 0..=20 {
                    let y = 10. + 8. * (iy as f64 / 20.);
                    layer.cut([x, y], r);
                }
            }
        }
        plan.refresh(&NeverCancelled).unwrap();
        let g = plan.layer.as_ref().unwrap().g;
        // Pick a valid candidate near the apex of the concave arch (y > 20).
        let apex = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .copied()
            .filter_map(|k| {
                let p = g.center(k);
                let dir = plan.candidate_direction(k)?;
                (p[1] > 21.5 && (p[0] - 20.).abs() < 1.5).then_some((k, p, dir))
            })
            .next()
            .expect("candidate on concave arch");
        let (uk, _) = plan.upstream(apex.0, apex.2, &NeverCancelled).unwrap();
        let up = g.center(uk);
        let walked = metallic::hypot(up[0] - apex.1[0], up[1] - apex.1[1]);
        assert!(
            walked > r,
            "upstream should walk around the concave arch (> r={r}), walked {walked:.3} mm from {:?} to {up:?}",
            apex.1
        );
    }

    #[test]
    fn follow_light_graze_approach_engages_instead_of_stranding_candidate() {
        let (mut plan, stock) = bounded_grid_plan(
            30.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [28., 2., 0.],
                [28., 28., 0.],
                [2., 28., 0.]
            ])),
        );
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let r = plan.r;
        // Clear a central circular opening of radius 3*r.
        {
            let layer = plan.layer.as_mut().unwrap();
            for ix in -20..=20 {
                for iy in -20..=20 {
                    let dx = ix as f64 * 0.2;
                    let dy = iy as f64 * 0.2;
                    if dx * dx + dy * dy <= (2.0 * r) * (2.0 * r) {
                        layer.cut([15. + dx, 15. + dy], r);
                    }
                }
            }
        }
        plan.refresh(&NeverCancelled).unwrap();
        let g = plan.layer.as_ref().unwrap().g;
        // Find a candidate standing > r + 2.2*c from material (where one `ds` step
        // straight into material grazes 0 < a0 < 0.25*target).
        let standoff_start = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .copied()
            .filter_map(|k| {
                let p = g.center(k);
                let dir = plan.candidate_direction(k)?;
                let (d, _) = plan.nearest_material(p, r + 3. * g.c)?;
                (d > r + 2.2 * g.c).then_some((p, dir))
            })
            .next()
            .expect("candidate standing > r + 2.2*c from front");
        let side = if plan.climb { 1. } else { -1. };
        let heading = metallic::atan2(side * standoff_start.1[0], -side * standoff_start.1[1]);
        let (pts, cut_any, _) = plan
            .follow(
                standoff_start.0,
                heading,
                PassEntry::Standoff,
                (1., PROOF_CHUNK),
                &NeverCancelled,
            )
            .unwrap();
        assert!(
            cut_any && pts.len() >= 2,
            "light-graze approach must engage and cut from {:?} (got cut_any={cut_any}, len={})",
            standoff_start.0,
            pts.len()
        );
    }

    #[test]
    fn adaptive_pocket_distance_refresh_eliminates_mid_level_lifts() {
        let (mut plan, mut stock) = bounded_grid_plan(26., None);
        let value: serde_json::Value = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let m: crate::stream::StreamManifest = serde_json::from_value(value).unwrap();
        let tool = m.tools[0].prepare().unwrap();
        while let Some(motion) = plan
            .next_motion_with_stock(&stock, &NeverCancelled)
            .unwrap()
        {
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        assert_eq!(
            plan.report.lifts, 1,
            "L-pocket should clear with only its initial entry lift (report={:?})",
            plan.report
        );
        assert_eq!(plan.report.stock_edge_entries, 0);
        assert_eq!(plan.report.helical_entries, 1);
    }

    #[test]
    fn plan_pass_cancellation_restores_inspected_candidates() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let (mut plan, stock) = bounded_grid_plan(26., None);
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let r = plan.r;
        // Clear a >2r-wide opening inside the L-pocket so valid start candidates exist.
        {
            let layer = plan.layer.as_mut().unwrap();
            for dx in -5..=5 {
                for dy in -5..=5 {
                    layer.cut([8.65 + dx as f64 * 0.2, 7.65 + dy as f64 * 0.2], r);
                }
            }
        }
        plan.refresh(&NeverCancelled).unwrap();
        let before: std::collections::HashSet<usize> = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .copied()
            .collect();
        assert!(!before.is_empty());
        // Cancel inside `plan_pass` after the initial top-of-loop poll so `kept_valid`
        // is populated and must be restored on `Err`.
        plan.position = [8.65, 7.65, plan.z];
        let polls = AtomicUsize::new(0);
        let cancel = || polls.fetch_add(1, Ordering::Relaxed) >= 2;
        let err = plan.plan_pass(&stock, &cancel).unwrap_err();
        assert!(err.contains("cancelled"), "{err}");
        let after: std::collections::HashSet<usize> = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .copied()
            .collect();
        for k in &before {
            if plan.candidate_direction(*k).is_some() {
                assert!(
                    after.contains(k),
                    "valid candidate {k} lost after cancellation in plan_pass"
                );
            }
        }
    }

    fn stroke_tangent(s: &Stroke, at_end: bool) -> Point {
        match s.arc {
            None => {
                let (dx, dy) = (s.b[0] - s.a[0], s.b[1] - s.a[1]);
                let l = metallic::hypot(dx, dy);
                [dx / l, dy / l]
            }
            Some((c, sweep)) => {
                let p = if at_end { s.b } else { s.a };
                let (rx, ry) = (p[0] - c[0], p[1] - c[1]);
                let rho = metallic::hypot(rx, ry);
                let sign = if sweep >= 0. { 1. } else { -1. };
                [-sign * ry / rho, sign * rx / rho]
            }
        }
    }

    fn point_to_stroke_err(s: &Stroke, p: Point) -> f64 {
        match s.arc {
            None => {
                let (dx, dy) = (s.b[0] - s.a[0], s.b[1] - s.a[1]);
                let l = metallic::hypot(dx, dy);
                ((p[0] - s.a[0]) * dy - (p[1] - s.a[1]) * dx).abs() / l
            }
            Some((c, _)) => {
                let rho = metallic::hypot(s.a[0] - c[0], s.a[1] - c[1]);
                (metallic::hypot(p[0] - c[0], p[1] - c[1]) - rho).abs()
            }
        }
    }

    #[test]
    fn fit_strokes_g1_tangent_continuous_on_s_curve() {
        // Smooth S-curve: two tangent quarter-circles (R=10 CCW then R=6 CW)
        // joined at (10, 10) with tangent (0, 1), sampled densely.
        let mut pts: Vec<Point> = Vec::new();
        for i in 0..=20 {
            let a = -0.5 * PI + (0.5 * PI) * (i as f64 / 20.);
            pts.push([10. * metallic::cos(a), 10. + 10. * metallic::sin(a)]);
        }
        for i in 1..=20 {
            let a = PI - (0.5 * PI) * (i as f64 / 20.);
            pts.push([16. + 6. * metallic::cos(a), 10. + 6. * metallic::sin(a)]);
        }
        let tol = 0.025;
        let strokes = fit_strokes(&pts, tol, 1000., None);
        assert!(
            strokes.len() >= 2 && strokes.len() <= 4,
            "expected compact G1 arc fit, got {} strokes",
            strokes.len()
        );
        for w in strokes.windows(2) {
            let t0 = stroke_tangent(&w[0], true);
            let t1 = stroke_tangent(&w[1], false);
            let dot = (t0[0] * t1[0] + t0[1] * t1[1]).clamp(-1., 1.);
            let angle = metallic::acos(dot);
            assert!(
                angle < 1e-3,
                "expected G1 junction (< 1e-3 rad), got {angle:.6} rad between {:?} and {:?}",
                w[0],
                w[1]
            );
        }
        let mut at = 0;
        for s in &strokes {
            let from = at + pts[at..].iter().position(|&p| p == s.a).unwrap();
            let to = from + pts[from..].iter().position(|&p| p == s.b).unwrap();
            for &p in &pts[from..=to] {
                assert!(
                    point_to_stroke_err(s, p) <= tol + 1e-9,
                    "point {p:?} exceeded tol {tol} on stroke {s:?}"
                );
            }
            at = to;
        }
    }

    /// The angle between the direction one stroke ends in and the next begins
    /// in, at each junction.
    fn junction_angles(strokes: &[Stroke]) -> Vec<f64> {
        strokes
            .windows(2)
            .map(|w| {
                let (u, v) = (stroke_tangent(&w[0], true), stroke_tangent(&w[1], false));
                (u[0] * v[1] - u[1] * v[0])
                    .atan2(u[0] * v[0] + u[1] * v[1])
                    .abs()
            })
            .collect()
    }

    #[test]
    fn fit_strokes_rejects_backward_tangent_arc() {
        // A run along +X to (10, 0), then back: eight points at 0.15 rad on
        // the circle of radius 5 about (10, 5), clockwise from its lowest
        // point. That circle is tangent to +X there, so it is the arc a fit
        // held to the incoming direction finds. But it runs through these
        // points only from the far end of its circle: the fit must not take
        // the reversal for a smooth continuation.
        let circle = |side: f64| -> Vec<Point> {
            (0..=8)
                .map(|i| {
                    let a = 0.15 * i as f64;
                    [
                        10. + side * 5. * metallic::sin(a),
                        5. - 5. * metallic::cos(a),
                    ]
                })
                .collect()
        };
        let (forward, backward) = (circle(1.), circle(-1.));
        assert_eq!(tangent_fit(&backward, [1., 0.], 0.025, 1000.), None);
        // The same circle travelled the way the cutter arrives is taken, and
        // turns counter-clockwise through 8 x 0.15 rad.
        let (centre, sweep) = tangent_fit(&forward, [1., 0.], 0.025, 1000.)
            .expect("a tangent arc")
            .expect("an arc, not a line");
        assert!((centre[0] - 10.).abs() < 1e-9 && (centre[1] - 5.).abs() < 1e-9);
        assert!((sweep - 1.2).abs() < 1e-9, "{sweep}");

        let mut pts = vec![[0., 0.], [5., 0.]];
        pts.extend(&backward);
        let strokes = fit_strokes(&pts, 0.025, 1000., None);
        assert_eq!(strokes.len(), 2, "{strokes:?}");
        assert!(strokes[0].arc.is_none() && strokes[0].b == [10., 0.]);
        let (centre, sweep) = strokes[1].arc.expect("the way back is one arc");
        assert!((centre[0] - 10.).abs() < 1e-9 && (centre[1] - 5.).abs() < 1e-9);
        assert!((sweep + 1.2).abs() < 1e-9, "{sweep}");
        // The corner is the reversal it is, and every stroke sets off towards
        // the next of its points and arrives from the last.
        assert!((junction_angles(&strokes)[0] - PI).abs() < 1e-9);
        let mut at = 0;
        for s in &strokes {
            let to = at + pts[at..].iter().position(|&p| p == s.b).unwrap();
            for (end, [p, q]) in [
                (false, [pts[at], pts[at + 1]]),
                (true, [pts[to - 1], pts[to]]),
            ] {
                let t = stroke_tangent(s, end);
                let along = t[0] * (q[0] - p[0]) + t[1] * (q[1] - p[1]);
                assert!(along > 0., "{s:?} runs against {p:?} to {q:?}");
            }
            at = to;
        }
    }

    #[test]
    fn a_pass_emitted_in_stretches_stays_tangent_across_them() {
        // A quarter of an ellipse, 9 x 4.5 mm: its curvature changes all the
        // way, so an arc fitted to four steps of it ends a few mrad off the
        // direction a separate fit of the next four begins in. Emitted four
        // steps at a time, as a narrowed pass is planned, the strokes must
        // meet as those of one pass do.
        let (mut plan, stock) = bounded_grid_plan(
            30.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [28., 2., 0.],
                [28., 28., 0.],
                [2., 28., 0.]
            ])),
        );
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let pts: Vec<Point> = (0..=24)
            .map(|i| {
                let a = 0.5 * PI * i as f64 / 24.;
                [15. + 9. * metallic::cos(a), 15. + 4.5 * metallic::sin(a)]
            })
            .collect();
        let queued = |plan: &EngagementFrontPlan| -> Vec<Stroke> {
            plan.pending
                .iter()
                .map(|(curve, _, _)| {
                    let flat = |p: Vec3| -> Point { [p[0], p[1]] };
                    Stroke {
                        a: flat(curve.start()),
                        b: flat(curve.end()),
                        arc: match *curve {
                            Curve::Arc {
                                center, sweep_rad, ..
                            } => Some((flat(center), sweep_rad)),
                            _ => None,
                        },
                    }
                })
                .collect()
        };
        for stretch in 0..6 {
            // A stretch that is rolled back and planned again continues the
            // cut that is still queued, not the one that was undone.
            let mark = plan.checkpoint();
            plan.emit_cuts(&pts[4 * stretch..4 * stretch + 5]).unwrap();
            let first = queued(&plan);
            plan.rollback(&mark);
            plan.emit_cuts(&pts[4 * stretch..4 * stretch + 5]).unwrap();
            let again = queued(&plan);
            assert_eq!(format!("{first:?}"), format!("{again:?}"));
        }
        let strokes = queued(&plan);
        assert!(strokes.len() >= 6 && strokes.iter().all(|s| s.arc.is_some()));
        let angles = junction_angles(&strokes);
        assert!(angles.iter().all(|a| *a < 1e-9), "{angles:?}");
        // The points themselves ask for it: fitted apart they do not meet.
        let apart: Vec<Stroke> = (0..6)
            .flat_map(|k| fit_strokes(&pts[4 * k..4 * k + 5], 0.025, 2000., None))
            .collect();
        assert!(junction_angles(&apart).iter().any(|a| *a > 1e-3));

        // A pass after a link starts afresh. This link arrives 10 mrad off
        // the straight row that follows, close enough for an arc from its
        // direction to stay within the fit: the row must stay a line.
        plan.pending.clear();
        plan.line([26., 15.02, plan.z], [24., 15., plan.z], MoveKind::Link);
        let row: Vec<Point> = (0..=4).map(|i| [24. - i as f64, 15.]).collect();
        plan.emit_cuts(&row).unwrap();
        let strokes = queued(&plan);
        assert_eq!(strokes.len(), 2);
        assert!(strokes[1].arc.is_none(), "{:?}", strokes[1]);
        assert!(
            fit_strokes(&row, 0.025, 2000., end_tangent(&strokes[0]))[0]
                .arc
                .is_some()
        );
    }

    #[test]
    fn fit_strokes_span_gate_preserves_long_arc_after_corner() {
        // Line along +X into a sharp 90-deg corner, followed by a long 120-deg
        // circular arc (R=10, 24 samples). Span gating must not fragment the arc
        // to force G1 continuity at the intentional corner.
        let mut pts: Vec<Point> = vec![[0., 0.], [5., 0.], [10., 0.]];
        for i in 1..=24 {
            let a = PI - (2. * PI / 3.) * (i as f64 / 24.);
            pts.push([20. + 10. * metallic::cos(a), 10. * metallic::sin(a)]);
        }
        let strokes = fit_strokes(&pts, 0.025, 1000., None);
        assert_eq!(
            strokes.len(),
            2,
            "expected 1 line + 1 unfragmented arc, got {} strokes: {strokes:?}",
            strokes.len()
        );
        assert!(strokes[0].arc.is_none());
        assert!(strokes[1].arc.is_some());
    }

    #[test]
    fn fit_strokes_skips_coincident_points() {
        let pts = vec![
            [0., 0.],
            [0., 0.],
            [2., 0.],
            [4., 0.],
            [4., 0.],
            [6., 2.],
            [6., 2.],
        ];
        let strokes = fit_strokes(&pts, 0.025, 1000., None);
        assert!(!strokes.is_empty());
        for s in &strokes {
            assert_ne!(s.a, s.b, "zero-length stroke emitted");
        }
        assert_eq!(strokes.first().unwrap().a, [0., 0.]);
        assert_eq!(strokes.last().unwrap().b, [6., 2.]);
    }

    #[test]
    fn follow_at_front_rolls_in_tangentially_without_perpendicular_stab() {
        let (mut plan, stock) = bounded_grid_plan(
            30.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [28., 2., 0.],
                [28., 28., 0.],
                [2., 28., 0.]
            ])),
        );
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let r = plan.r;
        {
            let layer = plan.layer.as_mut().unwrap();
            for ix in -20..=20 {
                for iy in -20..=20 {
                    let dx = ix as f64 * 0.2;
                    let dy = iy as f64 * 0.2;
                    if dx * dx + dy * dy <= (2.0 * r) * (2.0 * r) {
                        layer.cut([15. + dx, 15. + dy], r);
                    }
                }
            }
        }
        plan.refresh(&NeverCancelled).unwrap();
        let g = plan.layer.as_ref().unwrap().g;
        let c = g.c;
        let (qf, u) = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .copied()
            .filter_map(|k| {
                let q = g.center(k);
                let _ = plan.candidate_direction(k)?;
                let (d, u) = plan.nearest_material(q, r + 3. * c)?;
                let gap = (d - r - 0.85 * c).min(0.4 * r);
                if gap <= 0.25 * c {
                    return None;
                }
                let qf = [q[0] + gap * u[0], q[1] + gap * u[1]];
                (plan.layer.as_ref().unwrap().allowed_at(qf)
                    && plan
                        .guides
                        .stroke_geometry_fits_radius(Stroke::line(q, qf), r))
                .then_some((qf, u))
            })
            .next()
            .expect("candidate eligible for q_front advance");
        let side = if plan.climb { 1. } else { -1. };
        let heading = metallic::atan2(side * u[0], -side * u[1]);
        let (pts, cut_any, _) = plan
            .follow(
                qf,
                heading,
                PassEntry::Front,
                (1., PROOF_CHUNK),
                &NeverCancelled,
            )
            .unwrap();
        assert!(cut_any && pts.len() >= 2);
        let step0 = [pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]];
        let fwd = [metallic::cos(heading), metallic::sin(heading)];
        let along = step0[0] * fwd[0] + step0[1] * fwd[1];
        assert!(
            along > 0.,
            "at_front roll-in must move forward along heading, got step0={step0:?}, fwd={fwd:?}"
        );
    }

    #[test]
    fn plan_pass_merges_front_advance_into_straight_stay_down_link() {
        let (mut plan, mut stock) = bounded_grid_plan(
            30.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [28., 2., 0.],
                [28., 28., 0.],
                [2., 28., 0.]
            ])),
        );
        // Clear the central opening in real stock too so `prove()` accepts the pass.
        let value: serde_json::Value = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let m: crate::stream::StreamManifest = serde_json::from_value(value).unwrap();
        let tool = m.tools[0].prepare().unwrap();
        // Run the first pass (helix + opening spiral) through the public API,
        // then verify subsequent direct stay-down links are lines and arcs that
        // meet along their tangents where they are smooth (#26), and advance
        // closer to material when merging `q_front`.
        let mut links_checked = 0usize;
        let mut merged_starts = 0usize;
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let c = plan.layer.as_ref().unwrap().g.c;
        for _ in 0..8 {
            let before = (plan.report.routed_links, plan.report.smooth_links);
            if !plan.plan_pass(&stock, &NeverCancelled).unwrap() {
                break;
            }
            let direct = plan.report.routed_links == before.0;
            let smooth = plan.report.smooth_links > before.1;
            let mut pass_links = 0usize;
            let mut first_cut_start: Option<Point> = None;
            if smooth {
                // (What comes before the first flat move is no stroke.)
                let strokes = queued_strokes(&plan);
                let last = plan.pending.iter().rposition(|p| p.1 == MoveKind::Link);
                let last = last.unwrap() - (plan.pending.len() - strokes.len());
                let angles = junction_angles(&strokes[..=last + 1]);
                assert!(
                    angles.iter().all(|a| *a <= 1f64.to_radians()),
                    "a smooth link turns by {angles:?}"
                );
            }
            while let Some((curve, kind, feed)) = plan.pending.pop_front() {
                if kind == MoveKind::Link {
                    let radius = match curve {
                        Curve::Line { .. } => f64::INFINITY,
                        Curve::Arc { start, center, .. } if smooth => {
                            (start[0] - center[0]).hypot(start[1] - center[1])
                        }
                        _ => panic!("no line, nor an arc of a smooth link: {curve:?}"),
                    };
                    assert!(radius >= 0.1 * plan.r - 1e-9, "{radius}: {curve:?}");
                    pass_links += 1;
                } else if kind == MoveKind::Cut && first_cut_start.is_none() {
                    let s = curve.start();
                    first_cut_start = Some([s[0], s[1]]);
                }
                let motion = Motion {
                    id: plan.next_id,
                    operation: plan.op.id.clone(),
                    tool: plan.op.tool.clone(),
                    kind,
                    curve,
                    feed_mm_min: feed.or(Some(plan.op.feed_mm_min)),
                    axis: Default::default(),
                };
                plan.next_id += 1;
                let delta = stock
                    .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                    .unwrap();
                stock.apply_delta(&delta).unwrap();
            }
            if pass_links > 0 {
                links_checked += 1;
                if direct && let Some(cs) = first_cut_start {
                    let g = plan.layer.as_ref().unwrap().g;
                    if let Some((ci, cj)) = g.cell(cs) {
                        let center = g.center(g.idx(ci, cj));
                        if metallic::hypot(cs[0] - center[0], cs[1] - center[1]) > 0.1 * c {
                            merged_starts += 1;
                        }
                    }
                }
            }
        }
        assert!(
            links_checked > 0 && merged_starts > 0,
            "expected direct stay-down links with merged off-grid q_front start (links_checked={links_checked}, merged_starts={merged_starts})"
        );
    }

    #[test]
    fn front_roll_in_never_takes_perpendicular_step_on_thin_wall_skin() {
        // Exact pre-cut bands fixture from `a_committed_wall_run_marks_the_skin_it_cut`,
        // where front candidates beside thin wall skins have perpendicular area
        // below `0.25 * target`. `PassEntry::Front` must never execute the 90-deg
        // standoff approach or discard the roll-in cap via an unrestricted retry.
        let mut m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        for y in [5.1f64, 9.5, 11., 12.5, 14., 15.5, 17., 20.9] {
            let pre = Motion {
                id: 0,
                operation: "pre".into(),
                tool: m.tools[0].id.clone(),
                feed_mm_min: Some(100.),
                kind: MoveKind::Cut,
                curve: Curve::Line {
                    start: [3.5, y, 8.],
                    end: [22.5, y, 8.],
                },
                axis: Default::default(),
            };
            let delta = stock
                .preview_sweep(&tool, &pre, 1., m.sweep, &NeverCancelled)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        let crate::pocket::Operation::AdaptivePocket(mut p) = m.operations.remove(0) else {
            panic!("fixture");
        };
        p.pocket.entry = Some(
            serde_json::from_value(serde_json::json!({
                "kind": "stock_edge_or_helix",
                "angle_rad": 0.05235987755982989
            }))
            .unwrap(),
        );
        let mut plan = EngagementFrontPlan::prepare(
            p.pocket,
            &m.tools[0],
            stock.spec(),
            m.initial_position_mm,
            0.5,
            true,
            &NeverCancelled,
        )
        .unwrap()
        .with_wall_runs(true);
        plan.walls_done = true;
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let r = plan.r;
        let g = plan.layer.as_ref().unwrap().g;
        let c = g.c;
        let w = plan.width;
        let ds = (0.15 * r).min(0.6 * w).max(2. * c);
        let target = w * ds;
        let side = if plan.climb { 1. } else { -1. };
        let mut checked = 0usize;
        let mut thin_checked = 0usize;
        // Walk through the clearing passes of the pre-cut bands fixture (where
        // thin wall skins with `perp_area < 0.25 * target` emerge between passes),
        // checking every `PassEntry::Front`-eligible candidate.
        for _ in 0..40 {
            let candidates = plan.layer.as_ref().unwrap().candidates.clone();
            for k in candidates {
                let Some(dir) = plan.candidate_direction(k) else {
                    continue;
                };
                let q = g.center(k);
                let Some((d, u)) = plan.nearest_material(q, r + 3. * c) else {
                    continue;
                };
                let gap = (d - r - 0.85 * c).min(0.4 * r);
                if gap <= 0.25 * c {
                    continue;
                }
                let qf = [q[0] + gap * u[0], q[1] + gap * u[1]];
                if !plan.layer.as_ref().unwrap().allowed_at(qf)
                    || !plan
                        .guides
                        .stroke_geometry_fits_radius(Stroke::line(q, qf), r)
                {
                    continue;
                }
                let heading = metallic::atan2(side * dir[0], -side * dir[1]);
                let perp = [
                    qf[0] + ds * metallic::cos(heading - side * PI / 2.),
                    qf[1] + ds * metallic::sin(heading - side * PI / 2.),
                ];
                let mut cells = vec![];
                plan.layer
                    .as_ref()
                    .unwrap()
                    .gather(qf, r + ds + 2. * c, &mut cells);
                let mut near = vec![];
                step_cells(&cells, qf, ds, r, c, &mut near);
                let perp_area = if plan.layer.as_ref().unwrap().allowed_at(perp) {
                    area_of(&near, perp, r, c)
                } else {
                    f64::INFINITY
                };
                if perp_area > 0. && perp_area < 0.25 * target {
                    thin_checked += 1;
                }
                plan.layer.as_mut().unwrap().journal.clear();
                let mark = plan.checkpoint();
                let (pts, _, _) = plan
                    .follow(
                        qf,
                        heading,
                        PassEntry::Front,
                        (1., PROOF_CHUNK),
                        &NeverCancelled,
                    )
                    .unwrap();
                plan.rollback(&mark);
                checked += 1;
                if pts.len() >= 2 {
                    let step0 = [pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]];
                    let fwd = [metallic::cos(heading), metallic::sin(heading)];
                    let in_dir = [
                        metallic::cos(heading - side * PI / 2.),
                        metallic::sin(heading - side * PI / 2.),
                    ];
                    let along = step0[0] * fwd[0] + step0[1] * fwd[1];
                    let inward = step0[0] * in_dir[0] + step0[1] * in_dir[1];
                    assert!(
                        along > 0. && inward <= 0.85 * ds + 1e-9,
                        "PassEntry::Front must roll in tangentially, not step perpendicularly \
                         (qf={qf:?}, perp_area={perp_area:.5}, thresh={:.5}, along={along:.5}, inward={inward:.5}, ds={ds:.5})",
                        0.25 * target
                    );
                }
            }
            if !plan.plan_pass(&stock, &NeverCancelled).unwrap() {
                break;
            }
            while let Some((curve, kind, feed)) = plan.pending.pop_front() {
                let motion = Motion {
                    id: plan.next_id,
                    operation: plan.op.id.clone(),
                    tool: plan.op.tool.clone(),
                    kind,
                    curve,
                    feed_mm_min: feed.or(Some(plan.op.feed_mm_min)),
                    axis: Default::default(),
                };
                plan.next_id += 1;
                let delta = stock
                    .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                    .unwrap();
                stock.apply_delta(&delta).unwrap();
            }
        }
        assert!(
            checked > 0 && thin_checked > 0,
            "expected thin-skin PassEntry::Front candidates on pre-cut bands fixture (checked={checked}, thin_checked={thin_checked})"
        );
    }

    /// The L-pocket's floor cleared, in the stock and on the grid, but for a
    /// strip 1 mm wide along its left wall (x from 3 to 4, y from about 11
    /// up), with the cutter in the far arm at (18.5, 7): the next pass is
    /// along the strip, and the way to it leads round the inner corner.
    fn strip_along_the_wall() -> (EngagementFrontPlan, Stock) {
        strip_in_cells(5.)
    }

    /// `strip_along_the_wall` in a stock of cells about `cell` mm wide.
    fn strip_in_cells(cell: f64) -> (EngagementFrontPlan, Stock) {
        let (mut plan, mut stock) = grid_plan(26., None, cell);
        let m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let (r, z) = (plan.r, plan.z);
        let arm = [5., 6., 7., 8., 9.].map(|y| [[5., y], [21., y]]);
        let leg = [6., 7., 8., 9.].map(|x| [[x, 5.], [x, 21.]]);
        let rows: Vec<[Point; 2]> = arm.into_iter().chain(leg).collect();
        for (id, [a, b]) in rows.iter().enumerate() {
            let row = Motion {
                id: id as u64,
                operation: "cleared".into(),
                tool: m.tools[0].id.clone(),
                feed_mm_min: Some(100.),
                kind: MoveKind::Cut,
                curve: Curve::Line {
                    start: [a[0], a[1], z],
                    end: [b[0], b[1], z],
                },
                axis: Default::default(),
            };
            let delta = stock
                .preview_sweep(&tool, &row, 1., m.sweep, &NeverCancelled)
                .unwrap();
            stock.apply_delta(&delta).unwrap();
        }
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        let layer = plan.layer.as_mut().unwrap();
        for [a, b] in rows {
            for i in 0..=320 {
                let f = i as f64 / 320.;
                layer.cut([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])], r);
            }
        }
        layer.journal.clear();
        plan.position = [18.5, 7., z];
        (plan, stock)
    }

    /// The last link of the queue: where it ends.
    fn last_link_end(plan: &EngagementFrontPlan) -> Vec3 {
        let link = plan
            .pending
            .iter()
            .rfind(|(_, kind, _)| *kind == MoveKind::Link);
        link.expect("a link to the pass").0.end()
    }

    #[test]
    fn merged_routed_link_does_not_mark_discarded_final_segment() {
        // A pass whose start moved up to the front is reached by a link that
        // ends there, not at the start the way was found to. What only the
        // leg to that start would have passed over is not cleared, and must
        // not be marked so: the marks go to the next level as its stock top
        // (`FrontMemory`).
        let (mut plan, stock) = strip_along_the_wall();
        let (r, z) = (plan.r, plan.z);
        // Every cell cleared so far counts as cleared to a height within the
        // material guard: no material, so the planner sees the same floor,
        // but not cleared to this level, so any new mark shows.
        let layer = plan.layer.as_mut().unwrap();
        let (g, high) = (layer.g, z + 0.5 * layer.material_guard);
        let cells = g.nx * g.ny;
        for k in 0..cells {
            if layer.cleared.at(k) <= z {
                layer.cleared.set(k, high);
            }
        }
        layer.sync_bits();
        plan.refresh(&NeverCancelled).unwrap();
        // Each start the planner can choose, and the point at the front it is
        // moved up to (as `plan_pass` works it out).
        let starts: Vec<(Point, Point)> = plan
            .layer
            .as_ref()
            .unwrap()
            .candidates
            .iter()
            .filter_map(|&k| {
                let q = g.center(k);
                let (d, u) = plan.nearest_material(q, r + 3. * g.c)?;
                let gap = (d - r - 0.85 * g.c).min(0.4 * r);
                Some((q, [q[0] + gap * u[0], q[1] + gap * u[1]]))
            })
            .collect();

        let at = [plan.position[0], plan.position[1]];
        assert!(plan.plan_pass(&stock, &NeverCancelled).unwrap());
        assert_eq!(
            plan.report.routed_links, 1,
            "the link must turn the corner: {:?}",
            plan.pending
        );
        let end = last_link_end(&plan);
        let from = plan.pending.iter().find(|p| p.1 == MoveKind::Cut).unwrap();
        assert_eq!(from.0.start(), end, "the pass starts where the link ends");
        // The link goes on from the front to the first contact, about a cell
        // further, so the front the pass was planned from is one of these.
        let moved: Vec<(Point, Point)> = starts
            .into_iter()
            .filter(|(_, front)| (front[0] - end[0]).hypot(front[1] - end[1]) < 2. * g.c)
            .collect();
        assert!(!moved.is_empty(), "the start did not move to the front");

        // How far outside what the queued moves pass over a cell lies. (The
        // legs the pass was planned with gave way to a smooth link, and their
        // marks with them.)
        assert_eq!((plan.report.smooth_links, plan.report.sharp_links), (1, 0));
        let moves: Vec<Curve> = plan.pending.iter().map(|p| p.0.clone()).collect();
        let outside = |k: usize| {
            let p = g.center(k);
            let near = moves.iter().map(|curve| distance_to_path(curve, p));
            near.fold(f64::INFINITY, f64::min) - r
        };
        // The strokes lie within a quarter cell of the steps that marked.
        let fit = FIT_FRACTION * g.c + 1e-6;
        let layer = plan.layer.as_ref().unwrap();
        let marked: Vec<usize> = (0..cells).filter(|&k| layer.cleared.at(k) <= z).collect();
        assert!(marked.len() > 1000, "{} cells marked", marked.len());
        for &k in &marked {
            assert!(
                outside(k) <= fit,
                "{:?} is marked cleared, {:.4} mm beyond every queued move",
                g.center(k),
                outside(k)
            );
        }
        // Marking the straight way that gave way would have shown: the cutter
        // on it covers cells further out than that, and none is marked.
        let mut shown = 0;
        for (q, front) in moved {
            let way = plan
                .routed_link(at, q, 18. * r, &NeverCancelled)
                .unwrap()
                .unwrap();
            let mut legs = vec![at];
            legs.extend(way.waypoints);
            legs.push(front);
            shown += (0..cells)
                .filter(|&k| {
                    let p = g.center(k);
                    outside(k) > fit
                        && legs
                            .windows(2)
                            .any(|w| crate::pocket::point_segment(p, w[0], w[1]) <= r)
                })
                .count();
        }
        assert!(shown > 0, "nothing sets the straight way apart");
    }

    #[test]
    fn a_link_that_starts_beside_a_wall_goes_round_its_corner() {
        // Cleared stock on both sides of the L-pocket's inner corner (11, 11)
        // and points beside the walls that meet there. The straight way from
        // one to another passes the corner closer than the grid allows a
        // centre (2.18 mm for this 4 mm cutter); the way round is under 5 mm.
        let (plan, _) = strip_along_the_wall();
        for (a, b) in [
            ([11.1, 8.75], [9.2, 9.6]),
            ([11.2, 8.8], [8.8, 11.2]),
            ([8.8, 11.2], [11.2, 8.8]),
        ] {
            assert!(plan.link_samples(a, b).is_none(), "a way straight across");
            let link = plan
                .routed_link(a, b, 18. * plan.r, &NeverCancelled)
                .unwrap()
                .unwrap_or_else(|| panic!("no way from {a:?} to {b:?}"));
            assert_eq!(*link.waypoints.last().unwrap(), b);
            let mut at = a;
            let mut length = 0.;
            for w in link.waypoints {
                let leg = Curve::Line {
                    start: [at[0], at[1], 0.],
                    end: [w[0], w[1], 0.],
                };
                let off = distance_to_path(&leg, [11., 11.]);
                assert!(off > plan.r, "{off} mm from the corner");
                length += (w[0] - at[0]).hypot(w[1] - at[1]);
                at = w;
            }
            assert!(length < 5., "{length}");
        }
    }

    /// Plan passes until the level has none left, committing each to the
    /// stock. How many there were.
    fn cut_the_passes(plan: &mut EngagementFrontPlan, stock: &mut Stock) -> usize {
        let m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let mut passes = 0;
        while plan.plan_pass(stock, &NeverCancelled).unwrap() {
            passes += 1;
            while let Some((curve, kind, feed)) = plan.pending.pop_front() {
                let motion = Motion {
                    id: plan.next_id,
                    operation: plan.op.id.clone(),
                    tool: plan.op.tool.clone(),
                    kind,
                    curve,
                    feed_mm_min: feed.or(Some(plan.op.feed_mm_min)),
                    axis: Default::default(),
                };
                plan.next_id += 1;
                let delta = stock
                    .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                    .unwrap();
                stock.apply_delta(&delta).unwrap();
            }
        }
        passes
    }

    /// A 26 mm square pocket with a wall pass, its passes planned and
    /// committed and its walls not yet: the walls' lines are 2 and 28.
    fn square_pocket_before_its_walls() -> (EngagementFrontPlan, Stock) {
        let (plan, mut stock) = bounded_grid_plan(
            30.,
            Some(serde_json::json!([
                [2., 2., 0.],
                [28., 2., 0.],
                [28., 28., 0.],
                [2., 28., 0.]
            ])),
        );
        let mut plan = plan.with_wall_pass(true);
        plan.build_layer(&stock, &NeverCancelled).unwrap();
        cut_the_passes(&mut plan, &mut stock);
        (plan, stock)
    }

    /// The reachable cells with material away from the pocket's corners, by
    /// how far they are from the nearest wall.
    fn left_along_the_walls(plan: &EngagementFrontPlan) -> Vec<f64> {
        let layer = plan.layer.as_ref().unwrap();
        let g = layer.g;
        (0..g.nx * g.ny)
            .filter(|&k| layer.material(k) && layer.reachable[k])
            .filter_map(|k| {
                let [x, y] = g.center(k).map(|v| (v - 2.).min(28. - v));
                (x.max(y) > 4.).then_some(x.min(y))
            })
            .collect()
    }

    #[test]
    fn the_cusps_along_a_wall_are_left_to_the_wall_pass() {
        let (mut plan, stock) = square_pocket_before_its_walls();
        // The passes keep 1.875 cells of 0.1 mm off a wall, and leave a band
        // of 0.3 x 1.5 mm beyond that to the wall pass: cusps stand in it,
        // none reaches out of it (by more than a cell), and that is under
        // half the 1.5 mm the wall pass may take.
        let left = left_along_the_walls(&plan);
        assert!(left.len() > 100, "{} cells", left.len());
        let deepest = left.iter().copied().fold(0., f64::max);
        assert!(deepest < 0.1875 + 0.45 + 0.1, "{deepest} mm off a wall");
        // One pass round the walls takes them, on the walls' own offset, and
        // proven within the limit but for the stretch into each corner.
        assert_eq!(plan.wall_phase(&stock, &NeverCancelled), Ok(true));
        assert_eq!(left_along_the_walls(&plan), Vec::<f64>::new());
        assert_eq!(plan.report.wall_passes, 1);
        assert_eq!(plan.report.wall_passes_skipped, 0);
        let entered = plan.report.confined_stroke_mm;
        assert!(entered < 8., "{entered} mm of the walls as entry motion");
    }

    #[test]
    fn a_wall_phase_that_is_cancelled_is_planned_whole_when_asked_again() {
        let (mut plan, stock) = square_pocket_before_its_walls();
        let here = plan.position;
        let mut polls = 0;
        loop {
            let cancel = CancelAfter(AtomicUsize::new(polls));
            match plan.wall_phase(&stock, &cancel) {
                Ok(planned) => {
                    assert!(planned);
                    break;
                }
                Err(e) => {
                    assert!(e.contains("cancel"), "{e}");
                    assert!(plan.pending.is_empty(), "{:?}", plan.pending);
                    assert_eq!((plan.report.wall_passes, plan.position), (0, here));
                    assert!(!left_along_the_walls(&plan).is_empty());
                    polls = 2 * polls + 1;
                }
            }
        }
        assert!(polls > 8, "cancelled at {polls} polls at most");
        assert_eq!(plan.report.wall_passes, 1);
        assert_eq!(left_along_the_walls(&plan), Vec::<f64>::new());
    }

    #[test]
    fn walls_that_cannot_be_cut_give_their_cusps_back_to_the_passes() {
        // No bound is found for a stroke on the walls' offset (4 and 26). The
        // wall pass is refused as before, but not with what was left for it:
        // the passes take that up first, and only then are the walls refused.
        fn on_the_offset(motion: &Motion) -> bool {
            // (The offset has 0.17 um of guard; no pass comes within 0.18 mm.)
            let on = |v: f64| (v - 4.).abs() < 1e-3 || (v - 26.).abs() < 1e-3;
            let (a, b) = (motion.curve.start(), motion.curve.end());
            (0..2).any(|k| on(a[k]) && on(b[k]))
        }
        let (mut plan, mut stock) = square_pocket_before_its_walls();
        let cusps = left_along_the_walls(&plan).len();
        force_where(on_the_offset, UnresolvedReason::Resolution);
        assert_eq!(plan.wall_phase(&stock, &NeverCancelled), Ok(false));
        assert!(plan.pending.is_empty() && plan.layer.as_ref().unwrap().skin.is_empty());
        let passes = cut_the_passes(&mut plan, &mut stock);
        let refused = plan.wall_phase(&stock, &NeverCancelled).unwrap_err();
        force(None);
        assert!(refused.contains("is not proven"), "{refused}");
        assert!(plan.pending.is_empty());
        let left = left_along_the_walls(&plan).len();
        assert!(passes > 0 && left < cusps / 4, "{left} of {cusps} cells");
    }

    #[test]
    fn a_pass_starts_where_it_first_meets_material() {
        // The strip's face is the line x = 4 (rows cleared at x = 6 by a
        // cutter of radius 2), so the cutter touches it where its centre
        // comes to x = 6. The link must bring it there, meeting nothing, and
        // the first cut must start there, not a grid cell off in air. A cut
        // is 0.4 mm long or so and split to 1/256.
        let (mut plan, stock) = strip_along_the_wall();
        assert!(plan.plan_pass(&stock, &NeverCancelled).unwrap());
        for (curve, kind, _) in &plan.pending {
            if *kind == MoveKind::Link {
                // Anywhere along it, on a line or an arc (#26).
                let path = curve.prepare(1e-6).unwrap();
                for i in 0..=256 {
                    let x = path.position(i as f64 / 256.).unwrap()[0];
                    assert!(x > 6. - 1e-4, "{curve:?} meets the strip");
                }
            }
        }
        let cut = plan.pending.iter().find(|p| p.1 == MoveKind::Cut).unwrap();
        let x = cut.0.start()[0];
        assert!((x - 6.).abs() < 0.01, "the first cut starts at x = {x}");
        for w in plan.pending.make_contiguous().windows(2) {
            assert_eq!(w[0].0.end(), w[1].0.start());
        }
    }

    #[test]
    fn a_stroke_goes_on_across_the_stretches_of_a_pass() {
        // Eight steps of 15 degrees round (7.5, 7.5) at 1 mm, where the rows
        // cleared all round leave the cutter in air, planned as two stretches
        // of four: one arc of 120 degrees, not two of 60.
        let (mut plan, stock) = strip_along_the_wall();
        let pts: Vec<Point> = (0..=8)
            .map(|i| {
                let a = PI / 12. * i as f64;
                [7.5 + metallic::cos(a), 7.5 + metallic::sin(a)]
            })
            .collect();
        plan.emit_cuts(&pts[..=4]).unwrap();
        assert!(
            plan.prove(&stock, 0, 0, false, &NeverCancelled)
                .unwrap()
                .is_none()
        );
        let first = plan.pending.clone();
        let report = serde_json::to_value(&plan.report).unwrap();
        let tail = plan.points_of_last(&pts[..=4]);
        assert_eq!(tail, pts[..=4]);

        // Not where the longer stroke is not proven: all is as it was.
        fn long(motion: &Motion) -> bool {
            matches!(motion.curve, Curve::Arc { sweep_rad, .. } if sweep_rad > 1.2)
        }
        force_where(long, UnresolvedReason::Resolution);
        let across = plan.emit_across(&stock, &tail, &pts[4..], 0, 1, &NeverCancelled);
        force(None);
        assert_eq!(across, Ok(None));
        assert_eq!(plan.pending, first);
        assert_eq!(serde_json::to_value(&plan.report).unwrap(), report);

        let across = plan.emit_across(&stock, &tail, &pts[4..], 0, 1, &NeverCancelled);
        assert_eq!(across, Ok(Some(pts.clone())));
        assert_eq!(plan.pending.len(), 1);
        let Curve::Arc {
            center, sweep_rad, ..
        } = plan.pending[0].0
        else {
            panic!("{:?}", plan.pending[0])
        };
        assert!((center[0] - 7.5).hypot(center[1] - 7.5) < 1e-9);
        assert!((sweep_rad - 2. * PI / 3.).abs() < 1e-9, "{sweep_rad}");
        // One stroke queued, certified and proven, and one arc.
        let r = &plan.report;
        assert_eq!(
            (r.arcs, r.certified_strokes, r.engagement_proved_strokes),
            (1, 1, 1)
        );
        // A stretch that turns off at the joint is a stroke of its own.
        let corner = [
            pts[8],
            [pts[8][0], pts[8][1] - 0.3],
            [pts[8][0], pts[8][1] - 0.6],
        ];
        let tail = plan.points_of_last(&pts);
        let across = plan.emit_across(&stock, &tail, &corner, 0, 1, &NeverCancelled);
        assert_eq!(across, Ok(None));
        assert_eq!(plan.pending.len(), 1);
    }

    #[test]
    fn a_link_feed_ends_before_the_cut_and_settles_no_cell() {
        // Stock cells of 0.4 mm, as the pocket's own job has: the floor the
        // rows cleared is known clear, and the link to the strip crosses it
        // fast. Committed move by move, no fast link changes a cell, and the
        // last bit before the cut has the cutting feed.
        let (plan, mut stock) = strip_in_cells(0.4);
        let mut plan = plan.with_link_feed(Some(3000.), false);
        assert!(plan.plan_pass(&stock, &NeverCancelled).unwrap());
        let m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let tool = m.tools[0].prepare().unwrap();
        let first = plan.pending.iter().position(|p| p.1 == MoveKind::Cut);
        let last = &plan.pending[first.unwrap() - 1];
        assert_eq!((last.1, last.2), (MoveKind::Link, None));
        let [a, b] = [last.0.start(), last.0.end()];
        assert!((b[0] - a[0]).hypot(b[1] - a[1]) >= 0.2 - 1e-9, "{last:?}");
        let mut fast = 0.;
        for (id, (curve, kind, feed)) in plan.pending.iter().enumerate() {
            let motion = Motion {
                id: 100 + id as u64,
                operation: plan.op.id.clone(),
                tool: plan.op.tool.clone(),
                kind: *kind,
                curve: curve.clone(),
                feed_mm_min: feed.or(Some(plan.op.feed_mm_min)),
                axis: Default::default(),
            };
            let delta = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &NeverCancelled)
                .unwrap();
            if *feed == Some(3000.) {
                assert_eq!(*kind, MoveKind::Link);
                assert_eq!(delta.stats().changed_cells, 0, "{motion:?}");
                fast += curve.prepare(1e-5).unwrap().length_mm();
            }
            stock.apply_delta(&delta).unwrap();
        }
        assert!(fast > 5., "{fast} mm at the link feed");
    }

    #[test]
    fn a_link_nothing_proves_is_replaced_by_a_lift() {
        // No bound is found for any link. No width of pass changes that, so
        // it is no reason to refuse the level: the cutter lifts and comes
        // down where the pass starts, a column the rows cleared.
        fn any_link(motion: &Motion) -> bool {
            motion.kind == MoveKind::Link
        }
        let (mut plan, stock) = strip_along_the_wall();
        force_where(any_link, UnresolvedReason::Resolution);
        let planned = plan.plan_pass(&stock, &NeverCancelled);
        force(None);
        assert_eq!(planned, Ok(true));
        assert!(plan.pending.iter().all(|p| p.1 != MoveKind::Link));
        assert!(plan.pending.iter().any(|p| p.1 == MoveKind::Cut));
        assert_eq!((plan.report.lifts, plan.report.stay_down_links), (1, 0));
        for w in plan.pending.make_contiguous().windows(2) {
            assert_eq!(w[0].0.end(), w[1].0.start());
        }
    }

    #[test]
    fn a_descent_beside_the_entry_changes_no_cut() {
        // The cutter comes down for the strip from above, in 0.4 mm cells.
        // The strip's face, x = 4, is the edge of a column of cells: the row
        // at x = 6 only just touches it, so that column (4 to 4.4) keeps the
        // stock top, Z10. The pass starts at x = 6.15 or 6.25, two cells of
        // 0.1 mm off the face, where the 2 mm cutter reaches over it: a rapid
        // there must stop above Z10, 2 mm over the floor. Two stock cells
        // back, at x = 7 or so, it reaches no further than x = 5 and may come
        // down to the floor. So with a rapid descent the cutter comes down
        // there and feeds across, and without one it plunges at the entry.
        let cuts = |descent: Option<f64>, beside: usize| -> Vec<Curve> {
            let (plan, stock) = strip_in_cells(0.4);
            let mut plan = plan.with_rapid_descent(descent);
            plan.position = [18.5, 7., 12.];
            assert!(plan.plan_pass(&stock, &NeverCancelled).unwrap());
            assert_eq!(plan.report.offset_descents, beside, "{:?}", plan.pending);
            let all = plan.pending.iter();
            all.filter(|p| p.1 == MoveKind::Cut)
                .map(|p| p.0.clone())
                .collect()
        };
        let (plunged, beside) = (cuts(None, 0), cuts(Some(0.25), 1));
        assert!(!plunged.is_empty());
        assert_eq!(plunged, beside);
    }

    #[test]
    fn a_routed_link_is_no_string_of_short_moves() {
        // Round the L-pocket's inner corner from one arm to the other. The
        // way round is an arc of the grid's nearest centres, which straight
        // moves follow in four to six; halving each jump until one held, and
        // stopping there, made eight and nine of it.
        let (plan, _) = strip_along_the_wall();
        for (a, b, most) in [([18.5, 7.], [6.2, 20.2], 6), ([20., 8.8], [8.8, 20.], 7)] {
            let link = plan
                .routed_link(a, b, 18. * plan.r, &NeverCancelled)
                .unwrap()
                .unwrap();
            let legs = link.waypoints.len();
            assert!(
                (2..=most).contains(&legs),
                "{legs} legs: {:?}",
                link.waypoints
            );
        }
    }

    #[test]
    fn a_pass_that_meets_nothing_is_not_made() {
        // The grid is told of the strip again after the stock has lost it:
        // cells left standing for material that is gone. No move is made for
        // them, and they do not stay to be planned for again.
        let (mut plan, mut stock) = strip_along_the_wall();
        let m: crate::stream::StreamManifest = serde_json::from_str(include_str!(
            "../../fixtures/operations/adaptive-pocket.json"
        ))
        .unwrap();
        let along = Motion {
            id: 100,
            operation: "cleared".into(),
            tool: m.tools[0].id.clone(),
            feed_mm_min: Some(100.),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [5., 5., plan.z],
                end: [5., 21., plan.z],
            },
            axis: Default::default(),
        };
        let tool = m.tools[0].prepare().unwrap();
        let delta = stock
            .preview_sweep(&tool, &along, 1., m.sweep, &NeverCancelled)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        let here = plan.position;
        assert!(plan.refresh(&NeverCancelled).unwrap() > 5.);
        // (One call takes several such passes, each looked for anew.)
        assert!(!plan.plan_pass(&stock, &NeverCancelled).unwrap());
        assert!(plan.pending.is_empty(), "{:?}", plan.pending);
        assert_eq!((plan.report.passes, plan.position), (0, here));
        assert!(plan.refresh(&NeverCancelled).unwrap() < 0.1);
    }

    #[test]
    fn a_front_start_no_width_is_proven_from_stands_off_instead() {
        // The strip's face is at x = 4, so a cutter of radius 2 at the front
        // stands near x = 6, and one standing off beyond x = 6.1. With no
        // bound found for a link that ends at the front, no narrower pass
        // helps: the link is the same. The pass must start from the standoff,
        // which is proven, instead of refusing the level.
        fn to_the_front(motion: &Motion) -> bool {
            motion.kind == MoveKind::Link && motion.curve.end()[0] < 6.1
        }
        let (mut plan, stock) = strip_along_the_wall();
        assert!(plan.plan_pass(&stock, &NeverCancelled).unwrap());
        assert!(last_link_end(&plan)[0] < 6.1, "{:?}", plan.pending);

        let (mut plan, stock) = strip_along_the_wall();
        force_where(to_the_front, UnresolvedReason::Resolution);
        let planned = plan.plan_pass(&stock, &NeverCancelled);
        force(None);
        assert_eq!(planned, Ok(true));
        assert!(last_link_end(&plan)[0] > 6.1, "{:?}", plan.pending);
        // One attempt is queued, not both: a connected way that cuts.
        for w in plan.pending.make_contiguous().windows(2) {
            assert_eq!(w[0].0.end(), w[1].0.start());
        }
        assert_eq!(plan.pending[0].0.start(), [18.5, 7., plan.z]);
        assert!(plan.pending.iter().any(|p| p.1 == MoveKind::Cut));
        assert_eq!(plan.report.stay_down_links, 1);
    }

    #[test]
    fn a_sliver_no_width_is_proven_into_is_left_and_named() {
        // All that is left of the level is a crumb of 0.4 x 0.4 mm, less than
        // the narrowest pass takes in one step (0.71 x 0.3 mm), and no stroke
        // to it is proven. That is no reason to refuse the level: the crumb
        // stays, is named, and is not counted as cleared.
        let (mut plan, stock) = strip_along_the_wall();
        plan.entry = serde_json::from_value(serde_json::json!({"kind": "stock_edge"})).unwrap();
        let r = plan.r;
        let layer = plan.layer.as_mut().unwrap();
        for i in 0..=320 {
            layer.cut([5., 5. + 0.05 * i as f64], r);
        }
        let g = layer.g;
        let mut crumb = 0;
        for k in 0..g.nx * g.ny {
            let p = g.center(k);
            if (12. ..12.4).contains(&p[0]) && (3.3..3.7).contains(&p[1]) {
                layer.cleared.set(k, f64::INFINITY);
                crumb += 1;
            }
        }
        layer.journal.clear();
        layer.sync_bits();
        let left = plan.refresh(&NeverCancelled).unwrap();
        assert!((left - crumb as f64 * g.c * g.c).abs() < 1e-12);
        assert!((0.1..0.2).contains(&left), "{left}");

        force(Some((UnresolvedReason::Resolution, UnresolvedReason::Work)));
        let planned = plan.plan_pass(&stock, &NeverCancelled);
        force(None);
        assert_eq!(planned, Ok(false), "the level is complete");
        assert!(plan.pending.is_empty());
        let named = |s: &String| s.contains("less than one step of the narrowest pass");
        assert!(
            plan.report.diagnostics.iter().any(named),
            "{:?}",
            plan.report.diagnostics
        );
        assert_eq!(plan.refresh(&NeverCancelled).unwrap(), left);
    }

    /// The queued moves at depth as strokes, in order.
    fn queued_strokes(plan: &EngagementFrontPlan) -> Vec<Stroke> {
        let flat = plan.pending.iter();
        flat.filter(|(curve, kind, _)| {
            matches!(kind, MoveKind::Cut | MoveKind::Link | MoveKind::Lead)
                && curve.start()[2] == curve.end()[2]
        })
        .filter_map(|(curve, _, _)| flat_stroke(curve))
        .collect()
    }

    #[test]
    fn a_link_to_a_pass_is_smooth_and_keeps_its_straight_way_where_none_is_proven() {
        // The way to the strip leads round the pocket's inner corner. Coming
        // from a pass that ended along +Y at (18.5, 7), it leaves along +Y,
        // turns in the 8 mm arm and meets the strip along the first cut.
        fn curved(motion: &Motion) -> bool {
            motion.kind == MoveKind::Link && matches!(motion.curve, Curve::Arc { .. })
        }
        let (mut plan, stock) = strip_along_the_wall();
        plan.heading = Some([0., 1.]);
        assert!(plan.plan_pass(&stock, &crate::stock::NEVER).unwrap());
        assert_eq!((plan.report.smooth_links, plan.report.sharp_links), (1, 0));
        let strokes = queued_strokes(&plan);
        assert!(smooth::turn([0., 1.], strokes[0].tangent(false)) <= 1f64.to_radians());
        let links = plan.pending.iter().take_while(|p| p.1 == MoveKind::Link);
        let links = links.count();
        for (i, w) in strokes.windows(2).take(links).enumerate() {
            assert_eq!(w[0].b, w[1].a);
            let turn = smooth::turn(w[0].tangent(true), w[1].tangent(false)).to_degrees();
            assert!(turn <= 1., "{turn} degrees after link {i}: {strokes:?}");
        }
        for s in &strokes[..links] {
            assert!(plan.guides.stroke_geometry_fits_radius(*s, plan.r));
            if let Some((c, _)) = s.arc {
                let radius = (s.a[0] - c[0]).hypot(s.a[1] - c[1]);
                assert!(radius >= 0.1 * plan.r - 1e-9, "{radius}");
            }
        }
        // Where no curved link is proven the straight one stands, corners and
        // all, and is counted.
        let (mut plan, stock) = strip_along_the_wall();
        plan.heading = Some([0., 1.]);
        force_where(curved, UnresolvedReason::Resolution);
        let planned = plan.plan_pass(&stock, &crate::stock::NEVER);
        force(None);
        assert_eq!(planned, Ok(true));
        assert_eq!((plan.report.smooth_links, plan.report.sharp_links), (0, 1));
        let links = plan.pending.iter().filter(|p| p.1 == MoveKind::Link);
        assert!(links.clone().count() > 1);
        assert!(links.clone().all(|p| matches!(p.0, Curve::Line { .. })));
        assert!(plan.pending.iter().any(|p| p.1 == MoveKind::Cut));
    }

    #[test]
    fn a_pass_cancelled_anywhere_leaves_the_plan_as_it_was() {
        // Stopped at every doubling number of polls, in the search for the
        // smooth link among the rest: nothing is queued or marked, and the
        // cutter stands where it stood.
        let mut polls = 0;
        loop {
            let (mut plan, stock) = strip_along_the_wall();
            plan.heading = Some([0., 1.]);
            let (here, before) = (plan.position, material_cells(&plan));
            let heights: Vec<u64> = {
                let layer = plan.layer.as_ref().unwrap();
                let cells = layer.g.nx * layer.g.ny;
                (0..cells).map(|k| layer.cleared.at(k).to_bits()).collect()
            };
            match plan.plan_pass(&stock, &CancelAfter(AtomicUsize::new(polls))) {
                Ok(planned) => {
                    assert!(planned);
                    break;
                }
                Err(e) => {
                    assert!(e.contains("cancel"), "{e}");
                    assert!(plan.pending.is_empty(), "{polls}: {:?}", plan.pending);
                    assert_eq!((plan.position, plan.heading), (here, Some([0., 1.])));
                    assert_eq!(material_cells(&plan), before, "{polls}");
                    let layer = plan.layer.as_ref().unwrap();
                    for (k, height) in heights.iter().enumerate() {
                        assert_eq!(layer.cleared.at(k).to_bits(), *height, "{polls}");
                    }
                    assert_eq!((plan.report.smooth_links, plan.report.sharp_links), (0, 0));
                    polls = 2 * polls + 1;
                }
            }
        }
        assert!(polls > 60, "cancelled at {polls} polls at most");
    }

    /// Two rows of 2 mm through the cleared arm of `strip_along_the_wall`, half
    /// a millimetre a step, that meet at `degrees`, queued and proven.
    fn cornered_pass(degrees: f64) -> (EngagementFrontPlan, Stock, Vec<Point>) {
        let (mut plan, stock) = strip_along_the_wall();
        let (sin, cos) = degrees.to_radians().sin_cos();
        let mut pts: Vec<Point> = (0..=4).map(|i| [12. + 0.5 * i as f64, 6.5]).collect();
        pts.extend((1..=4).map(|i| [14. + 0.5 * i as f64 * cos, 6.5 + 0.5 * i as f64 * sin]));
        plan.emit_cuts(&pts).unwrap();
        let proven = plan.prove(&stock, 0, 0, false, &crate::stock::NEVER);
        assert_eq!(proven, Ok(None));
        (plan, stock, pts)
    }

    #[test]
    fn a_corner_between_two_cuts_is_rounded_within_the_fit() {
        for degrees in [8., 15., 45., -30.] {
            let (mut plan, stock, pts) = cornered_pass(degrees);
            let tolerance = smooth::CORNER_SHARE * FIT_FRACTION * plan.layer.as_ref().unwrap().g.c;
            assert_eq!(plan.pending.len(), 2);
            let corner = junction_angles(&queued_strokes(&plan))[0].to_degrees();
            assert!((corner - f64::abs(degrees)).abs() < 1e-6, "{corner}");
            plan.smooth_corners(&stock, 0, &pts, &crate::stock::NEVER)
                .unwrap();
            let strokes = queued_strokes(&plan);
            assert_eq!(plan.report.rounded_corners, 1);
            // A line, an arc and a line; the ends are the pass's own.
            assert_eq!(strokes.len(), 3, "{strokes:?}");
            assert!(junction_angles(&strokes).iter().all(|a| *a < 1e-9));
            assert_eq!((strokes[0].a, strokes[2].b), (pts[0], pts[8]));
            for p in &pts {
                let off = strokes.iter().map(|s| smooth::distance(*p, *s));
                let off = off.fold(f64::INFINITY, f64::min);
                assert!(off <= tolerance * (1. + 1e-6), "{off} at {p:?}");
            }
            // As large as that allows: the corner itself is off by it.
            let off = smooth::distance(pts[4], strokes[1]);
            assert!(off > 0.99 * tolerance, "{off} of {tolerance}");
            let r = &plan.report;
            assert_eq!(
                (r.arcs, r.certified_strokes, r.engagement_proved_strokes),
                (1, 3, 3)
            );
        }
    }

    #[test]
    fn a_corner_no_arc_is_proven_round_stays_as_it_was() {
        fn arc(motion: &Motion) -> bool {
            matches!(motion.curve, Curve::Arc { .. })
        }
        let (mut plan, stock, pts) = cornered_pass(15.);
        let (queue, report) = (
            plan.pending.clone(),
            serde_json::to_value(&plan.report).unwrap(),
        );
        force_where(arc, UnresolvedReason::Resolution);
        let done = plan.smooth_corners(&stock, 0, &pts, &crate::stock::NEVER);
        force(None);
        done.unwrap();
        assert_eq!(plan.pending, queue);
        assert_eq!(serde_json::to_value(&plan.report).unwrap(), report);
        // Nor is anything changed by a search that is stopped.
        let stopped = plan.smooth_corners(&stock, 0, &pts, &|| true);
        assert!(stopped.is_err());
        assert_eq!(plan.pending, queue);
    }

    #[test]
    fn a_pass_ends_where_its_contact_does() {
        // Down along x = 5.5 the cutter (radius 2) takes the strip up to
        // x = 3.5 to 4. What the row at y = 9 left there ends at
        // y = 9 + sqrt(4 - 1.5^2) = 10.323 at x = 3.5, and the leading half of
        // the rim is past it when the centre is: the last 2 mm of a cut to
        // y = 8 run through air. It is found to a sixty-fourth of the stroke.
        let (mut plan, stock) = strip_along_the_wall();
        let cut = Stroke::line([5.5, 15.], [5.5, 8.]);
        plan.certify(cut).unwrap();
        plan.queue(cut.curve(plan.z), MoveKind::Cut, None);
        let more = Stroke::line([5.5, 8.], [5.5, 7.]);
        plan.certify(more).unwrap();
        plan.queue(more.curve(plan.z), MoveKind::Cut, None);
        plan.report.engagement_proved_strokes = 2;
        let pts = [cut.a, cut.b, more.b];
        plan.smooth_pass(&stock, 0, &pts, &crate::stock::NEVER)
            .unwrap();
        // The stroke that meets nothing is gone, and the end of the other.
        let strokes = queued_strokes(&plan);
        assert_eq!(strokes.len(), 1, "{strokes:?}");
        assert_eq!(strokes[0].a, cut.a);
        let end = strokes[0].b[1];
        let last = 9. + (4f64 - 2.25).sqrt();
        assert!((last - 0.2..=last + 0.01).contains(&end), "{end}");
        let r = &plan.report;
        assert_eq!((r.certified_strokes, r.engagement_proved_strokes), (1, 1));
    }

    #[test]
    fn a_path_acceleration_bounds_the_turn_towards_the_material() {
        // A 4 mm square island in a cleared floor: the front turns towards the
        // material at every corner of it. At 600 mm/min (10 mm/s) and 25 mm/s2
        // the tightest turn is 4 mm, so no 0.3 mm step after the first cuts
        // may turn in by more than 2 asin(0.3 / 8); without the limit one does.
        let island = |acceleration: Option<f64>| -> Vec<f64> {
            let (plan, stock) = bounded_grid_plan(
                30.,
                Some(serde_json::json!([
                    [2., 2., 0.],
                    [28., 2., 0.],
                    [28., 28., 0.],
                    [2., 28., 0.]
                ])),
            );
            let mut plan = plan.with_path_acceleration(acceleration);
            assert_eq!(plan.op.feed_mm_min, 600.);
            plan.build_layer(&stock, &crate::stock::NEVER).unwrap();
            let z = plan.z;
            let layer = plan.layer.as_mut().unwrap();
            let g = layer.g;
            for k in 0..g.nx * g.ny {
                let p = g.center(k);
                if (p[0] - 15.).abs().max((p[1] - 15.).abs()) > 2. {
                    layer.cleared.set(k, z);
                }
            }
            layer.sync_bits();
            // Under the island, travelling -X with it on the right (climb).
            let start = [16., 13. - plan.r - 0.85 * g.c];
            let (pts, cut, _) = plan
                .follow(
                    start,
                    PI,
                    PassEntry::Front,
                    (1., PROOF_CHUNK),
                    &crate::stock::NEVER,
                )
                .unwrap();
            assert!(cut && pts.len() > 8, "{pts:?}");
            let steps: Vec<Point> = pts
                .windows(2)
                .map(|w| [w[1][0] - w[0][0], w[1][1] - w[0][1]])
                .collect();
            // Turns to the right, after the first three steps.
            steps[2..]
                .windows(2)
                .map(|w| {
                    (w[0][1] * w[1][0] - w[0][0] * w[1][1])
                        .atan2(w[0][0] * w[1][0] + w[0][1] * w[1][1])
                })
                .collect()
        };
        let most = |turns: &[f64]| turns.iter().copied().fold(f64::MIN, f64::max);
        let limit = 2. * (0.3f64 / 8.).asin();
        assert!(most(&island(Some(25.))) <= limit + 1e-9);
        assert!(most(&island(None)) > limit);
    }

    #[test]
    fn a_feed_is_held_only_round_a_turn_the_machine_can_take() {
        let (plan, _) = bounded_grid_plan(26., None);
        let arc = |radius: f64| Curve::Arc {
            start: [10. + radius, 10., 8.],
            end: [10., 10. + radius, 8.],
            center: [10., 10., 8.],
            plane: crate::motion::Plane::Xy,
            sweep_rad: PI / 2.,
        };
        assert_eq!(plan.held_feed(&arc(0.1), 3000.), 3000.);
        // 50 mm/s at 500 mm/s2: 5 mm. At 0.2 mm, sqrt(500 * 0.2) = 10 mm/s.
        let plan = plan.with_path_acceleration(Some(500.));
        assert_eq!(plan.turning_radius(3000.), Some(5.));
        assert_eq!(plan.held_feed(&arc(5.), 3000.), 3000.);
        assert_eq!(plan.held_feed(&arc(6.), 3000.), 3000.);
        let slow = plan.held_feed(&arc(0.2), 3000.);
        assert!((599. ..=600.).contains(&slow), "{slow}");
        assert_eq!(plan.held_feed(&arc(0.2), 150.), 150.);
        let line = Curve::Line {
            start: [0.; 3],
            end: [1., 0., 0.],
        };
        assert_eq!(plan.held_feed(&line, 3000.), 3000.);
    }

    #[test]
    fn a_link_on_an_arc_is_thinned_no_more_than_its_nearest_material_allows() {
        // The bound on an arc against poses sampled along it: at every pose
        // that reaches a stock cell that may hold material, the cell's nearest
        // point to the tangent there. The feed must keep the chip of a side
        // cut that deep within the cutting feed's at the clearing's width.
        let (plan, stock) = strip_in_cells(0.4);
        let plan = plan.with_link_feed(Some(3000.), true);
        let (r, z) = (plan.r, plan.z);
        let chip = |ae: f64| {
            let x = (ae / (2. * r)).clamp(0., 0.5);
            2. * (x - x * x).sqrt()
        };
        let mut thinned = 0;
        for i in 0..60 {
            // Arcs of 3 mm beside the strip, bulging towards it and away.
            let side = if i % 2 == 0 { 1. } else { -1. };
            let radius = [1., 2.5, 6.][i % 3];
            let x = 6.2 + 0.025 * i as f64;
            let (centre, sweep) = ([x + side * radius, 15.], 3. / radius);
            let at = |a: f64| -> Point {
                [
                    centre[0] - side * radius * a.cos(),
                    centre[1] + radius * a.sin(),
                ]
            };
            let s = Stroke {
                a: at(-sweep / 2.),
                b: at(sweep / 2.),
                arc: Some((centre, -side * sweep)),
            };
            s.curve(z).prepare(1e-6).unwrap();
            let Some(feed) = plan.thinned_feed(&stock, s, 1e-3, 3000.) else {
                continue;
            };
            thinned += usize::from(feed < 3000.);
            let mut lateral = r;
            for k in 0..=400 {
                let p = stroke_part(s, 0., k as f64 / 400.);
                let t = if k == 0 {
                    s.tangent(false)
                } else {
                    p.tangent(true)
                };
                for (cell, q) in stock.cells().iter().enumerate() {
                    if q.upper_mm <= z + 1e-3 {
                        continue;
                    }
                    let c = stock.cell_center(cell).unwrap();
                    let d = [c[0] - p.b[0], c[1] - p.b[1]];
                    if d[0].hypot(d[1]) < r - 0.29 {
                        lateral = lateral.min((t[0] * d[1] - t[1] * d[0]).abs());
                    }
                }
            }
            let taken = feed * chip(r - lateral);
            let most = plan.op.feed_mm_min * chip(plan.width);
            assert!(taken <= most + 1e-6, "{taken} over {most}: {s:?}");
        }
        assert!(thinned > 0, "no arc was thinned");
    }

    #[test]
    fn differential_near_boundary_dilation_matches_full_dilation() {
        // Exact reference dilation (dilating every set bit in the window
        // without the boundary-only or word-span optimizations).
        fn reference_near(
            bits: &[u64],
            stride: usize,
            i: [usize; 2],
            j: [usize; 2],
            cells2: usize,
        ) -> Vec<u64> {
            let (w0, w1) = (i[0] / 64, i[1] / 64);
            let (words, rows) = (w1 - w0 + 1, j[1] - j[0] + 1);
            let radius = cells2.isqrt();
            let mut rows_of_width = vec![vec![]; radius + 1];
            for dy in 0..=radius {
                rows_of_width[(cells2 - dy * dy).isqrt()].push(dy);
            }
            let mut grown = vec![0u64; words * rows];
            let mut cur = vec![0u64; words];
            for s in 0..rows {
                let from = (j[0] + s) * stride + w0;
                cur.copy_from_slice(&bits[from..from + words]);
                cur[0] &= u64::MAX << (i[0] % 64);
                cur[words - 1] &= u64::MAX >> (63 - i[1] % 64);
                if cur.iter().all(|&w| w == 0) {
                    continue;
                }
                for (width, dys) in rows_of_width.iter().enumerate() {
                    for &dy in dys {
                        let targets = [Some(s + dy), (dy > 0).then(|| s.checked_sub(dy)).flatten()];
                        for t in targets.into_iter().flatten().filter(|&t| t < rows) {
                            for (o, c) in grown[t * words..(t + 1) * words].iter_mut().zip(&cur) {
                                *o |= c;
                            }
                        }
                    }
                    if width < radius {
                        let mut below = 0u64;
                        for w in 0..words {
                            let old = cur[w];
                            let above = if w + 1 < words { cur[w + 1] } else { 0 };
                            cur[w] = old | old << 1 | below >> 63 | old >> 1 | above << 63;
                            below = old;
                        }
                    }
                }
            }
            grown
        }

        let stride = 4usize;
        let nrows = 80usize;
        let set_bit = |buf: &mut [u64], x: usize, y: usize| {
            buf[y * stride + x / 64] |= 1u64 << (x % 64);
        };
        let mut patterns: Vec<(&str, Vec<u64>)> = Vec::new();
        // 1. Solid filled block (almost all interior bits) + bits outside window.
        let mut solid = vec![0u64; stride * nrows];
        for y in 0..nrows {
            for x in 0..stride * 64 {
                if (10..210).contains(&x) && (8..72).contains(&y) {
                    set_bit(&mut solid, x, y);
                }
            }
        }
        patterns.push(("solid_block", solid));
        // 2. Thin 1-cell horizontal & vertical slivers across word boundaries.
        let mut slivers = vec![0u64; stride * nrows];
        for x in 55..140 {
            set_bit(&mut slivers, x, 30);
        }
        for y in 5..75 {
            set_bit(&mut slivers, 63, y);
            set_bit(&mut slivers, 64, y);
            set_bit(&mut slivers, 127, y);
        }
        patterns.push(("word_boundary_slivers", slivers));
        // 3. Checkerboard + pseudo-random bits including window borders.
        let mut mixed = vec![0u64; stride * nrows];
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        for y in 0..nrows {
            for w in 0..stride {
                state = state
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                mixed[y * stride + w] = if y < 20 {
                    0x5555_5555_5555_5555u64 << (y % 2)
                } else {
                    state
                };
            }
        }
        patterns.push(("checker_and_random", mixed));

        let windows: &[([usize; 2], [usize; 2])] = &[
            ([5, 40], [3, 25]),   // single word, unaligned
            ([63, 64], [10, 40]), // 2 words, 1 bit on each side of word seam
            ([61, 130], [0, 79]), // 3 words, full height
            ([1, 254], [5, 74]),  // 4 words, nearly full width
        ];
        for (name, bits) in &patterns {
            for &(iw, jw) in windows {
                for cells2 in [0usize, 1, 2, 5, 25, 4096, 4225] {
                    let got =
                        Near::new(bits, stride, iw, jw, cells2, &crate::stock::NEVER).unwrap();
                    let want = reference_near(bits, stride, iw, jw, cells2);
                    assert_eq!(
                        got.grown, want,
                        "Near::new mismatch on {name}, iw={iw:?}, jw={jw:?}, cells2={cells2}"
                    );
                }
            }
        }
    }
}
