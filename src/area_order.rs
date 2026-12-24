//! The order in which the separate areas of a depth-by-depth clearing are
//! cut (#26): `Roughing`/`RestRoughing` (`crate::roughing`) and
//! `AdaptivePocket` (`crate::pocket_front`).
//!
//! A clearing cuts its region in layers. Where a layer's region has several
//! connected parts, cutting layer by layer sends the cutter from one to the
//! next on every layer. Finishing one area through its layers before the next
//! is the usual alternative ("by region" against "by level"). Each connected
//! part of a layer's region is a *piece* here, and `order` puts the pieces in
//! an order that changes nothing but the travel between them.
//!
//! # Which pieces may change places
//!
//! Say piece `i` comes before piece `j` layer by layer, `R_i` and `R_j` are
//! their regions, `r` is the cutter's radius, `z_j` the floor of `j`, and
//! `top` the highest stock the operation meets. They keep their order when
//!
//! * (a) `R_i` and `R_j` come within `slack` of each other, or
//! * (b) a section of the tool assembly of radius `R > r`, its lowest point
//!   `h` above the tip, has `z_j + h` under `top` (plus a guard), and the
//!   regions come within `slack + R - r` of each other.
//!
//! `slack` is two diagonals of a stock cell, both regions' boundary errors
//! and 64 tolerances. Every other pair may change places.
//!
//! **Claim.** In any order that keeps those pairs, whenever a piece is cut
//! every stock cell it cuts, steers by or proves its cuts from has the bounds
//! it has layer by layer, and every cell any section of its tool can meet has
//! those or lower ones. So each piece's moves have at least the clearances
//! they have layer by layer, and the stock left is the same.
//!
//! *Proof.*
//! 1. *What a piece changes.* Its cutter's centres stay `r` (and the
//!    allowance) inside its region whenever the tip is under the stock:
//!    every cut, link and entry is certified against the region. So the
//!    cutter stays in the region, and a cell whose bounds piece `i` changes
//!    has a point in `R_i` (up to its error) and lies within one cell
//!    diagonal of it. Nothing outside those cells changes.
//! 2. *What a piece reads.* A section of radius `R` about such a centre
//!    reaches `R - r` outside `R_j` at most, and not at all when `R <= r`;
//!    cells are read as far as that plus 32 tolerances. The steering grid of
//!    `engagement_front` looks three of its cells beyond the cutter from a
//!    centre that is more than one and a half of them further inside; its
//!    cells are no wider than the stock's, so that is less than a stock cell's
//!    diagonal outside `R_j`. A section whose lowest point is above every
//!    stock is stopped by nothing. The tip is nowhere lower than `z_j`, so a
//!    section with `z_j + h` over `top` is above it on every move of the
//!    piece. (Rapids across run over the top of the stock, or, with
//!    `travel_clearance_mm`, over the cells they pass, read when planned.)
//! 3. Let `j` be cut. The stock then differs from the stock it meets layer by
//!    layer only by what pieces changed that were on the other side of `j`:
//!    an `i` that came before `j` and now comes after it, or one that came
//!    after and now comes before.
//!    * `i` came before `j`: the pair is allowed to change places, so by (a)
//!      and (b) `R_i` is farther from `R_j` than any cell `j` reads plus the
//!      diagonal of 1. No cell `j` reads is one `i` changes.
//!    * `i` came after `j`, and is cut already: what it changed is lower, not
//!      higher, so no section meets more stock than before. By (a) none of it
//!      is a cell `j` cuts or steers by. A wide section of `j` may pass over
//!      it, lower than it was: more room, never less.
//! 4. By induction over the new order each piece finds the stock it finds
//!    layer by layer where it cuts and steers, so it cuts the same material,
//!    and what it changes for the pieces after it is the same.
//!
//! The top in (b) is the whole operation's, not the top of the layer above
//! `i`: a layer leaves slivers and corners at full height that a later piece
//! may still take, and until then a holder could meet them.
//!
//! What a piece's own plan relies on follows from (a), since a piece above
//! another always overlaps it: that the layers above are cut (their top, the
//! shank proven inside their cuts, the entries through cleared columns). From
//! where the cutter starts a piece depends on the piece before, so the passes
//! of a piece may run in another order; the material and the proofs do not.
//!
//! # The order
//!
//! Pieces joined by kept pairs, directly or through others, are one group;
//! groups are independent, and are cut one after the other in the order of
//! `crate::ordering::areas`, the search holes are ordered by. In a group the
//! first piece is cut, and what is left of the group may then fall apart into
//! independent groups again (an area that splits in two deeper down), which
//! are ordered from there and finished one at a time. While a group stays in
//! one the next piece is, of those whose earlier pieces are done, the first
//! that overlaps the piece just cut, or else the nearest.
use crate::{
    Point, ordering,
    planar::{
        Component, ConstructionOptions, PlanarRegion, PreparedRegion,
        segment_distance::{Piece as Edge, lower_distance},
    },
    stock::{CancelSignal, StockSpec},
    tool::PreparedAssembly,
};
use serde::Serialize;
use std::collections::HashMap;

/// The most pieces ordered: the search's bookkeeping grows with their square.
const MOST_PIECES: usize = 4096;

/// How the separate areas of a clearing were ordered (`crate::area_order`).
#[derive(Clone, Debug, Serialize)]
pub struct AreaOrderReport {
    /// Whether areas are finished through their layers before the next
    /// (each layer's report then names its area, `region_index`), or every
    /// layer is cut before the next.
    pub applied: bool,
    /// Areas nothing holds to each other, and the connected parts of the
    /// layers' regions they are made of.
    pub areas: usize,
    pub pieces: usize,
    /// Pairs of pieces kept in depth order although they lie apart: a
    /// section of the tool above the flutes could reach stock the other has
    /// still to cut.
    pub held_pairs: usize,
    /// Why the areas are not ordered.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

fn check(cancel: &impl CancelSignal) -> Result<(), String> {
    if cancel.is_cancelled() {
        Err("area ordering cancelled".into())
    } else {
        Ok(())
    }
}

struct Node {
    edges: [usize; 2],
    lo: Point,
    hi: Point,
    below: Option<[usize; 2]>,
}
impl Node {
    fn gap(&self, other: &Self) -> f64 {
        let d = |k: usize| {
            (other.lo[k] - self.hi[k])
                .max(self.lo[k] - other.hi[k])
                .max(0.)
        };
        metallic::hypot(d(0), d(1))
    }
}

/// One connected region, with its boundary's segments in a tree of boxes.
pub(crate) struct Area {
    region: PreparedRegion,
    edges: Vec<Edge>,
    nodes: Vec<Node>,
    /// A point of its outer boundary.
    outer: Point,
    error: f64,
    /// Where the area is taken to be when areas are ordered: the middle of
    /// its box, or, where that is not in it (a ring), the vertex nearest it.
    anchor: Point,
}
impl Area {
    fn new(region: PreparedRegion, tolerance_mm: f64) -> Result<Self, String> {
        let edges = region.boundary_pieces();
        let vertices: Vec<Point> = region
            .definition()
            .components
            .iter()
            .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
            .flat_map(|b| &b.vertices)
            .map(|v| [v[0], v[1]])
            .collect();
        let outer = *vertices.first().ok_or("an area to order has no boundary")?;
        let error =
            region.definition().boundary_error_mm + region.numerical_guard_mm() + tolerance_mm;
        let mut area = Self {
            edges,
            nodes: vec![],
            outer,
            error,
            anchor: outer,
            region,
        };
        area.grow([0, area.edges.len()]);
        let middle = {
            let whole = area.nodes.last().ok_or("an area to order has no edges")?;
            [
                (whole.lo[0] + whole.hi[0]) / 2.,
                (whole.lo[1] + whole.hi[1]) / 2.,
            ]
        };
        let distance = |p: &Point| metallic::hypot(p[0] - middle[0], p[1] - middle[1]);
        area.anchor = if area.holds(middle)? {
            middle
        } else {
            vertices
                .into_iter()
                .min_by(|a, b| distance(a).total_cmp(&distance(b)))
                .unwrap_or(outer)
        };
        Ok(area)
    }
    /// The tree over the edges `at[0]..at[1]`, consecutive along the
    /// boundary and so near each other: its root is the last node.
    fn grow(&mut self, at: [usize; 2]) -> usize {
        let node = if at[1] - at[0] <= 4 {
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for edge in &self.edges[at[0]..at[1]] {
                let [a, b] = edge.bounds();
                for k in 0..2 {
                    lo[k] = lo[k].min(a[k]);
                    hi[k] = hi[k].max(b[k]);
                }
            }
            Node {
                edges: at,
                lo,
                hi,
                below: None,
            }
        } else {
            let middle = at[0] + (at[1] - at[0]) / 2;
            let below = [self.grow([at[0], middle]), self.grow([middle, at[1]])];
            let [a, b] = below.map(|k| (self.nodes[k].lo, self.nodes[k].hi));
            Node {
                edges: at,
                lo: [a.0[0].min(b.0[0]), a.0[1].min(b.0[1])],
                hi: [a.1[0].max(b.1[0]), a.1[1].max(b.1[1])],
                below: Some(below),
            }
        };
        self.nodes.push(node);
        self.nodes.len() - 1
    }
    fn holds(&self, p: Point) -> Result<bool, String> {
        Ok(self
            .region
            .query(p)?
            .signed_clearance_mm
            .is_some_and(|d| d >= 0.))
    }
    /// Whether the two regions overlap or come within `reach` of each other.
    /// Where their boundaries do not, two connected regions overlap only if
    /// the outer boundary of one lies in the other.
    fn near(&self, other: &Self, reach: f64) -> Result<bool, String> {
        let mut stack = vec![(self.nodes.len() - 1, other.nodes.len() - 1)];
        if self.nodes[stack[0].0].gap(&other.nodes[stack[0].1]) > reach {
            return Ok(false);
        }
        while let Some((i, j)) = stack.pop() {
            let (a, b) = (&self.nodes[i], &other.nodes[j]);
            if a.gap(b) > reach {
                continue;
            }
            let wide = |n: &Node| n.edges[1] - n.edges[0];
            match (a.below, b.below) {
                (None, None) => {
                    let magnitude = [a.lo, a.hi, b.lo, b.hi]
                        .iter()
                        .flatten()
                        .fold(1f64, |m, v| m.max(v.abs()));
                    let guard = 4096. * f64::EPSILON * magnitude;
                    for p in &self.edges[a.edges[0]..a.edges[1]] {
                        for q in &other.edges[b.edges[0]..b.edges[1]] {
                            if lower_distance(p, q, guard) <= reach + guard {
                                return Ok(true);
                            }
                        }
                    }
                }
                (Some(below), None) => stack.extend(below.map(|k| (k, j))),
                (None, Some(below)) => stack.extend(below.map(|k| (i, k))),
                (Some(left), Some(right)) => {
                    if wide(a) >= wide(b) {
                        stack.extend(left.map(|k| (k, j)));
                    } else {
                        stack.extend(right.map(|k| (i, k)));
                    }
                }
            }
        }
        Ok(self.holds(other.outer)? || other.holds(self.outer)?)
    }
}

/// One connected part of a layer's region.
pub(crate) struct Split {
    /// Its place among the region's components.
    pub component: usize,
    /// The region to plan: the part, and with the layer's first one the
    /// parts nothing is cut in, so that the layer's report still counts
    /// what is left there.
    pub region: PlanarRegion,
    pub area: Area,
}

/// The parts of a layer's region something may be cut in. `reach` is how far
/// inside its region a cutter centre stays at least (radius and allowance):
/// no centre fits in a part with less area than a disk of it, or a narrower
/// box. `idle` says of a part that nothing is cut in it for another reason.
/// None at all: the layer is left whole.
pub(crate) fn split(
    region: &PlanarRegion,
    reach: f64,
    options: ConstructionOptions,
    idle: impl Fn(&PreparedRegion) -> Result<bool, String>,
) -> Result<Vec<Split>, String> {
    let with = |components: Vec<Component>| PlanarRegion {
        version: region.version,
        units: region.units.clone(),
        name: region.name.clone(),
        boundary_error_mm: region.boundary_error_mm,
        components,
        source: region.source.clone(),
    };
    let mut parts: Vec<Split> = vec![];
    let mut left = vec![];
    for (i, component) in region.components.iter().enumerate() {
        let alone = with(vec![component.clone()]);
        let prepared = alone.prepare(options)?;
        let narrow = prepared
            .bounds()
            .is_none_or(|[x0, y0, x1, y1]| (x1 - x0).min(y1 - y0) < 2. * reach)
            || prepared.summary().area_mm2 < std::f64::consts::PI * reach * reach;
        if narrow || idle(&prepared)? {
            left.push(i);
        } else {
            parts.push(Split {
                component: i,
                region: alone,
                area: Area::new(prepared, options.tolerance_mm)?,
            });
        }
    }
    if let Some(first) = parts.first_mut()
        && !left.is_empty()
    {
        left.push(first.component);
        left.sort_unstable();
        first.region = with(
            left.into_iter()
                .map(|i| region.components[i].clone())
                .collect(),
        );
    }
    Ok(parts)
}

/// What decides which pieces may change places (the module's rule).
pub(crate) struct Rule {
    /// Per section wider than the cutter: how far above the tip its lowest
    /// point is, and how much wider it is.
    wider: Vec<(f64, f64)>,
    top_mm: f64,
    slack_mm: f64,
}
impl Rule {
    /// `top_mm`: the highest stock the operation meets.
    pub(crate) fn new(
        tool: &PreparedAssembly,
        spec: &StockSpec,
        top_mm: f64,
        tolerance_mm: f64,
    ) -> Result<Self, String> {
        let r = tool.cutter().definition().diameter_mm / 2.;
        let sections = crate::verification::parts(tool)?
            .iter()
            .map(|p| (p.min, p.radius.max_over(p.min, p.max)))
            .collect::<Vec<_>>();
        let (_, _, cell) = spec.grid()?;
        Ok(Self::of(r, &sections, cell, top_mm, tolerance_mm))
    }
    fn of(r: f64, sections: &[(f64, f64)], cell: [f64; 2], top_mm: f64, tolerance_mm: f64) -> Self {
        Self {
            wider: sections
                .iter()
                .filter(|(_, radius)| *radius > r)
                .map(|(bottom, radius)| (*bottom, radius - r))
                .collect(),
            top_mm: top_mm + 64. * tolerance_mm,
            slack_mm: 2. * metallic::hypot(cell[0], cell[1]) + 64. * tolerance_mm,
        }
    }
    /// How far outside its region a tool with its tip at `floor` can meet
    /// stock.
    fn reach(&self, floor: f64) -> f64 {
        self.wider
            .iter()
            .filter(|(bottom, _)| floor + bottom < self.top_mm)
            .map(|(_, wider)| *wider)
            .fold(0., f64::max)
    }
}

/// A piece: its region (of `areas`) and the layer it is cut in.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Piece {
    pub area: usize,
    pub layer: usize,
    pub floor_mm: f64,
}

/// Rows of bits.
struct Bits {
    width: usize,
    words: Vec<u64>,
}
impl Bits {
    fn new(n: usize) -> Self {
        let width = n.div_ceil(64);
        Self {
            width,
            words: vec![0; width * n],
        }
    }
    fn set(&mut self, i: usize, j: usize) {
        self.words[i * self.width + j / 64] |= 1 << (j % 64);
    }
    fn at(&self, i: usize, j: usize) -> bool {
        self.words[i * self.width + j / 64] >> (j % 64) & 1 == 1
    }
    fn row(&self, i: usize) -> &[u64] {
        &self.words[i * self.width..][..self.width]
    }
}

/// The pairs of pieces the rule keeps in order.
struct Pairs {
    /// `before(j)`: the pieces that stay before `j`.
    before: Bits,
    /// The same pairs, both ways.
    joined: Bits,
    /// The pairs that overlap or nearly do (the rule's (a)), both ways.
    beside: Bits,
    held: usize,
}
impl Pairs {
    /// `pieces` in the order they are cut in layer by layer.
    fn new(
        areas: &[Area],
        pieces: &[Piece],
        rule: &Rule,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let n = pieces.len();
        let mut pairs = Self {
            before: Bits::new(n),
            joined: Bits::new(n),
            beside: Bits::new(n),
            held: 0,
        };
        // Levels of one pocket share their areas: asked once.
        let mut known: HashMap<(usize, usize, u64), bool> = HashMap::new();
        for (j, later) in pieces.iter().enumerate() {
            let reach = rule.reach(later.floor_mm);
            for (i, earlier) in pieces[..j].iter().enumerate() {
                check(cancel)?;
                let (a, b) = (earlier.area.min(later.area), earlier.area.max(later.area));
                let mut near = |reach: f64| -> Result<bool, String> {
                    if a == b {
                        return Ok(true);
                    }
                    if let Some(answer) = known.get(&(a, b, reach.to_bits())) {
                        return Ok(*answer);
                    }
                    let errors = areas[a].error + areas[b].error;
                    let answer = areas[a].near(&areas[b], rule.slack_mm + errors + reach)?;
                    known.insert((a, b, reach.to_bits()), answer);
                    Ok(answer)
                };
                let beside = near(0.)?;
                if beside {
                    pairs.beside.set(i, j);
                    pairs.beside.set(j, i);
                }
                if beside || (reach > 0. && near(reach)?) {
                    pairs.held += usize::from(!beside);
                    pairs.before.set(j, i);
                    pairs.joined.set(i, j);
                    pairs.joined.set(j, i);
                }
            }
        }
        Ok(pairs)
    }
    /// The groups `set` (ascending) falls into, each ascending, by their
    /// first pieces.
    fn groups(&self, set: &[usize]) -> Vec<Vec<usize>> {
        let mut unseen = self.bits_of(set);
        let mut groups = vec![];
        for &first in set {
            if unseen[first / 64] >> (first % 64) & 1 == 0 {
                continue;
            }
            unseen[first / 64] &= !(1 << (first % 64));
            let mut group = vec![first];
            let mut at = 0;
            while at < group.len() {
                for (w, (joined, unseen)) in self
                    .joined
                    .row(group[at])
                    .iter()
                    .zip(unseen.iter_mut())
                    .enumerate()
                {
                    let mut new = joined & *unseen;
                    *unseen &= !new;
                    while new != 0 {
                        group.push(w * 64 + new.trailing_zeros() as usize);
                        new &= new - 1;
                    }
                }
                at += 1;
            }
            group.sort_unstable();
            groups.push(group);
        }
        groups
    }
    fn bits_of(&self, set: &[usize]) -> Vec<u64> {
        let mut bits = vec![0u64; self.joined.width];
        for &i in set {
            bits[i / 64] |= 1 << (i % 64);
        }
        bits
    }
}

/// The order found.
pub(crate) struct Order {
    /// The pieces, in the order to cut them.
    pub sequence: Vec<usize>,
    /// Per piece: its area, counted in the order the areas are cut.
    pub group: Vec<usize>,
    pub groups: usize,
    pub held_pairs: usize,
    beside: Bits,
}
impl Order {
    /// Whether two pieces overlap, or nearly do.
    pub(crate) fn beside(&self, i: usize, j: usize) -> bool {
        self.beside.at(i, j)
    }
    /// Whether any layer is left for a later one, and so whether this is
    /// another order than layer by layer.
    pub(crate) fn changes(&self, pieces: &[Piece]) -> bool {
        self.sequence
            .windows(2)
            .any(|w| pieces[w[0]].layer > pieces[w[1]].layer)
    }
    pub(crate) fn report(&self, applied: bool) -> AreaOrderReport {
        AreaOrderReport {
            applied,
            areas: self.groups,
            pieces: self.sequence.len(),
            held_pairs: self.held_pairs,
            reason: (!applied).then(|| {
                if self.held_pairs > 0 {
                    format!(
                        "{} pairs of areas lie so near each other that a section of the tool above its flutes could reach stock the other still has to cut",
                        self.held_pairs
                    )
                } else {
                    "nothing is saved: no area has a layer that can be cut before another area's upper layers".into()
                }
            }),
        }
    }
}

/// The order of `pieces` (given layer by layer, each layer's in its region's
/// order) from the position `start`.
pub(crate) fn order(
    areas: &[Area],
    pieces: &[Piece],
    rule: &Rule,
    start: Point,
    cancel: &impl CancelSignal,
) -> Result<Order, String> {
    let n = pieces.len();
    if n > MOST_PIECES {
        return Err(format!(
            "the layers have {n} separate parts, more than the {MOST_PIECES} that are ordered"
        ));
    }
    let pairs = Pairs::new(areas, pieces, rule, cancel)?;
    let anchor = |i: usize| areas[pieces[i].area].anchor;
    // The groups still to be cut, the next one last.
    let mut waiting: Vec<Vec<usize>> = vec![];
    let enter = |waiting: &mut Vec<Vec<usize>>, mut groups: Vec<Vec<usize>>, from: Point| {
        // A group's first piece waits for none of it.
        let places: Vec<Point> = groups.iter().map(|g| anchor(g[0])).collect();
        let order = ordering::areas(&places, from, cancel)?;
        for k in order.into_iter().rev() {
            waiting.push(std::mem::take(&mut groups[k]));
        }
        Ok::<(), String>(())
    };
    let all: Vec<usize> = (0..n).collect();
    enter(&mut waiting, pairs.groups(&all), start)?;
    let groups = waiting.len();
    let mut group = vec![0; n];
    for (k, pieces) in waiting.iter().rev().enumerate() {
        for &i in pieces {
            group[i] = k;
        }
    }
    let mut sequence: Vec<usize> = Vec::with_capacity(n);
    while let Some(mut set) = waiting.pop() {
        check(cancel)?;
        let bits = pairs.bits_of(&set);
        let last = sequence.last().copied();
        let waits = |j: usize| {
            let mut before = pairs.before.row(j).iter().zip(&bits);
            before.any(|(a, b)| a & b != 0)
        };
        let ready: Vec<usize> = set.iter().copied().filter(|&j| !waits(j)).collect();
        let distance = |j: usize| {
            let (p, from) = (anchor(j), last.map_or(start, anchor));
            metallic::hypot(p[0] - from[0], p[1] - from[1])
        };
        let next = ready
            .iter()
            .copied()
            .find(|&j| last.is_some_and(|last| pairs.beside.at(last, j)))
            .or_else(|| {
                ready
                    .iter()
                    .copied()
                    .min_by(|&a, &b| distance(a).total_cmp(&distance(b)).then(a.cmp(&b)))
            })
            .ok_or("no area is ready to be cut")?;
        sequence.push(next);
        set.retain(|&j| j != next);
        enter(&mut waiting, pairs.groups(&set), anchor(next))?;
    }
    Ok(Order {
        sequence,
        group,
        groups,
        held_pairs: pairs.held,
        beside: pairs.beside,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{planar::Boundary, stock::NEVER};

    const OPTIONS: ConstructionOptions = ConstructionOptions { tolerance_mm: 1e-5 };

    /// `[x0, y0, x1, y1]`.
    type Rect = [f64; 4];

    fn ring(r: Rect) -> Boundary {
        Boundary {
            vertices: vec![
                [r[0], r[1], 0.],
                [r[2], r[1], 0.],
                [r[2], r[3], 0.],
                [r[0], r[3], 0.],
            ],
        }
    }
    fn region(parts: &[(Rect, &[Rect])]) -> PlanarRegion {
        PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "areas".into(),
            boundary_error_mm: 0.,
            components: parts
                .iter()
                .map(|(outer, holes)| Component {
                    outer: ring(*outer),
                    holes: holes.iter().map(|h| ring(*h)).collect(),
                })
                .collect(),
            source: serde_json::Value::Null,
        }
    }
    fn area(outer: Rect, holes: &[Rect]) -> Area {
        let prepared = region(&[(outer, holes)]).prepare(OPTIONS).unwrap();
        Area::new(prepared, OPTIONS.tolerance_mm).unwrap()
    }
    /// The gap between two boxes.
    fn gap(a: Rect, b: Rect) -> f64 {
        let d = |k: usize| (b[k] - a[k + 2]).max(a[k] - b[k + 2]).max(0.);
        d(0).hypot(d(1))
    }
    /// A small reproducible generator (Lehmer's, modulus 2^31 - 1).
    struct Dice(u64);
    impl Dice {
        fn below(&mut self, n: usize) -> usize {
            self.0 = self.0 * 48271 % 2_147_483_647;
            self.0 as usize % n
        }
        fn between(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.below(100_001) as f64 / 100_000.
        }
    }

    #[test]
    fn near_measures_regions_apart_nested_and_overlapping() {
        let near = |a: &Area, b: &Area, reach: f64| {
            let one = a.near(b, reach).unwrap();
            assert_eq!(one, b.near(a, reach).unwrap());
            one
        };
        let mut dice = Dice(7);
        for _ in 0..300 {
            let mut side = || {
                let (x, y) = (dice.between(0., 40.), dice.between(0., 40.));
                [x, y, x + dice.between(1., 15.), y + dice.between(1., 15.)]
            };
            let (a, b) = (side(), side());
            let apart = gap(a, b);
            let (a, b) = (area(a, &[]), area(b, &[]));
            assert!(near(&a, &b, apart + 1e-6), "{apart}");
            if apart > 2e-6 {
                assert!(!near(&a, &b, apart - 1e-6), "{apart}");
            }
        }
        // A pocket inside a ring: apart by the wall between them, though the
        // boxes overlap.
        let ring = area([0., 0., 60., 60.], &[[20., 20., 40., 40.]]);
        let pocket = area([24., 25., 34., 35.], &[]);
        assert!(!near(&ring, &pocket, 3.999));
        assert!(near(&ring, &pocket, 4.001));
        // One region well inside another overlaps it, however far their
        // boundaries are apart.
        assert!(near(&area([0., 0., 60., 60.], &[]), &pocket, 0.));
        // Many segments: circles 30 mm apart, 1.5 mm between them.
        let circle = |x: f64, r: f64| {
            let region = PlanarRegion::circle("c", [x, 0.], r).unwrap();
            let prepared = region.prepare(OPTIONS).unwrap();
            Area::new(prepared, OPTIONS.tolerance_mm).unwrap()
        };
        let (left, right) = (circle(0., 14.), circle(30., 14.5));
        assert!(!near(&left, &right, 1.499));
        assert!(near(&left, &right, 1.501));
    }

    /// The heights a part's columns stand at, on a grid of 1 mm cells.
    struct Columns {
        n: usize,
        top: Vec<f64>,
    }
    impl Columns {
        fn cell(&self, k: usize) -> Rect {
            let (x, y) = ((k % self.n) as f64, (k / self.n) as f64);
            [x, y, x + 1., y + 1.]
        }
    }
    /// One piece of the brute-force test: a rectangle cut to a floor.
    #[derive(Clone, Copy, Debug)]
    struct Cut {
        rect: Rect,
        layer: usize,
        floor: f64,
    }
    /// The sections (by their place) and cells that overlap; and the heights
    /// of the cells under a piece's own region.
    type Met = (Vec<(usize, usize)>, Vec<(usize, f64)>);
    /// What cutting `cut` meets: the cells in which some section, somewhere on
    /// the piece's centres, overlaps material standing above its lowest point;
    /// and the heights of the cells under its own region. Then cut it.
    fn meet(columns: &mut Columns, cut: Cut, r: f64, sections: &[(f64, f64)]) -> Met {
        let centres = [
            cut.rect[0] + r,
            cut.rect[1] + r,
            cut.rect[2] - r,
            cut.rect[3] - r,
        ];
        let (mut met, mut own) = (vec![], vec![]);
        for k in 0..columns.top.len() {
            let cell = columns.cell(k);
            for (s, (bottom, radius)) in sections.iter().enumerate() {
                if gap(centres, cell) < *radius && columns.top[k] > cut.floor + bottom {
                    met.push((s, k));
                }
            }
            if gap(cut.rect, cell) == 0. {
                own.push((k, columns.top[k]));
            }
        }
        for (k, _) in &own {
            let cell = columns.cell(*k);
            // A cell the region only partly covers keeps its bound.
            let whole = cell[0] >= cut.rect[0]
                && cell[1] >= cut.rect[1]
                && cell[2] <= cut.rect[2]
                && cell[3] <= cut.rect[3];
            if whole {
                columns.top[*k] = columns.top[*k].min(cut.floor);
            }
        }
        (met, own)
    }

    #[test]
    fn no_order_the_rule_allows_brings_a_section_nearer_to_stock_or_changes_a_cut() {
        const TOP: f64 = 12.;
        let mut dice = Dice(20_261_223);
        let (mut changed, mut held, mut free, mut hazards) = (0, 0, 0, 0);
        for trial in 0..400 {
            let r = 1.5;
            // The flutes; a shank at any height, as wide or wider; a holder.
            let shank = dice.between(1.5, 4.);
            let above = dice.between(2., 9.);
            let sections = [
                (0., r),
                (above, shank),
                (above + dice.between(1., 6.), dice.between(4., 14.)),
            ];
            // Up to four pockets in a row, walls of any width between them,
            // each to its own depth; some go on as two below a ledge.
            let layers = 2 + dice.below(3);
            let mut pockets: Vec<(Rect, usize, bool)> = vec![];
            let mut x = 1. + dice.between(0., 2.);
            for _ in 0..2 + dice.below(3) {
                let width = dice.between(3.5, 13.);
                let y = dice.between(1., 5.);
                let rect = [x, y, x + width, y + dice.between(3.5, 14.)];
                pockets.push((rect, 1 + dice.below(layers), dice.below(3) == 0));
                x += width + dice.between(0.5, 9.);
            }
            let mut cuts = vec![];
            for layer in 0..layers {
                let floor = TOP - 3. * (layer + 1) as f64;
                for &([x0, y0, x1, y1], depth, splits) in &pockets {
                    if layer >= depth {
                        continue;
                    }
                    let third = (x1 - x0) / 3.;
                    let parts = if splits && layer > 0 && third > 3.2 {
                        vec![[x0, y0, x0 + third, y1], [x1 - third, y0, x1, y1]]
                    } else {
                        vec![[x0, y0, x1, y1]]
                    };
                    cuts.extend(parts.into_iter().map(|rect| Cut { rect, layer, floor }));
                }
            }
            let areas: Vec<Area> = cuts.iter().map(|c| area(c.rect, &[])).collect();
            let pieces: Vec<Piece> = cuts
                .iter()
                .enumerate()
                .map(|(area, c)| Piece {
                    area,
                    layer: c.layer,
                    floor_mm: c.floor,
                })
                .collect();
            let rule = Rule::of(r, &sections, [1., 1.], TOP, 1e-5);
            let pairs = Pairs::new(&areas, &pieces, &rule, &NEVER).unwrap();
            let run = |sequence: &[usize]| {
                let n = 96;
                let mut columns = Columns {
                    n,
                    top: vec![TOP; n * 24],
                };
                let mut seen = vec![(vec![], vec![]); cuts.len()];
                for &i in sequence {
                    seen[i] = meet(&mut columns, cuts[i], r, &sections);
                }
                (seen, columns.top)
            };
            let given: Vec<usize> = (0..cuts.len()).collect();
            let (by_layer, left) = run(&given);
            let found = order(&areas, &pieces, &rule, [0., 0.], &NEVER).unwrap();
            changed += usize::from(found.changes(&pieces));
            held += usize::from(found.held_pairs > 0);
            // The order chosen, and others the rule allows: any piece whose
            // kept predecessors are cut may be next.
            let mut orders = vec![found.sequence.clone()];
            for _ in 0..3 {
                let mut waiting = given.clone();
                let mut sequence = vec![];
                while !waiting.is_empty() {
                    let ready: Vec<usize> = waiting
                        .iter()
                        .copied()
                        .filter(|&j| waiting.iter().all(|&i| !pairs.before.at(j, i)))
                        .collect();
                    let next = ready[dice.below(ready.len())];
                    waiting.retain(|&j| j != next);
                    sequence.push(next);
                }
                orders.push(sequence);
            }
            for sequence in &orders {
                let mut all = sequence.clone();
                all.sort_unstable();
                assert_eq!(all, given, "trial {trial}: a piece is lost or cut twice");
                let (seen, stock) = run(sequence);
                assert_eq!(stock, left, "trial {trial}: other stock is left");
                for (i, ((met, own), (met_before, own_before))) in
                    seen.iter().zip(&by_layer).enumerate()
                {
                    assert_eq!(
                        own, own_before,
                        "trial {trial}: piece {i} finds other stock"
                    );
                    let new: Vec<_> = met.iter().filter(|m| !met_before.contains(m)).collect();
                    assert!(
                        new.is_empty(),
                        "trial {trial}, {sequence:?}: cutting {:?} a section meets {new:?}",
                        cuts[i]
                    );
                }
                free += 1;
            }
            // The rule is needed: pocket by pocket without it a section does
            // come to stand in stock in some of these.
            let mut by_area = given.clone();
            by_area.sort_by(|&a, &b| {
                let pocket = |i: usize| {
                    let at = |p: &(Rect, usize, bool)| gap(p.0, cuts[i].rect) == 0.;
                    pockets.iter().position(at)
                };
                pocket(a).cmp(&pocket(b)).then(a.cmp(&b))
            });
            let (seen, _) = run(&by_area);
            hazards += usize::from(
                seen.iter()
                    .zip(&by_layer)
                    .any(|((met, _), (before, _))| met.iter().any(|m| !before.contains(m))),
            );
        }
        assert_eq!(free, 1600);
        assert!(changed > 50, "{changed} orders changed");
        assert!(held > 50, "{held} held by a section");
        assert!(hazards > 20, "{hazards} orders without the rule meet stock");
    }

    /// Two pockets side by side under one opening, and a third apart.
    fn split_below() -> (Vec<Area>, Vec<Piece>) {
        let rects = [
            // Z9: the opening, and the pocket apart.
            ([0., 0., 40., 20.], 0, 9.),
            ([60., 0., 80., 20.], 0, 9.),
            // Z6 and Z3: the opening's two pockets, and the one apart.
            ([0., 0., 15., 20.], 1, 6.),
            ([25., 0., 40., 20.], 1, 6.),
            ([60., 0., 80., 20.], 1, 6.),
            ([0., 0., 15., 20.], 2, 3.),
            ([25., 0., 40., 20.], 2, 3.),
            ([60., 0., 80., 20.], 2, 3.),
        ];
        let areas = rects.iter().map(|(r, _, _)| area(*r, &[])).collect();
        let pieces = rects
            .iter()
            .enumerate()
            .map(|(area, &(_, layer, floor_mm))| Piece {
                area,
                layer,
                floor_mm,
            })
            .collect();
        (areas, pieces)
    }

    #[test]
    fn an_area_that_splits_is_finished_one_branch_at_a_time() {
        let (areas, pieces) = split_below();
        let slim = Rule::of(3., &[(0., 3.), (20., 9.)], [0.5, 0.5], 12., 1e-5);
        let found = order(&areas, &pieces, &slim, [0., 0.], &NEVER).unwrap();
        // The opening, its near pocket down, its far one down, the one apart.
        // (From the opening's middle both pockets are as near: the first
        // stays first, and the far one leaves the shorter way on.)
        assert_eq!(found.sequence, [0, 2, 5, 3, 6, 1, 4, 7]);
        assert_eq!(found.group, [0, 1, 0, 0, 1, 0, 0, 1]);
        assert_eq!((found.groups, found.held_pairs), (2, 0));
        assert!(found.changes(&pieces));
        let report = found.report(true);
        assert_eq!((report.areas, report.pieces, report.reason), (2, 8, None));
        // From the other side the pocket apart comes first.
        let found = order(&areas, &pieces, &slim, [90., 0.], &NEVER).unwrap();
        assert_eq!(found.sequence, [1, 4, 7, 0, 2, 5, 3, 6]);
    }

    #[test]
    fn a_holder_that_would_reach_standing_stock_keeps_the_layers_in_order() {
        let (areas, pieces) = split_below();
        // 5 mm above the tip, a holder 12 mm wider than the cutter: at Z6 it
        // stands at Z11, under the stock's top at Z12, and reaches over the
        // 10 mm between the opening's pockets, not the 20 mm to the third.
        let wide = Rule::of(3., &[(0., 3.), (5., 15.)], [0.5, 0.5], 12., 1e-5);
        let found = order(&areas, &pieces, &wide, [0., 0.], &NEVER).unwrap();
        assert_eq!(found.sequence, [0, 2, 3, 5, 6, 1, 4, 7]);
        // (2, 3), (2, 6), (3, 5) and (5, 6).
        assert_eq!(found.held_pairs, 4);
        // Reaching every other from each, nothing may change places.
        let wider = Rule::of(3., &[(0., 3.), (5., 50.)], [0.5, 0.5], 12., 1e-5);
        let found = order(&areas, &pieces, &wider, [0., 0.], &NEVER).unwrap();
        assert!(!found.changes(&pieces), "{:?}", found.sequence);
        let report = found.report(false);
        assert!(report.reason.unwrap().contains("section of the tool"));
        // The same holder above the stock's top reaches nothing.
        let high = Rule::of(3., &[(0., 3.), (9.1, 25.)], [0.5, 0.5], 12., 1e-5);
        let found = order(&areas, &pieces, &high, [0., 0.], &NEVER).unwrap();
        assert_eq!(found.sequence, [0, 2, 5, 3, 6, 1, 4, 7]);
    }

    #[test]
    fn parts_nothing_is_cut_in_stay_with_the_first_that_is() {
        let hairline = [0., 30., 40., 30.5];
        let outside = [100., 0., 140., 20.];
        let parts = [
            (hairline, [].as_slice()),
            ([0., 0., 15., 20.], &[]),
            (outside, &[]),
            ([25., 0., 40., 20.], &[]),
        ];
        let idle = |part: &PreparedRegion| Ok(part.bounds().unwrap()[0] >= 100.);
        let found = split(&region(&parts), 3., OPTIONS, idle).unwrap();
        let which: Vec<_> = found
            .iter()
            .map(|s| (s.component, s.region.components.len()))
            .collect();
        assert_eq!(which, [(1, 3), (3, 1)]);
        // Too little area for a disk, though its box has room.
        let thin_ring = [([0., 0., 40., 40.], [[0.4, 0.4, 39.6, 39.6]].as_slice())];
        assert!(PlanarRegion::prepare(&region(&thin_ring), OPTIONS).is_ok());
        let found = split(&region(&thin_ring), 5., OPTIONS, |_| Ok(false)).unwrap();
        assert!(found.is_empty(), "64 mm2 hold no disk of 78 mm2");
    }

    #[test]
    fn ordering_stops_when_cancelled_and_refuses_too_many_pieces() {
        let (areas, pieces) = split_below();
        let rule = Rule::of(3., &[(0., 3.)], [0.5, 0.5], 12., 1e-5);
        let polls = std::cell::Cell::new(0);
        let full = || {
            polls.set(polls.get() + 1);
            false
        };
        order(&areas, &pieces, &rule, [0., 0.], &full).unwrap();
        let needed = polls.get();
        assert!(needed > pieces.len());
        for stop in [1, needed / 2, needed] {
            polls.set(0);
            let cancel = || {
                polls.set(polls.get() + 1);
                polls.get() >= stop
            };
            let error = order(&areas, &pieces, &rule, [0., 0.], &cancel)
                .err()
                .unwrap();
            assert!(error.contains("cancelled"), "{error}");
        }
        let many = vec![pieces[0]; MOST_PIECES + 1];
        let error = order(&areas, &many, &rule, [0., 0.], &NEVER).err().unwrap();
        assert!(error.contains("4097 separate parts"), "{error}");
    }
}
