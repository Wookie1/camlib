//! What cutters leave of a round bar, whatever way they went: the solid as a
//! mesh that is proven, facet by facet, against every place of the cutters.
//!
//! The cutters' places are given ([`Run`]: straight joint moves, and areas
//! the centres fill). The mesh is made without regard to what the work was:
//! space is divided into cubes, finer where the surface asks for it; every
//! cube the surface passes through gets one corner of the mesh, where the
//! surfaces that cross its edges meet; and every edge the surface crosses
//! joins the corners of the four cubes round it (dual contouring of Hermite
//! data: Ju, Losasso, Schaefer and Warren, SIGGRAPH 2002). Such a mesh is
//! closed, and keeps the edges of the solid sharp.
//!
//! How good it is does not follow from how it was made, so it is proven, and
//! what is stated is what was proven. Claim: a point farther than `t` from
//! every facet is inside the mesh when it is left and outside when it is
//! taken. For that it is shown of each facet, whole:
//!
//! 1. It does not touch the *core* of any cutter at any place: a solid inside
//!    the cutter with every point of the cutter within `t` of it
//!    (`Solid::core`); and it is not farther than `t` outside the bar.
//! 2. Moved a little, it lies wholly in what is taken: inside a cutter, or
//!    outside the bar. Each corner of the mesh is moved once, by at most `t`,
//!    and its facets go with it.
//!
//! And of the mesh, that it is closed, and by the angle its facets fill as
//! seen from there that it goes once round the middle of the bar.
//!
//! *Taken points.* From a point of a core the way out along the cutter's axis
//! stays in the core, which does not narrow toward the spindle, and ends
//! outside the bar by more than `t`. By (1) it meets no facet, so the mesh
//! does not go round that point. A point of a cutter that is farther than `t`
//! from the mesh reaches a point of the core without meeting a facet: the
//! mesh does not go round it either. (Nor one outside the bar: the mesh is
//! nowhere more than `t` out, so straight out from there it is not met.)
//!
//! *Points left.* While the corners move, every point of the mesh moves by at
//! most `t`, so the mesh never passes a point that is farther than `t` from
//! it: the moved mesh goes round it as often as the mesh does. But by (2) the
//! moved mesh has no point in what is left, and what is left is in one piece
//! with the bar's middle: along a path in it nothing changes, and the mesh
//! goes round the middle once. (A piece cut loose all round is not in one
//! piece with it. It falls off, and nothing is claimed of it.)
//!
//! Nothing here is a sample. For (1) a plane is put between the facet and the
//! core, one plane for the whole of a straight move, or they are farther
//! apart than the facet is wide. For (2) the three corners are inside one
//! cutter at one place, which is convex, or the facet's nearest place to the
//! axis is outside the bar. Where neither says enough the facet is halved for
//! the proof; where it is wrong its cubes are divided and the mesh made
//! again.
//!
//! What the cutters' own places are off by is in it ([`Shares`]). Over a
//! piece of a move a point is taken past the cutter on a straight line, up to
//! `bow` from its way: that is added on both sides. Where the places are
//! chords of the true ones, which moves a cutter by up to `chord`, (2) asks
//! that much more depth. And where the true places are only known to be
//! between two sets, (1) is shown for the larger and (2) for the smaller.
use crate::{
    Point,
    motion::Vec3,
    rotary::{RoundAxis, Station},
    stock::CancelSignal,
    tool::{Cutter, profile::Solid},
};
use std::{
    collections::{BTreeSet, HashMap, HashSet},
    f64::consts::{PI, TAU},
};

/// Halvings of the first cube, which holds the whole bar.
const LEVELS: u32 = 20;
/// The most cubes a mesh is made with: a few hundred megabytes.
const MOST_CUBES: usize = 6_000_000;
/// The most pieces the runs are cut into.
const MOST_PIECES: usize = 2_000_000;
/// Halvings of a facet for its proof: far more than its size needs.
const PROOF_DEPTH: u32 = 40;
/// Numeric safety: a plane that touches a core within this is between.
const TOUCHES_MM: f64 = 1e-9;

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn length(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
fn mix(a: Vec3, b: Vec3, s: f64) -> Vec3 {
    std::array::from_fn(|i| a[i] + s * (b[i] - a[i]))
}

/// How a solid's error is spent.
pub(super) struct Shares {
    /// `t` of the module's description.
    pub within: f64,
    /// How far a point may leave its straight line past a cutter.
    pub bow: f64,
    /// How far chords for arcs may move a cutter.
    pub chord: f64,
}
impl Shares {
    /// Of an error: a point of a cutter is within `within` of its core, the
    /// core's and the point's own places a bow off each, and the cutter's a
    /// chord.
    pub(super) fn of(error: f64) -> Self {
        let (bow, chord) = (error / 32., error / 32.);
        Self {
            within: error - 2. * bow - chord,
            bow,
            chord,
        }
    }
}

/// Places a cutter's centre goes: along straight joint moves, and over the
/// whole of areas at one distance from the axis, whose outlines are among the
/// moves.
#[derive(Clone, Default)]
pub(super) struct Reach {
    pub moves: Vec<[Station; 2]>,
    /// The tip's distance from the axis, and the closed outlines of the area
    /// in (along the axis, angle), the cutter on centre.
    pub areas: Vec<(f64, Vec<[Point; 2]>)>,
}
/// What a cutter does.
pub(super) struct Run {
    pub cutter: Cutter,
    /// Everywhere it goes, or more.
    pub most: Reach,
    /// Nowhere but where it goes; none where that is `most` itself.
    pub least: Option<Reach>,
}

/// A cutter's profile, its flank carried on past the bar's skin.
struct Blade {
    solid: Solid,
    core: Solid,
}
/// The cutter at one end of a piece. Coordinates here are along the axis,
/// along the direction angles grow in at zero, and along the zero direction.
#[derive(Clone, Copy)]
struct Place {
    x: f64,
    turn: f64,
    r: f64,
    side: f64,
    sin: f64,
    cos: f64,
}
impl Place {
    fn new(s: &Station) -> Self {
        let (sin, cos) = metallic::sincos(s.turn);
        Self {
            x: s.x,
            turn: s.turn,
            r: s.r,
            side: s.side,
            sin,
            cos,
        }
    }
    /// A point as the cutter sees it: along the axis, round, and up the tool
    /// from its tip.
    fn sees(&self, p: Vec3) -> Vec3 {
        [
            p[0] - self.x,
            p[1] * self.cos - p[2] * self.sin - self.side,
            p[1] * self.sin + p[2] * self.cos - self.r,
        ]
    }
}
/// Part of a straight joint move, turning so little that a point at rest
/// runs a straight line past the cutter, within the stated bow.
struct Piece {
    blade: usize,
    at: [Place; 2],
}
struct Area {
    blade: usize,
    tip: f64,
    edges: Vec<[Point; 2]>,
    /// The least and the greatest angle of the outline.
    about: [f64; 2],
}
impl Area {
    fn holds(&self, x: f64, turn: f64) -> bool {
        let [low, high] = self.about;
        let mut turn = turn + TAU * ((low - turn) / TAU).ceil();
        while turn <= high {
            if enclosed(self.edges.iter().copied(), [x, turn]) {
                return true;
            }
            turn += TAU;
        }
        false
    }
    /// The least distance of its outline from a place, both as if unrolled
    /// at `r`.
    fn away(&self, x: f64, turn: f64, r: f64) -> f64 {
        let mut best = f64::INFINITY;
        for [a, b] in &self.edges {
            let (low, high) = (a[1].min(b[1]), a[1].max(b[1]));
            let first = ((low - turn) / TAU).floor();
            let last = ((high - turn) / TAU).ceil();
            let mut k = first;
            while k <= last {
                let at = turn + TAU * k;
                let p = [a[0] - x, r * (a[1] - at)];
                let d = [b[0] - a[0], r * (b[1] - a[1])];
                let square = d[0] * d[0] + d[1] * d[1];
                let s = if square > 0. {
                    (-(p[0] * d[0] + p[1] * d[1]) / square).clamp(0., 1.)
                } else {
                    0.
                };
                best = best.min(metallic::hypot(p[0] + s * d[0], p[1] + s * d[1]));
                k += 1.;
            }
        }
        best
    }
}

/// Where along a piece a cutter comes nearest to a point.
struct Nearest {
    /// The cutter's signed distance there, less than zero inside.
    distance: f64,
    share: f64,
    /// The point as the cutter sees it, and the direction of the distance in
    /// its profile.
    sees: Vec3,
    normal: [f64; 2],
}

/// One set of the cutters' places.
struct Places {
    pieces: Vec<Piece>,
    areas: Vec<Area>,
    /// The pieces within the margin of each cell of (along, round).
    cells: Vec<Vec<u32>>,
}
/// The bar and everything that is taken from it.
pub(super) struct Cuts {
    blades: Vec<Blade>,
    most: Places,
    least: Option<Places>,
    skin: f64,
    ends: [f64; 2],
    within: f64,
    /// How deep in a cutter's place here a point is in it for certain.
    sure: f64,
    /// Distances to the cutters are known up to this; beyond, that they are
    /// more.
    margin: f64,
    /// Nearer the axis than this no cutter is within the margin.
    core: f64,
    low: f64,
    /// The cells: the first column's start, their width, and their number
    /// along and round.
    start: f64,
    width: f64,
    columns: usize,
    turns: usize,
}
impl Cuts {
    pub(super) fn new(
        runs: &[Run],
        skin: f64,
        ends: [f64; 2],
        shares: &Shares,
    ) -> Result<Self, String> {
        let within = shares.within;
        let low = runs
            .iter()
            .flat_map(|run| std::iter::once(&run.most).chain(&run.least))
            .flat_map(|reach| {
                let moves = reach.moves.iter().flatten().map(|s| s.r);
                moves.chain(reach.areas.iter().map(|a| a.0))
            })
            .fold(f64::INFINITY, f64::min);
        if !low.is_finite() || low <= 4. * within {
            return Err(format!(
                "the work comes to {low:.4} mm from the rotary axis, nearer than a target with this error can tell from it; ask for a smaller error_mm"
            ));
        }
        if ends[1] - ends[0] <= 8. * within {
            return Err("the bar's two ends are nearer than its target can tell apart".into());
        }
        let mut blades = vec![];
        for run in runs {
            let mut cutter = run.cutter.clone();
            // What is above the bar cuts nothing: the flank may as well go on.
            cutter.cutting_length_mm = cutter.cutting_length_mm.max(skin - low + 1.);
            cutter.overall_length_mm = cutter.cutting_length_mm + 1.;
            cutter.neck = None;
            let prepared = cutter.prepare()?;
            let solid = *prepared
                .solid()
                .filter(|_| !run.cutter.shape.undercuts())
                .ok_or("a target needs a milling cutter that does not narrow toward the spindle")?;
            let core = solid.core(within, 0.).ok_or_else(|| {
                format!(
                    "cutter {} is too thin for a target this rough; ask for a smaller error_mm",
                    cutter.id
                )
            })?;
            blades.push(Blade { solid, core });
        }
        // Cells about as wide as the cutter, not more than a few million.
        let margin = (low / 2.).min(1.);
        let widest = blades.iter().map(|b| b.solid.rim()).fold(0., f64::max);
        let start = ends[0] - margin;
        let along = ends[1] - ends[0] + 2. * margin;
        let width = widest.max(0.25).max(along / 2000.).max(TAU * skin / 2000.);
        let mut cuts = Self {
            blades,
            most: Places {
                pieces: vec![],
                areas: vec![],
                cells: vec![],
            },
            least: None,
            skin,
            ends,
            within,
            sure: shares.bow + shares.chord,
            margin,
            core: low - margin,
            low,
            start,
            width,
            columns: (along / width).ceil().max(1.) as usize,
            turns: (TAU * low / width).floor().clamp(4., 2000.) as usize,
        };
        cuts.most = cuts.places(runs.iter().map(|run| &run.most), shares.bow)?;
        if runs.iter().any(|run| run.least.is_some()) {
            let least = runs
                .iter()
                .map(|run| run.least.as_ref().unwrap_or(&run.most));
            cuts.least = Some(cuts.places(least, shares.bow)?);
        }
        Ok(cuts)
    }
    /// The places of each blade in turn, cut into pieces, every piece in the
    /// cells of the points it may be within the margin of. A point at `r`, at
    /// least `core` from the axis, is within the margin only if it is so near
    /// the cutter's axis both along and round, on the cutter's own side of
    /// the bar.
    fn places<'a>(
        &self,
        reaches: impl Iterator<Item = &'a Reach>,
        bow: f64,
    ) -> Result<Places, String> {
        let mut out = Places {
            pieces: vec![],
            areas: vec![],
            cells: vec![vec![]; self.columns * self.turns],
        };
        for (blade, reach) in reaches.enumerate() {
            for [a, b] in &reach.moves {
                let turn = (b.turn - a.turn).abs();
                // As the cutter sees it a point at most the skin's radius out
                // turns, and the cutter's own shifts are straight.
                let count = (self.skin * turn * turn / (8. * bow)).sqrt().ceil().max(1.);
                if !count.is_finite() || out.pieces.len() as f64 + count > MOST_PIECES as f64 {
                    return Err("the work goes too far round for a target this fine; ask for a larger error_mm".into());
                }
                let mut from = Place::new(a);
                for k in 1..=count as usize {
                    let to = Place::new(&a.toward(b, k as f64 / count));
                    out.pieces.push(Piece {
                        blade,
                        at: [from, to],
                    });
                    from = to;
                }
            }
            out.areas.extend(reach.areas.iter().map(|(tip, edges)| {
                Area {
                    blade,
                    tip: *tip,
                    edges: edges.clone(),
                    about: edges
                        .iter()
                        .flatten()
                        .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
                            [a.min(p[1]), b.max(p[1])]
                        }),
                }
            }));
        }
        for (i, piece) in out.pieces.iter().enumerate() {
            let [a, b] = &piece.at;
            let wide = self.blades[piece.blade].solid.rim() + self.margin;
            let round = (wide + a.side.abs().max(b.side.abs())) / self.core;
            let round = if round < 1. {
                metallic::asin(round)
            } else {
                PI
            };
            let column = |x: f64| ((x - self.start) / self.width).floor();
            let first = column(a.x.min(b.x) - wide).max(0.);
            let last = column(a.x.max(b.x) + wide).min(self.columns as f64 - 1.);
            if last < first {
                continue;
            }
            let low = self.turn_cell(a.turn.min(b.turn) - round);
            let high = self
                .turn_cell(a.turn.max(b.turn) + round)
                .min(low + self.turns as i64 - 1);
            for c in first as usize..=last as usize {
                for t in low..=high {
                    let t = t.rem_euclid(self.turns as i64) as usize;
                    out.cells[c * self.turns + t].push(i as u32);
                }
            }
        }
        Ok(out)
    }
    fn turn_cell(&self, turn: f64) -> i64 {
        (turn / TAU * self.turns as f64).floor() as i64
    }
    /// The pieces that may be within the margin of a place.
    fn about<'a>(
        &self,
        places: &'a Places,
        x: f64,
        turn: f64,
    ) -> impl Iterator<Item = &'a Piece> + use<'a> {
        let column = ((x - self.start) / self.width).floor();
        let cell: &[u32] = if column >= 0. && column < self.columns as f64 {
            let turn = self.turn_cell(turn).rem_euclid(self.turns as i64) as usize;
            &places.cells[column as usize * self.turns + turn]
        } else {
            &[]
        };
        cell.iter().map(move |i| &places.pieces[*i as usize])
    }

    /// How far a point is from a cutter that runs a piece, unless that is
    /// shown to be `limit` or more. The distance to a convex cutter is
    /// convex along the point's straight line past it: it is nowhere below
    /// the tangents at two places, so where they cross bounds it.
    fn nearest(&self, piece: &Piece, solid: &Solid, p: Vec3, limit: f64) -> Option<Nearest> {
        let [a, b] = piece.at.each_ref().map(|c| c.sees(p));
        let d = sub(b, a);
        let at = |share: f64| -> (Nearest, f64) {
            let sees = mix(a, b, share);
            let across = metallic::hypot(sees[0], sees[1]);
            let (distance, normal) = solid.separation([across, sees[2]]);
            let mut rise = normal[1] * d[2];
            if across > 0. {
                rise += normal[0] * (sees[0] * d[0] + sees[1] * d[1]) / across;
            }
            (
                Nearest {
                    distance,
                    share,
                    sees,
                    normal,
                },
                rise,
            )
        };
        let (mut low, mut high) = (at(0.), at(1.));
        let mut best = None;
        if low.1 < 0. && high.1 > 0. {
            for _ in 0..40 {
                let width = high.0.share - low.0.share;
                let cross = (high.0.distance - low.0.distance - high.1 * width) / (low.1 - high.1);
                let under = low.0.distance + low.1 * cross;
                if under >= limit {
                    return None;
                }
                let least = low.0.distance.min(high.0.distance);
                if least - under <= 1e-7 || width < 1e-9 {
                    break;
                }
                let step = cross.clamp(width / 16., width * 15. / 16.);
                let next = at(low.0.share + step);
                if next.1 < 0. {
                    low = next;
                } else if next.1 > 0. {
                    high = next;
                } else {
                    best = Some(next.0);
                    break;
                }
            }
        }
        // Rising all the way the start is nearest, falling the end.
        let start = low.1 >= 0. || (high.1 > 0. && low.0.distance <= high.0.distance);
        let best = match best {
            Some(best) => best,
            None if start => low.0,
            None => high.0,
        };
        (best.distance < limit).then_some(best)
    }

    /// The signed distance from everything the cutters take (at most the
    /// margin is told), and the way it is measured where that is less. With
    /// `cores` from the cutters' cores instead.
    fn taken(&self, p: Vec3, cores: bool) -> (f64, Option<Vec3>) {
        let r = metallic::hypot(p[1], p[2]);
        if r < self.core {
            return (self.low - r, None);
        }
        let of = |blade: usize| {
            let blade = &self.blades[blade];
            if cores { &blade.core } else { &blade.solid }
        };
        let turn = metallic::atan2(p[1], p[2]);
        let mut best = (self.margin, None);
        for piece in self.about(&self.most, p[0], turn) {
            let Some(found) = self.nearest(piece, of(piece.blade), p, best.0) else {
                continue;
            };
            let [a, b] = &piece.at;
            let (sin, cos) = metallic::sincos(a.turn + found.share * (b.turn - a.turn));
            let across = metallic::hypot(found.sees[0], found.sees[1]);
            let [x, y] = if across > 0. {
                [found.sees[0] / across, found.sees[1] / across].map(|v| v * found.normal[0])
            } else {
                [0.; 2]
            };
            let up = found.normal[1];
            best = (
                found.distance,
                Some([x, y * cos + up * sin, up * cos - y * sin]),
            );
        }
        for area in &self.most.areas {
            // Of all centres of an area the one the point is over takes it
            // deepest.
            let (depth, normal) = of(area.blade).separation([0., r - area.tip]);
            if depth < best.0 && area.holds(p[0], turn) {
                let up = normal[1] / r;
                best = (depth, Some([0., up * p[1], up * p[2]]));
            }
        }
        best
    }
    /// How far the cutters' places leave a point the cutter stands over at a
    /// station; negative where they take it.
    pub(super) fn left_at(&self, x: f64, turn: f64, r: f64) -> f64 {
        let (sin, cos) = metallic::sincos(turn);
        self.taken([x, r * sin, r * cos], false).0
    }
    /// The distance from the bar, by its nearest face, and that face's
    /// normal: exact inside, and never more than the distance outside.
    fn bar(&self, p: Vec3) -> (f64, Vec3) {
        let r = metallic::hypot(p[1], p[2]);
        let out = if r > 0. {
            [0., p[1] / r, p[2] / r]
        } else {
            [0., 0., 1.]
        };
        let mut best = (r - self.skin, out);
        for (d, sign) in [(self.ends[0] - p[0], -1.), (p[0] - self.ends[1], 1.)] {
            if d > best.0 {
                best = (d, [sign, 0., 0.]);
            }
        }
        best
    }
    /// Less than zero in what is left, with the way out of it.
    fn field(&self, p: Vec3) -> (f64, Vec3) {
        let (bar, (taken, away)) = (self.bar(p), self.taken(p, false));
        if -taken > bar.0 {
            // Without a direction it is far from every cut.
            (-taken, away.map_or(bar.1, |n| n.map(|v| -v)))
        } else {
            bar
        }
    }
    /// The way from a place on the surface, or near it, to where what is
    /// taken is deepest: out of the bar, or to the nearest core.
    fn way(&self, p: Vec3) -> Vec3 {
        let bar = self.bar(p);
        if bar.0 >= -self.taken(p, false).0 {
            return bar.1;
        }
        let core = self.taken(p, true).1;
        core.map_or([0.; 3], |n| n.map(|v| -v))
    }
    /// A corner of the mesh moved into what is taken, by at most the
    /// tolerance. `ways`: the ways of the surfaces that meet there. Any place
    /// so near will do for the proof; this one goes as deep as it can.
    fn moved(&self, corner: Vec3, ways: &[Vec3]) -> Vec3 {
        let mut ways = ways.to_vec();
        let (mut best, mut deepest) = (corner, f64::NEG_INFINITY);
        for _ in 0..6 {
            let way = between(&ways);
            let at: Vec3 = std::array::from_fn(|i| corner[i] + self.within * (1. - 1e-9) * way[i]);
            let depth = self.field(at).0;
            if depth > deepest {
                (best, deepest) = (at, depth);
            }
            // A square corner lets it in by 0.71 of the way.
            if depth >= 0.6 * self.within {
                break;
            }
            // Something near the corner stands there: away from that too.
            ways.push(self.way(at));
        }
        best
    }

    /// Whether a facet of the mesh and the same facet moved are proven (the
    /// module's description).
    fn proves(&self, facet: &[Vec3; 3], moved: &[Vec3; 3]) -> bool {
        let n = cross(sub(facet[1], facet[0]), sub(facet[2], facet[0]));
        let size = length(n);
        // Only the way of a plane to try: a facet of no area takes any.
        let n = if size > 0. {
            n.map(|v| v / size)
        } else {
            [0., 0., 1.]
        };
        // The distance from the bar is convex: greatest at a corner.
        facet.iter().all(|p| self.bar(*p).0 <= self.within)
            && self.clear(facet, n, PROOF_DEPTH)
            && self.covered(moved, PROOF_DEPTH)
    }
    /// Whether no core touches any of a facet.
    fn clear(&self, facet: &[Vec3; 3], n: Vec3, depth: u32) -> bool {
        let (middle, size) = middle(facet);
        match self.clear_of_cores(facet, n, middle, size) {
            Some(true) => true,
            Some(false) if depth > 0 && size > self.within / 64. => {
                halves(facet).iter().all(|f| self.clear(f, n, depth - 1))
            }
            _ => false,
        }
    }
    /// Whether no core comes to the facet: None where one holds its middle,
    /// false where it is not shown. `size`: the facet is within it of its
    /// middle.
    fn clear_of_cores(&self, facet: &[Vec3; 3], n: Vec3, middle: Vec3, size: f64) -> Option<bool> {
        if size >= self.margin {
            return Some(false);
        }
        // Distance from the axis is convex too.
        let highest = facet
            .iter()
            .map(|p| metallic::hypot(p[1], p[2]))
            .fold(0., f64::max);
        if highest < self.core {
            return Some(true);
        }
        let (x, r) = (middle[0], metallic::hypot(middle[1], middle[2]));
        let turn = metallic::atan2(middle[1], middle[2]);
        for area in &self.most.areas {
            // Over the area a cutter takes what is above its tip; a place
            // beside it is taken deepest from the area's own outline, which
            // the pieces run.
            let bottom = area.tip + self.blades[area.blade].core.heights()[0];
            if highest <= bottom {
                continue;
            }
            if area.holds(x, turn) {
                return if r > bottom { None } else { Some(false) };
            }
            let spread = if size < r {
                r * metallic::asin(size / r)
            } else {
                f64::INFINITY
            };
            if area.away(x, turn, r) <= spread {
                return Some(false);
            }
        }
        let mut clear = true;
        for piece in self.about(&self.most, x, turn) {
            let core = &self.blades[piece.blade].core;
            let Some(found) = self.nearest(piece, core, middle, size) else {
                continue;
            };
            // A plane that keeps its direction as the cutter sees it: the
            // facet's corners pass the cutter on straight lines, so on its
            // far side at both ends they are there throughout.
            let parts = |e: Vec3| -> bool {
                let reach = core.support([metallic::hypot(e[0], e[1]), e[2]]);
                piece.at.iter().all(|at| {
                    facet
                        .iter()
                        .all(|p| dot(e, at.sees(*p)) >= reach - TOUCHES_MM)
                })
            };
            let across = metallic::hypot(found.sees[0], found.sees[1]);
            // The way to the nearest place of the core, or the facet's own
            // back.
            let toward = if across > 0. {
                let out = found.normal[0] / across;
                [out * found.sees[0], out * found.sees[1], found.normal[1]]
            } else {
                [0., 0., -1.]
            };
            let [a, b] = &piece.at;
            let (sin, cos) = metallic::sincos(a.turn + found.share * (b.turn - a.turn));
            let back = [-n[0], n[2] * sin - n[1] * cos, -n[1] * sin - n[2] * cos];
            if parts(toward) || parts(back) {
                continue;
            }
            if found.distance < -1e-6 {
                return None;
            }
            clear = false;
        }
        Some(clear)
    }
    /// Whether all of a facet is in what is certainly taken.
    fn covered(&self, facet: &[Vec3; 3], depth: u32) -> bool {
        let (middle, size) = middle(facet);
        self.outside(facet, size) || {
            let r = metallic::hypot(middle[1], middle[2]);
            let turn = metallic::atan2(middle[1], middle[2]);
            let places = self.least.as_ref().unwrap_or(&self.most);
            // The deepest place its middle has, of a run and of an area.
            let mut best: Option<(&Piece, f64)> = None;
            let mut deepest = -self.sure;
            for piece in self.about(places, middle[0], turn) {
                let solid = &self.blades[piece.blade].solid;
                if let Some(found) = self.nearest(piece, solid, middle, deepest) {
                    deepest = found.distance;
                    best = Some((piece, found.share));
                }
            }
            let inside = |solid: &Solid, sees: Vec3| {
                let across = metallic::hypot(sees[0], sees[1]);
                solid.separation([across, sees[2]]).0 < -self.sure
            };
            if let Some((piece, share)) = best {
                let solid = &self.blades[piece.blade].solid;
                let [a, b] = &piece.at;
                let sees = |p: &Vec3| mix(a.sees(*p), b.sees(*p), share);
                if facet.iter().all(|p| inside(solid, sees(p))) {
                    return true;
                }
            }
            let mut held = best.is_some();
            for area in &places.areas {
                let solid = &self.blades[area.blade].solid;
                if r - area.tip <= self.sure || !area.holds(middle[0], turn) {
                    continue;
                }
                let at = Place::new(&Station::on_centre(middle[0], turn, area.tip));
                if facet.iter().all(|p| inside(solid, at.sees(*p))) {
                    return true;
                }
                held = true;
            }
            // Its middle is neither in a cutter nor outside: no halving helps.
            (held || self.bar(middle).0 > 0.)
                && depth > 0
                && size > self.within / 64.
                && halves(facet).iter().all(|f| self.covered(f, depth - 1))
        }
    }
    /// Whether all of a facet is outside the bar, by one of its faces.
    fn outside(&self, facet: &[Vec3; 3], size: f64) -> bool {
        if facet.iter().all(|p| p[0] < self.ends[0]) || facet.iter().all(|p| p[0] > self.ends[1]) {
            return true;
        }
        // Seen along the axis the facet comes nearest to it on a side, unless
        // it is so large that it goes round it.
        size < self.skin
            && (0..3).all(|k| {
                let [a, b] = [facet[k], facet[(k + 1) % 3]].map(|p| [p[1], p[2]]);
                let d = [b[0] - a[0], b[1] - a[1]];
                let square = d[0] * d[0] + d[1] * d[1];
                let s = if square > 0. {
                    (-(a[0] * d[0] + a[1] * d[1]) / square).clamp(0., 1.)
                } else {
                    0.
                };
                metallic::hypot(a[0] + s * d[0], a[1] + s * d[1]) > self.skin
            })
    }
}

/// The middle of a facet, and how far its corners are from it at most.
fn middle(facet: &[Vec3; 3]) -> (Vec3, f64) {
    let [a, b, c] = facet;
    let middle: Vec3 = std::array::from_fn(|i| (a[i] + b[i] + c[i]) / 3.);
    let size = facet
        .iter()
        .map(|p| length(sub(*p, middle)))
        .fold(0., f64::max);
    (middle, size)
}
/// A facet halved across its longest side.
fn halves(facet: &[Vec3; 3]) -> [[Vec3; 3]; 2] {
    let long = |k: usize| length(sub(facet[(k + 1) % 3], facet[k]));
    let k = (1..3).fold(0, |a, b| if long(b) > long(a) { b } else { a });
    let (a, b, c) = (facet[k], facet[(k + 1) % 3], facet[(k + 2) % 3]);
    let half = mix(a, b, 0.5);
    [[a, half, c], [half, b, c]]
}
/// The unit direction that is as much along every one of some as can be: the
/// way to the point nearest the origin of all their mixtures, which steps
/// toward the least of them, ever smaller, come to (Frank and Wolfe's method;
/// the proof does not lean on how near). Nought where they cancel.
fn between(ways: &[Vec3]) -> Vec3 {
    let share = 1. / ways.len().max(1) as f64;
    let mut at = ways
        .iter()
        .fold([0.; 3], |a, w| std::array::from_fn(|i| a[i] + share * w[i]));
    for k in 2..42 {
        let least = ways
            .iter()
            .min_by(|a, b| dot(**a, at).total_cmp(&dot(**b, at)));
        if let Some(way) = least {
            at = mix(at, *way, 1. / f64::from(k));
        }
    }
    let size = length(at);
    if size > 1e-9 {
        at.map(|v| v / size)
    } else {
        [0.; 3]
    }
}
/// Whether closed outlines hold a point: an odd number of them pass above it.
fn enclosed(edges: impl Iterator<Item = [Point; 2]>, p: Point) -> bool {
    edges
        .filter(|[a, b]| {
            (a[0] > p[0]) != (b[0] > p[0]) && {
                let t = (p[0] - a[0]) / (b[0] - a[0]);
                a[1] + t * (b[1] - a[1]) > p[1]
            }
        })
        .count()
        % 2
        == 1
}

/// A cube of the division: its low corner in units of the finest cube, the
/// logarithm of its width in them, and the first of its eight parts.
#[derive(Clone, Copy)]
struct Cube {
    corner: [u32; 3],
    level: u32,
    parts: Option<u32>,
    /// All of it is on one side of the surface.
    plain: bool,
}
/// Where the surface crosses an edge of a cube, its normal there, and the way
/// into what is taken ([`Cuts::way`]).
#[derive(Clone, Copy)]
struct Crossing {
    at: Vec3,
    normal: Vec3,
    way: Vec3,
}
/// The corner of the mesh in the cube from `low`, `size` wide: the place
/// nearest to every plane through a crossing, square to its normal, and no
/// farther from the crossings' middle than that asks for. It may lie beside
/// the cube by half its width, for an edge of the solid often passes just
/// there.
fn corner(crossings: &[Crossing], low: Vec3, size: f64) -> Vec3 {
    let count = crossings.len() as f64;
    let middle: Vec3 =
        std::array::from_fn(|i| crossings.iter().map(|c| c.at[i]).sum::<f64>() / count);
    let mut square = [[0.; 3]; 3];
    let mut rest = [0.; 3];
    for c in crossings {
        let height = dot(c.normal, sub(c.at, middle));
        rest = std::array::from_fn(|i| rest[i] + c.normal[i] * height);
        square = std::array::from_fn(|i| {
            std::array::from_fn(|j| square[i][j] + c.normal[i] * c.normal[j])
        });
    }
    for (i, row) in square.iter_mut().enumerate() {
        // Holds the place where the planes leave it free.
        row[i] += 1e-3 * count;
    }
    let whole = dot(square[0], cross(square[1], square[2]));
    // The matrix is symmetric: Cramer's rule by rows.
    let shift: Vec3 = std::array::from_fn(|i| {
        let mut m = square;
        m[i] = rest;
        dot(m[0], cross(m[1], m[2])) / whole
    });
    let mut share = 1f64;
    for ((at, by), low) in middle.into_iter().zip(shift).zip(low) {
        if by > 0. {
            share = share.min((low + 1.5 * size - at) / by);
        } else if by < 0. {
            share = share.min((low - 0.5 * size - at) / by);
        }
    }
    std::array::from_fn(|i| middle[i] + share.max(0.) * shift[i])
}

struct Division<'a> {
    cuts: &'a Cuts,
    origin: Vec3,
    unit: f64,
    cubes: Vec<Cube>,
    /// Cubes start this wide at most: on the bar's bare skin, and at a cut.
    first: [f64; 2],
    inside: HashMap<[u32; 3], bool>,
    crossed: HashMap<([u32; 3], usize, u32), Crossing>,
    /// By cube, the last corner of the mesh in it and where it was moved.
    moved: HashMap<usize, [Vec3; 2]>,
}
type Facet = [u32; 3];
/// The mesh as it is: its corners by cube, the same moved, and its facets,
/// facing out of what is left.
struct Mesh {
    corners: Vec<Vec3>,
    moved: Vec<Vec3>,
    facets: Vec<Facet>,
}
impl<'a> Division<'a> {
    fn new(cuts: &'a Cuts, cancel: &impl CancelSignal) -> Result<Self, String> {
        let [a, b] = cuts.ends;
        // Off centre by odd shares, so that no face of the bar or of a cut
        // lies in the faces of the cubes.
        let size = 1.0173 * (b - a).max(2. * cuts.skin);
        let widest = cuts.blades.iter().map(|b| b.solid.rim()).fold(0., f64::max);
        let mut out = Self {
            cuts,
            origin: [
                (a + b) / 2. - 0.50031 * size,
                -0.50047 * size,
                -0.50061 * size,
            ],
            unit: size / f64::from(1u32 << LEVELS),
            cubes: vec![Cube {
                corner: [0; 3],
                level: LEVELS,
                parts: None,
                plain: false,
            }],
            // A facet of a cube this wide keeps within the tolerance of the
            // round skin (its sagitta), and half a cutter shows what the
            // cutter did.
            first: [
                0.6 * (5.6 * cuts.skin * cuts.within).sqrt(),
                (widest / 2.).max(8. * cuts.within),
            ],
            inside: HashMap::new(),
            crossed: HashMap::new(),
            moved: HashMap::new(),
        };
        out.first[1] = out.first[1].min(out.first[0]);
        out.divide(0, cancel)?;
        Ok(out)
    }
    fn at(&self, c: [u32; 3]) -> Vec3 {
        std::array::from_fn(|i| self.origin[i] + f64::from(c[i]) * self.unit)
    }
    fn size(&self, level: u32) -> f64 {
        self.unit * f64::from(1u32 << level)
    }
    /// Divides a cube until its parts are clear of the surface or no wider
    /// than the first width.
    fn divide(&mut self, cube: usize, cancel: &impl CancelSignal) -> Result<(), String> {
        let mut open = vec![cube];
        while let Some(i) = open.pop() {
            if open.len().is_multiple_of(256) && cancel.is_cancelled() {
                return Err("target cancelled".into());
            }
            let Cube { corner, level, .. } = self.cubes[i];
            let size = self.size(level);
            // The distances change by no more than the way to a corner.
            let half = size * 3f64.sqrt() / 2.;
            let middle = self.at(corner.map(|v| v + (1 << level) / 2));
            let (bar, taken) = (self.cuts.bar(middle).0, self.cuts.taken(middle, false).0);
            if bar.max(-taken).abs() > half {
                self.cubes[i].plain = true;
                continue;
            }
            if size > self.first[usize::from(taken <= half)] {
                let first = self.split(i)?;
                open.extend(first..first + 8);
            }
        }
        Ok(())
    }
    /// The first of the eight parts.
    fn split(&mut self, i: usize) -> Result<usize, String> {
        let Cube { corner, level, .. } = self.cubes[i];
        if level == 0 || self.size(level) < self.cuts.within / 16. {
            let p = self.at(corner);
            return Err(format!(
                "the target's mesh could not be proven near x {:.4}, {:.4}° round; ask for a larger error_mm, or check the work against the part's own model",
                p[0],
                metallic::atan2(p[1], p[2]).to_degrees()
            ));
        }
        if self.cubes.len() + 8 > MOST_CUBES {
            return Err(format!(
                "the target takes more than {MOST_CUBES} cells; ask for a larger error_mm"
            ));
        }
        let (first, half) = (self.cubes.len(), 1 << (level - 1));
        for k in 0..8 {
            self.cubes.push(Cube {
                corner: std::array::from_fn(|i| {
                    corner[i] + if (k >> i) & 1 == 1 { half } else { 0 }
                }),
                level: level - 1,
                parts: None,
                plain: false,
            });
        }
        self.cubes[i].parts = Some(first as u32);
        Ok(first)
    }
    /// The undivided cube that holds the finest one at `c`.
    fn holding(&self, c: [i64; 3]) -> Option<usize> {
        let whole = 1i64 << LEVELS;
        if c.iter().any(|v| !(0..whole).contains(v)) {
            return None;
        }
        let mut i = 0;
        while let Some(first) = self.cubes[i].parts {
            let level = self.cubes[i].level - 1;
            let part = (0..3)
                .map(|k| (((c[k] >> level) & 1) as usize) << k)
                .sum::<usize>();
            i = first as usize + part;
        }
        Some(i)
    }
    fn holds(&mut self, c: [u32; 3]) -> bool {
        if let Some(inside) = self.inside.get(&c) {
            return *inside;
        }
        let inside = self.cuts.field(self.at(c)).0 < 0.;
        self.inside.insert(c, inside);
        inside
    }
    /// Where the surface crosses the edge of `level` from `a` along `axis`.
    /// False position, halving the weight of an end that stays.
    fn crossing(&mut self, a: [u32; 3], axis: usize, level: u32) -> Crossing {
        if let Some(found) = self.crossed.get(&(a, axis, level)) {
            return *found;
        }
        let mut b = a;
        b[axis] += 1 << level;
        let (p, q) = (self.at(a), self.at(b));
        let value = |s: f64| self.cuts.field(mix(p, q, s)).0;
        let (mut low, mut high) = ((0., value(0.)), (1., value(1.)));
        let (inside, mut kept, mut s) = (low.1 < 0., 0i8, 0.5);
        for _ in 0..40 {
            s = (low.0 * high.1 - high.0 * low.1) / (high.1 - low.1);
            if !(s > low.0 && s < high.0) {
                s = (low.0 + high.0) / 2.;
            }
            let v = value(s);
            // Far under any tolerance.
            if v.abs() < 1e-8 || high.0 - low.0 < 1e-12 {
                break;
            }
            if (v < 0.) == inside {
                low = (s, v);
                if kept == 1 {
                    high.1 /= 2.;
                }
                kept = 1;
            } else {
                high = (s, v);
                if kept == -1 {
                    low.1 /= 2.;
                }
                kept = -1;
            }
        }
        let at = mix(p, q, s);
        // The rim of a cutter leaves a surface as it goes that is square to
        // neither its end nor its side: from a little outside the cutter the
        // nearest place of it tells which way that one faces.
        let mut beside = at;
        beside[axis] += self.cuts.within / if inside { -20. } else { 20. };
        let found = Crossing {
            at,
            normal: self.cuts.field(beside).1,
            way: self.cuts.way(at),
        };
        self.crossed.insert((a, axis, level), found);
        found
    }
    fn mesh(&mut self, cancel: &impl CancelSignal) -> Result<Mesh, String> {
        let mut crossings: Vec<Vec<Crossing>> = vec![vec![]; self.cubes.len()];
        let mut rings: Vec<([usize; 4], bool)> = vec![];
        for i in 0..self.cubes.len() {
            if i.is_multiple_of(4096) && cancel.is_cancelled() {
                return Err("target cancelled".into());
            }
            let Cube {
                corner,
                level,
                parts,
                plain,
            } = self.cubes[i];
            if parts.is_some() || plain {
                continue;
            }
            let wide = 1u32 << level;
            let mut inside = [false; 8];
            for (k, inside) in inside.iter_mut().enumerate() {
                *inside = self.holds(std::array::from_fn(|i| {
                    corner[i] + if (k >> i) & 1 == 1 { wide } else { 0 }
                }));
            }
            if inside.iter().all(|v| *v == inside[0]) {
                continue;
            }
            for (axis, k) in (0..3).flat_map(|axis| (0..8).map(move |k| (axis, k))) {
                // The edge from corner `k` up `axis`.
                if (k >> axis) & 1 == 1 || inside[k] == inside[k | (1 << axis)] {
                    continue;
                }
                let from: [u32; 3] =
                    std::array::from_fn(|i| corner[i] + if (k >> i) & 1 == 1 { wide } else { 0 });
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                // The four cubes round its middle, one way round it.
                let mut round = [0; 4];
                for (cube, [du, dv]) in round.iter_mut().zip([[-1, -1], [0, -1], [0, 0], [-1, 0]]) {
                    let mut at = from.map(i64::from);
                    at[axis] += i64::from(wide / 2);
                    at[u] += du;
                    at[v] += dv;
                    *cube = self
                        .holding(at)
                        .ok_or("internal error: the target's surface left its first cube")?;
                }
                // A finer cube has the edge in parts of its own; of equals
                // the first makes the ring.
                if round.iter().any(|c| self.cubes[*c].level < level)
                    || round
                        .iter()
                        .filter(|c| self.cubes[**c].level == level)
                        .min()
                        != Some(&i)
                {
                    continue;
                }
                let crossing = self.crossing(from, axis, level);
                for (n, cube) in round.iter().enumerate() {
                    if !round[..n].contains(cube) {
                        crossings[*cube].push(crossing);
                    }
                }
                rings.push((round, inside[k]));
            }
        }
        let mut corners = vec![[0.; 3]; self.cubes.len()];
        let mut moved = corners.clone();
        for (i, own) in crossings.iter().enumerate().filter(|(_, c)| !c.is_empty()) {
            let cube = self.cubes[i];
            let at = corner(own, self.at(cube.corner), self.size(cube.level));
            corners[i] = at;
            moved[i] = match self.moved.get(&i) {
                Some([same, to]) if *same == at => *to,
                _ => {
                    let ways: Vec<Vec3> = own.iter().map(|c| c.way).collect();
                    let to = self.cuts.moved(at, &ways);
                    self.moved.insert(i, [at, to]);
                    to
                }
            };
        }
        let mut facets: Vec<Facet> = vec![];
        for (round, inside) in rings {
            let mut ring: Vec<u32> = round.iter().map(|c| *c as u32).collect();
            ring.dedup();
            if ring.len() > 1 && ring.first() == ring.last() {
                ring.pop();
            }
            if !inside {
                ring.reverse();
            }
            match ring[..] {
                [a, b, c] => facets.push([a, b, c]),
                [a, b, c, d] => {
                    // Folded along the diagonal that is nearer the surface.
                    let off = |p: u32, q: u32| {
                        let middle = mix(corners[p as usize], corners[q as usize], 0.5);
                        self.cuts.field(middle).0.abs()
                    };
                    if off(a, c) <= off(b, d) {
                        facets.extend([[a, b, c], [a, c, d]]);
                    } else {
                        facets.extend([[b, c, d], [b, d, a]]);
                    }
                }
                _ => {}
            }
        }
        Ok(Mesh {
            corners,
            moved,
            facets,
        })
    }
}

/// What is left of the bar, as a closed mesh in the setup's coordinates,
/// proven within the tolerance the cuts were made with.
pub(super) fn left(
    cuts: &Cuts,
    axis: &RoundAxis,
    cancel: &impl CancelSignal,
) -> Result<Vec<[Vec3; 3]>, String> {
    let mut division = Division::new(cuts, cancel)?;
    let mut proven: HashSet<[[u64; 3]; 6]> = HashSet::new();
    loop {
        let Mesh {
            corners,
            moved,
            facets,
        } = division.mesh(cancel)?;
        let mut open = BTreeSet::new();
        for (n, facet) in facets.iter().enumerate() {
            if n.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("target cancelled".into());
            }
            let at = facet.map(|i| corners[i as usize]);
            let to = facet.map(|i| moved[i as usize]);
            let key = std::array::from_fn(|k| {
                let p = if k < 3 { at[k] } else { to[k - 3] };
                p.map(f64::to_bits)
            });
            if proven.contains(&key) {
                continue;
            }
            if cuts.proves(&at, &to) {
                proven.insert(key);
                continue;
            }
            // Its widest cubes first: a facet is as good as they are.
            let level = |i: &u32| division.cubes[*i as usize].level;
            let widest = facet.iter().map(level).max();
            open.extend(facet.iter().filter(|i| Some(level(i)) == widest).copied());
        }
        if open.is_empty() {
            let middle = [(cuts.ends[0] + cuts.ends[1]) / 2., 0., 0.];
            let mesh = facets.iter().map(|f| f.map(|i| corners[i as usize]));
            if !closed(&facets) || (times_round(mesh, middle) - 1.).abs() > 0.01 {
                return Err("internal error: the target's mesh does not go round the bar".into());
            }
            let place = {
                let point = axis.tip(&Station::on_centre(0., 0., 0.));
                let (along, round, out) = (axis.direction(), axis.round(0.), axis.outward(0.));
                move |p: Vec3| -> Vec3 {
                    std::array::from_fn(|i| {
                        point[i] + p[0] * along[i] + p[1] * round[i] + p[2] * out[i]
                    })
                }
            };
            let corners: Vec<Vec3> = corners.into_iter().map(place).collect();
            return Ok(facets
                .into_iter()
                .map(|f| f.map(|i| corners[i as usize]))
                .collect());
        }
        for i in open {
            let first = division.split(i as usize)?;
            for part in first..first + 8 {
                division.divide(part, cancel)?;
            }
        }
    }
}

/// Whether every side of a facet is run back by another's.
fn closed(facets: &[Facet]) -> bool {
    let mut sides: HashMap<[u32; 2], i32> = HashMap::new();
    for [a, b, c] in facets {
        for (from, to) in [(a, b), (b, c), (c, a)] {
            let way = if from < to { 1 } else { -1 };
            *sides.entry([*from.min(to), *from.max(to)]).or_default() += way;
        }
    }
    sides.values().all(|n| *n == 0)
}
/// How many times a closed mesh goes round a point that is not on it: the
/// solid angles its facets fill there (Van Oosterom and Strackee, IEEE
/// Transactions on Biomedical Engineering 30, 1983), a whole number of
/// spheres.
fn times_round(mesh: impl Iterator<Item = [Vec3; 3]>, p: Vec3) -> f64 {
    mesh.map(|facet| {
        let [a, b, c] = facet.map(|q| sub(q, p));
        let (la, lb, lc) = (length(a), length(b), length(c));
        let below = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
        metallic::atan2(dot(a, cross(b, c)), below)
    })
    .sum::<f64>()
        / TAU
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tool::CutterShape;

    fn cutter(shape: CutterShape, diameter: f64) -> Cutter {
        Cutter {
            id: "c".into(),
            name: String::new(),
            shape,
            diameter_mm: diameter,
            cutting_length_mm: 4.,
            overall_length_mm: 60.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        }
    }
    fn axis() -> RoundAxis {
        crate::rotary::RotaryAxis {
            point_mm: [0.; 3],
            direction: [1., 0., 0.],
            zero: [0., 0., 1.],
        }
        .prepare()
        .unwrap()
    }
    fn volume(mesh: &[[Vec3; 3]]) -> f64 {
        let mut edges: HashMap<[[u64; 3]; 2], i64> = HashMap::new();
        for t in mesh {
            for k in 0..3 {
                let [a, b] = [t[k], t[(k + 1) % 3]].map(|p| p.map(f64::to_bits));
                *edges.entry([a, b]).or_default() += 1;
                *edges.entry([b, a]).or_default() -= 1;
            }
        }
        assert!(edges.values().all(|n| *n == 0), "the mesh is open");
        mesh.iter()
            .map(|[a, b, c]| dot(*a, cross(*b, *c)) / 6.)
            .sum()
    }

    fn along(shape: CutterShape, diameter: f64, lines: &[(f64, f64, [f64; 2])]) -> Run {
        Run {
            cutter: cutter(shape, diameter),
            most: Reach {
                moves: lines
                    .iter()
                    .map(|&(turn, r, x)| x.map(|x| Station::on_centre(x, turn, r)))
                    .collect(),
                areas: vec![],
            },
            least: None,
        }
    }
    /// 6 wide, 3 deep in a 40 mm bar, off both ends of 10 mm.
    fn keyway() -> Cuts {
        let run = along(CutterShape::Flat, 6., &[(0., 17., [-8., 18.])]);
        Cuts::new(&[run], 20., [0., 10.], &Shares::of(0.03)).unwrap()
    }
    /// The facet moved as its own corners would be.
    fn proven(cuts: &Cuts, facet: [Vec3; 3]) -> bool {
        let moved = facet.map(|p| cuts.moved(p, &[cuts.way(p)]));
        cuts.proves(&facet, &moved)
    }

    #[test]
    fn a_keyway_is_left_as_it_is_worked_by_hand() {
        // The segment of the circle between y = +-3 above z = 17 is 17.5485
        // mm2 (tests/wrap.rs works it out).
        let mesh = left(&keyway(), &axis(), &crate::stock::NEVER).unwrap();
        let v = volume(&mesh);
        assert!((v - PI * 4000. + 175.485).abs() < 8., "{v}");
        // Its corner lines are sharp: every corner of the mesh in the key is
        // on the floor or on a wall, within the error.
        for p in mesh.iter().flatten() {
            if p[1].abs() < 2.9 && p[2] > 0. && p[0] > 0.1 && p[0] < 9.9 {
                assert!((p[2] - 17.).abs() < 0.03, "{p:?}");
            }
        }
        // Once round the middle, not at all round a place in the key.
        let round = |p| times_round(mesh.iter().copied(), p);
        assert!((round([5., 0., 0.]) - 1.).abs() < 1e-9);
        assert!((round([5., 1., 16.9]) - 1.).abs() < 1e-9);
        assert!(round([5., 1., 17.1]).abs() < 1e-9);
    }

    #[test]
    fn a_facet_that_is_off_is_not_proven() {
        let cuts = keyway();
        // On the key's floor, facing out; a hundredth off either way is
        // within the tolerance, a tenth is not.
        let floor = |z: f64| [[2., -1., z], [4., -1., z], [3., 1., z]];
        for z in [17., 16.99, 17.01] {
            assert!(proven(&cuts, floor(z)), "{z}");
        }
        for z in [16.9, 17.1] {
            assert!(!proven(&cuts, floor(z)), "{z}");
        }
        // One that bridges the key from rim to rim; the skin beside it.
        let rim = 391f64.sqrt();
        assert!(!proven(
            &cuts,
            [[2., -3., rim], [4., -3., rim], [3., 3., rim]]
        ));
        let skin = |x: f64, turn: f64| [x, 20. * turn.sin(), 20. * turn.cos()];
        assert!(proven(
            &cuts,
            [skin(2., 0.3), skin(3., 0.3), skin(2.5, 0.35)]
        ));
        assert!(!proven(
            &cuts,
            [skin(2., 0.1), skin(3., 0.1), skin(2.5, 0.3)]
        ));
    }

    #[test]
    fn a_facet_right_at_its_corners_and_its_middle_may_be_wrong_between() {
        // Two grooves along the bar with a sharp 90 degree point, their
        // bottoms 19 from the axis at 0.01 rad either way of the top: s = 19
        // sin 0.01 = 0.1899968 to the sides, 19 cos 0.01 = 18.9990500 up.
        // Seen along the bar the left one's sides rise at 45 degrees and 0.01
        // rad: d above its bottom they are at y = -s - d tan(pi/4 + 0.01) and
        // -s + d tan(pi/4 - 0.01) = -s + 0.9801987 d, and the right one's
        // inner side at the mirror image of that. A level line meets the
        // three at y1, y2 and -y2, and y2 is a third of the way from y1 to
        // -y2 where y1 = 2 y2: d = s / (1.0202013 + 2 x 0.9801987) =
        // 0.0637444, z = 19.0627945, y2 = -0.1275146.
        //
        // A facet with two corners at y1 and one at -y2 has its middle at y2:
        // right at all four, whatever looks there finds no error. Between
        // them stands the ridge where the inner sides meet, s / 0.9801987 =
        // 0.1938350 above the bottoms: 0.1300906 over the facet. That is what
        // it is off by.
        let point = CutterShape::Chamfer {
            included_angle_rad: PI / 2.,
            tip_diameter_mm: 0.,
        };
        let grooves = [(-0.01, 19., [2., 8.]), (0.01, 19., [2., 8.])];
        let run = along(point, 6., &grooves);
        let cuts = Cuts::new(&[run], 20., [0., 10.], &Shares::of(0.03)).unwrap();
        let (z, y) = (19.0627945, 0.1275146);
        let facet = [[4., -2. * y, z], [6., -2. * y, z], [5., y, z]];
        let (at, _) = middle(&facet);
        assert!((at[1] + y).abs() < 1e-9);
        for p in facet.iter().chain([&at]) {
            assert!(cuts.field(*p).0.abs() < 1e-6, "{p:?}");
        }
        assert!((cuts.field([5., 0., z + 0.1300906]).0).abs() < 1e-6);
        assert!(cuts.field([5., 0., z]).0 < -0.08);
        assert!(!proven(&cuts, facet));
        // Nor halved, while a half still passes under the ridge; one on a
        // side of a groove is.
        assert!(!halves(&facet).iter().all(|f| proven(&cuts, *f)));
        let side = |x: f64, d: f64| [x, d * 0.9801987 - 0.1899968, 18.99905 + d];
        assert!(proven(
            &cuts,
            [side(4., 0.05), side(6., 0.05), side(5., 0.15)]
        ));
        // And the mesh has the ridge: 0.05 under its top a place is 0.035
        // from either groove, more than the error.
        let mesh = left(&cuts, &axis(), &crate::stock::NEVER).unwrap();
        volume(&mesh);
        for k in 0..=40 {
            let p = [4. + 0.05 * f64::from(k), 0., 19.192_885 - 0.05];
            assert!(
                (times_round(mesh.iter().copied(), p) - 1.).abs() < 1e-6,
                "{p:?}"
            );
        }
    }

    #[test]
    fn a_ridge_two_cuts_leave_cannot_be_left_out() {
        // A wall 0.05 thick between two grooves round the bar: a target made
        // to 0.03 without it would pass for the solid at its floor and its
        // skin. The floor carried on under it is refused, for moved up it
        // runs into the wall.
        let round = |x: f64| [0., 1.].map(|turn| Station::on_centre(x, turn, 18.));
        let run = Run {
            cutter: cutter(CutterShape::Flat, 2.),
            most: Reach {
                moves: vec![round(3.), round(5.05)],
                areas: vec![],
            },
            least: None,
        };
        let cuts = Cuts::new(&[run], 20., [0., 9.], &Shares::of(0.03)).unwrap();
        let floor = |x: f64, turn: f64| [x, 18. * turn.sin(), 18. * turn.cos()];
        let across = [floor(3.5, 0.5), floor(4.5, 0.5), floor(4.025, 0.52)];
        assert!(!proven(&cuts, across));
        assert!(proven(
            &cuts,
            [floor(3.2, 0.5), floor(3.8, 0.5), floor(3.5, 0.52)]
        ));
    }

    #[test]
    fn a_solid_is_held_between_what_is_surely_and_what_is_perhaps_taken() {
        // A key somewhere between 6 and 6.02 wide: whichever it is, the mesh
        // is its solid to within the error.
        let mut run = along(
            CutterShape::Flat,
            6.,
            &[(-5e-4, 17., [-8., 18.]), (5e-4, 17., [-8., 18.])],
        );
        run.least = Some(along(CutterShape::Flat, 6., &[(0., 17., [-8., 18.])]).most);
        let cuts = Cuts::new(&[run], 20., [0., 10.], &Shares::of(0.04)).unwrap();
        let wall = |y: f64| [[4., y, 18.], [6., y, 18.], [5., y, 19.]];
        // Its walls are at 3 at least and 3 + 20 sin 0.0005 = 3.01 at most.
        assert!(proven(&cuts, wall(3.005)));
        assert!(!proven(&cuts, wall(2.95)) && !proven(&cuts, wall(3.08)));
        left(&cuts, &axis(), &crate::stock::NEVER).unwrap();
    }

    #[test]
    fn the_nearest_place_of_a_cutter_is_found_or_shown_far() {
        // Brute force over a turning move of a ball beside the radius.
        let run = Run {
            cutter: cutter(CutterShape::Ball, 3.),
            most: Reach {
                moves: vec![[
                    Station {
                        x: 2.,
                        turn: 0.1,
                        r: 18.,
                        side: 0.5,
                    },
                    Station {
                        x: 6.,
                        turn: 0.4,
                        r: 19.,
                        side: -0.5,
                    },
                ]],
                areas: vec![],
            },
            least: None,
        };
        let [a, b] = run.most.moves[0];
        let cuts = Cuts::new(&[run], 20., [0., 10.], &Shares::of(0.03)).unwrap();
        for k in 0..60 {
            let (i, j) = (f64::from(k % 6), f64::from(k / 6));
            let turn = 0.05 + 0.04 * j;
            let p = [1.5 + i, 19.2 * turn.sin(), 19.2 * turn.cos()];
            let truth = (0..=4000)
                .map(|n| {
                    let s = a.toward(&b, f64::from(n) / 4000.);
                    // The tool stands beside the radius it is parallel to.
                    let (sin, cos) = s.turn.sin_cos();
                    let y = p[1] * cos - p[2] * sin - s.side;
                    let h = p[1] * sin + p[2] * cos - s.r;
                    let across = (p[0] - s.x).hypot(y);
                    // A ball of 1.5 and the cylinder over its middle.
                    if h <= 1.5 {
                        across.hypot(h - 1.5) - 1.5
                    } else {
                        across - 1.5
                    }
                })
                .fold(f64::INFINITY, f64::min);
            let (found, _) = cuts.taken(p, false);
            if truth < cuts.margin {
                assert!((found - truth).abs() < 2e-3, "{p:?}: {found} {truth}");
            } else {
                assert!(found >= cuts.margin, "{p:?}: {found} {truth}");
            }
        }
    }
}
