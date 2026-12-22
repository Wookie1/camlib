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
//! How good it is does not follow from how it was made, so it is proven. For
//! a tolerance `t`, each facet is shown
//!
//! 1. to stay out of the *core* of every cutter at every place: the cutter
//!    with every point of it within `t` of what is left (`Solid::core`);
//! 2. to lie, all of it, within `g` of one place of a cutter or of the space
//!    round the bar.
//!
//! Then the solid is within `t` of the truth. From a place in the core of a
//! cutter the way out along the cutter's axis stays in the core (it does not
//! narrow toward the spindle) and ends outside the bar, so it would have to
//! pass a facet, which (1) rules out: the solid holds no point of a core, and
//! no point a cutter took is deeper in it than `t`. And a place farther than
//! `g` from every cutter and from the outside is in the solid, for between
//! it and the bar's own middle there is no facet by (2). `g` is `t` times the
//! sine of half the sharpest angle two flanks of the cutter can leave between
//! them, at most of half a right angle, so what is missing at a ridge or a
//! rim is within `t` too. (Of a fin that two walls all but cut off, thinner
//! than twice `g`, that much of its height may be missing.)
//!
//! Both are proven without samples: (1) by a plane between the facet and the
//! core, one plane for the whole of a straight move, or by distance; (2)
//! because the distance to a convex cutter is greatest at a corner of the
//! facet. Where neither says enough the facet is halved for the proof; where
//! the facet is wrong its cubes are divided and the mesh made again.
use super::target::enclosed;
use crate::{
    Point,
    motion::Vec3,
    rotary::{RoundAxis, Station},
    stock::CancelSignal,
    tool::{Cutter, CutterShape, profile::Solid},
};
use std::{
    collections::{BTreeSet, HashMap, HashSet},
    f64::consts::{FRAC_1_SQRT_2, PI, TAU},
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

/// What a cutter does: it runs its centre along straight joint moves, and
/// over the whole of areas at one distance from the axis.
pub(super) struct Run {
    pub cutter: Cutter,
    pub moves: Vec<[Station; 2]>,
    /// The tip's distance from the axis, and the closed outlines of the area
    /// in (along the axis, angle), the cutter on centre.
    pub areas: Vec<(f64, Vec<[Point; 2]>)>,
}

/// A cutter's profile, its flank carried on past the bar's skin.
struct Blade {
    solid: Solid,
    core: Solid,
    /// `g` of the module's description.
    near: f64,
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

/// The bar and everything that is taken from it.
pub(super) struct Cuts {
    blades: Vec<Blade>,
    pieces: Vec<Piece>,
    areas: Vec<Area>,
    skin: f64,
    ends: [f64; 2],
    /// The least and the greatest `g`.
    near: [f64; 2],
    /// Distances to the cutters are known up to this; beyond, that they are
    /// more.
    margin: f64,
    /// Nearer the axis than this no cutter is within the margin.
    core: f64,
    low: f64,
    /// The pieces within the margin of each cell of (along, round).
    start: f64,
    width: f64,
    columns: usize,
    turns: usize,
    cells: Vec<Vec<u32>>,
}
impl Cuts {
    /// `within`: the tolerance `t` of the proof. `bow`: how far a point may
    /// leave its straight line past a cutter over a piece.
    pub(super) fn new(
        runs: &[Run],
        skin: f64,
        ends: [f64; 2],
        within: f64,
        bow: f64,
    ) -> Result<Self, String> {
        let tips = |run: &Run| -> f64 {
            run.moves
                .iter()
                .flatten()
                .map(|s| s.r)
                .chain(run.areas.iter().map(|a| a.0))
                .fold(f64::INFINITY, f64::min)
        };
        let low = runs.iter().map(tips).fold(f64::INFINITY, f64::min);
        if !low.is_finite() || low <= 0. {
            return Err("the work has no place of a cutter outside the rotary axis".into());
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
            let half = match cutter.shape {
                CutterShape::Chamfer {
                    included_angle_rad: angle,
                    ..
                }
                | CutterShape::Drill {
                    point_angle_rad: angle,
                } => metallic::sin(angle / 2.),
                _ => 1.,
            };
            blades.push(Blade {
                solid,
                core,
                near: within * half.min(FRAC_1_SQRT_2),
            });
        }
        let mut pieces = vec![];
        for (blade, run) in runs.iter().enumerate() {
            for [a, b] in &run.moves {
                let turn = (b.turn - a.turn).abs();
                let shift = (b.r - a.r).abs() + (b.side - a.side).abs();
                let reach = skin + a.side.abs().max(b.side.abs());
                // The rule of a piece in `rotary::Writer`.
                let count = ((reach * turn * turn + 2. * shift * turn) / (8. * bow))
                    .sqrt()
                    .ceil()
                    .max(1.);
                if !count.is_finite() || pieces.len() as f64 + count > MOST_PIECES as f64 {
                    return Err("the work goes too far round for a target this fine; ask for a larger error_mm".into());
                }
                let mut from = Place::new(a);
                for k in 1..=count as usize {
                    let to = Place::new(&a.toward(b, k as f64 / count));
                    pieces.push(Piece {
                        blade,
                        at: [from, to],
                    });
                    from = to;
                }
            }
        }
        let areas = runs
            .iter()
            .enumerate()
            .flat_map(|(blade, run)| run.areas.iter().map(move |a| (blade, a)))
            .map(|(blade, (tip, edges))| Area {
                blade,
                tip: *tip,
                edges: edges.clone(),
                about: edges
                    .iter()
                    .flatten()
                    .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
                        [a.min(p[1]), b.max(p[1])]
                    }),
            })
            .collect();
        let margin = (low / 2.).min(1.);
        let widest = blades.iter().map(|b| b.solid.rim()).fold(0., f64::max);
        let near = blades.iter().fold([f64::INFINITY, 0f64], |[a, b], blade| {
            [a.min(blade.near), b.max(blade.near)]
        });
        // Cells about as wide as the cutter, not more than a few million.
        let start = ends[0] - margin;
        let span = ends[1] - ends[0] + 2. * margin;
        let width = widest.max(0.25).max(span / 2000.).max(TAU * skin / 2000.);
        let columns = (span / width).ceil().max(1.) as usize;
        let turns = (TAU * low / width).floor().clamp(4., 2000.) as usize;
        let mut cuts = Self {
            blades,
            pieces,
            areas,
            skin,
            ends,
            near,
            margin,
            core: low - margin,
            low,
            start,
            width,
            columns,
            turns,
            cells: vec![vec![]; columns * turns],
        };
        cuts.sort();
        Ok(cuts)
    }
    /// Enters every piece in the cells of the points it may be within the
    /// margin of. A point at `r`, at least `core` from the axis, is within
    /// the margin only if it is so near the cutter's axis both along and
    /// round, on the cutter's own side of the bar.
    fn sort(&mut self) {
        for (i, piece) in self.pieces.iter().enumerate() {
            let [a, b] = &piece.at;
            let reach = self.blades[piece.blade].solid.rim() + self.margin;
            let round = (reach + a.side.abs().max(b.side.abs())) / self.core;
            let round = if round < 1. {
                metallic::asin(round)
            } else {
                PI
            };
            let column = |x: f64| ((x - self.start) / self.width).floor();
            let first = column(a.x.min(b.x) - reach).max(0.);
            let last = column(a.x.max(b.x) + reach).min(self.columns as f64 - 1.);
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
                    self.cells[c * self.turns + t].push(i as u32);
                }
            }
        }
    }
    fn turn_cell(&self, turn: f64) -> i64 {
        (turn / TAU * self.turns as f64).floor() as i64
    }
    fn within_margin(&self, x: f64, turn: f64) -> &[u32] {
        let column = ((x - self.start) / self.width).floor();
        if !(column >= 0. && column < self.columns as f64) {
            return &[];
        }
        let turn = self.turn_cell(turn).rem_euclid(self.turns as i64) as usize;
        &self.cells[column as usize * self.turns + turn]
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
    /// margin is told), and the way it is measured where that is less.
    fn taken(&self, p: Vec3) -> (f64, Option<Vec3>) {
        let r = metallic::hypot(p[1], p[2]);
        if r < self.core {
            return (self.low - r, None);
        }
        let turn = metallic::atan2(p[1], p[2]);
        let mut best = (self.margin, None);
        for i in self.within_margin(p[0], turn) {
            let piece = &self.pieces[*i as usize];
            let solid = &self.blades[piece.blade].solid;
            let Some(found) = self.nearest(piece, solid, p, best.0) else {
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
        for area in &self.areas {
            // Of all centres of an area the one the point is over takes it
            // deepest.
            let (depth, normal) = self.blades[area.blade].solid.separation([0., r - area.tip]);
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
        self.taken([x, r * sin, r * cos]).0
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
        let (bar, (taken, away)) = (self.bar(p), self.taken(p));
        if -taken > bar.0 {
            // Without a direction it is far from every cut.
            (-taken, away.map_or(bar.1, |n| n.map(|v| -v)))
        } else {
            bar
        }
    }

    /// Whether a facet of the mesh is proven (the module's description).
    fn proves(&self, facet: &[Vec3; 3]) -> bool {
        let n = cross(sub(facet[1], facet[0]), sub(facet[2], facet[0]));
        let size = length(n);
        if size == 0. {
            return true;
        }
        // Out of the bar by no more than what may be missing of it: the
        // distance is convex.
        facet.iter().all(|p| self.bar(*p).0 <= self.near[0])
            && self.proves_part(facet, n.map(|v| v / size), PROOF_DEPTH)
    }
    fn proves_part(&self, facet: &[Vec3; 3], n: Vec3, depth: u32) -> bool {
        let middle: Vec3 = std::array::from_fn(|i| (facet[0][i] + facet[1][i] + facet[2][i]) / 3.);
        let size = facet
            .iter()
            .map(|p| length(sub(*p, middle)))
            .fold(0., f64::max);
        let Some(clear) = self.clear_of_cores(facet, n, middle, size) else {
            return false;
        };
        if clear && self.beside_a_cut(facet, middle) {
            return true;
        }
        // No proof, or its middle is simply off the surface.
        if depth == 0
            || size < self.near[0] / 8.
            || self.taken(middle).0.min(-self.bar(middle).0) > self.near[1]
        {
            return false;
        }
        let long = |k: usize| length(sub(facet[(k + 1) % 3], facet[k]));
        let k = (1..3).fold(0, |a, b| if long(b) > long(a) { b } else { a });
        let (a, b, c) = (facet[k], facet[(k + 1) % 3], facet[(k + 2) % 3]);
        let half = mix(a, b, 0.5);
        self.proves_part(&[a, half, c], n, depth - 1)
            && self.proves_part(&[half, b, c], n, depth - 1)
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
        for area in &self.areas {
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
        for i in self.within_margin(x, turn) {
            let piece = &self.pieces[*i as usize];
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
    /// Whether the whole facet is within `g` of the space round the bar, or
    /// of one place of one cutter.
    fn beside_a_cut(&self, facet: &[Vec3; 3], middle: Vec3) -> bool {
        let near = self.near[0];
        if facet.iter().all(|p| p[0] - self.ends[0] <= near)
            || facet.iter().all(|p| self.ends[1] - p[0] <= near)
        {
            return true;
        }
        // Seen along the axis the facet comes nearest to it on a side (it
        // cannot hold it: the bar's middle is no cut's).
        let inmost = (0..3)
            .map(|k| {
                let [a, b] = [facet[k], facet[(k + 1) % 3]].map(|p| [p[1], p[2]]);
                let d = [b[0] - a[0], b[1] - a[1]];
                let square = d[0] * d[0] + d[1] * d[1];
                let s = if square > 0. {
                    (-(a[0] * d[0] + a[1] * d[1]) / square).clamp(0., 1.)
                } else {
                    0.
                };
                metallic::hypot(a[0] + s * d[0], a[1] + s * d[1])
            })
            .fold(f64::INFINITY, f64::min);
        if self.skin - inmost <= near {
            return true;
        }
        let r = metallic::hypot(middle[1], middle[2]);
        let turn = metallic::atan2(middle[1], middle[2]);
        let mut best: Option<(&Piece, f64)> = None;
        let mut least = self.near[1] * (1. + 1e-9);
        for i in self.within_margin(middle[0], turn) {
            let piece = &self.pieces[*i as usize];
            let solid = &self.blades[piece.blade].solid;
            if let Some(found) = self.nearest(piece, solid, middle, least) {
                least = found.distance;
                best = Some((piece, found.share));
            }
        }
        if let Some((piece, share)) = best {
            let blade = &self.blades[piece.blade];
            let [a, b] = &piece.at;
            if facet.iter().all(|p| {
                let sees = mix(a.sees(*p), b.sees(*p), share);
                let across = metallic::hypot(sees[0], sees[1]);
                blade.solid.separation([across, sees[2]]).0 <= blade.near
            }) {
                return true;
            }
        }
        self.areas.iter().any(|area| {
            let blade = &self.blades[area.blade];
            (r - area.tip).abs() <= self.margin && area.holds(middle[0], turn) && {
                let at = Place::new(&Station::on_centre(middle[0], turn, area.tip));
                facet.iter().all(|p| {
                    let sees = at.sees(*p);
                    let across = metallic::hypot(sees[0], sees[1]);
                    blade.solid.separation([across, sees[2]]).0 <= blade.near
                })
            }
        })
    }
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
/// Where the surface crosses the edges round a cube, for the corner of the
/// mesh in it: sums over the crossings, relative to the cube's low corner.
#[derive(Clone, Copy, Default)]
struct Crossings {
    count: f64,
    place: Vec3,
    square: [Vec3; 3],
    along: Vec3,
}
impl Crossings {
    fn add(&mut self, p: Vec3, n: Vec3) {
        let height = dot(n, p);
        self.count += 1.;
        self.place = std::array::from_fn(|i| self.place[i] + p[i]);
        self.along = std::array::from_fn(|i| self.along[i] + n[i] * height);
        self.square =
            std::array::from_fn(|i| std::array::from_fn(|j| self.square[i][j] + n[i] * n[j]));
    }
    /// The place nearest to every plane through a crossing, square to its
    /// normal, and no farther from the crossings' middle than that asks for;
    /// inside the cube of width `size`.
    fn corner(&self, size: f64) -> Vec3 {
        let middle = self.place.map(|v| v / self.count);
        let mut square = self.square;
        let rest: Vec3 = std::array::from_fn(|i| self.along[i] - dot(self.square[i], middle));
        for (i, row) in square.iter_mut().enumerate() {
            // Holds the place where the planes leave it free.
            row[i] += 1e-3 * self.count;
        }
        let whole = dot(square[0], cross(square[1], square[2]));
        // The matrix is symmetric: Cramer's rule by rows.
        let shift: Vec3 = std::array::from_fn(|i| {
            let mut m = square;
            m[i] = rest;
            dot(m[0], cross(m[1], m[2])) / whole
        });
        let mut share = 1f64;
        for (at, by) in middle.into_iter().zip(shift) {
            if by > 0. {
                share = share.min((size - at) / by);
            } else if by < 0. {
                share = share.min(-at / by);
            }
        }
        let share = share.max(0.);
        std::array::from_fn(|i| middle[i] + share * shift[i])
    }
}

struct Division<'a> {
    cuts: &'a Cuts,
    origin: Vec3,
    unit: f64,
    cubes: Vec<Cube>,
    /// Cubes start this wide at most: on the bar's bare skin, and at a cut.
    first: [f64; 2],
    inside: HashMap<[u32; 3], bool>,
    crossed: HashMap<([u32; 3], usize, u32), [Vec3; 2]>,
}
type Facet = [u32; 3];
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
            // A facet of a cube this wide keeps within `g` of the round skin
            // (its sagitta), and half a cutter shows what the cutter did.
            first: [
                0.6 * (8. * cuts.skin * cuts.near[0]).sqrt(),
                (widest / 2.).max(8. * cuts.near[1]),
            ],
            inside: HashMap::new(),
            crossed: HashMap::new(),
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
            let (bar, taken) = (self.cuts.bar(middle).0, self.cuts.taken(middle).0);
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
        if level == 0 || self.size(level) < self.cuts.near[0] / 16. {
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
    /// Where the surface crosses the edge of `level` from `a` along `axis`,
    /// and its normal there. False position, halving the weight of an end
    /// that stays.
    fn crossing(&mut self, a: [u32; 3], axis: usize, level: u32) -> [Vec3; 2] {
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
        let found = [at, self.cuts.field(at).1];
        self.crossed.insert((a, axis, level), found);
        found
    }
    /// The mesh of the division as it is: its corners, by cube, and facets
    /// that face out of what is left.
    fn mesh(&mut self, cancel: &impl CancelSignal) -> Result<(Vec<Vec3>, Vec<Facet>), String> {
        let mut crossings = vec![Crossings::default(); self.cubes.len()];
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
                let [at, normal] = self.crossing(from, axis, level);
                for (n, cube) in round.iter().enumerate() {
                    if !round[..n].contains(cube) {
                        let low = self.at(self.cubes[*cube].corner);
                        crossings[*cube].add(sub(at, low), normal);
                    }
                }
                rings.push((round, inside[k]));
            }
        }
        let corners: Vec<Vec3> = crossings
            .iter()
            .zip(&self.cubes)
            .map(|(c, cube)| {
                let low = self.at(cube.corner);
                if c.count == 0. {
                    return low;
                }
                let p = c.corner(self.size(cube.level));
                std::array::from_fn(|i| low[i] + p[i])
            })
            .collect();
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
        Ok((corners, facets))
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
    let mut proven: HashSet<[[u64; 3]; 3]> = HashSet::new();
    loop {
        let (corners, facets) = division.mesh(cancel)?;
        let mut open = BTreeSet::new();
        for (n, facet) in facets.iter().enumerate() {
            if n.is_multiple_of(256) && cancel.is_cancelled() {
                return Err("target cancelled".into());
            }
            let at = facet.map(|i| corners[i as usize]);
            let key = at.map(|p| p.map(f64::to_bits));
            if proven.contains(&key) {
                continue;
            }
            if cuts.proves(&at) {
                proven.insert(key);
                continue;
            }
            // Its widest cubes first: a facet is as good as they are.
            let level = |i: &u32| division.cubes[*i as usize].level;
            let widest = facet.iter().map(level).max();
            open.extend(facet.iter().filter(|i| Some(level(*i)) == widest).copied());
        }
        if open.is_empty() {
            if facets.is_empty() {
                return Err("the work leaves nothing of the bar".into());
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

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn a_keyway_is_left_as_it_is_worked_by_hand() {
        // 6 wide, 3 deep in a 40 mm bar, off both ends of 10 mm: the segment
        // of the circle between y = +-3 above z = 17 is 17.5485 mm2
        // (tests/wrap.rs works it out).
        let run = Run {
            cutter: cutter(CutterShape::Flat, 6.),
            moves: vec![[
                Station::on_centre(-8., 0., 17.),
                Station::on_centre(18., 0., 17.),
            ]],
            areas: vec![],
        };
        let cuts = Cuts::new(&[run], 20., [0., 10.], 0.03, 0.002).unwrap();
        let mesh = left(&cuts, &axis(), &|| false).unwrap();
        let v = volume(&mesh);
        assert!((v - PI * 4000. + 175.485).abs() < 8., "{v}");
        // Its corner lines are sharp: every corner of the mesh in the key is
        // on the floor or on a wall, within the tolerance.
        for p in mesh.iter().flatten() {
            if p[1].abs() < 2.9 && p[2] > 0. && p[0] > 0.1 && p[0] < 9.9 {
                assert!((p[2] - 17.).abs() < 0.03, "{p:?}");
            }
        }
    }

    #[test]
    fn a_facet_that_is_off_is_not_proven() {
        let run = Run {
            cutter: cutter(CutterShape::Flat, 6.),
            moves: vec![[
                Station::on_centre(-8., 0., 17.),
                Station::on_centre(18., 0., 17.),
            ]],
            areas: vec![],
        };
        let cuts = Cuts::new(&[run], 20., [0., 10.], 0.03, 0.002).unwrap();
        // On the key's floor, facing out; a hundredth off either way is
        // within the tolerance, a tenth is not.
        let floor = |z: f64| [[2., -1., z], [4., -1., z], [3., 1., z]];
        for z in [17., 16.99, 17.01] {
            assert!(cuts.proves(&floor(z)), "{z}");
        }
        for z in [16.9, 17.1] {
            assert!(!cuts.proves(&floor(z)), "{z}");
        }
        // One that bridges the key from rim to rim; the skin beside it.
        let rim = 391f64.sqrt();
        assert!(!cuts.proves(&[[2., -3., rim], [4., -3., rim], [3., 3., rim]]));
        let skin = |x: f64, turn: f64| [x, 20. * turn.sin(), 20. * turn.cos()];
        assert!(cuts.proves(&[skin(2., 0.3), skin(3., 0.3), skin(2.5, 0.35)]));
        assert!(!cuts.proves(&[skin(2., 0.1), skin(3., 0.1), skin(2.5, 0.3)]));
    }

    #[test]
    fn the_nearest_place_of_a_cutter_is_found_or_shown_far() {
        // Brute force over a turning move of a ball beside the radius.
        let run = Run {
            cutter: cutter(CutterShape::Ball, 3.),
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
        };
        let [a, b] = run.moves[0];
        let cuts = Cuts::new(&[run], 20., [0., 10.], 0.03, 0.0005).unwrap();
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
            let (found, _) = cuts.taken(p);
            if truth < cuts.margin {
                assert!((found - truth).abs() < 2e-3, "{p:?}: {found} {truth}");
            } else {
                assert!(found >= cuts.margin, "{p:?}: {found} {truth}");
            }
        }
    }
}
