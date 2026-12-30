//! The stock as it looks: what the tool leaves on the centre line of each
//! ray, and which way the surface faces there. For pictures only.
//!
//! The stock a run is checked with holds bounds for the whole cross-section
//! of a ray (`crate::dexel`), so on a slope its possible material stands
//! above the surface by up to half a cell's rise, by another amount along
//! each of the three axes. Drawn as the surface, that shows steps and stray
//! facets no tool leaves. Here a ray is its centre line alone: an end is
//! where the tool's surface crosses the line, within 0.01 mm, with the
//! surface's slope there. The grid is the picture's own and may be finer.
//!
//! Nothing here decides whether a program is right, and nothing that does
//! reads it (AGENTS.md, correctness rule 6).
use super::*;
use crate::{
    dexel::{DexelBlank, DexelStockSpec},
    kinematics::Pose,
    tool::PreparedAssembly,
};
use std::{collections::BTreeMap, sync::Arc};

/// A point of the cutter's outline this near (mm) is one the surface may have
/// been made by.
const NEAR_MM: f64 = 0.01;
/// A surface the tool passes over is along its way: the most the sine of the
/// angle between them may be.
const PASSES: f64 = 0.02;
/// Material thinner than this along a line (mm), between two parts of a tool
/// or two pieces of a move, is their joint's rounding.
const SLIVER_MM: f64 = 0.01;
/// How near the sweep has to find an end (mm): each is then settled on the
/// cutter's own outline (`seen`), so this decides only what is looked at.
const FOUND_MM: f64 = 0.016;
/// The furthest an end is moved to settle it (mm).
const SETTLED_MM: f64 = 0.1;

/// How far the tool may be, anywhere along its cutter, from where it is in
/// the moves that [`Shown::follow`] sweeps as one (mm).
const JOINED_MM: f64 = 0.01;
/// How many of them at the most.
const MOST_JOINED: usize = 24;
/// Rows of lines enough for a worker of their own.
const PART_ROWS: usize = 8;
/// Lines enough for a worker of their own, as their ends are settled.
const PART_LINES: usize = 128;

/// Where a line crosses the surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShownEnd {
    /// Along the line's axis (mm).
    pub at: f64,
    /// How much further along it the surface lies per mm along the two cross
    /// axes, in their order (`DexelGrid::cross`).
    pub slope: [f32; 2],
}
/// A stretch of material on a line: where it begins and ends.
pub type ShownSpan = [ShownEnd; 2];

/// A move that cut, kept for the ends it made until they are looked at.
struct Made {
    pose: PoseMove,
    outline: Outline,
}
/// Which way the surface faces at an end: known, or to be read off the move
/// that made it (its part `within`; `leaves`: the line goes out of the
/// material there). A line is cut again by the moves that follow, so most
/// ends are gone before anyone asks.
#[derive(Clone)]
enum Facing {
    Known([f32; 2]),
    Of {
        made: Arc<Made>,
        within: [f64; 2],
        leaves: bool,
    },
}
#[derive(Clone)]
struct End {
    at: f64,
    facing: Facing,
}
type Span = [End; 2];

/// One grid's lines after a cut, by index.
type Lines = Vec<(u32, Vec<Span>)>;

/// The stock as it looks after the moves it was shown.
#[derive(Clone)]
pub struct Shown {
    /// The same material in the picture's own grid, for the sweep's index.
    stock: DexelStock,
    lines: [Vec<Vec<Span>>; 3],
    tools: BTreeMap<String, Arc<PreparedAssembly>>,
    /// `follow`: the moves since the last `settle` and how far the tool came,
    /// and for each line the last of them that cut it and how far it had come
    /// at the first.
    moves: u32,
    way: f64,
    waiting: BTreeMap<(u8, u32), (u32, f64)>,
    /// `follow`: moves not swept yet, to be swept as one.
    joined: Option<Joined>,
}
/// Moves that go on one from the other, nearly as one straight move.
#[derive(Clone)]
struct Joined {
    tool: Arc<PreparedAssembly>,
    moves: Vec<PoseMove>,
    ends: [Pose; 2],
    /// The one move they are swept as.
    whole: PoseMove,
    /// How high the cutter cuts and how far out.
    reach: [f64; 2],
    length: f64,
    /// The last of them, and how far the tool had come at its end.
    place: u32,
    way: f64,
    behind: f64,
    options: SweepOptions,
}
impl Joined {
    /// Whether `next` goes on from here and all of it stays by one move.
    fn takes(
        &self,
        tool: &Arc<PreparedAssembly>,
        next: &PoseMove,
        way: f64,
        behind: f64,
        tolerance: f64,
    ) -> Result<Option<PoseMove>, String> {
        // What was cut so far behind the tool is still under the cutter.
        if !Arc::ptr_eq(&self.tool, tool)
            || self.moves.len() >= MOST_JOINED
            || self.length + way > behind.max(self.reach[1] / 2.)
        {
            return Ok(None);
        }
        let apart = |a: &Pose, b: &Pose| {
            let tip = along(a.tip, b.tip, -1.);
            let top = along(tip, along(a.axis, b.axis, -1.), self.reach[0]);
            dot(tip, tip).max(dot(top, top)).sqrt()
        };
        if apart(&self.ends[1], &next.pose(0.)?) > 1e-6 {
            return Ok(None);
        }
        let to = next.pose(1.)?;
        let Some(whole) = PoseMove::between_poses(&self.ends[0], &to, tolerance) else {
            return Ok(None);
        };
        let way = along(to.tip, self.ends[0].tip, -1.);
        let length = dot(way, way);
        if length < 1e-12 {
            return Ok(None);
        }
        let mut last = 0.;
        for one in self.moves.iter().chain([next]) {
            for s in [0.25, 0.5, 0.75, 1.] {
                let is = one.pose(s)?;
                let t = dot(along(is.tip, self.ends[0].tip, -1.), way) / length;
                // On along the way, never back.
                if t < last - 1e-9 || apart(&is, &whole.pose(t.clamp(0., 1.))?) > JOINED_MM {
                    return Ok(None);
                }
                last = t;
            }
        }
        Ok(Some(whole))
    }
}
/// A line as a move left it.
pub struct ShownLine {
    /// The move, counted from the last `Shown::settle`.
    pub place: u32,
    pub axis: u8,
    pub index: u32,
    pub spans: Vec<ShownSpan>,
}

/// Where a cut begins or ends on a line, and the part of the move it is from.
#[derive(Clone, Copy)]
struct Edge {
    at: f64,
    within: [f64; 2],
}
type Cut = [Edge; 2];

/// The cutter's outline as it is, for which way the surface it leaves faces.
struct Outline {
    stretches: Vec<Stretch>,
    /// The heights and the radius of its flat faces across the axis, and
    /// which way each looks.
    faces: Vec<(f64, f64, f64)>,
}
/// The nearest point of a piece of the outline: how far it is, the outward
/// normal there (out from the axis, along it), and whether it is an end.
type Nearest = (f64, [f64; 2], bool);

impl Outline {
    fn new(tool: &PreparedAssembly, open: f64, beam: Option<[f64; 2]>) -> Result<Self, String> {
        let stretches = match (beam, tool.cutter().indexable()) {
            (Some([radius, depth]), _) => Stretch::straight([radius, -depth], [radius, 0.])
                .into_iter()
                .collect(),
            (_, Some(geometry)) => geometry
                .cutting()
                .definition()
                .regions
                .iter()
                .filter_map(|region| match *region {
                    ProfileRegion::AnnularFrustum {
                        z_mm: z,
                        outer_radius_mm: r,
                        ..
                    } => Stretch::straight([r[0], z[0]], [r[1], z[1]]),
                    ProfileRegion::CircularRing {
                        center_rz_mm: [r, height],
                        radius_mm: radius,
                        z_mm: z,
                    } => Stretch::arc(
                        [r, height],
                        radius,
                        [
                            (z[0].max(height - radius) - height) / radius,
                            (z[1].min(height + radius) - height) / radius,
                        ],
                    ),
                })
                .collect(),
            _ => cutter_outline(tool, open)?,
        };
        let faces = stretches
            .first()
            .map(|s: &Stretch| (s.heights()[0], Self::end(s, 0)[0], -1.))
            .filter(|(_, r, _)| *r > NO_HEIGHT_MM && beam.is_none())
            .into_iter()
            .collect();
        Ok(Self { stretches, faces })
    }
    fn end(s: &Stretch, i: usize) -> [f64; 2] {
        match *s {
            Stretch::Straight { from, to } => [from, to][i],
            Stretch::Arc {
                center,
                radius,
                turn,
            } => {
                let (sin, cos) = metallic::sincos(turn[i]);
                [center[0] + radius * cos, center[1] + radius * sin]
            }
        }
    }
    /// Every piece's nearest point to `(r, h)`.
    fn pieces(&self, q: [f64; 2]) -> impl Iterator<Item = Nearest> {
        let stretches = self.stretches.iter().map(move |s| match *s {
            Stretch::Straight { from, to } => {
                let d = [to[0] - from[0], to[1] - from[1]];
                let length = d[0] * d[0] + d[1] * d[1];
                let t = ((q[0] - from[0]) * d[0] + (q[1] - from[1]) * d[1]) / length;
                let on = t.clamp(0., 1.);
                let p = [from[0] + on * d[0], from[1] + on * d[1]];
                let length = length.sqrt();
                (
                    metallic::hypot(q[0] - p[0], q[1] - p[1]),
                    [d[1] / length, -d[0] / length],
                    t != on,
                )
            }
            Stretch::Arc {
                center,
                radius,
                turn,
            } => {
                let angle = metallic::atan2(q[1] - center[1], q[0] - center[0]);
                let on = angle.clamp(turn[0], turn[1]);
                let (sin, cos) = metallic::sincos(on);
                let p = [center[0] + radius * cos, center[1] + radius * sin];
                (
                    metallic::hypot(q[0] - p[0], q[1] - p[1]),
                    [cos, sin],
                    angle != on,
                )
            }
        });
        let faces = self.faces.iter().map(move |(h, r, up)| {
            let out = (q[0] - r).max(0.);
            (metallic::hypot(out, q[1] - h), [0., *up], out > 0.)
        });
        stretches.chain(faces)
    }
    /// How far `(r, h)` is outside the cutter; inside, below zero.
    fn distance(&self, q: [f64; 2]) -> f64 {
        let far = self.pieces(q).map(|p| p.0).fold(f64::INFINITY, f64::min);
        let inside = self.stretches.iter().any(|s| {
            let h = s.heights();
            h[0] <= q[1]
                && q[1] <= h[1]
                && q[0]
                    <= match *s {
                        Stretch::Straight { from, to } => {
                            from[0] + (to[0] - from[0]) * (q[1] - from[1]) / (to[1] - from[1])
                        }
                        Stretch::Arc { center, radius, .. } => {
                            let up = q[1] - center[1];
                            center[0] + ((radius - up) * (radius + up)).max(0.).sqrt()
                        }
                    }
        });
        if inside { -far } else { far }
    }
}

/// A point seen from the tool: out from its axis and along it, and the
/// direction outward.
fn seen_from(pose: &Pose, p: Vec3) -> ([f64; 2], Vec3) {
    let q = along(p, pose.tip, -1.);
    let h = dot(q, pose.axis);
    let out = along(q, pose.axis, -h);
    let r = dot(out, out).sqrt();
    let out = if r > 0. { out.map(|v| v / r) } else { [0.; 3] };
    ([r, h], out)
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The surface a move leaves at `p`: when the tool made it, how far it is
/// from there, and its normal out of the tool. The tool's own outline is
/// asked, not the pieces the move was swept in.
fn surface(
    outline: &Outline,
    pose: &PoseMove,
    within: [f64; 2],
    p: Vec3,
) -> Result<(f64, f64, Vec3), String> {
    let far =
        |t: f64| -> Result<f64, String> { Ok(outline.distance(seen_from(&pose.pose(t)?, p).0)) };
    // The nearest of a few looks, then the bottom of the parabola through it
    // and its neighbours, a few times over: how far the cutter is from a
    // point it passes is all but a parabola there.
    const LOOKS: usize = 4;
    let step = (within[1] - within[0]) / LOOKS as f64;
    let at = |i: usize| (within[0] + i as f64 * step).min(within[1]);
    let mut looks = [(0., 0.); LOOKS + 1];
    for (i, look) in looks.iter_mut().enumerate() {
        *look = (at(i), far(at(i))?);
    }
    let k = (0..=LOOKS)
        .min_by(|a, b| looks[*a].1.total_cmp(&looks[*b].1))
        .unwrap_or(0);
    let mut best = looks[k];
    let mut three = looks[k.clamp(1, LOOKS - 1) - 1..][..3].to_vec();
    for _ in 0..4 {
        let [(a, fa), (b, fb), (c, fc)] = [three[0], three[1], three[2]];
        let (p1, p2) = ((b - a) * (fb - fc), (b - c) * (fb - fa));
        let bottom = b - 0.5 * ((b - a) * p1 - (b - c) * p2) / (p1 - p2);
        let next = if bottom.is_finite() && bottom > a && bottom < c {
            bottom
        } else if best.0 == a {
            (a + b) / 2.
        } else {
            (b + c) / 2.
        };
        if three.iter().any(|t| (t.0 - next).abs() < 1e-3 * step) {
            break;
        }
        let look = (next, far(next)?);
        if look.1 < best.1 {
            best = look;
        }
        three.push(look);
        three.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        // Three round the nearest.
        let k = three.iter().position(|t| t.0 == best.0).unwrap_or(1);
        let from = k.clamp(1, 2) - 1;
        three = three[from..from + 3].to_vec();
    }
    let (t, distance) = best;
    let at = pose.pose(t)?;
    let ([r, h], out) = seen_from(&at, p);
    let placed =
        |n: [f64; 2]| -> Vec3 { std::array::from_fn(|k| n[0] * out[k] + n[1] * at.axis[k]) };
    // Which way the point of the tool that is here goes.
    let near = 1e-4_f64.min(within[1] - within[0]);
    let (before, after) = ((t - near).max(0.), (t + near).min(1.));
    let carried = |t: f64| -> Result<Vec3, String> {
        let pose = pose.pose(t)?;
        let q = along(out, pose.axis, -dot(out, pose.axis));
        let length = dot(q, q).sqrt().max(f64::MIN_POSITIVE);
        Ok(std::array::from_fn(|k| {
            pose.tip[k] + h * pose.axis[k] + r * q[k] / length
        }))
    };
    let way = along(carried(after)?, carried(before)?, -1.);
    let length = dot(way, way).sqrt();
    let mut pieces: Vec<Nearest> = outline.pieces([r, h]).collect();
    pieces.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let first = pieces.first().ok_or("a cutter without an outline")?.1;
    let ended = t <= 1e-6 || t >= 1. - 1e-6;
    if ended || length <= 0. {
        return Ok((t, distance, placed(first)));
    }
    let way = way.map(|v| v / length);
    pieces.retain(|p| p.0 <= NEAR_MM + distance.abs());
    let passes = pieces
        .iter()
        .map(|p| (dot(placed(p.1), way).abs(), p.1))
        .min_by(|a, b| a.0.total_cmp(&b.0));
    match passes {
        Some((off, n)) if off <= PASSES || pieces.len() < 2 => Ok((t, distance, placed(n))),
        _ => {
            // An edge of the cutter leaves the surface its circle sweeps.
            let n = cross(cross(at.axis, out), way);
            let size = dot(n, n).sqrt();
            if size <= 1e-9 {
                return Ok((t, distance, placed(first)));
            }
            let mean = pieces
                .iter()
                .fold([0.; 3], |sum, p| along(sum, placed(p.1), 1.));
            let side = if dot(n, mean) < 0. { -size } else { size };
            Ok((t, distance, n.map(|v| v / side)))
        }
    }
}

impl Body {
    /// Where a line is in the body's sweep over a piece, as near as the piece
    /// is known: neither grown nor shrunk.
    fn crossed(&self, seen: &Seen, w: [f64; 2], c: [f64; 2], slack: f64) -> Option<[f64; 2]> {
        let s = &seen.slide;
        let l = s.line(c);
        let x = match &self.form {
            Form::Ball { radius } => s.ball(&l, radius[1], slack),
            Form::Turned { outer, .. } => outer.grown(s, &l, w, [0.; 2], slack),
        }?;
        let base = s.base[s.grid[0]];
        Some([x[0] + base, x[1] + base])
    }
    /// The open middle of a ring that the line stays in.
    fn open(&self, seen: &Seen, c: [f64; 2], slack: f64) -> Option<[f64; 2]> {
        let bore = &self.hole.as_ref()?.bore;
        let more = seen.slide.gamma.abs() * seen.slide.len;
        Hole::both_ends(
            &seen.slide,
            c,
            bore.over([bore.h[0] - more, bore.h[1] + more]),
            slack,
        )
    }
}

impl Kernel<'_> {
    /// What a cutting body takes from a line over a piece and its halves.
    #[allow(clippy::too_many_arguments)]
    fn line(
        &mut self,
        body: &Body,
        root: usize,
        place: usize,
        w: [f64; 2],
        cell: &Cell,
        material: &[[f64; 2]],
        covered: &mut Vec<[f64; 2]>,
        cuts: &mut Vec<Cut>,
    ) -> Result<(), String> {
        let n = self.pieces.get(root, place)?;
        let Some((seen, w, x)) = self.look(body, &n, w, cell, material) else {
            return Ok(());
        };
        if body.cost(&seen, w) > self.limit && place.ilog2() < self.pieces.depth {
            // (What is left to find has to be less than a joint's rounding.)
            if missing(material, covered, x) > SLIVER_MM / 2. {
                for half in [2 * place, 2 * place + 1] {
                    self.line(body, root, half, w, cell, material, covered, cuts)?;
                }
            }
            return Ok(());
        }
        let (c, slack) = (cell.center, self.guard.slack);
        let Some(x) = body.crossed(&seen, w, c, slack) else {
            return Ok(());
        };
        // The part of the move this piece is, and as much on either side.
        let width = (self.pieces.held.len() << place.ilog2()) as f64;
        let first = ((root << place.ilog2()) + place - (1 << place.ilog2())) as f64;
        let within = [
            ((first - 1.) / width).max(0.),
            ((first + 2.) / width).min(1.),
        ];
        let open = body.open(&seen, c, slack);
        let open = open.filter(|open| open[0] < x[1] && open[1] > x[0]);
        for s in match open {
            Some(open) => [[x[0], open[0]], [open[1], x[1]]],
            None => [x, [0.; 2]],
        } {
            if s[0] < s[1] {
                add(covered, s);
                cuts.push(s.map(|at| Edge { at, within }));
            }
        }
        Ok(())
    }
}

/// Cuts joined where they meet or nearly do, in order.
fn joined(cuts: &mut Vec<Cut>) {
    cuts.sort_unstable_by(|a, b| a[0].at.total_cmp(&b[0].at));
    let mut kept: usize = 0;
    for i in 0..cuts.len() {
        let next = cuts[i];
        if kept > 0 && next[0].at <= cuts[kept - 1][1].at + SLIVER_MM {
            if next[1].at > cuts[kept - 1][1].at {
                cuts[kept - 1][1] = next[1];
            }
        } else {
            cuts[kept] = next;
            kept += 1;
        }
    }
    cuts.truncate(kept);
}

/// What is left of `material` after `cuts` (joined). `end` makes an end of
/// the material where a cut ends or begins. None: nothing was taken.
fn left(material: &[Span], cuts: &[Cut], end: impl Fn(Edge, bool) -> End) -> Option<Vec<Span>> {
    let mut out = Vec::with_capacity(material.len() + cuts.len());
    let mut taken = false;
    for s in material {
        let mut from = s[0].clone();
        let mut some = true;
        for c in cuts {
            if c[1].at <= from.at {
                continue;
            }
            if c[0].at >= s[1].at {
                break;
            }
            taken = true;
            if c[0].at > from.at + SLIVER_MM {
                out.push([from.clone(), end(c[0], true)]);
            }
            if c[1].at >= s[1].at - SLIVER_MM {
                some = false;
                break;
            }
            from = end(c[1], false);
        }
        if some {
            out.push([from, s[1].clone()]);
        }
    }
    taken.then_some(out)
}

/// An end as it is seen: the point settled on the surface itself, and the
/// surface's slope. `grid` and `c`: its line.
fn seen(end: &End, grid: [usize; 3], c: [f64; 2]) -> Result<ShownEnd, String> {
    let (made, within, leaves) = match &end.facing {
        Facing::Known(slope) => {
            return Ok(ShownEnd {
                at: end.at,
                slope: *slope,
            });
        }
        Facing::Of {
            made,
            within,
            leaves,
        } => (made, *within, *leaves),
    };
    let [a, u, v] = grid;
    let mut p = [0.; 3];
    (p[a], p[u], p[v]) = (end.at, c[0], c[1]);
    let (t, distance, n) = surface(&made.outline, &made.pose, within, p)?;
    // Out of the tool is into the material.
    let steep = if leaves { -1e-3 } else { 1e-3 };
    let along = if (n[a] < 0.) == leaves && n[a].abs() > 1e-3 {
        n[a]
    } else {
        steep
    };
    let mut settled = -distance / along;
    p[a] += settled;
    // Not where it leads away from what made it, at a line that only grazes.
    if settled.abs() > SETTLED_MM
        || made
            .outline
            .distance(seen_from(&made.pose.pose(t)?, p).0)
            .abs()
            > distance.abs()
    {
        settled = 0.;
    }
    Ok(ShownEnd {
        at: end.at + settled,
        slope: [u, v].map(|k| (-n[k] / along) as f32),
    })
}

/// The rows a worker cut.
#[derive(Default)]
struct Part {
    lines: Lines,
    visits: u64,
}

impl Shown {
    /// The blank `spec` declares, on lines `cell_mm` apart (none: its own
    /// cells).
    pub fn new(
        spec: &DexelStockSpec,
        cell_mm: Option<f64>,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let mut spec = spec.clone();
        spec.grid()?;
        let blank = spec.blank.take();
        if let Some(cell) = cell_mm {
            spec.cell_size_mm = cell;
        }
        let grid = spec.grid()?;
        let lines = blank_lines(&spec, grid, blank.as_ref(), cancel)?;
        let rays = [0, 1, 2].map(|a: usize| lines[a].iter().map(|l| ray(l)).collect());
        let stock = DexelStock::of_rays(spec, 0, rays, [0.; 2])?;
        Ok(Self {
            stock,
            lines,
            tools: BTreeMap::new(),
            moves: 0,
            way: 0.,
            waiting: BTreeMap::new(),
            joined: None,
        })
    }
    pub fn grid(&self) -> DexelGrid {
        self.stock.grid()
    }
    pub fn spec(&self) -> &DexelStockSpec {
        self.stock.spec()
    }
    /// Which way a line runs and where it is across.
    fn place(&self, axis: usize, index: usize) -> ([usize; 3], [f64; 2]) {
        let [u, v] = DexelGrid::cross(axis);
        let (spec, grid) = (&self.stock.spec, self.stock.grid);
        let at = |k: usize, i: usize| spec.min_mm[k] + (i as f64 + 0.5) * grid.step_mm[k];
        let nu = grid.cells[u];
        ([axis, u, v], [at(u, index % nu), at(v, index / nu)])
    }
    /// The stretches of material on line `index` along `axis`, in the order
    /// of the stock's rays.
    pub fn line(&self, axis: usize, index: usize) -> Result<Vec<ShownSpan>, String> {
        self.look(axis, index, &self.lines[axis][index])
    }
    fn look(&self, axis: usize, index: usize, line: &[Span]) -> Result<Vec<ShownSpan>, String> {
        let (grid, c) = self.place(axis, index);
        // Each end is settled by itself: where two are as near as that moves
        // them, they stay in their order, and all in the box.
        let mut last = self.stock.spec.min_mm[axis];
        let far = self.stock.spec.max_mm[axis];
        let mut next = |end: &End| {
            let end = seen(end, grid, c)?;
            last = end.at.clamp(last, far);
            Ok::<_, String>(ShownEnd { at: last, ..end })
        };
        line.iter()
            .map(|[from, to]| Ok([next(from)?, next(to)?]))
            .collect()
    }

    /// A tool of the run, prepared once.
    pub(crate) fn tool(
        &mut self,
        definition: &crate::tool::ToolAssembly,
    ) -> Result<Arc<PreparedAssembly>, String> {
        if let Some(tool) = self.tools.get(&definition.id)
            && tool.definition() == definition
        {
            return Ok(Arc::clone(tool));
        }
        let tool = Arc::new(definition.prepare()?);
        self.tools.insert(definition.id.clone(), Arc::clone(&tool));
        Ok(tool)
    }

    /// Take a cutting move's sweep away. Returns the lines it changed, in
    /// (axis, index) order. Moves `follow` still holds back come first:
    /// `settle` them.
    pub fn cut(
        &mut self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<(u8, u32)>, String> {
        if self.joined.is_some() {
            return Err("a picture that follows moves is settled before another is cut".into());
        }
        let changed = self.sweep(tool, pose, options, cancel)?;
        Ok(changed
            .into_iter()
            .map(|(axis, index, line)| {
                self.set(axis, index, line);
                (axis, index)
            })
            .collect())
    }

    /// [`Shown::cut`] for a picture that is written down as the moves go on:
    /// a line is given once in every `behind_mm` of the tool's way
    /// (`way_mm`: this move's), as the last move of that stretch left it.
    /// Returns the lines that are done with; `settle` gives the rest.
    ///
    /// Short moves that go on nearly as one are swept as one, and what they
    /// cut is given as the last one's: hundreds of them sweep almost the same
    /// lines.
    pub fn follow(
        &mut self,
        tool: &Arc<PreparedAssembly>,
        pose: &PoseMove,
        [way_mm, behind_mm]: [f64; 2],
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<ShownLine>, String> {
        let plain = pose.plain();
        if plain
            && let Some(joined) = &mut self.joined
            && let Some(whole) =
                joined.takes(tool, pose, way_mm, behind_mm, options.tolerance_mm)?
        {
            self.way += way_mm;
            joined.moves.push(pose.clone());
            (joined.whole, joined.ends[1]) = (whole, pose.pose(1.)?);
            joined.length += way_mm;
            (joined.place, joined.way) = (self.moves, self.way);
            self.moves += 1;
            return Ok(vec![]);
        }
        let mut out = self.join(cancel)?;
        self.moves += 1;
        self.way += way_mm;
        let (place, way) = (self.moves - 1, self.way);
        if plain {
            let open = 2. * self.stock.grid.step_mm.into_iter().fold(0., f64::max);
            let reach = if matches!(tool.cutter().definition().shape, CutterShape::Beam { .. }) {
                [0.; 2]
            } else {
                let outline = Outline::new(tool, open, None)?;
                outline.stretches.iter().fold([0_f64; 2], |far, s| {
                    let r = Outline::end(s, 0)[0].max(Outline::end(s, 1)[0]);
                    [far[0].max(s.heights()[1]), far[1].max(r)]
                })
            };
            if reach[1] > 0. {
                self.joined = Some(Joined {
                    tool: Arc::clone(tool),
                    moves: vec![pose.clone()],
                    ends: [pose.pose(0.)?, pose.pose(1.)?],
                    whole: pose.clone(),
                    reach,
                    length: way_mm,
                    place,
                    way,
                    behind: behind_mm,
                    options,
                });
                return Ok(out);
            }
        }
        let changed = self.sweep(tool, pose, options, cancel)?;
        out.extend(self.take([way, behind_mm], place, changed, cancel)?);
        Ok(out)
    }
    /// The moves still to be swept as one, swept.
    fn join(&mut self, cancel: &impl CancelSignal) -> Result<Vec<ShownLine>, String> {
        let Some(joined) = self.joined.take() else {
            return Ok(vec![]);
        };
        let changed = self.sweep(&joined.tool, &joined.whole, joined.options, cancel)?;
        self.take([joined.way, joined.behind], joined.place, changed, cancel)
    }
    /// Lines a move changed, those it takes the place of given.
    fn take(
        &mut self,
        [way, behind_mm]: [f64; 2],
        place: u32,
        changed: Vec<(u8, u32, Vec<Span>)>,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<ShownLine>, String> {
        let mut done = vec![];
        for (axis, index, _) in &changed {
            let first = match self.waiting.get(&(*axis, *index)) {
                Some((_, begun)) if way - begun <= behind_mm => *begun,
                Some((before, _)) => {
                    done.push((*before, *axis, *index));
                    way
                }
                None => way,
            };
            self.waiting.insert((*axis, *index), (place, first));
        }
        let out = self.written(&done, cancel)?;
        for (axis, index, line) in changed {
            self.set(axis, index, line);
        }
        Ok(out)
    }
    /// A move that cuts nothing takes its place among them.
    pub fn pass(
        &mut self,
        way_mm: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<ShownLine>, String> {
        let out = self.join(cancel)?;
        self.moves += 1;
        self.way += way_mm;
        Ok(out)
    }
    /// The lines still waiting, in (axis, index) order after those the moves
    /// not swept yet take the place of; the next move is counted as the first.
    pub fn settle(&mut self, cancel: &impl CancelSignal) -> Result<Vec<ShownLine>, String> {
        let mut out = self.join(cancel)?;
        let waiting: Vec<_> = std::mem::take(&mut self.waiting)
            .into_iter()
            .map(|((axis, index), (place, _))| (place, axis, index))
            .collect();
        let last = self.written(&waiting, cancel)?;
        for line in &last {
            // What is known of an end is kept: it may stay for good.
            self.lines[line.axis as usize][line.index as usize] =
                line.spans.iter().map(|s| s.map(known)).collect();
        }
        out.extend(last);
        (self.moves, self.way) = (0, 0.);
        Ok(out)
    }
    /// Lines as they are now, each with the move it is given with.
    fn written(
        &self,
        lines: &[(u32, u8, u32)],
        cancel: &impl CancelSignal,
    ) -> Result<Vec<ShownLine>, String> {
        let write = |(place, axis, index): &(u32, u8, u32)| {
            Ok(ShownLine {
                place: *place,
                axis: *axis,
                index: *index,
                spans: self.line(*axis as usize, *index as usize)?,
            })
        };
        let many = lines.len().div_ceil(PART_LINES);
        if many < 2 || workers() < 2 {
            return lines.iter().map(write).collect();
        }
        let done = crate::roughing::parallel::ordered(
            many,
            workers(),
            cancel,
            |i, _: &dyn CancelSignal| {
                let from = i * PART_LINES;
                lines[from..lines.len().min(from + PART_LINES)]
                    .iter()
                    .map(write)
                    .collect::<Result<Vec<_>, String>>()
            },
            |_| Ok(()),
        )?;
        Ok(done.into_iter().flatten().collect())
    }
    fn set(&mut self, axis: u8, index: u32, line: Vec<Span>) {
        let (a, index) = (axis as usize, index as usize);
        self.stock.rays[a][index] = ray(&line);
        self.lines[a][index] = line;
    }

    /// The lines a cutting move changes, in (axis, index) order, as they are
    /// after it.
    fn sweep(
        &self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<(u8, u32, Vec<Span>)>, String> {
        let options = SweepOptions {
            axis_error_mm: options.axis_error_mm.max(FOUND_MM),
            chord_error_mm: options.chord_error_mm.max(FOUND_MM / 4.),
            ..options
        };
        options.validate()?;
        let (bodies, outline) =
            if matches!(tool.cutter().definition().shape, CutterShape::Beam { .. }) {
                let [cutting, _] = self.stock.tool_bodies(tool, pose, 1., options)?;
                let beam = cutting
                    .first()
                    .map(|b| [b.reach(), b.heights[1] - b.heights[0]]);
                (cutting, Outline::new(tool, 0., beam)?)
            } else {
                // What stands over the flutes was refused or is not there.
                let open = 2. * self.stock.grid.step_mm.into_iter().fold(0., f64::max);
                (
                    cutting_bodies(tool, options.chord_error_mm, open)?,
                    Outline::new(tool, open, None)?,
                )
            };
        let made = Arc::new(Made {
            pose: pose.clone(),
            outline,
        });
        // Each axis's rows in a few parts: a part works the move's pieces out
        // for itself, so many small ones cost more than they share.
        let mut kernel = self.stock.pose_kernel(pose, 1., &bodies, options)?;
        let mut parts = vec![];
        let mut shadows = vec![];
        for a in 0..3 {
            shadows.push(DexelStock::shadows(&mut kernel, &bodies, a)?);
            if let Some([first, last]) = all_rows(&self.stock.shadow_rows(a, &shadows[a])) {
                let rows = last + 1 - first;
                let many = (rows / PART_ROWS).clamp(1, workers());
                parts.extend((0..many).map(|i| {
                    (
                        a,
                        [first + i * rows / many, first + (i + 1) * rows / many - 1],
                    )
                }));
            }
        }
        let part =
            |(a, rows): (usize, [usize; 2]), kernel: &mut Kernel, stop: &dyn CancelSignal| {
                self.rows(
                    (a, rows),
                    (&bodies, &made),
                    &shadows[a],
                    kernel,
                    options,
                    &Signal(stop),
                )
            };
        let done = if parts.len() < 2 || workers() < 2 {
            parts
                .iter()
                .map(|p| part(*p, &mut kernel, cancel))
                .collect::<Result<Vec<_>, _>>()?
        } else {
            crate::roughing::parallel::ordered(
                parts.len(),
                workers(),
                cancel,
                |i, stop: &dyn CancelSignal| {
                    let kernel = &mut self.stock.pose_kernel(pose, 1., &bodies, options)?;
                    part(parts[i], kernel, stop)
                },
                |_| Ok(()),
            )?
        };
        Ok(parts
            .iter()
            .zip(done)
            .flat_map(|((a, _), part)| {
                let a = *a as u8;
                part.lines
                    .into_iter()
                    .map(move |(index, line)| (a, index, line))
            })
            .collect())
    }

    fn rows(
        &self,
        (a, rows): (usize, [usize; 2]),
        (bodies, made): (&[Body], &Arc<Made>),
        shadows: &[Shadow],
        kernel: &mut Kernel,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Part, String> {
        let mut budget = Budget {
            visits: 0,
            most: options.max_cell_visits,
        };
        let mut out = Part::default();
        let (mut covered, mut cuts) = (vec![], vec![]);
        self.stock.shadowed(
            a,
            shadows,
            Some(rows),
            &mut budget,
            cancel,
            |cell, index, here| {
                // The line, not the ray's whole cross-section.
                let cell = Cell {
                    half: [0.; 2],
                    diagonal: 0.,
                    ..*cell
                };
                let material = self.stock.rays[a][index].possible.as_slice();
                covered.clear();
                cuts.clear();
                for i in here {
                    let s = &shadows[*i];
                    let body = &bodies[s.body];
                    kernel.line(
                        body,
                        s.root,
                        1,
                        body.heights,
                        &cell,
                        material,
                        &mut covered,
                        &mut cuts,
                    )?;
                }
                joined(&mut cuts);
                let end = |edge: Edge, leaves: bool| End {
                    at: edge.at,
                    facing: Facing::Of {
                        made: Arc::clone(made),
                        within: edge.within,
                        leaves,
                    },
                };
                if let Some(line) = left(&self.lines[a][index], &cuts, end) {
                    out.lines.push((index as u32, line));
                }
                Ok(true)
            },
        )?;
        out.visits = budget.visits;
        Ok(out)
    }
}

fn known(end: ShownEnd) -> End {
    End {
        at: end.at,
        facing: Facing::Known(end.slope),
    }
}

/// A line as a ray whose bounds are the line's own.
fn ray(line: &[Span]) -> Ray {
    let spans: Vec<[f64; 2]> = line.iter().map(|s| [s[0].at, s[1].at]).collect();
    Ray {
        possible: Spans::from_vec(spans.clone()),
        certain: Spans::from_vec(spans),
    }
}

fn blank_lines(
    spec: &DexelStockSpec,
    grid: DexelGrid,
    blank: Option<&DexelBlank>,
    cancel: &impl CancelSignal,
) -> Result<[Vec<Vec<Span>>; 3], String> {
    let mut out: [Vec<Vec<Span>>; 3] = Default::default();
    let end = |at: f64, slope: [f64; 2]| End {
        at,
        facing: Facing::Known(slope.map(|s| s as f32)),
    };
    for (a, lines) in out.iter_mut().enumerate() {
        cancelled(cancel)?;
        let [u, v] = DexelGrid::cross(a);
        let (lo, hi) = (spec.min_mm[a], spec.max_mm[a]);
        let whole = [end(lo, [0.; 2]), end(hi, [0.; 2])];
        let at = |k: usize, i: usize| spec.min_mm[k] + (i as f64 + 0.5) * grid.step_mm[k];
        let each = |i: usize| [at(u, i % grid.cells[u]), at(v, i / grid.cells[u])];
        *lines = match blank {
            None => vec![vec![whole]; grid.rays(a)],
            Some(DexelBlank::RoundBar {
                axis,
                point_mm,
                radius_mm,
            }) => {
                let along = *axis as usize;
                (0..grid.rays(a))
                    .map(|i| {
                        let c = each(i);
                        let off = [c[0] - point_mm[u], c[1] - point_mm[v]];
                        if along == a {
                            let inside = off[0] * off[0] + off[1] * off[1] < radius_mm * radius_mm;
                            return if inside { vec![whole.clone()] } else { vec![] };
                        }
                        let k = usize::from(u == along);
                        let square = radius_mm * radius_mm - off[k] * off[k];
                        if square <= 0. {
                            return vec![];
                        }
                        let half = square.sqrt();
                        let mut ends = [-1., 1.].map(|side: f64| {
                            let mut slope = [0.; 2];
                            slope[k] = -side * off[k] / half;
                            end(point_mm[a] + side * half, slope)
                        });
                        if ends[0].at < lo {
                            ends[0] = whole[0].clone();
                        }
                        if ends[1].at > hi {
                            ends[1] = whole[1].clone();
                        }
                        if ends[0].at < ends[1].at {
                            vec![ends]
                        } else {
                            vec![]
                        }
                    })
                    .collect()
            }
            Some(DexelBlank::Mesh { mesh }) => {
                // A hair off the centres, so that no line runs along an edge.
                let hair = [1.1e-6, 1.7e-6];
                let mut hits: Vec<Vec<(End, bool)>> = vec![vec![]; grid.rays(a)];
                for t in mesh.indices() {
                    let p = t.map(|i| mesh.vertices()[i as usize]);
                    let (e, f) = (along(p[1], p[0], -1.), along(p[2], p[0], -1.));
                    let normal = [u, v, a].map(|k| {
                        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                        e[i] * f[j] - e[j] * f[i]
                    });
                    if normal[2] == 0. {
                        continue;
                    }
                    let slope = [-normal[0] / normal[2], -normal[1] / normal[2]];
                    let range = |k: usize, by: f64| {
                        let of = p.map(|p| (p[k] - spec.min_mm[k] - by) / grid.step_mm[k] - 0.5);
                        let low = of.into_iter().fold(f64::INFINITY, f64::min).ceil().max(0.);
                        let high = of.into_iter().fold(f64::NEG_INFINITY, f64::max).floor();
                        (low as usize)..((high + 1.).max(0.) as usize).min(grid.cells[k])
                    };
                    for iv in range(v, hair[1]) {
                        for iu in range(u, hair[0]) {
                            let c = [at(u, iu) + hair[0], at(v, iv) + hair[1]];
                            let side = |i: usize| {
                                let (q, r) = (p[i], p[(i + 1) % 3]);
                                (r[u] - q[u]) * (c[1] - q[v]) - (r[v] - q[v]) * (c[0] - q[u])
                            };
                            let s = [side(0), side(1), side(2)];
                            if s.iter().all(|s| *s >= 0.) || s.iter().all(|s| *s <= 0.) {
                                let x = p[0][a]
                                    + slope[0] * (c[0] - p[0][u])
                                    + slope[1] * (c[1] - p[0][v]);
                                hits[iv * grid.cells[u] + iu]
                                    .push((end(x.clamp(lo, hi), slope), normal[2] < 0.));
                            }
                        }
                    }
                }
                hits.into_iter()
                    .map(|mut hits| {
                        hits.sort_by(|a, b| a.0.at.total_cmp(&b.0.at));
                        let (mut line, mut from, mut deep) = (vec![], None, 0);
                        for (end, enters) in hits {
                            if enters {
                                if deep == 0 {
                                    from = Some(end);
                                }
                                deep += 1;
                            } else {
                                deep -= 1;
                                if deep == 0
                                    && let Some(from) = from.take()
                                    && end.at > from.at + SLIVER_MM
                                {
                                    line.push([from, end]);
                                }
                            }
                        }
                        line
                    })
                    .collect()
            }
        };
    }
    Ok(out)
}
