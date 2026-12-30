//! How far a cutter's flank leaves the wall it was set to, proven between the
//! samples (`docs/multi-axis.md` 8.6, 8.9).
//!
//! The deviation of a wall point `X` is `min |X - c| - r` over the balls
//! `(c, r)` of the cutter over its whole motion: negative where `X` is cut
//! away, positive where material is left. Its two extremes over the wall are
//! bounded separately, by cutting the wall and the motion into cells until
//! the bounds are within `resolution` of a deviation that was found.
//!
//! The document's own bound (8.9) adds the grid's spacing to the largest
//! sampled deviation, `ε` being 1-Lipschitz. On a 100 x 40 mm wall that needs
//! 40 million samples for 0.01 mm. The two bounds here fall with the square
//! of the cell:
//!
//! **Cut away.** Over a cell the wall is bilinear in `(s, v)`, so it lies in
//! the hull of its four corners. The ball centres `c(t, h) = T(t) + h a(t)`
//! lie within `h (Ω Δt)²/8` of the bilinear interpolant of their four corners
//! (the tip is linear in `t`; `|a''| = Ω²`), and the radius is linear in `h`.
//! So for **any** unit vector `n`
//!
//! ```text
//! |X - c| - r >= n·(c - X) - r
//!             >= min over the corners (n·c_k - r_k) - max over the corners n·X_j
//!                - h_max (Ω Δt)²/8
//! ```
//!
//! which is a lower bound of the deviation over the whole cell. The direction
//! only decides how good it is: the wall's own normal, the direction from a
//! place of the cell to its deepest ball, and the way between the nearest
//! points of the two hulls are tried. The last is exact for a cylinder: the
//! least of `n·(c - X)` over two convex bodies is greatest along it, and is
//! their distance. So a cell is as good as its two hulls are thin: a bilinear
//! patch is within a quarter of `|X_00 - X_10 - X_01 + X_11|` of its corners'
//! hull's flat, and that is what is halved, not the longest side (a wall that
//! does not twist is one cell from foot to head).
//!
//! **Left.** Give the corners `X_k` of a wall cell a ball `c_k = T(t_k) +
//! h_k a(t_k)` each, all in one straight move. A point of the cell is
//! `Σ w_k X_k` with the bilinear weights. Compare it with the ball at
//! `t = Σ w_k t_k`, `h = Σ w_k h_k`, whose radius is `Σ w_k r_k`:
//!
//! ```text
//! Σ w_k h_k a(t_k) - h a(t) = a'(t) Σ w_k h_k (t_k - t) + O
//!   |Σ w_k h_k (t_k - t)| <= Δh Δt / 4      (a covariance: Grüss)
//!   |O| <= h_max Ω² Σ w_k (t_k - t)² / 2 <= h_max (Ω Δt)²/8   (Popoviciu)
//! ```
//!
//! so `ε <= max_k (|X_k - c_k| - r_k) + Ω Δh Δt/4 + h_max (Ω Δt)²/8`: a norm
//! is convex. That is the distance to the flank taken as endless. Where the
//! point is over the flank's own length it is the distance to the cutter:
//! its height up the axis is within
//! `h_max (Ω Δt)²/2 + Ω Δt ΔB/4 + (Ω Δt)³ B_max/6` of `Σ w_k H_k` (`H_k` the
//! corner's own height, `B_k` its part along the turn's direction), and a
//! point beyond an end by `o` is at most `o / cos γ` further off.
use super::{
    cross, dot,
    flank::{Body, cylindrical},
    lerp, norm, sub, unit,
};
use crate::{
    kinematics::{Pose, rotate, turn_between},
    motion::{AxisLaw, Vec3},
    stock::CancelSignal,
    thermal::bevel::apart_along,
};

/// Numeric safety: far above the rounding of the sums here at coordinates
/// within ±1e6 mm, far below any tolerance.
const ROUNDING_MM: f64 = 1e-9;
/// Cells looked at in one certificate. When they are used up the bounds
/// found so far stand: they are true, only wider.
const WORK: usize = 1 << 24;
/// A cell halved this often is at the rounding of its own corners.
const DEPTH: u32 = 48;

/// The wall between two neighbouring rulings: each point the straight
/// mixture of the points at one share of both.
#[derive(Clone, Copy, Debug)]
pub(super) struct Patch {
    pub foot: [Vec3; 2],
    pub head: [Vec3; 2],
    /// Out of the material.
    pub normal: Vec3,
    /// The shares of the rulings, from the foot, that are to be cut.
    pub band: [f64; 2],
    /// The shares of the way between the rulings that are to be cut: less
    /// than all of it where an inside corner keeps the cutter away.
    pub span: [f64; 2],
}
impl Patch {
    pub fn at(&self, s: f64, v: f64) -> Vec3 {
        lerp(
            lerp(self.foot[0], self.foot[1], s),
            lerp(self.head[0], self.head[1], s),
            v,
        )
    }
    fn width(&self) -> f64 {
        norm(sub(self.foot[1], self.foot[0])).max(norm(sub(self.head[1], self.head[0])))
    }
    fn height(&self) -> f64 {
        norm(sub(self.head[0], self.foot[0])).max(norm(sub(self.head[1], self.foot[1])))
    }
}

/// One straight move of the tip with the axis turning at a constant rate:
/// the law the move is planned, swept and proven with.
struct Step {
    tip: [Vec3; 2],
    start: Vec3,
    about: Vec3,
    angle: f64,
    middle: Pose,
    /// No point of the axis moves further than this from where it is in the
    /// middle of the move.
    travel: f64,
}
impl Step {
    fn axis(&self, t: f64) -> Vec3 {
        if self.angle == 0. {
            return self.start;
        }
        rotate(self.about, t * self.angle, self.start)
    }
    fn pose(&self, t: f64) -> Pose {
        Pose {
            tip: lerp(self.tip[0], self.tip[1], t),
            axis: self.axis(t),
        }
    }
}

/// A ball round every ball of some neighbouring moves.
struct Node {
    centre: Vec3,
    radius: f64,
    first: usize,
    children: Option<[usize; 2]>,
}

/// Which balls a distance is to.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Of {
    /// The whole cutting part.
    Whole,
    /// The flank, with what a point beyond its ends is further off.
    Flank,
}

/// The ball of the cutter nearest a point.
#[derive(Clone, Copy, Debug)]
pub(super) struct Near {
    pub step: usize,
    pub t: f64,
    pub height: f64,
    pub centre: Vec3,
    /// The distance to the ball: negative inside.
    pub gap: f64,
    /// The point's own height up the axis.
    up: f64,
    /// [`Self::gap`], and with [`Of::Flank`] the distance past its ends.
    pub score: f64,
}

/// A cutter's motion along a wall.
pub(super) struct Sweep<'a> {
    body: &'a Body,
    steps: Vec<Step>,
    nodes: Vec<Node>,
    root: usize,
    /// The highest ball centre over the tip.
    top: f64,
}

struct Cell {
    s: [f64; 2],
    v: [f64; 2],
    step: Option<usize>,
    depth: u32,
}
struct Pair {
    s: [f64; 2],
    v: [f64; 2],
    t: [f64; 2],
    h: [f64; 2],
    step: usize,
    chain: usize,
    depth: u32,
}

fn middle(a: [f64; 2]) -> f64 {
    (a[0] + a[1]) / 2.
}
fn halves(a: [f64; 2]) -> [[f64; 2]; 2] {
    let m = middle(a);
    [[a[0], m], [m, a[1]]]
}
fn corners(patch: &Patch, s: [f64; 2], v: [f64; 2]) -> [Vec3; 4] {
    [
        patch.at(s[0], v[0]),
        patch.at(s[1], v[0]),
        patch.at(s[0], v[1]),
        patch.at(s[1], v[1]),
    ]
}
fn spread(v: [f64; 4]) -> f64 {
    v.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - v.iter().copied().fold(f64::INFINITY, f64::min)
}
fn largest(v: [f64; 4]) -> f64 {
    v.iter().copied().fold(f64::NEG_INFINITY, f64::max)
}
fn least(v: [f64; 4]) -> f64 {
    v.iter().copied().fold(f64::INFINITY, f64::min)
}

impl<'a> Sweep<'a> {
    /// The motion through each run of poses in turn. Nothing joins one run
    /// to the next.
    pub fn new(body: &'a Body, runs: &[&[Pose]]) -> Result<Self, String> {
        let (mut top, mut bottom, mut radius) = (0f64, f64::INFINITY, 0f64);
        for chain in &body.chains {
            top = top.max(chain.h[1]);
            bottom = bottom.min(chain.h[0]);
            radius = radius.max(chain.r[0]).max(chain.r[1]);
        }
        let mut steps = vec![];
        for run in runs {
            for pair in run.windows(2) {
                let AxisLaw::Turn {
                    start,
                    about,
                    angle_rad,
                } = turn_between(pair[0].axis, pair[1].axis)?
                else {
                    return Err(
                        "a planned turn of the tool axis has a start and a direction".into(),
                    );
                };
                let mut step = Step {
                    tip: [pair[0].tip, pair[1].tip],
                    start,
                    about,
                    angle: angle_rad,
                    middle: pair[0],
                    travel: (norm(sub(pair[1].tip, pair[0].tip)) + top * angle_rad.abs()) / 2.,
                };
                step.middle = step.pose(0.5);
                steps.push(step);
            }
        }
        if steps.is_empty() {
            return Err("a wall is cut along at least two rulings".into());
        }
        let mut sweep = Self {
            body,
            steps,
            nodes: vec![],
            root: 0,
            top,
        };
        sweep.root = sweep.build(0, sweep.steps.len(), bottom, radius);
        Ok(sweep)
    }

    fn build(&mut self, first: usize, end: usize, bottom: f64, radius: f64) -> usize {
        let node = if end - first == 1 {
            let step = &self.steps[first];
            Node {
                centre: super::along(step.middle.tip, step.middle.axis, (bottom + self.top) / 2.),
                radius: (self.top - bottom) / 2. + step.travel + radius,
                first,
                children: None,
            }
        } else {
            let half = first + (end - first) / 2;
            let a = self.build(first, half, bottom, radius);
            let b = self.build(half, end, bottom, radius);
            let centre = lerp(self.nodes[a].centre, self.nodes[b].centre, 0.5);
            let reach = |n: &Node| norm(sub(n.centre, centre)) + n.radius;
            Node {
                centre,
                radius: reach(&self.nodes[a]).max(reach(&self.nodes[b])),
                first,
                children: Some([a, b]),
            }
        };
        self.nodes.push(node);
        self.nodes.len() - 1
    }

    fn measure(&self, of: Of, x: Vec3, step: usize, t: f64, pose: &Pose) -> Near {
        let (up, radial) = cylindrical(x, pose);
        let ball = |height: f64, radius: f64| {
            let off = up - height;
            (radial * radial + off * off).sqrt() - radius
        };
        let (height, gap, score) = match of {
            Of::Whole => {
                let mut best = (0., f64::INFINITY);
                for chain in &self.body.chains {
                    let height = chain.free_height(up, radial).clamp(chain.h[0], chain.h[1]);
                    let gap = ball(height, chain.radius(height));
                    if gap < best.1 {
                        best = (height, gap);
                    }
                }
                (best.0, best.1, best.1)
            }
            Of::Flank => {
                let flank = &self.body.flank;
                let height = flank.chain.free_height(up, radial);
                let gap = ball(height, flank.chain.radius(height));
                (height, gap, self.with_ends(gap, up, up))
            }
        };
        Near {
            step,
            t,
            height,
            centre: super::along(pose.tip, pose.axis, height),
            gap,
            up,
            score,
        }
    }
    /// The distance to the flank between its two ends, of a point `gap` from
    /// the endless one whose height up the axis is from `low` to `high`.
    fn with_ends(&self, gap: f64, low: f64, high: f64) -> f64 {
        let flank = &self.body.flank;
        // Outside the cone the nearest point of its flank is higher than the
        // point by `gap sin`; inside it the point's own height decides.
        let out = (flank.y[0] - low).max(high + gap.max(0.) * flank.sin - flank.y[1]);
        if out > 0. {
            gap.max(0.) + out / flank.cos
        } else {
            gap
        }
    }

    /// The nearest place of one move: a true distance to the cutter at some
    /// place of the move, so at worst larger than the least.
    fn on_step(&self, of: Of, x: Vec3, index: usize) -> Near {
        let step = &self.steps[index];
        let mut best = self.measure(of, x, index, 0.5, &step.middle);
        for t in [0., 1.] {
            let near = self.measure(of, x, index, t, &step.pose(t));
            if near.score < best.score {
                best = near;
            }
        }
        self.down(of, x, best)
    }
    /// From a place of a move down to the nearest one of that move that lies
    /// that way.
    fn down(&self, of: Of, x: Vec3, from: Near) -> Near {
        let index = from.step;
        let step = &self.steps[index];
        let (mut best, mut near) = (from, from);
        for _ in 0..8 {
            let d = sub(near.centre, x);
            let length = norm(d);
            if length < 1e-12 {
                break;
            }
            let axis = step.axis(near.t);
            let speed = super::along(
                sub(step.tip[1], step.tip[0]),
                cross(step.about, axis),
                near.height * step.angle,
            );
            let (toward, up) = (dot(speed, d) / length, dot(speed, axis));
            let across = dot(speed, speed) - toward * toward - up * up;
            if across <= 1e-18 {
                break;
            }
            let t = (near.t - toward * length / across).clamp(0., 1.);
            if (t - near.t).abs() < 1e-12 {
                break;
            }
            near = self.measure(of, x, index, t, &step.pose(t));
            if near.score < best.score {
                best = near;
            }
        }
        best
    }

    /// The nearest place of the whole motion, looked for from the move
    /// `hint` on.
    pub fn nearest(&self, of: Of, x: Vec3, hint: usize) -> Near {
        let mut best = self.on_step(of, x, hint.min(self.steps.len() - 1));
        let mut stack = vec![self.root];
        let far = |n: &Node| norm(sub(x, n.centre)) - n.radius;
        while let Some(index) = stack.pop() {
            let node = &self.nodes[index];
            if far(node) >= best.score {
                continue;
            }
            match node.children {
                Some([a, b]) => {
                    let near_first = far(&self.nodes[a]) <= far(&self.nodes[b]);
                    stack.extend(if near_first { [b, a] } else { [a, b] });
                }
                None => {
                    let step = &self.steps[node.first];
                    // The balls hold the flank, and none moves further than
                    // the move's travel from its middle.
                    let middle = self.measure(Of::Whole, x, node.first, 0.5, &step.middle);
                    if middle.gap - step.travel < best.score {
                        let near = self.on_step(of, x, node.first);
                        if near.score < best.score {
                            best = near;
                        }
                    }
                }
            }
        }
        best
    }

    /// Certified bounds of the deviation over `patches`: nothing is cut
    /// deeper than minus the first, nothing left higher than the second.
    /// `found`: deviations known to occur, which only make it quicker.
    pub fn certify(
        &self,
        patches: &[Patch],
        found: [f64; 2],
        resolution_mm: f64,
        cancel: &impl CancelSignal,
    ) -> Result<[f64; 2], String> {
        let over = self.deepest(patches, -found[0], resolution_mm, cancel)?;
        let left = self.left(patches, found[1], resolution_mm, &mut { WORK }, cancel)?;
        Ok([-over, left])
    }

    /// The most that is left standing on the bands of `patches`; `work`: the
    /// cells there are for it, and are left.
    fn left(
        &self,
        patches: &[Patch],
        mut found: f64,
        resolution: f64,
        work: &mut usize,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        let mut result = f64::NEG_INFINITY;
        let mut hint = 0;
        for patch in patches {
            if cancel.is_cancelled() {
                return Err("wall certificate cancelled".into());
            }
            if patch.span[1] <= patch.span[0] || patch.band[1] <= patch.band[0] {
                continue;
            }
            let mut stack = vec![Cell {
                s: patch.span,
                v: patch.band,
                step: None,
                depth: 0,
            }];
            while let Some(cell) = stack.pop() {
                *work = work.saturating_sub(1);
                let centre = patch.at(middle(cell.s), middle(cell.v));
                let near = self.nearest(Of::Flank, centre, cell.step.unwrap_or(hint));
                hint = near.step;
                found = found.max(near.score);
                // Where two places of the move are as near, the corners would
                // each be given another of them, and the bound would stay
                // however small the cell: they are first given the ball that
                // the middle of the cell has (any will do).
                let mut bound = self.left_bound(patch, &cell, &near, true);
                if bound > found + resolution {
                    bound = bound.min(self.left_bound(patch, &cell, &near, false));
                }
                if bound <= found + resolution || cell.depth >= DEPTH || *work == 0 {
                    result = result.max(bound);
                    continue;
                }
                let wide = patch.width() * (cell.s[1] - cell.s[0]);
                let high = patch.height() * (cell.v[1] - cell.v[0]);
                let depth = cell.depth + 1;
                let step = Some(near.step);
                if wide >= high {
                    let [a, b] = halves(cell.s);
                    stack.extend([b, a].map(|s| Cell {
                        s,
                        v: cell.v,
                        step,
                        depth,
                    }));
                } else {
                    let [a, b] = halves(cell.v);
                    stack.extend([b, a].map(|v| Cell {
                        s: cell.s,
                        v,
                        step,
                        depth,
                    }));
                }
            }
        }
        Ok(result + ROUNDING_MM)
    }

    fn left_bound(&self, patch: &Patch, cell: &Cell, middle: &Near, together: bool) -> f64 {
        let index = middle.step;
        let step = &self.steps[index];
        let points = corners(patch, cell.s, cell.v);
        let near = points.map(|x| {
            if together {
                let from = self.measure(Of::Flank, x, index, middle.t, &step.pose(middle.t));
                self.down(Of::Flank, x, from)
            } else {
                self.on_step(Of::Flank, x, index)
            }
        });
        let turn = step.angle.abs() * spread(near.map(|n| n.t));
        let high = near.iter().fold(0f64, |m, n| m.max(n.height.abs()));
        let gap = largest(near.map(|n| n.gap))
            + turn * spread(near.map(|n| n.height)) / 4.
            + high * turn * turn / 8.;
        // The height of a point of the cell up the axis there.
        let mut sideways = [0.; 4];
        for ((side, x), n) in sideways.iter_mut().zip(points).zip(&near) {
            let from_tip = sub(x, lerp(step.tip[0], step.tip[1], n.t));
            *side = dot(from_tip, cross(step.about, step.axis(n.t)));
        }
        let up = near.map(|n| n.up);
        let highest = up.iter().fold(0f64, |m, v| m.max(v.abs()));
        let most = sideways.iter().fold(0f64, |m, v| m.max(v.abs()));
        let slack = highest * turn * turn / 2.
            + turn * spread(sideways) / 4.
            + turn * turn * turn * most / 6.;
        self.with_ends(gap, least(up) - slack, largest(up) + slack)
    }

    /// The most that is cut away anywhere on `patches`, whole rulings.
    pub fn deepest(
        &self,
        patches: &[Patch],
        mut found: f64,
        resolution: f64,
        cancel: &impl CancelSignal,
    ) -> Result<f64, String> {
        let mut result = f64::NEG_INFINITY;
        let mut work = WORK;
        let mut nodes = vec![];
        let mut pairs: Vec<Pair> = vec![];
        for patch in patches {
            if cancel.is_cancelled() {
                return Err("wall certificate cancelled".into());
            }
            let centre = patch.at(0.5, 0.5);
            let radius = largest(corners(patch, [0., 1.], [0., 1.]).map(|x| norm(sub(x, centre))));
            nodes.push(self.root);
            while let Some(index) = nodes.pop() {
                let node = &self.nodes[index];
                let bound = radius + node.radius - norm(sub(centre, node.centre));
                if bound <= found + resolution {
                    result = result.max(bound);
                    continue;
                }
                if let Some(children) = node.children {
                    nodes.extend(children);
                    continue;
                }
                pairs.extend(self.body.chains.iter().enumerate().map(|(chain, c)| Pair {
                    s: [0., 1.],
                    v: [0., 1.],
                    t: [0., 1.],
                    h: c.h,
                    step: node.first,
                    chain,
                    depth: 0,
                }));
                while let Some(pair) = pairs.pop() {
                    work = work.saturating_sub(1);
                    let bound = self.cut_bound(patch, &pair, &mut found, resolution);
                    if bound <= found + resolution || pair.depth >= DEPTH || work == 0 {
                        result = result.max(bound);
                        continue;
                    }
                    self.split(patch, pair, &mut pairs);
                }
            }
        }
        Ok(result + ROUNDING_MM)
    }

    /// Halve a pair of cells where that tightens its bound most: across the
    /// one of its two patches that is further from flat, or, where both are
    /// flat enough, the longest of the four sides.
    fn split(&self, patch: &Patch, pair: Pair, pairs: &mut Vec<Pair>) {
        let step = &self.steps[pair.step];
        let of = |a: [f64; 2]| a[1] - a[0];
        let sides = [
            patch.width() * of(pair.s),
            patch.height() * of(pair.v),
            2. * step.travel * of(pair.t),
            of(pair.h),
        ];
        let twist = |p: [Vec3; 4]| {
            let off: Vec3 = std::array::from_fn(|i| p[0][i] - p[1][i] - p[2][i] + p[3][i]);
            norm(off) / 4.
        };
        let wall = twist(corners(patch, pair.s, pair.v));
        let (centres, bow) = self.centres(&pair);
        let motion = twist(centres);
        let longer = |a: usize, b: usize| if sides[a] >= sides[b] { a } else { b };
        let worst = wall.max(motion).max(bow);
        let which = if worst <= ROUNDING_MM {
            longer(longer(0, 1), longer(2, 3))
        } else if worst == wall {
            longer(0, 1)
        } else if worst == bow {
            2
        } else {
            longer(2, 3)
        };
        let depth = pair.depth + 1;
        let cut = |i: usize, a: [f64; 2], half: usize| {
            if i == which { halves(a)[half] } else { a }
        };
        pairs.extend([0, 1].map(|half| Pair {
            s: cut(0, pair.s, half),
            v: cut(1, pair.v, half),
            t: cut(2, pair.t, half),
            h: cut(3, pair.h, half),
            depth,
            ..pair
        }));
    }

    /// The ball centres at the corners of a stretch of the motion (the second
    /// index the height), and how far any between them is from the bilinear
    /// patch through those.
    fn centres(&self, pair: &Pair) -> ([Vec3; 4], f64) {
        let step = &self.steps[pair.step];
        let poses = pair.t.map(|t| step.pose(t));
        let centres = std::array::from_fn(|k| {
            let pose = &poses[k / 2];
            super::along(pose.tip, pose.axis, pair.h[k % 2])
        });
        let turn = step.angle * (pair.t[1] - pair.t[0]);
        (centres, pair.h[1] * turn * turn / 8.)
    }

    /// How deep the balls of a stretch of the motion can reach into a cell of
    /// the wall. `found` rises to the deepest that one of them is seen to.
    fn cut_bound(&self, patch: &Patch, pair: &Pair, found: &mut f64, resolution: f64) -> f64 {
        let step = &self.steps[pair.step];
        let chain = &self.body.chains[pair.chain];
        let wall = corners(patch, pair.s, pair.v);
        let (centres, bow) = self.centres(pair);
        let radii: [f64; 4] = std::array::from_fn(|k| chain.radius(pair.h[k % 2]));
        let bound = |n: Vec3| {
            let inner = least(std::array::from_fn(|k| dot(n, centres[k]) - radii[k]));
            largest(wall.map(|x| dot(n, x))) - inner + bow
        };
        let along_s = std::array::from_fn(|i| wall[1][i] + wall[3][i] - wall[0][i] - wall[2][i]);
        let along_v = std::array::from_fn(|i| wall[2][i] + wall[3][i] - wall[0][i] - wall[1][i]);
        let normal = unit(cross(along_s, along_v)).map_or(patch.normal, |n| {
            if dot(n, patch.normal) < 0. {
                n.map(|v| -v)
            } else {
                n
            }
        });
        // The nearest ball to the middle of the cell, in the middle of the
        // move, and to its corners at the move's ends: the deepest place of
        // two flat pieces is at a corner of theirs, or as deep in the middle.
        let mut deepest = (f64::NEG_INFINITY, [0.; 3]);
        let mut look = |x: Vec3, t: f64| {
            let pose = step.pose(t);
            let (up, radial) = cylindrical(x, &pose);
            let height = chain.free_height(up, radial).clamp(pair.h[0], pair.h[1]);
            let d = sub(super::along(pose.tip, pose.axis, height), x);
            let depth = chain.radius(height) - norm(d);
            if depth > deepest.0 {
                deepest = (depth, d);
            }
        };
        look(patch.at(middle(pair.s), middle(pair.v)), middle(pair.t));
        for x in wall {
            look(x, pair.t[0]);
            look(x, pair.t[1]);
        }
        *found = found.max(deepest.0);
        let mut most = bound(normal);
        if most > *found + resolution
            && let Some(n) = unit(deepest.1)
        {
            most = most.min(bound(n));
        }
        if most > *found + resolution
            && let Some(n) = unit(apart_along(&centres, &wall).2)
        {
            most = most.min(bound(n));
        }
        most
    }
}

#[cfg(test)]
mod tests {
    use super::{super::lay_within, *};
    use crate::{stock::NEVER, tool::Cutter};
    use serde_json::json;

    /// Round the nose of a thin blade: straight lines from its foot to its tip,
    /// which lean over by most of a right angle on the way round.
    #[rustfmt::skip]
    const NOSE: [[Vec3; 2]; 32] = [
        [[26.577, 27.679, -37.147], [30.436, 31.173, -30.631]],
        [[26.519, 25.716, -36.605], [30.964, 29.485, -29.920]],
        [[26.378, 23.785, -35.989], [31.440, 27.787, -29.178]],
        [[26.155, 21.891, -35.300], [31.860, 26.083, -28.401]],
        [[25.851, 20.044, -34.536], [32.223, 24.377, -27.591]],
        [[25.469, 18.250, -33.695], [32.528, 22.674, -26.744]],
        [[25.012, 16.516, -32.775], [32.772, 20.978, -25.861]],
        [[24.484, 14.851, -31.775], [32.956, 19.295, -24.939]],
        [[23.892, 13.261, -30.693], [33.080, 17.632, -23.977]],
        [[23.243, 11.754, -29.527], [33.145, 15.996, -22.975]],
        [[22.546, 10.336, -28.276], [33.153, 14.394, -21.931]],
        [[21.810, 9.012, -26.937], [33.108, 12.833, -20.846]],
        [[21.025, 7.780, -25.521], [33.012, 11.322, -19.717]],
        [[20.811, 7.481, -25.333], [33.024, 11.065, -19.579]],
        [[20.861, 7.157, -25.154], [33.095, 10.783, -19.536]],
        [[20.986, 6.807, -25.096], [33.211, 10.521, -19.597]],
        [[21.095, 6.461, -25.201], [33.357, 10.319, -19.750]],
        [[21.285, 6.207, -25.400], [33.513, 10.208, -19.972]],
        [[21.650, 6.125, -25.609], [33.656, 10.205, -20.228]],
        [[22.164, 6.242, -25.778], [33.765, 10.311, -20.479]],
        [[22.582, 6.485, -25.953], [33.823, 10.510, -20.686]],
        [[23.544, 7.854, -27.310], [33.984, 12.081, -21.806]],
        [[24.432, 9.319, -28.585], [34.090, 13.700, -22.879]],
        [[25.269, 10.887, -29.762], [34.139, 15.362, -23.906]],
        [[26.042, 12.550, -30.845], [34.127, 17.058, -24.890]],
        [[26.740, 14.298, -31.835], [34.052, 18.782, -25.832]],
        [[27.356, 16.122, -32.736], [33.912, 20.525, -26.732]],
        [[27.883, 18.013, -33.552], [33.709, 22.283, -27.594]],
        [[28.315, 19.959, -34.286], [33.440, 24.050, -28.417]],
        [[28.648, 21.951, -34.942], [33.109, 25.820, -29.204]],
        [[28.882, 23.979, -35.523], [32.717, 27.588, -29.956]],
        [[29.014, 26.032, -36.033], [32.265, 29.351, -30.674]],
    ];

    /// Rolling round a nose, the cutter is as near to a point of the wall at
    /// two places of one move. The certificate closes there too, in few cells.
    #[test]
    fn round_a_leaning_nose_the_certificate_closes() {
        let cutter: Cutter = serde_json::from_value(json!({
            "id": "c", "name": "ball", "shape": {"kind": "ball"}, "diameter_mm": 6., "cutting_length_mm": 19.,
            "overall_length_mm": 50., "shank_diameter_mm": 6., "flutes": 2, "center_cutting": true, "material": "carbide",
        }))
        .unwrap();
        let cutter = cutter.prepare().unwrap();
        let guide = |k: usize| json!({"kind": "points", "points_mm": NOSE.map(|r| r[k])});
        let op = serde_json::from_value(json!({
            "id": "s", "tool": "t", "side": "right", "end": {"at": "foot", "below_mm": 1.7}, "wall_tolerance_mm": 0.04,
            "walls": [{"kind": "guides", "foot": guide(0), "head": guide(1), "pairing": "segments"}],
            "direction": "climb", "lead_radius_mm": 1., "gouge_tolerance_mm": 0.02, "holder_clearance_mm": 0.3,
            "approach_mm": 3., "clearance_z_mm": 20., "feed_mm_min": 1000., "plunge_mm_min": 300., "spindle_rpm": 8000.,
            "work_offset": 1, "tool_number": 1, "length_register": 1, "coolant": "flood", "tolerance_mm": 1e-5,
        }))
        .unwrap();
        let body = Body::of(&cutter, 0.).unwrap();
        let laid = lay_within(&op, &cutter, &body, &NEVER).unwrap();
        let patches: Vec<Patch> = laid
            .rulings
            .windows(2)
            .map(|w| Patch {
                foot: [w[0][0], w[1][0]],
                head: [w[0][1], w[1][1]],
                normal: [0.; 3],
                band: [
                    laid.uncut_mm
                        / w.iter()
                            .map(|r| norm(sub(r[1], r[0])))
                            .fold(f64::INFINITY, f64::min),
                    1.,
                ],
                span: [0., 1.],
            })
            .collect();
        let sweep = Sweep::new(&body, &[&laid.tracks[0].poses]).unwrap();
        let mut work = WORK;
        let left = sweep
            .left(&patches, f64::NEG_INFINITY, 8e-4, &mut work, &NEVER)
            .unwrap();
        assert!(
            (left - laid.deviation[1]).abs() < 1e-3,
            "{left} {:?}",
            laid.deviation
        );
        // It ran out of all there are, 1 << 24, however long it was given.
        assert!(WORK - work < 1 << 20, "{} cells", WORK - work);
    }
}
