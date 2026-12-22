//! Bodies carried by rotary joints (#3; the mathematics is
//! `docs/multi-axis.md`, sections 2.2 and 5.8).
//!
//! Every body is placed in machine coordinates with every joint at zero, and
//! rides on its side's slides and on the first joints of that side counted
//! from the machine's base. A move is a box of parameters: one for a
//! coordinated move, one for each axis where the controller moves its axes
//! independently. Over a piece of that box Lemma 3 bounds how far any point
//! of a body is from where it is at the piece's middle; two convex solids
//! separated there by more than both can move are apart throughout the piece.
//! Otherwise the piece is halved. A pose at which two solids overlap is a
//! contact; a piece too small to halve again is undecided, never clear.
use super::geometry::{Budget, Pair, Shape, add, cross, dot, mul, point, sub};
use super::{Model, Mount, Placed, Prepared, assembly_shapes};
use crate::{
    dexel::DexelStock,
    kinematics::{Joints, PoseMove, PreparedKinematics, Side, rotate},
    motion::{AxisLaw, Curve, Motion, MoveKind, Vec3, WorkFrame},
    stock::{CancelSignal, Stock, SweepOptions},
    tool::PreparedAssembly,
    turning::stock::TurnStock,
};
use serde::Serialize;
use std::borrow::Cow;
use std::f64::consts::TAU;
use std::ops::Range;

/// Numeric safety: a linear joint that ends within this of where it starts
/// has not moved (decoded positions are rebuilt through two rotations).
pub(super) const STILL_MM: f64 = 1e-9;
/// Numeric safety: the same for a rotary joint, in radians.
pub(super) const STILL_RAD: f64 = 1e-12;
/// Numeric safety: what the two lines above hide, at the coordinates a
/// machine has. Far below any tolerance the model admits.
const HIDDEN_MM: f64 = 1e-8;
/// Numeric safety: two unit edges whose cross product is shorter than this
/// are parallel. The direction it leaves is rounding, so it separates
/// nothing; an overlap then has to be deeper than `PARALLEL_SHARE` of the
/// solids' size to be called one.
const PARALLEL: f64 = 1e-9;
const PARALLEL_SHARE: f64 = 1e-6;

pub(super) fn norm(v: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(v[0], v[1]), v[2])
}

/// A rigid map: where the unit vectors go, and the origin.
#[derive(Clone, Copy, Debug)]
pub(super) struct Rigid {
    pub turn: [Vec3; 3],
    pub shift: Vec3,
}
impl Rigid {
    pub fn identity() -> Self {
        Self::of(&WorkFrame::identity())
    }
    pub fn of(frame: &WorkFrame) -> Self {
        Self {
            turn: [frame.x, frame.y, frame.z],
            shift: frame.origin_mm,
        }
    }
    pub fn frame(&self) -> WorkFrame {
        let [x, y, z] = self.turn;
        WorkFrame {
            origin_mm: self.shift,
            x,
            y,
            z,
        }
    }
    pub fn direction(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.turn;
        std::array::from_fn(|i| x[i] * v[0] + y[i] * v[1] + z[i] * v[2])
    }
    pub fn point(&self, p: Vec3) -> Vec3 {
        add(self.shift, self.direction(p))
    }
    /// A direction taken back through the map.
    pub fn undo(&self, v: Vec3) -> Vec3 {
        self.turn.map(|a| dot(a, v))
    }
    /// This map after `inner`.
    pub fn after(&self, inner: &Self) -> Self {
        Self {
            turn: inner.turn.map(|v| self.direction(v)),
            shift: self.point(inner.shift),
        }
    }
    pub fn inverse(&self) -> Self {
        let turn = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| self.undo(e));
        let back = Self {
            turn,
            shift: [0.; 3],
        };
        Self {
            turn,
            shift: mul(back.direction(self.shift), -1.),
        }
    }
}

/// What carries a body: the slides of its side of the machine, then the
/// first `joints` rotary joints of that side counted from the base.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Carrier {
    pub side: Option<Side>,
    pub joints: usize,
}

/// A solid's enclosing ball, and the farthest any of its points is from each
/// rotary joint that carries it, at every angle of the joints beyond that
/// one: the `D` of Lemma 3, once for the whole program.
#[derive(Clone, Copy, Debug)]
pub(super) struct Measure {
    centre: Vec3,
    radius: f64,
    reach: [f64; 2],
}

#[derive(Clone, Debug)]
pub(super) struct Turn {
    pub word: String,
    side: Side,
    pub axis: Vec3,
    point: Vec3,
    pub travel: Option<[f64; 2]>,
    pub rate: f64,
}
impl Turn {
    pub fn distance(&self, p: Vec3) -> f64 {
        norm(cross(self.axis, sub(p, self.point)))
    }
    fn turned(&self, angle: f64, p: Vec3) -> Vec3 {
        add(self.point, rotate(self.axis, angle, sub(p, self.point)))
    }
}

/// How two points swing over a block, by (3.1)-(3.3).
struct Swing {
    ends: [Vec3; 2],
    /// Bounds of the speed and acceleration per unit of block parameter.
    speed: f64,
    bend: f64,
}

/// The machine's joints, and where the work and the tool sit on them. A
/// machine without rotary joints is one with none.
pub(super) struct Rig {
    pub turns: Vec<Turn>,
    /// How many of `turns` are on the work side (they come first).
    pub work: usize,
    /// Which linear joints move the work side and the head side slides.
    slides: [Vec3; 2],
    /// The work's coordinates in the machine's, at rotary zero.
    pub place: Rigid,
    gauge: Vec3,
    /// The tool's own coordinates (Z from tip to spindle) in the machine's.
    pub tool: Rigid,
    pub prepared: Option<PreparedKinematics>,
}
impl Rig {
    pub fn new(model: &Model) -> Result<Self, String> {
        let slides = [Mount::Table, Mount::Head].map(|m| model.coefficients(m));
        let Some(declared) = &model.kinematics else {
            return Ok(Self {
                turns: vec![],
                work: 0,
                slides,
                place: Rigid::of(&model.work_to_machine),
                gauge: [0.; 3],
                tool: Rigid::identity(),
                prepared: None,
            });
        };
        let prepared = declared.prepare()?;
        let unit = |v: Vec3| mul(v, 1. / norm(v));
        let turns: Vec<Turn> = declared
            .joints
            .iter()
            .map(|j| Turn {
                word: j.word.clone(),
                side: j.side,
                axis: unit(j.axis),
                point: j.point_mm,
                travel: j.travel_rad,
                rate: j.max_rate_rad_s,
            })
            .collect();
        Ok(Self {
            work: turns.iter().filter(|t| t.side == Side::Work).count(),
            turns,
            slides,
            place: Rigid::of(&declared.part_to_machine),
            gauge: declared.gauge_mm,
            tool: along(unit(declared.tool_axis)),
            prepared: Some(prepared),
        })
    }
    /// A head side joint more, which turns whatever [`Rig::spindle`] then
    /// carries: a turret, indexed about the unit vector `axis` through
    /// `point`. The solver of tool axes knows nothing of it, so it may be
    /// parallel to a joint of the work.
    pub fn with_turret(mut self, axis: Vec3, point: Vec3) -> Self {
        self.turns.push(Turn {
            word: "turret".into(),
            side: Side::Head,
            axis,
            point,
            travel: None,
            rate: f64::INFINITY,
        });
        self
    }
    pub fn mount(&self, mount: Mount) -> Carrier {
        let on = |side, joints| Carrier {
            side: Some(side),
            joints,
        };
        match mount {
            Mount::Fixed => Carrier {
                side: None,
                joints: 0,
            },
            Mount::Head => on(Side::Head, 0),
            Mount::Table => on(Side::Work, 0),
            Mount::Workpiece => on(Side::Work, self.work),
            Mount::Rotary { joint } if joint < self.work => on(Side::Work, joint + 1),
            Mount::Rotary { joint } => on(Side::Head, joint + 1 - self.work),
        }
    }
    /// The tool rides on the last head side joint.
    pub fn spindle(&self) -> Carrier {
        Carrier {
            side: Some(Side::Head),
            joints: self.turns.len() - self.work,
        }
    }
    /// The joints that carry `c`, the one nearest the base first.
    fn carrying(&self, c: Carrier) -> Range<usize> {
        match c.side {
            None => 0..0,
            Some(Side::Work) => 0..c.joints,
            Some(Side::Head) => self.work..self.work + c.joints,
        }
    }
    pub fn slide(&self, c: Carrier) -> Vec3 {
        match c.side {
            None => [0.; 3],
            Some(Side::Work) => self.slides[0],
            Some(Side::Head) => self.slides[1],
        }
    }
    /// Where the rotary joints alone take what `c` carries.
    pub fn turned(&self, c: Carrier, rotary: &[f64; 2]) -> Rigid {
        let mut out = Rigid::identity();
        for k in self.carrying(c).rev() {
            let t = &self.turns[k];
            out.turn = out.turn.map(|v| rotate(t.axis, rotary[k], v));
            out.shift = t.turned(rotary[k], out.shift);
        }
        out
    }
    /// Where every joint takes what `c` carries.
    fn pose(&self, c: Carrier, joints: &Joints) -> Rigid {
        let mut out = self.turned(c, &joints.rotary_rad);
        let slide = self.slide(c);
        out.shift = std::array::from_fn(|k| out.shift[k] + slide[k] * joints.linear_mm[k]);
        out
    }
    /// The tip in machine coordinates with every joint at zero, for a tool
    /// whose own coordinates are `tool` and whose gauge point is `offset`
    /// from the tip in them.
    pub fn tip_zero(&self, tool: &Rigid, offset: Vec3) -> Vec3 {
        sub(self.gauge, tool.direction(offset))
    }
    /// The linear joints as a rigid image of the work point, with the rotary
    /// joints held (2.4): the turned placement of `frame` (coordinates in
    /// the work's), and what is added to it.
    pub fn placement(&self, frame: &WorkFrame, rotary: &[f64; 2], tip: Vec3) -> (WorkFrame, Vec3) {
        let work = self.turned(self.mount(Mount::Workpiece), rotary);
        let placed = work.after(&self.place).after(&Rigid::of(frame));
        let tip = self.turned(self.spindle(), rotary).point(tip);
        (placed.frame(), mul(tip, -1.))
    }
    pub fn measure(&self, points: &[Vec3], c: Carrier) -> Measure {
        let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        for p in points {
            for k in 0..3 {
                bounds[0][k] = bounds[0][k].min(p[k]);
                bounds[1][k] = bounds[1][k].max(p[k]);
            }
        }
        let centre = mul(add(bounds[0], bounds[1]), 0.5);
        let mut m = Measure {
            centre,
            radius: 0.,
            reach: [0.; 2],
        };
        let on = self.carrying(c);
        for &p in points {
            m.radius = m.radius.max(norm(sub(p, centre)));
            let Some(inner) = on.clone().next_back() else {
                continue;
            };
            let t = &self.turns[inner];
            let out = t.distance(p);
            m.reach[inner] = m.reach[inner].max(out);
            if on.len() == 2 {
                // The inner joint takes the point round a circle: its centre
                // is on the inner axis, and no point of it is farther from
                // the outer axis than the centre by more than its radius.
                let foot = add(t.point, mul(t.axis, dot(t.axis, sub(p, t.point))));
                let outer = on.start;
                m.reach[outer] = m.reach[outer].max(self.turns[outer].distance(foot) + out);
            }
        }
        m
    }
    fn swing(&self, side: Side, rotary: &[[f64; 2]; 2], ends: [Vec3; 2], speed: f64) -> Swing {
        let on = match side {
            Side::Work => 0..self.work,
            Side::Head => self.work..self.turns.len(),
        };
        let mut s = Swing {
            ends,
            speed,
            bend: 0.,
        };
        for k in on.rev() {
            let t = &self.turns[k];
            let d = (rotary[1][k] - rotary[0][k]).abs();
            let reach = (t.distance(s.ends[0]) + t.distance(s.ends[1]) + s.speed) / 2.;
            s.bend += d * d * reach + 2. * d * s.speed;
            s.speed += d * reach;
            s.ends = [0, 1].map(|e| t.turned(rotary[e][k], s.ends[e]));
        }
        s
    }
    /// The linear joints of a controller that holds the tip to a straight
    /// line of the work while the rotary joints move linearly (4.1): their
    /// values at the two ends, and bounds of their speed and acceleration
    /// per unit of the block. `tips` are in the work's coordinates.
    pub fn tip_line(
        &self,
        tips: [Vec3; 2],
        rotary: &[[f64; 2]; 2],
        tip_zero: Vec3,
    ) -> ([Vec3; 2], f64, f64) {
        let placed = tips.map(|p| self.place.point(p));
        let chord = norm(sub(placed[1], placed[0]));
        let work = self.swing(Side::Work, rotary, placed, chord);
        let head = self.swing(Side::Head, rotary, [tip_zero; 2], 0.);
        (
            [0, 1].map(|e| sub(work.ends[e], head.ends[e])),
            work.speed + head.speed,
            work.bend + head.bend,
        )
    }
    /// Every joint at the share `s` of such a move.
    pub fn tip_line_at(
        &self,
        tips: &[Vec3; 2],
        rotary: &[[f64; 2]; 2],
        tip_zero: Vec3,
        s: f64,
    ) -> Joints {
        let part = |a: f64, b: f64| if s == 1. { b } else { a + s * (b - a) };
        let rotary_rad = std::array::from_fn(|k| part(rotary[0][k], rotary[1][k]));
        let tip = self.place.point(between(&tips[0], &tips[1], s));
        Joints {
            linear_mm: sub(
                self.turned(self.mount(Mount::Workpiece), &rotary_rad)
                    .point(tip),
                self.turned(self.spindle(), &rotary_rad).point(tip_zero),
            ),
            rotary_rad,
        }
    }
    /// The rotations that carry an error of the work frame and one of the
    /// gauge offset (in the tool's own coordinates) with the joints held.
    pub fn held(&self, tool: &Rigid, rotary: &[f64; 2]) -> [[Vec3; 3]; 2] {
        [
            self.turned(self.mount(Mount::Workpiece), rotary).turn,
            self.turned(self.spindle(), rotary).after(tool).turn,
        ]
    }
    /// The rotary joints by their words, for a person: `A 41.250°, C 0.000°`.
    pub fn angles(&self, rotary: &[f64; 2]) -> String {
        self.turns
            .iter()
            .zip(rotary)
            .map(|(t, v)| format!("{} {:.3}°", t.word, v.to_degrees()))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// The share `s` of the line from `a` to `b`, its end exact.
pub(super) fn between(a: &Vec3, b: &Vec3, s: f64) -> Vec3 {
    std::array::from_fn(|k| {
        if s == 1. {
            b[k]
        } else {
            a[k] + s * (b[k] - a[k])
        }
    })
}

/// Coordinates whose Z is the unit vector `z`. A tool is a body of
/// revolution, so which way its X points is not seen.
pub(super) fn along(z: Vec3) -> Rigid {
    if z == [0., 0., 1.] {
        return Rigid::identity();
    }
    let least = (0..3)
        .min_by(|&i, &j| z[i].abs().total_cmp(&z[j].abs()))
        .unwrap_or(0);
    let mut e = [0.; 3];
    e[least] = 1.;
    let x = cross(e, z);
    let x = mul(x, 1. / norm(x));
    Rigid {
        turn: [x, cross(z, x), z],
        shift: [0.; 3],
    }
}

/// The measures of a body's solids: the whole body first, then each solid.
pub(super) fn measures(rig: &Rig, shapes: &[Shape], c: Carrier) -> Vec<Measure> {
    let all: Vec<Vec3> = shapes
        .iter()
        .flat_map(|s| s.vertices.iter().copied())
        .collect();
    std::iter::once(rig.measure(&all, c))
        .chain(shapes.iter().map(|s| rig.measure(&s.vertices, c)))
        .collect()
}

/// The linear joints along a move that does not keep them linear.
pub(super) type Position<'a> = Box<dyn Fn(f64) -> Result<Vec3, String> + 'a>;

/// Every joint over one move: X, Y, Z, then the rotary joints, each linear in
/// the parameter it runs on.
pub(super) struct Track<'a> {
    from: [f64; 5],
    to: [f64; 5],
    on: [usize; 5],
    /// The parameters in use. One: the machine passes through every pose
    /// examined. More: it may.
    params: usize,
    /// Where the linear joints are not linear in the first parameter: their
    /// place, and a bound of their speed per unit of it.
    path: Option<(Position<'a>, f64)>,
}
impl<'a> Track<'a> {
    /// All joints linear together, or each on its own between its ends.
    pub fn joints(from: &Joints, to: &Joints, independent: bool) -> Self {
        let values = |j: &Joints| {
            let ([x, y, z], [a, b]) = (j.linear_mm, j.rotary_rad);
            [x, y, z, a, b]
        };
        let (from, mut to) = (values(from), values(to));
        let mut on = [0; 5];
        let mut moving = 0;
        for k in 0..5 {
            let still = if k < 3 { STILL_MM } else { STILL_RAD };
            if (to[k] - from[k]).abs() <= still {
                to[k] = from[k];
            } else {
                on[k] = if independent { moving } else { 0 };
                moving += 1;
            }
        }
        Self {
            from,
            to,
            on,
            params: if independent { moving } else { moving.min(1) },
            path: None,
        }
    }
    /// The rotary joints linear and the linear ones where `position` says.
    pub fn along(rotary: &[[f64; 2]; 2], position: Position<'a>, speed: f64) -> Self {
        let at = |rotary_rad| Joints {
            linear_mm: [0.; 3],
            rotary_rad,
        };
        let mut track = Self::joints(&at(rotary[0]), &at(rotary[1]), false);
        track.params = 1;
        track.path = Some((position, speed));
        track
    }
    /// The rotary joint `k` anywhere on its circle, whatever the others do.
    pub fn round(mut self, k: usize) -> Self {
        self.from[3 + k] = 0.;
        self.to[3 + k] = TAU;
        self.on[3 + k] = self.params;
        self.params += 1;
        self
    }
    /// The same move while the work side joints turn without stopping, as a
    /// lathe's spindle does while it turns.
    pub fn spinning(mut self, rig: &Rig) -> Self {
        for k in 0..rig.work {
            self.from[3 + k] = 0.;
            self.to[3 + k] = TAU;
            self.on[3 + k] = self.params;
            self.params += 1;
        }
        self
    }
    /// The machine passes through every pose examined.
    pub fn certain(&self) -> bool {
        self.params <= 1
    }
    fn change(&self, k: usize) -> f64 {
        self.to[k] - self.from[k]
    }
    fn at(&self, k: usize, share: f64) -> f64 {
        self.from[k] + share * self.change(k)
    }
}

/// A box of stock material, and a part of it that is certainly material.
#[derive(Clone, Copy)]
struct Cell {
    lo: Vec3,
    hi: Vec3,
    certain: Option<[Vec3; 2]>,
}
struct Node {
    cell: Cell,
    kids: Option<[usize; 2]>,
}
/// Boxes that enclose the stock, as a tree of enclosing boxes. Stock is only
/// ever removed, so a tree still encloses the stock of every later move.
pub(super) struct StockTree {
    nodes: Vec<Node>,
    root: Option<usize>,
}
impl StockTree {
    /// Tri-dexel stock: the Z rays' possible material, which encloses it
    /// alone, holes and undercuts left open.
    pub fn dexel(stock: &DexelStock, cancel: &impl CancelSignal) -> Result<Self, String> {
        let [nx, ny, _] = stock.grid().cells;
        Self::build(
            [nx, ny],
            &|i: usize, j: usize, out: &mut Vec<Cell>| {
                let ray = &stock.rays(2)[j * nx + i];
                let lo = [stock.cell_bound(0, i), stock.cell_bound(1, j)];
                let hi = [stock.cell_bound(0, i + 1), stock.cell_bound(1, j + 1)];
                for &[a, b] in ray.possible.as_slice() {
                    let certain = ray
                        .certain
                        .as_slice()
                        .iter()
                        .filter(|c| a <= c[0] && c[1] <= b)
                        .max_by(|p, q| (p[1] - p[0]).total_cmp(&(q[1] - q[0])));
                    out.push(Cell {
                        lo: [lo[0], lo[1], a],
                        hi: [hi[0], hi[1], b],
                        certain: certain.map(|c| [[lo[0], lo[1], c[0]], [hi[0], hi[1], c[1]]]),
                    });
                }
            },
            cancel,
        )
    }
    /// Height-field stock: each cell's column up to its upper bound.
    pub fn height(stock: &Stock, cancel: &impl CancelSignal) -> Result<Self, String> {
        let spec = stock.spec();
        let (nx, ny, _) = spec.grid()?;
        let widths = stock.cell_widths_mm();
        let edge = |k: usize, i: usize| {
            if i == [nx, ny][k] {
                spec.max_mm[k]
            } else {
                (spec.min_mm[k] + i as f64 * widths[k]).min(spec.max_mm[k])
            }
        };
        let bottom = spec.min_mm[2];
        Self::build(
            [nx, ny],
            &|i: usize, j: usize, out: &mut Vec<Cell>| {
                let h = stock.cells()[j * nx + i];
                if h.upper_mm <= bottom {
                    return;
                }
                let lo = [edge(0, i), edge(1, j), bottom];
                let [x, y] = [edge(0, i + 1), edge(1, j + 1)];
                out.push(Cell {
                    lo,
                    hi: [x, y, h.upper_mm],
                    certain: (h.lower_mm > bottom).then_some([lo, [x, y, h.lower_mm]]),
                });
            },
            cancel,
        )
    }
    /// Turning stock: a box round each bin, a bore counted as material.
    pub fn turn(stock: &TurnStock, cancel: &impl CancelSignal) -> Result<Self, String> {
        Self::build(
            [stock.cells().len(), 1],
            &|i: usize, _: usize, out: &mut Vec<Cell>| {
                let c = stock.cells()[i];
                let r = c.outer.upper_mm;
                if r > c.inner.lower_mm {
                    let [z0, z1] = stock.bin(i);
                    out.push(Cell {
                        lo: [-r, -r, z0],
                        hi: [r, r, z1],
                        certain: None,
                    });
                }
            },
            cancel,
        )
    }
    /// [`StockTree::turn`] nearer to round: the body in strips across Y, each
    /// as wide as the circle is in it.
    pub fn round(stock: &TurnStock, cancel: &impl CancelSignal) -> Result<Self, String> {
        const STRIPS: usize = 32;
        Self::build(
            [stock.cells().len(), STRIPS],
            &|i: usize, j: usize, out: &mut Vec<Cell>| {
                let c = stock.cells()[i];
                let r = c.outer.upper_mm;
                if r > c.inner.lower_mm {
                    let edge = |j: usize| r * (2. * j as f64 / STRIPS as f64 - 1.);
                    let (y0, y1) = (edge(j), edge(j + 1));
                    // STRIPS is even: no strip has the axis inside it.
                    let near = y0.abs().min(y1.abs());
                    let x = (r * r - near * near).max(0.).sqrt().next_up();
                    let [z0, z1] = stock.bin(i);
                    out.push(Cell {
                        lo: [-x, y0, z0],
                        hi: [x, y1, z1],
                        certain: None,
                    });
                }
            },
            cancel,
        )
    }
    fn build(
        cells: [usize; 2],
        of: &impl Fn(usize, usize, &mut Vec<Cell>),
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        crate::resources::check_memory(
            cells[0] as u128 * cells[1] as u128 * 2 * std::mem::size_of::<Node>() as u128,
            "machine stock enclosures",
        )?;
        let mut tree = Self {
            nodes: vec![],
            root: None,
        };
        if cells[0] > 0 && cells[1] > 0 {
            tree.root = tree.part([0, cells[0], 0, cells[1]], of, &mut vec![], cancel)?;
        }
        Ok(tree)
    }
    fn part(
        &mut self,
        rect: [usize; 4],
        of: &impl Fn(usize, usize, &mut Vec<Cell>),
        column: &mut Vec<Cell>,
        cancel: &impl CancelSignal,
    ) -> Result<Option<usize>, String> {
        let [x0, x1, y0, y1] = rect;
        if x1 - x0 == 1 && y1 - y0 == 1 {
            if cancel.is_cancelled() {
                return Err("machine crash check cancelled".into());
            }
            column.clear();
            of(x0, y0, column);
            let mut root = None;
            for &cell in column.iter() {
                self.nodes.push(Node { cell, kids: None });
                root = self.join(root, Some(self.nodes.len() - 1));
            }
            return Ok(root);
        }
        let [a, b] = if x1 - x0 >= y1 - y0 {
            let m = x0 + (x1 - x0) / 2;
            [[x0, m, y0, y1], [m, x1, y0, y1]]
        } else {
            let m = y0 + (y1 - y0) / 2;
            [[x0, x1, y0, m], [x0, x1, m, y1]]
        };
        let a = self.part(a, of, column, cancel)?;
        let b = self.part(b, of, column, cancel)?;
        Ok(self.join(a, b))
    }
    /// Two parts as one: one box where the two make one, which is what keeps
    /// uncut stock a handful of boxes.
    fn join(&mut self, a: Option<usize>, b: Option<usize>) -> Option<usize> {
        let (Some(i), Some(j)) = (a, b) else {
            return a.or(b);
        };
        let (p, q) = (self.nodes[i].cell, self.nodes[j].cell);
        let leaves = self.nodes[i].kids.is_none() && self.nodes[j].kids.is_none();
        if leaves
            && i + 2 == self.nodes.len()
            && j + 1 == self.nodes.len()
            && let Some(k) = (0..3).find(|&k| {
                p.hi[k] == q.lo[k]
                    && (0..3).all(|o| o == k || (p.lo[o] == q.lo[o] && p.hi[o] == q.hi[o]))
            })
        {
            // The certain parts join where they meet across the same face;
            // otherwise the one kept is still certain.
            let certain = match (p.certain, q.certain) {
                (Some(c), Some(d)) if c[1][k] == p.hi[k] && d[0][k] == q.lo[k] => {
                    let (mut lo, mut hi): (Vec3, Vec3) = (
                        std::array::from_fn(|o| c[0][o].max(d[0][o])),
                        std::array::from_fn(|o| c[1][o].min(d[1][o])),
                    );
                    (lo[k], hi[k]) = (c[0][k], d[1][k]);
                    if (0..3).all(|o| lo[o] < hi[o]) {
                        Some([lo, hi])
                    } else {
                        Some(c)
                    }
                }
                (c, d) => c.or(d),
            };
            self.nodes.pop();
            self.nodes[i].cell = Cell {
                lo: p.lo,
                hi: q.hi,
                certain,
            };
            return Some(i);
        }
        self.nodes.push(Node {
            cell: Cell {
                lo: std::array::from_fn(|k| p.lo[k].min(q.lo[k])),
                hi: std::array::from_fn(|k| p.hi[k].max(q.hi[k])),
                certain: None,
            },
            kids: Some([i, j]),
        });
        Some(self.nodes.len() - 1)
    }
}
pub(super) fn corners(lo: Vec3, hi: Vec3) -> [Vec3; 8] {
    std::array::from_fn(|i| std::array::from_fn(|k| if i & (1 << k) == 0 { lo[k] } else { hi[k] }))
}

/// What a body is examined against.
#[derive(Clone, Copy)]
pub(super) enum Target<'a> {
    Body(&'a Placed),
    Stock {
        tree: &'a StockTree,
        /// The stock's coordinates in the machine's, every joint at zero.
        place: Rigid,
        carrier: Carrier,
    },
}
impl Target<'_> {
    fn root(&self) -> Option<usize> {
        match self {
            Self::Body(_) => Some(0),
            Self::Stock { tree, .. } => tree.root,
        }
    }
    fn carrier(&self) -> Carrier {
        match self {
            Self::Body(b) => b.carrier,
            Self::Stock { carrier, .. } => *carrier,
        }
    }
    fn measure(&self, rig: &Rig, node: usize) -> Measure {
        match self {
            Self::Body(b) => b.measures[node],
            Self::Stock {
                tree,
                place,
                carrier,
            } => {
                let c = &tree.nodes[node].cell;
                rig.measure(&corners(c.lo, c.hi).map(|p| place.point(p)), *carrier)
            }
        }
    }
    fn solid(&self, node: usize) -> Cow<'_, Shape> {
        match self {
            Self::Body(b) => Cow::Borrowed(&b.shapes[node - 1]),
            Self::Stock { tree, place, .. } => {
                let c = &tree.nodes[node].cell;
                Cow::Owned(boxed(place, c.lo, c.hi))
            }
        }
    }
}
fn boxed(place: &Rigid, lo: Vec3, hi: Vec3) -> Shape {
    Shape {
        vertices: corners(lo, hi).map(|p| place.point(p)).to_vec(),
        normals: place.turn.to_vec(),
        edges: place.turn.to_vec(),
    }
}

/// Where two solids meet, or are not shown apart.
#[derive(Clone, Copy, Debug)]
pub(super) struct Meeting {
    /// They overlap at `joints`; otherwise they are only not shown apart.
    pub overlap: bool,
    /// They overlap in stock that is certainly there (always, for bodies).
    pub certain: bool,
    /// How far along the move. Where the axes move on their own: the
    /// largest share any of them has made.
    pub share: f64,
    pub joints: Joints,
    pub margin_mm: f64,
}

/// How far two bodies' relative place may be from nominal: the declared
/// calibration, and how a decoded path strays from its curve.
pub(super) struct Loose {
    /// Bounds of the work frame's error and of the gauge offset's, the
    /// second in the tool's own coordinates.
    work: [Vec3; 2],
    gauge: [Vec3; 2],
    /// The rotations that carry the two, where they are held.
    held: Option<[[Vec3; 3]; 2]>,
    /// What a linear interpolation between two calibrated ends adds. Zero
    /// where the controller keeps the tip on its line, or the joints that
    /// turn are not commanded at all.
    pub lag: f64,
    /// Bound of the decoded path's own error on each linear joint.
    path: Vec3,
    /// The joints are declared machine positions, not commanded work ones.
    absolute: bool,
}
/// The part a body plays in its own error.
#[derive(Clone, Copy)]
pub(super) struct Role {
    pub slide: Vec3,
    pub workpiece: bool,
    pub tip: bool,
}
impl Role {
    pub fn of(b: &Placed) -> Self {
        Self {
            slide: b.coefficients,
            workpiece: b.workpiece,
            tip: b.tip,
        }
    }
}
fn farthest(range: &[Vec3; 2]) -> f64 {
    norm(std::array::from_fn(|k| {
        range[0][k].abs().max(range[1][k].abs())
    }))
}
/// The interval of `turn` applied to anything in the box `range`.
pub(super) fn mapped(turn: &[Vec3; 3], range: &[Vec3; 2]) -> [Vec3; 2] {
    std::array::from_fn(|s| {
        std::array::from_fn(|k| {
            (0..3)
                .map(|j| turn[j][k] * range[if turn[j][k] >= 0. { s } else { 1 - s }][j])
                .sum()
        })
    })
}
impl Loose {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        rig: &Rig,
        tool: &Rigid,
        rotary: &[[f64; 2]; 2],
        work: [Vec3; 2],
        gauge: [Vec3; 2],
        path: Vec3,
        absolute: bool,
        independent: bool,
    ) -> Self {
        let held = (rotary[0] == rotary[1]).then(|| rig.held(tool, &rotary[0]));
        // The linear joints run between two ends each of which carries the
        // calibration error as the rotary joints turned it there; between
        // them the error is off that line by what (3.4) bounds, or anywhere
        // when the axes do not move together.
        let off = |joints: Range<usize>, size: f64| {
            let turn: f64 = joints.map(|k| (rotary[1][k] - rotary[0][k]).abs()).sum();
            size * if independent {
                2.
            } else {
                (turn * turn / 8.).min(2.)
            }
        };
        let lag = if absolute || held.is_some() {
            0.
        } else {
            off(0..rig.work, farthest(&work)) + off(rig.work..rig.turns.len(), farthest(&gauge))
        };
        Self {
            work,
            gauge,
            held,
            lag,
            path,
            absolute,
        }
    }
    /// The calibration error of commanded work coordinates on each axis,
    /// with the rotary joints held.
    pub fn position(work: &[Vec3; 2], gauge: &[Vec3; 2], held: &[[Vec3; 3]; 2]) -> [Vec3; 2] {
        let (w, g) = (mapped(&held[0], work), mapped(&held[1], gauge));
        [add(w[0], g[0]), add(w[1], g[1])]
    }
    /// The interval of `b`'s place relative to `a`'s about the nominal one.
    /// A commanded work position puts the axes at the calibration error of
    /// the work frame plus the gauge offset's; the work frame's error is
    /// also the workpiece's own, the gauge offset's the tip's.
    pub fn between(&self, a: Role, b: Role) -> [Vec3; 2] {
        let slide = sub(b.slide, a.slide);
        let w = f64::from(b.workpiece) - f64::from(a.workpiece);
        let tip = f64::from(b.tip) - f64::from(a.tip);
        let commanded = if self.absolute { [0.; 3] } else { slide };
        let work = commanded.map(|v| v + w);
        let gauge = commanded.map(|v| v - tip);
        let e: [Vec3; 2] = match &self.held {
            Some([turned, spindle]) => {
                let (p, q) = (mapped(turned, &self.work), mapped(spindle, &self.gauge));
                let scaled = |by: Vec3, r: &[Vec3; 2], s: usize, k: usize| {
                    by[k] * r[if by[k] >= 0. { s } else { 1 - s }][k]
                };
                std::array::from_fn(|s| {
                    std::array::from_fn(|k| scaled(work, &p, s, k) + scaled(gauge, &q, s, k))
                })
            }
            None => {
                let (p, q) = (farthest(&self.work), farthest(&self.gauge));
                let r: Vec3 = std::array::from_fn(|k| work[k].abs() * p + gauge[k].abs() * q);
                [r.map(|v| -v), r]
            }
        };
        let more: Vec3 = std::array::from_fn(|k| slide[k].abs() * (self.path[k] + self.lag));
        [sub(e[0], more), add(e[1], more)]
    }
}

/// The question of one pair over one move.
pub(super) struct Query<'a> {
    pub rig: &'a Rig,
    pub track: &'a Track<'a>,
    pub tolerance: f64,
    /// A piece in which the pair moves less than this is not halved again.
    pub resolution: f64,
}
/// The machine in the middle of a piece, and how far the piece reaches.
struct Spot {
    region: [[f64; 2]; 5],
    a: Rigid,
    b: Rigid,
    joints: Joints,
    share: f64,
    /// The relative travel of the slides to either end, by parameter.
    moves: [Vec3; 5],
    /// The same where it has no direction.
    wander: f64,
    /// Half of what each rotary joint turns in the piece.
    half: [f64; 2],
    guard: f64,
    scale: f64,
}
impl Spot {
    /// The least gap along the unit vector `n` that keeps the pair apart
    /// throughout, `turn` being what the joints move it.
    fn need(&self, n: Vec3, turn: f64) -> f64 {
        self.moves.iter().map(|m| dot(n, *m).abs()).sum::<f64>() + self.wander + turn + self.guard
    }
}
enum Apart {
    Yes,
    /// Not shown: the direction that came nearest, and how deep the two
    /// overlap along the least of the separating directions.
    No {
        along: Option<Vec3>,
        margin: f64,
    },
}
#[derive(Clone, Copy)]
struct Item {
    region: [[f64; 2]; 5],
    a: usize,
    b: usize,
    hint: Option<Vec3>,
}
fn span(shape: &Shape, pose: &Rigid, n: Vec3) -> [f64; 2] {
    let at = dot(n, pose.shift);
    shape.project(pose.undo(n)).map(|v| v + at)
}
/// Along the unit vector `n`: how far apart two solids are at least, whatever
/// `b`'s error within `error`, and how deep they overlap at least.
fn gap([a, b]: [&Shape; 2], s: &Spot, n: Vec3, error: [Vec3; 2]) -> [f64; 2] {
    let (p, q) = (span(a, &s.a, n), span(b, &s.b, n));
    let u = Pair::uncertainty(n, error);
    [
        (q[0] + u[0] - p[1]).max(p[0] - q[1] - u[1]),
        (q[1] + u[0] - p[0]).min(p[1] - q[0] - u[1]),
    ]
}
fn halves(region: &[[f64; 2]; 5], p: usize) -> [[[f64; 2]; 5]; 2] {
    let [lo, hi] = region[p];
    let mid = (lo + hi) / 2.;
    let (mut a, mut b) = (*region, *region);
    a[p] = [lo, mid];
    b[p] = [mid, hi];
    [a, b]
}
impl Query<'_> {
    /// Whether `a` and `b` meet over the move: None when they are proven
    /// apart throughout. The first contact, within the resolution, of a move
    /// that passes through every pose, and only one before the share
    /// `limit` of it. `error` is `b`'s place relative to `a`'s.
    pub fn meet<C: CancelSignal>(
        &self,
        a: &Placed,
        b: &Target<'_>,
        error: [Vec3; 2],
        limit: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<Option<Meeting>, String> {
        let Some(root) = b.root() else {
            return Ok(None);
        };
        let first = self.track.certain();
        let (on_a, on_b) = (self.rig.carrying(a.carrier), self.rig.carrying(b.carrier()));
        // A joint that carries both moves neither relative to the other.
        let only: [[bool; 2]; 2] = std::array::from_fn(|j| {
            let (p, q) = (on_a.contains(&j), on_b.contains(&j));
            [p && !q, q && !p]
        });
        let slide = if a.carrier.side == b.carrier().side {
            [0.; 3]
        } else {
            sub(self.rig.slide(b.carrier()), self.rig.slide(a.carrier))
        };
        let extent = {
            let (p, q) = (a.measures[0], b.measure(self.rig, root));
            norm(p.centre) + p.radius + norm(q.centre) + q.radius
        };
        let mut stack = vec![Item {
            region: [[0., 1.]; 5],
            a: 0,
            b: root,
            hint: None,
        }];
        let mut spot: Option<Spot> = None;
        let mut found: Option<Meeting> = None;
        let mut possible: Option<Meeting> = None;
        let mut floor = self.resolution;
        while let Some(item) = stack.pop() {
            work.tick()?;
            if first && found.map_or(limit, |m| m.share) <= item.region[0][0] {
                continue;
            }
            if spot.as_ref().is_none_or(|s| s.region != item.region) {
                spot = Some(self.spot(&item.region, a.carrier, b.carrier(), slide, extent)?);
            }
            let Some(s) = &spot else { continue };
            let (ma, mb) = (a.measures[item.a], b.measure(self.rig, item.b));
            let turn: [f64; 2] = std::array::from_fn(|j| {
                s.half[j]
                    * (f64::from(only[j][0]) * ma.reach[j] + f64::from(only[j][1]) * mb.reach[j])
            });
            let turns = turn[0] + turn[1];
            // The enclosing balls first.
            let between = sub(s.b.point(mb.centre), s.a.point(ma.centre));
            let away = norm(between);
            let mut hint = item.hint;
            if away > 0. {
                let n = mul(between, 1. / away);
                let gap = away - ma.radius - mb.radius + Pair::uncertainty(n, error)[0];
                if gap > s.need(n, turns) {
                    continue;
                }
                hint = hint.or(Some(n));
            }
            if item.a == 0 {
                stack.extend((1..a.measures.len()).map(|a| Item { a, hint, ..item }));
                continue;
            }
            let (reach, widest) = self.reach(s, turn);
            match b {
                Target::Body(body) if item.b == 0 => {
                    stack.extend((1..body.measures.len()).map(|b| Item { b, hint, ..item }));
                    continue;
                }
                Target::Stock { tree, place, .. } => {
                    if let Some(kids) = tree.nodes[item.b].kids {
                        let cell = tree.nodes[item.b].cell;
                        let pair = [&a.shapes[item.a - 1], &boxed(place, cell.lo, cell.hi)];
                        if self.boxes_apart(s, pair, error, turns, hint, work)? {
                            continue;
                        }
                        if reach > floor.max(mb.radius) {
                            let [p, q] = halves(&item.region, widest);
                            stack.extend([q, p].map(|region| Item {
                                region,
                                hint,
                                ..item
                            }));
                        } else {
                            stack.extend(kids.map(|b| Item { b, hint, ..item }));
                        }
                        continue;
                    }
                }
                Target::Body(_) => {}
            }
            let solid = &a.shapes[item.a - 1];
            let other = b.solid(item.b);
            let pair = [solid, other.as_ref()];
            let (along, margin) = match self.separate(s, pair, error, turns, hint, work)? {
                Apart::Yes => continue,
                Apart::No { along, margin } => (along, margin),
            };
            let [p, q] = halves(&item.region, widest);
            let next = |region| Item {
                region,
                hint: along,
                ..item
            };
            let meeting = |overlap, certain| Meeting {
                overlap,
                certain,
                share: s.share,
                joints: s.joints,
                margin_mm: margin.max(0.),
            };
            if margin > 0. {
                let certain = found.is_some_and(|m| m.certain)
                    || match b {
                        Target::Body(_) => true,
                        Target::Stock { tree, place, .. } => {
                            match tree.nodes[item.b].cell.certain {
                                None => false,
                                Some([lo, hi]) => {
                                    let sure = boxed(place, lo, hi);
                                    let pair = [solid, &sure];
                                    match self.separate(s, pair, error, turns, along, work)? {
                                        Apart::Yes => false,
                                        Apart::No { margin, .. } => margin > 0.,
                                    }
                                }
                            }
                        }
                    };
                if found.is_none_or(|m| s.share < m.share) {
                    found = Some(meeting(true, certain));
                } else if let Some(m) = &mut found {
                    m.certain = certain;
                }
                if !first {
                    break;
                }
                // Any earlier contact is before this pose.
                if reach > self.resolution {
                    stack.push(next(p));
                }
            } else if reach > floor {
                stack.push(next(q));
                stack.push(next(p));
            } else {
                if possible.is_none_or(|m| s.share < m.share) {
                    possible = Some(meeting(false, false));
                }
                // The pair is not clear whatever follows. What remains is
                // only searched for an overlap, ever more coarsely, so a
                // long graze does not spend the whole budget.
                if found.is_none() {
                    floor *= 2.;
                }
            }
        }
        Ok(found.or(possible))
    }

    fn spot(
        &self,
        region: &[[f64; 2]; 5],
        a: Carrier,
        b: Carrier,
        slide: Vec3,
        extent: f64,
    ) -> Result<Spot, String> {
        let t = self.track;
        let mid = region.map(|[lo, hi]| (lo + hi) / 2.);
        let half = region.map(|[lo, hi]| (hi - lo) / 2.);
        let share = (0..t.params).map(|p| mid[p]).fold(0., f64::max);
        let mut moves = [[0.; 3]; 5];
        let mut wander = 0.;
        let linear_mm = if let Some((position, speed)) = &t.path {
            wander = speed * half[0] * slide.iter().fold(0., |m, v| v.abs().max(m));
            position(mid[0])?
        } else {
            for (k, along) in slide.iter().enumerate() {
                let p = t.on[k];
                moves[p][k] += along * t.change(k) * half[p];
            }
            std::array::from_fn(|k| t.at(k, mid[t.on[k]]))
        };
        let joints = Joints {
            linear_mm,
            rotary_rad: std::array::from_fn(|j| t.at(3 + j, mid[t.on[3 + j]])),
        };
        let scale = 1. + extent + linear_mm.iter().map(|v| v.abs()).sum::<f64>();
        Ok(Spot {
            region: *region,
            a: self.rig.pose(a, &joints),
            b: self.rig.pose(b, &joints),
            joints,
            share,
            moves,
            wander,
            half: std::array::from_fn(|j| t.change(3 + j).abs() * half[t.on[3 + j]]),
            guard: self.tolerance + HIDDEN_MM + 4096. * f64::EPSILON * scale,
            scale,
        })
    }
    /// The farthest the pair moves from the middle of the piece, and the
    /// parameter that moves it most.
    fn reach(&self, s: &Spot, turn: [f64; 2]) -> (f64, usize) {
        let mut by = s.moves.map(norm);
        by[0] += s.wander;
        for (j, turn) in turn.iter().enumerate() {
            by[self.track.on[3 + j]] += turn;
        }
        let widest = (0..5).fold(0, |best, p| if by[p] > by[best] { p } else { best });
        (by.iter().sum(), widest)
    }
    /// A solid and an enclosing box of the tree, by a few directions only:
    /// not shown apart, the box is opened or the piece halved.
    fn boxes_apart<C: CancelSignal>(
        &self,
        s: &Spot,
        [a, b]: [&Shape; 2],
        error: [Vec3; 2],
        turn: f64,
        hint: Option<Vec3>,
        work: &mut Budget<'_, C>,
    ) -> Result<bool, String> {
        let faces = b.normals.iter().map(|n| s.b.direction(*n));
        for n in hint.into_iter().chain(faces) {
            work.tick()?;
            if gap([a, b], s, n, error)[0] > s.need(n, turn) {
                return Ok(true);
            }
        }
        Ok(false)
    }
    /// The separating directions of two convex solids: face normals and the
    /// cross products of their edges, each turned as its solid is.
    fn separate<C: CancelSignal>(
        &self,
        s: &Spot,
        [a, b]: [&Shape; 2],
        error: [Vec3; 2],
        turn: f64,
        hint: Option<Vec3>,
        work: &mut Budget<'_, C>,
    ) -> Result<Apart, String> {
        let mut best: Option<(f64, Vec3)> = None;
        let mut margin = f64::INFINITY;
        let mut parallel = false;
        let mut apart = |n: Vec3, work: &mut Budget<'_, C>| -> Result<bool, String> {
            work.tick()?;
            let [gap, deep] = gap([a, b], s, n, error);
            if gap > s.need(n, turn) {
                return Ok(true);
            }
            if best.is_none_or(|(g, _)| gap > g) {
                best = Some((gap, n));
            }
            margin = margin.min(deep);
            Ok(false)
        };
        if let Some(n) = hint
            && apart(n, work)?
        {
            return Ok(Apart::Yes);
        }
        for n in a
            .normals
            .iter()
            .map(|n| s.a.direction(*n))
            .chain(b.normals.iter().map(|n| s.b.direction(*n)))
        {
            if apart(n, work)? {
                return Ok(Apart::Yes);
            }
        }
        let across: Vec<Vec3> = b.edges.iter().map(|e| s.b.direction(*e)).collect();
        for e in &a.edges {
            let e = s.a.direction(*e);
            for f in &across {
                let n = cross(e, *f);
                let length = norm(n);
                if length < PARALLEL {
                    parallel |= length > 0.;
                } else if apart(mul(n, 1. / length), work)? {
                    return Ok(Apart::Yes);
                }
            }
        }
        let sure = s.guard
            + if parallel {
                PARALLEL_SHARE * s.scale
            } else {
                0.
            };
        Ok(Apart::No {
            along: best.map(|(_, n)| n),
            margin: margin - sure,
        })
    }
}

/// Two bodies that meet in a move of the joints.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct JointContact {
    /// Body names; `@tool` is the tool assembly and `@stock` the stock.
    pub first: String,
    pub second: String,
    /// How far along the move they first meet, 0 to 1, within the model's
    /// spatial resolution. Where the axes move independently: the largest
    /// share any axis has made at the pose found.
    pub at: f64,
    /// The rotary joints there, in their declared order.
    pub rotary_rad: [f64; 2],
}
/// What a move of the joints passes. Clear only when both `contact` and
/// `uncertain` are None.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct JointMoveReport {
    /// The enclosures of two bodies overlap: the declared solids, the tool as
    /// cylinders round its sections, the stock as the material it may have.
    pub contact: Option<JointContact>,
    /// Why the move is not shown clear although no overlap was found.
    pub uncertain: Option<String>,
    /// Separating directions tested, against `Options::max_axis_tests`.
    pub tests: usize,
}

impl Model {
    /// [`Prepared::check_joint_move`] of this model.
    #[allow(clippy::too_many_arguments)]
    pub fn check_joint_move(
        &self,
        from: &Joints,
        to: &Joints,
        gauge_length_mm: f64,
        tool: &PreparedAssembly,
        stock: Option<&DexelStock>,
        independent: bool,
        cancel: &impl CancelSignal,
    ) -> Result<JointMoveReport, String> {
        self.prepare(cancel)?.check_joint_move(
            from,
            to,
            gauge_length_mm,
            tool,
            stock,
            independent,
            cancel,
        )
    }
}
impl Prepared {
    /// Every pair of bodies, the tool assembly and the stock (in the part's
    /// coordinates) over one move of the joints, by Lemma 3: apart
    /// throughout, or the two that meet and where. The tool is also clear of
    /// the stock where the stock's own kernel shows it
    /// (`DexelStock::proves_clear_pose`). Pairs declared as allowed contacts
    /// are not examined. `independent`: the controller does not
    /// bring its axes in together, so each may be anywhere between its ends.
    #[allow(clippy::too_many_arguments)]
    pub fn check_joint_move<C: CancelSignal>(
        &self,
        from: &Joints,
        to: &Joints,
        gauge_length_mm: f64,
        tool: &PreparedAssembly,
        stock: Option<&DexelStock>,
        independent: bool,
        cancel: &C,
    ) -> Result<JointMoveReport, String> {
        let unused = |j: &Joints| (self.rig.turns.len()..2).any(|k| j.rotary_rad[k] != 0.);
        if [from, to].iter().any(|j| {
            !point(j.linear_mm) || !j.rotary_rad.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
        }) || !(gauge_length_mm.is_finite() && gauge_length_mm > 0. && gauge_length_mm <= 1e6)
        {
            return Err("a joint move needs finite joints and a positive gauge length".into());
        }
        if unused(from) || unused(to) {
            return Err(format!(
                "a joint move turns a rotary joint the machine model does not declare: it has {}",
                self.rig.turns.len()
            ));
        }
        let budget = self.model.options.max_axis_tests;
        let mut work = Budget {
            remaining: budget,
            cancel,
        };
        let mut report = JointMoveReport {
            contact: None,
            uncertain: None,
            tests: 0,
        };
        let result = self.joint_move(
            [from, to],
            gauge_length_mm,
            tool,
            stock,
            independent,
            &mut report,
            &mut work,
        );
        if let Err(e) = result {
            // Out of tests is an answer: not shown clear.
            if cancel.is_cancelled() || work.remaining > 0 {
                return Err(e);
            }
            report.uncertain = Some(e);
        }
        if report.contact.is_some() {
            report.uncertain = None;
        }
        report.tests = usize::try_from(budget - work.remaining).unwrap_or(usize::MAX);
        Ok(report)
    }
    #[allow(clippy::too_many_arguments)]
    fn joint_move<C: CancelSignal>(
        &self,
        [from, to]: [&Joints; 2],
        gauge_length_mm: f64,
        tool: &PreparedAssembly,
        stock: Option<&DexelStock>,
        independent: bool,
        report: &mut JointMoveReport,
        work: &mut Budget<'_, C>,
    ) -> Result<(), String> {
        let (rig, o) = (&self.rig, &self.model.options);
        let id = &tool.definition().id;
        let mut bodies = self.state(id)?;
        let tip = rig.tip_zero(&rig.tool, [0., 0., gauge_length_mm]);
        let shapes = assembly_shapes(tool, o.spatial_resolution_mm, work)?
            .iter()
            .map(|s| {
                s.transformed(
                    |p| add(tip, rig.tool.direction(p)),
                    |v| rig.tool.direction(v),
                )
            })
            .collect();
        bodies.push(self.tool_body(shapes));
        let gauge = self
            .model
            .tools
            .iter()
            .find(|t| t.tool == *id)
            .map_or([[0.; 3]; 2], |t| {
                [
                    [0., 0., (t.gauge_offset_min_mm[2] - gauge_length_mm).min(0.)],
                    [0., 0., (t.gauge_offset_max_mm[2] - gauge_length_mm).max(0.)],
                ]
            });
        let track = Track::joints(from, to, independent);
        let loose = Loose::new(
            rig,
            &rig.tool,
            &[from.rotary_rad, to.rotary_rad],
            [self.model.work_error_min_mm, self.model.work_error_max_mm],
            gauge,
            [0.; 3],
            false,
            !track.certain(),
        );
        let query = Query {
            rig,
            track: &track,
            tolerance: o.tolerance_mm,
            resolution: o.spatial_resolution_mm,
        };
        // The kernel that knows the cutter's profile first: a tool stands
        // nearer to stock than its enclosing cylinders do.
        let past = match (stock, &rig.prepared) {
            (Some(stock), Some(machine)) if track.certain() => {
                let motion = Motion {
                    id: 0,
                    operation: "joint-move".into(),
                    tool: id.clone(),
                    kind: MoveKind::Rapid,
                    curve: Curve::Line {
                        start: machine.forward(from, gauge_length_mm).tip,
                        end: machine.forward(to, gauge_length_mm).tip,
                    },
                    feed_mm_min: None,
                    axis: AxisLaw::Joints {
                        from_rad: from.rotary_rad,
                        to_rad: to.rotary_rad,
                    },
                };
                let place = WorkFrame::identity();
                let machine = Some((machine, gauge_length_mm));
                let pose = PoseMove::of(&motion, &place, o.tolerance_mm, machine)?;
                // Not shown (its own budget spent included): the enclosing
                // solids decide.
                stock
                    .proves_clear_pose(tool, &pose, SweepOptions::default(), work.cancel)
                    .unwrap_or(false)
            }
            _ => false,
        };
        let tree = stock
            .map(|s| StockTree::dexel(s, work.cancel))
            .transpose()?;
        let stock = tree.as_ref().map(|tree| Target::Stock {
            tree,
            place: rig.place,
            carrier: rig.mount(Mount::Workpiece),
        });
        let stock_role = Role {
            slide: rig.slide(rig.mount(Mount::Workpiece)),
            workpiece: true,
            tip: false,
        };
        for (i, a) in bodies.iter().enumerate() {
            let others = bodies[i + 1..]
                .iter()
                .map(|b| (b.id.as_str(), Role::of(b), Target::Body(b)));
            let stock = stock.map(|t| ("@stock", stock_role, t));
            for (name, role, target) in others.chain(stock) {
                if self.allows(&a.id, name) || past && a.id == "@tool" && name == "@stock" {
                    continue;
                }
                let limit = report.contact.as_ref().map_or(f64::INFINITY, |c| c.at);
                let error = loose.between(Role::of(a), role);
                let Some(m) = query.meet(a, &target, error, limit, work)? else {
                    continue;
                };
                if m.overlap {
                    if report.contact.as_ref().is_none_or(|c| m.share < c.at) {
                        report.contact = Some(JointContact {
                            first: a.id.clone(),
                            second: name.to_string(),
                            at: m.share,
                            rotary_rad: m.joints.rotary_rad,
                        });
                    }
                    if !track.certain() {
                        return Ok(());
                    }
                } else if report.uncertain.is_none() {
                    report.uncertain = Some(format!(
                        "{} and {name} are not shown apart near {}: they pass closer than the model can decide ({} mm)",
                        a.id,
                        place_of(rig, &m.joints),
                        o.spatial_resolution_mm
                    ));
                }
            }
        }
        Ok(())
    }
}
/// A machine position for a person.
pub(super) fn place_of(rig: &Rig, joints: &Joints) -> String {
    let [x, y, z] = joints.linear_mm;
    let linear = format!("X {x:.3} Y {y:.3} Z {z:.3}");
    if rig.turns.is_empty() {
        linear
    } else {
        format!("{linear}, {}", rig.angles(&joints.rotary_rad))
    }
}
