//! Radial walls (`docs/multi-axis.md` 7.3, 8.6): one pass at full depth with
//! the cutter's axis parallel to the wall's radius at each place and its side
//! on that radius. The machine stands off centre by what the wall's direction
//! asks for.
//!
//! A wall higher than the flutes is cut in levels (`lifts`): the same pass
//! with the cutter drawn out along itself, from the wall's head down. It then
//! takes a part of what the pass at full depth takes with longer flutes, so it
//! comes no nearer to any wall, and all levels together take the same.
//!
//! The outline is taken as straight edges in the plane at the middle radius
//! of the wall (its arcs as chords). Along one edge the wall is a screw
//! surface: every ruling is the first one carried along and round by equal
//! shares, and so is the cutter that stands on it. The cutter's place is
//! therefore straight in the joints from one end of the edge to the other,
//! and the pass is off the wall by the same amount all along. Round an
//! outside corner the ruling stays and the cutter rolls about it: no error
//! at all.
//!
//! At an inside corner the place beside the one wall and the place beside the
//! other are two: the cutter is parallel to a radius of each. The pass along
//! each wall stops where the cutter comes to the other, and from there it
//! turns to the other wall's radius touching both. For a wall round the bar
//! and one along it, `d` short of that one's radius, that is where the foot
//! `r tan(d) + side = R`: not a straight move of the joints but the outside
//! of a curve, whose chord goes into the wall. So the way there is halved,
//! and each place on it moved to touch the walls, until every piece is clear
//! of them and beside them. What stays in the corner is the cutter's own
//! radius, and is told.
//!
//! A wall may be too short to be run beside, parallel to its own radii, for
//! the walls next to it are in the way. It is cut all the same while the
//! cutter turns from the one of them to the other, leaning on it: turned back
//! or on from the wall's own radius the cutter's end clears the others' feet.
//! Where it still does not come to the wall all the way, it goes over the
//! stretch once more with its end so much higher that it does. What stays then
//! is measured and told (`left`).
use super::{
    Walls, WrapOperation, WrapWork, chords,
    left::{self, WallStock},
    refuse, scaled_region,
};
use crate::{
    Point,
    motion::{MoveKind, Vec3},
    multiaxis::swarf::{SwarfFit, SwarfOptions, place_on_rulings},
    planar::{ConstructionOptions, PlanarRegion},
    pocket::Stroke,
    rotary::{Station, Writer},
    stock::CancelSignal,
    tool::{CutterShape, PreparedCutter},
};
use std::f64::consts::FRAC_PI_2;

/// The wall in the plane of its middle radius.
pub(super) struct Wall {
    /// The drawing there: y is arc length at `middle`.
    region: PlanarRegion,
    /// The wall's foot and head.
    pub r: [f64; 2],
    pub middle: f64,
    pub radius: f64,
    pub allowance: f64,
    /// Error of the outline's chords.
    pub chord: f64,
}
fn wall(op: &WrapOperation, cutter: &PreparedCutter) -> Result<Wall, String> {
    let (region, allowance) = match &*op.work {
        WrapWork::Contour(p) => (&p.region, p.radial_allowance_mm),
        work => match work.pocket() {
            Some(p) => (&p.region, p.radial_allowance_mm),
            None => {
                return refuse(
                    &op.id,
                    "radial walls are finished for a Pocket, an AdaptivePocket or a Contour; a chamfer, a V-carve and a trace have no such wall".into(),
                );
            }
        },
    };
    let floor = op.radius_mm + op.work.floor().unwrap_or(0.);
    let head = op.radius_mm + op.work.top(op.stock_radius_mm - op.radius_mm);
    let definition = cutter.definition();
    if !matches!(definition.shape, CutterShape::Flat) {
        return refuse(&op.id, "radial walls need a flat end mill".into());
    }
    let middle = (floor + head) / 2.;
    let chord = super::WrapPlan::share(op);
    Ok(Wall {
        region: scaled_region(region, middle / op.radius_mm, chord),
        r: [floor, head],
        middle,
        radius: definition.diameter_mm / 2.,
        allowance,
        chord,
    })
}
/// How deep a cutter whose centre runs `gap` from an edge of direction
/// `along` cuts into it at `r`, held on its rulings at `middle` (the least
/// distance of the ruling's point at `r` from the cutter's axis over the
/// pass, less than `gap`).
///
/// With the ruling at the origin the cutter that stands a way `s` further on
/// has its axis `along.x s - gap along.y` along from the point and
/// `gap along.x + r sin(along.y s / middle)` beside it.
fn overcut(along: Point, gap: f64, r: f64, middle: f64) -> f64 {
    let off = |s: f64| {
        metallic::hypot(
            along[0] * s - gap * along[1],
            gap * along[0] + r * metallic::sin(along[1] * s / middle),
        )
    };
    let (mut a, mut b) = (-gap, gap);
    for _ in 0..80 {
        let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
        if off(m) <= off(n) {
            b = n;
        } else {
            a = m;
        }
    }
    (gap - off((a + b) / 2.)).max(0.)
}
fn direction(a: Point, b: Point) -> Option<(Point, f64)> {
    let d = [b[0] - a[0], b[1] - a[1]];
    let n = metallic::hypot(d[0], d[1]);
    (n > 1e-9).then(|| (d.map(|v| v / n), n))
}

/// The most the pass is off the drawn walls, either way, refused above the
/// stated tolerance. The deepest cut into the edge that turns most is
/// certified by the swarf placement; the pass then stands off by half of it,
/// which leaves as much in the middle as it takes at the ends (8.6).
pub(super) fn deviation(op: &WrapOperation, cutter: &PreparedCutter) -> Result<f64, String> {
    let Walls::Radial {
        tolerance_mm,
        lead_mm,
    } = op.walls
    else {
        return Ok(0.);
    };
    let w = wall(op, cutter)?;
    if !(tolerance_mm.is_finite() && tolerance_mm > 0. && tolerance_mm <= 1.) {
        return refuse(
            &op.id,
            format!("the radial walls' tolerance_mm {tolerance_mm} must be within 0..1"),
        );
    }
    if !(lead_mm.is_finite() && lead_mm > op.tolerance_mm && lead_mm <= 4. * w.radius) {
        return refuse(
            &op.id,
            format!(
                "the radial walls' lead_mm {lead_mm} must be above the tolerance and at most two cutter diameters"
            ),
        );
    }
    let gap = w.radius + w.allowance;
    let mut worst: Option<(f64, Point, f64)> = None;
    for s in outline(&w.region) {
        if let Some((along, length)) = direction(s.a, s.b) {
            let deep =
                w.r.map(|r| overcut(along, gap, r, w.middle))
                    .into_iter()
                    .fold(0., f64::max);
            if worst.is_none_or(|(d, _, _)| deep > d) {
                worst = Some((deep, along, length));
            }
        }
    }
    let Some((deep, along, length)) = worst else {
        return refuse(&op.id, "the work has no wall".into());
    };
    // Walls along and round the axis do not turn as they go.
    if deep <= 1e-9 {
        return Ok(0.);
    }
    let axis = op
        .axis
        .prepare()
        .map_err(|e| format!("wrap {}: {e}", op.id))?;
    let turn = along[1] * length / w.middle;
    let count = (w.r[1] * turn * turn / (8. * w.chord))
        .sqrt()
        .max(turn.abs() / FRAC_PI_2)
        .ceil()
        .max(1.) as usize;
    let mut rulings: Vec<(Vec3, Vec3)> = vec![];
    let mut outward: Vec<Vec3> = vec![];
    for k in 0..=count {
        let s = k as f64 / count as f64;
        let (x, t) = (along[0] * length * s, turn * s);
        let at = |r: f64| axis.tip(&Station::on_centre(x, t, r));
        rulings.push((at(w.r[0]), at(w.r[1])));
        // The open side to the left of the edge: along the axis and round.
        let (e, round) = (axis.direction(), axis.round(t));
        outward.push(std::array::from_fn(|i| {
            -along[1] * e[i] + along[0] * round[i]
        }));
    }
    // Cut in levels, a wall is what a cutter as long as it is high makes.
    let mut whole = cutter.definition().clone();
    let more = w.r[1] - w.r[0] - whole.cutting_length_mm;
    let whole = if more > 0. {
        whole.cutting_length_mm += more;
        whole.overall_length_mm += more;
        &whole
            .prepare()
            .map_err(|e| format!("wrap {}: radial walls: {e}", op.id))?
    } else {
        cutter
    };
    // The chords between the rulings are off the wall by the chord error.
    let placed = place_on_rulings(
        &rulings,
        &outward,
        whole,
        &SwarfOptions {
            fit: SwarfFit::Middle,
            tolerance_mm: 2. * tolerance_mm + 2. * w.chord,
            allowance_mm: w.allowance,
            ..Default::default()
        },
    )
    .map_err(|e| {
        format!(
            "wrap {}: radial walls: {e}. A wall that runs slantwise round the axis twists; it takes a smaller cutter, or parallel walls",
            op.id
        )
    })?;
    let half = (-placed.deviation_mm[0]).max(deep) / 2.;
    if half > tolerance_mm {
        return refuse(
            &op.id,
            format!(
                "a wall that runs slantwise round the axis twists, and this cutter's side is {half:.4} mm off it at best, above the {tolerance_mm} mm allowed; use a smaller cutter, or parallel walls"
            ),
        );
    }
    Ok(half)
}

fn outline(region: &PlanarRegion) -> Vec<Stroke> {
    region
        .components
        .iter()
        .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        .flat_map(Stroke::from_boundary)
        .collect()
}

/// A stretch of the pass: the cutter's place along it, and what of it is left
/// after its ends were drawn back from the other walls.
struct Leg {
    from: Station,
    to: Station,
    span: [f64; 2],
    /// Along an edge (not round a corner).
    edge: bool,
    /// The unit direction off the wall, along the axis and round.
    off: Point,
    /// The edge.
    wall: Option<Stroke>,
    /// Other walls leave no place to run beside this one.
    hidden: bool,
}
impl Leg {
    fn at(&self, s: f64) -> Station {
        self.from.toward(&self.to, s)
    }
}

/// The pass round one ring of walls, at full depth.
pub(super) struct Pass {
    /// Beside the wall, where it is entered and left.
    pub lead: Station,
    /// On the wall, where it starts and ends.
    pub start: Station,
    /// The places it goes through from there, each a straight joint move from
    /// the one before, the start again last.
    pub round: Vec<Station>,
    /// The centre line in the plane of the middle radius, `gap` off the walls.
    pub ring: Vec<Stroke>,
    pub gap: f64,
}

/// How deep the cutter may be in the drawn walls.
struct Depth {
    /// What the pass is off by along a wall that twists (8.6).
    own: f64,
    /// Where it is stopped at another wall or moved off one,
    aim: f64,
    /// and what the straight way between two such places may be in.
    most: f64,
}

/// What the pass leaves on the walls.
pub(super) struct Left {
    /// In the corners, and round inside arcs.
    pub corners: f64,
    pub arcs: f64,
    /// On a straight wall between its corners, where that is more than the
    /// walls' stated deviation and the path's error.
    pub wall: Option<WallStock>,
}
/// The pass, written, and what it leaves.
pub(super) fn cut(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    writer: &mut Writer,
    clear: f64,
    cancel: &impl CancelSignal,
) -> Result<Left, String> {
    let feed = Some(op.work.common().feed);
    let plunge = Some(op.work.common().plunge);
    let passes = passes(op, cutter, cancel)?;
    let w = wall(op, cutter)?;
    let allowed = match op.walls {
        Walls::Radial { tolerance_mm, .. } => tolerance_mm,
        _ => 0.,
    };
    let corners = left::in_corners(op, &w, &passes, allowed);
    let stated = deviation(op, cutter)?.max(corners.arcs) + op.tolerance_mm;
    // The path between the places is chords within a quarter of the tolerance.
    let slack = op.tolerance_mm / 4.;
    let left = Left {
        corners: corners.corners,
        arcs: corners.arcs,
        wall: left::on_walls(op, &w, &passes, stated, slack)
            .into_iter()
            .chain(corners.bends.filter(|b| b.stock_mm > stated))
            .max_by(|a, b| a.stock_mm.total_cmp(&b.stock_mm)),
    };
    let lifts = lifts(op, &w, cutter);
    for pass in passes {
        if writer.at.r < clear {
            writer.radial(clear, MoveKind::Rapid, None)?;
        }
        writer.rapid(Station {
            r: clear,
            ..pass.lead
        })?;
        for lift in &lifts {
            let up = |s: Station| Station { r: s.r + lift, ..s };
            writer.go(up(pass.lead), MoveKind::Plunge, plunge)?;
            writer.go(up(pass.start), MoveKind::Lead, feed)?;
            for place in &pass.round {
                writer.go(up(*place), MoveKind::Cut, feed)?;
            }
            writer.go(up(pass.lead), MoveKind::Lead, feed)?;
        }
        writer.radial(clear, MoveKind::Retract, feed)?;
    }
    Ok(left)
}
/// How far over the wall's foot each pass round it runs, from the first to the
/// last, which is at the foot: one alone where the flutes are as long as the
/// wall is high, otherwise equal levels no deeper than the work's own.
fn lifts(op: &WrapOperation, w: &Wall, cutter: &PreparedCutter) -> Vec<f64> {
    let height = w.r[1] - w.r[0];
    let flutes = cutter.definition().cutting_length_mm;
    if height <= flutes {
        return vec![0.];
    }
    let most = op.work.stepdown().map_or(flutes, |s| s.min(flutes));
    let levels = (height / most).ceil().max(1.) as u32;
    (0..levels)
        .rev()
        .map(|k| height * f64::from(k) / f64::from(levels))
        .collect()
}
/// The passes round every ring of the work's walls; none for parallel ones.
pub(super) fn passes(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    cancel: &impl CancelSignal,
) -> Result<Vec<Pass>, String> {
    let Walls::Radial {
        tolerance_mm,
        lead_mm,
    } = op.walls
    else {
        return Ok(vec![]);
    };
    let half = deviation(op, cutter)?;
    let w = wall(op, cutter)?;
    let edges = outline(&w.region);
    let options = ConstructionOptions {
        tolerance_mm: (w.chord / 4.).clamp(1e-7, 0.01),
    };
    let source = w
        .region
        .prepare(options)
        .map_err(|e| format!("wrap {}: {e}", op.id))?;
    // The cutter's centre in the plane of the middle radius, off the outline
    // by its radius, the allowance and the balance.
    let gap = w.radius + w.allowance + half;
    let loops: Vec<Vec<Stroke>> = match &*op.work {
        WrapWork::Contour(p) => crate::profiles::offset_profiles(
            &source,
            gap,
            p.boundaries,
            p.reverse,
            options,
            cancel,
        )?
        .loops
        .into_iter()
        .map(|l| l.strokes)
        .collect(),
        work => {
            let back = work
                .pocket()
                .is_some_and(|p| p.boundary_clockwise == Some(true));
            let centres = source.offset_prepared(gap)?;
            centres
                .region()
                .definition()
                .components
                .iter()
                .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
                .map(|b| {
                    let mut l = Stroke::from_boundary(b);
                    if back {
                        l = l.into_iter().rev().map(Stroke::reversed).collect();
                    }
                    l
                })
                .collect()
        }
    };
    if loops.is_empty() {
        return refuse(
            &op.id,
            "the cutter fits nowhere beside the walls; use a smaller one".into(),
        );
    }
    // Into a wall, or what is to stay on it, by no more than its own twist
    // gives, and the path's error.
    let depth = Depth {
        own: half,
        aim: half + op.tolerance_mm / 4.,
        most: half + op.tolerance_mm / 2.,
    };
    let way = Way {
        op,
        edges: &edges,
        w: &w,
        depth,
        allowed: tolerance_mm,
    };
    let mut out = vec![];
    for ring in &loops {
        if cancel.is_cancelled() {
            return Err("radial walls cancelled".into());
        }
        let side = side_of(ring, &edges, gap);
        let mut legs = legs(ring, side, gap, &w, &edges);
        for leg in legs.iter_mut().filter(|l| l.edge) {
            way.draw_back(leg)?;
        }
        // Entered in the middle of the longest straight stretch.
        let first = legs
            .iter()
            .enumerate()
            .filter(|(_, l)| l.edge)
            .max_by(|a, b| {
                let long = |l: &Leg| {
                    (l.span[1] - l.span[0])
                        * metallic::hypot(l.to.x - l.from.x, w.middle * (l.to.turn - l.from.turn))
                };
                // The first of equals.
                long(a.1).total_cmp(&long(b.1)).then(b.0.cmp(&a.0))
            })
            .map(|(k, _)| k);
        let Some(first) = first else {
            return refuse(&op.id, "a wall has no straight stretch to enter on".into());
        };
        legs.rotate_left(first);
        let start = legs[0].at((legs[0].span[0] + legs[0].span[1]) / 2.);
        // Out from the wall: along the axis and beside the radius, the way
        // the cutter stands off it.
        let off = legs[0].off;
        let lead = Station {
            x: start.x + lead_mm * off[0],
            side: start.side + lead_mm * off[1],
            ..start
        };
        if way.contact(&lead).deep > 0. {
            return refuse(
                &op.id,
                format!(
                    "the radial wall pass has no room to enter {lead_mm} mm from the wall at x {:.4}; use a shorter lead_mm",
                    lead.x
                ),
            );
        }
        let mut round = vec![legs[0].at(legs[0].span[1])];
        for k in 1..=legs.len() {
            let (before, leg) = (&legs[k - 1], &legs[k % legs.len()]);
            let after = &legs[(k + 1) % legs.len()];
            let from = *round.last().unwrap_or(&start);
            // Turning in a corner the cutter is to touch both its walls; one
            // of a row that makes a round is no wall of its own, and the
            // cutter goes round clear of them all. What stays is measured.
            let corner = way.corner(before.wall, leg.wall);
            if let (true, Some(wall)) = (leg.hidden && k < legs.len(), &leg.wall)
                && (corner.is_some() || way.corner(leg.wall, after.wall).is_some())
            {
                let next = [before.wall, after.wall];
                way.lean_on(wall, next, [from, after.at(after.span[0])], &mut round)?;
                continue;
            }
            let both = corner.as_ref().map_or(&[][..], |walls| &walls[..]);
            way.turn([from, leg.at(leg.span[0])], both, HALVINGS, &mut round)?;
            if k < legs.len() {
                round.push(leg.at(leg.span[1]));
            }
        }
        round.push(start);
        out.push(Pass {
            lead,
            start,
            round,
            ring: ring.clone(),
            gap,
        });
    }
    let off = left::in_corners(op, &w, &out, tolerance_mm).arcs;
    if off > tolerance_mm + op.tolerance_mm {
        return refuse(
            &op.id,
            format!(
                "in a round of the drawing hardly wider than the cutter its side, parallel to one radius of the part, stays {off:.4} mm off the walls beside it, above the {tolerance_mm} mm allowed; use a smaller cutter, or parallel walls"
            ),
        );
    }
    Ok(out)
}
/// Halvings of the way round an inside corner: a move of a cutter's width
/// comes to less than any tolerance long before.
const HALVINGS: u32 = 24;

/// The ways between the legs, beside the walls.
struct Way<'a> {
    op: &'a WrapOperation,
    edges: &'a [Stroke],
    w: &'a Wall,
    depth: Depth,
    /// What the walls may be off by.
    allowed: f64,
}
impl Way<'_> {
    fn contact(&self, s: &Station) -> Contact {
        contact(s, self.edges, self.w)
    }
    /// Two walls that meet in a corner: not where they bend so little, as the
    /// chords of an arc and the lines a curve was drawn with do, that the
    /// cutter beside both leaves no more between them than the walls may be
    /// off by.
    fn corner(&self, a: Option<Stroke>, b: Option<Stroke>) -> Option<[Stroke; 2]> {
        let (a, b) = (a?, b?);
        let (u, v) = (direction(a.a, a.b)?.0, direction(b.a, b.b)?.0);
        (!left::shallow(u, v, self.w.radius, self.allowed)).then_some([a, b])
    }
    /// How far a wall is from the cutter; none where it has no height the
    /// cutter's side is at.
    fn gap(&self, s: &Station, wall: &Stroke) -> f64 {
        (-contact(s, std::slice::from_ref(wall), self.w).deep).max(0.)
    }
    /// How far the cutter may stay off a wall it runs beside: by what the
    /// pass is off a wall that twists, and a half of the path's error.
    fn off(&self) -> f64 {
        self.depth.most
    }

    /// The way from one place to another past an inside corner: straight
    /// where that is clear and as near to `walls` as the cutter comes, and
    /// else by a place half way that is moved there.
    fn turn(
        &self,
        [from, to]: [Station; 2],
        walls: &[Stroke],
        halvings: u32,
        out: &mut Vec<Station>,
    ) -> Result<(), String> {
        if from == to {
            return Ok(());
        }
        let deep = (1..8)
            .map(|k| self.contact(&from.toward(&to, f64::from(k) / 8.)).deep)
            .fold(f64::NEG_INFINITY, f64::max);
        let middle = from.toward(&to, 0.5);
        let way = metallic::hypot(
            to.x - from.x,
            self.w.r[1] * (to.turn - from.turn).abs() + (to.side - from.side).abs(),
        );
        // So short a way is beside the walls as its ends are, and one that is
        // not is looked at in four parts at least.
        let short = walls.is_empty() || way <= self.op.tolerance_mm;
        let looked =
            HALVINGS - halvings >= 2 || way <= (2. * self.w.radius * self.op.tolerance_mm).sqrt();
        let clear = deep <= self.depth.most;
        if clear && (short || halvings == 0) {
            out.push(to);
            return Ok(());
        }
        let near = self.beside(middle, walls);
        if clear && looked {
            let beside = near.as_ref().is_none_or(|(place, _)| {
                walls.iter().all(|wall| {
                    let least = self.gap(place, wall).max(self.depth.own);
                    self.gap(&middle, wall) <= least + self.op.tolerance_mm / 2.
                })
            });
            if beside {
                out.push(to);
                return Ok(());
            }
        }
        let Some((place, _)) = near.filter(|_| halvings > 0) else {
            return refuse(
                &self.op.id,
                format!(
                    "at the corner near x {:.4}, {:.3}° round, the cutter would cut {deep:.4} mm into a radial wall; round the corner to more than the cutter's radius, or use a smaller cutter",
                    middle.x,
                    middle.turn.to_degrees()
                ),
            );
        };
        self.turn([from, place], walls, halvings - 1, out)?;
        self.turn([place, to], walls, halvings - 1, out)
    }
    /// The place moved off the walls it is in, the deepest first, the tool
    /// still parallel to the same radius. None: it does not come clear.
    fn off_walls(&self, mut s: Station) -> Option<Station> {
        // Between two walls that meet at an angle each step takes the sine
        // squared of it off what is left.
        for _ in 0..1000 {
            let c = self.contact(&s);
            if c.deep <= self.depth.aim {
                return Some(s);
            }
            let by = c.deep - self.depth.own;
            s.x += by * c.away[0];
            s.side += by * c.away[1];
        }
        None
    }
    /// The place moved to touch some walls, clear of all, the tool still
    /// parallel to the same radius, and how far it stays off the farthest of
    /// them: to them and off the others in turn, which comes to where both
    /// are, or to the least there is between them.
    fn beside(&self, mut s: Station, walls: &[Stroke]) -> Option<(Station, f64)> {
        let mut best: Option<(Station, f64)> = None;
        let mut both = walls.len() == 2;
        for _ in 0..60 {
            let Some(clear) = self.off_walls(s) else {
                break;
            };
            s = clear;
            let far = walls
                .iter()
                .map(|wall| self.gap(&s, wall))
                .filter(|d| d.is_finite())
                .fold(0., f64::max);
            let gain = best.map_or(f64::INFINITY, |(_, least)| least - far);
            if gain > 0. {
                best = Some((s, far));
            }
            if far <= 0. {
                break;
            }
            if gain < 1e-5 {
                // Another wall is in the way of the place on both: on from
                // the best so far, from one to the other in turn.
                let Some((place, _)) = best.filter(|_| both) else {
                    break;
                };
                (both, s) = (false, place);
            }
            // Two walls at once: on each its side is a line there, as good as,
            // and the place on both is where these cross. Beside walls that
            // bend little, from one to the other and back hardly moves.
            if let ([a, b], true) = (walls, both) {
                let [a, b] = [a, b].map(|wall| contact(&s, std::slice::from_ref(wall), self.w));
                let across = a.away[0] * b.away[1] - a.away[1] * b.away[0];
                if across.abs() > 1e-6 && a.deep.is_finite() && b.deep.is_finite() {
                    let x = (a.deep * b.away[1] - b.deep * a.away[1]) / across;
                    let side = (b.deep * a.away[0] - a.deep * b.away[0]) / across;
                    // Not where they cross far off: they are no lines so far.
                    if metallic::hypot(x, side) <= self.w.radius {
                        s.x += x;
                        s.side += side;
                        continue;
                    }
                }
            }
            for wall in walls {
                let c = contact(&s, std::slice::from_ref(wall), self.w);
                if c.deep < 0. && c.deep.is_finite() {
                    s.x += c.deep * c.away[0];
                    s.side += c.deep * c.away[1];
                }
            }
        }
        best
    }
    /// Past a wall there is no place to run beside, from the end beside the
    /// one before it to the start beside the one after: turning on it from
    /// the one to the other, and where the cutter does not come to it all the
    /// way, again with its end higher.
    fn lean_on(
        &self,
        wall: &Stroke,
        next: [Option<Stroke>; 2],
        [from, to]: [Station; 2],
        out: &mut Vec<Station>,
    ) -> Result<(), String> {
        let at = |r: f64| -> Result<(Vec<Station>, f64), String> {
            let [a, b] = [from, to].map(|s| Station { r, ..s });
            let Some((middle, _)) = self.beside(a.toward(&b, 0.5), &[*wall]) else {
                return self.cannot(from.x, to.x);
            };
            let mut round = vec![];
            for (ends, other) in [([a, middle], next[0]), ([middle, b], next[1])] {
                let walls: Vec<Stroke> = other.into_iter().chain([*wall]).collect();
                self.turn(ends, &walls, HALVINGS, &mut round)?;
            }
            let far = round.iter().map(|s| self.gap(s, wall)).fold(0., f64::max);
            Ok((round, far))
        };
        let (round, far) = at(from.r)?;
        out.extend(round);
        if far <= self.off() {
            return Ok(());
        }
        // The least height at which it comes to the wall all the way, as far
        // as there is wall.
        let [foot, head] = [from.r, self.w.r[1]];
        let comes = |r: f64| at(r).ok().filter(|(_, far)| *far <= self.off());
        const STEPS: u32 = 16;
        let mut low = foot;
        let mut found = None;
        for k in 1..STEPS {
            let r = foot + (head - foot) * f64::from(k) / f64::from(STEPS);
            if let Some((round, _)) = comes(r) {
                found = Some((r, round));
                break;
            }
            low = r;
        }
        let Some((mut high, mut round)) = found else {
            return Ok(());
        };
        for _ in 0..6 {
            let r = (low + high) / 2.;
            if let Some((better, _)) = comes(r) {
                (high, round) = (r, better);
            } else {
                low = r;
            }
        }
        // Up where it stands, back over the stretch, and on again: down only
        // where it has been.
        out.push(Station { r: high, ..to });
        out.extend(round.iter().rev());
        out.push(Station { r: high, ..from });
        out.extend(&round);
        out.push(to);
        Ok(())
    }
    fn cannot<T>(&self, from: f64, to: f64) -> Result<T, String> {
        refuse(
            &self.op.id,
            format!(
                "the cutter cannot run beside the wall between x {from:.4} and {to:.4} without cutting into another; use a smaller cutter"
            ),
        )
    }
    /// Draws the ends of a straight leg back from walls the cutter would cut
    /// there. Its axis is parallel to its own wall's radius, not to the radius
    /// at the corner, so it reaches the other wall before its centre is over
    /// the corner of the centre line. Where other walls leave no place beside
    /// this one the leg is hidden, and the one place that comes near it.
    fn draw_back(&self, leg: &mut Leg) -> Result<(), String> {
        let Depth { aim, most, .. } = self.depth;
        let deep = |s: f64| self.contact(&leg.at(s)).deep;
        let ends = [deep(0.), deep(1.)];
        let mut span = [0., 1.];
        if ends.iter().any(|d| *d > aim) {
            // Into the walls at its two ends it goes the less the farther it
            // is from them.
            let (mut a, mut b) = (0., 1.);
            for _ in 0..40 {
                let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
                if deep(m) <= deep(n) {
                    b = n;
                } else {
                    a = m;
                }
            }
            let best = (a + b) / 2.;
            let least = deep(best);
            if least > most {
                let Some(place) = self.off_walls(leg.at(best)) else {
                    return self.cannot(leg.from.x, leg.to.x);
                };
                (leg.from, leg.to) = (place, place);
                leg.hidden = true;
                return Ok(());
            }
            let limit = aim.max(least);
            for (end, from) in [(0, 0.), (1, 1.)] {
                if ends[end] <= limit {
                    continue;
                }
                let (mut bad, mut good) = (from, best);
                for _ in 0..40 {
                    let m = (bad + good) / 2.;
                    if deep(m) <= limit {
                        good = m;
                    } else {
                        bad = m;
                    }
                }
                span[end] = good;
            }
        }
        // Nor into anything beside its way.
        let length = metallic::hypot(
            leg.to.x - leg.from.x,
            self.w.middle * (leg.to.turn - leg.from.turn),
        );
        let count = (4. * length / self.w.radius).ceil().clamp(1., 1e4) as usize;
        let place = |k: usize| span[0] + (span[1] - span[0]) * k as f64 / count as f64;
        if (1..count).any(|k| deep(place(k)) > most) {
            return self.cannot(leg.from.x, leg.to.x);
        }
        leg.span = span;
        Ok(())
    }
}

/// The side of the travel the wall is on: 1 to the left, -1 to the right.
fn side_of(ring: &[Stroke], edges: &[Stroke], gap: f64) -> f64 {
    let near = |side: f64| {
        ring.iter()
            .filter(|s| s.arc.is_none())
            .filter_map(|s| {
                let (along, _) = direction(s.a, s.b)?;
                let m = crate::profiles::stroke_point(s, 0.5);
                let q = [m[0] - side * gap * along[1], m[1] + side * gap * along[0]];
                edges
                    .iter()
                    .map(|e| crate::profiles::stroke_nearest(e, q, 0.).0)
                    .min_by(f64::total_cmp)
            })
            .fold(0., f64::max)
    };
    if near(1.) <= near(-1.) { 1. } else { -1. }
}
/// The cutter standing `gap` off the point `q` of the outline, on the side
/// `out` of it.
fn standing(q: Point, out: Point, gap: f64, w: &Wall) -> Station {
    Station {
        x: q[0] + gap * out[0],
        turn: q[1] / w.middle,
        r: w.r[0],
        side: gap * out[1],
    }
}
fn legs(ring: &[Stroke], side: f64, gap: f64, w: &Wall, edges: &[Stroke]) -> Vec<Leg> {
    let mut out = vec![];
    for s in ring {
        match s.arc {
            None => {
                let Some((along, _)) = direction(s.a, s.b) else {
                    continue;
                };
                let off = [side * along[1], -side * along[0]];
                let foot = |c: Point| [c[0] - gap * off[0], c[1] - gap * off[1]];
                let middle = foot(crate::profiles::stroke_point(s, 0.5));
                let from = |e: &Stroke| crate::profiles::stroke_nearest(e, middle, 0.).0;
                let wall = edges.iter().min_by(|a, b| from(a).total_cmp(&from(b)));
                out.push(Leg {
                    from: standing(foot(s.a), off, gap, w),
                    to: standing(foot(s.b), off, gap, w),
                    span: [0., 1.],
                    edge: true,
                    off,
                    wall: wall.copied(),
                    hidden: false,
                });
            }
            Some((corner, sweep)) => {
                // Rolling round an outside corner: chords outside the circle
                // the centre runs, so the corner itself is never cut.
                let angle = |p: Point| metallic::atan2(p[1] - corner[1], p[0] - corner[0]);
                let a = angle(s.a);
                let count = chords(s, w.chord).len();
                let step = sweep / count as f64;
                let place = |t: f64, r: f64| {
                    let (sin, cos) = metallic::sincos(t);
                    standing(corner, [cos, sin], r, w)
                };
                let wide = gap / metallic::cos(step / 2.);
                let mut stops = vec![place(a, gap)];
                stops.extend((0..count).map(|k| place(a + (k as f64 + 0.5) * step, wide)));
                stops.push(place(a + sweep, gap));
                out.extend(stops.windows(2).map(|p| Leg {
                    from: p[0],
                    to: p[1],
                    span: [0., 1.],
                    edge: false,
                    off: [0.; 2],
                    wall: None,
                    hidden: false,
                }));
            }
        }
    }
    out
}

/// Where a cutter is in the radial walls about it, or nearest to them.
struct Contact {
    /// How deep in what is to stay on the walls; zero or less, clear by that
    /// much, as far as walls within its reach say.
    deep: f64,
    /// The unit direction off that wall: along the axis, and beside the tool.
    away: Point,
}
fn contact(s: &Station, edges: &[Stroke], w: &Wall) -> Contact {
    let kept = w.radius + w.allowance;
    let reach = 3. * w.radius + w.allowance;
    let centre = [s.x, s.turn * w.middle + s.side];
    let mut found = Contact {
        deep: f64::NEG_INFINITY,
        away: [1., 0.],
    };
    for e in edges {
        if crate::profiles::stroke_nearest(e, centre, 0.).0 > reach {
            continue;
        }
        // From the cutter's axis to the wall's point at `r` on the ruling a
        // share `v` along the edge; at the radius (no lower than the cutter's
        // flat end) that brings the ruling nearest.
        let apart = |v: f64| -> Point {
            let p = crate::profiles::stroke_point(e, v);
            let turn = p[1] / w.middle - s.turn;
            let (sin, cos) = metallic::sincos(turn);
            if cos <= 0. {
                return [f64::INFINITY, 0.];
            }
            let low = (s.r / cos).max(w.r[0]);
            if low > w.r[1] {
                return [f64::INFINITY, 0.];
            }
            let r = if sin == 0. {
                low
            } else {
                (s.side / sin).clamp(low, w.r[1])
            };
            [p[0] - s.x, r * sin - s.side]
        };
        let gap = |v: f64| {
            let d = apart(v);
            metallic::hypot(d[0], d[1])
        };
        let length = crate::profiles::stroke_length(e);
        let samples = (8. * length / w.radius).ceil().clamp(2., 256.);
        let count = samples as usize;
        let best = (0..=count)
            .map(|k| (k, gap(k as f64 / samples)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, f64::INFINITY));
        // Between two samples the wall comes no nearer than by the way
        // between them at its head.
        if kept - best.1 + length / samples * w.r[1] / w.middle <= found.deep {
            continue;
        }
        let at = best.0 as f64;
        let mut a = ((at - 1.) / samples).max(0.);
        let mut b = ((at + 1.) / samples).min(1.);
        let ends = [a, b];
        // To 1e-4 of the stretch between two samples: beside a wall the gap
        // is off by the square of that.
        for _ in 0..24 {
            let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
            if gap(m) <= gap(n) {
                b = n;
            } else {
                a = m;
            }
        }
        let v = [(a + b) / 2., at / samples, ends[0], ends[1]]
            .into_iter()
            .min_by(|a, b| gap(*a).total_cmp(&gap(*b)))
            .unwrap_or(0.);
        let nearest = gap(v);
        if kept - nearest > found.deep {
            found.deep = kept - nearest;
            if nearest > 0. {
                found.away = apart(v).map(|d| -d / nearest);
            }
        }
    }
    found
}
