//! Radial walls (`docs/multi-axis.md` 7.3, 8.6): one pass at full depth with
//! the cutter's axis parallel to the wall's radius at each place and its side
//! on that radius. The machine stands off centre by what the wall's direction
//! asks for.
//!
//! The outline is taken as straight edges in the plane at the middle radius
//! of the wall (its arcs as chords). Along one edge the wall is a screw
//! surface: every ruling is the first one carried along and round by equal
//! shares, and so is the cutter that stands on it. The cutter's place is
//! therefore straight in the joints from one end of the edge to the other,
//! and the pass is off the wall by the same amount all along. Round an
//! outside corner the ruling stays and the cutter rolls about it: no error
//! at all. At an inside corner the pass along each wall stops where the
//! cutter comes to the other wall, and one move joins the two.
use super::{Walls, WrapOperation, WrapWork, chords, refuse, scaled_region};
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
struct Wall {
    /// The drawing there: y is arc length at `middle`.
    region: PlanarRegion,
    /// The wall's foot and head.
    r: [f64; 2],
    middle: f64,
    radius: f64,
    allowance: f64,
    /// Error of the outline's chords.
    chord: f64,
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
    if head - floor > definition.cutting_length_mm {
        return refuse(
            &op.id,
            format!(
                "the wall is {:.4} mm high and the cutter's flutes are {} mm long: a radial wall is finished in one pass over its whole height; use a longer cutter",
                head - floor,
                definition.cutting_length_mm
            ),
        );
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
    // The chords between the rulings are off the wall by the chord error.
    let placed = place_on_rulings(
        &rulings,
        &outward,
        cutter,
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
}

/// The pass, written.
pub(super) fn cut(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    writer: &mut Writer,
    clear: f64,
    cancel: &impl CancelSignal,
) -> Result<(), String> {
    let feed = Some(op.work.common().feed);
    let plunge = Some(op.work.common().plunge);
    for pass in passes(op, cutter, cancel)? {
        if writer.at.r < clear {
            writer.radial(clear, MoveKind::Rapid, None)?;
        }
        writer.rapid(Station {
            r: clear,
            ..pass.lead
        })?;
        writer.go(pass.lead, MoveKind::Plunge, plunge)?;
        writer.go(pass.start, MoveKind::Lead, feed)?;
        for place in pass.round {
            writer.go(place, MoveKind::Cut, feed)?;
        }
        writer.go(pass.lead, MoveKind::Lead, feed)?;
        writer.radial(clear, MoveKind::Retract, feed)?;
    }
    Ok(())
}
/// The passes round every ring of the work's walls; none for parallel ones.
pub(super) fn passes(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    cancel: &impl CancelSignal,
) -> Result<Vec<Pass>, String> {
    let Walls::Radial { lead_mm, .. } = op.walls else {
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
    // Into a wall by no more than its own twist gives, and the path's error.
    let into = 2. * half + op.tolerance_mm / 2.;
    let mut out = vec![];
    for ring in &loops {
        if cancel.is_cancelled() {
            return Err("radial walls cancelled".into());
        }
        let side = side_of(ring, &edges, gap);
        let mut legs = legs(ring, side, gap, &w);
        draw_back(op, &mut legs, &edges, &w, into)?;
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
        let off = off_wall(&legs[0], &w, side);
        let lead = Station {
            x: start.x + lead_mm * off[0],
            side: start.side + lead_mm * off[1],
            ..start
        };
        if intrusion(&lead, &edges, &w) > 0. {
            return refuse(
                &op.id,
                format!(
                    "the radial wall pass has no room to enter {lead_mm} mm from the wall at x {:.4}; use a shorter lead_mm",
                    lead.x
                ),
            );
        }
        let mut round = vec![legs[0].at(legs[0].span[1])];
        for leg in &legs[1..] {
            let to = leg.at(leg.span[0]);
            join(op, round.last().unwrap_or(&start), &to, &edges, &w, into)?;
            round.extend([to, leg.at(leg.span[1])]);
        }
        let to = legs[0].at(legs[0].span[0]);
        join(op, round.last().unwrap_or(&start), &to, &edges, &w, into)?;
        round.extend([to, start]);
        out.push(Pass { lead, start, round });
    }
    Ok(out)
}
/// The one move from the end of a leg to the next is checked on its way:
/// past an inside corner the cutter turns from the one wall's radius to the
/// other's.
fn join(
    op: &WrapOperation,
    from: &Station,
    to: &Station,
    edges: &[Stroke],
    w: &Wall,
    into: f64,
) -> Result<(), String> {
    for k in 1..8 {
        let s = from.toward(to, f64::from(k) / 8.);
        let deep = intrusion(&s, edges, w);
        if deep > into {
            return refuse(
                &op.id,
                format!(
                    "at the corner near x {:.4}, {:.3}° round, the cutter would cut {deep:.4} mm into a radial wall; round the corner to more than the cutter's radius, or use a smaller cutter",
                    s.x,
                    s.turn.to_degrees()
                ),
            );
        }
    }
    Ok(())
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
/// The unit direction off the wall of a leg along an edge.
fn off_wall(leg: &Leg, w: &Wall, side: f64) -> Point {
    let d = [
        leg.to.x - leg.from.x,
        w.middle * (leg.to.turn - leg.from.turn),
    ];
    direction([0.; 2], d).map_or([1., 0.], |(along, _)| [side * along[1], -side * along[0]])
}
fn legs(ring: &[Stroke], side: f64, gap: f64, w: &Wall) -> Vec<Leg> {
    let mut out = vec![];
    for s in ring {
        match s.arc {
            None => {
                let Some((along, _)) = direction(s.a, s.b) else {
                    continue;
                };
                let off = [side * along[1], -side * along[0]];
                let foot = |c: Point| [c[0] - gap * off[0], c[1] - gap * off[1]];
                out.push(Leg {
                    from: standing(foot(s.a), off, gap, w),
                    to: standing(foot(s.b), off, gap, w),
                    span: [0., 1.],
                    edge: true,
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
                }));
            }
        }
    }
    out
}

/// How deep the cutter at a station is in any of the radial walls (zero or
/// less: clear by that much, as far as walls within its reach say).
fn intrusion(s: &Station, edges: &[Stroke], w: &Wall) -> f64 {
    let reach = 3. * w.radius + w.allowance;
    let centre = [s.x, s.turn * w.middle + s.side];
    let mut deepest = f64::NEG_INFINITY;
    for e in edges {
        if crate::profiles::stroke_nearest(e, centre, 0.).0 > reach {
            continue;
        }
        // The wall's point at `r` on the ruling a share `v` along the edge,
        // from the cutter's axis; at the radius (no lower than the cutter's
        // flat end) that brings the ruling nearest.
        let gap = |v: f64| {
            let p = crate::profiles::stroke_point(e, v);
            let turn = p[1] / w.middle - s.turn;
            let (sin, cos) = metallic::sincos(turn);
            if cos <= 0. {
                return f64::INFINITY;
            }
            let low = (s.r / cos).max(w.r[0]);
            if low > w.r[1] {
                return f64::INFINITY;
            }
            let r = if sin == 0. {
                low
            } else {
                (s.side / sin).clamp(low, w.r[1])
            };
            metallic::hypot(p[0] - s.x, r * sin - s.side)
        };
        const SAMPLES: usize = 32;
        let best = (0..=SAMPLES)
            .min_by(|a, b| {
                gap(*a as f64 / SAMPLES as f64).total_cmp(&gap(*b as f64 / SAMPLES as f64))
            })
            .unwrap_or(0) as f64;
        let mut a = ((best - 1.) / SAMPLES as f64).max(0.);
        let mut b = ((best + 1.) / SAMPLES as f64).min(1.);
        for _ in 0..48 {
            let (m, n) = (a + (b - a) / 3., b - (b - a) / 3.);
            if gap(m) <= gap(n) {
                b = n;
            } else {
                a = m;
            }
        }
        let nearest = gap((a + b) / 2.).min(gap(best / SAMPLES as f64));
        deepest = deepest.max(w.radius - nearest);
    }
    deepest
}
/// Draws the ends of the straight legs back from walls the cutter would cut
/// there. Its axis is parallel to its own wall's radius, not to the radius
/// at the corner, so it reaches the other wall before its centre is over the
/// corner of the centre line.
fn draw_back(
    op: &WrapOperation,
    legs: &mut [Leg],
    edges: &[Stroke],
    w: &Wall,
    into: f64,
) -> Result<(), String> {
    for leg in legs.iter_mut().filter(|l| l.edge) {
        let clear = |s: f64| intrusion(&leg.at(s), edges, w) <= into;
        let mut span = [0., 1.];
        for (end, from) in [(0, 0.), (1, 1.)] {
            if clear(from) {
                continue;
            }
            let (mut bad, mut good) = (from, 0.5);
            if !clear(good) {
                return refuse(
                    &op.id,
                    format!(
                        "the cutter cannot run beside the wall between x {:.4} and {:.4} without cutting into another; use a smaller cutter",
                        leg.from.x, leg.to.x
                    ),
                );
            }
            for _ in 0..40 {
                let m = (bad + good) / 2.;
                if clear(m) {
                    good = m;
                } else {
                    bad = m;
                }
            }
            span[end] = good;
        }
        leg.span = span;
    }
    Ok(())
}
