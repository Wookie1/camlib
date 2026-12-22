//! The solid a cutter on centre leaves of a bar (`docs/multi-axis.md` 7.3,
//! 7.4): what a wrapped pocket or trace with parallel walls is checked
//! against. It is built from the drawing and the cutter, not from the path.
//!
//! The cutter's centre may be anywhere in a set `C` of the unwrapped plane:
//! the drawing less the cutter's radius for a pocket, the paths themselves
//! for a trace. What is cut is the cutter stood at every point of `C`. Its
//! surface is
//!
//! - the **opening**, `C` grown by the cutter, in the bar's skin;
//! - the **walls**, where the opening meets the cutter's flank: at each place
//!   the flank's line of contact, which for a centre that moves `(dx, da)`
//!   along and round is, `h` up the tool, the point of the flank across
//!   `(h da, -dx)` (the flank's speed `dx e + da (h t - y a)` has no part
//!   along its normal there);
//! - the **floor**: at each angle and distance along the axis, the least
//!   distance from the axis at which some centre's cutter covers it. Under a
//!   flat end that is the level itself below the centres, and rises beside
//!   the walls along the axis, where the end is a plane.
//!
//! The mesh is made of strips between lines of constant distance along the
//! axis. Every patch takes its corners from one list of angles per line, so
//! neighbours share them and the solid is closed. How far the mesh may be
//! from the solid is added up and stated.
//!
//! That is the form of a pocket and a trace with parallel walls. What a
//! contour, a chamfer or a V-carve leaves, what stands within radial walls,
//! work that meets itself round the bar and several works on one bar have no
//! such form: their solid is made from the cutters' places alone
//! (`centres`) and proven against them (`envelope`).
use super::{Walls, WrapOperation, WrapWork, centres, chords, envelope, refuse};
use crate::{
    Point,
    motion::Vec3,
    planar::{Boolean, Boundary, Component, ConstructionOptions, PlanarRegion, PreparedRegion},
    pocket::{PocketOperation, Stroke},
    rotary::{RoundAxis, Station, covered_from},
    stock::CancelSignal,
    surface::SurfaceMesh,
    tool::{CutterShape, PreparedCutter, ToolAssembly},
};
use std::{collections::HashMap, f64::consts::TAU, sync::Arc};

/// The bar with the wrapped work cut from it, as a closed mesh in the setup's
/// coordinates whose stated error is at most `error_mm` for the mesh itself
/// and what 7.2 leaves on oblique walls. `x_mm`: the bar's ends along the
/// axis. The bar is round, of the work's own top radius.
pub fn target(
    op: &WrapOperation,
    assembly: &ToolAssembly,
    x_mm: [f64; 2],
    error_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<SurfaceMesh, String> {
    target_after(op, assembly, &[], x_mm, error_mm, cancel)
}

/// [`target`] of the work on a bar that `before` was done to: other wrapped
/// work round the same axis, each with its tool (a chamfer round a pocket's
/// edge, a contour in two depths). The bar is of the greatest top radius.
pub fn target_after(
    op: &WrapOperation,
    assembly: &ToolAssembly,
    before: &[(WrapOperation, ToolAssembly)],
    x_mm: [f64; 2],
    error_mm: f64,
    cancel: &impl CancelSignal,
) -> Result<SurfaceMesh, String> {
    if !(error_mm.is_finite() && (1e-3..=0.05).contains(&error_mm)) {
        return refuse(
            &op.id,
            format!("the target's error_mm {error_mm} must be within 0.001..0.05"),
        );
    }
    if !(x_mm.iter().all(|v| v.is_finite() && v.abs() <= 1e6) && x_mm[0] < x_mm[1]) {
        return refuse(
            &op.id,
            "the target needs the bar's two ends along the axis, the lower first".into(),
        );
    }
    let tool = assembly.prepare()?;
    let axis = op
        .axis
        .prepare()
        .map_err(|e| format!("wrap {}: {e}", op.id))?;
    if let Some((other, _)) = before.iter().find(|(o, _)| o.axis != op.axis) {
        return refuse(
            &op.id,
            format!("{} is wrapped round another axis: one target is of one bar", other.id),
        );
    }
    let drawn = matches!(op.walls, Walls::Parallel { .. })
        && (op.work.pocket().is_some() || matches!(&*op.work, WrapWork::Trace(_)));
    if drawn && before.is_empty() {
        let cut = Cut::new(op, tool.cutter(), x_mm, error_mm, cancel)?;
        let made = Mesh::build(op, &cut, &axis, x_mm, cancel);
        // Work that meets itself round the bar has no strips between its
        // walls, and a deep narrow floor bends too much between lines.
        if made.is_ok() || cancel.is_cancelled() {
            return made;
        }
    }
    // The mesh, how far a point leaves its line past a cutter (either way),
    // and the chords of arcs: together the error that was asked for.
    let (within, bow, chord) = (0.75 * error_mm, error_mm / 16., error_mm / 8.);
    let mut runs = vec![];
    let mut skin = 0f64;
    let all = before.iter().map(|work| (&work.0, &work.1));
    for (o, a) in all.chain(std::iter::once((op, assembly))) {
        let places = centres::places(o, a, x_mm, chord, cancel)?;
        skin = skin.max(places.skin);
        runs.push(places.run);
    }
    let named = |e: String| format!("wrap {}: {e}", op.id);
    let cuts = envelope::Cuts::new(&runs, skin, x_mm, within, bow).map_err(named)?;
    let triangles = envelope::left(&cuts, &axis, cancel).map_err(named)?;
    let walls = match op.walls {
        Walls::Parallel { .. } => "parallel",
        Walls::Radial { .. } => "radial",
    };
    let others: Vec<&str> = before.iter().map(|(o, _)| o.id.as_str()).collect();
    Ok(SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: Arc::new(triangles),
        surface_error_mm: error_mm,
        source: serde_json::json!({ "wrap": op.id, "walls": walls, "after": others }),
    })
}

/// The centres of a pocket or a trace with parallel walls, from its drawing:
/// the tip's distance from the axis, the centres' own lines or outline in
/// (along the axis, angle), and whether they fill what that encloses.
/// `chord`: the most any arc is off its chords.
pub(super) fn drawn_centres(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    x_mm: [f64; 2],
    chord: f64,
    cancel: &impl CancelSignal,
) -> Result<(f64, Vec<[Point; 2]>, bool), String> {
    let cut = Cut::new(op, cutter, x_mm, 8. * chord, cancel)?;
    Ok((cut.tip, cut.centres, cut.filled))
}
/// Where a cutter of `radius` may be centred in a pocket: the region of the
/// plane whose y is arc length at `plane`, and its outlines, arcs as chords.
pub(super) fn pocket_centres(
    op: &WrapOperation,
    pocket: &PocketOperation,
    radius: f64,
    plane: f64,
    chord: f64,
) -> Result<(PreparedRegion, Vec<Vec<Point>>), String> {
    let named = |e: String| format!("wrap {}: target: {e}", op.id);
    let drawn = super::scaled_region(&pocket.region, plane / op.radius_mm, chord)
        .prepare(ConstructionOptions {
            tolerance_mm: (chord / 4.).min(0.01),
        })
        .map_err(named)?;
    let inside = drawn
        .offset_prepared(radius + pocket.radial_allowance_mm)
        .map_err(named)?
        .into_parts()
        .1;
    if inside.definition().components.is_empty() {
        return refuse(&op.id, "the cutter fits nowhere in the pocket".into());
    }
    let outlines = rings(inside.definition(), chord);
    Ok((inside, outlines))
}

/// A directed edge of the cut's outline, what is cut on its left. `drawn` is
/// false where the outline is only closed off, at the bar's end or where work
/// that goes all the way round meets itself.
#[derive(Clone, Copy, Debug)]
struct Edge {
    /// (along the axis, angle), in the bar's skin and on the floor.
    skin: [Point; 2],
    foot: [Point; 2],
    /// The foot's distance from the axis at both ends.
    foot_r: [f64; 2],
    drawn: bool,
}
struct Cut<'a> {
    cutter: &'a PreparedCutter,
    skin: f64,
    /// The tip's distance from the axis.
    tip: f64,
    edges: Vec<Edge>,
    /// The centres' own outline or paths, (along, angle).
    centres: Vec<[Point; 2]>,
    /// The centres fill what their outline encloses (a pocket).
    filled: bool,
    /// Their least and greatest angle.
    about: [f64; 2],
    /// The angles work that goes all the way round is cut open at, one turn
    /// apart.
    seam: Option<[f64; 2]>,
    radius: f64,
    /// The most the walls between the skin and the foot are off the flanks
    /// that make them: at their corners and between their two edges.
    walls_off: f64,
    error: f64,
}

fn region(name: &str, rings: Vec<Vec<Point>>) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: name.into(),
        boundary_error_mm: 0.,
        components: rings
            .into_iter()
            .map(|ring| Component {
                outer: Boundary {
                    vertices: ring.into_iter().map(|p| [p[0], p[1], 0.]).collect(),
                },
                holes: vec![],
            })
            .collect(),
        source: serde_json::Value::Null,
    }
}
fn rectangle(x: [f64; 2], y: [f64; 2]) -> PlanarRegion {
    region(
        "strip",
        vec![vec![[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]]],
    )
}
/// The rings of a region, arcs as chords.
fn rings(r: &PlanarRegion, chord: f64) -> Vec<Vec<Point>> {
    r.components
        .iter()
        .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        .map(|b| {
            Stroke::from_boundary(b)
                .iter()
                .flat_map(|s| chords(s, chord))
                .collect()
        })
        .collect()
}
pub(super) fn sides(ring: &[Point]) -> impl Iterator<Item = [Point; 2]> + '_ {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(a, b)| [*a, *b])
}
/// The outer rings only: arcs already chorded, linear regions joined.
fn joined(
    pieces: Vec<PlanarRegion>,
    options: ConstructionOptions,
) -> Result<Option<PreparedRegion>, String> {
    let mut all: Option<PreparedRegion> = None;
    for p in pieces {
        let p = p.prepare(options)?;
        all = Some(match all {
            None => p,
            Some(a) => a.boolean_prepared(&p, Boolean::Union)?.into_parts().1,
        });
    }
    Ok(all)
}
/// An angle on a grid of 1e-8 rad: far under every tolerance.
fn angle(turn: f64) -> f64 {
    (turn * 1e8).round() / 1e8
}
/// A region moved by `y`, arcs as chords.
fn moved(r: &PlanarRegion, y: f64, chord: f64) -> PlanarRegion {
    let mut out = super::scaled_region(r, 1., chord);
    for c in &mut out.components {
        for b in std::iter::once(&mut c.outer).chain(&mut c.holes) {
            for v in &mut b.vertices {
                v[1] += y;
            }
        }
    }
    out
}

impl<'a> Cut<'a> {
    fn new(
        op: &WrapOperation,
        cutter: &'a PreparedCutter,
        x_mm: [f64; 2],
        error: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let radius = cutter.definition().diameter_mm / 2.;
        let (Some(floor), super::Walls::Parallel { held_at, .. }) = (op.work.floor(), op.walls)
        else {
            return refuse(
                &op.id,
                "strips are laid between parallel walls, over a floor of one depth".into(),
            );
        };
        let shape = &cutter.definition().shape;
        if shape.undercuts() || shape.indexable().is_some() || matches!(shape, CutterShape::Beam) {
            return refuse(
                &op.id,
                "a target needs a milling cutter that does not narrow toward the spindle".into(),
            );
        }
        let skin = op.radius_mm + op.work.top(op.stock_radius_mm - op.radius_mm);
        let tip = op.radius_mm + floor;
        // The cutter's radius where it leaves the skin: no more is opened.
        let rise = (skin - tip).max(0.);
        let open = if rise >= cutter.widest_height() {
            radius
        } else {
            cutter.radius_at(rise).map_or(radius, |s| s.radius_mm)
        };
        let held = match held_at {
            super::HeldAt::Surface => op.radius_mm,
            super::HeldAt::Floor => tip,
        };
        if open >= held {
            return refuse(
                &op.id,
                "the cutter is wider than the part where the outline is held".into(),
            );
        }
        // The plane of 7.2 for that width: y is `plane` times the angle.
        let [plane, slant] = super::planning_radius(open.max(1e-6), held);
        let scale = plane / op.radius_mm;
        let chord = error / 8.;
        let options = ConstructionOptions {
            tolerance_mm: (chord / 4.).min(0.01),
        };
        let named = |e: String| format!("wrap {}: target: {e}", op.id);
        let mut centres: Vec<Vec<Point>> = vec![];
        let filled = !matches!(&*op.work, WrapWork::Trace(_));
        let mut opening = match &*op.work {
            WrapWork::Trace(p) => {
                let guard = 16. * p.tolerance_mm;
                for path in &p.paths {
                    let (mut strokes, closed) =
                        crate::trace::strokes(path, guard).map_err(named)?;
                    if let Some(side) = p.side_offset {
                        // Beside the path, in the plane its cutter is planned
                        // in.
                        let shortened: Vec<Stroke> = strokes
                            .iter()
                            .flat_map(|s| {
                                let mut from = s.a;
                                chords(s, chord)
                                    .into_iter()
                                    .map(move |q| Stroke::line(std::mem::replace(&mut from, q), q))
                                    .collect::<Vec<_>>()
                            })
                            .map(|s| {
                                Stroke::line([s.a[0], s.a[1] * scale], [s.b[0], s.b[1] * scale])
                            })
                            .collect();
                        let off = radius + side.radial_allowance_mm;
                        strokes = crate::planar::chain::offset_open_chain(
                            &shortened,
                            match side.side {
                                crate::trace::TraceSide::Left => off,
                                crate::trace::TraceSide::Right => -off,
                            },
                            (p.tolerance_mm / 32.).max(1e-9),
                            guard,
                        )
                        .map_err(named)?;
                    }
                    let shorten = if p.side_offset.is_some() { 1. } else { scale };
                    let mut line = vec![strokes[0].a];
                    line.extend(strokes.iter().flat_map(|s| chords(s, chord)));
                    if closed {
                        let first = line[0];
                        if let Some(last) = line.last_mut() {
                            *last = first;
                        }
                    }
                    for q in &mut line {
                        q[1] *= shorten;
                    }
                    centres.push(line);
                }
                // A plate round the paths less what the cutter sweeps along
                // them; and the plate less that is the opening.
                let far = |k: usize| {
                    centres
                        .iter()
                        .flatten()
                        .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
                            [a.min(p[k]), b.max(p[k])]
                        })
                };
                let grown = |[a, b]: [f64; 2]| [a - 2. * open - 1., b + 2. * open + 1.];
                let plate = rectangle(grown(far(0)), grown(far(1)))
                    .prepare(options)
                    .map_err(named)?;
                let chains: Vec<(Vec<Point>, f64)> =
                    centres.iter().map(|c| (c.clone(), open)).collect();
                let left = plate
                    .subtract_chain_sweeps(&chains, cancel)
                    .map_err(named)?;
                plate
                    .boolean_prepared(left.region(), Boolean::Difference)
                    .map_err(named)?
                    .into_parts()
                    .1
            }
            work => {
                let Some(p) = work.pocket() else {
                    return refuse(
                        &op.id,
                        "strips are laid in a pocket and along a trace".into(),
                    );
                };
                let (inside, outlines) = pocket_centres(op, p, radius, plane, chord)?;
                centres = outlines;
                inside
                    .offset_prepared(-radius)
                    .map_err(named)?
                    .into_parts()
                    .1
            }
        };
        // Work that goes all the way round is cut open and laid over itself.
        let round = TAU * plane;
        let mut seam = None;
        let Some([_, y0, _, y1]) = opening.bounds() else {
            return refuse(&op.id, "the work cuts nothing".into());
        };
        if y1 - y0 >= round {
            // Off every drawn corner: an odd share of the way round.
            let at = y0 + 0.381_966 * round;
            let turns = ((y1 - y0) / round).ceil() as i32 + 1;
            let mut strip = vec![];
            let window = rectangle([x_mm[0] - 1e3, x_mm[1] + 1e3], [at, at + round])
                .prepare(options)
                .map_err(named)?;
            for k in -turns..=turns {
                let copy = moved(opening.definition(), f64::from(k) * round, chord)
                    .prepare(options)
                    .map_err(named)?
                    .boolean_prepared(&window, Boolean::Intersection)
                    .map_err(named)?
                    .into_parts()
                    .1;
                if !copy.definition().components.is_empty() {
                    strip.push(copy.definition().clone());
                }
            }
            opening = joined(strip, options)
                .map_err(named)?
                .ok_or("the work cuts nothing")?;
            seam = Some(at);
        }
        // Only what is over the bar.
        let bar = {
            let [_, y0, _, y1] = opening.bounds().ok_or("the work cuts nothing")?;
            rectangle(x_mm, [y0 - 1., y1 + 1.])
                .prepare(options)
                .map_err(named)?
        };
        let linear = moved(opening.definition(), 0., chord)
            .prepare(options)
            .map_err(named)?;
        let opening = linear
            .boolean_prepared(&bar, Boolean::Intersection)
            .map_err(named)?
            .into_parts()
            .1;
        if opening.definition().components.is_empty() {
            return refuse(&op.id, "the work lies off the bar".into());
        }
        let mut cut = Self {
            cutter,
            skin,
            tip,
            edges: vec![],
            centres: vec![],
            filled,
            about: [f64::INFINITY, f64::NEG_INFINITY],
            seam: seam.map(|y| {
                let first = angle(y / plane);
                [first, first + TAU]
            }),
            radius,
            walls_off: 0.,
            error: 0.,
        };
        for (k, c) in centres.iter().enumerate() {
            let turn = |p: Point| [p[0], p[1] / plane];
            if filled {
                cut.centres
                    .extend(sides(c).map(|[a, b]| [turn(a), turn(b)]));
            } else if c.len() == 1 {
                return refuse(&op.id, format!("path {k} has no length"));
            } else {
                cut.centres
                    .extend(c.windows(2).map(|p| [turn(p[0]), turn(p[1])]));
            }
        }
        let lies = |v: f64, at: f64| (v - at).abs() <= 4. * options.tolerance_mm;
        for ring in rings(opening.definition(), chord) {
            // The outline snapped to its closing lines, and to a grid far
            // under every tolerance so no two corners all but meet.
            let ring: Vec<Point> = ring
                .into_iter()
                .map(|p| {
                    let x = x_mm
                        .into_iter()
                        .find(|x| lies(p[0], *x))
                        .unwrap_or((p[0] * 1e6).round() / 1e6);
                    let turn = match (seam, cut.seam) {
                        (Some(s), Some(t)) if lies(p[1], s) => t[0],
                        (Some(s), Some(t)) if lies(p[1], s + round) => t[1],
                        _ => angle(p[1] / plane),
                    };
                    [x, turn]
                })
                .collect();
            cut.ring(&ring, held, x_mm);
        }
        for p in cut.centres.iter().flatten() {
            cut.about = [cut.about[0].min(p[1]), cut.about[1].max(p[1])];
        }
        // What the outline may be off by: its own chords and those of the
        // drawing, the offsets' construction, 7.2, and the walls' corners.
        cut.error = 3. * chord + slant + cut.walls_off;
        Ok(cut)
    }

    /// Where the flank stands off a centre that moves `(dx, da)`, what is cut
    /// on the left, at `h` up the tool: along the axis and as an angle.
    fn contact(&self, [dx, da]: Point, h: f64) -> Point {
        let n = metallic::hypot(h * da, dx);
        let (x, y) = (self.radius * h * da / n, -self.radius * dx / n);
        [x, metallic::atan2(y, h)]
    }
    /// How far the straight line from the skin to the foot of a wall, which
    /// is what the mesh has, leaves the flank that makes the wall: as the
    /// line of contact goes round the tool with the height, the straight one
    /// runs inside its circle. Looked at in seven places of a line whose
    /// error is as good as a parabola's: between them it is a sixteenth more
    /// at most.
    fn flank_off(&self, d: Point, base: f64) -> f64 {
        let top = Self::height_at(d, self.radius, self.skin).max(base);
        let on = |h: f64| {
            let n = metallic::hypot(h * d[1], d[0]);
            [self.radius * h * d[1] / n, -self.radius * d[0] / n]
        };
        let (a, b) = (on(base), on(top));
        (1..8)
            .map(|k| {
                let s = f64::from(k) / 8.;
                let c = on(base + s * (top - base));
                let line = [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])];
                // Across the wall: along the flank's own normal there.
                ((line[0] - c[0]) * c[0] + (line[1] - c[1]) * c[1]).abs() / self.radius
            })
            .fold(0., f64::max)
            * 17.
            / 16.
    }
    /// How far up the tool that line of contact is `r` from the axis.
    fn height_at([dx, da]: Point, radius: f64, r: f64) -> f64 {
        let (a, b) = (da * da, dx * dx - r * r * da * da);
        let c = (radius * radius - r * r) * dx * dx;
        // a H^2 + b H + c = 0 in H = h^2, its one root that is not negative.
        let square = if a * r * r <= 1e-24 * dx * dx {
            -c / b
        } else {
            let root = (b * b - 4. * a * c).max(0.).sqrt();
            if b > 0. {
                -2. * c / (b + root)
            } else {
                (root - b) / (2. * a)
            }
        };
        square.max(0.).sqrt()
    }
    /// The edges of one ring of the outline: where their walls meet the skin
    /// and the floor.
    fn ring(&mut self, ring: &[Point], held: f64, x_mm: [f64; 2]) {
        let seam = self.seam;
        let all: Vec<[Point; 2]> = sides(ring).filter(|[a, b]| a != b).collect();
        let base = self.tip + self.cutter.widest_height();
        // Per edge: its direction, how far its wall is from where it is held
        // at the skin and at the foot, and the foot's radius.
        let walls: Vec<(Point, Point, Point, f64, bool)> = all
            .iter()
            .map(|[a, b]| {
                let d = [b[0] - a[0], b[1] - a[1]];
                let closing = x_mm.iter().any(|x| a[0] == *x && b[0] == *x)
                    || seam.is_some_and(|s| s.iter().any(|t| a[1] == *t && b[1] == *t));
                if closing {
                    return (d, [0.; 2], [0.; 2], self.tip, false);
                }
                let at = |r: f64| Self::height_at(d, self.radius, r).max(base);
                let top = at(self.skin);
                let from = self.contact(d, at(held.max(self.tip)));
                let off = |h: f64| {
                    let c = self.contact(d, h);
                    [c[0] - from[0], c[1] - from[1]]
                };
                let foot = self.contact(d, base);
                let r = base / metallic::cos(foot[1]);
                // A cutter shallower than its own profile has no flank in
                // the work: its opening is where its profile meets the skin.
                if r >= self.skin || base >= self.skin {
                    let skin = if base >= self.skin {
                        [0.; 2]
                    } else {
                        off(base)
                    };
                    return (d, skin, skin, self.skin, true);
                }
                (d, off(top), off(base), r, true)
            })
            .collect();
        let count = all.len();
        for (k, [a, b]) in all.iter().enumerate() {
            let (_, _, _, r, drawn) = walls[k];
            if drawn && r < self.skin {
                let d = [b[0] - a[0], b[1] - a[1]];
                self.walls_off = self.walls_off.max(self.flank_off(d, base));
            }
        }
        // A corner is where the two shifted edges cross; edges that all but
        // go on take the middle of their shifts.
        let corner = |k: usize, pick: &dyn Fn(usize) -> Point| -> Point {
            let before = (k + count - 1) % count;
            let (d1, d2) = (walls[before].0, walls[k].0);
            let (s1, s2) = (pick(before), pick(k));
            let p = all[k][0];
            let cross = d1[0] * d2[1] - d1[1] * d2[0];
            let size = metallic::hypot(d1[0], held * d1[1]) * metallic::hypot(d2[0], held * d2[1]);
            if (held * cross).abs() <= 0.02 * size {
                return [p[0] + (s1[0] + s2[0]) / 2., p[1] + (s1[1] + s2[1]) / 2.];
            }
            // z on both lines: n1 z = n1 s1, n2 z = n2 s2, n = (d.y, -d.x).
            let (c1, c2) = (d1[1] * s1[0] - d1[0] * s1[1], d2[1] * s2[0] - d2[0] * s2[1]);
            let det = -d1[1] * d2[0] + d1[0] * d2[1];
            [
                p[0] + (-c1 * d2[0] + c2 * d1[0]) / det,
                p[1] + (d1[1] * c2 - d2[1] * c1) / det,
            ]
        };
        let snap = |p: Point| {
            [
                x_mm.into_iter()
                    .find(|x| (p[0] - x).abs() <= 1e-6)
                    .unwrap_or((p[0] * 1e6).round() / 1e6)
                    .clamp(x_mm[0], x_mm[1]),
                seam.into_iter()
                    .flatten()
                    .find(|t| (p[1] - t).abs() <= 1e-7)
                    .unwrap_or(angle(p[1])),
            ]
        };
        let skin: Vec<Point> = (0..count)
            .map(|k| snap(corner(k, &|e| walls[e].1)))
            .collect();
        let foot: Vec<Point> = (0..count)
            .map(|k| snap(corner(k, &|e| walls[e].2)))
            .collect();
        // A corner is on both its walls where they cross. Where they all but
        // go on it takes the middle of the two, and the foot's distance from
        // the axis is always between that of the two: how far either wall is
        // from the corner is an error of the walls (across them; and up them,
        // at the foot).
        for (k, (top, bottom)) in skin.iter().zip(&foot).enumerate() {
            let before = (k + count - 1) % count;
            if !walls[before].4 || !walls[k].4 {
                continue;
            }
            let p = all[k][0];
            for e in [before, k] {
                let (d, on_skin, on_foot, _, _) = walls[e];
                let d = [d[0], held * d[1]];
                for (corner, by) in [(top, on_skin), (bottom, on_foot)] {
                    let off = [
                        corner[0] - p[0] - by[0],
                        held * (corner[1] - p[1] - by[1]),
                    ];
                    let across = (d[0] * off[1] - d[1] * off[0]) / metallic::hypot(d[0], d[1]);
                    self.walls_off = self.walls_off.max(across.abs());
                }
            }
            let up = (walls[before].3 - walls[k].3).abs() / 2.;
            self.walls_off = self.walls_off.max(up);
        }
        for k in 0..count {
            let next = (k + 1) % count;
            let r = |k: usize| {
                let before = (k + count - 1) % count;
                match (walls[before].4, walls[k].4) {
                    (true, true) => (walls[before].3 + walls[k].3) / 2.,
                    (true, false) => walls[before].3,
                    _ => walls[k].3,
                }
            };
            self.edges.push(Edge {
                skin: [skin[k], skin[next]],
                foot: [foot[k], foot[next]],
                foot_r: [r(k), r(next)],
                drawn: walls[k].4,
            });
        }
    }

    /// Whether the centres hold a place (a pocket's).
    fn holds(&self, p: Point) -> bool {
        let [low, high] = self.about;
        let mut turn = p[1] + TAU * ((low - p[1]) / TAU).ceil();
        while turn <= high {
            if enclosed(self.centres.iter().copied(), [p[0], turn]) {
                return true;
            }
            turn += TAU;
        }
        false
    }
    /// The floor's distance from the axis (never beyond the skin).
    fn floor(&self, p: Point) -> f64 {
        if self.filled && self.holds(p) {
            return self.tip;
        }
        // The outline is wider than the cutter by what it may be off by.
        let wide = self.radius + 2. * self.error;
        let mut best = self.skin;
        for [a, b] in &self.centres {
            if a[0].min(b[0]) - wide > p[0] || a[0].max(b[0]) + wide < p[0] {
                continue;
            }
            // Every turn at which the edge passes the place.
            let (low, high) = (a[1].min(b[1]) - 1.6, a[1].max(b[1]) + 1.6);
            let mut turn = p[1] + TAU * ((low - p[1]) / TAU).ceil();
            while turn <= high {
                // Farther along or round a cutter covers less: the least is
                // at one place of a straight run of centres.
                let at = |s: f64| {
                    let c = [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])];
                    let (x, t) = (p[0] - c[0], turn - c[1]);
                    let off = metallic::hypot(x, self.tip * metallic::tan(t.clamp(-1.5, 1.5)));
                    // Between the cutter and the outline drawn round it: as
                    // on the cutter's rim.
                    let near = if off > self.radius && off <= wide {
                        self.radius / off * (1. - 1e-9)
                    } else {
                        1.
                    };
                    covered_from(self.cutter, self.tip, x * near, t * near)
                        .unwrap_or(1e6 + metallic::hypot(x, self.tip * t))
                };
                let (mut lo, mut hi) = (0., 1.);
                for _ in 0..48 {
                    let (m, n) = (lo + (hi - lo) / 3., hi - (hi - lo) / 3.);
                    if at(m) <= at(n) {
                        hi = n;
                    } else {
                        lo = m;
                    }
                }
                best = best.min(at((lo + hi) / 2.)).min(at(0.)).min(at(1.));
                turn += TAU;
            }
        }
        best
    }
}

/// One corner of the mesh: a line of constant x and its angle's number there,
/// in the skin or on the floor.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
struct Corner {
    line: usize,
    turn: usize,
    skin: bool,
}
struct Mesh<'a> {
    cut: &'a Cut<'a>,
    axis: &'a RoundAxis,
    /// The lines, and the angles on each, in one turn, rising.
    xs: Vec<f64>,
    turns: Vec<Vec<f64>>,
    /// The foot of the walls, where the floor is taken from the wall.
    foot: HashMap<(usize, usize), f64>,
    floors: HashMap<(usize, usize), f64>,
    triangles: Vec<[Vec3; 3]>,
}
/// An angle in [0, one turn), on a grid of 1e-9 rad, so the same place a turn
/// on has the same number.
fn once(turn: f64) -> f64 {
    let t = (turn.rem_euclid(TAU) * 1e9).round() / 1e9;
    if t >= TAU - 1e-9 { 0. } else { t }
}
/// Where an edge crosses a line of constant x: its own ends exactly.
fn crossing([a, b]: [Point; 2], x: f64) -> f64 {
    let (a, b) = if a[0] <= b[0] { (a, b) } else { (b, a) };
    if x == a[0] {
        a[1]
    } else if x == b[0] {
        b[1]
    } else {
        a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
    }
}

impl<'a> Mesh<'a> {
    fn build(
        op: &WrapOperation,
        cut: &'a Cut<'a>,
        axis: &'a RoundAxis,
        x_mm: [f64; 2],
        cancel: &impl CancelSignal,
    ) -> Result<SurfaceMesh, String> {
        // The skin's chords are within a quarter of the outline's error of
        // the round bar.
        let sagitta = (cut.error / 4.).min(cut.skin / 100.);
        let step = 2. * metallic::acos(1. - sagitta / cut.skin);
        let around = (TAU / step).ceil().max(24.) as usize;
        let mut xs = x_mm.to_vec();
        let mut reach = [f64::INFINITY, f64::NEG_INFINITY];
        for e in &cut.edges {
            for p in e.skin.iter().chain(&e.foot) {
                let x = p[0].clamp(x_mm[0], x_mm[1]);
                xs.push(x);
                reach = [reach[0].min(x), reach[1].max(x)];
            }
        }
        // The floor bends over about the cutter's radius.
        let across = ((reach[1] - reach[0]) / (cut.radius / 4.)).ceil().max(1.) as usize;
        xs.extend((1..across).map(|k| reach[0] + (reach[1] - reach[0]) * k as f64 / across as f64));
        xs.sort_by(f64::total_cmp);
        xs.dedup();
        let mut turns: Vec<Vec<f64>> = vec![vec![]; xs.len()];
        let edges = |skin: bool| {
            cut.edges
                .iter()
                .map(move |e| if skin { e.skin } else { e.foot })
        };
        for (x, list) in xs.iter().zip(&mut turns) {
            for e in edges(true).chain(edges(false)) {
                let (low, high) = (e[0][0].min(e[1][0]), e[0][0].max(e[1][0]));
                if low == high && low == *x {
                    list.extend([once(e[0][1]), once(e[1][1])]);
                } else if (low..=high).contains(x) {
                    list.push(once(crossing(e, *x)));
                }
            }
            list.sort_by(f64::total_cmp);
            list.dedup();
            let own = list.clone();
            // Even angles between, off the outline's own.
            for k in 0..around {
                let t = TAU * k as f64 / around as f64;
                let near = own
                    .iter()
                    .any(|o| (o - t).abs() < step / 8. || (o - t).abs() > TAU - step / 8.);
                if !near {
                    list.push(once(t));
                }
            }
            list.sort_by(f64::total_cmp);
            list.dedup();
        }
        let mut mesh = Self {
            cut,
            axis,
            xs,
            turns,
            foot: HashMap::new(),
            floors: HashMap::new(),
            triangles: vec![],
        };
        mesh.walls(op)?;
        for line in 0..mesh.xs.len() - 1 {
            if cancel.is_cancelled() {
                return Err("target cancelled".into());
            }
            mesh.strip(op, line, true)?;
            mesh.strip(op, line, false)?;
        }
        let off = mesh.floor_error();
        let error = cut.error + sagitta + off;
        if error > 0.1 {
            return refuse(
                &op.id,
                format!(
                    "the target would be {error:.4} mm off the solid the cutter leaves, above the 0.1 mm a comparison takes; ask for a smaller error_mm, or use a cutter that is smaller against the part"
                ),
            );
        }
        Ok(SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: Arc::new(mesh.triangles),
            surface_error_mm: error,
            source: serde_json::json!({ "wrap": op.id, "walls": "parallel" }),
        })
    }
    fn radius(&mut self, c: Corner) -> f64 {
        if c.skin {
            return self.cut.skin;
        }
        let key = (c.line, c.turn);
        if let Some(r) = self.foot.get(&key) {
            return *r;
        }
        if let Some(r) = self.floors.get(&key) {
            return *r;
        }
        let r = self
            .cut
            .floor([self.xs[c.line], self.turns[c.line][c.turn]]);
        self.floors.insert(key, r);
        r
    }
    fn place(&mut self, c: Corner) -> Vec3 {
        let r = self.radius(c);
        self.axis.tip(&Station::on_centre(
            self.xs[c.line],
            self.turns[c.line][c.turn],
            r,
        ))
    }
    /// A triangle facing `out`.
    fn face(&mut self, corners: [Vec3; 3], out: Vec3) {
        let [a, b, c] = corners;
        if a == b || b == c || c == a {
            return;
        }
        let (u, v): (Vec3, Vec3) = (
            std::array::from_fn(|i| b[i] - a[i]),
            std::array::from_fn(|i| c[i] - a[i]),
        );
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let facing = n[0] * out[0] + n[1] * out[1] + n[2] * out[2];
        self.triangles
            .push(if facing >= 0. { [a, b, c] } else { [a, c, b] });
    }
    /// The number of an angle on a line.
    fn number(&self, line: usize, turn: f64) -> usize {
        let list = &self.turns[line];
        let t = once(turn);
        let k = list.partition_point(|v| *v < t);
        // The angle itself is on the list; a neighbour only by rounding.
        let (before, at) = ((k + list.len() - 1) % list.len(), k % list.len());
        let off = |k: usize| {
            let d = (list[k] - t).abs();
            d.min(TAU - d)
        };
        if off(before) < off(at) { before } else { at }
    }
    /// The corners on a line from one angle up to another, both on it, with
    /// their angles going on from the first.
    fn chain(&self, line: usize, from: f64, to: f64) -> Vec<(usize, f64)> {
        let list = &self.turns[line];
        let (first, last) = (self.number(line, from), self.number(line, to));
        let mut out = vec![(first, from)];
        let whole = to - from > TAU / 2. && first == last;
        if first == last && !whole {
            return out;
        }
        let mut k = first;
        loop {
            k = (k + 1) % list.len();
            let turn = from + once(list[k] - from);
            if k == last {
                out.push((k, to));
                return out;
            }
            out.push((k, turn));
        }
    }
    /// The triangles between a chain on a line and one on the next.
    fn between(&mut self, line: usize, left: &[(usize, f64)], right: &[(usize, f64)], skin: bool) {
        let (mut i, mut j) = (0, 0);
        while i + 1 < left.len() || j + 1 < right.len() {
            let up = if i + 1 == left.len() {
                false
            } else if j + 1 == right.len() {
                true
            } else {
                left[i + 1].1 <= right[j + 1].1
            };
            let (a, b) = (
                Corner {
                    line,
                    turn: left[i].0,
                    skin,
                },
                Corner {
                    line: line + 1,
                    turn: right[j].0,
                    skin,
                },
            );
            let c = if up {
                i += 1;
                Corner {
                    line,
                    turn: left[i].0,
                    skin,
                }
            } else {
                j += 1;
                Corner {
                    line: line + 1,
                    turn: right[j].0,
                    skin,
                }
            };
            let out = self.axis.outward(left[i].1);
            let corners = [self.place(a), self.place(b), self.place(c)];
            self.face(corners, out);
        }
    }
    /// The skin outside the opening, or the floor inside the walls' foot,
    /// between a line and the next, with the bar's end faces along the first
    /// and the last line.
    fn strip(&mut self, op: &WrapOperation, line: usize, skin: bool) -> Result<(), String> {
        let (x0, x1) = (self.xs[line], self.xs[line + 1]);
        let mut across: Vec<([Point; 2], f64, bool)> = self
            .cut
            .edges
            .iter()
            // Where the work meets itself nothing begins or ends.
            .filter(|e| e.drawn)
            .map(|e| if skin { e.skin } else { e.foot })
            .filter(|e| e[0][0].min(e[1][0]) <= x0 && e[0][0].max(e[1][0]) >= x1)
            .map(|e| {
                let middle = (crossing(e, x0) + crossing(e, x1)) / 2.;
                // What is cut is above an edge that runs up the axis.
                (e, once(middle), e[1][0] > e[0][0])
            })
            .collect();
        across.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut spans: Vec<([f64; 2], [f64; 2])> = vec![];
        if across.is_empty() {
            // The whole way round is one or the other.
            let probe = [(x0 + x1) / 2., self.cut.seam.map_or(0., |s| s[0]) + 0.1];
            if self.cut.opened(probe, skin) != skin {
                let from = [self.turns[line][0], self.turns[line + 1][0]];
                spans.push((from, from.map(|t| t + TAU)));
            }
        }
        for k in 0..across.len() {
            let (edge, _, cut_above) = across[k];
            // The skin starts where the cut ends.
            if cut_above == skin {
                continue;
            }
            let (next, _, next_above) = across[(k + 1) % across.len()];
            if next_above != skin {
                return refuse(
                    &op.id,
                    format!(
                        "the work cuts into itself round the part near x {:.4}: two of its walls meet below the surface, or it laps itself by less than a whole cut; leave more between them, or check it against the part's own model",
                        (x0 + x1) / 2.
                    ),
                );
            }
            let from = [crossing(edge, x0), crossing(edge, x1)];
            let to = [crossing(next, x0), crossing(next, x1)];
            // The next edge as many turns on as it takes to be above.
            let rise = |a: f64, b: f64| b + TAU * ((a - b) / TAU).ceil();
            let half = (from[0] + from[1]) / 2.;
            let lift = rise(half, (to[0] + to[1]) / 2.) - (to[0] + to[1]) / 2.;
            spans.push((from, [to[0] + lift, to[1] + lift]));
        }
        let last = self.xs.len() - 2;
        for (from, to) in spans {
            let left = self.chain(line, from[0], to[0]);
            let right = self.chain(line + 1, from[1], to[1]);
            self.between(line, &left, &right, skin);
            for (end, at, chain) in [(0, 0, &left), (last, last + 1, &right)] {
                if line != end {
                    continue;
                }
                for pair in chain.windows(2) {
                    let [a, b] = [pair[0].0, pair[1].0].map(|turn| Corner {
                        line: at,
                        turn,
                        skin,
                    });
                    let (a, b) = (self.place(a), self.place(b));
                    self.end_face(at, a, b);
                }
            }
        }
        Ok(())
    }
    /// The part of an end face between the axis and two corners on its rim.
    fn end_face(&mut self, line: usize, a: Vec3, b: Vec3) {
        let centre = self.axis.tip(&Station::on_centre(self.xs[line], 0., 0.));
        let e = self.axis.direction();
        self.face([centre, a, b], if line == 0 { e.map(|v| -v) } else { e });
    }
    /// The walls, from the skin to the floor's rim. Fixes the rim's distance
    /// from the axis.
    fn walls(&mut self, op: &WrapOperation) -> Result<(), String> {
        // One end of an edge to the other: shares of it and the corners.
        let along = |mesh: &Self, e: [Point; 2]| -> Vec<(f64, usize, usize)> {
            let line = |x: f64| mesh.xs.partition_point(|v| *v < x);
            let (first, last) = (line(e[0][0]), line(e[1][0]));
            if e[0] == e[1] {
                let turn = mesh.number(first, e[0][1]);
                return vec![(0., first, turn), (1., first, turn)];
            }
            let mut out = vec![];
            if first == last {
                let (low, high) = (e[0][1].min(e[1][1]), e[0][1].max(e[1][1]));
                for (turn, t) in mesh.chain(first, low, high) {
                    out.push(((t - e[0][1]) / (e[1][1] - e[0][1]), first, turn));
                }
                if e[1][1] < e[0][1] {
                    out.reverse();
                }
                return out;
            }
            let lines: Vec<usize> = if first < last {
                (first..=last).collect()
            } else {
                (last..=first).rev().collect()
            };
            for l in lines {
                let x = mesh.xs[l];
                out.push((
                    (x - e[0][0]) / (e[1][0] - e[0][0]),
                    l,
                    mesh.number(l, crossing(e, x)),
                ));
            }
            out
        };
        let cut = self.cut;
        let mut strips = vec![];
        for e in &cut.edges {
            if !e.drawn {
                continue;
            }
            let (skin, foot) = (along(&*self, e.skin), along(&*self, e.foot));
            for (s, line, turn) in &foot {
                let r = e.foot_r[0] + s * (e.foot_r[1] - e.foot_r[0]);
                // Two edges meet at a corner with one radius.
                self.foot.insert((*line, *turn), r.min(cut.skin));
            }
            strips.push((e, skin, foot));
        }
        for (e, skin, foot) in strips {
            let ends = [0, self.xs.len() - 1];
            for (k, l) in [(0, 0), (skin.len() - 1, foot.len() - 1)] {
                // A wall that runs off the bar closes its end face.
                if ends.contains(&skin[k].1) && skin[k].1 == foot[l].1 {
                    let (a, b) = self.rung(&skin[k], &foot[l]);
                    self.end_face(skin[k].1, a, b);
                }
            }
            let d = [e.skin[1][0] - e.skin[0][0], e.skin[1][1] - e.skin[0][1]];
            let (mut i, mut j) = (0, 0);
            while i + 1 < skin.len() || j + 1 < foot.len() {
                let (a, b) = self.rung(&skin[i], &foot[j]);
                let on_skin =
                    j + 1 == foot.len() || (i + 1 < skin.len() && skin[i + 1].0 <= foot[j + 1].0);
                let c = if on_skin {
                    i += 1;
                    self.rung(&skin[i], &foot[j]).0
                } else {
                    j += 1;
                    self.rung(&skin[i], &foot[j]).1
                };
                // Into what is cut: to the edge's left.
                let turn = e.skin[0][1] + skin[i].0 * d[1];
                let (along, round) = (self.axis.direction(), self.axis.round(turn));
                let left = [-cut.skin * d[1], d[0]];
                let out = std::array::from_fn(|n| left[0] * along[n] + left[1] * round[n]);
                self.face([a, b, c], out);
            }
        }
        if self
            .triangles
            .iter()
            .flatten()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return refuse(&op.id, "the target's walls could not be built".into());
        }
        Ok(())
    }
    /// The skin's and the foot's corner of a wall.
    fn rung(&mut self, skin: &(f64, usize, usize), foot: &(f64, usize, usize)) -> (Vec3, Vec3) {
        (
            self.place(Corner {
                line: skin.1,
                turn: skin.2,
                skin: true,
            }),
            self.place(Corner {
                line: foot.1,
                turn: foot.2,
                skin: false,
            }),
        )
    }
    /// The most a floor facet is off the floor, measured at its middle.
    fn floor_error(&self) -> f64 {
        let mut off = 0f64;
        for t in &self.triangles {
            let r = t.map(|p| self.axis.locate(p)[2]);
            // Facets with every corner on the floor: a wall has one in the
            // skin, an end face one on the axis.
            if r.iter()
                .any(|r| *r >= self.cut.skin - 1e-9 || *r < self.cut.tip / 2.)
            {
                continue;
            }
            let middle: Vec3 = std::array::from_fn(|i| (t[0][i] + t[1][i] + t[2][i]) / 3.);
            let [x, turn, r] = self.axis.locate(middle);
            off = off.max((self.cut.floor([x, turn]) - r).abs());
        }
        off
    }
}
impl Cut<'_> {
    /// Whether a place, in the turn that starts at the seam, is inside the
    /// opening (or the walls' foot).
    fn opened(&self, p: Point, skin: bool) -> bool {
        enclosed(
            self.edges
                .iter()
                .map(|e| if skin { e.skin } else { e.foot }),
            p,
        )
    }
}
/// Whether closed outlines hold a point: an odd number of them pass above it.
pub(super) fn enclosed(edges: impl Iterator<Item = [Point; 2]>, p: Point) -> bool {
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
