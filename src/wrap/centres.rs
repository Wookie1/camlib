//! Where a wrapped operation's cutter goes at its deepest, for the solid it
//! leaves (`envelope`): from the drawing where that says it, from the plan
//! where the work itself chooses places the drawing does not give (the leads
//! and tabs of a contour, the pass round radial walls, the carve of a V).
//! What comes from a plan is held to the drawing before it is used: no
//! centre may cut into what the drawing keeps, and every place of its edge
//! that the cutter can reach must be reached. So a plan that strays is
//! refused here and never becomes its own target.
use super::{
    Walls, WrapOperation, WrapPlan, WrapWork, envelope, radial, refuse, scaled_region, target,
};
use crate::{
    Point,
    contour::Boundaries,
    operation::OperationPlan,
    planar::{ConstructionOptions, PlanarRegion, PreparedRegion},
    pocket::Stroke,
    rotary::Station,
    stock::{CancelSignal, Stock, StockSpec, SweepOptions},
    tool::{CutterShape, PreparedCutter, ToolAssembly},
};

/// A work's cutter and its places, and the bar's skin over the work.
pub(super) struct Places {
    pub run: envelope::Run,
    pub skin: f64,
}

/// `chord`: how far arcs of the drawing and of the plan may be from the
/// chords they are taken as.
pub(super) fn places(
    op: &WrapOperation,
    assembly: &ToolAssembly,
    x_mm: [f64; 2],
    chord: f64,
    cancel: &impl CancelSignal,
) -> Result<Places, String> {
    let tool = assembly.prepare()?;
    let cutter = tool.cutter();
    let skin = op.radius_mm + op.work.top(op.stock_radius_mm - op.radius_mm);
    let mut run = envelope::Run {
        cutter: cutter.definition().clone(),
        moves: vec![],
        areas: vec![],
    };
    let radial = matches!(op.walls, Walls::Radial { .. });
    match (&*op.work, op.work.pocket()) {
        (WrapWork::Trace(_), _) | (_, Some(_)) if !radial => {
            let (tip, centres, filled) = target::drawn_centres(op, cutter, x_mm, chord, cancel)?;
            run.moves = on_centre(&centres, tip);
            if filled {
                run.areas.push((tip, centres));
            }
            return Ok(Places { run, skin });
        }
        (_, Some(p)) => {
            // Up to the outline at the floor on centre, then the walls.
            let tip = op.radius_mm + p.floor_z_mm + p.bottom_allowance_mm;
            let radius = cutter.definition().diameter_mm / 2.;
            let (plane, _, _) = WrapPlan::plane(op, cutter)?;
            let (_, rings) = target::pocket_centres(op, p, radius, plane, chord)?;
            let centres: Vec<[Point; 2]> = rings
                .iter()
                .flat_map(|ring| target::sides(ring))
                .map(|ends| ends.map(|q| [q[0], q[1] / plane]))
                .collect();
            run.moves = on_centre(&centres, tip);
            run.areas.push((tip, centres));
        }
        _ => run.moves = planned(op, assembly, chord, cancel)?,
    }
    for pass in radial::passes(op, cutter, cancel)? {
        let mut from = pass.start;
        run.moves.push([pass.lead, pass.start]);
        for to in pass.round {
            run.moves.push([from, to]);
            from = to;
        }
    }
    hold_to_drawing(op, cutter, &run, skin, x_mm, chord)?;
    Ok(Places { run, skin })
}

fn on_centre(centres: &[[Point; 2]], tip: f64) -> Vec<[Station; 2]> {
    centres
        .iter()
        .map(|ends| ends.map(|p| Station::on_centre(p[0], p[1], tip)))
        .collect()
}

/// The box of a work's drawing in the unwrapped plane: least x and y, then
/// greatest.
pub(super) fn extent(op: &WrapOperation) -> Result<[f64; 4], String> {
    let named = |e: String| format!("wrap {}: {e}", op.id);
    let mut e = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for s in op.work.strokes().map_err(named)? {
        let b = s.curve(0.).prepare(0.01).map_err(named)?.bounds();
        e = [
            e[0].min(b.min[0]),
            e[1].min(b.min[1]),
            e[2].max(b.max[0]),
            e[3].max(b.max[1]),
        ];
    }
    if !e.iter().all(|v| v.is_finite()) {
        return refuse(&op.id, "the work has no drawing".into());
    }
    Ok(e)
}

/// The work's own plan in the unwrapped plane, over a full bar: every move
/// below the bar's skin, as straight joint moves.
fn planned(
    op: &WrapOperation,
    assembly: &ToolAssembly,
    chord: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<[Station; 2]>, String> {
    let named = |e: String| format!("wrap {}: target: {e}", op.id);
    let tool = assembly.prepare()?;
    let (plane, _, _) = WrapPlan::plane(op, tool.cutter())?;
    let share = WrapPlan::share(op);
    let scale = plane / op.radius_mm;
    let flat = op.work.scaled(scale, share, share)?;
    let e = extent(op)?;
    let beyond = op.work.beyond(assembly.cutter.diameter_mm);
    let top = op.work.top(op.stock_radius_mm - op.radius_mm);
    // Coarse: these moves are the same whatever stock is there, and a sweep
    // is only what the plan waits for.
    let span = [
        e[2] - e[0] + 2. * beyond,
        (e[3] - e[1]) * scale + 2. * beyond,
    ];
    let min = [e[0] - beyond, e[1] * scale - beyond, -op.radius_mm];
    let mut stock = Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: min,
        max_mm: [min[0] + span[0], min[1] + span[1], top],
        cell_size_mm: span[0].max(span[1]) / 24.,
        max_cells: 10_000,
    })
    .map_err(named)?;
    // What it leaves is asked, not whether it may come down there: a cutter
    // that needs its tip cleared had it cleared.
    let mut assembly = assembly.clone();
    assembly.cutter.center_cutting = true;
    let start = [e[0], e[1] * scale, op.work.common().clearance_z];
    let mut plan = OperationPlan::prepare_with_stock(flat, &assembly, &stock, start, 1, cancel)
        .map_err(named)?;
    let mut out = vec![];
    while let Some(m) = plan
        .next_motion_with_stock(&stock, cancel)
        .map_err(named)?
    {
        let options = SweepOptions {
            max_cell_visits: 1_000_000_000,
            ..Default::default()
        };
        let delta = stock
            .preview_sweep(&tool, &m, 1., options, cancel)
            .map_err(named)?;
        stock.apply_delta(&delta).map_err(named)?;
        plan.take_events();
        let (start, end) = (m.curve.start(), m.curve.end());
        if start[2].min(end[2]) >= top {
            continue;
        }
        let place = |p: [f64; 3]| Station::on_centre(p[0], p[1] / plane, op.radius_mm + p[2]);
        if start[0] == end[0] && start[1] == end[1] {
            // Up or down the tool: its lowest place holds all the others.
            let low = place(if start[2] < end[2] { start } else { end });
            out.push([low, low]);
            continue;
        }
        let curve = m.curve.prepare(chord.min(0.1)).map_err(named)?;
        let count = (curve.chord_error(1.) / chord).sqrt().ceil().max(1.) as usize;
        let mut from = place(start);
        for k in 1..=count {
            let to = place(
                curve
                    .position(k as f64 / count as f64)
                    .map_err(named)?,
            );
            out.push([from, to]);
            from = to;
        }
    }
    if out.is_empty() {
        return refuse(&op.id, "the work cuts nothing".into());
    }
    Ok(out)
}

/// The edge a work leaves, and how its cutter meets it.
struct Edge<'a> {
    region: &'a PlanarRegion,
    /// The radius the plan's y is arc length at (7.2): in that plane what
    /// the cutter covers is its own disc.
    plane: f64,
    boundaries: Boundaries,
    /// The cutter is on the drawing's inside.
    inside: bool,
    /// From the drawn outline to the edge, toward the cutter.
    off: f64,
    /// The cutter's radius where it makes the edge; none for a V, which
    /// comes to every place at some depth.
    radius: Option<f64>,
    /// The distances from the rotary axis the edge is looked at.
    at: Vec<f64>,
    /// What the plan may stay short of the edge by, and pass it.
    short: f64,
    past: f64,
    /// Every place the cutter can reach is to be cut: no tabs, no areas that
    /// are kept out of.
    whole: bool,
}

fn edge<'a>(
    op: &'a WrapOperation,
    cutter: &PreparedCutter,
    chord: f64,
) -> Result<Option<Edge<'a>>, String> {
    let radius = cutter.definition().diameter_mm / 2.;
    let (plane, slant, held) = WrapPlan::plane(op, cutter)?;
    let share = WrapPlan::share(op);
    let top = op.radius_mm + op.work.top(op.stock_radius_mm - op.radius_mm);
    let floor = op.radius_mm + op.work.floor().unwrap_or(0.);
    let path = op.tolerance_mm / 2. + chord;
    let open = |l: &Option<crate::limits::Limits>| {
        l.as_ref().is_none_or(crate::limits::Limits::is_empty)
    };
    // Drawn as arc length at the wrap radius, met at another.
    let scale = |r: f64, width: f64| (r / op.radius_mm - 1.).abs() * width;
    let made = |region, boundaries, inside, off| Edge {
        region,
        plane,
        boundaries,
        inside,
        off,
        radius: Some(radius),
        at: vec![],
        short: path + 4. * share + slant,
        past: path,
        whole: true,
    };
    let mut out = match &*op.work {
        WrapWork::Trace(_) => return Ok(None),
        WrapWork::Pocket(_) | WrapWork::AdaptivePocket(_) => {
            let Some(p) = op.work.pocket() else {
                return Ok(None);
            };
            let mut out = made(&p.region, Boundaries::All, true, p.radial_allowance_mm);
            out.whole = open(&p.limits);
            out
        }
        WrapWork::Contour(p) => {
            let mut out = made(&p.region, p.boundaries, false, p.radial_allowance_mm);
            out.short += p.boundary_tolerance_mm;
            out.whole = open(&p.limits) && p.tabs.is_none() && p.protect.is_none();
            out
        }
        WrapWork::Chamfer(p) => {
            let CutterShape::Chamfer {
                tip_diameter_mm, ..
            } = cutter.definition().shape
            else {
                return Ok(None);
            };
            let mut out = made(&p.region, p.boundaries, false, -p.width_mm);
            let reach = tip_diameter_mm / 2. + p.tip_clearance_mm + p.width_mm;
            out.radius = Some(reach);
            out.at = vec![top];
            out.short += p.boundary_tolerance_mm + scale(top, reach);
            out.past += scale(top, reach);
            out.whole = open(&p.limits);
            out
        }
        WrapWork::VCarve(p) => {
            let mut out = made(&p.region, Boundaries::All, true, 0.);
            out.radius = None;
            out.at = vec![top];
            // The carve runs straight from one of its samples to the next.
            out.short += scale(top, radius) + p.sample_mm / 2.;
            out.past += scale(top, radius);
            out.whole = open(&p.limits);
            out
        }
    };
    if let Walls::Radial { .. } = op.walls {
        // The whole wall, from its foot to its head. An allowance round the
        // part is one of the wall's middle.
        let off = radial::deviation(op, cutter)?;
        out.at = vec![floor, (floor + top) / 2., top];
        out.short += 2. * off + out.off * (top / floor - 1.);
        out.past += 2. * off;
    } else if out.at.is_empty() {
        // Where the flank is at its full width: the flat end is a plane, and
        // its rim is this far from the axis.
        let foot = metallic::hypot(floor + cutter.widest_height(), radius) + chord;
        if foot > top {
            // Too shallow to have a wall: nothing past the edge, still.
            out.at = vec![held.min(top)];
            out.whole = false;
        } else {
            out.at = vec![held.max(foot).min(top)];
        }
        if radius < held {
            let off = super::wall_deviation(radius, held, out.at[0]).abs();
            out.short += off;
            out.past += off;
        }
    }
    Ok(Some(out))
}

/// Refuses places that cut into what the drawing keeps, or that leave a
/// reachable part of its edge standing.
fn hold_to_drawing(
    op: &WrapOperation,
    cutter: &PreparedCutter,
    run: &envelope::Run,
    skin: f64,
    x_mm: [f64; 2],
    chord: f64,
) -> Result<(), String> {
    let Some(edge) = edge(op, cutter, chord)? else {
        return Ok(());
    };
    let named = |e: String| format!("wrap {}: target: {e}", op.id);
    let cuts = envelope::Cuts::new(std::slice::from_ref(run), skin, x_mm, chord, chord / 4.)
        .map_err(named)?;
    let region: PreparedRegion = scaled_region(edge.region, edge.plane / op.radius_mm, chord)
        .prepare(ConstructionOptions {
            tolerance_mm: (chord / 4.).clamp(1e-7, 0.01),
        })
        .map_err(named)?;
    let mut strokes: Vec<Stroke> = vec![];
    for c in &region.definition().components {
        if edge.boundaries != Boundaries::Holes {
            strokes.extend(Stroke::from_boundary(&c.outer));
        }
        if edge.boundaries != Boundaries::Outer {
            strokes.extend(c.holes.iter().flat_map(Stroke::from_boundary));
        }
    }
    let long: f64 = strokes.iter().map(crate::profiles::stroke_length).sum();
    let step = (long / 2000.).max(0.25);
    for s in &strokes {
        let count = (crate::profiles::stroke_length(s) / step).ceil().max(1.) as usize;
        for k in 0..count {
            let p = crate::profiles::stroke_point(s, (k as f64 + 0.5) / count as f64);
            // The drawing's inside is to the left of its outlines.
            let ahead = match s.arc {
                None => [s.b[0] - s.a[0], s.b[1] - s.a[1]],
                Some((c, sweep)) => [
                    -(p[1] - c[1]) * sweep.signum(),
                    (p[0] - c[0]) * sweep.signum(),
                ],
            };
            let size = metallic::hypot(ahead[0], ahead[1]);
            if size == 0. {
                continue;
            }
            let side = if edge.inside { 1. } else { -1. };
            let out = [-side * ahead[1] / size, side * ahead[0] / size];
            let q = [p[0] + edge.off * out[0], p[1] + edge.off * out[1]];
            if q[0] <= x_mm[0] || q[0] >= x_mm[1] {
                continue;
            }
            // Whether the cutter fits against the edge here, clear of the
            // rest of the outline.
            let reached = match edge.radius {
                _ if !edge.whole => false,
                None => true,
                Some(radius) => {
                    let gap = radius + edge.off;
                    let c = [p[0] + gap * out[0], p[1] + gap * out[1]];
                    region
                        .query(c)
                        .map_err(named)?
                        .signed_clearance_mm
                        .is_some_and(|d| side * d >= gap - chord)
                }
            };
            for r in &edge.at {
                let turn = q[1] / edge.plane;
                let left = cuts.left_at(q[0], turn, *r);
                let place = || {
                    format!(
                        "near x {:.4}, {:.4}° round, {r:.4} mm from the axis",
                        q[0],
                        turn.to_degrees()
                    )
                };
                if left < -edge.past {
                    return refuse(
                        &op.id,
                        format!(
                            "its plan cuts {:.4} mm into what the drawing keeps {}, more than the {:.4} mm its tolerances allow; no target is made of it",
                            -left,
                            place(),
                            edge.past
                        ),
                    );
                }
                if reached && left > edge.short {
                    return refuse(
                        &op.id,
                        format!(
                            "its plan stays {left:.4} mm off the drawing's edge {}, more than the {:.4} mm its tolerances allow, where the cutter fits; no target is made of it",
                            place(),
                            edge.short
                        ),
                    );
                }
            }
        }
    }
    Ok(())
}
