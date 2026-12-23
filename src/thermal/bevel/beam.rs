//! A beam's cut through tri-dexel stock.
//!
//! The beam cuts below its nozzle, through everything on its line: a
//! cylinder of the kerf's width from the nozzle, along the tool's axis, to
//! beyond the sheet. Told of its far end it is a flat cutter that long, the
//! nozzle and the torch's body above it where a cutter has its shank and
//! holder, so the sheet loses it through the one kernel that sweeps a tilted
//! or turning tool (`docs/multi-axis.md` 5.7), whose bounds hold for it
//! unchanged. The torch itself must stay off the sheet, as any holder.
use crate::{
    dexel::{DexelDelta, DexelStock},
    kinematics::PoseMove,
    motion::{AxisLaw, Curve, Motion, MoveKind, Vec3},
    stock::{CancelSignal, SweepOptions},
    tool::{Cutter, CutterShape, HolderSection, PreparedAssembly, ToolAssembly},
};

/// Stretches a move is looked at in to find how far it leans.
const STRETCHES: usize = 16;

/// The torch as a flat cutter whose cutting length is its beam, `length_mm`
/// long from the nozzle down.
pub(super) fn cylinder(torch: &ToolAssembly, length_mm: f64) -> ToolAssembly {
    let cutter = &torch.cutter;
    ToolAssembly {
        id: torch.id.clone(),
        cutter: Cutter {
            shape: CutterShape::Flat,
            cutting_length_mm: length_mm,
            overall_length_mm: length_mm + cutter.overall_length_mm,
            center_cutting: true,
            neck: None,
            ..cutter.clone()
        },
        stickout_mm: length_mm + torch.stickout_mm,
        gauge_length_mm: length_mm + torch.gauge_length_mm,
        holders: torch
            .holders
            .iter()
            .map(|h| HolderSection {
                z_min_mm: length_mm + h.z_min_mm,
                z_max_mm: length_mm + h.z_max_mm,
                ..h.clone()
            })
            .collect(),
    }
}

/// The change `fraction` of a beam tool's move makes to tri-dexel stock:
/// `pose` is the nozzle's motion in the stock's coordinates, `motion` what it
/// belongs to. A move that does not cut (a rapid, a mark) removes nothing; a
/// mark is held to whole sheet as on a height field.
pub fn beam_sweep(
    stock: &DexelStock,
    torch: &PreparedAssembly,
    motion: &Motion,
    pose: &PoseMove,
    fraction: f64,
    options: SweepOptions,
    cancel: &impl CancelSignal,
) -> Result<DexelDelta, String> {
    let definition = torch.definition();
    if definition.cutter.shape != CutterShape::Beam {
        return Err("a beam's sweep needs a beam tool (camlib.tools.Torch or LaserHead)".into());
    }
    let radius = definition.cutter.diameter_mm / 2.;
    if !motion.kind.cuts() {
        if motion.kind == MoveKind::Mark {
            stock
                .view()
                .preview_sweep(torch, motion, fraction, options, cancel)?;
        }
        // Nothing is removed: the kernel's own empty change, for a rapid of
        // the same number.
        let from = motion.curve.start();
        let still = Motion {
            kind: MoveKind::Rapid,
            feed_mm_min: None,
            curve: Curve::Line {
                start: from,
                end: [from[0], from[1], from[2] + 1.],
            },
            axis: AxisLaw::Fixed,
            ..motion.clone()
        };
        let flat = cylinder(definition, 1.).prepare()?;
        return stock.preview_sweep(&flat, &still, fraction, options, cancel);
    }
    // The beam's length: to beyond the bottom of the stock from the highest
    // the nozzle is, where the beam leans most.
    let (mut upright, mut top) = (1_f64, f64::NEG_INFINITY);
    for k in 0..STRETCHES {
        let piece = pose.piece(
            k as f64 / STRETCHES as f64,
            (k + 1) as f64 / STRETCHES as f64,
        )?;
        let z = piece.axis[2].clamp(-1., 1.);
        let (sin, cos) = metallic::sincos(piece.axis_error_rad);
        upright = upright.min(z * cos - (1. - z * z).max(0.).sqrt() * sin);
        top = top.max(piece.start.tip[2].max(piece.end.tip[2]) + piece.tip_error_mm);
    }
    // Numeric safety, not a machine's limit: about 87 degrees.
    if upright < 0.05 {
        return Err(format!(
            "motion {} ({}): the beam leans too near to level to pass through the sheet",
            motion.id, motion.operation
        ));
    }
    let bottom = stock.spec().min_mm[2];
    let length = ((top - bottom).max(0.) + radius) / upright + 2. * radius;
    let flat = cylinder(definition, length).prepare()?;
    let ends = [pose.pose(0.)?, pose.pose(0.5)?, pose.pose(1.)?];
    let drop = |p: Vec3| [p[0], p[1], p[2] - length];
    // A straight-down beam in the program's own coordinates is a flat cutter
    // along +Z, which the three-axis kernel sweeps exactly along arcs too.
    let mid = motion.curve.prepare(options.tolerance_mm)?.position(0.5)?;
    if motion.axis.is_fixed()
        && ends.iter().all(|p| p.axis == [0., 0., 1.])
        && ends[0].tip == motion.curve.start()
        && ends[1].tip == mid
        && ends[2].tip == motion.curve.end()
    {
        let curve = match motion.curve.clone() {
            Curve::Line { start, end } => Curve::Line {
                start: drop(start),
                end: drop(end),
            },
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => Curve::Arc {
                start: drop(start),
                end: drop(end),
                center: drop(center),
                plane,
                sweep_rad,
            },
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => Curve::Helix {
                start: drop(start),
                end: drop(end),
                center: drop(center),
                plane,
                sweep_rad,
            },
        };
        let lowered = Motion {
            curve,
            ..motion.clone()
        };
        return stock.preview_sweep(&flat, &lowered, fraction, options, cancel);
    }
    stock.preview_sweep_pose(
        &flat,
        motion,
        &pose.from_tip(-length),
        fraction,
        options,
        cancel,
    )
}
