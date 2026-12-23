//! The solid wrapped work leaves of a round bar (`docs/multi-axis.md` 7.3,
//! 7.4): what the stock is checked against. Its cutters' places come from
//! the drawing, or from a plan held to it (`centres`); its mesh is proven
//! against every one of them (`envelope`), and the error it states is what
//! was proven, not what was measured.
use super::{Walls, WrapOperation, centres, envelope, refuse};
use crate::{stock::CancelSignal, surface::SurfaceMesh, tool::ToolAssembly};
use std::sync::Arc;

/// The bar with the wrapped work cut from it, as a closed mesh in the setup's
/// coordinates. Every point of the bar farther than `error_mm` from the mesh
/// is on the side of it that it is of the solid: that is the error it states.
/// `x_mm`: the bar's ends along the axis. The bar is round, of the work's own
/// top radius. (A piece the work cuts loose all round is no part of it.)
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
    let named = |e: String| format!("wrap {}: {e}", op.id);
    let axis = op.axis.prepare().map_err(named)?;
    if let Some((other, _)) = before.iter().find(|(o, _)| o.axis != op.axis) {
        return refuse(
            &op.id,
            format!(
                "{} is wrapped round another axis: one target is of one bar",
                other.id
            ),
        );
    }
    let shares = envelope::Shares::of(error_mm);
    let mut runs = vec![];
    let mut skin = 0f64;
    let all = before.iter().map(|work| (&work.0, &work.1));
    for (o, a) in all.chain(std::iter::once((op, assembly))) {
        let places = centres::places(o, a, x_mm, &shares, cancel)?;
        skin = skin.max(places.skin);
        runs.push(places.run);
    }
    let cuts = envelope::Cuts::new(&runs, skin, x_mm, &shares).map_err(named)?;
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
