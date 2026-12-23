//! Multi-axis contouring: a cutter led along an edge or a curve on the part
//! with an axis field (#6; `docs/multi-axis.md` 8.7).
//!
//! The curve is a pass of the contact point like any other, so everything
//! of `finish` holds for it: the normal is that of the face being cut (or
//! the one given with the curve, as on a sharp edge to be broken), the tip
//! follows from it, and every move is proven against the part. With a rest
//! threshold it is cut only where the stock still stands: the clean-up of an
//! inside corner a larger cutter left.
use super::{
    field::AxisField,
    finish::{AxisMachine, MultiaxisFinishOperation, MultiaxisPlan, Unreachable},
    passes::{ContactCurve, ContactPattern},
};
use crate::{
    motion::{Coolant, Vec3},
    stock::{CancelSignal, Stock, StockSpec},
    surface::SurfaceMesh,
    tool::ToolAssembly,
};
use serde::{Deserialize, Serialize};

fn is_zero(v: &f64) -> bool {
    *v == 0.
}
fn is_false(v: &bool) -> bool {
    !*v
}
fn is_refuse(v: &Unreachable) -> bool {
    *v == Unreachable::Refuse
}

/// The fields it shares with [`MultiaxisFinishOperation`] mean the same.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MultiaxisContourOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    /// The face being cut along the curves.
    pub surface: G,
    #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
    pub part: Option<G>,
    /// Curves on that face, each followed from its first point.
    pub curves: Vec<ContactCurve>,
    pub axis: AxisField,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub avoid_tilt_deg: f64,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub max_deviation_deg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_turn_deg_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<Box<AxisMachine>>,
    #[serde(default, skip_serializing_if = "is_refuse")]
    pub unreachable: Unreachable,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_threshold_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_within_mm: Option<f64>,
    /// Follow the curves from their last points.
    #[serde(default, skip_serializing_if = "is_false")]
    pub reverse: bool,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub stock_to_leave_mm: f64,
    pub path_error_mm: f64,
    pub clearance_mm: f64,
    pub retract_mm: f64,
    pub clearance_z_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub tolerance_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
}
impl<G> MultiaxisContourOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<MultiaxisContourOperation<H>, E> {
        Ok(MultiaxisContourOperation {
            surface: f(self.surface)?,
            part: self.part.map(&mut *f).transpose()?,
            id: self.id,
            tool: self.tool,
            curves: self.curves,
            axis: self.axis,
            avoid_tilt_deg: self.avoid_tilt_deg,
            max_deviation_deg: self.max_deviation_deg,
            max_turn_deg_mm: self.max_turn_deg_mm,
            machine: self.machine,
            unreachable: self.unreachable,
            rest_threshold_mm: self.rest_threshold_mm,
            link_within_mm: self.link_within_mm,
            reverse: self.reverse,
            stock_to_leave_mm: self.stock_to_leave_mm,
            path_error_mm: self.path_error_mm,
            clearance_mm: self.clearance_mm,
            retract_mm: self.retract_mm,
            clearance_z_mm: self.clearance_z_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
        })
    }
}
impl MultiaxisContourOperation {
    /// The same cut as passes over the surface.
    fn passes(self) -> MultiaxisFinishOperation {
        MultiaxisFinishOperation {
            id: self.id,
            tool: self.tool,
            surface: self.surface,
            part: self.part,
            pattern: ContactPattern::Curves {
                curves: self.curves,
            },
            stepover_mm: None,
            scallop_height_mm: None,
            max_stepover_mm: None,
            axis: self.axis,
            avoid_tilt_deg: self.avoid_tilt_deg,
            max_deviation_deg: self.max_deviation_deg,
            max_turn_deg_mm: self.max_turn_deg_mm,
            machine: self.machine,
            unreachable: self.unreachable,
            rest_threshold_mm: self.rest_threshold_mm,
            link_within_mm: self.link_within_mm,
            one_way: true,
            reverse: self.reverse,
            stock_to_leave_mm: self.stock_to_leave_mm,
            path_error_mm: self.path_error_mm,
            clearance_mm: self.clearance_mm,
            retract_mm: self.retract_mm,
            clearance_z_mm: self.clearance_z_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
        }
    }
    /// The plan, against the stock left by the operations before it where
    /// there is one (rest contouring needs it).
    pub fn plan(
        self,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<MultiaxisPlan, String> {
        MultiaxisPlan::plan(
            self.passes(),
            "multiaxis_contour",
            assembly,
            spec,
            stock,
            initial,
            first_id,
            cancel,
        )
    }
}
