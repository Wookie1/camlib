//! The machine round a five-axis cut: its bodies, the tool and what holds the
//! part, at the joints that put the tool where a contact wants it.
//!
//! Planning asks this of every place it sets the tool, so that a lean that
//! would bring the spindle head to the platter is not taken. The question and
//! its answer are those of the check of the finished program
//! (`machine::Prepared::check_joint_move`), of a pose instead of a move, with
//! the operation's own clearance round it; that check still has the last word,
//! over the moves between.

use super::finish::AxisMachine;
use crate::{
    indexed::angles,
    kinematics::{Joints, PreparedKinematics},
    machine::Prepared,
    motion::Vec3,
    stock::CancelSignal,
    tool::{PreparedAssembly, ToolAssembly},
};
use std::f64::consts::TAU;

/// A machine's bodies with one tool in its spindle.
pub struct MachineBodies {
    model: Prepared,
    /// The machine in the setup's coordinates.
    machine: PreparedKinematics,
    gauge_mm: f64,
    /// How far the bodies stay from each other: every linear axis may be off
    /// by so much either way.
    clearance_mm: f64,
}

impl MachineBodies {
    /// None on a machine whose bodies are not declared.
    pub fn new(
        machine: &AxisMachine,
        tool: &ToolAssembly,
        clearance_mm: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Self>, String> {
        let Some(model) = &machine.model else {
            return Ok(None);
        };
        if model.kinematics.as_ref() != Some(&machine.kinematics) {
            return Err(
                "the machine model's kinematics differ from the machine's own; give both the same"
                    .into(),
            );
        }
        Ok(Some(Self {
            model: model.prepare(cancel)?,
            machine: machine.prepare()?,
            gauge_mm: tool.gauge_length_mm,
            clearance_mm,
        }))
    }

    /// Which two bodies are in each other's way with the tool set so (tip and
    /// axis, setup coordinates), and at which joint angles. None where the
    /// machine has a way to stand there with everything clear.
    pub fn in_the_way(
        &self,
        tool: &PreparedAssembly,
        (tip, axis): (Vec3, Vec3),
        cancel: &impl CancelSignal,
    ) -> Result<Option<String>, String> {
        let mut why = None;
        let mut seen: Vec<[f64; 2]> = vec![];
        for found in self.machine.reach_axis(axis, [0.; 2])? {
            // A whole turn more is the same place.
            let at = found.rotary_rad;
            let same = |other: &[f64; 2]| {
                (0..2).all(|k| {
                    let turns = (at[k] - other[k]) / TAU;
                    (turns - turns.round()).abs() < 1e-9
                })
            };
            if seen.iter().any(same) {
                continue;
            }
            seen.push(at);
            let there = self.machine.linear(tip, &at, self.gauge_mm);
            let [from, to] = [-self.clearance_mm, self.clearance_mm].map(|off| Joints {
                linear_mm: there.map(|v| v + off),
                rotary_rad: at,
            });
            // Each axis on its own between the two: all of the box round the
            // place.
            let report =
                self.model
                    .check_joint_move(&from, &to, self.gauge_mm, tool, None, true, cancel)?;
            let place = angles(self.machine.declared(), &at);
            let here = match (report.contact, report.uncertain) {
                (Some(c), _) => format!(
                    "{} and {} would meet, or come within {} mm of each other, at {place}",
                    c.first, c.second, self.clearance_mm
                ),
                (None, Some(unsure)) => unsure,
                (None, None) => return Ok(None),
            };
            why.get_or_insert(here);
        }
        Ok(why.map(|why| {
            format!(
                "{why}: use a longer tool or holder, place the part farther from what is in the way, or lean the tool another way"
            )
        }))
    }
}
