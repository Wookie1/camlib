//! One setup at an angle, posted on a machine whose rotary axes carry the
//! work (#2, #3; `docs/multi-axis.md`, 6.4).
//!
//! The program positions the rotary axes once, with the spindle clear, and
//! then holds them. With every rotary axis under the part the spindle stays
//! upright, so the setup's own Z is the machine's Z and its XY plane the
//! machine's, turned: lines, G17 arcs, drilling cycles and the length offset
//! are three-axis words. The post writes the setup turned and shifted into
//! the words of the work offset (the stored offset is not touched); what the
//! decoder reads back is placed in the setup again, and each point is held
//! against the machine's own forward map from the words and the angles the
//! program states.
//!
//! Setups that turn the tool while it cuts, heads and the controls' plane
//! functions are posted by the Python posts (`camlib.multiaxis_post`).
use super::controller::Controller;
use super::machine::{Machine, letter};
use crate::kinematics::{Joints, PreparedKinematics, Side, angle_between};
use crate::motion::{Curve, Event, Motion, Plane, Program, Vec3, WorkFrame};
use serde::{Deserialize, Serialize};

/// How each rotary word is read: one rule for all, or one for each joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Reading {
    All(String),
    Each(Vec<String>),
}
impl Reading {
    fn of(&self, joint: usize) -> Option<&str> {
        match self {
            Self::All(v) => Some(v),
            Self::Each(v) => v.get(joint).map(String::as_str),
        }
    }
}

/// `camlib.post.RotaryWords`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryWords {
    pub decimals: u32,
    pub axis_tolerance_deg: f64,
    pub reading: Reading,
    pub modes: Vec<String>,
    pub rapids: String,
    pub tool_centre_law: Option<String>,
    pub tool_centre_deviation_mm: f64,
    pub tool_centre_at_zero: bool,
    pub tool_centre_rapids: bool,
    pub pole_limit_deg: Option<f64>,
    pub inverse_time: Option<String>,
    pub inverse_time_max: Option<f64>,
    pub inverse_time_decimals: Option<u32>,
    pub per_minute: Option<String>,
    pub tool_centre_per_minute: bool,
    pub length_in_program: bool,
    pub max_axes: Option<u32>,
    /// The control's own declarations, by name.
    pub control: Vec<(String, serde_json::Value)>,
}

/// `camlib.post.RotarySetup`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotarySetup {
    pub rotary_deg: Option<Vec<f64>>,
    pub start_rotary_deg: Option<Vec<f64>>,
    pub index_position_mm: Option<Vec3>,
    pub mode: Option<String>,
    pub cylinder_radius_mm: Option<f64>,
}

/// Numeric safety: two angles (degrees) or directions nearer than this are
/// one.
const SAME: f64 = 1e-9;

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn distance(a: Vec3, b: Vec3) -> f64 {
    metallic::hypot(metallic::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2])
}

/// The checks of `Machine._check_kinematics` this post relies on.
pub(super) fn validate(m: &Machine) -> Result<(), String> {
    let Some(kinematics) = &m.kinematics else {
        if m.rotary_setup.is_some() {
            return Err(
                "rotary_setup needs the machine's kinematics (camlib.Kinematics)".to_string(),
            );
        }
        return Ok(());
    };
    kinematics.prepare()?;
    let Some(words) = &m.dialect.rotary_words else {
        return Err("a machine with rotary axes needs its dialect to say how the control reads their words: GCodeDialect(rotary_words=RotaryWords(...))".into());
    };
    if words.decimals > 9 {
        return Err("rotary_words decimals must be a whole number from 0 to 9".into());
    }
    if !(words.axis_tolerance_deg > 0. && words.axis_tolerance_deg <= 1.) {
        return Err("rotary_words axis_tolerance_deg must be above 0 and at most 1 degree".into());
    }
    let d = &m.dialect;
    for (k, j) in kinematics.joints.iter().enumerate() {
        let used = d
            .axes
            .iter()
            .chain(&d.centers)
            .chain([&d.tool_word, &d.length_word, &d.feed_word, &d.speed_word])
            .any(|w| *w == j.word);
        if used || !letter(&j.word) {
            return Err(format!(
                "the rotary word {} already has another meaning in this dialect",
                j.word
            ));
        }
        if words.reading.of(k).is_none() {
            return Err(format!(
                "rotary_words reading needs one entry for each of the {} rotary joints",
                kinematics.joints.len()
            ));
        }
    }
    if m.work_to_machine != WorkFrame::identity() {
        return Err("a machine with rotary axes places the part with Kinematics.part_to_machine: leave work_to_machine out".into());
    }
    if m.tip_travel_mm.is_some() {
        return Err("tip_travel_mm is one box of tip positions, which a turning table or head has not: declare the machine's own axis travel, gauge_travel_mm".into());
    }
    if words.rapids == "independent" && m.traverse_feed_mm_min.is_none() {
        return Err("declare traverse_feed_mm_min: this control's rapids move each axis at its own rate, so a traverse along a straight line is written as a feed move".into());
    }
    Ok(())
}

/// A direction exactly along an axis where only rounding keeps it off one.
fn snapped(v: f64) -> f64 {
    let near = v.round();
    if (v - near).abs() <= 1e-12 { near } else { v }
}

/// A length without the rounding of the sines and cosines it came through
/// (numeric safety: to 1e-9 mm).
fn settled(v: f64) -> f64 {
    (v * 1e9).round() / 1e9
}
/// How far along the setup's X its direction is measured (mm).
const STEP: f64 = 1024.;

/// Coordinates taken from one frame to another turned about Z.
struct Turned<'a> {
    point: &'a dyn Fn(Vec3) -> Vec3,
    /// The images of the X, Y and Z directions.
    directions: [Vec3; 3],
}
impl Turned<'_> {
    fn curve(&self, c: &Curve) -> Result<Curve, String> {
        let (start, end, center, plane, sweep, helix) = match *c {
            Curve::Line { start, end } => {
                return Ok(Curve::Line {
                    start: (self.point)(start),
                    end: (self.point)(end),
                });
            }
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => (start, end, center, plane, sweep_rad, false),
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            } => (start, end, center, plane, sweep_rad, true),
        };
        let normal = self.directions[plane.axes()[2]];
        let k = (0..3)
            .max_by(|&a, &b| normal[a].abs().total_cmp(&normal[b].abs()))
            .unwrap_or(2);
        if (normal[k].abs() - 1.).abs() > SAME {
            return Err("an arc in a vertical plane is not in one of the program's planes on the turned table: post it with lowering, which writes it as lines".into());
        }
        let start = (self.point)(start);
        let (mut end, mut center) = ((self.point)(end), (self.point)(center));
        center[k] = start[k];
        if !helix {
            end[k] = start[k];
        }
        let plane = [Plane::Yz, Plane::Xz, Plane::Xy][k];
        let sweep_rad = if normal[k] > 0. { sweep } else { -sweep };
        Ok(if helix {
            Curve::Helix {
                start,
                end,
                center,
                plane,
                sweep_rad,
            }
        } else {
            Curve::Arc {
                start,
                end,
                center,
                plane,
                sweep_rad,
            }
        })
    }
    fn event(&self, event: &Event) -> Result<Event, String> {
        let mut out = event.clone();
        match &mut out {
            Event::Motion { motion } => {
                if !motion.axis.is_fixed() {
                    return Err(format!(
                        "{}: the tool axis turns during move {}: post this setup with the Python post (camlib.post.post_setups)",
                        motion.operation, motion.id
                    ));
                }
                motion.curve = self.curve(&motion.curve)?;
            }
            Event::ToolChange {
                position_after_mm, ..
            } => *position_after_mm = (self.point)(*position_after_mm),
            Event::Cycle {
                center_mm,
                z_mm,
                r_mm,
                initial_z_mm,
                ..
            } => {
                let [x, y, rise] = (self.point)([center_mm[0], center_mm[1], 0.]);
                *center_mm = [x, y];
                *z_mm += rise;
                *r_mm += rise;
                *initial_z_mm += rise;
            }
            Event::SpindleOrient { edge_angle_deg } => {
                let x = self.directions[0];
                *edge_angle_deg += metallic::atan2(x[1], x[0]).to_degrees();
            }
            Event::Probe { .. } => {
                if self.directions[0] != [1., 0., 0.] || (self.point)([0.; 3]) != [0.; 3] {
                    return Err("a probing cycle corrects the work offset, which places the part with every rotary axis at 0: probe in a setup in the part's own frame with the table at 0".into());
                }
            }
            _ => {}
        }
        Ok(out)
    }
}

/// A setup held at its rotary angles.
#[derive(Clone)]
pub struct Indexed {
    machine: PreparedKinematics,
    /// The setup in the part.
    frame: WorkFrame,
    rotary_rad: [f64; 2],
    /// The setup on the machine: the tip's machine position.
    pub place: WorkFrame,
    /// The setup in the program's words.
    words: WorkFrame,
    /// The blocks that turn the table, after the initialization.
    pub lines: Vec<String>,
    slack_mm: f64,
}

/// A number at `decimals`, as the posts write it.
fn number(value: f64, decimals: usize, point: bool) -> String {
    let mut text = format!("{value:.decimals$}");
    if text.contains('.') {
        text.truncate(text.trim_end_matches('0').trim_end_matches('.').len());
    }
    if text.is_empty() || text == "-0" {
        text = "0".into();
    }
    if point && !text.contains('.') {
        text.push('.');
    }
    text
}

impl Indexed {
    /// The setup of `header` on the machine, or none for a machine without
    /// rotary axes.
    pub fn new(header: &Program, m: &Machine) -> Result<Option<Self>, String> {
        let Some(declared) = &m.kinematics else {
            return Ok(None);
        };
        let words = m
            .dialect
            .rotary_words
            .as_ref()
            .ok_or("a machine with rotary axes needs rotary_words")?;
        let machine = declared.prepare()?;
        let n = declared.joints.len();
        if let Some(j) = declared.joints.iter().find(|j| j.side == Side::Head) {
            return Err(format!(
                "{} turns the head, where a length offset along machine Z is wrong: post this machine with the Python post (camlib.post.post_setups)",
                j.word
            ));
        }
        if declared.tool_axis != [0., 0., 1.] {
            return Err(
                "this post writes an upright spindle: its length offset acts along machine Z"
                    .into(),
            );
        }
        let setup = m.rotary_setup.clone().unwrap_or(RotarySetup {
            rotary_deg: None,
            start_rotary_deg: None,
            index_position_mm: None,
            mode: None,
            cylinder_radius_mm: None,
        });
        if setup.mode.as_deref().is_some_and(|v| v != "joints") {
            return Err("this post writes explicit rotary positions (mode 'joints'): the control's plane, tool centre point, cylinder and polar modes are the Python posts'".into());
        }
        if (0..n).any(|k| words.reading.of(k) != Some("linear")) {
            return Err("this post writes rotary words on the endless scale (reading 'linear'): post a control that reads them within a turn with the Python post".into());
        }
        for (given, what) in [
            (&setup.rotary_deg, "rotary_deg"),
            (&setup.start_rotary_deg, "start_rotary_deg"),
        ] {
            if given
                .as_ref()
                .is_some_and(|v| v.len() != n || v.iter().any(|a| !a.is_finite()))
            {
                return Err(format!(
                    "{what} needs {n} finite values, one for each joint in order"
                ));
            }
        }
        let decimals = words.decimals as usize;
        // The angle the word says, not the one it was rounded from.
        let grid = |deg: f64| -> Result<f64, String> {
            number(deg, decimals, false)
                .parse()
                .map_err(|_| "a rotary angle has no word".to_string())
        };
        let radians = |deg: &[f64]| -> [f64; 2] {
            std::array::from_fn(|k| deg.get(k).copied().unwrap_or(0.).to_radians())
        };
        let start = setup
            .start_rotary_deg
            .as_ref()
            .map(|v| v.iter().map(|a| grid(*a)).collect::<Result<Vec<_>, _>>())
            .transpose()?;
        let goal: Vec<f64> = match &setup.rotary_deg {
            Some(v) => v.clone(),
            None => {
                let from = radians(start.as_deref().unwrap_or(&[]));
                let found = machine.reach_axis(header.frame.z, from)?;
                let Some(first) = found.first() else {
                    return Err(machine.unreachable(header.frame.z));
                };
                first.rotary_rad[..n]
                    .iter()
                    .map(|a| a.to_degrees())
                    .collect()
            }
        };
        let goal = goal
            .iter()
            .map(|a| grid(*a))
            .collect::<Result<Vec<f64>, _>>()?;
        for (j, a) in declared.joints.iter().zip(&goal) {
            if let Some([low, high]) = j.travel_rad
                && !(low.to_degrees() - SAME..=high.to_degrees() + SAME).contains(a)
            {
                return Err(format!(
                    "{} {a} degrees is outside its travel {} to {}",
                    j.word,
                    low.to_degrees(),
                    high.to_degrees()
                ));
            }
        }
        let rotary_rad = radians(&goal);
        let off = angle_between(machine.axis(&rotary_rad), header.frame.z).to_degrees();
        if off > words.axis_tolerance_deg {
            return Err(format!(
                "the rotary angles {goal:?} leave the tool {off:.4} degrees off the setup's Z (axis_tolerance_deg {})",
                words.axis_tolerance_deg
            ));
        }
        // Where the setup's points are on the machine with the table there:
        // turned about Z, which the angles above make the setup's own.
        let gauge = declared.gauge_mm;
        let at = |p: Vec3| -> Vec3 {
            let q = machine.linear(header.frame.to_design(p), &rotary_rad, 0.);
            std::array::from_fn(|i| q[i] + gauge[i])
        };
        let (from, along) = (at([0.; 3]), at([STEP, 0., 0.]));
        let (dx, dy) = (along[0] - from[0], along[1] - from[1]);
        let size = metallic::hypot(dx, dy);
        let (x0, x1) = (snapped(dx / size), snapped(dy / size));
        let place = WorkFrame {
            origin_mm: from.map(settled),
            x: [x0, x1, 0.],
            y: [-x1, x0, 0.],
            z: [0., 0., 1.],
        };
        place.validate()?;
        // The stored work offset is at the part's origin with the table at
        // zero, its axes along the machine's.
        let offset = declared.part_to_machine.origin_mm;
        let mut in_words = place.clone();
        for (v, o) in in_words.origin_mm.iter_mut().zip(offset) {
            *v = settled(*v - o);
        }
        let mut out = Self {
            machine,
            frame: header.frame.clone(),
            rotary_rad,
            place,
            words: in_words,
            lines: vec![],
            // A quarter of the output tolerance for the angles' rounding.
            slack_mm: m.tolerance_mm / 4.,
        };
        out.lines = index_lines(m, &setup, start.as_deref(), &goal, decimals)?;
        out.check_lines(m, &setup, start.as_deref(), &goal)?;
        if let Some(clear) = setup.index_position_mm
            && out.lines.iter().any(|l| l.starts_with("G53"))
        {
            out.check_start(header, m, clear)?;
        }
        Ok(Some(out))
    }

    /// Where the spindle stands after the turn is where the program goes on
    /// from: only a tool change to the tool table's place makes that no
    /// matter.
    fn check_start(&self, header: &Program, m: &Machine, clear: Vec3) -> Result<(), String> {
        let mode = m.tool_change_position_mode.as_str();
        if mode == "table" {
            return Ok(());
        }
        let declared = self.machine.declared();
        let length = header.tools.first().map_or(0., |t| t.gauge_length_mm);
        let tip = self.point_to_words(header.initial_position_mm);
        let mut stands: Vec3 = std::array::from_fn(|i| {
            tip[i] + declared.part_to_machine.origin_mm[i] - declared.gauge_mm[i]
        });
        stands[2] += length;
        // M6 takes Z home by itself; X and Y stay.
        let axes = if mode == "z_home" { 2 } else { 3 };
        if (0..axes).any(|i| (stands[i] - clear[i]).abs() > self.slack_mm) {
            return Err(format!(
                "the setup starts with the spindle at machine {stands:?} (its initial position), and the table turns with it at index_position_mm {clear:?}: with tool_change_position_mode {mode:?} nothing takes it from one to the other. Make them the same place"
            ));
        }
        Ok(())
    }

    /// The machine the three-axis post and decoder see: its work offset where
    /// the part's is, no rotary axis.
    pub fn bare(m: &Machine) -> Machine {
        let mut out = m.clone();
        let Some(k) = out.kinematics.take() else {
            return out;
        };
        out.rotary_setup = None;
        out.rotary_clamp_codes.clear();
        out.dialect.rotary_words = None;
        out.work_to_machine.origin_mm = k.part_to_machine.origin_mm;
        if matches!(out.controller, Some(Controller::Carvera(_))) {
            // Its retract is a word in machine coordinates (G53 G0 Z-3): the
            // linear axis's own position, without the gauge point's.
            for (v, g) in out.work_to_machine.origin_mm.iter_mut().zip(k.gauge_mm) {
                *v -= g;
            }
        }
        out
    }

    pub fn point_to_words(&self, p: Vec3) -> Vec3 {
        self.words.to_design(p)
    }
    pub fn point_to_setup(&self, v: Vec3) -> Vec3 {
        let rel = std::array::from_fn(|i| v[i] - self.words.origin_mm[i]);
        [
            dot(self.words.x, rel),
            dot(self.words.y, rel),
            dot(self.words.z, rel),
        ]
    }
    /// A planned event in the program's words.
    pub fn to_words(&self, event: &Event) -> Result<Event, String> {
        Turned {
            point: &|p| self.point_to_words(p),
            directions: [self.words.x, self.words.y, self.words.z],
        }
        .event(event)
    }
    /// A decoded event in the setup's coordinates. Every end of a move is
    /// placed a second time, by the machine's forward map from the words and
    /// the program's angles.
    pub fn to_setup(&self, event: &Event) -> Result<Event, String> {
        if let Event::Motion {
            motion: Motion {
                curve, operation, ..
            },
        } = event
        {
            for v in [curve.start(), curve.end()] {
                let gap = distance(self.forward(v), self.point_to_setup(v));
                if gap > self.slack_mm {
                    return Err(format!(
                        "{operation}: the rotary words put the tool {gap:.6} mm from the plan at {v:?}: write the angles to more decimals"
                    ));
                }
            }
        }
        let back = |k: usize| [self.words.x[k], self.words.y[k], self.words.z[k]];
        Turned {
            point: &|v| self.point_to_setup(v),
            directions: [back(0), back(1), back(2)],
        }
        .event(event)
    }
    /// The tip in the setup, from the words and the angles alone.
    fn forward(&self, words: Vec3) -> Vec3 {
        let declared = self.machine.declared();
        let linear_mm = std::array::from_fn(|i| {
            words[i] + declared.part_to_machine.origin_mm[i] - declared.gauge_mm[i]
        });
        // The length offset is along the upright spindle, so the tip the
        // words say is the gauge point's own place with a tool of no length.
        let pose = self.machine.forward(
            &Joints {
                linear_mm,
                rotary_rad: self.rotary_rad,
            },
            0.,
        );
        let rel = std::array::from_fn(|i| pose.tip[i] - self.frame.origin_mm[i]);
        [
            dot(self.frame.x, rel),
            dot(self.frame.y, rel),
            dot(self.frame.z, rel),
        ]
    }

    /// Read the index blocks back: the brakes, the spindle's place, and each
    /// joint's angle, from the words alone.
    fn check_lines(
        &self,
        m: &Machine,
        setup: &RotarySetup,
        start: Option<&[f64]>,
        goal: &[f64],
    ) -> Result<(), String> {
        let joints = &self.machine.declared().joints;
        let mut angles: Vec<Option<f64>> = match start {
            Some(v) => v.iter().map(|a| Some(*a)).collect(),
            None => vec![None; joints.len()],
        };
        let unit = m.unit();
        let mut stands: [Option<f64>; 3] = [None; 3];
        let mut braked: Vec<Option<bool>> = vec![None; joints.len()];
        for line in &self.lines {
            if let Some((k, on)) = joints.iter().enumerate().find_map(|(k, j)| {
                let codes = m.rotary_clamp_codes.get(&j.word)?;
                let which = codes.iter().position(|c| c == line)?;
                Some((k, which == 0))
            }) {
                braked[k] = Some(on);
                continue;
            }
            let rest = line
                .strip_prefix("G53 G0 ")
                .map(|r| (true, r))
                .or_else(|| line.strip_prefix("G0 ").map(|r| (false, r)));
            let Some((machine, rest)) = rest else {
                return Err(format!("unsupported block before the setup: {line:?}"));
            };
            for word in rest.split(' ') {
                let value = || -> Result<f64, String> {
                    word.get(1..)
                        .and_then(|v| v.parse().ok())
                        .ok_or_else(|| format!("invalid word {word:?}"))
                };
                if machine {
                    let Some(i) = m.dialect.axes.iter().position(|a| word.starts_with(a)) else {
                        return Err(format!("G53 with {word:?}"));
                    };
                    stands[i] = Some(value()? * unit);
                    continue;
                }
                let Some(k) = joints.iter().position(|j| word.starts_with(&j.word)) else {
                    return Err(format!("{word:?} while the table turns"));
                };
                if braked[k] == Some(true)
                    || m.rotary_clamp_codes.contains_key(&joints[k].word) && braked[k].is_none()
                {
                    return Err(format!(
                        "the program turns {} with its brake on, or never released",
                        joints[k].word
                    ));
                }
                let clear = setup
                    .index_position_mm
                    .ok_or("the table turns with no index_position_mm")?;
                let half = 0.5 * unit * 10f64.powi(-(m.decimals as i32)) + SAME;
                if (0..3).any(|i| stands[i].is_none_or(|v| (v - clear[i]).abs() > half)) {
                    return Err("the table turns before the spindle is at index_position_mm".into());
                }
                angles[k] = Some(value()?);
            }
        }
        for ((j, read), planned) in joints.iter().zip(&angles).zip(goal) {
            if read.is_none_or(|v| (v - planned).abs() > SAME) {
                return Err(format!(
                    "the program turns {} to {read:?}, not to {planned} degrees",
                    j.word
                ));
            }
        }
        for (j, on) in joints.iter().zip(&braked) {
            if m.rotary_clamp_codes.contains_key(&j.word) && *on != Some(true) {
                return Err(format!("the {} brake is not engaged for the cut", j.word));
            }
        }
        Ok(())
    }
}

/// The blocks that take the spindle clear and turn the table.
fn index_lines(
    m: &Machine,
    setup: &RotarySetup,
    start: Option<&[f64]>,
    goal: &[f64],
    decimals: usize,
) -> Result<Vec<String>, String> {
    let (Some(declared), Some(words)) = (&m.kinematics, &m.dialect.rotary_words) else {
        return Ok(vec![]);
    };
    // Haas reads a bare integer by its settings: its posts write the point.
    let point = matches!(m.controller, Some(Controller::HaasNGC(_)));
    let mut out = vec![];
    let turned: Vec<String> = declared
        .joints
        .iter()
        .enumerate()
        .filter(|(k, _)| start.is_none_or(|s| (s[*k] - goal[*k]).abs() > SAME))
        .map(|(k, j)| format!("{}{}", j.word, number(goal[k], decimals, point)))
        .collect();
    let codes = |which: usize| -> Vec<String> {
        declared
            .joints
            .iter()
            .filter_map(|j| Some(m.rotary_clamp_codes.get(&j.word)?[which].clone()))
            .collect()
    };
    if !turned.is_empty() {
        let Some(clear) = setup.index_position_mm else {
            return Err(format!(
                "the rotary axes turn to {} and no index_position_mm says where the spindle stands meanwhile: give the machine X, Y, Z that are clear of the part for the whole turn",
                turned.join(" ")
            ));
        };
        let axis = |i: usize| {
            let v = number(clear[i] / m.unit(), m.decimals as usize, point);
            format!("{}{v}", m.dialect.axes[i])
        };
        out.push(format!("G53 G0 {}", axis(2)));
        if words.rapids == "independent" {
            // Each at its own rate: one axis in a block runs straight.
            out.push(format!("G53 G0 {}", axis(0)));
            out.push(format!("G53 G0 {}", axis(1)));
        } else {
            out.push(format!("G53 G0 {} {}", axis(0), axis(1)));
        }
        out.extend(codes(1));
        out.push(format!("G0 {}", turned.join(" ")));
    }
    out.extend(codes(0));
    Ok(out)
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};
    use std::sync::atomic::AtomicBool;

    const HAAS: &str = include_str!("../../fixtures/posts/rust/haas-program.json");
    const HAAS_NC: &str = include_str!("../../fixtures/posts/rust/haas-program.nc");
    const CARVERA: &str = include_str!("../../fixtures/posts/rust/carvera-program.json");

    fn post(input: &Value) -> Result<Value, String> {
        crate::gcode::post_program(&input.to_string(), &AtomicBool::new(false))
            .map(|text| serde_json::from_str(&text).unwrap())
    }

    /// The fixture's program in a setup on the part's front, on a machine
    /// with one table about -X through (0, 0, 0). The setup's point (X, Y, Z)
    /// is the part's (2 + X, -7 - Z, Y); A 90 takes the part's (x, y, z) to
    /// (x, z, -y), so the word is (2 + X, Y, 7 + Z).
    fn tilted(source: &str) -> Value {
        let mut input: Value = serde_json::from_str(source).unwrap();
        let turned = json!({"origin_mm": [2., -7., 0.], "x": [1., 0., 0.], "y": [0., 0., 1.], "z": [0., -1., 0.]});
        input["program"]["frame"] = turned;
        let still = json!({"origin_mm": [0., 0., 0.], "x": [1., 0., 0.], "y": [0., 1., 0.], "z": [0., 0., 1.]});
        let m = &mut input["machine"];
        m["work_to_machine"] = still.clone();
        m["kinematics"] = json!({
            "joints": [{
                "word": "A", "side": "work", "axis": [-1., 0., 0.], "point_mm": [0., 0., 0.],
                "wraps": false, "travel_rad": [-0.6, 2.1], "max_rate_rad_s": 1.
            }],
            "tool_axis": [0., 0., 1.], "gauge_mm": [0., 0., 0.], "part_to_machine": still
        });
        m["rotary_clamp_codes"] = json!({"A": ["M10", "M11"]});
        m["rotary_setup"] = json!({
            "rotary_deg": null, "start_rotary_deg": null, "index_position_mm": [0., 0., 200.],
            "mode": null, "cylinder_radius_mm": null
        });
        m["dialect"]["rotary_words"] = json!({
            "decimals": 3, "axis_tolerance_deg": 0.02, "reading": "linear", "modes": ["joints"],
            "rapids": "independent", "tool_centre_law": null, "tool_centre_deviation_mm": 0.,
            "tool_centre_at_zero": false, "tool_centre_rapids": false, "pole_limit_deg": null,
            "inverse_time": null, "inverse_time_max": null, "inverse_time_decimals": null,
            "per_minute": null, "tool_centre_per_minute": false, "length_in_program": false,
            "max_axes": null, "control": []
        });
        input
    }

    #[test]
    fn a_haas_setup_on_a_turned_table_has_the_words_worked_by_hand() {
        let mut input = tilted(HAAS);
        // M6 leaves the tip at the setup's (5, 0, 3): the control shows
        // (7, 0, 10).
        input["machine"]["tools"][0]["position_after_mm"] = json!([7., 0., 10.]);
        let report = post(&input).unwrap();
        let mut want: Vec<&str> = HAAS_NC.lines().collect();
        let at = want.iter().position(|l| *l == "G54").unwrap();
        drop(want.splice(
            at..at,
            [
                "G53 G0 Z200.",
                "G53 G0 X0.",
                "G53 G0 Y0.",
                "M11",
                "G0 A90.",
                "M10",
            ],
        ));
        for line in &mut want {
            if *line == "G1 X10. F1200." {
                *line = "G1 X12. F1200.";
            }
        }
        let got: Vec<&str> = report["program"].as_str().unwrap().lines().collect();
        assert_eq!(got, want);
        // The checked move is the planned one, in the setup's coordinates.
        let moved = report["chunks"]
            .as_array()
            .unwrap()
            .iter()
            .flat_map(|c| c["checked"].as_array().unwrap())
            .find_map(|c| c["motion"].as_object())
            .unwrap();
        for (key, want) in [("start", [5., 0., 3.]), ("end", [10., 0., 3.])] {
            for (i, v) in want.iter().enumerate() {
                let got = moved["curve"][key][i].as_f64().unwrap();
                assert!((got - v).abs() < 1e-9, "{key} {got} {v}");
            }
        }
        // The tool table's place is the control's, not the setup's.
        input["machine"]["tools"][0]["position_after_mm"] = json!([5., 0., 3.]);
        assert!(post(&input).is_err());
    }

    #[test]
    fn what_this_post_cannot_place_is_refused_by_name() {
        type Change = fn(&mut Value);
        let cases: [(&str, Change); 8] = [
            ("no index_position_mm", |v| {
                v["machine"]["rotary_setup"]["index_position_mm"] = Value::Null
            }),
            ("outside its travel", |v| {
                v["machine"]["kinematics"]["joints"][0]["travel_rad"] = json!([-0.6, 1.])
            }),
            ("off the setup's Z", |v| {
                v["machine"]["rotary_setup"]["rotary_deg"] = json!([45.])
            }),
            ("turns the head", |v| {
                v["machine"]["kinematics"]["joints"][0]["side"] = "head".into()
            }),
            ("mode 'joints'", |v| {
                v["machine"]["rotary_setup"]["mode"] = "plane".into()
            }),
            ("endless scale", |v| {
                v["machine"]["dialect"]["rotary_words"]["reading"] = json!(["shortest"])
            }),
            ("part_to_machine", |v| {
                v["machine"]["work_to_machine"]["origin_mm"] = json!([1., 0., 0.])
            }),
            ("how the control reads", |v| {
                v["machine"]["dialect"]
                    .as_object_mut()
                    .unwrap()
                    .remove("rotary_words");
            }),
        ];
        for (says, change) in cases {
            let mut input = tilted(HAAS);
            input["machine"]["tools"][0]["position_after_mm"] = json!([7., 0., 10.]);
            change(&mut input);
            let error = post(&input).unwrap_err();
            assert!(error.contains(says), "{says}: {error}");
        }
    }

    #[test]
    fn a_carvera_program_is_turned_the_same_way() {
        let source: Value = serde_json::from_str(CARVERA).unwrap();
        let plain = post(&source).unwrap();
        let mut input = tilted(CARVERA);
        // The same tip heights over the machine: the setup's origin 7 above
        // the table's axis stands in for the fixture's stored offset.
        let o = source["machine"]["work_to_machine"]["origin_mm"].clone();
        let shift = |i: usize| o[i].as_f64().unwrap();
        input["program"]["frame"]["origin_mm"] = json!([0., 0., 0.]);
        input["machine"]["kinematics"]["part_to_machine"]["origin_mm"] =
            json!([shift(0), shift(1), shift(2)]);
        input["machine"]["kinematics"]["joints"][0]["point_mm"] =
            json!([shift(0), shift(1), shift(2)]);
        input["machine"]["rotary_clamp_codes"] = json!({});
        input["machine"]["dialect"]["rotary_words"]["rapids"] = "linear".into();
        let turned = post(&input).unwrap();
        // The table turns about the part's origin, so the words are the
        // setup's own: the program is the plain one with the index in it.
        let lines = |v: &Value| -> Vec<String> {
            v["program"]
                .as_str()
                .unwrap()
                .lines()
                .map(str::to_string)
                .collect()
        };
        let index = ["G53 G0 Z200", "G53 G0 X0 Y0", "G0 A90"];
        let got = lines(&turned);
        let at = got.iter().position(|l| l == index[0]).unwrap();
        assert_eq!(got[at..at + 3], index);
        let rest: Vec<String> = got[..at].iter().chain(&got[at + 3..]).cloned().collect();
        assert_eq!(rest, lines(&plain));
    }
}
